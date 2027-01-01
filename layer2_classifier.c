/*
 * HemoPulse - Layer 2 (Classify_Task) — Low-Latency Fused Q16.16 Engine
 * Pure C, Q16.16 fixed-point ONLY [PDF, Sec 3, 6, 11]
 * Designed for < 10 us worst-case on 80 MHz Cortex-M4 (limit <= 15 us [PDF, Sec 6]).
 */
#include "hemopulse_shared.h"
#include <string.h>

#define DEFAULT_K_CAL_Q16   884736      /* 13.5 counts/fL [Assumed] */
#define BASELINE_THRESH_Q16 TO_Q16(380) /* Classical fixed baseline [Assumed] */
#define WARM_H_WIN          8u          /* 8-pulse robust warmup buffer [Assumed] */
#define MED_WIN             9u          /* 9-pulse running median [Assumed] */
#define RATE_WIN            16u         /* 16-pulse sliding rate [Assumed] */
#define BIN_US_Q16          52429LL     /* 0.8 us/bin in Q16.16 [Assumed] */
#define SAMP_US_Q16         13107LL     /* 0.2 us/sample in Q16.16 */

static const int32_t k_coinc_lut_q16[17] = {
    65536, 67650, 69905, 72316, 74898, 77672, 80660, 83886,
    87381, 91181, 95325, 99864, 104858, 110376, 116508, 123362, 131072
};

typedef struct {
    int32_t  k_cal_q16;
    int32_t  inv_k_cal_q24;       /* Precomputed 1/K_cal for 1-cycle multiply [Assumed] */

    int32_t  e_start_ref_q16;
    int32_t  fwhm_start_ref_q16;
    bool     start_ref_locked;

    int32_t  e_med_buf[MED_WIN];
    int32_t  fwhm_med_buf[MED_WIN];
    uint8_t  med_idx;
    uint8_t  med_cnt;
    int32_t  e_local_q16;
    int32_t  fwhm_local_q16;

    int32_t  h_warm_buf[WARM_H_WIN];
    uint8_t  ref_clean_cnt;
    int32_t  h_rbc_ref_q16;
    int32_t  opt_rbc_ref_q16;
    int32_t  opt_plt_ref_q16;
    uint32_t ref_rbc_cnt;
    uint32_t ref_plt_cnt;
    uint32_t ref_opt_rbc_cnt;
    uint32_t ref_opt_plt_cnt;

    uint32_t ts_ring[RATE_WIN];
    uint8_t  ts_idx;
    uint32_t rate_start_hz;
    bool     rate_start_locked;
    uint8_t  clog_streak;
    bool     clog_detected;
    uint32_t clog_first_sample;
    bool     bubble_detected;
    int32_t  base1_min_q16;
    int32_t  base1_max_q16;
    bool     base1_init;

    uint32_t total_events;
    uint32_t cnt_rbc;
    uint32_t cnt_plt;
    uint32_t cnt_coinc;
    uint32_t cnt_off_axis;
    uint32_t cnt_unknown;
    uint32_t rbc_mom_cnt;
    uint16_t rbc_hist[RBC_HIST_BINS];
    uint16_t plt_hist[PLT_HIST_BINS];
    uint64_t rbc_sum_v_q8;
    uint64_t rbc_sum_v2_q16;
    uint64_t plt_sum_v_q8;
    int64_t  sum_eff_w_us_q16;
} Layer2State;

static Layer2State g_l2;

static int32_t q16_sat64(int64_t v) {
    if (v > 2147483647LL)  return 2147483647;
    if (v < -2147483647LL) return -2147483647;
    return (int32_t)v;
}

static int32_t q16_div(int32_t num, int32_t den) {
    if (den == 0) return 0;
    return q16_sat64(((int64_t)num << Q16_SHIFT) / (int64_t)den);
}

/* Division-free exact Q16.16 ratio tests (1-cycle SMULL on Cortex-M4) */
static bool ratio_gt(int32_t num, int32_t den, int32_t q16) {
    return (den > 0) && (((int64_t)num << Q16_SHIFT) > ((int64_t)den * (int64_t)q16));
}
static bool ratio_ge(int32_t num, int32_t den, int32_t q16) {
    return (den > 0) && (((int64_t)num << Q16_SHIFT) >= ((int64_t)den * (int64_t)q16));
}
static bool ratio_lt(int32_t num, int32_t den, int32_t q16) {
    return (den > 0) && (((int64_t)num << Q16_SHIFT) < ((int64_t)den * (int64_t)q16));
}
static bool ratio_le(int32_t num, int32_t den, int32_t q16) {
    return (den > 0) && (((int64_t)num << Q16_SHIFT) <= ((int64_t)den * (int64_t)q16));
}

static uint32_t isqrt64(uint64_t n) {
    uint64_t x = n, r = 0, bit = (uint64_t)1u << 62;
    while (bit > x) bit >>= 2;
    while (bit != 0) {
        if (x >= r + bit) { x -= r + bit; r = (r >> 1) + bit; } else { r >>= 1; }
        bit >>= 2;
    }
    return (uint32_t)r;
}

static int32_t median_small(const int32_t *arr, uint8_t n) {
    int32_t tmp[MED_WIN];
    for (uint8_t i = 0; i < n; i++) tmp[i] = arr[i];
    for (uint8_t i = 1; i < n; i++) {
        int32_t key = tmp[i];
        int j = (int)i - 1;
        while (j >= 0 && tmp[j] > key) { tmp[j + 1] = tmp[j]; j--; }
        tmp[j + 1] = key;
    }
    return tmp[n >> 1];
}

/* Upper-quartile order statistic ignores both bottom PLTs & top doublet outliers [Assumed] */
static int32_t warm_rbc_ref(const int32_t *arr, uint8_t n) {
    int32_t tmp[WARM_H_WIN];
    for (uint8_t i = 0; i < n; i++) tmp[i] = arr[i];
    for (uint8_t i = 1; i < n; i++) {
        int32_t key = tmp[i];
        int j = (int)i - 1;
        while (j >= 0 && tmp[j] > key) { tmp[j + 1] = tmp[j]; j--; }
        tmp[j + 1] = key;
    }
    uint8_t idx = (uint8_t)(n - 1u - (n >> 2));
    return tmp[idx];
}

static int32_t coinc_lut_factor_q16(int32_t dead_frac_q16) {
    if (dead_frac_q16 <= 0) return Q16_ONE;
    if (dead_frac_q16 >= 32768) return k_coinc_lut_q16[16];
    int32_t scaled = dead_frac_q16 * 32;
    int32_t idx = scaled >> Q16_SHIFT;
    int32_t frac = scaled & 0xFFFF;
    int32_t y0 = k_coinc_lut_q16[idx];
    int32_t y1 = k_coinc_lut_q16[idx + 1];
    return y0 + (int32_t)(((int64_t)(y1 - y0) * frac) >> Q16_SHIFT);
}

const char *layer2_class_name(PulseClass c) {
    switch (c) {
        case CLS_RBC:        return "RBC";
        case CLS_PLT:        return "PLT";
        case CLS_COINCIDENT: return "COINCIDENT";
        case CLS_OFF_AXIS:   return "OFF_AXIS";
        default:             return "UNKNOWN";
    }
}

void layer2_init(int32_t k_cal_q16) {
    memset(&g_l2, 0, sizeof(g_l2));
    g_l2.k_cal_q16          = (k_cal_q16 > 0) ? k_cal_q16 : DEFAULT_K_CAL_Q16;
    g_l2.inv_k_cal_q24      = q16_sat64(((int64_t)1LL << 40) / (int64_t)g_l2.k_cal_q16);
    g_l2.e_local_q16        = TO_Q16(7);
    g_l2.fwhm_local_q16     = TO_Q16(6);
    g_l2.e_start_ref_q16    = TO_Q16(7);
    g_l2.fwhm_start_ref_q16 = TO_Q16(6);
    g_l2.h_rbc_ref_q16      = TO_Q16(1100);
}

static void extract_features(const IsolatedPulse *p, PulseFeatures *f) {
    memset(f, 0, sizeof(*f));
    uint16_t n = p->stored_bins;
    if (n == 0u) return;

    /* Pass 1: Peaks & AUC [PDF, Sec 2, 3] */
    int32_t max1 = 0, max2 = 0;
    int64_t auc1_bins = 0;
    uint16_t max_idx = 0;
    for (uint16_t i = 0; i < n; i++) {
        int32_t v1 = p->ch1_delta[i];
        int32_t v2 = p->ch2_delta[i];
        if (v1 > max1) { max1 = v1; max_idx = i; }
        if (v2 > max2) { max2 = v2; }
        if (v1 > 0)    { auc1_bins += v1; }
    }
    if (max1 < 1) max1 = 1;

    f->h1_q16        = TO_Q16(max1);
    f->h2_q16        = TO_Q16(max2);
    f->vol_fl_q16    = q16_sat64(((int64_t)f->h1_q16 * (int64_t)g_l2.inv_k_cal_q24) >> 24);
    f->width_us_q16  = (int32_t)((int64_t)p->raw_width_samples * SAMP_US_Q16);
    f->eff_w_us_q16  = q16_sat64((auc1_bins * BIN_US_Q16) / (int64_t)max1);
    f->opt_ratio_q16 = q16_div(f->h2_q16, f->h1_q16);

    /* Pass 2 (Fused): On-the-fly 3-tap smooth + FWHM + Left/Right Twin-Peak scan */
    int32_t p_prev = (max_idx > 0u) ? p->ch1_delta[max_idx - 1u] : p->ch1_delta[max_idx];
    int32_t p_cur  = p->ch1_delta[max_idx];
    int32_t p_next = (max_idx + 1u < n) ? p->ch1_delta[max_idx + 1u] : p_cur;
    int32_t sm_peak = (p_prev + (p_cur << 1) + p_next) >> 2;
    int32_t p1 = (sm_peak > 0) ? sm_peak : max1;
    int32_t half_h = max1 >> 1;
    uint16_t fwhm_bins = (sm_peak >= half_h) ? 1u : 0u;
    int32_t best_p2 = 0, best_val = p1;

    int32_t min_sf = p1;
    for (uint16_t i = (uint16_t)(max_idx + 1u); i < n; i++) {
        int32_t prev = p->ch1_delta[i - 1u];
        int32_t cur  = p->ch1_delta[i];
        int32_t next = (i + 1u < n) ? p->ch1_delta[i + 1u] : cur;
        int32_t s = (prev + (cur << 1) + next) >> 2;
        if (s >= half_h) fwhm_bins++;
        if (s < min_sf) min_sf = s;
        if (i >= (uint16_t)(max_idx + 2u) && s > best_p2 &&
            (s - min_sf) > (p1 >> 4) && (min_sf * 100) < (s * 88)) {
            best_p2 = s; best_val = min_sf;
        }
    }
    min_sf = p1;
    for (int i = (int)max_idx - 1; i >= 0; i--) {
        int32_t prev = (i > 0) ? p->ch1_delta[i - 1] : p->ch1_delta[i];
        int32_t cur  = p->ch1_delta[i];
        int32_t next = p->ch1_delta[i + 1];
        int32_t s = (prev + (cur << 1) + next) >> 2;
        if (s >= half_h) fwhm_bins++;
        if (s < min_sf) min_sf = s;
        if (i <= (int)max_idx - 2 && s > best_p2 &&
            (s - min_sf) > (p1 >> 4) && (min_sf * 100) < (s * 88)) {
            best_p2 = s; best_val = min_sf;
        }
    }
    if (fwhm_bins < 1u) fwhm_bins = 1u;
    f->fwhm_us_q16 = (int32_t)((int64_t)fwhm_bins * BIN_US_Q16);

    if ((best_p2 * 100) > (p1 * 32)) {
        int32_t p_lo = (best_p2 < p1) ? best_p2 : p1;
        int32_t p_hi = (best_p2 > p1) ? best_p2 : p1;
        if ((best_val * 100) < (p_lo * 88)) {
            f->has_twin_peaks = true;
            f->twin_p_lo = p_lo;
            f->twin_p_hi = p_hi;
            f->twin_val  = best_val;
        }
    }
}

static void update_stream_monitors(const IsolatedPulse *p, const PulseFeatures *f) {
    bool ch1_ok = ((p->flags & PFLAG_CH1_FAULT) == 0u);
    if (ch1_ok) {
        if (!g_l2.base1_init) {
            g_l2.base1_min_q16 = p->ch1_base_q16;
            g_l2.base1_max_q16 = p->ch1_base_q16;
            g_l2.base1_init = true;
        } else {
            if (p->ch1_base_q16 < g_l2.base1_min_q16) g_l2.base1_min_q16 = p->ch1_base_q16;
            if (p->ch1_base_q16 > g_l2.base1_max_q16) g_l2.base1_max_q16 = p->ch1_base_q16;
        }
    }

    uint32_t rate_recent_hz = 0;
    uint32_t oldest_ts = g_l2.ts_ring[g_l2.ts_idx];
    g_l2.ts_ring[g_l2.ts_idx] = p->start_sample;
    g_l2.ts_idx = (uint8_t)((g_l2.ts_idx + 1u) & (RATE_WIN - 1u));
    if (g_l2.total_events >= RATE_WIN) {
        uint32_t dt = p->start_sample - oldest_ts;
        if (dt > 0u) rate_recent_hz = (uint32_t)(((uint64_t)(RATE_WIN - 1u) * (uint64_t)FS_HZ) / (uint64_t)dt);
        if (!g_l2.rate_start_locked && rate_recent_hz > 0u) {
            g_l2.rate_start_hz = rate_recent_hz;
            g_l2.rate_start_locked = true;
        }
    }

    bool is_single_rbc_cand = ch1_ok && (!f->has_twin_peaks) && !(p->flags & PFLAG_CH1_SAT) &&
        (g_l2.med_cnt < 5u || (ratio_ge(f->h1_q16, g_l2.h_rbc_ref_q16, 22938) &&
                               ratio_le(f->h1_q16, g_l2.h_rbc_ref_q16, 108134)));
    if (is_single_rbc_cand) {
        g_l2.e_med_buf[g_l2.med_idx]    = f->eff_w_us_q16;
        g_l2.fwhm_med_buf[g_l2.med_idx] = f->fwhm_us_q16;
        g_l2.med_idx = (uint8_t)((g_l2.med_idx + 1u) % MED_WIN);
        if (g_l2.med_cnt < MED_WIN) g_l2.med_cnt++;
        g_l2.e_local_q16    = median_small(g_l2.e_med_buf, g_l2.med_cnt);
        g_l2.fwhm_local_q16 = median_small(g_l2.fwhm_med_buf, g_l2.med_cnt);
        if (!g_l2.start_ref_locked && g_l2.med_cnt == MED_WIN) {
            g_l2.e_start_ref_q16    = g_l2.e_local_q16;
            g_l2.fwhm_start_ref_q16 = g_l2.fwhm_local_q16;
            g_l2.start_ref_locked   = true;
        }
    }

    if (ch1_ok && g_l2.start_ref_locked && !g_l2.clog_detected) {
        if (ratio_ge(g_l2.e_local_q16, g_l2.e_start_ref_q16, 86508) &&
            ratio_ge(g_l2.fwhm_local_q16, g_l2.fwhm_start_ref_q16, 86508)) {
            g_l2.clog_streak++;
            bool rate_dropped = g_l2.rate_start_locked &&
                                (rate_recent_hz * 100u <= g_l2.rate_start_hz * 80u);
            if (rate_dropped || g_l2.clog_streak >= 6u) {
                g_l2.clog_detected = true;
                g_l2.clog_first_sample = p->start_sample;
            }
        } else {
            g_l2.clog_streak = 0u;
        }
    }

    if (ch1_ok && (p->flags & PFLAG_CH1_SAT) && g_l2.start_ref_locked &&
        ratio_gt(f->eff_w_us_q16, g_l2.e_start_ref_q16, 117965)) {
        g_l2.bubble_detected = true;
    }
}

void layer2_process_pulse(const IsolatedPulse *p, PulseFeatures *out_f, ClassDecision *out_d) {
    PulseFeatures f;
    ClassDecision d;
    extract_features(p, &f);

    if (!(p->flags & (PFLAG_CH1_FAULT | PFLAG_CH1_SAT)) && !f.has_twin_peaks &&
        g_l2.ref_clean_cnt < WARM_H_WIN &&
        (g_l2.med_cnt < 3u || ratio_le(f.eff_w_us_q16, g_l2.e_local_q16, 88474))) {
        g_l2.h_warm_buf[g_l2.ref_clean_cnt++] = f.h1_q16;
        g_l2.h_rbc_ref_q16 = warm_rbc_ref(g_l2.h_warm_buf, g_l2.ref_clean_cnt);
    }

    update_stream_monitors(p, &f);

    d.baseline_cls = (p->flags & PFLAG_CH1_FAULT)
                     ? CLS_UNKNOWN
                     : ((f.h1_q16 < BASELINE_THRESH_Q16) ? CLS_PLT : CLS_RBC);
    bool ch2_ok = ((p->flags & (PFLAG_CH2_FAULT | PFLAG_CH2_SAT)) == 0u);

    /* Division-free Q16.16 decision tree [PDF, Sec 3, 4, 6] */
    if (p->flags & PFLAG_CH1_FAULT) {
        d.cls = CLS_UNKNOWN; d.confidence = 0u; d.driver = "CH1_FAULT";
    } else if ((p->flags & PFLAG_CH1_SAT) && ratio_gt(f.eff_w_us_q16, g_l2.e_local_q16, 98304)) {
        d.cls = CLS_COINCIDENT; d.confidence = 95u; d.driver = "CH1_SAT+WIDE";
    } else if (f.has_twin_peaks) {
        if ((f.twin_p_lo * 100) >= (f.twin_p_hi * 72) &&
            (f.twin_val * 100) <= (f.twin_p_lo * 85) &&
            ratio_lt(f.h1_q16, g_l2.h_rbc_ref_q16, 108134) &&
            ratio_lt(f.eff_w_us_q16, g_l2.e_local_q16, 157286)) {
            d.cls = CLS_OFF_AXIS; d.confidence = 90u; d.driver = "TWIN_SYM_VALLEY";
        } else {
            d.cls = CLS_COINCIDENT; d.confidence = 88u; d.driver = "TWIN_ASYM_OVERLAP";
        }
    } else if (g_l2.med_cnt >= 5u && (ratio_gt(f.eff_w_us_q16, g_l2.e_local_q16, 91750) ||
                                      ratio_gt(f.fwhm_us_q16, g_l2.fwhm_local_q16, 98304))) {
        d.cls = CLS_COINCIDENT; d.confidence = 85u; d.driver = "R_AUC_H+R_FWHM";
    } else if (g_l2.ref_rbc_cnt >= 10u && ratio_gt(f.h1_q16, g_l2.h_rbc_ref_q16, 121242)) {
        d.cls = CLS_COINCIDENT; d.confidence = 82u; d.driver = "R_HEIGHT_DOUBLET";
    } else if (ratio_gt(f.h1_q16, g_l2.h_rbc_ref_q16, 34079)) {
        d.cls = CLS_RBC; d.confidence = 96u; d.driver = "H1_REL_RBC";
    } else if (ratio_lt(f.h1_q16, g_l2.h_rbc_ref_q16, 14418)) {
        d.cls = CLS_PLT; d.confidence = 92u; d.driver = "H1_REL_PLT";
    } else {
        /* Gain- and polarity-agnostic optical cluster separation [PDF, Sec 4, 7] */
        int32_t diff = g_l2.opt_rbc_ref_q16 - g_l2.opt_plt_ref_q16;
        int32_t abs_span = (diff >= 0) ? diff : -diff;
        int32_t max_ref = (g_l2.opt_rbc_ref_q16 > g_l2.opt_plt_ref_q16)
                          ? g_l2.opt_rbc_ref_q16 : g_l2.opt_plt_ref_q16;
        int32_t min_span = max_ref >> 3; /* >= 12.5% relative separation [Assumed] */
        if (!ch2_ok || g_l2.ref_opt_rbc_cnt == 0u || g_l2.ref_opt_plt_cnt == 0u ||
            max_ref <= 0 || abs_span < min_span) {
            d.cls = CLS_UNKNOWN; d.confidence = 35u; d.driver = "OVERLAP_NO_CH2";
        } else {
            int32_t d_opt = (diff >= 0)
                            ? (f.opt_ratio_q16 - g_l2.opt_plt_ref_q16)
                            : (g_l2.opt_plt_ref_q16 - f.opt_ratio_q16);
            if (ratio_ge(d_opt, abs_span, 42598))      { d.cls = CLS_RBC;     d.confidence = 84u; d.driver = "OVERLAP_CH2_HIGH"; }
            else if (ratio_le(d_opt, abs_span, 22938)) { d.cls = CLS_PLT;     d.confidence = 84u; d.driver = "OVERLAP_CH2_LOW"; }
            else                                       { d.cls = CLS_UNKNOWN; d.confidence = 40u; d.driver = "OVERLAP_AMBIGUOUS"; }
        }
    }

    if (d.cls == CLS_RBC && d.confidence >= 90u) {
        if (g_l2.ref_clean_cnt >= WARM_H_WIN) {
            g_l2.h_rbc_ref_q16 += (f.h1_q16 - g_l2.h_rbc_ref_q16) >> 4;
        }
        if (ch2_ok && f.opt_ratio_q16 > 0) {
            if (g_l2.ref_opt_rbc_cnt == 0u) {
                g_l2.opt_rbc_ref_q16 = f.opt_ratio_q16;
            } else {
                int sh = (g_l2.ref_opt_rbc_cnt < 10u) ? 2 : 5;
                g_l2.opt_rbc_ref_q16 += (f.opt_ratio_q16 - g_l2.opt_rbc_ref_q16) >> sh;
            }
            g_l2.ref_opt_rbc_cnt++;
        }
        g_l2.ref_rbc_cnt++;
    } else if (d.cls == CLS_PLT && d.confidence >= 90u) {
        if (ch2_ok && f.opt_ratio_q16 > 0) {
            if (g_l2.ref_opt_plt_cnt == 0u) {
                g_l2.opt_plt_ref_q16 = f.opt_ratio_q16;
            } else {
                int sh = (g_l2.ref_opt_plt_cnt < 6u) ? 2 : 4;
                g_l2.opt_plt_ref_q16 += (f.opt_ratio_q16 - g_l2.opt_plt_ref_q16) >> sh;
            }
            g_l2.ref_opt_plt_cnt++;
        }
        g_l2.ref_plt_cnt++;
    }

    g_l2.total_events++;
    if (!(p->flags & PFLAG_CH1_FAULT)) {
        g_l2.sum_eff_w_us_q16 += f.eff_w_us_q16;
    }
    int32_t v_q8 = (f.vol_fl_q16 > 0) ? (f.vol_fl_q16 >> 8) : 0;

    if (d.cls == CLS_RBC) {
        g_l2.cnt_rbc++;
        if (d.confidence >= 90u) {
            g_l2.rbc_mom_cnt++;
            g_l2.rbc_sum_v_q8   += (uint64_t)v_q8;
            g_l2.rbc_sum_v2_q16 += (uint64_t)v_q8 * (uint64_t)v_q8;
        }
        int32_t bin = (f.vol_fl_q16 >> Q16_SHIFT) / 3;
        if (bin < 0) bin = 0;
        if (bin >= (int32_t)RBC_HIST_BINS) bin = (int32_t)RBC_HIST_BINS - 1;
        g_l2.rbc_hist[bin]++;
    } else if (d.cls == CLS_PLT) {
        g_l2.cnt_plt++;
        g_l2.plt_sum_v_q8 += (uint64_t)v_q8;
        int32_t bin = ((f.vol_fl_q16 >> Q16_SHIFT) * 2) / 3;
        if (bin < 0) bin = 0;
        if (bin >= (int32_t)PLT_HIST_BINS) bin = (int32_t)PLT_HIST_BINS - 1;
        g_l2.plt_hist[bin]++;
    } else if (d.cls == CLS_COINCIDENT) {
        g_l2.cnt_coinc++;
    } else if (d.cls == CLS_OFF_AXIS) {
        g_l2.cnt_off_axis++;
    } else {
        g_l2.cnt_unknown++;
    }

    if (out_f) *out_f = f;
    if (out_d) *out_d = d;
}

void layer2_finalize_summary(uint32_t total_samples, bool ch1_fault, bool ch2_fault, RunSummary *out) {
    memset(out, 0, sizeof(*out));
    out->total_events      = g_l2.total_events;
    out->cnt_rbc           = g_l2.cnt_rbc;
    out->cnt_plt           = g_l2.cnt_plt;
    out->cnt_coinc         = g_l2.cnt_coinc;
    out->cnt_off_axis      = g_l2.cnt_off_axis;
    out->cnt_unknown       = g_l2.cnt_unknown;
    out->rbc_moments_cnt   = g_l2.rbc_mom_cnt;
    out->base1_span_q16    = g_l2.base1_init ? (g_l2.base1_max_q16 - g_l2.base1_min_q16) : 0;
    out->h_rbc_ref_q16     = g_l2.h_rbc_ref_q16;
    out->clog_detected     = g_l2.clog_detected;
    out->clog_first_sample = g_l2.clog_first_sample;
    out->bubble_detected   = g_l2.bubble_detected;
    out->ch1_fault         = ch1_fault;
    out->ch2_fault         = ch2_fault;
    memcpy(out->rbc_hist, g_l2.rbc_hist, sizeof(g_l2.rbc_hist));
    memcpy(out->plt_hist, g_l2.plt_hist, sizeof(g_l2.plt_hist));

    if (g_l2.rbc_mom_cnt > 0u) {
        uint64_t mean_q8 = g_l2.rbc_sum_v_q8 / g_l2.rbc_mom_cnt;
        out->mcv_q16 = (int32_t)(mean_q8 << 8);
        uint64_t mean_sq = mean_q8 * mean_q8;
        uint64_t avg_sq  = g_l2.rbc_sum_v2_q16 / g_l2.rbc_mom_cnt;
        uint64_t var_q16 = (avg_sq > mean_sq) ? (avg_sq - mean_sq) : 0u;
        uint32_t sd_q8   = isqrt64(var_q16);
        if (mean_q8 > 0u) out->rdw_q16 = (int32_t)(((uint64_t)sd_q8 * 100u << Q16_SHIFT) / mean_q8);
    }
    if (g_l2.cnt_plt > 0u) {
        out->mpv_q16 = (int32_t)((g_l2.plt_sum_v_q8 / g_l2.cnt_plt) << 8);
    }

    int32_t dead_frac_q16 = 0;
    if (total_samples > 0u) {
        int64_t total_us = (int64_t)total_samples / 5LL;
        int64_t busy_us_q16 = (g_l2.sum_eff_w_us_q16 * 7LL) / 5LL;
        dead_frac_q16 = q16_sat64(busy_us_q16 / (total_us > 0 ? total_us : 1));
    }
    int32_t corr_q16 = coinc_lut_factor_q16(dead_frac_q16);
    out->cnt_rbc_corr   = (uint32_t)(((int64_t)g_l2.cnt_rbc * corr_q16) >> Q16_SHIFT);
    out->cnt_plt_corr   = (uint32_t)(((int64_t)g_l2.cnt_plt * corr_q16) >> Q16_SHIFT);
    out->coinc_loss_pct = (int32_t)(((int64_t)dead_frac_q16 * 100LL) >> Q16_SHIFT);
}

size_t layer2_static_ram_bytes(void) {
    return sizeof(g_l2);
}