/*
 * HemoPulse - C++ Behavioural Model with ARM Cortex-M4 (80 MHz) Cycle-Cost Model
 * Matches optimized fused-pass C firmware bit-for-bit [PDF, Sec 5, 6, 7 #10].
 */
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>

static constexpr uint32_t FS_HZ               = 5000000u; /* [PDF, Sec 5] */
static constexpr uint32_t CORE_CLK_MHZ        = 80u;      /* [PDF, Sec 6] */
static constexpr uint32_t BUDGET_CYCLES       = 1200u;    /* 15 us @ 80 MHz [PDF, Sec 6] */

static constexpr uint32_t DMA_HALF_PAIRS      = 256u;     /* [Assumed] */
static constexpr uint32_t PULSE_QUEUE_CAP     = 32u;      /* [Assumed] */
static constexpr uint32_t PULSE_QUEUE_MASK    = PULSE_QUEUE_CAP - 1u;
static constexpr uint32_t MAX_STORED_BINS     = 48u;      /* 4:1 bins [Assumed] */
static constexpr int32_t  Q16_SHIFT           = 16;
static constexpr int64_t  BIN_US_Q16          = 52429LL;  /* 0.8 us/bin [Assumed] */

static constexpr uint16_t RAIL_LOW_THRESH     = 2u;       /* [Assumed] */
static constexpr uint16_t RAIL_HIGH_THRESH    = 4093u;    /* [Assumed] */
static constexpr int      BASE_EMA_SHIFT      = 10;       /* [Assumed] */
static constexpr int      MAD_EMA_SHIFT       = 9;        /* [Assumed] */
static constexpr uint32_t WARMUP_SAMPLES      = 128u;     /* [Assumed] */
static constexpr int32_t  HYST_HIGH_MULT      = 7;        /* [Assumed] */
static constexpr int32_t  HYST_LOW_MULT       = 3;        /* [Assumed] */
static constexpr uint16_t MIN_RAW_PULSE_SAMP  = 6u;       /* [Assumed] */
static constexpr uint16_t MAX_RAW_PULSE_SAMP  = 1024u;    /* 204.8 us stuck-pulse guard [Assumed] */
static constexpr uint32_t FAULT_STREAK_LIMIT  = 200u;     /* [Assumed] */

static constexpr uint16_t PFLAG_CH1_SAT       = (1u << 0);
static constexpr uint16_t PFLAG_CH2_SAT       = (1u << 1);
static constexpr uint16_t PFLAG_WIDE_TRUNC    = (1u << 2);
static constexpr uint16_t PFLAG_CH1_FAULT     = (1u << 3);
static constexpr uint16_t PFLAG_CH2_FAULT     = (1u << 4);

static constexpr uint16_t AFLAG_MICROCYTIC        = (1u << 0);
static constexpr uint16_t AFLAG_MACROCYTIC        = (1u << 1);
static constexpr uint16_t AFLAG_HIGH_ANISOCYTOSIS = (1u << 2);
static constexpr uint16_t AFLAG_CLOG_WARNING      = (1u << 3);
static constexpr uint16_t AFLAG_BUBBLE            = (1u << 4);
static constexpr uint16_t AFLAG_AUTO_DILUTION     = (1u << 5);
static constexpr uint16_t AFLAG_CH1_FAULT         = (1u << 6);
static constexpr uint16_t AFLAG_CH2_FAULT         = (1u << 7);
static constexpr uint16_t AFLAG_BASELINE_DRIFT    = (1u << 8);

static constexpr uint8_t  WARM_H_WIN          = 8u;       /* [Assumed] */
static constexpr uint32_t MED_WIN             = 9u;       /* [Assumed] */
static constexpr uint32_t RATE_WIN            = 16u;      /* [Assumed] */
static constexpr int32_t  DEFAULT_K_CAL_Q16   = 884736;   /* [Assumed] */
static constexpr int32_t  MCV_LOW_Q16         = (78 << Q16_SHIFT);  /* [Assumed] */
static constexpr int32_t  MCV_HIGH_Q16        = (102 << Q16_SHIFT); /* [Assumed] */
static constexpr int32_t  RDW_HIGH_Q16        = 1409024;  /* 21.5% [Assumed] */
static constexpr int32_t  COINC_DILUTE_PCT    = 14;       /* [Assumed] */

/* Documented Cortex-M4 (-O2 Thumb-2) fused-pass cycle weights [Assumed] */
static constexpr uint32_t CYC_PASS1_BIN       = 5u;   /* Peak + AUC loop/bin */
static constexpr uint32_t CYC_PASS2_BIN       = 8u;   /* Fused smooth + FWHM + valley/bin */
static constexpr uint32_t CYC_Q16_DIV         = 28u;  /* 64/32 fixed-point div */
static constexpr uint32_t CYC_SMULL_TREE      = 75u;  /* Cross-mult tree + hist update */

enum class PulseClass : uint8_t { RBC = 0, PLT = 1, COINCIDENT = 2, OFF_AXIS = 3, UNKNOWN = 4 };

static const char *cls_name(PulseClass c) {
    switch (c) {
        case PulseClass::RBC:        return "RBC";
        case PulseClass::PLT:        return "PLT";
        case PulseClass::COINCIDENT: return "COINCIDENT";
        case PulseClass::OFF_AXIS:   return "OFF_AXIS";
        default:                     return "UNKNOWN";
    }
}

struct AdcPair { uint16_t ch1; uint16_t ch2; };

struct IsolatedPulse {
    uint32_t start_sample, end_sample;
    int32_t  ch1_base_q16, ch2_base_q16;
    uint16_t raw_width_samples, stored_bins, flags, reserved;
    int16_t  ch1_delta[MAX_STORED_BINS];
    int16_t  ch2_delta[MAX_STORED_BINS];
};

class HemoPulseModel {
public:
    explicit HemoPulseModel(int32_t k_cal_q16) { reset(k_cal_q16); }

    void reset(int32_t k_cal_q16) {
        std::memset(&l1_, 0, sizeof(l1_));
        std::memset(&l2_, 0, sizeof(l2_));
        std::memset(&q_, 0, sizeof(q_));
        l2_.k_cal_q16          = (k_cal_q16 > 0) ? k_cal_q16 : DEFAULT_K_CAL_Q16;
        l2_.inv_k_cal_q24      = q16_sat64(((int64_t)1LL << 40) / (int64_t)l2_.k_cal_q16);
        l2_.e_local_q16        = (7 << Q16_SHIFT);
        l2_.fwhm_local_q16     = (6 << Q16_SHIFT);
        l2_.e_start_ref_q16    = (7 << Q16_SHIFT);
        l2_.fwhm_start_ref_q16 = (6 << Q16_SHIFT);
        l2_.h_rbc_ref_q16      = (1100 << Q16_SHIFT);
        total_cycles_ = 0; max_cycles_ = 0; over_budget_ = 0;
    }

    void process_dma_half(const AdcPair *buf, uint32_t count) {
        for (uint32_t i = 0; i < count; i++) {
            uint16_t raw1 = buf[i].ch1, raw2 = buf[i].ch2;
            if (!l1_.initialized) { init_ch(l1_.ch1, raw1); init_ch(l1_.ch2, raw2); l1_.initialized = true; }
            int32_t filt1 = filter_ch(l1_.ch1, raw1);
            int32_t filt2 = filter_ch(l1_.ch2, raw2);
            int32_t d1 = filt1 - l1_.ch1.base_q16;
            int32_t d2 = filt2 - l1_.ch2.base_q16;
            bool warmup = (l1_.sample_counter < WARMUP_SAMPLES);

            ChState &trig = (!l1_.ch1.fault_active) ? l1_.ch1 : l1_.ch2;
            int32_t trig_d = (!l1_.ch1.fault_active) ? d1 : d2;
            int32_t t_hi = trig.mad_q16 * HYST_HIGH_MULT;
            int32_t t_lo = trig.mad_q16 * HYST_LOW_MULT;
            if (t_hi < (4 << Q16_SHIFT)) t_hi = (4 << Q16_SHIFT);
            if (t_lo < (2 << Q16_SHIFT)) t_lo = (2 << Q16_SHIFT);

            if (!l1_.in_pulse) {
                if (!warmup && trig_d > t_hi && !(l1_.ch1.fault_active && l1_.ch2.fault_active)) {
                    l1_.in_pulse = true;
                    auto &p = l1_.active;
                    p.start_sample = l1_.sample_counter; p.end_sample = l1_.sample_counter;
                    p.ch1_base_q16 = l1_.ch1.base_q16;   p.ch2_base_q16 = l1_.ch2.base_q16;
                    p.raw_width_samples = 0; p.stored_bins = 0; p.flags = 0;
                    if (l1_.ch1.fault_active) p.flags |= PFLAG_CH1_FAULT;
                    if (l1_.ch2.fault_active) p.flags |= PFLAG_CH2_FAULT;
                    l1_.acc1 = 0; l1_.acc2 = 0; l1_.phase = 0;
                } else {
                    update_idle(l1_.ch1, filt1, warmup);
                    update_idle(l1_.ch2, filt2, warmup);
                }
            }
            if (l1_.in_pulse) {
                auto &p = l1_.active;
                p.raw_width_samples++; p.end_sample = l1_.sample_counter;
                if (raw1 >= RAIL_HIGH_THRESH) p.flags |= PFLAG_CH1_SAT;
                if (raw2 >= RAIL_HIGH_THRESH) p.flags |= PFLAG_CH2_SAT;

                l1_.acc1 += (int32_t)raw1 - (p.ch1_base_q16 >> Q16_SHIFT);
                l1_.acc2 += (int32_t)raw2 - (p.ch2_base_q16 >> Q16_SHIFT);
                l1_.phase++;
                if (l1_.phase == 4u) {
                    if (p.stored_bins < MAX_STORED_BINS) {
                        p.ch1_delta[p.stored_bins] = (int16_t)(l1_.acc1 >> 2);
                        p.ch2_delta[p.stored_bins] = (int16_t)(l1_.acc2 >> 2);
                        p.stored_bins++;
                    } else { p.flags |= PFLAG_WIDE_TRUNC; }
                    l1_.acc1 = 0; l1_.acc2 = 0; l1_.phase = 0;
                }
                bool timeout = (p.raw_width_samples >= MAX_RAW_PULSE_SAMP);
                if (timeout) { p.flags |= PFLAG_WIDE_TRUNC; }

                if (trig_d < t_lo || timeout) {
                    if (l1_.phase > 0u && p.stored_bins < MAX_STORED_BINS) {
                        p.ch1_delta[p.stored_bins] = (int16_t)(l1_.acc1 / (int32_t)l1_.phase);
                        p.ch2_delta[p.stored_bins] = (int16_t)(l1_.acc2 / (int32_t)l1_.phase);
                        p.stored_bins++;
                    }
                    if (p.raw_width_samples >= MIN_RAW_PULSE_SAMP) push_q(p);
                    if (timeout) {
                        if (!l1_.ch1.fault_active) l1_.ch1.base_q16 = filt1;
                        if (!l1_.ch2.fault_active) l1_.ch2.base_q16 = filt2;
                    }
                    l1_.in_pulse = false;
                }
            }
            l1_.sample_counter++;
        }
    }

    bool pop_and_classify(FILE *fev) {
        IsolatedPulse p;
        if (!pop_q(p)) return false;

        uint32_t cyc = 0;
        uint16_t n = p.stored_bins;
        int32_t max1 = 0, max2 = 0; int64_t auc1 = 0; uint16_t max_idx = 0;
        for (uint16_t i = 0; i < n; i++) {
            int32_t v1 = p.ch1_delta[i], v2 = p.ch2_delta[i];
            if (v1 > max1) { max1 = v1; max_idx = i; }
            if (v2 > max2) { max2 = v2; }
            if (v1 > 0)    { auc1 += v1; }
        }
        if (max1 < 1) max1 = 1;
        cyc += n * CYC_PASS1_BIN;

        int32_t h1_q16    = (max1 << Q16_SHIFT);
        int32_t h2_q16    = (max2 << Q16_SHIFT);
        int32_t vol_q16   = q16_sat64(((int64_t)h1_q16 * (int64_t)l2_.inv_k_cal_q24) >> 24);
        int32_t eff_w_q16 = q16_sat64((auc1 * BIN_US_Q16) / (int64_t)max1);
        cyc += CYC_Q16_DIV + 6u;
        int32_t opt_q16   = q16_div(h2_q16, h1_q16, cyc);

        /* Fused Pass 2: smooth + FWHM + twin-peak */
        int32_t p_prev = (max_idx > 0u) ? p.ch1_delta[max_idx - 1u] : p.ch1_delta[max_idx];
        int32_t p_cur  = p.ch1_delta[max_idx];
        int32_t p_next = (max_idx + 1u < n) ? p.ch1_delta[max_idx + 1u] : p_cur;
        int32_t sm_peak = (p_prev + (p_cur << 1) + p_next) >> 2;
        int32_t p1 = (sm_peak > 0) ? sm_peak : max1;
        int32_t half_h = max1 >> 1;
        uint16_t fwhm_bins = (sm_peak >= half_h) ? 1u : 0u;
        int32_t best_p2 = 0, best_val = p1, min_sf = p1;

        for (uint16_t i = (uint16_t)(max_idx + 1u); i < n; i++) {
            int32_t prev = p.ch1_delta[i - 1u], cur = p.ch1_delta[i];
            int32_t next = (i + 1u < n) ? p.ch1_delta[i + 1u] : cur;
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
            int32_t prev = (i > 0) ? p.ch1_delta[i - 1] : p.ch1_delta[i];
            int32_t cur  = p.ch1_delta[i], next = p.ch1_delta[i + 1];
            int32_t s = (prev + (cur << 1) + next) >> 2;
            if (s >= half_h) fwhm_bins++;
            if (s < min_sf) min_sf = s;
            if (i <= (int)max_idx - 2 && s > best_p2 &&
                (s - min_sf) > (p1 >> 4) && (min_sf * 100) < (s * 88)) {
                best_p2 = s; best_val = min_sf;
            }
        }
        if (fwhm_bins < 1u) fwhm_bins = 1u;
        int32_t fwhm_q16 = (int32_t)((int64_t)fwhm_bins * BIN_US_Q16);
        cyc += n * CYC_PASS2_BIN;

        bool twin = false;
        int32_t twin_p_lo = 0, twin_p_hi = 0, twin_val = 0;
        if ((best_p2 * 100) > (p1 * 32)) {
            int32_t p_lo = (best_p2 < p1) ? best_p2 : p1;
            int32_t p_hi = (best_p2 > p1) ? best_p2 : p1;
            if ((best_val * 100) < (p_lo * 88)) {
                twin = true; twin_p_lo = p_lo; twin_p_hi = p_hi; twin_val = best_val;
            }
        }

        if (!(p.flags & (PFLAG_CH1_FAULT | PFLAG_CH1_SAT)) && !twin &&
            l2_.ref_clean_cnt < WARM_H_WIN &&
            (l2_.med_cnt < 3u || ratio_le(eff_w_q16, l2_.e_local_q16, 88474))) {
            l2_.h_warm_buf[l2_.ref_clean_cnt++] = h1_q16;
            l2_.h_rbc_ref_q16 = warm_rbc_ref(l2_.h_warm_buf, l2_.ref_clean_cnt);
            cyc += 24u;
        }

        bool ch1_ok = ((p.flags & PFLAG_CH1_FAULT) == 0u);
        if (ch1_ok) {
            if (!l2_.base1_init) { l2_.base1_min = p.ch1_base_q16; l2_.base1_max = p.ch1_base_q16; l2_.base1_init = true; }
            else {
                if (p.ch1_base_q16 < l2_.base1_min) l2_.base1_min = p.ch1_base_q16;
                if (p.ch1_base_q16 > l2_.base1_max) l2_.base1_max = p.ch1_base_q16;
            }
        }
        uint32_t rate_hz = 0, oldest = l2_.ts_ring[l2_.ts_idx];
        l2_.ts_ring[l2_.ts_idx] = p.start_sample;
        l2_.ts_idx = (uint8_t)((l2_.ts_idx + 1u) & (RATE_WIN - 1u));
        if (l2_.total_events >= RATE_WIN) {
            uint32_t dt = p.start_sample - oldest;
            if (dt > 0u) { rate_hz = (uint32_t)(((uint64_t)(RATE_WIN - 1u) * FS_HZ) / dt); cyc += 16u; }
            if (!l2_.rate_locked && rate_hz > 0u) { l2_.rate_start_hz = rate_hz; l2_.rate_locked = true; }
        }

        bool single_cand = ch1_ok && (!twin) && !(p.flags & PFLAG_CH1_SAT) &&
            (l2_.med_cnt < 5u || (ratio_ge(h1_q16, l2_.h_rbc_ref_q16, 22938) &&
                                  ratio_le(h1_q16, l2_.h_rbc_ref_q16, 108134)));
        if (single_cand) {
            l2_.e_med_buf[l2_.med_idx] = eff_w_q16;
            l2_.fwhm_med_buf[l2_.med_idx] = fwhm_q16;
            l2_.med_idx = (uint8_t)((l2_.med_idx + 1u) % MED_WIN);
            if (l2_.med_cnt < MED_WIN) l2_.med_cnt++;
            l2_.e_local_q16 = median_small(l2_.e_med_buf, l2_.med_cnt);
            l2_.fwhm_local_q16 = median_small(l2_.fwhm_med_buf, l2_.med_cnt);
            cyc += 35u;
            if (!l2_.start_locked && l2_.med_cnt == MED_WIN) {
                l2_.e_start_ref_q16 = l2_.e_local_q16;
                l2_.fwhm_start_ref_q16 = l2_.fwhm_local_q16;
                l2_.start_locked = true;
            }
        }
        if (ch1_ok && l2_.start_locked && !l2_.clog_detected) {
            if (ratio_ge(l2_.e_local_q16, l2_.e_start_ref_q16, 86508) &&
                ratio_ge(l2_.fwhm_local_q16, l2_.fwhm_start_ref_q16, 86508)) {
                l2_.clog_streak++;
                bool rdrop = l2_.rate_locked && (rate_hz * 100u <= l2_.rate_start_hz * 80u);
                if (rdrop || l2_.clog_streak >= 6u) {
                    l2_.clog_detected = true; l2_.clog_first_sample = p.start_sample;
                }
            } else { l2_.clog_streak = 0u; }
        }
        if (ch1_ok && (p.flags & PFLAG_CH1_SAT) && l2_.start_locked &&
            ratio_gt(eff_w_q16, l2_.e_start_ref_q16, 117965)) {
            l2_.bubble_detected = true;
        }

        bool ch2_ok = ((p.flags & (PFLAG_CH2_FAULT | PFLAG_CH2_SAT)) == 0u);
        PulseClass cls = PulseClass::UNKNOWN;
        uint8_t conf = 40u;

        if (p.flags & PFLAG_CH1_FAULT) {
            cls = PulseClass::UNKNOWN; conf = 0u;
        } else if ((p.flags & PFLAG_CH1_SAT) && ratio_gt(eff_w_q16, l2_.e_local_q16, 98304)) {
            cls = PulseClass::COINCIDENT; conf = 95u;
        } else if (twin) {
            if ((twin_p_lo * 100) >= (twin_p_hi * 72) && (twin_val * 100) <= (twin_p_lo * 85) &&
                ratio_lt(h1_q16, l2_.h_rbc_ref_q16, 108134) && ratio_lt(eff_w_q16, l2_.e_local_q16, 157286)) {
                cls = PulseClass::OFF_AXIS; conf = 90u;
            } else { cls = PulseClass::COINCIDENT; conf = 88u; }
        } else if (l2_.med_cnt >= 5u && (ratio_gt(eff_w_q16, l2_.e_local_q16, 91750) ||
                                         ratio_gt(fwhm_q16, l2_.fwhm_local_q16, 98304))) {
            cls = PulseClass::COINCIDENT; conf = 85u;
        } else if (l2_.ref_rbc_cnt >= 10u && ratio_gt(h1_q16, l2_.h_rbc_ref_q16, 121242)) {
            cls = PulseClass::COINCIDENT; conf = 82u;
        } else if (ratio_gt(h1_q16, l2_.h_rbc_ref_q16, 34079)) {
            cls = PulseClass::RBC; conf = 96u;
        } else if (ratio_lt(h1_q16, l2_.h_rbc_ref_q16, 14418)) {
            cls = PulseClass::PLT; conf = 92u;
        } else {
            int32_t diff = l2_.opt_rbc_ref_q16 - l2_.opt_plt_ref_q16;
            int32_t abs_span = (diff >= 0) ? diff : -diff;
            int32_t max_ref = (l2_.opt_rbc_ref_q16 > l2_.opt_plt_ref_q16)
                              ? l2_.opt_rbc_ref_q16 : l2_.opt_plt_ref_q16;
            int32_t min_span = max_ref >> 3;
            if (!ch2_ok || l2_.ref_opt_rbc_cnt == 0u || l2_.ref_opt_plt_cnt == 0u ||
                max_ref <= 0 || abs_span < min_span) {
                cls = PulseClass::UNKNOWN; conf = 35u;
            } else {
                int32_t d_opt = (diff >= 0)
                                ? (opt_q16 - l2_.opt_plt_ref_q16)
                                : (l2_.opt_plt_ref_q16 - opt_q16);
                if (ratio_ge(d_opt, abs_span, 42598))      { cls = PulseClass::RBC;     conf = 84u; }
                else if (ratio_le(d_opt, abs_span, 22938)) { cls = PulseClass::PLT;     conf = 84u; }
                else                                       { cls = PulseClass::UNKNOWN; conf = 40u; }
            }
        }

        if (cls == PulseClass::RBC && conf >= 90u) {
            if (l2_.ref_clean_cnt >= WARM_H_WIN) {
                l2_.h_rbc_ref_q16 += (h1_q16 - l2_.h_rbc_ref_q16) >> 4;
            }
            if (ch2_ok && opt_q16 > 0) {
                if (l2_.ref_opt_rbc_cnt == 0u) {
                    l2_.opt_rbc_ref_q16 = opt_q16;
                } else {
                    int sh = (l2_.ref_opt_rbc_cnt < 10u) ? 2 : 5;
                    l2_.opt_rbc_ref_q16 += (opt_q16 - l2_.opt_rbc_ref_q16) >> sh;
                }
                l2_.ref_opt_rbc_cnt++;
            }
            l2_.ref_rbc_cnt++;
        } else if (cls == PulseClass::PLT && conf >= 90u) {
            if (ch2_ok && opt_q16 > 0) {
                if (l2_.ref_opt_plt_cnt == 0u) {
                    l2_.opt_plt_ref_q16 = opt_q16;
                } else {
                    int sh = (l2_.ref_opt_plt_cnt < 6u) ? 2 : 4;
                    l2_.opt_plt_ref_q16 += (opt_q16 - l2_.opt_plt_ref_q16) >> sh;
                }
                l2_.ref_opt_plt_cnt++;
            }
            l2_.ref_plt_cnt++;
        }

        l2_.total_events++;
        if (ch1_ok) { l2_.sum_eff_w_q16 += eff_w_q16; }
        int32_t v_q8 = (vol_q16 > 0) ? (vol_q16 >> 8) : 0;
        if (cls == PulseClass::RBC) {
            l2_.cnt_rbc++;
            if (conf >= 90u) {
                l2_.rbc_mom_cnt++;
                l2_.rbc_sum_v_q8 += (uint64_t)v_q8;
                l2_.rbc_sum_v2_q16 += (uint64_t)v_q8 * (uint64_t)v_q8;
            }
        } else if (cls == PulseClass::PLT) {
            l2_.cnt_plt++; l2_.plt_sum_v_q8 += (uint64_t)v_q8;
        } else if (cls == PulseClass::COINCIDENT) { l2_.cnt_coinc++; }
        else if (cls == PulseClass::OFF_AXIS)     { l2_.cnt_off_axis++; }
        else                                      { l2_.cnt_unknown++; }

        cyc += CYC_SMULL_TREE;
        total_cycles_ += cyc;
        if (cyc > max_cycles_) max_cycles_ = cyc;
        if (cyc > BUDGET_CYCLES) over_budget_++;

        if (fev) {
            uint32_t center = p.start_sample + (p.raw_width_samples >> 1);
            std::fprintf(fev, "%u,%s,%u,%u\n", (unsigned)center, cls_name(cls), (unsigned)conf, (unsigned)cyc);
        }
        return true;
    }

    void print_summary() const {
        int32_t mcv_q16 = 0, rdw_q16 = 0, mpv_q16 = 0;
        if (l2_.rbc_mom_cnt > 0u) {
            uint64_t mean_q8 = l2_.rbc_sum_v_q8 / l2_.rbc_mom_cnt;
            mcv_q16 = (int32_t)(mean_q8 << 8);
            uint64_t mean_sq = mean_q8 * mean_q8;
            uint64_t avg_sq  = l2_.rbc_sum_v2_q16 / l2_.rbc_mom_cnt;
            uint64_t var_q16 = (avg_sq > mean_sq) ? (avg_sq - mean_sq) : 0u;
            uint32_t sd_q8   = isqrt64(var_q16);
            if (mean_q8 > 0u) rdw_q16 = (int32_t)(((uint64_t)sd_q8 * 100u << Q16_SHIFT) / mean_q8);
        }
        if (l2_.cnt_plt > 0u) mpv_q16 = (int32_t)((l2_.plt_sum_v_q8 / l2_.cnt_plt) << 8);

        int32_t dead_q16 = 0;
        if (l1_.sample_counter > 0u) {
            int64_t total_us = (int64_t)l1_.sample_counter / 5LL;
            int64_t busy_q16 = (l2_.sum_eff_w_q16 * 7LL) / 5LL;
            dead_q16 = q16_sat64(busy_q16 / (total_us > 0 ? total_us : 1));
        }
        int32_t closs = (int32_t)(((int64_t)dead_q16 * 100LL) >> Q16_SHIFT);

        uint16_t flags = 0;
        if (l1_.ch1.fault_active) flags |= AFLAG_CH1_FAULT;
        if (l1_.ch2.fault_active) flags |= AFLAG_CH2_FAULT;
        int32_t span = l2_.base1_init ? (l2_.base1_max - l2_.base1_min) : 0;
        if (!l1_.ch1.fault_active && l2_.h_rbc_ref_q16 > 0 && span > (l2_.h_rbc_ref_q16 >> 2))
            flags |= AFLAG_BASELINE_DRIFT;
        if (l2_.clog_detected)   flags |= AFLAG_CLOG_WARNING;
        if (l2_.bubble_detected) flags |= AFLAG_BUBBLE;
        if (closs >= COINC_DILUTE_PCT) flags |= AFLAG_AUTO_DILUTION;
        if (!l1_.ch1.fault_active && l2_.rbc_mom_cnt >= 20u) {
            if (mcv_q16 < MCV_LOW_Q16)  flags |= AFLAG_MICROCYTIC;
            if (mcv_q16 > MCV_HIGH_Q16) flags |= AFLAG_MACROCYTIC;
            if (rdw_q16 > RDW_HIGH_Q16) flags |= AFLAG_HIGH_ANISOCYTOSIS;
        }

        char fbuf[96];
        format_flags(flags, fbuf, sizeof(fbuf));
        uint32_t avg_cyc = (l2_.total_events > 0u) ? (uint32_t)(total_cycles_ / l2_.total_events) : 0u;
        uint32_t avg_us_x100 = (avg_cyc * 100u) / CORE_CLK_MHZ;
        uint32_t max_us_x100 = (max_cycles_ * 100u) / CORE_CLK_MHZ;

        std::printf("MODEL events=%u rbc=%u plt=%u mcv_q16=%d rdw_q16=%d mpv_q16=%d "
                    "flags=%s avg_cyc=%u max_cyc=%u avg_us100=%u max_us100=%u over15us=%u\n",
                    (unsigned)l2_.total_events, (unsigned)l2_.cnt_rbc, (unsigned)l2_.cnt_plt,
                    (int)mcv_q16, (int)rdw_q16, (int)mpv_q16, fbuf,
                    (unsigned)avg_cyc, (unsigned)max_cycles_,
                    (unsigned)avg_us_x100, (unsigned)max_us_x100, (unsigned)over_budget_);
    }

private:
    struct ChState {
        uint16_t ring[8]; uint32_t sum; uint8_t idx;
        int32_t base_q16, mad_q16;
        uint16_t prev_raw; uint32_t rail_streak, flat_streak; bool fault_active;
    };
    struct L1State {
        ChState ch1, ch2; uint32_t sample_counter; bool initialized, in_pulse;
        IsolatedPulse active; int32_t acc1, acc2; uint8_t phase;
    } l1_;
    struct QueueState {
        IsolatedPulse slots[PULSE_QUEUE_CAP]; uint32_t head, tail, dropped;
    } q_;
    struct L2State {
        int32_t k_cal_q16, inv_k_cal_q24, e_start_ref_q16, fwhm_start_ref_q16; bool start_locked;
        int32_t e_med_buf[MED_WIN], fwhm_med_buf[MED_WIN]; uint8_t med_idx, med_cnt;
        int32_t e_local_q16, fwhm_local_q16;
        int32_t h_warm_buf[WARM_H_WIN]; uint8_t ref_clean_cnt;
        int32_t h_rbc_ref_q16, opt_rbc_ref_q16, opt_plt_ref_q16;
        uint32_t ref_rbc_cnt, ref_plt_cnt, ref_opt_rbc_cnt, ref_opt_plt_cnt;
        uint32_t ts_ring[RATE_WIN]; uint8_t ts_idx; uint32_t rate_start_hz; bool rate_locked;
        uint8_t clog_streak; bool clog_detected; uint32_t clog_first_sample; bool bubble_detected;
        int32_t base1_min, base1_max; bool base1_init;
        uint32_t total_events, cnt_rbc, cnt_plt, cnt_coinc, cnt_off_axis, cnt_unknown, rbc_mom_cnt;
        uint64_t rbc_sum_v_q8, rbc_sum_v2_q16, plt_sum_v_q8; int64_t sum_eff_w_q16;
    } l2_;
    uint64_t total_cycles_; uint32_t max_cycles_, over_budget_;

    static int32_t q16_sat64(int64_t v) {
        if (v > 2147483647LL) return 2147483647;
        if (v < -2147483647LL) return -2147483647;
        return (int32_t)v;
    }
    static int32_t q16_div(int32_t num, int32_t den, uint32_t &cyc) {
        cyc += CYC_Q16_DIV;
        if (den == 0) return 0;
        return q16_sat64(((int64_t)num << Q16_SHIFT) / (int64_t)den);
    }
    static bool ratio_gt(int32_t n, int32_t d, int32_t q) { return (d > 0) && (((int64_t)n << Q16_SHIFT) >  ((int64_t)d * q)); }
    static bool ratio_ge(int32_t n, int32_t d, int32_t q) { return (d > 0) && (((int64_t)n << Q16_SHIFT) >= ((int64_t)d * q)); }
    static bool ratio_lt(int32_t n, int32_t d, int32_t q) { return (d > 0) && (((int64_t)n << Q16_SHIFT) <  ((int64_t)d * q)); }
    static bool ratio_le(int32_t n, int32_t d, int32_t q) { return (d > 0) && (((int64_t)n << Q16_SHIFT) <= ((int64_t)d * q)); }
    static uint32_t isqrt64(uint64_t n) {
        uint64_t x = n, r = 0, bit = (uint64_t)1u << 62;
        while (bit > x) bit >>= 2;
        while (bit != 0) { if (x >= r + bit) { x -= r + bit; r = (r >> 1) + bit; } else r >>= 1; bit >>= 2; }
        return (uint32_t)r;
    }
    static int32_t median_small(const int32_t *arr, uint8_t n) {
        int32_t tmp[MED_WIN];
        for (uint8_t i = 0; i < n; i++) tmp[i] = arr[i];
        for (uint8_t i = 1; i < n; i++) {
            int32_t key = tmp[i]; int j = (int)i - 1;
            while (j >= 0 && tmp[j] > key) { tmp[j + 1] = tmp[j]; j--; }
            tmp[j + 1] = key;
        }
        return tmp[n >> 1];
    }
    static int32_t warm_rbc_ref(const int32_t *arr, uint8_t n) {
        int32_t tmp[WARM_H_WIN];
        for (uint8_t i = 0; i < n; i++) tmp[i] = arr[i];
        for (uint8_t i = 1; i < n; i++) {
            int32_t key = tmp[i]; int j = (int)i - 1;
            while (j >= 0 && tmp[j] > key) { tmp[j + 1] = tmp[j]; j--; }
            tmp[j + 1] = key;
        }
        uint8_t idx = (uint8_t)(n - 1u - (n >> 2));
        return tmp[idx];
    }
    static void init_ch(ChState &c, uint16_t s) {
        for (int i = 0; i < 8; i++) c.ring[i] = s;
        c.sum = (uint32_t)s * 8u; c.idx = 0;
        c.base_q16 = (int32_t)s << Q16_SHIFT; c.mad_q16 = 4 << Q16_SHIFT;
        c.prev_raw = s; c.rail_streak = 0; c.flat_streak = 0; c.fault_active = false;
    }
    static int32_t filter_ch(ChState &c, uint16_t raw) {
        c.rail_streak = (raw <= RAIL_LOW_THRESH || raw >= RAIL_HIGH_THRESH) ? (c.rail_streak + 1u) : 0u;
        c.flat_streak = (raw == c.prev_raw) ? (c.flat_streak + 1u) : 0u;
        c.prev_raw = raw;
        if (c.rail_streak >= FAULT_STREAK_LIMIT || c.flat_streak >= FAULT_STREAK_LIMIT) c.fault_active = true;
        c.sum -= c.ring[c.idx]; c.ring[c.idx] = raw; c.sum += raw;
        c.idx = (uint8_t)((c.idx + 1u) & 7u);
        return (int32_t)(c.sum << 13);
    }
    static void update_idle(ChState &c, int32_t filt, bool warm) {
        int32_t err = filt - c.base_q16, aerr = (err >= 0) ? err : -err;
        c.base_q16 += err >> (warm ? 5 : BASE_EMA_SHIFT);
        if (!warm || aerr < (64 << Q16_SHIFT)) c.mad_q16 += (aerr - c.mad_q16) >> (warm ? 5 : MAD_EMA_SHIFT);
    }
    void push_q(const IsolatedPulse &p) {
        if ((q_.head - q_.tail) >= PULSE_QUEUE_CAP) { q_.dropped++; return; }
        q_.slots[q_.head & PULSE_QUEUE_MASK] = p; q_.head++;
    }
    bool pop_q(IsolatedPulse &out) {
        if (q_.head == q_.tail) return false;
        out = q_.slots[q_.tail & PULSE_QUEUE_MASK]; q_.tail++; return true;
    }
    static void format_flags(uint16_t flags, char *buf, size_t sz) {
        if (flags == 0u) { std::snprintf(buf, sz, "OK"); return; }
        buf[0] = '\0';
        struct { uint16_t b; const char *s; } tbl[] = {
            {AFLAG_MICROCYTIC,"MICRO"},{AFLAG_MACROCYTIC,"MACRO"},{AFLAG_HIGH_ANISOCYTOSIS,"HIGH_RDW"},
            {AFLAG_CLOG_WARNING,"CLOG"},{AFLAG_BUBBLE,"BUBBLE"},{AFLAG_AUTO_DILUTION,"DILUTE"},
            {AFLAG_CH1_FAULT,"CH1_FLT"},{AFLAG_CH2_FAULT,"CH2_FLT"},{AFLAG_BASELINE_DRIFT,"DRIFT"}
        };
        size_t u = 0;
        for (auto &e : tbl) {
            if (flags & e.b) {
                int n = std::snprintf(buf + u, sz - u, "%s%s", (u > 0 ? "+" : ""), e.s);
                if (n > 0 && (size_t)n < (sz - u)) u += (size_t)n;
            }
        }
    }
};

int main(int argc, char **argv) {
    if (argc < 3) { std::fprintf(stderr, "Usage: %s <in.bin> <ev.csv> [k_cal_q16]\n", argv[0]); return 1; }
    int32_t k_cal = (argc >= 4) ? (int32_t)std::strtol(argv[3], nullptr, 10) : DEFAULT_K_CAL_Q16;
    FILE *fin = std::fopen(argv[1], "rb");
    FILE *fev = std::fopen(argv[2], "w");
    if (!fin || !fev) { std::fprintf(stderr, "File open error\n"); return 1; }

    std::fprintf(fev, "center_sample,class,confidence,cycles\n");
    HemoPulseModel model(k_cal);
    AdcPair buf[DMA_HALF_PAIRS];
    while (true) {
        size_t n = std::fread(buf, sizeof(AdcPair), DMA_HALF_PAIRS, fin);
        if (n == 0u) break;
        model.process_dma_half(buf, (uint32_t)n);
        while (model.pop_and_classify(fev)) {}
    }
    std::fclose(fin);
    std::fclose(fev);
    model.print_summary();
    return 0;
}