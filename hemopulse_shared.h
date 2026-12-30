#ifndef HEMOPULSE_SHARED_H
#define HEMOPULSE_SHARED_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

/* ============================================================================
 * FIXED SPECS [PDF] & SHARED STATIC SIZING [Assumed]
 * ============================================================================ */
#define FS_HZ               5000000u /* 5 MSPS per channel [PDF, Sec 1, 3, 5] */
#define ADC_MAX_VAL         4095u    /* 12-bit ADC max [PDF, Sec 5] */

#define DMA_HALF_PAIRS      256u     /* 256 dual-channel pairs/half [Assumed] */
#define DMA_TOTAL_PAIRS     (DMA_HALF_PAIRS * 2u)

#define PULSE_QUEUE_CAP     32u      /* Power-of-2 SPSC queue [Assumed] */
#define PULSE_QUEUE_MASK    (PULSE_QUEUE_CAP - 1u)
#define MAX_STORED_BINS     48u      /* 4:1 bins => covers 38.4 us [Assumed] */

#define RBC_HIST_BINS       64u      /* 0..192 fL, 3 fL/bin [Assumed] */
#define PLT_HIST_BINS       32u      /* 0..48 fL, 1.5 fL/bin [Assumed] */

#define Q16_SHIFT           16
#define Q16_ONE             (1 << Q16_SHIFT)
#define TO_Q16(x)           ((int32_t)(x) << Q16_SHIFT)

#define PFLAG_CH1_SAT       (1u << 0)
#define PFLAG_CH2_SAT       (1u << 1)
#define PFLAG_WIDE_TRUNC    (1u << 2)
#define PFLAG_CH1_FAULT     (1u << 3)
#define PFLAG_CH2_FAULT     (1u << 4)

#define AFLAG_MICROCYTIC        (1u << 0)
#define AFLAG_MACROCYTIC        (1u << 1)
#define AFLAG_HIGH_ANISOCYTOSIS (1u << 2)
#define AFLAG_CLOG_WARNING      (1u << 3)
#define AFLAG_BUBBLE            (1u << 4)
#define AFLAG_AUTO_DILUTION     (1u << 5)
#define AFLAG_CH1_FAULT         (1u << 6)
#define AFLAG_CH2_FAULT         (1u << 7)
#define AFLAG_BASELINE_DRIFT    (1u << 8)

typedef enum {
    CLS_RBC = 0,
    CLS_PLT = 1,
    CLS_COINCIDENT = 2,
    CLS_OFF_AXIS = 3,
    CLS_UNKNOWN = 4
} PulseClass;

typedef struct {
    uint16_t ch1;
    uint16_t ch2;
} AdcPair;

typedef struct {
    uint32_t start_sample;
    uint32_t end_sample;
    int32_t  ch1_base_q16;
    int32_t  ch2_base_q16;
    uint16_t raw_width_samples;
    uint16_t stored_bins;
    uint16_t flags;
    uint16_t reserved;
    int16_t  ch1_delta[MAX_STORED_BINS];
    int16_t  ch2_delta[MAX_STORED_BINS];
} IsolatedPulse;

typedef struct {
    IsolatedPulse slots[PULSE_QUEUE_CAP];
    volatile uint32_t head;
    volatile uint32_t tail;
    uint32_t dropped_pulses;
    uint32_t max_occupancy;
} PulseRingBuffer;

typedef struct {
    int32_t h1_q16;
    int32_t h2_q16;
    int32_t width_us_q16;
    int32_t fwhm_us_q16;
    int32_t eff_w_us_q16;
    int32_t opt_ratio_q16;
    int32_t vol_fl_q16;
    bool    has_twin_peaks;
    int32_t twin_p_lo;
    int32_t twin_p_hi;
    int32_t twin_val;
} PulseFeatures;

typedef struct {
    PulseClass  cls;
    PulseClass  baseline_cls;
    uint8_t     confidence;
    const char *driver;
} ClassDecision;

typedef struct {
    uint32_t total_events;
    uint32_t cnt_rbc;
    uint32_t cnt_rbc_corr;
    uint32_t cnt_plt;
    uint32_t cnt_plt_corr;
    uint32_t cnt_coinc;
    uint32_t cnt_off_axis;
    uint32_t cnt_unknown;
    uint32_t rbc_moments_cnt;
    int32_t  mcv_q16;
    int32_t  rdw_q16;
    int32_t  mpv_q16;
    int32_t  coinc_loss_pct;
    int32_t  base1_span_q16;
    int32_t  h_rbc_ref_q16;
    bool     clog_detected;
    uint32_t clog_first_sample;
    bool     bubble_detected;
    bool     ch1_fault;
    bool     ch2_fault;
    uint16_t rbc_hist[RBC_HIST_BINS];
    uint16_t plt_hist[PLT_HIST_BINS];
} RunSummary;

void     layer1_init(void);
void     layer1_process_dma_half(const AdcPair *buf, uint32_t count);
bool     layer1_pop_pulse(IsolatedPulse *out);
AdcPair *layer1_get_dma_half(uint32_t half_idx);
uint32_t layer1_get_sample_count(void);
uint32_t layer1_get_dropped_count(void);
uint32_t layer1_get_max_queue(void);
bool     layer1_ch1_fault(void);
bool     layer1_ch2_fault(void);
size_t   layer1_static_ram_bytes(void);

void        layer2_init(int32_t k_cal_q16);
void        layer2_process_pulse(const IsolatedPulse *p, PulseFeatures *out_f, ClassDecision *out_d);
void        layer2_finalize_summary(uint32_t total_samples, bool ch1_fault, bool ch2_fault, RunSummary *out);
const char *layer2_class_name(PulseClass c);
size_t      layer2_static_ram_bytes(void);
void     layer3_init(void);
uint16_t layer3_evaluate_flags(const RunSummary *s);
uint32_t layer3_emit_uart_cb(const RunSummary *s, uint16_t flags, void (*puts_fn)(const char *));
uint32_t layer3_emit_uart_frames(const RunSummary *s, uint16_t flags, const char *uart_log_path);
void     layer3_format_flags(uint16_t flags, char *buf, size_t buf_sz);
size_t   layer3_static_ram_bytes(void);

#endif /* HEMOPULSE_SHARED_H */