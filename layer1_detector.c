/*
 * HemoPulse - Layer 1 (Pulse_ISR_Task)
 * Pure C, Q16.16 fixed-point ONLY [PDF, Sec 3, 5, 6]
 * Uses 4:1 shift-only pulse binning (48 bins = 38.4 us) [Assumed]
 */
#include "hemopulse_shared.h"
#include <string.h>

#define RAIL_LOW_THRESH     2u       /* [Assumed] */
#define RAIL_HIGH_THRESH    4093u    /* [Assumed] */
#define BASE_EMA_SHIFT      10       /* [Assumed] */
#define MAD_EMA_SHIFT       9        /* [Assumed] */
#define WARMUP_SAMPLES      128u     /* [Assumed] */
#define HYST_HIGH_MULT      7        /* [Assumed] */
#define HYST_LOW_MULT       3        /* [Assumed] */
#define T_HIGH_FLOOR_Q16    TO_Q16(4)
#define T_LOW_FLOOR_Q16     TO_Q16(2)
#define MIN_RAW_PULSE_SAMP  6u       /* [Assumed] */
#define MAX_RAW_PULSE_SAMP  1024u    /* 204.8 us stuck-pulse guard [Assumed] */
#define FAULT_STREAK_LIMIT  200u     /* [Assumed] */

typedef struct {
    uint16_t ring[8];
    uint32_t sum;
    uint8_t  idx;
    int32_t  base_q16;
    int32_t  mad_q16;
    uint16_t prev_raw;
    uint32_t rail_streak;
    uint32_t flat_streak;
    bool     fault_active;
} ChannelState;

typedef struct {
    ChannelState  ch1;
    ChannelState  ch2;
    uint32_t      sample_counter;
    bool          initialized;
    bool          in_pulse;
    IsolatedPulse active_pulse;
    int32_t       pair_acc_ch1;
    int32_t       pair_acc_ch2;
    uint8_t       pair_phase;
} Layer1Detector;

static AdcPair         g_dma_buf[DMA_TOTAL_PAIRS];
static PulseRingBuffer g_pulse_queue;
static Layer1Detector  g_det;

static bool queue_push(PulseRingBuffer *q, const IsolatedPulse *p) {
    uint32_t occ = q->head - q->tail;
    if (occ >= PULSE_QUEUE_CAP) {
        q->dropped_pulses++;
        return false;
    }
    q->slots[q->head & PULSE_QUEUE_MASK] = *p;
    __asm__ volatile ("" ::: "memory");
    q->head++;
    occ++;
    if (occ > q->max_occupancy) {
        q->max_occupancy = occ;
    }
    return true;
}

static void channel_init(ChannelState *c, uint16_t first_sample) {
    for (int i = 0; i < 8; i++) c->ring[i] = first_sample;
    c->sum = (uint32_t)first_sample * 8u;
    c->idx = 0;
    c->base_q16 = TO_Q16(first_sample);
    c->mad_q16 = TO_Q16(4);
    c->prev_raw = first_sample;
    c->rail_streak = 0;
    c->flat_streak = 0;
    c->fault_active = false;
}

static int32_t channel_filter_q16(ChannelState *c, uint16_t raw) {
    c->rail_streak = (raw <= RAIL_LOW_THRESH || raw >= RAIL_HIGH_THRESH) ? (c->rail_streak + 1u) : 0u;
    c->flat_streak = (raw == c->prev_raw) ? (c->flat_streak + 1u) : 0u;
    c->prev_raw = raw;
    if (c->rail_streak >= FAULT_STREAK_LIMIT || c->flat_streak >= FAULT_STREAK_LIMIT) {
        c->fault_active = true;
    }
    c->sum -= c->ring[c->idx];
    c->ring[c->idx] = raw;
    c->sum += raw;
    c->idx = (uint8_t)((c->idx + 1u) & 7u);
    return (int32_t)(c->sum << 13);
}

static void channel_update_idle_stats(ChannelState *c, int32_t filt_q16, bool fast_warmup) {
    int32_t err_q16 = filt_q16 - c->base_q16;
    int32_t abs_err = (err_q16 >= 0) ? err_q16 : -err_q16;
    c->base_q16 += err_q16 >> (fast_warmup ? 5 : BASE_EMA_SHIFT);
    if (!fast_warmup || abs_err < TO_Q16(64)) {
        c->mad_q16 += (abs_err - c->mad_q16) >> (fast_warmup ? 5 : MAD_EMA_SHIFT);
    }
}

void layer1_init(void) {
    memset(&g_det, 0, sizeof(g_det));
    memset(&g_pulse_queue, 0, sizeof(g_pulse_queue));
}

void layer1_process_dma_half(const AdcPair *buf, uint32_t count) {
    for (uint32_t i = 0; i < count; i++) {
        uint16_t raw1 = buf[i].ch1;
        uint16_t raw2 = buf[i].ch2;

        if (!g_det.initialized) {
            channel_init(&g_det.ch1, raw1);
            channel_init(&g_det.ch2, raw2);
            g_det.initialized = true;
        }

        int32_t filt1_q16 = channel_filter_q16(&g_det.ch1, raw1);
        int32_t filt2_q16 = channel_filter_q16(&g_det.ch2, raw2);
        int32_t delta1_q16 = filt1_q16 - g_det.ch1.base_q16;
        int32_t delta2_q16 = filt2_q16 - g_det.ch2.base_q16;

        bool warmup = (g_det.sample_counter < WARMUP_SAMPLES);
        ChannelState *trig_ch = (!g_det.ch1.fault_active) ? &g_det.ch1 : &g_det.ch2;
        int32_t trig_delta_q16 = (!g_det.ch1.fault_active) ? delta1_q16 : delta2_q16;

        int32_t t_high_q16 = trig_ch->mad_q16 * HYST_HIGH_MULT;
        int32_t t_low_q16  = trig_ch->mad_q16 * HYST_LOW_MULT;
        if (t_high_q16 < T_HIGH_FLOOR_Q16) t_high_q16 = T_HIGH_FLOOR_Q16;
        if (t_low_q16  < T_LOW_FLOOR_Q16)  t_low_q16  = T_LOW_FLOOR_Q16;

        if (!g_det.in_pulse) {
            if (!warmup && trig_delta_q16 > t_high_q16 &&
                !(g_det.ch1.fault_active && g_det.ch2.fault_active)) {
                g_det.in_pulse = true;
                IsolatedPulse *p = &g_det.active_pulse;
                p->start_sample = g_det.sample_counter;
                p->end_sample = g_det.sample_counter;
                p->ch1_base_q16 = g_det.ch1.base_q16;
                p->ch2_base_q16 = g_det.ch2.base_q16;
                p->raw_width_samples = 0;
                p->stored_bins = 0;
                p->flags = 0;
                if (g_det.ch1.fault_active) p->flags |= PFLAG_CH1_FAULT;
                if (g_det.ch2.fault_active) p->flags |= PFLAG_CH2_FAULT;
                g_det.pair_acc_ch1 = 0;
                g_det.pair_acc_ch2 = 0;
                g_det.pair_phase = 0;
            } else {
                channel_update_idle_stats(&g_det.ch1, filt1_q16, warmup);
                channel_update_idle_stats(&g_det.ch2, filt2_q16, warmup);
            }
        }

        if (g_det.in_pulse) {
            IsolatedPulse *p = &g_det.active_pulse;
            p->raw_width_samples++;
            p->end_sample = g_det.sample_counter;

            if (raw1 >= RAIL_HIGH_THRESH) p->flags |= PFLAG_CH1_SAT;
            if (raw2 >= RAIL_HIGH_THRESH) p->flags |= PFLAG_CH2_SAT;

            /* 4:1 shift-only pulse binning (0.8 us/bin) [Assumed] */
            g_det.pair_acc_ch1 += (int32_t)raw1 - (p->ch1_base_q16 >> Q16_SHIFT);
            g_det.pair_acc_ch2 += (int32_t)raw2 - (p->ch2_base_q16 >> Q16_SHIFT);
            g_det.pair_phase++;

            if (g_det.pair_phase == 4u) {
                if (p->stored_bins < MAX_STORED_BINS) {
                    p->ch1_delta[p->stored_bins] = (int16_t)(g_det.pair_acc_ch1 >> 2);
                    p->ch2_delta[p->stored_bins] = (int16_t)(g_det.pair_acc_ch2 >> 2);
                    p->stored_bins++;
                } else {
                    p->flags |= PFLAG_WIDE_TRUNC;
                }
                g_det.pair_acc_ch1 = 0;
                g_det.pair_acc_ch2 = 0;
                g_det.pair_phase = 0;
            }

            bool timeout = (p->raw_width_samples >= MAX_RAW_PULSE_SAMP);
            if (timeout) {
                p->flags |= PFLAG_WIDE_TRUNC;
            }

            if (trig_delta_q16 < t_low_q16 || timeout) {
                if (g_det.pair_phase > 0u && p->stored_bins < MAX_STORED_BINS) {
                    p->ch1_delta[p->stored_bins] = (int16_t)(g_det.pair_acc_ch1 / (int32_t)g_det.pair_phase);
                    p->ch2_delta[p->stored_bins] = (int16_t)(g_det.pair_acc_ch2 / (int32_t)g_det.pair_phase);
                    p->stored_bins++;
                }
                if (p->raw_width_samples >= MIN_RAW_PULSE_SAMP) {
                    queue_push(&g_pulse_queue, p);
                }
                if (timeout) {
                    /* Re-anchor baseline on step jump so idle tracking never stalls [Assumed] */
                    if (!g_det.ch1.fault_active) g_det.ch1.base_q16 = filt1_q16;
                    if (!g_det.ch2.fault_active) g_det.ch2.base_q16 = filt2_q16;
                }
                g_det.in_pulse = false;
            }
        }
        g_det.sample_counter++;
    }
}

bool layer1_pop_pulse(IsolatedPulse *out) {
    if (g_pulse_queue.head == g_pulse_queue.tail) return false;
    *out = g_pulse_queue.slots[g_pulse_queue.tail & PULSE_QUEUE_MASK];
    __asm__ volatile ("" ::: "memory");
    g_pulse_queue.tail++;
    return true;
}

AdcPair *layer1_get_dma_half(uint32_t half_idx) {
    return (half_idx == 0u) ? &g_dma_buf[0] : &g_dma_buf[DMA_HALF_PAIRS];
}

uint32_t layer1_get_sample_count(void)  { return g_det.sample_counter; }
uint32_t layer1_get_dropped_count(void) { return g_pulse_queue.dropped_pulses; }
uint32_t layer1_get_max_queue(void)     { return g_pulse_queue.max_occupancy; }
bool     layer1_ch1_fault(void)         { return g_det.ch1.fault_active; }
bool     layer1_ch2_fault(void)         { return g_det.ch2.fault_active; }
size_t   layer1_static_ram_bytes(void)  { return sizeof(g_dma_buf) + sizeof(g_pulse_queue) + sizeof(g_det); }