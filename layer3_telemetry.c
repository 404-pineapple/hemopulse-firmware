/*
 * HemoPulse - Layer 3 (Telemetry_Task)
 * Pure C, Q16.16 fixed-point ONLY [PDF, Sec 3, 6, 11]
 * Supports both host file output and bare-metal Cortex-M4 UART0 output [PDF, Sec 5].
 */
#include "hemopulse_shared.h"
#include <stdio.h>
#include <string.h>

#define MIN_RBC_FOR_FLAGS   20u         /* [Assumed] */
#define MCV_LOW_Q16         TO_Q16(78)  /* < 78 fL => Microcytic [Assumed] */
#define MCV_HIGH_Q16        TO_Q16(102) /* > 102 fL => Macrocytic [Assumed] */
#define RDW_HIGH_Q16        1409024     /* > 21.5% => High Anisocytosis [Assumed] */
#define COINC_DILUTE_PCT    14          /* >= 14% => Recommend Auto-Dilution [Assumed] */
#define UART_TX_BUF_SZ      512u        /* Static UART frame buffer [Assumed] */

typedef struct {
    uint32_t seq_num;
    char     tx_buf[UART_TX_BUF_SZ];
    char     payload_buf[UART_TX_BUF_SZ - 16u];
} Layer3State;

static Layer3State g_l3;

void layer3_init(void) {
    memset(&g_l3, 0, sizeof(g_l3));
}

static uint16_t crc16_ccitt(const uint8_t *data, size_t len) {
    uint16_t crc = 0xFFFFu;
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);
        for (int b = 0; b < 8; b++) {
            crc = (crc & 0x8000u) ? (uint16_t)((crc << 1) ^ 0x1021u) : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

uint16_t layer3_evaluate_flags(const RunSummary *s) {
    uint16_t flags = 0u;
    if (s->ch1_fault) flags |= AFLAG_CH1_FAULT;
    if (s->ch2_fault) flags |= AFLAG_CH2_FAULT;

    if (s->h_rbc_ref_q16 > 0 && s->base1_span_q16 > (s->h_rbc_ref_q16 >> 2) &&
        s->base1_span_q16 > TO_Q16(180)) {
        flags |= AFLAG_BASELINE_DRIFT;
    }
    if (s->clog_detected)   flags |= AFLAG_CLOG_WARNING;
    if (s->bubble_detected) flags |= AFLAG_BUBBLE;
    if (s->coinc_loss_pct >= COINC_DILUTE_PCT) flags |= AFLAG_AUTO_DILUTION;

    if (!s->ch1_fault && s->rbc_moments_cnt >= MIN_RBC_FOR_FLAGS) {
        if (s->mcv_q16 < MCV_LOW_Q16)  flags |= AFLAG_MICROCYTIC;
        if (s->mcv_q16 > MCV_HIGH_Q16) flags |= AFLAG_MACROCYTIC;
        if (s->rdw_q16 > RDW_HIGH_Q16) flags |= AFLAG_HIGH_ANISOCYTOSIS;
    }
    return flags;
}

void layer3_format_flags(uint16_t flags, char *buf, size_t buf_sz) {
    if (flags == 0u) { snprintf(buf, buf_sz, "OK"); return; }
    buf[0] = '\0';
    struct { uint16_t bit; const char *name; } table[] = {
        { AFLAG_MICROCYTIC,        "MICRO" },
        { AFLAG_MACROCYTIC,        "MACRO" },
        { AFLAG_HIGH_ANISOCYTOSIS, "HIGH_RDW" },
        { AFLAG_CLOG_WARNING,      "CLOG" },
        { AFLAG_BUBBLE,            "BUBBLE" },
        { AFLAG_AUTO_DILUTION,     "DILUTE" },
        { AFLAG_CH1_FAULT,         "CH1_FLT" },
        { AFLAG_CH2_FAULT,         "CH2_FLT" },
        { AFLAG_BASELINE_DRIFT,    "DRIFT" },
    };
    size_t used = 0;
    for (size_t i = 0; i < sizeof(table) / sizeof(table[0]); i++) {
        if (flags & table[i].bit) {
            int n = snprintf(buf + used, buf_sz - used, "%s%s", (used > 0 ? "+" : ""), table[i].name);
            if (n > 0 && (size_t)n < (buf_sz - used)) used += (size_t)n;
        }
    }
}

static bool emit_frame_cb(void (*puts_fn)(const char *), const char *type, const char *body) {
    g_l3.seq_num++;
    int plen = snprintf(g_l3.payload_buf, sizeof(g_l3.payload_buf),
                        "HP,%04u,%s,%s", (unsigned)g_l3.seq_num, type, body);
    if (plen <= 0 || (size_t)plen >= sizeof(g_l3.payload_buf)) return false;

    uint16_t crc = crc16_ccitt((const uint8_t *)g_l3.payload_buf, (size_t)plen);
    snprintf(g_l3.tx_buf, sizeof(g_l3.tx_buf), "$%s*%04X\r\n", g_l3.payload_buf, (unsigned)crc);
    puts_fn(g_l3.tx_buf);
    return true;
}

uint32_t layer3_emit_uart_cb(const RunSummary *s, uint16_t flags, void (*puts_fn)(const char *)) {
    if (!puts_fn) return 0u;
    uint32_t sent = 0u;
    char body[384];
    char flag_txt[96];
    layer3_format_flags(flags, flag_txt, sizeof(flag_txt));

    uint32_t rep_rbc   = s->ch1_fault ? 0u : s->cnt_rbc;
    uint32_t rep_rbc_c = s->ch1_fault ? 0u : s->cnt_rbc_corr;
    uint32_t rep_plt   = s->ch1_fault ? 0u : s->cnt_plt;
    int32_t  mcv_x100  = s->ch1_fault ? 0  : (int32_t)(((int64_t)s->mcv_q16 * 100LL) >> Q16_SHIFT);
    int32_t  rdw_x100  = s->ch1_fault ? 0  : (int32_t)(((int64_t)s->rdw_q16 * 100LL) >> Q16_SHIFT);
    int32_t  mpv_x100  = s->ch1_fault ? 0  : (int32_t)(((int64_t)s->mpv_q16 * 100LL) >> Q16_SHIFT);

    snprintf(body, sizeof(body),
             "valid=%d,ev=%u,rbc=%u,rbc_c=%u,plt=%u,coinc=%u,off=%u,unk=%u,"
             "mcv100=%d,rdw100=%d,mpv100=%d,closs=%d",
             s->ch1_fault ? 0 : 1, (unsigned)s->total_events,
             (unsigned)rep_rbc, (unsigned)rep_rbc_c, (unsigned)rep_plt,
             (unsigned)s->cnt_coinc, (unsigned)s->cnt_off_axis, (unsigned)s->cnt_unknown,
             (int)mcv_x100, (int)rdw_x100, (int)mpv_x100, (int)s->coinc_loss_pct);
    if (emit_frame_cb(puts_fn, "SUM", body)) sent++;

    snprintf(body, sizeof(body), "mask=0x%04X,flags=%s,clog_us=%u",
             (unsigned)flags, flag_txt, (unsigned)(s->clog_first_sample / 5u));
    if (emit_frame_cb(puts_fn, "FLG", body)) sent++;

    size_t pos = 0;
    for (uint32_t b = 0; b < 16u; b++) {
        uint32_t sum4 = (uint32_t)s->rbc_hist[b * 4u] + s->rbc_hist[b * 4u + 1u] +
                        s->rbc_hist[b * 4u + 2u] + s->rbc_hist[b * 4u + 3u];
        int n = snprintf(body + pos, sizeof(body) - pos, "%s%u", (b > 0 ? ":" : ""), (unsigned)sum4);
        if (n > 0 && (size_t)n < (sizeof(body) - pos)) pos += (size_t)n;
    }
    if (emit_frame_cb(puts_fn, "HRB", body)) sent++;

    pos = 0;
    for (uint32_t b = 0; b < 8u; b++) {
        uint32_t sum4 = (uint32_t)s->plt_hist[b * 4u] + s->plt_hist[b * 4u + 1u] +
                        s->plt_hist[b * 4u + 2u] + s->plt_hist[b * 4u + 3u];
        int n = snprintf(body + pos, sizeof(body) - pos, "%s%u", (b > 0 ? ":" : ""), (unsigned)sum4);
        if (n > 0 && (size_t)n < (sizeof(body) - pos)) pos += (size_t)n;
    }
    if (emit_frame_cb(puts_fn, "HPL", body)) sent++;

    return sent;
}

#ifndef HEMO_BARE_METAL
static FILE *g_host_uart_file = NULL;
static void host_uart_puts(const char *s) {
    if (g_host_uart_file) fputs(s, g_host_uart_file);
}

uint32_t layer3_emit_uart_frames(const RunSummary *s, uint16_t flags, const char *uart_log_path) {
    g_host_uart_file = fopen(uart_log_path, "w");
    if (!g_host_uart_file) return 0u;
    uint32_t sent = layer3_emit_uart_cb(s, flags, host_uart_puts);
    fclose(g_host_uart_file);
    g_host_uart_file = NULL;
    return sent;
}
#endif

size_t layer3_static_ram_bytes(void) {
    return sizeof(g_l3);
}