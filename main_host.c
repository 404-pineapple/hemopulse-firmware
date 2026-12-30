/*
 * HemoPulse - Host Simulation Runner (Layer 1 -> Layer 2 -> Layer 3)
 * Pure C, zero floating-point types [PDF, Sec 5, 6, 11]
 * Usage: hemopulse_fw <input.bin> <events.csv> <uart.txt> [k_cal_q16]
 */
#include "hemopulse_shared.h"
#include <stdio.h>
#include <stdlib.h>

int main(int argc, char **argv) {
    if (argc < 4) {
        fprintf(stderr, "Usage: %s <input.bin> <events.csv> <uart.txt> [k_cal_q16]\n", argv[0]);
        return 1;
    }
    int32_t k_cal_q16 = (argc >= 5) ? (int32_t)strtol(argv[4], NULL, 10) : 884736;

    FILE *fin = fopen(argv[1], "rb");
    if (!fin) { fprintf(stderr, "Error: cannot open %s\n", argv[1]); return 1; }
    FILE *fev = fopen(argv[2], "w");
    if (!fev) { fclose(fin); fprintf(stderr, "Error: cannot create %s\n", argv[2]); return 1; }

    layer1_init();
    layer2_init(k_cal_q16);
    layer3_init();

    fprintf(fev, "start_sample,end_sample,center_sample,base1_q16,base2_q16,"
                 "h1_q16,width_us_q16,eff_w_us_q16,opt_ratio_q16,vol_fl_q16,"
                 "class,baseline_class,confidence,driver\n");

    uint32_t half_toggle = 0u;
    while (1) {
        AdcPair *dst = layer1_get_dma_half(half_toggle);
        size_t n_read = fread(dst, sizeof(AdcPair), DMA_HALF_PAIRS, fin);
        if (n_read == 0u) break;

        /* Layer 1: Deterministic DMA + peak isolation [PDF, Sec 3] */
        layer1_process_dma_half(dst, (uint32_t)n_read);
        half_toggle ^= 1u;

        /* Layer 2: Fixed-point feature extraction + classification [PDF, Sec 3] */
        IsolatedPulse p;
        while (layer1_pop_pulse(&p)) {
            PulseFeatures f;
            ClassDecision d;
            layer2_process_pulse(&p, &f, &d);

            uint32_t center = p.start_sample + (p.raw_width_samples >> 1);
            fprintf(fev, "%u,%u,%u,%d,%d,%d,%d,%d,%d,%d,%s,%s,%u,%s\n",
                    (unsigned)p.start_sample, (unsigned)p.end_sample, (unsigned)center,
                    (int)p.ch1_base_q16, (int)p.ch2_base_q16,
                    (int)f.h1_q16, (int)f.width_us_q16, (int)f.eff_w_us_q16,
                    (int)f.opt_ratio_q16, (int)f.vol_fl_q16,
                    layer2_class_name(d.cls), layer2_class_name(d.baseline_cls),
                    (unsigned)d.confidence, d.driver);
        }
    }

    fclose(fin);
    fclose(fev);

    /* Layer 3: System anomaly flags + CRC-protected UART telemetry [PDF, Sec 3, 4] */
    static RunSummary g_summary;
    layer2_finalize_summary(layer1_get_sample_count(),
                            layer1_ch1_fault(), layer1_ch2_fault(), &g_summary);
    uint16_t flags = layer3_evaluate_flags(&g_summary);
    uint32_t frames = layer3_emit_uart_frames(&g_summary, flags, argv[3]);

    char flag_str[96];
    layer3_format_flags(flags, flag_str, sizeof(flag_str));

    size_t total_ram = layer1_static_ram_bytes() + layer2_static_ram_bytes() +
                       layer3_static_ram_bytes() + sizeof(g_summary);

    printf("SUMMARY events=%u rbc=%u rbc_corr=%u plt=%u coinc=%u offaxis=%u unk=%u "
           "mcv_q16=%d rdw_q16=%d mpv_q16=%d coinc_loss_pct=%d "
           "dropped=%u max_q=%u flags=%s clog_us=%u uart_frames=%u ram_bytes=%u\n",
           (unsigned)g_summary.total_events, (unsigned)g_summary.cnt_rbc,
           (unsigned)g_summary.cnt_rbc_corr, (unsigned)g_summary.cnt_plt,
           (unsigned)g_summary.cnt_coinc, (unsigned)g_summary.cnt_off_axis,
           (unsigned)g_summary.cnt_unknown,
           (int)g_summary.mcv_q16, (int)g_summary.rdw_q16, (int)g_summary.mpv_q16,
           (int)g_summary.coinc_loss_pct,
           (unsigned)layer1_get_dropped_count(), (unsigned)layer1_get_max_queue(),
           flag_str, (unsigned)(g_summary.clog_first_sample / 5u),
           (unsigned)frames, (unsigned)total_ram);

    return 0;
}