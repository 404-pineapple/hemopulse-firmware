/*
 * HemoPulse - 3-Task Priority-Preemptive RTOS Host Simulation [PDF, Sec 3, 5]
 * Task Priorities (Mandatory [PDF, Sec 3]):
 *   1. Pulse_ISR_Task  (Highest)  - DMA capture & peak isolation only
 *   2. Classify_Task   (Medium)   - Q16.16 features, classification & histograms
 *   3. Telemetry_Task  (Lowest)   - Flags & CRC-16 UART frames (never blocks L1/L2)
 * Usage: hemopulse_rtos <in.bin> <uart.txt> [stall_start_half] [stall_len_halves]
 */
#include "hemopulse_shared.h"
#include <stdio.h>
#include <stdlib.h>
#include <windows.h>

static FILE      *g_fin = NULL;
static const char *g_uart_path = NULL;
static uint32_t   g_stall_start = 0u;
static uint32_t   g_stall_len   = 0u;
static volatile LONG g_stream_done = 0;

static HANDLE     g_sem_half_ready = NULL;
static HANDLE     g_sem_dma_pace   = NULL;
static HANDLE     g_sem_telem_go   = NULL;
static RunSummary g_summary;
static uint16_t   g_flags = 0u;
static uint32_t   g_uart_frames = 0u;

/* Task 1 (Highest Priority): Layer 1 ONLY — zero classifier calls [PDF, Sec 3, 6] */
static DWORD WINAPI Pulse_ISR_Task(LPVOID arg) {
    (void)arg;
    uint32_t half_toggle = 0u;
    uint32_t half_idx = 0u;

    while (1) {
        AdcPair *dst = layer1_get_dma_half(half_toggle);
        size_t n_read = fread(dst, sizeof(AdcPair), DMA_HALF_PAIRS, g_fin);
        if (n_read == 0u) break;

        layer1_process_dma_half(dst, (uint32_t)n_read);
        half_toggle ^= 1u;

        bool in_stall = (g_stall_len > 0u) &&
                        (half_idx >= g_stall_start) &&
                        (half_idx < (g_stall_start + g_stall_len));
        half_idx++;

        if (!in_stall) {
            /* Normal real-time DMA pacing: wake Layer 2 & wait for next DMA tick */
            ReleaseSemaphore(g_sem_half_ready, 1, NULL);
            WaitForSingleObject(g_sem_dma_pace, INFINITE);
        }
        /* During stall window: Layer 1 keeps pumping DMA halves while Layer 2 is stalled! */
    }

    InterlockedExchange(&g_stream_done, 1);
    ReleaseSemaphore(g_sem_half_ready, 1, NULL);
    return 0;
}

/* Task 2 (Medium Priority): Layer 2 Feature Extraction & Classification [PDF, Sec 3] */
static DWORD WINAPI Classify_Task(LPVOID arg) {
    (void)arg;
    IsolatedPulse p;
    while (1) {
        WaitForSingleObject(g_sem_half_ready, INFINITE);
        while (layer1_pop_pulse(&p)) {
            layer2_process_pulse(&p, NULL, NULL);
        }
        if (InterlockedCompareExchange(&g_stream_done, 0, 0) != 0) {
            while (layer1_pop_pulse(&p)) {
                layer2_process_pulse(&p, NULL, NULL);
            }
            break;
        }
        ReleaseSemaphore(g_sem_dma_pace, 1, NULL);
    }

    layer2_finalize_summary(layer1_get_sample_count(),
                            layer1_ch1_fault(), layer1_ch2_fault(), &g_summary);
    ReleaseSemaphore(g_sem_telem_go, 1, NULL);
    return 0;
}

/* Task 3 (Lowest Priority): Layer 3 Telemetry & CRC UART [PDF, Sec 3] */
static DWORD WINAPI Telemetry_Task(LPVOID arg) {
    (void)arg;
    WaitForSingleObject(g_sem_telem_go, INFINITE);
    Sleep(10); /* Deliberate 10 ms slow UART delay — never blocks L1/L2 [PDF, Sec 3] */
    g_flags = layer3_evaluate_flags(&g_summary);
    g_uart_frames = layer3_emit_uart_frames(&g_summary, g_flags, g_uart_path);
    return 0;
}

int main(int argc, char **argv) {
    if (argc < 3) {
        fprintf(stderr, "Usage: %s <in.bin> <uart.txt> [stall_start] [stall_len]\n", argv[0]);
        return 1;
    }
    g_fin = fopen(argv[1], "rb");
    if (!g_fin) { fprintf(stderr, "Error: cannot open %s\n", argv[1]); return 1; }
    g_uart_path   = argv[2];
    g_stall_start = (argc >= 4) ? (uint32_t)strtoul(argv[3], NULL, 10) : 0u;
    g_stall_len   = (argc >= 5) ? (uint32_t)strtoul(argv[4], NULL, 10) : 0u;

    layer1_init();
    layer2_init(884736);
    layer3_init();

    g_sem_half_ready = CreateSemaphore(NULL, 0, 1024, NULL);
    g_sem_dma_pace   = CreateSemaphore(NULL, 0, 1024, NULL);
    g_sem_telem_go   = CreateSemaphore(NULL, 0, 16, NULL);

    HANDLE t3 = CreateThread(NULL, 0, Telemetry_Task, NULL, CREATE_SUSPENDED, NULL);
    HANDLE t2 = CreateThread(NULL, 0, Classify_Task,  NULL, CREATE_SUSPENDED, NULL);
    HANDLE t1 = CreateThread(NULL, 0, Pulse_ISR_Task, NULL, CREATE_SUSPENDED, NULL);

    /* Enforce mandatory priority hierarchy: L1 > L2 > L3 [PDF, Sec 3] */
    SetThreadPriority(t1, THREAD_PRIORITY_TIME_CRITICAL);
    SetThreadPriority(t2, THREAD_PRIORITY_ABOVE_NORMAL);
    SetThreadPriority(t3, THREAD_PRIORITY_BELOW_NORMAL);

    ResumeThread(t3);
    ResumeThread(t2);
    ResumeThread(t1);

    HANDLE all[3] = { t1, t2, t3 };
    WaitForMultipleObjects(3, all, TRUE, INFINITE);

    CloseHandle(t1); CloseHandle(t2); CloseHandle(t3);
    CloseHandle(g_sem_half_ready); CloseHandle(g_sem_dma_pace); CloseHandle(g_sem_telem_go);
    fclose(g_fin);

    char fbuf[96];
    layer3_format_flags(g_flags, fbuf, sizeof(fbuf));
    printf("RTOS_STALL events=%u dropped=%u max_q=%u stall_halves=%u flags=%s uart_frames=%u\n",
           (unsigned)g_summary.total_events,
           (unsigned)layer1_get_dropped_count(),
           (unsigned)layer1_get_max_queue(),
           (unsigned)g_stall_len, fbuf, (unsigned)g_uart_frames);
    return 0;
}