/*
 * HemoPulse - ARM Cortex-M4 + Real FreeRTOS Firmware for QEMU MPS2-AN386 [PDF, Sec 3, 5]
 * Pure C, zero FPU/float, 100% static allocation (zero heap) [PDF, Sec 6, 10, 11].
 */
#include "hemopulse_shared.h"
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"
#include <stdio.h>
#include <string.h>

/* Linker symbols & FreeRTOS Cortex-M exception handlers */
extern uint32_t _estack, _sidata, _sdata, _edata, _sbss, _ebss;
extern void SVC_Handler(void);
extern void PendSV_Handler(void);
extern void SysTick_Handler(void);

/* Simulated ADC input stream in separate .adc_rom section (0 bytes SRAM) [Assumed] */
__asm__(
    ".section .adc_rom, \"a\"\n"
    ".balign 4\n"
    ".global k_adc_stream_start\n"
    "k_adc_stream_start:\n"
    ".incbin \"dataset/compound_high_clog.bin\"\n"
    ".global k_adc_stream_end\n"
    "k_adc_stream_end:\n"
);
extern const AdcPair k_adc_stream_start[];
extern const AdcPair k_adc_stream_end[];

/* MPS2-AN386 CMSDK APB UART0 Registers [Assumed] */
#define UART0_DATA    (*(volatile uint32_t *)0x40004000u)
#define UART0_STATE   (*(volatile uint32_t *)0x40004004u)
#define UART0_CTRL    (*(volatile uint32_t *)0x40004008u)
#define UART0_BAUDDIV (*(volatile uint32_t *)0x40004010u)

/* Static FreeRTOS Task Priorities (Mandatory: L1 > L2 > L3) [PDF, Sec 3] */
#define PRIO_PULSE_ISR   (tskIDLE_PRIORITY + 3u)
#define PRIO_CLASSIFY    (tskIDLE_PRIORITY + 2u)
#define PRIO_TELEMETRY   (tskIDLE_PRIORITY + 1u)

/* Static Stack Sizes in 32-bit Words [Assumed] */
#define STACK_PULSE_W    256u  /* 1,024 B */
#define STACK_CLASSIFY_W 256u  /* 1,024 B */
#define STACK_TELEM_W    512u  /* 2,048 B */

/* Deliberate Layer-2 Stall Window inside QEMU to prove L1 immunity [PDF, Sec 3, 6] [Assumed] */
#define STALL_START_HALF 100u
#define STALL_LEN_HALVES 12u   /* 12 DMA halves = ~614 us stall */

static void uart0_init(void) {
    UART0_BAUDDIV = 16u;
    UART0_CTRL    = 1u;
}

static void uart0_puts(const char *s) {
    while (*s) {
        while (UART0_STATE & 1u) {}
        UART0_DATA = (uint32_t)(uint8_t)(*s++);
    }
}

static void qemu_exit(void) {
    register uint32_t r0 __asm__("r0") = 0x18u;
    register uint32_t r1 __asm__("r1") = 0x20026u;
    __asm__ volatile ("bkpt #0xAB" : : "r"(r0), "r"(r1) : "memory");
    while (1) {}
}

void vAssertCalled(const char *file, int line) {
    char msg[128];
    snprintf(msg, sizeof(msg), "FREERTOS_ASSERT %s:%d\r\n", file, line);
    uart0_puts(msg);
    qemu_exit();
}

void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName) {
    (void)xTask;
    uart0_puts("STACK_OVERFLOW: ");
    uart0_puts(pcTaskName);
    uart0_puts("\r\n");
    qemu_exit();
}

/* Required FreeRTOS Static Idle Task Memory (Zero Heap) [PDF, Sec 10] */
static StaticTask_t g_idle_tcb;
static StackType_t  g_idle_stack[configMINIMAL_STACK_SIZE];

void vApplicationGetIdleTaskMemory(StaticTask_t **ppxIdleTaskTCBBuffer,
                                   StackType_t **ppxIdleTaskStackBuffer,
                                   configSTACK_DEPTH_TYPE *pulIdleTaskStackSize) {
    *ppxIdleTaskTCBBuffer   = &g_idle_tcb;
    *ppxIdleTaskStackBuffer = g_idle_stack;
    *pulIdleTaskStackSize   = configMINIMAL_STACK_SIZE;
}

/* Static Task TCBs, Stacks & Semaphores (Zero Heap) [PDF, Sec 6, 10] */
static StaticTask_t      g_tcb_pulse, g_tcb_classify, g_tcb_telem;
static StackType_t       g_stk_pulse[STACK_PULSE_W];
static StackType_t       g_stk_classify[STACK_CLASSIFY_W];
static StackType_t       g_stk_telem[STACK_TELEM_W];
static TaskHandle_t      g_h_pulse, g_h_classify, g_h_telem;

static StaticSemaphore_t g_sb_l2_wake, g_sb_dma_pace, g_sb_telem_wake;
static SemaphoreHandle_t g_sem_l2_wake, g_sem_dma_pace, g_sem_telem_wake;

static volatile uint32_t g_stream_done = 0u;
static IsolatedPulse     g_pulse_work;
static RunSummary        g_summary;

/* ============================================================================
 * TASK 1 (HIGHEST PRIORITY): Pulse_ISR_Task — Layer 1 ONLY [PDF, Sec 3, 6]
 * ============================================================================ */
static void Pulse_ISR_Task(void *arg) {
    (void)arg;
    const uint32_t total_pairs = (uint32_t)(k_adc_stream_end - k_adc_stream_start);
    uint32_t offset = 0u;
    uint32_t half_toggle = 0u;
    uint32_t half_idx = 0u;

    while (offset < total_pairs) {
        uint32_t chunk = total_pairs - offset;
        if (chunk > DMA_HALF_PAIRS) chunk = DMA_HALF_PAIRS;

        AdcPair *dst = layer1_get_dma_half(half_toggle);
        memcpy(dst, &k_adc_stream_start[offset], chunk * sizeof(AdcPair));
        offset += chunk;

        layer1_process_dma_half(dst, chunk);
        half_toggle ^= 1u;

        bool in_stall = (half_idx >= STALL_START_HALF) &&
                        (half_idx < (STALL_START_HALF + STALL_LEN_HALVES));
        half_idx++;

        if (!in_stall) {
            /* Normal real-time cadence: wake Layer 2 & yield until next DMA half */
            xSemaphoreGive(g_sem_l2_wake);
            xSemaphoreTake(g_sem_dma_pace, portMAX_DELAY);
        }
        /* During stall window: highest-priority L1 keeps pumping while L2 is preempted! */
    }

    g_stream_done = 1u;
    xSemaphoreGive(g_sem_l2_wake);
    vTaskSuspend(NULL); /* Keep TCB alive for stack high-water mark audit */
}

/* ============================================================================
 * TASK 2 (MEDIUM PRIORITY): Classify_Task — Layer 2 Q16.16 [PDF, Sec 3, 6]
 * ============================================================================ */
static void Classify_Task(void *arg) {
    (void)arg;
    while (1) {
        xSemaphoreTake(g_sem_l2_wake, portMAX_DELAY);
        while (layer1_pop_pulse(&g_pulse_work)) {
            layer2_process_pulse(&g_pulse_work, NULL, NULL);
        }
        if (g_stream_done != 0u) {
            while (layer1_pop_pulse(&g_pulse_work)) {
                layer2_process_pulse(&g_pulse_work, NULL, NULL);
            }
            break;
        }
        xSemaphoreGive(g_sem_dma_pace);
    }

    layer2_finalize_summary(layer1_get_sample_count(),
                            layer1_ch1_fault(), layer1_ch2_fault(), &g_summary);
    xSemaphoreGive(g_sem_telem_wake);
    vTaskSuspend(NULL);
}

/* ============================================================================
 * TASK 3 (LOWEST PRIORITY): Telemetry_Task — Layer 3 CRC UART [PDF, Sec 3]
 * ============================================================================ */
static void Telemetry_Task(void *arg) {
    (void)arg;
    xSemaphoreTake(g_sem_telem_wake, portMAX_DELAY);

    /* Real FreeRTOS tick delay proves SysTick timer + scheduler are active */
    vTaskDelay(pdMS_TO_TICKS(5));

    uint16_t flags = layer3_evaluate_flags(&g_summary);
    layer3_emit_uart_cb(&g_summary, flags, uart0_puts);

    /* Report FreeRTOS priorities, stall-test queue depth, zero drops & stack HWM [PDF, Sec 10] */
    uint32_t hwm_l1_b = (uint32_t)uxTaskGetStackHighWaterMark(g_h_pulse) * 4u;
    uint32_t hwm_l2_b = (uint32_t)uxTaskGetStackHighWaterMark(g_h_classify) * 4u;
    uint32_t hwm_l3_b = (uint32_t)uxTaskGetStackHighWaterMark(g_h_telem) * 4u;

    char info[192];
    snprintf(info, sizeof(info),
             "FREERTOS_OK prio=%u>%u>%u ticks=%u dropped=%u max_q=%u "
             "hwm_free_B=%u/%u/%u heap_B=0\r\n",
             (unsigned)uxTaskPriorityGet(g_h_pulse),
             (unsigned)uxTaskPriorityGet(g_h_classify),
             (unsigned)uxTaskPriorityGet(g_h_telem),
             (unsigned)xTaskGetTickCount(),
             (unsigned)layer1_get_dropped_count(),
             (unsigned)layer1_get_max_queue(),
             (unsigned)hwm_l1_b, (unsigned)hwm_l2_b, (unsigned)hwm_l3_b);
    uart0_puts(info);

    qemu_exit();
}

int main(void) {
    uart0_init();
    layer1_init();
    layer2_init(884736); /* 13.5 counts/fL in Q16.16 [Assumed] */
    layer3_init();

    g_sem_l2_wake    = xSemaphoreCreateBinaryStatic(&g_sb_l2_wake);
    g_sem_dma_pace   = xSemaphoreCreateBinaryStatic(&g_sb_dma_pace);
    g_sem_telem_wake = xSemaphoreCreateBinaryStatic(&g_sb_telem_wake);

    g_h_pulse = xTaskCreateStatic(
        Pulse_ISR_Task, "Pulse_ISR", STACK_PULSE_W, NULL, PRIO_PULSE_ISR, g_stk_pulse, &g_tcb_pulse);
    g_h_classify = xTaskCreateStatic(
        Classify_Task, "Classify", STACK_CLASSIFY_W, NULL, PRIO_CLASSIFY, g_stk_classify, &g_tcb_classify);
    g_h_telem = xTaskCreateStatic(
        Telemetry_Task, "Telemetry", STACK_TELEM_W, NULL, PRIO_TELEMETRY, g_stk_telem, &g_tcb_telem);

    vTaskStartScheduler();
    while (1) {}
}

void HardFault_Handler(void) { uart0_puts("HARDFAULT\r\n"); qemu_exit(); }
void Default_Handler(void)   { uart0_puts("DEFAULT_IRQ\r\n"); qemu_exit(); }

void Reset_Handler(void) {
    uint32_t *src = &_sidata;
    uint32_t *dst = &_sdata;
    while (dst < &_edata) *dst++ = *src++;
    dst = &_sbss;
    while (dst < &_ebss) *dst++ = 0u;
    main();
    qemu_exit();
}

__attribute__((section(".isr_vector"), used))
const uint32_t g_vectors[16] = {
    (uint32_t)&_estack,
    (uint32_t)Reset_Handler,
    (uint32_t)Default_Handler,   /* NMI */
    (uint32_t)HardFault_Handler, /* HardFault */
    (uint32_t)Default_Handler,   /* MemManage */
    (uint32_t)Default_Handler,   /* BusFault */
    (uint32_t)Default_Handler,   /* UsageFault */
    0u, 0u, 0u, 0u,
    (uint32_t)SVC_Handler,       /* FreeRTOS vPortSVCHandler */
    (uint32_t)Default_Handler,   /* DebugMon */
    0u,
    (uint32_t)PendSV_Handler,    /* FreeRTOS xPortPendSVHandler */
    (uint32_t)SysTick_Handler    /* FreeRTOS xPortSysTickHandler */
};