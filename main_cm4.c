/*
 * HemoPulse - Bare-Metal ARM Cortex-M4 Firmware for QEMU MPS2-AN386 [PDF, Sec 5]
 * Pure C, zero FPU/float, static allocation only [PDF, Sec 5, 6, 10, 11].
 */
#include "hemopulse_shared.h"
#include <string.h>

/* Linker symbols */
extern uint32_t _estack, _sidata, _sdata, _edata, _sbss, _ebss;

/* Simulated ADC input embedded in separate .adc_rom section (0 bytes SRAM) [Assumed] */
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

/* MPS2-AN386 CMSDK APB UART0 Registers [Assumed board map] */
#define UART0_DATA    (*(volatile uint32_t *)0x40004000u)
#define UART0_STATE   (*(volatile uint32_t *)0x40004004u)
#define UART0_CTRL    (*(volatile uint32_t *)0x40004008u)
#define UART0_BAUDDIV (*(volatile uint32_t *)0x40004010u)

static void uart0_init(void) {
    UART0_BAUDDIV = 16u;
    UART0_CTRL    = 1u; /* TX enable */
}

static void uart0_puts(const char *s) {
    while (*s) {
        while (UART0_STATE & 1u) {} /* Wait until TX FIFO not full */
        UART0_DATA = (uint32_t)(uint8_t)(*s++);
    }
}

static void qemu_exit(void) {
    /* ARM Thumb semihosting SYS_EXIT (cleanly terminates QEMU) */
    register uint32_t r0 __asm__("r0") = 0x18u;
    register uint32_t r1 __asm__("r1") = 0x20026u;
    __asm__ volatile ("bkpt #0xAB" : : "r"(r0), "r"(r1) : "memory");
    while (1) {}
}

/* Static buffers (zero heap / zero large stack allocations) [PDF, Sec 6, 10] */
static IsolatedPulse g_pulse;
static RunSummary    g_summary;

int main(void) {
    uart0_init();
    layer1_init();
    layer2_init(884736); /* 13.5 counts/fL in Q16.16 [Assumed] */
    layer3_init();

    const uint32_t total_pairs = (uint32_t)(k_adc_stream_end - k_adc_stream_start);
    uint32_t offset = 0u;
    uint32_t half_toggle = 0u;

    /* Feed dual-channel 5 MSPS stream through DMA double buffer [PDF, Sec 3, 5] */
    while (offset < total_pairs) {
        uint32_t chunk = total_pairs - offset;
        if (chunk > DMA_HALF_PAIRS) chunk = DMA_HALF_PAIRS;

        AdcPair *dst = layer1_get_dma_half(half_toggle);
        memcpy(dst, &k_adc_stream_start[offset], chunk * sizeof(AdcPair));
        offset += chunk;

        /* Layer 1: Pulse capture & isolation */
        layer1_process_dma_half(dst, chunk);
        half_toggle ^= 1u;

        /* Layer 2: Fixed-point feature extraction & classification */
        while (layer1_pop_pulse(&g_pulse)) {
            layer2_process_pulse(&g_pulse, NULL, NULL);
        }
    }

    /* Layer 3: Compound flags & CRC-16 UART0 telemetry [PDF, Sec 3, 4] */
    layer2_finalize_summary(layer1_get_sample_count(),
                            layer1_ch1_fault(), layer1_ch2_fault(), &g_summary);
    uint16_t flags = layer3_evaluate_flags(&g_summary);
    layer3_emit_uart_cb(&g_summary, flags, uart0_puts);

    return 0;
}

/* Bare-metal Cortex-M4 Reset Handler & Vector Table [PDF, Sec 5] */
void Default_Handler(void) { while (1) {} }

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
    (uint32_t)Default_Handler, /* NMI */
    (uint32_t)Default_Handler, /* HardFault */
    (uint32_t)Default_Handler, /* MemManage */
    (uint32_t)Default_Handler, /* BusFault */
    (uint32_t)Default_Handler, /* UsageFault */
    0u, 0u, 0u, 0u,
    (uint32_t)Default_Handler, /* SVCall */
    (uint32_t)Default_Handler, /* DebugMon */
    0u,
    (uint32_t)Default_Handler, /* PendSV */
    (uint32_t)Default_Handler  /* SysTick */
};