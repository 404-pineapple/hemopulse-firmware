/* HemoPulse - ARM Cortex-M4 Linker Script for QEMU MPS2-AN386 [PDF, Sec 5, 6] */
ENTRY(Reset_Handler)

MEMORY
{
    FLASH   (rx)  : ORIGIN = 0x00000000, LENGTH = 256K /* Firmware code + rodata [Assumed] */
    ADC_ROM (r)   : ORIGIN = 0x00100000, LENGTH = 3M   /* Simulated ADC input stream [Assumed] */
    RAM     (rwx) : ORIGIN = 0x20000000, LENGTH = 32K  /* Hard < 32 KB SRAM limit [PDF, Sec 6] */
}

_estack = ORIGIN(RAM) + LENGTH(RAM);

SECTIONS
{
    .text :
    {
        KEEP(*(.isr_vector))
        *(.text*)
        *(.rodata*)
        . = ALIGN(4);
    } > FLASH

    .adc_rom :
    {
        KEEP(*(.adc_rom))
        . = ALIGN(4);
    } > ADC_ROM

    _sidata = LOADADDR(.data);
    .data :
    {
        _sdata = .;
        *(.data*)
        . = ALIGN(4);
        _edata = .;
    } > RAM AT > FLASH

    .bss (NOLOAD) :
    {
        _sbss = .;
        *(.bss*)
        *(COMMON)
        . = ALIGN(4);
        _ebss = .;
        PROVIDE(end = _ebss);
        PROVIDE(_end = _ebss);
    } > RAM
}