/* mtf load accepts a Thumb executable in the first 4 KiB of GD32E230 SRAM. */
ENTRY(Reset_Handler)
MEMORY { SRAM (rwx) : ORIGIN = 0x20000000, LENGTH = 4K }
PHDRS { code PT_LOAD FLAGS(5); data PT_LOAD FLAGS(6); }
_estack = ORIGIN(SRAM) + LENGTH(SRAM);

SECTIONS
{
    .vectors ORIGIN(SRAM) : { KEEP(*(.isr_vector)) } > SRAM :code
    .text : { *(.text*) *(.rodata*) . = ALIGN(4); } > SRAM :code
    .data : {
        _sdata = .; *(.data*) . = ALIGN(4); _edata = .;
    } > SRAM :data
    _sidata = LOADADDR(.data);
    .bss (NOLOAD) : {
        _sbss = .; *(.bss*) *(COMMON) . = ALIGN(4); _ebss = .;
    } > SRAM :data
    ASSERT(_estack - _ebss >= 512, "less than 512 bytes left for the stack")
    /* Give mtf load a zero-fill segment that covers the stack as well as BSS. */
    .stack (NOLOAD) : { . = ABSOLUTE(_estack); } > SRAM :data
    /DISCARD/ : { *(.note*) *(.comment) }
}
