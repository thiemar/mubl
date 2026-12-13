/* Linker script for tests/hw/sg2002-app: links IMAGE at MUBL_APP_BASE (DDR on licheervnano, or
 * SRAM after µBL) and reserves 1 MiB of DDR RAM when MUBL_SG2002_APP_RAM_BASE is defined so the
 * remaining DDR can be tested destructively. */
#include "board.h"
#include "mubl_config.h"

MEMORY
{
    IMAGE (rwx) : ORIGIN = MUBL_APP_BASE, LENGTH = MUBL_APP_SIZE
#ifdef MUBL_SG2002_APP_RAM_BASE
    RAM (rwx) : ORIGIN = MUBL_SG2002_APP_RAM_BASE, LENGTH = 1024 * 1024 /* remaining DDR reserved for tests */
#else
    RAM (rwx) : ORIGIN = MUBL_RAM_BASE + MUBL_RAM_RESERVED, LENGTH = MUBL_RAM_SIZE - MUBL_RAM_RESERVED
#endif
}
ENTRY(reset_handler)
_estack = ORIGIN(RAM) + LENGTH(RAM);
/* Base address of DDR available for destructive memory tests. */
_test_ddr_base = MAX(0x80000000, ALIGN(MAX(_estack, ORIGIN(IMAGE) + LENGTH(IMAGE)), 1024 * 1024));
SECTIONS
{
    .text : {
        KEEP(*(.image_header))
        KEEP(*(.app_descriptor))
        *(.text*) *(.rodata*) *(.srodata*)
        . = ALIGN(8);
    } > IMAGE
    _sidata = LOADADDR(.data);
    .data : { _sdata = .; *(.data*) *(.sdata*) . = ALIGN(8); _edata = .; } > RAM AT > IMAGE
    .bss : { _sbss = .; *(.bss*) *(.sbss*) *(COMMON) . = ALIGN(8); _ebss = .; } > RAM
    /DISCARD/ : { *(.riscv.attributes) *(.comment) *(.eh_frame*) }
}
