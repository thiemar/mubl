/* The SG2002 test application: at MUBL_APP_BASE (the DDR on the LicheeRV Nano, else SRAM after
 * µBL).  Its RAM is the board's application RAM in the DDR where there is one, else µBL's RAM
 * after the reserved block (handoff), with the stack at the top (the park block lies above it). */
#include "board.h"
#include "mubl_config.h"

MEMORY
{
    IMAGE (rwx) : ORIGIN = MUBL_APP_BASE, LENGTH = MUBL_APP_SIZE
#ifdef MUBL_SG2002_APP_RAM_BASE
    RAM (rwx) : ORIGIN = MUBL_SG2002_APP_RAM_BASE, LENGTH = 1024 * 1024 /* the rest is for the DDR tests */
#else
    RAM (rwx) : ORIGIN = MUBL_RAM_BASE + MUBL_RAM_RESERVED, LENGTH = MUBL_RAM_SIZE - MUBL_RAM_RESERVED
#endif
}
ENTRY(reset_handler)
_estack = ORIGIN(RAM) + LENGTH(RAM);
/* The DDR tests overwrite everything from here to the end of the DDR. */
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
