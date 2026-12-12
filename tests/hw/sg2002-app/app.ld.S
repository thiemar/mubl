/* The SG2002 test application: at MUBL_APP_BASE in SRAM, RAM after the bootloader's reserved block
 * (handoff), the stack at the top of µBL's RAM (the park block lies above it). */
#include "board.h"
#include "mubl_config.h"

MEMORY
{
    IMAGE (rwx) : ORIGIN = MUBL_APP_BASE, LENGTH = MUBL_APP_SIZE
    RAM (rwx) : ORIGIN = MUBL_RAM_BASE + MUBL_RAM_RESERVED, LENGTH = MUBL_RAM_SIZE - MUBL_RAM_RESERVED
}
ENTRY(reset_handler)
_estack = ORIGIN(RAM) + LENGTH(RAM);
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
