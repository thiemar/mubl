/*
 * µBL linker script, run through the C preprocessor with the board's configuration.
 * The bootloader's RAM starts after the reserved block (application vectors on Cortex-M0, the
 * AP_Periph structure, the handoff block) so start-up never clears what the application left.
 */
#include "board.h"
#include "mubl_config.h"

#ifdef MUBL_MEASURE
#define FLASH_LENGTH 0x40000           /* tools/sizes.py: report the size even when it would not fit */
#else
#define FLASH_LENGTH MUBL_BL_SIZE
#endif

MEMORY
{
    FLASH (rx) : ORIGIN = MUBL_FLASH_BASE, LENGTH = FLASH_LENGTH
    RAM (rwx) : ORIGIN = MUBL_RAM_BASE + MUBL_RAM_RESERVED, LENGTH = MUBL_RAM_SIZE - MUBL_RAM_RESERVED
}

ENTRY(Reset_Handler)
_estack = ORIGIN(RAM) + LENGTH(RAM);

SECTIONS
{
    .isr_vector : { KEEP(*(.isr_vector)) } > FLASH
    .text : {
        *(.text*)
        *(.rodata*)
        *(.srodata*)
        . = ALIGN(4);
    } > FLASH
    .ARM.exidx : { *(.ARM.exidx*) } > FLASH
    _sidata = LOADADDR(.data);
    .data : {
        . = ALIGN(4);
        _sdata = .;
        *(.data*)
        *(.sdata*)
        . = ALIGN(4);
        _edata = .;
    } > RAM AT > FLASH
    .bss (NOLOAD) : {
        . = ALIGN(4);
        _sbss = .;
        *(.bss*)
        *(.sbss*)
        *(COMMON)
        . = ALIGN(4);
        _ebss = .;
    } > RAM
    /DISCARD/ : { *(.ARM.attributes) *(.riscv.attributes) *(.comment) *(.eh_frame*) }
}

ASSERT(_estack - _ebss >= MUBL_MIN_STACK, "less than MUBL_MIN_STACK bytes left for the stack")
#if MUBL_RISCV
/* SG2002: the application follows µBL in the SRAM, or lies in the DDR at 0x80000000 (and one that
 * travels in fip.bin waits in a staging window after µBL until the big core copies it there).  The
 * big core's park block (stack and job queue) lies outside µBL, the application, the staging
 * window and µBL's RAM. */
ASSERT(MUBL_APP_BASE == MUBL_FLASH_BASE + MUBL_BL_SIZE || MUBL_APP_BASE >= 0x80000000,
       "the application must follow the bootloader or lie in the DDR")
ASSERT(MUBL_SG2002_PARK_ADDR >= MUBL_RAM_BASE + MUBL_RAM_SIZE || MUBL_SG2002_PARK_ADDR + MUBL_SG2002_PARK_SIZE <= MUBL_RAM_BASE,
       "the park block overlaps the RAM")
ASSERT(MUBL_SG2002_PARK_ADDR >= MUBL_FLASH_BASE + MUBL_BL_SIZE || MUBL_SG2002_PARK_ADDR + MUBL_SG2002_PARK_SIZE <= MUBL_FLASH_BASE,
       "the park block overlaps the bootloader")
ASSERT(MUBL_SG2002_PARK_ADDR >= MUBL_APP_BASE + MUBL_APP_SIZE || MUBL_SG2002_PARK_ADDR + MUBL_SG2002_PARK_SIZE <= MUBL_APP_BASE,
       "the park block overlaps the application")
#ifdef MUBL_SG2002_STAGE_ADDR
ASSERT(MUBL_SG2002_STAGE_ADDR >= MUBL_FLASH_BASE + MUBL_BL_SIZE &&
       MUBL_SG2002_STAGE_ADDR + MUBL_SG2002_STAGE_SIZE <= MUBL_RAM_BASE &&
       MUBL_SG2002_STAGE_ADDR + MUBL_SG2002_STAGE_SIZE <= MUBL_SG2002_PARK_ADDR,
       "the staging window must lie between µBL and its RAM, below the park block")
#endif
#else
ASSERT(MUBL_APP_BASE == MUBL_FLASH_BASE + MUBL_BL_SIZE, "the application must follow the bootloader")
#endif
