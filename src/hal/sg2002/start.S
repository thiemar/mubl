/*
 * µBL on the SG2002: entry points and traps.
 *
 * The boot ROM loads µBL (BL2 of fip.bin) at MUBL_FLASH_BASE and jumps to its first word on the
 * big C906, in machine mode with its caches on.  Reset_Handler runs sg2002_big_main (park.c) on the
 * stack of the park block: the clocks are set, the small C906 is started at mubl_little_entry, the
 * big core trains the DDR and then waits there for jobs.  It runs no C code that uses .data or
 * .bss: the small core owns those and sets them up.
 *
 * mubl_little_entry is µBL's reset vector proper: every reset of the small core (hal_reset)
 * starts here.  Caches: instruction cache on, data cache off, so memory the two cores share needs
 * no cache maintenance and an image written to SRAM is seen as written once the instruction cache
 * is invalidated.
 */
#include "board.h"
#include "mubl_config.h"

#define MXSTATUS 0x7c0
#define MHCR 0x7c1
#define MCOR 0x7c2
#define MXSTATUS_THEADISAEE (1 << 22)       /* T-Head cache and sync instructions */
#define MCOR_INVALIDATE_ALL 0x30013         /* I and D caches, branch history, branch target buffer */
#define MHCR_SMALL 0x71                     /* I-cache, return stack, branch prediction, BTB */

    .section .isr_vector, "ax"
    .option push
    .option norvc
    .globl Reset_Handler
Reset_Handler:
    j 1f
    .word 0, 0, 0, 0, 0, 0, 0               /* the rest of the 32-byte BL2 header */
1:
    .option pop
    csrw mie, zero
    csrci mstatus, 8
    la t0, big_trap
    csrw mtvec, t0
    li sp, MUBL_SG2002_PARK_ADDR + MUBL_SG2002_PARK_SIZE
    call sg2002_big_main
2:  j 2b

    .text
    .balign 4
    .globl mubl_little_entry
mubl_little_entry:
    csrw mie, zero
    csrci mstatus, 8
    la t0, little_trap
    csrw mtvec, t0
    li t0, MXSTATUS_THEADISAEE
    csrs MXSTATUS, t0
    li t0, MCOR_INVALIDATE_ALL
    csrs MCOR, t0
    li t0, MHCR_SMALL
    csrw MHCR, t0
    fence.i
    la sp, _estack
    la t0, _sidata
    la t1, _sdata
    la t2, _edata
3:  bgeu t1, t2, 4f
    lw t3, 0(t0)
    sw t3, 0(t1)
    addi t0, t0, 4
    addi t1, t1, 4
    j 3b
4:  la t1, _sbss
    la t2, _ebss
5:  bgeu t1, t2, 6f
    sw zero, 0(t1)
    addi t1, t1, 4
    j 5b
6:  call main
    j mubl_little_entry

/* A trap on the small core is a fault in µBL: noted in the park block, then µBL restarts. */
    .balign 4
little_trap:
    la sp, _estack
    csrr a0, mcause
    csrr a1, mepc
    csrr a2, mtval
    call sg2002_little_fault
7:  j 7b

/* A trap on the big core ends the job it was running: noted, and back to waiting. */
    .balign 4
big_trap:
    li sp, MUBL_SG2002_PARK_ADDR + MUBL_SG2002_PARK_SIZE
    csrr a0, mcause
    csrr a1, mepc
    csrr a2, mtval
    call sg2002_big_fault
8:  j 8b
