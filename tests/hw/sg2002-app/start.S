/* The image header µBL checks (initial stack pointer, entry address, 32 bits each), and the entry:
 * µBL has set sp; the application takes the traps, copies .data and clears .bss. */
    .section .image_header, "a"
    .word _estack
    .word reset_handler

    .text
    .balign 4
    .globl reset_handler
reset_handler:
    la t0, app_trap_entry
    csrw mtvec, t0
    la t0, _sidata
    la t1, _sdata
    la t2, _edata
1:  bgeu t1, t2, 2f
    ld t3, 0(t0)
    sd t3, 0(t1)
    addi t0, t0, 8
    addi t1, t1, 8
    j 1b
2:  la t1, _sbss
    la t2, _ebss
3:  bgeu t1, t2, 4f
    sd zero, 0(t1)
    addi t1, t1, 8
    j 3b
4:  call main
5:  j 5b

    .balign 4
app_trap_entry:
    la sp, _estack
    csrr a0, mcause
    csrr a1, mepc
    csrr a2, mtval
    call app_trap
6:  j 6b
