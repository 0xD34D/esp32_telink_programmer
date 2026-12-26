    .code   16
    .section .vectors, "ax"
    .global __start
    .global __reset
    .extern sws_floader_main

__start:
    .org 0x00
    tj      __reset
    .org 0x02
    .short  0x1234
    .org 0x04
    .long   0x00000000
    .org 0x08
    .ascii  "KNLT"
    .org 0x0C
    .long   0x00880080
    .org 0x10
    tj      __reset
    .org 0x14
    .long   0x00000000
    .org 0x18
    .long   0x00000400
    .org 0x1C
    .long   0x00000000

    .org 0x20
__reset:
    tmovs   r0, #0x13
    tmcsr   r0
    tloadr  r0, _stack_top
    tmov    sp, r0
    tjl     sws_floader_main
1:
    tj      1b

    .align  2
_stack_top: .word 0x00847E80
