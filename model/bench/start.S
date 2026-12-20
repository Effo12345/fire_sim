// Turns the FPU on, then hands over to newlib's semihosting start
    .syntax unified
    .arm
    .global bench_start
    .section .text.bench_start, "ax"
bench_start:
    mrc p15, 0, r0, c1, c0, 2
    orr r0, r0, #0xf00000
    mcr p15, 0, r0, c1, c0, 2
    isb
    mov r0, #0x40000000
    vmsr fpexc, r0
    b _mainCRTStartup
