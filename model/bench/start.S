// Turns the FPU and a flat MMU map on, then hands over to newlib's semihosting start. With the MMU off all memory
// is strongly ordered and the unaligned stores GCC emits for the A9 fault.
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

    // 1 MB sections, RAM from 0x80000000 normal memory, the rest device
    ldr r0, =ttb
    mov r1, #0
1:  cmp r1, #0x800
    ldrlo r2, =0x0c06
    ldrhs r2, =0x1c0e
    orr r2, r2, r1, lsl #20
    str r2, [r0, r1, lsl #2]
    add r1, r1, #1
    cmp r1, #0x1000
    bne 1b

    mov r1, #0
    mcr p15, 0, r1, c2, c0, 2
    mcr p15, 0, r0, c2, c0, 0
    ldr r1, =0x55555555
    mcr p15, 0, r1, c3, c0, 0
    mov r1, #0
    mcr p15, 0, r1, c8, c7, 0
    dsb
    isb
    mrc p15, 0, r1, c1, c0, 0
    bic r1, r1, #0x2
    orr r1, r1, #0x1
    mcr p15, 0, r1, c1, c0, 0
    isb
    b _mainCRTStartup

    .section .data.ttb, "aw"
    .balign 16384
ttb:
    .space 16384
