#!/bin/sh
# Counts ARM instructions per prediction step. Needs arm-none-eabi-g++ and qemu-system-arm.
# The code is built for the brain's Cortex-A9; QEMU runs it on an A15 because its A9 has no counter. With
# -icount shift=0, one counted nanosecond is one instruction.
#
# Build code that calls linearize() with -O3. At -O2 GCC keeps the derivative loops rolled, which costs 2.7 times more.
set -e
cd "$(dirname "$0")"
out=$(mktemp -d)
arm-none-eabi-g++ -std=gnu++20 -O3 -mcpu=cortex-a9 -mfpu=neon-fp16 -mfloat-abi=softfp -ffp-contract=off \
    -fno-exceptions -fno-rtti -I../include arm_cost.cpp start.S --specs=rdimon.specs \
    -Wl,-e,bench_start -Wl,-Ttext-segment=0x80010000 -o "$out/arm_cost.elf"
arm-none-eabi-size "$out/arm_cost.elf"
qemu-system-arm -M vexpress-a15 -cpu cortex-a15 -m 64M -nographic -semihosting -icount shift=0 \
    -kernel "$out/arm_cost.elf"
rm -r "$out"
