#!/bin/sh
# Counts ARM instructions per controller update. Needs arm-none-eabi-g++ and qemu-system-arm. Same method as
# model/bench/arm_cost.sh: built for the brain's Cortex-A9, run on QEMU's A15, one counted nanosecond per instruction.
set -e
cd "$(dirname "$0")"
out=$(mktemp -d)
arm-none-eabi-g++ -std=gnu++20 -O3 -mcpu=cortex-a9 -mfpu=neon-fp16 -mfloat-abi=softfp -ffp-contract=off \
    -fno-exceptions -fno-rtti -I../include -I../../model/include arm_cost.cpp ../../model/bench/start.S \
    --specs=rdimon.specs -Wl,-e,bench_start -Wl,-Ttext-segment=0x80010000 -o "$out/arm_cost.elf"
arm-none-eabi-size "$out/arm_cost.elf"
qemu-system-arm -M vexpress-a15 -cpu cortex-a15 -m 64M -nographic -semihosting -icount shift=0 \
    -kernel "$out/arm_cost.elf"
rm -r "$out"
