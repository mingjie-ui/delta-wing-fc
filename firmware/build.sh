#!/bin/sh
# 编译固件：生成 build/fw.elf 和 build/fw.bin（烧录后需删除 build/）
set -e
cd "$(dirname "$0")"
mkdir -p build
arm-none-eabi-gcc -mcpu=cortex-m3 -mthumb -Os -Wall -ffreestanding -nostdlib -nostartfiles \
  -T f103.ld startup.c main.c -o build/fw.elf -lm -lgcc
arm-none-eabi-objcopy -O binary build/fw.elf build/fw.bin
echo "build/fw.bin ok"
