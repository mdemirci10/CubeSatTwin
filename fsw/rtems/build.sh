#!/bin/sh
# Uçuş yazılımını RTEMS/Cortex-A72 (Raspberry Pi 4B) için derler: build/fsw.img
# RTEMS_PREFIX: araç zinciri ve BSP'nin kurulu olduğu klasör (varsayılan ~/rtems/6).
set -eu
cd "$(dirname "$0")"
prefix=${RTEMS_PREFIX:-$HOME/rtems/6}
bsp=raspberrypi4b
cc=$prefix/bin/aarch64-rtems6-gcc
lib=$prefix/aarch64-rtems6/$bsp/lib
[ -x "$cc" ] || { echo "RTEMS araç zinciri yok: $cc" >&2; exit 1; }
[ -d "$lib" ] || { echo "RTEMS BSP'si yok: $lib" >&2; exit 1; }

cargo build --release
mkdir -p build
flags="-mcpu=cortex-a72 -march=armv8-a -O2 -g -Wall -Wextra -ffunction-sections -fdata-sections"
# shellcheck disable=SC2086
"$cc" $flags -B"$lib" -isystem "$lib/include" -qrtems -Wl,--gc-sections \
  init.c build/cargo/aarch64-unknown-none/release/libfsw_rtems.a -o build/fsw.exe
"$prefix/bin/aarch64-rtems6-objcopy" -Obinary build/fsw.exe build/fsw.img
echo "hazır: $(pwd)/build/fsw.img"
