#!/bin/sh
# Configures and builds the firmware (RP2350, Cortex-M33).
#
# Requirements: arm-none-eabi-gcc, CMake >= 3.20, Ninja, Python 3 and the
# Raspberry Pi Pico SDK (https://github.com/raspberrypi/pico-sdk, tested with
# 2.3.1). Point PICO_SDK_PATH at the SDK checkout, e.g.:
#   PICO_SDK_PATH=../pico-sdk tools/build.sh
set -eu
cd "$(dirname "$0")/.."
: "${PICO_SDK_PATH:?set PICO_SDK_PATH to the pico-sdk checkout}"
BUILD_DIR="${BUILD_DIR:-build}"
cmake -S . -B "$BUILD_DIR" -G Ninja \
    -DPICO_SDK_PATH="$PICO_SDK_PATH" \
    -DPICO_BOARD=pico2 \
    -DCMAKE_BUILD_TYPE="${CMAKE_BUILD_TYPE:-Release}" "$@"
cmake --build "$BUILD_DIR"
echo
echo "Flash image: $BUILD_DIR/moto-dynamics-fw.uf2 (copy onto the RP2350 USB drive)"
