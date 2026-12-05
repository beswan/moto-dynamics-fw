#!/bin/sh
# Builds and runs the C++20 host unit tests. Uses $CXX if set, otherwise c++/g++/clang++.
set -eu
cd "$(dirname "$0")/.."
CXX="${CXX:-}"
if [ -z "$CXX" ]; then
    for c in c++ g++ clang++; do
        if command -v "$c" >/dev/null 2>&1; then CXX="$c"; break; fi
    done
fi
if [ -z "$CXX" ]; then
    echo "No C++ compiler found. Set CXX=/path/to/compiler." >&2
    exit 2
fi
OUT="${TMPDIR:-/tmp}/mdf_tests"
mkdir -p "$OUT"
# shellcheck disable=SC2086
"$CXX" -std=c++20 -Wall -Wextra -Werror -Wpedantic -O2 -g -I . -I src -o "$OUT/test_main" \
    tests/test_main.cpp \
    src/core/dsp.cpp src/core/filter.cpp \
    src/app/dynamics.cpp src/app/imu_decimator.cpp src/app/radar_parser.cpp \
    src/app/render.cpp src/app/speed_tracker.cpp src/app/telemetry.cpp \
    src/drivers/analog_doppler_proc.cpp src/drivers/font5x7.cpp \
    src/drivers/lsm6ds3.cpp src/drivers/ssd1306.cpp -lm
"$OUT/test_main"
