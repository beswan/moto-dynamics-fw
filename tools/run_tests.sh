#!/bin/sh
# Builds and runs the host unit tests. Uses $CC if set, otherwise cc/gcc/clang.
set -eu
cd "$(dirname "$0")/.."
CC="${CC:-}"
if [ -z "$CC" ]; then
    for c in cc gcc clang; do
        if command -v "$c" >/dev/null 2>&1; then CC="$c"; break; fi
    done
fi
if [ -z "$CC" ]; then
    echo "No C compiler found. Set CC=/path/to/compiler (e.g. a 'zig cc' wrapper)." >&2
    exit 2
fi
OUT="${TMPDIR:-/tmp}/mdf_tests"
mkdir -p "$OUT"
# shellcheck disable=SC2086
"$CC" -std=c99 -Wall -Wextra -O1 -g -I src -I config -o "$OUT/test_main" \
    tests/test_main.c \
    src/core/dsp.c src/core/filter.c \
    src/app/dynamics.c src/app/radar_parser.c src/app/render.c src/app/speed_tracker.c \
    src/drivers/font5x7.c -lm
"$OUT/test_main"
