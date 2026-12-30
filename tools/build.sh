#!/usr/bin/env bash
# Build the firmware: pinned ESP-SDR + the patch + our receiver.
# Run from an ESP-IDF shell (ESP-IDF commit 25fe69f946311abdaf9ad56591f25fedbc20ac98).
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
SDR="$ROOT/build/esp-sdr"
if [ ! -d "$SDR" ]; then
    git clone https://github.com/ESPARGOS/esp-sdr "$SDR"
fi
cd "$SDR"
git checkout -f "$(cat "$ROOT/firmware/upstream-commit.txt")"
git submodule update --init --recursive
git apply "$ROOT/firmware/esp-sdr.patch"
cp "$ROOT/firmware/src/receiver.c" main/families/c5_c6_c61/receiver.c
idf.py -B build-c6 -DIDF_TARGET=esp32c6 -DSDKCONFIG=build-c6/sdkconfig \
    -DSDKCONFIG_DEFAULTS=sdkconfig.defaults.esp32c6 build
(cd build-c6 && esptool.py --chip esp32c6 merge_bin -o flysky_c6_receiver.bin @flash_args)
echo "Image: $SDR/build-c6/flysky_c6_receiver.bin"
