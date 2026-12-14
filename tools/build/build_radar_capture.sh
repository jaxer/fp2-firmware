#!/bin/sh
# Build and prepare a normal-only bench image. File operations only; no device access.
# Usage: tools/build/build_radar_capture.sh KNOWN_GOOD.bin [new-output-directory]
# Inherit DOCKER, FP2_TI_CGT and the ARM toolchain PATH as for the normal builds.
set -eu
if [ "$#" -lt 1 ] || [ "$#" -gt 2 ]; then
    echo "Usage: $0 KNOWN_GOOD.bin [new-output-directory]" >&2
    exit 1
fi
dump=$(cd "$(dirname "$1")" && pwd)/$(basename "$1")
repo=$(cd "$(dirname "$0")/../.." && pwd)
cd "$repo"
out=${2:-.tools/radar-capture}
[ -f "$dump" ] || { echo "Missing known-good NOR dump: $dump" >&2; exit 1; }
[ ! -e "$out" ] || { echo "Choose a new output directory: $out" >&2; exit 1; }
mkdir -p "$out"
raw=${FP2_RADAR_CAPTURE_RAW:-0}
case "$raw" in 0|1) ;; *) echo "FP2_RADAR_CAPTURE_RAW must be 0 or 1" >&2; exit 1 ;; esac
flags="-DFP2_RADAR_CAPTURE -DFP2_RADAR_CAPTURE_RAW=$raw"
# Raw mode needs the smaller ordered kernel; its header records the selection.
if [ "$raw" = 1 ]; then flags="$flags -DFP2_DSS_CAPON_LAGS=0 -DFP2_RADAR_CAPTURE_DYNAMIC_MIN=0"; fi
FP2_DSS_LAYOUT=radar/platform/iwr6843/dss/dss_capture_ti.cmd \
    tools/build/build_radar_dss_ti.sh $flags
cp .tools/radar-dss-ti/dss.out "$out/dss.out"
cp .tools/radar-dss-ti/dss.map "$out/dss.map"
make radar-mss-app MSS_BUILD="$out/mss" MSS_CFLAGS="-O2 $flags"
make radar-bootloader-stage
python3 -m tools.release.pack_radar_image --mss-elf "$out/mss/mss.elf" \
    --dss-elf "$out/dss.out" --bss-from-flash "$dump" --bss-package-offset 0x2d2000 \
    --output "$out/normal.mstr"
python3 tools/bench/radar_capture_prepare.py "$dump" --stage .tools/radar-bootloader/stage.mstr \
    --application "$out/normal.mstr" --output "$out/bench.bin"
echo "Prepared $out/bench.bin; program only with radar held in reset; restore the entire known-good image afterwards."
