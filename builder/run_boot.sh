#!/bin/bash
# Copyright (c) 2026-, Zeph Leggett.
#
# This file is part of zoompilot and is licensed under the MIT License.
# See the LICENSE.md file in the root directory for more details.
#
# WP7 boot acceptance on the emulator for one TEST image built by build_m1.py (spec from EPS_SPEC_DIR):
# integrity negatives, boot with replay vs stock, plain-boot SUM-16 negatives, stale CRC negatives, the UDS F188 read,
# and the corrupt-calibration refusal (loop.py, M1 frames, against the stock image fed the same frames).
# Every emulator run is serial (one emulator process at a time).
# usage: run_boot.sh TEST_IMAGE CAVE_DIR OUTDIR [CAL]   (CAL: the calibration in the image, default cal_first_drive)
#            (CAVE_DIR holds cave.elf; cave.dis is made from it in OUTDIR)
set -uo pipefail
export EPS_SPEC_DIR=${EPS_SPEC_DIR:?set EPS_SPEC_DIR (spec29)}
export PYTHONDONTWRITEBYTECODE=1
IMG=$(cd "$(dirname "$1")" && pwd)/$(basename "$1"); CAVE=$(cd "$2" && pwd); mkdir -p "$3"; O=$(cd "$3" && pwd)
HERE=$(cd "$(dirname "$0")" && pwd); EA=$(dirname "$HERE"); FWE=${BOOT_FWE:-$EA/firmware/emu}   # revision 2.8: the suite sets BOOT_FWE to its harness
STOCK=${EPS_STOCK_IMAGE:?set EPS_STOCK_IMAGE}   # your own backup; also EPS_STOCK_SRAM, EPS_STOCK_EEPROM, SH2A_EMU
CAL=${4:-cal_first_drive}
SEG=${EPS_DRIVES_DIR:?set EPS_DRIVES_DIR}/279.pkl
TC=${SH_TC:?set SH_TC}/bin/sh-elf-
echo "spec $EPS_SPEC_DIR consts.py sha256 $(shasum -a 256 "$EPS_SPEC_DIR/consts.py" | cut -d' ' -f1)"
echo "image $IMG sha256 $(shasum -a 256 "$IMG" | cut -d' ' -f1)"
mkdir -p "$O/cave_build" "$O/loop"
"${TC}objdump" -d -z "$CAVE/cave.elf" > "$O/cave_build/cave.dis"
cp "$CAVE/cave.nm" "$O/cave_build/" 2>/dev/null || true
python3 -I "$HERE/boot_accept.py" variants "$IMG" "$O/variants" | tail -1
V=$O/variants/TEST-ONLY-NOT-FOR-CAR_neg
# 1. boot with replay, 13 s, stock and test (CRC A/B checked by the background task, no fault bit)
python3 -I "$HERE/boot_accept.py" boot "$STOCK" "$IMG" --ms 13000 --json "$O/boot_stock_test_13s.json" > "$O/boot_stock_test_13s.log" 2>&1
# 2. plain boot, SUM-16: stock and test pass; cave flips (main and seed trampoline), calibration flip, stale sum hang
python3 -I "$HERE/boot_accept.py" boot "$STOCK" "$IMG" "${V}_cave_flip.bin" "${V}_cave_flip_seed.bin" "${V}_cal_flip.bin" "${V}_stale_sum.bin" --plain --ms 2000 \
  --json "$O/plain_sum.json" > "$O/plain_sum.log" 2>&1
# 3. stale CRC block B (word only, and data changed with the sum re-sealed): fault bit 0x20000000 set
python3 -I "$HERE/boot_accept.py" boot "${V}_stale_crc_b.bin" "${V}_stale_crc_b_data.bin" --ms 13000 \
  --json "$O/stale_crc_b.json" > "$O/stale_crc_b.log" 2>&1
# 4. UDS ReadDataByIdentifier F188 on stock and test
python3 -I "$HERE/boot_accept.py" boot "$STOCK" "$IMG" --ms 3000 --uds-at 2.0 --json "$O/uds_f188.json" > "$O/uds_f188.log" 2>&1
# 5. corrupt calibration (re-sealed, CAL_ID not updated): the cave refuses (CAL_INVALID), slot stays 0
cd "$FWE"
python3 -I loop.py "${V}_cal_corrupt_resealed.bin" "$O/loop/cal_corrupt_m1good.pkl" --seg "$SEG" --m1 good --dur 46 --cal "$CAL" \
  --build "$O/cave_build" > "$O/loop/cal_corrupt_m1good.log" 2>&1
python3 -I loop.py "$IMG" "$O/loop/test_m1good.pkl" --seg "$SEG" --m1 good --dur 46 --cal "$CAL" --build "$O/cave_build" \
  > "$O/loop/test_m1good.log" 2>&1
python3 -I loop.py "$STOCK" "$O/loop/stock_m1good.pkl" --seg "$SEG" --m1 good --dur 46 --no-spec > "$O/loop/stock_m1good.log" 2>&1
python3 -I "$HERE/boot_accept.py" loopsum "$O/loop/stock_m1good.pkl" "$O/loop/cal_corrupt_m1good.pkl" "$O/loop/test_m1good.pkl" \
  > "$O/loopsum_cal_corrupt.json" 2> "$O/loopsum.log"
echo "done: $O"
