#!/bin/bash
# Copyright (c) 2026-, Zeph Leggett.
#
# This file is part of zoompilot and is licensed under the MIT License.
# See the LICENSE.md file in the root directory for more details.
#
# WP8, revision 3.2 profile (proof/criteria_32.md U1): prepare the mutant directory the suite reads
# (suite.NEG_DIR, default proof/out/neg32, or WP8_NEG_DIR): _plain (the 3.2 sources unedited; must reproduce cave.bin
# b83708f0) and every control of firmware/neg/apply.py whose edit applies to the 3.2 sources (the 3.1 set plus
# --rev32: the fast frame's ID and the four P1 controls), each by build_neg.sh. A control whose anchor no longer occurs
# in the sources is not built; it is listed in NOT_APPLICABLE.txt with the reason, and the suite reports the list.
# Builds only; runs nothing. Needs SH_TC and EPS_SPEC_DIR (spec30, at revision 3.2 with P1). A copy of build_neg31.sh
# with the 3.2 pins.
#   build_neg32.sh [PARALLEL]       (PARALLEL defaults to 3)
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
EA=$(dirname "$HERE")
: "${EPS_SPEC_DIR:?set EPS_SPEC_DIR to spec30}" "${SH_TC:?set SH_TC}"
grep -q "^REV32_TRIM = True" "$EPS_SPEC_DIR/consts.py" || { echo "EPS_SPEC_DIR is not spec 3.2 with P1"; exit 2; }
SRC=$EA/firmware/cave
APPLY=$EA/firmware/neg/apply.py
OUT=${WP8_NEG_DIR:-$HERE/out/neg32}
PIN_SHA=b83708f0b3c2ed3b719a09adf31cee452c27578f6fddece04eccf8f2572acc96
J=${1:-3}
export NEG_EXTRA_CFLAGS="-fno-jump-tables"   # as firmware/build.sh
mkdir -p "$OUT"
bash "$HERE/build_neg.sh" "$SRC" "$APPLY" cave "$OUT/_plain" > /dev/null
[ "$(shasum -a 256 "$OUT/_plain/cave.bin" | cut -d' ' -f1)" = "$PIN_SHA" ] || { echo "_plain does not reproduce cave b83708f0"; exit 1; }
: > "$OUT/NOT_APPLICABLE.txt"
one() {
  if ! bash "$HERE/build_neg.sh" "$SRC" "$APPLY" "$1" "$OUT/$1" > "$OUT/.$1.log" 2>&1; then
    echo "$1 | $(grep -m1 -E 'pattern occurs|error' "$OUT/.$1.log" | cut -c1-220)" >> "$OUT/NOT_APPLICABLE.txt"
    rm -rf "${OUT:?}/$1"
  fi
  rm -f "$OUT/.$1.log"
}
export -f one; export HERE SRC APPLY OUT
python3 -I "$APPLY" --list | tr ' ' '\n' > "$OUT/.names"
xargs -P "$J" -n 1 bash -c 'one "$0"' < "$OUT/.names"
rm -f "$OUT/.names"
sort -o "$OUT/NOT_APPLICABLE.txt" "$OUT/NOT_APPLICABLE.txt"
echo "$(ls -d "$OUT"/neg_* | wc -l | tr -d ' ') mutants and _plain in $OUT; $(wc -l < "$OUT/NOT_APPLICABLE.txt" | tr -d ' ') not applicable"
