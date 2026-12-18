#!/bin/bash
# Copyright (c) 2026-, Zeph Leggett.
#
# This file is part of zoompilot and is licensed under the MIT License.
# See the LICENSE.md file in the root directory for more details.
#
# WP8, revision 3.1 profile (proof/criteria_31.md U1): prepare the mutant directory the suite reads
# (suite.NEG_DIR, default proof/out/neg31, or WP8_NEG_DIR): _plain (the 3.1 sources unedited; must reproduce cave.bin
# 1b70b75d) and every control of firmware/neg/apply.py whose edit applies to the 3.1 sources (the 3.0 set plus
# --rev31), each by build_neg.sh. A control whose anchor no longer occurs in the sources (the code it mutates was
# removed in 2.7 to 2.9) is not built; it is listed in NOT_APPLICABLE.txt with the reason, and the suite reports the
# list. Builds only; runs nothing. Needs SH_TC and EPS_SPEC_DIR (spec30, at revision 3.1).
#   build_neg31.sh [PARALLEL]       (PARALLEL defaults to 3)
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
EA=$(dirname "$HERE")
: "${EPS_SPEC_DIR:?set EPS_SPEC_DIR to spec30}" "${SH_TC:?set SH_TC}"
grep -q "^REV31 = True" "$EPS_SPEC_DIR/consts.py" || { echo "EPS_SPEC_DIR is not spec 3.1"; exit 2; }
SRC=$EA/firmware/cave
APPLY=$EA/firmware/neg/apply.py
OUT=${WP8_NEG_DIR:-$HERE/out/neg31}
PIN_SHA=1b70b75d3a7af49b20468e77f957119013fd902b98296f11e8497d67da042aaf
J=${1:-3}
export NEG_EXTRA_CFLAGS="-fno-jump-tables"   # as firmware/build.sh
mkdir -p "$OUT"
bash "$HERE/build_neg.sh" "$SRC" "$APPLY" cave "$OUT/_plain" > /dev/null
[ "$(shasum -a 256 "$OUT/_plain/cave.bin" | cut -d' ' -f1)" = "$PIN_SHA" ] || { echo "_plain does not reproduce cave 1b70b75d"; exit 1; }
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
