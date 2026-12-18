#!/bin/bash
# Copyright (c) 2026-, Zeph Leggett.
#
# This file is part of zoompilot and is licensed under the MIT License.
# See the LICENSE.md file in the root directory for more details.
#
# WP8 8.11 (revision 3.1, proof/criteria_31.md): one dropout test (D1-D4) on the spec and the calibration
# under proof. The test's whole output goes to OUT, then the sha256 of the test files and of the spec files it ran
# on, then "exit N" as the last line (the verdict line "D? PASS ..." / "D? FAIL ..." is the last line before them
# that starts with D). The suite gives the job its deadline; the tests' own pool raises on a dead worker (lib.pmap).
#   run_dropout.sh DROPOUT_DIR SPEC_DIR CAL TEST.py OUT
set -uo pipefail
DD=$(cd "${1:?dropout dir}" && pwd); SPEC=$(cd "${2:?spec dir}" && pwd); CAL=${3:?cal}; T=${4:?test}; OUT=${5:?out}
mkdir -p "$(dirname "$OUT")"
export EPS_SPEC_DIR=$SPEC EPS_DROPOUT_CAL=$CAL REV27=1 PYTHONDONTWRITEBYTECODE=1
PY=${PY:-python3}
cd "$DD"
"$PY" -E -s "$T" > "$OUT.tmp" 2>&1; rc=$?
{ echo "--- inputs"; shasum -a 256 "$T" lib.py criteria_dropout.md d3_ref_spec30.json;
  (cd "$SPEC" && shasum -a 256 consts.py angle_ref_mazda.py cal_sources.py);
  echo "calibration $CAL"; echo "exit $rc"; } >> "$OUT.tmp"
mv "$OUT.tmp" "$OUT"
exit $rc
