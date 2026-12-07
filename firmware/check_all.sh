#!/bin/bash
# Copyright (c) 2026-, Zeph Leggett.
#
# This file is part of zoompilot and is licensed under the MIT License.
# See the LICENSE.md file in the root directory for more details.
#
# WP6: rebuild the cave and re-run the static checks and the bare-core proofs (1 and 2, plus the negative controls with
# --neg). Revision 2.5: results in results25/, both entries (seed_unit.py is proof 1 of the seed entry), the review
# tools check the seed entry too. The whole-firmware runs (proof 3) are emu/run25.sh (per drive); they take minutes each.
# Long: unit.py and ticks.py at default sizes take tens of minutes each; run with output to a log.
set -euo pipefail
export EPS_SPEC_DIR=${EPS_SPEC_DIR:?set EPS_SPEC_DIR to the spec revision to prove against (eps_angle/spec25)}
cd "$(dirname "$0")"
CAP=${CAP:-${EPS_CAPSTONE_PY:?set EPS_CAPSTONE_PY}}
R=results25
mkdir -p $R/review
./build.sh cave
python3 -I mk_image.py out/cave/cave.bin images/test25_first_drive.bin --cal cal_first_drive | tail -1
$CAP -I review/disasm_check.py out/cave > $R/review/disasm_check.log; tail -1 $R/review/disasm_check.log
python3 -I review/addresses.py out/cave > $R/review/addresses.log; tail -2 $R/review/addresses.log
python3 -I review/annotate.py out/cave
cp out/cave/addresses.txt out/cave/disasm_check.txt review/
(cd emu && python3 -I unit.py ../out/cave --json ../$R/unit.json > ../$R/unit.log 2>&1; tail -1 ../$R/unit.log)
(cd emu && python3 -I seed_unit.py ../out/cave --json ../$R/seed_unit.json > ../$R/seed_unit.log 2>&1; tail -1 ../$R/seed_unit.log)
(cd emu && python3 -I ticks.py ../out/cave --json ../$R/ticks.json > ../$R/ticks.log 2>&1; tail -1 ../$R/ticks.log)
(cd emu && python3 -I cost.py ../out/cave --json ../$R/cost25.json > ../$R/cost25.log 2>&1; tail -4 ../$R/cost25.log)
if [ "${1:-}" = "--neg" ]; then neg/run_all.sh; fi
