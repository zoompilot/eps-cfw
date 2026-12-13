#!/bin/bash
# Copyright (c) 2026-, Zeph Leggett.
#
# This file is part of zoompilot and is licensed under the MIT License.
# See the LICENSE.md file in the root directory for more details.
#
# WP8 8.10 (revision 2.8, proof/criteria_28.md, owner-approved 2026-12-11): the 2.8
# self-check and hand-rule studies on the spec, one after another (each uses at most 4 worker processes), each output
# to OUT/<name>.txt, then OUT/sha256.txt (the study scripts and the spec files they ran on) and OUT/done.
#   run_s28.sh STUDY_DIR SPEC_DIR OUT
set -uo pipefail
ST=$(cd "${1:?study dir}" && pwd); SPEC=$(cd "${2:?spec dir}" && pwd); mkdir -p "${3:?out}"; O=$(cd "$3" && pwd)
export EPS_SPEC_DIR=$SPEC REV27=1 PYTHONDONTWRITEBYTECODE=1
PY=${PY:-python3}   # -E -s, not -I: the studies import their siblings (cl27, s13_selfcheck) from the script directory
rm -f "$O/done"
r() { n=$1; shift; "$PY" -E -s "$@" > "$O/$n.tmp" 2>&1; rc=$?; echo "exit $rc" >> "$O/$n.tmp"; mv "$O/$n.tmp" "$O/$n.txt"; echo "$n exit $rc"; }
cd "$ST"
r s13_faults s13_selfcheck.py faults
r s13_hand s13_selfcheck.py hand
r s13_mid s13_selfcheck.py mid
r s13_notrip s13_selfcheck.py notrip
r s14_replays s14_replays.py
r s15_assist s15_assist.py
r s21_handover s21_handover.py
r s23_steady s23_hand_drain.py steady
r s23_pin s23_hand_drain.py pin
r s22_drift_spread s22_drift_spread.py
r s24_gate_accept s24_gate_accept.py
r s24_gate_band_fix s24_gate_band_fix.py
r s17_q4 s17/q4_r9b.py
# revision 2.9 (criteria_29 T14): the tester-drive closed-loop replays
if grep -q "^REV29 = True" "$SPEC/consts.py"; then r s29_tester_replays s29_tester_replays.py; fi
(cd "$SPEC" && r trips_state_fault "$ST/trips_state_fault.py")
(cd "$SPEC" && "$PY" -m pytest -q -p no:cacheprovider tests > "$O/spec_tests.tmp" 2>&1; echo "exit $?" >> "$O/spec_tests.tmp"; mv "$O/spec_tests.tmp" "$O/spec_tests.txt")
(cd "$ST" && shasum -a 256 s13_selfcheck.py s14_replays.py s15_assist.py s21_handover.py s23_hand_drain.py \
   s22_drift_spread.py s24_gate_accept.py s24_gate_band_fix.py s17/q4_r9b.py s17/h3.py trips_state_fault.py cl27.py;
   [ -f s29_tester_replays.py ] && shasum -a 256 s29_tester_replays.py data29/tester_windows.npz;
 cd "$SPEC" && shasum -a 256 consts.py angle_ref_mazda.py cal_sources.py confirmed_cals.py tests/scenarios.py tests/test_rev27.py) > "$O/sha256.txt"
date "+%Y-%m-%d %H:%M:%S" > "$O/done"
