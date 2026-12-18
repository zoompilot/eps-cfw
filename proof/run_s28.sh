#!/bin/bash
# Copyright (c) 2026-, Zeph Leggett.
#
# This file is part of zoompilot and is licensed under the MIT License.
# See the LICENSE.md file in the root directory for more details.
#
# WP8 8.10 (revision 2.8, proof/criteria_28.md, owner-approved 2026-12-11): the 2.8
# self-check and hand-rule studies on the spec, one after another (each uses at most 4 worker processes), each output
# to OUT/<name>.txt, then OUT/sha256.txt (the study scripts and the spec files they ran on) and OUT/done.
#   run_s28.sh STUDY_DIR SPEC_DIR OUT [CAL]
# Revision 3.1: no study can hang the run. Each has a deadline (proof/run_to.py: its whole process group is killed), at least 3 x
# its time in the V5 run of 2026-12-14 (1200 s a study, 3000 s the spec tests), x WP8_TIMEOUT_SCALE; a study that passes it is reported
# by name as FAILED(timeout), its .txt ends "exit 124 FAILED(timeout)" and the next one starts. OUT/current names the
# running study and its start (epoch s), which the suite's heartbeat prints; OUT/steps.log keeps every start and end.
# CAL (3.1): the calibration under proof. The studies name cal_target_r9b; the 3.1 study folder (proof/mk_study31.py)
# reads EPS_STUDY_CAL and loads that calibration under that name, and says so in the first line of each output.
# Tooling, 2026-12-15: the spec tests (one pytest process, about 10 min) run beside the studies, not after them; they
# share no file with them. Same command, same deadline, same output file (spec_tests.txt); OUT/current keeps naming
# the running study. S28_SERIAL=1 gives the old order (the spec tests last).
set -uo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
ST=$(cd "${1:?study dir}" && pwd); SPEC=$(cd "${2:?spec dir}" && pwd); mkdir -p "${3:?out}"; O=$(cd "$3" && pwd)
export EPS_SPEC_DIR=$SPEC REV27=1 PYTHONDONTWRITEBYTECODE=1
if [ -n "${4:-}" ]; then export EPS_STUDY_CAL=$4; fi
PY=${PY:-python3}   # -E -s (PYFLAGS), not -I: the studies import their siblings (cl27, s13_selfcheck) from the script directory
PYFLAGS="-E -s"
SC=${WP8_TIMEOUT_SCALE:-1}
rm -f "$O/done" "$O/current" "$O/.failed"
failed=""
# r SECONDS NAME SCRIPT [ARG ...]
r() {
  t=$("$PY" -c "print(int($1 * $SC))"); n=$2; shift 2
  [ -n "${R_BG:-}" ] || echo "$n $(date +%s)" > "$O/current"
  echo "$(date '+%Y-%m-%d %H:%M:%S') start $n (deadline $t s)" >> "$O/steps.log"
  "$PY" "$HERE/run_to.py" "$t" "$PY" $PYFLAGS "$@" > "$O/$n.tmp" 2>&1; rc=$?
  if [ $rc = 124 ]; then echo "exit 124 FAILED(timeout)" >> "$O/$n.tmp"; failed="$failed $n"; echo "$n" >> "$O/.failed"; st="FAILED(timeout)"; else echo "exit $rc" >> "$O/$n.tmp"; st="exit $rc"; fi
  mv "$O/$n.tmp" "$O/$n.txt"; echo "$n $st"; echo "$(date '+%Y-%m-%d %H:%M:%S') end $n $st" >> "$O/steps.log"
}
cd "$ST"
spec_tests() { (cd "$SPEC" && PYFLAGS="" && r 3000 spec_tests -m pytest -q -p no:cacheprovider tests); }
SPID=""
if [ -z "${S28_SERIAL:-}" ]; then (R_BG=1; spec_tests) & SPID=$!; fi
# deadlines: V5 run times (file times of proof/out/24c06ac3.../s28) were at most 162 s for a study (s13_notrip 158 s,
# t16 162 s, s17_q4 86 s, s21 50 s, the rest under 40 s) and 372 s for the spec tests. 3 x that is 486 s; the 3.1 dry
# run on a loaded machine (2026-12-14) took 359 s for t16 and 802 s for the spec tests, so for a suite at --jobs 8 the
# studies get 1200 s each and the spec tests 3000 s
r 1200 s13_faults s13_selfcheck.py faults
r 1200 s13_hand s13_selfcheck.py hand
r 1200 s13_mid s13_selfcheck.py mid
r 1200 s13_notrip s13_selfcheck.py notrip
r 1200 s14_replays s14_replays.py
r 1200 s15_assist s15_assist.py
r 1200 s21_handover s21_handover.py
r 1200 s23_steady s23_hand_drain.py steady
r 1200 s23_pin s23_hand_drain.py pin
r 1200 s22_drift_spread s22_drift_spread.py
r 1200 s24_gate_accept s24_gate_accept.py
r 1200 s24_gate_band_fix s24_gate_band_fix.py
r 1200 s17_q4 s17/q4_r9b.py
# revision 2.9 (criteria_29 T14): the tester-drive closed-loop replays
if grep -q "^REV29 = True" "$SPEC/consts.py"; then r 1200 s29_tester_replays s29_tester_replays.py; fi
if grep -q "^REV30 = True" "$SPEC/consts.py"; then r 1200 t15_closedloop t15_closedloop.py; r 1200 t16_replays t16_replays.py; fi   # criteria_30 T15, T16
(cd "$SPEC" && r 1200 trips_state_fault "$ST/trips_state_fault.py")
if [ -n "$SPID" ]; then echo "spec_tests(waiting) $(date +%s)" > "$O/current"; wait "$SPID"; else spec_tests; fi
failed=$(sort -u "$O/.failed" 2>/dev/null | tr '\n' ' ' | sed 's/^/ /; s/ $//'); rm -f "$O/.failed"
echo "done $(date +%s)" > "$O/current"
(cd "$ST" && shasum -a 256 s13_selfcheck.py s14_replays.py s15_assist.py s21_handover.py s23_hand_drain.py \
   s22_drift_spread.py s24_gate_accept.py s24_gate_band_fix.py s17/q4_r9b.py s17/h3.py trips_state_fault.py cl27.py;
   [ -f s29_tester_replays.py ] && shasum -a 256 s29_tester_replays.py data29/tester_windows.npz;
   [ -f t15_closedloop.py ] && shasum -a 256 t15_closedloop.py t16_replays.py cl_v5.py data30/*.pkl;
   [ -f safepool.py ] && shasum -a 256 safepool.py studycal.py MANIFEST.json;
 cd "$SPEC" && shasum -a 256 consts.py angle_ref_mazda.py cal_sources.py confirmed_cals.py tests/scenarios.py tests/test_rev27.py) > "$O/sha256.txt"
echo "study calibration: ${EPS_STUDY_CAL:-cal_target_r9b}" >> "$O/sha256.txt"
if [ -n "$failed" ]; then echo "FAILED(timeout):$failed" | tee -a "$O/steps.log"; fi
date "+%Y-%m-%d %H:%M:%S" > "$O/done"
