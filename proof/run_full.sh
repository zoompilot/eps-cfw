#!/bin/bash
# Copyright (c) 2026-, Zeph Leggett.
#
# This file is part of zoompilot and is licensed under the MIT License.
# See the LICENSE.md file in the root directory for more details.
#
# WP8 proof suite, the one launcher (tooling, 2026-12-15; replaces the session scripts full2.sh / full3.sh). Emulator
# and files only. It changes no rule and no deadline: every stage is suite.py / run87.py / evaluate.py as before, in an
# order that tells a failure early, each stage under a deadline, with a heartbeat and a proof-by-proof evaluation
# (proof/incr.py) running beside it. The verdict is evaluate.py's at the end (proof/run_all.sh), on everything.
#
#   proof/run_full.sh CAL [options]          e.g. proof/run_full.sh cal_target_r9c --run-dir /path/run4 --two-mac
#     --run-dir DIR     logs and state (default proof/out/runs/<time>): stages.log, heartbeat.log, <stage>.log,
#                       preflight.txt, incr/status.txt (the live table), SUMMARY.txt
#     --jobs N          emulator jobs on this Mac (default 8)
#     --stop-on-fail    stop the run when the pre-flight fails or when incr.py reports a proof "fail"
#     --preflight-only  stop after the pre-flight table
#     --no-preflight    skip the pre-flight's stop (its runs are the suite's first stage either way)
#     --ref-cave DIR    the reference cave build (cave.dis, cave.nm) for the "mutants new or missed last time" set
#     --two-mac [N]     the mutant ladder and level LC split with the second Mac (proof/two_mac.sh; N jobs there,
#                       default 12); without it they run here
#     --force-810       run the 8.10 job again even if its output exists
#     --mutants-first LIST   comma list of mutants to run before the others (added to the pre-flight's set)
#
# Stages (deadline s x WP8_TIMEOUT_SCALE):  build_neg 3600, build_test 1800, run87_controls 3600, preflight 5400,
#   run87 14400, studies 9000, ladder 21600, negcal 14400, closing (cross-check + evaluate) 28800.
# Needs env.sh, EPS_STUDY_DIR and EPS_DROPOUT_DIR (defaults: ../study31/study and ../dropout beside the tree).
set -uo pipefail
HERE=$(cd "$(dirname "$0")" && pwd); EA=$(dirname "$HERE")
cal=${1:?usage: run_full.sh CAL [options]}; shift
JOBS=8; STOP=0; PRE_ONLY=0; NO_PRE=0; REF=""; TWO=0; NT=12; F810=0; FIRST=""; L=""
while [ $# -gt 0 ]; do
  case "$1" in
    --run-dir) L=$2; shift 2 ;;
    --jobs) JOBS=$2; shift 2 ;;
    --stop-on-fail) STOP=1; shift ;;
    --preflight-only) PRE_ONLY=1; shift ;;
    --no-preflight) NO_PRE=1; shift ;;
    --ref-cave) REF=$2; shift 2 ;;
    --two-mac) TWO=1; shift; case "${1:-}" in ''|--*) ;; *) NT=$1; shift ;; esac ;;
    --force-810) F810=1; shift ;;
    --mutants-first) FIRST=$2; shift 2 ;;
    *) echo "unknown option $1"; exit 2 ;;
  esac
done
cd "$EA" && . ./env.sh
export EPS_SPEC_DIR=${EPS_SPEC_DIR:-$EA/spec30} PYTHONDONTWRITEBYTECODE=1 REV27=1
# revision 3.2 (criteria_32.md): the profile's own mutant script, builder folder, 8.7 copy and study folder
if grep -q "^REV32_TRIM = True" "$EPS_SPEC_DIR/consts.py"; then RV=32; else RV=31; fi
export EPS_STUDY_DIR=${EPS_STUDY_DIR:-$EA/../study$RV/study} EPS_DROPOUT_DIR=${EPS_DROPOUT_DIR:-$EA/../dropout}
L=${L:-$HERE/out/runs/$(date +%Y%m%d_%H%M%S)}; mkdir -p "$L"; L=$(cd "$L" && pwd)
SC=$(python3 -c "import os; print(float(os.environ.get('WP8_TIMEOUT_SCALE', '1')))")
T0=$(date +%s); date +%s > "$L/started"
log() { echo "$(date '+%H:%M:%S') $*" | tee -a "$L/stages.log"; }
CUR="$L/current_stage"; BG_PIDS=()

# st NAME SECONDS CMD...: one stage under its deadline; its start, end, exit code and wall time go to stages.log
st() {
  local n=$1 lim; lim=$(python3 -c "print(int($2 * $SC))"); shift 2
  local t0; t0=$(date +%s); echo "$n $t0" > "$CUR"; log "start $n (deadline $lim s)"
  timeout "$lim" "$@" > "$L/$n.log" 2>&1 &
  local pid=$!; echo $pid > "$L/$n.pid"; wait $pid; local rc=$?
  [ $rc = 124 ] && log "done $n FAILED(timeout) after $lim s" || log "done $n exit $rc ($(( $(date +%s) - t0 )) s)"
  rm -f "$L/$n.pid"; return $rc
}
cleanup() {   # by pid only: the heartbeat, the incremental evaluation, and whatever stage is running
  for p in "${BG_PIDS[@]:-}" $(cat "$L"/*.pid 2>/dev/null); do [ -n "$p" ] && kill -TERM "$p" 2>/dev/null; done
}
trap 'log "INTERRUPTED"; cleanup; exit 130' INT TERM
stop() { log "STOP: $*"; summary; cleanup; exit "${2:-10}"; }

summary() {
  {
    echo "run $L ($cal), $(date '+%Y-%m-%d %H:%M:%S'), wall $(( ($(date +%s) - T0) / 60 )) min"; echo
    [ -f "$D/SUMMARY.txt" ] && [ "$D/SUMMARY.txt" -nt "$L/started" ] && { echo "== evaluate.py (the verdict)"; cat "$D/SUMMARY.txt"; echo; } \
      || echo "== no final evaluation from this run yet (the table below is the incremental one)"
    echo "== stages"; cat "$L/stages.log"; echo
    [ -f "$L/incr/status.txt" ] && { echo "== incremental evaluation, last table"; cat "$L/incr/status.txt"; echo; }
    [ -f "$L/preflight.txt" ] && { echo "== pre-flight"; cat "$L/preflight.txt"; echo; }
    [ -f "$L/audit_caught.log" ] && { echo "== audit: caught verdicts with their evidence"; cat "$L/audit_caught.log"; echo; }
    [ -f "$HERE/out/second_machine_manifest.jsonl" ] && echo "verdicts made on the second machine: $(wc -l < "$HERE/out/second_machine_manifest.jsonl") (proof/out/second_machine_manifest.jsonl)"
  } > "$L/SUMMARY.txt" 2>/dev/null
  log "summary: $L/SUMMARY.txt"
}

# ---- builds ----------------------------------------------------------------------------------------------------------
st build_neg 3600 "$HERE/build_neg$RV.sh" 4 || stop "build_neg" 11
st build_test 1800 python3 -I builder/build_m1.py --cave-dir firmware/out/cave --cal "$cal" --test --out "builder/out/final${RV}_${cal#cal_target_}" || stop "build_test" 12
# the image directory (suite.prepare makes it; a first --list run builds the image and lists the jobs, runs nothing)
st list 1800 python3 -I "$HERE/suite.py" "$cal" --emu fast --list || stop "suite --list" 12
IMG=$(ls "$HERE/out/build_$cal"/*.bin | head -1); D=$HERE/out/$(shasum -a 256 "$IMG" | cut -d' ' -f1)
log "image dir $D"

# ---- job-list completeness, before anything long --------------------------------------------------------------------
st check 600 python3 -I "$HERE/preflight.py" check "$cal"; rc=$?
cat "$L/check.log" >> "$L/stages.log"
[ $rc = 0 ] || stop "job-list completeness (see $L/check.log)" 13
G_ALL=$(python3 -I "$HERE/preflight.py" groups87 | tail -1); G_CTL=$(python3 -I "$HERE/preflight.py" controls87 | tail -1)
PRE_MUT=""
if [ -n "$REF" ]; then
  python3 -I "$HERE/preflight.py" changed "$cal" "$REF" --narrow > "$L/mutants_first.txt" 2> "$L/changed.log"
  PRE_MUT=$(cut -d' ' -f1 "$L/mutants_first.txt" | paste -sd, -)
fi
[ -n "$FIRST" ] && { PRE_MUT=${PRE_MUT:+$PRE_MUT,}$FIRST; echo "$FIRST" | tr ',' '\n' >> "$L/mutants_first.txt"; }
export WP8_NEG_FIRST=$PRE_MUT
[ $F810 = 1 ] && rm -f "$D/s28/done"

# ---- beside everything: the heartbeat and the proof-by-proof evaluation ----------------------------------------------
( while sleep "${HEARTBEAT_S:-60}"; do
    echo "$(date '+%Y-%m-%d %H:%M:%S') stage $(cut -d' ' -f1 "$CUR") $(( $(date +%s) - $(cut -d' ' -f2 "$CUR") )) s | suite: $(tail -1 "$D/logs/heartbeat.log" 2>/dev/null | cut -c21-220) | proofs: $(grep -c ' PASS ' "$L/incr/status.txt" 2>/dev/null) pass $(grep -c ' FAIL ' "$L/incr/status.txt" 2>/dev/null) fail $(grep -c ' PENDING ' "$L/incr/status.txt" 2>/dev/null) pending" >> "$L/heartbeat.log"
  done ) & BG_PIDS+=($!)
timeout "$(python3 -c "print(int(86400 * $SC))")" python3 -I "$HERE/incr.py" "$cal" --out "$L/incr" --watch 60 --since "$T0" --fail-flag "$L/FAILED_PROOF" > "$L/incr.log" 2>&1 & BG_PIDS+=($!)
if [ $STOP = 1 ]; then   # stop-on-fail: the running stage is ended by pid (suite.py then kills its own jobs' process groups)
  ( until [ -f "$L/FAILED_PROOF" ]; do sleep 15; done
    echo "$(date '+%H:%M:%S') STOP-ON-FAIL: $(head -3 "$L/FAILED_PROOF" | cut -c1-300)" >> "$L/stages.log"
    for p in $(cat "$L"/*.pid 2>/dev/null); do kill -TERM "$p" 2>/dev/null; done; kill -TERM $$ ) & BG_PIDS+=($!)
fi

# run87 GROUPS: a group that needs a control cave that is not built prints the build command; build it and go on
run87() {
  local n=$1 groups=$2 lim=$3 i cmd
  for i in 1 2 3 4 5 6 7 8 9; do
    ( cd "$EA/verify/closedloop87_$RV" && st "$n" "$lim" python3 -I run87.py "$cal" "$groups" "$JOBS" ) && return 0
    cmd=$(grep -o "missing: .*" "$L/$n.log" | tail -1 | sed 's/^missing: //')
    [ -n "$cmd" ] && [ $i -lt 9 ] || return 1
    log "building a missing negative-control cave"
    ( cd "$EA/verify/closedloop87_$RV" && timeout 1800 bash -c "$cmd" > "$L/prop_build_$i.log" 2>&1 ) || return 1
  done
}

# ---- pre-flight: everything that told a failure in the first hour on 2026-12-15 --------------------------------------
# 8.7's controls (every group eval87 reads that is not a C1-C5 run set, prop_n5m among them), then the stock, whole-
# firmware, bare-core, dropout and boot jobs and the mutants most likely to be missed; evaluated as they finish
run87 run87_controls "$G_CTL" 3600 || stop "run87 controls ($G_CTL)" 14
st preflight 5400 python3 -I "$HERE/suite.py" "$cal" --emu fast --jobs "$JOBS" --no-xcheck \
  --only "stock_,p3_,bare_,dropout_d,bootacc${PRE_MUT:+,$PRE_MUT}"; rc=$?
[ $rc = 0 ] || [ $rc = 3 ] || stop "preflight stage exit $rc" 15
# let the incremental evaluation settle what these jobs decide (at most 20 min), then the table
t_end=$(( $(date +%s) + 1200 ))
until [ "$(date +%s)" -ge "$t_end" ] || { [ -f "$L/incr/status.txt" ] && ! grep -E "wp8\.(1|3|4|5|6|9|11|12)-.* PENDING " "$L/incr/status.txt" > /dev/null; }; do sleep 20; done
python3 -I "$HERE/preflight.py" table "$cal" --incr "$L/incr" --changed "$L/mutants_first.txt" --out "$L/preflight.txt" > /dev/null 2>&1; prc=$?
cat "$L/preflight.txt" 2>/dev/null; log "pre-flight table: $L/preflight.txt (exit $prc, $(( ($(date +%s) - T0) / 60 )) min since start)"
[ $prc = 0 ] || [ $NO_PRE = 1 ] || [ $STOP = 0 ] || stop "pre-flight failed" 16
[ $PRE_ONLY = 1 ] && { summary; cleanup; exit $prc; }

# ---- the long part, quickest verdicts first --------------------------------------------------------------------------
# 8.7 (all groups; 19 min at 8 processes) beside 8.10 and the ladder's coverage run (3 processes), then the mutants
run87 run87 "$G_ALL" 14400 & R87=$!
st studies 9000 python3 -I "$HERE/suite.py" "$cal" --emu fast --jobs "$JOBS" --no-xcheck --only "s28_studies,negcov_"
wait $R87 && date > "$EA/verify/closedloop87_$RV/out/$(basename "$D")/run87.done" || log "run87 did not finish cleanly (8.7 will say what is missing)"
if [ $TWO = 1 ]; then
  export TWO_MAC_RUN=$L/two_mac
  st ladder 21600 "$HERE/two_mac.sh" ladder "$JOBS" "$NT" || log "two-machine ladder did not finish cleanly: the closing stage runs what is missing here"
  st negcal 14400 "$HERE/two_mac.sh" negcal "$cal" "$JOBS" "$NT" || log "two-machine level LC did not finish cleanly: the closing stage runs what is missing here"
else
  st ladder 21600 python3 -I "$HERE/suite.py" "$cal" --emu fast --jobs "$JOBS" --no-xcheck --only "neg_"
fi
# ---- closing: the unfiltered suite (every job exists: it runs level LC's index, the X1 cross-check) and evaluate.py ---
st closing 28800 "$HERE/run_all.sh" "$cal" --emu fast --jobs "$JOBS"; rc=$?
st audit_caught 1800 python3 -I "$HERE/audit_caught.py" "$cal"
sleep 5; summary; cleanup
cat "$D/SUMMARY.txt" 2>/dev/null
log "FINISHED exit $rc"
exit $rc
