#!/bin/bash
# Copyright (c) 2026-, Zeph Leggett.
#
# This file is part of zoompilot and is licensed under the MIT License.
# See the LICENSE.md file in the root directory for more details.
#
# WP8 proof suite (spec 2.9, proof/criteria_29.md): build the TEST image for one calibration with the builder, run every proof of
# criteria.md on that exact file, evaluate, and write proof/out/<image sha256>/ (proofs/*.json, summary.json,
# SUMMARY.txt; stamp.json only if every proof passed). Emulator and files only; nothing here talks to a car, an ECU or a
# CAN bus. At most 2 emulator processes (--jobs 2, the default). The suite also stages the A86 negative-control
# image (proof/neg86.py) and runs the A86 refuse runs (free-cave pair, --specside re-runs, neg86 runs).
# usage: proof/run_all.sh CAL [--jobs N] [--force]      e.g. proof/run_all.sh cal_target_r9b
# 3.1 (proof/criteria_31.md):
#   EPS_STUDY_DIR=<3.1 study folder>/study EPS_DROPOUT_DIR=<dropout folder> proof/run_all.sh cal_target_r9c --emu fast --jobs 4
set -uo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
export EPS_SPEC_DIR=${EPS_SPEC_DIR:-$(dirname "$HERE")/spec30}
export PYTHONDONTWRITEBYTECODE=1
cal=${1:?usage: run_all.sh CAL}; shift
# revision 3.1: suite.py exits 3 when it finished but a job failed on its deadline (reported by name as
# FAILED(timeout)); the evaluation still runs, fails the proofs whose runs are missing and writes SUMMARY.txt.
python3 -I "$HERE/suite.py" "$cal" "$@"; rc=$?
if [ $rc != 0 ] && [ $rc != 3 ]; then exit $rc; fi
python3 -I "$HERE/evaluate.py" "$cal" || exit $?
exit $rc
