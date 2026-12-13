<!--
Copyright (c) 2026-, Zeph Leggett.
This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
-->
# WP8 proof pins for spec revision 2.6.4 (build 12), written before any suite run on it, 2026-12-09

Status: pins and run set for the build-12 profile, recorded beside criteria.md (not in it). They carry the 2.6.3
restatement (criteria_263_restatement.md, T0-T2) to 2.6.4: BUILD stays 0x0C and CAL_VERSION 8, spec 2.6.3 is
superseded and is never proven, so the suite's build-12 profile now means 2.6.4. No rule of criteria.md is changed,
restated or loosened here. Every rule and amendment (A86, A86K2, X1, M2, N6W) applies as written, with the values
below in place of the 2.6.3 ones.

## T0 inputs and image

- Spec 2.6.4: `EPS_SPEC_DIR=eps_angle/spec26`, consts.py sha256 61bececc0c76f0ea7e609d01eed09d9d8393e1bd309d27ce8665faa1712ff03d, BUILD_ID 0x0C, CAL_VERSION 8, LAYOUT 4.
  Profile key: BUILD 0x0C, CAL_VERSION 8, `WOP_FIR_W`, `FF_CLAMP_AUTH = True` and `SLEW_MON = True` in consts.py
  (2.6.1 to 2.6.4 accept the same calibration blocks, so the spec text and the cave sha256 tell them apart). A build-12
  spec without SLEW_MON (2.6.3) or older, or the caves d0534867 (2.6.3), 9ec01e5b (2.6.2), 07c4b2d4 (2.6.1) or
  41f4db1a (2.6.0), is refused by suite.py and loopx.py (no profile), not evaluated. verify/closedloop87_264 refuses
  the same, and verify/closedloop87_263 now refuses spec 2.6.4.
- Cave 237d80f3 (cave.bin sha256 237d80f3ed136b832ebab3c3df85e6825808a0421980e59d13e955454d4336ab, 12526 B, 18 B free before the calibration block at 0x4EC00).
  Pinned input: builder/out/inputs/cave_237d80f3, a copy of firmware/out/cave with src/ = firmware/cave, generated from
  the committed consts.py (its gen_consts.h records 61bececc), so builder check 4.20 passes on the pin as made.
- Builder: build_m1.py unchanged, `--cave-sha256` pinned, `--wp6-review builder/out/inputs/wp6_review_264_3390e1f6/review`
  (emu/, gen/ and review/ equal firmware/emu, firmware/gen and firmware/review at the 2.6.4 cave commit).
- Primary image (amended 2026-12-09, before any suite run, on DECISIONS.md "FINAL TUNING for firmware revision 2.6.4"):
  cal_target_r8q, the final tuning (confirmed_cals.DECISION_264Q; CAL_ID 0xDAA2, block sha256
  39d43b12c1f58a635c2ca7086354a01b459f19475ea17efb00f66ece6fc9baa7), TEST image
  c61a26eb52c19937ade9d68a16cfa600d071c02876b5072ffd858f9f2a34851c (builder/out/final264_r8q; builder 87 checks PASS). Every remark below about the car build applies to it in the same way.
- Not chosen, still pinned and buildable: cal_target_r8p, owner-confirmed 2026-12-09 (DECISION_264; CAL_ID 0x7ED5, block sha256
  60aa14f6b34298faaa95179a00348143b1bb162e89896840e6b0ba74597685f1), TEST image
  34dd82754144c1eef7c96e2b07917f1c3819675929dfe7a4e3e9835e406b2516 (builder/out/final264_r8p; builder 87 checks PASS).
  The builder's car build of the same calibration writes the same bytes (serialise_cal(for_car=True) only adds the
  refusal checks; the file name and the report labels differ, not the image), so the suite runs the TEST image and a
  stamp it writes names this sha, which is the sha the car build must reproduce (builder E.2).
  Second image: cal_target_r8n (owner-confirmed 2026-12-08, DECISION_263; CAL_ID 0x7D80, block sha256
  30955de8e9d2970304c3c16f4028ffb0a3873cccc5c0dcde6e63e9c4c5903a1c), TEST image
  f6ea05344bd0bc6a88137607aee22826ea1403587794529ad7a0e73f7f446ea0 (builder/out/final264_r8n).
- P0 identity (build12_identity): the image's cave is 237d80f3 and its block is version 8. Negative controls, read only:
  the 2.6.0 r8f image, the 2.6.1 r8k image, the 2.6.2 r8k TEST image (builder/out/final262_r8k) and the 2.6.3 r8n TEST
  image (builder/out/final263_r8n, 7ecfabc8...) must each fail that check. The 2.6.3 image carries the same r8n block
  (CAL_ID 0x7D80); only the cave check refuses it.

## T1 runs

- As 2.6.3 T1, with the full set on cal_target_r8q (primary), and on r8p and r8n if run (the full set belongs to
  every calibration in confirmed_cals.DECISIONS); no fd-family calibration. Stock-side
  runs from proof/out/stock263 (the stock image and the stock-side harness are unchanged since 2.6.3).
- Mutants: every control of neg/apply.py as committed with the 2.6.4 cave (pinned as builder/out/inputs/neg_apply_<sha8>.py,
  the sha8 named in proof/build_neg264.sh), built by proof/build_neg264.sh (proof/build_neg.sh per control) from the pinned
  sources into proof/out/neg264 with _plain (must reproduce cave.bin 237d80f3). Added (apply.py --rev264, 16):
  neg_slew_mon_off, _ceiling16, _ceiling6, _uses_law_ref, _crosses_zero, _no_pair_check, _no_g_range, _no_track,
  neg_slew_trip_no_latch, neg_slew_trip_writes, neg_rl_limiter_16, neg_rl_limiter_skipped, neg_rl_cap_removed,
  neg_range_rl_d_263, neg_range_rl_release_263, neg_range_kp_zero; neg_raw_fault_reason re-anchored on the fault set
  with R_SLEW (159 controls in all). neg_slew_mon_no_g_range and neg_rl_cap_removed are equivalent mutants in the
  spec's sense (spec26/negative_controls.EQUIVALENT_264: no reachable input tells them apart through the interface;
  killed directly by tests/test_rev264.py). All under the M2 key with its coverage condition.
- `suite.py <cal> --list` works before the mutant directory exists: it lists one job, neg_not_prepared, and running
  the suite stops on it with the prepare command (proof/build_neg264.sh).
- Superseded caves as negative controls: the suite refuses to run with WP8_CAVE_SHA256 set to d0534867, 9ec01e5b,
  07c4b2d4 or 41f4db1a, and P0 refuses their images (above).

## T2 values restated for 2.6.4

- 8.1 L1 stack window: D = 300 bytes (cost.py on cave 237d80f3, firmware/results264/cost26.json), window
  0xfff8be4c..0xfff8bf77, seed 88 B; file proof/stack_window_264.json, written before any loop run; the suite's
  bare_cost must reproduce it. loopx.py reads it.
- State block use: STATE_USED 0x0A2 (unchanged; the monitor's two words mon_slot 0x086 and mon_cmp 0x088 sit inside it).
- Cost (cost.py, same corpus and method as 2.6.3's): worst steering tick 8944 cycles (tx; 2.6.3 8881), 8260 (no tx;
  2.6.3 8220); worst init 22415 (2.6.3 22388). Informational; no criteria value depends on it.
- 8.7: verify/closedloop87_264 (a copy of closedloop87_263 with these pins: images builder/out/final264_<r8q|r8p|r8n>,
  cave 237d80f3, mutants neg264; spec guard needs SLEW_MON; r8q and r8p use r5's B_HOLD, BORROWED as for r8k and r8n).
  Thresholds and N6W as 2.6.3 T2, not re-picked.
- 8.6 inert bounds from consts.inert_release_bound_ms for 2.6.4 and the image's calibration.
- 8.6 refuse: as 2.6.3 (A86 (a), (b), (e) and A86K2 (cK), (dK1)-(dK3) with their controls). proof/neg86.py's edit
  applies to the 2.6.4 sources unchanged.

## Commands (one full proof of the primary image; corrected 2026-12-09 after the first run)

From eps_angle/ in the main tree, with the project venv python (the evaluator's 8.8 builder tests need pytest-xdist,
which only the venv has; another python3 makes 8.8 fail with "unrecognized arguments: -n"):

    PY=/path/to/venv/bin/python
    export EPS_SPEC_DIR=$PWD/spec26 PYTHONDONTWRITEBYTECODE=1
    bash proof/build_neg264.sh 8                                   # once: proof/out/neg264
    $PY -I proof/suite.py cal_target_r8q --list
    $PY -I proof/suite.py cal_target_r8q --jobs 6 --emu fast
    (cd verify/closedloop87_264 && PYTHONPATH=/path/to/opendbc \
       $PY run87.py cal_target_r8q neg,neg2,neg3_10,negx,c1syn,pulse,c5,c3,held 3)
    $PY proof/evaluate.py cal_target_r8q                           # after both runs have finished

neg2 (N4pp) and neg3_10 (N3K9) are judged groups and must be in the run87 list; the held group needs opendbc on
PYTHONPATH. suite.py and run87.py may run at the same time (separate output directories; both only read
proof/out/neg264 and the builder image); keep their workers at 9 or fewer in total on a 10-core machine.

## Added 2026-12-09: amendment N5M

After the first full proof of the final image (cal_target_r8q, c61a26eb...), the owner adopted criteria.md "Amendment
N5M" (criteria_264_amendment_N5M_ADOPTED.md): 8.7's C4 negative control on 2.6.4 is N5M (the rate limiter removed and
the slew monitor off) in place of N5, which the slew monitor defeats. This is a rule change to one control, written
after the failing run and recorded as such; every other line of this restatement stands. The 8.7 run list gains run87
group prop_n5m.
