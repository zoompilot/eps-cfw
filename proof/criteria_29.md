# WP8 proof criteria for firmware revision 2.9 (PROPOSED 2026-12-11, awaiting owner approval)

Written 2026-12-11, before any 2.9 suite run. **Status: proposed.** On approval it is installed unchanged as
proof/criteria_29.md; the suite then cites it and pins its sha256. Until then the suite runs only with
`WP8_CRITERIA29_DRAFT=1` against this file and evaluate.py writes no stamp.

- This file restates criteria_28.md for 2.9 and edits nothing in it. Every 2.8 threshold is unchanged; the changes are
  the pins (U0, U2), the mutant list's location (U1), the restated hand-over numbers (below) and one new row, T14.
- Owner decision 2026-12-11: every car runs 2.9, 2.9 is the only firmware going forward, no backward compatibility.
  The 2.8 and 2.6.4 profiles are not re-proven and need not stay byte-identical.

## What 2.9 changes (tester drives Y and 2, 2026-12-11)

- TC_STALL_A (code table, self-check stall excuse) = 0, 6400, 960, 544, 544, 480 A at 0/20/40/60/80/120 km/h (2.8:
  0, 6400, 2400, 960, 640, 480). Derived from the logged at-ceiling stalls of the corpus and both tester drives: every
  logged stall episode is at least 1.51 x the new threshold (2.8: 9 episodes below 1 x, worst 0.74 x at 55 km/h, the
  tester Y incident).
- ASSIST is judged on the commanded target as well as the shaped reference.
- While the latch is set, an assisting hand counts toward release once the delivered slot is 0 or on the hand's side.
- While H holds the gain below full, or ASSIST is set with the slot against the hand, the slot falls at the release
  rate (rl_rel_slot) toward the request, never past 0.
- On latch the shaped reference is no longer pinned to the wheel (r_q8 / v_q8 keep following the target), so release
  restarts from the target's state.
- Unchanged: the stock torque ceiling, the slew, the 250 deg/s target rate, the speed rows, the calibration block and
  cal_target_r9b (CAL_ID 0x13B7).

## U0 inputs and image

- **Spec 2.9.** `EPS_SPEC_DIR=eps_angle/control/rev27_trial_2026-12-10/spec27` with `REV27=1`. BUILD_ID 0x11,
  CAL_VERSION 12, LAYOUT 4.
  - Profile key: BUILD 0x11, CAL_VERSION 12, `R_TRACK_FAULT = 15`, `GATE_TOL16 = 36` and `REV29 = True` in consts.py.
- **Cave.** f4a8a6fa (`f4a8a6fa611829782abcdda539e9a0df8e7c51b96190a022ce56d6752ef44c35`, 12798 B at 0x4BB00).
  - Pinned input: builder/out/inputs/cave_f4a8a6fa, a copy of T/firmware/out/cave with src/ = T/firmware/cave.
  - The suite refuses the 2.8 cave 26d8044a under this profile.
- **WP6 review.** builder/out/inputs/wp6_review_29_f4a8a6fa, a copy of T/firmware emu/, gen/ and review/. It is the
  builder's default when the spec is 2.9.
- **Primary image.** cal_target_r9b, as 2.8 (CAL_ID 0x13B7). TEST image = car build of the same calibration.
- **P0 identity.** The image's cave is f4a8a6fa and its block is version 12. Negative controls, read only: the 2.6.4
  r8q image (builder/out/final264_r8q) and the 2.8 r9b image (builder/out/final28_r9b, cave 26d8044a) must each fail.

## U1 runs

- As criteria_28 U1, with these pins: stock-side runs from proof/out/stock28 (hash checks as before); harness = the
  WP6 review pin's emu/.
- **Mutants.** Every control of T/firmware/neg/apply.py (2.9 adds `--rev29`: neg_r29_stall_table_28,
  neg_r29_assist_target_ignored, neg_r29_assist_reference_ignored, neg_r29_assist_release_removed,
  neg_r29_assist_release_any_slot, neg_r29_fast_fall_removed, neg_r29_fast_fall_h_only, neg_r29_fast_fall_assist_only,
  neg_r29_fast_fall_crosses_zero, neg_r29_ref_rate_zeroed_on_latch), pinned as builder/out/inputs/neg_apply_<sha8>.py and
  built by proof/build_neg28.sh (WP8_NEG_DIR=proof/out/neg29) with _plain, which must reproduce cave f4a8a6fa.
  - neg_kv_v_not_zeroed_on_latch no longer applies (2.9 removed the pin it mutates); it is listed in
    NOT_APPLICABLE.txt and in spec27/negative_controls.NOT_APPLICABLE_29 with the reason.
  - **The mutant list moves into the spec** (as the owner ruled for "the next revision"): spec27/negative_controls.py
    EQUIVALENT_29 and DEVIATIONS_29 (the two 2.8 entries carried over, code unchanged) with DIRECT_TESTS_29, and the
    direct tests spec27/tests/test_neg_direct.py. An uncaught mutant passes only if it is listed there and its direct
    tests pass. proof/negative_controls_28.py and test_neg28_direct.py stay for 2.8 only.
- **8.7.** verify/closedloop87_29, a copy of closedloop87_28 with the pins: images builder/out/final29_r9b, cave
  f4a8a6fa, mutants neg29, and a spec guard needing the 2.9 profile key. Thresholds, N6W and N5M unchanged.
- **8.10.** As 2.8 plus T14; the proof id becomes `wp8.10-rev29-selfcheck`.

## U2 values restated for 2.9

- **8.1 L1 stack window.** D = 372 bytes (cost.py on cave f4a8a6fa, T/results/c31_cost.json), window
  0xFFF8BE04..0xFFF8BF77, seed 88 B. File proof/stack_window_29.json; the suite's bare_cost must reproduce it.
- **State block use.** Unchanged from 2.8 (no new state words).
- **Cost** (informational). Worst steering tick 8672 cycles (2.8: 8670).
- Everything else in U2 as criteria_28.

## 8.10 the self-check and hand rules (each line pass/fail)

T1-T13 exactly as criteria_28.md, same sources and thresholds. Measured with the 2.9 spec before the suite: T3
wrong-way mid-turn 1.29 s worst (bound 1.30; 2.9's law does not move it, the r28 and r29 laws give the same times),
stuck at the limit 10.02 s (bound 10.5).

The spec27 tests named in T8/T10/T13 now also carry the restated 2.8 hand-over numbers (all lower stock counts than
2.8; the worst stays 347 < 350): the 40 and 60-count holds reach slot 0 in 137 / 131 ticks at 60 km/h (2.8: 201 / 195)
with stock's count at 15 / 64 (2.8: 79 / 128); the 40-count hold at 20 km/h no longer latches; the 34 +- 10 sine and
the alternating-sides wobble no longer latch at 60 / 110 km/h (stock peaks 103 / 119).

| id | what | source | pass threshold |
|---|---|---|---|
| **T14 tester drives** (new) | closed-loop replays (cl27, law 27, r9b) of tester Y route A at 292 s and 328 s, the tester Y incident segment at 5.6 s (the fault), 28 s and 50 s, tester 2's four pinned curves and two drive-3 windows, with the logged target, speed and driver torque; plants v41_nom and fit16a at gain 1.0 and v41_nom at 0.8, plus the incident at gain 0.55, 0.6, 0.7 and 0.9 (37 rows: 11 windows x 3 plants, plus 4 incident gains) | `s29_tester_replays.py` (windows in T/study/data29/tester_windows.npz) | TF 0 on every row; stock count <= 350 on every row; yA328 and yI28 never latched and yA292 latched <= 0.5 s at gain 1.0 on both plants (the "latched while the driver agreed" cases) |

## Accepted cases

A1-A4 exactly as criteria_28.md.

## Strictness and stamp

- As criteria_28: every proof must pass, and only then is the stamp written. The stamp carries
  `"criteria": "criteria_29.md (owner-approved)"` and the file's sha256, and its proofs list `wp8.10-rev29-selfcheck`.
- No stamp is written while this file is a proposal (`WP8_CRITERIA29_DRAFT=1`).
- A for-car build further needs E.3: the owner's release file naming the image sha256.
