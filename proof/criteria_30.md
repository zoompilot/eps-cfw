# WP8 proof criteria for firmware revision 3.0 (V5) (PROPOSED 2026-12-13, awaiting owner approval)

Written 2026-12-13, before any 3.0 suite run. **Status: proposed.** On approval it is installed unchanged as
proof/criteria_30.md; the suite then cites it and pins its sha256. Until then the suite runs only with
`WP8_CRITERIA30_DRAFT=1` against this file and evaluate.py writes no stamp.

- This file restates criteria_29.md for 3.0 and edits nothing in it. Every 2.9 threshold, T1-T14 and A1-A4 included,
  is unchanged. The changes are the pins (U0, U1, U2), the 3.0 mutants, and three new rows, T15-T17.
- Owner decisions 2026-12-13: no torque limit is raised; V5 uses the full stock authority within the existing limits;
  the reference hold (F3) is not part of 3.0; every car runs 3.0 going forward (the host refuses 2.9).

## What 3.0 changes

- **Stall term S.** While the wheel is still (|w_op| <= 80, 10 deg/s), |e| >= 800 (5 deg), w_ref at sign(e) x w_ref_max
  and none of the integrator's freezes apply, S grows by 8 a tick (falls by 32 out of a stall, 0 at once on an error
  sign change or a freeze) and is cut every tick to 0 <= sign(e) x S <= dlim - sign(e) x D. The integrator is frozen
  while S is on. D never passes dlim, so the stock torque ceiling is unchanged.
- **Post-stall fast fall.** After S has been on, until the slot equals the request (s_fall), the slot may fall toward
  the request at rl_rel_slot (the 2.9 fall_fast rule, never past 0).
- **Latch on the SAS mean.** The reference latches on the rounded mean of 16 agreeing SAS samples instead of one.
- **AT_LIMIT.** 0x6B3 byte 1 bit 3 = D saturated outward or S on. Telemetry layout 5.
- Unchanged: the stock torque ceiling, the slew and its monitor limit, the 250 deg/s target rate, the speed rows, the
  calibration block and cal_target_r9b (CAL_ID 0x13B7). V5 adds code constants only.

## U0 inputs and image

- **Spec 3.0.** `EPS_SPEC_DIR=spec30` with `REV27=1`. BUILD_ID 0x12, CAL_VERSION 12, LAYOUT 5.
  - Profile key: the 2.9 key with BUILD 0x12, LAYOUT 5 and `REV30 = True` in consts.py.
- **Cave.** a65aac45 (`a65aac45a9ea76b8dcece29061f166ce069178d651b1a4710a59c4422b055871`, 13370 B at 0x4BB00). The suite
  refuses the 2.9 cave f4a8a6fa under this profile.
- **WP6 review.** firmware/review of the 3.0 cave.
- **Primary image.** cal_target_r9b (CAL_ID 0x13B7), sha256 `24c06ac3a230df0dc0bae04d8a3a9d646e0a591a7581f057142e5b1497a1595c`.
  TEST image = car build of the same calibration.
- **P0 identity.** The image's cave is a65aac45 and its block is version 12. Negative controls, read only: the 2.9 r9b
  image (36e29edb, cave f4a8a6fa) and the 2.8 r9b image must each fail.

## U1 runs

- As criteria_29 U1, with these pins: stock-side runs unchanged; harness = the 3.0 review pin's emu/.
- **Mutants.** Every 2.9 control (they still apply to the 3.0 sources) plus `--rev30`:
  - neg_r30_stall_removed (S never set)
  - neg_r30_stall_past_dlim (the room cut removed)
  - neg_r30_stall_ignores_freeze (S on through a hand / gain / lock freeze)
  - neg_r30_stall_moving_wheel (the still-wheel gate removed)
  - neg_r30_stall_any_wref (the w_ref-saturated gate removed)
  - neg_r30_stall_no_lead (no predictive release: S held while the reference closes on the wheel)
  - neg_r30_stall_keeps_sign (no reset on an error sign change)
  - neg_r30_integrator_runs (I not frozen while S is on)
  - neg_r30_s_fall_removed (no fast fall after a stall)
  - neg_r30_s_fall_never_clears (s_fall stays set)
  - neg_r30_latch_single_sample (the latch takes one SAS sample)
  - neg_r30_at_limit_missing (AT_LIMIT never set)
  Built by proof/build_neg30.sh (WP8_NEG_DIR=proof/out/neg30) with _plain, which must reproduce cave a65aac45. The list,
  equivalents and direct tests move into spec30/negative_controls.py (EQUIVALENT_30, DEVIATIONS_30, DIRECT_TESTS_30).
- **8.7.** verify/closedloop87_30, a copy of closedloop87_29 with the 3.0 pins (image, cave a65aac45, neg30, a spec
  guard needing the 3.0 profile key). Thresholds, N6W and N5M unchanged.
- **8.10.** As 2.9 plus T15-T17; the proof id becomes `wp8.10-rev30-selfcheck`.

## U2 values restated for 3.0

- **8.1 L1 stack window.** D = 376 bytes (cost.py on cave a65aac45; 2.9: 372), seed 88 B. File
  proof/stack_window_30.json; the suite's bare_cost must reproduce it.
- **State block use.** 0x0BC (2.9: 0x0B8): s_fall 0x0B5, stall_s 0x0B6, latch_sum 0x0B8.
- **Cost** (informational). Worst steering tick 8854 cycles (2.9: 8672).
- Everything else in U2 as criteria_29.

## 8.10 the self-check and hand rules (each line pass/fail)

T1-T14 exactly as criteria_29.md, same sources and thresholds; T14 runs with law 30.

| id | what | source | pass threshold |
|---|---|---|---|
| **T15 stall authority** (new) | closed loop, law 30 vs law 29, cal_target_r9b, every family_v3 plant (25): crawl_stall, crawl_backoff, crawl_turn, hw_sat, hw_small | `scripts/cl_v5.py` (v5 workspace) | on every plant: crawl_backoff limit use p50 >= 0.99; err_rms on each crawl scenario <= law 29's + 0.05 deg; hw_sat and hw_small err_rms within 0.01 deg of law 29; time for the wheel to start back after the peak <= law 29's + 0.15 s; no fault and no latch that law 29 does not have |
| **T16 tester drives open loop** (new) | the spec at 3.0 replayed on the logged inputs of the 7 tester drives (Y 0000011c, 0000011d, 00000103, 00000187, 0000018b, 0000018d, 0000018e) | `scripts/replay.py`, `stall.py` | it steers on every tick the 2.9 law, replayed on the same inputs, steers; no REASON the 2.9 replay does not give at that tick (amendment 1); S is 0 on every tick above 40 km/h and on every tick with |driver torque| above t_freeze |
| **T17 latch** (new) | 3.0 latch on a still wheel with the EPS angle off the SAS by -1.5..+1.5 deg in 0.05 deg steps, SAS noise +-1/16 deg | spec30 test (new, `test_rev30_latch`) | both laws latch, or neither does (at +-1.5 deg, the unchanged latch_tol16, with the noise); where 3.0 latches, |THETA - SAS| <= 1/16 deg; with REV30 off the result is 2.9's one-sample latch, within 2/16 deg of the offset (amendment 1) |

## Accepted cases

A1-A4 exactly as criteria_29.md.

## Strictness and stamp

- As criteria_29: every proof must pass, and only then is the stamp written. The stamp carries
  `"criteria": "criteria_30.md (owner-approved)"` and the file's sha256, and its proofs list `wp8.10-rev30-selfcheck`.
- No stamp is written while this file is a proposal (`WP8_CRITERIA30_DRAFT=1`).
- A for-car build further needs E.3: the owner's release file naming the image sha256.

## Amendment 1 (2026-12-14, owner: "Do predictive release and continue")

- **Predictive release.** The first T15 run failed one row: on 6 of 25 plants in crawl_stall the wheel started back
  0.18-0.26 s after law 29 (bound + 0.15 s). 3.0 held the full limit into the unwind and released it at
  rl_release_d. Fix (spec stall_term, cave stall_closing): a tick on which the reference is closing on the wheel,
  c = -sign(e) x v_q8 > 0, with |S| x c x STALL_LEAD (8) >= |e| x 256 x rl_release_d, is not a stall, so S decays
  before the reference reaches the wheel. Result: T15 0 failures of 125 (worst lag + 0.140 s; true unwind, target
  crossing to 2 deg back, at worst 0.036 s faster than 2.9); T16 unchanged (tester Y keeps S on 1240 of 1258 ticks).
  Mutant neg_r30_stall_no_lead added. Cave a65aac45 (13370 B), stack D 376 (unchanged), cost 8854 (unchanged).
- **T16.** Agreement with the logged steering cannot be met by any law: the open-loop replay of the 2.9 law itself
  disagrees with the log on 0-133 ticks per drive (identically under 3.0). T16 compares against the 2.9 law replayed
  on the same inputs; the log disagreement is reported, not judged.
- **T17.** At +-1.5 deg (= latch_tol16, unchanged since 2.9) the noisy SAS samples do not all agree and neither law
  latches; the row requires the two laws to agree on whether they latch.
- Every other row, threshold and pin is as approved 2026-12-14.

