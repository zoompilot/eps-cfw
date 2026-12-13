# WP8 proof criteria for firmware revision 2.8 (owner-approved 2026-12-11)

Written 2026-12-11, before any 2.8 suite run. **Status: owner-approved 2026-12-11**, exactly as proposed; no
threshold changed. Installed as proof/criteria_28.md, which the suite cites and pins by sha256.

- This file is not criteria.md and edits nothing in it. It is installed as proof/criteria_28.md, beside the 2.6.4
  restatement.
- The 2.8 profile in proof/suite.py and evaluate.py implements exactly this text. It labels every result
  "owner-approved 2026-12-11".
- A stamp written under the 2.8 profile carries `"criteria": "criteria_28.md (owner-approved 2026-12-11)"` and the file's sha256.

## U0 inputs and image

- **Spec 2.8.** `EPS_SPEC_DIR=eps_angle/control/rev27_trial_2026-12-10/spec27` with `REV27=1`. BUILD_ID 0x10,
  CAL_VERSION 12, LAYOUT 4.
  - Profile key: BUILD 0x10, CAL_VERSION 12, plus `R_TRACK_FAULT = 15` and `GATE_TOL16 = 36` in consts.py.
  - Any other BUILD 0x10 spec (an earlier 2.7 or 2.8 trial round) has no profile and is refused.
- **Cave.** 26d8044a (`26d8044ae43fb341f372aab512f4eab96ebf1e4bb0cfcfd1672e9a248536ae31`, 12566 B at 0x4BB00).
  - Pinned input: builder/out/inputs/cave_26d8044a, a copy of T/firmware/out/cave with src/ = T/firmware/cave. Its
    gen_consts.h records the spec27 consts sha, so builder check 4.20 passes on the pin as made.
- **WP6 review.** builder/out/inputs/wp6_review_28_<sha8>, a copy of T/firmware emu/, gen/ and review/. It is the
  builder's default when the spec is 2.8.
- **Primary image.** cal_target_r9b: owner-approved 2026-12-10, confirmed_cals.DECISION_28, CAL_ID 0x13B7. It is the
  builder's TEST image, and the car build of the same calibration writes the same bytes (as in 2.6.4 T0).
- **P0 identity.** The image's cave is 26d8044a and its block is version 12.
  - Negative controls, read only: the 2.6.4 r8q image (c61a26eb, builder/out/final264_r8q) and the round-4 trial image
    (T/images/rev28r4_r9b_TEST_ONLY.bin, cave 2fb0c081) must each fail that check.
  - The suite refuses WP8_CAVE_SHA256 = 2fb0c081 (round 4) or 237d80f3 (2.6.4) under this profile.

## U1 runs

- **As 2.6.4 T1**, with the full set on cal_target_r9b. FULL is every `cal_target_r9*` name in spec27
  confirmed_cals DECISIONS, which today is r9b only. No fd calibration.
- **Stock-side runs** come from proof/out/stock263. The stock image is unchanged, and the stock-side harness loop.py
  and analyze21.py are byte-identical to firmware/emu's. The suite checks those hashes before reusing them.
- **Harness.** FWE = the WP6 review pin's emu/: the trial emulator, whose cavemu, unit, ticks and cost carry the 2.8 spec.
- **Mutants.** Every control of T/firmware/neg/apply.py, pinned as builder/out/inputs/neg_apply_<sha8>.py and built by
  proof/build_neg28.sh into proof/out/neg28 with _plain. _plain must reproduce cave.bin 26d8044a.
  - Equivalent mutants: those listed in spec27/negative_controls (EQUIVALENT_264 carried over, plus any 2.8 entry).
    Each is killed directly by spec27/tests.
- **8.7.** verify/closedloop87_28, a copy of closedloop87_264 with these pins: images builder/out/final28_r9b, cave
  26d8044a, mutants neg28, and a spec guard needing the 2.8 profile key. Thresholds, N6W and N5M as 2.6.4 T2 and
  amendment N5M, not re-picked.
- **8.10 (new).** The 2.8 self-check runs below: pinned copies of T/study scripts, run by the suite on the spec, plus
  the spec27 tests named below.

## U2 values restated for 2.8

- **8.1 L1 stack window.** D = 364 bytes (cost.py on cave 26d8044a, T/results/c30_cost.json), window
  0xFFF8BE0C..0xFFF8BF77, seed 88 B. File proof/stack_window_28.json is written before any loop run, and the
  suite's bare_cost must reproduce it.
- **State block use.** STATE_USED 0x0B8, plus the kept trip pair tk/tk_cmp at 0x1FC/0x1FD. All of it lies inside
  the cave-owned 0xFFF85D00-0xFFF85FFF that 8.1 and 8.4 already exclude or allow.
- **Cost** (informational). Worst steering tick 8670 cycles (c30). No criteria value depends on it.
- **8.6 refuse.** As 2.6.4: A86 (a), (b), (e) and A86K2 (cK), (dK1)-(dK3), with the same K-call window rule, judged
  on the 2.8 cave. Reason 15 TRACK_FAULT joins the reasons a refusal may report wherever 2.6.4 accepted R_SLEW (14).
- **8.6 inert bounds.** From consts.inert_release_bound_ms for 2.8 and the image's calibration.
- **Everything else** in 8.1-8.9 is as 2.6.4, unchanged.

## 8.10 the 2.8 self-check and hand rules (new; each line is pass/fail)

Run on the 2.8 spec (angle_ref_mazda.py with `REV27=1`). 8.2 already proves that the cave equals the spec on every
tick of the goldens, the 690k random ticks and the r28_* scenarios. "Never" means no TRACK_FAULT within the run
(at least 6 s after the fault).

| id | what | source | pass threshold |
|---|---|---|---|
| **T1 dead/wrong-way caught** | dead, wrong-way and stuck output after a plan step (108 km/h 3 deg, 60 km/h 20 deg, 30 km/h 20 deg), hands off | `s13_selfcheck.py faults` | every dead, wrong and stuck row: TRACK_FAULT at ≤ 1.50 s after the step. The gain-fault rows are information only |
| **T2 caught with a light hand** | same faults with a real hand of 10 counts, either direction, or a sensor pinned at 11 counts | `s13_selfcheck.py hand`, `s23_hand_drain.py pin` | every row with a hand or pin below 15 counts: TRACK_FAULT at ≤ 1.60 s |
| **T3 mid-turn** | wrong-way and dead output mid-turn, 12-40 km/h | `s13_selfcheck.py mid` | wrong-way ≤ 1.30 s after the fault; dead ≤ 2.50 s; stuck at the limit ≤ 10.5 s (the stall excuse, accepted case A4) |
| **T4 no trip in tight turns** | 504 ceiling-limited tight turns and exits | `s13_selfcheck.py notrip` | 0 TRACK_FAULT of 504 |
| **T5 no trip on replays** | the 14 replayed turns (r9b) | `s14_replays.py` | TF 0 on every row |
| **T6 no trip on driver corrections** | ASSIST rows (counter and helping hands 15-60 counts, 30/60 km/h) and the 6 driver-led hand-over turns | `s15_assist.py`, `s21_handover.py` | TF 0 on every row |
| **T7 driver hold** | a steady hand of 11-60 counts against a plan step, both directions, 8 speed and step pairs | `s23_hand_drain.py steady` | 272 cases, 0 trips |
| **T8 engage gate** | GATE_TOL16 is a code constant of 36 (2.25 deg), between latch_tol16 (≤ 32) and latch_tol16 + DR_ADD16 | consts.py assert; spec27 test `test_r28r5_gate_edge_is_its_own_tolerance`; the r28_r5_gate_edge golden in 8.2 | the test passes; the golden shows 37 refused and 36 accepted with 0 mismatches |
| **T9 gate cost on the corpus** | engages ending in the accept fault, 494 chains; gate refusals on quiet ≥ 30 km/h ticks, 660 chains | `s24_gate_accept.py`, `s24_gate_band_fix.py` | at 2.25 deg: all chains ≤ 0.05 %, 0 chains over 1 %, worst chain ≤ 1.0 %; 0 chains with the gate refusing > 10 % of quiet ticks at any latch tolerance |
| **T10 trip hold** | after TC_TRIPS_MAX = 2 trips no run starts until power-off; the count survives a STATE_FAULT re-init through the kept pair; a broken pair counts as 2 | `trips_state_fault.py`; spec27 tests `test_r28r5_trip_count_survives_a_state_fault` and the r28_trip / r28_r5_trips_kept goldens | both upsets give 0 steering ticks after; the tests pass; the goldens have 0 mismatches in 8.2 |
| **T11 drift check** | quiet-tick error above latch_tol16 + DR_ADD16 (3 deg on r9b) counted to DR_N = 250 | `s22_drift_spread.py` (454 routes, 660 chains, dev + held-out) | 0 counter events at thresholds ≥ 2.5 deg for M 125, 250 and 500; worst 250-tick sustained error ≤ 2.5 deg |
| **T12 hand-over before stock's lockout** | law_stock_n + ⌈min(d_max, 1724) / rl_release_d⌉ ≤ HAND_OVER_TICKS = 350 (stock exits at 375) | validate_cal (cross rule hand_over) on the image's block; `s17_q4_r9b.py` (worst hold, pulse and dip patterns, G 128-1024); `s21_handover.py` | the rule holds (r9b: 120 + 216 = 336); worst stock count ≤ 350 in both studies |
| **T13 ease-off and hold levels** | the hand law eases from h_lo = 614 (24 counts); the stock-counter latch works from 30 counts; the hold level TC_HOLD_T = 384 (15 counts) is a code constant | consts.py and calibration values; spec27 tests | h_lo ∈ [24, 36] counts × 25.6; TC_HOLD_T = 384; the spec27 suite passes in full |

## Accepted cases (owner decisions 2026-12-10; each must reproduce as documented)

| id | case | pass threshold |
|---|---|---|
| A1 | torque sensor stuck at 25-29 counts with dead or wrong-way output | not caught, as documented (`s23_hand_drain.py pin` rows "pinned 20-29": never) |
| A2 | sensor reading ≥ 15 counts pushing away from the plan against the output | the counter holds: s23 pin rows ≥ 15 counts never trip |
| A3 | a real hand ≥ 15 counts during a dead or wrong-way fault | not caught while the hand stays: s13 hand rows at 15 and 20 counts are "never" |
| A4 | column stuck at the limit mid-turn | caught in ≤ 10.5 s (T3) |

If an accepted case starts to trip, it is a behaviour change. It fails 8.10 just as a missing trip does, so that a
reviewer looks at it.

## Strictness and stamp

- 2.6.4's rules carry over: every proof must pass, and the stamp is written only then.
- The stamp's `proofs` list adds `wp8.10-rev28-selfcheck`. The builder's E.2 still requires the eight wp8.1-wp8.8.
- The stamp carries the criteria label above. A for-car build further needs E.3: the owner's release file naming the
  image sha256.
