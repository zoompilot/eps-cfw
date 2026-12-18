# WP8 proof criteria for firmware revision 3.1 (V5.1) (adopted 2026-12-15 under the owner's session sign-off)

Written 2026-12-14 and 2026-12-15, before any 3.1 suite run. **Status: adopted.** suite.py pins this file's sha256
(CRITERIA31_SHA); the stamp cites it.

- This file restates criteria_30.md for 3.1 and edits nothing in it. Every 3.0 threshold, T1-T17 and A1-A4 included,
  is unchanged. The changes are the pins (U0, U1, U2), the 3.1 mutants, and two new proofs, 8.11 and 8.12.
- **How it was adopted.** Not item by item.
  - Owner 2026-12-14: the first five changes approved in principle, the self-check hold as "Full hold" (with it D3's
    1.10 s for a stuck output mid-turn); "I approve, continue and complete the firmware so we can test on car"; D2's
    3.0 s for an excess error under 6 deg; D4 as a test.
  - Owner 2026-12-15: "yes, judge 0.6x too. Use all of the angle logs we have available" (the 0.6 plant in D2 and
    D4, 15 drives in D1).
  - Owner 2026-12-15, a session sign-off of the coordinator's recommendations as a whole, given directly
    in the main session: "I sign off on what you recommend for this session, I expect to come back to the safe, performant,
    and dropout free firmware ready to flash on unstable-danger", then "I want the BEST implementations in this
    firmware, you have 8 hours to build and proof it" and "dropout is a safety issue we do not want to happen".
    Everything else here rests on that: the sixth change (the integrator), the final cal_target_r9c, 8.12 as a
    proof, the pins, the mutant list, the 8.10 studies on r9c with their 3.0 thresholds, D2's "within 2.0 deg of the
    plan" rule, D2's recovery on the 0.6 plant reported and not judged, the run counts 8.11 checks.
- Owner rulings 2026-12-15 (ruling_2026-12-15_a86a_l6.md, "I approve 1 and 2", given directly in the session): 8.6
  A86 part (a) by the bounded rule, and the 16-byte stack allowance of 8.5 extended to image cedbe5c7 (U2).

## What 3.1 changes

- **Feed-forward clamp.** The whole feed-forward (capped part plus kv) is saturated to min(A(v), dlim of the tick),
  not A(v) alone (spec ff_dlim; cave stage_loop).
- **Self-check, wrong push.** A tick counts TC_KW only if the delivered output pushes away from r by more than
  dlim / 8 and by more than this tick's feed-forward pushes away from r. Otherwise 1.
- **Self-check, unwind hold.** A tick is explained (counter held) when the slew limiter is active, the delivered
  output still pushes away from r and this tick's demand d_pre is toward r.
- **Integrator.** It unwinds I_FAST (4) times as fast while it opposes a loop error above I_FAST_E_A (2 deg),
  stopping at zero; and it is cut to I_ZC (100 output units) on a tick where the shaped reference crosses zero with
  |v_q8| above v_freeze_q8. Code constants, no state.
- **Calibration.** cal_target_r9c = cal_target_r9b with ffcap_d [650, 900, 862, 862, 862, 862] and
  ks_q16 [15324, 18729, 18432, 20480, 26624, 34406]. CAL_ID 0xFA90. confirmed_cals.DECISION_31.
- Unchanged: the stock torque ceiling, the slew and its monitor limit, the 250 deg/s target rate, the speed rows, the
  state block (0x0BC), the calibration layout (version 12, 4084 bytes), telemetry layout 5, the snapshot. 3.1 adds no
  state word and no calibration word.

## U0 inputs and image

- **Spec 3.1.** `EPS_SPEC_DIR=spec30` (the folder keeps its name) with `REV27=1`. BUILD_ID 0x13, CAL_VERSION 12,
  LAYOUT 5.
  - Profile key: the 3.0 key with BUILD 0x13 and `REV31 = True` in consts.py.
- **Cave.** 1b70b75d (`1b70b75d3a7af49b20468e77f957119013fd902b98296f11e8497d67da042aaf`, 13514 B at 0x4BB00; 3.0:
  13370 B). The suite refuses the 3.0 cave a65aac45 under this profile.
- **WP6 review.** firmware/review of the 3.1 cave.
- **Primary image.** cal_target_r9c (CAL_ID 0xFA90), sha256
  `cedbe5c7e45751ba2728418f7c1aca81946921bae673f5edb8c6c5b306616df1` (builder, 2026-12-15). TEST image = car build of
  the same calibration.
- **P0 identity.** The image's cave is 1b70b75d and its block is version 12. Negative controls, read only: the 3.0
  r9b image (24c06ac3, cave a65aac45), the 2.9 r9b image and the 2.8 r9b image must each fail.

## U1 runs

- As criteria_30 U1, with these pins: stock-side runs unchanged; harness = the 3.1 review pin's emu/.
- **Run set.** The full set belongs to owner-confirmed calibrations (confirmed_cals.DECISIONS): cal_target_r9c is
  one (DECISION_31). (`WP8_FULL_PROPOSED=NAME` gives an unconfirmed calibration the full set; such a run is never
  stamped.)
- **Mutants.** Every 3.0 control (they still apply to the 3.1 sources) plus `--rev31` (13):
  - neg_r31_ff_dlim_removed (the feed-forward not cut to dlim)
  - neg_r31_ff_dlim_one_sided (cut on the positive side only)
  - neg_r31_wrong_push_30 (the 3.0 wrong-push rule)
  - neg_r31_unwind_never (no hold)
  - neg_r31_unwind_always (the hold on every tick outside the band)
  - neg_r31_unwind_wrong_sign (held when the demand is away from r)
  - neg_r31_unwind_any_output (held whichever way the output pushes)
  - neg_r31_i_fast_removed, neg_r31_i_fast_no_zero_stop, neg_r31_i_fast_wrong_sign (the fast unwind)
  - neg_r31_i_zc_removed, neg_r31_i_zc_ungated (no v_freeze gate), neg_r31_i_zc_on_zero (0 counted as a side)
  Two 2.8 controls, neg_r28_wrongway_removed and neg_r28_led_excuse_any_output, are no longer told from the spec by
  any 3.0 golden under the 3.1 rules; the goldens r31_wrong_way and r31_wrong_way_led kill them again.
  Four 2.3 / 2.6.3 controls of the clamp to A(v), neg_auth_cap_ignored, neg_ff_clamp_missing, neg_ff_clamp_before_kv
  and neg_ff_clamp_one_sided, likewise: A(v) >= dlim on every block the cave accepts, so that clamp is idle there
  under 3.1. The goldens r31_auth_flip and r31_auth_flip_neg (auth_d changed in flash after acceptance) kill them.
  Built by proof/build_neg31.sh (WP8_NEG_DIR=proof/out/neg31) with _plain, which must reproduce cave 1b70b75d. The
  list, equivalents and direct tests are in spec30/negative_controls.py (EQUIVALENT_31, DEVIATIONS_31,
  DIRECT_TESTS_31: the 3.0 entries, nothing new listed).
- **8.7.** verify/closedloop87_31, a copy of closedloop87_30 with the 3.1 pins (image, cave 1b70b75d, neg31, a spec
  guard needing the 3.1 profile key) and a worker pool that raises on a dead worker. Thresholds, N6W and N5M
  unchanged.
- **8.10.** As 3.0 (T1-T17); the proof id becomes `wp8.10-rev31-selfcheck`. The studies run from the 3.1 study
  folder (proof/mk_study31.py: the 3.0 folder with a pool that cannot hang and the calibration under proof loaded
  under the name the studies use, cal_target_r9b; each output names the calibration that ran).
- **No hang.** Every subprocess of suite.py, xcheck.py, evaluate.py and every study of run_s28.sh has a deadline, at
  least 3 x the longest run of its kind in the V5 suite of 2026-12-14. A job that passes it is killed with its
  process group and reported by name as FAILED(timeout); the suite goes on to its summary and the proofs whose runs
  are missing fail. logs/heartbeat.log names every running job once a minute.

## U2 values restated for 3.1

- **8.1 L1 stack window.** D = 364 bytes, seed 88 B (cost.py on cave 1b70b75d, ff_cap inlined into stage_ff; 3.0:
  376 / 88). File proof/stack_window_31.json; the suite's bare_cost must reproduce it.
- **8.5 stack depth under timing stress.** The 16-byte allowance of ruling_2026-12-14_l6_stack.md is extended to the
  3.1 image cedbe5c7 (cave 1b70b75d) by the owner's ruling of 2026-12-15 (ruling_2026-12-15_a86a_l6.md, "I approve 1
  and 2"): measured 8 bytes deeper than stock at level 215 on a path that never steers, identical to 3.0; equal to
  stock at 100 / 154 / 205; margin to 0xFFF8B138 2836 B. Another 3.1 cave is held to the strict rule.
- **8.6 A86 part (a).** For 3.1 the free-cave refuse pair is judged by the bounded (cK) rule instead of exact equality
  (same ruling): every slot / 0x5038 difference on a cave call within K = 12 calls of a differing cave-read input,
  given by each run's own entry state and reads through the spec, both runs equal to the spec on every call; the
  read-back of a slot difference on the following tick (MOTOR_CMD) counts as traced to it. Exact equality is reported
  as information. The control A86_a_free_cave_row_changed must still fail.
- **State block use.** 0x0BC, as 3.0.
- **Cost** (informational). Worst steering tick 8880 cycles (3.0: 8854).
- Everything else in U2 as criteria_30.

## 8.10 the self-check and hand rules

T1-T17 and A1-A4 exactly as criteria_30.md, same sources and thresholds, with one exception: T3 "stuck at the limit"
is <= 11.1 s (3.0: <= 10.5 s, measured 10.02 s). The self-check holds its counter while the slew limiter unwinds the
output toward the reference (change 4, owner "Full hold" 2026-12-14, who accepted a stuck output mid-turn being caught
up to 1.0 s later; D3 allows 1.10 s for the same cases): 10.02 + 1.10 = 11.12 s. Measured on 3.1 before the run:
10.86 s. T3 wrong <= 1.30 s and dead <= 2.50 s are unchanged. T14-T16 run with the law under test at 3.1
(T15 and T16 compare it with the 2.9 law, REV30 off, as in 3.0).

## 8.11 the dropout tests (new)

Source: v51_2026-12-14/dropout (criteria_dropout.md with its amendments), run on the spec and the calibration under
proof by proof/run_dropout.sh, one job per test. Each line pass/fail.

| id | what | pass threshold |
|---|---|---|
| **D1 logged drives** | `t1_logged.py`: every logged angle drive replayed open loop: 15 drives (tester 00000103, 0000011c, 0000011d, 00000187, 0000018b, 0000018d, 0000018e, 00000184, 0000018f, f0ff_030, r16a; owner 000001ce, 000001d0, 000001d1, 000001d3) | zero latched faults on every drive; all 15 named drives replayed (a missing data file fails) |
| **D2 override sweep** | `t2_override.py`: closed loop, an assisting hand during turn-in, a long turn-in or the hold, then let go; 20-110 km/h; plant v41_nom at road stiffness 1.0, 0.75 and 0.6; 480 judged runs (the fixed 30-count hand is reported, not judged) | no latched fault with or without the hand on all three plants; on the 1.0 and 0.75 plants, after release the error is within the no-hand baseline's + 1.0 deg, or within 2.0 deg of the plan, within 2.0 s (3.0 s when the excess error never passes 6 deg) and stays; on the 0.6 plant the recovery is reported, not judged |
| **D3 still catches a wrong EPS** | `t3_wrong_eps.py`: s13 fault injection on v41_nom, fit16a, v42_nom and v41 at 0.75, plus the no-fault tight turns | every fault spec30 catches (189) caught no later than spec30 + 0.10 s (a stuck output mid-turn: + 1.10 s); no trip in the no-fault set (672) |
| **D4 plans and knocks** | `t4_plans.py`: hands-off exit, fast exit, S-curve (three reversal times) and chicane plans and knocks on the wheel; plants at 1.0, 0.75 and 0.6; 1344 runs | no latched fault; self-check counter peak at most 125 of 250; |FF| <= dlim on every tick |

Negative control: the checker on a copy of the outputs with a fault added to D1's and D4's verdict and D3's turned
to FAIL must fail.

## 8.12 the static feed-forward bound (new)

On the calibration block as it sits in the image, at every speed word v = 0..600, dlim(v) = min(d_max, stock limit
at v) (consts.stock_limit):

| id | what | pass threshold |
|---|---|---|
| **S1a** | F(v) = interp_floor(ffcap_d, v) against dlim(v) | F(v) <= dlim(v) at every v |
| **S1b** | the law's feed-forward (spec stage_ff then ff_dlim) at the largest reference and shaped rate of each sign, with dlim(v) and with dlim 1 | |FF| <= dlim on every one |

Information, not judged: the speed words where F(v) + the largest kv term is above dlim(v), so the clamp binds (on
cal_target_r9c: 83..119, the 40-60 km/h segment, by at most 450). Negative controls: S1b with the 3.1 clamp off
(REV31 off) must fail; S1a on cal_target_r9b's block must fail.

## Accepted cases

A1-A4 exactly as criteria_30.md.

## Strictness and stamp

- As criteria_30: every proof must pass, and only then is the stamp written. The stamp carries
  `"criteria": "criteria_31.md (owner session sign-off 2026-12-15)"` and the file's sha256, and its proofs list
  `wp8.10-rev31-selfcheck`, `wp8.11-rev31-dropout` and `wp8.12-rev31-ff-bound`.
- No stamp for a calibration that has no confirmed_cals.DECISIONS entry.
- A for-car build further needs E.3: the owner's release file naming the image sha256.

## Notes for the reader of a result

1. 8.10 was set on cal_target_r9b and runs here on r9c from the 3.1 study folder (row labels keep the r9b name). A
   row that fails with its 3.0 threshold is a finding for the owner, not a threshold to move.
2. 8.12: S1a holds for cal_target_r9c on the tables alone; the whole feed-forward F + kv is inside dlim only through
   the law's clamp (S1b).
3. 8.5 and 8.6 part (a) are judged under the owner rulings of 2026-12-15 (ruling_2026-12-15_a86a_l6.md); see U2.
