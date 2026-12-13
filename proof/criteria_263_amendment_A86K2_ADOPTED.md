<!--
Copyright (c) 2026-, Zeph Leggett.
This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
-->
# ADOPTED amendment A86K2 to 8.6 refuse (parts cK and dK), build-12 profile (adopted by the owner 2026-12-08)

Status: ADOPTED. The owner's words (DECISIONS.md 2026-12-08, owner, asked "Do you adopt the extended refused-messages
rule (a command difference allowed only when reproduced from the differing sensor reading, within 12 steps, with
nothing written by the refusal path), and confirm that today's tuning carries the new wheel-speed cap table flat at
its existing value?"): "Yes to both". It is criteria.md "Amendment A86K2", appended as a dated amendment written after
the failing runs, with A86 (c) and (d) kept there as history. It replaces A86 (c) and (d) for the build-12 profile
(spec 2.6.3 and later) only; build 11 keeps A86 as proven. This file carries the rationale, the negative controls,
the positive results and the effect on build 11. The adoption covers the parts below exactly; nothing weaker was needed
(no longer window, no further excluded field, no magnitude allowance), so nothing is left as a proposal.

It grew from criteria_262_amendment_A86K_PROPOSED.md (dK1-dK3, unchanged here) with the part (c) question of that
file's section 6 answered as described to the owner: (cK).

## 1. Why A86 (c) and (d) cannot hold for the FIR law

Spec 2.6.2 (and 2.6.3) filter the motor speed with a 12-tap FIR on the raw reads (wop_h0..wop_h10). A read that differs
between the refuse and the good run stays in the history for 11 more calls by design, so the control part differs
through the entry of call i+11 and A86 (d) ("equal again at the entry of i+2") fails on every drive whose refuse run
reads a different motor speed. Through the FIR's first tap (17/64) a one-count motor-speed difference can move w_op
and so the slot on a call whose own reads are equal, which A86 (c) ("a differing read at that call") does not allow.
Both are properties of a finite filter, not of the refusal path.

## 2. The rule (criteria.md "Amendment A86K2"), K = 12

- (dK1) nothing between calls writes the control part, in either run;
- (dK2) after a differing cave-read input at call i the control part is equal again at the entry of call i+12; a later
  differing read restarts the window; a differing read in the last 12 calls fails;
- (dK3) d_pre and id_flags are left out of dK2 only if the per-call liveness check shows them dead on every call;
- (cK) a slot or 0x5038 difference only on a cave call within the 12-call window of a differing read, given by each
  run's own entry state and reads through the spec, with both runs equal to the spec on every call and dK1 holding.

Parts (a), (b) and (e), the runs and the reproduction / alignment preconditions are A86's, unchanged.

## 3. What the rule gives up and what it adds, against A86 (c) and (d)

Gives up:
- **A longer window.** Hidden control state may differ for up to 11 calls (44 ms) after a differing read instead of
  1, and the slot / 0x5038 may differ on calls up to 11 after the read instead of only at it. A refusal-caused change
  that the history forgets within 12 calls and never shows in an output is not caught by dK2 or cK; dK1 exists for
  that case (the control refusal_writes_hist is caught by dK1 alone).
- **The cross-feed.** A86 (c) fed each run's state with the other run's reads as well (four combinations). With a
  window that spans several calls, the other run's reads at the item's call do not explain its slot, so cK checks each
  run's own state with its own reads. That the two runs differ only because of the reads is carried by dK1 (nothing
  else writes the control state) and by both runs equalling the spec on every call.
- **d_pre / id_flags** are not counted while measured dead at entry.

Adds:
- **dK1**, which neither A86 part checked: no write to the control part between calls, in either run.
- **Both runs equal to the spec on every call** (A86 (b) asks it of the refuse run only).
- **dK3**, a measured liveness proof instead of an assumption about per-call outputs.
- **A rule that passes a finite filter and fails every infinite-memory one** (the IIR, a flipped integrator bit) and is
  tight: 13 taps fail at K = 12.

Magnitude: no bound on the size of a difference is part of the rule ("equal to the spec on every call" implies none).
A bound from the FIR weights and the gains was not derived: the slot passes through kpo / kpi, the integrator, the
rate limit and the authority ramp, and a sound bound over that chain is not a short derivation; a loose one would add
nothing a reader could check. The evaluator reports the largest slot and 0x5038 difference and the largest distance
from the read instead (section 5).

## 4. Negative controls (each must fail; each did)

On the image's own drive-279 files (proof/a86k2.py controls, evaluate.a86_synthetic):

| control | what it breaks | part that fails |
|---|---|---|
| A86_a_free_cave_row_changed | one free-cave 0x5038 row +1 | (a) |
| A86_b_one_mismatch | one spec mismatch in the refuse run | (b) |
| A86_c_untraced_5038 | 0x5038 +1 on a call with equal reads, outside every window | cK |
| A86_c_slot_not_from_reads | a differing read with a slot +3 the spec does not give | cK |
| A86_d_no_reconvergence | i_q16 low bit flipped for 4 calls with equal reads (side records) | dK |
| A86K2_cK_out_of_window | slot and 0x5038 +1, 40+ calls from any differing read | cK |
| A86K2_cK_in_window_not_spec | slot +3 at a differing read's call | cK |
| A86K2_cK_good_run_mismatch | one spec mismatch in the good run | cK |
| A86K2_refusal_writes_hist | wop_h0 + 1 between calls after every differing read (gone within K) | dK1 |
| A86K2_wop_13tap | negative_controls.Wop13Tap, K stays 12 | dK2 |
| A86K2_iir_on_history_spike_pair | the 2.6.1 IIR on the good run with MOTOR_W + 1500 on 5 steering calls | dK2 |
| A86K2_i_q16_flip_between_calls | i_q16 low bit flipped between two calls far from any read | dK1, dK2 |
| A86K2_d_pre_live | d_pre's entry value added to i_q16 on every steering call | dK3, dK2 |
| A86K2_syn_i_q16_flip(A86 d control) | A86's synthetic i_q16 control judged by dK | dK1, dK2 |
| neg86 pair (emulated, neg_a86_hb_ref_m16) | the hand-back steps ref_m16 | fails on the r8n TEST image (7ecfabc8), drive 279: (a) 29 free-cave 0x5038 rows differ; cK 2 of 30 items fail (no differing read in the window; largest slot difference 30, 0x5038 10); dK1 52 between-call writes (ref_m16), dK2 7197 violations; the rule fails; the mutant cave against the true spec fails (b) with 3207 mismatching calls. The pair itself equals its mutant spec (0 / 0) |

The replay-based controls run the spec on the recorded entry blocks and reads (the plain replay reproduces the
record); they are spec-level, not emulated mutants. proof/test_a86k2.py asserts on an image directory that every one
of them fails and that the rule passes the image's own runs.

## 5. Positive results

Smoke runs of the 2.6.3 TEST image with the owner-confirmed calibration cal_target_r8n (image sha256
7ecfabc8c6e046e448e76f0fe4df591415c7bef669ebee01e7dc4dfe4925a8a3, CAL_ID 0x7D80, cave d0534867) made by
control/rev263_2026-12-08/img_run263.sh into a scratch directory with the canonical emulator; not suite runs.

| drive | differing reads | A86 (d) | A86 (c) | (a) | (b) | cK | dK | max h (field) | d_pre / id_flags live | largest slot / 0x5038 diff |
|---|---|---|---|---|---|---|---|---|---|---|
| 279 | 54 | fail (490) | pass | pass (0 rows) | pass | **pass** (0 items) | **pass** | 11 (wop_h10) | 0 / 0 | 0 / 0 |
| cx5_0 | 2 | fail (40) | pass | pass (0 rows) | pass | **pass** | **pass** | 11 (wop_h10) | 0 / 0 | 0 / 0 |

On r8n neither drive has a slot or 0x5038 difference, so these runs exercise cK only through its controls. The case
cK was written for is the 2.6.2 r8k smoke pair on cx5_0 (image 1ac0fc68..., where A86 (c) failed): evaluated read
only with the same code (information, not a verdict on a superseded image), cK passes its 6 items (calls 682-688, slot
differences up to 6 counts, 0x5038 up to 2, each 0 or 1 call after a differing read and given by each run's own state
and reads) and dK passes (9 differing reads).

Effect on build 11 (image 802b4f42c62d..., spec 2.5.4, read only; not rewritten): its stored 8.6 refuse pass stands
under A86. It would also pass A86K2: both runs have 0 spec mismatches on 279 and cx5_0, (dK) passes on both
(criteria_262_amendment_A86K_PROPOSED.md section 5: every difference gone by the entry of i+2), and every A86 (c)
item passes cK (its differing read is at the item's own call, inside the window, and the own-state feeds are two of
the four A86 (c) checks). The 2.6.1 image fails dK on 279 (wop_f differs 12 calls after its read), so the rule does
not let the 2.6.1 IIR through.
