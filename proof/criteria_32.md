# WP8 proof criteria for firmware revision 3.2 (V5.2)

Written 2026-12-17, before any 3.2 suite run. suite.py pins this file's sha256 (CRITERIA32_SHA); the stamp cites it.

- This file restates criteria_31.md for 3.2 and loosens nothing in it. Every 3.1 threshold (T1-T17, A1-A4, D1-D4,
  S1a/S1b) stays as it is. The changes are the pins (U0, U1, U2), the 3.2 mutants and one new proof, 8.13. The two
  owner rulings of 2026-12-15 are **not** carried over (U2).
- **How it was adopted.** By the owner's session sign-off of 2026-12-17, given in the conversation. These were
  approved: (1) the fast feedback frame on 0x219; (2) P1 in the firmware, with no trim on the host side; (3) wire THETA
  carries the trimmed theta_law, and the learned trim goes on a 0x6B3 page; (4) P1's constants are code constants and
  the calibration stays cal_target_r9c (CAL_ID 0xFA90); (5) the host alert change; (6) V5.1 acceptance stays during
  rollout. The coordinator's task also asked for "criteria at least as strict as 3.1 plus P1 checks". This file is
  that, and it rests on nothing more.

## What 3.2 changes

- **Fast frame on 0x219** (REV32). Stock ROM halfword 0x42C78 (CCP handle 2's ID) goes from 0x6B2 to 0x219. Only the
  checksum seed changes; bytes 0-6 are as 3.1.
- **P1, the THETA trim** (REV32_TRIM, ERRATA N6). The trim is learned on quiet ticks at 55 km/h and above: SAS valid,
  |MOTOR_W| <= 2 deg/s, |DRIVER_T| <= 3 counts, |slot| <= 300. It moves toward SAS - theta with tau 10.08 s, at most
  0.0501 deg/s, clamped to +-1 deg. It is applied with k(v) = clip((v - 40 km/h) / 15 km/h, 0, 1). theta_law = theta +
  k x trim feeds the law, the FF, the stall check, TRACK_FAULT, the reset pin, ASSIST and the taper. The latch, the
  mismatch and drift monitors and the engage gate read the raw theta. Every unlatched path and every init clears the
  trim. New state words: trim_q16 0x0BC, trim_app 0x0C0, trim_learn 0x0C2, so STATE_USED is 0x0C4. The new TRIM
  0x6B3 page (id 4) takes the second LOOP slot of PAGE_SEQ; telemetry layout stays 5.
- **State base in r13** (cave.h st_base). The trampoline saves r13, loads STATE_BASE, then restores r13. The builder's
  scan carries the constant callee-saved r13 into callees. Cave 13390 B (190 B free).
- **Unchanged:** the calibration (cal_target_r9c, version 12, 4084 bytes), the stock torque ceiling, the slew and its
  monitor, the rates, the snapshot, and the seed path (seed.o never touches r13).

## U0 inputs and image

- **Spec 3.2.** `EPS_SPEC_DIR=spec30` with `REV27=1`. BUILD_ID 0x14, CAL_VERSION 12, LAYOUT 5. Profile key: the 3.1
  key with BUILD 0x14, `REV32 = True` and `REV32_TRIM = True`.
- **Cave.** b83708f0 (`b83708f0b3c2ed3b719a09adf31cee452c27578f6fddece04eccf8f2572acc96`, 13390 B at 0x4BB00). The
  suite refuses the 3.1 cave 1b70b75d, and also fa802330, the 3.2 cave from before P1.
- **WP6 review.** firmware/review of the 3.2 cave (addresses.py with r13 fixed at STATE_BASE per function).
- **Primary image.** cal_target_r9c (CAL_ID 0xFA90): the builder's TEST image of the 3.2 cave, sha256
  `64d140e769d595c1991e520d1a063f478a13791507255e8553277e94d1accd09` (2026-12-17). The TEST image is the car build of
  the same calibration.
- **P0 identity.** The image's cave must be b83708f0 and its block version 12. Negative controls, read only: the 3.1
  r9c image (cedbe5c7, cave 1b70b75d), the 3.0 r9b, the 2.9 r9b and the 2.8 r9b images must each fail.

## U1 runs

- As criteria_31 U1, with these pins.
- **Mutants.** Every 3.1 control plus `--rev32`, five in all:
  - neg_r32_old_id (the fast frame back on 0x6B2)
  - neg_r32_trim_apply_20 (k(v) from 20 km/h)
  - neg_r32_trim_no_clamp (no clamp on the read or on learning)
  - neg_r32_trim_monitor (the mismatch and drift monitors on the trimmed theta)
  - neg_r32_trim_no_reset (the trim survives an unlatch)

  Built by proof/build_neg32.sh (proof/out/neg32), whose _plain must reproduce cave b83708f0. The equivalence and
  deviation lists stay the 3.1 lists (spec30/negative_controls.py EQUIVALENT_31 / DEVIATIONS_31 / DIRECT_TESTS_31),
  with nothing new listed: every P1 mutant has to be caught by the ladder.
- **8.7.** verify/closedloop87_32: a copy of closedloop87_31 with the 3.2 pins (images builder/out/final32_*, cave
  b83708f0, neg32, a spec guard that needs the 3.2 profile key). Thresholds, N6W and N5M are unchanged.
- **8.10.** As 3.1 (T1-T17, T3 stuck <= 11.1 s). The proof id is still `wp8.10-rev31-selfcheck`, because the profile
  is a superset. The studies run from the 3.2 study folder: v52_2026-12-17/study32, made by proof/mk_study31.py,
  whose s29 build gate now also takes 0x14.
- **8.11.** As 3.1 (D1-D4, same drives, same thresholds), on the 3.2 spec.
- **8.12.** As 3.1.
- **No hang.** As 3.1.

## U2 values restated for 3.2

- **8.1 L1 stack window.** D = 360 bytes and seed 88 B, from cost.py on cave b83708f0 (3.1: 364 / 88; the trampoline now pushes 16 bytes, not 12, and the cave below it 344 bytes, not 352). The file
  is proof/stack_window_32.json, and the suite's bare_cost must reproduce it.
- **8.5 stack depth under timing stress.** The strict rule: the image is never deeper than stock. The 16-byte allowance
  of ruling_2026-12-15_a86a_l6.md covered image cedbe5c7 only. The 3.2 image gets it only if the owner rules for it
  (suite.RULED32_IMAGES["8.5"], empty: no 3.2 image has this allowance). evaluate.py reports beside the verdict how far below stock the image goes, and whether it
  stays within 16 bytes.
- **8.6 A86 part (a).** Exact equality, as 3.0. The bounded (cK) rule of the same ruling is computed and reported
  every time, but it is judged only for an image the owner has ruled on (suite.RULED32_IMAGES["8.6a"]).
  Ruled 2026-12-18 (proof/ruling_2026-12-18_a86a_v52.md): the bounded rule judges part (a) for TEST image
  64d140e769d595c1991e520d1a063f478a13791507255e8553277e94d1accd09. That ruling covers 8.6 (a) only; 8.5 stays strict.
- **State block use.** 0x0C4 (3.1: 0x0BC).
- **Cost** (informational). Worst steering tick 8945 cycles (3.1: 8880; target 6000 as before).
- Everything else in U2 as criteria_31.

## 8.13 the THETA trim (new)

| id | what | pass threshold |
|---|---|---|
| **T1 spec tests** | spec30/tests/test_rev27.py, the P1 and 3.2 tests (evaluate.P813_TESTS): layout and ids; k(v); the learning step, slew, tau and clamp; the seven P1 goldens behave as designed; each of the four P1 controls breaks its golden; the controls without their fault are the spec; bit-identity below 40 km/h against every V5.1 golden whose speed word never exceeds 80 (only IDENT, the fast checksum and the TRIM slot differ, and TRIM shows 0, LEARN 0); one-tick identity below 40 km/h from any state, with the trim word anywhere in +-1 deg or corrupt; 3.2 without P1 equals 3.1 apart from the fast checksum | every test passes, and every named test runs |

Cave side, judged in 8.2: the seven P1 goldens (p1_learn, p1_gates, p1_clamp, p1_ramp, p1_low, p1_unlatch,
p1_monitor) are part of 8.2's golden corpus, which the cave must match tick for tick. The four P1 mutants are on 8.2's
ladder and must be caught.

Negative control: run the one-tick identity check of T1 with the control's apply speed (k from 20 km/h, trim word at +1
deg, ticks at 20-40 km/h of p1_low and p1_ramp) against the spec without P1. It must find a difference.

## Accepted cases

A1-A4 exactly as criteria_30.md.

## Strictness and stamp

- As criteria_31: every proof must pass before the stamp is written. The stamp carries `"criteria": "criteria_32.md
  (owner session sign-off 2026-12-17)"` and the file's sha256. Its proofs list `wp8.10-rev31-selfcheck`,
  `wp8.11-rev31-dropout`, `wp8.12-rev31-ff-bound` and `wp8.13-rev32-trim`.
- No stamp for a calibration without a confirmed_cals.DECISIONS entry. cal_target_r9c has one (DECISION_31).
- A for-car build also needs E.3: the owner's release file naming the image sha256
  (release_m1/owner_decision_cal_target_r9c_b14.json).

## Notes for the reader of a result

1. A 3.2 image that fails 8.5 or 8.6 (a) only because the 2026-12-15 rulings were not carried over gets no stamp. The
   owner can rule for that image, per rule (suite.RULED32_IMAGES["8.5"] / ["8.6a"]), after which only evaluate.py needs to run again; no run is
   repeated.
2. 8.10 was set on cal_target_r9b and runs here on r9c (row labels keep the r9b name). If a row fails its 3.0
   threshold, that is a finding for the owner, not a reason to move the threshold.
