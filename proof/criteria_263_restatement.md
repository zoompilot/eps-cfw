<!--
Copyright (c) 2026-, Zeph Leggett.
This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
-->
# WP8 proof pins for spec revision 2.6.3 (build 12), written before any suite run on it, 2026-12-08

Status: pins and run set for the build-12 profile, recorded beside criteria.md (not in it). They carry the 2.6.2
restatement (criteria_262_restatement.md, T0-T2) to 2.6.3: BUILD stays 0x0C and CAL_VERSION 8, spec 2.6.2 is
superseded and is never proven, so the suite's build-12 profile now means 2.6.3. No rule of criteria.md is changed,
restated or loosened here. Every rule and amendment (A86, X1, M2, N6W) applies as written, with the values below in
place of the 2.6.2 ones, and 8.6 refuse is judged under the ADOPTED amendment A86K2 (criteria.md, 2026-12-08; parts
cK and dK in place of A86 (c) and (d), build-12 profile only; criteria_263_amendment_A86K2_ADOPTED.md).

## T0 inputs and image

- Spec 2.6.3: `EPS_SPEC_DIR=eps_angle/spec26`, consts.py sha256 b16830de66ff9e2004995d46d74d0f5be32208a95ba6299e3313ceda0ebd98a9, BUILD_ID 0x0C, CAL_VERSION 8, LAYOUT 4.
  Profile key: BUILD 0x0C, CAL_VERSION 8, `WOP_FIR_W` and `FF_CLAMP_AUTH = True` in consts.py (2.6.1, 2.6.2 and 2.6.3
  accept the same calibration blocks, so the spec text and the cave sha256 tell them apart). A build-12 spec without
  FF_CLAMP_AUTH (2.6.2), without the FIR (2.6.1), any other CAL_VERSION (2.6.0), or the caves 9ec01e5b (2.6.2),
  07c4b2d4 (2.6.1) or 41f4db1a (2.6.0) is refused by suite.py and loopx.py (no profile), not evaluated.
  verify/closedloop87_263 refuses the same, and verify/closedloop87_262 now refuses spec 2.6.3.
- Cave d0534867 (cave.bin sha256 d0534867cf33234efd58d454a943bee986780c239257ef687021cf22ac704770, 12354 B, 190 B free before the calibration block at 0x4EC00).
  Pinned input: builder/out/inputs/cave_d0534867, a copy of firmware/out/cave with src/ = firmware/cave, generated from
  the committed consts.py (its gen_consts.h records b16830de), so builder check 4.20 passes on the pin as made.
- Builder: build_m1.py unchanged, `--cave-sha256` pinned, `--wp6-review builder/out/inputs/wp6_review_263_6d84f2f7/review`
  (emu/, gen/ and review/ equal firmware/emu, firmware/gen and firmware/review at the 2.6.3 cave commit).
- Images (TEST, not for a car; values are proposals the owner has not confirmed): cal_target_r8n, owner-confirmed 2026-12-08 (confirmed_cals.DECISION_263; CAL_ID 0x7D80, block sha256
  30955de8e9d2970304c3c16f4028ffb0a3873cccc5c0dcde6e63e9c4c5903a1c),
  7ecfabc8c6e046e448e76f0fe4df591415c7bef669ebee01e7dc4dfe4925a8a3 (builder/out/final263_r8n; builder 87 checks PASS, 4.20
  on the pin as made, 190 bytes free before the calibration block). This is the image of the coming proof run.
  Comparison: cal_target_r8m (TEST ONLY, not confirmed; CAL_ID 0xB2A5),
  99ce5f7004227100862ea0250998e6d857141350c1e2659476b9b2b52367d5a2 (builder/out/final263_r8m). The proof profile accepts
  cal_target_r8k too (2.6.2's calibration, CAL_ID 0xA07B, block unchanged); no 2.6.3 r8k image was built.
- P0 identity (build12_identity): the image's cave is d0534867 and its block is version 8. Negative controls, read only:
  the 2.6.0 r8f image (proof/out/bde8eb17.../image.bin), the 2.6.1 r8k image (proof/out/7a4dce3f.../image.bin) and the
  2.6.2 r8k TEST image (builder/out/final262_r8k, 1ac0fc68...) must each fail that check. They carry blocks 2.6.3
  accepts (r8k: the same CAL_ID 0xA07B); only the cave check refuses them.

## T1 runs

- As 2.6.2 T1, with the full set on each of cal_target_r8k, cal_target_r8m and cal_target_r8n (the owner chooses
  between r8m and r8n; r8k is the 2.6.2 calibration, kept for comparison); no fd-family calibration. Stock-side runs
  re-run into proof/out/stock263 with today's canonical harness.
- Mutants: every control of neg/apply.py 9c9fcedc (pinned as builder/out/inputs/neg_apply_9c9fcedc.py), built by
  proof/build_neg.sh from the pinned sources into proof/out/neg263 with _plain (must reproduce cave.bin d0534867).
  Against neg262: neg_ff_sign_wrong is re-anchored on stage_ff's new last line; added (apply.py --rev263):
  neg_ff_clamp_missing, neg_ff_clamp_uses_ffcap, neg_ff_clamp_one_sided, neg_ff_clamp_before_kv (143 controls in
  all). All under the M2 key with its coverage condition.
- Superseded caves as negative controls (stricter, not a criteria change): the suite refuses to run with
  WP8_CAVE_SHA256 set to 9ec01e5b, 07c4b2d4 or 41f4db1a, and P0 refuses their images (above).

## T2 values restated for 2.6.3

- 8.1 L1 stack window: D = 300 bytes (cost.py on cave d0534867, firmware/results263/cost26.json), window
  0xfff8be4c..0xfff8bf77, seed 88 B; file proof/stack_window_263.json, written before any loop run; the suite's bare_cost must
  reproduce it. loopx.py reads it.
- State block use: STATE_USED 0x0A2 (unchanged; 2.6.3 adds no state).
- Cost (cost.py, same corpus and method as 2.6.2's 8709): worst steering tick 8881 cycles (tx; 2.6.2 8709, +172 for the clamp), 8220 (no tx; 2.6.2 8048); worst init 22388 (unchanged). Informational; no criteria value depends on it.
- 8.7: verify/closedloop87_263 (a copy of closedloop87_262 with these pins: images builder/out/final263_<r8k|r8m|r8n>,
  cave d0534867, mutants neg263; spec guard needs FF_CLAMP_AUTH). Thresholds and N6W as 2.6.2 T2, not re-picked.
- 8.6 inert bounds from consts.inert_release_bound_ms for 2.6.3 and the image's calibration.
- 8.6 refuse: A86 (a), (b), (e) and the A86 controls as adopted, with A86K2 (cK), (dK1)-(dK3) and its controls in place
  of (c) and (d) (criteria.md "Amendment A86K2"). proof/proposed262.py stays as the 2.6.2 opt-in history; it decides
  nothing.
