# Copyright (c) 2026-, Zeph Leggett.
#
# This file is part of zoompilot and is licensed under the MIT License.
# See the LICENSE.md file in the root directory for more details.
"""Revision 2.5: the calibration values the owner confirmed (eps_angle/DECISIONS.md, 2026-12-07 "owner confirms the
r5 gain values": cal_fd_r5 and cal_target_r5 exactly as in control/rev5/REPORT.md "Recommended calibrations", with
lock 484 deg, cap 470 deg and engage wait 125 ticks). Pinned literally, field by field, every field of the block.

How they were pinned [executed 2026-12-07]: control/rev5/cal_fd_r5.py and cal_target_r5.py (r5lib.cal, built on
spec 2.3) give 42 override fields each; over spec 2.3's defaults that is the full 2.3 field set (57 fields). Against the
2.5 build of the same calibrations (cal_sources._r5) exactly one field differs, lock_a (520 deg in 2.3, [open]; 484
deg confirmed), and one is new, seed_n (125 confirmed). Nothing else changed in the re-expression under the 2.4 / 2.5
bounds, the cap slope rule (a no-op authority table has no slope) or the lock / taper change (cap_a and taper_zero_a
were 470 deg in 2.3 already). So the table below is rev5's values plus those two owner-given values, and no field had
to be adjusted.

Revision 2.6.1 (eps_angle/DECISIONS.md, 2026-12-08 "owner, on the three failing proofs of the build 12 r8k image",
item "Builder tests (8.8, proposal A88)": "Confirm for real"; A88 is not adopted). The owner confirms:
(a) cal_fd_r5 and cal_target_r5 carry kv_q16 = [0] * 6 and kv_sat = 0 in the CAL_VERSION 8 format. Pinned below as
    the two new fields of both sets; every other field of both sets is unchanged.
(b) cal_target_r8k exactly as in the built block: CAL_ID 0xA07B, block sha256
    073e5e61cbe4ced50b862be69bf2e96b97225d5facdbb214d3adf9247ec62e3a, proof/out/7a4dce3f.../builder.cal.txt. Pinned
    below field by field (all 60 fields of consts.CAL_DEFAULT) [executed 2026-12-08: every value compared with
    builder.cal.txt, 60 of 60 equal; serialise_cal of cal_sources.load("cal_target_r8k") rebuilt to CAL_ID 0xA07B and
    block sha256 073e5e61...].
Revision 2.6.3 (eps_angle/DECISIONS.md, 2026-12-08, owner, asked "Which wheel-speed cap do you want confirmed: 400 or
600 deg/s?": "Let's do the 600", with "Yes, I confirm the best tuning"). The owner confirms cal_target_r8n:
cal_target_r8k with w_ref_max 4819 (600 deg/s), kv_q16 [6400, 6400, 4800, 0, 0, 0] and kv_sat 450, every other value as
cal_target_r8k, CAL_VERSION 8. Pinned below field by field (all 60 fields of consts.CAL_DEFAULT) [executed 2026-12-08:
every value compared with the block serialise_cal builds from cal_sources.load("cal_target_r8n"), 60 of 60 equal;
CAL_ID 0x7D80, block sha256 30955de8e9d2970304c3c16f4028ffb0a3873cccc5c0dcde6e63e9c4c5903a1c]. cal_target_r8m (400
deg/s) is not confirmed and is not pinned; cal_target_r8k's pins are unchanged.
Revision 2.6.4 (eps_angle/DECISIONS.md, 2026-12-09, owner, after being shown the three value changes of
cal_target_r8p: "I pre sign your tunings so you can provide final image while I am away"; the entry before it, the
lead's correction, kept r8p unpinned until that sign-off). The owner confirms cal_target_r8p: cal_target_r8n with
ki_q16 [114, 73, 177, 340, 340, 680], ks_q16 [15324, 18729, 24688, 34592, 31328, 43076] and kf_d [14, 14, 55, 78, 78,
66], every other value as cal_target_r8n, CAL_VERSION 8 (control/turn1020_2026-12-08/REPORT.md addendum 6). Pinned
below field by field (all 60 fields of consts.CAL_DEFAULT) [executed 2026-12-09: every value compared with the block
serialise_cal builds from cal_sources.load("cal_target_r8p"), 60 of 60 equal; tests/test_rev264.py
test_r8p_confirmed_pin]. cal_target_r8n's pins are unchanged; cal_target_r8m stays test only. The decision covers
pinning and building the final image file; it does not cover flashing, anything on a car or device, or a statement
that the image is fit for a car.
Final tuning of revision 2.6.4 (eps_angle/DECISIONS.md, 2026-12-09, lead (owner away), "FINAL TUNING for firmware
revision 2.6.4", under the owner's pre-signature quoted above): cal_target_r8q = cal_target_r8n with ki_q16 [114, 73,
177, 228, 227, 272], ks_q16 [15324, 18729, 24688, 34592, 31328, 43076] and kf_d [14, 14, 55, 78, 78, 66], every other
value as cal_target_r8n; the only tuning between r8n and r8p that loses no required margin row against r8n
(control/proof_c87v_2026-12-09/REPORT.md round 2). Pinned below field by field (all 60 fields) [executed 2026-12-09:
compared with the block serialise_cal builds from cal_sources.load("cal_target_r8q"), 60 of 60 equal;
tests/test_rev264.py test_confirmed_build12_cal]. cal_target_r8p was not chosen (it loses 5 required margin rows) and
keeps its pins; it is not the proof profile's primary.
The confirmation covers these values only; it is not a statement about fitness for a car. A car build still needs the
proof stamp for the exact image and the builder's owner-decision file. If the motor-speed smoother fix (8.6) changes any
r8k value or needs a retune, that is a new calibration and needs a new confirmation. cal_target_r8g, cal_target_r8kx
and every other calibration are NOT confirmed and are not pinned here.

Revision 2.8 (owner approval of 2026-12-10 in the round-5 brief of the rev 2.8 trial; there
is no eps_angle/DECISIONS.md entry for it yet, and that file is outside the trial folder): the owner approves
cal_target_r9b with the 16 then pending words exactly as they stood: auth_step_q16 1311, law_up_q16 524, law_release_n
25, w_ref_max 6425, seed_n 50, rl_q10 5296, hands_t_on 256, h_lo 614, h_k_q16 214, h_up_q16 1311, h_dmin 28, h_n 12,
law_stock_n 120, tc_n 250, ast_t 256, ast_a [14400, 8118, 2646, 1294, 574, 346]; every other value as built (r8q's
confirmed values and the accepted 2.7 / 2.8 defaults). Pinned below field by field (all 75 fields of consts.CAL_DEFAULT)
[executed 2026-12-11: every value compared with the block serialise_cal builds from cal_sources.load("cal_target_r9b"),
75 of 75 equal; CAL_ID 0x13B7 before and after the re-tagging; tests/test_rev27.py test_r9b_confirmed_pin]. The
decision covers these values only; it is not a statement that any image is fit for a car, and it covers no flashing.
cal_target_r9a and cal_target_r9a_swing are not confirmed.

consts.car_refusals: a calibration any of whose tags carries CONFIRMED_TAG names its confirmed set; every field whose
value differs from that set is refused as "owner confirmation pending" (the confirmation covers these values only).
CONFIRMED_TAG keeps its 2026-12-07 text (it is the marker consts and the builder match); DECISIONS names the owner's
entry behind each set.
"""

DECISION = 'DECISIONS.md 2026-12-07 "owner confirms the r5 gain values"'
DECISION_261 = 'DECISIONS.md 2026-12-08 "owner, on the three failing proofs of the build 12 r8k image" (8.8: "Confirm for real")'
DECISION_263 = ('DECISIONS.md 2026-12-08 "owner, asked which wheel-speed cap ... 400 or 600 deg/s": "Let\'s do the 600" '
                '(cal_target_r8n)')
DECISION_264 = ('DECISIONS.md 2026-12-09 "owner, after being shown the three value changes of cal_target_r8p": "I pre sign '
                'your tunings so you can provide final image while I am away" (cal_target_r8p)')
DECISION_264Q = ('DECISIONS.md 2026-12-09 "lead (owner away), FINAL TUNING for firmware revision 2.6.4, under the '
                 'owner\'s pre-signature" ("I pre sign your tunings so you can provide final image while I am away") '
                 '(cal_target_r8q)')
DECISION_28 = ("owner approval 2026-12-10 of cal_target_r9b (rev 2.8 trial round 5 brief; no DECISIONS.md entry yet)")
# Revision 3.1: cal_target_r9c = cal_target_r9b with ffcap_d [650, 900, 862, 862, 862, 862] (r9b [650, 900, 1400, 2208,
# 2208, 2208]) and ks_q16 [15324, 18729, 18432, 20480, 26624, 34406] (r9b [15324, 18729, 24688, 34592, 31328, 43076]);
# every other value as cal_target_r9b's confirmed set. History: on 2026-12-14 the owner approved r9c with ks_q16 x 0.75
# from 40 km/h ("I approve, continue and complete the firmware so we can test on car"); that table was withdrawn on
# 2026-12-15 (the result turned on the scale) and replaced by the fitted one above, which rests on the owner's session
# sign-off of 2026-12-15 for the recommendations as a whole ("I sign off on what you recommend for this
# session, I expect to come back to the safe, performant, and dropout free firmware ready to flash on unstable-danger";
# "I want the BEST implementations in this firmware"): not the owner's word on these
# numbers one by one. Pinned below field by field (all 75 fields) [executed 2026-12-15: compared with the block
# serialise_cal builds from cal_sources.load("cal_target_r9c"), 75 of 75 equal; tests/test_rev27.py
# test_r9c_confirmed_pin]. No eps_angle/DECISIONS.md entry yet. The decision covers these values only: no image, no
# flashing.
DECISION_31 = ("owner session sign-off 2026-12-15 of cal_target_r9c (rev 3.1: ffcap_d at the stock limit's floor from "
               "40 km/h, KS fitted to logged hands-off holds from 40 km/h)")
# Revision 3.3 to rc4 (2026-12-20/21) were V5.3's calibrations: the cal53 words v53_en and set_mask on top of cal_target_r9c.
# V5.3 was dropped and never released. They stay because the tests and the constants use them; none is for a car.
DECISION_33 = "cal_target_r9d (V5.3, never released): r9c plus v53_en 127, set_mask 0x130"
DECISION_33E = "cal_target_r9e (V5.3, never released): r9d with set_mask 0x7FE, every set 1..10"
DECISION_53F = "cal_target_r9f (V5.3, never released): r9e with v53_en 510, item I off"
DECISION_53G = "cal_target_r9g (V5.3, never released): r9f with v53_en 2046, items F and V on as well"
DECISION_53GA = "cal_target_r9g_allon (V5.3, proof image only): r9g with v53_en 2047, every item on"
DECISION_V6 = ('owner, 2026-12-22, for the values of V6 (not a yes to flashing): v53_en 190, set_mask 2046; every other field as cal_target_r9c: ' + DECISION_31)
CONFIRMED_TAG = "[owner confirmed: " + DECISION + "]"
DECISIONS = {
  "cal_fd_r5": DECISION + "; kv_q16 / kv_sat: " + DECISION_261,
  "cal_target_r5": DECISION + "; kv_q16 / kv_sat: " + DECISION_261,
  "cal_target_r8k": DECISION_261,
  "cal_target_r8n": DECISION_263,
  "cal_target_r8p": DECISION_264 + "; not chosen as the final tuning (margin finding, see DECISION_264Q)",
  "cal_target_r8q": DECISION_264Q,
  "cal_target_r9b": DECISION_28,
  "cal_target_r9c": DECISION_31,
  "cal_target_r9d": DECISION_33,
  "cal_target_r9e": DECISION_33E,
  "cal_target_r9f": DECISION_53F,
  "cal_target_r9g": DECISION_53G,
  "cal_target_r9g_allon": DECISION_53GA,
  "R-S1": DECISION_V6,
}

CONFIRMED = {
  "cal_fd_r5": {
    "auth_d": [2208, 2208, 2208, 2208, 2208, 2208],
    "auth_step_q16": 772,
    "cap_a": 75200,
    "d_max": 2208,
    "e_sat_a": 131071,
    "ew_sat": 16000,
    "ff_knee_q8": 492,
    "ffcap_d": [2208, 2208, 2208, 2208, 2208, 2208],
    "flags": 0,
    "g_max": 1024,
    "g_min": 128,
    "global_scale_q16": 65536,
    "i_max_q16": [13107200, 13107200, 13107200, 13107200, 13107200, 13107200],
    "i_step_max_q16": 131072,
    "kd_pd_q16": [5653, 5653, 4522, 4522, 4522, 2261],
    "kf_d": [55, 55, 55, 55, 55, 55],
    "kff_q16": [262144, 262144, 262144, 262144, 262144, 262144],
    "ki_q16": [114, 73, 118, 91, 34, 136],
    "kp_pd_q16": [12486, 10216, 20999, 25540, 23837, 3405],
    "kpi_q16": [5653, 5653, 4522, 4522, 4522, 2261],
    "kpo_q16": [144758, 118439, 304321, 370120, 345446, 98699],
    "ks_q16": [12600, 11692, 11237, 15267, 22815, 29796],
    "kv_q16": [0, 0, 0, 0, 0, 0],   # DECISION_261 (a)
    "kv_sat": 0,   # DECISION_261 (a)
    "latch_ticks": 25,
    "latch_tol16": 24,
    "latch_w_max": 40,
    "law_dn_q16": 4096,
    "law_floor_q16": 0,
    "law_hi": 717,
    "law_latch_n": 13,
    "law_release_n": 50,
    "law_shelf_q16": 32768,
    "law_t0": 461,
    "law_t1": 589,
    "law_t2": 589,
    "law_t3": 717,
    "law_toff": 384,
    "law_up_q16": 256,
    "lock_a": 77440,
    "mm_kt_q16": 0,
    "mm_kw_q16": 2611,
    "mm_ticks": 10,
    "mm_tol16": 96,
    "rate_a2w_q8": 3213,
    "rej_max": 3,
    "rl_d": 5,
    "rl_release_d": 8,
    "seed_n": 125,
    "shaper_acc_max_q8": 819,
    "shaper_k1": 419,
    "shaper_k2": 10486,
    "shaper_rate_max_q8": 40960,
    "spd_axis": [0, 40, 80, 120, 160, 240],
    "stale_ticks": 25,
    "t_freeze": 256,
    "taper_slope_q16": 10,
    "taper_zero_a": 75200,
    "v_freeze_q8": 328,
    "w_ref_max": 8032,
  },
  "cal_target_r5": {
    "auth_d": [2208, 2208, 2208, 2208, 2208, 2208],
    "auth_step_q16": 772,
    "cap_a": 75200,
    "d_max": 2208,
    "e_sat_a": 131071,
    "ew_sat": 16000,
    "ff_knee_q8": 492,
    "ffcap_d": [2208, 2208, 2208, 2208, 2208, 2208],
    "flags": 0,
    "g_max": 1024,
    "g_min": 128,
    "global_scale_q16": 65536,
    "i_max_q16": [13107200, 13107200, 13107200, 13107200, 13107200, 13107200],
    "i_step_max_q16": 131072,
    "kd_pd_q16": [5653, 5653, 4522, 4522, 4522, 4522],
    "kf_d": [83, 83, 83, 83, 83, 83],
    "kff_q16": [262144, 262144, 262144, 262144, 262144, 262144],
    "ki_q16": [114, 73, 118, 91, 34, 136],
    "kp_pd_q16": [12486, 10216, 20999, 25540, 31215, 4540],
    "kpi_q16": [5653, 5653, 4522, 4522, 4522, 4522],
    "kpo_q16": [144758, 118439, 304321, 370120, 452369, 65799],
    "ks_q16": [12600, 11692, 11237, 15267, 22815, 35188],
    "kv_q16": [0, 0, 0, 0, 0, 0],   # DECISION_261 (a)
    "kv_sat": 0,   # DECISION_261 (a)
    "latch_ticks": 25,
    "latch_tol16": 24,
    "latch_w_max": 40,
    "law_dn_q16": 4096,
    "law_floor_q16": 0,
    "law_hi": 717,
    "law_latch_n": 13,
    "law_release_n": 50,
    "law_shelf_q16": 32768,
    "law_t0": 461,
    "law_t1": 589,
    "law_t2": 589,
    "law_t3": 717,
    "law_toff": 384,
    "law_up_q16": 256,
    "lock_a": 77440,
    "mm_kt_q16": 0,
    "mm_kw_q16": 2611,
    "mm_ticks": 10,
    "mm_tol16": 96,
    "rate_a2w_q8": 3213,
    "rej_max": 3,
    "rl_d": 5,
    "rl_release_d": 8,
    "seed_n": 125,
    "shaper_acc_max_q8": 819,
    "shaper_k1": 419,
    "shaper_k2": 10486,
    "shaper_rate_max_q8": 40960,
    "spd_axis": [0, 40, 80, 120, 160, 240],
    "stale_ticks": 25,
    "t_freeze": 256,
    "taper_slope_q16": 10,
    "taper_zero_a": 75200,
    "v_freeze_q8": 328,
    "w_ref_max": 8032,
  },
  # DECISION_261 (b): the built block of image 7a4dce3f (CAL_ID 0xA07B, block sha256 073e5e61...), every field
  "cal_target_r8k": {
    "auth_d": [2208, 2208, 2208, 2208, 2208, 2208],
    "auth_step_q16": 772,
    "cap_a": 75200,
    "d_max": 2208,
    "e_sat_a": 131071,
    "ew_sat": 16000,
    "ff_knee_q8": 82,
    "ffcap_d": [650, 900, 1400, 2208, 2208, 2208],
    "flags": 3,
    "g_max": 1024,
    "g_min": 128,
    "global_scale_q16": 65536,
    "i_max_q16": [13107200, 13107200, 90374144, 56492032, 56492032, 56492032],
    "i_step_max_q16": 131072,
    "kd_pd_q16": [5653, 5653, 4522, 4522, 4522, 4522],
    "kf_d": [14, 14, 55, 111, 111, 95],
    "kff_q16": [65536, 65536, 65536, 65536, 65536, 65536],
    "ki_q16": [114, 73, 177, 57, 227, 68],
    "kp_pd_q16": [12486, 10216, 20999, 25540, 31215, 4540],
    "kpi_q16": [11306, 11306, 56530, 113060, 113060, 113060],
    "kpo_q16": [171080, 177660, 42112, 29610, 38164, 49350],
    "ks_q16": [15324, 18729, 24688, 30080, 27242, 37457],
    "kv_q16": [4800, 4800, 4800, 0, 0, 0],
    "kv_sat": 300,
    "latch_ticks": 25,
    "latch_tol16": 24,
    "latch_w_max": 40,
    "law_dn_q16": 4096,
    "law_floor_q16": 0,
    "law_hi": 717,
    "law_latch_n": 13,
    "law_release_n": 50,
    "law_shelf_q16": 16384,
    "law_t0": 435,
    "law_t1": 512,
    "law_t2": 512,
    "law_t3": 640,
    "law_toff": 384,
    "law_up_q16": 256,
    "lock_a": 77440,
    "mm_kt_q16": 0,
    "mm_kw_q16": 2611,
    "mm_ticks": 10,
    "mm_tol16": 96,
    "rate_a2w_q8": 3213,
    "rej_max": 3,
    "rl_d": 5,
    "rl_release_d": 8,
    "seed_n": 125,
    "shaper_acc_max_q8": 819,
    "shaper_k1": 419,
    "shaper_k2": 10486,
    "shaper_rate_max_q8": 40960,
    "spd_axis": [0, 40, 80, 120, 160, 240],
    "stale_ticks": 25,
    "t_freeze": 256,
    "taper_slope_q16": 10,
    "taper_zero_a": 75200,
    "v_freeze_q8": 3277,
    "w_ref_max": 2410,
  },
  # DECISION_263: cal_target_r8k with w_ref_max 4819, kv_q16 [6400, 6400, 4800, 0, 0, 0], kv_sat 450 (CAL_ID 0x7D80,
  # block sha256 30955de8...), every field
  "cal_target_r8n": {
    "auth_d": [2208, 2208, 2208, 2208, 2208, 2208],
    "auth_step_q16": 772,
    "cap_a": 75200,
    "d_max": 2208,
    "e_sat_a": 131071,
    "ew_sat": 16000,
    "ff_knee_q8": 82,
    "ffcap_d": [650, 900, 1400, 2208, 2208, 2208],
    "flags": 3,
    "g_max": 1024,
    "g_min": 128,
    "global_scale_q16": 65536,
    "i_max_q16": [13107200, 13107200, 90374144, 56492032, 56492032, 56492032],
    "i_step_max_q16": 131072,
    "kd_pd_q16": [5653, 5653, 4522, 4522, 4522, 4522],
    "kf_d": [14, 14, 55, 111, 111, 95],
    "kff_q16": [65536, 65536, 65536, 65536, 65536, 65536],
    "ki_q16": [114, 73, 177, 57, 227, 68],
    "kp_pd_q16": [12486, 10216, 20999, 25540, 31215, 4540],
    "kpi_q16": [11306, 11306, 56530, 113060, 113060, 113060],
    "kpo_q16": [171080, 177660, 42112, 29610, 38164, 49350],
    "ks_q16": [15324, 18729, 24688, 30080, 27242, 37457],
    "kv_q16": [6400, 6400, 4800, 0, 0, 0],
    "kv_sat": 450,
    "latch_ticks": 25,
    "latch_tol16": 24,
    "latch_w_max": 40,
    "law_dn_q16": 4096,
    "law_floor_q16": 0,
    "law_hi": 717,
    "law_latch_n": 13,
    "law_release_n": 50,
    "law_shelf_q16": 16384,
    "law_t0": 435,
    "law_t1": 512,
    "law_t2": 512,
    "law_t3": 640,
    "law_toff": 384,
    "law_up_q16": 256,
    "lock_a": 77440,
    "mm_kt_q16": 0,
    "mm_kw_q16": 2611,
    "mm_ticks": 10,
    "mm_tol16": 96,
    "rate_a2w_q8": 3213,
    "rej_max": 3,
    "rl_d": 5,
    "rl_release_d": 8,
    "seed_n": 125,
    "shaper_acc_max_q8": 819,
    "shaper_k1": 419,
    "shaper_k2": 10486,
    "shaper_rate_max_q8": 40960,
    "spd_axis": [0, 40, 80, 120, 160, 240],
    "stale_ticks": 25,
    "t_freeze": 256,
    "taper_slope_q16": 10,
    "taper_zero_a": 75200,
    "v_freeze_q8": 3277,
    "w_ref_max": 4819,
  },
  # DECISION_264: cal_target_r8n with ki_q16, ks_q16 and kf_d of control/turn1020_2026-12-08 addendum 6, every field
  "cal_target_r8p": {
    "auth_d": [2208, 2208, 2208, 2208, 2208, 2208],
    "auth_step_q16": 772,
    "cap_a": 75200,
    "d_max": 2208,
    "e_sat_a": 131071,
    "ew_sat": 16000,
    "ff_knee_q8": 82,
    "ffcap_d": [650, 900, 1400, 2208, 2208, 2208],
    "flags": 3,
    "g_max": 1024,
    "g_min": 128,
    "global_scale_q16": 65536,
    "i_max_q16": [13107200, 13107200, 90374144, 56492032, 56492032, 56492032],
    "i_step_max_q16": 131072,
    "kd_pd_q16": [5653, 5653, 4522, 4522, 4522, 4522],
    "kf_d": [14, 14, 55, 78, 78, 66],
    "kff_q16": [65536, 65536, 65536, 65536, 65536, 65536],
    "ki_q16": [114, 73, 177, 340, 340, 680],
    "kp_pd_q16": [12486, 10216, 20999, 25540, 31215, 4540],
    "kpi_q16": [11306, 11306, 56530, 113060, 113060, 113060],
    "kpo_q16": [171080, 177660, 42112, 29610, 38164, 49350],
    "ks_q16": [15324, 18729, 24688, 34592, 31328, 43076],
    "kv_q16": [6400, 6400, 4800, 0, 0, 0],
    "kv_sat": 450,
    "latch_ticks": 25,
    "latch_tol16": 24,
    "latch_w_max": 40,
    "law_dn_q16": 4096,
    "law_floor_q16": 0,
    "law_hi": 717,
    "law_latch_n": 13,
    "law_release_n": 50,
    "law_shelf_q16": 16384,
    "law_t0": 435,
    "law_t1": 512,
    "law_t2": 512,
    "law_t3": 640,
    "law_toff": 384,
    "law_up_q16": 256,
    "lock_a": 77440,
    "mm_kt_q16": 0,
    "mm_kw_q16": 2611,
    "mm_ticks": 10,
    "mm_tol16": 96,
    "rate_a2w_q8": 3213,
    "rej_max": 3,
    "rl_d": 5,
    "rl_release_d": 8,
    "seed_n": 125,
    "shaper_acc_max_q8": 819,
    "shaper_k1": 419,
    "shaper_k2": 10486,
    "shaper_rate_max_q8": 40960,
    "spd_axis": [0, 40, 80, 120, 160, 240],
    "stale_ticks": 25,
    "t_freeze": 256,
    "taper_slope_q16": 10,
    "taper_zero_a": 75200,
    "v_freeze_q8": 3277,
    "w_ref_max": 4819,
  },
  # DECISION_264Q: cal_target_r8n with ki_q16, ks_q16 and kf_d of the final-tuning entry (cand1), every field
  "cal_target_r8q": {
    "auth_d": [2208, 2208, 2208, 2208, 2208, 2208],
    "auth_step_q16": 772,
    "cap_a": 75200,
    "d_max": 2208,
    "e_sat_a": 131071,
    "ew_sat": 16000,
    "ff_knee_q8": 82,
    "ffcap_d": [650, 900, 1400, 2208, 2208, 2208],
    "flags": 3,
    "g_max": 1024,
    "g_min": 128,
    "global_scale_q16": 65536,
    "i_max_q16": [13107200, 13107200, 90374144, 56492032, 56492032, 56492032],
    "i_step_max_q16": 131072,
    "kd_pd_q16": [5653, 5653, 4522, 4522, 4522, 4522],
    "kf_d": [14, 14, 55, 78, 78, 66],
    "kff_q16": [65536, 65536, 65536, 65536, 65536, 65536],
    "ki_q16": [114, 73, 177, 228, 227, 272],
    "kp_pd_q16": [12486, 10216, 20999, 25540, 31215, 4540],
    "kpi_q16": [11306, 11306, 56530, 113060, 113060, 113060],
    "kpo_q16": [171080, 177660, 42112, 29610, 38164, 49350],
    "ks_q16": [15324, 18729, 24688, 34592, 31328, 43076],
    "kv_q16": [6400, 6400, 4800, 0, 0, 0],
    "kv_sat": 450,
    "latch_ticks": 25,
    "latch_tol16": 24,
    "latch_w_max": 40,
    "law_dn_q16": 4096,
    "law_floor_q16": 0,
    "law_hi": 717,
    "law_latch_n": 13,
    "law_release_n": 50,
    "law_shelf_q16": 16384,
    "law_t0": 435,
    "law_t1": 512,
    "law_t2": 512,
    "law_t3": 640,
    "law_toff": 384,
    "law_up_q16": 256,
    "lock_a": 77440,
    "mm_kt_q16": 0,
    "mm_kw_q16": 2611,
    "mm_ticks": 10,
    "mm_tol16": 96,
    "rate_a2w_q8": 3213,
    "rej_max": 3,
    "rl_d": 5,
    "rl_release_d": 8,
    "seed_n": 125,
    "shaper_acc_max_q8": 819,
    "shaper_k1": 419,
    "shaper_k2": 10486,
    "shaper_rate_max_q8": 40960,
    "spd_axis": [0, 40, 80, 120, 160, 240],
    "stale_ticks": 25,
    "t_freeze": 256,
    "taper_slope_q16": 10,
    "taper_zero_a": 75200,
    "v_freeze_q8": 3277,
    "w_ref_max": 4819,
  },
  # DECISION_28: cal_target_r9b as built (CAL_ID 0x13B7), every field
  "cal_target_r9b": {
    "ast_a": [14400, 8118, 2646, 1294, 574, 346],
    "ast_t": 256,
    "auth_d": [2208, 2208, 2208, 2208, 2208, 2208],
    "auth_step_q16": 1311,
    "cap_a": 75200,
    "d_max": 2208,
    "e_sat_a": 131071,
    "eng_q8": [0, 0, 0, 0, 0, 0],
    "ew_sat": 16000,
    "ff_knee_q8": 82,
    "ffcap_d": [650, 900, 1400, 2208, 2208, 2208],
    "flags": 3,
    "g_max": 1024,
    "g_min": 128,
    "global_scale_q16": 65536,
    "h_dmin": 28,
    "h_k_q16": 214,
    "h_lo": 614,
    "h_n": 12,
    "h_up_q16": 1311,
    "hands_n_off": 50,
    "hands_n_on": 50,
    "hands_t_off": 205,
    "hands_t_on": 256,
    "i_max_q16": [13107200, 13107200, 90374144, 56492032, 56492032, 56492032],
    "i_step_max_q16": 131072,
    "kd_pd_q16": [5653, 5653, 4522, 4522, 4522, 4522],
    "kf_d": [14, 14, 55, 78, 78, 66],
    "kff_q16": [65536, 65536, 65536, 65536, 65536, 65536],
    "ki_q16": [114, 73, 177, 228, 227, 272],
    "kp_pd_q16": [12486, 10216, 20999, 25540, 31215, 4540],
    "kpi_q16": [11306, 11306, 56530, 113060, 113060, 113060],
    "kpo_q16": [171080, 177660, 42112, 29610, 38164, 49350],
    "ks_q16": [15324, 18729, 24688, 34592, 31328, 43076],
    "kv_q16": [6400, 6400, 4800, 0, 0, 0],
    "kv_sat": 450,
    "latch_ticks": 25,
    "latch_tol16": 24,
    "latch_w_max": 40,
    "law_dn_q16": 4096,
    "law_floor_q16": 0,
    "law_hi": 768,
    "law_latch_n": 188,
    "law_release_n": 25,
    "law_shelf_q16": 16384,
    "law_stock_n": 120,
    "law_t0": 435,
    "law_t1": 512,
    "law_t2": 512,
    "law_t3": 640,
    "law_toff": 384,
    "law_up_q16": 524,
    "lock_a": 77440,
    "mm_kt_q16": 0,
    "mm_kw_q16": 2611,
    "mm_ticks": 10,
    "mm_tol16": 96,
    "rate_a2w_q8": 3213,
    "rej_max": 3,
    "rl_d": 5,
    "rl_q10": 5296,
    "rl_release_d": 8,
    "seed_n": 50,
    "shaper_acc_max_q8": 819,
    "shaper_k1": 419,
    "shaper_k2": 10486,
    "shaper_rate_max_q8": 40960,
    "spd_axis": [0, 40, 80, 120, 160, 240],
    "stale_ticks": 25,
    "t_freeze": 256,
    "taper_slope_q16": 10,
    "taper_zero_a": 75200,
    "tc_n": 250,
    "v_freeze_q8": 3277,
    "w_ref_max": 6425,
  },
  # DECISION_31: cal_target_r9c as built, every field
  "cal_target_r9c": {
    "ast_a": [14400, 8118, 2646, 1294, 574, 346],
    "ast_t": 256,
    "auth_d": [2208, 2208, 2208, 2208, 2208, 2208],
    "auth_step_q16": 1311,
    "cap_a": 75200,
    "d_max": 2208,
    "e_sat_a": 131071,
    "eng_q8": [0, 0, 0, 0, 0, 0],
    "ew_sat": 16000,
    "ff_knee_q8": 82,
    "ffcap_d": [650, 900, 862, 862, 862, 862],
    "flags": 3,
    "g_max": 1024,
    "g_min": 128,
    "global_scale_q16": 65536,
    "h_dmin": 28,
    "h_k_q16": 214,
    "h_lo": 614,
    "h_n": 12,
    "h_up_q16": 1311,
    "hands_n_off": 50,
    "hands_n_on": 50,
    "hands_t_off": 205,
    "hands_t_on": 256,
    "i_max_q16": [13107200, 13107200, 90374144, 56492032, 56492032, 56492032],
    "i_step_max_q16": 131072,
    "kd_pd_q16": [5653, 5653, 4522, 4522, 4522, 4522],
    "kf_d": [14, 14, 55, 78, 78, 66],
    "kff_q16": [65536, 65536, 65536, 65536, 65536, 65536],
    "ki_q16": [114, 73, 177, 228, 227, 272],
    "kp_pd_q16": [12486, 10216, 20999, 25540, 31215, 4540],
    "kpi_q16": [11306, 11306, 56530, 113060, 113060, 113060],
    "kpo_q16": [171080, 177660, 42112, 29610, 38164, 49350],
    "ks_q16": [15324, 18729, 18432, 20480, 26624, 34406],
    "kv_q16": [6400, 6400, 4800, 0, 0, 0],
    "kv_sat": 450,
    "latch_ticks": 25,
    "latch_tol16": 24,
    "latch_w_max": 40,
    "law_dn_q16": 4096,
    "law_floor_q16": 0,
    "law_hi": 768,
    "law_latch_n": 188,
    "law_release_n": 25,
    "law_shelf_q16": 16384,
    "law_stock_n": 120,
    "law_t0": 435,
    "law_t1": 512,
    "law_t2": 512,
    "law_t3": 640,
    "law_toff": 384,
    "law_up_q16": 524,
    "lock_a": 77440,
    "mm_kt_q16": 0,
    "mm_kw_q16": 2611,
    "mm_ticks": 10,
    "mm_tol16": 96,
    "rate_a2w_q8": 3213,
    "rej_max": 3,
    "rl_d": 5,
    "rl_q10": 5296,
    "rl_release_d": 8,
    "seed_n": 50,
    "shaper_acc_max_q8": 819,
    "shaper_k1": 419,
    "shaper_k2": 10486,
    "shaper_rate_max_q8": 40960,
    "spd_axis": [0, 40, 80, 120, 160, 240],
    "stale_ticks": 25,
    "t_freeze": 256,
    "taper_slope_q16": 10,
    "taper_zero_a": 75200,
    "tc_n": 250,
    "v_freeze_q8": 3277,
    "w_ref_max": 6425,
  },
}
# DECISION_33: cal_target_r9d = cal_target_r9c's pinned set plus the two cal53 words
CONFIRMED["cal_target_r9d"] = dict(CONFIRMED["cal_target_r9c"], v53_en=127, set_mask=0x130)
# DECISION_33E: cal_target_r9e = cal_target_r9d with set_mask 0x7FE
CONFIRMED["cal_target_r9e"] = dict(CONFIRMED["cal_target_r9d"], set_mask=0x7FE)
# DECISION_53F: cal_target_r9f = cal_target_r9e with v53_en 510 (rc4: I off, M and 5a on)
CONFIRMED["cal_target_r9f"] = dict(CONFIRMED["cal_target_r9e"], v53_en=510)
# DECISION_53G: cal_target_r9g = cal_target_r9f with v53_en 2046 (rc4: F and V on too)
CONFIRMED["cal_target_r9g"] = dict(CONFIRMED["cal_target_r9f"], v53_en=2046)
# DECISION_53GA: cal_target_r9g_allon = cal_target_r9g with v53_en 2047 (freeze 3: the all-items proof image, O6)
CONFIRMED["cal_target_r9g_allon"] = dict(CONFIRMED["cal_target_r9g"], v53_en=2047)
# V6 (R-S1): V5.2's confirmed set cal_target_r9c with the two words the owner confirmed on decisions/OWNER_SETTINGS.md, rows 7 and 13
CONFIRMED["R-S1"] = dict(CONFIRMED["cal_target_r9c"], v53_en=190, set_mask=2046)
