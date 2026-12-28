#!/usr/bin/env python3
# Copyright (c) 2026-, Zeph Leggett.
#
# This file is part of zoompilot and is licensed under the MIT License.
# See the LICENSE.md file in the root directory for more details.
"""Revision 2.4 width proof (red-team finding 2): no checked add / sub / mul in reference_model.py can leave s32 for
ANY calibration block whose words are each inside consts.fw_range_table() (the range check the cave runs at magic init
and on every call), at any state the spec reaches, for any input word. python3 -I width_proof.py prints the table.

Method [derived]: interval analysis by hand, one row per source line holding checked arithmetic. Each row names the
operands' worst |value| from (a) the single-word ranges (CAL_BOUNDS, DERIVED_BOUNDS, u16 rows at 65535), (b) the
input words at their full width (s16 reads at 32768, v_raw 0..SPEED_MAX_RAW, G inside g_min..g_max before GINV is
used), (c) the state invariants listed in STATE below, and gives the worst |result|. Only single-word ranges are used,
never a cross-field rule (axis order, reciprocal = 2^16 / spacing, F <= A, law order): so the proof also holds for a
block corrupted inside its ranges between two rolling sums. The interpolation fraction is saturated to 0..Q16 for that
reason (reference_model.interp; a no-op on a validated block). mul_shr (64-bit product, saturated shift) can only fail
its s64 check, and both operands are s32, so it never does; its result is bounded by its operands as shown.

tests/test_rev24.py checks that every source line with a checked operation has a row here (and no row is stale), that
every bound is below 2^31, and runs random validated calibrations, the all-upper and all-lower corner blocks and
in-range corrupted blocks against adversarial input sequences with no WidthError.

The state invariants [derived from the code; the ones marked * are also checked on every angle-mode call, revision
2.4 D, so a flipped word is refused before use (state_ok); the rest are not SEU-protected]:
  tgt_acc     |.| <= 8192 x 16 (target_a of a 14-bit field) *
  jump_credit 0 .. 65535 x 25 (min(credit + jr, jr x stale_ticks))
  r_q8        |.| <= |theta_a| x 256 (pinned) or lim8 (steering) <= THETA_A x 256 *
  v_q8        |.| <= RATE_CAP_Q8 *  (revision 2.6.1: 0 after reset_loop and on every latched tick)
  i_q16       |.| <= interp(i_max) *  (revision 2.6: and <= dlim on every steering tick)
  wop_h0..10  raw s16 MOTOR_W reads, every value valid (revision 2.6.2; 2.6.0-2.6.1 had wop_f, |.| <= 32768 *)
  g_auth, gl  0 .. Q16 *
  ginv        <= 2^24 / g_min after g_ok (the floor identity is re-checked every call, 64-bit)
  slot_consumed / slot_entry: s16 (stock-written or ssat'd; fade_entry only scales toward 0) *
  tc_ctr      0 .. TC_CTR_BOUND (revision 2.8: the self-check counter is at most tc_n - 1 + tc_kw on the tick it trips) *
  tcf         0 .. 3 (revision 2.8: bit 0 ASSIST, bit 1 AT_LIMIT) *
  theta16     |.| <= 32767 (ssat'd before it is stored) *
  trim_q16    |.| <= TRIM_MAX (revision 3.2 P1: ssat'd on every read and every store); trim_app |.| <= 4096
"""
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import consts as C  # noqa: E402

LIMIT = (1 << 31) - 1


def hi(name):
  lo, h, _ = (C.CAL_BOUNDS.get(name) or C.DERIVED_BOUNDS[name])
  return C.STOCK_OUT_CLAMP if callable(h) else h


S16 = 1 << 15
V_RAW = C.SPEED_MAX_RAW
U16 = 0xFFFF
D_MAX = hi("d_max")
GINV = (1 << C.GINV_SHIFT) // C.CAL_BOUNDS["g_min"][0]
TGT = 8192 * C.A_PER_TGT
JR_CREDIT = U16 * hi("stale_ticks")
THETA16 = S16 + 2 * S16             # -(m_rel - ref_m16), ref_m16 = m_rel - m_abs latched: |m_rel| + |m_rel - m_abs|
TRIM_Q16 = C.TRIM_MAX               # revision 3.2 P1: |trim_q16| (ssat'd on read and store)
TRIM_APP = TRIM_Q16 >> 8             # |trim_app| <= k (<= 2^15) x rtz(trim, 8) >> 15 = 4096
TRIM_A = TRIM_APP * C.A_PER_M16 >> 8  # the trim's term in A (16 sixteenths x A_PER_M16)
THETA_A = THETA16 * C.A_PER_M16 + TRIM_A   # 3.2: the law's theta (theta + trim); raw theta rows are over-bounded by it
R_Q8 = THETA_A * C.Q8
R_Q8_BOUND = 3 * (1 << 15) * C.A_PER_M16 * C.Q8   # reference_model.R_Q8_BOUND, state_ok's r_q8 bound (rc4 F rows)
FPB = R_Q8_BOUND + C.FP_X8                        # rc4 F: state_ok's fp_b bound with EN_F
V_Q8 = C.RATE_CAP_Q8
I_MAX = 3 * (D_MAX << 16)            # interp of a corrupted-but-in-range table: <= 3 x the word bound
WOPS = sum(C.WOP_FIR_W) * S16      # revision 2.6.2: |sum of the FIR's weighted s16 history| <= 64 x 32768 = 2^21


def _dff():
  return ((interp_max(hi("kpi_q16")) * hi("ew_sat") >> 16) + (I_MAX >> 16) + (interp_max(hi("ks_q16")) * THETA_A >> 16)
          + 3 * D_MAX + hi("kv_sat"))


def interp_max(word_hi):
  """|interp| <= |y0| + |y1 - y0| (fraction <= Q16) <= 3 x the word bound."""
  return 3 * word_hi


DFF = _dff()                       # |D + FF| (the 'D + FF' row)

SITES = [
  # (source anchor, what, worst |value| of every checked intermediate)
  ('mul(self.cal.s32("stale_ticks"), C.TICK_CNT)', "stale limit", hi("stale_ticks") * C.TICK_CNT),
  ("return mul(t, C.A_PER_TGT)", "target in A", TGT),
  ('min(add(self.st("jump_credit"), jr), mul(jr, self.cal.s32("stale_ticks")))', "jump budget",
   JR_CREDIT + U16),
  ('step = iabs(sub(tgt, self.st("tgt_acc")))', "jump step", 2 * TGT),
  ('self.set("jump_credit", sub(allow, step))', "budget spend", JR_CREDIT + 2 * TGT),
  ('mul(self.cal.u16("jump_row", v_raw), since)', "2.1 allowance", U16 * hi("stale_ticks")),
  ("iabs(sub(-m_abs, sas))", "latch agreement", 2 * S16),
  ('self.set("ref_m16", add(sub(m_rel, m_abs), mean))', "reference (3.0: + the rounded SAS mean, |mean| <= latch_tol16)",
   2 * S16 + hi("latch_tol16")),
  ('theta16 = -sub(m_rel, self.st("ref_m16"))', "theta16", THETA16),
  ("elif iabs(sub(theta16, sas)) > self.mm_tol()", "mismatch", THETA16 + S16),
  ("theta_a = mul(theta16, C.A_PER_M16)", "theta in A", THETA16 * C.A_PER_M16),
  # revision 3.2 P1 (stage_trim): the law's theta, the trim's target and step, the speed weight and the applied trim
  ("theta_a = add(theta_a, self.stage_trim(theta16, sas, sas_ok))", "3.2 theta_law in A", THETA_A),
  ("tgt = mul(ssat(sub(sas, theta16), C.TRIM_MAX >> 16), C.Q16)", "3.2 trim target (SAS - theta, then x Q16)",
   max(THETA16 + S16, (C.TRIM_MAX >> 16) * C.Q16)),
  ("step = ssat(rtz(mul(sub(tgt, trim), C.TRIM_K_TAU), 16), C.TRIM_SLEW)", "3.2 trim step (target - trim) x TRIM_K_TAU",
   2 * TRIM_Q16 * C.TRIM_K_TAU),
  ("trim = ssat(add(trim, step), C.TRIM_MAX)", "3.2 trim + step", TRIM_Q16 + C.TRIM_SLEW),
  # revision 3.3 (item A): k = TRIM_Q15 with A on, the old expression's top (sat(..., 0, TRIM_Q15)); same site and bound
  ("k = C.TRIM_Q15 if a_on else sat(mul(sub(v_raw, C.TRIM_V0), C.TRIM_K_RECIP), 0, C.TRIM_Q15)",
   "3.2 trim speed weight (v_raw - V0) x recip",
   max(V_RAW, C.TRIM_V0) * C.TRIM_K_RECIP),
  ("app = rtz(mul(k, rtz(trim, 8)), 15)", "3.2 applied trim k x trim", C.TRIM_Q15 * TRIM_APP),
  ("return rtz(mul(app, C.A_PER_M16), 8)", "3.2 applied trim in A", TRIM_APP * C.A_PER_M16),
  ('theta = ssat(add(theta, rtz(self.st("trim_app"), 8)), C.S16_SYM)', "3.2 wire THETA theta16 + trim",
   S16 + (TRIM_APP >> 8)),
  ('base = add(cal.s32("mm_tol16"), rtz(mul(cal.s32("mm_kw_q16"), w), 16))', "mismatch tolerance", hi("mm_kw_q16") * S16),
  ('return add(base, rtz(mul(cal.s32("mm_kt_q16"), t), 16))', "mismatch tolerance torque term (2.6.4 layout only)",
   hi("mm_kt_q16") * S16),
  ('p = mul(ginv, g, "s64")', "GINV identity (s64, both operands s32)", 0),
  ('rtz(add(mul(rel, ginv), (1 << C.SLOT_SHIFT) - 1), C.SLOT_SHIFT)', "release step",
   hi("rl_release_d") * GINV + (1 << C.SLOT_SHIFT)),
  ('self.set("r_q8", mul(theta_a, C.Q8) if theta_a is not None else 0)', "reference pin", R_Q8),
  ('frac = sat(mul(sub(v_raw, ax[i]), self.cal.s32("spd_recip_q16", i)), 0, C.Q16)    # rev 2.4',
   "interp fraction", (V_RAW + hi("spd_axis")) * hi("spd_recip_q16")),
  ("return add(y0, mul_shr(sub(y1, y0), frac, 16))", "interp (largest table: i_max)", I_MAX),
  ('lim = mul(self.cal.u16("clamp_row", v_raw), C.A_PER_TGT)', "clamp row", U16 * C.A_PER_TGT),
  ('frac = sat(mul(sub(v_raw, ax[i]), self.cal.s32("spd_recip_q16", i)), 0, C.Q16)\n',
   "cap fraction", (V_RAW + hi("spd_axis")) * hi("spd_recip_q16")),
  ('frac = sat(mul(sub(ax[i + 1], v_raw), self.cal.s32("spd_recip_q16", i)), 0, C.Q16)', "cap fraction (falling)",
   (V_RAW + hi("spd_axis")) * hi("spd_recip_q16")),
  ("return add(y1, mul_shr(sub(y0, y1), frac, 16))", "cap interp", 3 * D_MAX),
  ("e = sub(mul(c_a, C.Q8), r)", "shaper error", TGT * C.Q8 + R_Q8),
  ('acc = sub(mul_shr(self.cal.s32("shaper_k1"), e, 16), mul_shr(self.cal.s32("shaper_k2"), v_old, 16))',
   "shaper accel", (hi("shaper_k1") * (TGT * C.Q8 + R_Q8) >> 16) + (hi("shaper_k2") * V_Q8 >> 16)),
  ("v = ssat(add(v_old, acc), self._rate)", "shaper rate", V_Q8 + C.ACC_CAP_Q8),
  ("lim8 = mul(self._lim, C.Q8)", "clamp Q8", hi("cap_a") * C.Q8),
  ("dist = sub(lim8, mul(sg, r))", "distance to clamp", hi("cap_a") * C.Q8 + R_Q8),
  ('if mul(sub(av, a), av, "s64") > mul(mul(2, a), sub(dist, av), "s64"):', "stop test (s64 products)",
   max(2 * C.ACC_CAP_Q8, hi("cap_a") * C.Q8 + R_Q8 + V_Q8)),
  ("av = min(av, max(0, sub(mul(sg, v_old), a)))", "decel", V_Q8 + C.ACC_CAP_Q8),
  ("v = mul(sg, av)", "signed rate", V_Q8),
  ("r = add(r, v)", "reference step", R_Q8 + V_Q8),
  ('room = sub(self.cal.s32("taper_zero_a"), iabs(theta_a))', "taper room", hi("taper_zero_a") + THETA_A),
  ('return min(C.Q16, mul(room, self.cal.s32("taper_slope_q16")))', "taper gain (room > 0)",
   hi("taper_zero_a") * hi("taper_slope_q16")),
  ('e = ssat(sub(rtz(r, 8), theta_a), cal.s32("e_sat_a"))', "loop error", 2 * THETA_A),
  # revision 2.6: the PD rows are gone with the PD branch. Revision 2.6.2: the w_op filter is a 12-tap FIR on raw s16
  # reads (this call's and the 11 history words); every partial sum is <= the weight sum x 32768 = 2^21, the rounding
  # offset adds 32
  ("s = mul(C.WOP_FIR_W[0], m)", "w_op FIR first tap", C.WOP_FIR_W[0] * S16),
  ('s = add(s, mul(C.WOP_FIR_W[k + 1], self.st(f"wop_h{k}")))', "w_op FIR partial sums", WOPS),
  ("w_op = -rtz(add(s, h if s >= 0 else -h), C.WOP_FIR_SHIFT)", "w_op FIR rounding", WOPS + (1 << (C.WOP_FIR_SHIFT - 1))),
  ('w_ref = ssat(add(mul_shr(self.interp("kpo_q16", v_raw), e, 16), w_ff), cal.s32("w_ref_max"))', "outer loop",
   (interp_max(hi("kpo_q16")) * hi("e_sat_a") >> 16) + ((V_Q8 * hi("rate_a2w_q8") >> 16) * interp_max(hi("kff_q16"))
                                                        >> 16)),
  ('ew = ssat(sub(w_ref, w_op), cal.s32("ew_sat"))', "rate error", hi("w_ref_max") + S16),
  ('d = add(mul_shr(self.interp("kpi_q16", v_raw), ew, 16), i_term)', "inner loop",
   (interp_max(hi("kpi_q16")) * hi("ew_sat") >> 16) + (I_MAX >> 16)),
  ("d = add(d, self._ffd)", "D + FF (2.6.1: + the kv term, |.| <= kv_sat; 3.1: an ssat on top)",
   (interp_max(hi("kpi_q16")) * hi("ew_sat") >> 16) + (I_MAX >> 16) + (interp_max(hi("ks_q16")) * THETA_A >> 16)
   + 3 * D_MAX + hi("kv_sat")),
  # revision 3.0 (V5): the SAS-mean latch and the stall term S (|S| <= d_max: state_ok; dlim <= d_max)
  ('ls = add(ls if n > 1 else 0, add(sas, m_abs))', "3.0 latch sum", C.LATCH_AVG_N * hi("latch_tol16") + 2 * S16),
  ("mean = rtz(add(ls, h if ls >= 0 else -h), C.LATCH_AVG_SHIFT)", "3.0 latch mean rounding",
   C.LATCH_AVG_N * hi("latch_tol16") + C.LATCH_AVG_N),
  ("d = add(d, sv)", "3.0 D + S", DFF + D_MAX),
  ("or mul(s, sg) < 0:", "3.0 S sign", D_MAX),
  ('c = mul(-sg, self.st("v_q8"))', "3.0 closing rate", V_Q8),
  ("closing = c > 0 and mul(mul(iabs(s), c), C.STALL_LEAD) >= mul(mul(iabs(e), C.Q8), rel)",
   "3.0 predictive release: |S| x c x lead, |e| x 256 x release",
   max(D_MAX * V_Q8 * C.STALL_LEAD, hi("e_sat_a") * C.Q8 * C.RL_RELEASE_D_MAX)),
  ("w_ref == mul(sg, wmax) and not closing", "3.0 saturated rate reference", hi("w_ref_max")),
  ("s = add(s, mul(sg, C.STALL_STEP))", "3.0 S step", D_MAX + C.STALL_STEP),
  ("a = max(0, sub(mul(s, sg), C.STALL_DECAY))", "3.0 S decay", D_MAX + C.STALL_DECAY),
  ("s = mul(sg, a)", "3.0 S after decay", D_MAX + C.STALL_STEP),
  ("room = max(0, sub(dlim, mul(sg, d)))", "3.0 room to dlim", D_MAX + DFF),
  ("s = mul(sg, min(mul(s, sg), room))", "3.0 S cut to the room", D_MAX + C.STALL_STEP),
  ('self.set("r_q8", mul(theta_a, C.Q8))', "reference pin (3.0 path)", R_Q8),
  # revision 3.1: the step is at most I_FAST x i_step_max (the fast unwind), |i| <= I_MAX
  ("step = mul(step, C.I_FAST)", "3.1 fast unwind step", C.I_FAST * hi("i_step_max_q16")),
  ("if (i > 0 and add(i, step) < 0) or (i < 0 and add(i, step) > 0):", "3.1 fast unwind zero stop",
   I_MAX + C.I_FAST * hi("i_step_max_q16")),
  ("i = add(i, step)", "integrator (2.6: error saturated to E_INT_SAT; 3.1: the step is <= I_FAST x i_step_max)",
   I_MAX + C.I_FAST * hi("i_step_max_q16")),
  ('self.set("i_q16", ssat(i, min(self.interp("i_max_q16", v_raw), mul(dlim, C.Q16))))', "dlim << 16 (2.6)",
   D_MAX * C.Q16),
  ("ff = add(ff_s, ff_f)", "FF sum", (interp_max(hi("ks_q16")) * THETA_A >> 16) + 3 * D_MAX),
  # revision 2.6.1: the kv term is ssat(mul_shr(interp(kv_q16), v_q8, 16), kv_sat): mul_shr never fails (s64 product
  # of two s32, |interp(kv)| <= 3 x KV_MAX_Q16 = 24000 and |v_q8| <= RATE_CAP_Q8 give |product >> 16| <= 15000), and
  # ssat bounds it by kv_sat; the capped (or uncapped) FF sum is the row above
  # revision 2.6.3: the sum before the clamp to +-A(v) (ff_clamp, an ssat: the D + FF row bounds what it returns)
  ("self._ffk = add(self._ff, self._kv)", "FF + kv term (2.6.1)",
   (interp_max(hi("ks_q16")) * THETA_A >> 16) + 3 * D_MAX + hi("kv_sat")),
  ('self.set("g_auth", min(C.Q16, add(self.st("g_auth"), self.cal.s32("auth_step_q16"))))', "authority ramp",
   C.Q16 + hi("auth_step_q16")),
  ('return max(sh, sub(C.Q16, mul_shr(sub(t, t0), cal.s32("law_s01_q16"), 16)))', "law segment 1",
   C.Q16 + (S16 * hi("law_s01_q16") >> 16)),
  ('return max(fl, sub(sh, mul_shr(sub(t, t2), cal.s32("law_s23_q16"), 16)))', "law segment 2",
   C.Q16 + (S16 * hi("law_s23_q16") >> 16)),
  ('self.set("r_q8", mul(theta_a, C.Q8))\n      self.set("v_q8", 0)', "latched pin", R_Q8),
  ('gl = max(gt, sub(gl, cal.s32("law_dn_q16")))', "law down", C.Q16 + hi("law_dn_q16")),
  ('gl = min(gt, add(gl, cal.s32("law_up_q16")))', "law up", C.Q16 + hi("law_up_q16")),
  # revision 2.7 (round 3). blend: |r_q8| <= R_Q8 and |c_a| <= TGT at the capture, and it only shrinks afterwards
  # (state check: |blend| <= BLEND_BOUND = 2 x R_Q8); H: |tm| <= 2^15, x <= 1024 and h_k_q16 <= Q16 (range row), gh and
  # gl 0..Q16 (state check)
  ('self.set("blend", sub(self.st("r_q8"), mul(c_a, C.Q8)))', "engage blend capture (at the engage and while latched)",
   R_Q8 + TGT * C.Q8),
  ("b = sub(b, ssat(b, step)) if step else 0", "engage blend decay (|result| <= |b|)", C.BLEND_BOUND),
  ("return ssat(add(c_a, rtz(b, 8)), self._lim)", "blended target", TGT + C.BLEND_BOUND // C.Q8),
  ('gl = min(C.Q16, add(self.st("gl"), cal.s32("law_up_q16")))', "law up (2.7)", C.Q16 + hi("law_up_q16")),
  ('x = min(1024, max(0, sub(iabs(tm, C.S16_SYM), cal.s32("h_lo"))))', "H: torque above h_lo", S16 + hi("h_lo")),
  ('gt = sub(C.Q16, min(C.Q16, mul(x, cal.s32("h_k_q16"))))', "H: gain target (x <= 1024)", 1024 * hi("h_k_q16") + C.Q16),
  ('gh = gt if gt < gh else min(gt, add(gh, cal.s32("h_up_q16")))', "H: gain up", C.Q16 + hi("h_up_q16")),
  ('drv = sat(rtz(mul(-self.rd(C.DRIVER_T, "s16"), 10), 8), -127, 127)', "telemetry torque", S16 * 10),
  ("return sat(s_req, sub(s_prev, rl), add(s_prev, rl))", "rate limit",
   S16 + max(1, hi("rl_d") * GINV >> C.SLOT_SHIFT)),
  # revision 2.6.4: the slew monitor; |s|, |p| <= 2^15 (s16 words), g gated to MON_G_MIN..MON_G_MAX before the product
  ("return mul(min(iabs(sub(s, p)), iabs(s)), g) <= C.MON_LIM", "slew monitor step x G", 2 * S16 * C.MON_G_MAX),
  # revision 2.8: the engage reference gate (both operands s16), the assist and the tracking self-check
  ('iabs(sub(self.st("theta16"), self.rd(C.SAS, "s16"))) > C.GATE_TOL16', "2.8 engage gate THETA - SAS", 2 * S16),
  ("if dr == hd and mul(sub(theta_a, ref), dr) <= aa:", "2.9 assist: wheel past the reference or the clamped target",
   THETA_A + max(THETA_A, TGT)),
  ("e = sub(ra, theta_a)", "2.8 self-check error", 2 * THETA_A),
  ('p = mul(s, self.rd(C.G_ADDR, "s16"))', "2.8 self-check slot x G (G in g_min..g_max)", S16 * hi("g_max")),
  ("lim = rl == 1 or dtw >= mul(C.TC_FRAC_Q8 * 4, dlim)", "2.8 self-check limit share x dlim (also dlim x 128)", max(C.TC_FRAC_Q8 * 4, 128) * D_MAX),
  ("c = add(c, C.TC_KW if wrong else 1)", "2.8 self-check count", C.TC_CTR_BOUND + C.TC_KW),
  ("ffw = mul(self._ffo * tw, 1024)", "2.8 self-check feed-forward x 1024 (|FF| <= A <= d_max)",
   D_MAX * 1024),
  # revision 3.1: the unwind hold reads this tick's d_pre (D + S before saturation, the "3.0 D + S" row), tw = +-1
  ('unw = C.REV30 and C.REV31 and rl == 1 and dtw < 0 and mul(self.st("d_pre"), tw) > 0', "3.1 self-check demand toward r",
   DFF + D_MAX),
  ('mul(theta_a, tw) >= self.interp_floor("tc_stall_a", v_raw)', "2.8 self-check wheel toward the error (tw = +-1)", THETA_A),
  # revision 2.8 round 4: the hand-scaled drain (|tm| <= 2^15; band <= max TC_BAND_A, x <= dd <= YLD_T_MAX, so the
  # udiv24 dividend is below 2^24) and the quiet drift count (theta16 unsaturated as in the mismatch monitor)
  ("if mul(tm, tw) >= C.TC_HOLD_T and dtw > 0:", "2.8r4 driver hold |tm| (tw = +-1)", S16),
  ("x = min(mul(tm, tw) - tt, dd)", "2.8r4 hand above hands_t_on", S16 + hi("hands_t_on")),
  ("hb = add(band, udiv24(mul(band, x), dd))", "2.8r4 hand drain band x x (< 2^24)", max(C.TC_BAND_A) * (C.YLD_T_MAX + 1)),
  ('dc = dc + 1 if iabs(sub(theta16, sas)) > self.cal.s32("latch_tol16") + C.DR_ADD16 else max(dc - 1, 0)',
   "2.8r4 drift |theta16 - SAS|", THETA16 + S16),
  # rc4 item F (rc4 review 7.1): fp_b. state_ok refuses |r_q8| > R_Q8_BOUND and, with EN_F, |fp_b| > R_Q8_BOUND +
  # FP_X8 (fp_b's invariant: the seed is theta_a x Q8, each update ends clamped to r_q8 -+ FP_X8), so at the update
  # |b| <= FPB and |r| <= R_Q8_BOUND; after the clamp |r - b| <= FP_X8
  ('self.set("fp_b", mul(theta_a if theta_a is not None else 0, C.Q8))', "rc4 F fp_b seed theta_a x Q8", R_Q8),
  ("b = add(b, rtz(sub(r, b), C.FP_LEAK))", "rc4 F fp_b leak r - b (the add is smaller)", R_Q8_BOUND + FPB),
  ("b = sat(b, sub(r, C.FP_X8), add(r, C.FP_X8))", "rc4 F fp_b clamp r -+ FP_X8", R_Q8_BOUND + C.FP_X8),
  ("frac = mul(sub(r, b), C.Q16 // C.FP_X8)", "rc4 F friction fraction (|r - b| <= FP_X8)", C.FP_X8 * (C.Q16 // C.FP_X8)),
  # V6 (V6_IMPL_SPEC rev 5): the checked arithmetic of the V6 methods (present in the file in every mode, run only with
  # V6 on). lim = min(clamp_row x 16, cap_a) <= cap_a; w = max(lim >> 4, ENV_MIN_A)
  ('self.envelope(min(mul(self.cal.u16("clamp_row", v_raw), C.A_PER_TGT), self.cal.s32("cap_a")))',
   "V6-C1 envelope clamp row x 16", U16 * C.A_PER_TGT),
  ('self.set("env_z", add(lim, w))', "V6-C1 env_z = lim + w", hi("cap_a") + max(hi("cap_a") >> 4, C.ENV_MIN_A)),
  # V6-C2 (D08a): ginv <= GINV and G in g_min..g_max after g_ok; the slot is s16
  ('if mul(iabs(s), self.rd(C.G_ADDR, "s16")) > C.REL_T0 << 10:', "V6-C2 |slot_consumed| x G", S16 * C.MON_G_MAX),
  ('self.set("rl_rel_slot", rtz(add(mul(step, self.st("ginv")), (1 << C.SLOT_SHIFT) - 1), C.SLOT_SHIFT))',
   "V6-C2 release step 11 (or 6) x GINV", C.REL_FAST_D * GINV + (1 << C.SLOT_SHIFT)),
  # V6-C3: s and the monitor pair p are s16; g is inside MON_G_MIN..MON_G_MAX before the multiply; theta16 is s16
  ('lim = min(mul(wide, C.A_PER_TGT), self.cal.s32("cap_a"))', "V6-C3 twin clamp row x 16",
   U16 * C.A_PER_TGT),
  ("if mul(-th, C.A_PER_M16) >= z + C.TWIN_MARGIN_A:", "V6-C3 twin -theta16 x 10", S16 * C.A_PER_M16),
  # V6-C4: taper's expressions on a = min(|theta_a|, 2^31 - 1), theta_a the law's (THETA_A); k2's room is <= ENV_R2_MAX
  # and env_k any u16
  ('room = sub(self.cal.s32("taper_zero_a"), a)', "V6-C4 taper room", hi("taper_zero_a") + THETA_A),
  ('k = 0 if room <= 0 else min(C.Q16, mul(room, self.cal.s32("taper_slope_q16")))', "V6-C4 taper gain (room > 0)",
   hi("taper_zero_a") * hi("taper_slope_q16")),
  ("k2 = mul(max(min(ez - a - out, C.ENV_R2_MAX), 0), ek) if ez > a else 0", "V6-C4 envelope k2 (room 0..8192, env_k u16)",
   C.ENV_R2_MAX * U16),
  # V6-C9 (rev 6, D13): slot_consumed any s16; rl_slot was written by g_ok on this call (RL6_CAP is a looser bound than its rate)
  ('e = sub(sp if a < 0 else -sp, self.st("rl_slot"))', "V6-C9 consumed slot - rl_slot", S16 + (C.RL6_CAP * GINV >> 24)),
]

CHECKED = re.compile(r"\b(add|sub|mul)\(")

# Revision 3.3: the lines V5.3 added to reference_model.py that hold plain (unchecked) Python arithmetic, each with its
# worst value and the width it must stay within (None: not integer arithmetic). (anchor, occurrences, what, bound,
# limit.) The same rows and bounds as the proof side's width33.py NEW_SITES; check() requires each anchor exactly
# `occurrences` times and each bound inside its limit.
U8 = 255
V53_SITES = [
  ('"a488": 4 * C.SET_STRIDE_A488, "a490": 4 * C.SET_STRIDE_A490}', 1, "default input cells (constants)",
   4 * max(C.SET_STRIDE_A488, C.SET_STRIDE_A490), LIMIT),
  # rc4: the read set gained V53_READS_TELE (was: "... C.V53_READS + C.V53_READS_LATCH)")
  ("V53_READ_ADDRS = frozenset(a for a, _ in C.V53_READS + C.V53_READS_LATCH + C.V53_READS_TELE)", 1,
   "tuple concatenation", None, None),
  ("self.mem.wr(*INPUT_ADDR[k], v)", 1, "argument unpacking", None, None),
  # auth_n is stored only below AUTH_REGAIN_N (reaching it resets n to 0; state_ok refuses auth_n >= AUTH_REGAIN_N),
  # so n = auth_n + 1 <= AUTH_REGAIN_N, stored as u8
  ('n = self.st("auth_n") + 1', 1, "3.3 I auth_n + 1 (u8)", C.AUTH_REGAIN_N, U8),
  # sv is compared 1 <= sv <= SET_MAX first (and-chain, left to right): (sv - 1) x stride <= (SET_MAX - 1) x stride
  ('== (sv - 1) * C.SET_STRIDE_A488', 1, "3.3 S set offset A488", (C.SET_MAX - 1) * C.SET_STRIDE_A488, LIMIT),
  ('== (sv - 1) * C.SET_STRIDE_A490)', 1, "3.3 S set offset A490", (C.SET_MAX - 1) * C.SET_STRIDE_A490, LIMIT),
  # m_rel and off are s16 reads, so |m_rel - off| <= 65535 in s32; the next line refuses a c outside s16
  ("c = m_rel - off", 1, "3.3 K coarse angle m_rel - off (s32, then the s16 guard)", 2 * 32768, LIMIT),
  ("fits = -32768 <= c <= 32767", 1, "3.3 K s16 guard (unary minus of a constant)", None, None),
  # closing-frame byte 6: bits stay inside a byte (the second form is & 0xFF'd as the C's u8 store)
  ("b6 |= (f & (C.V53F_SET_BAD | C.V53F_FINE_BAD)) << 1 | (f & C.V53F_LIMP) << 2", 1, "3.3 frame byte 6 flags",
   1 | (C.V53F_SET_BAD | C.V53F_FINE_BAD) << 1 | C.V53F_LIMP << 2, U8),
  # rc4 (item M split the TRIM byte 6 line in three and the trim word into p45; was:
  # ('b6 |= self.st("set_id") << 1 | (self.st("v53f") & 7) << 5', 1, "3.3 frame byte 6 set id (then & 0xFF)",
  #  1 | C.SET_MAX << 1 | 7 << 5, U8),
  # ('p = struct.pack(">h", ssat(rtz(self.st("trim_q16"), 8), C.TRIM_MAX >> 8)) + bytes([b6])', 1,
  #  "3.3 frame trim word: ssat to TRIM_MAX >> 8, packed s16 (the + is bytes concatenation)", C.TRIM_MAX >> 8, 32767),)
  ('b6 |= (self.st("v53f") & 7) << 5', 1, "3.3 frame byte 6 v53f bits 5-7", 1 | 7 << 5, U8),
  ('b6 |= self.st("set_id") << 1', 1, "3.3 frame byte 6 set id (then & 0xFF)", 1 | C.SET_MAX << 1 | 7 << 5, U8),
  ("b6 |= sel << 1", 1, "rc4 M frame byte 6 selector (sel <= MEAS_PASS)", 1 | C.MEAS_PASS << 1 | 7 << 5, U8),
  ('p45 = struct.pack(">h", ssat(rtz(self.st("trim_q16"), 8), C.TRIM_MAX >> 8))', 1,
   "3.3 frame trim word: ssat to TRIM_MAX >> 8, packed s16", C.TRIM_MAX >> 8, 32767),
  ("p = p45 + bytes([b6])", 1, "3.3 frame trim page (bytes concatenation)", None, None),
  # rc4 M: tele_ix is k + 1 masked to 3 bits; d is SAS + M_REL - off (three s16 reads) before its ssat to 127; the pass
  # timer is two u16 reads' difference masked to 16 bits
  ('self.set("tele_ix", (k + 1) & 7)', 1, "rc4 M sub-page index k + 1 (k <= 7)", 8, U8),
  ('ssat(self.rd(C.SAS, "s16") + self.rd(C.M_REL, "s16") - off, 127)', 1, "rc4 M coarse error SAS + M_REL - off",
   3 * 32768, LIMIT),
  ('pt = (self.rd(C.TCNT_1, "u16") - self.rd(C.TICK_T0, "u16")) & 0xFFFF', 1, "rc4 pass timer TCNT_1 - TICK_T0 (u16s)",
   0xFFFF, LIMIT),
  # rc4 build_i item 5a (ruling A.1): the cave reaches this compare through iabs_5a, which returns
  # min(4|e|, 0x7FFFFFFF) in place of iabs(e, 0x7FFFFFFF) and is compared with I_FAST_E_A (= 4 x I_FAST_E_A_U).
  # e = ssat(..., e_sat_a) and e_sat_a <= 2^17 - 1 (range row), so 4|e| <= 4 x (2^17 - 1) fits s32 without the
  # saturation; at any |e| the saturating form keeps min(4|e|, m) > 320 <=> |e| > 80
  ("e_fast = C.I_FAST_E_A_U if self.v53e() & C.EN_U and not C.REV6 else C.I_FAST_E_A", 1,
   "rc4 5a cave iabs_5a 4|e| (|e| <= e_sat_a)", 4 * hi("e_sat_a"), LIMIT),
  # rc4 build_i (width33 (v)): the other plain arithmetic rc3 / rc4 added. The harness's TCNT_1 default (a u16 input
  # plus PASS_DEF, masked); the 11-bit enable word from two u8 cells; state_ok's fp_b bound (constants); K's |c - m_abs|
  # (both s16: c passed the s16 guard); interp_tab's knot indices (i <= N_SPD - 2); SPEED bit 20 (AUTH_HELD << 14)
  ('(inp.get("tick_t0", self._t0) + C.PASS_DEF) & 0xFFFF', 1, "rc4 harness TCNT_1 default (u16 + PASS_DEF)",
   0xFFFF + C.PASS_DEF, LIMIT),
  ('return (self.st("v53e") | self.st("v53e_hi") << 8) if C.v53_on() else 0', 1, "rc4 enable word (two u8 cells)",
   0xFFFF, LIMIT),
  ('and (self.st("v53e") | self.st("v53e_hi") << 8) <= C.EN_ALL', 1, "rc4 state_ok enable word (two u8 cells)",
   0xFFFF, LIMIT),
  ('iabs(self.st("fp_b")) <= R_Q8_BOUND + C.FP_X8', 1, "rc4 F state_ok fp_b bound (constants)", FPB, LIMIT),
  ("iabs(c - m_abs) > C.K_MOVED16", 1, "3.3 K moved test |c - m_abs| (s16 each)", 2 * 32768, LIMIT),
  ("range(C.N_SPD - 1):\n      if v_raw < ax[i + 1]:\n        y0, y1 = tab[i]", 1, "rc4 V interp_tab knot loop",
   C.N_SPD, LIMIT),
  ("ax[i + 1]:\n        y0, y1 = tab[i], tab[i + 1]", 1, "rc4 V interp_tab axis index", C.N_SPD, LIMIT),
  ("y0, y1 = tab[i], tab[i + 1]", 1, "rc4 V interp_tab table index", C.N_SPD, LIMIT),
  ("return tab[C.N_SPD - 1]", 1, "rc4 V interp_tab last knot", C.N_SPD, LIMIT),
  ('w |= (self.st("v53f") & C.V53F_AUTH_HELD) << 14', 1, "rc4 I SPEED bit 20 (24-bit word)",
   C.V53F_AUTH_HELD << 14, 0xFFFFFF),
]

# V6 (D08-D13): plain arithmetic of the V6 methods, V53_SITES' form; the same rows as the proof side's width33.py NEW_SITES6.
# Which bounds need an intact calibration, and what protects the other case:
#   any words    every row not named below. Their operands are u8 / u16 / s16 cells, code constants, or a cal6 word index that scrub6 has
#                just tested (c6_ix <= 15). The twin's lim is min(clamp_row u16 x 16, cap_a): with any cap_a, lim <= 65535 x 16, and a negative
#                cap_a gives at least -2^31 + 240.
#   this call    the four V6-C9 rows need dlim in 1..D_LIMIT_V6_MAX and G >= 64. d_max and g_min are io rows: stage_scrub checks both on every call,
#                before stage_gate, and a bad one gives R_CAL_INVALID on that same call (slot 0). ginv is rebuilt from G by g_ok on the call.
#   cal6         dlim >= 1 with any one cal6 word corrupted (the larger of row and floor is taken; tests: every single-bit flip, 10,000 values per
#                word). Two corrupted words together (a ceil6 knot and ceil_floor) can make dlim < 1 until scrub6 finds them, at most 32
#                calls: the products then wrap in the cave (the reference raises), |result| < 2^18, and the slew step and the
#                monitor bound the slot.
#   SITES rows   of the twelve V6 rows there, three more need intact words: "taper room", "taper gain" (taper_zero_a, taper_slope_q16) and
#                "env_z = lim + w" as written (cap_a; with any cap_a it is at most 65535 x 16 + 65535). All three words are steer rows: checked on every
#                live call before stage_gate, so a bad one gives R_CAL_INVALID on that call.
# D16 has no row: its region-2 functions have no line of their own in this file. They are bound by returning region 1's value, wrapping
# included, for every argument and every word (helper_diff.py, ff_diff.py).
U32, S16N = 0xFFFFFFFF, 32768
_lim, _wmax = U16 * C.A_PER_TGT, C.CAL6_LENGTH // 4 - 1       # min(clamp_row x 16, cap_a) for any two words; the last cal6 word index
V6_SITES = [
  ('b"\\xff" * C.CAL6_LENGTH', 1, "harness: erased cal6 (bytes repetition)", None, None),
  ('s_req = ssat(-(self.mul_shr14_env(x, self.st("ginv")) if C.REV6', 1,
   "V6-C9 -(x x GINV >> 14) (|x| <= dlim <= d_max, the hook only reduces)", hi("d_max") * GINV >> C.SLOT_SHIFT, LIMIT),
  ('struct.unpack_from(">I", self.cal6, 4 * k)', 1, "V6-C5 cal6 word offset (u32 read)", 4 * _wmax, C.CAL6_LENGTH - 4),
  ('struct.unpack_from(">i", self.cal6, 4 * k)', 1, "V6-C5 cal6 word offset (s32 read)", 4 * _wmax, C.CAL6_LENGTH - 4),
  ("self.cal6_s32(k0 + i) for i in range(C.N_SPD)", 1, "V6-C1 cal6 table word index (k0 <= CAL6_W_RL)",
   C.CAL6_W_RL + C.N_SPD - 1, _wmax),
  ('acc = (self.st("c6_acc") + (x >> 16) + (x & 0xFFFF)) & 0xFFFF', 1, "V6-C5 halfword sum (three u16)", 3 * U16, LIMIT),

  ("ok = ix <= C.CAL6_WORDS - 1", 1, "V6-C5 last word index (constants)", _wmax, U8),
  ("if ok and ix == C.CAL6_WORDS - 1:", 1, "V6-C5 last word index (constants)", _wmax, U8),
  ("    if ix == C.CAL6_WORDS - 1:", 1, "V6-C5 last word index (constants)", _wmax, U8),
  ('self.set("c6_ix", ix + 1)', 1, "V6-C5 next word (ix <= 14 here)", _wmax, U8),
  ('vm = sat(self.rd(C.SPEED, "s16") - 2, 0, C.SPEED_MAX_RAW - C.SEAM_LAG)', 1, "V6-C3 speed cell - 2 (s16)", S16N + 2, LIMIT),
  ("z = lim + max(lim >> 4, C.ENV_MIN_A)", 1, "V6-C3 twin zero lim + w (+ TWIN_MARGIN_A on the next line)",
   _lim + (_lim >> 4) + C.TWIN_MARGIN_A, LIMIT),
  ("u = theta_a & 0xFFFFFFFF if theta_a >= 0 else (-theta_a) & 0xFFFFFFFF", 1, "V6-C4 |theta_a| (u32, any s32)", 1 << 31,
   U32),
  ("a = u - (u >> 31)", 1, "V6-C4 min(|theta_a|, 2^31 - 1)", (1 << 31) - 1, LIMIT),
  # D13's hook. The C's products are u32 and wrap at 2^32; the reference raises there
  ('m = check(abs(a) * check(b, "u32"), "u32") >> C.SLOT_SHIFT', 1, "V6-C9 |x| x GINV (u32)", C.D_LIMIT_V6_MAX * GINV, U32),
  ('m = min(m, max(check(m * f, "u32") >> 16, e))', 1, "V6-C9 m x f (u32), f < 65536",
   (C.D_LIMIT_V6_MAX * GINV >> C.SLOT_SHIFT) * (C.Q16 - 1), U32),
  ("return -m if a < 0 else m", 1, "V6-C9 x's sign put back", C.D_LIMIT_V6_MAX * GINV >> C.SLOT_SHIFT, LIMIT),
  ('th = ((self.cal.u16("rate_row", v) * C.RATE_K_Q16) >> 16) + C.RATE_OFF', 1, "V6-T1 RATE rate_row x K (u16)",
   U16 * C.RATE_K_Q16, LIMIT),
  ('b6 = ((f & C.V6F_RAISED) | (1 << 1 if self.st("c6_ok") == 1 else 0) | ((f & C.V6F_ZONE) << 1)', 1,
   "V6-T1 LIMIT byte 6, bits 0-2", C.V6F_RAISED | 1 << 1 | C.V6F_ZONE << 1, U8),
  ('| ((f & C.V6F_TWIN) << 1) | ((self.st("rel_x") & 3) << 4) | (rate << 6) | (self.st("rl_hi") & 0x80))', 1, "V6-T1 LIMIT byte 6, bits 3-7",
   C.V6F_TWIN << 1 | 3 << 4 | 1 << 6 | 0x80, U8),
  ("hdr = bytes([b[0], (C.PAGE_LIMIT << 5) | (b[1] & 0x1F)]) + bytes(b[2:4])", 1,
   "V6-T1 LIMIT byte 1 (the + is bytes concatenation)", C.PAGE_LIMIT << 5 | 0x1F, U8),
  ('out = hdr + bytes([self.st("set_id") & 0xFF', 1, "V6-T1 LIMIT page (bytes concatenation)", None, None),
  ("return out + bytes([tx_checksum(C.ADDR_FB_SLOW, out)])", 1, "V6-T1 checksum appended (bytes concatenation)", None,
   None),
  # V6-C10 (D19). r_q8 is inside R_Q8_BOUND (state_ok on this live call, then the shaper), theta_a inside THETA_A; motor speed, torque, slot and speed are
  # s16 cells; wa and wv any u16; AWAY any s16 (a corrupted cell only shifts the count); tc_ctr at most TC_CTR_BOUND (state_ok)
  ('self.set("away", -C.TC_HT)', 1, "V6-C10 hold-off (constant)", C.TC_HT, LIMIT),
  ('e = (self.st("r_q8") >> 8) - theta_a', 1, "V6-C10 e = r - theta", (R_Q8_BOUND >> 8) + THETA_A, LIMIT),
  ("hand, v_min, w_min = 0, 20, 2 * wa - 113", 1, "V6-C10 2 x tc_wa - 113 (any u16)", 2 * U16, LIMIT),
  ("aw += 2 if aw < -2 else 0", 1, "V6-C10 paid back 2 more (AWAY any s16)", S16N, LIMIT),
  ("if (hand > 0 and mw >= -wa) or (hand < -1 and mw <= wa):", 1, "V6-C10 -tc_wa (any u16)", U16, LIMIT),
  ("aw = max(aw - C.TC_HD, -C.TC_HT)", 1, "V6-C10 hold-off step (AWAY any s16)", S16N + C.TC_HD, LIMIT),
  ("      aw += 1\n", 1, "V6-C10 pay back 1", S16N, LIMIT),
  ("8 * abs(a) >= 7 * ceil", 1, "V6-C10 mark: the cave forms (|a| - L) x 8 + L", 8 * (C.D_LIMIT_V6_MAX + S16N) + S16N, LIMIT),
  ('self.set("tc_ctr", self.st("tc_ctr") - 1)', 1, "V6-C10 one count back (only from 1 up)", C.TC_CTR_BOUND, LIMIT),
  ('self.set("tc_ctr", (n + 1) & 0xFFFF)', 1, "V6-C10 tc_n + 1", C.TC_N_MAX + 1, LIMIT),
  ("elif v <= v_min or reach < C.AW_EV or mw < (wa + 1 if limit_case else -C.TC_W):", 1, "V6-C10 tc_wa + 1 (any u16)", U16 + 1, LIMIT),
  ("aw = max(aw - 2, 0)", 1, "V6-C10 drain 2", S16N + 2, LIMIT),
  ('aw += 2 if mw > 5 * wa else 1', 1, "V6-C10 5 x tc_wa (any u16); AWAY + 2", 5 * U16, LIMIT),
  ('if far >= C.FAR_N or aw + self.st("tc_ctr") >= n:', 1, "V6-C10 AWAY + tc_ctr", S16N + 2 + C.TC_CTR_BOUND, LIMIT),
  # slew_ok_v6 round V5.2's slew_ok: s16 values with a sign taken out
  ('out, before = s * side, self.st("mon_slot") * side', 1, "V6-C3 s and mon_slot without s's sign", S16N, LIMIT),
  ('th = self.st("theta16") * side', 1, "V6-C3 theta16 without s's sign", S16N, LIMIT),
  # end A (D19) and E; D20's rule 266 and U
  ('far, reach = self.st("far"), C.wrap32(e * min(v, 240))', 1, "end A |e| x v, v 0..240; a negative speed cell wraps in the cave as here and only lets FAR run on or clears it", ((R_Q8_BOUND >> 8) + THETA_A) * 240, LIMIT),
  ('push = sp * self.st("g_cached")', 1, "end A slot x G (slot any s16; g_ok refuses G outside MON_G_MIN..MON_G_MAX before it is cached)", S16N * C.MON_G_MAX, LIMIT),
  ("far = max(far - 1, 0)", 1, "end A runs down (FAR any s16)", S16N + 1, LIMIT),
  ("far += 1", 1, "end A counts (FAR any s16)", S16N, LIMIT),
  ("e, sp, mw, th, hand, last = -e, -sp, -mw, -th, ~hand, -last", 1, "end A sign flip (s16 cells to +32768 in s32)", (R_Q8_BOUND >> 8) + THETA_A, LIMIT),
  ("and push <= C.REL_S_MAX << 10:", 1, "E 1296 << 10", C.REL_S_MAX << 10, LIMIT),
  ('self.set("rl_hi", -1)', 1, "rl_hi off (constant)", 1, LIMIT),
  ("        count -= 40\n", 1, "warning count (WARN any s16)", S16N + 40, LIMIT),
  ("        count += 3\n", 1, "warning count under a hand", S16N + 3, LIMIT),
  ("        count += 40 if abs(torque) <= 127 else 14\n", 1, "warning count; |torque| of an s16", S16N + 40, LIMIT),
  ("        count -= 20\n", 1, "warning count, short of the reference", S16N + 20, LIMIT),
  ("      past = e if th < 0 else -e\n", 1, "warning distance", (R_Q8_BOUND >> 8) + THETA_A, LIMIT),
  ("    x = C.wrap32(theta_a - (y >> 4))\n", 1, "A4 theta_a - y / 16 (y any s32)", THETA_A + (1 << 27), LIMIT),
  ("      y, x = C.wrap32(theta_a * 16), 0                  # wraps only for |theta_a| over 2^27; |theta16| x 10 + the trim stays under 2^19\n", 1, "A4 theta_a x 16", THETA_A * 16, LIMIT),
  ('self.set("ang_f", y + x)', 1, "A4 y + x, |x| <= LEAD_X_MAX: |y / 16| <= THETA_A + LEAD_X_MAX", (THETA_A + C.LEAD_X_MAX + 1) * 16 + C.LEAD_X_MAX, LIMIT),
  ("      out = max(-x if theta_a < 0 else x, 0)", 1, "A4o the lead, outward only", C.LEAD_X_MAX, LIMIT),
  # k18: the switch at the end of the raise, the wider twin word, the counts of 25, the camera's line under 40 km/h, and V6-C14. V6-C14's other lines hold wrap32 at each step, as the cave's words
  # wrap (any damaged word); on sound words its largest are these
  ('wide = max(self.cal.u16("clamp_row", vm), self.cal.u16("clamp_row", vm + C.SEAM_LAG))', 1, "V6-C3 twin row index vm + 4", C.SPEED_MAX_RAW, C.SPEED_MAX_RAW),
  ('and v_raw < ends + (C.SEAM_OFF if hold else C.SEAM_ON)', 1, "V6 switch: end of the raise (u16) + 10", U16 + C.SEAM_OFF, LIMIT),
  ("left = C.WRONG_WIN + 1", 2, "counts of 25: one more, taken off on the same call", C.WRONG_WIN + 1, U8),
  ("past = max(v, C.FAC_VL) - C.FAC_V0", 1, "V6-C12 camera line, v under FAC_V1", C.FAC_V1, LIMIT),
  ("past * (C.FAC_KL if past < 0 else C.FAC_K)", 1, "V6-C12 camera line x slope", C.FAC_V1 * C.FAC_K, LIMIT),
  ("past = sum(c * x for c, x in zip((17, 12, 9, 7, 5, 4, 3, 2, 2, 1, 1, 1)", 1, "V6-C14 wheel speed, weights 64 x s16", 64 * S16N, LIMIT),
  ('e = w32(quot(r, 256) - self.st("theta16") * C.A_PER_M16', 1, "V6-C14 e", (R_Q8_BOUND >> 8) + S16N * C.A_PER_M16 + 4096 * C.A_PER_M16, LIMIT),
  ("m16(w32(rate << 8)", 1, "V6-C14 rate x 256", C.RATE_CAP_Q8 << 8, LIMIT),
  ("s = b[0] + b[1] + b[2] + b[3] + b[4] + b[5] + b[6] + (addr >> 8) + (addr & 0xFF)", 1, "V6-C7 checksum sum (9 bytes)",
   9 * U8, LIMIT),
]


# Round 4 (review 2, finding 7): the validator's own s32 arithmetic in the cave (controller.c cross_ok, release_bound and
# hand_over; spec consts.cross_field_fail / hand_over_ticks, where Python integers cannot wrap). Bounds from the range
# rows, which ranges_ok has passed before cross_ok runs.
_VX = min(hi("d_max"), C.STOCK_TABLE_MAX)
VALIDATOR = [
  ("cross_ok: min(d_max, STOCK_TABLE_MAX) x global_scale_q16", _VX * hi("global_scale_q16")),
  ("cross_ok: x + rl_release_d - 1 (udiv24 dividend, must be below 2^24)", (_VX + hi("rl_release_d") - 1) << 7),
  ("cross_ok: law_stock_n + release ticks", hi("law_stock_n") + _VX),
]


def checked_lines(src):
  """Line numbers (1-based) of reference_model.py holding a checked add / sub / mul call (not a def)."""
  return {i + 1 for i, ln in enumerate(src.splitlines()) if CHECKED.search(ln) and not ln.lstrip().startswith("def ")}


def site_lines(src):
  """{line: anchor}: the first line of each anchor; a multi-line anchor also covers its other lines."""
  out = {}
  for anchor, _, _ in SITES:
    n = src.count(anchor)
    if n == 0:
      raise AssertionError(f"stale row: {anchor[:70]}")
    pos = -1
    for _ in range(n):
      pos = src.index(anchor, pos + 1)
      first = src.count("\n", 0, pos) + 1
      for k in range(anchor.rstrip("\n").count("\n") + 1):
        out[first + k] = anchor
  return out


def check(src=None):
  src = src or open(os.path.join(HERE, "reference_model.py")).read()
  lines = site_lines(src)
  missing = sorted(checked_lines(src) - set(lines))
  over = [(what, b) for _, what, b in SITES if not b < LIMIT] + [(what, b) for what, b in VALIDATOR if not b < LIMIT]
  for anchor, n, what, b, lim in V53_SITES + V6_SITES:      # revision 3.3, V6: plain arithmetic they added
    if src.count(anchor) != n:
      raise AssertionError(f"stale V53_SITES row ({src.count(anchor)} occurrences, expected {n}): {anchor[:70]}")
    if b is not None and not 0 <= b <= lim:
      over.append((what, b))
  return missing, over


def main():
  for _, what, b in SITES:
    print(f"{what:40s} {b:>14d}  {b / LIMIT:8.4f} of 2^31")
  for what, b in VALIDATOR:
    print(f"{what:40s} {b:>14d}  {b / LIMIT:8.4f} of 2^31")
  for _, _, what, b, lim in V53_SITES + V6_SITES:
    print(f"{what:40s} {'not integer arithmetic' if b is None else f'{b:>14d}  limit {lim}'}")
  missing, over = check()
  print("lines without a row:", missing or "none")
  print("rows at or above 2^31:", over or "none")
  return 1 if missing or over else 0


if __name__ == "__main__":
  sys.exit(main())
