#!/usr/bin/env python3
"""Revision 2.4 width proof (red-team finding 2): no checked add / sub / mul in angle_ref_mazda.py can leave s32 for
ANY calibration block whose words are each inside consts.fw_range_table() (the range check the cave runs at magic init
and on every call), at any state the spec reaches, for any input word. python3 -I width_proof.py prints the table.

Method [derived]: interval analysis by hand, one row per source line holding checked arithmetic. Each row names the
operands' worst |value| from (a) the single-word ranges (CAL_BOUNDS, DERIVED_BOUNDS, u16 rows at 65535), (b) the
input words at their full width (s16 reads at 32768, v_raw 0..SPEED_MAX_RAW, G inside g_min..g_max before GINV is
used), (c) the state invariants listed in STATE below, and gives the worst |result|. Only single-word ranges are used,
never a cross-field rule (axis order, reciprocal = 2^16 / spacing, F <= A, law order): so the proof also holds for a
block corrupted inside its ranges between two rolling sums. The interpolation fraction is saturated to 0..Q16 for that
reason (angle_ref_mazda.interp; a no-op on a validated block). mul_shr (64-bit product, saturated shift) can only fail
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
  ("k = sat(mul(sub(v_raw, C.TRIM_V0), C.TRIM_K_RECIP), 0, C.TRIM_Q15)", "3.2 trim speed weight (v_raw - V0) x recip",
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
  ("d = add(d, self.ff_dlim(self.stage_ff(v_raw)))", "D + FF (2.6.1: + the kv term, |.| <= kv_sat; 3.1: an ssat on top)",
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
]

CHECKED = re.compile(r"\b(add|sub|mul)\(")


# Round 4 (review 2, finding 7): the validator's own s32 arithmetic in the cave (cave.c cross_ok, release_bound and
# hand_over; spec consts.cross_field_fail / hand_over_ticks, where Python integers cannot wrap). Bounds from the range
# rows, which ranges_ok has passed before cross_ok runs.
_VX = min(hi("d_max"), C.STOCK_TABLE_MAX)
VALIDATOR = [
  ("cross_ok: min(d_max, STOCK_TABLE_MAX) x global_scale_q16", _VX * hi("global_scale_q16")),
  ("cross_ok: x + rl_release_d - 1 (udiv24 dividend, must be below 2^24)", (_VX + hi("rl_release_d") - 1) << 7),
  ("cross_ok: law_stock_n + release ticks", hi("law_stock_n") + _VX),
]


def checked_lines(src):
  """Line numbers (1-based) of angle_ref_mazda.py holding a checked add / sub / mul call (not a def)."""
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
  src = src or open(os.path.join(HERE, "angle_ref_mazda.py")).read()
  lines = site_lines(src)
  missing = sorted(checked_lines(src) - set(lines))
  over = [(what, b) for _, what, b in SITES if not b < LIMIT] + [(what, b) for what, b in VALIDATOR if not b < LIMIT]
  return missing, over


def main():
  for _, what, b in SITES:
    print(f"{what:40s} {b:>14d}  {b / LIMIT:8.4f} of 2^31")
  for what, b in VALIDATOR:
    print(f"{what:40s} {b:>14d}  {b / LIMIT:8.4f} of 2^31")
  missing, over = check()
  print("lines without a row:", missing or "none")
  print("rows at or above 2^31:", over or "none")
  return 1 if missing or over else 0


if __name__ == "__main__":
  sys.exit(main())
