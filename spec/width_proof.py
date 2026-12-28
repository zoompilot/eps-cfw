#!/usr/bin/env python3
# Copyright (c) 2026-, Zeph Leggett.
#
# This file is part of zoompilot and is licensed under the MIT License.
# See the LICENSE.md file in the root directory for more details.
"""Proof that the controller's 32-bit arithmetic can't overflow, whatever the inputs, for every calibration whose words are
each inside their range (consts.fw_range_table). The firmware checks those ranges when it starts and again while it runs.
Run it to print the table: python3 width_proof.py

How: interval analysis by hand. Each row below stands for a line of reference_model.py and gives the largest absolute value
that any step of that line can reach. The bounds come from
  the range of each calibration word (a u16 row counts with 65535),
  the full width of every input word (32768 for an s16), v_raw within 0..SPEED_MAX_RAW, and G within g_min..g_max,
  the ranges of the state words, listed below.
No rule between two words is used, such as the order of the speed axis. So the proof also holds for a block that was
damaged inside its ranges and that the rolling sum has not found yet. The model saturates the interpolation fraction for
this reason.

mul_shr needs no row: a 64-bit product of two 32-bit words always fits, and the shifted result is saturated.

check() finds a line with checked arithmetic (add, sub, mul) that has no row, a row whose line is gone, and a bound that is
too large. PLAIN holds lines with ordinary Python arithmetic in the raised limit, the monitors and the reports. That list is
made by hand: a new line of that kind is not noticed. tests/test_widths.py runs check() and compares the bounds of ROWS with
what the lines reach on random drives with damaged words.

State words. state_ok checks the ones marked * before they are used, so that a flipped bit can't leave the range:
  tgt_acc       within 8192 x 16: a 14-bit field *
  jump_credit   0..65535 x 25
  r_q8          within R_Q8_BOUND, or the clamp while steering *
  v_q8          within RATE_CAP_Q8 *
  i_q16         within the table's largest value *
  stall_s       within d_max *
  g_auth, gl, gh  0..Q16 *
  tc_ctr        0..TC_CTR_BOUND *
  slot_consumed any s16, with a complement *
  ginv          at most 2^24 / g_min: g_ok checks it against G on every call
  theta16       any s16: saturated before it is stored
  wop_h0..h10   any s16: the motor speed as read
  trim_q16      within TRIM_MAX: saturated when it is read and when it is stored
"""
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import consts as C  # noqa: E402

LIMIT = (1 << 31) - 1
U8, U16, U32, S16 = 0xFF, 0xFFFF, 0xFFFFFFFF, 1 << 15
V_RAW = C.SPEED_MAX_RAW


def hi(name):
  """The top of a calibration word's range. Three tables have one that depends on d_max: at most STOCK_OUT_CLAMP."""
  top = (C.CAL_BOUNDS.get(name) or C.DERIVED_BOUNDS[name])[1]
  return C.STOCK_OUT_CLAMP if callable(top) else top


def interp_max(word):
  """|interp| is at most |y0| + |y1 - y0|, because the fraction is at most 1: 3 times the largest word."""
  return 3 * word


D_MAX = hi("d_max")
GINV = (1 << C.GINV_SHIFT) // C.CAL_BOUNDS["g_min"][0]
TGT = 8192 * C.A_PER_TGT
CLAMP = U16 * C.A_PER_TGT
JUMP = U16 * hi("stale_ticks")
THETA16 = 3 * S16                       # M_REL - ref_m16, and ref_m16 is M_REL - M_ABS at the latch
TRIM_APP = C.TRIM_MAX >> 8
TRIM_A = TRIM_APP * C.A_PER_M16 >> 8
THETA_A = THETA16 * C.A_PER_M16 + TRIM_A
R_Q8 = THETA_A * C.Q8                   # the reference pinned to the wheel; also above state_ok's R_Q8_BOUND
E_A = (R_Q8 >> 8) + THETA_A             # reference - wheel angle
V_Q8 = C.RATE_CAP_Q8
I_MAX = interp_max(D_MAX << 16)
FIR = sum(C.WOP_FIR_W) * S16
STEP_SLOT = max(1, C.RL_Q10_MAX * GINV >> C.GINV_SHIFT)     # rl_slot
FRAC = (V_RAW + hi("spd_axis")) * hi("spd_recip_q16")
SHAPER_E = TGT * C.Q8 + R_Q8
TYRES = interp_max(hi("ks_q16")) * THETA_A >> 16
P_AND_I = (interp_max(hi("kpi_q16")) * hi("ew_sat") >> 16) + (I_MAX >> 16)
DEMAND = P_AND_I + 2 * D_MAX            # with the feed-forward and the push against a stalled wheel, each within the limit

WIDER = max(C.TC_BAND_A) * hi("h_lo")

# (a piece of the line, what it works out, the largest absolute value on the line)
ROWS = [
  # the command
  ("return mul(t - 0x4000 if t & 0x2000 else t, C.A_PER_TGT)", "target", TGT),
  ('min(add(self.st("jump_credit"), jr), mul(jr, self.cal.s32("stale_ticks")))', "budget for jumps", JUMP + U16),
  ('mul(self.cal.s32("stale_ticks"), C.TICK_CNT)', "age limit of a frame", hi("stale_ticks") * C.TICK_CNT),
  ('step = iabs(sub(tgt, self.st("tgt_acc")))', "step of the target", 2 * TGT),
  ('self.set("jump_credit", sub(allow, step))', "budget spent", JUMP + 2 * TGT),
  ('mul(self.cal.u16("jump_row", v_raw), since)', "allowance", JUMP),
  # the wheel angle
  ('theta16 = -sub(m_rel, self.st("ref_m16"))', "angle, 1/16 deg", THETA16),
  ("if iabs(sub(theta16, sas)) > self.mm_tol()", "difference to 0x082", THETA16 + S16),
  ('if iabs(sub(theta16, sas)) > self.cal.s32("latch_tol16")', "the same for the drift count", THETA16 + S16),
  ("return add(mul(theta16, C.A_PER_M16), self.stage_trim(theta16, sas, sas_ok))", "angle with the trim", THETA_A),
  ("iabs(sub(-m_abs, sas))", "agreement for the latch", 2 * S16),
  ("total = add(total if n > 1 else 0, add(sas, m_abs))", "sum for the latch",
   C.LATCH_AVG_N * hi("latch_tol16") + 2 * S16),
  ("mean = rtz(add(total, half if total >= 0 else -half), C.LATCH_AVG_SHIFT)", "its mean",
   C.LATCH_AVG_N * hi("latch_tol16") + C.LATCH_AVG_N),
  ('self.set("ref_m16", add(sub(m_rel, m_abs), mean))', "reference", 2 * S16 + hi("latch_tol16")),
  ('return add(self.cal.s32("mm_tol16"), rtz(mul(self.cal.s32("mm_kw_q16"), w), 16))', "tolerance",
   hi("mm_kw_q16") * S16),
  ("tgt = mul(ssat(sub(sas, theta16), C.TRIM_MAX >> 16), C.Q16)", "where the trim goes",
   max(THETA16 + S16, (C.TRIM_MAX >> 16) * C.Q16)),
  ("trim = ssat(add(trim, ssat(rtz(mul(sub(tgt, trim), C.TRIM_K_TAU), 16), C.TRIM_SLEW)), C.TRIM_MAX)", "trim",
   max(2 * C.TRIM_MAX * C.TRIM_K_TAU, C.TRIM_MAX + C.TRIM_SLEW)),
  ("k = sat(mul(sub(v_raw, C.TRIM_V0), C.TRIM_K_RECIP), 0, C.TRIM_Q15)", "its share at this speed",
   max(V_RAW, C.TRIM_V0) * C.TRIM_K_RECIP),
  ("app = rtz(mul(k, rtz(trim, 8)), 15)", "the part that is applied", C.TRIM_Q15 * TRIM_APP),
  ("return rtz(mul(app, C.A_PER_M16), 8)", "the same in A", TRIM_APP * C.A_PER_M16),
  # the gate
  ('p = mul(ginv, g, "s64")', "GINV x G, 64 bits: both factors fit 32", 0),
  ("return rtz(add(mul(units, ginv), (1 << C.SLOT_SHIFT) - 1), C.SLOT_SHIFT)", "release step",
   max(C.RL_RELEASE_D_MAX, C.REL_FAST_D, C.REL_SLOW_D) * GINV + (1 << C.SLOT_SHIFT)),
  ('if mul(iabs(s), self.rd(C.G_ADDR, "s16")) > C.REL_T0 << 10:', "slot x G", S16 * hi("g_max")),
  ('iabs(sub(self.st("theta16"), self.rd(C.SAS, "s16"))) > C.GATE_TOL16', "difference to 0x082 at the start", 2 * S16),
  ('self.set("r_q8", mul(theta_a, C.Q8) if theta_a is not None else 0)', "reference put on the wheel", R_Q8),
  # the slew monitor
  ("return mul(min(iabs(sub(s, p)), iabs(s)), g) <= C.MON_LIM", "step x G", 2 * S16 * C.MON_G_MAX),
  ('lim = min(mul(wide, C.A_PER_TGT), self.cal.s32("cap_a"))', "its own clamp", CLAMP),
  ("if mul(-th, C.A_PER_M16) >= lim", "angle", S16 * C.A_PER_M16),
  # tables over speed
  ('return sat(mul(dist, self.cal.s32("spd_recip_q16", i)), 0, C.Q16)', "fraction of a segment", FRAC),
  ('return add(y0, mul_shr(sub(y1, y0), self.frac(sub(v_raw, self.cal.s32("spd_axis", i)), i), 16))',
   "value of a table; the largest is i_max", I_MAX),
  ('return add(y1, mul_shr(sub(y0, y1), self.frac(sub(self.cal.s32("spd_axis", i + 1), v_raw), i), 16))',
   "value of a table, falling; the largest is ast_a", interp_max(max(hi("ast_a"), *C.TC_BAND_A, *C.TC_STALL_A))),
  # target and reference
  ('self._lim = min(mul(self.cal.u16("clamp_row", v_row), C.A_PER_TGT), self.cal.s32("cap_a"))', "clamp", CLAMP),
  ('self.set("env_z", add(lim, w))', "end of the envelope", hi("cap_a") + max(hi("cap_a") >> 4, C.ENV_MIN_A)),
  ("e = sub(mul(c_a, C.Q8), r_old)", "error of the reference", SHAPER_E),
  ('acc = sub(mul_shr(self.cal.s32("shaper_k1"), e, 16), mul_shr(self.cal.s32("shaper_k2"), v_old, 16))', "acceleration",
   (hi("shaper_k1") * SHAPER_E >> 16) + (hi("shaper_k2") * V_Q8 >> 16)),
  ("v = ssat(add(v_old, ssat(acc, a)), self._rate)", "speed", V_Q8 + C.ACC_CAP_Q8),
  ("lim8 = mul(self._lim, C.Q8)", "clamp, Q8", hi("cap_a") * C.Q8),
  ("dist = sub(lim8, mul(sg, r_old))", "way to the clamp", hi("cap_a") * C.Q8 + R_Q8),
  ('if mul(sub(av, a), av, "s64") > mul(mul(2, a), sub(dist, av), "s64"):', "can it still stop? 64-bit products of",
   max(2 * C.ACC_CAP_Q8, hi("cap_a") * C.Q8 + R_Q8 + V_Q8)),
  ("v = mul(sg, min(av, max(0, sub(mul(sg, v_old), a))))", "speed while it brakes", V_Q8 + C.ACC_CAP_Q8),
  ("r = add(r_old, v)", "reference", R_Q8 + V_Q8),
  # the demand
  ('e = ssat(sub(rtz(self.st("r_q8"), 8), theta_a), cal.s32("e_sat_a"))', "angle error", E_A),
  ('w_ref = ssat(add(mul_shr(self.interp("kpo_q16", v_raw), e, 16), w_ff), cal.s32("w_ref_max"))', "wanted speed",
   (interp_max(hi("kpo_q16")) * hi("e_sat_a") >> 16) + (V_Q8 * hi("rate_a2w_q8") >> 16)),
  ('ew = ssat(sub(w_ref, w_op), cal.s32("ew_sat"))', "speed error", hi("w_ref_max") + S16),
  ('d = add(mul_shr(self.interp("kpi_q16", v_raw), ew, 16), rtz(self.st("i_q16"), 16))', "demand", P_AND_I),
  ("d = add(d, self._ffo)", "with the feed-forward", P_AND_I + D_MAX),
  ("d = add(d, push)", "with the push", DEMAND),
  ("step = mul(step, C.I_FAST)", "integrator step on the fast way back", C.I_FAST * hi("i_step_max_q16")),
  ("if (i > 0 and add(i, step) < 0) or (i < 0 and add(i, step) > 0):", "does it cross 0",
   I_MAX + C.I_FAST * hi("i_step_max_q16")),
  ("i = add(i, step)", "integrator", I_MAX + C.I_FAST * hi("i_step_max_q16")),
  ('self.set("i_q16", ssat(i, min(self.interp("i_max_q16", v_raw), mul(dlim, C.Q16))))', "limit, Q16", D_MAX * C.Q16),
  ("s = mul(C.WOP_FIR_W[0], m)", "low-pass of the motor speed", C.WOP_FIR_W[0] * S16),
  ('s = add(s, mul(C.WOP_FIR_W[k + 1], self.st(f"wop_h{k}")))', "its partial sums", FIR),
  ("return -rtz(add(s, half if s >= 0 else -half), C.WOP_FIR_SHIFT)", "rounded", FIR + (1 << (C.WOP_FIR_SHIFT - 1))),
  ('self._ff = ssat(add(tyres, friction), self.interp_floor("ffcap_d", v_raw))', "feed-forward",
   TYRES + interp_max(D_MAX)),
  ('return ssat(add(self._ff, kv), self.interp_floor("auth_d", v_raw))', "with the reference's speed",
   interp_max(D_MAX) + hi("kv_sat")),
  ("if way == hand and mul(sub(theta_a, ref), way) <= past_max:", "wheel past the reference or the target",
   THETA_A + max(R_Q8 >> 8, TGT)),
  ("if sg == 0 or not free or mul(s, sg) < 0:", "sign of the push", D_MAX),
  ('closing = mul(-sg, self.st("v_q8"))', "the reference's speed toward the wheel", V_Q8),
  ("soon = closing > 0 and mul(mul(iabs(s), closing), C.STALL_LEAD) >= mul(mul(iabs(e), C.Q8), rel)",
   "is it there before the push is gone",
   max(D_MAX * V_Q8 * C.STALL_LEAD, hi("e_sat_a") * C.Q8 * C.RL_RELEASE_D_MAX)),
  ('w_ref == mul(sg, self.cal.s32("w_ref_max"))', "largest wanted speed", hi("w_ref_max")),
  ("size = add(mul(s, sg), C.STALL_STEP)", "push, growing", D_MAX + C.STALL_STEP),
  ("size = max(0, sub(mul(s, sg), C.STALL_DECAY))", "push, falling", D_MAX + C.STALL_DECAY),
  ("s = mul(sg, min(size, max(0, sub(dlim, mul(sg, d)))))", "push, with room up to the limit", D_MAX + P_AND_I + D_MAX),
  # end stop and envelope
  ('room = sub(self.cal.s32("taper_zero_a"), a)', "way to the end stop", hi("taper_zero_a") + THETA_A),
  ('k = 0 if room <= 0 else min(C.Q16, mul(room, self.cal.s32("taper_slope_q16")))', "its gain",
   hi("taper_zero_a") * hi("taper_slope_q16")),
  ("if mul(left, slope) < C.Q16:", "gain of the envelope", C.ENV_R2_MAX * U16),
  ("f = mul(left, slope)", "the same", C.ENV_R2_MAX * U16),
  # the driver
  ('self.set("g_auth", min(C.Q16, add(self.st("g_auth"), self.cal.s32("auth_step_q16"))))', "engage ramp",
   C.Q16 + hi("auth_step_q16")),
  ('gl = min(C.Q16, add(self.st("gl"), cal.s32("law_up_q16")))', "gain after a hand-over", C.Q16 + hi("law_up_q16")),
  ('x = min(1024, max(0, sub(iabs(tm, C.S16_SYM), cal.s32("h_lo"))))', "torque of the hand above h_lo",
   S16 + hi("h_lo")),
  ('want = sub(C.Q16, min(C.Q16, mul(x, cal.s32("h_k_q16"))))', "gain against a hand", 1024 * hi("h_k_q16")),
  ('gh = want if want < gh else min(want, add(gh, cal.s32("h_up_q16")))', "its way back", C.Q16 + hi("h_up_q16")),
  # the output
  ('slowest = sub(p if a < 0 else -p, self.st("rl_slot"))', "slot less one step", S16 + STEP_SLOT),
  ("return sat(s_req, sub(s_prev, rl), add(s_prev, rl))", "slot and one step", S16 + STEP_SLOT),
  # the self-check
  ('e = sub(rtz(self.st("r_q8"), 8), theta_a)\n    side', "angle error", E_A),
  ('toward = mul(s, self.rd(C.G_ADDR, "s16")) * -side', "slot x G", S16 * hi("g_max")),
  ("hand_off = mul(tm, side)", "the hand", S16),
  ("wide = add(band, udiv24(mul(band, min(hand_off - t_on, full)), full))", "wider band", WIDER),
  ('coming = mul(-self.rd(C.MOTOR_W, "s16"), side) > C.TC_W', "motor speed", S16),
  ("at_limit = rate_limited or toward >= mul(C.TC_FRAC_Q8 * 4, dlim)", "share of the limit", C.TC_FRAC_Q8 * 4 * D_MAX),
  ('mul(theta_a, side) >= self.interp_floor("tc_stall_a", v_raw)', "angle", THETA_A),
  ("ff = mul(self._ffo * side, 1024)", "feed-forward", D_MAX * 1024),
  ('turning_round = rate_limited and toward < 0 and mul(self.st("d_pre"), side) > 0', "demand", DEMAND),
  ("n = add(n, C.TC_KW if wrong else 1)", "count", C.TC_CTR_BOUND + C.TC_KW),
  # the reports
  ('theta = ssat(add(self.st("theta16"), rtz(self.st("trim_app"), 8)), C.S16_SYM)', "angle", S16 + (TRIM_APP >> 8)),
  ('drv = sat(rtz(mul(-self.rd(C.DRIVER_T, "s16"), 10), 8), -127, 127)', "driver torque", S16 * 10),
]

# The same for lines with plain arithmetic. (a piece of the line, how often it occurs, what, largest value, its limit.)
# Every operand here is a state or input word at its full width, a constant, or one of these:
#   dlim is 1..D_LIMIT_V6_MAX, whatever is damaged in the raised limit's block: d_max is the upper bound, and every ceiling
#   is at least STK_FLOOR. d_max and g_min (G is at least 64) are checked on every call before stage_gate.
#   taper_zero_a, taper_slope_q16 and cap_a are checked there on every steering call.
CAL6_LAST = C.CAL6_WORDS - 1
M_SLOT = C.D_LIMIT_V6_MAX * GINV >> C.SLOT_SHIFT
PLAIN = [
  # the monitors
  ('self.rd(C.SET_OFF_A488, "u32") == (s - 1) * C.SET_STRIDE_A488', 1, "assist set, first table",
   (C.SET_MAX - 1) * C.SET_STRIDE_A488, LIMIT),
  ('self.rd(C.SET_OFF_A490, "u32") == (s - 1) * C.SET_STRIDE_A490', 1, "assist set, second table",
   (C.SET_MAX - 1) * C.SET_STRIDE_A490, LIMIT),
  ("coarse = m_rel - off", 1, "coarse angle", 2 * S16, LIMIT),
  ("iabs(coarse - m_abs) > C.K_MOVED16", 1, "coarse and fine angle: coarse is an s16 here", 2 * S16, LIMIT),
  ('return self.st("v53e") | self.st("v53e_hi") << 8', 1, "enable bits", U16, LIMIT),
  # the raised limit: its block, one word per call
  ('struct.unpack_from(">I", self.cal6, 4 * k)', 1, "offset", 4 * CAL6_LAST, C.CAL6_LENGTH - 4),
  ('struct.unpack_from(">i", self.cal6, 4 * k)', 1, "offset", 4 * CAL6_LAST, C.CAL6_LENGTH - 4),
  ("[self.cal6_s32(k0 + i) for i in range(C.N_SPD)]", 1, "word of ceil6", C.CAL6_W_CEIL + C.N_SPD - 1, CAL6_LAST),
  ('acc = (self.st("c6_acc") + hi_half + lo_half) & 0xFFFF', 1, "sum of halfwords", 3 * U16, LIMIT),
  ('self.set("c6_ix", ix + 1 if ok and not done else 0)', 1, "next word", CAL6_LAST, U8),
  ("and v_raw < end + (C.SEAM_OFF if hold else C.SEAM_ON)", 1, "end of the raise", U16 + C.SEAM_OFF, LIMIT),
  # the slew monitor's own envelope
  ("out, before = s * side, self.st(\"mon_slot\") * side", 1, "slot", S16, LIMIT),
  ('th = self.st("theta16") * side', 1, "angle", S16, LIMIT),
  ('vm = max(sat(self.rd(C.SPEED, "s16") - 2, 0, C.SPEED_MAX_RAW - C.SEAM_LAG), C.FAR_V_RAW)', 1, "speed", S16 + 2, LIMIT),
  ('self.cal.u16("clamp_row", vm + C.SEAM_LAG)', 1, "index into the row", V_RAW, V_RAW),
  (">= lim + max(lim >> 4, C.ENV_MIN_A) + C.TWIN_MARGIN_A", 1, "end of the envelope",
   CLAMP + (CLAMP >> 4) + C.TWIN_MARGIN_A, LIMIT),
  # the envelope
  ("lead = C.wrap32(theta_a - (y >> 4))", 1, "angle less its low-pass, any s32", THETA_A + (1 << 27), LIMIT),
  ("y, lead = C.wrap32(theta_a * 16), 0", 1, "low-pass, started anew", THETA_A * 16, LIMIT),
  ('self.set("ang_f", y + lead)', 1, "low-pass", (THETA_A + C.LEAD_X_MAX + 1) * 16 + C.LEAD_X_MAX, LIMIT),
  ("out = max(-lead if theta_a < 0 else lead, 0)", 1, "outward part", C.LEAD_X_MAX, LIMIT),
  # the change to slot units
  ('s_req = ssat(-self.mul_shr14_env(x, self.st("ginv")), C.S16_SYM)', 1, "requested slot", M_SLOT, LIMIT),
  ('m = check(abs(a) * check(b, "u32"), "u32") >> C.SLOT_SHIFT', 1, "torque x GINV", C.D_LIMIT_V6_MAX * GINV, U32),
  ('m = min(m, max(check(m * f, "u32") >> 16, slowest))', 1, "slot x gain below 1", M_SLOT * (C.Q16 - 1), U32),
  ("return -m if a < 0 else m", 1, "slot", M_SLOT, LIMIT),
  ("8 * abs(a) >= 7 * self.rd(C.STOCK_LIM, \"s16\")", 1, "at the limit? the C code has (|a| - L) x 8 + L",
   8 * (C.D_LIMIT_V6_MAX + S16) + S16, LIMIT),
  # the runaway counters
  ('e = (self.st("r_q8") >> 8) - theta_a', 1, "angle error", E_A, LIMIT),
  ("e, sp, mw, th, hand, before = -e, -sp, -mw, -th, ~hand, -before", 1, "the same with the other sign", E_A, LIMIT),
  ("reach = C.wrap32(e * min(v, 240))", 1, "error x speed; a speed below 0 wraps in the C code as here", E_A * 240, LIMIT),
  ('push = sp * self.st("g_cached")', 1, "slot x G", S16 * C.MON_G_MAX, LIMIT),
  ("push <= C.REL_S_MAX << 10", 1, "slot x G for the slow release", C.REL_S_MAX << 10, LIMIT),
  ("far += 1", 1, "FAR", S16, LIMIT),
  ("far = max(far - 1, 0)", 1, "FAR", S16 + 1, LIMIT),
  ("hand, v_min, w_min = 0, 20, 2 * wa - 113", 1, "speed threshold", 2 * U16, LIMIT),
  ("(hand > 0 and mw >= -wa)", 1, "speed threshold", U16, LIMIT),
  ("mw < (wa + 1 if at_curve else -C.TC_W)", 1, "speed threshold", U16 + 1, LIMIT),
  ("aw += 2 if mw > 5 * wa else 1", 1, "speed threshold, and AWAY + 2", 5 * U16, LIMIT),
  ('self.set("away", -C.TC_HT)', 1, "AWAY at the start", C.TC_HT, LIMIT),
  ("aw += 2 if aw < -2 else 0", 1, "AWAY", S16, LIMIT),
  ("aw = max(aw - C.TC_HD, -C.TC_HT)", 1, "AWAY", S16 + C.TC_HD, LIMIT),
  ("      aw += 1\n", 1, "AWAY", S16, LIMIT),
  ("aw = max(aw - 2, 0)", 1, "AWAY", S16 + 2, LIMIT),
  ('if far >= C.FAR_N or aw + self.st("tc_ctr") >= n:', 1, "AWAY + tc_ctr", S16 + 2 + C.TC_CTR_BOUND, LIMIT),
  ('self.set("tc_ctr", self.st("tc_ctr") - 1)', 1, "tc_ctr, from 1 on", C.TC_CTR_BOUND, LIMIT),
  ('self.set("tc_ctr", (n + 1) & 0xFFFF)', 1, "tc_n + 1", C.TC_N_MAX + 1, LIMIT),
  ("past = e if th < 0 else -e", 1, "wheel past the reference", E_A, LIMIT),
  ("warn -= 40", 1, "WARN", S16 + 40, LIMIT),
  ("warn += 3\n", 1, "WARN", S16 + 3, LIMIT),
  ("warn += 40 if abs(torque) <= 127 else 14", 1, "WARN", S16 + 40, LIMIT),
  ("warn -= 20", 1, "WARN", S16 + 20, LIMIT),
  ('self.set("rl_hi", -1)', 1, "rl_hi", 1, LIMIT),
  # the second computation. Every other step of it is wrap32, as the C code wraps
  ("left = C.WRONG_WIN + 1", 2, "ticks left", C.WRONG_WIN + 1, U8),
  ("past = sum(w * x for w, x in zip(C.WOP_FIR_W,", 1, "low-pass of the motor speed", FIR, LIMIT),
  ('e = w32(rtz(r, 8) - self.st("theta16") * C.A_PER_M16 - rtz(self.st("trim_app") * C.A_PER_M16, 8))', 1, "angle error",
   (R_Q8 >> 8) + S16 * C.A_PER_M16 + TRIM_APP * C.A_PER_M16, LIMIT),
  ("m16(w32(rate << 8)", 1, "speed of the reference", V_Q8 << 8, LIMIT),
  # stock's request in stock mode
  ("past = max(v, C.FAC_VL) - C.FAC_V0", 1, "speed", C.FAC_V1, LIMIT),
  ("past * (C.FAC_KL if past < 0 else C.FAC_K)", 1, "speed x slope", C.FAC_V1 * C.FAC_K, LIMIT),
  # the reports
  ("(C.LAYOUT_VERSION << 4) | ctr, (page << 5) | (self.st(\"id_flags\") & C.ID_BYTE1_MASK)", 1, "bytes 0 and 1",
   max(C.LAYOUT_VERSION << 4 | 15, C.PAGE_LIMIT << 5 | C.ID_BYTE1_MASK), U8),
  ("b6 |= (f & (C.V53F_SET_BAD | C.V53F_FINE_BAD)) << 1 | (f & C.V53F_LIMP) << 2", 1,
   "page MOTOR, byte 6 with bits 0-3 and 6", 0x4F | (C.V53F_SET_BAD | C.V53F_FINE_BAD) << 1 | C.V53F_LIMP << 2, U8),
  ('b6 |= (self.st("v53f") & 7) << 5', 1, "page TRIM, byte 6", 1 | 7 << 5, U8),
  ('(b6 | self.st("set_id") << 1) & 0xFF', 1, "the same with the assist set", 1 | C.SET_MAX << 1 | 7 << 5, U8),
  ("b6 | C.MEAS_PASS << 1", 1, "the same with the pass timer's code", 1 | C.MEAS_PASS << 1 | 7 << 5, U8),
  ('struct.pack(">h", ssat(rtz(self.st("trim_q16"), 8), C.TRIM_MAX >> 8))', 1, "page TRIM, the trim",
   C.TRIM_MAX >> 8, S16 - 1),
  ('self.set("tele_ix", (k + 1) & 7)', 1, "next sub-page", 8, U8),
  ('passed = (self.rd(C.TCNT_1, "u16") - self.rd(C.TICK_T0, "u16")) & 0xFFFF', 1, "pass timer", U16, LIMIT),
  ('((self.cal.u16("rate_row", v) * C.RATE_K_Q16) >> 16) + C.RATE_OFF', 1, "page LIMIT, RATE", U16 * C.RATE_K_Q16, LIMIT),
  ('((f & (C.V6F_ZONE | C.V6F_TWIN)) << 1)', 1, "page LIMIT, byte 6, bits 0-3",
   C.V6F_RAISED | 2 | (C.V6F_ZONE | C.V6F_TWIN) << 1, 15),
  ('((self.st("rel_x") & 3) << 4) | (self.rate_bit() << 6) | (self.st("rl_hi") & 0x80)', 1, "page LIMIT, byte 6, bits 4-7",
   3 << 4 | 1 << 6 | 0x80, U8),
]

# udiv24 needs a dividend below 2^24. The first two rows belong to rules between calibration words that the firmware works
# out itself, after it has checked their ranges (cross_ok).
_OUT = min(D_MAX, C.STOCK_TABLE_MAX)
MORE = [
  ("release and hand-over: dividend for udiv24", _OUT + hi("rl_release_d") - 1, C.UDIV24_MAX - 1),
  ("hand-over: stock's count + release", hi("law_stock_n") + _OUT, LIMIT),
  ("wider band of the self-check: dividend for udiv24", WIDER, C.UDIV24_MAX - 1),
]

CHECKED = re.compile(r"\b(add|sub|mul)\(")


def checked_lines(src):
  """Numbers of the lines that call add, sub or mul."""
  return {i for i, line in enumerate(src.splitlines(), 1) if CHECKED.search(line) and not line.lstrip().startswith("def ")}


def row_lines(src):
  """{line number: the rows on that line}. Raises if the piece of a row is nowhere in the source."""
  out = {}
  for row in ROWS:
    pos = src.find(row[0])
    if pos < 0:
      raise AssertionError(f"no such line: {row[0]}")
    while pos >= 0:
      out.setdefault(src.count("\n", 0, pos) + 1, []).append(row)
      pos = src.find(row[0], pos + 1)
  return out


def model_source():
  with open(os.path.join(HERE, "reference_model.py")) as f:
    return f.read()


def check(src=None):
  """(lines with checked arithmetic and no row, bounds that are too large). Raises on a row whose line is gone."""
  src = src or model_source()
  missing = sorted(checked_lines(src) - set(row_lines(src)))
  over = [(what, worst) for _, what, worst in ROWS if not 0 <= worst < LIMIT]
  over += [(what, worst) for what, worst, limit in MORE if not 0 <= worst <= limit]
  for piece, times, what, worst, limit in PLAIN:
    if src.count(piece) != times:
      raise AssertionError(f"{src.count(piece)} times in the source, not {times}: {piece}")
    if not 0 <= worst <= limit:
      over.append((what, worst))
  return missing, over


def main():
  table = [(piece, what, worst, LIMIT) for piece, what, worst in ROWS]
  table += [(piece, what, worst, limit) for piece, _, what, worst, limit in PLAIN]
  table += [("(see MORE)", what, worst, limit) for what, worst, limit in MORE]
  for piece, what, worst, limit in table:
    print(f"{worst:>12d} of {limit:<11d} {what:48.48s} {' '.join(piece.split()):.90s}")
  missing, over = check()
  print("lines without a row:", missing or "none")
  print("bounds that are too large:", over or "none")
  return 1 if missing or over else 0


if __name__ == "__main__":
  sys.exit(main())
