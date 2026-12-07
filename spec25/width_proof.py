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
  v_q8        |.| <= RATE_CAP_Q8 *
  i_q16       |.| <= interp(i_max) *
  g_auth, gl  0 .. Q16 *
  ginv        <= 2^24 / g_min after g_ok (the floor identity is re-checked every call, 64-bit)
  slot_consumed / slot_entry: s16 (stock-written or ssat'd; fade_entry only scales toward 0) *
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
THETA_A = THETA16 * C.A_PER_M16
R_Q8 = THETA_A * C.Q8
V_Q8 = C.RATE_CAP_Q8
I_MAX = 3 * (D_MAX << 16)            # interp of a corrupted-but-in-range table: <= 3 x the word bound


def interp_max(word_hi):
  """|interp| <= |y0| + |y1 - y0| (fraction <= Q16) <= 3 x the word bound."""
  return 3 * word_hi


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
  ('self.set("ref_m16", sub(m_rel, m_abs))', "reference", 2 * S16),
  ('theta16 = -sub(m_rel, self.st("ref_m16"))', "theta16", THETA16),
  ("elif iabs(sub(theta16, sas)) > self.mm_tol()", "mismatch", THETA16 + S16),
  ("return mul(theta16, C.A_PER_M16)", "theta in A", THETA_A),
  ('return add(add(cal.s32("mm_tol16"), rtz(mul(cal.s32("mm_kw_q16"), w), 16)), rtz(mul(cal.s32("mm_kt_q16"), t), 16))',
   "mismatch tolerance", max(hi("mm_kw_q16") * S16, hi("mm_kt_q16") * S16)),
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
  ('d = add(add(mul_shr(self.interp("kp_pd_q16", v_raw), e, 16),', "PD sum",
   (interp_max(hi("kp_pd_q16")) * hi("e_sat_a") >> 16) + (interp_max(hi("kd_pd_q16")) * hi("ew_sat") >> 16)
   + (I_MAX >> 16)),
  ('mul_shr(self.interp("kd_pd_q16", v_raw), ssat(sub(w_ff, w_op), cal.s32("ew_sat")), 16)), i_term)', "PD rate error",
   (V_Q8 * hi("rate_a2w_q8") >> 16) * interp_max(hi("kff_q16")) // (1 << 16) + S16
   + (interp_max(hi("kd_pd_q16")) * hi("ew_sat") >> 16) + (I_MAX >> 16)),
  ('w_ref = ssat(add(mul_shr(self.interp("kpo_q16", v_raw), e, 16), w_ff), cal.s32("w_ref_max"))', "outer loop",
   (interp_max(hi("kpo_q16")) * hi("e_sat_a") >> 16) + ((V_Q8 * hi("rate_a2w_q8") >> 16) * interp_max(hi("kff_q16"))
                                                        >> 16)),
  ('ew = ssat(sub(w_ref, w_op), cal.s32("ew_sat"))', "rate error", hi("w_ref_max") + S16),
  ('d = add(mul_shr(self.interp("kpi_q16", v_raw), ew, 16), i_term)', "inner loop",
   (interp_max(hi("kpi_q16")) * hi("ew_sat") >> 16) + (I_MAX >> 16)),
  ("d = add(d, self.stage_ff(v_raw))", "D + FF",
   (interp_max(hi("kp_pd_q16")) * hi("e_sat_a") >> 16) + (interp_max(hi("kd_pd_q16")) * hi("ew_sat") >> 16)
   + (I_MAX >> 16) + (interp_max(hi("ks_q16")) * THETA_A >> 16) + 3 * D_MAX),
  ('i = add(i, ssat(mul_shr(self.interp("ki_q16", v_raw), e, 0), cal.s32("i_step_max_q16")))', "integrator",
   I_MAX + hi("i_step_max_q16")),
  ("ff = add(ff_s, ff_f)", "FF sum", (interp_max(hi("ks_q16")) * THETA_A >> 16) + 3 * D_MAX),
  ('self.set("g_auth", min(C.Q16, add(self.st("g_auth"), self.cal.s32("auth_step_q16"))))', "authority ramp",
   C.Q16 + hi("auth_step_q16")),
  ('return max(sh, sub(C.Q16, mul_shr(sub(t, t0), cal.s32("law_s01_q16"), 16)))', "law segment 1",
   C.Q16 + (S16 * hi("law_s01_q16") >> 16)),
  ('return max(fl, sub(sh, mul_shr(sub(t, t2), cal.s32("law_s23_q16"), 16)))', "law segment 2",
   C.Q16 + (S16 * hi("law_s23_q16") >> 16)),
  ('self.set("r_q8", mul(theta_a, C.Q8))\n      self.set("v_q8", 0)', "latched pin", R_Q8),
  ('gl = max(gt, sub(gl, cal.s32("law_dn_q16")))', "law down", C.Q16 + hi("law_dn_q16")),
  ('gl = min(gt, add(gl, cal.s32("law_up_q16")))', "law up", C.Q16 + hi("law_up_q16")),
  ('drv = sat(rtz(mul(-self.rd(C.DRIVER_T, "s16"), 10), 8), -127, 127)', "telemetry torque", S16 * 10),
  ("return sat(s_req, sub(s_prev, rl), add(s_prev, rl))", "rate limit",
   S16 + max(1, hi("rl_d") * GINV >> C.SLOT_SHIFT)),
]

CHECKED = re.compile(r"\b(add|sub|mul)\(")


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
  over = [(what, b) for _, what, b in SITES if not b < LIMIT]
  return missing, over


def main():
  for _, what, b in SITES:
    print(f"{what:40s} {b:>14d}  {b / LIMIT:8.4f} of 2^31")
  missing, over = check()
  print("lines without a row:", missing or "none")
  print("rows at or above 2^31:", over or "none")
  return 1 if missing or over else 0


if __name__ == "__main__":
  sys.exit(main())
