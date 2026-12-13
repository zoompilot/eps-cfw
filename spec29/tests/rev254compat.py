"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Revision 2.6.0 (trial: control/r8_trial): the 2.5.4 loop law rebuilt on the 2.6 code, for the replay of every older
golden (tests/golden/rev254/ and, through rev24compat, every revision before it).

  law254() -> context manager; inside it AngleRef.stage_loop / reset_loop / state_ok are the 2.5.4 ones (PD branch on
  flags bit 0, freeze on d_sat != d or sat_last, no error saturation, |I| <= i_max(v) only, no wop_f state and no
  wop_f range check), CAL_VERSION is 6 and BUILD_ID 0x0B. With it, every 2.5.4 golden must reproduce byte for byte
  (tests/test_rev26.py), which is the evidence that 2.6 changed nothing outside the loop law and its state word.
"""
import contextlib

import angle_ref_mazda as A
import consts as C
from angle_ref_mazda import add, iabs, mul_shr, rtz, ssat, sub

_BASE = {k: A.AngleRef.__dict__[k] for k in ("stage_loop", "reset_loop", "state_ok")}
ACTIVE = []


def stage_loop_254(self, theta_a, v_raw):
  """spec25 (2.5.4) AngleRef.stage_loop, verbatim."""
  cal = self.cal
  r, v = self.st("r_q8"), self.st("v_q8")
  e = ssat(sub(rtz(r, 8), theta_a), cal.s32("e_sat_a"))
  w_op = -self.rd(C.MOTOR_W, "s16")
  w_ff = mul_shr(mul_shr(v, cal.s32("rate_a2w_q8"), 16), self.interp("kff_q16", v_raw), 16)
  i_term = rtz(self.st("i_q16"), 16)
  if cal.s32("flags") & C.FLAG_LOOP_PD:
    d = add(add(mul_shr(self.interp("kp_pd_q16", v_raw), e, 16),
                mul_shr(self.interp("kd_pd_q16", v_raw), ssat(sub(w_ff, w_op), cal.s32("ew_sat")), 16)), i_term)
  else:
    w_ref = ssat(add(mul_shr(self.interp("kpo_q16", v_raw), e, 16), w_ff), cal.s32("w_ref_max"))
    ew = ssat(sub(w_ref, w_op), cal.s32("ew_sat"))
    d = add(mul_shr(self.interp("kpi_q16", v_raw), ew, 16), i_term)
  d = add(d, self.stage_ff(v_raw))
  self.set("d_pre", d)
  d_sat = ssat(d, self._dlim)
  if d_sat != d:
    self.set_flag(C.ID_D_SAT)
    if self._stock_binds:
      self.set_flag(C.ID_STOCK_CLIP)
    if self._auth_binds:
      self.set_flag(C.ID_AUTH_CLIP)
  taper_k = self.taper(theta_a)
  t_abs = iabs(self.rd(C.DRIVER_T, "s16"), C.S16_SYM)
  frozen = (t_abs > cal.s32("t_freeze") or self.st("g_auth") < C.Q16 or iabs(v) > cal.s32("v_freeze_q8")
            or d_sat != d or self.st("sat_last") or self.taper_freezes(taper_k, d_sat, theta_a)
            or self.st("law_latched"))
  i = self.st("i_q16")
  if not frozen:
    i = add(i, ssat(mul_shr(self.interp("ki_q16", v_raw), e, 0), cal.s32("i_step_max_q16")))
  self.set("i_q16", ssat(i, self.interp("i_max_q16", v_raw)))
  return d_sat, taper_k


def reset_loop_254(self, theta_a):
  """spec25 (2.5.4) AngleRef.reset_loop: no wop_f."""
  self.set("r_q8", A.mul(theta_a, C.Q8) if theta_a is not None else 0)
  self.set("v_q8", 0)
  self.set("i_q16", 0)
  self.set("g_auth", 0)
  self.set("gl", C.Q16)
  self.set("law_latched", 0)
  self.set("hi_ctr", 0)
  self.set("off_ctr", 0)
  self.set("sat_last", 0)
  self.set("clamp_flag", 0)


def state_ok_254(self):
  """2.5.4 has no wop_f word; under law254 it is never written, so the 2.6 check is a no-op there. Kept as the 2.6
  function: the only difference would be the wop_f term, which reads 0."""
  return _BASE["state_ok"](self)


@contextlib.contextmanager
def law254():
  """Re-entrant. 2.5.4 loop law, CAL_VERSION 6, BUILD_ID 0x0B. Revision 2.6.1: entered inside rev260compat.law260 (no
  kv term, the v7 layout), so every older revision keeps its block layout."""
  from rev260compat import law260
  with law260():
    with _law254() as cls:
      yield cls


@contextlib.contextmanager
def _law254():
  saved = {k: A.AngleRef.__dict__[k] for k in _BASE}
  saved_c = (C.CAL_VERSION, C.BUILD_ID)
  A.AngleRef.stage_loop = stage_loop_254
  A.AngleRef.reset_loop = reset_loop_254
  ACTIVE.append(1)
  try:
    C.CAL_VERSION = 6
    C.BUILD_ID = 0x0B
    yield A.AngleRef
  finally:
    ACTIVE.pop()
    for k, f in saved.items():
      setattr(A.AngleRef, k, f)
    C.CAL_VERSION, C.BUILD_ID = saved_c
