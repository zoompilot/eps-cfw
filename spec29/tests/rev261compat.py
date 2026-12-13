"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Revision 2.6.2 (control/wopf_2026-12-08): the 2.6.1 w_op filter and state layout rebuilt on the 2.6.2 code, for the
replay of every 2.6.1 golden (tests/golden/rev261/) and, through rev260compat and rev254compat (which enter this
first), every revision before it.

  law261() -> context manager; inside it AngleRef.stage_wop is the 2.6.0 / 2.6.1 one-pole IIR on the state word wop_f
  (s32 at 0x08C), wop_reset sets wop_f to 0, state_ok has the wop_f range term again, consts.STATE_FIELDS holds wop_f
  instead of wop_h0..wop_h10 and STATE_USED is 0x090, WOP_LPF_SHIFT 2 and WOP_F_BOUND 32768 exist, and the cross rule
  ffcap_le_auth has no kv term (FFCAP_KV_RULE off). BUILD_ID 0x0C and CAL_VERSION 8 are 2.6.1's own. Every 2.6.1
  golden must reproduce byte for byte inside it (tests/test_rev262.py), which shows 2.6.2 changed nothing but the
  filter, its state words and that one cross rule.
"""
import contextlib

import angle_ref_mazda as A
import consts as C
from angle_ref_mazda import add, iabs, rtz, sub

_BASE = {k: A.AngleRef.__dict__[k] for k in ("stage_wop", "wop_reset", "state_ok")}
ACTIVE = []
WOP_LPF_SHIFT = 2               # 2.6.0 / 2.6.1: one pole per 4 ms tick
WOP_F_BOUND = 32768             # 2.6.0 / 2.6.1: |wop_f| <= max |w_op|
WOP_F = (0x08C, "s32")


def stage_wop_261(self):
  """spec26 2.6.1 stage_loop's filter lines, verbatim: wop_f += rtz(w_op - wop_f, 2) with FLAG_WOP_LPF, else w_op."""
  w_op = -self.rd(C.MOTOR_W, "s16")
  wf = self.st("wop_f")
  if self.cal.s32("flags") & C.FLAG_WOP_LPF:
    wf = add(wf, rtz(sub(w_op, wf), C.WOP_LPF_SHIFT))
  else:
    wf = w_op
  self.set("wop_f", wf)
  self._wop = wf
  return wf


def wop_reset_261(self):
  """2.6.0 / 2.6.1 reset_loop: wop_f = 0 (the first steering tick starts the filter from 0)."""
  self.set("wop_f", 0)


def state_ok_261(self):
  """2.6.1 state_ok: the 2.6.2 terms plus |wop_f| <= WOP_F_BOUND."""
  return _BASE["state_ok"](self) and iabs(self.st("wop_f")) <= C.WOP_F_BOUND


@contextlib.contextmanager
def law261():
  """Re-entrant. 2.6.1 w_op filter, state layout and cross rule. Revision 2.6.3: entered inside rev262compat.law262
  (no feed-forward clamp), so every older revision keeps its law."""
  from rev262compat import law262
  with law262():
    with _law261() as cls:
      yield cls


@contextlib.contextmanager
def _law261():
  saved = {k: A.AngleRef.__dict__[k] for k in _BASE}
  saved_fields = dict(C.STATE_FIELDS)
  saved_c = (C.STATE_USED, C.FFCAP_KV_RULE, getattr(C, "WOP_LPF_SHIFT", None), getattr(C, "WOP_F_BOUND", None))
  A.AngleRef.stage_wop = stage_wop_261
  A.AngleRef.wop_reset = wop_reset_261
  A.AngleRef.state_ok = state_ok_261
  ACTIVE.append(1)
  try:
    for k in [k for k in C.STATE_FIELDS if k.startswith("wop_h")]:
      del C.STATE_FIELDS[k]
    C.STATE_FIELDS["wop_f"] = WOP_F
    C.STATE_USED = 0x090
    C.FFCAP_KV_RULE = False
    C.WOP_LPF_SHIFT, C.WOP_F_BOUND = WOP_LPF_SHIFT, WOP_F_BOUND
    yield A.AngleRef
  finally:
    ACTIVE.pop()
    for k, f in saved.items():
      setattr(A.AngleRef, k, f)
    C.STATE_FIELDS.clear()
    C.STATE_FIELDS.update(saved_fields)
    C.STATE_USED, C.FFCAP_KV_RULE = saved_c[0], saved_c[1]
    for name, v in (("WOP_LPF_SHIFT", saved_c[2]), ("WOP_F_BOUND", saved_c[3])):
      if v is None:
        delattr(C, name)
      else:
        setattr(C, name, v)
