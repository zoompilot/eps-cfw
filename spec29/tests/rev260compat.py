"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Revision 2.6.1 (the kv target-rate feed-forward): the 2.6.0 law and calibration layout rebuilt on the 2.6.1 code, for
the replay of every 2.6.0 golden (tests/golden/rev260/) and, through rev254compat (which enters this first), every
revision before it.

  law260() -> context manager; inside it AngleRef.stage_ff is the 2.6.0 one (no kv term), the calibration layout is
  v7 (no kv_q16 / kv_sat words: consts.set_rev261_layout(False), 4128 bytes, the before-use lists without them) and
  CAL_VERSION is 7, and CAL_DEFAULT / CAL_BOUNDS / GAIN_TABLES have no kv_q16 / kv_sat. BUILD_ID stays 0x0C (2.6.1 keeps it). Every 2.6.0 golden must reproduce byte for byte inside it
  (tests/test_rev261.py), which shows 2.6.1 changed nothing but the kv term and the block layout.
"""
import contextlib

import angle_ref_mazda as A
import consts as C
from angle_ref_mazda import add, mul_shr, rtz, ssat

_BASE = {k: A.AngleRef.__dict__[k] for k in ("stage_ff",)}
ACTIVE = []


def stage_ff_260(self, v_raw):
  """spec26 (2.6.0) AngleRef.stage_ff, verbatim."""
  cal = self.cal
  r_a = rtz(self.st("r_q8"), 8)
  ff_s = mul_shr(self.interp("ks_q16", v_raw), r_a, 16)
  frac = ssat(mul_shr(self.st("v_q8"), cal.s32("ff_knee_recip_q24"), 8), C.Q16)
  ff_f = mul_shr(self.interp("kf_d", v_raw), frac, 16)
  ff = add(ff_s, ff_f)
  cap = self.ff_cap(v_raw)
  self._ff = ff if cap is None else ssat(ff, cap)
  self._kv = 0
  return self._ff


@contextlib.contextmanager
def law260():
  """Re-entrant. 2.6.0 feed-forward, v7 layout, CAL_VERSION 7. Revision 2.6.2: entered inside rev261compat.law261 (the
  IIR w_op filter on wop_f, the 2.6.1 state layout and cross rule), so every older revision keeps its filter."""
  from rev261compat import law261
  with law261():
    with _law260() as cls:
      yield cls


@contextlib.contextmanager
def _law260():
  saved = {k: A.AngleRef.__dict__[k] for k in _BASE}
  saved_c = (C.CAL_VERSION, C.REV261_LAYOUT)
  A.AngleRef.stage_ff = stage_ff_260
  ACTIVE.append(1)
  kvn = C.KV_TABLES + C.KV_SCALARS                                       # no kv fields in a v7 block
  sd, sb = dict(C.CAL_DEFAULT), dict(C.CAL_BOUNDS)                      # restored in order on exit
  for k in kvn:
    C.CAL_DEFAULT.pop(k, None)
    C.CAL_BOUNDS.pop(k, None)
  gain = C.GAIN_TABLES
  C.GAIN_TABLES = tuple(k for k in gain if k not in kvn)
  try:
    C.CAL_VERSION = 7
    C.set_rev261_layout(False)
    yield A.AngleRef
  finally:
    C.CAL_DEFAULT.clear()
    C.CAL_DEFAULT.update(sd)
    C.CAL_BOUNDS.clear()
    C.CAL_BOUNDS.update(sb)
    C.GAIN_TABLES = gain
    ACTIVE.pop()
    for k, f in saved.items():
      setattr(A.AngleRef, k, f)
    C.CAL_VERSION = saved_c[0]
    C.set_rev261_layout(saved_c[1])
