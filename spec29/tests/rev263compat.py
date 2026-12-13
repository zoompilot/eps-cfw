"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Revision 2.6.4 phase 1: the 2.6.3 law rebuilt on the 2.6.4 code, for the replay of the 2.6.3 goldens and, through
rev262compat (which enters this first) and everything that enters it, every revision before it.

  law263() -> context manager; inside it the slew monitor allows every value (slew_ok is always true) and writes no
  state word (mon_slot / mon_cmp stay as the block holds them, so the state block is 2.6.3's byte for byte), g_ok uses
  the calibration's rl_d and rl_release_d as they are (no code cap), CAL_BOUNDS is 2.6.3's (rl_d 1..16,
  rl_release_d 0..64, kpo_q16 and kpi_q16 from 0) and the default calibration's rl_d is 2.6.3's 8. BUILD_ID 0x0C and
  CAL_VERSION 8 are the same. Every 2.6.3 golden must reproduce byte for byte inside it (tests/test_rev264.py).
"""
import contextlib

import angle_ref_mazda as A
import consts as C

_BASE = {k: A.AngleRef.__dict__[k] for k in ("slew_ok", "set")}
ACTIVE = []
BOUNDS_263 = {"rl_d": (1, 16, "2 x the largest candidate (8); [owner] 5 first drive"),
              "rl_release_d": (0, 64, "release bound rule above"),
              "kpo_q16": (0, 16 * C.Q16, "2.9 x the largest used (5.65)"),
              "kpi_q16": (0, 4 * C.Q16, "the HOT test calibration's 4.0 (saturates the loop); 28 x the largest proposal "
                                       "(0.14)")}
RL_DEFAULT_263 = 8
NO_CAP = 1 << 30


def slew_ok_263(self, s, g=0):
  """2.6.3 had no slew monitor."""
  return True


def set_263(self, name, val):
  """2.6.3 had no mon_slot / mon_cmp: their writes are dropped (0x086 / 0x088 were free)."""
  if name in ("mon_slot", "mon_cmp"):
    return
  _BASE["set"](self, name, val)


@contextlib.contextmanager
def law263():
  """Re-entrant. The 2.6.3 rate limits, bounds and default rl_d, and no slew monitor."""
  saved = {k: A.AngleRef.__dict__[k] for k in _BASE}
  saved_c = (C.RL_D_MAX, C.RL_RELEASE_D_MAX, C.CAL_DEFAULT["rl_d"], {k: C.CAL_BOUNDS[k] for k in BOUNDS_263})
  A.AngleRef.slew_ok = slew_ok_263
  A.AngleRef.set = set_263
  C.RL_D_MAX = C.RL_RELEASE_D_MAX = NO_CAP
  C.CAL_DEFAULT["rl_d"] = (RL_DEFAULT_263, C.PLACEHOLDER)
  C.CAL_BOUNDS.update(BOUNDS_263)
  A.Cal._BOUNDS = None
  ACTIVE.append(1)
  try:
    yield A.AngleRef
  finally:
    ACTIVE.pop()
    for k, f in saved.items():
      setattr(A.AngleRef, k, f)
    C.RL_D_MAX, C.RL_RELEASE_D_MAX, C.CAL_DEFAULT["rl_d"], b = saved_c
    C.CAL_BOUNDS.update(b)
    A.Cal._BOUNDS = None
