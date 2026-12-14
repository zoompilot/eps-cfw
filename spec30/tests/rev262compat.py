"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Revision 2.6.3: the 2.6.2 feed-forward (capped part plus kv, not clamped to A(v)) rebuilt on the 2.6.3 code, for the
replay of the 2.6.2 goldens and, through rev261compat (which enters this first) and everything that enters it, every
revision before it. The calibration block, BUILD_ID and CAL_VERSION are the same in 2.6.2 and 2.6.3.

  law262() -> context manager; inside it AngleRef.ff_clamp is the identity. Every 2.6.2 golden must reproduce byte for
  byte inside it (tests/test_rev263.py), which shows 2.6.3 changed nothing but the clamp.
"""
import contextlib

import angle_ref_mazda as A

_BASE = {k: A.AngleRef.__dict__[k] for k in ("ff_clamp",)}
ACTIVE = []


def ff_clamp_262(self, ff, v_raw):
  """2.6.2 stage_ff: the capped feed-forward plus kv, not clamped again."""
  return ff


@contextlib.contextmanager
def law262():
  """Re-entrant. The 2.6.2 feed-forward. Revision 2.6.4: entered inside rev263compat.law263 (no slew monitor, the 2.6.3
  rate limits, bounds and default rl_d), so every older revision keeps its law."""
  from rev263compat import law263
  with law263():
    with _law262() as cls:
      yield cls


@contextlib.contextmanager
def _law262():
  saved = {k: A.AngleRef.__dict__[k] for k in _BASE}
  A.AngleRef.ff_clamp = ff_clamp_262
  ACTIVE.append(1)
  try:
    yield A.AngleRef
  finally:
    ACTIVE.pop()
    for k, f in saved.items():
      setattr(A.AngleRef, k, f)
