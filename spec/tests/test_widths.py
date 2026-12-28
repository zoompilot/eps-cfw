"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Arithmetic that has to fit: width_proof.py, and the divisions without the CPU's divide.
"""
import collections
import sys

import numpy as np
import pytest

import width_proof as W
from helpers import A, C, STEER, Model, random_drive, seeds


def test_the_width_proof_is_complete(capsys):
  assert W.check() == ([], [])
  assert W.main() == 0 and "lines without a row: none" in capsys.readouterr().out


def test_the_width_proof_notices_a_change():
  """A new line with checked arithmetic, a line that has gone, and one that occurs once more."""
  src = W.model_source()
  assert W.check(src + "\nx = add(1, 2)\n")[0] == [len(src.splitlines()) + 2]
  for piece in (W.ROWS[0][0], W.PLAIN[0][0]):
    with pytest.raises(AssertionError):
      W.check(src.replace(piece, ""))
  with pytest.raises(AssertionError):
    W.check(src + "\n" + W.PLAIN[0][0])


class NoSum(Model):
  """The rolling sum finds nothing, so a word damaged inside its range stays."""

  def scrub_sum(self):
    pass


def damage(rng, blob):
  """Put about a third of the calibration's words, one kind at a time, somewhere in their range or at an end of it."""
  for name, count, lo, top in C.fw_range_table():
    if rng.random() > 0.3 or name in ("g_min", "g_max", "tc_n", "stale_ticks", "rej_max", "mm_ticks"):   # or it all stops
      continue
    lo, top = 0 if lo is None else lo, W.hi(name) if top is None else top
    off, kind, _ = C.CAL_OFFSETS[name]
    for k in range(count):
      n = A.SIZE[kind]
      blob[off + n * k:off + n * (k + 1)] = rng.choice((lo, top, rng.randint(lo, top))).to_bytes(n, "big")


def test_no_line_exceeds_its_bound(monkeypatch):
  """The largest value each line works out, on random drives with wild inputs and a calibration that is damaged while the
  controller steers. The model itself raises if a value does not fit 32 bits."""
  seen = collections.Counter()

  def noting(f):
    def g(a, b, kind="s32"):
      x = f(a, b, kind)
      if kind == "s32":                 # the rows of 64-bit products are about their factors
        line = sys._getframe(1).f_lineno
        seen[line] = max(seen[line], abs(x))
      return x
    return g

  for name in ("add", "sub", "mul"):
    monkeypatch.setattr(A, name, noting(getattr(A, name)))
  steered = 0
  for rng in seeds(150, base=0x31D7):
    ref = NoSum("R-S1")
    at = rng.randint(50, 80)
    for t, inp in enumerate(random_drive(rng, 250, gaps=False)):
      if t == at:
        damage(rng, ref.cal.blob)
      if t > at and rng.random() < 0.1:
        inp[rng.choice(("motor_w", "drv_raw"))] = rng.choice((-32768, 32767, rng.randint(-32768, 32767)))
      if t > at and rng.random() < 0.002:
        inp["m_rel"] = rng.choice((-32768, 32767))
      steered += ref.tick(inp)["reason"] == STEER and t > at
  rows = W.row_lines(W.model_source())
  assert steered > 2000
  assert [rows[line][0][0] for line in set(rows) - set(seen)] == ['p = mul(ginv, g, "s64")']
  for line, worst in seen.items():
    assert worst <= max(bound for _, _, bound in rows[line]), (line, worst, rows[line][0][0])


def test_the_division_by_358():
  """udiv24_v6 multiplies by 2^32 / 358, rounded up, instead of dividing. That is exact for every number below 2^24, far
  above the largest one track_check divides. With the factor one lower it is not."""
  assert max(C.TC_BAND_A) * C.UDIV_D == 1145600 < 1 << 24
  wrong = 0
  for lo in range(0, 1 << 24, 1 << 21):
    n = np.arange(lo, lo + (1 << 21), dtype=np.uint64)
    assert np.array_equal(n * np.uint64(C.UDIV_M) >> np.uint64(32), n // np.uint64(358))
    wrong += int(np.count_nonzero(n * np.uint64(C.UDIV_M - 1) >> np.uint64(32) != n // np.uint64(358)))
  assert wrong > 0 and A.udiv24(1145600, 358) == 3200
