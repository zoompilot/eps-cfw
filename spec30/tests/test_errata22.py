"""Revision 2.2 errata (ERRATA.md) from the firmware re-proof: text and negative-control changes only. consts.py and
angle_ref_mazda.py are the proven files and are not changed; these tests pin the numbers ERRATA.md quotes."""
import json
import math
import os

import pytest

import negative_controls as NC
import rev22compat as R22
from scenarios import A, C
import scenarios as S

GOLD = os.path.join(os.path.dirname(__file__), "golden", "rev22")     # spec23: the 2.2 vectors are kept here


@pytest.fixture(autouse=True)
def _as_rev22(monkeypatch):
  """spec23: this file tests revision 2.2 as rebuilt by rev22compat with every 2.3 change off, against the 2.2
  vectors (the negative-control detectors read them too)."""
  monkeypatch.setattr(NC, "GOLD", GOLD)
  with R22.compat(()):
    yield


# ---- E2: ShaperHardStop uses the 2.2 rate saturation ------------------------------------------------------------------
def max_rate_excess(cls, fn="ticks_override_release.json"):
  """Largest |v| - min(rate_max, rate_row[v]) over the vector (Q8), and how many ticks the row bound."""
  doc = json.load(open(os.path.join(GOLD, fn)))
  ref = S.make_ref(cls, cal_overrides=doc["cal_overrides"])
  worst, binds = -1 << 30, 0
  for inp in S.dec_inputs(doc["inputs"]):
    ref.tick(dict(inp))
    rate = getattr(ref, "_rate", None)
    if rate is None:
      continue
    worst = max(worst, abs(ref.st("v_q8")) - rate)
    binds += abs(ref.st("v_q8")) == rate and rate < ref.cal.s32("shaper_rate_max_q8")
  return worst, binds


class ShaperHardStop21(NC.ShaperHardStop):
  """The class as it was in 2.2 before erratum E2: saturates to rate_max only."""

  def stage_shaper(self, c_a):
    rate = self._rate
    self._rate = self.cal.s32("shaper_rate_max_q8")
    try:
      super().stage_shaper(c_a)
    finally:
      self._rate = rate


def test_shaper_hard_stop_class_keeps_the_rate_row():
  """override_release binds the rate row (25.6 deg/s at 30 m/s): the class now stays inside it like the spec, so its
  difference from the spec is only the revision 1 edge. Before E2 it ran past the row (the firmware's 354/45 ticks)."""
  worst, binds = max_rate_excess(NC.ShaperHardStop)
  assert worst <= 0 and binds > 0
  spec_worst, _ = max_rate_excess(A.AngleRef)
  assert spec_worst <= 0
  old_worst, _ = max_rate_excess(ShaperHardStop21)
  assert old_worst > 0


def test_shaper_hard_stop_still_caught():
  assert NC.detect_golden(NC.ShaperHardStop)


# ---- E1: the EPS and panda read the same 0x202 field -------------------------------------------------------------------
def same_message_allowance_kph():
  """No source offset: the conversion and panda's 6-sample minimum against the EPS up-slew are what remain."""
  return C.PANDA_VMIN_AGE_S * C.SPEED_SLEW_UP_KPH_S + C.SPEED_CONV_KPH


def test_same_message_margin():
  a = same_message_allowance_kph()
  assert a == pytest.approx(1.11, abs=0.01)
  assert math.ceil(a / 0.5) == 3
  assert C.CLAMP_SPEED_MARGIN_RAW == 7                 # unchanged in 2.2; ERRATA E1 recommends 4 for the next revision
  assert 2.27 - 2.0 < a                                  # the reviewer's worst fuzz case less its 2 km/h injected bias


# ---- E4: held speed after 0x202 loss -----------------------------------------------------------------------------------
def alat(angle_deg, v):
  """Steady lateral acceleration of a road-wheel angle at v, the vehicle model panda and the rows use."""
  return v * v * math.radians(angle_deg) / C.STEER_RATIO / (C.WHEELBASE * (1 - C.SLIP_FACTOR * v * v))


@pytest.mark.parametrize("v_held, dv, alat_held, alat_true", [
  (10, 4.0, 5.46, 10.13), (20, 4.0, 4.28, 5.67), (30, 2.0, 3.98, 4.31), (10, 0.64, 5.46, 6.14),
])
def test_held_speed_worst_case(v_held, dv, alat_held, alat_true):
  """The clamp row at the held EPS speed, reached at the true speed v_held + dv (ERRATA E4 table)."""
  clamp, _ = C.gen_clamp_and_jump()
  deg = clamp[int(v_held * 7.2)] / 10
  assert alat(deg, v_held) == pytest.approx(alat_held, abs=0.01)
  assert alat(deg, v_held + dv) == pytest.approx(alat_true, abs=0.01)


def test_held_speed_rows_match_panda_at_the_held_speed():
  """While both hold the last 0x202 sample, the EPS rows are never tighter than panda's at that sample."""
  clamp, jump = C.gen_clamp_and_jump()
  rate = C.gen_rate_row()
  for v in (3, 5, 10, 15, 20, 25, 30, 35, 40):
    a, d = C.panda_angle_limits(v)
    r = int(v * 7.2)
    assert clamp[r] >= min(a, C.CAP_DEG * 10)
    assert rate[r] >= min(C.rate_q8_of_delta(d), C.RATE_CAP_Q8)
