"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Revision 2.6.0 (trial: control/r8_trial; R8 of control/rev7_verify/final/REPORT.md section 4): the loop law, its state
word wop_f, CAL_VERSION 7 and BUILD_ID 0x0C. The 2.5.4 goldens (tests/golden/rev254/) reproduce under
rev254compat.law254, so nothing outside the loop law changed; the R8 properties (tests/r8_props.py) hold on every
steering tick of random steering-heavy runs on six calibrations; the cross-version calibration refusals hold.
"""
import json
import os
import random

import pytest

import angle_ref_mazda as A
import cal_sources as CS
import consts as C
import lkas_model as L
import r8_props as P
import rev254compat as R254
import scenarios as S
from helpers import Rig

GOLD = os.path.join(os.path.dirname(os.path.abspath(__file__)), "golden")
REV254 = os.path.join(GOLD, "rev254")


def load(fn, d=GOLD):
  return json.load(open(os.path.join(d, fn)))


def replay_doc(doc, cls=None):
  fill = bytes.fromhex(doc["init_fill"]) if doc["init_fill"] else None
  return S.replay(S.make_ref(cls, cal_overrides=doc["cal_overrides"], fill=fill), S.dec_inputs(doc["inputs"]))


def test_ids():
  assert C.BUILD_ID == 0x0C and C.CAL_VERSION == 7 and C.STATE_USED == 0x090
  assert C.STATE_FIELDS["wop_f"] == (0x08C, "s32") and C.FLAG_WOP_LPF == 0x1 and C.E_INT_SAT == 160
  assert C.WOP_LPF_SHIFT == 2 and C.WOP_F_BOUND == 32768


# ---- 2.5.4 goldens under law254 -------------------------------------------------------------------------------------
@pytest.mark.parametrize("fn", sorted(f for f in os.listdir(REV254) if f.startswith("ticks_")))
def test_rev254_ticks_reproduced_under_law254(fn):
  doc = load(fn, REV254)
  with R254.law254():
    assert replay_doc(doc) == doc["expect"]


@pytest.mark.parametrize("fn", sorted(f for f in os.listdir(REV254) if f.startswith("seed_")))
def test_rev254_seed_reproduced_under_law254(fn):
  doc = load(fn, REV254)
  with R254.law254():
    assert L.replay(doc["cal"], L.dec(doc["inputs"])) == doc["expect"]


def _strip_ident(rows):
  """Every row with the IDENT page's BUILD byte and CAL_ID removed (they differ by construction)."""
  out = []
  for r in rows:
    r = dict(r)
    if "tx_6b3" in r:
      b = bytes.fromhex(r["tx_6b3"])
      if b[1] >> 5 == C.PAGE_IDENT:
        r["tx_6b3"] = "ident"
    out.append(r)
  return out


def test_attribution_against_254():
  """Under the 2.6 code, a 2.5.4 golden changes only on runs that steer (the loop law), never on a run that has no
  STEERING tick; the goldens that do not steer are equal except IDENT (BUILD 0x0C, CAL_ID of a version 7 block)."""
  changed, same = [], []
  for fn in sorted(f for f in os.listdir(REV254) if f.startswith("ticks_")):
    doc = load(fn, REV254)
    got = _strip_ident(replay_doc(doc))
    exp = _strip_ident(doc["expect"])
    steers = any(r.get("reason") == C.R_STEERING for r in doc["expect"])
    if got != exp:
      assert steers, fn
      first = next(i for i, (a, b) in enumerate(zip(got, exp)) if a != b)
      first_steer = next(i for i, r in enumerate(doc["expect"]) if r.get("reason") == C.R_STEERING)
      assert first >= first_steer, (fn, first, first_steer)
      changed.append(fn)
    else:
      same.append(fn)
  assert changed and same


# ---- R8 properties ----------------------------------------------------------------------------------------------------
@pytest.mark.parametrize("cal", sorted(P.R8_CALS))
@pytest.mark.parametrize("seed", range(4))
def test_r8_properties(cal, seed):
  n = P.run_props(A.AngleRef, cal, random.Random(0x2600 + 97 * seed), 2500)
  assert n > 100


def test_wop_history_any_value():
  """Revision 2.6.2 (R7 restated): every s16 is a valid history word, no STATE_FAULT (2.6.0-2.6.1: wop_f range term)."""
  assert P.check_wop_any_value(A.AngleRef)


@pytest.mark.parametrize("seed", range(6))
def test_odd_symmetry_with_filter(seed):
  """test_properties' mirror test on cal_target_r8 (filter on, kd 10): the slot mirrors exactly."""
  rng = random.Random(0x26E0 + seed)
  blob = S.cal_blob("cal_target_r8")
  a, b = Rig(cal_blob=blob, speed_raw=140), Rig(cal_blob=blob, speed_raw=140)
  for r in (a, b):
    r.latch_ref()
    r.standby(0)
  tgt = 0
  for t in range(400):
    tgt = max(-600, min(600, tgt + rng.randint(-5, 5)))
    m = rng.randint(-800, 800)
    w = rng.randint(-3000, 3000)
    d = rng.choice([0, rng.randint(-700, 700)])
    oa = a.drive(tgt, m_rel=m, sas16=-m, motor_w=w, drv_raw=d)
    ob = b.drive(-tgt, m_rel=-m, sas16=m, motor_w=-w, drv_raw=-d)
    assert oa["slot"] == -ob["slot"] and oa["reason"] == ob["reason"], t
    assert P.hist(a.ref) == [-x for x in P.hist(b.ref)] and a.st("i_q16") == -b.st("i_q16"), t   # 2.6.2: history


def test_floor_filter_breaks_odd_symmetry():
  """Why the step is rtz: R8's floor shift leaves a steady w_op of +5 at +5 - 3 = 2 .. 5 and -5 at -8 .. -5."""
  up = dn = 0
  for _ in range(40):
    up += (5 - up) >> 2
    dn += (-5 - dn) >> 2
  assert (up, dn) == (2, -5)
  up = dn = 0
  for _ in range(40):
    up += A.rtz(5 - up, 2)
    dn += A.rtz(-5 - dn, 2)
  assert (up, dn) == (2, -2)


# ---- calibration rules -------------------------------------------------------------------------------------------------
@pytest.mark.parametrize("flags", [0x4, 0x8, 0x5, 0x7, 0x80, 0x10000, 0x40000000, 0x7FFFFFFF])
def test_validate_rejects_other_flag_bits(flags):
  with pytest.raises(ValueError):
    C.validate_cal(C.cal_values({"flags": flags}))


@pytest.mark.parametrize("flags", [0, 1, 2, 3])
def test_validate_accepts_known_flags(flags):
  C.validate_cal(C.cal_values({"flags": flags}))


def test_r8_and_fb0_cals_valid_and_tagged_pending():
  for name, n_pending in (("cal_target_r8", 17), ("cal_target_fb0", 7)):
    cal = CS.load(name)
    C.validate_cal(cal)
    assert len(C.pending_owner(cal)) == n_pending
    with pytest.raises(ValueError):
      C.serialise_cal(cal, for_car=True)


def test_r8_cal_is_the_report_table():
  o, _ = CS.overrides("cal_target_r8")
  r5, _ = CS.overrides("cal_target_r5")
  diff = {k for k in o if o[k] != r5.get(k)}
  assert diff == set(CS.R8_DELTA) - {"law_floor_q16"}       # r5's law_floor_q16 is already 0
  assert o["i_max_q16"] == [112984064, 112984064, 90374144, 56492032, 56492032, 56492032]
  assert o["kp_pd_q16"] == r5["kp_pd_q16"] and o["kd_pd_q16"] == r5["kd_pd_q16"]


def test_cross_version_refusal():
  """A version 6 block (2.5.x) is CAL_INVALID on 2.6, and a version 7 block is CAL_INVALID on the 2.5.4 law: a cal-only
  reflash can never run 2.6 gains through 2.5.4's PD branch (flags bit 0) or the reverse."""
  with R254.law254():
    v6 = C.serialise_cal(CS.load("cal_target_r8"))       # serialised as version 6
  v7 = C.serialise_cal(CS.load("cal_target_r8"))
  assert v6 != v7
  r = Rig(cal_blob=v6, speed_raw=140)
  for _ in range(30):
    r.tick()
  r.standby(0)
  for _ in range(60):
    o = r.drive(0)
  assert r.st("cal_state") == 2 and o["reason"] == C.R_CAL_INVALID and o["slot"] == 0
  with R254.law254():
    r = Rig(cal_blob=v7, speed_raw=140)
    for _ in range(30):
      r.tick()
    r.standby(0)
    for _ in range(60):
      o = r.drive(0)
    assert r.st("cal_state") == 2 and o["reason"] == C.R_CAL_INVALID and o["slot"] == 0


def test_engage_while_moving_transient_is_bounded():
  """Judgement record (not a rule). 2.6.0-2.6.1: wop_f started at 0 on the first steering tick, so with the wheel
  turning at engage the loop saw less motion for a few ticks. Revision 2.6.2 primes the history with the reset call's
  read (spec_review_261 finding 4); against a history zeroed instead (the 2.6.1 behaviour on the FIR) the slot of an
  engage at a 100 deg/s turn differs by at most a few slot units over the first 20 ticks: the authority ramp scales it."""
  def run(seed):
    class Seeded(A.AngleRef):
      def wop_reset(self):
        super().wop_reset()
        if not seed:
          for k in range(C.WOP_NH):
            self.set(f"wop_h{k}", 0)
    r = Rig(Seeded, cal_blob=S.cal_blob("cal_target_r8"), speed_raw=140)
    r.latch_ref()
    r.standby(0)
    w = round(100 / 0.1245)
    return [r.drive(0, motor_w=w)["slot"] for _ in range(20)]
  a, b = run(False), run(True)
  assert max(abs(x - y) for x, y in zip(a, b)) <= 64


def test_r8f_and_fb0_1205():
  """R8f (control/rev7_verify/final/REPORT_R8Y.md section 3) and FB0 with w_ref_max 1205: valid, pending, as tabled."""
  o, _ = CS.overrides("cal_target_r8f")
  r8, _ = CS.overrides("cal_target_r8")
  diff = {k for k in o if o[k] != r8.get(k)}
  assert diff == {"kpi_q16", "kpo_q16", "ki_q16", "ks_q16", "kf_d", "w_ref_max"}
  assert o["kpi_q16"] == [11306, 11306, 56530, 113060, 113060, 113060]
  assert o["kpo_q16"] == [171080, 177660, 42112, 29610, 38164, 49350]
  assert o["ki_q16"] == [114, 73, 177, 57, 227, 68]
  assert o["ks_q16"] == [15324, 18729, 24688, 30080, 27242, 37457]
  assert o["kf_d"] == [14, 14, 55, 111, 111, 95] and o["w_ref_max"] == 1205
  f, _ = CS.overrides("cal_target_fb0_1205")
  f0, _ = CS.overrides("cal_target_fb0")
  assert {k for k in f if f[k] != f0.get(k)} == {"w_ref_max"} and f["w_ref_max"] == 1205
  for name in ("cal_target_r8f", "cal_target_fb0_1205"):
    cal = CS.load(name)
    C.validate_cal(cal)
    assert C.pending_owner(cal)
    with pytest.raises(ValueError):
      C.serialise_cal(cal, for_car=True)
