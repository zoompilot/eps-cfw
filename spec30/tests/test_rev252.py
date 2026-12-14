"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Revision 2.5.2: the cross-field calibration rules in cal_ok (red-team N1, defence in depth for a correctly sealed
block that breaks a rule validate_cal enforces), BUILD_ID 0x09, and the 2.5.1 goldens reproduced at BUILD 0x08.
"""
import json
import os

import pytest

import angle_ref_mazda as A
import cal_sources as CS
import consts as C
import lkas_model as L
import negative_controls as NC
import scenarios as S

GOLD = os.path.join(os.path.dirname(os.path.abspath(__file__)), "golden")
REV251 = os.path.join(GOLD, "rev251")


def load(fn, d=GOLD):
  return json.load(open(os.path.join(d, fn)))


def replay_doc(doc, cls=None):
  fill = bytes.fromhex(doc["init_fill"]) if doc["init_fill"] else None
  return S.replay(S.make_ref(cls, cal_overrides=doc["cal_overrides"], fill=fill), S.dec_inputs(doc["inputs"]))


def sealed(patch, base="cal_target_r5"):
  return A.Cal(S.sealed_blob(base, patch))


def test_build_id():
  assert C.BUILD_ID >= 0x09     # 0x09 at 2.5.2; 2.5.3 moved it to 0x0A (test_rev253.test_build_id)


@pytest.mark.parametrize("fn", sorted(f for f in os.listdir(REV251) if f.startswith("ticks_")))
def test_rev251_ticks_reproduced_at_build_8(fn, monkeypatch):
  """With BUILD_ID held at 0x08, 2.5.2 reproduces every 2.5.1 tick golden byte for byte: the cross-field rules refuse
  no calibration a golden uses."""
  monkeypatch.setattr(C, "BUILD_ID", 0x08)
  monkeypatch.setattr(A.AngleRef, "tx_hand_back", lambda self: False)   # revision 2.5.4 hand-back, absent before
  doc = load(fn, REV251)
  assert replay_doc(doc) == doc["expect"]


@pytest.mark.parametrize("fn", sorted(f for f in os.listdir(REV251) if f.startswith("seed_")))
def test_rev251_seed_reproduced_at_build_8(fn, monkeypatch):
  monkeypatch.setattr(C, "BUILD_ID", 0x08)
  doc = load(fn, REV251)
  assert L.replay(doc["cal"], L.dec(doc["inputs"])) == doc["expect"]


@pytest.mark.parametrize("name", sorted(CS.SOURCES))
def test_every_source_passes(name):
  cal = A.Cal(C.serialise_cal(CS.load(name)))
  assert cal.ranges_ok() and cal.cross_ok() and cal.ok()


@pytest.mark.parametrize("name", ["cal_fd_r5", "cal_target_r5"])
def test_confirmed_cals_pass(name):
  assert A.Cal(S.cal_blob(name)).ok()


@pytest.mark.parametrize("rule", C.CROSS_RULES)
def test_patch_breaks_only_its_rule(rule):
  """Each negative block is sealed, inside every single-word range, breaks its own rule first, and passes once that
  rule is dropped (so each rule is necessary on its own)."""
  cal = sealed(S.cross_patches()[rule])
  assert cal.ranges_ok()
  assert C.cross_field_fail(cal.get) == rule
  assert C.cross_field_fail(cal.get, tuple(r for r in C.CROSS_RULES if r != rule)) is None
  assert not cal.ok()


@pytest.mark.parametrize("rule", C.CROSS_RULES)
def test_golden_cal_invalid(rule):
  doc = load(f"ticks_cross_{rule}.json")
  rows = doc["expect"]
  assert len(rows) == 150
  assert {r["reason"] for r in rows} == {C.R_CAL_INVALID} and {r["slot"] for r in rows} == {0}


@pytest.mark.parametrize("rule", C.CROSS_RULES)
def test_negative_control_caught(rule):
  cls = [v for v in NC.NO_CROSS if v.__name__ == "NoCross_" + rule][0]
  doc = load(f"ticks_cross_{rule}.json")
  assert replay_doc(doc, cls) != doc["expect"]


@pytest.mark.parametrize("ed", [
  {"rl_release_d": [[0, 1]]},
  {"rl_release_d": [[0, 2]]},
  {"law_t0": [[0, 700]], "law_t1": [[0, 701]], "law_t2": [[0, 1]], "law_t3": [[0, 2]]},
  {"taper_zero_a": [[0, 475 * C.A_PER_DEG]]},     # red team: 640; 2.5.3's range refuses 640 first, so 475 > cap 470
], ids=["release_d_1", "release_d_2", "law_inverted", "taper_above_cap"])
def test_red_team_n1_blocks_refused(ed):
  """The red team's N1 blocks (rt_exp.crossfield, as sealed edits of cal_target_r5) that break a cross-field rule."""
  cal = sealed(ed)
  assert cal.ranges_ok() and not cal.cross_ok() and not cal.ok()


def test_640_is_in_bounds():
  """cap_a = lock_a = taper_zero_a = 640 deg and law_hi = law_t3 = 768 are inside validate_cal's own single-field
  bounds and break no cross-field rule: validate_cal accepts them too, so the cave accepting them is consistent.
  Revision 2.5.3 narrowed the lock-zone bounds: the 640 case is now refused by both, which this still checks."""
  for ed in ({"cap_a": 640 * C.A_PER_DEG, "lock_a": 640 * C.A_PER_DEG, "taper_zero_a": 640 * C.A_PER_DEG},
             {"law_hi": 768, "law_t3": 768, "law_t2": 767}):
    o, t = CS.overrides("cal_target_r5")
    cal = C.cal_values(dict(o, **ed), tags=t)
    try:
      C.validate_cal(cal)
      ok = True
    except ValueError:
      ok = False
    blob = S.sealed_blob("cal_target_r5", {k: [[0, v]] for k, v in ed.items()})
    assert A.Cal(blob).ok() == ok


def test_release_rule_conservative():
  """The cave's release bound (one ramp term at min(d_max, stock max)) is never below the exact per-G bound and equals
  it on every calibration source."""
  for name in CS.SOURCES:
    cal = CS.load(name)
    get = C.cal_getter(cal)
    x = (min(get("d_max"), C.STOCK_TABLE_MAX) * get("global_scale_q16")) >> 16
    cave = C.release_ticks_cave(x, get("rl_release_d"), get("law_dn_q16"), get("law_latch_n"))
    assert cave == C.release_bound_ticks(cal) <= C.RELEASE_BOUND_TICKS


def test_validate_cal_runs_cross_rules():
  o, t = CS.overrides("cal_target_r5")
  cal = C.cal_values(dict(o, rl_release_d=2), tags=t)
  with pytest.raises(ValueError):
    C.validate_cal(cal)
