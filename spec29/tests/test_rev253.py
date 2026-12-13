"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Revision 2.5.3: lock_a <= 490 deg, cap_a and taper_zero_a <= 480 deg in the calibration bounds and so in the cave's
range table (owner decision 2026-12-06, measured stop 486-489 deg), BUILD_ID 0x0A, and the 2.5.2 goldens reproduced at
BUILD 0x09.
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
REV252 = os.path.join(GOLD, "rev252")


def load(fn, d=GOLD):
  return json.load(open(os.path.join(d, fn)))


def replay_doc(doc, cls=None):
  fill = bytes.fromhex(doc["init_fill"]) if doc["init_fill"] else None
  return S.replay(S.make_ref(cls, cal_overrides=doc["cal_overrides"], fill=fill), S.dec_inputs(doc["inputs"]))


def test_build_id():
  assert C.BUILD_ID >= 0x0A     # 0x0A at 2.5.3; 2.5.4 moved it to 0x0B (test_rev254.test_build_id)


def test_bounds():
  assert C.CAL_BOUNDS["lock_a"][1] == 490 * C.A_PER_DEG
  assert C.CAL_BOUNDS["cap_a"][1] == C.CAL_BOUNDS["taper_zero_a"][1] == 480 * C.A_PER_DEG
  rows = {r[0]: r for r in C.fw_range_table()}
  assert rows["lock_a"][3] == 490 * C.A_PER_DEG and rows["cap_a"][3] == rows["taper_zero_a"][3] == 480 * C.A_PER_DEG


@pytest.mark.parametrize("fn", sorted(f for f in os.listdir(REV252) if f.startswith("ticks_")))
def test_rev252_ticks_reproduced_at_build_9(fn, monkeypatch):
  monkeypatch.setattr(C, "BUILD_ID", 0x09)
  monkeypatch.setattr(A.AngleRef, "tx_hand_back", lambda self: False)   # revision 2.5.4 hand-back, absent before
  doc = load(fn, REV252)
  assert replay_doc(doc) == doc["expect"]


@pytest.mark.parametrize("fn", sorted(f for f in os.listdir(REV252) if f.startswith("seed_")))
def test_rev252_seed_reproduced_at_build_9(fn, monkeypatch):
  monkeypatch.setattr(C, "BUILD_ID", 0x09)
  doc = load(fn, REV252)
  assert L.replay(doc["cal"], L.dec(doc["inputs"])) == doc["expect"]


@pytest.mark.parametrize("name", sorted(CS.SOURCES))
def test_every_source_passes(name):
  assert A.Cal(C.serialise_cal(CS.load(name))).ok()


@pytest.mark.parametrize("name", ["cal_fd_r5", "cal_target_r5"])
def test_confirmed_cals_pass(name):
  assert A.Cal(S.cal_blob(name)).ok()


@pytest.mark.parametrize("name", sorted(S.bound_patches()))
def test_bound_golden_cal_invalid(name):
  rows = load(f"ticks_{name}.json")["expect"]
  assert len(rows) == 150 and {r["reason"] for r in rows} == {C.R_CAL_INVALID} and {r["slot"] for r in rows} == {0}
  cal = A.Cal(S.sealed_blob("cal_target_r5", S.bound_patches()[name]))
  assert not cal.ranges_ok() and cal.cross_ok()          # refused by the range table alone


@pytest.mark.parametrize("name", sorted(S.bound_patches()))
def test_validate_cal_refuses(name):
  o, t = CS.overrides("cal_target_r5")
  ed = {k: v[0][1] for k, v in S.bound_patches()[name].items()}
  with pytest.raises(ValueError):
    C.validate_cal(C.cal_values(dict(o, **ed), tags=t))


def test_edges_accepted():
  """lock 490, cap 480, taper 480 deg: inside every bound and rule."""
  d = C.A_PER_DEG
  assert A.Cal(S.sealed_blob("cal_target_r5", {"lock_a": [[0, 490 * d]], "cap_a": [[0, 480 * d]],
                                               "taper_zero_a": [[0, 480 * d]]})).ok()


@pytest.mark.parametrize("cls", NC.OLD_BOUNDS, ids=lambda c: c.__name__)
def test_old_bounds_control_caught(cls):
  hit = [n for n in S.bound_patches() if replay_doc(load(f"ticks_{n}.json"), cls) != load(f"ticks_{n}.json")["expect"]]
  assert hit
