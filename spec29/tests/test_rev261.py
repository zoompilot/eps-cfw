"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Revision 2.6.1 (control/turnff_2026-12-08 REPORT section 5): the kv target-rate feed-forward, calibration v8 (kv_q16
after ffcap_d, kv_sat after it), BUILD 0x0C kept. The 2.6.0 goldens (tests/golden/rev260/) reproduce under
rev260compat.law260; with kv 0 the 2.6.1 law is the 2.6.0 law tick for tick (every 2.6.0 golden, and the random26
sequences on the 2.6.0 calibrations); the kv properties (tests/kv_props.py V1-V5) hold; the bounds and the
cross-version refusals hold.
"""
import json
import os
import random

import pytest

import angle_ref_mazda as A
import cal_sources as CS
import consts as C
import kv_props as KP
import lkas_model as L
import r8_props as RP
import rev260compat as R260
import scenarios as S
from helpers import Rig

GOLD = os.path.join(os.path.dirname(os.path.abspath(__file__)), "golden")
REV260 = os.path.join(GOLD, "rev260")
# state words that legitimately differ between the v7 and v8 blocks: the rolling sum and the rotation index (the block
# and the range table are longer) and the 0x6B3 buffer (page IDENT carries the CAL_ID)
LAYOUT_WORDS = ("scrub_ix", "scrub_sum", "range_ix", "tx_slow")


def load(fn, d=GOLD):
  return json.load(open(os.path.join(d, fn)))


def replay_doc(doc, cls=None):
  fill = bytes.fromhex(doc["init_fill"]) if doc["init_fill"] else None
  return S.replay(S.make_ref(cls, cal_overrides=doc["cal_overrides"], fill=fill), S.dec_inputs(doc["inputs"]))


def test_ids():
  assert C.BUILD_ID == 0x0C and C.CAL_VERSION == 8 and C.CAL_LENGTH == 4156 and C.STATE_USED == 0x090
  assert C.CAL_BOUNDS["kv_q16"][:2] == (0, 8000) and C.CAL_BOUNDS["kv_sat"][:2] == (0, 600)
  assert C.KNOT_TABLES[-1] == "kv_q16" and C.STEER_WORDS[-1] == "kv_sat"
  assert C.CAL_DEFAULT["kv_q16"][0] == [0] * C.N_SPD and C.CAL_DEFAULT["kv_sat"][0] == 0


def test_layout_only_moves_the_rows():
  """The kv words sit after ffcap_d; every 2.6.0 field before them keeps its offset, the rows and the seed words move
  by 28 bytes."""
  new = dict(C.CAL_OFFSETS)
  with R260.law260():
    old = dict(C.CAL_OFFSETS)
    assert C.CAL_LENGTH == 4128 and "kv_q16" not in C.CAL_OFFSETS and "kv_sat" not in C.STEER_WORDS
  assert new["kv_q16"] == (old["ffcap_d"][0] + 4 * C.N_SPD, "s32", C.N_SPD)
  assert new["kv_sat"] == (new["kv_q16"][0] + 4 * C.N_SPD, "s32", 1)
  for k, (off, kind, n) in old.items():
    moved = off >= old["clamp_row"][0]
    assert new[k] == (off + 28 * moved, kind, n), k
  assert sum(n for _, n, _, _ in C.fw_range_table()) == 133


# ---- 2.6.0 goldens under law260 ---------------------------------------------------------------------------------------
@pytest.mark.parametrize("fn", sorted(f for f in os.listdir(REV260) if f.startswith("ticks_")))
def test_rev260_ticks_reproduced_under_law260(fn):
  doc = load(fn, REV260)
  with R260.law260():
    assert replay_doc(doc) == doc["expect"]


@pytest.mark.parametrize("fn", sorted(f for f in os.listdir(REV260) if f.startswith("seed_")))
def test_rev260_seed_reproduced_under_law260(fn):
  doc = load(fn, REV260)
  with R260.law260():
    assert L.replay(doc["cal"], L.dec(doc["inputs"])) == doc["expect"]


def _strip_ident(rows):
  out = []
  for r in rows:
    r = dict(r)
    if "tx_6b3" in r:
      b = bytes.fromhex(r["tx_6b3"])
      if b[1] >> 5 == C.PAGE_IDENT:
        r["tx_6b3"] = "ident"
    out.append(r)
  return out


def _trace(ref, inputs):
  """Per called tick: the output record plus every state word except LAYOUT_WORDS."""
  out = []
  mask = set()
  for k in LAYOUT_WORDS:
    off, kind = C.STATE_FIELDS[k]
    mask.update(range(off, off + A.SIZE[kind]))
  for inp in inputs:
    o = ref.tick(dict(inp))
    if not o["called"]:
      out.append(None)
      continue
    blk = ref.mem.rd_bytes(C.STATE_BASE, C.STATE_SIZE)
    out.append((o["reason"], o["slot"], o["slot_written"], bytes(b for i, b in enumerate(blk) if i not in mask)))
  return out


@pytest.mark.parametrize("fn", sorted(f for f in os.listdir(REV260) if f.startswith("ticks_")))
def test_kv0_is_260_on_every_260_golden(fn):
  """Every 2.6.0 golden replayed by the 2.6.1 spec (kv 0: no calibration of 2.6.0 sets it): the same records except
  page IDENT (CAL_ID of the v8 block), and the same slot and state words on every tick except the block-length words."""
  doc = load(fn, REV260)
  got = replay_doc(doc)
  if doc["scenario"].startswith("cross_") or doc["scenario"].startswith("bounds_") or doc["scenario"] in ("cal_flip",
                                                                                                          "cal_flip_dmax"):
    # sealed or poked blocks: the patches address byte offsets / fields of the block, so only the outcome (reasons and
    # slots) is compared; a v8 block is refused or accepted for the same rule
    key = lambda rs: [(r.get("reason"), r.get("slot")) for r in rs]  # noqa: E731
    assert key(got) == key(doc["expect"])
    return
  assert _strip_ident(got) == _strip_ident(doc["expect"])
  fill = bytes.fromhex(doc["init_fill"]) if doc["init_fill"] else None
  inputs = S.dec_inputs(doc["inputs"])
  with R260.law260():
    a = _trace(S.make_ref(cal_overrides=doc["cal_overrides"], fill=fill), inputs)
  b = _trace(S.make_ref(cal_overrides=doc["cal_overrides"], fill=fill), inputs)
  assert a == b


R26_CALS = dict(RP.R8_CALS, r8f="cal_target_r8f", r8g="cal_target_r8g")


@pytest.mark.parametrize("cal", sorted(R26_CALS))
def test_kv0_is_260_on_random26(cal):
  """The random26 sequences (r8_props.r8_sequence) on the 2.6.0 calibrations (and r8g, whose kv is 0): tick for tick
  the same slot and state under 2.6.0 (law260, v7 block) and 2.6.1 (v8 block). control/kv_merge/kv0_equiv.py runs the full
  random26 volume (4 x 3000 ticks per calibration)."""
  seq = RP.r8_sequence(random.Random(0x2610 + sum(map(ord, cal))), 3000)
  with R260.law260():
    a = _trace(S.make_ref(cal_overrides=R26_CALS[cal]), seq)
  b = _trace(S.make_ref(cal_overrides=R26_CALS[cal]), seq)
  assert a == b and sum(1 for x in a if x and x[0] == C.R_STEERING) > 200


# ---- kv properties ------------------------------------------------------------------------------------------------------
@pytest.mark.parametrize("cal", sorted(KP.KV_CALS))
@pytest.mark.parametrize("seed", range(3))
def test_kv_properties(cal, seed):
  n = KP.run_props(A.AngleRef, cal, random.Random(0x2611 + 97 * seed), 2500)
  assert n > 100


@pytest.mark.parametrize("cal", ("r8k", "kvmax"))
@pytest.mark.parametrize("seed", range(2))
def test_kv_zero_gain_twin(cal, seed):
  st = KP.twin_zero_gain(A.AngleRef, cal, random.Random(0x2612 + 31 * seed), 2500)
  assert st["compared"] > 100


@pytest.mark.parametrize("cal", sorted(KP.KV_CALS))
def test_kv_properties_latch(cal):
  assert KP.run_props(A.AngleRef, cal, None, 0, inputs=S.sc_kv_reset_latch()) > 500


@pytest.mark.parametrize("cal", ("r8k", "kvmax"))
def test_kv_zero_gain_twin_latch(cal):
  """V4 on the kv_reset_latch inputs (driver pushes that latch, law-zero ticks with the wheel moving)."""
  st = KP.twin_zero_gain(A.AngleRef, cal, None, 0, inputs=S.sc_kv_reset_latch())
  assert st["latched"] > 10 and st["auth_zero"] > 50 and st["kv_nonzero"] > 10, st


@pytest.mark.parametrize("cal", ("r8k", "kvmax", "kvround", "kvknots"))
@pytest.mark.parametrize("seed", range(2))
def test_kv_odd_symmetry(cal, seed):
  assert KP.odd_symmetry(A.AngleRef, cal, random.Random(0x2613 + 7 * seed), 2500) > 50


def test_kv_term_zero_with_kv0_or_sat0():
  """kv 0 or kv_sat 0: the term is 0 on every tick; the kv_sat0 golden equals the same run with kv 0 except IDENT."""
  doc = load("ticks_kv_sat0.json")
  inputs = S.dec_inputs(doc["inputs"])
  got = S.replay(S.make_ref(cal_overrides=["cal_target_r8k", {"kv_q16": [0] * C.N_SPD, "kv_sat": 0}]), inputs)
  assert _strip_ident(got) == _strip_ident(doc["expect"])


def test_term_after_cap_not_counted_against_it():
  """With FLAG_FF_CAP and a cap of 1 unit, |FF total| reaches 1 + kv_sat on a fast move: the term is outside F(v)."""
  ov = ["cal_target_r8k", {"ffcap_d": [1] * C.N_SPD}]
  P = KP.probe_cls(A.AngleRef)
  ref = S.make_ref(P, cal_overrides=ov)
  tot = []
  orig = P.stage_ff

  def spy(self, v_raw):
    out = orig(self, v_raw)
    tot.append(out)
    return out
  P.stage_ff = spy
  try:
    for inp in S.sc_kv_turns(ov, speeds=(10, 30), goals=(900, -900)):
      ref.tick(dict(inp))
  finally:
    P.stage_ff = orig
  assert max(tot) == 301 and min(tot) < -250                 # far past the cap of 1 both ways


def test_latched_term_bounded_and_output_independent():
  """kv_reset_latch golden: the latch happens with the wheel moving; inside a latched tick the term is at most
  kv(v) x shaper_acc_max >> 16 (one shaper step from v = 0), and the slot does not depend on it (V4 twin)."""
  P = KP.probe_cls(A.AngleRef)
  ref = S.make_ref(P, cal_overrides=S.KV_CAL)
  n_lat = 0
  for inp in S.sc_kv_reset_latch():
    lat0 = ref.st("law_latched")
    ref._kv = 0
    o = ref.tick(dict(inp))
    if o["called"] and lat0 and ref.st("law_latched"):
      n_lat += 1
      assert abs(ref._kv) <= (4800 * C.ACC_CAP_Q8) >> 16
      assert o["reason"] == C.R_AUTHORITY_ZERO
  assert n_lat > 10


def test_first_steering_tick_bounded():
  """A fresh engage (reset_loop: v_q8 0): the first steering tick's term is one shaper step, |t| <= kv x acc_max."""
  r = Rig(cal_blob=S.cal_blob(KP.KV_CALS["kvmax"]), speed_raw=20)
  r.latch_ref()
  r.standby(0)
  o = r.drive(25)
  assert o["reason"] == C.R_STEERING
  assert 0 < abs(r.ref._kv) <= (C.KV_MAX_Q16 * C.ACC_CAP_Q8) >> 16


# ---- bounds, range check, refusals ----------------------------------------------------------------------------------------
def test_bounds_refused_by_validate():
  for ov in ({"kv_q16": [8001] + [0] * 5}, {"kv_q16": [-1] + [0] * 5}, {"kv_sat": 601}, {"kv_sat": -1}):
    with pytest.raises(ValueError):
      C.validate_cal(C.cal_values(ov))
  C.validate_cal(C.cal_values({"kv_q16": [8000] * 6, "kv_sat": 600}))


@pytest.mark.parametrize("name,i,val", [("kv_q16", 2, 8001), ("kv_q16", 0, -1), ("kv_sat", 0, 601), ("kv_sat", 0, -1)])
def test_sealed_out_of_range_refused_by_cave(name, i, val):
  """A sealed v8 block with a kv word out of range: CAL_INVALID at init (ranges_ok), slot 0, never steers."""
  blob = S.sealed_blob("cal_target_r8k", {name: [[i, val]]})
  ref = A.AngleRef(cal_blob=blob)
  assert not ref.cal.ok()
  r = Rig(cal_blob=blob, speed_raw=20)
  outs = [r.tick() for _ in range(30)]
  assert all(o["reason"] == C.R_NO_REQUEST and o["slot"] == 0 for o in outs)
  outs = [r.standby(0) for _ in range(10)] + [r.drive(25) for _ in range(60)]
  assert all(o["reason"] == C.R_CAL_INVALID and o["slot"] == 0 for o in outs)


def test_kv_knot_checked_before_use():
  """A kv knot of this tick's segment flipped out of range in flash while steering: cal_state 2 on that call, before
  the term is computed (the word is a KNOT_TABLES word); kv_sat likewise (a STEER_WORDS word)."""
  for name, idx in (("kv_q16", 0), ("kv_q16", 1), ("kv_sat", 0)):
    r = Rig(cal_blob=S.cal_blob("cal_target_r8k"), speed_raw=20)
    r.arm_and_drive(60, tgt=200)
    assert r.last["reason"] == C.R_STEERING
    off = C.CAL_OFFSETS[name][0] + 4 * idx
    seen = []
    orig = r.ref.kv_term
    r.ref.kv_term = lambda v, o=orig: seen.append(1) or o(v)
    o = r.drive(200, cal_poke=[[off, 0x80]])           # sign bit: the word becomes negative, out of range
    assert o["reason"] == C.R_CAL_INVALID and o["slot"] == 0 and not seen, name


def test_cross_version_refusal():
  """The 2.6.1 spec refuses a v7 (2.6.0) block and the 2.6.0 law (law260) refuses a v8 block."""
  with R260.law260():
    v7 = C.serialise_cal(CS.load("cal_target_r8f"))
    assert A.AngleRef(cal_blob=C.serialise_cal(CS.load("cal_target_r8f"))).cal.ok()
  v8 = C.serialise_cal(CS.load("cal_target_r8f"))
  assert len(v7) == 4128 and len(v8) == 4156
  assert not A.AngleRef(cal_blob=v7 + bytes(28)).cal.ok()
  assert A.AngleRef(cal_blob=v8).cal.ok()
  with R260.law260():
    assert not A.AngleRef(cal_blob=v8).cal.ok()


def test_cal_ids_261():
  """The CAL_IDs the receivers pin (control/kv_merge/receiver_patches): the 2.6.1 (v8) proposals, R8f's v8 block (not
  listed), and R8f's 2.6.0 (v7) block recomputed under law260; v7 and v8 lists disjoint. Every one but r8k is
  owner-pending and refused for a car; r8k is owner-confirmed (2026-12-08) exactly as built and accepted."""
  ids = {n: C.cal_id_of(C.serialise_cal(CS.load(n))) for n in ("cal_target_r8f", "cal_target_r8g", "cal_target_r8k",
                                                                "cal_target_r8kx")}
  assert ids == {"cal_target_r8f": 0xCCB1, "cal_target_r8g": 0xFC18, "cal_target_r8k": 0xA07B,
                 "cal_target_r8kx": 0x5DEF}
  with R260.law260():
    v7 = C.cal_id_of(C.serialise_cal(CS.load("cal_target_r8f")))
  assert v7 == 0xF697 and v7 not in ids.values()
  for n in ids:
    if n == "cal_target_r8k":
      C.serialise_cal(CS.load(n), for_car=True)
      continue
    with pytest.raises(ValueError, match="owner confirmation pending"):
      C.serialise_cal(CS.load(n), for_car=True)


def test_rev5_kv0_confirmed_under_261():
  """Owner 2026-12-08 (confirmed_cals DECISION_261 (a), "Confirm for real"): r5 carries kv_q16 = [0] * 6 and kv_sat = 0
  in the v8 format. Before that decision the v8 r5 blocks were refused on those two fields alone. A kv value other
  than 0 is refused again."""
  import confirmed_cals as K
  for name in ("cal_fd_r5", "cal_target_r5"):
    assert K.CONFIRMED[name]["kv_q16"] == [0] * 6 and K.CONFIRMED[name]["kv_sat"] == 0
    cal = CS.load(name)
    assert C.car_refusals(cal) == []
    for k, v in (("kv_q16", [1, 0, 0, 0, 0, 0]), ("kv_sat", 1)):
      bad = dict(cal, **{k: v})
      assert C.car_refusals(bad) == [("owner confirmation pending", [k])], (name, k)


def _bump(v):
  if isinstance(v, list):
    return [v[0] + (1 if v[0] < 2 ** 30 else -1)] + list(v[1:])
  return v + 1 if v < 2 ** 30 else v - 1


def test_r8k_confirmed_as_built():
  """Owner 2026-12-08 (confirmed_cals DECISION_261 (b)): cal_target_r8k is pinned field by field and equals the built
  block (CAL_ID 0xA07B, block sha256 073e5e61...); it is accepted for a car by the spec (the car path still needs the
  proof stamp and the owner decision file). Any single field one count off is refused again; r8g and r8kx stay
  unconfirmed."""
  import hashlib
  import confirmed_cals as K
  cal = CS.load("cal_target_r8k")
  assert set(K.CONFIRMED["cal_target_r8k"]) == set(C.CAL_DEFAULT)
  assert {k: cal[k] for k in C.CAL_DEFAULT} == K.CONFIRMED["cal_target_r8k"]
  blob = C.serialise_cal(cal, for_car=True)
  assert C.cal_id_of(blob) == 0xA07B
  assert hashlib.sha256(blob).hexdigest() == "073e5e61cbe4ced50b862be69bf2e96b97225d5facdbb214d3adf9247ec62e3a"
  for k in C.CAL_DEFAULT:
    bad = CS.load("cal_target_r8k")
    bad[k] = _bump(bad[k])
    assert k in dict(C.car_refusals(bad)).get("owner confirmation pending", []), k
  for n in ("cal_target_r8g", "cal_target_r8kx", "cal_target_r8f"):
    assert n not in K.CONFIRMED
    with pytest.raises(ValueError, match="owner confirmation pending"):
      C.serialise_cal(CS.load(n), for_car=True)


def test_proposals_are_the_study():
  """r8g / r8k / r8kx are the town and turnff studies' G20, F0w3 and F0wx exactly (fields as their r8g.py / cands_tff
  give them): checked here on the spec side."""
  g, k, kx = (CS.load(n) for n in ("cal_target_r8g", "cal_target_r8k", "cal_target_r8kx"))
  f = CS.load("cal_target_r8f")
  assert g["flags"] == f["flags"] | C.FLAG_FF_CAP and g["ffcap_d"] == [650, 900, 1400, 2208, 2208, 2208]
  assert g["i_max_q16"] == [13107200, 13107200] + f["i_max_q16"][2:] and g["kv_q16"] == [0] * 6
  assert k["kv_q16"] == [4800, 4800, 4800, 0, 0, 0] and k["kv_sat"] == 300 and k["w_ref_max"] == 2410
  assert kx["w_ref_max"] == 4000 and {x: kx[x] for x in C.CAL_DEFAULT if x != "w_ref_max"} == \
      {x: k[x] for x in C.CAL_DEFAULT if x != "w_ref_max"}
  diff = sorted(x for x in C.CAL_DEFAULT if g[x] != f[x])
  assert diff == ["ffcap_d", "flags", "i_max_q16"]
  assert sorted(x for x in C.CAL_DEFAULT if k[x] != g[x]) == ["kv_q16", "kv_sat", "w_ref_max"]
