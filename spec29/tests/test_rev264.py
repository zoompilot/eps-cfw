"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Revision 2.6.4 phase 1 (control/expert_review_2026-12-09 section 4; DECISIONS 2026-12-09; ERRATA P1-P3): the output
rate capped at the stock slew in code (P1), the slew monitor (P2) and the tighter calibration bounds (P1, P3). BUILD
0x0C, CAL_VERSION 8 and the calibration layout are kept; every confirmed block is unchanged byte for byte. Every 2.6.3
golden reproduces under rev263compat.law263; the 2.6.3 goldens 2.6.4 changes (tests/golden/rev263/) differ only by
the default calibration's rl_d (8 -> 5); on the confirmed calibrations 2.6.4 equals 2.6.3 call for call.
"""
import hashlib
import json
import os
import random

import pytest

import angle_ref_mazda as A
import cal_sources as CS
import confirmed_cals as K
import consts as C
import negative_controls as NC
import r8_props as RP
import rev263compat as R263
import scenarios as S

GOLD = os.path.join(os.path.dirname(os.path.abspath(__file__)), "golden")
REV263 = os.path.join(GOLD, "rev263")
NEW264 = tuple(sorted(f for f in os.listdir(GOLD) if f.startswith(("ticks_slew_", "ticks_bounds264_"))))
CONFIRMED_BLOCKS = {   # name: (CAL_ID, sha256 of the block), as 2.6.3 pinned them (test_rev263, confirmed_cals)
  "cal_target_r8n": (0x7D80, "30955de8e9d2970304c3c16f4028ffb0a3873cccc5c0dcde6e63e9c4c5903a1c"),
  "cal_target_r8k": (0xA07B, "073e5e61cbe4ced50b862be69bf2e96b97225d5facdbb214d3adf9247ec62e3a"),
}
IDENTITY_CALS = ("cal_target_r8n", "cal_target_r5", "cal_fd_r5", "cal_target_r8k")
MON_WORDS = {C.STATE_FIELDS["mon_slot"][0] + k for k in range(2)} | {C.STATE_FIELDS["mon_cmp"][0] + k for k in range(2)}


def load(fn, d=GOLD):
  return json.load(open(os.path.join(d, fn)))


def replay_doc(doc, cls=None):
  fill = bytes.fromhex(doc["init_fill"]) if doc["init_fill"] else None
  return S.replay(S.make_ref(cls, cal_overrides=doc["cal_overrides"], fill=fill), S.dec_inputs(doc["inputs"]))


def gold_263():
  return [(fn, REV263 if os.path.exists(os.path.join(REV263, fn)) else GOLD)
          for fn in sorted(f for f in os.listdir(GOLD) if f.startswith("ticks_") and f not in NEW264)]


def test_ids():
  assert C.BUILD_ID == 0x0C and C.CAL_VERSION == 8 and C.CAL_LENGTH == 4156 and C.STATE_USED == 0x0A2
  assert C.SLEW_MON is True and C.FF_CLAMP_AUTH is True
  assert (C.RL_D_MAX, C.RL_RELEASE_D_MAX, C.MON_LIM) == (5, 8, 5 * 1024)
  assert C.CAL_BOUNDS["rl_d"][:2] == (1, 5) and C.CAL_BOUNDS["rl_release_d"][:2] == (0, 8)
  assert C.CAL_BOUNDS["kpo_q16"][0] == 1 and C.CAL_BOUNDS["kpi_q16"][0] == 1
  assert C.STATE_FIELDS["mon_slot"] == (0x086, "s16") and C.STATE_FIELDS["mon_cmp"] == (0x088, "u16")
  assert C.R_SLEW == 14 and C.R_SLEW in C.LATCHED_FAULTS and C.REASON_NAMES[14] == "SLEW"
  assert C.CAL_DEFAULT["rl_d"][0] == 5
  # 5 output units per tick = 1250 units/s x 0.7217 counts per unit = 902 counts/s, the stock slew
  assert round(5 * 250 * 0.7217) == 902
  assert sorted(os.listdir(REV263)) == sorted(["sign_example.json"] + [f"ticks_{n}.json" for n in CHANGED])


CHANGED = ("clamp_decel", "engage_step_neg", "engage_step_pos", "faults", "gaps", "gaps_release", "garbage_init",
           "imax_table", "jump_burst", "law_and_inhibit", "lock_and_clamp", "pd_loop", "rate_and_bad_frames",
           "taper_unwind", "tx_refused")


# ---- the confirmed blocks and every source calibration ------------------------------------------------------------
@pytest.mark.parametrize("name", sorted(CONFIRMED_BLOCKS))
def test_confirmed_blocks_unchanged(name):
  blob = C.serialise_cal(CS.load(name))
  assert (C.cal_id_of(blob), hashlib.sha256(blob).hexdigest()) == CONFIRMED_BLOCKS[name]
  assert C.car_refusals(CS.load(name)) == []


@pytest.mark.parametrize("name", sorted(K.CONFIRMED))
def test_every_confirmed_pin_holds(name):
  """The owner's pins (confirmed_cals.CONFIRMED) equal the serialised block field by field: no 2.6.4 bound refuses
  a confirmed calibration, and the blocks are the 2.6.3 ones (CAL_VERSION and layout unchanged)."""
  if name not in CS.SOURCES:      # 2.8 round 5: cal_target_r9b is a v12 block, a source only with the 2.7 law on
    pytest.skip(f"{name} is not a source under this revision")
  cal = A.Cal(C.serialise_cal(CS.load(name)))
  assert cal.ok()
  for f, v in K.CONFIRMED[name].items():
    got = [cal.get(f, i) for i in range(len(v))] if isinstance(v, list) else cal.get(f)
    assert got == v, (name, f)


@pytest.mark.parametrize("name", sorted(CS.SOURCES))
def test_every_source_still_validates(name):
  """No calibration source (confirmed, study or test) is refused by the 2.6.4 bounds, and its block is the same bytes
  under 2.6.3 and 2.6.4."""
  cal = CS.load(name)
  C.validate_cal(cal)
  blob = C.serialise_cal(cal)
  assert A.Cal(blob).ok()
  with R263.law263():
    assert C.serialise_cal(CS.load(name)) == blob


# ---- 2.6.3 goldens ------------------------------------------------------------------------------------------------
@pytest.mark.parametrize("fn,d", gold_263())
def test_rev263_ticks_reproduced_under_law263(fn, d):
  doc = load(fn, d)
  with R263.law263():
    assert replay_doc(doc) == doc["expect"]


@pytest.mark.parametrize("name", CHANGED)
def test_changed_goldens_are_the_default_rl_d_only(name):
  """Each 2.6.3 golden 2.6.4 changes uses the default calibration's rl_d (8 in 2.6.3, 5 now): replayed under law263
  with the default rl_d set to 5 it gives the 2.6.4 golden. The monitor, the caps and the bounds change none of them."""
  fn = f"ticks_{name}.json"
  doc, old = load(fn), load(fn, REV263)
  assert doc["inputs"] == old["inputs"] and doc["expect"] != old["expect"]
  ov = doc["cal_overrides"]
  assert ov is None or (isinstance(ov, dict) and "rl_d" not in ov)
  with R263.law263():
    C.CAL_DEFAULT["rl_d"] = (5, C.PLACEHOLDER)
    assert replay_doc(doc) == doc["expect"]


def test_sign_example_frozen():
  import gen_golden as G
  old = load("sign_example.json", REV263)
  with R263.law263():
    assert G.sign_example() == old


def _trace(ref, seq):
  out = []
  for inp in seq:
    o = ref.tick(dict(inp))
    st = bytearray(ref.mem.rd_bytes(C.STATE_BASE, C.STATE_SIZE))
    for a in MON_WORDS:
      st[a] = 0
    out.append(None if not o["called"] else (o["reason"], o["slot"], o["slot_written"], o["tx_fast"], o["tx_slow"],
                                             bytes(st)))
  return out


@pytest.mark.parametrize("cal", IDENTITY_CALS)
@pytest.mark.parametrize("seed", range(2))
def test_confirmed_cals_identical_to_263(cal, seed):
  """Random26-style sequences, 3000 calls: on a confirmed calibration 2.6.4 equals 2.6.3 on every call (slot, frames,
  reason and every state byte but the monitor's two new words)."""
  seq = RP.r8_sequence(random.Random(0x2640 + 13 * seed + sum(map(ord, cal))), 3000)
  with R263.law263():
    a = _trace(S.make_ref(cal_overrides=cal), seq)
  b = _trace(S.make_ref(cal_overrides=cal), seq)
  assert a == b
  assert sum(1 for x in a if x and x[0] == C.R_STEERING) > 100


@pytest.mark.parametrize("fn", sorted(f for f in os.listdir(GOLD) if f.startswith("ticks_") and f not in NEW264))
def test_monitor_silent_on_every_other_golden(fn):
  """No golden but the slew vectors trips the monitor: no legitimate path of the law hands over a step it refuses."""
  doc = load(fn)
  assert all(r.get("reason") != C.R_SLEW for r in doc["expect"]), fn


@pytest.mark.parametrize("cal", sorted(CS.SOURCES))
def test_monitor_silent_on_random26(cal):
  seq = RP.r8_sequence(random.Random(0x2641 + sum(map(ord, cal))), 2000)
  ref = S.make_ref(cal_overrides=cal)
  for inp in seq:
    o = ref.tick(dict(inp))
    assert not o["called"] or o["reason"] != C.R_SLEW


# ---- the monitor itself -------------------------------------------------------------------------------------------
def _mon(p, s, g=344, pair=True, cls=A.AngleRef):
  ref = cls()
  ref.set("mon_slot", p)
  if not pair:
    ref.mem.wr(C.STATE_BASE + C.STATE_FIELDS["mon_cmp"][0], "u16", (~p ^ 1) & 0xFFFF)
  return ref.slew_ok(s, g)


@pytest.mark.parametrize("p,s,g,pair,ok", [
  (0, 0, 344, True, True), (500, 0, 344, False, True),                    # 0 always
  (500, 1, 344, True, True), (500, 500, 344, True, True), (-500, -1, 344, True, True),   # toward 0, not past it
  (500, 514, 344, True, True), (500, 515, 344, True, False),              # 14 x 344 = 4816 <= 5120 < 15 x 344
  (-500, -514, 344, True, True), (-500, -515, 344, True, False),
  (500, -14, 344, True, True), (500, -15, 344, True, False),              # past 0 by at most one step
  (0, 14, 344, True, True), (0, 15, 344, True, False),                    # engage from 0
  (0, 80, 64, True, True), (0, 81, 64, True, False), (0, 1, 4096, True, True), (0, 2, 4096, True, False),
  (0, 1, 63, True, False), (0, 1, 4097, True, False), (0, 1, -344, True, False), (500, 1, 4097, True, True),
  (0, 1, 0, True, False), (500, 499, 0, True, True), (500, 501, 0, True, False), (-5, 3, 0, True, False),  # gate: G 0
  (500, 499, 344, False, False), (500, 501, 344, False, False),           # pair broken: only 0
  (-32767, 32767, 344, True, False), (32767, -32767, 64, True, False),
])
def test_slew_ok_table(p, s, g, pair, ok):
  assert _mon(p, s, g, pair) is ok


@pytest.mark.parametrize("cls", NC.EQUIVALENT_264)
def test_equivalent_controls_killed_directly(cls):
  """The two monitor / cap controls no golden can see (negative_controls.EQUIVALENT_264) are killed here."""
  if cls.__name__ == "SlewMonNoGRange":
    assert _mon(0, 1, 5000, cls=cls) and not _mon(0, 1, 5000)
    assert _mon(0, 1, -344, cls=cls) and not _mon(0, 1, -344)
    return
  # RlCapRemoved: a block whose rl_d word is 16 with the range check bypassed (a double fault): the cap holds the
  # law's step at the stock rate, the control does not
  cal = C.cal_values({"rl_d": 5, "rl_release_d": 8})
  blob = bytearray(C.serialise_cal(cal))
  for name, val in (("rl_d", 16), ("rl_release_d", 64)):
    off = C.CAL_OFFSETS[name][0]
    blob[off:off + 4] = val.to_bytes(4, "big")
  steps = {}
  for c in (A.AngleRef, cls):
    ref = c(cal_blob=bytes(blob))
    ref.set("cal_state", 1)
    ref._snap = {}
    ref.mem.wr(C.G_ADDR, "s16", 344)
    ref.rd = lambda addr, kind, ref=ref: ref.mem.rd(addr, kind)
    assert ref.g_ok()
    steps[c] = (ref.st("rl_slot"), ref.st("rl_rel_slot"))
  ginv = (1 << 24) // 344
  assert steps[A.AngleRef] == ((5 * ginv) >> 14, -(-(8 * ginv) // (1 << 14)))
  assert steps[cls] == ((16 * ginv) >> 14, -(-(64 * ginv) // (1 << 14)))


@pytest.mark.parametrize("cls", [NC.RlLimiter16, NC.RlLimiterSkipped, NC.NoRateLimit])
def test_law_rate_mutants_caught_by_the_monitor_alone(cls):
  """A law whose rate limit is broken (16 units per tick, or none) is stopped by the monitor: on the first call the
  law hands over a step above the stock rate, that value is not written, reason 14 is reported on that call and the
  fault latches; no written step ever exceeds one stock step away from 0. Detection time: 0 calls after the refused
  value (it never reaches lkas_output); 0 is written on the same call."""
  fn, fill, cal = S.SCENARIOS["slew_pokes"]
  inputs = fn()[:190]                       # before the first poke: only the law's own steps
  ref = S.make_ref(cls, cal_overrides=cal)
  refused = []
  orig = ref.slew_ok

  def watch(s, g):
    ok = orig(s, g)
    if not ok and not refused:
      refused.append((len(seen), s))
    return ok
  ref.slew_ok = watch
  seen, prev = [], 0
  for inp in inputs:
    o = ref.tick(dict(inp))
    seen.append(o)
    if o.get("slot_written"):
      s = o["slot"]
      away = abs(s) > abs(prev) or (s != 0 and (s > 0) != (prev > 0))
      if away:
        assert min(abs(s - prev), abs(s)) * 344 <= C.MON_LIM
      prev = s
  assert refused
  t, s = refused[0]
  assert seen[t]["reason"] == C.R_SLEW and seen[t]["fault"] == C.R_SLEW and seen[t]["slot"] == 0 != s
  assert all(o["reason"] == C.R_SLEW for o in seen[t:t + 20])


def test_slew_goldens_trip_and_recover():
  """slew_pokes: every poke trips the monitor on its own call (reason 14, fault latched, frame sent at once, slot 0),
  the slot stays 0 until STANDBY then DRIVE steers again; the stock-mode stretch releases from stock's slot with no
  trip."""
  doc = load("ticks_slew_pokes.json")
  exp = doc["expect"]
  for t in S.SLEW_POKES:
    assert exp[t]["reason"] == C.R_SLEW and exp[t]["slot"] == 0 and "tx_6b2" in exp[t], t
    assert exp[t - 1]["reason"] == C.R_STEERING, t
  assert all(r["reason"] != C.R_SLEW for r in exp[1100:])
  assert sum(1 for r in exp if r.get("reason") == C.R_STEERING) > 800


@pytest.mark.parametrize("fn", [f for f in NEW264 if "bounds264" in f])
def test_bounds264_goldens(fn):
  """Each sealed block past a 2.6.4 bound: CAL_INVALID on every call (2.6.3 accepted it and steered)."""
  doc = load(fn)
  assert {r["reason"] for r in doc["expect"]} == {C.R_CAL_INVALID}
  with R263.law263():
    assert C.R_STEERING in {r["reason"] for r in replay_doc(doc)}


@pytest.mark.parametrize("fn", NEW264)
def test_new_goldens_differ_from_263(fn):
  doc = load(fn)
  assert replay_doc(doc) == doc["expect"]
  with R263.law263():
    assert replay_doc(doc) != doc["expect"]


def test_i_max_at_highway_report():
  """Report only (review section 4 item 8; the highway study decides): on cal_target_r8n the integrator's authority
  i_max reaches the full authority cap A(v) at 60-120 km/h (|I| <= min(i_max(v), dlim)). Not changed in 2.6.4."""
  n = CS.load("cal_target_r8n")
  imax = [v >> 16 for v in n["i_max_q16"]]
  dlim = [min(n["d_max"], a, C.stock_limit(v)) for a, v in zip(n["auth_d"], n["spd_axis"])]
  assert imax == [200, 200, 1379, 862, 862, 862] and dlim == [1724, 1724, 1379, 862, 862, 862]
  assert imax[2:] == dlim[2:]         # 40-120 km/h: the integrator alone may hold the whole stock ceiling


# ---- revision 2.6.4 phase 2: cal_target_r8p (calibration only) -----------------------------------------------------
R8P_BLOCK = (0x7ED5, "60aa14f6b34298faaa95179a00348143b1bb162e89896840e6b0ba74597685f1")


def test_r8p_is_r8n_plus_three_fields():
  p, n = CS.load("cal_target_r8p"), CS.load("cal_target_r8n")
  assert {f for f in p if f != "_tags" and p[f] != n[f]} == {"ki_q16", "ks_q16", "kf_d"}
  assert p["ki_q16"] == [114, 73, 177, 340, 340, 680]
  assert p["ks_q16"] == [15324, 18729, 24688, 34592, 31328, 43076]
  assert p["kf_d"] == [14, 14, 55, 78, 78, 66]
  C.validate_cal(p)
  assert C.cross_field_fail(C.cal_getter(p)) is None
  blob = C.serialise_cal(p, for_car=True)
  assert (C.cal_id_of(blob), hashlib.sha256(blob).hexdigest()) == R8P_BLOCK
  assert blob == C.serialise_cal(p)          # for_car only adds the refusal check: the same bytes


def test_r8p_confirmed_pin():
  """DECISIONS.md 2026-12-09 (owner: "I pre sign your tunings so you can provide final image while I am away"):
  cal_target_r8p is pinned field by field; the serialised block equals the pin on every field and nothing refuses it;
  one count off in any changed field (each knot, both ways) refuses it as owner confirmation pending. r8n's pins are
  unchanged."""
  import copy
  p = CS.load("cal_target_r8p")
  pin = K.CONFIRMED["cal_target_r8p"]
  assert set(pin) == set(C.CAL_DEFAULT) and K.DECISIONS["cal_target_r8p"].startswith(K.DECISION_264)
  cal = A.Cal(C.serialise_cal(p))
  for f, v in pin.items():
    got = [cal.get(f, i) for i in range(len(v))] if isinstance(v, list) else cal.get(f)
    assert got == v, f
  assert C.car_refusals(p) == []
  for f in ("ki_q16", "ks_q16", "kf_d"):
    for i in range(C.N_SPD):
      for d in (1, -1):
        c2 = copy.deepcopy(p)
        c2[f][i] += d
        assert C.car_refusals(c2) == [("owner confirmation pending", [f])], (f, i, d)
  n = K.CONFIRMED["cal_target_r8n"]
  assert {f for f in pin if pin[f] != n[f]} == {"ki_q16", "ks_q16", "kf_d"}
  assert "cal_target_r8m" not in K.CONFIRMED


def test_r8p_monitor_silent_and_steers():
  for k in range(2):
    seq = RP.r8_sequence(random.Random(0x2648 + k), 3000)
    ref = S.make_ref(cal_overrides="cal_target_r8p")
    steer = 0
    for inp in seq:
      o = ref.tick(dict(inp))
      assert not o["called"] or o["reason"] != C.R_SLEW
      steer += o["called"] and o["reason"] == C.R_STEERING
    assert steer > 100


BUILD12_CONFIRMED = sorted(c for c in K.DECISIONS if c.startswith("cal_target_r8"))


@pytest.mark.parametrize("name", BUILD12_CONFIRMED)
def test_confirmed_build12_cal(name):
  """Every build-12 calibration in confirmed_cals.DECISIONS, with no per-name code (a newly confirmed variant is
  covered by adding its source and its pins): it validates under the 2.6.4 bounds and every cross rule, the serialised
  block equals the pin on every field, nothing refuses it for a car, the car block is the test block, and one count
  off at any knot of any field where it differs from cal_target_r8n (both ways; for r8n itself, the fields where it
  differs from r8k) is refused as owner confirmation pending. The monitor stays silent on random26-style drives."""
  import copy
  p = CS.load(name)
  pin = K.CONFIRMED[name]
  assert set(pin) == set(C.CAL_DEFAULT)
  C.validate_cal(p)
  assert C.cross_field_fail(C.cal_getter(p)) is None
  blob = C.serialise_cal(p, for_car=True)
  assert blob == C.serialise_cal(p)
  cal = A.Cal(blob)
  for f, v in pin.items():
    got = [cal.get(f, i) for i in range(len(v))] if isinstance(v, list) else cal.get(f)
    assert got == v, f
  assert C.car_refusals(p) == []
  base = K.CONFIRMED["cal_target_r8k" if name == "cal_target_r8n" else "cal_target_r8n"]
  changed = sorted(f for f in pin if pin[f] != base[f]) if name not in ("cal_target_r8k",) else []
  for f in changed:
    for i in (range(len(pin[f])) if isinstance(pin[f], list) else (None,)):
      for d in (1, -1):
        c2 = copy.deepcopy(p)
        if i is None:
          c2[f] += d
        else:
          c2[f][i] += d
        r = C.car_refusals(c2)
        assert ("owner confirmation pending", [f]) in r or any(f in x[1] for x in r), (name, f, i, d, r)
  ref = S.make_ref(cal_overrides=name)
  for inp in RP.r8_sequence(random.Random(0x264C), 2000):
    o = ref.tick(dict(inp))
    assert not o["called"] or o["reason"] != C.R_SLEW


def test_r8q_final_tuning_values():
  """DECISIONS.md 2026-12-09 "FINAL TUNING for firmware revision 2.6.4": cal_target_r8q = r8n + three fields."""
  q, n = CS.load("cal_target_r8q"), CS.load("cal_target_r8n")
  assert {f for f in q if f != "_tags" and q[f] != n[f]} == {"ki_q16", "ks_q16", "kf_d"}
  assert q["ki_q16"] == [114, 73, 177, 228, 227, 272]
  assert q["ks_q16"] == [15324, 18729, 24688, 34592, 31328, 43076]
  assert q["kf_d"] == [14, 14, 55, 78, 78, 66]
  blob = C.serialise_cal(q, for_car=True)
  assert (C.cal_id_of(blob), hashlib.sha256(blob).hexdigest()) == (
    0xDAA2, "39d43b12c1f58a635c2ca7086354a01b459f19475ea17efb00f66ece6fc9baa7")
  assert K.DECISIONS["cal_target_r8q"] == K.DECISION_264Q and "not chosen" in K.DECISIONS["cal_target_r8p"]
