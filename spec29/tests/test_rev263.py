"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Revision 2.6.3 (my 2.6.2 finding that ffcap_le_auth holds only at the knots; control/turn1020_2026-12-08): the whole
feed-forward (capped part plus the kv term) is saturated to +-A(v) after the kv term (ERRATA N2). BUILD 0x0C and
CAL_VERSION 8 are kept and the calibration block is unchanged. Every 2.6.2 golden reproduces under
rev262compat.law262 (the clamp off); under 2.6.3 every golden but ticks_ff_clip is unchanged, and ticks_ff_clip differs
only from the first call on which the clamp binds. Two tunings: cal_target_r8n (owner-confirmed 2026-12-08) and cal_target_r8m (TEST ONLY comparison).
"""
import hashlib
import json
import os
import random

import pytest

import angle_ref_mazda as A
import cal_sources as CS
import consts as C
import kv_props as KP
import r8_props as RP
import rev262compat as R262
import scenarios as S

GOLD = os.path.join(os.path.dirname(os.path.abspath(__file__)), "golden")
REV262 = os.path.join(GOLD, "rev262")
REV263 = os.path.join(GOLD, "rev263")      # revision 2.6.4: the 2.6.3 goldens 2.6.4 changed (this module runs inside
#                                            rev263compat.law263, tests/conftest.py)
NEW264 = tuple(f for f in os.listdir(GOLD) if f.startswith(("ticks_slew_", "ticks_bounds264_")))
NEW263 = ("ticks_ff_clamp_seg.json", "ticks_ff_clamp_seg_neg.json", "ticks_ff_clamp_clear.json")
EXISTING = {"r5": "cal_target_r5", "fd_r5": "cal_fd_r5", "r8": "cal_target_r8", "r8f": "cal_target_r8f",
            "r8g": "cal_target_r8g", "r8k": "cal_target_r8k", "r8kx": "cal_target_r8kx", "fb0": "cal_target_fb0"}
BLOCKS = {   # name: (CAL_ID, sha256 of the block); r8k is 2.6.2's confirmed block, byte for byte
  "cal_target_r8k": (0xA07B, "073e5e61cbe4ced50b862be69bf2e96b97225d5facdbb214d3adf9247ec62e3a"),
  "cal_target_r8m": (0xB2A5, "bf2c1f23da5c563ac7d2c8cc48c93eeeb5a057ee97ba20ad7f913888b1fcddf5"),
  "cal_target_r8n": (0x7D80, "30955de8e9d2970304c3c16f4028ffb0a3873cccc5c0dcde6e63e9c4c5903a1c"),
}


def load(fn, d=GOLD):
  return json.load(open(os.path.join(d, fn)))


def replay_doc(doc, cls=None):
  fill = bytes.fromhex(doc["init_fill"]) if doc["init_fill"] else None
  return S.replay(S.make_ref(cls, cal_overrides=doc["cal_overrides"], fill=fill), S.dec_inputs(doc["inputs"]))


def gold_262():
  """The 2.6.2 tick goldens: every current one but the new 2.6.3 vectors, with ticks_ff_clip from rev262/."""
  out = []
  for fn in sorted(f for f in os.listdir(GOLD) if f.startswith("ticks_") and f not in NEW263 + NEW264):
    out.append((fn, next(d for d in (REV262, REV263, GOLD) if os.path.exists(os.path.join(d, fn)))))
  return out


def test_ids():
  assert C.BUILD_ID == 0x0C and C.CAL_VERSION == 8 and C.CAL_LENGTH == 4156 and C.STATE_USED == 0x0A2
  assert C.FF_CLAMP_AUTH is True and C.FFCAP_KV_RULE is True
  assert sorted(os.listdir(REV262)) == ["ticks_ff_clip.json"]


@pytest.mark.parametrize("name", sorted(BLOCKS))
def test_blocks(name):
  """CAL_ID and sha of each block; validate_cal and every cross rule (ffcap_le_auth with the kv term) pass."""
  cal = CS.load(name)
  C.validate_cal(cal)
  assert C.cross_field_fail(C.cal_getter(cal)) is None
  blob = C.serialise_cal(cal)
  assert (C.cal_id_of(blob), hashlib.sha256(blob).hexdigest()) == BLOCKS[name]
  assert A.AngleRef(cal_blob=blob).cal.ok()


@pytest.mark.parametrize("name,w", [("cal_target_r8m", 3213), ("cal_target_r8n", 4819)])
def test_r8m_r8n_are_r8k_plus_changes(name, w):
  n, k = CS.load(name), CS.load("cal_target_r8k")
  changed = {f for f in n if f != "_tags" and n[f] != k[f]}
  assert changed == {"kv_q16", "kv_sat", "w_ref_max"}
  assert n["kv_q16"] == [6400, 6400, 4800, 0, 0, 0] and n["kv_sat"] == 450 and n["w_ref_max"] == w
  assert C.car_refusals(k) == []


def test_r8m_is_test_only():
  n = CS.load("cal_target_r8m")
  changed = {"kv_q16", "kv_sat", "w_ref_max"}
  refusals = dict(C.car_refusals(n))
  assert set(refusals["test calibration"]) == changed and set(refusals["owner confirmation pending"]) == changed
  with pytest.raises(ValueError):
    C.serialise_cal(n, for_car=True)


def test_r8n_confirmed_pin():
  """DECISIONS.md 2026-12-08 ("Let's do the 600"): cal_target_r8n is pinned field by field; the serialised block
  equals the pin on every field and nothing refuses it; one count off in any changed field refuses it again."""
  import copy
  import confirmed_cals as K
  n = CS.load("cal_target_r8n")
  pin = K.CONFIRMED["cal_target_r8n"]
  assert set(pin) == set(C.CAL_DEFAULT)
  cal = A.Cal(C.serialise_cal(n))
  for f, v in pin.items():
    got = [cal.get(f, i) for i in range(len(v))] if isinstance(v, list) else cal.get(f)
    assert got == v, f
  assert C.car_refusals(n) == []
  for f, i, d in (("w_ref_max", None, 1), ("w_ref_max", None, -1), ("kv_sat", None, 1), ("kv_sat", None, -1),
                  *(("kv_q16", j, 1) for j in range(C.N_SPD))):
    c2 = copy.deepcopy(n)
    if i is None:
      c2[f] += d
    else:
      c2[f][i] += d
    assert C.car_refusals(c2) == [("owner confirmation pending", [f])], (f, i, d)


# ---- the 2.6.2 goldens ---------------------------------------------------------------------------------------------------
@pytest.mark.parametrize("fn,d", gold_262())
def test_rev262_ticks_reproduced_under_law262(fn, d):
  doc = load(fn, d)
  with R262.law262():
    assert replay_doc(doc) == doc["expect"]


class _Count(A.AngleRef):
  """2.6.3 with a call counter and the calls on which the clamp binds (|capped FF + kv| > A(v))."""

  def __init__(self, *a, **k):
    super().__init__(*a, **k)
    self.n, self.binds = -1, []

  def tick(self, inputs):
    self.n += 1
    return super().tick(inputs)

  def ff_clamp(self, ff, v_raw):
    if abs(ff) > self.auth_cap(v_raw):
      self.binds.append(self.n)
    return super().ff_clamp(ff, v_raw)


def test_attribution_against_262():
  """Every 2.6.2 tick golden under 2.6.3: only ticks_ff_clip differs (FLAG_FF_CAP clear, KS r + KF above d_max), and
  not before the first call on which the clamp binds. 67 goldens, 43780 calls."""
  calls, changed = 0, {}
  for fn, d in gold_262():
    doc = load(fn, d)
    exp = doc["expect"]
    calls += len(exp)
    fill = bytes.fromhex(doc["init_fill"]) if doc["init_fill"] else None
    ref = S.make_ref(_Count, cal_overrides=doc["cal_overrides"], fill=fill)
    got = S.replay(ref, S.dec_inputs(doc["inputs"]))
    if got != exp:
      first = next(i for i, (a, b) in enumerate(zip(got, exp)) if a != b)
      assert ref.binds and first >= ref.binds[0], fn
      changed[fn] = (first, sum(a != b for a, b in zip(got, exp)), len(ref.binds), ref.binds[0])
    else:
      assert not ref.binds, fn
  assert calls == 43780
  assert changed == {"ticks_ff_clip.json": (186, 298, 360, 160)}, changed


def _trace(ref, seq):
  out = []
  for inp in seq:
    o = ref.tick(dict(inp))
    out.append(None if not o["called"] else (o["reason"], o["slot"], o["slot_written"], o["tx_fast"], o["tx_slow"],
                                             ref.mem.rd_bytes(C.STATE_BASE, C.STATE_SIZE)))
  return out


@pytest.mark.parametrize("cal", sorted(EXISTING))
@pytest.mark.parametrize("seed", range(2))
def test_differs_from_262_only_after_a_bind(cal, seed):
  """Random26-style sequences, 3000 calls: 2.6.3 equals law262 on every call up to the first call on which the clamp
  binds (bit for bit: slot, frames, state block)."""
  seq = RP.r8_sequence(random.Random(0x2630 + 13 * seed + sum(map(ord, cal))), 3000)
  with R262.law262():
    a = _trace(S.make_ref(cal_overrides=EXISTING[cal]), seq)
  ref = S.make_ref(_Count, cal_overrides=EXISTING[cal])
  b = _trace(ref, seq)
  d = [i for i, (x, y) in enumerate(zip(a, b)) if x != y]
  assert not d or (ref.binds and d[0] >= ref.binds[0]), (cal, d[:1], ref.binds[:1])
  assert sum(1 for x in a if x and x[0] == C.R_STEERING) > 200


# ---- the clamp --------------------------------------------------------------------------------------------------------
@pytest.mark.parametrize("name", ["cal_target_r8k", "cal_target_r8m", "cal_target_r8n"])
def test_clamp_closes_the_knot_gap(name):
  """2.6.2's knot rule left F(v) + kv term up to A(v) + 219 on r8k at v_raw 116 (test_rev262); 2.6.3's stage_ff
  returns at most A(v) at every v_raw and every shaper state on the grid, both signs."""
  ref = S.make_ref(cal_overrides=name)
  worst = -10 ** 9
  for v in range(0, C.SPEED_MAX_RAW + 1, 2):
    a = ref.auth_cap(v)
    for r_q8 in (0, 40 * 160 * 256, -40 * 160 * 256, 480 * 160 * 256, -480 * 160 * 256):
      for v_q8 in (0, C.RATE_CAP_Q8, -C.RATE_CAP_Q8, 9000, -9000):
        ref.set("r_q8", r_q8)
        ref.set("v_q8", v_q8)
        ff = ref.stage_ff(v)
        assert abs(ff) <= a
        assert ff == max(-a, min(a, ref._ffk)) and ref._ffk == ref._ff + ref._kv
        worst = max(worst, abs(ref._ffk) - a)
  if name == "cal_target_r8k":
    assert worst > 0          # the clamp binds on r8k between the knots (it would not need to exist otherwise)


def test_clamp_goldens_bind_both_signs():
  """ff_clamp_seg / _seg_neg (FLAG_FF_CAP set, F(v) + kv above A on the 40-60 km/h segment) and ff_clamp_clear (flag
  clear): the clamp binds on positive and on negative calls, and |FF| <= A(v) on every steering call."""
  pos = neg = 0
  for fn in NEW263:
    doc = load(fn)

    class Signs(A.AngleRef):
      def ff_clamp(self, ff, v_raw):
        nonlocal pos, neg
        a = self.auth_cap(v_raw)
        pos += ff > a
        neg += ff < -a
        out = super().ff_clamp(ff, v_raw)
        assert abs(out) <= a
        return out
    assert replay_doc(doc, Signs) == doc["expect"], fn
    with R262.law262():
      assert replay_doc(doc) != doc["expect"], fn      # each new vector differs from 2.6.2 (the clamp shows)
  assert pos > 100 and neg > 100


def test_kv_props_with_the_clamp():
  for name in ("r8k", "kvknots"):
    for rng in KP.seeds(1, 0x2632):
      KP.run_props(A.AngleRef, name, rng, 1500)
