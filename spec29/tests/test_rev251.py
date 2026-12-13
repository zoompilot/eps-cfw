"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Revision 2.5.1: the state check and the before-use steering words on every call whose entry state may steer
(mode_class, armed or steering not 0), the stock-mode flag invariant in state_ok, BUILD_ID 0x08; and the facts behind
receiver rules R1 and R3 (protocol section 3).
"""
import json
import os

import pytest

import angle_ref_mazda as A
import consts as C
import lkas_model as L
import negative_controls as NC
import poke_property as PP
import scenarios as S
from helpers import Rig

GOLD = os.path.join(os.path.dirname(os.path.abspath(__file__)), "golden")
REV25 = os.path.join(GOLD, "rev25")
DMAX = [[C.CAL_OFFSETS["d_max"][0], 0x80]]


def load(fn, d=GOLD):
  return json.load(open(os.path.join(d, fn)))


def fd_rig(cls=None):
  return Rig(cls, cal_blob=S.cal_blob("cal_first_drive"), speed_raw=80)


def replay_doc(doc, cls=None):
  fill = bytes.fromhex(doc["init_fill"]) if doc["init_fill"] else None
  return S.replay(S.make_ref(cls, cal_overrides=doc["cal_overrides"], fill=fill), S.dec_inputs(doc["inputs"]))


def test_build_id():
  assert C.BUILD_ID >= 0x08     # 0x08 at 2.5.1; 2.5.2 moved it to 0x09 (test_rev252.test_build_id)


@pytest.mark.parametrize("fn", sorted(f for f in os.listdir(REV25) if f.startswith("ticks_")))
def test_rev25_ticks_reproduced_at_build_7(fn, monkeypatch):
  """With BUILD_ID held at 0x07, 2.5.1 reproduces every 2.5 tick golden byte for byte: the new gate and invariant
  change nothing on a reachable state."""
  monkeypatch.setattr(C, "BUILD_ID", 0x07)
  monkeypatch.setattr(A.AngleRef, "tx_hand_back", lambda self: False)   # revision 2.5.4 hand-back, absent before
  doc = load(fn, REV25)
  assert replay_doc(doc) == doc["expect"]


@pytest.mark.parametrize("fn", sorted(f for f in os.listdir(REV25) if f.startswith("seed_")))
def test_rev25_seed_reproduced_at_build_7(fn, monkeypatch):
  monkeypatch.setattr(C, "BUILD_ID", 0x07)
  doc = load(fn, REV25)
  assert L.replay(doc["cal"], L.dec(doc["inputs"])) == doc["expect"]


@pytest.mark.parametrize("name,flips", [("mode_class_flip", "MODE_FLIPS"), ("flag_flip", "FLAG_FLIPS")])
def test_flip_goldens(name, flips):
  """Each flip is reason 13 on its own call, slot 0, both frames sent; no other call is."""
  ex = load(f"ticks_{name}.json")["expect"]
  ticks = sorted(getattr(S, flips))
  assert [t for t, r in enumerate(ex) if r.get("reason") == C.R_STATE_FAULT] == ticks
  for t in ticks:
    assert ex[t]["slot"] == 0 and "tx_6b2" in ex[t] and "tx_6b3" in ex[t]
    assert A.decode_fast(bytes.fromhex(ex[t]["tx_6b2"]))["reason"] == C.R_STATE_FAULT


@pytest.mark.parametrize("name,cls,err", [("mode_class_flip", NC.StateCheckOnlyAfterMode1, A.SpecError),
                                          ("flag_flip", NC.StateGateModeOnly, A.SpecError),
                                          ("word_poke", NC.NoRefBoundAtUse, A.WidthError),
                                          ("word_poke", NC.RawFaultReason, ValueError)])
def test_old_rules_raise(name, cls, err):
  """The 2.5 gate and the first 2.5.1 gate reach steer() with unchecked words; 2.5's feedback and gate leave a
  corrupted ref_m16 or fault word undefined (D2, D3)."""
  with pytest.raises(err):
    replay_doc(load(f"ticks_{name}.json"), cls)


def test_word_poke_golden():
  """D2: a corrupted ref_m16 in stock mode drops the reference (re-latched later), slot and reason as stock. D3: a
  corrupted fault word on the stock -> angle call is reason 13 with slot 0; on a STANDBY call the STANDBY clears it."""
  doc = load("ticks_word_poke.json")
  ex = doc["expect"]
  assert [t for t, r in enumerate(ex) if r.get("reason") == C.R_STATE_FAULT] == [700]
  assert ex[700]["slot"] == 0 and A.decode_fast(bytes.fromhex(ex[700]["tx_6b2"]))["reason"] == C.R_STATE_FAULT
  ref = S.make_ref(None, cal_overrides=doc["cal_overrides"])
  latched = {}
  for t, inp in enumerate(S.dec_inputs(doc["inputs"])):
    o = ref.tick(inp)
    latched[t] = ref.st("ref_latched")
    if t in (250, 300):
      assert latched[t] == 0 and o["reason"] == C.R_NO_REQUEST and o["mode_class"] == 0
  assert latched[299] == 1 and latched[399] == 1           # re-latched after each drop
  f400 = A.decode_fast(bytes.fromhex(ex[400]["tx_6b2"]))
  assert (f400["reason"], f400["fault"]) == (C.R_NO_REQUEST, 0)
  assert any(r.get("reason") == C.R_STEERING for r in ex[460:600]) and ex[899]["reason"] == C.R_STEERING


def _base(kind):
  r = fd_rig()
  if kind == "stock":
    for _ in range(40):
      r.tick(A.torque_frame(r.nctr(), 0x840))
    return r
  r.arm_and_drive(40, tgt=0)
  if kind == "calbad":
    r.drive(0, cal_poke=DMAX)
    assert r.ref.st("cal_state") == 2
  return r


@pytest.mark.parametrize("kind", ["steer", "stock", "calbad"])
@pytest.mark.parametrize("frame", [False, True])
def test_every_mode_class_byte(kind, frame):
  """mode_class set to each of 0..255 on one call, then 3 calls with DRIVE / torque frames: never raises; 2..255 is
  STATE_FAULT whenever the calibration is valid (stock mode included), CAL_INVALID with slot 0 when it is not."""
  for v in range(256):
    r = _base(kind)
    x = v ^ r.ref.st("mode_class")
    fr = None
    if frame:
      fr = A.torque_frame(r.nctr(), 0x840) if kind == "stock" else A.angle_frame(r.nctr(), C.MODE_DRIVE, 0)
    o = r.tick(fr, poke=[["mode_class", x]] if x else [])
    if v >= 2:
      want = C.R_CAL_INVALID if kind == "calbad" else C.R_STATE_FAULT
      assert o["reason"] == want and o["slot_written"] and o["slot"] == 0, (kind, frame, v, o["reason"])
    if kind == "steer" and v == 0:
      assert o["reason"] == C.R_STATE_FAULT, (frame, o["reason"])        # D1: armed and steering left set
    for _ in range(3):
      r.drive(0) if kind != "stock" else r.tick(A.torque_frame(r.nctr(), 0x840))


@pytest.mark.parametrize("flag", ["armed", "steering"])
@pytest.mark.parametrize("frame", [False, True])
def test_stock_flag_flip_then_drive(flag, frame):
  """D1: armed or steering 0 -> 1 in stock mode is STATE_FAULT on that call; DRIVE frames after it need a STANDBY."""
  r = _base("stock")
  fr = A.angle_frame(r.nctr(), C.MODE_DRIVE, 0) if frame else None
  o = r.tick(fr, poke=[[flag, 1]])
  assert o["reason"] == C.R_STATE_FAULT and o["slot"] == 0
  for _ in range(40):
    o = r.drive(0)
    assert o["reason"] != C.R_STEERING


def test_mode_class_1_to_0_while_armed():
  """D1 (open after the first 2.5.1 gate, an xfail there): a DRIVE frame on the flip call or the next one."""
  for frame_on_flip in (True, False):
    r = _base("steer")
    o = r.tick(A.angle_frame(r.nctr(), C.MODE_DRIVE, 0) if frame_on_flip else None, poke=[["mode_class", 1]])
    assert o["reason"] == C.R_STATE_FAULT
    for _ in range(40):
      assert r.drive(0)["reason"] != C.R_STEERING


def test_entry_live_equals_mode_class_on_reachable_states():
  """At every call entry of every golden: armed or steering set implies mode_class 1 (so entry_live == mode_class 1)."""
  class Probe(A.AngleRef):
    def entry_live(self):
      live = super().entry_live()
      assert live == (self.st("mode_class") == 1), (self.st("mode_class"), self.st("armed"), self.st("steering"))
      return live
  for name in sorted(S.SCENARIOS):
    doc = load(f"ticks_{name}.json")
    if name in ("mode_class_flip", "flag_flip", "word_poke", "state_flip", "garbage_init"):
      continue                            # poked or garbage state: the invariant is what these break on purpose
    replay_doc(doc, Probe)


def test_poke_property():
  """Random state-block corruption over every golden scenario: the spec never steers on words not checked before use on
  that call (no SpecError) and stays defined for every poked value (no WidthError, no ValueError: D2 and D3 fixed);
  the first 2.5.1 gate does raise (the property catches it)."""
  r = PP.run(A.AngleRef, 2)
  assert r["spec_error"] == 0 and r["width_error"] == 0 and r["value_error"] == 0 and r["pokes"] > 300, r
  assert PP.run(NC.StateGateModeOnly, 2)["spec_error"] > 0


def test_reason12_frames_counter0_armed0_fault_may_be_set():
  """R1: a gap call whose own 0x243 is a protocol error still sends counter 0 and ARMED 0, with FAULT 1."""
  r = fd_rig()
  r.arm_and_drive(60, tgt=0)
  o = r.tick(A.angle_frame(r.nctr(), 3, 0), tick_c50=(r.ref.st("tick_c50") + 10) % 50)
  f = A.decode_fast(o["tx_fast"])
  assert (f["reason"], f["ctr"], f["armed"], f["fault"]) == (C.R_CALL_GAP, 0, 0, 1)


def _r10_fault_bits(outs):
  return {A.decode_fast(o["tx_fast"])["fault"] for o in outs
          if o.get("called") and o["tx_pending"] & 1 and A.decode_fast(o["tx_fast"])["reason"] == C.R_CAL_INVALID}


def test_cal_invalid_facts():
  """R3: reason 10 goes out with FAULT 0 in the ordinary case and with FAULT 1 only alongside another latched fault, so
  the receiver latches on the reason alone. ARMED is 0 on every reason-10 frame, and in every golden stream no other
  reason follows the first reason-10 frame (it lasts until the block is re-initialised)."""
  r = fd_rig()
  r.arm_and_drive(60, tgt=0)
  outs = [r.drive(0, cal_poke=DMAX)] + [r.drive(0) for _ in range(30)]
  assert _r10_fault_bits(outs) == {0}
  r = fd_rig()
  r.arm_and_drive(60, tgt=0)
  outs = [r.tick() for _ in range(40)]
  assert r.ref.st("fault") == C.R_STALE
  outs = [r.tick(cal_poke=DMAX)] + [r.tick() for _ in range(12)]
  assert _r10_fault_bits(outs) == {1}
  n = 0
  for fn in sorted(f for f in os.listdir(GOLD) if f.startswith("ticks_")):
    after = False
    for e in load(fn)["expect"]:
      if "tx_6b2" in e:
        f = A.decode_fast(bytes.fromhex(e["tx_6b2"]))
        if f["reason"] == C.R_CAL_INVALID:
          assert f["armed"] == 0, fn
          after = True
          n += 1
        else:
          assert not after, fn
  assert n > 40
