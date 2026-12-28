"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The slew monitor in front of the slot (slew_ok, slew_ok_v6): the step it allows, and its own look at the envelope.
"""
import json
import os
import random
import struct

import pytest

import make_golden as G
import scenarios as S
from helpers import A, C, HIGH, NAMES, STEER, IdealWheel, Model, cal_of, set_state


def monitor(name=HIGH, set_id=5, speed=100, theta16=0, last=0):
  """A model with just what the monitor reads. The envelope counts, as above 40 km/h."""
  ref = Model(name)
  set_state(ref, set_id=set_id, theta16=theta16, mon_slot=last, v6f=C.V6F_ON)
  ref.mem.wr(C.SPEED, "s16", speed)
  return ref


# ---- the step -------------------------------------------------------------------------------------------------------
def test_the_largest_step():
  """A step times G up to 5296 passes and one more is refused, at every speed, from any last slot, in both directions."""
  for speed in (0, 40, 41, 42, 62, 82, 87, 92, 107, 122, 142, 162, 202, 242, 600):
    for g in (64, 344, 4096):
      d = 5296 // g
      for last in (0, 37, -37):
        ref = monitor(speed=speed, last=last)
        for s in (last + d, last + d + 1, last - d, last - d - 1):
          if s == 0 or 0 < s <= last or last <= s < 0:
            continue
          assert ref.slew_ok_v6(s, g) == (min(abs(s - last), abs(s)) * g <= 5296), (speed, g, last, s)
  for speed in (-1, 0, 1, 2, 600, 601, 32767, -32768):
    ref = monitor(speed=speed)
    assert ref.slew_ok_v6(5296 // 64, 64) and not ref.slew_ok_v6(5296 // 64 + 1, 64)


def test_the_step_on_every_set_and_the_range_of_g():
  for set_id in range(C.SET_MAX + 1):
    ref = monitor(set_id=set_id)
    assert ref.slew_ok_v6(C.MON_LIM // 64, 64) and not ref.slew_ok_v6(C.MON_LIM // 64 + 1, 64)
  for g, ok in ((63, False), (64, True), (4096, True), (4097, False)):
    ref = monitor()
    assert ref.slew_ok_v6(1, g) == ok and ref.slew_ok_v6(-1, g) == ok
  ref = monitor(last=50)
  ref.set("mon_cmp", 0)                 # the last slot does not fit its complement: only 0 is right
  assert not ref.slew_ok_v6(10, 344) and ref.slew_ok_v6(0, 344)


@pytest.mark.parametrize("case", sorted(G.CASES))
def test_recorded_steps(case, monkeypatch):
  """The recorded drives of golden/: in each, a step just inside the limit and one just outside, in both directions. The
  model still gives what was recorded, and the drives still are what make_golden.py makes. A monitor with a limit too
  high, by a little or by a lot, is caught at the first step that should have been refused."""
  d = json.load(open(G.path_of(case)))
  assert json.loads(json.dumps(G.doc(case))) == d
  assert sorted((k["kind"], k["sign"]) for k in d["pokes"]) == [("allow", -1), ("allow", 1), ("refuse", -1), ("refuse", 1)]
  for k in d["pokes"]:
    assert k["step_x_g"] <= k["row"] if k["kind"] == "allow" else k["row"] < k["step_x_g"] <= k["row"] + 1024
    assert (d["expect"][k["tick"]]["reason"], d["expect"][k["tick"]]["slot"]) == (k["reason"], k["slot"])
  first = min(k["tick"] for k in d["pokes"] if k["kind"] == "refuse")
  limit, slew_ok = C.MON_LIM, A.AngleRef.slew_ok

  def widened(new):
    def f(self, s, g):                  # only for the monitor: the output check reads MON_LIM too
      C.MON_LIM = new
      try:
        return slew_ok(self, s, g)
      finally:
        C.MON_LIM = limit
    return f
  for new in (limit + 1024, 16 << 10):
    monkeypatch.setattr(A.AngleRef, "slew_ok", widened(new))
    got = S.replay(S.make_ref(d["cal_overrides"]), S.dec_inputs(d["inputs"]))
    wrong = [t for t, (g, w) in enumerate(zip(got, d["expect"])) if g != w]
    assert wrong and wrong[0] == first and d["expect"][first]["reason"] == C.R_SLEW != got[first]["reason"]


# ---- its look at the envelope ---------------------------------------------------------------------------------------
def test_no_outward_step_past_the_envelope():
  """Outward and more than 1 deg past the envelope's end: refused, and reported. Inward at any angle, or with V6F_ON off:
  allowed. The envelope is the monitor's own; the law's words for it don't matter."""
  cal, _ = cal_of(HIGH)
  for speed in (40, 82, 200, 600):
    vm = min(max(speed - 2, 80), 596)
    lim = min(max(cal["clamp_row"][vm], cal["clamp_row"][vm + 4]) * 16, cal["cap_a"])
    end = lim + max(lim >> 4, 240)
    first = -(-(end + 160) // 10)       # the smallest angle that is refused, 1/16 deg
    for sign in (1, -1):
      for angle, refused in ((first, True), (first - 1, False)):
        for words in ({}, dict(env_k=0, env_z=0), dict(env_k=0xFFFF, env_z=0x7FFFFFFF)):
          ref = monitor(speed=speed, theta16=-sign * angle)
          set_state(ref, v6f=0, **words)
          assert ref.slew_ok_v6(sign, 344) and ref.st("v6f") == 0
          ref.set("v6f", C.V6F_ON)
          assert ref.slew_ok_v6(sign, 344) == (not refused), (speed, sign, angle)
          assert bool(ref.st("v6f") & C.V6F_TWIN) == refused
      ref = monitor(speed=speed, theta16=sign * (first + 500))
      assert ref.slew_ok_v6(sign, 344) and ref.st("v6f") & C.V6F_TWIN == 0
  ref = monitor(speed=40, theta16=-30000)
  ref.set("v6f", 0)
  assert not ref.slew_ok_v6(1, 5000) and ref.st("v6f") == 0         # G out of range: refused, for that reason
  for set_id in range(C.SET_MAX + 1):
    ref = monitor(set_id=set_id, speed=40, theta16=-30000)
    assert ref.slew_ok_v6(1, 344) == (set_id == 0) and bool(ref.st("v6f") & C.V6F_TWIN) == (set_id != 0), set_id


def test_the_envelope_has_no_torque_where_the_monitor_refuses():
  """The law steers by the angle with its trim, the monitor looks at the angle without it. At the first angle the monitor
  refuses, with the trim pulling fully inward, the law's envelope gives 0 already. 1/16 deg closer the monitor allows."""
  cal, c6 = cal_of(HIGH)
  end = c6["v_end"]
  for v in (77, 79, 80, 82, 120, 200, end - 1, end, end + C.SEAM_OFF - 1):
    for speed in (v + 2, v + 1, v):     # the speed may have changed by 2 since the law read it
      vm = max(speed - 2, 80)
      lim = min(cal["clamp_row"][max(v, 80)] * 16, cal["cap_a"])
      widest = max(C.clamp_edge(cal, vm), C.clamp_edge(cal, vm + C.SEAM_LAG))
      assert lim + max(lim >> 4, 240) <= widest
      first = -(-(widest + 160) // 10)
      for sign in (1, -1):
        ref = monitor(speed=speed, theta16=-sign * first)
        ref.envelope(lim)
        assert not ref.slew_ok_v6(sign, 344)
        theta_a = -sign * (first * 10 - 160)
        ref.taper_v6(theta_a)
        assert ref.st("env_w") == (0xFFFFFFFF if theta_a < 0 else 0)            # gain 0
        assert monitor(speed=speed, theta16=-sign * (first - 1)).slew_ok_v6(sign, 344)


def test_the_monitor_reads_no_word_of_the_law():
  """Its verdicts don't change with the speed axis, its reciprocals, the whole raised limit block and the law's state
  words overwritten."""
  rng = random.Random(63)
  cases = [(rng.choice((40, 82, 200, 600)), rng.randrange(-3000, 3000), rng.randrange(-200, 200),
            rng.randrange(-400, 400), rng.choice((64, 344, 4096))) for _ in range(400)]

  def verdicts(wreck):
    out = []
    for speed, theta16, last, s, g in cases:
      ref = monitor(speed=speed, theta16=theta16, last=last)
      if wreck:
        struct.pack_into(">6i", ref.cal.blob, C.CAL_OFFSETS["spd_axis"][0], *(7 * i + 3 for i in range(6)))
        struct.pack_into(">5i", ref.cal.blob, C.CAL_OFFSETS["spd_recip_q16"][0], *[99] * 5)
        ref.cal6[:] = bytes(C.CAL6_LENGTH)
        set_state(ref, rl_slot=9999, rl_rel_slot=1, ginv=1, env_z=-5, env_k=3, rel_x=3, slot_consumed=1234, c6_ok=0)
      out.append(ref.slew_ok_v6(s, g))
    return out
  assert verdicts(False) == verdicts(True)


@pytest.mark.parametrize("name", NAMES)
def test_the_monitor_never_trips_on_a_sound_law(name):
  """Random speeds and targets, also far past the clamp, with a wheel that follows: never a refusal, although the wheel
  gets into the envelope's fade."""
  rng = random.Random(sum(map(ord, name)))
  refused = faded = steered = 0
  for trial in range(6):
    rig = IdealWheel(name)
    v, tgt = rng.randrange(20, 400), 0
    rig.engage(speed=v)
    for k in range(700):
      v = min(600, max(0, v + rng.choice((-1, 0, 0, 1))))
      if k % 70 == 0:
        tgt = rng.choice((0, 300, -300, 4000, -4000, 900))
      o = rig.tick(tgt=tgt, speed=v)
      assert o["reason"] != C.R_SLEW, (name, trial, k)
      refused += bool(rig.st("v6f") & C.V6F_TWIN)
      faded += bool(rig.st("v6f") & C.V6F_ZONE)
      steered += o["reason"] == STEER
  assert refused == 0 and steered > 1000
  assert faded > 0 or name == "K-S0"
