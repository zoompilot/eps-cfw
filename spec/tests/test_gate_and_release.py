"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

When a run may start, and how the output goes to 0 after its end: within REL_TICKS_MAX ticks (216, 0.86 s) from anywhere.
"""
import random

import numpy as np
import pytest

from helpers import A, C, HIGH, NAMES, STEER, HeldWheel, Model, cal_of, set_state


def step_of(g, units):
  """The slot step for `units` output units per tick at gain G, rounded up."""
  return (units * ((1 << 24) // g) + (1 << 14) - 1) >> 14


def is_fast(m):
  """The threshold of the fast step on |slot| x G."""
  return m > 1728 << 10


def ticks_to_zero(h, speed):
  n = 0
  while h.ref.mem.rd(C.SLOT, "s16") != 0:
    assert h.standby(speed)["reason"] != C.R_SLEW
    n += 1
    assert n < 400
  return n


# ---- the bound ------------------------------------------------------------------------------------------------------
def test_every_slot_is_released_in_time():
  """8 units per tick, 9 above 1728 units: at most 216 ticks from every slot up to 1944 units, for every G. That covers
  the largest ceiling and the largest table word. It would not hold with 8 throughout, nor from 1945 units on, nor with
  the threshold taken from the rounded product."""
  def worst(fast_step, over=is_fast):
    n = 0
    for g in range(C.MON_G_MIN, C.MON_G_MAX + 1):
      s = np.arange(1, min((1944 << 10) // g, 32768) + 1, dtype=np.int64)
      n = max(n, int((-(-s // np.where(over(s * g), step_of(g, fast_step), step_of(g, 8)))).max()))
    return n
  assert C.CAL_BOUNDS["g_min"][0] >= C.MON_G_MIN and C.CAL_BOUNDS["g_max"][1] <= C.MON_G_MAX
  assert C.REL_FAST_D == 9 and C.REL_FAST_D * C.REL_TICKS_MAX == 1944
  assert 1944 >= max(max(C.ROM_R_VALS), max(cal_of("R-S1")[1]["ceil6"]))
  assert worst(9) == C.REL_TICKS_MAX == 216
  assert worst(8) > 216 and -(-1945 // 9) == 217
  assert worst(9, lambda m: (m >> 10) > 1728) > 216


@pytest.mark.parametrize("name", ["R-S1", HIGH])
def test_release_while_the_speed_changes(name):
  """Steering at the limit while the speed runs from 120 down to 10 km/h and back, 0.5 km/h per tick, and released at
  points along the way."""
  speeds = list(range(240, 19, -1)) + list(range(20, 241))
  worst = 0
  for cut in range(0, len(speeds), 23):
    h = HeldWheel(name)
    h.engage(speeds[0], n=40)
    for v in speeds[:cut]:
      if h.drive(v)["reason"] != STEER:
        break
    n = ticks_to_zero(h, speeds[min(cut, len(speeds) - 1)])
    worst = max(worst, n)
    assert n <= C.REL_TICKS_MAX, (cut, n)
  assert worst > 150                    # the slots were large ones


def watch_the_step(h, seen):
  """Check on every call of g_ok_v6: above 1728 units rel_x is 3 and the step 9; it stays 3 until the slot is 0, and is 0
  there."""
  real = h.ref.g_ok_v6

  def checked():
    was, s, g = h.st("rel_x"), h.st("slot_consumed"), h.ref.rd(C.G_ADDR, "s16")
    if not real():
      return False
    x = h.st("rel_x")
    assert x == (0 if s == 0 else 3 if is_fast(abs(s) * g) else was), (s, g, was, x)
    if h.st("rl_rel_slot") != 0:
      assert h.st("rl_rel_slot") == step_of(g, 9 if x == 3 else 8)
    seen["fast" if x == 3 else "slow"] += 1
    return True
  h.ref.g_ok_v6 = checked


def test_release_after_random_drives():
  """Random speeds and targets with the wheel held, on every calibration, released anywhere: at most 216 ticks. Only HIGH
  below 6 km/h, after a long pull, gets above 1728 units."""
  rng = random.Random(611)
  seen = {"fast": 0, "slow": 0}
  for trial in range(24):
    name = (NAMES + (HIGH,))[trial % 4]
    high = name == HIGH
    v_max = 12 if high else 600
    h = HeldWheel(name)
    watch_the_step(h, seen)
    v = rng.randrange(0, v_max + (not high))
    h.engage(v, n=5)
    tgt = 2000 if high else 300
    for k in range(rng.randrange(330, 460) if high else rng.randrange(50, 400)):
      v = min(v_max, max(0, v + rng.choice((-1, 0, 1))))
      if k % 40 == 0 and (not high or k > 400):
        tgt = rng.choice((300, -300, 50, 0, 2000, -2000))
      if h.drive(v, tgt)["reason"] != STEER:
        break
    assert ticks_to_zero(h, v) <= 216
  assert seen["fast"] > 100 and seen["slow"] > 100


# ---- the choice of the step -----------------------------------------------------------------------------------------
def test_the_release_step_at_its_threshold():
  """rel_x and the step at both sides of 1728 units, for both signs and every value of rel_x: 0 at slot 0, 3 above the
  threshold, else unchanged. 3 releases at 9 units per tick, 4 at 6, anything else at 8."""
  ref = Model()
  for g in (128, 200, 344, 768, 777, 1024):
    at = (1728 << 10) // g
    for slot in (0, 1, -5, at, -at, at + 1, -at - 1, 32767, -32768):
      for was in range(256) if g == 344 else (0, 1, 2, 3, 4, 7, 0x43, 0xFF):
        ref.mem.wr(C.G_ADDR, "s16", g)
        set_state(ref, rel_x=was, slot_consumed=slot)
        assert ref.g_ok_v6()
        x = 0 if slot == 0 else 3 if is_fast(min(abs(slot), 32767) * g) else was
        assert ref.st("rel_x") == x, (g, slot, was)
        assert ref.st("rl_rel_slot") == step_of(g, {3: 9, 4: 6}.get(x, 8))
  ref.mem.wr(C.G_ADDR, "s16", 5000)     # outside g_min..g_max: refused before anything is written
  set_state(ref, rel_x=3, slot_consumed=0)
  assert not ref.g_ok_v6() and ref.st("rel_x") == 3


def test_one_flipped_bit_does_not_change_the_release():
  """Only the value 3 asks for the fast step, so no single bit flipped in a 0 does."""
  def run(rel_x):
    h = HeldWheel("R-S1")
    h.engage(20, n=300)
    assert h.st("rel_x") == 0
    h.ref.set("rel_x", rel_x)
    return ticks_to_zero(h, 20)
  base = run(0)
  assert 150 < base <= 216 and all(run(1 << b) == base for b in range(8)) and run(3) < base


def test_the_slow_step_after_the_far_counter():
  """After an end by FAR the release runs at 6 units per tick. A tick that steers drops the mark. From REL_S_MAX, the
  largest torque FAR sets it for, it still ends in time."""
  ref = Model("R-S1")
  ref.mem.wr(C.G_ADDR, "s16", 344)

  def step(rel_x, steering, slot=900):
    set_state(ref, cal_state=1, steering=steering, slot_consumed=slot, rel_x=rel_x)
    assert ref.g_ok_v6()
    return ref.st("rl_rel_slot"), ref.st("rel_x")
  assert step(0, 0) == (step_of(344, 8), 0) and step(4, 0) == (step_of(344, 6), 4) and step(3, 0) == (step_of(344, 9), 3)
  assert step(4, 1) == (step_of(344, 8), 0)
  s, n = (1296 << 10) // 344, 0
  while s > 0:
    s, n = s - step(4, 0, s)[0], n + 1
  assert n <= C.REL_TICKS_MAX == 216 and C.REL_S_MAX == 6 * 216


# ---- taking over stock's slot ---------------------------------------------------------------------------------------
def take_over(name, slot, g=344, plain=False):
  """From a slot stock left behind at 15 km/h: (ticks to 0, rel_x after the first, the slots). plain: with g_ok alone,
  which knows only the step of 8."""
  h = HeldWheel(name)
  if plain:
    h.ref.g_ok_v6 = h.ref.g_ok
  for _ in range(30):
    h.tick(speed_raw=30, slot_entry=slot, G=g)
  assert h.st("slot_consumed") == slot and h.st("rel_x") == 0
  slots, first = [], None
  while not slots or slots[-1] != 0:
    h.tick(C.MODE_STANDBY, 0, speed_raw=30, G=g)
    first = h.st("rel_x") if first is None else first
    slots.append(h.ref.mem.rd(C.SLOT, "s16"))
    assert len(slots) < 400
  return len(slots), first, slots


@pytest.mark.parametrize("name", ["R-S1", HIGH])
def test_release_of_a_slot_stock_left(name):
  """The first angle frame finds stock's own slot. Any slot up to 1944 units is at 0 in time, with both signs; with the
  step of 8 alone the largest would not be. Stock itself never writes more than 512 (0x565F4)."""
  n, rel_x, _ = take_over(name, 5786)                 # 1944 units at G 344
  assert rel_x == 3 and n <= 216
  n, rel_x, _ = take_over(name, 5786, plain=True)
  assert rel_x == 0 and n > 216
  for units in (1728, 1729, 1850, 1851, 1887, 1888, 1943, 1944):
    for sign in (1, -1):
      slot = sign * ((units << 10) // 344)
      n, rel_x, _ = take_over(name, slot)
      assert n <= 216 and rel_x == (3 if is_fast(abs(slot) * 344) else 0), (units, sign, n)
  for sign in (1, -1):
    for g in (344, 1024):
      n, rel_x, _ = take_over(name, sign * 512, g=g)
      assert rel_x == 0 and n <= 216


def test_release_up_to_1728_units_is_g_oks():
  """Up to the threshold g_ok_v6 releases tick for tick as g_ok alone."""
  for units in (100, 862, 1500, 1728):
    slot = (units << 10) // 344
    a, b = take_over("K-S0", slot), take_over("K-S0", slot, plain=True)
    assert a[1] == 0 and a[2] == b[2]


def test_stock_mode_clears_an_old_rel_x():
  """A 3 left from an earlier release may not wait in stock mode and speed up a later one from a small slot. Put back on
  the last tick of stock mode, it would."""
  def step(put_back):
    h = HeldWheel("R-S1")
    h.ref.set("rel_x", 3)
    for _ in range(30):
      h.tick(speed_raw=30, slot_entry=400, G=344)
    assert h.st("rel_x") == 0
    if put_back:
      h.ref.set("rel_x", 3)
    h.tick(C.MODE_STANDBY, 0, speed_raw=30, G=344)
    return h.st("rl_rel_slot")
  assert step(False) == step_of(344, 8) and step(True) == step_of(344, 9)


# ---- the word that points to the clamp ------------------------------------------------------------------------------
def test_a_wrong_clamp_word_keeps_it_from_engaging():
  """The flash word at 0x4E114 points to the angle clamp. With any one bit wrong, with 0, or with the address of other
  code, every tick says CAL_INVALID and the slot stays 0. With the right word the same frames steer."""
  def drive(word):
    h = HeldWheel("R-S1")
    h.ref.clamp_word = word
    for _ in range(6):
      h.standby(100)
    return h, {h.drive(100, 20)["reason"] for _ in range(40)}
  for word in [C.R1T_ORG ^ (1 << k) for k in range(32)] + [0, 0x57674, 0x4D3E4]:
    h, reasons = drive(word)
    assert reasons == {C.R_CAL_INVALID} and h.st("slot_consumed") == 0 and not h.st("steering"), (hex(word), reasons)
  h, reasons = drive(C.R1T_ORG)
  assert STEER in reasons and h.st("steering")


def test_a_clamp_word_that_fails_while_steering():
  """It is checked only at the start of a run. Damaged in the middle of one, nothing changes until the slot is back at
  0, so no torque is cut off; the next run is refused."""
  def run(word):
    h = HeldWheel("R-S1")
    h.engage(100, n=60)
    h.ref.clamp_word = word
    trace = [(h.drive(100)["reason"], h.st("slot_consumed")) for _ in range(20)]
    while h.st("slot_consumed") != 0:
      trace.append((h.standby(100)["reason"], h.st("slot_consumed")))
    return trace, {h.drive(100, 20)["reason"] for _ in range(40)}
  bad, good = run(C.R1T_ORG ^ 4), run(C.R1T_ORG)
  assert bad[0] == good[0] and len(bad[0]) > 60 and bad[1] == {C.R_CAL_INVALID} and STEER in good[1]


# ---- the switch of the raised limit's monitors ----------------------------------------------------------------------
def test_v6_switch():
  """V6F_ON goes on at 40.0 km/h and, in a run, off only below 38.5. Not steering, it goes off right below 40.0. Past the
  end of the raise it goes off 5 km/h above it, and on again 1.5 km/h lower. Without the gap between on and off the run
  at 39.5 km/h would lose it."""
  end = cal_of("R-S1")[1]["v_end"]

  def states(speeds, steer=True):
    h, out = HeldWheel("R-S1"), []
    h.engage(speeds[0], tgt=0, n=20)
    for v in speeds:
      o = h.drive(v, 0) if steer else h.standby(v)
      assert not steer or o["reason"] == STEER
      out.append(bool(h.st("v6f") & C.V6F_ON))
    return out
  assert states((79, 80, 79, 78, 77, 76, 77, 79, 80)) == [False, True, True, True, True, False, False, False, True]
  assert states((80, 79, 80), steer=False)[1:] == [False, True]
  assert states([end + d for d in (0, 9, 10, 9, 8, 7, 6)]) == [True, True, False, False, False, False, True]
  gap = C.GAP_V_RAW
  try:
    C.GAP_V_RAW = C.FAR_V_RAW
    assert states((80, 79)) == [True, False]
  finally:
    C.GAP_V_RAW = gap
