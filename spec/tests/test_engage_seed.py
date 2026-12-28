"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The engage-seed routine: when it shortens stock's 3 s before LKAS engages, and that it leaves them alone otherwise.
"""
import random

import pytest

import engage_seed as ES
from helpers import A, C, Model

SEEDED = C.DEB_LIMIT - 50           # seed_n is 50 ticks, 0.2 s


class Stop:
  """The controller and the routine, called in stock's order: the routine first. Stock's state and counter are set here."""

  def __init__(self):
    self.ref = Model("R-S1")
    self.seed = ES.EngageSeed(self.ref)
    self.t = self.ctr = 0
    self.counter = 0

  def tick(self, state, speed, frame=True, **inputs):
    """One tick. A frame comes on every second one. Returns what the routine did."""
    self.t += 1
    fr = None
    if frame and self.t % 2 == 0:
      self.ctr = (self.ctr + 1) & 0xF
      fr = A.angle_frame(self.ctr, C.MODE_STANDBY, 0)
    inp = dict(A.default_inputs(), lk_state=state, speed_raw=speed, frame=fr, **inputs)
    got = {}

    def routine(mem):
      mem.wr(C.DEB_CTR, "u16", self.counter)
      got.update(self.seed.tick(speed))
      self.counter = mem.rd(C.DEB_CTR, "u16")
    self.ref.tick(inp, pre=routine)
    return got

  def until_the_stop(self):
    """The reference is found, the car drives with LKAS on and stops: stock ends LKAS under 0.5 km/h."""
    for _ in range(40):
      self.tick(6, 20)
    self.tick(6, 0)
    for _ in range(20):
      assert self.tick(3, 0)["why"] == "speed"


def test_after_a_stop_the_counter_starts_near_its_end():
  s = Stop()
  s.until_the_stop()
  got = s.tick(3, C.GATE_SPEED_MIN)
  assert got == {"why": "seed", "wrote": SEEDED, "writes": [(C.DEB_CTR, 2)]} and SEEDED == 700
  assert s.tick(3, 4)["why"] == "counter"               # stock counts on from there, it is not set again
  s.counter = 0                                         # stock's gate saw a miss
  assert s.tick(3, 4)["why"] == "seed"


@pytest.mark.parametrize("why,change", [
  ("speed", {"speed": 1}), ("speed", {"speed": 361}), ("state", {"state": 2}), ("speed_bad", {"speed_bad": 1})])
def test_one_condition_missing(why, change):
  s = Stop()
  s.until_the_stop()
  assert s.tick(**{"state": 3, "speed": 4, **change}) == {"why": why, "wrote": None, "writes": []}


def test_an_end_of_another_kind_keeps_stocks_delay():
  """LKAS ended while the car was moving: the driver, message 0x211 or the camera."""
  s = Stop()
  for _ in range(40):
    s.tick(6, 20)
  assert all(s.tick(3, 20)["why"] == "no_stop" for _ in range(20))


def test_it_needs_fresh_angle_frames():
  s = Stop()
  s.until_the_stop()
  for _ in range(C.SEED_FRESH_TICKS + 2):
    s.tick(3, 0, frame=False)
  assert s.tick(3, 4, frame=False)["why"] == "stale_frames"


def test_it_needs_the_controllers_permit():
  """Both words of the pair, and a controller that has run."""
  for name, why in (("permit", "permit"), ("permit_cmp", "permit"), ("magic", "main_magic")):
    s = Stop()
    s.until_the_stop()
    off, kind = C.STATE_FIELDS[name]
    s.seed.flip = (C.STATE_BASE + off, kind, 1)
    assert s.tick(3, 4)["why"] == why


def test_a_damaged_block_or_a_missed_tick_starts_over():
  for off in range(C.SEED_USED):
    s = Stop()
    s.until_the_stop()
    a = C.SEED_BASE + off
    s.ref.mem.wr(a, "u8", s.ref.mem.rd(a, "u8") ^ 1)
    assert s.tick(3, 4) == {"why": "init", "wrote": None, "writes": []}
  s = Stop()
  s.until_the_stop()
  s.seed.flip = (C.TICK_C50, "u16", 1)
  assert s.tick(3, 4)["why"] in ("frames", "stale_frames")


def test_it_never_lowers_the_counter_and_writes_nothing_else():
  rng = random.Random(0x5E)
  s, seeded = Stop(), 0
  for _ in range(4000):
    s.counter = rng.choice((0, 0, rng.randrange(751)))
    before = s.counter
    got = s.tick(rng.choice((3, 3, 3, 6, rng.randrange(8))), rng.choice((0, 0, 4, 30, 361)), frame=rng.random() < 0.95)
    assert got["writes"] in ([], [(C.DEB_CTR, 2)]) and s.counter in (before, SEEDED) and s.counter >= before
    seeded += got["why"] == "seed"
  assert seeded > 50
