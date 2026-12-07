"""Revision 2.5 negative controls for the engage-seed routine: each mutant weakens one rule of engage_seed.py (or the
permit), and the detectors (the seed goldens, the unit tests and a handful of the fallback flips of test_rev25) must
catch every one. A mutant nobody catches means a rule the tests do not pin."""
import contextlib
import json
import os

import pytest

import angle_ref_mazda as A
import engage_seed as ES
import lkas_model as L
import test_rev25 as T
from scenarios import C

GOLD = T.GOLD


@contextlib.contextmanager
def patch(obj, name, value):
  old = obj.__dict__[name] if isinstance(obj, type) else getattr(obj, name)
  setattr(obj, name, value)
  try:
    yield
  finally:
    setattr(obj, name, old)


_decide = ES.EngageSeed.decide
_tick = ES.EngageSeed._tick


def _skip(why):
  """decide() with one condition removed: re-run it with that check forced to pass."""
  def decide(self, state, speed, good, age):
    r = _decide(self, state, speed, good, age)
    if r == why:
      if why == "no_stop":
        self.put("stop", 1)
      elif why in ("frames", "stale_frames"):
        good, age = C.SEED_K_FRAMES, 0
      elif why == "speed_bad":
        self._snap[(C.SPEED_BAD, "u8")] = 0
      elif why == "f211":
        for a in C.F211:
          self._snap[(a, "u8")] = 0
      elif why == "main_magic":
        self._snap[(C.STATE_BASE + C.STATE_FIELDS["magic"][0], "u32")] = C.STATE_MAGIC
      elif why == "permit":
        self._snap[(C.STATE_BASE + C.STATE_FIELDS["permit"][0], "u16")] = C.SEED_PERMIT_YES
        self._snap[(C.STATE_BASE + C.STATE_FIELDS["permit_cmp"][0], "u16")] = ~C.SEED_PERMIT_YES & 0xFFFF
      elif why == "counter":
        self._snap[(C.DEB_CTR, "u16")] = 0
      else:
        return r
      r = _decide(self, state, speed, good, age)
    return r
  return lambda: patch(ES.EngageSeed, "decide", decide)


def _low_value():
  def tick(self, speed):
    why, val = _tick(self, speed)
    if why == "seed":
      self.mem.wr(C.DEB_CTR, "u16", val + 1)          # one tick shorter than N
      val += 1
    return why, val
  return patch(ES.EngageSeed, "_tick", tick)


def _no_pair_check():
  return patch(ES.EngageSeed, "block_ok", lambda self: self.get("magic")[0] == C.SEED_MAGIC)


def _latch_never_cleared():
  def tick(self, speed):
    was = self.get("stop")[0] if self.block_ok() else 0
    why, val = _tick(self, speed)
    if was == 1 and self.block_ok():
      self.put("stop", 1)
    return why, val
  return patch(ES.EngageSeed, "_tick", tick)


def _no_continuity():
  def tick(self, speed):
    if self.block_ok():
      p = self.get("c50")[0]
      if p != 0xFFFF:
        self._snap[(C.TICK_C50, "u16")] = C.TICK_C50_PERIOD - 1 if p == 0 else p - 1
    return _tick(self, speed)
  return patch(ES.EngageSeed, "_tick", tick)


def _permit_always():
  return patch(A.AngleRef, "permit_now", lambda self: self.st("magic") == C.STATE_MAGIC)


MUTANTS = {
  "no_stop_latch": _skip("no_stop"),
  "no_frames": _skip("frames"),
  "no_freshness": _skip("stale_frames"),
  "no_speed_bad": _skip("speed_bad"),
  "no_f211": _skip("f211"),
  "no_main_magic": _skip("main_magic"),
  "no_permit_check": _skip("permit"),
  "no_counter_check": _skip("counter"),
  "value_too_low": _low_value,
  "no_pair_check": _no_pair_check,
  "latch_never_cleared": _latch_never_cleared,
  "no_continuity": _no_continuity,
  "permit_always": _permit_always,
}


def detectors():
  """Names of the checks that fail under the current code."""
  failed = []
  for fn in T.seed_docs():
    doc = json.load(open(os.path.join(GOLD, fn)))
    if L.replay(doc["cal"], L.dec(doc["inputs"])) != doc["expect"]:
      failed.append(fn)
  for name in ("test_unit_seed_and_conditions", "test_unit_frames_and_freshness", "test_unit_continuity",
               "test_unit_latch", "test_unit_off_and_magic"):
    try:
      getattr(T, name)()
    except AssertionError:
      failed.append(name)
  recs, ts = _base()
  for f in ("permit", "magic"):
    _, r = T._run(lambda t, f=f: {"seed_flip": (C.STATE_BASE + C.STATE_FIELDS[f][0], C.STATE_FIELDS[f][1], 1)}
                  if t == ts else None)
    if r[ts]["seed"]["wrote"] is not None:
      failed.append(f"flip_{f}")
  _, r = T._run(lambda t: {"seed_poke": [[0x06, 0x01]]} if t == SSPRE() else None)   # stop latch complement
  if any(x["seed"]["wrote"] is not None for x in r):
    failed.append("flip_block")
  return failed


def SSPRE():
  return T.SS.PRE + T.SS.DECEL + 100


_BASE = {}


def _base():
  if not _BASE:
    _, recs = T._run(None)
    _BASE["v"] = (recs, next(r["t"] for r in recs if r["seed"]["wrote"] is not None))
  return _BASE["v"]


def test_detectors_pass_on_the_spec():
  assert detectors() == []


@pytest.mark.parametrize("name", sorted(MUTANTS))
def test_mutant_killed(name):
  with MUTANTS[name]():
    assert detectors() != [], name
