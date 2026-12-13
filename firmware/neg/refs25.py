"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

WP6 revision 2.5 negative controls: the reference side of the controls the spec has no class for. Harness only, not
the spec. Each is the spec (angle_ref_mazda.AngleRef or engage_seed.EngageSeed) with exactly the one change its C
control (neg/apply.py) makes, so ticks.py / seed_unit.py can show that control build equals its intended mutation.

Main side (ticks.py --ref NAME looks here after the spec's negative_controls.py):
  NoGapDisarm25  the 2.5 gap_disarm dropped (tests/rev24compat.py "gaparm" off, as a class)
  PermitAlways   permit whenever the magic is set (tests/test_seed_controls.py "permit_always", as a class)

Seed side (--seed-ref NAME): a name in the spec's tests/test_seed_controls.MUTANTS is applied as the spec's own patch
for the whole run (seed_ref() below); otherwise a class here:
  SeedSkipNone   the copy of EngageSeed._tick / decide below with nothing changed: the self-check that the copy is
                 the spec (must give 0 mismatches against the real build and against the spec)
  SeedNoNPair, SeedNoNRange, SeedNoState, SeedNoSpeed, SeedNoCounter   one decide() condition removed
                 (SeedNoCounter replaces the spec's MUTANTS["no_counter_check"], which re-decides with DEB_CTR = 0 and
                 so still refuses at seed_n 750, where 750 - n = 0; the C control writes 0 there every tick)
  SeedAnyFrame   any good frame (torque frames included) counts toward the K angle frames ("seed in stock mode")
The copy keeps the spec's order of reads and writes and its arithmetic (with n_range removed, seed_n > 750 makes
750 - n negative, so the counter check refuses, in the C as here; a write therefore always has 0 < value <= 750).
"""
import contextlib

import angle_ref_mazda as A
import consts as C
import engage_seed as ES


class NoGapDisarm25(A.AngleRef):
  def gap_disarm(self):
    pass


class PermitAlways(A.AngleRef):
  def permit_now(self):
    return self.st("magic") == C.STATE_MAGIC


class _SeedCopy(ES.EngageSeed):
  SKIP = ()
  ANY_FRAME = False

  def _tick(self, speed):
    if not self.block_ok():
      self.init_block()
      self.put("c50", self.rd(C.TICK_C50, "u16"))
      return "init", None
    c50 = self.rd(C.TICK_C50, "u16")
    p_c50 = self.get("c50")[0]
    want = C.TICK_C50_PERIOD - 1 if p_c50 == 0 else p_c50 - 1
    if p_c50 == 0xFFFF or c50 != want:
      self.put("good", 0)
      self.put("age", C.SEED_CNT_MAX)
    self.put("c50", c50)
    rx, err, ctr = self.rd(C.P_RX, "u8"), self.rd(C.P_ERR, "u8"), self.rd(C.P_CTR, "u8")
    good, age = self.get("good")[0], self.get("age")[0]
    if rx & C.P_RX_NEW:
      ok = (err & (C.P_ERR_CHECKSUM | C.P_ERR_CTR_REPEAT)) == 0 and ctr != self.get("last_ctr")[0]
      if ok:
        self.put("last_ctr", ctr)
      p8 = self.rd(C.P_P8, "u16")
      angle = (ok and self.rd(C.P_REQ, "u16") == C.REQ_ZERO and (p8 >> 8) == C.MARKER
               and ((p8 >> 6) & 3) in (C.MODE_STANDBY, C.MODE_DRIVE) and ((p8 >> 2) & 0xF) == 0
               and self.rd(C.P_PC, "u8") == 0)
      if self.ANY_FRAME:
        angle = ok
      if angle:
        good, age = min(good + 1, C.SEED_CNT_MAX), 0
      else:
        good, age = 0, min(age + 1, C.SEED_CNT_MAX)
    else:
      age = min(age + 1, C.SEED_CNT_MAX)
    self.put("good", good)
    self.put("age", age)
    state = self.rd(C.LK_STATE, "u8")
    if state == 6:
      self.put("stop", 1 if speed < C.DROP_SPEED else 0)
    why = self.decide(state, speed, good, age)
    if why != "seed":
      return why, None
    val = C.DEB_LIMIT - self.cal.u16("seed_n", 0)
    self.mem.wr(C.DEB_CTR, "u16", val)
    self.put("count", (self.get("count")[0] + 1) & 0xFFFF)
    return "seed", val

  def decide(self, state, speed, good, age):
    sk = self.SKIP
    base = C.STATE_BASE
    if self.rd(base + C.STATE_FIELDS["magic"][0], "u32") != C.STATE_MAGIC:
      return "main_magic"
    p = self.rd(base + C.STATE_FIELDS["permit"][0], "u16")
    pc = self.rd(base + C.STATE_FIELDS["permit_cmp"][0], "u16")
    if p != C.SEED_PERMIT_YES or pc != (~C.SEED_PERMIT_YES & 0xFFFF):
      return "permit"
    n, n_cmp = self.cal.u16("seed_n", 0), self.cal.u16("seed_n_cmp", 0)
    if "n_pair" not in sk and n ^ n_cmp != 0xFFFF:
      return "n_pair"
    if "n_range" not in sk and not C.SEED_N_MIN <= n <= C.SEED_N_OFF:
      return "n_range"
    if "state" not in sk and state != 3:
      return "state"
    if "speed" not in sk and not C.GATE_SPEED_MIN <= speed <= C.GATE_SPEED_MAX:
      return "speed"
    if any(self.rd(a, "u8") for a in C.F211):
      return "f211"
    if self.rd(C.SPEED_BAD, "u8") != 0:
      return "speed_bad"
    if self.get("stop")[0] != 1:
      return "no_stop"
    if good < C.SEED_K_FRAMES:
      return "frames"
    if age > C.SEED_FRESH_TICKS:
      return "stale_frames"
    if "counter" not in sk and self.rd(C.DEB_CTR, "u16") >= C.DEB_LIMIT - n:
      return "counter"
    return "seed"


class SeedSkipNone(_SeedCopy):
  pass


class SeedNoNPair(_SeedCopy):
  SKIP = ("n_pair",)


class SeedNoNRange(_SeedCopy):
  SKIP = ("n_range",)


class SeedNoState(_SeedCopy):
  SKIP = ("state",)


class SeedNoSpeed(_SeedCopy):
  SKIP = ("speed",)


class SeedNoCounter(_SeedCopy):
  SKIP = ("counter",)


class SeedAnyFrame(_SeedCopy):
  ANY_FRAME = True


def main_ref(name):
  """--ref NAME: the spec's negative_controls class, else one here."""
  import negative_controls as NC
  if name is None:
    return A.AngleRef
  gen = {c.__name__: c for c in getattr(NC, "NO_CROSS", []) + getattr(NC, "OLD_BOUNDS", [])}   # 2.5.2/2.5.3 generated
  gen.update({c.__name__: c for c in getattr(NC, "VARIANTS", []) if c.__name__ not in gen})   # 2.6.2: _wop / _ffcap_kv
  return getattr(NC, name, None) or gen.get(name) or globals()[name]


def seed_ref(name):
  """--seed-ref NAME -> (EngageSeed class to use, context manager to hold for the whole run)."""
  if name is None:
    return ES.EngageSeed, contextlib.nullcontext()
  import test_seed_controls as TSC
  if name in TSC.MUTANTS:
    return ES.EngageSeed, TSC.MUTANTS[name]()
  return globals()[name], contextlib.nullcontext()
