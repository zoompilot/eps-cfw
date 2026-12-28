#!/usr/bin/env python3
"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The hold on raised images (limit_tables.car_hold_refusal and build_image's car gate). Pure Python, no cave, no emulator. Each planted case
has a healthy twin that must pass, so a rule that refuses everything fails here too.
"""
import os
import struct
import sys
import types
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import build_image as B  # noqa: E402
import limit_tables as V6R  # noqa: E402

STK, RAISED, FLOOR, AT = [1724, 1724, 1379, 862, 862, 862], [1724, 1724, 1379, 1130, 1247, 862], 862, 0x40
SETS, HOLD = 0x0120, "no detection is ruled"


def spec(hold=HOLD, ask=True):
  cals = {n: {"cal6": {"ceil6": list(c)}} for n, c in (("K-S0", STK), ("R-S0", STK), ("R-S1", RAISED))}
  C = types.SimpleNamespace(V6_CALS=cals, STK6=tuple(STK), STK_FLOOR=FLOOR, V6_HOLD=hold, REL_T0=1728, v6_over_ok=lambda sha, c, t: max(c, t) <= 1728)      # tested by itself
  if ask:
    C.v6_for_car = lambda n, sha=None: n in cals and not (C.V6_HOLD and cals[n]["cal6"]["ceil6"] != STK)
  return C


def image(ceil, mask=SETS, floor=FLOOR):
  w = [V6R.CAL6_MAGIC, mask << 16 | (mask ^ 0xFFFF), 1 << 16, floor] + list(ceil) + [5296] * 6
  return bytes(AT) + struct.pack(">16I", *w) + bytes(16)


class Hold(unittest.TestCase):
  def why(self, name, img, C):
    return V6R.car_hold_refusal(name, img, AT, C)

  def test_healthy_pass(self):
    self.assertIsNone(self.why("K-S0", image(STK, mask=0), spec()))
    self.assertIsNone(self.why("R-S0", image(STK), spec()))
    self.assertIsNone(self.why("K-S0", image(STK, mask=0), spec(ask=False)))
    self.assertIsNone(self.why("R-S1", image(RAISED), spec(hold="")))          # lifted in memory only

  def test_planted_hold_set(self):
    self.assertIn(HOLD, self.why("R-S1", image(RAISED), spec()))

  def test_planted_spec_without_the_function(self):
    self.assertIn("no v6_for_car", self.why("R-S1", image(RAISED), spec(ask=False)))
    self.assertIn("no v6_for_car", self.why("R-S0", image(RAISED), spec(ask=False)))

  def test_planted_raised_block_under_a_stock_name(self):
    for hold in (HOLD, ""):
      self.assertIn("under the name", self.why("R-S0", image(RAISED), spec(hold=hold)))
    self.assertIn("under the name", self.why("R-S0", image(STK, floor=FLOOR + 1), spec()))

  def test_planted_twin_and_unknown_name(self):
    for n in ("R-S1-NC", "nobody"):
      self.assertIn("not a shipping", self.why(n, image(RAISED), spec(hold="")))

  def test_planted_answer_that_is_only_truthy(self):
    C = spec(hold="")
    C.v6_for_car = lambda n, sha=None: "yes"
    self.assertIsNotNone(self.why("R-S1", image(RAISED), C))

  def gate(self, name, img, C, rev6=True, swid=0x2B):
    me = types.SimpleNamespace(C=C, rev6=rev6, img=bytearray(V6R_AT(img, swid)), a=types.SimpleNamespace(cal=name, proof_stamp=None, owner_decision=None))
    cls = next(c for c in vars(B).values() if isinstance(c, type) and "car_gate" in vars(c))
    with self.assertRaises(B.BuildError) as e:
      cls.car_gate(me, "00")
    return str(e.exception)

  def test_planted_stock_version_text(self):
    """Cave code with stock's F188: no car name, for V6 and for V5.3; the healthy twin is the same image with our text."""
    for rev6 in (True, False):
      bad, good = (self.gate("R-S0", image(STK), spec(), rev6=rev6, swid=s) for s in (0x2D, 0x2B))
      self.assertIn("version text", bad)
      self.assertNotIn("version text", good)
      self.assertNotIn("not for a car", good)

  def test_version_byte_is_the_builders(self):
    self.assertEqual((V6R.SWID_BYTE, V6R.SWID_OURS), (B.SWID_AT, B.SWID_NEW))

  def test_gate_asks_it(self):
    bad, good = self.gate("R-S1", image(RAISED), spec()), self.gate("R-S1", image(RAISED), spec(hold=""))
    self.assertIn("not for a car", bad)
    self.assertNotIn("not for a car", good)
    for m in (bad, good):                                                      # the old conditions are still asked beside it
      self.assertIn("proof stamp missing", m)
      self.assertIn("owner decision file missing", m)
    self.assertNotIn("not for a car", self.gate("R-S1", image(RAISED), spec(), rev6=False))


def V6R_AT(img, swid=0x2B):
  """The test's block where the builder looks for cal6, behind our version text (or another one)."""
  b = bytearray(bytes(B.CR.CAL6_ADDR) + img[AT:])
  b[0x37ED7] = swid
  return bytes(b)


if __name__ == "__main__":
  unittest.main()
