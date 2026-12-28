"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The walk of sh2a_paths.py across two code regions, on a small hand-assembled program: f1 (region 1) calls g2 (region 2), which
calls h1 (region 1). It needs no input files.
"""
import unittest

import sh2a_scan as S
from sh2a_paths import SymExec

STATE = 0xFFF85D00
F1, H1, G2 = 0x4BB00, 0x4BB1C, 0x5B1CC
R1 = bytes.fromhex(
  "2fd6"        # 4bb00 f1: mov.l r13,@-r15
  "4f22"        # 4bb02 sts.l pr,@-r15
  "dd03"        # 4bb04 mov.l @(0x4bb14,pc),r13     r13 = STATE
  "d104"        # 4bb06 mov.l @(0x4bb18,pc),r1      r1 = g2
  "410b"        # 4bb08 jsr @r1
  "0009"        # 4bb0a nop
  "4f26"        # 4bb0c lds.l @r15+,pr
  "000b"        # 4bb0e rts
  "6df6"        # 4bb10 mov.l @r15+,r13             in the delay slot
  "0009"        # 4bb12 nop
  "fff85d00"    # 4bb14 STATE
  "0005b1cc"    # 4bb18 g2
  "7fe0"        # 4bb1c h1: add #-32,r15
  "7f20"        # 4bb1e add #32,r15
  "000b"        # 4bb20 rts
  "0009")       # 4bb22 nop
R2 = bytes.fromhex(
  "4f22"        # 5b1cc g2: sts.l pr,@-r15
  "7fc0"        # 5b1ce add #-64,r15
  "52d1"        # 5b1d0 mov.l @(4,r13),r2           reads STATE + 4 if r13 is known
  "d104"        # 5b1d2 mov.l @(0x5b1e4,pc),r1      r1 = h1
  "410b"        # 5b1d4 jsr @r1
  "0009"        # 5b1d6 nop
  "7f40"        # 5b1d8 add #64,r15
  "4f26"        # 5b1da lds.l @r15+,pr
  "000b"        # 5b1dc rts
  "0009"        # 5b1de nop
  "00090009"    # 5b1e0 not reached
  "0004bb1c")   # 5b1e4 h1
WINDOWS = ((0x4BB00, 0x4F008), (0x5B1CC, 0x5C000))


class TwoRegions(unittest.TestCase):
  def walk(self, both=True, windows=WINDOWS):
    parts, functions, more = [(R1, F1, F1 + len(R1))], [F1, H1], ()
    if both:
      parts, functions, more = [*parts, (R2, G2, G2 + len(R2))], [*functions, G2], ((R2, G2, G2 + len(R2), None),)
    decoded = S.decode_regions(parts, functions, fixed={13: STATE})
    self.assertEqual(decoded["problems"], [])
    x = SymExec(R1, F1, F1 + len(R1), decoded, functions, {}, None, more=more, windows=windows)
    x.pass_const = (13,)
    return x, x.entry(F1)

  def test_calls_are_followed(self):
    x, s = self.walk()
    self.assertEqual(-s.min_sp, 108)                   # f1 saves r13 and PR (8), g2 PR and 64 bytes (68), h1 32 bytes
    self.assertEqual(s.funcs, {F1, G2, H1})
    self.assertEqual((s.unresolved, s.incomplete, s.contract), (set(), set(), set()))
    self.assertTrue({(F1 + 8, G2), (G2 + 8, H1)} <= s.calls)
    self.assertIn((G2 + 4, "R", ("c", STATE + 4), 4), s.acc)        # the constant in r13 is known in g2 too
    self.assertEqual((x.func_end(H1), x.func_end(G2)), (F1 + len(R1), G2 + len(R2)))

  def test_call_into_an_unknown_region(self):
    _, s = self.walk(both=False)
    self.assertTrue(any(u[0] == F1 + 8 and "not a known" in u[3] for u in s.unresolved), s.unresolved)
    self.assertIn((G2, "not a known function start"), s.incomplete)
    self.assertTrue(s.unknown_store)                   # check 4.10a refuses such a walk
    _, s = self.walk(both=False, windows=())           # without the windows it is still not silent
    self.assertTrue(any(u[:2] == (F1 + 8, "CALL") for u in s.unresolved), s.unresolved)

  def test_one_region_either_way(self):
    one = S.decode_cave(R1, F1, F1 + len(R1), [F1, H1], fixed={13: STATE})
    many = S.decode_regions([(R1, F1, F1 + len(R1))], [F1, H1], fixed={13: STATE})
    for k in ("insns", "pools", "tables", "consts", "access", "branches", "forbidden", "problems", "starts"):
      self.assertEqual(one[k], many[k], k)
    a, b = (SymExec(R1, F1, F1 + len(R1), decoded, [F1, H1], {}).entry(H1) for decoded in (one, many))
    self.assertEqual({k: getattr(a, k) for k in a.__slots__}, {k: getattr(b, k) for k in b.__slots__})

  def test_overlap_and_function_outside(self):
    decoded = S.decode_regions([(R1, F1, F1 + len(R1)), (R1, F1 + 4, F1 + 4 + len(R1))], [F1, 0x5B000])
    self.assertTrue(any("overlap" in p for p in decoded["problems"]))
    self.assertTrue(any("0x5b000" in p for p in decoded["problems"]))


if __name__ == "__main__":
  unittest.main()
