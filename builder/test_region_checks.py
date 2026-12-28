#!/usr/bin/env python3
"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Revision 3.3 (V5.3): tests for builder/region_checks.py (the second cave region 0x5B1CC-0x5BFFF) and for the
cross-region walk of builder/sh2a_scan.py.

  python3 -I test_region_checks.py [-v]
  env: EPS_STOCK_IMAGE (required for the image tests; they are skipped with a printed reason when it is unset),
       EPS_LISTING / EPS_DATAREFS (optional, the listing tests), V52_IMAGE / V52_SPEC / V52_CAVE (default: the V5.2 tree
       next to this one).

Every planted violation is made on an in-memory copy (bytearray) of an image or on a synthetic listing written to a
temporary directory; no image byte is ever written to disk. Each test asserts that the named check FAILS.
The sh2a_scan tests use a hand-assembled two-region program and need no input at all.
"""
import os
import struct
import sys
import tempfile
import types
import unittest
from unittest import mock

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import region_checks as RC  # noqa: E402
import sh2a_scan as S  # noqa: E402

V52_IMAGE = os.environ.get("V52_IMAGE", "")                      # V5.2's image, built by build_image.py --test
V52_SPEC = os.environ.get("V52_SPEC", os.path.join(os.path.dirname(HERE), "spec30"))
STOCK = os.environ.get("EPS_STOCK_IMAGE", "")
LISTING = os.environ.get("EPS_LISTING") or None
DATAREFS = os.environ.get("EPS_DATAREFS") or None
STOCK_SHA = "a7cb3861d8477bf17005695272feeb0a875b9ddba7be82d2e68b6358f7d6528c"
V52_SHA = "64d140e769d595c1991e520d1a063f478a13791507255e8553277e94d1accd09"

_WHY = None
if not STOCK:
  _WHY = "EPS_STOCK_IMAGE is unset: the region-2 image tests need the owner's stock image (not copied, read in place)"
elif not os.path.isfile(STOCK):
  _WHY = f"EPS_STOCK_IMAGE {STOCK} is not a file"
elif not os.path.isfile(V52_IMAGE):
  _WHY = f"the V5.2 test image {V52_IMAGE} is missing (set V52_IMAGE)"
if _WHY:
  print(f"SKIPPING the region-2 image tests: {_WHY}", file=sys.stderr)
needs_images = unittest.skipIf(_WHY is not None, _WHY or "")
needs_listing = unittest.skipUnless(LISTING and os.path.isfile(LISTING), "EPS_LISTING unset")
needs_datarefs = unittest.skipUnless(DATAREFS and os.path.isfile(DATAREFS), "EPS_DATAREFS unset")

_CACHE = {}


def data():
  """(stock, V5.2 image, V5.2 consts), read once."""
  if not _CACHE:
    import hashlib
    st, img = open(STOCK, "rb").read(), open(V52_IMAGE, "rb").read()
    assert hashlib.sha256(st).hexdigest() == STOCK_SHA, "EPS_STOCK_IMAGE is not the stock image"
    assert hashlib.sha256(img).hexdigest() == V52_SHA, "V52_IMAGE is not the V5.2 test image"
    _CACHE.update(st=st, img=img, C=RC.load_consts(os.path.abspath(V52_SPEC)))
  return _CACHE["st"], _CACHE["img"], _CACHE["C"]


def spec(C, **kw):
  """A consts stand-in: the V5.2 values the checks read, with overrides (CAVE_REGIONS, BUILD_ID, ...)."""
  ns = types.SimpleNamespace(CAL_ADDR=C.CAL_ADDR, CAVE_START=C.CAVE_START, CAVE_END=C.CAVE_END, BUILD_ID=C.BUILD_ID,
                             STOCK_BYTES_CHANGED=C.STOCK_BYTES_CHANGED)
  for k, v in kw.items():
    setattr(ns, k, v)
  return ns


ORG2, END2, CAL2 = 0x5B200, 0x5BF00, 0x5BF00        # the V5.3 layout (consts R2_ORG, R2_END, CAL53_ADDR; 12 bytes)


def two(C, whole_run=False):
  """Region 2 declared: V5.3's code window 0x5B200..0x5BEFF plus the cal53 block, or (whole_run) the contract's R1 form."""
  if whole_run:
    return spec(C, CAVE_REGIONS=((RC.R1_LO, C.CAL_ADDR), (RC.R2_LO, RC.R2_HI)), CAVE2_START=RC.R2_LO,
                CAVE2_END=RC.R2_HI - 1)
  return spec(C, CAVE_REGIONS=((RC.R1_LO, C.CAL_ADDR), (ORG2, END2)), CAVE2_START=ORG2, CAVE2_END=END2 - 1,
              CAL53_ADDR=CAL2, CAL53_LENGTH=12)


def result(rows, cid):
  got = [r for r in rows if r[0] == cid]
  assert len(got) == 1, (cid, [r[0] for r in rows])
  return got[0]


CAVE2 = bytes((0x09 + i) & 0xFF for i in range(200)) + b"\xff" * 4 + bytes(range(40))   # a synthetic 244-byte cave2.bin


CAL53 = bytes.fromhex("43353343000001200000fedf")   # a synthetic cal53 block (magic, v53_en 0, set_mask 0x120, ~, ~)


def with_cave2(img, cave2=CAVE2, at=ORG2, cal53=CAL53):
  b = bytearray(img)
  b[at:at + len(cave2)] = cave2
  if cal53 is not None:
    b[CAL2:CAL2 + len(cal53)] = cal53
  return b


def sites_for(cave2=CAVE2, name="cave code 2", n=None, at=ORG2, cal53=True):
  n = len(cave2) if n is None else n
  return [(name, at, n, b"\xff" * n, cave2[:n])] + ([("calibration 53", CAL2, 12, b"\xff" * 12, CAL53)] if cal53 else [])


class Positive(unittest.TestCase):
  @needs_images
  def test_v52_image_passes(self):
    st, img, C = data()
    rows = RC.stock_checks(st, C, LISTING, DATAREFS) + RC.post_checks(st, img, C, None, None)
    bad = [r for r in rows if r[2] == "FAIL"]
    self.assertEqual(bad, [])
    self.assertTrue(all(img[i] == 0xFF for i in range(RC.R2_LO, RC.R2_HI)))

  @needs_images
  def test_v52_windows_unchanged(self):
    # the builder's 7.12 / 7.17 windows are exactly the pre-3.3 ones for a spec without CAVE_REGIONS
    _, _, C = data()
    self.assertEqual(RC.cave_windows(C), [(0x4BB00, 0x50000)])
    self.assertEqual(RC.scan_windows(C), [(0x4BAB1, 0x50000)])
    self.assertEqual(RC.cave_windows(two(C)), [(0x4BB00, 0x50000), (RC.R2_LO, RC.R2_HI)])

  @needs_images
  def test_two_regions_with_cave2_pass(self):
    st, img, C = data()
    C2 = two(C)
    im = with_cave2(img)
    rows = RC.post_checks(st, bytes(im), C2, sites_for(), CAVE2, with_717=False)   # 7.17 needs every site: image mode
    self.assertEqual([r for r in rows if r[2] == "FAIL"], [])
    self.assertEqual([r for r in RC.post_checks(st, bytes(im), C2, None, CAVE2) if r[2] == "FAIL"], [])   # image mode
    self.assertEqual(result(RC.stock_checks(st, C2, None, None), "3.11")[2], "PASS")
    # region-2 code that names region 1 / the RAM block is cave code: not "outside" for 7.12 once declared
    self.assertEqual(result(RC.post_checks(st, bytes(im), C2, None, CAVE2), "7.17")[2], "PASS")


class StockPlants(unittest.TestCase):
  """3.11, 3.12, 3.13: planted into a copy of stock."""
  @needs_images
  def test_311_rev33_without_cave_regions(self):
    st, _, C = data()
    r = result(RC.stock_checks(st, spec(C, BUILD_ID=0x15), None, None), "3.11")
    self.assertEqual(r[2], "FAIL")
    self.assertIn("absence is refused", r[3])

  @needs_images
  def test_311_region2_past_0x5c000(self):
    st, _, C = data()
    bad = spec(C, CAVE_REGIONS=((RC.R1_LO, C.CAL_ADDR), (RC.R2_LO, RC.R2_HI + 4)))
    self.assertEqual(result(RC.stock_checks(st, bad, None, None), "3.11")[2], "FAIL")
    bad = spec(C, CAVE_REGIONS=((RC.R1_LO, 0x50000),))
    self.assertEqual(result(RC.stock_checks(st, bad, None, None), "3.11")[2], "FAIL")
    bad = spec(C, CAVE_REGIONS=((RC.R1_LO, C.CAL_ADDR), (0x5B1C0, 0x5BF00)))        # starts on stock's table
    self.assertEqual(result(RC.stock_checks(st, bad, None, None), "3.11")[2], "FAIL")
    bad = spec(C, CAVE_REGIONS=((RC.R1_LO, C.CAL_ADDR), (0x5B202, 0x5BF00)))        # not 4-aligned
    self.assertEqual(result(RC.stock_checks(st, bad, None, None), "3.11")[2], "FAIL")
    bad = two(C)
    bad.CAL53_ADDR = 0x5BE00                                                          # cal53 inside the code window
    self.assertEqual(result(RC.stock_checks(st, bad, None, None), "3.11")[2], "FAIL")
    bad = two(C)
    bad.CAVE2_END = 0x5BFFF                                                           # CAVE2_* disagree
    self.assertEqual(result(RC.stock_checks(st, bad, None, None), "3.11")[2], "FAIL")
    # consts that disagree with firmware/cave_regions.py: the contract's first draft (code window = the whole run)
    r = result(RC.stock_checks(st, two(C, whole_run=True), None, None), "3.11")
    self.assertEqual(r[2], "FAIL")
    self.assertIn("cave_regions", r[3])
    bad = two(C)
    bad.CAL53_ADDR = 0x5BF04                                                          # cal53 moved, module not
    self.assertEqual(result(RC.stock_checks(st, bad, None, None), "3.11")[2], "FAIL")
    bad = spec(C, REV33=True, BUILD_ID=0x15, CAVE_REGIONS=((RC.R1_LO, C.CAL_ADDR),))  # REV33 with one region
    self.assertEqual(result(RC.stock_checks(st, bad, None, None), "3.11")[2], "FAIL")

  @needs_images
  def test_311_stock_not_erased(self):
    st, _, C = data()
    s = bytearray(st)
    s[0x5B300] = 0x00
    self.assertEqual(result(RC.stock_checks(bytes(s), C, None, None), "3.11")[2], "FAIL")

  @needs_images
  def test_312_each_class(self):
    st, _, C = data()
    plants = {
      "word4 (literal 0x5A050 -> 0x5B200)": (0x5A050, struct.pack(">I", 0x0005B200)),
      "word2": (0x30002, struct.pack(">I", 0x0005B200)),
      "word1 (new odd window)": (0x30001, struct.pack(">I", 0x0005B200)),
      "movi20 r1,#0x5B200": (0x30010, bytes.fromhex("0150b200")),
      "bra 0x5BF00 from 0x5C002": (0x5C002, bytes.fromhex("af7d")),
      "mov.l @(0x5B1D0,pc),r0 at 0x5B1C0": (0x5B1C0, bytes.fromhex("d003")),
    }
    for what, (a, b) in plants.items():
      s = bytearray(st)
      s[a:a + len(b)] = b
      r = result(RC.stock_checks(bytes(s), C, None, None), "3.12")
      self.assertEqual(r[2], "FAIL", what)

  @needs_images
  def test_313_loop_bound(self):
    st, _, C = data()
    for what, a, v in (("count 42 -> 43", 0x5A00D, 43), ("stride 4 -> 8", 0x5A01F, 8)):
      s = bytearray(st)
      s[a] = v
      r = result(RC.stock_checks(bytes(s), C, None, None), "3.13")
      self.assertEqual(r[2], "FAIL", what)
    s = bytearray(st)
    s[0x30000:0x30004] = struct.pack(">I", 0x0005B124)            # a second literal naming the table
    self.assertEqual(result(RC.stock_checks(bytes(s), C, None, None), "3.13")[2], "FAIL")


class ListingPlants(unittest.TestCase):
  """3.5b, 3.12L, 3.9Lb on synthetic listing / data-reference files (temporary directory), 3.13L on the real listing."""
  @needs_images
  def test_listing_plants(self):
    st, _, C = data()
    with tempfile.TemporaryDirectory() as td:
      cases = (("3.5b", "0005a000\tmov.l @(0x5a050,pc),r6\t READ:0005b200\n"),
               ("3.5b", "0005b300\tnop\t\n"),
               ("3.12L", "0005b126\tbra 0x5b1da\t\n"))
      for cid, line in cases:
        p = os.path.join(td, "listing.txt")
        open(p, "w").write("00049042\tmov.l @(0x490cc,pc),r3\t\n" + line)
        self.assertEqual(result(RC.stock_checks(st, C, p, None), cid)[2], "FAIL", line)
      for row in ("0005b300\t0005a01c\tREAD\t0005a000\n", "fff85d00\t0005b400\tWRITE\t-\n",
                  "0005b124\t00030000\tREAD\t-\n"):
        p = os.path.join(td, "datarefs.tsv")
        open(p, "w").write("0005b124\t0005a018\tPARAM\t0005a000\n0005b124\t0005a01c\tREAD\t0005a000\n" + row)
        self.assertEqual(result(RC.stock_checks(st, C, None, p), "3.9Lb")[2], "FAIL", row)

  @needs_images
  @needs_listing
  def test_313L_new_near_base(self):
    st, _, C = data()
    s = bytearray(st)
    s[0x30000:0x30004] = struct.pack(">I", 0x0005B118)            # an aligned word naming pool data 0xB4 bytes below region 2
    self.assertEqual(result(RC.stock_checks(bytes(s), C, LISTING, None), "3.13L")[2], "FAIL")

  @needs_images
  @needs_listing
  @needs_datarefs
  def test_real_listing_passes(self):
    st, _, C = data()
    rows = RC.stock_checks(st, C, LISTING, DATAREFS)
    self.assertEqual([(r[0], r[2]) for r in rows if r[2] != "PASS"], [])


class OutputPlants(unittest.TestCase):
  """7.3b, 7.4b, 7.5b, 7.7b, 7.12b, 7.13c, 7.17: planted into a copy of the V5.2 image."""
  def fails(self, cid, img, C, sites, cave2, why):
    st, _, _ = data()
    r = result(RC.post_checks(st, bytes(img), C, sites, cave2), cid)
    self.assertEqual(r[2], "FAIL", f"{cid} did not fail: {why}: {r}")
    return r

  @needs_images
  def test_73b_unattributed_and_readback(self):
    st, img, C = data()
    C2 = two(C)
    self.fails("7.3b", with_cave2(img), C2, sites_for(n=100), CAVE2, "site covers 100 of 244 bytes")
    im = with_cave2(img)
    im[RC.R2_LO + 10] ^= 0xFF
    self.fails("7.3b", im, C2, sites_for(), CAVE2, "region 2 differs from cave2.bin")
    self.fails("7.3b", with_cave2(img), C, None, None, "region 2 written, nothing declared")

  @needs_images
  def test_74b_placement(self):
    st, img, C = data()
    C2 = two(C)
    im = bytes(with_cave2(img))
    self.fails("7.4b", im, C, sites_for(), CAVE2, "cave code 2 site with no CAVE_REGIONS")
    self.fails("7.4b", im, C2, sites_for() + [("calibration", RC.R2_LO + 300, 4, b"", b"")], CAVE2,
               "calibration site inside region 2")
    self.fails("7.4b", im, C2, sites_for() + [("cave code", RC.R2_LO + 400, 8, b"", b"")], CAVE2,
               "region-1 code site inside region 2")
    big = b"\x09" * (RC.R2_MAX + 4)
    self.fails("7.4b", bytes(img), C2, [], big, "cave2.bin longer than 3636 bytes")
    self.fails("7.4b", im, C2, [], CAVE2, "cave2.bin holds code but no region-2 site was written")
    self.fails("7.4b", im, C2, [("cave code 2", RC.R2_HI - 8, 16, b"", b"")], CAVE2, "site crossing 0x5C000")
    self.fails("7.4b", im, C2, sites_for(cal53=False) + [("calibration 53", ORG2 + 600, 12, b"", b"")], CAVE2,
               "calibration 53 site inside the code window")
    self.fails("7.4b", im, C, [("calibration 53", CAL2, 12, b"", b"")], None, "calibration 53 with region 2 undeclared")
    self.fails("7.4b", bytes(with_cave2(img, b"\x09" * (END2 - ORG2 + 4))), C2, [], b"\x09" * (END2 - ORG2 + 4),
               "cave2.bin longer than the code window (runs into cal53)")

  @needs_images
  def test_75b_neighbours(self):
    _, img, C = data()
    C2 = two(C)
    for a in (0x5B1C8, 0x5B1CB, 0x5C000, 0x50000, 0x5FF7F):
      im = with_cave2(img)
      im[a] ^= 0x01
      self.fails("7.5b", im, C2, sites_for(), CAVE2, f"stock byte {a:#x} changed")

  @needs_images
  def test_77b_tail(self):
    _, img, C = data()
    C2 = two(C)
    im = with_cave2(img)
    im[0x5BE00] = 0x00
    self.fails("7.7b", im, C2, sites_for(), CAVE2, "byte written into the code window past cave2.bin")
    for g in (0x5B1CC, 0x5B1FF, 0x5BF0C, 0x5BFFF):
      im = with_cave2(img)
      im[g] = 0x00
      self.fails("7.7b", im, C2, sites_for(), CAVE2, f"guard byte {g:#x} written")
    self.fails("7.3b", with_cave2(img), C2, sites_for(cal53=False), CAVE2, "cal53 written without its site")
    im = bytearray(img)
    im[RC.R2_LO] = 0x00
    self.fails("7.7b", im, C, [], None, "region 2 non-0xFF with no cave2 declared")
    self.fails("7.17", im, C, None, None, "region 2 non-0xFF with no cave2 declared: a change outside the windows")

  @needs_images
  def test_712b_713c_names_region2(self):
    _, img, C = data()
    C2 = two(C)
    plants = {
      "word4: stock literal 0x5A050 -> 0x5B200": (0x5A050, struct.pack(">I", 0x0005B200), True),
      "word4: main hook literal 0x490CC -> 0x5B1CC": (0x490CC, struct.pack(">I", 0x0005B1CC), True),
      "word2 at 0x30002": (0x30002, struct.pack(">I", 0x0005B200), True),
      "word1 at 0x30001": (0x30001, struct.pack(">I", 0x0005B200), True),
      "movi20 r1,#0x5B200": (0x30010, bytes.fromhex("0150b200"), False),
      "bra 0x5BF00 from 0x5C002": (0x5C002, bytes.fromhex("af7d"), False),
      "mov.l @(0x5B1D0,pc),r0 at 0x5B1C0": (0x5B1C0, bytes.fromhex("d003"), False),
    }
    for what, (a, b, word) in plants.items():
      for CC, sites, c2 in ((C, [], None), (C2, sites_for(), CAVE2)):
        im = with_cave2(img) if c2 else bytearray(img)
        im[a:a + len(b)] = b
        self.fails("7.12b", im, CC, sites, c2, what)
        if word:
          self.fails("7.13c", im, CC, sites, c2, what)

  @needs_images
  def test_717_outside_both_windows(self):
    _, img, C = data()
    C2 = two(C)
    im = with_cave2(img)
    im[0x30000] ^= 0x01
    self.fails("7.17", im, C2, None, CAVE2, "a changed byte outside both windows")
    st = data()[0]
    sites = [(n, a, k, o, n_) for n, a, k, o, n_ in
             [("software ID", 0x37ED7, 1, b"-", b"+"), ("stray", 0x30000, 1, b"\0", b"\1")]]
    r = RC.check_717(st, bytes(im), C2, sites)
    self.assertEqual(r[2], "FAIL")


# ---- sh2a_scan: cross-region call chains ------------------------------------------------------------------------------
STATE = 0xFFF85D00
R1 = bytes.fromhex(
  "2fd6"      # 4bb00 mov.l r13,@-r15
  "4f22"      # 4bb02 sts.l pr,@-r15
  "dd03"      # 4bb04 mov.l @(0x4bb14,pc),r13     r13 = STATE
  "d104"      # 4bb06 mov.l @(0x4bb18,pc),r1      r1 = g2 (region 2)
  "410b"      # 4bb08 jsr @r1
  "0009"      # 4bb0a nop
  "4f26"      # 4bb0c lds.l @r15+,pr
  "000b"      # 4bb0e rts
  "6df6"      # 4bb10 mov.l @r15+,r13 (slot)
  "0009"      # 4bb12 nop (pad)
  "fff85d00"  # 4bb14 literal STATE
  "0005b1cc"  # 4bb18 literal g2
  "7fe0"      # 4bb1c h1: add #-32,r15
  "7f20"      # 4bb1e add #32,r15
  "000b"      # 4bb20 rts
  "0009")     # 4bb22 nop
R2 = bytes.fromhex(
  "4f22"      # 5b1cc g2: sts.l pr,@-r15
  "7fc0"      # 5b1ce add #-64,r15
  "52d1"      # 5b1d0 mov.l @(4,r13),r2           reads STATE + 4 when r13 is the constant
  "d104"      # 5b1d2 mov.l @(0x5b1e4,pc),r1      r1 = h1 (back in region 1)
  "410b"      # 5b1d4 jsr @r1
  "0009"      # 5b1d6 nop
  "7f40"      # 5b1d8 add #64,r15
  "4f26"      # 5b1da lds.l @r15+,pr
  "000b"      # 5b1dc rts
  "0009"      # 5b1de nop
  "0009"      # 5b1e0 pad
  "0009"      # 5b1e2 pad
  "0004bb1c")  # 5b1e4 literal h1
F1, H1, G2 = 0x4BB00, 0x4BB1C, 0x5B1CC
WINS = ((0x4BB00, 0x4F008), (RC.R2_LO, RC.R2_HI))


class CrossRegion(unittest.TestCase):
  def walk(self, both=True, windows=WINS):
    parts = [(R1, F1, F1 + len(R1))] + ([(R2, G2, G2 + len(R2))] if both else [])
    fs = [F1, H1] + ([G2] if both else [])
    dec = S.decode_regions(parts, fs, fixed={13: STATE})
    self.assertEqual(dec["problems"], [])
    more = ((R2, G2, G2 + len(R2), None),) if both else ()
    X = S.SymExec(R1, F1, F1 + len(R1), dec, fs, {}, None, more=more, windows=windows)
    X.pass_const = (13,)
    return X, X.entry(F1)

  def test_followed_across_regions(self):
    X, s = self.walk()
    # r13 save 4 + PR 4 (f1) + PR 4 + frame 64 (g2, region 2) + frame 32 (h1, back in region 1) = 108
    self.assertEqual(-s.min_sp, 108)
    self.assertEqual(s.funcs, {F1, G2, H1})
    self.assertEqual(s.unresolved, set())
    self.assertEqual(s.incomplete, set())
    self.assertEqual(s.contract, set())
    self.assertIn((F1 + 8, G2), s.calls)
    self.assertIn((G2 + 8, H1), s.calls)
    self.assertIn((G2 + 4, "R", ("c", STATE + 4), 4), s.acc)       # constant r13 carried into the region-2 callee
    self.assertEqual(X.func_end(H1), F1 + len(R1))
    self.assertEqual(X.func_end(G2), G2 + len(R2))

  def test_unanalysed_region_is_an_error(self):
    _, s = self.walk(both=False)
    self.assertTrue(any(u[0] == F1 + 8 and "cross-region transfer not followed" in u[3] for u in s.unresolved),
                    s.unresolved)
    self.assertIn((G2, "unanalysed cross-region transfer"), s.incomplete)
    self.assertTrue(s.unknown_store)                                # the builder's 4.10a refuses this walk
    _, s = self.walk(both=False, windows=())                       # without windows: still unresolved, never silent
    self.assertTrue(any(u[0] == F1 + 8 and u[1] == "CALL" for u in s.unresolved), s.unresolved)

  def test_single_region_identity(self):
    # one region through decode_regions / more=() is decode_cave / the plain SymExec, field for field
    dec1 = S.decode_cave(R1, F1, F1 + len(R1), [F1, H1], fixed={13: STATE})
    dec2 = S.decode_regions([(R1, F1, F1 + len(R1))], [F1, H1], fixed={13: STATE})
    for k in ("insns", "pools", "tables", "consts", "access", "branches", "forbidden", "problems", "starts"):
      self.assertEqual(dec1[k], dec2[k], k)
    a = S.SymExec(R1, F1, F1 + len(R1), dec1, [F1, H1], {}).entry(H1)
    b = S.SymExec(R1, F1, F1 + len(R1), dec2, [F1, H1], {}, more=(), windows=()).entry(H1)
    self.assertEqual({k: getattr(a, k) for k in a.__slots__}, {k: getattr(b, k) for k in b.__slots__})

  def test_region_overlap_and_stray_start(self):
    dec = S.decode_regions([(R1, F1, F1 + len(R1)), (R1, F1 + 4, F1 + 4 + len(R1))], [F1, 0x5B000])
    self.assertTrue(any("overlaps" in p for p in dec["problems"]))
    self.assertTrue(any("0x5b000 lies in no decoded region" in p for p in dec["problems"]))


# ---- V6: region 3 (0x5749E-0x57BFF) and the variant-R stock changes ------------------------------------------------
# V6_IMAGE: a V6 test image from builder/build_image.py --v6 (variant R, R-S1); V6_CAVE: its cave build; V6_SPEC:
# the spec it was built from (V6 is switched on here with consts.set_rev6(True)).
V6_IMAGE = os.environ.get("V6_IMAGE", "")
V6_CAVE = os.environ.get("V6_CAVE", "")
V6_SPEC = os.environ.get("V6_SPEC") or os.path.join(os.path.dirname(HERE), "spec")
_WHY6 = (_WHY or (None if V6_IMAGE and os.path.isfile(V6_IMAGE) and os.path.isfile(os.path.join(V6_CAVE, "cave3.bin"))
                  else "set V6_IMAGE (a variant-R V6 test image) and V6_CAVE (its cave build)"))
needs_v6 = unittest.skipIf(_WHY6 is not None, _WHY6 or "")
import limit_tables as V6R  # noqa: E402  V6: the pinned per-variant list (one definition)
LET = V6R.LETTER_STOCK                                # the part number's letter of the image under test ('D' on the car's), read from it
if _WHY6 is None:
  with open(V6_IMAGE, "rb") as _f:
    LET = chr(_f.read()[V6R.LETTER_AT])
R_EXTRA = V6R.changed_runs("R", LET)   # V6: was [(0x5666C, 18), (0x1D12C, 18), (0x1FFE4, 4)] (the derived D01 spans)
_C6 = {}


def data6():
  if not _C6:
    st = open(STOCK, "rb").read()
    C = RC.load_consts(os.path.abspath(V6_SPEC))
    C.set_rev6(True)
    assert C.REV6
    _C6.update(st=st, img=open(V6_IMAGE, "rb").read(), C=C, cave3=open(os.path.join(V6_CAVE, "cave3.bin"), "rb").read(),
               cave2=open(os.path.join(V6_CAVE, "cave2.bin"), "rb").read(),
               tail=open(os.path.join(V6_CAVE, "cave1t.bin"), "rb").read(),
               cave4=open(os.path.join(V6_CAVE, "cave4.bin"), "rb").read())
  return _C6["st"], _C6["img"], _C6["C"], _C6["cave2"], _C6["cave3"]


@needs_v6
class Region3(unittest.TestCase):
  def post(self, img, C=None, extra=R_EXTRA, cave3=True, tail=True):
    st, _, C0, c2, c3 = data6()
    return RC.post_checks(st, bytes(img), C or C0, None, c2, cave3=c3 if cave3 else None, extra_changed=extra,
                          r1_tail=_C6["tail"] if tail else None, cave4=_C6["cave4"])

  def test_v6_image_passes(self):
    st, img, C, c2, c3 = data6()
    self.assertTrue(RC.has_region2(C) and RC.has_region3(C))
    self.assertEqual(RC.cave_windows(C)[-2:], [(RC.R3_LO, RC.R3_HI), (RC.R4_LO, RC.R4_HI)])
    rows = RC.stock_checks(st, C, LISTING, DATAREFS) + self.post(img)
    self.assertFalse([r for r in rows if r[2] == "FAIL"], [r for r in rows if r[2] == "FAIL"])
    for cid in ("3.11c", "3.12c", "7.3c", "7.4c", "7.7c", "7.12c", "7.13d", "7.5b", "7.17", "7.4b", "7.7t", "7.4e", "7.7e", "7.12e"):
      self.assertEqual(result(rows, cid)[2], "PASS", cid)

  def test_region4_plants(self):
    # a changed code byte, a byte in the guard before it (the code ends at 0x48000, where the run ends); and a word of stock's that names it
    _, img, _, _, _ = data6()
    for at in (RC.R4_CODE + 2, RC.R4_HI - 1, RC.R4_LO + 1):
      b = bytearray(img)
      b[at] ^= 0x01
      self.assertEqual(result(self.post(b), "7.7e")[2], "FAIL", hex(at))
    b = bytearray(img)
    struct.pack_into(">I", b, 0x30000, RC.R4_CODE)
    self.assertEqual(result(self.post(b), "7.12e")[2], "FAIL")

  def test_layout_refusals(self):
    _, _, C, _, _ = data6()
    regs = tuple(C.CAVE_REGIONS)
    ns = types.SimpleNamespace(**{k: getattr(C, k) for k in dir(C) if k.isupper()})
    ns.REV6, ns.REV33 = False, True
    self.assertIsNotNone(RC.cave_regions(ns)[1], "three regions under a non-V6 spec must be refused")
    ns.REV6 = True
    for bad in ((0x57400, regs[2][1]), (regs[2][0], regs[2][1] + 0x20), (regs[2][0] + 2, regs[2][1]), (0x57500, 0x57B00)):
      ns.CAVE_REGIONS = regs[:2] + (bad,)
      self.assertIsNotNone(RC.cave_regions(ns)[1], f"region 3 {bad} must be refused")
    self.assertFalse(RC.has_region3(ns))

  def test_312c_313_stock_plants(self):
    st, _, C, _, _ = data6()
    for what, f in (("aligned word", lambda b: struct.pack_into(">I", b, 0x30000, 0x00057600)),
                    ("odd word", lambda b: struct.pack_into(">I", b, 0x30001, 0x00057600)),
                    ("movi20", lambda b: struct.pack_into(">HH", b, 0x30000, 0x0050, 0x7600))):
      b = bytearray(st)
      f(b)
      self.assertEqual(result(RC.stock_checks(b, C), "3.12c")[2], "FAIL", what)
    b = bytearray(st)
    b[0x57800] = 0x00
    self.assertEqual(result(RC.stock_checks(b, C), "3.11c")[2], "FAIL")
    b = bytearray(st)
    struct.pack_into(">H", b, 0x31078, 0x0009)          # the multiplier no longer multiplies
    self.assertEqual(result(RC.stock_checks(b, C), "3.12c")[2], "FAIL")

  def test_73c_77c_guards_and_gap(self):
    _, img, C, _, c3 = data6()
    # V6: both guards and the gap from the spec's R3_ORG; was 0x574FF and 0x57500 + len(c3), which are code and cal6
    # since D10 moved R3_ORG to 0x574C0
    gap = C.R3_ORG + len(c3)
    self.assertLess(gap, RC.cave_regions_module().R3_END, "no gap left between cave3.bin and cal6")
    for a in (0x5749E, C.R3_ORG - 1, gap, C.CAL6_ADDR + C.CAL6_LENGTH, 0x57BFF):
      b = bytearray(img)
      b[a] = 0x00
      rows = self.post(b)
      self.assertEqual(result(rows, "7.3c")[2], "FAIL", hex(a))
      self.assertEqual(result(rows, "7.7c")[2], "FAIL", hex(a))
    b = bytearray(img)
    b[C.R3_ORG + 0x10] ^= 0x01                           # cave3 bytes no longer cave3.bin (V6: was 0x57510)
    self.assertEqual(result(self.post(b), "7.3c")[2], "FAIL")

  def test_74c_placement(self):
    _, img, C, _, c3 = data6()
    self.assertEqual(result(self.post(img, cave3=False), "7.4c")[2], "FAIL")       # declared, cave3.bin absent
    big = c3 + b"\x09" * (RC.R3_HI)
    st, _, _, c2, _ = data6()
    rows = RC.post_checks(st, bytes(img), C, None, c2, cave3=big, extra_changed=R_EXTRA)
    self.assertEqual(result(rows, "7.4c")[2], "FAIL")
    sites = [("cave code 2", C.R2_ORG, len(c2), b"", b""), ("cave code 3", C.R3_ORG, len(c3), b"", b""),   # V6: was 0x57500
             ("calibration 6", C.CAL6_ADDR + 4, C.CAL6_LENGTH - 4, b"", b"")]
    rows = RC.post_checks(st, bytes(img), C, sites, c2, cave3=c3, extra_changed=R_EXTRA)
    self.assertEqual(result(rows, "7.4c")[2], "FAIL")

  def test_75b_717_variant_r_needs_its_list(self):
    _, img, C, _, _ = data6()
    rows = self.post(img, extra=())
    self.assertEqual(result(rows, "7.5b")[2], "FAIL")    # 0x5666C changed, no declared list
    self.assertEqual(result(rows, "7.17")[2], "FAIL")
    b = bytearray(img)
    b[0x5667E] ^= 0x01                                   # one byte past the application span
    self.assertEqual(result(self.post(b), "7.5b")[2], "FAIL")
    b = bytearray(img)
    b[0x57400] ^= 0x01                                   # below the run, inside block 0x50000
    self.assertEqual(result(self.post(b), "7.5b")[2], "FAIL")

  def test_74b_77t_tail_of_region1(self):
    """Region 1's tail on the finished image: each planted fault is refused by the check that owns it."""
    st, img, C, c2, c3 = data6()
    M, t = RC.cave_regions_module(), _C6["tail"]
    lo, hi = M.R1T_ORG, M.R1T_ORG + len(t)
    for what, a in (("first byte", lo), ("last byte", hi - 1), ("between code and tail", M.R1_ORG + M.R1_CODE_LEN), ("after it", hi),
                    ("last byte before the calibration", C.CAL_ADDR - 1)):
      b = bytearray(img)
      b[a] ^= 0x01
      self.assertEqual(result(self.post(b), "7.7t")[2], "FAIL", what)
    rows = self.post(img, tail=False)
    self.assertEqual((result(rows, "7.4b")[2], result(rows, "7.7t")[2]), ("FAIL", "FAIL"))
    site = lambda a, n: [("cave code 2", C.R2_ORG, len(c2)), ("cave code 3", C.R3_ORG, len(c3)), ("calibration 53", C.CAL53_ADDR, C.CAL53_LENGTH),   # noqa: E731
                         ("calibration 6", C.CAL6_ADDR, C.CAL6_LENGTH)] + ([] if a is None else [("cave tail", a, n)])
    judge = lambda s, tail=t: result(RC.post_checks(st, img, C, s, c2, with_717=False, cave3=c3, extra_changed=R_EXTRA, r1_tail=tail), "7.4b")   # noqa: E731
    self.assertEqual(judge(site(lo, len(t)))[2], "PASS")
    for what, s, tail in (("no site", site(None, 0), t), ("4 bytes up", site(lo + 4, len(t)), t), ("one byte short", site(lo, len(t) - 1), t),
                          ("two tails", site(lo, len(t)) + [("cave tail", 0x4F000, 4)], t),
                          ("over its bound", site(lo, M.R1T_END - lo + 1), t + bytes(M.R1T_END - lo + 1 - len(t)))):
      self.assertEqual(judge(s, tail)[2], "FAIL", what)

  def test_712c_713d_names_region3(self):
    _, img, C, _, _ = data6()
    b = bytearray(img)
    struct.pack_into(">I", b, 0x30000, 0x00057600)
    rows = self.post(b)
    self.assertEqual(result(rows, "7.12c")[2], "FAIL")
    self.assertEqual(result(rows, "7.13d")[2], "FAIL")
    b = bytearray(img)
    struct.pack_into(">I", b, 0x30001, 0x00057600)
    self.assertEqual(result(self.post(b), "7.13d")[2], "FAIL")

  def test_717_variant_r_list_is_exact(self):
    # V6: the declared list is exact: a byte outside it (the last knot, inside D01's span) and a listed
    # byte left stock each fail 7.17 (and limit_tables's per-variant 7.17); the image judged as K fails both as well
    st, img, C, _, _ = data6()
    wins = RC.cave_windows(C)
    self.assertEqual(V6R.check_717v(st, img, "R", wins, C, letter=LET)[0][2], "PASS")
    if LET != V6R.LETTER_STOCK:                          # the letter has to be asked for, and has to be there when it is
      self.assertEqual(V6R.check_717v(st, img, "R", wins, C)[0][2], "FAIL")
      b = bytearray(img)
      b[V6R.LETTER_AT] = st[V6R.LETTER_AT]
      self.assertEqual(V6R.check_717v(st, bytes(b), "R", wins, C, letter=LET)[0][2], "FAIL")
    for what, a, v in (("last knot, outside the list", 0x5667D, img[0x5667D] ^ 0x01),
                       ("listed byte left stock", 0x5666D, st[0x5666D]),
                       ("listed CRC-B byte left stock", 0x1FFE5, st[0x1FFE5])):
      b = bytearray(img)
      b[a] = v
      self.assertEqual(result(self.post(b), "7.17")[2], "FAIL", what)
      row = V6R.check_717v(st, bytes(b), "R", wins, C, letter=LET)[0]
      self.assertEqual(row[2], "FAIL", what)
      self.assertIn(f"'{a:#x}'", row[3], what)
    rows = self.post(img, extra=V6R.changed_runs("K", LET))
    self.assertEqual(result(rows, "7.17")[2], "FAIL")
    self.assertEqual(V6R.check_717v(st, img, "K", wins, C, letter=LET)[0][2], "FAIL")

  # ---- V6 package E3: pure checks on the finished image (no build) --------------------------------------------------
  def table_image(self, vals):
    """The finished image with another ROM table in both spans, re-sealed, and the builder's sites outside the caves."""
    import build_image as B
    st, img, C, _, _ = data6()
    b = bytearray(img)
    b[V6R.APP_AXIS:V6R.APP_END] = b[V6R.MON_AXIS:V6R.MON_END] = V6R.table_bytes(tuple(C.ROM_R_AXIS), vals)
    B.seal(b, B.SEAL_ORDER)
    at = [("ROM table (application)", V6R.APP_AXIS, 36), ("ROM table (monitor)", V6R.MON_AXIS, 36), (V6R.CRC_B_SITE, V6R.CRC_B[2], 4)]
    at += [(V6R.LETTER_SITE, V6R.LETTER_AT, 1)] if LET != V6R.LETTER_STOCK else []
    at += [(f"site {a:#x}", a, len(v) if v is not None else 4) for a, v, _ in C.STOCK_BYTES_CHANGED]
    return bytes(b), [(n, a, k, st[a:a + k], bytes(b[a:a + k])) for n, a, k in at]

  def test_717_list_follows_the_ruled_table_or_refuses(self):
    # every knot moved to its stock value, off it, and to a value with stock's high byte: with today's list 7.10 and 7.17
    # refuse and name the rows; with the list following, both 7.17 rules and 7.10 pass on the same image
    st, _, C, _, _ = data6()
    wins, stock, ruled = RC.cave_windows(C), tuple(C.STOCK_LIM_VALS), tuple(C.ROM_R_VALS)
    tables = [ruled[:k] + (v,) + ruled[k + 1:] for k in range(9) for v in {stock[k], stock[k] + 1, stock[k] + 0x100} - {ruled[k]}]
    tables.append(stock[:3] + ruled[3:6] + stock[6:])     # a span changed in its middle only
    pin = V6R.changed_set("R")
    for t in tables:
      with self.subTest(t):
        img, sites = self.table_image(t)
        true = {i for i in range(len(st)) if img[i] != st[i] and not any(a <= i < b for a, b in wins)} - V6R.consts_changed_set(C) - ({V6R.LETTER_AT} if LET != V6R.LETTER_STOCK else set())
        rows = V6R.pin_rows(st, C.ROM_R_AXIS, t)
        self.assertEqual({a + k for a, n in rows for k in range(n)}, true)
        with mock.patch.object(C, "ROM_R_VALS", t):
          r7 = V6R.check_717v(st, img, "R", wins, C, sites, letter=LET)[0]
          r10 = V6R.check_710(st, img, "R")[0]
          self.assertEqual(r7[2], "PASS" if true == pin else "FAIL")
          if true != pin:
            self.assertIn(", ".join(f"({a:#x}, {n})" for a, n in rows), r7[3])
          mon = {i for i in true ^ pin if V6R.BLOCK_B[0] <= i < V6R.BLOCK_B[1]}
          self.assertEqual(r10[2], "FAIL" if mon else "PASS")
          with mock.patch.dict(V6R.STOCK_CHANGED_BY_VARIANT, {"R": tuple((a, n, "") for a, n in rows)}), \
               mock.patch.object(V6R, "ROM_R", t):
            for r in (V6R.check_717v(st, img, "R", wins, C, sites, letter=LET)[0], V6R.check_710(st, img, "R")[0],
                      RC.check_717(st, img, C, sites, V6R.changed_runs("R", LET))):
              self.assertEqual(r[2], "PASS", r)

  def test_717_site_rule_still_refuses(self):
    # the site rule after the change: a ROM site missing from the builder's list, an undeclared site, a byte past a short run
    st, img, C, _, _ = data6()
    runs = V6R.changed_runs("R", LET)
    img, sites = self.table_image(tuple(C.ROM_R_VALS))
    self.assertEqual(RC.check_717(st, img, C, sites, runs)[2], "PASS")
    self.assertEqual(RC.check_717(st, img, C, [s for s in sites if s[0] != "ROM table (monitor)"], runs)[2], "FAIL")
    self.assertEqual(RC.check_717(st, img, C, sites + [("extra", 0x30000, 1, b"\0", b"\1")], runs)[2], "FAIL")
    self.assertIn((V6R.APP_VALS, 12), runs)               # 1,850 changes the first value's high byte too; was (APP_VALS + 1, 11)
    short = [(a, n) if a != V6R.APP_VALS else (a, 1) for a, n in runs]
    self.assertEqual(RC.check_717(st, img, C, sites, short)[2], "FAIL")
    at = V6R.APP_VALS + 2                                # the second value: both its bytes change
    b = bytearray(st[:at] + img[at:at + 2] + st[at + 2:])
    ns = types.SimpleNamespace(**{k: getattr(C, k) for k in dir(C) if k.isupper()})
    ns.STOCK_BYTES_CHANGED, ns.serialise_cal53 = (), C.serialise_cal53
    site = [("ROM table (application)", V6R.APP_VALS, 18, st[V6R.APP_VALS:V6R.APP_END], bytes(b[V6R.APP_VALS:V6R.APP_END]))]
    self.assertEqual(RC.check_717(st, bytes(b), ns, site, [(at, 2)])[2], "PASS")
    self.assertEqual(RC.check_717(st, bytes(b), ns, site, [(at, 1)])[2], "FAIL")   # was let through (a + 4)

  def test_720h_clamp_floor_read_from_the_image(self):
    # V6-B5 (h), D10: words changed in the finished image while consts' own calibration stays good
    _, img, C, _, _ = data6()
    clamp, cap = C.CAL_OFFSETS["clamp_row"], C.CAL_OFFSETS["cap_a"]
    judge = lambda b: V6R.check_b5h(bytes(b), C.CAL_ADDR, clamp, cap, C)[0]   # noqa: E731
    self.assertEqual(judge(img)[2], "PASS")
    size = {"u16": 2, "s32": 4}
    for (off, kind, _), k, v, where in ((clamp, 0, 0, "raw speed 0 "), (clamp, 333, 0, "raw speed 333 "),
                                        (clamp, 600, 0, "raw speed 600 "), (cap, 0, 0, "raw speed 0..600 ")):
      b = bytearray(img)
      n = size[kind]
      at = C.CAL_ADDR + off + k * n
      b[at:at + n] = v.to_bytes(n, "big")
      r = judge(b)
      self.assertEqual((r[0], r[2]), ("7.20h", "FAIL"))
      self.assertIn(where, r[3])
      b[at:at + n] = (1).to_bytes(n, "big")                # 1 is the lowest legal word
      self.assertEqual(judge(b)[2], "PASS")
    spec = os.path.abspath(V6_SPEC)
    with mock.patch.object(sys, "path", [spec] + sys.path), mock.patch.dict(sys.modules), \
         mock.patch.dict(os.environ, {"EPS_SPEC_DIR": spec}):
      self.assertTrue(all(C.clamp_floor_ok(C.v6_cal(n)[0]) for n in C.V6_CALS), "consts is untouched by the plants")

  def test_v53_spec_sees_region3_as_stock(self):
    # the same image judged under the V5.3 view (no region 3 declared): its region-3 bytes are changes 7.5b refuses
    st, img, C, c2, _ = data6()
    ns = types.SimpleNamespace(**{k: getattr(C, k) for k in dir(C) if k.isupper()})
    ns.REV6 = False
    ns.CAVE_REGIONS = tuple(C.CAVE_REGIONS)[:2]
    ns.serialise_cal53 = C.serialise_cal53
    ns.R2_LITERALS = dict(RC.cave_regions_module().R2_LITERALS_V53)   # the V5.3 view's literal set
    self.assertTrue(RC.has_region2(ns) and not RC.has_region3(ns))
    rows = RC.post_checks(st, bytes(img), ns, None, c2, extra_changed=R_EXTRA)
    self.assertEqual(result(rows, "7.5b")[2], "FAIL")
    self.assertFalse([r for r in rows if r[0] in ("7.3c", "7.4c")])


if __name__ == "__main__":
  unittest.main()
