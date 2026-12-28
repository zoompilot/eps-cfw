"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

region_checks.py on its own: faults planted in copies of the stock image, of the release image and of the listings. Nothing is
built but the release image, once in each test process.
"""
import os
import struct
import types
import unittest
from unittest import mock

import change_sites as AT
import image_fixtures as F
import limit_tables as LT
import region_checks as RC
import seals
from image_fixtures import CR, be

_IMAGE = {}
R4_CODE = RC.R4_CODE


def movi20(value):
  """movi20 #value,r1"""
  return struct.pack(">HH", 0x0100 | (value >> 16 & 0xF) << 4, value & 0xFFFF)


def bra(at, target):
  return struct.pack(">H", 0xA000 | (target - at - 4) // 2 & 0xFFF)


class RegionTest(F.ImageTest):
  @classmethod
  def setUpClass(cls):
    super().setUpClass()
    b = F.shared_build()
    cls.st, cls.spec = b.stock, b.C
    cls.files = {"cave2": b.r2.blob, "cave3": b.r3.blob, "cave4": b.r4.blob, "r1_tail": b.tail_blob()}

  def setUp(self):
    super().setUp()
    if "img" not in _IMAGE:
      b = self.finish(self.build())
      _IMAGE.update(img=bytes(b.img), sites=b.sites)
    self.img, self.sites = _IMAGE["img"], _IMAGE["sites"]

  def spec_with(self, **changed):
    names = {k: getattr(self.spec, k) for k in dir(self.spec) if k.isupper()}
    return types.SimpleNamespace(**{**names, **changed})

  def rows(self, img=None, C=None, sites=None, extra=None, **files):
    """The rows of post_checks for an image."""
    return RC.post_checks(self.st, bytes(self.img if img is None else img), C or self.spec, sites,
                          **{**self.files, **files},
                          extra_changed=LT.changed_runs("R", "D") if extra is None else extra)

  def stock_rows(self, *changes, C=None, listing="", datarefs=""):
    """The rows of stock_checks for the stock image with these changes."""
    return RC.stock_checks(self.planted(*changes, image=self.st), C or self.spec, listing, datarefs)

  def result(self, rows, cid):
    found = [r for r in rows if r[0] == cid]
    self.assertEqual(len(found), 1, (cid, [r[0] for r in rows]))
    return found[0][2]

  def fails(self, rows, *cids):
    for cid in cids:
      self.assertEqual(self.result(rows, cid), "FAIL", cid)

  def planted(self, *changes, image=None):
    """A copy of the image with (address, bytes) written into it."""
    img = bytearray(self.img if image is None else image)
    for at, new in changes:
      img[at:at + len(new)] = new
    return bytes(img)

  def flipped(self, at):
    return self.planted((at, bytes([self.img[at] ^ 1])))


class Stock(RegionTest):
  """Step 3."""
  RUNS = {2: ("3.11", "3.12", RC.REGION2), 3: ("3.11c", "3.12c", RC.REGION3), 4: ("3.11d", "3.12d", RC.REGION4)}

  def test_stock_image_passes(self):
    rows = self.stock_rows(listing=F.optional_input("EPS_LISTING"), datarefs=F.optional_input("EPS_DATAREFS"))
    self.assertEqual([r for r in rows if r[2] == "FAIL"], [])
    self.assertEqual({r[2] for r in rows if r[3] not in ("no EPS_LISTING", "no EPS_DATAREFS")}, {"PASS"})

  def test_run_is_not_erased(self):
    for n, (cid, _, region) in self.RUNS.items():
      with self.subTest(region=n):
        self.fails(self.stock_rows((region.run[0] + 0x134, b"\0")), cid)

  def test_reference_into_a_run(self):
    for n, (_, cid, region) in self.RUNS.items():
      target, outside = region.run[0] + 0x34, region.run[1] + 2
      for what, at, new in (("aligned word", 0x30000, be(target)), ("half-aligned word", 0x30002, be(target)),
                            ("odd word", 0x30001, be(target)),
                            ("movi20", 0x30010, movi20(target)), ("branch", outside, bra(outside, target))):
        with self.subTest(what, region=n):
          self.fails(self.stock_rows((at, new)), cid)
    with self.subTest("mov.l @(0x5B1D0,pc),r0 at 0x5B1C0"):
      self.fails(self.stock_rows((0x5B1C0, bytes.fromhex("d003"))), "3.12")
    with self.subTest("the self-test table's literal"):
      self.fails(self.stock_rows((RC.TBL_LIT, be(0x5B200))), "3.12")
    with self.subTest("the factor at 0x31070 is not multiplied any more"):
      self.fails(self.stock_rows((0x31078, bytes.fromhex("0009"))), "3.12c")

  def test_self_test_loop(self):
    for what, at, new in (("43 entries", 0x5A00D, b"\x2b"), ("8 bytes each", 0x5A01F, b"\x08"),
                          ("a second literal for the table", 0x30000, be(RC.TBL))):
      with self.subTest(what):
        self.fails(self.stock_rows((at, new)), "3.13")

  def test_layout_of_the_spec(self):
    first, second, third = self.spec.CAVE_REGIONS
    cal53, cal6 = self.spec.CAL53_ADDR, self.spec.CAL6_ADDR
    for what, changed in (
        ("no regions", {"CAVE_REGIONS": None}), ("one region", {"CAVE_REGIONS": (first,)}),
        ("two regions", {"CAVE_REGIONS": (first, second)}),
        ("region 1 over the calibration", {"CAVE_REGIONS": ((first[0], 0x50000), second, third)}),
        ("region 2 past 0x5C000", {"CAVE_REGIONS": (first, (second[0], 0x5C004), third)}),
        ("region 2 on stock's table", {"CAVE_REGIONS": (first, (0x5B1C0, second[1]), third)}),
        ("region 2 not aligned", {"CAVE_REGIONS": (first, (second[0] + 2, second[1]), third)}),
        ("region 2 is the whole run", {"CAVE_REGIONS": (first, RC.REGION2.run, third)}),
        ("region 3 starts too low", {"CAVE_REGIONS": (first, second, (0x57400, third[1]))}),
        ("region 3 ends too high", {"CAVE_REGIONS": (first, second, (third[0], third[1] + 0x20))}),
        ("region 3 not aligned", {"CAVE_REGIONS": (first, second, (third[0] + 2, third[1]))}),
        ("region 3 elsewhere", {"CAVE_REGIONS": (first, second, (0x57500, 0x57B00))}),
        ("enable block in the code window", {"CAL53_ADDR": 0x5BE00}),
        ("enable block 4 bytes higher", {"CAL53_ADDR": cal53 + 4}),
        ("torque block 4 bytes lower", {"CAL6_ADDR": cal6 - 4}), ("torque block of another length", {"CAL6_LENGTH": 64})):
      with self.subTest(what):
        C = self.spec_with(**changed)
        self.assertIsNotNone(RC.layout_problem(C))
        self.fails(self.stock_rows(C=C), "3.11", "3.11c", "3.11d")
        self.assertEqual([r[2] for r in self.rows(C=C)], ["FAIL"])              # step 7 stops at 7.4b


class Listings(RegionTest):
  """The disassembly listing and the list of data references, as made-up files and as the real ones."""

  def file(self, text):
    path = os.path.join(self.folder, "input.txt")
    F.write(text.encode(), path)
    return path

  def test_made_up_listing(self):
    for cid, line in (("3.5b", "0005a000\tmov.l @(0x5a050,pc),r6\t READ:0005b200\n"), ("3.5b", "0005b300\tnop\t\n"),
                      ("3.12L", "0005b126\tbra 0x5b1da\t\n"), ("3.5c", "00030000\tmov.l r1,r2\t READ:00057600\n"),
                      ("3.5c", "00057600\tnop\t\n"),
                      ("3.12Lc", "00056936\tbra 0x57840\t\n"), ("3.5d", "00030000\tmov.l r1,r2\t DATA:00047a00\n"),
                      ("3.5d", "0004826a\tbt 0x47ba8\t\n")):
      with self.subTest(line):
        self.fails(self.stock_rows(listing=self.file("00049042\tmov.l @(0x490cc,pc),r3\t\n" + line)), cid)

  def test_made_up_data_references(self):
    known = "0005b124\t0005a018\tPARAM\t0005a000\n0005b124\t0005a01c\tREAD\t0005a000\n"
    self.assertEqual(self.result(self.stock_rows(datarefs=self.file(known)), "3.9Lb"), "PASS")
    for cid, line in (("3.9Lb", "0005b300\t0005a01c\tREAD\t0005a000\n"), ("3.9Lb", "fff85d00\t0005b400\tWRITE\t-\n"),
                      ("3.9Lb", "0005b124\t00030000\tREAD\t-\n"), ("3.9Lc", "00057600\t00030000\tREAD\t-\n"),
                      ("3.9Ld", "00047a00\t00030000\tREAD\t-\n")):
      with self.subTest(line):
        self.fails(self.stock_rows(datarefs=self.file(known + line)), cid)

  @F.needs_listings
  def test_new_data_word_near_a_region(self):
    listing = F.optional_input("EPS_LISTING")
    self.fails(self.stock_rows((0x30000, be(0x5B118)), listing=listing), "3.13L")          # 0xB4 bytes below region 2
    self.fails(self.stock_rows((0x30000, be(0x57410)), listing=listing), "3.13Lc")


class Output(RegionTest):
  """Step 7."""

  def test_release_image_passes(self):
    """With the builder's sites, and with the sites derived from the compiled files."""
    for sites in (self.sites, None):
      rows = self.rows(sites=sites)
      self.assertEqual([r for r in rows if r[2] != "PASS"], [])
      self.assertEqual(len(rows), 16)
    self.assertEqual(RC.cave_windows(self.spec), [(0x4BB00, 0x50000), RC.REGION2.run, RC.REGION3.run, RC.REGION4.run])
    self.assertEqual(RC.scan_windows(self.spec)[0], (0x4BAB1, 0x50000))

  def test_code_differs_from_the_compiled_file(self):
    for at, cid in ((CR.R2_ORG + 0x10, "7.3b"), (CR.R3_ORGS[0] + 0x10, "7.3c"), (R4_CODE + 2, "7.7e"),
                    (RC.REGION4.run[1] - 1, "7.7e")):
      with self.subTest(hex(at)):
        self.fails(self.rows(self.flipped(at)), cid)

  def test_free_bytes_and_guards_are_used(self):
    """Behind the code, and in the guards at both ends of each run."""
    C, end2, end3 = self.spec, CR.R2_ORG + len(self.files["cave2"]), CR.R3_ORGS[0] + len(self.files["cave3"])
    self.assertTrue(end2 < C.CAL53_ADDR and end3 < C.CAL6_ADDR)
    for at, cids in (*((a, ("7.3b", "7.7b"))
                       for a in (0x5B1CC, CR.R2_ORG - 1, end2, C.CAL53_ADDR + C.CAL53_LENGTH, 0x5BFFF)),
                     *((a, ("7.3c", "7.7c"))
                       for a in (0x5749E, CR.R3_ORGS[0] - 1, end3, C.CAL6_ADDR + C.CAL6_LENGTH, 0x57BFF)),
                     *((a, ("7.7e",)) for a in (RC.REGION4.run[0], R4_CODE - 1))):
      with self.subTest(hex(at)):
        self.fails(self.rows(self.planted((at, b"\0"))), *cids)

  def test_site_missing_or_too_short(self):
    def without(name):
      return [s for s in self.sites if s[0] != name]
    for name, cids in ((AT.CODE2, ("7.3b",)), (AT.ENABLE_BLOCK, ("7.3b", "7.4b")), (AT.CODE3, ("7.3c",)),
                       (AT.TORQUE_BLOCK, ("7.3c", "7.4c")),
                       (AT.CODE4, ("7.4e", "7.7e")), (AT.TAIL, ("7.4b",))):
      with self.subTest(name):
        self.fails(self.rows(sites=without(name)), *cids)
        name, at, n, old, new = next(s for s in self.sites if s[0] == name)
        self.fails(self.rows(sites=[*without(name), (name, at, n - 1, old[:-1], new[:-1])]), cids[0])

  def test_site_in_the_wrong_place(self):
    lo2, lo3 = RC.REGION2.run[0], RC.REGION3.run[0]
    for cid, name, at, n in (("7.4b", AT.MAIN_CAL, lo2 + 300, 4), ("7.4b", AT.CODE1, lo2 + 400, 8),
                             ("7.4b", AT.CODE2, 0x5BFF8, 16),
                             ("7.4b", AT.ENABLE_BLOCK, CR.R2_ORG + 600, 12), ("7.4b", AT.TAIL, 0x4F000, 4),
                             ("7.4b", "another", lo2, 1),
                             ("7.4c", AT.CODE1, lo3 + 0x40, 8), ("7.4c", AT.TORQUE_BLOCK, self.spec.CAL6_ADDR + 4, 68),
                             ("7.4c", "another", lo3, 1),
                             ("7.4e", AT.CODE1, R4_CODE + 0x40, 8), ("7.4e", AT.CODE4, R4_CODE + 4, 8)):
      with self.subTest(f"{name} at {at:#x}"):
        self.fails(self.rows(sites=[*self.sites, (name, at, n, b"", b"")]), cid)

  def test_compiled_file_missing_or_too_long(self):
    for file, cid, window in (("cave2", "7.4b", CR.R2_END - CR.R2_ORG), ("cave3", "7.4c", CR.R3_END - CR.R3_ORGS[0]),
                              ("cave4", "7.4e", CR.R4_END - CR.R4_ORG), ("r1_tail", "7.4b", CR.R1T_END - CR.R1T_ORG)):
      for blob in (None, b"", self.files[file].ljust(window + 4, b"\x09")):
        with self.subTest(file, length=blob and len(blob)):
          self.fails(self.rows(**{file: blob}), cid)

  def test_tail_of_region_1(self):
    lo, hi = CR.R1T_ORG, CR.R1T_ORG + len(self.files["r1_tail"])
    for what, at in (("first byte", lo), ("last byte", hi - 1), ("between the code and it", CR.R1_ORG + CR.R1_CODE_LEN),
                     ("after it", hi),
                     ("the last byte before the calibration", self.spec.CAL_ADDR - 1)):
      with self.subTest(what):
        self.fails(self.rows(self.flipped(at)), "7.7t")
    self.fails(self.rows(r1_tail=None), "7.4b", "7.7t")

  def test_neighbours_in_the_flash_block(self):
    """7.5b: stock bytes around the regions, among them the byte behind the limit table and the one below region 3's run."""
    for at in (0x50000, 0x57400, LT.APP_END, 0x5749D, 0x5B1C8, 0x5B1CB, 0x5C000, 0x5FF7F):
      with self.subTest(hex(at)):
        self.fails(self.rows(self.flipped(at)), "7.5b")
    self.fails(self.rows(extra=()), "7.5b", "7.17")       # the raised table without its list

  def test_reference_from_outside(self):
    """A word, instruction or branch outside our regions that names one of them. Words are found by a second search too."""
    for region, refs, words in ((RC.REGION2, "7.12b", "7.13c"), (RC.REGION3, "7.12c", "7.13d"),
                                (RC.REGION4, "7.12e", "7.12e")):
      target, outside = region.run[0] + 0x34, region.run[1] + 2
      for what, at, new in (("aligned word", 0x30000, be(target)), ("half-aligned word", 0x30002, be(target)),
                            ("odd word", 0x30001, be(target)),
                            ("the main hook literal", self.spec.HOOK_LITERAL, be(target))):
        with self.subTest(what, region=region.number):
          self.fails(self.rows(self.planted((at, new))), refs, words)
      for what, at, new in (("movi20", 0x30010, movi20(target)), ("branch", outside, bra(outside, target))):
        with self.subTest(what, region=region.number):
          self.fails(self.rows(self.planted((at, new))), refs)
    self.fails(self.rows(self.planted((0x5B1C0, bytes.fromhex("d003")))), "7.12b")             # mov.l @(0x5B1D0,pc),r0
    self.fails(self.rows(self.planted((RC.TBL_LIT, be(0x5B200)))), "7.12b", "7.13c")


class ChangedList(RegionTest):
  """7.17: here, in region_checks, and in limit_tables."""

  def by_tables(self, img, C=None, variant="R", letter="D", sites=None):
    return LT.check_pinned_changes(self.st, bytes(img), variant, RC.cave_windows(self.spec), C or self.spec, sites,
                                   letter)[0]

  def test_one_byte_more_or_less(self):
    self.assertEqual(self.by_tables(self.img)[2], "PASS")
    last = LT.APP_VALS + 17
    for what, at, value in (("the last limit, not in the list", last, self.img[last] ^ 1),
                            ("a listed limit left stock", LT.APP_VALS + 1, None),
                            ("a listed CRC byte left stock", LT.CRC_B[2] + 1, None),
                            ("a byte of stock code", 0x30000, self.img[0x30000] ^ 1)):
      img = self.planted((at, bytes([self.st[at] if value is None else value])))
      with self.subTest(what):
        self.fails(self.rows(img), "7.17")
        row = self.by_tables(img)
        self.assertEqual(row[2], "FAIL")
        self.assertIn(f"'{at:#x}'", row[3])

  def test_letter_and_variant(self):
    self.assertEqual(self.by_tables(self.img, letter="C")[2], "FAIL")
    self.assertEqual(self.by_tables(self.planted((LT.LETTER_AT, b"C")))[2], "FAIL")
    self.assertEqual(self.by_tables(self.img, variant="K")[2], "FAIL")
    self.fails(self.rows(extra=LT.changed_runs("K", "D")), "7.17")

  def with_table(self, limits):
    """The release image with other limits in both tables, sealed again, and the sites outside our regions."""
    img = bytearray(self.img)
    img[LT.APP_AXIS:LT.APP_END] = img[LT.MON_AXIS:LT.MON_END] = LT.table_bytes(tuple(self.spec.ROM_R_AXIS), limits)
    seals.seal(img)
    sites = [(name, at, n, old, bytes(img[at:at + n])) for name, at, n, old, _ in self.sites
             if not RC._inside(at, RC.cave_windows(self.spec)) and old != img[at:at + n]]
    return bytes(img), sites

  def test_list_follows_the_table_or_refuses(self):
    """Every knot at its stock limit, next to it, and with stock's high byte. With today's list 7.10 and 7.17 refuse and
    print the rows that would be needed. With those rows all three rules pass on the same image."""
    C, stock, ours, pinned = self.spec, tuple(LT.STOCK_VALS), tuple(LT.ROM_R), LT.changed_set("R")
    tables = [(*ours[:k], v, *ours[k + 1:]) for k in range(9)
              for v in sorted({stock[k], stock[k] + 1, stock[k] + 0x100} - {ours[k]})]
    tables.append((*stock[:3], *ours[3:6], *stock[6:]))
    windows, spec_list = RC.cave_windows(C), RC.stock_changed_bytes(C)
    for table in tables:
      with self.subTest(table), mock.patch.object(C, "ROM_R_VALS", table):
        img, sites = self.with_table(table)
        changed = {i for i in range(len(img)) if img[i] != self.st[i]
                   and not RC._inside(i, windows)} - spec_list - {LT.LETTER_AT}
        rows = LT.rows_to_pin(self.st, C.ROM_R_AXIS, table)
        self.assertEqual({a + k for a, n in rows for k in range(n)}, changed)
        row = self.by_tables(img, sites=sites)
        self.assertEqual(row[2], "PASS" if changed == pinned else "FAIL")
        if changed != pinned:
          self.assertIn(", ".join(f"({a:#x}, {n})" for a, n in rows), row[3])
        in_block = any(LT.BLOCK_B[0] <= i < LT.BLOCK_B[1] for i in changed ^ pinned)
        self.assertEqual(LT.check_flash_block_b(self.st, img, "R")[0][2], "FAIL" if in_block else "PASS")
        with mock.patch.dict(LT.STOCK_CHANGED_BY_VARIANT, {"R": tuple(rows)}), mock.patch.object(LT, "ROM_R", table):
          for r in (self.by_tables(img, sites=sites), LT.check_flash_block_b(self.st, img, "R")[0],
                    RC.check_717(self.st, img, C, sites, LT.changed_runs("R", "D"))):
            self.assertEqual(r[2], "PASS", r)

  def test_sites_against_the_list(self):
    """A site missing, one too many, and a listed run that is shorter than the change."""
    judge = lambda sites, listed: RC.check_717(self.st, self.img, self.spec, sites, listed)[2]
    listed = LT.changed_runs("R", "D")
    self.assertEqual(judge(self.sites, listed), "PASS")
    self.assertEqual(judge([s for s in self.sites if s[0] != AT.MON_TABLE], listed), "FAIL")
    self.assertEqual(judge([*self.sites, ("another", 0x30000, 1, b"\0", b"\1")], listed), "FAIL")
    self.assertIn((LT.APP_VALS, 12), listed)
    self.assertEqual(judge(self.sites, [(a, 1) if a == LT.APP_VALS else (a, n) for a, n in listed]), "FAIL")


if __name__ == "__main__":
  unittest.main()
