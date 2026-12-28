"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The numbers in the image that limit the torque and the angle: stock's torque limit table and the monitor's copy of it, the
exact list of stock bytes that may change, and the values pinned in image_values.py.
"""
import copy
import os
import struct
import types
import unittest
from unittest import mock

import change_sites as AT
import image_fixtures as F
import image_values as IV
import limit_tables as LT
import region_checks as RC
import rom_cap_check
import seals
from image_fixtures import B, CR, flip
from stock_image import protected_ranges

CRC_B_AT = LT.CRC_B[2]
KNOT = lambda table, k: table + 2 * k


class TableTest(F.ImageTest):
  def setUp(self):
    super().setUp()
    self.pinned_table = tuple(LT.ROM_R)

  def changed_row(self, **torque):
    """The spec with other values in the torque block of R-S1."""
    row = copy.deepcopy(self.C.V6_CALS["R-S1"])
    row["cal6"].update(torque)
    return mock.patch.dict(self.C.V6_CALS, {"R-S1": row})

  def written(self, b, name, at):
    """The record of a site follows a planted byte, as if the builder had written it."""
    for k, (site, lo, n, old, _) in enumerate(b.sites):
      if site == name:
        assert lo <= at < lo + n
        b.sites[k] = (site, lo, n, old, bytes(b.img[lo:lo + n]))

  def changed_list(self, b):
    """The row of check 7.17 for the image as it is now."""
    return LT.check_pinned_changes(b.stock, bytes(b.img), b.variant, RC.cave_windows(b.C), b.C, b.sites, b.a.letter)[0]


class Calibrations(TableTest):
  def test_only_the_release_builds(self):
    """R-S1 passes every check. The enable word of the two others is not the pinned one, and only 7.20p says so."""
    self.assertEqual(sorted(self.C.V6_CALS), ["K-S0", "R-S0", "R-S1"])
    b = self.finish(self.build("R-S1"))
    self.assertEqual([c for c in b.checks if c[2] == "FAIL"], [])
    changed = {i for i in range(0x10000, 0x20000) if b.img[i] != b.stock[i]}
    self.assertTrue(changed and changed <= {*range(LT.MON_AXIS, LT.MON_END), *range(CRC_B_AT, CRC_B_AT + 4)})
    self.assertEqual(b.img[LT.APP_AXIS:LT.APP_END], b.img[LT.MON_AXIS:LT.MON_END])
    self.assertEqual(b.cal_id, self.C.cal_id_of(b.cal_blob, b.cal53_blob, b.cal6_blob))
    self.out = os.path.join(self.folder, "others")
    for name in ("K-S0", "R-S0"):
      with self.subTest(name):
        self.refuse_image("7.20p", cal=name, contains="v53_en 190, pinned 2046")
        b = self.build(name)
        self.listen_to(b, "none")
        self.finish(b)
        self.assertEqual([c[0] for c in b.checks if c[2] == "FAIL"], ["7.20p"])
        self.out = os.path.join(self.folder, name)

  def test_torque_block_against_the_specs_rules(self):
    with self.changed_row(ceil6=[2209, *self.C.V6_CALS["R-S1"]["cal6"]["ceil6"][1:]]):
      self.refuse_image("5.2", contains="ceil6[0] 2209")

  def test_torque_rates(self):
    """A rate over the monitor's, and one that rises with speed: refused by the spec, and by the builder without the spec."""
    C = self.C
    raw = lambda values=None: C.cal6_bytes(C.cal6_words(C.cal6_values() if values is None else values))
    for what, k, rate in (("over the largest rate", 0, C.MON6[0] + 1), ("rises", 1, 9000)):
      rates = list(C.V6_CALS["R-S1"]["cal6"]["rl6"])
      rates[k] = rate
      with self.subTest(what), self.changed_row(rl6=rates):
        self.refuse_image("5.2", contains="rl6")
        with mock.patch.multiple(C, serialise_cal6=raw, cal6_check=lambda blob: None):
          self.refuse_image("5.13", contains="rl6")

  def test_variant_disagrees(self):
    C = self.C
    row = dict(copy.deepcopy(C.V6_CALS["R-S1"]), rom_variant=0)               # the row says K, its torque block R
    with mock.patch.dict(C.V6_CALS, {"R-S1": row}):
      self.refuse_image("5.12")
    row = copy.deepcopy(C.V6_CALS["K-S0"])
    # a stock-table image that raises the torque
    row["cal6"]["raise_mask"] = C.QUAL_SETS
    with mock.patch.dict(C.V6_CALS, {"K-S0": row}):
      self.refuse_image("5.13", cal="K-S0", contains="variant K calibration raises the torque")

  def test_speeds_of_the_torque_rows(self):
    C = self.C
    for name in ("AXIS6", "RECIP6"):
      with self.subTest(name), mock.patch.object(LT, name, (0, *getattr(LT, name)[1:])):
        self.refuse_image("5.13", contains="AXIS6 / RECIP6")
    ceilings = IV.PINNED["R-S1"]["ceil6"]
    self.assertEqual([LT.interp6(ceilings, v) for v in range(601)], [C.interp6(ceilings, v) for v in range(601)])


class LimitTable(TableTest):
  """The raised table and the monitor's copy of it."""

  def test_monitor_copy_left_stock(self):
    def plant(b):
      b.img[LT.MON_AXIS:LT.MON_END] = b.stock[LT.MON_AXIS:LT.MON_END]
      b.sites = [s for s in b.sites if s[0] != AT.MON_TABLE]
    self.refuse_image("7.10", plant)

  def test_crc_word(self):
    """Wrong, and left as stock's. The 16-bit sum is right, so only the CRC says so."""
    def wrong(b):
      b.img[CRC_B_AT + 3] ^= 0x01
      seals.apply_seals(b.img, ("sum16",))
      self.assertEqual(LT.check_flash_block_b(b.stock, bytes(b.img), "R")[0][2], "FAIL")

    def stale(b):
      b.img[CRC_B_AT:CRC_B_AT + 4] = b.stock[CRC_B_AT:CRC_B_AT + 4]
      seals.apply_seals(b.img, ("sum16",))
    for plant in (wrong, stale):
      with self.subTest(plant.__name__):
        self.refuse_image("7.9", plant, sealed=False)

  def test_the_two_copies_differ(self):
    """rom_cap_check reads both copies and refuses first. 7.20a refuses it by itself."""
    self.refuse_image("7.10b", flip(LT.MON_VALS + 3))
    self.refuse_alone("7.20a", flip(LT.MON_VALS + 3))
    self.refuse_alone("7.20a", flip(LT.MON_AXIS + 5))

  def test_values_of_the_table(self):
    """One knot moved in the spec's table, at raw speeds 40 80 90 100 120 160 200 220 240."""
    for what, k, value, cid in (("under stock at a knot", 1, 1300, "7.20b"),
                                ("under stock between two knots", 1, 1378, "7.20b"),
                                ("over 2208", 0, 2209, "7.20b"), ("rises with speed", 3, 1240, "7.20b"),
                                ("not the pinned table", 3, 1190, "7.20c")):
      table = (*self.pinned_table[:k], value, *self.pinned_table[k + 1:])
      with self.subTest(what), mock.patch.object(self.C, "ROM_R_VALS", table):
        self.refuse_image(cid)
        self.refuse_alone(cid)

  def test_speeds_of_the_table(self):
    C, axis = self.C, tuple(LT.ROM_R_AXIS)
    for what, speeds in (("one knot 0.5 km/h higher", (*axis[:2], 91, *axis[3:])),
                         ("stock's speeds", tuple(C.STOCK_LIM_AXIS))):
      with self.subTest(what), mock.patch.object(C, "ROM_R_AXIS", speeds):
        self.refuse_alone("7.20a")
    with self.subTest("speeds that do not rise"), mock.patch.object(C, "ROM_R_AXIS", (*axis[:2], 80, *axis[3:])):
      with self.assertRaisesRegex(ValueError, "must rise"):
        self.finish(self.build())
    self.refuse_alone("7.20b", flip(LT.APP_AXIS + 5, 0x08))              # raw speed 90 becomes 82
    for cid in ("7.3", "7.6"):
      self.refuse_alone(cid, flip(LT.APP_AXIS + 1), cal="K-S0")          # a stock-table image leaves the speeds alone

  def test_where_the_table_may_rise(self):
    axis, t = tuple(LT.ROM_R_AXIS), self.pinned_table
    for table, speeds, want in (
        (t, axis, []),
        # from 50 to 60 km/h, under the 45 km/h value
        ((*t[:3], 1182, 1200, *t[5:]), axis, []),
        ((*t[:3], 1182, t[2], *t[5:]), axis, []),
        ((*t[:3], 1182, t[2] + 1, *t[5:]), axis, [4]),                         # over it
        ((*t[:3], t[2] + 1, 1145, *t[5:]), axis, [3]),                         # from 45 to 50 km/h
        ((*t[:3], 1182, 1200, *t[5:]), (*axis[:3], 101, *axis[4:]), [4]),
        ((1724, 1724, 1552, 1379, 1130, 1247, 862, 862, 862), LT.STOCK_AXIS, []),
        ((1724, 1724, 1552, 1379, 1130, 1380, 862, 862, 862), LT.STOCK_AXIS, [5])):
      with self.subTest(table):
        self.assertEqual(LT.rom_rises(table, speeds), want)

  def test_our_ceiling_over_the_table(self):
    """A valid torque block whose ceiling is over the table where the spec does not say so, and the other way round."""
    ceilings = list(self.C.V6_CALS["R-S1"]["cal6"]["ceil6"])
    ceilings[3] = 1400
    with self.changed_row(ceil6=ceilings):
      self.refuse_image("7.20p", contains="ceil6")
      self.refuse_alone("7.20d")
    self.assertEqual(self.C.V6_ROM_EXCEED["R-S1"], ((), 0))
    with mock.patch.dict(self.C.V6_ROM_EXCEED, {"R-S1": ((300,), 1)}):
      self.refuse_image("7.20d")

  def test_stock_table_image_changed(self):
    def through_the_builder(b):
      b.put(AT.APP_TABLE, LT.APP_VALS, bytes(LT.table_bytes(LT.ROM_R_AXIS, LT.ROM_R)[18:]),
            b.stock[LT.APP_VALS:LT.APP_END])
    self.refuse_image("refused", through_the_builder, cal="K-S0", contains="limit table")

    def application(b):
      b.img[LT.APP_VALS + 1] ^= 0x01
      seals.seal(b.img)
      # 7.10 is about the other copy
      self.assertEqual(LT.check_flash_block_b(b.stock, bytes(b.img), "K")[0][2], "PASS")
      self.assertTrue(any(lo <= LT.APP_VALS + 1 < hi for lo, hi, _ in b.protected))

    def monitor(b):
      b.img[LT.MON_VALS + 1] ^= 0x01
      seals.seal(b.img)
      self.assertEqual(LT.check_flash_block_b(b.stock, bytes(b.img), "K")[0][2], "FAIL")
    for plant in (application, monitor):
      with self.subTest(plant.__name__):
        self.refuse_image("7.3", plant, cal="K-S0")

  def test_earlier_tables(self):
    """Two tables on stock's speeds that are legal in themselves. The build, and four checks each alone, refuse them."""
    for table in ((2208, 2208, 1900, 1720, 1360, 1300, 1095, 1025, 862),
                  (2208, 2208, 1900, 1720, 1360, 1300, 1095, 862, 862)):
      with mock.patch.multiple(self.C, ROM_R_VALS=table, ROM_R_AXIS=tuple(LT.STOCK_AXIS)):
        for cid in ("7.10", "7.17", "7.20a", "7.20c"):
          with self.subTest(table, cid=cid):
            text = self.refuse_alone(cid)
            if cid == "7.10":
              self.assertIn("pinned but left stock ['0x1d11b'", text)
            if cid == "7.20c":
              self.assertIn(f"builder {list(LT.ROM_R)}", text)

  def test_our_arithmetic_is_tested_elsewhere(self):
    """7.20d compares two results of the same function, so it can't show that the function matches the EPS. These two do."""
    self.assertTrue(os.path.isfile(os.path.join(B.ROOT, "emulator", "rom_fullscale.py")))
    tests = os.path.join(F.SPEC, "tests")
    self.assertTrue(any(b"def test_rom_line_fw_is_the_firmware_arithmetic" in F.read(tests, f)
                        for f in os.listdir(tests) if f.endswith(".py")))


class SpeedCaps(unittest.TestCase):
  """rom_cap_check: the raised table at 55 and 60 km/h."""

  def image(self, vals, monitor=None):
    img = bytearray(0x60000)
    for at, table in ((LT.APP_AXIS, vals), (LT.MON_AXIS, monitor or vals)):
      img[at:at + 36] = LT.table_bytes(LT.ROM_R_AXIS, table)
    return bytes(img)

  def test_caps(self):
    t = tuple(LT.ROM_R)
    rom_cap_check.check_or_stop(self.image(t))
    for table, monitor in (((*t[:4], 1181, *t[5:]), None), ((*t[:3], 1300, *t[4:]), None), (t, (*t[:4], 1181, *t[5:]))):
      with self.subTest(table=table, monitor=monitor), self.assertRaises(ValueError):
        rom_cap_check.check_or_stop(self.image(table, monitor))


class ChangedBytes(TableTest):
  """7.10 and 7.17: the stock bytes that change are exactly the pinned ones."""

  def test_pinned_list(self):
    C = self.C
    self.assertEqual(LT.changed_runs("K"), [])
    self.assertEqual(LT.changed_runs("K", "D"), [(LT.LETTER_AT, 1)])
    # the low bytes of all speeds but the last, and the limit bytes that are not stock's, in both copies; the CRC-B word
    own = [(o, 1) for o in range(1, 17, 2)] + [(18, 12), (31, 1)]
    want = [(at + o, n) for at in (LT.APP_AXIS, LT.MON_AXIS) for o, n in own] + [(CRC_B_AT, 4)]
    self.assertEqual(LT.changed_runs("R"), want)
    self.assertEqual(LT.changed_runs("R", "D"), want + [(LT.LETTER_AT, 1)])
    for bad in (("X",), (None,), ("R", "E")):
      with self.subTest(bad), self.assertRaises(ValueError):
        LT.changed_runs(*bad)
    crc = set(range(CRC_B_AT, CRC_B_AT + 4))
    self.assertEqual(LT.table_differences(LT.ROM_R_AXIS, LT.ROM_R, LT.STOCK_AXIS, LT.STOCK_VALS) | crc,
                     LT.changed_set("R"))
    self.assertEqual(LT.table_differences(C.ROM_R_AXIS, C.ROM_R_VALS, C.STOCK_LIM_AXIS, C.STOCK_LIM_VALS) | crc,
                     LT.changed_set("R"))
    self.assertFalse(LT.changed_set("R") & RC.stock_changed_bytes(C))
    self.assertEqual(self.build_variant("R").extra_changed(), LT.changed_runs("R", "D"))

  def build_variant(self, variant):
    b = self.build()
    b.variant = variant
    return b

  def test_byte_outside_the_list(self):
    """The last knot is inside the table but its limit is stock's."""
    at = KNOT(LT.APP_VALS, 8) + 1

    def plant(b):
      b.img[at] ^= 0x01
      self.written(b, AT.APP_TABLE, at)
      row = self.changed_list(b)
      self.assertEqual(row[2], "FAIL")
      self.assertIn(f"changed outside the list ['{at:#x}']", row[3])
    self.refuse_image("7.10b", plant)
    self.refuse_alone("7.17", plant)
    # one more knot in the spec's table: 7.10 sees the monitor's copy
    table = (*self.pinned_table[:7], 863, self.pinned_table[8])
    with mock.patch.object(self.C, "ROM_R_VALS", table):
      self.refuse_image("7.10", contains=f"changed but not pinned ['{KNOT(LT.MON_VALS, 7) + 1:#x}']")
      self.refuse_alone("7.17", contains=f"{KNOT(LT.APP_VALS, 7) + 1:#x}")

  def test_listed_byte_left_stock(self):
    def plant(site, at):
      def f(b):
        b.img[at] = b.stock[at]
        self.written(b, site, at)
      return f
    application, monitor = plant(AT.APP_TABLE, LT.APP_VALS + 1), plant(AT.MON_TABLE, LT.MON_VALS + 1)
    self.refuse_image("7.10b", application)
    self.refuse_alone("7.17", application, contains=f"pinned but left stock ['{LT.APP_VALS + 1:#x}']")
    self.refuse_image("7.10", monitor, contains=f"pinned but left stock ['{LT.MON_VALS + 1:#x}']")
    self.refuse_alone("7.17", monitor)

  def test_byte_of_the_raised_table_in_a_stock_table_image(self):
    for at, first in ((LT.APP_VALS, "7.3"), (LT.MON_VALS + 15, "7.3"), (CRC_B_AT + 2, "7.9")):
      def plant(b, at=at):
        b.img[at] ^= 0x01
        if at < CRC_B_AT:
          seals.seal(b.img)
        row = self.changed_list(b)
        self.assertEqual(row[2], "FAIL")
        self.assertIn(f"changed outside the list ['{at:#x}'", row[3])
      with self.subTest(hex(at)):
        self.refuse_image(first, plant, cal="K-S0", sealed=False)
        b = self.build("K-S0")
        self.listen_to(b, "7.17")
        with self.assertRaises(B.BuildError) as error:
          self.finish(b, plant, sealed=False)
        self.refused(error, "7.17", hex(at))

  def test_spec_table_and_list_disagree(self):
    """Until the list follows the spec's table, the build is refused. Then the builder's own copy of the table refuses it."""
    C = self.C

    def judged(b):
      row = self.changed_list(b)
      self.assertEqual(row[2], "FAIL")
      self.assertIn("consts.ROM_R_VALS changes ['0x1d13d', '0x5667d'] unlike the pinned list", row[3])
    with mock.patch.object(C, "ROM_R_VALS", (*self.pinned_table[:-1], self.pinned_table[-1] + 1)):
      self.refuse_alone("7.17", judged)
    table = (*self.pinned_table[:6], C.STOCK_LIM_VALS[6], *self.pinned_table[7:])
    with mock.patch.object(C, "ROM_R_VALS", table):
      self.refuse_image("7.10", contains="pinned but left stock")
      rows = tuple(LT.rows_to_pin(self.stock, C.ROM_R_AXIS, table))
      with mock.patch.dict(LT.STOCK_CHANGED_BY_VARIANT, {"R": rows}):
        self.refuse_image("7.17", contains="limit_tables.ROM_R does not give the pinned list")
        with mock.patch.object(LT, "ROM_R", table), mock.patch.object(IV, "ROM_R", table):
          # all three agree now; our own ceiling is over the lower table
          self.refuse_image("7.20d")

  def test_protected_ranges(self):
    """A stock-table image keeps both tables. A raised one is held byte for byte by the checks above instead."""
    org = CR.R3_ORGS[0]
    k, r = ({(lo, hi) for lo, hi, _ in protected_ranges(v, org)} for v in "KR")
    tables = {(LT.APP_AXIS, LT.APP_VALS), (LT.APP_VALS, LT.APP_END), (LT.MON_AXIS, LT.MON_VALS),
              (LT.MON_VALS, LT.MON_END)}
    self.assertEqual((k - r, r - k), (tables, set()))
    self.assertTrue({(0x5749E, org), (CR.CAL6_ADDR + CR.CAL6_LENGTH, 0x57C00)} <= r)
    self.assertFalse([1 for lo, hi in r if lo < LT.MON_END and LT.MON_AXIS < hi or lo < LT.APP_END and LT.APP_AXIS < hi])


class RowSet(TableTest):
  """0.3: the raised table the spec has loaded belongs to its image number."""

  def test_other_set_from_the_environment(self):
    for name, code, text in (("no_such_set", 3, "not in v6_rows.json"), ("TEST2", 2, "REFUSED: 0.3 ")):
      with self.subTest(name):
        r = self.command(V6_ROW_SET=name)
        self.assertEqual((r.returncode, F.files_in(self.out)), (code, []))
        self.assertIn(text, r.stdout + r.stderr)

  def test_set_and_image_number(self):
    ask = lambda number, name: LT.row_set_refusal(types.SimpleNamespace(V6_IMAGE_NO=number, V6_ROW_SET=name))
    for number in (125, 126):
      self.assertIsNone(ask(number, "G4_1850"))
    self.assertIn("needs 'G4_1850'", ask(125, "G2_1850"))
    self.assertIn("no set is named", ask(5, "G4_1850"))
    with mock.patch.dict(LT.ROW_SET_OF_IMAGE, {5: "one", 6: "two"}), mock.patch.object(LT, "ROW_SET_PINNED", "one"):
      self.assertIsNone(ask(5, "one"))
      self.assertIn("needs 'two'", ask(6, "one"))
      self.assertIn("holds the values of 'one'", ask(6, "two"))


class PinnedValues(TableTest):
  """7.20h to 7.20p on the finished image."""

  def test_every_pinned_value(self):
    """7.20p, with one bit changed in each word it compares. The block's own sum is left as it is."""
    C, torque, enable = self.C, CR.CAL6_ADDR, CR.CAL53_ADDR
    release = C.CAL_ADDR + C.CAL_OFFSETS["rl_release_d"][0]
    places = [*((f"ceiling {k}", torque + 4 * (4 + k) + 3, "ceil6") for k in range(6)),
              *((f"rate {k}", torque + 4 * (10 + k) + 3, "image number" if k == 0 else "rl6") for k in range(6)),
              ("floor", torque + 15, "ceil_floor"), ("largest word", torque + 67, "lim_max"),
              ("runaway count", torque + 69, "tc_wa"),
              ("its speed", torque + 71, "tc_wv"), ("raised sets", torque + 5, "raise_mask"),
              ("stage", torque + 8, "stage"),
              ("variant", torque + 9, "rom_variant"), ("enable word", enable + 5, "v53_en"),
              ("sets", enable + 7, "set_mask"),
              ("complement of the enable word", enable + 9, "complements"), ("release step", release + 3, "rl_release_d")]
    b = self.finish(self.build())

    def judge(img, name="R-S1", number=C.V6_IMAGE_NO):
      return IV.check_pinned_values(bytes(img), name, C.CAL_ADDR, C.CAL_OFFSETS["rl_release_d"], enable, torque,
                                    number)[0]
    self.assertEqual(judge(b.img)[2], "PASS")
    for what, at, text in places:
      with self.subTest(what):
        img = bytearray(b.img)
        img[at] ^= 0x01
        row = judge(img)
        self.assertEqual(row[2], "FAIL")
        self.assertIn(text, row[3])
    self.assertEqual([judge(b.img, *x)[2] for x in (("R-S0",), ("R-S9",), ("R-S1", C.V6_IMAGE_NO + 1))], ["FAIL"] * 3)
    self.out = os.path.join(self.folder, "again")
    self.refuse_alone("7.20p", flip(torque + 69), contains="tc_wa")

  def test_enable_bits_the_code_lacks(self):
    number, enable = self.C.V6_IMAGE_NO, CR.CAL53_ADDR
    with mock.patch.dict(IV.EN_BITS_OF_IMAGE, {number: 0x00BA}):
      self.refuse_image("7.20p", contains="bits [2]")
    with mock.patch.dict(IV.EN_BITS_OF_IMAGE, clear=True):
      self.refuse_image("7.20p", contains="bits [1, 2, 3, 4, 5, 7]")

    def more(b):                                                       # 0x07FE and its complement
      b.img[enable + 4:enable + 6], b.img[enable + 8:enable + 10] = b"\x07\xfe", b"\xf8\x01"
    with mock.patch.dict(IV.EN_BITS_OF_IMAGE, {number: 0x00BE}):
      self.refuse_alone("7.20p", more, contains="bits [6, 8, 9, 10]")
      self.finish(self.build())

  def test_angle_row(self):
    C = self.C
    at = C.CAL_ADDR + C.CAL_OFFSETS["clamp_row"][0]
    for k in (0, 137, 600):
      with self.subTest(speed=k):
        self.refuse_alone("7.20i", flip(at + 2 * k + 1), contains=f"other words at raw speed {k}")
        self.refuse_alone("7.20k", flip(at + 2 * k + 1), contains="clamp_row")

    def another_row(b):                                                # every angle 5 percent smaller
      row = struct.unpack_from(">601H", b.img, at)
      struct.pack_into(">601H", b.img, at, *(max(1, x * 95 // 100) for x in row))
    for name in ("R-S1", "K-S0"):
      with self.subTest(name):
        self.refuse_alone("7.20i", another_row, cal=name)

  def test_angle_limit_of_zero(self):
    """7.20h reads the image: the spec's own rule still holds."""
    C = self.C
    for field, k, size, text in (("clamp_row", 0, 2, "raw speed 0 "), ("clamp_row", 333, 2, "raw speed 333 "),
                                 ("clamp_row", 600, 2, "raw speed 600 "),
                                 ("cap_a", 0, 4, "raw speed 0..600 ")):
      at = C.CAL_ADDR + C.CAL_OFFSETS[field][0] + size * k

      def zero(b):
        b.img[at:at + size] = bytes(size)
        self.assertTrue(b.C.clamp_floor_ok(b.cal))
      with self.subTest(field=field, k=k):
        self.refuse_image("7.8", zero)
        self.refuse_alone("7.20h", zero, contains=text)
        b = self.build()
        b.step5_cal()
        b.step6_write()
        b.img[at:at + size] = (1).to_bytes(size, "big")                # 1 is the lowest limit allowed
        judge = IV.check_angle_floor(bytes(b.img), C.CAL_ADDR, C.CAL_OFFSETS["clamp_row"], C.CAL_OFFSETS["cap_a"], C)
        self.assertEqual(judge[0][2], "PASS")

  def test_main_words(self):
    """7.20k: every word of the main block but the two that follow from the others."""
    C, b = self.C, self.finish(self.build())
    judge = lambda img, name="R-S1": IV.check_main_words(bytes(img), name, C.CAL_ADDR, C.CAL_OFFSETS)[0]
    self.assertEqual(judge(b.img)[2], "PASS")
    for field, (off, kind, n) in C.CAL_OFFSETS.items():
      size = IV.FORMAT_OF[kind][1]
      for k in {0, n - 1}:
        img = bytearray(b.img)
        img[C.CAL_ADDR + off + (k + 1) * size - 1] ^= 0x01
        row = judge(img)
        with self.subTest(field, k=k):
          self.assertEqual(row[2], "PASS" if field in IV.FOLLOW_THE_BYTES else "FAIL")
          if row[2] == "FAIL":
            self.assertIn(field, row[3])
    self.assertEqual([judge(b.img, name)[2] for name in ("K-S0", "R-S9")], ["FAIL", "FAIL"])
    with mock.patch.object(IV, "REFERENCE_SHA256", "0" * 64), self.assertRaisesRegex(ValueError, "not the pinned file"):
      judge(b.img)

  def test_divisor_and_stock_constants(self):
    C = self.C
    at = C.CAL_ADDR + C.CAL_OFFSETS["h_lo"][0]
    size = IV.FORMAT_OF[C.CAL_OFFSETS["h_lo"][1]][1]
    self.refuse_alone("7.20j", flip(at + size - 1))
    self.refuse_alone("7.20l", flip(IV.MOTOR_SPEED_CLAMP[0] + 1))
    self.refuse_alone("7.20n", flip(IV.FB_TERM_LIMIT[0] + 1))


if __name__ == "__main__":
  unittest.main()
