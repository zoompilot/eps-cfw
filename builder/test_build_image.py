"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The builder from its inputs to the written files: the stock image, the spec, the compiled code, the calibration, writing and
sealing. image_fixtures.py explains how a fault is planted. The first argument of refuse...() is the check that must refuse it.
"""
import contextlib
import io
import json
import os
import re
import shutil
import struct
import unittest
from unittest import mock

import image_fixtures as F
import limit_tables as LT
import seals
from image_fixtures import B, CR, S, be, flip, needs_all_inputs, sha
from stock_image import LKAS_OUTPUT, TXID_LIT, TXID_TABLE, f188_string


def word(at, value, form=">I"):
  """A plant that writes one number into the stock image."""
  return lambda img: struct.pack_into(form, img, at, value)


class StockImage(F.ImageTest):
  """Steps 1 to 3: any other stock image is refused."""

  def test_size_and_hash(self):
    path = os.path.join(self.folder, "stock.bin")
    F.write(self.stock[:-2], path)
    self.refuse("1.1", "--stock", path)
    F.write(self.stock[:0x30000] + bytes([self.stock[0x30000] ^ 1]) + self.stock[0x30001:], path)
    self.refuse("1.2", "--stock", path)

  def test_site_is_not_as_expected(self):
    C = self.C
    hook, engage = C.HOOK_LITERAL, C.SEED_HOOK_LITERAL
    plants = (
      ("2.1", "main hook literal", word(hook, LKAS_OUTPUT + 2)),
      ("2.2", "main hook instruction", word(0x49042, 0xD323, ">H")),
      ("2.4", "software ID byte", word(0x37ED7, 0x2B, ">B")),
      ("2.4b", "part number letter", word(LT.LETTER_AT, 0x42, ">B")),
      ("2.5", "init-data byte", word(0x4BAB0, 0x01, ">B")),
      ("2.6", "a used byte in region 1's flash", word(0x4F800, 0x00, ">B")),
      ("2.10", "validity key", word(0x5FFFE, 0xB7C9, ">H")),
      ("2.11", "engage hook literal", word(engage, C.SEED_HOOK_STOCK + 4)),
      ("2.12", "debounce limit", word(C.DEB_LIMIT_ROM, 0x007D, ">H")),
      ("2.14", "transmit ID entry", word(C.TX_ID_SITE, 0x6B4 << 2, ">H")),
      ("2.14", "the new transmit ID is already in the table", word(C.TX_ID_SITE + 2, C.ADDR_FB_FAST << 2, ">H")),
      ("2.14", "a second pointer to the transmit ID table", word(0x5FF04, TXID_TABLE)),
      ("2.14", "a second reader of its literal", word(0x38D00, 0xD000 | (TXID_LIT - (0x38D00 + 4)) // 4, ">H")),
      ("2.15", "a used byte in region 2's flash", word(0x5B300, 0x00, ">B")),
      ("2.15c", "a used byte in region 3's flash", word(0x57800, 0x00, ">B")),
      ("2.16", "limit table", word(LT.APP_VALS, 1723, ">H")),
      ("2.16", "the monitor's copy of the limit table", word(LT.MON_VALS, 1723, ">H")),
    )
    for cid, what, plant in plants:
      with self.subTest(what):
        self.refuse_stock(cid, plant, contains=hex(C.DEB_LIMIT_ROM) if cid == "2.12" else None)

  def test_checksum_word_is_not_stocks(self):
    for cid, at in (("2.7", 0x1FFE0), ("2.8", 0x1FFE4), ("2.9", 0x5FF80)):
      with self.subTest(cid):
        self.refuse_stock(cid, lambda img, at=at: img.__setitem__(at + 1, img[at + 1] ^ 1), sealed=False)

  def test_reference_into_our_flash_or_ram(self):
    C, reader = self.C, 0x48BB0
    load = 0xD100 | (C.SEED_HOOK_LITERAL - (reader + 4)) // 4               # mov.l @(disp,pc),r1
    plants = (
      ("3.1", "the main hook's target a second time", word(0x5FF00, LKAS_OUTPUT)),
      ("3.1", "the same at an odd address", word(0x5FF01, LKAS_OUTPUT)),
      ("3.1b", "the engage hook's target a second time", word(0x5FF01, C.SEED_HOOK_STOCK)),
      ("3.2", "a word that names region 1", word(0x5FF00, 0x0004C000)),
      ("3.2", "a known word with another value", word(0x43888, 0x0004BAB2)),
      ("3.3", "movi20 #0xFFF85E00,r1", word(0x5FF00, 0x01805E00)),
      ("3.9b", "a second reader of the engage literal", word(reader, load, ">H")),
    )
    for cid, what, plant in plants:
      with self.subTest(what):
        self.refuse_stock(cid, plant)


class Spec(F.ImageTest):
  """A spec that is incomplete, or that does not match the builder or the compiled code."""

  def test_address_or_id_differs(self):
    C = self.C
    with mock.patch.object(C, "HOOK_LITERAL", C.HOOK_LITERAL + 4):
      self.refuse("2.0", contains="HOOK_LITERAL")
    with mock.patch.object(C, "TX_ID_PATCH", (0x21A << 2).to_bytes(2, "big")):
      self.refuse("2.14")

  def test_name_missing(self):
    with mock.patch.object(self.C, "PINNED_STOCK_WORDS"):
      del self.C.PINNED_STOCK_WORDS
      self.refuse("0.1", contains="PINNED_STOCK_WORDS")

  def test_change_list_incomplete(self):
    C = self.C
    for site in (C.SEED_HOOK_LITERAL, C.TX_ID_SITE):
      short = tuple(row for row in C.STOCK_BYTES_CHANGED if row[0] != site)
      with self.subTest(hex(site)), mock.patch.object(C, "STOCK_BYTES_CHANGED", short):
        self.refuse("7.17")

  def test_firmware_was_built_with_other_constants(self):
    with mock.patch.object(self.C, "CAL_VERSION", self.C.CAL_VERSION - 1):
      self.refuse("4.21", contains="CAL_VERSION")

  def test_calibration_moved(self):
    """Past the end of the flash, over region 1, and to a free place that is not the one the code reads."""
    C, first = self.C, self.C.CAVE_REGIONS[0][0]
    for what, cid, at, text in (("ends past 0x50000", "4.7", 0x4F100, hex(0x4F100 + C.CAL_LENGTH)),
                                ("over region 1", "4.7", 0x4EE00, None),
                                ("4 bytes lower", "4.21", C.CAL_ADDR - 4, "CAL_ADDR")):
      with self.subTest(what), mock.patch.multiple(C, CAL_ADDR=at, CAVE_REGIONS=((first, at), *C.CAVE_REGIONS[1:])):
        with mock.patch.object(CR, "MAIN_CAL_ADDR", at, create=True):       # cave_regions.py moved alike
          self.refuse(cid, contains=text)

  def spec_copy(self, name, added=""):
    """A copy of the spec folder, with lines added to consts.py."""
    folder = os.path.join(self.folder, name)
    shutil.copytree(F.SPEC, folder, ignore=shutil.ignore_patterns("__pycache__", "tests"))
    if added:
      self.add_line(folder, "consts.py", added)
    return folder

  def add_line(self, folder, file, text="# one more line"):
    with open(os.path.join(folder, file), "a") as f:
      f.write(text + "\n")

  def test_spec_folder(self):
    """A file that is missing, and one that is not the one the firmware was built from: each file the spec's hash covers."""
    for k, file in enumerate(getattr(self.C, "SPEC_FILES", ("consts.py",))):
      with self.subTest(file), F.other_spec():
        folder = self.spec_copy(f"spec{k}")
        self.add_line(folder, file, "" if file.endswith(".json") else "# one more line")
        self.refuse("4.20", "--spec", folder, contains="builder")
    with F.other_spec():
      os.remove(os.path.join(folder, "engage_seed.py"))
      self.refuse("0.1", "--spec", folder, contains="engage_seed.py")

  # What a spec of several files adds to consts.py.
  SEVERAL_FILES = """
SPEC_FILES = ("consts.py", "limits.py")
def spec_sha256():
  import hashlib, os
  folder = os.path.dirname(os.path.abspath(__file__))
  return hashlib.sha256(b"".join(open(os.path.join(folder, f), "rb").read() for f in SPEC_FILES)).hexdigest()
"""

  def test_spec_of_several_files(self):
    """The builder takes consts.spec_sha256(). A change in a file other than consts.py is refused like one in consts.py."""
    folder, cave = self.spec_copy("spec", self.SEVERAL_FILES), self.cave()
    self.add_line(folder, "limits.py")
    header = cave.read("src/gen_consts.h").decode()

    def compare():
      """Check 4.20 with the spec folder as it is now."""
      with F.other_spec():
        b = B.Build(B.parse_args(self.args("--spec", folder, "--cave-dir", cave.folder)), F.quiet)
        b.load_spec()
        b.cave_provenance()
        return b

    def firmware_says(text):
      cave.write("src/gen_consts.h", re.sub(r"\S+ sha256 [0-9a-f]{64}", text, header).encode())
    names = ("consts.py", "limits.py")
    whole = sha(b"".join(F.read(folder, f) for f in names))
    for label in ("consts.py", "spec"):
      firmware_says(f"{label} sha256 {whole}")
      b = compare()
      self.assertEqual((b.consts_sha, b.cave_consts_sha), (whole, whole))
      self.assertEqual({f: b.spec_files[f] for f in names}, {f: sha(F.read(folder, f)) for f in names})
      self.assertTrue({"reference_model.py", "engage_seed.py", "confirmed_cals.py"} <= set(b.spec_files))
      b.elf_sha = b.cal_id = b.cave_sha = b.cal_blob = b""
      self.assertEqual(b.stamp_fields("")["consts_sha256"], whole)
    for text in (f"consts.py sha256 {sha(F.read(folder, 'consts.py'))}", f"spec sha256 {whole[:-1]}", "",
                 f"spec sha256 {whole} consts.py sha256 {sha(b'')}"):
      with self.subTest(header=text), self.assertRaisesRegex(B.BuildError, "^4.20 "):
        firmware_says(text)
        compare()
    firmware_says(f"spec sha256 {whole}")
    self.add_line(folder, "limits.py")
    with self.assertRaisesRegex(B.BuildError, "^4.20 "):
      compare()
    os.remove(os.path.join(folder, "limits.py"))
    with self.assertRaisesRegex((B.BuildError, OSError), "limits.py"):
      compare()
    for k, half in enumerate(("SPEC_FILES = None", "spec_sha256 = None", "SPEC_FILES = ('limits.py',)",
                              "spec_sha256 = lambda: 'x'")):
      folder = self.spec_copy(f"half{k}", self.SEVERAL_FILES + half)
      self.add_line(folder, "limits.py")
      with self.subTest(half), self.assertRaisesRegex(B.BuildError, "^0.1 spec: "):
        compare()


class CompiledCode(F.ImageTest):
  """Step 4: what the code does. test_layout.py has the faults of its files and places."""

  def function(self, name):
    """(start, end) of a function of the compiled code."""
    b = F.shared_build()
    lo = next(at for at, n in b.names.items() if n == name)
    return lo, min((at for at in b.starts if at > lo), default=1 << 32)

  def insns(self, lo, hi):
    """{address: (first halfword, second halfword, length)}."""
    return {a: x for a, x in F.shared_build().decode["insns"].items() if lo <= a < hi}

  def loaded_by_movi20(self, name, wanted):
    """The first movi20 in the function that loads a wanted value: its second halfword holds the low 16 bits."""
    lo, hi = self.function(name)
    return next(a for a, kind, v in F.shared_build().decode["consts"] if kind == "movi20" and lo <= a < hi and wanted(v))

  def literal(self, value):
    """The place of a word that occurs once in region 1."""
    found = S.find_all(F.shared_build().cave_blob, be(value))
    self.assertEqual(len(found), 1)
    return CR.R1_ORG + found[0]

  def region(self, n):
    b = F.shared_build()
    return {1: b.text, 2: b.r2.code, 3: b.r3.code, 4: b.r4.code}[n]

  def test_forbidden_instruction(self):
    """`ldc r0,sr` in the place of a nop, in every region."""
    for n in (1, 2, 3, 4):
      at = next((a for a, x in sorted(self.insns(*self.region(n)).items()) if x[0] == 0x0009), None)
      with self.subTest(region=n):
        self.assertIsNotNone(at)
        self.refuse_cave("4.9", self.cave().patch(at, bytes.fromhex("400e")).seal(), contains=hex(at))

  def test_read_of_an_address_outside_the_lists(self):
    b = F.shared_build()
    allowed = {a for a, _ in b.A.SNAPSHOT}
    at = self.loaded_by_movi20("_snapshot", lambda v: v in allowed and v >> 12 == 0xFFF85)
    self.refuse_cave("4.10a", self.cave().patch(at + 2, b"\x50\x00").seal(), contains="0xfff85000")
    allowed = {a for a, _ in b.C.V53_READS}
    self.assertNotIn(0xFFF80100, allowed)
    lo, hi = self.region(2)
    at = next(a for a, kind, v in b.decode["consts"] if kind == "movi20" and lo <= a < hi and v in allowed
              and v >> 16 == 0xFFF8
              and b.decode["insns"][a][0] >> 4 & 0xF == 8)
    self.refuse_cave("4.10a", self.cave().patch(at + 2, b"\x01\x00").seal(), contains="0xfff80100")

  def test_region_3_touches_the_engage_block(self):
    """A 32-bit mov.l @(disp12,r13) in region 3, moved from our state block to a word of the engage block."""
    b, C = F.shared_build(), self.C
    listed = {a for a, _ in b.A.SNAPSHOT}
    for kind, register in (("R", 4), ("W", 8)):                         # where the instruction holds the base register
      at = min(a for a, k, ea, size in b.decode["access"] if k == kind and size == 4 and ea is not None
               and C.STATE_BASE <= ea < C.STATE_BASE + C.STATE_SIZE and self.region(3)[0] <= a < self.region(3)[1]
               and b.decode["insns"][a][2] == 4 and b.decode["insns"][a][0] >> 12 == 3
               and b.decode["insns"][a][0] >> register & 0xF == 13)
      target = next(x for x in range(C.SEED_BASE, C.SEED_BASE + C.SEED_SIZE, 4) if kind == "W"
                    or not listed & set(range(x, x + 4)))
      second = b.decode["insns"][at][1] & 0xF000 | (target - C.STATE_BASE) // 4
      with self.subTest(kind):
        self.refuse_cave("4.10a", self.cave().patch(at + 2, struct.pack(">H", second)).seal(), contains=hex(target))

  def test_main_entry_leaves_elsewhere(self):
    self.refuse_cave("4.10a", self.cave().patch(self.literal(LKAS_OUTPUT), be(0x4A440)).seal(),
                     contains="jump target 0x4a440")

  def test_call_into_the_middle_of_a_function(self):
    b = F.shared_build()
    functions, (lo, hi) = set(b.region1_functions()), self.region(3)
    called = min(v for a, kind, v in b.decode["consts"] if kind == "literal" and lo <= a < hi and v in functions)
    cave = self.cave()
    for o in S.find_all(b.r3.blob, be(called)):
      cave.patch(lo + o, be(called + 4))
    self.refuse_cave("4.10a", cave.seal(), contains=hex(called + 4))

  def test_main_entry_writes_the_engage_block(self):
    """_stage_magic clears the state block from STATE_BASE; from SEED_BASE it would clear the engage routine's block."""
    C = self.C
    at = self.loaded_by_movi20("_stage_magic", lambda v: v == C.STATE_BASE)
    self.refuse_cave("4.10a", self.cave().patch(at + 2, struct.pack(">H", C.SEED_BASE & 0xFFFF)).seal(),
                     contains=hex(C.SEED_BASE))

  def test_engage_entry(self):
    """The engage entry calls another stock function, writes the main block, or writes where the walk can't tell."""
    C, b = self.C, F.shared_build()
    self.refuse_cave("4.10b", self.cave().patch(self.literal(C.SEED_HOOK_STOCK), be(C.SEED_HOOK_STOCK + 4)).seal(),
                     contains=hex(C.SEED_HOOK_STOCK + 4))
    at = self.loaded_by_movi20("_seed_put", lambda v: v == C.SEED_BASE)
    self.refuse_cave("4.10b", self.cave().patch(at + 2, struct.pack(">H", C.STATE_BASE + 0x100 & 0xFFFF)).seal(),
                     contains=hex(C.STATE_BASE + 0x100)[:-1])
    from_memory = struct.pack(">HH", 0x6042 | (b.decode["insns"][at][0] & 0xF00), 0x0009)      # mov.l @r4,Rn; nop
    self.refuse_cave("4.10b", self.cave().patch(at, from_memory).seal(), contains="address not computable")

  def test_build_id(self):
    """The byte `mov #BUILD_ID,Rn` in the function that fills the identification page, in regions 1 and 2."""
    b, C = F.shared_build(), self.C
    at = C.STATE_BASE + C.STATE_FIELDS["tx_slow"][0] + 4
    for name, n, build_id, others in (("_frame_slow", 1, C.BUILD_ID_R1, [C.BUILD_ID_R1 + 1]),
                                      ("_frame_slow_v53", 2, C.BUILD_ID, [C.BUILD_ID + 1, C.BUILD_ID - 1])):
      (lo, hi), (org, end), blob = self.function(name), self.region(n), {1: b.cave_blob, 2: b.r2.blob}[n]
      starts = [v for v in b.starts if org <= v < end]
      for other in others:
        hits = []
        for a in (a for a, x in self.insns(lo, hi).items() if x[0] >> 12 == 0xE and x[0] & 0xFF == build_id):
          changed = bytearray(blob)
          changed[a + 1 - org] = other
          decoded = S.decode_cave(bytes(changed), org, end, starts, fixed={13: C.STATE_BASE})
          if S.const_byte_stores(bytes(changed), org, decoded, lo, hi, at) == [other]:
            hits.append(a)
        with self.subTest(name, other=hex(other)):
          self.assertEqual(len(hits), 1)
          self.refuse_cave("4.16", self.cave().patch(hits[0] + 1, bytes([other])).seal(),
                           contains=f"region {n} [{other}]")

  def test_firmware_does_not_name_its_spec(self):
    cave = self.cave()
    os.remove(cave.path("src/gen_consts.h"))
    self.refuse_cave("4.20", cave, contains="records its spec")


class Calibration(F.ImageTest):
  def moved(self, name="R-S1", **main):
    """The spec with other values in the calibration's main block."""
    row = self.C.V6_CALS[name]
    return mock.patch.dict(self.C.V6_CALS, {name: dict(row, main=dict(row["main"], **main))})

  def test_unknown_or_invalid(self):
    self.refuse_image("5.1", cal="no_such_calibration")
    with self.moved(d_max=self.C.STOCK_OUT_CLAMP + 1):
      self.refuse_image("5.2", contains="d_max")

  def test_main_block_changed_after_serialising(self):
    C, real = self.C, self.C.serialise_cal

    def one_byte(cal, for_car=False):
      b = bytearray(real(cal, for_car=for_car))
      b[0x40] ^= 0x01
      return bytes(b)

    def other_version(cal, for_car=False):              # with the sum made right again: only the version is wrong
      b = bytearray(real(cal, for_car=for_car))
      struct.pack_into(">i", b, C.CAL_OFFSETS["version"][0], C.CAL_VERSION - 1)
      struct.pack_into(">H", b, C.CAL_LENGTH - 2, 0)
      struct.pack_into(">H", b, C.CAL_LENGTH - 2, -sum(struct.unpack(f">{len(b) // 2}H", b)) & 0xFFFF)
      return bytes(b)
    for change, text in ((one_byte, None), (other_version, "version")):
      with self.subTest(change.__name__), mock.patch.object(C, "serialise_cal", change):
        self.refuse_image("5.5", contains=text)

  @needs_all_inputs
  def test_car_build_of_changed_values(self):
    """The spec's own rules for a car refuse one count more in a field."""
    for cid, field in (("5.2", "ki_q16"), ("5.2", "ks_q16"), ("5.2", "kf_d"), ("5.2", "seed_n"), ("5.1", "h_lo")):
      v = self.C.v6_cal("R-S1")[0][field]
      more = [*v[:-1], v[-1] + 1] if isinstance(v, (list, tuple)) else v + 1
      with self.subTest(field), self.moved(**{field: more}):
        self.refuse(cid, "--for-car", contains=field)

  @needs_all_inputs
  def test_car_build_without_the_specs_refusals(self):
    """5.9 compares with confirmed_cals.py on its own. It still refuses when the spec's car rules let everything pass."""
    C, CONFIRMED = self.C, F.shared_build().CC.CONFIRMED
    with mock.patch.object(C, "car_refusals", lambda cal: []):
      with self.moved(kf_d=[56] * 6):
        self.refuse("5.9", "--for-car", contains="kf_d")
    with mock.patch.dict(CONFIRMED, {"R-S1": dict(CONFIRMED["R-S1"], d_max=CONFIRMED["R-S1"]["d_max"] - 1)}):
      self.refuse("5.9", "--for-car", contains="d_max")
    with mock.patch.dict(CONFIRMED):
      CONFIRMED["R-S1-copy"] = CONFIRMED.pop("R-S1")
      self.refuse("5.9", "--for-car", contains="not a confirmed calibration")


class Writing(F.ImageTest):
  def written(self, letter="D"):
    b = self.build(letter=letter)
    b.step5_cal()
    b.step6_write()
    return b

  def test_protected_places(self):
    b = self.written()
    for at, n, what in ((0x0100, 1, "boot block"), (0x7FFF, 2, "boot block"), (0x4BAB1, 1, "erased gap"),
                        (0x4BAFF, 2, "erased gap"),
                        (0x55108, 1, "monitor off"), (0x4A71E, 4, "lkas_output clamp"), (0x1D41E, 4, "monitor clamp"),
                        (0x43888, 4, "pinned word"), (0x48B38, 4, "engage hook instructions"),
                        (0x56438, 2, "re-arm hold"),
                        (0x5B1CC, 1, "guard"), (0x5749E, 1, "guard")):
      with self.subTest(hex(at)), self.assertRaises(B.BuildError) as error:
        b.put("a test", at, bytes(n), b.stock[at:at + n])
      self.refused(error, "refused", what)

  def test_limit_tables_of_a_stock_table_image(self):
    b = self.build("K-S0")
    b.step5_cal()
    b.step6_write()
    for at in (LT.APP_AXIS, LT.APP_VALS, LT.MON_AXIS, LT.MON_VALS):
      with self.subTest(hex(at)), self.assertRaises(B.BuildError) as error:
        b.put("a test", at, bytes(2), b.stock[at:at + 2])
      self.refused(error, "refused", "limit table")

  def test_site_does_not_hold_the_expected_bytes(self):
    b = self.written()
    with self.assertRaises(B.BuildError) as error:
      b.put("a test", 0x30000, b"\0\0", b"\1\1")
    self.refused(error, "refused", "original bytes")

  def test_change_that_belongs_to_no_site(self):
    self.refuse_image("7.3", flip(0x30000))

  def test_protected_place_changed_under_the_name_of_a_site(self):
    def plant(b):
      at = LT.APP_VALS
      b.img[at] ^= 0x01
      b.sites.append(("region 1 code", at, 1, b.stock[at:at + 1], bytes(b.img[at:at + 1])))
    self.refuse_image("7.6", plant, cal="K-S0")

  def test_checksums_of_the_stock_image(self):
    rows = seals.verify_seals(self.stock)
    self.assertTrue(all(ok for *_, ok in rows))
    self.assertEqual([stored for _, stored, *_ in rows[:3]], [0xE7146298, 0x36CB9B5B, 0x594A])

  def test_checksum_order(self):
    for order in (("sum16", "crc_b", "crc_a"), ("crc_a", "sum16", "crc_b"), ("sum16", "crc_a", "crc_b"),
                  ("crc_a", "crc_b")):
      with self.subTest(order), self.assertRaises(B.BuildError):
        seals.seal(bytearray(self.stock), order)
    img = bytearray(self.stock)                         # what the rule prevents: the sum first, then the words it covers
    img[0x15000] ^= 0x01
    seals.apply_seals(img, ("sum16", "crc_a", "crc_b"))
    self.assertEqual([ok for *_, ok in seals.verify_seals(img)], [True, True, False, True])
    seals.seal(img)
    self.assertTrue(all(ok for *_, ok in seals.verify_seals(img)))

  def test_checksum_not_computed_again(self):
    def stale(b):
      b.img[0x5FF80:0x5FF82] = b.stock[0x5FF80:0x5FF82]
    self.refuse_image("7.9", stale, sealed=False)


class WholeBuild(F.ImageTest):
  def files(self, folder):
    return {f: F.read(folder, f) for f in F.files_in(folder)}

  def test_same_files_from_another_folder(self):
    one = self.run_build()
    first, other, here = self.files(self.out), os.path.join(self.folder, "second"), os.getcwd()
    try:
      os.chdir("/")
      two = self.run_build("--out", other)
    finally:
      os.chdir(here)
    self.assertEqual(first, self.files(other))
    self.assertEqual(one.image_sha, two.image_sha)
    self.assertEqual({f[len(one.stem):] for f in first},
                     {".bin", ".bin.sha256", ".map.txt", ".cal.txt", ".diff.json", ".report.txt"})
    self.assertTrue(all(f.startswith(one.stem) and f.startswith("TEST-ONLY-NOT-FOR-CAR_ksd5-m1_b16_R-S1_")
                        for f in first))

    self.assertEqual([c for c in one.checks if c[2] == "FAIL"], [])
    if not F.ABSENT:
      self.assertEqual([c for c in one.checks if c[2] != "PASS"], [])
    img = first[one.stem + ".bin"]
    self.assertEqual((sha(img), len(img)), (one.image_sha, len(self.stock)))
    self.assertEqual(f188_string(img).rstrip(b"\0"), b"KSD5+3210X+D+00")
    self.assertEqual(img[self.C.TX_ID_SITE:self.C.TX_ID_SITE + 2], self.C.TX_ID_PATCH)
    report = json.loads(first[one.stem + ".diff.json"])
    self.assertEqual((report["kind"], report["unattributed"], report["confirmed_cals"]["problems"]), ("TEST", [], []))
    self.assertEqual({row["site"] for row in report["changed_runs"]},
                     {name for name, _, _, old, new in one.sites if old != new})

  def test_shared_build_is_a_whole_build(self):
    """The other tests start from a copy of one shared build. It gives the same image and the same checks."""
    whole, copied = self.run_build(), self.finish(self.build())
    self.assertEqual((whole.image_sha, whole.checks), (copied.image_sha, copied.checks))

  def test_every_check_has_a_name_and_passes_once_or_more(self):
    b = self.finish(self.build())
    self.assertGreaterEqual(len({cid for cid, *_ in b.checks}), 150)
    self.assertTrue(all(cid and name for cid, name, *_ in b.checks))

  def test_command(self):
    """The program: a build that passes, one that is refused, and one that can't start."""
    r = self.command()
    self.assertEqual(r.returncode, 0, r.stderr)
    self.assertIn("TEST IMAGE, NOT FOR A CAR", r.stdout)
    self.assertEqual(len(F.files_in(self.out)), 6)
    shutil.rmtree(self.out)
    r = self.command("--cal", "no_such_calibration")
    self.assertEqual((r.returncode, F.files_in(self.out)), (2, []))
    self.assertIn("REFUSED: 5.1 ", r.stderr)

  def test_options(self):
    def refused(*extra):
      err = io.StringIO()
      with contextlib.redirect_stderr(err), self.assertRaises(SystemExit):
        B.parse_args(self.args(*extra))
      return err.getvalue()
    self.assertIn("never for a car", refused("--for-car", "--mutant", "gain off"))
    self.assertIn("firmware/build.sh", refused("--cave-dir", os.path.join(self.folder, "none")))
    self.assertIn("EPS_STOCK_IMAGE", refused("--stock", ""))
    self.assertIn("SH_TC", refused("--toolchain", ""))
    refused("--for-car", "--test")
    a = B.parse_args(self.args())
    self.assertEqual((a.cal, a.letter, a.for_car), ("R-S1", "D", False))

  @needs_all_inputs
  def test_optional_input_missing(self):
    """A test build records the check as skipped. A car build stops."""
    self.assertEqual({cid for cid, _, result, _ in self.run_build("--fix-checksums", "", "--capstone-python", "").checks
                      if result == "SKIP"},
                     {"4.19", "7.11"})
    shutil.rmtree(self.out)
    for option, cid in (("--listing", "3.9L"), ("--datarefs", "3.9Lb"), ("--capstone-python", "4.19"),
                        ("--fix-checksums", "7.11")):
      with self.subTest(option):
        self.refuse(cid, "--for-car", option, "", contains="a car build runs every check")


if __name__ == "__main__":
  unittest.main()
