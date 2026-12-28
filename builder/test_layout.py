"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Where the parts of the image are and that every copy of them agrees: the files of the firmware build, the call literals of
region 1, region 1's tail, the torque and enable blocks, and the part number's letter.
"""
import json
import os
import struct
import unittest
from unittest import mock

import change_sites as AT
import image_fixtures as F
import image_values as IV
import limit_tables as LT
import region_checks as RC
from image_fixtures import B, CR, S, be, flip, sha
from stock_image import TAIL_SECTION as TAIL

TAIL_WORD = min(CR.V6_IN_R1T)                                # region 1's call literal that names the tail


class FirmwareFiles(F.ImageTest):
  def test_healthy_parts_copied_and_sealed_pass(self):
    """An unchanged copy, sealed again by the helper, passes step 4, so a refusal below comes from its plant."""
    cave = self.cave().seal()
    with cave.pins():
      b = self.check_cave(cave)
    self.assertEqual([c for c in b.checks if c[2] == "FAIL"], [])
    self.assertEqual({c[0] for c in b.checks if c[2] == "SKIP"} - {"4.19"}, set())
    self.assertTrue({"4.3", "4.5", "4.6", "4.36", "4.17t", "4.43"} <= {c[0] for c in b.checks if c[2] == "PASS"})

  def test_file_is_not_the_listed_one(self):
    """cave.sha256 lists the files; one changed bit in any of them. cave.bin sealed again still is not its ELF's code."""
    for name, cid in (("cave.bin", "4.1"), ("cave.elf", "4.1"), ("cave2.bin", "4.30"), ("cave2.elf", "4.30"),
                      ("cave_r1.elf", "4.30"),
                      ("cave3.bin", "4.30"), ("cave3.elf", "4.40"), ("cave4.bin", "4.30")):
      cave = self.cave()
      data = cave.read(name)
      data[0x100] ^= 0x01
      cave.write(name, data)
      with self.subTest(name):
        self.refuse_cave(cid, cave)
        if name == "cave.bin":
          self.refuse_cave("4.6", cave.seal())

  def test_file_or_region_missing(self):
    for name, cid in (("cave.bin", "4.0"), ("cave2.bin", "4.30"), ("cave_r1.elf", "4.30"), ("regions.json", "4.30"),
                      ("cave3.bin", "4.40"),
                      ("cave4.bin", "4.45"), ("cave1t.bin", "4.36")):
      cave = self.cave()
      os.remove(cave.path(name))
      with self.subTest(name):
        self.refuse_cave(cid, cave, contains="missing")
    with self.subTest("region 3 not in regions.json"):
      self.refuse_cave("4.30", self.cave().regions(lambda data: data["regions"].pop(2)))

  def test_asked_for_other_files(self):
    for option, cid in (("cave_sha256", "4.1b"), ("cave2_sha256", "4.30b"), ("cave3_sha256", "4.40b")):
      b = self.build()
      setattr(b.a, option, "0" * 64)
      with self.subTest(option), self.assertRaises(B.BuildError) as error:
        b.step4_cave()
      self.refused(error, cid)

  def test_region_1_is_pinned(self):
    """A changed region 1 whose files all agree is refused by its pin."""
    self.refuse_cave("4.34", self.cave().patch(CR.R1_ORG + 0x40, b"\x00\x09").seal(), pinned=False)

  def test_self_check_limit(self):
    """The one limit at 80 km/h that is judged apart from the pin."""
    import cave_files
    self.refuse_cave("4.34c", self.cave().patch(cave_files.BAND_AT, be(cave_files.BAND + 1)).seal(), pinned=False)

  def test_reference_region_1(self):
    cave = self.cave()
    data = cave.read("cave_v52ref.bin")
    data[0x40] ^= 0x01
    cave.write("cave_v52ref.bin", data)
    self.refuse_cave("4.34b", cave, pinned=False)
    # pinned as changed: one byte more differs than the function's
    self.refuse_cave("4.34b", cave)
    cave = self.cave()
    data = cave.read("cave_v52.bin")
    data[0x40] ^= 0x01
    cave.write("cave_v52.bin", data)
    self.refuse_cave("4.35", cave, pinned=False)

  def test_generated_header_names_another_place(self):
    for name in ("R1T_ORG", "CAL6_ADDR", "CAL6_LENGTH", "R3_END"):
      cave = self.cave()
      lines = cave.read("src/gen_consts.h").decode().split("\n")
      cave.write("src/gen_consts.h",
                 "\n".join(f"#define {name} 0x57B00" if x.split()[:2] == ["#define", name] else x
                           for x in lines).encode())
      with self.subTest(name):
        self.refuse_cave("4.21", cave, contains=name)


class CallLiterals(F.ImageTest):
  """4.43: the words of region 1 that name functions in the other regions and in the tail."""

  def word(self, at, value):
    cave = self.cave()
    self.assertTrue(cave.patch_file("cave.bin", CR.R1_ORG, at, be(value)) and cave.patch_elf("cave.elf", at, be(value)))
    return cave.seal()

  def test_word_of_the_tail_names_another_address(self):
    for what, value in (("into the function", CR.R1T_ORG + 4), ("the function it replaces", CR.V6_LITERALS[TAIL_WORD][1]),
                        ("region 3", CR.R3_ORGS[0])):
      with self.subTest(what):
        self.refuse_cave("4.43", self.word(TAIL_WORD, value), contains=hex(TAIL_WORD))

  def test_word_of_another_region_names_the_tail(self):
    at = min(a for a, row in CR.V6_LITERALS_BASE.items() if row[0] == "g_ok")
    self.refuse_cave("4.43", self.word(at, CR.R1T_ORG), contains=hex(at))

  def test_engage_entry_names_region_3(self):
    b = F.shared_build()
    found = S.find_all(b.cave_blob, be(b.cave_elf["symbols"]["_seed_tick"]))
    self.assertEqual(len(found), 1)
    self.refuse_cave("4.43", self.cave().patch(CR.R1_ORG + found[0], be(b.r3_org)).seal())

  def test_second_word_names_the_tail(self):
    """A word that is no call literal, changed alike in region 1's own ELF and in its references: only the rule that no other
    word names the tail is left to refuse it."""
    at = CR.R1_ORG + (CR.R1_CODE_LEN & ~3) - 4
    self.refuse_cave("4.43", self.cave().patch(at, be(CR.R1T_ORG)).seal(), contains="words naming region 1's tail")

  def test_list_in_regions_json(self):
    key = f"0x{TAIL_WORD:x}"

    def other_address(data):
      data["tail_literals"][key]["new"] = hex(CR.R1T_ORG + 4)

    def tail_word_among_the_others(data):
      data["literals"].update(data.pop("tail_literals"))
      data["tail_literals"] = {}

    def other_word_with_the_tails(data):
      data["tail_literals"]["0x4e110"] = data["literals"].pop("0x4e110")
    for change in (other_address, tail_word_among_the_others, other_word_with_the_tails):
      with self.subTest(change.__name__):
        self.refuse_cave("4.43", self.cave().regions(change))


class Tail(F.ImageTest):
  """Region 1's tail: one function between region 1's code and the main calibration, in four files."""
  AT = CR.R1T_ORG + 0x21

  def test_one_copy_differs(self):
    for name, cid, org in (("cave1t.bin", "4.36", CR.R1T_ORG), ("cave.bin", "4.6", CR.R1_ORG), ("cave.elf", "4.6", None),
                           ("cave3.elf", "4.36", None)):
      cave = self.cave()
      new = bytes([cave.read("cave1t.bin")[0x21] ^ 1])
      changed = cave.patch_elf(name, self.AT, new) if org is None else cave.patch_file(name, org, self.AT, new)
      with self.subTest(name):
        self.assertTrue(changed)
        self.refuse_cave(cid, cave.seal())

  def test_every_copy_differs_from_the_listed_hash(self):
    cave = self.cave()
    cave.patch(self.AT, bytes([cave.read("cave1t.bin")[0x21] ^ 1]))
    self.refuse_cave("4.36", cave.seal(tail=False), contains="regions.json tail")

  def test_outside_its_place(self):
    length = len(F.read(F.CAVE, "cave1t.bin"))
    for what, fields in (("4 bytes higher", {"addr": CR.R1T_ORG + 4}),
                         ("right behind the code", {"addr": CR.R1T_ORG - 2}),
                         ("over its end", {"size": CR.R1T_END - CR.R1T_ORG + 4}), ("not code", {"flags": 2})):
      cave = self.cave()
      cave.section("cave.elf", TAIL, **fields)
      with self.subTest(what):
        self.refuse_cave("4.3", cave.seal())
    with self.subTest("only cave3.elf has it elsewhere"):
      cave = self.cave()
      cave.section("cave3.elf", TAIL, addr=CR.R1T_ORG + 4)
      self.refuse_cave("4.41", cave.seal())
    with self.subTest("longer than its space"):
      cave = self.cave()
      cave.write("cave1t.bin", cave.read("cave1t.bin") + bytes(CR.R1T_END - CR.R1T_ORG - length + 1))
      self.refuse_cave("4.36", cave.seal(), contains="leave")

  def test_section_with_another_name(self):
    for name, cid in (("cave.elf", "4.3"), ("cave3.elf", "4.41")):
      cave = self.cave()
      cave.section(name, TAIL, name=".text1x")
      with self.subTest(name):
        self.refuse_cave(cid, cave.seal())
    # known by its place, whatever its name, and refused anywhere else
    with self.subTest("a section of region 3"):
      cave = self.cave()
      cave.section("cave.elf", ".rodata3", name=".rodataX")
      cave.section("cave.elf", ".rodataX", addr=0x50000)
      self.refuse_cave("4.3", cave.seal())

  def test_bytes_before_it_are_used(self):
    cave = self.cave()
    self.assertTrue(cave.patch_file("cave.bin", CR.R1_ORG, CR.R1_ORG + CR.R1_CODE_LEN, b"\0"))
    self.refuse_cave("4.6", cave.seal())

  def test_second_function_in_it(self):
    real = S.read_elf

    def with_one_more(blob):
      elf = real(blob)
      if TAIL in elf["sections"]:
        elf["symbols"]["_second_function"] = CR.R1T_ORG + 0x10
      return elf
    with mock.patch.object(S, "read_elf", with_one_more):
      self.refuse_cave("4.36", self.cave())

  def test_code_is_decoded_and_walked(self):
    """A forbidden instruction in the tail, and a store into the engage block, although every hash agrees."""
    b, C = F.shared_build(), self.C
    lo, hi = b.tail
    code = {a: x for a, x in b.decode["insns"].items() if lo <= a < hi}
    self.assertGreater(len(code), 20)
    self.assertIn(lo, b.paths["main"].funcs)
    at = min(a for a, x in code.items() if x[2] == 2)
    self.refuse_cave("4.9", self.cave().patch(at, bytes.fromhex("400e")).seal(), contains=hex(at))             # ldc r0,sr
    at = min(a for a, kind, ea, size in b.decode["access"] if kind == "W" and size == 4 and a in code
             and code[a][2] == 4 and ea is not None
             and C.STATE_BASE <= ea < C.STATE_BASE + C.STATE_SIZE and code[a][0] >> 12 == 3
             and code[a][0] >> 8 & 0xF == 13)
    # mov.l Rm,@(disp12,r13)
    second = struct.pack(">H", code[at][1] & 0xF000 | (C.SEED_BASE - C.STATE_BASE) // 4)
    self.refuse_cave("4.10a", self.cave().patch(at + 2, second).seal(), contains=hex(C.SEED_BASE))

  def test_in_the_image(self):
    for what, at in (("in the tail", self.AT), ("before it", CR.R1_ORG + CR.R1_CODE_LEN),
                     ("the 16 bytes before the calibration", CR.R1T_END)):
      with self.subTest(what):
        self.refuse_alone("7.7t", flip(at))
    self.refuse_alone("7.8", flip(self.AT))
    self.refuse_alone("7.7", flip(CR.R1T_END))

  def test_site_moved(self):
    def plant(b):
      b.sites = [(name, at + 4 if name == AT.TAIL else at, *rest) for name, at, *rest in b.sites]
    self.refuse_alone("7.4b", plant, contains="region 1's tail")


class CalibrationBlocks(F.ImageTest):
  """The torque block at the end of region 3 and the enable block at the end of region 2."""

  def test_torque_block_inside_region_3s_code_window(self):
    """The write is refused, and so is an image that has it there."""
    other = 0x57B00
    b = self.build()
    b.step5_cal()
    with mock.patch.object(CR, "CAL6_ADDR", other), self.assertRaises(B.BuildError) as error:
      b.step6_write()
    self.refused(error, "refused")

    def plant(b):
      n = CR.CAL6_LENGTH
      b.img[other:other + n], b.img[CR.CAL6_ADDR:CR.CAL6_ADDR + n] = b.cal6_blob, b"\xff" * n
      b.sites = [(name, other if name == AT.TORQUE_BLOCK else at, *rest) for name, at, *rest in b.sites]
    for cid in ("7.4c", "7.8c", "7.20p"):
      with self.subTest(cid):
        self.refuse_alone(cid, plant)
    with mock.patch.object(self.C, "CAL6_ADDR", other), self.assertRaises(CR.CaveRegionError):
      CR.layout6(self.C)

  def test_torque_block_length_and_sum(self):
    C = self.C
    block = C.serialise_cal6(C.v6_cal("R-S1")[1])
    self.assertEqual(IV.cal6_problems(block, tuple(C.MON6), C.QUAL_SETS), [])
    self.assertEqual(IV.cal6_problems(block[:64], tuple(C.MON6), C.QUAL_SETS), ["length 64"])
    real = C.serialise_cal6

    def bad_sum(values=None):
      b = bytearray(real(values))
      b[11] ^= 0x01
      return bytes(b)
    with mock.patch.object(C, "serialise_cal6", bad_sum):
      self.refuse_image("5.13", contains="halfword sum")

  def test_torque_block_rules(self):
    """Each rule of the builder's own, on a block whose sum is right."""
    C = self.C
    for name, field, value, text in (
        ("R-S1", "lim_max", 1886, "largest word of the table 1886"), ("R-S1", "tc_wa", 31, "runaway count 31"),
        ("R-S1", "tc_wa", 128, "runaway count 128"), ("R-S1", "tc_wv", 69, "lowest speed 69"),
        ("R-S1", "tc_wv", 601, "lowest speed 601"),
        ("R-S1", "ceil_floor", 861, "ceil_floor 861"),
        ("R-S1", "ceil6", [1724, 1379, 1178, 1121, 1016, 1017], "ceil6[5] 1017"),
        ("R-S1", "rl6", [8743, 8739, 7946, 5296, 5296, 5295], "rl6[5] 5295"),
        ("R-S1", "rl6", [8739, 8739, 7946, 5296, 5296, 5296], "image number"), ("K-S0", "tc_wa", 48, "not raised"),
        ("K-S0", "v_end", 209, "end of the raise 209")):
      with self.subTest(f"{name} {field} {value}"):
        block = C.cal6_bytes(C.cal6_words({**C.v6_cal(name)[1], field: value}))
        problems = IV.cal6_problems(block, tuple(C.MON6), C.QUAL_SETS)
        self.assertEqual(len(problems), 1, problems)
        self.assertIn(text, problems[0])

  def test_blocks_belong_to_their_regions(self):
    """region_checks and cave_regions give the blocks the same places."""
    for region, lo, n in ((RC.REGION2, CR.CAL53_ADDR, CR.CAL53_LENGTH), (RC.REGION3, CR.CAL6_ADDR, CR.CAL6_LENGTH)):
      self.assertEqual(RC.block_of(self.C, region), (lo, lo + n))
    self.assertIsNone(RC.layout_problem(self.C))


class PartNumberLetter(F.ImageTest):
  def test_letter_d_changes_one_byte_and_the_sum(self):
    c = self.finish(self.build(letter="C"))
    with self.assertRaisesRegex(B.BuildError, "could not tell this image from"):
      # openpilot tells images apart by build and calibration id, not by letter
      self.finish(self.build(letter="D"))
    d = self.build(letter="D")
    d.a.image_register = os.path.join(self.folder, "another_register.jsonl")
    self.finish(d)
    self.assertEqual([x for x in c.checks + d.checks if x[2] == "FAIL"], [])
    self.assertEqual([i for i in range(len(c.img)) if c.img[i] != d.img[i]], [LT.LETTER_AT, 0x5FF81])
    self.assertEqual((c.img[LT.LETTER_AT], d.img[LT.LETTER_AT]), (ord("C"), ord("D")))
    self.assertEqual([b.f188[1].rstrip(b"\0") for b in (c, d)], [b"KSD5+3210X+C+00", b"KSD5+3210X+D+00"])
    self.assertEqual([AT.LETTER in [name for name, *_ in b.sites] for b in (c, d)], [False, True])

  def test_wrong_letter(self):
    cases = (("asked for D, E written", "D", "E", ("7.15", "7.17")),
             ("asked for D, C left", "D", "C", ("7.15", "7.16", "7.17")),
             ("not asked for, D written", "C", "D", ("7.15", "7.16", "7.17")))
    for what, asked, written, cids in cases:
      def plant(b, written=written):
        b.img[LT.LETTER_AT] = ord(written)
      for cid in cids:
        with self.subTest(what, cid=cid):
          self.refuse_alone(cid, plant, letter=asked)
    self.refuse_image("7.3", plant, letter="C")

  def test_only_known_letters(self):
    for letter in ("E", "d", ""):
      with self.subTest(letter), mock.patch("sys.stderr"), self.assertRaises(SystemExit):
        B.parse_args(self.args("--letter", letter))
      with self.subTest(letter), self.assertRaises(ValueError):
        LT.changed_runs("R", letter)

  def test_spec_has_another_text(self):
    """7.15 compares with the text written in the builder. A spec that already says D is refused, not followed."""
    with mock.patch.object(self.C, "SWID_F188", b"KSD5+3210X+D+00"):
      for letter in ("C", "D"):
        with self.subTest(letter):
          self.refuse_image("7.15", letter=letter)


class CommandLine(F.ImageTest):
  def test_judge_a_finished_image(self):
    """region_checks.py on the written file: passes with its own letter, fails with the other one."""
    self.finish(self.build())
    image = os.path.join(self.out, next(f for f in F.files_in(self.out) if f.endswith(".bin")))
    options = ["--image", image, "--spec", F.SPEC, "--cave-dir", F.CAVE, "--stock", B.DEF_STOCK, "--listing", "",
               "--datarefs", ""]
    with mock.patch("builtins.print") as printed:
      self.assertEqual(RC.main([*options, "--letter", "D"]), 0)
      self.assertEqual(RC.main([*options, "--letter", "C"]), 1)
      self.assertEqual(RC.main([*options, "--stock", os.path.join(self.folder, "none")]), 2)
    lines = [str(call.args[0]) for call in printed.call_args_list]
    self.assertEqual({x.split()[1] for x in lines if x.startswith("  FAIL")}, {"7.17"})

  def test_report_names_the_builders_files(self):
    b = self.finish(self.build())
    with open(os.path.join(self.out, b.stem + ".diff.json")) as f:
      listed = json.load(f)["inputs"]["builder_sha256"]
    self.assertTrue({"build_image.py", "limit_tables.py", "reference_main_calibration.json"} <= set(listed))
    self.assertFalse([name for name in listed if name.startswith(("test_", "image_fixtures"))])
    self.assertEqual(listed["seals.py"], sha(F.read(F.HERE, "seals.py")))


if __name__ == "__main__":
  unittest.main()
