#!/usr/bin/env python3
"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

V6's present layout in the builder: region 1's tail (stage_clamp_v6), the 72-byte cal6 block, the ruled values, the raised
table with its own axis, the row set, and the part number's letter. Every check that is new or was changed for it gets a
planted fault here, and each fault must be refused by the check named.

  V6=1 WP7_V6_CAVE_DIR=<V6 cave build> python3 -I test_v6_layout.py [-v]
"""
import contextlib
import json
import os
import shutil
import tempfile
import struct
import subprocess
import sys
import unittest
from unittest import mock

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import test_build_m1 as T  # noqa: E402

B, V6R, CR = T.B, T.V6R, T.B.CR
WORD = min(CR.V6_IN_R1T)                                   # region 1's word that names the tail


def be(v):
  return struct.pack(">I", v)


class Parts:
  """A copy of the cave build whose files can be edited; seal() makes its own hash lists agree again, so that the check
  under test is the one that refuses."""

  def __init__(self, d):
    shutil.rmtree(d, ignore_errors=True)
    shutil.copytree(T.V6_CAVE, d, ignore=shutil.ignore_patterns("v52ref", "smin_gate*", "*.o", "*.dis", "*.map"))
    self.d = d

  def read(self, f):
    return bytearray(open(os.path.join(self.d, f), "rb").read())

  def write(self, f, b):
    open(os.path.join(self.d, f), "wb").write(bytes(b))

  def elf_bytes(self, f, addr, nb):
    """nb over the ELF's bytes at addr (one allocated section must hold them)."""
    e = self.read(f)
    at = [s[2] + addr - s[0] for s in B.S.read_elf(bytes(e))["sections"].values() if s[4] & 2 and s[0] <= addr and addr + len(nb) <= s[0] + s[1]]
    assert len(at) == 1, (f, hex(addr), at)
    e[at[0]:at[0] + len(nb)] = nb
    self.write(f, e)

  def section(self, f, sec, **kw):
    """Edit the header of the section sec: name (same length), addr, size, flags, type."""
    e = self.read(f)
    shoff, size, num = struct.unpack_from(">I", e, 0x20)[0], *struct.unpack_from(">HH", e, 0x2E)
    strs = struct.unpack_from(">I", e, shoff + size * struct.unpack_from(">H", e, 0x32)[0] + 0x10)[0]
    for i in range(num):
      h = shoff + i * size
      at = strs + struct.unpack_from(">I", e, h)[0]
      if e[at:e.index(b"\0", at)] == sec.encode():
        for k, o in (("type", 4), ("flags", 8), ("addr", 12), ("size", 20)):
          if k in kw:
            struct.pack_into(">I", e, h + o, kw[k])
        if "name" in kw:
          assert len(kw["name"]) == len(sec)
          e[at:at + len(sec)] = kw["name"].encode()
        return self.write(f, e)
    raise AssertionError(f"{f} has no {sec}")

  def json(self, f):
    doc = json.load(open(os.path.join(self.d, "regions.json")))
    f(doc)
    json.dump(doc, open(os.path.join(self.d, "regions.json"), "w"))

  def seal(self, tail=True):
    """cave.sha256 and regions.json's hashes from the files as they are (tail: its row too)."""
    b, n = bytes(self.read("cave.bin")), CR.R1_CODE_LEN

    def f(doc):
      for r in doc["regions"]:
        x = bytes(self.read(r["file"]))
        r.update(sha256=B.sha(x), length=len(x))
      doc["regions"][0].update(code_length=n, code_sha256=B.sha(b[:n]))
      if tail:
        t = bytes(self.read("cave1t.bin"))
        doc["tail"].update(length=len(t), sha256=B.sha(t))
    self.json(f)
    p = os.path.join(self.d, "cave.sha256")
    names = [ln.split()[1] for ln in open(p) if len(ln.split()) == 2]
    open(p, "w").write("".join(f"{B.sha(bytes(self.read(x)))}  {x}\n" for x in names))
    return self


@T.needs_v6
class Layout(T.V6):
  """test_build_m1.V6's helpers; none of its tests (they run there)."""
  for _n in [n for n in dir(T.V6) if n.startswith("test_")]:
    locals()[_n] = None
  del _n

  def parts(self):
    return Parts(os.path.join(self.out, "parts"))

  def refuse4(self, cid, p, contains=None):
    """Step 4 on the parts p, after steps 0 to 3 of the shared build: refused by cid."""
    b = self.build("R-S1")
    b.a.cave_dir = p.d
    with self.assertRaises(B.BuildError) as cm:
      b.step4_cave()
    msg = str(cm.exception)
    self.assertTrue(msg.startswith(cid + " "), f"expected {cid}, got: {msg[:600]}")
    if contains:
      self.assertIn(contains, msg)
    return msg

  def everywhere(self, p, addr, nb, tail=True):
    """The same bytes changed in every copy of region 1's tail."""
    for f, org in (("cave.bin", CR.R1_ORG), ("cave1t.bin", CR.R1T_ORG)):
      x = p.read(f)
      x[addr - org:addr - org + len(nb)] = nb
      p.write(f, x)
    for f in ("cave.elf", "cave3.elf"):
      p.elf_bytes(f, addr, nb)

  # ---- the healthy build ------------------------------------------------------------------------------------------------
  def test_healthy_parts_copied_and_sealed_pass(self):
    """The bench itself: an untouched copy, sealed by the helper, passes step 4, so a refusal below comes from its plant."""
    b = self.build("R-S1")
    b.a.cave_dir = self.parts().seal().d
    b.step4_cave()
    self.assertEqual([c for c in b.checks if c[2] != "PASS"], [])
    self.assertTrue({"4.3", "4.5", "4.6", "4.36", "4.17t", "4.43"} <= {c[0] for c in b.checks})

  # ---- region 1's tail: the parts ------------------------------------------------------------------------------------------
  def test_tail_one_byte_in_one_copy(self):
    at = CR.R1T_ORG + 0x21
    for f, org, cid in (("cave1t.bin", CR.R1T_ORG, "4.36"), ("cave.bin", CR.R1_ORG, "4.6")):
      with self.subTest(f):
        p = self.parts()
        x = p.read(f)
        x[at - org] ^= 0x01
        p.write(f, x)
        self.refuse4(cid, p.seal())
    for f, cid in (("cave.elf", "4.6"), ("cave3.elf", "4.36")):
      with self.subTest(f):
        p = self.parts()
        p.elf_bytes(f, at, bytes([p.read("cave1t.bin")[0x21] ^ 1]))
        self.refuse4(cid, p.seal())

  def test_tail_one_byte_in_every_copy_but_not_its_named_hash(self):
    p = self.parts()
    self.everywhere(p, CR.R1T_ORG + 0x21, bytes([p.read("cave1t.bin")[0x21] ^ 1]))
    self.refuse4("4.36", p.seal(tail=False), "regions.json tail")

  def test_tail_missing(self):
    p = self.parts()
    os.remove(os.path.join(p.d, "cave1t.bin"))
    self.refuse4("4.36", p, "missing")

  def test_tail_outside_its_bound(self):
    n = len(open(os.path.join(T.V6_CAVE, "cave1t.bin"), "rb").read())
    for what, kw in (("4 bytes up", {"addr": CR.R1T_ORG + 4}), ("right behind the code", {"addr": CR.R1T_ORG - 2}),
                     ("over its end", {"size": CR.R1T_END - CR.R1T_ORG + 4}), ("not code", {"flags": 2})):
      with self.subTest(what):
        p = self.parts()
        p.section("cave.elf", B.R1T_SECTION, **kw)
        self.refuse4("4.3", p.seal())
    with self.subTest("cave3.elf alone puts it elsewhere"):
      p = self.parts()
      p.section("cave3.elf", B.R1T_SECTION, addr=CR.R1T_ORG + 4)
      self.refuse4("4.41", p.seal())
    with self.subTest("cave1t.bin longer than the space"):
      p = self.parts()
      p.write("cave1t.bin", p.read("cave1t.bin") + bytes(CR.R1T_END - CR.R1T_ORG - n + 1))
      self.refuse4("4.36", p.seal(), "leaves")

  def test_stray_section(self):
    for f, old, new, cid in (("cave.elf", ".text1t", ".text1x", "4.3"), ("cave.elf", ".rodata3", ".rodataX", None), ("cave3.elf", ".text1t", ".text1x", "4.41")):
      with self.subTest(f"{f} {new}"):
        p = self.parts()
        p.section(f, old, name=new)
        if cid:
          self.refuse4(cid, p.seal())
        else:                                               # a region-3 section is known by its place, whatever its name
          p.section(f, new, addr=0x50000)                   # ... and refused anywhere else
          self.refuse4("4.3", p.seal())

  def test_bytes_between_code_and_tail(self):
    p = self.parts()
    x = p.read("cave.bin")
    x[CR.R1_CODE_LEN] = 0x00
    p.write("cave.bin", x)
    self.refuse4("4.6", p.seal())

  def test_tail_literal_to_another_address(self):
    # the word itself, in cave.bin and cave.elf: 4 bytes into the tail; V5.2's own function; region 3
    for what, v in (("into the function", CR.R1T_ORG + 4), ("V5.2's stage_clamp", CR.V6_LITERALS[WORD][1]), ("region 3", CR.R3_ORGS[0])):
      with self.subTest(what):
        p = self.parts()
        x = p.read("cave.bin")
        x[WORD - CR.R1_ORG:WORD - CR.R1_ORG + 4] = be(v)
        p.write("cave.bin", x)
        p.elf_bytes("cave.elf", WORD, be(v))
        self.refuse4("4.43", p.seal(), f"{WORD:#x}")

  def test_tail_literal_in_the_list(self):
    def new(doc):
      doc["tail_literals"][f"0x{WORD:x}"]["new"] = hex(CR.R1T_ORG + 4)

    def moved(doc):
      doc["literals"].update(doc.pop("tail_literals"))
      doc["tail_literals"] = {}

    def two(doc):
      doc["tail_literals"]["0x4e110"] = doc["literals"].pop("0x4e110")
    for f in (new, moved, two):
      with self.subTest(f.__name__):
        p = self.parts()
        p.json(f)
        self.refuse4("4.43", p)

  def band_v52(self, b):
    """4.34 takes the pin with V5.2's band word put back"""
    b = bytearray(b)
    b[B.R1_BAND_AT - CR.R1_ORG:B.R1_BAND_AT - CR.R1_ORG + 4] = be(B.R1_BAND_V52)
    return bytes(b)

  def test_second_word_names_the_tail(self):
    # a word that is no declared literal, changed alike in region 1's own link and its two reference copies and pinned anew, so
    # that 4.33 to 4.34b hold and only the rule "no other word names the tail" is left
    at = CR.R1_ORG + (CR.R1_CODE_LEN & ~3) - 4
    p = self.parts()
    for f in ("cave.bin", "cave_v52.bin", "cave_v52ref.bin"):
      x = p.read(f)
      x[at - CR.R1_ORG:at - CR.R1_ORG + 4] = be(CR.R1T_ORG)
      p.write(f, x)
    for f in ("cave.elf", "cave_r1.elf"):
      p.elf_bytes(f, at, be(CR.R1T_ORG))
    p.seal()
    with mock.patch.multiple(B, R1_V52TK_SHA256=B.sha(self.band_v52(p.read("cave_v52.bin"))), R1_V52_SHA256=B.sha(bytes(p.read("cave_v52ref.bin")))):
      self.refuse4("4.43", p, "words naming region 1's tail")

  def test_other_literal_bent_to_the_tail(self):
    p, at = self.parts(), min(a for a, v in CR.V6_LITERALS_BASE.items() if v[0] == "g_ok")
    x = p.read("cave.bin")
    x[at - CR.R1_ORG:at - CR.R1_ORG + 4] = be(CR.R1T_ORG)
    p.write("cave.bin", x)
    p.elf_bytes("cave.elf", at, be(CR.R1T_ORG))
    self.refuse4("4.43", p.seal(), f"{at:#x}")

  def test_tail_symbol_elsewhere(self):
    b = self.build("R-S1")
    real = B.S.read_elf

    def elf(blob):
      e = real(blob)
      if B.R1T_SECTION in e["sections"]:
        e["symbols"]["_second_function"] = CR.R1T_ORG + 0x10
      return e
    with mock.patch.object(B.S, "read_elf", elf), self.assertRaises(B.BuildError) as cm:
      b.step4_cave()
    self.assertTrue(str(cm.exception).startswith("4.36 "), str(cm.exception)[:300])

  def test_tail_code_is_walked_and_decoded(self):
    """The tail is code like the regions': a forbidden instruction (4.9) and a store into the seed block (4.10a) in it are
    refused although every hash agrees."""
    t = open(os.path.join(T.V6_CAVE, "cave1t.bin"), "rb").read()
    b = self.build("R-S1")
    ins = {a: v for a, v in b.cave_decode["insns"].items() if CR.R1T_ORG <= a < CR.R1T_ORG + len(t)}
    self.assertTrue(len(ins) > 20 and CR.R1T_ORG in b.sym["main"].funcs, "the tail was not decoded or not reached")
    two = next(a for a in sorted(ins) if ins[a][2] == 2)
    p = self.parts()
    self.everywhere(p, two, bytes.fromhex("400e"))                 # ldc r0,sr
    self.refuse4("4.9", p.seal(), hex(two))
    C = b.C
    st = [a for a, k, ea, sz in b.cave_decode["access"] if k == "W" and a in ins and ins[a][2] == 4 and ea is not None
          and C.STATE_BASE <= ea < C.STATE_BASE + C.STATE_SIZE and ins[a][0] >> 12 == 3 and (ins[a][0] >> 8) & 0xF == 13 and sz == 4]
    self.assertTrue(st, "no 32-bit mov.l Rm,@(disp12,r13) in the tail to plant on")
    p = self.parts()
    self.everywhere(p, st[0] + 2, struct.pack(">H", ins[st[0]][1] & 0xF000 | (C.SEED_BASE - C.STATE_BASE) // 4))
    self.refuse4("4.10a", p.seal(), hex(C.SEED_BASE))

  def test_header_names_another_place(self):
    for k in ("R1T_ORG", "CAL6_ADDR", "CAL6_LENGTH", "R3_END"):
      with self.subTest(k):
        p = self.parts()
        h = os.path.join("src", "gen_consts.h")
        lines = [f"#define {k} 0x57B00" if ln.split()[:2] == ["#define", k] else ln for ln in p.read(h).decode().split("\n")]
        p.write(h, "\n".join(lines).encode())
        self.refuse4("4.21", p, k)

  # ---- the finished image ------------------------------------------------------------------------------------------------
  def on_image(self, cid, f, name="R-S1", contains=None, alone=True):
    """The plant f(b) after step 6: the plain build is refused, and cid refuses it with every other check only recording."""
    def plant(b):
      f(b)
      self.reseal(b)
    shutil.rmtree(self.build_out, ignore_errors=True)
    with self.assertRaises(B.BuildError):
      self.finish(self.build(name), plant)
    self.assertEqual(T.images_in(self.build_out), [])

    def isolated(b):
      plant(b)
      self.isolate(b, cid)
    shutil.rmtree(self.build_out, ignore_errors=True)
    return self.refuse6(cid, name, isolated, contains)

  def flip(self, at, x=0x01):
    def f(b):
      b.img[at] ^= x
    return f

  def test_tail_on_the_image(self):
    for what, at in (("tail byte", CR.R1T_ORG + 0x21), ("before it", CR.R1_ORG + CR.R1_CODE_LEN), ("the 16 bytes before the calibration", CR.R1T_END)):
      with self.subTest(what):
        self.on_image("7.7t", self.flip(at))
    self.on_image("7.8", self.flip(CR.R1T_ORG + 0x21))
    self.on_image("7.7", self.flip(CR.R1T_END))

  def test_tail_site_moved(self):
    def f(b):
      b.sites = [(n, a + 4 if n == V6R.TAIL_SITE else a, k, o, w) for n, a, k, o, w in b.sites]
    self.on_image("7.4b", f, contains="region 1's tail")

  def test_cal6_at_the_old_address(self):
    # the block written at 0x57B00, where it stood until D16: into region 3's code window (the write itself is refused), and
    # as a finished image
    b = self.build("R-S1")
    b.step5_cal()
    with mock.patch.object(CR, "CAL6_ADDR", 0x57B00), self.assertRaises(B.BuildError) as cm:
      b.step6_write()
    self.assertTrue(str(cm.exception).startswith("refused: "), str(cm.exception))

    def f(b):
      n = CR.CAL6_LENGTH
      b.img[0x57B00:0x57B00 + n], b.img[CR.CAL6_ADDR:CR.CAL6_ADDR + n] = b.cal6_blob, b"\xff" * n
      b.sites = [(nm, 0x57B00 if nm == "calibration 6" else a, k, o, w) for nm, a, k, o, w in b.sites]
    for cid in ("7.4c", "7.8c", "7.20p"):
      with self.subTest(cid):
        self.on_image(cid, f)
    C = self.C()
    with mock.patch.object(C, "CAL6_ADDR", 0x57B00), self.assertRaises(CR.CaveRegionError):
      CR.layout6(C)

  def test_cal6_of_the_old_length(self):
    C = self.C()
    b6 = C.serialise_cal6(C.v6_cal("R-S1")[1])
    self.assertEqual(V6R.cal6_problems(b6, tuple(C.MON6), C.QUAL_SETS), [])
    self.assertEqual(V6R.cal6_problems(b6[:64], tuple(C.MON6), C.QUAL_SETS), ["length 64"])

  def test_cal6_own_rules(self):
    """Each of the builder's own cal6 rules that came with the longer block, on a block whose sum is right."""
    C = self.C()
    for name, k, v, txt in (("R-S1", "lim_max", 1886, "largest word of the table 1886"), ("R-S1", "tc_wa", 31, "runaway count 31"), ("R-S1", "tc_wa", 128, "runaway count 128"),
                            ("R-S1", "tc_wv", 69, "lowest speed 69"), ("R-S1", "tc_wv", 601, "lowest speed 601"), ("R-S1", "ceil_floor", 861, "ceil_floor 861"),
                            ("R-S1", "ceil6", [1724, 1379, 1178, 1121, 1016, 1017], "ceil6[5] 1017"), ("R-S1", "rl6", [8743, 8739, 7946, 5296, 5296, 5295], "rl6[5] 5295"),
                            ("R-S1", "rl6", [8739, 8739, 7946, 5296, 5296, 5296], "image number"), ("K-S0", "tc_wa", 48, "not neutral"), ("K-S0", "v_end", 209, "end of the raise 209")):
      with self.subTest(f"{name} {k} {v}"):
        c6 = dict(C.v6_cal(name)[1], **{k: v})
        p = V6R.cal6_problems(C.cal6_bytes(C.cal6_words(c6)), tuple(C.MON6), C.QUAL_SETS)
        self.assertEqual(len(p), 1, p)
        self.assertIn(txt, p[0])

  def test_own_axis_is_the_specs(self):
    C = self.C()
    for k in ("AXIS6", "RECIP6"):
      with self.subTest(k), mock.patch.object(V6R, k, (0,) + tuple(getattr(V6R, k))[1:]):
        shutil.rmtree(self.build_out, ignore_errors=True)
        self.refuse6("5.13", "R-S1", contains="AXIS6 / RECIP6")
    for v in range(601):
      self.assertEqual(V6R.interp6(V6R.RULED["R-S1"]["ceil6"], v), C.interp6(V6R.RULED["R-S1"]["ceil6"], v))

  def test_ruled_values_on_the_image(self):
    """7.20p: every ruled value changed alone in the finished image (its block's own sum left as it is)."""
    C = self.C()
    c6, c53, rel = CR.CAL6_ADDR, CR.CAL53_ADDR, C.CAL_ADDR + C.CAL_OFFSETS["rl_release_d"][0]
    where = [("limit row", c6 + 4 * w + 3, "ceil6") for w in range(4, 10)] + [("floor", c6 + 15, "ceil_floor"), ("largest word", c6 + 67, "lim_max"),
             ("runaway count", c6 + 69, "tc_wa"), ("its speed", c6 + 71, "tc_wv"), ("mask", c6 + 5, "raise_mask"), ("stage", c6 + 8, "stage"),
             ("variant", c6 + 9, "rom_variant"), ("image number", c6 + 43, "image number"), ("enable word", c53 + 5, "v53_en"),
             ("set mask", c53 + 7, "set_mask"), ("enable word's complement", c53 + 9, "complements"),
             ("release step", rel + 3, "release step")] + [("rate row", c6 + 4 * w + 3, "rl6") for w in range(11, 16)]
    b = self.finish(self.build("R-S1"))
    judge = lambda img, name="R-S1", no=C.V6_IMAGE_NO: V6R.check_ruled(bytes(img), name, C.CAL_ADDR, C.CAL_OFFSETS["rl_release_d"], c53, c6, no)[0]   # noqa: E731
    self.assertEqual(judge(b.img)[2], "PASS")
    for what, at, txt in where:
      with self.subTest(what, at=hex(at)):
        x = bytearray(b.img)
        x[at] ^= 0x01
        r = judge(x)
        self.assertEqual(r[2], "FAIL")
        self.assertIn(txt, r[3])
    self.assertEqual(judge(b.img, "R-S0")[2], "FAIL")
    self.assertEqual(judge(b.img, "R-S9")[2], "FAIL")
    self.assertEqual(judge(b.img, no=C.V6_IMAGE_NO + 1)[2], "FAIL")
    self.on_image("7.20p", self.flip(c6 + 69), contains="tc_wa")

  def test_clamp_row_on_the_image(self):
    C = self.C()
    at = C.CAL_ADDR + C.CAL_OFFSETS["clamp_row"][0]
    for k in (0, 137, 600):
      with self.subTest(word=k):
        self.on_image("7.20i", self.flip(at + 2 * k + 1), contains="no pinned row")
        self.on_image("7.20k", self.flip(at + 2 * k + 1), contains="clamp_row")
    rows = V6R.clamp_rows()
    for what, row, txt in (("D22's first row", rows["new"], "superseded"),):         # V5.3's row is the ruled one
      with self.subTest(what):
        def f(b, row=row):
          b.img[at:at + 1202] = struct.pack(">601H", *row)
        self.on_image("7.20i", f, contains=txt)
    other = struct.pack(">601H", *rows["new"])
    self.on_image("7.20i", lambda b: b.img.__setitem__(slice(at, at + 1202), other), name="K-S0",
                  contains="superseded")

  # ---- the raised table with its own axis ----------------------------------------------------------------------------------
  def test_table_axis(self):
    C = self.C()
    ax = tuple(C.ROM_R_AXIS)
    for what, a in (("one knot 0.5 km/h up", ax[:2] + (91,) + ax[3:]), ("stock's axis", tuple(C.STOCK_LIM_AXIS))):
      for cid in ("7.20a",):
        with self.subTest(what), mock.patch.object(C, "ROM_R_AXIS", a):
          shutil.rmtree(self.build_out, ignore_errors=True)
          with self.assertRaises(B.BuildError):
            self.finish(self.build("R-S1"))
          shutil.rmtree(self.build_out, ignore_errors=True)
          self.refuse6(cid, "R-S1", lambda b, cid=cid: self.isolate(b, cid))
    with self.subTest("an axis that does not rise"), mock.patch.object(C, "ROM_R_AXIS", ax[:2] + (80,) + ax[3:]):
      with self.assertRaises(ValueError):
        self.finish(self.build("R-S1"))
    self.on_image("7.20a", self.flip(V6R.MON_AXIS + 5))              # one byte of the monitor copy's axis
    self.on_image("7.20b", self.flip(V6R.APP_AXIS + 5, 0x08))        # 45 km/h becomes 41: 80, 82, 100
    self.on_image("7.3", self.flip(V6R.APP_AXIS + 1), name="K-S0")   # K: stock's axis is nobody's to write
    self.on_image("7.6", self.flip(V6R.APP_AXIS + 1), name="K-S0")

  def test_rise_rule_by_speed(self):
    ax, t = V6R.ROM_R_AXIS, V6R.ROM_R
    self.assertEqual(V6R.rom_rises(t, ax), [])
    self.assertEqual(V6R.rom_rises(t[:3] + (1182, 1200) + t[5:], ax), [])           # 50 to 60 km/h, under the 45 knot: allowed
    self.assertEqual(V6R.rom_rises(t[:3] + (1182, t[2]) + t[5:], ax), [])
    self.assertEqual(V6R.rom_rises(t[:3] + (1182, t[2] + 1) + t[5:], ax), [4])      # over the 45 km/h knot
    self.assertEqual(V6R.rom_rises(t[:3] + (t[2] + 1, 1145) + t[5:], ax), [3])          # 45 to 50 km/h
    self.assertEqual(V6R.rom_rises(t[:3] + (1182, 1200) + t[5:], (40, 80, 90, 101, 120, 160, 200, 220, 240)), [4])
    old = (1724, 1724, 1552, 1379, 1130, 1247, 862, 862, 862)                       # D19's table, stock's axis, as before
    self.assertEqual((V6R.rom_rises(old), V6R.rom_rises(old[:5] + (1380,) + old[6:])), ([], [5]))

  # ---- the row set ---------------------------------------------------------------------------------------------------------
  def cli(self, *extra, **env):
    a = [sys.executable, "-I", os.path.join(HERE, "build_image.py")] + self.v6argv("R-S1", *extra)
    return subprocess.run(a, capture_output=True, text=True, env={k: v for k, v in dict(os.environ, V6="1", **env).items() if v is not None})

  def test_row_set_not_the_ruled_one(self):
    for v, code, txt in (("E3a_y", 3, "not in v6_rows.json"), ("TEST2", 2, "REFUSED: 0.3 V6 row set")):      # one the spec doesn't know, and one for tests alone
      with self.subTest(v):
        r = self.cli(V6_ROW_SET=v)
        self.assertEqual(r.returncode, code)
        self.assertIn(txt, r.stdout + r.stderr)
        self.assertEqual(T.images_in(self.build_out), [])

  def test_row_set_belongs_to_the_image_number(self):
    """0.3 compares with the set named for the spec's image number, not with one fixed name."""
    import types
    ask = lambda no, name: V6R.row_set_refusal(types.SimpleNamespace(V6_IMAGE_NO=no, V6_ROW_SET=name))   # noqa: E731
    self.assertIsNone(ask(125, "G4_1850"))
    self.assertIn("ruled with 'G4_1850'", ask(125, "G2_1850"))
    self.assertIn("no row set is named", ask(5, "E3a_z"))
    with mock.patch.dict(V6R.ROW_SET_OF_IMAGE, {5: "E3a_z", 6: "E3a_q"}), mock.patch.object(V6R, "ROW_SET_PINNED", "E3a_z"):
      self.assertIsNone(ask(5, "E3a_z"))
      self.assertIn("ruled with 'E3a_q'", ask(6, "E3a_z"))
      self.assertIn("pinned", ask(6, "E3a_q"))

  def test_enable_bits_of_items_the_code_lacks(self):
    """7.20p with exactly this image's bits in its one line: R-S1's word 0x00BE passes, and is refused by bit when one of them is missing there."""
    with mock.patch.dict(V6R.EN_BITS_OF_IMAGE, {self.C().V6_IMAGE_NO: 0x00BA}):
      self.refuse6("7.20p", "R-S1", contains="bits [2]")
      shutil.rmtree(self.build_out, ignore_errors=True)
    c53 = CR.CAL53_ADDR

    def more(b):                                                      # 0x07FE and its complement on the finished image
      b.img[c53 + 4:c53 + 6], b.img[c53 + 8:c53 + 10] = b"\x07\xfe", b"\xf8\x01"
    with mock.patch.dict(V6R.EN_BITS_OF_IMAGE, {self.C().V6_IMAGE_NO: 0x00BE}):
      self.on_image("7.20p", more, contains="bits [6, 8, 9, 10]")
      shutil.rmtree(self.build_out, ignore_errors=True)
      shutil.rmtree(self.build_out, ignore_errors=True)
      self.finish(self.build("R-S1"))
    shutil.rmtree(self.build_out, ignore_errors=True)
    with mock.patch.dict(V6R.EN_BITS_OF_IMAGE, clear=True):          # an image number without a line has no item
      self.refuse6("7.20p", "R-S1", contains="bits [1, 2, 3, 4, 5, 7]")

  def test_one_list_of_literals(self):
    self.assertNotIn("R2_LITERALS_V53", open(os.path.join(HERE, "build_image.py")).read())

  # ---- the part number's letter --------------------------------------------------------------------------------------------
  def lettered(self, x="D", name="R-S1"):
    b = self.build(name)
    b.a.letter = x
    return b

  def own_register(self, b):
    """the register of a world in which the image with the other letter was never built"""
    d = tempfile.mkdtemp()
    self.addCleanup(shutil.rmtree, d, True)
    b.a.image_register = os.path.join(d, "register.json")
    return b

  def test_letter_d_changes_one_byte_and_the_sum(self):
    for name in ("R-S1",):                                           # K-S0's enable word in the spec is no longer the one this builder pins, 7.20p refuses it
      with self.subTest(name):
        shutil.rmtree(self.build_out, ignore_errors=True)
        c = self.finish(self.build(name))
        with self.assertRaisesRegex(B.BuildError, "could not tell this image from"):      # the same calibration with another letter: the register refuses it, as openpilot couldn't tell the two apart
          self.finish(self.lettered(name=name))
        d = self.finish(self.own_register(self.lettered(name=name)))
        self.assertEqual([x for x in d.checks if x[2] != "PASS"], [])
        diff = [i for i in range(B.SIZE) if c.img[i] != d.img[i]]
        self.assertEqual((diff, c.img[0x37F17], d.img[0x37F17]), ([0x37F17, 0x5FF81], 0x43, 0x44))
        self.assertEqual(d.f188[1].rstrip(b"\0"), b"KSD5+3210X+D+00")
        self.assertEqual(c.f188[1].rstrip(b"\0"), b"KSD5+3210X+C+00")
        self.assertIn(V6R.LETTER_SITE, [s[0] for s in d.sites])
        self.assertNotIn(V6R.LETTER_SITE, [s[0] for s in c.sites])

  def refuse_letter(self, cid, b, f, alone=True):
    def plant(b):
      f(b)
      self.reseal(b)
      if alone:
        self.isolate(b, cid)
    shutil.rmtree(self.build_out, ignore_errors=True)
    with self.assertRaises(B.BuildError) as cm:
      self.finish(b, plant)
    self.assertTrue(str(cm.exception).startswith(cid + " "), str(cm.exception)[:400])
    self.assertEqual(T.images_in(self.build_out), [])
    return str(cm.exception)

  def test_wrong_letter(self):
    at = V6R.LETTER_AT

    def put(v):
      return lambda b: b.img.__setitem__(at, ord(v))
    for what, b, v in (("asked for D, E written", lambda: self.lettered(), "E"), ("asked for D, stock's C left", lambda: self.lettered(), "C"),
                       ("not asked for, D written", lambda: self.build("R-S1"), "D")):
      for cid in ("7.15", "7.16", "7.17"):
        if (what, cid) == ("asked for D, E written", "7.16"):
          continue                                                  # the same place changes: which letter is 7.15's
        with self.subTest(what, cid=cid):
          self.refuse_letter(cid, b(), put(v))
    self.refuse_letter("7.3", self.build("R-S1"), put("D"), alone=False)

  def test_letter_site_not_stocks(self):
    b = self.lettered()
    st = bytearray(b.stock)
    st[V6R.LETTER_AT] = 0x42
    B.seal(st)
    b.stock = bytes(st)
    with self.assertRaises(B.BuildError) as cm:
      b.step2_sites()
    self.assertTrue(str(cm.exception).startswith("2.4b "), str(cm.exception)[:300])

  def test_letter_option(self):
    with contextlib.redirect_stderr(open(os.devnull, "w")):
      for a in (["--letter", "E"], ["--letter", "d"], ["--letter", ""]):
        with self.subTest(a), self.assertRaises(SystemExit):
          B.parse_args(self.v6argv("R-S1", *a))
      with mock.patch.dict(os.environ, {"V6": ""}), self.assertRaises(SystemExit):
        B.parse_args(["--checklist", "--letter", "D"])               # not a V6 build
    self.assertEqual(B.parse_args(self.v6argv("R-S1")).letter, "C")

  def test_spec_text_moved(self):
    """7.15 compares with the spec's text: a spec that already says D (or anything else) is refused, not silently followed."""
    C = self.C()
    with mock.patch.object(C, "SWID_F188", b"KSD5+3210X+D+00"):
      for b in (self.build("R-S1"), self.lettered()):
        self.refuse_letter("7.15", b, lambda b: None, alone=False)


if __name__ == "__main__":
  unittest.main()
