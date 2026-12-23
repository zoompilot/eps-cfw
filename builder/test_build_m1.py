#!/usr/bin/env python3
"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

WP7 part C: negative controls for build_m1.py, plus one positive build and the determinism check.

  python3 -I test_build_m1.py [-v]        (env WP7_CAVE_DIR overrides the cave snapshot; default ../firmware/out/cave)
  pytest -n 10 test_build_m1.py           (EPS_SPEC_DIR = spec30)

Every negative control asserts the exact check id that refuses, and that no image file was written. Mutated stock
images and caves live under out/tests/ (git-ignored). A mutated stock image is a different image, so those tests pin
build_m1.STOCK_SHA256 to its hash for the duration of the test: that isolates the later check under test from 1.2.
"""
import json
import os
import re
import shutil
import struct
import sys
import tempfile
import unittest
from unittest import mock

sys.dont_write_bytecode = True                             # no __pycache__ in the read-only spec/firmware/emulator dirs
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import build_m1 as B  # noqa: E402
import v6_rom as V6R  # noqa: E402  V6

CAVE = os.environ.get("WP7_CAVE_DIR", os.path.join(os.path.dirname(HERE), "firmware", "out", "cave"))   # firmware/build.sh
SPEC = os.path.abspath(os.environ.get("EPS_SPEC_DIR") or os.path.join(B.EA, "spec30"))
TMP = os.path.join(HERE, "out", "tests")
CAL = "cal_first_drive"
# revision 2.8 (proof/criteria_28.md): the only calibration confirmed for the 2.8 block is cal_target_r9b; the 2.5 / 2.6
# calibrations these tests use fail the 2.8 car rules (fields they never pinned), so under a 2.8 spec the tests that need
# a confirmed calibration use r9b. Every other spec runs exactly the tests as before.
_CT = open(os.path.join(SPEC, "consts.py")).read()
R28 = (re.search(r"^BUILD_ID = 0x1[012345]\b", _CT, re.M) is not None and re.search(r"^CAL_VERSION = 12\b", _CT, re.M) is not None
       and re.search(r"^R_TRACK_FAULT = 15\b", _CT, re.M) is not None)
CONF = "cal_target_r9b" if R28 else "cal_fd_r5"      # a confirmed calibration of this spec
# a car build runs every check, so a for-car refusal is reached only with the optional inputs (README "Inputs"); without
# them those tests, and the all-PASS check of the positive build, are skipped
FULL_INPUTS = bool(B.DEF_LISTING and B.DEF_FIXCHK and B.DEF_CAPSTONE)
needs_full = unittest.skipUnless(FULL_INPUTS, "needs EPS_LISTING, EPS_FIX_CHECKSUMS and EPS_CAPSTONE_PY")


def quiet(*_a, **_k):
  pass


def mods():
  """(consts, cal_sources, angle_ref_mazda) of SPEC, loaded the way the builder loads them."""
  b = B.Build(B.parse_args(["--checklist", "--spec", SPEC]), log=quiet)
  b.load_spec()
  return b.C, b.CS, b.A


def cave_decode(cave=CAVE):
  blob = open(os.path.join(cave, "cave.bin"), "rb").read()
  elf = B.S.read_elf(open(os.path.join(cave, "cave.elf"), "rb").read())
  tx = elf["sections"][".text"]
  fs = sorted(v for v in elf["symbols"].values() if tx[0] <= v < tx[0] + tx[1])
  return blob, elf, fs, B.S.decode_cave(blob, tx[0], tx[0] + tx[1], fs, fixed={13: B.RAM_BLOCK[0]})


def images_in(d):
  return [f for f in os.listdir(d) if f.endswith(".bin")] if os.path.isdir(d) else []


class Base(unittest.TestCase):
  @classmethod
  def setUpClass(cls):
    os.makedirs(TMP, exist_ok=True)
    cls.stock = open(B.DEF_STOCK, "rb").read()

  def setUp(self):
    self.out = os.path.join(TMP, self.id().split(".")[-1])
    shutil.rmtree(self.out, ignore_errors=True)
    os.makedirs(self.out)
    self.build_out = os.path.join(self.out, "img")

  def argv(self, *extra, stock=None, cave=CAVE, cal=CAL, mode="--test", spec=SPEC):
    a = ["--cave-dir", cave, "--cal", cal, mode, "--out", self.build_out, "--spec", spec]
    if stock:
      a += ["--stock", stock]
    return a + list(extra)

  def refuse(self, cid, argv, contains=None):
    """Run the builder; it must raise BuildError naming check `cid` and write no image."""
    with self.assertRaises(B.BuildError) as cm:
      B.run(argv, log=quiet)
    msg = str(cm.exception)
    self.assertTrue(msg.startswith(cid + " ") or (cid == "car" and msg.startswith("car build refused")) or
                    (cid == "put" and msg.startswith("refused:")), f"expected {cid}, got: {msg}")
    if contains:
      self.assertIn(contains, msg)
    self.assertEqual(images_in(self.build_out), [], "an image was written although the build was refused")
    return msg

  def stock_variant(self, mutate, reseal=True):
    """A mutated stock image, re-sealed (so 2.7-2.9 pass and the later check is the one under test) unless
    reseal=False."""
    img = bytearray(self.stock)
    mutate(img)
    if reseal:
      B.seal(img)
    p = os.path.join(self.out, "stock_variant.bin")
    open(p, "wb").write(img)
    return p, B.sha(bytes(img))

  def cave_variant(self, patches):
    """patches: [(flash address, new bytes)] applied to cave.bin and to the same bytes of cave.elf; cave.sha256 is
    rewritten so 4.1 passes and the later check is the one under test."""
    d = os.path.join(self.out, "cave")
    os.makedirs(d, exist_ok=True)
    blob = bytearray(open(os.path.join(CAVE, "cave.bin"), "rb").read())
    elf = bytearray(open(os.path.join(CAVE, "cave.elf"), "rb").read())
    secs = B.S.read_elf(bytes(elf))["sections"]
    for addr, nb in patches:
      blob[addr - 0x4BB00:addr - 0x4BB00 + len(nb)] = nb
      for name in (".text", ".rodata"):
        sa, sz, off = secs[name][:3]
        if sa <= addr < sa + sz:
          elf[off + addr - sa:off + addr - sa + len(nb)] = nb
    open(os.path.join(d, "cave.bin"), "wb").write(blob)
    open(os.path.join(d, "cave.elf"), "wb").write(elf)
    os.makedirs(os.path.join(d, "src"), exist_ok=True)
    for f in os.listdir(os.path.join(CAVE, "src")):
      shutil.copyfile(os.path.join(CAVE, "src", f), os.path.join(d, "src", f))
    open(os.path.join(d, "cave.sha256"), "w").write(f"{B.sha(bytes(blob))}  cave.bin\n{B.sha(bytes(elf))}  cave.elf\n")
    return d


class Negative(Base):
  # 1 ----------------------------------------------------------------------------------------------------------------
  def test_01_wrong_stock_hash(self):
    p, _ = self.stock_variant(lambda im: im.__setitem__(0x30000, im[0x30000] ^ 1), reseal=False)
    self.refuse("1.2", self.argv(stock=p))

  def test_01b_wrong_stock_size(self):
    p = os.path.join(self.out, "short.bin")
    open(p, "wb").write(self.stock[:-2])
    self.refuse("1.1", self.argv(stock=p))

  # 2 ----------------------------------------------------------------------------------------------------------------
  def test_02_byte_changed_in_hook_site(self):
    p, h = self.stock_variant(lambda im: struct.pack_into(">I", im, 0x490CC, 0x0004A43C))
    with mock.patch.object(B, "STOCK_SHA256", h):
      self.refuse("2.1", self.argv(stock=p))

  def test_02b_byte_changed_in_swid_site(self):
    p, h = self.stock_variant(lambda im: im.__setitem__(0x37ED7, 0x2B))
    with mock.patch.object(B, "STOCK_SHA256", h):
      self.refuse("2.4", self.argv(stock=p))

  def test_02c_checksum_word_not_stock(self):
    p, h = self.stock_variant(lambda im: struct.pack_into(">I", im, 0x1FFE4, 0x36CB9B5C), reseal=False)
    with mock.patch.object(B, "STOCK_SHA256", h):
      self.refuse("2.8", self.argv(stock=p))

  # 3 ----------------------------------------------------------------------------------------------------------------
  def test_03_non_ff_cave_area(self):
    p, h = self.stock_variant(lambda im: im.__setitem__(0x4F800, 0x00))
    with mock.patch.object(B, "STOCK_SHA256", h):
      self.refuse("2.6", self.argv(stock=p))

  # 4 ----------------------------------------------------------------------------------------------------------------
  def test_04_cave_overlaps_calibration(self):
    C = mods()[0]
    real = B.Build.step4_cave
    orig = C.CAL_ADDR
    end = B.S.read_elf(open(os.path.join(CAVE, "cave.elf"), "rb").read())["sections"][".rodata"]

    def shrink(self_):
      self_.C.CAL_ADDR = (end[0] + end[1] - 0x100) & ~3      # inside the cave: the calibration would overlap it
      return real(self_)
    try:
      with mock.patch.object(B.Build, "step4_cave", shrink):
        self.refuse("4.7", self.argv())
    finally:
      C.CAL_ADDR = orig

  def test_04b_cave_bin_not_its_elf(self):
    d = self.cave_variant([])
    b = bytearray(open(os.path.join(d, "cave.bin"), "rb").read())
    b[0x100] ^= 0x01
    open(os.path.join(d, "cave.bin"), "wb").write(b)
    self.refuse("4.1", self.argv(cave=d))
    open(os.path.join(d, "cave.sha256"), "w").write(
      f"{B.sha(bytes(b))}  cave.bin\n{B.sha(open(os.path.join(d, 'cave.elf'), 'rb').read())}  cave.elf\n")
    self.refuse("4.6", self.argv(cave=d))

  # 5 ----------------------------------------------------------------------------------------------------------------
  def test_05_forbidden_address_in_cave(self):
    # the first movi20 in _snapshot (main entry only) that loads an allowed stock read 0xFFF85xxx: make it load
    # 0xFFF85000 (in no allowed list). The main entry's walk refuses it.
    A = mods()[2]
    reads = {a_ for a_, k_ in A.SNAPSHOT}
    _, elf, fs, r = cave_decode()
    lo = elf["symbols"]["_snapshot"]
    hi = min(v for v in fs if v > lo)
    a = next(a_ for a_, k_, v_ in r["consts"] if k_ == "movi20" and v_ in reads and v_ >> 12 == 0xFFF85 and lo <= a_ < hi)
    d = self.cave_variant([(a + 2, struct.pack(">H", 0x5000))])
    self.refuse("4.10a", self.argv(cave=d), "0xfff85000")

  def test_05b_trampoline_jumps_elsewhere(self):
    blob = open(os.path.join(CAVE, "cave.bin"), "rb").read()
    lit = 0x4BB00 + B.S.find_all(blob, struct.pack(">I", B.LKAS_OUTPUT))[0]
    d = self.cave_variant([(lit, struct.pack(">I", 0x0004A440))])
    self.refuse("4.10a", self.argv(cave=d), "jump target")

  def test_05c_forbidden_instruction(self):
    # put `ldc r0,sr` (400e) over the nop slot of the trampoline's rts/jmp area: a forbidden class
    blob = open(os.path.join(CAVE, "cave.bin"), "rb").read()
    a = next(i for i in range(0x20, 0x200, 2) if blob[i:i + 2] == b"\x00\x09")
    d = self.cave_variant([(0x4BB00 + a, bytes.fromhex("400e"))])
    self.refuse("4.9", self.argv(cave=d))

  # 6 ----------------------------------------------------------------------------------------------------------------
  def test_06_build_id_differs(self):
    # the `mov #BUILD_ID,Rn` in _frame_slow whose value is stored to tx_slow[4]: change it to BUILD_ID + 1
    C = mods()[0]
    blob, elf, fs, r = cave_decode()
    lo = elf["symbols"]["_frame_slow"]
    hi = min(v for v in fs if v > lo)
    ea = C.STATE_BASE + C.STATE_FIELDS["tx_slow"][0] + 4
    cands = [a for a in sorted(r["insns"]) if lo <= a < hi and blob[a - 0x4BB00] >> 4 == 0xE
             and blob[a + 1 - 0x4BB00] == C.BUILD_ID]
    hit = None
    for a in cands:
      b2 = bytearray(blob)
      b2[a + 1 - 0x4BB00] = C.BUILD_ID + 1
      r2 = B.S.decode_cave(bytes(b2), 0x4BB00, 0x4BB00 + elf["sections"][".text"][1], fs, fixed={13: B.RAM_BLOCK[0]})
      if B.S.const_byte_stores(bytes(b2), 0x4BB00, r2, lo, hi, ea) == [C.BUILD_ID + 1]:
        hit = a
        break
    self.assertIsNotNone(hit, "no BUILD_ID store found to mutate")
    d = self.cave_variant([(hit + 1, bytes([C.BUILD_ID + 1]))])
    self.refuse("4.16", self.argv(cave=d), f"binary [{C.BUILD_ID + 1}]")

  # 7 ----------------------------------------------------------------------------------------------------------------
  def test_07_calibration_fails_validate_cal(self):
    C, CS, _ = mods()

    def bad():
      o, t = CS.SOURCES[CAL]()
      o = dict(o, d_max=C.STOCK_OUT_CLAMP + 1)
      return o, t
    with mock.patch.dict(CS.SOURCES, {"cal_bad": bad}):
      self.refuse("5.1", self.argv(cal="cal_bad"))

  def test_07b_unknown_calibration(self):
    self.refuse("5.1", self.argv(cal="cal_nonexistent"))

  def test_07c_serialised_block_tampered(self):
    C = mods()[0]
    real = C.serialise_cal

    def flip(cal, for_car=False):
      b = bytearray(real(cal, for_car=for_car))
      b[0x40] ^= 0x01
      return bytes(b)
    with mock.patch.object(C, "serialise_cal", flip):
      self.refuse("5.5", self.argv())

  # 8 ----------------------------------------------------------------------------------------------------------------
  @needs_full
  def test_08_for_car_with_refused_calibration(self):
    msg = self.refuse("5.2", self.argv(mode="--for-car"))
    self.assertIn("for_car=True", msg)

  @needs_full
  def test_08a_for_car_confirmed_cal_without_stamp(self):
    # task 5: cal_fd_r5 passes serialise_cal(for_car=True) and 5.9 (confirmed literally); with no proof stamp and no
    # owner decision file the car gate refuses, and no image is written
    msg = self.refuse("car", self.argv(cal=CONF, mode="--for-car"))
    self.assertIn("proof stamp missing", msg)
    self.assertIn("owner decision file missing", msg)

  @needs_full
  def test_08a2_for_car_r8p_reaches_the_gate_only(self):
    # revision 2.6.4: cal_target_r8p (owner-confirmed 2026-12-09) passes 5.2 and 5.9, so its car build stops only at the
    # gate (no proof stamp, no owner decision file); one count more in a changed field is refused at 5.2 (pending)
    C, CS, _ = mods()
    nm = "cal_target_r9b" if R28 else "cal_target_r8p"   # 2.8: the same test on the 2.8 confirmed calibration
    if nm not in CS.SOURCES:
      self.skipTest(f"spec has no {nm}")
    msg = self.refuse("car", self.argv(cal=nm, mode="--for-car"))
    self.assertIn("proof stamp missing", msg)
    self.assertIn("owner decision file missing", msg)
    for field in ("ki_q16", "ks_q16", "kf_d"):
      def bumped(src=CS.SOURCES[nm], field=field):
        o, t = src()
        v = C.cal_values(o)[field]
        return dict(o, **{field: v[:-1] + [v[-1] + 1]}), t
      with mock.patch.dict(CS.SOURCES, {nm: bumped}):
        msg = self.refuse("5.2", self.argv(cal=nm, mode="--for-car"))
        self.assertIn(field, msg)

  def test_08b_for_car_gate_without_stamp_or_owner_file(self):
    # The car gate on its own (no image is produced: the gate raises before any write). serialise_cal(for_car=True)
    # is NOT bypassed; the gate is called directly on a test build's state.
    b = B.run(self.argv(), log=quiet)
    with self.assertRaises(B.BuildError) as cm:
      b.car_gate(b.image_sha)
    self.assertIn("proof stamp missing", str(cm.exception))
    self.assertIn("owner decision file missing", str(cm.exception))

  def test_08c_for_car_gate_wrong_stamp(self):
    b = B.run(self.argv(), log=quiet)
    st = os.path.join(self.out, "stamp.json")
    ow = os.path.join(self.out, "owner.json")
    stamp = {"format": B.STAMP_FORMAT, "cave_bin_sha256": b.cave_sha, "cave_elf_sha256": b.elf_sha,
             "build_id": b.C.BUILD_ID, "cal_version": b.C.CAL_VERSION, "layout_version": b.C.LAYOUT_VERSION,
             "consts_sha256": b.spec_files["consts.py"], "confirmed_cals_sha256": b.spec_files["confirmed_cals.py"],
             "spec_dir": b.spec_label, "cal_name": CAL, "cal_id": b.cal_id,
             "cal_block_sha256": B.sha(b.cal_blob), "image_sha256": b.image_sha,
             "proofs": [{"id": p, "result": "pass"} for p in B.REQUIRED_PROOFS]}
    owner = {"format": B.OWNER_FORMAT, "image_sha256": b.image_sha, "cal_name": CAL, "cal_id": b.cal_id,
             "decision": "approved", "owner": "test", "date": "2026-12-06"}
    json.dump(stamp, open(st, "w"))
    json.dump(owner, open(ow, "w"))
    b.a.proof_stamp, b.a.owner_decision = st, ow
    b.car_gate(b.image_sha)                    # complete files: the gate itself passes (serialise_cal still refuses)
    for k, v in (("cave_bin_sha256", "0" * 64), ("image_sha256", "1" * 64), ("cal_id", 1),
                 ("confirmed_cals_sha256", "2" * 64), ("format", "zoompilot-eps-m1-proof-stamp/1")):
      json.dump(dict(stamp, **{k: v}), open(st, "w"))
      with self.assertRaises(B.BuildError):
        b.car_gate(b.image_sha)
    json.dump(dict(stamp, proofs=[{"id": p, "result": "pass"} for p in B.REQUIRED_PROOFS[:-1]]), open(st, "w"))
    with self.assertRaises(B.BuildError) as cm:
      b.car_gate(b.image_sha)
    self.assertIn(B.REQUIRED_PROOFS[-1], str(cm.exception))
    json.dump(stamp, open(st, "w"))
    json.dump(dict(owner, decision="pending"), open(ow, "w"))
    with self.assertRaises(B.BuildError):
      b.car_gate(b.image_sha)

  # 9 ----------------------------------------------------------------------------------------------------------------
  def test_09_second_hook_value_planted(self):
    for at in (0x5FF00, 0x5FF01):            # aligned and unaligned
      p, h = self.stock_variant(lambda im: struct.pack_into(">I", im, at, B.LKAS_OUTPUT))
      with mock.patch.object(B, "STOCK_SHA256", h):
        self.refuse("3.1", self.argv(stock=p))

  def test_09b_new_reference_into_cave(self):
    p, h = self.stock_variant(lambda im: struct.pack_into(">I", im, 0x5FF00, 0x0004C000))
    with mock.patch.object(B, "STOCK_SHA256", h):
      self.refuse("3.2", self.argv(stock=p))

  def test_09c_pinned_word_changed(self):
    p, h = self.stock_variant(lambda im: struct.pack_into(">I", im, 0x43888, 0x0004BAB2))
    with mock.patch.object(B, "STOCK_SHA256", h):
      self.refuse("3.2", self.argv(stock=p))

  def test_09d_movi20_into_ram_block(self):
    # a `movi20 #0xFFF85E00,r1` planted in stock code space (0x5FF00): the brute-force decode finds it
    p, h = self.stock_variant(lambda im: im.__setitem__(slice(0x5FF00, 0x5FF04), bytes.fromhex("01805e00")))
    with mock.patch.object(B, "STOCK_SHA256", h):
      self.refuse("3.3", self.argv(stock=p))

  # 10 ---------------------------------------------------------------------------------------------------------------
  def test_10_write_into_boot_block_and_protected_areas(self):
    b = B.Build(B.parse_args(self.argv()), log=quiet)
    b.load_spec()
    b.step1_stock()
    b.step2_sites()
    b.step3_refs()
    b.step4_cave()
    b.step5_cal()
    b.step6_write()
    for addr, n, what in ((0x0100, 1, "boot block"), (0x7FFF, 2, "boot block"), (0x4BAB1, 1, "erased gap"),
                          (0x4BAFF, 2, "erased gap"), (0x55108, 1, "0x55108"), (0x5665A, 2, "LKAS limit table"),
                          (0x5666C, 2, "LKAS limit table"), (0x1D11A, 2, "monitor twin"), (0x1D12C, 2, "monitor twin"),
                          (0x4A71E, 4, "clamp"), (0x1D41E, 4, "monitor clamp"), (0x43888, 4, "pinned word"),
                          (0x48B38, 4, "seed hook instructions"), (0x56438, 2, "re-arm hold")):
      with self.assertRaises(B.BuildError, msg=f"{addr:#x}") as cm:
        b.put("test", addr, b"\x00" * n, None)
      self.assertIn(what, str(cm.exception))

  def test_10b_unattributed_change_caught(self):
    real = B.Build.step6_write

    def extra(self_):
      real(self_)
      self_.img[0x30000] ^= 0x01             # a stray byte, then re-seal so the seals pass
      B.seal(self_.img)
    with mock.patch.object(B.Build, "step6_write", extra):
      self.refuse("7.3", self.argv())

  def test_10c_protected_region_changed_after_write(self):
    real = B.Build.step6_write

    def bump(self_):
      real(self_)
      self_.img[0x5666C] ^= 0x01
      self_.sites.append(("cave code", 0x5666C, 1, bytes([self_.stock[0x5666C]]), bytes([self_.img[0x5666C]])))
      B.seal(self_.img)
    with mock.patch.object(B.Build, "step6_write", bump):
      self.refuse("7.6", self.argv())

  # 11 ---------------------------------------------------------------------------------------------------------------
  def test_11_reversed_reseal_order(self):
    for order in (("sum16", "crc_b", "crc_a"), ("crc_a", "sum16", "crc_b"), ("sum16", "crc_a", "crc_b")):
      with self.assertRaises(B.BuildError):
        B.seal(bytearray(self.stock), order)
    with self.assertRaises(B.BuildError):
      B.check_seal_order(("crc_a", "crc_b"))
    # what the order rule protects: with a change inside CRC block B, sealing the sum first leaves a stale sum
    img = bytearray(self.stock)
    img[0x15000] ^= 0x01
    B._apply_seals(img, ("sum16", "crc_a", "crc_b"))
    res = {n.split()[0] + n.split()[1]: okk for n, _, _, okk in B.verify_seals(img)}
    self.assertTrue(res["CRC-32A"] and res["CRC-32B"])
    self.assertFalse(res["SUM-160xC000-0x5FF7F"], "a wrong order must leave the sum stale")
    img2 = bytearray(self.stock)
    img2[0x15000] ^= 0x01
    B.seal(img2)
    self.assertTrue(all(okk for *_, okk in B.verify_seals(img2)))

  def test_11b_stale_seal_after_build_caught(self):
    real = B.Build.step6_write

    def stale(self_):
      real(self_)
      struct.pack_into(">H", self_.img, 0x5FF80, B.S.u16(self_.stock, 0x5FF80))
    with mock.patch.object(B.Build, "step6_write", stale):
      self.refuse("7.9", self.argv())

  # 13-17: revision 2.3 (calibration v4 at CAL_ADDR, spec folders, provenance) ----------------------------------------
  def test_13_wrong_cal_version_in_consts(self):
    C = mods()[0]
    orig = C.CAL_VERSION
    try:
      C.CAL_VERSION = orig - 1                     # the builder would serialise a version the cave refuses
      self.refuse("4.21", self.argv(), "CAL_VERSION")
    finally:
      C.CAL_VERSION = orig

  def test_13b_wrong_cal_version_in_block(self):
    C = mods()[0]
    real = C.serialise_cal

    def v3(cal, for_car=False):
      b = bytearray(real(cal, for_car=for_car))
      o = C.CAL_OFFSETS["version"][0]
      struct.pack_into(">i", b, o, C.CAL_VERSION - 1)
      struct.pack_into(">H", b, C.CAL_LENGTH - 2, 0)
      struct.pack_into(">H", b, C.CAL_LENGTH - 2, (-sum(struct.unpack_from(f">{C.CAL_LENGTH // 2}H", b))) & 0xFFFF)
      return bytes(b)                              # sum re-sealed: only the version is wrong
    with mock.patch.object(C, "serialise_cal", v3):
      self.refuse("5.5", self.argv(), "version")

  def test_14_calibration_at_the_old_address(self):
    C = mods()[0]
    orig = C.CAL_ADDR
    try:
      if R28:   # 2.8: the 4084-byte block fits from 0x4F000; past the end needs a higher address, a fitting one is lower
        C.CAL_ADDR = 0x4F100
        self.refuse("4.7", self.argv(), f"{0x4F100 + C.CAL_LENGTH:#x}")
        C.CAL_ADDR = orig - 4
        self.refuse("4.21", self.argv(), "CAL_ADDR")
        return
      C.CAL_ADDR = 0x4F000                         # the 2.1/2.2 address: the block would run past 0x50000
      self.refuse("4.7", self.argv(), f"{0x4F000 + C.CAL_LENGTH:#x}")
      C.CAL_ADDR = orig + 0x100                    # an address that fits (after the cave, before 0x50000) but is
      self.refuse("4.21", self.argv(), "CAL_ADDR")  # not the cave's CAL_ADDR (below CAL_ADDR overlaps a 12288+ B cave)
    finally:
      C.CAL_ADDR = orig

  def test_15_spec_folder_not_revision_25(self):
    for other in ("spec", "spec22", "spec23", "spec24"):
      p = os.path.join(B.EA, other)
      # spec22 here holds only the two files the provenance tests read; a partial folder is refused before 0.1
      if os.path.isfile(os.path.join(p, "angle_ref_mazda.py")):
        self.refuse("0.1", self.argv(spec=p), "spec revision")
    mods()                                         # back to SPEC for the following tests

  def test_15d_spec_copy_with_other_consts(self):
    # a 2.5 spec folder whose consts.py differs by one comment line: the cave's recorded sha256 no longer matches
    d = os.path.join(self.out, "spec25x")
    shutil.copytree(SPEC, d, ignore=shutil.ignore_patterns("__pycache__", "tests"))
    with open(os.path.join(d, "consts.py"), "a") as f:
      f.write("# test_15d\n")
    try:
      self.refuse("4.20", self.argv(spec=d), "builder loaded")
    finally:
      mods()

  def test_15b_cave_without_spec_record(self):
    d = self.cave_variant([])
    os.remove(os.path.join(d, "src", "gen_consts.h"))
    self.refuse("4.20", self.argv(cave=d), "records its spec")

  def test_15c_cave_from_an_older_spec(self):
    for c in ("cave_7c9fce94", "cave_9a5e7d07"):                 # the 2.1 cave (no spec record) and the 2.3 cave
      old = os.path.join(HERE, "out", "inputs", c)
      if os.path.isdir(old):
        self.refuse("4.20", self.argv(cave=old))

  @needs_full
  def test_16_for_car_refusals_25(self):
    # task 5 and the 2.5 rules. consts.car_refusals (5.2) first:
    msg = self.refuse("5.2", self.argv(cal="cal_first_drive", mode="--for-car"))
    self.assertIn("seed_n", msg)                                 # unconfirmed engage wait
    if not R28:   # 2.8: cal_fd_v3 no longer loads (cross rule auth_at_limit, 5.1); r9a stands for an unconfirmed set
      msg = self.refuse("5.2", self.argv(cal="cal_fd_v3", mode="--for-car"))
    else:
      msg = self.refuse("5.2", self.argv(cal="cal_target_r9a", mode="--for-car"))
    self.assertIn("owner confirmation pending", msg)
    C, CS, _ = mods()
    bumps = ((("cal_target_r9b", "kf_d"), ("cal_target_r9b", "seed_n"), ("cal_target_r9b", "h_lo")) if R28 else
             (("cal_fd_r5", "kf_d"), ("cal_fd_r5", "seed_n"), ("cal_target_r5", "law_hi")))
    for name, field in bumps:
      def bumped(src=CS.SOURCES[name], field=field):
        o, t = src()
        v = C.cal_values(o)[field]
        o = dict(o, **{field: ([v[0] + 1] + v[1:]) if isinstance(v, list) else v + 1})
        return o, t
      with mock.patch.dict(CS.SOURCES, {name: bumped}):
        msg = self.refuse("5.2", self.argv(cal=name, mode="--for-car"))
        self.assertIn(field, msg)

  @needs_full
  def test_16b_builder_confirmed_check_independent_of_car_refusals(self):
    # 5.9 is the builder's own comparison: with consts.car_refusals switched off (as if the spec had a bug), a car
    # build of a bumped cal_fd_r5, of cal_first_drive and of a copy of cal_fd_r5 under another name still refuses
    C, CS, _ = mods()

    def bumped(src=CS.SOURCES[CONF]):
      o, t = src()
      return dict(o, kf_d=[56] * 6), t
    with mock.patch.object(C, "car_refusals", lambda cal: []):
      with mock.patch.dict(CS.SOURCES, {CONF: bumped}):
        msg = self.refuse("5.9", self.argv(cal=CONF, mode="--for-car"))
        self.assertIn("kf_d", msg)
      msg = self.refuse("5.9", self.argv(cal="cal_first_drive", mode="--for-car"))
      self.assertIn("not a confirmed calibration", msg)
      with mock.patch.dict(CS.SOURCES, {CONF + "_copy": CS.SOURCES[CONF]}):
        msg = self.refuse("5.9", self.argv(cal=CONF + "_copy", mode="--for-car"))
        self.assertIn("not a confirmed calibration", msg)

  # 17-19: revision 2.5 (second entry, seed routine, pinned debounce limit) --------------------------------------------
  def test_17_seed_hook_site_not_stock(self):
    C = mods()[0]
    p, h = self.stock_variant(lambda im: struct.pack_into(">I", im, C.SEED_HOOK_LITERAL, C.SEED_HOOK_STOCK + 4))
    with mock.patch.object(B, "STOCK_SHA256", h):
      self.refuse("2.11", self.argv(stock=p))

  def test_17b_debounce_limit_not_stock(self):
    C = mods()[0]
    p, h = self.stock_variant(lambda im: struct.pack_into(">H", im, C.DEB_LIMIT_ROM, 0x007D))
    with mock.patch.object(B, "STOCK_SHA256", h):
      self.refuse("2.12", self.argv(stock=p), hex(C.DEB_LIMIT_ROM))

  def test_17c_second_seed_target_value_planted(self):
    C = mods()[0]
    p, h = self.stock_variant(lambda im: struct.pack_into(">I", im, 0x5FF01, C.SEED_HOOK_STOCK))
    with mock.patch.object(B, "STOCK_SHA256", h):
      self.refuse("3.1b", self.argv(stock=p))

  def test_17d_second_reader_of_the_seed_literal(self):
    # plant `mov.l @(disp,PC),r1` at 0x48BB0 whose literal is 0x48C00: a second reader of the seed hook literal
    C = mods()[0]
    at = 0x48BB0
    d = (C.SEED_HOOK_LITERAL - ((at & ~3) + 4)) // 4
    p, h = self.stock_variant(lambda im: struct.pack_into(">H", im, at, 0xD100 | d))
    with mock.patch.object(B, "STOCK_SHA256", h):
      self.refuse("3.9b", self.argv(stock=p))

  def test_17e_spec_and_builder_sites_disagree(self):
    C = mods()[0]
    with mock.patch.object(C, "HOOK_LITERAL", C.HOOK_LITERAL + 4):
      self.refuse("2.0", self.argv(), "HOOK_LITERAL")

  def test_17f_spec_change_list_incomplete(self):
    C = mods()[0]
    short = tuple(x for x in C.STOCK_BYTES_CHANGED if x[0] != C.SEED_HOOK_LITERAL)
    with mock.patch.object(C, "STOCK_BYTES_CHANGED", short):
      self.refuse("7.17", self.argv())

  def test_18_seed_calls_wrong_stock_function(self):
    C = mods()[0]
    blob = open(os.path.join(CAVE, "cave.bin"), "rb").read()
    lit = 0x4BB00 + B.S.find_all(blob, struct.pack(">I", C.SEED_HOOK_STOCK))[0]
    d = self.cave_variant([(lit, struct.pack(">I", C.SEED_HOOK_STOCK + 4))])
    self.refuse("4.10b", self.argv(cave=d), "CALL")

  def test_18b_seed_routine_writes_main_block(self):
    # _seed_put's base movi20 #SEED_BASE -> #STATE_BASE + 0x100: the seed walk sees writes into the main block
    C = mods()[0]
    blob, elf, fs, r = cave_decode()
    lo = elf["symbols"]["_seed_put"]
    hi = min(v for v in fs if v > lo)
    a = next(a_ for a_, k_, v_ in r["consts"] if k_ == "movi20" and v_ == C.SEED_BASE and lo <= a_ < hi)
    d = self.cave_variant([(a + 2, struct.pack(">H", (C.STATE_BASE + 0x100) & 0xFFFF))])
    self.refuse("4.10b", self.argv(cave=d), hex(C.STATE_BASE + 0x100)[:-1])

  def test_18c_main_cave_writes_seed_block(self):
    # _stage_magic's `movi20 #STATE_BASE` (the base of the magic check and of the 0x200-byte zeroing loop) moved to
    # SEED_BASE: the main entry would now zero the seed block. The main walk refuses the writes.
    C = mods()[0]
    blob, elf, fs, r = cave_decode()
    lo = elf["symbols"]["_stage_magic"]
    hi = min(v for v in fs if v > lo)
    a = next(a_ for a_, k_, v_ in r["consts"] if k_ == "movi20" and v_ == C.STATE_BASE and lo <= a_ < hi)
    d = self.cave_variant([(a + 2, struct.pack(">H", C.SEED_BASE & 0xFFFF))])
    self.refuse("4.10a", self.argv(cave=d), hex(C.SEED_BASE))

  def test_18d_seed_write_through_unknown_pointer(self):
    # _seed_put's `movi20 #SEED_BASE,r1` replaced by `mov.l @r4,r1; nop`: the base now comes from memory, so the walk
    # cannot compute the write address. The seed entry must refuse an unresolved write (fail closed), not skip it.
    C = mods()[0]
    blob, elf, fs, r = cave_decode()
    lo = elf["symbols"]["_seed_put"]
    hi = min(v for v in fs if v > lo)
    a = next(a_ for a_, k_, v_ in r["consts"] if k_ == "movi20" and v_ == C.SEED_BASE and lo <= a_ < hi)
    reg = (blob[a - 0x4BB00] & 0xF)
    d = self.cave_variant([(a, struct.pack(">HH", 0x6042 | reg << 8, 0x0009))])
    self.refuse("4.10b", self.argv(cave=d), "address not computable")

  def test_12_checksum_implementation_matches_stock(self):
    seals = B.verify_seals(self.stock)
    self.assertTrue(all(s[3] for s in seals))
    self.assertEqual([s[1] for s in seals[:3]], [0xE7146298, 0x36CB9B5B, 0x594A])


class Positive(Base):
  @needs_full
  def test_17g_spec_change_list_without_the_transmit_id(self):
    # revision 3.2: the transmit ID halfword is a stock byte the spec must list; a list without it is refused
    C = mods()[0]
    if getattr(C, "TX_ID_SITE", None) is None:
      self.skipTest("spec before 3.2: no transmit ID site")
    short = tuple(x for x in C.STOCK_BYTES_CHANGED if x[0] != C.TX_ID_SITE)
    with mock.patch.object(C, "STOCK_BYTES_CHANGED", short):
      self.refuse("7.17", self.argv())

  def test_17h_transmit_id_table_not_stock(self):
    # 2.14: handle 2's entry is not 0x6B2 << 2 (a unit whose table differs), a second pointer to the table, a second
    # loader of its literal, or the new ID already in the table: refused before anything is written
    C = mods()[0]
    if getattr(C, "TX_ID_SITE", None) is None:
      self.skipTest("spec before 3.2: no transmit ID site")
    lit = B.TXID_LIT
    for name, f in (("entry", lambda im: struct.pack_into(">H", im, C.TX_ID_SITE, 0x6B4 << 2)),
                    ("new ID already listed", lambda im: struct.pack_into(">H", im, C.TX_ID_SITE + 2, C.ADDR_FB_FAST << 2)),
                    ("second pointer", lambda im: struct.pack_into(">I", im, 0x5FF04, B.TXID_TABLE)),
                    ("second loader", lambda im: struct.pack_into(">H", im, 0x38D00, 0xD000 | ((lit - (0x38D00 + 4)) // 4)))):
      with self.subTest(name):
        p, h = self.stock_variant(f)
        with mock.patch.object(B, "STOCK_SHA256", h):
          self.refuse("2.14", self.argv(stock=p))

  def test_17i_spec_transmit_id_disagrees(self):
    C = mods()[0]
    if getattr(C, "TX_ID_SITE", None) is None:
      self.skipTest("spec before 3.2: no transmit ID site")
    with mock.patch.object(C, "TX_ID_PATCH", (0x21A << 2).to_bytes(2, "big")):
      self.refuse("2.14", self.argv())

  def test_build_and_determinism(self):
    b1 = B.run(self.argv(cal=CONF), log=quiet)
    first = {f: open(os.path.join(self.build_out, f), "rb").read() for f in os.listdir(self.build_out)}
    self.assertTrue(all(f.startswith("TEST-ONLY-NOT-FOR-CAR_") for f in first))
    other = os.path.join(self.out, "second")
    cwd = os.getcwd()
    try:
      os.chdir("/")
      a2 = self.argv(cal=CONF)
      a2[a2.index("--out") + 1] = other
      b2 = B.run(a2, log=quiet)
    finally:
      os.chdir(cwd)
    second = {f: open(os.path.join(other, f), "rb").read() for f in os.listdir(other)}
    self.assertEqual(first, second)
    self.assertEqual(b1.image_sha, b2.image_sha)
    self.assertTrue(all(c[2] == "PASS" for c in b1.checks))
    img = first[b1.stem + ".bin"]
    self.assertEqual(B.f188_string(img).rstrip(b"\0"), b"KSD5+3210X+C+00")
    dj = json.loads(first[b1.stem + ".diff.json"])
    self.assertEqual(dj["unattributed"], [])
    self.assertEqual(dj["kind"], "TEST")
    self.assertEqual(dj["confirmed_cals"]["problems"], [])
    sites = {"software ID", "seed hook literal", "hook literal", "cave code", "cave rodata", "calibration", "checksum word sum16"}
    if getattr(mods()[0], "TX_ID_SITE", None) is not None:
      sites.add("transmit ID")   # revision 3.2
      C = mods()[0]
      self.assertEqual(img[C.TX_ID_SITE:C.TX_ID_SITE + 2], C.TX_ID_PATCH)
    self.assertEqual(sorted({r_["site"] for r_ in dj["changed_runs"]}), sorted(sites))


# ---- V6: the V6 builder path (V6-B1..B4, B9; V6_IMPL_SPEC 8.8 negative images) ---------------------------------------
# WP7_V6_CAVE_DIR: a V6 cave build (firmware/build.sh with V6=1: cave.bin, cave2.bin, cave3.bin, regions.json with r3),
# generated from the spec under test. Without it the V6 tests are skipped with the reason printed.
V6_CAVE = os.environ.get("WP7_V6_CAVE_DIR", "")
if V6_CAVE:
  os.environ["V6_IMAGE_REGISTER"] = os.path.join(tempfile.mkdtemp(), "register.jsonl")      # the tests' own: the real one refuses their images
  open(os.environ["V6_IMAGE_REGISTER"], "w").close()
V6_SPEC = os.path.abspath(os.environ.get("WP7_V6_SPEC") or os.path.join(B.EA, "spec60"))   # the spec the V6 cave was made from
needs_v6 = unittest.skipUnless(V6_CAVE and os.path.isfile(os.path.join(V6_CAVE, "cave3.bin")),
                               "set WP7_V6_CAVE_DIR to a V6 cave build (firmware/build.sh with V6=1)")


def _v6_off():
  m = sys.modules.get("consts")
  if m is not None and hasattr(m, "set_rev6"):
    m.set_rev6(False)            # the V6 tests switch the shared consts module to V6; the other classes expect V5.3


@needs_v6
class V6(Base):
  """Steps 1-4 run once (the cave checks are the same for all four images); each test runs steps 5-7 and the emit on a
  copy of that build, with its mutation, and asserts the refusing check id and that no image was written."""
  _prep = {}

  @classmethod
  def tearDownClass(cls):
    _v6_off()
    cls._prep.clear()

  def v6argv(self, name, *extra, cave=None):
    return ["--v6", "--cave-dir", cave or V6_CAVE, "--cal", name, "--test", "--out", self.build_out, "--spec", V6_SPEC] + list(extra)

  def build(self, name):
    import copy
    if "b" not in V6._prep:
      b = B.Build(B.parse_args(self.v6argv(name)), log=quiet)
      b.load_spec()
      b.step1_stock()
      b.step2_sites()
      b.step3_refs()
      b.step4_cave()
      V6._prep["b"] = b
    p = V6._prep["b"]
    b = copy.copy(p)
    b.checks = list(p.checks)
    b.a = copy.copy(p.a)
    b.a.cal, b.a.out = name, self.build_out
    return b

  def finish(self, b, after6=None):
    b.step5_cal()
    b.step6_write()
    if after6:
      after6(b)
    b.step7_post()
    b.emit()
    return b

  def refuse6(self, cid, name, after6=None, contains=None):
    with self.assertRaises(B.BuildError) as cm:
      self.finish(self.build(name), after6)
    msg = str(cm.exception)
    ids = cid if isinstance(cid, tuple) else (cid,)
    self.assertTrue(any(msg.startswith(c + " ") or (c == "put" and msg.startswith("refused:")) for c in ids),
                    f"expected {cid}, got: {msg}")
    if contains:
      self.assertIn(contains, msg)
    self.assertEqual(images_in(self.build_out), [], "an image was written although the build was refused")
    return msg

  def C(self):
    return V6._prep["b"].C if "b" in V6._prep else self.build("R-S0").C

  @staticmethod
  def reseal(b):
    B.seal(b.img, B.SEAL_ORDER)

  # positive: the raised image passes every check and changes exactly D01's bytes in block B
  def test_v6_00_each_image_passes(self):
    st = open(B.DEF_STOCK, "rb").read()
    self.assertEqual(sorted(self.C().V6_CALS), ["K-S0", "R-S0", "R-S1"])
    for name in ("K-S0", "R-S0", "R-S1"):
      with self.subTest(name):
        shutil.rmtree(self.build_out, ignore_errors=True)
        b = self.build(name)
        if name == "R-S1":
          self.finish(b)
          self.assertFalse([c for c in b.checks if c[2] == "FAIL"])
        else:                              # the two fixtures carry the release's enable word, not the one ruled for them: refused there and nowhere else
          with self.assertRaisesRegex(B.BuildError, r"^7\.20p .*v53_en 190, ruled 2046$"):
            self.finish(b)
          continue
        img = bytes(b.img)
        self.assertEqual(b.cal_id, b.C.cal_id_of(b.cal_blob, b.cal53_blob, b.cal6_blob))
        bb = [i for i in range(0x10000, 0x20000) if img[i] != st[i]]
        self.assertTrue(set(bb) <= set(range(0x1D11A, 0x1D13E)) | set(range(0x1FFE4, 0x1FFE8)) and bb)
        self.assertEqual(img[0x5665A:0x5667E], img[0x1D11A:0x1D13E])
        self.assertTrue(b.stem.startswith(f"TEST-ONLY-NOT-FOR-CAR_ksd5-m1_b16_{name}_"))

  # 8.8 / D01 negative images
  def test_v6_01_monitor_copy_left_stock(self):
    def f(b):
      b.img[V6R.MON_AXIS:V6R.MON_END] = b.stock[V6R.MON_AXIS:V6R.MON_END]
      b.sites = [x for x in b.sites if x[0] != "ROM table (monitor)"]
      self.reseal(b)
    self.refuse6("7.10", "R-S1", f)

  def test_v6_02_wrong_crc_b_word(self):
    def f(b):
      b.img[B.CRC_B[2] + 3] ^= 0x01
      B._apply_seals(b.img, ("sum16",))      # SUM-16 consistent, so only the CRC-B word is wrong
      self.assertEqual(V6R.check_710(b.stock, bytes(b.img), "R")[0][2], "FAIL")   # v6_rom's own residue check too
    self.refuse6("7.9", "R-S1", f)

  def test_v6_02b_stale_crc_b_word(self):
    def f(b):
      b.img[B.CRC_B[2]:B.CRC_B[2] + 4] = b.stock[B.CRC_B[2]:B.CRC_B[2] + 4]
      B._apply_seals(b.img, ("sum16",))
    self.refuse6("7.9", "R-S0", f)

  def test_v6_03_tables_unequal(self):
    def f(b):
      b.img[V6R.MON_VALS + 3] ^= 0x01        # the monitor copy off by one byte (inside its span, so 7.10 holds)
      self.reseal(b)
    self.both("7.20a", "R-S1", f)

  def both(self, cid, name, f, first="7.10b"):
    """rom_cap_check (7.10b) reads both copies before the other table checks and refuses first; then cid alone, with every other check only recorded."""
    self.refuse6(first, name, f)
    shutil.rmtree(self.build_out, ignore_errors=True)
    return self.refuse6(cid, name, lambda b: (self.isolate(b, cid), f(b)))

  def test_v6_04_rom_values_out_of_rule(self):
    C, ruled = self.C(), tuple(V6R.ROM_R)
    self.assertEqual(ruled, tuple(C.ROM_R_VALS))
    # one knot moved in the ruled table (axis raw 40 80 90 100 120 160 200 220 240). A move that changes which bytes differ
    # from stock is refused by the exact 7.10 first; the rule's own check is then shown to refuse it alone.
    for why, k, v, cid, first in (("below stock at a knot", 1, 1300, "7.20b", "7.20b"),
                                  ("below stock between two knots only", 1, 1378, "7.20b", "7.20b"),
                                  ("above 2208", 0, 2209, "7.20b", "7.20b"),
                                  ("rising with speed", 3, 1240, "7.20b", "7.20b"),
                                  ("legal but not the ruled table", 3, 1190, "7.20c", "7.20c")):
      vals = ruled[:k] + (v,) + ruled[k + 1:]
      with self.subTest(why), mock.patch.object(C, "ROM_R_VALS", vals):
        shutil.rmtree(self.build_out, ignore_errors=True)
        self.refuse6(first, "R-S1")
        shutil.rmtree(self.build_out, ignore_errors=True)
        self.refuse6(cid, "R-S1", lambda b, cid=cid: self.isolate(b, cid))

  def test_v6_05_row_above_rom_outside_accepted_speeds(self):
    # was on R-S2, which the spec no longer has. A row over the table is not the ruled row either (7.20p), so 7.20d is shown
    # to refuse it alone
    import copy
    C = self.C()
    row = copy.deepcopy(C.V6_CALS["R-S1"])
    row["cal6"]["ceil6"][3] = 1400             # valid cal6 (<= 2208), but the ROM now binds
    with mock.patch.dict(C.V6_CALS, {"R-S1": row}):
      self.refuse6("7.20p", "R-S1", contains="ceil6")
      shutil.rmtree(self.build_out, ignore_errors=True)
      self.refuse6("7.20d", "R-S1", lambda b: self.isolate(b, "7.20d"))
    shutil.rmtree(self.build_out, ignore_errors=True)
    self.assertEqual(C.V6_ROM_EXCEED["R-S1"], ((), 0))
    with mock.patch.dict(C.V6_ROM_EXCEED, {"R-S1": ((300,), 1)}):   # an accepted speed the image does not need
      self.refuse6("7.20d", "R-S1")

  def test_v6_06_cal_above_2208(self):
    import copy
    C = self.C()
    row = copy.deepcopy(C.V6_CALS["R-S1"])
    row["cal6"]["ceil6"][0] = 2209
    with mock.patch.dict(C.V6_CALS, {"R-S1": row}):
      self.refuse6("5.2", "R-S1", contains="ceil6[0] 2209")

  def test_v6_07_k_image_table_changed(self):
    def via_put(b):
      b.put("ROM table (application)", V6R.APP_VALS, V6R.rom_bytes(tuple(b.C.ROM_R_VALS)), None)
    self.refuse6("put", "K-S0", via_put, contains="variant K")
    shutil.rmtree(self.build_out, ignore_errors=True)

    # a byte changed after the write: no site owns it, so 7.3 (attribution) refuses first; 7.6 (protected ranges) and
    # 7.10 (K: 0xC000-0x1FFFF stock) would refuse it too, and are asserted directly below
    def direct(b):
      b.img[V6R.APP_VALS + 1] ^= 0x01
      self.reseal(b)
      self.assertEqual(V6R.check_710(b.stock, bytes(b.img), "K")[0][2], "PASS")      # application table: not 7.10's
      bad = [lo for lo, hi, _ in b.protected if lo <= V6R.APP_VALS + 1 < hi]
      self.assertTrue(bad, "the K application table values are not protected")
    self.refuse6(("7.3", "7.6"), "K-S0", direct)
    shutil.rmtree(self.build_out, ignore_errors=True)

    def monitor(b):
      b.img[V6R.MON_VALS + 1] ^= 0x01
      self.reseal(b)
      self.assertEqual(V6R.check_710(b.stock, bytes(b.img), "K")[0][2], "FAIL")
    self.refuse6(("7.3", "7.6", "7.10"), "K-S0", monitor)

  def test_v6_08_wrong_cal6_sum(self):
    C = self.C()
    real = C.serialise_cal6

    def bad(c6=None):
      b = bytearray(real(c6))
      b[11] ^= 0x01                            # the sum halfword (low half of word 2)
      return bytes(b)
    with mock.patch.object(C, "serialise_cal6", bad):
      self.refuse6("5.13", "R-S1", contains="halfword sum")

  def test_v6_09_rl6_rules(self):
    import copy
    C = self.C()
    raw = lambda c6=None: C.cal6_bytes(C.cal6_words(C.cal6_values() if c6 is None else c6))   # noqa: E731  no validation
    for why, k, v in (("rl6 above MON6", 0, C.MON6[0] + 1), ("rl6 rising", 1, 9000)):      # 9000: under MON6[1], over rl6[0]
      row = copy.deepcopy(C.V6_CALS["R-S1"])
      row["cal6"]["rl6"][k] = v
      with self.subTest(why + ", consts refuses"):
        shutil.rmtree(self.build_out, ignore_errors=True)
        with mock.patch.dict(C.V6_CALS, {"R-S1": row}):
          self.refuse6("5.2", "R-S1", contains="rl6")
      with self.subTest(why + ", the builder's own rules refuse"):
        shutil.rmtree(self.build_out, ignore_errors=True)
        with mock.patch.dict(C.V6_CALS, {"R-S1": row}), mock.patch.object(C, "serialise_cal6", raw), \
             mock.patch.object(C, "cal6_check", lambda blob: None):
          self.refuse6("5.13", "R-S1", contains="rl6")

  def test_v6_10_variant_and_k_rules(self):
    import copy
    C = self.C()
    row = copy.deepcopy(C.V6_CALS["R-S1"])
    row["rom_variant"] = 0                     # the row says K, its cal6 says R
    with mock.patch.dict(C.V6_CALS, {"R-S1": row}):
      self.refuse6("5.12", "R-S1")
    shutil.rmtree(self.build_out, ignore_errors=True)
    row = copy.deepcopy(C.V6_CALS["K-S0"])
    row["cal6"]["raise_mask"] = C.QUAL_SETS    # a K image that raises
    with mock.patch.dict(C.V6_CALS, {"K-S0": row}):
      self.refuse6("5.13", "K-S0", contains="K rule False")

  def test_v6_11_unknown_image(self):
    self.refuse6("5.1", "cal_target_r9g")

  def test_v6_12_three_regions_never_two(self):
    # a V6 cave under a V5.3 spec (no --v6): refused at its region-3 sections, never built as two regions. In a process of
    # its own: cave_regions takes region 2's place from the environment when it is imported
    import subprocess
    _v6_off()
    V6._prep.clear()
    a = self.v6argv("R-S1")
    a.remove("--v6")
    a[a.index("--cal") + 1] = "cal_target_r9g"
    r = subprocess.run([sys.executable, "-I", os.path.join(HERE, "build_m1.py")] + a, capture_output=True, text=True,
                       env={k: v for k, v in os.environ.items() if k not in ("V6", "V6_COND")})
    self.assertIn("REFUSED: 4.3 ", r.stderr)
    self.assertEqual((r.returncode, images_in(self.build_out)), (2, []))
    # a V6 build that has lost region 3 (file and row): refused for the missing region 3
    d = os.path.join(self.out, "two")
    shutil.copytree(V6_CAVE, d)
    os.remove(os.path.join(d, "cave3.bin"))
    p = os.path.join(d, "regions.json")
    rj = json.load(open(p))
    rj["regions"] = rj["regions"][:2]
    json.dump(rj, open(p, "w"))
    self.refuse("4.40", self.v6argv("R-S1", cave=d))
    # a V6 spec with a two-region (V5.3) cave: it has no tail either, so 4.3 refuses it before 4.40 is asked
    shutil.rmtree(self.build_out, ignore_errors=True)
    msg = self.refuse("4.3", self.v6argv("R-S1", cave=CAVE)) if os.path.isfile(os.path.join(CAVE, "cave2.bin")) and \
        not os.path.isfile(os.path.join(CAVE, "cave3.bin")) else None
    _v6_off()
    V6._prep.clear()
    if msg is None:
      self.skipTest("WP7_CAVE_DIR is not a two-region cave")

  def test_v6_13_protected_split(self):
    self.assertIs(B.protected_for(None), B.PROTECTED)
    CR, org = B.CR, B.CR.R3_ORGS[0]
    k, r = B.protected_for("K", org), B.protected_for("R", org)
    spans = lambda pl: {(lo, hi) for lo, hi, _ in pl}   # noqa: E731
    self.assertTrue({(0x5665A, 0x5666C), (0x5666C, 0x5667E), (0x1D11A, 0x1D12C), (0x1D12C, 0x1D13E)} <= spans(k))
    # the raised table has its own axis: R protects neither span of it here (7.10, 7.17, 7.20a and 7.20c hold every byte)
    for q in (k, r):
      self.assertTrue({(0x5749E, org), (CR.CAL6_ADDR + CR.CAL6_LENGTH, 0x57C00)} <= spans(q))
    self.assertEqual(spans(k) - spans(r), {(0x5665A, 0x5666C), (0x5666C, 0x5667E), (0x1D11A, 0x1D12C), (0x1D12C, 0x1D13E)})
    self.assertFalse(spans(r) - spans(k))
    self.assertFalse({(0x5666C, 0x5667E), (0x1D12C, 0x1D13E), (0x5665A, 0x5667E), (0x1D11A, 0x1D13E)} & spans(r))
    # R may change exactly D01's ranges in block B, K nothing
    for lo, hi, _ in r:
      self.assertFalse(lo < 0x1D13E and 0x1D12C < hi)

  # ---- V6: the pinned per-variant list of changed stock bytes (v6_rom.STOCK_CHANGED_BY_VARIANT) ------
  @staticmethod
  def set_site_bytes(b, name, addr):
    """After a planted image edit inside a builder site: the site record's written bytes follow the image (the builder
    wrote them), so the site-level checks see the same bytes as the image-level ones."""
    for k, s in enumerate(b.sites):
      if s[0] == name:
        nm, a, n, old, _ = s
        assert a <= addr < a + n
        b.sites[k] = (nm, a, n, old, bytes(b.img[a:a + n]))

  def row717v(self, b):
    import region_checks as RC
    return V6R.check_717v(b.stock, bytes(b.img), b.variant, RC.cave_windows(b.C), b.C, b.sites)[0]

  def isolate(self, b, cid):
    """Make every check except `cid` record its FAIL and go on, so a later check can be shown to refuse on its own."""
    real = b.fail

    def fail(c, name, detail):
      if c == cid:
        real(c, name, detail)
      b.checks.append((c, name, "FAIL", detail))
    b.fail = fail

  def test_v6_14_pinned_list_shape(self):
    self.assertEqual(V6R.changed_runs(None), [])
    self.assertEqual(V6R.changed_runs("K"), [])
    # the axis' low bytes but the last, and the value bytes that are not stock's, in both copies; the CRC-B word
    own = [(o, 1) for o in range(1, 17, 2)] + [(18, 12), (31, 1)]
    self.assertEqual(V6R.changed_runs("R"), [(t + o, n) for t in (0x5665A, 0x1D11A) for o, n in own] + [(0x1FFE4, 4)])
    self.assertEqual(V6R.changed_runs("R", "D"), V6R.changed_runs("R") + [(0x37F17, 1)])
    self.assertEqual(V6R.changed_runs("K", "D"), [(0x37F17, 1)])
    with self.assertRaises(ValueError):
      V6R.changed_runs("R", "E")
    self.assertEqual(V6R.derived_rom_set(V6R.ROM_R_AXIS, V6R.ROM_R, V6R.STOCK_AXIS, V6R.STOCK_VALS) | set(range(0x1FFE4, 0x1FFE8)), V6R.changed_set("R"))
    with self.assertRaises(ValueError):
      V6R.changed_runs("X")
    C = self.C()
    self.assertEqual(V6R.derived_rom_set(C.ROM_R_AXIS, C.ROM_R_VALS, C.STOCK_LIM_AXIS, C.STOCK_LIM_VALS) | set(range(0x1FFE4, 0x1FFE8)), V6R.changed_set("R"))
    self.assertFalse(V6R.changed_set("R") & V6R.consts_changed_set(C))
    b = self.build("R-S0")
    b.variant = "R"
    self.assertEqual(B.Build.extra_changed(b), V6R.changed_runs("R"))     # the builder takes the one definition

  def test_v6_15_r_extra_changed_byte_outside_the_list(self):
    # the application table's last knot (raw 240, stock 862 in D03's and D09's tables): inside D01's span, outside the
    # pinned list.
    # Before, 7.17 accepted it (the derived 18-byte span); 7.20a/c refused it later.
    def f(b):
      b.img[V6R.APP_VALS + 17] ^= 0x01
      self.set_site_bytes(b, "ROM table (application)", V6R.APP_VALS + 17)
      self.reseal(b)
      self.assertEqual(self.row717v(b)[2], "FAIL")
      self.assertIn("changed outside the list ['0x5667d']", self.row717v(b)[3])
    self.both("7.17", "R-S1", f)
    shutil.rmtree(self.build_out, ignore_errors=True)
    # an unpinned knot in both copies through the ruled table (legal: knot raw 220 at 863, stock 862 <= 863 <= 914, never
    # rising): 7.10 refuses first (block B's changed bytes are exactly the pinned ones), and 7.17's row refuses it as well.
    # V6 D09: was the last knot (raw 240) + 1, "legal: stock <= 863 <= 1025", which now rises above D09's 862 at raw 200
    C = self.C()
    vals = tuple(V6R.ROM_R[:7]) + (863, V6R.ROM_R[8])
    seen = {}

    def g(b):
      seen["row"] = self.row717v(b)
      self.assertEqual(V6R.check_710(b.stock, bytes(b.img), "R")[0][2], "FAIL")
    with mock.patch.object(C, "ROM_R_VALS", vals):
      msg = self.refuse6("7.10", "R-S1", g)
    self.assertIn("changed but not pinned ['0x1d13b']", msg)
    self.assertEqual(seen["row"][2], "FAIL")
    self.assertIn("0x5667b", seen["row"][3])

  def test_v6_16_r_listed_byte_left_stock(self):
    def f(b):                              # application table, knot raw 20 low byte: back to stock
      b.img[V6R.APP_VALS + 1] = b.stock[V6R.APP_VALS + 1]
      self.set_site_bytes(b, "ROM table (application)", V6R.APP_VALS + 1)
      self.reseal(b)
    msg = self.both("7.17", "R-S1", f)
    self.assertIn("pinned but left stock ['0x5666d']", msg)
    shutil.rmtree(self.build_out, ignore_errors=True)

    def g(b):                              # the monitor copy's byte: block B, so 7.10 (now exact) refuses first
      b.img[V6R.MON_VALS + 1] = b.stock[V6R.MON_VALS + 1]
      self.set_site_bytes(b, "ROM table (monitor)", V6R.MON_VALS + 1)
      self.reseal(b)
      self.assertEqual(self.row717v(b)[2], "FAIL")
    msg = self.refuse6("7.10", "R-S1", g)
    self.assertIn("pinned but left stock ['0x1d12d']", msg)

  def test_v6_17_k_image_with_an_r_byte_changed(self):
    # each R byte on a K image: the builder refuses at its first check (7.3: no K site owns it; the K tables are protected
    # (7.6) and block B is stock (7.10)); 7.17's row refuses it too, and with every other check isolated the build still
    # stops at 7.17 with no image written
    for addr in (V6R.APP_VALS, V6R.MON_VALS + 15, B.CRC_B[2] + 2):
      with self.subTest(hex(addr)):
        def f(b, addr=addr):
          b.img[addr] ^= 0x01
          if not B.CRC_B[2] <= addr < B.CRC_B[2] + 4:
            self.reseal(b)
          row = self.row717v(b)
          self.assertEqual(row[2], "FAIL")
          self.assertIn("changed outside the list [", row[3])
          self.assertIn(f"'{addr:#x}'", row[3])
        shutil.rmtree(self.build_out, ignore_errors=True)
        self.refuse6(("7.3", "7.6", "7.9", "7.10"), "K-S0", f)
        shutil.rmtree(self.build_out, ignore_errors=True)

        def g(b, addr=addr):
          f(b)
          self.isolate(b, "7.17")
        msg = self.refuse6("7.17", "K-S0", g)
        self.assertIn(f"{addr:#x}", msg)

  def test_v6_18_list_and_ruled_table_disagree(self):
    # a ruled table that changes the last knot as well (D03 changed) while the pin still says knots raw 20..200: refused at
    # 7.17 even with 7.10 isolated, until the pin is updated
    C = self.C()
    vals = tuple(C.ROM_R_VALS[:-1]) + (C.ROM_R_VALS[-1] + 1,)

    def f(b):
      row = self.row717v(b)
      self.assertEqual(row[2], "FAIL")
      self.assertIn("consts.ROM_R_VALS over STOCK_LIM_VALS changes ['0x1d13d', '0x5667d'] unlike the pin", row[3])
      self.isolate(b, "7.17")
    with mock.patch.object(C, "ROM_R_VALS", vals):
      self.refuse6("7.17", "R-S1", f)

  def test_v6_19_superseded_tables(self):
    # D03's and D09's tables on stock's axis, as the spec held them once: legal then, no ruled table now. The exact 7.10 refuses
    # the plain build; 7.17, 7.20a (the axis) and 7.20c (the values) refuse it each on their own
    C = self.C()
    for t in (V6R.ROM_R_D03, V6R.ROM_R_D09):
      for cid in ("7.10", "7.17", "7.20a", "7.20c"):
        with self.subTest(table=t, cid=cid):
          shutil.rmtree(self.build_out, ignore_errors=True)
          with mock.patch.object(C, "ROM_R_VALS", t), mock.patch.object(C, "ROM_R_AXIS", tuple(C.STOCK_LIM_AXIS)):
            msg = self.refuse6(cid, "R-S1", None if cid == "7.10" else (lambda b, cid=cid: self.isolate(b, cid)))
          if cid == "7.10":
            self.assertIn("pinned but left stock ['0x1d11b'", msg)
          elif cid == "7.20c":
            self.assertIn(f"pin {list(V6R.ROM_R)}", msg)


if __name__ == "__main__":
  unittest.main()
