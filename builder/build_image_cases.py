#!/usr/bin/env python3
"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

WP7 part C: negative controls for build_image.py, plus one positive build and the determinism check.

  python3 -I test_build_m1.py [-v]        (env WP7_CAVE_DIR overrides the cave snapshot; default ../firmware/out/cave)
  pytest -n 10 test_build_m1.py           (EPS_SPEC_DIR = spec30)

Every negative control asserts the exact check id that refuses, and that no image file was written. Mutated stock
images and caves live under out/tests/ (git-ignored). A mutated stock image is a different image, so those tests pin
build_image.STOCK_SHA256 to its hash for the duration of the test: that isolates the later check under test from 1.2.
"""
import contextlib
import json
import os
import re
import shutil
import struct
import sys
import unittest
from unittest import mock

sys.dont_write_bytecode = True                             # no __pycache__ in the read-only spec/firmware/emulator dirs
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import build_image as B  # noqa: E402

CAVE = os.environ.get("WP7_CAVE_DIR", os.path.join(os.path.dirname(HERE), "firmware", "out", "cave"))   # firmware/build.sh
SPEC = os.path.abspath(os.environ.get("EPS_SPEC_DIR") or os.path.join(B.EA, "spec"))
TMP = os.path.join(HERE, "out", "tests")
CAL = "cal_first_drive"
# revision 2.8 (proof/criteria_28.md): the only calibration confirmed for the 2.8 block is cal_target_r9b; the 2.5 / 2.6
# calibrations these tests use fail the 2.8 car rules (fields they never pinned), so under a 2.8 spec the tests that need
# a confirmed calibration use r9b. Every other spec runs exactly the tests as before.
_CT = open(os.path.join(SPEC, "consts.py")).read()
R28 = (re.search(r"^BUILD_ID = 0x1[012345]\b", _CT, re.M) is not None and re.search(r"^CAL_VERSION = 12\b", _CT, re.M) is not None
       and re.search(r"^R_TRACK_FAULT = 15\b", _CT, re.M) is not None)
R33 = re.search(r"^REV33 = True", _CT, re.M) is not None
CONF = "cal_target_r9g" if R33 else "cal_target_r9b" if R28 else "cal_fd_r5"      # a confirmed calibration of this spec
# a car build runs every check, so a for-car refusal is reached only with the optional inputs (README "Inputs"); without
# them those tests, and the all-PASS check of the positive build, are skipped
FULL_INPUTS = bool(B.DEF_LISTING and B.DEF_FIXCHK and B.DEF_CAPSTONE)
needs_full = unittest.skipUnless(FULL_INPUTS, "needs EPS_LISTING, EPS_FIX_CHECKSUMS and EPS_CAPSTONE_PY")


def quiet(*_a, **_k):
  pass


def mods():
  """(consts, cal_sources, reference_model) of SPEC, loaded the way the builder loads them."""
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


R2_AT = 0x5B200        # region 2's first byte; test_build_image.py sets V6's


def r2_text_end():
  s = B.S.read_elf(open(os.path.join(CAVE, "cave2.elf"), "rb").read())["sections"]
  return next(x[0] + x[1] for x in s.values() if x[0] == R2_AT)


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
    self.pins = {}

  def argv(self, *extra, stock=None, cave=CAVE, cal=CAL, mode="--test", spec=SPEC):
    a = ["--cave-dir", cave, "--cal", cal, mode, "--out", self.build_out, "--spec", spec]
    if stock:
      a += ["--stock", stock]
    return a + list(extra)

  def two_region_variant(self, d, patches):
    """3.3: the rest of the two-region build beside the patched cave.bin / cave.elf: region 2 unchanged, region 1's own
    link (cave_r1.elf), its image (cave_v52.bin) and its V5.2 reference (cave_v52ref.bin) patched at the same bytes,
    regions.json and cave.sha256 rewritten, the two region-1 pins taken from the patched files: 4.30-4.35 pass and the
    later check is the one under test (the un-repinned tamper is test_33_tampered_region1_is_refused_by_its_pin)."""
    for f in os.listdir(CAVE):
      if not os.path.exists(os.path.join(d, f)) and os.path.isfile(os.path.join(CAVE, f)):
        shutil.copyfile(os.path.join(CAVE, f), os.path.join(d, f))
    r1 = bytearray(open(os.path.join(CAVE, "cave_r1.elf"), "rb").read())
    secs = B.S.read_elf(bytes(r1))["sections"]
    for addr, nb in patches:
      for name in (".text", ".rodata"):
        sa, sz, off = secs[name][:3]
        if sa <= addr < sa + sz:
          r1[off + addr - sa:off + addr - sa + len(nb)] = nb
    open(os.path.join(d, "cave_r1.elf"), "wb").write(r1)
    img = {}
    for f in ("cave_v52.bin", "cave_v52ref.bin"):
      b = bytearray(open(os.path.join(CAVE, f), "rb").read())
      for addr, nb in patches:
        b[addr - 0x4BB00:addr - 0x4BB00 + len(nb)] = nb
      open(os.path.join(d, f), "wb").write(b)
      if f == "cave_v52.bin" and hasattr(B, "R1_BAND_AT"):          # V6: 4.34 takes the pin with V5.2's band word put back
        b[B.R1_BAND_AT - 0x4BB00:B.R1_BAND_AT - 0x4BB00 + 4] = B.R1_BAND_V52.to_bytes(4, "big")
      img[f] = B.sha(bytes(b))
    self.pins.update(R1_V52TK_SHA256=img["cave_v52.bin"], R1_V52_SHA256=img["cave_v52ref.bin"])
    rj = json.load(open(os.path.join(d, "regions.json")))
    rj["regions"][0]["sha256"] = B.sha(open(os.path.join(d, "cave.bin"), "rb").read())
    json.dump(rj, open(os.path.join(d, "regions.json"), "w"), indent=1)
    names = [ln.split()[1] for ln in open(os.path.join(CAVE, "cave.sha256")) if len(ln.split()) == 2]
    open(os.path.join(d, "cave.sha256"), "w").write("".join(
      f"{B.sha(open(os.path.join(d, n), 'rb').read())}  {n}\n" for n in names if os.path.isfile(os.path.join(d, n))))

  def refuse(self, cid, argv, contains=None):
    """Run the builder; it must raise BuildError naming check `cid` and write no image."""
    with (mock.patch.multiple(B, **self.pins) if self.pins else contextlib.nullcontext()), self.assertRaises(B.BuildError) as cm:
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
    if R33:
      self.two_region_variant(d, patches)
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
    bid = C.BUILD_ID_R1 if R33 else C.BUILD_ID
    cands = [a for a in sorted(r["insns"]) if lo <= a < hi and blob[a - 0x4BB00] >> 4 == 0xE
             and blob[a + 1 - 0x4BB00] == bid]
    hit = None
    for a in cands:
      b2 = bytearray(blob)
      b2[a + 1 - 0x4BB00] = bid + 1
      r2 = B.S.decode_cave(bytes(b2), 0x4BB00, 0x4BB00 + elf["sections"][".text"][1], fs, fixed={13: B.RAM_BLOCK[0]})
      if B.S.const_byte_stores(bytes(b2), 0x4BB00, r2, lo, hi, ea) == [bid + 1]:
        hit = a
        break
    self.assertIsNotNone(hit, "no BUILD_ID store found to mutate")
    d = self.cave_variant([(hit + 1, bytes([bid + 1]))])
    self.refuse("4.16", self.argv(cave=d), f"region 1 [{bid + 1}]" if R33 else f"binary [{bid + 1}]")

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
    nm = CONF if R28 else "cal_target_r8p"   # 2.8: the same test on the 2.8 confirmed calibration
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
        if R33:   # 3.3: region 1 ends at CAL_ADDR in consts.CAVE_REGIONS (3.11): moved with it, so 4.7 is reached
          regs = C.CAVE_REGIONS
          C.CAVE_REGIONS = ((regs[0][0], C.CAL_ADDR),) + tuple(regs[1:])
        self.refuse("4.7", self.argv(), f"{0x4F100 + C.CAL_LENGTH:#x}")
        C.CAL_ADDR = orig - 4
        if R33:
          C.CAVE_REGIONS = ((regs[0][0], C.CAL_ADDR),) + tuple(regs[1:])
        self.refuse("4.21", self.argv(), "CAL_ADDR")
        return
      C.CAL_ADDR = 0x4F000                         # the 2.1/2.2 address: the block would run past 0x50000
      self.refuse("4.7", self.argv(), f"{0x4F000 + C.CAL_LENGTH:#x}")
      C.CAL_ADDR = orig + 0x100                    # an address that fits (after the cave, before 0x50000) but is
      self.refuse("4.21", self.argv(), "CAL_ADDR")  # not the cave's CAL_ADDR (below CAL_ADDR overlaps a 12288+ B cave)
    finally:
      C.CAL_ADDR = orig
      if R33:
        C.CAVE_REGIONS = regs

  def region2_variant(self, patches):
    """A copy of the cave build with region-2 bytes patched the same way in cave2.bin, cave2.elf and the combined
    cave.elf, regions.json and cave.sha256 rewritten: 4.1, 4.30-4.33 pass and the rule under test is the one that refuses."""
    d = self.cave_variant([])
    b2 = bytearray(open(os.path.join(CAVE, "cave2.bin"), "rb").read())
    for addr, nb in patches:
      b2[addr - R2_AT:addr - R2_AT + len(nb)] = nb
    open(os.path.join(d, "cave2.bin"), "wb").write(b2)
    for f in ("cave2.elf", "cave.elf"):
      e = bytearray(open(os.path.join(CAVE, f), "rb").read())
      done = 0
      for sa, sz, off, typ, flags in (x[:5] for x in B.S.read_elf(bytes(e))["sections"].values()):
        for addr, nb in patches:
          if flags & 2 and sa <= addr < sa + sz:
            e[off + addr - sa:off + addr - sa + len(nb)] = nb
            done += 1
      self.assertEqual(done, len(patches), f)
      open(os.path.join(d, f), "wb").write(e)
    rj = json.load(open(os.path.join(d, "regions.json")))
    rj["regions"][1]["sha256"] = B.sha(bytes(b2))
    json.dump(rj, open(os.path.join(d, "regions.json"), "w"), indent=1)
    names = [ln.split()[1] for ln in open(os.path.join(CAVE, "cave.sha256")) if len(ln.split()) == 2]
    open(os.path.join(d, "cave.sha256"), "w").write("".join(
      f"{B.sha(open(os.path.join(d, n), 'rb').read())}  {n}\n" for n in names if os.path.isfile(os.path.join(d, n))))
    return d

  def region2_decode(self):
    C = mods()[0]
    b2 = open(os.path.join(CAVE, "cave2.bin"), "rb").read()
    elf = B.S.read_elf(open(os.path.join(CAVE, "cave2.elf"), "rb").read())
    c0, sz = R2_AT, r2_text_end() - R2_AT
    fs = sorted(v for v in elf["symbols"].values() if c0 <= v < c0 + sz)
    return C, b2, elf["symbols"], fs, B.S.decode_cave(b2, c0, c0 + sz, fs, fixed={13: C.STATE_BASE})

  def test_33b_region2_build_id_differs(self):
    """4.16's region-2 form: the mov #BUILD_ID in _frame_slow_v53 changed to BUILD_ID + 1."""
    C, b2, syms, fs, r = self.region2_decode()
    lo = syms["_frame_slow_v53"]
    hi = min(v for v in fs if v > lo)
    ea = C.STATE_BASE + C.STATE_FIELDS["tx_slow"][0] + 4
    hit = None
    for a in (a for a in sorted(r["insns"]) if lo <= a < hi and b2[a - R2_AT] >> 4 == 0xE and b2[a + 1 - R2_AT] == C.BUILD_ID):
      m = bytearray(b2)
      m[a + 1 - R2_AT] = C.BUILD_ID + 1
      q = B.S.decode_cave(bytes(m), R2_AT, r2_text_end(), fs, fixed={13: C.STATE_BASE})
      if B.S.const_byte_stores(bytes(m), R2_AT, q, lo, hi, ea) == [C.BUILD_ID + 1]:
        hit = a
        break
    self.assertIsNotNone(hit, "no region-2 BUILD_ID store found to mutate")
    self.refuse("4.16", self.argv(cave=self.region2_variant([(hit + 1, bytes([C.BUILD_ID + 1]))])), f"region 2 [{C.BUILD_ID + 1}]")

  def test_33c_region2_forbidden_instruction(self):
    """4.9 on region-2 code: ldc r0,sr over a nop."""
    C, b2, syms, fs, r = self.region2_decode()
    a = next(a for a in sorted(r["insns"]) if b2[a - R2_AT:a - R2_AT + 2] == b"\x00\x09")
    self.refuse("4.9", self.argv(cave=self.region2_variant([(a, bytes.fromhex("400e"))])))

  def test_33d_region2_forbidden_address(self):
    """4.10a on region-2 code: the first movi20 in _stage_v53 that loads an allowed stock read made to load 0xFFF80100."""
    C, b2, syms, fs, r = self.region2_decode()
    lo = syms["_stage_v53"]
    hi = min(v for v in fs if v > lo)
    reads = {x for x, k in C.V53_READS}
    self.assertNotIn(0xFFF80100, reads)
    a = next(a_ for a_, k_, v_ in r["consts"] if k_ == "movi20" and lo <= a_ < hi and v_ in reads and v_ >> 16 == 0xFFF8
             and b2[a_ - R2_AT + 1] >> 4 == 8)
    self.refuse("4.10a", self.argv(cave=self.region2_variant([(a + 2, struct.pack(">H", 0x0100))])), "0xfff80100")

  def test_33_tampered_region1_is_refused_by_its_pin(self):
    """The same tampered cave without the re-pin: the builder's region-1 pin refuses it before any later check."""
    d = self.cave_variant([(0x4BB00 + next(i for i in range(0x20, 0x200, 2) if open(os.path.join(CAVE, "cave.bin"), "rb").read()[i:i + 2] == b"\x00\x09"), bytes.fromhex("400e"))])
    self.pins = {}
    self.refuse("4.34", self.argv(cave=d))

  def test_15_spec_folder_not_revision_25(self):
    for other in ("spec", "spec22", "spec23", "spec24"):
      p = os.path.join(B.EA, other)
      # spec22 here holds only the two files the provenance tests read; a partial folder is refused before 0.1
      if os.path.isfile(os.path.join(p, "reference_model.py")):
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
      if R33:
        sites |= {"cave code 2", "cave rodata 2", "calibration 53"}   # revision 3.3: region 2 and the cal53 block
      C = mods()[0]
      self.assertEqual(img[C.TX_ID_SITE:C.TX_ID_SITE + 2], C.TX_ID_PATCH)
    self.assertEqual(sorted({r_["site"] for r_ in dj["changed_runs"]}), sorted(sites))


if __name__ == "__main__":
  unittest.main()
