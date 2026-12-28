"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Steps 1 and 2: load the spec, check that the input is the stock image, and check the original bytes of every place the
builder changes or relies on.
"""
import os
import struct
import sys

import limit_tables as LT
import sh2a_scan as S
from check_log import BuildError, sha
from seals import CRC_A, CRC_B, KEY, KEY_HI, KEY_LO, SUM, crc_residue_ok, crc_word, sum16
from stock_image import (CAVE_FLASH_END, CAVE_GAP_LO, CR, HOOK_INSN, HOOK_INSN_BYTES, HOOK_LIT, INIT_BYTE, LKAS_OUTPUT,
                         RAM_BLOCK, SEED_INSN_BYTES, SIZE, STOCK_SHA256, SWID_AT, SWID_NEW, SWID_OLD, TXID_LIT,
                         TXID_READER, TXID_TABLE, f188_string)

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SPEC_FILES = ("consts.py", "reference_model.py", "engage_seed.py", "confirmed_cals.py")
OPTIONAL_SPEC_FILES = ("calibration.py",)
SPEC_NAMES = ("SEED_HOOK_LITERAL", "SEED_HOOK_STOCK", "SEED_CALL_SITE", "SEED_BASE", "SEED_SIZE", "DEB_CTR",
              "ALLOWED_SEED_STOCK_WRITES", "STOCK_BYTES_CHANGED", "PINNED_STOCK_WORDS", "DEB_LIMIT", "DEB_LIMIT_ROM",
              "TX_ID_SITE", "V6_CALS", "v6_cal", "v6_blobs", "serialise_cal", "serialise_cal53", "serialise_cal6")


def pc_literal(img, at):
  """The address `mov.l @(disp,pc),Rn` at `at` loads from."""
  return (at & ~3) + 4 + 4 * (S.u16(img, at) & 0xFF)


def not_erased(img, lo, hi):
  return [i for i in range(lo, hi) if img[i] != 0xFF]


class InputsAndSites:
  # ---- the spec ----------------------------------------------------------------------------------------------------
  def load_spec(self):
    """Import the spec folder's modules. The build is refused (0.1 to 0.3) if a file or name is missing, if the spec and
    firmware/cave_regions.py place a region differently, or if the raised torque table is not the one pinned here."""
    spec = os.path.abspath(self.a.spec)
    for f in SPEC_FILES:
      if not os.path.isfile(os.path.join(spec, f)):
        raise BuildError(f"0.1 spec folder {spec} lacks {f}")
    # A process may have imported another spec folder before (the tests do): make sure exactly this one is used.
    for mod in [os.path.splitext(f)[0] for f in SPEC_FILES + OPTIONAL_SPEC_FILES]:
      m = sys.modules.get(mod)
      if m is not None and os.path.dirname(os.path.abspath(m.__file__)) != spec:
        old = os.path.dirname(os.path.abspath(m.__file__))
        sys.path[:] = [p for p in sys.path if os.path.abspath(p) != old]
        del sys.modules[mod]
    if spec in sys.path:
      sys.path.remove(spec)
    sys.path.insert(0, spec)
    os.environ["EPS_SPEC_DIR"] = spec          # the firmware's check scripts find the spec with it
    import consts as C
    import reference_model as A
    import engage_seed as ES
    import confirmed_cals as CC
    for m in (C, A, ES, CC):
      if os.path.dirname(os.path.abspath(m.__file__)) != spec:
        raise BuildError(f"{m.__name__} imported from {m.__file__}, not from {spec}")
    missing = [k for k in SPEC_NAMES if not hasattr(C, k)]
    if missing:
      raise BuildError(f"0.1 spec: {spec}/consts.py lacks {missing}")
    try:
      region2, self.region3 = CR.layout(C), CR.layout6(C)
    except CR.CaveRegionError as e:
      raise BuildError(f"0.2 spec: its region names differ from firmware/cave_regions.py: {e}")
    if region2 is None or self.region3 is None:
      raise BuildError("0.2 spec: it does not declare regions 2 and 3")
    why = LT.row_set_refusal(C)
    if why:
      raise BuildError(f"0.3 spec: raised torque table: {why}")
    self.C, self.A, self.ES, self.CC = C, A, ES, CC
    self.CS = None                             # still read by emulator/boot_check.py
    self.r3_org = self.region3["R3_ORG"]
    self.variant = self.protected = None       # step 5 sets both: they depend on the calibration
    self.spec_dir = spec
    self.spec_label = os.path.relpath(spec, ROOT) if spec.startswith(ROOT + os.sep) else spec
    present = SPEC_FILES + tuple(f for f in OPTIONAL_SPEC_FILES if os.path.isfile(os.path.join(spec, f)))
    self.spec_files = {f: sha(open(os.path.join(spec, f), "rb").read()) for f in present}
    self.consts_sha = self.spec_files["consts.py"]
    self.log(f"spec {self.spec_label}, consts.py sha256 {self.consts_sha}")
    self.log(f"  main calibration {C.CAL_ADDR:#x} (version {C.CAL_VERSION}, {C.CAL_LENGTH} bytes), "
             f"build id {C.BUILD_ID:#04x}, "
             f"layout {C.LAYOUT_VERSION}")
    self.log(f"  region 2 {CR.R2_ORG:#x}..<{CR.R2_END:#x}, enable block {CR.CAL53_ADDR:#x}+{CR.CAL53_LENGTH}; region 3 "
             f"{self.r3_org:#x}..<{CR.R3_END:#x}, torque block {CR.CAL6_ADDR:#x}+{CR.CAL6_LENGTH}")

  # ---- step 1 ------------------------------------------------------------------------------------------------------
  def step1_stock(self):
    self.log("step 1: stock image")
    raw = open(self.a.stock, "rb").read()
    self.need(len(raw) == SIZE, "1.1", "stock image size", f"{len(raw):#x} bytes, want {SIZE:#x}", f"{SIZE:#x} bytes")
    h = sha(raw)
    self.need(h == STOCK_SHA256, "1.2", "stock image sha256", f"{h} != {STOCK_SHA256}", h)
    self.stock, self.stock_sha = raw, h

  # ---- step 2 ------------------------------------------------------------------------------------------------------
  def step2_sites(self):
    self.log("step 2: original bytes at every site")
    self.check_site_constants()
    self.check_hook_bytes()
    self.check_stock_seals()
    self.check_engage_hook()
    self.check_transmit_table()
    self.check_free_flash()
    self.check_stock_tables()
    self.check_spec_stock_bytes()

  def check_site_constants(self):
    """2.0, 2.0b: the builder and the spec name the same places."""
    C = self.C
    pairs = {"HOOK_LITERAL": (HOOK_LIT, C.HOOK_LITERAL), "LKAS_OUTPUT": (LKAS_OUTPUT, C.LKAS_OUTPUT),
             "SWID_PATCH_ADDR": (SWID_AT, C.SWID_PATCH_ADDR), "SWID_STOCK_BYTE": (SWID_OLD, C.SWID_STOCK_BYTE),
             "SWID_PATCH_BYTE": (SWID_NEW, C.SWID_PATCH_BYTE), "CAVE_START": (CR.R1_ORG, C.CAVE_START),
             "CAVE_END + 1": (CAVE_FLASH_END, C.CAVE_END + 1)}
    bad = {k: (hex(a), hex(b)) for k, (a, b) in pairs.items() if a != b}
    self.need(not bad, "2.0", "the builder's addresses equal the spec's", f"{bad}",
              f"main hook {C.HOOK_LITERAL:#x} -> {C.LKAS_OUTPUT:#x}, engage hook {C.SEED_HOOK_LITERAL:#x} -> "
              f"{C.SEED_HOOK_STOCK:#x}, software ID {C.SWID_PATCH_ADDR:#x}")
    blocks = ((C.STATE_BASE, C.STATE_BASE + C.STATE_SIZE), (C.SEED_BASE, C.SEED_BASE + C.SEED_SIZE))
    inside = all(RAM_BLOCK[0] <= lo and hi <= RAM_BLOCK[1] for lo, hi in blocks)
    disjoint = blocks[0][1] <= blocks[1][0] or blocks[1][1] <= blocks[0][0]
    text = (f"main {blocks[0][0]:#x}-{blocks[0][1] - 1:#x}, engage {blocks[1][0]:#x}-{blocks[1][1] - 1:#x}, "
            f"window {RAM_BLOCK[0]:#x}-{RAM_BLOCK[1] - 1:#x}")
    self.need(inside and disjoint and RAM_BLOCK[0] == C.STATE_BASE, "2.0b",
              "the two RAM blocks are disjoint and inside our RAM window", text, text)

  def check_hook_bytes(self):
    """2.1 to 2.6: main hook, software ID byte, part number letter, erased cave flash."""
    st = self.stock
    self.need(S.u32(st, HOOK_LIT) == LKAS_OUTPUT, "2.1", "main hook literal 0x490CC is 0x0004A43A",
              f"{S.u32(st, HOOK_LIT):#010x}")
    self.need(st[HOOK_INSN:HOOK_INSN + 4] == HOOK_INSN_BYTES, "2.2", "main hook instructions at 0x49042 are mov.l, jsr",
              st[HOOK_INSN:HOOK_INSN + 4].hex())
    self.need(pc_literal(st, HOOK_INSN) == HOOK_LIT, "2.3", "the mov.l at 0x49042 loads 0x490CC",
              f"{pc_literal(st, HOOK_INSN):#x}")
    self.need(st[SWID_AT] == SWID_OLD and st[SWID_AT - 1] == 0xE2, "2.4",
              "software ID byte 0x37ED7 is the immediate of `mov #0x2d,r2`", st[SWID_AT - 1:SWID_AT + 1].hex())
    if self.a.letter != LT.LETTER_STOCK:
      at, pos = LT.LETTER_AT, LT.LETTER_POS
      self.need(st[at - 1:at + 1] == LT.LETTER_INSN and f188_string(st)[pos:pos + 1] == LT.LETTER_STOCK.encode(), "2.4b",
                f"part number letter byte {at:#x} is the immediate of `mov #0x43,r0`, the 'C' at position {pos} of F188",
                st[at - 1:at + 1].hex(), f"to become '{self.a.letter}'")
    self.need(st[INIT_BYTE] == 0x00, "2.5", "init-data byte 0x4BAB0 is 0x00", f"{st[INIT_BYTE]:#04x}")
    used = not_erased(st, CAVE_GAP_LO, CAVE_FLASH_END)
    self.need(not used, "2.6", "cave flash 0x4BAB1-0x4FFFF is erased (all 0xFF)",
              f"{len(used)} non-0xFF bytes from {used[0]:#x}" if used else "", f"{CAVE_FLASH_END - CAVE_GAP_LO} bytes")

  def check_stock_seals(self):
    """2.7 to 2.10: our checksum code gives the stock image's own checksums."""
    st = self.stock
    for blk, cid in ((CRC_A, "2.7"), (CRC_B, "2.8")):
      stored, computed = S.u32(st, blk[2]), crc_word(st, blk)
      self.need(stored == computed and crc_residue_ok(st, blk), cid,
                f"stock CRC-32 of {blk[0]:#x}-{blk[1] - 1:#x}, stored at {blk[2]:#x}, is what we compute",
                f"stored {stored:#010x} computed {computed:#010x}", f"{stored:#010x}")
    stored, computed = S.u16(st, SUM[2]), sum16(st)
    self.need(stored == computed, "2.9", "stock 16-bit sum of 0xC000-0x5FF7F, stored at 0x5FF80, is what we compute",
              f"stored {stored:#06x} computed {computed:#06x}", f"{stored:#06x}")
    key = (S.u16(st, KEY_LO), S.u16(st, KEY_HI))
    self.need(key == (KEY, 0xFFFF - KEY), "2.10", "validity key 0x4837 / 0xB7C8", str(key))

  def check_engage_hook(self):
    """2.11: 0x48B38 loads the literal into r11 and 0x48B3A calls it with jsr/n, which has no delay slot."""
    st, C = self.stock, self.C
    lit, load = C.SEED_HOOK_LITERAL, C.SEED_CALL_SITE - 2
    reg = (S.u16(st, load) >> 8) & 0xF
    self.need(S.u32(st, lit) == C.SEED_HOOK_STOCK and S.u16(st, load) >> 12 == 0xD and pc_literal(st, load) == lit
              and S.u16(st, C.SEED_CALL_SITE) == (0x404B | reg << 8) and st[load:load + 4] == SEED_INSN_BYTES, "2.11",
              f"engage hook: literal {lit:#x} is {C.SEED_HOOK_STOCK:#010x}, loaded at {load:#x}, "
              f"called at {C.SEED_CALL_SITE:#x}",
              f"literal {S.u32(st, lit):#010x}, instructions {st[load:load + 4].hex()}, "
              f"mov.l loads {pc_literal(st, load):#x}",
              f"{st[load:load + 4].hex()}: mov.l @({lit:#x},pc),r{reg}; jsr/n @r{reg}")

  def check_transmit_table(self):
    """2.14: the transmit ID table entry the spec rewrites holds the stock ID, as a standard frame. Only one instruction
    in the image loads the literal that names the table, and no other word names it."""
    st, C = self.stock, self.C
    ids = [S.u16(st, TXID_TABLE + 2 * i) for i in range(7)]
    loads = [a for a in range(0x8000, SIZE, 2) if st[a] >> 4 == 0xD and pc_literal(st, a) == TXID_LIT]
    named = [a for a in S.find_all(st, struct.pack(">I", TXID_TABLE)) if a % 2 == 0]
    old, new = C.ADDR_FB_FAST_31 << 2, C.ADDR_FB_FAST << 2
    self.need(S.u32(st, TXID_LIT) == TXID_TABLE and loads == [0x38C36] and S.u16(st, 0x38C36) == 0xD260
              and named == [TXID_LIT] and S.u16(st, TXID_READER) == 0x0D2D
              and C.TX_ID_SITE == TXID_TABLE + 2 * C.TX_HANDLE_FAST and st[C.TX_ID_SITE:C.TX_ID_SITE + 2] == C.TX_ID_STOCK
              and S.u16(st, C.TX_ID_SITE) == old and ids.count(old) == 1 and all(i & 0xE003 == 0 for i in ids)
              and new not in ids and C.TX_ID_PATCH == new.to_bytes(2, "big") and 0 < C.ADDR_FB_FAST < 0x800, "2.14",
              f"transmit ID table {TXID_TABLE:#x}: "
              f"entry {C.TX_HANDLE_FAST} at {C.TX_ID_SITE:#x} is {C.ADDR_FB_FAST_31:#x}; "
              f"the new ID {C.ADDR_FB_FAST:#x} is not in it yet", f"table {[hex(i) for i in ids]}",
              f"{[hex(i >> 2) for i in ids]}; {C.TX_ID_SITE:#x}: {C.TX_ID_STOCK.hex()} -> {C.TX_ID_PATCH.hex()}")

  def check_free_flash(self):
    """2.15, 2.15c: the flash for regions 2 and 3 is erased, covered by the 16-bit sum and by no CRC."""
    for cid, n, (lo, hi) in (("2.15", 2, CR.R2_WINDOW), ("2.15c", 3, CR.R3_WINDOW)):
      used = not_erased(self.stock, lo, hi)
      self.need(not used and SUM[0] <= lo and hi <= SUM[1] and CRC_B[2] + 4 <= lo, cid,
                f"region {n}'s flash {lo:#x}-{hi - 1:#x} is erased, inside the 16-bit sum and outside both CRCs",
                f"{len(used)} non-0xFF bytes from {used[0]:#x}" if used else "outside the sum or inside a CRC",
                f"{hi - lo} bytes")

  def check_stock_tables(self):
    """2.16: the limit table and the monitor's copy of it are the ones the spec was written for."""
    st, C = self.stock, self.C
    axis, vals = LT.table(st, LT.APP_AXIS, LT.APP_VALS)
    maxis, mvals = LT.table(st, LT.MON_AXIS, LT.MON_VALS)
    self.need(axis == maxis == list(C.STOCK_LIM_AXIS) == list(LT.STOCK_AXIS)
              and vals == mvals == list(C.STOCK_LIM_VALS) == list(LT.STOCK_VALS)
              and st[LT.APP_AXIS:LT.APP_END] == st[LT.MON_AXIS:LT.MON_END]
              and CRC_B[0] <= LT.MON_AXIS and LT.MON_END <= CRC_B[1] and not CRC_B[0] <= LT.APP_AXIS < CRC_B[1]
              and SUM[0] <= LT.APP_AXIS and LT.APP_END <= SUM[1], "2.16",
              "stock torque limit table 0x5665A and its monitor copy 0x1D11A are equal and hold the spec's stock values",
              f"table {axis} {vals}, monitor {maxis} {mvals}", f"speeds {axis}, limits {vals}")

  def check_spec_stock_bytes(self):
    """2.12, 2.13: every stock value the spec states is in the input."""
    st, C = self.stock, self.C
    bad = [(hex(a), st[a:a + len(v)].hex(), v.hex()) for a, v in C.PINNED_STOCK_WORDS if st[a:a + len(v)] != v]
    self.need(not bad, "2.12", "stock words the spec relies on (PINNED_STOCK_WORDS) hold their values", f"{bad}",
              "; ".join(f"{a:#x} = {v.hex()}" for a, v in C.PINNED_STOCK_WORDS))
    bad = [(hex(a), st[a:a + len(v)].hex()) for a, v, _ in C.STOCK_BYTES_CHANGED if v is not None
           and st[a:a + len(v)] != v]
    self.need(not bad, "2.13", "stock bytes the spec changes (STOCK_BYTES_CHANGED) hold the stated stock values",
              f"{bad}",
              ", ".join(f"{a:#x}" for a, _, _ in C.STOCK_BYTES_CHANGED))
