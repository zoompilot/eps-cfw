#!/usr/bin/env python3
"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

WP7 release builder for the KSD5 (2022 CX-5 EPS) angle mode "M1".

  build_m1.py --cave-dir DIR --cal NAME (--test | --for-car) --out DIR
              [--stock IMG] [--spec DIR] [--listing TXT] [--toolchain DIR] [--capstone-python PY] [--wp6-review DIR]
              [--proof-stamp JSON] [--owner-decision JSON]
  build_m1.py --checklist        print what must be true before a car build is attempted, and exit

Stock image + cave binary (cave.bin / cave.elf from the firmware build, consumed by path and hash-checked) + one named
calibration from spec/cal_sources.py -> a sealed image in which every changed byte is attributed to exactly one of
{hook literal, seed hook literal, cave code, cave rodata, calibration, software ID, checksum words}. Every step fails
closed with a message; the image is written only after every check passed.

Revision 2.5 (builder wp7-build_m1/3): the cave has two entries, each reached through one repointed stock literal:
main (literal 0x490CC, tail jump to lkas_output) and engage seed (literal 0x48C00, which called 0x4B734 in stock).
Every address comes from the loaded spec's consts.py. The allowed RAM writes of each entry are checked from the code
by a symbolic walk of every path from that entry (sh2a_scan.SymExec), not from comments.

--test builds through serialise_cal(for_car=False) and marks the image as a TEST image in its file name and in every
report. --for-car builds through serialise_cal(for_car=True), and additionally needs: a calibration that
spec/confirmed_cals.py pins literally, field by field (check 5.9, the builder's own comparison); a proof-suite stamp
and an owner decision file naming exactly this image (see --checklist). No proof stamp exists today, so --for-car
refuses.

V5.3 (spec 3.3, consts.REV33): a second cave region, cave2.bin / cave2.elf at 0x5B200 (< 0x5BF00, inside the erased
stock run 0x5B1CC-0x5BFFF), consumed by path and hash-checked like cave.bin (regions.json), and the 12-byte cal53
block at 0x5BF00. Region 1 (cave.bin) is the V5.2 cave except the call literals consts.R2_LITERALS, which name
region-2 functions (and, from V5.3 rc4, tk_count's 22 bytes, 4.34b); cave.elf is region 1's V5.2 ELF. --rev32 builds with consts.set_rev33(False) (the V5.2 layout).
Placement goes through firmware/cave_regions.py.

V6 (--v6, or V6=1 in the environment: consts.set_rev6(True), BUILD_ID 0x16): a third cave region, cave3.bin / cave3.elf
at consts.R3_ORG (< consts.R3_END, inside the erased stock run 0x5749E-0x57BFF), and the cal6 block at consts.CAL6_ADDR
(cave_regions.CAL6_LENGTH bytes). Region 1 has a tail: stage_clamp_v6 alone at cave_regions.R1T_ORG, below R1T_END, named
by region 1's word 0x4E114 (4.3, 4.5, 4.6, 4.36, 4.43, 7.4b); every bound comes from firmware/cave_regions.py. --cal
names one of the V6 images (consts.V6_CALS: K-S0, R-S0, R-S1); the main block comes from consts.v6_cal, the
cal6 block from consts.serialise_cal6, the CAL_ID covers main + cal53 + cal6. ROM variant K leaves the stock limit
tables and the whole block 0x10000-0x1FFFF stock; variant R writes consts.ROM_R_AXIS and ROM_R_VALS into the application
table 0x5665A-0x5667D and its monitor copy 0x1D11A-0x1D13D and re-seals CRC-B (D01; the axis: D24). The variant
rules are builder/v6_rom.py (checks 0.3, 2.16, 7.10, 7.17, 7.20*). --letter D (off by default) gives the image a part number
of its own, KSD5+3210X+D+00: the one byte 0x37F17 (2.4b, 7.15, 7.16, 7.17). A V5.3 build is unchanged: every V6 path is taken only under a V6 spec.

Python stdlib only. External programs are run only for the cross-checks of step 4 (the pinned sh-elf binutils, the
Capstone venv, WP6's review scripts) and for the second-opinion seal verification (the archive's fix_checksums.py).
Outputs carry no timestamps and no absolute paths: the same inputs give byte-identical outputs from any directory.
"""
import argparse
import hashlib
import importlib.util
import json
import os
import shutil
import struct
import subprocess
import sys
import tempfile

sys.dont_write_bytecode = True                             # no __pycache__ in the read-only spec/firmware/emulator dirs
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import sh2a_scan as S  # noqa: E402
import v6_rom as V6R  # noqa: E402  V6: ROM variants K / R (D01), V6-B3 / B4
import v6_register as V6REG  # noqa: E402  V6: no two images that openpilot cannot tell apart
import rom_cap_check as RCAP  # noqa: E402  a second, separately written check of the highest table
import v6_gate as V6G  # noqa: E402  V6: every section of V6's proof, not only 8.1 to 8.8
import v6_fixed_list as V6FL  # noqa: E402
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "firmware"))
import cave_regions as CR  # noqa: E402  V5.3: the one definition of region 2 / cal53 placement

BUILDER_VERSION = "wp7-build_m1/3"
EA = os.path.dirname(HERE)                                 # eps_angle/
# Inputs that are not part of this repository come from the environment (README "Inputs"):
#   EPS_STOCK_IMAGE    your own backup of the stock image (required; checked by sha256)
#   EPS_LISTING        optional: your own disassembly listing of that image (checks 3.4, 3.5, 3.7, 3.9, 3.10 use it)
#   EPS_FIX_CHECKSUMS  optional: an independent checksum tool for the second-opinion check 7.11
#   SH_TC              the sh-elf binutils install prefix; EPS_CAPSTONE_PY a python with capstone (check 4.19)
# A --test build skips a check whose optional input is missing and says so (SKIP); a --for-car build refuses.
DEF_STOCK = os.environ.get("EPS_STOCK_IMAGE", "")
DEF_LISTING = os.environ.get("EPS_LISTING", "")
DEF_FIXCHK = os.environ.get("EPS_FIX_CHECKSUMS", "")
DEF_TC = os.environ.get("SH_TC", "")
DEF_CAPSTONE = os.environ.get("EPS_CAPSTONE_PY", "")
DEF_REVIEW = os.path.join(EA, "firmware", "review")
TMP_ROOT = os.path.join(HERE, "out", "tmp")             # private work copies (removed after use); never outside builder/

STOCK_SHA256 = "a7cb3861d8477bf17005695272feeb0a875b9ddba7be82d2e68b6358f7d6528c"
SIZE = 0x60000
BOOT_END = 0x8000

# ---- sites the builder may change (everything else is stock, checked byte for byte) ------------------------------
# The hook addresses are cross-checked against the loaded spec (consts.HOOK_LITERAL, LKAS_OUTPUT, SEED_HOOK_LITERAL,
# SEED_HOOK_STOCK, SEED_CALL_SITE) in step 2; the instruction bytes are read from the stock image.
HOOK_LIT = 0x490CC                 # literal of `mov.l @(0x490CC,pc),r3` at 0x49042, then `jsr @r3` 0x49044 [read]
HOOK_INSN, HOOK_INSN_BYTES = 0x49042, bytes.fromhex("d322430b")
LKAS_OUTPUT = 0x0004A43A
SEED_INSN_BYTES = bytes.fromhex("db314b4b")   # 0x48B38 `mov.l @(0x48c00,pc),r11`, 0x48B3A `jsr/n @r11` [read]
SWID_AT, SWID_OLD, SWID_NEW = 0x37ED7, 0x2D, 0x2B   # immediate of `mov #0x2d,r2` at 0x37ED6 in did_F188 [read]
F188_HANDLER, F188_DID_REC = 0x37ED0, 0x43334        # DID table record {F188, len 0x18, flags, flags, handler} [read]
CRC_A = (0x0C000, 0x10000, 0x1FFE0)               # data [start, end), stored word; checked by 0x5C232 [read]
CRC_B = (0x10000, 0x1FFE0, 0x1FFE4)
SUM = (0x0C000, 0x5FF80, 0x5FF80)                  # 16-bit sum of BE halfwords, checked by 0x5CF50 at start [read]
CRC_RESIDUE = 0xC704DD7B                           # literal 0x5C37C / 0x5C5A0 [read]
KEY_LO, KEY_HI, KEY = 0x0C000, 0x5FFFE, 0x4837     # boot app_valid_check 0x2102 [read]
# revision 3.2 (BUILD 0x14): can_transmit's ID table [read]: literal 0x38DB8 = 0x42C74, read only by `mov.w @(r0,r2),r13` at
# 0x38C44 (ID << 2 of each handle, written to the mailbox's ID register on every send); the spec names the one entry it
# changes (consts.TX_ID_SITE, handle 2). Specs without TX_ID_SITE build exactly as before.
TXID_LIT, TXID_TABLE, TXID_READER = 0x38DB8, 0x42C74, 0x38C44
CAVE_GAP_LO, INIT_BYTE = 0x4BAB1, 0x4BAB0          # one-byte init-data section 0x4BAB0 (0x00); gap erased [read]
CAVE_FLASH_END = 0x50000
R1T_SECTION, R1T_FUNCTION = ".text1t", "stage_clamp_v6"      # V6: region 1's tail (place and bound: cave_regions.R1T_ORG, R1T_END)
RAM_BLOCK = (0xFFF85D00, 0xFFF86000)

# The only aligned words in the stock image whose value falls in the cave flash range [0x4BAB1, 0x50000) or the cave RAM
# block. None is a reference into the cave (WP0 3, re-read here). Pinned with value and explanation.
PINNED_WORDS = {
  0x05ADC: (0x0004FFFF, "boot block memory table 0x5AA0, entry 7 end address 0x4FFFF (erase range, not a pointer)"),
  0x42FEC: (0x0004F000, "record table: u16 pair (0x0004, 0xF000), not a 32-bit pointer; by value it equals the 2.1 "
                       "CAL_ADDR and may fall inside the calibration block (check 3.8 gives the offset for the loaded "
                       "CAL_ADDR), a coincidence of value only"),
  0x43888: (0x0004BAB1, "section-copy table 0x43860: exclusive end 0x4BAB1 of the one-byte init-data section 0x4BAB0"),
}
# Hits of the brute-force decode (every halfword decoded as movi20/branch/mova, words at 2-byte alignment) that are not
# instructions or literal words: the listing has no instruction starting at these addresses, and the bytes are halves of
# neighbouring data words. Pinned; any other hit refuses the build.
PINNED_NONREFS = {
  ("word2", 0x08896): (0x0004D401, "CCP kernel pool 0x8894 = 0x00010004 low half + insn 0x8898 `mov.l` (d401)"),
  ("word2", 0x43326): (0x0004FC50, "DID table: low half of 0xF1660004 + high half of 0xFC500000"),
  ("word2", 0x433C6): (0x0004FC40, "DID table: low half of 0xFE010004 + high half of 0xFC400000"),
  ("movi20", 0x2DD86): (0x0004FFF8, "data table 0x2DD60 (pointer words 0x00050240, 0xFFF84898): not code"),
  ("movi20", 0x2F17A): (0x0004FFF8, "data table 0x2F160 (same pointer words): not code"),
  ("branch", 0x4B9A2): (0x0004BAFA, "literal pool word 0x4B9A0 = 0xFFF8A0AA: its low half A0AA is not a `bra`"),
}
# Stock bytes that must be byte-identical in the output (defence in depth; the attribution check covers them too)
PROTECTED = [
  (0x00000, 0x08000, "boot block"),
  (0x4BAB0, 0x4BB00, "init-data byte 0x4BAB0 and erased gap 0x4BAB1-0x4BAFF"),
  (0x55108, 0x55109, "ROM 0x55108 monitor-off switch (stock 0x00)"),
  (0x5665A, 0x5667E, "LKAS limit table: axis 0x5665A, values 0x5666C"),
  (0x1D11A, 0x1D13E, "monitor twin limit table: axis 0x1D11A, values 0x1D12C"),
  (0x56620, 0x56624, "slew (primary)"), (0x1D110, 0x1D114, "slew (monitor)"),
  (0x56654, 0x56658, "pre-slew cap (primary)"), (0x1D108, 0x1D10C, "pre-slew cap (monitor)"),
  (0x4A71E, 0x4A722, "lkas_output clamp immediate -0x8A0"), (0x4A728, 0x4A72C, "lkas_output clamp immediate -0x8A0"),
  (0x4A734, 0x4A738, "lkas_output clamp immediate +0x8A0"), (0x4A73C, 0x4A740, "lkas_output clamp immediate +0x8A0"),
  (0x1D41E, 0x1D422, "monitor clamp immediate"), (0x1D426, 0x1D42A, "monitor clamp immediate"),
  (0x1D438, 0x1D43C, "monitor clamp immediate"), (0x1D446, 0x1D44A, "monitor clamp immediate"),
  (0x56438, 0x56440, "re-arm hold, override threshold/ticks"), (0x5661A, 0x56620, "fade decay / ramp"),
  (0x49042, 0x49046, "hook instructions mov.l/jsr"),
  (0x48B38, 0x48B3C, "seed hook instructions mov.l/jsr/n"),
  (0x05ADC, 0x05AE0, "pinned word 0x5ADC"), (0x42FEC, 0x42FF0, "pinned word 0x42FEC"), (0x43888, 0x4388C, "pinned word 0x43888"),
  (0x0C000, 0x0C002, "validity key 0xC000"), (0x5FFFE, 0x60000, "validity key complement 0x5FFFE"),
  (0x5FF82, 0x5FFFE, "bytes after the sum word"),
  (CR.GUARDS[0][0], CR.GUARDS[0][1], f"V5.3 guard band 0x{CR.GUARDS[0][0]:X}-0x{CR.GUARDS[0][1] - 1:X} (erased, below region 2)"),
  (CR.GUARDS[1][0], CR.GUARDS[1][1], f"V5.3 guard band 0x{CR.GUARDS[1][0]:X}-0x{CR.GUARDS[1][1] - 1:X} (erased, after cal53)"),
  (0x5B124, 0x5B1CC, "self-test pointer table, ends on the byte below region 2"),     # P2 (7.5b checks the output)
  (0x5C000, 0x5C004, "stock code resumes"),
]


def protected_for(variant, r3_org=None):
  """V6 (V6-B2): the PROTECTED list of a build. None (V5.3 and older): PROTECTED unchanged. "K" / "R" (V6): the two
  limit-table entries split into axis and values, both protected for K only, plus the region-3 guards. Since the ruled
  raised table has an axis of its own (D24) variant R writes both; what it may write there is held byte for byte
  by 7.10, 7.17, 7.20a and 7.20c (v6_rom's pins)."""
  if variant is None:
    return PROTECTED
  assert variant in ("K", "R"), variant
  out = []
  for lo, hi, what in PROTECTED:
    if (lo, hi) == (V6R.APP_AXIS, V6R.APP_END):
      if variant == "K":
        out.append((V6R.APP_AXIS, V6R.APP_VALS, "LKAS limit table axis 0x5665A (variant K)"))
        out.append((V6R.APP_VALS, V6R.APP_END, "LKAS limit table values 0x5666C (variant K)"))
    elif (lo, hi) == (V6R.MON_AXIS, V6R.MON_END):
      if variant == "K":
        out.append((V6R.MON_AXIS, V6R.MON_VALS, "monitor twin limit table axis 0x1D11A (variant K)"))
        out.append((V6R.MON_VALS, V6R.MON_END, "monitor twin limit table values 0x1D12C (variant K)"))
    else:
      out.append((lo, hi, what))
  g = CR.guards3(r3_org)
  out += [(g[0][0], g[0][1], f"V6 guard band {g[0][0]:#x}-{g[0][1] - 1:#x} (erased, below region 3)"),
          (g[1][0], g[1][1], f"V6 guard band {g[1][0]:#x}-{g[1][1] - 1:#x} (erased, after cal6)")]
  return out
# V5.3: region 1 must stay the V5.2 cave byte for byte (cave.elf's image), the call literals aside (4.33)
R1_V52_SHA256 = "b83708f0b3c2ed3b719a09adf31cee452c27578f6fddece04eccf8f2572acc96"
# V5.3 tk_count (owner 2026-12-20, a fixed-size rewrite): region 1 is V5.2's cave except tk_count's 22 bytes inside
# 0x4C034..0x4C04D (build.sh rebuilds V5.2's region 1 as cave_v52ref.bin and checks it is R1_V52_SHA256)
R1_V52TK_SHA256 = "d3fe584283a1d9ce6fddef73a88a82345e6070b71caf3b2287ca874afda83a94"
R1_TK_SPAN, R1_TK_BYTES = (0x4C034, 0x4C04E), 22
# V6 (owner): the self-check's band at 80 km/h, one word of region 1's own table (TC_BAND_T, 0x4EBD8, knots 0 20 40 60 80 120 km/h): 400 A
# (2.5 deg) instead of V5.2's 320 (2 deg). With 320 put back region 1 must be R1_V52TK_SHA256 again.
R1_BAND_AT, R1_BAND_V52, R1_BAND_V6 = 0x4EBE8, 320, 400
R1_BAND_TABLE = (3200, 1600, 800, 480, R1_BAND_V6, 240)
SEAL_STEPS = {   # name: (covered data ranges, written words)
  "crc_a": ([(CRC_A[0], CRC_A[1])], [(CRC_A[2], 4)]),
  "crc_b": ([(CRC_B[0], CRC_B[1])], [(CRC_B[2], 4)]),
  "sum16": ([(SUM[0], SUM[1])], [(SUM[2], 2)]),
}
SEAL_ORDER = ("crc_a", "crc_b", "sum16")
STAMP_FORMAT = "zoompilot-eps-m1-proof-stamp/2"   # /2 (rev 2.5): adds confirmed_cals_sha256
OWNER_FORMAT = "zoompilot-eps-m1-owner-release/1"
REQUIRED_PROOFS = ("wp8.1-stock-identity", "wp8.2-cave-equals-spec", "wp8.3-motor-output", "wp8.4-limits",
                   "wp8.5-timing-stress", "wp8.6-fault-injection", "wp8.7-closed-loop", "wp8.8-builder-and-boot-acceptance")


SPEC25_FILES = ("engage_seed.py", "confirmed_cals.py")
SPEC25_CONSTS = ("SEED_HOOK_LITERAL", "SEED_HOOK_STOCK", "SEED_CALL_SITE", "SEED_BASE", "SEED_SIZE", "DEB_CTR",
                 "ALLOWED_SEED_STOCK_WRITES", "STOCK_BYTES_CHANGED", "PINNED_STOCK_WORDS", "DEB_LIMIT", "DEB_LIMIT_ROM")


class BuildError(Exception):
  pass


_SYM_CACHE = {}   # (cave sha, elf sha, extern targets) -> (SymExec, {entry: summary}); the walk is pure in these


def sha(b):
  return hashlib.sha256(b).hexdigest()


# ----------------------------------------------------------------------------------------------------------------------
# Checksums, implemented here from the boot code (0x5C232, 0x5CF50), independent of tools/fix_checksums.py
_T = []
for _i in range(256):
  _c = _i << 24
  for _ in range(8):
    _c = ((_c << 1) ^ 0x04C11DB7) & 0xFFFFFFFF if _c & 0x80000000 else (_c << 1) & 0xFFFFFFFF
  _T.append(_c)


def crc32_reg(data, crc=0xFFFFFFFF):
  for b in data:
    crc = ((crc << 8) & 0xFFFFFFFF) ^ _T[(crc >> 24) ^ b]
  return crc


def crc_word(img, blk):
  return crc32_reg(img[blk[0]:blk[1]]) ^ 0xFFFFFFFF


def crc_residue_ok(img, blk):
  return crc32_reg(img[blk[2]:blk[2] + 4], crc32_reg(img[blk[0]:blk[1]])) == CRC_RESIDUE


def sum16(img):
  n = (SUM[1] - SUM[0]) // 2
  return sum(struct.unpack_from(f">{n}H", img, SUM[0])) & 0xFFFF


def check_seal_order(order):
  """A seal step must come after every step that writes a word inside the data it covers. Raises BuildError."""
  if sorted(order) != sorted(SEAL_STEPS):
    raise BuildError(f"re-seal order {order}: must name each of {sorted(SEAL_STEPS)} once")
  for i, si in enumerate(order):
    cov = SEAL_STEPS[si][0]
    for sj in order[i + 1:]:
      for wa, wn in SEAL_STEPS[sj][1]:
        if any(lo <= wa and wa + wn <= hi for lo, hi in cov):
          raise BuildError(f"re-seal order {order}: {si} covers the word {sj} writes at {wa:#x}; "
                           f"{sj} must be sealed first (CRC words before the 16-bit sum)")


def _apply_seals(img, order):
  for s in order:
    if s == "crc_a":
      struct.pack_into(">I", img, CRC_A[2], crc_word(img, CRC_A))
    elif s == "crc_b":
      struct.pack_into(">I", img, CRC_B[2], crc_word(img, CRC_B))
    elif s == "sum16":
      struct.pack_into(">H", img, SUM[2], sum16(img))


def seal(img, order=SEAL_ORDER):
  check_seal_order(order)
  _apply_seals(img, order)


def verify_seals(img):
  """-> [(name, stored, computed, ok)] for the four start-up/background checks."""
  out = []
  for nm, blk in (("CRC-32 A 0xC000-0xFFFF @0x1FFE0", CRC_A), ("CRC-32 B 0x10000-0x1FFDF @0x1FFE4", CRC_B)):
    st = struct.unpack_from(">I", img, blk[2])[0]
    out.append((nm, st, crc_word(img, blk), st == crc_word(img, blk) and crc_residue_ok(img, blk)))
  st = struct.unpack_from(">H", img, SUM[2])[0]
  out.append(("SUM-16 0xC000-0x5FF7F @0x5FF80", st, sum16(img), st == sum16(img)))
  lo, hi = struct.unpack_from(">H", img, KEY_LO)[0], struct.unpack_from(">H", img, KEY_HI)[0]
  out.append(("validity key 0xC000/0x5FFFE", (lo << 16) | hi, (KEY << 16) | (0xFFFF - KEY), lo == KEY and hi == 0xFFFF - KEY))
  return out


# ----------------------------------------------------------------------------------------------------------------------
# F188: run the handler's straight-line code (stores of immediates into the response buffer) to get the string
def f188_string(img):
  reg, buf, length, a = {4: "CTX"}, {}, None, F188_HANDLER
  for _ in range(200):
    h = S.u16(img, a)
    n4, N, M, d = h >> 12, (h >> 8) & 0xF, (h >> 4) & 0xF, h & 0xF
    if n4 == 0xE:
      reg[N] = S.sx(h & 0xFF, 8) & 0xFF
    elif n4 == 5 and M == 4 and reg.get(4) == "CTX" and d == 2:   # mov.l @(8,r4),Rn -> response buffer pointer
      reg[N] = ("BUF", 0)
    elif n4 == 6 and d == 3:
      reg[N] = reg.get(M)
    elif n4 == 2 and d == 0 and isinstance(reg.get(N), tuple):    # mov.b Rm,@Rn
      buf[reg[N][1]] = reg[M]
    elif h >> 8 == 0x80 and isinstance(reg.get(M), tuple):         # mov.b R0,@(d,Rn)
      buf[reg[M][1] + d] = reg[0]
    elif n4 == 3 and d == 1:                                      # 32-bit mov.b Rm,@(disp12,Rn)
      h2 = S.u16(img, a + 2)
      if h2 >> 12 != 0 or not isinstance(reg.get(N), tuple):
        raise BuildError(f"F188 handler: unexpected 32-bit insn at {a:#x}")
      buf[reg[N][1] + (h2 & 0xFFF)] = reg[M]
      a += 4
      continue
    elif h >> 8 == 0x81 and reg.get(M) == "CTX":                   # mov.w R0,@(d,r4): response length
      length = reg[0]
      if 2 * d != 0xC:
        raise BuildError("F188 handler: length store not at +0xC")
    elif n4 == 0xD:                                               # mov.l @(disp,PC),Rn
      reg[N] = ("LIT", S.u32(img, (a & ~3) + 4 + 4 * (h & 0xFF)))
    elif n4 == 4 and (h & 0xFF) == 0x2B:                          # jmp @Rn: end (delay slot nop)
      break
    elif h == 0x0009:
      pass
    else:
      raise BuildError(f"F188 handler: unexpected instruction {h:#06x} at {a:#x}")
    a += 2
  else:
    raise BuildError("F188 handler did not end")
  if length is None or sorted(buf) != list(range(length)) or any(not isinstance(v, int) for v in buf.values()):
    raise BuildError("F188 handler: response not fully built from immediates")
  return bytes(buf[i] for i in range(length))


# ----------------------------------------------------------------------------------------------------------------------
class Build:
  def __init__(self, args, log=print):
    self.a = args
    self.log = log
    self.checks = []          # (id, name, "PASS"/"FAIL", detail)

  def ok(self, cid, name, detail=""):
    self.checks.append((cid, name, "PASS", detail))
    self.log(f"  PASS {cid} {name}" + (f": {detail}" if detail else ""))

  def fail(self, cid, name, detail):
    self.checks.append((cid, name, "FAIL", detail))
    raise BuildError(f"{cid} {name}: {detail}")

  def skip(self, cid, name, why):
    """An optional input is missing. --test: recorded as SKIP in every report. --for-car: refuses."""
    if getattr(self.a, "for_car", False):
      self.fail(cid, name, f"{why} (a car build runs every check)")
    self.checks.append((cid, name, "SKIP", why))
    self.log(f"  SKIP {cid} {name}: {why}")

  def need(self, cond, cid, name, detail_fail, detail_ok=""):
    """detail_fail / detail_ok may be callables, evaluated only on the branch taken."""
    if not cond:
      self.fail(cid, name, detail_fail() if callable(detail_fail) else detail_fail)
    self.ok(cid, name, detail_ok() if callable(detail_ok) else detail_ok)

  # ---- inputs ------------------------------------------------------------------------------------------------------
  def load_spec(self):
    spec = os.path.abspath(self.a.spec)
    for f in ("consts.py", "cal_sources.py", "angle_ref_mazda.py"):
      if not os.path.isfile(os.path.join(spec, f)):
        raise BuildError(f"spec folder {spec} lacks {f}")
    for f in SPEC25_FILES:
      if not os.path.isfile(os.path.join(spec, f)):
        raise BuildError(f"0.1 spec revision: {spec} lacks {f}; builder {BUILDER_VERSION} builds spec revision 2.5 "
                         "(two cave entries, confirmed calibrations) only")
    # spec folders are versioned (spec = 2.1, spec22, ..., spec25) and share module names: drop modules cached from
    # another folder, and that folder from sys.path, so exactly this folder's consts are used
    for mod in ("consts", "cal_sources", "angle_ref_mazda", "engage_seed", "confirmed_cals"):
      m = sys.modules.get(mod)
      if m is not None and os.path.dirname(os.path.abspath(m.__file__)) != spec:
        sys.path[:] = [p_ for p_ in sys.path if os.path.abspath(p_) != os.path.dirname(os.path.abspath(m.__file__))]
        del sys.modules[mod]
    if spec in sys.path:
      sys.path.remove(spec)
    sys.path.insert(0, spec)
    os.environ["EPS_SPEC_DIR"] = spec          # angle_ref / cal_sources / WP6 tools select the spec with it
    import consts as C
    import cal_sources as CS
    import angle_ref_mazda as A
    import engage_seed as ES
    import confirmed_cals as CC
    for m in (C, CS, A, ES, CC):
      if os.path.dirname(os.path.abspath(m.__file__)) != spec:
        raise BuildError(f"{m.__name__} imported from {m.__file__}, not from {spec}")
    missing = [k for k in SPEC25_CONSTS if not hasattr(C, k)]
    if missing:
      raise BuildError(f"0.1 spec revision: {spec}/consts.py lacks {missing} (not revision 2.5)")
    if getattr(self.a, "rev32", False):
      if hasattr(C, "set_rev33"):
        C.set_rev33(False)                     # the V5.2 layout and identity (no region 2, no cal53)
      elif getattr(C, "REV33", False):
        raise BuildError("--rev32: the spec has REV33 but no set_rev33")
    if getattr(self.a, "v6", False):         # V6: consts.set_rev6(True) (also V6=1 in the environment)
      if not hasattr(C, "set_rev6"):
        raise BuildError("--v6: the spec has no set_rev6 (not a V6 spec)")
      C.set_rev6(True, self.a.v6_steps)
      if not getattr(C, "REV6", False):
        raise BuildError("--v6: consts.set_rev6(True) left REV6 off (REV33 off, or trim off)")
    self.rev33 = CR.rev33(C)
    if self.rev33:
      try:
        CR.layout(C)
      except CR.CaveRegionError as e:
        raise BuildError(f"0.2 spec 3.3 region-2 names: {e}")
    self.rev6 = CR.rev6(C)                   # V6
    self.variant = None                      # "K" / "R" once step 5 knows the image (V6 only)
    self.protected = PROTECTED
    if self.rev6:
      try:
        self.l6 = CR.layout6(C)
      except CR.CaveRegionError as e:
        raise BuildError(f"0.2 V6 region-3 names: {e}")
      why = V6R.row_set_refusal(C)           # the raised rows the spec has loaded are the ruled ones (v6_rom's pin)
      if why:
        raise BuildError(f"0.3 V6 row set: {why}")
    self.C, self.CS, self.A, self.ES, self.CC = C, CS, A, ES, CC
    # revision 2.8: the 2.7 block layout (consts.REV27_LAYOUT) leaves 21 CAL_DEFAULT fields and the derived words
    # consts.DEAD_27_DERIVED out of the block; 5.5, 5.8 and 5.9 compare only what the block carries. False for every
    # spec before 2.8, whose checks are unchanged.
    # (0x15 = revision 3.3, V5.3: the same v12 block)
    self.r28 = (C.BUILD_ID in (0x10, 0x11, 0x12, 0x13, 0x14, 0x15, 0x16) and C.CAL_VERSION == 12   # V6: + 0x16
                and getattr(C, "R_TRACK_FAULT", None) == 15
                and getattr(C, "REV27_LAYOUT", False) is True)
    if self.a.wp6_review is None:   # firmware/review is the review of the 2.9 cave (research pin wp6_review_29_f4a8a6fa)
      self.a.wp6_review = DEF_REVIEW
    self.spec_dir = spec
    self.spec_label = os.path.relpath(spec, EA) if spec.startswith(EA + os.sep) else spec
    self.spec_files = {f: sha(open(os.path.join(spec, f), "rb").read())
                       for f in ("consts.py", "cal_sources.py", "angle_ref_mazda.py") + SPEC25_FILES}
    wp5 = os.path.join(os.path.dirname(spec), "override", "cal_wp5.py")
    if os.path.isfile(wp5):
      self.spec_files["../override/cal_wp5.py"] = sha(open(wp5, "rb").read())
    self.consts_sha = self.spec_files["consts.py"]
    self.log(f"spec {self.spec_label} consts.py sha256 {self.consts_sha} (CAL_ADDR {C.CAL_ADDR:#x}, CAL_VERSION "
             f"{C.CAL_VERSION}, CAL_LENGTH {C.CAL_LENGTH}, BUILD_ID {C.BUILD_ID:#04x}, LAYOUT {C.LAYOUT_VERSION})"
             + (f"; V5.3 two regions (region 2 {CR.R2_ORG:#x}..<{CR.R2_END:#x}, cal53 {CR.CAL53_ADDR:#x}+{CR.CAL53_LENGTH})"
                if self.rev33 and not self.rev6 else "")
             + (f"; V6 three regions (region 2 {CR.R2_ORG:#x}..<{CR.R2_END:#x}, cal53 {CR.CAL53_ADDR:#x}+{CR.CAL53_LENGTH}; "
                f"region 3 {self.l6['R3_ORG']:#x}..<{CR.R3_END:#x}, cal6 {CR.CAL6_ADDR:#x}+{CR.CAL6_LENGTH}; steps "
                f"{sorted(C.V6_STEPS) or 'base'})" if self.rev6 else ""))

  # step 1 -----------------------------------------------------------------------------------------------------------
  def step1_stock(self):
    self.log("step 1: stock image")
    raw = open(self.a.stock, "rb").read()
    self.need(len(raw) == SIZE, "1.1", "stock image size", f"{len(raw):#x} bytes, want {SIZE:#x}", f"{SIZE:#x} bytes")
    h = sha(raw)
    self.need(h == STOCK_SHA256, "1.2", "stock image SHA256", f"{h} != {STOCK_SHA256}", h)
    self.stock = raw

  # step 2 -----------------------------------------------------------------------------------------------------------
  def step2_sites(self):
    self.log("step 2: original bytes at every site")
    st, C = self.stock, self.C
    # 2.0: the builder's site constants were read from the listing; the spec is the single source. They must agree.
    pairs = {"HOOK_LITERAL": (HOOK_LIT, C.HOOK_LITERAL), "LKAS_OUTPUT": (LKAS_OUTPUT, C.LKAS_OUTPUT),
             "SWID_PATCH_ADDR": (SWID_AT, C.SWID_PATCH_ADDR), "SWID_STOCK_BYTE": (SWID_OLD, C.SWID_STOCK_BYTE),
             "SWID_PATCH_BYTE": (SWID_NEW, C.SWID_PATCH_BYTE), "CAVE_START": (0x4BB00, C.CAVE_START),
             "CAVE_END + 1": (CAVE_FLASH_END, C.CAVE_END + 1),
             "SEED_CALL_SITE": (C.SEED_CALL_SITE, C.SEED_CALL_SITE)}
    bad = {k: (hex(a), hex(b)) for k, (a, b) in pairs.items() if a != b}
    self.need(not bad, "2.0", "builder site constants equal the spec's (HOOK_LITERAL, LKAS_OUTPUT, SWID, CAVE_START, "
              "CAVE_END)", f"{bad}", f"hook {C.HOOK_LITERAL:#x} -> {C.LKAS_OUTPUT:#x}, seed hook "
              f"{C.SEED_HOOK_LITERAL:#x} -> {C.SEED_HOOK_STOCK:#x}, SWID {C.SWID_PATCH_ADDR:#x}")
    inside = all(RAM_BLOCK[0] <= b and b + n <= RAM_BLOCK[1] for b, n in ((C.STATE_BASE, C.STATE_SIZE),
                                                                         (C.SEED_BASE, C.SEED_SIZE)))
    disjoint = C.STATE_BASE + C.STATE_SIZE <= C.SEED_BASE or C.SEED_BASE + C.SEED_SIZE <= C.STATE_BASE
    self.need(inside and disjoint and RAM_BLOCK[0] == C.STATE_BASE, "2.0b",
              "main state block and seed block are disjoint and inside the scanned cave RAM window",
              f"state {C.STATE_BASE:#x}+{C.STATE_SIZE:#x}, seed {C.SEED_BASE:#x}+{C.SEED_SIZE:#x}, window "
              f"{RAM_BLOCK[0]:#x}-{RAM_BLOCK[1]:#x}",
              f"main {C.STATE_BASE:#x}-{C.STATE_BASE + C.STATE_SIZE - 1:#x}, seed {C.SEED_BASE:#x}-"
              f"{C.SEED_BASE + C.SEED_SIZE - 1:#x}, window {RAM_BLOCK[0]:#x}-{RAM_BLOCK[1] - 1:#x}")
    self.need(S.u32(st, HOOK_LIT) == LKAS_OUTPUT, "2.1", "hook literal 0x490CC is 0x0004A43A",
              f"{S.u32(st, HOOK_LIT):#010x}")
    self.need(st[HOOK_INSN:HOOK_INSN + 4] == HOOK_INSN_BYTES, "2.2", "hook instructions 0x49042 mov.l/jsr d322 430b",
              st[HOOK_INSN:HOOK_INSN + 4].hex())
    lit_pc = (HOOK_INSN & ~3) + 4 + 4 * (S.u16(st, HOOK_INSN) & 0xFF)
    self.need(lit_pc == HOOK_LIT, "2.3", "the mov.l at 0x49042 loads 0x490CC", f"{lit_pc:#x}")
    self.need(st[SWID_AT] == SWID_OLD and st[SWID_AT - 1] == 0xE2, "2.4",
              "software ID byte 0x37ED7 is the immediate of `mov #0x2d,r2` (e2 2d)", st[SWID_AT - 1:SWID_AT + 1].hex())
    if self.a.letter != V6R.LETTER_STOCK:      # off by default; V6 only (parse_args)
      a_ = V6R.LETTER_AT
      self.need(st[a_ - 1:a_ + 1] == V6R.LETTER_INSN and f188_string(st)[V6R.LETTER_POS:V6R.LETTER_POS + 1] == V6R.LETTER_STOCK.encode(),
                "2.4b", f"part number letter byte {a_:#x} is the immediate of `mov #0x43,r0` (e0 43), the 'C' at position "
                f"{V6R.LETTER_POS} of F188", st[a_ - 1:a_ + 1].hex(), f"to become '{self.a.letter}'")
    self.need(st[INIT_BYTE] == 0x00, "2.5", "init-data byte 0x4BAB0 is 0x00", f"{st[INIT_BYTE]:#04x}")
    ff = [i for i in range(CAVE_GAP_LO, CAVE_FLASH_END) if st[i] != 0xFF]
    self.need(not ff, "2.6", "cave flash 0x4BAB1-0x4FFFF all 0xFF (cave and calibration areas included)",
              f"{len(ff)} non-0xFF bytes from {ff[0]:#x}" if ff else "", f"{CAVE_FLASH_END - CAVE_GAP_LO} bytes")
    for blk, cid in ((CRC_A, "2.7"), (CRC_B, "2.8")):
      stw, cw = S.u32(st, blk[2]), crc_word(st, blk)
      self.need(stw == cw and crc_residue_ok(st, blk), cid,
                f"stock CRC-32 {blk[0]:#x}-{blk[1] - 1:#x} at {blk[2]:#x} equals the recomputed value",
                f"stored {stw:#010x} computed {cw:#010x}", f"{stw:#010x}")
    sw, cs = struct.unpack_from(">H", st, SUM[2])[0], sum16(st)
    self.need(sw == cs, "2.9", "stock SUM-16 0xC000-0x5FF7F at 0x5FF80 equals the recomputed value",
              f"stored {sw:#06x} computed {cs:#06x}", f"{sw:#06x}")
    ks = (S.u16(st, KEY_LO), S.u16(st, KEY_HI))
    self.need(ks == (KEY, 0xFFFF - KEY), "2.10", "validity key 0x4837 / 0xB7C8", str(ks))
    # revision 2.5: the seed hook. 0x48B38 loads the literal into r11, 0x48B3A calls it with jsr/n (no delay slot)
    lit = C.SEED_HOOK_LITERAL
    ins = C.SEED_CALL_SITE - 2
    lpc = (ins & ~3) + 4 + 4 * (S.u16(st, ins) & 0xFF)
    rn = (S.u16(st, ins) >> 8) & 0xF
    self.need(S.u32(st, lit) == C.SEED_HOOK_STOCK and S.u16(st, ins) >> 12 == 0xD and lpc == lit
              and S.u16(st, C.SEED_CALL_SITE) == (0x404B | rn << 8) and st[ins:ins + 4] == SEED_INSN_BYTES, "2.11",
              f"seed hook: literal {lit:#x} = {C.SEED_HOOK_STOCK:#010x}, loaded by the mov.l at {ins:#x} and called by "
              f"`jsr/n @r{rn}` at {C.SEED_CALL_SITE:#x}",
              f"literal {S.u32(st, lit):#010x}, insns {st[ins:ins + 4].hex()}, mov.l loads {lpc:#x}",
              f"{st[ins:ins + 4].hex()}: mov.l @({lit:#x},pc),r{rn}; jsr/n @r{rn}")
    if getattr(C, "TX_ID_SITE", None) is not None:
      # revision 3.2: the ID-table entry the spec rewrites is handle TX_HANDLE_FAST's in can_transmit's table, holds the
      # stock ID (standard frame, RTR 0, ID << 2), and the reader at 0x38C44 loads that table through literal 0x38DB8
      ids = [S.u16(st, TXID_TABLE + 2 * i) for i in range(7)]
      # every PC-relative mov.l in the image that loads literal 0x38DB8 (brute force over all halfwords): only 0x38C36
      # `mov.l @(0x38DB8,pc),r2`, whose r2 indexes the table in `mov.w @(r0,r2),r13` at 0x38C44; and no other word in
      # the image (any 2-byte alignment) holds the table's address
      lds = [a for a in range(0x8000, SIZE, 2) if S.u16(st, a) >> 12 == 0xD and (a & ~3) + 4 + 4 * (S.u16(st, a) & 0xFF) == TXID_LIT]
      ptrs = [a for a in range(0, SIZE - 3, 2) if S.u32(st, a) == TXID_TABLE]
      self.need(S.u32(st, TXID_LIT) == TXID_TABLE and lds == [0x38C36] and S.u16(st, 0x38C36) == 0xD260 and
                ptrs == [TXID_LIT] and S.u16(st, TXID_READER) == 0x0D2D and
                C.TX_ID_SITE == TXID_TABLE + 2 * C.TX_HANDLE_FAST and st[C.TX_ID_SITE:C.TX_ID_SITE + 2] == C.TX_ID_STOCK and
                S.u16(st, C.TX_ID_SITE) == C.ADDR_FB_FAST_31 << 2 and ids.count(C.ADDR_FB_FAST_31 << 2) == 1 and
                all(i & 0xE003 == 0 for i in ids) and (C.ADDR_FB_FAST << 2) not in ids and
                C.TX_ID_PATCH == (C.ADDR_FB_FAST << 2).to_bytes(2, "big") and 0 < C.ADDR_FB_FAST < 0x800, "2.14",
                f"transmit ID table {TXID_TABLE:#x} (literal {TXID_LIT:#x}, reader {TXID_READER:#x}): handle "
                f"{C.TX_HANDLE_FAST} at {C.TX_ID_SITE:#x} is {C.ADDR_FB_FAST_31:#x} << 2, standard IDs only, the new ID "
                f"{C.ADDR_FB_FAST:#x} not yet in it", f"table {[hex(i) for i in ids]}",
                f"{[hex(i >> 2) for i in ids]}; {C.TX_ID_SITE:#x}: {C.TX_ID_STOCK.hex()} -> {C.TX_ID_PATCH.hex()}")
    ff2 = [i for i in range(CR.R2_WINDOW[0], CR.R2_WINDOW[1]) if st[i] != 0xFF]
    self.need(not ff2 and SUM[0] <= CR.R2_WINDOW[0] and CR.R2_WINDOW[1] <= SUM[1] and CRC_B[2] + 4 <= CR.R2_WINDOW[0],
              "2.15", "V5.3 region-2 run 0x5B1CC-0x5BFFF all 0xFF in stock, inside SUM-16 and outside both CRC ranges",
              f"{len(ff2)} non-0xFF bytes from {ff2[0]:#x}" if ff2 else "window outside SUM-16 / inside CRC",
              f"{CR.R2_WINDOW[1] - CR.R2_WINDOW[0]} bytes")
    if self.rev6:     # V6: region 3's run, and the two stock limit tables D01 rewrites for variant R
      ff3 = [i for i in range(CR.R3_WINDOW[0], CR.R3_WINDOW[1]) if st[i] != 0xFF]
      self.need(not ff3 and SUM[0] <= CR.R3_WINDOW[0] and CR.R3_WINDOW[1] <= SUM[1] and CRC_B[2] + 4 <= CR.R3_WINDOW[0],
                "2.15c", "V6 region-3 run 0x5749E-0x57BFF all 0xFF in stock, inside SUM-16 and outside both CRC ranges",
                f"{len(ff3)} non-0xFF bytes from {ff3[0]:#x}" if ff3 else "window outside SUM-16 / inside CRC",
                f"{CR.R3_WINDOW[1] - CR.R3_WINDOW[0]} bytes")
      ta, tv = V6R.table(st, V6R.APP_AXIS, V6R.APP_VALS)
      ma, mv = V6R.table(st, V6R.MON_AXIS, V6R.MON_VALS)
      self.need(ta == ma == list(C.STOCK_LIM_AXIS) == list(V6R.STOCK_AXIS) and tv == mv == list(C.STOCK_LIM_VALS)
                == list(V6R.STOCK_VALS) and st[V6R.APP_AXIS:V6R.APP_END] == st[V6R.MON_AXIS:V6R.MON_END]
                and CRC_B[0] <= V6R.MON_AXIS and V6R.MON_END <= CRC_B[1] and not CRC_B[0] <= V6R.APP_AXIS < CRC_B[1]
                and SUM[0] <= V6R.APP_AXIS and V6R.APP_END <= SUM[1], "2.16",
                "V6 (D01): stock limit table 0x5665A (axis) / 0x5666C (values) and its monitor copy 0x1D11A / 0x1D12C are "
                "byte-equal and hold consts.STOCK_LIM_AXIS / STOCK_LIM_VALS; the copy lies inside CRC-B, the table "
                "outside both CRCs and inside SUM-16", f"app {ta} {tv}, monitor {ma} {mv}",
                f"axis {ta}, values {tv}")
    bad = [(hex(a), st[a:a + len(v)].hex(), v.hex()) for a, v in C.PINNED_STOCK_WORDS if st[a:a + len(v)] != v]
    self.need(not bad, "2.12", "pinned stock words (consts.PINNED_STOCK_WORDS) hold their stock values in the input",
              f"{bad}", "; ".join(f"{a:#x} = {v.hex()}" for a, v in C.PINNED_STOCK_WORDS))
    bad = [(hex(a), st[a:a + len(v)].hex()) for a, v, _ in C.STOCK_BYTES_CHANGED if v is not None and st[a:a + len(v)] != v]
    self.need(not bad, "2.13", "every stock byte the spec says 2.5 changes (consts.STOCK_BYTES_CHANGED) has its stated "
              "stock value", f"{bad}", ", ".join(f"{a:#x}" for a, _, _ in C.STOCK_BYTES_CHANGED))

  # step 3 -----------------------------------------------------------------------------------------------------------
  def step3_refs(self):
    self.log("step 3: hook value unique, no stock reference into the cave")
    st = self.stock
    occ = S.find_all(st, struct.pack(">I", LKAS_OUTPUT))
    self.need(occ == [HOOK_LIT], "3.1", "0x0004A43A occurs exactly once (any byte alignment), at 0x490CC",
              f"at {[hex(o) for o in occ]}")
    C = self.C
    occ = S.find_all(st, struct.pack(">I", C.SEED_HOOK_STOCK))
    self.need(occ == [C.SEED_HOOK_LITERAL], "3.1b", f"{C.SEED_HOOK_STOCK:#010x} occurs exactly once (any byte "
              f"alignment), at the seed hook literal {C.SEED_HOOK_LITERAL:#x}", f"at {[hex(o) for o in occ]}")
    # 3.9: each hook literal has exactly one PC-relative reader (brute force over every halfword: any mov.l
    # @(disp,PC) whose literal is the hook word), and it is the listed instruction checked in step 2
    listing = self.listing_starts()
    if listing is None:
      self.skip("3.9L", "hook readers are listed instructions", "no EPS_LISTING; the brute-force reader count still runs")
    for lit, want, cid in ((HOOK_LIT, HOOK_INSN, "3.9"), (C.SEED_HOOK_LITERAL, C.SEED_CALL_SITE - 2, "3.9b")):
      rd = [a for a in range(BOOT_END, SIZE - 1, 2) if st[a] >> 4 == 0xD and (a & ~3) + 4 + 4 * st[a + 1] == lit]
      self.need(rd == [want] and (listing is None or want in listing), cid, f"literal {lit:#x} has exactly one mov.l @(disp,PC) reader in "
                f"the whole image (every halfword decoded), the listed instruction {want:#x}", f"readers {[hex(a) for a in rd]}",
                f"{want:#x}")
    calls = {}
    for line in (open(self.a.listing) if listing is not None else ()):
      for v in (C.LKAS_OUTPUT, C.SEED_HOOK_STOCK):
        if f"CALL:{v:08x}" in line:
          calls.setdefault(v, []).append(line.split("\t", 1)[0])
    if listing is None:
      self.skip("3.10", "listing: callers of the two stock targets (informational)", "no EPS_LISTING")
    else:
      self.ok("3.10", "listing: callers of the two stock targets (informational: other callers would stay stock)",
              "; ".join(f"{v:#x} called from {calls.get(v, [])}" for v in (C.LKAS_OUTPUT, C.SEED_HOOK_STOCK)))
    ranges = [(CAVE_GAP_LO, CAVE_FLASH_END), RAM_BLOCK]
    r = S.scan_refs(st, ranges, aligns=(4, 2, 1))
    self.stock_scan = r
    got4 = {a: v for a, v in r["word4"]}
    want4 = {a: v for a, (v, _) in PINNED_WORDS.items()}
    self.need(got4 == want4, "3.2", "aligned words naming the cave flash/RAM range are exactly the 3 pinned WP0 words",
              lambda: f"got {{{', '.join(f'{a:#x}: {v:#x}' for a, v in sorted(got4.items()))}}}",
              lambda: "; ".join(f"{a:#x}={v:#x} ({PINNED_WORDS[a][1]})" for a, v in sorted(got4.items())))
    got = {(k, a): v for k in ("word2", "movi20") for a, v in r[k]}
    got.update({("branch", a): t for a, h, t in r["branch"]})
    want = {k: v for k, (v, _) in PINNED_NONREFS.items()}
    self.need(got == want, "3.3", "brute-force movi20/movi20s, branch/mova and 2-aligned word hits are exactly the "
              "pinned non-references", f"got {sorted((k, hex(a), hex(v)) for (k, a), v in got.items())}",
              f"{len(got)} pinned, none an instruction or literal")
    # the listing must have no instruction starting at a pinned non-reference, and no annotation into the ranges
    listing = self.listing_starts()
    if listing is None:
      self.skip("3.4", "no listed instruction starts at a pinned non-reference", "no EPS_LISTING")
      self.skip("3.5", "no listing annotation names the cave flash or RAM block", "no EPS_LISTING")
    else:
      bad = [hex(a) for (k, a) in PINNED_NONREFS if k != "word2" and a in listing]
      self.need(not bad, "3.4", "no listed instruction starts at a pinned non-reference", f"{bad}")
      ann = self.listing_annotations(ranges)
      self.need(not ann, "3.5", "no listing annotation (READ/WRITE/DATA/PARAM/jump/call) names the cave flash or RAM "
                "block", f"{ann[:10]}", f"{len(listing)} listed instructions")
    self.ok("3.6", "byte-aligned 32-bit windows naming the ranges (informational: SH-2A loads need natural alignment)",
            f"{len(r['word1'])} windows, none 2-aligned")
    # F188 handler: nothing else references its bytes
    win = S.scan_refs(st, [(F188_HANDLER + 1, 0x37F6C)], aligns=(4,))
    if listing is None:   # without a listing the decode hits cannot be told from data; 3.7 keeps its other parts
      self.skip("3.7L", "did_F188 decode hits are not listed instructions", "no EPS_LISTING")
    real = [x for k in ("movi20", "branch") for x in win[k] if listing is not None and x[0] in listing]
    data_hits = [x for k in ("movi20", "branch") for x in win[k] if listing is None or x[0] not in listing]
    rec = st[F188_DID_REC:F188_DID_REC + 16]
    hd = S.find_all(st, struct.pack(">I", F188_HANDLER))
    self.need(not win["word4"] and not real and rec[:4] == bytes.fromhex("f1880018") and S.u32(rec, 12) == F188_HANDLER
              and hd == [F188_DID_REC + 12], "3.7",
              "did_F188 0x37ED0 is reached only through DID table record 0x43334 (F188, 24 bytes); no literal word, "
              "listed movi20 or listed branch names a byte inside it", f"{win} {rec.hex()} {hd}",
              f"{len(data_hits)} brute-force decode hit(s) at non-instruction addresses "
              f"{[hex(x[0]) for x in data_hits]} (literal pool data)")
    self.cal_range_refs()
    # revision 3.3 (V5.3): the second cave region 0x5B1CC-0x5BFFF (builder/region_checks.py): 3.11-3.13, 3.12L, 3.13L,
    # 3.5b, 3.9Lb; a missing listing / data-reference file is a SKIP here (a car build refuses)
    import region_checks as RC
    for cid, nm, res, det in RC.stock_checks(st, C, self.a.listing or None, self.a.datarefs or None):
      (self.ok if res == "PASS" else self.skip if res == "SKIP" else self.fail)(cid, nm, det)

  def cal_range_refs(self):
    """3.8: stock references into the calibration block [CAL_ADDR, CAL_ADDR + CAL_LENGTH), from the scan of 3.2/3.3."""
    C, r = self.C, self.stock_scan
    lo, hi = C.CAL_ADDR, C.CAL_ADDR + C.CAL_LENGTH
    hits = {(k, a): v for k in ("word4", "word2", "movi20") for a, v in r[k] if lo <= v < hi}
    hits.update({("branch", a): t for a, h, t in r["branch"] if lo <= t < hi})
    pinned = {("word4", a): v for a, (v, _) in PINNED_WORDS.items() if lo <= v < hi}
    pinned.update({k: v for k, (v, _) in PINNED_NONREFS.items() if lo <= v < hi})
    self.need(hits == pinned, "3.8", f"stock words/movi20/branches naming the calibration block "
              f"{lo:#x}-{hi - 1:#x} are only pinned non-references", lambda: f"{sorted((k, hex(a), hex(v)) for (k, a), v in hits.items())}",
              lambda: ("none" if not hits else "; ".join(f"{a:#x}={v:#x} (offset {v - lo:#x} in the block; {PINNED_WORDS[a][0] == v and PINNED_WORDS[a][1] if k == 'word4' else PINNED_NONREFS[(k, a)][1]})"
                                                     for (k, a), v in sorted(hits.items()))))

  def listing_starts(self):
    if hasattr(self, "_lst"):
      return self._lst
    if not self.a.listing:
      self._lst = None
      return None
    out = set()
    with open(self.a.listing) as f:
      for line in f:
        t = line.split("\t", 1)[0]
        try:
          out.add(int(t, 16))
        except ValueError:
          pass
    self._lst = out
    return out

  def listing_annotations(self, ranges):
    import re
    pat = re.compile(r"(READ|WRITE|DATA|PARAM|COMPUTED_CALL|COMPUTED_JUMP|CONDITIONAL_JUMP|UNCONDITIONAL_JUMP|"
                     r"UNCONDITIONAL_CALL|READ_WRITE):([0-9a-f]{8})")
    hits = []
    with open(self.a.listing) as f:
      for line in f:
        for m in pat.finditer(line):
          v = int(m.group(2), 16)
          if any(lo <= v < hi for lo, hi in ranges):
            hits.append(line.strip())
    return hits

  # step 4 -----------------------------------------------------------------------------------------------------------
  def step4_cave(self):
    self.log("step 4: cave binary")
    C, d = self.C, self.a.cave_dir
    bin_p, elf_p = os.path.join(d, "cave.bin"), os.path.join(d, "cave.elf")
    for p in (bin_p, elf_p):
      if not os.path.isfile(p):
        self.fail("4.0", "cave build files present", f"missing {p}")
    blob, elfb = open(bin_p, "rb").read(), open(elf_p, "rb").read()
    self.cave_sha, self.elf_sha = sha(blob), sha(elfb)
    shp = os.path.join(d, "cave.sha256")
    if os.path.isfile(shp):
      rec = {ln.split()[1]: ln.split()[0] for ln in open(shp) if len(ln.split()) == 2}
      self.need(rec.get("cave.bin") == self.cave_sha and rec.get("cave.elf") == self.elf_sha, "4.1",
                "cave.bin / cave.elf match the build's own cave.sha256", f"{rec} vs {self.cave_sha} {self.elf_sha}",
                f"cave.bin {self.cave_sha}")
    else:
      self.ok("4.1", "cave.sha256 absent: hashes recorded only", self.cave_sha)
    if self.a.cave_sha256 and self.a.cave_sha256 != self.cave_sha:
      self.fail("4.1b", "cave.bin SHA256 equals --cave-sha256", f"{self.cave_sha} != {self.a.cave_sha256}")
    try:
      elf = S.read_elf(elfb)
    except S.ElfError as e:
      self.fail("4.2", "cave.elf parses", str(e))
    secs, syms = elf["sections"], elf["symbols"]
    self.need(elf["machine"] == 42, "4.2", "cave.elf is ELF32 big-endian SuperH", f"machine {elf['machine']}",
              f"e_flags {elf['flags']:#x}")
    alloc = {n: s for n, s in secs.items() if s[4] & 2 and s[1] > 0}           # SHF_ALLOC, non-empty
    # V5.3: cave.elf is one link over both regions; its region-2 sections (4.31b) are allowed under 3.3 only
    r2_secs = {n for n, s_ in alloc.items() if self.rev33 and CR.R2_ORG <= s_[0] and s_[0] + s_[1] <= CR.R2_END}
    # V6: cave.elf also links region 3 (its sections inside R3_ORG..<R3_END), under a V6 spec only
    r3_secs = {n for n, s_ in alloc.items() if self.rev6 and self.l6["R3_ORG"] <= s_[0] and s_[0] + s_[1] <= CR.R3_END}
    r4_secs = {n for n, s_ in alloc.items() if self.rev6 and self.is_r4(n, s_)}      # region 4: its one section, by name and place
    # V6: region 1's tail, by its name: exactly .text1t, code, from cave_regions.R1T_ORG and ending at R1T_END at the latest
    t_ = alloc.get(R1T_SECTION) if self.rev6 else None
    tail_ok = t_ is not None and t_[0] == CR.R1T_ORG and t_[0] + t_[1] <= CR.R1T_END and t_[3] == 1 and t_[4] & 4 != 0
    self.need(set(alloc) - r2_secs - r3_secs - r4_secs == {".text", ".rodata"} | ({R1T_SECTION} if self.rev6 else set())
              and (tail_ok or not self.rev6), "4.3", "only .text and .rodata are allocated (no .data/.bss)"
              + (f" in region 1; V5.3: plus region-2 sections inside 0x{CR.R2_ORG:X}-0x{CR.R2_END - 1:X}" if self.rev33 else "")
              + (f"; V6: plus region-3 sections inside R3_ORG..0x{CR.R3_END - 1:X}, and region 1's tail {R1T_SECTION} (code, at "
                 f"0x{CR.R1T_ORG:X}, below 0x{CR.R1T_END:X}), and region 4's {CR.R4_SECTION}" if self.rev6 else ""),
              lambda: f"{sorted(alloc)}" + (f"; {R1T_SECTION} {t_ and (hex(t_[0]), hex(t_[0] + t_[1]))}" if self.rev6 else ""),
              ", ".join(sorted(alloc)))
    self.cave_r2_secs = {n: alloc[n] for n in r2_secs}
    self.cave_r3_secs = {n: alloc[n] for n in r3_secs}
    tx, ro = secs[".text"], secs[".rodata"]
    entry = syms.get("cave_entry")
    self.need(entry == C.CAVE_START == tx[0] == 0x4BB00, "4.4", "cave_entry = .text start = 0x4BB00 = consts.CAVE_START",
              lambda: f"cave_entry {entry}, .text {tx[0]:#x}", lambda: f"{tx[0]:#x}")
    ro_end = end = ro[0] + ro[1]
    if self.rev6:                # the code and rodata are as long as they were; erased bytes; the tail ends cave.bin
      end = t_[0] + t_[1]
    self.need(tx[0] + tx[1] <= ro[0] and len(blob) == end - tx[0] and (not self.rev6 or (
              ro_end - tx[0] == CR.R1_CODE_LEN and ro_end <= t_[0])), "4.5",
              "cave.bin spans .text start to .rodata end" + (f" (cave_regions.R1_CODE_LEN {CR.R1_CODE_LEN} bytes), erased bytes "
              f"and {R1T_SECTION} to its end" if self.rev6 else ""),
              lambda: f"bin {len(blob)}, sections {tx[0]:#x}+{tx[1]:#x}, {ro[0]:#x}+{ro[1]:#x}" + (f", {t_[0]:#x}+{t_[1]:#x}" if self.rev6 else ""))
    img = bytearray(b"\xff" * len(blob))
    img[0:tx[1]] = elfb[tx[2]:tx[2] + tx[1]]
    img[ro[0] - tx[0]:ro[0] - tx[0] + ro[1]] = elfb[ro[2]:ro[2] + ro[1]]
    if self.rev6:
      img[t_[0] - tx[0]:end - tx[0]] = elfb[t_[2]:t_[2] + t_[1]]
    self.need(bytes(img) == blob, "4.6", "cave.bin equals the ELF .text + 0xFF gap + .rodata"
              + (f" + 0xFF gap + {R1T_SECTION}" if self.rev6 else "") + ", byte for byte",
              "cave.bin differs from its ELF", f"{len(blob)} bytes")
    cal_end = C.CAL_ADDR + C.CAL_LENGTH
    self.need(0x4BB00 < C.CAL_ADDR and C.CAL_ADDR % 4 == 0 and cal_end <= CAVE_FLASH_END and end <= C.CAL_ADDR,
              "4.7", "cave end <= calibration start, calibration inside 0x4BB00-0x4FFFF, 4-aligned",
              f"cave end {end:#x}, cal {C.CAL_ADDR:#x}..{cal_end:#x}",
              f"cave 0x4BB00..{end - 1:#x} ({len(blob)} bytes), {C.CAL_ADDR - end} bytes free before cal {C.CAL_ADDR:#x}")
    self.cave_blob, self.cave_elf, self.cave_elf_bytes = blob, elf, elfb
    self.text, self.rodata = (tx[0], tx[0] + tx[1]), (ro[0], ro_end)
    self.r1t = (t_[0], end) if self.rev6 else None       # V6: region 1's tail [lo, hi)
    self.r1_end = end                                    # the end of cave.bin (V5.3: rodata's end)
    self.cave_region2()
    self.cave_region3()            # V6
    self.cave_region4()
    self.cave_tail()               # V6
    self.cave_provenance()
    self.cave_static_checks()
    self.cave_tool_checks()

  def is_r4(self, n, s_):
    """Region 4's section: by its name, starting at R4_ORG, ending at R4_END at the latest, code, PROGBITS. Anything else stays in the list it came from and is refused there."""
    return self.rev6 and n == CR.R4_SECTION and s_[0] == CR.R4_ORG and s_[0] + s_[1] <= CR.R4_END and s_[3] == 1 and s_[4] & 4 != 0

  def cave_region2(self):
    """4.30-4.35 (V5.3): region 2 consumed by path and hash-checked like cave.bin. Spec 3.3 needs cave2.bin, cave2.elf
    (region 2's own link), cave_r1.elf (region 1's own link: the V5.2 ELF, unpatched) and regions.json; cave.elf is the
    one link over both regions, call literals patched. A 3.2 build (no REV33, or --rev32) refuses them. Sets self.r2 =
    None or {"blob", "elf", "sha", "elf_sha", "code": (lo, hi), "rodata": (lo, hi), "syms"}."""
    C, d = self.C, self.a.cave_dir
    p2, pe2, pj, pr1 = (os.path.join(d, f) for f in ("cave2.bin", "cave2.elf", "regions.json", "cave_r1.elf"))
    self.r2 = None
    if not self.rev33:
      self.need(not os.path.isfile(p2), "4.30", "V5.2 layout: no region 2 (cave2.bin absent from the cave build)",
                f"{p2} present but the spec is not revision 3.3 (or --rev32)", "single region")
      self.need(not CR._r2_words(self.cave_blob), "4.33", "V5.2 layout: no word of region 1 names the region-2 window",
                lambda: f"{[(hex(a), hex(v)) for a, v in CR._r2_words(self.cave_blob)]}", "none")
      return
    for p_ in (p2, pe2, pj, pr1):
      if not os.path.isfile(p_):
        self.fail("4.30", "spec 3.3: region-2 build files present (cave2.bin, cave2.elf, cave_r1.elf, regions.json)",
                  f"missing {p_}")
    b2, e2 = open(p2, "rb").read(), open(pe2, "rb").read()
    sha2, esha2 = sha(b2), sha(e2)
    rj = json.load(open(pj))
    shp = os.path.join(d, "cave.sha256")
    rec = {ln.split()[1]: ln.split()[0] for ln in open(shp) if len(ln.split()) == 2} if os.path.isfile(shp) else {}
    r1elf_b = open(pr1, "rb").read()
    rec_bad = {k: v for k, v in (("cave2.bin", sha2), ("cave2.elf", esha2), ("cave_r1.elf", sha(r1elf_b)))
               if k in rec and rec[k] != v}
    regs_j = [(CR.R1_ORG, self.cave_blob), (CR.R2_ORG, b2)]
    p3 = os.path.join(d, "cave3.bin")
    if self.rev6 and os.path.isfile(p3):   # V6: regions.json names three files; 4.40 refuses a missing cave3.bin
      regs_j.append((self.l6["R3_ORG"], open(p3, "rb").read()))
      p4 = os.path.join(d, "cave4.bin")
      if not os.path.isfile(p4):
        self.fail("4.45", "V6: region 4's file present (cave4.bin)", f"missing {p4}")
      regs_j.append((CR.R4_ORG, open(p4, "rb").read()))
    try:
      CR._check_regions_json(rj, regs_j, "cave.bin", "cave2.bin", *(["cave3.bin"] if len(regs_j) > 2 else []))
      rj_err = None
    except CR.CaveRegionError as e:
      rj_err = str(e)
    if self.a.cave2_sha256 and self.a.cave2_sha256 != sha2:
      self.fail("4.30b", "cave2.bin SHA256 equals --cave2-sha256", f"{sha2} != {self.a.cave2_sha256}")
    self.need(rj_err is None and not rec_bad, "4.30", "region 2: regions.json names cave.bin at 0x4BB00 and cave2.bin at "
              f"0x{CR.R2_ORG:X} by sha256 (and cave.sha256, where it lists cave2.*)", f"{rj_err} {rec_bad}",
              f"cave2.bin {sha2}, cave2.elf {esha2}")
    try:
      elf2 = S.read_elf(e2)
    except S.ElfError as e:
      self.fail("4.31", "cave2.elf parses", str(e))
    alloc = sorted((s_[0], s_[0] + s_[1], n, s_) for n, s_ in elf2["sections"].items() if s_[4] & 2 and s_[1] > 0 and not self.is_r4(n, s_))
    ok31 = (elf2["machine"] == 42 and alloc and alloc[0][0] == CR.R2_ORG and alloc[-1][1] <= CR.R2_END
            and all(a[1] <= b[0] for a, b in zip(alloc, alloc[1:])) and all(s_[3] == 1 for _, _, _, s_ in alloc))
    self.need(ok31, "4.31", "cave2.elf: ELF32 big-endian SuperH; its allocated sections are PROGBITS (no .data/.bss), "
              f"disjoint, start at 0x{CR.R2_ORG:X} and end at or below 0x{CR.R2_END:X}", lambda: f"machine {elf2['machine']}, sections "
              f"{[(n, hex(lo), hex(hi)) for lo, hi, n, _ in alloc]}",
              lambda: ", ".join(f"{n} {lo:#x}..{hi - 1:#x}" for lo, hi, n, _ in alloc))
    def image_of(eb, secs_, lo0, n):
      out = bytearray(b"\xff" * n)
      for lo, sz, off in secs_:
        out[lo - lo0:lo - lo0 + sz] = eb[off:off + sz]
      return bytes(out)
    img2 = image_of(e2, [(lo, hi - lo, s_[2]) for lo, hi, n, s_ in alloc], CR.R2_ORG, alloc[-1][1] - CR.R2_ORG)
    comb = image_of(self.cave_elf_bytes, [(s_[0], s_[1], s_[2]) for s_ in self.cave_r2_secs.values()], CR.R2_ORG, len(b2))
    self.need(bytes(img2) == b2 and comb == b2 and self.cave_r2_secs, "4.32", "cave2.bin equals cave2.elf's allocated "
              "sections with 0xFF gaps, and the region-2 sections of the combined cave.elf, byte for byte",
              f"cave2.bin {len(b2)} bytes: cave2.elf {bytes(img2) == b2}, cave.elf {comb == b2}", f"{len(b2)} bytes")
    # region 1's own link (V5.2, unpatched)
    try:
      r1elf = S.read_elf(r1elf_b)
    except S.ElfError as e:
      self.fail("4.34", "cave_r1.elf parses", str(e))
    rs = r1elf["sections"]
    ralloc = {n for n, s_ in rs.items() if s_[4] & 2 and s_[1] > 0}
    if ralloc != {".text", ".rodata"} or (rs[".text"][0], rs[".rodata"][0] + rs[".rodata"][1]) != self.text[:1] + self.rodata[1:]:
      self.fail("4.34", "cave_r1.elf has exactly .text and .rodata spanning cave.bin's range", f"{sorted(ralloc)}")
    self.cave_r1_img = image_of(r1elf_b, [(rs[k][0], rs[k][1], rs[k][2]) for k in (".text", ".rodata")],
                                self.text[0], self.rodata[1] - self.text[0])
    r1_code = self.cave_blob[:len(self.cave_r1_img)]      # V6: without the tail, which cave_r1.elf does not have (4.36)
    syms2 = {k: v for k, v in elf2["symbols"].items() if CR.R2_ORG <= v < CR.R2_END}
    symsc = self.cave_elf["symbols"]
    syms1 = r1elf["symbols"]
    lit_rows, bad = [], []
    jlits = {k.lower(): v for k, v in rj.get("literals", {}).items()}
    # the one list: cave_regions.r2_lits (V5.3: its 17); V6's own are 4.43's
    for la, (oldn, oldv, newn) in sorted((k, v) for k, v in CR.r2_lits(C).items() if k not in CR.v6_lits(C)):
      o = la - self.text[0]
      ev = S.u32(self.cave_r1_img, o) if 0 <= o and o + 4 <= len(self.cave_blob) else None
      bv = S.u32(self.cave_blob, o) if ev is not None else None
      sv = syms2.get("_" + newn, syms2.get(newn))
      svc = symsc.get("_" + newn, symsc.get(newn))
      s1 = syms1.get("_" + oldn, syms1.get(oldn))
      jl = jlits.get(f"0x{la:x}", {})
      jold, jnew = (int(jl[k], 16) if isinstance(jl.get(k), str) else jl.get(k) for k in ("old", "new"))
      lit_rows.append(f"{la:#x}: {oldn} {oldv:#x} -> {newn} {bv if bv is None else hex(bv)}")
      if not (ev == oldv == s1 and bv == sv == svc and sv is not None and jold == oldv and jnew == bv):
        bad.append(f"{la:#x}: cave_r1.elf {ev}, {oldn} {s1}, cave.bin {bv}, {newn} {sv} (cave.elf {svc}), regions.json {jl}")
    diff_at = sorted({(CR.R1_ORG + i) & ~3 for i in range(len(r1_code)) if r1_code[i] != self.cave_r1_img[i]})
    # the build's literal set: region 2's and V6's (checked in 4.43), both from cave_regions
    lit_set = set(CR.r2_lits(C)) | set(CR.v6_lits(C))
    if not set(diff_at) <= lit_set:
      bad.append(f"cave.bin differs from cave_r1.elf outside the call literals: {[hex(a) for a in diff_at]}")
    if not self.rev6:
      try:
        CR.check_regions([(CR.R1_ORG, self.cave_blob), (CR.R2_ORG, b2)], C, syms2=syms2, strict=True)
      except CR.CaveRegionError as e:
        bad.append(str(e))
    # V6: under a V6 spec check_regions runs over all three regions in 4.43 (cave_region3), which refuses a missing
    # region 3; region 2's literal rows above are the same
    self.need(not bad, "4.33", "region-1 call literals: cave_r1.elf (region 1's own link) holds the V5.2 targets "
              "(fw_tick_body, frame_slow), cave.bin the region-2 symbols (cave2.elf and cave.elf agree) as regions.json "
              "says; cave.bin differs from cave_r1.elf only there; no other word of region 1 names region 2",
              lambda: "; ".join(bad), "; ".join(lit_rows))
    # was: self.need(sha(self.cave_r1_img) == R1_V52_SHA256, "4.34", "region 1 is the V5.2 cave: cave_r1.elf's image
    #      sha256 is " f"{R1_V52_SHA256[:16]}...", f"{sha(self.cave_r1_img)}", R1_V52_SHA256)
    bo = R1_BAND_AT - CR.R1_ORG; r1 = bytes(self.cave_r1_img); band = struct.unpack_from(">6i", r1, bo - 16)
    self.need(band == R1_BAND_TABLE, "4.34c", f"the self-check's band at {R1_BAND_AT - 16:#x} is {R1_BAND_TABLE}: V5.2's but for {R1_BAND_V6} at 80 km/h", f"{band}", str(band))
    back = r1[:bo] + struct.pack(">i", R1_BAND_V52) + r1[bo + 4:]
    self.need(sha(back) == R1_V52TK_SHA256, "4.34", "region 1 is the V5.2 cave with V5.3's tk_count and the one band word: with "
              f"{R1_BAND_V52} put back at {R1_BAND_AT:#x} cave_r1.elf's image sha256 is {R1_V52TK_SHA256[:16]}...", f"{sha(back)}", R1_V52TK_SHA256)
    pr = os.path.join(d, "cave_v52ref.bin")
    ref = open(pr, "rb").read() if os.path.isfile(pr) else b""
    tkd = [CR.R1_ORG + i for i in range(min(len(ref), len(self.cave_r1_img))) if ref[i] != self.cave_r1_img[i]]
    bd = [a for a in tkd if R1_BAND_AT <= a < R1_BAND_AT + 4]; tkd = [a for a in tkd if a not in bd]
    self.need(sha(ref) == R1_V52_SHA256 and len(ref) == len(self.cave_r1_img) and len(tkd) == R1_TK_BYTES
              and all(R1_TK_SPAN[0] <= a < R1_TK_SPAN[1] for a in tkd) and bd == [R1_BAND_AT + 3], "4.34b",
              f"cave_v52ref.bin is the V5.2 cave ({R1_V52_SHA256[:16]}...) and region 1 differs from it in exactly "
              f"{R1_TK_BYTES} bytes, all inside tk_count {R1_TK_SPAN[0]:#x}..{R1_TK_SPAN[1] - 1:#x}, and the band word's last byte",
              lambda: f"ref {sha(ref)[:16]}, {len(tkd)} bytes {[hex(a) for a in tkd[:8]]}, band {[hex(a) for a in bd]}", f"{len(tkd)} + {len(bd)} bytes")
    pv = os.path.join(d, "cave_v52.bin")
    if os.path.isfile(pv):
      self.need(open(pv, "rb").read() == self.cave_r1_img, "4.35", "cave_v52.bin equals cave_r1.elf's image",
                "differs", sha(self.cave_r1_img))
    code = [(lo, hi) for lo, hi, n, s_ in alloc if s_[4] & 4]           # SHF_EXECINSTR
    ro = [(lo, hi) for lo, hi, n, s_ in alloc if not s_[4] & 4]
    if len(code) != 1 or len(ro) > 1 or code[0][0] != CR.R2_ORG or (ro and ro[0][0] < code[0][1]):
      self.fail("4.31", f"cave2.elf: one code section at 0x{CR.R2_ORG:X}, then at most one rodata section",
                f"code {code}, rodata {ro}")
    self.r2 = {"blob": b2, "elf": elf2, "elf_bytes": e2, "sha": sha2, "elf_sha": esha2, "code": code[0],
               "rodata": (ro[0][0], ro[0][1]) if ro else None, "syms": syms2}

  def cave_region3(self):
    """V6, 4.40-4.44: region 3 consumed by path and hash-checked like region 2. A V6 spec needs cave3.bin and
    cave3.elf (region 3's own link) beside the region-2 files; cave.elf links all three regions. A spec without REV6
    refuses a cave build carrying cave3.bin. Sets self.r3 = None or {"blob", "elf", "sha", "elf_sha", "code", "rodata",
    "syms"}."""
    C, d = self.C, self.a.cave_dir
    p3, pe3 = os.path.join(d, "cave3.bin"), os.path.join(d, "cave3.elf")
    self.r3 = None
    if not self.rev6:
      if os.path.isfile(p3):         # no PASS line on a V5.3 build (its outputs stay as before); a stray cave3.bin refuses
        self.fail("4.40", "V5.3 layout: no region 3 (cave3.bin absent from the cave build)",
                  f"{p3} present but the spec is not V6 (--v6 / V6=1)")
      return
    for p_ in (p3, pe3):
      if not os.path.isfile(p_):
        self.fail("4.40", "V6: region-3 build files present (cave3.bin, cave3.elf)", f"missing {p_}")
    b3, e3 = open(p3, "rb").read(), open(pe3, "rb").read()
    sha3, esha3 = sha(b3), sha(e3)
    shp = os.path.join(d, "cave.sha256")
    rec = {ln.split()[1]: ln.split()[0] for ln in open(shp) if len(ln.split()) == 2} if os.path.isfile(shp) else {}
    rec_bad = {k: v for k, v in (("cave3.bin", sha3), ("cave3.elf", esha3)) if rec.get(k) != v}
    if self.a.cave3_sha256 and self.a.cave3_sha256 != sha3:
      self.fail("4.40b", "cave3.bin SHA256 equals --cave3-sha256", f"{sha3} != {self.a.cave3_sha256}")
    org = self.l6["R3_ORG"]
    self.need(not rec_bad, "4.40", f"region 3: cave3.bin / cave3.elf match cave.sha256 (regions.json names cave3.bin at "
              f"{org:#x} by sha256: 4.30)", f"{rec_bad} vs {rec.get('cave3.bin')} {rec.get('cave3.elf')}",
              f"cave3.bin {sha3}, cave3.elf {esha3}")
    try:
      elf3 = S.read_elf(e3)
    except S.ElfError as e:
      self.fail("4.41", "cave3.elf parses", str(e))
    # region 1's tail is compiled and linked with region 3: cave3.elf holds it as .text1t, taken out by name (and by place:
    # under another address it stays in the list and 4.41 refuses it); its bytes are compared in 4.36
    self.r3_tail = elf3["sections"].get(R1T_SECTION)
    self.r3_elf = elf3
    is_tail = lambda n, s_: n == R1T_SECTION and s_[:2] == (self.r1t[0], self.r1t[1] - self.r1t[0])   # noqa: E731
    alloc = sorted((s_[0], s_[0] + s_[1], n, s_) for n, s_ in elf3["sections"].items() if s_[4] & 2 and s_[1] > 0 and not is_tail(n, s_))
    ok41 = (elf3["machine"] == 42 and alloc and alloc[0][0] == org and alloc[-1][1] <= CR.R3_END
            and all(a[1] <= b[0] for a, b in zip(alloc, alloc[1:])) and all(s_[3] == 1 for _, _, _, s_ in alloc))
    self.need(ok41, "4.41", f"cave3.elf: ELF32 big-endian SuperH; its allocated sections are PROGBITS (no .data/.bss), "
              f"disjoint, start at {org:#x} and end at or below 0x{CR.R3_END:X} (region 1's tail {R1T_SECTION} aside: 4.36)", lambda: f"machine {elf3['machine']}, sections "
              f"{[(n, hex(lo), hex(hi)) for lo, hi, n, _ in alloc]}",
              lambda: ", ".join(f"{n} {lo:#x}..{hi - 1:#x}" for lo, hi, n, _ in alloc))

    def image_of(eb, secs_, lo0, n):
      out = bytearray(b"\xff" * n)
      for lo, sz, off in secs_:
        out[lo - lo0:lo - lo0 + sz] = eb[off:off + sz]
      return bytes(out)
    img3 = image_of(e3, [(lo, hi - lo, s_[2]) for lo, hi, n, s_ in alloc], org, alloc[-1][1] - org)
    comb = image_of(self.cave_elf_bytes, [(s_[0], s_[1], s_[2]) for s_ in self.cave_r3_secs.values()], org, len(b3))
    self.need(img3 == b3 and comb == b3 and self.cave_r3_secs, "4.42", "cave3.bin equals cave3.elf's allocated sections "
              "with 0xFF gaps, and the region-3 sections of the combined cave.elf, byte for byte",
              f"cave3.bin {len(b3)} bytes: cave3.elf {img3 == b3}, cave.elf {comb == b3}", f"{len(b3)} bytes")
    syms3 = {k: v for k, v in elf3["symbols"].items() if org <= v < CR.R3_END}
    symsc = self.cave_elf["symbols"]
    p1 = os.path.join(d, "cave_r1.elf")
    syms1 = S.read_elf(open(p1, "rb").read())["symbols"]
    rj = json.load(open(os.path.join(d, "regions.json")))
    jl_r23, jl_t = ({k.lower(): v for k, v in rj.get(q, {}).items()} for q in ("literals", "tail_literals"))
    jlits = {**jl_r23, **jl_t}
    lits = CR.v6_lits(C)
    c_t = {k: v for k, v in symsc.items() if self.r1t[0] <= v < self.r1t[1]}
    s_t = {k: v for k, v in elf3["symbols"].items() if self.r1t[0] <= v < self.r1t[1]}
    rows, bad = [], []
    elf2_all = {k: v for k, v in self.r2["elf"]["symbols"].items() if CR.R2_ORG <= v < CR.R2_END or CR.R4_ORG <= v < CR.R4_END}
    b4 = open(os.path.join(d, "cave4.bin"), "rb").read()
    for la, (oldn, oldv, newn) in sorted(lits.items()):
      o = la - self.text[0]
      ev, bv = S.u32(self.cave_r1_img, o), S.u32(self.cave_blob, o)
      # each function is looked up in the region cave_regions puts it in, and nowhere else
      own, own_c = (s_t, c_t) if la in CR.V6_IN_R1T else (elf2_all, symsc) if la in CR.V6_IN_R2 or la in CR.V6_IN_R4 else (syms3, symsc)
      sv, svc = own.get("_" + newn, own.get(newn)), own_c.get("_" + newn, own_c.get(newn))
      s1 = syms1.get("_" + oldn, syms1.get(oldn))
      jl = jlits.get(f"0x{la:x}", {})
      jold, jnew = (int(jl[k], 16) if isinstance(jl.get(k), str) else jl.get(k) for k in ("old", "new"))
      rows.append(f"{la:#x}: {oldn} {oldv:#x} -> {newn} {bv:#x}")
      if not (ev == oldv == s1 and bv == sv == svc and sv is not None and jold == oldv and jnew == bv):
        bad.append(f"{la:#x}: cave_r1.elf {ev}, {oldn} {s1}, cave.bin {bv}, {newn} {sv} (cave.elf {svc}), regions.json {jl}")
    all_l = set(CR.r2_lits(C)) | set(lits)
    nl = len(all_l)
    if len(jlits) != nl or set(int(k, 16) for k in jlits) != all_l:
      bad.append(f"regions.json lists {len(jlits)} literals, the build declares {nl}")
    if set(jl_r23) & set(jl_t) or {int(k, 16) for k in jl_t} != set(lits) & set(CR.V6_IN_R1T):
      bad.append(f"regions.json tail_literals {sorted(jl_t)}, want {sorted(hex(a) for a in set(lits) & set(CR.V6_IN_R1T))}")
    try:
      CR.check_regions([(CR.R1_ORG, self.cave_blob), (CR.R2_ORG, self.r2["blob"]), (org, b3), (CR.R4_ORG, b4)], C,
                       syms2={**elf2_all, **syms3}, strict=True, r3=True)
    except CR.CaveRegionError as e:
      bad.append(str(e))
    self.need(not bad, "4.43", f"V6 literals ({len(lits)}; {nl} region-1 call literals in all): cave_r1.elf holds the V5.3 "
              "targets, cave.bin the symbols of region 3, region 2 (udiv24_v6) and region 1's tail (stage_clamp_v6) (the "
              "region's own ELF and cave.elf agree) as regions.json says; every region-1 "
              "word naming region 2, region 3 or the tail is a declared literal (cave_regions.check_regions, strict, three regions)",
              lambda: "; ".join(bad), "; ".join(rows))
    code = [(lo, hi) for lo, hi, n, s_ in alloc if s_[4] & 4]
    ro = [(lo, hi) for lo, hi, n, s_ in alloc if not s_[4] & 4]
    if len(code) != 1 or len(ro) > 1 or code[0][0] != org or (ro and ro[0][0] < code[0][1]):
      self.fail("4.41", f"cave3.elf: one code section at {org:#x}, then at most one rodata section", f"code {code}, rodata {ro}")
    self.need(len(b3) <= CR.R3_END - org and b3[-1:] != b"" and img3[:len(b3)] == b3, "4.44",
              f"cave3.bin fits the region-3 code window {org:#x}..0x{CR.R3_END - 1:X} (cal6 at 0x{CR.CAL6_ADDR:X} untouched)",
              f"{len(b3)} bytes", f"{len(b3)} of {CR.R3_END - org} bytes, {CR.R3_END - org - len(b3)} free")
    self.r3 = {"blob": b3, "elf": elf3, "elf_bytes": e3, "sha": sha3, "elf_sha": esha3, "code": code[0],
               "rodata": (ro[0][0], ro[0][1]) if ro else None, "syms": syms3}

  def cave_region4(self):
    """4.45 (V6): region 4, compiled and linked with region 2: cave4.bin at R4_ORG. cave4.bin, cave2.elf's and cave.elf's R4_SECTION are one; it has only code and only the
    function starts cave2.elf names there; region 1's words 0x4E110 and 0x4E120 alone name it (the words against their symbols: 4.43); the run is erased in stock and its first 16 bytes stay so."""
    self.r4 = None
    if not self.rev6:
      return
    b4 = open(os.path.join(self.a.cave_dir, "cave4.bin"), "rb").read()
    sect = lambda eb, e: next(((s_[0], eb[s_[2]:s_[2] + s_[1]]) for n, s_ in e["sections"].items() if self.is_r4(n, s_)), None)   # noqa: E731
    bad = []
    for what, got in (("cave2.elf", sect(self.r2["elf_bytes"], self.r2["elf"])), ("cave.elf", sect(self.cave_elf_bytes, self.cave_elf))):
      if got != (CR.R4_ORG, b4):
        bad.append(f"{what} holds another region 4 than cave4.bin")
    sy = [{k: v for k, v in e["symbols"].items() if CR.R4_WINDOW[0] <= v < CR.R4_WINDOW[1] and not k.isupper()} for e in (self.r2["elf"], self.cave_elf)]
    if sy[0] != sy[1] or not sy[0] or min(sy[0].values()) != CR.R4_ORG:
      bad.append(f"symbols in region 4: cave2.elf {sy[0]}, cave.elf {sy[1]}")
    st = self.stock
    if any(x != 0xFF for x in st[CR.R4_WINDOW[0]:CR.R4_WINDOW[1]]) or st[CR.R4_WINDOW[0] - 1] == 0xFF or not (SUM[0] <= CR.R4_WINDOW[0] and CR.R4_WINDOW[1] <= SUM[1]):
      bad.append("stock's run 0x479E0-0x47FFF is not erased, or not inside SUM-16")
    if not 0 < len(b4) <= CR.R4_END - CR.R4_ORG:
      bad.append(f"{len(b4)} bytes")
    self.need(not bad, "4.45", f"region 4: cave4.bin at {CR.R4_ORG:#x}, ending at or below {CR.R4_END:#x}; cave4.bin, cave2.elf and cave.elf hold the same bytes and symbols; "
              "stock erased there, inside SUM-16, 16 bytes before it stay erased", lambda: "; ".join(bad), f"{len(b4)} bytes, {CR.R4_END - CR.R4_ORG - len(b4)} free; {sha(b4)}")
    self.r4 = {"blob": b4, "sha": sha(b4), "code": (CR.R4_ORG, CR.R4_ORG + len(b4)), "syms": sy[0]}

  def r4_fstarts(self):
    return sorted(set(self.r4["syms"].values())) if getattr(self, "r4", None) else []

  def cave_tail(self):
    """4.36 (V6): region 1's tail, consumed by path and hash-checked like the regions: cave1t.bin at cave_regions.R1T_ORG,
    stage_clamp_v6 and nothing else. The four copies of its bytes (cave1t.bin, cave.bin, cave3.elf, cave.elf) are one,
    regions.json names it (function, place, length, sha256, end) and the code before it (length, sha256), the bytes between
    are erased, and region 1's word 0x4E114 alone names it (the word itself against its symbol: 4.43)."""
    if not self.rev6:
      return
    d, (lo, hi) = self.a.cave_dir, self.r1t
    p1 = os.path.join(d, "cave1t.bin")
    if not os.path.isfile(p1):
      self.fail("4.36", "V6: region 1's tail present (cave1t.bin)", f"missing {p1}")
    b1, rj = open(p1, "rb").read(), json.load(open(os.path.join(d, "regions.json")))
    sect = lambda eb, s_: None if s_ is None else (s_[0], eb[s_[2]:s_[2] + s_[1]])   # noqa: E731
    n = self.rodata[1] - self.text[0]
    bad = []
    if not b1 or lo != CR.R1T_ORG or lo + len(b1) > CR.R1T_END:
      bad.append(f"cave1t.bin {len(b1)} bytes at {lo:#x} leaves {CR.R1T_ORG:#x}..<{CR.R1T_END:#x}")
    for what, got in (("cave.bin", (lo, self.cave_blob[lo - self.text[0]:])), ("cave.elf", sect(self.cave_elf_bytes, self.cave_elf["sections"].get(R1T_SECTION))),
                      ("cave3.elf", sect(self.r3["elf_bytes"], self.r3_tail))):
      if got != (lo, b1):
        bad.append(f"{what} holds another tail than cave1t.bin" + ("" if got is None else f" ({len(got[1])} bytes at {got[0]:#x}, sha256 {sha(got[1])[:16]})"))
    want = {"function": R1T_FUNCTION, "org": lo, "length": len(b1), "sha256": sha(b1), "end_limit": CR.R1T_END}
    if rj.get("tail") != want:
      bad.append(f"regions.json tail {rj.get('tail')}, want {want}")
    r1 = next((r for r in rj.get("regions", []) if r.get("name") == "r1"), {})
    want = {"code_length": n, "code_sha256": sha(self.cave_blob[:n])}
    if {k: r1.get(k) for k in want} != want or n != CR.R1_CODE_LEN:
      bad.append(f"regions.json r1 {({k: r1.get(k) for k in want})}, want {want}")
    if any(x != 0xFF for x in self.cave_blob[n:lo - self.text[0]]):
      bad.append("the bytes between region 1's code and its tail are not erased")
    for what, sy in (("cave.elf", self.cave_elf["symbols"]), ("cave3.elf", self.r3["elf"]["symbols"])):
      got = {k: v for k, v in sy.items() if lo <= v < hi}
      if got != {"_" + R1T_FUNCTION: lo}:
        bad.append(f"{what} symbols in the tail {got}, want _{R1T_FUNCTION} at {lo:#x} alone")
    try:
      CR.check_tail(self.cave_blob, strict=True)
    except CR.CaveRegionError as e:
      bad.append(str(e))
    self.need(not bad, "4.36", f"region 1's tail: {R1T_FUNCTION} alone at {CR.R1T_ORG:#x}, ending at or below {CR.R1T_END:#x}; "
              "cave1t.bin, cave.bin, cave3.elf and cave.elf hold the same bytes; regions.json names it and the code before it "
              "by sha256; erased bytes between; only 0x4E114 names it (cave_regions.check_tail, strict)", lambda: "; ".join(bad),
              f"{len(b1)} bytes, {lo:#x}..{hi - 1:#x}, {CR.R1T_END - hi} free below {CR.R1T_END:#x}; cave1t.bin {sha(b1)}")

  def r1t_fstarts(self):
    """V6: the function starts in region 1's tail ([] without one)."""
    return sorted({v for v in self.cave_elf["symbols"].values() if self.r1t and self.r1t[0] <= v < self.r1t[1]})

  def r1t_blob(self):
    return self.cave_blob[self.r1t[0] - self.text[0]:]

  def r3_fstarts(self):
    """V6: the function starts of region 3's code section."""
    c0, c1 = self.r3["code"]
    return sorted({v for k, v in self.r3["syms"].items() if c0 <= v < c1 and not k.isupper()})

  def r2_fstarts(self):
    """V5.3: the function starts of region 2's code section (cave2.elf / cave2.nm symbols)."""
    c0, c1 = self.r2["code"]
    return sorted({v for k, v in self.r2["syms"].items() if c0 <= v < c1 and not k.isupper()})

  def cave_provenance(self):
    """4.20 / 4.21: the cave was generated from the very spec this build loads. The firmware build records the spec's
    consts.py sha256 in its generated header (cave/src/gen_consts.h, written by firmware/gen/gen_consts.py); the
    header's layout constants must also equal the loaded consts."""
    import re
    C = self.C
    cands = [os.path.join(self.a.cave_dir, "src", "gen_consts.h"), os.path.join(self.a.cave_dir, "gen_consts.h")]
    hp = next((p_ for p_ in cands if os.path.isfile(p_)), None)
    if hp is None:
      self.fail("4.20", "cave build records its spec (src/gen_consts.h)", f"none of {cands}")
    txt = open(hp).read()
    m = re.search(r"consts\.py sha256 ([0-9a-f]{64})", txt)
    md = re.search(r"spec dir (\S+)", txt)
    self.cave_consts_sha = m.group(1) if m else None
    self.cave_spec_dir = os.path.basename(md.group(1)) if md else None
    self.need(m is not None and m.group(1) == self.consts_sha, "4.20",
              "the cave was generated from the loaded spec: consts.py sha256 recorded by the firmware build equals the "
              "sha256 of the consts.py this build loads", lambda: f"cave built from {self.cave_spec_dir} consts "
              f"{self.cave_consts_sha}, builder loaded {self.spec_label} consts {self.consts_sha}",
              lambda: f"{self.consts_sha} (cave: {self.cave_spec_dir}; builder: {self.spec_label})")
    hdr = {k: int(v, 0) for k, v in re.findall(r"#define (\w+)\s+(0x[0-9A-Fa-f]+|\d+)\b", txt)}
    want = {"CAL_ADDR": C.CAL_ADDR, "CAL_VERSION": C.CAL_VERSION, "CAL_LENGTH": C.CAL_LENGTH,
            "CAL_MAGIC": int.from_bytes(C.CAL_MAGIC, "big") if isinstance(C.CAL_MAGIC, bytes) else C.CAL_MAGIC,
            # V5.3: the header's BUILD_ID is region 1's (V5.2's, consts.BUILD_ID_R1); BUILD_ID_V53 is the spec's
            "BUILD_ID": C.BUILD_ID_R1 if self.rev33 else C.BUILD_ID,
            # V6: the header keeps BUILD_ID_V53 (0x15) and adds BUILD_ID_V6, the spec's BUILD_ID (0x16)
            **({"BUILD_ID_V53": C.BUILD_ID_53, "BUILD_ID_V6": C.BUILD_ID} if self.rev6 else
               {"BUILD_ID_V53": C.BUILD_ID} if self.rev33 else {}),
            # the places of V6's regions, tail and calibration blocks, from cave_regions (layout / layout6 hold consts to it)
            **({"R1T_ORG": CR.R1T_ORG, "R1T_END": CR.R1T_END, "R1_CODE_END": CR.R1_ORG + CR.R1_CODE_LEN, "CLAMP_WORD": min(CR.V6_IN_R1T),
                "R2_ORG": CR.R2_ORG, "CAL53_ADDR": CR.CAL53_ADDR, "R3_ORG": self.l6["R3_ORG"], "R3_END": CR.R3_END,
                "CAL6_ADDR": CR.CAL6_ADDR, "CAL6_LENGTH": CR.CAL6_LENGTH} if self.rev6 else {}),
            "LAYOUT_VERSION": C.LAYOUT_VERSION, "STATE_BASE": C.STATE_BASE,
            "STATE_SIZE": C.STATE_SIZE, "CAVE_START": C.CAVE_START, "SLOT": C.SLOT,
            # revision 2.5: the second entry and its addresses
            "HOOK_LITERAL": C.HOOK_LITERAL, "SEED_HOOK_LITERAL": C.SEED_HOOK_LITERAL,
            "SEED_HOOK_STOCK": C.SEED_HOOK_STOCK, "SEED_CALL_SITE": C.SEED_CALL_SITE, "DEB_CTR": C.DEB_CTR,
            "DEB_LIMIT": C.DEB_LIMIT, "SEED_BASE": C.SEED_BASE, "SEED_SIZE": C.SEED_SIZE, "SEED_MAGIC": C.SEED_MAGIC,
            "F211_0": C.F211[0], "F211_1": C.F211[1], "F211_2": C.F211[2]}
    bad = {k: (hdr.get(k), v) for k, v in want.items() if hdr.get(k) != v}
    self.need(not bad, "4.21", "the cave's generated constants (CAL_ADDR, CAL_VERSION, CAL_LENGTH, CAL_MAGIC, BUILD_ID, "
              "LAYOUT_VERSION, STATE_BASE/SIZE, CAVE_START, SLOT, both hook literals, SEED_HOOK_STOCK, SEED_CALL_SITE, "
              "DEB_CTR, DEB_LIMIT, SEED_BASE/SIZE/MAGIC, F211) equal the loaded consts"
              + ("; V6: and the places of the tail, region 2, region 3, cal53 and cal6 cave_regions'" if self.rev6 else ""),
              lambda: "; ".join(f"{k}: cave {h if h is None else hex(h)} vs consts {v:#x}" for k, (h, v) in bad.items()),
              lambda: f"CAL_ADDR {C.CAL_ADDR:#x}, CAL_VERSION {C.CAL_VERSION}, CAL_LENGTH {C.CAL_LENGTH}, BUILD_ID "
              f"{C.BUILD_ID:#04x}, LAYOUT {C.LAYOUT_VERSION}")

  def cave_static_checks(self):
    C, A, ES = self.C, self.A, self.ES
    blob, syms = self.cave_blob, self.cave_elf["symbols"]
    base, tend = self.text
    fstarts = sorted(v for k, v in syms.items() if base <= v < tend)
    if self.r2 is None:
      fstarts_both = fstarts
      r = S.decode_cave(blob, base, tend, fstarts, fixed={13: C.STATE_BASE})    # revision 3.2: cave.h st_base
    else:   # V5.3 (P1): both regions decoded together, merged by absolute address
      fstarts_both = sorted(set(fstarts) | set(self.r2_fstarts()) | set(self.r4_fstarts()) | (set(self.r3_fstarts()) if self.r3 else set()) | set(self.r1t_fstarts()))
      r = S.decode_regions([(blob, base, tend), (self.r2["blob"], self.r2["code"][0], self.r2["code"][1])]
                           + ([(self.r1t_blob(), *self.r1t)] if self.r1t else [])                            # V6: region 1's tail
                           + ([(self.r3["blob"], self.r3["code"][0], self.r3["code"][1])] if self.r3 else [])   # V6
                           + ([(self.r4["blob"], *self.r4["code"])] if self.r4 else []),
                           fstarts_both, fixed={13: C.STATE_BASE})
    self.cave_decode = r
    self.need(not r["problems"], "4.8", "stdlib decoder: every .text byte is an instruction, a literal pool word or a "
              "switch table; every branch lands on an instruction", f"{r['problems'][:5]}",
              f"{len(r['insns'])} instructions, {len(r['pools'])} pool words, {len(r['tables'])} switch table(s)")
    if self.rev6:      # one function sets SR, in one pattern: stc sr,Rn; or #0xF0 into R0; ldc R0,sr; one read and write of stock's fault word; ldc Rn,sr
      fn, n = CR.V6_SR
      lo = self.r3["syms"].get("_" + fn); hi = min([v for v in fstarts_both if v > (lo or 0)], default=0)
      at = [a for a, w in r["forbidden"] if w == "ldc to SR" and lo is not None and lo <= a < hi]
      ok9 = len(at) == n == 2 and self.sr_pattern(r, at)
      if ok9:
        r["forbidden"] = [x for x in r["forbidden"] if x[0] not in at]
      self.need(ok9, "4.9b", f"{fn} alone sets SR, twice: interrupts off (SR | 0xF0) and the saved SR back, at most 8 instructions apart, no branch, call or label between", f"{[hex(a) for a in at]}", f"{[hex(a) for a in at]}")
    self.need(not r["forbidden"], "4.9", "no GBR/TBR use, division, FPU, SR/VBR load, trapa, sleep, rte, bank op",
              f"{[(hex(a), w) for a, w in r['forbidden']]}")
    self.entry_checks(fstarts_both, r)
    sets = self.allowed_sets()
    state, cal, code = sets["state"], sets["cal"], sets["code"]
    # 4.10e: the linear decode (every function, reachable or not) against the union of both entries' rules
    reads = sets["main_reads"] | sets["seed_reads"] | state | sets["seed_blk"] | cal | sets["cal53"] | sets["cal6"]
    writes = sets["main_writes"] | sets["seed_writes"]
    targets = set(fstarts_both) | {C.CAN_TRANSMIT, C.LKAS_OUTPUT, C.SEED_HOOK_STOCK}   # V5.3: region-2 starts too
    bad = []
    for a, kind, ea, sz in r["access"]:
      if ea is None:
        continue
      span = range(ea, ea + max(sz, 1))
      if kind == "R":
        okk = all(x in reads or x in code for x in span)
      elif kind in ("W", "RW"):
        okk = all(x in writes for x in span)
      else:
        okk = ea in targets
      if not okk:
        bad.append((hex(a), kind, hex(ea), sz))
    unresolved = sum(1 for a, k, ea, sz in r["access"] if ea is None)
    self.need(not bad, "4.10e", "linear decode of all .text: every resolved access is allowed for one of the two "
              "entries (reads: state/seed block/cal/code/SNAPSHOT/SEED_SNAPSHOT/TX_PEND of handle 2 at 2.5.4; writes: state/slot/fade pair/TX "
              "buffers/seed block/engage counter; calls: cave functions, can_transmit, 0x4B734, lkas_output)",
              f"{bad[:10]}", f"{len(r['access']) - unresolved} resolved; per-entry rules and the accesses this linear "
              f"pass cannot resolve ({unresolved}) are checked by 4.10a-4.10d")
    ram_bad, flash_consts = [], set()
    ram_ok = state | sets["seed_blk"] | reads | writes
    for a, kind, v in r["consts"]:
      if 0xFFF80000 <= v < 0xFFF90000:
        if v not in ram_ok:
          ram_bad.append((hex(a), hex(v)))
      elif 0xFF000000 <= v < 0xFFFF8000 and not (0xFFF80000 <= v < 0xFFF90000):
        ram_bad.append((hex(a), hex(v)))
      elif 0x8000 <= v < 0x60000 and not (v in code or v in cal or v in sets["cal53"] or v in sets["cal6"] or v == C.CAL_ADDR + C.CAL_LENGTH
                                          or v in targets):
        flash_consts.add(v)
    deref = {ea for a, k, ea, sz in r["access"] if ea is not None}
    for ent in self.sym.values():
      deref |= {ea[1] for pc, k, ea, sz in ent.acc if ea is not None and ea[0] == "c"}
    # revision 2.5: a RAM/peripheral-range constant that is not an allowed address is accepted only as a number: no
    # linear or walked access ever uses it as an address, and its function has no access either walk left unresolved
    # (so it cannot reach an address through arithmetic the walk did not follow). Listed in the detail.
    unres_f = {self.symx.func_of(u[0]) for ent in self.sym.values() for u in ent.unresolved}
    as_number = [(a_, v_) for a_, v_ in ram_bad if int(v_, 16) not in deref and self.symx.func_of(int(a_, 16)) not in unres_f
                 and any(self.symx.func_of(int(a_, 16)) in ent.funcs for ent in self.sym.values())]
    ram_bad = [x for x in ram_bad if x not in as_number]
    self.need(not ram_bad, "4.11", "every RAM/peripheral-range constant is an allowed address of one of the entries, or "
              "a number never used as an address", f"{ram_bad[:10]}",
              f"used as numbers only: {as_number}" if as_number else "")
    fc_bad = sorted(v for v in flash_consts if v in deref and v not in self.v6_rw()[0])      # cave_regions.V6_STOCK_READS: the one word of the limit table camera_v6 reads (4.18 holds the function)
    self.need(not fc_bad, "4.12", "flash-range constants outside cave/cal/targets are never a resolved access target "
              "(linear decode and both entry walks)", f"{[hex(v) for v in fc_bad]}",
              f"numeric constants {[hex(v) for v in sorted(flash_consts)]} [inferred: arithmetic, not addresses]")
    # calibration reads land on field element boundaries of the spec layout (linear decode and the entry walks)
    cal_acc = {(a, ea, sz) for a, kind, ea, sz in r["access"] if ea is not None and ea in cal}
    for ent in self.sym.values():
      cal_acc |= {(pc, ea[1], sz) for pc, k, ea, sz in ent.acc if ea is not None and ea[0] == "c" and ea[1] in cal}
    # (2.5: the walk now resolves the block-sum reads, 32-bit words over pairs of u16 row elements; the rule is "no
    # read splits a field element": it starts and ends on element boundaries)
    bounds = {C.CAL_LENGTH}
    for name, (fo, k, n) in C.CAL_OFFSETS.items():
      w = 4 if k == "s32" else 2
      bounds |= {fo + i * w for i in range(n)}
    cal_bad, multi = [], 0
    for a, ea, sz in sorted(cal_acc):
      off = ea - C.CAL_ADDR
      if not (off in bounds and off + max(sz, 1) in bounds):
        cal_bad.append((hex(a), hex(ea), sz))
      elif any(off < b < off + sz for b in bounds):
        multi += 1
    self.need(not cal_bad, "4.13", "every resolved calibration read covers whole field elements of consts.CAL_LAYOUT "
              "(starts and ends on element boundaries)", f"{cal_bad[:10]}",
              f"{len(cal_acc)} resolved calibration reads, {multi} of them spanning two u16 elements (block sum)")
    # main trampoline: one jmp, through a literal 0x0004A43A; the value appears once in the cave
    ce = syms["cave_entry"]
    ce_end = min(v for v in fstarts if v > ce)
    tr = [a for a in r["insns"] if ce <= a < ce_end]
    jm = [a for a in tr if r["insns"][a][0] & 0xF0FF == 0x402B]
    jsr = [a for a in tr if r["insns"][a][0] & 0xF0FF in (0x400B, 0x404B)]
    tail = [(a, ea) for a, k, ea, sz in r["access"] if a in jm]
    occ = S.find_all(blob, struct.pack(">I", C.LKAS_OUTPUT))
    self.need(len(jm) == 1 and tail and tail[0][1] == C.LKAS_OUTPUT and len(occ) == 1 and (base + occ[0]) % 4 == 0,
              "4.14", "main trampoline (cave_entry): exactly one jmp, through the literal 0x0004A43A (tail jump to "
              "lkas_output); the value occurs once in the cave", lambda: f"jmp {jm} -> {tail}, occurrences {occ}",
              lambda: f"jmp @{jm[0]:#x}, literal @{base + occ[0]:#x}")
    tick = syms.get("_angle_tick")
    calls = [(a, ea) for a, k, ea, sz in r["access"] if a in jsr]
    self.need(len(jsr) == 1 and calls and tick is not None and calls[0][1] == tick, "4.15",
              "main trampoline: exactly one jsr, to _angle_tick", lambda: f"{calls}, _angle_tick {tick}",
              lambda: f"_angle_tick {tick:#x}")
    # 4.22: seed trampoline: jsr 0x4B734 through a literal, then jsr _seed_tick, no jmp, returns with rts
    se = syms["seed_entry"]
    se_end = min(v for v in fstarts if v > se)
    tr = sorted(a for a in r["insns"] if se <= a < se_end)
    jm = [a for a in tr if r["insns"][a][0] & 0xF0FF == 0x402B]
    jsr = [a for a in tr if r["insns"][a][0] & 0xF0FF in (0x400B, 0x404B)]
    calls = [ea for a in jsr for a2, k, ea, sz in r["access"] if a2 == a]
    st_tick = syms.get("_seed_tick")
    occ = S.find_all(blob, struct.pack(">I", C.SEED_HOOK_STOCK))
    rts = [a for a in tr if r["insns"][a][0] in (0x000B, 0x006B)]
    self.need(not jm and calls == [C.SEED_HOOK_STOCK, st_tick] and st_tick is not None and len(occ) == 1
              and (base + occ[0]) % 4 == 0 and len(rts) == 1, "4.22",
              f"seed trampoline (seed_entry): first jsr to {C.SEED_HOOK_STOCK:#x} through a literal, then jsr to "
              f"_seed_tick, no jmp, one return; {C.SEED_HOOK_STOCK:#010x} occurs once in the cave",
              lambda: f"jsr targets {[hex(x) if x is not None else None for x in calls]}, jmp {jm}, rts {rts}, occurrences {occ}",
              lambda: f"jsr @{jsr[0]:#x} -> {C.SEED_HOOK_STOCK:#x}, jsr @{jsr[1]:#x} -> _seed_tick {st_tick:#x}, "
              f"literal @{base + occ[0]:#x}")
    # BUILD_ID: the only constant byte stored to tx_slow[4] in _frame_slow
    fs = syms.get("_frame_slow")
    nxt = min((v for v in fstarts if v > (fs or 0)), default=tend)
    ea = C.STATE_BASE + C.STATE_FIELDS["tx_slow"][0] + 4
    vals = S.const_byte_stores(blob, base, r, fs, nxt, ea) if fs else None
    if self.r2 is None:
      self.need(vals == [C.BUILD_ID], "4.16", "BUILD_ID in the binary (constant stored to tx_slow[4] = IDENT page byte 4 "
                "in _frame_slow) equals spec consts.BUILD_ID", f"binary {vals}, spec {C.BUILD_ID:#04x}",
                f"{C.BUILD_ID:#04x}")
    else:   # V5.3: region 1's _frame_slow keeps V5.2's id (BUILD_ID_R1); _frame_slow_v53 (region 2) stores BUILD_ID
      b2, (c0, c1), s2 = self.r2["blob"], self.r2["code"], self.r2["syms"]
      f2 = sorted(v for v in s2.values() if c0 <= v < c1)
      r2d = S.decode_cave(b2, c0, c1, f2, fixed={13: C.STATE_BASE})
      fs2 = s2.get("_frame_slow_v53")
      nxt2 = min((v for v in f2 if v > (fs2 or 0)), default=c1)
      vals2 = S.const_byte_stores(b2, c0, r2d, fs2, nxt2, ea) if fs2 else None
      self.need(vals == [C.BUILD_ID_R1] and vals2 == [C.BUILD_ID] and not r2d["problems"], "4.16",
                "BUILD_ID in the binary (constant stored to tx_slow[4] = IDENT page byte 4): _frame_slow (region 1) "
                "stores consts.BUILD_ID_R1 and _frame_slow_v53 (region 2) stores consts.BUILD_ID",
                f"region 1 {vals} (want {C.BUILD_ID_R1:#04x}), region 2 {vals2} (want {C.BUILD_ID:#04x}), region-2 "
                f"decode problems {r2d['problems'][:3]}", f"{C.BUILD_ID_R1:#04x} / {C.BUILD_ID:#04x}")
    self.cave_flash_consts = sorted(flash_consts)

  def sr_pattern(self, r, at):
    ins, a0, a1 = sorted(r["insns"]), at[0], at[1]
    i0, i1 = ins.index(a0), ins.index(a1)
    h = lambda i: r["insns"][ins[i]][0]                                                    # noqa: E731
    keep = (h(i1) >> 8) & 15                                                               # ldc Rn,sr at the end: Rn is the register stc sr filled
    before = [h(i) for i in range(max(0, i0 - 4), i0)]
    masked = any((x & 0xF0FF) == 0x0002 and ((x >> 8) & 15) == keep for x in before) and h(i0) == 0x400E and any(x & 0xFF0F == 0x200B and ((x >> 4) & 15) == keep for x in before)
    imm = [v for a, k, v in r["consts"] if ins[max(0, i0 - 4)] <= a < a0]
    mid = range(i0 + 1, i1)
    calm = 0 < i1 - i0 <= 8 and not any((h(i) >> 12 in (0xA, 0xB)) or (h(i) >> 8) in (0x89, 0x8B, 0x8D, 0x8F) or (h(i) & 0xF0FF) in (0x402B, 0x400B, 0x404B, 0x006B) or h(i) == 0x000B for i in mid)
    lands = {t for _, t in r["branches"]} & set(ins[i] for i in range(i0 - 4, i1 + 1))
    writes_keep = any((h(i) >> 8) & 15 == keep and h(i) >> 12 in (0x5, 0x6, 0x7, 0xE, 0xD, 0x9, 0x0, 0x3) for i in range(i0 - 1, i1) if h(i) & 0xF0FF != 0x0002)
    return masked and 0xF0 in imm and calm and not lands and not writes_keep

  def v6_rw(self):
    """V6's own stock reads and writes (cave_regions): the byte sets, and {function start: written bytes} for the writes, which one function alone may do."""
    if not self.rev6:
      return set(), set(), {}
    rd = {a + i for a, (n, _) in CR.V6_STOCK_READS.items() for i in range(n)}
    wr = {a + i for a, (n, _) in CR.V6_STOCK_WRITES.items() for i in range(n)}
    return rd, wr, {a + i: {{**self.r2["syms"], **self.r3["syms"]}.get("_" + f) for f in fs} for a, (n, fs) in CR.V6_STOCK_WRITES.items() for i in range(n)}

  def allowed_sets(self):
    """Byte-address sets of every rule, from the loaded consts / spec modules only."""
    C, A, ES = self.C, self.A, self.ES
    size = {"u8": 1, "s8": 1, "u16": 2, "s16": 2, "u32": 4, "s32": 4}

    def bytes_of(snap):
      out = set()
      for addr, kind in snap:
        out |= set(range(addr, addr + size[kind]))
      return out
    tx = set()
    for h, addr in C.TX_BUF.items():
      tx |= set(range(addr, addr + 8))
    stock_w = set()
    for addr, n in C.ALLOWED_STOCK_WRITES.items():
      stock_w |= set(range(addr, addr + n))
    seed_w = set()
    for addr, n in C.ALLOWED_SEED_STOCK_WRITES.items():
      seed_w |= set(range(addr, addr + n))
    state = set(range(C.STATE_BASE, C.STATE_BASE + C.STATE_SIZE))
    seed_blk = set(range(C.SEED_BASE, C.SEED_BASE + C.SEED_SIZE))
    cal = set(range(C.CAL_ADDR, C.CAL_ADDR + C.CAL_LENGTH))
    seed_cal = set()
    for f in ES.SEED_FLASH:
      o, k, n = C.CAL_OFFSETS[f]
      seed_cal |= set(range(C.CAL_ADDR + o, C.CAL_ADDR + o + n * (4 if k == "s32" else 2)))
    # revision 2.5.4 (protocol 3.0): after can_transmit(2) refuses, tx_send reads can_transmit's pending halfword of
    # handle 2 (consts.TX_PEND), read only and only from the main entry; no older build reads it
    tx_pend = set(range(C.TX_PEND[C.TX_HANDLE_FAST], C.TX_PEND[C.TX_HANDLE_FAST] + 2)) if C.BUILD_ID >= 0x0B else set()
    code = set(range(self.text[0], self.rodata[1])) | (set(range(*self.r1t)) if self.r1t else set())
    cal53, v53_reads = set(), set()
    if getattr(self, "r2", None) is not None:   # V5.3 (P1): region 2's code and rodata are cave code too
      code |= set(range(CR.R2_ORG, CR.R2_ORG + len(self.r2["blob"])))
      # the cal53 block (flash, read only) and the stock cells stage_v53 / the K latch read directly: main entry only
      cal53 = set(range(CR.CAL53_ADDR, CR.CAL53_ADDR + CR.CAL53_LENGTH))
      v53_reads = bytes_of(tuple(C.V53_READS) + tuple(C.V53_READS_LATCH)
                           + tuple(getattr(C, "V53_READS_TELE", ())))   # rc4: + item M's reads (TCNT_1, the pass timer)
    cal6 = set()
    if getattr(self, "r3", None) is not None:   # V6: region 3's code and rodata, and the cal6 block (main entry, read only)
      code |= set(range(self.r3["code"][0], self.r3["code"][0] + len(self.r3["blob"])))
      cal6 = set(range(CR.CAL6_ADDR, CR.CAL6_ADDR + CR.CAL6_LENGTH))
    v6r, v6w, _ = self.v6_rw()
    if getattr(self, "r4", None) is not None:
      code |= set(range(*self.r4["code"]))
    v53_reads |= v6r
    stock_w |= v6w
    return {"state": state, "seed_blk": seed_blk, "cal": cal, "code": code, "cal53": cal53, "cal6": cal6, "v53_reads": v53_reads,
            "main_reads": bytes_of(A.SNAPSHOT) | tx_pend | v53_reads, "seed_reads": bytes_of(ES.SEED_SNAPSHOT) | seed_cal,
            "main_writes": state | stock_w | tx, "seed_writes": seed_blk | seed_w, "stock_w": stock_w, "tx": tx,
            "seed_w": seed_w, "seed_cal": seed_cal}

  def entry_checks(self, fstarts, dec):
    """4.10a-4.10d and 4.4b: walk every path from each entry (sh2a_scan.SymExec) and check its accesses against that
    entry's rules from consts. Main: writes only its state block, the slot, the fade pair and the two TX buffers; calls
    only cave functions and can_transmit; leaves only by the tail jump to lkas_output. Seed: writes only its own block
    and the engage counter; reads only its snapshot words, its block and seed_n/seed_n_cmp; calls 0x4B734 only from the
    trampoline, with the stock registers. Both: no write it cannot resolve, no stack write at or above the hook
    caller's stack pointer, r8-r15 and PR as on entry at every exit."""
    C = self.C
    syms = self.cave_elf["symbols"]
    ents = {"main": syms.get("cave_entry"), "seed": syms.get("seed_entry")}
    gen = os.path.join(self.a.cave_dir, "src", "gen_entries.txt")
    rows = {}
    if os.path.isfile(gen):
      for ln in open(gen):
        p_ = ln.split()
        if len(p_) == 5:
          rows[p_[0]] = (p_[1], int(p_[2], 16), int(p_[3], 16), int(p_[4], 16))
    want = {"main": ("cave_entry", ents["main"], C.HOOK_LITERAL, C.LKAS_OUTPUT),
            "seed": ("seed_entry", ents["seed"], C.SEED_HOOK_LITERAL, C.SEED_HOOK_STOCK)}
    self.need(None not in ents.values() and all(self.text[0] <= v < self.text[1] and v % 2 == 0 for v in ents.values())
              and rows == want, "4.4b", "two entries: cave_entry and seed_entry are .text symbols, and the firmware "
              "build's src/gen_entries.txt names exactly these (symbol, address, hook literal, stock target)",
              f"symbols {ents}, gen_entries {rows}, want {want}",
              f"main {ents['main']:#x} via {C.HOOK_LITERAL:#x} (stock {C.LKAS_OUTPUT:#x}); seed {ents['seed']:#x} "
              f"via {C.SEED_HOOK_LITERAL:#x} (stock {C.SEED_HOOK_STOCK:#x})")
    self.entries = ents
    key = (self.cave_sha, self.elf_sha, C.CAN_TRANSMIT, C.LKAS_OUTPUT, C.SEED_HOOK_STOCK,
           None if self.r2 is None else self.r2["sha"], None if self.r3 is None else self.r3["sha"], None if self.r4 is None else self.r4["sha"])   # V6: + region 3
    if key not in _SYM_CACHE:
      more, windows = (), ()
      if self.r2 is not None:   # V5.3 (P1): walk across both regions; a call into a window not analysed is incomplete
        r2b, (c0, c1) = self.r2["blob"], self.r2["code"]
        more = ((r2b, c0, c1, (CR.R2_ORG, CR.R2_ORG + len(r2b))),)
        windows = ((CR.R1_ORG, C.CAL_ADDR), (CR.R2_ORG, CR.R2_END))
        if self.r3 is not None:   # V6: the walk follows calls into region 3 too
          r3b, (d0, d1) = self.r3["blob"], self.r3["code"]
          more += ((r3b, d0, d1, (d0, d0 + len(r3b))),)
          windows += ((self.l6["R3_ORG"], CR.R3_END),)
        if self.r4 is not None:
          more += ((self.r4["blob"], *self.r4["code"], self.r4["code"]),)
          windows += ((CR.R4_ORG, CR.R4_END),)
        if self.r1t:              # V6: and into region 1's tail (inside region 1's window)
          more += ((self.r1t_blob(), *self.r1t, self.r1t),)
        cr = getattr(C, "CAVE_REGIONS", None)
        if cr is not None and tuple(map(tuple, cr)) + (((CR.R4_ORG, CR.R4_END),) if self.r4 is not None else ()) != windows:      # consts lists three; region 4's place is cave_regions' (3.11d, 4.45)
          self.fail("4.10a", "cave windows: consts.CAVE_REGIONS equals cave_regions' layout", f"{cr} vs {windows}")
      X = S.SymExec(self.cave_blob, self.text[0], self.text[1], dec, fstarts,
                    {C.CAN_TRANSMIT: "can_transmit", C.LKAS_OUTPUT: "lkas_output", C.SEED_HOOK_STOCK: "0x4B734"},
                    (self.text[0], self.rodata[1]), more=more, windows=windows)
      X.pass_const = (13,)        # revision 3.2: r13 = STATE_BASE through the cave (cave.h st_base, set by tramp.S)
      _SYM_CACHE[key] = (X, {k: X.entry(v) for k, v in ents.items()})
    X, sym = _SYM_CACHE[key]
    self.symx, self.sym = X, sym
    sets = self.allowed_sets()
    names = {v: k for k, v in syms.items() if self.text[0] <= v < self.text[1] and not k.isupper()}
    if self.r2 is not None:
      names.update({v: k for k, v in self.r2["syms"].items() if v in set(self.r2_fstarts())})
    if self.r3 is not None:       # V6
      names.update({v: k for k, v in self.r3["syms"].items() if v in set(self.r3_fstarts())})
    if self.r1t:
      names.update({v: k for k, v in self.cave_elf["symbols"].items() if v in set(self.r1t_fstarts())})

    if self.r4 is not None:
      names.update({v: k for k, v in self.r4["syms"].items()})
    only_w = self.v6_rw()[2]

    def fn(pc):
      return names.get(X.func_of(pc), hex(X.func_of(pc) or 0))
    rules = {"main": (sets["main_reads"] | sets["state"] | sets["cal"] | sets["cal53"] | sets["cal6"] | sets["code"], sets["main_writes"],
                      {C.CAN_TRANSMIT}, {C.LKAS_OUTPUT: ents["main"], C.CAN_TRANSMIT: None}),
             "seed": (sets["seed_reads"] | sets["seed_blk"] | sets["code"], sets["seed_writes"],
                      {C.SEED_HOOK_STOCK}, {})}
    self.entry_report = {}
    for ent, cid in (("main", "4.10a"), ("seed", "4.10b")):
      s_ = sym[ent]
      rd_ok, wr_ok, ext_ok, out_ok = rules[ent]
      bad, w_res, r_res, unres_r = [], set(), set(), []
      for pc, kind, ea, sz in sorted(s_.acc, key=lambda x: (x[0], str(x))):
        if ea is None or ea[0] == "s":
          continue
        if ea[0] != "c":
          bad.append((hex(pc), fn(pc), kind, str(ea)))
          continue
        span = set(range(ea[1], ea[1] + sz))
        if kind in ("W", "RW"):
          w_res.add((ea[1], sz))
          if not span <= wr_ok or any(b_ in only_w and X.func_of(pc) not in only_w[b_] for b_ in span):
            bad.append((hex(pc), fn(pc), kind, hex(ea[1]), sz))
        if kind in ("R", "RW"):
          r_res.add((ea[1], sz))
          if not span <= rd_ok:
            bad.append((hex(pc), fn(pc), kind, hex(ea[1]), sz))
      for pc, v in sorted(s_.calls, key=str):
        if v is None or (v not in X.fset and v not in ext_ok):
          bad.append((hex(pc), fn(pc), "CALL", v if v is None else hex(v)))
        if ent == "seed" and v == C.SEED_HOOK_STOCK and X.func_of(pc) != ents["seed"]:
          bad.append((hex(pc), fn(pc), "CALL 0x4B734 outside the trampoline"))
      for pc, v in sorted(s_.outs):
        if v not in out_ok or (out_ok[v] is not None and X.func_of(pc) != out_ok[v]):
          bad.append((hex(pc), fn(pc), "JUMP out", hex(v)))
      above = sorted({o for o, z in s_.stack_offs if o + z > 0})
      unres_w = sorted((hex(u[0]), fn(u[0]), u[1], u[3]) for u in s_.unresolved if u[1] != "R")
      unres_r = sorted((hex(u[0]), fn(u[0]), u[3]) for u in s_.unresolved if u[1] == "R")
      if ent == "seed" and unres_r:
        unres_w += unres_r                       # the seed routine must resolve every access, reads included
      problems = bad + [("stack write at or above the hook caller's SP", above)] * bool(above) + unres_w
      problems += [("incomplete", sorted(s_.incomplete))] * bool(s_.incomplete)
      mw = sorted(w_res)

      def regions(ws):
        out = {}
        for a, z in ws:
          if a in sets["state"]:
            k = "main state block"
          elif a in sets["seed_blk"]:
            k = "seed block"
          elif a in sets["tx"]:
            k = "TX buffers"
          else:
            k = f"{a:#x}"
          out.setdefault(k, set()).add(a)
        return "; ".join(f"{k} ({len(v)} addresses, {min(v):#x}-{max(v):#x})" if len(v) > 1 else k
                         for k, v in sorted(out.items()))
      self.need(not problems, cid, f"{ent} entry ({ents[ent]:#x}), every path walked: resolved writes only in "
                + ("its state block, slot, fade pair, TX buffers" if ent == "main" else
                   "its own block and the engage counter 0xFFF85C6E")
                + "; reads, calls and exits allowed; no unresolved write" + (" or read" if ent == "seed" else "")
                + "; no stack write at or above the caller's SP", lambda: f"{problems[:12]}",
                lambda: f"{len(s_.funcs)} functions, {len(s_.acc)} accesses; writes: {regions(mw)}; stack depth "
                f"{-s_.min_sp} bytes (cave frames only); unresolved reads {len(unres_r)}"
                + (f" ({', '.join(sorted({x[1] for x in unres_r}))}: data-indexed table/calibration reads)" if unres_r else ""))
      self.entry_report[ent] = {"functions": sorted(names.get(f_, hex(f_)) for f_ in s_.funcs), "writes": mw,
                                "unresolved_reads": unres_r, "stack_depth": -s_.min_sp, "accesses": len(s_.acc)}
    # 4.10c: register contract at every exit of every function, both entries
    con = [(names.get(f_, hex(f_)), hex(pc), reg, val) for ent in ("main", "seed") for f_, pc, reg, val in sym[ent].contract]
    self.need(not con, "4.10c", "register contract: at every return and tail jump of every function reached from "
              "either entry, r8-r14, r15 and PR equal their values on entry (callee-saved, stack balanced, return "
              "address kept); GBR is never touched (4.9)", f"{con[:10]}",
              f"main exits to lkas_output with r8-r15 and PR as stock left them; seed returns likewise")
    # 4.10d: the seed trampoline calls 0x4B734 with every register stock had at 0x48B3A except r15 (lower: the saved
    # registers) and the return address
    ext = [(pc, v, regs) for pc, v, regs, pr in sym["seed"].ext if v == C.SEED_HOOK_STOCK]
    okr = []
    for pc, v, regs in ext:
      diff = [k for k in range(15) if regs[k] != ("e", k) and not (k == ((self.cave_blob[pc - self.text[0]] & 0xF)))]
      okr.append((hex(pc), diff, regs[(self.cave_blob[pc - self.text[0]] & 0xF)], regs[15]))
    good = len(ext) == 1 and not okr[0][1] and okr[0][2] == ("c", C.SEED_HOOK_STOCK) and okr[0][3][0] == "s" \
        and okr[0][3][1] < 0
    self.need(good, "4.10d", f"seed trampoline calls {C.SEED_HOOK_STOCK:#x} once, with r0-r14 as stock passed them "
              f"(r11 = {C.SEED_HOOK_STOCK:#x} as the stock mov.l left it), only r15 lower (registers saved)",
              f"{okr}", lambda: f"call at {okr[0][0]}, r15 = caller SP {okr[0][3][1]}")
    reach = sym["main"].funcs | sym["seed"].funcs
    unreached = sorted(names.get(f_, hex(f_)) for f_ in fstarts if f_ not in reach and f_ in names)
    both = sorted(names.get(f_, hex(f_)) for f_ in sym["main"].funcs & sym["seed"].funcs)
    self.ok("4.10f", "reachability (informational)", f"main {len(sym['main'].funcs)} functions, seed "
            f"{len(sym['seed'].funcs)}, shared {both}, reached from neither {unreached}")

  def cave_tool_checks(self):
    """Re-run WP6's checks on exactly these bytes: objdump/readelf regenerated from this ELF, objcopy compared, then
    review/addresses.py and review/disasm_check.py (Capstone) in a private copy."""
    tc = os.path.join(self.a.toolchain, "bin", "sh-elf-")
    for tool in ("objdump", "objcopy", "readelf", "nm"):
      if not os.path.isfile(tc + tool):
        self.fail("4.17", "pinned sh-elf binutils present", f"missing {tc + tool}")
    os.makedirs(TMP_ROOT, exist_ok=True)
    work = tempfile.mkdtemp(prefix="wp7_cave_", dir=TMP_ROOT)
    try:
      shutil.copyfile(os.path.join(self.a.cave_dir, "cave.bin"), os.path.join(work, "cave.bin"))
      shutil.copyfile(os.path.join(self.a.cave_dir, "cave.elf"), os.path.join(work, "cave.elf"))
      if self.r2 is not None:                                    # V5.3: region 2 for addresses.py
        for f in ("cave2.bin", "cave2.elf", "regions.json"):
          shutil.copyfile(os.path.join(self.a.cave_dir, f), os.path.join(work, f))
        if sha(open(os.path.join(work, "cave2.bin"), "rb").read()) != self.r2["sha"]:
          self.fail("4.17", "private copy of cave2.bin", "changed while copying")
      if self.r3 is not None:                                    # V6: region 3 for addresses.py / disasm_check.py
        for f in ("cave3.bin", "cave3.elf", "cave4.bin"):
          shutil.copyfile(os.path.join(self.a.cave_dir, f), os.path.join(work, f))
        # firmware/review/addresses.py wants every literal of the build under "literals"; build.sh lists the tail's one
        # under "tail_literals". In the private copy they are one list again (each entry was checked in 4.43)
        wj = json.load(open(os.path.join(work, "regions.json")))
        wj["literals"] = {**wj["literals"], **wj["tail_literals"]}
        json.dump(wj, open(os.path.join(work, "regions.json"), "w"))
        if sha(open(os.path.join(work, "cave3.bin"), "rb").read()) != self.r3["sha"]:
          self.fail("4.17", "private copy of cave3.bin", "changed while copying")
      if os.path.isdir(os.path.join(self.a.cave_dir, "src")):     # gen_consts.h / gen_entries.txt (2.5 review tools)
        shutil.copytree(os.path.join(self.a.cave_dir, "src"), os.path.join(work, "src"))
      if sha(open(os.path.join(work, "cave.bin"), "rb").read()) != self.cave_sha:
        self.fail("4.17", "private copy of cave.bin", "changed while copying")
      e = os.path.join(work, "cave.elf")
      subprocess.run([tc + "objcopy", "-O", "binary", "-j", ".text", "-j", ".rodata"] + (["-j", R1T_SECTION] if self.r1t else []) + ["--gap-fill", "0xff", e,
                      os.path.join(work, "regen.bin")], check=True)
      regen = open(os.path.join(work, "regen.bin"), "rb").read()
      if self.r2 is None:
        self.need(regen == self.cave_blob, "4.17", "sh-elf-objcopy of cave.elf reproduces cave.bin", "differs",
                  sha(regen))
      else:   # V5.3: cave.elf links both regions; its region-2 sections and cave2.elf must both give cave2.bin
        e2 = os.path.join(work, "cave2.elf")
        shutil.copyfile(os.path.join(self.a.cave_dir, "cave2.elf"), e2) if not os.path.isfile(e2) else None
        no4 = ["-R", CR.R4_SECTION] if self.r4 is not None else []
        subprocess.run([tc + "objcopy", "-O", "binary"] + no4 + ["--gap-fill", "0xff", e2, os.path.join(work, "regen2.bin")],
                       check=True)
        if self.r4 is not None:
          for k, src in ((0, e2), (1, e)):
            subprocess.run([tc + "objcopy", "-O", "binary", "-j", CR.R4_SECTION, src, os.path.join(work, f"regen4{k}.bin")], check=True)
          g4 = [open(os.path.join(work, f"regen4{k}.bin"), "rb").read() for k in (0, 1)]
          self.need(g4[0] == g4[1] == self.r4["blob"], "4.17d", "sh-elf-objcopy of cave2.elf and of cave.elf's region-4 section each reproduce cave4.bin", f"{[sha(x) for x in g4]}", sha(g4[0]))
          with open(os.path.join(work, "cave4.dis"), "w") as f:
            subprocess.run([tc + "objdump", "-d", "-z", "-j", CR.R4_SECTION, e2], check=True, stdout=f)
          shutil.copyfile(e2, os.path.join(work, "cave4.elf"))      # the review tools name each region's files alike; region 4 is linked in cave2.elf
        jr2 = [a_ for n in sorted(self.cave_r2_secs) for a_ in ("-j", n)]
        subprocess.run([tc + "objcopy", "-O", "binary"] + jr2 + ["--gap-fill", "0xff", e, os.path.join(work, "regen2c.bin")],
                       check=True)
        regen2 = open(os.path.join(work, "regen2.bin"), "rb").read()
        regen2c = open(os.path.join(work, "regen2c.bin"), "rb").read()
        self.need(regen == self.cave_blob and regen2 == regen2c == self.r2["blob"], "4.17",
                  "sh-elf-objcopy of cave.elf reproduces cave.bin (.text, .rodata) and cave2.bin (its region-2 "
                  "sections); of cave2.elf reproduces cave2.bin", f"cave.bin {regen == self.cave_blob}, cave2.bin from "
                  f"cave2.elf {regen2 == self.r2['blob']}, from cave.elf {regen2c == self.r2['blob']}",
                  f"{sha(regen)}; {sha(regen2)}")
        with open(os.path.join(work, "cave2.dis"), "w") as f:
          subprocess.run([tc + "objdump", "-d", "-z"] + [a_ for n, s_ in sorted(self.r2["elf"]["sections"].items()) if s_[4] & 4 and s_[1] and n != CR.R4_SECTION for a_ in ("-j", n)] + [e2], check=True, stdout=f)
        if self.r3 is not None:   # V6: cave3.elf and cave.elf's region-3 sections both give cave3.bin
          e3 = os.path.join(work, "cave3.elf")
          j3 = [a_ for n, s_ in sorted(self.r3["elf"]["sections"].items()) if s_[4] & 2 and s_[1] and n != R1T_SECTION for a_ in ("-j", n)]
          subprocess.run([tc + "objcopy", "-O", "binary"] + j3 + ["--gap-fill", "0xff", e3, os.path.join(work, "regen3.bin")],
                         check=True)
          subprocess.run([tc + "objcopy", "-O", "binary", "-j", R1T_SECTION, e3, os.path.join(work, "regen1t.bin")], check=True)
          regen1t = open(os.path.join(work, "regen1t.bin"), "rb").read()
          self.need(regen1t == self.r1t_blob(), "4.17t", f"sh-elf-objcopy of cave3.elf's {R1T_SECTION} reproduces region 1's tail",
                    f"{len(regen1t)} bytes, sha256 {sha(regen1t)}", sha(regen1t))
          jr3 = [a_ for n in sorted(self.cave_r3_secs) for a_ in ("-j", n)]
          subprocess.run([tc + "objcopy", "-O", "binary"] + jr3 + ["--gap-fill", "0xff", e, os.path.join(work, "regen3c.bin")],
                         check=True)
          regen3 = open(os.path.join(work, "regen3.bin"), "rb").read()
          regen3c = open(os.path.join(work, "regen3c.bin"), "rb").read()
          self.need(regen3 == regen3c == self.r3["blob"], "4.17c", "sh-elf-objcopy of cave3.elf and of cave.elf's "
                    "region-3 sections each reproduce cave3.bin", f"cave3.elf {regen3 == self.r3['blob']}, cave.elf "
                    f"{regen3c == self.r3['blob']}", sha(regen3))
          with open(os.path.join(work, "cave3.dis"), "w") as f:
            # objdump -d lists the code sections; the tail is listed with region 1, in cave.dis
            j3c = [a_ for n, s_ in sorted(self.r3["elf"]["sections"].items()) if s_[4] & 4 and s_[1] and n != R1T_SECTION for a_ in ("-j", n)]
            subprocess.run([tc + "objdump", "-d", "-z"] + j3c + [e3], check=True, stdout=f)
      with open(os.path.join(work, "cave.dis"), "w") as f:
        subprocess.run([tc + "objdump", "-d", "-z", e], check=True, stdout=f)
      self.objdump_cross_check(os.path.join(work, "cave.dis"))
      with open(os.path.join(work, "cave.sections"), "w") as f:
        subprocess.run([tc + "readelf", "-S", "-W", e], check=True, stdout=f)
      with open(os.path.join(work, "cave.nm"), "w") as f:          # disasm_check.py (2.5) reads the entry symbols
        subprocess.run([tc + "nm", "-n", e], check=True, stdout=f)
      env = dict(os.environ, SH_TC=self.a.toolchain, PYTHONDONTWRITEBYTECODE="1", EPS_SPEC_DIR=self.spec_dir)
      if self.rev6:    # V6: the review tools load the same V6 spec (consts reads V6 / V6_COND at import)
        env.update(V6="1", V6_COND=",".join(str(x) for x in sorted(self.C.V6_STEPS)))
      r = subprocess.run([sys.executable, "-I", os.path.join(self.a.wp6_review, "addresses.py"), work],
                         capture_output=True, text=True, env=env)
      last = (r.stdout.strip().splitlines() or ["(no output)"])[-1]
      txt = open(os.path.join(work, "addresses.txt")).read() if os.path.isfile(os.path.join(work, "addresses.txt")) else ""
      self.wp6_addresses = txt
      ok18, why18 = self.judge_addresses(r.returncode, last, txt)
      self.need(ok18, "4.18", "WP6 review/addresses.py on these bytes: no GBR; every address outside its (2.4) "
                "allowed lists is an engage-seed address used only by functions reached from the seed entry alone, "
                "or a constant that neither walk ever dereferences", f"exit {r.returncode}: {last} {why18} "
                f"{r.stderr[-400:]}", why18)
      if not self.a.capstone_python:
        self.skip("4.19", "WP6 review/disasm_check.py (Capstone vs objdump)", "no EPS_CAPSTONE_PY")
        r = None
      elif not os.path.isfile(self.a.capstone_python):
        self.fail("4.19", "Capstone venv present", self.a.capstone_python)
      r = None if r is None else subprocess.run([self.a.capstone_python, "-I", os.path.join(self.a.wp6_review, "disasm_check.py"), work],
                         capture_output=True, text=True, env=env)
      if r is not None:
        last = (r.stdout.strip().splitlines() or ["(no output)"])[-1]
        self.need(r.returncode == 0 and " 0 mismatches" in last, "4.19",
                  "WP6 review/disasm_check.py (Capstone vs objdump) on these bytes: 0 mismatches",
                  f"exit {r.returncode}: {last} {r.stderr[-400:]}", last.split(" -> ")[0])
      self.tool_versions = {
        "objdump": subprocess.run([tc + "objdump", "--version"], capture_output=True, text=True).stdout.splitlines()[0],
        "addresses.py": sha(open(os.path.join(self.a.wp6_review, "addresses.py"), "rb").read()),
        "disasm_check.py": sha(open(os.path.join(self.a.wp6_review, "disasm_check.py"), "rb").read()),
      }
    finally:
      shutil.rmtree(work, ignore_errors=True)

  def judge_addresses(self, rc, last, txt):
    """addresses.py (firmware/review) exits 1 on any address outside its lists. Its 2.4 version knew only the main
    cave's lists and flagged the seed routine's addresses; the version run on 2026-12-06 (sha256 be3a70ad...) knows
    the seed entry and reports nothing, so this judgement is a fallback that did not fire there. Accept exactly: no GBR use; each OTHER address either (a) in the seed entry's allowed set
    (its block, the engage counter, its snapshot words, the 0x4B734 call) with every use listed in a function the seed
    walk reaches and the main walk does not, or (b) a constant no walk and no linear access ever dereferences."""
    import re
    C = self.C
    if "GBR uses: none" not in txt:
      return False, "GBR use reported (or no addresses.txt)"
    if rc == 0 and last.endswith("none"):
      return True, "no address outside the lists"
    sets = self.allowed_sets()
    seed_ok = sets["seed_blk"] | sets["seed_reads"] | sets["seed_w"] | {C.SEED_HOOK_STOCK}
    names = {v: k for k, v in self.cave_elf["symbols"].items() if self.text[0] <= v < self.text[1]}
    if self.r2 is not None:
      names.update({v: k for k, v in self.r2["syms"].items() if v in set(self.r2_fstarts())})
    if self.r3 is not None:       # V6
      names.update({v: k for k, v in self.r3["syms"].items() if v in set(self.r3_fstarts())})
    if self.r1t:
      names.update({v: k for k, v in self.cave_elf["symbols"].items() if v in set(self.r1t_fstarts())})
    seed_only = {names[f] for f in self.sym["seed"].funcs - self.sym["main"].funcs if f in names}
    deref = {ea for a, k, ea, sz in self.cave_decode["access"] if ea is not None}
    for ent in self.sym.values():
      deref |= {ea[1] for pc, k, ea, sz in ent.acc if ea is not None and ea[0] == "c"}
      deref |= {v for pc, v in ent.calls if v is not None} | {v for pc, v in ent.outs}
    m = re.search(r"addresses outside the allowed lists: \[([^\]]*)\]", txt)
    if not m:
      return False, "no 'addresses outside the allowed lists' line"
    other = [int(x.strip().strip("'"), 16) for x in m.group(1).split(",") if x.strip()]
    rows = {int(ln.split()[0], 16): ln for ln in txt.splitlines() if re.match(r"0x[0-9a-f]{8}  OTHER", ln)}
    verdict = []
    for a in other:
      ln = rows.get(a, "")
      users = {u.split()[0] for u in ln.split("OTHER", 1)[-1].strip().split("; ") if u.strip()}
      if len(ln.split("OTHER", 1)[-1].strip()) >= 219:      # addresses.py cuts the use list at 220 characters
        return False, f"{a:#x}: use list truncated, cannot judge"
      if a in seed_ok and users and users <= seed_only:
        verdict.append(f"{a:#x} seed ({', '.join(sorted(users))})")
      elif a not in deref and all(" movi20 " in f" {u} " or " literal " in f" {u} " for u in ln.split("OTHER", 1)[-1].split("; ")):
        verdict.append(f"{a:#x} constant, never dereferenced")
      else:
        return False, f"{a:#x} not accepted: {ln.strip()[:200]}"
    return True, "OTHER accepted: " + "; ".join(verdict)

  def objdump_cross_check(self, dis_path):
    """4.23: the builder's decoder and the pinned objdump agree on instruction boundaries: every instruction the
    decoder found is an objdump line of the same length at the same address, and every objdump line the decoder did
    not take as an instruction lies in a literal pool or switch table (objdump disassembles data too)."""
    import re
    r = self.cave_decode
    lines = {}
    for ln in open(dis_path):
      m = re.match(r"^\s*([0-9a-f]+):\s+((?:[0-9a-f]{2} )+)", ln)
      if m:
        lines[int(m.group(1), 16)] = len(m.group(2).split())
    data = set()
    for la, (sz, _) in r["pools"].items():
      data |= set(range(la, la + sz))
    for t, (ln_, _, _) in r["tables"].items():
      data |= set(range(t, t + ln_))
    bad = [hex(a) for a, (h, h2, n) in r["insns"].items() if lines.get(a) != n]
    extra = [hex(a) for a in lines if (self.text[0] <= a < self.text[1] or (self.r1t and self.r1t[0] <= a < self.r1t[1]))
             and a not in r["insns"] and a not in data]
    self.need(not bad and not extra, "4.23", "decoder vs objdump: same instruction starts and lengths; objdump lines "
              "the decoder skipped are pool/table data", f"length/start differs at {bad[:8]}; unexplained objdump "
              f"lines {extra[:8]}", f"{len(r['insns'])} instructions agree")

  # step 5 -----------------------------------------------------------------------------------------------------------
  def step5_cal(self):
    self.log("step 5: calibration block")
    C, CS = self.C, self.CS
    self.cal6_blob = None
    if self.rev6:                    # V6: the V6 images (consts.V6_CALS), not cal_sources names
      return self.step5_cal_v6()
    if self.a.cal not in CS.SOURCES:
      self.fail("5.1", "calibration name known", f"{self.a.cal!r} not in {sorted(CS.SOURCES)}")
    try:
      cal = CS.load(self.a.cal)
    except ValueError as e:
      self.fail("5.1", "calibration passes validate_cal", str(e))
    self.refusals = C.car_refusals(cal)
    try:
      blob = C.serialise_cal(cal, for_car=self.a.for_car)
    except ValueError as e:
      self.fail("5.2", f"serialise_cal(for_car={self.a.for_car})", str(e))
    self.ok("5.2", f"serialise_cal(for_car={self.a.for_car})", f"{len(blob)} bytes")
    self.cal, self.cal_blob = cal, blob
    try:
      blocks = CR.cal_blocks(cal, C, for_car=self.a.for_car)
    except (CR.CaveRegionError, ValueError) as e:
      self.fail("5.10", "cave_regions.cal_blocks (main block, and cal53 under 3.3)", str(e))
    self.need(blocks[0] == (C.CAL_ADDR, blob) and len(blocks) == (2 if self.rev33 else 1), "5.10",
              "cave_regions.cal_blocks gives the main block at CAL_ADDR (equal to serialise_cal) and, under 3.3 only, "
              "the cal53 block", f"{[(hex(a), len(b)) for a, b in blocks]}",
              (f"cal53 {CR.CAL53_LENGTH} bytes at {CR.CAL53_ADDR:#x}: {blocks[1][1].hex()}" if self.rev33 else "main only"))
    self.cal53_blob = blocks[1][1] if self.rev33 else None
    if self.rev33:
      again = C.serialise_cal53(cal)
      self.need(again == self.cal53_blob and len(again) == C.CAL53_LENGTH == CR.CAL53_LENGTH, "5.11",
                "cal53 block: consts.serialise_cal53 is deterministic and CAL53_LENGTH bytes",
                f"{again.hex()} vs {self.cal53_blob.hex()}", f"{len(again)} bytes")
    self.verify_cal_block(blob, cal)
    self.confirmed_check(cal)

  def step5_cal_v6(self):
    """V6 (V6-B4 (e), V6-B6, V6-B9): --cal names a V6 image. Main block from consts.v6_cal (its cal_sources base and
    the image's overrides), cal53 as V5.3, cal6 from consts.serialise_cal6; the ROM variant (K / R) from the image row.
    The cal6 block is parsed back and checked here with builder/v6_rom.py's own rules."""
    C = self.C
    name = self.a.cal
    if name not in C.V6_CALS:
      self.fail("5.1", "V6: the calibration names one of the V6 images (consts.V6_CALS)",
                f"{name!r} not in {sorted(C.V6_CALS)}")
    row = C.V6_CALS[name]
    try:
      cal, c6 = C.v6_cal(name)
    except (ValueError, KeyError) as e:
      self.fail("5.1", "V6: consts.v6_cal builds the calibration", str(e))
    rv = row.get("rom_variant")
    self.variant = {0: "K", 1: "R"}.get(rv)
    self.need(self.variant is not None and c6.get("rom_variant") == rv and name.startswith(self.variant + "-"), "5.12",
              "V6: the image's ROM variant (consts.V6_CALS rom_variant 0 = K, 1 = R) agrees with its cal6 rom_variant "
              "and its name", f"{name}: row {rv}, cal6 {c6.get('rom_variant')}", f"{name}: variant {self.variant}")
    self.protected = protected_for(self.variant, self.l6["R3_ORG"])
    self.refusals = C.car_refusals(cal)
    try:
      blob = C.serialise_cal(cal, for_car=self.a.for_car)
    except ValueError as e:
      self.fail("5.2", f"serialise_cal(for_car={self.a.for_car})", str(e))
    self.ok("5.2", f"serialise_cal(for_car={self.a.for_car})", f"{len(blob)} bytes")
    self.cal, self.cal_blob = cal, blob
    try:
      blocks = CR.cal_blocks(cal, C, for_car=self.a.for_car, cal6=c6)
    except (CR.CaveRegionError, ValueError) as e:
      self.fail("5.10", "cave_regions.cal_blocks (main block, cal53 and cal6 under V6)", str(e))
    self.need(len(blocks) == 3 and blocks[0] == (C.CAL_ADDR, blob) and blocks[1][0] == CR.CAL53_ADDR
              and blocks[2][0] == CR.CAL6_ADDR, "5.10", "cave_regions.cal_blocks gives the main block at CAL_ADDR (equal to "
              "serialise_cal), the cal53 block and, under V6, the cal6 block", f"{[(hex(a), len(b)) for a, b in blocks]}",
              lambda: f"cal53 {blocks[1][1].hex()}; cal6 {len(blocks[2][1])} bytes at {CR.CAL6_ADDR:#x}")
    self.cal53_blob, self.cal6_blob = blocks[1][1], blocks[2][1]
    again = C.serialise_cal53(cal)
    self.need(again == self.cal53_blob and len(again) == C.CAL53_LENGTH == CR.CAL53_LENGTH, "5.11",
              "cal53 block: consts.serialise_cal53 is deterministic and CAL53_LENGTH bytes",
              f"{again.hex()} vs {self.cal53_blob.hex()}", f"{len(again)} bytes")
    b6 = self.cal6_blob
    probs = V6R.cal6_problems(b6, tuple(C.MON6), C.QUAL_SETS)
    if (tuple(C.AXIS6), tuple(C.RECIP6)) != (V6R.AXIS6, V6R.RECIP6):
      probs.append(f"consts.AXIS6 / RECIP6 {C.AXIS6} {C.RECIP6} are not v6_rom's {V6R.AXIS6} {V6R.RECIP6}")
    f6 = V6R.cal6_parse(b6)
    back = C.cal6_fields(b6)
    same = all(back[k] == (list(c6[k]) if isinstance(c6[k], (list, tuple)) else c6[k]) for k in back)
    k_ok = self.variant == "R" or (f6["raise_mask"] == 0 and f6["rom_variant"] == 0)
    self.need(len(b6) == CR.CAL6_LENGTH and C.serialise_cal6(c6) == b6 and C.cal6_check(b6) is None and not probs
              and same and f6["rom_variant"] == rv and k_ok, "5.13",
              f"V6 cal6 block: {CR.CAL6_LENGTH} bytes, deterministic, consts.cal6_check and the builder's own rules (v6_rom.cal6_problems: "
              "magic, mask pair inside QUAL_SETS, stage 0..2, ceilings 1..2208, floor 862, rl6 5296..MON6 and non-increasing, the raise's end and the table's largest word as pinned, "
              "runaway count 32..127 or off from 70 to 600, neutral when not raised, an image number when raised, "
              "halfword sum 0) accept it, fields parse back as the calibration's; K: raise_mask 0 and rom_variant 0",
              lambda: f"own rules {probs}; cal6_check {C.cal6_check(b6)}; parse-back equal {same}; rom_variant "
              f"{f6['rom_variant']} (row {rv}); K rule {k_ok}",
              lambda: f"raise_mask {f6['raise_mask']:#x}, stage {f6['stage']}, rom_variant {f6['rom_variant']}, ceil_floor "
              f"{f6['ceil_floor']}, ceil6 {f6['ceil6']}, rl6 {f6['rl6']}, raise ends at raw {f6['v_end']}, largest table word {f6['lim_max']}, runaway count {f6['tc_wa']} from "
              f"{f6['tc_wv']}")
    self.verify_cal_block(blob, cal)
    cid = C.cal_id_of(blob, self.cal53_blob, b6)
    self.need(cid == self.cal_id, "5.14", "V6-B6: CAL_ID equals consts.cal_id_of(main, cal53, cal6) (CRC over all three "
              "blocks)", f"builder {self.cal_id:#06x}, consts {cid:#06x}", f"{cid:#06x}")
    self.confirmed_check(cal)

  def confirmed_check(self, cal):
    """5.9 (revision 2.5), the builder's own comparison, independent of consts.car_refusals and of tags: a car build
    needs a calibration NAME that confirmed_cals.CONFIRMED pins, whose pinned field set is exactly consts.CAL_DEFAULT,
    and every field equal, both in the calibration dict and in the bytes parsed back from the block (5.5). The
    generated rows (clamp/jump/rate) are not owner values: they come from consts.py, whose sha256 the proof stamp pins.
    For a test build the result is reported only."""
    C, CC = self.C, self.CC
    name, ref = self.a.cal, self.CC.CONFIRMED.get(self.a.cal)
    probs = []
    if ref is None:
      probs.append(f"{name} is not a confirmed calibration (confirmed_cals.CONFIRMED has {sorted(CC.CONFIRMED)})")
    else:
      if set(ref) != set(C.CAL_DEFAULT):
        probs.append(f"pinned field set differs from CAL_DEFAULT: missing {sorted(set(C.CAL_DEFAULT) - set(ref))}, "
                     f"extra {sorted(set(ref) - set(C.CAL_DEFAULT))}")
      for k in sorted(C.CAL_DEFAULT):
        want = ref.get(k)
        got_d, got_b = cal.get(k), self.parsed.get(k)
        if self.r28 and k not in self.parsed:   # 2.8: not in the block; the dict is still compared literally
          got_b = want
        norm = (lambda v: list(v) if isinstance(v, (list, tuple)) else v)  # noqa: E731
        if norm(got_d) != norm(want) or norm(got_b) != norm(want):
          probs.append(f"{k}: calibration {got_d!r}, block {got_b!r}, confirmed {want!r}")
    self.confirmed_problems = probs
    if self.a.for_car:
      self.need(not probs, "5.9", "car build: the calibration is pinned literally by confirmed_cals.py, every field, "
                "in the dict and in the bytes", lambda: "; ".join(probs[:8]) + (f" (+{len(probs) - 8} more)" if len(probs) > 8 else ""),
                f"{name}: {len(ref or {})} fields equal ({CC.DECISION})")
    else:
      self.ok("5.9", "confirmed_cals.py (informational on a test build)",
              f"{name}: pinned literally, {len(ref)} fields equal" if not probs else
              f"a car build would refuse: " + "; ".join(probs[:4]) + (f" (+{len(probs) - 4} more)" if len(probs) > 4 else ""))

  def verify_cal_block(self, blob, cal):
    """Parse the bytes back and compare every field; recompute the derived fields, CAL_ID and the sum here."""
    C = self.C
    self.need(len(blob) == C.CAL_LENGTH, "5.3", "block length = consts.CAL_LENGTH", f"{len(blob)} != {C.CAL_LENGTH}",
              f"{len(blob)}")
    off, parsed = 0, {}
    for name, kind, n, o in C.CAL_LAYOUT:
      if o != off:
        self.fail("5.4", "layout contiguous", f"{name} at {o}, expected {off}")
      w = 4 if kind == "s32" else 2
      fmt = f">{n}{'i' if kind == 's32' else 'H'}"
      v = list(struct.unpack_from(fmt, blob, o))
      parsed[name] = v if n > 1 or name in ("spd_axis",) else v[0]
      off += n * w
    self.ok("5.4", "layout contiguous", f"{len(C.CAL_LAYOUT)} fields")
    exp = {"magic": C.CAL_MAGIC, "version": C.CAL_VERSION, "length": C.CAL_LENGTH}
    mism = [k for k, v in exp.items() if parsed[k] != v]
    ax = cal["spd_axis"]
    derived = {"spd_recip_q16": [65536 // (b - a) for a, b in zip(ax, ax[1:])],
               "ff_knee_recip_q24": (1 << 24) // cal["ff_knee_q8"],
               "law_s01_q16": ((65536 - cal["law_shelf_q16"]) << 16) // (cal["law_t1"] - cal["law_t0"]),
               "law_s23_q16": ((cal["law_shelf_q16"] - cal["law_floor_q16"]) << 16) // (cal["law_t3"] - cal["law_t2"])}
    if self.r28:   # 2.8: law_s01_q16 / law_s23_q16 are not in the 2.7 layout (consts.DEAD_27_DERIVED)
      lay = {n_ for n_, _, _, _ in C.CAL_LAYOUT}
      derived = {k: v for k, v in derived.items() if k in lay and k not in C.DEAD_27_DERIVED}
    for k, v in derived.items():
      if parsed[k] != v:
        mism.append(k)
    nfields = 0
    for name, kind, n, o in C.CAL_LAYOUT:
      if name in exp or name in derived or name in ("cal_id", "sum_fix", "seed_n_cmp"):
        continue
      want = cal[name]
      if self.r28 and name == "rl_q10":   # 2.8: None in a calibration means rl_d << 10 (consts.rl_q10_of)
        want = C.rl_q10_of(cal)
      got = parsed[name]
      if (got if isinstance(got, list) else [got]) != (want if isinstance(want, list) else [want]):
        mism.append(name)
      nfields += 1
    if "seed_n" in parsed and "seed_n_cmp" in parsed and parsed["seed_n_cmp"] != (~parsed["seed_n"]) & 0xFFFF:
      mism.append("seed_n_cmp")
    self.need(not mism, "5.5", "every field parsed back equals the calibration (scalars, tables, rows), the derived "
              "fields recomputed here and seed_n_cmp = ~seed_n", f"mismatch in {mism}", f"{nfields} value fields, {len(derived)} derived, 3 header")
    self.parsed = parsed
    # CAL_ID: CRC-16/CCITT-FALSE over the block with cal_id and sum_fix zero (own implementation)
    b = bytearray(blob)
    struct.pack_into(">i", b, C.CAL_OFFSETS["cal_id"][0], 0)
    struct.pack_into(">H", b, C.CAL_LENGTH - 2, 0)
    crc = 0xFFFF
    # revision 3.3: the CRC continues over the cal53 block; V6 (V6-B6): and over the cal6 block
    for x in bytes(b) + (self.cal53_blob or b"") + (getattr(self, "cal6_blob", None) or b""):
      crc ^= x << 8
      for _ in range(8):
        crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    self.need(parsed["cal_id"] == crc, "5.6", "CAL_ID recomputed (CRC-16/CCITT-FALSE, cal_id and sum_fix zeroed; 3.3: continued over cal53)"
              + ("; V6: and over cal6" if getattr(self, "cal6_blob", None) else ""),
              f"stored {parsed['cal_id']:#06x}, computed {crc:#06x}", f"{crc:#06x}")
    s = sum(struct.unpack_from(f">{len(blob) // 2}H", blob)) & 0xFFFF
    self.need(s == 0, "5.7", "u16 sum of the whole block is 0 mod 2^16", f"{s:#06x}")
    try:
      if self.r28:   # 2.8: a field the 2.7 block does not carry is inert in the cave; validate the calibration's value
        vc = {k: (parsed[k] if k in parsed else cal[k]) for k in C.CAL_DEFAULT}
      else:
        vc = {k: parsed[k] for k in C.CAL_DEFAULT}
      for name_, _, _, _ in C.CAL_LAYOUT:
        if name_.endswith("_row"):
          vc[name_] = parsed[name_]
      vc["_tags"] = dict(cal["_tags"])
      if self.cal6_blob is not None:      # the clamp row may rise only above the raise's end, which stands in cal6: parsed back from its bytes as well
        vc["_cal6"] = C.cal6_fields(self.cal6_blob)
      C.validate_cal(vc)
    except ValueError as e:
      self.fail("5.8", "validate_cal on the calibration parsed back from the bytes", str(e))
    self.ok("5.8", "validate_cal on the calibration parsed back from the bytes")
    self.cal_id = crc

  # step 6 -----------------------------------------------------------------------------------------------------------
  def step6_write(self):
    self.log("step 6: write and re-seal")
    C = self.C
    img = bytearray(self.stock)
    self.sites = []

    def put(name, addr, data, expect_old):
      if addr < BOOT_END:
        raise BuildError(f"refused: {name} would write {addr:#x}, inside the boot block 0x0000-0x7FFF")
      for lo, hi, what in self.protected:          # V6: was PROTECTED (protected_for(None) is PROTECTED)
        if addr < hi and lo < addr + len(data):
          raise BuildError(f"refused: {name} {addr:#x}..{addr + len(data) - 1:#x} overlaps protected {what}")
      old = bytes(img[addr:addr + len(data)])
      if expect_old is not None and old != expect_old:
        raise BuildError(f"refused: {name} at {addr:#x}: original bytes {old.hex()[:32]} not {expect_old.hex()[:32]}")
      img[addr:addr + len(data)] = data
      self.sites.append((name, addr, len(data), old, bytes(data)))
    self.put = put
    put("hook literal", C.HOOK_LITERAL, struct.pack(">I", self.entries["main"]), struct.pack(">I", C.LKAS_OUTPUT))
    put("seed hook literal", C.SEED_HOOK_LITERAL, struct.pack(">I", self.entries["seed"]),
        struct.pack(">I", C.SEED_HOOK_STOCK))
    tl = self.text[1] - self.text[0]
    put("cave code", self.text[0], self.cave_blob[:tl], b"\xff" * tl)
    rl = self.rodata[1] - self.text[1]
    if rl:
      put("cave rodata", self.text[1], self.cave_blob[tl:tl + rl], b"\xff" * rl)
    if self.r1t:                 # V6: region 1's tail; the erased bytes before it are written by no site (7.7)
      put(V6R.TAIL_SITE, self.r1t[0], self.r1t_blob(), b"\xff" * (self.r1t[1] - self.r1t[0]))
    put("calibration", C.CAL_ADDR, self.cal_blob, b"\xff" * len(self.cal_blob))
    if self.r2 is not None:      # V5.3: region 2 and cal53, through cave_regions.place (erased targets, guard bands)
      r2b, (c0, c1) = self.r2["blob"], self.r2["code"]
      regs_p = [(CR.R1_ORG, self.cave_blob), (CR.R2_ORG, r2b)]
      blks_p = [(C.CAL_ADDR, self.cal_blob), (CR.CAL53_ADDR, self.cal53_blob)]
      if self.r3 is not None:    # V6: region 3 and cal6 through the same placement
        regs_p.append((self.r3["code"][0], self.r3["blob"]))
        regs_p.append((CR.R4_ORG, self.r4["blob"]))
        blks_p.append((CR.CAL6_ADDR, self.cal6_blob))
      try:
        chk = CR.place(self.stock, regs_p, blks_p)
      except CR.CaveRegionError as e:
        raise BuildError(f"refused: cave_regions.place: {e}")
      put("cave code 2", c0, r2b[:c1 - c0], b"\xff" * (c1 - c0))
      if len(r2b) > c1 - c0:
        put("cave rodata 2", c1, r2b[c1 - c0:], b"\xff" * (len(r2b) - (c1 - c0)))
      put("calibration 53", CR.CAL53_ADDR, self.cal53_blob, b"\xff" * len(self.cal53_blob))
      for lo, hi in ((CR.R1_ORG, CR.R1_ORG + len(self.cave_blob)), (CR.R2_ORG, CR.R2_ORG + len(r2b)),
                     (C.CAL_ADDR, C.CAL_ADDR + len(self.cal_blob)), (CR.CAL53_ADDR, CR.CAL53_ADDR + len(self.cal53_blob))):
        if chk[lo:hi] != img[lo:hi]:
          raise BuildError(f"refused: builder placement differs from cave_regions.place at {lo:#x}..{hi - 1:#x}")
      if self.r3 is not None:    # V6
        r3b, (d0, d1) = self.r3["blob"], self.r3["code"]
        put("cave code 3", d0, r3b[:d1 - d0], b"\xff" * (min(d1, d0 + len(r3b)) - d0))
        if len(r3b) > d1 - d0:
          put("cave rodata 3", d1, r3b[d1 - d0:], b"\xff" * (len(r3b) - (d1 - d0)))
        put("cave code 4", CR.R4_ORG, self.r4["blob"], b"\xff" * len(self.r4["blob"]))
        put("calibration 6", CR.CAL6_ADDR, self.cal6_blob, b"\xff" * len(self.cal6_blob))
        for lo, hi in ((d0, d0 + len(r3b)), self.r4["code"], (CR.CAL6_ADDR, CR.CAL6_ADDR + len(self.cal6_blob))):
          if chk[lo:hi] != img[lo:hi]:
            raise BuildError(f"refused: builder placement differs from cave_regions.place at {lo:#x}..{hi - 1:#x}")
      elif self.cal6_blob is not None:
        raise BuildError("refused: cal6 without region 3")
    elif self.cal53_blob is not None:
      raise BuildError("refused: cal53 without region 2")
    if self.variant == "R":      # V6 (V6-B1, D01): the raised table in both copies; CRC-B and SUM-16 re-sealed below
      # the ruled table has its own speed axis (D24): axis and values, 36 bytes, adjacent in both copies
      rb = V6R.table_bytes(tuple(C.ROM_R_AXIS), tuple(C.ROM_R_VALS))
      sb = V6R.table_bytes(tuple(C.STOCK_LIM_AXIS), tuple(C.STOCK_LIM_VALS))
      put("ROM table (application)", V6R.APP_AXIS, rb, sb)
      put("ROM table (monitor)", V6R.MON_AXIS, rb, sb)
    put("software ID", C.SWID_PATCH_ADDR, bytes([C.SWID_PATCH_BYTE]), bytes([C.SWID_STOCK_BYTE]))
    if self.a.letter != V6R.LETTER_STOCK:      # an own part number (NUMBER5 section 6); 2.4b checked the instruction
      put(V6R.LETTER_SITE, V6R.LETTER_AT, self.a.letter.encode(), V6R.LETTER_STOCK.encode())
    if getattr(C, "TX_ID_SITE", None) is not None:
      put("transmit ID", C.TX_ID_SITE, C.TX_ID_PATCH, C.TX_ID_STOCK)   # revision 3.2: handle 2's ID, 0x6B2 -> 0x219
    before = {n: bytes(img[a:a + k]) for n, a, k in (("crc_a", CRC_A[2], 4), ("crc_b", CRC_B[2], 4), ("sum16", SUM[2], 2))}
    seal(img, SEAL_ORDER)
    for n, a, k in (("crc_a", CRC_A[2], 4), ("crc_b", CRC_B[2], 4), ("sum16", SUM[2], 2)):
      self.sites.append((f"checksum word {n}", a, k, before[n], bytes(img[a:a + k])))
    self.ok("6.1", "writes: hook literal, seed hook literal, cave code, cave rodata, calibration, "
            + ("cave code 2, cave rodata 2, calibration 53 (V5.3), " if self.r2 is not None else "")
            + ("cave code 3, calibration 6, region 1's tail (V6), " if self.r3 is not None else "")
            + ("both ROM tables, axis and values (V6 variant R), " if self.variant == "R" else "") + "software ID, "
            + (f"part number letter '{self.a.letter}', " if self.a.letter != V6R.LETTER_STOCK else "") +
            "transmit ID (revision 3.2 specs); "
            "re-sealed CRC-A, CRC-B, then SUM-16", f"order {SEAL_ORDER}")
    self.img = img

  # step 7 -----------------------------------------------------------------------------------------------------------
  def step7_post(self):
    self.log("step 7: post-conditions")
    C, st, img = self.C, self.stock, self.img
    self.need(len(img) == SIZE, "7.1", "output size", f"{len(img)}")
    self.need(img[:BOOT_END] == st[:BOOT_END], "7.2", "boot block 0x0000-0x7FFF byte-identical", "changed")
    groups = []
    for name, addr, n, old, new in self.sites:
      groups.append((addr, addr + n, name))
    attributed = {}
    for lo, hi, nm in groups:
      for i in range(lo, hi):
        if i in attributed:
          self.fail("7.3", "sites disjoint", f"{i:#x} in {attributed[i]} and {nm}")
        attributed[i] = nm
    diffs = [i for i in range(SIZE) if img[i] != st[i]]
    unatt = [i for i in diffs if i not in attributed]
    per = {}
    for i in diffs:
      if i in attributed:
        per[attributed[i]] = per.get(attributed[i], 0) + 1
    self.need(not unatt, "7.3", "every changed byte attributed to {hook literal, seed hook literal, cave code, cave "
              "rodata, calibration, software ID, transmit ID, checksum words}", f"{len(unatt)} unattributed from {unatt[0]:#x}" if unatt else "",
              f"{len(diffs)} changed: " + ", ".join(f"{k} {v}" for k, v in per.items()))
    allowed_names = {"hook literal", "seed hook literal", "cave code", "cave rodata", "calibration", "software ID",
                     "checksum word crc_a", "checksum word crc_b", "checksum word sum16"}
    if getattr(C, "TX_ID_SITE", None) is not None:
      allowed_names.add("transmit ID")
    import region_checks as RC
    if RC.has_region2(C):      # 3.3: region 2's sites exist only when the spec declares it (placement: 7.4b)
      allowed_names |= set(RC.R2_SITES) | {RC.CAL2_SITE}
    if RC.has_region3(C):      # V6: region 3's sites only when the spec declares it (placement: 7.4c)
      allowed_names |= set(RC.R3_SITES) | {RC.CAL3_SITE, RC.R4_SITE}
      allowed_names.add(V6R.TAIL_SITE)      # region 1's tail (placement: 7.4b)
    if self.variant == "R":    # V6: the two tables, variant R only
      allowed_names |= set(V6R.ROM_SITES)
    if self.a.letter != V6R.LETTER_STOCK:
      allowed_names.add(V6R.LETTER_SITE)
    self.need({nm for _, _, nm in groups} <= allowed_names, "7.4", "only the declared sites exist",
              f"{sorted({nm for _, _, nm in groups} - allowed_names)}")
    m_st, m_im = bytearray(st), bytearray(img)
    for lo, hi, _ in groups:
      m_st[lo:hi] = b"\0" * (hi - lo)
      m_im[lo:hi] = b"\0" * (hi - lo)
    self.need(sha(m_st) == sha(m_im), "7.5", "unchanged-region hash equals stock with the site ranges masked",
              "differs", sha(m_im))
    self.masked_sha = sha(m_im)
    prot = [what for lo, hi, what in self.protected if img[lo:hi] != st[lo:hi]]   # V6: was PROTECTED
    self.need(not prot, "7.6", "limit tables, monitor twin, 0x55108, clamps, 0x4BAB0-0x4BAFF, the three pinned words, "
              "keys and every other protected region unchanged"
              + (f" (V6 variant {self.variant}: the tables, axes and values, for K only; region-3 guards)"
                 if self.variant else ""), f"{prot}", f"{len(self.protected)} regions")
    free = [i for i in range(CAVE_GAP_LO, CAVE_FLASH_END) if i not in attributed and img[i] != 0xFF]
    self.need(not free, "7.7", "cave flash outside the cave and calibration stays 0xFF", f"{len(free)} bytes")
    self.need(img[self.text[0]:self.r1_end] == self.cave_blob and img[C.CAL_ADDR:C.CAL_ADDR + C.CAL_LENGTH] == self.cal_blob
              and S.u32(img, C.HOOK_LITERAL) == self.entries["main"] == self.text[0]
              and S.u32(img, C.SEED_HOOK_LITERAL) == self.entries["seed"]
              and img[C.SWID_PATCH_ADDR] == C.SWID_PATCH_BYTE
              and (getattr(C, "TX_ID_SITE", None) is None or img[C.TX_ID_SITE:C.TX_ID_SITE + 2] == C.TX_ID_PATCH), "7.8",
              "cave, calibration, both hook literals, software ID (and the transmit ID, 3.2) read back as intended",
              "read-back differs",
              f"{C.HOOK_LITERAL:#x} = {self.entries['main']:#010x}, {C.SEED_HOOK_LITERAL:#x} = {self.entries['seed']:#010x}")
    seals = verify_seals(img)
    self.need(all(s[3] for s in seals), "7.9", "all four seals verify on the output (own implementation)",
              f"{[(n, hex(a), hex(b)) for n, a, b, okk in seals if not okk]}",
              "; ".join(f"{n} {a:#x}" for n, a, b, okk in seals))
    self.seals = seals
    if self.variant is None:
      crc_same = img[CRC_A[2]:CRC_A[2] + 4] == st[CRC_A[2]:CRC_A[2] + 4] and img[CRC_B[2]:CRC_B[2] + 4] == st[CRC_B[2]:CRC_B[2] + 4]
      self.need(crc_same, "7.10", "both CRC words unchanged (no changed byte lies in 0xC000-0x1FFDF)", "a CRC word changed")
    else:                      # V6 (V6-B3): per ROM variant, builder/v6_rom.py
      for cid, nm, res, det in V6R.check_710(st, bytes(img), self.variant):
        (self.ok if res == "PASS" else self.fail)(cid, nm, det)
      if self.variant == "R":  # REVIEW 11.191, 11.192, 11.195
        try:
          RCAP.check_or_stop(bytes(img))
          why = ""
        except ValueError as e:
          why = str(e)
        self.need(not why, "7.10b", "the finished table, both copies: at most 1,213 u at 55 and 1,180 u at 60 km/h; the planted rows over them are refused", why)
    # second opinion: the archive's tool (subprocess, file in a private temp dir)
    if not self.a.fix_checksums:
      self.skip("7.11", "second opinion: an independent checksum tool verifies the output", "no EPS_FIX_CHECKSUMS")
    elif os.path.isfile(self.a.fix_checksums):
      os.makedirs(TMP_ROOT, exist_ok=True)
      with tempfile.TemporaryDirectory(dir=TMP_ROOT) as td:
        p = os.path.join(td, "img.bin")
        open(p, "wb").write(img)
        r = subprocess.run([sys.executable, "-I", "-B", self.a.fix_checksums, p], capture_output=True, text=True)
      self.need(r.returncode == 0, "7.11", "second opinion: tools/fix_checksums.py verifies the output",
                r.stdout[-300:], " | ".join(ln.split(" stored")[0].strip() + " OK" for ln in r.stdout.splitlines()))
    else:
      self.fail("7.11", "tools/fix_checksums.py present", self.a.fix_checksums)
    # references in the output: outside the cave, exactly the stock set plus the new hook literal
    ranges = [(CAVE_GAP_LO, CAVE_FLASH_END), RAM_BLOCK]
    r_out = S.scan_refs(bytes(img), ranges, 0, SIZE, aligns=(4, 2, 1))
    import region_checks as RC
    wins = RC.scan_windows(C)          # 3.3: [CAVE_GAP_LO, CAVE_FLASH_END), plus region 2 only when the spec declares it
    outside = lambda lst, k: sorted(x for x in lst if not any(lo <= x[0] < hi for lo, hi in wins))  # noqa: E731
    want4 = sorted(self.stock_scan["word4"] + [(C.HOOK_LITERAL, self.entries["main"]),
                                               (C.SEED_HOOK_LITERAL, self.entries["seed"])])
    diff_keys = [k for k in ("word2", "word1", "movi20", "branch")
                 if outside(r_out[k], k) != outside(self.stock_scan[k], k)]
    self.need(outside(r_out["word4"], "word4") == want4 and not diff_keys, "7.12",
              "outside the cave the output names the cave range exactly where stock did, plus the two hook literals",
              f"word4 {outside(r_out['word4'], 'word4')} vs {want4}; differing classes {diff_keys}")
    for ent, lit, cid in (("main", C.HOOK_LITERAL, "7.13"), ("seed", C.SEED_HOOK_LITERAL, "7.13b")):
      occ_new = S.find_all(bytes(img), struct.pack(">I", self.entries[ent]))
      occ_new_out = [o for o in occ_new if not (self.text[0] <= o < self.r1_end)]
      self.need(occ_new_out == [lit], cid, f"the {ent} entry value {self.entries[ent]:#010x} occurs outside the cave "
                f"only at {lit:#x} (any byte alignment)", f"{[hex(o) for o in occ_new_out]}")
    for v, what, cid in ((C.LKAS_OUTPUT, "the main trampoline's tail-jump literal", "7.14"),
                         (C.SEED_HOOK_STOCK, "the seed trampoline's call literal", "7.14b")):
      occ = S.find_all(bytes(img), struct.pack(">I", v))
      self.need(len(occ) == 1 and self.text[0] <= occ[0] < self.r1_end, cid,
                f"{v:#010x} now occurs once, in the cave ({what})", f"{[hex(o) for o in occ]}", f"{occ[0]:#x}")
    s0, s1 = f188_string(st), f188_string(bytes(img))
    # the spec's text (consts.SWID_F188) is KSD5+3210X+C+00; --letter changes its one letter and nothing else
    let, lp = self.a.letter.encode(), V6R.LETTER_POS
    own = lambda t: t[:lp] + let + t[lp + 1:]   # noqa: E731
    want = own(s0.replace(b"-", b"+"))
    self.need(s0.rstrip(b"\0") == b"KSD5-3210X-C-00" and s1 == want and s1.rstrip(b"\0") == own(self.C.SWID_F188) and len(s1) == 24
              and self.C.SWID_F188 == b"KSD5+3210X+C+00",
              "7.15", f"F188 (did_F188 0x37ED0 executed from the bytes): stock KSD5-3210X-C-00 -> KSD5+3210X+{self.a.letter}+00, "
              "24 bytes, nothing else in the string changes", f"stock {s0!r} out {s1!r}",
              f"{s0.rstrip(bytes(1)).decode()} -> {s1.rstrip(bytes(1)).decode()} (+ {24 - len(s1.rstrip(bytes(1)))} x 00)")
    pos = [i for i in range(24) if s0[i] != s1[i]]
    if self.a.letter == V6R.LETTER_STOCK:
      self.need(pos == [4, 10, 12], "7.16", "the one byte changes F188 positions 4, 10 and 12 only (the three separators)",
                f"{pos}", "4, 10, 12")
    else:
      self.need(pos == [4, 10, lp, 12], "7.16", f"the two bytes change F188 positions 4, 10 and 12 (the three separators) and {lp} "
                f"(the letter, '{V6R.LETTER_STOCK}' to '{self.a.letter}') only", f"{pos}", f"4, 10, {lp}, 12")
    self.f188 = (s0, s1)
    # 7.17: outside the cave window, the changed bytes are exactly the spec's list (consts.STOCK_BYTES_CHANGED)
    inw = lambda a: any(lo <= a < hi for lo, hi in RC.cave_windows(C))   # noqa: E731  3.3: both cave windows
    outside_w = sorted({nm: a for nm, a, k, o, n_ in self.sites if not inw(a) and o != n_}.values())
    spec_sites = sorted(a for a, _, _ in C.STOCK_BYTES_CHANGED)
    changed_out = sorted({i for i in diffs if not inw(i)})
    covered = all(any(a <= i < a + 4 for a in spec_sites) for i in changed_out)
    extra = self.extra_changed()
    if extra:                  # V6 (V6-B2): variant R adds the pinned value bytes and the CRC-B word, by their own lengths
      # V6: the site that holds each pinned run, and covered before spec_sites grows (region_checks.check_717 says why);
      # was: spec_sites = sorted(set(spec_sites) | {a for a, _ in extra}), then covered
      covered = all(any(a <= i < a + 4 for a in spec_sites) or any(a <= i < a + n for a, n in extra) for i in changed_out)
      spec_sites = sorted(set(spec_sites) | RC.declared_site_starts(self.sites, extra))
    self.need(outside_w == spec_sites and covered, "7.17", "outside the cave window the changed sites are exactly "
              "consts.STOCK_BYTES_CHANGED (SWID, seed hook literal, main hook literal, sum word; 3.2: transmit ID)"
              + ("; V6 variant R: plus the pinned table bytes at 0x5665A / 0x1D11A and the CRC-B word 0x1FFE4" if self.variant == "R"
                 else "") + (f"; plus the part number letter {V6R.LETTER_AT:#x}" if self.a.letter != V6R.LETTER_STOCK else ""),  # V6: was "plus D01's value spans 0x5666C / 0x1D12C and the CRC-B word 0x1FFE4"
              f"builder sites {[hex(a) for a in outside_w]}, spec {[hex(a) for a in spec_sites]}, changed bytes "
              f"{[hex(i) for i in changed_out]}", ", ".join(f"{i:#x}" for i in changed_out))
    if self.variant is not None:   # V6: per variant, the changed bytes equal the pinned list exactly
      for cid, nm, res, det in V6R.check_717v(st, bytes(img), self.variant, RC.cave_windows(C), C, self.sites, self.a.letter):
        (self.ok if res == "PASS" else self.fail)(cid, nm, det)
    bad = [(hex(a), img[a:a + len(v)].hex()) for a, v in C.PINNED_STOCK_WORDS if img[a:a + len(v)] != v]
    self.need(not bad, "7.18", "pinned stock words unchanged in the output (ROM 0x56438 = 0x02EE: the 750-tick engage "
              "limit itself is not changed; 0x42FEC = 0x0004F000)", f"{bad}",
              "; ".join(f"{a:#x} = {v.hex()}" for a, v in C.PINNED_STOCK_WORDS))
    # revision 3.3 (V5.3): region 2 0x5B1CC-0x5BFFF on the output (builder/region_checks.py): 7.3b, 7.4b, 7.5b, 7.7b,
    # 7.12b, 7.13c (7.17 above already covers both windows)
    p2 = os.path.join(self.a.cave_dir, "cave2.bin")
    cave2 = open(p2, "rb").read() if os.path.isfile(p2) else None
    if not self.rev6:
      for cid, nm, res, det in RC.post_checks(st, bytes(img), C, self.sites, cave2, with_717=False):
        (self.ok if res == "PASS" else self.fail)(cid, nm, det)
      return
    # V6: region 3 (7.3c-7.13d) and the declared variant-R stock changes; then V6-B4 (7.20*) on the output
    for cid, nm, res, det in RC.post_checks(st, bytes(img), C, self.sites, cave2, with_717=False,
                                            cave3=self.r3["blob"], extra_changed=self.extra_changed(), r1_tail=self.r1t_blob(), cave4=self.r4["blob"]):
      (self.ok if res == "PASS" else self.fail)(cid, nm, det)
    b6 = bytes(img[CR.CAL6_ADDR:CR.CAL6_ADDR + CR.CAL6_LENGTH])
    d_max = struct.unpack_from(">H" if C.CAL_OFFSETS["d_max"][1] != "s32" else ">i", img,
                               C.CAL_ADDR + C.CAL_OFFSETS["d_max"][0])[0]
    self.need(b6 == self.cal6_blob and img[CR.CAL53_ADDR:CR.CAL53_ADDR + CR.CAL53_LENGTH] == self.cal53_blob
              and img[self.r3["code"][0]:self.r3["code"][0] + len(self.r3["blob"])] == self.r3["blob"]
              and d_max == self.cal["d_max"], "7.8c", "V6: region 3, cal6 and cal53 read back as intended; the main "
              "block's d_max as parsed from the image equals the calibration's", f"d_max image {d_max}, cal "
              f"{self.cal['d_max']}", f"d_max {d_max}")
    for cid, nm, res, det in V6R.check_b5h(bytes(img), C.CAL_ADDR, C.CAL_OFFSETS["clamp_row"], C.CAL_OFFSETS["cap_a"], C):
      (self.ok if res == "PASS" else self.fail)(cid, nm, det)      # V6: V6-B5 (h), D10
    for cid, nm, res, det in V6R.check_clamp_row(bytes(img), self.a.cal, C.CAL_ADDR, C.CAL_OFFSETS["clamp_row"]):
      (self.ok if res == "PASS" else self.fail)(cid, nm, det)      # V6: D22, all 601 words
    for cid, nm, res, det in V6R.check_main_diff(bytes(img), self.a.cal, C.CAL_ADDR, C.CAL_OFFSETS):
      (self.ok if res == "PASS" else self.fail)(cid, nm, det)      # V6: only the named words differ from V5.3's
    for cid, nm, res, det in V6R.check_mw_clamp(st, bytes(img)) + V6R.check_fb_limit(st, bytes(img)):
      (self.ok if res == "PASS" else self.fail)(cid, nm, det)      # V6: D19 3.2
    why_t = V6R.twin_refusal(self.a.cal, self.a.for_car)
    (self.fail if why_t else self.ok)("7.20m", "a proof twin is never built for a car", why_t or "not a car build of a twin")
    for cid, nm, res, det in V6R.check_divisor(bytes(img), C.CAL_ADDR, C.CAL_OFFSETS["h_lo"], C.CAL_OFFSETS["hands_t_on"]):
      (self.ok if res == "PASS" else self.fail)(cid, nm, det)      # V6: D19 3.2
    for cid, nm, res, det in V6R.check_ruled(bytes(img), self.a.cal, C.CAL_ADDR, C.CAL_OFFSETS["rl_release_d"], CR.CAL53_ADDR, CR.CAL6_ADDR, C.V6_IMAGE_NO):
      (self.ok if res == "PASS" else self.fail)(cid, nm, det)
    for cid, nm, res, det in V6R.check_b4(st, bytes(img), self.variant, self.a.cal, b6, d_max, C):
      (self.ok if res == "PASS" else self.fail)(cid, nm, det)

  def extra_changed(self):
    """V6 (V6-B2): [(addr, n)] of the stock bytes the image changes beyond consts.STOCK_BYTES_CHANGED (variant R: the
    pinned table bytes and the CRC-B word, v6_rom.STOCK_CHANGED_BY_VARIANT; --letter: its byte); [] for K without a letter
    of its own and for every older build."""
    if self.variant is None:
      return []
    # V6: the pinned list, one definition (was the derived D01 spans:
    # return [(V6R.APP_VALS, V6R.VAL_BYTES), (V6R.MON_VALS, V6R.VAL_BYTES), (CRC_B[2], 4)])
    return V6R.changed_runs(self.variant, self.a.letter)

  # E: car checklist -------------------------------------------------------------------------------------------------
  def car_gate(self, image_sha):
    """--for-car only: proof stamp and owner decision must name exactly this image. Raises BuildError."""
    C = self.C
    probs = []
    why_s = V6R.swid_refusal(bytes(self.img))      # V6: asked again here, whatever 7.15 said, in every build
    if why_s:
      probs.append(f"not for a car: {why_s}")
    if self.rev6:      # V6: the hold on raised images, asked of the spec and of the finished bytes; no switch overrides it
      why_h = V6R.car_hold_refusal(self.a.cal, bytes(self.img), CR.CAL6_ADDR, C)
      if why_h:
        probs.append(f"not for a car: {why_h}")
      why_o = V6R.over_fade_refusal(bytes(self.img), CR.CAL6_ADDR, C)
      if why_o:
        probs.append(f"not for a car: {why_o}")
    st_p, ow_p, fixed = self.a.proof_stamp, self.a.owner_decision, False
    if not st_p or not os.path.isfile(st_p):
      probs.append(f"proof stamp missing ({st_p})")
    else:
      try:
        s = json.load(open(st_p))
        want = {"format": STAMP_FORMAT, "cave_bin_sha256": self.cave_sha, "cave_elf_sha256": self.elf_sha,
                "build_id": C.BUILD_ID, "cal_version": C.CAL_VERSION, "layout_version": C.LAYOUT_VERSION,
                "consts_sha256": self.spec_files["consts.py"], "confirmed_cals_sha256": self.spec_files["confirmed_cals.py"],
                "spec_dir": self.spec_label, "cal_name": self.a.cal, "cal_id": self.cal_id,
                "cal_block_sha256": sha(self.cal_blob), "image_sha256": image_sha}
        for k, v in want.items():
          if s.get(k) != v:
            probs.append(f"proof stamp {k} = {s.get(k)!r}, need {v!r}")
        if self.rev6 and V6FL.applies(image_sha):      # two images, the reviewer's fixed list of each in place of the old suite; image_sha is this build's own
          fixed = True
          probs += V6FL.problems(s, image_sha)
        else:
          res = {p.get("id"): p.get("result") for p in s.get("proofs", [])}
          for pid in REQUIRED_PROOFS:
            if res.get(pid) != "pass":
              probs.append(f"proof {pid} not 'pass' ({res.get(pid)!r})")
          if self.rev6:
            probs += V6G.problems(s, image_sha, os.path.dirname(os.path.abspath(st_p)))
      except (ValueError, AttributeError) as e:
        probs.append(f"proof stamp unreadable: {e}")
    if not ow_p or not os.path.isfile(ow_p):
      probs.append(f"owner decision file missing ({ow_p})")
    else:
      try:
        o = json.load(open(ow_p))
        for k, v in {"format": OWNER_FORMAT, "image_sha256": image_sha, "cal_name": self.a.cal, "cal_id": self.cal_id,
                     "decision": "approved"}.items():
          if o.get(k) != v:
            probs.append(f"owner decision {k} = {o.get(k)!r}, need {v!r}")
        if not o.get("owner") or not o.get("date"):
          probs.append("owner decision lacks owner/date")
      except ValueError as e:
        probs.append(f"owner decision unreadable: {e}")
    if probs:
      raise BuildError("car build refused: " + "; ".join(probs))
    if self.rev6:
      self.ok("E.1c", "consts.v6_for_car says this image may be for a car, and its own cal6 agrees with its name")
    self.ok("E.2", "proof stamp names this cave, spec and image; " + (V6FL.said(image_sha) if fixed else "all WP8 proofs pass"))
    self.ok("E.3", "owner decision names this image")

  # step 8 -----------------------------------------------------------------------------------------------------------
  def emit(self):
    C = self.C
    img = bytes(self.img)
    ih = sha(img)
    if self.a.for_car:
      self.car_gate(ih)
      stem = f"ksd5-m1_b{C.BUILD_ID:02x}_{self.a.cal}_{ih[:12]}"
      kind = "CAR"
    else:
      stem = f"TEST-ONLY-NOT-FOR-CAR_ksd5-m1_b{C.BUILD_ID:02x}_{self.a.cal}_{ih[:12]}"
      kind = "TEST"
    self.stem, self.image_sha = stem, ih
    if self.rev6:          # V6: before anything is written, the car gate's image too
      try:
        V6REG.claim(self.a.v6_register, C.BUILD_ID, self.cal_id, ih, "MUTANT" if self.a.mutant else kind, self.a.cal, self.a.mutant or "")
      except V6REG.RegisterError as e:
        raise BuildError(f"CAL_ID: {e}") from None
    os.makedirs(self.a.out, exist_ok=True)
    banner = ("TEST IMAGE: built with serialise_cal(for_car=False). NOT FOR A CAR. Never flash this file to a vehicle."
              if kind == "TEST" else f"CAR candidate for one image only: {V6FL.said(ih)}. Emulator-proven only." if self.rev6 and V6FL.applies(ih) else
              "CAR candidate: every builder gate passed. Emulator-proven only.")
    files = {}
    files[stem + ".bin"] = img
    files[stem + ".bin.sha256"] = f"{ih}  {stem}.bin\n".encode()
    files[stem + ".map.txt"] = self.map_text(banner).encode()
    files[stem + ".cal.txt"] = self.cal_text(banner).encode()
    files[stem + ".diff.json"] = (json.dumps(self.diff_json(kind, ih), indent=1, sort_keys=True) + "\n").encode()
    files[stem + ".report.txt"] = self.report_text(kind, ih, banner).encode()
    for n, b in files.items():
      with open(os.path.join(self.a.out, n), "wb") as f:
        f.write(b)
    self.outputs = {n: sha(b) for n, b in files.items()}
    return stem, ih

  def spec_line(self):
    return (f"spec {self.spec_label} consts.py sha256 {self.consts_sha}; cave generated from {self.cave_spec_dir} "
            f"consts.py sha256 {self.cave_consts_sha}")

  def inputs_block(self):
    return {"stock": {"file": os.path.basename(self.a.stock), "sha256": STOCK_SHA256},
            "cave_bin": {"sha256": self.cave_sha, "bytes": len(self.cave_blob)}, "cave_elf": {"sha256": self.elf_sha},
            **({"cave2_bin": {"sha256": self.r2["sha"], "bytes": len(self.r2["blob"])},
                "cave2_elf": {"sha256": self.r2["elf_sha"]}} if self.r2 is not None else {}),
            **({"cave3_bin": {"sha256": self.r3["sha"], "bytes": len(self.r3["blob"])},     # V6
                "cave3_elf": {"sha256": self.r3["elf_sha"]}} if getattr(self, "r3", None) is not None else {}),
            "spec": self.spec_files, "spec_dir": self.spec_label, "consts_sha256": self.consts_sha,
            "cave_spec_dir": self.cave_spec_dir, "cave_consts_sha256": self.cave_consts_sha,
            "calibration": self.a.cal, "builder": BUILDER_VERSION,
            "builder_sha256": {f: sha(open(os.path.join(HERE, f), "rb").read()) for f in ("build_m1.py", "sh2a_scan.py",
                                                                                         "region_checks.py")
                               + (("v6_rom.py", "v6_gate.py", "v6_fixed_list.py", "v6_register.py", "rom_cap_check.py") if self.rev6 else ())},
            **({"v6_register": {"file": os.path.basename(self.a.v6_register), "own": os.path.realpath(self.a.v6_register) == os.path.realpath(V6REG.REGISTER)}} if self.rev6 else {}),
            **({"v6_owner_decisions_sha256": sha(open(V6G.DECISIONS, "rb").read()) if os.path.isfile(V6G.DECISIONS) else None} if self.rev6 else {}),
            "tools": getattr(self, "tool_versions", {})}

  def diff_json(self, kind, ih):
    st, img = self.stock, self.img
    runs, i = [], 0
    att = {}
    for name, addr, n, old, new in self.sites:
      for k in range(addr, addr + n):
        att[k] = name
    while i < SIZE:
      if img[i] != st[i]:
        j = i
        while j < SIZE and img[j] != st[j] and att.get(j) == att.get(i):
          j += 1
        runs.append({"start": i, "end": j, "site": att.get(i, "UNATTRIBUTED"), "bytes": j - i})
        i = j
      else:
        i += 1
    return {"format": "zoompilot-eps-m1-diff/1", "kind": kind, "image_sha256": ih, "stock_sha256": STOCK_SHA256,
            "masked_unchanged_sha256": self.masked_sha, "inputs": self.inputs_block(),
            "sites": [{"name": n, "start": a, "end": a + k, "old_sha256": sha(o), "new_sha256": sha(nw),
                       "old_hex": o.hex() if k <= 8 else None, "new_hex": nw.hex() if k <= 8 else None,
                       "changed_bytes": sum(1 for x, y in zip(o, nw) if x != y)} for n, a, k, o, nw in self.sites],
            "changed_runs": runs, "changed_bytes": sum(r["bytes"] for r in runs),
            "unattributed": [r for r in runs if r["site"] == "UNATTRIBUTED"],
            "seals": [{"name": n, "stored": s, "computed": c, "ok": okk} for n, s, c, okk in self.seals],
            "cal": {"name": self.a.cal, "cal_id": self.cal_id, "block_sha256": sha(self.cal_blob),
                    "for_car": self.a.for_car, "car_refusals": [[r, n] for r, n in self.refusals]},
            "f188": {"stock": self.f188[0].hex(), "image": self.f188[1].hex()},
            "entries": {k: {"address": self.entries[k], "functions": v["functions"], "stack_depth": v["stack_depth"],
                            "resolved_writes": [[a, z] for a, z in v["writes"]],
                            "unresolved_reads": [list(x) for x in v["unresolved_reads"]]}
                        for k, v in self.entry_report.items()},
            "confirmed_cals": {"name": self.a.cal, "problems": self.confirmed_problems},
            **({"v6": {"image": self.a.cal, "rom_variant": self.variant, "steps": sorted(self.C.V6_STEPS),
                       "row_set": self.C.V6_ROW_SET, "image_no": self.C.V6_IMAGE_NO, "part_letter": self.a.letter,
                       "tail_sha256": sha(self.r1t_blob()), "rom_axis": V6R.table(img, V6R.APP_AXIS, V6R.APP_VALS)[0],
                       "cal53_sha256": sha(self.cal53_blob), "cal6_sha256": sha(self.cal6_blob), "cal6_hex": self.cal6_blob.hex(),
                       "rom_application": V6R.table(img, V6R.APP_AXIS, V6R.APP_VALS)[1],
                       "rom_monitor": V6R.table(img, V6R.MON_AXIS, V6R.MON_VALS)[1]}} if self.rev6 else {}),   # V6
            "checks": [{"id": c, "name": n, "result": r, "detail": d} for c, n, r, d in self.checks]}

  def map_text(self, banner):
    C = self.C
    tx0, tx1, ro1 = self.text[0], self.text[1], self.rodata[1]
    ce = C.CAL_ADDR + C.CAL_LENGTH
    rows = [
      (0x00000, 0x07FFF, "boot block G0H7W11C (stock, never written)"),
      (0x08000, 0x0BFFF, "CCP kernel area (stock)"),
      (0x0C000, 0x0FFFF, "application, CRC-32 block A (stock)"),
      (0x10000, 0x1FFDF, "application, CRC-32 block B (stock)"),
      (0x1FFE0, 0x1FFE3, "CRC-32 A word (recomputed, unchanged)"),
      (0x1FFE4, 0x1FFE7, "CRC-32 B word (recomputed, unchanged)"),
      (C.SWID_PATCH_ADDR, C.SWID_PATCH_ADDR, f"software ID byte: {C.SWID_STOCK_BYTE:#04x} -> {C.SWID_PATCH_BYTE:#04x} "
       "(F188 KSD5+3210X+C+00)"),
      *([(V6R.LETTER_AT, V6R.LETTER_AT, f"part number letter: '{V6R.LETTER_STOCK}' -> '{self.a.letter}' (F188 KSD5+3210X+{self.a.letter}+00)")]
        if self.a.letter != V6R.LETTER_STOCK else []),
      (C.SEED_HOOK_LITERAL, C.SEED_HOOK_LITERAL + 3, f"seed hook literal: {C.SEED_HOOK_STOCK:#010x} -> "
       f"{self.entries['seed']:#010x} (read by {C.SEED_CALL_SITE - 2:#x}, called by jsr/n at {C.SEED_CALL_SITE:#x})"),
      (C.HOOK_LITERAL, C.HOOK_LITERAL + 3, f"hook literal: {C.LKAS_OUTPUT:#010x} -> {self.entries['main']:#010x}"),
      *([(C.TX_ID_SITE, C.TX_ID_SITE + 1, f"transmit ID table, handle {C.TX_HANDLE_FAST}: {C.ADDR_FB_FAST_31:#x} -> "
          f"{C.ADDR_FB_FAST:#x} (ID << 2: {C.TX_ID_STOCK.hex()} -> {C.TX_ID_PATCH.hex()})")]
        if getattr(C, "TX_ID_SITE", None) is not None else []),
      (0x4BAB0, 0x4BAB0, "stock init-data byte 0x00 (untouched)"),
      (0x4BAB1, 0x4BAFF, "erased gap (untouched)"),
      (tx0, tx1 - 1, f"cave .text ({tx1 - tx0} bytes; cave_entry {tx0:#x}, seed_entry {self.entries['seed']:#x}, "
       f"_angle_tick {self.cave_elf['symbols'].get('_angle_tick', 0):#x})"),
      (tx1, ro1 - 1, f"cave .rodata ({ro1 - tx1} bytes)"),
      *([(ro1, self.r1t[0] - 1, f"free, 0xFF ({self.r1t[0] - ro1} bytes)"),
         (self.r1t[0], self.r1t[1] - 1, f"cave region 1's tail ({self.r1t[1] - self.r1t[0]} bytes; _{R1T_FUNCTION})")] if self.r1t else []),
      (self.r1_end, C.CAL_ADDR - 1, f"free, 0xFF ({C.CAL_ADDR - self.r1_end} bytes)"),
      (C.CAL_ADDR, ce - 1, f"calibration block '{self.a.cal}' CAL_ID {self.cal_id:#06x} ({C.CAL_LENGTH} bytes)"),
      (ce, 0x4FFFF, f"free, 0xFF ({0x50000 - ce} bytes)"),
      *(self.map_rows_r2() if self.r2 is not None else []),
      *(self.map_rows_v6() if getattr(self, "r3", None) is not None else []),
      (0x5FF80, 0x5FF81, f"SUM-16 word: {S.u16(self.stock, 0x5FF80):#06x} -> {S.u16(self.img, 0x5FF80):#06x}"),
      (0x5FFFE, 0x5FFFF, "validity key complement 0xB7C8 (untouched)"),
      (C.STATE_BASE, C.STATE_BASE + C.STATE_SIZE - 1, f"RAM: main cave state block ({C.STATE_USED:#x} of "
       f"{C.STATE_SIZE:#x} bytes used)"),
      (C.SEED_BASE, C.SEED_BASE + C.SEED_SIZE - 1, f"RAM: engage-seed block ({C.SEED_USED:#x} of {C.SEED_SIZE:#x} "
       "bytes used)"),
      (C.DEB_CTR, C.DEB_CTR + 1, "RAM: stock engage counter, the seed routine's one stock write (750 - seed_n)"),
    ]
    out = [banner, f"image sha256 {self.image_sha}", self.spec_line(), ""]
    out += [f"{a:#010x}-{b:#010x}  {t}" for a, b, t in rows]
    out += ["", "cave symbols:"]
    out += [f"  {v:#010x} {k}" for k, v in sorted(self.cave_elf["symbols"].items(), key=lambda kv: (kv[1], kv[0]))
            if self.text[0] <= v < self.r1_end]
    return "\n".join(out) + "\n"

  def map_rows_r2(self):
    r2e = CR.R2_ORG + len(self.r2["blob"])
    return [(CR.GUARDS[0][0], CR.GUARDS[0][1] - 1, "V5.3 guard band, 0xFF (untouched)"),
            (CR.R2_ORG, r2e - 1, f"cave region 2 ({len(self.r2['blob'])} bytes; "
             + ", ".join(f"{k} {v:#x}" for k, v in sorted(self.r2["syms"].items(), key=lambda kv: kv[1])
                         if k.lstrip("_") in {n for _, _, n in CR.r2_lits(self.C).values()}) + ")"),
            (r2e, CR.R2_END - 1, f"free, 0xFF ({CR.R2_END - r2e} bytes)"),
            (CR.CAL53_ADDR, CR.CAL53_ADDR + CR.CAL53_LENGTH - 1, f"cal53 block ({self.cal53_blob.hex()})"),
            (CR.GUARDS[1][0], CR.GUARDS[1][1] - 1, "V5.3 guard band, 0xFF (untouched)")]

  def map_rows_v6(self):
    """V6: region 3, cal6 and the two limit tables (both variants)."""
    org, r3e = self.r3["code"][0], self.r3["code"][0] + len(self.r3["blob"])
    g = CR.guards3(org)
    lits = {n for _, _, n in CR.v6_lits(self.C).values()}
    ta, tv = V6R.table(self.img, V6R.APP_AXIS, V6R.APP_VALS)
    state = "variant R, written" if self.variant == "R" else "variant K, stock (untouched)"
    return [(V6R.MON_AXIS, V6R.MON_END - 1, f"monitor limit table ({state}): axis {ta}, values {tv}"),
            (V6R.APP_AXIS, V6R.APP_END - 1, f"application limit table ({state}): axis {ta}, values {tv}"),
            (g[0][0], g[0][1] - 1, "V6 guard band, 0xFF (untouched)"),
            (org, r3e - 1, f"cave region 3 ({len(self.r3['blob'])} bytes; "
             + ", ".join(f"{k} {v:#x}" for k, v in sorted(self.r3["syms"].items(), key=lambda kv: kv[1])
                         if k.lstrip("_") in lits) + ")"),
            (r3e, CR.R3_END - 1, f"free, 0xFF ({CR.R3_END - r3e} bytes)"),
            (CR.CAL6_ADDR, CR.CAL6_ADDR + CR.CAL6_LENGTH - 1, f"cal6 block ({self.cal6_blob.hex()})"),
            (g[1][0], g[1][1] - 1, "V6 guard band, 0xFF (untouched)")]

  def cal_text(self, banner):
    C = self.C
    cal, tags = self.cal, self.cal["_tags"]
    out = [banner, self.spec_line(), f"calibration '{self.a.cal}' at {C.CAL_ADDR:#x}, {C.CAL_LENGTH} bytes, CAL_ID {self.cal_id:#06x}, "
           f"CAL_VERSION {C.CAL_VERSION}, block sha256 {sha(self.cal_blob)}",
           "car refusals (consts.car_refusals): " + ("none" if not self.refusals else
                                                      "; ".join(f"{r}: {', '.join(n)}" for r, n in self.refusals)), ""]
    for name, kind, n, o in C.CAL_LAYOUT:
      addr = C.CAL_ADDR + o
      if name in CAL_HEADER_DERIVED:
        v = struct.unpack_from(f">{n}{'i' if kind == 's32' else 'H'}", self.cal_blob, o)
        out.append(f"{addr:#07x} {name:20s} {kind}x{n:<3d} {list(v) if n > 1 else v[0]}   [{CAL_HEADER_DERIVED[name]}]")
        continue
      v = cal[name]
      if name.endswith("_row"):
        tag = tags.get(name, "[decision] generated by consts from the panda model and CAP (lock angle [open])")
        out.append(f"{addr:#07x} {name:20s} u16x{n}  min {min(v)} max {max(v)} sha256 {sha(struct.pack(f'>{n}H', *v))[:16]}   {tag}")
        for k in range(0, n, 20):
          out.append(f"           v_raw {k:3d}: " + " ".join(f"{x:5d}" for x in v[k:k + 20]))
        continue
      out.append(f"{addr:#07x} {name:20s} {kind}x{n:<3d} {v}   {tags.get(name, '?')}")
    return "\n".join(out) + "\n"

  def report_text(self, kind, ih, banner):
    lines = [banner, self.spec_line(), "", f"kind: {kind}", f"image sha256: {ih}", f"stock sha256: {STOCK_SHA256}",
             f"cave.bin sha256: {self.cave_sha}", f"cave.elf sha256: {self.elf_sha}",
             *([f"cave2.bin sha256: {self.r2['sha']}", f"cave2.elf sha256: {self.r2['elf_sha']}"] if self.r2 is not None else []),
             *([f"cave3.bin sha256: {self.r3['sha']}", f"cave3.elf sha256: {self.r3['elf_sha']}",            # V6
                f"V6 image {self.a.cal}: ROM variant {self.variant}, cal6 sha256 {sha(self.cal6_blob)}"]
               if getattr(self, "r3", None) is not None else []),
             f"calibration: {self.a.cal}, CAL_ID {self.cal_id:#06x}, for_car {self.a.for_car}",
             "car refusals: " + ("none" if not self.refusals else "; ".join(f"{r}: {', '.join(n)}" for r, n in self.refusals)),
             f"spec BUILD_ID {self.C.BUILD_ID:#04x}, CAL_VERSION {self.C.CAL_VERSION}, LAYOUT_VERSION {self.C.LAYOUT_VERSION}",
             f"spec files: {json.dumps(self.spec_files, sort_keys=True)}",
             f"F188: {self.f188[0].rstrip(bytes(1)).decode()} -> {self.f188[1].rstrip(bytes(1)).decode()}",
             f"flash-range numeric constants in the cave: {[hex(v) for v in self.cave_flash_consts]}",
             "confirmed_cals.py: " + ("pinned literally" if not self.confirmed_problems else
                                      "NOT pinned (a car build refuses): " + "; ".join(self.confirmed_problems[:4])),
             "entries: " + "; ".join(f"{k} {self.entries[k]:#x}: {len(v['functions'])} functions, stack {v['stack_depth']} "
                                     f"bytes, {len(v['writes'])} resolved write sites, {len(v['unresolved_reads'])} "
                                     "unresolved reads" for k, v in self.entry_report.items()),
             "", "checks:"]
    lines += [f"  {r} {c:5s} {n}" + (f"\n          {d}" if d else "") for c, n, r, d in self.checks]
    lines += ["", "changed sites:"]
    lines += [f"  {a:#07x}..{a + k - 1:#07x} {n:24s} {k:5d} bytes" + (f"  {o.hex()} -> {nw.hex()}" if k <= 4 else "")
              for n, a, k, o, nw in self.sites]
    return "\n".join(lines) + "\n"


CAL_HEADER_DERIVED = {"magic": "header 'MZA1'", "version": "header CAL_VERSION", "length": "header CAL_LENGTH",
                      "cal_id": "CRC-16/CCITT-FALSE, recomputed by the builder",
                      "spd_recip_q16": "derived by serialise_cal, recomputed by the builder",
                      "law_s01_q16": "derived", "law_s23_q16": "derived", "ff_knee_recip_q24": "derived",
                      "seed_n_cmp": "~seed_n, the complement the seed routine checks (written by serialise_cal)",
                      "sum_fix": "u16 sum of the block = 0"}


CHECKLIST = f"""Before a car build is even attempted (build_m1.py --for-car enforces every item; it refuses if any is missing):

E.1 The calibration passes consts.car_refusals: no PLACEHOLDER tag, no "owner confirmation pending", no tag starting
    with [open], no [test only] tag, and (spec 2.5) no field that differs from the confirmed set its tag claims.
    serialise_cal(for_car=True) is the only way the car block is made, and the builder never bypasses it (5.2).
    Under spec 2.5 it accepts cal_fd_r5 and cal_target_r5 only.
E.1b (5.9, the builder's own comparison, independent of tags and of car_refusals) The calibration's NAME is in
    spec/confirmed_cals.py CONFIRMED, its pinned field set is exactly consts.CAL_DEFAULT, and every field equals the
    pinned value both in the calibration and in the bytes of the block. Anything else refuses.
E.2 A proof-suite stamp (--proof-stamp FILE, JSON) written by the WP8 suite for exactly this build (for the one image
    in v6_fixed_list.py the reviewer's fixed list stands in place of proofs, because the suite did not run on it):
      format            "{STAMP_FORMAT}"
      cave_bin_sha256   SHA256 of cave.bin       cave_elf_sha256  SHA256 of cave.elf
      build_id, cal_version, layout_version, consts_sha256 (the loaded spec's consts.py), confirmed_cals_sha256,
      spec_dir (e.g. "spec25")
      cal_name, cal_id, cal_block_sha256         the calibration block that was proven
      image_sha256      the image that was proven; the test path of this builder emits byte-identical image bytes
                        for the same calibration (serialise_cal's for_car flag only adds the refusal check), so the
                        suite proves the --test image and the car build must reproduce its SHA256
      proofs            [{{"id": ID, "result": "pass", ...}}] for each of {', '.join(REQUIRED_PROOFS)}
E.3 An owner decision file (--owner-decision FILE, JSON): format "{OWNER_FORMAT}", image_sha256 (same image),
    cal_name, cal_id, decision "approved", owner, date (and any free-text conditions).
E.4 Every check of steps 1-7 passes on the car build itself (the same checks as for a test image).
No proof stamp and no owner decision file exist today, so every --for-car build refuses.
The builder never calls an image "ready for the car"; the last word stays "emulator-proven, with these limits".
"""


def parse_args(argv=None):
  ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  ap.add_argument("--checklist", action="store_true")
  ap.add_argument("--stock", default=DEF_STOCK)
  ap.add_argument("--cave-dir")
  ap.add_argument("--cave-sha256", default=None, help="optional: refuse unless cave.bin has this SHA256")
  ap.add_argument("--cave2-sha256", default=None, help="optional (V5.3): refuse unless cave2.bin has this SHA256")
  ap.add_argument("--rev32", action="store_true", help="consts.set_rev33(False) first: the V5.2 layout (no region 2)")
  ap.add_argument("--v6", action="store_true", help="V6: consts.set_rev6(True) first (three regions; --cal names a V6 "
                  "image K-S0 / R-S0 / R-S1); V6=1 in the environment does the same")
  ap.add_argument("--v6-steps", default=None, type=lambda t: [int(x) for x in t.split(",") if x],
                  help="V6: the COND steps built, e.g. 7,8 (default: consts' own, V6_COND in the environment)")
  ap.add_argument("--letter", default=V6R.LETTER_STOCK, choices=(V6R.LETTER_STOCK, *V6R.LETTERS_OWN), help="V6: the letter of the part number "
                  f"F188 KSD5+3210X+?+00, one byte at {V6R.LETTER_AT:#x}; default '{V6R.LETTER_STOCK}', stock's, nothing written")
  ap.add_argument("--cave3-sha256", default=None, help="optional (V6): refuse unless cave3.bin has this SHA256")
  ap.add_argument("--cal")
  g = ap.add_mutually_exclusive_group()
  g.add_argument("--test", action="store_true")
  g.add_argument("--for-car", action="store_true")
  ap.add_argument("--out")
  ap.add_argument("--spec", default=os.environ.get("EPS_SPEC_DIR") or os.path.join(EA, "spec30"),
                  help="spec folder (spec = 2.1, spec22, spec23); default EPS_SPEC_DIR, else eps_angle/spec")
  ap.add_argument("--listing", default=DEF_LISTING)
  ap.add_argument("--datarefs", default=os.environ.get("EPS_DATAREFS") or None,
                  help="your own data-reference table for 3.9Lb (default EPS_DATAREFS); without it --test SKIPs 3.9Lb "
                  "and --for-car refuses")
  ap.add_argument("--fix-checksums", default=DEF_FIXCHK)
  ap.add_argument("--toolchain", default=DEF_TC)
  ap.add_argument("--capstone-python", default=DEF_CAPSTONE)
  ap.add_argument("--wp6-review", default=None, help="default: firmware/review")
  ap.add_argument("--v6-register", default=os.environ.get("V6_IMAGE_REGISTER") or V6REG.REGISTER, help="V6: the register of all images built so far (builder tests: V6_IMAGE_REGISTER, a file of their own)")
  ap.add_argument("--mutant", default="", metavar="WHY", help="V6: a broken image for the proof, with the release's calibration on purpose; never with --for-car")
  ap.add_argument("--proof-stamp")
  ap.add_argument("--owner-decision")
  a = ap.parse_args(argv)
  if a.mutant and a.for_car:
    ap.error("--mutant is a broken image for the proof, never for a car")
  if not a.checklist and not a.stock:
    ap.error("set EPS_STOCK_IMAGE (or --stock) to your own stock image backup")
  if not a.checklist and not a.toolchain:
    ap.error("set SH_TC (or --toolchain) to the sh-elf binutils install prefix")
  if not a.checklist:
    miss = [n for n in ("cave_dir", "cal", "out") if not getattr(a, n)]
    if miss:
      ap.error("missing " + ", ".join("--" + m.replace("_", "-") for m in miss))
    if not (a.test or a.for_car):
      ap.error("say --test or --for-car")
  if a.letter != V6R.LETTER_STOCK and not (a.v6 or os.environ.get("V6") == "1"):
    ap.error("--letter is V6's (--v6, or V6=1 in the environment)")
  return a


def run(argv=None, log=print):
  a = parse_args(argv)
  if a.checklist:
    log(CHECKLIST)
    return None
  b = Build(a, log)
  b.load_spec()
  if a.for_car:
    log(CHECKLIST)
  b.step1_stock()
  b.step2_sites()
  b.step3_refs()
  b.step4_cave()
  b.step5_cal()
  b.step6_write()
  b.step7_post()
  stem, ih = b.emit()
  log(f"wrote {stem}.bin sha256 {ih} ({'TEST IMAGE, NOT FOR A CAR' if not a.for_car else 'car build'})")
  return b


def main():
  try:
    run()
  except BuildError as e:
    print(f"REFUSED: {e}", file=sys.stderr)
    sys.exit(2)
  except Exception as e:  # noqa: BLE001  any internal error also refuses (fail closed); the traceback is printed
    import traceback
    traceback.print_exc()
    print(f"REFUSED (internal error): {e!r}", file=sys.stderr)
    sys.exit(3)


if __name__ == "__main__":
  main()
