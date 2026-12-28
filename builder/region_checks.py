#!/usr/bin/env python3
"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Revision 3.3 (V5.3): the builder's checks for the second cave code region, 0x5B1CC-0x5BFFF.

In the stock image 0x5B1CC-0x5BFFF is one erased (0xFF) run of 3636 bytes. Below it, stock's 42-entry self-test
function table 0x5B124-0x5B1CB (read only by the loop at 0x5A00A) ends on the byte before; above it stock code resumes
at 0x5C000. The region is inside SUM-16 (0xC000-0x5FF7F, re-sealed by the builder) and outside CRC A/B. Layout source
of truth: consts.CAVE_REGIONS = ((start, end exclusive), ...); a spec without it is ((0x4BB00, CAL_ADDR),), and a
revision 3.3 spec (BUILD_ID >= 0x15) without it is refused. The whole erased run 0x5B1CC-0x5BFFF is region 2's flash
window (like 0x4BAB1-0x4FFFF for region 1); CAVE_REGIONS[1] is the code window inside it (V5.3: 0x5B200..0x5BEFF,
cave2.bin from its start), and consts.CAL53_ADDR / CAL53_LENGTH the region-2 calibration block (V5.3: 0x5BF00, 12
bytes), outside the code window. Everything else in the run (V5.3: guards 0x5B1CC-0x5B1FF and 0x5BF0C-0x5BFFF, and
the code window past cave2.bin) stays 0xFF.

Two groups of pure functions, each returning [(check id, name, "PASS" / "FAIL" / "SKIP", detail)]:
- stock_checks(stock, C, listing, datarefs): build step 3. Nothing in stock names region 2: a brute-force scan of
  every 32-bit window (any alignment), every halfword decoded as movi20/movi20s, bra/bsr/bt/bf/bt.s/bf.s, mova and
  mov.l/mov.w @(disp,PC); the hits are exactly pinned data (none an instruction or a literal); the listing has no
  instruction or annotation in or into region 2 and the data references (Ghidra's resolved computed references) have
  none; the only computed reference ending at region 2 (the self-test table) is bounded by its loop.
- post_checks(stock, image, C, sites, cave2): build step 7, on the output. Region 2's changed bytes are attributed to
  declared region-2 sites, the sites sit in their windows, the flash block around region 2 is stock, the unused tail is
  0xFF, and no byte outside the cave windows names region 2 except where stock already did (4 odd-address data windows).
  check_717() is 7.17 with both windows (the builder's 7.17 uses cave_windows() for the same window set).

CLI: region_checks.py --image IMG [--cave-dir DIR] [--spec DIR] [--stock IMG] [--listing TXT] [--datarefs TSV]
runs both groups against a finished image (sites derived from cave2.bin) and exits 1 on any FAIL. Stdlib only.
V6: [--variant K|R] judges a V6 image (consts.set_rev6(True), cave3.bin from --cave-dir, 7.5b / 7.17 against
limit_tables's pinned list of the variant, plus limit_tables's 7.17 and 7.10); a spec declaring region 3 without --variant, or
--variant without region 3 or cave3.bin, is refused (exit 2), never judged as two regions. A V6 image also has region 1's
tail (cave1t.bin at cave_regions.R1T_ORG, 7.4b and 7.7t), and [--letter D] is the part number's letter it was built with.
"""
import argparse
import hashlib
import importlib.util
import os
import re
import struct
import sys

SIZE = 0x60000
BOOT_END = 0x8000
R1_LO = 0x4BB00                    # region 1 start (consts.CAVE_START)
R2_LO, R2_HI = 0x5B1CC, 0x5C000    # region 2 [lo, hi): stock's erased run 0x5B1CC-0x5BFFF [read]
R2_MAX = R2_HI - R2_LO             # 3636 bytes
CAVE1_FLASH = (0x4BAB1, 0x50000)   # region 1's flash window as the builder scans it (gap, cave, calibration)
FLASH_BLOCK = (0x50000, 0x60000)   # flash table entry holding region 2 (vbf.GUARD); erased/written on every install
SUM_WORD = 0x5FF80
SUM_RANGE = (0x0C000, 0x5FF80)
CRC_RANGE = (0x0C000, 0x1FFE0)
NEAR = 0x1000                      # 3.13L: data-pointer bases this close to region 2 are listed and pinned
R1_SITES = ("cave code", "cave rodata")
TAIL_SITE = "cave tail"            # V6: region 1's tail (limit_tables.TAIL_SITE; place and bound cave_regions.R1T_ORG, R1T_END)
R2_SITES = ("cave code 2", "cave rodata 2")
CAL2_SITE = "calibration 53"       # the region-2 calibration block (consts.CAL53_ADDR, CAL53_LENGTH)
REV33_BUILD = 0x15                 # BUILD_ID of revision 3.3: CAVE_REGIONS must be declared
# V6 (V6-L3): region 3, code at consts.R3_ORG .. <R3_END and the cal6 block at CAL6_ADDR (cave_regions.py), inside the stock erased
# run 0x5749E-0x57BFF (inside SUM-16, outside CRC A/B, in flash block 0x50000-0x5FFFF). Examined only when the spec
# declares three regions (consts.REV6); a V5.3 spec gives exactly the V5.3 checks and outputs.
R3_LO, R3_HI = 0x5749E, 0x57C00
R3_MAX = R3_HI - R3_LO             # 1890 bytes
R3_SITES = ("cave code 3", "cave rodata 3")
CAL3_SITE = "calibration 6"        # the region-3 calibration block (consts.CAL6_ADDR, CAL6_LENGTH)
# 3.12c: the only brute-force hits naming 0x5749E-0x57BFF in stock [read]. The movi20 at 0x31070 is a listed instruction
# whose r0 is a multiplier (`mulr r0,r5` at 0x31078, r0 overwritten by `mov.b @(4,r6),r0` at 0x3107C), not an address;
# the rest lie in stock's data tables 0x56000-0x59FFF, where the listing has no instruction.
PINNED_R3_MOVI20 = {0x31070: 0x5761A}
MULR_AT = (0x31070, (0x0050, 0x761A, 0x625F, 0x654F, 0x4580, 0x6E63, 0x8464))   # movi20 #0x5761a,r0 .. mov.b @(4,r6),r0
PINNED_R3_BRANCH = {0x56936: 0x57840, 0x56938: 0x57842, 0x5823E: 0x578B2}
PINNED_R3_PCREL = {0x57300: 0x574F8}
STOCK_DATA = (0x56000, 0x5A000)    # stock data tables, no listed instruction [read]
# 3.13Lc: the census of aligned stock words whose value is a data (not instruction) address within 4 KB of region 3:
# 119 words, nearest below 0x56E8A (1556 bytes under the run), nearest above 0x57C00 (the run's exclusive end, DATA at
# 0x28688, not inside it). Pinned by count and sha256 of the sorted "addr=value" list; bounding the computed reads from
# these bases is proof 8.1's (V6_IMPL_SPEC section 7), not the builder's.
R3_NEAR = (119, "32687e048ee1ef9ef0d0c39479c92c761dd26e70212bd6ed9bd53c07053f84fc", 0x56E8A, 0x57C00)

# stock's self-test dispatch (3.13): the loop at 0x5A00A..0x5A026 calls the 42 function pointers of the table 0x5B124
# through `mov.l @(r0,r6),r2`, r6 = literal 0x5A050 = 0x5B124, r0 = r13 = 4 * i, i = extu.w r14 < 42 [read]
TBL, TBL_LIT, TBL_LOOP = 0x5B124, 0x5A050, 0x5A00A
# 3.12: the only brute-force hits naming region 2 in stock. None is an instruction or a literal reference.
# word1: 32-bit windows at odd addresses (no SH-2A load can read an odd address: address error)
PINNED_R2_WORD1 = {0x103EB: 0x0005BD2F, 0x107EB: 0x0005BD64, 0x23061: 0x0005B842, 0x23EDF: 0x0005B842}
# branch: each is the low halfword of a 4-aligned data word whose low half happens to decode as bra/bsr into region 2
PINNED_R2_BRANCH = {
  0x5A636: 0x5B2AA, 0x5B126: 0x5B1DA, 0x5B12A: 0x5B2FE, 0x5B12E: 0x5B3DA, 0x5B132: 0x5B4BE, 0x5B136: 0x5B4EA,
  0x5B13A: 0x5B5CE, 0x5B13E: 0x5B6A2, 0x5B142: 0x5B6BE, 0x5B146: 0x5B6E2, 0x5B14A: 0x5B7A6, 0x5B14E: 0x5B8C2,
  0x5B152: 0x5B936, 0x5B156: 0x5BA8A, 0x5B15A: 0x5BBC6, 0x5B15E: 0x5BCDA, 0x5B162: 0x5BD96, 0x5B166: 0x5BE5A,
  0x5B16A: 0x5BE8E, 0x5B16E: 0x5BF72, 0x5B172: 0x5BF9E, 0x5B1C6: 0x5B23A, 0x5B1CA: 0x5B29E, 0x5C362: 0x5B36E,
  0x5C366: 0x5B36E, 0x5C36E: 0x5B382, 0x5C372: 0x5B382, 0x5CD3A: 0x5BD7E, 0x5CD42: 0x5BD5E, 0x5CD46: 0x5BD8E,
  0x5CD4A: 0x5BD9A, 0x5CD4E: 0x5BDD2, 0x5CD7E: 0x5BDCE, 0x5CD86: 0x5BDA2,
}


def _why_branch(a):
  if a == 0x5A636:
    return "literal 0x5A634 (= 0x0005A638, read by 0x5A620) low half"
  if TBL <= a - 2 < R2_LO:
    return f"self-test table entry {a - 2:#x} low half"
  if 0x5C360 <= a - 2 < 0x5C374:
    return f"literal pool word {a - 2:#x} (a 0xFFF8xxxx RAM address) low half"
  return f"data word {a - 2:#x} (0xFFF8xxxx, no listed instruction between 0x5CD38 and 0x5CD88) low half"


# 3.13L: aligned stock words whose value is a non-instruction (data) address within NEAR bytes of region 2 [read]
PINNED_NEAR_BASES = {
  0x5878C: (0x5AF85, "stock data tables 0x56000-0x59FFF (no listed code): odd value, a u16 pair, not a pointer"),
  0x5A26C: (0x5A270, "self-test local table, literal of its function"),
  0x5A36C: (0x5A374, "self-test local table, literal of its function"),
  0x5A508: (0x5A518, "self-test local table, read at 0x5A4A8-0x5A4C0"),
  0x5A50C: (0x5A520, "self-test local table, read at 0x5A4A8-0x5A4C0"),
  0x5A634: (0x5A638, "self-test local table, read by `mov.l @(r0,r2)` at 0x5A622"),
  0x5AC84: (0x5AC98, "self-test local table, read at 0x5AC5A"),
  0x5AC94: (0x5ACAC, "self-test local table, read at 0x5AC70"),
  0x5A050: (0x5B124, "the 42-entry self-test table, bounded by its loop (3.13)"),
}


def u16(b, a):
  return struct.unpack_from(">H", b, a)[0]


def u32(b, a):
  return struct.unpack_from(">I", b, a)[0]


def sx(v, bits):
  return v - (1 << bits) if v & (1 << (bits - 1)) else v


def _res(cid, name, ok, detail_fail, detail_ok=""):
  if ok:
    return (cid, name, "PASS", detail_ok() if callable(detail_ok) else detail_ok)
  return (cid, name, "FAIL", detail_fail() if callable(detail_fail) else detail_fail)


def _hx(xs):
  return "[" + ", ".join(f"{x:#x}" for x in xs) + "]"


_CR = []


def cave_regions_module():
  """firmware/cave_regions.py (the implementation's one definition of region 2 and cal53), loaded by path, or None."""
  if not _CR:
    p = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "firmware", "cave_regions.py")
    m = None
    if os.path.isfile(p):
      sp = importlib.util.spec_from_file_location("cave_regions_rc", p)
      m = importlib.util.module_from_spec(sp)
      sp.loader.exec_module(m)
    _CR.append(m)
  return _CR[0]


def cr_disagreement(C, regs):
  """None, or why consts (regs = the CAVE_REGIONS read) and firmware/cave_regions.py disagree. Fail closed: a revision
  3.3 spec needs the module; under REV33 cave_regions.layout(C) must accept the spec."""
  CR = cave_regions_module()
  if CR is None:
    return ("firmware/cave_regions.py missing (revision 3.3 needs it)" if getattr(C, "BUILD_ID", 0) >= REV33_BUILD
            or getattr(C, "REV33", False) else None)
  if tuple(CR.R2_WINDOW) != (R2_LO, R2_HI):
    return f"cave_regions.R2_WINDOW {CR.R2_WINDOW} is not stock's erased run ({R2_LO:#x}, {R2_HI:#x})"
  if getattr(C, "REV33", False):
    try:
      CR.layout(C)
    except Exception as e:  # noqa: BLE001  any refusal of the spec by cave_regions is a layout disagreement
      return f"cave_regions.layout refuses the spec: {e}"
    # V6: a V6 spec declares three regions, a V5.3 spec two
    # was: if len(regs) != 2: return "REV33 spec without a second region in CAVE_REGIONS"
    if len(regs) != (3 if getattr(C, "REV6", False) else 2):
      return ("REV6 spec without exactly three regions in CAVE_REGIONS" if getattr(C, "REV6", False) else
              "REV33 spec without a second region in CAVE_REGIONS")
  if len(regs) == 3:                 # V6: region 3 and cal6 against cave_regions' layout6
    if not getattr(C, "REV6", False):
      return "three regions declared but the spec is not V6 (consts.REV6)"
    if tuple(CR.R3_WINDOW) != (R3_LO, R3_HI):
      return f"cave_regions.R3_WINDOW {CR.R3_WINDOW} is not stock's erased run ({R3_LO:#x}, {R3_HI:#x})"
    try:
      l6 = CR.layout6(C)
    except Exception as e:  # noqa: BLE001  any refusal of the spec by cave_regions is a layout disagreement
      return f"cave_regions.layout6 refuses the spec: {e}"
    c3 = cal3_block(C)
    want3 = {"code window": ((l6["R3_ORG"], CR.R3_END), regs[2]),
             "cal6 block": ((CR.CAL6_ADDR, CR.CAL6_ADDR + CR.CAL6_LENGTH), c3)}
    bad3 = {k: (hex(a[0]), hex(a[1]), b) for k, (a, b) in want3.items() if a != b}
    if bad3:
      return f"consts and cave_regions disagree on region 3: {bad3}"
    g3 = set()
    for lo, hi in CR.guards3(l6["R3_ORG"]):
      g3 |= set(range(lo, hi))
    if g3 != set(range(R3_LO, R3_HI)) - set(range(*regs[2])) - set(range(*c3)):
      return f"cave_regions.guards3 {CR.guards3(l6['R3_ORG'])} are not the run less the code window and the cal6 block"
  if len(regs) >= 2:                 # V6: was `== 2`; region 2 is the same with or without region 3
    cb = cal2_block(C)
    want = {"code window": ((CR.R2_ORG, CR.R2_END), regs[1]),
            "cal53 block": ((CR.CAL53_ADDR, CR.CAL53_ADDR + CR.CAL53_LENGTH), cb)}
    bad = {k: (hex(a[0]), hex(a[1]), b) for k, (a, b) in want.items() if a != b}
    if bad:
      return f"consts and cave_regions disagree: {bad}"
    gset = set()
    for lo, hi in CR.GUARDS:
      gset |= set(range(lo, hi))
    rest = set(range(R2_LO, R2_HI)) - set(range(*regs[1])) - set(range(*cb))
    if gset != rest:
      return f"cave_regions.GUARDS {CR.GUARDS} are not the run less the code window and the cal53 block"
  return None


# ---- layout -----------------------------------------------------------------------------------------------------------
def cave_regions(C):
  """-> (regions, error). regions = ((lo, hi), ...) from consts.CAVE_REGIONS, else ((0x4BB00, CAL_ADDR),). error is a
  string when the declaration is malformed, not the agreed layout, or absent under revision 3.3."""
  dflt = ((R1_LO, C.CAL_ADDR),)
  if not hasattr(C, "CAVE_REGIONS"):
    if getattr(C, "BUILD_ID", 0) >= REV33_BUILD:
      return dflt, (f"BUILD_ID {C.BUILD_ID:#04x} (revision 3.3) needs consts.CAVE_REGIONS; its absence is refused, "
                    "never assumed")
    return dflt, None
  regs = C.CAVE_REGIONS
  try:
    regs = tuple((int(lo), int(hi)) for lo, hi in regs)
  except (TypeError, ValueError):
    return dflt, f"consts.CAVE_REGIONS {regs!r} is not ((start, end), ...)"
  if not regs or regs[0] != (R1_LO, C.CAL_ADDR):
    return dflt, f"region 1 must be (0x4BB00, CAL_ADDR {C.CAL_ADDR:#x}), got {regs[:1]}"
  # V6: a third region only under a V6 spec, as a 4-aligned window inside 0x5749E-0x57BFF clear of the cal6 block
  # was: if len(regs) > 2 or ...
  if len(regs) > (3 if getattr(C, "REV6", False) else 2) or (len(regs) >= 2 and not (R2_LO <= regs[1][0] < regs[1][1] <= R2_HI
                                                                                        and regs[1][0] % 4 == 0)):
    return dflt, (f"a second region must be a 4-aligned code window inside stock's erased run {R2_LO:#x}..{R2_HI - 1:#x}, "
                  f"got {regs[1:]}" + ("" if len(regs) <= 2 else "; a third only under a V6 spec (consts.REV6)"))
  c3 = cal3_block(C)
  if len(regs) == 3 and not (R3_LO <= regs[2][0] < regs[2][1] <= R3_HI and regs[2][0] % 4 == 0 and c3 is not None
                             and R3_LO <= c3[0] < c3[1] <= R3_HI and c3[0] % 4 == 0
                             and (c3[1] <= regs[2][0] or regs[2][1] <= c3[0])):
    return dflt, (f"a third region must be a 4-aligned code window inside stock's erased run {R3_LO:#x}..{R3_HI - 1:#x}, "
                  f"the cal6 block {c3} 4-aligned, inside the run and outside it; got {regs[2:]}")
  c2 = (getattr(C, "CAVE2_START", None), getattr(C, "CAVE2_END", None))
  if len(regs) >= 2 and c2 != (None, None) and c2 != (regs[1][0], regs[1][1] - 1):   # V6: was `== 2`
    return dflt, f"CAVE2_START/CAVE2_END {c2} disagree with CAVE_REGIONS {regs[1]}"
  cb = cal2_block(C)
  if len(regs) >= 2 and cb is not None and not (R2_LO <= cb[0] < cb[1] <= R2_HI and cb[0] % 4 == 0   # V6: was == 2
                                                and (cb[1] <= regs[1][0] or regs[1][1] <= cb[0])):
    return dflt, f"CAL53 block {cb} must be 4-aligned, inside the run and outside the code window {regs[1]}"
  why = cr_disagreement(C, regs)
  if why:
    return dflt, why
  return regs, None


def cal2_block(C):
  """(lo, hi) of the region-2 calibration block, or None."""
  a, n = getattr(C, "CAL53_ADDR", None), getattr(C, "CAL53_LENGTH", None)
  return None if a is None or n is None else (int(a), int(a) + int(n))


def code2(C):
  """Region 2's code window (lo, hi) when the spec declares it (no layout error), else None."""
  regs, err = cave_regions(C)
  return regs[1] if err is None and len(regs) >= 2 else None    # V6: was `len(regs) == 2` (a V6 spec has three)


def has_region2(C):
  return code2(C) is not None


def cal3_block(C):
  """V6: (lo, hi) of the region-3 calibration block (cal6), or None (no V6 spec)."""
  if not getattr(C, "REV6", False):
    return None
  a, n = getattr(C, "CAL6_ADDR", None), getattr(C, "CAL6_LENGTH", None)
  return None if a is None or n is None else (int(a), int(a) + int(n))


def code3(C):
  """V6: region 3's code window (lo, hi) when the spec declares it (no layout error), else None."""
  regs, err = cave_regions(C)
  return regs[2] if err is None and len(regs) == 3 else None


def has_region3(C):
  return code3(C) is not None


def cave_windows(C):
  """Flash windows the cave may change: region 1's window as the builder has always used it (CAVE_START..CAVE_END),
  plus region 2's whole erased run 0x5B1CC-0x5BFFF when the spec declares region 2 (code, its calibration block and the
  guards; 7.3b / 7.4b / 7.7b account for every byte of it). Used by 7.17 (changes outside the windows)."""
  w = [(C.CAVE_START, C.CAVE_END + 1)]
  if has_region2(C):
    w.append((R2_LO, R2_HI))
  if has_region3(C):                 # V6: region 3's whole run (code, cal6, guards; 7.3c / 7.4c / 7.7c)
    w.append((R3_LO, R3_HI))
    w.append((R4_LO, R4_HI))         # V6: region 4's whole run (7.4e / 7.7e / 7.12e)
  return w


def scan_windows(C):
  """Windows excluded from the 'outside the caves' scans (7.12 / 7.12b / 7.13c): region 1's scanned flash window, and
  region 2's run only when declared (undeclared, region 2 is stock and must not name itself either)."""
  w = [CAVE1_FLASH]
  if has_region2(C):
    w.append((R2_LO, R2_HI))
  if has_region3(C):                 # V6
    w.append((R3_LO, R3_HI))
    w.append((R4_LO, R4_HI))         # V6: region 4's whole run (7.4e / 7.7e / 7.12e)
  return w


# ---- brute-force scans ------------------------------------------------------------------------------------------------
def region2_hits(img, lo=R2_LO, hi=R2_HI):
  """Every place in img that could name an address in [lo, hi):
  word4 / word2 / word1: 32-bit big-endian windows at 4-aligned / 2-aligned (not 4) / odd addresses;
  movi20: movi20 / movi20s at every halfword; branch: bra/bsr/bt/bf/bt.s/bf.s and mova targets at every halfword;
  pcrel: mov.l / mov.w @(disp,PC) at every halfword whose literal overlaps [lo, hi).
  -> {class: {address: value}} (branch value = target, pcrel value = literal address)."""
  out = {k: {} for k in ("word4", "word2", "word1", "movi20", "branch", "pcrel")}
  n = len(img)
  for i in range(n - 3):
    v = u32(img, i)
    if lo <= v < hi:
      out["word4" if i % 4 == 0 else "word2" if i % 2 == 0 else "word1"][i] = v
  for i in range(0, n - 1, 2):
    h = u16(img, i)
    top = h >> 12
    if top == 0 and (h & 0xF) in (0, 1) and i + 3 < n:
      v = sx(((h >> 4) & 0xF) << 16 | u16(img, i + 2), 20)
      v = (v << 8 if h & 0xF == 1 else v) & 0xFFFFFFFF
      if lo <= v < hi:
        out["movi20"][i] = v
    t = None
    if top in (0xA, 0xB):
      t = i + 4 + 2 * sx(h & 0xFFF, 12)
    elif h >> 8 in (0x89, 0x8B, 0x8D, 0x8F):
      t = i + 4 + 2 * sx(h & 0xFF, 8)
    elif h >> 8 == 0xC7:
      t = (i & ~3) + 4 + 4 * (h & 0xFF)
    if t is not None and lo <= t < hi:
      out["branch"][i] = t
    if top == 0xD:
      la, sz = (i & ~3) + 4 + 4 * (h & 0xFF), 4
    elif top == 0x9:
      la, sz = i + 4 + 2 * (h & 0xFF), 2
    else:
      continue
    if la < hi and la + sz > lo:
      out["pcrel"][i] = la
  return out


def outside(hits, windows):
  """hits restricted to addresses outside every window."""
  return {k: {a: v for a, v in d.items() if not any(lo <= a < hi for lo, hi in windows)} for k, d in hits.items()}


def any_alignment_values(img, lo, hi, windows):
  """7.13c, an independent second pass: every byte offset i outside the windows where img[i:i+4] names [lo, hi)."""
  out = []
  for i in range(len(img) - 3):
    if any(a <= i < b for a, b in windows):
      continue
    v = (img[i] << 24) | (img[i + 1] << 16) | (img[i + 2] << 8) | img[i + 3]
    if lo <= v < hi:
      out.append(i)
  return out


# ---- listing / datarefs -----------------------------------------------------------------------------------------------
_ANN = re.compile(r"([A-Z_]+):([0-9a-f]{8})")


def read_listing(path):
  """-> (instruction start addresses, [(line, address named by an annotation)])"""
  starts, ann = set(), []
  with open(path) as f:
    for line in f:
      t = line.split("\t", 1)[0]
      try:
        starts.add(int(t, 16))
      except ValueError:
        pass
      for m in _ANN.finditer(line):
        ann.append((line.strip(), int(m.group(2), 16)))
  return starts, ann


def read_datarefs(path):
  """-> [(target, source, kind, function)] of the rows whose target and source are addresses (stack rows skipped)."""
  rows = []
  with open(path) as f:
    for line in f:
      p = line.rstrip("\n").split("\t")
      if len(p) < 3:
        continue
      try:
        rows.append((int(p[0], 16), int(p[1], 16), p[2], p[3] if len(p) > 3 else "-"))
      except ValueError:
        continue
  return rows


# ---- step 3: stock ----------------------------------------------------------------------------------------------------
def table_bound(st):
  """3.13: decode stock's self-test loop and return (base, count, stride, problems). The loop, every instruction
  checked by its encoding:
    0x5A00A mov #0,r12; 0x5A00C mov #N,r11; 0x5A00E mov r12,r14; 0x5A010 mov r12,r13       i = 0, off = 0
    0x5A012 extu.w r14,r2; 0x5A014 cmp/ge r11,r2; 0x5A016 bt 0x5A028                         leave when i >= N
    0x5A018 mov.l @(0x5A050,pc),r6; 0x5A01A mov r13,r0; 0x5A01C mov.l @(r0,r6),r2           load base[off]
    0x5A01E add #S,r13; 0x5A020 jsr @r2; 0x5A022 add #1,r14 (slot); 0x5A024 bra 0x5A012; 0x5A026 add r0,r12 (slot)
  r11, r13 and r14 are callee-saved (the 42 stock callees keep them), so off = S * i for i < N."""
  a = TBL_LOOP
  want = [(a + 0, 0xFFFF, 0xEC00), (a + 2, 0xFF00, 0xEB00), (a + 4, 0xFFFF, 0x6EC3), (a + 6, 0xFFFF, 0x6DC3),
          (a + 8, 0xFFFF, 0x62ED), (a + 10, 0xFFFF, 0x32B3), (a + 12, 0xFF00, 0x8900), (a + 14, 0xFF00, 0xD600),
          (a + 16, 0xFFFF, 0x60D3), (a + 18, 0xFFFF, 0x026E), (a + 20, 0xFF00, 0x7D00), (a + 22, 0xFFFF, 0x420B),
          (a + 24, 0xFFFF, 0x7E01), (a + 26, 0xF000, 0xA000), (a + 28, 0xFFFF, 0x3C0C)]
  probs = [f"{x:#x}: {u16(st, x):#06x} is not the expected {v:#06x}/{m:#06x}" for x, m, v in want if u16(st, x) & m != v]
  count = u16(st, a + 2) & 0xFF
  stride = sx(u16(st, a + 20) & 0xFF, 8)
  lit = ((a + 14) & ~3) + 4 + 4 * (u16(st, a + 14) & 0xFF)
  bt_t = a + 12 + 4 + 2 * sx(u16(st, a + 12) & 0xFF, 8)
  bra_t = a + 26 + 4 + 2 * sx(u16(st, a + 26) & 0xFFF, 12)
  if lit != TBL_LIT:
    probs.append(f"the mov.l at {a + 14:#x} loads {lit:#x}, not {TBL_LIT:#x}")
  if bra_t != a + 8 or bt_t != a + 30:
    probs.append(f"loop shape: bt -> {bt_t:#x}, bra -> {bra_t:#x}")
  return u32(st, TBL_LIT), count, stride, probs


def stock_checks(st, C, listing=None, datarefs=None):
  """Step 3 for region 2 (stock only). listing / datarefs: paths, or None (the listing checks then SKIP)."""
  out = []
  regs, err = cave_regions(C)
  erased = all(b == 0xFF for b in st[R2_LO:R2_HI])
  bounded = st[R2_LO - 1] != 0xFF and st[R2_HI] != 0xFF
  placed = (SUM_RANGE[0] <= R2_LO and R2_HI <= SUM_RANGE[1] and not (R2_LO < CRC_RANGE[1] and CRC_RANGE[0] < R2_HI)
            and FLASH_BLOCK[0] <= R2_LO and R2_HI <= FLASH_BLOCK[1] and R2_LO >= BOOT_END)
  out.append(_res("3.11", "cave regions: consts.CAVE_REGIONS (or the 1-region default) is region 1 = (0x4BB00, CAL_ADDR) "
                  "and at most region 2 = (0x5B1CC, 0x5C000); stock 0x5B1CC-0x5BFFF is one whole erased run, inside "
                  "SUM-16, outside CRC A/B, in flash block 0x50000-0x5FFFF, ending at or below 0x5C000",
                  err is None and erased and bounded and placed and all(hi <= R2_HI or hi <= FLASH_BLOCK[0] for _, hi in regs),
                  lambda: f"layout: {err}; erased {erased}, run bounded by non-erased bytes {bounded}, placement {placed}",
                  lambda: f"regions {[(hex(lo), hex(hi)) for lo, hi in regs]}"
                  + ("" if hasattr(C, "CAVE_REGIONS") else " (no CAVE_REGIONS: the single-region layout)")
                  + f"; stock {R2_LO:#x}-{R2_HI - 1:#x} erased ({R2_MAX} bytes), bytes {R2_LO - 1:#x} and {R2_HI:#x} "
                  "not erased"))
  h = region2_hits(st)
  got_b = {a: t for a, t in h["branch"].items()}
  low_half = all(a % 4 == 2 for a in got_b)
  ok = (not h["word4"] and not h["word2"] and not h["movi20"] and not h["pcrel"] and h["word1"] == PINNED_R2_WORD1
        and got_b == PINNED_R2_BRANCH and low_half)
  out.append(_res("3.12", "brute force: nothing in stock names 0x5B1CC-0x5BFFF: no 32-bit word at 4- or 2-alignment, "
                  "no movi20/movi20s, no mov.l/mov.w @(disp,PC) literal; the odd-address windows and the bra/bsr "
                  "decodes are exactly the pinned data hits",
                  ok, lambda: f"word4 {_hx(h['word4'])} word2 {_hx(h['word2'])} movi20 {_hx(h['movi20'])} pcrel "
                  f"{_hx(h['pcrel'])}; word1 {_hx(sorted(set(h['word1']) ^ set(PINNED_R2_WORD1)))} differ from the pins; "
                  f"branch {[(hex(a), hex(t)) for a, t in sorted(set(got_b.items()) ^ set(PINNED_R2_BRANCH.items()))]} "
                  "differ from the pins",
                  lambda: f"{len(h['word1'])} odd-address windows (no SH-2A load reads an odd address) "
                  f"{_hx(sorted(h['word1']))}; {len(got_b)} bra/bsr decodes, each the low half of a 4-aligned data word "
                  f"({len([a for a in got_b if TBL <= a < R2_LO])} self-test table entries, literal 0x5A634, pools "
                  "0x5C360 and 0x5CD38)"))
  base, count, stride, probs = table_bound(st)
  tbl_refs = {k: {a: v for a, v in d.items()} for k, d in region2_hits(st, TBL, R2_LO).items()}
  only_lit = tbl_refs["word4"] == {TBL_LIT: TBL} and not tbl_refs["word2"] and not tbl_refs["movi20"]
  readers = [a for a in range(BOOT_END, SIZE - 1, 2) if u16(st, a) >> 12 == 0xD
             and (a & ~3) + 4 + 4 * (u16(st, a) & 0xFF) == TBL_LIT]
  end = base + count * stride
  out.append(_res("3.13", "computed reference at the region's lower edge: stock's self-test table 0x5B124 is named only by "
                  "literal 0x5A050, which only the loop at 0x5A018 loads; the loop reads base + 4 i for i < 42, ending "
                  "exactly at 0x5B1CB (0x5B1CC is never read)",
                  not probs and base == TBL and stride == 4 and end == R2_LO and only_lit and readers == [TBL_LOOP + 14],
                  lambda: f"{probs}; base {base:#x} count {count} stride {stride} end {end:#x}; words naming the table "
                  f"{ {k: _hx(v) for k, v in tbl_refs.items() if v} }; readers of {TBL_LIT:#x} {_hx(readers)}",
                  lambda: f"{count} entries x {stride} bytes from {base:#x} = {base:#x}-{end - 1:#x}; reader "
                  f"{TBL_LOOP + 14:#x}"))
  if listing is None:
    for cid, name in (("3.12L", "listing: no pinned 3.12 hit is a listed instruction"),
                      ("3.5b", "listing: no instruction in, and no annotation into, 0x5B1CC-0x5BFFF"),
                      ("3.13L", "listing: data-pointer bases within 4 KB of region 2 are the pinned ones")):
      out.append((cid, name, "SKIP", "no EPS_LISTING"))
  else:
    starts, ann = read_listing(listing)
    bad = sorted(a for a in set(PINNED_R2_BRANCH) | set(PINNED_R2_WORD1) if a in starts)
    out.append(_res("3.12L", "listing: no pinned 3.12 hit is a listed instruction start (all are data)", not bad,
                    lambda: f"listed instructions at {_hx(bad)}", f"{len(starts)} listed instructions"))
    ins = sorted(a for a in starts if R2_LO <= a < R2_HI)
    into = [ln for ln, v in ann if R2_LO <= v < R2_HI]
    out.append(_res("3.5b", "listing: no instruction starts in 0x5B1CC-0x5BFFF and no annotation (READ/WRITE/DATA/PARAM/"
                    "call/jump, any kind) names an address in it", not ins and not into,
                    lambda: f"instructions {_hx(ins[:10])}; annotations {into[:10]}",
                    f"{len(ann)} annotations scanned"))
    near = [(R2_LO - NEAR, R2_LO), (R2_HI, R2_HI + NEAR)]
    got = {}
    for i in range(0, SIZE - 3, 4):
      v = u32(st, i)
      if any(lo <= v < hi for lo, hi in near) and v not in starts:
        got[i] = v
    want = {a: v for a, (v, _) in PINNED_NEAR_BASES.items()}
    out.append(_res("3.13L", "listing: the aligned stock words whose value is a data (not instruction) address within 4 KB "
                    "of region 2 are exactly the pinned bases (all below it; only 0x5B124 is bounded statically, see "
                    "3.13; of the rest one is an odd data value 583 bytes below, not a pointer, and seven are self-test locals at least "
                    "1.3 KB below)", got == want,
                    lambda: f"got {[(hex(a), hex(v)) for a, v in sorted(got.items())]}",
                    lambda: "; ".join(f"{v:#x} ({R2_LO - v} bytes below)" for a, v in sorted(want.items()))))
  if datarefs is None:
    out.append(("3.9Lb", "data references: no stock reader of 0x5B1CC-0x5BFFF", "SKIP", "no EPS_DATAREFS"))
  else:
    rows = read_datarefs(datarefs)
    bad = [r for r in rows if R2_LO <= r[0] < R2_HI or R2_LO <= r[1] < R2_HI]
    tb = sorted({(s, k) for t, s, k, _ in rows if TBL <= t < R2_LO and k in ("READ", "PARAM", "READ_WRITE", "WRITE")})
    out.append(_res("3.9Lb", "data references (resolved and computed): no row has a target or a source in 0x5B1CC-0x5BFFF; "
                    "the table 0x5B124-0x5B1CB is read only by the self-test loop",
                    not bad and tb == [(TBL_LOOP + 14, "PARAM"), (TBL_LOOP + 18, "READ")],
                    lambda: f"rows into/from region 2 {bad[:10]}; table accessors {[(hex(s), k) for s, k in tb]}",
                    lambda: f"{len(rows)} rows; table accessors {[(hex(s), k) for s, k in tb]}"))
  if has_region3(C):                 # V6: the same rules for region 3 (V6_IMPL_SPEC 8.1 row); a V5.3 spec skips this
    out += stock_checks3(st, C, listing, datarefs)
    out += stock_checks4(st, C, listing, datarefs)
  return out


# V6, region 4: the end of stock's erased run in flash block 0x40000. Every place of stock's bytes that could name it, pinned [read]: the word 0x4387C is the exclusive
# end of the start-up copy entry 0x479D0..0x479E0 (loop 0x3E4C8 compares with cmp/hi, so 0x479E0 itself is never read); three odd-address data windows; six halfwords
# that decode as branches are halves of literal words. None is a listed instruction.
R4_LO, R4_CODE, R4_HI = 0x479E0, 0x479F0, 0x48000
R4_SITE = "cave code 4"
PINNED_R4 = {"word4": {0x4387C: 0x479E0}, "word2": {}, "word1": {0xE2B1: 0x47D3A, 0x14D23: 0x47D60, 0x2CC59: 0x47D60}, "movi20": {},
             "branch": {0x4826A: 0x47BA8, 0x4826E: 0x47A9C, 0x48286: 0x47AC2, 0x4828E: 0x47AAC, 0x488C2: 0x47D42, 0x48E8A: 0x47F4E}, "pcrel": {}}


def stock_checks4(st, C, listing=None, datarefs=None):
  """Region 4 on stock: erased and bounded, inside SUM-16, outside both CRC ranges; named only at the pinned places; no listed instruction in it or into it; no data reference."""
  M = cave_regions_module()
  ok = (all(b == 0xFF for b in st[R4_LO:R4_HI]) and st[R4_LO - 1] != 0xFF and st[R4_HI] != 0xFF and SUM_RANGE[0] <= R4_LO and R4_HI <= SUM_RANGE[1]
        and not (R4_LO < CRC_RANGE[1] and CRC_RANGE[0] < R4_HI) and (tuple(M.R4_WINDOW), M.R4_ORG, M.R4_END) == ((R4_LO, R4_HI), R4_CODE, R4_HI))
  out = [_res("3.11d", "region 4 (V6): stock 0x479E0-0x47FFF is erased, inside SUM-16, outside CRC A/B; cave_regions' R4 is its last 1,552 bytes", ok, "not so")]
  h = region2_hits(st, R4_LO, R4_HI)
  out.append(_res("3.12d", "brute force: stock names 0x479E0-0x47FFF exactly at the pinned places (the exclusive end of the start-up copy at 0x4387C, three odd data windows, six halves of literal words)",
                  h == PINNED_R4, lambda: f"{h}"))
  if listing is None:
    out.append(("3.5d", "listing: region 4", "SKIP", "no EPS_LISTING"))
  else:
    starts, ann = read_listing(listing)
    bad = [a for d in PINNED_R4.values() for a in d if a in starts] + [a for a in starts if R4_LO <= a < R4_HI] + [a for a, v in ann if R4_LO <= v < R4_HI]
    out.append(_res("3.5d", "listing: no instruction in 0x479E0-0x47FFF, no annotation into it, and none of 3.12d's places is an instruction", not bad, lambda: _hx(bad[:8])))
  if datarefs is None:
    out.append(("3.9Ld", "data references: region 4", "SKIP", "no EPS_DATAREFS"))
  else:
    bad = [r for r in read_datarefs(datarefs) if R4_LO <= r[0] < R4_HI or R4_LO <= r[1] < R4_HI]
    out.append(_res("3.9Ld", "data references (resolved and computed): none into or from 0x479E0-0x47FFF", not bad, lambda: f"{bad[:6]}"))
  return out


def post_checks4(st, img, C, ns, cave4, win):
  """7.3e, 7.4e, 7.7e, 7.12e: region 4 on the output: one site, reads back as cave4.bin, the rest of the run erased, named outside the caves only where stock did."""
  r4s = [(lo, hi) for n, lo, hi in ns if n == R4_SITE] or ([(R4_CODE, R4_CODE + len(cave4))] if cave4 and not any(n == TAIL_SITE for n, _, _ in ns) else [])
  want = [(R4_CODE, R4_CODE + len(cave4 or b""))]
  over = [(n, lo, hi) for n, lo, hi in ns if n != R4_SITE and lo < R4_HI and R4_LO < hi]
  out = [_res("7.4e", "region 4: one site, at 0x479F0, as long as cave4.bin, ending at or below 0x48000; no other site touches 0x479E0-0x47FFF",
              bool(cave4) and r4s == want and want[0][1] <= R4_HI and not over, lambda: f"sites {r4s}, want {want}; others {over}")]
  back = bool(cave4) and img[want[0][0]:want[0][1]] == cave4
  dirty = [i for i in list(range(R4_LO, R4_CODE)) + list(range(want[0][1], R4_HI)) if img[i] != 0xFF]
  out.append(_res("7.7e", "region 4 reads back as cave4.bin; the 16 bytes before it and the rest of the run stay 0xFF", back and not dirty, lambda: f"read-back {back}, not erased {_hx(dirty[:8])}"))
  a, b = (outside(region2_hits(x, R4_LO, R4_HI), win) for x in (st, img))
  oa, ob = (any_alignment_values(x, R4_LO, R4_HI, win) for x in (st, img))
  out.append(_res("7.12e", "outside the cave windows the output names 0x479E0-0x47FFF exactly where stock did (every alignment)", a == b and oa == ob, lambda: f"{ {k: _hx(sorted(set(a[k]) ^ set(b[k]))[:6]) for k in a if a[k] != b[k]} } {_hx(sorted(set(oa) ^ set(ob))[:6])}"))
  return out


def stock_checks3(st, C, listing=None, datarefs=None):
  """V6, step 3 for region 3 (stock only): 3.11c-3.13Lc, 3.5c, 3.9Lc, as 3.11-3.9Lb for region 2."""
  out = []
  erased = all(b == 0xFF for b in st[R3_LO:R3_HI])
  bounded = st[R3_LO - 1] != 0xFF and st[R3_HI] != 0xFF
  placed = (SUM_RANGE[0] <= R3_LO and R3_HI <= SUM_RANGE[1] and not (R3_LO < CRC_RANGE[1] and CRC_RANGE[0] < R3_HI)
            and FLASH_BLOCK[0] <= R3_LO and R3_HI <= FLASH_BLOCK[1])
  out.append(_res("3.11c", "region 3 (V6): stock 0x5749E-0x57BFF is one whole erased run, inside SUM-16, outside CRC A/B, "
                  "in flash block 0x50000-0x5FFFF; consts.CAVE_REGIONS[2] and the cal6 block lie inside it",
                  erased and bounded and placed, lambda: f"erased {erased}, bounded {bounded}, placement {placed}",
                  lambda: f"region 3 {code3(C)[0]:#x}..{code3(C)[1] - 1:#x}, cal6 {cal3_block(C)[0]:#x}..{cal3_block(C)[1] - 1:#x}; "
                  f"stock {R3_LO:#x}-{R3_HI - 1:#x} erased ({R3_MAX} bytes)"))
  h = region2_hits(st, R3_LO, R3_HI)
  mul = all(u16(st, MULR_AT[0] + 2 * k) == w for k, w in enumerate(MULR_AT[1]))
  ok = (not h["word4"] and not h["word2"] and not h["word1"] and h["movi20"] == PINNED_R3_MOVI20
        and h["branch"] == PINNED_R3_BRANCH and h["pcrel"] == PINNED_R3_PCREL and mul
        and all(STOCK_DATA[0] <= a < STOCK_DATA[1] for a in list(PINNED_R3_BRANCH) + list(PINNED_R3_PCREL)))
  out.append(_res("3.12c", "brute force: nothing in stock names 0x5749E-0x57BFF: no 32-bit word at any alignment; the one "
                  "movi20 is the multiplier at 0x31070 (`movi20 #0x5761a,r0; ...; mulr r0,r5`, r0 overwritten before any "
                  "load); the branch and PC-relative decodes are exactly the pinned ones, all in stock's data tables "
                  "0x56000-0x59FFF", ok,
                  lambda: f"word4 {_hx(h['word4'])} word2 {_hx(h['word2'])} word1 {_hx(h['word1'])}; movi20 "
                  f"{[(hex(a), hex(v)) for a, v in h['movi20'].items()]}; branch {[(hex(a), hex(v)) for a, v in h['branch'].items()]}; "
                  f"pcrel {[(hex(a), hex(v)) for a, v in h['pcrel'].items()]}; 0x31070 sequence as pinned {mul}",
                  lambda: f"movi20 0x31070 (multiplier), branch {_hx(sorted(PINNED_R3_BRANCH))}, pcrel "
                  f"{_hx(sorted(PINNED_R3_PCREL))}"))
  if listing is None:
    for cid, name in (("3.12Lc", "listing: of the 3.12c hits only 0x31070 is a listed instruction"),
                      ("3.5c", "listing: no instruction in, and no annotation into, 0x5749E-0x57BFF"),
                      ("3.13Lc", "listing: data-pointer bases within 4 KB of region 3 are the pinned census")):
      out.append((cid, name, "SKIP", "no EPS_LISTING"))
  else:
    starts, ann = read_listing(listing)
    listed = sorted(a for a in set(PINNED_R3_BRANCH) | set(PINNED_R3_PCREL) | set(PINNED_R3_MOVI20) if a in starts)
    data_code = sorted(a for a in starts if STOCK_DATA[0] <= a < STOCK_DATA[1])
    out.append(_res("3.12Lc", "listing: of the 3.12c hits only 0x31070 is a listed instruction; the listing has no "
                    "instruction in 0x56000-0x59FFF", listed == [MULR_AT[0]] and not data_code,
                    lambda: f"listed hits {_hx(listed)}; instructions in the data tables {_hx(data_code[:10])}",
                    f"{len(starts)} listed instructions"))
    ins = sorted(a for a in starts if R3_LO <= a < R3_HI)
    into = [ln for ln, v in ann if R3_LO <= v < R3_HI]
    out.append(_res("3.5c", "listing: no instruction starts in 0x5749E-0x57BFF and no annotation (any kind) names an "
                    "address in it", not ins and not into, lambda: f"instructions {_hx(ins[:10])}; annotations {into[:10]}",
                    f"{len(ann)} annotations scanned"))
    near = [(R3_LO - NEAR, R3_LO), (R3_HI, R3_HI + NEAR)]
    got = {}
    for i in range(0, SIZE - 3, 4):
      v = u32(st, i)
      if any(lo <= v < hi for lo, hi in near) and v not in starts:
        got[i] = v
    txt = ";".join(f"{a:x}={v:x}" for a, v in sorted(got.items()))
    below = max((v for v in got.values() if v < R3_LO), default=None)
    above = min((v for v in got.values() if v >= R3_HI), default=None)
    census = (len(got), hashlib.sha256(txt.encode()).hexdigest(), below, above)
    out.append(_res("3.13Lc", "listing: the aligned stock words whose value is a data address within 4 KB of region 3 are "
                    "the pinned census (none inside the run; nearest below 0x56E8A, nearest above 0x57C00 = the run's "
                    "exclusive end)", census == R3_NEAR,
                    lambda: f"got {census[0]} words sha256 {census[1][:16]}, nearest {below and hex(below)} / "
                    f"{above and hex(above)}; pinned {R3_NEAR[0]} {R3_NEAR[1][:16]}",
                    lambda: f"{census[0]} words, nearest below {below:#x} ({R3_LO - below} bytes under), nearest above "
                    f"{above:#x}"))
  if datarefs is None:
    out.append(("3.9Lc", "data references: no stock reader of 0x5749E-0x57BFF", "SKIP", "no EPS_DATAREFS"))
  else:
    rows = read_datarefs(datarefs)
    bad = [r for r in rows if R3_LO <= r[0] < R3_HI or R3_LO <= r[1] < R3_HI]
    below = max((r[0] for r in rows if r[0] < R3_LO and r[0] >= R3_LO - NEAR), default=None)
    out.append(_res("3.9Lc", "data references (resolved and computed): no row has a target or a source in 0x5749E-0x57BFF",
                    not bad, lambda: f"rows into/from region 3 {bad[:10]}",
                    lambda: f"{len(rows)} rows; nearest target below {below and hex(below)}"))
  return out


# ---- step 7: output ---------------------------------------------------------------------------------------------------
def _norm_sites(sites):
  """builder sites (name, addr, n, old, new) or (name, addr, n) -> [(name, lo, hi)]"""
  return [(s[0], s[1], s[1] + s[2]) for s in sites]


def derived_sites(C, cave2):
  """CLI / image mode: the region-2 sites the builder declares (cave2.bin at the code window's start, and the region-2
  calibration block), when the spec declares region 2. The calibration block's contents are not checked here."""
  c2, cb = code2(C), cal2_block(C)
  if c2 is None:
    return []
  return ([("cave code 2", c2[0], c2[0] + len(cave2))] if cave2 is not None else []) + (
    [(CAL2_SITE, cb[0], cb[1])] if cb is not None else [])


def stock_changed_bytes(C):
  out = set()
  for a, v, _ in C.STOCK_BYTES_CHANGED:
    out |= set(range(a, a + (len(v) if v is not None else 4)))
  return out


def post_checks(st, img, C, sites, cave2, with_717=True, cave3=None, extra_changed=(), r1_tail=None, cave4=None):
  """Step 7 for region 2. sites: the builder's site list ((name, addr, n, ...) tuples) or None (image mode: derived).
  cave2: the bytes of firmware/out/cave/cave2.bin, or None when absent.
  V6: cave3 = cave3.bin's bytes (None: absent); with region 3 declared (or cave3 given) 7.3c-7.13d check it as
  7.3b-7.13c check region 2, and 7.5b leaves the region-3 run to them. extra_changed = [(addr, n)] stock bytes the
  caller declares changed beyond consts.STOCK_BYTES_CHANGED (V6 variant R: the two ROM value spans and the CRC-B word);
  a changed byte in 0x50000-0x5FF7F outside every declared site and list still fails 7.5b. A V5.3 call is unchanged.
  V6: r1_tail = region 1's tail (cave1t.bin's bytes). With region 3 declared it must be given and be one site at
  cave_regions.R1T_ORG (7.4b); 7.7t reads it back and wants the bytes before and after it erased."""
  out = []
  regs, err = cave_regions(C)
  c2w, cb = code2(C), cal2_block(C)
  decl = c2w is not None
  org = c2w[0] if decl else R2_LO
  ns = _norm_sites(sites) if sites is not None else derived_sites(C, cave2)
  r2s = [(n, lo, hi) for n, lo, hi in ns if n in R2_SITES or n == CAL2_SITE]
  in_r2 = set()
  for _, lo, hi in r2s:
    in_r2 |= set(range(lo, hi))
  changed = [i for i in range(R2_LO, R2_HI) if img[i] != st[i]]
  unatt = [i for i in changed if i not in in_r2]
  readback = cave2 is None or (img[org:org + len(cave2)] == cave2)
  out.append(_res("7.3b", "region 2: every changed byte in 0x5B1CC-0x5BFFF is attributed to a declared region-2 site "
                  "(cave code 2 / cave rodata 2 / calibration 53), and the code window reads back as cave2.bin",
                  not unatt and readback and (not changed or decl),
                  lambda: f"{len(unatt)} unattributed from {unatt[0]:#x}" if unatt else
                  (f"read-back of cave2.bin differs" if not readback else "region 2 changed but not declared"),
                  lambda: f"{len(changed)} changed, all in {[(n, hex(lo), hex(hi)) for n, lo, hi in r2s]}" if changed
                  else "unchanged (all 0xFF)"))
  probs = []
  if err is not None:
    probs.append(f"layout: {err}")
  if r2s and not decl:
    probs.append("region-2 sites without consts.CAVE_REGIONS declaring region 2")
  if cave2 is not None and not decl:
    probs.append("cave2.bin present but region 2 not declared")
  cap = (c2w[1] - c2w[0]) if decl else R2_MAX
  if cave2 is not None and len(cave2) > cap:
    probs.append(f"cave2.bin is {len(cave2)} bytes, more than the code window's {cap}")
  codes = [x for x in r2s if x[0] in R2_SITES]
  if cave2 is not None and decl and not codes and any(b != 0xFF for b in cave2):
    probs.append("cave2.bin holds code but no region-2 code site was written")
  for n, lo, hi in codes:
    if (not decl or cave2 is None or not (c2w[0] <= lo < hi <= c2w[1]) or not (org <= lo and hi <= org + len(cave2))):
      probs.append(f"{n} {lo:#x}-{hi:#x} not inside the region-2 code window {c2w} and cave2.bin's extent")
  for n, lo, hi in r2s:
    if n == CAL2_SITE and (not decl or cb is None or not (cb[0] <= lo < hi <= cb[1])):
      probs.append(f"{n} {lo:#x}-{hi:#x} not inside the region-2 calibration block {cb}")
  tails = [(lo, hi) for n, lo, hi in ns if n == TAIL_SITE]
  if has_region3(C):                 # V6: region 1's tail, one site, in its own window
    t_org, t_end = cave_regions_module().R1T_ORG, cave_regions_module().R1T_END
    if sites is None and r1_tail is not None:
      tails = [(t_org, t_org + len(r1_tail))]
    if not r1_tail or tails != [(t_org, t_org + len(r1_tail))] or t_org + len(r1_tail) > t_end:
      probs.append(f"region 1's tail: sites {[(hex(lo), hex(hi)) for lo, hi in tails]}, cave1t.bin {r1_tail and len(r1_tail)} bytes, want one at "
                   f"{t_org:#x} ending at or below {t_end:#x}")
  elif tails or r1_tail is not None:
    probs.append("a tail of region 1 without a V6 spec")
  for n, lo, hi in ns:
    if (n, lo, hi) not in r2s and lo < R2_HI and R2_LO < hi:
      probs.append(f"{n} {lo:#x}-{hi:#x} overlaps region 2")
    if n in R1_SITES and not (R1_LO <= lo < hi <= C.CAL_ADDR):
      probs.append(f"{n} {lo:#x}-{hi:#x} not inside region 1 (0x4BB00-{C.CAL_ADDR - 1:#x})")
    if n == "calibration" and not (C.CAL_ADDR <= lo < hi <= CAVE1_FLASH[1]):
      probs.append(f"calibration {lo:#x}-{hi:#x} not inside {C.CAL_ADDR:#x}-0x4FFFF")
  out.append(_res("7.4b", "site placement: region-2 sites only when consts.CAVE_REGIONS declares region 2: code/rodata "
                  "inside its code window and cave2.bin's extent (cave2.bin no larger than the window, end <= 0x5C000), "
                  "calibration 53 inside consts.CAL53_ADDR..+CAL53_LENGTH; no other site touches 0x5B1CC-0x5BFFF; "
                  "region-1 code inside 0x4BB00..CAL_ADDR, calibration inside CAL_ADDR..0x4FFFF"
                  + (f"; V6: region 1's tail, one site at {t_org:#x}, ending at or below {t_end:#x}" if has_region3(C) else ""),
                  not probs, lambda: "; ".join(probs[:6]),
                  lambda: f"region 2 {f'code window {c2w[0]:#x}..{c2w[1] - 1:#x}' if decl else 'not declared'}"
                  + (f", calibration block {cb[0]:#x}..{cb[1] - 1:#x}" if decl and cb else "") + "; cave2.bin "
                  f"{'absent' if cave2 is None else f'{len(cave2)} bytes'}; {len(ns)} sites placed"))
  allow = stock_changed_bytes(C)
  decl3 = has_region3(C)                                   # V6
  for a, n in extra_changed:                               # V6: the caller's declared extra stock changes
    allow |= set(range(a, a + n))
  run3 = set(range(R3_LO, R3_HI)) if decl3 else set()      # V6: region 3's run is 7.3c / 7.7c's
  near_bad = [i for i in list(range(FLASH_BLOCK[0], R2_LO)) + list(range(R2_HI, SUM_WORD))
              if img[i] != st[i] and i not in allow and i not in run3]
  r3s_m = [(R3_LO, R3_HI)] if decl3 else []              # V6: masked whole, as near_bad skips it (7.3c / 7.7c own it)
  m_st, m_im = bytearray(st[FLASH_BLOCK[0]:SUM_WORD]), bytearray(img[FLASH_BLOCK[0]:SUM_WORD])
  for lo, hi in [(lo, hi) for _, lo, hi in r2s] + r3s_m + [(i, i + 1) for i in allow if FLASH_BLOCK[0] <= i < SUM_WORD]:
    m_st[lo - FLASH_BLOCK[0]:hi - FLASH_BLOCK[0]] = bytes(hi - lo)
    m_im[lo - FLASH_BLOCK[0]:hi - FLASH_BLOCK[0]] = bytes(hi - lo)
  same = hashlib.sha256(m_st).digest() == hashlib.sha256(m_im).digest()
  out.append(_res("7.5b", "flash block 0x50000-0x5FF7F around region 2 equals stock with the region-2 site ranges masked "
                  "(the self-test table 0x5B124-0x5B1CB and code from 0x5C000 untouched; spec-listed stock changes aside)",
                  not near_bad and same, lambda: f"{len(near_bad)} changed bytes from {near_bad[0]:#x}" if near_bad
                  else "masked hash differs inside region 2 (a byte outside the region-2 sites)",
                  lambda: f"masked sha256 {hashlib.sha256(m_im).hexdigest()}"
                  + (f" (region 3's run is checked by 7.3c/7.7c; {len(allow) - len(stock_changed_bytes(C))} declared "
                     "extra stock bytes)" if decl3 or extra_changed else "")))
  tail = [i for i in range(R2_LO, R2_HI) if i not in in_r2 and img[i] != 0xFF]
  out.append(_res("7.7b", "the run 0x5B1CC-0x5BFFF outside the region-2 sites stays 0xFF (guards, the code window past "
                  "cave2.bin; all of it when region 2 is not used)", not tail,
                  lambda: f"{len(tail)} non-0xFF bytes from {tail[0]:#x}",
                  lambda: f"{R2_MAX - len(in_r2)} of {R2_MAX} bytes 0xFF; sites "
                  + (", ".join(f"{n} {lo:#x}..{hi - 1:#x}" for n, lo, hi in r2s) or "none")))
  win = scan_windows(C)
  h_st, h_im = outside(region2_hits(st), win), outside(region2_hits(img), win)
  diff = {k: sorted(set(h_im[k].items()) ^ set(h_st[k].items())) for k in h_st if h_im[k] != h_st[k]}
  out.append(_res("7.12b", "outside the cave windows the output names 0x5B1CC-0x5BFFF exactly where stock did (words at "
                  "every alignment, movi20/movi20s, branches/mova, PC-relative literals)", not diff,
                  lambda: "; ".join(f"{k}: {[(hex(a), hex(v)) for a, v in d[:6]]}" for k, d in diff.items()),
                  lambda: f"{sum(len(d) for d in h_im.values())} hits, all stock's (pinned in 3.12)"))
  occ_st, occ_im = any_alignment_values(st, R2_LO, R2_HI, win), any_alignment_values(img, R2_LO, R2_HI, win)
  out.append(_res("7.13c", "any value in 0x5B1CC-0x5BFFF, at any byte alignment, occurs outside the cave windows only "
                  "where stock had it (4 odd-address data windows); in particular no hook literal names region 2",
                  occ_im == occ_st, lambda: f"output {_hx(occ_im)} vs stock {_hx(occ_st)}",
                  lambda: f"at {_hx(occ_im)}"))
  if decl3:                        # V6: region 1's tail on the output
    M = cave_regions_module()
    lo0, lo, hi = R1_LO + M.R1_CODE_LEN, M.R1T_ORG, M.R1T_ORG + len(r1_tail or b"")
    dirty = [i for i in list(range(lo0, lo)) + list(range(hi, C.CAL_ADDR)) if img[i] != 0xFF]
    out.append(_res("7.7t", f"region 1's tail reads back as cave1t.bin at {lo:#x}; the bytes between the code's end {lo0:#x} and it, and from "
                    f"its end to the main calibration {C.CAL_ADDR:#x}, are 0xFF", bool(r1_tail) and img[lo:hi] == r1_tail and not dirty,
                    lambda: f"read-back {bool(r1_tail) and img[lo:hi] == r1_tail}; {len(dirty)} non-0xFF bytes" + (f" from {dirty[0]:#x}" if dirty else ""),
                    lambda: f"{len(r1_tail)} bytes, {C.CAL_ADDR - hi} erased bytes after it"))
  if decl3 or cave3 is not None:   # V6: region 3
    out += post_checks3(st, img, C, ns, cave3, win)
    out += post_checks4(st, img, C, ns, cave4, win)
  if with_717:                     # the builder runs its own 7.17 over cave_windows(); the CLI and the tests run this one
    out.append(check_717(st, img, C, sites, extra_changed) if extra_changed else check_717(st, img, C, sites))
  return out


def derived_sites3(C, cave3):
  """V6, image mode: the region-3 sites the builder declares (cave3.bin at the code window's start, cal6)."""
  c3, cb = code3(C), cal3_block(C)
  if c3 is None:
    return []
  return ([("cave code 3", c3[0], c3[0] + len(cave3))] if cave3 is not None else []) + [(CAL3_SITE, cb[0], cb[1])]


def post_checks3(st, img, C, ns, cave3, win):
  """V6: 7.3c-7.13d, region 3 on the output, as 7.3b-7.13c for region 2. ns: normalised sites (name, lo, hi)."""
  out = []
  c3w, cb = code3(C), cal3_block(C)
  decl = c3w is not None
  if not any(n in R3_SITES or n == CAL3_SITE for n, _, _ in ns):
    ns = ns + derived_sites3(C, cave3)
  r3s = [(n, lo, hi) for n, lo, hi in ns if n in R3_SITES or n == CAL3_SITE]
  in_r3 = set()
  for _, lo, hi in r3s:
    in_r3 |= set(range(lo, hi))
  changed = [i for i in range(R3_LO, R3_HI) if img[i] != st[i]]
  unatt = [i for i in changed if i not in in_r3]
  org = c3w[0] if decl else R3_LO
  readback = cave3 is None or img[org:org + len(cave3)] == cave3
  out.append(_res("7.3c", "region 3: every changed byte in 0x5749E-0x57BFF is attributed to a declared region-3 site "
                  "(cave code 3 / cave rodata 3 / calibration 6), and the code window reads back as cave3.bin",
                  not unatt and readback and (not changed or decl),
                  lambda: f"{len(unatt)} unattributed from {unatt[0]:#x}" if unatt else
                  ("read-back of cave3.bin differs" if not readback else "region 3 changed but not declared"),
                  lambda: f"{len(changed)} changed, all in {[(n, hex(lo), hex(hi)) for n, lo, hi in r3s]}"))
  probs = []
  if not decl:
    probs.append("region 3 not declared (consts.CAVE_REGIONS[2] under REV6)" + (": cave3.bin present" if cave3 else ""))
  if cave3 is None and decl:
    probs.append("region 3 declared but cave3.bin absent")
  if decl and cave3 is not None and len(cave3) > c3w[1] - c3w[0]:
    probs.append(f"cave3.bin is {len(cave3)} bytes, more than the code window's {c3w[1] - c3w[0]}")
  codes = [x for x in r3s if x[0] in R3_SITES]
  if decl and cave3 is not None and not codes:
    probs.append("cave3.bin present but no region-3 code site was written")
  for n, lo, hi in codes:
    if not decl or cave3 is None or not (c3w[0] <= lo < hi <= c3w[1] and org <= lo and hi <= org + len(cave3)):
      probs.append(f"{n} {lo:#x}-{hi:#x} not inside the region-3 code window {c3w} and cave3.bin's extent")
  for n, lo, hi in r3s:
    if n == CAL3_SITE and (not decl or cb is None or (lo, hi) != cb):
      probs.append(f"{n} {lo:#x}-{hi:#x} is not the cal6 block {cb}")
  for n, lo, hi in ns:
    if (n, lo, hi) not in r3s and lo < R3_HI and R3_LO < hi:
      probs.append(f"{n} {lo:#x}-{hi:#x} overlaps region 3")
  if decl and not any(n == CAL3_SITE for n, _, _ in r3s):
    probs.append("no cal6 block written")
  out.append(_res("7.4c", "site placement, region 3: code/rodata inside its code window (consts.CAVE_REGIONS[2]) and "
                  "cave3.bin's extent, calibration 6 exactly consts.CAL6_ADDR..+CAL6_LENGTH; no other site touches "
                  "0x5749E-0x57BFF", not probs, lambda: "; ".join(probs[:6]),
                  lambda: f"code window {c3w[0]:#x}..{c3w[1] - 1:#x}, cal6 {cb[0]:#x}..{cb[1] - 1:#x}; cave3.bin "
                  f"{len(cave3)} bytes"))
  tail = [i for i in range(R3_LO, R3_HI) if i not in in_r3 and img[i] != 0xFF]
  out.append(_res("7.7c", "the run 0x5749E-0x57BFF outside the region-3 sites stays 0xFF (guards 0x5749E..R3_ORG-1 and "
                  f"0x{(cb or (0, R3_HI))[1]:X}-0x57BFF, the code window past cave3.bin)", not tail,
                  lambda: f"{len(tail)} non-0xFF bytes from {tail[0]:#x}",
                  lambda: f"{R3_MAX - len(in_r3)} of {R3_MAX} bytes 0xFF; sites "
                  + ", ".join(f"{n} {lo:#x}..{hi - 1:#x}" for n, lo, hi in r3s)))
  h_st, h_im = outside(region2_hits(st, R3_LO, R3_HI), win), outside(region2_hits(img, R3_LO, R3_HI), win)
  diff = {k: sorted(set(h_im[k].items()) ^ set(h_st[k].items())) for k in h_st if h_im[k] != h_st[k]}
  out.append(_res("7.12c", "outside the cave windows the output names 0x5749E-0x57BFF exactly where stock did (words at "
                  "every alignment, movi20/movi20s, branches/mova, PC-relative literals)", not diff,
                  lambda: "; ".join(f"{k}: {[(hex(a), hex(v)) for a, v in d[:6]]}" for k, d in diff.items()),
                  lambda: f"{sum(len(d) for d in h_im.values())} hits, all stock's (pinned in 3.12c)"))
  occ_st, occ_im = any_alignment_values(st, R3_LO, R3_HI, win), any_alignment_values(img, R3_LO, R3_HI, win)
  out.append(_res("7.13d", "any value in 0x5749E-0x57BFF, at any byte alignment, occurs outside the cave windows only where "
                  "stock had it (none); in particular no stock-side literal names region 3", occ_im == occ_st,
                  lambda: f"output {_hx(occ_im)} vs stock {_hx(occ_st)}", lambda: f"at {_hx(occ_im)}"))
  return out


def declared_site_starts(sites, extra_changed):
  """V6: the start of the builder site that holds each declared run whole; a run in no site keeps its own start, so
  the comparison with the builder's sites fails. A ROM value span is written as one site but may change in several runs, or
  not from its first byte (a knot at stock, a value that keeps its high byte)."""
  return {next((s[1] for s in sites if s[1] <= a and a + n <= s[1] + s[2]), a) for a, n in extra_changed}


def check_717(st, img, C, sites, extra_changed=()):
  """7.17 with both windows: outside the cave windows the changed sites are exactly consts.STOCK_BYTES_CHANGED, and
  every changed byte there lies within 4 bytes of one of them. Image mode (sites None): the byte rule only."""
  wins = cave_windows(C)

  def inw(a):
    return any(lo <= a < hi for lo, hi in wins)
  spec_sites = sorted(a for a, _, _ in C.STOCK_BYTES_CHANGED)
  changed_out = sorted(i for i in range(SIZE) if img[i] != st[i] and not inw(i))
  covered = all(any(a <= i < a + 4 for a in spec_sites) for i in changed_out)
  left = []
  if extra_changed:                # V6: the caller's declared extra changes (variant R), each covered by its own length
    # V6: covered against consts' own sites and the declared runs; was after spec_sites had taken the run starts, which
    # let up to 3 bytes past a short run through. Was: spec_sites | {a for a, _ in extra_changed}, the run starts, which
    # refused a correct image whose span does not change from its first byte in one run
    covered = all(any(a <= i < a + 4 for a in spec_sites) or any(a <= i < a + n for a, n in extra_changed)
                  for i in changed_out)
    spec_sites = sorted(set(spec_sites) | (declared_site_starts(sites, extra_changed) if sites is not None else
                                           {a for a, _ in extra_changed}))
    # V6: the declared list is exact: every declared byte changed (limit_tables.changed_runs gives the list)
    left = [a + k for a, n in extra_changed for k in range(n) if img[a + k] == st[a + k]]
  if sites is not None:
    outside_w = sorted({s[0]: s[1] for s in sites if not inw(s[1]) and s[3] != s[4]}.values())
  else:
    outside_w = spec_sites
  return _res("7.17", "outside the cave windows (region 1 0x4BB00-0x4FFFF, and region 2 when declared) the changed sites "
              "are exactly consts.STOCK_BYTES_CHANGED"
              + ("; plus the caller's declared bytes, each changed (V6 variant R; part number letter)" if extra_changed else ""),  # V6
              outside_w == spec_sites and covered and not left,       # V6: was outside_w == spec_sites and covered
              lambda: f"builder sites {_hx(outside_w)}, spec {_hx(spec_sites)}, changed bytes {_hx(changed_out[:20])}"
              + (f"; declared but left stock {_hx(left[:8])}" if left else ""),
              lambda: ", ".join(f"{i:#x}" for i in changed_out))


# ---- CLI --------------------------------------------------------------------------------------------------------------
def load_consts(spec):
  sp = importlib.util.spec_from_file_location("consts_region_checks", os.path.join(spec, "consts.py"))
  m = importlib.util.module_from_spec(sp)
  old = os.environ.get("EPS_SPEC_DIR")
  os.environ["EPS_SPEC_DIR"] = spec
  sys.path.insert(0, spec)
  try:
    sp.loader.exec_module(m)
  finally:
    sys.path.remove(spec)
    if old is None:
      os.environ.pop("EPS_SPEC_DIR", None)
    else:
      os.environ["EPS_SPEC_DIR"] = old
  return m


def main(argv=None):
  ap = argparse.ArgumentParser(description="region-2 checks (3.11-3.13, 3.5b, 3.9Lb, 7.3b-7.17) on a finished image")
  ap.add_argument("--image", required=True)
  ap.add_argument("--stock", default=os.environ.get("EPS_STOCK_IMAGE", ""))
  ap.add_argument("--spec", default=os.environ.get("EPS_SPEC_DIR", ""))
  ap.add_argument("--cave-dir", default=None, help="firmware/out/cave (cave2.bin is read from it when present)")
  ap.add_argument("--listing", default=os.environ.get("EPS_LISTING") or None)
  ap.add_argument("--datarefs", default=os.environ.get("EPS_DATAREFS") or None)
  ap.add_argument("--variant", choices=("K", "R"), default=None,   # V6
                  help="V6: the image's ROM variant (consts.set_rev6(True); region 3 from cave3.bin; 7.17 against "
                  "limit_tables's pinned list of the variant). Required when the spec declares region 3")
  ap.add_argument("--letter", default="C", help="V6: the letter of the part number the image was built with (build_image.py --letter)")
  a = ap.parse_args(argv)
  if a.letter != "C" and a.variant is None:
    ap.error("--letter is V6's (--variant)")
  if not a.stock or not a.spec:
    ap.error("set EPS_STOCK_IMAGE / EPS_SPEC_DIR (or --stock / --spec)")
  st, img = open(a.stock, "rb").read(), open(a.image, "rb").read()
  if len(st) != SIZE or len(img) != SIZE:
    print(f"FAIL size: stock {len(st):#x}, image {len(img):#x}")
    return 1
  C = load_consts(os.path.abspath(a.spec))
  p2 = os.path.join(a.cave_dir, "cave2.bin") if a.cave_dir else None
  cave2 = open(p2, "rb").read() if p2 and os.path.isfile(p2) else None
  if a.variant is not None and not getattr(C, "REV6", False):   # V6: --variant is a V6 judgement
    if not hasattr(C, "set_rev6"):
      print(f"REFUSED: --variant {a.variant}: the spec {a.spec} has no set_rev6 (not a V6 spec)")
      return 2
    C.set_rev6(True)
  if has_region3(C) or (a.variant is not None):              # V6: three regions are never judged as two
    p3 = os.path.join(a.cave_dir, "cave3.bin") if a.cave_dir else None
    if a.variant is None or not has_region3(C) or not (p3 and os.path.isfile(p3)):
      print("REFUSED: a V6 (three-region) judgement needs --variant K|R, a spec declaring region 3 and --cave-dir "
            f"holding cave3.bin (variant {a.variant}, region 3 {'declared' if has_region3(C) else 'not declared'}, "
            f"cave3.bin {p3})")
      return 2
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import limit_tables as V6R
    cave3 = open(p3, "rb").read()
    pt = os.path.join(a.cave_dir, "cave1t.bin")
    if not os.path.isfile(pt):
      print(f"REFUSED: a V6 judgement needs region 1's tail, {pt}")
      return 2
    res = (stock_checks(st, C, a.listing, a.datarefs)
           + post_checks(st, img, C, None, cave2, cave3=cave3, extra_changed=V6R.changed_runs(a.variant, a.letter), r1_tail=open(pt, "rb").read(), cave4=open(os.path.join(a.cave_dir, "cave4.bin"), "rb").read())
           + V6R.check_717v(st, img, a.variant, cave_windows(C), C, letter=a.letter) + V6R.check_710(st, img, a.variant)
           + V6R.check_b5h(img, C.CAL_ADDR, C.CAL_OFFSETS["clamp_row"], C.CAL_OFFSETS["cap_a"], C)    # V6: 7.20h
           + V6R.check_clamp_row(img, None, C.CAL_ADDR, C.CAL_OFFSETS["clamp_row"])                              # and 7.20i
           + V6R.check_mw_clamp(st, img) + V6R.check_fb_limit(st, img)                                           # and 7.20l, 7.20n
           + V6R.check_main_diff(img, None, C.CAL_ADDR, C.CAL_OFFSETS)                                           # and 7.20k
           + V6R.check_divisor(img, C.CAL_ADDR, C.CAL_OFFSETS["h_lo"], C.CAL_OFFSETS["hands_t_on"]))             # and 7.20j
  else:
    res = stock_checks(st, C, a.listing, a.datarefs) + post_checks(st, img, C, None, cave2)
  for cid, name, status, detail in res:
    print(f"  {status} {cid} {name}" + (f": {detail}" if detail else ""))
  nf = sum(1 for r in res if r[2] == "FAIL")
  print(f"{len(res)} checks: {sum(1 for r in res if r[2] == 'PASS')} PASS, {nf} FAIL, "
        f"{sum(1 for r in res if r[2] == 'SKIP')} SKIP; image sha256 {hashlib.sha256(img).hexdigest()}; region 2 "
        f"{'declared' if has_region2(C) else 'not declared'}; cave2.bin {'absent' if cave2 is None else len(cave2)}")
  return 1 if nf else 0


if __name__ == "__main__":
  sys.exit(main())
