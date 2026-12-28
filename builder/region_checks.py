#!/usr/bin/env python3
"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Checks for the three areas outside region 1 that hold our code. Each is a run of erased flash (0xFF) in the stock image:

  region 2   0x5B1CC-0x5BFFF   code, read-only data and the enable block. Below it ends stock's self-test table
                               (0x5B124-0x5B1CB), above it stock code goes on at 0x5C000
  region 3   0x5749E-0x57BFF   code, read-only data and the torque block, between stock's data tables
  region 4   0x479E0-0x47FFF   code only

All three are covered by the 16-bit sum that the EPS checks at start-up and by neither CRC. What we don't use of a run, and
at least 16 bytes at its edges, stays 0xFF.

  stock_checks(stock, C, listing, datarefs)      build step 3: nothing in the stock image refers to these runs
  post_checks(stock, image, C, sites, ...)       build step 7: every changed byte in them belongs to a declared site, the
                                                 rest is erased, and nothing outside our code refers to them now

Both return [(check id, name, "PASS" / "FAIL" / "SKIP", detail)]. To judge a finished image without building it:

  region_checks.py --image IMG [--cal R-S1] [--letter D] [--cave-dir DIR]      exit 1 on any FAIL
"""
import argparse
import hashlib
import importlib.util
import os
import re
import struct
import sys
from dataclasses import dataclass, field

import change_sites as AT
import image_values as IV
import limit_tables as LT
from check_log import sha
from scan_cache import cached
from stock_image import BOOT_END, CR, SIZE

R1_LO = 0x4BB00                    # region 1: our main code, up to the main calibration (consts.CAL_ADDR)
CAVE1_FLASH = (0x4BAB1, 0x50000)   # the erased run region 1 and the main calibration are in
FLASH_BLOCK = (0x50000, 0x60000)   # the flash block of regions 2 and 3
SUM_WORD = 0x5FF80
SUM_RANGE = (0x0C000, 0x5FF80)
CRC_RANGE = (0x0C000, 0x1FFE0)
NEAR = 0x1000                      # stock words that point this close to a run are compared with a pinned list
KINDS = ("word4", "word2", "word1", "movi20", "branch", "pcrel")
NAMED = (0x40000, SIZE)            # named_addresses keeps references to this part of the flash


@dataclass(frozen=True)
class Region:
  number: int
  run: tuple                       # the erased run [lo, hi)
  sites: tuple                     # names of the sites that hold code or read-only data
  block: str                       # name of the site that holds its calibration block, "" if none
  pins: dict = field(hash=False)   # the only places of the stock image that look like references into the run

  @property
  def text(self):
    return f"{self.run[0]:#x}-{self.run[1] - 1:#x}"


# None of the pinned places is a real reference. No SH-2A load can read a word at an odd address. The branches are halves of
# data words that happen to decode as a branch: entries of the self-test table, literals, and words of constant pools.
REGION2 = Region(2, (0x5B1CC, 0x5C000), (AT.CODE2, AT.RODATA2), AT.ENABLE_BLOCK, {
  "word1": {0x103EB: 0x0005BD2F, 0x107EB: 0x0005BD64, 0x23061: 0x0005B842, 0x23EDF: 0x0005B842},
  "branch": {
    0x5A636: 0x5B2AA, 0x5B126: 0x5B1DA, 0x5B12A: 0x5B2FE, 0x5B12E: 0x5B3DA, 0x5B132: 0x5B4BE, 0x5B136: 0x5B4EA,
    0x5B13A: 0x5B5CE, 0x5B13E: 0x5B6A2, 0x5B142: 0x5B6BE, 0x5B146: 0x5B6E2, 0x5B14A: 0x5B7A6, 0x5B14E: 0x5B8C2,
    0x5B152: 0x5B936, 0x5B156: 0x5BA8A, 0x5B15A: 0x5BBC6, 0x5B15E: 0x5BCDA, 0x5B162: 0x5BD96, 0x5B166: 0x5BE5A,
    0x5B16A: 0x5BE8E, 0x5B16E: 0x5BF72, 0x5B172: 0x5BF9E, 0x5B1C6: 0x5B23A, 0x5B1CA: 0x5B29E, 0x5C362: 0x5B36E,
    0x5C366: 0x5B36E, 0x5C36E: 0x5B382, 0x5C372: 0x5B382, 0x5CD3A: 0x5BD7E, 0x5CD42: 0x5BD5E, 0x5CD46: 0x5BD8E,
    0x5CD4A: 0x5BD9A, 0x5CD4E: 0x5BDD2, 0x5CD7E: 0x5BDCE, 0x5CD86: 0x5BDA2,
  }})
# The movi20 at 0x31070 is an instruction, but its value is a factor (`mulr r0,r5` at 0x31078, and r0 is loaded again right
# after), not an address. The other places lie in stock's data tables, where the listing has no instruction.
# movi20 #0x5761a,r0 .. mov.b @(4,r6),r0
MULTIPLIER = (0x31070, (0x0050, 0x761A, 0x625F, 0x654F, 0x4580, 0x6E63, 0x8464))
STOCK_DATA = (0x56000, 0x5A000)
REGION3 = Region(3, (0x5749E, 0x57C00), (AT.CODE3, AT.RODATA3), AT.TORQUE_BLOCK, {
  "movi20": {0x31070: 0x5761A},
  "branch": {0x56936: 0x57840, 0x56938: 0x57842, 0x5823E: 0x578B2},
  "pcrel": {0x57300: 0x574F8},
})
# The word at 0x4387C is the end address of stock's start-up copy of 0x479D0..0x479DF. The copy loop (0x3E4C8) stops before
# it, so 0x479E0 itself is never read.
REGION4 = Region(4, (0x479E0, 0x48000), (AT.CODE4,), "", {
  "word4": {0x4387C: 0x479E0},
  "word1": {0xE2B1: 0x47D3A, 0x14D23: 0x47D60, 0x2CC59: 0x47D60},
  "branch": {0x4826A: 0x47BA8, 0x4826E: 0x47A9C, 0x48286: 0x47AC2, 0x4828E: 0x47AAC, 0x488C2: 0x47D42, 0x48E8A: 0x47F4E},
})
REGIONS = (REGION2, REGION3, REGION4)
R4_CODE = 0x479F0

# Stock's self-test: the loop at 0x5A00A calls the 42 functions of the table 0x5B124 one after the other.
TBL, TBL_LIT, TBL_LOOP = 0x5B124, 0x5A050, 0x5A00A
# The aligned stock words that hold a data address within 4 KB of region 2, and what they are. For region 3: how many there
# are, the sha256 of the sorted "address=value" list, and the nearest value below and above the run.
NEAR_REGION2 = {
  0x5878C: 0x5AF85,                # two 16-bit values of a data table, not a pointer
  0x5A26C: 0x5A270, 0x5A36C: 0x5A374, 0x5A508: 0x5A518, 0x5A50C: 0x5A520,      # local tables of the self-test functions
  0x5A634: 0x5A638, 0x5AC84: 0x5AC98, 0x5AC94: 0x5ACAC,
  0x5A050: 0x5B124,                # the self-test table; check 3.13 shows that the loop stops at its end
}
NEAR_REGION3 = (119, "32687e048ee1ef9ef0d0c39479c92c761dd26e70212bd6ed9bd53c07053f84fc", 0x56E8A, 0x57C00)


def u16(b, a):
  return struct.unpack_from(">H", b, a)[0]


def u32(b, a):
  return struct.unpack_from(">I", b, a)[0]


def sx(v, bits):
  return v - (1 << bits) if v & (1 << (bits - 1)) else v


row = LT.check_row


def _hx(xs):
  return "[" + ", ".join(f"{x:#x}" for x in xs) + "]"


def _show(pairs):
  return "[" + ", ".join(f"{a:#x}: {v:#x}" for a, v in pairs) + "]"


def _inside(a, windows):
  return any(lo <= a < hi for lo, hi in windows)


# ---- layout ------------------------------------------------------------------------------------------------------------
def block_of(C, region):
  """(lo, hi) of the region's calibration block, None for region 4."""
  return {2: (C.CAL53_ADDR, C.CAL53_ADDR + C.CAL53_LENGTH),
          3: (C.CAL6_ADDR, C.CAL6_ADDR + C.CAL6_LENGTH)}.get(region.number)


def code_of(C, region):
  """(lo, hi) of the region's code window."""
  return (R4_CODE, REGION4.run[1]) if region is REGION4 else tuple(C.CAVE_REGIONS[region.number - 1])


def layout_problem(C):
  """Why the regions the spec declares are not the ones this file, consts and cave_regions agree on, or None."""
  try:
    declared = tuple((int(lo), int(hi)) for lo, hi in C.CAVE_REGIONS)
  except (AttributeError, TypeError, ValueError):
    return f"consts.CAVE_REGIONS {getattr(C, 'CAVE_REGIONS', None)!r} is not ((start, end), ...)"
  if len(declared) != 3 or declared[0] != (R1_LO, C.CAL_ADDR):
    return f"consts.CAVE_REGIONS {declared}: want three regions, the first ({R1_LO:#x}, CAL_ADDR {C.CAL_ADDR:#x})"
  if (getattr(C, "CAVE2_START", None), getattr(C, "CAVE2_END", None)) not in ((None, None),
                                                                              (declared[1][0], declared[1][1] - 1)):
    return "consts.CAVE2_START / CAVE2_END differ from CAVE_REGIONS"
  try:
    region3 = CR.layout6(C)
    if CR.layout(C) is None or region3 is None:
      return "cave_regions knows no region 2 or region 3 for this spec"
    org3 = region3["R3_ORG"]
    guards = {2: CR.GUARDS, 3: CR.guards3(org3)}
  except Exception as e:  # noqa: BLE001  whatever cave_regions refuses the spec for is a layout problem
    return f"cave_regions refuses the spec: {e}"
  theirs = {2: (CR.R2_WINDOW, (CR.R2_ORG, CR.R2_END), (CR.CAL53_ADDR, CR.CAL53_ADDR + CR.CAL53_LENGTH)),
            3: (CR.R3_WINDOW, (org3, CR.R3_END), (CR.CAL6_ADDR, CR.CAL6_ADDR + CR.CAL6_LENGTH)),
            4: (CR.R4_WINDOW, (CR.R4_ORG, CR.R4_END), None)}
  for r in REGIONS:
    run, code, block = theirs[r.number]
    if (tuple(run), code, block) != (r.run, code_of(C, r), block_of(C, r)):
      return (f"region {r.number}: run, code window or calibration block of cave_regions {run} {code} {block} differ "
              f"from {r.run} {code_of(C, r)} {block_of(C, r)}")
    if not (r.run[0] <= code[0] < code[1] <= r.run[1] and code[0] % 4 == 0):
      return f"region {r.number}: code window {code} is not a 4-aligned part of the run {r.text}"
    if block is None:
      continue
    if not (r.run[0] <= block[0] < block[1] <= r.run[1] and block[0] % 4 == 0
            and (block[1] <= code[0] or code[1] <= block[0])):
      return (f"region {r.number}: calibration block {block} must be 4-aligned, "
              f"inside {r.text} and outside the code window")
    guard = {a for lo, hi in guards[r.number] for a in range(lo, hi)}
    if guard != set(range(*r.run)) - set(range(*code)) - set(range(*block)):
      return f"region {r.number}: cave_regions' guards are not the run less the code window and the calibration block"
  return None


def cave_windows(C):
  """The flash our own bytes may go to. Whatever changes elsewhere is a change of stock code or data (check 7.17)."""
  return [(C.CAVE_START, C.CAVE_END + 1), *(r.run for r in REGIONS)]


def scan_windows(C):
  """The flash left out when the output is searched for references into our areas: our own code may refer to itself."""
  return [CAVE1_FLASH, *(r.run for r in REGIONS)]


# ---- references into a range of flash ------------------------------------------------------------------------------------
def _named_addresses(img):
  out = {k: {} for k in KINDS}
  lo, hi = NAMED
  for i in range(4):
    kind = ("word4", "word1", "word2", "word1")[i]
    for k, (v,) in enumerate(struct.iter_unpack(">I", img[i:i + (len(img) - i) // 4 * 4])):
      if lo <= v < hi:
        out[kind][i + 4 * k] = v
  half = struct.unpack(f">{len(img) // 2}H", img[:len(img) // 2 * 2])
  for k, h in enumerate(half):
    i, top = 2 * k, h >> 12
    t = None
    if top == 0:
      if h & 0xF in (0, 1) and k + 1 < len(half):
        v = sx((h >> 4 & 0xF) << 16 | half[k + 1], 20)
        v = (v << 8 if h & 0xF else v) & 0xFFFFFFFF
        if lo <= v < hi:
          out["movi20"][i] = v
      continue
    if top in (0xA, 0xB):
      t = i + 4 + 2 * sx(h & 0xFFF, 12)
    elif top == 0xD:
      out["pcrel"][i] = (i & ~3) + 4 + 4 * (h & 0xFF)
    elif top == 0x9:
      out["pcrel"][i] = i + 4 + 2 * (h & 0xFF)
    elif h >> 8 in (0x89, 0x8B, 0x8D, 0x8F):
      t = i + 4 + 2 * sx(h & 0xFF, 8)
    elif h >> 8 == 0xC7:
      t = (i & ~3) + 4 + 4 * (h & 0xFF)
    if t is not None and lo <= t < hi:
      out["branch"][i] = t
  return out


def named_in(img, run):
  """Every place in img that could refer to an address in run = (lo, hi). {kind: {place: address}}, the kinds being
    word4, word2, word1   32-bit words at addresses that are a multiple of 4, only even, or odd
    movi20                movi20 / movi20s at every halfword
    branch                bra, bsr, bt, bf, bt.s, bf.s and mova at every halfword (address: the target)
    pcrel                 mov.l / mov.w @(disp,PC) at every halfword whose literal overlaps the run (address: the literal)"""
  lo, hi = run
  assert NAMED[0] + 4 <= lo < hi <= NAMED[1]
  places = cached(("named", sha(img)), lambda: _named_addresses(bytes(img)))
  out = {k: {a: v for a, v in places[k].items() if lo <= v < hi} for k in KINDS if k != "pcrel"}
  out["pcrel"] = {a: v for a, v in places["pcrel"].items() if v < hi and v + (4 if img[a] >> 4 == 0xD else 2) > lo}
  return out


def outside(hits, windows):
  """The hits whose place is outside every window."""
  return {k: {a: v for a, v in d.items() if not _inside(a, windows)} for k, d in hits.items()}


def places_of_values(img, run, windows):
  """7.13c, 7.13d, 7.12e: a second search that shares no code with the first. Every byte offset outside the windows where the
  next four bytes, read as one number, lie in run."""
  lo, hi = run
  out = []
  for high in range(lo >> 16, (hi - 1 >> 16) + 1):
    prefix, i = high.to_bytes(2, "big"), -1
    while (i := img.find(prefix, i + 1)) >= 0:
      if i + 4 <= len(img) and lo <= int.from_bytes(img[i:i + 4], "big") < hi and not _inside(i, windows):
        out.append(i)
  return sorted(out)


# ---- the disassembly listing and the list of data references ---------------------------------------------------------------
_ANNOTATION = re.compile(r"([A-Z_]+):([0-9a-f]{8})")


def read_listing(path):
  """(instruction addresses, [(line, address its annotation names)])."""
  starts, notes = set(), []
  with open(path) as f:
    for line in f:
      try:
        starts.add(int(line.split("\t", 1)[0], 16))
      except ValueError:
        pass
      for m in _ANNOTATION.finditer(line):
        notes.append((line.strip(), int(m.group(2), 16)))
  return starts, notes


def read_datarefs(path):
  """[(target, source, kind, function)] of the rows whose target and source are addresses."""
  rows = []
  with open(path) as f:
    for line in f:
      p = line.rstrip("\n").split("\t")
      try:
        rows.append((int(p[0], 16), int(p[1], 16), p[2], p[3] if len(p) > 3 else "-"))
      except (ValueError, IndexError):
        continue
  return rows


# ---- step 3: the stock image ---------------------------------------------------------------------------------------------
def table_bound(st):
  """(base, count, stride, problems) of stock's self-test loop, each instruction checked by its encoding:
    0x5A00A mov #0,r12; 0x5A00C mov #N,r11; 0x5A00E mov r12,r14; 0x5A010 mov r12,r13       i = 0, offset = 0
    0x5A012 extu.w r14,r2; 0x5A014 cmp/ge r11,r2; 0x5A016 bt 0x5A028                         leave when i >= N
    0x5A018 mov.l @(0x5A050,pc),r6; 0x5A01A mov r13,r0; 0x5A01C mov.l @(r0,r6),r2           load base[offset]
    0x5A01E add #S,r13; 0x5A020 jsr @r2; 0x5A022 add #1,r14; 0x5A024 bra 0x5A012; 0x5A026 add r0,r12
  The called functions keep r11, r13 and r14, so offset = S * i for i < N."""
  a = TBL_LOOP
  want = [(a + 0, 0xFFFF, 0xEC00), (a + 2, 0xFF00, 0xEB00), (a + 4, 0xFFFF, 0x6EC3), (a + 6, 0xFFFF, 0x6DC3),
          (a + 8, 0xFFFF, 0x62ED), (a + 10, 0xFFFF, 0x32B3), (a + 12, 0xFF00, 0x8900), (a + 14, 0xFF00, 0xD600),
          (a + 16, 0xFFFF, 0x60D3), (a + 18, 0xFFFF, 0x026E), (a + 20, 0xFF00, 0x7D00), (a + 22, 0xFFFF, 0x420B),
          (a + 24, 0xFFFF, 0x7E01), (a + 26, 0xF000, 0xA000), (a + 28, 0xFFFF, 0x3C0C)]
  problems = [f"{x:#x}: {u16(st, x):#06x} is not the expected {v:#06x}/{m:#06x}" for x, m, v in want
              if u16(st, x) & m != v]
  count, stride = u16(st, a + 2) & 0xFF, sx(u16(st, a + 20) & 0xFF, 8)
  literal = ((a + 14) & ~3) + 4 + 4 * (u16(st, a + 14) & 0xFF)
  leave, again = a + 16 + 2 * sx(u16(st, a + 12) & 0xFF, 8), a + 30 + 2 * sx(u16(st, a + 26) & 0xFFF, 12)
  if literal != TBL_LIT:
    problems.append(f"the mov.l at {a + 14:#x} loads {literal:#x}, not {TBL_LIT:#x}")
  if (leave, again) != (a + 30, a + 8):
    problems.append(f"the loop leaves to {leave:#x} and repeats from {again:#x}")
  return u32(st, TBL_LIT), count, stride, problems


def check_self_test_table(st):
  """3.13: the one computed read that ends at region 2."""
  base, count, stride, problems = table_bound(st)
  refs = named_in(st, (TBL, REGION2.run[0]))
  only_literal = refs["word4"] == {TBL_LIT: TBL} and not refs["word2"] and not refs["movi20"]
  readers = [a for a in range(BOOT_END, SIZE - 1, 2) if st[a] >> 4 == 0xD and (a & ~3) + 4 + 4 * st[a + 1] == TBL_LIT]
  end = base + count * stride
  return row("3.13", "stock's self-test loop reads its table only up to 0x5B1CB, the byte before region 2",
             not problems and base == TBL and stride == 4 and end == REGION2.run[0] and only_literal
             and readers == [TBL_LOOP + 14],
             lambda: f"{problems}; base {base:#x} count {count} stride {stride} end {end:#x}; references to the table "
             f"{ {k: _hx(v) for k, v in refs.items() if v} }; readers of {TBL_LIT:#x} {_hx(readers)}",
             lambda: f"{count} entries of {stride} bytes from {base:#x}, read at {TBL_LOOP + 14:#x}")


def words_near(st, starts, region):
  """{place: value} of the aligned stock words that hold an address near the run which is no instruction."""
  near = [(region.run[0] - NEAR, region.run[0]), (region.run[1], region.run[1] + NEAR)]
  words = struct.unpack(f">{SIZE // 4}I", st)
  return {4 * i: v for i, v in enumerate(words) if _inside(v, near) and v not in starts}


def _suffix(region):
  return {2: ("3.11", "3.12", "3.12L", "3.5b", "3.13L", "3.9Lb"),
          3: ("3.11c", "3.12c", "3.12Lc", "3.5c", "3.13Lc", "3.9Lc"),
          4: ("3.11d", "3.12d", None, "3.5d", None, "3.9Ld")}[region.number]


def check_run(st, C, region):
  lo, hi = region.run
  erased, bounded = st[lo:hi] == b"\xff" * (hi - lo), st[lo - 1] != 0xFF and st[hi] != 0xFF
  placed = SUM_RANGE[0] <= lo and hi <= SUM_RANGE[1] and not (lo < CRC_RANGE[1] and CRC_RANGE[0] < hi) and lo >= BOOT_END
  if region is not REGION4:
    placed = placed and FLASH_BLOCK[0] <= lo and hi <= FLASH_BLOCK[1]
  why = layout_problem(C)
  return row(_suffix(region)[0],
             f"region {region.number}: stock {region.text} is one erased run, under the 16-bit sum, outside both CRCs, "
             "and holds the declared code window and block", why is None and erased and bounded and placed,
             lambda: f"layout {why or 'as agreed'}; erased {erased}, bytes around it used {bounded}, placement {placed}",
             lambda: f"code {code_of(C, region)[0]:#x}-{code_of(C, region)[1] - 1:#x}; {hi - lo} erased bytes")


def check_no_reference(st, region):
  found = named_in(st, region.run)
  pins = {k: region.pins.get(k, {}) for k in KINDS}
  ok, extra = found == pins, ""
  if region is REGION2:                                       # each branch must be the low half of an aligned word
    ok = ok and all(a % 4 == 2 for a in found["branch"])
  if region is REGION3:
    factor = all(u16(st, MULTIPLIER[0] + 2 * k) == w for k, w in enumerate(MULTIPLIER[1]))
    ok = ok and factor and all(_inside(a, [STOCK_DATA]) for k in ("branch", "pcrel") for a in found[k])
    extra = "" if factor else "; the instructions at 0x31070 are not the pinned ones"
  return row(_suffix(region)[1],
             f"stock has no reference into {region.text}, only the pinned places that look like one", ok,
             lambda: "; ".join(f"{k} {_show(sorted(set(found[k].items()) ^ set(pins[k].items())))}" for k in KINDS
                               if found[k] != pins[k])
             + extra, lambda: f"{sum(map(len, found.values()))} pinned places")


def check_listing(st, region, listing):
  """The same from a disassembly listing, which knows code from data."""
  _, _, cid_data, cid_into, cid_near, _ = _suffix(region)
  names = {cid_data: "none of the pinned places is an instruction"
           + (" but the factor at 0x31070" if region is REGION3 else ""),
           cid_into: f"the listing has no instruction in {region.text} and no reference into it",
           cid_near: f"the stock words that point to data within 4 KB of region {region.number} are the pinned ones"}
  if listing is None:
    return [(cid, name, "SKIP", "no EPS_LISTING") for cid, name in names.items() if cid]
  starts, notes = cached(("listing", listing, os.path.getmtime(listing)), lambda: read_listing(listing))
  out = []
  listed = sorted(a for d in region.pins.values() for a in d if a in starts)
  if cid_data:
    in_data = sorted(a for a in starts if _inside(a, [STOCK_DATA])) if region is REGION3 else []
    out.append(row(cid_data, names[cid_data], listed == ([MULTIPLIER[0]] if region is REGION3 else []) and not in_data,
                   lambda: f"instructions at {_hx(listed)}, in the data tables {_hx(in_data[:10])}",
                   f"{len(starts)} listed instructions"))
  inside = sorted(a for a in starts if _inside(a, [region.run]))
  into = [line for line, v in notes if _inside(v, [region.run])]
  out.append(row(cid_into, names[cid_into], not inside and not into and (cid_data or not listed),
                 lambda: f"instructions {_hx(inside[:10])}, references {into[:10]}"
                 + ("" if cid_data else f", pinned places {_hx(listed)}"),
                 f"{len(notes)} references read"))
  if region is REGION2:
    got = words_near(st, starts, region)
    out.append(row(cid_near, names[cid_near], got == NEAR_REGION2, lambda: _show(sorted(got.items())),
                   lambda: f"{len(got)} words; "
                           f"the nearest points {min(region.run[0] - v for v in got.values())} bytes below the run"))
  if region is REGION3:
    got = words_near(st, starts, region)
    text = ";".join(f"{a:x}={v:x}" for a, v in sorted(got.items()))
    census = (len(got), sha(text.encode()), max((v for v in got.values() if v < region.run[0]), default=None),
              min((v for v in got.values() if v >= region.run[1]), default=None))
    out.append(row(cid_near, names[cid_near], census == NEAR_REGION3, lambda: f"{census}, pinned {NEAR_REGION3}",
                   lambda: f"{census[0]} words; nearest {census[2]:#x} and {census[3]:#x}"))
  return out


def check_datarefs(region, datarefs):
  cid = _suffix(region)[5]
  name = f"no known data reference goes into or out of {region.text}"
  if datarefs is None:
    return (cid, name, "SKIP", "no EPS_DATAREFS")
  refs = cached(("datarefs", datarefs, os.path.getmtime(datarefs)), lambda: read_datarefs(datarefs))
  bad = [r for r in refs if _inside(r[0], [region.run]) or _inside(r[1], [region.run])]
  if region is REGION2:                                       # and stock's table just below it is read by its loop only
    readers = sorted({(s, k) for t, s, k, _ in refs if TBL <= t < region.run[0]
                      and k in ("READ", "PARAM", "READ_WRITE", "WRITE")})
    return row(cid, name + ", and only the self-test loop reads its table",
               not bad and readers == [(TBL_LOOP + 14, "PARAM"), (TBL_LOOP + 18, "READ")],
               lambda: f"{bad[:10]}; the table is read at {readers}", f"{len(refs)} references")
  return row(cid, name, not bad, lambda: f"{bad[:10]}", f"{len(refs)} references")


def stock_checks(st, C, listing=None, datarefs=None):
  """Step 3. listing, datarefs: paths. Without one ("" or None) its checks are skipped."""
  listing, datarefs = listing or None, datarefs or None
  inputs = (sha(st), *((p, os.path.getmtime(p), os.path.getsize(p)) if p else None for p in (listing, datarefs)))
  out = []
  for region in REGIONS:
    out += [check_run(st, C, region), check_no_reference(st, region)]
    if region is REGION2:
      out.append(check_self_test_table(st))
    out += cached(("listings", region.number, *inputs),
                  lambda region=region: [*check_listing(st, region, listing), check_datarefs(region, datarefs)])
  return out


# ---- step 7: the finished image --------------------------------------------------------------------------------------------
def derived_sites(C, tail, cave2, cave3, cave4):
  """[(name, lo, hi)] as the builder writes them, for a finished image without its list of sites."""
  sites = [(AT.TAIL, CR.R1T_ORG, CR.R1T_ORG + len(tail or b""))]
  for region, blob in ((REGION2, cave2), (REGION3, cave3), (REGION4, cave4)):
    at = code_of(C, region)[0]
    sites.append((region.sites[0], at, at + len(blob or b"")))
    if region.block:
      sites.append((region.block, *block_of(C, region)))
  return sites


def stock_changed_bytes(C):
  return {a + k for a, v, _ in C.STOCK_BYTES_CHANGED for k in range(len(v) if v is not None else 4)}


def site_problems(C, region, sites, blob):
  """Why the region's sites are not where they belong: code inside its window and the compiled file, the block exactly in its
  place, and no other site in the run."""
  file, window, block = f"cave{region.number}.bin", code_of(C, region), block_of(C, region)
  code = [s for s in sites if s[0] in region.sites]
  own = code + [s for s in sites if s[0] == region.block]
  bad = []
  if not blob:
    bad.append(f"{file} is missing or empty")
  elif len(blob) > window[1] - window[0]:
    bad.append(f"{file} has {len(blob)} bytes, the code window {window[1] - window[0]}")
  if not code:
    bad.append(f"no code site for region {region.number}")
  end = window[0] + len(blob or b"")
  bad += [f"{n} {lo:#x}-{hi:#x} is outside the code window or {file}" for n, lo, hi in code
          if not window[0] <= lo < hi <= min(end, window[1])]
  if region.block and [(lo, hi) for n, lo, hi in own if n == region.block] != [block]:
    bad.append(f"the {region.block} is not written once at {block[0]:#x}-{block[1] - 1:#x}")
  if region is REGION4 and [(lo, hi) for _, lo, hi in code] != [(window[0], end)]:
    bad.append(f"region 4 is not one site at {window[0]:#x}")
  bad += [f"{n} {lo:#x}-{hi:#x} is written into region {region.number}'s run" for n, lo, hi in sites
          if (n, lo, hi) not in own and lo < region.run[1] and region.run[0] < hi]
  return bad


def region1_problems(C, sites, tail):
  """The same for region 1, its tail and the main calibration (part of 7.4b)."""
  bad = [f"{n} {lo:#x}-{hi:#x} is outside region 1" for n, lo, hi in sites if n in (AT.CODE1, AT.RODATA1)
         and not R1_LO <= lo < hi <= C.CAL_ADDR]
  bad += [f"{n} {lo:#x}-{hi:#x} is outside {C.CAL_ADDR:#x}-0x4ffff" for n, lo, hi in sites
          if n == AT.MAIN_CAL and not C.CAL_ADDR <= lo < hi <= CAVE1_FLASH[1]]
  want = (CR.R1T_ORG, CR.R1T_ORG + len(tail or b""))
  tails = [(lo, hi) for n, lo, hi in sites if n == AT.TAIL]
  if not tail or tails != [want] or want[1] > CR.R1T_END:
    bad.append(f"region 1's tail: sites {[(hex(lo), hex(hi)) for lo, hi in tails]}, "
               f"cave1t.bin {len(tail or b'')} bytes, want one at "
               f"{CR.R1T_ORG:#x} ending at or below {CR.R1T_END:#x}")
  return bad


def check_surroundings(st, img, C, own2, extra_changed):
  """7.5b: the flash block of regions 2 and 3. Region 3's run has its own checks (7.3c, 7.7c). Compared byte by byte and again
  as one hash with our areas blanked."""
  allowed = stock_changed_bytes(C) | {a + k for a, n in extra_changed for k in range(n)}
  bad = [i for i in range(FLASH_BLOCK[0], SUM_WORD) if img[i] != st[i] and i not in allowed
         and not _inside(i, [REGION2.run, REGION3.run])]
  blank = [(lo, hi) for _, lo, hi in own2] + [REGION3.run] + [(i, i + 1) for i in allowed
                                                              if FLASH_BLOCK[0] <= i < SUM_WORD]
  copies = [bytearray(b[:SUM_WORD]) for b in (st, img)]
  for copy in copies:
    for lo, hi in blank:
      copy[lo:hi] = bytes(hi - lo)
  a, b = (sha(c[FLASH_BLOCK[0]:]) for c in copies)
  return row("7.5b", "in flash block 0x50000-0x5FF7F everything but our areas and the listed bytes is stock",
             not bad and a == b,
             lambda: f"{len(bad)} changed bytes from {bad[0]:#x}" if bad
             else "a byte of region 2 outside its sites changed", f"sha256 {b}")


def check_region_output(st, img, C, sites, region, blob, windows, more=()):
  """The placement, read-back, erased-rest and reference checks of one region. more: problems found elsewhere that belong to
  its placement check."""
  lo, hi = region.run
  at = code_of(C, region)[0]
  own = [s for s in sites if s[0] in region.sites or s[0] == region.block]
  covered = {i for _, a, b in own for i in range(a, b)}
  changed = [i for i in range(lo, hi) if img[i] != st[i]]
  stray = [i for i in changed if i not in covered]
  same = bool(blob) and img[at:at + len(blob)] == blob
  rest = [i for i in range(lo, hi) if i not in covered and img[i] != 0xFF]
  bad = [*site_problems(C, region, sites, blob), *more]
  text, n = region.text, region.number
  was, now = (outside(named_in(x, region.run), windows) for x in (st, img))
  differ = {k: sorted(set(was[k].items()) ^ set(now[k].items())) for k in KINDS if was[k] != now[k]}
  was2, now2 = (places_of_values(x, region.run, windows) for x in (st, img))

  own_text = lambda: ", ".join(f"{name} {a:#x}-{b - 1:#x}" for name, a, b in own)
  placement = (f"region {n}'s sites are inside its code window and calibration block, and no other site is in {text}"
               + ("; region 1's sites, tail and calibration are in their windows" if region is REGION2 else ""))
  read_back = f"cave{n}.bin reads back"
  attribution = (f"every changed byte of {text} belongs to a site, and {read_back}", not stray and same,
                 lambda: (f"{len(stray)} bytes from {stray[0]:#x} belong to none; " if stray else "")
                 + f"read-back {same}", f"{len(changed)} changed")
  erased = lambda: f"{len(rest)} bytes used, from {rest[0]:#x}"
  refs = (f"outside our areas the image refers to {text} only where stock did", not differ,
          lambda: "; ".join(f"{k} {_show(d[:6])}" for k, d in differ.items()), f"{sum(map(len, now.values()))} places")
  values = (f"a second search finds the same addresses in {text} as in stock, at any byte offset", was2 == now2,
            lambda: f"{_hx(sorted(set(was2) ^ set(now2))[:12])} differ", lambda: f"at {_hx(now2)}")
  place = (placement, not bad, lambda: "; ".join(bad[:6]), own_text)
  rest_row = (f"the rest of {text} is still erased", not rest, erased, f"{hi - lo - len(covered)} of {hi - lo} bytes")
  if region is REGION4:
    return [row("7.4e", *place),
            row("7.7e", f"{read_back}, and the rest of {text} is still erased", same and not rest,
                lambda: f"read-back {same}, {len(rest)} bytes used"),
            row("7.12e", refs[0] + ", by two searches", not differ and was2 == now2,
                lambda: refs[2]() + " " + values[2]())]
  ids = {2: ("7.3b", "7.4b", "7.7b", "7.12b", "7.13c"), 3: ("7.3c", "7.4c", "7.7c", "7.12c", "7.13d")}[n]
  return [row(cid, *r) for cid, r in zip(ids, (attribution, place, rest_row, refs, values))]


def check_tail_output(img, C, tail):
  code_end, at, end = R1_LO + CR.R1_CODE_LEN, CR.R1T_ORG, CR.R1T_ORG + len(tail or b"")
  same = bool(tail) and img[at:end] == tail
  used = [i for i in (*range(code_end, at), *range(end, C.CAL_ADDR)) if img[i] != 0xFF]
  return row("7.7t", "region 1's tail reads back, and the bytes before and after it are still erased", same and not used,
             lambda: f"read-back {same}; {len(used)} bytes used {_hx(used[:4])}",
             lambda: f"{len(tail)} bytes at {at:#x}, {C.CAL_ADDR - end} erased bytes after it")


def post_checks(st, img, C, sites, cave2, cave3, cave4, r1_tail, extra_changed=(), with_717=True):
  """Step 7. sites: the builder's list of (name, address, length, old, new), or None to derive it from the compiled files.
  extra_changed: [(address, length)] of the stock bytes that change beyond consts.STOCK_BYTES_CHANGED."""
  why = layout_problem(C)
  if why:
    return [row("7.4b", "the regions are where consts and cave_regions say", False, f"layout: {why}")]
  at = [(s[0], s[1], s[1] + s[2]) for s in sites] if sites is not None else derived_sites(C, r1_tail, cave2, cave3, cave4)
  windows = scan_windows(C)
  own2 = [s for s in at if s[0] in REGION2.sites or s[0] == REGION2.block]
  second = check_region_output(st, img, C, at, REGION2, cave2, windows, region1_problems(C, at, r1_tail))
  out = [*second[:2], check_surroundings(st, img, C, own2, extra_changed), *second[2:],
         check_tail_output(img, C, r1_tail)]
  out += check_region_output(st, img, C, at, REGION3, cave3, windows)
  out += check_region_output(st, img, C, at, REGION4, cave4, windows)
  if with_717:                     # the builder has its own 7.17, which also knows every site
    out.append(check_717(st, img, C, sites, extra_changed))
  return out


def declared_site_starts(sites, extra_changed):
  """For each run of bytes in extra_changed, the start of the site that holds it whole. A run in no site keeps its own start,
  and the comparison with the sites then fails. A table is one site but changes in several runs."""
  return {next((s[1] for s in sites if s[1] <= a and a + n <= s[1] + s[2]), a) for a, n in extra_changed}


def check_717(st, img, C, sites, extra_changed=()):
  """7.17: outside our areas exactly the listed bytes change. With sites None only the bytes are compared."""
  windows = cave_windows(C)
  listed = [a for a, _, _ in C.STOCK_BYTES_CHANGED]
  changed = [i for i in range(SIZE) if img[i] != st[i] and not _inside(i, windows)]
  covered = all(any(a <= i < a + 4 for a in listed) or any(a <= i < a + n for a, n in extra_changed) for i in changed)
  left = [a + k for a, n in extra_changed for k in range(n) if img[a + k] == st[a + k]]
  written = want = []
  if sites is not None:
    want = sorted(set(listed) | declared_site_starts(sites, extra_changed))
    written = sorted({s[1] for s in sites if not _inside(s[1], windows) and s[3] != s[4]})
  return row("7.17", "in stock code and data exactly the listed bytes change", written == want and covered and not left,
             lambda: f"sites {_hx(written)}, listed {_hx(want)}, changed {_hx(changed[:20])}"
             + (f"; listed but still stock {_hx(left[:8])}" if left else ""),
             lambda: f"{len(changed)} bytes")


# ---- judge a finished image ------------------------------------------------------------------------------------------------
def load_consts(spec):
  s = importlib.util.spec_from_file_location("consts_region_checks", os.path.join(spec, "consts.py"))
  m = importlib.util.module_from_spec(s)
  sys.path.insert(0, spec)
  try:
    s.loader.exec_module(m)
  finally:
    sys.path.remove(spec)
  return m


def main(argv=None):
  here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
  ap = argparse.ArgumentParser(description="the region checks and the value checks on a finished image")
  ap.add_argument("--image", required=True)
  ap.add_argument("--cal", default="R-S1", help="the calibration the image was built with")
  ap.add_argument("--letter", default="C", help="the part number letter the image was built with")
  ap.add_argument("--cave-dir", default=os.path.join(here, "firmware", "out", "cave"))
  ap.add_argument("--spec", default=os.environ.get("EPS_SPEC_DIR") or os.path.join(here, "spec"))
  ap.add_argument("--stock", default=os.environ.get("EPS_STOCK_IMAGE", ""))
  ap.add_argument("--listing", default=os.environ.get("EPS_LISTING", ""))
  ap.add_argument("--datarefs", default=os.environ.get("EPS_DATAREFS", ""))
  a = ap.parse_args(argv)
  read = lambda p: open(p, "rb").read()
  try:
    st, img = read(a.stock), read(a.image)
    tail, *caves = (read(os.path.join(a.cave_dir, f"cave{n}.bin")) for n in ("1t", 2, 3, 4))
  except OSError as e:
    print(f"REFUSED: {e}")
    return 2
  if len(st) != SIZE or len(img) != SIZE:
    print(f"REFUSED: stock has {len(st):#x} bytes, the image {len(img):#x}, want {SIZE:#x}")
    return 2
  C = load_consts(os.path.abspath(a.spec))
  if a.cal not in C.V6_CALS:
    ap.error(f"--cal {a.cal}: the spec has {sorted(C.V6_CALS)}")
  variant, f, cal = "R" if C.V6_CALS[a.cal]["rom_variant"] else "K", C.CAL_OFFSETS, C.CAL_ADDR
  torque = img[CR.CAL6_ADDR:CR.CAL6_ADDR + CR.CAL6_LENGTH]
  results = [*stock_checks(st, C, a.listing, a.datarefs),
             *post_checks(st, img, C, None, *caves, tail, LT.changed_runs(variant, a.letter)),
             *LT.check_pinned_changes(st, img, variant, cave_windows(C), C, letter=a.letter),
             *LT.check_flash_block_b(st, img, variant),
             *IV.check_angle_floor(img, cal, f["clamp_row"], f["cap_a"], C),
             *IV.check_angle_row(img, cal, f["clamp_row"]),
             *IV.check_main_words(img, a.cal, cal, f), *IV.check_motor_speed_clamp(st, img),
             *IV.check_fb_term_limit(st, img),
             *IV.check_divisor(img, cal, f["h_lo"], f["hands_t_on"]),
             *IV.check_pinned_values(img, a.cal, cal, f["rl_release_d"], CR.CAL53_ADDR, CR.CAL6_ADDR, C.V6_IMAGE_NO),
             *IV.check_torque_limits(st, img, variant, a.cal, torque, IV.field_values(img, cal, f["d_max"])[0], C)]
  for cid, name, status, detail in results:
    print(f"  {status} {cid} {name}" + (f": {detail}" if detail else ""))
  n = {s: sum(r[2] == s for r in results) for s in ("PASS", "FAIL", "SKIP")}
  print(f"{len(results)} checks: {n['PASS']} PASS, {n['FAIL']} FAIL, {n['SKIP']} SKIP; "
        f"image sha256 {hashlib.sha256(img).hexdigest()}")
  return 1 if n["FAIL"] else 0


if __name__ == "__main__":
  sys.exit(main())
