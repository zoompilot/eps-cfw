"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Where our bytes go in flash, and which words of region 1 point at the other regions. The image builder, the emulator and
the build checks all take the layout from here, so that none of them can forget a region: a call into flash that is still
erased would run 0xFF bytes. The layout is compared with the spec's (layout(), layout6()), never taken from it.

  region 1    0x4BB00..0x4EF4D   cave.bin: controller.c, arith.c, engage_seed.c and the two entries
  tail        0x4EF50..0x4EFFB   the end of cave.bin: stage_clamp_v6. At least 16 erased bytes follow it.
  main cal    0x4F00C..0x4FFFF   consts.serialise_cal()
  region 2    0x5B1DC..0x5BFE3   cave2.bin: safety_checks.c
  cal53       0x5BFE4..0x5BFEF   consts.serialise_cal53(), the enable block
  region 3    0x574B0..0x57B9F   cave3.bin: raised_torque.c
  cal6        0x57BA0..0x57BE7   consts.serialise_cal6(), the raised-torque block
  region 4    0x479F0..0x47FFF   cave4.bin: the functions of safety_checks.c marked R4

Each region lies in a run of flash that stock leaves erased. All four runs are inside the range of stock's 16-bit sum and
outside its two CRC ranges. The bytes of a run that we don't use (the guards) stay 0xFF.

  load(outdir)            the regions of a build as [(address, bytes)], checked against regions.json
  cal_blocks(vals)        the three calibration blocks as [(address, bytes)]
  place(stock, ...)       puts regions and blocks into a copy of the stock flash; every byte has to be erased there
  check_regions(regions)  refuses regions that do not fit together, for instance a call that ends in erased flash
  check_image(img)        the same for a whole flash image
  syms(outdir)            {name: address} of all functions of a build
"""
import hashlib
import json
import os
import struct

R1_ORG = 0x4BB00
R1_WINDOW = (0x4BAB1, 0x50000)        # the erased run; 0x4BAB0 is a byte of stock's data
R1_CODE_LEN = 13390                   # region 1 without its tail
R1T_ORG, R1T_END = 0x4EF50, 0x4EFFC   # the tail
R2_WINDOW = (0x5B1CC, 0x5C000)        # stock's code ends before it and goes on after it
R2_ORG, R2_END = 0x5B1DC, 0x5BFE4
CAL53_ADDR, CAL53_LENGTH = 0x5BFE4, 12
R3_WINDOW = (0x5749E, 0x57C00)
R3_ORG, R3_END = 0x574B0, 0x57BA0
CAL6_ADDR, CAL6_LENGTH = 0x57BA0, 72
R4_WINDOW = (0x479E0, 0x48000)
R4_ORG, R4_END = 0x479F0, 0x48000
R4_SECTION = ".text4"                 # region 4 is linked with region 2 (cave2.elf), as this section
MAIN_CAL_ADDR = 0x4F00C
GUARDS = ((R2_WINDOW[0], R2_ORG), (CAL53_ADDR + CAL53_LENGTH, R2_WINDOW[1]))      # of region 2's run

# The words of region 1 that hold the address of a function region 1 calls ("call literals", see src/cave.h) and that the
# build changes: address of the word: (the function it named, that function's address, the function it names now).
# consts.R2_LITERALS has the same 24 rows, and layout() compares them.
TO_REGION2 = {
  0x4E7F8: ("fw_tick_body", 0x4E560, "fw_tick_body_v53"),
  0x4E7FC: ("write_permit", 0x4BF4A, "write_permit_v6"),
  0x4E554: ("frame_slow", 0x4E29C, "frame_slow_v53"),
  **{a: ("mul_shr16", 0x4BBE0, "mul_shr16_v53") for a in (0x4D304, 0x4D3A4, 0x4D5AC, 0x4D6C4, 0x4DA10, 0x4DE60)},
  **{a: ("interp", 0x4D298, "interp_v53") for a in (0x4D6C0, 0x4DA14)},
  **{a: ("interp_floor", 0x4D308, "interp_floor_v53") for a in (0x4D3B4, 0x4D3D4, 0x4D6D0, 0x4DB28, 0x4E138)},
}
TO_REGION3 = {
  0x4D0F4: ("g_ok", 0x4CF80, "g_ok_v6"),
  0x4D21C: ("slew_ok", 0x4D178, "slew_ok_v6"),
  0x4DA1C: ("taper", 0x4D5C0, "taper_v6"),
  0x4DE68: ("mul_shr14", 0x4BBD4, "mul_shr14_env"),
  0x4E14C: ("udiv24", 0x4BC0C, "udiv24_v6"),
}
TO_REGION4 = {
  0x4E110: ("d_limit", 0x4D440, "d_limit_v6"),
  0x4E120: ("stage_authority", 0x4DB7C, "sec_check"),
}
TO_TAIL = {
  0x4E114: ("stage_clamp", 0x4D3E4, "stage_clamp_v6"),
}
CALL_LITERALS = {**TO_REGION2, **TO_REGION3, **TO_REGION4, **TO_TAIL}

# Stock RAM and flash that the functions ending in _v6 use beside the lists in consts.py:
# address: (bytes, the functions that may, None for any of ours). The image builder and checks/addresses.py hold to it.
V6_STOCK_READS = {0xFFF85066: (2, None), 0xFFF850C0: (2, None), 0xFFF84A7E: (2, None), 0x56674: (2, ("camera_v6",)),
                  0xFFF81048: (2, None)}
# stock's fault word, and the two cells that write_permit_v6 tests by writing them (it puts them back)
V6_STOCK_WRITES = {0xFFF81048: (2, ("hit_v6",)), 0xFFF85066: (2, ("write_permit_v6", "camera_v6")),
                   0xFFF850C0: (2, ("write_permit_v6",))}
V6_SR = ("hit_v6", 2)                 # the only function that writes SR, twice: interrupts off around stock's fault word

# Older names for parts of the table above, which builder/ and emulator/ use.
R2_LITERALS_V53 = {a: row for a, row in CALL_LITERALS.items() if row[2].endswith("_v53")}
V6_LITERALS = {a: row for a, row in CALL_LITERALS.items() if a not in R2_LITERALS_V53}
V6_LITERALS_BASE = {a: row for a, row in V6_LITERALS.items() if a not in TO_TAIL}
V6_IN_R1T, V6_IN_R4, V6_IN_R2 = frozenset(TO_TAIL), frozenset(TO_REGION4), frozenset(V6_LITERALS) & frozenset(TO_REGION2)
R3_ORGS = (R3_ORG,)


def r2_lits(C=None):
  """The rows whose function is in region 2."""
  return dict(TO_REGION2)


def v6_lits(C=None):
  """The rows whose function ends in _v6, and the two with other names (mul_shr14_env, sec_check)."""
  return dict(V6_LITERALS)


def rev33(C=None):
  return True


def rev6(C=None):
  return True


def guards3(r3_org):
  """The guard bytes of region 3's run."""
  return ((R3_WINDOW[0], r3_org), (CAL6_ADDR + CAL6_LENGTH, R3_WINDOW[1]))


class CaveRegionError(Exception):
  pass


def _need(cond, msg):
  if not cond:
    raise CaveRegionError(msg)


def _erased(b):
  return all(x == 0xFF for x in b)


def _sha(b):
  return hashlib.sha256(b).hexdigest()


def _C(C):
  if C is None:
    import consts as C  # noqa: N811  the spec on sys.path
  return C


# ---- the layout against the spec ----------------------------------------------------------------------------------------
def _same(C, want, what):
  bad = {k: getattr(C, k, None) for k, v in want.items() if getattr(C, k, None) != v}
  _need(not bad, f"{what}: consts.py has {bad}, cave_regions.py {({k: want[k] for k in bad})}")
  return want


def layout(C=None):
  """Region 2, the enable block, region 1's tail, region 4 and the call literals, compared with the spec."""
  C = _C(C)
  _same(C, {"CAVE_START": R1_ORG, "CAL_ADDR": MAIN_CAL_ADDR, "R1_CODE_END": R1_ORG + R1_CODE_LEN, "R1T_ORG": R1T_ORG,
            "R1T_END": R1T_END, "R4_ORG": R4_ORG, "R4_END": R4_END}, "region 1, its tail and region 4")
  want = _same(C, {"R2_ORG": R2_ORG, "R2_END": R2_END, "CAL53_ADDR": CAL53_ADDR, "CAL53_LENGTH": CAL53_LENGTH}, "region 2")
  bad = sorted(hex(a) for a in set(C.R2_LITERALS) | set(CALL_LITERALS) if C.R2_LITERALS.get(a) != CALL_LITERALS.get(a))
  _need(not bad, f"consts.R2_LITERALS and cave_regions.CALL_LITERALS differ at {bad}")
  return want


def layout6(C=None):
  """Region 3 and the raised-torque block, compared with the spec."""
  return _same(_C(C), {"R3_ORG": R3_ORG, "R3_END": R3_END, "CAL6_ADDR": CAL6_ADDR, "CAL6_LENGTH": CAL6_LENGTH,
                       "R3_GUARD_LO": R3_WINDOW[0], "R3_GUARD_HI": R3_WINDOW[1]}, "region 3")


# ---- a build's regions --------------------------------------------------------------------------------------------------
def load(outdir, C=None, strict=False):
  """[(address, bytes)] of regions 1 to 4 of a firmware build. regions.json has to name each file with its sha256."""
  p = os.path.join(outdir, "regions.json")
  _need(os.path.isfile(p), f"{outdir} has no regions.json: not a finished firmware build")
  regions = [(org, open(os.path.join(outdir, f), "rb").read())
             for org, f in ((R1_ORG, "cave.bin"), (R2_ORG, "cave2.bin"), (R3_ORG, "cave3.bin"), (R4_ORG, "cave4.bin"))]
  _check_regions_json(json.load(open(p)), regions, "cave.bin", "cave2.bin", "cave3.bin")
  check_regions(regions, C, strict=strict)
  return regions


def _check_regions_json(doc, regs, r1_name, r2_name, r3_name=None):
  """regions.json (doc) names exactly these regions, with their address, file and sha256."""
  rows = {r.get("name"): r for r in doc.get("regions", [])}
  want = dict(zip(("r1", "r2", "r3", "r4"), zip(regs, (r1_name, r2_name, r3_name, "cave4.bin"))))
  _need(set(rows) == set(want), f"regions.json names {sorted(rows)}, loaded {sorted(want)}")
  for k, ((org, data), file) in want.items():
    got = (rows[k].get("org"), rows[k].get("file"), rows[k].get("sha256"))
    _need(got == (org, file, _sha(data)), f"regions.json {k}: {got}; loaded {(org, file, _sha(data))}")


def _words_into(r1, window):
  """(address, value) of every aligned word of region 1 whose value lies in window."""
  return [(R1_ORG + o, v) for o, (v,) in zip(range(0, len(r1), 4), struct.iter_unpack(">I", r1[:len(r1) & ~3]))
          if window[0] <= v < window[1]]


def _hex(words):
  return ", ".join(f"{a:#x} = {v:#x}" for a, v in words) or "none"


def check_tail(r1, strict):
  """Region 1's file with its tail: erased bytes between the code and the tail, and the tail ends in time. strict: the word
  0x4E114 names the tail and no other word does, and the tail itself names one address outside region 1, its last word
  (the table ENV_K4 in region 3)."""
  at, end = R1T_ORG - R1_ORG, R1T_END - R1_ORG
  _need(at < len(r1) <= end, f"region 1 with its tail has {len(r1)} bytes, want more than {at} and at most {end}")
  _need(_erased(r1[R1_CODE_LEN:at]) and r1[at:at + 2] != b"\xff\xff",
        "region 1's tail does not start at 0x4EF50 after erased bytes")
  if strict:
    named = _words_into(r1, (R1_ORG + R1_CODE_LEN, MAIN_CAL_ADDR))
    _need(named == [(a, R1T_ORG) for a in TO_TAIL],
          f"words naming region 1's tail: {_hex(named)}; want 0x4E114 = 0x4EF50 alone")
    out = [(a, v) for w in (R2_WINDOW, R3_WINDOW, R4_WINDOW) for a, v in _words_into(r1, w) if a >= R1T_ORG]
    _need(len(out) == 1 and out[0][0] == R1_ORG + len(r1) - 4 and R3_ORG <= out[0][1] < R3_END,
          f"words of region 1's tail that name regions 2 to 4: {_hex(out)}; want its last word alone, naming region 3")


def check_regions(regions, C=None, syms2=None, strict=False, r3=True):
  """Refuse regions that do not fit together. Every aligned word of region 1 that names the window of region 2, 3 or 4 has
  to point at code there. strict (the image builder): these words are exactly the rows of CALL_LITERALS, and with syms2
  ({name: address}) each one names its function. A caller that puts only some regions into flash is refused; r3 is not
  used any more."""
  orgs = [o for o, _ in regions]
  _need(orgs == [R1_ORG, R2_ORG, R3_ORG, R4_ORG], f"regions at {[hex(o) for o in orgs]}; want regions 1 to 4 at "
        f"{R1_ORG:#x}, {R2_ORG:#x}, {R3_ORG:#x} and {R4_ORG:#x}. A call into a missing one would run erased flash")
  layout(C)
  layout6(C)
  r1 = regions[0][1]
  check_tail(r1, strict)
  for k, window, end, rows in ((2, R2_WINDOW, R2_END, TO_REGION2), (3, R3_WINDOW, R3_END, TO_REGION3),
                               (4, R4_WINDOW, R4_END, TO_REGION4)):
    org, code = regions[k - 1]
    _need(0 < len(code) <= end - org, f"region {k} has {len(code)} bytes, room for {end - org}")
    words = _words_into(r1[:R1_CODE_LEN], window)
    _need(words, f"no word of region 1 names region {k}: its call literals were not changed")
    for a, v in words:
      _need(org <= v < org + len(code) and v % 2 == 0, f"word {a:#x} = {v:#x} is not inside the code of region {k}")
      _need(code[v - org:v - org + 2] != b"\xff\xff", f"word {a:#x} = {v:#x} points at erased bytes in region {k}")
    if not strict:
      continue
    _need(sorted(a for a, _ in words) == sorted(rows),
          f"words of region 1 naming region {k}: {_hex(words)}; want exactly {[hex(a) for a in sorted(rows)]}")
    for a, v in words if syms2 is not None else ():
      name = rows[a][2]
      got = syms2.get(name, syms2.get("_" + name))
      _need(got == v, f"call literal {a:#x} = {v:#x}, but {name} in region {k} is at {got if got is None else hex(got)}")


def check_image(img, C=None):
  """A whole flash image: every word of region 1 that names region 2, 3 or 4 points at bytes that are not erased, and the
  guards are 0xFF. True if region 1 names region 2, that is, if the image has our code."""
  layout(C)
  layout6(C)
  r1 = bytes(img[R1_ORG:MAIN_CAL_ADDR])                # not the calibration after it, whose numbers are no addresses
  for k, window, lo, hi in ((2, R2_WINDOW, R2_ORG, R2_END), (3, R3_WINDOW, R3_ORG, R3_END), (4, R4_WINDOW, R4_ORG, R4_END)):
    for a, v in _words_into(r1, window):
      _need(lo <= v < hi and v % 2 == 0 and bytes(img[v:v + 2]) != b"\xff\xff",
            f"image word {a:#x} = {v:#x}: region {k} is not there (erased flash)")
  for lo, hi in (*GUARDS, *guards3(R3_ORG), (R4_WINDOW[0], R4_ORG), (R1T_END, MAIN_CAL_ADDR)):
    _need(_erased(img[lo:hi]), f"image: the guard bytes {lo:#x}..{hi - 1:#x} are not all 0xFF")
  return bool(_words_into(r1, R2_WINDOW))


# ---- into flash ---------------------------------------------------------------------------------------------------------
def cal_blocks(vals, C=None, for_car=False, cal6=None):
  """[(address, bytes)] of the main calibration, the enable block and the raised-torque block. cal6=None gives the block
  that changes nothing: stock's own torque limits."""
  C = _C(C)
  layout(C)
  layout6(C)
  out = [(C.CAL_ADDR, C.serialise_cal(vals, for_car=for_car)), (CAL53_ADDR, C.serialise_cal53(vals)),
         (CAL6_ADDR, C.serialise_cal6(cal6))]
  for (addr, b), n in zip(out, (C.CAL_LENGTH, CAL53_LENGTH, CAL6_LENGTH)):
    _need(len(b) == n, f"the calibration block at {addr:#x} has {len(b)} bytes, want {n}")
  return out


def default_cal53(C=None):
  """The enable block of consts.cal_values(), which the model uses too when it is given none."""
  b = _C(C).serialise_cal53()
  _need(len(b) == CAL53_LENGTH, f"serialise_cal53 gave {len(b)} bytes")
  return b


def place(stock, regions, blocks):
  """A bytearray: stock with the regions and calibration blocks in it, checksums not adjusted. Each part has to be one of
  this layout's, lie on erased bytes and overlap no other, and the guards stay 0xFF."""
  for what, (lo, hi) in (("2", R2_WINDOW), ("3", R3_WINDOW), ("4", R4_WINDOW)):
    _need(_erased(stock[lo:hi]), f"stock {lo:#x}..{hi - 1:#x} (region {what}) is not fully erased")
  img, spans = bytearray(stock), []
  for org, data in (*regions, *blocks):
    lo, hi = org, org + len(data)
    fits = (R1_ORG <= lo and hi <= R1_WINDOW[1]
            or lo == R2_ORG and hi <= R2_END or (lo, len(data)) == (CAL53_ADDR, CAL53_LENGTH)
            or lo == R3_ORG and hi <= R3_END or (lo, len(data)) == (CAL6_ADDR, CAL6_LENGTH)
            or lo == R4_ORG and hi <= R4_END)
    _need(fits, f"{lo:#x}..{hi:#x} is none of our regions or calibration blocks, or it is too long")
    _need(_erased(stock[lo:hi]), f"stock {lo:#x}..{hi:#x} is not erased")
    for a, b in spans:
      _need(hi <= a or b <= lo, f"{lo:#x}..{hi:#x} overlaps {a:#x}..{b:#x}")
    spans.append((lo, hi))
    img[lo:hi] = data
  for lo, hi in (*GUARDS, *guards3(R3_ORG), (R4_WINDOW[0], R4_ORG)):
    _need(_erased(img[lo:hi]), f"the guard bytes {lo:#x}..{hi - 1:#x} were written")
  return img


# ---- what a build declares ----------------------------------------------------------------------------------------------
_AFTER_REGION1 = (
  {"name": "r2", "org": R2_ORG, "end": R2_END, "run": R2_WINDOW, "guards": GUARDS,
   "cal": ("cal53", CAL53_ADDR, CAL53_LENGTH)},
  {"name": "r3", "org": R3_ORG, "end": R3_END, "run": R3_WINDOW, "guards": guards3(R3_ORG),
   "cal": ("cal6", CAL6_ADDR, CAL6_LENGTH)},
  {"name": "r4", "org": R4_ORG, "end": R4_END, "run": R4_WINDOW, "guards": ((R4_WINDOW[0], R4_ORG),), "cal": None},
)


def extra_regions(src, C=None):
  """The regions after region 1 that a build declares: [{name, file, org, length, end, run, guards, cal}]. src is a build
  folder, the path or the content of a regions.json, or None. Without a regions.json, or with region 1 alone, the list is
  empty; any other set of regions than all four is refused.
    end     first address after the room for code      run   the erased run in stock
    guards  ((from, to), ...) in it                   cal   (name, address, length) of its calibration block, or None"""
  if isinstance(src, str):
    path = os.path.join(src, "regions.json") if os.path.isdir(src) else src
    src = json.load(open(path)) if os.path.isfile(path) else None
  if src is None:
    return []
  rows = src.get("regions", [])
  names = [r.get("name") for r in rows]
  _need(names in (["r1"], ["r1", "r2", "r3", "r4"]), f"regions.json names {names}, want r1, r2, r3, r4")
  _need(rows[0].get("org") == R1_ORG, f"regions.json: r1 at {rows[0].get('org')}, want {R1_ORG:#x}")
  out = []
  for row, region in zip(rows[1:], _AFTER_REGION1):
    org, n, end = row.get("org"), row.get("length"), row.get("end_limit")
    _need((org, end) == (region["org"], region["end"]),
          f"regions.json: {row['name']} at {org} with end_limit {end}, want {region['org']:#x} and {region['end']:#x}")
    _need(isinstance(n, int) and 0 < n <= end - org, f"regions.json: {row['name']} has length {n}, room for {end - org}")
    out.append({**region, "file": row.get("file"), "length": n})
  return out


def syms(outdir):
  """{name: address} of a build: cave.nm, with the functions of cave2.nm and cave3.nm, which have to agree with it."""
  def read(name):
    rows = (line.split() for line in open(os.path.join(outdir, name)))
    return {r[2]: int(r[0], 16) for r in rows if len(r) == 3}
  out = read("cave.nm")
  for name, window in (("cave2.nm", R2_WINDOW), ("cave3.nm", R3_WINDOW)):
    for k, v in read(name).items():
      if window[0] <= v < window[1]:
        _need(out.setdefault(k, v) == v, f"{k} is at {out[k]:#x} in cave.nm and at {v:#x} in {name}")
  return out
