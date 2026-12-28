"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

V5.3: the one definition of where the cave's bytes go. Every image builder and emulator loader takes the cave's
regions and calibration blocks from here, so none of them can forget region 2 (it would execute 0xFF there).

Layout (spec revision 3.3, consts.REV33):
  region 1   0x4BB00 ..        cave.bin: the V5.2 cave, except the call-target literal words consts.R2_LITERALS, which
                               name functions in region 2
  main cal   consts.CAL_ADDR   consts.serialise_cal(vals), CAL_LENGTH bytes (the V5.2 block)
  region 2   0x5B200 .. <0x5BF00 (V6: 0x5B1DC .. <0x5BFE4)   cave2.bin (code + rodata), inside the stock erased run 0x5B1CC-0x5BFFF
  cal53      0x5BF00 .. 0x5BF0B (V6: 0x5BFE4 .. 0x5BFEF)    consts.serialise_cal53(vals), CAL53_LENGTH (12) bytes
  guards     0x5B1CC..R2_ORG - 1 and from the end of cal53 to 0x5BFFF stay 0xFF; so does every byte of the code window past cave2.bin
The whole run is inside the start-up SUM-16 range (0xC000-0x5FF7F) and outside both CRC ranges.

A spec without REV33 (V5.2), or with consts.set_rev33(False), is the single-region layout: no region 2, no cal53,
and region 1 must not name region 2.

V6 (consts.REV6, V6_IMPL_SPEC V6-L3) adds region 3 and the cal6 block in the stock erased run 0x5749E-0x57BFF:
  region 3   consts.R3_ORG (0x574B0) .. <0x57BA0   cave3.bin
  cal6       0x57BA0 .. 0x57BE7    consts.serialise_cal6(c6), CAL6_LENGTH (72) bytes
  guards     0x5749E..R3_ORG - 1 and 0x57BE8-0x57BFF stay 0xFF
Region 1's words naming region 3 are the V6 literals (consts.v6_literals()). Under a spec without REV6 a region-1 word
naming the region-3 window is refused (D08 item 10): it would execute erased flash. allow_r3_probe=True lifts that
refusal for tests only (test_cave_regions_r3.py asserts builder, proof and kit code never pass it). A caller that
loads region 3 must place it: check_regions refuses three regions unless called with r3=True.

  load(outdir, C=None)             -> [(org, bytes)]: region 1 (cave.bin), region 2 (cave2.bin) when it exists,
                                      region 3 (cave3.bin) when it exists (V6)
  load_files(r1, r2=None, C=None, r3_path=None) -> the same from explicit paths
  cal_blocks(vals, C=None, for_car=False, cal6=None) -> [(addr, bytes)]: main cal, cal53 when REV33, cal6 when REV6
  check_regions(regions, C=None, syms2=None, strict=False, r3=False) refuses (CaveRegionError) any inconsistency
                                   between region 1's literals and regions 2 and 3
  check_image(img, C=None)         the same for a whole flash image (loaders that run a complete image)
  place(stock, regions, blocks)    -> bytearray: stock + regions + blocks, asserting every target byte was erased
  syms(outdir)                     -> {name: address}: cave.nm plus region-2 symbols (cave2.nm, else cave2.elf), plus
                                      region-3 symbols (cave3.nm) when cave3.bin exists
"""
import hashlib
import json
import os
import struct

R1_ORG = 0x4BB00
R1_WINDOW = (0x4BAB1, 0x50000)        # erased stock run of region 1 (0x4BAB0 is a stock init-data byte)
R2_WINDOW = (0x5B1CC, 0x5C000)        # erased stock run of region 2: stock code ends 0x5B1CB and resumes 0x5C000
# D19: V6 has the enable block (cal53) at 0x5BFE4, the last address that leaves a 16-byte guard before stock code at 0x5C000; V5.3 keeps 0x5BF00.
# V6=1 in the environment decides, as it does in consts.py; layout() refuses a spec that says otherwise.
R2_ORG, R2_END = (0x5B1DC, 0x5BFE4) if os.environ.get("V6", "1") == "1" else (0x5B200, 0x5BF00)     # region 2 code + rodata, [R2_ORG, R2_END)
CAL53_ADDR, CAL53_LENGTH = R2_END, 12
GUARDS = ((0x5B1CC, R2_ORG), (CAL53_ADDR + CAL53_LENGTH, 0x5C000))   # always 0xFF
CRC_RANGES = ((0x0C000, 0x1FFE8),)    # CRC-A/B data and words: region 2 must stay out of them
SUM_RANGE = (0x0C000, 0x5FF80)        # region 2 must lie inside it (the builders re-seal the word at 0x5FF80)
# V5.2 identity of the two literals (consts.R2_LITERALS must agree when it exists)
R2_LITERALS_V53 = {0x4E7F8: ("fw_tick_body", 0x4E560, "fw_tick_body_v53"),
                   0x4E554: ("frame_slow", 0x4E29C, "frame_slow_v53"),
                   0x4DA18: ("stage_ff", 0x4D61C, "stage_ff_v53"),       # rc4: the third (items F, V)
                   0x4DA20: ("iabs", 0x4BBFC, "iabs_5a"),                # rc4 build_i: the fourth (item 5a)
                   # rc4 build_i: S2's 13 (mul_shr16, interp, interp_floor to their region-2 copies)
                   **{a: ("mul_shr16", 0x4BBE0, "mul_shr16_v53") for a in (0x4D304, 0x4D3A4, 0x4D5AC, 0x4D6C4, 0x4DA10, 0x4DE60)},
                   **{a: ("interp", 0x4D298, "interp_v53") for a in (0x4D6C0, 0x4DA14)},
                   **{a: ("interp_floor", 0x4D308, "interp_floor_v53") for a in (0x4D3B4, 0x4D3D4, 0x4D6D0, 0x4DB28, 0x4E138)}}

# V6 (V6-L3): region 3 and cal6, inside the stock erased run 0x5749E-0x57BFF (outside every CRC range, inside SUM_RANGE)
R3_WINDOW = (0x5749E, 0x57C00)        # erased stock run of region 3
R3_ORGS = (0x574B0,)                   # V6-L3 (D10); D16 7.1 and D19 moved cal6 up
# region 4: the end of stock's erased run in block 0x40000; its first 16 bytes stay erased
R4_WINDOW, R4_ORG, R4_END = (0x479E0, 0x48000), 0x479F0, 0x48000
R3_END = 0x57BA0                      # region 3 code + rodata, [R3_ORG, R3_END)
CAL6_ADDR, CAL6_LENGTH = 0x57BA0, 72
# V6-L1: the V6 literals (consts.V6_LITERALS_BASE / _7 / _8; consts.v6_literals() must be a subset holding the base)
V6_LITERALS_BASE = {0x4E110: ("d_limit", 0x4D440, "d_limit_v6"),
                    0x4D0F4: ("g_ok", 0x4CF80, "g_ok_v6"),
                    0x4D21C: ("slew_ok", 0x4D178, "slew_ok_v6"),
                    0x4DA1C: ("taper", 0x4D5C0, "taper_v6"),
                    # V6-C9 (D10): stage_output's mul_shr14 literal to region 3's mul_shr14_env, an added word (22)
                    0x4DE68: ("mul_shr14", 0x4BBD4, "mul_shr14_env"),
                    # V6-C11 (D19): track_check's udiv24, inlined in steer
                    0x4E14C: ("udiv24", 0x4BC0C, "udiv24_v6")}
V6_LITERALS_BASE[0x4E7FC] = ("write_permit", 0x4BF4A, "write_permit_v6")     # V6-C12 (image 5), in region 2
V6_LITERALS_BASE[0x4E120] = ("stage_authority", 0x4DB7C, "sec_check")           # V6-C14, in region 4
V6_DROPPED = frozenset({0x4DA18, 0x4DA20})            # image 5: V5.3's items F and V are out, the word keeps V5.2's stage_ff
V6_LITERALS = {**V6_LITERALS_BASE,
               0x4E114: ("stage_clamp", 0x4D3E4, "stage_clamp_v6"),        # D05 step 7
               0x4E298: ("tx_checksum", 0x4BC40, "tx_checksum_v6"),        # D05 step 8
               0x4E4B8: ("tx_checksum", 0x4BC40, "tx_checksum_v6")}
# stage_clamp_v6 sits in region 1's erased tail: cave.bin is region 1's 13390 bytes, two erased bytes, stage_clamp_v6; at least 16 erased bytes stay before the main calibration
R1_CODE_LEN, R1T_ORG, R1T_END = 13390, 0x4EF50, 0x4EFFC
V6_IN_R1T = frozenset({0x4E114})
R4_SECTION = ".text4"                 # region 4's one section; compiled and linked with region 2 (cave2.elf), placed apart
# what V6's own functions read or write of stock's beside the lists of V5.3 (main entry only): address -> (bytes, the functions that may); the builder and review/addresses.py hold them
V6_STOCK_READS = {0xFFF85066: (2, None), 0xFFF850C0: (2, None), 0xFFF84A7E: (2, None), 0x56674: (2, ("camera_v6",)), 0xFFF81048: (2, None)}
V6_STOCK_WRITES = {0xFFF81048: (2, ("hit_v6",)), 0xFFF85066: (2, ("write_permit_v6", "camera_v6")), 0xFFF850C0: (2, ("write_permit_v6",))}      # stock's fault word; the two cells the dead-memory check writes and puts back, and stock's request while the camera steers itself
V6_SR = ("hit_v6", 2)                 # the one function that sets SR (interrupts off around one read and write of stock's word), and how often
V6_IN_R4 = frozenset({0x4E110, 0x4E120})
V6_IN_R2 = frozenset({0x4E7FC})                # V6 literals whose function sits in region 2


def guards3(r3_org):
  """The region-3 guard bands (always 0xFF) for a region 3 at r3_org."""
  return ((R3_WINDOW[0], r3_org), (CAL6_ADDR + CAL6_LENGTH, R3_WINDOW[1]))


class CaveRegionError(Exception):
  pass


def _need(cond, msg):
  if not cond:
    raise CaveRegionError(msg)


def _C(C):
  if C is None:
    import consts as C  # noqa: N811  the spec on sys.path (EPS_SPEC_DIR), as every loader imports it
  return C


def rev33(C=None):
  return bool(getattr(_C(C), "REV33", False))


def rev6(C=None):
  return bool(getattr(_C(C), "REV6", False))


def v6_lits(C=None):
  """{address: (old name, old target, new name)} of the V6 literals the spec builds; {} without REV6."""
  C = _C(C)
  if not rev6(C):
    return {}
  lits = C.v6_literals()
  _need(all(V6_LITERALS.get(a) == v for a, v in lits.items()) and set(V6_LITERALS_BASE) <= set(lits),
        f"consts.v6_literals() {lits} is not the base V6 literals plus steps 7 / 8 of cave_regions {V6_LITERALS}")
  return dict(lits)


def r2_lits(C=None):
  """The literals that name region 2: V5.3's 17, less any a V6 spec retargets to region 3 (none since D10; D09's
  option m retargeted 0x4DE60), and the V6 literals whose function is in region 2 (V6_IN_R2)."""
  v6 = v6_lits(C)
  gone = V6_DROPPED if v6 else frozenset()
  return {**{a: v for a, v in R2_LITERALS_V53.items() if a not in v6 and a not in gone}, **{a: v for a, v in v6.items() if a in V6_IN_R2}}


def r3_lits(C=None):
  """The V6 literals that name region 3."""
  return {a: v for a, v in v6_lits(C).items() if a not in V6_IN_R2 | V6_IN_R1T | V6_IN_R4}


def check_tail(r1, strict):
  """V6: region 1's file with its tail. The bytes between code and tail are erased and the tail ends at R1T_END at the latest; strict (the unmutated layout): the word
  0x4E114 names R1T_ORG and no other word names the tail's window."""
  _need(R1T_ORG - R1_ORG < len(r1) <= R1T_END - R1_ORG, f"region 1 with its tail: {len(r1)} bytes, want over {R1T_ORG - R1_ORG} and at most {R1T_END - R1_ORG}")
  _need(r1[R1_CODE_LEN:R1T_ORG - R1_ORG] == b"\xff" * (R1T_ORG - R1_ORG - R1_CODE_LEN) and r1[R1T_ORG - R1_ORG:R1T_ORG - R1_ORG + 2] != b"\xff\xff", "region 1's tail does not start at 0x4EF50 after erased bytes")
  if strict:
    hits = _r2_words(r1, (R1_ORG + R1_CODE_LEN, 0x4F00C))
    _need(hits == [(a, R1T_ORG) for a in sorted(V6_IN_R1T)], f"words naming region 1's tail: {[(hex(a), hex(v)) for a, v in hits]}, want 0x4E114 = 0x4EF50 alone")
    own = [(a, v) for w in (R2_WINDOW, R3_WINDOW) for a, v in _r2_words(r1, w) if a >= R1T_ORG]
    _need(len(own) == 1 and own[0][0] == R1_ORG + len(r1) - 4 and R3_ORGS[0] <= own[0][1] < R3_END, f"words of region 1's tail into regions 2 and 3: {[(hex(a), hex(v)) for a, v in own]}, want its last word alone, the table ENV_K4")


def layout6(C=None):
  """The spec's region-3 names, cross-checked against this module's constants (fail closed); None without REV6."""
  C = _C(C)
  if not rev6(C):
    return None
  org = getattr(C, "R3_ORG", None)
  _need(org in R3_ORGS, f"consts.R3_ORG {org} is not one of {[hex(o) for o in R3_ORGS]}")
  want = {"R3_END": R3_END, "CAL6_ADDR": CAL6_ADDR, "CAL6_LENGTH": CAL6_LENGTH, "R3_GUARD_LO": R3_WINDOW[0],
          "R3_GUARD_HI": R3_WINDOW[1]}
  bad = {k: getattr(C, k, None) for k, v in want.items() if getattr(C, k, None) != v}
  _need(not bad, f"consts region-3 names {bad} differ from cave_regions {want}")
  _need(callable(getattr(C, "serialise_cal6", None)), "consts.serialise_cal6 missing under REV6")
  return {"R3_ORG": org, **want}


def layout(C=None):
  """The spec's region-2 names, cross-checked against this module's constants. Under REV33 every name must exist and
  agree (fail closed); a spec without REV33 is the single-region layout."""
  C = _C(C)
  if not rev33(C):
    return None
  want = {"R2_ORG": R2_ORG, "R2_END": R2_END, "CAL53_ADDR": CAL53_ADDR, "CAL53_LENGTH": CAL53_LENGTH}
  bad = {k: getattr(C, k, None) for k, v in want.items() if getattr(C, k, None) != v}
  _need(not bad, f"consts region-2 names {bad} differ from cave_regions {want}")
  lits = getattr(C, "R2_LITERALS", None)
  want_l = {**{a: v for a, v in R2_LITERALS_V53.items() if not (rev6(C) and a in V6_DROPPED)}, **v6_lits(C)}                  # V6: R2_LITERALS also carries the V6 literals
  _need(lits == want_l, f"consts.R2_LITERALS {lits} differs from cave_regions {want_l}")
  _need(callable(getattr(C, "serialise_cal53", None)), "consts.serialise_cal53 missing under REV33")
  return want


def _sha(b):
  return hashlib.sha256(b).hexdigest()


def load_files(r1_path, r2_path=None, C=None, regions_json=None, strict=False, r3_path=None):
  """Region 1 from r1_path, region 2 from r2_path (None: no region 2), region 3 from r3_path (V6; needs region 2 and a
  REV6 spec, placed at consts.R3_ORG). regions_json (a dict) is checked when given. With region 3 the list has three
  entries and its caller must place region 3 and the cal6 block (cal_blocks)."""
  r1 = open(r1_path, "rb").read()
  _need(0 < len(r1) <= R1_WINDOW[1] - R1_ORG, f"{r1_path}: {len(r1)} bytes does not fit region 1")
  out = [(R1_ORG, r1)]
  if r2_path is not None:
    r2 = open(r2_path, "rb").read()
    _need(0 < len(r2) <= R2_END - R2_ORG, f"{r2_path}: {len(r2)} bytes does not fit 0x{R2_ORG:X}..<0x{R2_END:X}")
    out.append((R2_ORG, r2))
  if r3_path is not None:
    _need(r2_path is not None, f"{r3_path}: region 3 without region 2")
    l6 = layout6(C)
    _need(l6 is not None, f"{r3_path}: region 3 needs a V6 spec (consts.REV6; V6=1 in the environment)")
    r3 = open(r3_path, "rb").read()
    org = l6["R3_ORG"]
    _need(0 < len(r3) <= R3_END - org, f"{r3_path}: {len(r3)} bytes does not fit 0x{org:X}..<0x{R3_END:X}")
    out.append((org, r3))
    r4 = open(os.path.join(os.path.dirname(r3_path), "cave4.bin"), "rb").read()
    _need(0 < len(r4) <= R4_END - R4_ORG, f"region 4: {len(r4)} bytes")
    out.append((R4_ORG, r4))
  if regions_json is not None:
    _check_regions_json(regions_json, out, os.path.basename(r1_path), r2_path and os.path.basename(r2_path),
                        r3_path and os.path.basename(r3_path))
  check_regions(out, C, strict=strict, r3=r3_path is not None)
  return out


def _check_regions_json(doc, regs, r1_name, r2_name, r3_name=None):
  rows = {r.get("name"): r for r in doc.get("regions", [])}
  want = {"r1": (R1_ORG, r1_name, regs[0][1])}
  if len(regs) > 1:
    want["r2"] = (R2_ORG, r2_name, regs[1][1])
  if len(regs) > 2:
    want["r3"] = (regs[2][0], r3_name, regs[2][1])
  if len(regs) > 3:
    want["r4"] = (R4_ORG, "cave4.bin", regs[3][1])
  _need(set(rows) == set(want), f"regions.json names {sorted(rows)}, loaded {sorted(want)}")
  for k, (org, fname, data) in want.items():
    r = rows[k]
    org_j = int(r["org"], 0) if isinstance(r.get("org"), str) else r.get("org")
    _need(org_j == org and r.get("file") == fname and r.get("sha256") == _sha(data),
          f"regions.json {k}: org {org_j}, file {r.get('file')}, sha256 {r.get('sha256')}; loaded {org:#x} {fname} {_sha(data)}")


def load(outdir, C=None, strict=False):
  """[(org, bytes)] of a firmware build directory: cave.bin at 0x4BB00, cave2.bin at 0x5B200 when present, cave3.bin at
  consts.R3_ORG when present (V6). With cave2.bin, regions.json must exist and name every file by sha256."""
  r1 = os.path.join(outdir, "cave.bin")
  r2 = os.path.join(outdir, "cave2.bin")
  r3 = os.path.join(outdir, "cave3.bin")
  rj = os.path.join(outdir, "regions.json")
  if os.path.isfile(r3):
    _need(os.path.isfile(r2) and os.path.isfile(rj), f"{outdir}: cave3.bin without cave2.bin and regions.json")
    return load_files(r1, r2, C, json.load(open(rj)), strict, r3_path=r3)
  if os.path.isfile(r2):
    _need(os.path.isfile(rj), f"{outdir}: cave2.bin without regions.json")
    return load_files(r1, r2, C, json.load(open(rj)), strict)
  return load_files(r1, None, C, json.load(open(rj)) if os.path.isfile(rj) else None, strict)


def _r2_words(r1, window=R2_WINDOW):
  """(address, value) of every aligned word of region 1 whose value lies in the region-2 window (or window)."""
  out = []
  for o in range(0, len(r1) - 3, 4):            # R1_ORG is 4-aligned
    v = struct.unpack_from(">I", r1, o)[0]
    if window[0] <= v < window[1]:
      out.append((R1_ORG + o, v))
  return out


def _check_r3(r1, r3reg, C, syms2, strict):
  """V6: region 1's words naming the region-3 window against the loaded region 3 (None: not loaded)."""
  hits = _r2_words(r1[:R1_CODE_LEN], R3_WINDOW)
  if r3reg is None:
    _need(not hits, "region 1 names region 3 (" + ", ".join(f"{a:#x} = {v:#x}" for a, v in hits)
          + ") but no region 3 was loaded: it would execute erased flash")
    _need(False, "spec is V6 (consts.REV6) but no region 3 was loaded")
  org, r3 = r3reg
  l6 = layout6(C)
  _need(org == l6["R3_ORG"], f"region 3 at {org:#x}, consts.R3_ORG {l6['R3_ORG']:#x}")
  _need(len(r3) <= R3_END - org, "region 3 reaches the cal6 block")
  _need(hits, "region 3 loaded but no word of region 1 names it (region 3 would be dead code)")
  for a, v in hits:
    _need(org <= v < org + len(r3) and v % 2 == 0, f"word {a:#x} = {v:#x} is not inside loaded region 3 code")
    _need(r3[v - org:v - org + 2] != b"\xff\xff", f"word {a:#x} = {v:#x} points at erased bytes in region 3")
  if strict:
    lits = r3_lits(C)
    _need(sorted(a for a, _ in hits) == sorted(lits),
          f"region 1 words naming region 3: {[(hex(a), hex(v)) for a, v in hits]}, want exactly "
          f"{[hex(a) for a in sorted(lits)]}")
    if syms2 is not None:
      for a, v in hits:
        new = lits[a][2]
        got = syms2.get(new, syms2.get("_" + new))
        _need(got == v, f"literal {a:#x} = {v:#x}, region-3 symbol {new} = {got}")


def _check_r4(r1, r4, C, syms2, strict):
  """Every word of region 1 that names region 4's window points at loaded code there; strict: exactly the literals V6_IN_R4."""
  hits = _r2_words(r1, R4_WINDOW)
  _need(r4 is not None, "spec is V6 with region 4, but no region 4 was loaded")
  _need(len(r4) <= R4_END - R4_ORG and hits, f"region 4: {len(r4)} bytes, named by {len(hits)} words of region 1")
  for a, v in hits:
    _need(R4_ORG <= v < R4_ORG + len(r4) and v % 2 == 0 and r4[v - R4_ORG:v - R4_ORG + 2] != b"\xff\xff", f"word {a:#x} = {v:#x} is not inside loaded region 4 code")
  if strict:
    _need(sorted(a for a, _ in hits) == sorted(V6_IN_R4), f"region 1 words naming region 4: {[(hex(a), hex(v)) for a, v in hits]}, want exactly {[hex(a) for a in sorted(V6_IN_R4)]}")
    if syms2 is not None:
      for a, v in hits:
        n = V6_LITERALS[a][2]
        _need(syms2.get(n, syms2.get("_" + n)) == v, f"literal {a:#x} = {v:#x}, region-4 symbol {n}")


def check_regions(regions, C=None, syms2=None, strict=False, r3=False, allow_r3_probe=False):
  """Refuse an inconsistent pair. Without region 2, no aligned word of region 1 may name the region-2 window (the cave
  would call erased flash). With region 2, every such word must point at loaded, non-erased, even region-2 code, there
  must be at least one (else region 2 is dead and region 1 still calls the V5.2 targets), and the spec must be 3.3.
  strict (the image builders): the words are exactly the literals of consts.R2_LITERALS; syms2 ({name: addr}) pins
  each to its named region-2 symbol. Emulators of mutants use strict=False (a mutant may move region 1's pools).
  V6 (consts.REV6): the same for region 3 (third entry, at consts.R3_ORG) and the V6 literals; three regions are refused
  unless the caller says it places region 3 (r3=True), so a two-region placer cannot drop it silently. Without REV6
  three regions are refused, and so is any region-1 word naming the region-3 window unless allow_r3_probe (tests
  only, D08 item 10)."""
  C = _C(C)
  orgs = [o for o, _ in regions]
  _need(orgs in ([R1_ORG], [R1_ORG, R2_ORG]) or (len(orgs) == 4 and orgs[:2] == [R1_ORG, R2_ORG] and orgs[2] in R3_ORGS and orgs[3] == R4_ORG),
        f"regions at {[hex(o) for o in orgs]}, want 0x4BB00 [, 0x5B200 [, R3_ORG]]")
  _need(len(orgs) < 3 or r3, "region 3 loaded but the caller does not place it (check_regions(..., r3=True))")
  _need(len(orgs) < 3 or rev6(C), "region 3 loaded but the spec is not V6 (consts.REV6 false; V6=1 in the environment)")
  r1 = regions[0][1]
  r2 = regions[1][1] if len(regions) > 1 else None
  if rev6(C):
    _check_r3(r1, regions[2] if len(regions) > 2 else None, C, syms2, strict)
    check_tail(r1, strict)
    _check_r4(r1, regions[3][1] if len(regions) > 3 else None, C, syms2, strict)
  else:
    _no_r3_words(r1, allow_r3_probe)
  hits = _r2_words(r1[:R1_CODE_LEN] if rev6(C) else r1)
  if r2 is None:
    _need(not hits, "region 1 names region 2 (" + ", ".join(f"{a:#x} = {v:#x}" for a, v in hits)
          + ") but no region 2 was loaded: it would execute erased flash")
    _need(not rev33(C), "spec is revision 3.3 (consts.REV33) but no region 2 was loaded; use consts.set_rev33(False) "
          "for the V5.2 layout")
    return
  layout(C)
  _need(rev33(C), "region 2 loaded but the spec is not revision 3.3 (consts.REV33 false)")
  _need(len(r2) <= R2_END - R2_ORG, "region 2 reaches the cal53 block")
  _need(hits, "region 2 loaded but no word of region 1 names it (region 1 unpatched: region 2 would be dead code)")
  for a, v in hits:
    _need(R2_ORG <= v < R2_ORG + len(r2) and v % 2 == 0, f"word {a:#x} = {v:#x} is not inside loaded region 2 code")
    o = v - R2_ORG
    _need(r2[o:o + 2] != b"\xff\xff", f"word {a:#x} = {v:#x} points at erased bytes in region 2")
  if strict:
    l2 = r2_lits(C)                                   # V6-C9: under REV6, 0x4DE60 names region 3, not region 2
    _need(sorted(a for a, _ in hits) == sorted(l2),
          f"region 1 words naming region 2: {[(hex(a), hex(v)) for a, v in hits]}, want exactly "
          f"{[hex(a) for a in sorted(l2)]}")
    if syms2 is not None:
      for a, v in hits:
        new = l2[a][2]
        got = syms2.get(new, syms2.get("_" + new))
        _need(got == v, f"literal {a:#x} = {v:#x}, region-2 symbol {new} = {got}")


def _no_r3_words(r1, allow_r3_probe):
  """D08 item 10: under a spec without REV6 no region-1 word may name the region-3 window (allow_r3_probe: tests only)."""
  hits3 = _r2_words(r1, R3_WINDOW)
  _need(not hits3 or allow_r3_probe, "region 1 names the region-3 window (" + ", ".join(f"{a:#x} = {v:#x}" for a, v in hits3)
        + ") under a spec without REV6 (V6=1 in the environment): it would execute erased flash")


def check_image(img, C=None, allow_r3_probe=False):
  """For loaders that run a complete flash image: every aligned word of the cave window [0x4BB00, CAL_ADDR) naming the
  region-2 window must point at even, non-erased bytes of 0x5B200..<0x5BF00, and the guard bands are 0xFF. Returns
  True iff region 1 names region 2 (the image carries a region 2). Region 3 as in check_regions (allow_r3_probe:
  tests only)."""
  # the cave's own window only, [R1_ORG, CAL_ADDR): code and rodata, where the region-1 call literals live. The
  # calibration block from CAL_ADDR on is data (a value there can fall in the region-2 range; V5.2 cal 0x4F0E0)
  r1 = bytes(img[R1_ORG:_C(C).CAL_ADDR])
  hits = _r2_words(r1)
  r2 = bytes(img[R2_ORG:R2_END])
  for a, v in hits:
    _need(R2_ORG <= v < R2_END and v % 2 == 0 and r2[v - R2_ORG:v - R2_ORG + 2] != b"\xff\xff",
          f"image word {a:#x} = {v:#x}: region 2 not loaded there (erased flash)")
  _need(all(b == 0xFF for lo, hi in GUARDS for b in img[lo:hi]), "image: a region-2 guard band is not 0xFF")
  l6 = layout6(C)
  if l6 is not None:                    # V6: the same for region 3 and its guard bands
    org = l6["R3_ORG"]
    r3 = bytes(img[org:R3_END])
    for a, v in _r2_words(r1, R3_WINDOW):
      _need(org <= v < R3_END and v % 2 == 0 and r3[v - org:v - org + 2] != b"\xff\xff",
            f"image word {a:#x} = {v:#x}: region 3 not loaded there (erased flash)")
    _need(all(b == 0xFF for lo, hi in guards3(org) for b in img[lo:hi]), "image: a region-3 guard band is not 0xFF")
    _need(all(b == 0xFF for b in img[R4_WINDOW[0]:R4_ORG]), "image: region 4's guard band is not 0xFF")
    for a, v in _r2_words(r1, R4_WINDOW):
      _need(R4_ORG <= v < R4_END and v % 2 == 0 and bytes(img[v:v + 2]) != b"\xff\xff", f"image word {a:#x} = {v:#x}: region 4 not loaded there (erased flash)")
    _need(all(b == 0xFF for b in img[R1T_END:_C(C).CAL_ADDR]), "image: the 16 bytes before the main calibration are not 0xFF")
  else:
    _no_r3_words(r1, allow_r3_probe)
  return bool(hits)


def cal_blocks(vals, C=None, for_car=False, cal6=None):
  """[(addr, bytes)]: the main calibration block at CAL_ADDR, plus the cal53 block at CAL53_ADDR under REV33, plus the
  cal6 block at CAL6_ADDR under REV6 (consts.serialise_cal6(cal6); None = its default, stock-equal, raise_mask 0)."""
  C = _C(C)
  main = C.serialise_cal(vals, for_car=for_car)
  _need(len(main) == C.CAL_LENGTH, f"serialise_cal gave {len(main)} bytes, CAL_LENGTH {C.CAL_LENGTH}")
  out = [(C.CAL_ADDR, main)]
  if rev33(C):
    layout(C)
    b = C.serialise_cal53(vals)
    _need(len(b) == CAL53_LENGTH, f"serialise_cal53 gave {len(b)} bytes, want {CAL53_LENGTH}")
    out.append((CAL53_ADDR, b))
  if layout6(C) is not None:
    b = C.serialise_cal6(cal6)
    _need(len(b) == CAL6_LENGTH, f"serialise_cal6 gave {len(b)} bytes, want {CAL6_LENGTH}")
    out.append((CAL6_ADDR, b))
  return out


def default_cal53(C=None):
  """The cal53 block of consts.cal_values() (the bare-core harnesses, which carry only a main calibration blob): the
  same block reference_model.AngleRef(cal53=None) uses. None for a single-region spec."""
  C = _C(C)
  if not rev33(C):
    return None
  layout(C)
  # exactly what AngleRef(cal53=None) assumes, so the cave and the spec run on the same block
  b = C.serialise_cal53() if C.v53_on() else bytes(CAL53_LENGTH)
  _need(len(b) == CAL53_LENGTH, f"serialise_cal53 gave {len(b)} bytes")
  return b


def place(stock, regions, blocks):
  """stock + regions + calibration blocks. Every byte written must be 0xFF in stock (erased), region 2 and cal53 must
  stay inside their windows, and the guard bands stay 0xFF. V6: region 3 (at an R3_ORGS origin, < R3_END) and cal6
  the same in their window, whose stock bytes must all be erased when either is written. Returns a bytearray (not
  sealed)."""
  img = bytearray(stock)
  _need(all(b == 0xFF for b in stock[R2_WINDOW[0]:R2_WINDOW[1]]), "stock 0x5B1CC-0x5BFFF is not fully erased")
  spans = []
  r3_org = None
  for org, data in list(regions) + list(blocks):
    lo, hi = org, org + len(data)
    if org == R1_ORG or R1_WINDOW[0] <= org < R1_WINDOW[1]:
      _need(R1_ORG <= lo and hi <= R1_WINDOW[1], f"{lo:#x}..{hi:#x} leaves region 1")
    elif R4_WINDOW[0] <= org < R4_WINDOW[1]:
      _need(all(b == 0xFF for b in stock[R4_WINDOW[0]:R4_WINDOW[1]]), "stock 0x479E0-0x47FFF is not fully erased")
      _need(org == R4_ORG and hi <= R4_END, f"{lo:#x}..{hi:#x} is not region 4")
    elif R3_WINDOW[0] <= org < R3_WINDOW[1]:
      _need(all(b == 0xFF for b in stock[R3_WINDOW[0]:R3_WINDOW[1]]), "stock 0x5749E-0x57BFF is not fully erased")
      _need((org in R3_ORGS and hi <= R3_END) or (org == CAL6_ADDR and len(data) == CAL6_LENGTH),
            f"{lo:#x}..{hi:#x} is not region 3 (<{R3_END:#x}) or cal6")
      if org in R3_ORGS:
        _need(r3_org is None, "two region 3s")
        r3_org = org
    else:
      _need((org == R2_ORG and hi <= R2_END) or (org == CAL53_ADDR and len(data) == CAL53_LENGTH),
            f"{lo:#x}..{hi:#x} is not region 2 (<{R2_END:#x}) or cal53")
    _need(all(b == 0xFF for b in stock[lo:hi]), f"stock {lo:#x}..{hi:#x} is not erased")
    for a, b in spans:
      _need(hi <= a or b <= lo, f"{lo:#x}..{hi:#x} overlaps {a:#x}..{b:#x}")
    spans.append((lo, hi))
    img[lo:hi] = data
  _need(all(b == 0xFF for lo, hi in GUARDS for b in img[lo:hi]), "a region-2 guard band was written")
  if r3_org is not None:
    _need(all(b == 0xFF for lo, hi in guards3(r3_org) for b in img[lo:hi]), "a region-3 guard band was written")
  return img


# ---- V6: the layout one build declares, from its own regions.json ----------------------------------------------
# Every tool that used to assume "region 1 + region 2" takes the regions after region 1 from here, so a V5.3 build
# (rows r1, r2) gives exactly the old constants and a V6 build (r1, r2, r3) is never read as two regions.
def _doc_of(src):
  if src is None or isinstance(src, dict):
    return src
  p = os.path.join(src, "regions.json") if os.path.isdir(src) else src
  return json.load(open(p)) if os.path.isfile(p) else None


def extra_regions(src, C=None):
  """[{name, file, org, length, end, run, guards, cal}] for every region after region 1 that the build declares, in
  regions.json order. src: a regions.json dict, its path, a build directory, or None (no regions.json: none).
    end     exclusive end of the code + rodata window (R2_END / R3_END); regions.json's end_limit must equal it
    run     the erased stock run the region owns (R2_WINDOW / R3_WINDOW); everything in it outside the code and the
            calibration block is guard (0xFF)
    guards  ((lo, hi), ...) inside run
    cal     (name, addr, length): cal53 for r2, cal6 for r3
  V5.3 (r1, r2): one row, equal to the module's region-2 constants. r3 needs a V6 spec (layout6) and its origin must
  be consts.R3_ORG. Any other row set, order or value is refused (CaveRegionError)."""
  doc = _doc_of(src)
  if doc is None:
    return []
  rows = doc.get("regions", [])
  names = [r.get("name") for r in rows]
  _need(names in (["r1"], ["r1", "r2"], ["r1", "r2", "r3", "r4"]), f"regions.json names {names}: want r1 [, r2 [, r3]]")
  org_of = lambda r: int(r["org"], 0) if isinstance(r.get("org"), str) else r.get("org")   # noqa: E731
  _need(org_of(rows[0]) == R1_ORG, f"regions.json r1 at {org_of(rows[0])}, want {R1_ORG:#x}")
  out = []
  for r in rows[1:]:
    org, n, lim = org_of(r), r.get("length"), r.get("end_limit")
    if r["name"] == "r2":
      _need(org == R2_ORG and lim in (None, R2_END), f"regions.json r2 org {org} end_limit {lim}, want {R2_ORG:#x} {R2_END:#x}")
      e = {"name": "r2", "org": R2_ORG, "end": R2_END, "run": R2_WINDOW, "guards": GUARDS,
           "cal": ("cal53", CAL53_ADDR, CAL53_LENGTH)}
    elif r["name"] == "r4":
      _need(org == R4_ORG and lim == R4_END, f"regions.json r4 org {org} end_limit {lim}, want {R4_ORG:#x} {R4_END:#x}")
      e = {"name": "r4", "org": R4_ORG, "end": R4_END, "run": R4_WINDOW, "guards": ((R4_WINDOW[0], R4_ORG),), "cal": None}
    else:
      l6 = layout6(C)
      _need(l6 is not None, "regions.json declares region 3 but the spec is not V6 (consts.REV6; V6=1 in the environment)")
      _need(org == l6["R3_ORG"] and lim == R3_END, f"regions.json r3 org {org} end_limit {lim}, want "
            f"{l6['R3_ORG']:#x} {R3_END:#x} (consts.R3_ORG, R3_END)")
      e = {"name": "r3", "org": org, "end": R3_END, "run": R3_WINDOW, "guards": guards3(org),
           "cal": ("cal6", CAL6_ADDR, CAL6_LENGTH)}
    _need(isinstance(n, int) and 0 < n <= e["end"] - e["org"], f"regions.json {e['name']} length {n} does not fit "
          f"{e['org']:#x}..<{e['end']:#x}")
    e.update(file=r.get("file"), length=n)
    out.append(e)
  return out


def extra_code_windows(src, C=None):
  """[(org, end)] of the code + rodata windows after region 1 (V5.3: [(0x5B200, 0x5BF00)])."""
  return [(e["org"], e["end"]) for e in extra_regions(src, C)]


def extra_runs(src, C=None):
  """[(lo, hi)] of the erased stock runs owned by the regions after region 1 (V5.3: [(0x5B1CC, 0x5C000)])."""
  return [tuple(e["run"]) for e in extra_regions(src, C)]


def extra_cals(src, C=None):
  """[(name, addr, length)] of the calibration blocks of the regions after region 1 (V5.3: [("cal53", 0x5BF00, 12)])."""
  return [e["cal"] for e in extra_regions(src, C) if e["cal"] is not None]


def _nm(path):
  out = {}
  for line in open(path):
    p = line.split()
    if len(p) == 3:
      out[p[2]] = int(p[0], 16)
  return out


def syms(outdir):
  """cave.nm, plus the symbols of region 2 (cave2.nm if present, else the symbol table of cave2.elf) whose address is
  in the region-2 window, plus (cave3.bin present) those of cave3.nm in the region-3 window. A name defined twice at
  different addresses is refused."""
  s = _nm(os.path.join(outdir, "cave.nm"))
  if not os.path.isfile(os.path.join(outdir, "cave2.bin")):
    return s
  p_nm, p_elf = os.path.join(outdir, "cave2.nm"), os.path.join(outdir, "cave2.elf")
  if os.path.isfile(p_nm):
    s2 = _nm(p_nm)
  else:
    import sys
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "builder"))
    import sh2a_scan as S
    s2 = S.read_elf(open(p_elf, "rb").read())["symbols"]
  for k, v in s2.items():
    if R2_WINDOW[0] <= v < R2_WINDOW[1]:
      _need(s.get(k, v) == v, f"symbol {k}: {s.get(k):#x} in cave.nm, {v:#x} in region 2")
      s[k] = v
  if os.path.isfile(os.path.join(outdir, "cave3.bin")):
    for k, v in _nm(os.path.join(outdir, "cave3.nm")).items():
      if R3_WINDOW[0] <= v < R3_WINDOW[1]:
        _need(s.get(k, v) == v, f"symbol {k}: {s.get(k, 0):#x} in cave.nm / region 2, {v:#x} in region 3")
        s[k] = v
  return s
