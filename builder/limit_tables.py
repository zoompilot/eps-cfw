#!/usr/bin/env python3
"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

V6 (V6_IMPL_SPEC V6-B1..B4, decision D01): the builder's ROM-variant rules, as pure functions over byte images.

Two ROM variants of the stock limit table (nine u16 speeds, raw 0.5 km/h, then nine u16 values):
  K  both tables stock; block 0x10000-0x1FFFF byte-identical to stock (CRC-B word included)
  R  the application table 0x5665A-0x5667D and the monitor copy 0x1D11A-0x1D13D both hold consts.ROM_R_AXIS and
     ROM_R_VALS (set G4_1850), byte-equal; CRC-B (0x10000-0x1FFDF, word 0x1FFE4) and SUM-16 (word 0x5FF80)
     re-sealed. In 0x10000-0x1FFFF only 0x1D11A-0x1D13D and the CRC-B word 0x1FFE4-0x1FFE7 differ from stock; nothing in
     0xC000-0xFFFF or the CRC-A word.
The bytes each variant changes beyond consts.STOCK_BYTES_CHANGED are pinned by address in STOCK_CHANGED_BY_VARIANT (R: the
bytes of both copies that differ from stock, and the CRC-B word; K: none); check_717v (7.17) and check_710 compare the
image against it exactly. The part number's letter (builder option --letter, 0x37F17) joins the list only when asked for.
The ruled values themselves (ROM_R, RULED, CLAMP_ROW_RULED) are written here a second time, from the decisions' own files,
not from the spec; a value ruled anew must be changed in both places, and the build refuses until it is.

Each check function returns [(check id, name, "PASS" / "FAIL", detail)], like region_checks.py. Every rule is computed
here from the image bytes with this module's own interpolation and CRC, independent of consts' functions, except
7.20d's ROM line: the firmware's exact Q15 interpolation is consts.rom_line_fw, the one copy of that arithmetic (the
floor form rom_line below reads up to 1 u low on a falling segment and is kept only for comparison). 7.20d is therefore
not an independent check of that arithmetic (its text names the ones that are). The other spec
inputs are the ruled values (consts.ROM_R_VALS, V6_CALS, V6_ROM_EXCEED, MON6, QUAL_SETS), each also compared against
this module's own pins where the decision fixed them. Stdlib only.
"""
import hashlib
import struct

APP_AXIS, APP_VALS, APP_END = 0x5665A, 0x5666C, 0x5667E      # application table [read]
MON_AXIS, MON_VALS, MON_END = 0x1D11A, 0x1D12C, 0x1D13E      # monitor copy, inside CRC-B [read]
N_KNOTS = 9
VAL_BYTES = 2 * N_KNOTS                                       # 18 bytes per value span, 36 for both
AX_BYTES = 2 * N_KNOTS                                        # the axis before it, as long: a table is 36 bytes
CLAMP = 0x8A0                                                  # 2208: lkas_output's final clamp [read]
CRC_A = (0x0C000, 0x10000, 0x1FFE0)
CRC_B = (0x10000, 0x1FFE0, 0x1FFE4)
CRC_RESIDUE = 0xC704DD7B
SUM_AT = 0x5FF80
BLOCK_B = (0x10000, 0x20000)                                  # the 64 KB flash block holding CRC-B data and both words
# D01, with the ruled table's own axis (D24): the only byte ranges variant R may change outside the cave windows
# and the builder's usual sites
R_CHANGED = ((APP_AXIS, APP_END, "ROM table (application)"), (MON_AXIS, MON_END, "ROM table (monitor)"),
             (CRC_B[2], CRC_B[2] + 4, "checksum word crc_b"))
ROM_SITES = ("ROM table (application)", "ROM table (monitor)")
CRC_B_SITE = "checksum word crc_b"                            # V6: the builder's site name of the CRC-B word
TAIL_SITE = "cave tail"                                       # region 1's tail, stage_clamp_v6 (cave_regions.R1T_ORG)
# The letter of the part number KSD5+3210X+?+00 (NUMBER5_readback_design.md section 6): the immediate of `mov #0x43,r0`
# (e0 43) at 0x37F16 in did_F188 [read]. Stock's 'C' unless the builder is told --letter D.
LETTER_AT, LETTER_POS, LETTER_INSN = 0x37F17, 11, bytes.fromhex("e043")
LETTER_STOCK, LETTERS_OWN = "C", ("D",)
LETTER_SITE = "part number letter"
# V6: the stock bytes each ROM
# variant changes beyond consts.STOCK_BYTES_CHANGED, pinned by address and length. This is the list's one definition:
# build_image.py's extra_changed() and 7.17, check_710 below and region_checks (7.5b, 7.17) all take it from changed_runs() /
# changed_set().
#   R  in both copies the same places, given from the table's first byte (0x5665A, 0x1D11A): the axis' low bytes but the
#      last knot's, then the value bytes that are not stock's; and the CRC-B word 0x1FFE4-0x1FFE7 (all four bytes change)
#   K  nothing (as V5.3)
# The SUM-16 word 0x5FF80 changes on every image; it is consts.STOCK_BYTES_CHANGED's own entry, covered by 7.17's older rule.
# Addresses only (no image bytes or shas): a cave or calibration rebuild leaves the list valid. A ruled table that changes
# which bytes differ from stock must change this list; 7.17 refuses until it does and prints the rows to put here (pin_rows
# below; also `python3 -I limit_tables.py --axis A0,..,A8 --rows V0,..,V8`). ROM_R below must follow as well.
# Before: D03's and D09's tables on stock's axis, (0x5666C, 16) / (0x5666C, 14) and the same at 0x1D12C.
R_TABLE_RUNS = ((1, 1), (3, 1), (5, 1), (7, 1), (9, 1), (11, 1), (13, 1), (15, 1), (18, 12), (31, 1))
STOCK_CHANGED_BY_VARIANT = {
  "K": (),
  "R": (*((APP_AXIS + o, n, "ROM table (application)") for o, n in R_TABLE_RUNS),
        *((MON_AXIS + o, n, "ROM table (monitor copy)") for o, n in R_TABLE_RUNS),
        (CRC_B[2], 4, "CRC-32 B word over 0x10000-0x1FFDF, re-sealed")),
}
# builder pins of the decisions (a second source beside consts; a disagreement refuses)
STOCK_AXIS = (20, 40, 60, 80, 100, 120, 160, 200, 240)       # raw 0.5 km/h [read]
STOCK_VALS = (1724, 1724, 1552, 1379, 862, 862, 862, 862, 862)
# The builder's pin of the raised table. How much of the raise stays is the owner's to say: another answer changes these lines,
# RULED and CLAMP_ROW_RULED.
# Which set belongs to which image is one line for each image number (0.3; the number is the spec's, v6_rows.json "image_no").
ROW_SET_OF_IMAGE = {125: "G4_1850", 126: "G4_1850"}
ROW_SET_PINNED = "G4_1850"                                      # the set whose values are pinned below
ROM_R_AXIS = (40, 80, 90, 100, 120, 160, 200, 220, 240)
ROM_R = (1887, 1445, 1238, 1216, 1180, 1087, 917, 862, 862)
# superseded tables on stock's axis, for reference only; no check accepts them
ROM_R_D09 = (2208, 2208, 1900, 1720, 1360, 1300, 1095, 862, 862)    # D09_tables.json "rom_r_vals"
ROM_R_D03 = (2208, 2208, 1900, 1720, 1360, 1300, 1095, 1025, 862)   # D03_tables.json "rom_r_vals"
AXIS6 = (40, 80, 90, 120, 160, 240)                           # the cave's code axis (D24: a knot at 45 km/h), flat below the first
RECIP6 = (1638, 6552, 2184, 1638, 819)                        # 65520 / segment width
SPEED_MAX_RAW = 600
LIM_A_PER_TGT = 16                                            # V6: V6-B5 (h)'s "x 16", D10 section 0 item 6
CAL6_MAGIC = 0x43363043
CAL6_WORDS, CAL6_BYTES = 18, 72                               # D19, D20: pace_k and the runaway count after the 16 of D04
RL6_MIN, STOCK_FLOOR = 5296, 862                              # stock's slew 909 counts/s in rl_q10 units; ceil_floor
V_END, LIM_MAX = 210, max(ROM_R)                              # cal6 word 16: the raw speed where the raise ends (105 km/h), and the table's largest word
TC_OFF, TC_WA, TC_WV = 0x7FFF, (32, 127), (70, 600)           # D19: the runaway count's word (off, or 32..127) and its lowest speed
CAL53_MAGIC = 0x43353343
# What the finished image must hold, by name (7.20p), from the files that ruled it: the limit row, the rate row, the pace
# and the enable word (items J S G K T M, U F V A off), the runaway count and its lowest speed, the mask of the raised assist sets (all ten, owner 2026-12-27; image 125 had set 5 only), the release step. rl6[0] carries the image number on top of the 20 km/h word.
_NEUTRAL6 = {"ceil6": [1724, 1379, 1120, 346, 345, 345], "rl6": [5296] * 6, "tc_wa": TC_OFF, "tc_wv": 80, "stage": 0, "v53_en": 0x07FE}
RULED = {
  "K-S0": dict(_NEUTRAL6, raise_mask=0, rom_variant=0),
  "R-S0": dict(_NEUTRAL6, raise_mask=0x07FE, rom_variant=1),
  "R-S1": {"ceil6": [1850, 1417, 1213, 1156, 1065, 733], "rl6": [8739, 8739, 7946, 5296, 5296, 5296], "v_end": V_END, "lim_max": LIM_MAX, "tc_wa": 48, "tc_wv": 97,
           "stage": 1, "v53_en": 0x00BE, "raise_mask": 0x07FE, "rom_variant": 1},
}
# for each image number the enable bits (cal53 v53_en) whose items are in its code; any other bit is refused (7.20p)
EN_BITS_OF_IMAGE = {125: 0x07FE, 126: 0x07FE}
RULED_ALL = {"ceil_floor": STOCK_FLOOR, "set_mask": 0x07FE, "release step": 8}


def u16(b, a):
  return struct.unpack_from(">H", b, a)[0]


def u32(b, a):
  return struct.unpack_from(">I", b, a)[0]


def s32(x):
  return x - (1 << 32) if x & 0x80000000 else x


def _res(cid, name, ok, fail, good=""):
  return (cid, name, "PASS" if ok else "FAIL", (good() if callable(good) else good) if ok else
          (fail() if callable(fail) else fail))


def rom_bytes(vals):
  if len(vals) != N_KNOTS or not all(isinstance(v, int) and 0 <= v <= 0xFFFF for v in vals):
    raise ValueError(f"ROM table {vals!r}: want {N_KNOTS} u16 values")
  return struct.pack(f">{N_KNOTS}H", *vals)


def table_bytes(axis, vals):
  """The 36 bytes of a table as it stands in the ROM: nine rising speeds, then nine values."""
  if any(b <= a for a, b in zip(axis, axis[1:])):
    raise ValueError(f"ROM table axis {axis!r}: want rising speeds")
  return rom_bytes(axis) + rom_bytes(vals)


def row_set_refusal(C):
  """0.3: the reason why the spec's loaded row set is not the one named for its image number, or None. The set comes from the
  environment (V6_ROW_SET) or from v6_rows.json's default, so a build started without the variable may carry another table."""
  name, no = getattr(C, "V6_ROW_SET", None), getattr(C, "V6_IMAGE_NO", None)
  want = ROW_SET_OF_IMAGE.get(no)
  if want is None:
    return f"no row set is named for image number {no} (limit_tables.ROW_SET_OF_IMAGE has {sorted(ROW_SET_OF_IMAGE)})"
  if name != want:
    return (f"the spec has loaded {name!r}, image number {no} is ruled with {want!r} (set V6_ROW_SET={want}; without it "
            "v6_rows.json's default is taken)")
  if want != ROW_SET_PINNED:
    return f"image number {no} is ruled with {want!r}, but the values pinned in limit_tables are those of {ROW_SET_PINNED!r}"
  return None


def table(img, axis_at, vals_at):
  return (list(struct.unpack_from(f">{N_KNOTS}H", img, axis_at)), list(struct.unpack_from(f">{N_KNOTS}H", img, vals_at)))


# ---- own CRC-32 (poly 0x04C11DB7, MSB first, init all ones), written again here for the residue check -----------------
def _crc32(data, crc=0xFFFFFFFF):
  for b in data:
    crc ^= b << 24
    for _ in range(8):
      crc = ((crc << 1) ^ 0x04C11DB7) & 0xFFFFFFFF if crc & 0x80000000 else (crc << 1) & 0xFFFFFFFF
  return crc


def crc_b_residue(img):
  return _crc32(bytes(img[CRC_B[2]:CRC_B[2] + 4]), _crc32(bytes(img[CRC_B[0]:CRC_B[1]])))


# ---- interpolation, written from the decisions ----------------------------------------------------------------------
def rom_line(axis, vals, v):
  """The floor form of the ROM line at raw speed v (0..600): constant outside the axis, floor-linear between knots.
  Not the firmware's arithmetic (consts.rom_line_fw is, up to 1 u higher on a falling segment); kept for comparison
  (verify/rom_fullscale.py's floor_form_differs_at)."""
  if v < axis[0]:
    return vals[0]
  for i in range(N_KNOTS - 1):
    if v < axis[i + 1]:
      return vals[i] + (vals[i + 1] - vals[i]) * (v - axis[i]) // (axis[i + 1] - axis[i])
  return vals[-1]


def _w32(x):
  return ((x + (1 << 31)) & 0xFFFFFFFF) - (1 << 31)


def interp6(tab, v):
  """interp_floor on AXIS6 / RECIP6 (the cave's expressions, s32 wrap): rising segments from the left knot, falling
  segments from the right knot, the Q16 fraction floored."""
  if v < AXIS6[0]:
    return tab[0]
  if v >= AXIS6[-1]:
    return tab[-1]
  i = max(k for k in range(5) if AXIS6[k] <= v)
  y0, y1 = tab[i], tab[i + 1]
  if v == AXIS6[i]:
    return y0
  if y1 >= y0:
    return _w32(y0 + (_w32(_w32(y1 - y0) * ((v - AXIS6[i]) * RECIP6[i])) >> 16))
  return _w32(y1 + (_w32(_w32(y0 - y1) * ((AXIS6[i + 1] - v) * RECIP6[i])) >> 16))


# ---- cal6, parsed and checked here -------------------------------------------------------------------------------------
RISE_FROM, RISE_TO = 100, 120                                 # raw: the 60 km/h knot may lie above the 50 km/h knot before it


def rom_rises(vals, axis=STOCK_AXIS):
  """D01 as amended by D19 section 4: the knots that lie above their left neighbour and may not. The table may rise between
  the 50 and 60 km/h knots only, "if at every speed it is at or under a non-increasing table that meets D01's other rules": the
  smallest such table has the 60 km/h value at 50 km/h too, so that value must fit under the knot before the 50 km/h one (on stock's axis 40 km/h) and under 0x8A0. The two knots are
  found by their speed: on an axis where they are not neighbours nothing may rise."""
  bad = []
  for k in range(1, N_KNOTS):
    if vals[k] > vals[k - 1] and not ((axis[k - 1], axis[k]) == (RISE_FROM, RISE_TO) and k >= 2 and vals[k] <= min(vals[k - 2], CLAMP)):
      bad.append(k)
  return bad


def line_exact(axis, vals, v):
  """The straight line through the knots at raw speed v, exact (Fraction), flat outside: no firmware arithmetic."""
  from fractions import Fraction
  if v <= axis[0]:
    return Fraction(vals[0])
  for a, b, p, q in zip(axis, axis[1:], vals, vals[1:]):
    if v <= b:
      return p + Fraction((q - p) * (v - a), b - a)
  return Fraction(vals[-1])


# D19 3.2: the constant multiply that replaces track_check's divide holds for this divisor only. Another one still gives the
# right answer but costs the old cycles, so the build must fail: a cycle condition.
TC_DIVISOR = 358


# D19 3.2: MOTOR_W cannot pass 24000 because stock's filter clamps it there; these are the clamp's constants. The divide's proof
# (every argument under 2^24) rests on them.
MW_CLAMP = (0x5000A, bytes.fromhex("756e5dc032985dc0"))


# lkas_fb_term (0x49DFA), the writer of stock's torque slot: product x 0x0400, clamped to +-0x00080000, shifted right by 10, then a
# first-order low-pass (k 0x1C72) that does not overshoot: |slot| <= 512 [read twice, independently, 2026-12-21].
FB_LIMIT = (0x565F0, bytes.fromhex("0400000000080000") + bytes.fromhex("1c72"))
STOCK_SLOT_MAX = 512


def check_fb_limit(st, img):
  """7.20n: the ten bytes 0x565F0-0x565F9 that hold stock's slot limit are stock's, and stock's are the pinned ones."""
  a, want = FB_LIMIT
  s, g = bytes(st[a:a + len(want)]), bytes(img[a:a + len(want)])
  return [_res("7.20n", "N1-S: the constants of stock's slot limit 0x565F0-0x565F9 (|slot| <= 512) are stock's", s == want == g,
               lambda: f"image {g.hex()}, stock {s.hex()}, pinned {want.hex()}", g.hex())]


def check_mw_clamp(st, img):
  """7.20l: 0x5000A-0x50011 in the finished image are stock's bytes, and stock's are the pinned ones."""
  a, want = MW_CLAMP
  s, g = bytes(st[a:a + len(want)]), bytes(img[a:a + len(want)])
  return [_res("7.20l", "D19 3.2: the motor-speed filter's constants 0x5000A-0x50011 (clamp 24000) are stock's", s == want == g,
               lambda: f"image {g.hex()}, stock {s.hex()}, pinned {want.hex()}", g.hex())]


TWIN_SUFFIX = "-NC"                                           # a neutral-counter twin of the release (cal6 counter word 0x7FFF)


def twin_refusal(name, for_car):
  """The reason to refuse a car build of a twin, or None. A twin exists to show what the counter alone changes."""
  return f"{name} is a proof twin ({TWIN_SUFFIX}): never built for a car" if for_car and str(name).endswith(TWIN_SUFFIX) else None


def car_hold_refusal(name, img, cal6_addr, C):
  """The reason why this finished image may not be marked for a car, or None. consts.v6_for_car(name) must say True; a spec without
  it lets no raised image through. "Raised" is read from the image's own cal6 bytes as well as from its name, since v6_for_car
  sees only the name. There is no switch: only the spec's V6_HOLD lifts the hold, and only a written ruling empties it."""
  row = C.V6_CALS.get(name)
  if row is None:
    return f"{name} is not a shipping calibration of the spec (V6_CALS)"
  c6 = cal6_parse(img[cal6_addr:cal6_addr + CAL6_BYTES])
  by_name = list(row["cal6"]["ceil6"]) != list(C.STK6)
  by_bytes = c6["raise_mask"] != 0 and any(max(a, c6["ceil_floor"]) > max(b, C.STK_FLOOR) for a, b in zip(c6["ceil6"], C.STK6))
  ask = getattr(C, "v6_for_car", None)
  if ask is None:
    if by_name or by_bytes:
      return f"{name} is raised and the spec has no v6_for_car: no raised image is for a car"
  elif ask(name, hashlib.sha256(img).hexdigest()) is not True:
    lifted = hashlib.sha256(img).hexdigest() in getattr(C, "V6_HOLD_LIFTED_FOR", ())
    return f"consts.v6_for_car({name}) is not True: {'the hold is lifted, v6_over_ok refuses it' if lifted else getattr(C, 'V6_HOLD', '') or 'no reason given'}"
  if by_bytes and not by_name:
    return f"the image's cal6 is raised (ceil6 {c6['ceil6']}) under the name of a stock-ceiling calibration, {name}"
  return None


def over_fade_refusal(img, cal6_addr, C):
  """D08a 9 on the finished bytes: the reason why the image's torque is over what may be for a car, or None. Its largest commanded ceiling
  and the largest word of its own limit table, both copies, against consts.v6_over_ok with the image's own checksum."""
  top = max(cal6_parse(img[cal6_addr:cal6_addr + CAL6_BYTES])["ceil6"])
  table = max(x for at in (APP_VALS, MON_VALS) for x in struct.unpack_from(f">{VAL_BYTES // 2}h", img, at))
  sha = hashlib.sha256(img).hexdigest()
  return None if C.v6_over_ok(sha, top, table) else f"D08a 9: ceiling {top} u, limit table {table} u, over {C.REL_T0} u and not the one image allowed ({sha[:12]})"


SWID_BYTE, SWID_OURS = 0x37ED7, 0x2B                         # did_F188's separator immediate: stock 0x2D "-", ours 0x2B "+"


def swid_refusal(img):
  """The reason why an image with cave code may not get a car name, or None: openpilot and the flash kit know an angle EPS by the
  version text alone, so our code behind stock's text would look like a stock EPS. Every image of this builder holds the cave."""
  b = img[SWID_BYTE]
  return None if b == SWID_OURS else f"cave code behind another version text: byte {SWID_BYTE:#x} is {b:#04x}, ours is {SWID_OURS:#04x}"


def check_divisor(img, cal_addr, h_lo_field, hands_field):
  """7.20j: h_lo - hands_t_on, from the finished image's main block."""
  a, b = (struct.unpack_from({"s32": ">i", "u16": ">H"}[k], img, cal_addr + o)[0] for o, k, _ in (h_lo_field, hands_field))
  return [_res("7.20j", f"D19 3.2: h_lo - hands_t_on in the finished image is {TC_DIVISOR} (a cycle condition of the divide)",
               a - b == TC_DIVISOR, lambda: f"{a} - {b} = {a - b}", lambda: f"{a} - {b} = {a - b}")]


def cal6_parse(blob):
  w = struct.unpack(f">{CAL6_WORDS}I", bytes(blob[:CAL6_BYTES]))
  return {"magic": w[0], "raise_mask": w[1] >> 16, "raise_mask_c": w[1] & 0xFFFF, "stage": w[2] >> 24,
          "rom_variant": (w[2] >> 16) & 0xFF, "sum_fix": w[2] & 0xFFFF, "ceil_floor": s32(w[3]),
          "ceil6": [s32(x) for x in w[4:10]], "rl6": [s32(x) for x in w[10:16]], "v_end": w[16] >> 16, "lim_max": w[16] & 0xFFFF,
          "tc_wa": w[17] >> 16, "tc_wv": w[17] & 0xFFFF,
          "hsum": sum((x >> 16) + (x & 0xFFFF) for x in w) & 0xFFFF}


def cal6_problems(blob, mon6, qual_sets, limit=CLAMP):
  """Every run-time rule of scrub6 (V6-C5) and the builder's (V6-B4 (e)), from the bytes: [] when the block is valid."""
  if len(blob) != CAL6_BYTES:
    return [f"length {len(blob)}"]
  c = cal6_parse(blob)
  p = []
  if c["magic"] != CAL6_MAGIC:
    p.append(f"magic {c['magic']:#x}")
  if c["raise_mask_c"] != c["raise_mask"] ^ 0xFFFF:
    p.append("raise_mask complement")
  if c["raise_mask"] & ~qual_sets:
    p.append(f"raise_mask {c['raise_mask']:#x} outside QUAL_SETS {qual_sets:#x}")
  if not 0 <= c["stage"] <= 2:
    p.append(f"stage {c['stage']}")
  if c["rom_variant"] not in (0, 1):
    p.append(f"rom_variant {c['rom_variant']}")
  for k, v in [("ceil_floor", c["ceil_floor"])] + [(f"ceil6[{i}]", x) for i, x in enumerate(c["ceil6"])]:
    if not 1 <= v <= limit:
      p.append(f"{k} {v} outside 1..{limit}")
  rl = c["rl6"]
  for i, v in enumerate(rl):
    if not RL6_MIN <= v <= mon6[i]:                         # was 1024..: scrub6's lower bound is stock's slew
      p.append(f"rl6[{i}] {v} outside {RL6_MIN}..MON6 {mon6[i]}")
    if i and v > rl[i - 1]:
      p.append(f"rl6[{i}] {v} rises above rl6[{i - 1}] {rl[i - 1]}")
  # D19, D20: the two words after the sixteen, and what the spec's validate_cal6 asks beside scrub6
  if c["ceil_floor"] != STOCK_FLOOR:
    p.append(f"ceil_floor {c['ceil_floor']}, want {STOCK_FLOOR} (the code does not read the word)")
  if c["ceil6"][5] > c["ceil6"][4]:
    p.append(f"ceil6[5] {c['ceil6'][5]} rises above ceil6[4] {c['ceil6'][4]}")
  if c["v_end"] != V_END:
    p.append(f"end of the raise {c['v_end']}, want {V_END}")
  if c["lim_max"] != (LIM_MAX if c["rom_variant"] else STOCK_VALS[0]):
    p.append(f"largest word of the table {c['lim_max']}, want {LIM_MAX if c['rom_variant'] else STOCK_VALS[0]}")
  if not (TC_WA[0] <= c["tc_wa"] <= TC_WA[1] or c["tc_wa"] == TC_OFF):
    p.append(f"runaway count {c['tc_wa']}: want {TC_WA[0]}..{TC_WA[1]}, or {TC_OFF:#x} for off")
  if not TC_WV[0] <= c["tc_wv"] <= TC_WV[1]:
    p.append(f"runaway count's lowest speed {c['tc_wv']} outside {TC_WV[0]}..{TC_WV[1]}")
  if c["raise_mask"] == 0 and c["tc_wa"] != TC_OFF:
    p.append("not raised, but the runaway count is not neutral")
  if c["stage"] and c["raise_mask"] and rl[0] <= rl[1]:
    p.append("raised without an image number (rl6[0] over rl6[1])")
  if c["hsum"] != 0:
    p.append(f"halfword sum {c['hsum']:#06x}, want 0")
  return p


# ---- 7.10 per variant ---------------------------------------------------------------------------------------------------
def changed(st, img, lo, hi):
  return [i for i in range(lo, hi) if img[i] != st[i]]


def check_710(st, img, variant):
  """7.10 (V6-B3). K: both CRC words unchanged and the whole block 0x10000-0x1FFFF byte-identical to stock. R: the
  CRC-A word unchanged, no changed byte in 0xC000-0xFFFF, the changed bytes of 0x10000-0x1FFFF exactly D01's (inside
  the monitor's table and the CRC-B word, the table's not empty), and CRC-B over 0x10000-0x1FFDF with the stored word
  leaves the residue 0xC704DD7B (computed here)."""
  a_same = img[CRC_A[2]:CRC_A[2] + 4] == st[CRC_A[2]:CRC_A[2] + 4]
  ca = changed(st, img, CRC_A[0], CRC_A[1])
  cb = changed(st, img, *BLOCK_B)
  res = crc_b_residue(img)
  if variant == "K":
    return [_res("7.10", "variant K: both CRC words unchanged and flash block 0x10000-0x1FFFF byte-identical to stock "
                 "(no changed byte in 0xC000-0x1FFFF)", a_same and not ca and not cb,
                 lambda: f"CRC-A word same {a_same}; changed in 0xC000-0xFFFF {len(ca)}, in 0x10000-0x1FFFF "
                 f"{[hex(i) for i in cb[:8]]}", "0 changed bytes in 0xC000-0x1FFFF")]
  allowed = set(range(MON_AXIS, MON_END)) | set(range(CRC_B[2], CRC_B[2] + 4))
  outside = [i for i in cb if i not in allowed]
  span_changed = [i for i in cb if MON_AXIS <= i < MON_END]
  # V6: and the changed bytes of the block are exactly the pinned list's bytes there (byte for byte)
  pin_b = {i for i in changed_set("R") if BLOCK_B[0] <= i < BLOCK_B[1]}
  left, unlisted = sorted(pin_b - set(cb)), sorted(set(cb) - pin_b)
  ok = a_same and not ca and not outside and span_changed and res == CRC_RESIDUE and not left and not unlisted
  return [_res("7.10", "variant R (D01): CRC-A word unchanged; no changed byte in 0xC000-0xFFFF; the changed bytes of "
               "0x10000-0x1FFFF lie only in the monitor's table 0x1D11A-0x1D13D and the CRC-B word 0x1FFE4; CRC-B over "
               "0x10000-0x1FFDF with the new word leaves residue 0xC704DD7B"
               "; they are exactly the pinned list's bytes in the block (limit_tables.STOCK_CHANGED_BY_VARIANT)", ok,  # V6
               lambda: f"CRC-A word same {a_same}; changed in 0xC000-0xFFFF {[hex(i) for i in ca[:6]]}; outside D01's "
               f"ranges {[hex(i) for i in outside[:8]]}; monitor span changed bytes {len(span_changed)}; residue {res:#010x}"
               f"; pinned but left stock {[hex(i) for i in left[:8]]}; changed but not pinned {[hex(i) for i in unlisted[:8]]}",
               lambda: f"{len(span_changed)} monitor bytes, CRC-B word {u32(st, CRC_B[2]):#010x} -> "
               f"{u32(img, CRC_B[2]):#010x}, residue {res:#010x}; {len(cb)} changed bytes = the {len(pin_b)} pinned")]


# ---- V6: the pinned per-variant list and 7.17 against it -------------------------------------------------
def changed_runs(variant, letter=LETTER_STOCK):
  """[(addr, n)] of the stock bytes the image changes beyond consts.STOCK_BYTES_CHANGED: the variant's
  (STOCK_CHANGED_BY_VARIANT) and, for a letter of its own, the part number's byte; [] for None (V5.3 and older builds). An
  unknown variant or letter raises."""
  if variant is None:
    return []
  if variant not in STOCK_CHANGED_BY_VARIANT:
    raise ValueError(f"ROM variant {variant!r}: want one of {sorted(STOCK_CHANGED_BY_VARIANT)}")
  if letter != LETTER_STOCK and letter not in LETTERS_OWN:
    raise ValueError(f"part number letter {letter!r}: want one of {(LETTER_STOCK, *LETTERS_OWN)}")
  return [(a, n) for a, n, _ in STOCK_CHANGED_BY_VARIANT[variant]] + ([(LETTER_AT, 1)] if letter != LETTER_STOCK else [])


def changed_set(variant, letter=LETTER_STOCK):
  return {a + k for a, n in changed_runs(variant, letter) for k in range(n)}


def derived_rom_set(axis, rom_vals, stock_axis, stock_vals):
  """The builder's derivation from the ruled values: the bytes of both tables that writing axis and rom_vals over stock's
  changes (the builder writes the whole 36-byte table; only these differ from stock)."""
  rb, sb = table_bytes(tuple(axis), tuple(rom_vals)), table_bytes(tuple(stock_axis), tuple(stock_vals))
  return {base + k for base in (APP_AXIS, MON_AXIS) for k in range(AX_BYTES + VAL_BYTES) if rb[k] != sb[k]}


def pin_rows(st, axis, rom_vals):
  """V6: the [(addr, n)] STOCK_CHANGED_BY_VARIANT["R"] must hold for a ruled table: the bytes that differ from the
  stock image's own in both copies, and the bytes of the CRC-B word that differ from stock once the monitor's copy
  holds the table (computed with this module's CRC). From st, the axis and the values only: no pin, no finished image."""
  rb = table_bytes(tuple(axis), tuple(rom_vals))
  block = bytearray(st[CRC_B[0]:CRC_B[1]])
  block[MON_AXIS - CRC_B[0]:MON_END - CRC_B[0]] = rb
  new = [(APP_AXIS, rb), (MON_AXIS, rb), (CRC_B[2], struct.pack(">I", _crc32(bytes(block)) ^ 0xFFFFFFFF))]
  rows = []
  for base, bs in new:
    run = None
    for k, x in enumerate(bs):
      if x == st[base + k]:
        run = None
      elif run is None:
        run = [base + k, 1]
        rows.append(run)
      else:
        run[1] += 1
  return [tuple(r) for r in rows]


def consts_changed_set(C):
  """The bytes consts.STOCK_BYTES_CHANGED names (stated length; 4 for an entry without a stock value, as
  region_checks.stock_changed_bytes)."""
  return {a + k for a, v, _ in C.STOCK_BYTES_CHANGED for k in range(len(v) if v is not None else 4)}


def check_717v(st, img, variant, windows, C, sites=None, letter=LETTER_STOCK):
  """7.17 per variant (V6-B2, proof 8.1): outside the cave windows, the changed bytes not named by
  consts.STOCK_BYTES_CHANGED are exactly the variant's pinned bytes (each pinned byte changed, no other byte changed),
  and the derivations agree with the pin: the builder's ROM-table and CRC-B sites changed exactly the pinned bytes
  (sites None, image mode: not compared) and, for R, writing consts.ROM_R_AXIS / ROM_R_VALS over consts.STOCK_LIM_AXIS /
  STOCK_LIM_VALS changes exactly the pinned table bytes. windows: [(lo, hi)] cave windows (region_checks.cave_windows).
  letter: the part number's, whose byte is one more pinned byte when it is not stock's, and must hold that letter."""
  pin_l = changed_set(variant, letter) - changed_set(variant)
  pin = changed_set(variant) | pin_l
  cb = consts_changed_set(C)
  inw = lambda a: any(lo <= a < hi for lo, hi in windows)   # noqa: E731
  changed_out = {i for i in range(len(st)) if img[i] != st[i] and not inw(i)}
  rest = changed_out - cb
  left, unlisted = sorted(pin - changed_out), sorted(rest - pin)
  probs = []
  if pin & cb or any(inw(i) for i in pin):
    probs.append("the pinned list overlaps consts.STOCK_BYTES_CHANGED or a cave window")
  if left:
    probs.append(f"pinned but left stock {[hex(i) for i in left[:8]]}")
  if unlisted:
    probs.append(f"changed outside the list {[hex(i) for i in unlisted[:8]]}")
  if sites is not None:
    s_set = {a + k for nm, a, n, o, nw in sites if nm in ROM_SITES or nm in (CRC_B_SITE, LETTER_SITE) for k in range(n) if o[k] != nw[k]}
    if s_set != pin:
      probs.append(f"builder sites changed {len(s_set)} bytes, pin {len(pin)}: sites only "
                   f"{[hex(i) for i in sorted(s_set - pin)[:6]]}, pin only {[hex(i) for i in sorted(pin - s_set)[:6]]}")
  if img[LETTER_AT] != ord(letter):
    probs.append(f"the part number's letter {LETTER_AT:#x} is {img[LETTER_AT]:#04x}, want '{letter}' {ord(letter):#04x}")
  pin_v = pin - pin_l
  vals = {i for i in pin_v if APP_AXIS <= i < APP_END or MON_AXIS <= i < MON_END}
  if not pin_v <= {i for lo, hi, _ in R_CHANGED for i in range(lo, hi)} or pin_v - vals - set(range(CRC_B[2], CRC_B[2] + 4)):
    probs.append("the pinned list leaves D01's ranges (R_CHANGED)")
  if variant == "R":
    d = derived_rom_set(C.ROM_R_AXIS, C.ROM_R_VALS, C.STOCK_LIM_AXIS, C.STOCK_LIM_VALS)
    if d != vals:
      probs.append(f"consts.ROM_R_VALS over STOCK_LIM_VALS changes {[hex(i) for i in sorted(d ^ vals)[:6]]} unlike the pin")
    if derived_rom_set(ROM_R_AXIS, ROM_R, STOCK_AXIS, STOCK_VALS) != vals:
      probs.append("the builder's pin ROM_R_AXIS / ROM_R over STOCK_AXIS / STOCK_VALS disagrees with the pinned list")
    rows = pin_rows(st, C.ROM_R_AXIS, C.ROM_R_VALS)       # V6: the CRC-B word's bytes too, and the rows to pin
    if {a + k for a, n in rows for k in range(n)} != pin_v:
      probs.append("consts.ROM_R_VALS needs the pinned rows " + ", ".join(f"({a:#x}, {n})" for a, n in rows))
  return [_res("7.17", f"V6 variant {variant}: outside the cave windows the changed bytes beyond "
               "consts.STOCK_BYTES_CHANGED are exactly the pinned list (limit_tables.STOCK_CHANGED_BY_VARIANT: "
               + ("; ".join(f"{a:#x}+{n}" for a, n in changed_runs(variant, letter)) or "none") + "), and the builder's ROM / "
               "CRC-B sites and consts.ROM_R_VALS give the same set", not probs, lambda: "; ".join(probs),
               lambda: f"{len(rest)} bytes beyond consts' list, all {len(pin)} pinned"
               + (f"; sites {len(pin)} bytes" if sites is not None else ""))]


# ---- V6-B4 ----------------------------------------------------------------------------------------------------------------
def check_b4(st, img, variant, name, cal6_blob, d_max, C):
  """V6-B4 (a)-(e) for R, its K counterpart, on the output image. cal6_blob: the block as written (read back
  from the image by the caller). d_max: the main calibration's d_max as parsed from the image."""
  out = []
  sa, sv = table(st, APP_AXIS, APP_VALS)
  ma, mv = table(st, MON_AXIS, MON_VALS)
  ia, iv = table(img, APP_AXIS, APP_VALS)
  ja, jv = table(img, MON_AXIS, MON_VALS)
  stock_ok = (sa == list(STOCK_AXIS) == ma and sv == list(STOCK_VALS) == mv and tuple(C.STOCK_LIM_AXIS) == STOCK_AXIS
              and tuple(C.STOCK_LIM_VALS) == STOCK_VALS)
  want_ax = list(STOCK_AXIS) if variant == "K" else list(ROM_R_AXIS)
  axes = ia == ja == want_ax and (variant == "K" or tuple(C.ROM_R_AXIS) == ROM_R_AXIS)
  c6 = cal6_parse(cal6_blob)
  probs6 = cal6_problems(cal6_blob, tuple(C.MON6), C.QUAL_SETS)
  row = C.V6_CALS.get(name)
  if variant == "K":
    ok = (stock_ok and axes and iv == sv and jv == mv and c6["raise_mask"] == 0 and c6["rom_variant"] == 0
          and d_max <= STOCK_VALS[0] and not probs6 and row is not None and row["rom_variant"] == 0)
    out.append(_res("7.20", "V6-B4 variant K: both ROM tables stock (axes and values), cal6 raise_mask 0 and rom_variant 0, "
                    "d_max <= 1724, every cal6 rule", ok,
                    lambda: f"stock tables as pinned {stock_ok}, axes {axes}, app {iv}, monitor {jv}, raise_mask "
                    f"{c6['raise_mask']:#x}, rom_variant {c6['rom_variant']}, d_max {d_max}, cal6 {probs6}",
                    lambda: f"tables stock {iv}; raise_mask 0, rom_variant 0, d_max {d_max}"))
    return out
  # (a) the two copies byte-equal, on the ruled axis
  a_ok = bytes(img[APP_AXIS:APP_END]) == bytes(img[MON_AXIS:MON_END]) and axes and stock_ok
  out.append(_res("7.20a", "V6-B4 (a): application table 0x5665A-0x5667D and monitor table 0x1D11A-0x1D13D byte-equal, axis and "
                  "values; both axes are the ruled one (consts.ROM_R_AXIS and the builder's pin)", a_ok,
                  lambda: f"app {ia} {iv}, monitor {ja} {jv}, axes as ruled {axes}, stock tables as pinned {stock_ok}",
                  lambda: f"{bytes(img[APP_AXIS:APP_END]).hex()}"))
  # (b) stock <= the table <= 0x8A0, never rising with speed but on D19's one segment. The two tables have different axes,
  # so stock's is compared at every raw speed 0..600 instead of at each knot, twice: the exact lines, and the firmware's own
  # word (consts.rom_line_fw)
  rises_ax = all(b > a for a, b in zip(ia, ia[1:]))      # the lines below need rising speeds
  high_b = [k for k in range(N_KNOTS) if iv[k] > CLAMP]
  b_bad = [v for v in range(SPEED_MAX_RAW + 1) if line_exact(ia, iv, v) < line_exact(sa, sv, v)
           or C.rom_line_fw(ia, iv, v) < C.rom_line_fw(sa, sv, v)] if rises_ax else ["axis does not rise"]
  rising = rom_rises(iv, ia)
  out.append(_res("7.20b", "V6-B4 (b): at every raw speed 0..600 stock's table <= the image's, each knot <= 0x8A0 (2208), and the table "
                  "never rises with speed, except "
                  "between the 50 and 60 km/h knots under a non-increasing table that meets D01's other rules (D01 as amended by D19)",
                  not b_bad and not high_b and not rising, lambda: f"under stock at raw {_runs(b_bad) if rises_ax else b_bad}, over 2208 at knots "
                  f"{[(k, iv[k]) for k in high_b]}, rising at {rising}", lambda: f"stock {sa} {sv} -> {ia} {iv}"))
  # (c) values equal the ruled table (consts.ROM_R_VALS, and this builder's pin)
  out.append(_res("7.20c", "V6-B4 (c): the written values equal consts.ROM_R_VALS and the builder's own pin (set G2_1850)",
                  iv == list(C.ROM_R_VALS) == list(ROM_R),
                  lambda: f"image {iv}, consts {list(C.ROM_R_VALS)}, pin {list(ROM_R)}", f"{iv}"))
  # (d) the cal row against the ROM line, every raw speed 0..600
  over, worst, high = [], 0, []
  for v in range(SPEED_MAX_RAW + 1) if rises_ax else ():
    row_v = min(d_max, max(interp6(c6["ceil6"], v), c6["ceil_floor"]))
    if row_v > CLAMP:
      high.append(v)
    d = row_v - C.rom_line_fw(ia, iv, v)         # the firmware's exact line (0x36068 / 0x35D14), as the car reads it
    if d > 0:
      over.append(v)
      worst = max(worst, d)
  want_sp, want_b = C.V6_ROM_EXCEED.get(name, (None, None))
  d_ok = rises_ax and not high and want_sp is not None and tuple(over) == tuple(want_sp) and worst == want_b
  runs = _runs(over)
  out.append(_res("7.20d", "V6-B4 (d): for v 0..600 min(d_max, max(interp6(ceil6, v), ceil_floor)) <= 2208, and the speeds "
                  "where it exceeds the ROM line (the firmware's exact Q15 line, consts.rom_line_fw) are exactly the accepted list (consts.V6_ROM_EXCEED)"
                  # V6: said in the check itself, since both sides of the comparison use the one rom_line_fw
                  "; NOT an independent check of the ROM line: consts derives V6_ROM_EXCEED with the same rom_line_fw. The "
                  "independent ones are verify/rom_fullscale.py (emulator sweep of the stock code on the image) and the "
                  "spec test test_rom_line_fw_is_the_firmware_arithmetic", d_ok,  # V6 D09: was D03
                  lambda: f"above 2208 at {_runs(high)}; above the ROM at {runs} (worst {worst} u), accepted "
                  f"{_runs(list(want_sp or ()))} (worst {want_b})",
                  lambda: f"ROM binds at raw {runs or 'no speed'}" + (f", by at most {worst} u" if over else "")))
  # (e) every cal6 rule, the sum, rom_variant 1
  e_ok = not probs6 and c6["rom_variant"] == 1 and row is not None and row["rom_variant"] == 1
  out.append(_res("7.20e", "V6-B4 (e): the cal6 block as written passes every rule (magic, mask pair inside QUAL_SETS, "
                  "stage, ceilings 1..2208, floor, rl6 5296..MON6 and non-increasing, pace, runaway count, image number, halfword sum 0) "
                  "and rom_variant == 1",
                  e_ok, lambda: f"{probs6}; rom_variant {c6['rom_variant']}",
                  lambda: f"raise_mask {c6['raise_mask']:#x}, stage {c6['stage']}, ceil6 {c6['ceil6']}, rl6 {c6['rl6']}"))
  return out


# ---- V6-B5 (h) on the finished image (V6; D10 section 0 item 6) ------------------------------------------------------
def check_b5h(img, cal_addr, clamp_field, cap_field, C):
  """V6-B5 (h): lim(v) = min(clamp_row[v] x 16, cap_a) >= 1 at every raw speed 0..600, so theta_a = 0 is never in the
  envelope's zone and mul_shr14_env's sign-bit test equals V5.3's outward test. clamp_row and cap_a are read from the
  bytes of the finished image and the rule is evaluated here; consts.clamp_floor_ok (which consts.v6_asserts runs on the
  calibration dict) is not used. Of the spec only the two fields' places in the block come in: clamp_field, cap_field =
  consts.CAL_OFFSETS entries (offset, kind, n), and A_PER_TGT as a cross-check of this module's 16.
  Applied to every V6 image: D10 asks it of any image whose mask qualifies a set, and the envelope is set up on every
  qualified set whatever the cal6 raise_mask, so a K or S0 image is not exempt."""
  size = {"u8": (">B", 1), "u16": (">H", 2), "s16": (">h", 2), "u32": (">I", 4), "s32": (">i", 4)}
  (ro, rk, rn), (co, ck, cn) = clamp_field, cap_field
  probs = []
  if rn != SPEED_MAX_RAW + 1 or cn != 1 or C.A_PER_TGT != LIM_A_PER_TGT:
    probs.append(f"clamp_row has {rn} entries (want {SPEED_MAX_RAW + 1}), cap_a {cn}, consts.A_PER_TGT {C.A_PER_TGT} "
                 f"(want {LIM_A_PER_TGT})")
  row = [struct.unpack_from(size[rk][0], img, cal_addr + ro + v * size[rk][1])[0] for v in range(rn)]
  cap = struct.unpack_from(size[ck][0], img, cal_addr + co)[0]
  lim = [min(x * LIM_A_PER_TGT, cap) for x in row]
  bad = [v for v, x in enumerate(lim) if x < 1]
  if bad:
    probs.append(f"lim(v) < 1 at raw speed {_runs(bad)} (lowest {min(lim)}; cap_a {cap})")
  return [_res("7.20h", "V6-B5 (h) (D10), read from the finished image's bytes: min(clamp_row[v] x 16, cap_a) >= 1 at every "
               "raw speed 0..600 (theta_a = 0 is never in the envelope zone)", not probs, lambda: "; ".join(probs),
               lambda: f"lowest lim {min(lim)} counts at raw {lim.index(min(lim))}; cap_a {cap}")]


# ---- the angle clamp row (D22, 2026-12-21) ----------------------------------------------------------------------------
# builder/clamp_row_d22.json: "old" = V5.2's 601 words, which every image carries; "new" = a lowered row that was tried and dropped
# (no check accepts it).
CLAMP_ROW_SHA = "a42020c608a66b4cc1db8541bd4db69df667d2b44bb92aa1b8d7980b71441330"
CLAMP_ROW_RULED = None      # no row of V6's own: the raised image too has V5.2's (0x4F1E4 of 64d140e7)
CLAMP_ROW_OF = {"K-S0": "old", "R-S0": "old"}
CLAMP_ROW_RELEASE = "old"                                      # every other image


def clamp_rows():
  import hashlib
  import json
  import os
  b = open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "clamp_row_d22.json"), "rb").read()
  if hashlib.sha256(b).hexdigest() != CLAMP_ROW_SHA:
    raise ValueError("clamp_row_d22.json is not D22's file")
  d = json.loads(b)
  if any(len(d[k]) != SPEED_MAX_RAW + 1 for k in ("old", "new")) or d["old"] == d["new"]:
    raise ValueError("clamp_row_d22.json: want two different rows of 601 words")
  return {k: list(d[k]) for k in ("old", "new")}


def clamp_row_name(row):
  """Which pinned clamp row the 601 words are: "old" (V5.3's), "ruled" (d22z2), "superseded" (D22's first), or None."""
  import hashlib
  if len(row) != SPEED_MAX_RAW + 1 or not all(0 <= x <= 0xFFFF for x in row):
    return None
  if hashlib.sha256(struct.pack(f">{len(row)}H", *row)).hexdigest() == CLAMP_ROW_RULED:
    return "ruled"
  return next((n for n, r in zip(("old", "superseded"), clamp_rows().values()) if list(row) == r), None)


# ---- the whole main block against V5.3's (for D22's row and D20's gains) -----------------------------
# builder/main_v53.json holds every word of V5.3's main block, read from its image 6b758940. An image may differ from it only in
# the words listed for it, each with its exact value; every other word is V5.3's. The fixtures are neutral but for the stock
# ceiling words. The release differs in the clamp row alone (CLAMP_ROW_RELEASE): form A's gain words are V5.2's (gains_form_a.json
# 38524369afff89e0), and V5.3's block has them.
MAIN_V53_SHA = "dfe5a35d1c125b483f42c58091664c07ac7787301cbe1de77f56c2e158d68fab"
_STOCK_CEIL = {"d_max": 1724, "auth_d": [1724] * 6}
MAIN_DIFF_OF = {"K-S0": _STOCK_CEIL, "R-S0": _STOCK_CEIL}
MAIN_DIFF_RELEASE = {}                                         # R-S1: no word but the clamp row's


def check_main_diff(img, name, cal_addr, fields):
  """7.20k: the finished image's main block word by word against V5.3's. name None: the words that differ are only reported,
  and must be ones some image may change. cal_id and sum_fix follow the bytes (5.6, 5.14 check them)."""
  import hashlib
  import json
  import os
  b = open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "main_v53.json"), "rb").read()
  if hashlib.sha256(b).hexdigest() != MAIN_V53_SHA:
    raise ValueError("main_v53.json is not the pinned file")
  v53 = json.loads(b)["words"]
  got = {}
  for k, (o, t, n) in fields.items():
    v = struct.unpack_from(f">{n}" + {"u16": "H", "s32": "i"}[t], img, cal_addr + o)
    got[k] = list(v) if n > 1 else v[0]
  if set(got) != set(v53):
    return [_res("7.20k", "main block against V5.3's", False, f"other words than V5.3's block: {sorted(set(got) ^ set(v53))}")]
  diff = {k: got[k] for k in got if got[k] != v53[k] and k not in ("cal_id", "sum_fix")}
  want = dict(MAIN_DIFF_OF.get(name, MAIN_DIFF_RELEASE))
  if CLAMP_ROW_OF.get(name, CLAMP_ROW_RELEASE) == "ruled":
    # pinned by its hash: the image's own words when they are the ruled row, else none at all (which refuses)
    want["clamp_row"] = got["clamp_row"] if clamp_row_name(got["clamp_row"]) == "ruled" else []
  if name is None:
    bad = sorted(set(diff) - set(want) - set(_STOCK_CEIL))
  else:
    bad = sorted(k for k in set(diff) | set(want) if got[k] != want.get(k, v53[k]))
  short = lambda k: f"{k} {got[k] if not isinstance(got[k], list) or len(got[k]) < 10 else str(len(got[k])) + ' words'}"      # noqa: E731
  return [_res("7.20k", "every word of the finished image's main block is V5.3's (builder/main_v53.json), except the words named for "
               "this image, which hold their pinned values", not bad, lambda: "not as pinned: " + ", ".join(short(k) for k in bad),
               lambda: "differs in " + (", ".join(short(k) for k in sorted(diff)) or "no word"))]


def check_clamp_row(img, name, cal_addr, clamp_field):
  """7.20i (D22 section 9): all 601 words of clamp_row in the finished image equal the row pinned for this image. name None
  (region_checks' command line does not know it): V5.3's row or the ruled one, whole; the detail says which."""
  off, kind, n = clamp_field
  got = list(struct.unpack_from(f">{n}H", img, cal_addr + off)) if kind == "u16" and n == SPEED_MAX_RAW + 1 else []
  want = None if name is None else CLAMP_ROW_OF.get(name, CLAMP_ROW_RELEASE)
  hit = clamp_row_name(got)
  old = clamp_rows()["old"]
  bad = [v for v in range(len(got)) if got[v] != old[v]]
  label = {"old": "V5.3's row", "ruled": "the ruled row d22z2 (sha256 of its 601 words)", "superseded": "D22's first row, superseded"}
  return [_res("7.20i", "D22: the 601 words of clamp_row in the finished image equal " + (
               label[want] if want else "V5.3's row or the ruled row d22z2 (no image name given)"),
               hit == want if want else hit in ("old", "ruled"),
               lambda: f"{len(got)} words are {label.get(hit, 'no pinned row')}; {len(bad)} differ from V5.3's row, at raw speed {_runs(bad) or 'none'}"[:400],
               lambda: label[hit] + (f"; {len(bad)} words under V5.3's, at raw speed {_runs(bad)}" if hit == "ruled" else ""))]


def check_ruled(img, name, cal_addr, release_field, cal53_addr, cal6_addr, image_no):
  """7.20p: the ruled values, read from the finished image's bytes and compared with this module's own copy of the rulings
  (RULED, RULED_ALL): limit row, floor, rate row, pace, runaway count, mask, stage and ROM variant in cal6; enable word and set
  mask in cal53 (with their complements); the release step in the main block. The image number (rl6[0] over the ruled word) is
  image_no on a raised image, 0 on the others."""
  want = RULED.get(name)
  if want is None:
    return [_res("7.20p", "the ruled values in the finished image", False, f"{name!r}: no ruled values pinned (RULED has {sorted(RULED)})")]
  want = {**want, **RULED_ALL}
  c = cal6_parse(img[cal6_addr:cal6_addr + CAL6_BYTES])
  m, en, mask, en_c, mask_c = struct.unpack_from(">IHHHH", img, cal53_addr)
  o, kind, _ = release_field
  got = {k: c[k] for k in ("ceil6", "ceil_floor", "rl6", "tc_wa", "tc_wv", "raise_mask", "stage", "rom_variant") + (("v_end", "lim_max") if "v_end" in want else ())}
  number = got["rl6"][0] - want["rl6"][0]
  got["rl6"] = [want["rl6"][0]] + got["rl6"][1:]
  got.update({"v53_en": en, "set_mask": mask, "release step": struct.unpack_from({"s32": ">i", "u16": ">H"}[kind], img, cal_addr + o)[0]})
  bad = [f"{k} {got[k]}, ruled {want[k]}" for k in want if got[k] != want[k]]
  if m != CAL53_MAGIC or en_c != en ^ 0xFFFF or mask_c != mask ^ 0xFFFF:
    bad.append(f"cal53 magic {m:#x} or complements {en_c:#06x} {mask_c:#06x}")
  built = EN_BITS_OF_IMAGE.get(image_no, 0)
  if en & ~built:
    bad.append(f"enable word {en:#06x} switches on bits {[k for k in range(16) if en & ~built & 1 << k]}, not in the code of image number {image_no} ({built:#06x})")
  want_n = image_no if want["stage"] else 0
  if number != want_n or (want["stage"] and not number >= 1):
    bad.append(f"image number {number}, want {want_n}")
  return [_res("7.20p", "the ruled values read from the finished image equal the builder's own copy of the rulings: limit row, floor, "
               "rate row, pace, runaway count, mask, stage (cal6), enable word (only bits of items the code has), set mask (cal53), release step", not bad, lambda: "; ".join(bad),
               lambda: f"ceil6 {got['ceil6']}, runaway count {got['tc_wa']} from raw {got['tc_wv']}, enable word {en:#06x}, mask {got['raise_mask']:#x}, "
               f"release step {got['release step']}, image number {number}")]


def _runs(xs):
  out, s = [], None
  for i, x in enumerate(xs):
    if s is None:
      s = x
    if i + 1 == len(xs) or xs[i + 1] != x + 1:
      out.append(f"{s}..{x}" if x != s else f"{x}")
      s = None
  return ", ".join(out)


def diff_ranges(a, b):
  """[(lo, hi exclusive)] of every run of differing bytes between two equal-length images."""
  out, i, n = [], 0, len(a)
  while i < n:
    if a[i] != b[i]:
      j = i
      while j < n and a[j] != b[j]:
        j += 1
      out.append((i, j))
      i = j
    else:
      i += 1
  return out


if __name__ == "__main__":     # V6: the STOCK_CHANGED_BY_VARIANT["R"] rows of a table, from the stock image only
  import argparse
  import os
  ap = argparse.ArgumentParser(description="the stock bytes a raised ROM table changes: the rows to pin")
  ap.add_argument("--rows", required=True, help="the nine u16 values, comma separated")
  ap.add_argument("--axis", default=",".join(map(str, ROM_R_AXIS)), help="the nine speeds, raw 0.5 km/h (default: the ruled axis)")
  ap.add_argument("--stock", default=os.environ.get("EPS_STOCK_IMAGE", ""))
  a_ = ap.parse_args()
  if not a_.stock:
    ap.error("set EPS_STOCK_IMAGE (or --stock)")
  st_ = open(a_.stock, "rb").read()
  rows_ = pin_rows(st_, [int(x, 0) for x in a_.axis.split(",")], [int(x, 0) for x in a_.rows.split(",")])
  print("\n".join(f"({a:#x}, {n})" for a, n in rows_))
  print("equal to the pinned list" if rows_ == changed_runs("R") else "NOT the pinned list: 7.10 / 7.17 refuse this table")
