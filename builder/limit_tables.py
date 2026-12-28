"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The EPS's torque limit by speed. Stock keeps it twice: a table the application uses (0x5665A) and a copy its monitor uses
(0x1D11A). Each is nine speeds, in steps of 0.5 km/h, then nine limits, all 16-bit. An image has one of two variants:

  K  both tables stock, and nothing in the flash block 0x10000-0x1FFFF changes
  R  both tables hold the raised table (consts.ROM_R_AXIS and ROM_R_VALS), byte for byte the same. The monitor's copy lies
     under CRC-B, so the CRC-B word 0x1FFE4 changes too

The raised table and the exact bytes it changes are written down here a second time, not taken from the spec. A new table
must be entered in both places, and the build refuses until it is. The checks return (id, name, "PASS" / "FAIL", detail)
rows. They compute everything from the image bytes with this module's own CRC. Python standard library only.
"""
import struct

import change_sites as AT
from check_log import sha
from scan_cache import cached

APP_AXIS, APP_VALS, APP_END = 0x5665A, 0x5666C, 0x5667E      # the application's table: speeds, limits
MON_AXIS, MON_VALS, MON_END = 0x1D11A, 0x1D12C, 0x1D13E      # the monitor's copy
N_KNOTS, TABLE_BYTES = 9, 36
CLAMP = 0x8A0                                                 # 2208: stock's final clamp on the LKAS torque (lkas_output)
CRC_A = (0x0C000, 0x10000, 0x1FFE0)                           # data start, data end, stored word
CRC_B = (0x10000, 0x1FFE0, 0x1FFE4)
CRC_RESIDUE = 0xC704DD7B
BLOCK_B = (0x10000, 0x20000)                                  # the flash block that holds CRC-B's data and both CRC words

# The part number KSD5+3210X+?+00: its letter is the immediate of `mov #0x43,r0` at 0x37F16 in the F188 handler.
LETTER_AT, LETTER_POS, LETTER_INSN = 0x37F17, 11, bytes.fromhex("e043")
LETTER_STOCK, LETTERS_OWN = "C", ("D",)

STOCK_AXIS = (20, 40, 60, 80, 100, 120, 160, 200, 240)        # raw speed, 0.5 km/h
STOCK_VALS = (1724, 1724, 1552, 1379, 862, 862, 862, 862, 862)
ROM_R_AXIS = (40, 80, 90, 100, 120, 160, 200, 220, 240)       # the raised table
ROM_R = (1887, 1445, 1238, 1216, 1180, 1087, 917, 862, 862)
ROW_SET_PINNED = "G4_1850"                                    # the spec's name of the set these values belong to
ROW_SET_OF_IMAGE = {125: "G4_1850", 126: "G4_1850"}           # image number (consts.V6_IMAGE_NO): its set

# The stock bytes a variant changes beyond consts.STOCK_BYTES_CHANGED, by address and length. This list has no other copy:
# 7.5b, 7.10 and 7.17 all use it. A table that changes other bytes must change it; 7.17 then prints the rows to put here.
# from a table's first byte
R_TABLE_RUNS = ((1, 1), (3, 1), (5, 1), (7, 1), (9, 1), (11, 1), (13, 1), (15, 1), (18, 12), (31, 1))
STOCK_CHANGED_BY_VARIANT = {
  "K": (),
  "R": (*((APP_AXIS + o, n) for o, n in R_TABLE_RUNS), *((MON_AXIS + o, n) for o, n in R_TABLE_RUNS), (CRC_B[2], 4)),
}

AXIS6 = (40, 80, 90, 120, 160, 240)                           # the speeds of our own torque rows; flat below the first
RECIP6 = (1638, 6552, 2184, 1638, 819)                        # 65520 / segment width
SPEED_MAX_RAW = 600


def u32(b, a):
  return struct.unpack_from(">I", b, a)[0]


def check_row(cid, name, ok, fail, good=""):
  """One result row. fail and good may be callables, evaluated only if used."""
  detail = good if ok else fail
  return cid, name, "PASS" if ok else "FAIL", detail() if callable(detail) else detail


def runs(xs):
  """Sorted numbers as text, with ranges: "3..5, 9"."""
  out, s = [], None
  for i, x in enumerate(xs):
    if s is None:
      s = x
    if i + 1 == len(xs) or xs[i + 1] != x + 1:
      out.append(f"{s}..{x}" if x != s else f"{x}")
      s = None
  return ", ".join(out)


def table(img, axis_at, vals_at):
  return (list(struct.unpack_from(f">{N_KNOTS}H", img, axis_at)), list(struct.unpack_from(f">{N_KNOTS}H", img, vals_at)))


def table_bytes(axis, vals):
  """The 36 bytes of a table as it stands in the ROM."""
  if any(b <= a for a, b in zip(axis, axis[1:])):
    raise ValueError(f"limit table speeds {axis!r}: they must rise")
  for row in (axis, vals):
    if len(row) != N_KNOTS or not all(isinstance(v, int) and 0 <= v <= 0xFFFF for v in row):
      raise ValueError(f"limit table row {row!r}: want {N_KNOTS} 16-bit values")
  return struct.pack(f">{2 * N_KNOTS}H", *axis, *vals)


def row_set_refusal(C):
  """0.3: why the raised table the spec has loaded is not the one meant for its image number, or None. The spec takes the set
  from the environment (V6_ROW_SET) or from the default in v6_rows.json, so a build could start with another one."""
  name, number = getattr(C, "V6_ROW_SET", None), getattr(C, "V6_IMAGE_NO", None)
  want = ROW_SET_OF_IMAGE.get(number)
  if want is None:
    return f"no set is named for image number {number} (limit_tables.ROW_SET_OF_IMAGE has {sorted(ROW_SET_OF_IMAGE)})"
  if name != want:
    return (f"the spec has loaded {name!r}, image number {number} needs {want!r} (V6_ROW_SET, "
            f"or the default in v6_rows.json)")
  if want != ROW_SET_PINNED:
    return f"image number {number} needs {want!r}, but limit_tables holds the values of {ROW_SET_PINNED!r}"
  return None


# ---- the limit between two knots ---------------------------------------------------------------------------------------
def rom_line(axis, vals, v):
  """The limit at raw speed v, each segment rounded down. The EPS's own arithmetic (consts.rom_line_fw) reads up to 1 higher on
  a falling segment. Only for comparison, in emulator/rom_fullscale.py."""
  if v < axis[0]:
    return vals[0]
  for i in range(N_KNOTS - 1):
    if v < axis[i + 1]:
      return vals[i] + (vals[i + 1] - vals[i]) * (v - axis[i]) // (axis[i + 1] - axis[i])
  return vals[-1]


def line_exact(axis, vals, v):
  """The straight line through the knots at raw speed v as an exact fraction, flat outside."""
  from fractions import Fraction
  if v <= axis[0]:
    return Fraction(vals[0])
  for a, b, p, q in zip(axis, axis[1:], vals, vals[1:]):
    if v <= b:
      return p + Fraction((q - p) * (v - a), b - a)
  return Fraction(vals[-1])


def interp6(tab, v):
  """Our firmware's own interpolation of a six-knot row, with its 32-bit wrap: a rising segment counts from its left knot, a
  falling one from its right knot, and the Q16 fraction is rounded down."""
  wrap = lambda x: ((x + (1 << 31)) & 0xFFFFFFFF) - (1 << 31)
  if v < AXIS6[0]:
    return tab[0]
  if v >= AXIS6[-1]:
    return tab[-1]
  i = max(k for k in range(5) if AXIS6[k] <= v)
  y0, y1 = tab[i], tab[i + 1]
  if v == AXIS6[i]:
    return y0
  if y1 >= y0:
    return wrap(y0 + (wrap(wrap(y1 - y0) * ((v - AXIS6[i]) * RECIP6[i])) >> 16))
  return wrap(y1 + (wrap(wrap(y0 - y1) * ((AXIS6[i + 1] - v) * RECIP6[i])) >> 16))


RISE_FROM, RISE_TO = 100, 120


def rom_rises(vals, axis=STOCK_AXIS):
  """The knots that lie above the knot before them and may not. The limit must not rise with speed, with one exception: from
  50 to 60 km/h it may, if the 60 km/h limit still fits under the knot before the 50 km/h one and under stock's clamp. The
  two knots are found by their speed. On an axis where they are not neighbours nothing may rise."""
  def allowed(k):
    return (axis[k - 1], axis[k]) == (RISE_FROM, RISE_TO) and k >= 2 and vals[k] <= min(vals[k - 2], CLAMP)
  return [k for k in range(1, N_KNOTS) if vals[k] > vals[k - 1] and not allowed(k)]


# ---- CRC-B, written again here -----------------------------------------------------------------------------------------
_TABLE = []
for _i in range(256):
  _c = _i << 24
  for _ in range(8):
    _c = (_c << 1) ^ (0x104C11DB7 if _c & 0x80000000 else 0)
  _TABLE.append(_c)


def _crc32(data, crc=0xFFFFFFFF):
  for b in data:
    crc = _TABLE[crc >> 24 ^ b] ^ (crc << 8 & 0xFFFFFFFF)
  return crc


def crc_b_residue(img):
  return _crc32(bytes(img[CRC_B[2]:CRC_B[2] + 4]), _crc32(bytes(img[CRC_B[0]:CRC_B[1]])))


# ---- which stock bytes change ------------------------------------------------------------------------------------------
def changed_runs(variant, letter=LETTER_STOCK):
  """[(address, length)] of the stock bytes the image changes beyond consts.STOCK_BYTES_CHANGED."""
  if variant not in STOCK_CHANGED_BY_VARIANT:
    raise ValueError(f"limit table variant {variant!r}: want one of {sorted(STOCK_CHANGED_BY_VARIANT)}")
  if letter != LETTER_STOCK and letter not in LETTERS_OWN:
    raise ValueError(f"part number letter {letter!r}: want one of {(LETTER_STOCK, *LETTERS_OWN)}")
  return [*STOCK_CHANGED_BY_VARIANT[variant], *([(LETTER_AT, 1)] if letter != LETTER_STOCK else [])]


def changed_set(variant, letter=LETTER_STOCK):
  return {a + k for a, n in changed_runs(variant, letter) for k in range(n)}


def table_differences(axis, vals, stock_axis, stock_vals):
  """The bytes of both tables that change when this table is written over the stock one."""
  new, old = table_bytes(tuple(axis), tuple(vals)), table_bytes(tuple(stock_axis), tuple(stock_vals))
  return {base + k for base in (APP_AXIS, MON_AXIS) for k in range(TABLE_BYTES) if new[k] != old[k]}


def rows_to_pin(st, axis, vals):
  """The rows STOCK_CHANGED_BY_VARIANT["R"] needs for this table: every byte of both copies and of the CRC-B word that
  differs from the stock image."""
  new = table_bytes(tuple(axis), tuple(vals))
  block = bytearray(st[CRC_B[0]:CRC_B[1]])
  block[MON_AXIS - CRC_B[0]:MON_END - CRC_B[0]] = new
  word = cached(("crc_b", sha(block)), lambda: _crc32(bytes(block)) ^ 0xFFFFFFFF)
  rows = []
  for base, data in ((APP_AXIS, new), (MON_AXIS, new), (CRC_B[2], struct.pack(">I", word))):
    run = None
    for k, x in enumerate(data):
      if x == st[base + k]:
        run = None
      elif run is None:
        run = [base + k, 1]
        rows.append(run)
      else:
        run[1] += 1
  return [tuple(r) for r in rows]


def check_flash_block_b(st, img, variant):
  """7.10. K: nothing between 0xC000 and 0x1FFFF changes. R: CRC-A and its data stay stock, the changed bytes of the block
  are exactly the pinned ones (in the monitor's table and the CRC-B word), and CRC-B is right."""
  changed = lambda lo, hi: [i for i in range(lo, hi) if img[i] != st[i]]
  crc_a_same = img[CRC_A[2]:CRC_A[2] + 4] == st[CRC_A[2]:CRC_A[2] + 4]
  in_a, in_b = changed(CRC_A[0], CRC_A[1]), changed(*BLOCK_B)
  if variant == "K":
    return [check_row("7.10", "nothing between 0xC000 and 0x1FFFF changes, both CRC words included",
                      crc_a_same and not in_a and not in_b,
                      lambda: f"CRC-A word same {crc_a_same}; changed in 0xC000-0xFFFF {len(in_a)}, in 0x10000-0x1FFFF "
                      f"{[hex(i) for i in in_b[:8]]}", "0 changed bytes")]
  in_table = [i for i in in_b if MON_AXIS <= i < MON_END]
  outside = [i for i in in_b if i not in in_table and not CRC_B[2] <= i < CRC_B[2] + 4]
  pinned = {i for i in changed_set("R") if BLOCK_B[0] <= i < BLOCK_B[1]}
  left, unlisted = sorted(pinned - set(in_b)), sorted(set(in_b) - pinned)
  residue = cached(("residue", sha(img[BLOCK_B[0]:BLOCK_B[1]])), lambda: crc_b_residue(img))
  ok = crc_a_same and not in_a and not outside and in_table and residue == CRC_RESIDUE and not left and not unlisted
  return [check_row("7.10",
                    "between 0xC000 and 0x1FFFF only the monitor's table and the CRC-B word change, and CRC-B is right",
                    ok,
                    lambda: f"CRC-A word same {crc_a_same}; changed in 0xC000-0xFFFF {[hex(i) for i in in_a[:6]]}; "
                            f"outside the table and "
                    f"the word {[hex(i) for i in outside[:8]]}; table bytes changed {len(in_table)}; "
                    f"residue {residue:#010x}; pinned but "
                    f"left stock {[hex(i) for i in left[:8]]}; changed but not pinned {[hex(i) for i in unlisted[:8]]}",
                    lambda: f"{len(in_table)} table bytes, "
                            f"CRC-B word {u32(st, CRC_B[2]):#010x} -> {u32(img, CRC_B[2]):#010x}; "
                    f"{len(in_b)} changed bytes = the {len(pinned)} pinned")]


def check_pinned_changes(st, img, variant, windows, C, sites=None, letter=LETTER_STOCK):
  """7.17 byte by byte: outside our regions (windows), the changed bytes that consts.STOCK_BYTES_CHANGED does not name are
  exactly the pinned ones, and three other ways to get that list agree with it: the builder's sites (sites None: not
  compared), the spec's table over the spec's stock table, and this module's table over its stock table."""
  letter_at = changed_set(variant, letter) - changed_set(variant)
  pinned = changed_set(variant) | letter_at
  spec_list = {a + k for a, v, _ in C.STOCK_BYTES_CHANGED for k in range(len(v) if v is not None else 4)}
  ours = lambda a: any(lo <= a < hi for lo, hi in windows)
  changed = {i for i in range(len(st)) if img[i] != st[i] and not ours(i)}
  left, unlisted = sorted(pinned - changed), sorted(changed - spec_list - pinned)
  show = lambda xs, n=8: [hex(i) for i in sorted(xs)[:n]]
  bad = []
  if pinned & spec_list or any(ours(i) for i in pinned):
    bad.append("the pinned list overlaps consts.STOCK_BYTES_CHANGED or one of our regions")
  if left:
    bad.append(f"pinned but left stock {show(left)}")
  if unlisted:
    bad.append(f"changed outside the list {show(unlisted)}")
  if sites is not None:
    names = (*AT.RAISED_TABLE, AT.CRC_B_WORD, AT.LETTER)
    by_site = {a + k for name, a, n, old, new in sites if name in names for k in range(n) if old[k] != new[k]}
    if by_site != pinned:
      bad.append(f"the builder's sites changed {len(by_site)} bytes, pinned {len(pinned)}: "
                 f"sites only {show(by_site - pinned, 6)}, "
                 f"pinned only {show(pinned - by_site, 6)}")
  if img[LETTER_AT] != ord(letter):
    bad.append(f"the part number's letter {LETTER_AT:#x} is {img[LETTER_AT]:#04x}, want '{letter}' {ord(letter):#04x}")
  in_tables = {i for i in pinned if APP_AXIS <= i < APP_END or MON_AXIS <= i < MON_END}
  if pinned - letter_at - in_tables - set(range(CRC_B[2], CRC_B[2] + 4)):
    bad.append("the pinned list names a byte outside the two tables and the CRC-B word")
  if variant == "R":
    by_spec = table_differences(C.ROM_R_AXIS, C.ROM_R_VALS, C.STOCK_LIM_AXIS, C.STOCK_LIM_VALS)
    if by_spec != in_tables:
      bad.append(f"consts.ROM_R_VALS changes {show(by_spec ^ in_tables, 6)} unlike the pinned list")
    if table_differences(ROM_R_AXIS, ROM_R, STOCK_AXIS, STOCK_VALS) != in_tables:
      bad.append("limit_tables.ROM_R does not give the pinned list")
    rows = rows_to_pin(st, C.ROM_R_AXIS, C.ROM_R_VALS)
    if {a + k for a, n in rows for k in range(n)} != pinned - letter_at:
      bad.append("consts.ROM_R_VALS needs the pinned rows " + ", ".join(f"({a:#x}, {n})" for a, n in rows))
  return [check_row("7.17", "of stock's bytes, exactly the listed ones change", not bad, lambda: "; ".join(bad),
                    lambda: f"{len(changed - spec_list)} beyond the spec's own list: "
                    + (", ".join(f"{a:#x}+{n}" for a, n in changed_runs(variant, letter)) or "none"))]
