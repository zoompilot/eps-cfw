"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The values the EPS will use, read from the finished image and compared with a copy written down here. The spec is not the
source of that copy: a changed value must be entered in both places, and the build refuses until it is.

  torque block   (consts.serialise_cal6)   which assist sets are raised, torque ceilings, torque rates, runaway counter
  enable block   (consts.serialise_cal53)  which functions are on
  main block     (consts.serialise_cal)    everything else

Each check returns [(id, name, "PASS" / "FAIL", detail)].
"""
import json
import os
import struct

from check_log import sha
from limit_tables import (APP_AXIS, APP_END, APP_VALS, CLAMP, MON_AXIS, MON_END, MON_VALS, N_KNOTS, ROM_R, ROM_R_AXIS,
                          SPEED_MAX_RAW, STOCK_AXIS, STOCK_VALS, check_row, interp6, line_exact, rom_rises, runs, table)

FORMAT_OF = {"u8": (">B", 1), "u16": (">H", 2), "s16": (">h", 2), "u32": (">I", 4), "s32": (">i", 4)}


def field_values(img, block_addr, field):
  """The numbers of one consts.CAL_OFFSETS entry (offset, type, count), from the image."""
  off, kind, n = field
  fmt, size = FORMAT_OF[kind]
  return [struct.unpack_from(fmt, img, block_addr + off + i * size)[0] for i in range(n)]


# ---- the torque block ----------------------------------------------------------------------------------------------------
CAL6_MAGIC, CAL6_WORDS, CAL6_BYTES = 0x43363043, 18, 72
RL6_MIN = 5296                                                # the torque rate of stock's own slew limit
STOCK_FLOOR = 862                                             # the limit of the stock table from 50 km/h up
# raw speed where the raise ends (105 km/h); largest table word
V_END, LIM_MAX = 210, max(ROM_R)
# runaway counter: off, or its range; range of its lowest speed
TC_OFF, TC_WA, TC_WV = 0x7FFF, (32, 127), (70, 600)


def cal6_parse(blob):
  w = struct.unpack(f">{CAL6_WORDS}I", bytes(blob[:CAL6_BYTES]))
  signed = [x - (1 << 32) if x & 0x80000000 else x for x in w]
  return {"magic": w[0], "raise_mask": w[1] >> 16, "raise_mask_c": w[1] & 0xFFFF, "stage": w[2] >> 24,
          "rom_variant": (w[2] >> 16) & 0xFF, "sum_fix": w[2] & 0xFFFF, "ceil_floor": signed[3], "ceil6": signed[4:10],
          "rl6": signed[10:16], "v_end": w[16] >> 16, "lim_max": w[16] & 0xFFFF, "tc_wa": w[17] >> 16,
          "tc_wv": w[17] & 0xFFFF,
          "hsum": sum((x >> 16) + (x & 0xFFFF) for x in w) & 0xFFFF}


def cal6_problems(blob, rate_limits, sets, limit=CLAMP):
  """Why the block is not valid: [] when it is. The rules are those the firmware checks while driving and those of the spec's
  validate_cal6. rate_limits: the largest torque rate at each speed (consts.MON6). sets: the assist sets that may be raised."""
  if len(blob) != CAL6_BYTES:
    return [f"length {len(blob)}"]
  c = cal6_parse(blob)
  rates, ceilings = c["rl6"], c["ceil6"]
  largest = LIM_MAX if c["rom_variant"] else STOCK_VALS[0]
  rules = [
    (c["magic"] == CAL6_MAGIC, f"magic {c['magic']:#x}"),
    (c["raise_mask_c"] == c["raise_mask"] ^ 0xFFFF, "raise_mask complement"),
    (not c["raise_mask"] & ~sets, f"raise_mask {c['raise_mask']:#x} outside the assist sets {sets:#x}"),
    (0 <= c["stage"] <= 2, f"stage {c['stage']}"),
    (c["rom_variant"] in (0, 1), f"rom_variant {c['rom_variant']}"),
    *((1 <= v <= limit, f"{k} {v} outside 1..{limit}")
      for k, v in [("ceil_floor", c["ceil_floor"])] + [(f"ceil6[{i}]", x) for i, x in enumerate(ceilings)]),
    *((RL6_MIN <= v <= rate_limits[i], f"rl6[{i}] {v} outside {RL6_MIN}..{rate_limits[i]}") for i, v in enumerate(rates)),
    *((v <= rates[i], f"rl6[{i + 1}] {v} rises above rl6[{i}] {rates[i]}") for i, v in enumerate(rates[1:])),
    # the code uses this limit as a constant and does not read the word
    (c["ceil_floor"] == STOCK_FLOOR, f"ceil_floor {c['ceil_floor']}, want {STOCK_FLOOR}"),
    (ceilings[5] <= ceilings[4], f"ceil6[5] {ceilings[5]} rises above ceil6[4] {ceilings[4]}"),
    (c["v_end"] == V_END, f"end of the raise {c['v_end']}, want {V_END}"),
    (c["lim_max"] == largest, f"largest word of the table {c['lim_max']}, want {largest}"),
    (TC_WA[0] <= c["tc_wa"] <= TC_WA[1] or c["tc_wa"] == TC_OFF,
     f"runaway count {c['tc_wa']}: want {TC_WA[0]}..{TC_WA[1]}, or {TC_OFF:#x} for off"),
    (TC_WV[0] <= c["tc_wv"] <= TC_WV[1], f"runaway count's lowest speed {c['tc_wv']} outside {TC_WV[0]}..{TC_WV[1]}"),
    (c["raise_mask"] or c["tc_wa"] == TC_OFF, "not raised, but the runaway count is on"),
    # a raised image carries its image number in rl6[0], on top of the rate that belongs there
    (not (c["stage"] and c["raise_mask"]) or rates[0] > rates[1], "raised without an image number (rl6[0] over rl6[1])"),
    (c["hsum"] == 0, f"halfword sum {c['hsum']:#06x}, want 0"),
  ]
  return [text for ok, text in rules if not ok]


# ---- the values of each calibration --------------------------------------------------------------------------------------
CAL53_MAGIC = 0x43353343
_NEUTRAL = {"ceil6": [1724, 1379, 1120, 346, 345, 345], "rl6": [5296] * 6, "tc_wa": TC_OFF, "tc_wv": 80, "stage": 0,
            "v53_en": 0x07FE}
PINNED = {
  "K-S0": dict(_NEUTRAL, raise_mask=0, rom_variant=0),
  "R-S0": dict(_NEUTRAL, raise_mask=0x07FE, rom_variant=1),
  "R-S1": {"ceil6": [1850, 1417, 1213, 1156, 1065, 733], "rl6": [8739, 8739, 7946, 5296, 5296, 5296], "v_end": V_END,
           "lim_max": LIM_MAX, "tc_wa": 48, "tc_wv": 97, "stage": 1, "v53_en": 0x00BE, "raise_mask": 0x07FE,
           "rom_variant": 1},
}
PINNED_ALL = {"ceil_floor": STOCK_FLOOR, "set_mask": 0x07FE, "rl_release_d": 8}
EN_BITS_OF_IMAGE = {125: 0x07FE, 126: 0x07FE}                 # image number: the bits of the enable word its code has


def check_pinned_values(img, name, cal_addr, release_field, cal53_addr, cal6_addr, image_no):
  """7.20p: the torque block, the enable block (with its complements) and the release step hold the values pinned for this
  calibration. The image number (what rl6[0] is over its pinned value) is image_no on a raised image and 0 on the others."""
  title = "ceilings, rates, masks, enable word, runaway counter and release step hold the pinned values"
  if name not in PINNED:
    return [check_row("7.20p", title, False, f"no values pinned for {name!r} (only for {sorted(PINNED)})")]
  want = {**PINNED[name], **PINNED_ALL}
  c = cal6_parse(img[cal6_addr:cal6_addr + CAL6_BYTES])
  magic, enable, sets, enable_c, sets_c = struct.unpack_from(">IHHHH", img, cal53_addr)
  got = {**c, "v53_en": enable, "set_mask": sets, "rl_release_d": field_values(img, cal_addr, release_field)[0]}
  number = got["rl6"][0] - want["rl6"][0]
  got["rl6"] = [want["rl6"][0]] + got["rl6"][1:]
  bad = [f"{k} {got[k]}, pinned {want[k]}" for k in want if got[k] != want[k]]
  if magic != CAL53_MAGIC or enable_c != enable ^ 0xFFFF or sets_c != sets ^ 0xFFFF:
    bad.append(f"enable block magic {magic:#x} or complements {enable_c:#06x} {sets_c:#06x}")
  missing = enable & ~EN_BITS_OF_IMAGE.get(image_no, 0)
  if missing:
    bad.append(f"enable word {enable:#06x} switches on bits {[k for k in range(16) if missing & 1 << k]}, "
               f"which the code of image "
               f"number {image_no} does not have")
  want_number = image_no if want["stage"] else 0
  if number != want_number or (want["stage"] and number < 1):
    bad.append(f"image number {number}, want {want_number}")
  return [check_row("7.20p", title, not bad, lambda: "; ".join(bad),
                    lambda: f"ceilings {got['ceil6']}, runaway count {got['tc_wa']} from raw speed {got['tc_wv']}, "
                            f"enable word "
                    f"{enable:#06x}, raised sets {got['raise_mask']:#x}, release step {got['rl_release_d']}, "
                    f"image number {number}")]


# ---- the main block ------------------------------------------------------------------------------------------------------
# reference_main_calibration.json holds every word of the main block but the two that follow from the others (id and sum;
# checks 5.6, 5.7 and 5.14). An image may differ from it only in the words named here, each with exactly this value.
REFERENCE_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "reference_main_calibration.json")
REFERENCE_SHA256 = "abe9b84a73d46571aaf3c1858947f034a596e7c1ad0b45b988af2be9fa8e3771"
_STOCK_CEILING = {"d_max": 1724, "auth_d": [1724] * 6}
MAIN_DIFFERENCES = {"K-S0": _STOCK_CEILING, "R-S0": _STOCK_CEILING, "R-S1": {}}
FOLLOW_THE_BYTES = ("cal_id", "sum_fix")
ANGLE_ROW_SHA256 = "d9a22a3412da6fcb19fc17c374097c7e9a2407495c1cb36cf5b2c7240dd2a0e5"      # of the row's 601 16-bit words


def reference_words():
  with open(REFERENCE_FILE, "rb") as f:
    data = f.read()
  if sha(data) != REFERENCE_SHA256:
    raise ValueError(f"{os.path.basename(REFERENCE_FILE)} is not the pinned file")
  return json.loads(data)


def check_main_words(img, name, cal_addr, fields):
  """7.20k."""
  title = "every word of the main block equals the reference, or the value pinned for this calibration"
  if name not in MAIN_DIFFERENCES:
    return [check_row("7.20k", title, False, f"no differences pinned for {name!r} (only for {sorted(MAIN_DIFFERENCES)})")]
  want = {**reference_words(), **MAIN_DIFFERENCES[name]}
  got = {k: field_values(img, cal_addr, f) for k, f in fields.items() if k not in FOLLOW_THE_BYTES}
  if set(got) != set(want):
    return [check_row("7.20k", title, False,
                      f"the block has other fields than the reference: {sorted(set(got) ^ set(want))}")]
  bad = [k for k in sorted(got) if got[k] != (want[k] if isinstance(want[k], list) else [want[k]])]
  show = lambda k: f"{k} {got[k] if len(got[k]) < 10 else str(len(got[k])) + ' words'}"
  return [check_row("7.20k", title, not bad, lambda: "not as pinned: " + ", ".join(map(show, bad)),
                    f"{len(got)} fields; pinned differences: {', '.join(MAIN_DIFFERENCES[name]) or 'none'}")]


def check_angle_row(img, cal_addr, field):
  """7.20i: the largest angle by speed, one word for each raw speed 0..600."""
  row = field_values(img, cal_addr, field) if field[1:] == ("u16", SPEED_MAX_RAW + 1) else []
  same = sha(struct.pack(f">{len(row)}H", *row)) == ANGLE_ROW_SHA256

  def why():
    ref = reference_words()["clamp_row"]
    return f"{len(row)} words; other words at raw speed {runs([v for v, x in enumerate(row) if x != ref[v]])}"[:400]
  return [check_row("7.20i", "the 601 words of the angle limit row are the pinned ones", same, why,
                    f"sha256 {ANGLE_ROW_SHA256[:16]}...")]


ANGLE_UNITS = 16                                              # internal angle counts for one count of clamp_row


def check_angle_floor(img, cal_addr, row_field, cap_field, C):
  """7.20h: the angle limit min(clamp_row x 16, cap_a) is at least 1 at every raw speed. The code tells the sides of the limit
  zone apart by the sign of the angle, so an angle of 0 must never be inside the zone. It applies to every calibration: the
  zone is set up whether or not the torque is raised."""
  row, cap = field_values(img, cal_addr, row_field), field_values(img, cal_addr, cap_field)
  bad = []
  if len(row) != SPEED_MAX_RAW + 1 or len(cap) != 1 or C.A_PER_TGT != ANGLE_UNITS:
    bad.append(f"clamp_row has {len(row)} entries (want {SPEED_MAX_RAW + 1}), cap_a {len(cap)}, "
               f"consts.A_PER_TGT {C.A_PER_TGT} "
               f"(want {ANGLE_UNITS})")
  limit = [min(x * ANGLE_UNITS, cap[0]) for x in row]
  low = [v for v, x in enumerate(limit) if x < 1]
  if low:
    bad.append(f"below 1 at raw speed {runs(low)} (lowest {min(limit)}; cap_a {cap[0]})")
  return [check_row("7.20h", "the angle limit is above 0 at every speed", not bad, lambda: "; ".join(bad),
                    lambda: f"lowest {min(limit)} counts at raw speed {limit.index(min(limit))}; cap_a {cap[0]}")]


DIVISOR = 358


def check_divisor(img, cal_addr, h_lo_field, hands_field):
  """7.20j: the code replaces the divide by h_lo - hands_t_on with a constant multiply. Another divisor still gives the right
  answer, but costs the cycles of the old divide, which the cycle limit does not allow for."""
  a, b = field_values(img, cal_addr, h_lo_field)[0], field_values(img, cal_addr, hands_field)[0]
  return [check_row("7.20j", f"h_lo - hands_t_on is {DIVISOR}, the divisor the code is written for", a - b == DIVISOR,
                    f"{a} - {b} = {a - b}", f"{a} - {b} = {a - b}")]


# ---- stock constants our arithmetic rests on -----------------------------------------------------------------------------
# The stock motor speed filter clamps its result to 24000. Every argument of the constant multiply above stays under 2^24
# only because of that.
MOTOR_SPEED_CLAMP = (0x5000A, bytes.fromhex("756e5dc032985dc0"))
# Stock's own LKAS torque term (lkas_fb_term, 0x49DFA): the product is clamped to 0x00080000 and shifted right by 10, then
# filtered without overshoot, so it is never more than 512.
FB_TERM_LIMIT = (0x565F0, bytes.fromhex("0400000000080000" "1c72"))


def _stock_constant(cid, what, st, img, place):
  at, want = place
  s, g = bytes(st[at:at + len(want)]), bytes(img[at:at + len(want)])
  return [check_row(cid, f"{what} at {at:#x} are stock's", s == want == g,
                    f"image {g.hex()}, stock {s.hex()}, pinned {want.hex()}", g.hex())]


def check_motor_speed_clamp(st, img):
  """7.20l."""
  return _stock_constant("7.20l", "the constants that keep the motor speed under 24000", st, img, MOTOR_SPEED_CLAMP)


def check_fb_term_limit(st, img):
  """7.20n."""
  return _stock_constant("7.20n", "the constants that keep stock's own torque term under 512", st, img, FB_TERM_LIMIT)


# ---- the torque limit table and our ceilings against it ------------------------------------------------------------------
def check_torque_limits(st, img, variant, name, torque_block, d_max, C):
  """7.20 (variant K) or 7.20a to 7.20e (variant R). torque_block and d_max are read from the image by the caller."""
  stock_axis, stock_vals = table(st, APP_AXIS, APP_VALS)
  axis, vals = table(img, APP_AXIS, APP_VALS)
  mon_axis, mon_vals = table(img, MON_AXIS, MON_VALS)
  stock_ok = ((stock_axis, stock_vals) == table(st, MON_AXIS, MON_VALS) == (list(STOCK_AXIS), list(STOCK_VALS))
              and tuple(C.STOCK_LIM_AXIS) == STOCK_AXIS and tuple(C.STOCK_LIM_VALS) == STOCK_VALS)
  c = cal6_parse(torque_block)
  bad_block, row = cal6_problems(torque_block, tuple(C.MON6), C.QUAL_SETS), C.V6_CALS.get(name)
  variant_of_row = row["rom_variant"] if row is not None else None
  if variant == "K":
    ok = (stock_ok and axis == mon_axis == list(STOCK_AXIS) and vals == mon_vals == stock_vals and c["raise_mask"] == 0
          and c["rom_variant"] == 0 == variant_of_row and d_max <= STOCK_VALS[0] and not bad_block)
    return [check_row("7.20", "both limit tables are stock, nothing is raised, and no ceiling is over 1724", ok,
                      lambda: f"stock tables as pinned {stock_ok}, table {axis} {vals}, "
                              f"monitor {mon_axis} {mon_vals}, raise_mask "
                      f"{c['raise_mask']:#x}, rom_variant {c['rom_variant']}, d_max {d_max}, block {bad_block}",
                      lambda: f"{vals}; d_max {d_max}")]
  out = []
  speeds_ok = axis == mon_axis == list(ROM_R_AXIS) == list(C.ROM_R_AXIS)
  out.append(check_row("7.20a", "the limit table and the monitor's copy are the same bytes, at the pinned speeds",
                       bytes(img[APP_AXIS:APP_END]) == bytes(img[MON_AXIS:MON_END]) and speeds_ok and stock_ok,
                       lambda: f"table {axis} {vals}, monitor {mon_axis} {mon_vals}, speeds as pinned {speeds_ok}, "
                               f"stock tables as "
                       f"pinned {stock_ok}", lambda: f"speeds {axis}"))
  # The two tables have different speeds, so they are compared at every raw speed, along the exact lines and along the EPS's
  # own arithmetic. Both need speeds that rise.
  rising_speeds = all(b > a for a, b in zip(axis, axis[1:]))
  speeds = range(SPEED_MAX_RAW + 1) if rising_speeds else ()
  under = [v for v in speeds if line_exact(axis, vals, v) < line_exact(stock_axis, stock_vals, v)
           or C.rom_line_fw(axis, vals, v) < C.rom_line_fw(stock_axis, stock_vals, v)]
  high, rising = [k for k in range(N_KNOTS) if vals[k] > CLAMP], rom_rises(vals, axis)
  out.append(check_row("7.20b",
                       "the raised table is never under stock's nor over 2208, "
                       "and does not rise with speed (but may from 50 to 60 km/h)",
                       rising_speeds and not under and not high and not rising,
                       lambda: ("" if rising_speeds else "speeds do not rise; ")
                       + f"under stock at raw speed {runs(under) or 'none'}, over 2208 at "
                       f"knots {[(k, vals[k]) for k in high]}, rising at {rising}",
                       lambda: f"stock {stock_axis} {stock_vals} -> {axis} {vals}"))
  out.append(check_row("7.20c", "the raised table holds the spec's values and the builder's own copy of them",
                       vals == list(C.ROM_R_VALS) == list(ROM_R),
                       f"image {vals}, spec {list(C.ROM_R_VALS)}, builder {list(ROM_R)}", f"{vals}"))
  # Where our own ceiling is above the table, the table limits the torque. The spec lists the speeds where that may be.
  # Both sides use consts.rom_line_fw, so this does not test that arithmetic: emulator/rom_fullscale.py does, by running
  # the stock code, and so does a test of the spec.
  own = [min(d_max, max(interp6(c["ceil6"], v), c["ceil_floor"])) for v in speeds]
  over = [(v, own[v] - C.rom_line_fw(axis, vals, v)) for v in speeds if own[v] > C.rom_line_fw(axis, vals, v)]
  too_high, worst = [v for v in speeds if own[v] > CLAMP], max([d for _, d in over], default=0)
  want_speeds, want_worst = C.V6_ROM_EXCEED.get(name, (None, None))
  out.append(check_row("7.20d", "our ceilings are at most 2208 and over the limit table only where the spec says so",
                       rising_speeds and not too_high and want_speeds is not None
                       and tuple(v for v, _ in over) == tuple(want_speeds)
                       and worst == want_worst,
                       lambda: f"over 2208 at {runs(too_high) or 'none'}; "
                               f"over the table at {runs([v for v, _ in over]) or 'none'} (by up to "
                       f"{worst}), the spec says {runs(list(want_speeds or ())) or 'none'} (by up to {want_worst})",
                       lambda: f"over the table at raw speed {runs([v for v, _ in over])}, by up to {worst}" if over
                       else "never over the table"))
  out.append(check_row("7.20e", "the torque block in the image passes every rule and belongs to this table variant",
                       not bad_block and c["rom_variant"] == 1 == variant_of_row,
                       lambda: f"{bad_block}; rom_variant {c['rom_variant']}",
                       lambda: f"raise_mask {c['raise_mask']:#x}, stage {c['stage']}, ceilings {c['ceil6']}, "
                               f"rates {c['rl6']}"))
  return out
