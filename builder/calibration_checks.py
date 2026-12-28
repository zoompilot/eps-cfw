"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Step 5: the calibration. The spec makes three blocks from the calibration named by --cal: the main block, the enable
block (consts.serialise_cal53) and the torque block (consts.serialise_cal6). The bytes are parsed back here and compared
field by field; checksums and derived fields are computed again.
"""
import struct

import image_values as IV
import limit_tables as LT
from stock_image import CR, protected_ranges

HEADER = ("magic", "version", "length")
COMPUTED = ("cal_id", "sum_fix", "seed_n_cmp")            # each has a rule of its own below


def crc16(data):
  """CRC-16/CCITT-FALSE."""
  crc = 0xFFFF
  for x in data:
    crc ^= x << 8
    for _ in range(8):
      crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
  return crc


def plain(v):
  """Tuples as lists, so that a value of the spec compares equal to one parsed back."""
  return list(v) if isinstance(v, (list, tuple)) else v


def as_list(v):
  """The same, and a single number as a list of one: the block does not say which of the two a field is."""
  return list(v) if isinstance(v, (list, tuple)) else [v]


def shorten(rows, n):
  return "; ".join(rows[:n]) + (f" (+{len(rows) - n} more)" if len(rows) > n else "")


class CalibrationChecks:
  def step5_cal(self):
    self.log("step 5: calibration")
    C, name = self.C, self.a.cal
    if name not in C.V6_CALS:
      self.fail("5.1", "--cal names a calibration of the spec", f"{name!r} not in {sorted(C.V6_CALS)}")
    try:
      self.cal, self.torque_cal = cal, torque = C.v6_cal(name)
    except (ValueError, KeyError) as e:
      self.fail("5.1", "the spec builds the calibration", str(e))
    number = C.V6_CALS[name].get("rom_variant")
    self.variant = {0: "K", 1: "R"}.get(number)
    self.need(self.variant is not None and torque.get("rom_variant") == number and name.startswith(self.variant + "-"),
              "5.12",
              "the calibration's name, row and torque block agree on the limit table variant (K stock, R raised)",
              f"{name}: row {number}, torque block {torque.get('rom_variant')}", f"{name}: variant {self.variant}")
    self.protected = protected_ranges(self.variant, self.r3_org)
    self.refusals = C.car_refusals(cal)
    try:
      self.cal_blob = C.serialise_cal(cal, for_car=self.a.for_car)
    except ValueError as e:
      self.fail("5.2", "the spec serialises the main block" + (" for a car" if self.a.for_car else ""), str(e))
    self.ok("5.2", "the spec serialises the main block" + (" for a car" if self.a.for_car else ""),
            f"{len(self.cal_blob)} bytes")
    self.check_blocks()
    self.check_torque_block(number)
    self.check_main_block()
    cal_id = C.cal_id_of(self.cal_blob, self.cal53_blob, self.cal6_blob)
    self.need(cal_id == self.cal_id, "5.14", "the spec computes the same calibration id over the three blocks",
              f"builder {self.cal_id:#06x}, spec {cal_id:#06x}", f"{cal_id:#06x}")
    self.check_confirmed()

  def check_blocks(self):
    """5.10, 5.11."""
    C = self.C
    try:
      blocks = CR.cal_blocks(self.cal, C, for_car=self.a.for_car, cal6=self.torque_cal)
    except (CR.CaveRegionError, ValueError) as e:
      self.fail("5.10", "cave_regions.cal_blocks gives the three blocks at their addresses", str(e))
    self.need([a for a, _ in blocks] == [C.CAL_ADDR, CR.CAL53_ADDR, CR.CAL6_ADDR] and blocks[0][1] == self.cal_blob,
              "5.10",
              "cave_regions.cal_blocks gives the three blocks at their addresses",
              f"{[(hex(a), len(b)) for a, b in blocks]}",
              lambda: f"enable block {blocks[1][1].hex()}; torque block {len(blocks[2][1])} bytes at {CR.CAL6_ADDR:#x}")
    self.cal53_blob, self.cal6_blob = blocks[1][1], blocks[2][1]
    again = C.serialise_cal53(self.cal)
    self.need(again == self.cal53_blob and len(again) == C.CAL53_LENGTH == CR.CAL53_LENGTH, "5.11",
              "the enable block serialises to the same bytes again", f"{again.hex()} vs {self.cal53_blob.hex()}",
              f"{len(again)} bytes")

  def check_torque_block(self, variant_number):
    """5.13: the spec's own check and the builder's separately written rules (image_values.cal6_problems: ceilings, rates,
    masks, the end of the raise, the runaway count, the sum) both accept the block, and it parses back to the calibration."""
    C, blob, want = self.C, self.cal6_blob, self.torque_cal
    bad = IV.cal6_problems(blob, tuple(C.MON6), C.QUAL_SETS)
    if (tuple(C.AXIS6), tuple(C.RECIP6)) != (LT.AXIS6, LT.RECIP6):
      bad.append(f"the spec's speeds AXIS6 / RECIP6 {C.AXIS6} {C.RECIP6} are not {LT.AXIS6} {LT.RECIP6}")
    own, back = IV.cal6_parse(blob), C.cal6_fields(blob)
    differ = [k for k in back if plain(back[k]) != plain(want[k])]
    if differ:
      bad.append(f"fields parsed back differ: {differ}")
    if own["rom_variant"] != variant_number:
      bad.append(f"rom_variant {own['rom_variant']}, row {variant_number}")
    if self.variant == "K" and (own["raise_mask"] or own["rom_variant"]):
      bad.append("a variant K calibration raises the torque")
    if C.cal6_check(blob) is not None:
      bad.append(f"the spec's check: {C.cal6_check(blob)}")
    self.need(len(blob) == CR.CAL6_LENGTH and C.serialise_cal6(want) == blob and not bad, "5.13",
              "the torque block passes the spec's rules and the builder's own, and parses back to the calibration",
              lambda: f"{len(blob)} bytes; {bad}",
              lambda: f"raise_mask {own['raise_mask']:#x}, stage {own['stage']}, rom_variant {own['rom_variant']}, "
                      f"ceil_floor "
              f"{own['ceil_floor']}, ceil6 {own['ceil6']}, rl6 {own['rl6']}, raise ends at raw speed {own['v_end']}, "
              f"largest table "
              f"word {own['lim_max']}, runaway count {own['tc_wa']} from {own['tc_wv']}")

  def check_main_block(self):
    """5.3 to 5.8."""
    C, blob, cal = self.C, self.cal_blob, self.cal
    self.need(len(blob) == C.CAL_LENGTH, "5.3", "main block length", f"{len(blob)} != {C.CAL_LENGTH}", f"{len(blob)}")
    parsed, off = {}, 0
    for name, kind, n, o in C.CAL_LAYOUT:
      if o != off:
        self.fail("5.4", "the block's fields follow each other without a gap", f"{name} at {o}, expected {off}")
      values = list(struct.unpack_from(f">{n}{'i' if kind == 's32' else 'H'}", blob, o))
      parsed[name] = values if n > 1 or name == "spd_axis" else values[0]
      off += n * (4 if kind == "s32" else 2)
    self.ok("5.4", "the block's fields follow each other without a gap", f"{len(C.CAL_LAYOUT)} fields")

    speeds = cal["spd_axis"]
    derived = {"spd_recip_q16": [65536 // (b - a) for a, b in zip(speeds, speeds[1:])],
               "ff_knee_recip_q24": (1 << 24) // cal["ff_knee_q8"]}
    want = {"magic": C.CAL_MAGIC, "version": C.CAL_VERSION, "length": C.CAL_LENGTH, **derived,
            "seed_n_cmp": ~parsed["seed_n"] & 0xFFFF}
    values = [n for n, *_ in C.CAL_LAYOUT if n not in want and n not in COMPUTED]
    # a calibration may leave rl_q10 open; the spec then derives it
    want.update({n: C.rl_q10_of(cal) if n == "rl_q10" else cal[n] for n in values})
    bad = [n for n, v in want.items() if as_list(parsed[n]) != as_list(v)]
    self.need(not bad, "5.5", "every field parsed back equals the calibration; derived fields equal our own computation",
              f"mismatch in {bad}", f"{len(values)} values, {len(derived)} derived, {len(HEADER)} header fields")
    self.parsed = parsed

    b = bytearray(blob)                                   # the id is computed with itself and the sum word at 0
    struct.pack_into(">i", b, C.CAL_OFFSETS["cal_id"][0], 0)
    struct.pack_into(">H", b, C.CAL_LENGTH - 2, 0)
    crc = crc16(bytes(b) + self.cal53_blob + self.cal6_blob)
    self.need(parsed["cal_id"] == crc, "5.6", "the stored calibration id is the CRC-16 of the three blocks",
              f"stored {parsed['cal_id']:#06x}, computed {crc:#06x}", f"{crc:#06x}")
    self.cal_id = crc
    s = sum(struct.unpack_from(f">{len(blob) // 2}H", blob)) & 0xFFFF
    self.need(s == 0, "5.7", "the 16-bit sum of the block is 0", f"{s:#06x}")

    back = {k: parsed.get(k, cal[k]) for k in C.CAL_DEFAULT}          # a field the block does not carry keeps its value
    back.update({n: parsed[n] for n, *_ in C.CAL_LAYOUT if n.endswith("_row")})
    if "_tags" in cal:
      back["_tags"] = dict(cal["_tags"])
    back["_cal6"] = C.cal6_fields(self.cal6_blob)         # where the raise ends decides where the angle row may rise
    try:
      C.validate_cal(back)
    except ValueError as e:
      self.fail("5.8", "the spec's validate_cal accepts the values parsed back from the bytes", str(e))
    self.ok("5.8", "the spec's validate_cal accepts the values parsed back from the bytes")

  def check_confirmed(self):
    """5.9: a car build needs a calibration that spec/confirmed_cals.py holds by name, with exactly the spec's fields and
    each value equal in the calibration and in the bytes. This comparison does not use consts.car_refusals. The generated
    rows (angle, jump, rate) are not in it: they come from consts.py, whose sha256 the proof stamp names. A test build
    only reports the result."""
    C, CC, name = self.C, self.CC, self.a.cal
    ref, bad = CC.CONFIRMED.get(name), []
    if ref is None:
      bad.append(f"{name} is not a confirmed calibration ({sorted(CC.CONFIRMED)} are)")
    else:
      if set(ref) != set(C.CAL_DEFAULT):
        bad.append(f"confirmed fields differ from the spec's: missing {sorted(set(C.CAL_DEFAULT) - set(ref))}, "
                   f"extra {sorted(set(ref) - set(C.CAL_DEFAULT))}")
      for k in sorted(C.CAL_DEFAULT):
        want, have = ref.get(k), self.cal.get(k)
        # a field the block does not carry is compared in the calibration only
        block = self.parsed.get(k, want)
        if plain(have) != plain(want) or plain(block) != plain(want):
          bad.append(f"{k}: calibration {have!r}, block {block!r}, confirmed {want!r}")
    self.confirmed_problems = bad
    if self.a.for_car:
      self.need(not bad, "5.9", "car build: every value equals the confirmed one", lambda: shorten(bad, 8),
                f"{name}: {len(ref or {})} fields")
    else:
      self.ok("5.9", "values against confirmed_cals.py (information on a test build)",
              f"a car build would refuse: {shorten(bad, 4)}" if bad else f"{name}: {len(ref)} fields equal")
