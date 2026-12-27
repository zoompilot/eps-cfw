"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

V6 (BUILD 0x16) spec self-tests: V6's implementation spec, revision 3 (section 2 constants, V6-B5, V6-B6, V6-B7, V6-C0..C7, V6-T1, V6-I1; N1, N2, N5 (a)-(e); property tests), with the table
values of decision D03 (decisions/D03_tables.json) and D03 section 7's exact checks. Each expectation is written from
the spec or D03 text. One build per process (consts is global):

  REV27=1 V6=1 python3 -m pytest -q tests/test_v6.py                      base build (D05 steps 1-6)
  REV27=1 V6=1 V6_COND=7,8 python3 -m pytest -q tests/test_v6.py          the COND build (steps 7, 8; step 9 withdrawn)

(REV27=1 so the conftest leaves revision 3.3 on; the explicit path collects this file, which REV_NOW does not name.)
Without V6=1 the module is skipped: the 3.3 suites run unchanged on BUILD 0x15.
"""
import functools
import json
import os
import random
import struct

import numpy as np
import pytest

import consts as C

if not getattr(C, "REV6", False):
  pytest.skip("V6 off: run with REV27=1 V6=1 (see the docstring)", allow_module_level=True)

import angle_ref_mazda as A  # noqa: E402
import cal_sources as CS  # noqa: E402
import scenarios as S  # noqa: E402
import scenarios33 as T  # noqa: E402

NAMES = ("K-S0", "R-S0", "R-S1")
# TEST ONLY, never an image: a high ceiling and a high ROM row, so that the release tiers and the raised rows are reached by steering. The final rows
# (D19) stay at or below 1724 and stock's own slot at or below 512 (clamp at 0x49F54..0x49F70), so an image never leaves tier 0 by itself.
HI = "T-HI"
ROM_HI = (1944, 1944, 1900, 1720, 1360, 1300, 1095, 862, 862)
C.V6_TWINS[HI] = ("R-S1", {"raise_mask": 0x0020, "stage": 2, "ceil6": [1944, 1720, 1247, 1078, 862, 862], "lim_max": 1944,      # 9 x 216, step 9's bound; k23 itself holds 1850 / 1887
                           "rl6": [10487, 7865, 5534, 5534, 5296, 5296]})
_rom_limit_fw = C.rom_limit_fw
C.rom_limit_fw = lambda v, variant=1: C.rom_line_fw(C.STOCK_LIM_AXIS, ROM_HI, v) if variant == HI else _rom_limit_fw(v, variant)
V = range(C.SPEED_MAX_RAW + 1)
STEER = C.R_STEERING
HERE = os.path.dirname(os.path.abspath(__file__))
V6WORK = os.path.dirname(os.path.dirname(os.path.dirname(HERE)))


def d03_json():
  roots = os.path.join(V6WORK, "sim", "roots.json")
  ea = os.environ.get("V6_EA") or (json.load(open(roots)).get("V6_EA") if os.path.exists(roots) else None)
  p = os.path.join(ea or "", "v6_2026-12-21", "decisions", "D03_tables.json")
  if not os.path.exists(p):
    pytest.skip(f"D03_tables.json not found ({p})")
  return json.load(open(p))


# ---- rigs -----------------------------------------------------------------------------------------------------------
@functools.lru_cache(maxsize=None)
def blobs(name):
  return C.v6_blobs(name)


def ref6(name=HI, cal6=None, cal53=None, main=None, rom=None):
  m, c53, c6 = blobs(name)
  rv = (HI if name == HI else C.V6_CALS[C.V6_TWINS.get(name, (name,))[0]]["rom_variant"]) if rom is None else rom
  return A.AngleRef(cal_blob=main or m, cal53=cal53 or c53, cal6=c6 if cal6 is None else cal6, rom_variant=rv)


class H:
  """A wheel held where the test puts it (m_rel input), frames every tick: the law's output goes to its limit."""

  def __init__(self, name=HI, **kw):
    self.ref = ref6(name, **kw)
    self.ctr = 0
    self.sent = 0                            # the DRIVE target walks toward the asked one 2 (0.2 deg) a tick (jump rule)

  def tick(self, mode=None, tgt=0, **kw):
    i = A.default_inputs()
    i.update(kw)
    if mode is not None:
      self.ctr = (self.ctr + 1) & 0xF
      if mode == C.MODE_DRIVE:
        self.sent += max(-2, min(2, tgt - self.sent))
      else:
        self.sent = 0
      i["frame"] = A.angle_frame(self.ctr, mode, self.sent if mode == C.MODE_DRIVE else tgt)
    return self.ref.tick(i)

  def engage(self, speed, tgt=300, n=200):
    for _ in range(30):
      self.tick(speed_raw=speed)
    self.tick(C.MODE_STANDBY, 0, speed_raw=speed)
    o = None
    for _ in range(n):
      o = self.tick(C.MODE_DRIVE, tgt, speed_raw=speed, m_rel=0, m_abs=0, sas16=0)
      assert o["reason"] == STEER, o["reason"]
    return o

  def st(self, k):
    return self.ref.st(k)


class Rig6(T.Rig):
  """scenarios33.Rig (an ideal plant on the law's reference) on a V6 calibration."""

  def __init__(self, name=HI, cal6=None, cal53=None, step=10, rom=None):
    self.ref = ref6(name, cal6=cal6, cal53=cal53, rom=rom)
    self.feed, self.rp = S.Feed(), S.Ramp(step)
    self.t = 0
    self.inputs = []
    self.rel, self.abs_err = 0, 0
    self.conf, self.b431 = None, None


def poke_state(ref, **kv):
  for k, v in kv.items():
    ref.set(k, v)


# ---- section 2, V6-B6, V6-B7 ------------------------------------------------------------------------------------------
def test_section2_asserts_and_identity():
  assert C.v6_asserts()
  assert (C.BUILD_ID, C.STATE_USED, C.AUTH_LOST_BELOW, C.CAL_VERSION) == (0x16, 0x100, 2560, 12)      # the state block is 256 bytes (0x0F0 before the second computation and the output check)
  assert C.BUILD_ID_53 == 0x15 and C.LAYOUT_VERSION == 5
  n = 23 + (7 in C.V6_STEPS) + 2 * (8 in C.V6_STEPS)    # D10: 0x4DE68; D19: 0x4E14C
  assert len(C.R2_LITERALS) == n and set(C.R2_LITERALS) == set(C.R2_LITERAL_FUNCS)
  assert C.CAVE_REGIONS[-1] == (C.R3_ORG, C.R3_END)
  for name, (off, kind) in C._STATE_6.items():
    assert C.STATE_FIELDS[name] == (off, kind)
  assert max(o + {"u8": 1, "s8": 1, "u16": 2, "s16": 2, "u32": 4, "s32": 4}[k] for o, k in C._STATE_6.values()) == 251 <= C.STATE_USED      # five bytes free since k18
  assert C.STATE_FIELDS["rl_hi"] == (0x0E0, "s16") and C.STATE_FIELDS["away"] == (0x0E2, "s16")


def test_code_constants_from_their_origin():
  assert C.MON6 == tuple(-(-c * 5296 // 909) for c in (2200, 1550, 1400, 950, 909, 909)) == (12818, 9031, 8157, 5535, 5296, 5296)
  for w in range(241, 4701):
    assert C.env_k_of(w) == 65536 >> (w.bit_length() - 1)
  # spec section 5: w = 240, 241, 255, 256, 4700 -> 273, 512, 512, 256, 16 (and 511, 512 -> 256, 128)
  assert [C.env_k_of(w) for w in (240, 241, 255, 256, 511, 512, 4700)] == [273, 512, 512, 256, 256, 128, 16]


# ---- D03: the four calibrations and the ROM table ----------------------------------------------------------------------
def test_calibrations():
  """The stock-equal images and everything of R-S1 that is ruled, typed; R-S1's rows from v6_rows.json, read here on its own (they are not frozen). So are
  D20's rate row. Run once per row set (V6_ROW_SET)."""
  assert C.AXIS6 == (40, 80, 90, 120, 160, 240) and C.RECIP6 == (1638, 6552, 2184, 1638, 819)
  assert C.STK6 == (1724, 1379, 1120, 346, 345, 345)
  assert C.STOCK_LIM_VALS == (1724, 1724, 1552, 1379, 862, 862, 862, 862, 862)
  rows = json.load(open(os.path.join(os.path.dirname(HERE), "v6_rows.json")))
  r = rows["sets"][os.environ.get("V6_ROW_SET", rows["default"])]
  assert list(C.ROM_R_VALS) == r["rom"]
  s0 = {"stage": 0, "ceil_floor": 862, "ceil6": [1724, 1379, 1120, 346, 345, 345], "rl6": [5296] * 6, "v_end": r["raise_ends_raw"], "tc_wa": 0x7FFF, "tc_wv": 80}      # word 16: D20's pace_k is out (19), k18 keeps the end of the raise and the largest table word there (553)
  want = {"K-S0": dict(s0, raise_mask=0, rom_variant=0, lim_max=1724), "R-S0": dict(s0, raise_mask=0x7FE, rom_variant=1, lim_max=max(r["rom"])),
          "R-S1": {"raise_mask": 0x7FE, "stage": 1, "rom_variant": 1, "ceil_floor": 862, "ceil6": r["ceil6"],
                   "rl6": [c * 5296 // 909 + (C.V6_IMAGE_NO if k == 0 else 0) for k, c in enumerate(rows["rate"]["counts"])],      # the image number stands in the 20 km/h word
                    "v_end": r["raise_ends_raw"], "lim_max": max(r["rom"]), "tc_wa": 48, "tc_wv": 97}}      # tc_wv 97: the runaway count acts from 48.5 km/h
  assert set(C.V6_CALS) == set(want) == set(NAMES)
  for name, w in want.items():
    assert C.v6_cal(name)[1] == w == C.cal6_fields(blobs(name)[2]), name


def test_r_s1_over_stock_and_under_its_rom():
  """What any row set must hold: at or above the stock ceiling at every raw speed, at or under 1728 u (D08a 9), at or under its own ROM line but from
  table_rules_from_raw up; the table at or above stock. Planted: the table's 50 km/h word 10 under the row there."""
  def under(vals):
    return [v for v in V if C.rom_line_fw(C.ROM_R_AXIS, vals, v) < C.cal_row_v6("R-S1", v)]
  first = C.V6_ROW_SETS[C.V6_ROW_SET]["table_rules_from_raw"]
  assert all(first is not None and v >= first for v in under(C.ROM_R_VALS)) and C.V6_ROM_EXCEED["R-S1"][0] == tuple(under(C.ROM_R_VALS))
  assert all(C.rom_limit_fw(v, 1) >= C.stock_limit_fw(v) for v in V)
  k = C.ROM_R_AXIS.index(100)
  assert 100 in under(C.ROM_R_VALS[:k] + (C.cal_row_v6("R-S1", 100) - 10,) + C.ROM_R_VALS[k + 1:])
  # D08a section 9's 1728 u, or a set marked test_only up to what the release brings to 0 in 216 ticks (9 a tick, 581). Whether such an image is for a car is the gate's
  # question (REVIEW_cure.md section Q), not this one's: v6_for_car refuses it here
  top = 1728 if not C.V6_ROW_SETS[C.V6_ROW_SET]["test_only"] else 9 * 216
  assert all(C.cal_row_v6("R-S0", v) <= C.cal_row_v6("R-S1", v) <= top for v in V) and (top == 1728 or not C.v6_for_car("R-S1"))


def test_the_clamp_row_comes_with_its_row_set():
  """A set may bring a clamp row; only the raised image takes it. Lower or equal at every speed, and V6-B5's step rule holds. The file named for V5.2 is V5.2's
  own row, which is the source's: every word equal. Planted: one word 1 higher, and 1 lower."""
  base = CS.load(C.V6_MAIN_SOURCE)["clamp_row"]
  row = C.v6_cal("R-S1")[0]["clamp_row"]
  assert list(C.v6_cal("K-S0")[0]["clamp_row"]) == list(C.v6_cal("R-S0")[0]["clamp_row"]) == list(base)
  given = C.V6_ROW_SETS[C.V6_ROW_SET]["clamp_row"]
  same = given is None or given["file"] == "clamp_row_v52.json"
  fits = lambda x: list(x) == list(base) if same else list(x) != list(base) and all(a <= b for a, b in zip(x, base))  # noqa: E731
  assert fits(row) and not fits([x + (v == 599) for v, x in enumerate(base)]) and (not same or not fits([x - (v == 599) for v, x in enumerate(base)]))
  assert C.clamp_step_fail(C.v6_cal("R-S1")[0]) is None and C.clamp_floor_ok(C.v6_cal("R-S1")[0])


def test_d03_s0_stock_equal_every_speed():
  """D03 7 (1): with each image's own ROM word as L (the firmware's exact line), dlim is row(v) and never above the
  firmware's stock word; the gap stock_limit_fw - dlim is the Q15 rounding (stock_limit_fw - stock_limit, 0 or 1) plus
  the floor-form gap (stock_limit - dlim, 0 or 1), 2 exactly at S0_GAP2 (14 speeds); K-S0 and R-S0 give the same dlim:
  through the reference's d_limit_v6 itself (R-S0 raised, K-S0 not)."""
  out = {}
  for name in ("K-S0", "R-S0"):
    ref = ref6(name)
    poke_state(ref, set_id=5, c6_ok=1, ginv=(1 << 24) // 344)
    assert bool(ref.raised()) == (name == "R-S0")
    row = []
    for v in V:
      ref.mem.wr(C.STOCK_LIM, "s16", C.rom_limit_fw(v, C.V6_CALS[name]["rom_variant"]))
      dl, _ = ref.d_limit_v6(v)
      assert dl == C.cal_row_v6(name, v), (name, v)
      assert 0 <= C.stock_limit_fw(v) - C.stock_limit(v) <= 1 and 0 <= C.stock_limit(v) - dl <= 1, (name, v)
      row.append(dl)
    out[name] = row
  assert out["K-S0"] == out["R-S0"]
  assert tuple(v for v in V if C.stock_limit_fw(v) - out["K-S0"][v] == 2) == C.S0_GAP2 and len(C.S0_GAP2) == 18


def test_rom_line_fw_is_the_firmware_arithmetic():
  """consts.rom_line_fw against an independent statement of 0x36068 / 0x35D14 (slope (dy << 15) divs dx, truncated
  toward zero; y0 +- floor(dx x |slope| / 2^15)) and against the builder's verify/rom_fullscale_v6.py line_stock (read
  from its source, so the two cannot drift): every v in -600..600 on the stock, R and every shipping table. It is the
  floor form or 1 u above it, above only on falling segments (57 stock speeds)."""
  import ast

  def divs(a, b):
    q = abs(a) // abs(b)
    return q if (a >= 0) == (b > 0) else -q

  def indep(ax, vals, v):
    v = max(-600, min(600, v))
    if v < ax[0]:
      return vals[0]
    for i in range(len(ax) - 1):
      if v < ax[i + 1]:
        sl = divs((vals[i + 1] - vals[i]) << 15 if vals[i + 1] >= vals[i] else -((vals[i] - vals[i + 1]) << 15),
                  ax[i + 1] - ax[i])
        st = ((v - ax[i]) * abs(sl)) >> 15
        return vals[i] + (st if sl >= 0 else -st)
    return vals[-1]
  vpath = os.path.join(os.path.dirname(os.path.dirname(HERE)), "verify", "rom_fullscale_v6.py")
  tree = ast.parse(open(vpath).read())
  fn = [n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == "line_stock"]
  ns = {}
  if fn:
    exec(compile(ast.Module(body=fn, type_ignores=[]), vpath, "exec"), ns)
  ax = C.STOCK_LIM_AXIS
  for vals in (C.STOCK_LIM_VALS, C.ROM_R_VALS, (2208, 862, 2208, 862, 1, 1, 2208, 1, 862)):
    for v in range(-600, 601):
      got = C.rom_line_fw(ax, vals, v)
      assert got == indep(ax, vals, v), (vals, v)
      if fn and v >= 0:
        assert got == ns["line_stock"](list(ax), list(vals), v), (vals, v)
  assert sum(C.stock_limit_fw(v) != C.stock_limit(v) for v in V) == 57
  assert all(0 <= C.rom_limit_fw(v, r) - C.rom_limit(v, r) <= 1 for v in V for r in (0, 1))


def test_d03_rom_and_cal_rows_every_speed():
  """D03 7 (4) on D19's table: the R ROM at or above stock; no image's row above its ROM at any raw speed; the ROM line rises nowhere but between the
  50 and 60 km/h knots (D01 as D19 amends it)."""
  r = [C.rom_limit_fw(v, 1) for v in V]
  assert all(r[v] >= C.stock_limit_fw(v) for v in V) and all(r[v] >= r[v + 1] for v in V[:-1] if not 100 <= v < 120)   # D01, D19 4
  C.d03_checks()


def test_d03_limiter_under_monitor_every_speed():
  """D03 7 (3): for every v and every monitor speed cell within 2 raw either side, the limiter row interp6(rl6, v) is at
  or under the monitor's code row read at the cell less 2 raw (MON6, the written-out form the monitor uses)."""
  for name in NAMES:
    rl = C.v6_cal(name)[1]["rl6"]
    for v in V:
      lim = C.interp6(rl, v)
      for c in range(v - 2, v + 3):
        assert lim <= A.mon6_row(min(max(c - 2, 0), 598)), (name, v, c)


def test_shipping_blocks():
  ids = set()
  for name in NAMES:
    cal, c6 = C.v6_cal(name)
    m, c53, b6 = blobs(name)
    assert len(b6) == 72 and C.cal6_check(b6) is None and C.cal6_fields(b6) == c6
    assert sum(struct.unpack(">36H", b6)) & 0xFFFF == 0
    cid = struct.unpack_from(">i", m, C.CAL_OFFSETS["cal_id"][0])[0]
    assert cid == C.cal_id_of(m, c53, b6) != C.cal_id_of(m, c53)
    ids.add(cid)
    assert cal["rl_release_d"] == 8 and cal["spd_axis"] == list(C.SPD_AXIS_CODE)     # not AXIS6 (D19)
    assert c53[4:6].hex() == "00be" and c53[6:8] == blobs("K-S0")[1][6:8]      # form A: without V5.3's U, F, V and A; since image 5 the stock-equal images too (V6_S0_MAIN)
  assert len(ids) == len(NAMES)


def test_cal_id_moves_with_every_cal6_field():
  cal, c6 = C.v6_cal(HI)
  base = C.serialise_cal(cal)
  off = C.CAL_OFFSETS["cal_id"][0]
  for k, v in (("stage", 1), ("ceil6", [1944, 1720, 1247, 1078, 862, 861]),
               ("rl6", [10486, 7865, 5534, 5534, 5296, 5296]), ("v_end", 211), ("lim_max", 2207), ("tc_wa", 127), ("tc_wv", 81)):
    b = C.serialise_cal(dict(cal, _cal6=dict(c6, **{k: v})))
    assert struct.unpack_from(">i", b, off) != struct.unpack_from(">i", base, off), k
  b = C.serialise_cal(dict(cal, _cal6=dict(c6, raise_mask=0, tc_wa=0x7FFF)))      # not raised: only with the neutral words
  assert struct.unpack_from(">i", b, off) != struct.unpack_from(">i", C.serialise_cal(dict(cal, _cal6=dict(c6, tc_wa=0x7FFF))), off)
  for k, v in (("raise_mask", 0x7FF), ("raise_mask", 0xFFE), ("ceil_floor", 863), ("ceil_floor", 861)):      # sets 0 and 11 do not exist; the code does not read the floor
    with pytest.raises(ValueError):
      C.serialise_cal(dict(cal, _cal6=dict(c6, **{k: v})))


def test_cal6_rules_refuse_each_violation():
  ok = C.v6_cal(HI)[1]
  bad = [dict(raise_mask=0x7FF), dict(raise_mask=0x800), dict(stage=3), dict(rom_variant=2), dict(ceil_floor=0),
         dict(ceil_floor=2209), dict(ceil6=[2209, 1720, 1247, 1078, 862, 862]), dict(ceil6=[2208, 1720, 1247, 1078, 862, 0]),
         dict(rl6=[12819, 7865, 5534, 5534, 5296, 5296]), dict(rl6=[10487, 7865, 5534, 5534, 5296, 5295]),
         dict(rl6=[10487, 7865, 5534, 5535, 5296, 5296]), dict(rl6=[7000, 7865, 5534, 5534, 5296, 5296]), dict(rl6=[10487, 9032, 5534, 5534, 5296, 5296]),
         dict(v_end=119), dict(v_end=591), dict(lim_max=1723), dict(lim_max=2209), dict(tc_wa=31), dict(tc_wa=128), dict(tc_wa=0x7FFE), dict(tc_wa=0x8000), dict(tc_wv=69), dict(tc_wv=601)]
  for d in bad:
    with pytest.raises(ValueError):
      C.validate_cal6(dict(ok, **d))
  # the run-time check: each word's rule broken once with the sum kept valid (the block re-summed)
  for k, (lo, span) in enumerate(C.CAL6_RULES):
    if k == 2:
      continue
    w = C.cal6_words(ok)
    if k == 0:
      w[0] ^= 1
    elif k == 1:
      w[1] = (0x0020 << 16) | 0x0020          # complement wrong
    elif k == C.CAL6_W_TCWA:
      w[k] = (31 << 16) | 80
    elif k == C.CAL6_W_LIM:
      w[k] = (119 << 16) | 2208                # the word: v_end 120..590, lim_max 1724..2208
    elif k <= 10:
      w[k] = (lo + span + 1) & 0xFFFFFFFF
    else:
      w[k] = w[k - 1] + 1                      # above the previous word (rl6 must not rise)
    w[2] &= 0xFFFF0000
    w[2] |= (-sum((x >> 16) + (x & 0xFFFF) for x in w)) & 0xFFFF
    assert C.cal6_check(C.cal6_bytes(w)) == k, k
  for x, good in (((32 << 16) | 80, 1), ((0x7FFF << 16) | 600, 1), ((31 << 16) | 80, 0), ((0x8000 << 16) | 80, 0), ((48 << 16) | 70, 1), ((48 << 16) | 69, 0), ((48 << 16) | 601, 0)):
    w = C.cal6_words(ok)
    w[17] = x
    w[2] &= 0xFFFF0000
    w[2] |= (-sum((y >> 16) + (y & 0xFFFF) for y in w)) & 0xFFFF
    assert C.cal6_check(C.cal6_bytes(w)) == (None if good else 17), hex(x)
  for x, good in (((120 << 16) | 1724, 1), ((590 << 16) | 2208, 1), ((119 << 16) | 2208, 0), ((591 << 16) | 2208, 0), ((210 << 16) | 1723, 0), ((210 << 16) | 2209, 0)):
    w = C.cal6_words(ok)
    w[16] = x
    w[2] &= 0xFFFF0000
    w[2] |= (-sum((y >> 16) + (y & 0xFFFF) for y in w)) & 0xFFFF
    assert C.cal6_check(C.cal6_bytes(w)) == (None if good else 16), hex(x)


def test_cal6_rule_table_form_equals_the_rules():
  """The (lo, span) table the cave reads (gen CAL6_RULES_INIT) with its special case (rl6 order) decides as the rules."""
  rng = random.Random(6)
  ok = C.cal6_words(C.v6_cal("R-S1")[1])
  edges = [0, 1, 2, 80, 81, 1023, 1024, 1025, 2207, 2208, 2209, 5295, 5296, 5297, 12818, 12819, 0x7FFFFFFF, 0x80000000,
           0xFFFFFFFF, C.CAL6_MAGIC]
  for k in range(3, 16):                         # word 16 (v_end, lim_max) is two halves like word 17: its edges are in the test above
    lo, span = C.CAL6_RULES[k]
    for x in edges + [rng.getrandbits(32) for _ in range(300)] + [rng.randrange(0, 14000) for _ in range(300)]:
      w = list(ok)
      w[k] = x
      by_table = ((x - lo) & 0xFFFFFFFF) <= span and (k <= 10 or C.wrap32(x) <= C.wrap32(w[k - 1]))
      fails = C.cal6_check(C.cal6_bytes(w))
      assert (fails != k) == by_table, (k, x, fails)


# ---- V6-B5 ------------------------------------------------------------------------------------------------------------
def test_validate_cal_v6_rules():
  cal, _ = C.v6_cal(HI)
  C.validate_cal(cal)
  for over in (dict(rl_release_d=4), dict(law_stock_n=135), dict(cap_a=75201)):
    with pytest.raises(ValueError):
      C.validate_cal_v6(dict(cal, **over))
  C.validate_cal_v6(dict(cal, law_stock_n=134))
  ax = list(cal["spd_axis"])
  ax[3] = 121
  with pytest.raises(ValueError):
    C.validate_cal_v6(dict(cal, spd_axis=ax))
  row = list(cal["clamp_row"])
  row[300] = row[296] + 1                      # the clamp row rising within the monitor's 4-raw lag
  with pytest.raises(ValueError, match="step rule"):
    C.validate_cal_v6(dict(cal, clamp_row=row))


def test_step_rule_two_sided_form_refuses_shipped_rows():
  """question Q-STEP: the spec's |E_zero(v) - E_zero(v')| <= 120 for |v - v'| <= 4 refuses r9g's clamp row (150
  speeds, worst 15521 A between v 45 and 49); the rule implemented (E_zero non-increasing over the 0..4 raw lag, what N3
  uses) accepts it."""
  cal = CS.load(C.V6_MAIN_SOURCE)
  ez = [C.e_zero(cal, v) for v in V]
  nb = lambda v: range(max(0, v - 4), min(600, v + 4) + 1)  # noqa: E731
  bad = [v for v in V if any(abs(ez[v] - ez[w]) > 120 for w in nb(v))]
  assert len(bad) == 150 and max(abs(ez[v] - ez[w]) for v in V for w in nb(v)) == 15521
  assert C.clamp_step_fail(cal) is None


# ---- V6-C0 and N5 (a), (b) --------------------------------------------------------------------------------------------
def test_interp6_knots_and_segments():
  tab = [100, 300, 300, 50, 50, 10]       # rising, flat, falling, flat, falling, at raw 40 80 90 120 160 240; flat below 40
  for v, want in ((0, 100), (1, 100), (39, 100), (40, 100), (41, 100 + (200 * 1 * 1638 >> 16)), (79, 100 + (200 * 39 * 1638 >> 16)), (80, 300), (89, 300),
                  (90, 300), (91, 50 + (250 * 29 * 2184 >> 16)), (119, 50 + (250 * 1 * 2184 >> 16)), (120, 50), (160, 50),
                  (161, 10 + (40 * 79 * 819 >> 16)), (239, 10 + (40 * 1 * 819 >> 16)), (240, 10), (600, 10)):
    assert C.interp6(tab, v) == want, v


def test_stock_and_monitor_rows_are_the_old_functions():
  """Moving the knots changes the monitor row by at most 1 q10 unit (0.2 counts/s) and the stock row by at most 1 u, never upward: both against the same rows typed on D19's axis, 0 20 40 50 60 80 km/h."""
  def old(t, v):
    ax = (0, 40, 80, 100, 120, 160)
    if v >= 160:
      return t[5]
    i = max(k for k in range(5) if ax[k] <= v)
    rq = 65536 // (ax[i + 1] - ax[i])
    return t[i] if v == ax[i] or t[i] == t[i + 1] else t[i + 1] + ((t[i] - t[i + 1]) * ((ax[i + 1] - v) * rq) >> 16)
  for v in V:
    assert 0 <= old((1724, 1724, 1379, 862, 862, 862), v) - max(C.interp6(C.STK6, v), C.STK_FLOOR) <= 1, v
    assert abs(C.interp6(C.MON6, v) - old((12818, 12818, 9031, 7283, 5535, 5296), v)) <= 1 and C.interp6(C.MON6, v) == A.mon6_row(v), v


def ref_axis6():
  """TEST ONLY: a reference whose main block has AXIS6 / RECIP6 as its axis words, to compare interp6 with interp_floor on D19's axis (an image keeps
  SPD_AXIS_CODE there, and validate_cal_v6 refuses anything else)."""
  m = bytearray(blobs("R-S1")[0])
  for f, vals in (("spd_axis", C.AXIS6), ("spd_recip_q16", C.RECIP6)):
    struct.pack_into(f">{len(vals)}i", m, C.CAL_OFFSETS[f][0], *vals)
  return ref6("R-S1", main=bytes(m))


def interp_floor_ref(ref, tab, v):
  """AngleRef.interp_floor itself, on a code table at the calibration's knots; ref is ref_axis6(), whose main block carries AXIS6."""
  C.CODE_TABLES["_n5"] = tuple(tab)
  try:
    return ref.interp_floor("_n5", v)
  finally:
    del C.CODE_TABLES["_n5"]


def v6_tables():
  out = [C.STK6, C.MON6]
  for name in NAMES:
    c6 = C.v6_cal(name)[1]
    out += [c6["ceil6"], c6["rl6"]]
  return out


def test_n5a_interp6_is_interp_floor_on_every_v6_table():
  ref = ref_axis6()
  assert [ref.cal.s32("spd_axis", i) for i in range(6)] == list(C.AXIS6)
  assert [ref.cal.s32("spd_recip_q16", i) for i in range(5)] == list(C.RECIP6)
  for tab in v6_tables():
    for v in V:
      assert C.interp6(tab, v) == (interp_floor_ref(ref, tab, v) if v >= C.AXIS6[0] else tab[0]), (tab, v)      # interp_floor has no flat start


def np_interp6(tabs, v):
  if v < C.AXIS6[0]:
    return tabs[:, 0].copy()
  if v >= C.AXIS6[5]:
    return tabs[:, 5].copy()
  i = int(np.searchsorted(C.AXIS6, v, side="right") - 1)
  a0, a1, rq = C.AXIS6[i], C.AXIS6[i + 1], C.RECIP6[i]
  y0, y1 = tabs[:, i], tabs[:, i + 1]
  if v == a0:
    return y0.copy()
  return np.where(y1 >= y0, y0 + (((y1 - y0) * ((v - a0) * rq)) >> 16), y1 + (((y0 - y1) * ((a1 - v) * rq)) >> 16))


def np_interp_floor(tabs, v):
  """interp_floor's text (with its saturation) vectorised, on AXIS6 / RECIP6 read as a calibration's words."""
  ax, rc = C.AXIS6, C.RECIP6
  for i in range(5):
    if v < ax[i + 1]:
      y0, y1 = tabs[:, i], tabs[:, i + 1]
      if v == ax[i]:
        return y0.copy()
      fr = np.clip((v - ax[i]) * rc[i], 0, 65536)
      ff = np.clip((ax[i + 1] - v) * rc[i], 0, 65536)
      return np.where(y1 >= y0, y0 + (((y1 - y0) * fr) >> 16), y1 + (((y0 - y1) * ff) >> 16))
  return tabs[:, 5].copy()


def test_n5a_random_tables_12m_pairs():
  """D05's random-table run: 20,008 random tables x 561 speeds from the first knot up = 11,224,488 pairs, 0 differences. The vectorised
  interp_floor is first checked against AngleRef.interp_floor itself on 40 of them."""
  rng = np.random.default_rng(605)
  n = 20008
  tabs = np.concatenate([rng.integers(0, 12819, (n // 2, 6)), rng.integers(1, 2209, (n - n // 2, 6))]).astype(np.int64)
  ref = ref_axis6()
  for t in tabs[:40]:
    tl = [int(x) for x in t]
    for v in V[C.AXIS6[0]:]:
      assert int(np_interp_floor(t[None, :], v)[0]) == interp_floor_ref(ref, tl, v) == C.interp6(tl, v)
  pairs = 0
  for v in V[C.AXIS6[0]:]:
    assert np.array_equal(np_interp6(tabs, v), np_interp_floor(tabs, v)), v
    pairs += len(tabs)
  assert pairs == 11224488


def test_n5b_written_out_mon6_row():
  for v in V:
    assert A.mon6_row(v) == C.interp6(C.MON6, v), v


# ---- N2: the monitor over the limiter ---------------------------------------------------------------------------------
def test_n2_interp6_monotone_in_each_table_entry():
  """interp6 is non-decreasing in every table entry: on each segment the added term floor(d x f / 2^16) (f < 2^16 the
  fraction) moves by 0 or 1 when d moves by 1, for every d in 0..12818 and every f the segments form; at y0 == y1 both
  branches give y0. So a pointwise-lower table interpolates lower at every v (N2 needs rl6 <= MON6 only)."""
  d = np.arange(0, 12819, dtype=np.int64)
  fs = set()
  for i in range(5):
    a0, a1, rq = C.AXIS6[i], C.AXIS6[i + 1], C.RECIP6[i]
    for v in range(a0 + 1, a1):
      fs.add((v - a0) * rq)
      fs.add((a1 - v) * rq)
  for f in sorted(fs):
    assert f < 65536
    g = (d * f) >> 16
    assert np.all(np.diff(g) >= 0) and np.all(np.diff(g) <= 1), f
  rng = random.Random(62)
  for _ in range(2000):                        # random valid rl6 rows never interpolate above MON6
    row = []
    for k in range(6):
      row.append(rng.randint(C.RL_Q10_MAX, min(C.MON6[k], row[-1] if row else C.MON6[0])))
    C.validate_cal6(dict(C.v6_cal(HI)[1], rl6=row))
    for v in range(0, 601, 3):
      assert C.interp6(row, v) <= C.interp6(C.MON6, v)


def test_n2_enumeration():
  """For v 0..600, speed cell c in v-2..v+2, G 64..4096 (rl6 = MON6, the largest valid row):
  max(1, (min(interp6(MON6, v), 12818) x GINV) >> 24) x G <= interp6(MON6, sat(c - 2, 0, 598))."""
  G = np.arange(C.MON_G_MIN, C.MON_G_MAX + 1, dtype=np.int64)
  ginv = (1 << 24) // G
  row = [C.interp6(C.MON6, v) for v in V]
  n = 0
  for v in V:
    worst = int((np.maximum(1, (min(row[v], C.RL6_CAP) * ginv) >> 24) * G).max())
    for c in range(v - 2, v + 3):
      assert worst <= row[min(max(c - 2, 0), 598)], (v, c, worst)
      n += len(G)
  assert n == 601 * 5 * 4033


# ---- N1: release ------------------------------------------------------------------------------------------------------
def rr_of(g, d):
  """rl_rel_slot at d units a tick: d x GINV rounded up at 2^14 (V6-C2)."""
  return (d * ((1 << 24) // g) + (1 << 14) - 1) >> 14


def fast(m):
  return m > 1728 << 10


def n1_worst(step, over=lambda m: m > 1728 << 10):
  """Longest release over every G and every |slot| with |slot| x G <= 2376 << 10: 8 a tick, `step` where over(|slot| x G)."""
  worst = 0
  for g in range(C.MON_G_MIN, C.MON_G_MAX + 1):
    s_ = np.arange(1, min((C.REL_T3_MAX << 10) // g, 32768) + 1, dtype=np.int64)
    worst = max(worst, int((-(-s_ // np.where(over(s_ * g), rr_of(g, step), rr_of(g, 8)))).max()))
  return worst


def test_n1_every_slot():
  """N1 as D08a states it: at most 216 ticks for every slot, up to 9 x 216 = 1944 u since the step is 9 (581: largest ceiling 1850, table word 1887). Planted: step 8
  does not hold it, nor does step 9 from 1945 u, nor the compare on the shifted product."""
  assert C.CAL_BOUNDS["g_min"][0] >= C.MON_G_MIN and C.CAL_BOUNDS["g_max"][1] <= C.MON_G_MAX
  assert C.REL_FAST_D == 9 and C.REL_T3_MAX == 1944 >= max(max(C.ROM_R_VALS), max(C.v6_cal("R-S1")[1]["ceil6"]))
  assert n1_worst(9) == C.REL_TICKS_MAX == 216
  assert n1_worst(8) > 216 and -(-1945 // 9) == 217
  assert n1_worst(9, lambda m: (m >> 10) > 1728) > 216


def release_ticks(h, speed):
  n = 0
  while h.ref.mem.rd(C.SLOT, "s16") != 0:
    o = h.tick(C.MODE_STANDBY, 0, speed_raw=speed, m_rel=0, m_abs=0, sas16=0)
    assert o["reason"] != C.R_SLEW
    n += 1
    assert n < 400
  return n


@pytest.mark.parametrize("name", ["R-S1", HI])
def test_release_tier_speed_ramp(name):
  """The release (V6-C2): steering at the ceiling while the speed ramps 120 -> 10 km/h and back (1 raw a tick, faster
  than stock's slew), released at points along the way: never more than 216 ticks to zero."""
  speeds = list(range(240, 19, -1)) + list(range(20, 241))
  worst = 0
  for cut in range(0, len(speeds), 23):
    h = H(name)
    h.engage(speeds[0], n=40)
    for v in speeds[:cut]:
      if h.tick(C.MODE_DRIVE, 300, speed_raw=v, m_rel=0, m_abs=0, sas16=0)["reason"] != STEER:
        break
    n = release_ticks(h, speeds[min(cut, len(speeds) - 1)])
    worst = max(worst, n)
    assert n <= C.REL_TICKS_MAX, (cut, n)
  assert worst > 150                         # the ramp did reach large slots


def test_release_one_flipped_bit_does_nothing():
  """D08a: from rel_x 0 no single flipped bit starts the fast step (only the value 3 does): the release is tick for tick the one without the flip."""
  def run(poke):
    h = H("R-S1")
    h.engage(20, n=300)
    assert h.st("rel_x") == 0
    h.ref.set("rel_x", poke)
    return release_ticks(h, 20)
  base = run(0)
  assert 150 < base <= 216 and all(run(1 << b) == base for b in range(8)) and run(3) < base


def watch_rel(h, seen):
  real = h.ref.g_ok_v6

  def checked():
    was, s, g = h.st("rel_x"), h.st("slot_consumed"), h.ref.rd(C.G_ADDR, "s16")
    if not real():
      return False
    x = h.st("rel_x")
    assert x == (0 if s == 0 else 3 if fast(abs(s) * g) else was), (s, g, was, x)
    if h.st("rl_rel_slot") != 0:
      assert h.st("rl_rel_slot") == rr_of(g, 9 if x == 3 else 8)
    seen["fast" if x == 3 else "slow"] += 1
    return True
  h.ref.g_ok_v6 = checked


def test_release_bound_random_walks():
  """Property: random speed walks (+-1 raw a tick), random targets, the wheel held, every calibration; a release from
  any point never takes more than 216 ticks. D08a's invariant on every call: when g_ok_v6 accepts and |slot_consumed| x G > 1728 << 10, rel_x is 3 and the
  release step is 9's; it stays 3 until the slot is 0; at slot 0 it is 0."""
  rng = random.Random(611)
  seen = {"fast": 0, "slow": 0}
  for trial in range(24):
    name = (NAMES + (HI,))[trial % 4]
    h = H(name)
    watch_rel(h, seen)
    v = rng.randrange(0, 601 if name != HI else 12)         # only there do its ceiling and form A's law (feed-forward keyed as V5.2's) give a slot over 1728 u
    h.engage(v, n=5)
    tgt = 300 if name != HI else 2000
    for k in range(rng.randrange(50, 400) if name != HI else rng.randrange(330, 460)):      # the twin's torque needs the long way to over 1728 u
      v = min(600 if name != HI else 12, max(0, v + rng.choice((-1, 0, 1))))
      tgt = rng.choice((300, -300, 50, 0, 2000, -2000)) if k % 40 == 0 and (name != HI or k > 400) else tgt
      o = h.tick(C.MODE_DRIVE, tgt, speed_raw=v, m_rel=0, m_abs=0, sas16=0)
      if o["reason"] != STEER:
        break
    assert release_ticks(h, v) <= 216
  assert seen["fast"] > 100 and seen["slow"] > 100


# ---- V6-C1 -------------------------------------------------------------------------------------------------------------
def d_limit_spec(L, v, raised, c6, d_max):
  """V6-C1 from the text, independently. A stock word outside 1..the image's largest table word is damaged: V6's own copy of stock's row, never the raise (328); from
  v_end up the row is stock's again."""
  own = 1 <= L <= c6["lim_max"]
  L = L if own else 2208
  t = max(C.interp6(c6["ceil6"], v), 862) if raised and own and v < c6["v_end"] else max(C.interp6(C.STK6, v), 862)
  m = min(d_max, t)
  return min(m, L), L < m


@pytest.mark.parametrize("name", NAMES)
def test_c1_sweep(name):
  ref = ref6(name)
  cal, c6 = C.v6_cal(name)
  ginv = (1 << 24) // 344
  ref.set("ginv", ginv)
  for set_id in (5, *(s for s in range(C.SET_MAX + 1) if s != 5)):
    if set_id not in (0, 1, 5, 8, 10):
      continue                                            # the ends, the test car, the CX-9 and no set; every set in test_every_set_is_set_5
    for c6_ok in (0, 1):
      for L in (0, 1, 861, 862, 1724, c6["lim_max"], c6["lim_max"] + 1, 2208, 2209, -1):
        ref.mem.wr(C.STOCK_LIM, "s16", L)
        poke_state(ref, set_id=set_id, c6_ok=c6_ok, gh=C.Q16, law_latched=0, rl_hi=0, v6f=C.V6F_ON)      # no override: D20's hand cure has its own test; V6's switch on
        raised = 1 if (set_id and c6_ok and c6["raise_mask"] >> set_id & 1) else 0
        for v in V:
          ref.set("rl_slot", 7)
          got = ref.d_limit_v6(v)
          assert got == d_limit_spec(L, v, raised, c6, cal["d_max"]), (L, v, raised)
          assert ref.st("v6f") & 1 == raised
          lc = L if 1 <= L <= c6["lim_max"] else max(C.interp6(C.STK6, v), 862)
          assert 1 <= got[0] <= min(cal["d_max"], lc)                      # 8.4 P1a
          if not raised:
            assert got[0] <= max(C.interp6(C.STK6, v), 862) <= C.stock_limit(v)
          assert ref.st("rl_slot") == 7                    # D20 PLACEHOLDER: the raised rate is applied in taper_v6 (pace_k 0 here: never)
          if not C.v6_step(7):
            lim = min(cal["clamp_row"][v] * 16, cal["cap_a"])
            w = max(lim >> 4, 240)
            assert ref.st("env_k") == (C.env_k_of(w) if set_id else 0)
            if set_id:
              assert ref.st("env_z") == lim + w


def test_c1_the_raise_ends_at_v_end():
  """From v_end up the row is stock's. the ruled row is under the 862 u floor from about 105 km/h, so its v_end changes nothing there and the sweep cannot see it:
  shown with v_end moved to 75 km/h. One raw step below the raised row, at it the stock row."""
  c6 = dict(C.v6_cal("R-S1")[1], v_end=150)
  ref = ref6("R-S1", cal6=C.cal6_bytes(C.cal6_words(c6)))
  for v, raised in ((149, True), (150, False), (151, False), (205, False)):
    poke_state(ref, set_id=5, c6_ok=1, gh=C.Q16, law_latched=0, rl_hi=0, v6f=C.V6F_ON)
    ref.mem.wr(C.STOCK_LIM, "s16", C.rom_limit_fw(v, 1))
    assert ref.d_limit_v6(v)[0] == (C.interp6(c6["ceil6"], v) if raised else 862), v
    assert C.interp6(c6["ceil6"], v) > 862


def test_c1_envelope_widths():
  ref = ref6(HI)
  ref.set("set_id", 5)
  ref.envelope(240 * 16)
  assert ref.st("env_k") == 0                 # V6's switch off
  ref.set("v6f", C.V6F_ON)
  for w, k in ((240, 273), (241, 512), (255, 512), (256, 256), (511, 256), (512, 128), (4700, 16)):
    ref.envelope(w * 16)
    assert (ref.st("env_k"), ref.st("env_z")) == (k, w * 17)
  ref.envelope(100)                          # lim below 3840: w = 240
  assert (ref.st("env_k"), ref.st("env_z")) == (273, 340)
  for sid in range(C.SET_MAX + 1):           # every set there is, not the invalid one
    ref.set("set_id", sid)
    ref.envelope(5000)
    assert (ref.st("env_k") != 0) == (sid != 0), sid


# ---- V6-C2 -------------------------------------------------------------------------------------------------------------
def test_c2_release_step_and_rel_x():
  """V6-C2 (D08a) at both sides of the threshold, both signs, every value of rel_x: 0 at slot 0, 3 above 1728 u, else left; 9 a tick only at 3, 6 a tick (D19's slower fade) only at 4."""
  ref = ref6(HI)
  for g in (128, 200, 344, 768, 777, 1024):
    at = (1728 << 10) // g
    for slot in (0, 1, -5, at, -at, at + 1, -at - 1, 32767, -32768):
      for rx in range(256) if g == 344 else (0, 1, 2, 3, 4, 7, 0x43, 0xFF):
        ref.mem.wr(C.G_ADDR, "s16", g)
        poke_state(ref, rel_x=rx, slot_consumed=slot)
        assert ref.g_ok_v6()
        want = 0 if slot == 0 else 3 if min(abs(slot), 32767) * g > 1728 << 10 else rx
        assert ref.st("rel_x") == want, (g, slot, rx)
        assert ref.st("rl_rel_slot") == ((9 if want == 3 else 6 if want == 4 else 8) * ((1 << 24) // g) + 16383) >> 14
  ref.mem.wr(C.G_ADDR, "s16", 5000)          # out of g_min..g_max: g_ok fails first, nothing written
  poke_state(ref, rel_x=3, slot_consumed=0)
  assert not ref.g_ok_v6() and ref.st("rel_x") == 3


# ---- V6-C3 -------------------------------------------------------------------------------------------------------------
def mon_ref(name=HI, set_id=5, speed=100, theta16=0, p=0):
  ref = ref6(name)
  poke_state(ref, set_id=set_id, theta16=theta16, mon_slot=p, v6f=C.V6F_ON)      # V6's switch: on from 40 km/h; under it V5.2's law, no envelope and no twin
  ref.mem.wr(C.SPEED, "s16", speed)
  return ref


def test_c3_steps_at_the_row():
  vms = sorted(set(C.AXIS6) | {(a + b) // 2 for a, b in zip(C.AXIS6, C.AXIS6[1:])} | {598})
  for vm in vms:
    for cell in (vm + 2, vm + 1, vm + 3):   # the cell the monitor reads: vm = sat(cell - 2, 0, 598)
      expect_row = 5296                                    # V5.3's limit at every speed (V5.2's slew_ok runs first)
      for g in (64, 344, 4096):
        d = 5296 // g
        for p in (0, 37, -37):
          ref = mon_ref(speed=cell, p=p)
          for s in (p + d, p + d + 1, p - d, p - d - 1):
            if s == 0 or (0 < s <= p) or (p <= s < 0):
              continue
            assert ref.slew_ok_v6(s, g) == (min(abs(s - p), abs(s)) * g <= expect_row), (vm, cell, g, p, s)
  for cell in (-1, 0, 1, 2, 600, 601, 32767, -32768):
    ref = mon_ref(speed=cell)
    row = 5296
    assert ref.slew_ok_v6(row // 64, 64) and not ref.slew_ok_v6(row // 64 + 1, 64)


def test_c3_sets_and_g_range():
  for sid in range(C.SET_MAX + 1):
    ref = mon_ref(set_id=sid)
    assert ref.slew_ok_v6(C.MON_LIM // 64, 64) and not ref.slew_ok_v6(C.MON_LIM // 64 + 1, 64)
  for g, ok in ((63, False), (64, True), (4096, True), (4097, False)):
    ref = mon_ref()
    assert ref.slew_ok_v6(1, g) == ok and ref.slew_ok_v6(-1, g) == ok
  ref = mon_ref(p=50)
  ref.set("mon_cmp", 0)                      # the pair broken: only s == 0
  assert not ref.slew_ok_v6(10, 344) and ref.slew_ok_v6(0, 344)


def test_c3_twin():
  cal, _ = C.v6_cal(HI)
  for cell in (40, 82, 200, 600):
    vm = min(max(cell - 2, 80), 596)         # not under the switch's 40 km/h; the row read up to 4 raw later too, it rises past the end of the raise (k18, SEAM_LAG)
    lim = min(max(cal["clamp_row"][vm], cal["clamp_row"][vm + 4]) * 16, cal["cap_a"])
    z = lim + max(lim >> 4, 240)
    t_ref = -(-(z + 160) // 10)              # the smallest |theta16| with |theta16| x 10 >= z + 160
    for sgn in (1, -1):
      for t16, refused in ((t_ref, True), (t_ref - 1, False)):
        for ek, ez in ((None, None), (0, 0), (0xFFFF, 0x7FFFFFFF)):
          ref = mon_ref(speed=cell, theta16=-sgn * t16, p=0)
          if ek is not None:
            poke_state(ref, env_k=ek, env_z=ez)
          ref.set("v6f", 0)
          assert ref.slew_ok_v6(sgn, 344) and ref.st("v6f") == 0          # switch off: no twin at any angle
          ref.set("v6f", C.V6F_ON)
          assert ref.slew_ok_v6(sgn, 344) == (not refused), (cell, sgn, t16)   # outward: theta opposite to s
          assert bool(ref.st("v6f") & C.V6F_TWIN) == refused
      ref = mon_ref(speed=cell, theta16=sgn * (t_ref + 500), p=0)        # inward slot at any angle: allowed
      assert ref.slew_ok_v6(sgn, 344) and ref.st("v6f") & C.V6F_TWIN == 0
  ref = mon_ref(speed=40, theta16=-30000, p=0)                            # G out of range: refused, TWIN not flagged
  ref.set("v6f", 0)
  assert not ref.slew_ok_v6(1, 5000) and ref.st("v6f") == 0
  for sid in range(C.SET_MAX + 1):                                        # the twin on every set, not on the invalid one
    ref = mon_ref(set_id=sid, speed=40, theta16=-30000, p=0)
    assert ref.slew_ok_v6(1, 344) == (sid == 0) and bool(ref.st("v6f") & C.V6F_TWIN) == (sid != 0), sid


def test_c3_independent_of_axis_cal6_and_law_words():
  """The monitor reads no main-calibration word but clamp_row and cap_a, no cal6 word, no law word: verdicts unchanged
  with the axis, the reciprocals, the whole cal6 block and the law's words overwritten."""
  rng = random.Random(63)
  vecs = [(rng.choice((40, 82, 200, 600)), rng.randrange(-3000, 3000), rng.randrange(-200, 200),
           rng.randrange(-400, 400), rng.choice((64, 344, 4096))) for _ in range(400)]
  out = []
  for wreck in (False, True):
    res = []
    for cell, t16, p, s, g in vecs:
      ref = mon_ref(speed=cell, theta16=t16, p=p)
      if wreck:
        for i in range(6):
          struct.pack_into(">i", ref.cal.blob, C.CAL_OFFSETS["spd_axis"][0] + 4 * i, 7 * i + 3)
        for i in range(5):
          struct.pack_into(">i", ref.cal.blob, C.CAL_OFFSETS["spd_recip_q16"][0] + 4 * i, 99)
        ref.cal6[:] = bytes(C.CAL6_LENGTH)
        poke_state(ref, rl_slot=9999, rl_rel_slot=1, ginv=1, env_z=-5, env_k=3, rel_x=3, slot_consumed=1234, c6_ok=0)
      res.append(ref.slew_ok_v6(s, g))
    out.append(res)
  assert out[0] == out[1]


# ---- V6-C4 and N5 (c) ------------------------------------------------------------------------------------------------
THETA_A = 3 * (1 << 15) * C.A_PER_M16 + 160


def test_n5c_taper_v6_env0_is_taper():
  ref = ref6(HI)
  ref.set("env_k", 0)
  for env_z in (0, -1, 123456):
    ref.set("env_z", env_z)
    for th in list(range(-THETA_A, THETA_A + 1, 7)) + [-(1 << 31), (1 << 31) - 1, -(1 << 31) + 1]:
      assert ref.taper_v6(th) == ref.taper(th), th
  for th in range(-80000, 80001):              # every theta across the shipped taper words' zone, step 1
    assert ref.taper_v6(th) == ref.taper(th)


@pytest.mark.parametrize("deg", [10, 24, 24.1, 25.5, 25.6, 100, 470])
def test_c4_zone(deg):
  """theta across the zone: k2 monotone non-increasing in |theta|, 0 at and past E_zero, ZONE iff k2 < 65536, the
  result the lock taper and f left in env_w (rev 5, D10: f = k2 below 65536 else 65536, complemented for theta < 0), the zone at most 65536 / env_k wide and ending exactly at env_z."""
  ref = ref6(HI)
  poke_state(ref, set_id=5, v6f=C.V6F_ON)
  lim = int(deg * 160)
  ref.envelope(lim)
  ez, ek = ref.st("env_z"), ref.st("env_k")
  w = max(lim >> 4, 240)
  assert ez == lim + w and ek == C.env_k_of(w)
  prev = None
  for a in range(0, ez + 400):
    ks = []
    for th in (a, -a):
      ref.set("v6f", 0)
      ref.set("env_w", 0x12345678)
      ref.set("ang_f", th * 16)                             # the wheel at rest: no lead
      k = ref.taper_v6(th)
      k2 = 0 if a >= ez else min(65536, min(ez - a, 8192) * ek)
      # rev 5 (D10 V6-C9): the lock taper is returned; f = k2 (65536 when not in the zone) left in env_w
      assert k == ref.taper(th) and ref.st("env_w") == (k2 ^ 0xFFFFFFFF if th < 0 else k2)
      assert bool(ref.st("v6f") & C.V6F_ZONE) == (k2 < 65536)
      if a >= ez:
        assert k2 == 0
      ks.append(k2)
    assert ks[0] == ks[1]
    if prev is not None:
      assert ks[0] <= prev
    prev = ks[0]
  first_zone = min(a for a in range(ez + 1) if (0 if a >= ez else min(65536, min(ez - a, 8192) * ek)) < 65536)
  assert ez - first_zone <= -(-65536 // ek)


def test_c4_corrupt_envelope_words_stay_in_range():
  ref = ref6(HI)
  for ez in (-(1 << 31), -1, 0, 1, (1 << 31) - 1):
    for ek in (0, 1, 273, 512, 0xFFFF):
      poke_state(ref, env_z=ez, env_k=ek)
      for th in (0, 1, -1, 5000, -(1 << 31), (1 << 31) - 1):
        assert 0 <= ref.taper_v6(th) <= 65536


def zone_run(rig, n_hold=400, v0=120, v1=300, tgt=1000):
  """A target past the clamp (1000 = 100 deg; the clamp is 50.5 deg at 60 km/h) held at v0: the reference parks at
  the clamp edge, where the envelope still gives full output (env_z - 65536 / env_k >= the clamp); then the speed
  rising 1 raw every 2 ticks to v1: the clamp row falls under the held angle and the angle enters the zone."""
  rows = rig.run(n_hold, mode="D", tgt=tgt, speed=v0)
  for v in range(v0, v1):
    rows += rig.run(2, mode="D", tgt=tgt, speed=v)
  return rows


def watched(rig):
  """V6's flags after every tick of rig from here on (the state itself is cleared when page LIMIT is sent)"""
  flags, tick = [], rig.tick

  def kept(**kw):
    o = tick(**kw)
    flags.append(rig.st("v6f"))
    return o
  rig.tick = kept
  return flags


def test_c4_zone_in_a_run_no_twin_no_slew():
  rig = Rig6(HI)
  rig.engage(speed=120, tgt=100)
  flags = watched(rig)                       # read on every tick: until lately this test looked only at the state after the last one
  assert all(o["reason"] != C.R_SLEW for o in zone_run(rig))
  assert not any(f & C.V6F_TWIN for f in flags) and sum(bool(f & C.V6F_ZONE) for f in flags) > 100
  end = 2 * (C.v6_cal(HI)[1]["v_end"] + C.SEAM_OFF - 120)
  assert not flags[-1] & C.V6F_ON and all(f & C.V6F_ON for f in flags[:400 + end])      # V6 goes off 5 km/h past the end of the raise


# ---- V6-C5 -------------------------------------------------------------------------------------------------------------
def scrub_pass(ref, n=18):
  for _ in range(n):
    ref.scrub6()


def test_c5_clean_pass_and_ix_corruption():
  ref = ref6(HI)
  ref.stage_magic()
  assert ref.st("c6_ok") == 0
  for k in range(17):
    ref.scrub6()
    assert ref.st("c6_ok") == 0 and ref.st("c6_ix") == k + 1
  ref.scrub6()
  assert (ref.st("c6_ok"), ref.st("c6_ix"), ref.st("c6_acc")) == (1, 0, 0)
  for bad in (18, 255):
    ref.set("c6_ix", bad)
    ref.scrub6()
    assert (ref.st("c6_ok"), ref.st("c6_ix"), ref.st("c6_acc")) == (0, 0, 0)
    scrub_pass(ref)
    assert ref.st("c6_ok") == 1


def test_c5_every_bit_flip():
  """Each of the 512 cal6 bits flipped once, at a random phase of the scan: c6_ok 0 within two passes (one when the
  flip lands ahead of the scan; question Q-SCRUB), the ceiling back on the stock line; the block restored: c6_ok 1
  within the next two passes. scrub6 has no CAL_INVALID path."""
  rng = random.Random(65)
  worst = 0
  for bit in range(512):
    ref = ref6(HI)
    ref.stage_magic()
    poke_state(ref, set_id=5, ginv=(1 << 24) // 344)
    ref.mem.wr(C.STOCK_LIM, "s16", 2208)
    scrub_pass(ref)
    assert ref.st("c6_ok") == 1
    for _ in range(rng.randrange(16)):
      ref.scrub6()
    ref.cal6[bit >> 3] ^= 0x80 >> (bit & 7)
    n = 0
    while ref.st("c6_ok") == 1:
      ref.scrub6()
      n += 1
      assert n <= 32, bit
    worst = max(worst, n)
    assert not ref.raised()
    for v in (0, 60, 100, 300):
      assert ref.d_limit_v6(v)[0] == max(C.interp6(C.STK6, v), 862)
    ref.cal6[bit >> 3] ^= 0x80 >> (bit & 7)
    n = 0
    while ref.st("c6_ok") != 1:
      ref.scrub6()
      n += 1
      assert n <= 32
  assert 16 < worst <= 32


def test_c5_in_the_tick_no_stand_down():
  """cal6 erased under a steering run on a qualified set: the run goes on (no CAL_INVALID, no fault, cal_state 1),
  the ceiling and slew back on the stock line within the pass time."""
  rig = Rig6(HI)
  rig.engage(speed=40, tgt=200)
  assert rig.st("c6_ok") == 1 and rig.ref.raised()
  rig.ref.cal6[:] = b"\xff" * C.CAL6_LENGTH                      # 72 bytes since D19
  for k in range(60):
    o = rig.tick(mode="D", tgt=200, speed=40)
    assert o["reason"] == STEER and rig.st("cal_state") == 1 and rig.st("fault") == 0
  assert rig.st("c6_ok") == 0 and not rig.ref.raised()


# ---- invalid set, invalid cal6: stock-equal -------------------------------------------------------------
def run_ladder(rig, cells=None):
  out = []
  try:
    rig.engage(speed=60, tgt=100, cells=cells)
  except AssertionError:
    assert cells is not None                  # an invalid set word: the cave never steers (STOCK_INHIBIT)
  for k in range(500):
    tgt = (300, -300, 900, 0, -50)[(k // 100) % 5]
    o = rig.tick(mode="D", tgt=tgt, speed=60 + (k // 5) % 200, cells=cells)
    out.append((o["reason"], o["slot"]))
  for k in range(60):
    o = rig.tick(mode="S", speed=200, cells=cells)
    out.append((o["reason"], o["slot"]))
  return out


@pytest.mark.parametrize("cells", [T.COND["G"], {"set_raw": 0}])
def test_an_invalid_set_is_stock_equal(cells):
  """T-HI (raised ROM) on an invalid set (11, 0): the same slots tick for tick as R-S0 on that set,
  whose ceiling and slew are the stock line (the raised rows unused, envelope off, monitor at MON_LIM)."""
  assert run_ladder(Rig6(HI), cells) == run_ladder(Rig6("R-S0", cal53=blobs(HI)[1]), cells)      # the same enable word: form A switches off V5.3's U, F, V and A


@pytest.mark.parametrize("name", [HI, "R-S1"])
def test_every_set_is_set_5(name):
  """Every platform has the authority of set 5 (owner, 2026-12-27): on the same inputs each of the ten sets gives set 5's slots tick for tick, raised.
  The set-0 run differs, so the ladder does reach the raise."""
  def run(s):
    rig = Rig6(name)
    out = run_ladder(rig, T.set_cells(s))
    return out, rig.st("set_id"), rig.ref.raised_code()
  want = run(5)
  assert max(abs(slot) for _, slot in want[0]) > 0 and want[1:] == (5, 1)
  for sid in range(1, C.SET_MAX + 1):
    assert run(sid) == (want[0], sid, 1), sid
  ref = ref6(name)
  poke_state(ref, set_id=0, c6_ok=1)
  assert not ref.raised_code() and not ref.raised()


@pytest.mark.parametrize("wreck", ["erased", "rule", "sum"])
def test_invalid_cal6_is_stock_equal_no_stand_down(wreck):
  """An invalid cal6 block on T-HI (qualified set 5): the slots equal those of a valid block with raise_mask 0 (the
  stock line in code) tick for tick; no CAL_INVALID, no fault."""
  m, c53, b6 = blobs(HI)
  w = list(struct.unpack(">18I", b6))
  if wreck == "erased":
    bad = b"\xff" * 72
  elif wreck == "rule":
    w[4] = 2209
    w[2] &= 0xFFFF0000
    w[2] |= (-sum((x >> 16) + (x & 0xFFFF) for x in w)) & 0xFFFF
    bad = C.cal6_bytes(w)
  else:
    w[2] ^= 1
    bad = C.cal6_bytes(w)
  assert C.cal6_check(bad) is not None
  stock6 = C.serialise_cal6(dict(C.v6_cal(HI)[1], raise_mask=0, pace_k=0, tc_wa=C.TC_WA_OFF))
  ra, rb = Rig6(HI, cal6=bad), Rig6(HI, cal6=stock6)
  a, b = run_ladder(ra), run_ladder(rb)
  assert a == b
  assert all(r not in (C.R_CAL_INVALID, C.R_STATE_FAULT, C.R_SLEW) for r, _ in a)
  assert ra.st("c6_ok") == 0 and rb.st("c6_ok") == 1


def test_clamp_word_before_an_engagement():
  """The clamp's call word 0x4E114 damaged before engaging: each single bit, 0, the function's old place, V5.3's address: CAL_INVALID on every tick, the slot stays 0, nothing steers. With the right word the same
  frames steer."""
  def tries(w):
    h = H("R-S1")
    h.ref.clamp_word = w
    out = [h.tick(C.MODE_STANDBY, 0, speed_raw=100, m_rel=0, m_abs=0, sas16=0)["reason"] for _ in range(6)]
    out = [h.tick(C.MODE_DRIVE, 20, speed_raw=100, m_rel=0, m_abs=0, sas16=0)["reason"] for _ in range(40)]
    return h, set(out)
  for w in [C.R1T_ORG ^ (1 << k) for k in range(32)] + [0, 0x57674, 0x4D3E4]:
    h, r = tries(w)
    assert r == {C.R_CAL_INVALID} and h.st("slot_consumed") == 0 and not h.st("steering"), (hex(w), r)
  h, r = tries(C.R1T_ORG)
  assert STEER in r and h.st("steering")


def test_clamp_word_damaged_while_steering():
  """Bit 2 damaged in the middle of steering: tick for tick as without the damage, through the steering, the stand-down and its whole release (no torque is cut off); the next engagement is refused."""
  def run(w):
    h = H("R-S1")
    h.engage(100, n=60)
    h.ref.clamp_word = w
    trace = []
    for _ in range(20):
      trace.append((h.tick(C.MODE_DRIVE, 300, speed_raw=100, m_rel=0, m_abs=0, sas16=0)["reason"], h.st("slot_consumed")))
    while h.st("slot_consumed") != 0:
      trace.append((h.tick(C.MODE_STANDBY, 0, speed_raw=100, m_rel=0, m_abs=0, sas16=0)["reason"], h.st("slot_consumed")))
    end = {h.tick(C.MODE_DRIVE, 20, speed_raw=100, m_rel=0, m_abs=0, sas16=0)["reason"] for _ in range(40)}
    return trace, end
  a, b = run(C.R1T_ORG ^ 4), run(C.R1T_ORG)
  assert a[0] == b[0] and len(a[0]) > 60 and a[1] == {C.R_CAL_INVALID} and STEER in b[1]


def test_d20_hand_cure_ceiling():
  """D20's hand cure: at every speed the raised image's limit is V5.3's while rl_hi is below 0 on entry, and the raised row's from 0 up; the RAISED flag and rl_hi's own
  update do not depend on it. The stock-equal image has one limit in both cases."""
  for name in ("R-S1", "R-S0"):
    ref = ref6(name)
    differs = 0
    for v in V:
      out = []
      for hi in (-1, 0, 9000):
        poke_state(ref, set_id=5, c6_ok=1, ginv=(1 << 24) // 344, rl_hi=hi, gh=C.Q16, law_latched=0)
        ref.mem.wr(C.DRIVER_T, "s16", 0)
        ref.mem.wr(C.STOCK_LIM, "s16", C.rom_limit_fw(v, 1))
        out.append(ref.d_limit_v6(v)[0])
        assert ref.st("v6f") & C.V6F_RAISED and (ref.st("rl_hi") == -1) == (hi == -1)
      assert out == [C.cal_row_v6("R-S0", v)] + [C.cal_row_v6(name, v)] * 2, (name, v, out)
      differs += out[0] != out[1]
    assert (differs > 100) == (name == "R-S1"), differs


# ---- the monitor never trips on a healthy limiter (N2, N3 dynamically) ------------------------------------------------
@pytest.mark.parametrize("name", NAMES)
def test_no_slew_trip_no_twin_on_random_drives(name):
  rng = random.Random(sum(map(ord, name)))
  twin = zone = steer = 0
  for trial in range(6):
    rig = Rig6(name)
    v = rng.randrange(20, 400)
    rig.engage(speed=v, tgt=0)
    tgt = 0
    for k in range(700):
      v = min(600, max(0, v + rng.choice((-1, 0, 0, 1))))
      tgt = rng.choice((0, 300, -300, 4000, -4000, 900)) if k % 70 == 0 else tgt
      o = rig.tick(mode="D", tgt=tgt, speed=v)
      assert o["reason"] != C.R_SLEW, (name, trial, k)
      f = rig.st("v6f")
      twin += bool(f & C.V6F_TWIN)
      zone += bool(f & C.V6F_ZONE)
      steer += o["reason"] == STEER
  assert twin == 0 and steer > 1000
  if name != "K-S0":
    assert zone > 0                            # the envelope was reached (set 5 is qualified)


# ---- COND steps 7, 8: N5 (d), (e) -----------------------------------------------------------------------------------
def test_n5d_step7_envelope_equal():
  """stage_clamp_v6 (step 7) and the base build's d_limit_v6 lines give the same envelope state and slots."""
  keep = C.V6_STEPS
  runs = []
  try:
    for st7 in (False, True):
      C.set_rev6(True, steps=(keep - {7}) | ({7} if st7 else set()))
      rig = Rig6(HI)
      rig.engage(speed=80, tgt=100)
      rows = []
      for k in range(400):
        o = rig.tick(mode="D", tgt=(3000, -3000, 0)[(k // 130) % 3], speed=80 + k // 4)
        rows.append((o["slot"], o["reason"], rig.st("env_z"), rig.st("env_k"), rig.st("v6f")))
      runs.append(rows)
  finally:
    C.set_rev6(True, steps=keep)
  assert runs[0] == runs[1]


def test_n5e_tx_checksum_v6():
  rng = random.Random(68)
  for addr in range(0x10000):
    b = bytes(rng.getrandbits(8) for _ in range(7))
    assert A.tx_checksum_v6(addr, b) == A.tx_checksum(addr, b)


# ---- V6-T1, V6-I1 ------------------------------------------------------------------------------------------------------
def slow(rows):
  return [bytes(o["tx_slow"]) for o in rows if o.get("called", True) and o["tx_pending"] & 2]


def test_t1_limit_page():
  rig = Rig6(HI)
  rig.engage(speed=120, tgt=100)
  pages = slow(zone_run(rig, n_hold=500))
  lim = [b for b in pages if b[1] >> 5 == C.PAGE_LIMIT]
  assert len(lim) >= 6
  assert all(A.tx_checksum(C.ADDR_FB_SLOW, b[:7]) == b[7] for b in pages)
  seq = "".join("L" if b[1] >> 5 == C.PAGE_LIMIT else ("M" if (b[6] >> 1) & 0xF >= 11 else "T")
                for b in pages if b[1] >> 5 in (C.PAGE_TRIM, C.PAGE_LIMIT))
  # sub-pages 0..7 on TRIM-id slots: LIMIT at 3 and 5, the pass timer (M) at 7, the plain trim page everywhere else ( took the other measurements out)
  assert "TTTLTLTMTTTLTLTM" in seq and not any(x in seq for x in ("MM", "LL", "TLTM" + "L"))
  for b in lim:
    assert b[4] == 5 and b[5] in {min(k >> 2, 255) for k in C.ENV_K_T + (C.ENV_K_240,)} | {0} and b[6] & 3 == 3
  assert rig.st("v6f") & C.V6F_TWIN == 0
  assert sum(b[5] != 0 for b in lim) >= 3      # 0 only once V6 is off, past the end of the raise
  assert any(b[6] >> 2 & 1 for b in lim)       # ZONE seen at the clamp edge
  assert any(b[1] >> 5 == C.PAGE_TRIM and (b[6] >> 1) & 0xF == C.MEAS_PASS for b in pages)   # sub-page 7 kept


def test_t1_rate_bit_threshold():
  ref = ref6(HI)
  for v in (0, 100, 600):
    ref.mem.wr(C.SPEED, "s16", v)
    th = ((ref.cal.u16("rate_row", v) * C.RATE_K_Q16) >> 16) + C.RATE_OFF
    for mw, want in ((th, 0), (th + 1, 1), (-th, 0), (-th - 1, 1), (th - 1, 0)):
      ref.mem.wr(C.MOTOR_W, "s16", mw)
      assert ref.rate_bit() == want


def test_t1_flags_clear_when_sent():
  ref = ref6(HI)
  poke_state(ref, v6f=0x0F, set_id=5, c6_ok=1, rel_x=2, env_k=512)
  ref.mem.wr(C.SPEED, "s16", 100)
  ref.mem.wr(C.MOTOR_W, "s16", 30000)
  b = ref.limit_page(bytes([0x50, 0x9F, 0, 0]), 3)
  assert b[1] >> 5 == 6 and b[1] & 0x1F == 0x1F and (b[4], b[5]) == (5, 128)
  assert b[6] == 1 | 2 | 4 | 8 | (2 << 4) | (1 << 6)
  assert ref.st("v6f") == 1 and A.tx_checksum(C.ADDR_FB_SLOW, b[:7]) == b[7]


def test_ident_build_0x16():
  rig = Rig6("K-S0")
  idents = [b for b in slow(rig.run(200, mode="S", speed=60)) if b[1] >> 5 == C.PAGE_IDENT]
  cid = struct.unpack_from(">i", blobs("K-S0")[0], C.CAL_OFFSETS["cal_id"][0])[0] & 0xFFFF
  assert idents and all(b[4] == 0x16 and (b[5] << 8 | b[6]) == cid for b in idents)


def test_i1_auth_lost_below_2560():
  """Item I (the watch over stock's motor authority) is out of V6: AUTH_LOST is never set, by no authority and not by the limp bit, and the builder refuses EN_I. The
  2560 stays as a constant only. V5.3's own spec still has the item and its tests."""
  cal, _ = C.v6_cal(HI)
  keep = C.V6_CALS["R-S1"]["main"]
  C.V6_CALS["R-S1"]["main"] = dict(keep, v53_en=keep["v53_en"] | C.EN_I)
  try:
    with pytest.raises(ValueError, match="items F, V, U, A and I"):
      C.v6_cal(HI)
  finally:
    C.V6_CALS["R-S1"]["main"] = keep
  for allowed in (0, 2048, 2559, 2560):
    for limp in (0, C.LIMP_BIT):
      ref = ref6(HI)
      ref.mem.wr(C.REQ_WORD, "u16", limp)
      i = A.default_inputs()
      i["allowed"] = allowed
      ref.tick(i)
      assert ref.st("v53f") & C.V53F_AUTH_LOST == 0, (allowed, limp)


# ---- the V6 calibration space (the default and the random calibrations must be V6-legal) -----------------
def test_default_and_random_cals_are_v6_legal():
  """V6-B5 holds for the default calibration (rl_release_d defaults to 8 under V6) and for test_rev24's
  random_valid_cal (draws inside CAL_BOUNDS, retries until validate_cal accepts; validate_cal_v6 also runs the cal53
  rules, so what it returns serialises). CAL_BOUNDS, and with it the cave's range table, is the V5.3 one."""
  import test_properties as TP
  import test_rev24 as R24
  cal = C.cal_values()
  assert cal["rl_release_d"] == 8
  C.validate_cal(cal)
  C.serialise_cal()
  assert all(isinstance(b, (bytes, bytearray)) or b is None for b in TP.CALS.values())
  for k in range(12):
    cal = R24.random_valid_cal(random.Random(0x2424 + k))
    assert cal["rl_release_d"] == 8 and cal["cap_a"] <= C.CAP_A_MAX_V6 and cal["law_stock_n"] + 216 <= C.HAND_OVER_TICKS
    C.serialise_cal(cal)
  assert C.CAL_BOUNDS["rl_release_d"][:2] == (0, C.RL_RELEASE_D_MAX) and C.CAL_BOUNDS["law_stock_n"][:2] == (1, 350)
  # a cal53 rule broken in the main dict is refused by validate_cal itself under V6 (item V, KV53_Q16 cross rule)
  cal = C.cal_values({"v53_en": C.EN_V, "kv_sat": 1})       # ffcap_d = auth_d: + kv_sat breaks ffcap_le_auth
  with pytest.raises(ValueError, match="item V"):
    C.validate_cal(cal)


# ---- rev 3, D08 ------------------------------------------------------------------------------------------------------
def test_d08_step9_refused():
  with pytest.raises(ValueError, match="step 9"):
    C.set_rev6(True, steps={9})
  assert C.V6_COND_STEPS == frozenset((7, 8)) and 9 not in C.V6_STEPS


def test_d08_1_twin_at_full_trim():
  """N3 (rev 3): with |theta_a - theta16 x 10| <= 160 A (trim at +-TRIM_MAX against the angle), the twin's condition
  |theta16| x 10 >= z(vm) + 160 implies |theta_a| >= env_z(v) (taper 0); one 0.1 deg inside the twin edge is allowed."""
  cal, _ = C.v6_cal(HI)
  end = cal["_cal6"]["v_end"]
  for v in (77, 79, 80, 82, 120, 200, end - 1, end, end + C.SEAM_OFF - 1):      # V6 acts from 40 km/h (a run down to 38.5, on the word for 40) to 5 km/h past the end of the raise
    for cell in (v + 2, v + 1, v):              # vm = sat(cell - 2) is 0..2 raw at or below v
      vm = max(cell - 2, 80)
      lim_v = min(cal["clamp_row"][max(v, 80)] * 16, cal["cap_a"])
      env_z_v = lim_v + max(lim_v >> 4, 240)
      z = max(C.e_zero(cal, vm), C.e_zero(cal, vm + C.SEAM_LAG))
      assert env_z_v <= z                       # V6-B5 (non-increasing E_zero)
      t_edge = -(-(z + 160) // 10)
      for sgn in (1, -1):
        ref = mon_ref(speed=cell, theta16=-sgn * t_edge, p=0)
        ref.envelope(lim_v)
        assert not ref.slew_ok_v6(sgn, 344)                               # twin refuses at the edge
        theta_a = -sgn * (t_edge * 10 - 160)                              # the trim pulls theta_a 160 A inward
        ref.taper_v6(theta_a)
        assert ref.st("env_w") == (0xFFFFFFFF if theta_a < 0 else 0)      # ... still at or past env_z(v): f 0
        ref2 = mon_ref(speed=cell, theta16=-sgn * (t_edge - 1), p=0)
        assert ref2.slew_ok_v6(sgn, 344)                                  # one unit inside: allowed


def test_d08_1_twin_slack_figure():
  """V6-B4 (f): the builder's twin slack per band; on V5.3's clamp row 1.246 at 20-40 km/h, 1.12 at 40-60, under 1.07 above. The raised image's row is an input
  (v6_rows.json), so its slack is only bounded here: the envelope's end read 2 km/h low is at most 1.4 times itself."""
  r = {(a, b): round(x, 3) for a, b, x in C.twin_slack(C.v6_cal("K-S0")[0])}
  assert r[(40, 80)] == 1.246 and max(x for (a, b), x in r.items() if 80 <= a and b <= 120) == 1.12
  assert max(x for (a, _), x in r.items() if a >= 120) < 1.07 and max(x for _, _, x in C.twin_slack(C.v6_cal("R-S1")[0])) < 1.4
  for name in NAMES:
    assert C.rate_a2w_ok(C.v6_cal(name)[0])                              # V6-B4 (g)


def fault_closing_rate(v, mw, sub_target=(3, 5)):
  """Steer T-HI at speed v with EN_T | EN_M, then on a tick whose closing slow frame is a LIMIT sub-page, break the
  state (mode_class 7: STATE_FAULT) with motor_w = mw. Returns the LIMIT byte 6 of that frame."""
  import copy
  cal, _ = C.v6_cal(HI)
  rig = Rig6(HI)
  rig.engage(speed=v, tgt=100)
  for k in range(300):
    trial = copy.deepcopy(rig)
    trial.ref.set("mode_class", 7)
    o = trial.tick(mode="D", tgt=100, speed=v, mw=mw)
    if o["reason"] == C.R_STATE_FAULT and o["tx_pending"] & 2:
      b = bytes(o["tx_slow"])
      if b[1] >> 5 == C.PAGE_LIMIT:
        return b[6]
    rig.tick(mode="D", tgt=100, speed=v)
  raise AssertionError("no state-fault LIMIT frame found")


def test_d08_2_rate_on_state_fault_frame_uses_v_raw_0():
  """V6-T1 (rev 3): on the state-fault closing frame the RATE bit reads rate_row[0] (in->v_raw is 0 there), not the
  speed cell's row."""
  cal, _ = C.v6_cal(HI)
  thr = lambda v: ((cal["rate_row"][v] * C.RATE_K_Q16) >> 16) + C.RATE_OFF   # noqa: E731
  v = 200
  t0, tv = thr(0), thr(v)
  assert t0 != tv
  mw = min(t0, tv) + 1                         # between the two thresholds
  b6 = fault_closing_rate(v, mw)
  assert (b6 >> 6) & 1 == (1 if mw > t0 else 0) != (1 if mw > tv else 0)


def test_d08_2_v6f_keeps_bit0_only():
  for f0, want in ((0xF1, 0x21), (0xFE, 0x20), (0x0F, 0x01), (0xDF, 0x01)):      # bit 0 and V6's switch, bit 5
    ref = ref6(HI)
    poke_state(ref, v6f=f0, set_id=5, c6_ok=1)
    ref.limit_page(bytes([0x50, 0x9F, 0, 0]), 5)
    assert ref.st("v6f") == want


def test_d08_4_boot_with_random_cal6():
  """200 random 72-byte cal6 blocks at power-up: never raised, no CAL_INVALID, no stand-down from the block."""
  rng = random.Random(84)
  for seed in range(200):
    blk = bytes(rng.getrandbits(8) for _ in range(72))
    if C.cal6_check(blk) is None:
      continue
    rig = Rig6(HI, cal6=blk)
    rig.engage(speed=60, tgt=100)
    for _ in range(40):
      o = rig.tick(mode="D", tgt=100, speed=60)
      assert o["reason"] == STEER and not rig.ref.raised() and rig.st("c6_ok") == 0


def test_d08_6_1_single_word_corruption_keeps_dlim_in_range():
  """P1a (rev 3): under any single corrupted cal6 word (c6_ok still 1, inside the detection window) dlim stays in
  1..min(d_max, Lc). 10,000 random s32 values per word."""
  rng = random.Random(861)
  cal, _ = C.v6_cal(HI)
  good = bytearray(blobs(HI)[2])
  ref = ref6(HI)
  poke_state(ref, set_id=5, c6_ok=1, ginv=(1 << 24) // 344)
  for w in range(C.CAL6_WORDS):
    for _ in range(10000):
      ref.cal6[:] = good
      struct.pack_into(">I", ref.cal6, 4 * w, rng.getrandbits(32))
      L = rng.choice((rng.randint(-40000, 40000), rng.randint(1, 2208), 862, 2208))
      ref.mem.wr(C.STOCK_LIM, "s16", max(-32768, min(32767, L)))
      v = rng.randrange(601)
      dl, _ = ref.d_limit_v6(v)
      top = ref.cal6_u32(C.CAL6_W_LIM) & 0xFFFF             # the damaged word itself when w is 16
      lc = L if 1 <= L <= top else max(C.interp6(C.STK6, v), 862)
      assert 1 <= dl <= min(cal["d_max"], lc), (w, L, v, dl)


def interp6_c_int32(tabs, v):
  """V6-C0's C text (rev 3, D08 6.2 / 6.3) in numpy int32, which wraps like -fwrapv; >> on int32 is arithmetic:
  tab[i] + (((tab[i+1] - tab[i]) * ((v - a0) * rq)) >> 16) when tab[i+1] >= tab[i], else the mirror."""
  t = tabs.astype(np.int32)
  if v < C.AXIS6[0]:
    return tabs[:, 0].copy()
  if v >= C.AXIS6[5]:
    return t[:, 5]
  i = int(np.searchsorted(C.AXIS6, v, side="right") - 1)
  a0, a1, rq = C.AXIS6[i], C.AXIS6[i + 1], C.RECIP6[i]
  y0, y1 = t[:, i], t[:, i + 1]
  if v == a0:
    return y0
  with np.errstate(over="ignore"):
    up = y0 + (((y1 - y0) * np.int32((v - a0) * rq)) >> np.int32(16))
    dn = y1 + (((y0 - y1) * np.int32((a1 - v) * rq)) >> np.int32(16))
  return np.where(y1 >= y0, up, dn)


def test_d08_6_2_n5a_random_s32_tables():
  """N5 (a) extended (rev 3, D08 6.2): random s32 tables (corrupted words): consts.interp6 equals the C text evaluated
  in wrapping int32 at every speed. (V5.3's interp_floor is not the comparison here: it differs on such words, and
  V6-C0 is not interp_floor on them; the emulator half, cave against reference, is separate.)"""
  rng = np.random.default_rng(862)
  tabs = rng.integers(-(1 << 31), 1 << 31, (3000, 6), dtype=np.int64)
  for v in V:
    want = interp6_c_int32(tabs, v)
    for r in range(0, 3000, 10):
      assert C.interp6([int(x) for x in tabs[r]], v) == int(want[r]), (r, v)


def test_d08_6_4_stale_set_id_cleared_without_stand_down():
  """rev 3, D08 6.4: steering raised on T-HI, the cal53 magic flipped: set_id 0 and not raised on the next call, no
  stand-down."""
  rig = Rig6(HI)
  rig.engage(speed=60, tgt=100)
  assert rig.st("set_id") == 5 and rig.ref.raised()
  rig.ref.cal53[0] ^= 0x01
  o = rig.tick(mode="D", tgt=100, speed=60)
  assert rig.st("set_id") == 0 and not rig.ref.raised() and o["reason"] == STEER
  for _ in range(50):
    assert rig.tick(mode="D", tgt=100, speed=60)["reason"] == STEER


@pytest.mark.parametrize("bad", [11, 37, 255])
def test_d08_8_set_id_poked(bad):
  """set_id out of 0..SET_MAX at entry: on a live call STATE_FAULT; on a non-live first angle call it is rewritten by
  stage_v53 (5 with cal53 valid, 0 with cal53 invalid) before any V6 use."""
  rig = Rig6(HI)
  rig.engage(speed=60, tgt=100)
  rig.ref.set("set_id", bad)
  o = rig.tick(mode="D", tgt=100, speed=60)
  assert o["reason"] == C.R_STATE_FAULT
  for wreck in (False, True):
    rig = Rig6(HI)
    rig.run(30, mode=None, speed=60)
    if wreck:
      rig.ref.cal53[0] ^= 0x01
    rig.ref.set("set_id", bad)
    assert not rig.ref.entry_live()
    rig.tick(mode="S", speed=60)
    assert rig.st("set_id") == (0 if wreck else 5)


def handover_ticks(name, slot, speed=30, plain=False, g=344):
  """(ticks to 0, rel_x on the first angle tick, the slots) from a slot stock left standing. plain: V5.3's step alone (g_ok without V6-C2)."""
  h = H(name)
  if plain:
    h.ref.g_ok_v6 = h.ref.g_ok
  for _ in range(30):
    h.tick(speed_raw=speed, slot_entry=slot, G=g)
  assert h.st("slot_consumed") == slot and h.st("rel_x") == 0          # the stock arm keeps rel_x at 0
  n, rx, slots = 0, None, []
  while True:
    h.tick(C.MODE_STANDBY, 0, speed_raw=speed, G=g)
    n += 1
    rx = h.st("rel_x") if rx is None else rx
    slots.append(h.ref.mem.rd(C.SLOT, "s16"))
    if slots[-1] == 0:
      return n, rx, slots
    assert n < 400


@pytest.mark.parametrize("name", ["R-S1", HI])
def test_d08a_handover_from_a_stock_slot(name):
  """PLANTED slots: stock itself never writes more than 512 (its clamp to the word at 0x565F4), which is 8 a tick. A slot of 1944 u-equivalent (5786 at
  G 344; step 9's bound; the largest is 1887), 15 km/h, angle request: 0 within 216 ticks (V5.3's step alone needs more). Every slot up to there too, both signs."""
  n, rx, _ = handover_ticks(name, 5786)
  assert rx == 3 and n <= 216
  n_old, rx_old, _ = handover_ticks(name, 5786, plain=True)
  assert rx_old == 0 and n_old > 216
  for u in (1728, 1729, 1850, 1851, 1887, 1888, 1943, 1944):
    for sgn in (1, -1):
      s_ = sgn * ((u << 10) // 344)
      n, rx, _ = handover_ticks(name, s_)
      assert n <= 216 and rx == (3 if fast(abs(s_) * 344) else 0), (u, sgn, n)
  for sgn in (1, -1):                                       # stock's own largest slot, at the calibration's largest G and at the car's
    for g in (344, 1024):
      n, rx, _ = handover_ticks(name, sgn * 512, g=g)
      assert rx == 0 and n <= 216


def test_d08a_stock_mode_clears_an_old_3():
  """An old 3 may not wait in stock mode and speed up a later release from a small slot. Planted: put back on the last stock tick, it does."""
  def run(put_back):
    h = H("R-S1")
    h.ref.set("rel_x", 3)
    for _ in range(30):
      h.tick(speed_raw=30, slot_entry=400, G=344)
    assert h.st("rel_x") == 0
    if put_back:
      h.ref.set("rel_x", 3)
    h.tick(C.MODE_STANDBY, 0, speed_raw=30, G=344)
    return h.st("rl_rel_slot")
  assert run(False) == rr_of(344, 8) and run(True) == rr_of(344, 9)


def test_d08_5_k_s0_small_stock_slot_as_v53():
  """K-S0, a stock slot <= 1728 u-equivalent: the release tick for tick as with V5.3's step alone."""
  for u in (100, 862, 1500, 1728):
    s_ = (u << 10) // 344
    a = handover_ticks("K-S0", s_)
    b = handover_ticks("K-S0", s_, plain=True)
    assert a[1] == 0 and a[2] == b[2]


def test_cal_ids_cover_the_cal_blocks_and_nothing_else():
  """cal_id_of covers main cal + cal53 + cal6, so the ROM table moves no id; every image and the twin have their own."""
  ids = {n: C.cal_id_of(*C.v6_blobs(n)) for n in NAMES + ("R-S1-NC",)}
  assert len(set(ids.values())) == 4


def test_twin_differs_in_the_counter_word_only():
  a, b = C.v6_cal("R-S1")[1], C.v6_cal("R-S1-NC")[1]
  assert {k for k in a if a[k] != b[k]} == {"tc_wa"} and b["tc_wa"] == 0x7FFF
  ma, mb = dict(C.v6_cal("R-S1")[0]), dict(C.v6_cal("R-S1-NC")[0])
  del ma["_cal6"], mb["_cal6"], ma["_tags"], mb["_tags"]      # the tags are words about the values, with the image's name in them
  assert ma == mb and blobs("R-S1")[1] == blobs("R-S1-NC")[1]
  assert not C.v6_for_car("R-S1-NC") and "R-S1-NC" not in C.V6_CALS
  assert C.v6_for_car("R-S1") == (not C.V6_HOLD) and C.v6_for_car("K-S0") and C.v6_for_car("R-S0") == (not C.V6_ROW_SETS[C.V6_ROW_SET]["test_only"])      # it carries the raised ROM table too (D08a section 9)


def env_f(ref, sign_neg):
  return (ref.st("env_w") ^ (0xFFFFFFFF if sign_neg else 0)) & 0xFFFFFFFF


def test_d10_literal_and_layout():
  """D10: 0x4DE68 (stage_output's mul_shr14) names mul_shr14_env, 0x4DE60 is V5.3's row 17; D19: 0x4E14C (track_check's udiv24). 23 literals + 1 with
  step 7 (the default) + 2 with step 8; STATE_USED 0x0F0; the windows as moved on 2026-12-21."""
  assert C.R2_LITERALS[0x4DE68] == ("mul_shr14", 0x4BBD4, "mul_shr14_env") and C.R2_LITERAL_FUNCS[0x4DE68] == "stage_output"
  assert C.R2_LITERALS[0x4DE60] == ("mul_shr16", 0x4BBE0, "mul_shr16_v53")
  assert C.R2_LITERALS[0x4E14C] == ("udiv24", 0x4BC0C, "udiv24_v6") and C.R2_LITERAL_FUNCS[0x4E14C] == "steer"
  assert len(C.R2_LITERALS) == 23 + C.v6_step(7) + 2 * C.v6_step(8)
  assert C.STATE_FIELDS["env_w"] == (0x0DC, "u32") and "env_q" not in C.STATE_FIELDS and "env_s" not in C.STATE_FIELDS
  assert C.STATE_USED == 0x100
  assert (C.R3_ORG, C.R3_END, C.CAL6_ADDR) == (0x574B0, 0x57BA0, 0x57BA0) and (C.R2_ORG, C.R2_END, C.CAL53_ADDR) == (0x5B1DC, 0x5BFE4, 0x5BFE4)


def test_d10_b5h_clamp_floor():
  """V6-B5 (h): lim(v) >= 1 at every v on every shipping image; a clamp row with a 0 is refused by the rule."""
  for name in NAMES:
    assert C.clamp_floor_ok(C.v6_cal(name)[0])
  cal = dict(C.v6_cal(HI)[0])
  cal["clamp_row"] = list(cal["clamp_row"])
  cal["clamp_row"][300] = 0
  assert not C.clamp_floor_ok(cal)


def c9_want(a, b, w, slot, rl):
  """V6-C9 as D13 states it, from region 1's mul_shr14 and exact integers."""
  plain = A.mul_shr(a, b, 14)
  f = (w ^ (0xFFFFFFFF if a < 0 else 0)) & 0xFFFFFFFF
  if f >= 65536:
    return plain
  down = (slot if a < 0 else -slot) - rl                    # the consumed slot on x's side, one slew step down
  m = min(abs(plain), max(abs(plain) * f // 65536, down))
  return -m if a < 0 else m


WS = [0, 1, 0xFFFF, 0x10000, 0x10001, 0x7FFFFFFF, 0x80000000, 0xFFFEFFFF, 0xFFFF0000, 0xFFFFFFFE, 0xFFFFFFFF]


def test_d13_c9_hook():
  """mul_shr14_env (rev 6, D13; was D10 section 4) for x in +-2208, b in 64..2^18 (every G's ginv lies there), any env_w,
  any consumed slot and rl_slot: the value above; between 0 and mul_shr14(a, b); equal to it out of the zone; nothing
  written."""
  rng = random.Random(10)
  ref = ref6(HI)
  cut = held = 0
  for _ in range(40000):
    a = rng.choice((rng.randint(-2208, 2208), 0, 2208, -2208))
    b = rng.choice((rng.randint(64, 1 << 18), (1 << 24) // rng.randint(64, 4096), 1 << 18))
    if a % 2 and rng.random() < 0.5:                      # a product next to a multiple of 2^14, where rounding shows
      b = rng.choice((0, 1, -1)) * pow(abs(a), -1, 1 << 14) % (1 << 14) + (rng.randint(1, 15) << 14)
    w = rng.choice(WS + [rng.getrandbits(32), rng.randint(0, 65535), rng.randint(0, 65535) ^ 0xFFFFFFFF])
    plain = A.mul_shr(a, b, 14)
    slot = rng.choice((rng.randint(-32767, 32767), max(-32767, min(32767, -plain + rng.randint(-200, 200))), 0))
    rl = rng.randint(1, 100)
    poke_state(ref, env_w=w, slot_consumed=slot, rl_slot=rl)
    lim = rng.choice((345, 862, 1724))
    ref.mem.wr(C.STOCK_LIM, "s16", lim)
    before = dict(ref.mem.b)
    got = ref.mul_shr14_env(a, b)
    mark = ref.st("env_w")
    assert mark == ((w ^ (0xFFFFFFFF if a < 0 else 0)) & 0xFFFFFFFF <= 65536 and 8 * abs(a) >= 7 * lim)      # the ceiling count's mark, the one word it writes
    ref.set("env_w", w)
    assert got == c9_want(a, b, w, slot, rl)
    assert (0 <= got <= plain) if plain >= 0 else (plain <= got <= 0)
    f = (w ^ (0xFFFFFFFF if a < 0 else 0)) & 0xFFFFFFFF
    if f >= 65536:
      assert got == plain
    else:
      cut += got != plain
      held += abs(got) > abs(plain) * f // 65536
    assert dict(ref.mem.b) == before
  assert cut > 1000 and held > 100


def test_d13_c9_domain_refused():
  """The cave's product is the low 32 bits of region 1's: the reference refuses every call with |x| x ginv >= 2^32, or
  in the zone m x f >= 2^32; the largest call a tick can bring is inside both."""
  ref = ref6(HI)
  poke_state(ref, env_w=0x10000)
  assert C.D_LIMIT_V6_MAX * ((1 << C.GINV_SHIFT) // C.CAL_BOUNDS["g_min"][0]) == 578813952
  assert ref.mul_shr14_env(2208, 1 << 18) == A.mul_shr(2208, 1 << 18, 14)
  assert ref.mul_shr14_env(-16383, 1 << 18) == A.mul_shr(-16383, 1 << 18, 14)
  for a, b in ((16384, 1 << 18), (-16384, 1 << 18), (2208, 1 << 21), ((1 << 31) - 1, 64), (1, -1)):
    poke_state(ref, env_w=0x10000)
    with pytest.raises(A.WidthError):
      ref.mul_shr14_env(a, b)
  poke_state(ref, env_w=0xFFFF)
  assert ref.mul_shr14_env(2208, 1 << 18) == ((2208 << 4) * 0xFFFF) >> 16
  poke_state(ref, env_w=0xFFFF)
  with pytest.raises(A.WidthError):
    ref.mul_shr14_env(4097, 1 << 18)                        # m 65552, m x f over 2^32


def c9_d10(ref, a, b):
  """D10's form of the hook (the control of the next test): the factor on the gain operand, no floor at the slew's pace."""
  f = (ref.st("env_w") ^ (0xFFFFFFFF if a < 0 else 0)) & 0xFFFFFFFF
  return A.mul_shr(a, (b * f) >> 16 if f < 65536 else b, 14)


def test_d13_c9_cut_alone_never_sets_sat_last():
  """D13's reason: with the same state, a request the slew limiter would follow in full without the envelope is still
  followed in full with it (sat_last stays 0), so the envelope never holds back TRACK_FAULT. D10's form fails this."""
  rng = random.Random(13)
  ref = ref6(HI)
  n = {"d13": 0, "d10": 0, "cut": 0}
  for _ in range(40000):
    a = rng.choice((-1, 1)) * rng.randint(1, 2208)
    b = (1 << 24) // rng.randint(64, 4096)
    rl = rng.randint(1, 100)
    plain = -A.mul_shr(a, b, 14)
    slot = plain + rng.randint(-rl, rl)                     # V5.3's request is within one slew step: sat_last 0
    if not -32767 <= slot <= 32767:
      continue
    f = rng.randint(0, 65535)
    poke_state(ref, env_w=f ^ (0xFFFFFFFF if a < 0 else 0), slot_consumed=slot, rl_slot=rl)
    for k, req in (("d13", -ref.mul_shr14_env(a, b)), ("d10", -c9_d10(ref, a, b))):
      n[k] += not slot - rl <= req <= slot + rl
      if k == "d13":
        n["cut"] += req != plain
  assert n["d13"] == 0 and n["cut"] > 1000 and n["d10"] > 1000


def zone_rig():
  rig = Rig6(HI)
  rig.engage(speed=120, tgt=100)
  zone_run(rig, v1=200)
  return rig


def test_d10_stale_env_w_after_authority_zero_has_no_effect():
  """D10 F5: steer's AUTHORITY_ZERO return comes after stage_loop (taper_v6 wrote env_w) and before stage_output
  (mul_shr14_env not called), so the AZ tick's env_w is left. Shown on a tick with the law latched. The next steering
  tick's taper_v6 rewrites env_w before stage_output: from the pre-AZ zone state, the next tick entered with the AZ
  tick's env_w and with env_w replaced by 0, 0xFFFFFFFF, 0x10000, 0xFFFF0000, 1 gives the same outputs and the same Mem
  as entered clean."""
  import copy
  pre = zone_rig()
  az = copy.deepcopy(pre)
  o = az.tick(mode="D", tgt=1000, speed=200, poke=[["law_latched", 1]])
  assert o["reason"] == C.R_AUTHORITY_ZERO
  th_neg = az.st("theta16") < 0
  assert env_f(az.ref, th_neg) < 65536 or env_f(az.ref, not th_neg) < 65536     # the AZ tick was in the zone
  runs = []
  for w in (None, az.st("env_w"), 0, 0xFFFFFFFF, 0x10000, 0xFFFF0000, 1):
    rig = copy.deepcopy(pre)
    if w is not None:
      poke_state(rig.ref, env_w=w)
    o = rig.tick(mode="D", tgt=1000, speed=200)
    assert o["reason"] == STEER
    runs.append((o["slot"], o["tx_fast"], o["tx_slow"], dict(rig.ref.mem.b)))
  assert all(r == runs[0] for r in runs[1:])


def test_d10_c9_zone_output_reduced_and_n3_zero():
  """In a zone run, every call of mul_shr14_env returns a value between 0 and V5.3's mul_shr14(x, ginv); where f is 0
  on x's side (|theta_a| >= env_z, outward) the request falls one slew step per tick to 0 (N3 as D13 restates it). Corrupted env_w poked before stage_output on some
  ticks: still only reduced."""
  rig = Rig6(HI)
  rig.engage(speed=120, tgt=100)
  ref = rig.ref
  orig = ref.mul_shr14_env
  n = {"calls": 0, "cut": 0, "zero": 0}
  rng = random.Random(3)

  def chk(a, b):
    if rng.random() < 0.1:
      poke_state(ref, env_w=rng.getrandbits(32))
    f = env_f(ref, a < 0)
    got = orig(a, b)
    plain = A.mul_shr(a, b, 14)
    assert b > 0 and ((0 <= got <= plain) if plain >= 0 else (plain <= got <= 0))
    n["calls"] += 1
    n["cut"] += got != plain
    if f == 0 and a != 0:
      down = (ref.st("slot_consumed") if a < 0 else -ref.st("slot_consumed")) - ref.st("rl_slot")
      assert abs(got) == min(abs(plain), max(0, down))
      n["zero"] += 1
    return got
  ref.mul_shr14_env = chk
  for o in zone_run(rig):
    assert o["reason"] != C.R_SLEW
  assert n["calls"] > 0 and n["cut"] > 0


def test_d09_c9_track_check_sees_the_lock_taper():
  """V6-C9: track_check is passed taper(theta_a) (V5.3's lock taper) on every steering tick, in the zone included."""
  rig = Rig6(HI)
  rig.engage(speed=120, tgt=100)
  ref = rig.ref
  orig = ref.track_check
  n = {"all": 0, "zone": 0}

  def chk(theta_a, v_raw, s, gain, taper_k):
    assert taper_k == ref.taper(theta_a)
    n["all"] += 1
    n["zone"] += bool(ref.st("v6f") & C.V6F_ZONE)
    return orig(theta_a, v_raw, s, gain, taper_k)
  ref.track_check = chk
  zone_run(rig)
  assert n["all"] > 0 and n["zone"] > 0


# ---- D15 section 4: the monitor-row golden -----------------------------------------------------------------------------
@pytest.mark.parametrize("case", ["v40", "v80", "v100", "v140", "v240", "set4_80"])
def test_d15_slew_pokes_mon6(case, monkeypatch):
  """golden/rev6/ticks_slew_pokes_mon6_*: what gen_golden6.py writes now; an allowed and a refused step in each direction,
  the refused one within 1024 over the row; a monitor 1024 (ceiling 6) or up to 16384 (ceiling 16) too high is caught at the
  first refused poke, reason 14 expected and not given."""
  import gen_golden6 as G6
  d = json.load(open(os.path.join(G6.GOLD6, f"ticks_slew_pokes_mon6_{case}.json")))
  assert json.loads(json.dumps(G6.doc(case))) == d
  assert sorted((k["kind"], k["sign"]) for k in d["pokes"]) == [("allow", -1), ("allow", 1), ("refuse", -1), ("refuse", 1)]
  for k in d["pokes"]:
    assert (k["step_x_g"] <= k["row"]) if k["kind"] == "allow" else (k["row"] < k["step_x_g"] <= k["row"] + 1024)
    assert (d["expect"][k["tick"]]["reason"], d["expect"][k["tick"]]["slot"]) == (k["reason"], k["slot"])
  first = min(k["tick"] for k in d["pokes"] if k["kind"] == "refuse")
  lim, slew_ok = C.MON_LIM, A.AngleRef.slew_ok

  def widened(new):
    # only the monitor: since the cure (REVIEW_cure.md) the output word's check uses C.MON_LIM too, and widening the constant would plant two errors (704)
    def f(self, s, g):
      C.MON_LIM = new
      try:
        return slew_ok(self, s, g)
      finally:
        C.MON_LIM = lim
    return f
  for new_lim in (lim + 1024, 16 << 10):
    monkeypatch.setattr(A.AngleRef, "slew_ok", widened(new_lim))
    got = S.replay(S.make_ref(cal_overrides=d["cal_overrides"]), S.dec_inputs(d["inputs"]))
    bad = [t for t, (g, w) in enumerate(zip(got, d["expect"])) if g != w]
    assert bad and bad[0] == first and d["expect"][first]["reason"] == C.R_SLEW != got[first]["reason"]


# ---- V6-C11 (D19 3.2); V6-C10's tests are in test_v6_c10.py ---------------------------------------------------------------
def test_c11_divide_is_exact_below_2_24():
  """Every n below 2^24 (udiv24's own domain), divisor 358; planted: the constant one lower. track_check's largest argument is 3200 x 358."""
  assert max(C.TC_BAND_A) * C.UDIV_D == 1145600 < 1 << 24
  bad = 0
  for lo in range(0, 1 << 24, 1 << 21):
    n = np.arange(lo, lo + (1 << 21), dtype=np.uint64)
    assert np.array_equal((n * np.uint64(C.UDIV_M)) >> np.uint64(32), n // np.uint64(358))
    bad += int(np.count_nonzero((n * np.uint64(C.UDIV_M - 1)) >> np.uint64(32) != n // np.uint64(358)))
  assert bad > 0 and A.udiv24(1145600, 358) == 3200


def test_c0_axis3_shows_at_45_kmh(monkeypatch):
  """D15e 1: the planted faults on the axis, both figures from cal_row_v6 itself. The 45 km/h knot one raw high raises R-S1's row at raw 90 and stays under the ROM
  line there; the 40 km/h knot one raw high changes nothing at raw 90."""
  clean = C.cal_row_v6("R-S1", 90)
  ax = list(C.AXIS6)
  monkeypatch.setattr(C, "AXIS6", tuple(ax[:2] + [ax[2] + 1] + ax[3:]))
  assert clean < C.cal_row_v6("R-S1", 90) < C.rom_limit_fw(90, 1)
  monkeypatch.setattr(C, "AXIS6", tuple(ax[:1] + [ax[1] + 1] + ax[2:]))
  assert C.cal_row_v6("R-S1", 90) == clean


def test_c11_cycle_rule():
  """358 is asked of every image and of anything serialised for a car, not of old test calibrations (validate_cal_v6 runs on those as well)."""
  cal = C.v6_cal("R-S1")[0]
  C.v6_cycle_rules(cal)
  bad = dict(cal, h_lo=cal["h_lo"] + 1)
  C.validate_cal_v6(bad)
  with pytest.raises(ValueError, match="V6-C11"):
    C.v6_cycle_rules(bad)
  with pytest.raises(ValueError, match="V6-C11"):
    C.serialise_cal(bad, for_car=True)
