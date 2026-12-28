"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The torque limit: the tables over speed, stock's own table, the interpolation, and d_limit_v6.
"""
import ast
import os
import random
import struct

import numpy as np
import pytest

import tables as T
from helpers import A, C, HIGH, NAMES, SPEEDS, Model, blobs, cal_of, ceiling, set_state


# ---- stock's table and the raised one -------------------------------------------------------------------------------
def test_rom_line_fw_is_the_firmware_arithmetic():
  """rom_line_fw is stock's own interpolation (0x36068 / 0x35D14): the slope (dy << 15) / dx, cut toward zero, and a step
  that rounds down. Compared with a second statement of it here, and with line_stock of emulator/rom_fullscale.py, which
  is read from its source so that the two can't drift apart. It is the rounded-down line or 1 unit above it, and above it
  only where the table falls: at 57 speeds of stock's."""
  def divs(a, b):
    q = abs(a) // abs(b)
    return q if (a >= 0) == (b > 0) else -q

  def second(ax, vals, v):
    v = max(-600, min(600, v))
    if v < ax[0]:
      return vals[0]
    for i in range(len(ax) - 1):
      if v < ax[i + 1]:
        dy = vals[i + 1] - vals[i]
        slope = divs(abs(dy) << 15 if dy >= 0 else -(abs(dy) << 15), ax[i + 1] - ax[i])
        step = (v - ax[i]) * abs(slope) >> 15
        return vals[i] + (step if slope >= 0 else -step)
    return vals[-1]

  root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
  path = os.path.join(root, "emulator", "rom_fullscale.py")
  fn = [n for n in ast.parse(open(path).read()).body if isinstance(n, ast.FunctionDef) and n.name == "line_stock"]
  assert len(fn) == 1
  ns = {}
  exec(compile(ast.Module(body=fn, type_ignores=[]), path, "exec"), ns)
  ax = C.STOCK_LIM_AXIS
  for vals in (C.STOCK_LIM_VALS, C.ROM_R_VALS, (2208, 862, 2208, 862, 1, 1, 2208, 1, 862)):
    for v in range(-600, 601):
      got = C.rom_line_fw(ax, vals, v)
      assert got == second(ax, vals, v), (vals, v)
      if v >= 0:
        assert got == ns["line_stock"](list(ax), list(vals), v), (vals, v)
  assert sum(C.stock_limit_fw(v) != C.stock_limit(v) for v in SPEEDS) == 57
  assert all(0 <= C.stock_limit_fw(v) - C.stock_limit(v) <= 1 for v in SPEEDS)
  assert all(0 <= C.rom_limit_fw(v, 1) - C.rom_line_floor(C.ROM_R_AXIS, C.ROM_R_VALS, v) <= 1 for v in SPEEDS)


def test_raised_table_over_stock_at_every_speed():
  """The raised table is never under stock's and rises only between 50 and 60 km/h."""
  r = [C.rom_limit_fw(v, 1) for v in SPEEDS]
  assert all(r[v] >= C.stock_limit_fw(v) for v in SPEEDS)
  assert all(r[v] >= r[v + 1] for v in SPEEDS[:-1] if not 100 <= v < 120)
  assert C.v6_asserts()


def test_ceiling_between_stock_and_the_table():
  """The car's ceiling is nowhere under stock's, nowhere above the image's own table, and nowhere above what the fast
  release step brings to 0 in time. A table word 10 below the ceiling at 50 km/h is seen."""
  def over(vals):
    return [v for v in SPEEDS if C.rom_line_fw(C.ROM_R_AXIS, vals, v) < ceiling("R-S1", v)]
  assert over(C.ROM_R_VALS) == []
  k = C.ROM_R_AXIS.index(100)
  assert 100 in over(C.ROM_R_VALS[:k] + (ceiling("R-S1", 100) - 10,) + C.ROM_R_VALS[k + 1:])
  assert all(ceiling("R-S0", v) <= ceiling("R-S1", v) <= 9 * 216 for v in SPEEDS)
  # above 1728 units an image is for a car only by its checksum
  assert max(ceiling("R-S1", v) for v in SPEEDS) > 1728 and not C.v6_for_car("R-S1")


def test_stock_limit_calibrations_equal_stock_at_every_speed():
  """K-S0 and R-S0 give the same limit through d_limit_v6 itself, never above stock's word and at most 2 units under it:
  one from each of two roundings. Both together at 18 speeds."""
  both = (45, 48, 50, 53, 55, 56, 58, 61, 63, 64, 66, 69, 72, 87, 88, 89, 94, 95)
  out = {}
  for name in ("K-S0", "R-S0"):
    ref = Model(name)
    set_state(ref, set_id=5, c6_ok=1, ginv=(1 << 24) // 344)
    assert bool(ref.raised()) == (name == "R-S0")
    out[name] = row = []
    for v in SPEEDS:
      ref.mem.wr(C.STOCK_LIM, "s16", ref.limit_table(v))
      dlim, _ = ref.d_limit_v6(v)
      assert dlim == ceiling(name, v), (name, v)
      assert 0 <= C.stock_limit(v) - dlim <= 1, (name, v)
      row.append(dlim)
  assert out["K-S0"] == out["R-S0"]
  assert tuple(v for v in SPEEDS if C.stock_limit_fw(v) - out["K-S0"][v] == 2) == both


# ---- the interpolation ----------------------------------------------------------------------------------------------
def test_interp6_knots_and_segments():
  tab = [100, 300, 300, 50, 50, 10]     # flat, rising, flat, falling, flat, falling; knots at 40 80 90 120 160 240
  for v, want in ((0, 100), (1, 100), (39, 100), (40, 100), (41, 100 + (200 * 1 * 1638 >> 16)),
                  (79, 100 + (200 * 39 * 1638 >> 16)), (80, 300), (89, 300), (90, 300), (91, 50 + (250 * 29 * 2184 >> 16)),
                  (119, 50 + (250 * 1 * 2184 >> 16)), (120, 50), (160, 50), (161, 10 + (40 * 79 * 819 >> 16)),
                  (239, 10 + (40 * 1 * 819 >> 16)), (240, 10), (600, 10)):
    assert C.interp6(tab, v) == want, v


def test_rows_on_other_knots_are_the_same_lines():
  """The stock row and MON6 on knots at 0, 20, 40, 50, 60 and 80 km/h differ from ours by at most 1 unit, and ours of
  stock is never the higher one."""
  def other(t, v):
    ax = (0, 40, 80, 100, 120, 160)
    if v >= 160:
      return t[5]
    i = max(k for k in range(5) if ax[k] <= v)
    if v == ax[i] or t[i] == t[i + 1]:
      return t[i]
    return t[i + 1] + ((t[i] - t[i + 1]) * ((ax[i + 1] - v) * (65536 // (ax[i + 1] - ax[i]))) >> 16)
  for v in SPEEDS:
    assert 0 <= other((1724, 1724, 1379, 862, 862, 862), v) - max(C.interp6(C.STK6, v), C.STK_FLOOR) <= 1, v
    assert abs(C.interp6(C.MON6, v) - other((12818, 12818, 9031, 7283, 5535, 5296), v)) <= 1, v


def test_interp6_is_interp_floor_on_every_table():
  """interp6, written for tables in code, gives what the model's interp_floor gives on the same axis. Below the first
  knot interp6 is flat."""
  ref = T.ref_axis6()
  assert [ref.cal.s32("spd_axis", i) for i in range(6)] == list(C.AXIS6)
  assert [ref.cal.s32("spd_recip_q16", i) for i in range(5)] == list(C.RECIP6)
  for tab in T.all_tables():
    for v in SPEEDS:
      assert C.interp6(tab, v) == (T.interp_floor(tab, v) if v >= C.AXIS6[0] else tab[0]), (tab, v)


def test_interp6_is_interp_floor_on_random_tables():
  """The same on 20,008 random tables at every speed, 11 million pairs, with numpy forms of both that are first checked
  against the real ones on 40 tables."""
  rng = np.random.default_rng(605)
  n = 20008
  tabs = np.concatenate([rng.integers(0, 12819, (n // 2, 6)), rng.integers(1, 2209, (n - n // 2, 6))]).astype(np.int64)
  for t in tabs[:40]:
    tab = [int(x) for x in t]
    for v in SPEEDS[C.AXIS6[0]:]:
      assert int(T.np_interp_floor(t[None, :], v)[0]) == T.interp_floor(tab, v) == C.interp6(tab, v)
  pairs = 0
  for v in SPEEDS[C.AXIS6[0]:]:
    assert np.array_equal(T.np_interp6(tabs, v), T.np_interp_floor(tabs, v)), v
    pairs += len(tabs)
  assert pairs == 11224488


def test_interp6_wraps_like_the_c_code():
  """With damaged words interp6 gives what 32-bit C arithmetic gives, at every speed."""
  rng = np.random.default_rng(862)
  tabs = rng.integers(-(1 << 31), 1 << 31, (3000, 6), dtype=np.int64)
  for v in SPEEDS:
    want = T.np_interp6_int32(tabs, v)
    for r in range(0, 3000, 10):
      assert C.interp6([int(x) for x in tabs[r]], v) == int(want[r]), (r, v)


def test_interp6_never_falls_when_a_table_word_rises():
  """So a table that is lower at every knot is lower at every speed. On a segment the term is d x f / 2^16 with f below
  2^16: when d grows by 1 it grows by 0 or 1. Then random rows of rl6 that the rules allow are never above MON6."""
  d = np.arange(0, 12819, dtype=np.int64)
  fs = {f for a0, a1, rq in zip(C.AXIS6, C.AXIS6[1:], C.RECIP6) for v in range(a0 + 1, a1)
        for f in ((v - a0) * rq, (a1 - v) * rq)}
  for f in sorted(fs):
    assert f < 65536
    steps = np.diff(d * f >> 16)
    assert np.all((steps == 0) | (steps == 1)), f
  rng = random.Random(62)
  for _ in range(2000):
    row = []
    for k in range(6):
      row.append(rng.randint(C.RL_Q10_MAX, min(C.MON6[k], row[-1] if row else C.MON6[0])))
    C.validate_cal6(dict(cal_of(HIGH)[1], rl6=row))
    for v in range(0, 601, 3):
      assert C.interp6(row, v) <= C.interp6(C.MON6, v)


def test_a_knot_in_the_wrong_place_is_seen(monkeypatch):
  """The 45 km/h knot one speed count too high raises the car's ceiling at 45 km/h, though not above the image's table;
  the 40 km/h knot does not touch it."""
  clean, ax = ceiling("R-S1", 90), C.AXIS6
  monkeypatch.setattr(C, "AXIS6", ax[:2] + (ax[2] + 1,) + ax[3:])
  assert clean < ceiling("R-S1", 90) < C.rom_limit_fw(90, 1)
  monkeypatch.setattr(C, "AXIS6", ax[:1] + (ax[1] + 1,) + ax[2:])
  assert ceiling("R-S1", 90) == clean


# ---- MON6, the upper bound of the words rl6 -------------------------------------------------------------------------
def test_mon6_from_its_origin():
  assert C.MON6 == tuple(-(-c * 5296 // 909) for c in (2200, 1550, 1400, 950, 909, 909))    # counts of 0x241 per second


def test_mon6_written_out():
  for v in SPEEDS:
    assert T.mon6_row(v) == C.interp6(C.MON6, v), v


def test_rl6_under_mon6_at_every_speed():
  """In every calibration, also when MON6 is read at a speed up to 4 counts lower."""
  for name in NAMES:
    rl = cal_of(name)[1]["rl6"]
    for v in SPEEDS:
      for seen in range(v - 2, v + 3):
        assert C.interp6(rl, v) <= T.mon6_row(min(max(seen - 2, 0), 598)), (name, v, seen)


def test_the_largest_rate_step_under_mon6():
  """The slot step that the largest allowed row gives, times G, stays under MON6 for every G, at every speed, also with
  the speed read up to 4 counts lower."""
  g = np.arange(C.MON_G_MIN, C.MON_G_MAX + 1, dtype=np.int64)
  ginv = (1 << 24) // g
  row = [C.interp6(C.MON6, v) for v in SPEEDS]
  n = 0
  for v in SPEEDS:
    worst = int((np.maximum(1, min(row[v], C.RL6_CAP) * ginv >> 24) * g).max())
    for seen in range(v - 2, v + 3):
      assert worst <= row[min(max(seen - 2, 0), 598)], (v, seen, worst)
      n += len(g)
  assert n == 601 * 5 * 4033


# ---- d_limit_v6 -----------------------------------------------------------------------------------------------------
def limit_wanted(word, v, raised, c6, d_max):
  """(limit, is it stock's word), stated a second time. A stock word outside 1..lim_max is damaged: then our copy of
  stock's table counts and never the raise. From v_end up there is no raise."""
  sound = 1 <= word <= c6["lim_max"]
  row = c6["ceil6"] if raised and sound and v < c6["v_end"] else C.STK6
  own = min(d_max, max(C.interp6(row, v), 862))
  return (min(own, word), word < own) if sound else (own, False)


@pytest.mark.parametrize("name", NAMES)
def test_limit_for_every_speed_set_and_stock_word(name):
  """At every speed, on qualified sets and on none, with a sound and a damaged block, for good and bad stock words. The
  limit is never above the stock word, or our copy of stock's table if that word is damaged."""
  ref = Model(name)
  cal, c6 = cal_of(name)
  ref.set("ginv", (1 << 24) // 344)
  for set_id in (5, 0, 1, 8, 10):
    for c6_ok in (0, 1):
      raised = int(set_id and c6_ok and c6["raise_mask"] >> set_id & 1)
      for word in (0, 1, 861, 862, 1724, c6["lim_max"], c6["lim_max"] + 1, 2208, 2209, -1):
        ref.mem.wr(C.STOCK_LIM, "s16", word)
        set_state(ref, set_id=set_id, c6_ok=c6_ok, gh=C.Q16, law_latched=0, rl_hi=0, v6f=C.V6F_ON)
        for v in SPEEDS:
          ref.set("rl_slot", 7)
          got = ref.d_limit_v6(v)
          assert got == limit_wanted(word, v, raised, c6, cal["d_max"]), (word, v, raised)
          assert ref.st("v6f") & C.V6F_RAISED == raised
          stock = max(C.interp6(C.STK6, v), 862)
          assert 1 <= got[0] <= min(cal["d_max"], word if 1 <= word <= c6["lim_max"] else stock)
          if not raised:
            assert got[0] <= stock <= C.stock_limit(v)
          assert ref.st("rl_slot") == 7         # the limit does not touch the rate


def test_the_raise_ends_at_v_end():
  """One speed count below v_end the raised ceiling, from there on stock's. The car's ceiling is under stock's floor of
  862 near its own v_end, so the test moves v_end to 75 km/h."""
  c6 = dict(cal_of("R-S1")[1], v_end=150)
  ref = Model("R-S1", cal6=C.cal6_bytes(C.cal6_words(c6)))
  for v, raised in ((149, True), (150, False), (151, False), (205, False)):
    set_state(ref, set_id=5, c6_ok=1, gh=C.Q16, law_latched=0, rl_hi=0, v6f=C.V6F_ON)
    ref.mem.wr(C.STOCK_LIM, "s16", C.rom_limit_fw(v, 1))
    assert ref.d_limit_v6(v)[0] == (C.interp6(c6["ceil6"], v) if raised else 862), v
    assert C.interp6(c6["ceil6"], v) > 862


def test_no_raise_until_the_wheel_is_back_after_an_override():
  """While rl_hi is below 0 the limit is stock's at every speed; from 0 up it is the raised one. The RAISED flag does not
  depend on it, and a calibration with stock's limit does not change."""
  for name in ("R-S1", "R-S0"):
    ref = Model(name)
    differs = 0
    for v in SPEEDS:
      out = []
      for rl_hi in (-1, 0, 9000):
        set_state(ref, set_id=5, c6_ok=1, ginv=(1 << 24) // 344, rl_hi=rl_hi, gh=C.Q16, law_latched=0)
        ref.mem.wr(C.DRIVER_T, "s16", 0)
        ref.mem.wr(C.STOCK_LIM, "s16", C.rom_limit_fw(v, 1))
        out.append(ref.d_limit_v6(v)[0])
        assert ref.st("v6f") & C.V6F_RAISED and (ref.st("rl_hi") == -1) == (rl_hi == -1)
      assert out == [ceiling("R-S0", v)] + [ceiling(name, v)] * 2, (name, v, out)
      differs += out[0] != out[1]
    assert (differs > 100) == (name == "R-S1"), differs


def test_one_damaged_word_keeps_the_limit_in_range():
  """Any one word of the raised limit's block replaced by a random one, before scrub6 has seen it: the limit stays from 1
  to stock's word, or our copy of its table."""
  rng = random.Random(861)
  cal, _ = cal_of(HIGH)
  good = bytearray(blobs(HIGH)[2])
  ref = Model(HIGH)
  set_state(ref, set_id=5, c6_ok=1, ginv=(1 << 24) // 344)
  for k in range(C.CAL6_WORDS):
    for _ in range(10000):
      ref.cal6[:] = good
      struct.pack_into(">I", ref.cal6, 4 * k, rng.getrandbits(32))
      word = rng.choice((rng.randint(-40000, 40000), rng.randint(1, 2208), 862, 2208))
      word = max(-32768, min(32767, word))
      ref.mem.wr(C.STOCK_LIM, "s16", word)
      v = rng.randrange(601)
      dlim, _ = ref.d_limit_v6(v)
      table_max = ref.cal6_u32(C.CAL6_W_LIM) & 0xFFFF         # may be the damaged word itself
      top = word if 1 <= word <= table_max else max(C.interp6(C.STK6, v), 862)
      assert 1 <= dlim <= min(cal["d_max"], top), (k, word, v, dlim)
