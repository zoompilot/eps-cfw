"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The calibrations: their values, the rules that refuse a bad one, the calibration ID, and what may go into a car.
"""
import random
import struct

import pytest

import confirmed_cals as K
from helpers import C, HIGH, NAMES, NO_AWAY, ROWS, SPEEDS, blobs, cal_of, random_valid_cal, resum


# ---- the values -----------------------------------------------------------------------------------------------------
def test_the_words_of_every_calibration():
  """The words of the raised limit's block, typed here once more, and the tables they belong to."""
  assert C.AXIS6 == (40, 80, 90, 120, 160, 240) and C.RECIP6 == (1638, 6552, 2184, 1638, 819)
  assert C.STK6 == (1724, 1379, 1120, 346, 345, 345)
  assert C.STOCK_LIM_VALS == (1724, 1724, 1552, 1379, 862, 862, 862, 862, 862)
  assert C.ROM_R_AXIS == (40, 80, 90, 100, 120, 160, 200, 220, 240)
  assert C.ROM_R_VALS == (1887, 1445, 1238, 1216, 1180, 1087, 917, 862, 862)
  stock = {"stage": 0, "ceil_floor": 862, "ceil6": [1724, 1379, 1120, 346, 345, 345], "rl6": [5296] * 6, "v_end": 210,
           "tc_wa": 0x7FFF, "tc_wv": 80}
  want = {
    "K-S0": dict(stock, raise_mask=0, rom_variant=0, lim_max=1724),
    "R-S0": dict(stock, raise_mask=0x7FE, rom_variant=1, lim_max=1887),
    "R-S1": {"raise_mask": 0x7FE, "stage": 1, "rom_variant": 1, "ceil_floor": 862,
             "ceil6": [1850, 1417, 1213, 1156, 1065, 733], "rl6": [8739 + 126, 8739, 7946, 5296, 5296, 5296],
             "v_end": 210, "lim_max": 1887, "tc_wa": 48, "tc_wv": 97},
  }
  assert set(C.V6_CALS) == set(want) == set(NAMES)
  for name, words in want.items():
    assert cal_of(name)[1] == words == C.cal6_fields(blobs(name)[2]), name


def test_the_clamp_row():
  """Every calibration has the row made from panda's limits, and it is the confirmed one. One word 1 higher or lower is
  not. The envelope's edge never widens with speed, and the clamp is never 0."""
  made = C.gen_clamp_and_jump()[0]
  for name in NAMES:
    cal, _ = cal_of(name)
    assert list(cal["clamp_row"]) == list(made) == list(K.CLAMP_ROW), name
    assert C.clamp_step_fail(cal) is None and C.clamp_floor_ok(cal)
  for d in (1, -1):
    assert C.car_refusals(dict(cal_of("R-S1")[0], clamp_row=[x + d * (v == 599) for v, x in enumerate(made)]))


def test_the_clamp_is_never_0():
  cal = dict(cal_of(HIGH)[0])
  cal["clamp_row"] = [0 if v == 300 else x for v, x in enumerate(cal["clamp_row"])]
  assert not C.clamp_floor_ok(cal)


def test_the_blocks():
  """What the three blocks of each calibration hold, and that every calibration has an ID of its own."""
  ids = set()
  for name in NAMES:
    cal, c6 = cal_of(name)
    m, c53, b6 = blobs(name)
    assert len(b6) == 72 and C.cal6_check(b6) is None and C.cal6_fields(b6) == c6
    assert sum(struct.unpack(">36H", b6)) & 0xFFFF == 0
    cal_id = struct.unpack_from(">i", m, C.CAL_OFFSETS["cal_id"][0])[0]
    assert cal_id == C.cal_id_of(m, c53, b6) != C.cal_id_of(m, c53)
    ids.add(cal_id)
    assert cal["rl_release_d"] == 8 and cal["spd_axis"] == list(C.SPD_AXIS_CODE)
    assert c53[4:6].hex() == "00be" and c53[6:8] == blobs("K-S0")[1][6:8]
  assert len(ids) == len(NAMES)


# ---- the calibration ID ---------------------------------------------------------------------------------------------
def test_the_id_moves_with_every_word_of_cal6():
  cal, c6 = cal_of(HIGH)

  def id_of(**words):
    return struct.unpack_from(">i", C.serialise_cal(dict(cal, _cal6=dict(c6, **words))), C.CAL_OFFSETS["cal_id"][0])
  for word, v in (("stage", 1), ("ceil6", [1944, 1720, 1247, 1078, 862, 861]), ("v_end", 211), ("lim_max", 2207),
                  ("rl6", [10486, 7865, 5534, 5534, 5296, 5296]), ("tc_wa", 127), ("tc_wv", 81)):
    assert id_of(**{word: v}) != id_of(), word
  assert id_of(raise_mask=0, tc_wa=0x7FFF) != id_of(tc_wa=0x7FFF)       # without a raise AWAY has to be off
  # sets 0 and 11 don't exist, and the floor is a constant of the code
  for word, v in (("raise_mask", 0x7FF), ("raise_mask", 0xFFE), ("ceil_floor", 863), ("ceil_floor", 861)):
    with pytest.raises(ValueError):
      id_of(**{word: v})


def test_every_calibration_has_its_own_id():
  assert len({C.cal_id_of(*blobs(name)) for name in NAMES + (NO_AWAY,)}) == 4


def test_no_away_differs_in_one_word():
  """The test calibration without AWAY is the car's but for tc_wa, and is not for a car. R-S0 has the raised table in its
  image too, but stock's ceiling; the check of the table's size keeps it out of a car."""
  a, b = cal_of("R-S1")[1], cal_of(NO_AWAY)[1]
  assert {k for k in a if a[k] != b[k]} == {"tc_wa"} and b["tc_wa"] == 0x7FFF
  ma, mb = ({k: v for k, v in cal_of(n)[0].items() if k != "_cal6"} for n in ("R-S1", NO_AWAY))
  assert ma == mb and blobs("R-S1")[1] == blobs(NO_AWAY)[1]
  assert not C.v6_for_car(NO_AWAY) and not C.v6_for_car("R-S1") and not C.v6_for_car("R-S0") and C.v6_for_car("K-S0")


# ---- the rules ------------------------------------------------------------------------------------------------------
def test_cal6_rules_refuse_each_violation():
  ok = cal_of(HIGH)[1]
  for bad in (dict(raise_mask=0x7FF), dict(raise_mask=0x800), dict(stage=3), dict(rom_variant=2),
              dict(ceil_floor=0), dict(ceil_floor=2209),
              dict(ceil6=[2209, 1720, 1247, 1078, 862, 862]), dict(ceil6=[2208, 1720, 1247, 1078, 862, 0]),
              dict(rl6=[12819, 7865, 5534, 5534, 5296, 5296]), dict(rl6=[10487, 7865, 5534, 5534, 5296, 5295]),
              dict(rl6=[10487, 7865, 5534, 5535, 5296, 5296]), dict(rl6=[7000, 7865, 5534, 5534, 5296, 5296]),
              dict(rl6=[10487, 9032, 5534, 5534, 5296, 5296]),
              dict(v_end=119), dict(v_end=591), dict(lim_max=1723), dict(lim_max=2209),
              dict(tc_wa=31), dict(tc_wa=128), dict(tc_wa=0x7FFE), dict(tc_wa=0x8000), dict(tc_wv=69), dict(tc_wv=601)):
    with pytest.raises(ValueError):
      C.validate_cal6(dict(ok, **bad))


def test_cal6_check_finds_each_bad_word():
  """cal6_check on a block with one word outside its rule and the sum made right again names that word."""
  ok = cal_of(HIGH)[1]
  for k, (lo, span) in enumerate(C.CAL6_RULES):
    if k == C.CAL6_W_SUM:
      continue
    w = C.cal6_words(ok)
    if k == C.CAL6_W_MAGIC:
      w[k] ^= 1
    elif k == C.CAL6_W_MASK:
      w[k] = 0x0020 << 16 | 0x0020              # the complement is wrong
    elif k == C.CAL6_W_TCWA:
      w[k] = 31 << 16 | 80
    elif k == C.CAL6_W_LIM:
      w[k] = 119 << 16 | 2208
    elif k <= C.CAL6_W_RL:
      w[k] = (lo + span + 1) & 0xFFFFFFFF
    else:
      w[k] = w[k - 1] + 1                       # rl6 must not rise
    assert C.cal6_check(C.cal6_bytes(resum(w))) == k, k
  halves = (
    (C.CAL6_W_TCWA, ((32, 80, 1), (0x7FFF, 600, 1), (31, 80, 0), (0x8000, 80, 0), (48, 70, 1), (48, 69, 0), (48, 601, 0))),
    (C.CAL6_W_LIM, ((120, 1724, 1), (590, 2208, 1), (119, 2208, 0), (591, 2208, 0), (210, 1723, 0), (210, 2209, 0))),
  )
  for k, cases in halves:
    for hi, lo, good in cases:
      w = C.cal6_words(ok)
      w[k] = hi << 16 | lo
      assert C.cal6_check(C.cal6_bytes(resum(w))) == (None if good else k), (k, hi, lo)


def test_cal6_range_table_decides_as_the_rules():
  """CAL6_RULES as (lo, span), with the extra rule that rl6 must not rise, refuses exactly what cal6_check refuses."""
  rng = random.Random(6)
  ok = C.cal6_words(cal_of("R-S1")[1])
  edges = [0, 1, 2, 80, 81, 1023, 1024, 1025, 2207, 2208, 2209, 5295, 5296, 5297, 12818, 12819, 0x7FFFFFFF, 0x80000000,
           0xFFFFFFFF, C.CAL6_MAGIC]
  for k in range(C.CAL6_W_FLOOR, C.CAL6_W_LIM):
    lo, span = C.CAL6_RULES[k]
    for x in edges + [rng.getrandbits(32) for _ in range(300)] + [rng.randrange(0, 14000) for _ in range(300)]:
      w = list(ok)
      w[k] = x
      falls = k <= C.CAL6_W_RL or C.wrap32(x) <= C.wrap32(w[k - 1])
      assert (C.cal6_check(C.cal6_bytes(w)) != k) == ((x - lo) & 0xFFFFFFFF <= span and falls), (k, x)


def test_validate_cal_refuses():
  cal, _ = cal_of(HIGH)
  C.validate_cal(cal)
  C.validate_cal(dict(cal, law_stock_n=134))
  axis = list(cal["spd_axis"])
  axis[3] = 121
  for bad in (dict(rl_release_d=4), dict(law_stock_n=135), dict(cap_a=75201), dict(spd_axis=axis)):
    with pytest.raises(ValueError):
      C.validate_cal(dict(cal, **bad))
  row = list(cal["clamp_row"])
  row[300] = row[296] + 1               # rises within the 4 counts the slew monitor may read lower
  with pytest.raises(ValueError, match="the envelope is wider"):
    C.validate_cal(dict(cal, clamp_row=row))


def test_the_clamp_row_falls_steeply():
  """clamp_step_fail asks only that the envelope's edge does not widen with speed. A rule on the size of the step, at
  most 120 A within 4 speed counts, would refuse the row in use at 150 speeds, by up to 15521 A."""
  cal = C.cal_values()
  edge = [C.clamp_edge(cal, v) for v in SPEEDS]
  near = {v: [abs(edge[v] - edge[w]) for w in range(max(0, v - 4), min(600, v + 4) + 1)] for v in SPEEDS}
  assert sum(max(d) > 120 for d in near.values()) == 150 and max(max(d) for d in near.values()) == 15521
  assert C.clamp_step_fail(cal) is None


def test_the_divisor_of_the_self_check():
  """udiv24_v6 divides by 358 only. Every calibration for an image must have h_lo - hands_t_on = 358; validate_cal alone
  accepts others."""
  cal, _ = cal_of("R-S1")
  C.udiv_rule(cal)
  bad = dict(cal, h_lo=cal["h_lo"] + 1)
  C.validate_cal(bad)
  with pytest.raises(ValueError, match="udiv24_v6 needs 358"):
    C.udiv_rule(bad)
  with pytest.raises(ValueError, match="udiv24_v6 needs 358"):
    C.serialise_cal(bad, for_car=True)


def test_an_item_without_code_is_refused():
  """v53_en has bits for items that the firmware does not have. A calibration for an image may not set one."""
  row = ROWS["R-S1"]
  known = C.EN_J | C.EN_S | C.EN_G | C.EN_K | C.EN_T | C.EN_M
  assert row["main"]["v53_en"] & ~known == 0
  for bit in (1 << k for k in range(11) if not known >> k & 1):
    with pytest.raises(ValueError, match="do not exist"):
      C.v6_cal(dict(row, main=dict(row["main"], v53_en=row["main"]["v53_en"] | bit)))


def test_default_and_random_calibrations_are_valid():
  cal = C.cal_values()
  assert cal["rl_release_d"] == 8
  C.validate_cal(cal)
  C.serialise_cal()
  for k in range(12):
    cal = random_valid_cal(random.Random(0x2424 + k))
    assert cal["rl_release_d"] == 8 and cal["cap_a"] <= C.CAP_A_MAX_V6
    assert cal["law_stock_n"] + 216 <= C.HAND_OVER_TICKS
    C.serialise_cal(cal)
  # the firmware's own ranges are wider than these two rules
  assert C.CAL_BOUNDS["rl_release_d"][:2] == (0, C.RL_RELEASE_D_MAX) and C.CAL_BOUNDS["law_stock_n"][:2] == (1, 350)


def envelope_slack(cal, lo, hi):
  """How much wider the envelope's edge is at a speed 4 counts lower, as a factor: the largest between two speeds."""
  return max(C.clamp_edge(cal, max(v - 4, 0)) / C.clamp_edge(cal, v) for v in range(lo, hi))


def test_the_slew_monitors_envelope_is_little_wider():
  """The slew monitor may read the clamp row at a speed 4 counts lower. The edge it then takes is wider by at most a
  quarter between 20 and 40 km/h, 12 % up to 60 and 7 % above."""
  cal, _ = cal_of("R-S1")
  assert round(envelope_slack(cal, 40, 80), 3) == 1.246 and round(envelope_slack(cal, 80, 120), 3) == 1.12
  assert envelope_slack(cal, 120, 601) < 1.07


def test_rate_a2w_is_the_one_the_code_assumes():
  """rate_bit has the conversion from A per tick to motor speed as a constant."""
  assert all(cal_of(name)[0]["rate_a2w_q8"] == C.RATE_A2W_Q8 for name in NAMES)


# ---- what may go into a car -----------------------------------------------------------------------------------------
def refused_words(cal):
  return {name for _, names in C.car_refusals(cal) for name in names}


def test_only_the_confirmed_calibration_is_for_a_car():
  """The car's calibration equals confirmed_cals.py; the others don't. Its image is for a car only by its checksum, and
  only with the ceiling and the table word that are listed with it."""
  assert C.car_refusals(cal_of("R-S1")[0]) == []
  for name in ("K-S0", "R-S0", HIGH, NO_AWAY):
    assert refused_words(cal_of(name)[0]), name
  assert not C.v6_for_car("R-S1") and C.V6_HOLD and set(C.V6_HOLD_LIFTED_FOR) == set(C.V6_OVER_REL_T0)
  assert C.V6_HOLD_LIFTED_FOR and all(C.v6_for_car("R-S1", sha) for sha in C.V6_HOLD_LIFTED_FOR)
  for sha in C.V6_HOLD_LIFTED_FOR:
    assert C.v6_over_ok(sha, 1850, 1887)
    assert not C.v6_over_ok(sha, 1851, 1887) and not C.v6_over_ok(sha, 1850, 1888)
    assert not C.v6_over_ok("0" + sha[1:], 1850, 1887)


@pytest.mark.parametrize("table", ["MAIN", "RAISED"])
def test_one_changed_word_is_refused(monkeypatch, table):
  """Every single word: another value in the calibration, another value in the confirmed table, or no confirmed value at
  all is refused, and the refusal names it."""
  def off_by_one(v):
    return [v[0] + 1] + list(v[1:]) if isinstance(v, (list, tuple)) else v + 1
  cal, _ = cal_of("R-S1")
  good = getattr(K, table)
  assert set(good) == set(C.CAL_DEFAULT if table == "MAIN" else C.CAL6_DEFAULT)
  for k, v in good.items():
    word = {k: off_by_one(v)}
    changed = dict(cal, **word) if table == "MAIN" else dict(cal, _cal6=dict(cal["_cal6"], **word))
    assert k in refused_words(changed), k
    for bad in (dict(good, **{k: off_by_one(v)}), {q: w for q, w in good.items() if q != k}):
      monkeypatch.setattr(K, table, bad)
      assert refused_words(cal) == {k}, k
    monkeypatch.setattr(K, table, good)
