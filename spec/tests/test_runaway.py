"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The runaway counters AWAY and FAR and the warning (AngleRef.away_v6). "Raised" in the state is v6f = 33: V6F_RAISED and
the switch V6F_ON.
"""
import random

import pytest

import runaway_statement as Q
from helpers import C, NO_AWAY, STEER, HeldWheel, Model, set_state

G = 344
ON = C.V6F_RAISED | C.V6F_ON
FILL = dict(ang_f=C.LEAD_NEW, far=0, far_s=0, rel_x=0, g_cached=G, env_z=0, env_w=0, warn=0, v6f=ON, away=-250, tc_ctr=0,
            sat_last=0, rl_hi=0, env_k=0, wop_h0=0)


def cases(n, seed):
  """(state, theta_a, driver torque, speed): at every edge of the statement and at random. The motor speed -32768 is
  left out: stock keeps that cell within +-24000 (0x2B500), and there the "off" value of tc_wa would still count."""
  rng = random.Random(seed)
  for _ in range(n):
    v = rng.choice(Q.EDGES["v"] + (rng.randrange(601),))
    theta = rng.choice(Q.EDGES["theta"] + (rng.randint(-60000, 60000),) * 6)
    reach = lambda x: -(-x // max(1, min(v, 240)))  # noqa: E731
    gap = rng.choice((rng.choice((80, 81, 159, 160, 161, 162)), rng.randint(0, 3000),
                      reach(90000) + rng.choice((-1, 0, 1))))
    if rng.random() < .4:
      gap = reach(rng.choice((86400, 115200, 144000))) + rng.choice((-1, 0, 1, 40))
    gap *= rng.choice((1, -1))
    mw = rng.choice(Q.EDGES["mw"] + (rng.randint(0, 400),)) * rng.choice((1, -1))
    slot = rng.choice(Q.EDGES["slot"] + (rng.randint(-6500, 6500),) * 8
                      + tuple(k * (x // G + d) for k in (1, -1) for x in (354728, 1296 << 10) for d in (0, 1)))
    st = dict(
      ang_f=rng.choice((C.LEAD_NEW, theta * 16, theta * 16 + rng.randint(-45000, 45000),
                        theta * 16 + rng.choice((-1, 1)) * rng.choice((40959, 40960, 40961, 40976)),
                        rng.randint(-1 << 31, (1 << 31) - 1))),
      v6f=rng.choice((ON, ON, ON, ON, ON, C.V6F_RAISED, 0, C.V6F_ON)),
      r_q8=(theta + gap) * 256 + rng.randrange(256), wop_h0=mw, slot_consumed=slot,
      far=rng.choice((0, 1, 48, 49, 49, 49, 50, rng.randrange(50))),
      far_s=rng.choice((0, slot, slot, slot - 1, slot + 1, -slot)), g_cached=G, rel_x=rng.choice((0, 0, 0, 3)),
      warn=rng.choice((-1, 0, 19, 20, 39, 40, 4959, 4960, 4986, 4997, rng.randrange(5000))),
      away=rng.choice(Q.EDGES["away"] + (rng.randint(-250, 249),)),
      tc_ctr=rng.choice((0, 1, 249, rng.randrange(250))), sat_last=rng.randrange(2), rl_hi=0,
      env_k=rng.choice((0, 0, 16, 64, 256)), env_z=max(0, abs(theta) + rng.choice((-500, -1, 0, 1, 200, 5000))),
      env_w=rng.choice((1, 1, 0, 2, 65536, 0xFFFFFFFE)))
    torque = rng.choice(Q.EDGES["torque"] + (127, 128, -127, -128, 640, 641, -640, -641, rng.randint(-800, 800)))
    yield st, theta, torque, v


def step(ref, st, theta, torque, v):
  """One call of taper_v6, which runs the counters. Returns (AWAY, tc_ctr)."""
  ref.mem.wr(C.SPEED, "s16", v)
  ref.mem.wr(C.DRIVER_T, "s16", torque)
  set_state(ref, **dict(FILL, **st))
  ref.taper_v6(theta)
  return ref.st("away"), ref.st("tc_ctr")


def test_the_model_does_what_the_statement_says():
  """130,000 cases, and each part of the statement is reached by more than 50 of them."""
  ref = Model("R-S1")
  n = ref.cal.s32("tc_n")
  seen = dict.fromkeys(("AWAY up", "AWAY blocked", "AWAY held at the limit", "tc_ctr back", "an end", "FAR up", "FAR ends",
                        "slow release", "FAR waits for a hand along", "no FAR with the switch off", "the switch clears",
                        "AWAY falls while held off"), 0)
  for st, theta, torque, v in cases(130000, 1910):
    step(ref, st, theta, torque, v)
    got = tuple(ref.st(k) for k in ("away", "tc_ctr", "far", "far_s", "rel_x", "warn"))
    want = Q.wanted(st, theta, torque, v, Q.WA, Q.WV, n)
    assert got == want, (st, theta, torque, v)
    away, tc, far, _, rel_x, warn = got
    err = (st["r_q8"] >> 8) - theta
    side, reach = -1 if err < 0 else 1, abs(err) * min(v, 240)
    pushes = st["slot_consumed"] * side * G > 354728 and st["slot_consumed"] * side >= st["far_s"] * side and st["v6f"]
    toward = st["v6f"] and st["slot_consumed"] * side < -128
    seen["AWAY up"] += away > st["away"] >= 0
    seen["AWAY blocked"] += bool(toward and theta * side < 128 and v <= 80 and away > st["away"] >= 0)
    seen["AWAY held at the limit"] += bool(toward and theta * side >= 128 and away == st["away"] > 0)
    seen["AWAY falls while held off"] += bool(away < st["away"] <= 0 and st["v6f"])
    seen["tc_ctr back"] += tc == st["tc_ctr"] - 1
    seen["an end"] += tc > st["tc_ctr"]
    seen["FAR up"] += far == st["far"] + 1
    seen["FAR ends"] += st["far"] == 49 and far == 0 and tc == n + 1
    seen["slow release"] += rel_x == 4
    seen["FAR waits for a hand along"] += bool(pushes and st["v6f"] == ON and 115200 <= reach < 144000
                                               and torque * side >= 128 and far == st["far"])
    seen["no FAR with the switch off"] += bool(st["v6f"] == C.V6F_RAISED and pushes and reach >= 144000 and far == 0)
    seen["the switch clears"] += bool(st["v6f"] == C.V6F_RAISED and st["away"] > 0 and st["warn"] > 0 and away == -250
                                      and warn == 0)
  assert min(seen.values()) > 50, seen


# ---- AWAY -----------------------------------------------------------------------------------------------------------
def test_away_can_be_switched_off():
  """With tc_wa 0x7FFF AWAY never gets above 0 and tc_ctr is never written. The same cases on the car's calibration do
  count."""
  off, on = Model(NO_AWAY), Model("R-S1")
  counted = 0
  for st, theta, torque, v in cases(60000, 1911):
    st = dict(st, away=min(st["away"], 0), far=0)         # FAR has no such word
    away, tc = step(off, st, theta, torque, v)
    assert away <= 0 and tc == st["tc_ctr"], (st, theta, torque, v)
    away, tc = step(on, st, theta, torque, v)
    counted += away > 0 or tc != st["tc_ctr"]
  assert counted > 500
  st = dict(r_q8=-3000 * 256, wop_h0=-32768, slot_consumed=0, away=0)
  assert step(off, st, 0, 0, 200)[0] == 1                  # the one motor speed left out of the cases


def test_the_counters_write_tc_ctr_only_to_end_or_to_take_one_back():
  ref = Model("R-S1")
  n = ref.cal.s32("tc_n")
  for st, theta, torque, v in cases(20000, 1912):
    _, tc = step(ref, st, theta, torque, v)
    was = st["tc_ctr"]
    firm_hand = st["slot_consumed"] == 0 and st["env_k"] and abs(torque) >= 256
    assert tc == was or tc == n + 1 > was or (tc == was - 1 >= 0 and firm_hand)


@pytest.mark.parametrize("off", ["standby", "stock"])
def test_every_run_starts_held_off(off):
  """After STANDBY frames, which is what openpilot sends while it is not engaged, and after stock mode alike, AWAY starts
  a run from -250, so nothing counts in the first second. Without that line of g_ok_v6 an old count would come back."""
  def start(keep_the_count):
    h = HeldWheel("R-S1")
    if keep_the_count:
      real = h.ref.g_ok_v6

      def kept():
        away = h.st("away")
        ok = real()
        h.ref.set("away", away)
        return ok
      h.ref.g_ok_v6 = kept
    h.engage(100, n=40)
    h.ref.set("away", 200)
    for _ in range(260):
      h.standby(100) if off == "standby" else h.tick(speed_raw=100, **h.AT_REST)
    h.standby(100)
    for _ in range(40):
      if h.drive(100, 20)["reason"] == STEER:
        return h.st("away")
    raise AssertionError("did not steer again")
  assert start(False) == Q.START < start(True)


def test_both_sides_count_alike():
  """With every sign turned round the answer is the same, but at a driver torque of exactly 256: +256 is a hand on both
  sides and -256 on neither."""
  ref = Model("R-S1")
  other = 0
  for st, theta, torque, v in cases(20000, 1913):
    r = st["r_q8"] >> 8
    if r == theta:
      continue                          # no error, no side
    new = st["ang_f"] == C.LEAD_NEW
    if not new:                         # the low-pass is read with >> 4: only multiples of 16 have a mirror image
      st = dict(st, ang_f=max(st["ang_f"], -0x7FFFFFF0) // 16 * 16)
    mirror = dict(st, ang_f=st["ang_f"] if new else -st["ang_f"], r_q8=-r * 256, wop_h0=-st["wop_h0"],
                  slot_consumed=-st["slot_consumed"], far_s=-st["far_s"],
                  env_w=st["env_w"] ^ (0xFFFFFFFF if st["env_w"] > 2 else 0))
    a, b = step(ref, dict(st, r_q8=r * 256), theta, torque, v), step(ref, mirror, -theta, -torque, v)
    if abs(torque) == 256:
      other += a != b
    else:
      assert a == b, (st, theta, torque, v)
  assert other > 0


@pytest.mark.parametrize("gap", [161, 40000])
def test_a_full_count_ends_on_its_own_tick(gap):
  """track_check runs after the counters and may take one off tc_ctr first, when the error is inside its band. So a full
  count sets tc_n + 1, which ends steering on the same tick inside the band and far outside. tc_n would not inside."""
  def ends(plus_one):
    ref = Model("R-S1")
    n = ref.cal.s32("tc_n")
    ref.mem.wr(C.G_ADDR, "s16", G)
    ref._dlim, ref._ffo = 862, 0
    assert step(ref, dict(r_q8=0, slot_consumed=-300, away=n, tc_ctr=2), gap, 0, 200) == (0, n + 1)
    assert n + 1 <= C.TC_CTR_BOUND
    if not plus_one:
      ref.set("tc_ctr", n)
    return ref.track_check(gap, 200, -300, C.Q16, C.Q16)
  assert (gap <= Model("R-S1").interp_floor("tc_band_a", 200)) == (gap == 161)
  assert ends(True) and ends(False) == (gap != 161)


def test_no_count_while_the_output_brings_the_wheel_back():
  """The output pushes toward the reference at 88 deg, and the wheel at 60 deg on the same side runs back toward 0: the
  torque limit in a curve. AWAY does not rise at any wheel speed. With the output off, or the wheel on the other side,
  the same motion counts, twice above 30 deg/s."""
  ref = Model("R-S1")
  for side in (1, -1):
    def away(mw, slot, at=60):
      st = dict(r_q8=side * 88 * 160 * 256, wop_h0=side * mw, slot_consumed=-side * slot, away=30, sat_last=1)
      return step(ref, st, side * at * 160, 0, 100)[0]
    assert all(away(mw, 1500) == 30 for mw in (49, 200, 24000, 32767)) and away(0, 1500) == 28 and away(48, 1500) == 28
    assert away(241, 0) == 32 and away(240, 0) == away(200, 0) == 31 and away(241, 1500, at=-60) == 32


def test_no_count_while_the_output_turns_round():
  """Coming out of a tight turn at 29 km/h: the wheel is short of the reference, the request is outward at the limit, and
  the slot still pushes the other way because it may only change so fast."""
  ref = Model("R-S1")
  for side in (1, -1):
    for slot in (3000, 300, 0, -300):
      st = dict(r_q8=side * 4800 * 256, slot_consumed=side * slot, away=30, sat_last=1, env_w=1)
      away, tc = step(ref, st, side * 3520, 0, 58)
      assert away <= 30 and tc == 0, (side, slot, away)


def test_a_firm_hand_past_the_clamp():
  """The wheel is held past the reference, at the end of the envelope, where the output is 0. With a hand pushing away
  from the reference tc_ctr stays at 1 or less for 600 ticks. Without a hand, with one toward the reference, outside the
  fade, or with AWAY switched off it runs to its end; and it does not matter when the output still pushes."""
  def run(torque, slot, name="R-S1", fade=True):
    ref = Model(name)
    ref.mem.wr(C.G_ADDR, "s16", G)
    ref._dlim, ref._ffo = 862, 0
    st = dict(r_q8=3000 * 256, slot_consumed=slot, env_k=16 if fade else 0, env_z=5000)
    set_state(ref, tcf=0)
    most = 0
    for _ in range(600):
      step(ref, dict(st, tc_ctr=ref.st("tc_ctr"), ang_f=ref.st("ang_f")), 6000, torque, 160)
      if ref.track_check(6000, 160, slot, C.Q16, C.Q16):
        return "ends"
      most = max(most, ref.st("tc_ctr"))
    return most
  hand = -750                           # 2.9 Nm away from the reference; the wheel is past it on the positive side
  assert run(hand, 0) <= 1
  assert run(0, 0) == run(-hand, 0) == run(hand, 0, NO_AWAY) == run(hand, 0, fade=False) == "ends"
  assert run(hand, -300) == run(hand, -300, NO_AWAY)


# ---- FAR ------------------------------------------------------------------------------------------------------------
def far_step(ref, side, count, slot, last, gap, torque=0, v=160, **st):
  """The wheel `gap` A off the reference and the slot pushing it farther, on either side. (FAR, tc_ctr, rel_x)."""
  st = dict(dict(r_q8=0, slot_consumed=-side * slot, far_s=-side * last, far=count), **st)
  step(ref, st, side * gap, torque, v)
  return ref.st("far"), ref.st("tc_ctr"), ref.st("rel_x")


def test_far():
  """At 80 km/h. It counts from 4.5 deg on (720 A) with an output above 250 counts of 0x241 (slot 1032) that does not
  fall; with a hand of 0.5 Nm along with the output only from 5.6 deg (900 A); a hand against it changes nothing.
  Between 540 and 720 A it holds, below it runs down. The 50th tick ends steering and asks for the slow release, unless
  the torque is above 1296 units or the fast one is chosen already. An output toward the reference never counts."""
  ref = Model("R-S1")
  n = ref.cal.s32("tc_n")
  for side in (1, -1):
    def far(count, slot, last, gap, **kw):
      return far_step(ref, side, count, slot, last, gap, **kw)
    assert far(7, 1032, 1032, 720) == (8, 0, 0) and far(7, 1031, 1031, 720)[0] == 7 and far(7, 1032, 1033, 720)[0] == 7
    assert [far(7, 1032, 1032, gap)[0] for gap in (719, 540, 539)] == [7, 7, 6] and far(0, 1032, 1032, 100)[0] == 0
    along = -side                       # the output pushes this way
    assert [far(7, 1032, 1032, gap, torque=128 * along)[0] for gap in (899, 900)] == [7, 8]
    assert far(7, 1032, 1032, 899, torque=127 * along)[0] == 8 and far(7, 1032, 1032, 900, torque=1200 * along)[0] == 8
    assert all(far(7, 1032, 1032, 720, torque=-t * along)[0] == 8 for t in (0, 128, 1200))
    assert far(7, -1200, -1200, 900)[0] == 7
    assert far(48, 1200, 1200, 900) == (49, 0, 0) and far(49, 1200, 1200, 900) == (0, n + 1, 4)
    assert far(49, 3857, 3857, 900) == (0, n + 1, 4) and far(49, 3858, 3858, 900) == (0, n + 1, 0)
    assert far(49, 1200, 1200, 900, rel_x=3) == (0, n + 1, 3)


def test_far_and_the_switch():
  """With V6F_ON it counts at 38.5 and 39.5 km/h as at 40. Without it all three counters are cleared on the same tick."""
  ref = Model("R-S1")
  n = ref.cal.s32("tc_n")
  for side in (1, -1):
    def far(count, gap, v, slot=1200, on=True, **st):
      return far_step(ref, side, count, slot, 1200, gap, v=v, v6f=ON if on else C.V6F_RAISED, **st)[:2]
    for v in (77, 79, 80):              # 1520 A is enough at these speeds, at 1200 it holds, at 1000 it runs down
      assert far(0, 1520, v) == (1, 0) and far(49, 1520, v) == (0, n + 1) and far(49, 1520, v, slot=1199) == (49, 0)
      assert far(49, 1200, v) == (49, 0) and far(49, 1000, v) == (48, 0)
      assert far(0, 1520, v, on=False) == (0, 0) and far(49, 1520, v, on=False, away=249, warn=4990) == (0, 0)
      assert ref.st("away") == -250 and ref.st("warn") == 0


def test_nothing_counts_without_the_raise_or_without_steering():
  ref = Model("R-S1")
  assert far_step(ref, 1, 49, 900, 900, 900, v6f=0, warn=4999) == (0, 0, 0)
  assert (ref.st("away"), ref.st("far_s"), ref.st("warn")) == (-250, 0, 0)
  ref.mem.wr(C.G_ADDR, "s16", G)
  set_state(ref, cal_state=1, steering=0, slot_consumed=500, far=33, far_s=9, rel_x=4, warn=-1)
  assert ref.g_ok_v6() and (ref.st("far"), ref.st("far_s"), ref.st("warn")) == (0, 0, 0)


# ---- the warning ----------------------------------------------------------------------------------------------------
def test_warning():
  """Per tick with the output at its limit: 40 up with the wheel past the reference and no hand, 14 with a hand of 0.5 Nm,
  3 with a firm hand (2.5 Nm) against the output wherever the wheel is; 20 down when it is short of the reference; 40
  down away from the limit. So it comes after 125 ticks at the soonest. It stays on, and it ends nothing."""
  ref = Model("R-S1")
  for side in (1, -1):
    def warn(w, past, torque=0, at_limit=1):
      st = dict(r_q8=side * 1600 * 256, slot_consumed=-side * 900, env_w=at_limit, warn=w)
      assert step(ref, st, side * (1600 + past), side * torque, 160)[1] == 0
      return ref.st("warn")
    assert [warn(100, past) for past in (77, 76, -31, -32)] == [140, 100, 100, 80] and warn(10, -32) == 0
    assert [warn(100, 77, t) for t in (127, 128, -128, 640, 641, -900)] == [140, 114, 114, 114, 103, 114]
    assert warn(100, -500, 641) == 103 and warn(100, -500, -641) == 80
    assert warn(100, 77, at_limit=0) == 60 and warn(30, 77, 900, at_limit=0) == 0
    assert warn(4960, 77) == -1 and warn(4959, 77) == 4999 and warn(-1, -500, at_limit=0) == -1
    w = ticks = 0
    while w >= 0:
      w, ticks = warn(w, 200), ticks + 1
    assert ticks == 125


def test_at_limit_mark():
  """mul_shr14_env leaves env_w = 1 exactly when the demand is outward and at 7/8 of the limit or more, else 0. A gain of
  1 can't be mistaken for it: the envelope's slope is 0 or at least 16."""
  ref = Model("R-S1")
  rng = random.Random(1914)
  seen = [0, 0]
  for _ in range(20000):
    lim, side = rng.choice((345, 862, 1036, 1379, 1725, rng.randint(1, 2208))), rng.choice((1, -1))
    d = min(2208, max(0, 7 * lim // 8 + rng.choice((-2, -1, 0, 1, 2, rng.randint(-900, 900))))) * rng.choice((1, -1))
    f = rng.choice((0, 1, 65535, 65536, rng.randrange(65537)))
    ref.mem.wr(C.STOCK_LIM, "s16", lim)
    set_state(ref, env_w=f if side > 0 else f ^ 0xFFFFFFFF, slot_consumed=rng.randint(-6000, 6000), rl_slot=15)
    ref.mul_shr14_env(d, 48770)
    want = (d >= 0) == (side > 0) and 8 * abs(d) >= 7 * lim
    assert ref.st("env_w") == want, (lim, d, f, side)
    seen[want] += 1
  assert min(seen) > 3000 and min(k for k in C.ENV_K_T if k) >= 16
