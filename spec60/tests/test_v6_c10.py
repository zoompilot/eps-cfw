"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

V6-C10's tests, against the ruled statement in c10_statement.py. Skipped while its STATUS says that no form is ruled.
  REV27=1 V6=1 python3 -m pytest -q tests/test_v6_c10.py
"""
import random

import pytest

import c10_statement as Q

if Q.STATUS:
  pytest.skip("V6-C10 " + Q.STATUS, allow_module_level=True)

from test_v6 import C, H, STEER, poke_state, ref6  # noqa: E402

WARN = "warn" in C.STATE_FIELDS                           # the warning's own step may not be in yet
FILL = dict(ang_f=0x7FFFFFFF, far=0, far_s=0, rel_x=0, g_cached=344, env_z=0, env_w=0, warn=0)


def c10_cases(n, seed, mw_lo=-32767):
  """States at every edge of the statement and at random. MOTOR_W -32768 is left out by name: stock clamps the cell to +-24000 (store 0x2B500), and
  with a negative error the neutral word 0x7FFF would count it."""
  rng = random.Random(seed)
  for _ in range(n):
    v = rng.choice(Q.EDGES["v"] + (rng.randrange(601),))
    theta = rng.choice(Q.EDGES["th"] + (rng.randint(-60000, 60000),) * 6)
    gap = rng.choice((rng.choice((80, 81, 159, 160, 161, 162)), rng.randint(0, 3000), -(-Q.EDGES["ev"] // max(1, min(v, Q.EDGES["ev_cap"]))) + rng.choice((-1, 0, 1)))) * rng.choice((1, -1))
    mw = rng.choice(Q.EDGES["mw"] + (rng.randint(0, 400),)) * rng.choice((1, -1))
    slot = rng.choice(Q.EDGES["sp"] + (rng.randint(-6500, 6500),) * 8 + tuple(k * (x // 344 + d) for k in (1, -1) for x in (354728, 1296 << 10) for d in (0, 1)))
    if rng.random() < .4:                                   # end A's own edges
      gap = (-(-rng.choice((86400, 115200, 144000)) // max(1, min(v, 240))) + rng.choice((-1, 0, 1, 40))) * rng.choice((1, -1))
    yield (dict(ang_f=rng.choice((0x7FFFFFFF, theta * 16, theta * 16 + rng.randint(-45000, 45000), theta * 16 + rng.choice((-1, 1)) * rng.choice((40959, 40960, 40961, 40976)), rng.randint(-1 << 31, (1 << 31) - 1))),
                v6f=rng.choice((33, 33, 33, 33, 33, 1, 0, 32)), r_q8=(theta + gap) * 256 + rng.randrange(256), wop_h0=max(mw_lo, mw),
                slot_consumed=slot, far=rng.choice((0, 1, 48, 49, 49, 49, 50, rng.randrange(50))), far_s=rng.choice((0, slot, slot, slot - 1, slot + 1, -slot)), g_cached=344, rel_x=rng.choice((0, 0, 0, 3)),
                warn=rng.choice((-1, 0, 19, 20, 39, 40, 4959, 4960, 4986, 4997, rng.randrange(5000))), away=rng.choice(Q.EDGES["away"] + (rng.randint(*Q.EDGES["away_range"]),)),
                tc_ctr=rng.choice((0, 1, 249, rng.randrange(250))), sat_last=rng.randrange(2), rl_hi=0, env_k=rng.choice((0, 0, 16, 64, 256)),
                env_z=max(0, abs(theta) + rng.choice((-500, -1, 0, 1, 200, 5000))), env_w=rng.choice((1, 1, 0, 2, 65536, 0xFFFFFFFE))),
           theta, rng.choice(Q.EDGES["t"] + (127, 128, -127, -128, 640, 641, -640, -641, rng.randint(-800, 800))), v)


def c10_run(ref, st, theta, t, v):
  ref.mem.wr(C.SPEED, "s16", v)
  ref.mem.wr(C.DRIVER_T, "s16", t)
  st = {k: x for k, x in dict(FILL, **st).items() if k != "warn" or WARN}
  poke_state(ref, **st)
  ref.taper_v6(theta)
  return ref.st("away"), ref.st("tc_ctr")


def whole(ref):
  return tuple(ref.st(k) for k in ("away", "tc_ctr", "far", "far_s", "rel_x")) + ((ref.st("warn"),) if WARN else ())


def test_c10_is_the_statement():
  ref = ref6("R-S1")
  n = ref.cal.s32("tc_n")
  seen = {"back": 0, "far": 0, "far ends": 0, "slow fade": 0, "up": 0, "trip": 0, "off": 0, "blocked": 0, "limit": 0,
          "the switch is off": 0, "the switch clears": 0, "a hand along holds it back": 0}
  for st, theta, t, v in c10_cases(130000, 1910):
    got = c10_run(ref, st, theta, t, v)
    want = Q.c10_want(st, theta, t, v, Q.WA, Q.WV, n)
    assert whole(ref) == want[:len(whole(ref))], (st, theta, t, v)
    seen["far"] += want[2] == st["far"] + 1
    e_ = (st["r_q8"] >> 8) - theta
    m_, q_ = -1 if e_ < 0 else 1, abs(e_) * min(v, 240)
    push = st["slot_consumed"] * m_ * 344 > 354728 and st["slot_consumed"] * m_ >= st["far_s"] * m_ and st["v6f"]
    seen["the switch is off"] += bool(st["v6f"] == 1 and push and q_ >= 144000 and want[2] == 0)
    seen["the switch clears"] += bool(st["v6f"] == 1 and st["away"] > 0 and st["warn"] > 0 and want[0] == -250 and want[5] == 0)
    seen["a hand along holds it back"] += bool(push and st["v6f"] == 33 and 115200 <= q_ < 144000 and t * m_ >= 128 and want[2] == st["far"])
    seen["far ends"] += st["far"] == 49 and want[2] == 0 and want[1] == n + 1
    seen["slow fade"] += want[4] == 4
    seen["up"] += got[0] > st["away"] >= 0
    seen["back"] += got[1] == st["tc_ctr"] - 1
    seen["trip"] += got[1] > st["tc_ctr"]
    m = -1 if (st["r_q8"] >> 8) < theta else 1
    toward = st["v6f"] and st["slot_consumed"] * m < -128
    seen["limit"] += bool(toward and theta * m >= 128 and got[0] == st["away"] > 0)
    seen["blocked"] += bool(toward and theta * m < 128 and v <= 80 and got[0] > st["away"] >= 0)
    seen["off"] += got[0] < st["away"] <= 0 and st["v6f"]
  assert min(seen.values()) > 50, seen                     # the cases do reach each arm


def test_c10_neutral_word_never_counts():
  """tc_wa 0x7FFF (the twin R-S1-NC): AWAY never rises above 0 from 0 or below and tc_ctr is never written, for MOTOR_W from -32767 up. Planted:
  the same cases on R-S1 (tc_wa 48) do count."""
  nc, on = ref6("R-S1-NC"), ref6("R-S1")
  moved = 0
  for st, theta, t, v in c10_cases(60000, 1911):
    st = dict(st, away=min(st["away"], 0), far=0)            # end A has no neutral word: not raised it is off (test_c10_far_off_when_not_raised)
    a, c = c10_run(nc, st, theta, t, v)
    assert a <= 0 and c == st["tc_ctr"], (st, theta, t, v)
    a, c = c10_run(on, st, theta, t, v)
    moved += a > 0 or c != st["tc_ctr"]
  assert moved > 500
  st = dict(v6f=33, r_q8=-3000 * 256, wop_h0=-32768, slot_consumed=0, away=0, tc_ctr=0, sat_last=0, rl_hi=0, env_k=0, env_w=0)
  assert c10_run(nc, st, 0, 0, 200)[0] == 1                 # the one excluded input, shown


def test_c10_only_shortens():
  """tc_ctr is changed only to tc_n + 1, or by one down to 0 at the lowest in the firm hand's case."""
  ref = ref6("R-S1")
  n = ref.cal.s32("tc_n")
  for st, theta, t, v in c10_cases(20000, 1912):
    _, c = c10_run(ref, st, theta, t, v)
    assert c == st["tc_ctr"] or c == n + 1 > st["tc_ctr"] or (c == st["tc_ctr"] - 1 >= 0 == st["slot_consumed"] and st["env_k"] and abs(t) >= 256)


@pytest.mark.parametrize("off", ["standby", "stock"])
def test_c10_every_run_starts_held_off(off):
  """AWAY is -250 on every gated tick before steering starts, after STANDBY frames (what openpilot sends while disengaged: the stock arm does not run)
  and after stock mode alike, so nothing counts in the first second. Planted: without g_ok_v6's line the old count comes back."""
  def second_start(drop):
    h = H("R-S1")
    if drop:
      real = h.ref.g_ok_v6

      def kept():
        a = h.st("away")
        ok = real()
        h.ref.set("away", a)
        return ok
      h.ref.g_ok_v6 = kept
    h.engage(100, n=40)
    poke_state(h.ref, away=200)
    for _ in range(260):
      h.tick(*((C.MODE_STANDBY, 0) if off == "standby" else ()), speed_raw=100, m_rel=0, m_abs=0, sas16=0)
    h.tick(C.MODE_STANDBY, 0, speed_raw=100, m_rel=0, m_abs=0, sas16=0)
    for _ in range(40):
      if h.tick(C.MODE_DRIVE, 20, speed_raw=100, m_rel=0, m_abs=0, sas16=0)["reason"] == STEER:
        return h.st("away")
    raise AssertionError("did not steer again")
  assert second_start(False) == Q.EDGES["start"]
  assert second_start(True) > Q.EDGES["start"]


def test_c10_mirror_image_differs_only_at_the_hands_threshold():
  """Every sign turned gives the same answer, but at a driver torque of exactly +-256: there +256 is a hand on both sides and -256 on neither (D19)."""
  ref = ref6("R-S1")
  other = 0
  for st, theta, t, v in c10_cases(20000, 1913):
    if (st["r_q8"] >> 8) == theta or st["wop_h0"] == -32768:
      continue                                              # e = 0 has no mirror image
    if st["ang_f"] != 0x7FFFFFFF:                          # the low-pass is read with >> 4, which rounds down: only multiples of 16 have an exact mirror image (else 1 A = 0.006 deg)
      st = dict(st, ang_f=max(st["ang_f"], -0x7FFFFFF0) // 16 * 16)
    sm = dict(st, ang_f=st["ang_f"] if st["ang_f"] == 0x7FFFFFFF else -st["ang_f"], r_q8=-((st["r_q8"] >> 8)) * 256, wop_h0=-st["wop_h0"], slot_consumed=-st["slot_consumed"], far_s=-st["far_s"], env_w=st["env_w"] ^ (0xFFFFFFFF if st["env_w"] > 2 else 0))
    a, b = c10_run(ref, dict(st, r_q8=(st["r_q8"] >> 8) * 256), theta, t, v), c10_run(ref, sm, -theta, -t, v)
    if abs(t) == 256:
      other += a != b
    else:
      assert a == b, (st, theta, t, v)
  assert other > 0


@pytest.mark.parametrize("gap", [161, 40000])
def test_c10_a_full_count_trips_on_its_own_tick(gap):
  """D22's trap: a count reaches its end while the wheel stands inside V5.3's error band, where track_check takes one off before it compares. With tc_n + 1 it trips on that tick, inside the
  band and far outside; planted: with tc_n it does not inside. The counter stays a legal state."""
  def trips(plus):
    ref = ref6("R-S1")
    n = ref.cal.s32("tc_n")
    ref.mem.wr(C.SPEED, "s16", 200)
    ref.mem.wr(C.DRIVER_T, "s16", 0)
    ref.mem.wr(C.G_ADDR, "s16", 344)
    poke_state(ref, v6f=33, r_q8=0, wop_h0=0, slot_consumed=-300, away=n, tc_ctr=2, sat_last=0, rl_hi=0, env_k=0, env_w=0, far=0, far_s=0, rel_x=0, g_cached=344)
    ref._dlim, ref._ffo = 862, 0
    ref.taper_v6(gap)
    assert (ref.st("away"), ref.st("tc_ctr")) == (0, n + 1) and n + 1 <= C.TC_CTR_BOUND
    if not plus:
      poke_state(ref, tc_ctr=n)
    return ref.track_check(gap, 200, -300, C.Q16, C.Q16)
  ref = ref6("R-S1")
  assert (gap <= ref.interp_floor("tc_band_a", 200)) == (gap == 161)
  assert trips(True)
  assert trips(False) == (gap != 161)


def far_state(side, count, slot, last, gap, **kw):
  return dict(dict(v6f=33, r_q8=0, wop_h0=0, slot_consumed=-side * slot, far_s=-side * last, away=-250, tc_ctr=0, sat_last=0, rl_hi=0, env_k=0, far=count), **kw), side * gap


def test_c10_end_a():
  """"End, 40 km/h and more" (D19's A3) at 80 km/h: 4.5 deg off (720 x 160 = 115200) and 1031 slot units (250 counts are 1031.2) or 1032 pushing away: only 1032 counts, only if it does not
  fall; with a hand of 0.5 Nm (128) along with the slot only from 5.6 deg (900 x 160 = 144000), a hand against it changes nothing. Between 540 and 720 it holds, under 540 it runs down. The 50th
  tick ends the steering and asks for the slower fade, unless the torque is over 1,296 u or a release tier is set. With the output pushing toward the reference it never counts. Both sides."""
  ref = ref6("R-S1")
  n = ref.cal.s32("tc_n")
  for side in (1, -1):
    def tick(count, slot, last, gap, t=0, v=160, **kw):
      st, theta = far_state(side, count, slot, last, gap, **kw)
      c10_run(ref, st, theta, t, v)
      return ref.st("far"), ref.st("tc_ctr"), ref.st("rel_x")
    assert tick(7, 1032, 1032, 720) == (8, 0, 0) and tick(7, 1031, 1031, 720)[0] == 7 and tick(7, 1032, 1033, 720)[0] == 7
    assert tick(7, 1032, 1032, 719)[0] == 7 and tick(7, 1032, 1032, 540)[0] == 7 and tick(7, 1032, 1032, 539)[0] == 6 and tick(0, 1032, 1032, 100)[0] == 0
    along = -side                                           # the slot pushes to -side: a hand of that sign goes with it
    assert tick(7, 1032, 1032, 899, t=128 * along)[0] == 7 and tick(7, 1032, 1032, 900, t=128 * along)[0] == 8 and tick(7, 1032, 1032, 899, t=127 * along)[0] == 8
    assert all(tick(7, 1032, 1032, 720, t=-t * along)[0] == 8 for t in (0, 128, 1200)) and tick(7, 1032, 1032, 900, t=1200 * along)[0] == 8
    assert tick(7, -1200, -1200, 900)[0] == 7
    assert tick(48, 1200, 1200, 900) == (49, 0, 0) and tick(49, 1200, 1200, 900) == (0, n + 1, 4)
    assert tick(49, 3857, 3857, 900) == (0, n + 1, 4) and tick(49, 3858, 3858, 900) == (0, n + 1, 0) and tick(49, 1200, 1200, 900, rel_x=3) == (0, n + 1, 3)


def test_c10_end_a_only_with_the_switch():
  """V6's switch (REVIEW 11.204) in place of "no start under 40": on, the count runs by its own rule at 39.5 km/h (79) as at 40; off, everything that counts is cleared on the same tick,
  whatever stood there. Both sides."""
  ref = ref6("R-S1")
  n = ref.cal.s32("tc_n")
  far, wait, near = 1520, 1200, 1000                        # reach at 77, 79, 80: 117040 to 121600, 92400 to 96000, 77000 to 80000
  for side in (1, -1):
    def tick(count, gap, v, slot=1200, last=1200, t=0, on=32, **kw):
      st, theta = far_state(side, count, slot, last, gap, **dict(kw, v6f=1 | on))
      c10_run(ref, st, theta, t, v)
      return ref.st("far"), ref.st("tc_ctr")
    for v in (77, 79, 80):
      assert tick(0, far, v) == (1, 0) and tick(49, far, v) == (0, n + 1) and tick(49, wait, v) == (49, 0) and tick(49, near, v) == (48, 0) and tick(49, far, v, slot=1199) == (49, 0)
      assert tick(0, far, v, on=0) == (0, 0) and tick(49, far, v, on=0, away=249, warn=4990) == (0, 0) and ref.st("away") == -250 and ref.st("warn") == 0


def test_v6_switch():
  """The switch itself, on driven ticks: on from 40.0 km/h, in a run off only under 38.5, on again only from 40.0; not steering, off under 40.0; and past the end of the raise off from 5 km/h over it,
  on again 1.5 km/h lower (553). Planted: a switch without the gap is seen at 39.5."""
  ends = C.v6_cal("R-S1")[1]["v_end"]

  def states(speeds, steer=True):
    h, out = H("R-S1"), []
    h.engage(speeds[0], tgt=0, n=20)
    for v in speeds:
      o = h.tick(*((C.MODE_DRIVE, 0) if steer else (C.MODE_STANDBY, 0)), speed_raw=v, m_rel=0, m_abs=0, sas16=0)
      assert not steer or o["reason"] == STEER
      out.append(bool(h.st("v6f") & C.V6F_ON))
    return out
  assert states((79, 80, 79, 78, 77, 76, 77, 79, 80)) == [False, True, True, True, True, False, False, False, True]
  assert states((80, 79, 80), steer=False)[1:] == [False, True]
  assert states(tuple(ends + d for d in (0, 9, 10, 9, 8, 7, 6))) == [True, True, False, False, False, False, True]
  gap = C.GAP_V_RAW
  try:
    C.GAP_V_RAW = C.FAR_V_RAW
    assert states((80, 79)) == [True, False]
  finally:
    C.GAP_V_RAW = gap


def test_c10_far_off_when_not_raised():
  """Not raised, or not steering: the count, the kept slot and the warning are 0, whatever stood there."""
  ref = ref6("R-S1")
  st, theta = far_state(1, 49, 900, 900, 900, v6f=0, warn=4999)
  assert c10_run(ref, st, theta, 0, 160) == (-250, 0) and whole(ref)[2:4] == (0, 0) and (not WARN or ref.st("warn") == 0)
  ref.mem.wr(C.G_ADDR, "s16", 344)
  poke_state(ref, cal_state=1, steering=0, slot_consumed=500, far=33, far_s=9, rel_x=4, **({"warn": -1} if WARN else {}))
  assert ref.g_ok_v6() and whole(ref)[2:4] == (0, 0) and (not WARN or ref.st("warn") == 0)


def test_c10_slower_fade():
  """After an end by A the release is 6 units a tick (x GINV, rounded up), 8 without the mark, 9 over 1,728 u; a tick that steers drops the mark. From 1,296 u it takes no more than the
  216 ticks V6's hand-over allows."""
  ref = ref6("R-S1")
  ref.mem.wr(C.G_ADDR, "s16", 344)

  def step(rel, steering, slot=900):
    poke_state(ref, cal_state=1, steering=steering, slot_consumed=slot, rel_x=rel)
    assert ref.g_ok_v6()
    return ref.st("rl_rel_slot"), ref.st("rel_x")

  def up(d):
    return -(-(d * ref.st("ginv")) // (1 << C.SLOT_SHIFT))
  assert step(0, 0) == (up(8), 0) and step(4, 0) == (up(6), 4) and step(3, 0) == (up(9), 3)
  assert step(4, 1) == (up(8), 0)
  s, k = (1296 << 10) // 344, 0
  while s > 0:
    s, k = s - step(4, 0, s)[0], k + 1
  assert k <= C.REL_TICKS_MAX == 216 and C.REL_S_MAX == 6 * 216


@pytest.mark.skipif(not WARN, reason="the warning's step is not in")
def test_c10_warning():
  """D19 18.16 in his words, both sides: request at the limit, wheel past the reference by 77: 125 ticks to the warning with no hand; a resting hand of 0.5 Nm or more: 14 a tick; a firm one
  against the request: 3, wherever the wheel is; a firm hand along with it: 14; short of the reference by over 31: - 20; no request at the limit: - 40. Once on it stays, and it ends nothing."""
  ref = ref6("R-S1")
  for side in (1, -1):
    def tick(w, past, t=0, mark=1):
      st = dict(v6f=33, r_q8=side * 1600 * 256, wop_h0=0, slot_consumed=-side * 900, away=-250, tc_ctr=0, sat_last=0, rl_hi=0, env_k=0, env_w=mark, warn=w)
      a, c = c10_run(ref, st, side * (1600 + past), side * t, 160)
      assert c == 0
      return ref.st("warn")
    assert tick(100, 77) == 140 and tick(100, 76) == 100 and tick(100, -31) == 100 and tick(100, -32) == 80 and tick(10, -32) == 0
    assert tick(100, 77, 127) == 140 and tick(100, 77, 128) == 114 and tick(100, 77, -128) == 114 and tick(100, 77, 640) == 114 and tick(100, 77, 641) == 103
    assert tick(100, -500, 641) == 103 and tick(100, -500, -641) == 80 and tick(100, 77, -900) == 114
    assert tick(100, 77, mark=0) == 60 and tick(30, 77, 900, mark=0) == 0
    assert tick(4960, 77) == -1 and tick(4959, 77) == 4999 and tick(-1, -500, mark=0) == -1
    w, k = 0, 0
    while w >= 0:
      w, k = tick(w, 200), k + 1
    assert k == 125


def test_c10_good_side_never_counts():
  """D19's false stand-down: the output pushes toward the reference (88 deg), the wheel is at 60 on the same side and runs back at 25 deg/s, 50 km/h (45 is under tc_wv 97 now): AWAY does not rise at any
  wheel speed. Standing it drains 2; with the output off or the wheel on the other side the same motion counts. Planted: the line before (1 a tick)."""
  ref = ref6("R-S1")
  for side in (1, -1):
    def tick(mw, slot, at=60):
      st = dict(v6f=33, r_q8=side * 88 * 160 * 256, wop_h0=side * mw, slot_consumed=-side * slot, away=30, tc_ctr=0, sat_last=1, rl_hi=0, env_k=0, env_w=0, env_z=0)
      return c10_run(ref, st, side * at * 160, 0, 100)[0]
    assert all(tick(mw, 1500) == 30 for mw in (49, 200, 24000, 32767)) and tick(0, 1500) == 28 and tick(48, 1500) == 28
    assert tick(241, 0) == 32 and tick(240, 0) == tick(200, 0) == 31 and tick(241, 1500, at=-60) == 32      # double only over 5 x tc_wa (30 deg/s)


def test_c10_unwinding_does_not_count():
  """D19's logged drive (28.9 km/h, out of a tight turn): the wheel stands short of the reference, the request is outward at the ceiling, the delivered slot still pushes the
  other way. No count, however long."""
  ref = ref6("R-S1")
  for side in (1, -1):
    for slot in (3000, 300, 0, -300):
      st = dict(v6f=33, r_q8=side * 4800 * 256, wop_h0=0, slot_consumed=side * slot, away=30, tc_ctr=0, sat_last=1, rl_hi=0, env_k=0, env_w=1)
      a, c = c10_run(ref, st, side * 3520, 0, 58)
      assert a <= 30 and c == 0, (side, slot, a)


def test_c10_mark():
  """The mark env_w = 1 is set by mul_shr14_env exactly when the request is outward and 8 |x| >= 7 L; every other call leaves 0. taper_v6 alone never leaves a 1 for a setup
  the envelope makes (env_k is 0 or at least 16)."""
  ref = ref6("R-S1")
  rng = random.Random(1914)
  seen = [0, 0]
  for _ in range(20000):
    lim, side = rng.choice((345, 862, 1036, 1379, 1725, rng.randint(1, 2208))), rng.choice((1, -1))
    x = min(2208, max(0, 7 * lim // 8 + rng.choice((-2, -1, 0, 1, 2, rng.randint(-900, 900))))) * rng.choice((1, -1))
    f = rng.choice((0, 1, 65535, 65536, rng.randrange(65537)))
    ref.mem.wr(C.STOCK_LIM, "s16", lim)
    poke_state(ref, env_w=f if side > 0 else f ^ 0xFFFFFFFF, slot_consumed=rng.randint(-6000, 6000), rl_slot=15)
    ref.mul_shr14_env(x, 48770)
    want = (x >= 0) == (side > 0) and 8 * abs(x) >= 7 * lim
    assert ref.st("env_w") == want, (lim, x, f, side)
    seen[want] += 1
  assert min(seen) > 3000
  assert min(k for k in C.ENV_K_T if k) >= 16


def test_c10_firm_hand_past_the_clamp():
  """D22's cell on the real track_check: the wheel held past the reference at the envelope's end, the output 0. With a hand away from the reference tc_ctr stays at 1 or less
  for 600 ticks; without a hand, with the output pushing outward and with the neutral word it counts as V5.3 does. The planted faults are these four seen from the other side."""
  def run(t, slot, name="R-S1", zone=True):
    ref = ref6(name)
    ref.mem.wr(C.SPEED, "s16", 160)
    ref.mem.wr(C.DRIVER_T, "s16", t)
    ref.mem.wr(C.G_ADDR, "s16", 344)
    ref._dlim, ref._ffo = 862, 0
    top = 0
    poke_state(ref, v6f=33, r_q8=3000 * 256, wop_h0=0, slot_consumed=slot, away=-250, tc_ctr=0, sat_last=0, rl_hi=0, tcf=0)
    for _ in range(600):
      poke_state(ref, away=-250, env_k=16 if zone else 0, env_z=5000, env_w=0, sat_last=0)
      ref.taper_v6(6000)
      if ref.track_check(6000, 160, slot, C.Q16, C.Q16):
        return "trip"
      top = max(top, ref.st("tc_ctr"))
    return top
  hand = -750                                               # 2.9 Nm, away from the reference (the wheel is past it on the positive side)
  assert run(hand, 0) <= 1
  assert run(0, 0) == run(-hand, 0) == run(hand, 0, "R-S1-NC") == run(hand, 0, zone=False) == "trip"
  assert run(hand, -300) == run(hand, -300, "R-S1-NC")      # the output pushes: V5.3's own rule, untouched
