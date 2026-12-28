"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The envelope of the raised torque limit: past the largest allowed angle the outward torque fades to 0 within a few
degrees (envelope, taper_v6, mul_shr14_env).
"""
import copy
import random

import pytest

from helpers import A, C, HIGH, STEER, IdealWheel, Model, set_state

S32_MIN, S32_MAX = -(1 << 31), (1 << 31) - 1


def lock_taper(ref, theta_a):
  """The gain of the end stop alone."""
  room = ref.cal.s32("taper_zero_a") - abs(theta_a)
  return min(C.Q16, max(room, 0) * ref.cal.s32("taper_slope_q16"))


def outward_gain(ref, negative):
  """The gain in env_w as it applies to a torque of this sign; above Q16 is "not outward"."""
  return ref.st("env_w") ^ (0xFFFFFFFF if negative else 0)


# ---- its end and its slope ------------------------------------------------------------------------------------------
def test_env_k_of():
  """The slope for a width w is 2^16 over the power of two at or below w, and 2^16 / 240 at the smallest width."""
  for w in range(241, 4701):
    assert C.env_k_of(w) == 65536 >> (w.bit_length() - 1)
  assert [C.env_k_of(w) for w in (240, 241, 255, 256, 511, 512, 4700)] == [273, 512, 512, 256, 256, 128, 16]


def test_envelope_words():
  """The fade is a sixteenth of the clamp wide, at least 240 A. Off with V6F_ON off and without a known assist set."""
  ref = Model()
  ref.set("set_id", 5)
  ref.envelope(240 * 16)
  assert ref.st("env_k") == 0
  ref.set("v6f", C.V6F_ON)
  for w, k in ((240, 273), (241, 512), (255, 512), (256, 256), (511, 256), (512, 128), (4700, 16)):
    ref.envelope(w * 16)
    assert (ref.st("env_k"), ref.st("env_z")) == (k, w * 17)
  ref.envelope(100)
  assert (ref.st("env_k"), ref.st("env_z")) == (273, 340)
  for set_id in range(C.SET_MAX + 1):
    ref.set("set_id", set_id)
    ref.envelope(5000)
    assert (ref.st("env_k") != 0) == (set_id != 0), set_id


# ---- taper_v6 -------------------------------------------------------------------------------------------------------
def test_without_an_envelope_only_the_end_stop_is_left():
  ref = Model()
  ref.set("env_k", 0)
  edge = 3 * (1 << 15) * C.A_PER_M16 + 160
  for env_z in (0, -1, 123456):
    ref.set("env_z", env_z)
    for theta in list(range(-edge, edge + 1, 7)) + [S32_MIN, S32_MAX, S32_MIN + 1]:
      assert ref.taper_v6(theta) == lock_taper(ref, theta), theta
  for theta in range(-80000, 80001):
    assert ref.taper_v6(theta) == lock_taper(ref, theta)


@pytest.mark.parametrize("deg", [10, 24, 24.1, 25.5, 25.6, 100, 470])
def test_the_fade(deg):
  """Every angle across the fade with the wheel at rest: the gain never rises with the angle, is 0 from env_z on, the
  same on both sides, reported as ZONE wherever it is below 1, and the fade starts at most 65536 / env_k before env_z.
  taper_v6 returns the end stop's gain; the envelope's is in env_w, inverted for angles below 0."""
  ref = Model()
  set_state(ref, set_id=5, v6f=C.V6F_ON)
  lim = int(deg * 160)
  ref.envelope(lim)
  end, slope = ref.st("env_z"), ref.st("env_k")
  w = max(lim >> 4, 240)
  assert end == lim + w and slope == C.env_k_of(w)

  def gain(a):
    return 0 if a >= end else min(65536, min(end - a, 8192) * slope)
  last = 65536
  for a in range(0, end + 400):
    for theta in (a, -a):
      set_state(ref, v6f=0, env_w=0x12345678, ang_f=theta * 16)
      assert ref.taper_v6(theta) == lock_taper(ref, theta)
      assert ref.st("env_w") == (gain(a) ^ 0xFFFFFFFF if theta < 0 else gain(a))
      assert bool(ref.st("v6f") & C.V6F_ZONE) == (gain(a) < 65536)
    assert gain(a) <= last
    last = gain(a)
  assert end - min(a for a in range(end + 1) if gain(a) < 65536) <= -(-65536 // slope)


def test_damaged_envelope_words_keep_the_gain_in_range():
  ref = Model()
  for env_z in (S32_MIN, -1, 0, 1, S32_MAX):
    for env_k in (0, 1, 273, 512, 0xFFFF):
      set_state(ref, env_z=env_z, env_k=env_k)
      for theta in (0, 1, -1, 5000, S32_MIN, S32_MAX):
        assert 0 <= ref.taper_v6(theta) <= 65536


# ---- mul_shr14_env --------------------------------------------------------------------------------------------------
def cut_wanted(a, b, env_w, slot, rl):
  """The product in slot units, stated a second time with exact integers: cut by the gain when it is outward, but no
  nearer to 0 than one step of the rate limit from the last slot."""
  plain = A.mul_shr(a, b, 14)
  f = env_w ^ (0xFFFFFFFF if a < 0 else 0)
  if f >= 65536:
    return plain
  slowest = (slot if a < 0 else -slot) - rl
  m = min(abs(plain), max(abs(plain) * f // 65536, slowest))
  return -m if a < 0 else m


def test_the_cut_against_exact_integers():
  """Random demands, gains, slots and values of env_w. The result lies between 0 and the plain product and equals it
  outside the fade. Only env_w is written: 1 where the demand was outward and at 7/8 of the limit or more, else 0."""
  rng = random.Random(10)
  ref = Model()
  cut = held = 0
  marks = [0, 1, 0xFFFF, 0x10000, 0x10001, 0x7FFFFFFF, 0x80000000, 0xFFFEFFFF, 0xFFFF0000, 0xFFFFFFFE, 0xFFFFFFFF]
  for _ in range(40000):
    a = rng.choice((rng.randint(-2208, 2208), 0, 2208, -2208))
    b = rng.choice((rng.randint(64, 1 << 18), (1 << 24) // rng.randint(64, 4096), 1 << 18))
    if a % 2 and rng.random() < 0.5:    # a product next to a multiple of 2^14, where the rounding shows
      b = rng.choice((0, 1, -1)) * pow(abs(a), -1, 1 << 14) % (1 << 14) + (rng.randint(1, 15) << 14)
    env_w = rng.choice(marks + [rng.getrandbits(32), rng.randint(0, 65535), rng.randint(0, 65535) ^ 0xFFFFFFFF])
    plain = A.mul_shr(a, b, 14)
    slot = rng.choice((rng.randint(-32767, 32767), max(-32767, min(32767, -plain + rng.randint(-200, 200))), 0))
    rl, lim = rng.randint(1, 100), rng.choice((345, 862, 1724))
    set_state(ref, env_w=env_w, slot_consumed=slot, rl_slot=rl)
    ref.mem.wr(C.STOCK_LIM, "s16", lim)
    before = dict(ref.mem.b)
    f = outward_gain(ref, a < 0)
    got = ref.mul_shr14_env(a, b)
    assert ref.st("env_w") == (f <= 65536 and 8 * abs(a) >= 7 * lim)
    ref.set("env_w", env_w)
    assert dict(ref.mem.b) == before
    assert got == cut_wanted(a, b, env_w, slot, rl)
    assert 0 <= got <= plain if plain >= 0 else plain <= got <= 0
    if f >= 65536:
      assert got == plain
    else:
      cut += got != plain
      held += abs(got) > abs(plain) * f // 65536
  assert cut > 1000 and held > 100


def test_the_products_width():
  """The C code keeps the low 32 bits of each product. The model refuses any call where that would lose some; the
  largest a tick can bring is far inside."""
  ref = Model()
  set_state(ref, env_w=0x10000)
  assert C.D_LIMIT_V6_MAX * ((1 << C.GINV_SHIFT) // C.CAL_BOUNDS["g_min"][0]) == 578813952
  for a in (2208, -16383):
    assert ref.mul_shr14_env(a, 1 << 18) == A.mul_shr(a, 1 << 18, 14)
  for a, b in ((16384, 1 << 18), (-16384, 1 << 18), (2208, 1 << 21), (S32_MAX, 64), (1, -1)):
    set_state(ref, env_w=0x10000)
    with pytest.raises(A.WidthError):
      ref.mul_shr14_env(a, b)
  set_state(ref, env_w=0xFFFF)
  assert ref.mul_shr14_env(2208, 1 << 18) == (2208 << 4) * 0xFFFF >> 16
  set_state(ref, env_w=0xFFFF)
  with pytest.raises(A.WidthError):
    ref.mul_shr14_env(4097, 1 << 18)


def test_the_envelope_never_looks_like_the_rate_limit():
  """A demand the rate limit would follow in full without the envelope is still followed in full with it. Otherwise
  sat_last would be 1 in the fade and hold track_check back. A cut without the limit to one step would do that."""
  rng = random.Random(13)
  ref = Model()
  n = {"with": 0, "without": 0, "cut": 0}
  for _ in range(40000):
    a = rng.choice((-1, 1)) * rng.randint(1, 2208)
    b, rl, f = (1 << 24) // rng.randint(64, 4096), rng.randint(1, 100), rng.randint(0, 65535)
    plain = -A.mul_shr(a, b, 14)
    slot = plain + rng.randint(-rl, rl)
    if not -32767 <= slot <= 32767:
      continue
    set_state(ref, env_w=f ^ (0xFFFFFFFF if a < 0 else 0), slot_consumed=slot, rl_slot=rl)
    got, naive = -ref.mul_shr14_env(a, b), -A.mul_shr(a, b * f >> 16, 14)
    n["with"] += not slot - rl <= got <= slot + rl
    n["without"] += not slot - rl <= naive <= slot + rl
    n["cut"] += got != plain
  assert n["with"] == 0 and n["cut"] > 1000 and n["without"] > 1000


# ---- in a drive -----------------------------------------------------------------------------------------------------
def drive_into_the_fade(rig, hold=400, v0=120, v1=300, tgt=1000):
  """A target far past the clamp, held at 60 km/h: the reference stops at the clamp, where there still is full torque.
  Then the speed rises, the clamp falls under the wheel, and the wheel gets into the fade."""
  rows = rig.run(hold, tgt=tgt, speed=v0)
  for v in range(v0, v1):
    rows += rig.run(2, tgt=tgt, speed=v)
  return rows


def in_a_run():
  rig = IdealWheel()
  rig.engage(speed=120, tgt=100)
  return rig


def test_a_drive_into_the_fade():
  """No refusal by the slew monitor, and its own look at the envelope never disagrees. The switch V6F_ON stays on until
  5 km/h past the end of the raise."""
  rig, flags = in_a_run(), []
  tick = rig.tick

  def noted(**kw):
    o = tick(**kw)
    flags.append(rig.st("v6f"))         # read on every tick: page LIMIT clears them when it is sent
    return o
  rig.tick = noted
  assert all(o["reason"] != C.R_SLEW for o in drive_into_the_fade(rig))
  assert not any(f & C.V6F_TWIN for f in flags) and sum(bool(f & C.V6F_ZONE) for f in flags) > 100
  off = 400 + 2 * ((rig.ref.cal6_u32(C.CAL6_W_LIM) >> 16) + C.SEAM_OFF - 120)
  assert not flags[-1] & C.V6F_ON and all(f & C.V6F_ON for f in flags[:off])


def test_in_the_fade_the_output_only_shrinks():
  """Every product in such a drive lies between 0 and the plain one, also with env_w damaged on some ticks. Where the
  gain is 0 the request falls by one step of the rate limit per tick."""
  rig = in_a_run()
  ref, real = rig.ref, rig.ref.mul_shr14_env
  n = {"calls": 0, "cut": 0}
  rng = random.Random(3)

  def checked(a, b):
    if rng.random() < 0.1:
      set_state(ref, env_w=rng.getrandbits(32))
    f, plain = outward_gain(ref, a < 0), A.mul_shr(a, b, 14)
    got = real(a, b)
    assert b > 0 and (0 <= got <= plain if plain >= 0 else plain <= got <= 0)
    n["calls"] += 1
    n["cut"] += got != plain
    if f == 0 and a != 0:
      slowest = (ref.st("slot_consumed") if a < 0 else -ref.st("slot_consumed")) - ref.st("rl_slot")
      assert abs(got) == min(abs(plain), max(0, slowest))
    return got
  ref.mul_shr14_env = checked
  assert all(o["reason"] != C.R_SLEW for o in drive_into_the_fade(rig))
  assert n["calls"] > 0 and n["cut"] > 0


def test_track_check_sees_only_the_end_stop():
  """The gain that track_check gets is the end stop's, in the fade too: the envelope is no excuse for not following."""
  rig = in_a_run()
  ref, real = rig.ref, rig.ref.track_check
  n = {"all": 0, "fade": 0}

  def checked(theta_a, v_raw, s, gain, taper_k):
    assert taper_k == lock_taper(ref, theta_a)
    n["all"] += 1
    n["fade"] += bool(ref.st("v6f") & C.V6F_ZONE)
    return real(theta_a, v_raw, s, gain, taper_k)
  ref.track_check = checked
  drive_into_the_fade(rig)
  assert n["all"] > n["fade"] > 0


def test_env_w_of_the_last_tick_has_no_effect():
  """On a tick after a hand-over, taper_v6 has written env_w and stage_output has not used it. The next tick writes it
  anew before it is read: whatever stood there, the outputs and the whole memory are the same."""
  before = in_a_run()
  drive_into_the_fade(before, v1=200)
  over = copy.deepcopy(before)
  assert over.tick(tgt=1000, speed=200, poke=[("law_latched", 1)])["reason"] == C.R_AUTHORITY_ZERO
  assert min(outward_gain(over.ref, False), outward_gain(over.ref, True)) < 65536
  runs = []
  for env_w in (None, over.st("env_w"), 0, 0xFFFFFFFF, 0x10000, 0xFFFF0000, 1):
    rig = copy.deepcopy(before)
    if env_w is not None:
      rig.ref.set("env_w", env_w)
    o = rig.tick(tgt=1000, speed=200)
    assert o["reason"] == STEER
    runs.append((o["slot"], o["tx_fast"], o["tx_slow"], dict(rig.ref.mem.b)))
  assert all(r == runs[0] for r in runs)
