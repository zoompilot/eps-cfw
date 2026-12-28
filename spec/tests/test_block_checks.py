"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Damage while the car drives, and cars the raise is not for: the check of the raised limit's block (scrub6), a bad block
or an unknown assist set, a damaged set_id. Each leaves stock's limit and does not end steering.
"""
import random
import struct

import pytest

from helpers import A, C, HIGH, STEER, IdealWheel, Model, blobs, cal_of, resum, set_cells, set_state


def scrub_until(ref, ok, most):
  """Calls of scrub6 until c6_ok is `ok`."""
  n = 0
  while ref.st("c6_ok") != ok:
    ref.scrub6()
    n += 1
    assert n <= most
  return n


# ---- scrub6 ---------------------------------------------------------------------------------------------------------
def test_a_pass_over_the_block():
  """A sound block is accepted after 18 calls, one per word, and not before. An index out of range starts anew."""
  ref = Model()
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
    assert scrub_until(ref, 1, 18) == 18


def test_every_flipped_bit_is_found():
  """Each bit of the block flipped, at a random point of the pass: seen within two passes at the latest, and from then on
  the limit is stock's. With the bit put back the raise returns."""
  rng = random.Random(65)
  passes = 2 * C.CAL6_WORDS
  worst = 0
  for bit in range(8 * C.CAL6_LENGTH):
    ref = Model()
    ref.stage_magic()
    set_state(ref, set_id=5, ginv=(1 << 24) // 344)
    ref.mem.wr(C.STOCK_LIM, "s16", 1944)
    scrub_until(ref, 1, C.CAL6_WORDS)
    assert ref.raised() and ref.d_limit_v6(0)[0] == 1944
    for _ in range(rng.randrange(C.CAL6_WORDS)):
      ref.scrub6()
    ref.cal6[bit >> 3] ^= 0x80 >> (bit & 7)
    worst = max(worst, scrub_until(ref, 0, passes))
    assert not ref.raised()
    for v in (0, 60, 100, 300):
      assert ref.d_limit_v6(v)[0] == max(C.interp6(C.STK6, v), 862)
    ref.cal6[bit >> 3] ^= 0x80 >> (bit & 7)
    scrub_until(ref, 1, passes)
  assert C.CAL6_WORDS < worst <= passes


def test_a_block_erased_while_steering():
  """Steering goes on, without a fault, and within 60 ticks the raise is gone."""
  rig = IdealWheel()
  rig.engage(speed=40, tgt=200)
  assert rig.st("c6_ok") == 1 and rig.ref.raised()
  rig.ref.cal6[:] = b"\xff" * C.CAL6_LENGTH
  for _ in range(60):
    assert rig.tick(tgt=200, speed=40)["reason"] == STEER and rig.st("cal_state") == 1 and rig.st("fault") == 0
  assert rig.st("c6_ok") == 0 and not rig.ref.raised()


def test_a_random_block_at_power_up():
  """200 random blocks: it steers, and never with the raise."""
  rng = random.Random(84)
  for _ in range(200):
    block = bytes(rng.getrandbits(8) for _ in range(72))
    if C.cal6_check(block) is None:
      continue
    rig = IdealWheel(cal6=block)
    rig.engage(speed=60, tgt=100)
    for _ in range(40):
      assert rig.tick(tgt=100, speed=60)["reason"] == STEER and not rig.ref.raised() and rig.st("c6_ok") == 0


# ---- the same drive with and without the raise ----------------------------------------------------------------------
def ladder(rig, cells=None, steers=True):
  """A drive with large steps of the target while the speed rises, then STANDBY. [(reason, slot)]."""
  if steers:
    rig.engage(speed=60, tgt=100, cells=cells)
  else:
    with pytest.raises(AssertionError, match="never steered"):
      rig.engage(speed=60, tgt=100, cells=cells)
  out = []
  for k in range(500):
    out.append(rig.tick(tgt=(300, -300, 900, 0, -50)[k // 100], speed=60 + (k // 5) % 200, cells=cells))
  out += rig.run(60, mode="S", speed=200, cells=cells)
  return [(o["reason"], o["slot"]) for o in out]


@pytest.mark.parametrize("cells", [set_cells(11), {"set_raw": 0}], ids=["11", "0"])
def test_an_unknown_assist_set_gets_stocks_limit(cells):
  """Sets 11 and 0 don't exist. A calibration with a high limit then does tick for tick what R-S0 does."""
  assert ladder(IdealWheel(), cells, steers=False) == ladder(IdealWheel("R-S0"), cells, steers=False)


@pytest.mark.parametrize("name", [HIGH, "R-S1"])
def test_every_assist_set_is_treated_alike(name):
  """Each of the ten sets gives the slots of set 5, tick for tick."""
  def run(s):
    rig = IdealWheel(name)
    return ladder(rig, set_cells(s)), rig.st("set_id"), rig.ref.raised_code()
  want = run(5)
  assert max(abs(slot) for _, slot in want[0]) > 0 and want[1:] == (5, 1)
  for s in range(1, C.SET_MAX + 1):
    assert run(s) == (want[0], s, 1), s
  ref = Model(name)
  set_state(ref, set_id=0, c6_ok=1)
  assert not ref.raised_code() and not ref.raised()


@pytest.mark.parametrize("wreck", ["erased", "rule", "sum"])
def test_a_bad_block_is_like_no_raise(wreck):
  """Tick for tick the drive of a sound block with raise_mask 0, and no fault."""
  words = list(struct.unpack(">18I", blobs(HIGH)[2]))
  if wreck == "erased":
    bad = b"\xff" * 72
  elif wreck == "rule":
    words[C.CAL6_W_CEIL] = 2209
    bad = C.cal6_bytes(resum(words))
  else:
    words[C.CAL6_W_SUM] ^= 1
    bad = C.cal6_bytes(words)
  assert C.cal6_check(bad) is not None
  no_raise = C.serialise_cal6(dict(cal_of(HIGH)[1], raise_mask=0, tc_wa=C.TC_WA_OFF))
  a, b = IdealWheel(cal6=bad), IdealWheel(cal6=no_raise)
  out = ladder(a)
  assert out == ladder(b)
  assert all(reason not in (C.R_CAL_INVALID, C.R_STATE_FAULT, C.R_SLEW) for reason, _ in out)
  assert a.st("c6_ok") == 0 and b.st("c6_ok") == 1


# ---- set_id ---------------------------------------------------------------------------------------------------------
def test_the_monitors_block_damaged_while_steering():
  """Then the set is not known any more: no raise from the next call on, and steering goes on."""
  rig = IdealWheel()
  rig.engage(speed=60, tgt=100)
  assert rig.st("set_id") == 5 and rig.ref.raised()
  rig.ref.cal53[0] ^= 0x01
  o = rig.tick(tgt=100, speed=60)
  assert rig.st("set_id") == 0 and not rig.ref.raised() and o["reason"] == STEER
  assert all(o["reason"] == STEER for o in rig.run(50, tgt=100, speed=60))


@pytest.mark.parametrize("bad", [11, 37, 255])
def test_a_damaged_set_id(bad):
  """Out of range on a call that may steer it is a STATE_FAULT. On the first angle frame stage_v53 has written it anew
  before anything uses it: 5, or 0 with a damaged monitors' block."""
  rig = IdealWheel()
  rig.engage(speed=60, tgt=100)
  rig.ref.set("set_id", bad)
  assert rig.tick(tgt=100, speed=60)["reason"] == C.R_STATE_FAULT
  for wreck in (False, True):
    rig = IdealWheel()
    rig.run(30, mode=None, speed=60)
    if wreck:
      rig.ref.cal53[0] ^= 0x01
    rig.ref.set("set_id", bad)
    assert not rig.ref.entry_live()
    rig.tick(mode="S", speed=60)
    assert rig.st("set_id") == (0 if wreck else 5)


def test_stocks_motor_authority_has_no_flag():
  """AUTH_LOST is a bit of the report that nothing sets: neither a low motor authority nor stock's voltage limit."""
  for allowed in (0, 2048, 2559, 2560):
    for limp in (0, C.LIMP_BIT):
      ref = Model()
      ref.mem.wr(C.REQ_WORD, "u16", limp)
      ref.tick(dict(A.default_inputs(), allowed=allowed))
      assert ref.st("v53f") & C.V53F_AUTH_LOST == 0, (allowed, limp)
