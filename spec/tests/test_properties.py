"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Rules that hold on every tick, whatever the inputs are, checked on random drives with fixed seeds:
  the slot moves by no more than the rate limit, or the release step on the way to 0
  the torque stays inside its limit, the integrator and the feed-forward inside theirs, the reference inside the clamp
  while it does not steer the slot runs back to 0
  in stock mode nothing outside the state block changes
  the target comes from good frames only, and after a missed call a fresh STANDBY has to come first
  the reports count, and never say ARMED before the frames stop
Every product and sum is checked for its width as well: the model raises WidthError if one does not fit.
"""
import collections
import fractions
import math
import random

import pytest

from helpers import A, C, HIGH, STEER, Driver, Model, random_drive, seeds

BLOCK = range(C.STATE_BASE, C.STATE_BASE + C.STATE_SIZE)
ON_PATH = (STEER, C.R_AUTHORITY_ZERO)
CALS = ("R-S1", "K-S0", HIGH)
TESTED = {C.SLOT, C.DAMP_CELL, C.RQ_CELL}       # dead_cells flips, reads and restores them on every tick


def exact(cal, table, v_raw):
  """A table's value at a speed on the exact straight line, rounded down."""
  axis = [cal.s32("spd_axis", i) for i in range(C.N_SPD)]
  y = [cal.s32(table, i) for i in range(C.N_SPD)]
  v = min(max(v_raw, 0), C.SPEED_MAX_RAW)
  if v >= axis[-1]:
    return y[-1]
  i = max(k for k in range(C.N_SPD - 1) if axis[k] <= v)
  return math.floor(y[i] + fractions.Fraction((y[i + 1] - y[i]) * (v - axis[i]), axis[i + 1] - axis[i]))


class Watched(Model):
  """The model, noting whether the last call was one in stock mode."""

  def fw_tick_body(self):
    self.in_stock_mode = False
    super().fw_tick_body()

  def stock_mode(self, *args):
    self.in_stock_mode = True
    super().stock_mode(*args)


class Watch:
  """Runs a model on inputs and checks every rule after every tick."""

  def __init__(self, cal):
    self.ref = Watched(cal)
    self.t = -1
    self.slot = 0                       # what stock used on the last tick
    self.i = self.r = 0                 # integrator and reference of the last tick, None if it did not steer
    self.ctr = None
    self.armed_sent = 0
    self.restart = C.CTR_RESTART_FRAMES
    self.fade_full = False
    self.end_stop = 0                   # ticks in it with the output outward
    self.targets = {0}                  # targets of the good frames since the last gap
    self.standby = self.drive = False   # a good STANDBY has come since then, and a DRIVE after it
    self.last_good = None

  def tick(self, inp):
    ref = self.ref
    self.t += 1
    if self.fade_full and inp["fade_state"] == 1:       # the controller has ended stock's fade: it stays full
      inp.update(fade_state=2, fade_gain=C.FADE_FULL_GAIN, fade_integ=C.FADE_FULL_GAIN << 15)
    ctr_before, seen_one = ref.mem.rd(C.P_CTR, "u8"), ref.mem.rd(C.P_RX, "u8") & 0x20
    self.limit_word = inp["stock_lim"] if "stock_lim" in inp else ref.mem.rd(C.STOCK_LIM, "s16")
    o = ref.tick(dict(inp))
    self.fade_full = o["called"] and (self.fade_full or any(a == C.FADE_GAIN for a, _ in o["writes"]))
    if not o["called"]:
      assert inp.get("unforeseen") or not self.armed_sent, (self.t, "the last report before a gap says ARMED")
      self.slot, self.i, self.r, self.restart, self.armed_sent = 0, None, None, C.CTR_RESTART_FRAMES, 0
      self.forget()
      return o
    if ref._gap:                        # the controller has seen that calls were missed, and started anew
      self.slot = 0
      self.restart = C.CTR_RESTART_FRAMES
      self.forget()
    self.command(inp, o, None if seen_one else -1, ctr_before)
    before = self.delivered(inp, o)
    self.writes(o)
    self.slew(inp, o, before)
    self.limits(inp, o, before)
    self.integrator(o)
    self.reference(inp, o)
    self.reports(o)
    self.transmit(o)
    self.slot = ref.mem.rd(C.SLOT, "s16")
    return o

  def forget(self):
    self.targets, self.standby, self.drive, self.last_good = set(), False, False, None

  def command(self, inp, o, no_ctr, ctr_before):
    """The target is the one of a good frame: the right checksum, and a counter other than that of the frame before and of
    the last good one. After a gap it takes a good STANDBY and then a good DRIVE to steer, to a target sent since."""
    fr = inp["frame"]
    if fr is not None:
      f = A.parse_243(fr)
      if A.frame_checksum(fr) == fr[7] and f["ctr"] not in (self.last_good, ctr_before if no_ctr is None else no_ctr):
        self.last_good = f["ctr"]
        t14 = (f["p8"] & 3) << 12 | f["pa"]
        self.targets.add((t14 - 0x4000 if t14 & 0x2000 else t14) * C.A_PER_TGT)
        mode = f["p8"] >> 6 & 3 if f["req"] == C.REQ_ZERO and f["p8"] >> 8 == C.MARKER else 0
        self.drive = self.standby and mode == C.MODE_DRIVE
        self.standby = mode == C.MODE_STANDBY or self.drive
    if o["reason"] == STEER:
      assert self.drive and self.ref.st("tgt_acc") in self.targets

  def delivered(self, inp, o):
    """The last slot as it reached the motor: with stock's fade still running, only a part of it."""
    if o["reason"] in ON_PATH and inp["fade_state"] == 1 and inp["fade_gain"] < C.FADE_FULL_GAIN:
      return (abs(self.slot) * max(0, inp["fade_gain"]) >> 10) * (1 if self.slot >= 0 else -1)
    return self.slot

  def writes(self, o):
    """Only the state block, the slot and the fade, and in all modes the cells that dead_cells tests and restores."""
    allowed = {**C.ALLOWED_STOCK_WRITES, C.DAMP_CELL: 2, C.RQ_CELL: 2, C.FAULT_WORD: 2}
    for a, n in o["writes"]:
      assert not any(a < f + 4 and f < a + n for f in C.FORBIDDEN_WRITES), hex(a)
      assert a in BLOCK and a + n <= BLOCK.stop or allowed.get(a) == n, hex(a)
    fade = {a for a, _ in o["writes"]} & {C.FADE_INTEG}
    assert not fade or o["reason"] in ON_PATH

  def slew(self, inp, o, before):
    ref, s, reason = self.ref, o["slot"], o["reason"]
    if inp.get("speed_bad") and ref.st("mode_class") == 1:
      assert reason != STEER, "it steers without a trusted speed"
    if ref.in_stock_mode:
      assert s == inp["slot_entry"] and reason == C.R_NO_REQUEST
      return
    step, down = ref.st("rl_slot"), ref.st("rl_rel_slot")
    if reason == STEER:
      if abs(s - before) > step:        # only a fall may be faster: the release step, not past 0
        assert abs(s) < abs(before) and s * before >= 0 and abs(s - before) <= max(step, down)
    elif reason in (C.R_CAL_INVALID, C.R_STATE_FAULT, C.R_SLEW):
      assert s == 0
    elif reason != C.R_AUTHORITY_ZERO or before:
      want = 0 if down == 0 or abs(before) <= down else before - math.copysign(down, before)
      assert s == want, (reason, s, before, down)

  def limits(self, inp, o, before):
    """The torque inside our limit and the word of stock's table. After a drop of the limit the slot comes down at the
    rate limit; it never grows above it."""
    if o["reason"] != STEER:
      return
    ref, word, table_max = self.ref, self.limit_word, self.ref.cal6_u32(C.CAL6_W_LIM) & 0xFFFF
    lim = min(ref.cal.s32("d_max"), word if 1 <= word <= table_max else table_max)
    assert abs(ref._x) <= ref._dlim <= lim
    top = A.mul_shr(lim, ref.st("ginv"), C.SLOT_SHIFT)
    s = o["slot"]
    if abs(s) > top:
      assert abs(s) <= abs(before) - min(ref.st("rl_slot"), ref.st("rl_rel_slot"))
    v = A.sat(inp["speed_raw"], 0, C.SPEED_MAX_RAW)
    assert abs(ref._ff) <= exact(ref.cal, "ffcap_d", v)

  def integrator(self, o):
    """Inside its table and the limit, and in the end stop it never grows while the output pushes outward."""
    ref, i = self.ref, o["i_q16"]
    if o["reason"] != STEER:
      self.i = None if o["reason"] != C.R_AUTHORITY_ZERO else i
      return
    v = A.sat(ref.rd(C.SPEED, "s16"), 0, C.SPEED_MAX_RAW)
    assert abs(i) <= min(exact(ref.cal, "i_max_q16", v), ref._dlim * C.Q16)
    theta = ref.st("theta16") * C.A_PER_M16 + A.rtz(ref.st("trim_app") * C.A_PER_M16, 8)
    in_end_stop = (ref.cal.s32("taper_zero_a") - abs(theta)) * ref.cal.s32("taper_slope_q16") < C.Q16
    old = self.i or 0
    if in_end_stop and o["d_pre"] * theta > 0:
      self.end_stop += 1
      assert abs(i) <= abs(old) and (i - old) * theta <= 0
    self.i = i

  def reference(self, inp, o):
    """Inside the clamp, and never faster than its rate, but when a rising speed pulls the clamp below it."""
    ref, r = self.ref, self.ref.st("r_q8")
    if o["reason"] == STEER:
      top, rate = ref._lim * C.Q8, ref._rate
      assert abs(r) <= top and abs(ref.st("v_q8")) <= rate
      if self.r is not None and abs(r - self.r) > rate:
        assert abs(r) == top and abs(r) < abs(self.r) and r * self.r > 0
    self.r = r if o["reason"] in ON_PATH else None

  def reports(self, o):
    """Counter 0 and page IDENT on the first two pairs after a pause, then 1 to 15 without a gap."""
    ref = self.ref
    if o["tx_pending"]:
      assert o["tx_pending"] == 3
      fast, slow = A.decode_fast(o["tx_fast"]), A.decode_slow(o["tx_slow"])
      assert fast["chk_ok"] and slow["chk_ok"] and slow["layout"] == C.LAYOUT_VERSION and slow["ctr"] == fast["ctr"]
      if self.restart:
        assert fast["ctr"] == 0 and slow["page"] == C.PAGE_IDENT
        self.restart -= 1
      else:
        assert fast["ctr"] == (1 if self.ctr >= 15 else self.ctr + 1)
      self.ctr, self.armed_sent = fast["ctr"], fast["armed"]
      if fast["reason"] == STEER:
        assert fast["armed"] and fast["running"]
      if fast["fault"] or fast["reason"] in (C.R_STOCK_INHIBIT, C.R_CAL_INVALID, C.R_MODE_SWITCH_PENDING):
        assert not fast["armed"]
    if self.armed_sent:
      assert ref.armed_bit(), "it was disarmed without a report"
    if ref.st("mode_class") == 0 or ref.st("magic") != C.STATE_MAGIC:
      self.restart = C.CTR_RESTART_FRAMES

  @staticmethod
  def transmit(o):
    """Only the two message buffers, and the pending word of a frame that was taken."""
    want = {}
    for bit, h in ((1, C.TX_HANDLE_FAST), (2, C.TX_HANDLE_SLOW)):
      if o["tx_pending"] & bit:
        want[C.TX_BUF[h]] = 8
        if h in o["tx_sent"]:
          want[C.TX_PEND[h]] = 2
    assert dict(o["tx_writes"]) == want and len(o["tx_writes"]) == len(want)
    assert all(C.ALLOWED_TX_WRITES[a] == n for a, n in want.items())


def run(cal, rng, n=400, gaps=True):
  """One watched random drive: what the ticks were, by reason code, and the gaps."""
  w, seen = Watch(cal), collections.Counter()
  for inp in random_drive(rng, n, gaps):
    o = w.tick(inp)
    seen["called" if o["called"] else "gap"] += 1
    if o["called"]:
      seen[o["reason"]] += 1
      seen["steers after a gap"] += o["reason"] == STEER and seen["gap"] > 0
      seen["stock mode"] += w.ref.in_stock_mode
  seen["end stop"] = w.end_stop
  return seen


@pytest.mark.parametrize("cal", CALS)
def test_every_rule_on_random_drives(cal):
  """Without gaps, so that each drive is long. The counts show that the rules met what they are about."""
  seen = sum((run(cal, rng, gaps=False) for rng in seeds(30, base=0x5EED)), collections.Counter())
  assert seen[STEER] > 1000 and seen["stock mode"] > 100 and seen["end stop"] > 50 and not seen["gap"]
  assert len([k for k in seen if isinstance(k, int)]) >= 6


@pytest.mark.parametrize("cal", CALS)
def test_after_a_gap_a_fresh_standby_and_drive_come_first(cal):
  """Stock leaves the controller out for 1 to 100 ticks, with or without a sign on the tick before."""
  seen = sum((run(cal, rng, 600) for rng in seeds(30, base=0xF0)), collections.Counter())
  assert seen["gap"] > 500 and seen["steers after a gap"] > 300 and seen[C.R_CALL_GAP] > 0


@pytest.mark.parametrize("foreseen", [True, False])
def test_a_drive_right_after_a_gap_does_not_steer(foreseen):
  """The frames go on with DRIVE as if nothing had been. A STANDBY has to come first, whatever the gap's length."""
  for gap in (1, 2, 3, 49, 50, 100):
    d = Driver(Model("R-S1"))
    d.arm_and_drive(50, tgt=20)
    assert d.st("steering") == 1
    if foreseen:
      d.drive(20, lk_torque_on=0, fade_state=0)
    for _ in range(gap):
      d.drive(20, called=False, fade_state=0, fade_gain=0, fade_integ=0)
    for _ in range(100):
      assert d.drive(20)["reason"] in (C.R_CALL_GAP, C.R_MODE_SWITCH_PENDING)
      assert not d.st("armed") and d.ref.mem.rd(C.SLOT, "s16") == 0
    d.standby(20)
    assert d.drive(20)["reason"] == STEER


def test_a_good_frame_never_repeats_the_last_good_ones_counter():
  """Stock compares a counter with the frame before, good or bad. The controller compares it with the last good frame:
  with a damaged frame in between, an old one sent again would pass stock's test."""
  d = Driver(Model("R-S1"))
  d.arm_and_drive(50, tgt=20)
  target, ctr = d.st("tgt_acc"), d.ctr
  d.tick(A.angle_frame((ctr + 1) & 0xF, C.MODE_DRIVE, 21, chk=0))
  d.tick(A.angle_frame(ctr, C.MODE_DRIVE, 22))
  assert d.st("tgt_acc") == target == 20 * C.A_PER_TGT
  d.tick(A.angle_frame((ctr + 1) & 0xF, C.MODE_DRIVE, 22))
  assert d.st("tgt_acc") == 22 * C.A_PER_TGT


# ---- the integrator ------------------------------------------------------------------------------------------------
def test_the_integrator_fills_up_to_its_table():
  """The wheel held 0.6 deg off the target. It fills to its largest value at that speed and stays there."""
  for v in (0, 160):
    d = Driver(Model("R-S1"), speed_raw=v)
    d.arm_and_drive(4000, tgt=6)
    assert d.st("i_q16") == exact(d.ref.cal, "i_max_q16", v) < d.ref._dlim * C.Q16


def test_the_integrator_stands_still_in_the_end_stop():
  """The wheel held 1 deg short of the target. At 420 deg it learns; at 440 deg, where the output fades, it does not."""
  for deg, learns in ((420, True), (440, False), (-420, True), (-440, False)):
    m = -deg * 16
    d = Driver(Model("R-S1"), speed_raw=0, m_rel=m, m_abs=m, sas16=deg * 16)
    d.arm_and_drive(60, tgt=deg * 10 + (10 if deg > 0 else -10))
    assert d.st("steering") == 1 and d.st("d_pre") * deg > 0
    assert d.st("i_q16") * deg > 0 if learns else d.st("i_q16") == 0


# ---- the rate limit and the release --------------------------------------------------------------------------------
def test_the_rate_limit_under_stress():
  """Long runs with wide swings of the target and wild sensors."""
  rng = random.Random(7)
  for g in (128, 344, 1024):
    d = Driver(Model("R-S1"), G=g, speed_raw=20)
    d.arm_and_drive(5)
    before, tgt = d.st("slot_consumed"), 0
    for _ in range(3000):
      tgt = max(-4000, min(4000, tgt + rng.randint(-300, 300)))
      s = d.drive(tgt, m_rel=rng.randint(-3000, 3000), motor_w=rng.randint(-32768, 32767),
                  drv_raw=rng.choice([0, rng.randint(-600, 600)]))["slot"]
      if abs(s - before) > d.st("rl_slot"):
        assert abs(s) < abs(before) and s * before >= 0 and abs(s - before) <= max(d.st("rl_slot"), d.st("rl_rel_slot"))
      before = s
    assert d.st("rl_slot") >= 1


def test_a_release_takes_no_longer_than_its_step_says():
  d = Driver(Model("K-S0"), speed_raw=20)
  start = d.arm_and_drive(300, tgt=-300)["slot"]
  assert start > 0
  n = 0
  while d.tick(d.frame(0, 0))["slot"]:                # a mode that does not exist ends it
    n += 1
    step = d.st("rl_rel_slot")
  assert n + 1 == -(-start // step)


# ---- the state block and stock mode --------------------------------------------------------------------------------
def outside(o):
  """The cells outside the state block that a tick wrote."""
  return {a for a, _ in o["writes"] if a not in BLOCK}


def test_without_a_frame_nothing_is_written_outside_the_state_block():
  """But for the cells dead_cells tests on every tick and puts back: they keep their values."""
  d = Driver(Model("R-S1"))
  for _ in range(200):
    o = d.tick()
    assert outside(o) <= TESTED
    assert all(d.ref.mem.rd(a, "s16") == 0 for a in TESTED)


def test_stock_mode_writes_no_torque():
  """After any drive, from the first good stock frame on: the slot keeps stock's value, and only the tick that leaves
  angle mode sends a report, one that does not say ARMED."""
  for rng in seeds(15, base=0xB0):
    d = Driver(Watched("R-S1"))
    for inp in random_drive(rng, 150, gaps=False):
      d.ref.tick(inp)
    was_angle = d.st("mode_class")
    for k in range(200):
      fr = A.torque_frame(k & 0xF, rng.randint(0, 0xFFF)) if k % 2 == 0 else None
      slot = rng.randint(-512, 512)
      o = d.tick(fr, slot_entry=slot)
      if d.ref.in_stock_mode:
        assert outside(o) <= TESTED and d.ref.mem.rd(C.SLOT, "s16") == slot
        assert not o["tx_pending"] or was_angle and not A.decode_fast(o["tx_fast"])["armed"]
        was_angle = 0
    assert d.ref.in_stock_mode


def test_nothing_survives_a_wrong_magic():
  """A block full of noise behaves like one of zeros, byte for byte."""
  for rng in seeds(15, base=0xC0):
    zeros, noise = Model("R-S1"), Model("R-S1")
    noise.mem.wr_bytes(C.STATE_BASE, bytes([0]) + bytes(rng.randrange(256) for _ in range(C.TK_KEEP_OFF - 1)))
    for inp in random_drive(rng, 120, gaps=False):
      a, b = zeros.tick(dict(inp)), noise.tick(dict(inp))
      assert a["slot"] == b["slot"] and a["writes"] == b["writes"]
    assert zeros.mem.rd_bytes(C.STATE_BASE, C.STATE_SIZE) == noise.mem.rd_bytes(C.STATE_BASE, C.STATE_SIZE)


def test_a_magic_lost_while_steering():
  d = Driver(Model("R-S1"))
  d.arm_and_drive(120, tgt=30)
  assert d.st("steering") == 1
  d.ref.mem.wr(C.STATE_BASE, "u32", 0)
  o = d.drive(30)
  assert d.st("armed") == 0 and d.st("ref_latched") == 0 and o["reason"] == C.R_MODE_SWITCH_PENDING and o["slot"] == 0


# ---- panda ----------------------------------------------------------------------------------------------------------
def test_the_clamp_is_never_tighter_than_pandas():
  """At any speed panda may see for ours, the largest angle, the largest jump of the target and the fastest reference
  leave room for all that panda lets through."""
  cv, rng = C.cal_values(), random.Random(3)
  for raw in range(C.SPEED_MAX_RAW + 1):
    ours = min(cv["clamp_row"][raw] * C.A_PER_TGT, cv["cap_a"])
    v_min = C.eps_speed_to_panda_floor_ms(raw)
    for v in [v_min, v_min + 0.01, v_min + 0.3] + [v_min + rng.random() * 5 for _ in range(3)]:
      angle, delta = C.panda_angle_limits(v)
      assert ours >= min(angle, C.CAP_DEG * 10) * C.A_PER_TGT, (raw, v)
      assert cv["jump_row"][raw] >= delta * C.A_PER_TGT, (raw, v)
      sustained = delta * C.A_PER_TGT * C.PANDA_RT_FRAMES_PER_S * 4 * C.Q8
      assert cv["rate_row"][raw] * 1000 >= min(sustained, C.RATE_CAP_Q8 * 1000)
  assert C.panda_row()["max_angle"] * C.A_PER_TGT == cv["cap_a"]


def test_pandas_angle_limit_against_its_formula():
  """In doubles; panda computes in floats, which may differ by one count."""
  for v in (0.0, 1.0, 2.5, 5.0, 10.0, 16.7, 25.0, 33.3, 45.0):
    fs = max(v - 1.0, 1.0)
    curvature_factor = 1.0 / (1.0 - C.SLIP_FACTOR * fs * fs) / C.WHEELBASE
    angle = (3.0 + 9.81 * 0.06) / (fs * fs) * C.STEER_RATIO / curvature_factor * 180 / math.pi
    assert abs(C.panda_angle_limits(v)[0] - int(angle * 10 + 1.0)) <= 1


# ---- left and right, and the driver ---------------------------------------------------------------------------------
@pytest.mark.parametrize("cal", CALS)
def test_left_and_right_are_mirror_images(cal):
  """Every angle, speed, torque and target with the other sign gives the slot with the other sign, exactly."""
  for rng in seeds(8, base=0xE0):
    a, b = Driver(Model(cal), speed_raw=100), Driver(Model(cal), speed_raw=100)
    for d in (a, b):
      d.latch()
      d.standby()
    tgt = 0
    for t in range(300):
      tgt = max(-600, min(600, tgt + rng.randint(-5, 5)))
      m, w, hand = rng.randint(-800, 800), rng.randint(-3000, 3000), rng.choice([0, rng.randint(-700, 700)])
      oa = a.drive(tgt, m_rel=m, sas16=-m, motor_w=w, drv_raw=hand)
      ob = b.drive(-tgt, m_rel=-m, sas16=m, motor_w=-w, drv_raw=-hand)
      assert oa["slot"] == -ob["slot"] and oa["reason"] == ob["reason"], t


def hold_against(d, torques, wheel):
  """Drives on with a driver torque and a wheel angle per tick. Returns the most ticks stock has counted: it counts
  while its low-passed driver torque is above 768 units against the LKAS torque, and ends LKAS at 375 (0x4AD8A)."""
  most = 0
  for torque, m in zip(torques, wheel):
    d.drive(0, m_rel=m, sas16=-m, drv_raw=torque)
    most = max(most, d.ref.rd(C.STOCK_OVR_CNT, "u16"))
  return most


@pytest.mark.parametrize("torque", [769, 800, 900, 2000, 32767])
def test_the_driver_wins_before_stock_steps_in(torque):
  """The wheel held 25 deg off the target against our torque. The output goes to 0 while stock's count is not half full.
  Near 3 Nm it takes longest: stock's low-pass needs seconds to pass its threshold, and the count starts only then."""
  for sign in (1, -1):
    d = Driver(Model("R-S1"))
    d.arm_and_drive(100)
    assert hold_against(d, [sign * torque] * 800, [sign * 400] * 800) < C.STOCK_OVR_TICKS / 2
    assert d.ref.mem.rd(C.SLOT, "s16") == 0


def test_random_large_driver_torques_never_reach_stocks_count():
  rng = random.Random(11)
  d = Driver(Model("R-S1"))
  d.arm_and_drive(100)
  most = hold_against(d, [rng.choice([1, -1]) * rng.randint(769, 4000) for _ in range(2000)],
                      [rng.randint(-600, 600) for _ in range(2000)])
  assert most < C.STOCK_OVR_TICKS / 10
