"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

What the tests share: the calibrations by name, the model on one of them, rigs that drive it tick by tick, and random
inputs and calibrations.
"""
import functools
import random

import scenarios as S
from scenarios import A, C

NAMES = ("K-S0", "R-S0", "R-S1")
STEER = C.R_STEERING
SPEEDS = range(C.SPEED_MAX_RAW + 1)

# Two more calibrations, for tests only.
# HIGH: a higher ceiling and a higher limit table than an image has. With the car's calibration a run never leaves a slot
# above REL_T0, so only this one reaches the fast release step by steering.
HIGH = "high"
HIGH_TABLE = (1944, 1944, 1900, 1720, 1360, 1300, 1095, 862, 862)       # on STOCK_LIM_AXIS
# NO_AWAY: R-S1 with the word that switches the AWAY counter off.
NO_AWAY = "R-S1, AWAY off"
_CAR = C.V6_CALS["R-S1"]
ROWS = dict(C.V6_CALS)
ROWS[HIGH] = dict(_CAR, cal6=dict(_CAR["cal6"], raise_mask=0x0020, stage=2, ceil6=[1944, 1720, 1247, 1078, 862, 862],
                                  lim_max=1944, rl6=[10487, 7865, 5534, 5534, 5296, 5296]))
ROWS[NO_AWAY] = dict(_CAR, cal6=dict(_CAR["cal6"], tc_wa=C.TC_WA_OFF))


def cal_of(name):
  """(main calibration, words of the raised limit), fresh dicts."""
  return C.v6_cal(ROWS[name])


@functools.lru_cache(maxsize=None)
def blobs(name):
  """The three blocks as bytes: main, cal53, cal6."""
  return C.v6_blobs(ROWS[name])


def ceiling(name, v):
  return C.ceiling_of(ROWS[name], v)


class Model(A.AngleRef):
  """The model of a named calibration, with that calibration's limit table."""

  def __init__(self, name=HIGH, main=None, cal53=None, cal6=None):
    m, c53, c6 = blobs(name)
    self.high = name == HIGH
    super().__init__(cal_blob=main or m, cal53=cal53 or c53, cal6=c6 if cal6 is None else cal6,
                     rom_variant=ROWS[name]["rom_variant"])

  def limit_table(self, v):
    return C.rom_line_fw(C.STOCK_LIM_AXIS, HIGH_TABLE, v) if self.high else super().limit_table(v)


def set_state(ref, **words):
  for k, v in words.items():
    ref.set(k, v)


def set_cells(s):
  """The stock cells of a car with assist set s."""
  return {"set_raw": s, "a488": (s - 1) * C.SET_STRIDE_A488 & 0xFFFFFFFF, "a490": (s - 1) * C.SET_STRIDE_A490 & 0xFFFFFFFF}


def resum(words):
  """The words of a cal6 block with the sum made right again."""
  w = list(words)
  w[C.CAL6_W_SUM] &= 0xFFFF0000
  w[C.CAL6_W_SUM] |= -sum((x >> 16) + (x & 0xFFFF) for x in w) & 0xFFFF
  return w


class HeldWheel:
  """A wheel that stays where the test puts it (0 deg), a frame on every tick: the output runs up to its limit."""
  AT_REST = {"m_rel": 0, "m_abs": 0, "sas16": 0}

  def __init__(self, name=HIGH):
    self.ref = Model(name)
    self.ctr = 0
    self.sent = 0           # the target walks to the asked one by 0.2 deg per tick, or it would be refused as a jump

  def tick(self, mode=None, tgt=0, **inputs):
    i = dict(A.default_inputs(), **inputs)
    if mode is not None:
      self.ctr = (self.ctr + 1) & 0xF
      self.sent = self.sent + max(-2, min(2, tgt - self.sent)) if mode == C.MODE_DRIVE else 0
      i["frame"] = A.angle_frame(self.ctr, mode, self.sent if mode == C.MODE_DRIVE else tgt)
    return self.ref.tick(i)

  def standby(self, speed):
    return self.tick(C.MODE_STANDBY, 0, speed_raw=speed, **self.AT_REST)

  def drive(self, speed, tgt=300):
    return self.tick(C.MODE_DRIVE, tgt, speed_raw=speed, **self.AT_REST)

  def engage(self, speed, tgt=300, n=200):
    """Find the reference, arm, and steer for n ticks."""
    for _ in range(30):
      self.tick(speed_raw=speed)
    self.standby(speed)
    for _ in range(n):
      o = self.drive(speed, tgt)
      assert o["reason"] == STEER, o["reason"]

  def st(self, k):
    return self.ref.st(k)


class IdealWheel:
  """A drive with a perfect wheel: it is always where the reference is. tick():
    mode    "D" a DRIVE frame to tgt (0.1 deg), "S" STANDBY, None no frame
    speed   0.5 km/h
    cells   further inputs
    poke    [(state word, value)]: set before the controller runs
    mw      the motor's speed; noise if left out"""

  def __init__(self, name=HIGH, cal6=None, cal53=None):
    self.ref = Model(name, cal6=cal6, cal53=cal53)
    self.feed, self.ramp = S.Feed(), S.Ramp(10)
    self.t = 0

  def st(self, k):
    return self.ref.st(k)

  def tick(self, mode="D", tgt=0, speed=200, cells=None, poke=None, mw=None):
    ref, t = self.ref, self.t
    angle = A.rtz(ref.st("r_q8"), 8) - A.rtz(ref.st("trim_app") * C.A_PER_M16, 8)
    m16 = ref.st("ref_m16")
    wheel = (m16 if ref.st("ref_latched") and abs(m16) < 4096 else 0) - angle // 10
    inp = A.default_inputs()
    inp.update({"speed_raw": speed, "motor_w": S.noise(t) if mw is None else mw, "m_rel": wheel, "m_abs": wheel,
                "sas16": -wheel})
    inp.update(cells or {})
    if poke:
      inp["poke"] = [[k, (ref.st(k) ^ v) & 0xFFFFFFFF] for k, v in poke]
    if mode is not None and self.feed.due(t):
      drive = mode == "D"
      inp["frame"] = self.ramp.to(C.MODE_DRIVE if drive else C.MODE_STANDBY, tgt if drive else 0)(self.feed.next_ctr())
    self.t += 1
    return ref.tick(inp)

  def run(self, n, **kw):
    return [self.tick(**kw) for _ in range(n)]

  def engage(self, speed=200, tgt=0, **kw):
    """STANDBY, then DRIVE until it steers, then 50 more ticks."""
    self.run(40, mode="S", speed=speed, **kw)
    for _ in range(400):
      if self.tick(tgt=tgt, speed=speed, **kw)["reason"] == STEER:
        assert all(o["reason"] == STEER for o in self.run(50, tgt=tgt, speed=speed, **kw))
        return
    raise AssertionError("never steered")


class Driver:
  """The model with a held set of inputs and a frame counter, for the property tests."""

  def __init__(self, ref=None, **inp):
    self.ref = ref or A.AngleRef()
    self.ctr = 0
    self.inp = dict(A.default_inputs(), **inp)

  def tick(self, frame=None, **ov):
    return self.ref.tick(dict(self.inp, **ov, frame=frame))

  def frame(self, mode, tgt):
    self.ctr = (self.ctr + 1) & 0xF
    return A.angle_frame(self.ctr, mode, tgt)

  def standby(self, tgt=0, **ov):
    return self.tick(self.frame(C.MODE_STANDBY, tgt), **ov)

  def drive(self, tgt=0, **ov):
    return self.tick(self.frame(C.MODE_DRIVE, tgt), **ov)

  def latch(self):
    for _ in range(30):
      self.tick()
    assert self.ref.st("ref_latched") == 1

  def arm_and_drive(self, n=100, tgt=0, **ov):
    self.latch()
    self.standby(tgt, **ov)
    for _ in range(n):
      o = self.drive(tgt, **ov)
    return o

  def st(self, k):
    return self.ref.st(k)


def seeds(n, base):
  return [random.Random(base + i) for i in range(n)]


def good_frame_or_not(rng, ctr, mode, tgt):
  """Mostly the frame that was asked for; now and then a jump, a bad checksum, a reserved bit, a stock frame, noise."""
  if rng.random() < 0.97:
    return A.angle_frame(ctr, mode, tgt)
  return rng.choice((
    lambda: A.angle_frame(ctr, mode, rng.randint(-8192, 8191)),
    lambda: A.angle_frame(ctr, mode, tgt, chk=rng.randrange(256)),
    lambda: A.angle_frame(ctr, rng.choice([0, 3]), tgt, reserved=rng.randrange(16), pc=rng.randrange(4)),
    lambda: A.angle_frame(ctr, mode, tgt, req=rng.randint(0, 0xFFF)),
    lambda: A.torque_frame(ctr, rng.randint(0, 0xFFF)),
    lambda: bytes(rng.randrange(256) for _ in range(8))))()


def random_drive(rng, n, gaps=True):
  """Inputs for n ticks of a rough drive: the reference is found, then STANDBY and DRIVE take turns while speed, wheel,
  hands and target wander, and now and then something fails: a frame, a sensor, G, stock's state, the limit table, or
  (with gaps) stock leaves the controller out for some ticks, or its main loop takes longer than a tick. "unforeseen": the
  ticks before gave no sign of it. After half of the gaps the frames go on with DRIVE at once. One drive in four is slow,
  with the wheel near the end stop."""
  feed = S.Feed()
  spd, th, tgt, hand = rng.randrange(0, 500), rng.randint(-60, 60), 0, 0
  if rng.random() < 0.25:
    side = rng.choice((1, -1))
    spd, th, tgt = rng.randrange(0, 20), side * rng.randint(6400, 7400), side * rng.randint(4000, 4600)
  g = rng.choice([128, 200, 344, 344, 344, 500, 1024])
  drive_from, drive_to = 45, rng.randint(150, 400)
  gap, fade, burst, way = 0, 0x400, 0, 0
  out = []
  for t in range(n):
    settle = t < 32
    if t > drive_to:
      drive_from, drive_to = t + 15, t + 15 + rng.randint(60, 300)
    spd = min(max(spd + rng.choice((-1, 0, 0, 1)), 0), 600)
    if rng.random() < 0.002:
      spd = rng.randrange(601)
    if t % 60 == 0:
      hand = rng.choice([0, 0, 0, 100, 300, 600, 900, 3000]) * rng.choice([1, -1])
    if burst == 0 and not settle and rng.random() < 0.01:
      burst = rng.randint(1, 60)
    burst = max(burst - 1, 0)
    turn = 0 if settle else rng.randint(-40, 40) if burst else rng.randint(-3, 3)
    th = max(-7900, min(7900, th + turn))
    inp = A.default_inputs()
    inp.update({"speed_raw": spd, "m_rel": th, "m_abs": th, "sas16": -th + rng.randint(-3, 3), "motor_w": turn * 32,
                "drv_raw": 0 if settle else max(-32768, min(32767, hand + rng.randint(-60, 60))), "G": g,
                "slot_entry": rng.randint(-512, 512) if rng.random() < 0.1 else 0, "motor_cmd": rng.randint(-32768, 32767)})
    # stock's fade: after a gap it starts at 0 and rises by 2 per tick, unless the controller has set it to full
    fade = min(fade + 2, 0x400)
    inp.update(fade_state=2 if fade == 0x400 else 1, fade_gain=fade, fade_integ=fade << 15)
    if not settle:
      for chance, change in ((0.001, {"sas_invalid": 1}), (0.002, {"abs_ok": False}), (0.001, {"G": rng.randint(-5, 5000)}),
                             (0.002, {"lk_state": rng.randint(0, 7)}), (0.001, {"variant": rng.randint(0, 6)}),
                             (0.001, {"fault_word": rng.randint(0, 0xFFFF)}),
                             (0.002, {"m_abs": th + rng.randint(-200, 200)}),
                             (0.002, {"sas16": -th + rng.randint(-400, 400)}),
                             (0.002, {"speed_bad": 1, "speed_target": C.SPEED_SUBST_RAW}),
                             (0.01, {"stock_lim": rng.choice([0, -1, -32768, 32767, 1725, 2208, rng.randint(1, 1724)])})):
        if rng.random() < chance:
          inp.update(change)
    mode = C.MODE_DRIVE if drive_from <= t <= drive_to else C.MODE_STANDBY
    if mode == C.MODE_DRIVE:
      step = 20 if spd < 80 else 6 if spd < 160 else 2
      if t % 80 == 0:
        way = rng.choice((-step, 0, 0, step))
      tgt = max(-4700, min(4700, tgt + rng.randint(min(way, -1), max(way, 1))))
    if feed.due(t) and t >= 30:
      ctr = feed.next_ctr()
      if rng.random() < 0.04:           # a counter that has been before, the last one or an older one
        ctr = (ctr - rng.randint(1, 3)) & 0xF
      inp["frame"] = good_frame_or_not(rng, ctr, mode, tgt)
    if gaps and gap == 0 and not settle and rng.random() < 0.003:
      gap = rng.choice([1, 2, 3, 49, 51, rng.randint(1, 100)])
      if rng.random() < 0.5:            # stock's own conditions for leaving it out, seen on the tick before
        out[-1].update(lk_torque_on=rng.choice([0, 2]), fade_state=0, buzz=0)
      else:
        inp["unforeseen"] = True
    if gaps and not settle and gap == 0 and rng.random() < 0.002:
      inp["tick_dt"] = rng.choice([rng.randint(5000, 10000), rng.randint(10001, 40000)])      # stock's loop overran
    if gap:
      gap -= 1
      fade = 0
      if gap == 0:
        drive_from = t if rng.random() < 0.5 else t + 45
        drive_to = drive_from + rng.randint(60, 300)
      inp.update(called=False, fade_state=0, fade_gain=0, fade_integ=0)
    out.append(inp)
  return out


def random_valid_cal(rng):
  """A calibration that validate_cal accepts, with some words drawn from their ranges."""
  while True:
    cal = C.cal_values()
    for name, (lo, hi, _) in C.CAL_BOUNDS.items():
      if name not in cal or name.startswith("law_") or name in ("d_max", "g_min", "g_max") or rng.random() < 0.4:
        continue
      lo, hi = lo(cal) if callable(lo) else lo, hi(cal) if callable(hi) else hi

      def draw():
        return rng.choice([lo, hi, rng.randint(lo, hi)])
      cal[name] = [draw() for _ in cal[name]] if isinstance(cal[name], list) else draw()
    cal["ffcap_d"] = [min(f, a) for f, a in zip(cal["ffcap_d"], cal["auth_d"])]
    cal["taper_zero_a"] = min(cal["taper_zero_a"], cal["cap_a"])
    try:
      C.validate_cal(cal)
      return cal
    except ValueError:
      continue
