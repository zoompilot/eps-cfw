"""Deterministic tick scenarios shared by the golden generator, the golden test and the negative controls.

A scenario is a list of per-tick input dicts (default_inputs() keys; 'frame' as bytes or None) plus an optional
initial state-block fill. The plant here only generates plausible inputs; the golden files store the inputs, so a
replay is open-loop and fully determined by the file.
"""
import os
import struct
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

import angle_ref_mazda as A  # noqa: E402
import cal_sources as CS  # noqa: E402
import consts as C  # noqa: E402


class Plant:
  """Toy column: slot (m-sign) -> rate -> angle, plus driver torque. Integer, harness side only."""

  def __init__(self, th16=0):
    self.th_q8 = th16 << 8
    self.v_q8 = 0

  def step(self, slot, drv_raw=0):
    self.v_q8 += (slot * 6 - drv_raw * 2) - (self.v_q8 >> 3)
    self.th_q8 += self.v_q8 >> 4
    return self.th_q8 >> 8, self.v_q8 >> 6


class Feed:
  """Frame source at the logged openpilot pattern: frames land on ticks 0, 2, 5, 7, 10, ... (10 ms average)."""

  def __init__(self):
    self.ctr = 0

  def due(self, t):
    return t % 5 in (0, 2)

  def next_ctr(self):
    self.ctr = (self.ctr + 1) & 0xF
    return self.ctr


def run_closed(ticks, ref=None, th0=0, abs_off=0):
  """ticks: list of callables f(t, feed) -> dict of overrides (frame may be a callable(ctr) or bytes).
  Returns the list of full input dicts actually fed (closed loop through Plant). abs_off (1/16 deg) offsets the
  absolute motor angle from the column, so THETA latches abs_off away from the SAS (revision 2.2, F7)."""
  ref = ref or A.AngleRef()
  plant = Plant(th0)
  feed = Feed()
  th, w = th0, 0
  out = []
  slot = 0
  for t, f in enumerate(ticks):
    inp = A.default_inputs()
    inp.update({"m_rel": th, "m_abs": th + abs_off, "sas16": -th, "motor_w": w})
    ov = f(t, feed) or {}
    inp.update({k: v for k, v in ov.items() if k != "frame"})
    fr = ov.get("frame")
    if callable(fr):
      fr = fr(feed.next_ctr()) if feed.due(t) else None
    inp["frame"] = fr
    o = ref.tick(inp)
    out.append(inp)
    slot = o["slot_consumed"]
    th, w = plant.step(slot, inp["drv_raw"])
    th = max(-32000, min(32000, th))
    w = max(-32000, min(32000, w))
  return out


def standby(tgt=0):
  return lambda ctr: A.angle_frame(ctr, C.MODE_STANDBY, tgt)


def drive(tgt):
  return lambda ctr: A.angle_frame(ctr, C.MODE_DRIVE, tgt)


class Ramp:
  """Target that walks toward a goal by at most `step` (0.1 deg) per frame, as a panda-legal stream would."""

  def __init__(self, step):
    self.cur, self.step = 0, step

  def to(self, mode, goal):
    def fr(ctr):
      d = max(-self.step, min(self.step, goal - self.cur))
      self.cur += d
      return A.angle_frame(ctr, mode, self.cur)
    return fr


def sc_engage_step(sign=1, ref=None):
  rp = Ramp(4)

  def f(t, feed):
    o = {"speed_raw": 120, "fade_state": 1 if t < 70 else 2}
    if t < 40:
      o["frame"] = rp.to(C.MODE_STANDBY, 0)
    elif t < 160:
      o["frame"] = rp.to(C.MODE_DRIVE, sign * 80)
    else:
      o["frame"] = rp.to(C.MODE_DRIVE, sign * -60)
    return o
  return run_closed([f] * 320, ref=ref)


PD_CAL = {"flags": C.FLAG_LOOP_PD}      # the PD fallback on default values (the firmware's pd_fallback calibration)


def sc_pd_loop():
  """Revision 2.1: the PD loop structure (calibration flags bit 0), closed loop through the PD calibration."""
  return sc_engage_step(ref=make_ref(cal_overrides=PD_CAL))


def sc_tx_refused():
  """Revision 2.1: can_transmit refuses frames (mailbox busy / offline): one 0x6B2 (ticks 100-102), one 0x6B3
  (130-132), then both for two frame periods (160-165) and from tick 300 to the end. The cave ignores the return
  value, so every record equals the run without refusals; the receiver sees counter jumps (tests/test_rev21.py)."""
  ins = sc_engage_step()
  for t in range(len(ins)):
    if 100 <= t < 103:
      ins[t]["tx_refuse"] = [C.TX_HANDLE_FAST]
    elif 130 <= t < 133:
      ins[t]["tx_refuse"] = [C.TX_HANDLE_SLOW]
    elif 160 <= t < 166 or 300 <= t:
      ins[t]["tx_refuse"] = [C.TX_HANDLE_FAST, C.TX_HANDLE_SLOW]
  return ins


def sc_faults():
  def f(t, feed):
    o = {"speed_raw": 100}
    if t < 30:
      o["frame"] = standby(0)
    elif t < 60:
      o["frame"] = drive(20)
    elif t == 60:
      o["frame"] = A.angle_frame(feed.next_ctr(), C.MODE_DRIVE, 3000, chk=0x00)          # bad checksum, wild target
    elif t == 62:
      o["frame"] = A.angle_frame(feed.ctr, C.MODE_DRIVE, 3000)                           # repeated counter
    elif t == 65:
      o["frame"] = A.angle_frame(feed.next_ctr(), C.MODE_DRIVE, 2500)                    # one jump, rejected
    elif t < 80:
      o["frame"] = drive(22)
    elif t in (80, 82, 85):
      o["frame"] = A.angle_frame(feed.next_ctr(), C.MODE_DRIVE, -2500)                   # three jumps: JUMP
    elif t < 100:
      o["frame"] = drive(22)
    elif t < 120:
      o["frame"] = standby(22)
    elif t < 140:
      o["frame"] = drive(25)
    elif t < 175:
      o["frame"] = None                                                                  # STALE
    elif t < 185:
      o["frame"] = drive(25)
    elif t < 195:
      o["frame"] = standby(25)
    elif t == 197:
      o["frame"] = A.angle_frame(feed.next_ctr(), 3, 25)                                 # PROTOCOL (mode 3)
    elif t < 210:
      o["frame"] = drive(25)
    elif t < 220:
      o["frame"] = standby(25)
    elif t < 240:
      o["frame"] = drive(-30)
    elif t < 260:
      o["frame"] = lambda c: A.torque_frame(c, 0x900)                                    # stock torque frames
    elif t < 270:
      o["frame"] = lambda c: A.angle_frame(c, C.MODE_DRIVE, 10, req=0x7F0)               # marker, req != 0x800
    elif t < 280:
      o["frame"] = standby(0)
    elif t < 290:
      o["frame"] = lambda c: A.angle_frame(c, C.MODE_DRIVE, 10, pc=1)                    # ANGLE_ENABLED set
    else:
      o["frame"] = drive(0)
    return o
  return run_closed([f] * 300)


def sc_law_and_inhibit():
  def f(t, feed):
    rearm = t < 30 or 320 <= t < 324 or 335 <= t < 338 or 345 <= t < 348
    o = {"speed_raw": 60, "frame": standby(120 if t >= 30 else 0) if rearm else drive(120)}
    if 150 <= t < 200:
      o["drv_raw"] = -900
    elif 200 <= t < 280:
      o["drv_raw"] = 40
    if 300 <= t < 320:
      o["lk_state"] = 5
    if 330 <= t < 335:
      o["variant"] = 0
    if 340 <= t < 345:
      o["fault_word"] = 0x200
    if 350 <= t < 360:
      o["sas_invalid"] = 1
    return o
  return run_closed([f] * 420)


def sc_lock_and_clamp():
  rp = Ramp(400)

  def f(t, feed):
    o = {"speed_raw": 10}
    o["frame"] = rp.to(C.MODE_STANDBY, -4500) if t < 30 else rp.to(C.MODE_DRIVE, 5000 if t < 200 else -5000)
    if t >= 250:
      o["speed_raw"] = 200
      o["frame"] = standby(400) if t < 260 else drive(400)
    return o
  return run_closed([f] * 320, th0=-7200)


def sc_rate_and_bad_frames():
  """Wheel held (open loop): a large error saturates the loop so the output climbs at the rate limit; then frames
  with a bad checksum, a repeated counter or stale fields carry a different target that must not be taken."""
  feed = Feed()
  out = []
  for t in range(260):
    inp = A.default_inputs()
    inp.update({"speed_raw": 20, "m_rel": 0, "m_abs": 0, "sas16": 0})
    fr = None
    if feed.due(t):
      if t < 30:
        fr = A.angle_frame(feed.next_ctr(), C.MODE_STANDBY, 0)
      elif t < 150:
        fr = A.angle_frame(feed.next_ctr(), C.MODE_DRIVE, 0 if t < 40 else 300)
      elif t < 200:
        fr = A.angle_frame(feed.next_ctr(), C.MODE_DRIVE, 300)
      else:
        fr = A.angle_frame(feed.next_ctr(), C.MODE_DRIVE, -20)
    if t in (160, 170, 180):
      fr = A.angle_frame(feed.next_ctr(), C.MODE_DRIVE, 250, chk=0x5A)
    if t in (161, 171, 181):
      fr = A.angle_frame(feed.ctr, C.MODE_DRIVE, 250)
    if t in (230, 231):
      inp["drv_raw"] = 300
    inp["frame"] = fr
    out.append(inp)
  return out


def sc_gaps():
  """Steering, the stock state machine leaves 6 (D[1] = 2, fade 0: the cave sees it, then is skipped for 60 ticks
  while DRIVE frames with other targets keep coming), re-entry with DRIVE only (must not steer), then STANDBY and
  DRIVE. Second episode: state leaves via D[1] = 0 with a fade decay (cave keeps running, STOCK_INHIBIT)."""
  feed = Feed()
  out = []
  called = True
  for t in range(330):
    inp = A.default_inputs()
    inp.update({"speed_raw": 40})
    tgt = 40
    fr_mode = C.MODE_DRIVE
    if t < 30:
      fr_mode = C.MODE_STANDBY
    if t == 100:
      inp.update(lk_state=7, lk_torque_on=2, fade_state=0)
    if 101 <= t < 160:
      inp.update(lk_state=rng_state(t), lk_torque_on=0, fade_state=0)
      tgt = 40 + (t % 7) * 30
    if t == 159:
      inp.update(lk_state=6, lk_torque_on=1, fade_state=1)
    if 160 <= t < 200:
      inp.update(fade_state=1 if t < 170 else 2)
    if 200 <= t < 210:
      fr_mode = C.MODE_STANDBY
    if 260 <= t < 280:
      inp.update(lk_state=7, lk_torque_on=0, fade_state=3)
    inp["frame"] = A.angle_frame(feed.next_ctr(), fr_mode, tgt) if feed.due(t) else None
    inp["called"] = called
    called = inp["lk_torque_on"] == 1 or inp["fade_state"] != 0 or inp["buzz"] != 0
    out.append(inp)
  return out


def rng_state(t):
  return (0, 7, 3, 7)[t % 4]


def sc_garbage_init():
  ins = sc_engage_step()[:120]
  return ins


def sc_rev2(cal):
  """Revision 2 features in one closed-loop run: the wheel starts at -20 deg so the stiffness feed-forward is live at
  engage, speed sweeps 10 -> 60 km/h so the stock limit falls from 1724 to 862 under a large D, a reversal, a law
  latch, a fade still ramping, and a moving 0xFFF850DE for the MOTOR page."""
  rp = Ramp(10)

  def f(t, feed):
    o = {"speed_raw": min(120, 20 + t // 3), "fade_state": 1 if t < 60 else 2, "motor_cmd": (t * 37) % 2000 - 1000}
    if t < 30:
      o["frame"] = rp.to(C.MODE_STANDBY, -200)
    elif t < 320:
      o["frame"] = rp.to(C.MODE_DRIVE, 900)
    else:
      o["frame"] = rp.to(C.MODE_DRIVE, -300)
    if 420 <= t < 450:
      o["drv_raw"] = -1200
    return o
  return run_closed([f] * 520, ref=make_ref(cal_overrides=cal), th0=320)


def sc_imax_table():
  """Wheel held 2 deg short of a steady target (open loop) so the integrator winds; the speed then rises from 10 to
  100 km/h, where the i_max table is 15x smaller: I must follow the table down at once."""
  feed = Feed()
  out = []
  for t in range(600):
    inp = A.default_inputs()
    inp.update({"speed_raw": 20 if t < 350 else min(200, 20 + (t - 350)), "m_rel": 0, "m_abs": 0, "sas16": 0})
    fr = None
    if feed.due(t):
      fr = A.angle_frame(feed.next_ctr(), C.MODE_STANDBY if t < 30 else C.MODE_DRIVE, 0 if t < 30 else 20)
    inp["frame"] = fr
    out.append(inp)
  return out


def sc_angle_check():
  """Sensor check under cal_first_drive (angle_tol S1): the wheel turns at 30 deg/s through the latch window (the
  still-wheel gate holds the latch off), stops, latches; a 600 deg/s parking turn with the SAS 20 ms behind (no
  fault); then a sign-flipped SAS while the valid flag flickers (counted through it: ANGLE_MISMATCH)."""
  feed = Feed()
  out = []
  th = 0
  for t in range(420):
    inp = A.default_inputs()
    inp["speed_raw"] = 10
    w = 0
    if t < 60:
      w = round(30 / 0.1245)
    elif 150 <= t < 300:
      w = round(600 / 0.1245)
    elif t >= 330:
      w = round(10 / 0.1245)
    th += round(w * 0.1245 * 0.004 * 16)
    sas = -(th - round(w * 0.1245 * 0.020 * 16))
    if t >= 330:
      sas = th - 2 * 0                                          # sign flipped
    inp.update(m_rel=th, m_abs=th, sas16=sas, motor_w=w, sas_invalid=1 if t >= 330 and t % 2 else 0)
    fr = None
    if feed.due(t):
      fr = A.angle_frame(feed.next_ctr(), C.MODE_STANDBY if t < 120 else C.MODE_DRIVE, 0)
    inp["frame"] = fr
    out.append(inp)
  return out


IMAX_CAL = {"kpi_q16": [1000] * C.N_SPD, "ki_q16": [3000] * C.N_SPD, "i_step_max_q16": 20 * C.Q16,
            "i_max_q16": [q * C.Q16 for q in (300, 300, 300, 20, 20, 20)], "global_scale_q16": C.Q16}


GARBAGE = bytes((i * 37 + 11) & 0xFF for i in range(C.STATE_SIZE))

HOT_CAL = {"kpi_q16": [4 * C.Q16] * C.N_SPD, "global_scale_q16": C.Q16}   # saturates the loop: rate limit binds
# revision 2 test calibration (not a proposal): WP4 C with its C+FF tables, KS x 3 so D reaches the stock limit,
# i_max a table that varies with speed, d_max at the stock clamp, scale 100 %
_FFC = CS.overrides("cal_target_ff")[0]
FF_CLIP = dict(_FFC, ks_q16=[3 * k for k in _FFC["ks_q16"]], i_max_q16=[q * C.Q16 for q in (50, 100, 150, 200, 100, 50)])

# ---- revision 2.2 ---------------------------------------------------------------------------------------------------
def sc_override_release():
  """F6: 30 m/s (raw 216). The driver holds the wheel (law latched) while a panda-legal stream ramps the target to
  15 deg; on release the reference closes the gap at rate_row[216] (25.6 deg/s), not 250 deg/s. Then 10 m/s
  (raw 72) and a step back toward 0 at panda's delta there."""
  rp = Ramp(2)

  def f(t, feed):
    o = {"speed_raw": 216 if t < 520 else 72}
    if t < 40:
      o["frame"] = rp.to(C.MODE_STANDBY, 0)
    elif t < 520:
      o["frame"] = rp.to(C.MODE_DRIVE, 150)
    else:
      rp.step = 17
      o["frame"] = rp.to(C.MODE_DRIVE, -50)
    if 120 <= t < 300:
      o["drv_raw"] = -1200
    return o
  return run_closed([f] * 700)


def sc_engage_offset():
  """F7: THETA latched 1.0 deg (16/16 deg) away from the SAS; STANDBY and the first DRIVE repeat the SAS angle. At
  30 m/s the reference closes the 1 deg offset at rate_row[216] (25.6 deg/s, about 39 ms), not in one 250 deg/s ramp."""
  def f(t, feed):
    o = {"speed_raw": 216}
    o["frame"] = standby(0) if t < 40 else drive(0)
    return o
  return run_closed([f] * 160, abs_off=16)


def sc_taper_unwind():
  """Proposal 3a (Honda 4), open loop at 5 km/h with the wheel held at +450 deg (inside the taper, 430-470 deg):
  ticks 0-39 STANDBY at the wheel; 40-339 DRIVE 448 deg (unwinding: output inward, the integrator integrates, 2.1 held
  it frozen); 340-599 DRIVE 470 deg with the wheel at 455 deg (outward: frozen in both)."""
  out = []
  feed = Feed()
  for t in range(600):
    inp = A.default_inputs()
    th = -450 * 16 if t < 340 else -455 * 16
    inp.update({"speed_raw": 10, "m_rel": th, "m_abs": th, "sas16": -th, "motor_w": 0})
    fr = None
    if feed.due(t):
      fr = A.angle_frame(feed.next_ctr(), C.MODE_STANDBY if t < 40 else C.MODE_DRIVE,
                         4500 if t < 40 else 4480 if t < 340 else 4700)
    inp["frame"] = fr
    out.append(inp)
  return out


TAPER_CAL = {"ki_q16": [2000] * C.N_SPD, "kpi_q16": [200] * C.N_SPD, "kpo_q16": [8192] * C.N_SPD,
             "global_scale_q16": C.Q16, "i_step_max_q16": 4 * C.Q16, "i_max_q16": [200 * C.Q16] * C.N_SPD}


def sc_jump_burst():
  """F4, open loop at 20 m/s (raw 144, panda delta 4 = 0.4 deg/frame): steady frames at panda's delta, then a
  catch-up burst (4 frames' worth in 3 ticks: 2.1 rejected it), then oversize steps every tick until the budget is
  spent and JUMP latches; STANDBY clears it."""
  out = []
  ctr = [0]
  tgt = [0]

  def fr(mode, x):
    ctr[0] = (ctr[0] + 1) & 0xF
    return A.angle_frame(ctr[0], mode, x)
  feed = Feed()
  for t in range(400):
    inp = A.default_inputs()
    inp.update({"speed_raw": 144})
    f = None
    if t < 40:
      f = fr(C.MODE_STANDBY, 0) if feed.due(t) else None
    elif t < 230 and t not in (198, 199, 200, 201):
      if feed.due(t):
        tgt[0] += 4
        f = fr(C.MODE_DRIVE, tgt[0])
    elif t in (198, 199, 200):          # right after the frame accepted on tick 197: two frames land in the window
      tgt[0] += 8 if t == 198 else 4    # of tick 198, then one per tick (F4 part 1); 2.1 rejected tick 198 and on
      f = fr(C.MODE_DRIVE, tgt[0])
    elif 230 <= t < 300:
      tgt[0] += 40                      # 10 frames' worth every tick: spends the budget, then rejects -> JUMP
      f = fr(C.MODE_DRIVE, tgt[0])
    elif t >= 330:
      f = fr(C.MODE_STANDBY, 0) if feed.due(t) else None
    inp["frame"] = f
    out.append(inp)
  return out


def sc_speed_invalid():
  """Revision 2.2 speed handling: engage at 60 km/h; 0xFFF8A168 set at tick 160 (status lost: speed held), the
  substitute 200 from tick 200 with 0xFFF8A13E slewing up at 0.140 raw/tick; trusted again at tick 300 (target 120,
  slewing down at 0.280 raw/tick). Gated with SPEED_INVALID while untrusted; page SPEED shows each phase."""
  def f(t, feed):
    o = {"speed_raw": 120}
    if 160 <= t < 300:
      o["speed_bad"] = 1
      o["speed_target"] = 120 if t < 200 else C.SPEED_SUBST_RAW
      o["speed_raw"] = 120 + ((t - 200) * C.SPEED_SLEW_UP_Q15 >> 15 if t >= 200 else 0)
    elif t >= 300:
      top = 120 + (100 * C.SPEED_SLEW_UP_Q15 >> 15)
      o["speed_target"] = 120
      o["speed_raw"] = max(120, top - ((t - 300) * C.SPEED_SLEW_DN_Q15 >> 15))
    o["frame"] = rp.to(C.MODE_STANDBY, 0) if t < 40 else rp.to(C.MODE_DRIVE, 60)
    return o
  rp = Ramp(4)
  return run_closed([f] * 420)


# ---- revision 2.3: authority table A(v) (P1) and feed-forward cap F(v) (P2) -------------------------------------------
def open_loop(n, speed_fn, frame_fn, extra=None):
  """Open loop with the wheel stuck at 0 (a persistent wrong target: the column does not follow). speed_fn(t) -> raw,
  frame_fn(t) -> callable(ctr) or None; frames at the logged openpilot pattern (Feed)."""
  feed = Feed()
  out = []
  for t in range(n):
    inp = A.default_inputs()
    inp["speed_raw"] = speed_fn(t)
    if extra:
      inp.update(extra(t) or {})
    fr = frame_fn(t)
    inp["frame"] = fr(feed.next_ctr()) if fr is not None and feed.due(t) else None
    out.append(inp)
  return out


WRONG_SPEEDS = (20, 80, 120, 216)        # 10 / 40 / 60 / 108 km/h
WRONG_PHASE = 400


def sc_auth_wrong_target():
  """P1: a persistent wrong target (+30.0 deg, the wheel stuck at 0) held for 400 ticks at each of 10 / 40 / 60 / 108
  km/h. D saturates and the output settles at A(v) (cal_fd_v3: 277 / 1108 / 692 / 318 units), not at the stock limit
  (1724 / 1379 / 862 / 862); each speed change moves the output to the new cap through the rate limiter."""
  return open_loop(len(WRONG_SPEEDS) * WRONG_PHASE, lambda t: WRONG_SPEEDS[t // WRONG_PHASE],
                   lambda t: standby(0) if t < 40 else drive(300))


def sc_auth_knot_transit():
  """P1: saturated by a persistent wrong target (+30.0 deg, wheel stuck), the speed crosses knots at the stock slew
  rates: up through 60 km/h (raw 90 -> 150 at 1 raw per 7 ticks, 0.143 raw/tick) and back down (1 raw per 4 ticks,
  0.25 raw/tick), then down through the steep 20-40 km/h segment of cal_fd_v3 (raw 80 -> 40). The output follows
  the cap at no more than rl_d per tick: no step, and where the cap falls faster than rl_d it lags at full rate."""
  def spd(t):
    if t < 300:
      return 90
    if t < 720:
      return 90 + (t - 300) // 7          # 90 -> 150
    if t < 960:
      return 150 - (t - 720) // 4         # 150 -> 90
    if t < 1060:
      return 90 - (t - 960) // 10         # 90 -> 80, slowly
    return max(40, 80 - (t - 1060) // 4)  # 80 -> 40 at 0.25 raw/tick: A falls 5.2 units/tick
  rp = Ramp(6)
  return open_loop(1300, spd, lambda t: rp.to(C.MODE_STANDBY, 0) if t < 40 else rp.to(C.MODE_DRIVE, 300))


def sc_ffcap_bind():
  """P2: closed loop at 10 km/h with cal_target_v3 (FLAG_FF_CAP, F = 207 units at 0-20 km/h): the target ramps to
  60 deg, where KS x r (about 1840 units) is far above F, so the feed-forward is held at +-F and the loop supplies
  the rest; then back to 0."""
  rp = Ramp(6)
  ref = make_ref(cal_overrides="cal_target_v3")

  def f(t, feed):
    o = {"speed_raw": 20}
    if t < 40:
      o["frame"] = rp.to(C.MODE_STANDBY, 0)
    elif t < 500:
      o["frame"] = rp.to(C.MODE_DRIVE, 600)
    else:
      o["frame"] = rp.to(C.MODE_DRIVE, 0)
    return o
  return run_closed([f] * 800, ref=ref)


def sc_release_from_cap():
  """P1: saturated at A(108 km/h) = 318 units (cal_fd_v3) by a wrong target, then STANDBY at tick 400: the release
  ramp starts from the capped slot and falls by rl_release_d per tick."""
  rp = Ramp(3)
  return open_loop(520, lambda t: 216, lambda t: rp.to(C.MODE_STANDBY, 0) if t < 40 or t >= 400
                   else rp.to(C.MODE_DRIVE, 300))


# name: (builder, initial state-block fill, calibration overrides)
# ---- revision 2.4 ----------------------------------------------------------------------------------------------------
def run_stock(n, plan, cal=None, path_b=False):
  """Closed loop (Plant) with the stock side modelled as the red team's whole-firmware runs showed it: plan(t, feed)
  returns overrides; "skip": True makes the tick a call gap the cave did not predict (the 0x48AEC predicate forced
  false), on which lkas_reset_ctrl zeroes the fade and the slot. The stock fade is modelled [read 0x4A286, 0x4A31A]:
  after a skipped tick it restarts at state 1 with the gain ramping 2 per tick; a cave that forces it full (state 1)
  moves it to state 2 on the next tick. Returns the input dicts fed (the replayable vector)."""
  ref = make_ref(cal_overrides=cal)
  plant, feed = Plant(0), Feed()
  th, w, slot = 0, 0, 0
  fstate, fgain = 2, 0x400
  skipped_prev = False
  out = []
  for t in range(n):
    ov = plan(t, feed) or {}
    skip = ov.get("skip", False)
    inp = A.default_inputs()
    inp.update({"m_rel": th, "m_abs": th, "sas16": -th, "motor_w": w, "speed_raw": 40})
    inp.update({k: v for k, v in ov.items() if k not in ("frame", "skip")})
    if path_b:
      pass                            # path B: lkas_step not called, the fade struct is frozen
    elif skip:
      fstate, fgain = 0, 0
    elif skipped_prev:
      fstate, fgain = 1, 2
    if ov.get("fade_set") is not None:
      fstate, fgain = ov["fade_set"]
    ov.pop("fade_set", None)
    inp.pop("fade_set", None)
    if "fade_state" not in ov:
      inp.update(fade_state=fstate, fade_gain=fgain, fade_integ=fgain << 15)
    fr = ov.get("frame")
    if callable(fr):
      fr = fr(feed.next_ctr()) if feed.due(t) else None
    inp["frame"] = fr
    inp["called"] = not skip
    o = ref.tick(dict(inp))
    out.append(inp)
    if skip:
      slot = 0                        # path A: lkas_reset_ctrl zeroes the slot; path B: the fast task zeroes assist
    else:
      slot = o["slot_consumed"]
      if fstate == 1:
        if o["fade_gain"] >= 0x400:
          fstate, fgain = 2, 0x400
        else:
          fgain = min(0x400, fgain + 2)
          fstate = 2 if fgain >= 0x400 else 1
    skipped_prev = skip
    th, w = plant.step(slot if not skip else 0, inp["drv_raw"])
    th = max(-32000, min(32000, th))
    w = max(-32000, min(32000, w))
  return out


GAP_EPISODES = ((200, 1), (400, 5), (600, 250))


def sc_unpred_gap():
  """Red-team finding 1: while steering, the stock call predicate skips the cave for n = 1, 5, 250 ticks (frames keep
  coming, DRIVE). On resume the cave must show CALL_GAP, restart telemetry at counter 0, write the slot from 0 and not
  steer until STANDBY then DRIVE. openpilot answers ARMED = 0 with STANDBY 40 ticks after each resume."""
  rp = Ramp(4)
  resume = {s + n: s for s, n in GAP_EPISODES}

  def plan(t, feed):
    ov = {"speed_raw": 80}
    if any(s <= t < s + n for s, n in GAP_EPISODES):
      ov["skip"] = True
    if t < 30 or any(r + 40 <= t < r + 70 for r in resume):
      ov["frame"] = rp.to(C.MODE_STANDBY, 0) if t < 30 else (lambda ctr: A.angle_frame(ctr, C.MODE_STANDBY, rp.cur))
    else:
      ov["frame"] = rp.to(C.MODE_DRIVE, 300 if (t // 150) % 2 == 0 else -300)
    return ov
  return run_stock(950, plan, "cal_first_drive")


def sc_gap_rep3():
  """Red-team gap_rep3: 3-tick gaps every 25 ticks for 1.2 s while DRIVE frames keep coming: after the first gap the
  cave never steers again without a STANDBY (2.3 chattered between 0 and +-460)."""
  rp = Ramp(4)

  def plan(t, feed):
    ov = {"speed_raw": 80, "frame": rp.to(C.MODE_STANDBY, 0) if t < 30 else rp.to(C.MODE_DRIVE, 300)}
    if 200 <= t < 500 and (t - 200) % 25 < 3:
      ov["skip"] = True
    return ov
  return run_stock(560, plan, "cal_first_drive")


def sc_stress():
  """Main-loop overruns: 7.2 ms ticks (9000 counts, <= CALL_DT_MAX) keep steering; 22 ms ticks (27500 counts, the
  red team's 205 % load) make every call a gap: reason 12, never steering, whatever the frames; back to 4 ms, STANDBY
  and DRIVE steer again."""
  rp = Ramp(4)

  def plan(t, feed):
    ov = {"speed_raw": 80}
    if 100 <= t < 200:
      ov["tick_dt"] = 9000
    if 250 <= t < 350:
      ov["tick_dt"] = 27500
    if t < 30 or 360 <= t < 400 or 280 <= t < 300:
      ov["frame"] = lambda ctr: A.angle_frame(ctr, C.MODE_STANDBY, rp.cur)
    else:
      ov["frame"] = rp.to(C.MODE_DRIVE, 300 if t < 300 else -200)
    return ov
  return run_stock(520, plan, "cal_first_drive")


ALIAS_LAST_DT = (7000 - 50 * C.TICK_CNT) % 65536      # 51 ticks between calls whose u16 time remainder is 7000


def sc_alias50():
  """The detector's blind case and its cover. Each episode skips 50 main ticks; the last skipped tick is stretched so
  the u16 time remainder is 7000 counts (inside the period window) and the 200 ms counter matches.
  A (t 150, armed in STANDBY, not steering): the CRC pass counter sees the gap: CALL_GAP.
  B (t 300, same, with CRC_PTR_B on resume forced to previous + 32: the words a gap of 51200 passes would leave, which
  cannot be run tick by tick): every counter aliases and the cave is not steering: NOT detected; the next DRIVE steers
  without a fresh STANDBY, from slot 0.
  C (t 500, the same forced words while steering): stock zeroed the fade, the fade witness sees it: CALL_GAP.
  D (t 640, armed in STANDBY, 30 skipped ticks, CRC_PTR_B forced consecutive and the time remainder in the window):
  only the 200 ms counter sees it: CALL_GAP."""
  rp = Ramp(4)

  def plan(t, feed):
    ov = {"speed_raw": 80}
    for s in (150, 300, 500):
      if s <= t < s + 50:
        ov["skip"] = True
      if t == s + 49:
        ov["tick_dt"] = ALIAS_LAST_DT
    if 640 <= t < 670:
      ov["skip"] = True
    if t == 669:
      ov["tick_dt"] = (7000 - 30 * C.TICK_CNT) % 65536
    if t >= 350:                      # from B on, the pointer runs as if the skipped passes had not happened
      off = 50 if t < 550 else 100 if t < 670 else 130
      ov["crc_b"] = C.CRC_B_LO + C.CRC_B_STEP * ((t - off) % C.CRC_B_PERIOD)
    if t < 230 or 290 <= t < 300 or 560 <= t < 590 or 620 <= t < 700:
      ov["frame"] = lambda ctr: A.angle_frame(ctr, C.MODE_STANDBY, rp.cur)
    else:
      ov["frame"] = rp.to(C.MODE_DRIVE, 300 if t < 500 else -300)
    return ov
  return run_stock(760, plan, "cal_first_drive")


def sc_pathb_gap():
  """verify/stock_skip path B (tester only: lkas_step not called, 0xFFF8A484 bit 3 clear): the LKAS state and the
  fade are frozen, not reset (lkas_reset_ctrl does not run), so the fade witness cannot see it. Gaps of 50, 300 and
  1000 passes while steering; the counters catch each one: CALL_GAP, slot 0, STANDBY needed."""
  rp = Ramp(4)
  eps = ((200, 50), (400, 300), (900, 1000))

  def plan(t, feed):
    ov = {"speed_raw": 80}
    if any(s <= t < s + n for s, n in eps):
      ov.update(skip=True, fade_set=None)
    if t < 30 or any(s + n + 30 <= t < s + n + 60 for s, n in eps):
      ov["frame"] = lambda ctr: A.angle_frame(ctr, C.MODE_STANDBY, rp.cur)
    else:
      ov["frame"] = rp.to(C.MODE_DRIVE, 300 if (t // 150) % 2 == 0 else -300)
    return ov
  return run_stock(2050, plan, "cal_first_drive", path_b=True)


def sc_stale_clock():
  """Frames stop at t 300 while the main loop runs at 7.2 ms (9000 counts): STALE after 125000 counts = 14 calls
  (100.8 ms), not after 25 calls (180 ms) as 2.3 counted."""
  rp = Ramp(4)

  def plan(t, feed):
    ov = {"speed_raw": 80, "frame": rp.to(C.MODE_STANDBY, 0) if t < 30 else rp.to(C.MODE_DRIVE, 300)}
    if t >= 280:
      ov["tick_dt"] = 9000
    if t >= 300:
      ov["frame"] = None
    return ov
  return run_stock(360, plan, "cal_first_drive")


def sc_fade_reentry():
  """Red-team 5f: a one-tick stock exit (LKAS state 7, fade-out) while the cave steers hard; the cave releases at
  rl_release_d 8; stock re-activates (fade 3 -> 1 with the decayed gain) and openpilot re-arms (STANDBY, DRIVE) while
  the release is still far from 0. 2.3 forced the fade full and went on from the unfaded slot (a step of
  slot x (1 - gain/0x400) away from what stock delivered); 2.4 continues from the delivered output, slot x gain/0x400."""
  rp = Ramp(20)

  def plan(t, feed):
    ov = {"speed_raw": 40, "drv_raw": 0}
    if t == 400:
      ov.update(lk_state=7, lk_torque_on=0, fade_state=3, fade_gain=0x400 - 40, fade_integ=0)
    elif t == 401:
      ov["fade_set"] = (1, 0x400 - 80)
    if t < 30 or 401 <= t < 403:
      ov["frame"] = lambda ctr: A.angle_frame(ctr, C.MODE_STANDBY, rp.cur)
    else:
      ov["frame"] = rp.to(C.MODE_DRIVE, 3000)
    return ov
  return run_stock(480, plan, "cal_first_drive")


def sc_state_flip():
  """Red-team finding 3: single-bit flips in the state block while steering. t 300: slot_consumed bit 15; t 520:
  g_auth bit 31; t 740: gl bit 31. Each gives reason 13 STATE_FAULT, slot 0 at once, a re-initialised block on the
  next call (counter 0, reference re-latch), and steering only after STANDBY then DRIVE."""
  rp = Ramp(4)

  def plan(t, feed):
    ov = {"speed_raw": 80}
    flips = {300: [["slot_consumed", 0x8000]], 520: [["g_auth", 0x80000000]], 740: [["gl", 0x80000000]]}
    if t in flips:
      ov["poke"] = flips[t]
    if t < 30 or any(f + 20 <= t < f + 70 for f in flips):
      ov["frame"] = lambda ctr: A.angle_frame(ctr, C.MODE_STANDBY, rp.cur)
    else:
      ov["frame"] = rp.to(C.MODE_DRIVE, 300 if (t // 110) % 2 == 0 else -300)
    return ov
  return run_stock(900, plan, "cal_first_drive")


D_MAX_HI_BYTE = C.CAL_OFFSETS["d_max"][0]
KPO_B18 = (C.CAL_OFFSETS["kpo_q16"][0] + 4 * 2 + 1, 0x04)     # kpo_q16[2] bit 18: stays inside CAL_BOUNDS


def sc_cal_flip():
  """Red-team finding 4: flash flips under a running cave. t 300: kpo_q16[2] bit 18 (304321 -> 42177, inside its
  range): the rolling sum catches it within 17 calls, CAL_INVALID for good. A second run (golden cal_flip_dmax): d_max
  bit 31: caught on the same call by the per-call range check."""
  rp = Ramp(4)

  def plan(t, feed):
    ov = {"speed_raw": 80, "frame": rp.to(C.MODE_STANDBY, 0) if t < 30 else rp.to(C.MODE_DRIVE, 300)}
    if t == 300:
      ov["cal_poke"] = [list(KPO_B18)]
    return ov
  return run_stock(360, plan, "cal_first_drive")


def sc_cal_flip_dmax():
  rp = Ramp(4)

  def plan(t, feed):
    ov = {"speed_raw": 80, "frame": rp.to(C.MODE_STANDBY, 0) if t < 30 else rp.to(C.MODE_DRIVE, 300)}
    if t == 300:
      ov["cal_poke"] = [[D_MAX_HI_BYTE, 0x80]]
    return ov
  return run_stock(320, plan, "cal_first_drive")


def _set_word_pokes(name, value, cal="cal_first_drive"):
  """cal_poke entries that turn s32 word `name` of the named calibration into `value`."""
  off = C.CAL_OFFSETS[name][0]
  cur = C.serialise_cal(CS.load(cal))[off:off + 4]
  new = (value & 0xFFFFFFFF).to_bytes(4, "big")
  return [[off + i, cur[i] ^ new[i]] for i in range(4) if cur[i] != new[i]]


def sc_cal_extreme():
  """Revision 2.5 (firmware finding 2): at t 300, while steering, stale_ticks becomes INT_MAX, mm_tol16 INT_MAX and
  mm_kw_q16 the top bit, all at once. The before-use check sees stale_ticks out of range on that call (CAL_INVALID,
  slot 0); afterwards intake and feedback read no calibration word, so nothing overflows (2.4's reference raised
  WidthError on the next call's jump-budget cap). Frames keep coming: STANDBY at 320, DRIVE from 330."""
  rp = Ramp(4)

  def plan(t, feed):
    mode = C.MODE_STANDBY if t < 30 or 320 <= t < 330 else C.MODE_DRIVE
    ov = {"speed_raw": 80, "frame": rp.to(mode, 300)}
    if t == 300:
      ov["cal_poke"] = (_set_word_pokes("stale_ticks", 0x7FFFFFFF) + _set_word_pokes("mm_tol16", 0x7FFFFFFF)
                        + _set_word_pokes("mm_kw_q16", -0x80000000))
    return ov
  return run_stock(400, plan, "cal_first_drive")


MODE_FLIPS = {300: 32, 521: 0x80, 742: 2, 941: 4, 990: 0x40}      # tick: mode_class xor


def sc_mode_class_flip():
  """Revision 2.5.1 (firmware HANDOFF_25 section 5): mode_class corrupted to a value outside {0, 1}. Steering at 40
  km/h, mode_class 1 flipped to 33 (t 300, a frame tick: the firmware's gen24 find, 1 ^ 32), 129 (t 521, no frame) and
  3 (t 742, frame); then torque frames from t 870, and mode_class 0 flipped to 4 (t 941, no frame) and 64 (t 990,
  frame). Every flip is reason 13 STATE_FAULT on its own call (slot 0, both frames at once), the block re-initialises
  on the next call. 2.5 (state check only when mode_class was 1) skipped the check, took the angle path and reached
  steer() with the steering words unchecked (SpecError) on the first flip."""
  rp = Ramp(4)

  def plan(t, feed):
    ov = {"speed_raw": 80}
    if t in MODE_FLIPS:
      ov["poke"] = [["mode_class", MODE_FLIPS[t]]]
    if t >= 870:
      ov["frame"] = lambda ctr: A.torque_frame(ctr, 0x800 + 40)
    elif t < 30 or any(f + 20 <= t < f + 70 for f in MODE_FLIPS if f < 870):
      ov["frame"] = lambda ctr: A.angle_frame(ctr, C.MODE_STANDBY, rp.cur)
    else:
      ov["frame"] = rp.to(C.MODE_DRIVE, 300 if (t // 110) % 2 == 0 else -300)
    return ov
  return run_stock(1040, plan, "cal_first_drive")


FLAG_FLIPS = {300: "mode_class", 521: "mode_class", 570: "mode_class", 941: "armed", 990: "steering",
              1010: "armed"}          # tick: state flag xor 1


def sc_flag_flip():
  """Revision 2.5.1 (D1): a flag flip inside {0, 1} that leaves stock mode armed or steering. Steering at 40 km/h:
  mode_class 1 -> 0 at t 300 (a DRIVE frame on that call) and t 521 (no frame, DRIVE frames after), and at t 570 while
  armed in STANDBY; then torque frames from t 870: armed 0 -> 1 at t 941, steering 0 -> 1 at t 990, and armed 0 -> 1 at
  t 1010 followed by DRIVE frames from t 1011. Each is reason 13 STATE_FAULT on its own call. The 2.5 gate (and the
  first 2.5.1 gate, mode_class != 0) skipped the check and steered on unchecked words at t 300 (SpecError)."""
  rp = Ramp(4)

  def plan(t, feed):
    ov = {"speed_raw": 80}
    if t in FLAG_FLIPS:
      ov["poke"] = [[FLAG_FLIPS[t], 1]]
    if t > 1010:
      ov["frame"] = rp.to(C.MODE_DRIVE, 0)
    elif t >= 870:
      ov["frame"] = lambda ctr: A.torque_frame(ctr, 0x800 + 40)
    elif t < 30 or any(f + 20 <= t < f + 70 for f in FLAG_FLIPS if f < 870):
      ov["frame"] = lambda ctr: A.angle_frame(ctr, C.MODE_STANDBY, rp.cur)
    else:
      ov["frame"] = rp.to(C.MODE_DRIVE, 300 if (t // 110) % 2 == 0 else -300)
    return ov
  return run_stock(1040, plan, "cal_first_drive")



WORD_POKES = {250: ("ref_m16", 1 << 20), 300: ("ref_m16", 1 << 31), 400: ("fault", 32), 700: ("fault", 0x81)}


def sc_word_poke():
  """Revision 2.5.1 (D2, D3): words the state check does not cover on calls that cannot steer. Steering at 40 km/h to
  t 200, then torque frames (stock mode): ref_m16 xor 2^20 at t 250 and xor 2^31 at t 300 (dropped before use, the
  reference re-latches); fault xor 32 at t 400 on a STANDBY frame (the STANDBY clears it, as it clears a latched
  fault); STANDBY, then DRIVE to t 600, torque frames, fault xor 0x81 at t 700 on a DRIVE frame (the stock -> angle
  call: reason 13, slot 0, FAULT 1); STANDBY, then DRIVE to the end.
  2.5 overflowed (spec WidthError at t 250) and sent the fault word's low bits as the reason (spec ValueError)."""
  rp = Ramp(4)

  def plan(t, feed):
    ov = {"speed_raw": 80}
    if t in WORD_POKES:
      ov["poke"] = [list(WORD_POKES[t])]
    if t < 30 or 400 <= t < 450 or 701 <= t < 750:
      ov["frame"] = lambda ctr: A.angle_frame(ctr, C.MODE_STANDBY, rp.cur)
    elif 200 <= t < 400 or 600 <= t < 700:
      ov["frame"] = lambda ctr: A.torque_frame(ctr, 0x800 + 40)
    else:
      ov["frame"] = rp.to(C.MODE_DRIVE, 300 if (t // 110) % 2 == 0 else -300)
    return ov
  return run_stock(900, plan, "cal_first_drive")



def cross_cal(rule):
  return ["@sealed", "cal_target_r5", cross_patches()[rule]]


def sc_cross(rule):
  """Revision 2.5.2 (N1): a sealed block breaking one cross-field rule. STANDBY, then DRIVE to 300 at 40 km/h: the cave
  refuses the block at magic init, reason 10 CAL_INVALID with slot 0 on every call, never ARMED."""
  rp = Ramp(4)

  def plan(t, feed):
    if t < 30:
      return {"speed_raw": 80, "frame": lambda ctr: A.angle_frame(ctr, C.MODE_STANDBY, 0)}
    return {"speed_raw": 80, "frame": rp.to(C.MODE_DRIVE, 300)}
  return run_stock(150, plan, cross_cal(rule))


SCENARIOS = {
  "engage_step_pos": (sc_engage_step, None, None),
  "engage_step_neg": (lambda: sc_engage_step(-1), None, None),
  "faults": (sc_faults, None, None),
  "law_and_inhibit": (sc_law_and_inhibit, None, None),
  "lock_and_clamp": (sc_lock_and_clamp, None, None),
  "garbage_init": (sc_garbage_init, GARBAGE, None),
  "rate_and_bad_frames": (sc_rate_and_bad_frames, None, HOT_CAL),
  "gaps": (sc_gaps, None, None),
  "gaps_release": (sc_gaps, None, {"rl_release_d": 3, "d_max": 552, "kpi_q16": [4 * C.Q16] * C.N_SPD}),
  # revision 2
  "first_drive": (sc_engage_step, None, "cal_first_drive"),
  "ff_clip": (lambda: sc_rev2(FF_CLIP), None, FF_CLIP),
  "clamp_decel": (sc_lock_and_clamp, None, {"shaper_acc_max_q8": 300}),
  "imax_table": (sc_imax_table, None, IMAX_CAL),
  "angle_check": (sc_angle_check, None, "cal_first_drive"),
  # revision 2.1
  "pd_loop": (sc_pd_loop, None, PD_CAL),
  "tx_refused": (sc_tx_refused, None, None),
  # revision 2.2
  "override_release": (sc_override_release, None, "cal_first_drive"),
  "engage_offset": (sc_engage_offset, None, "cal_first_drive"),
  "taper_unwind": (sc_taper_unwind, None, TAPER_CAL),
  "jump_burst": (sc_jump_burst, None, None),
  "speed_invalid": (sc_speed_invalid, None, "cal_first_drive"),
  # revision 2.3
  "auth_wrong_target": (sc_auth_wrong_target, None, "cal_fd_v3"),
  "auth_knot_transit": (sc_auth_knot_transit, None, "cal_fd_v3"),
  "ffcap_bind": (sc_ffcap_bind, None, "cal_target_v3"),
  "release_from_cap": (sc_release_from_cap, None, "cal_fd_v3"),
  # revision 2.4
  "unpred_gap": (sc_unpred_gap, None, "cal_first_drive"),
  "gap_rep3": (sc_gap_rep3, None, "cal_first_drive"),
  "stress": (sc_stress, None, "cal_first_drive"),
  "alias50": (sc_alias50, None, "cal_first_drive"),
  "pathb_gap": (sc_pathb_gap, None, "cal_first_drive"),
  "stale_clock": (sc_stale_clock, None, "cal_first_drive"),
  "fade_reentry": (sc_fade_reentry, None, "cal_first_drive"),
  "state_flip": (sc_state_flip, None, "cal_first_drive"),
  "cal_flip": (sc_cal_flip, None, "cal_first_drive"),
  "cal_flip_dmax": (sc_cal_flip_dmax, None, "cal_first_drive"),
  "cal_extreme": (sc_cal_extreme, None, "cal_first_drive"),         # revision 2.5
  "mode_class_flip": (sc_mode_class_flip, None, "cal_first_drive"),  # revision 2.5.1
  "flag_flip": (sc_flag_flip, None, "cal_first_drive"),              # revision 2.5.1 (D1)
  "word_poke": (sc_word_poke, None, "cal_first_drive"),              # revision 2.5.1 (D2, D3)
}


def sealed_blob(base, patches):
  """Revision 2.5.2: the serialised calibration `base` with words written raw (no validate_cal) and the block resealed
  (cal_id, then sum_fix), as a hand-made but correctly sealed block. patches: {field: [[i, value], ...]}."""
  b = bytearray(C.serialise_cal(CS.load(base)))
  for name, items in patches.items():
    off, kind, n = C.CAL_OFFSETS[name]
    for i, v in items:
      assert 0 <= i < n
      if kind == "s32":
        struct.pack_into(">i", b, off + 4 * i, v)
      else:
        struct.pack_into(">H", b, off + 2 * i, v)
  struct.pack_into(">i", b, C.CAL_OFFSETS["cal_id"][0], C.cal_id_of(bytes(b)))
  struct.pack_into(">H", b, C.CAL_LENGTH - 2, 0)
  sm = sum(struct.unpack(f">{(C.CAL_LENGTH - 2) // 2}H", bytes(b[:C.CAL_LENGTH - 2]))) & 0xFFFF
  struct.pack_into(">H", b, C.CAL_LENGTH - 2, (-sm) & 0xFFFF)
  return bytes(b)


# Revision 2.5.2 (N1): one sealed block per cave cross-field rule, each passing every single-word range and breaking
# that rule first (tests/test_rev252 checks both). Base: the owner's first-image calibration.
_R5 = None


def _r5():
  global _R5
  if _R5 is None:
    _R5 = CS.load("cal_target_r5")
  return _R5


def cross_patches():
  c = _r5()
  ax, cap = c["spd_axis"], c["cap_a"]
  return {
    "spd_axis_order": {"spd_axis": [[0, 1]], "spd_recip_q16": [[0, C.Q16 // (ax[1] - 1)]]},     # axis not from 0
    "spd_recip": {"spd_recip_q16": [[0, C.Q16 // (ax[1] - ax[0]) + 1]]},
    "law_order": {"law_t2": [[0, c["law_t1"] - 1]], "law_t3": [[0, c["law_t3"] - 1]]},   # t2 < t1, slopes kept
    "law_slopes": {"law_s01_q16": [[0, C.law_slopes(c)["law_s01_q16"] + 1]]},
    "ff_knee_recip": {"ff_knee_recip_q24": [[0, (1 << 24) // c["ff_knee_q8"] + 1]]},
    "g_pair": {"g_min": [[0, 1024]], "g_max": [[0, 512]]},
    "release_bound": {"rl_release_d": [[0, 2]]},                                         # 5.5 s release (N1)
    "ffcap_le_auth": {"auth_d": [[2, c["auth_d"][2] - 200]]},
    # revision 2.5.3: lock moved below the cap (cap past lock 484 would now break cap_a's 480 deg range first)
    "cap_le_lock": {"lock_a": [[0, cap - 1]]},
    "taper_le_cap": {"taper_zero_a": [[0, cap + 1]]},
    "clamp_le_cap": {"clamp_row": [[0, cap // C.A_PER_TGT + 1]]},
    "toff_le_hi": {"law_toff": [[0, c["law_hi"] + 1]]},
    "cap_slope": {"auth_d": [[1, 1]], "ffcap_d": [[1, 1]]},
  }


def cal_blob(overrides):
  """overrides: None, a dict, or the name of a calibration in cal_sources (loaded with its tags). Revision 2.5.2:
  ["@sealed", base, patches] = sealed_blob(base, patches)."""
  if isinstance(overrides, (list, tuple)) and overrides and overrides[0] == "@sealed":
    return sealed_blob(overrides[1], overrides[2])
  if isinstance(overrides, str):
    return C.serialise_cal(CS.load(overrides))
  if isinstance(overrides, (list, tuple)):        # revision 2.5: [name, {field: value}] = a named calibration, edited
    name, ov = overrides
    o, t = CS.overrides(name)
    o = dict(o, **ov)
    cal = C.cal_values(o, tags=t)
    return C.serialise_cal(cal)
  return C.serialise_cal(C.cal_values(overrides)) if overrides else None


def make_ref(cls=None, cal_overrides=None, fill=None):
  cls = cls or A.AngleRef
  r = cls(cal_blob=cal_blob(cal_overrides))
  if fill is not None:
    r.mem.wr_bytes(C.STATE_BASE, fill)
  return r


def replay(ref, inputs):
  """Open-loop replay. Returns compact per-tick outputs."""
  res = []
  for inp in inputs:
    o = ref.tick(dict(inp))
    if not o["called"]:
      res.append({"called": False})
      continue
    rec = {"reason": o["reason"], "slot": o["slot"] if o["slot_written"] else None}
    others = sorted({a for a, _ in o["writes"]} - {C.SLOT} - set(range(C.STATE_BASE, C.STATE_BASE + C.STATE_SIZE)))
    if others:
      rec["stock_writes"] = [f"0x{a:08X}" for a in others]
    if o["tx_pending"] & 1:
      rec["tx_6b2"] = o["tx_fast"].hex()
    if o["tx_pending"] & 2:
      rec["tx_6b3"] = o["tx_slow"].hex()
    if o["tx_refused"]:
      rec["tx_refused"] = o["tx_refused"]      # handles can_transmit refused (input tx_refuse); cave state unchanged
    res.append(rec)
  return res


def enc_inputs(inputs):
  out = []
  for inp in inputs:
    d = dict(inp)
    d["frame"] = inp["frame"].hex() if inp["frame"] is not None else None
    out.append(d)
  return out


def dec_inputs(rows):
  out = []
  for d in rows:
    d = dict(d)
    d["frame"] = bytes.fromhex(d["frame"]) if d["frame"] is not None else None
    out.append(d)
  return out


SCENARIOS.update({f"cross_{r}": ((lambda r=r: sc_cross(r)), None, cross_cal(r)) for r in C.CROSS_RULES})  # rev 2.5.2


def bound_patches():
  """Revision 2.5.3: sealed edits of cal_target_r5 past the narrowed bounds (lock_a <= 490 deg, cap_a / taper_zero_a <=
  480 deg). taper_zero_a past 480 needs cap_a past 480 or breaks taper_le_cap, so it has no golden of its own."""
  d = C.A_PER_DEG
  return {
    "bounds_lock_491": {"lock_a": [[0, 491 * d]]},
    "bounds_cap_481": {"lock_a": [[0, 490 * d]], "cap_a": [[0, 481 * d]]},
    "bounds_491_481_481": {"lock_a": [[0, 491 * d]], "cap_a": [[0, 481 * d]], "taper_zero_a": [[0, 481 * d]]},
    "bounds_640": {"lock_a": [[0, 640 * d]], "cap_a": [[0, 640 * d]], "taper_zero_a": [[0, 640 * d]]},
  }


def sc_bounds(name):
  """Revision 2.5.3: as sc_cross, a sealed block outside the narrowed lock-zone bounds: CAL_INVALID from magic init."""
  rp = Ramp(4)

  def plan(t, feed):
    if t < 30:
      return {"speed_raw": 80, "frame": lambda ctr: A.angle_frame(ctr, C.MODE_STANDBY, 0)}
    return {"speed_raw": 80, "frame": rp.to(C.MODE_DRIVE, 300)}
  return run_stock(150, plan, ["@sealed", "cal_target_r5", bound_patches()[name]])


SCENARIOS.update({n: ((lambda n=n: sc_bounds(n)), None, ["@sealed", "cal_target_r5", p])
                  for n, p in bound_patches().items()})  # rev 2.5.3
