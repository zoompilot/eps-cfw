# Copyright (c) 2026-, Zeph Leggett.
#
# This file is part of zoompilot and is licensed under the MIT License.
# See the LICENSE.md file in the root directory for more details.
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


TX_FREE = 0xFFFF       # can_transmit's pending halfword after the confirm path freed the mailbox


def _tx_busy(inp, handles):
  """Refuse `handles` on this tick as a busy mailbox: the handle's own previous frame is still pending."""
  inp["tx_refuse"] = list(handles)
  for h in handles:
    inp["tx_pend_fast" if h == C.TX_HANDLE_FAST else "tx_pend_slow"] = h


TX_REFUSED_EVENTS = {   # revision 2.5.4: tick window -> (what happens, refused handles, busy as our own frame)
  (0, 6): ("both counter-0 frames of the run refused, own frame pending: never handed back", [2, 1], True),
  (99, 102): ("one 0x6B2 refused busy: counter and page handed back, its 0x6B3 not sent", [2], True),
  (120, 123): ("one 0x6B2 refused with the mailbox free (offline / group off): consumed, counter jump", [2], False),
  (129, 132): ("one 0x6B3 refused alone: page lost, 0x6B2 counter continuous", [1], True),
  (150, 156): ("0x6B2 refused busy on two pairs in a row: handed back twice", [2, 1], True),
  (280, 320): ("bus jammed to the end: every pair refused busy, counter frozen", [2, 1], True),
}


def sc_tx_refused():
  """Revision 2.1, rewritten for 2.5.4: can_transmit refuses frames (TX_REFUSED_EVENTS); the confirm path has freed
  both mailboxes on every other tick (pending halfwords 0xFFFF). Plus one busy 0x6B2 refusal on the first frame with
  counter 1 after tick 160 (handed back to 15). Control records equal the run without refusals (only telemetry
  changes); tests/test_rev21.py and tests/test_rev254.py check what reaches the bus and what a receiver sees."""
  ins = sc_engage_step()
  for t, inp in enumerate(ins):
    inp["tx_pend_fast"] = inp["tx_pend_slow"] = TX_FREE
    for (a, b), (_, hs, own) in TX_REFUSED_EVENTS.items():
      if a <= t < b:
        if own:
          _tx_busy(inp, hs)
        else:
          inp["tx_refuse"] = list(hs)
  rows = replay(make_ref(), ins)
  t1 = next(t for t, r in enumerate(rows) if 160 < t < 280 and "tx_6b2" in r and int(r["tx_6b2"][13], 16) == 1)
  _tx_busy(ins[t1], [C.TX_HANDLE_FAST])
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
  ref = make_ref(cal_overrides=_v3_at_limit("cal_target_v3"))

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


# ---- revision 2.6.0 (trial: control/r8_trial): the R8 loop law ------------------------------------------------------------
R8_FLAG_CLEAR = ["cal_target_r8", {"flags": 0}]


def _noise(t, k=0x9E3779B1):
  """Deterministic +-7 unit (0.9 deg/s) pseudo-noise for the motor speed (no rng: the golden stores the inputs)."""
  return ((t * k >> 7) % 15) - 7


def sc_r8_steps():
  """2.6: closed loop (toy plant) on cal_target_r8 at 70 / 108 / 35 km/h: +-10 / +-30 deg target moves at a panda-legal
  pace (errors far above E_INT_SAT; D saturates both ways on the large moves), motor speed with noise on top of the
  plant's, a driver push to 25 counts (law gain to 0: AUTHORITY_ZERO, then the slow recovery) and release."""
  rp = Ramp(3)

  def f(t, feed):
    o = {"speed_raw": 140 if t < 700 else 216 if t < 1300 else 70}
    o["motor_w_noise"] = _noise(t)
    if 900 <= t < 1000:
      o["drv_raw"] = 640
    if t < 40:
      o["frame"] = rp.to(C.MODE_STANDBY, 0)
    else:
      o["frame"] = rp.to(C.MODE_DRIVE, (100, -100, 300, -300, 0)[((t - 40) // 160) % 5])
    return o
  return run_closed_noise([f] * 1800, ref=make_ref(cal_overrides="cal_target_r8"))


class PlantCarSign(Plant):
  """Revision 2.7: the toy column with the driver torque word in the car's sign. On the car 0xFFF8500C > 0 is a hand
  pushing the same way as a positive slot (motor-positive = op-negative) [measured, drive 3: page LAW DRIVER =
  -T x 10 / 256 against carState steeringTorque, r = 0.986; SLOT against LKAS_EFFECTIVE, r = -1.000]. Plant (above)
  has it the other way round, which no test before 2.7 depended on (the law was sign-blind)."""

  def step(self, slot, drv_raw=0):
    return super().step(slot, -drv_raw)


def run_closed_noise(ticks, ref=None, plant=None):
  """run_closed with motor_w_noise (a harness key, not an input) added to the plant's motor speed."""
  ref = ref or A.AngleRef()
  plant = plant or Plant(0)
  feed = Feed()
  th, w = 0, 0
  out = []
  for t, f in enumerate(ticks):
    inp = A.default_inputs()
    ov = f(t, feed) or {}
    inp.update({"m_rel": th, "m_abs": th, "sas16": -th, "motor_w": max(-32767, min(32767, w + ov.get("motor_w_noise", 0)))})
    inp.update({k: v for k, v in ov.items() if k not in ("frame", "motor_w_noise")})
    fr = ov.get("frame")
    if callable(fr):
      fr = fr(feed.next_ctr()) if feed.due(t) else None
    inp["frame"] = fr
    o = ref.tick(inp)
    out.append(inp)
    th, w = plant.step(o["slot_consumed"], inp["drv_raw"])
    th = max(-32000, min(32000, th))
    w = max(-32000, min(32000, w))
  return out


def sc_r8_sat_reverse():
  """2.6: open loop, wheel stuck at 0 (motor speed swinging +-60 deg/s once the reference has latched): a wrong target
  ramped to +30 / -30 deg, reversing every 300 ticks, at 108 then 50 km/h. D sits past dlim both ways; on each
  reversal e changes sign while D is still past the limit the old way, so the directional freeze lets the integrator
  unwind (d > dlim with e < 0, and the mirror)."""
  rp = Ramp(3)
  return open_loop(1500, lambda t: 216 if t < 800 else 100,
                   lambda t: rp.to(C.MODE_STANDBY, 0) if t < 40 else
                   rp.to(C.MODE_DRIVE, 300 if ((t - 40) // 300) % 2 == 0 else -300),
                   extra=lambda t: {"motor_w": 0 if t < 60 else ((t % 50) - 25) * 20 + _noise(t)})


R8_WIND_CAL = ["cal_target_r8", {"ki_q16": [2000] * C.N_SPD, "i_step_max_q16": 2 * C.Q16}]


def sc_r8_auth_cap():
  """2.6: the wheel held short of a steady 5 deg target (open loop) at 20 km/h with a fast integrator (test ki) winds I
  past 862 units (dlim there is the stock 1724); the speed then rises to 50 km/h, where i_max(v) (about 1120) is above
  the stock limit (862): dlim falls below |I| and the clamp |I| <= min(i_max(v), dlim) takes I to 862 (the integrator
  alone never asks for more than the output can deliver); back to 20 km/h, I winds again."""
  return open_loop(1500, lambda t: 40 if t < 700 else min(100, 40 + (t - 700) // 4) if t < 1100 else 40,
                   lambda t: standby(0) if t < 30 else drive(50), extra=lambda t: {"motor_w": _noise(t)})


def sc_r8_reset_motion():
  """2.6: the wheel turning at 40-120 deg/s (angle integrated from the motor speed, SAS consistent) through repeated
  engages: STANDBY / DRIVE every 150 ticks, a stock-state exit (lk_state 4) and an invalid SAS, each a reset_loop
  mid-motion (2.6.0-2.6.1: wop_f back to 0, the filter restarting from 0 with the wheel moving; revision 2.6.2: the
  history primed with the reset call's read, so the next engage starts from the moving wheel's speed)."""
  feed = Feed()
  out = []
  th = 0
  tgt = 0
  for t in range(1500):
    inp = A.default_inputs()
    inp["speed_raw"] = 140
    w = 0 if t < 60 else round((40 + 80 * ((t // 37) % 2)) / 0.1245) * (1 if (t // 97) % 2 else -1) + _noise(t)
    th += round(w * 0.1245 * 0.004 * 16)
    th = max(-3000, min(3000, th))
    inp.update(m_rel=th, m_abs=th, sas16=-(th - round(w * 0.1245 * 0.020 * 16)), motor_w=w)
    if 600 <= t < 640:
      inp["lk_state"] = 4
    if 900 <= t < 905:
      inp["sas_invalid"] = 1
    fr = None
    if feed.due(t):
      goal = -th * 10 // 16
      tgt += max(-3, min(3, goal - tgt))
      mode = C.MODE_STANDBY if t < 40 or (t // 150) % 3 == 2 else C.MODE_DRIVE
      fr = A.angle_frame(feed.next_ctr(), mode, tgt)
    inp["frame"] = fr
    out.append(inp)
  return out


# ---- revision 2.6.1: the kv target-rate feed-forward ------------------------------------------------------------------
KV_CAL = "cal_target_r8k"
# revision 2.6.3 (the feed-forward clamp to A(v)): r8k with KS x 2, kv at its bounds on the 0-40 km/h knots and F(v)
# 1608 / 2208 (A 2208), so capped FF + kv exceeds A on the 40-60 km/h segment (the clamp binds both signs); and r8k with
# FLAG_FF_CAP clear (KS r + KF + kv against A alone).
FF_CLAMP_SEG_CAL = ["cal_target_r8k", {"ks_q16": [2 * C.Q16] * C.N_SPD, "kv_q16": [C.KV_MAX_Q16] * 3 + [0] * 3,
                                       "kv_sat": C.KV_SAT_MAX, "ffcap_d": [1608, 1608, 1608, 2208, 2208, 2208]}]
FF_CLAMP_CLEAR_CAL = ["cal_target_r8k", {"flags": C.FLAG_WOP_LPF}]
# revision 2.6.2: the corner calibrations keep r8k's F(v) where kv_sat fits under A(v) = 2208 and lower it by kv_sat at
# the 60 km/h and higher knots (r8k has F = A = 2208 there), so they pass the kv term of the ffcap_le_auth cross rule;
# the 2.6.1 goldens (tests/golden/rev261/) keep the 2.6.1 forms, which that rule refuses
KV_FFCAP_600 = [650, 900, 1400, 1608, 1608, 1608]
KV_FFCAP_3 = [650, 900, 1400, 2205, 2205, 2205]
KV_KNOTS_CAL = ["cal_target_r8k", {"kv_q16": [1000, 2500, 4000, 5500, 7000, 8000], "kv_sat": 600, "ffcap_d": KV_FFCAP_600}]
KV_MAX_CAL = ["cal_target_r8k", {"kv_q16": [C.KV_MAX_Q16] * C.N_SPD, "kv_sat": C.KV_SAT_MAX, "ffcap_d": KV_FFCAP_600}]
KV_SAT0_CAL = ["cal_target_r8k", {"kv_q16": [C.KV_MAX_Q16] * C.N_SPD, "kv_sat": 0}]
KV_ROUND_CAL = ["cal_target_r8k", {"kv_q16": [1, 3, 7, 1001, 3001, 7999], "kv_sat": 3, "ffcap_d": KV_FFCAP_3}]


_KV_JUMP = None


def _kv_ramp_to(rp, v_raw, mode, goal, step=25):
  """rp.to(mode, goal) with a panda-legal step per frame (0.1 deg) at EPS speed v_raw: under the jump row's per-tick
  allowance x 2 (frames are 2 or 3 ticks apart), at most 25 (2.5 deg, openpilot's MAX_ANGLE_RATE)."""
  global _KV_JUMP
  if _KV_JUMP is None:
    _KV_JUMP = C.gen_clamp_and_jump()[1]
  rp.step = max(1, min(step, _KV_JUMP[v_raw] * 2 // C.A_PER_TGT - 1))
  return rp.to(mode, goal)


def sc_kv_turns(cal=KV_CAL, speeds=(10, 40, 60, 80, 100, 130, 30), goals=(900, -900, 300, -600, 0)):
  """2.6.1: closed loop (toy plant, motor-speed noise) through town-turn target moves at a panda-legal pace on the
  kv calibration: 5 to 65 km/h in 250-tick blocks (the kv knots 0 / 20 / 40 km/h, the falling segment to 0 at 60 km/h
  and the 0 knots above), targets swinging +-90 / +-30 / -60 deg at 250 / 100 / 30 / 20 / 10 deg/s (2.5 / 1 / 0.3 /
  0.2 / 0.1 deg per frame), so the shaped rate is large and small both ways and the kv term saturates at kv_sat on
  the fast moves and is between 0 and the saturation on the slow ones."""
  rp = Ramp(25)

  def f(t, feed):
    v = speeds[min(len(speeds) - 1, t // 250)]
    o = {"speed_raw": v, "motor_w_noise": _noise(t)}
    if t < 40:
      o["frame"] = _kv_ramp_to(rp, v, C.MODE_STANDBY, 0)
    else:
      k = (t - 40) // 130
      o["frame"] = _kv_ramp_to(rp, v, C.MODE_DRIVE, goals[k % len(goals)], (25, 10, 3, 2, 1, 25, 3)[k % 7])
    return o
  return run_closed_noise([f] * (250 * len(speeds)), ref=make_ref(cal_overrides=cal))


def sc_kv_reset_latch():
  """2.6.1: the kv calibration at 15 km/h, closed loop, target swinging +-60 deg at 2.5 deg per frame; while the
  wheel moves: a driver push above law_hi (latch: gain 0, r pinned, v 0 every latched tick, release after law_toff),
  a STANDBY mid-move (reset_loop), a stock-state exit (lk_state 4), an invalid SAS, and a push in the law's band
  above law_t3 without a latch (law gain 0: AUTHORITY_ZERO with the shaper still moving)."""
  rp = Ramp(25)

  def f(t, feed):
    o = {"speed_raw": 30, "motor_w_noise": _noise(t)}
    if 400 <= t < 440 or 1400 <= t < 1430:
      o["drv_raw"] = 900
    if 1100 <= t < 1200:
      o["drv_raw"] = -660
    if 900 <= t < 910:
      o["lk_state"] = 4
    if 1000 <= t < 1004:
      o["sas_invalid"] = 1
    stb = t < 40 or 700 <= t < 708 or 912 <= t < 920 or 1006 <= t < 1014
    o["frame"] = rp.to(C.MODE_STANDBY if stb else C.MODE_DRIVE, (600, -600)[((t - 40) // 110) % 2])
    return o
  return run_closed_noise([f] * 1700, ref=make_ref(cal_overrides=KV_CAL))


def sc_kv_round():
  """2.6.1: rounding corners: kv 1 / 3 / 7 / 1001 / 3001 / 7999 (Q16) and kv_sat 3, open loop with small and large
  target moves both ways at six speeds, so kv x v is often a fraction of 2^16 on both signs (rounded toward zero; a
  floor would give one more on the negative side) and the saturation at 3 binds on the larger rates."""
  rp = Ramp(25)
  sp = (0, 20, 50, 100, 140, 200)
  return open_loop(1500, lambda t: sp[min(5, t // 250)],
                   lambda t: rp.to(C.MODE_STANDBY, 0) if t < 40 else
                   _kv_ramp_to(rp, sp[min(5, t // 250)], C.MODE_DRIVE, (40, -40, 5, -5, 120, -120)[((t - 40) // 60) % 6],
                               (25, 3, 1, 1, 10, 2)[((t - 40) // 60) % 6]),
                   extra=lambda t: {"motor_w": _noise(t)})


def _v3_at_limit(name):
  """2.8 round 4 (review finding 10, cross rule auth_at_limit): the cave refuses auth_d below min(d_max, 1724), so in
  2.7 the four A(v) goldens run their 2.3 calibration with auth_d raised to that floor (flat at 1724 against d_max
  2208: the cap still binds, at the floor). 2.6.4 keeps the calibration as it was."""
  if not C.REV27_LAYOUT:
    return name
  o, _ = CS.overrides(name)
  lim = min(o.get("d_max", C.CAL_DEFAULT["d_max"]), C.STOCK_TABLE_MAX)
  return [name, {"auth_d": [max(a, lim) for a in o["auth_d"]]}]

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
  "auth_wrong_target": (sc_auth_wrong_target, None, _v3_at_limit("cal_fd_v3")),
  "auth_knot_transit": (sc_auth_knot_transit, None, _v3_at_limit("cal_fd_v3")),
  "ffcap_bind": (sc_ffcap_bind, None, _v3_at_limit("cal_target_v3")),
  "release_from_cap": (sc_release_from_cap, None, _v3_at_limit("cal_fd_v3")),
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
  # revision 2.6.0
  "r8_steps": (sc_r8_steps, None, "cal_target_r8"),
  "r8_sat_reverse": (sc_r8_sat_reverse, None, "cal_target_r8"),
  "r8_sat_reverse_clear": (sc_r8_sat_reverse, None, R8_FLAG_CLEAR),
  "r8_auth_cap": (sc_r8_auth_cap, None, R8_WIND_CAL),
  "r8_reset_motion": (sc_r8_reset_motion, None, "cal_target_r8"),
  # revision 2.6.1
  "kv_turns": (sc_kv_turns, None, KV_CAL),
  "kv_knots": ((lambda: sc_kv_turns(KV_KNOTS_CAL, speeds=(0, 20, 40, 60, 80, 100, 120, 140, 160, 200, 240, 300),
                                    goals=(300, -300, 100, -150, 0))), None, KV_KNOTS_CAL),
  "kv_max": ((lambda: sc_kv_turns(KV_MAX_CAL, speeds=(0, 30, 60, 90, 10))), None, KV_MAX_CAL),
  "kv_sat0": ((lambda: sc_kv_turns(KV_SAT0_CAL, speeds=(0, 30, 60, 90, 10))), None, KV_SAT0_CAL),
  "kv_reset_latch": (sc_kv_reset_latch, None, KV_CAL),
  "kv_round": (sc_kv_round, None, KV_ROUND_CAL),
  # revision 2.6.3
  "ff_clamp_seg": ((lambda: sc_kv_turns(FF_CLAMP_SEG_CAL, speeds=(84, 92, 100, 108, 116, 118),
                                        goals=(900, -900, 600, -600, 0))), None, FF_CLAMP_SEG_CAL),
  "ff_clamp_seg_neg": ((lambda: sc_kv_turns(FF_CLAMP_SEG_CAL, speeds=(84, 92, 100, 108, 116, 118),
                                            goals=(-900, 900, -600, 600, 0))), None, FF_CLAMP_SEG_CAL),
  "ff_clamp_clear": ((lambda: sc_kv_turns(FF_CLAMP_CLEAR_CAL, speeds=(0, 10, 20, 30, 40, 60),
                                          goals=(-1800, 1800, -1800, 1800, 0))), None, FF_CLAMP_CLEAR_CAL),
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


def _cross_all(c, ax, cap):
  return {
    "spd_axis_order": {"spd_axis": [[0, 1]], "spd_recip_q16": [[0, C.Q16 // (ax[1] - 1)]]},     # axis not from 0
    "spd_recip": {"spd_recip_q16": [[0, C.Q16 // (ax[1] - ax[0]) + 1]]},
    "law_order": {"law_t2": [[0, c["law_t1"] - 1]], "law_t3": [[0, c["law_t3"] - 1]]},   # t2 < t1, slopes kept
    "law_slopes": {"law_s01_q16": [[0, C.law_slopes(c)["law_s01_q16"] + 1]]},            # (2.6.4 rules only)
    "ff_knee_recip": {"ff_knee_recip_q24": [[0, (1 << 24) // c["ff_knee_q8"] + 1]]},
    "g_pair": {"g_min": [[0, 1024]], "g_max": [[0, 512]]},
    "release_bound": {"rl_release_d": [[0, 2]]},                                         # 5.5 s release (N1)
    "ffcap_le_auth": {"auth_d": [[2, c["auth_d"][2] - 200]]},
    # revision 2.5.3: lock moved below the cap (cap past lock 484 would now break cap_a's 480 deg range first)
    "cap_le_lock": {"lock_a": [[0, cap - 1]]},
    "taper_le_cap": {"taper_zero_a": [[0, cap + 1]]},
    "clamp_le_cap": {"clamp_row": [[0, cap // C.A_PER_TGT + 1]]},
    "toff_le_hi": {"law_toff": [[0, c["law_hi"] + 1]]},
    "cap_slope": {"auth_d": [[1, C.STOCK_TABLE_MAX]], "ffcap_d": [[1, C.STOCK_TABLE_MAX]], "rl_q10": [[0, 1024]]} if C.REV27_LAYOUT else {"auth_d": [[1, 1]], "ffcap_d": [[1, 1]]},
    # 2.8 round 4
    "auth_at_limit": {"auth_d": [[3, C.STOCK_TABLE_MAX - 1]], "ffcap_d": [[3, C.STOCK_TABLE_MAX - 1]]},
    "spd_axis_fixed": {"spd_axis": [[5, 200]], "spd_recip_q16": [[4, C.Q16 // 40]]},
    # revision 2.7
    "hand_over": {"law_stock_n": [[0, 350]]},      # past 350 with any release ramp
    "hands_order": {"hands_t_off": [[0, c.get("hands_t_on", 384) + 1]]},
  }


def cross_patches():
  c = _r5()
  ax, cap = c["spd_axis"], c["cap_a"]
  return {
    "spd_axis_order": {"spd_axis": [[0, 1]], "spd_recip_q16": [[0, C.Q16 // (ax[1] - 1)]]},     # axis not from 0
    "spd_recip": {"spd_recip_q16": [[0, C.Q16 // (ax[1] - ax[0]) + 1]]},
    "law_order": {"law_t2": [[0, c["law_t1"] - 1]], "law_t3": [[0, c["law_t3"] - 1]]},   # t2 < t1, slopes kept
    "law_slopes": {"law_s01_q16": [[0, C.law_slopes(c)["law_s01_q16"] + 1]]},            # (2.6.4 rules only)
    "ff_knee_recip": {"ff_knee_recip_q24": [[0, (1 << 24) // c["ff_knee_q8"] + 1]]},
    "g_pair": {"g_min": [[0, 1024]], "g_max": [[0, 512]]},
    "release_bound": {"rl_release_d": [[0, 2]]},                                         # 5.5 s release (N1)
    "ffcap_le_auth": {"auth_d": [[2, c["auth_d"][2] - 200]]},
    # revision 2.5.3: lock moved below the cap (cap past lock 484 would now break cap_a's 480 deg range first)
    "cap_le_lock": {"lock_a": [[0, cap - 1]]},
    "taper_le_cap": {"taper_zero_a": [[0, cap + 1]]},
    "clamp_le_cap": {"clamp_row": [[0, cap // C.A_PER_TGT + 1]]},
    "toff_le_hi": {"law_toff": [[0, c["law_hi"] + 1]]},
    "cap_slope": {"auth_d": [[1, C.STOCK_TABLE_MAX]], "ffcap_d": [[1, C.STOCK_TABLE_MAX]], "rl_q10": [[0, 1024]]} if C.REV27_LAYOUT else {"auth_d": [[1, 1]], "ffcap_d": [[1, 1]]},
    # 2.8 round 4
    "auth_at_limit": {"auth_d": [[3, C.STOCK_TABLE_MAX - 1]], "ffcap_d": [[3, C.STOCK_TABLE_MAX - 1]]},
    "spd_axis_fixed": {"spd_axis": [[5, 200]], "spd_recip_q16": [[4, C.Q16 // 40]]},
    # revision 2.7
    "hand_over": {"law_stock_n": [[0, 350]]},      # past 350 with any release ramp
    "hands_order": {"hands_t_off": [[0, c.get("hands_t_on", 384) + 1]]},
  } if not C.REV27_LAYOUT else {k: v for k, v in _cross_all(c, ax, cap).items() if k not in ("cap_le_lock", "hands_order", "toff_le_hi")}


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


def cal53_blob(overrides):
  """Revision 3.3: the cal53 block of the same calibration as cal_blob(overrides) (None: consts.cal_values())."""
  if not C.v53_on():
    return None
  if isinstance(overrides, (list, tuple)) and overrides and overrides[0] == "@sealed":
    return C.serialise_cal53(CS.load(overrides[1]))
  if isinstance(overrides, str):
    return C.serialise_cal53(CS.load(overrides))
  if isinstance(overrides, (list, tuple)):
    name, ov = overrides
    o, t = CS.overrides(name)
    return C.serialise_cal53(C.cal_values(dict(o, **ov), tags=t))
  return C.serialise_cal53(C.cal_values(overrides)) if overrides else None


def make_ref(cls=None, cal_overrides=None, fill=None):
  cls = cls or A.AngleRef
  r = cls(cal_blob=cal_blob(cal_overrides), cal53=cal53_blob(cal_overrides))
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
    if o["tx_pending"] & 2 and (C.TX_HANDLE_SLOW in o["tx_sent"] or C.TX_HANDLE_SLOW in o["tx_refused"]):
      rec["tx_6b3"] = o["tx_slow"].hex()       # revision 2.5.4: not handed over after a 0x6B2 hand-back
    if o["tx_refused"]:
      rec["tx_refused"] = o["tx_refused"]      # handles can_transmit refused (input tx_refuse)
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


def ffcap_kv_patches():
  """Revision 2.6.2: sealed edits of cal_target_r5 (flags 0, A = F = 2208 at every knot, kv 0) for the kv term of the
  ffcap_le_auth cross rule. cross_ffcap_kv: kv_q16 1 at the 40 km/h knot and kv_sat 1, so F + kv_sat is one unit over A
  there (refused; the 2.6.1 rule accepts it). cross_ok_ffcap_kv_edge: F 300 below A at that knot with kv_q16 1 and
  kv_sat 300 (F + kv_sat = A, accepted), and F = A with kv_sat 300 at the five knots where kv is 0 (accepted only if the
  kv term is gated on kv_q16 > 0). Both pass every single-word range."""
  f2 = _r5()["ffcap_d"][2]
  return {"cross_ffcap_kv": {"kv_q16": [[2, 1]], "kv_sat": [[0, 1]]},
          "cross_ok_ffcap_kv_edge": {"ffcap_d": [[2, f2 - 300]], "kv_q16": [[2, 1]], "kv_sat": [[0, 300]]}}


def sc_sealed_r5(name):
  """sc_cross's run (STANDBY, then DRIVE to 300 at 40 km/h) on the sealed block ffcap_kv_patches()[name]: CAL_INVALID
  on every call if refused, steering if accepted."""
  rp = Ramp(4)

  def plan(t, feed):
    if t < 30:
      return {"speed_raw": 80, "frame": lambda ctr: A.angle_frame(ctr, C.MODE_STANDBY, 0)}
    return {"speed_raw": 80, "frame": rp.to(C.MODE_DRIVE, 300)}
  return run_stock(150, plan, ["@sealed", "cal_target_r5", ffcap_kv_patches()[name]])


SCENARIOS.update({n: ((lambda n=n: sc_sealed_r5(n)), None, ["@sealed", "cal_target_r5", p])
                  for n, p in ffcap_kv_patches().items()})   # revision 2.6.2


# ---- revision 2.6.4 phase 1: the slew monitor (ERRATA P2) and the tighter bounds (P1, P3) --------------------------
SLEW_POKES = {   # tick: [[field, xor], ...]; a pair poked together stays a valid pair. Values chosen on this run
  200: [["slot_consumed", 0x0100], ["slot_cmp", 0x0100]],     # the law's reference 58 -> 314: next step 242 from 58
  560: [["mon_slot", 0x0003]],                                # the monitor's pair broken (-646 -> -647, cmp not)
  842: [["mon_slot", 0x000E], ["mon_cmp", 0x000E]],           # monitor reference 488 -> 486: the law's +14 is 16
  1024: [["slot_consumed", 0xFE15], ["slot_cmp", 0xFE15]],    # the law's reference -291 -> +200, across 0
}
SLEW_STANDBY = (250, 470, 610, 750, 890, 1030)


def sc_slew_pokes(cal="cal_target_r8n"):
  """Revision 2.6.4 (P2): steering at 40 km/h with the target swinging +-30 deg at 1 deg per frame (the rate limit
  binds on most calls), and the words the law and the monitor keep poked as SLEW_POKES lists: a law reference moved
  far (the law's next step is far from what was handed over: reason 14), a monitor reference moved by a few units, a
  broken monitor pair, a monitor reference moved 2 units against the motion (a step of 16 slot units = 5.4 output
  units), a law reference moved across 0. Each trip writes 0 at once (slew_trip). Each poke is followed by STANDBY at the next SLEW_STANDBY (the latched
  fault clears) and DRIVE again. Stock frames with stock's own slot +300 (the cave last wrote -358) from t 1100 to
  1150, then STANDBY: the release starts from stock's slot, which the monitor followed."""
  rp = Ramp(10)

  def plan(t, feed):
    ov = {"speed_raw": 80}
    if t in SLEW_POKES:
      ov["poke"] = [list(x) for x in SLEW_POKES[t]]
    if 1100 <= t < 1150:
      ov["slot_entry"] = 300
      ov["frame"] = lambda ctr: A.torque_frame(ctr, 0x800 + 40)
    elif t < 30 or any(b <= t < b + 20 for b in SLEW_STANDBY) or 1150 <= t < 1180:
      ov["frame"] = lambda ctr: A.angle_frame(ctr, C.MODE_STANDBY, rp.cur)
    else:
      ov["frame"] = rp.to(C.MODE_DRIVE, 300 if (t // 60) % 2 == 0 else -300)
    return ov
  return run_stock(1300, plan, cal)


SCENARIOS["slew_pokes"] = (sc_slew_pokes, None, "cal_target_r8n")
SCENARIOS["slew_pokes_default"] = ((lambda: sc_slew_pokes(None)), None, None)


def bound264_patches():
  """Revision 2.6.4 (P1, P3): sealed edits of cal_target_r5 past the 2.6.4 bounds (each passes 2.6.3's)."""
  if C.REV27_LAYOUT:       # revision 2.7: the rate word is rl_q10; the same two values in its unit (above 5296)
    rl6, rl16 = {"rl_q10": [[0, 6 << 10]]}, {"rl_q10": [[0, 16 << 10]]}
  else:
    rl6, rl16 = {"rl_d": [[0, 6]]}, {"rl_d": [[0, 16]]}
  return {"bounds264_rl_d_6": rl6, "bounds264_rl_d_16": rl16,
          "bounds264_rl_release_9": {"rl_release_d": [[0, 9]]},
          "bounds264_kpo_0": {"kpo_q16": [[3, 0]]}, "bounds264_kpi_0": {"kpi_q16": [[5, 0]]}}


SCENARIOS.update({n: ((lambda n=n: sc_sealed_bounds264(n)), None, ["@sealed", "cal_target_r5", p])
                  for n, p in bound264_patches().items()})


def sc_sealed_bounds264(name):
  """As sc_bounds: CAL_INVALID from magic init under 2.6.4; 2.6.3 accepted the block and steered."""
  rp = Ramp(10)

  def plan(t, feed):
    if t < 30:
      return {"speed_raw": 80, "frame": lambda ctr: A.angle_frame(ctr, C.MODE_STANDBY, 0)}
    return {"speed_raw": 80, "frame": rp.to(C.MODE_DRIVE, 300 if (t // 60) % 2 == 0 else -300)}
  return run_stock(200, plan, ["@sealed", "cal_target_r5", bound264_patches()[name]])


def bound_patches():
  """Revision 2.5.3: sealed edits of cal_target_r5 past the narrowed bounds (lock_a <= 490 deg, cap_a / taper_zero_a <=
  480 deg). taper_zero_a past 480 needs cap_a past 480 or breaks taper_le_cap, so it has no golden of its own."""
  d = C.A_PER_DEG
  return {
    "bounds_lock_491": {"lock_a": [[0, 491 * d]]},
    "bounds_cap_481": {"lock_a": [[0, 490 * d]], "cap_a": [[0, 481 * d]]},
    "bounds_491_481_481": {"lock_a": [[0, 491 * d]], "cap_a": [[0, 481 * d]], "taper_zero_a": [[0, 481 * d]]},
    "bounds_640": {"lock_a": [[0, 640 * d]], "cap_a": [[0, 640 * d]], "taper_zero_a": [[0, 640 * d]]},
  } if not C.REV27_LAYOUT else {   # 2.8 round 3: lock_a left the block (its golden retires); cap and taper stay
    "bounds_cap_481": {"cap_a": [[0, 481 * d]]},
    "bounds_491_481_481": {"cap_a": [[0, 481 * d]], "taper_zero_a": [[0, 481 * d]]},
    "bounds_640": {"cap_a": [[0, 640 * d]], "taper_zero_a": [[0, 640 * d]]},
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


# ---- revision 2.7 TRIAL (control/rev27_trial_2026-12-10), round 3: H, the hand-over latch, the hands level, the blend --
R9A = "cal_target_r9a"
R9A_LATCH = [R9A, {"law_hi": 717, "law_latch_n": 13, "h_k_q16": 0}]   # H off, a quick latch: 28 counts opposing, 52 ms
if C.REV27_LAYOUT:   # 2.8 round 3 (owner 2026-12-10): no own counter; H off, the stock-counter latch alone
  R9A_LATCH = [R9A, {"h_k_q16": 0}]
R9A_NOH = [R9A, {"h_k_q16": 0}]   # no H: the stock-counter latch alone carries the bound


class PlantNoHand(PlantCarSign):
  """Nobody holds the wheel: the torque word (a stuck sensor) does not act on the column."""

  def step(self, slot, drv_raw=0):
    return Plant.step(self, slot, 0)


class NoTrackRef(A.AngleRef):
  """Revision 2.8: the spec with the tracking self-check masked. Only used to RECORD the toy column's closed-loop
  inputs of the round-3/4 law scenarios (_r27), so the recorded wheel is the law's own; the goldens then replay those
  inputs on the live spec (the self-check may end the run) and the law properties replay them masked."""

  def track_check(self, *a):
    return False


def _r27(n, drv, tgt=lambda t: 0, speed=lambda t: 140, cal=R9A, noise=True, plant=None, live=False):
  """Closed loop (toy plant) on a 2.7 calibration: drv(t) = the driver torque word (0xFFF8500C, motor sign, 25.6 per
  0x240 count), tgt(t) the target (0.1 deg) walked at a panda-legal pace, speed(t) the speed word."""
  rp = Ramp(3)

  def f(t, feed):
    o = {"speed_raw": speed(t), "drv_raw": drv(t)}
    if noise:
      o["motor_w_noise"] = _noise(t)
    o["frame"] = rp.to(C.MODE_STANDBY, 0) if t < 40 else rp.to(C.MODE_DRIVE, tgt(t))
    return o
  return run_closed_noise([f] * n, ref=make_ref(cls=None if live else NoTrackRef, cal_overrides=cal), plant=plant or PlantCarSign(0))


def _pulses(t, period, levels):
  """Trapezoid pushes: one per `period` ticks, level levels[k] (signed units), 40-tick ramps, held half the period."""
  k = (t // period) % len(levels)
  x = t % period
  lv = levels[k]
  if x < 40:
    return lv * x // 40
  if x < period // 2:
    return lv
  if x < period // 2 + 40:
    return lv * (period // 2 + 40 - x) // 40
  return 0


def sc_r27_push(cal=R9A):
  """2.7: straight (target 0) at 70 km/h, then 30, then 110: pushes of 8, 14, 20, 26 counts each way, held 0.6 s and
  released. The reference does not move (no yield); hands level 0 and 1; H acts only on the 26-count pushes while the
  demand is against them; never latched."""
  lv = [205, -205, 358, -358, 512, -512, 666, -666]
  return _r27(3 * 8 * 300 + 100, lambda t: _pulses(max(0, t - 100), 300, lv) if t >= 100 else 0,
              speed=lambda t: 140 if t < 2500 else 60 if t < 4900 else 220, cal=cal)


def sc_r27_latch():
  """2.7: a firm opposing hand, H off and a quick latch (R9A_LATCH). The target walks to +20 deg and holds; the hand
  pushes the other way at 31, 35 and 45 counts (above law_hi; the output opposes it): latched after law_latch_n counted
  ticks (gain 0, AUTHORITY_ZERO, level 3, reference on the wheel), released law_release_n ticks after the torque falls
  below law_toff, gain back at law_up. Then the same pushes with the torque dithering +-3 counts around the latch level
  every 8 ticks (the leaky counter still latches), at 70 and at 30 km/h."""
  def drv(t):
    if t < 300:
      return 0
    k, x = (t - 300) // 500, (t - 300) % 500
    lv = (794, 896, 1152, 742, 742, 794)[k % 6]
    if x >= 250:
      return 0
    d = lv * min(x, 30) // 30
    if k % 6 in (3, 4) and x >= 30:
      d += 77 if (x // 4) % 4 else -77          # above law_hi on 3 ticks in 4
    return d                       # motor sign > 0 = a hand pushing op-negative, against an op-positive output
  return _r27(300 + 12 * 500, drv, tgt=lambda t: 200, speed=lambda t: 140 if t < 3300 else 60, cal=R9A_LATCH)


def _r27_stuck(n, drv, tgt, speed, cal, wheel=0, standby=0, extra=None):
  """Open loop: the wheel does not move (held at `wheel`, 1/16 deg motor sign), so the output sits at the limit toward
  the target. standby: the STANDBY frames' target (0.1 deg)."""
  ref, feed, rp, out = make_ref(cal_overrides=cal), Feed(), Ramp(3), []
  for t in range(n):
    inp = A.default_inputs()
    inp.update({"speed_raw": speed, "drv_raw": drv(t), "motor_w": _noise(t), "m_rel": wheel, "m_abs": wheel, "sas16": -wheel})
    fr = rp.to(C.MODE_STANDBY, standby) if t < 40 else rp.to(C.MODE_DRIVE, tgt(t))
    inp["frame"] = fr(feed.next_ctr()) if feed.due(t) else None
    if extra is not None:
      inp.update(extra(t))
    ref.tick(inp)
    out.append(inp)
  return out


def sc_r27_stockn():
  """2.7 round 4, the stock-counter trigger and the release boundary alone. Wheel held, demand at the limit, the
  torque word small, stock's counter FORCED (input stk_ovr): 133 for ticks 300..399 (no latch: law_stock_n is 134),
  134 on tick 400 (latch on that tick), 0 after. Then the release: |T| = 383 (one under law_toff 384) for 24 ticks from
  430, 384 for 30 ticks (counts nothing: the test is strictly below), 383 again from 484: released on its 25th tick,
  508. Then a helping hand of 40 counts with stock's counter forced to 133: no latch."""
  def drv(t):
    return 383 if 430 <= t < 454 else 384 if 454 <= t < 484 else 383 if 484 <= t < 700 else -1024 if 900 <= t < 1200 else 500 if 400 <= t < 430 else 0
  def extra(t):
    return {"stk_ovr": 133 if 300 <= t < 400 or 900 <= t < 1200 else 134 if t == 400 else 0}
  return _r27_stuck(1300, drv, lambda t: 400, 120, R9A, extra=extra)


def sc_r28_stockn_live():
  """2.8 round 3: the stock-counter latch and the release boundary with the self-check LIVE (sc_r27_stockn holds the
  wheel against a 40-deg target, so the self-check rightly trips at 1 s, before the boundary; this golden is the one
  the cave's release test is checked on). Wheel and target both at 0, so the tracking error is 0; stock's counter
  forced as in sc_r27_stockn: latch on tick 400, |T| 383 / 384 / 383 around law_toff 384, released on tick 508."""
  def drv(t):
    return 383 if 430 <= t < 454 else 384 if 454 <= t < 484 else 383 if 484 <= t < 700 else 500 if 400 <= t < 430 else 0
  def extra(t):
    return {"stk_ovr": 133 if 300 <= t < 400 else 134 if t == 400 else 0}
  return _r27_stuck(900, drv, lambda t: 0, 120, R9A, extra=extra)


def sc_r27_disengage():
  """2.7 round 4 (review 2 finding 6): H's persistence counter does not survive a disengage. Wheel held, demand at the
  limit; a 40-count hand against it from tick 400, STANDBY frames from 408 (steering ends at 410 with h_ctr 10, below h_n), DRIVE again from 500, the
  hand back from 480, so it is there on the first steering tick: H must again wait more than 12 ticks."""
  ref, feed, rp, out = make_ref(cal_overrides=R9A), Feed(), Ramp(3), []
  for t in range(900):
    inp = A.default_inputs()
    inp.update({"speed_raw": 120, "drv_raw": 1024 if 400 <= t < 412 or t >= 480 else 0, "motor_w": _noise(t)})
    fr = rp.to(C.MODE_DRIVE, 400) if t >= 40 and (t < 408 or t >= 500) else rp.to(C.MODE_STANDBY, 0)
    inp["frame"] = fr(feed.next_ctr()) if feed.due(t) else None
    ref.tick(inp)
    out.append(inp)
  return out


def sc_r27_helping(cal=R9A):
  """2.7: a helping hand in a turn the EPS cannot make alone. The wheel is held at 0 (open loop) with the target at
  +40 deg at 66 km/h, so the output sits at the limit, op-positive; the hand adds 10 to 47 counts the SAME way for
  4 s: no latch at any level, the gain stays full (the 2.6.4 ramp cut the output to 0 above 25 counts either way).
  Then 31 counts AGAINST the output for 0.4 s (latches with the quick latch of R9A_LATCH; with r9a H cuts the gain to
  0.42 and the 0.75 s latch does not fire). Then the mirror."""
  def drv(t):
    s = -1 if t < 2600 else 1
    x = (t - 400) % 2600
    if t < 400:
      return 0
    if x < 1000:
      return s * (256, 512, 768, 896, 1203)[x // 200]
    if 1200 <= x < 1300:
      return -s * 794
    return 0
  return _r27_stuck(5600, drv, lambda t: 400 if t < 2600 else -400, 132, cal)


def sc_r27_backstop(cal=R9A):
  """2.7, closed loop: the target at +20 deg, pushes of 31, 35 and 45 counts against it for 1 s each."""
  def drv(t):
    if t < 300:
      return 0
    k, x = (t - 300) // 500, (t - 300) % 500
    return 0 if x >= 250 else (794, 896, 1152)[k % 3] * min(x, 30) // 30
  return _r27(300 + 6 * 500, drv, tgt=lambda t: 200, cal=cal)


HANDOVER_LEVELS = (717, 794, 870, 1024, 1536)      # 28, 31, 34, 40, 60 counts


def handover_drv(t):
  """The held opposing hand of sc_r27_handover: 5 s at each level with 1 s between (30-tick ramp in), then six pushes
  of 34 counts, 0.4 s on and 0.6 s off (the leaky counter must not carry over)."""
  if t < 300:
    return 0
  k, x = (t - 300) // 1500, (t - 300) % 1500
  if k < 5:
    return HANDOVER_LEVELS[k] * min(x, 30) // 30 if x < 1250 else 0
  x = (t - 300 - 7500) % 250
  return 870 if x < 100 else 0


def sc_r27_handover(speed_raw, cal=R9A):
  """2.7 bounded hand-over: the wheel held at 0 (open loop), the target at +40 deg (or the clamp), so the demand is at
  the limit, op-positive, and a hand holds AGAINST it (T > 0) at 28, 31, 34, 40 and 60 counts for 5 s each. 28: H
  scales the output, below stock's level; 31 and 34: H scales it and the latch hands over (stock's count at 134, or 188 counted ticks); 40
  and 60: H takes the gain to 0 at once, the slot reaches 0 at the normal slew and stays there (nothing delivered,
  nothing counted, nothing latched). Stock's 375-tick count is never reached."""
  return _r27_stuck(300 + 5 * 1500 + 6 * 250, handover_drv, lambda t: 400, speed_raw, cal)


def _wob_sq(lo, hi, n_hi, n_lo):
  return lambda x: int((hi if x % (n_hi + n_lo) < n_hi else lo) * 25.6)


def _wob_sine(mean, amp, hz):
  import math
  return lambda x: int((mean + amp * math.sin(2 * math.pi * hz * x * 0.004)) * 25.6)


def _wob_gauss(mean, sd, seed):
  import random
  rnd = random.Random(seed)
  vals = [int((mean + rnd.gauss(0, sd)) * 25.6) for _ in range(500)]
  return lambda x: vals[x // 3]


# Hands that keep STOCK's exit counting (its low-passed |T| stays above 30 counts) while the cave's own raw leaky
# counter does not reach its count [independent review 2, finding 1: q2_adv.py, q2_more.py]. Counts, x = tick of the hold.
WOBBLES = (
  ("29/33 square 80+80 ms", _wob_sq(29, 33, 20, 20)), ("28/34 square 80+80 ms", _wob_sq(28, 34, 20, 20)),
  ("29.5/32.5 square 12+12 ms", _wob_sq(29.5, 32.5, 3, 3)), ("31+-3 sine 5 Hz", _wob_sine(31, 3, 5)),
  ("34+-10 sine 12 Hz", _wob_sine(34, 10, 12)), ("45/20 pulses 40+40 ms", _wob_sq(20, 45, 10, 10)),
  ("60/22 pulses 48+48 ms", _wob_sq(22, 60, 12, 12)), ("80/10 pulses 48+48 ms", _wob_sq(10, 80, 12, 12)),
  ("127/0 pulses 48+96 ms", _wob_sq(0, 127, 12, 24)), ("40 with a one-tick dip to 23 every 52 ms", _wob_sq(23, 40, 12, 1)),
  ("+-40 alternating sides every 1.2 s", lambda x: 1024 * (1 if (x // 300) % 2 == 0 else -1)),
  ("gauss mean 31 sd 3, 12 ms samples", _wob_gauss(31, 3, 1)), ("33 for 0.6 s / 14 for 104 ms", _wob_sq(14, 33, 150, 26)),
)
WOB_ON, WOB_PERIOD = 1250, 1600


def wobble_drv(t):
  if t < 300:
    return 0
  k, x = (t - 300) // WOB_PERIOD, (t - 300) % WOB_PERIOD
  return WOBBLES[k][1](x) if x < WOB_ON else 0


def sc_r27_wobble(speed_raw):
  """2.7 round 4: the wheel held, the demand at the limit op-positive, and a wobbling or pulsed hand against it: each
  pattern of WOBBLES for 5 s with 1.4 s between. The harness runs stock's own exit model (AngleRef.stock_override_model)
  and the cave reads its counter: it latches at law_stock_n at the latest, stock's count never reaches 375."""
  return _r27_stuck(300 + len(WOBBLES) * WOB_PERIOD, wobble_drv, lambda t: 400, speed_raw, R9A)


PINNED_LEVELS = (512, -512, 794, -794, 1024, -1024, 32767, -32767)    # 20, 31, 40 counts and full scale, both signs


def sc_r27_pinned(speed_raw):
  """2.7 stuck torque sensor, nobody holding (the word does not act on the column). Per level: 150 ticks at 0, then
  the word pinned for 550 ticks while the target goes 0 -> +10 deg -> -10 deg, so the demand takes both signs against
  the phantom hand."""
  def drv(t):
    k, x = (t - 100) // 700, (t - 100) % 700
    return 0 if t < 100 or x < 150 else PINNED_LEVELS[k % 8]
  def tgt(t):
    x = (t - 100) % 700
    return 0 if t < 100 or x < 250 else 100 if x < 450 else -100
  return _r27(100 + 8 * 700, drv, tgt=tgt, speed=lambda t: speed_raw, plant=PlantNoHand(0))


def sc_r27_release():
  """2.7 release after H: closed loop at 70 km/h, the target at +20 deg, a hand at 40 counts against the demand for
  2 s (H holds the gain at 0, the integrator frozen), then off at once; then the mirror image."""
  def drv(t):
    x = (t - 400) % 1200
    s = 1 if t < 1600 else -1
    return s * 1024 if t >= 400 and x < 500 else 0
  return _r27(400 + 2 * 1200, drv, tgt=lambda t: 200 if t < 1600 else -200)


def sc_r27_sensor():
  """2.7: a torque word stuck at 14, 20, 27 and 40 counts through the engage and for 2 s each (both signs), acting on
  the toy column as a hand would, then noise of +-12 counts every tick around 0 and around 15 counts."""
  def drv(t):
    k = t // 500
    if k < 8:
      return (358, -358, 512, -512, 691, -691, 1024, -1024)[k]
    n = ((t * 0x9E3779B1 >> 9) % 615) - 307
    return n if k < 10 else 384 + n
  return _r27(6000, drv, tgt=lambda t: 0 if t < 4000 else 100)


def sc_r27_parking():
  """2.7: 0 to 20 km/h: pushes of 14, 20, 26 and 31 counts each way while the speed word walks 0 -> 40 -> 0 and the
  target walks +-60 deg."""
  lv = [358, -512, 666, -794]
  return _r27(4800, lambda t: _pulses(t, 300, lv), tgt=lambda t: (600, -600, 0)[(t // 800) % 3],
              speed=lambda t: min(40, t // 30) if t < 2400 else max(0, 40 - (t - 2400) // 30))


def sc_r27_engage(cal=R9A):
  """2.7 engage blend: the wheel held at 0 (open loop) and the target already 12 deg away when DRIVE starts, at 20,
  70 and 120 km/h (STANDBY between). The reference leaves the wheel at eng_q8(v) and meets the target; with the table
  0 (R9A_NOBLEND) the shaper closes the gap at its own rate, as 2.6.4 did."""
  ref, feed, rp, out = make_ref(cal_overrides=cal), Feed(), Ramp(3), []
  for t in range(3 * 1500):
    x = t % 1500
    inp = A.default_inputs()
    inp.update({"speed_raw": (40, 140, 240)[t // 1500], "motor_w": _noise(t)})
    fr = rp.to(C.MODE_STANDBY, 120) if x < 300 else rp.to(C.MODE_DRIVE, 120)
    inp["frame"] = fr(feed.next_ctr()) if feed.due(t) else None
    ref.tick(inp)
    out.append(inp)
  return out


R9A_NOBLEND = [R9A, {"eng_q8": [0] * C.N_SPD}]
R9A_BLEND = [R9A, {"eng_q8": CS.eng_table(CS.R9A_ENG_DEG_PER_S)}] if C.REV27_LAW else R9A


def sc_r27_engage_clamp():
  """2.7 clamp edge of the engage blend: 120 km/h, the wheel held at 10 deg, the target 15 deg the other side at the
  engage (a 25 deg gap, decaying at 2.3 deg/s), then the target walks to 15 deg on the wheel's side: target + blend
  passes the clamp row and is saturated to it while the reference is still moving."""
  return _r27_stuck(1500, lambda t: 0, lambda t: 150 if t < 140 else -150, 240, R9A_BLEND, wheel=160, standby=150)


def sc_r27_h(cal=R9A):
  """2.7 H: the wheel held at 0 (open loop), the target at +40 deg at 66 km/h so the demand sits at the limit,
  op-positive. The hand pushes AGAINST it (T > 0) at 10, 24, 30, 33, 37 and 44 counts for 0.6 s each with 0.6 s
  between: gain 1, 1, then about 0.5, 0.25, 0 and 0 at once, back over 0.2 s after each. Then 40 counts WITH the
  demand: gain stays 1. Then the mirror image."""
  lv = (256, 614, 768, 845, 947, 1126)       # 10, 24, 30, 33, 37, 44 counts
  def drv(t):
    s = 1 if t < 2800 else -1
    x = (t - 300) % 2800
    if t < 300:
      return 0
    k, ph = x // 300, x % 300
    if k < 6:
      return s * lv[k] if ph < 150 else 0
    if k == 6:
      return -s * 1024 if ph < 150 else 0
    return 0
  return _r27_stuck(5900, drv, lambda t: 400 if t < 2800 else -400, 132, cal)


SPIKE_TICKS = (1, 2, 3, 6)          # 4, 8, 12, 24 ms


def spikes_drv(t):
  """Hands-off inertia spikes of 30 counts (768 units): one every 80 ticks from tick 400, lengths 1, 2, 3, 6 ticks,
  first all with T > 0 (against an op-positive demand), then all with T < 0."""
  if t < 400:
    return 0
  k, x = (t - 400) // 80, (t - 400) % 80
  return (768 if (k // 4) % 2 == 0 else -768) if x < SPIKE_TICKS[k % 4] else 0


def sc_r27_spikes(cal=R9A):
  """2.7 H persistence: 20 km/h, the target at +40 deg, the wheel SWEPT (open loop) between -40 and -16 deg at about
  300 deg/s both ways (19 sixteenths of a degree per tick, the motor speed word to match), so the demand stays
  op-positive, with the torque spikes of spikes_drv on top. No spike may cost any gain (gh stays full)."""
  ref, feed, rp, out = make_ref(cal_overrides=cal), Feed(), Ramp(3), []
  th = 640                                      # motor sign: +640 sixteenths = op -40 deg
  for t in range(400 + 16 * 80 + 100):
    x = (t // 20) % 2 if t >= 300 else None     # 20 ticks one way, 20 back
    step = 0 if x is None else (-19 if x == 0 else 19)
    th += step
    inp = A.default_inputs()
    inp.update({"speed_raw": 40, "drv_raw": spikes_drv(t), "m_rel": th, "m_abs": th, "sas16": -th,
                "motor_w": int(round(step * 250 / 16 / 0.1245)) + _noise(t)})
    fr = rp.to(C.MODE_STANDBY, -400) if t < 40 else rp.to(C.MODE_DRIVE, 400)
    inp["frame"] = fr(feed.next_ctr()) if feed.due(t) else None
    ref.tick(inp)
    out.append(inp)
  return out


def r27_refuse_patches():
  """Sealed edits of cal_target_r9a that the cave itself must refuse (bounded hand-over): no latch, a latch count
  out of range, a level above stock's, and (round 4, cross rule hand_over at the FULL output, whatever H is) either
  law_stock_n one above 134 (135 + 216 ticks of release is past HAND_OVER_TICKS with every single word in range and
  release_bound holding) or a release ramp one unit slower (134 + 247); h_dmin above 64 (H switched off on paper: review 2 finding 2)."""
  own = {} if C.REV27_LAYOUT else {   # 2.8 round 3 (owner 2026-12-10): the own counter's words left the block
    "r27_refuse_nolatch": {"law_latch_n": [[0, 0]]}, "r27_refuse_latch189": {"law_latch_n": [[0, 189]]},
    "r27_refuse_hi769": {"law_hi": [[0, 769]]}}
  return {**own, "r27_refuse_handover": {"rl_release_d": [[0, 7]]},
          "r27_refuse_stockn": {"law_stock_n": [[0, 135]]}, "r27_refuse_stockn0": {"law_stock_n": [[0, 0]]},
          "r27_refuse_hdmin": {"h_dmin": [[0, 65]]}}


def sc_r27_refuse(name):
  rp = Ramp(4)

  def plan(t, feed):
    if t < 30:
      return {"speed_raw": 80, "frame": lambda ctr: A.angle_frame(ctr, C.MODE_STANDBY, 0)}
    return {"speed_raw": 80, "frame": rp.to(C.MODE_DRIVE, 300)}
  return run_stock(150, plan, ["@sealed", R9A, r27_refuse_patches()[name]])


if C.REV27_LAW:
  SCENARIOS.update({
    "r27_engage": ((lambda: sc_r27_engage(R9A_BLEND)), None, R9A_BLEND), "r27_h": (sc_r27_h, None, R9A),
    "r27_h_off": ((lambda: sc_r27_h(R9A_NOH)), None, R9A_NOH),
    "r27_backstop": (sc_r27_backstop, None, R9A), "r27_engage_noblend": ((lambda: sc_r27_engage(R9A_NOBLEND)), None, R9A_NOBLEND),
    "r27_engage_clamp": (sc_r27_engage_clamp, None, R9A_BLEND),
    "r27_push": (sc_r27_push, None, R9A), "r27_latch": (sc_r27_latch, None, R9A_LATCH),
    "r27_helping_latch": ((lambda: sc_r27_helping(R9A_LATCH)), None, R9A_LATCH),
    "r27_helping": (sc_r27_helping, None, R9A),
    "r27_sensor": (sc_r27_sensor, None, R9A), "r27_parking": (sc_r27_parking, None, R9A),
    "r27_release": (sc_r27_release, None, R9A), "r27_spikes": (sc_r27_spikes, None, R9A),
    "r27_handover_20": ((lambda: sc_r27_handover(40)), None, R9A), "r27_handover_60": ((lambda: sc_r27_handover(120)), None, R9A),
    "r27_handover_110": ((lambda: sc_r27_handover(220)), None, R9A),
    "r27_handover_noh": ((lambda: sc_r27_handover(120, R9A_NOH)), None, R9A_NOH),
    "r27_stockn": (sc_r27_stockn, None, R9A), "r28_stockn_live": (sc_r28_stockn_live, None, R9A), "r27_disengage": (sc_r27_disengage, None, R9A),
    "r27_wobble_20": ((lambda: sc_r27_wobble(40)), None, R9A), "r27_wobble_60": ((lambda: sc_r27_wobble(120)), None, R9A),
    "r27_wobble_110": ((lambda: sc_r27_wobble(220)), None, R9A),
    "r27_pinned_20": ((lambda: sc_r27_pinned(40)), None, R9A), "r27_pinned_60": ((lambda: sc_r27_pinned(120)), None, R9A),
    "r27_pinned_110": ((lambda: sc_r27_pinned(220)), None, R9A),
  })
  SCENARIOS.update({n: ((lambda n=n: sc_r27_refuse(n)), None, ["@sealed", R9A, p]) for n, p in r27_refuse_patches().items()})


# ---- revision 2.8: the tracking self-check (TRACK_FAULT), the assisting hand, the engage reference gate ----
R9B = "cal_target_r9b"


class PlantWrong(PlantCarSign):
  """The output reaches the column with the wrong sign (a wrong-way actuator, which the EPS cannot see)."""

  def step(self, slot, drv_raw=0):
    return super().step(-slot, drv_raw)


def sc_r28_track_open(speed, wheel=0, drv=lambda t: 0, tgt=lambda t: 200, n=1400):
  """2.8 self-check, open loop: the wheel does not answer (held at `wheel`, motor sign 1/16 deg), the target walks to
  `tgt`. Dead output at 60 km/h: TRACK_FAULT after tc_n counted ticks, latched (reason 15), the slot ramped out."""
  return _r27_stuck(n, drv, tgt, speed, R9B, wheel=wheel)


def sc_r28_track_wrongway():
  """2.8 self-check, wrong-way output: the wheel held at 0, the target at +20 deg for 2 s (the integrator and the
  output wind up op-positive; the wheel is held at +18 deg, inside the band), then the target walks to -6 deg: the output still points op-positive while the error is
  op-negative, outside the band (the wrong-way branch counts tc_kw a tick), until the trip."""
  return _r27_stuck(1800, lambda t: 0, lambda t: 200 if t < 600 else -60, 120, R9B, wheel=-288)


def sc_r28_track_closed():
  """2.8 self-check, closed loop on the toy column with the output inverted at the column (PlantWrong): the wheel runs
  away from a 10 deg target at 60 km/h; TRACK_FAULT ends it."""
  return _r27(1200, lambda t: 0, tgt=lambda t: 100, speed=lambda t: 120, cal=R9B, plant=PlantWrong(0), live=True)


def sc_r28_trip_cycle(n=7500, pokes=None):
  """2.8 round 4 (review finding 1): a fault that does not clear. The wheel is held at 0 (the output never reaches it)
  while the target walks to +20 deg at 60 km/h. openpilot's side treats TRACK_FAULT as a temporary steer fault: on
  the fault it sends STANDBY for 25 ticks (0.1 s), then DRIVE again, for 30 s. Before the trip counter this cycled
  a trip every ~1.1 s (14 in 30 s on the review's stand-in); now the second trip of the power cycle holds the fault
  (reason 15, never ARMED) until the boot RAM march clears the kept pair (round 5)."""
  ref, feed, rp, out = make_ref(cal_overrides=R9B), Feed(), Ramp(3), []
  sb = 0
  for t in range(n):
    inp = A.default_inputs()
    inp.update({"speed_raw": 120, "motor_w": _noise(t)})
    if pokes and t in pokes:
      inp["poke"] = pokes[t]
    if ref.st("fault") and sb == 0:
      sb = 25
    stand = t < 40 or sb > 0
    sb = max(sb - 1, 0)
    fr = rp.to(C.MODE_STANDBY, 0) if stand else rp.to(C.MODE_DRIVE, 200)
    inp["frame"] = fr(feed.next_ctr()) if feed.due(t) else None
    ref.tick(inp)
    out.append(inp)
  return out


def sc_r28r5_trips_kept():
  """2.8 round 5 (review finding 2): sc_r28_trip_cycle (two trips, the fault held) with three single upsets after the
  second trip. t 3000: tc_trips 2 -> 0 (inside its range, the state check passes; the kept pair still says 2). t 4000:
  tcf 0 -> 4 (out of range): STATE_FAULT and a magic re-init, tc_trips 0, the kept pair untouched. t 5500: the kept
  pair broken (tk 2 -> 0, tk_cmp still 0xFD): counts as TC_TRIPS_MAX. openpilot answers each fault with STANDBY then
  DRIVE; the EPS never arms or steers again."""
  return sc_r28_trip_cycle(7500, {3000: [["tc_trips", 2]], 4000: [["tcf", 4]], 5500: [["tk", 2]]})


def sc_r28_drift(n=2800):
  """2.8 round 4 (review finding 6): a slow drift between the reference and the SAS. The toy column steering straight
  at 60 km/h, hands off, the reference latched in STANDBY with the SAS agreeing; from tick 400 the SAS walks away by
  1/16 deg every 16 ticks to 4 deg (64) and stays there. The rate-scaled monitor (mm_tol16 96 = 6 deg) never fires;
  the quiet drift count does once |theta - SAS| has been over 3 deg (latch_tol16 24 + DR_ADD16 24) for 250 quiet
  ticks: ANGLE_MISMATCH, the reference dropped. It cannot re-latch while the SAS disagrees (STANDBY from 1700, DRIVE
  again from 1800: ANGLE_INVALID, never steering). From 2200 the SAS agrees again: the reference re-latches with the
  drift count back at 0 and the run starts and goes on to the end."""
  rp = Ramp(3)
  ref = make_ref(cal_overrides=R9B)
  plant, feed, th, w, out = PlantCarSign(0), Feed(), 0, 0, []
  for t in range(n):
    off = 0 if t < 400 or t >= 2200 else min((t - 400) // 16, 64)
    inp = A.default_inputs()
    inp.update({"m_rel": th, "m_abs": th, "sas16": -th + off, "motor_w": w + _noise(t), "speed_raw": 120})
    fr = rp.to(C.MODE_STANDBY, 0) if t < 40 or 1700 <= t < 1800 else rp.to(C.MODE_DRIVE, 0)
    inp["frame"] = fr(feed.next_ctr()) if feed.due(t) else None
    o = ref.tick(inp)
    out.append(inp)
    th, w = plant.step(o["slot_consumed"], 0)
  return out


def sc_r28_hand_closed(drv, tgt):
  """2.8 round 4 (review finding 3): a real held wheel. The toy column (closed loop, the output reaches the wheel) at
  60 km/h, a steady hand of drv (0xFFF8500C units, motor sign) against a target tgt (0.1 deg) from tick 100: the
  wheel settles where the hand and the output balance. Never trips."""
  return _r27(1400, lambda t: drv if t >= 100 else 0, tgt=lambda t: tgt, speed=lambda t: 120, cal=R9B, live=True)


def sc_r28_assist(speed, short):
  """2.8 assisting hand, open loop. The target walks to +20 deg (op-positive, left: direction of travel +) and holds.
  The wheel is held at, in turn: `short` (1/16 deg, motor sign: short of the plan), +25 deg (past it, inside ast_a),
  then the target back to 0 (straight) with the wheel on the target and a 40-count nudge each way (no ASSIST on a
  straight), then the target at +20 deg again with the wheel at +20 + 60 deg (past ast_a at any speed but
  standstill). The first, second and last with a hand of 40 counts helping (drv -1024: op-positive) for 1.2 s, then
  40 counts against (drv +1024) for 0.6 s."""
  ref, feed, rp, out = make_ref(cal_overrides=R9B), Feed(), Ramp(3), []
  wheels = (short, -400, None, -1280)
  for t in range(300 + 4 * 600):
    k, x = (t - 300) // 600, (t - 300) % 600
    wh = short if t < 300 else wheels[k] if wheels[k] is not None else -(rp.cur * 16 // 10)
    if t < 300:
      d = 0
    elif k != 2:
      d = -1024 if 100 <= x < 400 else 1024 if 420 <= x < 570 else 0
    else:
      d = -1024 if 100 <= x < 250 else 1024 if 350 <= x < 500 else 0
    inp = A.default_inputs()
    inp.update({"speed_raw": speed, "drv_raw": d, "motor_w": _noise(t), "m_rel": wh, "m_abs": wh, "sas16": -wh})
    fr = rp.to(C.MODE_STANDBY, 0) if t < 40 else rp.to(C.MODE_DRIVE, 0 if k == 2 and t >= 300 else 200)
    inp["frame"] = fr(feed.next_ctr()) if feed.due(t) else None
    ref.tick(inp)
    out.append(inp)
  return out


def sc_r28_ref_gate(hi=48, lo=16):
  """2.8 engage reference gate: the toy column, the reference latched in STANDBY with the SAS agreeing; then the SAS
  reads 3 deg off (48 sixteenths: above latch_tol16, below the mismatch monitor's mm_tol16) while DRIVE is asked:
  ANGLE_INVALID, no steering, every tick; the SAS back within 1 deg (16): the run starts. While steering the SAS goes
  3 deg off again: the run goes on (the gate is for the start only; the monitor's tolerance binds while steering).
  Then STANDBY and DRIVE again with the SAS still off: refused."""
  rp = Ramp(3)

  def f(t, feed):
    off = hi if 300 <= t < 600 or t >= 900 else lo if 600 <= t < 750 else 0
    o = {"speed_raw": 120, "sas_off": off}
    o["frame"] = rp.to(C.MODE_STANDBY, 0) if t < 350 or 1100 <= t < 1200 else rp.to(C.MODE_DRIVE, 50)
    return o
  ref = make_ref(cal_overrides=R9B)
  plant, feed, th, w, out = PlantCarSign(0), Feed(), 0, 0, []
  for t in range(1500):
    ov = f(t, feed)
    inp = A.default_inputs()
    inp.update({"m_rel": th, "m_abs": th, "sas16": -th + ov["sas_off"], "motor_w": w + _noise(t), "speed_raw": ov["speed_raw"]})
    inp["frame"] = ov["frame"](feed.next_ctr()) if feed.due(t) else None
    o = ref.tick(inp)
    out.append(inp)
    th, w = plant.step(o["slot_consumed"], 0)
  return out


def sc_r28r5_gate_edge():
  """2.8 round 5 (review finding 1): sc_r28_ref_gate at the gate's own tolerance GATE_TOL16 (36 sixteenths, 2.25 deg):
  the SAS 37 off THETA refuses the start (ANGLE_INVALID); 36 off, 12 above latch_tol16 24 (refused before round 5),
  starts the run; 37 off while steering goes on; after STANDBY 37 off is refused again. 37 stays under the drift
  threshold (latch_tol16 + DR_ADD16 = 48), so nothing else acts."""
  return sc_r28_ref_gate(C.GATE_TOL16 + 1, C.GATE_TOL16)


def sc_r28_helping_hand():
  """2.8 round 3: the drive-3 replay "helping hand 80-83" (study/s5_replay.py, v41_nom plant, r9b, as captured by the
  closed-loop study run): a 35-39-count hand leads the wheel up to 9 deg past the reference in a turn while the
  reference feed-forward holds the turn, so the output pushes away from r by less than the feed-forward. Open-loop
  replay of the captured inputs (tests/data, inputs that differ from default_inputs plus the frame). Never trips.
  The captured inputs come from a drive log and are not in the public repository: without tests/data and the golden
  the scenario is not registered and its tests skip (HELPING_HAND_DATA)."""
  import gzip, json
  rows = json.load(gzip.open(HELPING_HAND_DATA, "rt"))
  out = []
  for r in rows:
    i = A.default_inputs()
    i.update({k: (bytes.fromhex(v) if k == "frame" and isinstance(v, str) else v) for k, v in r.items()})
    out.append(i)
  return out


def sc_r28_backstop_ff0(cal=None):
  """2.8 round 3: sc_r27_backstop live (self-check on) with the feed-forward tables zero. The toy column has no
  aligning torque, so a car's KS x r (r9b) drives it 11 deg past a 20-deg target with no hand on the wheel (a real
  static tracking error, counted, and on r9b it trips before push 0 ends); with the feed-forward that fits this plant
  (none) the loop tracks and the three pushes (31, 35, 45 counts) never trip."""
  ff0 = {"ks_q16": [0] * C.N_SPD, "kf_d": [0] * C.N_SPD, "kv_q16": [0] * C.N_SPD}

  def drv(t):
    if t < 300:
      return 0
    k, x = (t - 300) // 500, (t - 300) % 500
    return 0 if x >= 250 else (794, 896, 1152)[k % 3] * min(x, 30) // 30
  return _r27(300 + 6 * 500, drv, tgt=lambda t: 200, cal=[cal or R9B, ff0], live=True)


# drive-log replay (private): registered only when its inputs and golden are present
HELPING_HAND_DATA = os.path.join(os.path.dirname(os.path.abspath(__file__)), "data", "r28_helping_hand_80_83.json.gz")
HAVE_HELPING_HAND = (os.path.isfile(HELPING_HAND_DATA) and
                     os.path.isfile(os.path.join(os.path.dirname(HELPING_HAND_DATA), "..", "golden", "rev27",
                                                 "ticks_r28_helping_hand.json")))
if C.REV27_LAW and HAVE_HELPING_HAND:
  SCENARIOS["r28_helping_hand"] = (sc_r28_helping_hand, None, R9B)
if C.REV27_LAW:
  SCENARIOS.update({
    "r28_backstop_ff0": (sc_r28_backstop_ff0, None, [R9B, {"ks_q16": [0] * C.N_SPD, "kf_d": [0] * C.N_SPD, "kv_q16": [0] * C.N_SPD}]),
    "r28_track_dead_60": ((lambda: sc_r28_track_open(120)), None, R9B),
    "r28_track_dead_5": ((lambda: sc_r28_track_open(10)), None, R9B),
    "r28_track_stall_60": ((lambda: sc_r28_track_open(120, wheel=-320, tgt=lambda t: 400)), None, R9B),
    # a 15.6-count hand holding the wheel short: 5 deg short at 60 km/h is inside twice the band (excused); 20 deg is not
    "r28_track_held_60": ((lambda: sc_r28_track_open(120, drv=lambda t: 400 if t >= 100 else 0, tgt=lambda t: 50)), None, R9B),
    "r28_trip_cycle": (sc_r28_trip_cycle, None, R9B),
    "r28_drift": (sc_r28_drift, None, R9B),
    "r28_hand_closed_16": ((lambda: sc_r28_hand_closed(400, 50)), None, R9B),
    "r28_hand_closed_25": ((lambda: sc_r28_hand_closed(640, 200)), None, R9B),
    "r28_hand_closed_35": ((lambda: sc_r28_hand_closed(-896, 200)), None, R9B),
    # 2.8 round 4 (owner, review finding 4): a driver's counter-push of 22 counts against a 20 deg plan on the toy
    # column at 60 km/h, the hand holding the wheel short (trips without the driver hold)
    "r28_counter_push_22": ((lambda: sc_r28_hand_closed(-563, 200)), None, R9B),
    # a pinned 11-count reading (below the driver hold) on a rigid wheel: the scaled drain does not explain it, trips
    "r28_track_held11_60": ((lambda: sc_r28_track_open(120, drv=lambda t: 282 if t >= 100 else 0, tgt=lambda t: 50)), None, R9B),
    "r28_track_held_far_60": ((lambda: sc_r28_track_open(120, drv=lambda t: 400 if t >= 100 else 0)), None, R9B),
    "r28_track_wrongway": (sc_r28_track_wrongway, None, R9B),
    "r28_track_closed": (sc_r28_track_closed, None, R9B),
    "r28_assist_30": ((lambda: sc_r28_assist(60, -160)), None, R9B), "r28_assist_60": ((lambda: sc_r28_assist(120, -240)), None, R9B),
    "r28_ref_gate": (sc_r28_ref_gate, None, R9B),
    # round 5 (review finding 1): the gate's own tolerance GATE_TOL16 36 (2.25 deg): 37 refused, 36 starts
    "r28_r5_gate_edge": (sc_r28r5_gate_edge, None, R9B),
    "r28_r5_trips_kept": (sc_r28r5_trips_kept, None, R9B),
  })


def sc_r28_refuse(tc_n):
  """2.8 (lead 2026-12-10): a sealed r9b block with tc_n outside 1..TC_N_MAX (0: no self-check, r9a-style; 251: slower
  than the acceptance table): the cave's own range check refuses it, CAL_INVALID, never steers."""
  rp = Ramp(4)

  def plan(t, feed):
    if t < 30:
      return {"speed_raw": 80, "frame": lambda ctr: A.angle_frame(ctr, C.MODE_STANDBY, 0)}
    return {"speed_raw": 80, "frame": rp.to(C.MODE_DRIVE, 300)}
  return run_stock(150, plan, ["@sealed", R9B, {"tc_n": [[0, tc_n]]}])


if C.REV27_LAW:
  SCENARIOS.update({f"r28_refuse_tc{n}": ((lambda n=n: sc_r28_refuse(n)), None, ["@sealed", R9B, {"tc_n": [[0, n]]}])
                    for n in (0, C.TC_N_MAX + 1, 1000)})


# ---- revision 2.9 (tester drives 2026-12-11) --------------------------------------------------------------------------
def sc_r29_assist_target(step=25):
  """2.9 assist judged on the target: 15 km/h, open loop. The target sits at +20 deg with the wheel on it, then swings
  to -20 deg by `step` (0.1 deg) a frame while a 40-count hand (drv +1024, op-negative) carries the wheel 4 deg behind
  the target on the way. The shaped reference lags the target, so for some ticks the target is already past -3 deg on
  the hand's side while the reference is still on the other: ASSIST from the target alone (the demand floored at 0
  against the hand, the slot falling at the release rate while it is still op-positive). Then the hand lets go."""
  rp = Ramp(step)
  ref, feed, out = make_ref(cal_overrides=R9B), Feed(), []
  for t in range(1600):
    inp = A.default_inputs()
    d = 1024 if 600 <= t < 1300 else 0
    wh = -(rp.cur * 16 // 10) - (64 if t >= 600 else 0)
    inp.update({"speed_raw": 30, "drv_raw": d, "motor_w": _noise(t), "m_rel": wh, "m_abs": wh, "sas16": -wh})
    fr = rp.to(C.MODE_STANDBY, 200) if t < 40 else rp.to(C.MODE_DRIVE, 200 if t < 600 else -200)
    inp["frame"] = fr(feed.next_ctr()) if feed.due(t) else None
    ref.tick(inp)
    out.append(inp)
  return out


R9B_NOH = [R9B, {"h_k_q16": 0}]     # 2.9 scenarios: H off, so the slot is still at the limit when the latch sets


def sc_r29_latch_assist(speed=60):
  """2.9 release on an assisting hand. Open loop, the wheel held at 0, H off (R9B_NOH), the target at +40 deg (output
  op-positive, at the limit). A 40-count hand against it (drv +1024) with stock's counter forced to law_stock_n at
  tick 400: latched, the slot on the release ramp, the reference keeps following the target. From tick 430 the target
  swings to -40 deg at 2.5 deg a frame and the same hand now pushes toward it (ASSIST, from the target first): while
  the slot is still op-positive (the hand and the slot strictly opposite, what stock's counter counts) it does not
  count toward the release; once the slot is 0 it does, and the latch releases law_release_n ticks later with the hand
  still on, and the output then helps it."""
  rp = Ramp(25)
  ref, feed, out = make_ref(cal_overrides=R9B_NOH), Feed(), []
  for t in range(1400):
    inp = A.default_inputs()
    inp.update({"speed_raw": speed, "drv_raw": 1024 if t >= 250 else 0, "motor_w": _noise(t), "m_rel": 0, "m_abs": 0, "sas16": 0})
    inp["stk_ovr"] = 120 if t == 400 else 0
    fr = rp.to(C.MODE_STANDBY, 0) if t < 40 else rp.to(C.MODE_DRIVE, -400 if t >= 430 else 400)
    inp["frame"] = fr(feed.next_ctr()) if feed.due(t) else None
    ref.tick(inp)
    out.append(inp)
  return out


def sc_r29_stall_55():
  """2.9 stall table: 55 km/h, the wheel held 6 deg out (motor sign -96), the target at +30 deg, no hand: the output
  sits at the limit pushing outward with |theta| above the 2.9 stall angle (4.0 deg here; 2.8's was 8.3): excused,
  the counter holds. Then the wheel at 3 deg (below it): counted, TRACK_FAULT."""
  def extra(t):
    w = -96 if t < 1500 else -48
    return {"m_rel": w, "m_abs": w, "sas16": -w}
  return _r27_stuck(2400, lambda t: 0, lambda t: 300, 110, R9B, wheel=-96, extra=extra)


if C.REV27_LAW:
  SCENARIOS.update({
    "r29_assist_target": (sc_r29_assist_target, None, R9B),
    "r29_latch_assist_30": ((lambda: sc_r29_latch_assist(60)), None, R9B_NOH),
    "r29_latch_assist_8": ((lambda: sc_r29_latch_assist(16)), None, R9B_NOH),
    "r29_stall_55": (sc_r29_stall_55, None, R9B),
  })


# ---- revision 3.1 (V5.1, 2026-12-14; ERRATA "Revision 3.1") ---------------------------------------------------------
R9C = "cal_target_r9c"


def _r31_open(n, speed, cal, tgt, off, step=25, mw=lambda t: 0, pin=None):
  """Open loop for the 3.1 scenarios: tgt(t) the target (0.1 deg) walked at `step` a frame; the wheel is put on the
  shaped reference of the previous tick plus off(t) (A = 1/160 deg, op sign), or at pin(t) (1/16 deg, motor sign)
  where that is not None; mw(t) is added to the motor speed noise. The shaper does not depend on the law revision, so
  the recorded inputs are the same for 3.0 and 3.1."""
  ref, feed, rp, out = make_ref(cal_overrides=cal), Feed(), Ramp(step), []
  for t in range(n):
    inp = A.default_inputs()
    w = pin(t) if pin is not None and pin(t) is not None else -((A.rtz(ref.st("r_q8"), 8) + off(t)) // 10)
    inp.update({"speed_raw": speed, "motor_w": _noise(t) + mw(t), "m_rel": w, "m_abs": w, "sas16": -w})
    fr = rp.to(C.MODE_STANDBY, 0) if t < 40 else rp.to(C.MODE_DRIVE, tgt(t))
    inp["frame"] = fr(feed.next_ctr()) if feed.due(t) else None
    ref.tick(inp)
    out.append(inp)
  return out


def sc_r31_ff_dlim(speed=220, cal=R9B):
  """3.1 feed-forward clamp to dlim. Open loop, the wheel on the shaped reference, 1 deg past it from tick 300 to 600
  and from 1100 to 1400; the target +30 deg, then -30 deg, then 0. r9b at 110 km/h: KS x r reaches 3155, F and A are
  2208 and the stock limit is 862, so the feed-forward is cut to +-862 on every tick with |r| above 8 deg (3.0: +-2208,
  D saturated by it whatever the feedback asked)."""
  def off(t):
    return 160 if 300 <= t < 600 else -160 if 1100 <= t < 1400 else 0
  return _r31_open(1900, speed, cal, lambda t: 300 if t < 700 else -300 if t < 1500 else 0, off, step=3)


def sc_r31_ff_dlim_kv():
  """3.1 clamp on the 3.1 calibration: r9c at 50 km/h (stock limit 862, F 862, kv 2400 of 6400), the target swung
  between +40 and -40 deg at 100 deg/s with the wheel on the reference: F + kv passes 862 while the reference moves
  outward and is cut to it."""
  return _r31_open(1900, 100, R9C, lambda t: (400, -400, 400, 0)[min(t // 450, 3)], lambda t: 0, step=10)


def sc_r31_wrong_push(n_past=190, past=560):
  """3.1 wrong-push rule: 60 km/h, the target at +20 deg with the wheel on the reference; from tick 500 the wheel is
  `past` (3.5 deg, outside the 3 deg band) beyond it for n_past ticks (a hand that helped has let go with the wheel
  past the plan), then on it again. For about 90 ticks the limiter takes the slot down (counted once in both
  revisions); then the output still holds the turn, outward from r by less than the feed-forward, the limiter idle:
  3.1 counts those ticks once (190 in all, no trip), 3.0 counted them TC_KW and tripped inside the window."""
  return _r31_open(1100, 120, R9C, lambda t: 200, lambda t: past if 500 <= t < 500 + n_past else 0, step=3)


def sc_r31_unwind():
  """3.1 unwind hold: 30 km/h, the wheel held at +40 deg against a target of +80 deg (the output at the limit, a
  stall the self-check excuses), then the target swings to -20 deg at 250 deg/s. The reference passes the wheel, the
  demand turns toward it, and the slew limiter brings the output round from the limit through zero: held on every
  one of those ticks (3.0 counted each and tripped before the output had crossed). From tick 940 the wheel follows
  at 47 deg/s and from 1260 it is on the reference."""
  def pin(t):
    return -640 if t < 940 else -640 + 3 * (t - 940) if t < 1260 else None
  return _r31_open(1700, 60, R9C, lambda t: 800 if t < 600 else -200, lambda t: 0, step=25,
                   mw=lambda t: 376 if 940 <= t < 1260 else 0, pin=pin)


FF0 = {"ks_q16": [0] * C.N_SPD, "kf_d": [0] * C.N_SPD, "kv_q16": [0] * C.N_SPD}


def sc_r31_wrong_way(drv=0, speed=120, past=560):
  """3.1 wrong-push rule, the other side: a push away from r that the feed-forward does not explain still counts
  TC_KW. 60 km/h on r9c with the feed-forward tables zero, the target at +20 deg, the wheel 3.5 deg past the reference
  from tick 500 (as r31_wrong_push), and at tick 520 the integrator word set to +800 output units (a state upset,
  inside i_max so the state check passes): the demand and, once the limiter has caught up, the output push away from
  r by about 350 units with no feed-forward behind them. Counted TC_KW; TRACK_FAULT. drv: a torque word from tick 500;
  r31_wrong_way_led is the same at 120 km/h with the wheel 2.5 deg past r (beyond ast_a there, so no ASSIST) and
  -300 = 11.7 counts, a hand leading the wheel past r: not an excuse for an output beyond the feed-forward."""
  ref, feed, rp, out = make_ref(cal_overrides=[R9C, FF0]), Feed(), Ramp(3), []
  for t in range(1100):
    inp = A.default_inputs()
    w = -((A.rtz(ref.st("r_q8"), 8) + (past if t >= 500 else 0)) // 10)
    inp.update({"speed_raw": speed, "motor_w": _noise(t), "m_rel": w, "m_abs": w, "sas16": -w,
                "drv_raw": drv if t >= 500 else 0})
    if t == 520:
      inp["poke"] = [["i_q16", (ref.st("i_q16") ^ (800 << 16)) & 0xFFFFFFFF]]
    fr = rp.to(C.MODE_STANDBY, 0) if t < 40 else rp.to(C.MODE_DRIVE, 200)
    inp["frame"] = fr(feed.next_ctr()) if feed.due(t) else None
    ref.tick(inp)
    out.append(inp)
  return out


def sc_r31_i_unwind():
  """3.1 integrator fast unwind: 60 km/h, the target at +5 deg, the wheel 1 deg short of the reference from tick 250
  (the integrator winds op-positive), then from tick 800 the wheel 2.5 deg past it (inside the 3 deg band, above
  I_FAST_E_A): the integrator opposes the error and comes down at I_FAST times its step, stops at exactly 0 for one
  tick, and goes on at the normal step on the error's side."""
  return _r31_open(1300, 120, R9C, lambda t: 50, lambda t: 400 if t >= 800 else -160 if t >= 250 else 0, step=3)


def sc_r31_i_zc():
  """3.1 zero-crossing clamp, 40 km/h, open loop, the wheel on the shaped reference plus an offset.
  1. The target at +10 deg, the wheel 1 deg short: the integrator winds op-positive past I_ZC. From tick 600 the
     target swings to -10 deg at 200 deg/s: the reference crosses zero above v_freeze, the integrator is cut to +100.
  2. At -10 deg the wheel 1 deg the other way: the integrator winds op-negative past -I_ZC. From tick 1450 the target
     walks to +10 deg at 10 deg/s: the crossing is slower than v_freeze, the integrator keeps its value.
  3. Wound op-positive again at +10 deg; from tick 3200 the target swings to -10 deg, and on the first tick with the
     reference below 2 deg the reference word is set to exactly 0 (a state upset): 0 is on neither side, so neither
     that update nor the next is a crossing and the integrator keeps its value."""
  ref, feed, rp, out = make_ref(cal_overrides=R9C), Feed(), Ramp(20), []
  poked = False
  for t in range(3700):
    inp = A.default_inputs()
    ra = A.rtz(ref.st("r_q8"), 8)
    off = -160 if 250 <= t < 600 or 2150 <= t < 3200 else 160 if 700 <= t < 1450 else 0
    w = -((ra + off) // 10)
    inp.update({"speed_raw": 80, "motor_w": _noise(t), "m_rel": w, "m_abs": w, "sas16": -w})
    if t > 3200 and not poked and 0 < ra < 320:
      inp["poke"] = [["r_q8", ref.st("r_q8") & 0xFFFFFFFF]]
      poked = True
    rp.step = 1 if 1450 <= t < 2150 else 20
    fr = rp.to(C.MODE_STANDBY, 0) if t < 40 else rp.to(C.MODE_DRIVE, 100 if t < 600 or 1450 <= t < 3200 else -100)
    inp["frame"] = fr(feed.next_ctr()) if feed.due(t) else None
    ref.tick(inp)
    out.append(inp)
  assert poked, "the upset tick was not reached"
  return out


def sc_r31_auth_flip(sign=1):
  """3.1, what is left of the 2.6.3 clamp to A(v). On every block the cave accepts A(v) >= dlim (cross rule
  auth_at_limit; interp_floor is never below the lower knot), so with the 3.1 clamp to dlim the clamp to A(v) binds
  only on a block that changed in flash after it was accepted. 20 km/h on r9c, the target walking to +-30 deg at
  30 deg/s with the wheel on the reference (F 900 and kv 450: |FF| 1350, inside dlim 1724); at tick 200, the reference still moving, auth_d at
  the 20 km/h knot flips from 2208 to 160 (inside its range 1..d_max, so the per-call range check passes): the
  feed-forward is cut to +-160 until the rolling sum finds the flip (CAL_INVALID for good)."""
  ref, feed, rp, out = make_ref(cal_overrides=R9C), Feed(), Ramp(3), []
  off = C.CAL_OFFSETS["auth_d"][0] + 4
  cur = C.serialise_cal(CS.load(R9C))[off:off + 4]
  new = (160).to_bytes(4, "big")
  for t in range(330):
    inp = A.default_inputs()
    w = -(A.rtz(ref.st("r_q8"), 8) // 10)
    inp.update({"speed_raw": 40, "motor_w": _noise(t), "m_rel": w, "m_abs": w, "sas16": -w})
    if t == 200:
      inp["cal_poke"] = [[off + i, cur[i] ^ new[i]] for i in range(4) if cur[i] != new[i]]
    fr = rp.to(C.MODE_STANDBY, 0) if t < 40 else rp.to(C.MODE_DRIVE, sign * 300)
    inp["frame"] = fr(feed.next_ctr()) if feed.due(t) else None
    ref.tick(inp)
    out.append(inp)
  return out


if C.REV27_LAW and getattr(C, "REV31", False):
  SCENARIOS.update({
    "r31_auth_flip": (sc_r31_auth_flip, None, R9C),
    "r31_auth_flip_neg": ((lambda: sc_r31_auth_flip(-1)), None, R9C),
    "r31_i_unwind": (sc_r31_i_unwind, None, R9C),
    "r31_i_zc": (sc_r31_i_zc, None, R9C),
    "r31_wrong_way": (sc_r31_wrong_way, None, [R9C, FF0]),
    "r31_wrong_way_led": ((lambda: sc_r31_wrong_way(-300, 240, 400)), None, [R9C, FF0]),
    "r31_ff_dlim": (sc_r31_ff_dlim, None, R9B),
    "r31_ff_dlim_kv": (sc_r31_ff_dlim_kv, None, R9C),
    "r31_wrong_push": (sc_r31_wrong_push, None, R9C),
    "r31_unwind": (sc_r31_unwind, None, R9C),
  })


# ---- revision 3.2 P1 (V5.2, 2026-12-17; ERRATA N6): the speed-gated THETA trim ---------------------------------------
def _set(ref, field, val):
  """A poke (xor) that sets the state word `field` to `val` on the next tick."""
  return [field, (ref.st(field) ^ val) & 0xFFFFFFFF]


def _p1_open(n, speed, sas_off, tgt=lambda t: 0, step=10, mw=lambda t: 0, drv=lambda t: 0, sas_bad=lambda t: 0,
             sets=None, mode=lambda t: "D"):
  """Open loop for the P1 scenarios on r9c: speed(t) the speed word, the SAS sas_off(t) (1/16 deg) away from the EPS's
  own angle (an offset the latch sees is absorbed by its mean), mw/drv/sas_bad added to the motor speed noise / the
  torque word / the SAS invalid flag, sets {t: [(field, value)]} state words set at tick t (upsets and shortcuts).
  The wheel sits where the law puts it: on the shaped reference minus the applied trim, through the latched reference
  word (theta_law on r: the closed loop on an ideal plant, to the wheel's 1/16 deg). mode(t): "D" DRIVE, "S" STANDBY,
  "T" stock torque frames (STANDBY before tick 40 whatever it says)."""
  ref, feed, rp, out = make_ref(cal_overrides=R9C), Feed(), Ramp(step), []
  for t in range(n):
    inp = A.default_inputs()
    ra = A.rtz(ref.st("r_q8"), 8) - A.rtz(ref.st("trim_app") * C.A_PER_M16, 8)
    m16 = ref.st("ref_m16")
    w = (m16 if abs(m16) < 4096 else 0) - (ra // 10)
    inp.update({"speed_raw": speed(t), "motor_w": _noise(t) + mw(t), "m_rel": w, "m_abs": w, "sas16": -w + sas_off(t),
                "drv_raw": drv(t), "sas_invalid": sas_bad(t)})
    if sets and t in sets:
      inp["poke"] = [_set(ref, k, v) for k, v in sets[t]]
    m = mode(t) if t >= 40 else "S"
    fr = (rp.to(C.MODE_DRIVE, tgt(t)) if m == "D" else rp.to(C.MODE_STANDBY, 0) if m == "S"
          else (lambda ctr: A.torque_frame(ctr, 0x800)))
    inp["frame"] = fr(feed.next_ctr()) if feed.due(t) else None
    ref.tick(inp)
    out.append(inp)
  return out


def sc_p1_learn():
  """100 km/h, target 0, the SAS 0.5 deg (8/16) from the EPS's angle from tick 200: the trim learns from 0 toward
  +0.5 deg, slew-limited first (0.05 deg/s), then with tau 10 s; LEARN on every tick (noise +-7 < TRIM_W)."""
  return _p1_open(5000, lambda t: 200, lambda t: 8 if t >= 200 else 0)


def sc_p1_gates():
  """100 km/h, SAS +0.5 deg from tick 200; one learning gate broken per window, the trim held in each: motor speed
  +24 (17..31 > TRIM_W) at 1000-1400, torque word 78 (> TRIM_T) at 1600-2000, SAS invalid at 2200-2600, speed 109
  (54.5 km/h) at 2800-3200, speed 110 (learns) at 3400-3800, a +20 deg target at 4000-4400 (the output past TRIM_SLOT
  while the reference moves and holds)."""
  def spd(t):
    return 109 if 2800 <= t < 3200 else 110 if 3400 <= t < 3800 else 200
  return _p1_open(5000, spd, lambda t: 8 if t >= 200 else 0, tgt=lambda t: 200 if 4000 <= t < 4400 else 0,
                  mw=lambda t: 24 if 1000 <= t < 1400 else 0, drv=lambda t: 78 if 1600 <= t < 2000 else 0,
                  sas_bad=lambda t: 1 if 2200 <= t < 2600 else 0)


def sc_p1_clamp():
  """120 km/h, SAS -1.5 deg (beyond the clamp) from tick 200. Tick 300: the trim word upset to +255 deg (read as +1 deg,
  then learned down at the slew toward the clamped target, -1 deg); tick 700: upset to -1.0625 deg (read as -1 deg,
  where it stays: the target is clamped there too)."""
  return _p1_open(1500, lambda t: 240, lambda t: -24 if t >= 200 else 0,
                  sets={300: [("trim_q16", 0x00FF0000)], 700: [("trim_q16", -(17 << 16))]})


def sc_p1_ramp():
  """The speed from 30 km/h up to 70 and back (1 raw per 10 ticks) with the trim set to +0.75 deg at tick 250 and the SAS
  +0.75 deg away: k(v) 0 up to 40 km/h, 1 from 55 km/h; THETA on the wire and the law's theta follow k; a +5 deg
  target held from tick 300."""
  def spd(t):
    return 60 if t < 300 else min(140, 60 + (t - 300) // 10) if t < 2600 else max(60, 140 - (t - 2600) // 10)
  return _p1_open(3700, spd, lambda t: 12 if t >= 200 else 0, tgt=lambda t: 50 if t >= 300 else 0,
                  sets={250: [("trim_q16", 12 << 16)]})


def sc_p1_low():
  """30 km/h with the trim set to +1 deg at tick 250 and the SAS +1 deg away: below 40 km/h nothing applies (k = 0),
  nothing learns, THETA raw; page TRIM still reports the word. Target +5 deg from tick 300."""
  return _p1_open(1200, lambda t: 60, lambda t: 16 if t >= 200 else 0, tgt=lambda t: 50 if t >= 300 else 0,
                  sets={250: [("trim_q16", 16 << 16)]})


def sc_p1_unlatch():
  """100 km/h, the trim set to +0.5 deg at tick 250 with the SAS +0.5 deg away. Stock torque frames from 900 to 1300,
  the SAS 7.5 deg off at 1000-1014: the mismatch monitor drops the reference (no fault, stock mode), the trim with it;
  the re-latch takes the SAS (latch mean), and from 1400 the SAS another 0.5 deg away: learned from 0. STANDBY at
  1300-1340, DRIVE again. Tick 2000: the reference word upset out of its bound: STATE_FAULT, the block re-initialised
  (trim 0); STANDBY 2010-2050, DRIVE. Ticks 2400-2414: the SAS 7.5 deg off in DRIVE: ANGLE_MISMATCH latched, trim 0."""
  def off(t):
    return 120 if 1000 <= t < 1015 or 2400 <= t < 2415 else 16 if t >= 1400 else 8 if t >= 200 else 0

  def mode(t):
    return "T" if 900 <= t < 1300 else "S" if 1300 <= t < 1340 or 2010 <= t < 2050 else "D"
  return _p1_open(2800, lambda t: 200, off, mode=mode, sets={250: [("trim_q16", 8 << 16)], 2000: [("ref_m16", 0x00100000)]})


def sc_p1_monitor():
  """100 km/h, the trim set to +1 deg at tick 250, the SAS 3.5 deg off from tick 300: the drift monitor counts on raw
  theta (|theta - SAS| 3.5 deg > latch_tol16 + DR_ADD16 = 3 deg) and drops the reference after DR_N quiet ticks (fault,
  in DRIVE); on theta_law (2.5 deg) it never would."""
  return _p1_open(900, lambda t: 200, lambda t: 56 if t >= 300 else 0, sets={250: [("trim_q16", 16 << 16)]})


if C.REV27_LAW and getattr(C, "REV32", False) and C.trim_on():
  SCENARIOS.update({
    "p1_learn": (sc_p1_learn, None, R9C),
    "p1_gates": (sc_p1_gates, None, R9C),
    "p1_clamp": (sc_p1_clamp, None, R9C),
    "p1_ramp": (sc_p1_ramp, None, R9C),
    "p1_low": (sc_p1_low, None, R9C),
    "p1_unlatch": (sc_p1_unlatch, None, R9C),
    "p1_monitor": (sc_p1_monitor, None, R9C),
  })
