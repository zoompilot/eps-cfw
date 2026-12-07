"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

WP6 proof 2, revision 2.2: random tick sequences aimed at the 2.2 changes, ours (not the spec's generators). Each
sequence latches the reference, arms with STANDBY and then steers with DRIVE frames at about panda's frame rate
(one frame every 2-3 ticks), with a crude wheel that follows the target, and mixes in:
  - speed-flag ticks: blocks where 0xFFF8A168 = 1, with 0xFFF8A13A at the substitute 200 or at another value;
  - bursts: frames held back for 2-10 ticks, then frames on consecutive ticks whose steps spend the jump budget
    (some within it, some past it);
  - near-lock: the wheel and the targets around the taper zone (430-470 deg) on either side, driver pushes both ways,
    so the output points outward and inward there;
  - restarts with refusals: call gaps (the 0x48AEC predicate false for 1-60 ticks) and stock exits, with transmit
    refusals concentrated on the frames right after each restart (the two counter-0 pairs).
Every sequence also keeps the speed moving across the rate_row (0..600 raw).
"""
from cavemu import A, C

JUMP_ROW = C.gen_clamp_and_jump()[1]   # u16 A per tick by speed raw


def steer_sequence(rng, n, near_lock=0, p_flag=0.004, p_burst=0.03, p_gap=0.004, p_refuse=0.02):
  """near_lock: 0 = anywhere, +1 / -1 = the wheel starts in the taper zone on that side."""
  seq = []
  spd = rng.randint(0, 600)
  side = near_lock
  th16 = side * rng.randint(6880, 7520) if side else rng.randint(-3000, 3000)   # theta, 1/16 deg, op sign
  tgt = th16 * 10 // 16                                                         # 0.1 deg
  ctr = rng.randrange(16)
  flag_left, flag_tgt = 0, None
  hold, burst = 0, 0
  gap_left, refuse_left = 0, 0
  drv, drv_left = 0, 0
  armed_at = 30 + rng.randint(0, 5)
  for t in range(n):
    inp = A.default_inputs()
    spd = max(0, min(600, spd + rng.randint(-4, 4)))
    if rng.random() < 0.002:
      spd = rng.randint(0, 600)
    inp["speed_raw"] = spd
    # speed flag blocks
    if flag_left == 0 and t > armed_at and rng.random() < p_flag:
      flag_left = rng.randint(1, 60)
      flag_tgt = C.SPEED_SUBST_RAW if rng.random() < 0.6 else rng.randint(-20, 650)
    if flag_left:
      flag_left -= 1
      inp.update(speed_bad=1, speed_target=flag_tgt)
    elif rng.random() < 0.05:
      inp["speed_target"] = max(0, min(600, spd + rng.randint(-30, 30)))      # a slew in progress, trusted
    # driver torque
    if drv_left == 0:
      drv = rng.choice([0, 0, 0, 0, 0, -300, 300, -900, 900, rng.randint(-3000, 3000)])
      drv_left = rng.randint(10, 200)
    drv_left -= 1
    inp["drv_raw"] = drv
    # target walk: near-lock sequences wander around the taper zone, others anywhere
    jr = max(1, JUMP_ROW[spd] // C.A_PER_TGT)                                 # one tick's jump row, 0.1 deg
    goal = (side * rng.randint(4200, 4900)) if side and rng.random() < 0.02 else None
    if goal is not None:
      tgt = goal if abs(goal - tgt) <= 6 * jr else tgt + (jr if goal > tgt else -jr)
    else:
      tgt += rng.randint(-jr, jr)
    tgt = max(-8192, min(8191, tgt))
    # wheel follows the target with lag and noise; motor_w ~ its rate
    want16 = tgt * 16 // 10
    d16 = (want16 - th16) // 12 + rng.randint(-3, 3)
    th16 = max(-9000, min(9000, th16 + d16))
    m = -th16
    inp.update(m_rel=m, m_abs=m, sas16=th16 + rng.randint(-2, 2),
               motor_w=0 if t < armed_at else max(-4000, min(4000, -d16 * 32)))
    # frames
    fr = None
    if t >= armed_at - 4:
      if t < armed_at:
        ctr = (ctr + 1) & 0xF
        fr = A.angle_frame(ctr, C.MODE_STANDBY, tgt)
      elif hold:
        hold -= 1
        if hold == 0:
          burst = rng.randint(2, 4)
      elif burst:
        burst -= 1
        ctr = (ctr + 1) & 0xF
        k = rng.random()
        step = rng.randint(0, 3 * jr) if k < 0.7 else rng.randint(3 * jr, 30 * jr)
        tgt = max(-8192, min(8191, tgt + rng.choice([-1, 1]) * step))
        fr = A.angle_frame(ctr, C.MODE_DRIVE, tgt)
      elif rng.random() < p_burst:
        hold = rng.randint(2, 10)
      elif rng.random() < 0.4:
        ctr = (ctr + 1) & 0xF
        fr = A.angle_frame(ctr, C.MODE_DRIVE, tgt)
      elif rng.random() < 0.02:
        ctr = (ctr + 1) & 0xF
        fr = A.angle_frame(ctr, C.MODE_STANDBY, tgt)                     # re-arm after a fault or exit
    inp["frame"] = fr
    # restarts: call gaps and stock exits
    if gap_left == 0 and t > armed_at + 20 and rng.random() < p_gap:
      gap_left = rng.randint(1, 60)
      if seq:
        seq[-1].update(lk_torque_on=rng.choice([0, 2]), fade_state=0, buzz=0)
    if gap_left:
      gap_left -= 1
      inp.update(lk_torque_on=rng.choice([0, 2]), fade_state=0, buzz=0, lk_state=rng.randint(0, 7))
      if gap_left == 0:
        refuse_left = rng.randint(2, 12)
      if rng.random() < 0.5:                                               # STANDBY again after the gap
        ctr = (ctr + 1) & 0xF
        inp["frame"] = A.angle_frame(ctr, C.MODE_STANDBY, tgt)
    elif rng.random() < 0.003:
      inp["lk_state"] = rng.choice([0, 3, 7])                              # a stock exit without a gap
    # refusals, concentrated after restarts
    pr = 0.35 if refuse_left else p_refuse
    if refuse_left:
      refuse_left -= 1
    if rng.random() < pr:
      inp["tx_refuse"] = rng.choice([[C.TX_HANDLE_FAST], [C.TX_HANDLE_SLOW], [C.TX_HANDLE_FAST, C.TX_HANDLE_SLOW]])
    seq.append(inp)
  prev_p = True
  for inp in seq:
    inp["called"] = prev_p
    prev_p = inp["lk_torque_on"] == 1 or inp["fade_state"] != 0 or inp["buzz"] != 0
  return seq


class Stats:
  """What the 2.2 sequences actually exercised, read from the spec's state after each tick."""

  def __init__(self):
    self.c = dict(steer_ticks=0, reason11_ticks=0, reason11_while_armed=0, subst_ticks=0, burst_accepts_beyond_21=0,
                  jump_latched=0, near_lock_out=0, near_lock_in=0, taper_freeze_ticks=0, restart_frames=0,
                  restart_frames_refused=0, rate_row_binds=0, resume_after_11=0)
    self.prev_reason = None
    self.reasons = {}
    self.prev_since = 0

  def after(self, ref, inp, o):
    c = self.c
    if not o.get("called"):
      return
    r = o["reason"]
    self.reasons[r] = self.reasons.get(r, 0) + 1
    v = A.sat(ref.mem.rd(C.SPEED, "s16"), 0, C.SPEED_MAX_RAW)
    c["steer_ticks"] += r == C.R_STEERING
    if r == C.R_SPEED_INVALID:
      c["reason11_ticks"] += 1
      c["reason11_while_armed"] += ref.armed_bit()
      c["subst_ticks"] += inp.get("speed_target") == C.SPEED_SUBST_RAW
    if self.prev_reason == C.R_SPEED_INVALID and r == C.R_STEERING:
      c["resume_after_11"] += 1
    c["jump_latched"] += r == C.R_JUMP and self.prev_reason != C.R_JUMP
    if r == C.R_STEERING:
      th = ref.st("theta16") * C.A_PER_M16
      tk = ref.taper(th)
      if tk < C.Q16 and th:
        c["near_lock_out"] += o["d_pre"] * th > 0
        c["near_lock_in"] += o["d_pre"] * th < 0
        c["taper_freeze_ticks"] += 1
      if ref.cal.u16("rate_row", v) < ref.cal.s32("shaper_rate_max_q8"):
        c["rate_row_binds"] += 1
    if o.get("tx_pending"):
      cf = o["tx_fast"][6] & 0xF
      if cf == 0:
        c["restart_frames"] += 1
        c["restart_frames_refused"] += bool(o["tx_refused"])
    self.prev_reason = r


def wrap_burst_counter(cls):
  """A subclass of the spec class that counts DRIVE accepts which 2.1's allowance would have rejected."""
  class Counted(cls):
    beyond21 = 0

    def stage_intake(self, v_raw):
      self._a22 = None
      return super().stage_intake(v_raw)

    def jump_allow(self, v_raw):
      a = super().jump_allow(v_raw)
      self._a21 = A.mul(self.cal.u16("jump_row", v_raw), min(self.st("since_acc"), self.cal.s32("stale_ticks")))
      self._a22 = a
      return a

    def accept(self, tgt):
      step = abs(tgt - self.st("tgt_acc"))
      if getattr(self, "_a22", None) is not None and step > self._a21 and step <= self._a22:
        Counted.beyond21 += 1
      self._a22 = None
      return super().accept(tgt)
  return Counted
