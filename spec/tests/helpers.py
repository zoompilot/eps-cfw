"""Small drivers for the unit and property tests."""
import random

from scenarios import A, C


class Rig:
  """One AngleRef plus a frame counter and a held set of inputs."""

  def __init__(self, cls=None, cal=None, cal_blob=None, **inp):
    if cal is not None:
      cal_blob = C.serialise_cal(C.cal_values(cal))
    self.ref = (cls or A.AngleRef)(cal_blob=cal_blob)
    self.ctr = 0
    self.inp = A.default_inputs()
    self.inp.update(inp)
    self.last = None

  def nctr(self):
    self.ctr = (self.ctr + 1) & 0xF
    return self.ctr

  def tick(self, frame=None, **ov):
    inp = dict(self.inp)
    inp.update(ov)
    inp["frame"] = frame
    self.last = self.ref.tick(inp)
    return self.last

  def standby(self, tgt=0, **ov):
    return self.tick(A.angle_frame(self.nctr(), C.MODE_STANDBY, tgt), **ov)

  def drive(self, tgt=0, **ov):
    return self.tick(A.angle_frame(self.nctr(), C.MODE_DRIVE, tgt), **ov)

  def latch_ref(self):
    for _ in range(30):
      self.tick()
    assert self.ref.st("ref_latched") == 1

  def arm_and_drive(self, n=100, tgt=0, **ov):
    self.latch_ref()
    self.standby(tgt, **ov)
    o = None
    for _ in range(n):
      o = self.drive(tgt, **ov)
    return o

  def st(self, k):
    return self.ref.st(k)


def random_sequence(rng, n, stock_only=False):
  """Random tick inputs: every kind of frame, stock-state exits, speeds, angles, torques, G, fade states."""
  G = rng.choice([69, 128, 200, 344, 500, 1024, rng.randint(1, 2000)])
  ctr = rng.randrange(16)
  tgt = rng.randint(-300, 300)
  th = rng.randint(-2000, 2000)
  spd = rng.randint(0, 600)
  out = []
  for _ in range(n):
    inp = A.default_inputs()
    spd = max(-5, min(700, spd + rng.randint(-3, 3)))
    th = max(-9000, min(9000, th + rng.randint(-40, 40)))
    inp.update({"speed_raw": spd, "m_rel": th, "m_abs": th if rng.random() > 0.02 else th + rng.randint(-200, 200),
                "sas16": -th + rng.randint(-3, 3), "sas_invalid": 1 if rng.random() < 0.01 else 0,
                "abs_ok": rng.random() > 0.02, "motor_w": rng.randint(-4000, 4000),
                "drv_raw": rng.choice([0, 0, rng.randint(-200, 200), rng.randint(-3000, 3000), -32768, 32767]),
                "G": G if rng.random() > 0.005 else rng.randint(-5, 3000),
                "lk_state": 6 if rng.random() > 0.03 else rng.randint(0, 7),
                "variant": 2 if rng.random() > 0.01 else rng.randint(0, 6),
                "fault_word": 0 if rng.random() > 0.01 else rng.randint(0, 0xFFFF),
                "fade_state": rng.choice([0, 1, 2, 2, 2, 3]), "fade_gain": rng.randint(0, 0x400),
                "fade_integ": rng.randint(0, 0x2000000),
                "slot_entry": 0 if rng.random() > 0.1 else rng.randint(-32768, 32767),
                "motor_cmd": rng.randint(-32768, 32767)})
    # revision 2.4: the stock fade as stock computes it [read 0x4A31A]: state 2 always has gain 0x400 and the full
    # integrator; with LKAS state 6 stock sits in state 2 except right after an activation (kept 1 time in 10, chosen
    # from the gain already drawn, so the number of draws per tick is unchanged).
    if inp["lk_state"] == 6 and inp["fade_state"] in (0, 1) and inp["fade_gain"] % 10:
      inp["fade_state"] = 2
    if inp["fade_state"] == 2:
      inp.update(fade_gain=0x400, fade_integ=0x2000000)
    if 330 <= spd <= 345:             # revision 2.2: a band where the speed is untrusted and substituted (no rng draw,
      inp.update(speed_bad=1, speed_target=C.SPEED_SUBST_RAW)   # so every other input of a seed is as in 2.1)
    if rng.random() < 0.02:           # a corrupted stock-limit word (the cave must never widen on it)
      inp["stock_lim"] = rng.choice([0, -1, -32768, 32767, 1725, 2208, rng.randint(1, 1724)])
    kind = rng.random()
    tgt = max(-8192, min(8191, tgt + rng.randint(-15, 15)))
    if rng.random() < 0.6:
      ctr = (ctr + 1) & 0xF
    if stock_only:
      fr = None if kind < 0.3 else (A.torque_frame(ctr, rng.randint(0, 0xFFF)) if kind < 0.7 else
                                    A.angle_frame(ctr, rng.randint(0, 3), tgt, req=rng.choice([0, 0x7FF, 0x801, 0xFFF])))
      if fr is not None and kind > 0.9:
        fr = bytes(rng.randrange(256) for _ in range(8))
        if A.parse_243(fr)["req"] == C.REQ_ZERO and (A.parse_243(fr)["p8"] >> 8) == C.MARKER:
          fr = A.torque_frame(ctr, 0x123)
    elif kind < 0.35:
      fr = None
    elif kind < 0.75:
      fr = A.angle_frame(ctr, C.MODE_DRIVE, tgt)
    elif kind < 0.82:
      fr = A.angle_frame(ctr, C.MODE_STANDBY, tgt)
    elif kind < 0.86:
      fr = A.angle_frame(ctr, C.MODE_DRIVE, rng.randint(-8192, 8191))
    elif kind < 0.89:
      fr = A.angle_frame(ctr, C.MODE_DRIVE, rng.randint(-8192, 8191), chk=rng.randrange(256))
    elif kind < 0.91:
      fr = A.angle_frame(ctr, rng.choice([0, 3]), tgt, reserved=rng.randrange(16), pc=rng.randrange(4))
    elif kind < 0.94:
      fr = A.torque_frame(ctr, rng.randint(0, 0xFFF))
    elif kind < 0.96:
      fr = A.angle_frame(ctr, C.MODE_DRIVE, tgt, req=rng.randint(0, 0xFFF))
    else:
      fr = bytes(rng.randrange(256) for _ in range(8))
    inp["frame"] = fr
    out.append(inp)
  return out


def seeds(n, base=0x5EED):
  return [random.Random(base + i) for i in range(n)]


def random_valid_cal(rng):
  """A calibration validate_cal accepts, with words drawn across their CAL_BOUNDS ranges."""
  while True:
    cal = C.cal_values()
    for name, (lo, hi, _) in C.CAL_BOUNDS.items():
      if name not in cal:
        continue      # a 2.7-only word (rl_q10, hands, H, eng_q8): not in the 2.6.4 block this mode builds; no draw used
      if name.startswith("law_") or name in ("flags", "d_max", "g_min", "g_max") or rng.random() < 0.4:
        continue
      lo_v = lo(cal) if callable(lo) else lo
      hi_v = hi(cal) if callable(hi) else hi
      if isinstance(cal[name], list):
        cal[name] = [rng.choice([lo_v, hi_v, rng.randint(lo_v, hi_v)]) for _ in cal[name]]
      else:
        cal[name] = rng.choice([lo_v, hi_v, rng.randint(lo_v, hi_v)])
    cal["flags"] = rng.randrange(4)
    cal["ffcap_d"] = [min(f, a) for f, a in zip(cal["ffcap_d"], cal["auth_d"])]
    cal["taper_zero_a"] = min(cal["taper_zero_a"], cal["cap_a"])
    cal["cap_a"] = min(cal["cap_a"], cal["lock_a"])
    cal["taper_zero_a"] = min(cal["taper_zero_a"], cal["cap_a"])
    try:
      C.validate_cal(cal)
      return cal
    except ValueError:
      continue
