"""Revision 2.5 harness: the stock LKAS state machine around the engage debounce, the stock fade, and a reduced
openpilot sender, so the seed routine (engage_seed.py) and the main cave (angle_ref_mazda.py) run closed loop through
stops, creeping and pull-aways. Harness only: none of this is the spec.

Model sources (each [inferred] as a model of [read] code; rounding inside the fade is a model):
- gate 0x4AC62-0x4ACB0 (counter 0xFFF85C6E, flag 0xFFF85C6C, limit 750) [read, exact];
- transitions: 5/6 -> 3 on speed < 1 (0x4AD52) or a 0x211 bit (0x4AD58; the S[2] exception is not modelled), 6 -> 3 on
  the driver override (an input flag here; stock: LPF > 768 for 375 ticks), 3 -> 4 on flag and su (0x4B0EE), 4 -> 6 on
  the next tick (camera fields clean) [read REPORT.md, verify/standstill];
- su (0x4B734): latched after 60 ticks with speed >= 2, once per ignition [read 0x4B800-0x4B826, simplified];
- fade: entering 6 starts state 1 from the current gain, +2 per tick to 0x400 (state 2) [read 0x4A286, 0x4A2B2];
  leaving 6 starts state 3, gain x (1 - 65/32768) per tick, idle (state 0, gain 0) at gain <= 10 [read 0x4A2C6,
  REPORT_debounce]; a cave that forces the gain full in state 1 moves it to state 2 on the next tick;
- the cave is called on a tick when, at the end of the previous tick, D[1] == 1 or the fade state != 0 (0x48AEC).
- openpilot: opendbc-eps-angle mazda/angle.py (read 2026-12-07): STANDBY with the wheel angle until a fresh 0x6B2
  (2 continuous frames, counter 0 counts as the first) shows ARMED, REF_LATCHED, no FAULT, a 0x6B3 IDENT with this
  BUILD has been seen in the run, and STANDBY_HOLD_FRAMES = 5 STANDBY frames were answered with NO_REQUEST while
  lateral was active; then DRIVE from the last STANDBY target. lat_active: vEgo > 0.3 m/s (steerAtStandstill False).
  Telemetry reaches openpilot one tick after it is sent; openpilot frames go out on the Feed pattern (10 ms average).
"""
import engage_seed as ES
import scenarios as S
from scenarios import A, C

STANDBY_HOLD_FRAMES = 5
FB_MAX_AGE_TICKS = 9                 # 36 ms (MAZDA_ANGLE_FB_MAX_AGE)
LAT_ACTIVE_MS = 0.3                  # openpilot: lateral released at or below 0.3 m/s
SU_TICKS = 60
DRIVE_STEP = 4                       # 0.4 deg per frame toward the desired angle


def speed_word(kmh):
  return max(0, min(C.SPEED_MAX_RAW, int(kmh * 2 + 1e-9)))


class StockLkas:
  """The stock state machine, the gate and the fade, on Mem. lk: LKAS state (3, 4, 6)."""

  def __init__(self, mem, lk=3, fade_state=0, gain=0, su=True):
    self.mem = mem
    self.lk = lk
    self.fstate = fade_state
    self.integ = gain << 15
    self.su_cnt = SU_TICKS if su else 0
    self.write(0, 0)

  def called_next(self):
    return self.lk == 6 or self.fstate != 0

  def write(self, ctr, flag):
    m = self.mem
    m.wr(C.LK_STATE, "u8", self.lk)
    m.wr(C.LK_TORQUE_ON, "u8", 1 if self.lk == 6 else 0)
    m.wr(C.FADE_STATE, "u8", self.fstate)
    m.wr(C.FADE_GAIN, "s16", self.integ >> 15)
    m.wr(C.FADE_INTEG, "s32", self.integ)
    m.wr(C.DEB_CTR, "u16", ctr)
    m.wr(C.DEB_FLAG, "u8", flag)

  def step(self, speed, f211, ovr):
    """One run of 0x4A860 and the fade, after the seed routine. Returns the post words."""
    m = self.mem
    ctr = m.rd(C.DEB_CTR, "u16")
    self.integ = max(0, min(C.FADE_FULL_INTEG, m.rd(C.FADE_INTEG, "s32")))   # the cave may have forced it
    if speed >= C.GATE_SPEED_MIN:
      self.su_cnt = min(self.su_cnt + 1, SU_TICKS)
    lk = self.lk
    self.last_q = lk == 3 and C.GATE_SPEED_MIN <= speed <= C.GATE_SPEED_MAX and not any(f211)
    if self.last_q:
      if ctr < C.DEB_LIMIT:
        ctr += 1
      flag = 1 if ctr >= C.DEB_LIMIT else 0
    else:
      ctr, flag = 0, 0
    if lk in (5, 6) and (speed < C.DROP_SPEED or any(f211)):
      lk = 3
    elif lk == 6 and ovr:
      lk = 3
    elif lk == 4:
      lk = 6
    elif lk == 3 and flag and self.su_cnt >= SU_TICKS:
      lk = 4
    self.lk = lk
    if lk == 6:
      if self.fstate in (0, 3):
        self.fstate = 1
      elif self.fstate == 1:
        if self.integ >= C.FADE_FULL_INTEG:
          self.fstate = 2
        else:
          self.integ = min(C.FADE_FULL_INTEG, self.integ + (2 << 15))
          if self.integ >= C.FADE_FULL_INTEG:
            self.fstate = 2
    else:
      if self.fstate in (1, 2):
        self.fstate = 3
      if self.fstate == 3:
        self.integ -= (self.integ * 65) >> 15
        if (self.integ >> 15) <= 10:
          self.fstate, self.integ = 0, 0
    self.write(ctr, flag)
    return {"lk_state": self.lk, "lk_torque_on": 1 if self.lk == 6 else 0, "fade_state": self.fstate,
            "fade_gain": self.integ >> 15, "fade_integ": self.integ, "deb_ctr": ctr, "deb_flag": flag}


class OpSender:
  """Reduced openpilot sender (module docstring)."""

  def __init__(self, torque_frames=False):
    self.torque = torque_frames
    self.drive = False
    self.standby_frames = 0
    self.streak = 0
    self.last_ctr = None
    self.fast = None
    self.fast_t = -1000
    self.ident = False
    self.restarted = False
    self.target = 0
    self.feed = S.Feed()

  def rx(self, t, fast, slow):
    f = A.decode_fast(fast)
    c = f["ctr"]
    if c == 0:
      self.streak, self.ident, self.restarted = 1, False, True
    elif self.last_ctr is not None and c == self.last_ctr % 15 + 1:
      self.streak = min(self.streak + 1, 2)
    else:
      self.streak = 0
    self.last_ctr = c
    self.fast, self.fast_t = f, t
    if slow is not None:
      s = A.decode_slow(slow)
      if s["page"] == C.PAGE_IDENT and s["build"] == C.BUILD_ID:
        self.ident = True

  def ready(self, t):
    f = self.fast
    return (f is not None and self.streak >= 2 and t - self.fast_t <= FB_MAX_AGE_TICKS and f["armed"]
            and f["ref_latched"] and not f["fault"] and self.ident)

  def frame(self, t, lat_active, wheel01, desired01):
    """The 0x243 for this tick (None off the Feed pattern)."""
    if not self.feed.due(t):
      return None
    ctr = self.feed.next_ctr()
    if self.torque:
      return A.torque_frame(ctr, 0x800)
    if self.restarted:
      self.drive, self.standby_frames, self.restarted = False, 0, False
    ready = self.ready(t)
    reason = self.fast["reason"] if self.fast is not None else None
    if self.drive:
      if lat_active and ready and reason in (C.R_STEERING, C.R_AUTHORITY_ZERO, C.R_SPEED_INVALID, C.R_NO_REQUEST,
                                             C.R_MODE_SWITCH_PENDING):
        d = max(-DRIVE_STEP, min(DRIVE_STEP, desired01 - self.target))
        self.target += d
        return A.angle_frame(ctr, C.MODE_DRIVE, self.target)
      self.drive, self.standby_frames = False, 0
    elif lat_active and ready and reason == C.R_NO_REQUEST and self.standby_frames >= STANDBY_HOLD_FRAMES:
      self.drive = True
      return A.angle_frame(ctr, C.MODE_DRIVE, self.target)
    taking = lat_active and ready and reason == C.R_NO_REQUEST
    self.standby_frames = min(self.standby_frames + 1, 255) if taking else 0
    self.target = wheel01
    return A.angle_frame(ctr, C.MODE_STANDBY, self.target)


def run(cal, n, speed_kmh, *, desired01=lambda t: 50 if t < 600 else -150, lk0=6, fade0=(2, 0x400), su=True, steering0=True, torque_frames=False,
        events=None, seed_on=True, th0=0):
    """Closed loop. speed_kmh(t) -> km/h; events(t) -> dict of extras: f211 (3 bytes), speed_bad, ovr, drv_raw,
    seed_poke [[offset, xor]], cal_poke [[byte, xor]], poke [[field, xor]], engaged (bool, default True).
    steering0: start already steering (state 6, fade full, cave armed and STEERING after a warm-up the run includes).
    Returns (inputs, records): inputs replayable by replay(); records per tick."""
    ref = S.make_ref(cal_overrides=cal)
    seed = ES.EngageSeed(ref)
    lk = StockLkas(ref.mem, lk=lk0, fade_state=fade0[0], gain=fade0[1], su=su)
    op = OpSender(torque_frames)
    plant = S.Plant(th0)
    th, w = th0, 0
    called = lk.called_next()
    pending = None
    inputs, recs = [], []
    for t in range(n):
      ev = (events(t) if events else None) or {}
      kmh = speed_kmh(t)
      word = speed_word(kmh)
      if pending is not None:
        op.rx(t, *pending)
        pending = None
      lat = ev.get("engaged", True) and kmh / 3.6 > LAT_ACTIVE_MS
      wheel01 = round(-th * 10 / 16)
      fr = op.frame(t, lat, wheel01, desired01(t) if callable(desired01) else desired01)
      inp = {"frame": fr, "variant": 2, "fault_word": 0, "speed_raw": word, "m_rel": th, "m_abs": th,
             "abs_ok": True, "sas16": -th, "sas_invalid": 0, "motor_w": w, "drv_raw": ev.get("drv_raw", 0),
             "G": 344, "buzz": 0, "slot_entry": 0, "motor_cmd": 0, "speed_bad": ev.get("speed_bad", 0),
             "called": called}
      for k in ("poke", "cal_poke"):
        if k in ev:
          inp[k] = ev[k]
      f211 = list(ev.get("f211", (0, 0, 0)))
      sinp = {"speed_arg": word, "f211": f211, "seed_poke": ev.get("seed_poke", []), "seed_on": seed_on}
      seed.flip = ev.get("seed_flip")          # harness: (addr, kind, xor) on this call's read of one snapshot word
      if "r14_xor" in ev:
        sinp["r14_xor"] = ev["r14_xor"]
      box = {}

      def pre(mem, sinp=sinp, box=box, ev=ev):
        sinp["lk_state"] = mem.rd(C.LK_STATE, "u8")
        sinp["deb_ctr"] = mem.rd(C.DEB_CTR, "u16")
        box["seed"] = _seed_call(mem, seed, sinp)
        box["post"] = lk.step(sinp["speed_arg"], sinp["f211"], ev.get("ovr", False))
      o = ref.tick(dict(inp), pre=pre)
      inp["seed_in"] = sinp
      inp["stock_post"] = box["post"]
      inputs.append(inp)
      gain = ref.mem.rd(C.FADE_GAIN, "s16")
      slot = o.get("slot_consumed", 0) if o["called"] else 0
      delivered = (slot * gain) >> 10 if o["called"] else 0
      recs.append({"t": t, "word": word, "kmh": kmh, "lk": box["post"]["lk_state"], "ctr": box["post"]["deb_ctr"],
                   "seed": box["seed"], "called": o["called"], "reason": o.get("reason"), "slot": slot,
                   "gain": gain, "delivered": delivered, "frame_mode": (A.parse_243(fr)["p8"] >> 6) & 3 if fr else None,
                   "steering": o.get("steering"), "q": lk.last_q})
      if o["called"] and o["tx_pending"]:
        pending = (o["tx_fast"], o["tx_slow"] if o["tx_pending"] & 2 else None)
      called = lk.called_next()
      th, w = plant.step(delivered, inp["drv_raw"])
      th = max(-32000, min(32000, th))
      w = max(-32000, min(32000, w))
    return inputs, recs


def _seed_call(mem, seed, sinp):
  """The 0x48B3A call: write the words the seed routine reads (they are what the stock side left), apply harness
  pokes to its block, run it (or not: seed_on False = stock literal, the routine absent)."""
  mem.wr(C.LK_STATE, "u8", sinp["lk_state"])
  mem.wr(C.DEB_CTR, "u16", sinp["deb_ctr"])
  for a, v in zip(C.F211, sinp["f211"]):
    mem.wr(a, "u8", v)
  for off, x in sinp.get("seed_poke", ()):
    b = mem.rd_bytes(C.SEED_BASE + off, 1)[0] ^ x
    mem.wr_bytes(C.SEED_BASE + off, bytes([b]))
  if not sinp.get("seed_on", True):
    return {"why": "absent", "wrote": None, "writes": []}
  r14 = sinp["speed_arg"] ^ sinp.get("r14_xor", 0)
  r14 = r14 - 0x10000 if r14 >= 0x8000 else r14
  return seed.tick(r14)


def replay(cal, inputs):
  """Open-loop replay of a recorded run: the seed routine reads the recorded stock words, then the recorded stock
  post words are written (the state machine's result), then the cave runs if called. Per tick: the seed record and
  the cave record (scenarios.replay's format)."""
  ref = S.make_ref(cal_overrides=cal)
  seed = ES.EngageSeed(ref)
  out = []
  for inp in inputs:
    sinp, post = inp["seed_in"], inp["stock_post"]
    box = {}

    def pre(mem, sinp=sinp, post=post, box=box):
      box["seed"] = _seed_call(mem, seed, sinp)
      mem.wr(C.LK_STATE, "u8", post["lk_state"])
      mem.wr(C.LK_TORQUE_ON, "u8", post["lk_torque_on"])
      mem.wr(C.FADE_STATE, "u8", post["fade_state"])
      mem.wr(C.FADE_GAIN, "s16", post["fade_gain"])
      mem.wr(C.FADE_INTEG, "s32", post["fade_integ"])
      mem.wr(C.DEB_CTR, "u16", post["deb_ctr"])
      mem.wr(C.DEB_FLAG, "u8", post["deb_flag"])
    core = {k: v for k, v in inp.items() if k not in ("seed_in", "stock_post")}
    o = ref.tick(core, pre=pre)
    rec = {"seed": box["seed"]["why"], "wrote": box["seed"]["wrote"]}
    if box["seed"]["writes"]:
      rec["seed_writes"] = [f"0x{a:08X}" for a, _ in box["seed"]["writes"]]
    if o["called"]:
      rec["reason"] = o["reason"]
      rec["slot"] = o["slot"] if o["slot_written"] else None
      others = sorted({a for a, _ in o["writes"]} - {C.SLOT} - set(range(C.STATE_BASE, C.STATE_BASE + C.STATE_SIZE)))
      if others:
        rec["stock_writes"] = [f"0x{a:08X}" for a in others]
      if o["tx_pending"] & 1:
        rec["tx_6b2"] = o["tx_fast"].hex()
      if o["tx_pending"] & 2:
        rec["tx_6b3"] = o["tx_slow"].hex()
    out.append(rec)
  return out


# Golden encoding: keys equal to BASE are left out; m_abs = m_rel and sas16 = -m_rel unless stored.
BASE = {"variant": 2, "fault_word": 0, "abs_ok": True, "sas_invalid": 0, "G": 344, "buzz": 0, "slot_entry": 0,
        "motor_cmd": 0, "speed_bad": 0, "drv_raw": 0, "called": True}


def enc(inputs):
  rows = []
  for d in S.enc_inputs(inputs):
    r = {k: v for k, v in d.items() if not (k in BASE and BASE[k] == v)}
    if r.get("m_abs") == r.get("m_rel"):
      r.pop("m_abs", None)
    if r.get("sas16") == -r.get("m_rel", 0):
      r.pop("sas16", None)
    rows.append(r)
  return rows


def dec(rows):
  out = []
  for r in rows:
    d = dict(BASE)
    d.update(r)
    d.setdefault("m_abs", d["m_rel"])
    d.setdefault("sas16", -d["m_rel"])
    out.append(d)
  return S.dec_inputs(out)


# ---- speed profiles (km/h at tick t) -----------------------------------------------------------------------------
def profile(segments):
  """segments: [(ticks, kmh_start, kmh_end)], linear in each."""
  def f(t):
    t0 = 0
    for n, a, b in segments:
      if t < t0 + n:
        return a + (b - a) * (t - t0) / n
      t0 += n
    return segments[-1][2]
  return f


def accel(kmh_per_s, ticks):
  return kmh_per_s * ticks * C.TICK_S


def first(recs, pred, start=0):
  for r in recs[start:]:
    if pred(r):
      return r["t"]
  return None
