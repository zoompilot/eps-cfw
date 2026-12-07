"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

rev4 shared library: a copy of control/rev3/r3lib.py (Loop2 unchanged) pointed at spec revision 2.3 through
EPS_SPEC_DIR (default eps_angle/spec23, BUILD_ID 0x05). Calibrations come from that spec's cal_sources (cal_fd_v3,
cal_target_v3 carry the authority / feed-forward tables natively), so rev3's R3_AUTH / R3_FFCAP harness patch is not
applied. Below is rev3's description, unchanged:
rev3 shared library: a copy of control/rev2/r2lib.py (Loop2 unchanged) pointed at spec revision 2.2 (E/spec22)
through the single switch SPEC_DIR below, plus family v2 members (family_v2.py) next to the old family. check_spec()
asserts that consts, angle_ref_mazda and cal_sources were all loaded from SPEC_DIR and that consts.BUILD_ID == 4;
every rev3 script calls it at start. wp4lib (control/, read-only) is imported only after the spec modules are cached,
so its own 'spec' path insertion cannot shadow them, and that path is removed again afterwards.

Signal chain per 4 ms tick k (t = k * 4 ms), Loop2:
  plant state at tick boundaries (column theta, column rate w, bar torque ts, wheel angle thw)
  motor angle  0x434C m_rel = -round(16 * theta(t - sd))           sd = sensor_delay ticks (default 1, as WP4)
  abs angle    0x431C m_abs = -round(16 * theta(t - sd - 11.5 ms))  angle 2 lags angle 1 by 11.5 ms [angle_tol 2]
  motor speed  0x406A = -round(w(t - sd) / 0.1245), sat +-32767
  SAS          0xA15E: 0x082 frames every 15 ms with a random phase; frame n sent at t_n carries the wheel angle thw
               at t_n - lag_val, 0.1 deg (round), converted (tenths x 0x3333) >> 13 to 1/16 deg; visible to the
               cave once t_n + poll_n <= t - sd. angle_tol timing variants [angle_tol 3, common.py]:
                 v2: poll_n ~ U(0, 4 ms), lag_val 5 ms (bus lag)            -> compared lag ~14.7 ms
                 v3: poll_n = 4 ms, lag_val 9 ms (bus lag + motor 1 tick fresher) -> ~21 ms
                 wp4: WP4's model, wheel angle 2 ticks old, 0.1 deg (for regression only)
  driver T     0xFFF8500C = stock 1 kHz LPF (S += 5629 (x - rtz(S, 15))) of x = -round(25.6 ts), run per 1 ms
               substep [override/REPORT 2, wp5.py]; drv_lpf=False gives WP4's unfiltered -round(25.6 ts)
  frames       0x243 at 100 Hz on ticks k % 5 in (0, 2) (8/12 ms), STANDBY before t_engage, DRIVE after; with
               op_rearm=True the sender behaves as the panda contract says: DRIVE only while the latest 0x6B2 shows
               ARMED, REF_LATCHED and not FAULT, otherwise STANDBY (carcontroller re-arm after a gap); with
               op_fault_latch=True (default) the sender stays in STANDBY for the rest of the run once it has seen
               FAULT = 1 (openpilot treating an angle fault as final for the drive) [assumed]
  call gaps    called(k) = path predicate of tick k-1 (D[1] == 1 or fade or buzz) [spec 0x48AEC]; lk(t) may drop
               D[1]; a skipped tick writes slot 0 (lkas_reset_ctrl) and the stock limit word 0x6BC (spec harness)
  output       lkas_output on the slot: fb = rtz(G rtz(fade slot, 10), 10), clamp +-stock_limit(v_raw) (spec
               consts.stock_limit), clamp +-0x8A0; u = -0.7217 fb counts; optional act_delay ticks
  plant        4 sub-steps of 1 ms per tick (ZOH of u), driver hand torque recomputed every sub-step
  hand         None (hands off) or a spring-damper hand on the wheel: tau = K (theta_h - thw) - Cd thw', in 0x240
               counts; theta_h follows the wheel through a first-order lag tau_h (a passive resting/holding hand)
               or a prescribed trajectory (a driver steering). Single-mass members take the hand torque through
               their placeholder G_d = 30 onto the column (plant VALID_RANGE: hands-on dynamics are not modelled).
"""
import math
import os
import sys

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
CONTROL = os.path.dirname(HERE)
ROOT = os.path.dirname(CONTROL)
SPEC_DIR = os.path.abspath(os.environ.get("EPS_SPEC_DIR") or os.path.join(ROOT, "spec23"))
BUILD_ID_EXPECTED = 5
for _m in ("consts", "angle_ref_mazda", "cal_sources"):
  assert _m not in sys.modules or os.path.dirname(os.path.abspath(sys.modules[_m].__file__)) == SPEC_DIR, _m
sys.path.insert(0, SPEC_DIR)
import consts as C  # noqa: E402
import angle_ref_mazda as A  # noqa: E402
import cal_sources as S  # noqa: E402
_saved = list(sys.path)
for p in (CONTROL, os.path.join(ROOT, "plant")):
  if p not in sys.path:
    sys.path.insert(0, p)

import numpy as np  # noqa: E402

import wp4lib as W  # noqa: E402  (WP4, read-only: units, bicycle model, old family); reuses the cached spec22 modules
import plant_model as PM  # noqa: E402
sys.path[:] = [p for p in sys.path if os.path.abspath(p) != os.path.join(ROOT, "spec")]
R3DIR = os.path.join(CONTROL, "rev3")
for _p in (R3DIR, HERE):
  if _p not in sys.path:
    sys.path.insert(0, _p)


def check_spec():
  """Assert the spec modules in use are revision 2.2 from SPEC_DIR (brief: cal_wp5 can put E/spec first)."""
  for m in ("consts", "angle_ref_mazda", "cal_sources"):
    f = os.path.dirname(os.path.abspath(sys.modules[m].__file__))
    assert f == SPEC_DIR, f"{m} loaded from {f}, not {SPEC_DIR}"
  assert C.BUILD_ID == BUILD_ID_EXPECTED, C.BUILD_ID
  assert W.A is A and W.C is C, "wp4lib bound to a different spec module"
  return True


check_spec()

TICK = C.TICK_S
FAMILY = list(PM.MEMBERS) + list(PM.MEMBERS_2M)           # the 13 members of plant_model.family()
OLD_FAMILY = list(FAMILY)
if os.environ.get("R3_FAMILY") == "v2":                    # rev3: run the copied scripts on family v2
  import family_v2 as _FV
  FAMILY = list(_FV.NAMES)
  if os.environ.get("R3_MEMBERS"):                         # reduced member list for the slow fault stages
    FAMILY = os.environ["R3_MEMBERS"].split(",")
CACHE_TAG = os.environ.get("R3_TAG", "")                   # suffix for the copied scripts' cache outputs
EXTRA = ["bound05", "bound05_J", "excess119", "light"]     # WP4 constructions (not fits)
SPEEDS = (4.5, 12.5, 22.5, 37.5)
TABLES = os.path.join(HERE, "tables")
CACHE = os.path.join(HERE, "cache")
# Follow-up (criteria K): R2_FD=stock / R2_FD=862 makes every "cal_first_drive" lookup the stock-authority (or
# 862-capped) variant and sends the scripts' cache output to cache/fd_<tag>/, so the section 5/6/7 scripts rerun as is.
FD_VARIANTS = {"552": dict(d_max=552, rl_release_d=4, global_scale_q16=65536),   # revision 2's first-drive values
               "stock": dict(d_max=2208, rl_release_d=8, global_scale_q16=65536),
               "862": dict(d_max=862, rl_release_d=4, global_scale_q16=65536)}
FD = ""      # rev3: no environment redirects; calibrations are named explicitly
BASE = ""
# Section 14 harness fix, always on in rev3 (the brief's R2_HAND_IMPLICIT): the hand's damping is folded into the
# column damping (c + G_d Cd; PlantV2 via its c_extra field) and the true hand torque is recorded.
HAND_IMPLICIT = True
SAS_PERIOD = 0.015
K_TSENS = 5629
K_OVR = C.STOCK_OVR_LPF_K
HAND_SOFT = dict(K=1.0, Cd=0.10, tau_h=0.5)     # ~6.9 Nm/rad, ~0.7 Nm s/rad at 0.12 Nm per count [assumed]
HAND_FIRM = dict(K=4.0, Cd=0.30, tau_h=0.5)     # ~27 Nm/rad [assumed]


def overrides(name, **kw):
  """Named revision 2 calibration (spec/cal_sources.py) as an overrides dict, with optional changes.
  'cal_first_drive_stock' / 'cal_first_drive_862' are the follow-up variants (FD_VARIANTS on cal_first_drive)."""
  var = None
  if name.startswith("cal_first_drive_"):
    var = name[len("cal_first_drive_"):]
    name = "cal_first_drive"
  elif name == "cal_first_drive" and FD:
    var = FD
  o, _ = S.overrides(name)
  o = dict(o)
  if var:
    o.update(FD_VARIANTS[var])
  o.update(kw)
  return o


def blob(o):
  cal = C.cal_values(o)
  C.validate_cal(cal)
  return C.serialise_cal(cal)


DATA_MEMBERS = ("data_visc", "data_coul")


def make_member(name, v=None):
  """Family members via wp4lib; plus section 15's two data-map members (not family members, static map only):
  nominal's J and delay with k(v) and the friction from staticfit.py's dev fit (cache/staticfit.json), one bin per
  V_NODES band (the 0-3 band takes 3-6). data_visc: c = fitted c_w, Fc = max(F, 2). data_coul: the same torque at
  2 deg/s as Coulomb friction, Fc = F + 2 c_w, wc = 2 deg/s, c = 0.1 c_w, Fs = 1.1 Fc. The two bracket the
  viscous/Coulomb split the slow-motion fit cannot separate [fitted, static only; dynamics are nominal's]."""
  if not isinstance(name, str):
    return name
  import family_v3 as F3            # rev4: family v3 (v2 plus the v3_* members) first
  if name in F3.NAMES:
    return F3.make(name, v)
  import family_v2 as FV
  if name in FV.NAMES:
    return FV.make(name, v)
  if name in DATA_MEMBERS:
    import dataclasses
    import json
    d = json.load(open(os.path.join(CONTROL, "rev2", "cache", "staticfit.json")))["bins"]
    bands = ["3-6", "3-6", "6-10", "10-15", "15-20", "20-25", "25-30", "30-45"]
    k = tuple(d[b + "|dev"]["k"] for b in bands)
    cw = tuple(d[b + "|dev"]["cw"] for b in bands)
    F = tuple(d[b + "|dev"]["F"] for b in bands)
    m = W.make_member("nominal")
    if name == "data_visc":
      fc = tuple(max(f, 2.0) for f in F)
      m.p = dataclasses.replace(m.p, k=k, c=cw, Fc=fc, Fs=tuple(1.1 * x for x in fc), wc=(0.3,) * 8)
    else:
      fc = tuple(max(f + 2 * c, 2.0) for f, c in zip(F, cw))
      m.p = dataclasses.replace(m.p, k=k, c=tuple(0.1 * c for c in cw), Fc=fc, Fs=tuple(1.1 * x for x in fc), wc=(2.0,) * 8)
    return m
  return W.make_member(name)


def rtz15(s):
  return -((-s) >> 15) if s < 0 else s >> 15


def ay_of(err_deg, v):
  """Lateral-acceleration equivalent (m/s^2) of a steering-wheel angle error at speed v, steady bicycle model."""
  return v * v * W.curvature(err_deg, v)


class Fault:
  """Sensor fault from t_on. kind: flip (motor angle sign), flip_both (angle and speed), stuck (angle frozen),
  scale (s x angle), offset (angle + off deg), sas_stuck, sas_flip. All about the true zero of the angle."""

  def __init__(self, kind, t_on, val=None):
    self.kind, self.t_on, self.val = kind, t_on, val
    self.frozen = None
    self.sas_frozen = None

  def angle(self, t, th):
    if t < self.t_on:
      return th
    k = self.kind
    if k in ("flip", "flip_both"):
      return -th
    if k == "stuck":
      if self.frozen is None:
        self.frozen = th
      return self.frozen
    if k == "scale":
      return self.val * th
    if k == "offset":
      return th + self.val
    return th

  def rate(self, t, w):
    return -w if (t >= self.t_on and self.kind == "flip_both") else w

  def sas(self, t, deg):
    if t < self.t_on:
      return deg
    if self.kind == "sas_flip":
      return -deg
    if self.kind == "sas_stuck":
      if self.sas_frozen is None:
        self.sas_frozen = deg
      return self.sas_frozen
    return deg


class Loop2:
  """Closed loop of AngleRef (revision 2) + stock side + plant member. See the module docstring."""

  def __init__(self, member, v, cal, G=344, timing="v2", sensor_delay=1, act_delay=0, hand=None, fault=None,
               ref_cls=None, t_engage=0.2, theta0=0.0, seed=0, drv_lpf=True, op_rearm=True, lk=None,
               ref_offset=0.0, abs_lag_s=0.0115, bias_counts=0.0, speed=None, op_fault_latch=True):
    self.plant = make_member(member, v) if isinstance(member, str) else member
    if bias_counts:
      import dataclasses
      self.plant.p = dataclasses.replace(self.plant.p, bias=bias_counts)
    self.plant.reset(theta0, 0.0)
    self.wheel = hasattr(self.plant, "x") and len(getattr(self.plant.p, "jw", ())) > 0
    self.v = v
    self.speed = speed               # optional speed(t) profile (m/s)
    self.G = G
    self.ref = (ref_cls or A.AngleRef)(cal_blob=blob(cal) if isinstance(cal, dict) else cal)
    self.inp = A.default_inputs()
    self.inp.update(speed_raw=W.v_raw_of(v), G=G)
    self.timing, self.sd, self.act_delay = timing, sensor_delay, act_delay
    self.hand, self.fault, self.t_engage = hand, fault, t_engage
    self.hand_imp = bool(HAND_IMPLICIT and hand is not None and not self.wheel and hand.get("Cd", 0.0) > 0)
    if self.hand_imp:
      import dataclasses
      gd = self.plant.p.G_d
      self.plant.p = dataclasses.replace(self.plant.p, c=tuple(c + gd * hand["Cd"] for c in self.plant.p.c))
    self.drv_lpf, self.op_rearm, self.lk = drv_lpf, op_rearm, lk
    self.op_fault_latch = op_fault_latch
    self.fault_seen = False
    self.ref_offset = ref_offset
    self.abs_lag = abs_lag_s
    self.rng = np.random.default_rng(seed)
    self.sas_phase = float(self.rng.uniform(0, SAS_PERIOD))
    self.k = 0
    self.ctr = 0
    self.standby_sent = False
    # tick-boundary histories (time, theta, w, ts, thw)
    th0w = theta0
    self.H = [(0.0, theta0, 0.0, 0.0, th0w)]
    self.ubuf = [0.0] * (act_delay + 1)
    self.slot = 0
    self.lpf_s = 0
    self.drv = 0
    self.ovr_s = 0
    self.hand_ref = None
    self.sas_val = None              # (deg) value of the newest visible SAS frame
    self.sas_next = 0                # index of the next frame not yet visible
    self.poll = {}
    self.pred_prev = True
    self.armed_seen = False
    self.latched_at = None

  # ---- plant history helpers -----------------------------------------------------------------------------------------
  def _at(self, t, col):
    """Linear interpolation of a history column at time t (held before the first sample)."""
    H = self.H
    if t <= H[0][0]:
      return H[0][col]
    i = len(H) - 1
    while i > 0 and H[i][0] > t:
      i -= 1
    if i == len(H) - 1:
      return H[i][col]
    t0, t1 = H[i][0], H[i + 1][0]
    f = (t - t0) / (t1 - t0)
    return H[i][col] + f * (H[i + 1][col] - H[i][col])

  def _sas_deg(self, t_m):
    """Wheel angle value of the newest 0x082 frame visible to the cave at measurement time t_m."""
    if self.timing == "wp4":
      return self._at(t_m - TICK, 4)          # WP4: thw 2 ticks before the tick (t_m is already 1 tick back)
    lag = 0.005 if self.timing == "v2" else 0.009
    while True:
      n = self.sas_next
      tn = self.sas_phase + n * SAS_PERIOD
      if n not in self.poll:
        self.poll[n] = float(self.rng.uniform(0, TICK)) if self.timing == "v2" else TICK
      if tn + self.poll[n] <= t_m + 1e-12:
        val = self._at(tn - lag, 4)
        if self.fault is not None:
          val = self.fault.sas(tn, val)
        self.sas_val = val
        self.sas_next += 1
        self.poll.pop(n, None)
      else:
        break
    return self.sas_val if self.sas_val is not None else self.H[0][4]

  # ---- frames ---------------------------------------------------------------------------------------------------------
  def _frame(self, tgt_deg, t):
    if self.k % 5 not in (0, 2):
      return None
    self.ctr = (self.ctr + 1) & 0xF
    tgt = max(C.TARGET_MIN, min(C.TARGET_MAX, int(round(tgt_deg * 10))))
    want_drive = t >= self.t_engage and self.standby_sent
    if want_drive and self.op_rearm and (not self.armed_seen or (self.op_fault_latch and self.fault_seen)):
      want_drive = False
    if not want_drive:
      self.standby_sent = t >= self.t_engage - 0.05
      return A.angle_frame(self.ctr, C.MODE_STANDBY, tgt)
    return A.angle_frame(self.ctr, C.MODE_DRIVE, tgt)

  # ---- run ------------------------------------------------------------------------------------------------------------
  def run(self, T, target, dist=None, hand_traj=None):
    """target(t) deg; dist(t) counts added at the plant input (not seen by the cave); hand_traj(t) deg = prescribed
    hand position (a driver steering), used with self.hand."""
    n = int(round(T / TICK))
    keys = ("t", "target", "theta", "thw", "w", "u", "slot", "reason", "gauth", "gl", "latch", "ts", "drv", "i",
            "r", "rl", "imax", "theta_seen", "sas", "mm", "tol", "ovr", "called", "fault", "dpre", "dlim", "v", "tau")
    rec = {k: np.zeros(n) for k in keys}
    self.tau_last = 0.0
    for j in range(n):
      t = self.k * TICK
      v = float(self.speed(t)) if self.speed else self.v
      v_raw = W.v_raw_of(v)
      t_m = t - self.sd * TICK
      th_m = self._at(t_m, 1)
      w_m = self._at(t_m, 2)
      th_seen = th_m
      if self.fault is not None:
        th_seen = self.fault.angle(t, th_m)
        w_m = self.fault.rate(t, w_m)
      if self.ref_offset and self.ref.st("ref_latched"):
        th_seen = th_seen + self.ref_offset
      m16 = -int(round(th_seen * 16))
      mabs = -int(round(self._at(t_m - self.abs_lag, 1) * 16))
      mw = max(-32767, min(32767, -int(round(w_m / W.RATE_LSB))))
      sas_deg = self._sas_deg(t_m)
      tenths = int(round(sas_deg * 10))
      sas16 = max(-0x5140, min(0x5140, (tenths * 0x3333) >> 13))
      if self.timing == "wp4":
        sas16 = int(round(round(sas_deg * 10) * 1.6))
      tg = float(target(t))
      inp = dict(self.inp)
      lk_state, lk_on, fade = self.lk(t) if self.lk else (6, 1, 2)
      inp.update(frame=self._frame(tg, t), m_rel=m16, m_abs=mabs, sas16=sas16, motor_w=mw, drv_raw=self.drv,
                 slot_entry=0, speed_raw=v_raw, lk_state=lk_state, lk_torque_on=lk_on, fade_state=fade)
      called = self.pred_prev
      inp["called"] = called
      out = self.ref.tick(inp)
      self.pred_prev = lk_on == 1 or fade != 0       # 0x48AEC predicate for the next tick (buzz 0)
      if out.get("called") and out["tx_pending"] & 1:
        fb = A.decode_fast(out["tx_fast"])
        self.armed_seen = bool(fb["armed"] and fb["ref_latched"] and not fb["fault"])
        if fb["fault"]:
          self.fault_seen = True
      elif not out.get("called"):
        self.armed_seen = False
      slot = out["slot"] if out.get("called") else 0
      self.slot = slot
      fbu = A.rtz(self.G * A.rtz(0x400 * slot, 10), 10)
      lim = C.stock_limit(v_raw)
      fbu = max(-lim, min(lim, fbu))
      fbu = max(-C.STOCK_OUT_CLAMP, min(C.STOCK_OUT_CLAMP, fbu))
      u = -W.COUNTS_PER_UNIT * fbu
      self.ubuf.append(u)
      ua = self.ubuf.pop(0)
      d = dist(t) if dist is not None else 0.0
      # plant: 4 sub-steps of 1 ms, hand torque and the 1 kHz torque filter per sub-step
      p = self.plant
      for s in range(4):
        tau = 0.0
        if self.hand is not None:
          thw = p.theta + (p.x if self.wheel else 0.0)
          thwd = p.w + (p.xd if self.wheel else 0.0)
          ts_now = t + s * 0.001
          tg_h = self.hand.get("t_grab")
          if tg_h is not None and ts_now < tg_h:
            href = None                    # hand not on the wheel yet
          elif tg_h is not None:
            if self.hand_ref is None:
              self.hand_ref = thw          # grab: hold the wheel where it is (driver stopping a push)
            href = self.hand_ref
            mr = self.hand.get("move_rate")
            if mr:                         # the hand moves the wheel away at move_rate deg/s for move_s seconds
              href = href + mr * min(ts_now - tg_h, self.hand.get("move_s", 1e9))
            rr = self.hand.get("ret_rate")
            if rr:                         # then steer it back toward straight at ret_rate deg/s
              back = rr * (ts_now - tg_h)
              href = max(0.0, href - back) if href > 0 else min(0.0, href + back)
          elif hand_traj is not None:
            href = hand_traj(ts_now)       # None = hand off the wheel
            href = None if href is None else float(href)
          else:
            if self.hand_ref is None:
              self.hand_ref = thw
            self.hand_ref += (thw - self.hand_ref) * 0.001 / self.hand["tau_h"]
            href = self.hand_ref
          cd = 0.0 if self.hand_imp else self.hand["Cd"]
          tau = 0.0 if href is None else self.hand["K"] * (href - thw) - cd * thwd
          if self.hand.get("tau_fn") is not None:      # prescribed push added by the hand (counts), e.g. a held bias
            tau += float(self.hand["tau_fn"](ts_now))
        self.tau_last = tau
        th, w = p.step(ua + d, tau, v, 0.001)
        if self.hand_imp and href is not None:
          tau = tau - self.hand["Cd"] * p.w          # the damping the column saw, as a hand torque
          p.torque_sensor_counts = tau
          self.tau_last = tau
        ts = getattr(p, "torque_sensor_counts", 0.0)
        x = -int(round(25.6 * ts))
        x = max(-32768, min(32767, x))
        if self.drv_lpf:
          self.lpf_s = K_TSENS * (x - rtz15(self.lpf_s)) + self.lpf_s
          self.drv = max(-32767, min(32767, rtz15(self.lpf_s)))
        else:
          self.drv = max(-32767, min(32767, x))
      thw = p.theta + (p.x if self.wheel else 0.0)
      self.H.append((t + TICK, p.theta, p.w, ts, thw))
      if len(self.H) > 64:
        self.H.pop(0)
      self.ovr_s = K_OVR * (min(abs(self.drv), 0x7FFF) - rtz15(self.ovr_s)) + self.ovr_s
      r = self.ref
      rec["t"][j], rec["target"][j], rec["theta"][j], rec["thw"][j], rec["w"][j] = t, tg, p.theta, thw, p.w
      rec["u"][j], rec["slot"][j] = ua, slot
      rec["reason"][j] = out.get("reason", -1) if out.get("called") else -1
      rec["gauth"][j], rec["gl"][j], rec["latch"][j] = r.st("g_auth") / 65536, r.st("gl") / 65536, r.st("law_latched")
      rec["ts"][j], rec["drv"][j] = ts, self.drv
      rec["i"][j] = r.st("i_q16") / 65536
      rec["imax"][j] = r.interp("i_max_q16", min(v_raw, C.SPEED_MAX_RAW)) / 65536
      rec["r"][j] = r.st("r_q8") / 256 / 160
      rec["rl"][j] = 1.0 if (out.get("called") and r.st("sat_last")) else 0.0
      rec["theta_seen"][j] = th_seen
      rec["sas"][j] = sas16 / 16
      rec["mm"][j] = r.st("mm_ctr")
      rec["tol"][j] = r.mm_tol() / 16 if r.st("ref_latched") else np.nan
      rec["ovr"][j] = rtz15(self.ovr_s)
      rec["called"][j] = 1 if out.get("called") else 0
      rec["fault"][j] = r.st("fault")
      rec["dpre"][j] = r.st("d_pre")
      rec["dlim"][j] = min(r.cal.s32("d_max"), C.stock_limit(v_raw))
      rec["v"][j] = v
      rec["tau"][j] = self.tau_last
      if self.latched_at is None and r.st("ref_latched"):
        self.latched_at = t
      self.k += 1
    return rec



# ---- follow-up item 4: PROPOSALS, not spec 2.2. Wraps the reference model instance; never changes spec22. ----------
# R3_AUTH  = authority cap in LKAS counts, one value or six at 0/20/40/60/80/120 km/h: D is saturated to
#            min(d_max, stock limit, cap) (a speed-scheduled d_max; only ever tightens the stock limit). The spec's own
#            anti-windup (d_sat != d freezes I) acts on it unchanged.
# R3_FFCAP = feed-forward magnitude cap in LKAS counts, same layout: |KS r + KF sat(v/knee)| <= cap.
AUTH_KNOTS_RAW = (0, 40, 80, 120, 160, 240)      # km/h x 2


def _tab(env):
  x = os.environ.get(env)
  if not x:
    return None
  t = [float(y) for y in x.split(",")]
  return t * 6 if len(t) == 1 else t


def auth_units(tab, v_raw):
  return int(np.interp(v_raw, AUTH_KNOTS_RAW, tab) / W.COUNTS_PER_UNIT)


def auth_patch(ref):
  ta, tf = _tab("R3_AUTH"), _tab("R3_FFCAP")
  if ta is not None:
    base = ref.d_limit

    def d_limit():
      dl, binds = base()
      v_raw = A.sat(ref.rd(C.SPEED, "s16"), 0, C.SPEED_MAX_RAW)
      return min(dl, auth_units(ta, v_raw)), binds
    ref.d_limit = d_limit
  if tf is not None:
    base_ff = ref.stage_ff

    def stage_ff(v_raw):
      return A.ssat(base_ff(v_raw), auth_units(tf, v_raw))
    ref.stage_ff = stage_ff

def wp4loop(member, v, o, **kw):
  """WP4's own harness (wp4lib.Loop, unchanged) on a revision 2 calibration overrides dict."""
  return W.Loop(member, v, cal=o, **kw)
