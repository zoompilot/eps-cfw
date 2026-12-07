"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

WP4 shared library: closed loop of the REAL integer spec (spec/angle_ref_mazda.py, imported read-only by path) against
the WP2a plant family (plant/plant_model.py, read-only), plus unit conversions, the stock output stage model, extra
bound members and the bicycle model used by the fault analysis.

Signal chain per 4 ms tick (one cave call per tick, lkas_step always on the output path while steering):
  plant (theta, w, bar torque)  -> optional sensor delay (ticks) -> quantise:
      m_rel = m_abs = -round(16 theta)          (motor angle, 1/16 deg, native m-sign; reference latched at 0)
      motor_w = -round(w / 0.1245)               (motor speed, m-sign)
      sas16 = 1.6 * round(10 theta_wheel)        (0x082 path, 0.1 deg, op sign, 2 ticks late)
      drv_raw = -round(25.6 * ts) or 0           (driver torque LPF word, m-sign; 0 = hands off, the default)
  -> AngleRef.tick() with a 100 Hz 0x243 frame on ticks t % 5 in (0, 2)
  -> stock output stage: fb = rtz(G * rtz(fade * slot, 10), 10); clamp to the speed table; clamp +-0x8A0
  -> u = -0.7217 fb (0x241 LKAS_EFFECTIVE DBC counts, +u raises the op angle) -> optional transport delay (ticks)
  -> plant.step(u, 0, v, 4 ms)  (the plant splits into <= 1 ms sub-steps itself; ZOH over the tick)
"""
import dataclasses
import math
import os
import sys

sys.dont_write_bytecode = True       # never write __pycache__ into spec/ or plant/
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
for sub in ("spec", "plant"):
  p = os.path.join(ROOT, sub)
  if p not in sys.path:
    sys.path.insert(0, p)

import numpy as np  # noqa: E402

import angle_ref_mazda as A  # noqa: E402
import consts as C  # noqa: E402
import plant_model as PM  # noqa: E402

TICK = C.TICK_S
COUNTS_PER_UNIT = 0.7217          # 0x241 counts per internal output unit [emulated, bench]
RATE_LSB = 0.1245                 # deg/s per motor-speed unit [read + fitted]
ANGLE_LSB = 1.0 / 16.0
LIM_KMH = np.array([10, 20, 30, 40, 50, 60, 80, 100, 120], float)
LIM_UNITS = np.array([1724, 1724, 1552, 1379, 862, 862, 862, 862, 862], float)   # [read] ROM 0x5665A / 0x5666C
STOCK_SLEW_COUNTS_S = 169490 / 32768 / TICK * COUNTS_PER_UNIT                     # 933 counts/s [read]

V_NODES = PM.V_NODES


# ---------------------------------------------------------------------------------------------------------------------
# Units of the loop gains (spec Q16 integers <-> physical)
#   kp  counts/deg          = 0.7217 * 160 * (KPI/65536) * (KPO/65536)
#   kd  counts/(deg/s)      = 0.7217 / 0.1245 * (KPI/65536)
#   ki  counts/(deg s)      = 0.7217 * 160 * (KI/65536) / 0.004
#   kpo 1/s (deg/s per deg) = 160 * 0.1245 * (KPO/65536)
KD_PER_KPI = COUNTS_PER_UNIT / RATE_LSB / 65536
KPO_PER_Q16 = 160 * RATE_LSB / 65536
KI_PER_Q16 = COUNTS_PER_UNIT * 160 / 65536 / TICK


def phys_gains(kpo_q16, kpi_q16, ki_q16, kff_q16=65536):
  kd = kpi_q16 * KD_PER_KPI
  wo = kpo_q16 * KPO_PER_Q16
  return dict(kp=kd * wo, kd=kd, ki=ki_q16 * KI_PER_Q16, wo=wo, kff=kff_q16 / 65536)


def q16_gains(kd, wo, ki):
  """Physical (kd counts per deg/s, outer bandwidth wo 1/s, ki counts/(deg s)) -> (kpo_q16, kpi_q16, ki_q16)."""
  return round(wo / KPO_PER_Q16), round(kd / KD_PER_KPI), round(ki / KI_PER_Q16)


def v_raw_of(v_mps):
  return int(round(v_mps * 3.6 * 2))


def limit_units(v_mps):
  return float(np.interp(v_mps * 3.6, LIM_KMH, LIM_UNITS))


def authority_counts(v_mps):
  return limit_units(v_mps) * COUNTS_PER_UNIT


def stock_output(slot, G, v_mps, fade=0x400):
  """lkas_output on the slot alone (main term and damping term 0 in angle mode): q10(G q10(fade slot)), speed table,
  +-0x8A0 [read + emulated, spec REPORT]. Returns 0xFFF85038 units."""
  fb = A.rtz(G * A.rtz(fade * slot, 10), 10)
  lim = int(limit_units(v_mps))
  fb = max(-lim, min(lim, fb))
  return max(-C.STOCK_OUT_CLAMP, min(C.STOCK_OUT_CLAMP, fb))


# ---------------------------------------------------------------------------------------------------------------------
# Plant members: the 13 of family() plus explicit bound members built from the same classes (no plant/ edits)
def _const(x):
  return tuple([x] * len(V_NODES))


def extra_members():
  """bound05:    1-DOF, rate gain 0.5 deg/s per count at every frequency (c = 2.0), the plant report's conservative
                 bound; smallest fitted stiffness (high_gain k), lowest friction, delay 36 ms.
     bound05_J:  bound05 with the largest inertia the data cannot exclude (J 0.14): adds a lightly damped mode.
     excess119:  high_gain with c / 1.19: the measured 3-4 Hz excess (+19 %) applied to the highest-gain member at
                 every speed and frequency (conservative: the excess was seen only at 3-4 Hz, 6-15 m/s)."""
  hg = PM.MEMBERS["high_gain"]
  out = {}
  out["bound05"] = PM.ColumnPlant(PM.PlantParams(name="bound05", J=_const(0.0002), c=_const(2.0), k=hg["k"], Fc=hg["Fc"],
                                                 Fs=hg["Fs"], wc=hg["wc"], delay_s=0.036))
  out["bound05_J"] = PM.ColumnPlant(PM.PlantParams(name="bound05_J", J=_const(0.14), c=_const(2.0), k=hg["k"], Fc=hg["Fc"],
                                                   Fs=hg["Fs"], wc=hg["wc"], delay_s=0.036))
  d = dict(hg)
  d["c"] = tuple(x / 1.19 for x in hg["c"])
  out["excess119"] = PM.ColumnPlant(PM.PlantParams(name="excess119", **d))
  # light: deliberately lighter than anything fitted (coordinator input, Honda lesson): two_mass_worst with the column
  # damping at the 0.5 deg/s-per-count bound (c 2.0), wheel inertia x 0.25 (wheel mode ~20 Hz instead of 10) and bar
  # damping x 0.5. Nothing in the data supports or excludes it; it probes the region above 10 Hz.
  tw = PM.MEMBERS_2M["two_mass_worst"]
  d = dict(tw)
  d["c"] = _const(2.0)
  d["jw"] = tuple(x * 0.25 for x in tw["jw"])
  d["cb"] = tuple(x * 0.5 * 0.5 for x in tw["cb"])   # zeta halves: cb scales with sqrt(jw) x 0.5
  out["light"] = PM.TwoMassPlant(PM.TwoMassParams(name="light", **d))
  return out


def all_members():
  fam = PM.family()
  fam.update(extra_members())
  return fam


def make_member(name):
  return all_members()[name]


MEMBER_NAMES = list(PM.MEMBERS) + list(PM.MEMBERS_2M) + ["bound05", "bound05_J", "excess119", "light"]
STABILITY_SET = ["high_gain", "worst", "low_damping", "two_mass_peak", "two_mass_worst", "bound05", "bound05_J", "excess119", "light"]


# ---------------------------------------------------------------------------------------------------------------------
# Calibration blob
def cal_blob(overrides=None):
  cal = C.cal_values(overrides or {})
  C.validate_cal(cal)
  return C.serialise_cal(cal)


# ---------------------------------------------------------------------------------------------------------------------
class Loop:
  """Closed loop: integer spec + plant + stock output stage. Everything per tick, deterministic.

  target(t) -> deg (op sign); sent as a DRIVE frame on the 100 Hz pattern from t >= t_engage (STANDBY before).
  Options: sensor_delay (ticks of plant state before the cave sees it), act_delay (ticks after the output stage),
  flip_feedback (negative control / sensor fault: True or 'both', 'angle', 'rate' sign flipped AFTER the reference latch), drv_mode
  ('off' = hands off, 0; 'bar' = the member's modelled bar torque), slot_override(t, slot_prev) -> slot or None
  (fault injection after the cave)."""

  def __init__(self, member, v_mps, cal=None, G=344, sensor_delay=0, act_delay=0, drv_mode="bar", theta0=0.0,
               flip_feedback=False, quant=True, t_engage=0.2, bias_counts=0.0, ref_cls=None):
    self.plant = make_member(member) if isinstance(member, str) else member
    if bias_counts:
      self.plant.p = dataclasses.replace(self.plant.p, bias=bias_counts)
    self.plant.reset(theta0, 0.0)
    self.v = v_mps
    self.v_raw = v_raw_of(v_mps)
    self.G = G
    self.ref = (ref_cls or A.AngleRef)(cal_blob=cal_blob(cal))
    self.inp = A.default_inputs()
    self.inp.update(speed_raw=self.v_raw, G=G)
    self.sensor_delay, self.act_delay = sensor_delay, act_delay
    self.drv_mode = drv_mode
    self.flip = flip_feedback
    self.quant = quant
    self.t_engage = t_engage
    self.k = 0
    self.ctr = 0
    self.standby_sent = False
    self.sbuf = [(theta0, 0.0, 0.0, theta0)] * (sensor_delay + 1)
    self.sasbuf = [theta0] * 3
    self.ubuf = [0.0] * (act_delay + 1)
    self.u = 0.0
    self.slot = 0

  def _frame(self, tgt_deg, t):
    if self.k % 5 not in (0, 2):
      return None
    self.ctr = (self.ctr + 1) & 0xF
    tgt = max(C.TARGET_MIN, min(C.TARGET_MAX, int(round(tgt_deg * 10))))
    if t < self.t_engage or not self.standby_sent:
      self.standby_sent = t >= self.t_engage - 0.05
      return A.angle_frame(self.ctr, C.MODE_STANDBY, tgt)
    return A.angle_frame(self.ctr, C.MODE_DRIVE, tgt)

  def run(self, T, target, slot_override=None, record=True, dist=None):
    """dist(t) -> counts: equivalent input load disturbance added to u at the plant input (not seen by the cave)."""
    n = int(round(T / TICK))
    rec = {k: np.zeros(n) for k in ("t", "target", "theta", "w", "u", "slot", "reason", "gauth", "ts", "i", "r", "rl", "gl", "latch")} if record else None
    for _ in range(n):
      t = self.k * TICK
      th_s, w_s, ts_s, thw_s = self.sbuf[0]
      if self.quant:
        m16 = -int(round(th_s * 16))
        mw = -int(round(w_s / RATE_LSB))
      else:
        m16, mw = -int(th_s * 16), -int(w_s / RATE_LSB)
      if self.flip and self.ref.st("ref_latched"):
        if self.flip in (True, "both", "angle"):
          m16 = -m16
        if self.flip in (True, "both", "rate"):
          mw = -mw
      mw = max(-32767, min(32767, mw))
      sas_deg = self.sasbuf[0]
      sas16 = int(round(round(sas_deg * 10) * 1.6))
      drv = 0 if self.drv_mode == "off" else max(-32767, min(32767, -int(round(25.6 * ts_s))))
      tg = float(target(t))
      inp = dict(self.inp)
      inp.update(frame=self._frame(tg, t), m_rel=m16, m_abs=m16, sas16=sas16, motor_w=mw, drv_raw=drv, slot_entry=0)
      out = self.ref.tick(inp)
      slot = out["slot"] if out.get("called") else 0
      if slot_override is not None:
        so = slot_override(t, self.slot)
        if so is not None:
          slot = so
      self.slot = slot
      fb = stock_output(slot, self.G, self.v)
      u = -COUNTS_PER_UNIT * fb
      self.ubuf.append(u)
      ua = self.ubuf.pop(0)
      self.u = ua
      th, w = self.plant.step(ua + (dist(t) if dist is not None else 0.0), 0.0, self.v, TICK)
      ts = getattr(self.plant, "torque_sensor_counts", 0.0)
      thw = th + (getattr(self.plant, "x", 0.0) if hasattr(self.plant, "x") else 0.0)
      self.sbuf.append((th, w, ts, thw))
      self.sbuf.pop(0)
      self.sasbuf.append(thw)
      self.sasbuf.pop(0)
      if record:
        rec["t"][_] = t
        rec["target"][_] = tg
        rec["theta"][_] = th
        rec["w"][_] = w
        rec["u"][_] = ua
        rec["slot"][_] = slot
        rec["reason"][_] = out.get("reason", -1) if out.get("called") else -1
        rec["gauth"][_] = self.ref.st("g_auth") / 65536
        rec["gl"][_] = self.ref.st("gl") / 65536
        rec["latch"][_] = self.ref.st("law_latched")
        rec["ts"][_] = ts
        rec["i"][_] = self.ref.st("i_q16") / 65536
        rec["r"][_] = self.ref.st("r_q8") / 256 / 160
        rec["rl"][_] = 1.0 if (out.get("called") and self.ref.st("sat_last")) else 0.0
      self.k += 1
    return rec


# ---------------------------------------------------------------------------------------------------------------------
# Vehicle: steady-state bicycle model (opendbc VehicleModel, MAZDA_CX5_2022)
#   curvature kappa = (theta_sw / SR) [rad] / (L (1 - sf v^2))       sf = spec consts.SLIP_FACTOR (< 0: understeer)
#   lateral acceleration a_y = v^2 kappa;  heading psi' = v kappa;  lateral displacement y' = v sin(psi) ~ v psi
# No yaw / sideslip lag: the car is assumed to follow the steady-state curvature of the instantaneous wheel angle,
# which over-states the early response (conservative for the fault tables).
def curvature(theta_sw_deg, v):
  return math.radians(theta_sw_deg) / C.STEER_RATIO / (C.WHEELBASE * (1.0 - C.SLIP_FACTOR * v * v))


def lateral(theta_sw_deg_series, v, dt=TICK):
  """Arrays: a_y (m/s^2) and lateral displacement y (m) of the car path relative to the path at theta(0)."""
  th = np.asarray(theta_sw_deg_series) - theta_sw_deg_series[0]
  kap = np.radians(th) / C.STEER_RATIO / (C.WHEELBASE * (1.0 - C.SLIP_FACTOR * v * v))
  ay = v * v * kap
  psi = np.cumsum(v * kap) * dt
  y = np.cumsum(v * np.sin(psi)) * dt
  return ay, y
