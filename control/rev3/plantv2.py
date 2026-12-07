"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

rev3 plant family v2: one-mass column with speed-scheduled stiffness, presliding (Dahl) plus a rate-saturating
friction, viscous damping, an optional lagged share of the restoring torque (aligning moment that lags the angle,
or leads it when ka < 0), an input delay and road inputs (per-chunk bias, bank torque from roll).
Units as plant/plant_model.py: angle deg (0x086 angle 1), rate deg/s, torque 0x241 LKAS_EFFECTIVE counts, +u raises
the angle.

    J w' = u(t - d) + b + kbank roll - [ (k - ka) theta + ka xa ] - c w - sigma z - Fr tanh(w / wr) + G_d tau_d
    tau_a xa' = theta - xa                  (static stiffness k; high-frequency stiffness k - ka)
    z' = w (1 - sigma z sgn(w) / Fc)        (Dahl: presliding spring sigma, sliding level Fc)

Integration: semi-implicit Euler per <= 1 ms sub-step (stiffness, Dahl spring, damping and the local friction slope
implicit), as plant_model.TwoMassPlant.
simv(): the same equations vectorised over chunks, for fitting and prediction on the 12 ms log grid.
PlantV2: same interface as plant_model.ColumnPlant (step(u, tau_d, v, dt), .theta, .w, .torque_sensor_counts, .p),
so the rev2 closed-loop harness drives it unchanged.
"""
import math
from dataclasses import dataclass

import numpy as np

V_NODES = (1.5, 4.5, 8.0, 12.5, 17.5, 22.5, 27.5, 37.5)
MAX_SUBSTEP = 0.001
PNAMES = ("J", "k", "c", "sigma", "Fc", "Fr", "wr", "ka", "tau_a")


def interp(v, ys):
  return float(np.interp(v, V_NODES, ys))


@dataclass(frozen=True)
class V2Params:
  name: str
  J: tuple
  k: tuple
  c: tuple
  sigma: tuple
  Fc: tuple
  Fr: tuple
  wr: tuple
  ka: tuple
  tau_a: tuple
  delay_s: float = 0.0
  kbank: float = 0.0          # counts per rad of road roll (sign: + = a bank that helps a left turn)
  G_d: float = 30.0           # LKAS counts per driver-torque count: PLACEHOLDER, as plant_model (not fitted)
  bias: float = 0.0
  c_extra: float = 0.0        # added damping (harness: implicit hand damping)
  note: str = ""


def at(p, v):
  return {n: interp(v, getattr(p, n)) for n in PNAMES}


class PlantV2:
  def __init__(self, params, theta0=0.0, rate0=0.0):
    self.p = params
    self.reset(theta0, rate0)

  @property
  def angle_deg(self):
    return self.theta

  @property
  def rate_deg_s(self):
    return self.w

  def reset(self, theta0=0.0, rate0=0.0):
    self.theta = float(theta0)
    self.w = float(rate0)
    self.z = 0.0
    self.xa = float(theta0)
    self.torque_sensor_counts = 0.0
    self._buf = []
    self._t = 0.0
    self.road = 0.0              # extra road torque (counts), e.g. bank, set by the harness

  def _delayed(self, u):
    d = self.p.delay_s
    if d <= 0:
      return u
    self._buf.append((self._t, u))
    while len(self._buf) > 1 and self._buf[1][0] <= self._t - d + 1e-12:
      self._buf.pop(0)
    return self._buf[0][1]

  def step(self, u_counts, driver_torque_counts, v_mps, dt):
    p = self.p
    if getattr(self, "_qv", None) != (v_mps, id(p)):
      self._q, self._qv = at(p, v_mps), (v_mps, id(p))
    q = self._q
    J, k, c = q["J"], q["k"], q["c"] + p.c_extra
    sg, Fc, Fr, wr, ka, ta = q["sigma"], max(q["Fc"], 1e-6), q["Fr"], max(q["wr"], 1e-6), q["ka"], q["tau_a"]
    tau = float(driver_torque_counts)
    self.torque_sensor_counts = tau
    n = max(1, int(math.ceil(dt / MAX_SUBSTEP - 1e-9)))
    h = dt / n
    for _ in range(n):
      ud = self._delayed(float(u_counts))
      self._t += h
      w = self.w
      th = self.theta
      km = k - ka if ta > 0 else k
      xa_term = ka * self.xa if ta > 0 else 0.0
      tw = math.tanh(w / wr)
      sr = Fr / wr * (1.0 - tw * tw)
      rhs = J * w / h + ud + p.bias + self.road + p.G_d * tau - km * th - xa_term - sg * self.z - Fr * tw + sr * w
      wn = rhs / (J / h + (km + sg) * h + c + sr)
      if sg > 0:
        self.z = (self.z + h * wn) / (1.0 + h * abs(wn) * sg / Fc)
      self.theta = th + h * wn
      self.w = wn
      if ta > 0:
        self.xa = (self.xa + h / ta * self.theta) / (1.0 + h / ta)
    return self.theta, self.w

  def static_gain(self, v):
    return 1.0 / interp(v, self.p.k)


def simv(U, TH0, W0, B, P, dt_data=0.012, sub=12, delay=0.0, roll=None, kbank=0.0, z0=None, n_out=None):
  """Vectorised simulation over chunks. U: (N, L) logged u at dt_data; P: dict of scalars (PNAMES); B: (N,) bias.
  Returns theta (N, L) on the data grid (sample i = state at i * dt_data). Input u is linearly interpolated onto the
  sub-steps and delayed by `delay` s (held at U[:, 0] before the start)."""
  N, Lh = U.shape
  if n_out is not None:
    Lh = min(Lh, n_out)
  h = dt_data / sub
  J, k, c = P["J"], P["k"], P["c"]
  sg, Fc, Fr, wr = P.get("sigma", 0.0), max(P.get("Fc", 1.0), 1e-6), P.get("Fr", 0.0), max(P.get("wr", 1.0), 1e-6)
  ka, ta = P.get("ka", 0.0), P.get("tau_a", 0.0)
  km = k - ka if ta > 0 else k
  th = TH0.astype(float).copy()
  w = W0.astype(float).copy()
  xa = th.copy()
  z = np.clip(np.tanh(w / 1.0), -1, 1) * Fc / max(sg, 1e-9) * 0.0 if z0 is None else z0.copy()
  if sg > 0 and z0 is None:
    z = np.sign(w) * np.minimum(np.abs(w) / 1.0, 1.0) * Fc / sg      # sliding at the logged initial rate
  out = np.empty((N, Lh))
  ts_data = np.arange(U.shape[1]) * dt_data
  for i in range(Lh):
    out[:, i] = th
    if i == Lh - 1:
      break
    for s in range(sub):
      t = (i + s / sub) * dt_data - delay
      if t <= 0:
        us = U[:, 0]
      else:
        j = int(t / dt_data)
        f = t / dt_data - j
        us = U[:, j] * (1 - f) + U[:, min(j + 1, U.shape[1] - 1)] * f
      if roll is not None and kbank:
        us = us + kbank * roll[:, i]
      tw = np.tanh(w / wr)
      sr = Fr / wr * (1.0 - tw * tw)
      rhs = J * w / h + us + B - km * th - (ka * xa if ta > 0 else 0.0) - sg * z - Fr * tw + sr * w
      wn = rhs / (J / h + (km + sg) * h + c + sr)
      if sg > 0:
        z = (z + h * wn) / (1.0 + h * np.abs(wn) * sg / Fc)
      th = th + h * wn
      w = wn
      if ta > 0:
        xa = (xa + h / ta * th) / (1.0 + h / ta)
  return out


def predict(U, TH, W, P, delay=0.0, nw=None, sub=12, gn=3):
  """plant_k's arbiter rule: one bias per chunk fitted on the first 0.5 s only (Gauss-Newton on the first 0.5 s),
  then a free run over the whole chunk. Returns simulated theta (N, L) and the bias."""
  dt = 0.012
  nw = nw or int(0.5 / dt)
  B = (P["k"] * TH[:, :nw] - U[:, :nw]).mean(1)
  for _ in range(gn):
    both = simv(np.concatenate([U, U]), np.concatenate([TH[:, 0], TH[:, 0]]), np.concatenate([W[:, 0], W[:, 0]]),
                np.concatenate([B, B + 5.0]), P, sub=sub, delay=delay, n_out=nw)
    a, b2 = both[:len(U)], both[len(U):]
    s = (b2 - a) / 5.0
    num = ((TH[:, :nw] - a) * s).sum(1)
    den = (s * s).sum(1) + 1e-9
    B = B + np.clip(num / den, -400, 400)
  th = simv(U, TH[:, 0], W[:, 0], B, P, sub=sub, delay=delay)
  return th, B
