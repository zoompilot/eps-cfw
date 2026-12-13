"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Revision 2.6.0 (trial: control/r8_trial), restated for 2.6.2 (control/wopf_2026-12-08): the R8 loop-law properties,
checked on every steering tick and every reset_loop of a run, for the spec (tests/test_rev26.py) and for each 2.6
negative control (negative_controls.detect_r8).

  (R1) |I| <= min(i_max(v), dlim) after every steering tick, dlim = min(d_max, stock limit, A(v)) of that tick
       (authority ramp, law dips and latch included);
  (R2) the integrator never moves outward while D is past the limit: d > dlim => I_after <= I_before and
       d < -dlim => I_after >= I_before;
  (R3) with FLAG_WOP_LPF clear, the loop's w_op is -MOTOR_W of this tick (raw);
  (R4) with FLAG_WOP_LPF set, the loop's w_op is -round_half_away(sum WOP_FIR_W[k] x x[k] / 64), x[0] = this tick's
       MOTOR_W and x[1..11] = wop_h0..wop_h10 at entry, computed here with exact rationals (revision 2.6.2; 2.6.0-2.6.1:
       wop_f_after == wop_f_before + rtz(w_op - wop_f_before, 2));
  (R5) after every reset_loop every history word equals this call's MOTOR_W read (primed; 2.6.0-2.6.1: wop_f == 0),
       and the first steering tick after it (same call) has w_op == -MOTOR_W exactly, flag set or clear;
  (R6) one tick's outward integrator step is at most ki(v) x E_INT_SAT (and i_step_max): |I_after| > |I_before| =>
       |I_after - I_before| <= min(ki(v) x 160, i_step_max);
  (R7) finite memory: after every steering tick (flag set or clear) the history is exactly the last WOP_NH reads of
       the steering ticks since the last reset_loop, newest first, padded with the reset's read; so a read is in the
       block for WOP_NH calls and gone after that. Every s16 is a valid history value: check_wop_any_value pokes
       every word to -32768 / +32767 while steering and the next call steers with w_op = +32768 / -32767 (no
       STATE_FAULT; 2.6.0-2.6.1: a wop_f outside +-WOP_F_BOUND was refused).
"""
import math
import os
import random
import sys
from fractions import Fraction

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.dirname(HERE))

import angle_ref_mazda as A  # noqa: E402
import consts as C  # noqa: E402
import scenarios as S  # noqa: E402

R8_CALS = {
  "r8": "cal_target_r8",
  "r8_clear": ["cal_target_r8", {"flags": 0}],
  "r8_wind": ["cal_target_r8", {"ki_q16": [2000] * C.N_SPD, "i_step_max_q16": 2 * C.Q16}],
  "r8_fastki": ["cal_target_r8", {"ki_q16": [4000] * C.N_SPD, "i_step_max_q16": 32 * C.Q16}],
  "r5": "cal_target_r5",
  "fb0": "cal_target_fb0",
}


def fir_ref(x):
  """-round_half_away(sum WOP_FIR_W[k] x x[k] / 2^WOP_FIR_SHIFT) with exact rationals (independent of the spec's rtz)."""
  q = Fraction(sum(w * v for w, v in zip(C.WOP_FIR_W, x)), 1 << C.WOP_FIR_SHIFT)
  r = math.floor(abs(q) + Fraction(1, 2))
  return -r if q >= 0 else r


def hist(ref):
  return [ref.st(f"wop_h{k}") for k in range(C.WOP_NH)]


def probe_cls(cls):
  """cls with the R1-R7 checks wrapped around stage_loop / reset_loop (raises AssertionError)."""

  class Probe(cls):
    n_checked = 0
    n_first = 0         # first steering ticks after a prime (R5 second part)
    n_reset = 0

    def reset_loop(self, theta_a):
      super().reset_loop(theta_a)
      m = self.rd(C.MOTOR_W, "s16")
      assert hist(self) == [m] * C.WOP_NH, f"R5 history after reset_loop {hist(self)} != primed {m}"
      self._model = [m] * C.WOP_NH
      self._reset_snap = self._snap
      Probe.n_reset += 1

    def stage_loop(self, theta_a, v_raw):
      i0, h0 = self.st("i_q16"), hist(self)
      m = self.rd(C.MOTOR_W, "s16")
      first = getattr(self, "_reset_snap", None) is self._snap
      self._wop = None      # set by stage_wop; a law that never runs it fails R3 / R4 below
      out = super().stage_loop(theta_a, v_raw)
      d, dl, i1, h1 = self.st("d_pre"), self._dlim, self.st("i_q16"), hist(self)
      imx = self.interp("i_max_q16", v_raw)
      assert abs(i1) <= min(imx, dl << 16), f"R1 |I| {i1} > min(i_max {imx}, dlim {dl} << 16)"
      bound = min(imx, dl << 16)
      if d > dl:     # (a clamp that lifts a negative I to -bound is inward for |I| and allowed)
        assert i1 <= i0 or (i0 < -bound and i1 == -bound), f"R2 I moved out ({i0} -> {i1}) with d {d} > dlim {dl}"
      if d < -dl:
        assert i1 >= i0 or (i0 > bound and i1 == bound), f"R2 I moved out ({i0} -> {i1}) with d {d} < -dlim {dl}"
      if self.flags() & C.FLAG_WOP_LPF:
        want = fir_ref([m] + h0)
        assert self._wop == want, f"R4 FIR {[m] + h0} -> {self._wop}, want {want}"
      else:
        assert self._wop == -m, f"R3 w_op {self._wop} != -MOTOR_W {-m} with the flag clear"
      if first:
        assert self._wop == -m, f"R5 first steering tick after the prime: w_op {self._wop} != {-m}"
        Probe.n_first += 1
      if abs(i1) > abs(i0):
        step = min(self.interp("ki_q16", v_raw) * C.E_INT_SAT, self.cal.s32("i_step_max_q16"))
        assert abs(i1 - i0) <= step, f"R6 step {i1 - i0} > {step}"
      model = getattr(self, "_model", None)
      if model is not None:
        self._model = [m] + model[:-1]
        assert h1 == self._model, f"R7 history {h1} != last reads {self._model}"
      Probe.n_checked += 1
      return out

  Probe.__name__ = "Probe" + cls.__name__
  return Probe


def r8_sequence(rng, n):
  """Steering-heavy random inputs: reference latched with a still wheel, STANDBY, then DRIVE with a random-walk target
  (panda-legal steps, occasional big moves that saturate D both ways), wheel angle integrated from a random motor speed
  (noise, bursts to +-300 deg/s, sign flips), driver torque in the law's soft band and above it, speed changes across
  the knots (stock limit and i_max cross), STANDBY / stock exits / invalid SAS (reset_loop mid-motion), a corrupted
  stock-limit word now and then."""
  out = []
  ctr = 0
  th = rng.randint(-800, 800)
  tgt = -th * 10 // 16
  spd = rng.choice([20, 40, 80, 100, 140, 216, 260])
  w = 0
  goal = tgt
  for t in range(n):
    inp = A.default_inputs()
    if t >= 60:
      if rng.random() < 0.03:
        w = rng.choice([0, rng.randint(-800, 800), rng.randint(-2400, 2400)])
      w = max(-2400, min(2400, w + rng.randint(-40, 40)))
    wn = w + (rng.randint(-7, 7) if t >= 60 else 0)
    th = max(-7000, min(7000, th + round(wn * 0.1245 * 0.004 * 16)))
    if rng.random() < 0.01:
      spd = max(0, min(300, spd + rng.choice([-40, -20, 20, 40])))
    spd = max(0, min(300, spd + rng.choice([0, 0, 0, -1, 1])))
    drv = 0
    r = rng.random()
    if r < 0.05:
      drv = rng.choice([1, -1]) * rng.randint(300, 700)
    elif r < 0.06:
      drv = rng.choice([1, -1]) * rng.randint(700, 1200)
    inp.update(speed_raw=spd, m_rel=th, m_abs=th, sas16=-(th - round(wn * 0.1245 * 0.020 * 16)), motor_w=wn,
               drv_raw=drv)
    if rng.random() < 0.004:
      inp["lk_state"] = 4
    if rng.random() < 0.004:
      inp["sas_invalid"] = 1
    if rng.random() < 0.01:
      inp["stock_lim"] = rng.choice([0, -1, 1725, 2208, rng.randint(1, 1724)])
    if rng.random() < 0.01:
      goal = rng.randint(-4000, 4000)
    elif rng.random() < 0.05:
      goal = -th * 10 // 16 + rng.randint(-200, 200)
    fr = None
    if t % 5 in (0, 2):
      ctr = (ctr + 1) & 0xF
      tgt += max(-4, min(4, goal - tgt))
      mode = C.MODE_STANDBY if t < 40 or rng.random() < 0.004 else C.MODE_DRIVE
      fr = A.angle_frame(ctr, mode, tgt)
    inp["frame"] = fr
    out.append(inp)
  return out


def run_props(cls, cal_name, rng, n):
  """Run r8_sequence through probe_cls(cls) on calibration cal_name. Returns the number of steering ticks checked."""
  P = probe_cls(cls)
  P.n_checked = 0
  ref = S.make_ref(P, cal_overrides=R8_CALS[cal_name])
  for inp in r8_sequence(rng, n):
    ref.tick(dict(inp))
  return P.n_checked


def check_wop_any_value(cls):
  """R7: every s16 is a valid history value. While steering on cal_target_r8 (flag set), every history word poked to
  -32768 with MOTOR_W -32768: the next call steers (no STATE_FAULT) with w_op +32768 (S = -2^21); then every word
  poked to +32767 with MOTOR_W +32767: w_op -32767. Returns True if both hold."""
  from helpers import Rig
  r = Rig(cls, cal_blob=S.cal_blob("cal_target_r8"), speed_raw=140)
  r.arm_and_drive(120, tgt=0)
  assert r.last["reason"] == C.R_STEERING
  ok = True
  for v, want in ((-32768, 32768), (32767, -32767)):
    for k in range(C.WOP_NH):
      r.ref.set(f"wop_h{k}", v)
    o = r.drive(0, motor_w=v)
    ok = ok and o["reason"] == C.R_STEERING and getattr(r.ref, "_wop", None) == want
  return ok


def seeds(n, base):
  return [random.Random(base + i) for i in range(n)]
