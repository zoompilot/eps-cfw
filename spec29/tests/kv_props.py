"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Revision 2.6.1: properties of the kv target-rate feed-forward, checked on every steering tick of a run, for the spec
(tests/test_rev261.py) and for each kv negative control (negative_controls.detect_kv).

  (V1) the term equals an independent integer form of the rule: s = sign(kv(v) x v_q8), |t| = min(|kv(v) x v_q8| >> 16,
       kv_sat), t = s x |t| (rounding toward zero, symmetric saturation), with kv(v) the gain interpolation of kv_q16
       and v_q8 this tick's shaped rate (after stage_shaper); |t| <= kv_sat;
  (V2) it enters D after the FF cap: the feed-forward returned is the capped ks/kf part plus the term, and the capped
       part alone respects F(v);
  (V3) v_q8 is 0 after every reset_loop and at the end of every latched tick (so the term cannot carry a rate across
       an engage or a latch), and on the first steering tick after a reset |t| <= kv(v) x shaper_acc_max >> 16;
  (V4) on every called tick whose output gain is 0 (latched, law gain 0, authority 0) or that does not steer, the
       slot and the shaper state do not depend on the term: a twin with the term forced to 0, started from the same
       state, writes the same slot and the same r_q8 / v_q8 (ticks.py-style twin per tick);
  (V5) odd symmetry: the mirrored input sequence gives the mirrored slot and term on every tick;
  (V6) revision 2.6.3: the returned feed-forward is the capped part plus the term saturated to +-A(v)
       (interp_floor(auth_d)), so |FF| <= A(v) on every steering tick (the plain sum inside rev262compat.law262).
"""
import copy
import os
import random
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.dirname(HERE))

import angle_ref_mazda as A  # noqa: E402
import consts as C  # noqa: E402
import r8_props as RP  # noqa: E402
import scenarios as S  # noqa: E402

KV_FFCAP_600, KV_FFCAP_3 = S.KV_FFCAP_600, S.KV_FFCAP_3     # revision 2.6.2 (scenarios.py)
KV_CALS = {
  "r8k": "cal_target_r8k",
  "r8kx": "cal_target_r8kx",
  "kvmax": ["cal_target_r8k", {"kv_q16": [C.KV_MAX_Q16] * C.N_SPD, "kv_sat": C.KV_SAT_MAX, "ffcap_d": KV_FFCAP_600}],
  "kvknots": ["cal_target_r8k", {"kv_q16": [1000, 2500, 4000, 5500, 7000, 8000], "kv_sat": 600, "ffcap_d": KV_FFCAP_600}],
  "kvround": ["cal_target_r8k", {"kv_q16": [1, 3, 7, 1001, 3001, 7999], "kv_sat": 3, "ffcap_d": KV_FFCAP_3}],
  "kvsat0": ["cal_target_r8k", {"kv_q16": [C.KV_MAX_Q16] * C.N_SPD, "kv_sat": 0}],
  "kvnocap": ["cal_target_r8k", {"flags": C.FLAG_WOP_LPF}],
}


def kv_independent(kv, v, sat):
  p = kv * v
  m = min(abs(p) >> 16, sat)
  return -m if p < 0 else m


def probe_cls(cls):
  """cls with V1-V3 wrapped around stage_ff / reset_loop / stage_law (raises AssertionError)."""

  class Probe(cls):
    n_checked = 0
    first_after_reset = False

    def reset_loop(self, theta_a):
      super().reset_loop(theta_a)
      assert self.st("v_q8") == 0, "V3 v_q8 after reset_loop"
      self.first_after_reset = True

    def stage_law(self, theta_a):
      g = super().stage_law(theta_a)
      if self.st("law_latched"):
        assert self.st("v_q8") == 0, "V3 v_q8 at the end of a latched tick"
      return g

    def stage_ff(self, v_raw):
      out = super().stage_ff(v_raw)
      kvv = self.interp("kv_q16", v_raw)
      sat = self.cal.s32("kv_sat")
      t = getattr(self, "_kv", None)
      want = kv_independent(kvv, self.st("v_q8"), sat)
      assert t == want, f"V1 term {t} != {want} (kv {kvv}, v {self.st('v_q8')}, sat {sat})"
      assert abs(t) <= sat, "V1 bound"
      cap = self.ff_cap(v_raw)
      assert cap is None or abs(self._ff) <= cap, "V2 capped part above F(v)"
      # revision 2.6.3 (V6): then the sum is saturated to +-A(v); with the clamp off (rev262compat) it is the sum
      import rev262compat as R262
      a_v = self.interp_floor("auth_d", v_raw)
      want_out = self._ff + t if R262.ACTIVE else max(-a_v, min(a_v, self._ff + t))
      assert out == want_out, f"V2/V6 feed-forward {out} != clamp(capped {self._ff} + term {t}, A {a_v})"
      assert R262.ACTIVE or abs(out) <= a_v, "V6 |FF| above A(v)"
      if self.first_after_reset:
        assert abs(t) <= (kvv * self.cal.s32("shaper_acc_max_q8")) >> 16, "V3 first tick after a reset"
      self.first_after_reset = False
      Probe.n_checked += 1
      return out

  Probe.__name__ = "KvProbe" + cls.__name__
  return Probe


def run_props(cls, cal_name, rng, n, inputs=None):
  """r8_props.r8_sequence (or the fixed list inputs) through probe_cls(cls) on KV_CALS[cal_name]. Returns the
  steering ticks checked."""
  P = probe_cls(cls)
  P.n_checked = 0
  ref = S.make_ref(P, cal_overrides=KV_CALS[cal_name])
  for inp in (inputs if inputs is not None else RP.r8_sequence(rng, n)):
    ref.tick(dict(inp))
  return P.n_checked


def twin_zero_gain(cls, cal_name, rng, n, inputs=None):
  """V4: at every tick, a twin of the reference (same state, same calibration block) whose kv term is forced to 0
  runs the same input; on ticks where the reference's output gain was 0 or it did not steer, both must write the same
  slot and leave the same r_q8 / v_q8. inputs: a fixed input list instead of r8_sequence(rng, n). Returns the ticks
  compared, of which latched, law-zero, and law-zero with the term nonzero."""
  ref = S.make_ref(cls, cal_overrides=KV_CALS[cal_name])
  no_kv = type("NoKv" + cls.__name__, (cls,), {"kv_term": lambda self, v_raw: 0})
  stats = {"compared": 0, "latched": 0, "auth_zero": 0, "kv_nonzero": 0}
  for inp in (inputs if inputs is not None else RP.r8_sequence(rng, n)):
    twin = no_kv(cal_blob=bytes(ref.cal.blob))
    twin.mem = copy.deepcopy(ref.mem)
    twin._main_tick, twin._t0 = ref._main_tick, ref._t0
    ref._kv = 0
    o = ref.tick(dict(inp))
    ot = twin.tick(dict(inp))
    if not o["called"]:
      continue
    if o["reason"] == C.R_STEERING:
      continue
    stats["compared"] += 1
    stats["latched"] += ref.st("law_latched")
    stats["auth_zero"] += o["reason"] == C.R_AUTHORITY_ZERO
    stats["kv_nonzero"] += o["reason"] == C.R_AUTHORITY_ZERO and ref._kv != 0
    assert (o["slot"], ref.st("r_q8"), ref.st("v_q8")) == (ot["slot"], twin.st("r_q8"), twin.st("v_q8")), \
      f"V4 reason {o['reason']}: slot {o['slot']} vs {ot['slot']}"
  return stats


def mirror(inp):
  m = dict(inp)
  for k in ("m_rel", "m_abs", "sas16", "motor_w", "drv_raw"):
    if k in m:
      m[k] = -m[k]
  if m.get("frame") is not None:
    f = A.parse_243(m["frame"])
    t = ((f["p8"] & 3) << 12) | f["pa"]
    t = t - 0x4000 if t & 0x2000 else t
    m["frame"] = A.angle_frame(f["ctr"], (f["p8"] >> 6) & 3, -t)
  return m


def odd_symmetry(cls, cal_name, rng, n):
  """V5: the r8_sequence and its mirror image (angles, rates, torques and targets negated) give opposite slots and
  terms on every tick. Targets of -8192 (no positive mirror) are avoided by the sequence's range."""
  a = S.make_ref(cls, cal_overrides=KV_CALS[cal_name])
  b = S.make_ref(cls, cal_overrides=KV_CALS[cal_name])
  k = 0
  for inp in RP.r8_sequence(rng, n):
    a._kv = b._kv = 0
    oa = a.tick(dict(inp))
    ob = b.tick(mirror(inp))
    if not oa["called"]:
      continue
    assert oa["reason"] == ob["reason"], (oa["reason"], ob["reason"])
    assert oa["slot"] == -ob["slot"], f"V5 slot {oa['slot']} vs {ob['slot']}"
    if oa["reason"] in (C.R_STEERING, C.R_AUTHORITY_ZERO):
      assert a._kv == -b._kv, f"V5 term {a._kv} vs {b._kv}"
      k += a._kv != 0
  return k


def seeds(n, base):
  return [random.Random(base + i) for i in range(n)]
