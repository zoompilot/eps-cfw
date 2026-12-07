"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

WP4 proposed calibration values, in the spec's own units, as an overrides dict for consts.cal_values() /
consts.serialise_cal(). Run it to print the values with their physical meaning and to check validate_cal().

Physical design (REPORT.md section 2), on the spec speed axis 0/20/40/60/80/120 km/h:
  kd  (inner rate gain)   counts per deg/s    -> kpi_q16 = kd / (0.7217 / 0.1245) * 65536
  kp  (= kd x outer gain) counts per deg      -> kpo_q16 = (kp / kd) / (160 x 0.1245) * 65536
  ki                      counts per (deg s)  -> ki_q16  = ki x 0.004 / (0.7217 x 160) * 65536
  kff                     rate feed-forward on the shaped rate, x1 = the shaped rate as rate reference

NOT chosen here (another package or the owner): the override law (law_*) comes from WP5 (override/cal_wp5.py,
RECOMMENDED, no shelf, loaded read-only); latch_tol16, mm_tol16, mm_ticks stay at their placeholder values, so
serialise_cal(for_car=True) still refuses this calibration, as it must.
"""
import sys

import wp4lib as W

C = W.C
Q16 = C.Q16

# ---- loop schedule (physical), per spd_axis point 0 / 20 / 40 / 60 / 80 / 120 km/h --------------------------------
KD = [0.5, 0.5, 0.4, 0.4, 0.4, 0.4]          # counts per deg/s
KP = [22.0, 18.0, 25.0, 30.0, 28.0, 30.0]    # counts per deg
KI = [50.0, 32.0, 52.0, 40.0, 15.0, 110.0]   # counts per (deg s)
KFF = [4.0] * 6                               # x shaped rate (the FF torque is kd x kff x rate)


def schedule_q16(kd=KD, kp=KP, ki=KI, kff=KFF):
  kpo, kpi, kiq = [], [], []
  for a, b, c in zip(kd, kp, ki):
    o, i, k = W.q16_gains(a, b / a, c)
    kpo.append(o)
    kpi.append(i)
    kiq.append(k)
  kffq = [round(x * Q16) for x in kff]
  # PD fallback tables carry the same linear loop (D = KP e + KD (w_ff - w) + I), so the flag alone switches structure
  kp_pd = [round(b / (W.COUNTS_PER_UNIT * 160) * Q16) for b in kp]
  return dict(kpo_q16=kpo, kpi_q16=kpi, ki_q16=kiq, kff_q16=kffq, kp_pd_q16=kp_pd, kd_pd_q16=list(kpi))


# ---- B (next step) and C (target), NOT for the first drive; same scalars as A unless listed ----------------------
KD_C = [0.8] * 6
KP_C = [25.0, 20.0, 30.0, 35.0, 30.0, 35.0]
KI_C = [55.0, 40.0, 60.0, 50.0, 20.0, 130.0]
KFF_C = [6.0] * 6
KD_B = [0.6, 0.6, 0.6, 0.6, 0.6, 0.6]
KP_B = [23.0, 19.0, 27.0, 32.0, 29.0, 32.0]
KI_B = [52.0, 36.0, 56.0, 45.0, 17.0, 120.0]
KFF_B = [5.0] * 6
# requested spec change (not in revision 1's spec): stiffness feed-forward D += KS(v) x shaped reference, counts/deg,
# 80 % of two_mass_nominal's large-signal k on the spec axis; modelled by compare.AngleRefFF only
KS_C = [10.0, 13.0, 17.0, 16.5, 22.0, 32.0]
# and friction feed-forward KF(v) x clip(shaped rate / 2 deg/s, -1, 1), counts: 60 % of two_mass_nominal's Fc
KF_C = [45.0, 75.0, 80.0, 90.0, 55.0, 51.0]


# integrator authority per calibration, output units (x 0.7217 counts). Small on purpose: with the family's Coulomb
# friction a larger integrator drives a stick-slip hunt of 0.5-2 deg p-p at ~0.05 Hz (tables/limit_cycles.md).
I_MAX = dict(A=50, B=100, C=150)
# authority d_max per calibration at global scale 100 %, output units. A: 552 = the 25 % first-drive authority taken
# from d_max instead of from the global gain scale (REPORT section 2.5); B: 862 = the stock speed-table floor;
# C: the stock clamp (the stock speed table then binds above 20 km/h, as on the torque path).
D_MAX = dict(A=552, B=862, C=C.STOCK_OUT_CLAMP)
# release ramp per calibration: reaches 0 from the largest reachable slot well inside the stock override's 375 ticks
# (A 552/4 = 138, B 862/4 = 216, C 1724/8 = 216 ticks; the stock table caps C at 1724 units)
RL_RELEASE = dict(A=4, B=4, C=8)


def overrides_named(name, **kw):
  """'A' first drive, 'B' next step, 'C' target. Global scale 100 %; authority from d_max (pass d_max to change)."""
  o = overrides()
  if name != "A":
    kd, kp, ki, kff = (KD_B, KP_B, KI_B, KFF_B) if name == "B" else (KD_C, KP_C, KI_C, KFF_C)
    o.update(schedule_q16(kd, kp, ki, kff))
  o.update(i_max_q16=I_MAX[name] * Q16, d_max=D_MAX[name], global_scale_q16=Q16, rl_release_d=RL_RELEASE[name])
  o.update(kw)
  return o


SCALARS = dict(
  shaper_rate_max_q8=round(250 / 1.5625 * 256),     # 250 deg/s
  shaper_acc_max_q8=819,                            # ~1250 deg/s^2: WP5, commanded moves stay under law t0 hands off
  rl_d=5,                                           # output units per tick (= 902 counts/s); owner confirms
  rl_release_d=4,                                   # release ramp 4 units/tick (722 counts/s): 552 -> 0 in 138 ticks
  i_max_q16=50 * Q16,                               # integrator authority 50 units (36 counts): anti-hunt
  i_step_max_q16=2 * Q16,                           # at most 2 units/tick (361 counts/s) integrator slew
  t_freeze=256,                                     # 10 driver-torque counts
  v_freeze_q8=328,                                  # 2 deg/s of shaped rate
  w_ref_max=8032,                                   # 1000 deg/s: does not bind before d_max
  ew_sat=16000,                                     # rate-error saturation, does not bind before d_max
  d_max=552,                                        # 25 % of the stock clamp: first-drive authority
  global_scale_q16=Q16,                             # [owner] WP4 proposes 100 % gain with authority cut by d_max
)


def _law():
  """WP5 override law, RECOMMENDED no-shelf values (override/cal_wp5.py), loaded by path, read-only."""
  import importlib.util
  import os
  p = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "override", "cal_wp5.py")
  spec = importlib.util.spec_from_file_location("cal_wp5", p)
  m = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(m)
  return {k: v for k, v in m.NOSHELF["recommended, no shelf"].items() if k.startswith("law_")}


LAW = _law()


def overrides(**kw):
  o = dict(SCALARS)
  o.update(LAW)
  o.update(schedule_q16())
  o.update(kw)
  return o


def describe(o):
  cal = C.cal_values(o)
  C.validate_cal(cal)
  blob = C.serialise_cal(cal)
  ax = cal["spd_axis"]
  lines = ["spd_axis km/h: " + " ".join(f"{a / 2:g}" for a in ax)]
  for k in ("kpo_q16", "kpi_q16", "ki_q16", "kff_q16", "kp_pd_q16", "kd_pd_q16"):
    lines.append(f"{k:12s} {cal[k]}")
  for j in range(len(ax)):
    g = W.phys_gains(cal["kpo_q16"][j], cal["kpi_q16"][j], cal["ki_q16"][j], cal["kff_q16"][j])
    lines.append(f"  {ax[j] / 2:5g} km/h: kp {g['kp']:6.2f} counts/deg  kd {g['kd']:5.3f} counts/(deg/s)  "
                 f"ki {g['ki']:6.1f} counts/(deg s)  outer {g['wo']:5.1f} 1/s  kff {g['kff']:.2f}")
  for k in SCALARS:
    lines.append(f"{k:18s} {cal[k]}")
  lines.append(f"validate_cal: OK, blob {len(blob)} bytes")
  left = C.placeholders(cal)
  lines.append("placeholders left (not WP4's): " + ", ".join(left))
  try:
    C.serialise_cal(cal, for_car=True)
    lines.append("for_car build: ACCEPTED (unexpected)")
  except ValueError as e:
    lines.append(f"for_car build refused as expected: {e}")
  return "\n".join(lines)


if __name__ == "__main__":
  print(describe(overrides()))
  sys.exit(0)
