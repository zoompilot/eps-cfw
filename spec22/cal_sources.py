"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

WP3 revision 2.1: named, complete calibrations, each value tagged with where it came from.

  load(name) -> cal dict (consts.cal_values with tags), validated.
  python3 -I cal_sources.py   prints every calibration, its placeholders and its owner-pending values.

Sources (read-only):
- control/cal_wp4.py (WP4). It imports numpy through wp4lib, and the spec is stdlib only, so its physical numbers are
  copied below, converted with the same formulas as wp4lib.q16_gains. tests/test_cal_sources.py imports cal_wp4 when
  numpy is present and checks that every copied value still matches.
- override/cal_wp5.py (WP5), loaded by path: NOSHELF["recommended, no shelf"], law_* entries.
- Lead revision 2 brief and owner decisions of 2026-12-05 (eps_angle/DECISIONS.md): rl_d 5 for the first-drive tune;
  at least stock authority on the first-drive image (d_max 2208 so the unmodified stock limit table binds, global
  scale 100 %, rl_release_d 8 because 4 breaks the 250-tick release bound at that authority); WP5 override law accepted.

A value not set here keeps its consts.CAL_DEFAULT tag. cal_first_drive carries angle_tol's S1 sensor-check values;
the lock angle (lock_a, and cap_a / taper_zero_a derived from it) is still [open], so serialise_cal(for_car=True)
refuses it on that alone. cal_next / cal_target keep latch_tol16, mm_tol16 and mm_ticks as PLACEHOLDER.
cal_low_authority (the revision 2 first-drive values, d_max 552, rl_release_d 4) is a test calibration only.
"""
import importlib.util
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
  sys.path.insert(0, HERE)

import consts as C  # noqa: E402

Q16 = C.Q16
# wp4lib unit constants [read control/wp4lib.py]: 0x241 counts per output unit [emulated, bench], motor-speed LSB
COUNTS_PER_UNIT = 0.7217
RATE_LSB = 0.1245
KD_PER_KPI = COUNTS_PER_UNIT / RATE_LSB / 65536
KPO_PER_Q16 = 160 * RATE_LSB / 65536
KI_PER_Q16 = COUNTS_PER_UNIT * 160 / 65536 / C.TICK_S

# ---- WP4 physical schedules, copied from control/cal_wp4.py (0 / 20 / 40 / 60 / 80 / 120 km/h) ----------------------
WP4 = {
  "A": dict(kd=[0.5, 0.5, 0.4, 0.4, 0.4, 0.4], kp=[22.0, 18.0, 25.0, 30.0, 28.0, 30.0],
            ki=[50.0, 32.0, 52.0, 40.0, 15.0, 110.0], kff=[4.0] * 6, i_max=50, d_max=552, rl_release=4),
  "B": dict(kd=[0.6] * 6, kp=[23.0, 19.0, 27.0, 32.0, 29.0, 32.0], ki=[52.0, 36.0, 56.0, 45.0, 17.0, 120.0],
            kff=[5.0] * 6, i_max=100, d_max=862, rl_release=4),
  "C": dict(kd=[0.8] * 6, kp=[25.0, 20.0, 30.0, 35.0, 30.0, 35.0], ki=[55.0, 40.0, 60.0, 50.0, 20.0, 130.0],
            kff=[6.0] * 6, i_max=150, d_max=C.STOCK_OUT_CLAMP, rl_release=8),
}
# WP4 C+FF tables (cal_wp4 KS_C counts/deg, KF_C counts); not for a drive, used for feed-forward test vectors
KS_C = [10.0, 13.0, 17.0, 16.5, 22.0, 32.0]
KF_C = [45.0, 75.0, 80.0, 90.0, 55.0, 51.0]
WP4_SCALARS = dict(
  shaper_rate_max_q8=round(250 / 1.5625 * 256), shaper_acc_max_q8=819, rl_d=5, i_step_max_q16=2 * Q16,
  t_freeze=256, v_freeze_q8=328, w_ref_max=8032, ew_sat=16000, global_scale_q16=Q16,
)


def schedule_q16(kd, kp, ki, kff):
  """Physical -> spec tables, as wp4lib.q16_gains and cal_wp4.schedule_q16."""
  kpo = [round((b / a) / KPO_PER_Q16) for a, b in zip(kd, kp)]
  kpi = [round(a / KD_PER_KPI) for a in kd]
  kiq = [round(c / KI_PER_Q16) for c in ki]
  return dict(kpo_q16=kpo, kpi_q16=kpi, ki_q16=kiq, kff_q16=[round(x * Q16) for x in kff],
              kp_pd_q16=[round(b / (COUNTS_PER_UNIT * 160) * Q16) for b in kp], kd_pd_q16=list(kpi))


def ff_tables(ks_counts_per_deg, kf_counts):
  """WP4's feed-forward in counts -> ks_q16 (output units per A, Q16) and kf_d (output units)."""
  return dict(ks_q16=[round(k / COUNTS_PER_UNIT / 160 * Q16) for k in ks_counts_per_deg],
              kf_d=[round(k / COUNTS_PER_UNIT) for k in kf_counts])


def wp5_law():
  """WP5 RECOMMENDED no-shelf law entries, from override/cal_wp5.py loaded by path (read-only)."""
  p = os.path.join(os.path.dirname(HERE), "override", "cal_wp5.py")
  spec = importlib.util.spec_from_file_location("cal_wp5_ro", p)
  m = importlib.util.module_from_spec(spec)
  saved = list(sys.path)
  try:
    spec.loader.exec_module(m)
  finally:
    sys.path[:] = saved   # cal_wp5 puts eps_angle/spec (2.1) first on sys.path; never let it shadow this folder
  return {k: v for k, v in m.NOSHELF["recommended, no shelf"].items() if k.startswith("law_")}


def _wp4(name, tag):
  w = WP4[name]
  o = dict(WP4_SCALARS)
  o.update(schedule_q16(w["kd"], w["kp"], w["ki"], w["kff"]))
  o.update(i_max_q16=[w["i_max"] * Q16] * C.N_SPD, d_max=w["d_max"], rl_release_d=w["rl_release"],
           ks_q16=[0] * C.N_SPD, kf_d=[0] * C.N_SPD)
  tags = {k: tag for k in o}
  law = wp5_law()
  o.update(law)
  tags.update({k: "[WP5 cal_wp5 recommended, no shelf; owner accepted 2026-12-05, comfort criterion restated]"
               for k in law})
  tags["rl_d"] = "[owner 2026-12-05] 5 units/tick = 902 counts/s, confirmed for the first-drive tune"
  tags["ks_q16"] = tags["kf_d"] = "[lead rev 2] feed-forward tables zero"
  return o, tags


def _first_drive():
  """WP4 A gains at full stock authority (owner 2026-12-05, later decision): the unmodified stock limit table binds."""
  o, t = _wp4("A", "[WP4 cal_wp4 A]")
  o.update(d_max=C.STOCK_OUT_CLAMP, global_scale_q16=Q16, rl_release_d=8, rl_d=5)
  t["d_max"] = "[owner 2026-12-05] 2208 = stock final clamp, so the unmodified stock limit table binds"
  t["global_scale_q16"] = "[owner 2026-12-05] 100 %"
  t["rl_release_d"] = "[owner 2026-12-05] 8 units/tick: 4 breaks the 250-tick release bound at full authority"
  t["rl_d"] = "[owner 2026-12-05] 5 units/tick = 902 counts/s for the first-drive tune"
  o.update(ANGLE_TOL_S1[0])
  t.update(ANGLE_TOL_S1[1])
  return o, t


def _low_authority():
  """TEST ONLY: the revision 2 cal_first_drive values (authority cap d_max 552, rl_release_d 4), superseded by the
  owner on 2026-12-05. Kept so the revision 2 golden vectors stay reproducible; never for a car."""
  o, t = _first_drive()
  o.update(d_max=552, rl_release_d=4)
  t["d_max"] = f"{C.TEST_ONLY} revision 2 authority cap 552 (superseded 2026-12-05)"
  t["rl_release_d"] = f"{C.TEST_ONLY} revision 2 release 4 (superseded 2026-12-05)"
  return o, t


# angle_tol S1 (eps_angle/angle_tol/REPORT.md sections 5, 6, 8): k_w = 20 ms of wheel rate in 1/16 deg per 0x406A
# unit = 0.1245 deg/s x 0.020 s x 16 = 0.03984 -> x 65536 = 2610.9, rounded to nearest: 2611 (0.039841, +0.004 %).
# latch_w_max = 5 deg/s / 0.1245 = 40.2 -> 40 (4.98 deg/s, rounded to nearest).
MM_KW_Q16 = round(0.1245 * 0.020 * 16 * Q16)
LATCH_W_MAX = round(5.0 / 0.1245)
_AT = ("[angle_tol S1] chosen; WP6 F2 measured the internal SAS timing in the emulator (closer to angle_tol v3); "
       "tightening not re-scored")
ANGLE_TOL_S1 = ({"mm_tol16": 96, "mm_kw_q16": MM_KW_Q16, "mm_ticks": 10, "mm_kt_q16": 0, "latch_tol16": 24,
                 "latch_w_max": LATCH_W_MAX},
                {"mm_tol16": _AT + " (6 deg)", "mm_kw_q16": _AT + " (20 ms of wheel rate)", "mm_ticks": _AT + " (40 ms)",
                 "mm_kt_q16": "[angle_tol S1] 0: the torque register's unit for this use is [open]",
                 "latch_tol16": "[angle_tol 5] 1.5 deg", "latch_w_max": "[angle_tol 8.3] 5 deg/s still-wheel gate"})


def _next():
  return _wp4("B", "[WP4 cal_wp4 B, next step, not for the first drive]")


def _target():
  return _wp4("C", "[WP4 cal_wp4 C, target, not for the first drive]")


def _target_ff():
  o, t = _target()
  o.update(ff_tables(KS_C, KF_C))
  t["ks_q16"] = t["kf_d"] = "[WP4 C+FF, section 9.1] needs the owner's decision and k/Fc fitted on the car"
  return o, t


SOURCES = {
  "cal_first_drive": _first_drive,
  "cal_low_authority": _low_authority,
  "cal_next": _next,
  "cal_target": _target,
  "cal_target_ff": _target_ff,
}


def overrides(name):
  return SOURCES[name]()


def load(name):
  o, t = SOURCES[name]()
  cal = C.cal_values(o, tags=t)
  C.validate_cal(cal)
  return cal


def describe(name):
  cal = load(name)
  blob = C.serialise_cal(cal)
  try:
    C.serialise_cal(cal, for_car=True)
    car = "for_car ACCEPTED"
  except ValueError as e:
    car = f"for_car refused: {e}"
  return (f"{name}: block {len(blob)} bytes, cal_id 0x{C.cal_id_of(blob):04X}, release bound "
          f"{C.release_bound_ticks(cal)} ticks (ramp {C.release_ticks_max(cal)})\n  {car}")


if __name__ == "__main__":
  for n in SOURCES:
    print(describe(n))
