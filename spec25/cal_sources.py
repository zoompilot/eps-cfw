"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

WP3 revision 2.1 (2.3 additions below): named, complete calibrations, each value tagged with where it came from.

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
the lock angle (lock_a, cap_a, taper_zero_a) is settled in revision 2.5 (owner 2026-12-07: lock 484, cap 470), and
seed_n (revision 2.5) is owner-pending, so serialise_cal(for_car=True) now refuses cal_first_drive on seed_n alone. cal_next / cal_target keep latch_tol16, mm_tol16 and mm_ticks as PLACEHOLDER.
cal_low_authority (the revision 2 first-drive values, d_max 552, rl_release_d 4) is a test calibration only.

Revision 2.3: cal_fd_v3 and cal_target_v3 from control/rev3 (REPORT.md 9.5; cal_perf_v2.py, cal_fd_v3.py,
cal_target_v3.py). Those files import the 2.2 spec and assert BUILD_ID == 4, so their numbers are copied here, and
tests/test_rev23.py parses the three files (ast, no import) and checks every copied number still matches. The gains,
A(v) and F(v) are tagged "owner confirmation pending" (the owner has not chosen), and the lock angle is still [open]:
serialise_cal(for_car=True) refuses both on two rules. Every earlier calibration keeps A and F as no-ops (d_max at
every knot, FLAG_FF_CAP clear), so earlier results stay reproducible.
"""
import importlib.util
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
  sys.path.insert(0, HERE)

import confirmed_cals as K  # noqa: E402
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
  o["seed_n"] = SEED_N_FIRST
  t["seed_n"] = SEED_TAG_FIRST
  return o, t


# Revision 2.5: engage-seed debounce length (ticks). First-drive-style calibrations: 125 (0.5 s), the lead's
# recommendation, pending the owner; the three 0x211 bits are undecoded and the debounce is their only time filter
# (verify/standstill/REPORT_debounce.md section 1). Target-style calibrations may use 25 (0.1 s, the study's choice).
SEED_N_FIRST = 125
SEED_N_TARGET = 25
SEED_TAG_FIRST = (f"[lead recommendation 2026-12-07; {C.PENDING_OWNER}] 125 ticks (0.5 s): the 0x211 bits are "
                  "undecoded and the debounce is their only time filter")
SEED_TAG_TARGET = (f"[verify/standstill REPORT_debounce N = 25; {C.PENDING_OWNER}] 25 ticks (0.1 s), target "
                   "calibrations only")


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


# ---- revision 2.3: control/rev3 proposals (simulation only) -------------------------------------------------------------
# cal_perf_v2 [read control/rev3/cal_perf_v2.py], 0 / 20 / 40 / 60 / 80 / 120 km/h
PERF_V2 = dict(kd=[0.5, 0.5, 0.4, 0.4, 0.4, 0.2], kp=[22.0, 18.0, 37.0, 45.0, 42.0, 10.0],
               ki=[50.0, 32.0, 52.0, 40.0, 15.0, 60.0], ks=[22.2, 20.6, 19.8, 26.9, 40.2, 52.5], kf=[20.0] * 6,
               i_max=[200.0] * 6)
KP120_V3 = 6.0      # [read control/rev3/cal_fd_v3.py, cal_target_v3.py] stressfix s6b (REPORT 9.3)
# AUTH (P1) and FFCAP (P2) in 0x241 LKAS counts [read control/rev3/cal_*_v3.py]; FFCAP = AUTH / 2 there.
AUTH_COUNTS = {"cal_fd_v3": [200.0, 200.0, 800.0, 500.0, 300.0, 200.0],
               "cal_target_v3": [300.0, 300.0, 800.0, 600.0, 400.0, 200.0]}


def counts_to_units_floor(counts):
  """0x241 counts -> output units (counts / 0.7217), rounded DOWN so a cap never grows in conversion:
  units x 0.7217 <= counts < (units + 1) x 0.7217 (tests/test_rev23.py round-trips every entry)."""
  return [int(c / COUNTS_PER_UNIT) for c in counts]


_V3_PENDING = C.PENDING_OWNER


def _v3(name):
  """cal_perf_v2 (rev3) with kp 6 at 120 km/h, plus P1 A(v) and P2 F(v) = A/2, from control/rev3."""
  o, t = _first_drive()
  pv = PERF_V2
  kp = list(pv["kp"])
  kp[5] = KP120_V3
  o.update(d_max=C.STOCK_OUT_CLAMP, rl_release_d=8, rl_d=5)
  o.update(schedule_q16(pv["kd"], kp, pv["ki"], [4.0] * C.N_SPD))
  o.update(ff_tables(pv["ks"], pv["kf"]))
  o["i_max_q16"] = [round(x * Q16) for x in pv["i_max"]]
  auth = AUTH_COUNTS[name]
  o["auth_d"] = counts_to_units_floor(auth)
  o["ffcap_d"] = counts_to_units_floor([a / 2 for a in auth])
  if C.REV24_RESHAPE:
    o["auth_d"] = slope_reshape(C.CAL_DEFAULT["spd_axis"][0], o["auth_d"], o["rl_d"])
  o["ffcap_d"] = [min(f, a) for f, a in zip(o["ffcap_d"], o["auth_d"])]
  o["flags"] = C.FLAG_FF_CAP
  src = f"[control rev3 {name} (REPORT 9.5), simulated on plant family v2; {_V3_PENDING}]"
  for k in ("kpo_q16", "kpi_q16", "ki_q16", "kff_q16", "kp_pd_q16", "kd_pd_q16"):
    t[k] = f"{src} gains: cal_perf_v2 kd/kp/ki with kp(120 km/h) 6"
  t["ks_q16"] = t["kf_d"] = f"{src} feed-forward: cal_perf_v2 KS (lowest supported k) / KF 20 counts"
  t["i_max_q16"] = f"{src} i_max 200 units (cal_perf_v2)"
  t["auth_d"] = (f"{src} P1 A(v) = {'/'.join(str(int(a)) for a in auth)} counts at 0/20/40/60/80/120 km/h, "
                 "floor(counts / 0.7217) units")
  if o["auth_d"] != counts_to_units_floor(auth):
    t["auth_d"] += (f"; revision 2.4 cap-slope rule: reshaped to {o['auth_d']} (only lowered, the smallest change "
                    "that passes; [decision rev 2.4])")
  t["ffcap_d"] = f"{src} P2 F(v) = A(v) / 2 counts, floor(counts / 0.7217) units"
  t["flags"] = f"{src} cascade, FLAG_FF_CAP set (P2)"
  if name == "cal_target_v3":
    o["seed_n"], t["seed_n"] = SEED_N_TARGET, SEED_TAG_TARGET
  return o, t


# ---- revision 2.5: control rev5 proposals (simulation only) -------------------------------------------------------------
# [read control/rev5/cal_fd_r5.py, cal_target_r5.py, r5lib.cal] Both are cal_fd_v3 (the 2.3 tables, NOT the 2.4
# reshape: their authority table is a no-op, so the reshape has nothing to act on) plus, in physical units:
R5 = {
  "cal_fd_r5": dict(kf=40.0, knee=3.0),
  "cal_target_r5": dict(kf=60.0, knee=3.0, ks=[22.2, 20.6, 19.8, 26.9, 40.2, 62.0], kd=[0.5, 0.5, 0.4, 0.4, 0.4, 0.4],
                        kp=[22.0, 18.0, 37.0, 45.0, 55.0, 8.0]),
}


def _r5(name):
  """control rev5: authority table a no-op (auth_d = d_max 2208 at every knot, owner 2026-12-07 "We should meet stock
  authority"), FLAG_FF_CAP clear (ffcap_d = auth_d), KF with a 3 deg/s knee; cal_target_r5 also KS(120) 62, kd(120)
  0.4, kp(80) 55, kp(120) 8. Gains tagged owner-pending: the owner has not confirmed the r5 gain values."""
  o, t = _first_drive()
  pv = dict(PERF_V2)
  kp = list(pv["kp"])
  kp[5] = KP120_V3
  pv["kp"] = kp
  pv.update(R5[name])
  o.update(d_max=C.STOCK_OUT_CLAMP, rl_release_d=8, rl_d=5)
  o.update(schedule_q16(pv["kd"], pv["kp"], pv["ki"], [4.0] * C.N_SPD))
  ks = pv["ks"]
  kf = pv["kf"] if isinstance(pv["kf"], list) else [pv["kf"]] * C.N_SPD
  o.update(ff_tables(ks, kf))
  o["i_max_q16"] = [round(x * Q16) for x in pv["i_max"]]
  o["auth_d"] = [o["d_max"]] * C.N_SPD
  o["ffcap_d"] = list(o["auth_d"])
  o["flags"] = 0
  o["ff_knee_q8"] = int(round(pv["knee"] / 1.5625 * 256))
  src = f"[control rev5 {name} (REPORT.md), simulated on plant family v3; {_V3_PENDING}]"
  for k in ("kpo_q16", "kpi_q16", "ki_q16", "kff_q16", "kp_pd_q16", "kd_pd_q16"):
    t[k] = f"{src} gains"
  t["ks_q16"] = t["kf_d"] = f"{src} feed-forward KS / KF {pv['kf']} counts"
  t["ff_knee_q8"] = f"{src} KF knee {pv['knee']} deg/s"
  t["i_max_q16"] = f"{src} i_max 200 units (cal_perf_v2)"
  t["auth_d"] = ("[owner 2026-12-07] \"We should meet stock authority\": no-op, d_max 2208 at every knot (the stock "
                 "limit by speed binds)")
  t["ffcap_d"] = "[owner 2026-12-07] no feed-forward cap: FLAG_FF_CAP clear, table = auth_d"
  t["flags"] = "[control rev5] cascade, FLAG_FF_CAP clear"
  # Owner 2026-12-07 (confirmed_cals.DECISION): these values, exactly, with lock 484 / cap 470 / engage wait 125.
  # Every chosen field carries the confirmed tag naming this set; consts.confirmed_mismatch compares the whole block
  # with the pinned table, so any changed value is refused for a car again.
  o["seed_n"] = 125
  for k in list(t):
    if C.PENDING_OWNER in t[k]:      # only owner-pending tags are re-tagged; a placeholder or [open] tag stays as it is
      t[k] = f"{K.CONFIRMED_TAG} {name}: {t[k].replace(C.PENDING_OWNER, 'values of control rev5')}"
  t["seed_n"] = f"{K.CONFIRMED_TAG} {name}: engage wait 125 ticks (0.5 s)"
  for k in ("lock_a", "cap_a", "taper_zero_a"):
    t[k] = f"{K.CONFIRMED_TAG} {name}: {C.CAL_DEFAULT[k][1]}"
  return o, t


def slope_reshape(axis, table, rl_d):
  """Revision 2.4: the smallest change to an authority table that passes consts.cap_slope_excess, by LOWERING knots
  only (a cap may only tighten): repeat until it passes, lower the higher knot of the worst segment to the largest
  value whose segment passes."""
  t = list(table)
  while C.cap_slope_excess(axis, t, rl_d) > 0:
    for i in range(len(axis) - 1):
      lo, hi = (i, i + 1) if t[i + 1] > t[i] else (i + 1, i)
      slew = C.SPEED_SLEW_DN_Q15 if t[i + 1] > t[i] else C.SPEED_SLEW_UP_Q15
      dx = axis[i + 1] - axis[i]
      rise_max = rl_d * dx * 32768 // slew
      if t[hi] - t[lo] > rise_max:
        t[hi] = t[lo] + rise_max
  return t


SOURCES = {
  "cal_first_drive": _first_drive,
  "cal_low_authority": _low_authority,
  "cal_next": _next,
  "cal_target": _target,
  "cal_target_ff": _target_ff,
  "cal_fd_v3": lambda: _v3("cal_fd_v3"),
  "cal_target_v3": lambda: _v3("cal_target_v3"),
  "cal_fd_r5": lambda: _r5("cal_fd_r5"),
  "cal_target_r5": lambda: _r5("cal_target_r5"),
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
