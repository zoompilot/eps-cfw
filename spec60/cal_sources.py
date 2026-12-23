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
  root = os.path.dirname(HERE)     # eps_angle; a trial copy (control/<trial>/specNN) finds it further up
  while not os.path.exists(os.path.join(root, "override", "cal_wp5.py")) and os.path.dirname(root) != root:
    root = os.path.dirname(root)
  p = os.path.join(root, "override", "cal_wp5.py")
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
  # Owner 2026-12-08 (confirmed_cals.DECISION_261 (a)): r5 carries the 2.6.1 kv term at zero (CAL_DEFAULT's values).
  # The compat shims load this file under older consts (no kv fields); only re-tag fields that exist.
  for k in ("kv_q16", "kv_sat"):
    if k in C.CAL_DEFAULT:
      t[k] = f"{K.CONFIRMED_TAG} {name}: [{K.DECISION_261}] {C.CAL_DEFAULT[k][1]}"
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


# ---- revision 2.6.0 (trial: control/r8_trial): control/rev7_verify/final/REPORT.md, proposals for the owner -----------------
# FB0 (section 3 / 5): cal_target_r5 with only the override law and w_ref_max changed (calibration only; also valid on
# the unchanged 2.5.4 code, where it is serialised as a version 6 block: r8_trial/cals/make_cals.py).
FB0_DELTA = dict(law_t0=435, law_t1=512, law_t2=512, law_shelf_q16=16384, law_t3=640, law_floor_q16=0, w_ref_max=2410)
# R8 (section 4 calibration table, exactly): FB0 plus the loop gains; kp_pd_q16 / kd_pd_q16 stay r5's (unused in 2.6).
R8_DELTA = dict(FB0_DELTA, flags=C.FLAG_WOP_LPF,
                kpi_q16=[5653, 5653, 90448, 113060, 113060, 113060],
                kpo_q16=[144760, 118440, 26320, 29610, 38164, 49350],
                kff_q16=[65536] * 6,
                ks_q16=[15324, 18729, 24688, 30080, 27242, 35188],
                kf_d=[14, 14, 55, 111, 111, 111],
                ff_knee_q8=82,
                ki_q16=[114, 73, 177, 114, 454, 136],
                i_max_q16=[1724 << 16, 1724 << 16, 1379 << 16, 862 << 16, 862 << 16, 862 << 16],
                v_freeze_q8=3277)
# R8f (control/rev7_verify/final/REPORT_R8Y.md section 3, 2026-12-08): R8 with these knots changed.
R8F_DELTA = dict(R8_DELTA,
                 kpi_q16=[11306, 11306, 56530, 113060, 113060, 113060],
                 kpo_q16=[171080, 177660, 42112, 29610, 38164, 49350],
                 ki_q16=[114, 73, 177, 57, 227, 68],
                 ks_q16=[15324, 18729, 24688, 30080, 27242, 37457],
                 kf_d=[14, 14, 55, 111, 111, 95],
                 w_ref_max=1205)
# FB0 with the tighter w_ref_max cap (150 deg/s), the override study's variant
FB0_1205_DELTA = dict(FB0_DELTA, w_ref_max=1205)
# ---- revision 2.6.1 (the kv target-rate feed-forward): proposals for the owner; only R8k is confirmed (2026-12-08) ------
# R8g (control/town_2026-12-08/REPORT.md, candidate G20, r8g.py): R8f + FLAG_FF_CAP with ffcap_d 650 / 900 / 1400 output
# units at 0 / 20 / 40 km/h (2208 = auth_d, no cap, above) and i_max 200 units at the 0 and 20 km/h knots; kv 0.
R8G_DELTA = dict(R8F_DELTA, flags=C.FLAG_WOP_LPF | C.FLAG_FF_CAP,
                 ffcap_d=[650, 900, 1400, 2208, 2208, 2208],
                 i_max_q16=[200 << 16, 200 << 16, 1379 << 16, 862 << 16, 862 << 16, 862 << 16])
# R8k (control/turnff_2026-12-08/REPORT.md section 3, "F0w3"): R8g + kv 12 output units per deg/s (kv_q16 4800) at the
# 0 / 20 / 40 km/h knots and 0 from 60, kv_sat 300 units, w_ref_max 300 deg/s (2410).
R8K_DELTA = dict(R8G_DELTA, kv_q16=[4800, 4800, 4800, 0, 0, 0], kv_sat=300, w_ref_max=2410)
# R8kx ("F0wx"): R8k with w_ref_max 4000 (498 deg/s).
R8KX_DELTA = dict(R8K_DELTA, w_ref_max=4000)
_R8G_TAG = ("[control/town_2026-12-08/REPORT.md candidate G20 (r8g.py), R8g; proposal, " + C.PENDING_OWNER
            + "; 2.6.1 TEST ONLY]")
_R8K_TAG = ("[control/turnff_2026-12-08/REPORT.md section 3, F0w3 = R8g + kv 12 sat 300 + w_ref_max 300 deg/s; "
            "proposal, " + C.PENDING_OWNER + "; 2.6.1 TEST ONLY]")
_R8KX_TAG = _R8K_TAG.replace("F0w3", "F0wx").replace("w_ref_max 300 deg/s", "w_ref_max 4000 (498 deg/s)")
_R8_TAG = ("[control/rev7_verify/final/REPORT.md section 4, R8; proposal, " + C.PENDING_OWNER
           + "; 2.6.0 TEST ONLY]")
_FB0_TAG = ("[control/rev7_verify/final/REPORT.md sections 3 and 5, FB0 = r5 + LAW_F + w_ref_max 300 deg/s; proposal, "
            + C.PENDING_OWNER + "; 2.6.0 TEST ONLY]")


def _r8k():
  """cal_target_r8k: owner-confirmed 2026-12-08 (confirmed_cals.DECISION_261 (b)) exactly as built (CAL_ID 0xA07B).
  The values are R8K_DELTA over cal_target_r5, unchanged; only the tags change, so the whole block claims the pinned set
  cal_target_r8k (consts.confirmed_mismatch compares every field with it, so any changed value is refused again)."""
  name = "cal_target_r8k"
  o, t = _delta("cal_target_r5", R8K_DELTA, _R8K_TAG)
  for k in list(t):
    if K.CONFIRMED_TAG in t[k]:
      t[k] = t[k].replace(f"{K.CONFIRMED_TAG} cal_target_r5:", f"{K.CONFIRMED_TAG} {name}: (r5 value)")
  src = _R8K_TAG.replace("; proposal, " + C.PENDING_OWNER + "; 2.6.1 TEST ONLY", "")
  for k in R8K_DELTA:
    t[k] = f"{K.CONFIRMED_TAG} {name}: [{K.DECISION_261}] {src}"
  return o, t


# ---- revision 2.6.3: two tunings (calibration only, on the scalar w_ref_max) -------------------------------------------
# control/turn1020_2026-12-08/REPORT.md (addenda 3 and 4): r8k with kv 16 units per deg/s at the 0 / 20 km/h knots (12
# at 40 km/h), kv_sat 450 and a higher w_ref cap: R8m 400 deg/s (w_ref_max 3213), R8n 600 deg/s (4819). The owner chose
# R8n (confirmed_cals.DECISION_263): cal_target_r8n claims the pinned set, every field. R8m stays an unconfirmed TEST
# ONLY comparison. Every other field is r8k's value.
_R8MN_KV = {"kv_q16": [6400, 6400, 4800, 0, 0, 0], "kv_sat": 450}
R8M_CHANGES = dict(_R8MN_KV, w_ref_max=3213)
R8N_CHANGES = dict(_R8MN_KV, w_ref_max=4819)


def _r8k_plus(changes, what):
  """r8k (values and tags) with `changes`; each changed field tagged as a TEST ONLY, owner-pending proposal, so
  serialise_cal(for_car=True) refuses the block (test calibration, owner confirmation pending)."""
  tag = ("[control/turn1020_2026-12-08/REPORT.md addendum 3, " + what + "; proposal, " + C.PENDING_OWNER
         + "; 2.6.3 TEST ONLY] " + C.TEST_ONLY)
  o, t = _r8k()
  o = dict(o)
  for k, v in changes.items():
    o[k] = list(v) if isinstance(v, list) else v
    t[k] = tag
  return o, t


def _r8n():
  """cal_target_r8n: owner-confirmed 2026-12-08 (confirmed_cals.DECISION_263), CAL_ID 0x7D80. r8k's values with
  R8N_CHANGES; only the tags differ from a proposal, so the whole block claims the pinned set cal_target_r8n
  (consts.confirmed_mismatch compares every field with it, so any changed value is refused again)."""
  name = "cal_target_r8n"
  o, t = _r8k()
  o = dict(o)
  for k in list(t):
    if K.CONFIRMED_TAG in t[k]:
      t[k] = t[k].replace(f"{K.CONFIRMED_TAG} cal_target_r8k:", f"{K.CONFIRMED_TAG} {name}: (r8k value)")
  for k, v in R8N_CHANGES.items():
    o[k] = list(v) if isinstance(v, list) else v
    t[k] = (f"{K.CONFIRMED_TAG} {name}: [{K.DECISION_263}] control/turn1020_2026-12-08/REPORT.md addenda 3-4, R8n = "
            "r8k + kv 16 at 0 / 20 km/h, kv_sat 450, w_ref_max 4819 (600 deg/s)")
  return o, t


# ---- revision 2.6.4: the highway tuning package (calibration only) ----------------------------------------------------
# control/turn1020_2026-12-08/REPORT.md addendum 6, DECISIONS.md 2026-12-09: r8n with ki 340 / 340 / 680 (was 57 / 227 /
# 68), ks x1.15 and kf x0.7 at the 60 / 80 / 120 km/h knots (indices 3-5). Owner-confirmed
# (confirmed_cals.DECISION_264): cal_target_r8p claims the pinned set, every field. Nothing below 60 km/h changes.
# Not chosen as the final tuning (it loses 5 required margin rows against r8n; DECISIONS.md 2026-12-09 "FINAL TUNING
# for firmware revision 2.6.4"): kept pinned and buildable, not the proof profile's primary.
R8P_CHANGES = {"ki_q16": [114, 73, 177, 340, 340, 680], "ks_q16": [15324, 18729, 24688, 34592, 31328, 43076],
               "kf_d": [14, 14, 55, 78, 78, 66]}


def _r8p():
  """cal_target_r8p: owner-confirmed 2026-12-09 (confirmed_cals.DECISION_264). r8n's values with R8P_CHANGES; the
  whole block claims the pinned set cal_target_r8p, so any value other than the pinned one is refused again."""
  name = "cal_target_r8p"
  o, t = _r8n()
  o = dict(o)
  for k in list(t):
    if f"{K.CONFIRMED_TAG} cal_target_r8n:" in t[k]:
      t[k] = t[k].replace(f"{K.CONFIRMED_TAG} cal_target_r8n:", f"{K.CONFIRMED_TAG} {name}: (r8n value)")
  for k, v in R8P_CHANGES.items():
    o[k] = list(v)
    t[k] = (f"{K.CONFIRMED_TAG} {name}: [{K.DECISION_264}] control/turn1020_2026-12-08/REPORT.md addendum 6, R8p = "
            "r8n + ki / ks / kf at the 60-120 km/h knots")
  return o, t


# Revision 2.6.4 final tuning (DECISIONS.md 2026-12-09, lead under the owner's pre-signature, "FINAL TUNING for firmware
# revision 2.6.4"; confirmed_cals.DECISION_264Q): cal_target_r8q = r8n with these three fields at the 60/80/120 knots,
# the only tuning between r8n and r8p that loses no required margin row against r8n. The proof profile's primary.
R8Q_CHANGES = {"ki_q16": [114, 73, 177, 228, 227, 272], "ks_q16": [15324, 18729, 24688, 34592, 31328, 43076],
               "kf_d": [14, 14, 55, 78, 78, 66]}


def _r8q():
  """cal_target_r8q: the final 2.6.4 tuning (confirmed_cals.DECISION_264Q). r8n's values with R8Q_CHANGES; the whole
  block claims the pinned set cal_target_r8q, so any value other than the pinned one is refused again."""
  name = "cal_target_r8q"
  o, t = _r8n()
  o = dict(o)
  for k in list(t):
    if f"{K.CONFIRMED_TAG} cal_target_r8n:" in t[k]:
      t[k] = t[k].replace(f"{K.CONFIRMED_TAG} cal_target_r8n:", f"{K.CONFIRMED_TAG} {name}: (r8n value)")
  for k, v in R8Q_CHANGES.items():
    o[k] = list(v)
    t[k] = (f"{K.CONFIRMED_TAG} {name}: [{K.DECISION_264Q}] control/proof_c87v_2026-12-09/REPORT.md round 2 (cand1), "
            "R8q = r8n + ki / ks / kf at the 60-120 km/h knots")
  return o, t


# Revision 2.7 TRIAL (control/rev27_trial_2026-12-10): cal_target_r9a = cal_target_r8q with exactly the words of
# R9A_CHANGES changed or added (w_ref_max is a tracking-loop word: 600 -> 800 deg/s; tests/test_rev27.py pins the diff):
# H, the hand-over latch, hands-level, slew and re-engage words. Every value here is a PROPOSAL for the owner (tagged
# owner-pending, so serialise_cal(for_car=True) refuses the block). Sources: study/s1_nudge.py, s2_firm.py, s3_cal.py
# (integer spec closed around plant v4.1 / v4.2), the owner's torque-mode pushes (study/tm/tmcurve.py).
# (Rounds 1-2 carried a fitted driver-yield table here; removed in round 3, study/s9_yield.py.)
def eng_table(deg_per_s):
  """wheel deg/s -> Q8 A per 4 ms tick (160 A/deg)."""
  return [int(x * 160 * 256 / 250) for x in deg_per_s]


# Engage blend: the wheel rate the remaining engage gap closes at, by speed: 1.2 m/s^3 of lateral jerk on the kinematic
# model (wheelbase 2.7 m, ratio 15.5: rate = J x L x ratio / v^2), with the knots lowered so that the straight line
# between two knots never exceeds it (study/s7_engage.py); 100 deg/s at standstill.
R9A_ENG_DEG_PER_S = [100.0, 60.0, 20.5, 9.2, 5.1, 2.3]                      # at 0 / 20 / 40 / 60 / 80 / 120 km/h
R9A_CHANGES = dict(
  eng_q8=[0] * C.N_SPD,           # engage blend OFF in the first calibration (lead's call 2026-12-10: protocol unchanged;
                                  # the studied table is R9A_ENG_DEG_PER_S)
  h_lo=614, h_k_q16=214,          # H: gain 1 at 24 counts against the demand, 0 at 36 (214 x 307 units >= 65536); the
                                  # window chosen on the torque-mode score (within 2 at 25 and 30 counts) and the stock-exit
                                  # replay (longest spell over 30 counts against 0.26 s) [lead's rule 2026-12-10]
  w_ref_max=6425,                 # 800 deg/s (r8q: 4819 = 600) [lead's call 2026-12-10, only together with H]
  h_up_q16=1311,                  # H: gain back over 0.2 s
  h_dmin=28,                      # H: a demand under about 20 LKAS counts opposes nobody
  h_n=12,                         # H: only after more than 12 ticks (48 ms) against above 24 counts [lead 2026-12-10, hands-off noise]
  rl_q10=C.RL_Q10_MAX,            # item 4: 5296 = floor(stock's 169490 / 32): 15 slot units per tick at G 344 = 909 counts/s
  law_hi=768, law_latch_n=188, law_stock_n=134,    # backstop behind H [review 2026-12-10]: above 30 counts against the delivered output for
                                  # a net 0.75 s (leaky counter: a feel word), or stock's own exit count at 134 (the guarantee), hands over [round 4: 134 + 216-tick release = 350 < 375]
  law_toff=384, law_release_n=25, # (used only with a latch) back after 0.1 s below 15 counts
  law_up_q16=524,                 # (used only with a latch) gain back over 0.5 s
  hands_t_on=256, hands_n_on=50,  # HANDS 1 (light): above 10 counts for 200 ms [lead 2026-12-10: 0 false events in 1,886 hands-off min]
  hands_t_off=205, hands_n_off=50,   # cleared after 0.2 s at or below 8 counts
  auth_step_q16=1311,             # item 5: authority ramp 50 ticks = 0.2 s (2.6.4: 85 ticks = 0.34 s)
  seed_n=50,                      # item 5: engage wait 0.2 s (2.6.4: 125 ticks = 0.5 s)
)
_R9A_TAG = ("[proposed 2026-12-10, owner-pending] cal_target_r9a: control/rev27_trial_2026-12-10 (opposing-hand "
            "gain H 24-36 counts, hand-over latch 30 counts / 0.75 s or stock count 134, stock-rate slew, shorter re-engage)")


def _r9a():
  o, t = _r8q()
  o, t = dict(o), dict(t)
  for k, v in R9A_CHANGES.items():
    o[k] = list(v) if isinstance(v, list) else v
    t[k] = _R9A_TAG
  return o, t


# Revision 2.8 TRIAL (drive3_plans/REV28_SELFCHECK_REPORT.md): cal_target_r9b = cal_target_r9a plus the tracking
# self-check and the assisting-hand words, and law_stock_n 134 -> 120 (margin to stock's 375). Owner-pending.
def deg_a(x):
  return [int(round(v * C.A_PER_DEG)) for v in x]


R9B_TC_BAND_DEG = [20.0, 10.0, 5.0, 3.0, 2.0, 1.5]       # error band at 0 / 20 / 40 / 60 / 80 / 120 km/h
R9B_TC_STALL_DEG = [0.0, 40.0, 15.0, 6.0, 4.0, 3.0]      # about half the smallest stall angle at the limit over the plant
                                                         # family (study/s12_stall.py: 88 / 27 / 9 / 4 / 4 deg at 20-120)
R9B_AST_DEG = [90.0, 50.74, 16.54, 8.09, 3.59, 2.16]     # 1.0 m/s^2 past the plan (L 2.7 m, ratio 15.5), knots lowered so
                                                         # the interpolated line stays under it; 90 deg cap at standstill
R9B_CHANGES = dict(
  law_stock_n=120,                # round 5: margin to stock's 375 (worst case 120 + 216 = 336)
  tc_n=250,
  ast_t=256, ast_a=deg_a(R9B_AST_DEG),
)
_R9B_TAG = ("[proposed 2026-12-10, owner-pending] cal_target_r9b: rev 2.8 trial (tracking self-check 1.0 s, assisting "
            "hand above 10 counts in the direction of travel, bound 1 m/s^2 past the plan, stock count 120)")


def _r9b():
  """cal_target_r9b: owner-approved 2026-12-10 (confirmed_cals.DECISION_28), CAL_ID 0x13B7. The block claims the
  pinned set cal_target_r9b, every field: r8q's confirmed values re-tagged to it, and the 16 words that were
  owner-pending (r9a's changes and R9B_CHANGES) tagged confirmed. Tags only: no value changes."""
  name = "cal_target_r9b"
  o, t = _r9a()
  for k, v in R9B_CHANGES.items():
    o[k] = list(v) if isinstance(v, list) else v
    t[k] = _R9B_TAG
  for k in list(t):
    if f"{K.CONFIRMED_TAG} cal_target_r8q:" in t[k]:
      t[k] = t[k].replace(f"{K.CONFIRMED_TAG} cal_target_r8q:", f"{K.CONFIRMED_TAG} {name}: (r8q value)")
    elif k in R9B_APPROVED:
      t[k] = f"{K.CONFIRMED_TAG} {name}: [{K.DECISION_28}] {t[k].replace('owner-pending', 'owner-approved 2026-12-10')}"
    elif k == "law_toff" and o[k] == K.CONFIRMED["cal_target_r8q"][k]:   # r9a re-stated r8q's confirmed value
      t[k] = f"{K.CONFIRMED_TAG} {name}: (r8q value) law_toff"
  return o, t


# the 16 words the owner approved on 2026-12-10 (confirmed_cals.DECISION_28); r9a / r9b words outside the block keep
# their proposal tags (they decide nothing for this block)
R9B_APPROVED = ("auth_step_q16", "law_up_q16", "law_release_n", "w_ref_max", "seed_n", "rl_q10", "hands_t_on", "h_lo",
                "h_k_q16", "h_up_q16", "h_dmin", "h_n", "law_stock_n", "tc_n", "ast_t", "ast_a")


# Revision 3.1 (V5.1, v51_2026-12-14/dropout D4): cal_target_r9c = cal_target_r9b plus two tables. Owner session
# sign-off 2026-12-15 (confirmed_cals.DECISION_31).
# - ffcap_d at the stock limit's floor (862) from 40 km/h up: with 3.1's clamp to dlim the capped part alone can no
#   longer ask for more than the stock limit allows at any speed from 40 km/h (r9b: 1400 at 40, 2208 above).
# - ks_q16 at the knots from 40 km/h up: 18432, 20480, 26624, 34406 (about 45 / 50 / 65 / 84 output units per deg at
#   40 / 60 / 80 / 120 km/h), a fit to hands-off holds in the 15 logged drives (r9b = r8q's 24688, 34592, 31328,
#   43076). The x 0.75 scale first proposed on 2026-12-14 is withdrawn: the result turned on the scale (x 0.52 trips
#   the nominal plant, x 0.68 the 0.6 plant).
R9C_CHANGES = dict(
  ffcap_d=[650, 900, 862, 862, 862, 862],
  ks_q16=[15324, 18729, 18432, 20480, 26624, 34406],
)
_R9C_TAG = ("[proposed 2026-12-15, owner-pending] cal_target_r9c: rev 3.1 (ffcap_d at the stock limit's floor from "
            "40 km/h up, ks_q16 fitted to logged hands-off holds from 40 km/h up)")


def _r9c():
  """cal_target_r9c: owner session sign-off 2026-12-15 (confirmed_cals.DECISION_31). cal_target_r9b with
  R9C_CHANGES. The block claims the pinned set cal_target_r9c, every field: r9b's confirmed tags re-named to it, the
  two changed tables tagged confirmed."""
  name = "cal_target_r9c"
  o, t = _r9b()
  o, t = dict(o), dict(t)
  for k in list(t):
    t[k] = t[k].replace(f"{K.CONFIRMED_TAG} cal_target_r9b:", f"{K.CONFIRMED_TAG} {name}: (r9b value)")
  for k, v in R9C_CHANGES.items():
    o[k] = list(v)
    t[k] = f"{K.CONFIRMED_TAG} {name}: [{K.DECISION_31}] {_R9C_TAG.replace('owner-pending', 'owner-approved 2026-12-15')}"
  return o, t


# Revision 3.3 (V5.3, 2026-12-20): cal_target_r9d = cal_target_r9c (every control-law value unchanged) plus the cal53
# words: v53_en = EN_ALL (items I, J, S, G, K, T, A on) and set_mask 0x130 (assist sets 4, 5 and 8, HAZARDS R-G1;
# safety/SET_MASK_EVIDENCE.md, COMPLIANCE 7; was 0x120 in the first candidate).
# confirmed_cals.DECISION_33.
# rc4: the literal 127 (rc3's EN_ALL, items I..A), so r9d / r9e keep their pinned cal53 now that EN_ALL is 511
R9D_CHANGES = dict(v53_en=127, set_mask=0x130) if getattr(C, "REV33", False) else {}


def _r9d():
  name = "cal_target_r9d"
  o, t = _r9c()
  o, t = dict(o), dict(t)
  for k in list(t):
    t[k] = t[k].replace(f"{K.CONFIRMED_TAG} cal_target_r9c:", f"{K.CONFIRMED_TAG} {name}: (r9c value)")
  for k, v in R9D_CHANGES.items():
    o[k] = v
    t[k] = f"{K.CONFIRMED_TAG} {name}: [{K.DECISION_33}] V5.3 items all on, sets 4, 5 and 8"
  return o, t


# Revision 3.3 (V5.3, owner ruling 2026-12-20): cal_target_r9e = cal_target_r9d with set_mask 0x7FE (every set 1..10).
# Owner decision: not only on sets with evidence. Item G then refuses only an invalid set
# word (0, 11 and above, a non-zero upper byte, A488 / A490 inconsistent): a corrupt-memory defence, not a fleet
# restriction. v53_en unchanged (EN_ALL). confirmed_cals.DECISION_33E. The release calibration of V5.3.
R9E_CHANGES = dict(set_mask=C.SET_MASK_ALL) if getattr(C, "REV33", False) else {}


def _r9e():
  name = "cal_target_r9e"
  o, t = _r9d()
  o, t = dict(o), dict(t)
  for k in list(t):
    t[k] = t[k].replace(f"{K.CONFIRMED_TAG} cal_target_r9d:", f"{K.CONFIRMED_TAG} {name}: (r9d value)")
  for k, v in R9E_CHANGES.items():
    o[k] = v
    t[k] = f"{K.CONFIRMED_TAG} {name}: [{K.DECISION_33E}] every set 1..10 (owner ruling 2026-12-20)"
  return o, t


# rc4 (2026-12-20): cal_target_r9f = cal_target_r9e with v53_en 510 = EN_ALL & ~EN_I: item I off (owner
# decision; built and proven, flags stay in telemetry), item M on
# and item 5a on (EN_U; ruling: the region-2 wrapper behind its own enable). confirmed_cals.DECISION_53F.
R9F_CHANGES = dict(v53_en=510) if getattr(C, "REV33", False) else {}


def _r9f():
  name = "cal_target_r9f"
  o, t = _r9e()
  o, t = dict(o), dict(t)
  for k in list(t):
    t[k] = t[k].replace(f"{K.CONFIRMED_TAG} cal_target_r9e:", f"{K.CONFIRMED_TAG} {name}: (r9e value)")
  for k, v in R9F_CHANGES.items():
    o[k] = v
    t[k] = f"{K.CONFIRMED_TAG} {name}: [{K.DECISION_53F}] item I off, items M and 5a on"
  return o, t


# rc4 (2026-12-20): cal_target_r9g = cal_target_r9f with v53_en 2046 (EN_ALL 2047 less EN_I): items F and V on as well.
# confirmed_cals.DECISION_53G. The test image's calibration (owner's car first); r9f stays the release candidate.
R9G_CHANGES = dict(v53_en=2046) if getattr(C, "REV33", False) else {}


def _r9g():
  name = "cal_target_r9g"
  o, t = _r9f()
  o, t = dict(o), dict(t)
  for k in list(t):
    t[k] = t[k].replace(f"{K.CONFIRMED_TAG} cal_target_r9f:", f"{K.CONFIRMED_TAG} {name}: (r9f value)")
  for k, v in R9G_CHANGES.items():
    o[k] = v
    t[k] = f"{K.CONFIRMED_TAG} {name}: [{K.DECISION_53G}] items F and V on (I off)"
  return o, t


# Freeze 3 (2026-12-21), ruling on O6: cal_target_r9g_allon = cal_target_r9g with v53_en 2047 (EN_ALL, every
# item on). confirmed_cals.DECISION_53GA. The all-items PROOF image only (8.10b and the all-items stages); never released.
R9G_ALLON_CHANGES = dict(v53_en=2047) if getattr(C, "REV33", False) else {}


def _r9g_allon():
  name = "cal_target_r9g_allon"
  o, t = _r9g()
  o, t = dict(o), dict(t)
  for k in list(t):
    t[k] = t[k].replace(f"{K.CONFIRMED_TAG} cal_target_r9g:", f"{K.CONFIRMED_TAG} {name}: (r9g value)")
  for k, v in R9G_ALLON_CHANGES.items():
    o[k] = v
    t[k] = f"{K.CONFIRMED_TAG} {name}: [{K.DECISION_53GA}] every item on (EN_ALL), proof image only"
  return o, t


def _delta(base, delta, tag):
  """cal_target_r5 with `delta` applied; every changed field re-tagged (owner-pending), the rest keep r5's tags."""
  o, t = _r5(base)
  o.update({k: (list(v) if isinstance(v, list) else v) for k, v in delta.items()})
  for k in delta:
    t[k] = tag
  return o, t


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
  # revision 2.6.0
  "cal_target_fb0": lambda: _delta("cal_target_r5", FB0_DELTA, _FB0_TAG),
  "cal_target_r8": lambda: _delta("cal_target_r5", R8_DELTA, _R8_TAG),
  "cal_target_r8f": lambda: _delta("cal_target_r5", R8F_DELTA, _R8_TAG.replace("section 4, R8", "R8Y section 3, R8f")),
  "cal_target_fb0_1205": lambda: _delta("cal_target_r5", FB0_1205_DELTA, _FB0_TAG.replace("w_ref_max 300", "w_ref_max 150")),
  # revision 2.6.1
  "cal_target_r8g": lambda: _delta("cal_target_r5", R8G_DELTA, _R8G_TAG),
  "cal_target_r8k": _r8k,
  "cal_target_r8kx": lambda: _delta("cal_target_r5", R8KX_DELTA, _R8KX_TAG),
  # revision 2.6.3
  "cal_target_r8m": lambda: _r8k_plus(R8M_CHANGES, "r8m = r8k + kv 16 at 0 / 20 km/h, kv_sat 450, w_ref_max 3213 (400 deg/s)"),
  "cal_target_r8n": lambda: _r8n(),
  # revision 2.6.4
  "cal_target_r8p": lambda: _r8p(),
  "cal_target_r8q": lambda: _r8q(),   # revision 2.6.4 final tuning, the proof profile's primary
}


# A/B variant, NOT the default: cal_target_r9a with the swing set of drive3_plans/SWING_REPORT.md section 4 at the 40, 60,
# 80 and 120 km/h knots (the 0 and 20 km/h knots as r9a). Simulated there, not here: tracking 0.35-0.50 to 0.22-0.30
# deg rms at 45-90 km/h, worst 0.3 deg step overshoot at 65 km/h 34 to 49 %, torque rate about +20 %.
R9A_SWING = dict(ks_q16=[33329, 46699, 42293, 58153], kpo_q16=[42112, 44415, 57246, 74025],
                 ki_q16=[354, 456, 454, 544])
# The report's kv_q16 = 4800 at 60 / 80 / 120 km/h is NOT in this block: validate_cal refuses it (ffcap_d + kv_sat must
# not exceed auth_d at a knot where kv_q16 > 0; r8q's ffcap_d leaves no room there). It needs ffcap_d lowered at those
# knots, which is a calibration decision nobody has made.


def _r9a_swing():
  o, t = _r9a()
  for k, v in R9A_SWING.items():
    o[k] = list(o[k][:2]) + list(v)
    t[k] = "[proposed 2026-12-10, owner-pending] cal_target_r9a_swing: SWING_REPORT.md section 4 (A/B candidate)"
  return o, t


if C.REV27_LAW:     # revision 2.7 TRIAL proposal (r8q tracking + override / slew / re-engage); a v9 block only
  SOURCES["cal_target_r9a"] = _r9a
  SOURCES["cal_target_r9a_swing"] = _r9a_swing
  SOURCES["cal_target_r9b"] = _r9b
  SOURCES["cal_target_r9c"] = _r9c      # revision 3.1, owner sign-off 2026-12-15
  if getattr(C, "REV33", False):
    SOURCES["cal_target_r9d"] = _r9d    # revision 3.3 (V5.3), first freeze (sets 4, 5 and 8)
    SOURCES["cal_target_r9e"] = _r9e    # revision 3.3 (V5.3) release: every set 1..10 (owner ruling 2026-12-20)
    if C.EN_ALL & 256:
      SOURCES["cal_target_r9f"] = _r9f  # rc4: item I off, M and 5a on
    if C.EN_ALL & 1024:
      SOURCES["cal_target_r9g"] = _r9g  # rc4: r9f with F and V on
    if C.EN_ALL == 2047:
      SOURCES["cal_target_r9g_allon"] = _r9g_allon  # freeze 3: the all-items proof image (O6), never released


def overrides(name):
  return SOURCES[name]()


def load(name):
  o, t = SOURCES[name]()
  cal = C.cal_values(o, tags=t)
  C.validate_cal(cal)
  return cal


def describe(name):
  try:
    cal = load(name)
  except ValueError as e:    # e.g. a pre-2.8 block that the 2.8 cross rules (auth_at_limit) refuse
    return f"{name}: refused by validate_cal: {e}"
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
