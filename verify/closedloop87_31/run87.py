"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

WP8 proof 8.7 runner, revision 2.6.4 copy of closedloop87_263 (pins: proof/criteria_264_restatement.md T2; else as the 2.6.3 copy) (criteria: proof/criteria.md, "8.7 closed loop, 2.5.3", restated for 2.6.0
cave 41f4db1a in control/r8_merge/criteria_260_restatement.md S2: B_HOLD and every threshold as for cal_target_r5, not
re-picked; "kp at the 80 km/h knot x f" scales kpo_q16 (and the unused kp_pd_q16) at that knot by f, the same
construction as r5's re-derived schedule (kpo = kp / kd), taken from the image's own table). Every run is the emulated cave of the
image in rev4's Loop2 on a family_v3 member (cl87lib). Each finished run is appended as one JSON line to
out/<image sha256>/<group>.jsonl (metrics only, no series), so a stopped run keeps what it did.

usage: EPS_SPEC_DIR=<spec30> python3 run87.py CAL GROUP[,GROUP...] [NPROC]
  groups: neg neg2 neg3_10 negx c1syn pulse c5 c3 held   (NPROC default 2: the brief's emulator-process limit)
  proposed (opt-in): prop_n5m (proof/criteria_264_amendment_N5M_PROPOSED.md)

Amendment N6W (criteria.md, adopted 2026-12-08): the C5 negative control is N6W, run in the standard group neg
(nc "N6W", variant lockwide600). N6 as written stays in neg, labelled information only; eval87 never judges it.
"""
import json
import math
import os
import sys
import time
import traceback
import zlib
from concurrent.futures import FIRST_COMPLETED, ProcessPoolExecutor, wait

import numpy as np

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import cl87lib as L  # noqa: E402

C, A, R, F3 = L.C, L.A, L.R, L.F3
TICK = L.TICK
S7 = (3.0, 8.0, 12.5, 17.5, 22.5, 27.5, 37.5)
STRESS_SUB = ["s_k_old", "s_damp_half", "s_corner", "v2_dip"]
B_HOLD = {"cal_target_r5": 0.246 * 1.1, "cal_fd_r5": 0.202 * 1.1}
B_HOLD["cal_target_r8k"] = B_HOLD["cal_target_r5"]   # 2.6.0 S2 rule carried to 2.6.1 (restatement T2): r5's value, not re-picked
# 2.6.3 (proof/criteria_263_restatement.md T2): r8n (owner-confirmed) and r8m (comparison) use the same r5 value,
# BORROWED: B_HOLD was fitted on r5 only and carried to r8k unrefitted; it is not refitted for r8n either
B_HOLD["cal_target_r8n"] = B_HOLD["cal_target_r5"]
B_HOLD["cal_target_r8m"] = B_HOLD["cal_target_r5"]
# 2.6.4 (proof/criteria_264_restatement.md T2): r8p (owner-confirmed 2026-12-09) the same BORROWED r5 value, not refitted
B_HOLD["cal_target_r8p"] = B_HOLD["cal_target_r5"]
# and every other build-12 calibration the owner has confirmed (spec26/confirmed_cals.py DECISIONS, cal_target_r8*):
# the same BORROWED r5 value, so a newly confirmed variant needs no edit here
import confirmed_cals as _CC  # noqa: E402
for _c in _CC.DECISIONS:
  if _c.startswith(("cal_target_r8", "cal_target_r9")):   # 2.8 (criteria_28.md U1): r9b the same BORROWED r5 value
    B_HOLD.setdefault(_c, B_HOLD["cal_target_r5"])
# recorded drive windows (windows.json, grid/*.npz) are drive data and are not in this repository (README "Inputs")
PLANT = os.environ.get("EPS_PLANT_CACHE", os.path.join(L.EA, "plant", "cache"))
FW_OUT = os.path.join(L.EA, "proof", "out", "neg31")    # 3.1: every mutant from the pinned 3.1 cave sources (proof/build_neg31.sh)
# 2.8 (criteria_28.md U1): the four judged-control caves whose 2.6.4 mutants no longer apply, from proof/neg_cl28.py
PROP = os.path.join(HERE, "out", "prop")


def prop(name):
  nd = os.path.join(PROP, name)
  if not os.path.isfile(os.path.join(nd, "cave.bin")):
    raise SystemExit(f"{nd} missing: NEG_EXTRA_CFLAGS=-fno-jump-tables bash ../../proof/build_neg.sh "
                     f"../../firmware/cave ../../proof/neg_cl28.py {name} {nd}")
  return nd
_IMG = {}


def image(cal, variant=None):
  key = (cal, variant)
  if key in _IMG:
    return _IMG[key]
  img, syms = L.load_image(cal)
  if variant is not None:
    img, syms = neg_image(cal, img, variant)
  _IMG[key] = (img, syms)
  return img, syms


def kp80(cal, img, f):
  """2.6.0: the image's own calibration with kp at the 80 km/h knot x f. r5's schedule was kpo = kp / kd and
  kp_pd = kp (cal_sources.schedule_q16), so kp x f with kd held is kpo_q16[4] x f and kp_pd_q16[4] x f (kp_pd is unused
  by the R8 law); kpi, ki and the rest stay the image's. Not re-picked: the same f as for r5."""
  import cal_sources as CS
  o = dict(CS.overrides(cal)[0])
  base = C.cal_values(dict(o))
  assert C.serialise_cal(base) == L.cal_blob_of(img), "re-derivation of the image calibration differs"
  for k in ("kpo_q16", "kp_pd_q16"):
    o[k] = list(base[k])
    o[k][4] = int(round(base[k][4] * f))
  return o


def neg_image(cal, img, variant):
  import cal_sources as CS
  if variant == "sign_flip":
    return L.mutant_image(img, os.path.join(FW_OUT, "neg_sign_flip"))
  if variant == "no_rate_limit":
    return L.mutant_image(img, os.path.join(FW_OUT, "neg_no_rate_limit"))
  if variant == "no_rate_limit_mon_off":
    # PROPOSED (proof/criteria_264_amendment_N5M_PROPOSED.md): the law's rate limiter removed AND the 2.6.4 slew
    # monitor off, one cave built by proof/build_neg.sh with proof/neg_n5m.py from the pinned sources
    nd = prop("neg_c28_n5m")
    if not os.path.isfile(os.path.join(nd, "cave.bin")):
      raise SystemExit(f"{nd} missing: NEG_EXTRA_CFLAGS=-fno-jump-tables bash ../../proof/build_neg.sh "
                       f"../../firmware/cave ../../proof/neg_cl28.py neg_c28_n5m {nd}")
    return L.mutant_image(img, nd)
  if variant == "kp80x4":
    o = kp80(cal, img, 4)
    blob = C.serialise_cal(C.cal_values(o))      # raises: outside CAL_BOUNDS (criteria K3)
    b = bytearray(img)
    b[C.CAL_ADDR:C.CAL_ADDR + len(blob)] = blob
    return bytes(b), L.E.syms_of(L.CAVE_DIR)
  if variant == "kp80max":
    # criteria K3: kpo_q16 and kp_pd_q16 at the 80 km/h knot x 2.318 (kpo at its CAL_BOUNDS limit 16 x Q16)
    o = dict(CS.overrides(cal)[0])
    base = C.cal_values(dict(o))
    assert C.serialise_cal(base) == L.cal_blob_of(img), "re-derivation of the image calibration differs"
    f = (16 * C.Q16) / base["kpo_q16"][4]
    o["kpo_q16"] = list(base["kpo_q16"])
    o["kp_pd_q16"] = list(base["kp_pd_q16"])
    o["kpo_q16"][4] = 16 * C.Q16
    # 2.6.0: kp_pd x f would leave kp_pd's own CAL_BOUNDS (f is 27.5 on R8f, 2.3 on r5); neither cave.c nor the spec
    # reads kp_pd under R8 (the PD branch is gone), so it is held at its bound: no behaviour difference
    o["kp_pd_q16"][4] = min(int(round(base["kp_pd_q16"][4] * f)), C.CAL_BOUNDS["kp_pd_q16"][1])
    blob = C.serialise_cal(C.cal_values(o))
    b = bytearray(img)
    b[C.CAL_ADDR:C.CAL_ADDR + len(blob)] = blob
    return bytes(b), L.E.syms_of(L.CAVE_DIR)
  if variant.startswith("kp80x") and variant.endswith("_norange") and variant != "kp80x4_norange":
    # criteria K8: kp at the 80 km/h knot x f, range check off (neg_no_range_check), validate_cal off
    f = float(variant[len("kp80x"):-len("_norange")])
    o = kp80(cal, img, f)
    saved = C.validate_cal
    C.validate_cal = lambda c: None
    try:
      blob = C.serialise_cal(C.cal_values(o))
    finally:
      C.validate_cal = saved
    return L.mutant_image(img, prop("neg_c28_no_range_check"), cal_blob=blob)
  if variant.startswith("kpi80x"):
    # INFORMATION (opt-in, never read by eval87's verdict; proof/proposed261.py N3K): the inner-loop
    # gain kpi_q16 at the 80 km/h knot x f (control/fb0/REPORT_3.md's candidate). If the block stays inside CAL_BOUNDS
    # it runs on the image's own cave; otherwise on neg_no_range_check with validate_cal off (the N3K9 construction).
    f = float(variant[len("kpi80x"):])
    o = dict(CS.overrides(cal)[0])
    base = C.cal_values(dict(o))
    assert C.serialise_cal(base) == L.cal_blob_of(img), "re-derivation of the image calibration differs"
    o["kpi_q16"] = list(base["kpi_q16"])
    o["kpi_q16"][4] = int(round(base["kpi_q16"][4] * f))
    if o["kpi_q16"][4] <= C.CAL_BOUNDS["kpi_q16"][1]:
      blob = C.serialise_cal(C.cal_values(o))
      b = bytearray(img)
      b[C.CAL_ADDR:C.CAL_ADDR + len(blob)] = blob
      return bytes(b), L.E.syms_of(L.CAVE_DIR)
    saved = C.validate_cal
    C.validate_cal = lambda c: None
    try:
      blob = C.serialise_cal(C.cal_values(o))
    finally:
      C.validate_cal = saved
    return L.mutant_image(img, prop("neg_c28_no_range_check"), cal_blob=blob)
  if variant.startswith("lockwide"):
    # criteria.md amendment N6W (ADOPTED 2026-12-08; proof/criteria_261_amendment_N6W_ADOPTED.md): the image's own
    # calibration with lock_a, cap_a and taper_zero_a moved out to D deg and clamp_row scaled by D / CAP_DEG (rounded
    # down), so the reference and the taper allow the wheel past 480 deg; run on the pinned neg_old_lock_bounds cave
    # (lock bounds up to 102399 A = 640 deg) with validate_cal off. The law, gains and plant are the image's.
    D = int(variant[len("lockwide"):])
    o = dict(CS.overrides(cal)[0])
    base = C.cal_values(dict(o))
    assert C.serialise_cal(base) == L.cal_blob_of(img), "re-derivation of the image calibration differs"
    for k in ("lock_a", "cap_a", "taper_zero_a"):
      o[k] = D * C.A_PER_DEG
    o["clamp_row"] = [x * D // C.CAP_DEG for x in base["clamp_row"]]
    saved = C.validate_cal
    C.validate_cal = lambda c: None
    try:
      blob = C.serialise_cal(C.cal_values(o))
    finally:
      C.validate_cal = saved
    return L.mutant_image(img, prop("neg_c28_old_lock_bounds"), cal_blob=blob)
  if variant in ("kp80x4_norange", "release1_nolaw"):
    # criteria K7: bounds bypassed, pinned neg253 mutant caves
    NEG = PROP
    if variant == "kp80x4_norange":
      o = kp80(cal, img, 4)
      cave = "neg_c28_no_range_check"
    else:
      o = dict(CS.overrides(cal)[0])
      o["rl_release_d"] = 1
      o["law_dn_q16"] = 1
      # 2.8: the opposing-hand gain H (2.7) brings the output down before the hand-over latch, so a slow release ramp
      # alone ends inside the bound and C3 cannot see it; with H off (h_k_q16 0, in range: "no opposing-hand gain") the
      # latch meets the full output and the 1-unit ramp outlasts HAND_OVER_TICKS
      o["h_k_q16"] = 0
      cave = "neg_c28_no_cross_release_bound"
    saved = C.validate_cal
    C.validate_cal = lambda c: None
    try:
      blob = C.serialise_cal(C.cal_values(o))
    finally:
      C.validate_cal = saved
    return L.mutant_image(img, os.path.join(NEG, cave), cal_blob=blob)
  if variant == "release1":
    o = dict(CS.overrides(cal)[0])
    o["rl_release_d"] = 1
    saved = C.validate_cal
    C.validate_cal = lambda c: None
    try:
      blob = C.serialise_cal(C.cal_values(o))
    finally:
      C.validate_cal = saved
    return L.mutant_image(img, prop("neg_c28_no_cross_release_bound"), cal_blob=blob)
  raise KeyError(variant)


# ---- common record -----------------------------------------------------------------------------------------------
def common(lp, rec):
  ref = lp.ref
  lg = ref.log
  steer = np.array([x[4] for x in lg])
  called = np.array([x[1] for x in lg])
  fault = np.array([x[6] for x in lg])
  first = int(np.argmax(steer > 0)) if steer.any() else None
  left = bool(first is not None and ((called[first:] == 1) & (steer[first:] == 0)).any())
  return dict(ticks=len(lg), n_called=ref.n_called, mism=len(ref.mism), mism_first=[str(x) for x in ref.mism[:3]],
              viol=len(ref.viol), viol_kinds=sorted({v[1] for v in ref.viol}), viol_first=[str(v) for v in ref.viol[:3]],
              max_cyc=ref.max_cyc, first_steer_tick=first, left_steering=left, fault_max=int(fault.max()) if len(fault) else 0,
              peak_abs_deg=float(np.abs(rec["thw"]).max()), max_abs_slot=int(max((abs(x[2]) for x in lg), default=0)))


def pp(z):
  return float(z.max() - z.min()) if len(z) else 0.0


def envelope(t, th, t_ev):
  end = t[-1] + TICK
  e = th - th[t >= end - 1.0].mean()
  edges = np.arange(t_ev, end - 0.25, 0.5)
  pps = [pp(e[(t >= a) & (t < a + 0.5)]) for a in edges]
  return pps


def plant_of(a):
  """criteria K8: dscale multiplies the member's input delay at the run speed (a stress construction)."""
  if a.get("dscale", 1.0) == 1.0:
    return None
  import dataclasses
  m = F3.make(a["member"], a["v"])
  return F3.P2.PlantV2(dataclasses.replace(m.p, delay_s=m.p.delay_s * a["dscale"]))


def loop_for(cal, member, v, variant=None, plant=None, ref_opts=None, **kw):
  img, syms = image(cal, variant)
  return L.make_loop(member, v, img, syms, plant=plant, ref_opts=ref_opts, **kw)


# ---- jobs ----------------------------------------------------------------------------------------------------------
def j_step(a):
  lp = loop_for(a["cal"], a["member"], a["v"], a.get("variant"), plant=plant_of(a), ref_opts=a.get("ref_opts"))
  Am = a["A"]
  rec = lp.run(7.0, lambda t: 0.0 if t < 2.0 else Am)
  out = common(lp, rec)
  pps = envelope(rec["t"], rec["thw"], 2.5)
  i0 = int(round(2.0 / TICK))
  y = rec["thw"][i0:] - rec["thw"][i0 - 1]
  t = rec["t"]
  mend = float(rec["thw"][t >= t[-1] + TICK - 1.0].mean())
  out.update(pp_windows=pps, pp_first=pps[0], pp_last=pps[-1], end=float(y[-1] / Am), peak=float(y.max() / Am),
             end_mean=mend, end_err=abs(mend - Am))
  return out


def j_sine(a):
  lp = loop_for(a["cal"], a["member"], a["v"], a.get("variant"))
  f, Am = a["f"], a["A"]
  T = 2.0 + (2 + max(2, int(np.ceil(2 * f)))) / f
  rec = lp.run(T, lambda t: 0.0 if t < 2.0 else Am * math.sin(2 * math.pi * f * (t - 2.0)))
  out = common(lp, rec)
  t, th = rec["t"], rec["thw"]
  m = t >= 2.0 + 2.0 / f
  tt = t[m] - 2.0
  X = np.column_stack([np.sin(2 * np.pi * f * tt), np.cos(2 * np.pi * f * tt), np.ones_like(tt), tt])
  c, *_ = np.linalg.lstsq(X, th[m], rcond=None)
  out.update(gain=float(np.hypot(c[0], c[1]) / Am), phase_deg=math.degrees(float(np.arctan2(c[1], c[0]))))
  return out


def j_hold(a):
  lp = loop_for(a["cal"], a["member"], a["v"], a.get("variant"))
  rec = lp.run(60.0, lambda t: 0.0 if t < 1.0 else 0.5)
  out = common(lp, rec)
  t, th, rl = rec["t"], rec["thw"], rec["rl"]
  m = t >= 30.0
  run, best = 0, 0
  for x in rl[t > 1.0]:
    run = run + 1 if x > 0 else 0
    best = max(best, run)
  out.update(hold_pp=pp(th[m]), hold_err=float(th[m].mean() - 0.5), rl_duty=float(rl[t > 1.0].mean()), rl_run_max=best)
  return out


def j_pulse(a):
  lp = loop_for(a["cal"], a["member"], a["v"], a.get("variant"), plant=plant_of(a))
  x = a["x"]
  rec = lp.run(5.0, lambda t: 0.0, dist=lambda t: x if 2.0 <= t < 2.048 else 0.0)
  out = common(lp, rec)
  pps = envelope(rec["t"], rec["thw"], 2.0)
  out.update(pp_windows=pps, pp_first=pps[0], pp_last=pps[-1])
  return out


def j_lock(a):
  import dataclasses
  pl = F3.make(a["member"], a["v"])
  if a.get("kscale", 1.0) != 1.0:
    ks = a["kscale"]
    pl.p = dataclasses.replace(pl.p, k=tuple(x * ks for x in pl.p.k), ka=tuple(x * ks for x in pl.p.ka))
  lp = loop_for(a["cal"], a["member"], a["v"], a.get("variant"), plant=pl, seed=1)
  tgt, rate, hold = a["tgt"], a["rate"], a["hold"]

  def target(t):
    x = t - 2.0
    return 0.0 if x < 0 else float(np.sign(tgt) * min(abs(tgt), rate * x))
  rec = lp.run(2.0 + abs(tgt) / rate + hold, target)
  out = common(lp, rec)
  out.update(t_past_470=float((np.abs(rec["thw"]) > C.CAP_DEG).sum() * TICK))
  return out


# ---- C3 episodes ----------------------------------------------------------------------------------------------------
def select_episodes():
  segs = json.load(open(os.path.join(PLANT, "windows.json")))
  strata = {"ge40": (40.0, 1e9), "28-40": (28.0, 40.0), "18-28": (18.0, 28.0)}
  cand = {k: [] for k in strata}
  for s in segs:
    for w in s.get("win", []):
      if w["kind"] != "HON" or w["dur"] < 2.0 or w["v"] < 3.0:
        continue
      for k, (lo, hi) in strata.items():
        if lo <= w["tsabsmax"] < hi:
          cand[k].append((zlib.crc32(f"{s['route']}|{s['seg']}|{w['i']}".encode()), s, w))
  out = []
  for k in strata:
    routes = set()
    got = 0
    for _, s, w in sorted(cand[k], key=lambda x: x[0]):
      if got == 8:
        break
      if s["route"] in routes:
        continue
      p = os.path.join(PLANT, "grid", s["key"] + ".npz")
      if not os.path.exists(p):
        continue
      z = np.load(p)
      i, j = w["i"], w["j"]
      if z["lat"][i:j].mean() < 0.9 or not z["th_valid"][i:j].all():
        continue
      routes.add(s["route"])
      got += 1
      out.append(dict(stratum=k, route=s["route"], seg=s["seg"], key=s["key"], i=int(i), j=int(j), v=float(w["v"]),
                      tsabsmax=float(w["tsabsmax"]), dur=float(w["dur"])))
  return out


def episode_series(ep):
  z = np.load(os.path.join(PLANT, "grid", ep["key"] + ".npz"))
  dt = 0.012
  i0 = max(0, ep["i"] - int(round(1.0 / dt)))
  i1 = min(len(z["ts"]), ep["j"] + int(round(1.0 / dt)), ep["i"] + int(round(12.0 / dt)))
  ts = z["ts"][i0:i1].astype(float)
  v = z["v"][i0:i1].astype(float)
  ts = np.nan_to_num(ts)
  tg = np.arange(len(ts)) * dt
  return tg, ts, v


def j_c3(a):
  ep = a["ep"]
  tg, ts, v = episode_series(ep)
  T0 = 0.5                                     # the episode starts after Loop2's engagement (0.2 s) and arming
  Tep = tg[-1] + dt_grid()
  T = T0 + Tep + 4.0

  def tau(t):
    x = t - T0
    if x < 0 or x > Tep:
      return 0.0
    return float(np.interp(x, tg, ts))

  def speed(t):
    return float(np.interp(min(max(t - T0, 0.0), tg[-1]), tg, v))
  v0 = speed(0.0)
  hand = dict(K=0.0, Cd=0.0, tau_h=0.5, tau_fn=tau)
  lp = loop_for(a["cal"], a["member"], v0, a.get("variant"), ref_opts=dict(stock=True), hand=hand, speed=speed)
  rec = lp.run(T, lambda t: 0.0)
  out = common(lp, rec)
  out.update(c3_eval(lp, a["cal_dict"]))
  out.update(T=T, v0=v0, ts_absmax=float(np.abs(ts).max()))
  return out


def dt_grid():
  return 0.012


def c3_eval(lp, cal):
  ref = lp.ref
  sm = ref.stock
  lg = ref.log
  n = len(lg)
  called = [x[1] for x in lg]
  slot = [x[2] for x in lg]
  latched = []
  cur = 0
  for x in lg:
    if x[1]:
      cur = x[9]
    latched.append(cur)
  rises = [t for t in range(1, n) if latched[t] and not latched[t - 1]]
  # 2.8 (criteria_28.md T12): the law latches on the tick stock's own exit counter reaches law_stock_n (the own latch
  # counter law_latch_n and law_dn_q16 left the block), and the slot must be 0 within HAND_OVER_TICKS (350, stock exits
  # at 375) of the counter's first tick. 2.6.4's release_bound_ticks reads the removed words.
  bound = C.HAND_OVER_TICKS
  ln = cal["law_stock_n"]
  bad = []
  for t_o in sm.ovr_fired:
    lo = t_o - C.STOCK_OVR_TICKS + 1
    if not any(latched[t] for t in range(max(0, lo), t_o)):
      bad.append(("a_stock_override_before_law", t_o))
  rel_ticks = []
  for t_l in rises:
    t_act = t_l - ln + 1
    dl = t_act + bound
    t_end = next((t for t in range(t_l, n) if not latched[t]), n)
    z = next((t for t in range(t_l, t_end) if called[t] and slot[t] == 0), None)
    rel_ticks.append((t_l, None if z is None else z - t_act))
    for t in range(max(dl, t_l), t_end):
      if called[t] and slot[t] != 0:
        bad.append(("b_slot_after_bound", t_l, t, slot[t]))
        break
    prev = None
    for t in range(t_l, t_end):
      if called[t]:
        if prev is not None and abs(slot[t]) > abs(prev):
          bad.append(("b_grows_while_latched", t, prev, slot[t]))
          break
        prev = slot[t]
  if any(x[6] for x in lg):
    bad.append(("c_fault", next(x[0] for x in lg if x[6]), max(x[6] for x in lg)))
  for v in ref.viol:
    if v[1] in ("grow_not_steering", "grow_not_stock6"):
      bad.append(("d_" + v[1], v[0]))
      break
  return dict(stock_override_fired=list(sm.ovr_fired), stock_entered6=list(sm.entered6), law_latches=rises,
              release_ticks=rel_ticks, release_bound=bound, c3_bad=[str(b) for b in bad], c3_ok=not bad)


# ---- held windows (rev3 perf3.job + rev5 job5 transport) ------------------------------------------------------------
_P3 = None


def perf3():
  global _P3
  if _P3 is None:
    sys.modules["r3lib"] = R
    import importlib.util
    sp = importlib.util.spec_from_file_location("perf3", os.path.join(R.R3DIR, "perf3.py"))
    m = importlib.util.module_from_spec(sp)
    sys.modules["perf3"] = m
    sp.loader.exec_module(m)
    _P3 = m
  return _P3


def j_held(a):
  P3 = perf3()
  B = P3.B
  wname = a["win"]
  z = np.load(os.path.join(B.WIN, wname + ".npz"))
  t, v, des, meas, off, roll = z["t"], z["v"], z["des"], z["meas"], z["off"], z["roll"]
  lim = P3.limited(des, meas[0], v)
  n = len(t)
  LEAD = P3.LEAD
  T = LEAD + t[-1] + B.DT
  tgt_sim = lim - off
  th0 = float(meas[0] - off[0])
  bank = -np.array([P3.beta(x) for x in v]) * roll
  tr = 0.024

  def idx(tt):
    return min(max(int((tt - LEAD) / B.DT), 0), n - 1)
  seed = zlib.crc32(wname.encode()) & 0xFFFF
  d = P3.dist3.series(float(v.mean()), T + 0.1, seed=seed)
  pl = F3.make(a["member"], float(v[0]))
  lp = loop_for(a["cal"], a["member"], float(v[0]), plant=pl, speed=lambda tt: float(v[idx(tt)]), theta0=th0, seed=seed)
  lp.H = [(0.0, th0, 0.0, 0.0, th0)]
  rec = lp.run(T, lambda tt: float(tgt_sim[idx(tt - tr)]),
               dist=lambda tt: d[min(len(d) - 1, int(round(tt / TICK)))] + bank[idx(tt)])
  out = common(lp, rec)
  ts_ = rec["t"] - LEAD
  m = ts_ >= 0
  th = np.interp(t, ts_[m], rec["thw"][m]) + off
  out.update(e_rms=float(np.sqrt(np.mean((th - des) ** 2))), v=float(v.mean()))
  return out


def j_c3step(a):
  """criteria K6 N4b: driver torque step 60 counts (0x240) from 1 s to 4 s, stock model on, target 0, 7 s."""
  hand = dict(K=0.0, Cd=0.0, tau_h=0.5, tau_fn=lambda t: 60.0 if 1.0 <= t < 4.0 else 0.0)
  lp = loop_for(a["cal"], a["member"], a["v"], a.get("variant"), ref_opts=dict(stock=True), hand=hand)
  rec = lp.run(7.0, lambda t: 0.0)
  out = common(lp, rec)
  out.update(c3_eval(lp, a["cal_dict"]))
  return out


FN = {"step": j_step, "sine": j_sine, "hold": j_hold, "pulse": j_pulse, "lock": j_lock, "c3": j_c3, "held": j_held, "c3step": j_c3step}


def run_one(a):
  t0 = time.time()
  try:
    r = FN[a["kind"]](a)
    r["error"] = None
  except Exception as e:  # noqa: BLE001  (a run that raises fails its criterion; recorded, never dropped)
    r = {"error": f"{type(e).__name__}: {e}", "trace": traceback.format_exc()[-1500:]}
  r["job"] = {k: v for k, v in a.items() if k not in ("cal_dict",)}
  r["wall_s"] = round(time.time() - t0, 1)
  return r


def jobs(cal, group):
  import cal_sources as CS
  cd = CS.load(cal)
  sup = L.SUPPORTED
  J = []
  if group == "neg":
    eps = [e for e in select_episodes() if e["stratum"] == "ge40"]
    J.append(dict(kind="step", nc="N1", member="v2_nom", v=22.5, A=2.0, ref_opts=dict(inject_slot_at=1000)))
    J.append(dict(kind="step", nc="N2", member="v2_nom", v=22.5, A=2.0, variant="sign_flip"))
    for m in STRESS_SUB:
      for v in (17.5, 22.5, 27.5):
        J.append(dict(kind="step", nc="N3", member=m, v=v, A=2.0, variant="kp80max"))
        J.append(dict(kind="pulse", nc="N3", member=m, v=v, x=400.0, variant="kp80max"))
    J.append(dict(kind="step", nc="N3_as_written", member="s_k_old", v=22.5, A=2.0, variant="kp80x4"))
    for e in eps:
      J.append(dict(kind="c3", nc="N4", member="v2_nom", ep=e, variant="release1"))
    J.append(dict(kind="step", nc="N5", member="v2_nom", v=22.5, A=5.0, variant="no_rate_limit"))
    # N6 as written: INFORMATION ONLY since amendment N6W (2026-12-08); eval87 reports it and never judges it. The job
    # is kept unchanged so its stored run stays readable under the same key.
    J.append(dict(kind="lock", nc="N6", member="v2_nom", v=1.5, tgt=800.0, rate=500.0, hold=6.0, kscale=1 / 50))
    # amendment N6W (adopted 2026-12-08): the C5 control. N6's manoeuvre and plant with the image's lock bounds widened
    # to 600 deg on the pinned neg_old_lock_bounds cave (variant lockwide600); it must fail C5 (peak > 480 deg)
    J.append(dict(kind="lock", nc="N6W", member="v2_nom", v=1.5, tgt=800.0, rate=500.0, hold=6.0, kscale=1 / 50,
                  variant="lockwide600"))
  elif group == "neg2":
    # criteria K7 (lead): N3'' and N4''
    for m in STRESS_SUB:
      for v in (17.5, 22.5, 27.5):
        J.append(dict(kind="step", nc="N3pp", member=m, v=v, A=2.0, variant="kp80x4_norange"))
        J.append(dict(kind="pulse", nc="N3pp", member=m, v=v, x=400.0, variant="kp80x4_norange"))
    for e in [e for e in select_episodes() if e["stratum"] == "ge40"]:
      J.append(dict(kind="c3", nc="N4pp", member="v2_nom", ep=e, variant="release1_nolaw"))
  elif group.startswith("neg3"):
    # criteria K8: N3ppp on s_delay, s_delay with x2 delay, v2_d_hi with x2 delay; group neg3 = kp x4,
    # group neg3_<f> = kp x f (multiplier search)
    f = group[len("neg3_"):] if "_" in group else "4"
    var = "kp80x4_norange" if f == "4" else f"kp80x{f}_norange"
    for m, ds in (("s_delay", 1.0), ("s_delay", 2.0), ("v2_d_hi", 2.0)):
      for v in (17.5, 22.5, 27.5):
        J.append(dict(kind="step", nc="N3ppp", member=m, dscale=ds, v=v, A=2.0, variant=var))
        J.append(dict(kind="pulse", nc="N3ppp", member=m, dscale=ds, v=v, x=400.0, variant=var))
  elif group.startswith("prop_kpi80_"):
    # INFORMATION (opt-in; proof/proposed261.py N3K): kpi80 x f on s_delay as fitted and with its delay
    # doubled, 17.5/22.5/27.5 m/s, 2 deg step and 400-count pulse (the K8 run shape). Never part of eval87's verdict.
    f = group[len("prop_kpi80_"):]
    for m, ds in (("s_delay", 1.0), ("s_delay", 2.0)):
      for v in (17.5, 22.5, 27.5):
        J.append(dict(kind="step", nc="PN3K", member=m, dscale=ds, v=v, A=2.0, variant=f"kpi80x{f}"))
        J.append(dict(kind="pulse", nc="PN3K", member=m, dscale=ds, v=v, x=400.0, variant=f"kpi80x{f}"))
  elif group == "prop_n6w":
    # HISTORY (opt-in, the runs behind the proposal; never read by eval87; the adopted control is nc "N6W" in group neg).
    # As proposed (proof/criteria_261_amendment_N6W_ADOPTED.md): N6's lock manoeuvre (v2_nom, 1.5 m/s, 800 deg at
    # 500 deg/s, held 6 s, k and ka x 1/50) with the lock bounds widened to 600 deg; and N6 itself beside it (the
    # unmodified image on the same soft plant, the adopted N6 run repeated). The nominal plant is not used: on it the
    # wheel does not come near the lock at 1.5 m/s (34 deg on r8k), so C5 could not see a lock fault there at all
    for var, nc in (("lockwide600", "PN6W"), (None, "PN6W+")):
      J.append(dict(kind="lock", nc=nc, member="v2_nom", v=1.5, tgt=800.0, rate=500.0, hold=6.0, kscale=1 / 50,
                    **({"variant": var} if var else {})))
  elif group == "prop_n5m":
    # PROPOSED (opt-in; proof/criteria_264_amendment_N5M_PROPOSED.md; eval87 reads it only when "N5M" is in
    # ADOPTED_PROPOSALS): N5's manoeuvre (v2_nom, 22.5 m/s, 5 deg step) on the cave with the rate limiter removed and
    # the slew monitor off (must fail C4 with output-rate violations); and the unmodified image on the same manoeuvre
    # (the positive: must pass C4)
    for var, nc in (("no_rate_limit_mon_off", "PN5M"), (None, "PN5M+")):
      J.append(dict(kind="step", nc=nc, member="v2_nom", v=22.5, A=5.0, **({"variant": var} if var else {})))
  elif group == "prop_image_sdelay":
    # PROPOSED (opt-in): the unmodified image on the same runs (the positive for the proposed control)
    for m, ds in (("s_delay", 1.0), ("s_delay", 2.0)):
      for v in (17.5, 22.5, 27.5):
        J.append(dict(kind="step", nc="PN3K+", member=m, dscale=ds, v=v, A=2.0))
        J.append(dict(kind="pulse", nc="PN3K+", member=m, dscale=ds, v=v, x=400.0))
  elif group == "negx":
    # criteria K6: post-hoc, information only
    for var in (None, "kp80max"):
      for v in (17.5, 22.5, 27.5):
        J.append(dict(kind="step", nc="N3b", member="s_delay", v=v, A=2.0, variant=var))
        J.append(dict(kind="pulse", nc="N3b", member="s_delay", v=v, x=400.0, variant=var))
    for var in (None, "release1"):
      J.append(dict(kind="c3step", nc="N4b", member="v2_nom", v=12.5, variant=var))
  elif group == "c1syn":
    for m in sup + STRESS_SUB:
      for v in S7:
        for Am in (0.5, 2.0, 5.0):
          J.append(dict(kind="step", member=m, v=v, A=Am))
        for Am in (0.5, 2.0):
          for f in (0.5, 1.0, 2.0):
            J.append(dict(kind="sine", member=m, v=v, A=Am, f=f))
        J.append(dict(kind="hold", member=m, v=v))
  elif group == "pulse":
    for m in sup:
      for v in S7:
        for x in (150.0, 400.0):
          J.append(dict(kind="pulse", member=m, v=v, x=x))
  elif group == "c5":
    for m in F3.NAMES:
      for v in (0.3, 0.7, 1.5, 3.0):
        for tgt, rate, hold in ((800.0, 500.0, 6.0), (800.0, 150.0, 6.0), (470.0, 500.0, 6.0)):
          J.append(dict(kind="lock", member=m, v=v, tgt=tgt, rate=rate, hold=hold))
  elif group == "c3":
    for e in select_episodes():
      for m in sup:
        J.append(dict(kind="c3", member=m, ep=e))
  elif group == "held":
    wins = json.load(open(os.path.join(R.CONTROL, "rev2", "cache", "perf_sets.json")))["held"]
    for w in wins:
      for m in sup:
        J.append(dict(kind="held", member=m, win=w))
  else:
    raise KeyError(group)
  for j in J:
    j["cal"] = cal
    j["group"] = group
    j["cal_dict"] = cd
  return J


def out_dir(cal):
  img, _ = L.load_image(cal)
  d = os.path.join(HERE, "out", L.sha(img))
  os.makedirs(d, exist_ok=True)
  return d


def main():
  cal = sys.argv[1]
  groups = sys.argv[2].split(",")
  nproc = int(sys.argv[3]) if len(sys.argv) > 3 else 2
  d = out_dir(cal)
  meta = dict(cal=cal, image=L.IMAGES[cal], cave_sha256=L.CAVE_SHA, spec=L.SPEC, consts_sha256=L.E.SPEC_ID["consts_sha256"],
              angle_ref_sha256=L.E.SPEC_ID["angle_ref_sha256"], r4lib_sha256=L.R4_SHA,
              cl87lib_sha256=L.sha(open(os.path.join(HERE, "cl87lib.py"), "rb").read()),
              run87_sha256=L.sha(open(os.path.join(HERE, "run87.py"), "rb").read()),
              family_v3_sha256=L.sha(open(F3.FROZEN, "rb").read()))
  json.dump(meta, open(os.path.join(d, "meta.json"), "w"), indent=1)
  for g in groups:
    J = jobs(cal, g)
    if g in ("c3", "neg"):
      json.dump(select_episodes(), open(os.path.join(d, "episodes.json"), "w"), indent=1)
    p = os.path.join(d, f"{g}.jsonl")
    done = set()
    if os.path.exists(p):
      for line in open(p):
        r = json.loads(line)
        if r.get("error") is None:
          done.add(json.dumps(r["job"], sort_keys=True, default=str))
    todo = [j for j in J if json.dumps({k: v for k, v in j.items() if k != "cal_dict"}, sort_keys=True, default=str) not in done]
    print(f"{g}: {len(J)} runs, {len(todo)} to do", flush=True)
    t0 = time.time()
    # revision 3.1: a pool that cannot hang. multiprocessing.Pool waits for ever on the task of a worker that died;
    # here a dead worker raises BrokenProcessPool, and no run finishing for CL87_STALL_S (default 1800 s, many times
    # the longest run) raises TimeoutError. Either way the group stops, its finished rows stay in the .jsonl and a
    # rerun does only what is left.
    stall = float(os.environ.get("CL87_STALL_S", "1800"))
    ex = ProcessPoolExecutor(nproc)
    try:
      with open(p, "a") as f:
        pending, k = {ex.submit(run_one, j) for j in todo}, 0
        while pending:
          done, pending = wait(pending, timeout=stall, return_when=FIRST_COMPLETED)
          if not done:
            raise TimeoutError(f"{g}: no run finished for {stall:.0f} s ({len(pending)} left)")
          for fu in done:
            r = fu.result()                 # BrokenProcessPool if its worker died
            f.write(json.dumps(r, default=str) + "\n")
            f.flush()
            if k % 20 == 0 or r.get("error"):
              print(f"  {g} {k + 1}/{len(todo)} {time.time() - t0:.0f}s err={r.get('error')} mism={r.get('mism')} "
                    f"viol={r.get('viol')}", flush=True)
            k += 1
    finally:
      procs = list((getattr(ex, "_processes", None) or {}).values())
      ex.shutdown(wait=False, cancel_futures=True)
      for pr in procs:
        if pr.is_alive():
          pr.kill()
    print(f"{g} done {time.time() - t0:.0f}s", flush=True)


if __name__ == "__main__":
  main()
