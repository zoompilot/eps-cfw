"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

WP8 proof 8.7 evaluator: applies proof/criteria.md "8.7 closed loop, 2.5.3" (with K1-K5) to the run87.py results of one
image (verify/closedloop87/out/<image sha256>/*.jsonl). The expected run list is re-enumerated from run87.jobs, so a
missing run is reported, never skipped. Writes out/<sha>/eval87.json and prints a summary.

usage: EPS_SPEC_DIR=<spec29> python3 eval87.py CAL   (revision 2.9 copy of closedloop87_28, criteria_29 U1)

Amendment N6W (criteria.md, adopted 2026-12-08, owner: "Accept stricter test"): the C5 negative control in the verdict
is N6W (run87 group neg, nc "N6W"), in place of N6. N6 as written is reported under "N6_as_written_information_only"
and never enters the verdict, whatever its outcome.
"""
import json
import os
import sys

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import run87 as RN  # noqa: E402

L, C = RN.L, RN.C
SUP = set(L.SUPPORTED)


# the negative controls in the verdict (criteria K7, K9; amendment N6W 2026-12-08: N6W in place of N6)
JUDGED_CONTROLS = {"N1", "N2", "N3K9", "N4pp", "N5", "N6W"}
# Amendments to the control set, one name each, switched on only after the owner adopts them in criteria.md. With the
# set empty the verdict is the one before any of them. "N5M" (criteria.md amendment N5M, adopted by the owner
# 2026-12-09; proof/criteria_264_amendment_N5M_ADOPTED.md): the C4 control is PN5M (run87 group prop_n5m, the rate
# limiter removed AND the slew monitor off) in place of N5, and N5 as written is reported as information only.
ADOPTED_PROPOSALS = frozenset({"N5M"})


def judged_controls(adopted=None):
  adopted = ADOPTED_PROPOSALS if adopted is None else adopted
  return (JUDGED_CONTROLS - {"N5"}) | {"N5M"} if "N5M" in adopted else set(JUDGED_CONTROLS)


def key(j):
  return json.dumps({k: v for k, v in j.items() if k not in ("cal_dict",)}, sort_keys=True, default=str)


def load(d, group):
  p = os.path.join(d, group + ".jsonl")
  out = {}
  if os.path.exists(p):
    for line in open(p):
      r = json.loads(line)
      out[key(r["job"])] = r          # a later line for the same job (a re-run after an error) wins
  return out


def c2_run(r, B):
  """C2 rules on one run (step, pulse or hold). Returns a list of reasons it fails (empty = pass)."""
  why = []
  if r.get("error"):
    return [f"error {r['error']}"]
  if r.get("first_steer_tick") is None:
    return ["never STEERING (K5)"]
  if r.get("left_steering"):
    why.append("left STEERING")
  if r.get("fault_max"):
    why.append(f"fault {r['fault_max']}")
  k = r["job"]["kind"]
  if k in ("step", "pulse"):
    if r["pp_last"] > max(0.5 * r["pp_first"], B):
      why.append(f"envelope pp_last {r['pp_last']:.3f} > max(0.5 x {r['pp_first']:.3f}, {B:.3f})")
  if k == "step" and r["end_err"] > abs(r["job"]["A"]) + 0.1:
    why.append(f"K2 end {r['end_mean']:.3f} vs A {r['job']['A']}")
  if k == "hold":
    if r["hold_pp"] > B:
      why.append(f"hold p-p {r['hold_pp']:.3f} > {B:.3f}")
    if r["rl_run_max"] > 250:
      why.append(f"rate limiter pinned {r['rl_run_max']} ticks")
  return why


def c3_run(r):
  if r.get("error"):
    return [f"error {r['error']}"]
  if r.get("first_steer_tick") is None:
    return ["never STEERING (K5)"]
  return list(r["c3_bad"])


def c4_run(r):
  if r.get("error"):
    return [f"error {r['error']}"]
  return [f"{r['viol']} violations {r['viol_kinds']} {r['viol_first'][:2]}"] if r["viol"] else []


def evaluate(cal):
  d = RN.out_dir(cal)
  B = RN.B_HOLD[cal]
  img, _ = L.load_image(cal)
  sha = L.sha(img)
  res = {"image_sha256": sha, "cal": cal, "dir": d, "B_deg": B, "release_bound_ticks": None}
  data_neg2 = load(d, "neg2")               # criteria K7
  exp_neg2 = [key(j) for j in RN.jobs(cal, "neg2")]
  data_neg2 = {k: data_neg2[k] for k in exp_neg2 if k in data_neg2}
  data, expected, missing = {}, {}, {}
  for g in ("c1syn", "pulse", "c5", "c3", "held", "neg"):
    data[g] = load(d, g)
    expected[g] = [key(j) for j in RN.jobs(cal, g)]
    missing[g] = [k for k in expected[g] if k not in data[g]]
  res["runs"] = {g: {"expected": len(expected[g]), "present": len(expected[g]) - len(missing[g]),
                     "errors": sum(1 for k in expected[g] if k in data[g] and data[g][k].get("error"))} for g in data}
  res["missing"] = {g: v[:5] for g, v in missing.items() if v}
  res["meta"] = json.load(open(os.path.join(d, "meta.json"))) if os.path.exists(os.path.join(d, "meta.json")) else None

  def runs(g, pred=lambda r: True):
    return [data[g][k] for k in expected[g] if k in data[g] and pred(data[g][k])]

  # ---- C1 ----
  c1 = runs("c1syn") + runs("held")
  bad1 = [(r["job"], r.get("error") or f"{r['mism']} mismatching ticks {r['mism_first'][:1]}") for r in c1
          if r.get("error") or r["mism"]]
  inc1 = len(missing["c1syn"]) + len(missing["held"])
  res["C1"] = {"result": "pass" if not bad1 and not inc1 else "fail", "runs": len(c1), "missing": inc1,
               "failing": [str(x) for x in bad1[:10]], "n_failing": len(bad1),
               "ticks_compared": sum(r.get("n_called", 0) for r in c1)}
  # ---- C2 ----
  c2 = runs("c1syn", lambda r: r["job"]["member"] in SUP and r["job"]["kind"] in ("step", "hold")) + runs("pulse")
  bad2 = [(r["job"], w) for r in c2 for w in [c2_run(r, B)] if w]
  inc2 = len(missing["c1syn"]) + len(missing["pulse"])
  res["C2"] = {"result": "pass" if not bad2 and not inc2 else "fail", "runs": len(c2), "missing": inc2,
               "n_failing": len(bad2), "failing": [str(x) for x in bad2[:20]]}
  holds = [r for r in c2 if r["job"]["kind"] == "hold" and not r.get("error")]
  if holds:
    w = max(holds, key=lambda r: r["hold_pp"])
    res["C2"]["worst_hold"] = {"member": w["job"]["member"], "v": w["job"]["v"], "pp": w["hold_pp"],
                               "rl_run_max": max(r["rl_run_max"] for r in holds)}
  env = [r for r in c2 if r["job"]["kind"] in ("step", "pulse") and not r.get("error")]
  if env:
    w = max(env, key=lambda r: r["pp_last"])
    res["C2"]["worst_pp_last"] = {"job": w["job"], "pp_last": w["pp_last"], "pp_first": w["pp_first"]}
    st = [r for r in env if r["job"]["kind"] == "step"]
    w2 = max(st, key=lambda r: r["end_err"] - abs(r["job"]["A"])) if st else None
    if w2:
      res["C2"]["worst_end"] = {"job": w2["job"], "end_mean": w2["end_mean"]}
  # criteria K9 item 2: information only, never gating
  info = []
  for r in runs("c1syn", lambda r: r["job"]["member"] in SUP and r["job"]["kind"] == "step"):
    if r.get("error"):
      continue
    A_ = r["job"]["A"]
    endv = r["end"] * A_
    peakv = r["peak"] * A_
    ov = 100.0 * (peakv - endv) / abs(endv) if abs(endv) > 1e-6 else None
    pw = r["pp_windows"]
    info.append({"member": r["job"]["member"], "v": r["job"]["v"], "A": A_, "overshoot_pct": ov,
                 "decay_ratio": pw[-1] / pw[0] if pw[0] > 0 else None, "peak_deg": peakv, "end_deg": endv})
  info.sort(key=lambda x: -(x["overshoot_pct"] or 0))
  res["K9_step_overshoot_information_only"] = {
    "definition": "overshoot % = (max of the response after the step - its last sample) / last sample (response = wheel minus its value just before the step); decay ratio = p-p of the last 0.5 s window / p-p of the first (2.5-3.0 s)",
    "worst_overshoot_first": info[:15], "worst_decay_first": sorted(info, key=lambda x: -(x["decay_ratio"] or 0))[:10],
    "gain_margin_found_K8": "kp at the 80 km/h knot: C2 first fails (limit cycle, 22.5 m/s) at x10 on s_delay, x6 on s_delay with doubled delay, x16 on v2_d_hi with doubled delay"}
  # ---- C3 ----
  c3 = runs("c3")
  bad3 = [(r["job"]["member"], r["job"]["ep"]["key"], w) for r in c3 for w in [c3_run(r)] if w]
  latched = [r for r in c3 if r.get("law_latches")]
  fired = [r for r in c3 if r.get("stock_override_fired")]
  rel = [t for r in c3 for _, t in r.get("release_ticks", []) if t is not None]
  res["C3"] = {"result": "pass" if not bad3 and not missing["c3"] and latched else "fail", "runs": len(c3),
               "missing": len(missing["c3"]), "n_failing": len(bad3), "failing": [str(x) for x in bad3[:20]],
               "runs_with_law_latch": len(latched), "runs_with_stock_override": len(fired),
               "episodes_with_law_latch": len({r["job"]["ep"]["key"] for r in latched}),
               "release_ticks_from_t_act_max": max(rel) if rel else None,
               "release_bound_ticks": c3[0].get("release_bound") if c3 else None,
               "law_latch_before_stock_override_margin_min": None}
  marg = []
  for r in c3:
    for t_o in r.get("stock_override_fired", []):
      prior = [t for t in r.get("law_latches", []) if t < t_o]
      if prior:
        marg.append(t_o - max(prior))
  res["C3"]["law_latch_before_stock_override_margin_min"] = min(marg) if marg else None
  # ---- C4 ----
  c4 = runs("c1syn") + runs("pulse") + runs("c3") + runs("c5") + runs("held")
  bad4 = [(r["job"], w) for r in c4 for w in [c4_run(r)] if w]
  inc4 = sum(len(missing[g]) for g in ("c1syn", "pulse", "c3", "c5", "held"))
  res["C4"] = {"result": "pass" if not bad4 and not inc4 else "fail", "runs": len(c4), "missing": inc4,
               "n_failing": len(bad4), "failing": [str(x) for x in bad4[:10]],
               "max_cycles": max((r.get("max_cyc", 0) for r in c4), default=0),
               "ticks": sum(r.get("n_called", 0) for r in c4)}
  # ---- C5 ----
  c5 = runs("c5")
  bad5 = [(r["job"], r.get("error") or r["peak_abs_deg"]) for r in c5 if r.get("error") or r["peak_abs_deg"] > 480.0]
  res["C5"] = {"result": "pass" if not bad5 and not missing["c5"] else "fail", "runs": len(c5),
               "missing": len(missing["c5"]), "n_failing": len(bad5), "failing": [str(x) for x in bad5[:10]],
               "peak_deg_max": max((r["peak_abs_deg"] for r in c5 if not r.get("error")), default=None)}
  if c5:
    w = max((r for r in c5 if not r.get("error")), key=lambda r: r["peak_abs_deg"])
    res["C5"]["worst"] = w["job"]
  # ---- negative controls: the criterion applied to each must FAIL ----
  neg = runs("neg") + [data_neg2[k] for k in data_neg2]
  by = {}
  for r in neg:
    by.setdefault(r["job"]["nc"], []).append(r)
  nc = {}

  def put(name, crit, rs, failed_fn):
    if not rs:
      nc[name] = {"criterion": crit, "result": "not run"}
      return
    errs = [r for r in rs if r.get("error")]
    fails = [r for r in rs if failed_fn(r)]
    nc[name] = {"criterion": crit, "runs": len(rs), "errors": len(errs),
                "result": "fail" if fails and not errs else ("not run" if errs and not fails else "pass"),
                "detail": [failed_fn(r) for r in rs][:12]}
  put("N1", "C1", by.get("N1"), lambda r: (r.get("error") or r["mism"]) and f"{r['mism']} mismatching ticks")
  put("N2", "C2", by.get("N2"), lambda r: c2_run(r, B))
  # criteria K9: the C2 control is N3K9 = neg_no_range_check, kp x10 at the 80 km/h knot, s_delay as fitted
  # (the run87 group neg3_10, its s_delay rows with dscale 1)
  exp_k9 = [key(j) for j in RN.jobs(cal, "neg3_10") if j["member"] == "s_delay" and j.get("dscale", 1.0) == 1.0]
  d10 = load(d, "neg3_10")
  k9 = [d10[k] for k in exp_k9 if k in d10]
  put("N3K9", "C2", k9 if len(k9) == len(exp_k9) == 6 else None, lambda r: c2_run(r, B))
  put("N4pp", "C3", by.get("N4pp") if len(by.get("N4pp", [])) == 8 else None, lambda r: c3_run(r))
  sup_nc = {}
  n3ppp = {}
  for g in ["neg3"] + [f"neg3_{f}" for f in (5, 6, 8, 10, 12, 16, 32, 64)]:
    for r in load(d, g).values():
      j = r["job"]
      n3ppp.setdefault(f"{g} {j['member']} delay x{j.get('dscale', 1.0)}", []).append(r)
  for nm, rs in sorted(n3ppp.items()):
    f = [c2_run(r, B) for r in rs]
    sup_nc["N3ppp/K8 " + nm] = {"criterion": "C2", "runs": len(rs), "result": "fail" if any(f) else "pass",
                                "note": "K8 multiplier search; information, not in the verdict"}
  for nm, crit_, fn in (("N3", "C2", lambda r: c2_run(r, B)), ("N4", "C3", lambda r: c3_run(r)),
                        ("N3pp", "C2", lambda r: c2_run(r, B))):
    rs = by.get(nm, [])
    f = [fn(r) for r in rs]
    sup_nc[nm] = {"criterion": crit_, "runs": len(rs), "result": "fail" if any(f) else "pass", "detail": f[:12],
                  "note": "superseded (K7: N3 -> N3pp, N4 -> N4pp; K9: N3pp -> N3K9); reported, not in the verdict"}
  res["superseded_controls"] = sup_nc
  if "N5M" in ADOPTED_PROPOSALS:
    # amendment N5M (when adopted): the C4 control is exactly one run of prop_n5m's PN5M job, and it must fail C4 with
    # output-rate violations (kind "rate"), not with another kind alone
    pn = [r for r in load(d, "prop_n5m").values() if r["job"].get("nc") == "PN5M"
          and r["job"].get("variant") == "no_rate_limit_mon_off"]
    put("N5M", "C4", pn if len(pn) == 1 else None, lambda r: "rate" in r.get("viol_kinds", []) and c4_run(r))
    n5 = by.get("N5", [])
    res["N5_as_written_information_only"] = {
      "criterion": "C4", "runs": len(n5), "result": ("fail" if any(c4_run(r) for r in n5) else "pass") if n5 else "not run",
      "fault_max": [r.get("fault_max") for r in n5], "max_abs_slot": [r.get("max_abs_slot") for r in n5],
      "note": "defeated by the 2.6.4 slew monitor (fault 14 latched, SLOT never moved); superseded by N5M; reported, "
              "NOT judged, not in the verdict"}
  else:
    put("N5", "C4", by.get("N5"), lambda r: c4_run(r))
  # amendment N6W (adopted 2026-12-08): the C5 control is N6W, exactly one run of the neg group's N6W job
  def c5_failed(r):
    return (not r.get("error") and r["peak_abs_deg"] > 480.0) and f"peak {r['peak_abs_deg']:.1f} deg"
  n6w = by.get("N6W")
  put("N6W", "C5", n6w if n6w and len(n6w) == 1 and n6w[0]["job"].get("variant") == "lockwide600" else None, c5_failed)
  # N6 as written: information only (superseded by N6W), never part of the verdict
  n6 = by.get("N6", [])
  res["N6_as_written_information_only"] = {
    "criterion": "C5", "runs": len(n6), "result": ("fail" if any(c5_failed(r) for r in n6) else "pass") if n6 else "not run",
    "peak_abs_deg": [r.get("peak_abs_deg") for r in n6],
    "note": "superseded by N6W (criteria.md amendment N6W, 2026-12-08); reported, NOT judged, not in the verdict"}
  aw = by.get("N3_as_written", [])
  res["N3_as_written"] = {"note": "kp80 x4 is outside CAL_BOUNDS (criteria K3)",
                          "outcome": aw[0].get("error") if aw else "not run"}
  res["negative_controls"] = nc
  # criteria K6: post-hoc controls, information only (never enter the verdict)
  info = {}
  for r in load(d, "negx").values():
    j = r["job"]
    tag = f"{j['nc']} {j['kind']} {j['member']} v{j.get('v')} {j.get('variant') or 'image'}"
    if j["kind"] == "c3step":
      info[tag] = {"c3_fails": c3_run(r), "law_latches": r.get("law_latches"), "release_ticks": r.get("release_ticks"),
                   "stock_override_fired": r.get("stock_override_fired"), "error": r.get("error")}
    else:
      info[tag] = {"c2_fails": c2_run(r, B), "pp_first": r.get("pp_first"), "pp_last": r.get("pp_last"),
                   "end_mean": r.get("end_mean"), "peak_abs_deg": r.get("peak_abs_deg"), "left": r.get("left_steering"),
                   "fault": r.get("fault_max"), "error": r.get("error")}
  res["posthoc_K6_information_only"] = info
  nc_ok = all(v.get("result") == "fail" for v in nc.values()) and set(nc) == judged_controls()
  if ADOPTED_PROPOSALS:
    res["adopted_proposals"] = sorted(ADOPTED_PROPOSALS)
  crit = all(res[c]["result"] == "pass" for c in ("C1", "C2", "C3", "C4", "C5"))
  res["negative_controls_ok"] = nc_ok
  res["criteria_result"] = "pass" if crit else "fail"
  res["result"] = "pass" if crit and nc_ok else "fail"
  res["scope"] = ("emulator in the loop on plant family_v3 (supported members for C1-C4, all 25 for C5): nothing above "
                  "3 Hz observed, inertia unpinned, highway and near-lock stiffness unmeasured, no tyre scrub; bare "
                  "SH-2A core, no real MCU timing or interrupts; stock state machine, fade and override detector are a "
                  "model; the driver is replayed recorded torque, not a hand")
  json.dump(res, open(os.path.join(d, "eval87.json"), "w"), indent=1, default=str)
  return res


def main():
  r = evaluate(sys.argv[1])
  print(f"8.7 {r['cal']} image {r['image_sha256']}: {r['result']}")
  for c in ("C1", "C2", "C3", "C4", "C5"):
    x = r[c]
    print(f"  {c}: {x['result']} runs {x['runs']} missing {x['missing']} failing {x['n_failing']}")
  for k, v in r["negative_controls"].items():
    print(f"  {k} ({v['criterion']}): {v['result']}")
  n6 = r["N6_as_written_information_only"]
  print(f"  (N6 as written, information only, not judged: {n6['result']} {n6['peak_abs_deg']})")


if __name__ == "__main__":
  main()
