"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

WP6 proof 3 analysis at spec revision 2.5, over the runs of run25.sh (results25/$EPS_P3/279/, EPS_P3 default p3).
Prints one JSON document and writes results25/proof3_25[_$EPS_P3].json. Reuses analyze21.py's helpers (m1_check,
inert, gap_scenario, classify_payload_diffs, monitor_diff, fault_bitmap) for the main-cave side and adds the 2.5 keys
loop.py records: seed (the seed hook: calls, spec mismatches, register contract, stray writes, writes to 0xFFF85C6E),
attr (every RAM store attributed to an entry and an allowed class), ramhash (per monitor tick, one hash per 64-byte
RAM line of 0xFFF80000-0xFFF8FFFF) and scen (the scenario times).

Every run: main cave (calls, spec mismatch calls, stray writes, stack) and seed hook (calls, spec mismatch calls,
register contract failures, stray writes, seed writes (time, tick, value, LK state), stack, cycles) and the store
attribution: the seed entry may store only to its stack, its own block and 0xFFF85C6E (2 bytes per seed); any other
class is a FAILURE.

Per scenario a "check" block holds the measured quantities for proof_scenarios.SCENARIOS[...]["check"]; where the
check is a plain number it is stated as ok true/false, otherwise the numbers are listed for the reader.

Stock identity (stock_frames_stop_identity): the stock image (--no-spec) against test25_first_drive with --free-cave
(functional) and timed, same frames (logged torque frames, the 0x202 stop). Definition fixed before any run was
compared ("identical"):
  1. ramhash: on every monitor tick i present in both runs, each 64-byte RAM line hash is equal, except
     - the cave's own lines: the state block 0xFFF85D00-0xFFF85EFF (lines 0x174-0x17B) and the seed block
       0xFFF85F00-0xFFF85F3F (line 0x17C); nothing else of the line range is cave-owned (both blocks are 64-aligned);
     - (2.5.3, criteria L1, replacing the 2.5 "dead stack below the sample SP" rule) the cave's stack window
       [ENTRY_SP - D, ENTRY_SP - 1], ENTRY_SP = 0xFFF8BF78 (r15 at every main cave entry), D = cost.py's
       stack_bytes_max_below_entry_sp on this cave (results25/cost25.json, or EPS_STACK_D). loop.py stores the raw
       bytes of [0xFFF8BE00, 0xFFF8BFC0) with each hash, so a line in that range that differs is compared byte by byte
       and only bytes inside the window are exempt; a differing line anywhere else fails. Also required (test run):
       every main entry r15 == ENTRY_SP and the run's own stack depth <= D. The end-of-run RAM is compared byte by
       byte under the same rule;
  2. tx: the CAN TX lists (t, mailbox, 16 mailbox bytes) are equal element by element (free) / equal as (mailbox,
     bytes) sequences, the time shifts reported (timed);
  3. monitor rows (17 stock words) equal, fault bitmap equal.
  Any other difference is a FAILURE in the free run. In the timed run, differences are listed and classified
  (analyze21.classify_payload_diffs, bit by bit against the DBC; the lines that differ, with their addresses) and
  reported as timing-driven only when the free run is identical; they are not hidden.

usage: python3 analyze25.py
"""
import collections
import json
import os
import pickle
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import analyze21 as A21  # noqa: E402
from cavemu import C, SPEC_ID  # noqa: E402

P3 = os.environ.get("EPS_P3", "p3")
R = os.path.join(os.path.dirname(HERE), "results25", P3, "279")
OUT = os.path.join(os.path.dirname(HERE), "results25", "proof3_25.json" if P3 == "p3" else f"proof3_25_{P3}.json")
RAM0 = 0xFFF80000
OWN_LINES = set(range((C.STATE_BASE - RAM0) // 64, (C.STATE_BASE + C.STATE_SIZE - RAM0) // 64)) | \
  set(range((C.SEED_BASE - RAM0) // 64, (C.SEED_BASE + C.SEED_SIZE - RAM0 + 63) // 64))
SEED_OK_CLASSES = {"stack", "seed_block", "deb_ctr"}
N_OF = {"stop_go_125": 125, "stop_go_25": 25, "stop_go_off": 750, "stop_go_long": 125, "flap_125": 125, "flap_25": 25}


R_P3 = os.path.join(os.path.dirname(HERE), "results25", "p3", "279")
CAL_OF_P3 = {"p3_tr5": "cal_target_r5"}       # the primary image's calibration per campaign (default cal_first_drive)


def load(name):
  """A run of this campaign; a stock-image run ("stock*") falls back to results25/p3 (the stock image does not depend
  on the test image's calibration, so one stock run serves every campaign)."""
  for d_ in (R, R_P3) if name.startswith("stock") else (R,):
    p = os.path.join(d_, name + ".pkl")
    if os.path.exists(p):
      return pickle.load(open(p, "rb"))
  return None


def med(xs):
  xs = sorted(xs)
  return xs[len(xs) // 2] if xs else None


def states(r, t_from=None):
  """LK state transitions (t, tick, state) from the monitor rows."""
  out, prev = [], None
  for i, row in enumerate(r["log"]):
    if t_from is not None and row[0] < t_from:
      continue
    if row[1] != prev:
      out.append((round(row[0], 4), i, row[1]))
      prev = row[1]
  return out


def _by_why(calls, cyc):
  """Seed-hook cycles (0x4B734 excluded, wall cycles between entry and return, interrupts included) per decide()
  outcome. The bare-core cost of each outcome is cost.py's; a refusal as short as main_magic (about 330 cycles bare)
  reaching thousands here is time spent in interrupt handlers that preempted the routine."""
  by = collections.defaultdict(list)
  for c, x in zip(calls, cyc):
    by[c.get("why")].append(x)
  return {w: (len(v), med(v), max(v), sum(1 for x in v if x > 1000)) for w, v in by.items()}


def seed_summary(r):
  sd = r.get("seed") or {}
  calls = sd.get("calls", [])
  attr = r.get("attr", {})
  seed_attr = {k: v for k, v in attr.items() if k.startswith("seed:")}
  bad_attr = {k: v for k, v in seed_attr.items() if k.split(":", 1)[1] not in SEED_OK_CLASSES}
  seeds = sd.get("seeds", [])
  deb = seed_attr.get("seed:deb_ctr", 0)
  out = {"calls": len(calls), "spec_mismatch": sd.get("mismatch"), "first_mismatch": sd.get("first_mismatch"),
         "contract_bad": sd.get("contract_bad_n", len(sd.get("contract_bad", []))), "stray": sd.get("stray", [])[:5],
         "seeds(t,tick,value,state)": seeds, "why": dict(collections.Counter(c.get("why") for c in calls)),
         "stack_max": sd.get("stack"), "stub_stack": sd.get("stub_stack"), "stub_calls_per_pass": sd.get("stub_calls_per_pass"),
         "cycles_median_max": (med(sd.get("cycles", [])), max(sd.get("cycles", []), default=None)),
         "cycles_excl_0x4B734_median_max": (med(sd.get("cycles_excl", [])), max(sd.get("cycles_excl", []), default=None)),
         "cycles_excl_by_why(n,median,max,n_over_1000)": _by_why(calls, sd.get("cycles_excl", [])),
         "mach_macl_changed": sd.get("mach_macl_changed"), "flips": sd.get("flips", [])[:8], "inj": sd.get("inj", [])[:8],
         "pathb_passes": sd.get("pathb"), "slow_got": sd.get("slow", [])[:3] + (["..."] if len(sd.get("slow", [])) > 3 else []),
         "attr_seed": seed_attr, "attr_main": {k: v for k, v in attr.items() if not k.startswith("seed:")},
         "deb_ctr_bytes_written": deb}
  fails = []
  if sd.get("mismatch"):
    fails.append(f"seed spec mismatches {sd['mismatch']}")
  if out["contract_bad"]:
    fails.append(f"register contract failures {out['contract_bad']}")
  if sd.get("stray"):
    fails.append(f"seed stray writes {len(sd['stray'])}")
  if bad_attr:
    fails.append(f"seed entry stores outside its classes {bad_attr}")
  if deb != 2 * len(seeds):
    fails.append(f"0xFFF85C6E bytes written {deb} != 2 x seeds {len(seeds)}")
  if any(k.startswith("main") and k.endswith(":deb_ctr") or k.endswith(":seed_block") and not k.startswith("seed")
         for k in attr):
    fails.append("main entry stores to the seed block or 0xFFF85C6E")
  out["FAILURES"] = fails
  return out


def run_summary(r):
  out = {"img": os.path.basename(r["img"]), "img_sha256": r["img_sha256"][:16], "dur": r["dur"], "m1": r["m1"],
         "t6": r["t6"], "reason": r["reason"],
         "sp_min_whole_run(value,pc)": (hex(r["sp_min"][0]), hex(r["sp_min"][1])) if r.get("sp_min") else None, "lk_states": states(r)[:24], "scen": {k: v for k, v in r["scen"].items()
                                                                                       if not k.startswith("_")}}
  if r.get("spec_id") is not None and r["calls"] is not None:
    out["main"] = A21.m1_check(r) if r["calls"] else {"cave_calls": 0, "spec_mismatch_calls": r["mismatch"],
                                                      "stray_writes": r["stray"][:5]}
    out["main"]["width_check"] = {k: r["width_check"].get(k) for k in ("ticks", "ref2_mismatch",
                                                                         "ref2_mismatch_same_inputs")}
  out["seed"] = seed_summary(r)
  if r["mismatch"]:
    out["seed"]["FAILURES"].append(f"main spec mismatch calls {r['mismatch']}")
  if r["stray"]:
    out["seed"]["FAILURES"].append(f"main stray writes {len(r['stray'])}")
  return out


def reasons_after(r, t):
  return A21.seq([A21.REASON.get(c.get("ref_reason")) for c in r["calls"] if c["t"] >= t])


def stop_go_check(name, r, st=None):
  n = N_OF[name]
  sd = r["seed"]
  seeds = sd.get("seeds", [])
  scen = r["scen"]
  tr = states(r, scen.get("stop0", 0) - 0.5) if scen else []
  t4 = next((x for x in tr if x[2] == 4), None)
  t6b = next((x for x in tr if x[2] == 6 and t4 and x[1] > t4[1]), None)
  out = {"seeds": seeds, "state_after_stop": tr[:10]}
  if n == C.SEED_N_OFF:
    out["ok_no_seed"] = not seeds
  else:
    out["ok_one_seed"] = len(seeds) == 1 and seeds[0][2] == C.DEB_LIMIT - n
    if seeds:
      out["ok_seed_after_go"] = seeds[0][0] >= scen.get("go", 0)
  if seeds and t4:
    out["state4_ticks_after_seed_tick"] = round((t4[0] - seeds[0][0]) / C.TICK_S)   # the seed tick is qualifying tick 1
    out["ok_state4_on_nth_qualifying_tick"] = out["state4_ticks_after_seed_tick"] == n - 1
  if t6b:
    drv = [c for c in r["calls"] if c["t"] >= t6b[0] and c.get("ref_reason") == C.R_STEERING]
    out["first_steering_call_ms_after_state6"] = round((drv[0]["t"] - t6b[0]) * 1e3, 1) if drv else None
    # loop.py sends STANDBY until 1 s into the pull-away (go + 1.0), so the first DRIVE frame, not the cave, sets this
    t_drive = max(t6b[0], scen.get("go", 0) + 1.0)
    out["first_steering_call_ms_after_first_drive_frame_and_state6"] = round((drv[0]["t"] - t_drive) * 1e3, 1) if drv else None
    out["reasons_after_state6"] = reasons_after(r, t6b[0])[:8]
  if st is not None:
    a, b = states(st, scen.get("stop0", 0) - 0.5), tr
    out["state_timeline_vs_stock_image_same_frames"] = {"stock": a[:10], "test": b[:10],
                                                        "equal(state, monitor tick)": [x[1:] for x in a] == [x[1:] for x in b]}
  return out


ENTRY_SP = 0xFFF8BF78
STK_LO, STK_HI = 0xFFF8BE00, 0xFFF8BFC0              # loop.py ramhash_stk


def stack_d():
  if os.environ.get("EPS_STACK_D"):
    return int(os.environ["EPS_STACK_D"], 0)
  return json.load(open(os.path.join(os.path.dirname(HERE), "results25", "cost25.json")))["stack_bytes_max_below_entry_sp"]


def in_window(addr, d):
  return ENTRY_SP - d <= addr <= ENTRY_SP - 1


def ramhash_compare(a, b):
  """Definition in the module docstring. Returns per-class counts and the first differing lines."""
  n = min(len(a["ramhash"]), len(b["ramhash"]))
  d = stack_d()
  sa, sb = a.get("ramhash_stk") or [], b.get("ramhash_stk") or []
  cnt = collections.Counter()
  win_bytes = collections.Counter()
  first, lines = [], collections.Counter()
  for i in range(n):
    ha, hb = a["ramhash"][i], b["ramhash"][i]
    if ha == hb:
      cnt["ticks_equal"] += 1
      continue
    spa, spb = a["ramhash_sp"][i], b["ramhash_sp"][i]
    if spa != spb:
      cnt["ticks_sp_differs"] += 1
    tick_bad = False
    for ln in range(1024):
      if ha[4 * ln:4 * ln + 4] == hb[4 * ln:4 * ln + 4]:
        continue
      la_ = RAM0 + 64 * ln
      if ln in OWN_LINES:
        cnt["own_block_line_diffs"] += 1
      elif STK_LO <= la_ < STK_HI and i < len(sa) and i < len(sb):
        o = la_ - STK_LO
        bad_b = [la_ + k for k in range(64) if sa[i][o + k] != sb[i][o + k] and not in_window(la_ + k, d)]
        for k in range(64):
          if sa[i][o + k] != sb[i][o + k] and in_window(la_ + k, d):
            win_bytes[la_ + k] += 1
        if bad_b:
          cnt["stack_line_diffs_outside_window"] += 1
          tick_bad = True
          lines[la_] += 1
          if len(first) < 10:
            first.append((i, round(a["log"][i][0], 4), hex(bad_b[0])))
        else:
          cnt["stack_window_line_diffs"] += 1
      else:
        cnt["other_line_diffs"] += 1
        tick_bad = True
        lines[RAM0 + 64 * ln] += 1
        if len(first) < 10:
          first.append((i, round(a["log"][i][0], 4), hex(RAM0 + 64 * ln)))
    cnt["ticks_differ_after_exclusions" if tick_bad else "ticks_equal_after_exclusions"] += 1
  return {"ticks_compared": n, "ticks": (len(a["ramhash"]), len(b["ramhash"])), "counts": dict(cnt),
          "window(entry_sp,D,lo,hi)": (hex(ENTRY_SP), d, hex(ENTRY_SP - d), hex(ENTRY_SP - 1)),
          "window_bytes_differing": len(win_bytes),
          "window_bytes_range": (hex(min(win_bytes)), hex(max(win_bytes))) if win_bytes else None,
          "raw_stack_bytes_present": bool(sa and sb),
          "first_other_diffs(tick,t,addr)": first,
          "lines_differing(addr:ticks)": {hex(k): v for k, v in lines.most_common(16)},
          "identical": cnt["other_line_diffs"] == 0 and cnt["stack_line_diffs_outside_window"] == 0
          and bool(sa and sb)}


def identity_block(st, te, timed):
  out = {"ramhash": ramhash_compare(st, te) if st["ramhash"] and te["ramhash"] else "no ramhash in one run"}
  out["tx_equal_with_time"] = st["tx"] == te["tx"]
  out["tx_equal_as_mailbox_bytes"] = [(j, bytes(m)) for _, j, m in st["tx"]] == [(j, bytes(m)) for _, j, m in te["tx"]]
  out["tx_counts"] = (len(st["tx"]), len(te["tx"]))
  out["monitor"] = A21.monitor_diff(st, te)
  out["fault_bitmap"] = A21.fault_bitmap(st, te)
  out["seed_writes_test"] = te["seed"].get("seeds", [])
  out["lk_states(stock,test)"] = (states(st)[:12], states(te)[:12])
  if timed:
    out["tx_payload_diffs"] = A21.classify_payload_diffs(st, te)
  d = stack_d()
  ram_diff = [RAM0 + i for i in range(0x10000) if st["ram"][i] != te["ram"][i]
              and (i // 64) not in OWN_LINES]
  out["end_ram_bytes_differ_outside_own_blocks"] = len(ram_diff)
  out["end_ram_differ_ranges"] = A21.ranges(ram_diff)
  ram_bad = [x for x in ram_diff if not in_window(x, d)]
  out["end_ram_bytes_differ_outside_own_and_window"] = len(ram_bad)
  entry = sorted({r_[1][15] for r_ in te.get("regs_in", [])})
  out["main_entry_r15_values"] = [hex(v) for v in entry[:4]]
  out["stack_depth_test(D)"] = (te.get("stack_depth"), d)
  out["entry_and_depth_ok"] = entry == [ENTRY_SP] and (te.get("stack_depth") or 0) <= d
  ok = (out["ramhash"] if isinstance(out["ramhash"], str) else out["ramhash"]["identical"]) is True and \
    out["tx_equal_with_time"] and out["monitor"]["rows_differ"] == 0 and out["fault_bitmap"]["ticks_differ"] == 0 \
    and not out["seed_writes_test"]
  if not timed:
    ok = ok and not ram_bad and out["entry_and_depth_ok"]
    # negative control of the rule (criteria L1): the byte just below the window flipped in the test run must fail
    if te.get("ramhash_stk") and te.get("ramhash"):
      adr = ENTRY_SP - d - 1
      ln = (adr - RAM0) // 64
      hs, stk = bytearray(te["ramhash"][0]), bytearray(te["ramhash_stk"][0])
      hs[4 * ln] ^= 1
      stk[adr - STK_LO] ^= 1
      neg = dict(te, ramhash=[bytes(hs)] + list(te["ramhash"][1:]), ramhash_stk=[bytes(stk)] + list(te["ramhash_stk"][1:]))
      out["negative_control_byte_below_window"] = {"addr": hex(adr),
                                                   "fails": not ramhash_compare(st, neg)["identical"]}
      ok = ok and out["negative_control_byte_below_window"]["fails"]
  out["identical"] = ok
  if not timed and not ok:
    out["FAILURE"] = "free-cave run differs from the stock image (definition in analyze25.py)"
  return out


def main():
  res = {"spec_id": SPEC_ID, "dir": R, "runs": {}, "checks": {}}
  if not os.path.isdir(R):
    print(json.dumps({"error": f"no {R}"}))
    return 1
  names = sorted(f[:-4] for f in os.listdir(R) if f.endswith(".pkl") and not f.startswith("census"))
  if R != R_P3 and os.path.isdir(R_P3):
    names = sorted(set(names) | {f[:-4] for f in os.listdir(R_P3) if f.startswith("stock") and f.endswith(".pkl")})
  runs = {}
  for nm in names:
    runs[nm] = load(nm)
    res["runs"][nm] = run_summary(runs[nm])
  t_sw = 36.496 + 1.0
  t_bad = t_sw + A21.STANDBY_S + A21.BAD_AFTER_S
  ck = res["checks"]
  for nm in ("stop_go_125", "stop_go_25", "stop_go_off", "stop_go_long"):
    if runs.get(nm):
      ck[nm] = stop_go_check(nm, runs[nm], runs.get("stock_stop_go") if nm == "stop_go_off" else None)
  for nm in ("flap_125", "flap_25"):
    r = runs.get(nm)
    if r:
      f0 = r["scen"].get("flap0", 0)
      ck[nm] = {"seeds": r["seed"].get("seeds", []), "lk_states_after_flap0": states(r, f0 - 0.1)[:24],
                "reasons_after_flap0": reasons_after(r, f0)[:12],
                "call_gap_after_flap0": sum(1 for c in r["calls"] if c["t"] >= f0 and c.get("ref_reason") == C.R_CALL_GAP)}
  for nm in ("override_torque", "first_engage", "seed_block_flip", "seed_permit_flip", "seed_conditions",
             "seed_torque_mix", "seed_sparse", "seed_pathb", "cal_flip_seed_n_stop"):
    r = runs.get(nm)
    if r:
      ck[nm] = {"seeds": r["seed"].get("seeds", []), "inj": r["seed"].get("inj", []), "flips": r["seed"].get("flips", []),
                "why": dict(collections.Counter(c.get("why") for c in r["seed"].get("calls", [])
                                                if c["t"] >= r["scen"].get("stand0", 0))),
                "ok_no_seed": not r["seed"].get("seeds") if nm in ("override_torque", "first_engage", "seed_block_flip",
                                                                   "seed_torque_mix", "seed_sparse",
                                                                   "cal_flip_seed_n_stop") else "see seeds/why"}
  for nm in ("gap1", "gap5", "gap250", "pathb", "seed_pathb"):
    r = runs.get(nm)
    if r and r["calls"]:
      ck.setdefault(nm, {})["gap"] = A21.gap_scenario(r, None, t_bad if nm != "seed_pathb" else r["scen"].get("stand0", t_bad))
      ck[nm]["reasons_after"] = reasons_after(r, t_bad)[:10]
  for nm in ("slow", "state_flip", "cal_flip_range", "cal_flip_table", "cal_flip_seed_n", "cal_extreme"):
    r = runs.get(nm)
    if r and r["calls"]:
      ck[nm] = {"reasons_after_t_bad": reasons_after(r, t_bad)[:12], "inj": r["seed"].get("inj", []),
                "slow_got": r["seed"].get("slow", [])[:5], "slot_nonzero_after": sum(
                  1 for c in r["calls"] if c["t"] >= t_bad and c["slot"] != 0)}
  import cal_sources as CS                               # the inert runs use test25_first_drive (cal_first_drive)
  cal_fd = CS.load(CAL_OF_P3.get(P3, "cal_first_drive"))
  for v in C.INERT_CLASSES:
    r = runs.get("m1_" + v)
    if r and r["calls"]:
      ck["m1_" + v] = A21.inert(r, t_bad)
      sl, sz = C.inert_release_bound_ms(cal_fd, v)
      ck["m1_" + v]["bound_ms(steer_last, slot_zero)"] = (sl, sz)
      ck["m1_" + v]["ok_last_nonzero_slot_within_slot_zero_bound"] = ck["m1_" + v]["last_nonzero_slot_ms_after_bad_start"] <= sz
  st, fr, tm = runs.get("stock_torque_stop"), runs.get("test_torque_stop_free"), runs.get("test_torque_stop_timed")
  if st and fr:
    ck["identity_free"] = identity_block(st, fr, timed=False)
  if st and tm:
    ck["identity_timed"] = identity_block(st, tm, timed=True)
  for lv in ("205", "230"):
    a, b = runs.get("stock_stress" + lv), runs.get("stress" + lv)
    if a and b:
      ck["stress" + lv] = {"test": A21.stress_summary(b), "stock": A21.stress_summary(a)}
  # main-loop pass margin (lead question a): busy-wait slack per pass (time left of the 4 ms pass, loop.py passes =
  # (t at the bsr to the pacing wait 0x3C540, t at its return 0x3C544)), test image vs the stock image fed the same
  # frames, over the whole run and from state 6 on; the cave's share is the per-pass slack difference
  def slack(r, t_from=0.0):
    return [(a_, (b_ - a_) * 1e3) for a_, b_ in r.get("passes", [])[25:] if a_ >= t_from]

  def pct(v, q):
    v = sorted(v)
    return round(v[min(len(v) - 1, int(q * len(v)))], 3) if v else None
  pm = {}
  for test_nm, stock_nm in (("stop_go_125", "stock_stop_go"), ("test_torque_stop_timed", "stock_torque_stop"),
                            ("stress205", "stock_stress205"), ("stress230", "stock_stress230")):
    te, sto = runs.get(test_nm), runs.get(stock_nm)
    if not te:
      continue
    t6 = te["t6"] or 0.0
    row = {}
    for lbl, tf in (("all", 0.0), ("from_state6", t6)):
      st_ = [x for _, x in slack(te, tf)]
      row[lbl] = {"passes": len(st_), "slack_ms_min_p1_median": (pct(st_, 0), pct(st_, 0.01), pct(st_, 0.5))}
      if sto:
        ss = [x for _, x in slack(sto, tf)]
        row[lbl]["stock_slack_ms_min_p1_median"] = (pct(ss, 0), pct(ss, 0.01), pct(ss, 0.5))
        d = [x - y for x, y in zip(ss, st_)]
        row[lbl]["slack_lost_to_cave_ms_median_p99_max"] = (pct(d, 0.5), pct(d, 0.99), pct(d, 1.0))
    row["passes_over_4.05ms"] = A21.stress_summary(te).get("passes_over_4.05ms")
    if te["calls"]:
      cy = [c["cycles"] for c in te["calls"]]
      row["main_cave_cycles_incl_isr_median_max"] = (med(cy), max(cy))
    pm[test_nm] = row
  ck["pass_margin"] = pm
  cen = os.path.join(R, "census_test_m1.pkl")
  if os.path.exists(cen):
    c = pickle.load(open(cen, "rb"))
    ck["census"] = {"words_written": len(c["seen"]), "overflow": c["overflow"]}
  res["FAILURES"] = {nm: s["seed"]["FAILURES"] for nm, s in res["runs"].items() if s["seed"]["FAILURES"]}
  if "identity_free" in ck and ck["identity_free"].get("FAILURE"):
    res["FAILURES"]["identity_free"] = [ck["identity_free"]["FAILURE"]]
  txt = json.dumps(res, indent=1, default=str)
  open(OUT, "w").write(txt)
  print(txt)
  print(f"analyze25: {len(names)} runs, failures in {sorted(res['FAILURES'])} -> {OUT}")
  return 0


if __name__ == "__main__":
  sys.exit(main())
