"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

WP8 proof suite, evaluator, spec revision 2.5.3: applies the rules of proof/criteria.md (the 2.5.3 restatement first,
then the 2.3 rules it does not restate) to the results suite.py wrote for one image, with a negative control per rule.
Reads firmware/emu/analyze21.py and analyze25.py read-only (imported; analyze21's IMAGE global pointed at this image;
the files are not edited; their sha256 is recorded). Writes proof/out/<sha>/proofs/*.json, summary.json, SUMMARY.txt,
and stamp.json only if every proof is `pass`.

usage: python3 evaluate.py CAL       (after suite.py CAL; finds the image from proof/out/build_CAL)
"""
import contextlib
import copy
import glob
import hashlib
import io
import json
import os
import pickle
import subprocess
import sys
import tempfile

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import suite as S  # noqa: E402

sys.path.insert(0, S.FWE)
os.environ["EPS_SPEC_DIR"] = S.SPEC
with contextlib.redirect_stderr(io.StringIO()):
  import analyze21 as A21  # noqa: E402
  import analyze25 as A25  # noqa: E402
import cal_sources as CS  # noqa: E402  (spec25, on sys.path through cavemu)
C, AR = A21.C, A21.A
FW_STOCK = os.path.join(S.FW, "results", "p3")
STATE6 = {"279": 36.496, "cx5_0": 19.668}
HARNESS = ("loop.py", "census.py", "unit.py", "ticks.py", "seed_unit.py", "cost.py", "cavemu.py", "analyze21.py",
           "analyze25.py", "gen25.py")
F188_MB = 55                       # mailbox of the 0x738 UDS response (2.3 report, literal failure 2)
F188_RAM = (0xA9C0, 0xAA00)        # response buffer 0xFFF8A9C0-0xFFF8A9FF (offsets into the RAM dump)
ENTRY_SP = 0xFFF8BF78              # r15 at every main cave entry (stock caller frame) [emulated: regs_in]
STACK_DEPTH = None                 # criteria 2.5.3 L1: set from bare cost.py on this cave before any loop run
STACK_WIN = None                   # (lo, hi) inclusive = (ENTRY_SP - STACK_DEPTH, ENTRY_SP - 1)


def sha_file(p):
  h = hashlib.sha256()
  with open(p, "rb") as f:
    for b in iter(lambda: f.read(1 << 20), b""):
      h.update(b)
  return h.hexdigest()


def t_bad(drv):
  return STATE6[drv] + 1.0 + A21.STANDBY_S + A21.BAD_AFTER_S


def result(ok):
  return "pass" if ok else "fail"


class Ctx:
  def __init__(self, cal):
    self.cal = cal
    self.full = cal in S.FULL
    bout = os.path.join(HERE, "out", f"build_{cal}")
    img = [f for f in os.listdir(bout) if f.endswith(".bin")][0]
    self.ih = sha_file(os.path.join(bout, img))
    self.D = os.path.join(HERE, "out", self.ih)
    self.meta = json.load(open(os.path.join(self.D, "meta.json")))
    self.P3 = os.path.join(self.D, "p3")
    self.used = {}
    self.reused = {}
    self._cache = {}
    self.cald = CS.load(cal)
    A21.R, A21.R_STOCK, A21.IMAGE = self.P3, FW_STOCK, os.path.join(self.D, "image.bin")
    self.reuse = self.reuse_checks()
    global STACK_DEPTH, STACK_WIN
    sw = json.load(open(os.path.join(HERE, "stack_window_253.json")))
    assert sw["cave_sha256"] == S.CAVE_SHA, "stack window file is for another cave"
    STACK_DEPTH = sw["depth"]
    STACK_WIN = (ENTRY_SP - STACK_DEPTH, ENTRY_SP - 1)

  def reuse_checks(self):
    """criteria R1: firmware/results/p3 stock-side pickles are read only if today's loop.py reproduces them."""
    out = {}
    for mine, theirs, key in (("rerun_stock", "stock", "log"), ("rerun_stock_m1_good", "stock_m1_good", "m1")):
      a = os.path.join(S.STOCK_DIR, "279", mine + ".pkl")
      b = os.path.join(FW_STOCK, "279", theirs + ".pkl")
      if not (os.path.exists(a) and os.path.exists(b)):
        out[key] = {"ok": False, "why": "re-run missing"}
        continue
      ra, rb = pickle.load(open(a, "rb")), pickle.load(open(b, "rb"))
      n = min(len(ra["log"]), len(rb["log"]))
      d = {"log_equal": ra["log"] == rb["log"], "tx_equal": ra["tx"] == rb["tx"], "ext_equal": ra.get("ext") == rb.get("ext"),
           "ram_equal": ra.get("ram") == rb.get("ram"), "rows": (len(ra["log"]), len(rb["log"])),
           "log_rows_differ": sum(1 for i in range(n) if ra["log"][i] != rb["log"][i]),
           "tx_counts": (len(ra["tx"]), len(rb["tx"])), "rerun_img_sha256": ra.get("img_sha256"),
           "reused_img_sha256": rb.get("img_sha256"), "rerun": a, "reused": b}
      d["ok"] = d["log_equal"] and d["tx_equal"]
      out[key] = d
    return out

  def stock_path(self, drv, name):
    """Where a stock-side reference comes from (criteria R1), or None with the reason."""
    mine = {"stock": "rerun_stock", "stock_m1_good": "rerun_stock_m1_good"}.get(name, name)
    p = os.path.join(S.STOCK_DIR, drv, mine + ".pkl")
    if os.path.exists(p):
      return p, "suite run"
    key = "m1" if name.startswith(("stock_m1_", "stress_stock-m1")) else "log"
    p = os.path.join(FW_STOCK, drv, name + ".pkl")
    if not os.path.exists(p):
      return None, "no such reference"
    if not self.reuse[key]["ok"]:
      return None, f"reuse not valid ({key} re-run differs)"
    return p, "reused from firmware/results/p3"

  def load(self, drv, name, stock_side=False):
    if stock_side:
      p, why = self.stock_path(drv, name)
      if p is None:
        self.reused.setdefault(f"{drv}/{name}", {"missing": why})
        return None
    else:
      p = os.path.join(self.P3, drv, name + ".pkl")
    if p in self._cache:
      return self._cache[p]
    if not os.path.exists(p):
      return None
    r = pickle.load(open(p, "rb"))
    if len(self._cache) > 6:
      self._cache.pop(next(iter(self._cache)))
    self._cache[p] = r
    if stock_side:
      self.reused[p] = {"img_sha256": r.get("img_sha256"), "seg": os.path.basename(r.get("seg", "")), "dur": r.get("dur"),
                        "m1": r.get("m1"), "slow": r.get("slow"), "file_sha256": sha_file(p)[:16],
                        "source": "suite run" if p.startswith(S.STOCK_DIR) else "reused from firmware/results/p3"}
    else:
      self.used[p] = r.get("img_sha256", r.get("img"))
    return r


# ---- helpers ---------------------------------------------------------------------------------------------------------
def corr(a, b):
  n = len(a)
  if n < 3:
    return None
  ma, mb = sum(a) / n, sum(b) / n
  sa = sum((x - ma) ** 2 for x in a) ** 0.5
  sb = sum((y - mb) ** 2 for y in b) ** 0.5
  return sum((x - ma) * (y - mb) for x, y in zip(a, b)) / (sa * sb) if sa and sb else None


def best_lag_corr(a, b, lags=4):
  vals = [corr(a[:len(a) - k] if k else a, b[k:]) for k in range(lags)]
  vals = [v for v in vals if v is not None]
  return max(vals) if vals else None


def excess_fall(test, stock, t_ev):
  """|0x5038| of the test run vs the stock-side run after t_ev (row-aligned): ticks with |test| > |stock|, the worst
  excess, and ms until |0x5038| <= max(10 % of its value at t_ev, 2) in each run."""
  if not test or not stock:
    return None
  n = min(len(test["log"]), len(stock["log"]))
  i0 = next((i for i in range(n) if test["log"][i][0] >= t_ev), None)
  if i0 is None:
    return {"note": "event after the end of the run"}
  ex = [(abs(test["log"][i][5]) - abs(stock["log"][i][5]), test["log"][i][0]) for i in range(i0, n)]
  over = [(e, t) for e, t in ex if e > 0]

  def fall(r):
    v0 = abs(r["log"][i0][5])
    thr = max(0.1 * v0, 2)
    j = next((i for i in range(i0, n) if abs(r["log"][i][5]) <= thr), None)
    return (round((r["log"][j][0] - r["log"][i0][0]) * 1e3, 1) if j is not None else None), v0
  ft, vt = fall(test)
  fs, vs = fall(stock)
  later = None if ft is None or fs is None else round(ft - fs, 1)
  if ft is not None and fs is None:
    later = "stock never falls in the run"
  if ft is None:
    later = "test never falls in the run"
  return {"event_t": t_ev, "ticks_after_event": n - i0, "excess_ticks": len(over),
          "worst_excess": max(over)[0] if over else 0, "worst_excess_t": round(max(over)[1], 4) if over else None,
          "test_5038_at_event": vt, "stock_5038_at_event": vs, "test_ms_to_fall": ft, "stock_ms_to_fall": fs,
          "later_to_fall_ms": later}


def monitor_fault_equal(a, b):
  n = min(len(a["log"]), len(b["log"]))
  mon = sum(1 for i in range(n) if a["log"][i][10:13] != b["log"][i][10:13])
  fb = sum(1 for i in range(n) if a["ext"][i][3] != b["ext"][i][3])
  return {"ticks": n, "tick_count_equal": len(a["log"]) == len(b["log"]), "monitor_words_differ_ticks": mon,
          "fault_bitmap_differ_ticks": fb}


def lk_order(r):
  out = []
  for row in r["log"]:
    if not out or out[-1] != row[1]:
      out.append(row[1])
  return out


def seed_generic(r):
  """criteria 8.9 generic conditions for one run: main spec/stray and analyze25.seed_summary FAILURES."""
  ss = A25.seed_summary(r)
  fails = list(ss["FAILURES"])
  if r["mismatch"]:
    fails.append(f"main spec mismatch calls {r['mismatch']}")
  if r["stray"]:
    fails.append(f"main stray writes {len(r['stray'])}")
  return {"seed_calls": ss["calls"], "seeds": ss["seeds(t,tick,value,state)"], "contract_bad": ss["contract_bad"],
          "seed_spec_mismatch": ss["spec_mismatch"], "attr_seed": ss["attr_seed"], "why": ss["why"],
          "FAILURES": fails, "ok": not fails}


# ---- P0 --------------------------------------------------------------------------------------------------------------
def p0(X):
  m = X.meta
  img = open(os.path.join(X.D, "image.bin"), "rb").read()
  out = {"image_sha256": X.ih}
  blog = open(os.path.join(X.D, "builder.log")).read()
  out["builder_reported"] = X.ih in blog
  out["builder_all_ok"] = "REFUSED" not in blog and "FAIL" not in blog
  out["cave_extracted_equals_input"] = m["cave_extracted_equals_input"]
  out["cave_sha256"] = m["cave_extracted_sha256"]
  out["cave_is_release_candidate"] = m["cave_extracted_sha256"] == S.CAVE_SHA
  calb = C.serialise_cal(X.cald)
  out["calibration_block_equals_serialise_cal(cal_sources.load)"] = img[C.CAL_ADDR:C.CAL_ADDR + len(calb)] == calb
  fwimg = os.path.join(S.FW, "images", "test25_" + X.cal[4:] + ".bin")
  if os.path.exists(fwimg):
    b = open(fwimg, "rb").read()
    if b[0x4BB00:0x4BB00 + len(calb)] and b[0x4BB00:0x4BB00 + 16] == img[0x4BB00:0x4BB00 + 16] and \
       hashlib.sha256(b[0x4BB00:0x4BB00 + len(open(os.path.join(S.CAVE_IN, 'cave.bin'), 'rb').read())]).hexdigest() == S.CAVE_SHA:
      d = [hex(i) for i in range(len(img)) if img[i] != b[i]]
      out["vs_firmware_image"] = {"path": fwimg, "sha256": sha_file(fwimg), "differing_bytes": d[:10],
                                  "only_swid_and_sum": "0x37ed7" in d and set(d) <= {"0x37ed7", "0x5ff80", "0x5ff81"}}
    else:
      out["vs_firmware_image"] = {"path": fwimg, "note": "not applicable: that image does not carry this cave"}
  else:
    out["vs_firmware_image"] = {"path": fwimg, "note": "no firmware image for this calibration"}
  bad = []
  corrupt = os.path.join(X.D, "boot", "variants", "TEST-ONLY-NOT-FOR-CAR_neg_cal_corrupt_resealed.bin")
  corrupt_sha = sha_file(corrupt) if os.path.exists(corrupt) else None
  for p in sorted(glob.glob(os.path.join(X.P3, "*", "*.pkl"))):
    nm = os.path.basename(p)
    if nm.startswith("census"):
      c = pickle.load(open(p, "rb"))
      if sha_file(c["img"]) != X.ih:
        bad.append((p, "census img differs"))
      continue
    r = pickle.load(open(p, "rb"))
    want = corrupt_sha if nm.startswith("m1_cal_corrupt") else X.ih
    if r.get("img_sha256") != want:
      bad.append((p, r.get("img_sha256")))
  out["test_pickles_with_other_image"] = bad
  out["reuse_checks"] = X.reuse
  out["harness_sha256"] = {h: sha_file(os.path.join(S.FWE, h))[:16] for h in HARNESS if os.path.exists(os.path.join(S.FWE, h))}
  ok = (out["builder_reported"] and out["builder_all_ok"] and out["cave_extracted_equals_input"]
        and out["cave_is_release_candidate"] and out["calibration_block_equals_serialise_cal(cal_sources.load)"] and not bad
        and out["vs_firmware_image"].get("only_swid_and_sum", True))
  # negative control: the 2.5 firmware image (cave 98eaedf5) in place of this one: the cave check must fail
  neg = {"input": fwimg}
  if os.path.exists(fwimg):
    b = open(fwimg, "rb").read()
    neg["cave_sha256"] = hashlib.sha256(b[0x4BB00:0x4BB00 + len(open(os.path.join(S.CAVE_IN, 'cave.bin'), 'rb').read())]).hexdigest()
    neg["result"] = result(neg["cave_sha256"] == S.CAVE_SHA and sha_file(fwimg) == X.ih)
  out["negative_control"] = neg
  out["result"] = result(ok)
  return out


# ---- 8.1 -------------------------------------------------------------------------------------------------------------
def f188_filter(st, te):
  """criteria 8.1 restated: remove exactly the software-ID differences; return (tx_equal_after, ram_bytes_left,
  listed)."""
  listed = {"tx": [], "ram": []}
  tx_ok = len(st["tx"]) == len(te["tx"])
  nbytes = 0
  if tx_ok:
    for a, b in zip(st["tx"], te["tx"]):
      if a == b:
        continue
      ta, ja, ma = a
      tb, jb, mb = b
      if ta != tb or ja != jb or ja != F188_MB or len(ma) != len(mb):
        tx_ok = False
        break
      dif = [i for i in range(len(ma)) if ma[i] != mb[i]]
      if not all(ma[i] == 0x2D and mb[i] == 0x2B for i in dif):
        tx_ok = False
        break
      nbytes += len(dif)
      listed["tx"].append((round(ta / te.get("F", 1), 4) if isinstance(ta, (int, float)) else ta, ja, dif))
    tx_ok = tx_ok and nbytes <= 3
  rd = [i for i in range(0x10000) if st["ram"][i] != te["ram"][i] and not 0x5D00 <= i < 0x6000]
  f188 = [i for i in rd if F188_RAM[0] <= i < F188_RAM[1] and st["ram"][i] == 0x2D and te["ram"][i] == 0x2B]
  if len(f188) <= 3:
    listed["ram"] = [hex(0xFFF80000 + i) for i in f188]
    rd = [i for i in rd if i not in f188]
  # criteria L1: bytes inside the cave's own stack window (deepest frame .. entry SP) are cave frames left below SP
  lo, hi = STACK_WIN
  win = [i for i in rd if lo <= 0xFFF80000 + i <= hi]
  listed["stack_window"] = [hex(lo), hex(hi)]
  listed["stack_window_bytes"] = len(win)
  listed["stack_window_ranges"] = A21.ranges([0xFFF80000 + i for i in win])
  rd = [i for i in rd if i not in win]
  return tx_ok, rd, listed


def rule_identity(idn, fb, tx_ok, ram_left):
  return {"log_rows_differ=0": idn["log_rows_differ"] == 0, "ext_rows_differ=0": idn.get("ext_rows_differ", 0) == 0,
          "tx_equal (F188 separators removed)": tx_ok, "regs_in_equal": idn["regs_in_callee_saved_equal"],
          "regs_ret_equal": idn["regs_ret_equal"],
          "ram_outside_cave_block_equal (literal, F188 separators removed)": not ram_left,
          "fault_bitmap_equal": fb["ticks_differ"] == 0}


def p81(X):
  out = {"drives": {}}
  ok = True
  for drv in ("279", "cx5_0", "29a"):
    if drv == "29a" and not X.full:
      out["drives"][drv] = {"result": "not run on this image (criteria R1)"}
      continue
    st = X.load(drv, "stock", True)
    fr = X.load(drv, "test_free")
    tm = X.load(drv, "test_timed")
    n1, n2 = X.load(drv, "noise139", True), X.load(drv, "noise278", True)
    d = {}
    if not (st and fr and tm and n1 and n2):
      d["missing"] = {"stock": bool(st), "test_free": bool(fr), "test_timed": bool(tm), "noise139": bool(n1),
                      "noise278": bool(n2)}
      d["result"] = "fail (missing run or reference)"
      ok = False
      out["drives"][drv] = d
      continue
    idn = A21.identity(st, fr)
    fb = A21.fault_bitmap(st, fr)
    tx_ok, ram_left, listed = f188_filter(st, fr)
    d["zero_cycle"] = {"identity": idn, "fault_bitmap": fb, "f188_removed": listed,
                       "ram_left_ranges": A21.ranges([0xFFF80000 + i for i in ram_left]),
                       "checks": rule_identity(idn, fb, tx_ok, ram_left)}
    d["zero_cycle"]["spec"] = {"mismatch_calls": fr["mismatch"], "stray": fr["stray"][:3]}
    sps = {c[1][15] for c in fr["regs_in"]}
    d["zero_cycle"]["stack"] = {"entry_sp_values": sorted(hex(x) for x in sps), "stack_depth_in_run": fr["stack_depth"],
                                "window_depth": STACK_DEPTH}
    d["zero_cycle"]["checks"]["entry_sp_is_0xFFF8BF78_and_depth_within_window (L1)"] = (
      sps == {ENTRY_SP} and fr["stack_depth"] <= STACK_DEPTH)
    d["zero_cycle"]["seed"] = seed_generic(fr)
    tx = A21.classify_payload_diffs(st, tm)
    mon = A21.monitor_diff(st, tm)
    noise_cols = set(A21.monitor_diff(st, n1)["columns"]) | set(A21.monitor_diff(st, n2)["columns"])
    fbt = A21.fault_bitmap(st, tm)
    d["real_timing"] = {"tx": tx, "monitor": mon, "noise_monitor_columns": sorted(noise_cols), "fault_bitmap": fbt,
                        "checks": {"n_failures=0": tx["n_failures"] == 0,
                                   "monitor_columns_subset_of_noise": set(mon["columns"]) <= noise_cols,
                                   "fault_bitmap_equal": fbt["ticks_differ"] == 0}}
    d["result"] = result(all(d["zero_cycle"]["checks"].values()) and all(d["real_timing"]["checks"].values()))
    ok &= d["result"] == "pass"
    out["drives"][drv] = d
    if drv == "279":
      bad = copy.copy(fr)
      bad["tx"] = list(fr["tx"])
      k = next(i for i, x in enumerate(bad["tx"]) if x[1] == 0x31)
      t_, j_, mb_ = bad["tx"][k]
      mb_ = bytearray(mb_)
      mb_[7] ^= 0x01
      bad["tx"][k] = (t_, j_, bytes(mb_))
      bad["log"] = list(fr["log"])
      bad["log"][100] = tuple(bad["log"][100][:5]) + (bad["log"][100][5] + 1,) + tuple(bad["log"][100][6:])
      t2, r2, _ = f188_filter(st, bad)
      nc = rule_identity(A21.identity(st, bad), fb, t2, r2)
      # L1 control: the zero-cycle run unchanged except one RAM byte just below the stack window
      bad2 = copy.copy(fr)
      ram2 = bytearray(fr["ram"])
      o = STACK_WIN[0] - 1 - 0xFFF80000
      ram2[o] ^= 0xFF
      bad2["ram"] = bytes(ram2) if isinstance(fr["ram"], bytes) else ram2
      t3, r3, _ = f188_filter(st, bad2)
      nc2 = rule_identity(A21.identity(st, bad2), fb, t3, r3)
      out["negative_control"] = {
        "tx_and_log": {"input": "279 test_free with one 0x31 mailbox payload bit and one log row changed",
                       "failed_checks": [k_ for k_, v in nc.items() if not v], "result": result(all(nc.values()))},
        "ram_below_stack_window": {"input": f"279 test_free with RAM byte {STACK_WIN[0] - 1:#x} flipped",
                                   "failed_checks": [k_ for k_, v in nc2.items() if not v],
                                   "result": result(all(nc2.values()))}}
  out["result"] = result(ok)
  return out


# ---- 8.2 -------------------------------------------------------------------------------------------------------------
def rc_of(path):
  p = path[:-4] + ".rc.json"
  return json.load(open(p))["rc"] if os.path.exists(p) else None


def p82(X):
  b = S.bare_dir(X.meta)
  out = {"cave_bytes": f"extracted from image 0x4BB00.. ({X.meta['cave_extracted_sha256'][:16]})", "dir": b}
  ok = True
  try:
    u = json.load(open(os.path.join(b, "unit.json")))
    sw = u.get("sweeps24", {})
    uc = {"helpers": all(v["mismatches"] == 0 for v in u["helpers"].values()),
          "stages": all(v["mismatches"] == 0 for v in u["stages"].values()),
          "cal_ok": all(v["ok"] for v in u["cal_ok"].values()),
          "interp_floor": u["interp_floor"]["spec_mismatch"] == 0 and u["interp_floor"]["property_fail"] == 0,
          "sweeps24": all(v.get("mismatch", 0) == 0 for v in sw.values() if isinstance(v, dict)),
          "exit0": rc_of(os.path.join(b, "unit.log")) == 0}
    out["unit"] = {"checks": uc, "sweeps24": {k: {kk: v.get(kk) for kk in ("vectors", "mismatch", "spec_raised")}
                                              for k, v in sw.items() if isinstance(v, dict)},
                   "corpus_spec_raised": u.get("corpus_spec_raised"), "covered_pcs": u.get("covered_pcs")}
    ok &= all(uc.values())
  except (OSError, KeyError, ValueError) as e:
    out["unit"] = {"error": repr(e)}
    ok = False
  try:
    t = json.load(open(os.path.join(b, "ticks.json")))
    tot = t["total"]
    tc = {k + "=0": v == 0 for k, v in tot.items() if k.endswith("mismatch")}
    raised = {k: v for k, v in tot.items() if k.endswith(("raised", "exceptions"))}
    tc["spec_exceptions=0"] = all(v == 0 for v in raised.values())
    tc["exit0"] = rc_of(os.path.join(b, "ticks.log")) == 0
    out["ticks"] = {"total": tot, "checks": tc}
    ok &= all(tc.values())
  except (OSError, KeyError, ValueError) as e:
    out["ticks"] = {"error": repr(e)}
    ok = False
  try:
    s = json.load(open(os.path.join(b, "seed_unit.json")))
    sc = {"mismatch=0": s["mismatch"] == 0, "exit0": rc_of(os.path.join(b, "seed_unit.log")) == 0}
    out["seed_unit"] = {k: s.get(k) for k in ("vectors", "mismatch", "seeds", "stack_bytes", "max_cycles", "why_not_reached")}
    out["seed_unit"]["checks"] = sc
    ok &= all(sc.values())
  except (OSError, KeyError, ValueError) as e:
    out["seed_unit"] = {"error": repr(e)}
    ok = False
  try:
    c = json.load(open(os.path.join(b, "cost.json")))
    cc = {"exit0": rc_of(os.path.join(b, "cost.log")) == 0,
          "main_stack<=0x300": c["stack_bytes_max_below_entry_sp"] <= 0x300,
          "seed_stack<=0x80 (L2)": c.get("seed_stack_bytes_max_below_entry_sp", 0) <= 0x80}
    classes = {k: {kk: v.get(kk) for kk in ("calls", "cycles_median", "cycles_p99", "cycles_max")}
               for k, v in c.items() if isinstance(v, dict) and "cycles_max" in v}
    out["cost"] = {"stack_bytes_max_below_entry_sp": c["stack_bytes_max_below_entry_sp"],
                   "seed_stack_bytes_max_below_entry_sp": c.get("seed_stack_bytes_max_below_entry_sp"),
                   "classes": classes, "lead_targets (reported, not a pass condition)": c.get("targets"), "checks": cc}
    ok &= all(cc.values())
  except (OSError, KeyError, ValueError) as e:
    out["cost"] = {"error": repr(e)}
    ok = False
  negs = {}
  for v in sorted(os.listdir(S.NEG_DIR)):
    if not v.startswith("neg_") or not os.path.isfile(os.path.join(S.NEG_DIR, v, "cave.bin")):
      continue
    key = S.sha(open(os.path.join(S.NEG_DIR, v, "cave.bin"), "rb").read()
                + open(os.path.join(S.SPEC, "consts.py"), "rb").read())[:16]
    vj = os.path.join(HERE, "out", "neg_cache", f"{v}_{key}", "verdict.json")
    if not os.path.exists(vj):
      negs[v] = {"ran": False}
      continue
    vd = json.load(open(vj))
    negs[v] = {"ran": True, "caught": vd["caught"], "caught_at": vd.get("caught_at"), "levels": vd["levels"],
               "equivalent_mutant_listed": v in S.EQUIVALENT_MUTANTS}
  uncaught = [v for v, x in negs.items() if x["ran"] and not x["caught"] and v not in S.EQUIVALENT_MUTANTS]
  notrun = [v for v, x in negs.items() if not x["ran"]]
  out["negative_control"] = {"mutants": len(negs), "ran": sum(x["ran"] for x in negs.values()),
                             "caught": sum(x.get("caught", False) for x in negs.values()),
                             "not_caught_listed_equivalent": [v for v, x in negs.items() if x["ran"] and not x["caught"]
                                                              and v in S.EQUIVALENT_MUTANTS],
                             "not_caught_unlisted": uncaught, "not_run": notrun, "per_mutant": negs}
  out["negative_control_ok"] = bool(negs) and not uncaught and not notrun
  out["result"] = result(ok and out["negative_control_ok"])
  return out


# ---- 8.3 -------------------------------------------------------------------------------------------------------------
def motor_rule(rows_t, rows_s):
  slot = [r[3] for r in rows_t]
  m38 = [r[5] for r in rows_t]
  d38 = [a[5] - b[5] for a, b in zip(rows_t, rows_s)]
  d50 = [a[9] - b[9] for a, b in zip(rows_t, rows_s)]
  c1 = best_lag_corr(slot, m38)
  c2 = best_lag_corr(d38, d50)
  return {"best_corr_slot_vs_5038": round(c1, 4) if c1 is not None else None,
          "best_corr_d5038_vs_d50DE": round(c2, 4) if c2 is not None else None,
          "checks": {"slot_vs_5038>=0.99": c1 is not None and c1 >= 0.99,
                     "d5038_vs_d50DE>=0.95": c2 is not None and c2 >= 0.95}}


def p83(X):
  out = {"drives": {}}
  ok = True
  for drv in ("279", "cx5_0"):
    g, s = X.load(drv, "m1_good"), X.load(drv, "stock_m1_good", True)
    if not (g and s):
      out["drives"][drv] = {"missing": {"m1_good": bool(g), "stock_m1_good": bool(s)}}
      ok = False
      continue
    tb = t_bad(drv)
    idx = [i for i in range(min(len(g["log"]), len(s["log"]))) if tb + 0.2 <= g["log"][i][0] < tb + 8.0]
    rt, rs = [g["log"][i] for i in idx], [s["log"][i] for i in idx]
    d = motor_rule(rt, rs)
    d["motor_follow"] = A21.motor_follow(g, tb + 0.2, tb + 8.0)
    d["d50DE_range"] = (min(a[9] - b[9] for a, b in zip(rt, rs)), max(a[9] - b[9] for a, b in zip(rt, rs)))
    d["result"] = result(all(d["checks"].values()))
    ok &= d["result"] == "pass"
    out["drives"][drv] = d
    if drv == "279":
      rev = [tuple(r[:3]) + (-x,) + tuple(r[4:]) for r, x in zip(rt, [r[3] for r in rt][::-1])]
      nc = motor_rule(rev, rs)
      out["negative_control"] = {"input": "279 slot series negated and reversed in time", **nc,
                                 "result": result(all(nc["checks"].values()))}
  out["result"] = result(ok)
  return out


# ---- 8.4 -------------------------------------------------------------------------------------------------------------
P1_RUNS = ("good", "override_torque", "refuse", "spin", "speed_status", "back_to_torque")
P1_REF = {"refuse": "stock_m1_good", "spin": "stock_m1_spin"}          # criteria 8.4 restated
PAIRS = ("good", "override_torque", "back_to_torque", "gap_silence", "speed_status", "speed_silence")
CAVE_LO, CAVE_HI = 0x4BB00, 0x50000


def p84(X):
  out = {"P1a": {}, "P1b": {}, "stock_clamp": {}, "monitor_fault": {}, "writes": {}}
  p1a = p1b = clamp_ok = mf_ok = wr_ok = True
  for drv in ("279", "cx5_0"):
    for v in P1_RUNS:
      r = X.load(drv, "m1_" + v)
      if not r:
        continue
      ref = P1_REF.get(v, "stock_m1_" + v)
      st = X.load(drv, ref, True)
      k = f"{drv}/{v}"
      if not st:
        out["P1a"][k] = {"stock_reference": ref, "result": "fail (stock reference missing)",
                         "why": X.reused.get(f"{drv}/{ref}")}
        p1a = False
        continue
      cc = A21.cap_check(r, st, STATE6[drv])
      out["P1a"][k] = {"rows_checked": cc["rows (angle-mode calls)"], "steer_rows": cc["steer_rows"],
                       "rows_over_bound": cc["rows_5038_over_bound"], "worst_excess": cc["max_5038_minus_bound"],
                       "worst": cc["worst"], "stock_reference": ref, "result": result(cc["rows_5038_over_bound"] == 0)}
      out["P1b"][k] = {"rows_over_bound": cc["rows_5038_over_bound"],
                       "over_bound_slot_falling": cc["rows_over_bound_slot_falling"],
                       "over_bound_not_falling": cc["rows_over_bound_not_falling"],
                       "d50DE_rows_over_bound": cc["rows_d50DE_over_bound"],
                       "d50DE_worst_excess": cc["max_d50DE_minus_bound"],
                       "result": result(cc["rows_over_bound_not_falling"] == 0)}
      p1a &= cc["rows_5038_over_bound"] == 0
      p1b &= cc["rows_over_bound_not_falling"] == 0
  for p in sorted(glob.glob(os.path.join(X.P3, "*", "*.pkl"))):
    nm = os.path.basename(p)[:-4]
    if nm.startswith("census"):
      continue
    drv = os.path.basename(os.path.dirname(p))
    r = X.load(drv, nm)
    mx = max(abs(row[5]) for row in r["log"])
    out["stock_clamp"][f"{drv}/{nm}"] = {"max_abs_5038": mx, "ok": mx <= C.STOCK_OUT_CLAMP}
    clamp_ok &= mx <= C.STOCK_OUT_CLAMP
    api = {a for a, n in r["api_writes"]}
    w = {"stray": r["stray"][:3], "api_writes": sorted(hex(a) for a in api),
         "ok": not r["stray"] and api <= {0xFFF8A966, 0xFFF8A968}}
    out["writes"][f"{drv}/{nm}"] = w
    wr_ok &= w["ok"]
  for drv in ("279", "cx5_0"):
    for v in PAIRS:
      a = X.load(drv, "m1_" + v)
      if not a:
        continue
      b = X.load(drv, "stock_m1_" + v, True)
      if not b:
        out["monitor_fault"][f"{drv}/{v}"] = {"ok": False, "why": "stock reference missing"}
        mf_ok = False
        continue
      e = monitor_fault_equal(b, a)
      e["ok"] = e["monitor_words_differ_ticks"] == 0 and e["fault_bitmap_differ_ticks"] == 0
      out["monitor_fault"][f"{drv}/{v}"] = e
      mf_ok &= e["ok"]
  cen = os.path.join(X.P3, "279", "census_test_m1.pkl")
  if os.path.exists(cen):
    c = pickle.load(open(cen, "rb"))
    allowed = ({C.SLOT, C.SLOT + 1} | set(range(C.FADE_GAIN, C.FADE_GAIN + 2)) | set(range(C.FADE_INTEG, C.FADE_INTEG + 4))
               | set(range(0xFFF85D00, 0xFFF86000)))   # criteria amendments E3/E4: cave-owned RAM (main state + seed block)
    cave_w = [(hex(a), k, hex(pc), hex(ad)) for (a, k), v in c["seen"].items() for (pc, ad, n) in v
              if CAVE_LO <= pc < CAVE_HI]
    bad_w = [x for x in cave_w if int(x[3], 16) not in allowed]
    cz = {"words_written": len(c["seen"]), "never_written": [hex(a) for a, k in AR.SNAPSHOT if (a, k) not in c["seen"]],
          "overflow": c["overflow"], "cave_writes_listed": sorted(set(cave_w)), "cave_writes_not_allowed": bad_w}
    cz["ok"] = cz["overflow"] == 0 and not cz["never_written"] and not bad_w
    out["census"] = cz
    wr_ok &= cz["ok"]
  elif X.full:
    out["census"] = {"missing": True}
    wr_ok = False
  else:
    out["census"] = {"note": "not run on this image (criteria R1)"}
  # negative controls
  import test_properties as TP
  real = TP.exact_cap
  g = X.load("279", "m1_good")
  gs = X.load("279", "stock_m1_good", True)
  nc = {}
  if g and gs:
    try:
      TP.exact_cap = lambda cal, name, v: 1
      cc1 = A21.cap_check(g, gs, STATE6["279"])
    finally:
      TP.exact_cap = real
    b = copy.copy(gs)
    b["log"] = list(gs["log"])
    b["log"][500] = tuple(b["log"][500][:10]) + (b["log"][500][10] ^ 1,) + tuple(b["log"][500][11:])
    mfe = monitor_fault_equal(gs, b)
    nc = {"P1a_with_A(v)_one_count": {"rows_over_bound": cc1["rows_5038_over_bound"],
                                      "result": result(cc1["rows_5038_over_bound"] == 0)},
          "monitor_word_changed": {"monitor_words_differ_ticks": mfe["monitor_words_differ_ticks"],
                                   "result": result(mfe["monitor_words_differ_ticks"] == 0)}}
  out["negative_control"] = nc
  out["summary"] = {"P1a_literal": result(p1a), "P1b_falling_cap": result(p1b), "stock_clamp": result(clamp_ok),
                    "monitor_and_fault_bitmap_equal": result(mf_ok), "writes": result(wr_ok)}
  out["result"] = result(p1a and clamp_ok and mf_ok and wr_ok)
  return out


# ---- 8.5 -------------------------------------------------------------------------------------------------------------
def stress_pair(t, s, lv):
  ts, ss = A21.stress_summary(t), A21.stress_summary(s)
  fv = lambda r: sorted({e[3].hex() for e in r["ext"] if any(e[3])})  # noqa: E731
  keys = ("stop", "ticks", "wdt", "slack_ms_min_after_t6", "passes_over_4.05ms", "sp_min", "fault_bitmap_nonzero_ticks")
  d = {"test": {k: ts.get(k) for k in keys}, "stock": {k: ss.get(k) for k in keys}}
  tsp, ssp = t["sp_min"][0], s["sp_min"][0]
  ch = {"sp_not_deeper_than_stock": tsp >= ssp, "sp_above_limit_0xFFF8B138": tsp > 0xFFF8B138}
  if lv == 100:
    ch.update({"budget_reached": ts["stop"] == "virtual-time budget reached", "wdt_not_fired": not t["wdt"]["fired"],
               "slack_min>0": (ts.get("slack_ms_min_after_t6") or 0) > 0, "no_pass_over_4.05ms": ts.get("passes_over_4.05ms") == 0})
  elif lv == 220:
    ch.update({"wdt_fired_both": t["wdt"]["fired"] and s["wdt"]["fired"], "same_stop": t["reason"] == s["reason"],
               "same_ticks": len(t["log"]) == len(s["log"])})
  else:
    nt, ns = ts["fault_bitmap_nonzero_ticks"], ss["fault_bitmap_nonzero_ticks"]
    ch.update({"same_stop": t["reason"] == s["reason"], "same_wdt_fired": t["wdt"]["fired"] == s["wdt"]["fired"],
               "same_lk_state_order": lk_order(t) == lk_order(s), "same_fault_values": fv(t) == fv(s),
               "fault_ticks_within_1pct": abs(nt - ns) <= max(1, 0.01 * ns)})
    d["fault_bitmap_nonzero_ticks"] = (nt, ns)
  d["checks"] = ch
  d["result"] = result(all(ch.values()))
  return d


def p85(X):
  out = {"levels": {}}
  ok = True
  for lv in S.STRESS:
    if not X.full and lv not in S.STRESS_REDUCED:
      out["levels"][lv] = {"result": "not run on this image (criteria R1)"}
      continue
    t = X.load("279", f"stress_test-m1-{lv}")
    s = X.load("279", f"stress_stock-m1-{lv}", True)
    if not (t and s):
      out["levels"][lv] = {"missing": {"test": bool(t), "stock": bool(s)}, "result": "fail (missing)"}
      ok = False
      continue
    out["levels"][lv] = stress_pair(t, s, lv)
    ok &= out["levels"][lv]["result"] == "pass"
  t = X.load("279", "stress_test-m1-220")
  s = X.load("279", "stress_stock-m1-215", True)
  if t and s:
    nc = stress_pair(t, s, 215)
    out["negative_control"] = {"input": "the 220 % test run against the 215 % stock run",
                               "failed_checks": [k for k, v in nc["checks"].items() if not v], "result": nc["result"]}
  out["result"] = result(ok)
  return out


# ---- 8.6 -------------------------------------------------------------------------------------------------------------
def spec_ok(r):
  return {"spec_mismatch_calls": r["mismatch"], "stray": r["stray"][:3], "ok": r["mismatch"] == 0 and not r["stray"]}


def inert_rule(r, tb, cal, variant):
  """criteria 8.6 restated: consts.inert_release_bound_ms(cal, variant)."""
  sl, sz = C.inert_release_bound_ms(cal, variant)
  calls = [c for c in r["calls"] if c["t"] >= tb]
  steer_late = [c for c in calls if c["t"] > tb + sl / 1e3 and c.get("ref_reason") == C.R_STEERING]
  nz_late = [c for c in calls if c["t"] > tb + sz / 1e3 and c["slot"] != 0]
  nz = [c for c in calls if c["slot"] != 0]
  st = [c for c in calls if c.get("ref_reason") == C.R_STEERING]
  return {"bound_ms(steer_last, slot_zero)": (sl, sz), "class": C.INERT_CLASSES[variant],
          "last_steering_call_ms": round((st[-1]["t"] - tb) * 1e3, 1) if st else None,
          "last_nonzero_slot_ms": round((nz[-1]["t"] - tb) * 1e3, 1) if nz else None,
          "steering_calls_after_bound": len(steer_late), "slot_nonzero_calls_after_bound": len(nz_late),
          "ok": not steer_late and not nz_late}


def p86(X):
  out = {"scenarios": {}, "not_proven": {}}
  ok = True

  def put(key, test, d):
    nonlocal ok
    sp = spec_ok(test)
    d["spec"] = sp
    d["seed"] = seed_generic(test)
    good = sp["ok"] and d["seed"]["ok"] and d.get("specific_ok", True)
    d["result"] = "not proven" if (d.get("not_proven") and sp["ok"] and d["seed"]["ok"]) else result(good)
    out["scenarios"][key] = d
    if d["result"] == "not proven":
      out["not_proven"][key] = d["not_proven"]
    else:
      ok &= good
  for drv in ("279", "cx5_0"):
    tb = t_bad(drv)
    sg = X.load(drv, "stock_m1_good", True)
    for v in S.INERT:
      r = X.load(drv, "m1_" + v)
      if r:
        ir = inert_rule(r, tb, X.cald, v)
        put(f"{drv}/inert_{v}", r, {"stock_reference": "stock_m1_good", "motor": excess_fall(r, sg, tb), "inert": ir,
                                     "specific_ok": ir["ok"]})
    for tn, sn, kind in (("gap_silence", "stock_torque_silence", "exit"), ("gap_inject_predicted", "stock_torque_gap", "gap"),
                         ("gap_inject_unpredicted", "stock_torque_gap", "gap"),
                         ("exit_inject", "stock_torque_exit_inject", "exit"),
                         ("exit_inject_hard", "stock_torque_exit_inject_hard", "exit")):
      r = X.load(drv, "m1_" + tn)
      if not r:
        continue
      s = X.load(drv, sn, True)
      d = {"stock_reference": sn if s else f"{sn} missing", "motor": excess_fall(r, s, tb),
           "transition": {"test": A21.transition(r, tb, kind if tn != "gap_silence" else "exit"),
                          "stock": A21.transition(s, tb, kind if tn != "gap_silence" else "exit") if s else None},
           "gap": A21.gap_scenario(r, None, tb)}
      put(f"{drv}/{tn}", r, d)
    r = X.load(drv, "m1_refuse")
    g = X.load(drv, "m1_good")
    if r and g:
      n = min(len(r["log"]), len(g["log"]))
      dif = [i for i in range(n) if r["log"][i][5] != g["log"][i][5]]
      put(f"{drv}/refuse", r, {"reference": "m1_good of this image", "ticks_5038_differ": len(dif),
                                "first_differences(t,refuse,good)": [(round(r["log"][i][0], 4), r["log"][i][5], g["log"][i][5])
                                                                    for i in dif[:6]],
                                "refusals": A21.refuse(r), "specific_ok": not dif})
    for v in ("speed_status", "speed_silence"):
      r = X.load(drv, "m1_" + v)
      if not r:
        continue
      s = X.load(drv, "stock_m1_" + v, True)
      sc = A21.speed_scenario(r, s, tb) or {}
      dif = (sc.get("stock_side_vs_stock_image") or {}).get("differing_ticks_per_word", {})
      r11 = sc.get("reason11")
      words_ok = s is not None and all(dif.get(k, 0) == 0 for k in ("LK state", "C21", "fault bitmap"))
      d = {"stock_reference": "stock_m1_" + v if s else "missing", "stock_side_differing_ticks": dif, "reason11": r11,
           "motor": excess_fall(r, s, tb), "specific_ok": words_ok and bool(r11) and r11.get("slot_monotone_toward_0", False)}
      if v == "speed_silence" and not r11:
        d["not_proven"] = "reason 11 never occurs in this run (criteria 8.6 restated)"
      put(f"{drv}/{v}", r, d)
    r = X.load(drv, "m1_back_to_torque")
    if r:
      s = X.load(drv, "stock_m1_back_to_torque", True)
      sw = A21.back_to_torque(r, s, tb) if s else {}
      conv = (sw or {}).get("tx_vs_stock_image_after_convergence") or {}
      put(f"{drv}/back_to_torque", r, {"stock_reference": "stock_m1_back_to_torque" if s else "missing",
                                       "monitor_values_identical_from": (sw or {}).get("monitor_values_identical_from"),
                                       "tx_after_convergence_failures": conv.get("n_failures"),
                                       "motor": excess_fall(r, s, tb), "specific_ok": conv.get("n_failures") == 0})
    r = X.load(drv, "m1_override_torque")
    if r:
      s = X.load(drv, "stock_m1_override_torque", True)
      e = monitor_fault_equal(s, r) if s else None
      put(f"{drv}/override_torque", r, {"stock_reference": "stock_m1_override_torque" if s else "missing",
                                        "monitor_fault": e, "motor": excess_fall(r, s, tb),
                                        "specific_ok": bool(e) and e["monitor_words_differ_ticks"] == 0
                                        and e["fault_bitmap_differ_ticks"] == 0})
  r = X.load("279", "m1_spin")
  if r:
    s = X.load("279", "stock_spin_log", True)

    def spin_facts(x):
      return {"fault_bitmap_values": sorted({e[3].hex() for e in x["ext"] if any(e[3])}),
              "monitor_words_nonzero_rows": sum(1 for row in x["log"] if row[10] or row[11] or row[12])}
    t_, s_ = spin_facts(r), (spin_facts(s) if s else None)
    put("279/spin", r, {"stock_reference": "stock_spin_log" if s else "missing", "test": t_, "stock": s_,
                        "specific_ok": bool(s_) and t_ == s_})
  r = X.load("279", "m1_cal_corrupt")
  if r:
    s = X.load("279", "stock_m1_good", True)
    reasons = {A21.REASON.get(c.get("ref_reason"), c.get("ref_reason")) for c in r["calls"]}
    nz = sum(1 for c in r["calls"] if c["slot"] != 0)
    dif = [i for i in range(min(len(r["log"]), len(s["log"]))) if r["log"][i][5] != s["log"][i][5]] if s else None
    put("279/corrupt_calibration", r, {"image_sha256": r["img_sha256"], "reasons": sorted(map(str, reasons)),
                                       "slot_nonzero_calls": nz, "ticks_5038_differ_vs_stock": None if dif is None else len(dif),
                                       "specific_ok": reasons <= {"CAL_INVALID", "NO_REQUEST"} and nz == 0 and dif == []})
  g = X.load("279", "m1_good")
  if g:
    nc = inert_rule(g, t_bad("279"), X.cald, "bad_checksum")
    out["negative_control"] = {"input": "279 m1_good through the inert rule (bad_checksum bound)", **nc,
                               "result": result(nc["ok"])}
  out["listed_differences"] = {k: v["motor"] for k, v in out["scenarios"].items()
                               if v.get("motor") and (v["motor"].get("excess_ticks") or
                                                      (isinstance(v["motor"].get("later_to_fall_ms"), (int, float))
                                                       and v["motor"]["later_to_fall_ms"] > 0))}
  out["result"] = result(ok)
  return out


# ---- 8.7 / 8.8 -------------------------------------------------------------------------------------------------------
CL87 = os.path.join(S.EA, "verify", "closedloop87")


def p87(X):
  """criteria.md "8.7 closed loop, 2.5.3" (WP N): the emulated cave of this image in rev4's Loop2 on family_v3. The runs
  are verify/closedloop87/run87.py's (out/<image sha256>/, read by path); verify/closedloop87/eval87.py applies C1-C5
  and the negative controls N1-N6 and is run here so the verdict always reflects the files present. Result = C1-C5;
  each negative control's "result" is its criterion on the control run ("fail" is the required outcome)."""
  d = os.path.join(CL87, "out", X.ih)
  if not os.path.isdir(d):
    return {"result": "not proven", "why": f"no 8.7 closed-loop runs for this image ({d} missing)",
            "see": os.path.join(CL87, "run87.py")}
  os.makedirs(os.path.join(X.D, "logs"), exist_ok=True)
  lg = os.path.join(X.D, "logs", "eval87.log")
  with open(lg, "w") as f:
    p = subprocess.run([sys.executable, os.path.join(CL87, "eval87.py"), X.cal], cwd=CL87, env=S.env(), stdout=f,
                       stderr=subprocess.STDOUT)
  ej = os.path.join(d, "eval87.json")
  if p.returncode != 0 or not os.path.exists(ej):
    return {"result": "fail (evaluator error)", "log": lg, "returncode": p.returncode}
  r = json.load(open(ej))
  if r.get("image_sha256") != X.ih:
    return {"result": "fail (eval87.json is for another image)", "eval87": ej}
  out = {k: r[k] for k in ("C1", "C2", "C3", "C4", "C5", "runs", "missing", "scope", "N3_as_written",
                           "posthoc_K6_information_only") if k in r}
  out.update(result=r["criteria_result"], eval87=ej, log=lg, meta=r.get("meta"),
             harness_sha256={n: sha_file(os.path.join(CL87, n)) for n in ("cl87lib.py", "run87.py", "eval87.py")},
             negative_control={k: {"result": v.get("result"), "criterion": v.get("criterion")}
                               for k, v in r["negative_controls"].items()},
             negative_control_detail=r["negative_controls"])
  return out


def boot_dir(X):
  if X.cal in S.BOOT_BY_PATH:
    return os.path.join(S.BUILDER, "out", S.BOOT_BY_PATH[X.cal])
  return os.path.join(X.D, "bootacc")


def p88(X):
  out = {}
  tl = os.path.join(X.D, "logs", "builder_tests.log")
  # builder tests: run here (not an emulator run), against the pinned cave
  e = dict(S.env(), WP7_CAVE_DIR=S.CAVE_IN)
  p = subprocess.run([sys.executable, "-m", "pytest", "-n", "10", "-q", "-p", "no:cacheprovider",
                      os.path.join(S.BUILDER, "test_build_m1.py")], capture_output=True, text=True, env=e, cwd=S.BUILDER)
  open(tl, "w").write(p.stdout + p.stderr)
  out["builder_tests"] = {"exit": p.returncode, "last": (p.stdout.strip().splitlines() or [""])[-1:], "ok": p.returncode == 0}
  os.makedirs(os.path.join(S.BUILDER, "out", "tmp"), exist_ok=True)
  with tempfile.TemporaryDirectory(dir=os.path.join(S.BUILDER, "out", "tmp")) as td:
    o2 = os.path.join(td, "b")
    S.build(X.cal, o2, cwd=td)
    a = os.path.join(HERE, "out", f"build_{X.cal}")
    dr = subprocess.run(["diff", "-r", a, o2], capture_output=True, text=True)
    out["determinism"] = {"diff_r_exit": dr.returncode, "diff": dr.stdout[:400], "ok": dr.returncode == 0}
  B = boot_dir(X)
  out["boot_dir"] = B

  def J(n):
    p_ = os.path.join(B, n + ".json")
    return json.load(open(p_)) if os.path.exists(p_) else None
  try:
    lg = open(B + ".log").read() if os.path.exists(B + ".log") else open(os.path.join(X.D, "logs", "bootacc.log")).read()
    out["boot_log_names_this_image"] = f"sha256 {X.ih}" in lg
    bt = [json.loads(ln) for ln in open(os.path.join(B, "boot_stock_test_13s.log")) if ln.startswith("{")]
    ps, cr, ud = J("plain_sum"), J("stale_crc_b"), J("uds_f188")
    ls = J("loopsum_cal_corrupt")
    if bt == [] and J("boot_stock_test_13s"):
      bt = J("boot_stock_test_13s")
    boot_ok = len(bt) == 2 and bt[1]["img_sha256"] == X.ih and all(
      r["reason"] == "virtual-time budget reached" and not r.get("fault_set") and r.get("crc_b")
      and all(x[1] == "0xc704dd7b" for x in r["crc_b"]) for r in bt)
    sum_ok = (ps[0]["sum_hang"] is None and ps[1]["sum_hang"] is None and all(r["sum_hang"] for r in ps[2:]))
    crc_ok = all(any(x[1] == "0x20000000" for x in r.get("fault_set") or []) for r in cr)
    rep = open(os.path.join(X.D, "builder.report.txt")).read()
    want = rep.split("F188: ")[1].split("\n")[0].split(" -> ")[1].split(",")[0].strip()
    f188 = ud[1]["uds"]["f188_ascii"]
    f188_ok = f188 == want and ud[0]["uds"]["f188_ascii"] != f188
    rows = [r for r in ls if "file" in r]
    cor = next(r for r in rows if r["file"] == "cal_corrupt_m1good.pkl")
    cor_ok = set(cor["spec_reason"]) <= {"CAL_INVALID", "NO_REQUEST"} and cor["spec_mismatch"] == 0
    cp = pickle.load(open(os.path.join(B, "loop", "cal_corrupt_m1good.pkl"), "rb"))
    cor_ok &= all(c["slot"] == 0 for c in cp["calls"])
    out["boot"] = {"replay_13s_stock_and_test": boot_ok, "plain_sum_negatives_hang": sum_ok, "stale_crc_b_fault": crc_ok,
                   "plain_sum": [(r.get("img"), r.get("sum_hang")) for r in ps],
                   "uds_f188": {"stock": ud[0]["uds"]["f188_ascii"], "test": f188, "builder": want, "ok": f188_ok},
                   "corrupt_calibration_refused": cor_ok, "corrupt_reasons": cor["spec_reason"],
                   "ok": boot_ok and sum_ok and crc_ok and f188_ok and cor_ok and out["boot_log_names_this_image"]}
  except (TypeError, KeyError, IndexError, StopIteration, OSError, ValueError) as e:
    out["boot"] = {"error": repr(e), "ok": False}
  with tempfile.TemporaryDirectory(dir=os.path.join(S.BUILDER, "out", "tmp")) as td:
    p = subprocess.run([sys.executable, "-I", "-B", os.path.join(S.BUILDER, "build_m1.py"), "--cave-dir", S.CAVE_IN,
                        "--cave-sha256", S.CAVE_SHA, "--wp6-review", S.WP6_REVIEW, "--cal", X.cal, "--for-car",
                        "--out", os.path.join(td, "car"), "--spec", S.SPEC], capture_output=True, text=True, env=S.env())
    ref = [ln for ln in (p.stdout + p.stderr).splitlines() if "REFUSED" in ln or "refused" in ln]
    gate = subprocess.run([sys.executable, "-I", "-B", "-c",
                           "import sys; sys.path.insert(0, sys.argv[1]); import build_m1 as B\n"
                           "b = B.run(['--cave-dir', sys.argv[2], '--cal', sys.argv[3], '--test', '--out', sys.argv[4], "
                           "'--spec', sys.argv[5], '--wp6-review', sys.argv[6]], log=lambda *a, **k: None)\n"
                           "try:\n  b.car_gate(b.image_sha)\nexcept B.BuildError as e:\n  print('GATE REFUSED:', e)\n",
                           S.BUILDER, S.CAVE_IN, X.cal, os.path.join(td, "t"), S.SPEC, S.WP6_REVIEW],
                          capture_output=True, text=True, env=S.env())
    out["car_path"] = {"for_car_exit": p.returncode, "refusal": [x[:300] for x in ref[:3]],
                       "no_car_image": not os.path.isdir(os.path.join(td, "car")) or not os.listdir(os.path.join(td, "car")),
                       "gate": [ln[:300] for ln in gate.stdout.splitlines() if "GATE REFUSED" in ln],
                       "gate_stderr_tail": gate.stderr[-300:]}
    out["car_path"]["ok"] = p.returncode != 0 and bool(ref) and out["car_path"]["no_car_image"] and bool(out["car_path"]["gate"])
  out["negative_control"] = {"input": "boot negatives (cave flip, seed trampoline flip, calibration flip, stale sum, "
                             "stale CRC B x2, corrupt calibration) and the builder's own negative tests",
                             "result": "fail (each negative image was rejected)" if out.get("boot", {}).get("ok") else "see boot"}
  out["result"] = result(out["builder_tests"]["ok"] and out["determinism"]["ok"] and out["boot"]["ok"] and out["car_path"]["ok"])
  return out


# ---- 8.9 -------------------------------------------------------------------------------------------------------------
def reasons_from(r, t):
  return [c for c in r["calls"] if c["t"] >= t]


def p89(X):
  out = {"scenarios": {}, "not_run_on_this_image": {}}
  ok = True
  tb = t_bad("279")
  st_sg = X.load("279", "stock_stop_go", True)

  def get(nm):
    r = X.load("279", nm)
    if r is None:
      planned = X.full or nm in S.SCEN25_REDUCED or nm.startswith("m1_")
      out["not_run_on_this_image" if not planned else "scenarios"][nm] = (
        "not in this image's run set (criteria R1)" if not planned else {"result": "fail (run missing)"})
    return r

  def put(scen, nm, r, specific, ok_specific):
    nonlocal ok
    g = seed_generic(r)
    d = {"run": nm, "generic": g, "specific": specific, "specific_ok": ok_specific}
    d["result"] = result(g["ok"] and ok_specific)
    out["scenarios"][f"{scen} [{nm}]"] = d
    ok &= d["result"] == "pass"

  def steer_after(r, t0, ms):
    st = [c for c in r["calls"] if c["t"] >= t0 and c.get("ref_reason") == C.R_STEERING]
    return (round((st[0]["t"] - t0) * 1e3, 1) if st else None), bool(st) and (st[0]["t"] - t0) * 1e3 <= ms
  n_seed = X.cald["seed_n"]
  want_seed = C.DEB_LIMIT - n_seed
  for nm in ("stop_go_125", "stop_go_long"):
    r = get(nm)
    if not r:
      continue
    A25.N_OF.setdefault(nm, n_seed)
    sg = A25.stop_go_check(nm, r, st_sg if nm == "stop_go_125" else None)
    seeds = r["seed"].get("seeds", [])
    tr = A25.states(r, r["scen"].get("stop0", 0) - 0.5)
    t4 = next((x for x in tr if x[2] == 4), None)
    t6b = next((x for x in tr if x[2] == 6 and t4 and x[1] > t4[1]), None)
    t0 = max(t6b[0], r["scen"].get("go", 0) + 1.0) if t6b else None
    ms, within = steer_after(r, t0, 200) if t0 else (None, False)
    sg["first_steering_ms_after_max(state6,first_DRIVE)"] = ms
    if nm == "stop_go_125":
      okk = (len(seeds) == 1 and seeds[0][2] == want_seed and sg.get("ok_seed_after_go", False)
             and sg.get("ok_state4_on_nth_qualifying_tick", False) and within)
      put("stop_go_seed_125", nm, r, sg, okk)
    else:
      gaps12 = sum(1 for c in reasons_from(r, r["scen"].get("stop0", 0)) if c.get("ref_reason") == C.R_CALL_GAP)
      sg["reason12_calls_from_stop"] = gaps12
      okk = len(seeds) == 1 and seeds[0][2] == want_seed and gaps12 == 0 and within
      put("stop_go_seed_long", nm, r, sg, okk)
  st, fr, tm = X.load("279", "stock_torque_stop", True), get("test_torque_stop_free"), get("test_torque_stop_timed")
  if st and fr:
    idf = A25.identity_block(st, fr, timed=False)
    put("stock_frames_stop_identity (free)", "test_torque_stop_free", fr, idf, idf["identical"] is True)
  if st and tm:
    idt = A25.identity_block(st, tm, timed=True)
    out["scenarios"]["stock_frames_stop_identity (timed, listed) [test_torque_stop_timed]"] = {
      "run": "test_torque_stop_timed", "generic": seed_generic(tm), "listed": idt,
      "result": result(seed_generic(tm)["ok"]), "note": "differences listed, identity required only of the free run"}
    ok &= seed_generic(tm)["ok"]
  r = X.load("279", "m1_override_torque")
  if r:
    seeds = r["seed"].get("seeds", [])
    put("override_exit_no_seed", "m1_override_torque", r, {"seeds": seeds}, not seeds)
  for scen, nm, no_seed in (("first_engage_no_seed", "first_engage", True), ("seed_conditions", "seed_conditions", False),
                            ("seed_block_flip", "seed_block_flip", True), ("seed_permit_flip", "seed_permit_flip", False),
                            ("seed_torque_mix (seed_conditions)", "seed_torque_mix", True),
                            ("seed_sparse (seed_conditions)", "seed_sparse", True)):
    r = get(nm)
    if not r:
      continue
    seeds = r["seed"].get("seeds", [])
    sp = {"seeds": seeds, "flips": r["seed"].get("flips", [])[:6], "inj": r["seed"].get("inj", [])[:6],
          "why_after_stand": dict(__import__("collections").Counter(
            c.get("why") for c in r["seed"].get("calls", []) if c["t"] >= r["scen"].get("stand0", 0)))}
    okk = (not seeds) if no_seed else True
    if nm == "seed_permit_flip":
      # criteria 2.5.3 restated (proof_scenarios.py): no seed write on the injection tick; the gate is never shorter
      # than seed_n qualifying ticks (state 4 no earlier than seed_n - 1 ticks after a seed)
      inj = [x for x in r["seed"].get("inj", []) if len(x) > 1 and x[1] == "permit"]
      ti = inj[0][0] if inj else None
      on_tick = [x for x in seeds if ti is not None and abs(x[0] - ti) < C.TICK_S / 2]
      tr = A25.states(r, r["scen"].get("stop0", 0) - 0.5)
      gate = []
      for x in seeds:
        t4 = next((y for y in tr if y[2] == 4 and y[0] >= x[0]), None)
        gate.append(round((t4[0] - x[0]) / C.TICK_S) if t4 else None)
      sp.update({"inj_tick_t": ti, "seeds_on_inj_tick": on_tick, "ticks_seed_to_state4": gate})
      okk = ti is not None and not on_tick and all(g is None or g >= n_seed - 1 for g in gate)
    put(scen, nm, r, sp, okk)
  for scen, nm in (("gap_pathb", "seed_pathb"), ("gap_pathb", "pathb"), ("gap_n1", "gap1"), ("gap_n5", "gap5"),
                   ("gap_n250", "gap250")):
    r = get(nm)
    if not r:
      continue
    t0 = r["scen"].get("stand0", tb) if nm == "seed_pathb" else tb
    c12 = [c for c in reasons_from(r, t0) if c.get("ref_reason") == C.R_CALL_GAP]
    sp = {"reason12_calls": len(c12), "slot_on_reason12": sorted({c["slot"] for c in c12})[:5],
          "gap": A21.gap_scenario(r, None, t0), "reasons_after": A25.reasons_after(r, t0)[:10]}
    okk = bool(c12) and all(c["slot"] == 0 for c in c12) if nm.startswith("gap") else bool(c12)
    put(scen, nm, r, sp, okk)
  r = get("slow")
  if r:
    put("slow_calls", "slow", r, {"slow_got": r["seed"].get("slow", [])[:5], "reasons_after": A25.reasons_after(r, tb)[:12],
                                  "reason12_calls": sum(1 for c in reasons_from(r, tb) if c.get("ref_reason") == C.R_CALL_GAP)},
        True)
  for nm in ("cal_flip_range", "cal_flip_table", "cal_flip_seed_n", "cal_flip_seed_n_stop", "cal_extreme"):
    r = get(nm)
    if not r:
      continue
    inj = r["seed"].get("inj", [])
    t_inj = inj[0][0] if inj and isinstance(inj[0], (list, tuple)) else tb
    calls = reasons_from(r, t_inj)
    k_ci = next((i for i, c in enumerate(calls) if c.get("ref_reason") == C.R_CAL_INVALID), None)
    nz_after = sum(1 for c in calls[k_ci:] if c["slot"] != 0) if k_ci is not None else None
    sp = {"inj": inj[:4], "calls_to_first_CAL_INVALID": k_ci, "slot_nonzero_from_first_CAL_INVALID": nz_after,
          "seeds": r["seed"].get("seeds", []), "reasons_after": A25.reasons_after(r, t_inj)[:10]}
    okk = k_ci is not None and nz_after == 0
    if nm != "cal_extreme":
      okk = okk and k_ci <= 66
    if nm == "cal_flip_seed_n_stop":
      okk = okk and not r["seed"].get("seeds")
    put("cal_extreme_runtime" if nm == "cal_extreme" else "cal_flip_runtime", nm, r, sp, okk)
  r = get("state_flip")
  if r:
    c13 = [c for c in reasons_from(r, tb) if c.get("ref_reason") == C.R_STATE_FAULT]
    put("state_flip", "state_flip", r, {"reason13_calls": len(c13), "slot_on_reason13": sorted({c["slot"] for c in c13})[:4],
                                        "reasons_after": A25.reasons_after(r, tb)[:12]},
        bool(c13) and all(c["slot"] == 0 for c in c13))
  r = get("flap_125")
  if r:
    f0 = r["scen"].get("flap0", 0)
    seeds = r["seed"].get("seeds", [])
    c12 = sum(1 for c in reasons_from(r, f0) if c.get("ref_reason") == C.R_CALL_GAP)
    put("flap_creep", "flap_125", r, {"seeds": seeds, "reason12_calls_after_flap0": c12,
                                      "lk_states_after_flap0": A25.states(r, f0 - 0.1)[:24]},
        len(seeds) == 5 and all(s_[2] == want_seed for s_ in seeds) and c12 == 0)
  # every other run of this image: generic seed-hook conditions (seed_register_contract in every run)
  gen = {}
  for p in sorted(glob.glob(os.path.join(X.P3, "*", "*.pkl"))):
    nm = os.path.basename(p)[:-4]
    if nm.startswith("census"):
      continue
    drv = os.path.basename(os.path.dirname(p))
    r = X.load(drv, nm)
    g = seed_generic(r)
    gen[f"{drv}/{nm}"] = {"ok": g["ok"], "FAILURES": g["FAILURES"], "seed_calls": g["seed_calls"],
                          "contract_bad": g["contract_bad"]}
    ok &= g["ok"]
  out["seed_register_contract_every_run"] = gen
  out["not_run_on_this_image"].update({"stop_go_seed_25": "needs seed_n 25; both images carry 125 (criteria R1)",
                                       "stop_go_seed_off": "needs seed_n 750 (criteria R1)"})
  out["negative_control"] = {}
  r = X.load("279", "stop_go_125")
  if r:
    fake = dict(r)
    fake["seed"] = dict(r["seed"])
    fake["seed"]["contract_bad"] = [("injected",)]
    fake["seed"]["contract_bad_n"] = 1
    out["negative_control"] = {"input": "stop_go_125 with one register-contract failure injected into the record",
                               "result": result(seed_generic(fake)["ok"])}
  out["result"] = result(ok and not any(isinstance(v, dict) and v.get("result", "").startswith("fail")
                                        for v in out["scenarios"].values()))
  return out


# ---- main ------------------------------------------------------------------------------------------------------------
def main():
  cal = sys.argv[1]
  only = sys.argv[2].split(",") if len(sys.argv) > 2 else None
  X = Ctx(cal)
  os.makedirs(os.path.join(X.D, "proofs"), exist_ok=True)
  print(f"spec {S.SPEC} consts.py sha256 {X.meta['consts_sha256']}\nimage {X.ih} ({cal})", flush=True)
  res = {"P0": p0(X)}
  for pid, fn in (("wp8.1-stock-identity", p81), ("wp8.2-cave-equals-spec", p82), ("wp8.3-motor-output", p83),
                  ("wp8.4-limits", p84), ("wp8.5-timing-stress", p85), ("wp8.6-fault-injection", p86),
                  ("wp8.7-closed-loop", p87), ("wp8.8-builder-and-boot-acceptance", p88),
                  ("wp8.9-rev25-scenarios", p89)):
    if only and pid not in only:
      continue
    print("evaluating", pid, flush=True)
    try:
      res[pid] = fn(X)
    except Exception as e:          # an evaluator error is a failed proof, never a silent pass
      import traceback
      res[pid] = {"result": "fail (evaluator error)", "error": repr(e), "trace": traceback.format_exc()[-1500:]}
  for pid, r in res.items():
    r["id"] = pid
    r["image_sha256"] = X.ih
    json.dump(r, open(os.path.join(X.D, "proofs", pid + ".json"), "w"), indent=1, default=str)
  nc = {}
  for pid, r in res.items():
    n = r.get("negative_control")
    if pid == "wp8.2-cave-equals-spec":
      nc[pid] = "ok" if r.get("negative_control_ok") else "NOT OK"
    elif pid == "wp8.8-builder-and-boot-acceptance":
      nc[pid] = "ok" if r.get("boot", {}).get("ok") and r["builder_tests"]["ok"] else "NOT OK"
    elif isinstance(n, dict) and n:
      vals = [n.get("result")] if "result" in n else [x.get("result") for x in n.values() if isinstance(x, dict)]
      nc[pid] = "ok" if vals and all(v == "fail" for v in vals) else "NOT OK"
    elif pid != "wp8.7-closed-loop":
      nc[pid] = "NOT OK (negative control not run: its input run is missing)"
  # a proof that passes on an incomplete run set is not a pass: list every planned run whose output is missing
  planned = [j for j in S.jobs(X.D, cal, X.meta) if j[0].startswith(("p3_", "stock_", "bare_", "bootacc"))]
  missing = [j[0] for j in planned if not os.path.exists(j[3])]
  final = {}
  for pid, r in res.items():
    rr = r["result"]
    if rr == "pass" and missing and pid not in ("P0", "wp8.7-closed-loop", "wp8.8-builder-and-boot-acceptance"):
      rr = f"fail (incomplete: {len(missing)} planned runs missing)"
    if pid in nc and nc[pid] != "ok" and rr == "pass":
      rr = "fail (negative control did not fail)"
    final[pid] = rr
  stamp = None
  if all(v == "pass" for v in final.values()) and not only:
    sys.path.insert(0, S.BUILDER)
    import build_m1 as BM
    dj = json.load(open(os.path.join(X.D, "builder.diff.json")))
    stamp = os.path.join(X.D, "stamp.json")
    json.dump({"format": BM.STAMP_FORMAT, "image_sha256": X.ih, "cal_name": cal, "builder_inputs": dj.get("inputs"),
               "proofs": [{"id": k, "result": v} for k, v in final.items() if k != "P0"]}, open(stamp, "w"), indent=1)
  summ = {"image_sha256": X.ih, "cal": cal, "spec_dir": S.SPEC, "consts_sha256": X.meta["consts_sha256"],
          "results": final, "negative_controls": nc, "planned_runs_missing": missing, "reuse_checks": X.reuse,
          "stock_side_references_read": [{"path": p, **v} for p, v in sorted(X.reused.items())],
          "harness_sha256": res["P0"].get("harness_sha256"), "stamp_written": bool(stamp),
          "stamp_note": "no stamp: not every proof is pass (see the table above)" if not stamp else stamp}
  json.dump(summ, open(os.path.join(X.D, "summary.json" if not only else "summary_partial.json"), "w"), indent=1, default=str)
  L = [f"WP8 proof suite (spec 2.5.3), image {X.ih} ({cal}), TEST image, NOT for a car",
       f"spec {S.SPEC} consts.py sha256 {X.meta['consts_sha256']}", ""]
  for pid, v in final.items():
    L.append(f"{pid:40s} {v:12s} negative control: {nc.get(pid, '-')}")
  L += ["", summ["stamp_note"]]
  open(os.path.join(X.D, "SUMMARY.txt" if not only else "SUMMARY_partial.txt"), "w").write("\n".join(L) + "\n")
  print("\n".join(L))


if __name__ == "__main__":
  main()
