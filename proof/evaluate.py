"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

WP8 proof suite, evaluator, spec revision 2.5.4 and 2.6.4 (suite.PROFILE, from the spec's BUILD_ID, CAL_VERSION and
text; for 2.6.4 the pins of proof/criteria_264_restatement.md, which change pins and the run set, not a rule, and the
ADOPTED amendment A86K2 (8.6 refuse parts cK / dK in place of A86 (c) / (d), build-12 profile only, proof/a86k2.py);
2.6.2, 2.6.1 and 2.6.0 are refused): applies the rules of proof/criteria.md (the 2.5.4 and 2.5.3 restatements
and amendment A86 (8.6 refuse, 2026-12-08) first,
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
import cal_sources as CS  # noqa: E402  (spec30, on sys.path through cavemu)
C, AR = A21.C, A21.A
FW_STOCK = os.path.join(S.FW, "results", "p3")
# revision 3.1: the evaluator's own subprocesses have deadlines too (suite.RT, x WP8_TIMEOUT_SCALE); a run that passes
# one comes back with exit code 124 and "FAILED(timeout)" in its output, which fails the proof it belongs to
T_EVAL = 3600 * S.TIMEOUT_SCALE


def run_cp(argv, timeout=None, **kw):
  """subprocess.run(argv, capture_output=True, text=True, **kw) with a deadline."""
  import types
  rc, so, se, to = S.RT.run_capture(argv, timeout or T_EVAL, **kw)
  return types.SimpleNamespace(returncode=rc, stdout=so, stderr=se, timed_out=to)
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
    bout = os.path.join(S.OUT, f"build_{cal}")
    img = [f for f in os.listdir(bout) if f.endswith(".bin")][0]
    self.ih = sha_file(os.path.join(bout, img))
    self.D = os.path.join(S.OUT, self.ih)
    self.meta = json.load(open(os.path.join(self.D, "meta.json")))
    self.P3 = os.path.join(self.D, "p3")
    self.used = {}
    self.reused = {}
    self._cache = {}
    self.cald = CS.load(cal)
    A21.R, A21.R_STOCK, A21.IMAGE = self.P3, FW_STOCK, os.path.join(self.D, "image.bin")
    self.reuse = self.reuse_checks()
    global STACK_DEPTH, STACK_WIN
    sw = json.load(open(S.STACK_WINDOW))
    assert sw["cave_sha256"] == S.CAVE_SHA, "stack window file is for another cave"
    STACK_DEPTH = sw["depth"]
    STACK_WIN = (ENTRY_SP - STACK_DEPTH, ENTRY_SP - 1)
    # analyze25's identity window (stack_d) is the same measured D (results25/cost25.json otherwise; equal at 2.5.4)
    os.environ["EPS_STACK_D"] = str(STACK_DEPTH)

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
  fwimg = os.path.join(S.FW, "images", ("test26_" if S.R26 else "test25_") + X.cal[4:] + ".bin")   # 2.6.x: mk_image.py
  if S.R28:   # criteria_28.md: the trial's mk_image image of the same cave and calibration
    fwimg = os.path.join(S.FW, "images", "rev28r5_" + X.cal[11:] + "_TEST_ONLY.bin")   # firmware/mk_image.py, optional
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
  if S.R28:   # criteria_28.md U0: the cave is 26d8044a and the block is version 12
    out["profile_2.8"] = b28 = build28_identity(img)
    ok = ok and b28["ok"]
  elif S.R261:   # proof/criteria_264_restatement.md T0: build 12 means 2.6.4; 2.6.3 / 2.6.2 / 2.6.1 / 2.6.0 images are refused
    out[f"build12_profile_{S.PROFILE}"] = b12 = build12_identity(img)
    ok = ok and b12["ok"]
  # negative control: the 2.5 firmware image (cave 98eaedf5) in place of this one: the cave check must fail
  neg = {"input": fwimg}
  if os.path.exists(fwimg):
    b = open(fwimg, "rb").read()
    neg["cave_sha256"] = hashlib.sha256(b[0x4BB00:0x4BB00 + len(open(os.path.join(S.CAVE_IN, 'cave.bin'), 'rb').read())]).hexdigest()
    neg["result"] = result(neg["cave_sha256"] == S.CAVE_SHA and sha_file(fwimg) == X.ih)
  out["negative_control"] = neg
  if S.R28:   # criteria_28.md U0: the 2.6.4 r8q image and the round-4 trial image must each fail the 2.8 identity
    for tag, p_ in NEG_IMAGES():
      if os.path.exists(p_):
        b28n = build28_identity(open(p_, "rb").read())   # read only
        out[f"negative_control_{tag}_image"] = {"input": p_, **b28n, "result": result(b28n["ok"])}
      else:
        out[f"negative_control_{tag}_image"] = {"input": p_, "result": f"not run ({tag} image missing)"}
  if S.R261 and not S.R28:   # added for 2.6.1, kept for 2.6.4 (stricter, not a criteria change): superseded images must be refused
    for tag, ih_ in (("2.6.0", "bde8eb17e3dd28fcff31b3e47cbf9fc414dbe6b7780850e5f7c20b60bf19888c"),
                     ("2.6.1", "7a4dce3f74c945b9354f834bf62d2b045c163c89822b89fb584fb0dc15a0cbe0"),
                     ("2.6.2", "1ac0fc687f4eec97cf94e2f4bc64b6f1896c0c0463a4e558ae175e93c6d9c7e5"),
                     ("2.6.3", "7ecfabc8c6e046e448e76f0fe4df591415c7bef669ebee01e7dc4dfe4925a8a3")):
      # the 2.6.2 and 2.6.3 images are read from their builder directories (final262_r8k, final263_r8n)
      fin = {"2.6.2": "final262_r8k", "2.6.3": "final263_r8n"}.get(tag)
      p_ = (os.path.join(S.HERE, "out", ih_, "image.bin") if fin is None else
            next(iter(glob.glob(os.path.join(S.BUILDER, "out", fin, "TEST-ONLY-NOT-FOR-CAR_*.bin"))), ""))
      if os.path.exists(p_):
        b12n = build12_identity(open(p_, "rb").read())   # read only
        out[f"negative_control_{tag}_image"] = {"input": p_, **b12n, "result": result(b12n["ok"])}
      else:
        out[f"negative_control_{tag}_image"] = {"input": p_, "result": f"not run ({tag} image missing)"}
  out["result"] = result(ok)
  return out


def build12_identity(img):
  """2.6.4 profile identity of an image: the cave at 0x4BB00 is the pinned 2.6.4 cave (not the 2.6.3 cave d0534867, the
  2.6.2 cave 9ec01e5b, the 2.6.1 cave 07c4b2d4 or the 2.6.0 cave 41f4db1a) and the calibration block carries BUILD 12's
  CAL_VERSION 8 (a 2.6.0 block is version 7). 2.6.1 to 2.6.4 images can carry the same block (same CAL_ID): only the
  cave tells them apart."""
  n = len(open(os.path.join(S.CAVE_IN, "cave.bin"), "rb").read())
  cave = hashlib.sha256(img[0x4BB00:0x4BB00 + n]).hexdigest()
  cave261 = hashlib.sha256(img[0x4BB00:0x4BB00 + 12242]).hexdigest()       # the 2.6.1 cave is 12242 B
  off, kind = C.CAL_OFFSETS["version"][:2] if isinstance(C.CAL_OFFSETS["version"], tuple) else (C.CAL_OFFSETS["version"], "s32")
  ver = int.from_bytes(img[C.CAL_ADDR + off:C.CAL_ADDR + off + 4], "big", signed=True)
  cave260 = hashlib.sha256(img[0x4BB00:0x4BB00 + 12174]).hexdigest()       # the 2.6.0 cave is 12174 B
  cave262 = hashlib.sha256(img[0x4BB00:0x4BB00 + 12338]).hexdigest()       # the 2.6.2 cave is 12338 B
  cave263 = hashlib.sha256(img[0x4BB00:0x4BB00 + 12354]).hexdigest()       # the 2.6.3 cave is 12354 B
  return {"cave_sha256": cave, "cave_is_2.6.4": cave == S.CAVE_264_SHA, "cave_is_2.6.3": cave263 == S.CAVE_263_SHA,
          "cave_is_2.6.2": cave262 == S.CAVE_262_SHA,
          "cave_is_2.6.1": cave261 == S.CAVE_261_SHA, "cave_is_2.6.0": cave260 == S.CAVE_260_SHA,
          "cal_version": ver, "ok": cave == S.CAVE_264_SHA and ver == 8 and C.CAL_VERSION == 8}


def NEG_IMAGES():
  """The images P0's identity must refuse: 2.8 the 2.6.4 r8q and the round-4 trial image; 2.9 (criteria_29 U0) the
  2.6.4 r8q and the 2.8 r9b image (cave 26d8044a)."""
  r8q = ("2.6.4_r8q", next(iter(glob.glob(os.path.join(S.BUILDER, "out", "final264_r8q", "TEST-ONLY-NOT-FOR-CAR_*.bin"))), ""))
  if S.R32:   # criteria_32.md U0: the 3.1 r9c image (cave 1b70b75d) as well
    return (r8q, ("2.8_r9b", next(iter(glob.glob(os.path.join(S.BUILDER, "out", "final28_r9b", "TEST-ONLY-NOT-FOR-CAR_*.bin"))), "")),
            ("2.9_r9b", next(iter(glob.glob(os.path.join(S.BUILDER, "out", "final29_r9b", "TEST-ONLY-NOT-FOR-CAR_*.bin"))), "")),
            ("3.0_r9b", next(iter(glob.glob(os.path.join(S.BUILDER, "out", "final30_r9b", "TEST-ONLY-NOT-FOR-CAR_*.bin"))), "")),
            ("3.1_r9c", next(iter(glob.glob(os.path.join(S.BUILDER, "out", "final31_r9c", "TEST-ONLY-NOT-FOR-CAR_*.bin"))), "")))
  if S.R31:   # criteria_31.md U0: the 3.0 r9b image (cave a65aac45), the 2.9 and the 2.8 r9b images
    return (r8q, ("2.8_r9b", next(iter(glob.glob(os.path.join(S.BUILDER, "out", "final28_r9b", "TEST-ONLY-NOT-FOR-CAR_*.bin"))), "")),
            ("2.9_r9b", next(iter(glob.glob(os.path.join(S.BUILDER, "out", "final29_r9b", "TEST-ONLY-NOT-FOR-CAR_*.bin"))), "")),
            ("3.0_r9b", next(iter(glob.glob(os.path.join(S.BUILDER, "out", "final30_r9b", "TEST-ONLY-NOT-FOR-CAR_*.bin"))), "")))
  if S.R30:   # criteria_30 U0: the 2.9 r9b image (cave f4a8a6fa) and the 2.8 r9b image
    return (r8q, ("2.8_r9b", next(iter(glob.glob(os.path.join(S.BUILDER, "out", "final28_r9b", "TEST-ONLY-NOT-FOR-CAR_*.bin"))), "")),
            ("2.9_r9b", next(iter(glob.glob(os.path.join(S.BUILDER, "out", "final29_r9b", "TEST-ONLY-NOT-FOR-CAR_*.bin"))), "")))
  if S.R29:
    return (r8q, ("2.8_r9b", next(iter(glob.glob(os.path.join(S.BUILDER, "out", "final28_r9b", "TEST-ONLY-NOT-FOR-CAR_*.bin"))), "")))
  return (r8q, ("2.8_round4", os.path.join(S.EA, "control", "rev27_trial_2026-12-10", "images", "rev28r4_r9b_TEST_ONLY.bin")))


def build28_identity(img):
  """criteria_28.md U0 identity of an image: the cave at 0x4BB00 is the pinned 2.8 cave 26d8044a and the calibration
  block is version 12."""
  n = len(open(os.path.join(S.CAVE_IN, "cave.bin"), "rb").read())
  cave = hashlib.sha256(img[0x4BB00:0x4BB00 + n]).hexdigest()
  off = C.CAL_OFFSETS["version"][0] if isinstance(C.CAL_OFFSETS["version"], tuple) else C.CAL_OFFSETS["version"]
  ver = int.from_bytes(img[C.CAL_ADDR + off:C.CAL_ADDR + off + 4], "big", signed=True)
  return {"cave_sha256": cave, "cave_is_2.8": cave == S.CAVE_28_SHA, "cal_version": ver,
          "ok": cave == S.CAVE_28_SHA and ver == 12 and C.CAL_VERSION == 12}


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


NA_NO_STATE6 = "not applicable (no state-6 entry on this drive; criteria L7)"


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
    # criteria L7: a drive with no main-hook entry (no state 6, e.g. 29a) makes the L1 check not applicable
    d["zero_cycle"]["checks"]["entry_sp_is_0xFFF8BF78_and_depth_within_window (L1)"] = (
      NA_NO_STATE6 if not sps else (sps == {ENTRY_SP} and fr["stack_depth"] <= STACK_DEPTH))
    d["zero_cycle"]["seed"] = seed_generic(fr)
    tx = A21.classify_payload_diffs(st, tm)
    mon = A21.monitor_diff(st, tm)
    noise_cols = set(A21.monitor_diff(st, n1)["columns"]) | set(A21.monitor_diff(st, n2)["columns"])
    fbt = A21.fault_bitmap(st, tm)
    # criteria L7: timing differences are judged by the --free-cave identity (test_free equals stock in every monitor
    # row); the noise-reference columns are kept as information only (they do not model the seed hook)
    mon_free = A21.monitor_diff(st, fr)
    d["real_timing"] = {"tx": tx, "monitor": mon, "fault_bitmap": fbt,
                        "information (criteria L7)": {"noise_monitor_columns": sorted(noise_cols),
                                                      "monitor_columns_subset_of_noise": set(mon["columns"]) <= noise_cols},
                        "free_cave_monitor": {k_: mon_free.get(k_) for k_ in ("rows_differ", "columns")},
                        "checks": {"n_failures=0": tx["n_failures"] == 0,
                                   "free_cave_monitor_rows_equal_stock (L7)": mon_free["rows_differ"] == 0,
                                   "fault_bitmap_equal": fbt["ticks_differ"] == 0}}
    d["result"] = result(all(v is True or v == NA_NO_STATE6 for v in d["zero_cycle"]["checks"].values())
                         and all(d["real_timing"]["checks"].values()))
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
  m2 = m2_state(X)
  out["mutant_cache"] = m2["summary"]
  for v in sorted(os.listdir(S.NEG_DIR)):
    if not v.startswith("neg_") or not os.path.isfile(os.path.join(S.NEG_DIR, v, "cave.bin")):
      continue
    if m2["mode"] == "M2":
      vj = m2["verdict"].get(v)
    else:   # legacy key (mutant cave + consts.py), images proven before amendment M2: read as before, flagged
      key = S.sha(open(os.path.join(S.NEG_DIR, v, "cave.bin"), "rb").read()
                  + open(os.path.join(S.SPEC, "consts.py"), "rb").read())[:16]
      vj = os.path.join(S.OUT, "neg_cache", f"{v}_{key}", "verdict.json")
    if not vj or not os.path.exists(vj):
      negs[v] = {"ran": False}
      if m2["mode"] == "M2" and v in m2["lc"]:          # reported per image even when the shared verdict is missing
        negs[v]["LC_image_calibration"] = m2["lc"][v]
      continue
    vd = json.load(open(vj))
    negs[v] = {"ran": True, "caught": vd["caught"], "caught_at": vd.get("caught_at"), "levels": vd["levels"],
               "equivalent_mutant_listed": v in S.EQUIVALENT_MUTANTS}
    if m2["mode"] == "M2" and v in m2["lc"]:            # M2 level LC on this image's calibration
      lc = m2["lc"][v]
      negs[v]["LC_image_calibration"] = lc
      if lc.get("caught_LC") and not vd["caught"]:
        negs[v]["caught"], negs[v]["caught_at"] = True, "LC"
  uncaught = [v for v, x in negs.items() if x["ran"] and not x["caught"] and v not in S.EQUIVALENT_MUTANTS]
  notrun = [v for v, x in negs.items() if not x["ran"]]
  if m2["mode"] == "M2":
    notrun += [f"{v} (level LC)" for v in m2["affected"] if v not in m2["lc"]]
    if m2["key_mismatch"]:
      notrun += [f"{v} (verdict key does not match this spec/harness/emulator)" for v in m2["key_mismatch"]]
    if not m2["summary"]["cave_equals_plain"]:
      notrun.append("M2: the image's cave is not the plain build the mutants were made from")
  out["negative_control"] = {"mutants": len(negs), "ran": sum(x["ran"] for x in negs.values()),
                             "caught": sum(x.get("caught", False) for x in negs.values()),
                             "not_caught_listed_equivalent": [v for v, x in negs.items() if x["ran"] and not x["caught"]
                                                              and v in S.EQUIVALENT_MUTANTS],
                             "not_caught_unlisted": uncaught, "not_run": notrun, "per_mutant": negs}
  if S.R28:
    # criteria_28.md U1 with the owner's ruling of 2026-12-11: the 2.8 list lives proof-side for this revision
    # (proof/negative_controls_28.py; it moves into spec27 at the next full rerun). An uncaught mutant passes only if it
    # is listed there (equivalent, or a recorded deviation) AND its direct tests in proof/test_neg28_direct.py pass.
    # 2.9 (criteria_29 U1): the list is spec30/negative_controls.py (EQUIVALENT_29, DEVIATIONS_29, DIRECT_TESTS_29) and
    # the tests spec30/tests/test_neg_direct.py
    if S.R29:
      import importlib.util as ilu
      _sp = ilu.spec_from_file_location("nc29_list", os.path.join(S.SPEC, "negative_controls.py"))
      _m = ilu.module_from_spec(_sp)
      sys.path.insert(0, S.SPEC)
      _sp.loader.exec_module(_m)
      NC28 = (type("NC31", (), dict(EQUIVALENT_28=_m.EQUIVALENT_31, DEVIATIONS_28=_m.DEVIATIONS_31,
                                    DIRECT_TESTS=_m.DIRECT_TESTS_31)) if S.R31 else
              type("NC30", (), dict(EQUIVALENT_28=_m.EQUIVALENT_30, DEVIATIONS_28=_m.DEVIATIONS_30,
                                    DIRECT_TESTS=_m.DIRECT_TESTS_30)) if S.R30 else
              type("NC29", (), dict(EQUIVALENT_28=_m.EQUIVALENT_29, DEVIATIONS_28=_m.DEVIATIONS_29,
                                    DIRECT_TESTS=_m.DIRECT_TESTS_29)))
      tf, list_file, tcwd = os.path.join(S.SPEC, "tests", "test_neg_direct.py"), os.path.join(S.SPEC, "negative_controls.py"), S.SPEC
    else:
      import negative_controls_28 as NC28
      tf, list_file, tcwd = os.path.join(HERE, "test_neg28_direct.py"), os.path.join(HERE, "negative_controls_28.py"), HERE
    pt = run_cp([sys.executable, "-m", "pytest", "-q", "-p", "no:cacheprovider", "-rA", tf], cwd=tcwd, env=S.env())
    passed = {ln.split("::")[1].split()[0] for ln in pt.stdout.splitlines() if ln.startswith("PASSED ") and "::" in ln}
    listed = {}
    for v in list(uncaught):
      kind = "equivalent" if v in NC28.EQUIVALENT_28 else "recorded deviation" if v in NC28.DEVIATIONS_28 else None
      if kind is None:
        continue
      need = NC28.DIRECT_TESTS.get(v, ())
      listed[v] = {"kind": kind, "reason": (NC28.EQUIVALENT_28.get(v) or NC28.DEVIATIONS_28.get(v)),
                   "direct_tests": {t: t in passed for t in need}}
      if need and all(t in passed for t in need):
        uncaught.remove(v)
    out["negative_control"]["rev28_list"] = {
      "file": list_file, "sha256": sha_file(list_file),
      "tests": tf, "tests_sha256": sha_file(tf), "pytest_rc": pt.returncode,
      "pytest_tail": pt.stdout.strip().splitlines()[-1:] if pt.stdout.strip() else [],
      "owner": "location (proof-side) and both entries owner-accepted 2026-12-11", "entries": listed}
    out["negative_control"]["not_caught_listed_rev28"] = sorted(listed)
    out["negative_control"]["not_caught_unlisted"] = uncaught
  out["negative_control_ok"] = bool(negs) and not uncaught and not notrun
  out["result"] = result(ok and out["negative_control_ok"])
  return out


def m2_state(X):
  """Amendment M2: the mutant verdicts this image may use. "M2" when suite.py wrote negcal/index.json for the image
  (runs after M2); otherwise "legacy" (the pre-M2 key, read exactly as before and flagged for a rerun)."""
  import negcov as NCV
  ij = os.path.join(X.D, "negcal", "index.json")
  if not os.path.exists(ij):
    return {"mode": "legacy", "summary": {
      "cache_key": "legacy (mutant cave + consts.py only, before amendment M2)",
      "note": "verdicts under the legacy key cannot be shown to match the M2 key (spec, harness, ladder and emulator "
              "were not recorded); rerun the mutant set under M2 at the next final-image proof"}}
  idx = json.load(open(ij))
  emus = {XC_canonical()}
  ej = os.path.join(X.D, "emulator.json")
  if os.path.exists(ej):
    emus.add(json.load(open(ej)).get("build_id"))
  verdict, mismatch = {}, []
  for v in sorted(os.listdir(S.NEG_DIR)):
    src = os.path.join(S.NEG_DIR, v)
    if not v.startswith("neg_") or not os.path.isfile(os.path.join(src, "cave.bin")):
      continue
    found = None
    for em in sorted(e for e in emus if e):
      harness = S.FWE if em == XC_canonical() else S.XC.FAST_FWE
      comp = NCV.components(src, S.SPEC, harness, S.L3, em)
      p = os.path.join(S.OUT, "neg_cache", f"{v}_k2_{NCV.key(comp)}", "verdict.json")
      if os.path.exists(p):
        if json.load(open(p)).get("key_components") != comp:
          mismatch.append(v)
        found = p
        break
    verdict[v] = found
  lc = {v: r for v, r in (idx.get("per_mutant_LC") or {}).items()}
  summ = {"cache_key": "M2 (mutant cave, spec dir, harness, ladder, emulator)",
          "cave_equals_plain": idx["cave_equals_plain"], "image_pcs": idx["image_pcs"],
          "shared_ladder_pcs": idx["shared_pcs"], "uncovered_pcs": idx["uncovered_pcs"],
          "coverage_subset": idx["shared_pcs"] is not None and not idx["uncovered_pcs"],
          "level_LC_mutants": idx["affected"],
          "equivalent_mutants_under_image_calibration": {v: lc.get(v) for v in S.EQUIVALENT_MUTANTS}}
  return {"mode": "M2", "summary": summ, "verdict": verdict, "lc": lc, "affected": idx["affected"],
          "key_mismatch": mismatch}


def XC_canonical():
  return S.XC.canonical_id(S.FWE)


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
PAIRS = ("good", "override_torque", "back_to_torque", "gap_silence", "speed_status",
         "speed_silence_long")   # criteria L9: speed_silence renamed to speed_silence_long in harness 2.4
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
_IH = [None]   # the image under evaluation (main)


def stress_pair(t, s, lv):
  ts, ss = A21.stress_summary(t), A21.stress_summary(s)
  fv = lambda r: sorted({e[3].hex() for e in r["ext"] if any(e[3])})  # noqa: E731
  keys = ("stop", "ticks", "wdt", "slack_ms_min_after_t6", "passes_over_4.05ms", "sp_min", "fault_bitmap_nonzero_ticks")
  d = {"test": {k: ts.get(k) for k in keys}, "stock": {k: ss.get(k) for k in keys}}
  tsp, ssp = t["sp_min"][0], s["sp_min"][0]
  # owner ruling 2026-12-14 (proof/ruling_2026-12-14_l6_stack.md): 3.0 may go up to SEED_DISP (16) bytes below stock,
  # as 8.9 L3 allows; 2.9 and older keep the strict rule. 3.1: extended by the owner to image cedbe5c7 (cave 1b70b75d)
  # on 2026-12-15 (proof/ruling_2026-12-15_a86a_l6.md)
  # 3.2 (criteria_32.md U2): strict unless the owner rules for the image on this rule (suite.RULED32_IMAGES["8.5"])
  allow = S.R30 and (not S.R31 or S.CAVE_SHA.startswith("1b70b75d") or (S.R32 and _IH[0] in S.RULED32_IMAGES["8.5"]))
  ch = {"sp_not_deeper_than_stock": tsp >= ssp - (SEED_DISP if allow else 0),   # 3.0, and 3.1's cave 1b70b75d: by at most 16 bytes
        "sp_above_limit_0xFFF8B138": tsp > 0xFFF8B138}
  d["sp_below_stock_bytes(info)"] = ssp - tsp
  if S.R32:
    d["sp_within_16_bytes_of_stock(info: the 3.1 allowance)"] = tsp >= ssp - SEED_DISP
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


def l6_level(X, t, s, lv, old):
  """criteria L6 (a level where stock itself resets): the free-cave test run equals stock in every log row, and the
  timed test run resets no earlier than stock's reset tick minus ceil(cave cycle share in ticks). The cave cycle
  share is the cave's own cycles in the timed run (main calls + seed calls without the stock 0x4B734 chain) over
  the cycles of one 4 ms tick."""
  import math
  tf = X.load("279", f"stress_test_free-m1-{lv}")
  d = {"rule": "criteria L6", "replaced_checks (old, information)": old["checks"], "old_result": old["result"],
       "test": old["test"], "stock": old["stock"]}
  if tf is None:
    d["result"] = "fail (run missing: stress_test_free-m1-%d)" % lv
    return d
  per_tick = t["F"] * C.TICK_S
  main_cy = sum(c.get("cycles", 0) for c in t["calls"])
  seed_cy = sum(t["seed"].get("cycles_excl", []))
  share = (main_cy + seed_cy) / per_tick
  nt, ns, nf = len(t["log"]), len(s["log"]), len(tf["log"])
  diff_rows = [i for i in range(max(nf, ns)) if i >= nf or i >= ns or tf["log"][i] != s["log"][i]]
  d["free_cave"] = {"ticks(free,stock)": (nf, ns), "rows_differ": len(diff_rows), "first_differing_rows": diff_rows[:5],
                    "reason(free,stock)": (tf["reason"], s["reason"]), "sp_min(free,stock)": (hex(tf["sp_min"][0]),
                                                                                              hex(s["sp_min"][0]))}
  d["reset_tick"] = {"stock_ticks": ns, "test_ticks": nt, "cave_cycles(main,seed_excl_stub)": (main_cy, seed_cy),
                     "cycles_per_tick": per_tick, "cave_cycle_share_ticks": round(share, 3),
                     "allowed_earliest": ns - math.ceil(share), "test_reason": t["reason"], "stock_reason": s["reason"]}
  margin = t["sp_min"][0] - 0xFFF8B138
  d["sp (L11)"] = {"sp_min_timed_test": hex(t["sp_min"][0]), "margin_bytes_above_0xFFF8B138": margin,
                   "sp_min(free,stock)": (hex(tf["sp_min"][0]), hex(s["sp_min"][0]))}
  ch = {"free_cave_identical_every_log_row (L6)": not diff_rows and tf["log"] == s["log"],
        "test_reset_no_earlier_than_stock-ceil(share) (L6)": nt >= ns - math.ceil(share),
        "timed_sp_min_above_0xFFF8B138_by_>=1024B (L11)": margin >= 1024,
        "free_cave_sp_min_equals_stock (L11)": tf["sp_min"][0] == s["sp_min"][0]}
  # L6 names the criterion at this level as the two checks above; the level's other checks are listed, not required
  d["information (not required by L6)"] = {
    "wdt_fired_both": t["wdt"]["fired"] and s["wdt"]["fired"],
    "sp_min(timed test, stock)": (hex(t["sp_min"][0]), hex(t["sp_min"][1]) if len(t["sp_min"]) > 1 else None,
                                  hex(s["sp_min"][0])),
    "sp_not_deeper_than_stock": old["checks"]["sp_not_deeper_than_stock"],
    "sp_deeper_by_bytes": s["sp_min"][0] - t["sp_min"][0],
    "sp_above_limit_0xFFF8B138": old["checks"]["sp_above_limit_0xFFF8B138"]}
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
    if lv in S.STRESS_STOCK_RESETS:
      out["levels"][lv] = l6_level(X, t, s, lv, out["levels"][lv])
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
  """criteria 8.6 restated: consts.inert_release_bound_ms(cal, variant). criteria L5: for repeat_ctr the bound is
  measured from the call that consumes the first injected frame when that frame is good by the spec (its counter
  differs from the frame before it); otherwise from t_bad."""
  sl, sz = C.inert_release_bound_ms(cal, variant)
  l5 = None
  if variant == "repeat_ctr":
    fr = [x for x in r.get("frames243", []) if x[2] in ("m1", "can0")]
    i = next((i for i, x in enumerate(fr) if x[0] / r["F"] >= tb), None)
    if i:
      prev_c, first_c, t_f = fr[i - 1][1][0] >> 4, fr[i][1][0] >> 4, fr[i][0] / r["F"]
      good = prev_c != first_c
      cons = next((c for c in r["calls"] if c["t"] >= t_f), None)
      l5 = {"rule": "criteria L5", "first_injected_frame_t": round(t_f, 6), "ctr(prev,first)": (prev_c, first_c),
            "first_frame_good_by_spec": good, "consuming_call(t,tick)": (round(cons["t"], 6), cons["tick"]) if cons else None,
            "t_bad": round(tb, 6)}
      if good and cons:
        l5["measured_from"] = "consuming call"
        l5["offset_ms_from_t_bad"] = round((cons["t"] - tb) * 1e3, 3)
        tb = cons["t"]
      else:
        l5["measured_from"] = "t_bad"
  calls = [c for c in r["calls"] if c["t"] >= tb]
  steer_late = [c for c in calls if c["t"] > tb + sl / 1e3 and c.get("ref_reason") == C.R_STEERING]
  nz_late = [c for c in calls if c["t"] > tb + sz / 1e3 and c["slot"] != 0]
  nz = [c for c in calls if c["slot"] != 0]
  st = [c for c in calls if c.get("ref_reason") == C.R_STEERING]
  return {"bound_ms(steer_last, slot_zero)": (sl, sz), "class": C.INERT_CLASSES[variant],
          "last_steering_call_ms": round((st[-1]["t"] - tb) * 1e3, 1) if st else None,
          "last_nonzero_slot_ms": round((nz[-1]["t"] - tb) * 1e3, 1) if nz else None,
          "steering_calls_after_bound": len(steer_late), "slot_nonzero_calls_after_bound": len(nz_late),
          **({"L5": l5} if l5 else {}), "ok": not steer_late and not nz_late}


# ---- 8.6 refuse: amendment A86 (criteria.md, 2026-12-08, accepted by the owner AFTER the failing run) ---------------
A86_TX_FIELDS = ("ctr_fast", "ctr_slow", "tx_fast", "tx_slow", "page_ix", "tx_pending")   # not part of control state


def a86_control_offsets():
  tx = set()
  for nm in A86_TX_FIELDS:
    off, kind = C.STATE_FIELDS[nm]
    tx |= set(range(off, off + AR.SIZE[kind]))
  return tuple(j for j in range(C.STATE_SIZE) if j not in tx)


A86_CTRL = None


def a86_field(j):
  best = None
  for nm, (off, kind) in C.STATE_FIELDS.items():
    if off <= j < off + AR.SIZE[kind]:
      return nm
    if off <= j and (best is None or off > best[0]):
      best = (off, nm)
  return f"unused+{j:#x}"


def a86_ctrl_diff(a, b):
  """Field names of the control part (every state byte outside A86_TX_FIELDS) that differ between two state blocks."""
  if a == b:
    return []
  return sorted({a86_field(j) for j in A86_CTRL if a[j] != b[j]})


def a86_spec_slot(cls, cal_blob, pre, inputs, sizes):
  """The spec (class cls) from state block `pre` fed `inputs`: the slot after one fw_tick (diag254_86 cross-feed)."""
  ref = cls(cal_blob=cal_blob)
  m = ref.mem
  m.wr_bytes(C.STATE_BASE, pre)
  for addr, v in inputs.items():
    m.wr_bytes(addr, v.to_bytes(sizes[addr], "big"))
  ref.fw_tick()
  return m.rd(C.SLOT, "s16")


def a86_reproduces(sx, run):
  """The --specside re-run is the proof run: log, TX, mismatch count and every call's tick, inputs and slot equal."""
  if sx is None or run is None:
    return {"ok": False, "why": "run missing"}
  if sx is run:
    return {"ok": True, "same_file": True}
  d = {"log_equal": sx["log"] == run["log"], "tx_equal": sx["tx"] == run["tx"],
       "mismatch_equal": sx["mismatch"] == run["mismatch"], "calls": (len(sx["calls"]), len(run["calls"])),
       "calls_equal(tick,inputs,slot)": len(sx["calls"]) == len(run["calls"]) and all(
           a["tick"] == b["tick"] and a["inputs"] == b["inputs"] and a["slot"] == b["slot"]
           for a, b in zip(sx["calls"], run["calls"])),
       "img_sha256_equal": sx.get("img_sha256") == run.get("img_sha256")}
  d["ok"] = all(v for k, v in d.items() if k != "calls")
  return d


def a86_parts():
  """The parts 8.6 refuse is judged on: A86 (a)-(d); for the build-12 (2.6.3) profile the ADOPTED amendment A86K2
  (criteria.md, 2026-12-08) puts cK and dK (proof/a86k2.py) in place of (c) and (d). Build 11 keeps A86 as proven."""
  return ("a", "b", "cK", "dK") if S.R261 else ("a", "b", "c", "d")


def refuse_a86(R, G, RF, GF, SXR, SXG, SR, SG, cls, sub=None):
  """criteria.md amendment A86 (8.6 refuse), and for the build-12 profile A86K2 (parts cK, dK). R/G: the timed
  refuse/good runs judged; RF/GF: the --free-cave pair; SXR/SXG: the loopx --specside re-runs of R/G (must reproduce
  them), SR/SG their per-call spec records; cls: the spec class both runs were compared against. Every part is
  computed from these files; nothing is entered by hand. sub defaults to a86_parts()."""
  sub = a86_parts() if sub is None else sub
  global A86_CTRL
  if A86_CTRL is None:
    A86_CTRL = a86_control_offsets()
  out = {}
  # (a) free-cave identity
  if "a" in sub:
    if RF is None or GF is None:
      out["a"] = {"ok": False, "why": "free-cave run missing"}
    else:
      n = min(len(RF["log"]), len(GF["log"]))
      rows = [k for k in range(n) if RF["log"][k][5] != GF["log"][k][5]]
      out["a"] = {"rule": "free-cave refuse equals free-cave good on 0x5038 on every tick",
                  "rows": (len(RF["log"]), len(GF["log"])), "rows_5038_differ": len(rows),
                  "first(t,refuse,good)": [(round(RF["log"][k][0], 4), RF["log"][k][5], GF["log"][k][5]) for k in rows[:6]],
                  "rows_any_column_differ(info)": sum(1 for k in range(n) if RF["log"][k] != GF["log"][k]),
                  "free_cave_flags": (RF.get("free_cave"), GF.get("free_cave")), "m1": (RF.get("m1"), GF.get("m1")),
                  "refusals_injected(info)": A21.refuse(RF)["calls_with_refusal"],
                  "spec_mismatch(refuse_free,good_free)(info)": (RF["mismatch"], GF["mismatch"])}
      out["a"]["ok"] = (len(RF["log"]) == len(GF["log"]) and not rows and RF.get("free_cave") is True
                        and GF.get("free_cave") is True and RF.get("m1") == "refuse" and GF.get("m1") == "good")
      if S.R31:
        # 3.2 (criteria_32.md U2): the bounded rule is reported, and judged only for an image the owner has ruled on
        # on this rule (suite.RULED32_IMAGES["8.6a"]); otherwise exact equality, as 3.0
        strict32 = S.R32 and _IH[0] not in S.RULED32_IMAGES["8.6a"]
        # revision 3.1 (owner ruling 2026-12-15, proof/ruling_2026-12-15_a86a_l6.md): the free pair by the bounded
        # rule (a86k2.part_a_free); exact equality stays as information. 3.0 and older keep exact equality.
        import a86k2 as A2
        bk = A2.part_a_free(RF, GF)
        out["a"].update({"exact_equality(info)": out["a"]["ok"], "rule": bk["rule"], "bounded": bk})
        out["a"]["ok"] = (bk["ok"] and RF.get("free_cave") is True and GF.get("free_cave") is True
                          and RF.get("m1") == "refuse" and GF.get("m1") == "good")
        if strict32:
          out["a"]["bounded_rule_ok(info: the 3.1 ruling)"] = out["a"]["ok"]
          out["a"]["ok"] = out["a"]["exact_equality(info)"]
          out["a"]["rule"] = "3.2 without an owner ruling: exact equality (the bounded rule reported)"
  # (b) zero mismatches, no stray writes, no 0x6B2 counter jumps (timed refuse run)
  if "b" in sub:
    if R is None:
      out["b"] = {"ok": False, "why": "timed refuse run missing"}
    else:
      rf = A21.refuse(R)
      jumps = rf["0x6B2_counter_jumps(step:count)"]
      out["b"] = {"spec_mismatch_calls": R["mismatch"], "first_mismatch": R["first_mismatch"], "stray": R["stray"][:3],
                  "0x6B2_counter_jumps": jumps, "calls_with_refusal": rf["calls_with_refusal"],
                  "ok": R["mismatch"] == 0 and not R["stray"] and not jumps}
  if not ({"c", "d", "cK", "dK"} & set(sub)):
    return out
  # alignment shared by (c) and (d): same call sequence, the spec-side re-runs reproduce the runs, side records aligned
  pre = {"repro_refuse": a86_reproduces(SXR, R), "repro_good": a86_reproduces(SXG, G)}
  okpre = pre["repro_refuse"]["ok"] and pre["repro_good"]["ok"] and SR is not None and SG is not None
  if okpre:
    cr, cg = R["calls"], G["calls"]
    pre["calls"] = (len(cr), len(cg))
    pre["same_call_ticks"] = len(cr) == len(cg) and all(a["tick"] == b["tick"] for a, b in zip(cr, cg))
    for nm, sd, cs in (("side_refuse", SR, cr), ("side_good", SG, cg)):
      rec = sd["rec"]
      pre[nm + "_aligned"] = len(rec) == len(cs) and all(rec[i]["inputs"] == cs[i]["inputs"] for i in range(len(cs)))
    okpre = pre["same_call_ticks"] and pre["side_refuse_aligned"] and pre["side_good_aligned"]
  pre["ok"] = okpre
  out["alignment"] = pre
  if not okpre:
    for k in ("c", "d", "cK", "dK"):
      if k in sub:
        out[k] = {"ok": False, "why": "alignment failed (see alignment)"}
    return out
  rr, rg, sizes = SR["rec"], SG["rec"], SR["sizes"]
  nc = len(cr)
  if {"cK", "dK"} & set(sub):   # amendment A86K2 (build-12 profile): proof/a86k2.py
    import a86k2 as A2
    ev = sys.modules[__name__]
    if "cK" in sub:
      out["cK"] = A2.part_ck(ev, R, G, SR, SG, cls)
    if "dK" in sub:
      out["dK"] = A2.part_dk(ev, R, G, SR, SG, cls)
  readdiff = {i: {a: (cr[i]["inputs"][a], cg[i]["inputs"].get(a)) for a in cr[i]["inputs"]
                  if cr[i]["inputs"][a] != cg[i]["inputs"].get(a)} for i in range(nc)}
  readdiff = {i: w for i, w in readdiff.items() if w}
  if "c" in sub:
    n = min(len(R["log"]), len(G["log"]))
    rows = [k for k in range(n) if R["log"][k][5] != G["log"][k][5]]
    tick2i = {c["tick"]: i for i, c in enumerate(cr)}
    items, untraced = {}, []
    for k in rows:
      i = tick2i.get(k)
      if i is None:
        untraced.append({"row": k, "t": round(R["log"][k][0], 4), "why": "0x5038 differs on a tick with no cave call",
                         "5038(refuse,good)": (R["log"][k][5], G["log"][k][5])})
      else:
        items.setdefault(i, set()).add("0x5038")
    for i in range(nc):
      if cr[i]["slot"] != cg[i]["slot"]:
        items.setdefault(i, set()).add("slot")
    cal_blob = R["cal_blob_end"]
    traced = []
    for i in sorted(items):
      k = cr[i]["tick"]
      inR, inG = cr[i]["inputs"], cg[i]["inputs"]
      sR, sG = cr[i]["slot"], cg[i]["slot"]
      x = {"RR": a86_spec_slot(cls, cal_blob, rr[i]["pre"], inR, sizes),
           "GR": a86_spec_slot(cls, cal_blob, rg[i]["pre"], inR, sizes),
           "RG": a86_spec_slot(cls, cal_blob, rr[i]["pre"], inG, sizes),
           "GG": a86_spec_slot(cls, cal_blob, rg[i]["pre"], inG, sizes)}
      ok_ = bool(readdiff.get(i)) and x["RR"] == sR and x["GR"] == sR and x["RG"] == sG and x["GG"] == sG
      traced.append({"call": i, "tick": k, "t": round(cr[i]["t"], 6), "differs": sorted(items[i]),
                     "words(refuse read, good read)": {hex(a): v for a, v in sorted(readdiff.get(i, {}).items())},
                     "slot(refuse,good)": (sR, sG),
                     "5038(refuse,good)": (R["log"][k][5], G["log"][k][5]) if k < n else None,
                     "5038_difference": (R["log"][k][5] - G["log"][k][5]) if k < n else None,
                     "cross_feed(pre-state,inputs)->slot": {"refuse,refuse": x["RR"], "good,refuse": x["GR"],
                                                            "refuse,good": x["RG"], "good,good": x["GG"]},
                     "ok": ok_,
                     **({} if ok_ else {"why": "no differing cave-read input" if not readdiff.get(i)
                                        else "spec cross-feed does not give each run's slot"})})
    out["c"] = {"rule": "every tick where 0x5038 or the slot differs is a call with a differing cave-read input, and "
                        "the spec from either run's pre-state gives each run's slot from that run's reads",
                "rows_5038_differ": len(rows), "calls_slot_differ": sum(1 for i in items if "slot" in items[i]),
                "untraced_rows": untraced, "items": traced,
                "ok": not untraced and all(t["ok"] for t in traced)}
  if "d" in sub:
    bad, unobs = [], []
    for j in range(nc):
      pd = a86_ctrl_diff(rr[j]["pre"], rg[j]["pre"])
      if pd and (j - 1) not in readdiff:
        bad.append({"call": j, "tick": cr[j]["tick"], "where": "entry (state left by the previous call)", "fields": pd})
      qd = a86_ctrl_diff(rr[j]["post"], rg[j]["post"])
      if qd and j not in readdiff:
        bad.append({"call": j, "tick": cr[j]["tick"], "where": "after fw_tick", "fields": qd})
    for i in readdiff:
      if i + 2 >= nc:
        unobs.append({"call": i, "tick": cr[i]["tick"], "why": "run ends before the entry of call i+2"})
    diffw = {}
    for w in readdiff.values():
      for a in w:
        diffw[hex(a)] = diffw.get(hex(a), 0) + 1
    out["d"] = {"rule": "after a differing read at call i the control part (state block minus " + ", ".join(A86_TX_FIELDS)
                        + ") may differ only after call i; it is equal again at the entry of call i+2 unless call i+1 "
                          "also read a differing input",
                "calls": nc, "calls_with_differing_read": len(readdiff), "differing_words(word:calls)": diffw,
                "entry_ctrl_differs_calls": sum(1 for j in range(nc) if a86_ctrl_diff(rr[j]["pre"], rg[j]["pre"])),
                "not_reconverged": bad[:20], "not_reconverged_n": len(bad), "not_observable": unobs,
                "ok": not bad and not unobs}
  return out


def a86_judge(res):
  parts = a86_parts()
  for k in parts:
    if k not in res:
      return False
  return all(res[k]["ok"] for k in parts)


def a86_listing(res):
  """(e) the differing ticks, the words read differently there and the size of each 0x5038 difference."""
  c = res.get("c") or {}
  if "cK" in res:   # A86K2: the cK items carry the same facts
    ck = res["cK"]
    return [{"tick": t["tick"], "call": t["call"], "differs": t["differs"], "slot(refuse,good)": t["slot(refuse,good)"],
             "5038(refuse,good)": t["5038(refuse,good)"], "5038_difference": t["5038_difference"],
             "differing_reads_in_window(calls)": t["differing_reads_in_window(calls)"]}
            for t in ck.get("items", [])] + ck.get("untraced_rows", [])
  return [{"tick": t["tick"], "t": t["t"], "differs": t["differs"], "words": t["words(refuse read, good read)"],
           "slot(refuse,good)": t["slot(refuse,good)"], "5038(refuse,good)": t["5038(refuse,good)"],
           "5038_difference": t["5038_difference"]} for t in c.get("items", [])] + c.get("untraced_rows", [])


def a86_load(X, drv, neg86=False):
  """The A86 runs of one drive (suite.py: free pair and sx runs in p3/<drv>, side records in a86side/<drv>), or with
  neg86 the negative-control runs in neg86/runs (another image, so never in p3/)."""
  def pk(p):
    return pickle.load(open(p, "rb")) if os.path.exists(p) else None
  nrun = os.path.join(S.neg86_paths(X.D)[2], "runs")
  L = {}
  for k, nm in (("RF", "m1_refuse_free"), ("GF", "m1_good_free"), ("SXR", "sx_m1_refuse"), ("SXG", "sx_m1_good")):
    L[k] = pk(os.path.join(nrun, f"neg86_{nm}.pkl")) if neg86 else X.load(drv, nm)
  for k, nm in (("SR", "sx_m1_refuse"), ("SG", "sx_m1_good")):
    L[k] = pk(os.path.join(nrun, f"neg86_{nm}.side.pkl")) if neg86 else pk(S.a86_side(X.D, drv, nm))
  if neg86:
    L["T"] = pk(os.path.join(nrun, "neg86_truespec_m1_refuse.pkl"))
  return L


def a86_synthetic(R, G, L, cls):
  """Negative controls made from this image's own run files (279), one per sub-rule: each changes one thing a real
  refusal fault would change and must make that sub-rule fail. The emulated control (neg86) is separate."""
  out = {}
  cr = R["calls"]
  ck, dk = ("cK", "dK") if S.R261 else ("c", "d")
  back = 3 if not S.R261 else 12 + 3   # A86K2: the changed call lies outside every K-call window of a differing read
  ins = [i for i in range(len(cr)) if cr[i]["inputs"] == G["calls"][i]["inputs"]]
  far = [i for i in ins if all(cr[j]["inputs"] == G["calls"][j]["inputs"] for j in range(max(0, i - back), min(len(cr), i + 4)))
         and cr[i]["slot"] != 0 and i + 5 < len(cr)]
  if not far:
    return {"none": {"result": "not constructible (no steering call with equal reads)"}}
  i0 = far[len(far) // 2]
  k0 = cr[i0]["tick"]

  def with_row(run, k, d5038):
    r2 = dict(run)
    r2["log"] = list(run["log"])
    row = list(r2["log"][k])
    row[5] += d5038
    r2["log"][k] = tuple(row)
    return r2
  # (a): the free-cave refuse run with one 0x5038 row one count off
  RF2 = with_row(L["RF"], k0, 1) if L["RF"] else None
  ra = refuse_a86(R, G, RF2, L["GF"], None, None, None, None, cls, sub=("a",))
  out["A86_a_free_cave_row_changed"] = {"change": f"free-cave refuse 0x5038 +1 at row {k0}", "a": ra["a"]["ok"],
                                        "result": result(ra["a"]["ok"])}
  # (b): one spec mismatch in the timed refuse run
  rb = refuse_a86({**R, "mismatch": 1}, G, None, None, None, None, None, None, cls, sub=("b",))
  out["A86_b_one_mismatch"] = {"change": "timed refuse run mismatch count 1", "result": result(rb["b"]["ok"])}
  # (c1): 0x5038 one count off on a call tick whose reads are equal (the literal rule's case: untraced difference)
  R2 = with_row(R, k0, 1)
  rc = refuse_a86(R2, G, None, None, R2, L["SXG"], L["SR"], L["SG"], cls, sub=(ck,))
  out["A86_c_untraced_5038"] = {"change": f"timed refuse 0x5038 +1 at call tick {k0} (equal reads)", "part": ck,
                                "why": [t.get("why") for t in rc.get(ck, {}).get("items", []) if not t["ok"]][:2]
                                or rc.get(ck, {}).get("why"), "result": result(rc[ck]["ok"])}
  # (c2): a read differs and the slot differs, but the spec does not give that slot from those reads
  R3 = dict(R)
  R3["calls"] = list(cr)
  c_ = dict(cr[i0])
  c_["inputs"] = dict(c_["inputs"])
  c_["inputs"][C.M_REL] = (c_["inputs"][C.M_REL] + 2) & 0xFFFF
  c_["slot"] = c_["slot"] + 3
  R3["calls"][i0] = c_
  SR3 = dict(L["SR"])
  SR3["rec"] = list(L["SR"]["rec"])
  s_ = dict(SR3["rec"][i0])
  s_["inputs"] = c_["inputs"]
  SR3["rec"][i0] = s_
  rc2 = refuse_a86(R3, G, None, None, R3, L["SXG"], SR3, L["SG"], cls, sub=(ck,))
  out["A86_c_slot_not_from_reads"] = {"change": f"call {i0}: M_REL read +2 and slot +3 (spec cannot give it)", "part": ck,
                                      "items": [{k_: t.get(k_) for k_ in ("call", "slot(refuse,good)", "ok")}
                                                for t in rc2.get(ck, {}).get("items", [])][:3],
                                      "result": result(rc2[ck]["ok"])}
  # (d): a control field (i_q16) of the refuse run's state that stays different for 4 calls, with equal reads
  SR4 = dict(L["SR"])
  SR4["rec"] = list(L["SR"]["rec"])
  off = C.STATE_FIELDS["i_q16"][0] + 3
  for j in range(i0, i0 + 4):
    s_ = dict(SR4["rec"][j])
    for key in ("pre", "post"):
      b_ = bytearray(s_[key])
      b_[off] ^= 0x01
      s_[key] = bytes(b_)
    SR4["rec"][j] = s_
  rd = refuse_a86(R, G, None, None, L["SXR"], L["SXG"], SR4, L["SG"], cls, sub=(dk,))
  out["A86_d_no_reconvergence"] = {"change": f"refuse-side state: i_q16 low bit flipped at entry and after fw_tick of calls "
                                             f"{i0}..{i0 + 3}", "part": dk, "not_reconverged_n": rd[dk].get("not_reconverged_n"),
                                   "parts_failing": rd[dk].get("parts_failing"), "result": result(rd[dk]["ok"])}
  if S.R261:   # amendment A86K2: its own negative controls on the same files (proof/a86k2.py controls)
    import a86k2 as A2
    ev = sys.modules[__name__]
    for k_, v_ in A2.controls(ev, R, G, L["SR"], L["SG"], cls).items():
      if k_.startswith("positive"):
        out_info = out.setdefault("_info", {})
        out_info[k_] = v_
      else:
        out[k_] = v_
    out.pop("_info", None)
  return out


def a86_neg86(X):
  """The emulated negative control (proof/neg86.py): the mutant cave/spec pair whose hand-back steps ref_m16. The
  amended rule and its parts a, c, d must fail on the pair; part b must fail on the mutant cave against the true spec."""
  sys.path.insert(0, HERE)
  import neg86 as N86
  cls = N86.spec_class(S.NEG86, AR)
  L = a86_load(X, "279", neg86=True)
  R, G, T = L["SXR"], L["SXG"], L["T"]
  if R is None or G is None or T is None or L["RF"] is None or L["GF"] is None:
    miss = "not run (a neg86 run is missing)"
    return {k: {"result": miss} for k in ("A86_neg86_pair_a", "A86_neg86_pair_c", "A86_neg86_pair_d",
                                         "A86_neg86_pair_rule", "A86_neg86_truespec_b")}, {}
  pair = refuse_a86(R, G, L["RF"], L["GF"], R, G, L["SR"], L["SG"], cls)
  tb = refuse_a86(T, G, None, None, None, None, None, None, AR.AngleRef, sub=("b",))
  ck, dk = ("cK", "dK") if S.R261 else ("c", "d")
  n = min(len(R["log"]), len(G["log"]))
  lit = sum(1 for k in range(n) if R["log"][k][5] != G["log"][k][5])
  info = {"image": os.path.basename(neg86_img(X)), "image_sha256": R.get("img_sha256"),
          "calls_with_0x6B2_refused": sum(1 for c in R["calls"] if 2 in (c.get("refused_injected") or ())),
          "pair_spec_mismatch(refuse,good)": (R["mismatch"], G["mismatch"]), "pair_b(info)": pair["b"],
          "literal_rule_5038_rows_differ": lit, "literal_rule_result": result(lit == 0),
          "a": {k_: v for k_, v in pair["a"].items() if k_ != "first(t,refuse,good)"},
          "c_items_failing": sum(1 for t in pair[ck].get("items", []) if not t["ok"]),
          "c_first_items": pair[ck].get("items", [])[:3], "d": {k_: v for k_, v in pair[dk].items() if k_ != "not_reconverged"},
          "d_first": pair[dk].get("not_reconverged", pair[dk].get("dK2_horizon", {}).get("first", []))[:3],
          "truespec_b": tb["b"]}
  nc = {"A86_neg86_pair_a": {"result": result(pair["a"]["ok"])},
        "A86_neg86_pair_c": {"part": ck, "result": result(pair[ck]["ok"])},
        "A86_neg86_pair_d": {"part": dk, "result": result(pair[dk]["ok"])},
        "A86_neg86_pair_rule": {"result": result(a86_judge(pair))},
        "A86_neg86_truespec_b": {"result": result(tb["b"]["ok"])}}
  return nc, info


def neg86_img(X):
  return S.neg86_paths(X.D)[0]


def p86(X):
  out = {"scenarios": {}, "not_proven": {}}
  ok = True
  syn_in = None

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
      # criteria A86 (2026-12-08): the literal rule "0x5038 equal to m1_good on every tick" is kept as history and
      # reported, but the scenario is judged by the amended rule (a)-(e)
      n = min(len(r["log"]), len(g["log"]))
      dif = [i for i in range(n) if r["log"][i][5] != g["log"][i][5]]
      L = a86_load(X, drv)
      a86 = refuse_a86(r, g, L["RF"], L["GF"], L["SXR"], L["SXG"], L["SR"], L["SG"], AR.AngleRef)
      ok86 = a86_judge(a86)
      put(f"{drv}/refuse", r, {"reference": "m1_good of this image",
                                "literal_rule_2.3(history)": {"ticks_5038_differ": len(dif), "result": result(not dif),
                                                              "first_differences(t,refuse,good)": [
                                                                  (round(r["log"][i][0], 4), r["log"][i][5], g["log"][i][5])
                                                                  for i in dif[:6]]},
                                "A86": {k_: a86[k_] for k_ in ("a", "b", "c", "d", "cK", "dK", "alignment") if k_ in a86},
                                "A86_e_differing_ticks": a86_listing(a86),
                                "A86_parts": {k_: a86[k_]["ok"] for k_ in a86_parts() if k_ in a86},
                                "A86_rule": "A86K2 (a, b, cK, dK, e)" if S.R261 else "A86 (a)-(e)",
                                "refusals": A21.refuse(r), "specific_ok": ok86})
      if drv == "279":
        syn_in = (r, g, L)
    for v in ("speed_status", "speed_silence_long"):   # criteria L9: the renamed variant (harness 2.4)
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
      if v == "speed_silence_long" and not r11:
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
  out["negative_control"] = {}
  if g:
    nc = inert_rule(g, t_bad("279"), X.cald, "bad_checksum")
    out["negative_control"]["inert"] = {"input": "279 m1_good through the inert rule (bad_checksum bound)", **nc,
                                        "result": result(nc["ok"])}
  # criteria A86: negative controls of the amended refuse rule (each must fail)
  if syn_in is not None:
    r, g, L = syn_in
    if all(L[k] is not None for k in ("RF", "GF", "SXR", "SXG", "SR", "SG")):
      out["negative_control"].update(a86_synthetic(r, g, L, AR.AngleRef))
    else:
      out["negative_control"]["A86_synthetic"] = {"result": "not run (an A86 run of 279 is missing)"}
  else:
    out["negative_control"]["A86_synthetic"] = {"result": "not run (279 refuse/good missing)"}
  nc86, info86 = a86_neg86(X)
  out["negative_control"].update(nc86)
  out["A86_neg86_control"] = info86
  out["listed_differences"] = {k: v["motor"] for k, v in out["scenarios"].items()
                               if v.get("motor") and (v["motor"].get("excess_ticks") or
                                                      (isinstance(v["motor"].get("later_to_fall_ms"), (int, float))
                                                       and v["motor"]["later_to_fall_ms"] > 0))}
  out["result"] = result(ok)
  return out


# ---- 8.7 / 8.8 -------------------------------------------------------------------------------------------------------
CL87 = os.path.join(S.EA, "verify", "closedloop87_32" if S.R32 else "closedloop87_31" if S.R31 else "closedloop87_30" if S.R30 else "closedloop87_29" if S.R29 else "closedloop87_28" if S.R28 else "closedloop87_264" if S.R261 else "closedloop87")   # 2.6.4: restatement T2; 2.8: criteria_28.md U1


def p87(X):
  """criteria.md "8.7 closed loop, 2.5.3" (WP N): the emulated cave of this image in rev4's Loop2 on family_v3. The runs
  are verify/closedloop87/run87.py's (out/<image sha256>/, read by path); verify/closedloop87/eval87.py applies C1-C5
  and the negative controls N1-N6 and is run here so the verdict always reflects the files present. Result = C1-C5;
  each negative control's "result" is its criterion on the control run ("fail" is the required outcome).
  2.6.1 profile (closedloop87_261): amendment N6W (2026-12-08) judges N6W in place of N6; N6 is copied here as
  N6_as_written_information_only and is not a negative control of this proof. The build 11 harness is unchanged."""
  d = os.path.join(CL87, "out", X.ih)
  if not os.path.isdir(d):
    return {"result": "not proven", "why": f"no 8.7 closed-loop runs for this image ({d} missing)",
            "see": os.path.join(CL87, "run87.py")}
  os.makedirs(os.path.join(X.D, "logs"), exist_ok=True)
  lg = os.path.join(X.D, "logs", "eval87.log")
  with open(lg, "w") as f:
    rc87, to87 = S.RT.run([sys.executable, os.path.join(CL87, "eval87.py"), X.cal], T_EVAL, cwd=CL87, env=S.env(), stdout=f,
                          stderr=subprocess.STDOUT)
  ej = os.path.join(d, "eval87.json")
  if rc87 != 0 or not os.path.exists(ej):
    return {"result": "fail (evaluator error)" + (": FAILED(timeout)" if to87 else ""), "log": lg, "returncode": rc87}
  r = json.load(open(ej))
  if r.get("image_sha256") != X.ih:
    return {"result": "fail (eval87.json is for another image)", "eval87": ej}
  out = {k: r[k] for k in ("C1", "C2", "C3", "C4", "C5", "runs", "missing", "scope", "N3_as_written",
                           "posthoc_K6_information_only", "N6_as_written_information_only",
                           "N5_as_written_information_only", "adopted_proposals") if k in r}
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
  p = run_cp([sys.executable, "-m", "pytest", "-n", "4" if S.R28 else "10", "-q", "-p", "no:cacheprovider",
              os.path.join(S.BUILDER, "test_build_m1.py")], env=e, cwd=S.BUILDER)
  open(tl, "w").write(p.stdout + p.stderr)
  out["builder_tests"] = {"exit": p.returncode, "last": (p.stdout.strip().splitlines() or [""])[-1:], "ok": p.returncode == 0}
  os.makedirs(os.path.join(S.BUILDER, "out", "tmp"), exist_ok=True)
  with tempfile.TemporaryDirectory(dir=os.path.join(S.BUILDER, "out", "tmp")) as td:
    o2 = os.path.join(td, "b")
    S.build(X.cal, o2, cwd=td)
    a = os.path.join(S.OUT, f"build_{X.cal}")
    dr = run_cp(["diff", "-r", a, o2], 600)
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
    p = run_cp([sys.executable, "-I", "-B", os.path.join(S.BUILDER, "build_m1.py"), "--cave-dir", S.CAVE_IN,
                "--cave-sha256", S.CAVE_SHA, "--wp6-review", S.WP6_REVIEW, "--cal", X.cal, "--for-car",
                "--out", os.path.join(td, "car"), "--spec", S.SPEC], env=S.env())
    ref = [ln for ln in (p.stdout + p.stderr).splitlines() if "REFUSED" in ln or "refused" in ln]
    gate = run_cp([sys.executable, "-I", "-B", "-c",
                           "import sys; sys.path.insert(0, sys.argv[1]); import build_m1 as B\n"
                           "b = B.run(['--cave-dir', sys.argv[2], '--cal', sys.argv[3], '--test', '--out', sys.argv[4], "
                           "'--spec', sys.argv[5], '--wp6-review', sys.argv[6]], log=lambda *a, **k: None)\n"
                           "try:\n  b.car_gate(b.image_sha)\nexcept B.BuildError as e:\n  print('GATE REFUSED:', e)\n",
                           S.BUILDER, S.CAVE_IN, X.cal, os.path.join(td, "t"), S.SPEC, S.WP6_REVIEW], env=S.env())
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


# ---- criteria L3 (lead, 2.5.3, after results): seed-window displacement of the stock 0x4B734 chain -----------------
SEED_DISP = 16                     # seed_entry pushes pr, mach, macl, r11 before calling 0x4B734
CAVE_PC = (0x4BB00, 0x50000)


def _store_bytes(rows):
  """watch rows (label, in_seed, pc, addr, size, value) -> per byte (label, in_seed, pc, byte value), in order."""
  for lab, ins, pc, ad, sz, v in rows:
    for k in range(int(sz)):
      yield int(lab), int(ins), int(pc), int(ad) + k, (int(v) >> (8 * (int(sz) - 1 - k))) & 0xFF


def _l3_core(st, te, rows, lo_w):
  bytes_it = iter(_store_bytes(rows))
  pend = next(bytes_it, None)
  last, disp = {}, set()
  sa, sb = st.get("ramhash_stk") or [], te.get("ramhash_stk") or []
  n = min(len(st["ramhash"]), len(te["ramhash"]))
  cnt = __import__("collections").Counter()
  unexpl, unexpl_addr, cls_addr, b_pcs = [], set(), {"a": set(), "b": set()}, set()
  for i in range(n):
    while pend is not None and pend[0] <= i:      # stores made before snapshot i (label = snapshots taken before)
      lab, ins, pc, a, v = pend
      last[a] = (pc, ins, v)
      if ins and not CAVE_PC[0] <= pc < CAVE_PC[1]:
        disp.add(a)                               # written by stock code inside a seed window: the displaced chain
      pend = next(bytes_it, None)
    ha, hb = st["ramhash"][i], te["ramhash"][i]
    if ha == hb:
      continue
    for ln in range(1024):
      if ha[4 * ln:4 * ln + 4] == hb[4 * ln:4 * ln + 4]:
        continue
      la_ = A25.RAM0 + 64 * ln
      if ln in A25.OWN_LINES:
        cnt["own_block_line_diffs"] += 1
        continue
      if not (A25.STK_LO <= la_ < A25.STK_HI and i < len(sa) and i < len(sb)):
        cnt["other_line_diffs"] += 1
        if len(unexpl) < 20:
          unexpl.append((i, hex(la_), "non-stack line"))
        continue
      for k in range(64):
        a = la_ + k
        o = a - A25.STK_LO
        if sa[i][o] == sb[i][o]:
          continue
        if lo_w <= a < ENTRY_SP:
          cnt["window_bytes"] += 1
          continue
        tv = sb[i][o]
        if a < lo_w and a + SEED_DISP < A25.STK_HI and tv == sa[i][o + SEED_DISP]:
          cnt["a_equals_stock_A+16"] += 1
          cls_addr["a"].add(a)
          continue
        lw = last.get(a)
        if a < lo_w and lw and not CAVE_PC[0] <= lw[0] < CAVE_PC[1] and lw[2] == tv and a in disp:
          cnt["b_later_stock_overwrite"] += 1
          cls_addr["b"].add(a)
          b_pcs.add(lw[0])
          continue
        cnt["unexplained"] += 1
        unexpl_addr.add(a)
        if len(unexpl) < 20:
          unexpl.append((i, round(te["log"][i][0], 4), hex(a),
                         "last store " + (f"pc {lw[0]:#x} in_seed {lw[1]}" if lw else "none")))
  return cnt, unexpl, unexpl_addr, cls_addr, b_pcs


def stack_l3(st, te, sw_run, sw_npz):
  """criteria L3: classification of every stack byte outside the R2 window that differs between the stock and the
  free-cave test run, per monitor tick. Accepted below the window only: (a) test[A] == stock[A+16] at the same tick;
  (b) the byte's last store before the snapshot has a stock PC and wrote exactly test[A], and the byte had been
  written by stock code inside a seed window (a later stock overwrite of a displaced-chain byte). Anything else,
  above entry SP included, is unexplained and fails; non-stack line differences fail as before."""
  import numpy as np
  d = A25.stack_d()
  lo_w = ENTRY_SP - d
  out = {"rule": "criteria L3", "window(lo,hi)": (hex(lo_w), hex(ENTRY_SP - 1)), "displacement": SEED_DISP}
  same = sw_run is not None and sw_run.get("ramhash") == te.get("ramhash") and \
    sw_run.get("ramhash_stk") == te.get("ramhash_stk") and sw_run.get("tx") == te.get("tx")
  out["watch_run_reproduces_proof_run (ramhash, stack bytes, tx)"] = same
  z = np.load(sw_npz) if sw_npz and os.path.exists(sw_npz) else None
  rows = z["rows"] if z is not None else np.zeros((0, 6), np.uint32)
  out["watch_store_rows_all"] = int(len(rows))
  ad_ = rows[:, 3].astype(np.int64)
  rows = rows[(ad_ < lo_w) & (ad_ + rows[:, 4] > A25.STK_LO)]   # only bytes below the window are classified via (b)
  rows = rows.tolist()
  out["watch_snapshots_vs_ramhash"] = (int(z["snapshots"][0]) if z is not None else None, len(te.get("ramhash") or []))
  out["watch_store_rows"] = int(len(rows))
  cnt, unexpl, ua, ca, b_pcs = _l3_core(st, te, rows, lo_w)
  out["counts(byte-ticks)"] = dict(cnt)
  out["addresses(a,b,unexplained)"] = (len(ca["a"]), len(ca["b"]), len(ua))
  out["unexplained_first"] = unexpl
  out["unexplained_addresses"] = [hex(a) for a in sorted(ua)][:40]
  out["b_store_pcs"] = sorted(hex(p) for p in b_pcs)[:20]
  tsp, ssp = te["sp_min"][0], st["sp_min"][0]
  out["sp_min(test,stock)"] = (hex(tsp), hex(ssp))
  ch = {"watch_run_reproduces_proof_run": same, "watch_rows_present": z is not None and
        out["watch_snapshots_vs_ramhash"][0] == out["watch_snapshots_vs_ramhash"][1],
        "no_unexplained_bytes": cnt["unexplained"] == 0 and cnt["other_line_diffs"] == 0,
        "sp_min_test>=sp_min_stock-16": tsp >= ssp - SEED_DISP, "sp_min_test>0xFFF8B138": tsp > 0xFFF8B138}
  sb = te.get("ramhash_stk") or []
  if sb and te.get("ramhash"):                    # negative control: the byte just below the window flipped
    adr = lo_w - 1
    ln = (adr - A25.RAM0) // 64
    k0 = 0
    hs, stk = bytearray(te["ramhash"][k0]), bytearray(sb[k0])
    hs[4 * ln] ^= 1
    if adr >= A25.STK_LO:   # 3.0: D = 376 puts the window's foot on STK_LO, so the byte below is in a non-stack line
      stk[adr - A25.STK_LO] ^= 1
    rh = list(te["ramhash"]); rh[k0] = bytes(hs)
    rs = list(sb); rs[k0] = bytes(stk)
    nc = _l3_core(st, dict(te, ramhash=rh, ramhash_stk=rs), rows, lo_w)[0]
    fails = nc["unexplained"] > 0 or nc["other_line_diffs"] > cnt["other_line_diffs"]   # criteria L3: the check fails
    out["negative_control_byte_below_window"] = {"addr": hex(adr), "tick": k0, "fails": fails,
                                                 "unexplained": nc["unexplained"], "other_line_diffs": nc["other_line_diffs"]}
    ch["negative_control_fails"] = fails
  out["checks"] = ch
  out["ok"] = all(ch.values())
  return out


def l10_gap(r, seeds, spec_seed):
  """criteria L10 (seed_gap_pre): no seed on any tick while frames are stale (age > SEED_FRESH_TICKS calls since the
  last 0x243 frame), and the first seed after the gap is on the spec's seed tick with 0 seed spec mismatch.
  Information: how many of the SEED_K_FRAMES frames counted for that seed predate the gap."""
  F_ = r["F"]
  ft = sorted(x[0] / F_ for x in r.get("frames243", []) if x[2] in ("m1", "can0"))
  ct = [c["t"] for c in r["seed"].get("calls", [])]
  import bisect
  t0 = r["scen"].get("stop0", 0)
  gaps = [(ft[i], ft[i + 1]) for i in range(len(ft) - 1) if ft[i] >= t0 and
          bisect.bisect_right(ct, ft[i + 1]) - bisect.bisect_right(ct, ft[i]) > C.SEED_FRESH_TICKS]
  gap = gaps[0] if gaps else None

  def age(t):
    k = bisect.bisect_right(ft, t) - 1
    if k < 0:
      return None
    return bisect.bisect_right(ct, t) - bisect.bisect_right(ct, ft[k])   # calls since the last frame, this one included
  ages = [(round(x[0], 4), x[1], age(x[0])) for x in seeds]
  stale_seeds = [a_ for a_ in ages if a_[2] is None or a_[2] > C.SEED_FRESH_TICKS]
  after = [x for x in seeds if gap and x[0] >= gap[1]]
  spec_after = [x for x in spec_seed if gap and x[0] >= gap[1]]
  first_ok = bool(after) and bool(spec_after) and after[0][1] == spec_after[0][1] and r["seed"].get("mismatch") == 0
  info = None
  if after:
    k = bisect.bisect_right(ft, after[0][0])
    counted = ft[max(0, k - C.SEED_K_FRAMES):k]
    info = {"counted_frames(t)": [round(x, 4) for x in counted],
            "predate_gap": sum(1 for x in counted if gap and x <= gap[0]), "K": C.SEED_K_FRAMES}
  return {"rule": "criteria L10", "gap(last frame before, first frame after)": tuple(round(x, 4) for x in gap) if gap else None,
          "gap_calls": (bisect.bisect_right(ct, gap[1]) - bisect.bisect_right(ct, gap[0])) if gap else None,
          "seeds(t,tick,frame_age_calls)": ages, "seeds_while_stale": stale_seeds,
          "first_seed_after_gap(test,spec)": ((round(after[0][0], 4), after[0][1]) if after else None,
                                              (round(spec_after[0][0], 4), spec_after[0][1]) if spec_after else None),
          "seed_spec_mismatch": r["seed"].get("mismatch"),
          "information: counted K frames predating the gap": info,
          "ok": bool(gap) and not stale_seeds and first_ok}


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
    if S.R28:   # analyze25 fixes N at 125 for these names; 2.8's r9b engages after seed_n = 50 (the image's own value)
      A25.N_OF[nm] = n_seed
    else:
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
    # criteria L3: the stack part of the identity is judged by the seed-window displacement rule; every other part
    # of analyze25's definition is kept as it is
    idf["L3"] = stack_l3(st, fr, X.load("279", "sw_test_torque_stop_free"),
                         os.path.join(X.P3, "279", "sw_test_torque_stop_free.npz"))
    rh = idf["ramhash"]
    other_ok = (not isinstance(rh, str)) and rh["counts"].get("other_line_diffs", 0) == 0 and rh["raw_stack_bytes_present"]
    idf["identical_analyze25_definition"] = idf["identical"]
    idf["identical"] = bool(idf["L3"]["ok"] and other_ok and idf["tx_equal_with_time"]
                            and idf["monitor"]["rows_differ"] == 0 and idf["fault_bitmap"]["ticks_differ"] == 0
                            and not idf["seed_writes_test"] and idf["end_ram_bytes_differ_outside_own_and_window"] == 0
                            and idf["entry_and_depth_ok"])
    idf.pop("FAILURE", None)
    if not idf["identical"]:
      idf["FAILURE"] = "free-cave run differs from the stock image (analyze25 definition, stack part by criteria L3)"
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
                            ("seed_torque_mix (positive, criteria L8)", "seed_torque_mix", "spec"),
                            ("seed_sparse (positive, criteria L8)", "seed_sparse", "spec"),
                            ("seed_torque_rx (no seed, criteria L8)", "seed_torque_rx", True),
                            ("seed_gap_pre (no seed while stale, first seed on the spec tick, criteria L10)", "seed_gap_pre", True)):
    r = get(nm)
    if not r:
      continue
    seeds = r["seed"].get("seeds", [])
    sp = {"seeds": seeds, "flips": r["seed"].get("flips", [])[:6], "inj": r["seed"].get("inj", [])[:6],
          "why_after_stand": dict(__import__("collections").Counter(
            c.get("why") for c in r["seed"].get("calls", []) if c["t"] >= r["scen"].get("stand0", 0)))}
    okk = (not seeds) if no_seed is True else True
    if no_seed is True and nm in ("seed_torque_rx", "seed_gap_pre"):   # criteria L8: the spec agrees (no seed)
      spec_seed = [(c["t"], c["tick"]) for c in r["seed"].get("calls", []) if c.get("why") == "seed"]
      trans, prev = [], None
      for c in r["seed"].get("calls", []):
        if c["t"] >= r["scen"].get("stop0", 0) and c.get("why") != prev:
          trans.append((round(c["t"], 4), c["tick"], c.get("why")))
          prev = c.get("why")
      sp.update({"spec_seed_calls": spec_seed, "seed_spec_mismatch": r["seed"].get("mismatch"),
                 "harness": {k_: (v_[-5:] if isinstance(v_, list) else v_) for k_, v_ in (r["scen"].get("loopx") or {}).items()},
                 "spec_why_transitions_from_stop0": trans[:12]})
      okk = okk and not spec_seed and r["seed"].get("mismatch") == 0
      if nm == "seed_gap_pre":   # criteria L10 restates L8 for this scenario (2.5.3 delays a seed across a gap)
        sp["L10"] = l10_gap(r, seeds, spec_seed)
        okk = sp["L10"]["ok"]
    if no_seed == "spec":   # criteria L8: positive, checked against the spec
      spec_seed = [(c["t"], c["tick"]) for c in r["seed"].get("calls", []) if c.get("why") == "seed"]
      sp.update({"spec_seed_calls": spec_seed, "seed_spec_mismatch": r["seed"].get("mismatch"),
                 "seed_ticks_equal_spec": [x[1] for x in seeds] == [x[1] for x in spec_seed]})
      okk = (len(seeds) == 1 and seeds[0][2] == want_seed and sp["seed_ticks_equal_spec"]
             and r["seed"].get("mismatch") == 0)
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


def stamp_identity(X):
  """The stamp's identity fields, each computed here from the proven inputs (never read from the builder's output):
  the cave bytes and ELF the suite ran (proof/out/<image>/cave, checked against the image's own cave bytes), the
  spec directory's consts.py / confirmed_cals.py and constants, and the image's own calibration block at CAL_ADDR with
  its CAL_ID re-derived (CRC-16/CCITT-FALSE over the block with cal_id and sum_fix zeroed) and checked against the
  stored one. Raises if any cross-check fails, so no stamp is written."""
  import struct
  img = open(os.path.join(X.D, "image.bin"), "rb").read()
  if S.sha(img) != X.ih:
    raise SystemExit("stamp: image.bin does not hash to the evaluated image")
  cave = open(os.path.join(X.D, "cave", "cave.bin"), "rb").read()
  elf = open(os.path.join(X.D, "cave", "cave.elf"), "rb").read()
  if img[C.CAVE_START:C.CAVE_START + len(cave)] != cave:
    raise SystemExit("stamp: the proven cave.bin is not the image's cave bytes")
  blk = img[C.CAL_ADDR:C.CAL_ADDR + C.CAL_LENGTH]
  off = C.CAL_OFFSETS["cal_id"][0]
  stored = struct.unpack_from(">i", blk, off)[0]
  b = bytearray(blk)
  struct.pack_into(">i", b, off, 0)
  struct.pack_into(">H", b, C.CAL_LENGTH - 2, 0)
  crc = 0xFFFF
  for x in bytes(b):
    crc ^= x << 8
    for _ in range(8):
      crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
  if stored != crc:
    raise SystemExit(f"stamp: stored CAL_ID {stored:#x} != recomputed {crc:#x}")
  if sum(struct.unpack_from(f">{len(blk) // 2}H", blk)) & 0xFFFF:
    raise SystemExit("stamp: calibration block u16 sum is not 0")
  return {"cave_bin_sha256": S.sha(cave), "cave_elf_sha256": S.sha(elf), "build_id": C.BUILD_ID,
          "cal_version": C.CAL_VERSION, "layout_version": C.LAYOUT_VERSION,
          "consts_sha256": sha_file(os.path.join(S.SPEC, "consts.py")),
          "confirmed_cals_sha256": sha_file(os.path.join(S.SPEC, "confirmed_cals.py")),
          "spec_dir": os.path.relpath(S.SPEC, S.EA) if S.SPEC.startswith(S.EA + os.sep) else S.SPEC,
          "cal_id": crc, "cal_block_sha256": S.sha(blk)}


# ---- main ------------------------------------------------------------------------------------------------------------
# ---- amendment X1: fast emulator cross-check ----------------------------------------------------------------------
def e1_used(X):
  """{job name: fast build id} for every planned job whose recorded output was made by the fast emulator"""
  return {j[0]: S.emu_of(j) for j in S.jobs(X.D, X.cal, X.meta) if S.emu_of(j) not in (None, "canonical")}


def pe1(X, used):
  """Every fast-made output must come from the one fast build that suite.py cross-checked on this image, and that
  cross-check (proof/xcheck.py, written by suite.py) must have found every compared file identical. Negative control:
  the comparator itself must report DIFFERENT for a copy of a cross-checked output with one byte changed."""
  import xcheck as XC
  out = {"fast_made_outputs": len(used), "fast_builds": sorted(set(used.values()))}
  ej, xj = os.path.join(X.D, "emulator.json"), os.path.join(X.D, "xcheck", "xcheck.json")
  if not (os.path.exists(ej) and os.path.exists(xj)):
    out["result"] = result(False)
    out["why"] = "fast-made outputs but no emulator.json / xcheck.json (cross-check not run)"
    return out
  er, xr = json.load(open(ej)), json.load(open(xj))
  out["emulator"] = {k: er.get(k) for k in ("build_id", "lib_sha256", "emulator_dir", "build_manifest",
                                            "emulator_sources_sha256", "harness_sources_sha256",
                                            "canonical_harness_sha256", "canonical_emulator_sources_sha256")}
  out["crosscheck"] = {"fraction": xr["fraction"], "ok": xr["ok"],
                       "jobs": {n: {"why": r["why"], "ok": r["ok"],
                                    "files": [f"{f['file']}: {f['result']}" for f in r["files"]]}
                                for n, r in xr["jobs"].items()}}
  checks = {"crosscheck_all_identical": bool(xr["ok"]),
            "crosscheck_build_is_recorded_build": xr["fast_build_id"] == er.get("build_id"),
            "one_fast_build": set(used.values()) == {er.get("build_id")},
            "fraction>=10%": xr["fraction"]["whole_firmware_selected"] >= xr["fraction"]["required"]}
  out["checks"] = checks
  # negative control: one byte of a cross-checked fast output changed must be reported DIFFERENT
  neg = {"result": "not run"}
  for n, r in sorted(xr["jobs"].items()):
    fd = os.path.join(X.D, "xcheck", n, "canon")
    cands = [os.path.join(dp, f) for dp, _, fs in os.walk(fd) for f in fs if f.endswith((".pkl", ".json", ".log"))]
    if cands:
      a = sorted(cands)[0]
      b = os.path.join(X.D, "xcheck", "_negative_control_" + os.path.basename(a))
      bs = bytearray(open(a, "rb").read())
      bs[len(bs) // 2] ^= 0x01
      open(b, "wb").write(bytes(bs))
      okn, rows = XC.compare([(os.path.basename(a), a, b)], [], [])
      neg = {"file": a, "byte_flipped_at": len(bs) // 2, "comparator": rows[0]["result"],
             "result": "fail" if not okn else "pass"}
      os.remove(b)
      break
  out["negative_control"] = neg
  out["result"] = result(all(checks.values()))
  return out


# ---- 8.10 (revision 2.8 only; proof/criteria_28.md, owner-approved 2026-12-11) ----------------------------------------
def p810_dir(X, d):
  """criteria_28.md 8.10 T1-T13 and accepted cases A1-A4, on the outputs of proof/run_s28.sh in d. Every threshold is
  the approved file's; each check names its source file. A missing output is a failure."""
  import re as re_
  out = {"criteria": S.CRITERIA28, "criteria_sha256": S.CRITERIA28_SHA, "dir": d, "checks": {}, "info": {}}
  ck, info = out["checks"], out["info"]

  def txt(n):
    p = os.path.join(d, n + ".txt")
    if not os.path.exists(p):
      ck[f"{n}: output present"] = False
      return None
    s = open(p).read()
    ck[f"{n}: study exit 0"] = s.rstrip().endswith("exit 0")
    return s

  def secs(v):
    return None if v in ("None", "never") else float(v)

  if not os.path.exists(os.path.join(d, "done")):
    ck["run_s28.sh finished (done)"] = False
  s = txt("s13_faults")
  if s is not None:
    rows = re_.findall(r"^(dead|wrong|stuck|gain)\s+(\d+) km/h step\s+([\d.]+) deg: TRACK_FAULT (\S+) s", s, re_.M)
    t1 = [(k, v, a, secs(t)) for k, v, a, t in rows if k != "gain"]
    ck["T1 dead/wrong/stuck caught <= 1.50 s (s13 faults)"] = bool(t1) and all(t is not None and t <= 1.50 for *_, t in t1)
    info["T1 rows"] = [f"{k} {v} km/h {a} deg: {t}" for k, v, a, t in t1]
    info["T1 gain rows (information)"] = [f"{k} {v} km/h {a} deg: {t}" for k, v, a, t in rows if k == "gain"]
  s = txt("s13_hand")
  hand_rows = []
  if s is not None:
    hand_rows += [(k, w, int(c), secs(t.replace(" s", ""))) for k, w, c, t in
                  re_.findall(r"^(dead|wrong|stuck)\s.*?deg\s+(none|hand|pinned)\s+(-?\d+) c away: TRACK_FAULT (never|[\d.]+ s)", s, re_.M)]
  s = txt("s23_pin")
  if s is not None:
    hand_rows += [(k, w, int(c), secs(t.rstrip("s"))) for k, w, c, t in
                  re_.findall(r"^(dead|wrong|stuck) \d+ [\d.]+ (none|hand|pinned) (-?\d+) (never|[\d.]+s)$", s, re_.M)]
  if hand_rows:
    light = [r for r in hand_rows if abs(r[2]) < 15]
    ck["T2 hand or pin below 15 counts caught <= 1.60 s (s13 hand, s23 pin)"] = bool(light) and all(
      r[3] is not None and r[3] <= 1.60 for r in light)
    info["T2 worst"] = max((r[3] for r in light if r[3] is not None), default=None)
    a23 = [r for r in hand_rows if r[1] in ("hand", "pinned") and r[2] >= 15]
    ck["A1-A3 hand or pin >= 15 counts away: never trips, as documented (s13 hand, s23 pin)"] = bool(a23) and all(
      r[3] is None for r in a23)
    info["hand <= -15 (the other way; information)"] = sorted({f"{w} {c}: {t}" for k, w, c, t in hand_rows if c <= -15})
  s = txt("s13_mid")
  if s is not None:
    mid = {k: [float(x) for x in re_.findall(r"[\d.]+", v)] for k, v in
           re_.findall(r"^mid-turn (dead|wrong|stuck)\s+\d+ km/h: TRACK_FAULT after the fault ([\d., ]+)\|", s, re_.M)}
    mm = {}
    for k, v in re_.findall(r"^mid-turn (dead|wrong|stuck)\s+\d+ km/h: TRACK_FAULT after the fault ([\d., ]+)\|", s, re_.M):
      mm.setdefault(k, []).extend(float(x) for x in re_.findall(r"[\d.]+", v))
    info["T3 max after the fault"] = {k: max(v) for k, v in mm.items()}
    # revision 3.1 (criteria_31.md 8.10): stuck at the limit <= 11.1 s (3.0 measured 10.02 s; the unwind hold of the
    # self-check, owner "Full hold" 2026-12-14, may add the D3 allowance of 1.10 s); 3.0 and older keep 10.5 s
    stuck_max = 11.1 if S.R31 else 10.5
    ck[f"T3 mid-turn wrong <= 1.30 s, dead <= 2.50 s, stuck at the limit <= {stuck_max} s (A4)"] = (
      set(mm) == {"dead", "wrong", "stuck"} and max(mm["wrong"]) <= 1.30 and max(mm["dead"]) <= 2.50
      and max(mm["stuck"]) <= stuck_max)
    del mid
  s = txt("s13_notrip")
  if s is not None:
    m = re_.search(r"tight turns: (\d+) cases, (\d+) TRACK_FAULT", s)
    ck["T4 504 tight turns, 0 TRACK_FAULT"] = bool(m) and int(m.group(1)) == 504 and int(m.group(2)) == 0
  s = txt("s14_replays")
  if s is not None:
    tf = [int(x) for x in re_.findall(r"r9b TF\s+(\d+)", s)]
    ck["T5 replays: TF 0 on every row"] = len(tf) >= 14 and not any(tf)
    info["T5 rows"] = len(tf)
  s = txt("s15_assist")
  if s is not None:
    tf = [int(x) for x in re_.findall(r"\bTF (\d+)", s)]
    ck["T6 ASSIST rows: TF 0 on every row (s15)"] = bool(tf) and not any(tf)
    info["T6 s15 rows"] = len(tf)
  s = txt("s21_handover")
  if s is not None:
    tf = [int(x) for x in re_.findall(r"\bTF (\d+)", s)]
    m = re_.search(r"stock max over all: (\d+)", s)
    ck["T6 hand-over turns: TF 0 on every row (s21)"] = bool(tf) and not any(tf)
    ck["T12 s21 stock max over all <= 350"] = bool(m) and int(m.group(1)) <= 350
    info["T12 s21 stock max"] = m and int(m.group(1))
  s = txt("s23_steady")
  if s is not None:
    m = re_.search(r"steady hands (\d+) trips (\d+)", s)
    ck["T7 driver hold: 272 steady hands, 0 trips"] = bool(m) and int(m.group(1)) == 272 and int(m.group(2)) == 0
  s = txt("s24_gate_accept")
  if s is not None:
    m = re_.search(r"gate 2\.25 deg: engages that end in the accept fault, all chains ([\d.]+) %; chains over 1 % (\d+), "
                   r"over 10 % (\d+), over 25 % (\d+) of (\d+); worst ([\d.]+) %", s)
    ck["T9 gate 2.25 deg: all chains <= 0.05 %, 0 chains over 1 %, worst <= 1.0 %"] = bool(m) and (
      float(m.group(1)) <= 0.05 and int(m.group(2)) == 0 and float(m.group(6)) <= 1.0)
    info["T9 accept"] = m and m.group(0)
  s = txt("s24_gate_band_fix")
  if s is not None:
    n10 = [int(x) for x in re_.findall(r"gate refuses > 10 % of quiet >= 30 km/h ticks: (\d+) chains", s)]
    ck["T9 gate refuses > 10 % of quiet ticks: 0 chains at every latch tolerance"] = bool(n10) and not any(n10)
  s = txt("s22_drift_spread")
  if s is not None:
    ev = [(float(t), [int(x) for x in re_.findall(r"(?:reset|leaky) (\d+)", rest)])
          for t, rest in re_.findall(r"^\s*thr ([\d.]+): (.*)$", s, re_.M)]
    hi = [n for t, ns in ev if t >= 2.5 for n in ns]
    w = [float(x) for x in re_.findall(r"worst 250: ([\d.]+) deg", s)]
    ck["T11 drift: 0 events at thresholds >= 2.5 deg (M 125/250/500)"] = bool(hi) and not any(hi)
    ck["T11 drift: worst 250-tick sustained <= 2.5 deg"] = bool(w) and max(w) <= 2.5
    info["T11 worst sustained"] = max(w) if w else None
  s = txt("s17_q4")
  if s is not None:
    m = re_.search(r"worst stock count (\d+)", s)
    ck["T12 s17 worst stock count <= 350"] = bool(m) and int(m.group(1)) <= 350
    info["T12 s17 worst stock count"] = m and int(m.group(1))
  s = txt("trips_state_fault")
  if s is not None:
    st = [int(x) for x in re_.findall(r"steering ticks after (\d+)", s)]
    ck["T10 trip hold survives a STATE_FAULT: 0 steering ticks after both upsets"] = len(st) == 2 and not any(st)
  p = os.path.join(d, "spec_tests.txt")
  if os.path.exists(p):
    s = open(p).read()
    m = re_.search(r"(\d+) passed", s)
    ck["T8/T10/T13 spec30 tests pass in full (incl. gate edge, kept trip count)"] = (
      s.rstrip().endswith("exit 0") and bool(m) and " failed" not in s and " error" not in s)
    info["spec tests"] = (re_.findall(r"^=+ (.*) =+$", s, re_.M) or [""])[-1]
  else:
    ck["spec_tests: output present"] = False
  # T8, T12, T13 constants and the image's calibration
  cal = X.cald
  ck["T8 GATE_TOL16 = 36 and latch_tol16 < GATE_TOL16 < latch_tol16 + DR_ADD16"] = (
    C.GATE_TOL16 == 36 and cal["latch_tol16"] < C.GATE_TOL16 < cal["latch_tol16"] + C.DR_ADD16)
  if S.R29:   # criteria_29 T14: the tester-drive closed-loop replays
    s = txt("s29_tester_replays")
    if s is not None:
      rows = re_.findall(r"^(\S+)\s+(\S+)\s+g([\d.]+): TF (\d) tcmax\s+(\d+) latched\s+([\d.]+) s stk\s+(\d+)$", s, re_.M)
      ck["T14 tester replays: 37 rows, TF 0 on every row"] = len(rows) == 37 and all(r[3] == "0" for r in rows)
      ck["T14 tester replays: stock count <= 350 on every row"] = bool(rows) and max(int(r[6]) for r in rows) <= 350
      lat = {(r[0], r[1], r[2]): float(r[5]) for r in rows}
      ck["T14 agreeing driver: yA328 and yI28 never latched, yA292 latched <= 0.5 s (gain 1.0, both plants)"] = all(
        lat.get((w, p, "1.00"), 99) <= lim for w, lim in (("yA328", 0.0), ("yI28", 0.0), ("yA292", 0.5))
        for p in ("v41_nom", "fit16a"))
      info["T14 stock max"] = max((int(r[6]) for r in rows), default=None)
      info["T14 latched s"] = {f"{k[0]} {k[1]} g{k[2]}": v for k, v in lat.items() if v > 0}
  if S.R30:   # criteria_30 T15-T17
    s = txt("t15_closedloop")
    if s is not None:
      rows = re_.findall(r"^T15 (\S+) (\S+) err29 (\S+) err30 (\S+) use29 (\S+) use30 (\S+) lag29 (\S+) lag30 (\S+) "
                         r"lat29 (\d) lat30 (\d) newfaults (\S+)$", s, re_.M)
      fl = lambda x: float(x)
      crawl = [r for r in rows if r[1].startswith("crawl")]
      hw = [r for r in rows if r[1].startswith("hw")]
      ck["T15 closed loop: 25 plants x 5 scenarios"] = len(rows) == 125 and len({r[0] for r in rows}) == 25
      ck["T15 crawl_backoff limit use p50 >= 0.99 on every plant"] = bool(rows) and all(
        fl(r[5]) >= 0.99 for r in rows if r[1] == "crawl_backoff")
      ck["T15 crawl err_rms <= law 29 + 0.05 deg"] = bool(crawl) and all(fl(r[3]) <= fl(r[2]) + 0.05 for r in crawl)
      ck["T15 highway err_rms within 0.01 deg of law 29"] = bool(hw) and all(abs(fl(r[3]) - fl(r[2])) <= 0.01 for r in hw)
      ck["T15 wheel starts back <= law 29 + 0.15 s"] = bool(rows) and all(
        fl(r[7]) <= fl(r[6]) + 0.15 for r in rows if r[6] != "nan" and r[7] != "nan") and all(
        (r[6] == "nan") == (r[7] == "nan") for r in rows)
      ck["T15 no fault and no latch law 29 does not have"] = bool(rows) and all(
        r[10] == "-" and not (r[9] == "1" and r[8] == "0") for r in rows)
      info["T15 worst crawl err delta"] = max((fl(r[3]) - fl(r[2]) for r in crawl), default=None)
    s = txt("t16_replays")
    if s is not None:
      rows = re_.findall(r"^T16 (\S+) ticks (\d+) steer29 (\d+) steer30 (\d+) lost (\d+) newreason (\d+) "
                         r"s_above40 (\d+) s_driver (\d+) s_on (\d+) logmiss29 (\d+) logmiss30 (\d+)$", s, re_.M)
      ck["T16 tester drives: 7 drives"] = len(rows) == 7
      ck["T16 law 30 steers on every tick law 29 steers, no new REASON"] = bool(rows) and all(
        r[4] == "0" and r[5] == "0" for r in rows)
      ck["T16 S = 0 above 40 km/h and above t_freeze"] = bool(rows) and all(r[6] == "0" and r[7] == "0" for r in rows)
      info["T16 S on ticks"] = {r[0]: int(r[8]) for r in rows}
      info["T16 open-loop log agreement (ticks the log steered, replay not; law 29 / 30)"] = {
        r[0]: (int(r[9]), int(r[10])) for r in rows}
    p_ = os.path.join(d, "spec_tests.txt")
    s = open(p_).read() if os.path.exists(p_) else ""
    ck["T17 latch: test_rev30_latch in the spec tests (61 offsets), suite passing"] = (
      "test_rev30_latch" in open(os.path.join(S.SPEC, "tests", "test_rev27.py")).read()
      and s.rstrip().endswith("exit 0"))
  ho = C.hand_over_ticks(cal.__getitem__)
  ck["T12 law_stock_n + release ramp <= HAND_OVER_TICKS 350"] = C.HAND_OVER_TICKS == 350 and ho <= 350
  info["T12 hand_over ticks"] = ho
  ck["T13 h_lo in 24..36 counts (614..922) and TC_HOLD_T = 384, TC_TRIPS_MAX = 2"] = (
    614 <= cal["h_lo"] <= 922 and C.TC_HOLD_T == 384 and C.TC_TRIPS_MAX == 2)
  out["result"] = result(all(v is True for v in ck.values()))
  return out


def p810(X):
  d = os.path.join(X.D, "s28")
  out = p810_dir(X, d)
  # negative control: the same checker on a copy of the outputs with one trip added to the tight turns, one replay row
  # and the steady-hand sweep; it must fail
  import shutil as sh_
  with tempfile.TemporaryDirectory() as td:
    nd = os.path.join(td, "s28")
    if os.path.isdir(d):
      sh_.copytree(d, nd)
      for n, a, b in (("s13_notrip", " 0 TRACK_FAULT", " 1 TRACK_FAULT"), ("s14_replays", "r9b TF   0", "r9b TF   1"),
                      ("s23_steady", "trips 0", "trips 1")):
        p = os.path.join(nd, n + ".txt")
        if os.path.exists(p):
          open(p, "w").write(open(p).read().replace(a, b, 1))
    neg = p810_dir(X, nd)
  out["negative_control"] = {"edit": "one trip added to s13_notrip, s14_replays and s23_steady",
                             "failed_checks": [k for k, v in neg["checks"].items() if v is not True],
                             "result": neg["result"]}
  return out


# ---- revision 3.1 (criteria_31.md): 8.11 the dropout tests, 8.12 the static feed-forward bound -----------------
D_LINE = {
  "d1": r"^D1 (PASS|FAIL): (\d+) replay faults over (\d+) drives$",
  "d2": r"^D2 (PASS|FAIL): (\d+) of (\d+) judged runs fail \((\d+) faults, (\d+) slow recoveries\)$",
  "d3": r"^D3 (PASS|FAIL): (\d+) reference catches checked, (\d+) fail(?:, later within the allowance: (\d+) \(the latest by ([\d.]+) s\))?$",
  "d4": r"^D4 (PASS|FAIL): (\d+) runs, (\d+) with a fault, (\d+) over the margin",
}


# criteria_31.md 8.11 D1: the 15 logged angle drives (owner 2026-12-15: "Use all of the angle logs we have available").
# Named, so a missing data file fails the proof instead of leaving a shorter run that passes.
D1_DRIVES = ("00000103", "0000011c", "0000011d", "00000187", "0000018b", "0000018d", "0000018e",      # tester, data30
             "00000184", "0000018f", "f0ff_030", "r16a",                                              # tester and drive 3
             "000001ce", "000001d0", "000001d1", "000001d3")                                          # owner


def p811_dir(X, d):
  """criteria_31.md 8.11: the dropout tests D1-D4 (v51_2026-12-14/dropout/criteria_dropout.md, with its amendments
  of 2026-12-14 and 2026-12-15) on the outputs of proof/run_dropout.sh in d. Each test's own verdict line is read; the counts
  in it are checked against the criteria as well, so a PASS line with the wrong run set does not pass."""
  import re as re_
  out = {"criteria": S.CRITERIA28, "criteria_sha256": S.CRITERIA28_SHA, "dir": d, "checks": {}, "info": {}}
  ck, info = out["checks"], out["info"]
  m = {}
  for k, pat in D_LINE.items():
    p = os.path.join(d, k + ".txt")
    if not os.path.exists(p):
      ck[f"{k.upper()}: output present"] = False
      continue
    s = open(p).read()
    ck[f"{k.upper()}: test exit 0"] = s.rstrip().endswith("exit 0")
    ck[f"{k.upper()}: ran on this image's calibration and spec"] = (
      f"\ncalibration {X.cal}\n" in s and f" spec {S.SPEC} cal {X.cal}\n" in s
      and S.sha(open(os.path.join(S.SPEC, "angle_ref_mazda.py"), "rb").read()) in s
      and S.sha(open(os.path.join(S.SPEC, "consts.py"), "rb").read()) in s)
    mm = re_.findall(pat, s, re_.M)
    ck[f"{k.upper()}: one verdict line"] = len(mm) == 1
    if len(mm) == 1:
      m[k] = mm[0]
      info[k.upper()] = next(ln for ln in s.splitlines() if re_.match(pat, ln))
  if "d1" in m:
    s1 = open(os.path.join(d, "d1.txt")).read()
    seen = set(re_.findall(r"^D1 (\S+) [\d.]+ min: replay faults \d+ ", s1, re_.M))
    ck["D1 logged drives: PASS, 0 latched faults, 15 drives"] = m["d1"][0] == "PASS" and int(m["d1"][1]) == 0 and int(m["d1"][2]) == 15
    ck["D1 every one of the 15 named drives was replayed (no data file missing)"] = seen == set(D1_DRIVES)
    info["D1 drives missing"] = sorted(set(D1_DRIVES) - seen)
    info["D1 drives not in the list"] = sorted(seen - set(D1_DRIVES))
  if "d2" in m:
    ck["D2 override sweep: 480 judged runs (plants 1.0, 0.75 and 0.6)"] = int(m["d2"][2]) == 480
    ck["D2 override sweep: 0 runs with a latched fault"] = int(m["d2"][3]) == 0
    ck["D2 override sweep: PASS (plants 1.0 and 0.75: back within the baseline + 1.0 deg or within 2.0 deg of the plan, within 2.0 s, or 3.0 s when the excess error stays under 6 deg; plant 0.6: faults only)"] = (
      m["d2"][0] == "PASS" and int(m["d2"][1]) == 0)
    info["D2 slow recoveries"] = int(m["d2"][4])
    info["D2 reported, not judged (0.6 plant)"] = len(re_.findall(r"^D2 reported \(0\.6 plant, recovery not judged\)", open(os.path.join(d, "d2.txt")).read(), re_.M))
  if "d3" in m:
    ck["D3 still catches a wrong EPS: PASS, 189 reference catches checked, 0 fail"] = (
      m["d3"][0] == "PASS" and int(m["d3"][1]) == 189 and int(m["d3"][2]) == 0)
    info["D3 later within the allowance"] = (int(m["d3"][3] or 0), float(m["d3"][4] or 0))
  if "d4" in m:
    pk = re_.search(r"^D4 counter peak (\d+) of 250 at .*; feed-forward minus limit, worst tick: (-?\d+)$",
                    open(os.path.join(d, "d4.txt")).read(), re_.M)
    ck["D4 counter peak <= 125 of 250 and |FF| <= dlim on every tick"] = bool(pk) and int(pk.group(1)) <= 125 and int(pk.group(2)) <= 0
    info["D4 counter peak, FF minus limit"] = pk and (int(pk.group(1)), int(pk.group(2)))
    ck["D4 plans and knocks: PASS, 1344 runs (plants 1.0, 0.75 and 0.6), 0 with a fault, 0 over the margin"] = (
      m["d4"][0] == "PASS" and int(m["d4"][1]) == 1344 and int(m["d4"][2]) == 0 and int(m["d4"][3]) == 0)
  out["result"] = result(bool(ck) and all(v is True for v in ck.values()))
  return out


def p811(X):
  d = os.path.join(X.D, "dropout")
  out = p811_dir(X, d)
  # negative control: the same checker on a copy of the outputs with one fault added to D1's verdict and D3's and
  # D4's turned to FAIL; it must fail
  import shutil as sh_
  with tempfile.TemporaryDirectory() as td:
    nd = os.path.join(td, "dropout")
    if os.path.isdir(d):
      sh_.copytree(d, nd)
      for n, a, b in (("d1", "D1 PASS: 0 replay faults", "D1 PASS: 1 replay faults"), ("d3", "D3 PASS", "D3 FAIL"),
                      ("d4", " 0 with a fault", " 1 with a fault")):
        p = os.path.join(nd, n + ".txt")
        if os.path.exists(p):
          open(p, "w").write(open(p).read().replace(a, b, 1))
    neg = p811_dir(X, nd)
  out["negative_control"] = {"edit": "one fault added to D1's and D4's verdict lines, D3's verdict turned to FAIL",
                             "failed_checks": [k for k, v in neg["checks"].items() if v is not True],
                             "result": neg["result"]}
  return out


def ff_bound(blob, rev31=True):
  """criteria_31.md 8.12 on one calibration block, at every speed word v = 0..SPEED_MAX_RAW, dlim(v) = min(d_max,
  consts.stock_limit(v)):
    S1a  F(v) = interp_floor(ffcap_d, v) <= dlim(v): the capped part alone never asks for more than the limit;
    S1b  the law's feed-forward (spec stage_ff then ff_dlim, run on the reference at the largest r and shaped rate of
         each sign, and at the stock limit 1: the smallest dlim) is |FF| <= dlim on every one of those states.
  Information: the speed words where F(v) + the largest kv term is above dlim(v) (the clamp binds there)."""
  ref = AR.AngleRef(cal_blob=blob)
  cal = ref.cal
  was = C.REV31
  C.REV31 = rev31
  a = {"S1a_violations": [], "S1b_violations": [], "clamp_binds_at": [], "worst_F_minus_dlim": None, "worst_FF_minus_dlim": None}
  try:
    for v in range(C.SPEED_MAX_RAW + 1):
      f = ref.interp_floor("ffcap_d", v)
      kv = min(cal.s32("kv_sat"), abs(ref.interp("kv_q16", v)) * C.RATE_CAP_Q8 >> 16)
      dl = min(cal.s32("d_max"), C.stock_limit(v))
      a["worst_F_minus_dlim"] = max(a["worst_F_minus_dlim"] or -10**9, f - dl)
      if f > dl:
        a["S1a_violations"].append(v)
      if f + kv > dl:
        a["clamp_binds_at"].append(v)
      for lim in (dl, 1):
        ref._dlim = lim
        for sg in (1, -1):
          for rate in (C.RATE_CAP_Q8, 0, -C.RATE_CAP_Q8):
            ref.set("r_q8", sg * cal.s32("cap_a") * C.Q8)
            ref.set("v_q8", sg * rate)
            ff = ref.ff_dlim(ref.stage_ff(v))
            a["worst_FF_minus_dlim"] = max(a["worst_FF_minus_dlim"] or -10**9, abs(ff) - lim)
            if abs(ff) > lim and v not in a["S1b_violations"]:
              a["S1b_violations"].append(v)
  finally:
    C.REV31 = was
  return a


def _span(vs):
  return f"{len(vs)} speed words" + (f", {vs[0]}..{vs[-1]}" if vs else "")


def p812(X):
  """criteria_31.md 8.12: the static feed-forward bound on the calibration block AS IT SITS IN THE IMAGE.
  Negative controls: the same check with the 3.1 clamp off (REV31 off) must fail S1b, and on cal_target_r9b's block
  must fail S1a."""
  img = open(os.path.join(X.D, "image.bin"), "rb").read()
  blob = img[C.CAL_ADDR:C.CAL_ADDR + C.CAL_LENGTH]
  out = {"criteria": S.CRITERIA28, "criteria_sha256": S.CRITERIA28_SHA, "checks": {}, "info": {}}
  ck, info = out["checks"], out["info"]
  ck["the image's block is the calibration's (serialise_cal)"] = blob == C.serialise_cal(X.cald)
  a = ff_bound(blob)
  ck["S1a F(v) <= dlim(v) at every speed word"] = not a["S1a_violations"]
  ck["S1b |FF| <= dlim on the law at every speed word, both signs, largest r and rate, dlim(v) and dlim 1"] = not a["S1b_violations"]
  info.update({"S1a violations": _span(a["S1a_violations"]), "S1b violations": _span(a["S1b_violations"]),
               "worst F(v) - dlim(v)": a["worst_F_minus_dlim"], "worst |FF| - dlim": a["worst_FF_minus_dlim"],
               "clamp binds (F + kv > dlim) at": _span(a["clamp_binds_at"])})
  n1 = ff_bound(blob, rev31=False)
  n2 = ff_bound(C.serialise_cal(CS.load("cal_target_r9b")))
  out["negative_control"] = {
    "clamp_off": {"edit": "REV31 off (the 3.0 law) on the same block", "S1b violations": _span(n1["S1b_violations"]),
                  "result": result(not n1["S1b_violations"])},
    "r9b_block": {"edit": "cal_target_r9b's block (ffcap_d 1400 / 2208 from 40 km/h)", "S1a violations": _span(n2["S1a_violations"]),
                  "result": result(not n2["S1a_violations"])}}
  out["result"] = result(all(v is True for v in ck.values()))
  return out


# ---- revision 3.2 (criteria_32.md): 8.13 the THETA trim (P1) --------------------------------------------------------
P813_TESTS = ("test_p1_ids_and_layout", "test_p1_k_of_v", "test_p1_learning_step_slew_tau_and_clamp",
              "test_p1_goldens_behave", "test_p1_control_breaks_its_golden", "test_p1_controls_are_the_spec_without_their_fault",
              "test_p1_below_40_is_31_on_every_low_speed_31_golden", "test_p1_tick_identity_below_40",
              "test_r32_only_the_fast_checksum_changes", "test_r32_off_is_31_on_every_31_scenario")


def p813(X):
  """criteria_32.md 8.13: the trim on the spec. T1 the spec's own P1 tests (tests/test_rev27.py, P813_TESTS: layout,
  k(v), the learning step, the P1 goldens, the four controls, bit-identity below 40 km/h against V5.1's goldens and
  tick by tick from any state, 3.2 without P1 = 3.1 but for the fast checksum) all pass, none skipped as a whole.
  The cave side is 8.2's: the P1 goldens are in its golden corpus and the four P1 mutants in its ladder.
  Negative control: the below-40 identity check against V5.1's goldens with the control P1WrongApplySpeed (k from
  20 km/h) must fail."""
  out = {"criteria": S.CRITERIA28, "criteria_sha256": S.CRITERIA28_SHA, "checks": {}, "info": {}}
  ck, info = out["checks"], out["info"]
  junit = os.path.join(X.D, "p813_junit.xml")
  env = dict(os.environ, REV27="1", EPS_SPEC_DIR=S.SPEC, PYTHONDONTWRITEBYTECODE="1")
  k = " or ".join(P813_TESTS)
  r = subprocess.run([sys.executable, "-m", "pytest", "-q", "-p", "no:cacheprovider", "-n", "6",
                      os.path.join(S.SPEC, "tests", "test_rev27.py"), "-k", k, f"--junitxml={junit}"],
                     cwd=S.SPEC, env=env, capture_output=True, text=True, timeout=3600)
  import xml.etree.ElementTree as ET
  cases = [(c.get("name"), [x.tag for x in c]) for c in ET.parse(junit).getroot().iter("testcase")]
  failed = [n for n, t in cases if "failure" in t or "error" in t]
  ran = {n.split("[")[0] for n, t in cases if "skipped" not in t}
  ck["T1 every P1 / 3.2 spec test passes"] = r.returncode == 0 and not failed
  ck["T1 every named test ran"] = set(P813_TESTS) <= ran
  info.update({"tests": len(cases), "failed": failed[:10], "not run": sorted(set(P813_TESTS) - ran),
               "pytest tail": r.stdout.strip().splitlines()[-1:] if r.stdout else []})
  # the negative control: test_p1_tick_identity_below_40's comparison (one tick, trim word +1 deg, against the spec
  # without P1) on the low-speed ticks of a few goldens, with the control's apply speed (k from 20 km/h): it must differ
  sys.path.insert(0, os.path.join(S.SPEC, "tests"))
  import copy
  import scenarios as SC
  import test_rev27 as TR
  ndiff = nt = 0
  for name in ("p1_low", "p1_ramp", "stop_go"):
    if name not in SC.SCENARIOS:
      continue
    doc = TR._doc(name)
    ins = SC.dec_inputs(doc["inputs"])
    ref = SC.make_ref(cal_overrides=doc["cal_overrides"], fill=bytes.fromhex(doc["init_fill"]) if doc["init_fill"] else None)
    for t, inp in enumerate(ins):
      if t % 5 == 0 and 40 < inp.get("speed_raw", 0) <= 80 and inp.get("called", True):
        a = copy.deepcopy(ref)
        a.__class__ = TR.P1WrongApplySpeed
        a.set("trim_q16", C.TRIM_MAX)
        b = copy.deepcopy(a)
        b.__class__ = type(ref)
        oa = a.tick(dict(inp))
        with TR.law32pre():
          ob = b.tick(dict(inp))
        nt += 1
        ndiff += any(oa.get(k) != ob.get(k) for k in ("reason", "slot", "slot_written", "tx_fast"))
      ref.tick(dict(inp))
  out["negative_control"] = {"apply_from_20": {"edit": "P1WrongApplySpeed: k(v) from 20 km/h; one tick at 20-40 km/h with "
                                                       "the trim word at +1 deg, against the spec without P1",
                                               "ticks": nt, "ticks differing": ndiff,
                                               "result": result(nt > 0 and ndiff == 0)}}
  out["result"] = result(all(v is True for v in ck.values()))
  return out


def main():
  cal = sys.argv[1]
  only = sys.argv[2].split(",") if len(sys.argv) > 2 else None
  X = Ctx(cal)
  _IH[0] = X.ih
  W = os.path.abspath(os.environ.get("WP8_EVAL_OUT") or X.D)   # where the verdict files go (default: the image dir)
  os.makedirs(os.path.join(W, "proofs"), exist_ok=True)
  print(f"spec {S.SPEC} consts.py sha256 {X.meta['consts_sha256']}\nimage {X.ih} ({cal})", flush=True)
  res = {"P0": p0(X)}
  for pid, fn in (("wp8.1-stock-identity", p81), ("wp8.2-cave-equals-spec", p82), ("wp8.3-motor-output", p83),
                  ("wp8.4-limits", p84), ("wp8.5-timing-stress", p85), ("wp8.6-fault-injection", p86),
                  ("wp8.7-closed-loop", p87), ("wp8.8-builder-and-boot-acceptance", p88),
                  ("wp8.9-rev25-scenarios", p89)) + (((("wp8.10-rev31-selfcheck" if S.R31 else "wp8.10-rev30-selfcheck" if S.R30 else "wp8.10-rev29-selfcheck" if S.R29 else "wp8.10-rev28-selfcheck"), p810),) if S.R28 else ()) + (
                  (("wp8.11-rev31-dropout", p811), ("wp8.12-rev31-ff-bound", p812)) if S.R31 else ()) + (
                  (("wp8.13-rev32-trim", p813),) if S.R32 else ()):
    if only and pid not in only:
      continue
    print("evaluating", pid, flush=True)
    try:
      res[pid] = fn(X)
    except Exception as e:          # an evaluator error is a failed proof, never a silent pass
      import traceback
      res[pid] = {"result": "fail (evaluator error)", "error": repr(e), "trace": traceback.format_exc()[-1500:]}
  # amendment X1 (2026-12-08): only when some output of this image's run set was made by the fast emulator; an image
  # run entirely on the canonical emulator (every image before X1) is evaluated exactly as before
  e1 = e1_used(X)
  if e1 and (not only or "X1-fast-emulator-crosscheck" in only):
    try:
      res["X1-fast-emulator-crosscheck"] = pe1(X, e1)
    except Exception as e:
      import traceback
      res["X1-fast-emulator-crosscheck"] = {"result": "fail (evaluator error)", "error": repr(e),
                                            "trace": traceback.format_exc()[-1500:]}
  for pid, r in res.items():
    r["id"] = pid
    r["image_sha256"] = X.ih
    json.dump(r, open(os.path.join(W, "proofs", pid + ".json"), "w"), indent=1, default=str)
  nc = {}
  for pid, r in res.items():
    n = r.get("negative_control")
    if pid == "wp8.2-cave-equals-spec":
      nc[pid] = "ok" if r.get("negative_control_ok") else "NOT OK"
    elif pid == "wp8.8-builder-and-boot-acceptance":
      nc[pid] = "ok" if r.get("boot", {}).get("ok") and r["builder_tests"]["ok"] else "NOT OK"
    elif isinstance(n, dict) and n:
      vals = [n.get("result")] if "result" in n else [x.get("result") for x in n.values() if isinstance(x, dict)]
      if pid == "P0" and "negative_control_2.6.0_image" in r:   # 2.6.1: the 2.6.0 image must be refused too
        vals.append(r["negative_control_2.6.0_image"].get("result"))
      if pid == "P0" and S.R28:   # criteria_28.md U0: the 2.6.4 r8q and round-4 trial images must be refused
        vals += [r.get(f"negative_control_{t}_image", {}).get("result") for t, _ in NEG_IMAGES()]
      nc[pid] = "ok" if vals and all(v == "fail" for v in vals) else "NOT OK"
    elif pid != "wp8.7-closed-loop":
      nc[pid] = "NOT OK (negative control not run: its input run is missing)"
  # a proof that passes on an incomplete run set is not a pass: list every planned run whose output is missing
  planned = [j for j in S.jobs(X.D, cal, X.meta) if j[0].startswith(("p3_", "stock_", "bare_", "bootacc"))]   # (8.10's and 8.11's own outputs are checked by p810 / p811: a missing one fails that proof)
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
  # revision 3.1 (criteria_31.md "Strictness and stamp"): no stamp for a calibration the owner has not
  # confirmed (no entry in confirmed_cals.DECISIONS), whatever the proofs say
  unconfirmed = S.R31 and cal not in S.CONFIRMED_CALS
  if all(v == "pass" for v in final.values()) and not only and not S.CRITERIA29_DRAFT and not unconfirmed:
    sys.path.insert(0, S.BUILDER)
    import build_m1 as BM
    dj = json.load(open(os.path.join(X.D, "builder.diff.json")))
    stamp = os.path.join(W, "stamp.json")
    json.dump({"format": BM.STAMP_FORMAT, "image_sha256": X.ih, "cal_name": cal, **stamp_identity(X),
               "builder_inputs": dj.get("inputs"),
               **({"criteria": S.CRITERIA28, "criteria_sha256": S.CRITERIA28_SHA} if S.R28 else {}),
               "proofs": [{"id": k, "result": v} for k, v in final.items() if k != "P0"]}, open(stamp, "w"), indent=1)
  summ = {"image_sha256": X.ih, "cal": cal, "spec_dir": S.SPEC, "consts_sha256": X.meta["consts_sha256"],
          "results": final, "negative_controls": nc, "planned_runs_missing": missing, "reuse_checks": X.reuse,
          "stock_side_references_read": [{"path": p, **v} for p, v in sorted(X.reused.items())],
          "harness_sha256": res["P0"].get("harness_sha256"), "stamp_written": bool(stamp),
          "stamp_note": stamp if stamp else (
            "no stamp: not every proof is pass (see the table above)" if not all(v == "pass" for v in final.values()) else
            f"no stamp: the criteria file is a draft awaiting owner approval ({S.CRITERIA28})" if S.CRITERIA29_DRAFT else
            f"no stamp: {cal} is not an owner-confirmed calibration (no confirmed_cals.DECISIONS entry)" if unconfirmed else
            "no stamp: partial evaluation")}
  e1r = res.get("X1-fast-emulator-crosscheck")
  if e1r:   # amendment X1: name the emulator build and the cross-check
    summ["emulator"] = {"mode": "fast (amendment X1)", **(e1r.get("emulator") or {}),
                        "crosscheck": {n: ("identical" if r["ok"] else "DIFFERENT") for n, r in
                                       (e1r.get("crosscheck") or {}).get("jobs", {}).items()},
                        "crosscheck_fraction": (e1r.get("crosscheck") or {}).get("fraction")}
  json.dump(summ, open(os.path.join(W, "summary.json" if not only else "summary_partial.json"), "w"), indent=1, default=str)
  L = [f"WP8 proof suite (spec {S.PROFILE}), image {X.ih} ({cal}), TEST image, NOT for a car",
       f"spec {S.SPEC} consts.py sha256 {X.meta['consts_sha256']}", ""]
  if S.R28:
    L[-1:] = [f"criteria {S.CRITERIA28}, sha256 {S.CRITERIA28_SHA}", ""]
  for pid, v in final.items():
    L.append(f"{pid:40s} {v:12s} negative control: {nc.get(pid, '-')}")
  if e1r:
    em = summ["emulator"]
    L += ["", f"emulator: FAST build {em.get('build_id')} lib sha256 {em.get('lib_sha256')} (sources: "
              f"{', '.join(f'{k} {v[:12]}' for k, v in (em.get('emulator_sources_sha256') or {}).items())})",
          f"cross-check on the canonical emulator: " + ", ".join(f"{n} {v}" for n, v in em["crosscheck"].items())]
  # revision 3.1: the suite's own summary (suite.finish): every job that failed on its deadline, by name
  sj = os.path.join(X.D, "suite_summary.json")
  if os.path.exists(sj):
    ss = json.load(open(sj))
    if ss.get("failed") or ss.get("outputs_missing"):
      L += ["", f"suite ({ss.get('time')}): {len(ss.get('failed', {}))} jobs failed on a deadline, "
                f"{len(ss.get('outputs_missing', []))} without an output"]
      L += [f"  {n}: {why}" for n, why in ss.get("failed", {}).items()]
      L += [f"  {n}: no output" for n in ss.get("outputs_missing", []) if n not in ss.get("failed", {})]
  L += ["", summ["stamp_note"]]
  open(os.path.join(W, "SUMMARY.txt" if not only else "SUMMARY_partial.txt"), "w").write("\n".join(L) + "\n")
  print("\n".join(L))


if __name__ == "__main__":
  main()
