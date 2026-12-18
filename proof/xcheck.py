"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

WP8 proof suite: the fast-emulator option and its cross-check (criteria.md amendment X1, 2026-12-08).

The canonical emulator (firmware/emu + sh2a-eps-emu-angle/sh2a_emu) stays the default. `suite.py --emu fast` runs the
emulator jobs on eps_angle/emu_fast instead (emu_fast/emu = firmware/emu with two edits, emu_fast/sh2a_emu = the C core
and peripheral model sped up). That is allowed only with this module's checks:

  identity()  before any job: emu_fast/emu must be exactly canonical firmware/emu + the emu_fast edits
              (apply_harness.py --check), and libsh2a must be the library its build manifest names, built from the
              C sources now on disk. The build id (sha256 over the library, the manifest and every source file of
              both directories and of the canonical harness) is recorded with every job the fast emulator runs.
  select()    a fixed cross-check set: one job per run type and per drive, then more (in an order fixed by the image
              sha256) until at least 10 % of the image's whole-firmware jobs are in it.
  run()       each cross-check job runs again on the canonical emulator into
              <image>/xcheck/<job>/canon/ (the job's own argv, only output paths moved) and every output file is
              compared byte for byte with the suite's own output when that was made by this fast build, otherwise
              (output skipped as already present, or made by another emulator) with a fast re-run in
              <image>/xcheck/<job>/fast/. Any difference fails the whole run.

Text outputs (logs, json) may name their own output path; those paths are replaced by a token before comparing. Run
metadata (*.rc.json: wall time, end time) is not an output and is not compared. An .npz is compared array by array
(its zip headers carry write times).
"""
import hashlib
import json
import os
import shutil
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
EA = os.path.dirname(HERE)
sys.path.insert(0, HERE)
import run_to as RT  # noqa: E402
# revision 3.1: a deadline for each cross-check run (one job, fast or canonical): twice the suite's longest job
# deadline (a mutant ladder step, 3900 s), x WP8_TIMEOUT_SCALE. A run that passes it is killed and counts as an exit
# code 124, so the comparison fails and the run is "not evidence"; it cannot hang.
XCHECK_T = 2 * 3900 * float(os.environ.get("WP8_TIMEOUT_SCALE", "1"))
FAST_DIR = os.path.join(EA, "emu_fast")
FAST_FWE = os.path.join(FAST_DIR, "emu")
# the canonical emulator: the sh2a_emu folder of zoompilot/sh2a-eps-emu at ead92b4 (README); the fast build (emu_fast,
# --emu fast) is a research tool and is not in this repository
CANON_EMU = os.path.abspath(os.environ.get("SH2A_EMU") or sys.exit("set SH2A_EMU to the sh2a_emu folder of the SH-2A emulator (README)"))
MIN_FRACTION = 0.10


def sha(b):
  return hashlib.sha256(b).hexdigest()


def fast_emu_dir():
  return os.path.abspath(os.environ.get("WP8_FAST_EMU", os.path.join(FAST_DIR, "sh2a_emu")))


def _src_list(d, exts=(".py", ".c", ".h", ".sh")):
  return {f: sha(open(os.path.join(d, f), "rb").read()) for f in sorted(os.listdir(d))
          if f.endswith(exts) and os.path.isfile(os.path.join(d, f))}


def identity(canon_fwe):
  """Checks the fast emulator is what it claims to be; returns its identity record (raises SystemExit if not)."""
  rc, so, se, _ = RT.run_capture([sys.executable, "-I", os.path.join(FAST_DIR, "apply_harness.py"), "--check"], 600)
  if rc:
    raise SystemExit("fast emulator: " + (so + se).strip())
  ed = fast_emu_dir()
  lib = os.path.join(ed, "libsh2a.dylib")
  man_p = os.path.join(ed, "libsh2a.build.json")
  if not (os.path.isfile(lib) and os.path.isfile(man_p)):
    raise SystemExit(f"fast emulator: {lib} or its build manifest is missing (run {ed}/build.sh)")
  man = json.load(open(man_p))
  lib_sha = sha(open(lib, "rb").read())
  if man["lib_sha256"] != lib_sha:
    raise SystemExit("fast emulator: libsh2a.dylib is not the library its build manifest names")
  for f, h in man["sources"].items():
    if sha(open(os.path.join(ed, f), "rb").read()) != h:
      raise SystemExit(f"fast emulator: {f} changed since libsh2a.dylib was built (run build.sh)")
  rec = {"emulator_dir": ed, "harness_dir": FAST_FWE, "lib_sha256": lib_sha, "build_manifest": man,
         "emulator_sources_sha256": _src_list(ed), "harness_sources_sha256": _src_list(FAST_FWE, (".py",)),
         "canonical_harness_dir": canon_fwe, "canonical_harness_sha256": _src_list(canon_fwe, (".py",)),
         "canonical_emulator_dir": CANON_EMU, "canonical_emulator_sources_sha256": _src_list(CANON_EMU)}
  rec["build_id"] = sha(json.dumps({k: rec[k] for k in ("lib_sha256", "build_manifest", "emulator_sources_sha256",
                                                         "harness_sources_sha256", "canonical_harness_sha256",
                                                         "canonical_emulator_sources_sha256")},
                                   sort_keys=True).encode())[:16]
  return rec


def canonical_id(canon_fwe):
  """The canonical emulator's version (for records and the mutant cache key): its source files and the harness."""
  return sha(json.dumps({"emu": _src_list(CANON_EMU), "harness": _src_list(canon_fwe, (".py",))},
                        sort_keys=True).encode())[:16]


# ---- selection --------------------------------------------------------------------------------------------------------
INERT = ("bad_checksum", "repeat_ctr", "wrong_marker", "reserved_bits", "pc_poison", "mode_invalid", "req_nonzero")


def run_type(name):
  if name.startswith("negcov"):
    return None                      # the shared ladder's coverage run (M2): its PCs come from the same ticks.py
  if name.startswith("neg_"):
    return "mutant"
  if name.startswith("bare_"):
    return "bare"
  if name.startswith("bootacc"):
    return None                      # builder/run_boot.sh: not run on the fast emulator
  if "census" in name:
    return "census"
  if "neg86" in name:
    return "mutant_cave_image"
  if "_sx_" in name:
    return "refuse_side_record"
  if "_sw_" in name:
    return "stackwatch"
  if "stress_" in name:
    return "stress"
  if "seed" in name:
    return "seed"
  if "refuse" in name:
    return "refuse"
  if any(k in name for k in ("gap", "exit_inject", "inject", "state_flip", "cal_flip", "cal_extreme", "slow",
                             "cal_corrupt", "pathb")):
    return "fault_injection"
  if any(name.endswith("m1_" + v) for v in INERT):
    return "inert"
  if name.startswith("stock_") or name.endswith(("test_timed", "test_free")):
    return "stock_frames"
  return "steering"


def drive_of(name):
  if name.startswith("stock_"):
    return "279"
  if name.startswith("p3_"):
    for d in ("cx5_0", "29a", "279"):
      if name.startswith(f"p3_{d}_"):
        return d
  return None


def whole_firmware(name):
  return run_type(name) not in (None, "mutant", "bare")


def select(J, image_sha):
  """Deterministic cross-check set from the job list J (suite.jobs tuples)."""
  names = [j[0] for j in J if run_type(j[0]) is not None]
  order = sorted(names, key=lambda n: sha((image_sha + n).encode()))
  pick, why = [], {}

  def add(n, reason):
    if n not in why:
      pick.append(n)
      why[n] = reason
  for t in sorted({run_type(n) for n in names}):
    add(next(n for n in order if run_type(n) == t), f"run type {t}")
  for d in sorted({drive_of(n) for n in names} - {None}):
    if not any(drive_of(n) == d for n in pick):
      add(next(n for n in order if drive_of(n) == d), f"drive {d}")
  wf = [n for n in names if whole_firmware(n)]
  need = -(-len(wf) * 10 // 100)                       # ceil(10 %)
  for n in order:
    if sum(whole_firmware(p) for p in pick) >= need:
      break
    if whole_firmware(n):
      add(n, "10 % fill")
  return pick, why, {"whole_firmware_jobs": len(wf), "whole_firmware_selected": sum(whole_firmware(p) for p in pick),
                     "required": need}


# ---- output paths -----------------------------------------------------------------------------------------------------
OUT_FLAGS = ("--specside", "--stackwatch", "--json")


def outputs(job):
  """The output files a (non-mutant) job writes: its marker output and every argv value after an output flag."""
  name, argv, cwd, out, log = job
  outs = [out]
  for i, a in enumerate(argv[:-1]):
    if a in OUT_FLAGS and argv[i + 1] not in outs:
      outs.append(argv[i + 1])
  return outs


def moved(job, xd):
  """(argv with every output moved into xd, {old path: new path}, new log path)"""
  name, argv, cwd, out, log = job
  m = {p: os.path.join(xd, os.path.basename(p)) for p in outputs(job)}
  return [m.get(a, a) for a in argv], m, os.path.join(xd, "run.log")


def _npz_equal(a, b):
  import numpy as np
  A, B = np.load(a), np.load(b)
  if sorted(A.files) != sorted(B.files):
    return False
  return all(A[k].dtype == B[k].dtype and A[k].shape == B[k].shape and A[k].tobytes() == B[k].tobytes() for k in A.files)


def compare(pairs, mask_a, mask_b):
  """pairs: [(label, path a, path b)]. Byte equality; text files after replacing each side's own output paths by
  tokens (the two lists are in the same order, so the same token stands for the same output); .npz by arrays."""
  rows, ok = [], True
  for lab, a, b in pairs:
    if not (os.path.isfile(a) and os.path.isfile(b)):
      rows.append({"file": lab, "result": "MISSING", "a": os.path.isfile(a), "b": os.path.isfile(b)})
      ok = False
      continue
    ba, bb = open(a, "rb").read(), open(b, "rb").read()
    if ba == bb:
      r = "identical bytes"
    elif a.endswith(".npz") and _npz_equal(a, b):
      r = "identical arrays (npz zip times differ)"
    elif not a.endswith((".pkl", ".npz", ".bin")) and _mask_pairs(ba, mask_a) == _mask_pairs(bb, mask_b):
      r = "identical after replacing the run's own output paths"
    else:
      r = "DIFFERENT"
      ok = False
    rows.append({"file": lab, "result": r, "bytes": len(ba), "sha256": sha(ba)[:16]})
  return ok, rows


def _mask_pairs(b, paths):
  for i, p in sorted(enumerate(paths), key=lambda x: -len(x[1])):
    b = b.replace(p.encode(), f"<OUT{i}>".encode())
  return b


# ---- running ----------------------------------------------------------------------------------------------------------
def _env(base_env, variant, rec):
  e = dict(base_env)
  e["SH2A_EMU"] = CANON_EMU   # the canonical emulator, named (cavemu.py has no default folder since the public cleanup)
  if variant == "fast":
    e["SH2A_EMU"] = rec["emulator_dir"]
  return e


def _run_loop(job, xd, variant, rec, canon_fwe, base_env):
  shutil.rmtree(xd, ignore_errors=True)
  os.makedirs(xd)
  argv, m, log = moved(job, xd)
  cwd = job[2]
  if cwd == canon_fwe and variant == "fast":
    cwd = FAST_FWE
  with open(log, "w") as f:
    rc, timed_out = RT.run(argv, XCHECK_T, cwd=cwd, stdout=f, stderr=subprocess.STDOUT, env=_env(base_env, variant, rec))
    if timed_out:
      f.write(f"\nFAILED(timeout): xcheck {job[0]} ({variant}) no result after {XCHECK_T:.0f} s\n")
  return rc, m, log


def _neg_files(nd):
  return sorted(f for f in os.listdir(nd) if os.path.isfile(os.path.join(nd, f)) and not f.endswith(".rc.json"))


def _run_neg(job, xd, variant, rec, canon_fwe, base_env, run_neg):
  shutil.rmtree(xd, ignore_errors=True)
  nd = os.path.join(xd, "mut")
  os.makedirs(nd)
  src = job[1][1]
  for f in ("cave.bin", "cave.nm", "cave.elf", "cave.dis", "key.json"):
    if os.path.isfile(os.path.join(src, f)):
      shutil.copyfile(os.path.join(src, f), os.path.join(nd, f))
  run_neg(nd, os.path.join(nd, "run.log"), cwd=FAST_FWE if variant == "fast" else canon_fwe,
          env_=_env(base_env, variant, rec), timeout=XCHECK_T)
  return nd


def run(D, J, rec, canon_fwe, base_env, run_neg, emu_of, log=print, workers=1):
  """Runs the cross-check for image directory D. emu_of(job) = the emulator id recorded for the job's output
  ("canonical", a fast build id, or None). Returns (ok, record) and writes D/xcheck/xcheck.json."""
  image_sha = os.path.basename(D)
  pick, why, frac = select(J, image_sha)
  byname = {j[0]: j for j in J}
  res = {"rule": "criteria.md amendment X1 (2026-12-08)", "fast_build_id": rec["build_id"], "fraction": frac,
         "jobs": {}}
  def one(n):
    job = byname[n]
    xd = os.path.join(D, "xcheck", n)
    mine = emu_of(job) == rec["build_id"]     # the suite's own output was made by this fast build
    log(f"xcheck {n} ({why[n]}; {'suite output' if mine else 'fast re-run'} vs canonical)")
    if run_type(n) == "mutant":
      b = _run_neg(job, os.path.join(xd, "canon"), "canon", rec, canon_fwe, base_env, run_neg)
      a = job[1][1] if mine else _run_neg(job, os.path.join(xd, "fast"), "fast", rec, canon_fwe, base_env, run_neg)
      fa, fb = _neg_files(a), _neg_files(b)
      ok, rows = compare([(f, os.path.join(a, f), os.path.join(b, f)) for f in sorted(set(fa) | set(fb))], [a], [b])
    else:
      rcb, mb, lb = _run_loop(job, os.path.join(xd, "canon"), "canon", rec, canon_fwe, base_env)
      if mine:
        ma, la = {k: k for k in mb}, job[4]
        rca = json.load(open(job[4][:-4] + ".rc.json"))["rc"]
      else:
        rca, ma, la = _run_loop(job, os.path.join(xd, "fast"), "fast", rec, canon_fwe, base_env)
      keys = list(mb)
      pairs = [(os.path.basename(k), ma[k], mb[k]) for k in keys] + [("log", la, lb)]
      ok, rows = compare(pairs, [ma[k] for k in keys], [mb[k] for k in keys])
      if rca != rcb:
        ok = False
        rows.append({"file": "exit code", "result": f"DIFFERENT {rca} vs {rcb}"})
    log(f"xcheck {n}: {'identical' if ok else 'DIFFERENT'}")
    return n, {"why": why[n], "ok": ok, "files": rows, "suite_output_emulator": emu_of(job),
               "compared": ("suite output (fast build)" if mine else "fast re-run") + " vs canonical re-run"}
  import concurrent.futures as cf
  with cf.ThreadPoolExecutor(max(1, workers)) as ex:      # each worker: the fast run, then the canonical run
    for n, r in ex.map(one, pick):
      res["jobs"][n] = r
  ok_all = all(r["ok"] for r in res["jobs"].values()) and set(res["jobs"]) == set(pick)
  res["ok"] = ok_all
  os.makedirs(os.path.join(D, "xcheck"), exist_ok=True)
  json.dump(res, open(os.path.join(D, "xcheck", "xcheck.json"), "w"), indent=1)
  return ok_all, res
