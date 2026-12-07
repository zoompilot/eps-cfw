"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

WP8 proof suite, runner, spec revision 2.5.3. Builds the TEST image for one calibration with builder/build_m1.py
(cave and WP6 review tools pinned by path and hash), copies it to proof/out/<sha>/image.bin and runs the emulator jobs
of criteria.md (section R1) on THAT file. It reuses the firmware agent's harnesses read-only: they are called (cwd
firmware/emu), never copied or edited, and every output goes under proof/out/. Jobs whose output already exists are
skipped unless --force. evaluate.py applies the rules.

Layout:
  proof/out/<image sha>/        image, builder outputs, extracted cave, p3/<drive>/*.pkl, logs/
  proof/out/stock253/<drive>/   stock-image runs shared by every image (rerun_stock, stock_m1_spin, ...)
  proof/out/bare_<cave sha16>/  bare-core runs on the cave bytes extracted from an image (shared when equal)
  proof/out/neg_cache/          mutant runs, keyed by (mutant cave sha256, consts sha256)

usage: python3 suite.py CAL [--jobs N] [--force] [--only PREFIX] [--list]
"""
import argparse
import concurrent.futures as cf
import hashlib
import json
import os
import shutil
import subprocess
import sys
import time

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
EA = os.path.dirname(HERE)
BUILDER = os.path.join(EA, "builder")
FW = os.path.join(EA, "firmware")
FWE = os.path.join(FW, "emu")
SPEC = os.path.abspath(os.environ.get("EPS_SPEC_DIR") or os.path.join(EA, "spec25"))
CAVE_IN = os.environ.get("WP8_CAVE_DIR", os.path.join(FW, "out", "cave"))          # firmware/build.sh cave
CAVE_SHA = os.environ.get("WP8_CAVE_SHA256", "13896af93d6866a95c824fbc9c9a7ac2f41fdee061999b3b4bdf2b1e1d197c38")
WP6_REVIEW = os.environ.get("WP8_WP6_REVIEW", os.path.join(FW, "review"))
# inputs not in this repository (README "Inputs"): EPS_STOCK_IMAGE, EPS_DRIVES_DIR, SH_TC (and, for the emulator jobs,
# EPS_STOCK_SRAM, EPS_STOCK_EEPROM, SH2A_EMU, read by the harnesses)
STOCK = os.environ.get("EPS_STOCK_IMAGE", "")
TC = os.path.join(os.environ.get("SH_TC", ""), "bin", "sh-elf-")
DRV = os.environ.get("EPS_DRIVES_DIR", "")
DRIVES = {  # seg, dur, dur inert, dur long (firmware emu/run23.sh)
  "279": (os.path.join(DRV, "279.pkl"), 50, 46, 58),
  "29a": (os.path.join(DRV, "29a.pkl"), 58, 58, 58),
  "cx5_0": (os.path.join(DRV, "cx5_0.pkl"), 40, 30, 45),
}
INERT = ("bad_checksum", "repeat_ctr", "wrong_marker", "reserved_bits", "pc_poison", "mode_invalid", "req_nonzero")
STRESS = (100, 154, 205, 215, 220)
STRESS_REDUCED = (100, 220)
EQUIVALENT_MUTANTS = ("neg_slot_no_sat",)
FULL = ("cal_target_r5", "cal_fd_r5")  # criteria R1 + amendment E2: full set on both; cal_target_r5 is primary
BOOT_BY_PATH = {"cal_fd_r5": "boot253_fd_r5", "cal_target_r5": "boot253_target_r5"}   # 8.8: task 1 runs, by path
STOCK_DIR = os.path.join(HERE, "out", "stock253")
NEG_DIR = os.environ.get("WP8_NEG_DIR", os.path.join(HERE, "out", "neg253"))   # criteria R3: proof/build_neg.sh output
# 2.5 scenarios (firmware/emu/run25.sh arguments, drive 279): name -> loop.py extra args, duration
DURS, DURL = 52, 58
SCEN25 = {
  "stop_go_125": (["--m1", "stop_go", "--stand", "0.8"], DURS),
  "stop_go_long": (["--m1", "stop_go", "--stand", "10.8"], DURL),
  "flap_125": (["--m1", "flap", "--flap"], 50),
  "first_engage": (["--m1", "first_engage", "--switch-at", "0.5"], 50),
  "seed_block_flip": (["--m1", "seed_block_flip", "--stand", "0.8"], DURS),
  "seed_permit_flip": (["--m1", "seed_permit_flip", "--stand", "0.8"], DURS),
  "seed_conditions": (["--m1", "seed_conditions", "--stand", "0.8"], DURS),
  "seed_torque_mix": (["--m1", "seed_torque_mix", "--stand", "0.8"], DURS),
  "seed_sparse": (["--m1", "seed_sparse", "--stand", "0.8"], DURS),
  "seed_pathb": (["--m1", "seed_pathb", "--stand", "0.8", "--pathb", "50"], DURS),
  "pathb": (["--m1", "pathb", "--pathb", "50"], 50),
  "gap1": (["--m1", "gap_inject_unpredicted", "--gap-ticks", "1"], 50),
  "gap5": (["--m1", "gap_inject_unpredicted", "--gap-ticks", "5"], 50),
  "gap250": (["--m1", "gap_inject_unpredicted", "--gap-ticks", "250"], 50),
  "slow": (["--m1", "slow", "--slow-ms", "6,8,9"], 50),
  "state_flip": (["--m1", "inject", "--inject", "state_flip"], 50),
  "cal_flip_range": (["--m1", "inject", "--inject", "cal_flip_range"], 50),
  "cal_flip_table": (["--m1", "inject", "--inject", "cal_flip_table"], 50),
  "cal_flip_seed_n": (["--m1", "inject", "--inject", "cal_flip_seed_n"], 50),
  "cal_flip_seed_n_stop": (["--m1", "inject", "--inject", "cal_flip_seed_n", "--stand", "0.8"], DURS),
  "cal_extreme": (["--m1", "inject", "--inject", "cal_extreme"], 50),
  "test_torque_stop_free": (["--free-cave", "--stand", "0.8", "--ramhash"], DURS),
  "test_torque_stop_timed": (["--stand", "0.8", "--ramhash"], DURS),
}
SCEN25_REDUCED = ("stop_go_125", "flap_125", "test_torque_stop_free", "test_torque_stop_timed")
# shared stock-image runs (criteria R1), drive 279
STOCK_RUNS = {
  "rerun_stock": ([], 50),
  "rerun_stock_m1_good": (["--m1", "good"], 50),
  "stock_m1_spin": (["--m1", "spin_m1"], 50),
  "stock_stop_go": (["--m1", "stop_go", "--stand", "0.8"], DURS),
  "stock_torque_stop": (["--stand", "0.8", "--ramhash"], DURS),
}
# the firmware runner's L3 corpus (neg/run_all.sh), for mutants the goldens do not catch
L3 = ["--rand", "1", "--len", "400", "--rand22", "1", "--len22", "400", "--rand23", "1", "--seq23", "1", "--len23", "400",
      "--rand24", "1", "--len24", "400", "--fam24", "gaps,pathb,slow,calflip,exits", "--rand25", "2", "--len25", "3000"]


def sha(b):
  return hashlib.sha256(b).hexdigest()


def env():
  return dict(os.environ, EPS_SPEC_DIR=SPEC, PYTHONDONTWRITEBYTECODE="1")


def build(cal, out, cwd=None):
  shutil.rmtree(out, ignore_errors=True)
  p = subprocess.run([sys.executable, "-I", "-B", os.path.join(BUILDER, "build_m1.py"), "--cave-dir", CAVE_IN,
                      "--cave-sha256", CAVE_SHA, "--wp6-review", WP6_REVIEW, "--cal", cal, "--test", "--out", out,
                      "--spec", SPEC], capture_output=True, text=True, env=env(), cwd=cwd)
  open(out + ".log", "w").write(p.stdout + p.stderr)
  if p.returncode:
    raise SystemExit(f"builder failed ({p.returncode}): {p.stderr.strip().splitlines()[-1:]}")
  img = [f for f in os.listdir(out) if f.endswith(".bin")]
  assert len(img) == 1 and img[0].startswith("TEST-ONLY-NOT-FOR-CAR_"), img
  return os.path.join(out, img[0]), p.stdout + p.stderr


def prepare(cal, force):
  bout = os.path.join(HERE, "out", f"build_{cal}")
  img_path, blog = build(cal, bout)
  img = open(img_path, "rb").read()
  ih = sha(img)
  D = os.path.join(HERE, "out", ih)
  os.makedirs(D, exist_ok=True)
  if force:
    for sub in ("p3", "neg", "boot", "logs", "proofs"):
      shutil.rmtree(os.path.join(D, sub), ignore_errors=True)
  def put(src, dst):           # never rewrite a file a running job may be reading: copy only when absent or different
    if not (os.path.isfile(dst) and open(dst, "rb").read() == open(src, "rb").read()):
      shutil.copyfile(src, dst)
  put(img_path, os.path.join(D, "image.bin"))
  put(img_path, os.path.join(D, os.path.basename(img_path)))     # the builder's name: TEST-ONLY-NOT-FOR-CAR_...
  stem = os.path.basename(img_path)[:-4]
  for f in os.listdir(bout):
    if f != stem + ".bin":
      put(os.path.join(bout, f), os.path.join(D, "builder" + f[len(stem):]))
  open(os.path.join(D, "builder.log"), "w").write(blog)
  # the cave as it sits IN THE IMAGE, plus the build's symbol table and disassembly (made from its ELF)
  cave_bin = open(os.path.join(CAVE_IN, "cave.bin"), "rb").read()
  cd = os.path.join(D, "cave")
  os.makedirs(cd, exist_ok=True)
  ext = img[0x4BB00:0x4BB00 + len(cave_bin)]
  if not os.path.isfile(os.path.join(cd, "cave.dis")):         # written once; later invocations only re-check it
    open(os.path.join(cd, "cave.bin"), "wb").write(ext)
    for f in ("cave.nm", "cave.elf"):
      shutil.copyfile(os.path.join(CAVE_IN, f), os.path.join(cd, f))
    with open(os.path.join(cd, "cave.dis.tmp"), "w") as f:
      subprocess.run([TC + "objdump", "-d", "-z", os.path.join(cd, "cave.elf")], check=True, stdout=f)
    os.replace(os.path.join(cd, "cave.dis.tmp"), os.path.join(cd, "cave.dis"))
  if open(os.path.join(cd, "cave.bin"), "rb").read() != ext:
    raise SystemExit(f"{cd}/cave.bin is not the cave in the image")
  meta = {"cal": cal, "image_sha256": ih, "image_builder_path": img_path, "spec_dir": SPEC,
          "consts_sha256": sha(open(os.path.join(SPEC, "consts.py"), "rb").read()),
          "cave_in": CAVE_IN, "cave_in_sha256": sha(cave_bin), "cave_extracted_sha256": sha(ext),
          "cave_extracted_equals_input": ext == cave_bin, "stock_sha256": sha(open(STOCK, "rb").read()),
          "wp6_review": WP6_REVIEW, "full_set": cal in FULL, "time": time.strftime("%Y-%m-%d %H:%M:%S")}
  json.dump(meta, open(os.path.join(D, "meta.json"), "w"), indent=1)
  return D, meta


def bare_dir(meta):
  return os.path.join(HERE, "out", "bare_" + meta["cave_extracted_sha256"][:16])


def jobs(D, cal, meta):
  img = os.path.join(D, "image.bin")
  cd = os.path.join(D, "cave")
  py = [sys.executable, "-I"]
  full = cal in FULL
  J = []   # (name, argv, cwd, output that marks it done, log)

  def add(name, argv, out, cwd=FWE, log=None):
    J.append((name, argv, cwd, out, log or os.path.join(D, "logs", name + ".log")))

  # ---- shared stock-image runs (proof/out/stock253/279; criteria R1 for reuse from stock251) ----
  seg279 = DRIVES["279"][0]
  for nm, (extra, dur) in STOCK_RUNS.items():
    out = os.path.join(STOCK_DIR, "279", nm + ".pkl")
    add("stock_" + nm, py + ["loop.py", STOCK, out, "--seg", seg279, "--dur", str(dur), "--no-spec"] + extra, out,
        log=out[:-4] + ".log")
  p3 = os.path.join(D, "p3")
  build_dir = ["--build", cd]

  def loop(drv, name, extra, dur, image=img):
    seg = DRIVES[drv][0]
    out = os.path.join(p3, drv, name + ".pkl")
    add(f"p3_{drv}_{name}", py + ["loop.py", image, out, "--seg", seg, "--dur", str(dur), "--cal", cal] + extra
        + build_dir, out)

  # ---- 8.1 / 8.3 / 8.4 / 8.6 / 8.5 (criteria R1) ----
  drives = ("279", "cx5_0", "29a") if full else ("279", "cx5_0")
  for drv in drives:
    seg, dur, duri, durl = DRIVES[drv]
    loop(drv, "test_free", ["--free-cave"], dur)
    loop(drv, "test_timed", [], dur)
    if drv == "29a":
      continue
    loop(drv, "m1_good", ["--m1", "good"], dur)
    if drv == "279" or full:
      for v in INERT:
        loop(drv, "m1_" + v, ["--m1", v], duri)
      loop(drv, "m1_gap_silence", ["--m1", "gap_silence"], durl)
    v_list = ("override_torque", "back_to_torque", "refuse", "gap_inject_predicted", "gap_inject_unpredicted",
              "speed_status", "speed_silence") if full else (
              ("override_torque", "back_to_torque", "refuse", "speed_status") if drv == "279" else ("override_torque",))
    for v in v_list:
      loop(drv, "m1_" + v, ["--m1", v], dur)
    if drv == "279":
      if full:
        for v in ("exit_inject", "exit_inject_hard"):
          loop(drv, "m1_" + v, ["--m1", v], dur)
      loop(drv, "m1_spin", ["--m1", "spin_m1"], dur)
      for lv in (STRESS if full else STRESS_REDUCED):
        loop(drv, f"stress_test-m1-{lv}", ["--m1", "good", "--slow", str((lv - 100) * 1024 // 100)], 50)
      if full:
        out = os.path.join(p3, drv, "census_test_m1.pkl")
        add("p3_279_census", py + ["census.py", img, out, "--seg", seg, "--m1", "good", "--dur", str(dur)], out)
  # ---- 8.9: the 2.5 scenarios on 279 ----
  for nm, (extra, dur) in SCEN25.items():
    if full or nm in SCEN25_REDUCED:
      loop("279", nm, extra, dur)
  # corrupt calibration: the builder's boot_accept variant of THIS image (variants only, no emulator)
  boot = os.path.join(D, "boot")
  corrupt = os.path.join(boot, "variants", "TEST-ONLY-NOT-FOR-CAR_neg_cal_corrupt_resealed.bin")
  loop("279", "m1_cal_corrupt", ["--m1", "good"], 46, image=corrupt)
  # ---- 8.8: boot acceptance (BOOT_BY_PATH: the task 1 runs, read by path; any other calibration runs it here) ----
  if cal not in BOOT_BY_PATH:
    named = [f for f in os.listdir(D) if f.startswith("TEST-ONLY-NOT-FOR-CAR_") and f.endswith(".bin")][0]
    ba = os.path.join(D, "bootacc")
    add("bootacc", ["bash", os.path.join(BUILDER, "run_boot.sh"), os.path.join(D, named), CAVE_IN, ba, cal],
        os.path.join(ba, "loopsum_cal_corrupt.json"), cwd=BUILDER)
  # ---- 8.2 bare core (shared by cave bytes) and mutants ----
  bare = bare_dir(meta)
  add("bare_ticks", py + ["ticks.py", cd, "--json", os.path.join(bare, "ticks.json")], os.path.join(bare, "ticks.json"),
      log=os.path.join(bare, "ticks.log"))
  add("bare_unit", py + ["unit.py", cd, "--json", os.path.join(bare, "unit.json")], os.path.join(bare, "unit.json"),
      log=os.path.join(bare, "unit.log"))
  add("bare_seed_unit", py + ["seed_unit.py", cd, "--json", os.path.join(bare, "seed_unit.json")],
      os.path.join(bare, "seed_unit.json"), log=os.path.join(bare, "seed_unit.log"))
  add("bare_cost", py + ["cost.py", cd, "--json", os.path.join(bare, "cost.json")], os.path.join(bare, "cost.json"),
      log=os.path.join(bare, "cost.log"))
  for v in sorted(os.listdir(NEG_DIR)):
    if not v.startswith("neg_"):
      continue
    src = os.path.join(NEG_DIR, v)
    if not os.path.isfile(os.path.join(src, "cave.bin")):
      continue
    key = sha(open(os.path.join(src, "cave.bin"), "rb").read() + open(os.path.join(SPEC, "consts.py"), "rb").read())[:16]
    nd = os.path.join(HERE, "out", "neg_cache", f"{v}_{key}")
    if not os.path.isdir(nd):
      os.makedirs(nd)
      for f in ("cave.bin", "cave.nm", "cave.elf", "cave.dis"):
        if os.path.isfile(os.path.join(src, f)):
          shutil.copyfile(os.path.join(src, f), os.path.join(nd, f))
    add("neg_" + v[4:], ["NEG", nd], os.path.join(nd, "verdict.json"), log=os.path.join(nd, "run.log"))
  return J


def stage_variants(D):
  """boot_accept.py variants for this image (files only, no emulator), for the corrupt-calibration run."""
  boot = os.path.join(D, "boot", "variants")
  if os.path.isfile(os.path.join(boot, "TEST-ONLY-NOT-FOR-CAR_neg_cal_corrupt_resealed.bin")):
    return
  named = [f for f in os.listdir(D) if f.startswith("TEST-ONLY-NOT-FOR-CAR_") and f.endswith(".bin")][0]
  subprocess.run([sys.executable, "-I", os.path.join(BUILDER, "boot_accept.py"), "variants", os.path.join(D, named), boot],
                 check=True, env=env(), capture_output=True)


def run_neg(nd, log):
  """A mutant against the spec: goldens first (ticks.py exit 1 = some mismatch = caught); if not caught, the firmware
  runner's L3 corpus; if still not caught and the mutant is a seed control, seed_unit --n 2000."""
  py = [sys.executable, "-I"]
  steps = [("L1", py + ["ticks.py", nd, "--golden-only", "--json", os.path.join(nd, "vs_spec_L1.json")]),
           ("L3", py + ["ticks.py", nd] + L3 + ["--json", os.path.join(nd, "vs_spec_L3.json")])]
  if os.path.basename(nd).startswith("neg_seed_"):
    steps.append(("L4", py + ["seed_unit.py", nd, "--n", "2000", "--json", os.path.join(nd, "vs_spec_L4.json")]))
  res = {"levels": {}}
  with open(log, "w") as f:
    for lv, argv in steps:
      rc = subprocess.run(argv, cwd=FWE, stdout=f, stderr=subprocess.STDOUT, env=env()).returncode
      res["levels"][lv] = rc
      if rc == 1:
        res["caught_at"] = lv
        break
  res["caught"] = "caught_at" in res
  json.dump(res, open(os.path.join(nd, "verdict.json"), "w"))
  return 0


def run_job(j, force):
  name, argv, cwd, out, log = j
  if os.path.exists(out) and not force:
    return name, "skipped (exists)", 0.0
  os.makedirs(os.path.dirname(out), exist_ok=True)
  os.makedirs(os.path.dirname(log), exist_ok=True)
  t0 = time.time()
  if argv[0] == "NEG":
    rc = run_neg(argv[1], log)
  else:
    with open(log, "w") as f:
      rc = subprocess.run(argv, cwd=cwd, stdout=f, stderr=subprocess.STDOUT, env=env()).returncode
  json.dump({"rc": rc, "argv": argv, "cwd": cwd, "wall_s": round(time.time() - t0, 1),
             "end": time.strftime("%Y-%m-%d %H:%M:%S")}, open(log[:-4] + ".rc.json", "w"))
  return name, f"exit {rc}", time.time() - t0


def order(name):
  """Scheduling priority (lower first): the reuse checks, the stock references, then the image's runs by proof."""
  pri = [("stock_rerun_stock", 0), ("stock_", 1), ("p3_279_m1_good", 2), ("p3_279_test_", 3), ("p3_279_m1_", 4),
         ("p3_279_stop_go_125", 5), ("p3_279_", 6), ("p3_cx5_0_", 7), ("bootacc", 7), ("bare_", 8), ("p3_29a_", 9), ("neg_", 10)]
  return next((p for k, p in pri if name.startswith(k)), 11), name


def main():
  ap = argparse.ArgumentParser()
  ap.add_argument("cal")
  ap.add_argument("--jobs", type=int, default=2)
  ap.add_argument("--force", action="store_true")
  ap.add_argument("--only", default="")
  ap.add_argument("--list", action="store_true")
  x = ap.parse_args()
  D, meta = prepare(x.cal, x.force)
  print(f"spec {SPEC} consts.py sha256 {meta['consts_sha256']}")
  print(f"image {meta['image_sha256']} -> {D}", flush=True)
  if not meta["cave_extracted_equals_input"]:
    raise SystemExit("cave bytes in the image differ from the builder's input cave.bin")
  stage_variants(D)
  J = sorted((j for j in jobs(D, x.cal, meta) if j[0].startswith(x.only)), key=lambda j: order(j[0]))
  if x.list:
    for j in J:
      print(j[0], "done" if os.path.exists(j[3]) else "todo")
    return
  with cf.ThreadPoolExecutor(x.jobs) as ex:
    futs = [ex.submit(run_job, j, x.force) for j in J]
    for f in cf.as_completed(futs):
      n, st, dt = f.result()
      print(f"{time.strftime('%H:%M:%S')} {n}: {st} ({dt:.0f} s)", flush=True)


if __name__ == "__main__":
  main()
