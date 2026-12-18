"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

WP8 8.10, revision 3.1: make the study folder the suite runs (EPS_STUDY_DIR) from the research study folder the 3.0
proof ran (control/rev30_trial_2026-12-14/study), without editing that folder.

  python3 mk_study31.py SRC_STUDY_DIR DST_DIR        DST_DIR/study (the copy) and DST_DIR/spec27 -> EPS_SPEC_DIR

The copy is the source file for file, with exactly these edits, each checked (a pattern that is missing or occurs an
unexpected number of times stops the script):
  1. `from multiprocessing import Pool` -> `from safepool import Pool` in every script. multiprocessing.Pool waits for
     ever when a worker dies (2026-12-14 session); safepool.Pool (written here) raises BrokenProcessPool instead, and
     TimeoutError when no result arrives for SAFEPOOL_STALL_S (default 900 s).
  2. the calibration under proof. The studies name cal_target_r9b; studycal.install (written here, called right after
     cal_sources is imported in cl27.py, cl_v5.py and t16_replays.py) makes that name load EPS_STUDY_CAL when it is set
     to another calibration. The row labels of the outputs keep the r9b name (evaluate.py reads them); the first line
     of each output and sha256.txt name the calibration that ran.
  3. s29_tester_replays.py's build gate (2.9 or 3.0) also takes BUILD 0x13 and 0x14 (revision 3.2: the V5.2 tree
     makes its study folder with this same script, v52_2026-12-17/study32).
Data folders (bench, data29, data30) are linked, not copied. MANIFEST.json lists every file with the sha256 of its
source and of the copy.
"""
import hashlib
import json
import os
import shutil
import sys

HEADER = '''"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

%s
"""
'''

SAFEPOOL = HEADER % (
  "Written by proof/mk_study31.py. A stand-in for multiprocessing.Pool as the studies use it (`with Pool(n) as p:`,\n"
  "p.map(fn, items[, chunksize])) that cannot hang: a worker that dies raises BrokenProcessPool here, and no result for\n"
  "SAFEPOOL_STALL_S seconds (default 900) raises TimeoutError. Results come back in order, as Pool.map's do.") + '''import os
from concurrent.futures import ProcessPoolExecutor


class Pool:
  def __init__(self, processes=None):
    self.n = max(1, processes or os.cpu_count() or 1)
    self.ex = None

  def __enter__(self):
    self.ex = ProcessPoolExecutor(self.n)
    return self

  def __exit__(self, *exc):
    procs = list((getattr(self.ex, "_processes", None) or {}).values())
    self.ex.shutdown(wait=False, cancel_futures=True)
    for p in procs:
      if p.is_alive():
        p.kill()
    return False

  def map(self, fn, items, chunksize=None):
    stall = float(os.environ.get("SAFEPOOL_STALL_S", "900"))
    futs = [self.ex.submit(fn, x) for x in items]
    return [f.result(timeout=stall) for f in futs]
'''

STUDYCAL = HEADER % (
  "Written by proof/mk_study31.py. The calibration under proof: the studies name cal_target_r9b; with EPS_STUDY_CAL set\n"
  "to another calibration of the spec, that name loads it (cal_sources.SOURCES). Said once, on the main process's\n"
  "stdout, so every study output starts with the calibration that ran.") + '''import multiprocessing
import os

NAME = "cal_target_r9b"
CAL = os.environ.get("EPS_STUDY_CAL") or NAME


def install(CS):
  if CAL != NAME and getattr(CS, "_study_cal", None) is None:
    CS.SOURCES[NAME] = CS.SOURCES[CAL]
    CS._study_cal = CAL
  # (the process name, not parent_process(): a spawned worker imports the script before its parent is set)
  if multiprocessing.current_process().name == "MainProcess" and not getattr(CS, "_study_cal_said", False):
    CS._study_cal_said = True
    print(f"# study calibration: {CAL}" + (f" (loaded under the name {NAME})" if CAL != NAME else ""), flush=True)
'''

# (file, old, new): the calibration hook, right after cal_sources is first imported
CAL_SITES = [
  ("cl27.py", "import consts as C, angle_ref_mazda as A, cal_sources as CS, rev264compat  # noqa: E402\n",
   "import consts as C, angle_ref_mazda as A, cal_sources as CS, rev264compat  # noqa: E402\n"
   "import studycal; studycal.install(CS)  # noqa: E402,E702  (mk_study31: the calibration under proof)\n"),
  ("cl_v5.py", "import cal_sources as CS\n",
   "import cal_sources as CS\nimport studycal; studycal.install(CS)  # (mk_study31: the calibration under proof)\n"),
  ("t16_replays.py", 'sys.path[:0] = [SPEC, os.path.join(SPEC, "tests")]\nHERE = os.path.dirname(os.path.abspath(__file__))\n',
   'sys.path[:0] = [SPEC, os.path.join(SPEC, "tests")]\nHERE = os.path.dirname(os.path.abspath(__file__))\n'
   "sys.path.append(HERE)\nimport cal_sources as _CS0, studycal; studycal.install(_CS0)  # noqa: E402,E702  (mk_study31)\n"),
]
POOL_OLD, POOL_NEW = "from multiprocessing import Pool\n", "from safepool import Pool\n"
# (file, old, new): gates keyed on the build
BUILD_SITES = [
  ("s29_tester_replays.py",
   '  assert C.REV29 and C.BUILD_ID in (0x11, 0x12), "s29_tester_replays needs spec 2.9 or 3.0 (REV27=1; criteria_30 T14: law 30)"\n',
   '  assert C.REV29 and C.BUILD_ID in (0x11, 0x12, 0x13, 0x14), "s29_tester_replays needs spec 2.9 to 3.2 (REV27=1; T14: the law under test)"\n'),
]


def sha(b):
  return hashlib.sha256(b).hexdigest()


def main():
  if len(sys.argv) != 3:
    sys.exit("usage: mk_study31.py SRC_STUDY_DIR DST_DIR")
  src, dst = os.path.abspath(sys.argv[1]), os.path.abspath(sys.argv[2])
  spec = os.path.abspath(os.environ.get("EPS_SPEC_DIR") or sys.exit("set EPS_SPEC_DIR"))
  out = os.path.join(dst, "study")
  if os.path.exists(out):
    shutil.rmtree(out)
  os.makedirs(out)
  man, sites = {}, {f: 0 for f, _, _ in CAL_SITES + BUILD_SITES}
  for dp, dn, fn in os.walk(src, followlinks=False):
    rel = os.path.relpath(dp, src)
    for d in list(dn):
      p = os.path.join(dp, d)
      if d == "__pycache__":
        dn.remove(d)
      elif os.path.islink(p) and os.path.basename(p) in ("bench", "data29", "data30"):
        os.symlink(os.path.realpath(p), os.path.join(out, rel, d))        # data: linked
        dn.remove(d)
      elif os.path.islink(p):                                              # a linked script folder (s17): copied
        shutil.copytree(os.path.realpath(p), os.path.join(out, rel, d), ignore=shutil.ignore_patterns("__pycache__"))
        for f in sorted(os.listdir(os.path.join(out, rel, d))):
          q = os.path.join(out, rel, d, f)
          if f.endswith(".py"):
            b = open(q).read()
            assert "Pool" not in b, f"{d}/{f}: a pool in a linked folder is not handled"
            man[os.path.normpath(os.path.join(rel, d, f))] = {"source_sha256": sha(b.encode()), "sha256": sha(b.encode())}
        dn.remove(d)
      else:
        os.makedirs(os.path.join(out, rel, d), exist_ok=True)
    for f in sorted(fn):
      p = os.path.join(dp, f)
      if os.path.islink(p) or f.endswith(".pyc"):
        continue
      raw = open(p, "rb").read()
      b = raw
      if f.endswith(".py"):
        t = raw.decode()
        if "multiprocessing" in t:
          assert t.count(POOL_OLD) == 1 and t.count("multiprocessing") == 1, f"{f}: unexpected multiprocessing use"
          t = t.replace(POOL_OLD, POOL_NEW)
        assert "Pool(" not in t or POOL_NEW in t, f"{f}: Pool( without the import this script knows"
        assert "imap" not in t and "starmap" not in t and "apply_async" not in t, f"{f}: a Pool method safepool lacks"
        for sf, old, new in CAL_SITES + BUILD_SITES:
          if sf == os.path.normpath(os.path.join(rel, f)):
            assert t.count(old) == 1, f"{f}: calibration hook site occurs {t.count(old)} times"
            t = t.replace(old, new)
            sites[sf] += 1
        b = t.encode()
      open(os.path.join(out, rel, f), "wb").write(b)
      man[os.path.normpath(os.path.join(rel, f))] = {"source_sha256": sha(raw), "sha256": sha(b)}
  assert all(v == 1 for v in sites.values()), f"edit sites not all found: {sites}"
  for name, text in (("safepool.py", SAFEPOOL), ("studycal.py", STUDYCAL)):
    open(os.path.join(out, name), "w").write(text)
    man[name] = {"source_sha256": None, "sha256": sha(text.encode())}
  link = os.path.join(dst, "spec27")
  if os.path.islink(link):
    os.unlink(link)
  os.symlink(spec, link)
  json.dump({"source": src, "spec27": spec, "made_by": "proof/mk_study31.py",
             "mk_study31_sha256": sha(open(os.path.abspath(__file__), "rb").read()), "files": man},
            open(os.path.join(out, "MANIFEST.json"), "w"), indent=1, sort_keys=True)
  changed = sorted(k for k, v in man.items() if v["source_sha256"] != v["sha256"])
  print(f"{out}: {len(man)} files, {len(changed)} edited or new: {' '.join(changed)}")
  print(f"{link} -> {spec}")


if __name__ == "__main__":
  main()
