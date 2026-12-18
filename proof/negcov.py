"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

WP8 proof suite, amendment M2 (2026-12-08): the 8.2 mutant cache key and the coverage condition for sharing a mutant
verdict between images (calibrations) of one code build. Used by suite.py (to run) and evaluate.py (to judge).

Key (key_components): sha256 of the mutant cave.bin, of every file of the spec directory, of every harness .py of
the harness directory that runs it, the ladder (L1 / L3 / L4 argv shapes, suite.L3), and the emulator version
(xcheck.canonical_id for the canonical emulator, the fast build id for emu_fast). Any change to any of them is a new
key, so a verdict is never reused across a spec, harness, corpus or emulator change. The components are stored in the
mutant's verdict.json.

Coverage condition: an image may use the shared verdicts only if (a) its extracted cave equals the plain build the
mutants were made from (NEG_DIR/_plain/cave.bin) and (b) every cave PC its own cave-equals-spec runs executed
(cave_cov of each p3 run) was executed by the shared ladder on the plain build (ticks.py L1 and L3 corpora,
ticks_executed_pcs.txt). Otherwise the mutants whose code differs from the plain build in a function containing an
uncovered PC (affected()) are re-run per image with the image's calibration (ticks_imgcal.py, level LC) and reported
per image. The listed equivalent mutant (neg_slot_no_sat)
is always run at level LC under the image's calibration and reported.
"""
import glob
import hashlib
import json
import os
import pickle

CAVE_BASE = 0x4BB00


def sha(b):
  return hashlib.sha256(b).hexdigest()


def tree_sha(d, exts=None):
  rows = []
  for dp, dn, fn in os.walk(d):
    dn[:] = sorted(x for x in dn if x != "__pycache__")
    for f in sorted(fn):
      if f.endswith(".pyc") or (exts and not f.endswith(exts)):
        continue
      p = os.path.join(dp, f)
      rows.append((os.path.relpath(p, d), sha(open(p, "rb").read())))
  return sha(json.dumps(rows).encode())


# Owner ruling 2026-12-14 (proof/ruling_2026-12-14_m2_reuse.md), one time: the 3.0 spec tree whose only change from
# the tree the 217 verdicts of 2026-12-14 ran under is spec30/tests/test_neg_direct.py (its 2.9 gate fixed, the keeps-sign
# direct test added; the ladder does not read it) keys as that tree. Any other spec change misses this map and reruns.
SPEC_TREE_REUSE = {"68defbf8ca34d7f98adeec2717462daed4d08e648882da768077ce27db29f21b": "8f73c58e2cea98badf2f82788a19905da49af90247e7c3a0a38f1bf18eac2318",
                   # + spec30/negative_controls.py: neg_r30_stall_keeps_sign listed (owner 2026-12-14, same ruling)
                   "69b9b7236fec5e226ba1bc351e439ddf22a3248c543d23788b5abc5813be37d9": "8f73c58e2cea98badf2f82788a19905da49af90247e7c3a0a38f1bf18eac2318"}


def components(mutant_dir, spec, harness_dir, l3, emulator):
  st = tree_sha(spec)
  return {"mutant_cave_sha256": sha(open(os.path.join(mutant_dir, "cave.bin"), "rb").read()),
          "spec_dir_sha256": SPEC_TREE_REUSE.get(st, st), "harness_sha256": tree_sha(harness_dir, (".py",)),
          "ladder": {"L1": "ticks.py --golden-only", "L3": ["ticks.py"] + list(l3),
                     "L4": "seed_unit.py --n 2000 (neg_seed_*) / unit.py --only24"},
          "emulator": emulator}


def key(comp):
  return sha(json.dumps(comp, sort_keys=True).encode())[:16]


def read_pcs(p):
  return {int(x, 16) for x in open(p).read().split()}


def image_coverage(D):
  """Union of the cave PCs executed by this image's own p3 runs (cave_cov of every p3/<drive>/*.pkl)."""
  pcs, runs = set(), 0
  for p in sorted(glob.glob(os.path.join(D, "p3", "*", "*.pkl"))):
    try:
      r = pickle.load(open(p, "rb"))
    except Exception:
      continue
    if isinstance(r, dict) and "cave_cov" in r:
      pcs |= set(r["cave_cov"])
      runs += 1
  return pcs, runs


def functions(cave_dir, cave):
  """{symbol name: bytes} of every code symbol (T/t) of a cave build, each up to the next symbol address"""
  rows = []
  for ln in open(os.path.join(cave_dir, "cave.nm")):
    f = ln.split()
    if len(f) == 3 and f[1] in ("T", "t", "r"):
      rows.append((int(f[0], 16), f[1], f[2]))
  rows.sort()
  end = CAVE_BASE + len(cave)
  out = {}
  for i, (a, t, n) in enumerate(rows):
    if t not in ("T", "t") or not CAVE_BASE <= a < end:
      continue
    b = next((r[0] for r in rows[i + 1:] if r[0] > a), end)
    out[n] = (a, cave[a - CAVE_BASE:min(b, end) - CAVE_BASE])
  return out


def affected(mutant_dir, plain_dir, uncovered):
  """True if the mutant may differ from the plain build in code at an uncovered PC: the plain function containing
  that PC is missing from the mutant or its bytes differ (by symbol, so a mutant whose layout moved is judged per
  function; a function whose literal pool holds a moved address counts as differing). Conservative: a PC outside
  every function counts as affected."""
  if not uncovered:
    return False
  pc_ = open(os.path.join(plain_dir, "cave.bin"), "rb").read()
  mc = open(os.path.join(mutant_dir, "cave.bin"), "rb").read()
  pf, mf = functions(plain_dir, pc_), functions(mutant_dir, mc)
  for pc in uncovered:
    hit = [n for n, (a, b) in pf.items() if a <= pc < a + len(b)]
    if not hit:
      return True
    for n in hit:
      if n not in mf or mf[n][1] != pf[n][1]:
        return True
  return False
