"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Build gate for GCC 15.2's SH-2A SMIN/SMAX miscompile (V5.3, owner 2026-12-20).

sh.md's split for `*<code>si3` (SMIN_SMAX, TARGET_SH2A && can_create_pseudo_p (), sh.md:8841 in the toolchain's
tree) emits `mov op1 -> op0` and then `cmp/gt op0, op2` with no operand-overlap check. When the insn's destination
is also operand 2 the bound is overwritten before the compare, the compare becomes (gt (reg N) (reg N)) and later
passes fold the min/max away. It hit V5.2's tk_count. The split runs only before register allocation, so the RTL
just before it (outof_cfglayout) and its own output (split1) show every instance:

  (a) every (set (reg D) (smin|smax (reg A) (reg B))) in the outof_cfglayout dump with D == B   -> a hazard
  (b) every comparison of a register with itself in the split1 dump                              -> its after-effect

usage: smin_gate.py DIR [--expect FILE:FUNC ...]
  DIR holds one sub-directory per compiled source (build.sh: <out>/smin_gate/<name>/) with that compile's
  *.outof_cfglayout and *.split1 dumps. Exit 0 when the hazards found are exactly the --expect list (none by default:
  the release gate); the reference build of V5.2's tk_count expects controller.c:tk_count (the gate's positive control).
"""
import argparse
import glob
import json
import os
import re
import sys

INSN = re.compile(r'\((?:insn|jump_insn) (\d+) .*?(?=^\((?:insn|jump_insn|call_insn|note|code_label|barrier|debug_insn) |\Z)',
                  re.S | re.M)
MM = re.compile(r'\(set \(reg(?:/[a-z]+)*:SI (\d+)[^\n]*\n\s*\((smin|smax):SI \(reg(?:/[a-z]+)*:SI (\d+)[^\n]*\n\s*'
                r'\((reg(?:/[a-z]+)*:SI (\d+)|const_int (-?\d+))')
SELF = re.compile(r'\((gt|ge|lt|le|gtu|geu|ltu|leu|eq|ne):SI \(reg(?:/[a-z]+)*:SI (\d+)[^\n]*\n\s*\(reg(?:/[a-z]+)*:SI (\d+)')


def funcs(text):
  parts = re.split(r'^;; Function (\S+)', text, flags=re.M)
  for i in range(1, len(parts), 2):
    yield parts[i], parts[i + 1]


def one(path):
  pre = glob.glob(os.path.join(path, "*.outof_cfglayout"))
  post = glob.glob(os.path.join(path, "*.split1"))
  assert len(pre) == 1 and len(post) == 1, f"{path}: want one outof_cfglayout and one split1 dump, have {pre} {post}"
  n_mm, hazards, selfs = 0, [], []
  for fn, body in funcs(open(pre[0]).read()):
    for m in INSN.finditer(body):
      for mm in MM.finditer(m.group(0)):
        n_mm += 1
        if mm.group(5) is not None and mm.group(5) == mm.group(1):
          hazards.append({"function": fn, "insn": int(m.group(1)), "op": mm.group(2), "dest": int(mm.group(1)),
                          "op1": int(mm.group(3))})
  for fn, body in funcs(open(post[0]).read()):
    for s in SELF.finditer(body):
      if s.group(2) == s.group(3):
        selfs.append({"function": fn, "cmp": s.group(1), "reg": int(s.group(2))})
  return {"smin_smax_insns": n_mm, "hazards": hazards, "self_compares": selfs}


def main():
  ap = argparse.ArgumentParser()
  ap.add_argument("dir")
  ap.add_argument("--expect", nargs="*", default=[], help="FILE:FUNC hazards that must be present (positive control)")
  ap.add_argument("--json")
  x = ap.parse_args()
  res = {}
  for d in sorted(glob.glob(os.path.join(x.dir, "*"))):
    if os.path.isdir(d):
      res[os.path.basename(d)] = one(d)
  assert res, f"{x.dir}: no compiles to scan"
  found = sorted({f"{k}:{h['function']}" for k, v in res.items() for h in v["hazards"]} |
                 {f"{k}:{h['function']}" for k, v in res.items() for h in v["self_compares"]})
  want = sorted(set(x.expect))
  for k, v in res.items():
    print(f"smin gate {k:10s} smin/smax insns {v['smin_smax_insns']:3d}  dest==op2 {len(v['hazards'])} "
          f"{[h['function'] for h in v['hazards']]}  self-compares after split1 {len(v['self_compares'])} "
          f"{[h['function'] for h in v['self_compares']]}")
  ok = found == want
  print(f"smin gate: hazards {found}, expected {want}  {'PASS' if ok else 'FAIL'}")
  if x.json:
    json.dump({"files": res, "found": found, "expected": want, "pass": ok}, open(x.json, "w"), indent=1)
  return 0 if ok else 1


if __name__ == "__main__":
  sys.exit(main())
