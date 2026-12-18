"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

WP8 proof suite, read-only audit (2026-12-15): is every mutant recorded as "caught" really caught?

suite.run_neg / negcal read a harness exit code 1 as "some mismatch = caught". Python also exits 1 on an uncaught
exception, so a harness that crashed (a missing module, a bad path) is recorded as caught. This audit judges nothing
and writes nothing: for every stored verdict it looks for the evidence of a real mismatch at the level that caught:

  L1, L3 (ticks.py), LC (ticks_imgcal.py)   vs_spec_<level>.json exists (ticks.py writes it just before it exits) and
                                            its "total" has a *_mismatch count above 0
  L4 seed controls (seed_unit.py)           vs_spec_L4.json "mismatch" above 0
  L4 other controls (unit.py --only24)      vs_spec_L4.json has a failing sweep / check
  every level                               exit code 0 or 1 only, a run record that is not a timeout, and no Python
                                            traceback in run.log

and prints every verdict that says caught without it (NO EVIDENCE), and every "not caught" level that is not a clean
exit 0 with its report (NOT A VERDICT: counted as missed, which fails 8.2 rather than hides anything).

usage: python3 -I audit_caught.py CAL            the verdicts evaluate.py will read for CAL's image: each mutant's
                                                 directory under the current M2 key, and the image's level LC records
       python3 -I audit_caught.py --all [DIR..]  every *_k2_* directory of proof/out/neg_cache (every key ever run) and
                                                 every <image>/negcal/* (the .stale-* ones too), or of the DIRs given
Exit 0 = every caught verdict has its evidence; 1 = at least one does not.
"""
import glob
import json
import os
import sys

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.abspath(os.environ.get("WP8_OUT", os.path.join(HERE, "out")))


def _load(p):
  try:
    return json.load(open(p))
  except (OSError, ValueError):
    return None


def mismatches(rep, level, seed):
  """Count of recorded mismatches in a harness report, or None if the report has no field this audit knows."""
  if level in ("L1", "L3", "LC"):
    tot = rep.get("total")
    if not isinstance(tot, dict):
      return None
    return sum(v for k, v in tot.items() if k.endswith("mismatch") and isinstance(v, int))
  if seed:
    return rep.get("mismatch") if isinstance(rep.get("mismatch"), int) else None
  n, seen = 0, False
  for grp in ("helpers", "stages", "sweeps24"):
    for v in (rep.get(grp) or {}).values():
      if isinstance(v, dict):
        seen = True
        n += int(v.get("mismatch", 0) or 0) + int(v.get("mismatches", 0) or 0)
  for v in (rep.get("cal_ok") or {}).values():
    if isinstance(v, dict) and "ok" in v:
      seen = True
      n += 0 if v["ok"] else 1
  itf = rep.get("interp_floor")
  if isinstance(itf, dict):
    seen = True
    n += int(itf.get("spec_mismatch", 0) or 0) + int(itf.get("property_fail", 0) or 0)
  return n if seen else None


def audit_dir(nd, levels, caught_at, seed):
  """[(kind, text)] for one result directory. levels: {level: exit code} in ladder order."""
  out = []
  log = ""
  try:
    log = open(os.path.join(nd, "run.log"), errors="replace").read()
  except OSError:
    out.append(("NO EVIDENCE" if caught_at else "NOT A VERDICT", "no run.log"))
  tb = "Traceback (most recent call last)" in log
  for lv, rc in levels.items():
    rep = _load(os.path.join(nd, f"vs_spec_{lv}.json"))
    if rc == 1:
      why = []
      if rep is None:
        why.append(f"no readable vs_spec_{lv}.json (the harness did not reach its report)")
      else:
        m = mismatches(rep, lv, seed)
        if m is None:
          why.append(f"vs_spec_{lv}.json has no mismatch field this audit knows (look at it by hand)")
        elif m == 0:
          why.append(f"vs_spec_{lv}.json records 0 mismatches")
      if tb:
        why.append("run.log holds a Python traceback")
      if why:
        out.append(("NO EVIDENCE", f"{lv} exit 1: " + "; ".join(why)))
    elif rc == 0:
      if rep is None:
        out.append(("NOT A VERDICT", f"{lv} exit 0 without vs_spec_{lv}.json"))
    else:
      out.append(("NOT A VERDICT", f"{lv} exit {rc} (neither 0 nor 1: killed or crashed){'; traceback in run.log' if tb else ''}"))
  return out


def ladder_entry(nd):
  v = _load(os.path.join(nd, "verdict.json"))
  if v is None:
    return None
  rc = _load(os.path.join(nd, "run.rc.json")) or {}
  name = os.path.basename(nd).split("_k2_")[0]
  rows = audit_dir(nd, v.get("levels", {}), v.get("caught_at"), name.startswith("neg_seed_"))
  if rc.get("timeout"):
    rows.append(("NOT A VERDICT", "its run record says timeout"))
  if not rc:
    rows.append(("NOTE", "no run.rc.json"))
  return {"dir": nd, "mutant": name, "kind": "ladder", "caught": bool(v.get("caught")), "caught_at": v.get("caught_at"),
          "levels": v.get("levels"), "emu": rc.get("emu"), "end": rc.get("end"), "problems": rows}


def lc_entry(nd):
  v = _load(os.path.join(nd, "verdict.json"))
  if v is None:
    return None
  rows = audit_dir(nd, {"LC": v.get("LC")}, "LC" if v.get("caught_LC") else None, False)
  return {"dir": nd, "mutant": os.path.basename(nd).split(".stale-")[0], "kind": "LC", "caught": bool(v.get("caught_LC")),
          "caught_at": "LC" if v.get("caught_LC") else None, "levels": {"LC": v.get("LC")}, "emu": v.get("emu"),
          "keyed": "key_components" in v, "problems": rows}


def report(title, entries):
  entries = [e for e in entries if e]
  bad = [e for e in entries if any(k == "NO EVIDENCE" for k, _ in e["problems"])]
  nv = [e for e in entries if any(k == "NOT A VERDICT" for k, _ in e["problems"]) and e not in bad]
  caught = sum(e["caught"] for e in entries)
  print(f"{title}: {len(entries)} verdicts, {caught} caught, {len(entries) - caught} not caught; "
        f"caught WITHOUT evidence {len(bad)}; not a verdict {len(nv)}")
  for e in bad + nv:
    for k, t in e["problems"]:
      if k != "NOTE":
        print(f"  {k:13s} {e['mutant']} ({e['kind']}): {t}   [{e['dir']}]")
  return len(bad)


def main():
  a = sys.argv[1:]
  if not a:
    sys.exit(__doc__)
  nbad = 0
  if a[0] == "--all":
    dirs = a[1:]
    if dirs:
      lad = [d for d in dirs if os.path.isfile(os.path.join(d, "verdict.json")) and "_k2_" in os.path.basename(d)]
      lc = [d for d in dirs if os.path.isfile(os.path.join(d, "verdict.json")) and "_k2_" not in os.path.basename(d)]
      for d in dirs:      # a directory of result directories
        lad += sorted(glob.glob(os.path.join(d, "neg_*_k2_*")))
        lc += [x for x in sorted(glob.glob(os.path.join(d, "neg_*"))) if "_k2_" not in os.path.basename(x)]
      nbad += report("ladder (given)", [ladder_entry(d) for d in lad])
      nbad += report("level LC (given)", [lc_entry(d) for d in lc])
    else:
      byk = {}
      for d in sorted(glob.glob(os.path.join(OUT, "neg_cache", "neg_*_k2_*"))):
        e = ladder_entry(d)
        if e:
          comp = (_load(os.path.join(d, "verdict.json")) or {}).get("key_components") or {}
          byk.setdefault((comp.get("spec_dir_sha256", "?")[:12], str(comp.get("emulator"))[:16]), []).append(e)
      for (st, em), es in sorted(byk.items(), key=lambda kv: min(x.get("end") or "" for x in kv[1])):
        ends = sorted(x.get("end") or "" for x in es)
        nbad += report(f"ladder, spec tree {st} emulator {em} (runs {ends[0]} .. {ends[-1]})", es)
      for img in sorted(glob.glob(os.path.join(OUT, "*", "negcal"))):
        cur = [d for d in sorted(glob.glob(os.path.join(img, "neg_*"))) if ".stale-" not in d]
        old = [d for d in sorted(glob.glob(os.path.join(img, "neg_*"))) if ".stale-" in d]
        nbad += report(f"level LC, image {os.path.basename(os.path.dirname(img))[:12]}, current records", [lc_entry(d) for d in cur])
        if old:
          nbad += report(f"level LC, image {os.path.basename(os.path.dirname(img))[:12]}, set-aside (.stale-*) records", [lc_entry(d) for d in old])
  else:
    cal = a[0]
    sys.path.insert(0, HERE)
    import suite as S
    S.EMU["mode"], S.EMU["rec"] = "fast", S.XC.identity(S.FWE)
    _ts, _c = S.NCV.tree_sha, {}
    S.NCV.tree_sha = lambda d, exts=None: _c[(d, exts)] if (d, exts) in _c else _c.setdefault((d, exts), _ts(d, exts))
    bout = os.path.join(S.OUT, f"build_{cal}")
    img = [f for f in os.listdir(bout) if f.endswith(".bin")][0]
    D = os.path.join(S.OUT, S.sha(open(os.path.join(bout, img), "rb").read()))
    nds = S.neg_dirs()
    es = [ladder_entry(nd) for _, nd, _ in nds]
    missing = [v for (v, nd, _), e in zip(nds, es) if e is None]
    nbad += report(f"ladder, current M2 key (fast emulator {S.EMU['rec']['build_id']}), {len(nds)} mutants, {len(missing)} without a verdict yet", es)
    idx = _load(os.path.join(D, "negcal", "index.json")) or {}
    lcs = [lc_entry(os.path.join(D, "negcal", v)) for v, _, _ in nds if os.path.isdir(os.path.join(D, "negcal", v))]
    unkeyed = [e["mutant"] for e in lcs if e and not e.get("keyed")]
    nbad += report(f"level LC records in {D}/negcal (index.json lists {len(idx.get('affected', []))} affected)", lcs)
    if unkeyed:
      print(f"  note: {len(unkeyed)} LC records carry no key (made before 2026-12-15 11:01; suite.negcal_one reruns them)")
  print("AUDIT: " + ("every caught verdict has its evidence" if not nbad else f"{nbad} caught verdicts WITHOUT evidence"))
  sys.exit(1 if nbad else 0)


if __name__ == "__main__":
  main()
