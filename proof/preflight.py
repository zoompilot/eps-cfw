"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

WP8 proof suite, tooling (2026-12-15): the pre-flight, run before the long suite (proof/run_full.sh). It reads and
reports; it judges nothing (every verdict in its table is evaluate.py's, through proof/incr.py, or a stored mutant
verdict) and changes no result.

  preflight.py groups87                  the run87.py groups 8.7's evaluator reads (from eval87.py's own text), as a
                                         comma list: the launcher runs exactly these, so no control can be left out
                                         (prop_n5m, the N5M control, was never launched on 2026-12-15)
  preflight.py controls87                the 8.7 control groups only (quick: seconds to a few minutes)
  preflight.py check CAL                 job-list completeness: every proof's producer is in suite.jobs(), every 8.7
                                         group and judged control has a producer, the mutant directory is prepared
  preflight.py changed CAL REF_CAVE_DIR [--narrow]
                                         (--narrow: only the mutants new by name and those the last stored run did not
                                         catch; on 3.1 against 3.0 the full list is 200 of 230, since the changed
                                         functions are the control law itself)
                                         the mutants that touch code changed since the reference cave build (a folder
                                         with cave.nm and cave.dis, e.g. the last released revision's neg dir/_plain),
                                         plus the mutants that are new by name; one name per line
  preflight.py table CAL [--incr DIR] [--changed FILE] [--out FILE]
                                         one table: completeness, the bare-core runs (unit, ticks, seed_unit, cost),
                                         each proof's state from incr.py, the 8.7 controls, the changed mutants with
                                         their kill status. Exit 1 if anything in it failed.
"""
import json
import os
import re
import sys

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)


def _suite():
  import suite as S
  if S.EMU["rec"] is None:
    S.EMU["mode"], S.EMU["rec"] = "fast", S.XC.identity(S.FWE)
    _ts, _c = S.NCV.tree_sha, {}
    S.NCV.tree_sha = lambda d, exts=None: _c[(d, exts)] if (d, exts) in _c else _c.setdefault((d, exts), _ts(d, exts))
  return S


def cl87_dir(S):
  return os.path.join(S.EA, "verify", "closedloop87_32" if S.R32 else "closedloop87_31" if S.R31 else "closedloop87_30" if S.R30 else "closedloop87_29")


def groups87(S):
  """Every run87 group eval87.py reads by name (its text: runs("g"), load(d, "g"), RN.jobs(cal, "g")), in run87's
  order; (all, control groups)."""
  d = cl87_dir(S)
  ev = open(os.path.join(d, "eval87.py")).read()
  rn = open(os.path.join(d, "run87.py")).read()
  read = set(re.findall(r'(?:runs\(|load\(d, |RN\.jobs\(cal, )"(\w+)"', ev))
  known = re.findall(r'group == "(\w+)"', rn)
  if "neg3_10" in read and "neg3_10" not in known:
    known.append("neg3_10")         # run87 makes the neg3_<f> groups by pattern
  order = [g for g in ("neg", "neg2", "neg3_10", "negx", "prop_n5m", "c1syn", "pulse", "c5", "c3", "held") if g in read]
  order += sorted(g for g in read if g not in order)
  crit = set(re.findall(r'runs\("(\w+)"', ev)) - {"neg"}
  return order, [g for g in order if g not in crit], sorted(read - set(known))


def image_dir(S, cal):
  bout = os.path.join(S.OUT, f"build_{cal}")
  img = [f for f in os.listdir(bout) if f.endswith(".bin")][0]
  return os.path.join(S.OUT, S.sha(open(os.path.join(bout, img), "rb").read()))


def check(S, cal):
  """[(item, ok, text)]"""
  rows = []
  D = image_dir(S, cal)
  J = S.jobs(D, cal, json.load(open(os.path.join(D, "meta.json"))))
  names = [j[0] for j in J]

  def has(pre, n=1):
    return sum(x.startswith(pre) for x in names) >= n
  need = [("P0 / 8.1 / 8.3 / 8.4 / 8.9: stock references", "stock_", 5), ("8.1-8.6, 8.9: whole-firmware runs", "p3_", 20),
          ("8.5: stress runs", "p3_279_stress_test", 2), ("8.6: A86 refuse runs", "p3_279_neg86_", 5),
          ("8.8: boot acceptance", "bootacc", 1), ("8.2: bare-core runs", "bare_", 4), ("8.2 M2: ladder coverage", "negcov_plain", 1),
          ("8.2: mutants", "neg_", 2)]
  if S.R28:
    need.append(("8.10: studies and spec tests (EPS_STUDY_DIR)", "s28_studies", 1))
  if S.R31:
    need.append(("8.11: dropout tests D1-D4 (EPS_DROPOUT_DIR)", "dropout_d", 4))
  for what, pre, n in need:
    k = sum(x.startswith(pre) for x in names)
    rows.append((what, k >= n, f"{k} jobs named {pre}*" + ("" if k >= n else f" (need {n}): NO PRODUCER SCHEDULED")))
  rows.append(("8.2: mutant directory prepared", "neg_not_prepared" not in names,
               f"{S.NEG_DIR}: {sum(x.startswith('neg_') for x in names)} mutants" if "neg_not_prepared" not in names else f"{S.NEG_DIR} is not built (proof/build_neg32.sh or build_neg31.sh)"))
  na = os.path.join(S.NEG_DIR, "NOT_APPLICABLE.txt")
  if os.path.exists(na):
    rows.append(("8.2: controls of apply.py that do not apply to these sources", True, f"{sum(1 for _ in open(na))} listed in NOT_APPLICABLE.txt (reported, not run)"))
  allg, ctl, unknown = groups87(S)
  rows.append(("8.7: groups eval87.py reads", not unknown, ",".join(allg) + (f"; NOT a run87 group: {unknown}" if unknown else "")))
  # every judged control must come from one of those groups: the evaluator's own set, against what the groups' job lists name
  try:
    sys.path.insert(0, cl87_dir(S))
    import eval87 as E87
    judged = sorted(E87.judged_controls())
    made = set()
    for g in allg:
      for j in E87.RN.jobs(cal, g):
        if j.get("nc"):
          made.add(j["nc"])
    alias = {"N5M": "PN5M", "N3K9": None}          # N5M is prop_n5m's PN5M job; N3K9 is rows of group neg3_10
    for c in judged:
      src = alias.get(c, c)
      ok = (src in made) if src else ("neg3_10" in allg)
      rows.append((f"8.7: negative control {c}", ok, f"job nc {src or 'neg3_10 rows'} is in the groups" if ok else "NO GROUP PRODUCES IT"))
  except Exception as e:
    rows.append(("8.7: judged controls against the groups' job lists", False, f"could not be checked: {e!r}"))
  for var, what in (("EPS_STUDY_DIR", "8.10"), ("EPS_DROPOUT_DIR", "8.11")):
    p = os.environ.get(var, "")
    rows.append((f"{what}: {var}", bool(p) and os.path.isdir(p), p or "not set"))
  return rows


def _norm(dis_path):
  """{function: normalised instruction text} of an objdump -d listing: absolute addresses dropped, literal-pool
  words left out (they hold addresses, which move with the layout), so two builds of the same code compare equal
  wherever the function sits."""
  fns, cur, lines = {}, None, []
  for ln in open(dis_path, errors="replace"):
    m = re.match(r"^[0-9a-f]+ <(\w+)>:", ln)
    if m:
      if cur:
        fns[cur] = lines
      cur, lines = m.group(1), []
      continue
    m = re.match(r"^\s*([0-9a-f]+):\t([0-9a-f ]+?)\s*\t(.*)$", ln)
    if cur and m:
      lines.append((int(m.group(1), 16), m.group(3)))
  if cur:
    fns[cur] = lines
  out = {}
  for fn, ls in fns.items():
    if not ls:
      continue
    base = ls[0][0]
    pool = set()
    for a, t in ls:
      m = re.search(r"mov\.([lw])\s+[0-9a-f]+ <\w+\+0x([0-9a-f]+)>", t)
      if m:
        o = int(m.group(2), 16)
        pool |= set(range(o, o + (4 if m.group(1) == "l" else 2)))
    txt = []
    for a, t in ls:
      if a - base in pool:
        continue
      t = re.sub(r"\b[0-9a-f]{5,8} (<[^>]+>)", r"\1", t)       # an absolute address before its <symbol+off>
      t = re.sub(r"#(\d{6})\b", lambda m: "#CAVE_ADDR" if 0x4BB00 <= int(m.group(1)) < 0x50000 else m.group(0), t)   # movi20 of a cave address
      t = t.split("\t!")[0].rstrip() + ("" if "!" not in t else " ! " + re.sub(r"^[0-9a-f]+( |$)", "", t.split("!", 1)[1].strip()))
      txt.append(t.strip())
    out[fn] = "\n".join(txt)
  return out


def changed(S, ref_dir):
  """(changed functions, {mutant: reason}) : functions whose instructions differ between the reference cave and the
  plain build (or are new), and the mutants that differ from the plain build inside one of them or are new by name."""
  plain = os.path.join(S.NEG_DIR, "_plain")
  a, b = _norm(os.path.join(ref_dir, "cave.dis")), _norm(os.path.join(plain, "cave.dis"))
  ch = sorted(f for f in b if a.get(f) != b[f])
  refneg = os.path.dirname(os.path.abspath(ref_dir))
  old = {v for v in os.listdir(refneg) if v.startswith("neg_")} if os.path.basename(os.path.abspath(ref_dir)) == "_plain" else None
  out = {}
  for v in sorted(os.listdir(S.NEG_DIR)):
    dp = os.path.join(S.NEG_DIR, v, "cave.dis")
    if not v.startswith("neg_") or not os.path.isfile(dp):
      continue
    if old is not None and v not in old:
      out[v] = "new mutant (not in the reference's mutant set)"
      continue
    m = _norm(dp)
    touched = [f for f in ch if m.get(f) != b[f]]
    if touched:
      out[v] = "differs from the plain build in changed code: " + ",".join(touched[:4])
  return ch, out


def prior_uncaught(S):
  """{mutant: when} for the mutants whose most recent stored ladder verdict (any key in OUT/neg_cache) is "not caught":
  the ones a new run is most likely to miss again."""
  import glob
  last = {}
  for p in glob.glob(os.path.join(S.OUT, "neg_cache", "neg_*_k2_*", "verdict.json")):
    d = os.path.dirname(p)
    try:
      v, rc = json.load(open(p)), json.load(open(os.path.join(d, "run.rc.json")))
    except (OSError, ValueError):
      continue
    n = os.path.basename(d).split("_k2_")[0]
    if n not in last or rc.get("end", "") > last[n][0]:
      last[n] = (rc.get("end", ""), bool(v.get("caught")))
  return {n: e for n, (e, c) in last.items() if not c and os.path.isdir(os.path.join(S.NEG_DIR, n))}


def mutant_status(S, D, v):
  for name, nd, comp in S.neg_dirs():
    if name == v:
      p = os.path.join(nd, "verdict.json")
      if not os.path.exists(p):
        return None, "not run yet"
      vd = json.load(open(p))
      if vd.get("caught"):
        ev = os.path.isfile(os.path.join(nd, f"vs_spec_{vd['caught_at']}.json"))
        return ev, f"caught at {vd['caught_at']}" + ("" if ev else " BUT no harness report (a crash exits 1 too)")
      lc = os.path.join(D, "negcal", v, "verdict.json")
      if os.path.exists(lc) and json.load(open(lc)).get("caught_LC"):
        return True, "caught at LC (image calibration)"
      listed = v in S.EQUIVALENT_MUTANTS
      return (None if listed else False), "NOT caught by L1/L3/L4" + (" (listed equivalent)" if listed else " (8.2 fails on it unless it is listed with passing direct tests or level LC catches it)")
  return None, "not a mutant of the directory"


def table(S, cal, incr_dir, changed_file):
  D = image_dir(S, cal)
  L, bad = [f"PRE-FLIGHT {cal} image {os.path.basename(D)[:12]} {__import__('time').strftime('%Y-%m-%d %H:%M:%S')}", "",
            f"{'check':58s} {'state':8s} detail", "-" * 110], 0

  def row(what, ok, text):
    nonlocal bad
    st = "ok" if ok is True else "FAIL" if ok is False else "pending"
    bad += ok is False
    L.append(f"{what[:58]:58s} {st:8s} {text}")
  for what, ok, text in check(S, cal):
    row(what, ok, text)
  L.append("")
  incr_dir = incr_dir or os.path.join(D, "incr")
  st = {}
  try:
    st = json.load(open(os.path.join(incr_dir, "status.json")))["proofs"]
  except (OSError, ValueError):
    L.append(f"(no incremental evaluation in {incr_dir}: run proof/incr.py {cal})")
  # the bare-core runs (firmware check_all's unit / ticks / seed_unit / cost on this cave): evaluate.py's 8.2 checks
  p82 = os.path.join(incr_dir, "wp8.2-cave-equals-spec", "proofs", "wp8.2-cave-equals-spec.json")
  if os.path.exists(p82):
    r = json.load(open(p82))
    for k in ("unit", "ticks", "seed_unit", "cost"):
      x = r.get(k, {})
      ck = x.get("checks")
      if ck is None:
        row(f"8.2 bare core: {k}", None, str(x.get("error", "no result yet"))[:80])
      else:
        row(f"8.2 bare core: {k}", all(ck.values()), "all checks true" if all(ck.values()) else "False: " + ", ".join(c for c, v in ck.items() if not v))
  for pid, s in st.items():
    ok = True if s["status"] == "pass" else False if s["status"] == "fail" else None
    row(pid, ok, s.get("detail", "")[:400])
  ej = os.path.join(cl87_dir(S), "out", os.path.basename(D), "eval87.json")
  if os.path.exists(ej):
    ev = json.load(open(ej))
    for c, v in sorted(ev.get("negative_controls", {}).items()):
      r_ = v.get("result")
      row(f"8.7 negative control {c} (must fail {v.get('criterion')})", True if r_ == "fail" else None if r_ == "not run" else False,
          "fails as required" if r_ == "fail" else "NOT RUN" if r_ == "not run" else "did NOT fail")
  if changed_file and os.path.exists(changed_file):
    L.append("")
    for ln in open(changed_file):
      v = ln.split()[0] if ln.strip() else None
      if v:
        ok, text = mutant_status(S, D, v)
        row(f"mutant in changed code: {v}", ok, text)
  L += ["", f"PRE-FLIGHT: {'FAILED: ' + str(bad) + ' rows' if bad else 'nothing failed (pending rows are settled by the long suite)'}"]
  return "\n".join(L), bad


def main():
  a = sys.argv[1:]
  if not a:
    sys.exit(__doc__)
  S = _suite()
  if a[0] in ("groups87", "controls87"):
    allg, ctl, _ = groups87(S)
    print(",".join(allg if a[0] == "groups87" else ctl))
  elif a[0] == "check":
    rows = check(S, a[1])
    for what, ok, text in rows:
      print(f"{'ok  ' if ok else 'FAIL'} {what}: {text}")
    sys.exit(0 if all(ok for _, ok, _ in rows) else 1)
  elif a[0] == "changed":
    ch, muts = changed(S, a[2])
    print(f"# functions changed since {a[2]}: {' '.join(ch)}; {len(muts)} mutants differ from the plain build inside them or are new", file=sys.stderr)
    if "--narrow" in a:      # what fits a pre-flight: the new mutants and the ones the last stored run did not catch
      pu = prior_uncaught(S)
      muts = {**{v: w for v, w in muts.items() if w.startswith("new mutant")},
              **{v: f"not caught in its last stored run ({e})" for v, e in sorted(pu.items())}}
    for v, why in muts.items():
      print(f"{v}  # {why}")
  elif a[0] == "table":
    opt = dict(zip(a[2::2], a[3::2]))
    t, bad = table(S, a[1], opt.get("--incr"), opt.get("--changed"))
    if opt.get("--out"):
      open(opt["--out"], "w").write(t + "\n")
    print(t)
    sys.exit(1 if bad else 0)
  else:
    sys.exit(__doc__)


if __name__ == "__main__":
  main()
