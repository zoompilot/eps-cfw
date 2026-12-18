"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

WP8 proof suite, tooling (2026-12-15): each proof evaluated as soon as its inputs exist, while the suite runs.

It judges nothing itself. A proof is evaluated by evaluate.py's own main() (`evaluate.py CAL <proof id>`, verdict files
into a side folder through WP8_EVAL_OUT, so the image's proofs/, summary and stamp are never written here), in a child
process in which every file the proof function looks at is recorded (open, os.path.exists / isfile / isdir, os.listdir,
glob.glob, wrapped for the duration of that proof function and of evaluate.Ctx's constructor). From the record:

  pending   the proof looked at the output of a planned job that has not finished (no run record yet), at a missing
            file in such a job's folder, or at something a later stage still has to write (level LC's index, the X1
            cross-check, the 8.7 closed-loop runs). Its result on those inputs is NOT reported: never "pass", never
            "fail". It is evaluated again when the jobs it waited for are done.
  pass      evaluate.py's result for it and its negative control, on complete inputs. While other proofs' runs are
            still missing evaluate.py itself turns every pass into "fail (incomplete: N planned runs missing)"; that
            one case is shown as "pass (final when the N other planned runs exist)".
  fail      evaluate.py's result on complete inputs, with the failing checks named (read from the proof's json).

The final verdict is still evaluate.py's at the end of the run, on everything; this only tells it early.

usage: python3 -I incr.py CAL [--out DIR] [--watch SECONDS] [--since EPOCH] [--fail-flag FILE] [--only ID,ID]
  --out        state and verdict files (default <image dir>/incr): status.txt (the table, rewritten), status.log (one
               line per change), status.json, <proof id>/proofs/*.json
  --watch N    keep going, one round every N seconds, until every proof is pass or fail (or the stop file
               <out>/STOP exists); without it: one round, then exit
  --since T    a stage output older than T (epoch seconds: the start of this run) is not this run's: level LC's
               index.json, the X1 record and the 8.7 run-set marker count only if written after T
  --fail-flag  this file is written the first time a proof is "fail" (the launcher's stop-on-fail reads it)
Exit: 0 all pass, 1 some fail, 2 some pending (one round) / stopped.
"""
import argparse
import fnmatch
import json
import os
import subprocess
import sys
import time

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))

FN = {"P0": ("p0",), "wp8.1-stock-identity": ("p81",), "wp8.2-cave-equals-spec": ("p82",), "wp8.3-motor-output": ("p83",),
      "wp8.4-limits": ("p84",), "wp8.5-timing-stress": ("p85",), "wp8.6-fault-injection": ("p86",),
      "wp8.7-closed-loop": ("p87",), "wp8.8-builder-and-boot-acceptance": ("p88",), "wp8.9-rev25-scenarios": ("p89",),
      "wp8.10": ("p810",), "wp8.11-rev31-dropout": ("p811",), "wp8.12-rev31-ff-bound": ("p812",),
      "wp8.13-rev32-trim": ("p813",), "X1-fast-emulator-crosscheck": ("e1_used", "pe1")}
# first evaluation of a proof waits for the jobs with these name prefixes (only to save evaluations that could not
# be final; what a proof really reads is found by the record, and it is evaluated again if that names more)
SEED = {"P0": ("stock_", "p3_"), "wp8.1-stock-identity": ("stock_", "p3_"), "wp8.2-cave-equals-spec": ("bare_", "neg", "p3_"),
        "wp8.3-motor-output": ("stock_", "p3_279_m1_good"), "wp8.4-limits": ("stock_", "p3_"), "wp8.5-timing-stress": ("stock_", "p3_279_stress"),
        "wp8.6-fault-injection": ("stock_", "p3_"), "wp8.8-builder-and-boot-acceptance": ("bootacc",),
        "wp8.9-rev25-scenarios": ("stock_", "p3_279"), "wp8.10": ("s28_studies",), "wp8.11-rev31-dropout": ("dropout_d",),
        "X1-fast-emulator-crosscheck": ("stock_", "p3_", "bare_", "neg")}


# ---- child: evaluate.py's main() for one proof, with the file record --------------------------------------------------
def child(cal, pid, trace_path):
  import builtins
  import glob as _glob
  rec = {}                # function name -> {"paths": set, "globs": set}
  active = []

  def note(p, kind="paths"):
    if active:
      try:
        p = os.path.abspath(os.fspath(p))
      except TypeError:
        return
      rec.setdefault(active[-1], {"paths": set(), "globs": set()})[kind].add(p)

  def wrap_probe(mod, name):
    orig = getattr(mod, name)

    def f(p, *a, **k):
      note(p)
      return orig(p, *a, **k)
    setattr(mod, name, f)
  o_open = builtins.open

  def t_open(p, *a, **k):
    if not isinstance(p, int):
      note(p)
    return o_open(p, *a, **k)
  builtins.open = t_open
  for nm in ("exists", "isfile", "isdir", "getmtime", "getsize"):
    wrap_probe(os.path, nm)
  wrap_probe(os, "listdir")
  o_glob = _glob.glob

  def t_glob(pat, *a, **k):
    note(pat, "globs")
    return o_glob(pat, *a, **k)
  _glob.glob = t_glob
  sys.path.insert(0, HERE)
  sys.argv = ["evaluate.py", cal, pid]
  import evaluate as E

  def scoped(label, fn):
    def g(*a, **k):
      active.append(label)
      try:
        return fn(*a, **k)
      finally:
        active.pop()
    return g
  for nm in ("p0", "p81", "p82", "p83", "p84", "p85", "p86", "p87", "p88", "p89", "p810", "p811", "p812", "p813", "e1_used", "pe1"):
    if hasattr(E, nm):
      setattr(E, nm, scoped(nm, getattr(E, nm)))
  E.Ctx.__init__ = scoped("Ctx", E.Ctx.__init__)
  try:
    E.main()
  finally:
    with o_open(trace_path, "w") as f:
      json.dump({k: {"paths": sorted(v["paths"]), "globs": sorted(v["globs"])} for k, v in rec.items()}, f)


# ---- parent -----------------------------------------------------------------------------------------------------------
class Run:
  def __init__(self, cal, out, since):
    sys.path.insert(0, HERE)
    import suite as S
    self.S, self.cal, self.since = S, cal, since
    bout = os.path.join(S.OUT, f"build_{cal}")
    img = [f for f in os.listdir(bout) if f.endswith(".bin")][0]
    self.ih = S.sha(open(os.path.join(bout, img), "rb").read())
    self.D = os.path.join(S.OUT, self.ih)
    self.meta = json.load(open(os.path.join(self.D, "meta.json")))
    self.W = os.path.abspath(out or os.path.join(self.D, "incr"))
    os.makedirs(self.W, exist_ok=True)
    ej = os.path.join(self.D, "emulator.json")
    S.EMU["mode"], S.EMU["rec"] = "fast", S.XC.identity(S.FWE)     # the job list's mutant directories need the emulator id
    _ts, _c = S.NCV.tree_sha, {}
    S.NCV.tree_sha = lambda d, exts=None: _c[(d, exts)] if (d, exts) in _c else _c.setdefault((d, exts), _ts(d, exts))
    self.J = S.jobs(self.D, cal, self.meta)
    rev = "31" if S.R31 else "30" if S.R30 else "29" if S.R29 else "28"
    self.pids = ["P0", "wp8.1-stock-identity", "wp8.2-cave-equals-spec", "wp8.3-motor-output", "wp8.4-limits",
                 "wp8.5-timing-stress", "wp8.6-fault-injection", "wp8.7-closed-loop", "wp8.8-builder-and-boot-acceptance",
                 "wp8.9-rev25-scenarios", f"wp8.10-rev{rev}-selfcheck"] + (
                 ["wp8.11-rev31-dropout", "wp8.12-rev31-ff-bound"] if S.R31 else []) + (
                 ["wp8.13-rev32-trim"] if S.R32 else []) + ["X1-fast-emulator-crosscheck"]
    self.cl87 = os.path.join(S.EA, "verify", "closedloop87_32" if S.R32 else "closedloop87_31" if S.R31 else "closedloop87_30" if S.R30 else "closedloop87_29", "out", self.ih)
    self.state = {p: {"status": "pending", "detail": "not evaluated yet", "wait": None} for p in self.pids}
    self.dirs = {}
    for j in self.J:
      self.dirs.setdefault(os.path.dirname(j[3]), []).append(j[0])

  def job_done(self, j):
    name, argv, cwd, out, log = j
    return os.path.exists(out) and os.path.exists(log[:-4] + ".rc.json")

  def fresh(self, p):
    return os.path.exists(p) and (self.since is None or os.path.getmtime(p) >= self.since)

  def stages(self):
    """Outputs that no job of the list writes: (name, path prefix, done)."""
    D = self.D
    ev = None
    try:
      ev = json.load(open(os.path.join(self.cl87, "eval87.json")))
    except (OSError, ValueError):
      pass
    cl_ok = os.path.exists(os.path.join(self.cl87, "run87.done")) and self.fresh(os.path.join(self.cl87, "run87.done"))
    if not cl_ok and ev is not None and self.since is None:
      cl_ok = (all(ev.get(c, {}).get("missing", 1) == 0 for c in ("C1", "C2", "C3", "C4", "C5"))
               and all(v.get("result") != "not run" for v in ev.get("negative_controls", {}).values()))
    return [("level LC (negcal/index.json: the suite's closing step)", os.path.join(D, "negcal"), self.fresh(os.path.join(D, "negcal", "index.json"))),
            ("the X1 cross-check (the suite's closing step)", os.path.join(D, "xcheck"), self.fresh(os.path.join(D, "xcheck", "xcheck.json"))),
            ("the X1 cross-check (the suite's closing step)", os.path.join(D, "emulator.json"), self.fresh(os.path.join(D, "emulator.json"))),
            ("the 8.7 closed-loop runs (run87.py, every group)", self.cl87, cl_ok)]

  def blockers(self, pid, trace):
    paths, globs = set(), set()
    for fn in FN.get(pid if not pid.startswith("wp8.10") else "wp8.10", ()) + ("Ctx",):
      paths |= set(trace.get(fn, {}).get("paths", []))
      globs |= set(trace.get(fn, {}).get("globs", []))
    out = []
    for j in self.J:
      if self.job_done(j):
        continue
      o, d = j[3], os.path.dirname(j[3])
      alone = len(self.dirs[d]) == 1
      hit = (o in paths or d in paths or any(fnmatch.fnmatch(o, g) for g in globs)
             or any(os.path.dirname(p) == d and (alone or not os.path.exists(p)) for p in paths))
      if hit:
        out.append(j[0])
    for name, pre, done in self.stages():
      if not done and any(p == pre or p.startswith(pre + os.sep) for p in paths) and name not in out:
        out.append(name)
    return out

  def seed_wait(self, pid):
    pre = SEED.get(pid if not pid.startswith("wp8.10") else "wp8.10")
    return [j[0] for j in self.J if pre and j[0].startswith(pre) and not self.job_done(j)]

  def waiting_done(self, wait):
    byname = {j[0]: j for j in self.J}
    st = {n: d for n, _, d in self.stages()}
    return [w for w in wait if (w in byname and not self.job_done(byname[w])) or (w in st and not st[w])]

  def evaluate(self, pid):
    w = os.path.join(self.W, pid)
    os.makedirs(w, exist_ok=True)
    tp = os.path.join(w, "trace.json")
    env = dict(os.environ, WP8_EVAL_OUT=w, PYTHONDONTWRITEBYTECODE="1")
    t0 = time.time()
    with open(os.path.join(w, "evaluate.log"), "w") as f:
      rc, timed_out = self.S.RT.run([sys.executable, "-I", os.path.abspath(__file__), "--child", self.cal, pid, tp],
                                    3600 * self.S.TIMEOUT_SCALE * 2, stdout=f, stderr=subprocess.STDOUT, env=env)
    dt = time.time() - t0
    try:
      trace = json.load(open(tp))
      summ = json.load(open(os.path.join(w, "summary_partial.json")))
      proof = json.load(open(os.path.join(w, "proofs", pid + ".json"))) if pid in summ["results"] else None
    except (OSError, ValueError):
      return {"status": "pending", "detail": f"the evaluation itself did not finish (exit {rc}{', timeout' if timed_out else ''}): see {w}/evaluate.log", "wait": [], "error": True}
    block = self.blockers(pid, trace)
    if pid not in summ["results"]:       # X1: evaluate.py lists it only when some output was made by the fast emulator
      return {"status": "pending" if block else "n/a", "detail": "not part of this image's evaluation (no fast-emulator output)" if not block else "", "wait": block, "s": dt}
    final, raw, nc = summ["results"][pid], proof.get("result"), summ.get("negative_controls", {}).get(pid)
    if block:
      return {"status": "pending", "wait": block, "s": dt, "detail": f"waiting for {len(block)}: {', '.join(block[:6])}{' ...' if len(block) > 6 else ''}"}
    miss = len(summ.get("planned_runs_missing") or [])
    if final.startswith("fail (incomplete:") and raw == "pass" and nc in (None, "ok"):
      return {"status": "pass", "wait": [], "s": dt, "detail": f"final when the {miss} other planned runs exist; negative control: {nc or '-'}"}
    if final == "pass":
      return {"status": "pass", "wait": [], "s": dt, "detail": f"negative control: {nc or '-'}"}
    return {"status": "fail", "wait": [], "s": dt, "detail": f"{final}; negative control: {nc or '-'}; " + "; ".join(failing(pid, proof))[:1500]}

  def round(self):
    changed = []
    for pid in self.pids:
      st = self.state[pid]
      if st["status"] in ("pass", "fail", "n/a") and not st.get("recheck"):
        continue
      if st["wait"] is None:
        wait = self.seed_wait(pid)
        if wait:
          new = dict(st, detail=f"waiting for {len(wait)}: {', '.join(wait[:6])}{' ...' if len(wait) > 6 else ''}")
          if new != st:
            self.state[pid] = new
          continue
      elif st["wait"] and self.waiting_done(st["wait"]):
        left = self.waiting_done(st["wait"])
        st["detail"] = f"waiting for {len(left)}: {', '.join(left[:6])}{' ...' if len(left) > 6 else ''}"
        continue
      elif st.get("error") and time.time() - st.get("t", 0) < 600:
        continue
      new = self.evaluate(pid)
      new["t"] = time.time()
      if (new["status"], new["detail"]) != (st["status"], st["detail"]):
        changed.append(pid)
      self.state[pid] = new
    return changed

  def warnings(self):
    """8.2, before its verdict: mutants the shared ladder already missed that are not on the spec's list (they fail 8.2
    unless level LC catches them), and verdicts that say caught without the harness's report (a crash exits 1 too)."""
    S, out = self.S, []
    listed = set(S.EQUIVALENT_MUTANTS)
    try:
      import importlib.util as ilu
      sp = ilu.spec_from_file_location("nc_list_incr", os.path.join(S.SPEC, "negative_controls.py"))
      m = ilu.module_from_spec(sp)
      sys.path.insert(0, S.SPEC)
      sp.loader.exec_module(m)
      for nm in ("EQUIVALENT_31", "DEVIATIONS_31") if S.R31 else ("EQUIVALENT_30", "DEVIATIONS_30"):
        listed |= set(getattr(m, nm, {}))
    except Exception as e:
      out.append(f"(the spec's negative_controls list could not be read: {e!r})")
    for j in self.J:
      if j[1][0] != "NEG" or not os.path.exists(j[3]):
        continue
      try:
        v = json.load(open(j[3]))
      except ValueError:
        continue
      nm = "neg_" + j[0][4:]
      nd = os.path.dirname(j[3])
      if not v.get("caught") and nm not in listed:
        out.append(f"{nm}: not caught by L1/L3/L4 and not listed: 8.2 fails on it unless level LC catches it")
      if v.get("caught") and not os.path.isfile(os.path.join(nd, f"vs_spec_{v['caught_at']}.json")):
        out.append(f"{nm}: recorded caught at {v['caught_at']} without vs_spec_{v['caught_at']}.json (a crash? see proof/audit_caught.py)")
    return out

  def table(self):
    done = sum(self.job_done(j) for j in self.J)
    L = [f"{time.strftime('%Y-%m-%d %H:%M:%S')} image {self.ih[:12]} ({self.cal}): {done}/{len(self.J)} jobs finished"]
    for pid in self.pids:
      st = self.state[pid]
      L.append(f"  {pid:36s} {st['status'].upper():8s} {st['detail']}")
    w = self.warnings()
    if w:
      L.append("  early warnings, 8.2 (not a verdict):")
      L += [f"    {x}" for x in w]
    return "\n".join(L)

  def write(self, changed):
    t = self.table()
    open(os.path.join(self.W, "status.txt.tmp"), "w").write(t + "\n")
    os.replace(os.path.join(self.W, "status.txt.tmp"), os.path.join(self.W, "status.txt"))
    json.dump({"time": time.time(), "image_sha256": self.ih, "proofs": self.state}, open(os.path.join(self.W, "status.json"), "w"), indent=1)
    with open(os.path.join(self.W, "status.log"), "a") as f:
      for pid in changed:
        st = self.state[pid]
        line = f"{time.strftime('%Y-%m-%d %H:%M:%S')} {pid}: {st['status'].upper()} {st['detail']}"
        f.write(line + "\n")
        print(line, flush=True)


def failing(pid, proof):
  """The failing checks of a proof's json, by name (reporting only)."""
  out = []

  def walk(x, path, in_nc):
    if isinstance(x, dict):
      for k, v in x.items():
        p = f"{path}.{k}" if path else str(k)
        nc = in_nc or "negative_control" in str(k)
        if k == "checks" and isinstance(v, dict):
          out.extend(f"{path or 'checks'}: {ck} is False" for ck, ok in v.items() if ok is False)
        elif k == "result" and isinstance(v, str):
          if not in_nc and v.startswith(("fail", "not proven")) and path:
            out.append(f"{path}: {v}")
          elif in_nc and v != "fail" and path:
            out.append(f"{path}: negative control did not fail ({v})")
        elif v is False and not in_nc and isinstance(k, str) and len(k) > 3 and k not in ("ran", "caught", "stamp_written", "equivalent_mutant_listed", "timeout"):
          out.append(f"{p} is False")
        else:
          walk(v, p, nc)
    elif isinstance(x, list):
      for i, v in enumerate(x[:200]):
        walk(v, f"{path}[{i}]", in_nc)
  nc = proof.get("negative_control") if isinstance(proof.get("negative_control"), dict) else {}
  if pid.startswith("wp8.2"):
    if nc.get("not_caught_unlisted"):
      out.append(f"mutants not caught and not listed: {nc['not_caught_unlisted']}")
    if nc.get("not_run"):
      out.append(f"mutants not run: {len(nc['not_run'])} ({nc['not_run'][:5]}{' ...' if len(nc['not_run']) > 5 else ''})")
    walk({k: v for k, v in proof.items() if k != "negative_control"}, "", False)
  else:
    walk(proof, "", False)
  if proof.get("error"):
    out.append(f"evaluator error: {proof['error']}")
  if proof.get("why"):
    out.append(str(proof["why"]))
  seen, uniq = set(), []
  for o in out:
    if o not in seen:
      seen.add(o)
      uniq.append(o)
  return uniq[:14] + ([f"... {len(uniq) - 14} more"] if len(uniq) > 14 else [])


def main():
  if len(sys.argv) > 1 and sys.argv[1] == "--child":
    return child(sys.argv[2], sys.argv[3], sys.argv[4])
  ap = argparse.ArgumentParser()
  ap.add_argument("cal")
  ap.add_argument("--out")
  ap.add_argument("--watch", type=float)
  ap.add_argument("--since", type=float)
  ap.add_argument("--fail-flag")
  ap.add_argument("--only", default="")
  x = ap.parse_args()
  R = Run(x.cal, x.out, x.since)
  R.S.RT.install_abort()
  if x.only:
    R.pids = [p for p in R.pids if p in x.only.split(",") or p.split("-")[0] in x.only.split(",")]
  while True:
    changed = R.round()
    R.write(changed)
    sts = [R.state[p]["status"] for p in R.pids]
    if "fail" in sts and x.fail_flag and not os.path.exists(x.fail_flag):
      open(x.fail_flag, "w").write("\n".join(f"{p}: {R.state[p]['detail']}" for p in R.pids if R.state[p]["status"] == "fail") + "\n")
    if not x.watch or "pending" not in sts or os.path.exists(os.path.join(R.W, "STOP")):
      break
    time.sleep(x.watch)
  print(R.table())
  sys.exit(1 if "fail" in sts else 2 if "pending" in sts else 0)


if __name__ == "__main__":
  main()
