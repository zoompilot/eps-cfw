"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

v6_gate.py: every section of V6's proof is asked for, by the closing line the gate builds itself. One planted case per section and fault, and seven stamps that got through an earlier form.
The gate is called with the builder's own arguments.  python3 test_v6_gate.py [PROOF_DIR]
"""
import copy
import json
import os
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
PROOF = os.path.abspath(sys.argv[1]) if len(sys.argv) > 1 else os.path.join(os.path.dirname(HERE), "proof")
sys.path[:0] = [HERE, PROOF]
import v6_gate as G  # noqa: E402
import v6_profile as VP  # noqa: E402

R, IM = [], {"R-S1": "a" * 64, "K-S0": "b" * 64, "R-S0": "c" * 64}
OTHER = "d" * 64
_sha, _seen = G.sha, {}


def _once(p):
  """the test's logs are hashed again only when they have changed: thousands of calls on the same files"""
  t = os.stat(p)
  k = (p, t.st_mtime_ns, t.st_size, t.st_ino)
  if k not in _seen:
    _seen[k] = _sha(p)
  return _seen[k]


G.sha = _once


def ok(n, x):
  R.append((n, bool(x)))


with tempfile.TemporaryDirectory() as d:
  P = lambda n: os.path.join(d, n)      # noqa: E731

  def write(n, text):
    with open(P(n), "w") as f:
      f.write(text)
    return dict(log=n, log_sha256=G.sha(P(n)))
  rows = [f"{i}/{c}" for i, cs in G.SECTIONS.items() for c in cs]
  sec = lambda k: k.split("/")[0]      # noqa: E731
  img = lambda k: IM["R-S1" if k.endswith("/all") else k.split("/")[1]]      # noqa: E731
  N = {k: 3 + j for j, k in enumerate(rows)}
  line = lambda k, **x: G.closing(k, x.get("image", img(k)), x.get("n", N[k]))      # noqa: E731
  suite, stand = [k for k in rows if sec(k) in G.SUITE], [k for k in rows if sec(k) in G.STANDING]
  ev = write("evaluate.log", "work\n" + "".join(line(k) + "\n" for k in suite) )
  S = {k: dict(result=G.STANDING.get(sec(k), "pass"), image_sha256=img(k), **(ev if k in suite else write(k.replace("/", "_") + ".log", f"work\n{line(k)}\n"))) for k in rows}
  stamp = dict(v6_sections=S, v6_images=IM)
  words = {sec(k): dict(decision="accepted", owner_words="ok with me", date="2026-12-30", image_sha256=IM["R-S1"]) for k in stand}

  def ask(s, im=IM["R-S1"], w=words, checks=N):
    with open(P("words.json"), "w") as f:
      json.dump(w, f)
    return G.problems(s, im, d, checks=checks, decisions=P("words.json"))

  def one(k, w=words, checks=N, **x):
    s = copy.deepcopy(stamp)
    s["v6_sections"][k].update(x)
    return ask(s, w=w, checks=checks)
  named = lambda p, k: len(p) == 1 and p[0].startswith(f"section {k}: ")      # noqa: E731
  log = lambda k, text, **x: named(one(k, **write("bad.log", text), **x), k)      # noqa: E731

  ok(f"the whole proof, {len(rows)} rows, called as the builder calls it: no problem", ask(stamp) == [])
  ok("the gate's typed list is the proof table's, row for row", set(rows) == {f"{i}/{c}" for i, c in VP.cells()})
  ok("the standing rows and their texts are the proof table's", G.STANDING == {k: v[0] for k, v in VP.STANDING.items()})
  ok("the owner's record is the proof table's file and fields", os.path.basename(G.DECISIONS) == os.path.basename(VP.OWNER_DECISIONS) and os.path.basename(os.path.dirname(G.DECISIONS)) == "proof")

  def gone(k):
    s = copy.deepcopy(stamp)
    del s["v6_sections"][k]
    return named(ask(s), k)

  def null(k):
    s = copy.deepcopy(stamp)
    s["v6_sections"][k] = None
    return named(ask(s), k)
  for n, f in (
      ("missing", gone), ("there but empty", null),
      ("not its result", lambda k: all(named(one(k, result=v), k) for v in ("fail", "PASS", "known_fail", "incomplete", "blocked", "KNOWN FAIL"))),
      ("a field empty or gone", lambda k: all(named(one(k, **{f: v}), k) for f in G.FIELDS for v in ("", None))),
      ("on another image", lambda k: named(one(k, image_sha256=OTHER), k)),
      ("log gone or another", lambda k: named(one(k, log="gone.log"), k) and named(one(k, log_sha256="0" * 64), k)),
      ("log without its line, the stamp brings one of its own", lambda k: log(k, "all is well\n", closing="all is well")),
      ("log closes on another image", lambda k: log(k, line(k, image=OTHER) + "\n")),
      ("log closes with another number of checks", lambda k: log(k, line(k, n=N[k] - 1) + "\n")),
      ("log closes another section", lambda k: log(k, line(rows[rows.index(k) - 1]) + "\n")),
      ("log says two things about it", lambda k: log(k, f"{k}: not closed\n{line(k)}\n")),
      ("log broken, closing line there", lambda k: all(log(k, f"{x}\n{line(k)}\n") for x in ("Traceback (most recent call last):", "INCOMPLETE, 3 of 9", "NOT JUDGED", "REFUSED: old", "ERROR x"))),
      ("one line after its closing line", lambda k: log(k, line(k) + "\n214 cells over the line\n")),
      ("number of checks not fixed, or none", lambda k: all(named(one(k, checks=dict(N, **{k: v})), k) for v in (None, 0, True, "3")))):
    bad_k = [k for k in rows if not f(k)]
    ok(f"PLANTED in each of the {len(rows)} rows: {n}: refused by its name {bad_k[:3] or ''}", not bad_k)
  ok("PLANTED in each row that has to pass: a failure in the log, closing line there", all(log(k, f"{x}\n{line(k)}\n") for k in rows if k not in stand for x in ("FAILED: 214 of 72315 cells", "FAIL  a", "job exit 1 2 s", "KNOWN FAILURE")))
  worse = ("214 of 72315 cells FAILED", "cell 17 of 72315: FAIL", "== 12 failed, 300 passed in 40 s ==", "verdict: fail", "36 of 37 pass", "72101 of 72315 cells run, 214 skipped", "AssertionError: x", "Segmentation fault: 11", "numpy.linalg.LinAlgError: x",
           "3 rows missing", "exit code -9", "zsh: killed", "12 cells with errors", "result = FAILED", "9 of 10 planted caught")
  ok("PLANTED in each row that has to pass: lines of failed jobs and their like, closing line there", all(log(k, f"{x}\n{line(k)}\n") for k in rows if k not in stand for x in worse))
  fine = ("test_07_calibration_fails_validate_cal ... ok", "== 300 passed, 4 deselected in 40 s ==", "0 failed", "0 errors, 0 skipped", "37 of 37 pass", "PASS  live: no twin: refused", "err=None", "K1: 214 of 1748 cells within 0.1 of the line", "planted fault caught: neg_x")
  ok("lines a healthy log holds do not refuse it", all(one("k4/R-S1", **write("bad.log", f"{x}\n{line('k4/R-S1')}\n")) == [] for x in fine))
  ok("the suite's log: a foreign line among its last ones, or a closing line twice, refuses", all(len([p for p in ask(dict(stamp, v6_sections={k: dict(x, **(e if k in suite else {})) for k, x in S.items()}))]) >= 1 for e in
     (write("s1.log", "".join(line(k) + "\n" for k in suite[:9]) + "note\n" + "".join(line(k) + "\n" for k in suite[9:])), write("s2.log", "".join(line(k) + "\n" for k in [*suite, suite[3]])))))
  ok("nothing is fixed yet: the gate as it stands refuses every row", len(G.problems(stamp, IM["R-S1"], d, checks={}, decisions=P("words.json"))) == len(rows))

  # the three rows that never pass
  ok("a standing row never passes, its log closed like a pass or not", all(named(one(k, result="pass"), k) and log(k, line(k).replace(G.STANDING[sec(k)], "closed") + "\n", result="pass") for k in stand))
  ok("a standing row's log may name its failing cells", all(one(k, **write("bad.log", f"FAIL  11 cells\n{line(k)}\n")) == [] for k in stand))
  for n, x in (("no word", None), ("another image", dict(image_sha256=OTHER)), ("no words", dict(owner_words=" ")), ("no date", dict(date="")), ("not accepted", dict(decision="rejected"))):
    ok(f"PLANTED, the owner's record: {n}", all(named(one(k, w={a: (b if a != sec(k) else b | x) for a, b in words.items() if a != sec(k) or x is not None}), k) for k in stand))
  ok("the owner's words in the stamp instead of his record", all(named(one(k, w={a: b for a, b in words.items() if a != sec(k)}, owner_words="ok with me", date="2026-12-30"), k) for k in stand))
  ok("the owner's word on a row that has to pass changes nothing", named(one("k4/R-S1", w=dict(words, k4=words["stability_floor_from_60"]), result="known_fail"), "k4/R-S1"))
  ok("no record of the owner at all", len(G.problems(stamp, IM["R-S1"], d, checks=N, decisions=P("none.json"))) == len(stand))

  # logs
  ok("all suite rows on a log with the last one's line alone", len([p for p in ask(dict(stamp, v6_sections={k: dict(x, **(write("short.log", line(suite[-1]) + "\n") if k in suite else {})) for k, x in S.items()}))]) == len(suite) - 1)
  ok("another section on the suite's log, with its own line in it", (lambda e: named([p for p in ask(dict(stamp, v6_sections={k: dict(x, **(e if k in suite or k == "faults6/R-S1" else {})) for k, x in S.items()}))], "faults6/R-S1"))(write("both.log", "".join(line(k) + "\n" for k in ["faults6/R-S1", *suite]))))
  two = write("two.log", line("faults6/R-S1") + "\n" + line("k4/R-S1") + "\n")
  ok("one log for two sections, both lines in it", any("the same log" in p for p in ask(dict(stamp, v6_sections={k: dict(x, **(two if k in ("faults6/R-S1", "k4/R-S1") else {})) for k, x in S.items()}))))

  # the stamp as a whole
  ok("another image is to be flashed", any("not this one" in p for p in ask(stamp, "e" * 64)))
  ok("V5.3's kind of stamp, an empty one, none", all(p and "names no sections" in p[0] for p in map(ask, ({"proofs": [{"id": "wp8.1-stock-identity", "result": "pass"}]}, {}, None, {"v6_sections": {}, "v6_images": []}))))
  s = copy.deepcopy(stamp)
  s["v6_sections"]["made_up/R-S1"] = S[rows[0]]
  ok("a section nobody knows", any("not a section" in p for p in ask(s)))
  ok("fixtures and release image have to be three images", all(any("v6_images has to name" in p for p in ask(dict(stamp, v6_images=v))) for v in (dict(IM, **{"K-S0": IM["R-S0"]}), {"R-S1": IM["R-S1"]}, dict(IM, **{"K-S0": None}), dict(IM, more=OTHER))))
bad = [n for n, x in R if not x]
for n in bad:
  print("FAIL ", n)
print(f"{len(R) - len(bad)} of {len(R)} pass")
sys.exit(bool(bad))
