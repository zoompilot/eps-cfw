"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

image_register.py, and the builder's own place where it asks (build_image.Build.emit), on made-up images and a register of the test's own.  python3 test_v6_register.py
"""
import contextlib
import hashlib
import io
import json
import os
import sys
import tempfile
import types
from multiprocessing import get_context

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import image_register as V  # noqa: E402

R = []
sha = lambda b: hashlib.sha256(b).hexdigest()      # noqa: E731


def ok(n, x):
  R.append((n, bool(x)))


def said(fn, *a, **k):
  try:
    return fn(*a, **k)
  except V.RegisterError as e:
    return str(e)


def one(a):
  return said(V.claim, *a)


if __name__ == "__main__":
  real = os.path.getsize(V.REGISTER) if os.path.exists(V.REGISTER) else None
  with tempfile.TemporaryDirectory() as d:
    g, a, b = os.path.join(d, "r.jsonl"), sha(b"image"), sha(b"image with one byte of code changed")
    say = lambda im: V.check(g, im)      # noqa: E731
    p, q = os.path.join(d, "a.bin"), os.path.join(d, "b.bin")
    open(p, "wb").write(b"image")
    open(q, "wb").write(b"image with one byte of code changed")
    ok("a car image without a register: refused, nothing made", "is not there" in said(V.claim, g, 0x16, 0x1234, a, "CAR", "R-S1") and not os.path.exists(g))
    ok("the first image is entered", V.claim(g, 0x16, 0x1234, a, "TEST", "R-S1") is None and len(V.rows(g)) == 1 and say(p).startswith("CAL_ID PASS: 1 of 1 "))
    ok("PLANTED: the same calibration, one byte of code changed: refused for a test and for a car, nothing entered", all("could not tell this image from " + a[:12] in said(V.claim, g, 0x16, 0x1234, b, k, "R-S1") for k in ("TEST", "CAR")) and len(V.rows(g)) == 1)
    ok("the same image again, then for a car: allowed", V.claim(g, 0x16, 0x1234, a, "TEST", "R-S1") is None and len(V.rows(g)) == 1 and V.claim(g, 0x16, 0x1234, a, "CAR", "R-S1") is None and len(V.rows(g)) == 2 and say(p).startswith("CAL_ID PASS"))
    ok("with another number in the calibration it is another image", V.claim(g, 0x16, 0x1235, b, "TEST", "R-S1") is None and say(q).startswith("CAL_ID PASS: 3 of 3 "))
    m = sha(b"mutant")
    ok("a mutant is entered and never in the way", V.claim(g, 0x16, 0x1234, m, "MUTANT", "R-S1", "limit off") is None and V.claim(g, 0x16, 0x1234, a, "CAR", "R-S1") is None and say(p).startswith("CAL_ID PASS"))
    open(os.path.join(d, "m.bin"), "wb").write(b"mutant")
    ok("a mutant is no image for the proof, one that nobody entered neither", "only as a mutant" in say(os.path.join(d, "m.bin")) and "not in the register" in say(__file__))
    ok("another build number is another pair", V.claim(g, 0x15, 0x1234, sha(b"v53"), "TEST", "x") is None)
    with open(g, "a") as f:
      f.write(json.dumps(dict(build=0x16, cal_id=0x1234, image_sha256=b, kind="TEST", cal="by hand", time="t")) + "\n")
    ok("PLANTED: a clash written into the register by another way: the check finds it for both images", all("looks like" in say(x) for x in (p, q)))
    for n, t in (("half a line", '{"build": 22, "cal'), ("another build than a number", json.dumps(dict(build="0x16", cal_id=1, image_sha256=a, kind="TEST", cal="", time=""))), ("a short sum", json.dumps(dict(build=22, cal_id=1, image_sha256="ab", kind="TEST", cal="", time="")))):
      h = os.path.join(d, n + ".jsonl")
      open(h, "w").write(t + "\n")
      ok(f"a register with {n}: nothing is built", "is no entry" in said(V.claim, h, 0x16, 1, a, "TEST", "x"))
    ok("PLANTED: CAL_ID 0x6222, known to earlier host versions: refused for a test and for a car, not for a mutant or another build", all("is taken" in said(V.claim, g, 0x16, 0x6222, sha(b"t"), k, "R-S1") for k in ("TEST", "CAR"))
       and V.claim(os.path.join(d, "o.jsonl"), 0x16, 0x6222, sha(b"t"), "MUTANT", "x", "y") is None and V.claim(os.path.join(d, "o.jsonl"), 0x15, 0x6222, sha(b"t"), "TEST", "x") is None)
    o6 = os.path.join(d, "old6222.jsonl")
    open(o6, "w").write(json.dumps(dict(build=0x16, cal_id=0x6222, image_sha256=a, kind="TEST", cal="x", time="t")) + "\n")
    ok("  and an older image with it, entered by the scan, does not pass the check", "taken" in V.check(o6, p))
    h = os.path.join(d, "two.jsonl")
    with get_context("spawn").Pool(8) as P:
      o = P.map(one, [(h, 0x16, 7, sha(b"%d" % i), "TEST", "x") for i in range(24)])
    ok("PLANTED: 24 different images of one pair at the same moment: one is entered", sum(x is None for x in o) == 1 and len(V.rows(h)) == 1)
    # ---- the builder's own place
    import build_image as B
    w = os.path.join(d, "out")

    def emit(img, for_car=False, mutant="", rev6=True, reg=h):
      s = types.SimpleNamespace(img=img, a=types.SimpleNamespace(for_car=for_car, cal="R-S1", out=w, mutant=mutant, image_register=reg), rev6=rev6, cal_id=0x42, C=types.SimpleNamespace(BUILD_ID=0x16), car_gate=lambda x: None,
                                map_text=lambda x: "", cal_text=lambda x: "", report_text=lambda *x: "", diff_json=lambda *x: {})
      n = len(os.listdir(w)) if os.path.isdir(w) else 0
      try:
        B.Build.emit(s)
      except B.BuildError as e:
        return str(e), len(os.listdir(w)) - n if os.path.isdir(w) else 0
      return None, len(os.listdir(w)) - n
    ok("the builder writes the first image", emit(b"one") == (None, 6))
    x = emit(b"two")
    ok("PLANTED in the builder: the same CAL_ID with other bytes: refused, no file written, for a car neither", "CAL_ID: openpilot could not tell" in (x[0] or "") and x[1] == 0 and "could not tell" in (emit(b"two", for_car=True)[0] or ""))
    ok("the builder: a mutant with its reason is written, V5.3 builds do not ask", emit(b"two", mutant="gain off")[0] is None and emit(b"three", rev6=False)[0] is None)
    with contextlib.redirect_stderr(io.StringIO()) as e:
      try:
        B.parse_args(["--v6", "--cave-dir", "x", "--cal", "R-S1", "--out", "x", "--for-car", "--mutant", "x"])
        z = False
      except SystemExit:
        z = "never for a car" in e.getvalue()
    ok("--mutant with --for-car is refused", z)
  ok("the real register is untouched", real == (os.path.getsize(V.REGISTER) if os.path.exists(V.REGISTER) else None))
  bad = [n for n, x in R if not x]
  for n in bad:
    print("FAIL ", n)
  print(f"{len(R) - len(bad)} of {len(R)} pass")
  sys.exit(bool(bad))
