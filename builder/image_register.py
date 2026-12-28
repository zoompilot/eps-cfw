"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Two images that openpilot cannot tell apart . openpilot knows an EPS by its build number and CAL_ID, and CAL_ID is a 16-bit checksum over the calibration
alone: the same calibration with other code, or with another ROM table, looks the same. So every V6 image that is built is entered here, and one with a known pair of build and CAL_ID is only
written if it is the same image, byte for byte. That also refuses two calibrations that happen to have the same checksum.
A mutant of the proof has the release's calibration on purpose: it is entered as one, never for a car, and never in the way of the image it was made from.
  image_register.py check IMAGE.bin [--register FILE]      is this image entered, and the only one of its pair? Exit 0 only with "CAL_ID PASS: ..."
  image_register.py scan FOLDER ... [--register FILE]      enters images that were built before (by the .diff.json beside each)
"""
import contextlib
import fcntl
import hashlib
import json
import os
import re
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
REGISTER = os.path.join(HERE, "image_register.jsonl")
KEYS = ("build", "cal_id", "image_sha256", "kind", "cal", "time")
KINDS = ("CAR", "TEST", "MUTANT")
# numbers no V6 image may have, whatever the register says: other software knows them already
TAKEN = {0x6222: "earlier local versions of the host software know it as another V6"}


class RegisterError(Exception):
  pass


def rows(path):
  out = []
  if os.path.exists(path):
    for n, t in enumerate(open(path), 1):
      try:
        r = json.loads(t)
        assert set(KEYS) <= set(r) and type(r["build"]) is int and type(r["cal_id"]) is int and 0 <= r["cal_id"] <= 0xFFFF and re.fullmatch(r"[0-9a-f]{64}", r["image_sha256"]) and r["kind"] in KINDS
      except (ValueError, TypeError, AssertionError):
        raise RegisterError(f"{path}: line {n} is no entry. Nothing is built until somebody has looked at it") from None
      out.append(r)
  return out


def clash(R, build, cal_id, image_sha256):
  """the first image that looks the same to openpilot and is another one; mutants do not count"""
  return next((r for r in R if r["kind"] != "MUTANT" and (r["build"], r["cal_id"]) == (build, cal_id) and r["image_sha256"] != image_sha256), None)


@contextlib.contextmanager
def locked(path):
  with open(path + ".lock", "a") as f:
    fcntl.flock(f, fcntl.LOCK_EX)
    yield


def claim(path, build, cal_id, image_sha256, kind, cal, note=""):
  """before an image is written: refused, or entered. Two builds at the same moment wait for each other"""
  if kind not in KINDS:
    raise RegisterError(f"{kind!r} is no kind of image")
  if kind == "CAR" and not os.path.isfile(path):
    raise RegisterError(f"the register of all images is not there ({path}): no car image without it")
  if build == 0x16 and cal_id in TAKEN and kind != "MUTANT":
    raise RegisterError(f"CAL_ID {cal_id:#06x} is taken: {TAKEN[cal_id]}. The calibration needs another number")
  with locked(path):
    R = rows(path)
    c = None if kind == "MUTANT" else clash(R, build, cal_id, image_sha256)
    if c:
      raise RegisterError(f"openpilot could not tell this image from {c['image_sha256'][:12]} ({c['kind']}, {c['cal']}, {c['time']}): the same build {build:#04x} and CAL_ID {cal_id:#06x}, other bytes. "
                          "The calibration needs another number (the image number in cal6)")
    if not any(r["image_sha256"] == image_sha256 and r["kind"] == kind for r in R):
      with open(path, "a") as f:
        f.write(json.dumps(dict(build=build, cal_id=cal_id, image_sha256=image_sha256, kind=kind, cal=cal, time=time.strftime("%Y-%m-%d %H:%M:%S"), **({"note": note} if note else {}))) + "\n")
        f.flush()
        os.fsync(f.fileno())


def check(path, image):
  h = hashlib.sha256(open(image, "rb").read()).hexdigest()
  R = rows(path)
  mine = [r for r in R if r["image_sha256"] == h]
  if not mine or all(r["kind"] == "MUTANT" for r in mine):
    return f"CAL_ID NOT PASSED: image {h} is not in the register{', or only as a mutant' if mine else ''}"
  if len({(r["build"], r["cal_id"]) for r in mine}) > 1:
    return f"CAL_ID NOT PASSED: image {h} stands in the register with more than one build or CAL_ID, it looks like another one"
  if mine[0]["build"] == 0x16 and mine[0]["cal_id"] in TAKEN:
    return f"CAL_ID NOT PASSED: image {h} has CAL_ID {mine[0]['cal_id']:#06x}, taken: {TAKEN[mine[0]['cal_id']]}"
  c = clash(R, mine[0]["build"], mine[0]["cal_id"], h)
  if c:
    return f"CAL_ID NOT PASSED: image {h} looks like {c['image_sha256'][:12]} to openpilot (build {c['build']:#04x}, CAL_ID {c['cal_id']:#06x})"
  return f"CAL_ID PASS: {len(R)} of {len(R)} images looked at, none like image {h}, build {mine[0]['build']:#04x}, CAL_ID {mine[0]['cal_id']:#06x}"


def scan(path, folders):
  """images from before the register, as they are: pairs that are not unique among them are said, not refused"""
  new = odd = 0
  with locked(path):
    R = rows(path)
    for d in folders:
      for root, _, fs in os.walk(d):
        for f in sorted(fs):
          if not f.endswith(".diff.json") or f.startswith("._"):
            continue
          p, b = os.path.join(root, f), os.path.join(root, f[:-10] + ".bin")
          try:
            j = json.load(open(p))
            h = hashlib.sha256(open(b, "rb").read()).hexdigest()
            build, cid = int(re.search(r"_b([0-9a-f]{2})_", f)[1], 16), j["cal"]["cal_id"]
            cid = int(cid, 0) if isinstance(cid, str) else cid
          except (OSError, ValueError, KeyError, TypeError):
            odd += 1
            print(f"not read: {b}")
            continue
          if build != 0x16 or any(r["image_sha256"] == h for r in R):
            continue
          R.append(dict(build=build, cal_id=cid, image_sha256=h, kind="TEST", cal=j["cal"]["name"], time=time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(os.path.getmtime(b))), note="built before the register"))
          new += 1
          with open(path, "a") as g:
            g.write(json.dumps(R[-1]) + "\n")
  P = {}
  for r in R:
    P.setdefault((r["build"], r["cal_id"]), set()).add(r["image_sha256"])
  print(f"{new} entered, {odd} not read; {len(R)} in all; pairs with more than one image: {[(f'{b:#04x}', f'{c:#06x}', len(s)) for (b, c), s in P.items() if len(s) > 1]}")


def main(a):
  reg = a[a.index("--register") + 1] if "--register" in a else REGISTER
  a = [x for i, x in enumerate(a) if x != "--register" and (i == 0 or a[i - 1] != "--register")]
  try:
    if len(a) == 2 and a[0] == "check":
      t = check(reg, a[1])
      print(t)
      return int(not t.startswith("CAL_ID PASS"))
    if len(a) > 1 and a[0] == "scan":
      return scan(reg, a[1:])
  except RegisterError as e:
    print(f"CAL_ID NOT PASSED: {e}")
    return 1
  raise SystemExit(__doc__)


if __name__ == "__main__":
  sys.exit(main(sys.argv[1:]))
