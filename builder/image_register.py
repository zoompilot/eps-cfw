#!/usr/bin/env python3
"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Keeps openpilot able to tell images apart. openpilot knows an EPS by its build number and its calibration id. That id is a
16-bit checksum over the calibration alone, so the same calibration with other code, or two calibrations that happen to have
the same checksum, would look the same. Every image that is built is therefore entered in image_register.jsonl. An image
whose pair of numbers is already there is only written if it is the same image, byte for byte.

An image broken on purpose for a test (a "mutant") has the release's calibration. It is entered as a mutant, is never for a
car, and does not block the image it was made from.

  image_register.py check IMAGE.bin [--register FILE]     exit 0 only if the image is entered and no other looks like it
  image_register.py scan FOLDER ... [--register FILE]     enter images built elsewhere, from the .diff.json beside each
"""
import argparse
import contextlib
import fcntl
import hashlib
import json
import os
import re
import sys
import time

REGISTER = os.path.join(os.path.dirname(os.path.abspath(__file__)), "image_register.jsonl")
KEYS = ("build", "cal_id", "image_sha256", "kind", "cal", "time")
KINDS = ("CAR", "TEST", "MUTANT")
BUILD = 0x16                                  # the build number of this firmware
# calibration ids this build must not use: other software knows them already
TAKEN = {0x6222: "earlier local versions of the host software know it as another image"}
TIME = "%Y-%m-%d %H:%M:%S"


class RegisterError(Exception):
  pass


def is_entry(r):
  return (isinstance(r, dict) and set(KEYS) <= set(r) and type(r["build"]) is int and type(r["cal_id"]) is int
          and 0 <= r["cal_id"] <= 0xFFFF and isinstance(r["image_sha256"], str)
          and re.fullmatch(r"[0-9a-f]{64}", r["image_sha256"]) is not None and r["kind"] in KINDS)


def rows(path):
  out = []
  if os.path.exists(path):
    with open(path) as f:
      for n, line in enumerate(f, 1):
        try:
          r = json.loads(line)
        except ValueError:
          r = None
        if not is_entry(r):
          raise RegisterError(f"{path}: line {n} is no entry. Nothing is built until it is repaired")
        out.append(r)
  return out


def clash(entries, build, cal_id, image_sha256):
  """The first other image with the same two numbers. Mutants do not count."""
  return next((r for r in entries if r["kind"] != "MUTANT" and (r["build"], r["cal_id"]) == (build, cal_id)
               and r["image_sha256"] != image_sha256), None)


@contextlib.contextmanager
def locked(path):
  with open(path + ".lock", "a") as f:
    fcntl.flock(f, fcntl.LOCK_EX)
    yield


def append(path, entry):
  with open(path, "a") as f:
    f.write(json.dumps(entry) + "\n")
    f.flush()
    os.fsync(f.fileno())


def claim(path, build, cal_id, image_sha256, kind, cal, note=""):
  """Called before an image is written: enter it, or raise RegisterError. Two builds at the same moment wait for each other."""
  if kind not in KINDS:
    raise RegisterError(f"{kind!r} is no kind of image")
  if kind == "CAR" and not os.path.isfile(path):
    raise RegisterError(f"the register of all images is missing ({path}): no car image without it")
  if build == BUILD and cal_id in TAKEN and kind != "MUTANT":
    raise RegisterError(f"CAL_ID {cal_id:#06x} is taken: {TAKEN[cal_id]}. The calibration needs another image number")
  with locked(path):
    entries = rows(path)
    other = None if kind == "MUTANT" else clash(entries, build, cal_id, image_sha256)
    if other:
      raise RegisterError(f"openpilot could not tell this image from {other['image_sha256'][:12]} ({other['kind']}, "
                          f"{other['cal']}, "
                          f"{other['time']}): the same build {build:#04x} and CAL_ID {cal_id:#06x}, "
                          f"other bytes. The calibration "
                          "needs another image number")
    if not any(r["image_sha256"] == image_sha256 and r["kind"] == kind for r in entries):
      append(path, {"build": build, "cal_id": cal_id, "image_sha256": image_sha256, "kind": kind, "cal": cal,
                    "time": time.strftime(TIME), **({"note": note} if note else {})})


def check(path, image):
  """(passed, text)."""
  with open(image, "rb") as f:
    h = hashlib.sha256(f.read()).hexdigest()
  entries = rows(path)
  mine = [r for r in entries if r["image_sha256"] == h]
  no = "CAL_ID NOT PASSED: image " + h
  if not mine or all(r["kind"] == "MUTANT" for r in mine):
    return False, f"{no} is not in the register{', or only as a mutant' if mine else ''}"
  if len({(r["build"], r["cal_id"]) for r in mine}) > 1:
    return False, f"{no} is entered with more than one build or CAL_ID"
  build, cal_id = mine[0]["build"], mine[0]["cal_id"]
  if build == BUILD and cal_id in TAKEN:
    return False, f"{no} has CAL_ID {cal_id:#06x}, taken: {TAKEN[cal_id]}"
  other = clash(entries, build, cal_id, h)
  if other:
    return False, f"{no} looks like {other['image_sha256'][:12]} to openpilot (build {build:#04x}, CAL_ID {cal_id:#06x})"
  return True, (f"CAL_ID PASS: image {h}, build {build:#04x}, CAL_ID {cal_id:#06x}, "
                f"is unlike the other entries ({len(entries)} in all)")


def scan(path, folders):
  """Enter images of this build that are not in the register yet. Pairs that are not unique are printed, not refused."""
  new = unread = 0
  with locked(path):
    entries = rows(path)
    for folder in folders:
      for root, _, files in os.walk(folder):
        for f in sorted(files):
          if not f.endswith(".diff.json") or f.startswith("._"):
            continue
          image = os.path.join(root, f[:-len(".diff.json")] + ".bin")
          try:
            with open(os.path.join(root, f)) as j, open(image, "rb") as b:
              cal, h = json.load(j)["cal"], hashlib.sha256(b.read()).hexdigest()
            build, cal_id = int(re.search(r"_b([0-9a-f]{2})_", f)[1], 16), cal["cal_id"]
            cal_id = int(cal_id, 0) if isinstance(cal_id, str) else cal_id
          except (OSError, ValueError, KeyError, TypeError):
            unread += 1
            print(f"not read: {image}")
            continue
          if build != BUILD or any(r["image_sha256"] == h for r in entries):
            continue
          entries.append({"build": build, "cal_id": cal_id, "image_sha256": h, "kind": "TEST", "cal": cal["name"],
                          "time": time.strftime(TIME, time.localtime(os.path.getmtime(image))),
                          "note": "entered by scan"})
          new += 1
          append(path, entries[-1])
  pairs = {}
  for r in entries:
    pairs.setdefault((r["build"], r["cal_id"]), set()).add(r["image_sha256"])
  double = [f"build {b:#04x} CAL_ID {c:#06x}: {len(s)} images" for (b, c), s in pairs.items() if len(s) > 1]
  print(f"{new} entered, {unread} not read, {len(entries)} in all; the same numbers twice: {double or 'none'}")


def main(argv=None):
  ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  ap.add_argument("command", choices=("check", "scan"))
  ap.add_argument("paths", nargs="+", metavar="IMAGE or FOLDER")
  ap.add_argument("--register", default=REGISTER)
  a = ap.parse_args(argv)
  if a.command == "check" and len(a.paths) != 1:
    ap.error("check takes one image")
  try:
    if a.command == "scan":
      return scan(a.register, a.paths) or 0
    passed, text = check(a.register, a.paths[0])
  except RegisterError as e:
    passed, text = False, f"CAL_ID NOT PASSED: {e}"
  print(text)
  return 0 if passed else 1


if __name__ == "__main__":
  sys.exit(main())
