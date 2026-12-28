#!/usr/bin/env python3
"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Says which of the inputs in env.sh are set and right.

  setup_check.py             all of them; exit 1 if something needed for a build or the tests is missing or wrong
  setup_check.py NAME ...    only these (python, image, compiler, emulator, dumps): prints what is wrong with them, exit 1 if anything is
"""
import hashlib
import importlib.util
import os
import subprocess
import sys

STOCK_SHA256 = "a7cb3861d8477bf17005695272feeb0a875b9ddba7be82d2e68b6358f7d6528c"
GCC, BINUTILS, EMULATOR = "15.2.0", "2.45.1", "ead92b4"
DRIVE = "cx5_0.pkl"


def first_line(*cmd):
  try:
    return subprocess.run(cmd, capture_output=True, text=True, check=True).stdout.partition("\n")[0]
  except (OSError, subprocess.CalledProcessError):
    return ""


def path(name, kind=os.path.isfile):
  """(the path in this variable, what is wrong with it)"""
  p = os.environ.get(name)
  if not p:
    return p, f"{name} is not set"
  return p, None if kind(p) else f"{name}: there is no {'file' if kind is os.path.isfile else 'folder'} {p}"


def python():
  modules = (("pytest", "pytest"), ("pytest-xdist", "xdist"), ("numpy", "numpy"))
  missing = [name for name, module in modules if not importlib.util.find_spec(module)]
  return f"python3 -m pip install {' '.join(missing)}" if missing else None


def image():
  p, bad = path("EPS_STOCK_IMAGE")
  if bad:
    return bad
  with open(p, "rb") as f:
    got = hashlib.sha256(f.read()).hexdigest()
  return None if got == STOCK_SHA256 else f"EPS_STOCK_IMAGE is not the stock image KSD5-3210X-C-00: sha256 {got}, not {STOCK_SHA256}"


def compiler():
  p, bad = path("SH_TC", os.path.isdir)
  if bad:
    return bad
  for tool, want in (("gcc", GCC), ("ld", BINUTILS)):
    got = first_line(f"{p}/bin/sh-elf-{tool}", "--version")
    if not got:
      return f"SH_TC: bin/sh-elf-{tool} does not run"
    if want not in got:
      return f"SH_TC: sh-elf-{tool} is \"{got}\", this code is built with {want}"
  return None


def emulator():
  p, bad = path("SH2A_EMU", os.path.isdir)
  if bad:
    return bad
  if not os.path.isfile(os.path.join(p, "sh2a.py")):
    return "SH2A_EMU has to be the folder sh2a_emu inside sh2a-eps-emu"
  got = first_line("git", "-C", p, "rev-parse", "HEAD")
  return None if got.startswith(EMULATOR) or not got else f"SH2A_EMU is at commit {got[:7]}, this code is tested with {EMULATOR}"


def dumps():
  drives, bad = path("EPS_DRIVES_DIR", os.path.isdir)
  if not bad and not os.path.isfile(os.path.join(drives, DRIVE)):
    bad = f"EPS_DRIVES_DIR has no {DRIVE}"
  return "; ".join(b for b in (path("EPS_STOCK_SRAM")[1], path("EPS_STOCK_EEPROM")[1], bad) if b) or None


NEEDED = {
  "python": (python, "Python packages"),
  "image": (image, "your stock image"),
  "compiler": (compiler, f"sh-elf gcc {GCC} and binutils {BINUTILS}"),
  "emulator": (emulator, "the SH-2A emulator"),
}
FOR_BOOT = {"dumps": (dumps, "RAM and data flash dumps and a recorded drive, only for make test-boot")}
SECOND_OPINIONS = {
  "EPS_CAPSTONE_PY": "a Python with capstone",
  "EPS_LISTING": "your disassembly of the stock image",
  "EPS_DATAREFS": "your list of its data references",
  "EPS_FIX_CHECKSUMS": "another checksum tool",
}


def main(names):
  every = {**NEEDED, **FOR_BOOT}
  if names:
    unknown = sorted(set(names) - set(every))
    if unknown:
      sys.exit(f"setup_check: no input called {', '.join(unknown)}")
    wrong = [w for w in (every[n][0]() for n in names) if w]
    if wrong:
      print("; ".join(wrong))
    return int(bool(wrong))
  failed = []
  for name, (check, what) in every.items():
    wrong = check()
    failed += [name] if wrong and name in NEEDED else []
    print(f"{'ok      ' if not wrong else 'MISSING ' if name in NEEDED else 'optional'} {what}{': ' + wrong if wrong else ''}")
  for var, what in SECOND_OPINIONS.items():
    wrong = path(var)[1]
    print(f"{'optional' if wrong else 'ok      '} {what}, for a second opinion in the builder{': ' + wrong if wrong else ''}")
  print(f"make test-spec: {'install the Python packages first' if 'python' in failed else 'ready'}")
  print("make image and the other tests: "
        + ("not yet. Copy env.example.sh to env.sh and fill in what is missing" if failed else "ready"))
  return 0


if __name__ == "__main__":
  sys.exit(main(sys.argv[1:]))
