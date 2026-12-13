"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

WP8 proof suite, amendment M2 (2026-12-08): ticks.py's random corpora on ONE calibration, the one inside an image.
ticks.py (imported from the cwd, the harness directory; not edited) draws its random, random22 and random24 sequences
over module-level calibration tables (ticks.CALS, ticks.CALS22, gen24.cals()). This wrapper replaces those tables by
{"image": the calibration block read from IMAGE at consts.CAL_ADDR} and runs ticks.main() with the argv given after
"--". Everything else (goldens, the reference, the comparison, the exit code: 1 = some mismatch) is ticks.py's.

usage: python3 ticks_imgcal.py IMAGE -- OUTDIR [ticks.py options]
"""
import os
import sys

sys.dont_write_bytecode = True


def main():
  i = sys.argv.index("--")
  img = sys.argv[1]
  sys.path.insert(0, os.getcwd())
  import ticks
  import gen24
  C = ticks.C
  image = open(img, "rb").read()
  blob = image[C.CAL_ADDR:C.CAL_ADDR + C.CAL_LENGTH]
  if len(blob) != C.CAL_LENGTH or sum(int.from_bytes(blob[k:k + 2], "big") for k in range(0, len(blob) - 1, 2)) & 0xFFFF:
    raise SystemExit(f"{img}: no valid calibration block at {C.CAL_ADDR:#x} (length or u16 sum)")
  ticks.CALS = {"image": blob}
  ticks.CALS22 = {"image": blob}
  gen24.cals = lambda: {"image": blob}
  print(f"ticks_imgcal: calibration tables replaced by the image's calibration ({len(blob)} B at {C.CAL_ADDR:#x}, "
        f"from {os.path.basename(img)})", flush=True)
  sys.argv = ["ticks.py"] + sys.argv[i + 1:]
  ticks.main()


if __name__ == "__main__":
  main()
