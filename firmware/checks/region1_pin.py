"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Region 1 may not change without somebody noticing. It is the code of an earlier version, and new behaviour goes into
regions 2 to 4 instead (src/cave.h). Two things in it differ from that version:
  - tk_count, 22 bytes: the older one was compiled wrongly (checks/smin_hazard.c);
  - one number of TC_BAND_T, the band of the tracking check at 80 km/h: 400 instead of 320.
With both put back, region 1 has to be the older version byte for byte.

If you change region 1 on purpose, for instance for a test build, or use another compiler, the check refuses the build
and prints the two new hashes. Put them into REGION1_SHA256 and REFERENCE_SHA256 below, and into the constants with the
same values in builder/, which makes the same comparison when it builds an image.

usage: python3 -I region1_pin.py OUTDIR     writes cave_v52ref.bin, the older region 1, for the image builder
"""
import hashlib
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from build_output import Build, Elf, Refused, need  # noqa: E402

# region 1 before the call literals are changed, with 320 put back
REGION1_SHA256 = "d3fe584283a1d9ce6fddef73a88a82345e6070b71caf3b2287ca874afda83a94"
# the older version: also with its own tk_count
REFERENCE_SHA256 = "b83708f0b3c2ed3b719a09adf31cee452c27578f6fddece04eccf8f2572acc96"
BAND_AT_80, OLD_BAND_AT_80 = 400, 320        # A
ORG = 0x4BB00


def older_region1(build):
  """(region 1 with the older band, the same with the older tk_count too), from this build's cave_v52.bin."""
  r1, syms = build.read("cave_v52.bin"), build.symbols("cave_r1.nm")
  band = syms["_TC_BAND_T"] + 4 * 4 - ORG                    # the fifth of six speeds
  got = int.from_bytes(r1[band:band + 4], "big")
  need(got == BAND_AT_80, f"TC_BAND_T's value at 80 km/h is {got}, want {BAND_AT_80}")
  with_band = r1[:band] + OLD_BAND_AT_80.to_bytes(4, "big") + r1[band + 4:]
  older = Elf(build.path("smin_hazard.o")).image(".text")
  at = syms["_tk_count"] - ORG
  room = min(a for a in syms.values() if a > syms["_tk_count"]) - ORG - at
  need(len(older) == room,
       f"tk_count takes {room} bytes, the older one {len(older)}: the functions after it have moved")
  return with_band, with_band[:at] + older + with_band[at + room:]


def region1_is_pinned(build):
  """Region 1 differs from the version it is based on in tk_count and in one number, and nowhere else."""
  with_band, reference = older_region1(build)
  sha = [hashlib.sha256(b).hexdigest() for b in (with_band, reference)]
  need(sha == [REGION1_SHA256, REFERENCE_SHA256],
       f"region 1 (controller.c, arith.c, engage_seed.c, entry_*.S) is not the pinned code. If that is on purpose, set "
       f"REGION1_SHA256 = {sha[0]} and REFERENCE_SHA256 = {sha[1]} in checks/region1_pin.py and in builder/")
  need(build.read("cave_v52ref.bin") == reference, "cave_v52ref.bin is not the older region 1")
  changed = sum(a != b for a, b in zip(with_band, reference))
  need(changed == 22, f"tk_count differs from the older one in {changed} bytes, want 22")
  return "the pinned code, but for tk_count (22 bytes) and one limit"


if __name__ == "__main__":
  build = Build(sys.argv[1])
  try:
    older = older_region1(build)[1]
  except Refused as e:
    sys.exit(f"REFUSED: {e}")
  with open(build.path("cave_v52ref.bin"), "wb") as f:
    f.write(older)
