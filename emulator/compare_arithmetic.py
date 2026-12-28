#!/usr/bin/env python3
"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The compiled integer helpers against the reference model's: the edges of their range crossed with each other, then random values. The copies
without loops in the other code regions are held to the same results. Exit 1 on any difference.

  compare_arithmetic.py [OUTDIR [CASES]] [--plant]     CASES: random values per helper (default 10000)
    OUTDIR   a build of firmware/build.sh (default firmware/out/cave)
    --plant  the reference's results are one too high; every helper has to be reported
"""
import argparse
import os
import random
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import pair as P  # noqa: E402
from pair import A, C, E  # noqa: E402

MAX, MIN = (1 << 31) - 1, -(1 << 31)
EDGES = sorted({x for k in range(32) for x in ((1 << k) - 1, 1 << k, (1 << k) + 1, -(1 << k) - 1, -(1 << k), 1 - (1 << k)) if MIN <= x <= MAX})
DIVIDENDS = sorted({x for k in (0, 1, 15, 16, 23, 24) for x in ((1 << k) - 1, 1 << k, (1 << k) + 1) if x < 1 << 24})


def cases(R, n):
  """(helper, arguments, the reference's result)"""
  def word():                                      # 0 to 31 random bits, either sign
    return R.choice((-1, 1)) * R.getrandbits(R.randrange(32))
  shifts = [("mul_shr0", 0), ("mul_shr8", 8), ("mul_shr14", 14), ("mul_shr16", 16), ("mul_shr16_v53", 16)]
  for x, k in [(x, k) for x in EDGES for k in range(32)] + [(word(), R.randrange(32)) for _ in range(n)]:
    yield "rtz", (x, k), A.rtz(x, k)
  for name, k in shifts:
    for a, b in [(a, b) for a in EDGES for b in EDGES[::7]] + [(word(), word()) for _ in range(n)]:
      yield name, (a, b), A.mul_shr(a, b, k)
  for x, m in [(x, m) for x in EDGES for m in (0, 1, 2047, 32767, MAX)] + [(word(), abs(word())) for _ in range(n)]:
    yield "ssat", (x, m), A.ssat(x, m)
    yield "iabs", (x, m), A.iabs(x, m)
  for g in range(1, 32768):
    yield "recip24", (g,), A.recip24(g)
  pairs = [(a, b) for a in DIVIDENDS for b in DIVIDENDS[1:] + [1 << 24]]
  pairs += [(R.getrandbits(R.randrange(25)), 1 + R.getrandbits(R.randrange(24))) for _ in range(n)]
  # udiv24_v6 multiplies instead when the divisor is 358, the one it is called with
  pairs += [(358 * q + d, 358) for q in R.sample(range(1, (1 << 24) // 358), n // 2) for d in (-1, 0)]
  for a, b in pairs:
    yield "udiv24", (a, b), A.udiv24(a, b)
    yield "udiv24_v6", (a, b), A.udiv24(a, b)


def main():
  ap = argparse.ArgumentParser(usage=__doc__.split("\n\n")[2].strip())
  ap.add_argument("outdir", nargs="?", default=P.CAVE_DIR)
  ap.add_argument("cases", type=int, nargs="?", default=10000)
  ap.add_argument("--plant", action="store_true")
  x = ap.parse_args()
  emu, R = P.Build(x.outdir).cpu(), random.Random(1)
  tried, wrong = {}, {}

  def compare(name, args, want):
    got = emu.call(name, *args)
    tried[name] = tried.get(name, 0) + 1
    if got != E.s32(want + x.plant):
      wrong.setdefault(name, []).append((args, got, want))
  for name, args, want in cases(R, x.cases):
    compare(name, args, want)
  for _ in range(x.cases):                         # the checksum of our two frames, over 7 bytes in RAM
    data, addr = R.randbytes(7), R.choice((C.ADDR_FB_FAST, C.ADDR_FB_SLOW, R.randrange(0x800)))
    emu.wr_bytes(E.SCRATCH, data)
    compare("tx_checksum", (addr, E.SCRATCH), A.tx_checksum(addr, data))
  for name, rows in wrong.items():
    print(f"  {name}: {len(rows)} different, first: arguments {rows[0][0]} give {rows[0][1]}, want {rows[0][2]}")
  print(f"compare_arithmetic: {tried}, {sum(map(len, wrong.values()))} different in {len(wrong)} of {len(tried)} helpers  {'FAIL' if wrong else 'PASS'}")
  return int(bool(wrong))


if __name__ == "__main__":
  sys.exit(main())
