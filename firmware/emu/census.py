"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

WP6 read-width check, emulated half: every RAM store the firmware makes to a word of the cave's snapshot (spec
SNAPSHOT / struct tick_in) and to 0xFFF8A87E, with writer PC and store size, over a whole drive (whole-RAM write
watch drained every 0.5 ms of virtual time). The static half is the listing (REPORT 9.4).

usage: python3 census.py IMG OUT.pkl [--seg PKL] [--dur S] [--m1 VARIANT]
Revision 2.5: also every word of the seed entry's snapshot (engage_seed.SEED_SNAPSHOT: the 0x211 bytes, DEB_CTR,
the main block's magic and permit pair among them), listed as "seed:" when not already a main snapshot word.
"""
import argparse
import collections
import os
import pickle
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import cavemu as E  # noqa: E402
from cavemu import A  # noqa: E402
import engage_seed as ES  # noqa: E402
import loop as L  # noqa: E402
import replay  # noqa: E402
from replay import F  # noqa: E402


def main():
  ap = argparse.ArgumentParser()
  ap.add_argument("img"); ap.add_argument("out")
  ap.add_argument("--seg", default=os.path.join(L.DRIVES, "279.pkl"))
  ap.add_argument("--dur", type=float, default=50)
  ap.add_argument("--m1", default=None)
  x = ap.parse_args()
  seg = os.path.basename(x.seg).replace(".pkl", "")
  if x.m1:
    L.install_m1(x.m1, L.STATE6_T[seg] + 1.0)
  a = replay.make_parser().parse_args([x.seg, "--target", "mazda-cx5", "--img", x.img, "--sram-init",
                                       L.SRAM, "--eeprom", L.EEPROM, "--start", "0",
                                       "--dur", str(x.dur)])
  b, m, can, tx, sens, d = replay.setup(a, [0x38AA4])
  ctx = collections.Counter()      # can_transmit calls: (caller PR, handle r4, SR.IMASK, SR.BL)

  def on_stop(bb, pc):
    s_ = bb.cpu.s
    ctx[(s_.pr, s_.r[4] & 0xFFFF, (s_.sr >> 4) & 0xF, (s_.sr >> 28) & 1)] += 1
    return True
  cpu = b.cpu
  watch = {}
  for addr, kind in A.SNAPSHOT:
    for i in range(A.SIZE[kind]):
      watch[addr + i] = (addr, kind)
  for addr, kind in ES.SEED_SNAPSHOT:                  # revision 2.5
    for i in range(A.SIZE[kind]):
      watch.setdefault(addr + i, (addr, "seed:" + kind))
  for i in range(2):
    watch[0xFFF8A87E + i] = (0xFFF8A87E, "u16 sender gate")
  seen = collections.defaultdict(collections.Counter)    # (addr, kind) -> Counter((pc, store addr, size))
  vals = collections.defaultdict(set)
  cpu.wwatch(E.RAM0, E.RAM0 + E.RAMN, 1 << 16)
  end = int((a.boot + a.dur) * F)
  over = 0
  while m.now() < end:
    r = b.run(10**12, min(end, m.now() + int(0.0005 * F)), on_stop=on_stop)
    w = cpu.wwatch_log()
    if len(w) >= (1 << 16):
      over += 1
    cpu.wwatch_clear()
    for pc, ad, n, v in w:
      for k in range(n):
        if ad + k in watch:
          key = watch[ad + k]
          seen[key][(pc, ad, n)] += 1
          if len(vals[key]) < 64:
            vals[key].add(v)
          break
    if r != "virtual-time budget reached":
      print("STOP", r)
      break
  res = {"seen": {k: dict(v) for k, v in seen.items()}, "vals": {k: sorted(v) for k, v in vals.items()},
         "overflow": over, "can_transmit_ctx": dict(ctx), "img": x.img, "seg": x.seg, "m1": x.m1}
  pickle.dump(res, open(x.out, "wb"))
  for (addr, kind), c in sorted(seen.items()):
    print(f"{addr:#010x} {kind:16s} " + " ".join(f"{pc:#x}:{ad - addr:+d}/{n}B" for (pc, ad, n) in sorted(c)))
  for (pr, h, im, bl), n in sorted(ctx.items()):
    print(f"can_transmit from PR {pr:#x} handle {h} IMASK {im} BL {bl}: {n} calls")
  missing = [f"{a:#x}" for a, k in A.SNAPSHOT if (a, k) not in seen]
  smiss = [f"{a:#x}" for a, k in ES.SEED_SNAPSHOT if (a, k) not in seen and (a, "seed:" + k) not in seen]
  print(f"census seed snapshot: never written: {smiss}")
  print(f"census: {len(seen)} words written, never written: {missing}, wwatch overflow {over}")


if __name__ == "__main__":
  main()
