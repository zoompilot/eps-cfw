#!/usr/bin/env python3
"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

V6: the last step of every call (write_permit_v6, with the output check, the way back after an end, and the camera-mode part), called
directly on the emulated core against the Python reference. compare_ticks.py can't reach these branches: there the law writes the
output cell after the damage.

usage: V6=1 EPS_SPEC_DIR=<spec> SH2A_EMU=... EPS_STOCK_IMAGE=... python3 compare_output_check.py OUTDIR [CASES]      OUTDIR: a V6 build of build.sh

Random states: the counters, the note of the pass before (the law's word, its complement, broken), release step 0, the limit word,
the request and damping cells, camera mode. Compared after each call: the whole state block, the output, request and damping cells, the
fade gain and the fault word. Exit 1 on any difference.
"""
import collections
import os
import random
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import cavemu as E  # noqa: E402
import pair as U  # noqa: E402
from cavemu import A, C  # noqa: E402

SB, FS, Q, W = C.STATE_BASE, C.STATE_FIELDS, C.Q16, C.WRONG_WIN
CELLS = ((C.SLOT, "s16"), (C.DAMP_CELL, "s16"), (C.RQ_CELL, "s16"), (C.FADE_GAIN, "s16"), (C.FAULT_WORD, "u16"))


def s32(w):
  return w - (1 << 32) if w >> 31 else w


def s16(v):
  return max(-32767, min(32767, int(v)))


def away(last):
  """the sign that makes |last| smaller when subtracted"""
  return 1 if last > 0 else -1


def case(R):
  """(state fields, {(address, kind): value}, the output word the law left, its mark) of one random call"""
  g = R.choice((344, 344, 344, R.randrange(300, 400), 128, 1024))
  lim6 = R.choice((345, 862, 1417, 1724, 1850, 1887))
  word = R.choice((lim6, lim6, lim6, 1887, 1400, 345, 0, 3000, R.randrange(1, 2209)))      # the factory's limit word
  dem = R.choice((0, R.randrange(-2500, 2501), R.randrange(-2500, 2501)))
  gains = [R.choice((Q, Q, Q, 0, R.randrange(Q + 1))) for _ in range(3)]
  steer = R.choice((1, 1, 1, 0))
  side = -1 if dem > 0 else 1
  most = (min(abs(dem), lim6) * min(gains) >> 16) * 1024 // g if steer else 0
  rel = R.choice((-(-8 * 1024 // g), -(-8 * 1024 // g), -(-9 * 1024 // g), 0, 1))           # the release step
  last = s16(R.choice((0, R.randrange(-7000, 7001), side * most, side * R.randrange(1, 6000), R.randrange(-30, 31))))
  slot = s16(R.choice((side * most + R.randrange(-2, 3), last - away(last) * (C.MON_LIM // g + R.randrange(-3, 3)), last,
                       last + R.randrange(-40, 41), R.randrange(-7000, 7001), 0, -last, last - away(last) * rel)))
  law = slot if R.random() < .6 else s16(R.choice((R.randrange(-7000, 7001), last, 0, side * most)))
  tag = R.random()                                                                          # how good the note of the last pass is
  lo = last & 0xFFFF if tag < .6 else ~last & 0xFFFF if tag < .92 else R.randrange(65536)
  cam, big = R.random() < .2, R.random() < .25
  rq = R.choice((0, 18, -18, C.RQ_LIM, C.RQ_LIM + 1, -C.RQ_LIM - 1, 2000, -6000)) if big or cam else 0
  dp = R.choice((0, C.RQ_LIM, -C.RQ_LIM - 1, 900, -3000)) if big or cam else 0
  st = dict(magic=C.STATE_MAGIC, cal_state=1, ref_latched=1, mode_class=0 if cam else 1, steering=0 if cam else steer, armed=1,
            fault=R.choice((0, 0, 0, 14, 15)), d_pre=dem, g_auth=gains[0], gl=gains[1], gh=gains[2], rl_rel_slot=rel,
            slot_consumed=law, mon_slot=law, fp_b=s32((last & 0xFFFF) << 16 | lo),
            rq_n=R.choice((0, C.RQ_ARM - 1, C.RQ_ARM, C.RQ_ARM)), v6f=1, ow_n=R.choice((0, 0, 1, W - 1, W)),
            rb_n=R.choice((0, 0, 1, W - 1, W)), lim6=lim6, lo6=R.choice((0, 1)))
  ram = {(C.SLOT, "s16"): slot, (C.DAMP_CELL, "s16"): dp, (C.RQ_CELL, "s16"): rq,
         (C.FADE_GAIN, "s16"): R.choice((1024, 1024, 600, 100)) if cam else 1024, (C.G_ADDR, "s16"): g,
         (C.FAULT_WORD, "u16"): R.choice((0, 0x0100)),
         (C.SPEED, "s16"): R.choice((0, 20, 40, 41, 80, 160, 219, 220, 221, 300)), (C.STOCK_LIM, "s16"): word}
  return st, ram, law, dict(cam=cam, steer=steer, rel=rel, broken=tag >= .92, under=steer and 1 <= word < lim6 and st["lo6"])


def main():
  out, n = sys.argv[1], int(sys.argv[2]) if len(sys.argv) > 2 else 60000
  if not getattr(C, "REV6", False):
    sys.exit("compare_output_check: needs the V6 spec (V6=1, EPS_SPEC_DIR=spec)")
  blk, c53, c6 = C.v6_blobs("R-S1")
  img = bytearray(U.make_image(E.load_cave(out), blk, c53, c6))
  ref = A.AngleRef(cal_blob=blk, cal53=c53, cal6=c6, rom_variant=1)
  knot, word = C.ROM_LIM_KNOT, C.ROM_R_VALS[(C.ROM_LIM_KNOT - 0x5666C) // 2]      # the one word of the raised ROM table the code reads itself
  img[knot:knot + 2] = word.to_bytes(2, "big")
  ref.mem.wr(knot, "u16", word)
  emu = E.CaveEmu(bytes(img), E.syms_of(out), wwatch=True, cov=False)
  R, seen, diff = random.Random(23), collections.Counter(), 0
  for _ in range(n):
    st, ram, law, x = case(R)
    emu.clear()
    for m in (emu, ref.mem):
      m.wr_bytes(SB, bytes(C.STATE_SIZE))
      for f, v in st.items():
        m.wr(SB + FS[f][0], FS[f][1], v)
      for (a, k), v in ram.items():
        m.wr(a, k, v)
    emu.call("write_permit_v6", 0)
    ref._fault_seen = False
    ref.write_permit()
    cells = [(hex(a), emu.rd(a, k), ref.mem.rd(a, k)) for a, k in CELLS]
    same = emu.rd_bytes(SB, C.STATE_SIZE) == ref.mem.rd_bytes(SB, C.STATE_SIZE) and all(p == q for _, p, q in cells)
    ended, slot = bool(ref.st("v6f") & C.V6F_OUT), ram[(C.SLOT, "s16")]
    moved = ref.mem.rd(C.SLOT, "s16") != slot
    if x["cam"]:
      seen["camera mode"] += 1
      seen["camera mode: request cut"] += ref.mem.rd(C.RQ_CELL, "s16") != ram[(C.RQ_CELL, "s16")]
    else:
      seen["right word"] += bool(x["steer"] and ref.st("ow_n") != W and not ended)
      seen["first wrong pass noted"] += bool(x["steer"] and not st["ow_n"] and ref.st("ow_n") == W)
      seen["ended by the output check"] += ended
      seen["ended, output brought down a step"] += ended and law == slot
      seen["set right while not steering"] += not x["steer"] and moved
      seen["the same with release step 0"] += not x["steer"] and moved and x["rel"] == 0
      seen["broken note"] += x["broken"]
      seen["factory word under ours, twice"] += bool(x["under"])
    seen["request or damping: first hit"] += ref.st("rb_n") == W and not st["rb_n"]
    seen["request or damping: second hit, fault bit set"] += bool(ref.mem.rd(C.FAULT_WORD, "u16") & ~ram[(C.FAULT_WORD, "u16")])
    if not same:
      diff += 1
      if diff < 4:
        print("DIFFERENT", [(f, emu.rd(SB + o, k), ref.mem.rd(SB + o, k)) for f, (o, k) in FS.items()
                            if k != "b8" and emu.rd(SB + o, k) != ref.mem.rd(SB + o, k)], [c for c in cells if c[1] != c[2]])
  missed = [k for k, v in seen.items() if not v]
  print(f"limit table word {word}; branches {dict(seen)}")
  print(f"compare_output_check: {n} cases, {diff} different, branches never taken {missed}  {'PASS' if not diff and not missed else 'FAIL'}")
  return int(bool(diff or missed))


if __name__ == "__main__":
  sys.exit(main())
