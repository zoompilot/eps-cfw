#!/usr/bin/env python3
"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The compiled engage routine (engage_seed.c, entry_engage.S) against the reference (spec/engage_seed.py), one call at a time. It raises the
stock engage counter after a stop, so that steering comes back sooner, only when every one of its conditions holds. So each case starts
from a state in which all of them hold, and each input is then wrong now and then: none, one or a few at a time, often by one count.

Compared: the routine's own block, the counter, every store into stock RAM, and what the stock code gets back (registers, one call of
0x4B734). Exit 1 on any difference, or if an outcome of the reference was never reached.

  compare_engage_seed.py [OUTDIR [CASES]] [--plant NAME]     CASES: default 60000
    OUTDIR   a build of firmware/build.sh (default firmware/out/cave)
    --plant  the constant NAME of spec/consts.py is one higher in the reference (SEED_K_FRAMES, SEED_FRESH_TICKS, GATE_SPEED_MIN,
             GATE_SPEED_MAX, SEED_N_MIN, SEED_N_OFF, DEB_LIMIT, DROP_SPEED): the comparison has to find it
"""
import argparse
import collections
import os
import random
import struct
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import pair as P  # noqa: E402
from pair import C, E  # noqa: E402
import engage_seed as ES  # noqa: E402

LIMIT, FRAMES, FRESH, SLOW, FAST = C.DEB_LIMIT, C.SEED_K_FRAMES, C.SEED_FRESH_TICKS, C.GATE_SPEED_MIN, C.GATE_SPEED_MAX
N_MIN, N_OFF = C.SEED_N_MIN, C.SEED_N_OFF
PLANTS = ("SEED_K_FRAMES", "SEED_FRESH_TICKS", "GATE_SPEED_MIN", "GATE_SPEED_MAX", "SEED_N_MIN", "SEED_N_OFF", "DEB_LIMIT", "DROP_SPEED")


def case(R, mem):
  """fill mem with one case; returns (the two calibration words, the speed word in r14)"""
  odd = R.choice((0, .03, .1))                                     # how often an input is wrong in this case

  def pick(right, *wrong):
    return R.choice(wrong) if R.random() < odd else right

  def flip(v, bits=16):
    return v ^ 1 << R.randrange(bits)
  ticks, c50, ctr = R.choice((N_MIN, 26, 125, 400, 749)), R.randrange(C.TICK_C50_PERIOD), R.randrange(16)
  ticks = pick(ticks, 0, N_MIN - 1, N_OFF, N_OFF + 1, 0xFFFF)
  mode = pick(R.choice((C.MODE_STANDBY, C.MODE_DRIVE)), 0, 3)
  p8 = C.MARKER << 8 | mode << 6
  age = R.choice((0, FRESH - 1, FRESH, FRESH + 1, C.SEED_CNT_MAX))
  values = [
    (C.LK_STATE, "u8", pick(3, 0, 2, 4, 5, 6, 6, 6, 255)), *((a, "u8", pick(0, 1 << R.randrange(8))) for a in C.F211),
    (C.SPEED_BAD, "u8", pick(0, 1, 128)),
    (C.DEB_CTR, "u16", pick(R.choice((0, max(0, LIMIT - ticks - 1), R.randrange(max(1, LIMIT - ticks)))), max(0, LIMIT - ticks), LIMIT, 0xFFFF)),
    (C.TICK_C50, "u16", c50), (C.P_RX, "u8", pick(C.P_RX_NEW, 0, 0, 0, R.getrandbits(8))),
    (C.P_ERR, "u8", pick(0, C.P_ERR_CHECKSUM, C.P_ERR_CTR_REPEAT, R.getrandbits(8))), (C.P_CTR, "u8", ctr),
    (C.P_PC, "u8", pick(0, 1)), (C.P_REQ, "u16", pick(C.REQ_ZERO, flip(C.REQ_ZERO), 0)), (C.P_P8, "u16", pick(p8, flip(p8), R.getrandbits(16))),
  ]
  permit = pick(C.SEED_PERMIT_YES, 0, flip(C.SEED_PERMIT_YES))
  for name, kind, v in (("magic", "u32", pick(C.STATE_MAGIC, 0, flip(C.STATE_MAGIC, 32))), ("permit", "u16", permit),
                        ("permit_cmp", "u16", pick(permit ^ 0xFFFF, flip(permit)))):
    values.append((C.STATE_BASE + C.STATE_FIELDS[name][0], kind, v))
  # the routine's own block: every word with its complement
  for name, v in dict(stop=pick(1, 0), good=pick(R.randint(FRAMES - 1, C.SEED_CNT_MAX), 0, FRAMES - 2, FRAMES - 1), age=age,
                      last_ctr=pick((ctr + R.randint(1, 15)) & 15, ctr), c50=pick((c50 + 1) % C.TICK_C50_PERIOD, R.getrandbits(16), 0, 0xFFFF),
                      count=R.getrandbits(16)).items():
    values += [(C.SEED_BASE + C.SEED_FIELDS[name][0], "u16", v), (C.SEED_BASE + C.SEED_FIELDS[name][0] + 2, "u16", v ^ 0xFFFF)]
  mem.b = {}
  mem.wr_bytes(C.SEED_BASE, bytes(C.SEED_SIZE))
  mem.wr(C.SEED_BASE, "u32", C.SEED_MAGIC)
  for value in values:
    mem.wr(*value)
  if R.random() < odd:                                             # damage anywhere in the block
    a = C.SEED_BASE + R.randrange(C.SEED_SIZE)
    mem.wr(a, "u8", flip(mem.rd(a, "u8"), 8))
  speed = pick(R.choice((SLOW, SLOW + 1, FAST - 1, FAST, R.randint(SLOW, FAST))), 0, 0, SLOW - 1, FAST + 1, -1, -32768, 32767)
  return struct.pack(">HH", ticks, pick(ticks ^ 0xFFFF, flip(ticks ^ 0xFFFF))), speed


def main():
  ap = argparse.ArgumentParser(usage=__doc__.split("\n\n")[3].strip())
  ap.add_argument("outdir", nargs="?", default=P.CAVE_DIR)
  ap.add_argument("cases", type=int, nargs="?", default=60000)
  ap.add_argument("--plant", choices=PLANTS)
  x = ap.parse_args()
  build = P.Build(x.outdir)
  emu, ref, at = build.cpu(), build.reference(), C.CAL_OFFSETS["seed_n"][0]
  assert C.CAL_OFFSETS["seed_n_cmp"][0] == at + 2
  if x.plant:
    setattr(C, x.plant, getattr(C, x.plant) + 1)
  R, seen, different = random.Random(5), collections.Counter({why: 0 for why in ES.WHY}), 0
  for _ in range(x.cases):
    words, speed = case(R, ref.mem)
    ref.cal.blob[at:at + 4] = words
    emu.flash[C.CAL_ADDR + at:C.CAL_ADDR + at + 4] = list(words)
    emu.load(ref.mem.b)
    ok = emu.enter("seed", r14=speed)
    want = ES.EngageSeed(ref).tick(speed)
    seen[want["why"]] += 1
    diff = [] if ok else ["registers, or the call of 0x4B734"]
    if emu.rd_bytes(C.SEED_BASE, C.SEED_SIZE) != ref.mem.rd_bytes(C.SEED_BASE, C.SEED_SIZE):
      diff.append("the routine's block")
    if emu.rd(C.DEB_CTR, "u16") != ref.mem.rd(C.DEB_CTR, "u16"):
      diff.append(f"counter {emu.rd(C.DEB_CTR, 'u16')} want {ref.mem.rd(C.DEB_CTR, 'u16')}")
    if P.cells(emu.writes()) - P.SEED - P.STACK != P.cells(want["writes"]):
      diff.append("stores into stock RAM")
    different += bool(diff)
    if diff and different < 4:
      print("DIFFERENT", want["why"], "speed", speed, diff)
  missed = [why for why, n in seen.items() if not n]
  print(f"outcomes {dict(seen)}")
  print(f"compare_engage_seed: {x.cases} cases, {different} different, outcomes never reached {missed}  {'FAIL' if different or missed else 'PASS'}")
  return int(bool(different or missed))


if __name__ == "__main__":
  sys.exit(main())
