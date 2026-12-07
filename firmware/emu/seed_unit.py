#!/usr/bin/env python3
"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Revision 2.5 proof 1 for the second entry: the engage-seed routine (cave/seed.c through cave/tramp_seed.S) in its own
harness, 0x4B734 stubbed (cavemu.SEED_STUB), against the spec (engage_seed.EngageSeed) on constructed single calls.

Every vector is one call from a constructed RAM and flash state: the stock words of SEED_SNAPSHOT, the main block's
magic and permit pair, the flash pair seed_n / seed_n_cmp, the routine's own block and r14. It is entered exactly as
the hook enters it (cave_call: jsr/n @r11 at 0x48B3A, PR 0x48B3C, every other register a marker) and checked for:
  - the register contract (r8-r15, GBR, PR, MACH, MACL as on entry; the stub entered once, r11 = 0x4B734, r14 as on
    entry, i.e. 0x4B734 sees what it saw in stock);
  - the seed block bytes and DEB_CTR equal to the spec's after the same call;
  - the writes outside the seed block and the stack: exactly the spec's (none, or the u16 at 0xFFF85C6E);
  - the value written is 750 - seed_n.
Families:
  near_seed: every condition of decide() met, then 0, 1 or 2 of them broken at random (so every refusal reason is
    reached on its own and in pairs, and "seed" itself is reached);
  per_condition: for each decide() condition, a near-seed state with exactly that one condition broken, at the edge
    values of that condition (speed 1/2/360/361, good 4/5, age 8/9, counter 750-n-1 / 750-n, each 0x211 byte, ...);
  block: the seed block intact, absent, or with one bit of any of its 0x40 bytes flipped;
  frames: the frame-history step (P_RX / P_ERR / P_CTR / P_REQ / P_P8 / P_PC) at edge and random values, and TICK_C50
    continuity (wrap 0 -> 49, 0xFFFF, jumps);
  raw: every snapshot word, the block and r14 uniformly random (s16 for r14).
Usage: seed_unit.py <build dir> [--n N] [--json out.json] [--seed-ref NAME]
  --seed-ref NAME  compare against a seed negative-control reference (tests/test_seed_controls.MUTANTS name, held for
                   the whole run, or a neg/refs25.py class) instead of the spec
"""
import argparse
import collections
import json
import os
import random
import struct
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import cavemu as E                     # noqa: E402  (puts the spec dir on sys.path)
import unit as U                       # noqa: E402

import angle_ref_mazda as A            # noqa: E402
import consts as C                     # noqa: E402
import engage_seed as ES               # noqa: E402

SP_TOP = 0xFFF8BE00
COND = ("main_magic", "permit", "n_pair", "n_range", "state", "speed", "f211", "speed_bad", "no_stop", "frames",
        "stale_frames", "counter")
N_VALUES = (25, 26, 125, 400, 749, 750)
SEED_CLS = [ES.EngageSeed]           # --seed-ref (negative controls): the reference class, see neg/refs25.py


def cal_with(base, n, cmp_=None):
  b = bytearray(base)
  struct.pack_into(">HH", b, C.CAL_OFFSETS["seed_n"][0], n & 0xFFFF, (~n if cmp_ is None else cmp_) & 0xFFFF)
  return U._reseal(b)


class Harness:
  def __init__(self, cave_bin, syms):
    self.base = C.serialise_cal()
    self.emu = E.CaveEmu(U.make_image(cave_bin, self.base), syms)
    self.why = collections.Counter()
    self.fam = collections.Counter()
    self.max_cyc = 0
    self.min_sp = SP_TOP
    self.stub_stack = set()
    self.vectors = self.mismatch = self.seeds = 0
    self.family_miss = 0          # a cond_* vector on which the reference did not refuse for that condition
    self.examples = []

  def run(self, fam, blob, mem, r14):
    """One call from mem (a spec Mem) with flash blob, both sides."""
    ref = A.AngleRef(cal_blob=blob)
    ref.mem.b = dict(mem.b)
    seed = SEED_CLS[0](ref)
    emu = self.emu
    emu.flash[C.CAL_ADDR:C.CAL_ADDR + len(blob)] = list(blob)
    emu.load_mem(ref.mem)
    ok = emu.cave_call("seed", r14=r14)
    w = emu.writes()
    rec = seed.tick(r14)
    errs = []
    if not ok:
      errs.append(f"contract {emu.contract}")
    if emu.rd_bytes(C.SEED_BASE, C.SEED_SIZE) != ref.mem.rd_bytes(C.SEED_BASE, C.SEED_SIZE):
      errs.append("seed block")
    if emu.rd(C.DEB_CTR, "u16") != ref.mem.rd(C.DEB_CTR, "u16"):
      errs.append(f"DEB_CTR {emu.rd(C.DEB_CTR, 'u16')} want {ref.mem.rd(C.DEB_CTR, 'u16')}")
    got = {a + i for _, a, n, _ in w for i in range(n)}
    stack = {a for a in got if SP_TOP - 0x800 <= a < SP_TOP}
    got -= stack | set(range(C.SEED_BASE, C.SEED_BASE + C.SEED_SIZE))
    want = {a + i for a, n in rec["writes"] for i in range(n)}
    if got != want:
      errs.append(f"outside writes {sorted(hex(a) for a in got ^ want)[:4]}")
    if got - {C.DEB_CTR, C.DEB_CTR + 1}:
      errs.append(f"write outside the allowed list {sorted(hex(a) for a in got)[:4]}")
    if rec["why"] == "seed":
      self.seeds += 1
      if emu.rd(C.DEB_CTR, "u16") != C.DEB_LIMIT - ref.cal.u16("seed_n", 0):
        errs.append("value")
    self.why[rec["why"]] += 1
    self.fam[fam] += 1
    self.vectors += 1
    self.max_cyc = max(self.max_cyc, emu.cycles)
    if stack:
      self.min_sp = min(self.min_sp, min(stack))
    if emu.contract.get("stack_at_stub") is not None:
      self.stub_stack.add(emu.contract["stack_at_stub"])
    if errs:
      self.mismatch += 1
      if len(self.examples) < 8:
        self.examples.append((fam, rec["why"], r14, errs[:3]))
    return rec


def put_block(mem, f):
  """Seed block with field values f (dict); missing fields at INIT."""
  mem.wr_bytes(C.SEED_BASE, bytes(C.SEED_SIZE))
  mem.wr(C.SEED_BASE, "u32", C.SEED_MAGIC)
  for k, v in dict(ES.INIT, **f).items():
    off = C.SEED_FIELDS[k][0]
    mem.wr(C.SEED_BASE + off, "u16", v & 0xFFFF)
    mem.wr(C.SEED_BASE + off + 2, "u16", ~v & 0xFFFF)


def angle_frame(mem, ctr, mode=None):
  mode = C.MODE_DRIVE if mode is None else mode
  mem.wr(C.P_RX, "u8", C.P_RX_NEW)
  mem.wr(C.P_ERR, "u8", 0)
  mem.wr(C.P_CTR, "u8", ctr)
  mem.wr(C.P_PC, "u8", 0)
  mem.wr(C.P_REQ, "u16", C.REQ_ZERO)
  mem.wr(C.P_P8, "u16", (C.MARKER << 8) | (mode << 6))


def near_seed(rng):
  """A state on which decide() returns "seed" (n, mem, r14)."""
  n = rng.choice(N_VALUES[:-1])            # seed_n 750 = off: the counter condition can never hold (seed_edge, raw)
  mem = A.Mem()
  mem.wr(C.LK_STATE, "u8", 3)
  for a in C.F211:
    mem.wr(a, "u8", 0)
  mem.wr(C.SPEED_BAD, "u8", 0)
  mem.wr(C.DEB_CTR, "u16", rng.randrange(0, C.DEB_LIMIT - n))
  c50 = rng.randrange(C.TICK_C50_PERIOD)
  mem.wr(C.TICK_C50, "u16", c50)
  ctr = rng.randrange(16)
  angle_frame(mem, ctr, rng.choice((C.MODE_STANDBY, C.MODE_DRIVE)))
  mem.wr(C.STATE_BASE + C.STATE_FIELDS["magic"][0], "u32", C.STATE_MAGIC)
  mem.wr(C.STATE_BASE + C.STATE_FIELDS["permit"][0], "u16", C.SEED_PERMIT_YES)
  mem.wr(C.STATE_BASE + C.STATE_FIELDS["permit_cmp"][0], "u16", ~C.SEED_PERMIT_YES & 0xFFFF)
  prev = (c50 + 1) % C.TICK_C50_PERIOD
  put_block(mem, {"stop": 1, "good": rng.randrange(C.SEED_K_FRAMES, C.SEED_CNT_MAX + 1), "age": rng.randrange(0, 9),
                  "last_ctr": (ctr + rng.randrange(1, 16)) & 0xF, "c50": prev, "count": rng.randrange(0x10000)})
  r14 = rng.randrange(C.GATE_SPEED_MIN, C.GATE_SPEED_MAX + 1)
  return n, mem, r14


def break_cond(rng, cond, n, mem, r14, edge=True):
  """Break one decide() condition; returns (blob, mem, r14)."""
  base = C.serialise_cal()
  blob = cal_with(base, n)
  magic = C.STATE_BASE + C.STATE_FIELDS["magic"][0]
  pa = C.STATE_BASE + C.STATE_FIELDS["permit"][0]
  if cond == "main_magic":
    mem.wr(magic, "u32", rng.choice((0, C.STATE_MAGIC ^ (1 << rng.randrange(32)), C.SEED_MAGIC)))
  elif cond == "permit":
    which = rng.randrange(3)
    if which == 0:
      mem.wr(pa, "u16", C.SEED_PERMIT_YES ^ (1 << rng.randrange(16)))
    elif which == 1:
      mem.wr(pa + 2, "u16", ~C.SEED_PERMIT_YES & 0xFFFF ^ (1 << rng.randrange(16)))
    else:
      mem.wr(pa, "u16", 0)
      mem.wr(pa + 2, "u16", 0xFFFF)
  elif cond == "n_pair":
    blob = cal_with(base, n, ~n ^ (1 << rng.randrange(16)))
  elif cond == "n_range":
    bad = rng.choice((0, 1, 24, 751, 1000, 0xFFFF, 0x8000))
    blob = cal_with(base, bad)
  elif cond == "state":
    mem.wr(C.LK_STATE, "u8", rng.choice((0, 1, 2, 4, 5, 6, 7, 0xFF)))
  elif cond == "speed":
    r14 = rng.choice((1, 0, -1, 361, 362, 0x7FFF, -0x8000)) if edge else rng.choice(
      [v for v in range(-0x8000, 0x8000, 97) if not C.GATE_SPEED_MIN <= v <= C.GATE_SPEED_MAX])
  elif cond == "f211":
    mem.wr(rng.choice(C.F211), "u8", 1 << rng.randrange(8))
  elif cond == "speed_bad":
    mem.wr(C.SPEED_BAD, "u8", rng.choice((1, 0x80, 0xFF)))
  elif cond == "no_stop":
    v, _ = (0, 0)
    off = C.SEED_FIELDS["stop"][0]
    mem.wr(C.SEED_BASE + off, "u16", v)
    mem.wr(C.SEED_BASE + off + 2, "u16", ~v & 0xFFFF)
  elif cond == "frames":
    off = C.SEED_FIELDS["good"][0]
    g = rng.choice((0, 1, C.SEED_K_FRAMES - 2))        # one angle frame this call: good + 1 < 5
    mem.wr(C.SEED_BASE + off, "u16", g)
    mem.wr(C.SEED_BASE + off + 2, "u16", ~g & 0xFFFF)
  elif cond == "stale_frames":
    mem.wr(C.P_RX, "u8", 0)                             # no frame this call: age + 1
    off = C.SEED_FIELDS["age"][0]
    a = rng.choice((C.SEED_FRESH_TICKS, C.SEED_FRESH_TICKS + 3, C.SEED_CNT_MAX))
    mem.wr(C.SEED_BASE + off, "u16", a)
    mem.wr(C.SEED_BASE + off + 2, "u16", ~a & 0xFFFF)
  elif cond == "counter":
    mem.wr(C.DEB_CTR, "u16", rng.choice((C.DEB_LIMIT - n, C.DEB_LIMIT - n + 1, C.DEB_LIMIT, 0xFFFF)))
  return blob, mem, r14


def gen(h, rng, n_vec):
  base = C.serialise_cal()
  # per_condition: each condition alone, edge values, plus the seed edge itself
  for cond in COND:
    for _ in range(max(40, n_vec // 100)):
      n, mem, r14 = near_seed(rng)
      blob, mem, r14 = break_cond(rng, cond, n, mem, r14)
      rec = h.run(f"cond_{cond}", blob, mem, r14)
      if rec["why"] != cond:
        # harness self-check (the family reaches its condition), counted apart from emulator-vs-reference mismatches
        # (revision 2.5 negative controls: a --seed-ref without that condition cannot reach it)
        h.family_miss += 1
        if len(h.examples) < 8:
          h.examples.append(("cond", cond, "spec said", rec["why"]))
  for r14 in (C.GATE_SPEED_MIN, C.GATE_SPEED_MAX):
    for n in N_VALUES:
      _, mem, _ = near_seed(rng)
      mem.wr(C.DEB_CTR, "u16", C.DEB_LIMIT - n - 1 if n < C.DEB_LIMIT else 0)
      h.run("seed_edge", cal_with(base, n), mem, r14)
  # near_seed with 0, 1 or 2 conditions broken
  for _ in range(n_vec // 2):
    n, mem, r14 = near_seed(rng)
    blob = cal_with(base, n)
    for cond in rng.sample(COND, rng.choice((0, 0, 1, 2))):
      blob2, mem, r14 = break_cond(rng, cond, n, mem, r14, edge=rng.random() < 0.5)
      if cond in ("n_pair", "n_range"):
        blob = blob2
    h.run("near_seed", blob, mem, r14)
  # block: flips of every byte and bit of the block, absent block
  for off in range(C.SEED_SIZE):
    for bit in range(8):
      n, mem, r14 = near_seed(rng)
      b = mem.rd_bytes(C.SEED_BASE + off, 1)[0] ^ (1 << bit)
      mem.wr_bytes(C.SEED_BASE + off, bytes([b]))
      h.run("block_flip", cal_with(base, n), mem, r14)
  for _ in range(50):
    n, mem, r14 = near_seed(rng)
    mem.wr_bytes(C.SEED_BASE, bytes(rng.getrandbits(8) for _ in range(C.SEED_SIZE)) if rng.random() < 0.5
                 else bytes(C.SEED_SIZE))
    h.run("block_absent", cal_with(base, n), mem, r14)
  # frames and continuity
  for _ in range(n_vec // 4):
    n, mem, r14 = near_seed(rng)
    mem.wr(C.P_RX, "u8", rng.choice((0, C.P_RX_NEW, rng.getrandbits(8))))
    mem.wr(C.P_ERR, "u8", rng.choice((0, 0, C.P_ERR_CHECKSUM, C.P_ERR_CTR_REPEAT, rng.getrandbits(8))))
    if rng.random() < 0.3:
      mem.wr(C.P_CTR, "u8", mem.rd(C.SEED_BASE + C.SEED_FIELDS["last_ctr"][0], "u16") & 0xFF)
    else:
      mem.wr(C.P_CTR, "u8", rng.getrandbits(8))
    mem.wr(C.P_REQ, "u16", rng.choice((C.REQ_ZERO, C.REQ_ZERO ^ 1, 0, rng.getrandbits(16))))
    p8 = (C.MARKER << 8) | (rng.randrange(4) << 6)
    p8 = rng.choice((p8, p8 | (1 << rng.randrange(2, 6)), p8 ^ (1 << rng.randrange(8, 16)), rng.getrandbits(16),
                     p8 | rng.randrange(4)))
    mem.wr(C.P_P8, "u16", p8)
    mem.wr(C.P_PC, "u8", rng.choice((0, 0, 1, rng.getrandbits(8))))
    c50 = rng.choice((0, 49, 1, 50, 0xFFFF, rng.getrandbits(16)))
    mem.wr(C.TICK_C50, "u16", c50)
    prev = rng.choice(((c50 + 1) % C.TICK_C50_PERIOD, 0, 0xFFFF, rng.randrange(50), 49))
    off = C.SEED_FIELDS["c50"][0]
    mem.wr(C.SEED_BASE + off, "u16", prev)
    mem.wr(C.SEED_BASE + off + 2, "u16", ~prev & 0xFFFF)
    for f in ("good", "age"):
      v = rng.choice((0, 4, 5, 8, 9, 254, 255))
      off = C.SEED_FIELDS[f][0]
      mem.wr(C.SEED_BASE + off, "u16", v)
      mem.wr(C.SEED_BASE + off + 2, "u16", ~v & 0xFFFF)
    mem.wr(C.LK_STATE, "u8", rng.choice((3, 3, 6, 4)))
    h.run("frames", cal_with(base, n), mem, rng.choice((r14, 0, 1)))
  # raw
  for _ in range(n_vec // 4):
    mem = A.Mem()
    for a, k in ES.SEED_SNAPSHOT:
      mem.wr(a, k, rng.getrandbits(8 * A.SIZE[k]))
    if rng.random() < 0.5:
      put_block(mem, {k: rng.getrandbits(16) for k in ES.INIT})
    else:
      mem.wr_bytes(C.SEED_BASE, bytes(rng.getrandbits(8) for _ in range(C.SEED_SIZE)))
    n = rng.choice(N_VALUES + (rng.getrandbits(16),))
    blob = cal_with(base, n, None if rng.random() < 0.8 else rng.getrandbits(16))
    h.run("raw", blob, mem, rng.randrange(-0x8000, 0x8000))
  # sequences: a stop and pull-away walked call by call from both sides' own state (block carried on the spec side)
  for k in range(max(20, n_vec // 500)):
    n = rng.choice(N_VALUES)
    blob = cal_with(base, n)
    ref = A.AngleRef(cal_blob=blob)
    seed = SEED_CLS[0](ref)
    m = ref.mem
    m.wr(C.STATE_BASE + C.STATE_FIELDS["magic"][0], "u32", C.STATE_MAGIC)
    m.wr(C.STATE_BASE + C.STATE_FIELDS["permit"][0], "u16", C.SEED_PERMIT_YES)
    m.wr(C.STATE_BASE + C.STATE_FIELDS["permit_cmp"][0], "u16", ~C.SEED_PERMIT_YES & 0xFFFF)
    c50, ctr, deb, state, speed = 0, 0, 0, 6, 80
    stop_at, go_at = rng.randrange(20, 60), rng.randrange(80, 300)
    for t in range(go_at + C.DEB_LIMIT + 20):
      c50 = (c50 - 1) % C.TICK_C50_PERIOD
      m.wr(C.TICK_C50, "u16", c50)
      ctr = (ctr + 1) & 0xF
      angle_frame(m, ctr)
      if rng.random() < 0.02:
        m.wr(C.P_RX, "u8", 0)
      if t == stop_at:
        speed = 0
      if t == stop_at + 1:
        state = 3
      if t >= go_at:
        speed = min(speed + 1, 200)
      m.wr(C.LK_STATE, "u8", state)
      if state == 3 and speed >= 1:
        deb = min(deb + 1, C.DEB_LIMIT)
      m.wr(C.DEB_CTR, "u16", deb)
      before = dict(m.b)
      tmp = A.Mem()
      tmp.b = before
      h.run(f"sequence", blob, tmp, speed)
      seed.tick(speed)                                    # carry the spec side
      deb = m.rd(C.DEB_CTR, "u16")
      if deb >= C.DEB_LIMIT:
        break


def main():
  ap = argparse.ArgumentParser()
  ap.add_argument("outdir")
  ap.add_argument("--n", type=int, default=40000)
  ap.add_argument("--json")
  ap.add_argument("--seed-ref", default=None)
  x = ap.parse_args()
  sys.path.insert(0, os.path.join(E.FW, "neg"))
  import refs25
  cls, ctx = refs25.seed_ref(x.seed_ref)
  SEED_CLS[0] = cls
  with ctx:
    _main(x)


def _main(x):
  cave_bin = open(os.path.join(x.outdir, "cave.bin"), "rb").read()
  syms = E.syms_of(x.outdir)
  print(f"seed_in layout checked on {E.check_seed_in_layout(E.CaveEmu(U.make_image(cave_bin, C.serialise_cal()), syms))} "
        f"fields")
  h = Harness(cave_bin, syms)
  gen(h, random.Random(0x5EED25), x.n)
  res = {"seed_ref": x.seed_ref or "EngageSeed", "vectors": h.vectors, "mismatch": h.mismatch, "seeds": h.seeds, "why": dict(h.why), "families": dict(h.fam),
         "max_cycles": h.max_cyc, "stack_bytes": SP_TOP - h.min_sp, "stack_at_stub": sorted(h.stub_stack),
         "examples": [str(e) for e in h.examples]}
  missing = [w for w in ES.WHY if not h.why[w]]
  res["why_not_reached"] = missing
  res["family_miss"] = h.family_miss
  # with the spec: no mismatch, every family reaches its condition, every WHY reached. With --seed-ref (a negative
  # control's reference): only the emulator-vs-reference mismatches count; family_miss / why_not_reached are reported
  bad = h.mismatch or ((h.family_miss or missing) and not x.seed_ref)
  print(json.dumps({k: v for k, v in res.items() if k != "examples"}, indent=None))
  print(("PASS" if not bad else f"FAIL {h.examples[:4]} family_miss {h.family_miss} missing {missing}"))
  if x.json:
    res["spec_id"] = E.SPEC_ID
    json.dump(res, open(x.json, "w"), indent=1)
  sys.exit(1 if bad else 0)


if __name__ == "__main__":
  main()
