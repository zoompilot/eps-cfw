#!/usr/bin/env python3
"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

V6: the compiled cave against the Python reference, call for call, in a seeded closed loop with the image's own calibration blocks.
Compared after each call: the whole state block, the output, both torque cells, the fault word, the fade gain and the frames (ticks.Pair).

usage: V6=1 EPS_SPEC_DIR=<spec> SH2A_EMU=... EPS_STOCK_IMAGE=... python3 compare_ticks.py OUTDIR FIRST RUNS TICKS [--clean] [--focus F] [--plant P] [--set N]
  OUTDIR   a V6 build of build.sh; FIRST, RUNS: the seeds; TICKS: length of a run (250 a second)
  --clean  healthy inputs only: then no check of V6 may note a wrong tick either
  --focus  one kind of damage held for the whole run: raise_end (105 to 118 km/h, a low factory limit word), rel0 (release step 0 after
           an end), request (a torque cell stays wrong), first_miss (two wrong outputs close together); default slow
  --set    the car's assist set, 1 to 10 (default 5)
  --plant  the reference is changed on purpose (turn, window, limit): the comparison has to find it (exit 1)

Speeds 0 to 160 km/h, targets past the clamp, a wheel that lags, is held or runs off, a hand, missed calls. Without --clean also
damaged state words, limit words, torque cells, scale and request words and calibration bytes.
Known limit: the law writes the output after a planted output word and before the check reads it, so this run doesn't exercise the output
check's own branches (compare_output_check.py does). Exit 1 on any difference.
"""
import argparse
import collections
import os
import random
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
_argv, sys.argv = sys.argv, sys.argv[:1]
import pair as TK  # noqa: E402
import scenarios as S  # noqa: E402
from scenarios33 import set_cells  # noqa: E402
from pair import A, C, E  # noqa: E402
sys.argv = _argv

CELLS = {"slot": (C.SLOT, "s16"), "damping": (C.DAMP_CELL, "s16"), "request": (C.RQ_CELL, "s16"), "fault word": (C.FAULT_WORD, "u16"),
         "fade gain": (C.FADE_GAIN, "s16")}
WORDS = [f for f, (_, k) in C.STATE_FIELDS.items() if k != "b8" and f != "magic"]
OFTEN = ("sec_i", "sec_h", "sec_p", "sec_n", "ow_n", "rb_n", "rq_n", "fp_b", "fp_b", "lim6", "lo6", "scl_l", "req_l", "i_q16", "slot_consumed",
         "mon_slot", "rl_rel_slot")
FOCI, PLANTS = ("slow", "raise_end", "rel0", "request", "first_miss"), ("turn", "window", "limit")


def s16(x):
  return max(-32768, min(32767, int(x)))


def reference(plant):
  class Ref(A.AngleRef):
    def sec_check(self, v):
      if plant == "turn":
        self.set("sec_p", (self.st("sec_p") + 1) & 255)
      super().sec_check(v)
      if plant == "window" and self.st("sec_n"):
        self.set("sec_n", self.st("sec_n") - 1)

    def d_limit_v6(self, v):
      d, b = super().d_limit_v6(v)
      return d - (plant == "limit" and v < 100 and d > 1400), b
  return Ref


def damage(r, ref, inp):
  """one random damage put into this tick; returns what may follow close behind it"""
  q, f = r.randrange(9), r.choice(WORDS if r.random() < .5 else OFTEN)
  bits = 8 * A.SIZE[C.STATE_FIELDS[f][1]]
  if q < 3:
    inp["poke"] = [[f, 1 << r.randrange(bits) if r.random() < .6 else r.getrandbits(bits)]]
    return [dict(poke=[[f, 1 << r.randrange(bits)]])] * r.randint(0, 2)
  if q == 3:
    x = r.choice((0, 1, 862, 1400, 1725, 2207, 2208, 2209, 3000, -5, 32767))
    inp["stock_lim"] = x
    return [dict(stock_lim=x)] * r.randint(0, 3)
  if q == 4:
    inp["slot_entry"] = s16(ref.mem.rd(C.SLOT, "s16") ^ (1 << r.randrange(15)))
    return [dict(slot_entry=s16(r.randint(-6500, 6500)))] * r.randint(0, 2)
  if q == 5:
    more = [dict(spd_scale=8853), dict(spd_scale=r.choice((0, 8852, 8853, 8854)))]
    inp["spd_scale"] = r.choice((0, 8852, 65535))
    return more
  if q == 6:
    inp["req_word"] = r.choice((1, 4, 0x100))
    return [dict(req_word=0), dict(req_word=1)]
  if q == 7:
    inp["_w53"] = [(r.choice((C.RQ_CELL, C.DAMP_CELL)), "s16", r.choice((0, 40, 300, -300, 2000, -6000)))]
  else:
    inp["cal_poke" if r.random() < .5 else "cal6_poke"] = [[r.randrange(72), 1 << r.randrange(8)]] if r.random() < .03 else []
  return None


def run(k, x, cave, syms, main_blk, Ref, tot, why):
  """one seeded run; returns the longest call"""
  r = random.Random(1000003 * k + 7)
  p = TK.Pair(cave, syms, main_blk, None, Ref)
  ref = p.ref
  p.emu.flash_xor = lambda a, v: p.emu.flash.__setitem__(a, p.emu.flash[a] ^ v)
  knot = C.ROM_LIM_KNOT                            # the one word of the raised ROM table the code reads itself
  word = C.ROM_R_VALS[(knot - 0x5666C) // 2]
  p.emu.flash[knot:knot + 2] = list(word.to_bytes(2, "big"))
  ref.mem.wr(knot, "u16", word)
  feed, ramp = S.Feed(), S.Ramp(r.choice((5, 10, 25)))
  v, acc, wh = float(r.choice((0, 30, 60, 78, 150, 205, 212, 230))), 0., 0.
  left = hand = tgt = gap = 0
  mode, extra = "S", []
  for t in range(x.ticks):
    if left <= 0:                                  # a new stretch of the drive
      left, acc = r.randint(40, 500), r.choice((0, 0, .01, .05, .17, -.05, -.17, .5, -.5))
      mode = "S" if t < 40 or mode == "D" and r.random() < .4 else r.choice("DDDDDDDDDN")
      q = r.random()
      size = r.uniform(0, 60) if q < .4 else r.uniform(0, 250) if q < .8 else r.uniform(0, 2500)
      tgt = int(r.choice((-1, 1)) * size * (1 if v > 60 else 3))
      lag, off = r.choice((.005, .02, .05, .2, 1.)), r.choice((0, 0, 0, 3, -3, 20, -20, 200, -200, 900))
      hold, hand = r.random() < .12, r.choice((0, 0, 0, 60, -60, 130, -130, 250, -250, 600, -900))
      gain = 344 if r.random() < .9 else r.choice((128, 300, 500, 1024))
    left -= 1
    if x.focus == "raise_end":
      acc = .02 if v < 212 else -.02 if v > 234 else acc
    v = max(0., min(320., v + acc))
    if v in (0., 320.):
      acc = -acc
    inp, old = A.default_inputs(), wh
    want = -(A.rtz(ref.st("r_q8"), 8) - A.rtz(ref.st("trim_app") * C.A_PER_M16, 8)) / 10
    if not hold:
      wh += ((want + off) - wh) * lag if lag < 1 else want - wh
    wh = max(-12000, min(12000, wh))
    w = s16((ref.st("ref_m16") if ref.st("ref_latched") else 0) + wh)
    inp.update(speed_raw=int(v), motor_w=s16((wh - old) * 20 + r.randint(-3, 3)), m_rel=w, m_abs=s16(wh), sas16=s16(-wh),
               drv_raw=s16(hand + r.randint(-4, 4)), G=gain, called=True, **set_cells(x.set))
    fr = ramp.to(C.MODE_DRIVE, tgt) if mode == "D" else ramp.to(C.MODE_STANDBY, 0) if mode == "S" else None
    inp["frame"] = fr(feed.next_ctr()) if fr is not None and feed.due(t) else None
    if gap:
      gap -= 1
      inp["called"] = False
    elif r.random() < .0004:
      gap = r.choice((1, 2, 5, 80, 300))
    if r.random() < .5:
      inp["tcnt"] = r.choice((0, 65535, r.getrandbits(16)))
    if extra and r.random() < .3:                  # a second damage close behind the first
      inp.update(extra.pop())
    if not x.clean and t > 100 and r.random() < .004:
      more = damage(r, ref, inp)
      extra = extra if more is None else more
    elif not x.clean and r.random() < .01:         # the cells are put right again
      inp["_w53"] = [(C.RQ_CELL, "s16", 0), (C.DAMP_CELL, "s16", 0)]
      inp.update(spd_scale=8853, req_word=0)
    if x.focus == "raise_end":
      inp.update(called=True, stock_lim=(1400, 1700)[k & 1])
    elif t > 200 and x.focus == "rel0" and not ref.st("steering"):
      inp["poke"] = [["rl_rel_slot", 0]]
      if r.random() < .3:
        inp["slot_entry"] = s16(r.randint(-5000, 5000))
    elif t > 200 and x.focus == "request" and t % 900 > 500:
      inp["_w53"] = [((C.RQ_CELL, C.DAMP_CELL)[k & 1], "s16", 2000)]
    elif t > 200 and x.focus == "first_miss" and t % 700 in (300, 304, 308):
      inp["slot_entry"] = s16(-ref.mem.rd(C.SLOT, "s16") + r.choice((900, -900, 2500, -2500)) * (1 + (t % 700 - 300) // 4))
    try:
      o, _, err = p.tick(inp)
    except (A.WidthError, A.SpecError) as e:       # a damaged word the reference refuses: the run ends here, counted
      tot["reference stopped"] += 1
      why.append((k, t, "reference stopped", str(e)[:120]))
      break
    tot["ticks"] += 1
    if not o["called"]:
      continue
    cells = {n: (p.emu.rd(*c), ref.mem.rd(*c)) for n, c in CELLS.items() if p.emu.rd(*c) != ref.mem.rd(*c)}
    if err or cells:
      tot["different"] += 1
      why.append((k, t, int(v), err[:3], cells))
      break
    if o["steering"]:
      tot["steering"] += 1
      tot["over V5.2's limit"] += ref._dlim > C.stock_limit(int(v))
      tot["105 to 110 km/h"] += 210 <= v < 220
      tot["at the limit"] += abs(ref.st("d_pre")) >= ref._dlim
    noted = [n for n in ("sec_n", "ow_n", "rb_n", "scl_l") if ref.st(n)]
    for n in ("sec_n", "ow_n", "rb_n"):
      tot[f"wrong tick noted, {n}"] += ref.st(n) == C.WRONG_WIN
    if x.clean and noted:
      tot["alarm in a healthy run"] += 1
      why.append((k, t, int(v), "alarm", noted))
  TK.PAIRS.clear()
  return p.stats["max_cycles"]


def main():
  ap = argparse.ArgumentParser()
  ap.add_argument("outdir")
  for a in ("first", "runs", "ticks"):
    ap.add_argument(a, type=int)
  ap.add_argument("--clean", action="store_true")
  ap.add_argument("--focus", choices=FOCI, default="slow")
  ap.add_argument("--plant", choices=PLANTS)
  ap.add_argument("--set", type=int, choices=range(1, 11), default=5)
  x = ap.parse_args()
  if not getattr(C, "REV6", False):
    sys.exit("compare_ticks: needs the V6 spec (V6=1, EPS_SPEC_DIR=spec)")
  blk, TK.CAL53, TK.CAL6 = C.v6_blobs("R-S1")
  TK.ROM_VARIANT = 1
  cave, syms, Ref = E.load_cave(x.outdir), E.syms_of(x.outdir), reference(x.plant)
  tot, why = collections.Counter(), []
  longest = max(run(k, x, cave, syms, blk, Ref, tot, why) for k in range(x.first, x.first + x.runs))
  bad = tot["different"] + tot["alarm in a healthy run"] + (tot["reference stopped"] if x.clean else 0)
  for w in why[:4]:
    print("  ", str(w)[:600])
  print(f"compare_ticks {'clean' if x.clean else 'damaged'} {x.focus} plant {x.plant}: {x.runs} runs, {dict(tot)}, longest call {longest} cycles")
  print(f"compare_ticks: {tot['ticks']} ticks, {tot['different']} different  {'PASS' if not bad and tot['steering'] else 'FAIL'}")
  return int(bool(bad or not tot["steering"]))


if __name__ == "__main__":
  sys.exit(main())
