"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

WP6 measurements on the whole emulated firmware (replay of a logged drive, Mazda target).

usage: python3 measure.py discover IMG OUT.pkl [--m1 VARIANT] [--dur S]
       python3 measure.py timing   IMG OUT.pkl [--m1 VARIANT] [--dur S] [--sas-pcs PC,PC,..]
       python3 measure.py report   DISCOVER.pkl... TIMING.pkl...

discover: a write watch over all RAM 0xFFF80000-0xFFF8FFFF, drained at the hook site 0x49044, at lkas_output entry
  0x4A43A (the end of the cave in a test image), at the predicate point 0x48AEC and at the monitor entry 0x1D200.
  Every store to a watched address is kept with its PC and the interval it fell in:
    "cave"     hook 0x49044 .. 0x4A43A (the cave, and any ISR that ran inside it)
    "post"     0x4A43A .. the next 0x48AEC (after the hook, before the next tick's path predicate)
    "pre"      0x48AEC .. 0x49044
    (on ticks where the output path is not taken there is no hook stop: the whole tick is "pre")
  Watched: 0xFFF85D00-0xFFF85FFF (the cave block), C21, 5055, 505D, 0xFFF8A15E/A160 (SAS), 0x434C, 0x431C, 0x406A,
  0x500C, 0x50DE, 0xFFF8A484, 0xFFF8A87E (stock 0x6B2/0x6B3 sender gate), 0xFFF8AB20-AB2F (TX buffers), 0xFFF8A932,
  0xFFF8A95E-A96F (CAN API state). Also per monitor tick: LK state, C21, 5055, 505D (does state 6 imply C21 == 1?).
timing: stops (no watch) at the hook site, 0x4A43A, 0x2803C (fast task; reads 0xFFF8A484 bit 3 at entry), 0x4A836
  (the 0xFFF850DE store), 0x2775C (the 0x434C store), the SAS stores (default: every 0xFFF8A15E store in the listing),
  0x3C540/0x3C544 (main-loop pass: the busy-wait of 0x3C54A), the monitor 0x1D200; plus the 0x082 injection times.
"""
import argparse
import collections
import os
import pickle
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import cavemu as E  # noqa: E402
from cavemu import C  # noqa: E402
import loop as L  # noqa: E402
import replay  # noqa: E402
from replay import F  # noqa: E402

HOOK, OUT, PRED, MON = 0x49044, 0x4A43A, 0x48AEC, 0x1D200
FAST, W50DE, W434C, WAIT0, WAIT1 = 0x2803C, 0x4A836, 0x2775A, 0x3C540, 0x3C544  # 0x2775A: rts whose delay slot stores 0x434C
SAS_PCS = [0x23DE4, 0x23E10, 0x23E1C, 0x23E2E, 0x23E8A, 0x23EB8, 0x23EC6]   # listing WRITE:fff8a15e [read]
WATCH = [(0xFFF85D00, 0x300, "cave block"), (C.LK_TORQUE_ON, 1, "C21"), (C.FADE_STATE, 1, "5055"), (C.BUZZ_FLAG, 1, "505D"),
         (C.SAS, 2, "SAS A15E"), (C.SAS_INVALID, 1, "SAS_INVALID A160"), (C.M_REL, 2, "M_REL 434C"), (C.M_ABS, 2, "M_ABS 431C"),
         (C.MOTOR_W, 2, "MOTOR_W 406A"), (C.DRIVER_T, 2, "DRIVER_T 500C"), (C.MOTOR_CMD, 2, "MOTOR_CMD 50DE"),
         (0xFFF8A484, 1, "A484"), (0xFFF8A87E, 2, "sender gate A87E"), (0xFFF8AB20, 16, "TX buffers AB20-AB2F"),
         (0xFFF8A932, 1, "TX confirm bits A932"), (0xFFF8A95E, 0x12, "CAN API A95E-A96F")]


def label(addr):
  for lo, n, name in WATCH:
    if lo <= addr < lo + n:
      return name
  return None


SEG = os.path.join(L.DRIVES, "279.pkl")     # --seg replaces it


def setup(img, dur, m1, stops):
  if m1:
    L.install_m1(m1, L.STATE6_T[os.path.basename(SEG).replace(".pkl", "")] + 1.0)
  a = replay.make_parser().parse_args([SEG, "--target", "mazda-cx5", "--img", img,
                                       "--sram-init", L.SRAM, "--eeprom", L.EEPROM, "--start", "0",
                                       "--dur", str(dur)])
  b, m, can, tx, sens, d = replay.setup(a, stops)
  return a, b, m, tx


def run(a, b, m, on_stop):
  end = int((a.boot + a.dur) * F)
  while m.now() < end:
    r = b.run(10**12, min(end, m.now() + int(0.5 * F)), on_stop=on_stop)
    if r != "virtual-time budget reached":
      return r
  return "ok"


def discover(x):
  a, b, m, tx = setup(x.img, x.dur, x.m1, [HOOK, OUT, PRED, MON])
  cpu = b.cpu
  cpu.wwatch(E.RAM0, E.RAM0 + E.RAMN, 1 << 18)
  hits = collections.Counter()           # (label, addr, pc, interval) -> n
  st = {"iv": "off", "overflow": 0, "ticks": 0}
  state_c21 = collections.Counter()      # (state, c21, 5055 != 0, 505D != 0) at the monitor

  def drain():
    n = cpu.wwatch_log()
    if len(n) >= (1 << 18):
      st["overflow"] += 1
    for pc, ad, sz, v in n:
      for k in range(sz):
        lb = label(ad + k)
        if lb:
          hits[(lb, ad + k, pc, st["iv"])] += 1
    cpu.wwatch_clear()

  def on_stop(bb, pc):
    drain()
    if pc == HOOK:
      st["iv"] = "cave"
    elif pc == OUT:
      st["iv"] = "post"
    elif pc == PRED:
      st["iv"] = "pre"
    elif pc == MON:
      st["ticks"] += 1
      rd = cpu.read
      state_c21[(rd(C.LK_STATE, 1), rd(C.LK_TORQUE_ON, 1), rd(C.FADE_STATE, 1) != 0, rd(C.BUZZ_FLAG, 1) != 0)] += 1
    return True
  r = run(a, b, m, on_stop)
  drain()
  res = {"mode": "discover", "img": x.img, "m1": x.m1, "dur": x.dur, "hits": dict(hits), "state_c21": dict(state_c21),
         "overflow": st["overflow"], "reason": r, "ticks": st["ticks"]}
  pickle.dump(res, open(x.out, "wb"))
  print(f"discover {os.path.basename(x.img)} m1 {x.m1}: ticks {st['ticks']} overflow {st['overflow']} reason {r}")
  by = collections.defaultdict(collections.Counter)
  for (lb, ad, pc, iv), n in hits.items():
    by[lb][(pc, iv)] += n
  for lb in by:
    print(f"  {lb:24s} " + ", ".join(f"{pc:#07x}/{iv}:{n}" for (pc, iv), n in sorted(by[lb].items())[:14]))
  print("  monitor (state, C21, 5055!=0, 505D!=0):", sorted(state_c21.items()))


def timing(x):
  sas = [int(p, 16) for p in x.sas_pcs.split(",")] if x.sas_pcs else SAS_PCS
  stops = [HOOK, OUT, MON, FAST, W50DE, W434C, WAIT0, WAIT1] + sas
  a, b, m, tx = setup(x.img, x.dur, x.m1, stops)
  cpu = b.cpu
  cpu.sp_track(1)
  ev = collections.defaultdict(list)
  fast_a484 = collections.Counter()

  def on_stop(bb, pc):
    t = bb.m.now()
    if pc in sas:
      ev["sas"].append((t, pc))
    elif pc == FAST:
      v = cpu.read(0xFFF8A484, 1)
      fast_a484[(v >> 3) & 1] += 1
      ev["fast"].append((t, (v >> 3) & 1))
    else:
      ev[pc].append(t)
    return True
  r = run(a, b, m, on_stop)
  res = {"mode": "timing", "img": x.img, "m1": x.m1, "dur": x.dur, "F": F, "ev": dict(ev), "fast_a484": dict(fast_a484),
         "f082": [f[0] for f in a.frames if f[1] == 0x082], "f086": [f[0] for f in a.frames if f[1] == 0x086],
         "f243": [f[0] for f in a.frames if f[1] == 0x243], "reason": r, "cpu_div": b.m.clock.cpu_div,
         "t6": None, "sp_min": cpu.sp_min()}
  pickle.dump(res, open(x.out, "wb"))
  print(f"timing {os.path.basename(x.img)} m1 {x.m1}: " + ", ".join(f"{k if isinstance(k, str) else hex(k)}:{len(v)}"
                                                                     for k, v in ev.items()) + f" reason {r}")


def main():
  ap = argparse.ArgumentParser()
  ap.add_argument("mode", choices=["discover", "timing"])
  ap.add_argument("img"); ap.add_argument("out")
  ap.add_argument("--m1", default=None)
  ap.add_argument("--dur", type=float, default=50)
  ap.add_argument("--sas-pcs", default=None)
  ap.add_argument("--seg", default=None)
  x = ap.parse_args()
  if x.seg:
    globals()["SEG"] = x.seg
  {"discover": discover, "timing": timing}[x.mode](x)


if __name__ == "__main__":
  main()
