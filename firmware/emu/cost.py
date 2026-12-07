"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

WP6 F1: cave cost per call on the bare SH-2A core (no interrupts, can_transmit stubbed: its own cost is measured in
the whole-firmware runs), over the golden scenarios and the random sequences of proof 2, grouped by path.
Revision 2.5 classes (main entry):
  init         a call that found the magic wrong (first call, or after a state fault / flip): block cleared,
               cal_ok over the whole block (sum and every range row)
  stock        mode_class 0 after the call (stock frames: the cheap path)
  gated        angle mode, not steering (STANDBY, faults, inhibit, no request, CAL_INVALID...)
  steering     reason STEERING or AUTHORITY_ZERO (the full loop)
  call_gap     reason CALL_GAP (a detected gap: reset, frames forced)
  state_fault  reason STATE_FAULT
and the seed entry (seed.c via tramp_seed.S, 0x4B734 stubbed: its own cost is in the whole-firmware runs), by the
spec's decide() outcome: "seed" (the write), "init" (block re-initialised), and every refusal.
each split by whether the telemetry frames were built on that call: "tx" every 3rd tick in angle mode, "closing tx"
a revision 2.1 closing frame (forced: ARMED falling, predicted gap, fault latching, or leaving angle mode), measured
by marking the spec's forced stage_telemetry call on the same tick.
Instructions = emulator steps, cycles = the emulator's SH-2A cycle model. Stack = deepest store below the entry SP.

usage: python3 cost.py OUTDIR [--json F]
"""
import argparse
import collections
import json
import os
import random
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import cavemu as E  # noqa: E402
from cavemu import C  # noqa: E402
import helpers as H  # noqa: E402
import scenarios as S  # noqa: E402
import test_properties as TP  # noqa: E402
from ticks import Pair, GOLD, SP_TOP, CALS22, FAMILIES22  # noqa: E402
import gen22  # noqa: E402
import gen23  # noqa: E402
import gen24  # noqa: E402
import gen25  # noqa: E402
import lkas_model as L  # noqa: E402
from cavemu import A  # noqa: E402


class ClosingRef(A.AngleRef):
  """The spec, noting whether this tick's telemetry was forced (a revision 2.1 closing frame), and (2.5) the magic
  at entry."""
  forced = False
  pre_magic = None

  def fw_tick(self):
    self.forced = False
    self.pre_magic = self.mem.rd(C.STATE_BASE + C.STATE_FIELDS["magic"][0], "u32")
    return super().fw_tick()

  def stage_telemetry(self, force=False):
    if force:
      self.forced = True
    return super().stage_telemetry(force=force)


def classify(p, o, first):
  if first or p.ref.pre_magic != C.STATE_MAGIC:   # revision 2.5: any call that re-initialised the block
    return "init"
  if o["reason"] == C.R_CALL_GAP:          # revision 2.4: a detected gap (reset, frames forced)
    return "call_gap"
  if o["reason"] == C.R_STATE_FAULT:       # revision 2.4: state check failed (slot 0, frames forced)
    return "state_fault"
  if o["mode_class"] == 0:
    return "stock"
  if o["reason"] in (C.R_STEERING, C.R_AUTHORITY_ZERO):
    return "steering"
  return "gated"


def main():
  ap = argparse.ArgumentParser()
  ap.add_argument("outdir")
  ap.add_argument("--json")
  ap.add_argument("--rand25", type=int, default=8, help="revision 2.5 random25 closed-loop sequences (gen25.py)")
  x = ap.parse_args()
  cave_bin = open(os.path.join(x.outdir, "cave.bin"), "rb").read()
  syms = E.syms_of(x.outdir)
  agg = collections.defaultdict(list)
  sagg = collections.defaultdict(list)
  stack = 0
  seed_stack = 0

  spec_diff = []                             # ticks where the build and the spec differ (sequence ends there)

  def feed(p, seq, side=None, tag=None):
    nonlocal stack, seed_stack
    first = True
    for ti, inp in enumerate(seq):
      if side:
        side.before(p.ref, inp)
      try:
        mc_before = p.ref.st("mode_class") if p.ref.st("magic") == C.STATE_MAGIC else None
      except Exception:                      # noqa: BLE001
        mc_before = None
      p.seed_rec = None
      try:
        o, got_tx, errs = p.tick(inp)
      except (A.WidthError, A.SpecError):
        return                               # spec undefined from here (a corrupted block; reported by ticks.py)
      if side:
        side.after(inp, o)
      if p.seed_rec is not None:            # revision 2.5: the seed entry ran on this tick
        cy, stp, msp = p.seed_last
        sagg[p.seed_rec["why"]].append((stp, cy))
        seed_stack = max(seed_stack, SP_TOP - msp)
      if got_tx is None:
        continue
      if errs:
        # revision 2.5: not a cost; recorded and the sequence ends (ticks.py is the proof). The known case is a
        # mode_class poked outside {0, 1} (C gates state_ok on mode_prev != 0, spec 2.5 on == 1; spec 2.5.1 aligns)
        spec_diff.append({"seq": tag, "tick": ti, "mode_class_before": mc_before,
                          "poke": [list(x) for x in inp.get("poke", ())][:4], "errs": [e[:90] for e in errs[:2]]})
        return
      tx = "no tx"
      if got_tx:
        tx = "closing tx" if p.ref.forced else "tx"
        if p.ref.forced and o["mode_class"] == 0:
          tx = "closing tx (leaving angle mode)"
      k = (classify(p, o, first), tx)
      agg[k].append((p.emu.steps, p.emu.cycles))
      w = [a for _, a, n, _ in p.emu.writes() if SP_TOP - 0x800 <= a < SP_TOP]
      if w:
        stack = max(stack, SP_TOP - min(w))
      first = False
  for name in sorted(S.SCENARIOS):
    doc = json.load(open(os.path.join(GOLD, f"ticks_{name}.json")))
    fill = bytes.fromhex(doc["init_fill"]) if doc["init_fill"] else None
    feed(Pair(cave_bin, syms, S.cal_blob(doc["cal_overrides"]), fill, ClosingRef), S.dec_inputs(doc["inputs"]))
  for cal in sorted(TP.CALS):
    for k in range(4):
      r = random.Random(0xC057 + k)
      feed(Pair(cave_bin, syms, TP.CALS[cal], None, ClosingRef), TP._gap_sequence(r, 400) if k % 2 else H.random_sequence(r, 400))
  # revision 2.2: the steering-heavy sequences (speed flag, bursts, near-lock, restarts with refusals)
  for cal in sorted(CALS22):
    for fam, side in FAMILIES22.items():
      for k in range(2):
        feed(Pair(cave_bin, syms, CALS22[cal], None, ClosingRef),
             gen22.steer_sequence(random.Random(0xC22 + 31 * k + 7 * side + sum(map(ord, cal))), 1500, near_lock=side))
  # revision 2.3: random A / F tables and flags on saturating sequences through the knots (gen23)
  for kind in gen23.KINDS:
    for j in range(2):
      blob, _ = gen23.random_cal23(random.Random(0xC23 + 1009 * j + 31 * gen23.KINDS.index(kind)), kind)
      feed(Pair(cave_bin, syms, blob, None, ClosingRef), gen23.sat_sequence(random.Random(0xC2323 + 7 * j), 1500))
  # revision 2.4: gaps, forced words, overruns, flips, calibration flips, stock exits (gen24)
  g24 = gen24.cals()
  for fam in gen24.FAMILIES:
    for cal in sorted(g24):
      feed(Pair(cave_bin, syms, g24[cal], None, ClosingRef),
           gen24.sequence(random.Random(0xC24 + 977 * gen24.FAMILIES.index(fam) + sum(map(ord, cal))), 1000, fam, g24[cal]),
           gen24.StockSide(), tag=f"gen24 {fam} {cal}")
  # revision 2.5: the seed goldens and closed-loop random25 runs (seed entry and main cave, stops and pull-aways)
  for fn in sorted(f for f in os.listdir(GOLD) if f.startswith("seed_") and f.endswith(".json")):
    doc = json.load(open(os.path.join(GOLD, fn)))
    feed(Pair(cave_bin, syms, S.cal_blob(doc["cal"]), None, ClosingRef), L.dec(doc["inputs"]))
  for k in range(x.rand25):
    cal, inputs, _ = gen25.sequence(random.Random(0xC25 + 7919 * k), 6000)
    if inputs is not None:
      feed(Pair(cave_bin, syms, S.cal_blob(cal), None, ClosingRef), inputs)
  out = {}
  for k in sorted(agg):
    v = agg[k]
    st = sorted(s for s, c in v)
    cy = sorted(c for s, c in v)
    out[f"{k[0]} / {k[1]}"] = {"calls": len(v), "steps_median": st[len(st) // 2], "steps_max": st[-1],
                               "cycles_median": cy[len(cy) // 2], "cycles_p99": cy[min(len(cy) - 1, int(0.99 * len(cy)))],
                               "cycles_max": cy[-1]}
  out["stack_bytes_max_below_entry_sp"] = stack
  for k in sorted(sagg):
    v = sagg[k]
    st = sorted(s for s, c in v)
    cy = sorted(c for s, c in v)
    out[f"seed entry / {k}"] = {"calls": len(v), "steps_median": st[len(st) // 2], "steps_max": st[-1],
                                "cycles_median": cy[len(cy) // 2],
                                "cycles_p99": cy[min(len(cy) - 1, int(0.99 * len(cy)))], "cycles_max": cy[-1]}
  out["seed_stack_bytes_max_below_entry_sp"] = seed_stack
  out["spec_differences_sequence_ended"] = spec_diff
  # per-class worst against the lead targets (revision 2.5): steering <= about 6000 cycles, stock-mode <= about 2000
  worst = lambda pre: max([v["cycles_max"] for k, v in out.items() if k.startswith(pre)], default=None)  # noqa: E731
  out["targets"] = {"steering_worst": worst("steering /"), "steering_target": 6000,
                    "stock_worst": worst("stock /"), "stock_target": 2000,
                    "stock_no_tx_median": out.get("stock / no tx", {}).get("cycles_median")}
  for k, v in out.items():
    print(f"{k:28s} {v}")
  if x.json:
    out["spec_id"] = E.SPEC_ID
    json.dump(out, open(x.json, "w"), indent=1)


if __name__ == "__main__":
  main()
