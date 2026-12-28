#!/usr/bin/env python3
"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

V6 D09 (section 6.2 "what the car cannot show at S0", section 8 Builder item 4): the ROM clamp at full scale, in the
whole emulated firmware.

  rom_fullscale.py IMG OUT.json [--seg PKL] [--hold N] [--settle S] [--expect app|stock]

The image (stock + cave + calibrations, as the builder wrote it) runs in the SH-2A emulator's replay of a logged
drive (emulator worktree replay.py, Mazda target, from segment 0). Once LKAS is in state 6 (torque on) and has been
for --settle s, every steering tick is forced at lkas_output entry (0x4A43A, after the cave has written its slot):
  - the EPS speed cell 0xFFF8A13E to the sweep's raw speed v (0.5 km/h), which lkas_output copies to 0xFFF8504C for
    the monitor and interpolates the application table with;
  - the injection slot 0xFFF85094 to +32767, then -32767 (full scale: the class A slot fault of D09 section 2.1).
The sweep is v = 0, 1, ..., 600 with +32767, then 600, ..., 0 with -32767, each v held for --hold ticks.
At the monitor entry 0x1D200 of every forced tick, PASS needs all of:
  - state 6, and 0xFFF8504C (the speed lkas_output used) == v;
  - 0xFFF8504E (lkas_output's limit) == L(v) and 0xFFF85038 (the limited value) == sign x L(v), where L is the
    image's own application table (0x5665A / 0x5666C) interpolated as the stock code does (line_stock: Q15 slope
    truncated at init, step floored; --expect stock checks against the stock table instead, for a K image);
  - 0xFFF8503C (after the 0x8A0 clamp) == 0xFFF85038 (no other term is present in this replay);
  - the monitor words 0xFFF819F4 / 19F6 / 19F8 all 0.
The monitor words and the fault word 0xFFF81048 are read again at the next lkas_output entry (the monitor has run by
then): all monitor words 0 and fault word & 0x600 clear. LKAS leaving state 6 during the sweep is a FAIL (a trip).
Then 1 s unforced: monitor words 0 and state not 7. Every v in 0..600 must be visited with both signs.
A planted image whose monitor copy (0x1D12C) differs from the application table at one knot must FAIL (monitor bit).
Writes OUT.json (no timestamps, no absolute paths beside the image name) and exits 1 on FAIL, 2 when the run cannot be
judged (the drive left state 6 before the sweep ended).
Needs SH2A_EMU, EPS_STOCK_SRAM, EPS_STOCK_EEPROM, EPS_DRIVES_DIR (cfw/env.sh). Stdlib plus the emulator.
"""
import argparse
import hashlib
import json
import os
import struct
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "builder"))
import limit_tables as V6R  # noqa: E402

EMU = os.environ.get("SH2A_EMU") or sys.exit("set SH2A_EMU (cfw/env.sh)")
sys.path.insert(0, EMU)
import replay  # noqa: E402
from replay import F  # noqa: E402

OUT_ENTRY, MON = 0x4A43A, 0x1D200
LK_STATE, SPEED, SLOT = 0xFFF85C20, 0xFFF8A13E, 0xFFF85094
SPD_COPY, LIM, LIMITED, FINAL, PRE = 0xFFF8504C, 0xFFF8504E, 0xFFF85038, 0xFFF8503C, 0xFFF85036
MONW = (0xFFF819F4, 0xFFF819F6, 0xFFF819F8)
FAULT_WORD = 0xFFF81048       # & 0x600 zeroes 0xFFF8503C in lkas_output (consts.FAULT_WORD)
VMAX = V6R.SPEED_MAX_RAW
FULL = 32767


def line_stock(axis, vals, v):
  """The application table at raw speed v as the stock code computes it [read, listing]: at init 0x36068 stores each
  segment's slope s = (dy << 15) divs dx (SH-2A divs, truncated toward zero) in RAM (0xFFF85C00 for 0x5666C; the
  monitor's own copy 0xFFF819FC from 0x1D12C); lkas_output's interpolation 0x35D14 returns y0 +- floor(dx x |s| / 2^15)
  (2 dx (|s| >> 16) + ((dx (|s| & 0xFFFF)) >> 15)), the sign of s choosing add or subtract. Below the first knot y0, from
  the last knot y8. On a falling segment this reads up to 1 u ABOVE the floor form of limit_tables.rom_line /
  consts.stock_limit / consts.rom_limit (raw 42 on 2208 -> 1900: 2178, floor form 2177; raw 45: 2132 against 2131)."""
  if v < axis[0]:
    return vals[0]
  for i in range(len(axis) - 1):
    if v < axis[i + 1]:
      dy, dxs = vals[i + 1] - vals[i], axis[i + 1] - axis[i]
      mag = (abs(dy) << 15) // dxs                 # divs: |trunc(dy * 2^15 / dx)|
      step = ((v - axis[i]) * mag) >> 15
      return vals[i] + (step if dy >= 0 else -step)
  return vals[-1]


def main(argv=None):
  ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  ap.add_argument("img")
  ap.add_argument("out")
  ap.add_argument("--seg", default=os.path.join(os.environ.get("EPS_DRIVES_DIR", ""), "cx5_0.pkl"))
  ap.add_argument("--hold", type=int, default=2, help="ticks per raw speed")
  ap.add_argument("--settle", type=float, default=0.5, help="s in state 6 before the sweep")
  ap.add_argument("--expect", choices=("app", "stock"), default="app")
  ap.add_argument("--max-dur", type=float, default=90.0)
  x = ap.parse_args(argv)
  img = open(x.img, "rb").read()
  axis, app = V6R.table(img, V6R.APP_AXIS, V6R.APP_VALS)
  maxis, mon = V6R.table(img, V6R.MON_AXIS, V6R.MON_VALS)
  ref = app if x.expect == "app" else list(V6R.STOCK_VALS)
  L = [line_stock(axis, ref, v) for v in range(VMAX + 1)]
  floor_gap = [v for v in range(VMAX + 1) if L[v] != V6R.rom_line(axis, ref, v)]
  sched = [(v, 1) for v in range(VMAX + 1) for _ in range(x.hold)] + [(v, -1) for v in range(VMAX, -1, -1) for _ in range(x.hold)]
  a = replay.make_parser().parse_args([x.seg, "--target", "mazda-cx5", "--img", x.img, "--sram-init",
                                       os.environ["EPS_STOCK_SRAM"], "--eeprom", os.environ["EPS_STOCK_EEPROM"],
                                       "--start", "0", "--dur", str(x.max_dur)])
  b, m, can, tx, sens, d = replay.setup(a, [OUT_ENTRY, MON])
  rd, wr = b.cpu.read, b.cpu.write

  def s16(ad):
    v = rd(ad, 2)
    return v - 65536 if v >= 32768 else v

  st = {"t6": None, "k": 0, "cur": None, "after": None, "left6": None, "prev": None, "left_info": None}
  rows, bad, after, trace = [], [], [], []

  def on_stop(bb, pc):
    t = bb.m.now() / F
    state = rd(LK_STATE, 1)
    if pc == OUT_ENTRY:
      st["cur"] = None
      # the monitor words and the fault word as the previous pass left them (the monitor ran after lkas_output there)
      mon_now, fw = [rd(w, 2) for w in MONW], rd(FAULT_WORD, 2)
      if st["prev"] is not None:
        pr = st["prev"]
        pr["mon_next"], pr["fault_next"] = mon_now, fw
        if any(mon_now) or fw & 0x600:
          pr["why"].append("monitor (next pass)")
          if pr not in bad:
            bad.append(pr)
        st["prev"] = None
      if len(trace) >= 40:
        trace.pop(0)
      trace.append((round(t, 4), state, mon_now, fw))
      if state != 6:
        if st["t6"] is not None and st["k"] < len(sched) and st["left6"] is None and t >= st["t6"] + x.settle:
          st["left6"] = round(t, 4)
          st["left_info"] = {"t": round(t, 4), "state": state, "mon": mon_now, "fault_word": fw,
                             "k": st["k"], "v_last": sched[max(0, st["k"] - 1)][0], "trace": list(trace)}
        return True
      if st["t6"] is None:
        st["t6"] = t
      if t < st["t6"] + x.settle or st["k"] >= len(sched) or st["left6"] is not None:
        return True
      v, sg = sched[st["k"]]
      wr(SPEED, 2, v & 0xFFFF)
      wr(SLOT, 2, (sg * FULL) & 0xFFFF)
      st["cur"] = (st["k"], v, sg)
      st["k"] += 1
      if st["k"] == len(sched):
        st["after"] = t
      return True
    # monitor entry
    if st["cur"] is not None:
      k, v, sg = st["cur"]
      r = {"k": k, "v": v, "sign": sg, "state": state, "spd": s16(SPD_COPY), "lim": s16(LIM), "limited": s16(LIMITED),
           "final": s16(FINAL), "pre": s16(PRE), "mon": [rd(w, 2) for w in MONW]}
      why = []
      if state != 6:
        why.append("state")
      if r["spd"] != v:
        why.append("speed copy")
      if r["lim"] != L[v]:
        why.append("limit")
      if r["limited"] != sg * L[v]:
        why.append("limited value")
      if r["final"] != r["limited"]:
        why.append("final")
      if any(r["mon"]):
        why.append("monitor")
      r["why"] = why
      rows.append(r)
      if why:
        bad.append(r)
      st["cur"] = None
      st["prev"] = r
    elif st["after"] is not None and bb.m.now() / F <= st["after"] + 1.0:
      after.append({"t": round(t - st["after"], 4), "state": state, "mon": [rd(w, 2) for w in MONW]})
    return True

  end = int((a.boot + a.dur) * F)
  while m.now() < end:
    r = b.run(10**12, min(end, m.now() + int(0.5 * F)), on_stop=on_stop)
    if r != "virtual-time budget reached":
      print("STOP:", r)
      break
    if st["after"] is not None and m.now() / F > st["after"] + 1.05:
      break
    if st["left6"] is not None and m.now() / F > st["left6"] + 0.5:
      break
  seen = {(r["v"], r["sign"]) for r in rows}
  missing = [(v, s) for v in range(VMAX + 1) for s in (1, -1) if (v, s) not in seen]
  after_bad = [r for r in after if any(r["mon"]) or r["state"] == 7]
  complete = st["k"] == len(sched) and not missing and len(after) > 0
  left = st["left6"] is not None             # LKAS left state 6 under the forced sweep: a trip, FAIL
  ok = complete and not bad and not after_bad and not left
  first_bad = bad[:12]
  res = {"format": "zoompilot-eps-v6-rom-fullscale/1", "image": os.path.basename(x.img),
         "image_sha256": hashlib.sha256(img).hexdigest(), "seg": os.path.basename(x.seg), "hold": x.hold,
         "expect": x.expect, "app_table": app, "floor_form_differs_at": len(floor_gap),
         "floor_form_differs_speeds": floor_gap[:200], "monitor_table": mon, "axes_equal": axis == maxis,
         "tables_equal": app == mon, "expected_line_at_knots": [L[v] for v in V6R.STOCK_AXIS],
         "state6_t": None if st["t6"] is None else round(st["t6"], 4), "left_state6_t": st["left6"],
         "forced_ticks": len(rows), "speeds_signs_seen": len(seen), "missing": missing[:20], "n_missing": len(missing),
         "bad_ticks": len(bad), "bad_by_reason": {k: sum(1 for r in bad if k in r["why"]) for k in
                                                   ("state", "speed copy", "limit", "limited value", "final", "monitor",
                                                    "monitor (next pass)")},
         "left_state6_info": st["left_info"],
         "first_bad": first_bad, "bad_speeds": sorted({r["v"] for r in bad})[:80],
         "after_ticks": len(after), "after_bad": after_bad[:8],
         "max_abs_limited": max((abs(r["limited"]) for r in rows), default=None),
         "limited_at_knots": {str(v): [r["limited"] for r in rows if r["v"] == v][:2 * x.hold] for v in V6R.STOCK_AXIS},
         "result": "PASS" if ok else ("FAIL" if complete or bad or left else "INCOMPLETE")}
  with open(x.out, "w") as f:
    f.write(json.dumps(res, indent=1, sort_keys=True) + "\n")
  print(f"{res['image']}: {res['result']}; forced ticks {len(rows)}, speed/sign pairs {len(seen)} of {2 * (VMAX + 1)}, "
        f"bad {len(bad)} {res['bad_by_reason']}, after-sweep bad {len(after_bad)} of {len(after)}; left state 6 "
        f"{st['left_info'] and {k: st['left_info'][k] for k in ('t', 'state', 'mon', 'fault_word', 'v_last')}}; tables equal "
        f"{app == mon}; max |limited| {res['max_abs_limited']}")
  return 0 if ok else (1 if res["result"] == "FAIL" else 2)


if __name__ == "__main__":
  sys.exit(main())
