"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

WP5 proposed override-law calibration, in the spec's units (consts.CAL_DEFAULT names). Torque in 0xFFF8500C units,
25.6 per 0x240 count; gains Q16; times in 4 ms ticks. Data behind each value: REPORT.md section 4.

Run `python3 -B cal_wp5.py` to print the three sets and show that consts.validate_cal accepts each.
Nothing here is ready for a car: law feel with a hand on the wheel cannot be known from logs or a bench.
"""
import sys
sys.dont_write_bytecode = True
import os

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "spec"))
import consts as C  # noqa: E402  (read-only)

U = 25.6   # units per 0x240 count

RECOMMENDED = {
  "law_t0": 461,          # 18 counts: hands-off (strict) never above it for more than 3 ticks; resting p90 16.5
  "law_t1": 538,          # 21 counts: reach the shelf
  "law_shelf_q16": 32768, # 0.5
  "law_t2": 614,          # 24 counts: leave the shelf
  "law_t3": 717,          # 28 counts: floor 0, below the stock 768 (30 counts)
  "law_floor_q16": 0,
  "law_dn_q16": 4096,     # full to 0 in 16 ticks (64 ms)
  "law_up_q16": 256,      # 0 to full in 256 ticks (1.02 s); dn/up = 16
  "law_hi": 717,          # latch level = t3
  "law_latch_n": 13,      # 52 ms
  "law_toff": 384,        # 15 counts: about the resting-hand p90, so a resting hand lets the latch go
  "law_release_n": 50,    # 0.2 s
  "t_freeze": 256,        # 10 counts
}

CONSERVATIVE = dict(RECOMMENDED, **{   # yields earlier, recovers slower, releases later
  "law_t0": 384, "law_t1": 461, "law_t2": 538, "law_t3": 640, "law_hi": 640,
  "law_dn_q16": 4096, "law_up_q16": 192, "law_latch_n": 13, "law_toff": 256, "law_release_n": 75, "t_freeze": 205,
})

PERMISSIVE = dict(RECOMMENDED, **{     # yields later, fewer false reductions, fights the hand more
  "law_t0": 538, "law_t1": 614, "law_t2": 666, "law_t3": 742, "law_hi": 742,
  "law_dn_q16": 4096, "law_up_q16": 256, "law_latch_n": 20, "law_toff": 358, "law_release_n": 50, "t_freeze": 307,
})

SETS = {"recommended": RECOMMENDED, "conservative": CONSERVATIVE, "permissive": PERMISSIVE}

# No-shelf variants (Honda review rows 12 and 16: a partial-authority shelf with a hand on the wheel rang and ground on
# their car, and we have no hands-on plant). Inside the spec's structure: t1 = t2 at the midpoint and the shelf value
# on the straight line, so GT falls monotonically and linearly from t0 to t3 with no dwell.
def _noshelf(d):
  m = (d["law_t0"] + d["law_t3"]) // 2
  sh = (C.Q16 * (d["law_t3"] - m)) // (d["law_t3"] - d["law_t0"])
  return dict(d, law_t1=m, law_t2=m, law_shelf_q16=sh)


NOSHELF = {"recommended, no shelf": _noshelf(RECOMMENDED), "conservative, no shelf": _noshelf(CONSERVATIVE),
           "permissive, no shelf": _noshelf(PERMISSIVE)}
ALL = dict(SETS, **NOSHELF)


def full(name_or_dict):
  d = ALL[name_or_dict] if isinstance(name_or_dict, str) else name_or_dict
  cal = C.cal_values(d)
  C.validate_cal(cal)
  return cal


if __name__ == "__main__":
  for name, d in ALL.items():
    cal = full(d)
    blob = C.serialise_cal(cal)
    print(f"{name}: validate_cal OK, block {len(blob)} bytes, slopes {C.law_slopes(cal)}")
    for k, v in d.items():
      extra = f" ({v / U:.1f} counts)" if k in ("law_t0", "law_t1", "law_t2", "law_t3", "law_hi", "law_toff", "t_freeze") else ""
      extra = extra or (f" ({v / C.Q16:.3f})" if k.endswith("_q16") else f" ({v * 4} ms)" if k.endswith("_n") else "")
      print(f"  {k:16s} {v:6d}{extra}")
    left = [k for k in C.placeholders(cal) if k.startswith("law") or k == "t_freeze"]
    print("  law placeholders left:", left or "none")
