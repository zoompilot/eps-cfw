#!/usr/bin/env python3
"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Write the recorded drives of golden/rev6: python3 tests/make_golden.py, from the folder spec.

Each one is a drive on the default calibration, with stock's torque limit. At four ticks the slew monitor's memory of the
last slot is changed, so that the step the law asks for, times G, is
  allow   the largest multiple of G inside the monitor's limit: the slot is written,
  refuse  the smallest one outside it: reason SLEW and slot 0 on the same call,
each toward both sides. The limit is typed here and not read from consts.py, and a drive is written only if the model
agrees with it. The pokes are placed one after the other, because a refusal changes everything that follows.
"""
import json
import os

import scenarios as S
from helpers import A, C, STEER, set_cells

GOLDEN = os.path.join(S.HERE, "golden", "rev6")
G = 344                                       # stock's gain in default_inputs()
LIMIT = 5296                                  # the monitor's limit on |step| x G
CASES = {"v40": (40, 5), "v80": (80, 5), "v100": (100, 5), "v140": (140, 5), "v240": (240, 5), "set4_80": (80, 4)}
KINDS = (("allow", 1), ("allow", -1), ("refuse", 1), ("refuse", -1))
HOLD, STANDBY = 30, 20                        # ticks from a refusal to STANDBY, and of STANDBY


def path_of(name):
  return os.path.join(GOLDEN, f"ticks_slew_pokes_mon6_{name}.json")


def run(name, pokes, n):
  """(inputs, [(mon_slot, slot, reason)]) of a case with the pokes {tick: (kind, xor)}."""
  speed, set_id = CASES[name]
  ramp, amp = (S.Ramp(10), 200) if speed < 200 else (S.Ramp(5), 120)    # at 120 km/h larger steps would be refused
  stops = [t for t, (kind, _) in pokes.items() if kind == "refuse"]

  def plan(t, feed):
    ov = {"speed_raw": speed, **set_cells(set_id)}
    if t in pokes:
      ov["poke"] = [["mon_slot", pokes[t][1]], ["mon_cmp", pokes[t][1]]]
    if t < 30 or any(k + HOLD <= t < k + HOLD + STANDBY for k in stops):
      ov["frame"] = lambda ctr: A.angle_frame(ctr, C.MODE_STANDBY, ramp.cur)
    else:
      ov["frame"] = ramp.to(C.MODE_DRIVE, amp if (t // 60) % 2 == 0 else -amp)
    return ov
  inputs = S.run_drive(n, plan, S.GOLDEN_CAL)
  ref, log = S.make_ref(S.GOLDEN_CAL), []
  for i in inputs:
    ref.tick(dict(i))
    log.append((ref.st("mon_slot"), ref.mem.rd(C.SLOT, "s16"), ref.st("reason")))
  return inputs, log


def build(name):
  """(inputs, notes on the four pokes)."""
  step = {"allow": LIMIT // G, "refuse": LIMIT // G + 1}
  pokes, notes, start = {}, [], 60
  for kind, sign in KINDS:
    d = step[kind]
    _, log = run(name, pokes, start + 400)
    # a tick well inside a stretch of steering, with a slot larger than the step
    t = next(k for k in range(start, len(log))
             if log[k][2] == log[k - 1][2] == log[k - 2][2] == STEER and sign * log[k][1] > step["refuse"] + 5)
    s = log[t][1]
    pokes[t] = (kind, (log[t - 1][0] ^ (s - sign * d)) & 0xFFFF)
    _, log = run(name, pokes, t + 2)
    want = (STEER, s) if kind == "allow" else (C.R_SLEW, 0)
    if (log[t][2], log[t][1]) != want:
      raise SystemExit(f"{name}: {kind} {d * G} against {LIMIT}: the model gives {log[t]}, not {want}")
    notes.append({"tick": t, "kind": kind, "sign": sign, "step_x_g": d * G, "row": LIMIT, "reason": want[0],
                  "slot": want[1]})
    start = t + 5 if kind == "allow" else t + HOLD + STANDBY + 10
  inputs, log = run(name, pokes, start + 60)
  if any((log[k["tick"]][2], log[k["tick"]][1]) != (k["reason"], k["slot"]) for k in notes) or log[-1][2] != STEER:
    raise SystemExit(f"{name}: the whole drive does not do what its parts did")
  return inputs, notes


def doc(name):
  """The content of a golden file."""
  inputs, notes = build(name)
  return {"scenario": f"slew_pokes_mon6_{name}", "init_fill": None, "cal_overrides": S.GOLDEN_CAL, "pokes": notes,
          "inputs": S.enc_inputs(inputs), "expect": S.replay(S.make_ref(S.GOLDEN_CAL), inputs)}


def main():
  os.makedirs(GOLDEN, exist_ok=True)
  for name in CASES:
    d = doc(name)
    with open(path_of(name), "w") as f:
      json.dump(d, f, indent=None, separators=(",", ":"))
    print(f"{d['scenario']}: {len(d['inputs'])} ticks, pokes at {[k['tick'] for k in d['pokes']]}")


if __name__ == "__main__":
  main()
