#!/usr/bin/env python3
"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Write tests/golden/rev6/ticks_slew_pokes_mon6_<case>.json from the V6 reference: REV27=1 V6=1 python3 -I tests/gen_golden6.py
Same document form as gen_golden.py's, plus "pokes" (scenarios6.build). The replay's reference: the default cal6 block, stock ROM word.
"""
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import scenarios as S  # noqa: E402
import scenarios6 as S6  # noqa: E402
from scenarios import C  # noqa: E402

GOLD6 = os.path.join(HERE, "golden", "rev6")


def doc(name):
  inputs, notes = S6.build(name)
  return {"scenario": f"slew_pokes_mon6_{name}", "init_fill": None, "cal_overrides": S6.CAL, "pokes": notes,
          "inputs": S.enc_inputs(inputs), "expect": S.replay(S.make_ref(cal_overrides=S6.CAL), inputs)}


def main():
  if not C.REV6:
    sys.exit("gen_golden6.py: V6 off (REV27=1 V6=1)")
  os.makedirs(GOLD6, exist_ok=True)
  for name in S6.CASES:
    d = doc(name)
    with open(os.path.join(GOLD6, f"ticks_{d['scenario']}.json"), "w") as fh:
      json.dump(d, fh, indent=None, separators=(",", ":"))
    print(f"{d['scenario']}: {len(d['inputs'])} ticks; " +
          "; ".join(f"{k['kind']} {'+-'[k['sign'] < 0]} {k['step_x_g']} / {k['row']} at {k['tick']}" for k in d["pokes"]))


if __name__ == "__main__":
  main()
