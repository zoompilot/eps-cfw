"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Revision 2.6.0: which of the new 2.6 lines a run exercises. Cover(AngleRef) counts, per steering tick: D past
+dlim / -dlim with e > 0 / e < 0 (the directional freeze and its unwinding branch), the dlim clamp of I binding
(i_max(v) > dlim and |I| reaching dlim), E_INT_SAT acting (|e| > 160 on an unfrozen tick), the filter on / off, and
reset_loop calls with a moving wheel (revision 2.6.2: and resets that
replace a non-flat history, and steering ticks with a non-flat history). python3 -I tests/r8_cover.py prints it for every golden scenario.
"""
import collections
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import scenarios as S  # noqa: E402
from scenarios import A, C  # noqa: E402


class Cover(A.AngleRef):
  def __init__(self, *a, **k):
    super().__init__(*a, **k)
    self.n = collections.Counter()

  def reset_loop(self, theta_a):
    # revision 2.6.2: a reset that changes the history (the prime replaces reads that differ from this call's)
    if self._snap is not None:
      m = self.rd(C.MOTOR_W, "s16")
      if any(self.st(f"wop_h{k}") != m for k in range(C.WOP_NH)):
        self.n["reset_with_history_differing"] += 1
      if m != 0:
        self.n["reset_with_motor_w_nonzero"] += 1
    super().reset_loop(theta_a)

  def stage_loop(self, theta_a, v_raw):
    i0 = self.st("i_q16")
    r = self.st("r_q8")
    e = A.ssat(A.sub(A.rtz(r, 8), theta_a), self.cal.s32("e_sat_a"))
    d_sat, tk = super().stage_loop(theta_a, v_raw)
    d, dl, i1 = self.st("d_pre"), self._dlim, self.st("i_q16")
    n = self.n
    n["steer"] += 1
    n["lpf_on" if self.flags() & C.FLAG_WOP_LPF else "lpf_off"] += 1
    if len({self.st(f"wop_h{k}") for k in range(C.WOP_NH)}) > 1:
      n["history not flat"] += 1
    if d > dl:
      n["d>dlim e>0" if e > 0 else "d>dlim e<0" if e < 0 else "d>dlim e=0"] += 1
      if e < 0 and i1 < i0:
        n["unwound while d>dlim"] += 1
    if d < -dl:
      n["d<-dlim e<0" if e < 0 else "d<-dlim e>0" if e > 0 else "d<-dlim e=0"] += 1
      if e > 0 and i1 > i0:
        n["unwound while d<-dlim"] += 1
    imx = self.interp("i_max_q16", v_raw)
    if imx > dl << 16:
      n["i_max>dlim"] += 1
      if abs(i1) == dl << 16:
        n["I at dlim"] += 1
    if abs(e) > C.E_INT_SAT and i1 != i0:
      n["integrating with |e|>E_INT_SAT"] += 1
    if self.st("g_auth") < C.Q16:
      n["auth ramp"] += 1
    return d_sat, tk


def main():
  for name, (fn, fill, cal) in sorted(S.SCENARIOS.items()):
    if not name.startswith("r8_") and name not in ("pd_loop",):
      continue
    doc = json.load(open(os.path.join(HERE, "golden", f"ticks_{name}.json")))
    ref = S.make_ref(Cover, cal_overrides=doc["cal_overrides"],
                     fill=bytes.fromhex(doc["init_fill"]) if doc["init_fill"] else None)
    S.replay(ref, S.dec_inputs(doc["inputs"]))
    print(name, dict(ref.n))


if __name__ == "__main__":
  main()
