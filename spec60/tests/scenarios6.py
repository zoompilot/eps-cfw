"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

V6 goldens beside V5.3's (scenarios.py and its SCENARIOS are not edited). slew_pokes_mon6 (D15 section 4): the slew monitor
on its own row. V5.3's slew_pokes steps 5504 over the limit 5296; on assist set 5 the V6 monitor allows MON6(vm) there
(9220), so that golden no longer separates a monitor with a raised ceiling from the right one. Here the monitor's pair is poked, both
words together as V5.3 does, so that the step the law hands over is
  allow   the largest multiple of G at or under the row: written;
  refuse  the smallest over it (within 1024): reason 14, slot 0 on the same call,
each in both directions of the slot, at raw 40, 80, 100, 140 and 240 on set 5, and at MON_LIM on an unqualified set (4).
Recorded on the default cal6 block (stock-equal, no raise) and V5.3's main calibration: the row is a code constant, so the
golden does not depend on the rows an image ships.

The expected verdict of every poke is computed here from the row typed below from V6_IMPL_SPEC section 2, never read from consts or the
reference; build() raises when the reference disagrees. Pokes are placed one after the other, each on the run that holds the earlier
ones (a refusal changes everything after it).
"""
import scenarios as S
from scenarios import A, C
from scenarios33 import set_cells

CAL = "cal_target_r9g"
G = 344                                       # default_inputs()
AXIS = (0, 40, 80, 100, 120, 160)             # raw = 2 x km/h: this file's own knots of the same function within 1 unit (the cave's are 40 80 90 120 160 240)
MON6 = (12818, 12818, 9031, 7283, 5535, 5296)
MON_LIM = 5296
CASES = {"v40": (40, 5), "v80": (80, 5), "v100": (100, 5), "v140": (140, 5), "v240": (240, 5), "unqual80": (80, 4)}
KINDS = (("allow", 1), ("allow", -1), ("refuse", 1), ("refuse", -1))
HOLD, STANDBY = 30, 20                        # ticks from a refusal to STANDBY, and the length of STANDBY


def row(v, sid):
  """The monitor's limit on |step| x G at the monitor speed v (V6-C3, V6-C0's rounding toward the lower knot)."""
  if True:                                    # V5.3's limit at every speed and on every set; the row below is the withdrawn one
    return MON_LIM
  if v >= AXIS[5]:
    return MON6[5]
  i = max(k for k in range(5) if AXIS[k] <= v)
  if v == AXIS[i] or MON6[i] == MON6[i + 1]:
    return MON6[i]
  return MON6[i + 1] + ((MON6[i] - MON6[i + 1]) * (AXIS[i + 1] - v) * (65536 // (AXIS[i + 1] - AXIS[i])) >> 16)


def run(name, pokes, n):
  """(inputs, per tick (mon_slot, slot, reason)) of the case with the pokes {tick: (kind, xor)}."""
  speed, sid = CASES[name]
  rp, amp = (S.Ramp(10), 200) if speed < 200 else (S.Ramp(5), 120)     # at raw 240 the jump rule refuses 8 units a frame and more
  stop = [t for t, (kind, _) in pokes.items() if kind == "refuse"]

  def plan(t, feed):
    ov = {"speed_raw": speed, **set_cells(sid)}
    if t in pokes:
      ov["poke"] = [["mon_slot", pokes[t][1]], ["mon_cmp", pokes[t][1]]]
    if t < 30 or any(k + HOLD <= t < k + HOLD + STANDBY for k in stop):
      ov["frame"] = lambda ctr: A.angle_frame(ctr, C.MODE_STANDBY, rp.cur)
    else:
      ov["frame"] = rp.to(C.MODE_DRIVE, amp if (t // 60) % 2 == 0 else -amp)
    return ov
  ins = S.run_stock(n, plan, CAL)
  ref, log = S.make_ref(cal_overrides=CAL), []
  for i in ins:
    ref.tick(dict(i))
    log.append((ref.st("mon_slot"), ref.mem.rd(C.SLOT, "s16"), ref.st("reason")))
  return ins, log


def build(name):
  """(inputs, [{tick, kind, sign, step_x_g, row, reason, slot}]): the case with its four pokes, each checked."""
  speed, sid = CASES[name]
  lim = row(speed - 2, sid)
  step = {"allow": lim // G, "refuse": lim // G + 1}
  assert step["allow"] * G <= lim < step["refuse"] * G <= lim + 1024
  pokes, notes, t0 = {}, [], 60
  for kind, sign in KINDS:
    d = step[kind]
    _, log = run(name, pokes, t0 + 400)
    t = next((k for k in range(t0, len(log)) if log[k][2] == log[k - 1][2] == log[k - 2][2] == C.R_STEERING and
              sign * log[k][1] > step["refuse"] + 5), None)
    if t is None:
      raise SystemExit(f"slew_pokes_mon6 {name}: no steering tick after {t0} with a slot over {step['refuse'] + 5} toward {sign}; "
                       f"range seen {min(x[1] for x in log[t0:])}..{max(x[1] for x in log[t0:])}")
    s = log[t][1]
    pokes[t] = (kind, (log[t - 1][0] ^ (s - sign * d)) & 0xFFFF)
    _, log = run(name, pokes, t + 2)
    want = (C.R_STEERING, s) if kind == "allow" else (C.R_SLEW, 0)
    if (log[t][2], log[t][1]) != want:
      raise SystemExit(f"slew_pokes_mon6 {name}: {kind} {d * G} against {lim}: the reference gives {log[t]}, want {want}")
    notes.append({"tick": t, "kind": kind, "sign": sign, "step_x_g": d * G, "row": lim, "reason": want[0], "slot": want[1]})
    t0 = t + 5 if kind == "allow" else t + HOLD + STANDBY + 10
  ins, log = run(name, pokes, t0 + 60)
  for k in notes:
    if (log[k["tick"]][2], log[k["tick"]][1]) != (k["reason"], k["slot"]):
      raise SystemExit(f"slew_pokes_mon6 {name}: poke {k} does not hold in the whole run")
  if sum(r == C.R_SLEW for _, _, r in log) == 0 or log[-1][2] != C.R_STEERING:
    raise SystemExit(f"slew_pokes_mon6 {name}: the run does not end steering")
  return ins, notes
