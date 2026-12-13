"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

WP6 proof 2, revision 2.5 corpus "random25": closed-loop runs of the spec's stock-LKAS harness (spec tests/lkas_model.run:
the stock state machine around the engage debounce, the fade, a reduced openpilot sender, the seed routine and the
main cave, closed loop) with random drives, so seeds are reached at random, plus attacks on the seed path. The run's
recorded inputs are then replayed open loop by ticks.py (Pair: seed routine and main cave on the emulator next to
the spec, tick by tick), exactly as the 14 seed goldens are.

A sequence is: a calibration (first_drive N 125; target_r5 N 125; target_r5 N 25; fd_r5 N 125; first_drive with seed_n 750 (off); or
first_drive with a random seed_n in 25..750), a speed profile with 1 to 4 events among full stops of random length
(0.1 s to 12 s), creeps with dips to 0.2 km/h, and slow pull-aways, with random accelerations; a random wheel target;
and random attacks: half on a seed tick of an attack-free run of the same drive +-2 ticks (a profile pull-away, speed
word reaching 2, when that run never seeds), a third within 200 ticks of one, the rest anywhere:
  seed_flip   one bit of one SEED_SNAPSHOT word flipped in the routine's read on that call (RAM restored after)
  seed_poke   one bit of the routine's own block flipped in RAM before the call
  r14_xor     one bit of the speed word r14 flipped on that call
  permit      one bit of the main block's permit or permit_cmp flipped before the tick
  f211        a 0x211 byte set for 1-40 ticks
  speed_bad   0xFFF8A168 set for 1-60 ticks
  ovr         a driver override (6 -> 3) on one tick
  cal_seed_n  one bit of seed_n or seed_n_cmp flipped in flash (rare: the calibration then fails the scrub)
  disengage   openpilot not engaged for 20-300 ticks (STANDBY frames)
Some sequences use stock torque frames throughout (stock_frames: the routine must never seed).
Harness only, not the spec. The spec's own harness decides everything on the reference side.
"""
import random

import consts as C
import engage_seed as ES
import lkas_model as L

CALS = {
  "first_drive": "cal_first_drive",
  "target_r5": "cal_target_r5",                    # 2026-12-06: the owner's first car image (CAL_ID 0xF272, N 125)
  "target_r5_n25": ["cal_target_r5", {"seed_n": 25}],
  "fd_r5": "cal_fd_r5",
  "off_750": ["cal_first_drive", {"seed_n": 750}],
}
if getattr(C, "BUILD_ID", 0) >= 0x0C:   # revision 2.6.0 (as the r8_trial corpus): the R8 and FB0 calibrations
  CALS.update({"target_r8": "cal_target_r8", "target_fb0": "cal_target_fb0"})
ATTACKS = ("seed_flip", "seed_poke", "r14_xor", "permit", "f211", "speed_bad", "ovr", "cal_seed_n", "disengage")
ATTACK_W = (6, 3, 3, 3, 2, 2, 1, 0.3, 1)            # read flips most often; a flash flip ends the seeding for good


def profile(rng):
  """(segments, kinds): a random drive. Starts steering at 10-30 km/h."""
  v = rng.uniform(10, 30)
  segs = [(rng.randint(150, 300), v, v)]
  kinds = []
  for _ in range(rng.randint(1, 4)):
    k = rng.choice(("stop", "stop", "stop", "creep", "slow_go"))
    kinds.append(k)
    if k == "stop":
      segs.append((rng.randint(80, 400), v, 0))
      segs.append((rng.choice((25, 50, 200, 200, 500, 1000, 3000)) + rng.randint(0, 50), 0, 0))
      v2 = rng.uniform(5, 25)
      acc = rng.uniform(1.0, 7.2)                       # km/h per s
      segs.append((max(1, int(v2 / acc / C.TICK_S)), 0, v2))
      v = v2
    elif k == "creep":
      segs.append((rng.randint(50, 200), v, 3))
      for _ in range(rng.randint(1, 3)):
        segs += [(rng.randint(30, 80), 3, 0.2), (rng.randint(1, 30), 0.2, 0.2), (rng.randint(30, 80), 0.2, 3),
                 (rng.randint(50, 250), 3, 3)]
      v = 3
    else:                                               # a stop, then a very slow pull-away through words 1-3
      segs.append((rng.randint(80, 300), v, 0))
      segs.append((rng.randint(25, 300), 0, 0))
      segs.append((rng.randint(300, 900), 0, 2.0))
      segs.append((rng.randint(100, 300), 2.0, 10))
      v = 10
    segs.append((rng.randint(200, 700), v, v))
  return segs, kinds


def pullaways(prof, n):
  """Ticks where the speed word reaches 2 coming from below 2."""
  out, prev = [], None
  for t in range(n):
    w = L.speed_word(prof(t))
    if prev is not None and prev < 2 <= w:
      out.append(t)
    prev = w
  return out


def sequence(rng, max_ticks):
  """One random25 run. Returns (cal, inputs, desc), or (cal, None, desc) if the spec harness raised."""
  cal_key = rng.choice(list(CALS) + ["random_n"])
  if cal_key == "random_n":
    cal = ["cal_first_drive", {"seed_n": rng.choice((25, 26, rng.randint(25, 750), 749, 750))}]
  else:
    cal = CALS[cal_key]
  segs, kinds = profile(rng)
  n = min(max_ticks, sum(s[0] for s in segs))
  prof = L.profile(segs)
  pa = pullaways(prof, n)
  torque = rng.random() < 0.12
  # anchor the attacks on the ticks where the spec seeds in an attack-free run of the same drive (the routine's speed
  # word lags the profile, so the profile's pull-away ticks rarely are the decision tick); profile pull-aways otherwise
  amp = rng.randint(20, 300)
  per = rng.randint(200, 1500)
  desired = (lambda t, amp=amp, per=per: amp if (t // per) % 2 else -amp)
  try:
    _, recs0 = L.run(cal, n, prof, desired01=desired, torque_frames=torque, events=lambda t: None)
    seed_ticks = [t for t, r in enumerate(recs0) if r["seed"]["wrote"] is not None]
  except Exception:                                     # noqa: BLE001
    seed_ticks = []
  anchors = seed_ticks or pa
  n_att = rng.randint(0, 6)
  events = {}
  att_count = {}

  def near():
    u = rng.random()
    if anchors and u < 0.5:                             # on the decision tick or next to it
      return max(0, min(n - 1, rng.choice(anchors) + rng.randint(-2, 2)))
    if anchors and u < 0.85:
      return max(0, min(n - 1, rng.choice(anchors) + rng.randint(-200, 200)))
    return rng.randrange(n)
  for _ in range(n_att):
    a = rng.choices(ATTACKS, ATTACK_W)[0]
    t0 = near()
    att_count[a] = att_count.get(a, 0) + 1
    if a == "seed_flip":
      addr, kind = rng.choice(ES.SEED_SNAPSHOT)
      bits = 8 * {"u8": 1, "u16": 2, "u32": 4}[kind]
      events.setdefault(t0, {})["seed_flip"] = (addr, kind, 1 << rng.randrange(bits))
    elif a == "seed_poke":
      events.setdefault(t0, {})["seed_poke"] = [[rng.randrange(C.SEED_SIZE), 1 << rng.randrange(8)]]
    elif a == "r14_xor":
      events.setdefault(t0, {})["r14_xor"] = 1 << rng.randrange(16)
    elif a == "permit":
      events.setdefault(t0, {})["poke"] = [[rng.choice(("permit", "permit_cmp")), 1 << rng.randrange(16)]]
    elif a == "f211":
      v = [0, 0, 0]
      v[rng.randrange(3)] = 1 << rng.randrange(8)
      for t in range(t0, min(n, t0 + rng.randint(1, 40))):
        events.setdefault(t, {})["f211"] = tuple(v)
    elif a == "speed_bad":
      for t in range(t0, min(n, t0 + rng.randint(1, 60))):
        events.setdefault(t, {})["speed_bad"] = 1
    elif a == "ovr":
      events.setdefault(t0, {})["ovr"] = True
    elif a == "cal_seed_n":
      off = C.CAL_OFFSETS[rng.choice(("seed_n", "seed_n_cmp"))][0] + rng.randrange(2)
      events.setdefault(t0, {})["cal_poke"] = [[off, 1 << rng.randrange(8)]]
    else:
      for t in range(t0, min(n, t0 + rng.randint(20, 300))):
        events.setdefault(t, {})["engaged"] = False
  desc = {"cal": cal_key if cal_key != "random_n" else f"seed_n {cal[1]['seed_n']}", "kinds": kinds, "ticks": n,
          "pullaways": len(pa), "anchor_seed_ticks": seed_ticks, "torque_frames": torque, "attacks": att_count}
  try:
    inputs, recs = L.run(cal, n, prof, desired01=desired, torque_frames=torque, events=lambda t: events.get(t))
  except Exception as e:                                # noqa: BLE001 (a spec exception ends the sequence; reported)
    desc["spec_raised"] = f"{type(e).__name__}: {str(e)[:120]}"
    return cal, None, desc
  # the harness's read flip is a property of the spec object in L.run; carry it into the recorded seed input, which
  # is what ticks.Pair.seed_pre applies to both sides on replay
  for t, ev in events.items():
    if "seed_flip" in ev and t < len(inputs):
      inputs[t]["seed_in"]["seed_flip"] = ev["seed_flip"]
  desc["spec_seeds"] = sum(1 for r in recs if r["seed"]["wrote"] is not None)
  desc["spec_why"] = {}
  for r in recs:
    w = r["seed"]["why"]
    desc["spec_why"][w] = desc["spec_why"].get(w, 0) + 1
  desc["state6_entries"] = sum(1 for a, b in zip(recs, recs[1:]) if a["lk"] != 6 and b["lk"] == 6)
  return cal, inputs, desc
