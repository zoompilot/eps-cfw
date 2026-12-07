"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

rev3 follow-up: cal_fd_v3. Gains: cal_perf_v2 with the 120 km/h knot at kp 6 (was 10), which restores GM >= 6 dB on
the stress members s_damp_half / s_k_old at 36 ms (stressfix.json, candidate s6b; dev 25-45 m/s error +2.4 %).
AUTH / FFCAP are PROPOSALS P1 / P2, NOT spec 2.2: a speed-scheduled cap on |D| (only ever tightens the stock limit)
and a feed-forward magnitude cap, in LKAS counts at 0/20/40/60/80/120 km/h. The harness applies them through the
R3_AUTH / R3_FFCAP environment (r3lib.auth_patch); run.sh exports them from this file. Without them this calibration
is cal_perf_v2 + kp120 6, whose wrong-command excursions equal the stock torque path's.
AUTH: first-drive: per band the smallest cap whose dev v2_nom error is within 15 % of uncapped (curvesum.json: 3-8 m/s 200, 8-15 800, 15-25 300, 25-45 200), criteria addition 3 item 5.
Not for a car: simulation only.
"""
import sys

import cal_perf_v2 as P

KP = list(P.KP)
KP[5] = 6.0
AUTH = [200.0, 200.0, 800.0, 500.0, 300.0, 200.0]
FFCAP = [a / 2 for a in AUTH]


def overrides():
  S = sys.modules["cal_sources"]
  assert sys.modules["consts"].BUILD_ID == 4
  o = P.overrides()
  o.update(S.schedule_q16(P.KD, KP, P.KI, [4.0] * 6))
  return o


def env():
  return dict(R3_AUTH=",".join(str(x) for x in AUTH), R3_FFCAP=",".join(str(x) for x in FFCAP))


if __name__ == "__main__":
  print(" ".join(f"{k}={v}" for k, v in env().items()))
