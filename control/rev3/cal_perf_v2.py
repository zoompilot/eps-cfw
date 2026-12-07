"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

rev3 cal_perf_v2: best-performance calibration on plant family v2 within the margin rule (spec revision 2.2).
Overrides on spec22 cal_sources "cal_first_drive" (d_max 2208, rl_d 5, rl_release_d 8, WP5 law, S1), changed only
where listed. Physical tables at 0 / 20 / 40 / 60 / 80 / 120 km/h. Tune-set candidate c13 (cache/sweep_tune_c13.json).
Not for a car: simulation only. RL_ACTIVE duty is above rev2's 3 % flag on the tune windows (8-21 % below 25 m/s).
"""
import sys

KNOTS_KMH = (0, 20, 40, 60, 80, 120)
KD = [0.5, 0.5, 0.4, 0.4, 0.4, 0.2]       # [read] WP4 A to 80 km/h; 120 km/h 0.2 [simulated] as cal_fd_v2
KP = [22.0, 18.0, 37.0, 45.0, 42.0, 10.0]  # [simulated] WP4 A x1.5 at 40-80 km/h (x2 left a stress member at 0 dB at
#                                            12.5 m/s); 120 km/h 10 as cal_fd_v2 (as-written margins at 37.5 m/s)
KI = [50.0, 32.0, 52.0, 40.0, 15.0, 60.0]  # [read] WP4 A to 80 km/h; 120 km/h 60 [simulated]
KS = [22.2, 20.6, 19.8, 26.9, 40.2, 52.5]  # counts/deg [fitted] lowest supported k (cap); KS = nominal k was not better
#                                            on the tune windows (c3 vs c2, c7 vs c6) and over-provides on v2_k_lo
KF = [20.0] * 6                            # counts [simulated] friction feed-forward, full at 2 deg/s shaped rate; cuts
#                                            the 15-25 m/s lag 0.49 -> 0.34 s and the error 0.68 -> 0.62 deg (c9 vs c13)
I_MAX = [200.0] * 6                        # output units (144 counts) [simulated]; 300 gave the same (c14)


def overrides():
  S = sys.modules["cal_sources"]
  assert sys.modules["consts"].BUILD_ID == 4
  o = dict(S.overrides("cal_first_drive")[0])
  o.update(d_max=2208, rl_release_d=8, rl_d=5)          # [read] owner decisions (DECISIONS.md)
  o.update(S.schedule_q16(KD, KP, KI, [4.0] * 6))
  o.update(S.ff_tables(KS, KF))
  o["i_max_q16"] = [round(x * 65536) for x in I_MAX]
  return o


CHANGES = dict(kd=KD, kp=KP, ki=KI, ks=KS, kf=KF, i_max=I_MAX)
