"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The calibration: every tuning value of the angle controller, as plain numbers. consts.py checks them against their
bounds and packs them into the three calibration blocks in flash.

R-S1 is the calibration for cars. K-S0 and R-S0 keep the stock torque limit; they exist for tests and for comparing
images. The letter names the limit table in the image (K stock, R raised), the digit the stage of the raise.

A change here needs the same change in confirmed_cals.py, typed by hand: the builder refuses an image for a car unless
the two files agree on every value.

Units:
  output units   the EPS's own torque units; 0.7217 counts of message 0x241 each. Stock's largest is 1724, its last
                 clamp 2208.
  A              1/160 deg of the steering wheel.
  Q8, Q16        fixed point: the value times 2^8, 2^16.
  torque units   low-passed driver torque; 256 = 1 Nm = 10 counts of message 0x240.
  speed units    motor speed; 0.1245 deg/s of the steering wheel each.
  tick           4 ms.
Lists of six belong to 0, 20, 40, 60, 80 and 120 km/h (spd_axis, in 0.5 km/h) and are interpolated between.
"""

# ---- the main block ------------------------------------------------------------------------------------------------
# The rows clamp_row, jump_row and rate_row (one word per speed step) are not here: consts.py makes them from the
# vehicle model.
MAIN = {
  # stock's gain G: the controller refuses to steer with G outside this range
  "g_min": 128,
  "g_max": 1024,
  "d_max": 2208,                    # largest torque request, output units
  # reference shaper: a critically damped second-order filter (20 rad/s) from the target to the reference
  "shaper_k1": 419,                 # Q16 (20 rad/s x 4 ms)^2
  "shaper_k2": 10486,               # Q16 2 x 20 rad/s x 4 ms
  "shaper_rate_max_q8": 40960,      # Q8 A per tick: 250 deg/s
  "shaper_acc_max_q8": 819,         # Q8 A per tick^2: 1250 deg/s^2
  # how fast the torque may change
  "rl_q10": 5296,                   # 1/1024 output unit per tick: stock's own rate
  "rl_release_d": 8,                # output units per tick on the way to 0 after an end
  # the command stream
  "stale_ticks": 25,                # no good frame for this long (0.1 s) ends steering
  "rej_max": 3,                     # so many targets in a row outside the limits end steering
  "auth_step_q16": 1311,            # engage ramp: the gain rises by 2 % per tick, 0.2 s from 0 to full
  # handing over to the driver, and coming back
  "law_up_q16": 524,                # Q16 per tick: 0.5 s back to full after a hand-over
  "law_toff": 384,                  # torque units: the driver has let go under this ...
  "law_release_n": 25,              # ... for so many ticks
  "law_stock_n": 120,               # ticks of driver torque against ours (stock's counter) until we hand over
  # the end stop
  "cap_a": 75200,                   # A: largest target, 470 deg
  "taper_zero_a": 75200,            # A: no outward torque from here on ...
  "taper_slope_q16": 10,            # ... and full torque 40 deg before it
  # integrator
  "i_step_max_q16": 131072,         # Q16 output units per tick
  "t_freeze": 256,                  # torque units: frozen with more driver torque than this
  "v_freeze_q8": 3277,              # Q8 A per tick (20 deg/s): frozen while the reference moves faster
  "i_max_q16": [13107200, 13107200, 90374144, 56492032, 56492032, 56492032],    # largest value, Q16 output units
  "ki_q16": [114, 73, 177, 228, 227, 272],
  # angle loop (error to wanted speed) and speed loop (speed error to torque)
  "kpo_q16": [171080, 177660, 42112, 29610, 38164, 49350],
  "kpi_q16": [11306, 11306, 56530, 113060, 113060, 113060],
  "w_ref_max": 6425,                # speed units: largest wanted speed, 800 deg/s
  "ew_sat": 16000,                  # speed units: largest speed error
  "e_sat_a": 131071,                # A: largest angle error
  "rate_a2w_q8": 3213,              # Q8: 1 A per tick = 12.55 speed units
  # feed-forward: torque known from the reference alone
  "ks_q16": [15324, 18729, 18432, 20480, 26624, 34406],     # against the tyres, Q16 output units per A
  "kf_d": [14, 14, 55, 78, 78, 66],                         # against friction, output units ...
  "ff_knee_q8": 82,                                         # ... in full from this reference speed, Q8 A per tick
  "ffcap_d": [650, 900, 862, 862, 862, 862],                # largest sum of the two, output units
  "kv_q16": [6400, 6400, 4800, 0, 0, 0],                    # with the reference's speed, Q16 output units
  "kv_sat": 450,                                            # largest of that, output units
  "auth_d": [2208] * 6,             # largest torque by speed, output units: no limit of its own (= d_max)
  # finding the straight-ahead position, and watching it (sixteenths of a degree, 0x082 against the motor angle)
  "latch_tol16": 24,                # both sources must agree within 1.5 deg ...
  "latch_ticks": 25,                # ... for so many ticks ...
  "latch_w_max": 40,                # ... with the wheel slower than this, speed units (5 deg/s)
  "mm_tol16": 96,                   # they may differ by 6 deg later ...
  "mm_kw_q16": 2611,                # ... plus this times the wheel's speed (20 ms of travel) ...
  "mm_ticks": 10,                   # ... for no longer than this
  # speeds the lists of six belong to, 0.5 km/h
  "spd_axis": [0, 40, 80, 120, 160, 240],
  # the driver's hands
  "hands_t_on": 256,                # torque units: a hand is on the wheel, 1 Nm
  "h_lo": 614,                      # torque against ours: the output fades from here, 2.4 Nm ...
  "h_k_q16": 214,                   # ... by this per torque unit, to 0 at 3.6 Nm (Q16)
  "h_up_q16": 1311,                 # and comes back in 0.2 s (Q16 per tick)
  "h_dmin": 28,                     # output units: a request smaller than this is not opposed by any hand
  "h_n": 12,                        # ticks the hand must push before the fade starts
  "ast_t": 256,                     # torque units: a hand pushing the way the car turns is not worked against ...
  "ast_a": [14400, 8118, 2646, 1294, 574, 346],     # ... while the wheel is at most this far past the reference, A
  # self-check: the wheel does not follow and nothing explains it
  "tc_n": 250,                      # ticks until steering ends
  # engage delay: stock waits 750 ticks (3 s) before LKAS may engage; we ask for this many instead
  "seed_n": 50,
  # the monitors' own block (cal53): one bit per item (consts.EN_*), and the assist sets the controller may run on
  "v53_en": 0x00BE,
  "set_mask": 0x07FE,
}

# ---- the block of the raised torque limit (cal6) ---------------------------------------------------------------------
# Lists of six belong to 20, 40, 45, 60, 80 and 120 km/h here.
RAISED = {
  "raise_mask": 0x07FE,             # assist sets the raise is for, one bit each: all of them
  "stage": 1,                       # 0: stock's limits; 1: raised
  "rom_variant": 1,                 # the image carries the raised limit table
  "ceil_floor": 862,                # stock's limit at speed. The code uses its own constant; nothing reads this word.
  "ceil6": [1850, 1417, 1213, 1156, 1065, 733],     # largest torque, output units; stock's from v_end up
  "rl6": [8865, 8739, 7946, 5296, 5296, 5296],      # not used as a rate. The first word is the second plus the image
                                                    # number (126), so that two images never share a calibration ID.
  "v_end": 210,                     # the raise ends at 105 km/h (0.5 km/h)
  "lim_max": 1887,                  # largest word of the image's limit table, output units
  # the runaway counter (reference_model.away_v6): the wheel moves away from the reference and nothing explains it
  "tc_wa": 48,                      # it counts from this motor speed on, 6 deg/s, and twice as fast from 5 times that.
                                    # 0x7FFF: it never counts
  "tc_wv": 97,                      # and only above this speed, 48.5 km/h (0.5 km/h)
}
STOCK_LIMITS = dict(RAISED, stage=0, ceil6=[1724, 1379, 1120, 346, 345, 345], rl6=[5296] * 6, tc_wa=0x7FFF, tc_wv=80)

# ---- the raised limit table in the image ---------------------------------------------------------------------------
ROM_R_AXIS = (40, 80, 90, 100, 120, 160, 200, 220, 240)                 # 0.5 km/h
ROM_R_VALS = (1887, 1445, 1238, 1216, 1180, 1087, 917, 862, 862)        # output units
IMAGE_NO = 126

CALIBRATIONS = {
  "R-S1": {"main": MAIN, "cal6": RAISED, "rom_variant": 1},
  "R-S0": {"main": dict(MAIN, d_max=1724, auth_d=[1724] * 6), "cal6": STOCK_LIMITS, "rom_variant": 1},
  "K-S0": {"main": dict(MAIN, d_max=1724, auth_d=[1724] * 6),
           "cal6": dict(STOCK_LIMITS, raise_mask=0, rom_variant=0, lim_max=1724), "rom_variant": 0},
}
