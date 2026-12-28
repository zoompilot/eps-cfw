"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The runaway counters AWAY and FAR and the warning (AngleRef.away_v6), stated a second time and without the model's code.
test_runaway.py compares the two.
"""
WA, WV = 48, 97             # tc_wa and tc_wv of the car's calibration
FAR_N = 50
START = -249                # AWAY after the first tick of a run

# the values at which the statement changes its mind, for the random cases
EDGES = {
  "v": (0, 19, 20, 21, 22, 40, 60, 69, 70, 71, 76, 77, 78, 79, 80, 81, 82, 90, 96, 97, 98, 100, 120,
        160, 239, 240, 241, 300, 600),
  "mw": (0, 1, 15, 16, 17, 18, 47, 48, 49, 50, 143, 144, 145, 239, 240, 241, 24000, 32767),
  "torque": (0, 1, 255, 256, 257, 511, 512, -1, -2, -255, -256, -257, -512, -513),
  "slot": (0, 1, -1, 127, 128, 129, 130, -127, -128, -129, -130, 1024, -1024),
  "theta": (0, 1, 126, 127, 128, 129, -126, -127, -128, -129, 480, -480),
  "away": (-250, -249, -248, -4, -3, -2, -1, 0, 1, 2),
}


def wanted(st, theta_a, torque, v, wa, wv, tc_n):
  """(AWAY, tc_ctr, FAR, far_s, rel_x, WARN) after one steering tick from the state st. WARN -1: the warning is on."""
  if not st["v6f"] & 1:                                     # no raised limit
    return -250, st["tc_ctr"], 0, 0, st["rel_x"], 0
  # everything as seen from the side the error is on
  err = (st["r_q8"] >> 8) - theta_a
  mirrored = err < 0
  gap = abs(err)
  wheel_away = -st["wop_h0"] if mirrored else st["wop_h0"]
  wheel_at = -theta_a if mirrored else theta_a
  output = -st["slot_consumed"] if mirrored else st["slot_consumed"]
  # 1 Nm. The high byte of the torque decides, so +256 is a hand on both sides and -256 on neither.
  hand_away = torque <= -257 if mirrored else torque >= 256
  hand_toward = torque >= 256 if mirrored else torque <= -257
  helps = output <= -129
  at_limit = helps and wheel_at >= 128
  blocked = helps and wheel_at < 128 and hand_toward

  away = st["away"]
  if blocked and away <= -3:
    away += 2
  if not blocked and ((hand_away and wheel_away >= -wa) or (hand_toward and wheel_away <= wa)):
    away = away - 4 if away >= -246 else -250
  elif away < 0:
    away += 1
  else:
    slow = v <= (20 if blocked else wv)
    small = gap * min(v, 240) < 90000
    back = wheel_away <= wa if at_limit else wheel_away <= -17
    if slow or small or back:
      away = away - 2 if away >= 2 else 0
    elif not at_limit and wheel_away > (2 * wa - 113 if blocked else wa):
      away += 2 if wheel_away > 5 * wa else 1

  # a firm hand past the clamp, in the envelope's fade with the output at 0: one count of tc_ctr back, never below 0
  room = st["env_z"] - abs(theta_a)
  if room > 0:                                              # less the angle's lead over its low-pass, outward only
    lead = theta_a - st["ang_f"] // 16
    lead = lead if -2560 <= lead <= 2560 else 0
    room -= max(0, lead if theta_a >= 0 else -lead)
  fade = st["env_k"] > 0 and (room <= 0 or min(room, 8192) * st["env_k"] < 65536)
  tc = st["tc_ctr"]
  if fade and output == 0 and hand_away and wa % 256 < 128 and tc > 0:
    tc -= 1

  # FAR: distance times speed is large, and an output of more than 250 counts pushes away and does not fall. With a hand
  # along with it the distance must be larger. It runs down when the wheel is nearer.
  far, reach, push = st["far"], gap * max(0, min(v, 240)), output * st["g_cached"]
  before = -st["far_s"] if mirrored else st["far_s"]
  along = -torque if mirrored else torque
  if reach >= (144000 if along >= 128 else 115200) and output >= before and push > 354728:
    far += 1
  elif reach < 86400:
    far = max(far - 1, 0)
  on = st["v6f"] & 32                                       # the switch: off, nothing counts
  if not on:
    away, far = -250, 0

  # the warning: the output at its limit and the wheel at or past the reference, seen outward
  warn, past = st["warn"] if on else 0, gap if wheel_at < 0 else -gap
  if warn >= 0:
    against = torque > 640 if theta_a >= 0 else torque < -640
    if st["env_w"] != 1:
      warn -= 40
    elif against:
      warn += 3
    elif past > 76:
      warn += 40 if -128 < torque < 128 else 14
    elif past < -31:
      warn -= 20
    warn = 0 if warn < 0 or not on else -1 if warn >= 5000 else warn

  rel_x = st["rel_x"]
  if far == FAR_N and rel_x == 0 and push <= 1296 * 1024:   # the slow release, only where it still ends in time
    rel_x = 4
  if far >= FAR_N or away + tc >= tc_n:
    away, tc, far = 0, tc_n + 1, 0
  return away, tc, far, st["slot_consumed"], rel_x, warn
