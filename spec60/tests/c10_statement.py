"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The statement of V6-C10: D19's runaway counter (r12), his end A with the slower fade, his warning (18.16), and the firm hand past D22's envelope with its lead. TO PROVE (consts.V6_HOLD). STATUS "" switches test_v6_c10.py on.
c10_want(state before the tick, theta_a, driver torque, speed, word 17's two halves, tc_n) -> (AWAY, tc_ctr, FAR, slot kept, rel_x, WARN) after it, written from the ruling and
without the reference's code. WA, WV: the ruled values. EDGES: the values at which the statement changes its mind, for the case generator.
"""
STATUS = ""
WA, WV = 48, 97                                             # tc_wv 97: the runaway count acts from 48.5 km/h
FAR_N = 50                                                  # D19 A3
EDGES = {"v": (0, 19, 20, 21, 22, 40, 60, 69, 70, 71, 76, 77, 78, 79, 80, 81, 82, 90, 96, 97, 98, 100, 120, 160, 239, 240, 241, 300, 600), "ev": 90000, "ev_cap": 240,
         "mw": (0, 1, 15, 16, 17, 18, 47, 48, 49, 50, 143, 144, 145, 239, 240, 241, 24000, 32767), "t": (0, 1, 255, 256, 257, 511, 512, -1, -2, -255, -256, -257, -512, -513),
         "sp": (0, 1, -1, 127, 128, 129, 130, -127, -128, -129, -130, 1024, -1024), "th": (0, 1, 126, 127, 128, 129, -126, -127, -128, -129, 480, -480),
         "away": (-250, -249, -248, -4, -3, -2, -1, 0, 1, 2), "away_range": (-250, 249), "start": -249}


def c10_want(st, theta_a, t, v, wa, wv, tc_n):
  """(AWAY, tc_ctr, FAR, slot kept, rel_x, WARN) after one steering tick. WARN -1: the warning is on."""
  if not st["v6f"] & 1:                                     # not raised
    return -250, st["tc_ctr"], 0, 0, st["rel_x"], 0
  err = (st["r_q8"] >> 8) - theta_a
  m = err < 0                                               # mirrored: the reference lies on the other side of the wheel
  gap = -err if m else err
  wheel_away = -st["wop_h0"] if m else st["wop_h0"]
  wheel_at = -theta_a if m else theta_a
  output = -st["slot_consumed"] if m else st["slot_consumed"]
  hand_away = t <= -257 if m else t >= 256                  # 1 Nm; the word +256 is a hand on both sides, -256 on neither (D19)
  hand_toward = t >= 256 if m else t <= -257
  helps = output <= -129
  at_limit = helps and wheel_at >= 128
  blocked = helps and wheel_at < 128 and hand_toward
  a = st["away"]
  if blocked and a <= -3:
    a += 2
  if not blocked and ((hand_away and wheel_away >= -wa) or (hand_toward and wheel_away <= wa)):
    a = a - 4 if a >= -246 else -250
  elif a < 0:
    a += 1
  else:
    slow = v <= (20 if blocked else wv)
    small = gap * (v if v < 240 else 240) < 90000
    back = wheel_away <= wa if at_limit else wheel_away <= -17
    if slow or small or back:
      a = a - 2 if a >= 2 else 0
    elif not at_limit and wheel_away > (2 * wa - 113 if blocked else wa):      # with the output toward the reference and the wheel on its side nothing counts (D19)
      a += 1
      if wheel_away > 5 * wa:
        a += 1
  # a firm hand past the clamp (D22's finding, D19's form): inside the envelope's zone, the last output 0, a hand away from the reference: one count back, never below 0
  room = st["env_z"] - abs(theta_a)
  if room > 0:                                              # A4o (D22): the angle less its low-pass over 16 ticks, outward only: it never gives room
    lead = theta_a - (st["ang_f"] // 16)
    lead = lead if -2560 <= lead <= 2560 else 0
    room -= max(0, lead if theta_a >= 0 else -lead)
  zone = st["env_k"] > 0 and (room <= 0 or min(room, 8192) * st["env_k"] < 65536)
  c = st["tc_ctr"]
  if zone and output == 0 and hand_away and wa % 256 < 128 and c > 0:
    c -= 1
  # end A: distance x speed at least twice V5.3's band and the output pushing away with more than 250 counts (a hand along: two and a half bands), no less than a tick ago; it runs down under one and a half bands
  far, reach, push = st["far"], gap * max(0, v if v < 240 else 240), output * st["g_cached"]
  before = -st["far_s"] if m else st["far_s"]
  along = -t if m else t                                    # over 0: a hand along with a slot that pushes away
  holds = reach >= (144000 if along >= 128 else 115200) and output >= before and push > 354728      # 250 counts of torque
  if holds:
    far += 1
  elif reach < 86400:
    far = far - 1 if far > 0 else 0
  on = st["v6f"] & 32                                       # V6's switch (REVIEW 11.204): on from 40 km/h, in a run off only under 38.5. It takes the place of "no start under 40"; off, nothing counts
  if not on:
    a, far = -250, 0
  # the warning: the request at the limit (mark) and the wheel at or past the reference, seen outward; a hand slows it, a firm one against the request most, nothing clears it but time
  w, past = st["warn"] if on else 0, gap if wheel_at < 0 else -gap
  if w >= 0:
    against = t > 640 if theta_a >= 0 else t < -640
    if st["env_w"] != 1:
      w -= 40
    elif against:
      w += 3
    elif past > 76:
      w += 40 if -128 < t < 128 else 14
    elif past < -31:
      w -= 20
    w = 0 if w < 0 or not on else -1 if w >= 5000 else w
  rel = st["rel_x"]
  if far == FAR_N and rel == 0 and push <= 1296 * 1024:      # the slower fade: not for a torque it could not bring down in 216 ticks
    rel = 4
  if far >= FAR_N or a + c >= tc_n:
    a, c, far = 0, tc_n + 1, 0
  return a, c, far, st["slot_consumed"], rel, w
