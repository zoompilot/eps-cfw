"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

What feeds the model in the tests: the frames as openpilot sends them, a simple steering column, stock's side of a
drive, and the replay of a recorded one.
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

import consts as C  # noqa: E402
import reference_model as A  # noqa: E402

# The calibration of the recorded drives (golden/): the default, with every bit of v53_en but the lowest set.
GOLDEN_CAL = "cal_target_r9g"


class Feed:
  """When frames arrive. openpilot sends one every 10 ms: on ticks 0, 2, 5, 7, 10, ..."""

  def __init__(self):
    self.ctr = 0

  def due(self, t):
    return t % 5 in (0, 2)

  def next_ctr(self):
    self.ctr = (self.ctr + 1) & 0xF
    return self.ctr


class Ramp:
  """A target that walks to a goal by at most `step` (0.1 deg) per frame, as panda demands."""

  def __init__(self, step):
    self.cur, self.step = 0, step

  def to(self, mode, goal):
    def frame(ctr):
      self.cur += max(-self.step, min(self.step, goal - self.cur))
      return A.angle_frame(ctr, mode, self.cur)
    return frame


class Plant:
  """A simple steering column in integers: the slot (motor sign) turns the wheel. step -> (angle, motor speed)."""

  def __init__(self):
    self.th_q8 = self.v_q8 = 0

  def step(self, slot, drv_raw=0):
    self.v_q8 += (slot * 6 - drv_raw * 2) - (self.v_q8 >> 3)
    self.th_q8 += self.v_q8 >> 4
    return self.th_q8 >> 8, self.v_q8 >> 6


def noise(t):
  """Repeatable noise of the motor speed, +-7 units (0.9 deg/s)."""
  return ((t * 0x9E3779B1 >> 7) % 15) - 7


def make_ref(name=None):
  """The model on the default calibration, or on the one of the recorded drives."""
  assert name in (None, GOLDEN_CAL)
  cal = C.cal_values({"v53_en": 0x7FE} if name else None)
  return A.AngleRef(cal_blob=C.serialise_cal(cal), cal53=C.serialise_cal53(cal))


def run_drive(n, plan, cal):
  """Drive n ticks through Plant and return the inputs, which can be replayed. plan(t, feed) gives the inputs that differ
  from the ordinary; "frame" may be a function of the counter."""
  ref, plant, feed = make_ref(cal), Plant(), Feed()
  th = w = 0
  out = []
  for t in range(n):
    ov = plan(t, feed)
    inp = A.default_inputs()
    inp.update({"m_rel": th, "m_abs": th, "sas16": -th, "motor_w": w, "speed_raw": 40})
    inp.update({k: v for k, v in ov.items() if k != "frame"})
    inp.update(fade_state=2, fade_gain=0x400, fade_integ=0x400 << 15)       # stock's fade is over
    fr = ov.get("frame")
    if callable(fr):
      fr = fr(feed.next_ctr()) if feed.due(t) else None
    inp["frame"] = fr
    inp["called"] = True
    o = ref.tick(dict(inp))
    out.append(inp)
    th, w = (max(-32000, min(32000, x)) for x in plant.step(o["slot_consumed"], inp["drv_raw"]))
  return out


def replay(ref, inputs):
  """Feed recorded inputs. Returns what each tick put out, in the form of the golden files."""
  res = []
  for inp in inputs:
    o = ref.tick(dict(inp))
    if not o["called"]:
      res.append({"called": False})
      continue
    rec = {"reason": o["reason"], "slot": o["slot"] if o["slot_written"] else None}
    others = sorted({a for a, _ in o["writes"]} - {C.SLOT} - set(range(C.STATE_BASE, C.STATE_BASE + C.STATE_SIZE)))
    if others:
      rec["stock_writes"] = [f"0x{a:08X}" for a in others]
    if o["tx_pending"] & 1:
      rec["tx_6b2"] = o["tx_fast"].hex()            # the files keep this name; the message is 0x219
    if o["tx_pending"] & 2 and C.TX_HANDLE_SLOW in o["tx_sent"] + o["tx_refused"]:
      rec["tx_6b3"] = o["tx_slow"].hex()
    if o["tx_refused"]:
      rec["tx_refused"] = o["tx_refused"]
    res.append(rec)
  return res


def enc_inputs(inputs):
  """Inputs in the form of the golden files: the frame in hex."""
  return [dict(i, frame=None if i["frame"] is None else i["frame"].hex()) for i in inputs]


def dec_inputs(rows):
  return [dict(d, frame=None if d["frame"] is None else bytes.fromhex(d["frame"])) for d in rows]
