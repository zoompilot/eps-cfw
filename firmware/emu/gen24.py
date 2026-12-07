"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

WP6 proof 2, revision 2.4: sequences that exercise the 2.4 mechanisms while the cave is steering, re-arming after
each event so the next event also lands on a steering cave.

Families (FAMILIES):
  gaps     unpredicted path-A gaps (called False; stock zeroes the fade and the slot): 1..300 ticks and the counter
           edges 49/50/51, 99/100/101, 2047/2048/2049
  pathb    tester-path gaps (called False, fade frozen: the fade witness is blind), same lengths; on half the resumes
           the tick words are forced to look consecutive (c50, crc, t0 or all three: the blind-case attack)
  slow     main-loop overruns (tick_dt 5000..40000 counts) and slow stretches (6000..10000) with frame silences, so
           STALE comes from the wall clock before the call count
  flips    single-bit flips of a random state field (any field of consts.STATE_FIELDS); flips of cal_state, scrub_ix
           and scrub_sum only in the last fifth (they can end the run in CAL_INVALID for good)
  calflip  one calibration flash flip under the running cave, late in the run: a random bit; a sum-neutral pair
           (+2^k in one halfword, -2^k in another: the sum cannot see it); or a range-table word's top bit
  exits    stock exits while steering (LKAS state 7 or 3, fade-out 3 for 1..3 ticks) and re-activation from the decayed
           gain (fade 1 ramping 2 per tick): the fade reference (fade_entry) from a non-zero slot
  mixed    all of the above at lower rates

The stock side (StockSide) is modelled per tick as in the spec's scenarios.run_stock [read 0x4A286, 0x4A31A]: a
path-A skip zeroes the fade (state 0, gain 0) and the slot; the first called tick after it sees state 1, gain 2; while
in state 1 the gain rises 2 per tick, and a cave that forced it full moves it to state 2 on the next tick. It needs the
reference's output of the previous tick, so it runs in the harness loop (before / after each tick), not in the
pregenerated sequence.

Stats24 counts what each run actually exercised.
"""
import random

from cavemu import A, C

FAMILIES = ["gaps", "pathb", "slow", "flips", "calflip", "exits", "mixed"]
GAP_SHORT = [1, 2, 3, 5, 49, 50, 51, 99, 100, 101]
GAP_LONG = [2047, 2048, 2049]
# calflip: one flip per run ends it in CAL_INVALID, so that family runs SPLIT[fam] x more runs of 1/SPLIT the length
SPLIT = {"calflip": 4}
FIELDS = sorted(C.STATE_FIELDS)
LATE_FIELDS = {"cal_state", "scrub_ix", "scrub_sum"}
CHECKED = {"slot_consumed", "slot_cmp", "mode_class", "armed", "steering", "law_latched", "ref_latched", "fault",
           "g_auth", "gl", "i_q16", "r_q8", "v_q8", "tgt_acc", "ref_m16"}
BITS = {"u8": 8, "s8": 8, "u16": 16, "s16": 16, "u32": 32, "s32": 32, "b8": 64}

RATES = {
  "gaps": {"gap": 0.010},
  "pathb": {"pathb": 0.010},
  "slow": {"overrun": 0.010, "slow": 0.006, "silence": 0.006},
  "flips": {"flip": 0.012},
  "calflip": {"calflip": 1.0},
  "exits": {"exit": 0.008},
  "mixed": {"gap": 0.003, "pathb": 0.002, "overrun": 0.003, "slow": 0.002, "silence": 0.002, "flip": 0.003,
            "exit": 0.002, "calflip": 0.5},
}


def sequence(rng, n, fam, cal_blob):
  """Inputs for n main ticks (fade fields left to StockSide). Re-arms with STANDBY after every event and every
  200..400 ticks (so a latched fault clears), DRIVE frames walking toward a random goal in between."""
  rt = dict.fromkeys(("gap", "pathb", "overrun", "slow", "silence", "flip", "exit", "calflip"), 0.0)
  rt.update(RATES[fam])
  seq = []
  spd = rng.randint(0, 300)
  th16 = rng.randint(-300, 300)
  tgt = th16 * 10 // 16
  goal = rng.choice([-1, 1]) * rng.randint(100, 1200)
  ctr = rng.randrange(16)
  standby_left = rng.randint(8, 20)
  next_rearm = rng.randint(200, 400)
  stretch_left, stretch_kind = 0, None
  cal_at = int(n * rng.uniform(0.6, 0.9)) if rng.random() < rt["calflip"] else -1
  t = 0
  while t < n:
    inp = A.default_inputs()
    for k in ("fade_state", "fade_gain", "fade_integ"):
      del inp[k]
    if rng.random() < 0.02:
      spd = max(0, min(600, spd + rng.choice([-3, -1, 1, 3])))
    inp["speed_raw"] = spd
    th16 = max(-9000, min(9000, th16 + rng.randint(-2, 2)))
    inp.update(m_rel=-th16, m_abs=-th16, sas16=th16 + rng.randint(-2, 2), motor_w=rng.randint(-30, 30))
    r = rng.random
    # ---- gaps: a run of skipped ticks, frames still arriving; the next called tick is the resume
    kind = "a" if r() < rt["gap"] else ("b" if r() < rt["pathb"] else None)
    if kind and t > 30:
      g = rng.choice(GAP_LONG) if rng.random() < 0.08 else rng.choice(GAP_SHORT + [rng.randint(1, 300)] * 4)
      for _ in range(min(g, n - t - 1)):
        sk = dict(inp, called=False, _path=kind)
        if rng.random() < 0.4:
          ctr = (ctr + 1) & 0xF
          sk["frame"] = A.angle_frame(ctr, C.MODE_DRIVE, tgt)
        else:
          sk["frame"] = None
        seq.append(sk)
        t += 1
      standby_left = rng.randint(6, 20)
      # forced tick words on the resume (the blind-case attack): path B, so only the unforced witnesses remain; path A
      # with all three forced, so only the fade witness remains (alias-free, spec A1 witness 4)
      if kind == "b" and rng.random() < 0.5:
        inp["_force"] = rng.choice(["c50", "crc", "t0", "all"])
      elif kind == "a" and rng.random() < 0.3:
        inp["_force"] = "all"
    # ---- stretches: overruns, slow calls, silences
    if stretch_left == 0 and t > 30:
      if r() < rt["overrun"]:
        stretch_left, stretch_kind = rng.randint(1, 40), "overrun"
      elif r() < rt["slow"]:
        stretch_left, stretch_kind = rng.randint(20, 120), "slow"
      elif r() < rt["silence"]:
        stretch_left, stretch_kind = rng.randint(10, 45), "silence"
    if stretch_left:
      stretch_left -= 1
      if stretch_kind == "overrun":
        inp["tick_dt"] = rng.choice([rng.randint(5000, 10000), rng.randint(10001, 40000), 27500, 10000, 10001])
      elif stretch_kind == "slow":
        inp["tick_dt"] = rng.randint(6000, 10000)
      if stretch_left == 0:
        standby_left = rng.randint(6, 20)
    # ---- flips
    if r() < rt["flip"] and t > 30:
      late = t > 0.8 * n
      f = rng.choice([x for x in FIELDS if late or x not in LATE_FIELDS])
      inp["poke"] = [[f, 1 << rng.randrange(BITS[C.STATE_FIELDS[f][1]])]]
      standby_left = max(standby_left, rng.randint(25, 40))
    if t == cal_at:
      inp["cal_poke"], inp["_calflip"] = cal_flip(rng, cal_blob)
    # ---- stock exit (fade-out) and re-activation
    if r() < rt["exit"] and t > 30:
      inp["_exit"] = rng.randint(1, 3)
      standby_left = max(standby_left, rng.randint(4, 12))
    # ---- frames
    t_rearm = t >= next_rearm
    if t_rearm:
      next_rearm = t + rng.randint(200, 400)
      standby_left = max(standby_left, rng.randint(4, 10))
    silent = stretch_left and stretch_kind in ("silence", "slow") and rng.random() < (0.97 if stretch_kind == "silence" else 0.7)
    if not silent and rng.random() < 0.8:
      ctr = (ctr + 1) & 0xF
      if standby_left > 0:
        standby_left -= 1
        inp["frame"] = A.angle_frame(ctr, C.MODE_STANDBY, tgt)
      else:
        if rng.random() < 0.01:
          goal = rng.choice([-1, 1]) * rng.randint(100, 1200)
        step = rng.randint(1, 4)
        tgt = goal if abs(goal - tgt) <= step else tgt + (step if goal > tgt else -step)
        inp["frame"] = A.angle_frame(ctr, C.MODE_DRIVE, tgt)
    else:
      inp["frame"] = None
    seq.append(inp)
    t += 1
  return seq[:n]


def cal_flip(rng, blob):
  """([[byte offset, xor], ...], kind) for one calibration flip event."""
  k = rng.random()
  if k < 0.4:
    return [[rng.randrange(C.CAL_LENGTH), 1 << rng.randrange(8)]], "bit"
  if k < 0.75:
    # sum-neutral pair: a 0 bit set in halfword i, a 1 bit cleared in halfword j, same position: the sum is unchanged
    for _ in range(500):
      b = rng.randrange(16)
      i, j = rng.randrange(C.CAL_LENGTH // 2), rng.randrange(C.CAL_LENGTH // 2)
      hi = int.from_bytes(blob[2 * i:2 * i + 2], "big")
      hj = int.from_bytes(blob[2 * j:2 * j + 2], "big")
      if i != j and not (hi >> b) & 1 and (hj >> b) & 1:
        byte = 1 - b // 8
        return [[2 * i + byte, 1 << (b % 8)], [2 * j + byte, 1 << (b % 8)]], "sum_neutral"
    return [[rng.randrange(C.CAL_LENGTH), 1]], "bit"
  name, n, lo, hi = rng.choice(C.fw_range_table())
  return [[C.CAL_OFFSETS[name][0] + 4 * rng.randrange(n), 0x80]], "range_top_bit"


class StockSide:
  """Per-tick stock model for one run (see the module docstring). before() resolves the harness markers (_path,
  _force, _exit, _calflip) into stock inputs; after() advances the fade from the reference's output."""

  def __init__(self):
    self.fstate, self.fgain = 2, 0x400
    self.skipped_a = False
    self.exit_left = 0
    self._reactivate = False
    self.last_calflip = None

  def before(self, ref, inp):
    path = inp.pop("_path", None)
    force = inp.pop("_force", None)
    ex = inp.pop("_exit", 0)
    self.last_calflip = inp.pop("_calflip", None)
    skip = not inp.get("called", True)
    if skip and path == "a":
      self.fstate, self.fgain = 0, 0
    elif not skip and self.skipped_a:
      self.fstate, self.fgain = 1, 2
    if ex:
      self.exit_left = ex
    if self.exit_left and not skip:
      self.exit_left -= 1
      inp.update(lk_state=rng_state(inp), lk_torque_on=0)
      self.fstate, self.fgain = 3, max(0, self.fgain - 40)
      if self.exit_left == 0:
        self._reactivate = True
    elif self._reactivate and not skip:
      self._reactivate = False
      self.fstate, self.fgain = 1, max(0, self.fgain - 40)
    inp.update(fade_state=self.fstate, fade_gain=self.fgain, fade_integ=self.fgain << 15)
    if skip:
      self.skipped_a = self.skipped_a or path == "a"
    if force:
      p_c, p_t0, p_crc = ref.st("tick_c50"), ref.st("tick_t0"), ref.st("crc_b")
      if force in ("c50", "all"):
        inp["tick_c50"] = C.TICK_C50_PERIOD - 1 if p_c == 0 else p_c - 1
      if force in ("crc", "all"):
        inp["crc_b"] = C.CRC_B_LO if p_crc >= C.CRC_B_HI else p_crc + C.CRC_B_STEP
      if force in ("t0", "all"):
        inp["tick_t0"] = (p_t0 + C.TICK_CNT) & 0xFFFF

  def after(self, inp, o):
    if not o.get("called"):
      return
    self.skipped_a = False
    if self.fstate == 1:
      if o["fade_gain"] >= C.FADE_FULL_GAIN:
        self.fstate, self.fgain = 2, C.FADE_FULL_GAIN
      else:
        self.fgain = min(C.FADE_FULL_GAIN, self.fgain + 2)
        self.fstate = 2 if self.fgain >= C.FADE_FULL_GAIN else 1


def rng_state(inp):
  """LKAS state for an exit tick: 7 (hard-fault exit) or 3, chosen from the frame counter so it is reproducible."""
  return 7 if (inp.get("m_rel", 0) & 1) else 3


def wrap_witness(cls):
  """The reference class with the four detector witnesses recorded per call (same expressions as
  negative_controls._OneWitness; the spec's own stage_ticks result is returned unchanged) and fade_entry counted."""
  class W(cls):
    def stage_ticks(self):
      t0, c, crc = self.rd(C.TICK_T0, "u16"), self.rd(C.TICK_C50, "u16"), self.rd(C.CRC_PTR_B, "u32")
      ok_prev, p_t0, p_c, p_crc = self.st("tick_ok"), self.st("tick_t0"), self.st("tick_c50"), self.st("crc_b")
      steer, gain = self.st("steering"), self.rd(C.FADE_GAIN, "s16")
      fade = self.rd(C.FADE_STATE, "u8")
      inh = self.stock_inhibit()
      res = super().stage_ticks()
      self._wit = None
      if ok_prev:
        dt = (t0 - p_t0) & 0xFFFF
        want_c = C.TICK_C50_PERIOD - 1 if p_c == 0 else p_c - 1
        self._wit = {"c50": c != want_c, "dt": not C.TICK_CNT <= dt <= C.CALL_DT_MAX,
                     "crc": not (crc == p_crc + C.CRC_B_STEP or (crc == C.CRC_B_LO and p_crc >= C.CRC_B_HI - C.CRC_B_STEP)),
                     "fade": steer == 1 and gain < C.FADE_FULL_GAIN and fade != 3 and not inh}
      return res

    def fade_entry(self, gain_in):
      self._fade_entries = getattr(self, "_fade_entries", 0) + 1
      self._fade_entry_nz = getattr(self, "_fade_entry_nz", 0) + (self.st("slot_consumed") != 0)
      return super().fade_entry(gain_in)
  return W


class Stats24:
  KEYS = ("called", "steering", "gaps_detected", "gaps_reported_12", "witness_c50", "witness_dt", "witness_crc",
          "witness_fade", "only_c50", "only_dt", "only_crc", "only_fade", "blind_forced_resumes", "state_fault_13",
          "cal_invalid_range", "cal_invalid_sum", "cal_invalid_index", "cal_invalid_other", "cal_flips_bit",
          "cal_flips_sum_neutral", "cal_flips_range_top_bit", "cal_flip_not_caught", "stale_latches",
          "stale_before_call_count", "fade_entry", "fade_entry_nonzero", "resumed_after_gap", "flips_checked_field",
          "flips_other_field", "overrun_calls", "slow_calls")

  def __init__(self):
    self.c = dict.fromkeys(self.KEYS, 0)
    self.reasons = {}
    self._after_gap = False
    self._calflip_pending = False

  def before(self, ref, inp, side):
    self.cal_state0, self.ix0, self.fault0 = ref.st("cal_state"), ref.st("scrub_ix"), ref.st("fault")
    for f, _ in inp.get("poke", ()):
      self.c["flips_checked_field" if f in CHECKED else "flips_other_field"] += 1
    if side.last_calflip:
      self.c[f"cal_flips_{side.last_calflip}"] += 1
      self._calflip_pending = True
    self.c["blind_forced_resumes"] += any(k in inp for k in ("tick_c50", "crc_b", "tick_t0"))
    ref._wit = None
    ref._fade_entries = ref._fade_entry_nz = 0

  def after(self, ref, inp, o):
    if not o.get("called"):
      return
    c = self.c
    c["called"] += 1
    dt = inp.get("tick_dt", C.TICK_CNT)
    c["overrun_calls"] += dt > C.CALL_DT_MAX
    c["slow_calls"] += C.TICK_CNT < dt <= C.CALL_DT_MAX
    r = o["reason"]
    self.reasons[r] = self.reasons.get(r, 0) + 1
    w = getattr(ref, "_wit", None)
    if getattr(ref, "_gap_any", False):
      c["gaps_detected"] += 1
      self._after_gap = True
    if w:
      fired = [k for k, v in w.items() if v]
      for k in fired:
        c[f"witness_{k}"] += 1
      if len(fired) == 1:
        c[f"only_{fired[0]}"] += 1
    c["gaps_reported_12"] += r == C.R_CALL_GAP
    c["state_fault_13"] += r == C.R_STATE_FAULT
    if r == C.R_STEERING:
      c["steering"] += 1
      if self._after_gap:
        c["resumed_after_gap"] += 1
        self._after_gap = False
    if self.cal_state0 == 1 and ref.st("cal_state") == 2:
      self._calflip_pending = False
      if not ref.cal.ranges_ok():
        c["cal_invalid_range"] += 1
      elif self.ix0 >= C.CAL_LENGTH // 2:
        c["cal_invalid_index"] += 1
      elif ref.st("scrub_ix") == 0:
        c["cal_invalid_sum"] += 1
      else:
        c["cal_invalid_other"] += 1
    if self.fault0 == 0 and o["fault"] == C.R_STALE:
      c["stale_latches"] += 1
      c["stale_before_call_count"] += ref.st("since_good") < ref.cal.s32("stale_ticks")
    c["fade_entry"] += getattr(ref, "_fade_entries", 0)
    c["fade_entry_nonzero"] += getattr(ref, "_fade_entry_nz", 0)

  def finish(self, ref):
    if self._calflip_pending and ref.st("cal_state") == 1:
      self.c["cal_flip_not_caught"] += 1      # a sum-neutral pair inside both ranges: invisible by design [spec C]


def cals():
  """The spec's property calibrations plus four random validated ones (spec tests/test_rev24.random_valid_cal)."""
  import test_properties as TP
  import test_rev24 as R24
  out = {k: (v if v is not None else C.serialise_cal()) for k, v in TP.CALS.items()}
  for k in range(4):
    out[f"rv{k}"] = C.serialise_cal(R24.random_valid_cal(random.Random(0x2424 + k)))
  return out
