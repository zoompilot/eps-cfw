"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

WP6 proof 2, revision 2.3: random calibrations and tick sequences aimed at the 2.3 changes (P1 authority table A(v),
P2 feed-forward cap F(v), the AUTH_CLIP / STOCK_CLIP tie rule, layout 4). Ours, not the spec's generators.

Calibrations (random_cal23): a base from cal_first_drive / cal_fd_v3 / cal_target_v3 / cal_target_ff, with auth_d,
ffcap_d and FLAG_FF_CAP replaced by one of these kinds:
  noop_dmax    A = d_max at every knot (the 2.2 behaviour), F = A, FLAG_FF_CAP random
  noop_above   every A in min(d_max, STOCK_TABLE_MAX)..d_max (never below the older limit: still a no-op), F = A
  below_stock  every A below 862, the lowest stock limit (A binds at every speed)
  mixed        the spec's own mix (test_rev23 test_properties_random_auth_and_ffcap_tables): 1, 1..400, 1..d_max, d_max
  steep        alternating 1 / d_max knots (rising and falling segments far steeper than rl_d)
  v3           the base's own rev3 tables (cal_fd_v3 / cal_target_v3 only)
Otherwise F is random in 0..A per knot (sometimes 0 or A); flags keep the base's FLAG_LOOP_PD.

Sequences (sat_sequence): arm with STANDBY, then DRIVE frames walking the target to a large angle while the wheel
stays near 0 (a persistent wrong target, so D saturates at d_lim); the speed moves through the knots (0/40/80/120/160/
240 raw) at 0.25-2 raw per tick, up and down, often for hundreds of ticks while saturated; releases are started from
the cap (frames stop, the driver pushes past the law, a speed-flag block, a stock exit, a STANDBY frame) and steering
resumes after them; transmit refusals at 2 %.
"""
import random

from cavemu import A, C
import cal_sources as CS
import test_properties as TP

JUMP_ROW = C.gen_clamp_and_jump()[1]
KNOTS = [0, 40, 80, 120, 160, 240]
BASES = ["cal_first_drive", "cal_fd_v3", "cal_target_v3", "cal_target_ff"]
KINDS = ["noop_dmax", "noop_above", "below_stock", "mixed", "steep", "v3"]


def random_cal23(rng, kind):
  base_name = rng.choice(["cal_fd_v3", "cal_target_v3"]) if kind == "v3" else rng.choice(BASES)
  base = dict(CS.overrides(base_name)[0])
  d_max = C.cal_values(base)["d_max"]
  lo = min(d_max, C.STOCK_TABLE_MAX)
  if kind == "v3":
    auth = list(base["auth_d"])
  elif kind == "noop_dmax":
    auth = [d_max] * C.N_SPD
  elif kind == "noop_above":
    auth = [rng.randint(lo, d_max) for _ in range(C.N_SPD)]
  elif kind == "below_stock":
    auth = [rng.randint(1, min(d_max, 861)) for _ in range(C.N_SPD)]
  elif kind == "mixed":
    auth = [rng.choice([1, rng.randint(1, 400), rng.randint(1, d_max), d_max]) for _ in range(C.N_SPD)]
  elif kind == "steep":
    hi = rng.randint(lo // 2, d_max)
    off = rng.randint(0, 1)
    auth = [1 if (i + off) % 2 else hi for i in range(C.N_SPD)]
  else:
    raise KeyError(kind)
  if kind in ("noop_dmax", "noop_above"):
    ff = list(auth)                       # F = A: with the flag set only a feed-forward above A is cut
  elif kind == "v3" and rng.random() < 0.5:
    ff = list(base["ffcap_d"])
  else:
    ff = [rng.choice([0, a, rng.randint(0, a), rng.randint(0, max(0, a // 4))]) for a in auth]
  flags = (base.get("flags", 0) & C.FLAG_LOOP_PD) | rng.choice([0, C.FLAG_FF_CAP, C.FLAG_FF_CAP])
  if kind == "v3" and rng.random() < 0.5:
    flags = base.get("flags", 0)
  reshaped = False
  if hasattr(C, "cap_slope_excess"):
    # revision 2.4 refuses an A table steeper than the cap slope rule: lower knots (only lower, as the spec reshaped
    # cal_fd_v3) until it holds, then keep F <= A. The kinds keep their shape within the rule.
    axis, rl_d = C.cal_values(base)["spd_axis"], C.cal_values(base)["rl_d"]
    auth, reshaped = reshape_cap_slope(axis, list(auth), rl_d)
    ff = [min(f, a) for f, a in zip(ff, auth)]
  if getattr(C, "REV27_LAYOUT", False):
    # 2.8 round 4 (cross rule auth_at_limit): the cave refuses auth_d below min(d_max, STOCK_TABLE_MAX); the kinds are
    # raised to that floor, so the A(v) path runs between the floor and d_max
    auth = [max(a, lo) for a in auth]
  ov = dict(base, auth_d=auth, ffcap_d=ff, flags=flags)
  cal = C.cal_values(ov)
  C.validate_cal(cal)
  desc = {"base": base_name, "kind": kind, "d_max": d_max, "auth_d": auth, "ffcap_d": ff, "flags": flags,
          "reshaped_for_24": reshaped}
  return C.serialise_cal(cal), desc


def reshape_cap_slope(axis, a, rl_d):
  """Lower the higher knot of every segment that breaks consts.cap_slope_excess until none does (values only fall,
  1 everywhere always passes, so this ends). Returns (table, changed)."""
  from fractions import Fraction
  changed = False
  while C.cap_slope_excess(axis, a, rl_d) > 0:
    for i in range(len(axis) - 1):
      dx, dy = axis[i + 1] - axis[i], a[i + 1] - a[i]
      slew = C.SPEED_SLEW_DN_Q15 if dy > 0 else C.SPEED_SLEW_UP_Q15
      lim = int(Fraction(rl_d * dx * 32768, slew))      # the largest |dy| the rule allows on this segment
      if dy > lim:
        a[i + 1] = a[i] + lim
        changed = True
      elif -dy > lim:
        a[i] = a[i + 1] + lim
        changed = True
  return a, changed


def sat_sequence(rng, n, p_refuse=0.02):
  seq = []
  spd = rng.choice(KNOTS) + rng.randint(-6, 6)
  spd = max(0, min(600, spd))
  vdir, vrate, vleft = rng.choice([-1, 1]), rng.choice([0.25, 0.5, 1, 1, 2]), rng.randint(50, 400)
  vacc = 0.0
  th16 = rng.randint(-200, 200)
  tgt = th16 * 10 // 16
  goal = rng.choice([-1, 1]) * rng.randint(200, 1500)
  ctr = rng.randrange(16)
  armed_at = 30 + rng.randint(0, 5)
  rel_kind, rel_left, next_rel = None, 0, armed_at + rng.randint(120, 400)
  drv = 0
  gap_left = 0
  for t in range(n):
    inp = A.default_inputs()
    # speed through the knots
    vleft -= 1
    if vleft <= 0:
      vdir, vrate, vleft = rng.choice([-1, 1]), rng.choice([0.25, 0.5, 1, 1, 2]), rng.randint(50, 400)
    vacc += vrate
    while vacc >= 1:
      vacc -= 1
      spd += vdir
      if spd <= 0 or spd >= 300:
        vdir = -vdir
        spd = max(0, min(300, spd))
    inp["speed_raw"] = spd
    # releases from the cap
    if rel_left == 0 and t >= next_rel:
      rel_kind, rel_left = rng.choice(["stale", "driver", "flag", "exit", "standby"]), rng.randint(20, 90)
      next_rel = t + rel_left + rng.randint(150, 450)
      if rng.random() < 0.3:
        goal = -goal
    if rel_left:
      rel_left -= 1
    else:
      rel_kind = None
    drv = rng.choice([3000, -3000]) if rel_kind == "driver" else (rng.randint(-200, 200) if rng.random() < 0.05 else drv)
    if rel_kind != "driver" and abs(drv) > 400:
      drv = 0
    inp["drv_raw"] = drv
    if rel_kind == "flag":
      inp.update(speed_bad=1, speed_target=C.SPEED_SUBST_RAW if rng.random() < 0.5 else spd)
    if rel_kind == "exit" and rel_left > 5:
      inp["lk_state"] = rng.choice([3, 7])
    # target walks to the goal by up to one jump row per frame; the wheel stays near where it is
    jr = max(1, JUMP_ROW[spd] // C.A_PER_TGT)
    if t >= armed_at and rng.random() < 0.01:
      goal = rng.choice([-1, 1]) * rng.randint(200, 1500)
    th16 = max(-9000, min(9000, th16 + rng.randint(-2, 2)))
    m = -th16
    inp.update(m_rel=m, m_abs=m, sas16=th16 + rng.randint(-2, 2), motor_w=rng.randint(-40, 40) if t >= armed_at else 0)
    fr = None
    if t >= armed_at - 4:
      if t < armed_at:
        ctr = (ctr + 1) & 0xF
        fr = A.angle_frame(ctr, C.MODE_STANDBY, tgt)
      elif rel_kind == "stale":
        fr = None
      elif rel_kind == "standby" and rel_left > 10:
        ctr = (ctr + 1) & 0xF
        fr = A.angle_frame(ctr, C.MODE_STANDBY, tgt)
      elif rng.random() < 0.45:
        tgt = goal if abs(goal - tgt) <= jr else tgt + (jr if goal > tgt else -jr)
        ctr = (ctr + 1) & 0xF
        fr = A.angle_frame(ctr, C.MODE_DRIVE, tgt)
    inp["frame"] = fr
    if gap_left == 0 and t > armed_at + 50 and rng.random() < 0.001:
      gap_left = rng.randint(1, 30)
    if gap_left:
      gap_left -= 1
      inp.update(lk_torque_on=0, fade_state=0, buzz=0)
    if rng.random() < p_refuse:
      inp["tx_refuse"] = rng.choice([[C.TX_HANDLE_FAST], [C.TX_HANDLE_SLOW], [C.TX_HANDLE_FAST, C.TX_HANDLE_SLOW]])
    seq.append(inp)
  prev_p = True
  for inp in seq:
    inp["called"] = prev_p
    prev_p = inp["lk_torque_on"] == 1 or inp["fade_state"] != 0 or inp["buzz"] != 0
  return seq


def wrap_ff_raw(cls):
  """A subclass that also records the UNCAPPED feed-forward each steering tick (stage_ff has no state side effects;
  it is evaluated once more with the cap off). Used only for the exercised counters."""
  class FFRaw(cls):
    _nocap = False

    def ff_cap(self, v_raw):
      return None if self._nocap else super().ff_cap(v_raw)

    def stage_ff(self, v_raw):
      self._nocap = True
      try:
        self._ff_raw = super().stage_ff(v_raw)
      finally:
        self._nocap = False
      return super().stage_ff(v_raw)
  return FFRaw


class Stats23:
  """What the 2.3 sequences exercised, and the spec's P1a / P1b / P2 checks (tests/test_properties _stock_lim_ok,
  _ff_ok) run on the reference each tick, counted rather than asserted. The cave equals the reference byte for byte on
  every compared tick, so a property that holds on the reference holds on the cave for the same ticks."""

  def __init__(self):
    self.c = dict(steer_ticks=0, auth_binds=0, auth_clip_flag=0, stock_clip_flag=0, d_sat=0, knot_cross_saturated=0,
                  ff_cap_binds=0, ff_flag_ticks=0, release_from_cap=0, p1b_lag_ticks=0, p1a_p1b_violations=0,
                  p2_violations=0, shaper_clamp=0)
    self.prev = None
    self.prev_v = None
    self.prev_auth_sat = False
    self.consumed = 0

  def before(self, ref, inp):
    ref._lim_before = inp["stock_lim"] if "stock_lim" in inp else ref.mem.rd(C.STOCK_LIM, "s16")

  def after(self, ref, inp, o):
    c = self.c
    if not o.get("called"):
      self.consumed = 0
      self.prev = None
      return
    r = o["reason"]
    v = A.sat(ref.mem.rd(C.SPEED, "s16"), 0, C.SPEED_MAX_RAW)
    f = ref.st("id_flags")
    if r == C.R_STEERING:
      c["steer_ticks"] += 1
      c["auth_binds"] += bool(getattr(ref, "_auth_binds", False))
      c["auth_clip_flag"] += bool(f & C.ID_AUTH_CLIP)
      c["stock_clip_flag"] += bool(f & C.ID_STOCK_CLIP)
      c["d_sat"] += bool(f & C.ID_D_SAT)
      c["shaper_clamp"] += bool(f & C.ID_SHAPER_CLAMP)
      if self.prev_auth_sat and self.prev_v is not None and any(min(self.prev_v, v) < k <= max(self.prev_v, v) or
                                                                 min(self.prev_v, v) <= k < max(self.prev_v, v)
                                                                 for k in KNOTS) and self.prev_v != v:
        c["knot_cross_saturated"] += 1
      if ref.flags() & C.FLAG_FF_CAP:
        c["ff_flag_ticks"] += 1
        raw = getattr(ref, "_ff_raw", None)
        if raw is not None and getattr(ref, "_ff", None) is not None and raw != ref._ff:
          c["ff_cap_binds"] += 1
    elif self.prev == C.R_STEERING and self.prev_auth_sat and o["slot_written"]:
      c["release_from_cap"] += 1
    try:
      TP._stock_lim_ok(0, inp, o, self.consumed, ref)
    except AssertionError:
      c["p1a_p1b_violations"] += 1
    if getattr(ref, "_auth_lag", 0):
      c["p1b_lag_ticks"] += ref._auth_lag
      ref._auth_lag = 0
    try:
      TP._ff_ok(0, inp, o, self.consumed, ref)
    except AssertionError:
      c["p2_violations"] += 1
    self.prev_auth_sat = r == C.R_STEERING and bool(f & C.ID_D_SAT) and bool(getattr(ref, "_auth_binds", False))
    self.prev = r
    self.prev_v = v
    self.consumed = o["slot"] if o["slot_written"] else inp["slot_entry"]
