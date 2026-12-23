# Copyright (c) 2026-, Zeph Leggett.
#
# This file is part of zoompilot and is licensed under the MIT License.
# See the LICENSE.md file in the root directory for more details.
"""Property tests (i)-(vii) on seeded random sequences (hypothesis is not installed; stdlib random, fixed seeds).

(i)   rate limit: every written slot is 0 (gate-to-zero) or within rl_slot of what lkas_output consumed last tick
(ii)  whenever the gate says not STEERING in angle mode, the slot is the release of last tick's value (0 when
      rl_release_d = 0; else |slot| falls by exactly rl_rel_slot, no sign change); never written in stock mode
(iii) nothing is written outside the state block in stock mode
(iv)  no state survives a magic mismatch
(v)   target taken only from good frames
(vi)  clamp never tighter than panda
(vii) declared widths never exceeded (WidthError never raised)
plus: forbidden addresses never written, odd symmetry, stock-override backstop; revision 2.1: the transmit writes only
its buffers and pending words, and the last frame sent before any not-called tick has ARMED = 0 (closing frame).
Revision 2.3 (P1 / P2): on every steering tick the pre-slot value |x| <= min(d_max, stock limit, A(v)), with A(v)
taken as the floor of the EXACT straight line between the knots (so the spec's interpolation can never round past
it); the slot is within the slot of that bound or falling toward it at the full rate limit (never a step); the
feed-forward |FF| <= F(v) exactly whenever FLAG_FF_CAP is set.
"""
import fractions
import random

import pytest

import cal_sources as CS
from helpers import Rig, random_sequence, seeds
from scenarios import A, C
import scenarios as S

N_SEQ = 40
N_TICKS = 400
BLOCK = range(C.STATE_BASE, C.STATE_BASE + C.STATE_SIZE)


# V6 (V6-B5) fixes the release step at 8: the V6 build's "release" calibration is the same block at the legal step
RELEASE_CAL = C.serialise_cal(C.cal_values({"rl_release_d": C.REL_STEP_D if getattr(C, "REV6", False) else 3, "d_max": 552}))
# revision 2: feed-forward on, i_max a real table, d_max at the stock clamp so the stock limit binds above 10 km/h
FF_CLIP_OV = S.FF_CLIP
CALS = {"instant": None, "release": RELEASE_CAL, "ff_clip": C.serialise_cal(C.cal_values(FF_CLIP_OV)),
        "first_drive": C.serialise_cal(CS.load("cal_first_drive")),
        "pd": C.serialise_cal(C.cal_values({"flags": C.FLAG_LOOP_PD})),
        # revision 2.3: the two control rev3 proposals (A(v), F(v), FLAG_FF_CAP)
        # 2.8 round 4: in 2.7 with auth_d raised to the cave's floor (cross rule auth_at_limit, scenarios._v3_at_limit)
        "fd_v3": S.cal_blob(S._v3_at_limit("cal_fd_v3")), "target_v3": S.cal_blob(S._v3_at_limit("cal_target_v3"))}


def exact_cap(cal, name, v_raw):
  """floor of the exact piecewise-linear table value at v_raw (rational arithmetic, independent of the spec code)."""
  ax = [cal.s32("spd_axis", i) for i in range(C.N_SPD)]
  ys = [cal.s32(name, i) for i in range(C.N_SPD)]
  v = max(0, min(C.SPEED_MAX_RAW, v_raw))
  if v >= ax[-1]:
    return ys[-1]
  i = max(k for k in range(C.N_SPD - 1) if ax[k] <= v)
  y = fractions.Fraction(ys[i]) + fractions.Fraction(ys[i + 1] - ys[i]) * fractions.Fraction(v - ax[i], ax[i + 1] - ax[i])
  return y.numerator // y.denominator


def run_seq(inputs, ref=None, check=None):
  ref = ref or A.AngleRef()
  consumed = 0                      # what lkas_output consumed last tick, tracked by the harness itself
  for t, inp in enumerate(inputs):
    ref._lim_before = inp["stock_lim"] if "stock_lim" in inp else ref.mem.rd(C.STOCK_LIM, "s16")
    o = ref.tick(dict(inp))         # (vii): any WidthError fails the test
    if not o["called"]:
      consumed = 0                  # lkas_reset_ctrl ran instead of lkas_output; it writes the slot 0 (0x487EC)
      _not_called_ok(t, ref)
      ref._tx_due = C.CTR_RESTART_FRAMES
      continue
    if check:
      check(t, inp, o, consumed, ref)
    consumed = o["slot"] if o["slot_written"] else inp["slot_entry"]
  return ref


def expected_release(prev, rr):
  if rr == 0:
    return 0
  return prev - rr if prev > rr else prev + rr if prev < -rr else 0


def _rl_ok(t, inp, o, prev, ref):
  if o["slot_written"] and o["reason"] == C.R_STEERING:
    s = o["slot"]
    assert abs(s - prev) <= ref.st("rl_slot"), (t, s, prev, ref.st("rl_slot"))


def _gate_ok(t, inp, o, prev, ref):
  if inp.get("speed_bad") and ref.st("mode_class") == 1:
    assert o["reason"] != C.R_STEERING, (t, "steered on an untrusted speed")     # revision 2.2
  if not o["slot_written"]:
    # Stock mode only (also on the tick a gap is predicted from stock mode).
    assert ref.st("mode_class") == 0 and o["reason"] == C.R_NO_REQUEST, t
  elif o["reason"] != C.R_STEERING:
    s = o["slot"]
    # revision 2.4: CALL_GAP and STATE_FAULT write 0 at once like CAL_INVALID (after a real gap stock has already
    # zeroed the slot; after an overrun the gap is treated the same way)
    want = (0 if o["reason"] in (C.R_CAL_INVALID, getattr(C, "R_STATE_FAULT", -1), getattr(C, "R_CALL_GAP", -1))
            else expected_release(prev, ref.st("rl_rel_slot")))
    assert s == want, (t, o["reason"], s, prev)
    assert abs(s) <= abs(prev) and s * prev >= 0, t


def _not_called_ok(t, ref):
  """Revision 2.1: the last 0x6B2 sent before a not-called tick shows ARMED = 0 (or none was ever sent)."""
  assert not getattr(ref, "_last_armed", 0), (t, "last frame before a call gap shows ARMED = 1")


def _tx_ok(t, inp, o, prev, ref):
  """Revision 2.1 transmit: only the two buffers and the pending halfwords, only for pending frames; a refused frame
  writes its buffer but no pending word."""
  pend = o["tx_pending"]
  want = {}
  for bit, h in ((1, C.TX_HANDLE_FAST), (2, C.TX_HANDLE_SLOW)):
    if pend & bit:
      want[C.TX_BUF[h]] = 8
      if h in o["tx_sent"]:
        want[C.TX_PEND[h]] = 2
  got = dict(o["tx_writes"])
  assert got == want and len(got) == len(o["tx_writes"]), (t, got, want)
  assert all(C.ALLOWED_TX_WRITES[a] == n for a, n in got.items()), t


def _forbidden_ok(t, inp, o, prev, ref):
  for a, n in o["writes"]:
    for f in C.FORBIDDEN_WRITES:
      assert not (a <= f < a + n or f <= a < f + 4), (t, hex(a))
    if a not in BLOCK:
      assert a in C.ALLOWED_STOCK_WRITES and n == C.ALLOWED_STOCK_WRITES[a], (t, hex(a))
      if a != C.SLOT:
        assert o["reason"] in (C.R_STEERING, C.R_AUTHORITY_ZERO), (t, hex(a), o["reason"])


def _stock_lim_ok(t, inp, o, prev, ref):
  """(viii) revision 2: while steering, |slot| <= slot of min(d_max, stock limit read this tick), or it is still
  falling at the full rate limit from above it. A stock word outside 1..1724 is never believed (never widens).
  Revision 2.3 (P1): the bound includes A(v) (exact line, floored), and the pre-slot value |x| is always within it:
  the output follows a falling cap through the rate limiter, never steps, and never sits above it."""
  if not (o["slot_written"] and o["reason"] == C.R_STEERING):
    return
  lim = ref._lim_before if 1 <= ref._lim_before <= C.STOCK_TABLE_MAX else C.STOCK_TABLE_MAX
  v_raw = A.sat(inp["speed_raw"], 0, C.SPEED_MAX_RAW)
  a = exact_cap(ref.cal, "auth_d", v_raw) if "auth_d" in C.CAL_OFFSETS else 1 << 30     # (2.2 layout under compat)
  dlim = min(ref.cal.s32("d_max"), lim, a)
  x = getattr(ref, "_x", None)       # (a negative-control variant that replaces stage_output has no copy)
  ref._x = None
  assert x is None or abs(x) <= dlim, (t, x, dlim)
  b = A.mul_shr(dlim, ref.st("ginv"), C.SLOT_SHIFT)
  s = o["slot"]
  assert abs(s) <= b or abs(s) == abs(prev) - ref.st("rl_slot"), (t, s, prev, b)
  assert abs(s) <= max(b, abs(prev)), (t, s, prev, b)           # above the bound only while falling: never grows
  if abs(s) > b:
    ref._auth_lag = getattr(ref, "_auth_lag", 0) + 1


def _ff_ok(t, inp, o, prev, ref):
  """Revision 2.3 (P2): with FLAG_FF_CAP set, |FF| <= F(v) (exact line, floored) on every steering-path tick."""
  if ("ffcap_d" in C.CAL_OFFSETS and o["reason"] in (C.R_STEERING, C.R_AUTHORITY_ZERO) and ref.st("steering")
          and ref.flags() & C.FLAG_FF_CAP):
    v_raw = A.sat(inp["speed_raw"], 0, C.SPEED_MAX_RAW)
    ff = getattr(ref, "_ff", None)
    ref._ff = None                    # computed this tick or not at all (never a stale value from an earlier speed)
    assert ff is None or abs(ff) <= exact_cap(ref.cal, "ffcap_d", v_raw), (t, ff)


def _imax_ok(t, inp, o, prev, ref):
  """(ix) revision 2: |I| <= i_max(v) at this tick's speed on every steering tick (table, not scalar)."""
  if o["reason"] == C.R_STEERING:
    v_raw = A.sat(inp["speed_raw"], 0, C.SPEED_MAX_RAW)
    assert abs(o["i_q16"]) <= ref.interp("i_max_q16", v_raw), (t, o["i_q16"])


def _shaper_ok(t, inp, o, prev, ref):
  """Reference never outside the clamp (revision 2 keeps the hard backstop behind the deceleration). Revision 2.2:
  the reference never moves faster than min(rate_max, rate_row[v]) at the tick's speed: |v| on every steering tick,
  and |r - r_prev| between consecutive steering-path ticks (r is pinned to the wheel only off the steering path)."""
  v_raw = A.sat(inp["speed_raw"], 0, C.SPEED_MAX_RAW)
  r = ref.st("r_q8")
  if o["reason"] == C.R_STEERING:
    lim = min(ref.cal.u16("clamp_row", v_raw) * C.A_PER_TGT, ref.cal.s32("cap_a"))
    assert abs(r) <= lim * C.Q8, t
    rate = min(ref.cal.s32("shaper_rate_max_q8"), ref.cal.u16("rate_row", v_raw))
    assert abs(ref.st("v_q8")) <= rate, (t, ref.st("v_q8"), rate)
    if getattr(ref, "_steer_prev", 0) and abs(r - ref._r_prev) > rate:
      # the one exception: the clamp backstop, when the clamp row fell under r (the speed rose), cuts r to the clamp,
      # toward zero, in one tick (r is never outside the clamp, which takes precedence)
      assert abs(r) == lim * C.Q8 and abs(r) < abs(ref._r_prev) and r * ref._r_prev > 0, (t, r - ref._r_prev, rate)
      ref._clamp_cuts = getattr(ref, "_clamp_cuts", 0) + 1
  ref._r_prev, ref._steer_prev = r, ref.st("steering") if ref.st("reason") in (C.R_STEERING, C.R_AUTHORITY_ZERO) else 0


def _freeze_ok(t, inp, o, prev, ref):
  """Revision 2.2 (control 14 proposal 3a): inside the lock taper the integrator never grows while the output points
  outward, and it moves outward only on ticks whose output points inward (so it can wind out at most to where D
  turns outward, plus one i_step). Inward (unwinding) motion is allowed anywhere."""
  i_old = getattr(ref, "_i_prev", 0) if getattr(ref, "_steer_prev_i", 0) else 0
  if o["reason"] == C.R_STEERING:
    th = ref.st("theta16") * C.A_PER_M16
    if ref.taper(th) < C.Q16 and th != 0:
      sg = 1 if th > 0 else -1
      outward = o["d_pre"] * sg > 0
      i_new = o["i_q16"]
      if outward:
        assert abs(i_new) <= abs(i_old), (t, i_old, i_new)
      if (i_new - i_old) * sg > 0:
        assert not outward, (t, i_old, i_new, o["d_pre"])
  ref._i_prev = o["i_q16"]
  ref._steer_prev_i = 1 if o["reason"] in (C.R_STEERING, C.R_AUTHORITY_ZERO) and ref.st("steering") else 0


def _next_ctr(c):
  return 1 if c >= 15 else c + 1


def _tele_ok(t, inp, o, prev, ref):
  """(x) revision 2 telemetry: counter 0 exactly on the first frame after a restart (start, stock-mode tick, gap),
  1..15 cycling otherwise; the first 0x6B3 after a restart is page IDENT; ARMED consistent with reason and fault."""
  due = getattr(ref, "_tx_due", C.CTR_RESTART_FRAMES)
  if getattr(ref, "_gap", False):
    due = C.CTR_RESTART_FRAMES       # revision 2.4: a detected gap restarts the counter on its own frame
  if getattr(ref, "_tx_due_next", 0):
    due, ref._tx_due_next = ref._tx_due_next, 0
  if ref.st("magic") != C.STATE_MAGIC:
    ref._tx_due_next = C.CTR_RESTART_FRAMES     # revision 2.4: a state fault re-initialises on the next call
  if o["tx_pending"]:
    assert o["tx_pending"] == 3, t
    f, sl = A.decode_fast(o["tx_fast"]), A.decode_slow(o["tx_slow"])
    assert f["chk_ok"] and sl["chk_ok"] and sl["layout"] == C.LAYOUT_VERSION, t
    if due:
      assert f["ctr"] == 0 and sl["ctr"] == 0 and sl["page"] == C.PAGE_IDENT, (t, f["ctr"], sl["ctr"])
    else:
      assert f["ctr"] == _next_ctr(ref._last_ctr) and sl["ctr"] == f["ctr"], (t, f["ctr"], ref._last_ctr)
    ref._last_ctr = f["ctr"]
    ref._last_armed = f["armed"]
    ref._tx_due = max(0, due - 1)
    if f["reason"] == C.R_STEERING:
      assert f["armed"] == 1 and f["running"] == 1, t
    if f["fault"] or f["reason"] in (C.R_STOCK_INHIBIT, C.R_CAL_INVALID, C.R_MODE_SWITCH_PENDING):
      assert f["armed"] == 0, (t, f)
  if getattr(ref, "_last_armed", 0):
    # Revision 2.1 closing frame: while the last 0x6B2 sent shows ARMED = 1, the EPS is still armed at every tick end.
    assert ref.armed_bit(), (t, "ARMED fell without a closing frame")
  if ref.st("mode_class") == 0:
    ref._tx_due = C.CTR_RESTART_FRAMES


def _fade_ref(inp, o, prev, ref):
  """Revision 2.4 (fade0): on a steering call that forces the stock fade full from a gain below full, the reference
  is the delivered output, prev x gain / 0x400 toward 0 (consts / protocol 2.6). Not under rev23compat."""
  import rev23compat as R23
  on = A.AngleRef.fade_entry is R23._BASE["fade_entry"] or "fade0" in R23.ON
  if (on and o["reason"] in (C.R_STEERING, C.R_AUTHORITY_ZERO) and inp.get("fade_state") == 1
          and inp.get("fade_gain", 0x400) < 0x400):
    g = max(0, inp["fade_gain"])
    return (abs(prev) * g >> 10) * (1 if prev >= 0 else -1)
  return prev


def _all_ok(t, inp, o, prev, ref):
  a = (t, inp, o, _fade_ref(inp, o, prev, ref), ref)
  _ff_ok(*a)
  _rl_ok(*a)
  _gate_ok(*a)
  _forbidden_ok(*a)
  _stock_lim_ok(*a)
  _imax_ok(*a)
  _shaper_ok(*a)
  _freeze_ok(*a)
  _tele_ok(*a)
  _tx_ok(*a)


@pytest.mark.parametrize("cal", sorted(CALS))
@pytest.mark.parametrize("rng", seeds(N_SEQ), ids=lambda r: "")
def test_i_ii_rate_limit_gate_forbidden_widths(rng, cal):
  run_seq(random_sequence(rng, N_TICKS), ref=A.AngleRef(cal_blob=CALS[cal]), check=_all_ok)


def test_ii_release_reaches_zero_in_bound():
  """With a release rate, |slot| reaches 0 within ceil(|s0| / rl_rel_slot) gated ticks."""
  r = Rig(cal={"rl_release_d": 3, "d_max": 552, "kpi_q16": [4 * C.Q16] * C.N_SPD, "global_scale_q16": C.Q16}, speed_raw=20)
  r.arm_and_drive(300, tgt=-300)
  s0 = r.last["slot"]
  rr = r.st("rl_rel_slot")
  n = 0
  while True:
    n += 1
    o = r.tick(A.angle_frame(r.nctr(), 0, 0))       # protocol error: gate
    if o["slot"] == 0:
      break
  assert s0 > 0 and n == -(-s0 // rr)


def _gap_sequence(rng, n):
  """Random inputs where the cave is skipped exactly when the firmware would skip it: the 0x48AEC predicate on the
  previous tick's stock state. Gaps are forced at random, frames of every kind keep arriving through them."""
  seq = random_sequence(rng, n)
  t = 20
  while t < n - 5:
    if rng.random() < 0.08:
      g = rng.randint(1, 120)
      seq[t - 1].update(lk_torque_on=rng.choice([0, 2]), fade_state=0, buzz=0)
      for k in range(t, min(n, t + g)):
        seq[k].update(lk_torque_on=rng.choice([0, 2]), fade_state=0, buzz=0, lk_state=rng.randint(0, 7))
        if rng.random() < 0.5:
          seq[k]["frame"] = A.angle_frame(rng.randrange(16), C.MODE_DRIVE, rng.randint(-8192, 8191))
      t += g
    t += 1
  prev_p = True
  for inp in seq:
    inp["called"] = prev_p
    prev_p = inp["lk_torque_on"] == 1 or inp["fade_state"] != 0 or inp["buzz"] != 0
  return seq


def _path_runs(prev_inp):
  """The 0x48AEC predicate on the previous tick's stock state: False means the cave predicted the gap."""
  return prev_inp["lk_torque_on"] == 1 or prev_inp["fade_state"] != 0 or prev_inp["buzz"] != 0


def _unpred_gap_sequence(rng, n):
  """Revision 2.4 (red-team finding 1): random inputs with gaps the cave cannot predict: the 0x48AEC predicate is
  forced false for 1..300 ticks at random, whatever the stock state on the previous tick, and the main loop overruns at
  random (tick_dt 5000..40000 counts). Stock as it reacts [read]: lkas_reset_ctrl zeroes the fade on every skipped
  tick, so the first called tick after a gap sees fade state 0 or 1 with a gain below full."""
  seq = random_sequence(rng, n)
  t = 20
  while t < n - 5:
    r = rng.random()
    if r < 0.03:
      g = rng.choice([1, 2, 3, 5, 49, 50, 51, 100, rng.randint(1, 300)])
      for k in range(t, min(n, t + g)):
        seq[k].update(called=False, fade_state=0, fade_gain=0, fade_integ=0)
        if k == t and _path_runs(seq[t - 1]):
          seq[k]["unpredicted"] = 1   # harness marker: the cave could not send a closing frame before it
        seq[k].pop("tick_dt", None)     # nominal ticks inside a gap: the detector's blind case (sc_alias50) is apart
      if t + g < n:
        gain = rng.choice([0, 2, 4])
        seq[t + g].update(fade_state=rng.choice([0, 1]) if gain == 0 else 1, fade_gain=gain, fade_integ=gain << 15)
      t += g
    elif r < 0.05:
      for k in range(t, min(n, t + rng.randint(1, 40))):
        if seq[k].get("called", True) is False:
          break
        seq[k]["tick_dt"] = rng.choice([rng.randint(5000, 10000), rng.randint(10001, 40000), 27500])
    t += 1
  return seq


@pytest.mark.parametrize("cal", sorted(CALS))
@pytest.mark.parametrize("rng", seeds(20, base=0x24A0), ids=lambda r: "")
def test_unpredicted_gaps_need_fresh_standby_then_drive(rng, cal):
  """Revision 2.4: after any skipped tick, predicted or not, no steering before a fresh good STANDBY then a fresh good
  DRIVE on called ticks; the first steering slot is within rl_slot of 0; (i)-(vii) hold on every called tick."""
  check_gap_property(_unpred_gap_sequence(rng, 600), A.AngleRef(cal_blob=CALS[cal]))


@pytest.mark.parametrize("cal", sorted(CALS))
@pytest.mark.parametrize("rng", seeds(30, base=0xF0), ids=lambda r: "")
def test_call_gaps_need_fresh_standby_then_drive(rng, cal):
  """After any gap: no steering before a fresh good STANDBY then a fresh good DRIVE on called ticks, never toward a
  target accepted before the gap; (i)-(vii) and the write rules hold on every called tick."""
  check_gap_property(_gap_sequence(rng, 600), A.AngleRef(cal_blob=CALS[cal]))


def check_gap_property(seq, ref):
  consumed = 0
  phase = "free"            # before the first gap the ordinary properties cover it
  post = set()
  last_ctr = None
  prev_called = True
  gaps = steer_after = 0
  for t, inp in enumerate(seq):
    pre_ctr = ref.mem.rd(C.P_CTR, "u8")
    rx_bit = ref.mem.rd(C.P_RX, "u8") & 0x20
    ref._lim_before = inp["stock_lim"] if "stock_lim" in inp else ref.mem.rd(C.STOCK_LIM, "s16")
    o = ref.tick(dict(inp))
    if not o["called"]:
      if not inp.get("unpredicted"):
        _not_called_ok(t, ref)      # revision 2.4: an unpredicted gap has no closing frame; CALL_GAP reports it after
      ref._last_armed = 0
      ref._tx_due = C.CTR_RESTART_FRAMES
      if prev_called:
        gaps += 1
      prev_called = False
      phase, post, last_ctr, consumed = "need_standby", set(), None, 0
      continue
    prev_called = True
    if getattr(ref, "_gap_any", False):   # revision 2.4: a detected gap resets like a not-called tick, before the frame
      phase, post, last_ctr, consumed = "need_standby", set(), None, 0
    _all_ok(t, inp, o, consumed, ref)
    consumed = o["slot"] if o["slot_written"] else inp["slot_entry"]
    fr = inp["frame"]
    good = False
    if fr is not None:
      f = A.parse_243(fr)
      good = (A.frame_checksum(fr) == fr[7] and not (rx_bit and f["ctr"] == pre_ctr) and f["ctr"] != last_ctr)
      if good:
        last_ctr = f["ctr"]
    inhibit = inp["lk_state"] != 6 or not 1 <= inp["variant"] <= 4 or inp["fault_word"] & 0x600
    if phase != "free":
      if good:
        f = A.parse_243(fr)
        marker_ok = f["req"] == C.REQ_ZERO and (f["p8"] >> 8) == C.MARKER
        mode = (f["p8"] >> 6) & 3
        valid = marker_ok and mode in (1, 2) and (f["p8"] >> 2) & 0xF == 0 and f["pc"] == 0
        t14 = ((f["p8"] & 3) << 12) | f["pa"]
        if valid:
          post.add((t14 - 0x4000 if t14 & 0x2000 else t14) * 16)
        if valid and mode == 1 and not inhibit:
          phase = "standby_seen"
        elif valid and mode == 2 and phase in ("standby_seen", "drive_seen") and not inhibit:
          phase = "drive_seen"
        elif not valid:
          phase = "need_standby"
      if inhibit and phase != "drive_seen":
        phase = "need_standby"
      if o["reason"] == C.R_STEERING:
        assert phase == "drive_seen", (t, phase)
        assert ref.st("tgt_acc") in post, t
        steer_after += 1
      if inhibit:
        phase = "need_standby"
  return gaps, steer_after


def test_call_gaps_exercised():
  tot_g = tot_s = 0
  for rng in seeds(30, base=0xF0):
    g, s = check_gap_property(_gap_sequence(rng, 600), A.AngleRef())
    tot_g += g
    tot_s += s
  assert tot_g > 100 and tot_s > 50, (tot_g, tot_s)


def test_i_rate_limit_under_steady_steering_stress():
  """Long steering runs with big target swings inside the jump limit and wild sensor inputs."""
  rng = random.Random(7)
  for G in (128, 344, 1024):
    r = Rig(G=G, speed_raw=20)
    r.arm_and_drive(5)
    prev = r.ref.st("slot_consumed")
    tgt = 0
    for t in range(3000):
      tgt = max(-4000, min(4000, tgt + rng.randint(-300, 300)))
      o = r.drive(tgt, m_rel=rng.randint(-3000, 3000), motor_w=rng.randint(-32768, 32767),
                  drv_raw=rng.choice([0, rng.randint(-600, 600)]))
      _rl_ok(t, None, o, prev, r.ref)
      prev = o["slot"]
    assert r.ref.st("rl_slot") >= 1


@pytest.mark.parametrize("rng", seeds(20, base=0xB0), ids=lambda r: "")
def test_iii_stock_mode_writes_nothing_outside_block(rng):
  ref = A.AngleRef()
  # Any history first (angle mode included), then only stock-classified frames.
  run_seq(random_sequence(rng, 150), ref=ref)
  ref._mode_prev = ref.st("mode_class")

  def chk(t, inp, o, prev, r):
    if o["mode_class"] == 0:
      assert all(a in BLOCK and a + n <= BLOCK.stop for a, n in o["writes"]), (t, o["writes"])
      if o["tx_pending"]:
        # revision 2.1: only the closing frame of the tick that leaves angle mode while armed, showing ARMED = 0
        assert getattr(r, "_mode_prev", 0) == 1 and not A.decode_fast(o["tx_fast"])["armed"], t
    r._mode_prev = o["mode_class"]
  # The first stock-classified good frame switches mode; after it, every tick must be silent.
  seq = random_sequence(rng, 300, stock_only=True)
  run_seq(seq, ref=ref, check=chk)


def test_iii_fresh_device_no_frames_is_silent():
  r = Rig()
  for _ in range(200):
    o = r.tick(None)
    assert all(a in BLOCK for a, _ in o["writes"]) and not o["slot_written"]


@pytest.mark.parametrize("rng", seeds(15, base=0xC0), ids=lambda r: "")
def test_iv_no_state_survives_magic_mismatch(rng):
  seq = random_sequence(rng, 120)
  # Reference: a block of zeros (wrong magic) and identical stock RAM history.
  a = A.AngleRef()
  b = A.AngleRef()
  garbage = bytes(rng.randrange(256) for _ in range(C.STATE_SIZE))
  if garbage[:4] == C.STATE_MAGIC.to_bytes(4, "big"):
    garbage = b"\x00" + garbage[1:]
  b.mem.wr_bytes(C.STATE_BASE, garbage)
  for inp in seq:
    oa, ob = a.tick(dict(inp)), b.tick(dict(inp))
    assert oa["slot"] == ob["slot"] and oa["writes"] == ob["writes"]
  assert a.mem.rd_bytes(C.STATE_BASE, C.STATE_SIZE) == b.mem.rd_bytes(C.STATE_BASE, C.STATE_SIZE)


def test_iv_magic_lost_mid_drive_resets_everything():
  r = Rig()
  r.arm_and_drive(120, tgt=30)
  assert r.st("steering") == 1
  r.ref.mem.wr(C.STATE_BASE, "u32", 0)
  o = r.drive(30)
  assert r.st("armed") == 0 and r.st("ref_latched") == 0 and o["reason"] == C.R_MODE_SWITCH_PENDING
  assert o["slot"] == 0


@pytest.mark.parametrize("rng", seeds(25, base=0xD0), ids=lambda r: "")
def test_v_target_only_from_good_frames(rng):
  seq = random_sequence(rng, N_TICKS)
  ref = A.AngleRef()
  good = {0}
  last_ctr = None
  for inp in seq:
    fr = inp["frame"]
    pre_ctr = ref.mem.rd(C.P_CTR, "u8")
    rx_bit = ref.mem.rd(C.P_RX, "u8") & 0x20
    o = ref.tick(dict(inp))
    if fr is not None:
      f = A.parse_243(fr)
      ok_chk = A.frame_checksum(fr) == fr[7]
      repeated = bool(rx_bit) and f["ctr"] == pre_ctr
      if ok_chk and not repeated and f["ctr"] != last_ctr:
        last_ctr = f["ctr"]
        t = ((f["p8"] & 3) << 12) | f["pa"]
        good.add((t - 0x4000 if t & 0x2000 else t) * 16)
    assert ref.st("tgt_acc") in good


def test_vi_clamp_never_tighter_than_panda():
  cv = C.cal_values()
  rng = random.Random(3)
  for r in range(C.SPEED_MAX_RAW + 1):
    eps = min(cv["clamp_row"][r] * C.A_PER_TGT, cv["cap_a"])
    vmin = C.eps_speed_to_panda_floor_ms(r)
    for v in [vmin, vmin + 0.01, vmin + 0.3] + [vmin + rng.random() * 5 for _ in range(3)]:
      pa, pd = C.panda_angle_limits(v)
      assert eps >= min(pa, C.CAP_DEG * 10) * C.A_PER_TGT, (r, v)
      assert cv["jump_row"][r] >= pd * C.A_PER_TGT, (r, v)   # one tick after the previous frame
      # revision 2.2: the shaper's rate is never below panda's sustained target rate (d per frame, 128 frames/s)
      assert cv["rate_row"][r] * 1000 >= min(pd * C.A_PER_TGT * C.PANDA_RT_FRAMES_PER_S * 4 * C.Q8, C.RATE_CAP_Q8 * 1000)
  assert C.panda_row()["max_angle"] * C.A_PER_TGT == cv["cap_a"]


def test_vi_panda_limits_match_reference_formula():
  # float64 reference of lateral.h; float32 panda value may differ by one count at most
  import math
  for v in (0.0, 1.0, 2.5, 5.0, 10.0, 16.7, 25.0, 33.3, 45.0):
    fs = max(v - 1.0, 1.0)
    cf = 1.0 / (1.0 - C.SLIP_FACTOR * fs * fs) / C.WHEELBASE
    ang = (3.0 + 9.81 * 0.06) / (fs * fs) * C.STEER_RATIO / cf * 180 / math.pi
    assert abs(C.panda_angle_limits(v)[0] - int(ang * 10 + 1.0)) <= 1


@pytest.mark.parametrize("rng", seeds(10, base=0xE0), ids=lambda r: "")
def test_odd_symmetry_of_control_path(rng):
  """Mirror every angle, rate, torque and target: the slot mirrors exactly (all rounding is toward zero)."""
  a, b = Rig(speed_raw=100), Rig(speed_raw=100)
  for r in (a, b):
    r.latch_ref()
    r.standby(0)
  tgt = 0
  for t in range(300):
    tgt = max(-600, min(600, tgt + rng.randint(-5, 5)))
    m = rng.randint(-800, 800)
    w = rng.randint(-3000, 3000)
    d = rng.choice([0, rng.randint(-700, 700)])
    oa = a.drive(tgt, m_rel=m, sas16=-m, motor_w=w, drv_raw=d)
    ob = b.drive(-tgt, m_rel=-m, sas16=m, motor_w=-w, drv_raw=-d)
    assert oa["slot"] == -ob["slot"] and oa["reason"] == ob["reason"], t


@pytest.mark.parametrize("torque", [769, 900, 2000, 32767])
def test_stock_override_backstop_never_reached(torque):
  """Stock detector 0x4AD8A, conservative model: LPF(|driver|) taken as |driver| (fires earliest). Opposing signs of
  driver (m-sign) and LKAS torque (sign of the slot) with |driver| > 768 for 375 ticks -> stock override.
  The law must zero the slot first."""
  for sgn in (1, -1):
    r = Rig()
    r.arm_and_drive(100, tgt=0)
    cnt, maxcnt, first_zero = 0, 0, None
    for t in range(600):
      # Wheel held off target so the loop pushes against the driver.
      o = r.drive(0, m_rel=sgn * 400, sas16=-sgn * 400, drv_raw=sgn * torque)
      s = o["slot"]
      opposing = (sgn * torque > 0 and s < 0) or (sgn * torque < 0 and s > 0)
      cnt = cnt + 1 if (opposing and torque > C.STOCK_OVR_THRESH) else 0
      maxcnt = max(maxcnt, cnt)
      if s == 0 and first_zero is None:
        first_zero = t
    assert maxcnt < 20 and first_zero is not None and first_zero <= C.cal_values()["law_latch_n"]


def test_stock_override_backstop_random_large_torque():
  rng = random.Random(11)
  r = Rig()
  r.arm_and_drive(100, tgt=0)
  cnt = maxcnt = 0
  for t in range(2000):
    d = rng.choice([1, -1]) * rng.randint(769, 4000)
    o = r.drive(0, m_rel=rng.randint(-600, 600), drv_raw=d)
    s = o["slot"]
    cnt = cnt + 1 if ((d > 0 and s < 0) or (d < 0 and s > 0)) else 0
    maxcnt = max(maxcnt, cnt)
  assert maxcnt < C.STOCK_OVR_TICKS // 10
