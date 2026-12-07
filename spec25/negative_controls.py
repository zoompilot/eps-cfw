"""WP3 negative controls: deliberately wrong variants of the spec. Each must be caught by at least one provided test
vector (golden tick files, golden frames) or property probe. python3 -I negative_controls.py prints what catches what.

A variant nobody catches means the tests are too weak, not that the variant is harmless.
"""
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "tests"))

import angle_ref_mazda as A  # noqa: E402
import consts as C  # noqa: E402

GOLD = os.path.join(HERE, "tests", "golden")


# ---- variants ---------------------------------------------------------------------------------------------------------
class FloorShift(A.AngleRef):
  """Slot scaling with an arithmetic (floor) shift instead of toward zero (the WP0 q10 trap)."""

  def stage_output(self, d, gain, taper_k, theta_a):
    cal = self.cal
    x = A.mul_shr(d, gain, 16)
    if (x > 0 and theta_a > 0) or (x < 0 and theta_a < 0):
      x = A.mul_shr(x, taper_k, 16)
    x = A.mul_shr(x, cal.s32("global_scale_q16"), 16)
    x = A.ssat(x, cal.s32("d_max"))
    s_req = A.ssat(-((x * self.st("ginv")) >> C.SLOT_SHIFT), C.S16_SYM)
    s = A.rate_limit(s_req, self.st("slot_consumed"), self.st("rl_slot"))
    self.set("sat_last", 1 if s != s_req else 0)
    return s


class NoRateLimit(A.AngleRef):
  def stage_output(self, d, gain, taper_k, theta_a):
    self.set("rl_slot", 1 << 20)
    return super().stage_output(d, gain, taper_k, theta_a)


class SignFlip(A.AngleRef):
  """Slot in op sign instead of the native (m) sign."""

  def stage_output(self, d, gain, taper_k, theta_a):
    return super().stage_output(-d, gain, taper_k, theta_a)


class AcceptBadChecksum(A.AngleRef):
  def frame_is_good(self):
    return bool(self.rd(C.P_RX, "u8") & C.P_RX_NEW) and self.rd(C.P_CTR, "u8") != self.st("last_ctr")


class IgnoreRxFlag(A.AngleRef):
  """Takes P fields every tick (stale fields on no-frame ticks)."""

  def frame_is_good(self):
    err = self.rd(C.P_ERR, "u8")
    return (err & 0xC0) == 0


class JumpVsLastReceived(A.AngleRef):
  """Jump check against the last received target instead of the last accepted one."""

  def stage_intake(self, v_raw):
    before = self.st("rej")
    super().stage_intake(v_raw)
    if self.st("rej") > before and self.frame_is_good_cached:
      p8, pa = self.rd(C.P_P8, "u16"), self.rd(C.P_PA, "u16")
      self.set("tgt_acc", self.target_a(p8, pa))

  def frame_is_good(self):
    self.frame_is_good_cached = super().frame_is_good()
    return self.frame_is_good_cached


class NoLawLatch(A.AngleRef):
  def stage_law(self, theta_a):
    self.set("hi_ctr", 0)
    return super().stage_law(theta_a)


class NoAuthorityRamp(A.AngleRef):
  def stage_authority(self):
    self.set("g_auth", C.Q16 - self.cal.s32("auth_step_q16"))
    super().stage_authority()


class WritesZeroInStock(A.AngleRef):
  def fw_tick(self):
    super().fw_tick()
    if self.st("mode_class") == 0:
      self.mem.wr(C.SLOT, "s16", 0)


class StateSurvivesMagic(A.AngleRef):
  def stage_magic(self):
    if self.st("magic") == C.STATE_MAGIC:
      return
    self.set("magic", C.STATE_MAGIC)
    self.set("cal_state", 1 if self.cal.ok() else 2)


class FadeAlways(A.AngleRef):
  """Advances the stock fade whenever in angle mode, also in STANDBY."""

  def gate_to_zero(self, theta_a, reason):
    super().gate_to_zero(theta_a, reason)
    if self.rd(C.FADE_STATE, "u8") == 1:
      self.mem.wr(C.FADE_INTEG, "s32", C.FADE_FULL_INTEG)
      self.mem.wr(C.FADE_GAIN, "s16", C.FADE_FULL_GAIN)


class StaleNever(A.AngleRef):
  def stage_intake(self, v_raw):
    self.set("since_good", 0)
    if "stale_cnt" in C.STATE_FIELDS:
      self.set("stale_cnt", 0)        # revision 2.4: staleness is wall-clock (stale_cnt), not since_good
    super().stage_intake(v_raw)


class NoProtocolCheck(A.AngleRef):
  """Accepts ANGLE_ENABLED / reserved bits / mode 3 as DRIVE."""

  def rd(self, addr, kind):
    v = super().rd(addr, kind)
    if addr == C.P_PC:
      return 0
    if addr == C.P_P8 and (v >> 8) == C.MARKER:
      v = (v & 0xF03) | (C.MODE_DRIVE << 6)
    return v


class ClampAtV(A.AngleRef):
  """Clamp row evaluated at the EPS speed itself (no -1 m/s, no margin): tighter than panda."""

  def stage_clamp(self, v_raw):
    a = C.panda_angle_limits(v_raw * 0.5 / 3.6 + 1.0)[0] - 1
    lim = min(a * C.A_PER_TGT, self.cal.s32("cap_a"))
    t = self.st("tgt_acc")
    c = A.ssat(t, lim)
    self.set("clamp_flag", 1 if c != t else 0)
    self._lim = lim
    self._rate = self.shaper_rate(v_raw)
    return c


class NoGapDisarm(A.AngleRef):
  """Omits the call-gap handling: no disarm on stock inhibit, no reset before a predicted gap."""

  def path_next_tick(self):
    return True

  def disarm(self):
    pass


# ---- revision 2 variants ----------------------------------------------------------------------------------------------
class FFSignWrong(A.AngleRef):
  """Feed-forward with the wrong sign."""

  def stage_ff(self, v_raw):
    return -super().stage_ff(v_raw)


class FFOutsideGain(A.AngleRef):
  """Feed-forward added after the gain (authority x law) instead of inside D; taper, scale, d_lim, rate limit kept."""

  def stage_ff(self, v_raw):
    self._ff = super().stage_ff(v_raw)
    return 0

  def stage_output(self, d, gain, taper_k, theta_a):
    cal = self.cal
    x = A.add(A.mul_shr(d, gain, 16), self._ff)
    if (x > 0 and theta_a > 0) or (x < 0 and theta_a < 0):
      x = A.mul_shr(x, taper_k, 16)
    x = A.ssat(A.mul_shr(x, cal.s32("global_scale_q16"), 16), self._dlim)
    s_req = A.ssat(-A.mul_shr(x, self.st("ginv"), C.SLOT_SHIFT), C.S16_SYM)
    s = A.rate_limit(s_req, self.st("slot_consumed"), self.st("rl_slot"))
    self.set("sat_last", 1 if s != s_req else 0)
    if s != s_req:
      self.set_flag(C.ID_RL_ACTIVE)
    return s


class IMaxTableIgnored(A.AngleRef):
  """i_max taken as the largest table entry (a scalar), not interpolated at the current speed."""

  def interp(self, name, v_raw):
    if name == "i_max_q16":
      return max(self.cal.s32(name, i) for i in range(C.N_SPD))
    return super().interp(name, v_raw)


class StockClipIgnored(A.AngleRef):
  """Saturates to d_max only (revision 1): integrator and rate-limit state work against d_max."""

  def d_limit(self):
    return self.cal.s32("d_max"), False


class ShaperHardStop(A.AngleRef):
  """Revision 1 shaper edge: v = 0 in one tick at the clamp. The rate saturation is the 2.2 one, min(rate_max,
  rate_row[v]) (stage_clamp's self._rate), so the class differs from the spec only in the edge (erratum E2)."""

  def stage_shaper(self, c_a):
    r, v = self.st("r_q8"), self.st("v_q8")
    e = A.sub(A.mul(c_a, C.Q8), r)
    acc = A.sub(A.mul_shr(self.cal.s32("shaper_k1"), e, 16), A.mul_shr(self.cal.s32("shaper_k2"), v, 16))
    v = A.ssat(A.add(v, A.ssat(acc, self.cal.s32("shaper_acc_max_q8"))), self._rate)
    r = A.add(r, v)
    lim8 = A.mul(self._lim, C.Q8)
    if r > lim8 or r < -lim8:
      r, v = A.ssat(r, lim8), 0
    self.set("r_q8", r)
    self.set("v_q8", v)


class ReleaseRoundDown(A.AngleRef):
  """Release step rounded down (revision 1): slower than calibrated at most G."""

  def g_ok(self):
    ok = super().g_ok()
    rel = self.cal.s32("rl_release_d")
    if ok and rel > 0:
      self.set("rl_rel_slot", max(1, A.mul_shr(rel, self.st("ginv"), C.SLOT_SHIFT)))
    return ok


class ArmedStuck(A.AngleRef):
  def armed_bit(self):
    return True


class GapFlagMissing(A.AngleRef):
  """Counters keep running across a restart: a resumed frame looks continuous."""

  def tx_restart(self):
    self.set("tx_c3", 0)


class NoGinvCheck(A.AngleRef):
  """Caches GINV, rl_slot and rl_rel_slot and trusts them until G changes (no consistency check)."""

  def g_ok(self):
    g = self.rd(C.G_ADDR, "s16")
    if not self.cal.s32("g_min") <= g <= self.cal.s32("g_max"):
      return False
    if g != self.st("g_cached"):
      return super().g_ok()
    return True


class ResetOnInvalidSAS(A.AngleRef):
  """Revision 1: an invalid SAS resets the mismatch count (a flickering valid flag masks a mismatch)."""

  def stage_feedback(self):
    th = super().stage_feedback()
    if self.rd(C.SAS_INVALID, "u8") == 1 and self.st("ref_latched"):
      self.set("mm_ctr", 0)
    return th


class MmRateIgnored(A.AngleRef):
  """Flat mismatch tolerance whatever mm_kw / mm_kt say."""

  def mm_tol(self):
    return self.cal.s32("mm_tol16")


class LatchNoStillGate(A.AngleRef):
  """Latch ticks counted while the wheel turns."""

  def rd(self, addr, kind):
    if addr == C.MOTOR_W and not self.st("ref_latched"):
      return 0
    return super().rd(addr, kind)


class NoClosingFrame(A.AngleRef):
  """Revision 2 telemetry: frames only on the divider, so a disarm or a predicted gap may send nothing and the last
  frame before a call gap still shows ARMED = 1 (opendbc_port REPORT_layout2 4.3)."""

  def stage_telemetry(self, force=False):
    return super().stage_telemetry(False)


class LiveReads(A.AngleRef):
  """Reads stock RAM live during the tick instead of the entry snapshot (firmware REPORT 7.1)."""

  def rd(self, addr, kind):
    return self.mem.rd(addr, kind)


class TxRefusalChangesState(A.AngleRef):
  """Reacts to a refused transmit: holds the counter back so the frame is 'resent' next time (the spec ignores the
  return value)."""

  def tx_send(self, refuse=()):
    w, sent, refused = super().tx_send(refuse)
    if refused:
      self.set("ctr_fast", (self.st("ctr_fast") - 1) % 16)
      self.set("ctr_slow", (self.st("ctr_slow") - 1) % 16)
    return w, sent, refused


class RateTableIgnored(A.AngleRef):
  """Revision 2.1 shaper rate: rate_max (250 deg/s) at every speed, the jerk-limited table ignored (F6)."""

  def shaper_rate(self, v_raw):
    return self.cal.s32("shaper_rate_max_q8")


class TaperFreezeNever(A.AngleRef):
  """The lock taper never freezes the integrator: it winds outward while the output pushes toward the lock."""

  def taper_freezes(self, taper_k, d_sat, theta_a):
    return False


class TaperFreezeEitherWay(A.AngleRef):
  """Revision 2.1 freeze: any taper below full freezes, so unwinding inside the zone has no integral action."""

  def taper_freezes(self, taper_k, d_sat, theta_a):
    return taper_k < C.Q16


class JumpBudgetNeverSpent(A.AngleRef):
  """The jump budget is never spent: every step up to 25 x jump_row passes on every tick."""

  def jump_allow(self, v_raw):
    return A.mul(self.cal.u16("jump_row", v_raw), self.cal.s32("stale_ticks"))


class JumpPerTickOnly(A.AngleRef):
  """Revision 2.1 gate: jump_row x ticks since the last accept, reset on every accept (F4 bursts fail)."""

  def jump_allow(self, v_raw):
    return A.mul(self.cal.u16("jump_row", v_raw), min(self.st("since_acc"), self.cal.s32("stale_ticks")))


class SpeedFlagIgnored(A.AngleRef):
  """Steers on a speed the stock writer marks untrusted (0xFFF8A168), e.g. the 100 km/h substitute."""

  def speed_untrusted(self):
    return False


# ---- revision 2.3 ------------------------------------------------------------------------------------------------------
class AuthCapIgnored(A.AngleRef):
  """P1 missing: D saturated to min(d_max, stock limit) only, the authority table never binds."""

  def auth_cap(self, v_raw):
    return 1 << 30


class AuthRoundsUp(A.AngleRef):
  """P1 interpolated like the gain tables (from the left knot, rounded toward zero): on a falling segment the cap is
  rounded UP past the straight line between the knots."""

  def auth_cap(self, v_raw):
    return self.interp("auth_d", v_raw)


class AuthAfterRateLimit(A.AngleRef):
  """P1 applied to the slot after the rate limiter: a falling cap steps the output down instead of ramping."""

  def auth_cap(self, v_raw):
    self._a_late = super().auth_cap(v_raw)
    return 1 << 30

  def stage_output(self, d, gain, taper_k, theta_a):
    s = super().stage_output(d, gain, taper_k, theta_a)
    b = A.mul_shr(self._a_late, self.st("ginv"), C.SLOT_SHIFT)
    return A.ssat(s, b)


class AuthOutsideAntiWindup(A.AngleRef):
  """P1 applied only at the pre-slot saturation, not to D: the integrator never sees the cap (no freeze)."""

  def steer(self, theta_a, v_raw):
    self._a_late = super().auth_cap(v_raw)
    super().steer(theta_a, v_raw)

  def auth_cap(self, v_raw):
    return 1 << 30

  def stage_output(self, d, gain, taper_k, theta_a):
    self._dlim = min(self._dlim, self._a_late)
    return super().stage_output(d, gain, taper_k, theta_a)


class AuthClipAsStock(A.AngleRef):
  """Telemetry: the authority cap reported as STOCK_CLIP (D_SAT cannot tell which limit binds, as in 2.2)."""

  def steer(self, theta_a, v_raw):
    super().steer(theta_a, v_raw)
    f = self.st("id_flags")
    if f & C.ID_AUTH_CLIP:
      self.set("id_flags", (f & ~C.ID_AUTH_CLIP) | C.ID_STOCK_CLIP)


class FFCapIgnored(A.AngleRef):
  """P2 missing: the feed-forward is never capped, FLAG_FF_CAP or not."""

  def ff_cap(self, v_raw):
    return None


class FFCapOnTotal(A.AngleRef):
  """P2 applied to the whole of D instead of the feed-forward alone."""

  def ff_cap(self, v_raw):
    self._f_late = super().ff_cap(v_raw)
    return None

  def stage_loop(self, theta_a, v_raw):
    self._f_late = None
    dlim = self._dlim
    self.stage_ff(v_raw)
    if self._f_late is not None:
      self._dlim = min(self._dlim, self._f_late)
    try:
      return super().stage_loop(theta_a, v_raw)
    finally:
      self._dlim = dlim


class ShaperClampInByte1(A.AngleRef):
  """Layout 4 telemetry with the 2.2 bit kept: SHAPER_CLAMP in 0x6B3 byte 1 bit 3 (where AUTH_CLIP now is), page MOTOR
  byte 6 left 0."""

  def frame_slow(self, ctr, page):
    b = bytearray(super().frame_slow(ctr, page))
    b[1] = (b[1] & ~C.ID_AUTH_CLIP) | (C.ID_AUTH_CLIP if self.st("id_flags") & C.ID_SHAPER_CLAMP else 0)
    if page == C.PAGE_MOTOR:
      b[6] = 0
    b[7] = A.tx_checksum(C.ADDR_FB_SLOW, bytes(b[:7]))
    return bytes(b)


class SingleZeroRestart(A.AngleRef):
  """Revision 2.1 restart: one counter-0 frame, so one lost frame can make a new run look continuous (F11)."""

  def tx_restart(self):
    super().tx_restart()
    self.set("tx_restart", 1)


# ---- revision 2.4 ------------------------------------------------------------------------------------------------------
class GapDetectorOff(A.AngleRef):
  """2.3: only predicted gaps (red-team finding 1)."""

  def stage_ticks(self):
    super().stage_ticks()
    return False


class _OneWitness(A.AngleRef):
  WITNESS = ""

  def stage_ticks(self):
    t0, c, crc = self.rd(C.TICK_T0, "u16"), self.rd(C.TICK_C50, "u16"), self.rd(C.CRC_PTR_B, "u32")
    ok_prev, p_t0, p_c, p_crc = self.st("tick_ok"), self.st("tick_t0"), self.st("tick_c50"), self.st("crc_b")
    steer, gain = self.st("steering"), self.rd(C.FADE_GAIN, "s16")
    super().stage_ticks()
    if not ok_prev:
      return False
    dt = (t0 - p_t0) & 0xFFFF
    want_c = C.TICK_C50_PERIOD - 1 if p_c == 0 else p_c - 1
    w = {"c50": c != want_c, "dt": not C.TICK_CNT <= dt <= C.CALL_DT_MAX,
         "crc": not (crc == p_crc + C.CRC_B_STEP or (crc == C.CRC_B_LO and p_crc >= C.CRC_B_HI - C.CRC_B_STEP)),
         "fade": steer == 1 and gain < C.FADE_FULL_GAIN and self.rd(C.FADE_STATE, "u8") != 3
         and not self.stock_inhibit()}
    return any(v for k, v in w.items() if k != self.WITNESS)


class CounterOff(_OneWitness):
  """Detector without the 200 ms counter witness."""
  WITNESS = "c50"


class TimerOff(_OneWitness):
  """Detector without the TCNT_1 period witness (calls 22-29 ms apart pass)."""
  WITNESS = "dt"


class CrcWitnessOff(_OneWitness):
  """Detector without the CRC pass counter (50-pass gaps with the time remainder in the window alias)."""
  WITNESS = "crc"


class FadeWitnessOff(_OneWitness):
  """Detector without the fade witness (gaps of 50k ticks while steering alias)."""
  WITNESS = "fade"


class GapKeepsArmed(A.AngleRef):
  """Detects the gap but only reports it: no gap_reset (no fresh STANDBY needed, no counter restart)."""

  def gap_reset(self):
    pass


class StaleInCalls(A.AngleRef):
  """2.3 staleness: counted in cave calls, not in time."""

  def stale_due(self):
    return self.st("since_good") >= self.cal.s32("stale_ticks")


class FadeForceNoRef(A.AngleRef):
  """2.3 fade force: the slot reference stays at the unfaded slot (red-team 5f, the step to the old output)."""

  def fade_entry(self, gain_in):
    pass


class FadeEntryZero(A.AngleRef):
  """Forcing the fade always restarts from 0, even from a part-decayed stock fade (a step toward 0)."""

  def fade_entry(self, gain_in):
    self.set("slot_consumed", 0)


class NoScrub(A.AngleRef):
  """Calibration checked at magic init only (red-team finding 4)."""

  def stage_scrub(self, *a):
    self._live_ok = True


class ScrubSumOnly(A.AngleRef):
  """Rolling sum without the per-call range check: a corrupt word acts for up to 17 calls."""

  def stage_scrub(self, *a):
    saved = self.cal.ranges_ok, self.cal.word_ok
    self.cal.ranges_ok = lambda: True
    self.cal.word_ok = lambda *w: True       # revision 2.5: the per-call checks are per word
    try:
      super().stage_scrub(*a)
    finally:
      self.cal.ranges_ok, self.cal.word_ok = saved


class NoBeforeUse25(A.AngleRef):
  """Revision 2.5: the before-use words not checked (only the rotation and the sum): an out-of-range word a call
  reads reaches the arithmetic for up to 16 calls."""

  def stage_scrub(self, v_raw=0, mode_prev=0):
    io, st, kt = C.IO_WORDS, C.STEER_WORDS, C.KNOT_TABLES
    C.IO_WORDS, C.STEER_WORDS, C.KNOT_TABLES = (), (), ()
    try:
      super().stage_scrub(v_raw, mode_prev)
    finally:
      C.IO_WORDS, C.STEER_WORDS, C.KNOT_TABLES = io, st, kt


class NoCalTotal25(A.AngleRef):
  """Revision 2.5: intake and feedback read the calibration whatever cal_state (2.4)."""

  def cal_live(self):
    return True


class NoRangeCheck(A.AngleRef):
  """No range check of the block at all (init or per call): only magic, version, length and sum."""

  def __init__(self, *a, **k):
    super().__init__(*a, **k)
    self.cal.ranges_ok = lambda: True
    self.cal.word_ok = lambda *w: True        # revision 2.5: the per-word checks (before use, rotation)


class NoStateCheck(A.AngleRef):
  """No state invariants (red-team finding 3)."""

  def state_ok(self):
    return True


class StateFaultNoReinit(A.AngleRef):
  """State fault zeroes the slot but keeps the block (no re-init, telemetry counter runs on)."""

  def state_fault(self, theta_a):
    super().state_fault(theta_a)
    self.set("magic", C.STATE_MAGIC)


class StateCheckOnlyAfterMode1(A.AngleRef):
  """Revision 2.5 gating (fixed in 2.5.1): the state check only when the previous mode_class was exactly 1, so a
  mode_class corrupted to 2..255 skips it and takes the angle path with the steering words unchecked."""

  def entry_live(self):
    return self.st("mode_class") == 1     # 2.5: state check and before-use steering words only after mode_class 1


class StateGateModeOnly(A.AngleRef):
  """The first 2.5.1 gate (D1 open): the state check and the before-use steering words only when mode_class was not 0,
  without the stock-mode flag invariant. A mode_class 1 -> 0 while armed, or armed 0 -> 1 in stock mode, then steers on
  words not checked on that call."""

  def entry_live(self):
    return self.st("mode_class") != 0     # state_ok is then never called with mode_class 0: its new term is vacuous


class NoRefBoundAtUse(A.AngleRef):
  """Revision 2.5 feedback (fixed in 2.5.1 D2): ref_m16 enters arithmetic without its bound on calls the state check
  does not cover (stock mode), so a corrupted reference overflows (WidthError)."""

  def stage_feedback(self):
    ref = self.st("ref_m16")
    if -A.REF_M16_BOUND <= ref <= A.REF_M16_BOUND or not self.st("ref_latched"):
      return super().stage_feedback()
    m_rel = self.rd(C.M_REL, "s16")
    theta16 = -A.sub(m_rel, ref)
    self.set("theta16", A.ssat(theta16, C.S16_SYM))
    return A.mul(theta16, C.A_PER_M16)


class RawFaultReason(A.AngleRef):
  """Revision 2.5 gate (fixed in 2.5.1 D3): the fault word is returned as the reason whatever its value, so a
  corrupted one is sent as its low bits (ValueError in the spec's frame encoder)."""

  def stage_gate(self, inhibit):
    if self.st("cal_state") == 1 and self.g_ok() and self.st("fault"):
      return self.st("fault")
    return super().stage_gate(inhibit)


def validate_no_bounds(cal):
  """2.3 validate_cal: no CAL_BOUNDS, no cap-slope rule (red-team finding 2)."""
  saved = C.REV24_BOUNDS
  C.REV24_BOUNDS = False
  try:
    C.validate_cal(cal)
  finally:
    C.REV24_BOUNDS = saved


def validate_no_cap_slope(cal):
  saved = C.cap_slope_excess, C.CROSS_RULES
  C.cap_slope_excess = lambda *a: 0
  C.CROSS_RULES = tuple(r for r in saved[1] if r != "cap_slope")   # revision 2.5.2: validate_cal runs the cave's too
  try:
    C.validate_cal(cal)
  finally:
    C.cap_slope_excess, C.CROSS_RULES = saved


def validate_no_mm_floor(cal):
  """Bounds without the lower ends on the mismatch monitor (mm_tol16 / latch_tol16 / mm_ticks switchable off)."""
  saved = dict(C.CAL_BOUNDS)
  for k, hi in (("mm_tol16", 1 << 15), ("latch_tol16", 1 << 15), ("mm_ticks", 255)):
    C.CAL_BOUNDS[k] = (0, hi, "")
  try:
    C.validate_cal(cal)
  finally:
    C.CAL_BOUNDS.clear()
    C.CAL_BOUNDS.update(saved)


def validate_no_release_bound(cal):
  saved = C.RELEASE_BOUND_TICKS
  C.RELEASE_BOUND_TICKS = 1 << 30
  try:
    C.validate_cal(cal)
  finally:
    C.RELEASE_BOUND_TICKS = saved


def validate_no_slope_fit(cal):
  """No minimum breakpoint gap and no s32 check of the law slopes (WP5 8.1 found serialise_cal failing after this)."""
  saved = C.LAW_MIN_GAP, C.law_slopes
  C.LAW_MIN_GAP, C.law_slopes = 1, (lambda c: {})
  try:
    C.validate_cal(cal)
  finally:
    C.LAW_MIN_GAP, C.law_slopes = saved


def validate_no_shaper_bound(cal):
  """Revision 2.1 validator: no bound on the shaper's acceleration, rate or rate row."""
  saved = C.ACC_CAP_Q8, C.RATE_CAP_Q8
  C.ACC_CAP_Q8 = C.RATE_CAP_Q8 = 1 << 30
  try:
    C.validate_cal(cal)
  finally:
    C.ACC_CAP_Q8, C.RATE_CAP_Q8 = saved


def validate_no_auth_bound(cal):
  """Revision 2.3: the validator without the A(v) / F(v) rules (A above d_max, F above A accepted)."""
  fixed = dict(cal)
  fixed["auth_d"] = [min(max(a, 1), cal["d_max"]) for a in cal["auth_d"]]
  fixed["ffcap_d"] = [min(max(f, 0), a) for f, a in zip(cal["ffcap_d"], fixed["auth_d"])]
  C.validate_cal(fixed)


def validate_no_table_check(cal):
  fixed = dict(cal)
  for k in C.TABLE_NAMES:
    if not isinstance(fixed[k], list) or len(fixed[k]) != C.N_SPD:
      fixed[k] = [0] * C.N_SPD
  C.validate_cal(fixed)


def placeholders_by_value(cal=None):
  cal = cal or C.cal_values()
  return [k for k, (v, tag) in C.CAL_DEFAULT.items() if tag == C.PLACEHOLDER and cal[k] == v]


def checksum_no_p13(ctr, req, b2, p7, p8, pa, pc, p13):
  return A.checksum_243(ctr, req, b2, p7, p8, pa, pc, 0)


def _no_cross(rule):
  """Revision 2.5.2 (N1): cal_ok without one cross-field rule (golden cross_<rule> catches it)."""
  rules = tuple(r for r in C.CROSS_RULES if r != rule)

  class V(A.AngleRef):
    def __init__(self, *a, **k):
      super().__init__(*a, **k)
      self.cal.CROSS_RULES = rules
  V.__name__ = V.__qualname__ = "NoCross_" + rule
  return V


NO_CROSS = [_no_cross(r) for r in C.CROSS_RULES]


class NoCrossCheck(A.AngleRef):
  """Revision 2.5 cal_ok (fixed in 2.5.2): ranges and sum only, no cross-field rule."""

  def __init__(self, *a, **k):
    super().__init__(*a, **k)
    self.cal.CROSS_RULES = ()


class _OldBoundsCal(A.Cal):
  KEEP = tuple(C.LOCK_BOUNDS_25)

  def ranges_ok(self):
    saved = {k: C.CAL_BOUNDS[k] for k in self.KEEP}
    C.CAL_BOUNDS.update({k: C.LOCK_BOUNDS_25[k] for k in self.KEEP})
    try:
      return super().ranges_ok()
    finally:
      C.CAL_BOUNDS.update(saved)


def _old_bounds(keep, name):
  """Revision 2.5.3: the cave's range check with the 2.5.2 bounds (640 deg) kept for `keep` (golden bounds_* catch it)."""
  class V(A.AngleRef):
    def __init__(self, *a, **k):
      super().__init__(*a, **k)
      self.cal.__class__ = type("Cal_" + name, (_OldBoundsCal,), {"KEEP": keep})
  V.__name__ = V.__qualname__ = name
  return V


OLD_BOUNDS = [_old_bounds(tuple(C.LOCK_BOUNDS_25), "OldLockBounds"), _old_bounds(("lock_a",), "OldLockBound_lock_a"),
              _old_bounds(("cap_a",), "OldLockBound_cap_a")]


VARIANTS = [FloorShift, NoRateLimit, SignFlip, AcceptBadChecksum, IgnoreRxFlag, JumpVsLastReceived, NoLawLatch,
            NoAuthorityRamp, WritesZeroInStock, StateSurvivesMagic, FadeAlways, StaleNever, NoProtocolCheck, ClampAtV, NoGapDisarm,
            FFSignWrong, FFOutsideGain, IMaxTableIgnored, StockClipIgnored, ShaperHardStop, ReleaseRoundDown, ArmedStuck,
            GapFlagMissing, NoGinvCheck, ResetOnInvalidSAS, MmRateIgnored, LatchNoStillGate,
            NoClosingFrame, LiveReads, TxRefusalChangesState,
            RateTableIgnored, TaperFreezeNever, TaperFreezeEitherWay, JumpBudgetNeverSpent, JumpPerTickOnly,
            SpeedFlagIgnored, SingleZeroRestart,
            AuthCapIgnored, AuthRoundsUp, AuthAfterRateLimit, AuthOutsideAntiWindup, AuthClipAsStock, FFCapIgnored,
            FFCapOnTotal, ShaperClampInByte1,
            GapDetectorOff, CounterOff, TimerOff, CrcWitnessOff, FadeWitnessOff, GapKeepsArmed, StaleInCalls, FadeForceNoRef,
            FadeEntryZero, NoScrub, ScrubSumOnly, NoRangeCheck, NoStateCheck, StateFaultNoReinit,
            StateCheckOnlyAfterMode1, StateGateModeOnly, NoRefBoundAtUse, RawFaultReason, NoCrossCheck] + NO_CROSS + OLD_BOUNDS
VALIDATOR_VARIANTS = [validate_no_release_bound, validate_no_slope_fit, validate_no_table_check,
                      validate_no_shaper_bound, validate_no_auth_bound,
                      validate_no_bounds, validate_no_cap_slope, validate_no_mm_floor]


# ---- detectors ---------------------------------------------------------------------------------------------------------
def golden_ticks():
  import scenarios as S
  out = []
  for fn in sorted(os.listdir(GOLD)):
    if fn.startswith("ticks_"):
      doc = json.load(open(os.path.join(GOLD, fn)))
      out.append((doc["scenario"], bytes.fromhex(doc["init_fill"]) if doc["init_fill"] else None,
                  doc["cal_overrides"], S.dec_inputs(doc["inputs"]), doc["expect"]))
  return out


def detect_golden(cls):
  import scenarios as S
  hits = []
  for name, fill, cal, inputs, expect in golden_ticks():
    ref = S.make_ref(cls, cal_overrides=cal, fill=fill)
    try:
      same = S.replay(ref, inputs) == expect
    except (A.WidthError, A.SpecError, ValueError) as e:   # revision 2.4: a variant that overflows or crashes is
      # caught too; revision 2.5.1: or that trips one of the spec's own assertions (SpecError)
      same = False
      name += f"(raised {type(e).__name__})"
    if not same:
      hits.append(f"golden:{name}")
  return hits


def detect_clamp_vs_panda(cls):
  """Property (vi) probe on the variant's clamp: steer at every speed with a target at panda's limit."""
  ref = cls()
  for r in range(0, C.SPEED_MAX_RAW + 1, 7):
    pa, _ = C.panda_angle_limits(C.eps_speed_to_panda_floor_ms(r))
    want = min(pa, C.CAP_DEG * 10) * C.A_PER_TGT
    ref.set("tgt_acc", want)
    if ref.stage_clamp(r) < want:
      return ["property:clamp_vs_panda"]
  return []


def detect_checksum_variant(fn):
  rows = json.load(open(os.path.join(GOLD, "frames_m1.json")))
  for r in rows:
    b = bytes.fromhex(r["hex"])
    f = A.parse_243(b)
    ok = fn(f["ctr"], f["req"], f["b2"], f["p7"], f["p8"], f["pa"], f["pc"], f["p13"]) == b[7]
    if ok != r["checksum_ok"]:
      return [f"frames_m1:{r['name']}"]
  return []


def detect_gaps(cls):
  """Gap property probe (tests/test_properties.check_gap_property) on 10 seeds."""
  import test_properties as TP
  from helpers import seeds
  for rng in seeds(10, base=0xF0):
    try:
      TP.check_gap_property(TP._gap_sequence(rng, 600), cls())
    except AssertionError:
      return ["property:call_gaps"]
  return []


def detect_unpred_gaps(cls):
  """Revision 2.4: the gap property on sequences with unpredicted gaps and overruns, 10 seeds."""
  import test_properties as TP
  from helpers import seeds
  for rng in seeds(10, base=0x24A0):
    try:
      TP.check_gap_property(TP._unpred_gap_sequence(rng, 600), cls())
    except AssertionError:
      return ["property:unpredicted_gaps"]
  return []


def detect_properties(cls):
  """Revision 2 property probe: (i)-(x) of tests/test_properties on 4 seeds for each calibration."""
  import test_properties as TP
  from helpers import random_sequence, seeds
  for name in ("ff_clip", "first_drive", "release", "instant"):
    for rng in seeds(4, base=0xA11):
      try:
        TP.run_seq(random_sequence(rng, 400), ref=cls(cal_blob=TP.CALS[name]), check=TP._all_ok)
      except AssertionError:
        return [f"property:{name}"]
  return []


def detect_cache(cls):
  """Corrupt GINV / rl_slot in RAM while steering: the next ticks must equal an uncorrupted run."""
  import scenarios as S
  from helpers import Rig
  for field, val in (("ginv", 12345), ("rl_slot", 30000)):
    runs = []
    for corrupt in (False, True):
      r = Rig(cls, cal=dict(S.HOT_CAL, rl_release_d=8), speed_raw=20)
      r.arm_and_drive(60, tgt=200)
      if corrupt:
        r.ref.set(field, val)
      runs.append([r.drive(200)["slot"] for _ in range(20)])
    if runs[0] != runs[1]:
      return [f"probe:cache_{field}"]
  return []


def detect_snapshot(cls):
  """An interrupt rewrites 0xFFF8406A (and the driver torque) after the entry snapshot: the tick must not see it."""
  from helpers import Rig

  class Irq(cls):
    def snapshot(self):
      s = super().snapshot()
      self.mem.wr(C.MOTOR_W, "s16", 4000)
      self.mem.wr(C.DRIVER_T, "s16", -3000)
      return s
  runs = []
  for k in (cls, Irq):
    r = Rig(k, cal=dict(__import__("scenarios").HOT_CAL), speed_raw=20)
    r.arm_and_drive(10, tgt=200)
    runs.append([(o["slot"], o["tx_fast"]) for o in (r.drive(200) for _ in range(30))])
  return [] if runs[0] == runs[1] else ["probe:input_snapshot"]


def detect_mm_hold(cls):
  import test_rev2 as T2
  return [] if T2.check_mm_hold(cls) else ["property:mm_hold_on_invalid_sas"]


def detect_near_lock(cls):
  """Revision 2.2 probe: the properties (incl. the taper freeze) on 4 closed-loop runs in the taper zone."""
  import scenarios as S
  import test_properties as TP
  import test_rev22 as T22
  cal = C.serialise_cal(C.cal_values(S.TAPER_CAL))
  for seed in range(4):
    try:
      TP.run_seq(T22.near_lock_closed(seed, cal), ref=cls(cal_blob=cal), check=TP._all_ok)
    except AssertionError:
      return ["property:near_lock"]
  return []


def detect(cls):
  return (detect_golden(cls) + detect_clamp_vs_panda(cls) + detect_gaps(cls) + detect_unpred_gaps(cls)
          + detect_properties(cls) + detect_cache(cls)
          + detect_mm_hold(cls) + detect_snapshot(cls) + detect_near_lock(cls))


def detect_validator(fn):
  import test_rev2 as T2
  return [f"cal_rules:{k}" for k in T2.check_validator(fn)]


def detect_placeholders(fn):
  """Placeholders must be by tag: a chosen value equal to the default is not one, an untagged new value is."""
  chosen = C.cal_values(tags={"law_up_q16": "[WP5]"})
  moved = C.cal_values({"law_up_q16": 300})
  return [] if ("law_up_q16" not in fn(chosen) and "law_up_q16" in fn(moved)) else ["cal_rules:placeholder_tags"]


def main():
  bad = 0
  print("spec itself:", (detect(A.AngleRef) + detect_validator(C.validate_cal) + detect_placeholders(C.placeholders))
        or "clean")
  for cls in VARIANTS:
    hits = detect(cls)
    bad += not hits
    print(f"{cls.__name__:22s} {'CAUGHT' if hits else 'MISSED'} {hits[:3]}")
  hits = detect_checksum_variant(checksum_no_p13)
  bad += not hits
  print(f"{'checksum_no_p13':22s} {'CAUGHT' if hits else 'MISSED'} {hits[:3]}")
  for fn in VALIDATOR_VARIANTS:
    hits = detect_validator(fn)
    bad += not hits
    print(f"{fn.__name__:26s} {'CAUGHT' if hits else 'MISSED'} {hits[:3]}")
  hits = detect_placeholders(placeholders_by_value)
  bad += not hits
  print(f"{'placeholders_by_value':26s} {'CAUGHT' if hits else 'MISSED'} {hits[:3]}")
  return bad


if __name__ == "__main__":
  sys.exit(1 if main() else 0)
