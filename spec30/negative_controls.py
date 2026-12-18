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
  """Reacts to every refused transmit (either handle, any reason): holds both counters back mod 16 after the step,
  page untouched, 0x6B3 still handed over (the 2.1 control; revision 2.5.4 hands back only a busy 0x6B2)."""

  def tx_hand_back(self):
    return False

  def tx_send(self, refuse=()):
    w, sent, refused = super().tx_send(refuse)
    if refused:
      self.set("ctr_fast", (self.st("ctr_fast") - 1) % 16)
      self.set("ctr_slow", (self.st("ctr_slow") - 1) % 16)
    return w, sent, refused


# ---- revision 2.5.4: the busy-0x6B2 hand-back (tx_hand_back), each control one deviation from the rule -----------------
def _tx_fast_ctr(ref):
  return ref.mem.rd_bytes(C.STATE_BASE + C.STATE_FIELDS["tx_fast"][0], 8)[6] & 0xF


def _step_back(ref, c, n=1):
  for _ in range(n):
    c = 15 if c == 1 else c - 1
  ref.set("ctr_fast", c & 0xFF)
  ref.set("ctr_slow", c & 0xFF)
  ref.set("page_ix", (ref.st("page_ix") - n) % len(C.PAGE_SEQ))


class TxNoHandBack(A.AngleRef):
  """The 2.1 to 2.5.3 rule: no refusal changes cave state (the counter of a busy 0x6B2 is consumed)."""

  def tx_hand_back(self):
    return False


class TxHandBackNotOurs(A.AngleRef):
  """Hands back on any refused 0x6B2 with a counter other than 0, whatever the pending halfword says (offline, group
  off, mailbox already free)."""

  def tx_hand_back(self):
    c = _tx_fast_ctr(self)
    if c == C.CTR_RESTART:
      return False
    _step_back(self, c)
    return True


class TxHandBackOnRestart(A.AngleRef):
  """Hands back a refused counter-0 frame too (predecessor taken as c - 1 in 8 bits, page stepped back)."""

  def tx_hand_back(self):
    c = _tx_fast_ctr(self)
    if c != C.CTR_RESTART:
      return super().tx_hand_back()
    if self.mem.rd(C.TX_PEND[C.TX_HANDLE_FAST], "u16") != C.TX_HANDLE_FAST:
      return False
    self.set("ctr_fast", 0xFF)
    self.set("ctr_slow", 0xFF)
    self.set("page_ix", (self.st("page_ix") - 1) % len(C.PAGE_SEQ))
    return True


class TxHandBackTwice(A.AngleRef):
  """Hands the counter and the page back two steps instead of one."""

  def tx_hand_back(self):
    c = _tx_fast_ctr(self)
    if c == C.CTR_RESTART or self.mem.rd(C.TX_PEND[C.TX_HANDLE_FAST], "u16") != C.TX_HANDLE_FAST:
      return False
    _step_back(self, c, 2)
    return True


class TxHandBackCounterOnly(A.AngleRef):
  """Hands the counters back but not the page."""

  def tx_hand_back(self):
    ix = self.st("page_ix")
    ok = super().tx_hand_back()
    self.set("page_ix", ix)
    return ok


class TxHandBackPageOnly(A.AngleRef):
  """Hands the page back but not the counters."""

  def tx_hand_back(self):
    cf, cs = self.st("ctr_fast"), self.st("ctr_slow")
    ok = super().tx_hand_back()
    self.set("ctr_fast", cf)
    self.set("ctr_slow", cs)
    return ok


class TxHandBackFastOnly(A.AngleRef):
  """Hands ctr_fast back but leaves ctr_slow advanced (the pair's counters drift apart)."""

  def tx_hand_back(self):
    cs = self.st("ctr_slow")
    ok = super().tx_hand_back()
    self.set("ctr_slow", cs)
    return ok


class TxHandBackOnSent(A.AngleRef):
  """Also hands the counter back when the 0x6B2 was accepted (tests the pending halfword, not the return value)."""

  def tx_send(self, refuse=()):
    w, sent, refused = super().tx_send(refuse)
    c = _tx_fast_ctr(self)
    if C.TX_HANDLE_FAST in sent and c != C.CTR_RESTART:
      _step_back(self, c)
    return w, sent, refused


class TxHandBackSends6B3(A.AngleRef):
  """Hands back but still hands this tick's 0x6B3 to can_transmit."""

  def tx_send(self, refuse=()):
    m = self.mem
    m.writes = []
    m.recording = True
    sent, refused = [], []
    pend = self.st("tx_pending")
    for bit, h, field in ((1, C.TX_HANDLE_FAST, "tx_fast"), (2, C.TX_HANDLE_SLOW, "tx_slow")):
      if pend & bit:
        m.wr_bytes(C.TX_BUF[h], m.rd_bytes(C.STATE_BASE + C.STATE_FIELDS[field][0], 8))
        if h in refuse:
          refused.append(h)
          if h == C.TX_HANDLE_FAST:
            self.tx_hand_back()
        else:
          m.wr(C.TX_PEND[h], "u16", h)
          sent.append(h)
    m.recording = False
    return [(a, n) for a, n in m.writes if not C.STATE_BASE <= a < C.STATE_BASE + C.STATE_SIZE], sent, refused


class TxHandBackOnSlow(A.AngleRef):
  """Also hands back when only the 0x6B3 is refused while its own previous frame is pending."""

  def tx_send(self, refuse=()):
    w, sent, refused = super().tx_send(refuse)
    c = _tx_fast_ctr(self)
    if (C.TX_HANDLE_SLOW in refused and c != C.CTR_RESTART
            and self.mem.rd(C.TX_PEND[C.TX_HANDLE_SLOW], "u16") == C.TX_HANDLE_SLOW):
      _step_back(self, c)
    return w, sent, refused


class TxHandBackStepsDivider(A.AngleRef):
  """Hands back and also restarts the divider, so the reused counter goes out on the next tick."""

  def tx_hand_back(self):
    if not super().tx_hand_back():
      return False
    self.set("tx_c3", 0)
    return True


TX_HAND_BACK = [TxNoHandBack, TxHandBackNotOurs, TxHandBackOnRestart, TxHandBackTwice, TxHandBackCounterOnly,
                TxHandBackPageOnly, TxHandBackFastOnly, TxHandBackOnSent, TxHandBackSends6B3, TxHandBackOnSlow,
                TxHandBackStepsDivider]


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

  def ff_clamp(self, ff, v_raw):
    """revision 2.6.3: the feed-forward clamp keeps the real A(v) (the firmware mutant edits auth_limit only)"""
    return A.ssat(ff, A.AngleRef.auth_cap(self, v_raw))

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

  def ff_clamp(self, ff, v_raw):
    """revision 2.6.3: the feed-forward clamp keeps the real A(v) (the firmware mutant edits auth_limit only)"""
    return A.ssat(ff, A.AngleRef.auth_cap(self, v_raw))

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


# ---- revision 2.6.0 (R8, trial in control/r8_trial): the R8 loop law -----------------------------------------------------------
def _loop26(self, theta_a, v_raw, freeze=None, esat=True, clamp=True, esat_val=None):
  """The 2.6 stage_loop with one piece swapped (freeze(d, dlim, e, d_sat) -> sat term; esat_val: the integrator error
  limit instead of E_INT_SAT). Revision 2.6.2: w_op from self.stage_wop() (the FIR controls swap that method)."""
  cal = self.cal
  r, v = self.st("r_q8"), self.st("v_q8")
  e = A.ssat(A.sub(A.rtz(r, 8), theta_a), cal.s32("e_sat_a"))
  w_op = self.stage_wop()
  w_ff = A.mul_shr(A.mul_shr(v, cal.s32("rate_a2w_q8"), 16), self.interp("kff_q16", v_raw), 16)
  i_term = A.rtz(self.st("i_q16"), 16)
  w_ref = A.ssat(A.add(A.mul_shr(self.interp("kpo_q16", v_raw), e, 16), w_ff), cal.s32("w_ref_max"))
  ew = A.ssat(A.sub(w_ref, w_op), cal.s32("ew_sat"))
  d = A.add(A.mul_shr(self.interp("kpi_q16", v_raw), ew, 16), i_term)
  d = A.add(d, self.stage_ff(v_raw))
  self.set("d_pre", d)
  dlim = self._dlim
  d_sat = A.ssat(d, dlim)
  if d_sat != d:
    self.set_flag(C.ID_D_SAT)
    if self._stock_binds:
      self.set_flag(C.ID_STOCK_CLIP)
    if self._auth_binds:
      self.set_flag(C.ID_AUTH_CLIP)
  taper_k = self.taper(theta_a)
  t_abs = A.iabs(self.rd(C.DRIVER_T, "s16"), C.S16_SYM)
  sat = freeze(self, d, dlim, e, d_sat) if freeze else ((d > dlim and e > 0) or (d < -dlim and e < 0))
  frozen = (t_abs > cal.s32("t_freeze") or self.st("g_auth") < C.Q16 or A.iabs(v) > cal.s32("v_freeze_q8")
            or sat or self.taper_freezes(taper_k, d_sat, theta_a) or self.st("law_latched"))
  i = self.st("i_q16")
  if not frozen:
    ee = A.ssat(e, C.E_INT_SAT if esat_val is None else esat_val) if esat else e
    i = A.add(i, A.ssat(A.mul_shr(self.interp("ki_q16", v_raw), ee, 0), cal.s32("i_step_max_q16")))
  lim = min(self.interp("i_max_q16", v_raw), A.mul(dlim, C.Q16)) if clamp else self.interp("i_max_q16", v_raw)
  self.set("i_q16", A.ssat(i, lim))
  return d_sat, taper_k


def _r8(name, doc, **kw):
  return type(name, (A.AngleRef,), {"__doc__": doc, "stage_loop": lambda self, t, v: _loop26(self, t, v, **kw)})


R8_VARIANTS = [
  _r8("NoDlimClamp", "2.6: |I| bounded by i_max(v) only (no dlim term)", clamp=False),
  _r8("SatOutInverted", "2.6: directional freeze with the error signs swapped (freezes unwinding, winds outward)",
      freeze=lambda self, d, dl, e, ds: (d > dl and e < 0) or (d < -dl and e > 0)),
  _r8("NoEIntSat", "2.6: integrator sees the raw error (no E_INT_SAT)", esat=False),
  _r8("SatLastInFreeze", "2.6 with the 2.5.4 freeze kept (d_sat != d or sat_last)",
      freeze=lambda self, d, dl, e, ds: ds != d or bool(self.st("sat_last"))),
  # revision 2.6.0 merge: the controls the firmware mutants neg_sat_nondirectional and neg_eint_sat_wrong mirror
  _r8("SatNonDirectional", "2.6 with a non-directional freeze: any saturation freezes I (d_sat != d)",
      freeze=lambda self, d, dl, e, ds: ds != d),
  _r8("EIntSatWrong", "2.6 with the integrator error limit at 2 deg (2 x E_INT_SAT) instead of 1 deg",
      esat_val=2 * C.E_INT_SAT),
]


# ---- revision 2.6.2 (control/wopf_2026-12-08): the w_op FIR on the raw MOTOR_W history. Each mirrors a firmware mutant
# (firmware/neg/apply.py --rev262). The 2.6.0 IIR controls (WopShift1, WopShift3, WopFloor, NoWopReset, NoWopStateCheck)
# have no counterpart: the shift, the wop_f reset and the wop_f range term are gone.
H11 = C.STATE_BASE + 0x08C + 2 * C.WOP_NH     # the word after wop_h10 (0x0A2, zeroed at init, outside STATE_USED)


def _fir_wop(self, weights=C.WOP_FIR_W, rnd="half_away", lpf=None, h11=False):
  """AngleRef.stage_wop with one piece swapped: weights (len 12, or 13 with h11: the 13th tap reads the word at 0x0A2,
  which shifts with the history but is never primed), the rounding of S / 64 ("half_away" = the spec; "floor" =
  (S + 32) >> 6, half up, biased on negative S; "rtz" = truncated toward zero with no half), lpf True / False = the
  filter on / off whatever flags bit 0 says."""
  m = self.rd(C.MOTOR_W, "s16")
  hist = [self.st(f"wop_h{k}") for k in range(C.WOP_NH)] + ([self.mem.rd(H11, "s16")] if h11 else [])
  w_op = -m
  if (self.flags() & C.FLAG_WOP_LPF) if lpf is None else lpf:
    s = A.mul(weights[0], m)
    for k in range(len(weights) - 1):
      s = A.add(s, A.mul(weights[k + 1], hist[k]))
    h = 1 << (C.WOP_FIR_SHIFT - 1)
    if rnd == "half_away":
      w_op = -A.rtz(A.add(s, h if s >= 0 else -h), C.WOP_FIR_SHIFT)
    elif rnd == "floor":
      w_op = -(A.add(s, h) >> C.WOP_FIR_SHIFT)
    else:
      w_op = -A.rtz(s, C.WOP_FIR_SHIFT)
  if h11:
    self.mem.wr(H11, "s16", hist[C.WOP_NH - 1])
  for k in range(C.WOP_NH - 1, 0, -1):
    self.set(f"wop_h{k}", self.st(f"wop_h{k - 1}"))
  self.set("wop_h0", m)
  self._wop = w_op
  return w_op


def _wop(name, doc, **kw):
  return type(name, (A.AngleRef,), {"__doc__": doc, "stage_wop": lambda self: _fir_wop(self, **kw)})


WOP_W_SWAPPED = C.WOP_FIR_W[:6] + (C.WOP_FIR_W[7], C.WOP_FIR_W[6]) + C.WOP_FIR_W[8:]   # 3 and 2 swapped; sum 64
WOP_W_13 = (16, 12, 9, 7, 5, 4, 3, 2, 2, 1, 1, 1, 1)                                   # texp13 (study 4.5); sum 64
assert sum(WOP_W_SWAPPED) == sum(WOP_W_13) == 64 and WOP_W_SWAPPED != C.WOP_FIR_W


class WopHistStale(A.AngleRef):
  """2.6.2: reset_loop leaves the history as it was (no prime): the next engage filters stale reads."""

  def wop_reset(self):
    pass


class WopZeroPrime(A.AngleRef):
  """2.6.2: reset_loop zeroes the history instead of priming it (the 2.6.0 wop_f = 0 behaviour on the FIR)."""

  def wop_reset(self):
    for k in range(C.WOP_NH):
      self.set(f"wop_h{k}", 0)


R8_VARIANTS += [
  _wop("WopWrongWeight", "2.6.2: taps 6 and 7 swapped (3, 2 -> 2, 3); the sum stays 64", weights=WOP_W_SWAPPED),
  _wop("WopRoundFloor", "2.6.2: (S + 32) >> 6, round half up: biased on negative S, breaks the odd symmetry",
       rnd="floor"),
  _wop("WopRoundTrunc", "2.6.2: S / 64 rounded toward zero without the half (symmetric, but not the spec)", rnd="rtz"),
  _wop("Wop13Tap", "2.6.2: a 13th tap (texp13 weights; the extra word at 0x0A2 shifts with the history, never primed)",
       weights=WOP_W_13, h11=True),
  _wop("WopFlagIgnoredOn", "2.6.2 with the w_op filter on whatever flags bit 0 says", lpf=True),
  _wop("WopFlagIgnoredOff", "2.6.2 with the w_op filter off whatever flags bit 0 says", lpf=False),
  WopHistStale, WopZeroPrime,
]


# ---- revision 2.6.2: the kv term of the ffcap_le_auth cross rule. Each mirrors a firmware mutant of cross_ok (the
# rule missing altogether is NoCross_ffcap_le_auth above). The cave checks it in cal_ok at magic init.
class _FfcapKvCal(A.Cal):
  """Cal whose cross_ok sees one word changed for the ffcap_le_auth rule only (VIEW: name -> f(value, i))."""
  VIEW = {}

  def cross_ok(self):
    if not C.CROSS_ON:
      return True
    get0 = self.get

    def get(name, i=0):
      v = get0(name, i)
      return self.VIEW[name](v, i) if name in self.VIEW else v
    rest = tuple(r for r in (self.CROSS_RULES if self.CROSS_RULES is not None else C.CROSS_RULES) if r != "ffcap_le_auth")
    return C.cross_field_fail(get0, rest) is None and C.cross_field_fail(get, ("ffcap_le_auth",)) is None


def _ffcap_kv(name, doc, view):
  class V(A.AngleRef):
    def __init__(self, *a, **k):
      super().__init__(*a, **k)
      self.cal.__class__ = type("Cal_" + name, (_FfcapKvCal,), {"VIEW": view})
  V.__name__ = V.__qualname__ = name
  V.__doc__ = doc
  return V


CROSS_FFCAP_KV = [
  _ffcap_kv("CrossFfcapKvOffByOne", "2.6.2: ffcap_le_auth with auth_d + 1 (a block over A(v) by one unit accepted)",
            {"auth_d": lambda v, i: v + 1}),
  _ffcap_kv("CrossFfcapIgnoresKv", "2.6.2: ffcap_le_auth without the kv term (the 2.6.1 rule, ffcap_d <= auth_d)",
            {"kv_sat": lambda v, i: 0}),
  _ffcap_kv("CrossFfcapKvUngated", "2.6.2: ffcap_le_auth adds kv_sat at every knot, also where kv_q16 is 0",
            {"kv_q16": lambda v, i: max(v, 1)}),
]
R8_VARIANTS += CROSS_FFCAP_KV


class PdBranchKept(A.AngleRef):
  """2.6 code that still runs the 2.5.4 PD branch on flags bit 0 (the bit FLAG_WOP_LPF now uses)."""

  def stage_loop(self, theta_a, v_raw):
    import rev254compat as R
    return R.stage_loop_254(self, theta_a, v_raw)


R8_VARIANTS += [PdBranchKept]


# ---- revision 2.6.1: the kv target-rate feed-forward. Each mirrors a firmware mutant (firmware/neg/apply.py) --------
def _kv_interp_shifted(self, v_raw):
  """interp of kv_q16 one knot to the right: knot i reads kv[i + 1], the last reads the next word (kv_sat), as
  interp(CAL_kv_q16 + 4, v) does in C."""
  ax = [self.cal.s32("spd_axis", i) for i in range(C.N_SPD)]
  w = [self.cal.s32("kv_q16", i) for i in range(1, C.N_SPD)] + [self.cal.s32("kv_sat")]
  for i in range(C.N_SPD - 1):
    if v_raw < ax[i + 1]:
      frac = A.sat(A.mul(A.sub(v_raw, ax[i]), self.cal.s32("spd_recip_q16", i)), 0, C.Q16)
      return A.add(w[i], A.mul_shr(A.sub(w[i + 1], w[i]), frac, 16))
  return w[C.N_SPD - 1]


def _kv(name, doc, fn):
  return type(name, (A.AngleRef,), {"__doc__": doc, "kv_term": fn})


KV_VARIANTS = [
  _kv("KvDropped", "2.6.1: the kv term never added", lambda self, v: 0),
  _kv("KvNoSat", "2.6.1: the kv term not saturated to kv_sat",
      lambda self, v: A.mul_shr(self.interp("kv_q16", v), self.st("v_q8"), 16)),
  _kv("KvWrongSign", "2.6.1: the kv term subtracted",
      lambda self, v: -A.ssat(A.mul_shr(self.interp("kv_q16", v), self.st("v_q8"), 16), self.cal.s32("kv_sat"))),
  _kv("KvWrongRow", "2.6.1: the kv term read from ffcap_d (the table before kv_q16)",
      lambda self, v: A.ssat(A.mul_shr(self.interp("ffcap_d", v), self.st("v_q8"), 16), self.cal.s32("kv_sat"))),
  _kv("KvKnotOffByOne", "2.6.1: the kv table read one knot to the right",
      lambda self, v: A.ssat(A.mul_shr(_kv_interp_shifted(self, v), self.st("v_q8"), 16), self.cal.s32("kv_sat"))),
  _kv("KvFloor", "2.6.1: kv x v shifted with a floor (arithmetic shift) instead of rounding toward zero",
      lambda self, v: A.ssat(A.mul(self.interp("kv_q16", v), self.st("v_q8")) >> 16, self.cal.s32("kv_sat"))),
]


class KvInsideCap(A.AngleRef):
  """2.6.1: the kv term added before the FF cap (counted against F(v)) instead of after it."""

  def stage_ff(self, v_raw):
    cal = self.cal
    r_a = A.rtz(self.st("r_q8"), 8)
    ff_s = A.mul_shr(self.interp("ks_q16", v_raw), r_a, 16)
    frac = A.ssat(A.mul_shr(self.st("v_q8"), cal.s32("ff_knee_recip_q24"), 8), C.Q16)
    ff_f = A.mul_shr(self.interp("kf_d", v_raw), frac, 16)
    self._kv = self.kv_term(v_raw)
    ff = A.add(A.add(ff_s, ff_f), self._kv)
    cap = self.ff_cap(v_raw)
    self._ff = ff if cap is None else A.ssat(ff, cap)
    return self.ff_clamp(self._ff, v_raw)       # revision 2.6.3: the clamp to A(v) stays last (as in the firmware mutant)


class NoVReset(A.AngleRef):
  """2.6.1 control: reset_loop leaves the shaper rate v_q8 (the kv term then starts from a stale rate on engage)."""

  def reset_loop(self, theta_a):
    v = self.st("v_q8")
    super().reset_loop(theta_a)
    self.set("v_q8", v)


class NoVZeroOnLatch(A.AngleRef):
  """2.6.1 control: the law latch pins r to the wheel but leaves the shaper rate v_q8."""

  def stage_law(self, theta_a):
    v = self.st("v_q8")
    g = super().stage_law(theta_a)
    if self.st("law_latched"):
      self.set("v_q8", v)
    return g


KV_VARIANTS += [KvInsideCap, NoVReset, NoVZeroOnLatch]
globals().update({c.__name__: c for c in KV_VARIANTS})     # module attributes, for ticks.py --ref NAME


# ---- revision 2.6.3: the feed-forward clamp to A(v). Each mirrors a firmware mutant (firmware/neg/apply.py, --rev263).
def _w263(name, doc, **meth):
  return type(name, (A.AngleRef,), dict(meth, __doc__=doc))


W263_VARIANTS = [
  _w263("FfClampMissing", "2.6.3 B: the feed-forward not clamped to A(v) (the 2.6.2 return)",
        ff_clamp=lambda self, ff, v: ff),
  _w263("FfClampUsesFfcap", "2.6.3 B: the feed-forward clamped to F(v) = interp_floor(ffcap_d), flag or not, not A(v)",
        ff_clamp=lambda self, ff, v: A.ssat(ff, self.interp_floor("ffcap_d", v))),
  _w263("FfClampOneSided", "2.6.3 B: sign asymmetry, the clamp bounds the feed-forward from above only (imin(ff, A))",
        ff_clamp=lambda self, ff, v: min(ff, self.auth_cap(v))),
]


class FfClampBeforeKv(A.AngleRef):
  """2.6.3 B: the clamp to A(v) applied to the capped part before the kv term is added (kv not bounded by it)."""

  def stage_ff(self, v_raw):
    cal = self.cal
    r_a = A.rtz(self.st("r_q8"), 8)
    ff_s = A.mul_shr(self.interp("ks_q16", v_raw), r_a, 16)
    frac = A.ssat(A.mul_shr(self.st("v_q8"), cal.s32("ff_knee_recip_q24"), 8), C.Q16)
    ff_f = A.mul_shr(self.interp("kf_d", v_raw), frac, 16)
    ff = A.add(ff_s, ff_f)
    cap = self.ff_cap(v_raw)
    self._ff = ff if cap is None else A.ssat(ff, cap)
    self._kv = self.kv_term(v_raw)
    self._ffk = A.add(self._ff, self._kv)
    return A.add(A.ssat(self._ff, self.auth_cap(v_raw)), self._kv)


W263_VARIANTS += [FfClampBeforeKv]
globals().update({c.__name__: c for c in W263_VARIANTS})   # module attributes, for ticks.py --ref NAME


# ---- revision 2.6.4 phase 1 (ERRATA P1-P3) -------------------------------------------------------------------------
class RlLimiter16(A.AngleRef):
  """2.6.4 P2 (caught by the slew monitor alone): the law's rate limit computed from 16 output units per tick, as a
  block with rl_d 16 would give without the range check and the code cap."""

  def g_ok(self):
    ok = super().g_ok()
    if ok:
      self.set("rl_slot", max(1, A.mul_shr(16, self.st("ginv"), C.SLOT_SHIFT)))
    return ok


class RlLimiterSkipped(A.AngleRef):
  """2.6.4 P2 (caught by the slew monitor alone): stage_output hands over the requested slot without the rate limit."""

  def stage_output(self, d, gain, taper_k, theta_a):
    s = super().stage_output(d, gain, taper_k, theta_a)
    return A.ssat(-A.mul_shr(self._x, self.st("ginv"), C.SLOT_SHIFT), C.S16_SYM)


def _mon_ok(self, s, g, lim=C.MON_LIM, ref=None, cross=False, pair=True, grange=True):
  """slew_ok with one rule changed (the monitor's negative controls)."""
  if s == 0:
    return True
  p = self.st("mon_slot") if ref is None else self.st(ref)
  if pair and (p & 0xFFFF) ^ self.st("mon_cmp") != 0xFFFF:
    return False
  if (0 < s <= p or p <= s < 0) or (cross and abs(s) <= abs(p)):
    return True
  if grange and not C.MON_G_MIN <= g <= C.MON_G_MAX:
    return False
  return A.mul(min(A.iabs(A.sub(s, p)), A.iabs(s)), g) <= lim


W264_VARIANTS = [
  _w263("SlewMonOff", "2.6.4 P2: the slew monitor allows every value", slew_ok=lambda self, s, g: True),
  _w263("SlewMonCeiling16", "2.6.4 P2: the monitor's ceiling at 16 output units per tick, not RL_D_MAX",
        slew_ok=lambda self, s, g: _mon_ok(self, s, g, lim=16 << 10)),
  _w263("SlewMonCeiling6", "2.6.4 P2: the monitor's ceiling one unit above RL_D_MAX",
        slew_ok=lambda self, s, g: _mon_ok(self, s, g, lim=(C.RL_D_MAX + 1) << 10)),
  _w263("SlewMonUsesLawRef", "2.6.4 P2: the monitor compares with the law's slot_consumed, not its own word",
        slew_ok=lambda self, s, g: _mon_ok(self, s, g, ref="slot_consumed", pair=False)),
  _w263("SlewMonCrossesZero", "2.6.4 P2: the toward-0 exception also allows a sign change (|s| <= |p|)",
        slew_ok=lambda self, s, g: _mon_ok(self, s, g, cross=True)),
  _w263("SlewMonNoPairCheck", "2.6.4 P2: mon_slot used without its complement check",
        slew_ok=lambda self, s, g: _mon_ok(self, s, g, pair=False)),
  _w263("SlewMonNoGRange", "2.6.4 P2: G used without the monitor's own 64..4096 range check",
        slew_ok=lambda self, s, g: _mon_ok(self, s, g, grange=False)),
  _w263("SlewMonNoTrack", "2.6.4 P2: a stock-mode call does not move mon_slot to stock's own slot",
        mon_follow_stock=lambda self, v: None),
  _w263("SlewTripNoLatch", "2.6.4 P2: a refused value is replaced, but no fault is latched (reason only)",
        slew_trip=lambda self: (self.set("reason", C.R_SLEW), 0)[1]),
  _w263("SlewTripWrites", "2.6.4 P2: the refused value itself is written after latching the fault",
        write_slot=lambda self, s, g=0: (A.AngleRef.write_slot(self, s, g) if self.slew_ok(s, g)
                                         else _write_unchecked(self, s))),
  RlLimiter16, RlLimiterSkipped,
  _w263("RlCapRemoved", "2.6.4 P1: g_ok uses rl_d and rl_release_d without the code caps (shown on a block whose range "
        "check is bypassed: tests/test_rev264.py; on a valid block this is equivalent)",
        g_ok=lambda self: _g_ok_uncapped(self)),
]


def _write_unchecked(self, s):
  """SlewTripWrites: latch as the monitor does, then write the refused value anyway."""
  self.slew_trip()
  self.mem.wr(C.SLOT, "s16", A.ssat(s, C.S16_SYM))
  self.set("slot_consumed", s)
  self.set("slot_last", s)
  self.set("mon_slot", s)


def _g_ok_uncapped(self):
  saved = (C.RL_D_MAX, C.RL_RELEASE_D_MAX)
  C.RL_D_MAX = C.RL_RELEASE_D_MAX = 1 << 30
  try:
    return A.AngleRef.g_ok(self)
  finally:
    C.RL_D_MAX, C.RL_RELEASE_D_MAX = saved


globals().update({c.__name__: c for c in W264_VARIANTS})
# Equivalent on every golden, so listed in EQUIVALENT_264 and not in VARIANTS: RlCapRemoved (the range check refuses
# rl_d > 5 and rl_release_d > 8 before g_ok reads them) and SlewMonNoGRange (G outside g_min..g_max, which the bounds
# keep inside 64..4096, is CAL_INVALID: slot 0, which the monitor allows before it reads G; the gate paths pass G 0 but
# only ever hand over 0 or a value toward 0 on a valid pair). tests/test_rev264.py kills
# both directly (the range check bypassed; slew_ok called with G outside), and the firmware mutants neg_rl_cap_removed
# and neg_slew_mon_no_g_range are killed by unit.py's g_ok and slew_ok vectors on raw words and poked G.
EQUIVALENT_264 = [RlCapRemoved, SlewMonNoGRange]


def validate_rl_bounds_263(cal):
  """2.6.4 P1: validate_cal with 2.6.3's rl_d 1..16 and rl_release_d 0..64."""
  c = dict(cal)
  if 1 <= cal["rl_d"] <= 16:
    c["rl_d"] = min(cal["rl_d"], C.RL_D_MAX)
  if 0 <= cal["rl_release_d"] <= 64:
    c["rl_release_d"] = min(cal["rl_release_d"], C.RL_RELEASE_D_MAX)
  return C.validate_cal(c)


def validate_kp_zero_ok(cal):
  """2.6.4 P3: validate_cal that accepts kpo_q16 / kpi_q16 knots of 0 (2.6.3's lower bound)."""
  c = dict(cal)
  c["kpo_q16"] = [max(1, k) if k == 0 else k for k in cal["kpo_q16"]]
  c["kpi_q16"] = [max(1, k) if k == 0 else k for k in cal["kpi_q16"]]
  return C.validate_cal(c)


def validate_kv_unbounded(cal):
  """2.6.1: validate_cal without the kv bounds (any kv_q16 / kv_sat accepted, the rest checked)."""
  c = dict(cal)
  c["kv_q16"], c["kv_sat"] = [0] * C.N_SPD, 0
  return C.validate_cal(c)


def validate_ffcap_ignores_kv(cal):
  """2.6.2: validate_cal with the 2.6.1 ffcap_le_auth rule (kv_sat not counted; the kv bounds still checked)."""
  if not 0 <= cal["kv_sat"] <= C.KV_SAT_MAX:
    raise ValueError("kv_sat")
  return C.validate_cal(dict(cal, kv_sat=0))


def validate_ffcap_kv_off_by_one(cal):
  """2.6.2: validate_cal that accepts ffcap_d + kv_sat one unit above auth_d where kv_q16 > 0."""
  if not 0 <= cal["kv_sat"] <= C.KV_SAT_MAX:
    raise ValueError("kv_sat")
  return C.validate_cal(dict(cal, kv_sat=max(0, cal["kv_sat"] - 1)))


def validate_ffcap_kv_ungated(cal):
  """2.6.2: validate_cal that counts kv_sat at every knot, also where kv_q16 is 0."""
  return C.validate_cal(dict(cal, kv_q16=[k if k != 0 else 1 for k in cal["kv_q16"]]))


def validate_flags_any(cal):
  """2.6: validate_cal that accepts any flag bits (checks the rest with the unknown bits masked off)."""
  c = dict(cal)
  c["flags"] = cal["flags"] & (C.FLAG_WOP_LPF | C.FLAG_FF_CAP)
  return C.validate_cal(c)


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
            StateCheckOnlyAfterMode1, StateGateModeOnly, NoRefBoundAtUse, RawFaultReason, NoCrossCheck] + NO_CROSS + OLD_BOUNDS + TX_HAND_BACK
VARIANTS += R8_VARIANTS
VARIANTS += [c for c in KV_VARIANTS if not (getattr(C, "REV29", False) and c is NoVZeroOnLatch)]   # 2.9: NOT_APPLICABLE_29
VARIANTS += W263_VARIANTS
VARIANTS += [c for c in W264_VARIANTS if c not in EQUIVALENT_264]
VALIDATOR_VARIANTS = [validate_rl_bounds_263, validate_kp_zero_ok, validate_ffcap_ignores_kv, validate_ffcap_kv_off_by_one, validate_ffcap_kv_ungated,
                      validate_kv_unbounded, validate_flags_any, validate_no_release_bound, validate_no_slope_fit, validate_no_table_check,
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


def detect_r8(cls):
  """Revision 2.6.0: the R8 properties (tests/r8_props.py R1-R7) on 2 seeds x 4 calibrations; revision 2.6.2: and every
  s16 accepted in every history word (R7, check_wop_any_value; 2.6.0-2.6.1 checked the wop_f range term here)."""
  import r8_props as P
  for name in ("r8", "r8_clear", "r8_wind", "r8_fastki"):
    for rng in P.seeds(2, 0x26A0):
      try:
        P.run_props(cls, name, rng, 1500)
      except AssertionError as e:
        return [f"property:r8_{name}({str(e)[:24]})"]
  try:
    ok = P.check_wop_any_value(cls)
  except AssertionError as e:           # the control cannot even reach STEERING on the probe: caught (behaviour differs)
    return [f"property:r8_wop_state_setup({str(e)[:24]})"]
  return [] if ok else ["property:r8_wop_state"]


def detect_kv(cls):
  """Revision 2.6.1: the kv properties (tests/kv_props.py V1-V3 on 2 seeds x 4 calibrations and on the kv_reset_latch
  inputs, V4 on the kv_reset_latch inputs)."""
  import kv_props as KP
  import scenarios as S
  for name in ("r8k", "kvknots", "kvround", "kvnocap"):
    for rng in KP.seeds(2, 0x2614):
      try:
        KP.run_props(cls, name, rng, 1500)
      except AssertionError as e:
        return [f"property:kv_{name}({str(e)[:24]})"]
  try:
    KP.run_props(cls, "kvmax", None, 0, inputs=S.sc_kv_reset_latch())
    KP.twin_zero_gain(cls, "r8k", None, 0, inputs=S.sc_kv_reset_latch())
  except AssertionError as e:
    return [f"property:kv_twin({str(e)[:24]})"]
  return []


def detect(cls):
  return (detect_golden(cls) + detect_clamp_vs_panda(cls) + detect_gaps(cls) + detect_unpred_gaps(cls)
          + detect_properties(cls) + detect_cache(cls)
          + detect_mm_hold(cls) + detect_snapshot(cls) + detect_near_lock(cls) + detect_r8(cls) + detect_kv(cls))


def detect_validator(fn):
  import test_rev2 as T2
  return [f"cal_rules:{k}" for k in T2.check_validator(fn)]


def detect_placeholders(fn):
  """Placeholders must be by tag: a chosen value equal to the default is not one, an untagged new value is."""
  chosen = C.cal_values(tags={"law_up_q16": "[WP5]"})
  moved = C.cal_values({"law_up_q16": 300})
  return [] if ("law_up_q16" not in fn(chosen) and "law_up_q16" in fn(moved)) else ["cal_rules:placeholder_tags"]


# ---- revision 2.9: the firmware mutant list the suite reads (criteria_29 U1; moved here from proof/
# negative_controls_28.py as the owner ruled on 2026-12-11). An uncaught firmware mutant of proof/out/neg29 passes only
# if it is listed below AND its direct tests in tests/test_neg_direct.py pass.
EQUIVALENT_29 = {
  "neg_no_cross_spd_axis_order": (
    "cross_ok without spd_axis_order (axis starts at 0 and rises). spd_axis_fixed (cave.c cross_ok, ax[i] != AX[i] "
    "against the code axis 0/40/80/120/160/240) refuses every block the removed rule refuses, so no accepted block "
    "tells them apart. Owner-accepted as equivalent 2026-12-11 (2.8), code unchanged in 2.9. Killed directly with "
    "spd_axis_fixed bypassed in both caves (test_neg_direct.test_spd_axis_order_killed_with_axis_fixed_bypassed)."),
}
DEVIATIONS_29 = {
  "neg_auth_rounds_up": (
    "auth_cap rounds up (interp instead of interp_floor). Not equivalent: with auth_d varying between 1724 and d_max "
    "rounding up differs; no golden or ladder vector has that shape. Unreachable on the approved calibration (r9b "
    "auth_d flat at 2208). Owner-accepted as a recorded deviation 2026-12-11 (2.8), code unchanged in 2.9. Killed "
    "directly (test_neg_direct.test_auth_rounds_up_killed_on_varied_auth_d); unreachability on r9b checked by "
    "test_neg_direct.test_auth_rounds_up_unreachable_on_r9b."),
}
# controls whose code 2.9 removed on purpose (build_neg28.sh lists them in NOT_APPLICABLE.txt when the anchor is gone)
NOT_APPLICABLE_29 = {
  "neg_kv_v_not_zeroed_on_latch": (
    "2.9 no longer pins r_q8 / v_q8 to the wheel on latch (tester drive: the reference restarts from the target's state "
    "on release); the edit's anchor is gone. The spec control NoVZeroOnLatch (keep v_q8 across the latch) is then the "
    "spec itself and leaves VARIANTS under REV29; its 2.9 successor is tests/test_rev27.py R29RefPinned (the latch "
    "pinning the reference again), caught on r29_latch_assist_30 and r27_stockn."),
}
DIRECT_TESTS_29 = {
  "neg_no_cross_spd_axis_order": ("test_spd_axis_order_killed_with_axis_fixed_bypassed",),
  "neg_auth_rounds_up": ("test_auth_rounds_up_killed_on_varied_auth_d", "test_auth_rounds_up_unreachable_on_r9b"),
}

# ---- revision 3.0 (criteria_30 U1): the 2.9 entries carried over, code unchanged; the 3.0 mutants (firmware/neg/apply.py
# --rev30) must each be killed by the suite, none is listed
EQUIVALENT_30 = dict(EQUIVALENT_29)
DEVIATIONS_30 = dict(DEVIATIONS_29)
NOT_APPLICABLE_30 = dict(NOT_APPLICABLE_29)
DIRECT_TESTS_30 = dict(DIRECT_TESTS_29)
EQUIVALENT_30["neg_r30_stall_keeps_sign"] = (
  "stall_term without the reset of S on a sign change of e. Reached only if e changes sign and lands at |e| >= "
  "STALL_E_A (800 A, 5 deg) in one tick with the stall gate holding: the reference moves <= RATE_CAP_Q8 / 256 = 160 A a "
  "tick and a still wheel (|w_op| <= STALL_W) about 16 A, so a sign change first passes |e| < STALL_E_A, where the "
  "decay branch zeroes an S of the other sign in both caves; engage and latch pin e to 0. Only a one-tick SAS step of "
  "about 4 deg tells them apart. Owner-accepted as equivalent 2026-12-14 (3.0). Killed directly "
  "(test_neg_direct.test_stall_keeps_sign_killed_on_a_sign_jump).")
DIRECT_TESTS_30["neg_r30_stall_keeps_sign"] = ("test_stall_keeps_sign_killed_on_a_sign_jump",)

# ---- revision 3.1 (criteria_31.md U1): the 3.0 entries carried over, code unchanged; the 3.1 mutants
# (firmware/neg/apply.py --rev31: neg_r31_ff_dlim_removed, _ff_dlim_one_sided, _wrong_push_30, _unwind_never,
# _unwind_always, _unwind_wrong_sign, _unwind_any_output) must each be killed by the suite, none is listed. Their spec
# mirrors are in tests/test_rev27.py (R31*), their direct kills in tests/test_neg_direct.py (test_r31_*).
EQUIVALENT_31 = dict(EQUIVALENT_30)
DEVIATIONS_31 = dict(DEVIATIONS_30)
NOT_APPLICABLE_31 = dict(NOT_APPLICABLE_30)
DIRECT_TESTS_31 = dict(DIRECT_TESTS_30)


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
