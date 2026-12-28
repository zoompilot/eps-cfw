"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The angle controller in Python, integer for integer what the C code in firmware/src does. One call of
AngleRef.tick(inputs) is one 4 ms tick. The emulator runs the compiled code beside this model and compares every word
the two write (emulator/compare_ticks.py), so this file is the place to read what the firmware does. The C functions
carry the same names.

Where it runs: stock calls its LKAS output function (0x4A43A) from the main loop while LKAS is on or fading. The patch
puts itself before that call. It reads stock's RAM, works out a torque, and writes it into the cell from which stock's
function takes its feedback term (the "slot"). Stock then applies its own fade, speed limit and rate limit to it.

A tick, in order:
  stage_magic         start the state block anew if it is not ours yet, and check the whole calibration
  stage_scrub         check the calibration words this call uses, and a few more in turn
  stage_ticks         was the controller called on the tick before? If not, forget everything
  state_ok            is every state word inside its range? If not, output 0 and start anew
  stage_v53           is stock in a mode in which it must not steer?
  stage_intake        the command: message 0x243
  stage_feedback      the wheel angle, its reference and the monitors on it
  stage_gate          steer, or the reason why not
  then either gate_to_zero: the torque runs back to 0, or steer:
    d_limit_v6          the torque limit of this tick
    stage_clamp         the target, cut to the largest angle at this speed
    stage_shaper        the reference: the target made smooth
    stage_loop          the demand: angle loop, speed loop, integrator, feed-forward, push against a stalled wheel
    sec_check           the same again by other code, and compared
    stage_authority     the engage ramp
    stage_law, stage_h  the driver's hands: hand over, or give way
    stage_output        gain, end stop, envelope, limit, slew rate
    track_check         does the wheel follow?
  write_slot          the slew monitor, and the only place where the torque is written
  stage_telemetry     messages 0x219 and 0x6B3
  write_permit        check what was written, and tell the engage-seed routine whether it may act
  tx_send             hand the two frames to stock's CAN driver

Signs: the reference, the target and the angle have the sign of openpilot's steering angle, and so has the demand. The
slot, the motor angle, the motor speed and the driver's torque have the motor's sign, the opposite one.

Stock's RAM can change during a call, because interrupts write the motor's angle and speed. So every stock word is read
once, into a snapshot at the start of the call (SNAPSHOT), and only the snapshot is used. stage_v53 has cells of its own
that it reads directly.

The state lives in Mem too, at its real addresses, so the tests can check on bytes that nothing outside the block is
written and that nothing survives a restart. Attributes of AngleRef that start with an underscore are values one stage
hands to a later one of the same call (locals in C) or belong to the harness.
"""
import struct

import consts as C
from can_frames import *  # noqa: F401,F403
from can_frames import frame_checksum, parse_243, tx_checksum
from fixed_point import *  # noqa: F401,F403
from fixed_point import (FMT, SIZE, SpecError, add, check, iabs, mul, mul_shr, recip24, rtz, sat, ssat, sub, udiv24)

PASS_CNT = 1500             # harness: the controller starts 1.2 ms into the tick (TCNT_1 counts)
STOCK_OVR_LPF_K = 412       # harness: stock's low-pass of the driver torque, Q15


class Mem:
  """Memory by byte address, big-endian. While recording it notes every write (address, size)."""

  def __init__(self):
    self.b = {}
    self.writes = []
    self.recording = False

  def rd(self, addr, kind):
    return struct.unpack(FMT[kind], self.rd_bytes(addr, SIZE[kind]))[0]

  def wr(self, addr, kind, val):
    self.wr_bytes(addr, struct.pack(FMT[kind], check(val, kind)))

  def rd_bytes(self, addr, n):
    return bytes(self.b.get(addr + i, 0) for i in range(n))

  def wr_bytes(self, addr, data):
    for i, x in enumerate(data):
      self.b[addr + i] = x
    if self.recording:
      self.writes.append((addr, len(data)))


class Cal:
  """The main calibration block as the firmware reads it: from flash, on every use. A test may change its bytes under a
  running controller."""
  CROSS_RULES = None        # a test may name some of consts.CROSS_RULES; None is all of them
  BOUNDS = {name: (lo, hi, n) for name, n, lo, hi in C.fw_range_table()}
  RANGE_WORDS = [(name, i) for name, n, _, _ in C.fw_range_table() for i in range(n)]

  def __init__(self, blob):
    self.blob = bytearray(blob)

  @classmethod
  def range_words(cls):
    """Every word in the order stage_scrub checks them. firmware/gen/gen_consts.py holds the C table to it."""
    return cls.RANGE_WORDS

  def s32(self, name, i=0):
    off, kind, n = C.CAL_OFFSETS[name]
    assert kind == "s32" and i < n
    return struct.unpack_from(">i", self.blob, off + 4 * i)[0]

  def u16(self, name, i):
    off, kind, n = C.CAL_OFFSETS[name]
    assert kind == "u16" and 0 <= i < n
    return struct.unpack_from(">H", self.blob, off + 2 * i)[0]

  def get(self, name, i=0):
    return self.u16(name, i) if C.CAL_OFFSETS[name][1] == "u16" else self.s32(name, i)

  def ok(self):
    """The whole check, done once when the state block starts."""
    if len(self.blob) < C.CAL_LENGTH:
      return False
    if self.s32("magic") != C.CAL_MAGIC or self.s32("version") != C.CAL_VERSION or self.s32("length") != C.CAL_LENGTH:
      return False
    return self.halfword_sum(0, C.CAL_LENGTH // 2) & 0xFFFF == 0 and self.ranges_ok() and self.cross_ok()

  def cross_ok(self):
    """The rules between words. Only after ranges_ok: they multiply words and need them inside their ranges."""
    return C.cross_field_fail(self.get, self.CROSS_RULES) is None

  def word_ok(self, name, i):
    """One word inside its range. A bound that depends on d_max uses this block's d_max, which must be sound itself."""
    lo, hi, n = self.BOUNDS[name]
    if not 0 <= i < n:
      return False
    if hi is None:
      d_max = self.s32("d_max")
      if not 1 <= d_max <= C.STOCK_OUT_CLAMP:
        return False
      hi = d_max << 16 if name == "i_max_q16" else d_max
    return lo <= self.get(name, i) <= hi

  def words_ok(self, name):
    return all(self.word_ok(name, i) for i in range(self.BOUNDS[name][2]))

  def ranges_ok(self):
    return all(self.words_ok(name) for name in self.BOUNDS) and self.u16("seed_n", 0) ^ self.u16("seed_n_cmp", 0) == 0xFFFF

  def halfword_sum(self, ix, n):
    return sum(struct.unpack_from(f">{n}H", self.blob, 2 * ix))


# ---- the inputs ----------------------------------------------------------------------------------------------------
# tick() takes a dict. Each key below is a stock RAM cell; a key left out keeps its last value. More keys: "frame", the
# eight bytes of 0x243 received on this tick or None; "abs_ok"; "called" False for a tick on which stock skips its
# output path; and for tests: "poke", "cal_poke", "cal6_poke", "tick_t0", "tick_c50", "tick_dt", "tcnt", "crc_b" and
# "tx_refuse".
INPUT_ADDR = {
  "lk_state": (C.LK_STATE, "u8"), "lk_torque_on": (C.LK_TORQUE_ON, "u8"), "variant": (C.LK_VARIANT, "u8"),
  "fault_word": (C.FAULT_WORD, "u16"), "speed_raw": (C.SPEED, "s16"), "m_rel": (C.M_REL, "s16"),
  "m_abs": (C.M_ABS, "s16"), "sas16": (C.SAS, "s16"), "sas_invalid": (C.SAS_INVALID, "u8"),
  "motor_w": (C.MOTOR_W, "s16"), "drv_raw": (C.DRIVER_T, "s16"), "G": (C.G_ADDR, "s16"),
  "fade_state": (C.FADE_STATE, "u8"), "buzz": (C.BUZZ_FLAG, "u8"), "fade_gain": (C.FADE_GAIN, "s16"),
  "fade_integ": (C.FADE_INTEG, "s32"), "slot_entry": (C.SLOT, "s16"),
  "stock_lim": (C.STOCK_LIM, "s16"),            # left out: the model of stock's output function writes it
  "motor_cmd": (C.MOTOR_CMD, "s16"),
  "speed_target": (C.SPEED_TARGET, "s16"),      # left out: equal to speed_raw
  "speed_bad": (C.SPEED_BAD, "u8"),
  "stk_ovr": (C.STOCK_OVR_CNT, "u16"),          # left out: stock_override_model counts
  "tx_pend_fast": (C.TX_PEND[C.TX_HANDLE_FAST], "u16"), "tx_pend_slow": (C.TX_PEND[C.TX_HANDLE_SLOW], "u16"),
  # what stage_v53 reads
  "allowed": (C.ALLOWED, "s16"), "req_word": (C.REQ_WORD, "u16"), "req_test": (C.REQ_TEST, "u16"),
  "midpt_arm": (C.MIDPT_ARM, "u8"), "mode_e0": (C.MODE_E0, "u8"), "mode_e45": (C.MODE_E45, "u16"),
  "svc_fcfd": (C.SVC_FCFD, "u16"), "svc_a45a": (C.SVC_A45A, "u8"), "uds_session": (C.UDS_SESSION, "u8"),
  "ccp_flags": (C.CCP_FLAGS, "u8"), "ccp_unlock": (C.CCP_UNLOCK, "u8"), "config_word": (C.CONFIG_WORD, "u32"),
  "set_raw": (C.SET_ID, "u32"), "assist_mode": (C.ASSIST_MODE, "u8"), "a488": (C.SET_OFF_A488, "u32"),
  "spd_scale": (C.SPD_SCALE, "u16"), "a490": (C.SET_OFF_A490, "u32"), "fine_bad": (C.FINE_BAD, "u8"),
  "m_offset": (C.M_OFFSET, "s16"),
}
# what those cells hold at the start: a healthy car with assist set 5
V53_DEFAULTS = {"allowed": 8868, "spd_scale": C.SPD_SCALE_OK, "uds_session": C.UDS_DEFAULT, "config_word": 0x123456,
                "set_raw": 5, "assist_mode": 0x0F, "a488": 4 * C.SET_STRIDE_A488, "a490": 4 * C.SET_STRIDE_A490}
V53_READ_ADDRS = frozenset(a for a, _ in C.V53_READS + C.V53_READS_LATCH + C.V53_READS_TELE)

# every stock word the controller reads at the start of a call, in the order of the C struct tick_in
SNAPSHOT = (
  (C.P_RX, "u8"), (C.P_ERR, "u8"), (C.P_CTR, "u8"), (C.P_PC, "u8"), (C.P_REQ, "u16"), (C.P_P8, "u16"), (C.P_PA, "u16"),
  (C.LK_STATE, "u8"), (C.LK_TORQUE_ON, "u8"), (C.LK_VARIANT, "u8"), (C.SAS_INVALID, "u8"), (C.FAULT_WORD, "u16"),
  (C.ABS_OK_W, "u16"), (C.ABS_OK_B, "u8"), (C.ABS_BAD_B, "u8"), (C.FADE_STATE, "u8"), (C.BUZZ_FLAG, "u8"),
  (C.SPEED, "s16"), (C.M_REL, "s16"), (C.M_ABS, "s16"), (C.SAS, "s16"), (C.MOTOR_W, "s16"), (C.DRIVER_T, "s16"),
  (C.G_ADDR, "s16"), (C.SLOT, "s16"), (C.STOCK_LIM, "s16"), (C.MOTOR_CMD, "s16"), (C.SPEED_TARGET, "s16"),
  (C.SPEED_BAD, "u8"), (C.TICK_T0, "u16"), (C.TICK_C50, "u16"), (C.FADE_GAIN, "s16"), (C.CRC_PTR_B, "u32"),
  # the engage-seed routine's magic and its count with complement, for telemetry only
  (C.SEED_BASE, "u32"), (C.SEED_BASE + C.SEED_FIELDS["count"][0], "u16"),
  (C.SEED_BASE + C.SEED_FIELDS["count"][0] + 2, "u16"),
  (C.STOCK_OVR_CNT, "u16"),
)


def default_inputs():
  """A car at 60 km/h with LKAS on, the wheel straight and still."""
  return {"frame": None, "lk_state": 6, "lk_torque_on": 1, "variant": 2, "fault_word": 0, "speed_raw": 120,
          "m_rel": 0, "m_abs": 0, "abs_ok": True, "sas16": 0, "sas_invalid": 0, "motor_w": 0, "drv_raw": 0,
          "G": 344, "fade_state": 2, "buzz": 0, "fade_gain": 0x400, "fade_integ": 0x2000000, "slot_entry": 0,
          "motor_cmd": 0, "speed_bad": 0}


def stock_parse_into(mem, data):
  """What stock's parser leaves in RAM for one tick; data None: no frame. The fields are stored before any check."""
  rx = mem.rd(C.P_RX, "u8")
  if data is None:
    mem.wr(C.P_RX, "u8", (rx & ~C.P_RX_NEW & 0xFF) | 0x20)
    return
  f = parse_243(data)
  prev = mem.rd(C.P_CTR, "u8")
  for addr, kind, val in ((C.P_PREV_CTR, "u8", prev), (C.P_CTR, "u8", f["ctr"]), (C.P_REQ, "u16", f["req"]),
                          (C.P_B2, "u8", f["p4"]), (C.P_B2 + 1, "u8", f["p5"]), (C.P_B2 + 2, "u8", f["p6"]),
                          (C.P_P7, "u8", f["p7"]), (C.P_P8, "u16", f["p8"]), (C.P_PA, "u16", f["pa"]),
                          (C.P_PC, "u8", f["pc"]), (C.P_P13, "u8", f["p13"]), (C.P_CHK, "u8", f["chk"])):
    mem.wr(addr, kind, val)
  err = mem.rd(C.P_ERR, "u8") & ~(C.P_ERR_CHECKSUM | C.P_ERR_CTR_REPEAT) & 0xFF
  if frame_checksum(data) != f["chk"]:
    err |= C.P_ERR_CHECKSUM
  if (rx & 0x20) and f["ctr"] == prev:
    err |= C.P_ERR_CTR_REPEAT
  mem.wr(C.P_ERR, "u8", err)
  mem.wr(C.P_RX, "u8", rx | 0xC0 | 0x20)


# ---- ranges of the state words -------------------------------------------------------------------------------------
# Every state word is inside its range on any tick the controller can reach; state_ok checks it. A flipped bit that stays
# inside is not seen here: the reference, for one, is then pulled back by the clamp on the next tick.
R_Q8_BOUND = 3 * (1 << 15) * C.A_PER_M16 * C.Q8     # |theta16| <= 3 x 2^15, in A << 8
REF_M16_BOUND = 2 * (1 << 15)                       # the difference of two s16 words
STATE_BOOLS = ("mode_class", "armed", "steering", "law_latched", "ref_latched")
STATE_FAULTS = (0, C.R_PROTOCOL, C.R_STALE, C.R_JUMP, C.R_ANGLE_MISMATCH, C.R_SLEW, C.R_TRACK_FAULT)


def s16(x):
  """The low 16 bits of x as a signed number."""
  return ((x + 0x8000) & 0xFFFF) - 0x8000


def out_pair(slot, by_law=True):
  """The output check's memory: a slot value twice, or with its complement if the law did not write it."""
  return C.wrap32((slot & 0xFFFF) << 16 | ((slot if by_law else ~slot) & 0xFFFF))


class AngleRef:
  """The controller with its own memory. tick(inputs) writes the inputs where stock would, runs the controller, and
  returns what a test wants to see."""

  # the flash word that points to the angle clamp, as this image holds it; a test may damage it
  clamp_word = C.R1T_ORG

  def __init__(self, cal_blob=None, mem=None, cal53=None, cal6=None, rom_variant=0):
    """The three calibration blocks as bytes; left out, the default calibration, which keeps stock's torque limit.
    rom_variant: the limit table of the image, 0 stock's, 1 the raised one."""
    self.cal = Cal(cal_blob if cal_blob is not None else C.serialise_cal())
    self.cal53 = bytearray(cal53 if cal53 is not None else C.serialise_cal53())
    self.cal6 = bytearray(cal6 if cal6 is not None else C.serialise_cal6())
    self.rom_variant = rom_variant
    self.mem = mem or Mem()
    self._snap = None
    self._live_ok = False
    self._v6_vraw = None
    self._main_tick = 0                 # main loop ticks so far, called or not
    self._t0 = 0
    self._ovr_lpf = self.stock_cnt = 0  # stock's counter of a hand against the output
    self.mem.wr(C.STOCK_LIM, "s16", C.STOCK_LIM_RESET)
    for k, v in V53_DEFAULTS.items():
      self.mem.wr(*INPUT_ADDR[k], v)

  # ---- the harness: stock's side ------------------------------------------------------------------------------------
  def load_inputs(self, inp):
    """Write one tick's inputs into RAM, and what stock's main loop itself writes before the controller runs."""
    m = self.mem
    m.recording = False
    self._slot_before = m.rd(C.SLOT, "s16")
    if self._main_tick > 0:
      self._t0 = (self._t0 + inp.get("tick_dt", C.TICK_CNT)) & 0xFFFF
    c50 = 0 if self._main_tick == 0 else (C.TICK_C50_PERIOD - 1) - (self._main_tick - 1) % C.TICK_C50_PERIOD
    self._main_tick += 1
    m.wr(C.TICK_T0, "u16", inp.get("tick_t0", self._t0))
    m.wr(C.TCNT_1, "u16", inp.get("tcnt", (inp.get("tick_t0", self._t0) + PASS_CNT) & 0xFFFF))
    m.wr(C.TICK_C50, "u16", inp.get("tick_c50", c50))
    m.wr(C.CRC_PTR_B, "u32", inp.get("crc_b", C.CRC_B_LO + C.CRC_B_STEP * ((self._main_tick - 1) % C.CRC_B_PERIOD)))
    stock_parse_into(m, inp.get("frame"))
    for k, (addr, kind) in INPUT_ADDR.items():
      if k in inp:
        m.wr(addr, kind, inp[k])
    if "stk_ovr" not in inp:
      m.wr(C.STOCK_OVR_CNT, "u16", self.stock_override_model(m))
    if "speed_target" not in inp and "speed_raw" in inp:
      m.wr(C.SPEED_TARGET, "s16", inp["speed_raw"])
    m.wr(C.ABS_OK_B, "u8", 1 if inp.get("abs_ok", True) else 0)
    m.wr(C.ABS_OK_W, "u16", 1)
    m.wr(C.ABS_BAD_B, "u8", 0)

  def stock_override_model(self, m):
    """Stock's own hand-over counter (0x4AD8A): how many ticks in a row the low-passed driver torque has been above 3 Nm
    against the LKAS torque. Stock takes the sign of its output of the previous tick, here the slot of that tick."""
    t, slot = m.rd(C.DRIVER_T, "s16"), self._slot_before
    self._ovr_lpf += STOCK_OVR_LPF_K * (min(abs(t), 0x7FFF) - rtz(self._ovr_lpf, 15))
    against = (t > 0 and slot < 0) or (t < 0 and slot > 0)
    if m.rd(C.LK_STATE, "u8") in (4, 5, 6) and against and rtz(self._ovr_lpf, 15) > C.STOCK_OVR_THRESH:
      self.stock_cnt = min(self.stock_cnt + 1, C.STOCK_OVR_TICKS)
    else:
      self.stock_cnt = 0
    return self.stock_cnt

  def limit_table(self, v_raw):
    """The image's limit table at a speed, as stock's output function reads it."""
    return C.rom_limit_fw(v_raw, self.rom_variant)

  def tick(self, inp, pre=None):
    """One main loop tick. pre(mem) runs after the inputs are in RAM and before the controller: the place of the
    engage-seed routine and of stock's LKAS state machine."""
    self.load_inputs(inp)
    # tests only: flip bits of a state word or of the calibration in flash
    for name, x in inp.get("poke", ()):
      off, kind = C.STATE_FIELDS[name]
      a, n = C.STATE_BASE + off, SIZE[kind]
      self.mem.wr_bytes(a, (int.from_bytes(self.mem.rd_bytes(a, n), "big") ^ x).to_bytes(n, "big"))
    for off, x in inp.get("cal_poke", ()):
      self.cal.blob[off] ^= x
    for off, x in inp.get("cal6_poke", ()):
      self.cal6[off] ^= x
    if pre is not None:
      pre(self.mem)
    if not inp.get("called", True):
      self.mem.wr(C.STOCK_LIM, "s16", C.STOCK_LIM_RESET)        # stock resets its LKAS controller instead
      return {"called": False}
    self.mem.writes = []
    self.mem.recording = True
    self.fw_tick()
    self.mem.recording = False
    fw_writes = list(self.mem.writes)
    tx_writes, sent, refused = self.tx_send(inp.get("tx_refuse", ()))
    self.mem.writes = fw_writes
    # stock's output function runs next and stores this tick's limit
    self.mem.wr(C.STOCK_LIM, "s16", self.limit_table(self.mem.rd(C.SPEED, "s16")))
    s = self.st
    out = {k: s(k) for k in ("reason", "fault", "steering", "mode_class", "slot_consumed", "tx_pending", "i_q16", "d_pre",
                             "id_flags")}
    out.update(called=True, writes=fw_writes, slot=self.mem.rd(C.SLOT, "s16"),
               slot_written=any(a == C.SLOT for a, _ in fw_writes),
               fade_gain=self.mem.rd(C.FADE_GAIN, "s16"), fade_integ=self.mem.rd(C.FADE_INTEG, "s32"),
               tx_fast=self.st_bytes("tx_fast"), tx_slow=self.st_bytes("tx_slow"),
               tx_writes=tx_writes, tx_sent=sent, tx_refused=refused)
    return out

  # ---- access to memory ---------------------------------------------------------------------------------------------
  def st(self, name):
    off, kind = C.STATE_FIELDS[name]
    return self.mem.rd(C.STATE_BASE + off, kind)

  def st_bytes(self, name):
    return self.mem.rd_bytes(C.STATE_BASE + C.STATE_FIELDS[name][0], 8)

  def set(self, name, val):
    off, kind = C.STATE_FIELDS[name]
    if kind == "b8":
      assert len(val) == 8
      self.mem.wr_bytes(C.STATE_BASE + off, val)
      return
    self.mem.wr(C.STATE_BASE + off, kind, val)
    pair = {"slot_consumed": "slot_cmp", "mon_slot": "mon_cmp"}.get(name)
    if pair:        # these two have a complement, always written with them
      self.mem.wr(C.STATE_BASE + C.STATE_FIELDS[pair][0], "u16", ~val & 0xFFFF)

  def set_flag(self, bit):
    self.set("id_flags", self.st("id_flags") | bit)

  def rd(self, addr, kind):
    """A stock word from this call's snapshot. One that is not in it is a mistake in the model and raises KeyError."""
    if self._snap is None or addr in V53_READ_ADDRS and (addr, kind) not in self._snap:
      return self.mem.rd(addr, kind)
    return self._snap[(addr, kind)]

  def snapshot(self):
    return {(a, k): self.mem.rd(a, k) for a, k in SNAPSHOT}

  def speed(self):
    return sat(self.rd(C.SPEED, "s16"), 0, C.SPEED_MAX_RAW)

  # ---- one call -----------------------------------------------------------------------------------------------------
  def fw_tick(self):
    self._snap = self.snapshot()
    self._fault_seen = False            # a fault was latched at the start of this call or during it
    self._v6_vraw = 0                   # the speed as page LIMIT sees it: 0 on the frame of a state fault
    try:
      self.fw_tick_body()
      self.write_permit()
    finally:
      self._snap = None
      self._v6_vraw = None

  def fw_tick_body(self):
    self.stage_magic()
    self._fault_seen = self.st("fault") != 0
    live = self.entry_live()
    self.stage_scrub(self.speed(), live)
    self._gap = False
    mode_prev, armed_prev = self.st("mode_class"), self.armed_bit()
    if self.stage_ticks():
      # The gap is reported only if there was something to end. The reset runs in any case: stock has zeroed the slot in
      # the meantime. The mode is kept so that the frames of this call still go out.
      self._gap = bool(mode_prev == 1 or self.st("armed") or self.st("steering"))
      self.gap_reset()
      self.set("mode_class", mode_prev)
    if live and self.st("cal_state") == 1 and not self.state_ok():
      self.set("d_pre", 0)
      self.set("id_flags", 0)
      self.state_fault()
      return
    fault_prev = self.st("fault")
    slot_entry = self.rd(C.SLOT, "s16")
    self.set("tx_pending", 0)
    self.stage_v53()
    v_raw = self._v6_vraw = self.speed()
    self.v6_switch(v_raw)
    self.stage_intake(v_raw)
    theta_a = self.stage_feedback()
    gap_next = not self.path_next_tick()
    self.set("d_pre", 0)
    self.set("id_flags", 0)
    if self.st("mode_class") == 0:
      self.stock_mode(theta_a, slot_entry, armed_prev, gap_next)
      return
    inhibit = gap_next or self.stock_inhibit() or bool(self.st("v53f") & self.v53e() & C.EN_INHIBIT)
    reason = self.stage_gate(inhibit)
    if reason == C.R_STATE_FAULT:
      self.state_fault()
      return
    if inhibit:
      self.disarm()
    if self._gap:
      # also when this call's own frame is a good STANDBY: only a later one can arm
      if reason != C.R_CAL_INVALID:
        reason = C.R_CALL_GAP
      self.disarm()
    if reason != C.R_STEERING:
      self.gate_to_zero(theta_a, reason)
    else:
      self.steer(theta_a, v_raw)
    # a call that ends something sends its frames at once
    closing = (gap_next or (armed_prev and not self.armed_bit()) or (fault_prev == 0 and self.st("fault") != 0)
               or self._gap)
    self.stage_telemetry(force=closing)
    if gap_next:
      self.gap_reset()

  def stock_mode(self, theta_a, slot_entry, armed_prev, gap_next):
    """The last good frame was a stock one: write nothing outside the state block, and follow what stock does."""
    self.reset_loop(theta_a)
    self.set("steering", 0)
    self.set("reason", C.R_NO_REQUEST)
    self.set("slot_consumed", slot_entry)
    self.set("rel_x", 0)
    self.set("mon_slot", slot_entry)
    if armed_prev:            # leaving angle mode: one more pair of frames, with ARMED at 0
      self.stage_telemetry(force=True)
    self.tx_restart()
    if gap_next:
      self.gap_reset()

  def v6_switch(self, v_raw):
    """The raised limit, the envelope and the runaway counters act only between 40 km/h and the end of the raise. While
    steering they stay on a little past both ends, so that they don't switch back and forth."""
    f = self.st("v6f")
    hold = f & C.V6F_ON and self.st("steering")
    end = self.cal6_u32(C.CAL6_W_LIM) >> 16
    on = v_raw >= (C.GAP_V_RAW if hold else C.FAR_V_RAW) and v_raw < end + (C.SEAM_OFF if hold else C.SEAM_ON)
    self.set("v6f", f | C.V6F_ON if on else f & ~C.V6F_ON)

  # ---- start of the block, calibration ------------------------------------------------------------------------------
  def stage_magic(self):
    """Without the magic word: clear the block, set the values that are not 0, check the calibration. The last word, the
    count of TRACK_FAULT ends, stays: only stock's RAM test at power-up clears it, and that leaves both halves 0."""
    if self.st("magic") == C.STATE_MAGIC:
      return
    self.mem.wr_bytes(C.STATE_BASE, bytes(C.TK_KEEP_OFF))
    if self.st("tk") == 0 and self.st("tk_cmp") == 0:
      self.set("tk_cmp", 0xFF)
    self.set("magic", C.STATE_MAGIC)
    self.set("last_ctr", 0xFF)
    self.set("gl", C.Q16)
    self.set("slot_consumed", 0)
    self.set("mon_slot", 0)
    self.set("cal_state", 1 if self.cal.ok() else 2)
    self.set("reason", C.R_NO_REQUEST)
    self.tx_restart()

  def entry_live(self):
    """This call may steer. Normally that is mode_class == 1; the other two are asked as well, so that a flipped bit in
    one of the three can't skip the checks."""
    return self.st("mode_class") != 0 or self.st("armed") != 0 or self.st("steering") != 0

  def stage_scrub(self, v_raw, live):
    """The calibration in flash is checked while the car drives. (1) The words this call uses, before it uses them. (2)
    RANGE_WORDS_PER_CALL more words in turn. (3) SCRUB_HALFWORDS halfwords of the rolling sum. The first thing wrong,
    including an index out of its range, makes the calibration invalid until power-off. Any flipped bit is found within
    64 calls: the rest of the pass that has already counted the old value, and one full pass."""
    self._live_ok = False
    if self.st("cal_state") != 1:
      return
    cal = self.cal
    ok = all(cal.words_ok(n) for n in C.IO_WORDS)
    if ok and live:
      ok = all(cal.words_ok(n) for n in C.STEER_WORDS)
    if ok and live:
      seg = self.segment(v_raw)
      last = seg == C.N_SPD - 1
      ok = last or cal.word_ok("spd_recip_q16", seg)
      ok = ok and all(cal.word_ok(t, k) for t in C.KNOT_TABLES for k in ((seg,) if last else (seg, seg + 1)))
    ix, words = self.st("range_ix"), cal.RANGE_WORDS
    if not ok:
      self.set("cal_state", 2)
      return
    self._live_ok = bool(live)
    if ix >= len(words) or not all(cal.word_ok(*words[(ix + k) % len(words)]) for k in range(C.RANGE_WORDS_PER_CALL)):
      self.set("cal_state", 2)
      return
    self.set("range_ix", (ix + C.RANGE_WORDS_PER_CALL) % len(words))
    self.scrub_sum()

  def scrub_sum(self):
    n_all = C.CAL_LENGTH // 2
    ix = self.st("scrub_ix")
    if ix >= n_all:
      self.set("cal_state", 2)
      return
    n = min(C.SCRUB_HALFWORDS, n_all - ix)
    acc = (self.st("scrub_sum") + self.cal.halfword_sum(ix, n)) & 0xFFFFFFFF
    ix += n
    if ix >= n_all:
      if acc & 0xFFFF:
        self.set("cal_state", 2)
      ix, acc = 0, 0
    self.set("scrub_ix", ix)
    self.set("scrub_sum", acc)

  # ---- missed calls, state faults -----------------------------------------------------------------------------------
  def stage_ticks(self):
    """Was the controller called on the tick before this one? If not, its state is old: stock zeroes its slot when it
    skips the output path, and frames went by unseen. Four signs, any one is enough:
      TICK_C50, which counts the main ticks down in a cycle of 50, has not moved by exactly one;
      CRC_PTR_B, which stock moves once per pass of its main loop in a cycle of about 2048, has not moved by one step;
      the time since the last call is not between one and two ticks;
      stock's fade has started again under a steering controller, which it does only after a skipped tick.
    The first two together repeat after 204.8 s. A gap of exactly that length that the other two miss as well stays
    unseen; it takes a diagnostic tool that stops the main loop's LKAS step without stopping the EPS."""
    t0, c, crc = self.rd(C.TICK_T0, "u16"), self.rd(C.TICK_C50, "u16"), self.rd(C.CRC_PTR_B, "u32")
    ok_prev = self.st("tick_ok")
    p_t0, p_c, p_crc = self.st("tick_t0"), self.st("tick_c50"), self.st("crc_b")
    self.set("tick_t0", t0)
    self.set("tick_c50", min(c, 255))
    self.set("crc_b", crc)
    self.set("tick_ok", 1)
    self._dt = C.TICK_CNT
    if not ok_prev:
      return False
    self._dt = (t0 - p_t0) & 0xFFFF
    c_ok = c == (C.TICK_C50_PERIOD - 1 if p_c == 0 else p_c - 1)
    crc_ok = crc == p_crc + C.CRC_B_STEP or (crc == C.CRC_B_LO and p_crc >= C.CRC_B_HI - C.CRC_B_STEP)
    fade_reset = (self.st("steering") == 1 and self.rd(C.FADE_GAIN, "s16") < C.FADE_FULL_GAIN
                  and self.rd(C.FADE_STATE, "u8") != 3 and not self.stock_inhibit())
    return not c_ok or not crc_ok or not C.TICK_CNT <= self._dt <= C.CALL_DT_MAX or fade_reset

  def path_next_tick(self):
    """Will stock call its output path, and so the controller, on the next tick? This is the question stock asks at
    0x48AEC, and all three cells already have their final value. On an ordinary end stock fades out, so the path goes on.
    On a hard fault it stops at once, and the slot is zeroed on the next tick."""
    return (self.rd(C.LK_TORQUE_ON, "u8") == 1 or self.rd(C.FADE_STATE, "u8") != 0
            or self.rd(C.BUZZ_FLAG, "u8") != 0)

  def stock_inhibit(self):
    """Stock has left its torque-on state, or has a fault that zeroes its LKAS output."""
    return (self.rd(C.LK_STATE, "u8") != 6 or not 1 <= self.rd(C.LK_VARIANT, "u8") <= 4
            or bool(self.rd(C.FAULT_WORD, "u16") & C.FAULT_MASK))

  def disarm(self):
    """Any end from stock's side: it takes a fresh STANDBY and then a DRIVE to steer again."""
    self.set("armed", 0)
    self.set("req_mode", 0)
    self.set("rej", 0)

  def gap_reset(self):
    """Before a gap, or after one: leave nothing a later call could act on. The slot is 0, stock has written that."""
    if self.st("fault"):
      self._fault_seen = True           # the permit stays away on this call, although the fault is cleared here
    self.disarm()
    self.set("mode_class", 0)
    self.set("fault", 0)
    self.set("last_ctr", 0xFF)
    self.set("stale_cnt", 0)
    self.set("since_acc", 0)
    self.set("jump_credit", 0)
    self.set("steering", 0)
    self.set("slot_consumed", 0)
    self.tx_restart()

  def state_ok(self):
    """Is every state word the output is built from inside the range the code keeps it in? Checked before anything reads
    them. slot_consumed can hold any value, because stock's own slot goes there, so it has a complement instead."""
    st, cal = self.st, self.cal
    return ((st("slot_consumed") & 0xFFFF) ^ st("slot_cmp") == 0xFFFF
            and all(st(k) in (0, 1) for k in STATE_BOOLS) and st("fault") in STATE_FAULTS
            and (st("mode_class") != 0 or (st("armed") == 0 and st("steering") == 0))
            and 0 <= st("g_auth") <= C.Q16 and 0 <= st("gl") <= C.Q16 and 0 <= st("gh") <= C.Q16
            and iabs(st("i_q16")) <= max(cal.s32("i_max_q16", i) for i in range(C.N_SPD))
            and iabs(st("r_q8")) <= R_Q8_BOUND
            and iabs(st("v_q8")) <= C.RATE_CAP_Q8
            and iabs(st("tgt_acc")) <= 8192 * C.A_PER_TGT
            and iabs(st("ref_m16")) <= REF_M16_BOUND
            and st("tc_ctr") <= C.TC_CTR_BOUND and st("tcf") <= 3
            and st("tc_trips") <= C.TC_TRIPS_MAX and st("dr_ctr") <= C.DR_N
            and iabs(st("stall_s")) <= cal.s32("d_max") and st("s_fall") <= 1
            and st("v53f") <= C.V53F_ALL and st("set_id") <= C.SET_MAX and self.v53e() <= C.EN_ALL)

  def state_fault(self):
    """A state word is wrong: slot 0 at once, frames at once, and the block starts anew on the next call."""
    self.reset_loop(None)
    self.set("steering", 0)
    self.disarm()
    self.set("reason", C.R_STATE_FAULT)
    self.write_slot(0)
    self.set("magic", 0)
    self.stage_telemetry(force=True)

  # ---- modes in which it must not steer -----------------------------------------------------------------------------
  def v53e(self):
    """The items in force: v53_en, or 0 if its block is damaged."""
    return self.st("v53e") | self.st("v53e_hi") << 8

  def cal53_en_mask(self):
    """(v53_en, set_mask) of the monitors' block, None if the block is not sound."""
    b = bytes(self.cal53[:C.CAL53_LENGTH])
    if len(b) < C.CAL53_LENGTH:
      return None
    magic, en, mask, en_c, mask_c = struct.unpack(">IHHHH", b)
    if magic != C.CAL53_MAGIC or en ^ en_c != 0xFFFF or mask ^ mask_c != 0xFFFF or en > C.EN_ALL or mask > C.SET_MASK_ALL:
      return None
    return en, mask

  def stage_v53(self):
    """Look for modes in which stock's own monitors are off or the motor does not do what is asked. Runs on every call,
    in stock mode too. The result is v53f:
      MODE      stock runs the motor in a fallback mode, or the scale of the motor speed is wrong. Stays until power-off.
      SERVICE   a service or test function is active: a CCP tool, a forced assist set, a motor test, a pending
                configuration write.
      SET_BAD   the configuration is not decoded, or its assist set is not in set_mask.
      FINE_BAD  the absolute motor angle is not to be trusted. Only the latch of the reference asks.
      LIMP      stock limits the motor's voltage. Only reported.
    set_id is the assist set, 0 if unknown. The caller ends steering on the first three (EN_INHIBIT)."""
    self.scrub6()
    f = self.st("v53f")
    f = C.V53F_MODE if f > C.V53F_ALL else f & C.V53F_MODE
    self.set("v53f", f)
    block = self.cal53_en_mask()
    if self.st("cal_state") != 1 or block is None:
      self.set("v53e", 0)
      self.set("v53e_hi", 0)
      self.set("set_id", 0)
      return
    en, mask = block
    self.set("v53e", en & 0xFF)
    self.set("v53e_hi", en >> 8)
    req = self.rd(C.REQ_WORD, "u16")
    svc = req if self.st("req_l") else 0            # stock writes this cell on every pass: it takes two looks in a row
    self.set("req_l", int(req != 0))
    scale_off = int(self.rd(C.SPD_SCALE, "u16") != C.SPD_SCALE_OK)
    if scale_off and self.st("scl_l"):              # two looks here too: the verdict is final
      f |= C.V53F_MODE
    self.set("scl_l", scale_off)
    if self.rd(C.MODE_E0, "u8") or self.rd(C.MODE_E45, "u16"):
      f |= C.V53F_MODE
    a45a = self.rd(C.SVC_A45A, "u8")
    svc |= (self.rd(C.REQ_TEST, "u16") | self.rd(C.MIDPT_ARM, "u8") | self.rd(C.SVC_FCFD, "u16") | a45a
            | (self.rd(C.CCP_FLAGS, "u8") & C.CCP_CONNECTED) | self.rd(C.CCP_UNLOCK, "u8"))
    if svc:
      f |= C.V53F_SERVICE
    s = self.rd(C.SET_ID, "u32")
    known = (a45a == 0 and self.rd(C.CONFIG_WORD, "u32") != C.CONFIG_ERASED and self.rd(C.ASSIST_MODE, "u8") & 1
             and 1 <= s <= C.SET_MAX and self.rd(C.SET_OFF_A488, "u32") == (s - 1) * C.SET_STRIDE_A488
             and self.rd(C.SET_OFF_A490, "u32") == (s - 1) * C.SET_STRIDE_A490)
    if not (known and mask >> s & 1):
      f |= C.V53F_SET_BAD
    if self.rd(C.FINE_BAD, "u8") != 0 or self.rd(C.ABS_OK_B, "u8") != 1:
      f |= C.V53F_FINE_BAD
    if req & C.LIMP_BIT:
      f |= C.V53F_LIMP
    self.set("v53f", f)
    self.set("set_id", s if known else 0)

  # ---- the command --------------------------------------------------------------------------------------------------
  def frame_is_good(self):
    """Received on this tick, with a good checksum and a counter that has moved, by stock's flags and by our own copy."""
    err = self.rd(C.P_ERR, "u8")
    return (bool(self.rd(C.P_RX, "u8") & C.P_RX_NEW) and (err & (C.P_ERR_CHECKSUM | C.P_ERR_CTR_REPEAT)) == 0
            and self.rd(C.P_CTR, "u8") != self.st("last_ctr"))

  def target_a(self, p8, pa):
    """The target of an angle frame, A."""
    t = ((p8 & 3) << 12) | pa
    return mul(t - 0x4000 if t & 0x2000 else t, C.A_PER_TGT)

  def latch_fault(self, reason):
    """Latch the first fault. Only a fresh STANDBY or a stock frame clears it."""
    self._fault_seen = True
    if self.st("fault") == 0:
      self.set("fault", reason)
    self.set("armed", 0)

  def stage_intake(self, v_raw):
    """Take this tick's 0x243. A frame without the marker is stock's: everything resets. STANDBY clears a latched fault
    and arms. DRIVE, once armed, sets the target, if it has not moved farther than panda allows. That allowance is a
    budget: every tick adds jump_row, every accepted step spends its size. Without a sound calibration a frame still
    counts for the mode, but no target is judged."""
    self.set("since_acc", min(self.st("since_acc") + 1, 255))
    cal_ok = self.st("cal_state") == 1
    if cal_ok:
      jr = self.cal.u16("jump_row", v_raw)
      self.set("jump_credit", min(add(self.st("jump_credit"), jr), mul(jr, self.cal.s32("stale_ticks"))))
    else:
      self.set("jump_credit", 0)
    # the age of the last good frame, in time and not in calls
    self.set("stale_cnt", min(self.st("stale_cnt") + self._dt, 0xFFFFFFFF))
    if not self.frame_is_good():
      if cal_ok and self.st("mode_class") == 1 and self.st("stale_cnt") >= mul(self.cal.s32("stale_ticks"), C.TICK_CNT):
        self.latch_fault(C.R_STALE)
      return
    self.set("last_ctr", self.rd(C.P_CTR, "u8"))
    self.set("stale_cnt", 0)
    p8, pa = self.rd(C.P_P8, "u16"), self.rd(C.P_PA, "u16")
    if self.rd(C.P_REQ, "u16") != C.REQ_ZERO or (p8 >> 8) != C.MARKER:
      for k in ("mode_class", "armed", "fault", "req_mode", "rej"):
        self.set(k, 0)
      return
    self.set("mode_class", 1)
    mode, reserved = (p8 >> 6) & 3, (p8 >> 2) & 0xF
    if mode not in (C.MODE_STANDBY, C.MODE_DRIVE) or reserved != 0 or self.rd(C.P_PC, "u8") != 0:
      self.latch_fault(C.R_PROTOCOL)
      self.set("req_mode", 0)
      return
    tgt = self.target_a(p8, pa)
    self.set("req_mode", mode)
    if mode == C.MODE_STANDBY:
      # after the second TRACK_FAULT it never arms again until power-off
      held = max(self.st("tc_trips"), self.tk_count()) >= C.TC_TRIPS_MAX
      self.set("fault", C.R_TRACK_FAULT if held else 0)
      self.set("armed", 0 if held else 1)
      self.accept(tgt)
      return
    if self.st("fault") or not self.st("armed") or not cal_ok:
      return
    if self.st("law_latched"):          # the driver steers: follow the targets, whatever they do
      self.accept(tgt)
      return
    allow = self.jump_allow(v_raw)
    step = iabs(sub(tgt, self.st("tgt_acc")))
    if step <= allow:
      self.accept(tgt)
      self.set("jump_credit", sub(allow, step))
    else:
      self.set("rej", self.st("rej") + 1)
      if self.st("rej") >= self.cal.s32("rej_max"):
        self.latch_fault(C.R_JUMP)

  def tk_count(self):
    """TRACK_FAULT ends since power-up. A count that does not fit its complement counts as the limit."""
    t = self.st("tk")
    return t if t ^ self.st("tk_cmp") == 0xFF and t <= C.TC_TRIPS_MAX else C.TC_TRIPS_MAX

  def jump_allow(self, v_raw):
    """The budget, and at least jump_row for every tick since the last target. The second is larger only while the row
    rises, as the car slows down."""
    since = min(self.st("since_acc"), self.cal.s32("stale_ticks"))
    return max(self.st("jump_credit"), mul(self.cal.u16("jump_row", v_raw), since))

  def accept(self, tgt):
    self.set("tgt_acc", tgt)
    self.set("rej", 0)
    self.set("since_acc", 0)
    self.set("jump_credit", 0)

  # ---- the wheel angle ----------------------------------------------------------------------------------------------
  def stage_feedback(self):
    """The wheel angle in A, or None without a reference. The relative motor angle M_REL gives the motion; the reference
    is what it reads at 0 deg. It is latched once per ignition, with the wheel still, when the absolute motor angle and
    message 0x082 have agreed for latch_ticks ticks. After that two monitors compare the angle with 0x082: one for a
    sudden difference (mm_*), one for a slow drift (dr_ctr)."""
    m_rel, sas = self.rd(C.M_REL, "s16"), self.rd(C.SAS, "s16")
    sas_ok = self.rd(C.SAS_INVALID, "u8") != 1
    still = iabs(self.rd(C.MOTOR_W, "s16")) <= self.cal.s32("latch_w_max")
    cal_ok = self.st("cal_state") == 1
    if not self.st("ref_latched"):
      if not cal_ok:
        self.set("latch_ctr", 0)
        return self.theta_none()
      if not self.latch_reference(m_rel, sas, sas_ok, still):
        return self.theta_none()
    if not -REF_M16_BOUND <= self.st("ref_m16") <= REF_M16_BOUND:
      # no latch can have stored this: drop it before it is used, in stock mode too
      self.set("ref_latched", 0)
      self.set("latch_ctr", 0)
      return self.theta_none()
    theta16 = -sub(m_rel, self.st("ref_m16"))
    self.set("theta16", ssat(theta16, C.S16_SYM))
    n = self.st("mm_ctr")
    if cal_ok and sas_ok:               # without a valid 0x082 the count stands still, it does not go back to 0
      n = min(n + 1, 255) if iabs(sub(theta16, sas)) > self.mm_tol() else 0
    self.set("mm_ctr", n)
    dc = self.st("dr_ctr")
    if cal_ok and sas_ok and still and iabs(self.rd(C.DRIVER_T, "s16")) <= self.cal.s32("hands_t_on"):
      dc = dc + 1 if iabs(sub(theta16, sas)) > self.cal.s32("latch_tol16") + C.DR_ADD16 else max(dc - 1, 0)
      self.set("dr_ctr", dc)
    if cal_ok and (n >= self.cal.s32("mm_ticks") or dc >= C.DR_N):
      self.set("ref_latched", 0)
      self.set("latch_ctr", 0)
      if self.st("mode_class") == 1:
        self.latch_fault(C.R_ANGLE_MISMATCH)
      return self.theta_none()
    # the monitors and the gate at the engage look at the angle without the trim; everything after this uses it
    return add(mul(theta16, C.A_PER_M16), self.stage_trim(theta16, sas, sas_ok))

  def latch_reference(self, m_rel, sas, sas_ok, still):
    """One tick of the latch. True once the reference is there."""
    m_abs = self.rd(C.M_ABS, "s16")
    abs_ok = (self.rd(C.ABS_OK_B, "u8") != 0 and self.rd(C.ABS_OK_W, "u16") != 0 and self.rd(C.ABS_BAD_B, "u8") != 1)
    if self.v53e() & C.EN_K:
      # Stock's fine correction may have moved M_ABS away from the coarse angle during the drive. Then latch on the
      # coarse one. When the two are close, as they are at power-up, nothing changes and nothing delays the latch.
      off = self.rd(C.M_OFFSET, "s16")
      coarse = m_rel - off
      if (self.rd(C.ABS_OK_W, "u16") >= C.K_CONF_MIN and iabs(off) <= C.K_OFF_MAX and -32768 <= coarse <= 32767
          and iabs(coarse - m_abs) > C.K_MOVED16):
        m_abs = coarse
        abs_ok = abs_ok and not self.st("v53f") & C.V53F_FINE_BAD
    agree = abs_ok and sas_ok and still and iabs(sub(-m_abs, sas)) <= self.cal.s32("latch_tol16")
    n = min(self.st("latch_ctr") + 1, 255) if agree else 0
    self.set("latch_ctr", n)
    # openpilot steers by message 0x082, so the reference takes over the mean difference of the first 16 ticks
    total = self.st("latch_sum")
    if agree and n <= C.LATCH_AVG_N:
      total = add(total if n > 1 else 0, add(sas, m_abs))
      self.set("latch_sum", total)
    if n < self.cal.s32("latch_ticks"):
      return False
    mean = 0
    if n >= C.LATCH_AVG_N:
      half = C.LATCH_AVG_N >> 1
      mean = rtz(add(total, half if total >= 0 else -half), C.LATCH_AVG_SHIFT)
    self.set("ref_m16", add(sub(m_rel, m_abs), mean))
    self.set("ref_latched", 1)
    self.set("mm_ctr", 0)
    self.set("dr_ctr", 0)
    return True

  def theta_none(self):
    """No reference: the angle reads 0, and the trim starts from 0 with the next one."""
    for k in ("theta16", "trim_q16", "trim_app", "trim_learn"):
      self.set(k, 0)
    return None

  def mm_tol(self):
    """How far the two angle sources may differ, 1/16 deg: more while the wheel turns, because 0x082 lags behind."""
    w = iabs(self.rd(C.MOTOR_W, "s16"), C.S16_SYM)
    return add(self.cal.s32("mm_tol16"), rtz(mul(self.cal.s32("mm_kw_q16"), w), 16))

  def stage_trim(self, theta16, sas, sas_ok):
    """The trim of the angle, A. On quiet ticks (fast enough, wheel still, no hand, little output) it moves slowly toward
    the difference to 0x082. It is applied in full from 55 km/h and not at all below 40."""
    v_raw = self.speed()
    trim = ssat(self.st("trim_q16"), C.TRIM_MAX)
    quiet = (v_raw >= C.TRIM_V_LEARN and sas_ok and iabs(self.rd(C.MOTOR_W, "s16")) <= C.TRIM_W
             and iabs(self.rd(C.DRIVER_T, "s16")) <= C.TRIM_T and iabs(self.st("slot_consumed")) <= C.TRIM_SLOT)
    if quiet:
      tgt = mul(ssat(sub(sas, theta16), C.TRIM_MAX >> 16), C.Q16)
      trim = ssat(add(trim, ssat(rtz(mul(sub(tgt, trim), C.TRIM_K_TAU), 16), C.TRIM_SLEW)), C.TRIM_MAX)
    self.set("trim_q16", trim)
    self.set("trim_learn", 1 if quiet else 0)
    k = sat(mul(sub(v_raw, C.TRIM_V0), C.TRIM_K_RECIP), 0, C.TRIM_Q15)
    app = rtz(mul(k, rtz(trim, 8)), 15)
    self.set("trim_app", app)
    return rtz(mul(app, C.A_PER_M16), 8)

  # ---- the gate -----------------------------------------------------------------------------------------------------
  def g_ok(self):
    """Is stock's gain G in range? Also works out what follows from it: GINV, which is kept and checked against G on
    every call, and the output's step per tick, both while steering (never above stock's rate, rounded down) and on the
    way to 0 (rounded up, so that the release is never slower than its bound)."""
    g = self.rd(C.G_ADDR, "s16")
    if not self.cal.s32("g_min") <= g <= self.cal.s32("g_max"):
      return False
    ginv = self.st("ginv")
    p = mul(ginv, g, "s64")             # ginv may be damaged: a 32-bit product could overflow
    if g != self.st("g_cached") or not 0 <= p <= 1 << C.GINV_SHIFT < p + g:
      ginv = recip24(g)
      self.set("g_cached", g)
      self.set("ginv", ginv)
    self.set("rl_slot", max(1, mul_shr(min(self.cal.s32("rl_q10"), C.RL_Q10_MAX), ginv, C.GINV_SHIFT)))
    rel = min(self.cal.s32("rl_release_d"), C.RL_RELEASE_D_MAX)
    self.set("rl_rel_slot", self.release_step(rel, ginv) if rel > 0 else 0)
    return True

  def release_step(self, units, ginv):
    """Output units per tick in slot units, rounded up."""
    return rtz(add(mul(units, ginv), (1 << C.SLOT_SHIFT) - 1), C.SLOT_SHIFT)

  def g_ok_v6(self):
    """g_ok, then the choice of the release step (rel_x). A release from a torque above REL_T0 runs at the fast step
    REL_FAST_D until the slot is 0, so that it ends in time; one after the FAR counter runs at the slow step REL_SLOW_D.
    Between runs this also resets the counters of a run. A run does not start if the flash word that points to the angle
    clamp is wrong."""
    if self.st("steering"):
      self.set("rel_x", self.st("rel_x") & 3)       # the slow step belongs to the end that asked for it
    else:
      self.set("ang_f", C.LEAD_NEW)
      self.set("away", -C.TC_HT)
      self.set("far", 0)
      self.set("far_s", 0)
      self.set("warn", 0)
    if not self.g_ok():
      return False
    s = self.st("slot_consumed")
    if s == 0:
      self.set("rel_x", 0)
      return bool(self.st("steering")) or self.clamp_word == C.R1T_ORG
    if mul(iabs(s), self.rd(C.G_ADDR, "s16")) > C.REL_T0 << 10:
      self.set("rel_x", 3)
    step = {3: C.REL_FAST_D, C.REL_X_SLOW: C.REL_SLOW_D}.get(self.st("rel_x"))
    if step:
      self.set("rl_rel_slot", self.release_step(step, self.st("ginv")))
    return True

  def stage_gate(self, inhibit):
    """The reason code of this tick; only R_STEERING lets the loop run. The first one that applies counts."""
    if self.st("cal_state") != 1 or not self.g_ok_v6():
      return C.R_CAL_INVALID
    if self.st("fault"):
      return self.st("fault") if self.st("fault") in STATE_FAULTS else C.R_STATE_FAULT
    if inhibit:
      return C.R_STOCK_INHIBIT
    if self.st("req_mode") != C.MODE_DRIVE:
      return C.R_NO_REQUEST
    if not self.st("armed"):
      return C.R_MODE_SWITCH_PENDING
    if not self.st("ref_latched") or self.rd(C.SAS_INVALID, "u8") == 1:
      return C.R_ANGLE_INVALID
    # A run starts only with the reference close to 0x082. While the wheel turns fast the two differ by the lag of 0x082:
    # the start waits until it is slower.
    if not self.st("steering") and iabs(sub(self.st("theta16"), self.rd(C.SAS, "s16"))) > C.GATE_TOL16:
      return C.R_ANGLE_INVALID
    if self.rd(C.SPEED_BAD, "u8") != 0:
      return C.R_SPEED_INVALID
    return C.R_STEERING

  # ---- not steering -------------------------------------------------------------------------------------------------
  def reset_loop(self, theta_a):
    """Ready for the next start without a jolt: the reference on the wheel, no speed, no integral, no gain."""
    self.set("r_q8", mul(theta_a, C.Q8) if theta_a is not None else 0)
    for k, v in (("v_q8", 0), ("i_q16", 0), ("g_auth", 0), ("gl", C.Q16), ("law_latched", 0), ("off_ctr", 0),
                 ("sat_last", 0), ("hands", 0), ("h_ctr", 0), ("hand_ctr", 0), ("gh", C.Q16), ("tc_ctr", 0), ("tcf", 0),
                 ("stall_s", 0), ("s_fall", 0)):
      self.set(k, v)
    m = self.rd(C.MOTOR_W, "s16")       # the filter starts full of this value, or a turning wheel would look still
    for k in range(C.WOP_NH):
      self.set(f"wop_h{k}", m)

  def gate_to_zero(self, theta_a, reason):
    """A tick in angle mode without steering: the loop is reset and the slot runs back to 0. Without a sound calibration
    it is 0 at once, because then G can't be trusted either. Stock's fade is left alone."""
    self.reset_loop(theta_a)
    self.set("steering", 0)
    self.set("reason", reason)
    self.write_slot(0 if reason == C.R_CAL_INVALID else self.release())

  def release(self):
    """The slot one release step nearer to 0, never past it."""
    rr, p = self.st("rl_rel_slot"), self.st("slot_consumed")
    return 0 if rr == 0 or iabs(p) <= rr else p - rr if p > 0 else p + rr

  # ---- the only place that writes the torque ------------------------------------------------------------------------
  def write_slot(self, s, g=0):
    """Write the slot, after the slew monitor has agreed. g is G on the steering path. It is 0 elsewhere, where the slot
    may only fall; the monitor allows nothing else then."""
    if not self.slew_ok_v6(s, g):
      s = self.slew_trip()
    self.mem.wr(C.SLOT, "s16", ssat(s, C.S16_SYM))
    self.set("slot_consumed", s)
    self.set("slot_last", s)
    self.set("mon_slot", s)

  def slew_ok(self, s, g):
    """The slew monitor: may the slot s follow the one before it? Yes if it is 0, if it is nearer to 0 on the same side,
    or if it is at most one step of stock's rate from the last slot or from 0. It uses none of the law's words and none
    of the calibration's: its own copy of the last slot, and G as read on this call."""
    if s == 0:
      return True
    p = self.st("mon_slot")
    if (p & 0xFFFF) ^ self.st("mon_cmp") != 0xFFFF:
      return False
    if 0 < s <= p or p <= s < 0:
      return True
    if not C.MON_G_MIN <= g <= C.MON_G_MAX:
      return False
    return mul(min(iabs(sub(s, p)), iabs(s)), g) <= C.MON_LIM

  def slew_ok_v6(self, s, g):
    """slew_ok, and the envelope once more: a slot that grows outward is refused when the wheel is more than 1 deg past
    the end of the envelope. It works the envelope out by itself, from the clamp row at a speed a little lower than the
    law's, where the row is not narrower. So it allows less than slew_ok, never more, and a sound law never meets it."""
    if not self.slew_ok(s, g):
      return False
    side = -1 if s < 0 else 1
    out, before = s * side, self.st("mon_slot") * side
    th = self.st("theta16") * side      # below 0: the slot pushes outward
    if th < 0 and out > max(before, 0) and self.raised_code() and self.st("v6f") & C.V6F_ON:
      vm = max(sat(self.rd(C.SPEED, "s16") - 2, 0, C.SPEED_MAX_RAW - C.SEAM_LAG), C.FAR_V_RAW)
      wide = max(self.cal.u16("clamp_row", vm), self.cal.u16("clamp_row", vm + C.SEAM_LAG))   # past v_end the row rises
      lim = min(mul(wide, C.A_PER_TGT), self.cal.s32("cap_a"))
      if mul(-th, C.A_PER_M16) >= lim + max(lim >> 4, C.ENV_MIN_A) + C.TWIN_MARGIN_A:
        self.set("v6f", self.st("v6f") | C.V6F_TWIN)
        return False
    return True

  def slew_trip(self):
    """A refused slot: fault SLEW, and 0 at once. Not the release ramp: that is made from words the monitor does not
    trust. Stock drops to 0 in one tick on its own hard faults too."""
    self.latch_fault(C.R_SLEW)
    self.set("reason", C.R_SLEW)
    return 0

  # ---- steering -----------------------------------------------------------------------------------------------------
  def steer(self, theta_a, v_raw):
    if not self._live_ok:
      raise SpecError("steering on a call whose calibration words were not checked before use")
    if not self.st("steering"):
      self.reset_loop(theta_a)
      self.set("steering", 1)
    self._dlim, self._stock_binds = self.d_limit_v6(v_raw)
    self._c = self.stage_clamp(v_raw)
    self.stage_shaper(self._c)
    d, taper_k = self.stage_loop(theta_a, v_raw)
    self.sec_check(v_raw)
    self.stage_authority()
    gain = self.stage_law()
    if gain == 0 and self.st("law_latched"):
      # Handed over: the slot runs back to 0. A gain of 0 from stage_h alone is still steering, with an output of 0.
      self.set("reason", C.R_AUTHORITY_ZERO)
      self.set("sat_last", 0)
      self.write_slot(self.release(), self.rd(C.G_ADDR, "s16"))
      return
    s = self.stage_output(d, gain, taper_k, theta_a)
    if self.track_check(theta_a, v_raw, s, gain, taper_k):
      self.latch_fault(C.R_TRACK_FAULT)
      n = min(max(self.st("tc_trips"), self.tk_count()) + 1, C.TC_TRIPS_MAX)
      self.set("tc_trips", n)
      self.set("tk", n)
      self.set("tk_cmp", n ^ 0xFF)
      self.gate_to_zero(theta_a, C.R_TRACK_FAULT)
      return
    self.set("reason", C.R_STEERING)
    self.write_slot(s, self.rd(C.G_ADDR, "s16"))

  # ---- tables over speed --------------------------------------------------------------------------------------------
  def segment(self, v_raw):
    """The knot of spd_axis at or below a speed; N_SPD - 1 from the last one on."""
    return next((i for i in range(C.N_SPD - 1) if v_raw < self.cal.s32("spd_axis", i + 1)), C.N_SPD - 1)

  def frac(self, dist, i):
    """How far dist reaches into segment i, Q16. With sound words it is below 1 by itself; with an axis or a reciprocal
    damaged inside its range the saturation keeps every interpolated value within 3 times the table's bound."""
    return sat(mul(dist, self.cal.s32("spd_recip_q16", i)), 0, C.Q16)

  def interp(self, name, v_raw):
    """A calibration table at a speed. Constant from the last knot on."""
    i = self.segment(v_raw)
    if i == C.N_SPD - 1:
      return self.cal.s32(name, i)
    y0, y1 = self.cal.s32(name, i), self.cal.s32(name, i + 1)
    return add(y0, mul_shr(sub(y1, y0), self.frac(sub(v_raw, self.cal.s32("spd_axis", i)), i), 16))

  def interp_floor(self, name, v_raw):
    """The same for tables that are limits, and for those of consts.CODE_TABLES: counted up from the lower of the two
    knots, so that the result is never above the straight line between them."""
    code = C.CODE_TABLES.get(name)
    y = (lambda k: code[k]) if code is not None else (lambda k: self.cal.s32(name, k))
    i = self.segment(v_raw)
    if i == C.N_SPD - 1 or v_raw == self.cal.s32("spd_axis", i):
      return y(i)
    y0, y1 = y(i), y(i + 1)
    if y1 >= y0:
      return add(y0, mul_shr(sub(y1, y0), self.frac(sub(v_raw, self.cal.s32("spd_axis", i)), i), 16))
    return add(y1, mul_shr(sub(y0, y1), self.frac(sub(self.cal.s32("spd_axis", i + 1), v_raw), i), 16))

  # ---- the torque limit ---------------------------------------------------------------------------------------------
  def cal6_u32(self, k):
    return struct.unpack_from(">I", self.cal6, 4 * k)[0]

  def cal6_s32(self, k):
    return struct.unpack_from(">i", self.cal6, 4 * k)[0]

  def cal6_tab(self, k0):
    return [self.cal6_s32(k0 + i) for i in range(C.N_SPD)]

  def raised_code(self):
    """1 if the code knows this car's assist set as qualified. An unknown set is 0, and so is this."""
    return (C.QUAL_SETS >> self.st("set_id")) & 1

  def raised(self):
    """1 if the raised limit applies to this car: a qualified set, a sound block, and the set's bit in raise_mask."""
    in_mask = (self.cal6_u32(C.CAL6_W_MASK) >> 16 >> self.st("set_id")) & 1
    return 1 if self.raised_code() and self.st("c6_ok") == 1 and in_mask else 0

  def scrub6(self):
    """Check one word of the raised limit's block per call. Its values have their ranges, and the sum over the block
    finds the rest, such as ceil_floor and rl6, which no code reads. A bad word takes the raise away,
    and with it the two runaway checks and the warning. Steering goes on at stock's limit."""
    ix = self.st("c6_ix")
    ok, acc = ix < C.CAL6_WORDS, 0
    if ok:
      x = self.cal6_u32(ix)
      hi_half, lo_half = x >> 16, x & 0xFFFF
      acc = (self.st("c6_acc") + hi_half + lo_half) & 0xFFFF
      if ix == C.CAL6_W_MAGIC:
        ok = x == C.CAL6_MAGIC
      elif ix == C.CAL6_W_MASK:
        ok = lo_half == hi_half ^ 0xFFFF and hi_half & ~C.QUAL_SETS == 0
      elif C.CAL6_W_CEIL <= ix < C.CAL6_W_CEIL + C.N_SPD:
        ok = 1 <= self.cal6_s32(ix) <= C.D_LIMIT_V6_MAX
      elif ix == C.CAL6_W_TCWA:
        ok = (C.TC_WA_RANGE[0] <= hi_half <= C.TC_WA_RANGE[1] and C.TC_WV_RANGE[0] <= lo_half <= C.TC_WV_RANGE[1]
              and acc == 0)
    done = ok and ix == C.CAL6_WORDS - 1
    if done or not ok:
      self.set("c6_ok", int(done))
    self.set("c6_ix", ix + 1 if ok and not done else 0)
    self.set("c6_acc", acc if ok and not done else 0)

  def d_limit_v6(self, v_raw):
    """(dlim, stock_binds): the largest torque of this tick, and whether stock's word sets it. The lowest of d_max, our
    own ceiling for this speed, and the word stock's output function computed from its table on the tick before. That
    word is used only if it can be one of this image's table; if not, our copy of stock's table is the limit. While the
    driver overrides, and until the wheel is back at the reference (away_v6), the ceiling is stock's too."""
    word = self.cal6_u32(C.CAL6_W_LIM)
    v_end, table_max = word >> 16, word & 0xFFFF
    stock = self.rd(C.STOCK_LIM, "s16")
    known = 1 <= stock <= table_max
    if not known:
      stock = C.D_LIMIT_V6_MAX
    r = self.raised()
    raise_now = r and known and self.st("rl_hi") >= 0 and v_raw < v_end
    ceiling = max(C.interp6(self.cal6_tab(C.CAL6_W_CEIL) if raise_now else C.STK6, v_raw), C.STK_FLOOR)
    own = min(self.cal.s32("d_max"), ceiling)
    dlim = min(own, stock)
    self.set("lim6", dlim)
    if self.st("gh") < C.Q16 or self.st("law_latched"):
      self.set("rl_hi", -1)
    self.set("v6f", (self.st("v6f") & ~C.V6F_RAISED) | r)
    return dlim, stock < own

  # ---- target and reference -----------------------------------------------------------------------------------------
  def stage_clamp(self, v_raw):
    """The target cut to the largest angle at this speed (stage_clamp_v6 in the C code). Also the reference's rate limit
    and the envelope that follow from the speed."""
    v_row = max(v_raw, C.FAR_V_RAW) if self.st("v6f") & C.V6F_ON else v_raw
    self._lim = min(mul(self.cal.u16("clamp_row", v_row), C.A_PER_TGT), self.cal.s32("cap_a"))
    t = self.st("tgt_acc")
    c = ssat(t, self._lim)
    if c != t:
      self.set_flag(C.ID_TGT_CLAMP)
    self._rate = min(self.cal.s32("shaper_rate_max_q8"), self.cal.u16("rate_row", v_raw))
    self.envelope(self._lim)
    return c

  def envelope(self, lim):
    """Where the envelope starts and how fast it fades. Off (env_k 0) below 40 km/h, past the raise, and on an assist
    set that is not known."""
    w = max(lim >> 4, C.ENV_MIN_A)
    if self.raised_code() and self.st("v6f") & C.V6F_ON:
      self.set("env_z", add(lim, w))
      self.set("env_k", C.env_k_of(w))
    else:
      self.set("env_k", 0)

  def stage_shaper(self, c_a):
    """The reference follows the target like a critically damped second-order filter, with its speed and acceleration
    limited. It slows down before the clamp instead of stopping there: once the rest of the way is too short to stop
    in, its speed falls by the largest step. The clamp itself is the last stop."""
    r_old, v_old = self.st("r_q8"), self.st("v_q8")
    a = self.cal.s32("shaper_acc_max_q8")
    e = sub(mul(c_a, C.Q8), r_old)
    acc = sub(mul_shr(self.cal.s32("shaper_k1"), e, 16), mul_shr(self.cal.s32("shaper_k2"), v_old, 16))
    v = ssat(add(v_old, ssat(acc, a)), self._rate)
    lim8 = mul(self._lim, C.Q8)
    braking = False
    if v != 0:
      sg, av = (1 if v > 0 else -1), iabs(v)
      dist = sub(lim8, mul(sg, r_old))
      if mul(sub(av, a), av, "s64") > mul(mul(2, a), sub(dist, av), "s64"):
        v = mul(sg, min(av, max(0, sub(mul(sg, v_old), a))))
        braking = True
    r = add(r_old, v)
    if iabs(r) > lim8:
      r, v = ssat(r, lim8), 0
    if braking or iabs(r) == lim8:
      self.set_flag(C.ID_SHAPER_CLAMP)
    # A fast pass through straight ahead: what the integrator learned in the last curve has the wrong sign in the next.
    # On a straight the reference is slow, and the integrator keeps what it learned about the road.
    if ((r_old > 0 and r < 0) or (r_old < 0 and r > 0)) and iabs(v) > self.cal.s32("v_freeze_q8"):
      self.set("i_q16", ssat(self.st("i_q16"), C.I_ZC * C.Q16))
    self.set("r_q8", r)
    self.set("v_q8", v)

  # ---- the demand ---------------------------------------------------------------------------------------------------
  def stage_loop(self, theta_a, v_raw):
    """The demand in output units: the angle error asks for a wheel speed, the speed error for a torque, and the
    integrator, the feed-forward and the push against a stalled wheel come on top. Returns it cut to the limit, and the
    gain of the end stop."""
    cal, dlim = self.cal, self._dlim
    v = self.st("v_q8")
    e = ssat(sub(rtz(self.st("r_q8"), 8), theta_a), cal.s32("e_sat_a"))
    w_op = self.stage_wop()
    w_ff = mul_shr(v, cal.s32("rate_a2w_q8"), 16)
    w_ref = ssat(add(mul_shr(self.interp("kpo_q16", v_raw), e, 16), w_ff), cal.s32("w_ref_max"))
    ew = ssat(sub(w_ref, w_op), cal.s32("ew_sat"))
    d = add(mul_shr(self.interp("kpi_q16", v_raw), ew, 16), rtz(self.st("i_q16"), 16))
    self._ffo = ssat(self.stage_ff(v_raw), dlim)        # no part of it beyond what the output can give
    d = add(d, self._ffo)
    assist, way = self.stage_assist(theta_a, v_raw)
    if assist and ((way > 0 and d < 0) or (way < 0 and d > 0)):
      d = 0                                             # nothing against a hand that helps
    taper_k = self.taper_v6(theta_a)
    t_abs = iabs(self.rd(C.DRIVER_T, "s16"), C.S16_SYM)
    push = self.stall_term(d, e, w_ref, w_op, dlim, taper_k, t_abs, assist)
    d = add(d, push)
    self.set("d_pre", d)
    d_sat = ssat(d, dlim)
    if d_sat != d:
      self.set_flag(C.ID_D_SAT)
      if self._stock_binds:
        self.set_flag(C.ID_STOCK_CLIP)
    # The integrator stands still while the output can't follow it further that way, and in every situation in which it
    # would learn something that is not the road. Unwinding at the limit is always allowed.
    sat_out = (d > dlim and e > 0) or (d < -dlim and e < 0)
    end_stop = taper_k < C.Q16 and ((d_sat > 0 and theta_a > 0) or (d_sat < 0 and theta_a < 0))
    frozen = (sat_out or end_stop or push != 0 or assist or t_abs > cal.s32("t_freeze") or iabs(v) > cal.s32("v_freeze_q8")
              or self.st("g_auth") < C.Q16 or self.st("gh") < C.Q16 or self.st("law_latched"))
    if sat_out or push != 0:
      self.set_flag(C.ID_AT_LIMIT)
    i = self.st("i_q16")
    if not frozen:
      step = ssat(mul_shr(self.interp("ki_q16", v_raw), ssat(e, C.E_INT_SAT), 0), cal.s32("i_step_max_q16"))
      if ((i > 0 and e < 0) or (i < 0 and e > 0)) and iabs(e) > C.I_FAST_E_A:
        step = mul(step, C.I_FAST)                      # it works against a large error: run back faster, stop at 0
        if (i > 0 and add(i, step) < 0) or (i < 0 and add(i, step) > 0):
          step = -i
      i = add(i, step)
    self.set("i_q16", ssat(i, min(self.interp("i_max_q16", v_raw), mul(dlim, C.Q16))))
    return d_sat, taper_k

  def stage_wop(self):
    """The wheel's speed for the loop, low-passed over 12 ticks, and the history moved on. Unfiltered, the noise of the
    motor speed would keep the output at its rate limit."""
    m = self.rd(C.MOTOR_W, "s16")
    s = mul(C.WOP_FIR_W[0], m)
    for k in range(C.WOP_NH):
      s = add(s, mul(C.WOP_FIR_W[k + 1], self.st(f"wop_h{k}")))
    half = 1 << (C.WOP_FIR_SHIFT - 1)
    for k in range(C.WOP_NH - 1, 0, -1):
      self.set(f"wop_h{k}", self.st(f"wop_h{k - 1}"))
    self.set("wop_h0", m)
    return -rtz(add(s, half if s >= 0 else -half), C.WOP_FIR_SHIFT)

  def stage_ff(self, v_raw):
    """The feed-forward: the torque a turn needs, from the reference alone. Against the tyres (ks x angle) and friction
    (kf, in full from a small speed on), together at most ffcap_d; and with the reference's speed (kv), at most kv_sat."""
    cal = self.cal
    tyres = mul_shr(self.interp("ks_q16", v_raw), rtz(self.st("r_q8"), 8), 16)
    speed = ssat(mul_shr(self.st("v_q8"), cal.s32("ff_knee_recip_q24"), 8), C.Q16)
    friction = mul_shr(self.interp("kf_d", v_raw), speed, 16)
    self._ff = ssat(add(tyres, friction), self.interp_floor("ffcap_d", v_raw))
    kv = ssat(mul_shr(self.interp("kv_q16", v_raw), self.st("v_q8"), 16), cal.s32("kv_sat"))
    return ssat(add(self._ff, kv), self.interp_floor("auth_d", v_raw))

  def stage_assist(self, theta_a, v_raw):
    """(1, the hand's direction) while the driver's hand helps: it pushes the way the car turns, and the wheel is at most
    ast_a past the reference. Else (0, 0). The car turns the way the reference or the target points, 3 deg or more from
    straight ahead; on a straight every hand counts as against. The target is asked too, because the reference lags it
    when the turn ends. A helping hand is never worked against and never counts as an override."""
    tm, at = self.rd(C.DRIVER_T, "s16"), self.cal.s32("ast_t")
    assist, hand = 0, 0
    if at > 0 and iabs(tm, C.S16_SYM) > at:
      hand = 1 if tm < 0 else -1
      past_max = self.interp_floor("ast_a", v_raw)
      for ref in (rtz(self.st("r_q8"), 8), self._c):
        way = 1 if ref > C.AST_DB else (-1 if ref < -C.AST_DB else 0)
        if way == hand and mul(sub(theta_a, ref), way) <= past_max:
          assist = 1
    self.set("tcf", assist)
    return assist, (hand if assist else 0)

  def stall_term(self, d, e, w_ref, w_op, dlim, taper_k, t_abs, assist):
    """The push against a stalled wheel. At walking speed the tyres can hold the wheel, and the loop asks for less than
    the limit because its wanted speed is saturated. While the wheel stands far off the reference this term grows until
    the demand reaches the limit, and no further. It is 0 at once when a hand is on the wheel or the error changes sign,
    and it goes away early enough to be gone when the reference arrives."""
    s = self.st("stall_s")
    sg = 1 if e > 0 else (-1 if e < 0 else 0)
    free = (t_abs <= self.cal.s32("t_freeze") and self.st("g_auth") >= C.Q16 and self.st("gh") >= C.Q16
            and not self.st("law_latched") and not assist and taper_k >= C.Q16)
    if sg == 0 or not free or mul(s, sg) < 0:
      s = 0
    else:
      closing = mul(-sg, self.st("v_q8"))               # the reference comes back to the wheel this fast, A per tick << 8
      rel = max(1, min(self.cal.s32("rl_release_d"), C.RL_RELEASE_D_MAX))
      soon = closing > 0 and mul(mul(iabs(s), closing), C.STALL_LEAD) >= mul(mul(iabs(e), C.Q8), rel)
      stalled = iabs(w_op) <= C.STALL_W and iabs(e) >= C.STALL_E_A and w_ref == mul(sg, self.cal.s32("w_ref_max"))
      if stalled and not soon:
        size = add(mul(s, sg), C.STALL_STEP)
      else:
        size = max(0, sub(mul(s, sg), C.STALL_DECAY))
      s = mul(sg, min(size, max(0, sub(dlim, mul(sg, d)))))
    self.set("stall_s", s)
    if s != 0:
      self.set("s_fall", 1)
    return s

  def taper_v6(self, theta_a):
    """The gain of the end stop, Q16: full until 40 deg before taper_zero_a, 0 from there on. It acts on outward torque
    only (stage_output).
    Then the envelope's gain, left in env_w for mul_shr14_env: full until the angle is past the clamp row, 0 at env_z. A
    wheel that moves outward meets it earlier, by the angle less its low-pass, about 64 ms of its motion. env_w is
    inverted for angles below 0, so that one comparison with the output's sign tells whether it pushes outward."""
    a = iabs(theta_a)
    room = sub(self.cal.s32("taper_zero_a"), a)
    k = 0 if room <= 0 else min(C.Q16, mul(room, self.cal.s32("taper_slope_q16")))
    y = self.st("ang_f")
    lead = C.wrap32(theta_a - (y >> 4))
    if not -C.LEAD_X_MAX <= lead <= C.LEAD_X_MAX:       # the start of a run, or a damaged word
      y, lead = C.wrap32(theta_a * 16), 0
    self.set("ang_f", y + lead)
    f, slope = C.Q16, self.st("env_k")
    if slope != 0:
      out = max(-lead if theta_a < 0 else lead, 0)
      left = max(min(self.st("env_z") - a - out, C.ENV_R2_MAX), 0)
      if mul(left, slope) < C.Q16:
        self.set("v6f", self.st("v6f") | C.V6F_ZONE)
        f = mul(left, slope)
    at_limit = self.st("env_w") == 1                    # the mark mul_shr14_env left on the last tick
    self.set("env_w", (f ^ 0xFFFFFFFF) if theta_a < 0 else f)
    self.away_v6(theta_a, f < C.Q16, at_limit)
    return k

  def away_v6(self, theta_a, in_zone, at_limit):
    """The two runaway counters and the warning; only with the raised limit. Everything is seen from the side the error
    is on: for the wheel's speed (mw), the slot (sp) and the hand, above 0 is away from the reference.

    AWAY counts ticks on which the wheel moves away from the reference and nothing explains it. Together with tc_ctr it
    ends steering at tc_n. A hand that moves the wheel starts it at -TC_HT, and that is paid back first. With the output
    pushing toward the reference it can't be a wrong output: then it counts only if the hand pushes toward it as well.
    FAR counts ticks on which the wheel is far off, at some speed, and a large output pushes it farther. FAR_N of them end
    steering, and a small output then goes to 0 at the slow step.
    WARN counts ticks at the torque limit with the wheel past the reference, or with a strong hand against it. At WARN_N
    openpilot is told, once per run. It ends nothing."""
    if not self.st("v6f") & C.V6F_RAISED:
      for k, x in (("away", -C.TC_HT), ("far", 0), ("far_s", 0), ("warn", 0)):
        self.set(k, x)
      return
    e = (self.st("r_q8") >> 8) - theta_a
    torque, v = self.rd(C.DRIVER_T, "s16"), self.rd(C.SPEED, "s16")
    mw, sp, th, hand = self.st("wop_h0"), self.st("slot_consumed"), theta_a, torque >> 8
    before = self.st("far_s")
    self.set("far_s", sp)
    along = (-torque if e < 0 else torque) >= C.FAR_HAND        # the hand pushes away from the reference
    if e < 0:
      e, sp, mw, th, hand, before = -e, -sp, -mw, -th, ~hand, -before
    reach = C.wrap32(e * min(v, 240))
    push = sp * self.st("g_cached")

    far = self.st("far")
    if reach >= (C.FAR_HI_ALONG if along else C.FAR_HI) and sp >= before and push > C.FAR_SLOT:
      far += 1
    elif reach < C.FAR_LO:
      far = max(far - 1, 0)

    word = self.cal6_u32(C.CAL6_W_TCWA)
    wa, wv = word >> 16, word & 0xFFFF
    aw = self.st("away")
    toward = sp < -128
    at_curve = toward and th >= 128             # the torque limit in a curve, or a wheel that unwinds: never counts
    fault_case = toward and not at_curve and hand < -1
    v_min, w_min = wv, 0x7FFF if at_curve else wa
    if fault_case:                              # output and hand both push toward it, and still the wheel does not come
      hand, v_min, w_min = 0, 20, 2 * wa - 113
      aw += 2 if aw < -2 else 0
    if (hand > 0 and mw >= -wa) or (hand < -1 and mw <= wa):
      aw = max(aw - C.TC_HD, -C.TC_HT)
    elif aw < 0:
      aw += 1
    elif v <= v_min or reach < C.AW_EV or mw < (wa + 1 if at_curve else -C.TC_W):
      aw = max(aw - 2, 0)
    elif mw > w_min:
      aw += 2 if mw > 5 * wa else 1

    if in_zone and sp == 0 and hand > 0 and not wa & 0x80 and self.st("tc_ctr") != 0:
      # a firm hand holds the wheel past the clamp, where no torque is left: take back what track_check adds
      self.set("tc_ctr", self.st("tc_ctr") - 1)
    on = self.st("v6f") & C.V6F_ON
    if not on:
      far, aw = 0, -C.TC_HT

    warn = self.st("warn") if on else 0
    if warn >= 0:
      past = e if th < 0 else -e                # the wheel past the reference, outward
      against = abs(torque) if (torque < 0) == (theta_a < 0) else 0
      if not at_limit:
        warn -= 40
      elif against > C.WARN_HOLD:
        warn += 3
      elif past >= 77:
        warn += 40 if abs(torque) <= 127 else 14
      elif past < -31:
        warn -= 20
      self.set("warn", 0 if not on else max(warn, 0) if warn < C.WARN_N else -1)

    n = self.cal.s32("tc_n")
    if far >= C.FAR_N or aw + self.st("tc_ctr") >= n:
      if far == C.FAR_N and self.st("rel_x") == 0 and push <= C.REL_S_MAX << 10:
        self.set("rel_x", C.REL_X_SLOW)
      self.set("tc_ctr", (n + 1) & 0xFFFF)      # track_check ends steering on this tick; it may take one off first
      aw = far = 0
    self.set("away", aw)
    self.set("far", far)
    if self.st("rl_hi") < 0 and e <= C.BACK_A and abs(self.st("wop_h0")) <= C.STALL_W:
      self.set("rl_hi", 0)                      # after an override: the wheel is back, and slow

  # ---- the second computation ---------------------------------------------------------------------------------------
  def sec_check(self, v_raw):
    """Work a part of the loop out again from the same inputs, by separate code, and compare: on odd ticks the demand, on
    the even ones the feed-forward and the integrator in turn. One difference is noted; a second within WRONG_WIN ticks
    ends steering, by way of track_check. A damaged word may wrap here as in the C code, so every step is wrap32."""
    w32, cal = C.wrap32, self.cal
    oldest = self.st("wop_h10")
    turn = (self.st("sec_p") + 1) & 0xFF
    self.set("sec_p", turn)
    left = self.st("sec_n")
    if self.st("g_auth") == 0:                          # the first tick of a run
      self.set("sec_i", 0)
      self.set("sec_h", oldest)
      left = 0
    if iabs(self.st("theta16")) <= C.SEC_TURN16:
      tab = self.sec_table(v_raw)
      r, rate, i = self.st("r_q8"), self.st("v_q8"), self.st("sec_i")
      e = w32(rtz(r, 8) - self.st("theta16") * C.A_PER_M16 - rtz(self.st("trim_app") * C.A_PER_M16, 8))
      side = -1 if rate < 0 else 1
      if 0 < r * side < rate * side and rate * side > cal.s32("v_freeze_q8"):
        i = ssat(i, C.I_ZC << 16)                       # the reference has crossed 0 on this tick
      if self.st("law_latched"):
        i = 0
      if turn & 1:
        off = self.sec_demand(tab, e, rate, i)
      elif turn & 2:
        off = self.sec_ff(tab, r, rate, v_raw)
      else:
        off = self.sec_integrator(tab, e, rate, i)
      if off or iabs(self.st("i_q16")) - iabs(i) > 2 << 16:
        if left:
          self.set("tc_ctr", C.TC_CTR_BOUND)
        left = C.WRONG_WIN + 1
      self.set("sec_n", left - (left != 0))
    self.set("sec_i", self.st("i_q16"))
    self.set("sec_h", oldest)

  def sec_table(self, v_raw):
    """interp once more: a function that reads any table at this speed."""
    w32, cal = C.wrap32, self.cal
    k = sum(v_raw >= x for x in C.SPD_AXIS_CODE[1:])
    if k == C.N_SPD - 1:
      return lambda name: cal.s32(name, k)
    f = w32((v_raw - cal.s32("spd_axis", k)) * cal.s32("spd_recip_q16", k)) & 0xFFFFFFFF

    def tab(name):
      y0 = cal.s32(name, k)
      d = w32(cal.s32(name, k + 1) - y0)
      if d >= 0:
        return w32(y0 + (d * f >> 16))
      x = (-d * f >> 16) & 0xFFFFFFFF
      return w32(y0 - w32(x - (x >> 31)))
    return tab

  @staticmethod
  def sec_mul(a, b):
    return mul_shr(C.wrap32(a), C.wrap32(b), 16)

  def sec_demand(self, tab, e, rate, i):
    w32, cal, m16 = C.wrap32, self.cal, self.sec_mul
    past = sum(w * x for w, x in zip(C.WOP_FIR_W, [self.st(f"wop_h{n}") for n in range(C.WOP_NH)] + [self.st("sec_h")]))
    wheel = rtz(past + (-32 if past < 0 else 32), 6)
    w_ref = ssat(w32(m16(tab("kpo_q16"), e) + m16(rate, cal.s32("rate_a2w_q8"))), cal.s32("w_ref_max"))
    d = w32(m16(tab("kpi_q16"), ssat(w32(w_ref + wheel), cal.s32("ew_sat"))) + rtz(i, 16) + self._ffo)
    if self.st("tcf") and (d < 0 if self.rd(C.DRIVER_T, "s16") < 0 else d > 0):
      d = 0                                             # a helping hand
    return w32(d + self.st("stall_s") - self.st("d_pre"))

  def sec_ff(self, tab, r, rate, v_raw):
    w32, cal, m16 = C.wrap32, self.cal, self.sec_mul
    friction = m16(tab("kf_d"), ssat(m16(w32(rate << 8), cal.s32("ff_knee_recip_q24")), C.Q16))
    a = w32(m16(tab("ks_q16"), rtz(r, 8)) + friction)
    a = ssat(a, self.interp_floor("ffcap_d", v_raw) if v_raw < 80 else cal.s32("ffcap_d", 3))
    a = w32(a + ssat(m16(tab("kv_q16"), rate), cal.s32("kv_sat")))
    return ssat(a, self._dlim) - self._ffo

  def sec_integrator(self, tab, e, rate, i):
    w32, cal = C.wrap32, self.cal
    s = -1 if e < 0 else 1
    i1, d1, now, es = w32(i * s), w32(self.st("d_pre") * s), w32(self.st("i_q16") * s), w32(e * s)
    if (iabs(self.rd(C.DRIVER_T, "s16")) <= cal.s32("t_freeze") and iabs(rate) <= cal.s32("v_freeze_q8")
        and (d1 <= self._dlim or e == 0) and self.st("g_auth") & self.st("gh") & C.Q16
        and not (self.st("law_latched") or self.st("tcf") or self.st("stall_s"))):
      step = min(w32(tab("ki_q16") * min(es, C.E_INT_SAT)), cal.s32("i_step_max_q16"))
      if i1 < 0 and es > C.I_FAST_E_A:
        step = min(w32(step * C.I_FAST), -i1)
      i1 = w32(i1 + step)
    return w32(ssat(i1, min(tab("i_max_q16"), self._dlim << 16)) - now)

  # ---- the gain -----------------------------------------------------------------------------------------------------
  def stage_authority(self):
    """The engage ramp: from 0 to full gain in 0.2 s. If stock is still fading in, the fade is set to full here and this
    ramp takes its place."""
    self.set("g_auth", min(C.Q16, add(self.st("g_auth"), self.cal.s32("auth_step_q16"))))
    if self.rd(C.FADE_STATE, "u8") == 1:
      gain_in = self.rd(C.FADE_GAIN, "s16")
      self.mem.wr(C.FADE_INTEG, "s32", C.FADE_FULL_INTEG)
      self.mem.wr(C.FADE_GAIN, "s16", C.FADE_FULL_GAIN)
      if gain_in < C.FADE_FULL_GAIN:
        self.fade_entry(max(0, gain_in))

  def fade_entry(self, gain_in):
    """The slot times stock's gain is what reached the motor on the last tick. With the gain now at full, the rate limit
    has to start from that, or the output would jump."""
    sc = self.st("slot_consumed")
    self.set("slot_consumed", (abs(sc) * gain_in >> 10) * (1 if sc >= 0 else -1))

  def stage_law(self):
    """The driver takes over. Stock counts the ticks of a hand against the LKAS torque and ends LKAS at 375. At
    law_stock_n of the same count the controller hands over by itself: gain 0, the slot runs to 0, the reference stays on
    the wheel. It comes back when the hand has let go, or helps, for law_release_n ticks, with the gain on a ramp.
    Returns the output's gain, Q16: the lowest of that ramp, the engage ramp and stage_h."""
    cal = self.cal
    tm = self.rd(C.DRIVER_T, "s16")
    if not self.st("law_latched"):
      if self.rd(C.STOCK_OVR_CNT, "u16") >= cal.s32("law_stock_n"):
        self.set("law_latched", 1)
        self.set("off_ctr", 0)
    else:
      sc = self.st("slot_consumed")
      helps = (self.st("tcf") & 1) and not ((tm > 0 and sc < 0) or (tm < 0 and sc > 0))
      let_go = iabs(tm, C.S16_SYM) < cal.s32("law_toff")
      off = min(self.st("off_ctr") + 1, 255) if let_go or helps else 0
      self.set("off_ctr", off)
      if off >= cal.s32("law_release_n"):
        self.set("law_latched", 0)
    latched = self.st("law_latched")
    self.set("hands", 3 if latched else 0)
    self.set("hand_ctr", self.st("hand_ctr"))           # not used, but the C code writes it here
    if latched:
      for k in ("gl", "i_q16", "rej", "since_acc", "jump_credit"):
        self.set(k, 0)
      return 0
    gl = min(C.Q16, add(self.st("gl"), cal.s32("law_up_q16")))
    self.set("gl", gl)
    return min(self.st("g_auth"), gl, self.stage_h())

  def stage_h(self):
    """Give way to a hand against the output: above h_lo the gain falls with the torque, to 0 at 3.6 Nm, and rises again
    slowly. A hand counts as against only when the demand is larger than h_dmin, and only after h_n ticks: the wheel's own
    inertia in a fast turn looks like a short pull."""
    cal = self.cal
    tm, d = self.rd(C.DRIVER_T, "s16"), self.st("d_pre")        # opposite signs: the same sign here is against
    x = 0
    if ((tm > 0 and d > 0) or (tm < 0 and d < 0)) and iabs(d) > cal.s32("h_dmin"):
      x = min(1024, max(0, sub(iabs(tm, C.S16_SYM), cal.s32("h_lo"))))
    n = min(self.st("h_ctr") + 1, 255) if x > 0 else 0
    self.set("h_ctr", n)
    want = sub(C.Q16, min(C.Q16, mul(x, cal.s32("h_k_q16")))) if n > cal.s32("h_n") else C.Q16
    gh = self.st("gh")
    gh = want if want < gh else min(want, add(gh, cal.s32("h_up_q16")))
    self.set("gh", gh)
    return gh

  # ---- the output ---------------------------------------------------------------------------------------------------
  def stage_output(self, d, gain, taper_k, theta_a):
    """From the demand to the slot: the gain, the end stop, the limit, the envelope, the change of units and sign, and the
    rate limit."""
    x = mul_shr(d, gain, 16)
    if (x > 0 and theta_a > 0) or (x < 0 and theta_a < 0):
      x = mul_shr(x, taper_k, 16)
    self._x = x = ssat(x, self._dlim)
    s_req = ssat(-self.mul_shr14_env(x, self.st("ginv")), C.S16_SYM)
    p = self.st("slot_consumed")
    s = rate_limit(s_req, p, self.st("rl_slot"))
    if self.fast_fall(p) or self.st("s_fall"):
      s = fall_fast(s, s_req, p, self.st("rl_rel_slot"))
    if s == s_req:
      self.set("s_fall", 0)
    self.set("sat_last", 1 if s != s_req else 0)
    if s != s_req:
      self.set_flag(C.ID_RL_ACTIVE)
    return s

  def mul_shr14_env(self, a, b):
    """a x b >> 14, the change to slot units, with the envelope on top: an outward torque is cut by the gain in env_w, but
    never faster than the rate limit takes the slot down. Leaves a mark in env_w when the torque was at the limit."""
    f = (self.st("env_w") ^ (0xFFFFFFFF if a < 0 else 0)) & 0xFFFFFFFF      # above Q16: not outward
    m = check(abs(a) * check(b, "u32"), "u32") >> C.SLOT_SHIFT
    self.set("env_w", 1 if f <= C.Q16 and 8 * abs(a) >= 7 * self.rd(C.STOCK_LIM, "s16") else 0)
    if f < C.Q16:
      p = self.st("slot_consumed")
      slowest = sub(p if a < 0 else -p, self.st("rl_slot"))
      m = min(m, max(check(m * f, "u32") >> 16, slowest))
    return -m if a < 0 else m

  def fast_fall(self, p):
    """The slot may fall at the release step instead of the normal rate: while stage_h holds the gain down, and while the
    slot is against a hand that helps. (And after a push against a stalled wheel, s_fall.)"""
    tm = self.rd(C.DRIVER_T, "s16")
    return self.st("gh") < C.Q16 or ((self.st("tcf") & 1) and ((tm > 0 and p < 0) or (tm < 0 and p > 0)))

  def track_check(self, theta_a, v_raw, s, gain, taper_k):
    """Does the wheel follow? tc_ctr goes up on every tick with an error above the band that nothing explains, and down
    inside the band. True at tc_n: end steering. This is what a wrong angle, a wrong motor sign or a broken loop runs into.

    Explained, and not counted: less than full gain, a helping hand, the end stop; a wheel that is on its way; the torque
    limit where a wheel can stall; a hand that leads the wheel past the reference while the output only holds the turn;
    and the ticks the rate limit needs to turn the output round. A hand that holds the wheel off widens the band, up to
    twice as wide, and from 1.5 Nm against the output the count stands still.
    A tick counts double when a large output pushes away from the reference, by more than the feed-forward does."""
    cal = self.cal
    e = sub(rtz(self.st("r_q8"), 8), theta_a)
    side = 1 if e > 0 else -1
    dlim, rate_limited = self._dlim, self.st("sat_last") == 1
    # the output toward the reference, output units x 1024; the slot has the opposite sign
    toward = mul(s, self.rd(C.G_ADDR, "s16")) * -side
    n = self.st("tc_ctr")
    tm, t_on = self.rd(C.DRIVER_T, "s16"), cal.s32("hands_t_on")
    hand_off = mul(tm, side)                            # above 0: the hand pushes away from the reference
    hand = hand_off > t_on
    band = self.interp_floor("tc_band_a", v_raw)
    wide = band
    if hand:
      full = max(cal.s32("h_lo") - t_on, 1)
      wide = add(band, udiv24(mul(band, min(hand_off - t_on, full)), full))
    if hand_off >= C.TC_HOLD_T and toward > 0:
      pass
    elif iabs(e) <= band or (hand and toward >= 0 and iabs(e) <= wide):
      n = max(n - 1, 0)
    else:
      coming = mul(-self.rd(C.MOTOR_W, "s16"), side) > C.TC_W
      at_limit = rate_limited or toward >= mul(C.TC_FRAC_Q8 * 4, dlim)
      stall = at_limit and (v_raw <= C.TC_V0 or mul(theta_a, side) >= self.interp_floor("tc_stall_a", v_raw))
      ff = mul(self._ffo * side, 1024)                  # the feed-forward toward the reference
      led = hand and ff <= toward < 0
      turning_round = rate_limited and toward < 0 and mul(self.st("d_pre"), side) > 0
      if not (gain < C.Q16 or self.st("tcf") & 1 or taper_k < C.Q16 or coming or stall or led or turning_round):
        wrong = not rate_limited and toward < -(dlim * 128) and toward < ff
        n = add(n, C.TC_KW if wrong else 1)
    self.set("tc_ctr", n)
    return n >= cal.s32("tc_n")

  # ---- the reports --------------------------------------------------------------------------------------------------
  def stage_telemetry(self, force=False):
    """Build a pair of frames every TX_FAST_PERIOD ticks, or now (force). The first two pairs after a pause carry counter
    0 and page IDENT; after them the counter runs 1..15 and the pages follow PAGE_CYCLE."""
    left, pend = self.st("tx_c3"), 0
    if left == 0 or force:
      restart = self.st("tx_restart")
      if restart:
        self.set("tx_restart", restart - 1)
        ctr, page = C.CTR_RESTART, C.PAGE_IDENT
        self.set("ctr_fast", ctr)
        self.set("ctr_slow", ctr)
        self.set("page_ix", 0)
      else:
        ctr = self.st("ctr_fast")
        ctr = 1 if ctr >= 15 else ctr + 1
        self.set("ctr_fast", ctr)
        self.set("ctr_slow", ctr)
        ix = self.st("page_ix") % len(C.PAGE_CYCLE)
        self.set("page_ix", (ix + 1) % len(C.PAGE_CYCLE))
        page = C.PAGE_CYCLE[ix]
      self.set("tx_fast", self.frame_fast(ctr))
      self.set("tx_slow", self.frame_slow(ctr, self.slow_page(ctr, page)))
      left, pend = C.TX_FAST_PERIOD, 3
    self.set("tx_c3", left - 1)
    self.set("tx_pending", pend)

  def tx_restart(self):
    """The frames stop here. The next pair goes out at once and starts anew."""
    self.set("tx_c3", 0)
    self.set("tx_restart", C.CTR_RESTART_FRAMES)
    self.set("page_ix", len(C.PAGE_CYCLE) - 1)

  def slow_page(self, ctr, page):
    """The page that goes out. The frame with counter 1, the first after a restart that isn't IDENT, carries SPEED, so
    that openpilot has the speed early."""
    en = self.v53e()
    if en & C.EN_T:
      first = 1 if ctr == C.CTR_RESTART else self.st("spd_first") if ctr == 1 else 0
      self.set("spd_first", first)
      if first and ctr == 1:
        page = C.PAGE_SPEED
    if en & C.EN_M and ctr == C.CTR_RESTART:
      self.set("tele_ix", 0)
    return page

  def armed_bit(self):
    """A DRIVE frame would be acted on now."""
    return (self.st("armed") == 1 and self.st("fault") == 0 and self.st("req_mode") in (C.MODE_STANDBY, C.MODE_DRIVE)
            and self.st("reason") != C.R_CAL_INVALID)

  def frame_fast(self, ctr):
    """Message 0x219: the angle the loop steers by (with the trim), the reference in 0.1 deg, the wheel's speed, flags
    and the reason."""
    theta = ssat(add(self.st("theta16"), rtz(self.st("trim_app"), 8)), C.S16_SYM)
    ref = ssat(rtz(self.st("r_q8"), 12), C.S16_SYM)
    rate = sat(rtz(-self.rd(C.MOTOR_W, "s16"), 2), -2047, 2047)
    reason = self.st("reason")
    flags = ((C.FB_RUNNING if reason == C.R_STEERING else 0) | (C.FB_REF_LATCHED if self.st("ref_latched") else 0)
             | (C.FB_ARMED if self.armed_bit() else 0) | (C.FB_FAULT if self.st("fault") else 0))
    b = struct.pack(">hh", theta, ref) + bytes([(rate >> 4) & 0xFF, ((rate & 0xF) << 4) | flags, (reason << 4) | ctr])
    return b + bytes([tx_checksum(C.ADDR_FB_FAST, b)])

  def frame_slow(self, ctr, page):
    """Message 0x6B3: four bytes that are always the same, three that depend on the page."""
    page, body = {
      C.PAGE_IDENT: self.page_ident, C.PAGE_LAW: self.page_law, C.PAGE_LOOP: self.page_loop,
      C.PAGE_MOTOR: self.page_motor, C.PAGE_TRIM: self.page_trim, C.PAGE_SPEED: self.page_speed,
    }[page]()
    b = bytes([(C.LAYOUT_VERSION << 4) | ctr, (page << 5) | (self.st("id_flags") & C.ID_BYTE1_MASK)])
    b += struct.pack(">h", self.st("slot_last")) + body
    return b + bytes([tx_checksum(C.ADDR_FB_SLOW, b)])

  def page_ident(self):
    return C.PAGE_IDENT, bytes([C.BUILD_ID]) + struct.pack(">H", self.cal.s32("cal_id") & 0xFFFF)

  def page_law(self):
    """The gain, whether the driver has taken over, how often the engage-seed routine has acted, the driver's torque."""
    gain = min(255, min(self.st("g_auth"), self.st("gl"), self.st("gh")) >> 8)
    drv = sat(rtz(mul(-self.rd(C.DRIVER_T, "s16"), 10), 8), -127, 127)
    return C.PAGE_LAW, struct.pack(">BBb", gain, (self.st("law_latched") << 7) | (self.seed_count() & 0x7F), drv)

  def seed_count(self):
    """The low byte of the engage-seed routine's count, 0 if its block is not intact."""
    base = C.SEED_BASE + C.SEED_FIELDS["count"][0]
    v, c = self.rd(base, "u16"), self.rd(base + 2, "u16")
    return v & 0xFF if self.rd(C.SEED_BASE, "u32") == C.SEED_MAGIC and v ^ c == 0xFFFF else 0

  def page_loop(self):
    """The integrator and the demand, 12 bits each."""
    i12, d12 = ssat(rtz(self.st("i_q16"), 16), 2047), ssat(self.st("d_pre"), 2047)
    return C.PAGE_LOOP, (((i12 & 0xFFF) << 12) | (d12 & 0xFFF)).to_bytes(3, "big")

  def page_motor(self):
    """The motor command and flags."""
    running = self.st("steering") and not self.st("law_latched")
    against = running and self.st("h_ctr") > self.cal.s32("h_n")
    b6 = (1 if self.st("id_flags") & C.ID_SHAPER_CLAMP else 0) | self.st("hands") << 1 | (8 if against else 0)
    b6 |= 64 if running and self.st("tcf") & 1 else 0
    if self.v53e() & C.EN_T:            # bit 4 SET_BAD, 5 FINE_BAD, 7 LIMP
      f = self.st("v53f")
      b6 |= (f & (C.V53F_SET_BAD | C.V53F_FINE_BAD)) << 1 | (f & C.V53F_LIMP) << 2
    return C.PAGE_MOTOR, struct.pack(">hB", self.rd(C.MOTOR_CMD, "s16"), b6)

  def page_trim(self):
    """The trim, in 1/4096 deg, the assist set and the flags of stage_v53. Its eight sub-pages follow each other: two of
    them go out as page LIMIT, and one carries the pass timer instead of the trim."""
    b6 = self.st("trim_learn") & 1
    trim = struct.pack(">h", ssat(rtz(self.st("trim_q16"), 8), C.TRIM_MAX >> 8))
    en = self.v53e()
    if not en & C.EN_T:
      return C.PAGE_TRIM, trim + bytes([b6])
    b6 |= (self.st("v53f") & 7) << 5
    k = 1
    if en & C.EN_M:
      k = self.st("tele_ix") & 7
      self.set("tele_ix", (k + 1) & 7)
      if k in C.LIMIT_SUBPAGES:
        return self.page_limit()
    if k == 7:
      passed = (self.rd(C.TCNT_1, "u16") - self.rd(C.TICK_T0, "u16")) & 0xFFFF
      return C.PAGE_TRIM, struct.pack(">HB", passed, b6 | C.MEAS_PASS << 1)
    return C.PAGE_TRIM, trim + bytes([(b6 | self.st("set_id") << 1) & 0xFF])

  def page_limit(self):
    """The assist set, the envelope's slope, and what the raised limit did since the last such page. There are only two
    bits for the release step, so the slow step (REL_X_SLOW, 4) reads as 0 here."""
    f = self.st("v6f")
    b6 = ((f & C.V6F_RAISED) | (2 if self.st("c6_ok") == 1 else 0) | ((f & (C.V6F_ZONE | C.V6F_TWIN)) << 1)
          | ((self.st("rel_x") & 3) << 4) | (self.rate_bit() << 6) | (self.st("rl_hi") & 0x80))
    self.set("v6f", f & (C.V6F_RAISED | C.V6F_ON))
    return C.PAGE_LIMIT, bytes([self.st("set_id") & 0xFF, min(self.st("env_k") >> 2, 255), b6 & 0xFF])

  def rate_bit(self):
    """1 if the wheel turns more than 1.5 times as fast as the reference may."""
    v = self.speed() if self._v6_vraw is None else self._v6_vraw
    limit = ((self.cal.u16("rate_row", v) * C.RATE_K_Q16) >> 16) + C.RATE_OFF
    return 1 if iabs(self.rd(C.MOTOR_W, "s16")) > limit else 0

  def page_speed(self):
    """Is the speed trusted, is it stock's substitute, the received speed, the speed in use; and the warning."""
    bad = 1 if self.rd(C.SPEED_BAD, "u8") != 0 else 0
    tgt = sat(self.rd(C.SPEED_TARGET, "s16"), 0, C.SPEED_MAX_RAW)
    subst = 1 if bad and tgt == C.SPEED_SUBST_RAW else 0
    w = (bad << 23) | (subst << 22) | (tgt << 10) | self.speed()
    if self.v53e() & C.EN_T and self.st("warn") < 0:
      w |= 1 << 21
    return C.PAGE_SPEED, w.to_bytes(3, "big")

  def tx_send(self, refuse=()):
    """Hand the frames to stock's can_transmit, 0x219 first. refuse: the handles it refuses (bus off, mailbox busy); a
    refused frame is lost. Returns the stock cells written, the handles sent and the handles refused."""
    m = self.mem
    m.writes = []
    m.recording = True
    sent, refused = [], []
    for bit, h, field in ((1, C.TX_HANDLE_FAST, "tx_fast"), (2, C.TX_HANDLE_SLOW, "tx_slow")):
      if self.st("tx_pending") & bit:
        m.wr_bytes(C.TX_BUF[h], self.st_bytes(field))
        if h in refuse:
          refused.append(h)
          if h == C.TX_HANDLE_FAST and self.tx_hand_back():
            break
        else:
          m.wr(C.TX_PEND[h], "u16", h)
          sent.append(h)
    m.recording = False
    w = [(a, n) for a, n in m.writes if not C.STATE_BASE <= a < C.STATE_BASE + C.STATE_SIZE]
    return w, sent, refused

  def tx_hand_back(self):
    """0x219 was refused because its last frame is still in the mailbox: give the counter and the page back, so that the
    next pair carries them. openpilot then sees a late pair and not a missing one. Not for a pair with counter 0."""
    c = self.st_bytes("tx_fast")[6] & 0xF
    if c == C.CTR_RESTART or self.mem.rd(C.TX_PEND[C.TX_HANDLE_FAST], "u16") != C.TX_HANDLE_FAST:
      return False
    p = 15 if c == 1 else c - 1
    self.set("ctr_fast", p)
    self.set("ctr_slow", p)
    self.set("page_ix", (self.st("page_ix") - 1) % len(C.PAGE_CYCLE))
    return True

  # ---- after the tick: check what was written -----------------------------------------------------------------------
  def write_permit(self):
    """The last step of every call (write_permit_v6 in the C code): the checks of dead_cells, then the permit for the
    engage-seed routine, a word and its complement."""
    self.dead_cells()
    p = C.SEED_PERMIT_YES if self.permit_now() else 0
    self.set("permit", p)
    self.set("permit_cmp", ~p & 0xFFFF)

  def permit_now(self):
    """The routine may shorten the engage delay only if the controller could steer after it: a sound calibration, no fault
    now or at any time during this call, and a latched reference."""
    return (self.st("magic") == C.STATE_MAGIC and self.st("cal_state") == 1 and not self._fault_seen
            and self.st("fault") == 0 and self.st("ref_latched") == 1
            and self.st("reason") not in (C.R_CAL_INVALID, C.R_STATE_FAULT))

  def dead_cells(self):
    """Do the RAM cells on the way to the motor still work? The slot and stock's request and damping terms are written
    inverted, read back and restored. In angle mode the output check runs as well, and stock's own request must have
    faded out; in stock mode the camera's request is held to stock's limit. The second bad result within WRONG_WIN calls
    sets the fault bit of stock's own LKAS monitor: LKAS off, power assist on.
    Here mem.dead, a set of addresses, names the cells that don't take the inverted value."""
    m = self.mem
    slot, damp, request = (m.rd(a, "s16") for a in (C.SLOT, C.DAMP_CELL, C.RQ_CELL))
    for cell, x in ((C.SLOT, slot), (C.DAMP_CELL, damp), (C.RQ_CELL, request)):
      m.wr(cell, "s16", x)
    bad = bool(set(getattr(m, "dead", ())) & {C.SLOT, C.DAMP_CELL, C.RQ_CELL})
    memory = self.st("fp_b") & 0xFFFFFFFF
    self.set("fp_b", out_pair(slot))
    if self.st("mode_class") == 1:
      self.output_check(slot, memory)
      n = self.st("rq_n")
      if n < C.RQ_ARM:
        self.set("rq_n", n + 1)
      elif iabs(request) > C.RQ_LIM or iabs(damp) > C.RQ_LIM:
        bad = True
    else:
      self.set("rq_n", 0)
      self.set("ow_n", 0)
      self.stock_request_limit(slot, damp, request)
    n = self.st("rb_n")
    if bad and n:
      m.wr(C.FADE_GAIN, "s16", 0)
      m.wr(C.FAULT_WORD, "u16", m.rd(C.FAULT_WORD, "u16") | C.FAULT_LKAS)
    self.set("rb_n", C.WRONG_WIN if bad else n - (n != 0))

  def output_check(self, slot, memory):
    """Is the slot in RAM one that this tick may have? Pushing with the demand it may be as large as the demand, the limit
    and the gains allow, or as large as before less one release step; pushing against it, it must have come nearer to 0 by
    that step. While not steering, any slot the law did not write is wrong too. The first wrong slot while steering is
    noted. On the second within WRONG_WIN ticks steering ends with reason SLEW, and the slot is put one release step below
    the last right one."""
    m = self.mem
    last, law, tag = s16(memory >> 16), self.st("slot_consumed"), (memory >> 16) ^ (memory & 0xFFFF)
    by_law = slot == law
    if tag not in (0, 0xFFFF):          # a damaged memory counts as 0
      last = 0
    g, demand, steering = m.rd(C.G_ADDR, "s16"), self.st("d_pre"), self.st("steering")
    side = -1 if demand > 0 else 1      # the sign of a slot that follows the demand
    now, before, step = side * slot * g, side * last * g, C.MON_LIM - 2 * g
    room = 0
    if steering:
      word, lim = m.rd(C.STOCK_LIM, "s16"), self.st("lim6")
      under = 1 <= word < lim           # stock's limit is under ours: possible for one tick only, as the speed changes
      if under and self.st("lo6") & 1:
        lim = word
      self.set("lo6", int(under))
      room = (min(abs(demand), lim) * min(self.st("g_auth"), self.st("gl"), self.st("gh")) >> 16) * 1024
    wrong = now > max(room, before - step) if now >= 0 else now < before + step
    if by_law and tag:                  # the slot before was not the law's: no measure for this one
      wrong = False
    if not steering and not by_law:
      wrong = True
    keep, left = out_pair(slot, by_law), self.st("ow_n")
    if wrong and steering and not left:
      left = C.WRONG_WIN + 1
      keep = out_pair(last, by_law)     # the slot before stays the measure
    elif wrong:
      rr = max(1, self.st("rl_rel_slot"))
      right = law if steering and not by_law else max(0, last - rr) if last > 0 else min(0, last + rr)
      if steering:
        self.set("fault", C.R_SLEW)
        self.set("armed", 0)
        self.set("steering", 0)
        self.set("v6f", self.st("v6f") | C.V6F_OUT)
      m.wr(C.SLOT, "s16", right)
      self.set("slot_consumed", right)
      self.set("mon_slot", right)
      keep = out_pair(right, by_law)
    self.set("fp_b", keep)
    self.set("ow_n", left - (left != 0))

  def stock_request_limit(self, slot, damp, request):
    """Stock mode in an image with the raised table: hold the camera's request to stock's own limit, so that the sum of
    the three terms is never above it. The request is only ever moved nearer to 0."""
    m = self.mem
    v, g = m.rd(C.SPEED, "s16"), (m.rd(C.G_ADDR, "s16") * m.rd(C.FADE_GAIN, "s16")) >> 10
    if m.rd(C.ROM_LIM_KNOT, "u16") > C.STK_FLOOR and v < C.FAC_V1 and g >= C.FAC_G_MIN:
      past = max(v, C.FAC_VL) - C.FAC_V0
      lim = max(C.FAC_T0 - (past * (C.FAC_KL if past < 0 else C.FAC_K) >> 6), C.STK_FLOOR)
      room = (lim << 10) // g
      m.wr(C.RQ_CELL, "s16", sat(request, min(-room - slot - damp, 0), max(room - slot - damp, 0)))


def rate_limit(s_req, s_prev, rl):
  """At most rl away from the last slot."""
  return sat(s_req, sub(s_prev, rl), add(s_prev, rl))


def fall_fast(s, s_req, p, rr):
  """The rate-limited slot s, or a lower one if the request is nearer to 0 than the last slot p: up to rr per tick, not
  past the request and not past 0."""
  if p > 0 and s_req < p:
    return min(s, max(p - rr, s_req, 0))
  if p < 0 and s_req > p:
    return max(s, min(p + rr, s_req, 0))
  return s
