"""WP3: integer reference of the KSD5 angle cave, revision 2.5, wire protocol M1, telemetry layout 4.
Revision 2.6.0 (R8 loop law, ERRATA "Revision 2.6.0" K1; BUILD 0x0C, CAL_VERSION 7).
Revision 2.6.1 (kv target-rate feed-forward, ERRATA "Revision 2.6.1" L1; BUILD 0x0C kept, CAL_VERSION 8).
Revision 2.6.2 (finite w_op filter and the kv term in the ffcap_le_auth cross rule, ERRATA "Revision 2.6.2" M1 / M2;
BUILD 0x0C and CAL_VERSION 8 kept, calibration block unchanged).
Revision 2.6.3 (the feed-forward clamp to A(v), ERRATA "Revision 2.6.3" N2; BUILD 0x0C and CAL_VERSION 8 kept,
calibration block unchanged).
Revision 2.6.4 phase 1 (ERRATA "Revision 2.6.4" P1-P3; BUILD 0x0C and CAL_VERSION 8 kept, calibration layout unchanged):
the rate limits capped by code constants in g_ok (P1), the slew monitor in write_slot with its own words mon_slot /
mon_cmp and reason 14 (P2), tighter calibration bounds (P1, P3).

Revision 2.5: this file is the MAIN cave only. The engage-seed routine (second hook, literal 0x48C00) is a separate
model, engage_seed.py, with its own tick, snapshot and write list; it shares no writable word with this one. This
cave writes the seed permit pair (state block "permit" / "permit_cmp") at the end of every call and reads the seed
routine's count pair (for page TBAR byte 6); neither feeds control.

One call of AngleRef.tick(inputs) is one call of the cave from the hook at 0x49044 (lkas_step, main loop, 4 ms), made
only on ticks where lkas_step takes the output path (previous tick in state 6, or fade/buzz active) [read 0x48AEC].
The cave runs after the jsr delay slot at 0x49046 and before lkas_output 0x4A43A, which then reads the slot 0xFFF85094
and the fade gain 0xFFF85056.

Arithmetic is the firmware's: C on a 32-bit SH-2A, no division, no floats.
- Every value has a declared width; check() raises WidthError when one is exceeded. A WidthError is a spec bug.
- Right shifts of signed values round toward zero (rtz), like lkas_output's own q10 (0x4A494-0x4A4A4) [read];
  in C: (x < 0) ? -((-x) >> n) : (x >> n), with x > INT32_MIN guaranteed by the saturations before it.
- Products that can exceed 32 bits use a 64-bit intermediate (dmuls.l, MACH:MACL) and are saturated to s32 after
  the shift (mul_shr). All other products are 32x32->32 (muls.l / mul.l) and are proven in range by check().
- Every saturation of a signed quantity is symmetric (+-max), so the control path is odd-symmetric.

Input sampling (revision 2.1): every stock input is read ONCE, at cave entry, into a snapshot (SNAPSHOT below, the
firmware's struct tick_in), and the tick uses only that sample. Stock RAM is not constant during a cave call: an
interrupt rewrites 0xFFF8406A between cave entry and a later read on a few calls per thousand [emulated, WP6 7.1];
ISRs rewrite 0xFFF8406A and 0xFFF8434C between entry and the read on 14-25 calls per emulated run (firmware REPORT
7.1). The reference consumes this single entry snapshot and nothing else: the firmware must do the same.
Widths and signs: each word is read at its declared width. Stock loads several u8 flags (and u16 0xFFF8A0B0,
0xFFF81048, 0xFFF842D4) with sign-extending moves; the cave only bit-tests or compares the u8 flags against small
constants and uses 0xFFF842D4 only as != 0, so the sign extension never changes a decision (firmware REPORT 6.4).
Inside fw_tick, rd() of any address outside the state block returns the snapshot value, and an address not in the
snapshot raises (a spec bug).

Stock RAM is read and written only through Mem (big-endian). The cave's own state lives in Mem too, in the block at
consts.STATE_BASE, so "nothing outside the block" and "no state survives a magic mismatch" are testable on bytes.
"""
import struct

import consts as C


class SpecError(Exception):
  """A spec-internal invariant broken (a derivation the model relies on did not hold)."""


class WidthError(Exception):
  pass


S32_MIN, S32_MAX = -(1 << 31), (1 << 31) - 1
RANGES = {"u8": (0, 0xFF), "s8": (-128, 127), "u16": (0, 0xFFFF), "s16": (-32768, 32767),
          "u32": (0, 0xFFFFFFFF), "s32": (S32_MIN, S32_MAX), "s64": (-(1 << 63), (1 << 63) - 1)}
FMT = {"u8": ">B", "s8": ">b", "u16": ">H", "s16": ">h", "u32": ">I", "s32": ">i"}
SIZE = {"u8": 1, "s8": 1, "u16": 2, "s16": 2, "u32": 4, "s32": 4, "b8": 8}


def check(x, kind):
  lo, hi = RANGES[kind]
  if not lo <= x <= hi:
    raise WidthError(f"{x} exceeds {kind}")
  return x


def sat(x, lo, hi):
  return lo if x < lo else hi if x > hi else x


def ssat(x, m):
  """Symmetric saturation to +-m."""
  return sat(x, -m, m)


def rtz(x, n):
  """Signed shift right by n, rounding toward zero."""
  return -((-x) >> n) if x < 0 else x >> n


def add(a, b, kind="s32"):
  return check(a + b, kind)


def sub(a, b, kind="s32"):
  return check(a - b, kind)


def mul(a, b, kind="s32"):
  """32x32->32 product that must not overflow."""
  check(a, "s32")
  check(b, "s32")
  return check(a * b, kind)


def mul_shr(a, b, n):
  """64-bit product, rtz shift by n, saturated to s32."""
  check(a, "s32")
  check(b, "s32")
  p = check(a * b, "s64")
  return sat(rtz(p, n), -S32_MAX, S32_MAX)


def iabs(x, m=S32_MAX):
  """|x| saturated to m (|INT_MIN| does not exist)."""
  return min(-x if x < 0 else x, m)



def udiv24(n, d):
  """floor(n / d) for 0 <= n < 2^24, 1 <= d <= 2^24 (the cave's udiv24, restoring shift-subtract)."""
  assert 0 <= n < C.UDIV24_MAX and 1 <= d <= C.UDIV24_MAX, (n, d)
  return n // d


def recip24(g):
  """GINV = floor(2^24 / g) by 25-step restoring shift-subtract (what the firmware does; no divide unit used).
  g in 1..32767."""
  check(g, "s16")
  assert g > 0
  num, q, rem = 1 << C.GINV_SHIFT, 0, 0
  for bit in range(C.GINV_SHIFT, -1, -1):
    rem = (rem << 1) | ((num >> bit) & 1)
    q <<= 1
    if rem >= g:
      rem -= g
      q |= 1
  return check(q, "s32")


# ---------------------------------------------------------------------------------------------------------------------
class Mem:
  """Byte-addressed big-endian memory. Records every write the cave makes (addr, size)."""

  def __init__(self):
    self.b = {}
    self.writes = []
    self.recording = False

  def rd(self, addr, kind):
    n = SIZE[kind]
    raw = bytes(self.b.get(addr + i, 0) for i in range(n))
    return struct.unpack(FMT[kind], raw)[0]

  def wr(self, addr, kind, val):
    check(val, kind)
    raw = struct.pack(FMT[kind], val)
    for i, x in enumerate(raw):
      self.b[addr + i] = x
    if self.recording:
      self.writes.append((addr, len(raw)))

  def rd_bytes(self, addr, n):
    return bytes(self.b.get(addr + i, 0) for i in range(n))

  def wr_bytes(self, addr, data):
    for i, x in enumerate(data):
      self.b[addr + i] = x
    if self.recording:
      self.writes.append((addr, len(data)))


# ---------------------------------------------------------------------------------------------------------------------
# 0x243 helpers (the stock parse is modelled so the harness can feed raw frames)
def checksum_243(ctr, req, b2, p7, p8, pa, pc, p13):
  """Checksum as computed at 0x48342-0x483C2 [read]; matches 14795 sent and 546 received logged frames [fitted]."""
  s = (b2 + (req >> 8) + ctr + req + (((p7 & 3) << 4) | (p8 >> 8)) + p8 + (pa >> 6)
       + (((pa & 0x3F) << 2) | (pc & 3)) + (p13 & 1))
  return (~s) & 0xFF


def parse_243(data):
  """Field extraction of cam243_parse 0x481C6 [read]."""
  b = data
  return {"ctr": b[0] >> 4, "req": ((b[0] & 0xF) << 8) | b[1], "b2": b[2], "p4": b[2] >> 6, "p5": (b[2] >> 3) & 7,
          "p6": b[2] & 7, "p7": b[3] >> 6, "p8": ((b[3] & 0x3F) << 6) | (b[4] >> 2),
          "pa": ((b[4] & 3) << 10) | (b[5] << 2) | (b[6] >> 6), "pc": (b[6] >> 4) & 3, "p13": (b[6] >> 3) & 1,
          "chk": b[7]}


def frame_checksum(data):
  f = parse_243(data)
  return checksum_243(f["ctr"], f["req"], f["b2"], f["p7"], f["p8"], f["pa"], f["pc"], f["p13"])


def build_243(ctr, req, b2=0, p7=0, p8=0x800, pa=0x800, pc=0, p13=0, chk=None):
  b = bytearray(8)
  b[0] = ((ctr & 0xF) << 4) | ((req >> 8) & 0xF)
  b[1] = req & 0xFF
  b[2] = b2 & 0xFF
  b[3] = ((p7 & 3) << 6) | ((p8 >> 6) & 0x3F)
  b[4] = ((p8 & 0x3F) << 2) | ((pa >> 10) & 3)
  b[5] = (pa >> 2) & 0xFF
  b[6] = ((pa & 3) << 6) | ((pc & 3) << 4) | ((p13 & 1) << 3)
  b[7] = checksum_243(ctr & 0xF, req, b2, p7, p8, pa, pc, p13) if chk is None else chk
  return bytes(b)


def angle_frame(ctr, mode, target, reserved=0, marker=C.MARKER, req=C.REQ_ZERO, pc=0, chk=None):
  """An M1 angle frame. target in 0.1 deg (signed 14 bit), mode 1 STANDBY / 2 DRIVE."""
  t = target & 0x3FFF
  p8 = ((marker & 0xF) << 8) | ((mode & 3) << 6) | ((reserved & 0xF) << 2) | (t >> 12)
  return build_243(ctr, req, p8=p8, pa=t & 0xFFF, pc=pc, chk=chk)


def torque_frame(ctr, req):
  """Today's openpilot torque frame: P+8 = P+0xA = 0x800 (BIT_1 set, STEERING_ANGLE 2048)."""
  return build_243(ctr, req)


def stock_parse_into(mem, data):
  """Model of what cam243_parse leaves in P for one tick. data None = no frame this tick [read 0x481C6, 0x216BC].
  Fields are stored before any check; 0x40 checksum flag updated only on a new frame; 0x80 repeat flag compares
  with the previous counter; rx 0x40 cleared on no-frame ticks."""
  rx = mem.rd(C.P_RX, "u8")
  if data is None:
    mem.wr(C.P_RX, "u8", (rx & ~C.P_RX_NEW & 0xFF) | 0x20)
    return
  f = parse_243(data)
  prev = mem.rd(C.P_CTR, "u8")
  mem.wr(C.P_PREV_CTR, "u8", prev)
  mem.wr(C.P_CTR, "u8", f["ctr"])
  mem.wr(C.P_REQ, "u16", f["req"])
  mem.wr(C.P_B2, "u8", f["p4"])
  mem.wr(C.P_B2 + 1, "u8", f["p5"])
  mem.wr(C.P_B2 + 2, "u8", f["p6"])
  mem.wr(C.P_P7, "u8", f["p7"])
  mem.wr(C.P_P8, "u16", f["p8"])
  mem.wr(C.P_PA, "u16", f["pa"])
  mem.wr(C.P_PC, "u8", f["pc"])
  mem.wr(C.P_P13, "u8", f["p13"])
  mem.wr(C.P_CHK, "u8", f["chk"])
  err = mem.rd(C.P_ERR, "u8") & ~(C.P_ERR_CHECKSUM | C.P_ERR_CTR_REPEAT) & 0xFF
  if frame_checksum(data) != f["chk"]:
    err |= C.P_ERR_CHECKSUM
  if (rx & 0x20) and f["ctr"] == prev:
    err |= C.P_ERR_CTR_REPEAT
  mem.wr(C.P_ERR, "u8", err)
  mem.wr(C.P_RX, "u8", rx | 0xC0 | 0x20)


# ---------------------------------------------------------------------------------------------------------------------
class Cal:
  """Calibration block as the firmware reads it: from flash on every use, never copied to RAM. Big-endian, verified
  once per magic-init (flash does not change under a running image). The only calibration-derived RAM values are the
  G-derived ones (GINV cached; rl_slot / rl_rel_slot recomputed every tick)."""

  def __init__(self, blob):
    self.blob = bytearray(blob)     # bytearray so a test can corrupt "flash" under a running cave (red-team finding 4)

  def ok(self):
    if len(self.blob) < C.CAL_LENGTH:
      return False
    if self.s32("magic") != C.CAL_MAGIC or self.s32("version") != C.CAL_VERSION or self.s32("length") != C.CAL_LENGTH:
      return False
    s = sum(struct.unpack(f">{C.CAL_LENGTH // 2}H", bytes(self.blob[:C.CAL_LENGTH]))) & 0xFFFF
    return s == 0 and self.ranges_ok() and self.cross_ok()

  CROSS_RULES = None                # None = consts.CROSS_RULES at the call (2.7: it follows set_rev27); negative controls set a subset

  def cross_ok(self):
    """Revision 2.5.2 (N1): consts.cross_field_fail on this block, after ranges_ok (so every word is inside its single
    range and the products below stay inside 64 bits). Init only (magic init); flash does not change under the
    image."""
    return not C.CROSS_ON or C.cross_field_fail(self.get, self.CROSS_RULES) is None   # rules None -> C.CROSS_RULES

  def get(self, name, i=0):
    return self.u16(name, i) if C.CAL_OFFSETS[name][1] == "u16" else self.s32(name, i)

  # Revision 2.5: the range check split into single words (rotation and checks before use).
  _BOUNDS = None

  @classmethod
  def bounds(cls):
    """{name: (lo, hi, count)} from consts.fw_range_table() (lo/hi None = d_max-relative)."""
    key = (C.CAL_VERSION, C.CAL_LENGTH)
    if cls._BOUNDS is None or cls._BOUNDS[0] != key:
      cls._BOUNDS = (key, {name: (lo, hi, n) for name, n, lo, hi in C.fw_range_table()},
                     [(name, i) for name, n, _, _ in C.fw_range_table() for i in range(n)])
    return cls._BOUNDS[1]

  @classmethod
  def range_words(cls):
    """Every word of fw_range_table() in table order: the rotating check's index space (126 words)."""
    cls.bounds()
    return cls._BOUNDS[2]

  def word_ok(self, name, i):
    """One word inside its range; d_max-relative bounds use this block's d_max (which must itself pass first: a
    corrupt d_max gives False for every d_max-relative word)."""
    lo, hi, n = self.bounds()[name]
    if not 0 <= i < n:
      return False
    if lo is None or hi is None:
      d_max = self.s32("d_max")
      if not 1 <= d_max <= C.STOCK_OUT_CLAMP:
        return False
      lo_v = lo if lo is not None else (1 if name == "auth_d" else 0)
      hi_v = hi if hi is not None else (d_max << 16 if name == "i_max_q16" else d_max)
    else:
      lo_v, hi_v = lo, hi
    v = self.u16(name, i) if C.CAL_OFFSETS[name][1] == "u16" else self.s32(name, i)
    return lo_v <= v <= hi_v

  def words_ok(self, name):
    return all(self.word_ok(name, i) for i in range(self.bounds()[name][2]))

  def ranges_ok(self):
    """Revision 2.4: every word in consts.fw_range_table() inside its bounds (d_max-relative bounds use this block's
    d_max, itself checked first). Revision 2.5: seed_n (u16) in 25..750 and seed_n_cmp its one's complement."""
    d_max = self.s32("d_max")
    if not 1 <= d_max <= C.STOCK_OUT_CLAMP:
      return False
    for name, n, lo, hi in C.fw_range_table():
      lo_v = lo if lo is not None else 0
      hi_v = hi if hi is not None else (d_max << 16 if name == "i_max_q16" else d_max)
      if name == "auth_d" and lo is None:
        lo_v = 1
      rd = self.u16 if C.CAL_OFFSETS[name][1] == "u16" else self.s32
      for i in range(n):
        if not lo_v <= rd(name, i) <= hi_v:
          return False
    if "seed_n" in C.CAL_OFFSETS and self.u16("seed_n", 0) ^ self.u16("seed_n_cmp", 0) != 0xFFFF:
      return False
    return True

  def halfword_sum(self, ix, n):
    """u16 sum of halfwords ix .. ix+n-1 of the block (the rolling re-check)."""
    return sum(struct.unpack_from(f">{n}H", self.blob, 2 * ix))

  def s32(self, name, i=0):
    off, kind, n = C.CAL_OFFSETS[name]
    assert kind == "s32" and i < n
    return struct.unpack_from(">i", self.blob, off + 4 * i)[0]

  def u16(self, name, i):
    off, kind, n = C.CAL_OFFSETS[name]
    assert kind == "u16" and 0 <= i < n
    return struct.unpack_from(">H", self.blob, off + 2 * i)[0]


# ---------------------------------------------------------------------------------------------------------------------
INPUT_ADDR = {
  "lk_state": (C.LK_STATE, "u8"), "lk_torque_on": (C.LK_TORQUE_ON, "u8"), "variant": (C.LK_VARIANT, "u8"),
  "fault_word": (C.FAULT_WORD, "u16"), "speed_raw": (C.SPEED, "s16"), "m_rel": (C.M_REL, "s16"),
  "m_abs": (C.M_ABS, "s16"), "sas16": (C.SAS, "s16"), "sas_invalid": (C.SAS_INVALID, "u8"),
  "motor_w": (C.MOTOR_W, "s16"), "drv_raw": (C.DRIVER_T, "s16"), "G": (C.G_ADDR, "s16"),
  "fade_state": (C.FADE_STATE, "u8"), "buzz": (C.BUZZ_FLAG, "u8"), "fade_gain": (C.FADE_GAIN, "s16"), "fade_integ": (C.FADE_INTEG, "s32"),
  "slot_entry": (C.SLOT, "s16"), "stock_lim": (C.STOCK_LIM, "s16"), "motor_cmd": (C.MOTOR_CMD, "s16"),
  "speed_target": (C.SPEED_TARGET, "s16"), "speed_bad": (C.SPEED_BAD, "u8"),
  "stk_ovr": (C.STOCK_OVR_CNT, "u16"),     # round 4: forces stock's exit counter; absent = the harness models it
  # revision 2.5.4: can_transmit's pending halfwords as the transmit step finds them (harness input; 0xFFFF = free)
  "tx_pend_fast": (C.TX_PEND[C.TX_HANDLE_FAST], "u16"), "tx_pend_slow": (C.TX_PEND[C.TX_HANDLE_SLOW], "u16"),
}


# Every stock word the cave reads, in the order of the firmware's struct tick_in (cave/cave.h). read once per tick.
SNAPSHOT = (
  (C.P_RX, "u8"), (C.P_ERR, "u8"), (C.P_CTR, "u8"), (C.P_PC, "u8"), (C.P_REQ, "u16"), (C.P_P8, "u16"), (C.P_PA, "u16"),
  (C.LK_STATE, "u8"), (C.LK_TORQUE_ON, "u8"), (C.LK_VARIANT, "u8"), (C.SAS_INVALID, "u8"), (C.FAULT_WORD, "u16"),
  (C.ABS_OK_W, "u16"), (C.ABS_OK_B, "u8"), (C.ABS_BAD_B, "u8"), (C.FADE_STATE, "u8"), (C.BUZZ_FLAG, "u8"),
  (C.SPEED, "s16"), (C.M_REL, "s16"), (C.M_ABS, "s16"), (C.SAS, "s16"), (C.MOTOR_W, "s16"), (C.DRIVER_T, "s16"),
  (C.G_ADDR, "s16"), (C.SLOT, "s16"), (C.STOCK_LIM, "s16"), (C.MOTOR_CMD, "s16"),
  (C.SPEED_TARGET, "s16"), (C.SPEED_BAD, "u8"),          # revision 2.2
  (C.TICK_T0, "u16"), (C.TICK_C50, "u16"), (C.FADE_GAIN, "s16"), (C.CRC_PTR_B, "u32"),   # rev 2.4: gap detector
  (C.SEED_BASE, "u32"), (C.SEED_BASE + C.SEED_FIELDS["count"][0], "u16"),                 # rev 2.5: seed count,
  (C.SEED_BASE + C.SEED_FIELDS["count"][0] + 2, "u16"),                                   # telemetry only
  (C.STOCK_OVR_CNT, "u16"),                                                               # rev 2.7 round 4: stock's exit counter
)


def default_inputs():
  return {"frame": None, "lk_state": 6, "lk_torque_on": 1, "variant": 2, "fault_word": 0, "speed_raw": 120,
          "m_rel": 0, "m_abs": 0, "abs_ok": True, "sas16": 0, "sas_invalid": 0, "motor_w": 0, "drv_raw": 0,
          "G": 344, "fade_state": 2, "buzz": 0, "fade_gain": 0x400, "fade_integ": 0x2000000, "slot_entry": 0,
          "motor_cmd": 0, "speed_bad": 0}
# Not in default_inputs: "speed_target" (0xFFF8A13A). Unless an input sets it, the harness writes it equal to
# "speed_raw" (no slew in progress, no substitute).
# Not in default_inputs: "stock_lim" (0xFFF8504E). The harness models its stock writer instead: init writes 0x6BC,
# every called tick lkas_output writes stock_limit(speed) after the cave, every skipped tick lkas_reset_ctrl writes 0x6BC.
# An input dict may still set it to force the value the cave reads.


# |r_q8| bound for the state check: r is pinned to the wheel when not steering and by the law (theta_a = theta16 x 10,
# |theta16| = |m_rel - ref_m16| <= 3 x 2^15, width_proof.THETA16), and clamped to the clamp row while steering. Sound
# (never trips on a reachable state), weak: a flip of bits 0..29 stays below it (red-team flip_rq8_b20); the shaper's
# hard stop then puts r back inside the clamp on the next steering tick, so the reference cannot leave the clamp.
R_Q8_BOUND = 3 * (1 << 15) * C.A_PER_M16 * C.Q8
REF_M16_BOUND = 2 * (1 << 15)   # |m_rel - m_abs| of two s16 words; revision 2.5.1 D2 checks it before every use


# Revision 2.4 D: the flag words hold 0 or 1, the latched fault one of the latching reasons (or 0).
STATE_BOOLS = ("mode_class", "armed", "steering", "law_latched", "ref_latched")
STATE_FAULTS = (0, C.R_PROTOCOL, C.R_STALE, C.R_JUMP, C.R_ANGLE_MISMATCH, C.R_SLEW, C.R_TRACK_FAULT)   # 2.6.4: R_SLEW; 2.8: R_TRACK_FAULT


class AngleRef:
  """tick(inputs) -> outputs. inputs: dict as default_inputs(); 'frame' is the raw 0x243 payload seen this tick or
  None. The harness writes the inputs into Mem (stock's side), then runs the cave tick on Mem (the firmware's side)."""

  def __init__(self, cal_blob=None, mem=None):
    self.cal = Cal(cal_blob if cal_blob is not None else C.serialise_cal())
    self.mem = mem or Mem()
    self._snap = None
    self._main_tick = 0                 # harness: main-loop ticks so far (called or not), for the stock tick words
    self._t0 = 0
    self.mem.wr(C.STOCK_LIM, "s16", C.STOCK_LIM_RESET)      # init 0x48530 at 0x486B6 [read]

  # ---- harness side -------------------------------------------------------------------------------------------------
  def load_inputs(self, inp):
    m = self.mem
    m.recording = False
    self._sk_slot = m.rd(C.SLOT, "s16")      # harness (stock_override_model): the slot the previous tick left
    # Revision 2.4: the main loop's tick words, written by FUN_3c54a every main tick whether or not the cave is called.
    # tick_dt = this tick's start minus the previous tick's (>= 5000 counts; default nominal). tick_t0 / tick_c50 force
    # the words (attacks).
    if self._main_tick > 0:
      self._t0 = (self._t0 + inp.get("tick_dt", C.TICK_CNT)) & 0xFFFF
    c50 = 0 if self._main_tick == 0 else (C.TICK_C50_PERIOD - 1) - (self._main_tick - 1) % C.TICK_C50_PERIOD
    self._main_tick += 1
    m.wr(C.TICK_T0, "u16", inp.get("tick_t0", self._t0))
    m.wr(C.TICK_C50, "u16", inp.get("tick_c50", c50))
    crc = C.CRC_B_LO + C.CRC_B_STEP * ((self._main_tick - 1) % C.CRC_B_PERIOD)
    m.wr(C.CRC_PTR_B, "u32", inp.get("crc_b", crc))
    stock_parse_into(m, inp.get("frame"))
    for k, (addr, kind) in INPUT_ADDR.items():
      if k in inp:
        m.wr(addr, kind, inp[k])
    if C.REV27_LAW and "stk_ovr" not in inp:
      m.wr(C.STOCK_OVR_CNT, "u16", self.stock_override_model(m))
    if "speed_target" not in inp and "speed_raw" in inp:
      m.wr(C.SPEED_TARGET, "s16", inp["speed_raw"])
    ok = inp.get("abs_ok", True)
    m.wr(C.ABS_OK_B, "u8", 1 if ok else 0)
    m.wr(C.ABS_OK_W, "u16", 1)
    m.wr(C.ABS_BAD_B, "u8", 0)

  def stock_override_model(self, m):
    """HARNESS, not the cave: stock's lkas_override 0x4AD8A as decompiled, run where stock runs it (every tick, before
    the cave). L = lpf_q15(min(|DRIVER_T|, 0x7FFF), k 412); the count is +1 (to 375) while LK_STATE is 4, 5 or 6,
    DRIVER_T and 0xFFF85012 are strictly opposite and L > 768, else 0. 0xFFF85012 is taken as the sign of the slot the
    previous tick left [inferred: it is the previous tick's LKAS output over G]. Returns the count."""
    t = m.rd(C.DRIVER_T, "s16")
    s = getattr(self, "_sk_s", 0)
    s = C.STOCK_OVR_LPF_K * (min(abs(t), 0x7FFF) - rtz(s, 15)) + s
    self._sk_s, self.stock_l = s, rtz(s, 15)
    sl = self._sk_slot               # the slot as the previous tick left it (load_inputs, before this tick's inputs)
    c = getattr(self, "stock_cnt", 0)
    if m.rd(C.LK_STATE, "u8") in (4, 5, 6) and ((t > 0 and sl < 0) or (t < 0 and sl > 0)) and self.stock_l > C.STOCK_OVR_THRESH:
      c = min(c + 1, C.STOCK_OVR_TICKS)
    else:
      c = 0
    self.stock_cnt = c
    return c

  def tick(self, inp, pre=None):
    """inp["called"] False models a tick on which lkas_step skips the output path (0x48AEC predicate false): stock
    still parses the frame and updates its RAM, the cave does not run. Revision 2.5: pre(mem), if given, runs after the
    inputs are loaded and before the cave: the harness runs the seed routine (0x48B3A) and the stock state machine
    (0x48C38) there, both of which come before the hook (0x49044) in lkas_step."""
    self.load_inputs(inp)
    # Revision 2.4 attack inputs (harness only): flip bits of the state block ("poke": [[field, xor], ...], applied to
    # the field's big-endian bytes) or of the calibration in flash ("cal_poke": [[byte offset, xor], ...]).
    for name, x in inp.get("poke", ()):
      off, kind = C.STATE_FIELDS[name]
      n = SIZE[kind]
      a = C.STATE_BASE + off
      v = int.from_bytes(self.mem.rd_bytes(a, n), "big") ^ x
      self.mem.wr_bytes(a, v.to_bytes(n, "big"))
    for off, x in inp.get("cal_poke", ()):
      self.cal.blob[off] ^= x
    if pre is not None:
      pre(self.mem)
    if not inp.get("called", True):
      self.mem.wr(C.STOCK_LIM, "s16", C.STOCK_LIM_RESET)    # lkas_reset_ctrl 0x4885E [read]
      return {"called": False}
    self.mem.writes = []
    self.mem.recording = True
    self.fw_tick()
    self.mem.recording = False
    fw_writes = list(self.mem.writes)
    tx_writes, sent, refused = self.tx_send(inp.get("tx_refuse", ()))
    self.mem.writes = fw_writes
    # lkas_output runs after the cave and stores this tick's stock limit at 0x4A7E6 [read]
    self.mem.wr(C.STOCK_LIM, "s16", C.stock_limit(self.mem.rd(C.SPEED, "s16")))
    s = self.st
    out = {"reason": s("reason"), "fault": s("fault"), "steering": s("steering"), "mode_class": s("mode_class"),
           "slot": self.mem.rd(C.SLOT, "s16"), "slot_consumed": s("slot_consumed"),
           "writes": list(self.mem.writes), "tx_pending": s("tx_pending"),
           "tx_fast": self.mem.rd_bytes(C.STATE_BASE + C.STATE_FIELDS["tx_fast"][0], 8),
           "tx_slow": self.mem.rd_bytes(C.STATE_BASE + C.STATE_FIELDS["tx_slow"][0], 8),
           "fade_gain": self.mem.rd(C.FADE_GAIN, "s16"), "fade_integ": self.mem.rd(C.FADE_INTEG, "s32")}
    out["slot_written"] = any(a == C.SLOT for a, _ in self.mem.writes)
    out["i_q16"], out["d_pre"], out["id_flags"] = s("i_q16"), s("d_pre"), s("id_flags")
    out["tx_writes"], out["tx_sent"], out["tx_refused"] = tx_writes, sent, refused
    out["called"] = True
    return out

  def tx_send(self, refuse=()):
    """The cave's transmit step after fw_tick (revision 2.1, firmware tx_send): if tx_pending bit 0, copy tx_fast to
    the handle 2 buffer and call can_transmit(2); then if bit 1, tx_slow to the handle 1 buffer and can_transmit(1).
    can_transmit is modelled by its RAM effect only: accepted -> the handle is stored in its pending halfword
    (0xFFF8A966 / 0xFFF8A968) and the mailbox is loaded; refused (`refuse` holds the handle: offline, group off, or
    mailbox busy) -> nothing written, frame dropped. The pending halfword is whatever Mem holds: the last accept's
    handle, or a value the harness wrote (input tx_pend_fast / tx_pend_slow: 0xFFFF models the confirm path having
    freed the mailbox).
    Revision 2.5.4 (hand-back, protocol 3.0): a 0x6B2 that is refused while its pending halfword still reads 2 (this
    handle's previous frame is still in mailbox 0x35) and whose counter is not 0 gives its counter and page back
    (tx_hand_back) and this tick's 0x6B3 is not handed over. Every other refusal (a 0x6B3, a counter-0 frame, a 0x6B2
    refused with the pending halfword not 2) changes no cave state.
    Returns (stock RAM writes, sent handles, refused handles); the hand-back's state-block writes are not in the list."""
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
          if h == C.TX_HANDLE_FAST and self.tx_hand_back():
            break
        else:
          m.wr(C.TX_PEND[h], "u16", h)
          sent.append(h)
    m.recording = False
    w = [(a, n) for a, n in m.writes if not C.STATE_BASE <= a < C.STATE_BASE + C.STATE_SIZE]
    return w, sent, refused

  def tx_hand_back(self):
    """Revision 2.5.4: after can_transmit(2) refused the 0x6B2. If the pending halfword 0xFFF8A966 still reads handle 2
    and the refused frame's counter c is not 0, set ctr_fast = ctr_slow = c's predecessor in 1..15 (1 -> 15), step
    page_ix back by one, and return True (the caller then skips this tick's 0x6B3). The next pair is built on the
    unchanged divider (TX_FAST_PERIOD ticks later, or at once on a closing frame) and carries counter c and the same
    page again. Otherwise change nothing and return False."""
    c = self.mem.rd_bytes(C.STATE_BASE + C.STATE_FIELDS["tx_fast"][0], 8)[6] & 0xF
    if c == C.CTR_RESTART or self.mem.rd(C.TX_PEND[C.TX_HANDLE_FAST], "u16") != C.TX_HANDLE_FAST:
      return False
    p = 15 if c == 1 else c - 1
    self.set("ctr_fast", p)
    self.set("ctr_slow", p)
    self.set("page_ix", (self.st("page_ix") - 1) % len(C.PAGE_SEQ))
    return True

  # ---- state block accessors -------------------------------------------------------------------------------------
  def st(self, name):
    off, kind = C.STATE_FIELDS[name]
    return self.mem.rd(C.STATE_BASE + off, kind)

  def set(self, name, val):
    off, kind = C.STATE_FIELDS[name]
    if kind == "b8":
      assert len(val) == 8
      self.mem.wr_bytes(C.STATE_BASE + off, val)
      return
    self.mem.wr(C.STATE_BASE + off, kind, val)
    if name == "slot_consumed":       # revision 2.4 D: every write of slot_consumed also writes its complement
      self.mem.wr(C.STATE_BASE + C.STATE_FIELDS["slot_cmp"][0], "u16", ~val & 0xFFFF)
    if name == "mon_slot":            # revision 2.6.4: so does the slew monitor's word
      self.mem.wr(C.STATE_BASE + C.STATE_FIELDS["mon_cmp"][0], "u16", ~val & 0xFFFF)

  def rd(self, addr, kind):
    """Inside fw_tick: the state block from Mem, every stock word from the entry snapshot (KeyError if not in it)."""
    if self._snap is None or C.STATE_BASE <= addr < C.STATE_BASE + C.STATE_SIZE:
      return self.mem.rd(addr, kind)
    return self._snap[(addr, kind)]

  def snapshot(self):
    """Read every stock input once, at cave entry (firmware snapshot() into struct tick_in)."""
    return {(a, k): self.mem.rd(a, k) for a, k in SNAPSHOT}

  # ---- firmware tick ---------------------------------------------------------------------------------------------
  def fw_tick(self):
    self._snap = self.snapshot()
    self._fault_seen = False
    try:
      self._fw_tick()
      self.write_permit()
    finally:
      self._snap = None

  # ---- revision 2.5: seed permit ----------------------------------------------------------------------------------
  def permit_now(self):
    """The engage-seed routine may shorten the stock debounce only if, at the end of this call: the block is
    initialised (magic), the calibration is valid (cal_state 1, i.e. the init check and the per-call range check and
    rolling sum have not failed), no fault was latched at entry, during the call or is latched now (a gap reset that
    clears a fault does not raise the permit on that call), the reason is neither CAL_INVALID nor STATE_FAULT, and the
    angle reference is latched (the cave could steer after the re-entry). Conservative by construction: any doubt -> 0."""
    return (self.st("magic") == C.STATE_MAGIC and self.st("cal_state") == 1 and not self._fault_seen
            and self.st("fault") == 0 and self.st("ref_latched") == 1
            and self.st("reason") not in (C.R_CAL_INVALID, C.R_STATE_FAULT))

  def write_permit(self):
    """Written as the last step of every call (both words). After a state fault the magic is 0, so the permit is 0."""
    p = C.SEED_PERMIT_YES if self.permit_now() else 0
    self.set("permit", p)
    self.set("permit_cmp", ~p & 0xFFFF)

  def seed_count_byte(self):
    """Page TBAR byte 6 (revision 2.5): the low byte of the seed routine's count, if its block's magic and the count
    pair are intact; else 0. Read from the entry snapshot. Telemetry only."""
    base = C.SEED_BASE + C.SEED_FIELDS["count"][0]
    if self.rd(C.SEED_BASE, "u32") != C.SEED_MAGIC:
      return 0
    v, c = self.rd(base, "u16"), self.rd(base + 2, "u16")
    return v & 0xFF if v ^ c == 0xFFFF else 0

  def _fw_tick(self):
    self.stage_magic()
    self._fault_seen = self.st("fault") != 0
    # Revision 2.5.1 (D1): a call that may steer is one whose entry state is not plain stock mode. Steering needs ARMED,
    # and in every reachable state armed or steering at entry implies mode_class 1; a corrupted flag breaks that, so the
    # before-use steering words and the state check are gated on all three, read once here.
    live = self.entry_live()
    self.stage_scrub(sat(self.rd(C.SPEED, "s16"), 0, C.SPEED_MAX_RAW), live)
    # Revision 2.4: a call gap the cave did not predict (red-team finding 1) is handled as a predicted one, before the
    # frame is looked at: stock mode, disarmed, faults and counters cleared, slot reference 0, telemetry restart.
    self._gap = False
    self._gap_any = False               # harness-visible: a gap was detected (reported or not)
    mode_prev = self.st("mode_class")
    # ARMED as of the end of the previous called tick (0 after init, a gap or a stock-mode tick), for the closing frame;
    # read before a detected gap disarms (revision 2.4)
    armed_prev = self.armed_bit()
    if self.stage_ticks():
      # Reported (reason 12, frames forced) only if the cave was in angle mode, armed or steering; the reset runs on
      # every detected gap, so even an idle cave forgets the stock slot value it held (stock zeroed the slot).
      self._gap = bool(mode_prev == 1 or self.st("armed") or self.st("steering"))
      self._gap_any = True
      self.gap_reset()
      self.set("mode_class", mode_prev)     # stays in angle mode (the last good frame's class) so reason 12 is sent
    # Revision 2.4 D: the state words checked before anything reads them (an angle-mode call after an angle-mode call,
    # calibration valid): a word outside its invariant gives STATE_FAULT, slot 0 and a re-initialised block.
    # Revision 2.5.1: gated on the entry flags (entry_live), not on mode_prev == 1 (2.5). A mode_class corrupted to
    # 2..255 (firmware HANDOFF_25 section 5), a mode_class 1 -> 0 while armed or steering, or armed / steering 0 -> 1 in
    # stock mode used to skip this check and the before-use words, yet could reach steer(). state_ok() fails on each of
    # them (mode_class outside {0, 1}; mode_class 0 with armed or steering set), so such a call is a STATE_FAULT.
    # Identical to 2.5 on every reachable state (tests/test_rev251, the rev25 goldens with BUILD held at 0x07).
    if live and self.st("cal_state") == 1 and not self.state_ok():
      self.set("d_pre", 0)
      self.set("id_flags", 0)
      self.state_fault(None)
      self.stage_telemetry(force=True)
      return
    fault_prev = self.st("fault")
    slot_entry = self.rd(C.SLOT, "s16")
    self.set("tx_pending", 0)
    v_raw = sat(self.rd(C.SPEED, "s16"), 0, C.SPEED_MAX_RAW)
    self.stage_intake(v_raw)
    theta_a = self.stage_feedback()
    gap_next = not self.path_next_tick()
    self.set("d_pre", 0)
    self.set("id_flags", 0)
    if self.st("mode_class") == 0:
      # Stock mode: nothing outside the state block. lkas_output consumes stock's own slot value at once.
      self.reset_loop(theta_a)
      self.set("steering", 0)
      self.set("reason", C.R_NO_REQUEST)
      self.set("slot_consumed", slot_entry)
      self.mon_follow_stock(slot_entry)   # revision 2.6.4: the monitor follows stock's own slot
      if armed_prev:
        # Leaving angle mode while ARMED was 1 (a torque or unmarked frame): one closing frame showing ARMED = 0.
        # Needs a good STANDBY earlier, so with stock frames only this never happens (property iii).
        self.stage_telemetry(force=True)
      self.tx_restart()
      if gap_next:
        self.gap_reset()
      return
    inhibit = gap_next or self.stock_inhibit()
    reason = self.stage_gate(inhibit)
    if reason == C.R_STATE_FAULT:
      self.state_fault(None)              # revision 2.5.1 D3: as the state check (slot 0, re-initialised block)
      self.stage_telemetry(force=True)
      return
    if inhibit:
      self.disarm()
    if self._gap and reason != C.R_CAL_INVALID:
      reason = C.R_CALL_GAP
    if self._gap:
      self.gap_disarm()
    if reason != C.R_STEERING:
      self.gate_to_zero(theta_a, reason)
    else:
      self.steer(theta_a, v_raw)
    closing = (gap_next or (armed_prev and not self.armed_bit()) or (fault_prev == 0 and self.st("fault") != 0)
               or self._gap)        # revision 2.4: a detected gap is reported at once (CALL_GAP, counter 0, ARMED 0)
    self.stage_telemetry(force=closing)
    if gap_next:
      self.gap_reset()

  # ---- call gaps --------------------------------------------------------------------------------------------------
  def path_next_tick(self):
    # Revision 2.2 (firmware REPORT 6.3) [read 0x4B416, 0x49004]: a stock exit from state 6 with C21 = 0 (all but one)
    # starts fade state 3, so this predicate stays true: no gap, the cave sees STOCK_INHIBIT and releases. Only the
    # hard-fault exit (0x5C85 bit 3 -> state 7, C21 = 2) skips the fade: fade state 0, the predicate false, and
    # lkas_reset_ctrl zeroes the slot next tick, the same one-tick step stock makes with its own torque [emulated].
    """The predicate lkas_step evaluates at 0x48AEC on the NEXT tick: output path (and so the cave) runs iff
    D[1] 0xFFF85C21 == 1 or fade state 0xFFF85055 != 0 or 0xFFF8505D != 0 [read]. All three are final for this tick
    when the cave runs: the state machine (0x48C38), fade_sm (0x49010) and the buzz stage (0x4901E, writes +9 =
    0x505D at 0x4A438) run before the hook; no tagged writer runs after it except 0x4BA4E, which changes D[1] only
    from LKAS state 0 (an inhibit tick the cave has already seen) [read]."""
    return (self.rd(C.LK_TORQUE_ON, "u8") == 1 or self.rd(C.FADE_STATE, "u8") != 0
            or self.rd(C.BUZZ_FLAG, "u8") != 0)

  def stock_inhibit(self):
    variant = self.rd(C.LK_VARIANT, "u8")
    return (self.rd(C.LK_STATE, "u8") != 6 or not 1 <= variant <= 4
            or bool(self.rd(C.FAULT_WORD, "u16") & C.FAULT_MASK))

  def disarm(self):
    """Any stock-side exit: a fresh good STANDBY and then a fresh good DRIVE are needed to steer again."""
    self.set("armed", 0)
    self.set("req_mode", 0)
    self.set("rej", 0)

  def gap_reset(self):
    """The next tick will skip the cave (possibly for minutes) while frames keep changing P. Leave nothing that a
    later call could act on: stock mode, disarmed, counters cleared, rate-limit reference 0 (lkas_reset_ctrl 0x48740
    runs instead of lkas_output and writes the slot 0 at 0x487EC [read])."""
    if self.st("fault"):
      self._fault_seen = True         # revision 2.5: the cleared fault still withholds the seed permit on this call
    self.disarm()
    self.set("mode_class", 0)
    self.set("fault", 0)
    self.set("last_ctr", 0xFF)
    if not C.REV27_LAW:
      self.set("since_good", 0)      # 2.8 round 3: write-only since 2.4, no longer kept
    self.set("stale_cnt", 0)
    self.set("since_acc", 0)
    self.set("jump_credit", 0)
    self.set("steering", 0)
    self.set("slot_consumed", 0)
    self.tx_restart()

  def gap_disarm(self):
    """Revision 2.5 (car-port finding 1 on the 2.4 goldens alias50 t 200 / 670): a reported CALL_GAP call disarms
    after the intake, so its frame always shows ARMED 0 (as protocol 3.3 says) even when that call's own frame was a
    good STANDBY; the first STANDBY that can arm is on a later call. More conservative than 2.4, which armed on it."""
    self.disarm()

  def tx_restart(self):
    """Telemetry stops here; the next 0x6B2 and 0x6B3 go out at once. Revision 2.2: the first CTR_RESTART_FRAMES frame
    pairs of the new run carry counter 0, and each of their 0x6B3 is page IDENT."""
    self.set("tx_c3", 0)
    self.set("tx_restart", C.CTR_RESTART_FRAMES)
    self.set("page_ix", len(C.PAGE_SEQ) - 1)

  # ---- revision 2.4: call-gap detector, rolling calibration check, state invariants ------------------------------
  def stage_ticks(self):
    """True if this call does not follow the previous one by exactly one main tick of at most CALL_DT_MAX counts, or
    if stock reset the fade under a steering cave. Three witnesses, any one is a gap:
    (1) TICK_C50, the 200 ms countdown, is not the previous value minus one (mod 50): one or more main ticks ran without
        calling the cave. Exact for gaps of 1..49 ticks; blind to multiples of 50.
    (2) dt = (u16)(TICK_T0 - previous) is outside TICK_CNT..CALL_DT_MAX: the call came more than 8 ms after the
        previous tick start (overrun or skipped ticks), or a tick shorter than the wait loop allows. Wraps at 52.4 ms,
        so for long gaps it is a check on the remainder only.
    (3) the cave was steering on its previous call (so the fade gain was full: state 2, or forced full by the cave)
        and the fade gain is now below full (0x400) with LKAS state 6 and no stock exit visible (fade state not 3, no
        inhibit): lkas_reset_ctrl 0x4881E-0x48828 zeroes the fade struct (state, gain, integrator) on every skipped
        tick [read], so after any gap the gain restarts from 0 (fade-in 2 per tick). Alias-free, whatever the gap
        length. A stock exit (fade-out, state 3, or the hard-fault exit's gain 0 with LKAS state 7) is not a gap
        witness: the cave sees it as STOCK_INHIBIT.
    (4) CRC_PTR_B, the background CRC's block B pointer, is not the previous value + 32 (or the wrap to 0x10000): a
        main-loop pass counter of period 2047/2048 [read, executed: verify/stock_skip]. Added after the stock-skip
        reading: on the tester-only path B (lkas_step not called, 0xFFF8A484 bit 3 clear) the fade is frozen, not
        zeroed, so (3) does not see it; (1) and (4) together count passes modulo lcm(50, 2048) = 51200 (204.8 s).
    Blind [derived]: a gap of n skipped passes with n a multiple of 51200 (or 102350 if the period is 2047), whose u16
    time remainder falls in 5000..10000 counts, and that is not seen by (3) (path B, or the cave not steering): at
    least 204.8 s without a call. Reachability: stock alone never skips while in state 6 (path A is decided before the
    state machine, verify/stock_skip Q1); path B needs a tester (CCP test word or UDS FE10)."""
    t0, c = self.rd(C.TICK_T0, "u16"), self.rd(C.TICK_C50, "u16")
    crc = self.rd(C.CRC_PTR_B, "u32")
    ok_prev = self.st("tick_ok")
    p_t0, p_c, p_crc = self.st("tick_t0"), self.st("tick_c50"), self.st("crc_b")
    self.set("tick_t0", t0)
    self.set("tick_c50", min(c, 255))
    self.set("crc_b", crc)
    self.set("tick_ok", 1)
    self._dt = C.TICK_CNT
    if not ok_prev:
      return False
    dt = (t0 - p_t0) & 0xFFFF
    self._dt = dt
    want_c = C.TICK_C50_PERIOD - 1 if p_c == 0 else p_c - 1
    fade_reset = (self.st("steering") == 1 and self.rd(C.FADE_GAIN, "s16") < C.FADE_FULL_GAIN
                  and self.rd(C.FADE_STATE, "u8") != 3 and not self.stock_inhibit())
    crc_ok = crc == p_crc + C.CRC_B_STEP or (crc == C.CRC_B_LO and p_crc >= C.CRC_B_HI - C.CRC_B_STEP)
    return c != want_c or not crc_ok or not C.TICK_CNT <= dt <= C.CALL_DT_MAX or fade_reset

  def entry_live(self):
    """Revision 2.5.1: the entry state may steer on this call (mode_class, armed or steering not 0). In every
    reachable state this equals mode_class == 1 at entry."""
    return self.st("mode_class") != 0 or self.st("armed") != 0 or self.st("steering") != 0

  def stage_scrub(self, v_raw=0, live=False):
    """Revision 2.5 (lead: cost; 2.4 checked all 126 range words and summed 256 halfwords on every call). Runs first on
    every call (after the magic), and only while cal_state == 1. In order:
    (1) before use: IO_WORDS (read by intake and feedback on every call); on a call that may steer (entry_live,
        revision 2.5.1; 2.5: after an angle-mode call) also STEER_WORDS and, for KNOT_TABLES, the two knots of this call's speed segment, after
        spd_axis and that segment's spd_recip_q16. A word out of range: cal_state 2 at once, so no out-of-range word
        ever reaches the arithmetic;
    (2) rotation: RANGE_WORDS_PER_CALL words of fw_range_table() (all 126 every 16 calls, 64 ms);
    (3) the rolling u16 sum, SCRUB_HALFWORDS (64) halfwords per call, the whole block every 33 calls (132 ms); at the
        end of a pass the sum must be 0 (sum_fix), else CAL_INVALID for good.
    Bound: any single flipped bit is detected within 66 calls (264 ms: the rest of the pass that already summed the
    old value, then one full pass); a flip that takes a word out of range within 16 calls, and before the word is used.
    A corrupted range_ix or scrub_ix (out of its index space) is itself CAL_INVALID."""
    self._live_ok = False
    if self.st("cal_state") != 1:
      return
    if C.SCRUB_HALFWORDS == C.SCRUB_HALFWORDS_24:          # revision 2.4 behaviour (tests/rev24compat.py "scrub")
      if not self.cal.ranges_ok():
        self.set("cal_state", 2)
        return
      self._live_ok = True
      self._scrub_sum()
      return
    cal = self.cal
    names = list(C.IO_WORDS)
    # Revision 2.5.1: on every call that may steer (entry_live; 2.5: mode_class == 1 at entry)
    if live:
      names += list(C.STEER_WORDS)
    ok = all(cal.words_ok(n) for n in names)
    if ok and live:
      seg = self.segment(v_raw)
      ok = seg is not None and (seg >= C.N_SPD - 1 or cal.word_ok("spd_recip_q16", seg))
      knots = (seg,) if ok and seg >= C.N_SPD - 1 else (seg, seg + 1) if ok else ()
      ok = ok and all(cal.word_ok(t, k) for t in C.KNOT_TABLES for k in knots)
    if not ok:
      self.set("cal_state", 2)
      return
    self._live_ok = bool(live)
    words = cal.range_words()
    ix = self.st("range_ix")
    if ix >= len(words):
      self.set("cal_state", 2)
      return
    for k in range(C.RANGE_WORDS_PER_CALL):
      if not cal.word_ok(*words[(ix + k) % len(words)]):
        self.set("cal_state", 2)
        return
    self.set("range_ix", (ix + C.RANGE_WORDS_PER_CALL) % len(words))
    self._scrub_sum()

  def segment(self, v_raw):
    """The interpolation segment of v_raw (interp / interp_floor): the first i with v_raw < spd_axis[i+1], else
    N_SPD - 1. None if spd_axis is out of range (checked first by STEER_WORDS)."""
    ax = [self.cal.s32("spd_axis", i) for i in range(C.N_SPD)]
    for i in range(C.N_SPD - 1):
      if v_raw < ax[i + 1]:
        return i
    return C.N_SPD - 1

  def _scrub_sum(self):
    n_all = C.CAL_LENGTH // 2
    ix = self.st("scrub_ix")
    if ix >= n_all:                     # a corrupted index: the pass cannot be trusted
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

  def state_ok(self):
    """Revision 2.4 (red-team finding 3): the state words the output is built from are inside the ranges the spec
    keeps them in on every tick. Checked at the start of every call whose entry state may steer (entry_live: mode_class,
    armed or steering not 0; revision 2.5.1, 2.5: mode_class == 1), with the calibration valid, before the frame, the angle or the loop reads them. slot_consumed has no range invariant (it holds stock's own slot value after stock mode, any s16, and the
    release and the rate limit start from it), so it is duplicated instead: slot_cmp holds its one's complement, written
    with it; any single flipped bit in either word breaks the pair."""
    cal = self.cal
    imax = max(cal.s32("i_max_q16", i) for i in range(C.N_SPD))
    return ((self.st("slot_consumed") & 0xFFFF) ^ self.st("slot_cmp") == 0xFFFF
            and all(self.st(k) in (0, 1) for k in STATE_BOOLS) and self.st("fault") in STATE_FAULTS
            # revision 2.5.1: stock mode is never armed or steering (both cleared on every path to mode_class 0)
            and (self.st("mode_class") != 0 or (self.st("armed") == 0 and self.st("steering") == 0))
            and 0 <= self.st("g_auth") <= C.Q16 and 0 <= self.st("gl") <= C.Q16
            and iabs(self.st("i_q16")) <= imax
            and iabs(self.st("r_q8")) <= R_Q8_BOUND
            and iabs(self.st("v_q8")) <= C.RATE_CAP_Q8
            and iabs(self.st("tgt_acc")) <= 8192 * C.A_PER_TGT
            and iabs(self.st("ref_m16")) <= REF_M16_BOUND          # m_rel - m_abs of two s16 words
            # revision 2.7: the hands level 0..3, the engage blend and the H gain inside their bounds
            and (not C.REV27_LAW or (0 <= self.st("gh") <= C.Q16
                                     # revision 2.8: the self-check counter and the per-tick flags
                                     and self.st("tc_ctr") <= C.TC_CTR_BOUND and self.st("tcf") <= 3
                                     and self.st("tc_trips") <= C.TC_TRIPS_MAX and self.st("dr_ctr") <= C.DR_N))
            # revision 3.0: |S| <= d_max (S <= dlim <= d_max when written)
            and iabs(self.st("stall_s")) <= cal.s32("d_max") and self.st("s_fall") <= 1)
            # revision 2.6.2: no w_op filter term; the history words wop_h* are raw s16 reads, every value valid

  def state_fault(self, theta_a):
    """A state word outside its invariant: slot 0 at once (as CAL_INVALID), disarmed, and the magic cleared so the
    next call re-initialises the whole block (and re-checks the calibration; the reference re-latches). Reason 13 on
    this call's frame, sent at once."""
    self.reset_loop(theta_a)
    self.set("steering", 0)
    self.disarm()
    self.set("reason", C.R_STATE_FAULT)
    self.write_slot(0)
    self.set("magic", 0)

  def cal_live(self):
    """Revision 2.5: calibration words may enter arithmetic on this call (cal_state 1). tests/rev24compat.py "caltotal"
    off returns True (2.4: intake and feedback read the calibration whatever cal_state)."""
    return self.st("cal_state") == 1

  def stale_due(self):
    """Revision 2.4: staleness in wall-clock counts (TICK_T0), not in cave calls: STALE once stale_ticks x 5000
    counts (100 ms at 25) have passed since the last good frame. Equal to the call count at the nominal 4 ms tick;
    never later, since every call is at least 5000 counts after the previous one."""
    self.set("stale_cnt", min(self.st("stale_cnt") + self._dt, 0xFFFFFFFF))
    return self.st("stale_cnt") >= mul(self.cal.s32("stale_ticks"), C.TICK_CNT)

  def tk_count(self):
    """Round 5: the kept trip count; a broken pair counts as TC_TRIPS_MAX (fails safe: no arming)."""
    t, c = self.st("tk"), self.st("tk_cmp")
    return t if (t ^ c) == 0xFF and t <= C.TC_TRIPS_MAX else C.TC_TRIPS_MAX

  # ---- stage 0: magic ----------------------------------------------------------------------------------------------
  def stage_magic(self):
    """Magic mismatch: zero the block up to TK_KEEP_OFF, then initialise. Only the kept trip pair (the last word)
    survives (round 5); an all-zero pair is the power-up pattern and becomes 0 trips."""
    if self.st("magic") == C.STATE_MAGIC:
      return
    self.mem.wr_bytes(C.STATE_BASE, bytes(C.TK_KEEP_OFF if C.REV27_LAW else C.STATE_SIZE))   # round 5: the last word stays
    if C.REV27_LAW and self.st("tk") == 0 and self.st("tk_cmp") == 0:
      self.set("tk_cmp", 0xFF)          # the boot RAM march pattern: no trips yet
    self.set("magic", C.STATE_MAGIC)
    self.set("last_ctr", 0xFF)
    self.set("gl", C.Q16)
    self.set("slot_consumed", 0)        # revision 2.4: writes slot_cmp = 0xFFFF with it
    self.set("mon_slot", 0)             # revision 2.6.4: writes mon_cmp = 0xFFFF with it (slot_consumed's twin)
    self.set("cal_state", 1 if self.cal.ok() else 2)
    self.set("reason", C.R_NO_REQUEST)
    self.tx_restart()

  # ---- stage 2: frame intake -----------------------------------------------------------------------------------------
  def frame_is_good(self):
    """Received this tick, checksum good, counter not repeated (stock flags), and moved against our own copy."""
    rx = self.rd(C.P_RX, "u8")
    err = self.rd(C.P_ERR, "u8")
    ctr = self.rd(C.P_CTR, "u8")
    return bool(rx & C.P_RX_NEW) and (err & (C.P_ERR_CHECKSUM | C.P_ERR_CTR_REPEAT)) == 0 and ctr != self.st("last_ctr")

  def target_a(self, p8, pa):
    t = ((p8 & 3) << 12) | pa
    if t & 0x2000:
      t -= 0x4000
    return mul(t, C.A_PER_TGT)

  def latch_fault(self, reason):
    self._fault_seen = True
    if self.st("fault") == 0:
      self.set("fault", reason)
    self.set("armed", 0)

  def stage_intake(self, v_raw):
    if not C.REV27_LAW:
      self.set("since_good", min(self.st("since_good") + 1, 255))
    self.set("since_acc", min(self.st("since_acc") + 1, 255))
    # Revision 2.2 (F4): the jump gate is a budget in A. Every called tick adds jump_row[v]; the budget is capped at
    # stale_ticks x jump_row[v] (the 2.1 cap on `since`); an accepted DRIVE step spends |step|. 2.1 reset the
    # allowance to 0 on every accept, however small the step, so a burst of panda-legal frames failed.
    # Revision 2.5 (firmware finding 2): with cal_state != 1 no calibration word enters arithmetic: the jump budget is
    # 0, staleness is not evaluated (stale_cnt still counts), and a DRIVE frame is neither accepted nor counted as a
    # rejection; the frame is still classified (mode, PROTOCOL, STANDBY arms as before), so telemetry stays truthful.
    # The gate reports CAL_INVALID (priority over everything but STATE_FAULT), slot 0.
    cal_ok = self.cal_live()
    if cal_ok:
      jr = self.cal.u16("jump_row", v_raw)
      self.set("jump_credit", min(add(self.st("jump_credit"), jr), mul(jr, self.cal.s32("stale_ticks"))))
      stale = self.stale_due()
    else:
      self.set("jump_credit", 0)
      self.set("stale_cnt", min(self.st("stale_cnt") + self._dt, 0xFFFFFFFF))
      stale = False
    if not self.frame_is_good():
      if self.st("mode_class") == 1 and stale:
        self.latch_fault(C.R_STALE)
      return
    ctr = self.rd(C.P_CTR, "u8")
    self.set("last_ctr", ctr)
    if not C.REV27_LAW:
      self.set("since_good", 0)
    self.set("stale_cnt", 0)
    req = self.rd(C.P_REQ, "u16")
    p8 = self.rd(C.P_P8, "u16")
    pa = self.rd(C.P_PA, "u16")
    if req != C.REQ_ZERO or (p8 >> 8) != C.MARKER:
      # Torque frame, or no marker: stock. Everything resets; DRIVE needs a STANDBY again.
      self.set("mode_class", 0)
      self.set("armed", 0)
      self.set("fault", 0)
      self.set("req_mode", 0)
      self.set("rej", 0)
      return
    self.set("mode_class", 1)
    mode = (p8 >> 6) & 3
    reserved = (p8 >> 2) & 0xF
    pc = self.rd(C.P_PC, "u8")
    if mode not in (C.MODE_STANDBY, C.MODE_DRIVE) or reserved != 0 or pc != 0:
      self.latch_fault(C.R_PROTOCOL)
      self.set("req_mode", 0)
      return
    tgt = self.target_a(p8, pa)
    self.set("req_mode", mode)
    if mode == C.MODE_STANDBY:
      # revision 2.8 round 4 (review finding 1): from the second TRACK_FAULT of the power cycle the fault stays and
      # the cave never arms again until the boot RAM march clears the kept pair (reason 15 on every frame)
      # round 5 (review finding 2): either copy at the limit, or the kept pair broken, holds the fault
      held = C.REV27_LAW and (self.st("tc_trips") >= C.TC_TRIPS_MAX or self.tk_count() >= C.TC_TRIPS_MAX)
      self.set("fault", C.R_TRACK_FAULT if held else 0)
      self.set("armed", 0 if held else 1)
      self.accept(tgt)
      return
    if self.st("fault") or not self.st("armed"):
      return
    if not cal_ok:
      return
    if self.st("law_latched"):
      self.accept(tgt)            # Honda B.9: while latched the accepted target follows the frames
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

  def jump_allow(self, v_raw):
    """Revision 2.2: the budget, but never less than 2.1's allowance jump_row[v] x min(since, stale_ticks) (equal at
    a constant speed; the max matters only while jump_row rises as the speed falls), so 2.2 accepts every frame 2.1
    accepts."""
    since = min(self.st("since_acc"), self.cal.s32("stale_ticks"))
    return max(self.st("jump_credit"), mul(self.cal.u16("jump_row", v_raw), since))

  def accept(self, tgt):
    """STANDBY and law-latched accepts empty the budget (as 2.1 reset `since`); a DRIVE accept then restores what is
    left after its step."""
    self.set("tgt_acc", tgt)
    self.set("rej", 0)
    self.set("since_acc", 0)
    self.set("jump_credit", 0)

  # ---- stage 3: feedback --------------------------------------------------------------------------------------------
  def stage_feedback(self):
    """Reference latched once per ignition from the absolute angle when it is valid and agrees with the SAS.
    theta in A, op sign. Returns None while not latched."""
    m_rel = self.rd(C.M_REL, "s16")
    m_abs = self.rd(C.M_ABS, "s16")
    sas = self.rd(C.SAS, "s16")
    sas_ok = self.rd(C.SAS_INVALID, "u8") != 1
    abs_ok = (self.rd(C.ABS_OK_B, "u8") != 0 and self.rd(C.ABS_OK_W, "u16") != 0
              and self.rd(C.ABS_BAD_B, "u8") != 1)
    cal_ok = self.cal_live()
    if not self.st("ref_latched") and not cal_ok:
      self.set("latch_ctr", 0)            # revision 2.5: no latch attempt without a valid calibration
      return self.theta_none()
    if not self.st("ref_latched"):
      # revision 2 (11b): latch ticks count only while the wheel is still, |0x406A| <= latch_w_max
      still = iabs(self.rd(C.MOTOR_W, "s16")) <= self.cal.s32("latch_w_max")
      agree = abs_ok and sas_ok and still and iabs(sub(-m_abs, sas)) <= self.cal.s32("latch_tol16")
      n = min(self.st("latch_ctr") + 1, 255) if agree else 0
      self.set("latch_ctr", n)
      # Revision 3.0 (F1, tester a96a: THETA - SAS +1.06 / -0.55 / +1.15 deg, constant per ignition): the sum of
      # SAS - (-m_abs) over the first LATCH_AVG_N agreeing ticks (restarted on the first; |each| <= latch_tol16, so
      # |sum| <= 16 x 63). On the latch tick theta is set to -m_abs plus its rounded mean, i.e. to the SAS the host
      # steers by, not to the EPS's own angle up to latch_tol16 away. With latch_ticks < LATCH_AVG_N: no mean (2.9).
      ls = self.st("latch_sum")
      if C.REV30 and agree and n <= C.LATCH_AVG_N:
        ls = add(ls if n > 1 else 0, add(sas, m_abs))
        self.set("latch_sum", ls)
      if n >= self.cal.s32("latch_ticks"):
        mean = 0
        if C.REV30 and n >= C.LATCH_AVG_N:
          h = C.LATCH_AVG_N >> 1
          mean = rtz(add(ls, h if ls >= 0 else -h), C.LATCH_AVG_SHIFT)
        self.set("ref_m16", add(sub(m_rel, m_abs), mean))
        self.set("ref_latched", 1)
        self.set("mm_ctr", 0)
        self.set("dr_ctr", 0)
      else:
        return self.theta_none()
    if not -REF_M16_BOUND <= self.st("ref_m16") <= REF_M16_BOUND:
      # Revision 2.5.1 D2: a reference outside what a latch can store (|m_rel - m_abs| <= 2^16) is dropped before it
      # enters arithmetic, on every call (stock mode included; the state check covers only calls that may steer). As
      # the mismatch monitor's unlatch, without a fault: the reference re-latches from the absolute angle.
      self.set("ref_latched", 0)
      self.set("latch_ctr", 0)
      return self.theta_none()
    theta16 = -sub(m_rel, self.st("ref_m16"))
    self.set("theta16", ssat(theta16, C.S16_SYM))
    if not cal_ok:
      n = self.st("mm_ctr")               # revision 2.5: the monitor holds its count without a valid calibration
    elif not sas_ok:
      n = self.st("mm_ctr")               # revision 2 (11c): an invalid SAS holds the count, never resets it
    elif iabs(sub(theta16, sas)) > self.mm_tol():
      n = min(self.st("mm_ctr") + 1, 255)
    else:
      n = 0
    self.set("mm_ctr", n)
    # revision 2.8 round 4 (review finding 6): a slow drift the rate-scaled monitor cannot see. Quiet ticks only (wheel
    # still, no hand, SAS valid, calibration live); a leaky count of |theta - SAS| over latch_tol16 + DR_ADD16
    dc = self.st("dr_ctr")
    if C.REV27_LAW and cal_ok and sas_ok and iabs(self.rd(C.MOTOR_W, "s16")) <= self.cal.s32("latch_w_max") \
       and iabs(self.rd(C.DRIVER_T, "s16")) <= self.cal.s32("hands_t_on"):
      dc = dc + 1 if iabs(sub(theta16, sas)) > self.cal.s32("latch_tol16") + C.DR_ADD16 else max(dc - 1, 0)
      self.set("dr_ctr", dc)
    if cal_ok and (n >= self.cal.s32("mm_ticks") or dc >= C.DR_N):
      self.set("ref_latched", 0)
      self.set("latch_ctr", 0)
      if self.st("mode_class") == 1:
        self.latch_fault(C.R_ANGLE_MISMATCH)
      return self.theta_none()
    theta_a = mul(theta16, C.A_PER_M16)
    if C.trim_on():
      # Revision 3.2 P1: the law's theta is theta_law = theta + k(v) x trim. Everything above (the latch, the mismatch
      # and drift monitors) and the engage gate (state theta16) keep raw theta; everything that takes this return value
      # (reset_loop's pin, stage_loop, the feed-forward's hold, the stall term, ASSIST, the taper, TRACK_FAULT) the law's.
      theta_a = add(theta_a, self.stage_trim(theta16, sas, sas_ok))
    return theta_a

  def theta_none(self):
    """No reference this tick (not latched, or unlatched on this call): THETA 0. Revision 3.2 P1: the trim resets with it
    (trim_q16, trim_app, trim_learn 0), so a new latch always starts the trim from 0. Returns None."""
    self.set("theta16", 0)
    if C.trim_on():
      self.set("trim_q16", 0)
      self.set("trim_app", 0)
      self.set("trim_learn", 0)
    return None

  def stage_trim(self, theta16, sas, sas_ok):
    """Revision 3.2 P1 (ERRATA N6): the speed-gated THETA trim. Reference latched, monitors passed (stage_feedback).
    Quiet tick: v_raw >= TRIM_V_LEARN (55 km/h), SAS valid, |MOTOR_W| <= TRIM_W (2 deg/s), |DRIVER_T| <= TRIM_T
    (3 counts), |slot_consumed| <= TRIM_SLOT. On a quiet tick the trim (Q16 sixteenths) moves toward SAS - theta,
    clamped to +-1 deg: step = ssat(rtz((target - trim) x TRIM_K_TAU, 16), TRIM_SLEW) (tau 10.08 s, at most 0.0501
    deg/s), trim = ssat(trim + step, TRIM_MAX). The stored word is saturated to +-TRIM_MAX on every read (a corrupted word
    is at most what learning could store). Applied: k = sat((v_raw - TRIM_V0) x TRIM_K_RECIP, 0, 2^15) (0 at and below
    40 km/h, 1.0 from 55 km/h), trim_app = rtz(k x rtz(trim, 8), 15) in 1/4096 deg (|.| <= 4096); returns
    rtz(trim_app x A_PER_M16, 8), A. Widths: |target - trim| <= 2^21, x 26 < 2^26; k x 4096 <= 2^27."""
    v_raw = sat(self.rd(C.SPEED, "s16"), 0, C.SPEED_MAX_RAW)
    trim = ssat(self.st("trim_q16"), C.TRIM_MAX)
    quiet = (v_raw >= C.TRIM_V_LEARN and sas_ok and iabs(self.rd(C.MOTOR_W, "s16")) <= C.TRIM_W
             and iabs(self.rd(C.DRIVER_T, "s16")) <= C.TRIM_T and iabs(self.st("slot_consumed")) <= C.TRIM_SLOT)
    if quiet:
      tgt = mul(ssat(sub(sas, theta16), C.TRIM_MAX >> 16), C.Q16)
      step = ssat(rtz(mul(sub(tgt, trim), C.TRIM_K_TAU), 16), C.TRIM_SLEW)
      trim = ssat(add(trim, step), C.TRIM_MAX)
    self.set("trim_q16", trim)
    self.set("trim_learn", 1 if quiet else 0)
    k = sat(mul(sub(v_raw, C.TRIM_V0), C.TRIM_K_RECIP), 0, C.TRIM_Q15)
    app = rtz(mul(k, rtz(trim, 8)), 15)
    self.set("trim_app", app)
    return rtz(mul(app, C.A_PER_M16), 8)

  def mm_tol(self):
    """Mismatch tolerance, 1/16 deg (revision 2, 11a): mm_tol16 + rtz(mm_kw_q16 x |0x406A|, 16)
    + rtz(mm_kt_q16 x |0xFFF8500C|, 16). |x| <= 32767 and k <= Q16, so each product fits s32 (<= 2147418112)."""
    cal = self.cal
    w = iabs(self.rd(C.MOTOR_W, "s16"), C.S16_SYM)
    t = iabs(self.rd(C.DRIVER_T, "s16"), C.S16_SYM)
    base = add(cal.s32("mm_tol16"), rtz(mul(cal.s32("mm_kw_q16"), w), 16))
    if C.REV27_LAYOUT:                # 2.8 round 3: mm_kt left the block (it was 0)
      return base
    return add(base, rtz(mul(cal.s32("mm_kt_q16"), t), 16))

  # ---- stage 1: gate (evaluated after intake/feedback so it sees this tick's frame) -------------------------------
  def g_ok(self):
    """G in range; GINV = floor(2^24/G) is the only cached value. It is re-derived when G changes or when the cached
    pair fails the floor identity GINV*G <= 2^24 < (GINV+1)*G (one multiply; catches a corrupted GINV or g_cached).
    rl_slot and rl_rel_slot are recomputed from flash every tick (two multiplies), so they cannot go stale."""
    g = self.rd(C.G_ADDR, "s16")
    if not self.cal.s32("g_min") <= g <= self.cal.s32("g_max"):
      return False
    ginv = self.st("ginv")
    p = mul(ginv, g, "s64")          # 64-bit (dmuls.l): a corrupted GINV must not overflow the check itself
    self._g_changed = g != self.st("g_cached")
    if g != self.st("g_cached") or not (0 <= p <= (1 << C.GINV_SHIFT) < p + g):
      self._g_changed = True
      ginv = recip24(g)
      self.set("g_cached", g)
      self.set("ginv", ginv)
    # Revision 2.6.4 (P1): both rates capped by code constants, whatever the block holds (the range check refuses a
    # word above them first; the cap is the second, independent barrier).
    if C.REV27_LAW:
      # Revision 2.7: the rate in 1/1024 output unit per tick, capped in code at floor(stock's step x 1024) = 5296;
      # slot step = floor(rl_q10 / (G x 1024) in slot units) = floor(rl_q10 x GINV / 2^24): never above stock's rate.
      self.set("rl_slot", max(1, mul_shr(min(self.cal.s32("rl_q10"), C.RL_Q10_MAX), ginv, C.GINV_SHIFT)))
    else:
      self.set("rl_slot", max(1, mul_shr(min(self.cal.s32("rl_d"), C.RL_D_MAX), ginv, C.SLOT_SHIFT)))
    rel = min(self.cal.s32("rl_release_d"), C.RL_RELEASE_D_MAX)
    # Release rounds UP (revision 2): at least rl_release_d output units per tick at every G. Rounding down, as
    # revision 1 did, made the release up to 1/(n+1) slower than calibrated (766 instead of 575 ticks for rl 3).
    self.set("rl_rel_slot", rtz(add(mul(rel, ginv), (1 << C.SLOT_SHIFT) - 1), C.SLOT_SHIFT) if rel > 0 else 0)
    return True

  def stage_gate(self, inhibit):
    """Reason for this tick, in priority order. Only R_STEERING lets the loop write a non-zero slot."""
    if self.st("cal_state") != 1 or not self.g_ok():
      return C.R_CAL_INVALID
    if self.st("fault"):
      # Revision 2.5.1 D3: the fault word is the reason; one outside {3, 4, 5, 9} (corrupted on a call the state check
      # did not cover, e.g. the stock -> angle call) is a STATE_FAULT, never a reason nibble of its low bits.
      return self.st("fault") if self.st("fault") in STATE_FAULTS else C.R_STATE_FAULT
    if inhibit:
      return C.R_STOCK_INHIBIT
    if self.st("req_mode") != C.MODE_DRIVE:
      return C.R_NO_REQUEST
    if not self.st("armed"):
      return C.R_MODE_SWITCH_PENDING
    if not self.st("ref_latched") or self.rd(C.SAS_INVALID, "u8") == 1:
      return C.R_ANGLE_INVALID
    # Revision 2.8 (the engage reference gate): a run starts only with |THETA - SAS| <= GATE_TOL16 (round 5; was
    # latch_tol16); otherwise ANGLE_INVALID (not latched, tried again every tick). No rate allowance: a
    # run asked for while the wheel turns fast enough to open a lag gap waits for it to slow (availability only).
    # theta16 and the SAS are s16, so the difference is at most 65535 (no s32 risk).
    # Round 5 (review finding 1): the gate has its own code tolerance GATE_TOL16 (2.25 deg), wider than latch_tol16.
    if C.REV27_LAW and not self.st("steering") and iabs(sub(self.st("theta16"), self.rd(C.SAS, "s16"))) > C.GATE_TOL16:
      return C.R_ANGLE_INVALID
    if self.speed_untrusted():
      return C.R_SPEED_INVALID      # revision 2.2: not latched; the next trusted tick re-engages bumplessly
    return C.R_STEERING

  def speed_untrusted(self):
    """Revision 2.2: 0xFFF8A168 set by the stock speed writer (status lost, substitute, or supply window)."""
    return self.rd(C.SPEED_BAD, "u8") != 0

  def reset_loop(self, theta_a):
    """Bumpless state for the next engage: reference pinned to the wheel, no rate, no integral, no authority.
    Revision 2.6.2: the w_op history primed with this call's MOTOR_W read (every caller runs inside fw_tick, so the
    read is the entry snapshot's)."""
    self.set("r_q8", mul(theta_a, C.Q8) if theta_a is not None else 0)
    self.set("v_q8", 0)
    self.set("i_q16", 0)
    self.set("g_auth", 0)
    self.set("gl", C.Q16)
    self.set("law_latched", 0)
    if not C.REV27_LAW:
      self.set("hi_ctr", 0)            # 2.8 round 3: the own raw latch counter is gone (owner 2026-12-10)
    self.set("off_ctr", 0)
    self.set("sat_last", 0)
    if not C.REV27_LAW:
      self.set("clamp_flag", 0)       # 2.8 round 3: TGT_CLAMP is id_flags' alone
    if C.REV27_LAW:
      self.set("hands", 0)
      self.set("h_ctr", 0)
      self.set("hand_ctr", 0)
      self.set("gh", C.Q16)
      self.set("tc_ctr", 0)             # revision 2.8
      self.set("tcf", 0)
    self.set("stall_s", 0)                # revision 3.0
    self.set("s_fall", 0)
    self.wop_reset()                     # revision 2.6.2: the w_op history primed (2.6.0-2.6.1: wop_f = 0)

  def gate_to_zero(self, theta_a, reason):
    """Every non-steering tick in angle mode: slot toward 0 (instant by default), loop reset. Never touches the fade.
    CAL_INVALID is always instant (G and GINV may be meaningless)."""
    self.reset_loop(theta_a)
    self.set("steering", 0)
    self.set("reason", reason)
    self.write_slot(0 if reason == C.R_CAL_INVALID else self.release())

  def release(self):
    """Fall of |slot| toward 0: instant when rl_release_d = 0, else exactly rl_rel_slot per tick, never past 0, never
    a sign change, never an increase."""
    rr, p = self.st("rl_rel_slot"), self.st("slot_consumed")
    if rr == 0:
      return 0
    if p > rr:
      return p - rr
    if p < -rr:
      return p + rr
    return 0

  def write_slot(self, s, g=0):
    """The ssat is defence in depth: every s reaching here is already within +-32767 (tests/test_rev22
    test_write_slot_saturation_is_unreachable; firmware REPORT 7.5 found it an equivalent mutant). release() and
    rate_limit() move from a previous value in -32768..32767 toward a target in +-32767 by >= 1 per tick (rl_slot and a
    non-zero rl_rel_slot are >= 1), CAL_INVALID writes 0, so -32768 can never be the result.
    Revision 2.6.4 (P2): every slot value passes the slew monitor first (slew_ok); a refused one is never written. g is
    this call's G read (the snapshot) on the steering path (steer) and 0 on the gate and state-fault paths, where the
    slot may only fall toward 0 (G 0 is outside MON_G_MIN..MON_G_MAX: every step away from 0 is refused)."""
    if not self.slew_ok(s, g):
      s = self.slew_trip()
    self.mem.wr(C.SLOT, "s16", ssat(s, C.S16_SYM))
    self.set("slot_consumed", s)
    self.set("slot_last", s)
    self.set("mon_slot", s)

  # ---- revision 2.6.4: the slew monitor ---------------------------------------------------------------------------
  def slew_ok(self, s, g):
    """The slot value s may be handed to lkas_output. p = mon_slot, the value handed over on the previous call (the
    cave's write, or stock's own slot after a stock-mode call), from the monitor's own words; g = G as write_slot got
    it. No law state (slot_consumed, rl_slot, rl_rel_slot, GINV) and no calibration word is read. Allowed:
      s == 0                                     (gate to zero: CAL_INVALID, STATE_FAULT, an instant release)
      0 < s <= p or p <= s < 0                   (toward 0, never past it: release ramp, authority 0, fade entry)
      min(|s - p|, |s|) x G <= RL_D_MAX x 1024   (one stock-rate step from p, or from 0: rate limit, engage, the
                                                  first step after a gap or a fade entry)
    and nothing else; the pair mon_slot / mon_cmp broken allows only s == 0, G outside MON_G_MIN..MON_G_MAX only the
    first two lines. slot x G / 1024 is the output in output units (slot = D x 1024 / G), so the third line is
    |step| <= 5 output units per tick, the stock slew."""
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

  def mon_follow_stock(self, slot_entry):
    """A stock-mode call: lkas_output consumes stock's own slot value, so that is what was handed over."""
    self.set("mon_slot", slot_entry)

  def slew_trip(self):
    """A refused slot value: fault 14 latched (the latched-fault path: disarmed, every later call gates to zero until a
    fresh STANDBY), reason 14 on this call's frame (sent at once: the fault rises on this call), and 0 written on this
    call, as stock's own hard-fault exit does. Not the release step: release() reads slot_consumed and rl_rel_slot,
    law words the monitor does not trust (with slot_consumed 0, the later gate calls write 0 too)."""
    self.latch_fault(C.R_SLEW)
    self.set("reason", C.R_SLEW)
    return 0

  # ---- steering path -----------------------------------------------------------------------------------------------
  def interp(self, name, v_raw):
    ax = [self.cal.s32("spd_axis", i) for i in range(C.N_SPD)]
    for i in range(C.N_SPD - 1):
      if v_raw < ax[i + 1]:
        y0, y1 = self.cal.s32(name, i), self.cal.s32(name, i + 1)
        frac = sat(mul(sub(v_raw, ax[i]), self.cal.s32("spd_recip_q16", i)), 0, C.Q16)    # rev 2.4: see interp_frac
        return add(y0, mul_shr(sub(y1, y0), frac, 16))
    return self.cal.s32(name, C.N_SPD - 1)

  # Revision 2.4 (width proof): the interpolation fraction is saturated to 0..Q16. For a validated block it already is
  # (v_raw >= ax[i] once the previous segment was passed, ax[0] = 0 <= v_raw, and (v - a) x floor(2^16 / (b - a)) <
  # 2^16 inside the segment), so the saturation never acts (tests/test_rev24 test_interp_frac_sat_is_a_noop); for a
  # block whose words are each inside their range but no longer consistent (corrupted axis or reciprocal) it keeps
  # every interpolated value within 3 x the table's word bound (width_proof.py).

  def steer(self, theta_a, v_raw):
    if not getattr(self, "_live_ok", False):
      raise SpecError("steering on a call whose words were not range-checked before use")
    fresh = not self.st("steering")
    if fresh:
      self.reset_loop(theta_a)
      self.set("steering", 1)
    dl, stock_binds = self.d_limit()
    # Revision 2.3 P1: the authority table A(v) tightens the saturation of D and of the pre-slot value, nowhere else.
    # It binds (AUTH_CLIP) only when strictly below min(d_max, stock limit); on a tie the older limit is reported, so a
    # table with every entry >= min(d_max, STOCK_TABLE_MAX) changes no bit of 2.2's behaviour or telemetry.
    # Revision 2.8 round 3: A(v) no longer tightens D (auth_limit removed; every 2.8 calibration has A = d_max, the
    # for-car path refuses one that does not); it still clamps the feed-forward (ff_clamp). AUTH_CLIP stays 0.
    a = self.auth_cap(v_raw)
    self._auth_binds = (a < dl) and not C.REV27_LAW
    self._dlim = a if self._auth_binds else dl
    self._stock_binds = stock_binds and not self._auth_binds
    c_a = self.stage_clamp(v_raw)
    self._c = c_a                        # revision 2.9: the clamped target, read by stage_assist (not state)
    # (the 2.7 engage blend left in 2.8 round 3: eng_q8 was 0 at every knot of every 2.7 calibration)
    self.stage_shaper(c_a)
    d, taper_k = self.stage_loop(theta_a, v_raw)
    self.stage_authority()
    gain = self.stage_law(theta_a)
    # Revision 2.7: gain 0 with the latch set is the hand-over (AUTHORITY_ZERO, the slot on the release ramp). A zero
    # that H made (not latched: g_auth >= auth_step > 0 and GL >= law_up > 0 after their stages) is ordinary steering
    # with gain 0: stage_output asks for 0 and the slot goes there at the normal slew (rl_slot), reason STEERING.
    if gain == 0 and (not C.REV27_LAW or self.st("law_latched")):
      self.set("reason", C.R_AUTHORITY_ZERO)
      self.set("sat_last", 0)
      self.write_slot(self.release(), self.rd(C.G_ADDR, "s16"))
      return
    s = self.stage_output(d, gain, taper_k, theta_a)
    # Revision 2.8: the tracking self-check on the slot about to be written; a trip latches TRACK_FAULT and this tick
    # already goes the fault's way (loop reset, the slot on the release ramp from what was delivered)
    if C.REV27_LAW and self.track_check(theta_a, v_raw, s, gain, taper_k):
      self.latch_fault(C.R_TRACK_FAULT)
      n = min(max(self.st("tc_trips"), self.tk_count()) + 1, C.TC_TRIPS_MAX)
      self.set("tc_trips", n)
      self.set("tk", n)
      self.set("tk_cmp", n ^ 0xFF)
      self.gate_to_zero(theta_a, C.R_TRACK_FAULT)
      return
    self.set("reason", C.R_STEERING)
    self.write_slot(s, self.rd(C.G_ADDR, "s16"))

  def stage_clamp(self, v_raw):
    lim = mul(self.cal.u16("clamp_row", v_raw), C.A_PER_TGT)
    lim = min(lim, self.cal.s32("cap_a"))
    t = self.st("tgt_acc")
    c = ssat(t, lim)
    if not C.REV27_LAW:
      self.set("clamp_flag", 1 if c != t else 0)
    if c != t:
      self.set_flag(C.ID_TGT_CLAMP)
    self._lim = lim
    # revision 2.2: the shaper's rate limit at this tick's speed, min(rate_max, rate_row[v]) (jerk-limited table)
    self._rate = self.shaper_rate(v_raw)
    return c

  def stage_blend(self, c_a, v_raw):
    """Revision 2.7 engage blend. The gap between the reference (pinned to the wheel by reset_loop) and the clamped
    target, taken at the engage (steer) and again on every latched tick (the reference is pinned to the wheel there
    too), decays to 0 by eng_q8(v) Q8 A per tick: the target the shaper sees starts on the wheel and closes on the
    real target at a wheel rate set by speed (lateral jerk = v^2 / (L x ratio) x wheel rate), whatever the target does
    meanwhile. eng_q8(v) = 0: no blend. |blend| only shrinks here. The result is saturated to the same clamp as the
    target (stage_clamp's lim), so the reference never leaves the clamp. (Rounds 1-2 also shifted the target by the
    driver's torque here; that yield was removed in round 3.)"""
    if self.st("law_latched"):
      self.set("blend", sub(self.st("r_q8"), mul(c_a, C.Q8)))
      return c_a
    b = self.st("blend")
    step = self.interp_floor("eng_q8", v_raw)
    b = sub(b, ssat(b, step)) if step else 0
    self.set("blend", b)
    return ssat(add(c_a, rtz(b, 8)), self._lim)

  def shaper_rate(self, v_raw):
    return min(self.cal.s32("shaper_rate_max_q8"), self.cal.u16("rate_row", v_raw))

  def interp_floor(self, name, v_raw):
    """Revision 2.3: a speed table interpolated so the result is never above the exact straight line between the two
    knots (rounded toward the lower knot) and never below the lower knot. In each segment it starts from the LOWER
    knot and adds a floored fraction of the rise: with R = floor(2^16 / (b - a)) (spd_recip_q16) the fraction
    floor((distance from the lower knot) x R) / 2^16 is <= the exact fraction, and the product is rounded toward zero
    on a non-negative value (= floor). So y_lo <= result <= exact <= max(y0, y1): never rounded up past the table.
    Constant below 0 (clamped) and above the last knot. Used for the caps (auth_d, ffcap_d), not for the gains."""
    ax = [self.cal.s32("spd_axis", i) for i in range(C.N_SPD)]
    code = C.CODE_TABLES.get(name)     # revision 2.8: a code-constant table at the block's knots
    yv = (lambda i: code[i]) if code is not None else (lambda i: self.cal.s32(name, i))
    for i in range(C.N_SPD - 1):
      if v_raw < ax[i + 1]:
        y0, y1 = yv(i), yv(i + 1)
        if v_raw == ax[i]:
          return y0                   # exactly the knot (the floored fraction would give one unit less)
        if y1 >= y0:
          frac = sat(mul(sub(v_raw, ax[i]), self.cal.s32("spd_recip_q16", i)), 0, C.Q16)
          return add(y0, mul_shr(sub(y1, y0), frac, 16))
        frac = sat(mul(sub(ax[i + 1], v_raw), self.cal.s32("spd_recip_q16", i)), 0, C.Q16)
        return add(y1, mul_shr(sub(y0, y1), frac, 16))
    return yv(C.N_SPD - 1)

  def auth_cap(self, v_raw):
    """Revision 2.3 P1: A(v), output units, from auth_d (1 <= A <= d_max at every knot, validate_cal)."""
    return self.interp_floor("auth_d", v_raw)

  def flags(self):
    """The option flags: the block's word, or (2.8 round 3, the word left the block) both options on."""
    return (C.FLAG_WOP_LPF | C.FLAG_FF_CAP) if C.REV27_LAYOUT else self.cal.s32("flags")

  def ff_cap(self, v_raw):
    """Revision 2.3 P2: F(v), output units, from ffcap_d (F <= A at every knot), or None when FLAG_FF_CAP is clear."""
    if not self.flags() & C.FLAG_FF_CAP:
      return None
    return self.interp_floor("ffcap_d", v_raw)

  def set_flag(self, bit):
    self.set("id_flags", self.st("id_flags") | bit)

  def d_limit(self):
    """(d_lim, stock_binds): the saturation of D and of the pre-slot value, min(d_max, stock limit). The stock limit is
    read from 0xFFF8504E (previous output-path tick's value, see consts.STOCK_LIM) and believed only in
    1..STOCK_TABLE_MAX; outside it STOCK_TABLE_MAX is used. Never above d_max: it only tightens."""
    d_max = self.cal.s32("d_max")
    lim = self.rd(C.STOCK_LIM, "s16")
    if not 1 <= lim <= C.STOCK_TABLE_MAX:
      lim = C.STOCK_TABLE_MAX
    return min(d_max, lim), lim < d_max

  def stage_shaper(self, c_a):
    """v += K1*(c - r) - K2*v (Q16 coefficients, Q8 state), rate and acceleration saturated. Revision 2: while moving
    toward the clamp edge, |v| is cut to |v_prev| - acc_max once the remaining distance no longer lets it stop at
    acc_max (|v| (|v| - a) > 2 a (dist - |v|)), so the reference decelerates into the edge instead of stopping in
    one tick. The hard stop (r saturated to the clamp, v = 0) stays as the backstop: r is never outside the clamp.
    Revision 2.2: the rate saturation is min(rate_max, rate_row[v]) (stage_clamp), panda's jerk limit by speed; when
    the speed rises and the row falls below |v|, |v| is cut to the row at once (a deceleration, never a speed-up)."""
    r, v_old = self.st("r_q8"), self.st("v_q8")
    a = self.cal.s32("shaper_acc_max_q8")
    e = sub(mul(c_a, C.Q8), r)
    acc = sub(mul_shr(self.cal.s32("shaper_k1"), e, 16), mul_shr(self.cal.s32("shaper_k2"), v_old, 16))
    acc = ssat(acc, a)
    v = ssat(add(v_old, acc), self._rate)
    lim8 = mul(self._lim, C.Q8)
    at_clamp = False
    if v != 0:
      sg = 1 if v > 0 else -1
      av = iabs(v)
      dist = sub(lim8, mul(sg, r))
      if mul(sub(av, a), av, "s64") > mul(mul(2, a), sub(dist, av), "s64"):
        av = min(av, max(0, sub(mul(sg, v_old), a)))
        v = mul(sg, av)
        at_clamp = True
    r = add(r, v)
    if r > lim8 or r < -lim8:
      r = ssat(r, lim8)
      v = 0
    if at_clamp or r == lim8 or r == -lim8:
      self.set_flag(C.ID_SHAPER_CLAMP)
    if C.REV30 and C.REV31:
      # Revision 3.1 (ERRATA Q6): the reference crossed zero on this update (the old and the new r_q8 strictly on
      # opposite sides; 0 on either side is no crossing) while moving faster than v_freeze (a manoeuvre: the integrator
      # is frozen and would carry the last curve's correction into the mirrored one with the wrong sign; a wiggle
      # about centre on a straight is slower, and there the integrator holds the road's bias and keeps it): the
      # integrator keeps at most I_ZC output units. Here, not in stage_loop: the old r is in hand and no state is
      # needed.
      r_old = self.st("r_q8")
      if ((r_old > 0 and r < 0) or (r_old < 0 and r > 0)) and iabs(v) > self.cal.s32("v_freeze_q8"):
        self.set("i_q16", ssat(self.st("i_q16"), C.I_ZC * C.Q16))
    self.set("r_q8", r)
    self.set("v_q8", v)

  def taper(self, theta_a):
    """Lock taper k (Q16): full inside, 0 at taper_zero_a."""
    room = sub(self.cal.s32("taper_zero_a"), iabs(theta_a))
    if room <= 0:
      return 0
    return min(C.Q16, mul(room, self.cal.s32("taper_slope_q16")))

  def stage_wop(self):
    """w_op for the inner loop (0x406A units, op sign) from this call's MOTOR_W read and the history; shifts the history.
    Called once per steering tick, from stage_loop."""
    cal = self.cal
    m = self.rd(C.MOTOR_W, "s16")
    # Revision 2.6 (rev7_verify final, R8): with FLAG_WOP_LPF, w_op is low-passed in the cave before it meets the inner
    # loop gain; the motor-speed noise (0.6-0.8 deg/s white on each read, ident 2026-12-08) would otherwise put a kd of
    # 8-10 counts per deg/s on the rate limit most of the time. Revision 2.6.2 (control/wopf_2026-12-08): the 2.6.0
    # one-pole IIR (wop_f += rtz(w_op - wop_f, 2)) kept every read in its state for ever, so one differing read on a
    # refused frame changed the control state for as long as the run lasted (A86 part (d)). The low-pass is now the FIR
    # WOP_FIR_W over this read and the WOP_NH before it (wop_h*), rounded half away from zero, so odd in the motor word;
    # a read leaves the block after WOP_NH more calls. The history shifts on every steering tick, flag set or clear;
    # with the flag clear the loop uses raw w_op.
    w_op = -m
    if self.flags() & C.FLAG_WOP_LPF:
      s = mul(C.WOP_FIR_W[0], m)
      for k in range(C.WOP_NH):
        s = add(s, mul(C.WOP_FIR_W[k + 1], self.st(f"wop_h{k}")))
      h = 1 << (C.WOP_FIR_SHIFT - 1)
      w_op = -rtz(add(s, h if s >= 0 else -h), C.WOP_FIR_SHIFT)
    for k in range(C.WOP_NH - 1, 0, -1):
      self.set(f"wop_h{k}", self.st(f"wop_h{k - 1}"))
    self.set("wop_h0", m)
    self._wop = w_op                                      # harness-visible copy for the property tests (not state)
    return w_op

  def wop_reset(self):
    """Revision 2.6.2 (spec_review_261 finding 4: a filter started from 0 under-damps an engage with the wheel already
    turning): the w_op history primed with this call's MOTOR_W read, so the first steering tick's w_op is the raw read.
    Called from reset_loop, which only runs inside fw_tick (the read is the entry snapshot's)."""
    m = self.rd(C.MOTOR_W, "s16")
    for k in range(C.WOP_NH):
      self.set(f"wop_h{k}", m)

  def stage_loop(self, theta_a, v_raw):
    cal = self.cal
    r, v = self.st("r_q8"), self.st("v_q8")
    e = ssat(sub(rtz(r, 8), theta_a), cal.s32("e_sat_a"))
    w_op = self.stage_wop()
    w_ff = mul_shr(v, cal.s32("rate_a2w_q8"), 16)
    if not C.REV27_LAYOUT:              # 2.8 round 3: kff (1.0 at every knot) left the block
      w_ff = mul_shr(w_ff, self.interp("kff_q16", v_raw), 16)
    i_term = rtz(self.st("i_q16"), 16)
    # Revision 2.6: the PD fallback (FLAG_LOOP_PD, bit 0 up to 2.5.4) is removed; the cascade is the only loop.
    w_ref = ssat(add(mul_shr(self.interp("kpo_q16", v_raw), e, 16), w_ff), cal.s32("w_ref_max"))
    ew = ssat(sub(w_ref, w_op), cal.s32("ew_sat"))
    d = add(mul_shr(self.interp("kpi_q16", v_raw), ew, 16), i_term)
    d = add(d, self.ff_dlim(self.stage_ff(v_raw)))
    ast = 0
    if C.REV27_LAW:
      # Revision 2.8: an assisting hand gets no output against it (the demand floored at 0 in the direction of travel)
      ast, dr = self.stage_assist(theta_a, v_raw)
      if ast and ((dr > 0 and d < 0) or (dr < 0 and d > 0)):
        d = 0
    dlim = self._dlim
    taper_k = self.taper(theta_a)
    t_abs = iabs(self.rd(C.DRIVER_T, "s16"), C.S16_SYM)
    sv = 0
    if C.REV30:
      sv = self.stall_term(d, e, w_ref, w_op, dlim, taper_k, t_abs, ast)
      d = add(d, sv)
    self.set("d_pre", d)
    d_sat = ssat(d, dlim)
    if d_sat != d:
      self.set_flag(C.ID_D_SAT)
      if self._stock_binds:
        self.set_flag(C.ID_STOCK_CLIP)
      if self._auth_binds:
        self.set_flag(C.ID_AUTH_CLIP)
    # Revision 2.6 (rev7_verify H): directional saturation freeze. D past the limit freezes the integrator only while
    # the error would push it further out (d > dlim and e > 0, or d < -dlim and e < 0; ki >= 0, so the step has the
    # sign of e); unwinding is never frozen. The rate-limit freeze (sat_last) is gone. v_freeze, the driver, authority,
    # taper (2.2: outward only) and latch freezes are unchanged.
    sat_out = (d > dlim and e > 0) or (d < -dlim and e < 0)
    frozen = (t_abs > cal.s32("t_freeze") or self.st("g_auth") < C.Q16 or iabs(v) > cal.s32("v_freeze_q8")
              or sat_out or self.taper_freezes(taper_k, d_sat, theta_a) or self.st("law_latched")
              # revision 2.7: frozen while H holds the gain below full (the previous tick's gh: stage_law runs after
              # this stage), so the integrator does not wind up against the hand and the hand-back is bumpless
              or (C.REV27_LAW and self.st("gh") < C.Q16)
              or ast                         # revision 2.8: frozen while an assisting hand carries the wheel
              # revision 3.0: and while the stall term is on (at the limit, as sat_out)
              or (C.REV30 and sv != 0))
    if C.REV30 and (sat_out or sv != 0):
      self.set_flag(C.ID_AT_LIMIT)          # revision 3.0 (F4)
    i = self.st("i_q16")
    if not frozen:
      # Revision 2.6: the integrator sees the error saturated to +-E_INT_SAT (1 deg)
      step = ssat(mul_shr(self.interp("ki_q16", v_raw), ssat(e, C.E_INT_SAT), 0), cal.s32("i_step_max_q16"))
      if C.REV30 and C.REV31 and ((i > 0 and e < 0) or (i < 0 and e > 0)) and iabs(e) > C.I_FAST_E_A:
        # Revision 3.1 (ERRATA Q6): the integrator opposes an error above I_FAST_E_A (it holds a correction learned on
        # the other side of a reversal): it unwinds I_FAST times as fast and stops at zero. Sign tests, not i x e
        # (that product leaves s32).
        step = mul(step, C.I_FAST)
        if (i > 0 and add(i, step) < 0) or (i < 0 and add(i, step) > 0):
          step = -i
      i = add(i, step)
    # i_max is a speed table (revision 2); revision 2.6 also bounds it by this tick's dlim = min(d_max, stock limit,
    # A(v)) (no gain, authority, law or taper term is in dlim), so |I| <= min(i_max(v), dlim) on every steering tick,
    # frozen or not.
    self.set("i_q16", ssat(i, min(self.interp("i_max_q16", v_raw), mul(dlim, C.Q16))))
    return d_sat, taper_k

  def free_to_push(self, taper_k, t_abs, ast):
    """Revision 3.0: none of the integrator's hand, gain and lock freezes (no hand over t_freeze, full authority,
    the previous tick's H gain full, not latched, no assisting hand, outside the lock taper)."""
    return (t_abs <= self.cal.s32("t_freeze") and self.st("g_auth") >= C.Q16 and self.st("gh") >= C.Q16
            and not self.st("law_latched") and not ast and taper_k >= C.Q16)

  def stall_term(self, d, e, w_ref, w_op, dlim, taper_k, t_abs, ast):
    """Revision 3.0 (F2, PLAN.md 1a, proven by replay of tester Y 00000187 and a96a 0000011d). With the wheel still
    and the outer loop out of range (w_ref at +-w_ref_max with the sign of e), D = kpi x w_ref_max + I + FF falls
    short of dlim at crawl speed (0.173 x 6425 = 1108 of 1724), and a feed-forward or integrator of the other sign
    takes it to 30-75 %. A stall is: the wheel still (|w_op| <= STALL_W), |e| >= STALL_E_A and w_ref at sign(e) x
    w_ref_max (the reference may be moving either way: tester Y's stall is the reference coming back while still far
    past the wheel, kv of the other sign). S fills exactly the gap and no more: it grows by STALL_STEP a tick toward
    sign(e) while the stall holds, falls by STALL_DECAY a tick otherwise, is 0 at once on a sign change of e or any freeze of
    free_to_push, and is cut every tick to the room left, 0 <= sign(e) x S <= dlim - sign(e) x D. So D + S never
    passes dlim the way of e, D_SAT and STOCK_CLIP keep their meaning, and the output envelope is 2.9's.
    Returns S (written to stall_s)."""
    s = self.st("stall_s")
    sg = 1 if e > 0 else (-1 if e < 0 else 0)
    if sg == 0 or not self.free_to_push(taper_k, t_abs, ast) or mul(s, sg) < 0:
      s = 0
    else:
      wmax = self.cal.s32("w_ref_max")
      # revision 3.0 predictive release: the reference closing on the wheel (rate c, A/256 a tick) reaches it in
      # |e| x 256 / c ticks; S at the release step (rl_release_d a tick) needs |S| / rl_release_d. Once the first is
      # within STALL_LEAD times the second, the tick is not a stall and S decays, so it is gone when the reference
      # arrives (a slow return, tester Y's, keeps it).
      c = mul(-sg, self.st("v_q8"))
      rel = max(1, min(self.cal.s32("rl_release_d"), C.RL_RELEASE_D_MAX))
      closing = c > 0 and mul(mul(iabs(s), c), C.STALL_LEAD) >= mul(mul(iabs(e), C.Q8), rel)
      if iabs(w_op) <= C.STALL_W and iabs(e) >= C.STALL_E_A and w_ref == mul(sg, wmax) and not closing:
        s = add(s, mul(sg, C.STALL_STEP))
      else:
        a = max(0, sub(mul(s, sg), C.STALL_DECAY))
        s = mul(sg, a)
      room = max(0, sub(dlim, mul(sg, d)))
      s = mul(sg, min(mul(s, sg), room))
    self.set("stall_s", s)
    if s != 0:
      self.set("s_fall", 1)
    return s

  def stage_assist(self, theta_a, v_raw):
    """Revision 2.8 (owner 2026-12-10: "assist the angle steering in its direction of travel without counting as
    override"). Direction of travel dr = the sign of the shaped reference (this tick's r_q8) beyond ast_db from centre;
    0 inside it (a straight: every push is counter-torque, a lane-change nudge stays an override). The position, not
    the rate: the reference's rate changes sign at every plan wiggle and at every turn exit, the moments a hand is most
    likely on the wheel, and the shaper bounds how fast r can cross the band. ASSIST (returned, and tcf bit 0) = ast_t
    > 0, dr != 0, the hand above ast_t pushing the dr way, and the wheel past the reference by at most ast_a(v) (short
    of it counts too). Returns (ast, dr). Writes tcf (bit 1 AT_LIMIT cleared: track_check sets it later this tick)."""
    cal = self.cal
    tm = self.rd(C.DRIVER_T, "s16")
    at = cal.s32("ast_t")
    db = C.AST_DB
    ast, hd = 0, 0
    if at > 0 and iabs(tm, C.S16_SYM) > at:
      hd = 1 if tm < 0 else -1                  # the hand's direction, op sign (T < 0 pushes op-positive)
      aa = self.interp_floor("ast_a", v_raw)
      # Revision 2.9 (tester drive, route A 328 s): judged on the shaped reference AND on the clamped target this tick; the
      # hand assists when either is beyond ast_db on the hand's side and the wheel is past it by at most ast_a(v). With
      # the target alone the hand counts as soon as the target has come round to the driver's side, while the shaped
      # reference still lags it.
      for ref in (rtz(self.st("r_q8"), 8), self._c if C.REV29 else None):
        if ref is None:
          continue
        dr = 1 if ref > db else (-1 if ref < -db else 0)
        if dr == hd and mul(sub(theta_a, ref), dr) <= aa:
          ast = 1
    self.set("tcf", ast)
    return ast, (hd if ast else 0)

  def track_check(self, theta_a, v_raw, s, gain, taper_k):
    """Revision 2.8 tracking self-check (TRACK_FAULT). Judged from what the EPS knows exactly: the reference r, the
    wheel theta and its rate, the slot s about to be written (output units = s x G / 1024), the limit dlim = min(d_max,
    stock ceiling at this speed, A(v)), the slew limiter (sat_last, this tick), the gain (authority, post-latch ramp,
    H), the hand, the lock taper. Leaky counter tc_ctr: -1 inside the band |r - theta| <= tc_band_a(v); outside it held
    when explained, else +1, or +tc_kw when the delivered output pushes away from r by more than dlim / 8 with the
    limiter idle (revision 3.1, ERRATA Q2: and by more than this tick's feed-forward pushes away from r; an outward
    output no larger than the hold the law itself asks for at r counts 1). True (trip) at tc_n. Explained: gain < Q16;
    the hand above tc_t holding the wheel away from r; ASSIST;
    taper < Q16; the wheel approaching r faster than tc_w; AT_LIMIT (delivered toward r >= tc_frac_q8 / 256 x dlim, or
    the limiter active) with a plausible stall (speed <= tc_v0, or the push outward with |theta| >= tc_stall_a(v): an
    inward push at the limit, or an outward one with the wheel nearer centre than any stall the plant shows, is not).
    Revision 3.1 (ERRATA Q3, owner 2026-12-14 "Full hold"): also explained while the slew limiter is bringing the
    output round: limiter active, the delivered output still pushing away from r, this tick's demand d_pre toward r.
    Sets tcf bit 1 (AT_LIMIT, telemetry). tc_n = 0: off (nothing counted, AT_LIMIT 0)."""
    cal = self.cal
    n = cal.s32("tc_n")
    if n == 0:
      return False
    ra = rtz(self.st("r_q8"), 8)
    e = sub(ra, theta_a)
    tw = 1 if e > 0 else -1
    dlim = self._dlim
    p = mul(s, self.rd(C.G_ADDR, "s16"))           # slot x G: output units x 1024, native sign (op = -p)
    dtw = p if tw < 0 else -p                       # delivered toward r, units x 1024
    rl = self.st("sat_last")
    lim = rl == 1 or dtw >= mul(C.TC_FRAC_Q8 * 4, dlim)
    c = self.st("tc_ctr")
    tm, tt = self.rd(C.DRIVER_T, "s16"), cal.s32("hands_t_on")
    # a hand pushing the wheel away from the reference (holding it short, or leading it past) above the HANDS press
    # level explains an error up to hb (band to TWICE the band, scaled with the hand; s4: a 25-count hand on a working
    # EPS moves the wheel 8 / 3.8 / 2.7 / 2.1 / 1.3 deg at 18 / 40 / 55 / 75 / 110 km/h, under 2 x 10 / 5 / 3 / 2 / 1.5),
    # and only while the delivered output is not itself pushing away from the reference (dtw >= 0): then the counter
    # leaks as inside the band. From 15 counts against an output toward r the counter holds (driver hold, round 4).
    hand = (tm > tt and tw > 0) or (tm < -tt and tw < 0)
    band = self.interp_floor("tc_band_a", v_raw)
    # 2.8 round 4 (review finding 3): the allowance grows with the hand, band at hands_t_on up to 2 x band at h_lo
    # (s4: a 25-count hand deflects a working EPS by 0.73-0.93 x band, so a smaller hand explains less). With
    # h_lo <= hands_t_on the divisor is 1: 2 x band for any hand over hands_t_on. band x x <= 3200 x 768 < 2^24.
    hb = 2 * band
    if hand:
      dd = max(cal.s32("h_lo") - tt, 1)
      x = min(mul(tm, tw) - tt, dd)
      hb = add(band, udiv24(mul(band, x), dd))
    if mul(tm, tw) >= C.TC_HOLD_T and dtw > 0:
      # 2.8 round 4 (owner, review finding 4): the driver holds the wheel against the output at 15 counts or more:
      # the error is the driver's. Hold the counter (no count, no drain); the hand-over law is unchanged
      pass
    elif iabs(e) <= band or (hand and dtw >= 0 and iabs(e) <= hb):
      c = max(c - 1, 0)
    else:
      w, tcw = -self.rd(C.MOTOR_W, "s16"), C.TC_W
      appr = w > tcw if tw > 0 else w < -tcw
      # outward and at least tc_stall_a(v) from centre: theta x tw >= stall (|theta| when the push is outward)
      stall = lim and (v_raw <= C.TC_V0 or mul(theta_a, tw) >= self.interp_floor("tc_stall_a", v_raw))
      # a hand leading the wheel past the reference while the output pushes away from it by no more than the
      # reference feed-forward does (KS x r + KF + kv, built from r alone, holding the turn the driver is taking
      # further; the feedback part is toward r): the driver is steering, hold. A push away beyond the feed-forward
      # is not explained and counts (2.8 round 3; owner rule "an assisting hand never faults", replay "helping hand
      # 80-83")
      ffw = mul(self._ffo * tw, 1024)        # this tick's feed-forward toward r, units x 1024 (< 0: it pushes away)
      led = hand and dtw < 0 and dtw >= ffw
      # Revision 3.1 (Q3; a 30 km/h S-curve after a stall at the limit): the output still pushes away from r, the
      # demand is already toward r and the slew limiter is bringing the slot round at its full rate. The EPS is doing
      # all it may and the wheel cannot follow before the output has crossed zero: hold. Bounded: the limiter takes
      # the slot from the limit through zero in a fixed time, after which dtw >= 0 and the tick is judged as before.
      unw = C.REV30 and C.REV31 and rl == 1 and dtw < 0 and mul(self.st("d_pre"), tw) > 0
      if not (gain < C.Q16 or (self.st("tcf") & 1) or taper_k < C.Q16 or appr or stall or led or unw):
        wrong = rl == 0 and dtw < -(dlim * 128)
        if C.REV30 and C.REV31:
          # Revision 3.1 (Q2): and beyond the feed-forward's own push away from r. With the wheel past r on the
          # feed-forward's side, an outward output up to the feed-forward is the hold the law asks for at r, not a
          # wrong-way push. A feed-forward toward r (ffw >= 0) changes nothing: dtw < 0 <= ffw.
          wrong = wrong and dtw < ffw
        c = add(c, C.TC_KW if wrong else 1)
    self.set("tc_ctr", c)
    return c >= n

  def taper_freezes(self, taper_k, d_sat, theta_a):
    return taper_k < C.Q16 and ((d_sat > 0 and theta_a > 0) or (d_sat < 0 and theta_a < 0))

  def stage_ff(self, v_raw):
    """Reference feed-forward (revision 2): KS(v) x r + KF(v) x sat(v_shaped / knee, +-1), output units, op sign.
    Built from the shaped reference r and its rate only (no measured signal), so it is odd in (r, v) and adds no loop
    gain. It enters D before the saturation, so gain, authority, law, taper, d_lim and the rate limit act on it like
    on the rest of D. All-zero tables give exactly 0.
    Revision 2.3 P2: with FLAG_FF_CAP set, the sum is saturated to +-F(v) before it joins D, so the KS/KF part is
    |.| <= F(v) on every steering tick whatever KS, KF and the reference are. With the flag clear nothing changes (2.2).
    Revision 2.6.1: plus the target-rate term kv = ssat(rtz(kv(v) x v, 16), kv_sat), v = this tick's shaped rate
    (v_q8, after stage_shaper), AFTER the cap: it is not counted against F(v) and has its own saturation kv_sat. It is
    odd in v (interp of a non-negative table, rtz product, symmetric saturation), 0 with kv_q16 = 0 or kv_sat = 0, and
    enters D before d_sat like the rest of the feed-forward, so the gain, the law, the taper, d_lim, the output
    saturation and the rate limit act on it exactly as on the rest of D.
    The bound of the whole feed-forward with FLAG_FF_CAP set is therefore |FF| <= F(v) + kv_sat, not F(v): the 2.3
    sentence "the feed-forward alone never asks for more than the authority cap" held up to 2.6.0 only
    (spec_review_261 finding 1). Revision 2.6.2 ties the sum to A(v) at the knots with the cross rule ffcap_le_auth,
    ffcap_d[i] + (kv_q16[i] > 0 ? kv_sat : 0) <= auth_d[i] at every knot i (validate_cal and the cave's cal_ok). It is a
    knot rule: at a knot speed |FF| <= A(v), and on a segment whose two knots both have kv > 0 (or both kv = 0) the
    interpolation keeps F(v) + kv_sat (or F(v)) <= A(v). On a segment from a knot with kv > 0 to one with kv = 0 it does
    not: there the kv term is min(kv_sat, |kv(v) x v| >> 16) with kv(v) falling to 0, and F(v) + that term can exceed
    A(v) (cal_target_r8k: by up to 219 units at v_raw 116, between the 80 and 120 knots, at the 250 deg/s rate cap).
    d_sat still bounds D, with the feed-forward in it, by dlim <= A(v) on every steering tick.
    Revision 2.6.3 (ERRATA N2): the whole feed-forward, capped part plus kv, is then saturated to +-A(v), the same
    interp_floor(auth_d, v_raw) that steer() takes for dlim (ff_clamp). So on every steering tick, at every speed,
    flag set or clear: |FF| <= A(v) <= d_max, and with FLAG_FF_CAP set |FF| <= min(F(v) + kv_sat, A(v)). The clamp is
    the identity whenever |capped FF + kv| <= A(v); it binds only where F(v) + |kv| (or, flag clear, |KS r + KF|
    + |kv|) exceeds A(v), which the knot rule ffcap_le_auth rules out at the knots but not between them (the 219 units
    above). ffcap_le_auth stays: it keeps the clamp idle at the knots, the clamp covers the segments.
    Revision 3.1 (ERRATA Q1): stage_loop then saturates the result to +-dlim of this tick (ff_dlim), so what joins D
    is |FF| <= min(A(v), dlim) <= min(d_max, STOCK_TABLE_MAX): no part of the feed-forward is beyond D's saturation.
    This method itself is unchanged."""
    cal = self.cal
    r_a = rtz(self.st("r_q8"), 8)
    ff_s = mul_shr(self.interp("ks_q16", v_raw), r_a, 16)
    frac = ssat(mul_shr(self.st("v_q8"), cal.s32("ff_knee_recip_q24"), 8), C.Q16)
    ff_f = mul_shr(self.interp("kf_d", v_raw), frac, 16)
    ff = add(ff_s, ff_f)
    cap = self.ff_cap(v_raw)
    self._ff = ff if cap is None else ssat(ff, cap)      # harness-visible copy for the property tests (not state)
    self._kv = self.kv_term(v_raw)                        # harness-visible copy (not state)
    self._ffk = add(self._ff, self._kv)                   # harness-visible copy before the 2.6.3 clamp (not state)
    self._ffo = self.ff_clamp(self._ffk, v_raw)        # harness-visible copy, read by track_check (not state)
    return self._ffo

  def ff_clamp(self, ff, v_raw):
    """Revision 2.6.3: the total feed-forward saturated to +-A(v) (auth_cap, 1 <= A <= d_max)."""
    return ssat(ff, self.auth_cap(v_raw))

  def ff_dlim(self, ff):
    """Revision 3.1 (ERRATA Q1): stage_ff's result saturated to +-dlim, this tick's saturation of D (steer: min(d_max,
    stock limit), >= 1), so the feed-forward that joins D is |FF| <= min(A(v), dlim). A(v) stopped binding in 2.8
    (auth_d = d_max on every block, cross rule auth_at_limit); since then the feed-forward could lie beyond the limit
    D is cut to, where the feedback cannot act on it (first V5 drive: KS x r at 2 to 3 times the stock limit through
    a reversal). Applied in stage_loop, where the cave has dlim (cave.c: in->ff = ssat(stage_ff(v_raw), in->dlim)).
    Rewrites _ffo, the copy track_check reads. With REV31 off the identity."""
    if C.REV30 and C.REV31:
      ff = ssat(ff, self._dlim)
      self._ffo = ff
    return ff

  def kv_term(self, v_raw):
    """Revision 2.6.1: ssat(rtz(kv(v) x v_q8, 16), kv_sat), output units. |kv(v)| <= 3 x KV_MAX_Q16 even on a block
    whose axis is corrupted but in range (interp, width_proof) and |v_q8| <= RATE_CAP_Q8, so the product stays below
    2^31 before the shift."""
    kv = mul_shr(self.interp("kv_q16", v_raw), self.st("v_q8"), 16)
    return ssat(kv, self.cal.s32("kv_sat"))

  def stage_authority(self):
    """Authority 0 -> Q16 in auth_step_q16 steps (85 ticks), dropped to 0 by gate_to_zero. While steering it also
    completes the stock fade if it is still ramping (state 1): lkas_output reads the gain after us."""
    self.set("g_auth", min(C.Q16, add(self.st("g_auth"), self.cal.s32("auth_step_q16"))))
    if self.rd(C.FADE_STATE, "u8") == 1:
      gain_in = self.rd(C.FADE_GAIN, "s16")
      self.mem.wr(C.FADE_INTEG, "s32", C.FADE_FULL_INTEG)
      self.mem.wr(C.FADE_GAIN, "s16", C.FADE_FULL_GAIN)
      if gain_in < C.FADE_FULL_GAIN:
        self.fade_entry(max(0, gain_in))

  def fade_entry(self, gain_in):
    """Revision 2.4: when the cave forces the stock fade full from below full, its rate-limit reference becomes what
    stock actually delivered on the previous tick, slot_consumed x gain / 0x400 (truncated toward 0) [inference: the
    fade gain scales the output, 13_angle_mode_port.md], so the output moves at most rl_d per tick from there instead
    of stepping to the unfaded slot. After any gap lkas_reset_ctrl has zeroed gain and slot, so the reference is 0 and
    the output rises from 0 at the rate limit; on a stock re-activation from a part-decayed fade it continues from the
    delivered output (no step either way)."""
    sc = self.st("slot_consumed")
    self.set("slot_consumed", (abs(sc) * gain_in >> 10) * (1 if sc >= 0 else -1))

  def law_gt(self, t):
    cal = self.cal
    t0, t1, t2, t3 = (cal.s32("law_t0"), cal.s32("law_t1"), cal.s32("law_t2"), cal.s32("law_t3"))
    sh, fl = cal.s32("law_shelf_q16"), cal.s32("law_floor_q16")
    if t <= t0:
      return C.Q16
    if t < t1:
      return max(sh, sub(C.Q16, mul_shr(sub(t, t0), cal.s32("law_s01_q16"), 16)))
    if t <= t2:
      return sh
    if t < t3:
      return max(fl, sub(sh, mul_shr(sub(t, t2), cal.s32("law_s23_q16"), 16)))
    return fl

  def stage_law(self, theta_a):
    """Override law (Honda B.9 structure): GL follows GT(|T|), down fast, up slow; latch to 0 after law_latch_n
    ticks above law_hi with the reference pinned to the wheel; release after law_release_n ticks below law_toff.
    Returns the output gain min(g_auth, GL), Q16."""
    cal = self.cal
    if C.REV27_LAW:
      return self.stage_law27(theta_a)
    t = iabs(self.rd(C.DRIVER_T, "s16"), C.S16_SYM)
    if not self.st("law_latched"):
      hi = min(self.st("hi_ctr") + 1, 255) if t > cal.s32("law_hi") else 0
      self.set("hi_ctr", hi)
      if hi >= cal.s32("law_latch_n"):
        self.set("law_latched", 1)
        self.set("off_ctr", 0)
        self.set("gl", 0)
    else:
      off = min(self.st("off_ctr") + 1, 255) if t < cal.s32("law_toff") else 0
      self.set("off_ctr", off)
      if off >= cal.s32("law_release_n"):
        self.set("law_latched", 0)
        self.set("hi_ctr", 0)
    if self.st("law_latched"):
      self.set("gl", 0)
      self.set("r_q8", mul(theta_a, C.Q8))
      self.set("v_q8", 0)
      self.set("i_q16", 0)
      self.set("rej", 0)
      self.set("since_acc", 0)
      self.set("jump_credit", 0)
      return 0
    gt, gl = self.law_gt(t), self.st("gl")
    if gt < gl:
      gl = max(gt, sub(gl, cal.s32("law_dn_q16")))
    else:
      gl = min(gt, add(gl, cal.s32("law_up_q16")))
    self.set("gl", gl)
    return min(self.st("g_auth"), gl)

  def stage_law27(self, theta_a):
    """Revision 2.7. No gain ramp: the output gain is min(g_auth, GL, GH), GL only rising (law_up per tick, after a
    latch release), GH from stage_h. The cave's own latch is mandatory and has two triggers. (a) Its own
    leaky counter: ticks on which |T| > law_hi (raw) AND the hand opposes the DELIVERED output (T and slot_consumed of
    opposite sign), minus 1 per tick that does not count; latch at law_latch_n (a feel word). It is NOT a bound on stock's exit:
    stock counts on its low-passed |T| and a wobbling or pulsed hand keeps stock counting while this one leaks
    [review 2 finding 1]. (b) Round 4: stock's own exit counter, read (STOCK_OVR_CNT, this tick's value: lkas_override
    0x4AD8A runs before the cave); latch when it reaches law_stock_n. That is the bound: stock's count can pass
    law_stock_n only by the ticks of the release ramp (cross rule hand_over, 350 < 375), for any hand. With nothing
    delivered (H holding the gain at 0) neither counts: that state is bounded by the output being 0. Latched: gain 0,
    AUTHORITY_ZERO, the slot on the release ramp, the reference pinned to the wheel, the integrator 0; released after
    law_release_n ticks with |T| < law_toff (either direction), then GL ramps back.
    Hands-on level (state `hands` = the wire's HANDS): 3 latched; 1 pressed (|T| > hands_t_on on hands_n_on
    consecutive ticks; held until hands_n_off consecutive ticks at or below hands_t_off); 0 none. 2 is never set."""
    cal = self.cal
    tm = self.rd(C.DRIVER_T, "s16")
    t = iabs(tm, C.S16_SYM)
    if not self.st("law_latched"):
      # 2.8 round 3 (owner 2026-12-10): the only hand-over latch is stock's own exit counter (0xFFF85C76, this tick's
      # value, read only) at law_stock_n; the cave's raw counter (law_hi, law_latch_n, hi_ctr) is gone
      if self.rd(C.STOCK_OVR_CNT, "u16") >= cal.s32("law_stock_n"):
        self.set("law_latched", 1)
        self.set("off_ctr", 0)
    else:
      # Revision 2.9 (tester drive, route A 292 / 328 s): a hand that ASSISTS (stage_assist, this tick) counts toward the
      # release like a quiet one, once the slot is 0 or on the hand's side: then stock's exit counter is 0 (it counts
      # only while the hand and the previous slot are strictly opposite), so the hand-over bound starts afresh
      sc = self.st("slot_consumed")
      quiet = t < cal.s32("law_toff")
      agree = C.REV29 and (self.st("tcf") & 1) and not ((tm > 0 and sc < 0) or (tm < 0 and sc > 0))
      off = min(self.st("off_ctr") + 1, 255) if (quiet or agree) else 0
      self.set("off_ctr", off)
      if off >= cal.s32("law_release_n"):
        self.set("law_latched", 0)
    # hands-on level. 2.8 round 3: latched only (3 or 0); the press level (1) left with its words (logs only)
    h, c = self.st("hands"), self.st("hand_ctr")
    if C.REV27_LAYOUT:
      h, c = (3 if self.st("law_latched") else 0), self.st("hand_ctr")
    elif h:
      c = min(c + 1, 255) if t <= cal.s32("hands_t_off") else 0
      if c >= cal.s32("hands_n_off"):
        h, c = 0, 0
    else:
      c = min(c + 1, 255) if t > cal.s32("hands_t_on") else 0
      if c >= cal.s32("hands_n_on"):
        h, c = 1, 0
    if self.st("law_latched"):
      h = 3
    elif h:
      h = 1
    self.set("hands", h)
    self.set("hand_ctr", c)
    if self.st("law_latched"):
      self.set("gl", 0)
      # Revision 2.9 (tester drive, route A 295.6 s): the reference is no longer pinned to the wheel while latched; the
      # shaper keeps following the target, so the release restarts from the target's own state (position and rate),
      # not from the wheel at rest
      if not C.REV29:
        self.set("r_q8", mul(theta_a, C.Q8))
        self.set("v_q8", 0)
      self.set("i_q16", 0)
      self.set("rej", 0)
      self.set("since_acc", 0)
      self.set("jump_credit", 0)
      return 0
    gl = min(C.Q16, add(self.st("gl"), cal.s32("law_up_q16")))
    self.set("gl", gl)
    return min(self.st("g_auth"), gl, self.stage_h())

  def stage_h(self):
    """Revision 2.7 H, torque mode's own hand rule in the EPS. tm = DRIVER_T (motor sign: tm > 0 is a hand pushing
    op-negative), d = d_pre, this tick's loop demand before the gain and the saturation (op sign). The hand is AGAINST the
    demand when tm and d have the same sign and |d| > h_dmin (a demand near zero opposes nobody: no chatter at a
    demand sign change). Gain target Q16 - min(Q16, min(1024, max(0, |tm| - h_lo)) x h_k_q16) once the hand has been against
    above h_lo for more than h_n consecutive ticks, else Q16.
    gh drops to the target at once and rises by at most h_up_q16 per tick, so a demand or torque sign flip can only
    lower the gain quickly, never raise it faster than the ramp. No latch, no counter. While gh < Q16 the integrator
    is frozen (stage_loop, on the previous tick's gh), so nothing winds up against the hand and the return is
    bumpless; at gh = 0 the slot goes to 0 at the normal slew (steer)."""
    cal = self.cal
    tm = self.rd(C.DRIVER_T, "s16")
    d = self.st("d_pre")
    # Persistence (round 3): the target is taken only after more than h_n consecutive ticks against the demand above
    # h_lo, so a hands-off torque spike (sensor noise, wheel inertia in a fast turn) of h_n ticks or fewer costs nothing
    x = 0
    if ((tm > 0 and d > 0) or (tm < 0 and d < 0)) and iabs(d) > cal.s32("h_dmin"):
      x = min(1024, max(0, sub(iabs(tm, C.S16_SYM), cal.s32("h_lo"))))
    c = min(self.st("h_ctr") + 1, 255) if x > 0 else 0
    self.set("h_ctr", c)
    gt = C.Q16
    if c > cal.s32("h_n"):
      gt = sub(C.Q16, min(C.Q16, mul(x, cal.s32("h_k_q16"))))
    gh = self.st("gh")
    gh = gt if gt < gh else min(gt, add(gh, cal.s32("h_up_q16")))
    self.set("gh", gh)
    return gh

  def stage_output(self, d, gain, taper_k, theta_a):
    """gain, outward lock taper, global scale, saturate, scale to slot units with GINV, then the rate limit."""
    cal = self.cal
    x = mul_shr(d, gain, 16)
    if (x > 0 and theta_a > 0) or (x < 0 and theta_a < 0):
      x = mul_shr(x, taper_k, 16)
    if not C.REV27_LAYOUT:              # 2.8 round 3: the global scale (1.0) left the block
      x = mul_shr(x, cal.s32("global_scale_q16"), 16)
    x = ssat(x, self._dlim)          # min(d_max, stock limit, A(v)); a no-op after D's saturation, kept as the last word
    self._x = x                      # harness-visible copy for the property tests (not state)
    # Native sign: positive slot moves the motor angle positive = op angle negative [inferred, REPORT.md "Signs"].
    s_req = ssat(-mul_shr(x, self.st("ginv"), C.SLOT_SHIFT), C.S16_SYM)
    p = self.st("slot_consumed")
    s = rate_limit(s_req, p, self.st("rl_slot"))
    if C.REV29 and C.REV27_LAW and (self.fast_fall(p) or (C.REV30 and self.st("s_fall"))):
      # Revision 3.0: also after a stall (s_fall): the slot held at the limit by S falls toward the request at the
      # release step, on the slew monitor's toward-0 line (fall_fast), so the wheel unwinds as soon as the reference
      # passes it instead of waiting out the build-rate slew from the full limit
      s = fall_fast(s, s_req, p, self.st("rl_rel_slot"))
    if C.REV30 and s == s_req:
      self.set("s_fall", 0)
    self.set("sat_last", 1 if s != s_req else 0)
    if s != s_req:
      self.set_flag(C.ID_RL_ACTIVE)
    return s

  def fast_fall(self, p):
    """Revision 2.9 (tester drive, incident 28 / 50 s): the slot falls toward the request at the release rate while H holds
    the gain below full (this tick's gh), or while an assisting hand (ASSIST, this tick) has the slot against it (the
    hand and the slot strictly opposite: what stock's exit counter counts). Read-only."""
    tm = self.rd(C.DRIVER_T, "s16")
    return self.st("gh") < C.Q16 or ((self.st("tcf") & 1) and ((tm > 0 and p < 0) or (tm < 0 and p > 0)))

  # ---- telemetry (layout 4) -----------------------------------------------------------------------------------------
  def stage_telemetry(self, force=False):
    """Both frames every TX_FAST_PERIOD ticks; force (a closing frame, revision 2.1) sends them now and restarts the
    divider, with the ordinary counter and page sequence. Revision 2.2: while tx_restart > 0 the pair carries counter
    0 and the 0x6B3 is page IDENT; the page sequence resumes after the last of them."""
    pend = 0
    c3 = self.st("tx_c3")
    if c3 == 0 or force:
      rs = self.st("tx_restart")
      if rs:
        self.set("tx_restart", rs - 1)
        cf = cs = C.CTR_RESTART
        self.set("ctr_fast", cf)
        self.set("ctr_slow", cs)
        page = C.PAGE_IDENT
        self.set("page_ix", 0)
      else:
        if C.REV27_LAYOUT:   # 2.8 round 3 (audit B3): one counter; every write sets both words equal
          cf = cs = self.next_ctr("ctr_fast")
          self.set("ctr_slow", cs)
        else:
          cf, cs = self.next_ctr("ctr_fast"), self.next_ctr("ctr_slow")
        ix = self.st("page_ix") % len(C.PAGE_SEQ)
        self.set("page_ix", (ix + 1) % len(C.PAGE_SEQ))
        page = C.page_seq()[ix]           # revision 3.2 P1: PAGE_SEQ_32 (TRIM in the second LOOP slot)
      self.set("tx_fast", self.frame_fast(cf))
      self.set("tx_slow", self.frame_slow(cs, page))
      pend = 3
      c3 = C.TX_FAST_PERIOD
    self.set("tx_c3", c3 - 1)
    self.set("tx_pending", pend)

  def next_ctr(self, name):
    """1..15 cycling after the counter-0 frames of a restart (0 never appears in continuous telemetry)."""
    c = self.st(name)
    c = 1 if c >= 15 else c + 1
    self.set(name, c)
    return c

  def armed_bit(self):
    """ARMED: a DRIVE frame would be acted on now: armed (a fresh STANDBY since the last exit), no latched fault,
    req_mode STANDBY or DRIVE, calibration and G valid. Built after this tick's disarm, so the frame of a tick that
    disarms (stock inhibit, predicted gap) already shows 0."""
    return (self.st("armed") == 1 and self.st("fault") == 0 and self.st("req_mode") in (C.MODE_STANDBY, C.MODE_DRIVE)
            and self.st("reason") != C.R_CAL_INVALID)

  def frame_fast(self, ctr):
    theta = self.st("theta16")
    if C.trim_on():
      # revision 3.2 P1: THETA on the wire is theta_law, 1/16 deg (owner 2026-12-17: the wire carries what the law tracks)
      theta = ssat(add(theta, rtz(self.st("trim_app"), 8)), C.S16_SYM)
    ref = ssat(rtz(self.st("r_q8"), 12), C.S16_SYM)
    rate = sat(rtz(-self.rd(C.MOTOR_W, "s16"), 2), -2047, 2047)
    reason = self.st("reason")
    flags = ((C.FB_RUNNING if reason == C.R_STEERING else 0) | (C.FB_REF_LATCHED if self.st("ref_latched") else 0)
             | (C.FB_ARMED if self.armed_bit() else 0) | (C.FB_FAULT if self.st("fault") else 0))
    b = struct.pack(">hh", theta, ref) + bytes([(rate >> 4) & 0xFF, ((rate & 0xF) << 4) | flags, (reason << 4) | ctr])
    return b + bytes([tx_checksum(C.fb_fast_addr(), b)])   # revision 3.2: 0x219 (3.1: 0x6B2); the checksum covers the ID

  def wire_hands(self):
    """Interface contract 5.1, page MOTOR byte 6 bits 4:1: HANDS (0 none; 1 light: the debounced press, above
    hands_t_on for hands_n_on ticks; 2 never sent; 3 latched) | DRV_OPPOSE << 2 (round 4: exactly H's input: steering, not latched, and
    h_ctr > h_n, i.e. the driver torque has been above h_lo against the pre-saturation demand d_pre, |d_pre| > h_dmin,
    for more than h_n consecutive ticks; it stays set while the hand holds the output at zero; 0 otherwise) | DRV_SIGN << 3 (1 = the hand pushes op-positive, left: T < 0). Bit 5
    FLOOR_HOLD stays 0 (not built)."""
    t, d = self.rd(C.DRIVER_T, "s16"), self.st("d_pre")
    h = self.st("hands")
    run = self.st("steering") and not self.st("law_latched")
    opp = 1 if (run and self.st("h_ctr") > self.cal.s32("h_n")) else 0
    # revision 2.8: bit 6 ASSIST (steering, not latched). Bit 5 stays 0: AT_LIMIT was dropped for code space
    tcf = self.st("tcf") if C.REV27_LAW else 0
    ast = 1 if (run and tcf & 1) else 0
    return h | (opp << 2) | (ast << 5)          # 2.8 round 3: bit 3 (DRV_SIGN, the sign of LAW DRIVER) dropped

  def frame_slow(self, ctr, page):
    flags = self.st("id_flags") | (C.ID_TGT_CLAMP if (self.st("clamp_flag") and not C.REV27_LAW) else 0)
    b = bytes([(C.LAYOUT_VERSION << 4) | ctr, (page << 5) | (flags & C.ID_BYTE1_MASK)]) + struct.pack(">h", self.st("slot_last"))
    if page == C.PAGE_IDENT:
      p = bytes([C.BUILD_ID]) + struct.pack(">H", self.cal.s32("cal_id") & 0xFFFF)
    elif page == C.PAGE_LAW:
      drv = sat(rtz(mul(-self.rd(C.DRIVER_T, "s16"), 10), 8), -127, 127)
      if C.REV27_LAW:   # interface contract 5.2: AUTH = min(authority, post-latch ramp, H gain) >> 8; byte 5 =
        # LAW_LATCHED << 7, bits 6:0 = 0 (the YIELD field of rounds 1-2: no yield is built)
        # 2.8 round 3: bits 6:0 = SEEDS (the seed count's low 7 bits; it moved here from page TBAR)
        p = bytes([min(255, min(self.st("g_auth"), self.st("gl"), self.st("gh")) >> 8),
                   (self.st("law_latched") << 7) | (self.seed_count_byte() & 0x7F)])
      else:
        p = bytes([min(255, self.st("g_auth") >> 8), (self.st("law_latched") << 7) | min(127, self.st("gl") >> 9)])
      p += struct.pack(">b", drv)
    elif page == C.PAGE_LOOP:
      i12 = ssat(rtz(self.st("i_q16"), 16), 2047)
      d12 = ssat(self.st("d_pre"), 2047)
      w = ((i12 & 0xFFF) << 12) | (d12 & 0xFFF)
      p = bytes([w >> 16, (w >> 8) & 0xFF, w & 0xFF])
    elif page == C.PAGE_MOTOR:
      # layout 4: byte 6 bit 0 = SHAPER_CLAMP (id_flags bit 5; it left byte 1 for AUTH_CLIP)
      b6 = 1 if flags & C.ID_SHAPER_CLAMP else 0
      if C.REV27_LAW:
        b6 |= self.wire_hands() << 1
      p = struct.pack(">h", self.rd(C.MOTOR_CMD, "s16")) + bytes([b6])
    elif page == C.PAGE_TRIM and C.trim_on():
      # revision 3.2 P1: page TRIM (id 4, TBAR's up to layout 4): TRIM s16 in 1/4096 deg, byte 6 bit 0 LEARN
      p = struct.pack(">h", ssat(rtz(self.st("trim_q16"), 8), C.TRIM_MAX >> 8)) + bytes([self.st("trim_learn") & 1])
    elif page == C.PAGE_SPEED:
      bad = 1 if self.rd(C.SPEED_BAD, "u8") != 0 else 0
      tgt = sat(self.rd(C.SPEED_TARGET, "s16"), 0, C.SPEED_MAX_RAW)
      subst = 1 if bad and tgt == C.SPEED_SUBST_RAW else 0
      used = sat(self.rd(C.SPEED, "s16"), 0, C.SPEED_MAX_RAW)
      w = (bad << 23) | (subst << 22) | (tgt << 10) | used
      p = bytes([w >> 16, (w >> 8) & 0xFF, w & 0xFF])
    else:
      # revision 2.5: byte 6 = seed count (low byte), 0 when no seed ever happened (2.4: always 0)
      p = struct.pack(">h", ssat(-self.rd(C.DRIVER_T, "s16"), C.S16_SYM)) + bytes([self.seed_count_byte()])
    b += p
    return b + bytes([tx_checksum(C.ADDR_FB_SLOW, b)])


def fall_fast(s, s_req, p, rr):
  """Revision 2.9: s = rate_limit(s_req, p, rl). When the request is nearer 0 than p or across it, the slot falls
  by up to rr (the release step) toward max(s_req, 0) (p > 0; mirrored for p < 0), never slower than s and never past 0
  further than s goes: so every value is either s or lies between 0 and p (the slew monitor's toward-0 line)."""
  if p > 0 and s_req < p:
    return min(s, max(p - rr, s_req, 0))
  if p < 0 and s_req > p:
    return max(s, min(p + rr, s_req, 0))
  return s


def rate_limit(s_req, s_prev, rl):
  """The only rate limit in the system: the written slot moves at most rl from what lkas_output consumed last tick.
  (Gate-to-zero bypasses it by design: an instant drop to 0 is the fail-safe direction.)"""
  return sat(s_req, sub(s_prev, rl), add(s_prev, rl))


def tx_checksum(addr, b):
  return (~(sum(b) + (addr >> 8) + (addr & 0xFF))) & 0xFF


def s12(x):
  return x - 0x1000 if x & 0x800 else x


def decode_fast(b):
  theta, ref = struct.unpack(">hh", b[:4])
  rate = s12((b[4] << 4) | (b[5] >> 4))
  return {"theta16": theta, "ref_01deg": ref, "rate_4w": rate, "running": b[5] >> 3 & 1, "ref_latched": b[5] >> 2 & 1,
          "armed": b[5] >> 1 & 1, "fault": b[5] & 1, "reason": b[6] >> 4, "ctr": b[6] & 0xF,
          "chk_ok": tx_checksum(C.fb_fast_addr(), b[:7]) == b[7]}


def decode_slow(b):
  page = b[1] >> 5
  d = {"layout": b[0] >> 4, "ctr": b[0] & 0xF, "page": page, "d_sat": b[1] & 1, "rl_active": b[1] >> 1 & 1,
       "stock_clip": b[1] >> 2 & 1, "auth_clip": b[1] >> 3 & 1, "tgt_clamp": b[1] >> 4 & 1,
       "slot": struct.unpack(">h", b[2:4])[0], "chk_ok": tx_checksum(C.ADDR_FB_SLOW, b[:7]) == b[7]}
  if page == C.PAGE_IDENT:
    d.update(build=b[4], cal_id=(b[5] << 8) | b[6])
  elif page == C.PAGE_LAW:
    if C.REV27_LAW:
      d.update(auth=b[4], law_latched=b[5] >> 7, seeds=b[5] & 0x7F,     # 2.8 round 3: bits 6:0 SEEDS (was YIELD, 0)
               driver_counts=struct.unpack(">b", b[6:7])[0])
    else:
      d.update(auth=b[4], law_latched=b[5] >> 7, gl=b[5] & 0x7F, driver_counts=struct.unpack(">b", b[6:7])[0])
  elif page == C.PAGE_LOOP:
    w = (b[4] << 16) | (b[5] << 8) | b[6]
    d.update(i_units=s12(w >> 12), d_pre=s12(w & 0xFFF))
  elif page == C.PAGE_MOTOR:
    d.update(motor_cmd=struct.unpack(">h", b[4:6])[0], shaper_clamp=b[6] & 1, hands=(b[6] >> 1) & 3,
             drv_oppose=(b[6] >> 3) & 1, assist=(b[6] >> 6) & 1)   # 2.8 round 3: bit 4 (DRV_SIGN) dropped
  elif page == C.PAGE_TRIM and C.trim_on():
    d.update(trim=struct.unpack(">h", b[4:6])[0], learn=b[6] & 1)     # revision 3.2 P1: 1/4096 deg
  elif page == C.PAGE_TBAR:
    d.update(tbar=struct.unpack(">h", b[4:6])[0], seed_count=b[6])
  elif page == C.PAGE_SPEED:
    w = (b[4] << 16) | (b[5] << 8) | b[6]
    d.update(speed_bad=w >> 23 & 1, speed_subst=w >> 22 & 1, speed_target=w >> 10 & 0x3FF, speed_used=w & 0x3FF)
  return d
