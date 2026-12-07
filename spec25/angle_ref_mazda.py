"""WP3: integer reference of the KSD5 angle cave, revision 2.5, wire protocol M1, telemetry layout 4.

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

  CROSS_RULES = C.CROSS_RULES       # negative controls drop one

  def cross_ok(self):
    """Revision 2.5.2 (N1): consts.cross_field_fail on this block, after ranges_ok (so every word is inside its single
    range and the products below stay inside 64 bits). Init only (magic init); flash does not change under the
    image."""
    return not C.CROSS_ON or C.cross_field_fail(self.get, self.CROSS_RULES) is None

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
STATE_FAULTS = (0, C.R_PROTOCOL, C.R_STALE, C.R_JUMP, C.R_ANGLE_MISMATCH)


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
    if "speed_target" not in inp and "speed_raw" in inp:
      m.wr(C.SPEED_TARGET, "s16", inp["speed_raw"])
    ok = inp.get("abs_ok", True)
    m.wr(C.ABS_OK_B, "u8", 1 if ok else 0)
    m.wr(C.ABS_OK_W, "u16", 1)
    m.wr(C.ABS_BAD_B, "u8", 0)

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
    The return value is ignored, so a refused frame changes no cave state. can_transmit is modelled by its RAM effect
    only: accepted -> the handle is stored in its pending halfword (0xFFF8A966 / 0xFFF8A968) and the mailbox is loaded;
    refused (`refuse` holds the handle: offline, group off, or mailbox busy) -> nothing written, frame dropped.
    Returns (writes, sent handles, refused handles)."""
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
        else:
          m.wr(C.TX_PEND[h], "u16", h)
          sent.append(h)
    m.recording = False
    return list(m.writes), sent, refused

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
    self.set("since_good", 0)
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
            and iabs(self.st("ref_m16")) <= REF_M16_BOUND)         # m_rel - m_abs of two s16 words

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

  # ---- stage 0: magic ----------------------------------------------------------------------------------------------
  def stage_magic(self):
    """Magic mismatch: zero the whole block, then initialise. No previous byte survives."""
    if self.st("magic") == C.STATE_MAGIC:
      return
    self.mem.wr_bytes(C.STATE_BASE, bytes(C.STATE_SIZE))
    self.set("magic", C.STATE_MAGIC)
    self.set("last_ctr", 0xFF)
    self.set("gl", C.Q16)
    self.set("slot_consumed", 0)        # revision 2.4: writes slot_cmp = 0xFFFF with it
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
      self.set("fault", 0)
      self.set("armed", 1)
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
      self.set("theta16", 0)
      return None
    if not self.st("ref_latched"):
      # revision 2 (11b): latch ticks count only while the wheel is still, |0x406A| <= latch_w_max
      still = iabs(self.rd(C.MOTOR_W, "s16")) <= self.cal.s32("latch_w_max")
      agree = abs_ok and sas_ok and still and iabs(sub(-m_abs, sas)) <= self.cal.s32("latch_tol16")
      n = min(self.st("latch_ctr") + 1, 255) if agree else 0
      self.set("latch_ctr", n)
      if n >= self.cal.s32("latch_ticks"):
        self.set("ref_m16", sub(m_rel, m_abs))
        self.set("ref_latched", 1)
        self.set("mm_ctr", 0)
      else:
        self.set("theta16", 0)
        return None
    if not -REF_M16_BOUND <= self.st("ref_m16") <= REF_M16_BOUND:
      # Revision 2.5.1 D2: a reference outside what a latch can store (|m_rel - m_abs| <= 2^16) is dropped before it
      # enters arithmetic, on every call (stock mode included; the state check covers only calls that may steer). As
      # the mismatch monitor's unlatch, without a fault: the reference re-latches from the absolute angle.
      self.set("ref_latched", 0)
      self.set("latch_ctr", 0)
      self.set("theta16", 0)
      return None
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
    if cal_ok and n >= self.cal.s32("mm_ticks"):
      self.set("ref_latched", 0)
      self.set("latch_ctr", 0)
      self.set("theta16", 0)
      if self.st("mode_class") == 1:
        self.latch_fault(C.R_ANGLE_MISMATCH)
      return None
    return mul(theta16, C.A_PER_M16)

  def mm_tol(self):
    """Mismatch tolerance, 1/16 deg (revision 2, 11a): mm_tol16 + rtz(mm_kw_q16 x |0x406A|, 16)
    + rtz(mm_kt_q16 x |0xFFF8500C|, 16). |x| <= 32767 and k <= Q16, so each product fits s32 (<= 2147418112)."""
    cal = self.cal
    w = iabs(self.rd(C.MOTOR_W, "s16"), C.S16_SYM)
    t = iabs(self.rd(C.DRIVER_T, "s16"), C.S16_SYM)
    return add(add(cal.s32("mm_tol16"), rtz(mul(cal.s32("mm_kw_q16"), w), 16)), rtz(mul(cal.s32("mm_kt_q16"), t), 16))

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
    self.set("rl_slot", max(1, mul_shr(self.cal.s32("rl_d"), ginv, C.SLOT_SHIFT)))
    rel = self.cal.s32("rl_release_d")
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
    if self.speed_untrusted():
      return C.R_SPEED_INVALID      # revision 2.2: not latched; the next trusted tick re-engages bumplessly
    return C.R_STEERING

  def speed_untrusted(self):
    """Revision 2.2: 0xFFF8A168 set by the stock speed writer (status lost, substitute, or supply window)."""
    return self.rd(C.SPEED_BAD, "u8") != 0

  def reset_loop(self, theta_a):
    """Bumpless state for the next engage: reference pinned to the wheel, no rate, no integral, no authority."""
    self.set("r_q8", mul(theta_a, C.Q8) if theta_a is not None else 0)
    self.set("v_q8", 0)
    self.set("i_q16", 0)
    self.set("g_auth", 0)
    self.set("gl", C.Q16)
    self.set("law_latched", 0)
    self.set("hi_ctr", 0)
    self.set("off_ctr", 0)
    self.set("sat_last", 0)
    self.set("clamp_flag", 0)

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

  def write_slot(self, s):
    """The ssat is defence in depth: every s reaching here is already within +-32767 (tests/test_rev22
    test_write_slot_saturation_is_unreachable; firmware REPORT 7.5 found it an equivalent mutant). release() and
    rate_limit() move from a previous value in -32768..32767 toward a target in +-32767 by >= 1 per tick (rl_slot and a
    non-zero rl_rel_slot are >= 1), CAL_INVALID writes 0, so -32768 can never be the result."""
    self.mem.wr(C.SLOT, "s16", ssat(s, C.S16_SYM))
    self.set("slot_consumed", s)
    self.set("slot_last", s)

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
    if not self.st("steering"):
      self.reset_loop(theta_a)
      self.set("steering", 1)
    dl, stock_binds = self.d_limit()
    # Revision 2.3 P1: the authority table A(v) tightens the saturation of D and of the pre-slot value, nowhere else.
    # It binds (AUTH_CLIP) only when strictly below min(d_max, stock limit); on a tie the older limit is reported, so a
    # table with every entry >= min(d_max, STOCK_TABLE_MAX) changes no bit of 2.2's behaviour or telemetry.
    a = self.auth_cap(v_raw)
    self._auth_binds = a < dl
    self._dlim = a if self._auth_binds else dl
    self._stock_binds = stock_binds and not self._auth_binds
    c_a = self.stage_clamp(v_raw)
    self.stage_shaper(c_a)
    d, taper_k = self.stage_loop(theta_a, v_raw)
    self.stage_authority()
    gain = self.stage_law(theta_a)
    if gain == 0:
      self.set("reason", C.R_AUTHORITY_ZERO)
      self.set("sat_last", 0)
      self.write_slot(self.release())
      return
    s = self.stage_output(d, gain, taper_k, theta_a)
    self.set("reason", C.R_STEERING)
    self.write_slot(s)

  def stage_clamp(self, v_raw):
    lim = mul(self.cal.u16("clamp_row", v_raw), C.A_PER_TGT)
    lim = min(lim, self.cal.s32("cap_a"))
    t = self.st("tgt_acc")
    c = ssat(t, lim)
    self.set("clamp_flag", 1 if c != t else 0)
    if c != t:
      self.set_flag(C.ID_TGT_CLAMP)
    self._lim = lim
    # revision 2.2: the shaper's rate limit at this tick's speed, min(rate_max, rate_row[v]) (jerk-limited table)
    self._rate = self.shaper_rate(v_raw)
    return c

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
    for i in range(C.N_SPD - 1):
      if v_raw < ax[i + 1]:
        y0, y1 = self.cal.s32(name, i), self.cal.s32(name, i + 1)
        if v_raw == ax[i]:
          return y0                   # exactly the knot (the floored fraction would give one unit less)
        if y1 >= y0:
          frac = sat(mul(sub(v_raw, ax[i]), self.cal.s32("spd_recip_q16", i)), 0, C.Q16)
          return add(y0, mul_shr(sub(y1, y0), frac, 16))
        frac = sat(mul(sub(ax[i + 1], v_raw), self.cal.s32("spd_recip_q16", i)), 0, C.Q16)
        return add(y1, mul_shr(sub(y0, y1), frac, 16))
    return self.cal.s32(name, C.N_SPD - 1)

  def auth_cap(self, v_raw):
    """Revision 2.3 P1: A(v), output units, from auth_d (1 <= A <= d_max at every knot, validate_cal)."""
    return self.interp_floor("auth_d", v_raw)

  def ff_cap(self, v_raw):
    """Revision 2.3 P2: F(v), output units, from ffcap_d (F <= A at every knot), or None when FLAG_FF_CAP is clear."""
    if not self.cal.s32("flags") & C.FLAG_FF_CAP:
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
    self.set("r_q8", r)
    self.set("v_q8", v)

  def taper(self, theta_a):
    """Lock taper k (Q16): full inside, 0 at taper_zero_a."""
    room = sub(self.cal.s32("taper_zero_a"), iabs(theta_a))
    if room <= 0:
      return 0
    return min(C.Q16, mul(room, self.cal.s32("taper_slope_q16")))

  def stage_loop(self, theta_a, v_raw):
    cal = self.cal
    r, v = self.st("r_q8"), self.st("v_q8")
    e = ssat(sub(rtz(r, 8), theta_a), cal.s32("e_sat_a"))
    w_op = -self.rd(C.MOTOR_W, "s16")
    w_ff = mul_shr(mul_shr(v, cal.s32("rate_a2w_q8"), 16), self.interp("kff_q16", v_raw), 16)
    i_term = rtz(self.st("i_q16"), 16)
    if cal.s32("flags") & C.FLAG_LOOP_PD:
      d = add(add(mul_shr(self.interp("kp_pd_q16", v_raw), e, 16),
                  mul_shr(self.interp("kd_pd_q16", v_raw), ssat(sub(w_ff, w_op), cal.s32("ew_sat")), 16)), i_term)
    else:
      w_ref = ssat(add(mul_shr(self.interp("kpo_q16", v_raw), e, 16), w_ff), cal.s32("w_ref_max"))
      ew = ssat(sub(w_ref, w_op), cal.s32("ew_sat"))
      d = add(mul_shr(self.interp("kpi_q16", v_raw), ew, 16), i_term)
    d = add(d, self.stage_ff(v_raw))
    self.set("d_pre", d)
    d_sat = ssat(d, self._dlim)
    if d_sat != d:
      self.set_flag(C.ID_D_SAT)
      if self._stock_binds:
        self.set_flag(C.ID_STOCK_CLIP)
      if self._auth_binds:
        self.set_flag(C.ID_AUTH_CLIP)
    taper_k = self.taper(theta_a)
    t_abs = iabs(self.rd(C.DRIVER_T, "s16"), C.S16_SYM)
    # Revision 2.2 (control 14 proposal 3a, Honda 4): the taper freezes the integrator only while the output points
    # outward (same sign as theta, the direction the taper scales); unwinding inside the zone keeps integral action.
    frozen = (t_abs > cal.s32("t_freeze") or self.st("g_auth") < C.Q16 or iabs(v) > cal.s32("v_freeze_q8")
              or d_sat != d or self.st("sat_last") or self.taper_freezes(taper_k, d_sat, theta_a)
              or self.st("law_latched"))
    i = self.st("i_q16")
    if not frozen:
      i = add(i, ssat(mul_shr(self.interp("ki_q16", v_raw), e, 0), cal.s32("i_step_max_q16")))
    # i_max is a speed table (revision 2); |I| <= i_max(v) holds on every steering tick, frozen or not.
    self.set("i_q16", ssat(i, self.interp("i_max_q16", v_raw)))
    return d_sat, taper_k

  def taper_freezes(self, taper_k, d_sat, theta_a):
    return taper_k < C.Q16 and ((d_sat > 0 and theta_a > 0) or (d_sat < 0 and theta_a < 0))

  def stage_ff(self, v_raw):
    """Reference feed-forward (revision 2): KS(v) x r + KF(v) x sat(v_shaped / knee, +-1), output units, op sign.
    Built from the shaped reference r and its rate only (no measured signal), so it is odd in (r, v) and adds no loop
    gain. It enters D before the saturation, so gain, authority, law, taper, d_lim and the rate limit act on it like
    on the rest of D. All-zero tables give exactly 0.
    Revision 2.3 P2: with FLAG_FF_CAP set, the sum is saturated to +-F(v) before it joins D, so |FF| <= F(v) on every
    steering tick whatever KS, KF and the reference are; F <= A at every knot, so the feed-forward alone never asks for
    more than the authority cap. With the flag clear nothing changes (2.2)."""
    cal = self.cal
    r_a = rtz(self.st("r_q8"), 8)
    ff_s = mul_shr(self.interp("ks_q16", v_raw), r_a, 16)
    frac = ssat(mul_shr(self.st("v_q8"), cal.s32("ff_knee_recip_q24"), 8), C.Q16)
    ff_f = mul_shr(self.interp("kf_d", v_raw), frac, 16)
    ff = add(ff_s, ff_f)
    cap = self.ff_cap(v_raw)
    self._ff = ff if cap is None else ssat(ff, cap)      # harness-visible copy for the property tests (not state)
    return self._ff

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

  def stage_output(self, d, gain, taper_k, theta_a):
    """gain, outward lock taper, global scale, saturate, scale to slot units with GINV, then the rate limit."""
    cal = self.cal
    x = mul_shr(d, gain, 16)
    if (x > 0 and theta_a > 0) or (x < 0 and theta_a < 0):
      x = mul_shr(x, taper_k, 16)
    x = mul_shr(x, cal.s32("global_scale_q16"), 16)
    x = ssat(x, self._dlim)          # min(d_max, stock limit, A(v)); a no-op after D's saturation, kept as the last word
    self._x = x                      # harness-visible copy for the property tests (not state)
    # Native sign: positive slot moves the motor angle positive = op angle negative [inferred, REPORT.md "Signs"].
    s_req = ssat(-mul_shr(x, self.st("ginv"), C.SLOT_SHIFT), C.S16_SYM)
    s = rate_limit(s_req, self.st("slot_consumed"), self.st("rl_slot"))
    self.set("sat_last", 1 if s != s_req else 0)
    if s != s_req:
      self.set_flag(C.ID_RL_ACTIVE)
    return s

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
        cf, cs = self.next_ctr("ctr_fast"), self.next_ctr("ctr_slow")
        ix = self.st("page_ix") % len(C.PAGE_SEQ)
        self.set("page_ix", (ix + 1) % len(C.PAGE_SEQ))
        page = C.PAGE_SEQ[ix]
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
    ref = ssat(rtz(self.st("r_q8"), 12), C.S16_SYM)
    rate = sat(rtz(-self.rd(C.MOTOR_W, "s16"), 2), -2047, 2047)
    reason = self.st("reason")
    flags = ((C.FB_RUNNING if reason == C.R_STEERING else 0) | (C.FB_REF_LATCHED if self.st("ref_latched") else 0)
             | (C.FB_ARMED if self.armed_bit() else 0) | (C.FB_FAULT if self.st("fault") else 0))
    b = struct.pack(">hh", theta, ref) + bytes([(rate >> 4) & 0xFF, ((rate & 0xF) << 4) | flags, (reason << 4) | ctr])
    return b + bytes([tx_checksum(C.ADDR_FB_FAST, b)])

  def frame_slow(self, ctr, page):
    flags = self.st("id_flags") | (C.ID_TGT_CLAMP if self.st("clamp_flag") else 0)
    b = bytes([(C.LAYOUT_VERSION << 4) | ctr, (page << 5) | (flags & C.ID_BYTE1_MASK)]) + struct.pack(">h", self.st("slot_last"))
    if page == C.PAGE_IDENT:
      p = bytes([C.BUILD_ID]) + struct.pack(">H", self.cal.s32("cal_id") & 0xFFFF)
    elif page == C.PAGE_LAW:
      drv = sat(rtz(mul(-self.rd(C.DRIVER_T, "s16"), 10), 8), -127, 127)
      p = bytes([min(255, self.st("g_auth") >> 8), (self.st("law_latched") << 7) | min(127, self.st("gl") >> 9)])
      p += struct.pack(">b", drv)
    elif page == C.PAGE_LOOP:
      i12 = ssat(rtz(self.st("i_q16"), 16), 2047)
      d12 = ssat(self.st("d_pre"), 2047)
      w = ((i12 & 0xFFF) << 12) | (d12 & 0xFFF)
      p = bytes([w >> 16, (w >> 8) & 0xFF, w & 0xFF])
    elif page == C.PAGE_MOTOR:
      # layout 4: byte 6 bit 0 = SHAPER_CLAMP (id_flags bit 5; it left byte 1 for AUTH_CLIP)
      p = struct.pack(">h", self.rd(C.MOTOR_CMD, "s16")) + bytes([1 if flags & C.ID_SHAPER_CLAMP else 0])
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
          "chk_ok": tx_checksum(C.ADDR_FB_FAST, b[:7]) == b[7]}


def decode_slow(b):
  page = b[1] >> 5
  d = {"layout": b[0] >> 4, "ctr": b[0] & 0xF, "page": page, "d_sat": b[1] & 1, "rl_active": b[1] >> 1 & 1,
       "stock_clip": b[1] >> 2 & 1, "auth_clip": b[1] >> 3 & 1, "tgt_clamp": b[1] >> 4 & 1,
       "slot": struct.unpack(">h", b[2:4])[0], "chk_ok": tx_checksum(C.ADDR_FB_SLOW, b[:7]) == b[7]}
  if page == C.PAGE_IDENT:
    d.update(build=b[4], cal_id=(b[5] << 8) | b[6])
  elif page == C.PAGE_LAW:
    d.update(auth=b[4], law_latched=b[5] >> 7, gl=b[5] & 0x7F, driver_counts=struct.unpack(">b", b[6:7])[0])
  elif page == C.PAGE_LOOP:
    w = (b[4] << 16) | (b[5] << 8) | b[6]
    d.update(i_units=s12(w >> 12), d_pre=s12(w & 0xFFF))
  elif page == C.PAGE_MOTOR:
    d.update(motor_cmd=struct.unpack(">h", b[4:6])[0], shaper_clamp=b[6] & 1)
  elif page == C.PAGE_TBAR:
    d.update(tbar=struct.unpack(">h", b[4:6])[0], seed_count=b[6])
  elif page == C.PAGE_SPEED:
    w = (b[4] << 16) | (b[5] << 8) | b[6]
    d.update(speed_bad=w >> 23 & 1, speed_subst=w >> 22 & 1, speed_target=w >> 10 & 0x3FF, speed_used=w & 0x3FF)
  return d
