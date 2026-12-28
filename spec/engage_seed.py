"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The engage-seed routine in Python, integer for integer what firmware/src/engage_seed.c does. It is the second place where
the patch hooks into stock, apart from the controller (reference_model.py).

What it is for: stock lets LKAS engage only after its conditions have held for 750 ticks in a row, 3 s. After a stop,
that is 3 s without steering while the car is already moving. When LKAS went away because the car stopped, and angle
frames are coming in, this routine starts stock's counter at 750 - seed_n, so that seed_n ticks remain.

Where it runs: stock's LKAS step loads a function pointer from 0x48C00 and calls it at 0x48B3A, on every path and before
its LKAS state machine (0x4A860, called at 0x48C38). The image points it at this routine, which
  1. calls the stock function that was there (0x4B734);
  2. reads its inputs once (SEED_SNAPSHOT), and r14: the speed the state machine will get, which stock's gate compares;
  3. updates its own block, and writes stock's counter (0xFFF85C6E) if every condition of decide() holds. It writes
     nothing else outside its block.

Why stock stays in control: right after this routine, on the same tick and from the same words, stock's gate
(0x4AC62-0x4ACB0) checks the state, the speed and three bytes of message 0x211 again. It zeroes the counter if one of
them does not fit, and sets its flag at 750. This routine only ever raises the counter, to 750 - seed_n, on a tick on
which it saw all of these conditions hold itself. So the flag needs at least seed_n good ticks in a row, and if the
routine does not act, or is in doubt about anything, stock's 750 ticks remain.

It also waits for the controller: decide() needs the magic of the controller's block and its permit pair, which says that
the calibration is sound, no fault is latched or was seen on the last call, and the angle reference is there
(AngleRef.permit_now). Neither writes the other's block. The controller clears 0xFFF85D00-0xFFF85EFF when it starts anew,
and this block (SEED_BASE) lies behind that.

What the entry code must keep (0x48B3C-0x48C38): the call is a jsr/n without a delay slot, PR is 0x48B3C. r8 to r15 and GBR
(0xFFF85008) must be unchanged on return; r0 to r7, MACH, MACL and T are free. The routine runs in the main loop, as does
stock's only other write to the counter (0x4ACB0), so the two can't collide. It has no loop whose length depends on data.
Its stack is its own frame plus that of 0x4B734, which has not been measured; the two hooks never nest.

In tick(), rd() of a word that is not in SEED_SNAPSHOT raises. The calibration words seed_n and seed_n_cmp are read through
the controller's Cal.
"""
import reference_model as A
import consts as C

# Every word the routine reads, after the call of 0x4B734: the C struct seed_in. The last three are the controller's.
SEED_SNAPSHOT = (
  (C.LK_STATE, "u8"),                                   # as the state machine left it on the tick before
  (C.F211[0], "u8"), (C.F211[1], "u8"), (C.F211[2], "u8"),
  (C.SPEED_BAD, "u8"),
  (C.DEB_CTR, "u16"),
  (C.P_RX, "u8"), (C.P_ERR, "u8"), (C.P_CTR, "u8"), (C.P_PC, "u8"), (C.P_REQ, "u16"), (C.P_P8, "u16"),
  (C.TICK_C50, "u16"),
  (C.STATE_BASE + C.STATE_FIELDS["magic"][0], "u32"),
  (C.STATE_BASE + C.STATE_FIELDS["permit"][0], "u16"),
  (C.STATE_BASE + C.STATE_FIELDS["permit_cmp"][0], "u16"),
)
SEED_FLASH = ("seed_n", "seed_n_cmp")                    # calibration words it reads

# what the block starts with
INIT = {"stop": 0, "good": 0, "age": C.SEED_CNT_MAX, "last_ctr": 0xFF, "c50": 0xFFFF, "count": 0}

# why it did not act, or "seed". For the tests: the firmware has no such code.
WHY = ("seed", "init", "main_magic", "permit", "n_pair", "n_range", "state", "speed", "f211", "speed_bad", "no_stop",
       "frames", "stale_frames", "counter")


class EngageSeed:
  """One call of tick() is one call from 0x48B3A. ref: the AngleRef whose memory and calibration it shares."""

  def __init__(self, ref):
    self.mem = ref.mem
    self.ref = ref
    self._snap = None
    self.flip = None             # tests: (addr, kind, xor) changes one word of the snapshot

  @property
  def cal(self):
    return self.ref.cal

  # ---- its block ----------------------------------------------------------------------------------------------------
  def get(self, name):
    """(value, intact): every field but the magic is stored with its complement."""
    off, kind = C.SEED_FIELDS[name]
    if kind == "u32":
      return self.mem.rd(C.SEED_BASE + off, "u32"), True
    v = self.mem.rd(C.SEED_BASE + off, "u16")
    c = self.mem.rd(C.SEED_BASE + off + 2, "u16")
    return v, (v ^ c) == 0xFFFF

  def put(self, name, val):
    off, kind = C.SEED_FIELDS[name]
    if kind == "u32":
      self.mem.wr(C.SEED_BASE + off, "u32", val)
      return
    self.mem.wr(C.SEED_BASE + off, "u16", val)
    self.mem.wr(C.SEED_BASE + off + 2, "u16", ~val & 0xFFFF)

  def block_ok(self):
    if self.get("magic")[0] != C.SEED_MAGIC:
      return False
    return all(self.get(k)[1] for k in INIT)

  def init_block(self):
    self.mem.wr_bytes(C.SEED_BASE, bytes(C.SEED_SIZE))
    self.put("magic", C.SEED_MAGIC)
    for k, v in INIT.items():
      self.put(k, v)

  def rd(self, addr, kind):
    return self._snap[(addr, kind)]

  def snapshot(self):
    snap = {(a, k): self.mem.rd(a, k) for a, k in SEED_SNAPSHOT}
    if self.flip is not None:
      a, k, x = self.flip
      snap[(a, k)] ^= x
    return snap

  # ---- the routine --------------------------------------------------------------------------------------------------
  def tick(self, r14):
    """r14: the speed at 0x48B3A, an s16. Returns why (one of WHY), wrote (the counter's new value or None) and writes,
    the (address, size) of every write outside its own block."""
    self._snap = self.snapshot()
    m = self.mem
    m.writes = []
    m.recording = True
    try:
      why, val = self._tick(A.check(r14, "s16"))
    finally:
      m.recording = False
      self._snap = None
    outside = [(a, n) for a, n in m.writes if not C.SEED_BASE <= a < C.SEED_BASE + C.SEED_SIZE]
    return {"why": why, "wrote": val, "writes": outside}

  def _tick(self, speed):
    # its own block: with any doubt it starts anew, and nothing is decided on this call
    if not self.block_ok():
      self.init_block()
      self.put("c50", self.rd(C.TICK_C50, "u16"))
      return "init", None
    # TICK_C50 counts down by one per tick. If it has not, ticks went by without this call: forget the frames
    c50 = self.rd(C.TICK_C50, "u16")
    p_c50 = self.get("c50")[0]
    want = C.TICK_C50_PERIOD - 1 if p_c50 == 0 else p_c50 - 1
    if p_c50 == 0xFFFF or c50 != want:
      self.put("good", 0)
      self.put("age", C.SEED_CNT_MAX)
    self.put("c50", c50)
    # good: how many good angle frames came in a row, by the rules of stage_intake without the target. Any other frame
    # starts the count again. age: ticks since the last one.
    rx, err, ctr = self.rd(C.P_RX, "u8"), self.rd(C.P_ERR, "u8"), self.rd(C.P_CTR, "u8")
    good, age = self.get("good")[0], self.get("age")[0]
    if rx & C.P_RX_NEW:
      ok = (err & (C.P_ERR_CHECKSUM | C.P_ERR_CTR_REPEAT)) == 0 and ctr != self.get("last_ctr")[0]
      if ok:
        self.put("last_ctr", ctr)
      p8 = self.rd(C.P_P8, "u16")
      angle = (ok and self.rd(C.P_REQ, "u16") == C.REQ_ZERO and (p8 >> 8) == C.MARKER
               and ((p8 >> 6) & 3) in (C.MODE_STANDBY, C.MODE_DRIVE) and ((p8 >> 2) & 0xF) == 0
               and self.rd(C.P_PC, "u8") == 0)
      if angle:
        good, age = min(good + 1, C.SEED_CNT_MAX), 0
      else:
        good, age = 0, min(age + 1, C.SEED_CNT_MAX)
    else:
      age = min(age + 1, C.SEED_CNT_MAX)
    self.put("good", good)
    self.put("age", age)
    # stop: LKAS (state 6) is about to end because the car stands (0x4AD52). It stays 0 when LKAS ends for any other
    # reason, such as the driver, message 0x211 or the camera's fields: then stock's 3 s remain.
    state = self.rd(C.LK_STATE, "u8")
    if state == 6:
      self.put("stop", 1 if speed < C.DROP_SPEED else 0)
    why = self.decide(state, speed, good, age)
    if why != "seed":
      return why, None
    val = C.DEB_LIMIT - self.cal.u16("seed_n", 0)
    self.mem.wr(C.DEB_CTR, "u16", val)
    self.put("count", (self.get("count")[0] + 1) & 0xFFFF)
    return "seed", val

  def decide(self, state, speed, good, age):
    """The first condition that does not hold on this call, or "seed"."""
    base = C.STATE_BASE
    if self.rd(base + C.STATE_FIELDS["magic"][0], "u32") != C.STATE_MAGIC:
      return "main_magic"                 # the controller has not run yet, or has just cleared its block
    p = self.rd(base + C.STATE_FIELDS["permit"][0], "u16")
    pc = self.rd(base + C.STATE_FIELDS["permit_cmp"][0], "u16")
    if p != C.SEED_PERMIT_YES or pc != (~C.SEED_PERMIT_YES & 0xFFFF):
      return "permit"
    n, n_cmp = self.cal.u16("seed_n", 0), self.cal.u16("seed_n_cmp", 0)
    if n ^ n_cmp != 0xFFFF:
      return "n_pair"
    if not C.SEED_N_MIN <= n <= C.SEED_N_OFF:
      return "n_range"
    if state != 3:
      return "state"
    if not C.GATE_SPEED_MIN <= speed <= C.GATE_SPEED_MAX:
      return "speed"
    if any(self.rd(a, "u8") for a in C.F211):
      return "f211"
    if self.rd(C.SPEED_BAD, "u8") != 0:
      return "speed_bad"
    if self.get("stop")[0] != 1:
      return "no_stop"
    if good < C.SEED_K_FRAMES:
      return "frames"
    if age > C.SEED_FRESH_TICKS:
      return "stale_frames"
    if self.rd(C.DEB_CTR, "u16") >= C.DEB_LIMIT - n:
      return "counter"                    # already there
    return "seed"
