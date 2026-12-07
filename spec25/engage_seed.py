"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

WP3 revision 2.5: integer reference of the ENGAGE-SEED routine, the second hook (literal 0x48C00), a separate piece
from the main cave (angle_ref_mazda.py). Owner exception of 2026-12-07 (DECISIONS.md): the stock 750-tick engage
debounce may be shortened, preferably only in angle mode. Mechanism (a) of verify/standstill/REPORT_debounce.md.

Where it runs [read, consts.SEED_*]: lkas_step loads the literal 0x48C00 into r11 at 0x48B38 and calls it at 0x48B3A
(jsr/n, no delay slot) on every lkas_step path, before the LKAS state machine (0x4A860, called at 0x48C38). The image
points that literal at this routine. The routine:
  1. calls the stock function 0x4B734 (su qualification) exactly as the stock call did (no arguments, result unused);
  2. reads its inputs once (SEED_SNAPSHOT) plus r14 (the speed word the state machine will receive: 0x48C3A mov
     r14,r4; 0x4A880 stores it at 0xFFF85C80, the word the gate compares) and its own block;
  3. updates its own block; then, only when every condition of decide() holds, writes the stock engage counter
     0xFFF85C6E := 750 - N. Nothing else outside its block, ever.
Register and GBR contract [read 0x48B3C-0x48C38, 0x4B734-0x4B84x]: on return r8-r15, GBR (0xFFF85008, read at
0x48B3C) and PR's caller value are as on entry; r0-r7, MACH/MACL and T are free (0x48B3C onward reloads or overwrites
each before use; divs at 0x48B4C uses no MAC). The routine saves PR (it makes a call), calls 0x4B734 (which itself
preserves r8-r14, PR, GBR), and may use only r0-r7 afterwards, or save what it uses. It never changes GBR (or saves
and restores it), never touches the stack beyond its own frame, runs in main-loop context (the counter's only other
writer, 0x4ACB0, is in the same context, so the write cannot race it), and has no loop whose count depends on data.

Why stock keeps full control: the gate at 0x4AC62-0x4ACB0 re-checks state 3, 2 <= speed <= 360 and the three 0x211
bytes on the SAME tick, right after the routine, from the same words, and zeroes the counter on any miss; it then
counts only qualifying ticks and sets the flag at >= 750 [read]. The routine only ever RAISES the counter to 750 - N on
a tick where it saw every one of those conditions hold. So, whatever the routine does:
  - the flag is set only after at least N consecutive qualifying gate ticks (the seed tick included), never fewer;
  - a routine that does not run, decides not to act, or finds anything in doubt leaves exactly the stock 750 ticks.

Before the main cave has run (its block's magic not set) the routine writes nothing to stock RAM: decide() needs the
main block's magic and the main cave's permit pair (consts.SEED_PERMIT_YES and its complement), which only the main
cave writes, at the end of each of its calls. The routine never writes the main block; the main cave never writes the
routine's block (and its magic init covers 0xFFF85D00-0xFFF85EFF only).

What the firmware needs from the spec for this routine (firmware REPORT_24_partial "Second hook"), each explicit:
  - own state area and magic outside the main block's zeroing range: SEED_BASE 0xFFF85F00, 0x40 bytes, magic 'SED1';
    the main block is 0xFFF85D00-0xFFF85EFF (STATE_SIZE 0x200), so stage_magic's zeroing never reaches it;
  - complement-checked words for "calibration valid and no fault": the permit pair (main block +0x080 = 0x5AA5, +0x082
    = 0xA55A), written by the main cave as the last step of every call; 0x5AA5 encodes cal valid, no fault latched or
    seen, reference latched, not a gap or state-fault call (AngleRef.permit_now); anything else, or a broken pair, = no;
  - entry contract at 0x48B3A: jsr/n @r11 (no delay slot), PR = 0x48B3C on entry; preserve r8-r15 and GBR
    (0xFFF85008); r14 = the speed word; r0-r7, MACH, MACL, T free (saving MACH/MACL is allowed, not required);
  - unit harness: bare core, 0x4B734 stubbed as an immediate return (its callees touch peripherals); the stop is the
    return to 0x48B3C; the harness checks r8-r15, GBR and SP on return and that the stub was called exactly once;
  - stack: the routine's frame plus 0x4B734's depth (unmeasured); the two hooks never nest.
Inside tick() rd() of a stock word returns the entry snapshot; an address outside SEED_SNAPSHOT and the routine's
own block raises (a spec bug). Flash (seed_n, seed_n_cmp) is read through the shared Cal object.
"""
import angle_ref_mazda as A
import consts as C

# Every word the routine reads at entry (after the 0x4B734 call), the firmware's struct seed_in. Stock words first,
# then the main cave's words (read only).
SEED_SNAPSHOT = (
  (C.LK_STATE, "u8"),                                   # state left by the previous tick's state machine
  (C.F211[0], "u8"), (C.F211[1], "u8"), (C.F211[2], "u8"),
  (C.SPEED_BAD, "u8"),
  (C.DEB_CTR, "u16"),
  (C.P_RX, "u8"), (C.P_ERR, "u8"), (C.P_CTR, "u8"), (C.P_PC, "u8"), (C.P_REQ, "u16"), (C.P_P8, "u16"),
  (C.TICK_C50, "u16"),
  (C.STATE_BASE + C.STATE_FIELDS["magic"][0], "u32"),
  (C.STATE_BASE + C.STATE_FIELDS["permit"][0], "u16"),
  (C.STATE_BASE + C.STATE_FIELDS["permit_cmp"][0], "u16"),
)
# Flash words read on a call: seed_n and seed_n_cmp (consts.CAL_OFFSETS).
SEED_FLASH = ("seed_n", "seed_n_cmp")

# Defaults the block is (re)initialised with.
INIT = {"stop": 0, "good": 0, "age": C.SEED_CNT_MAX, "last_ctr": 0xFF, "c50": 0xFFFF, "count": 0}

# decide() outcomes (harness only; the firmware has no reason code)
WHY = ("seed", "init", "main_magic", "permit", "n_pair", "n_range", "state", "speed", "f211", "speed_bad", "no_stop",
       "frames", "stale_frames", "counter")


class EngageSeed:
  """One call = one call of the routine from 0x48B3A. ref: the AngleRef whose Mem (RAM) and Cal (flash) it shares."""

  def __init__(self, ref):
    self.mem = ref.mem
    self.ref = ref
    self._snap = None
    self.flip = None             # harness: (addr, kind, xor) applied to this call's read of one snapshot word

  @property
  def cal(self):
    return self.ref.cal

  # ---- block access ----------------------------------------------------------------------------------------------
  def get(self, name):
    """Value of a field and whether it is intact (pair matches)."""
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

  # ---- the routine ---------------------------------------------------------------------------------------------
  def tick(self, r14):
    """r14: the speed word (s16) in r14 at 0x48B3A. Returns a harness record: why (WHY), wrote (value or None),
    writes [(addr, size)] made outside the routine's own block."""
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
    # (0) own block: any doubt re-initialises it, and nothing is decided on that call
    if not self.block_ok():
      self.init_block()
      self.put("c50", self.rd(C.TICK_C50, "u16"))
      return "init", None
    # (1) call continuity: TICK_C50 must be the previous value - 1 (mod 50); otherwise passes ran without this call
    #     (path B, a tester) or the word is wrong: the frame history is dropped
    c50 = self.rd(C.TICK_C50, "u16")
    p_c50 = self.get("c50")[0]
    want = C.TICK_C50_PERIOD - 1 if p_c50 == 0 else p_c50 - 1
    if p_c50 == 0xFFFF or c50 != want:
      self.put("good", 0)
      self.put("age", C.SEED_CNT_MAX)
    self.put("c50", c50)
    # (2) frame history, by the main intake's acceptance (protocol_m1.md 2.1) minus everything about the target:
    #     received this tick, checksum and repeat flags clear, counter moved against the routine's own copy (good);
    #     then req 0x800, marker 5, mode STANDBY or DRIVE, reserved 0, P+0xC 0 (a good ANGLE frame). Any other good
    #     or received-but-bad frame restarts the count.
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
    # (3) the stop latch: set on a call that sees state 6 with speed < 1, i.e. the tick on which the stock state
    #     machine leaves 6 by its speed drop-out (0x4AD52); cleared on a call that sees state 6 with speed >= 1. Any
    #     other exit from 6 (driver override, 0x211 bits, camera fields) leaves it 0: those keep the stock 3.0 s.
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
    """The first condition that fails (WHY), or "seed". Every condition must hold on this call."""
    base = C.STATE_BASE
    if self.rd(base + C.STATE_FIELDS["magic"][0], "u32") != C.STATE_MAGIC:
      return "main_magic"                 # the main cave has never run (or has just cleared its block)
    p = self.rd(base + C.STATE_FIELDS["permit"][0], "u16")
    pc = self.rd(base + C.STATE_FIELDS["permit_cmp"][0], "u16")
    if p != C.SEED_PERMIT_YES or pc != (~C.SEED_PERMIT_YES & 0xFFFF):
      return "permit"                     # calibration invalid, a fault, reference not latched, or a flipped word
    if "seed_n" not in C.CAL_OFFSETS:
      return "n_pair"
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
      return "counter"                    # already at or above the seed value (seeded, or counting past it)
    return "seed"
