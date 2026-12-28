"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Runs our compiled code on the emulator's bare SH-2A core: the flash image, 64 KiB of RAM and one timer cell, no other peripherals.

- The flash holds a complete image (the stock firmware, our code, the calibration), so the code that runs is the code of the image.
- can_transmit (0x38AA4) is a stop. The harness notes the frame and answers accepted or refused, with the RAM effect of the real one.
- 0x4B734, the stock function whose call the engage routine takes over, is a stop too: it needs peripherals.
- Every store into RAM is logged with its address, size and PC.
"""
import ctypes
import os
import struct
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.environ.get("SH2A_EMU") or sys.exit("set SH2A_EMU to the sh2a_emu folder of the SH-2A emulator (env.example.sh)"))
import sh2a  # noqa: E402

sys.path[:0] = [os.path.join(ROOT, "firmware"), os.path.join(ROOT, "firmware", "gen"), os.path.join(ROOT, "spec")]
import cave_regions as CR  # noqa: E402
import consts as C  # noqa: E402
import entries  # noqa: E402
import reference_model as A  # noqa: E402

ENTRIES = {e["name"]: e for e in entries.entries(C)}     # "main": the controller, "seed": the engage routine

RAM0, RAMN = 0xFFF80000, 0x10000
TIMER0, TIMERN = 0xFFFF8380, 0x10          # holds TCNT_1 (0xFFFF8386), a plain cell here: the harness writes the count
CAN_TX = 0x38AA4                           # can_transmit(handle)
ENGAGE_STOCK = C.SEED_HOOK_STOCK           # 0x4B734
RET = 0x4BAF0                              # erased flash below our code, never executed: the return address of call()
SP_CALL, SP_ENTRY = 0xFFF8BF00, 0xFFF8BE00 # stack for call() and enter(), inside the stock stack
STACK_WINDOW = 0x800                       # stores this far below SP_ENTRY are stack
SCRATCH = 0xFFF87F00                       # free RAM for a pointer argument of call()
GBR = 0xFFF85008                           # GBR as the stock code has it at both hooks
FMT = {"u8": ">B", "s8": ">b", "u16": ">H", "s16": ">h", "u32": ">I", "s32": ">i"}

# The stock words the controller reads once per call, in the order of struct tick_in (firmware/src/cave.h) and of the reference's
# SNAPSHOT: name -> (offset in the struct, kind, address).
TICK_IN_NAMES = """p_rx p_err p_ctr p_pc p_req p_p8 p_pa lk_state lk_torque_on variant sas_invalid fault_word abs_ok_w abs_ok_b abs_bad_b
  fade_state buzz speed m_rel m_abs sas motor_w driver_t g slot_entry stock_lim motor_cmd speed_target speed_bad tick_t0 tick_c50
  fade_gain crc_b seed_magic seed_count seed_count_cmp stock_ovr""".split()
TICK_IN, _end = {}, 0
for _name, (_addr, _kind) in zip(TICK_IN_NAMES, A.SNAPSHOT, strict=True):
  _size = A.SIZE[_kind]
  _end += -_end % _size
  TICK_IN[_name] = (_end, _kind, _addr)
  _end += _size


def u32(v):
  return v & 0xFFFFFFFF


def s32(v):
  v &= 0xFFFFFFFF
  return v - (1 << 32) if v >> 31 else v


class CaveEmu:
  """A bare SH-2A with `image` in flash. syms: {symbol: address} of the build (cave_regions.syms)."""

  def __init__(self, image, syms):
    CR.check_image(bytes(image), C)        # refuses an image whose code calls into flash that is still erased
    self.syms = syms
    self.cpu = sh2a.CPU(flat=False, exceptions=False)
    self.flash = self.cpu.add_region(0, bytes(image), readonly=True)
    self.ram = self.cpu.add_region(RAM0, b"", size=RAMN)
    self.timer = self.cpu.add_region(TIMER0, b"", size=TIMERN)
    self.cpu.stops([RET, CAN_TX, C.LKAS_OUTPUT, ENGAGE_STOCK, ENTRIES["seed"]["pr"]])
    self.cpu.wwatch(RAM0, RAM0 + RAMN, 1 << 16)
    self.refuse = ()                       # handles can_transmit refuses (the reference's input tx_refuse)
    self.tx_calls = []                     # (handle, the 8 bytes of its buffer, accepted) of the last call
    self.stock_calls = []                  # (r11, r14) at each call of 0x4B734 in the last call
    self.cycles = 0                        # length of the last call

  # ---- memory
  def _cell(self, addr):
    return (self.timer, addr - TIMER0) if TIMER0 <= addr < TIMER0 + TIMERN else (self.ram, addr - RAM0)

  def clear(self):
    ctypes.memset(self.ram, 0, RAMN)
    ctypes.memset(self.timer, 0, TIMERN)

  def wr_bytes(self, addr, data):
    buf, o = self._cell(addr)
    buf[o:o + len(data)] = list(data)

  def rd_bytes(self, addr, n):
    buf, o = self._cell(addr)
    return bytes(buf[o:o + n])

  def wr(self, addr, kind, val):
    self.wr_bytes(addr, struct.pack(FMT[kind], val))

  def rd(self, addr, kind):
    return struct.unpack(FMT[kind], self.rd_bytes(addr, A.SIZE[kind]))[0]

  def load(self, cells):
    """RAM and the timer cell = {address: byte}, every other byte 0. Addresses elsewhere (flash) are left out."""
    self.clear()
    for a, v in cells.items():
      if RAM0 <= a < RAM0 + RAMN:
        self.ram[a - RAM0] = v
      elif TIMER0 <= a < TIMER0 + TIMERN:
        self.timer[a - TIMER0] = v

  def writes(self):
    """(address, size) of every RAM store of the last call."""
    return [(a, n) for _pc, a, n, _value in self.cpu.wwatch_log()]

  # ---- calls
  def _run(self, max_steps=2_000_000):
    """Run to the end of a call, answering the two stock functions on the way. Returns the PC it stopped at."""
    s, start = self.cpu.s, self.cpu.s.cycles
    self.tx_calls, self.stock_calls = [], []
    self.cpu.wwatch_clear()
    while True:
      self.cpu.run(max_steps)
      if self.cpu.status_name != "stop_pc":
        raise RuntimeError(f"emulator stopped: {self.cpu.status_name} pc {s.pc:#x} {self.cpu.msg}")
      if s.pc == CAN_TX:
        # accepted: the handle goes into its pending halfword and r0 = 1; refused: nothing is written and r0 = 0
        h = s.r[4] & 0xFFFF
        ok = h not in self.refuse
        if ok and h in C.TX_PEND:
          self.wr(C.TX_PEND[h], "u16", h)
        self.tx_calls.append((h, self.rd_bytes(C.TX_BUF[h], 8) if h in C.TX_BUF else None, ok))
        s.r[0] = int(ok)
      elif s.pc == ENGAGE_STOCK:
        # keeps r8-r14 and GBR as the stock function does; what a callee may change comes back as garbage
        self.stock_calls.append((s.r[11], s.r[14]))
        for r in range(8):
          s.r[r] = 0xDEAD0000 | r << 8 | len(self.stock_calls)
        s.mach, s.macl = 0x0D0D0D0D, 0x0E0E0E0E
        s.sr ^= 1
      else:
        self.cycles = s.cycles - start
        return s.pc
      s.pc = s.pr

  def call(self, name, *args):
    """Call the C function `name` with up to four arguments in r4-r7. Returns r0 as s32; checks the registers it must preserve."""
    s = self.cpu.s
    for i, v in enumerate(args):
      s.r[4 + i] = u32(v)
    keep = {r: 0xA5A50000 | r << 8 | r for r in range(8, 15)}
    keep[13] = C.STATE_BASE                # our code keeps the state block's address in r13 (set by entry_main.S)
    keep[15] = SP_CALL
    for r, v in keep.items():
      s.r[r] = v
    s.pr, s.pc, s.sr, s.gbr = RET, self.syms["_" + name], 0xF0, GBR
    s.mach, s.macl = 0x1111, 0x2222
    pc = self._run()
    if pc != RET or any(s.r[r] != v for r, v in keep.items()) or s.gbr != GBR:
      raise RuntimeError(f"{name}: ended at {pc:#x}, or a register it must preserve has changed")
    return s32(s.r[0])

  def enter(self, entry="main", r14=0):
    """Enter our code as its hook in the stock firmware does, every other register a marker value. True if it came back as the stock code
    expects: r8-r15, GBR, PR, MACH and MACL as on entry, and
      main  jumped on to lkas_output (0x4A43A) with that address in r3;
      seed  returned, after calling 0x4B734 once with r11 and r14 as the stock call had them. r14 is the speed word."""
    e, s = ENTRIES[entry], self.cpu.s
    for r in range(15):
      s.r[r] = 0x5A5A0000 | r << 8 | r
    tail_jump = e["kind"] == "tail_jump"
    s.r[3 if tail_jump else 11] = e["org"]
    if not tail_jump:
      s.r[14] = u32(r14)
    s.r[15], s.pr, s.pc, s.sr, s.gbr = SP_ENTRY, e["pr"], e["org"], 0, e["gbr"]
    s.mach, s.macl = 0x0BADF00D, 0x12345678

    def held():
      return [s.r[r] for r in range(8, 16)] + [s.gbr, s.pr, s.mach, s.macl]
    want = held()
    pc = self._run()
    if held() != want:
      return False
    if tail_jump:
      return pc == s.r[3] == C.LKAS_OUTPUT
    return pc == e["pr"] and self.stock_calls == [(ENGAGE_STOCK, want[6])]
