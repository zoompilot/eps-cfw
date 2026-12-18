"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

WP6: run the compiled cave on the emulator's strict SH-2A core (bare CPU: flash image + 64 KiB RAM, no peripherals),
the WP1 ops_unit pattern. Shared by unit.py (proof 1) and ticks.py (proof 2).

- The flash holds a complete test image (stock + cave + calibration block), so the code that runs is the code of the
  image, byte for byte.
- can_transmit (0x38AA4) is replaced by a stop: the harness records (handle, the 8 bytes of that handle's buffer,
  the cycle count) and returns 1 to the caller. The real can_transmit runs in proof 3 (replay of the full firmware).
- A write watch over the whole RAM logs every store with its PC.
"""
import ctypes
import os
import struct
import sys

EMU = os.environ.get("SH2A_EMU") or sys.exit("set SH2A_EMU to the sh2a_emu folder of the SH-2A emulator (README)")
sys.path.insert(0, EMU)
import sh2a  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
FW = os.path.dirname(HERE)
# EPS_SPEC_DIR if set (revision 2.3: eps_angle/spec23), else the sibling "spec". Every harness imports the spec
# through this module, so this is the one switch for proofs 1-3; SPEC_ID goes into every result header.
SPEC = os.path.abspath(os.environ.get("EPS_SPEC_DIR") or os.path.join(os.path.dirname(FW), "spec30"))
sys.path.insert(0, SPEC)
sys.path.insert(0, os.path.join(SPEC, "tests"))
import angle_ref_mazda as A  # noqa: E402
import consts as C  # noqa: E402
sys.path.insert(0, os.path.join(FW, "gen"))
import entries as ENT  # noqa: E402
ENTRIES = {e["name"]: e for e in ENT.entries(C)}
import hashlib  # noqa: E402
SPEC_ID = {"spec_dir": SPEC, "consts_sha256": hashlib.sha256(open(os.path.join(SPEC, "consts.py"), "rb").read()).hexdigest(),
           "angle_ref_sha256": hashlib.sha256(open(os.path.join(SPEC, "angle_ref_mazda.py"), "rb").read()).hexdigest()}
SPEC_LINE = f"spec {SPEC_ID['spec_dir']} consts.py sha256 {SPEC_ID['consts_sha256']}"
print(SPEC_LINE, file=sys.stderr, flush=True)

M32 = 0xFFFFFFFF
RAM0, RAMN = 0xFFF80000, 0x10000
RET = 0x4BAF0                 # erased flash below the cave, never executed: return address / stop
TRAMP_RET = C.LKAS_OUTPUT     # the trampoline's tail jump
CAN_TX = 0x38AA4
SP0 = 0xFFF8BF00              # stack for unit calls (inside the stock stack region 0xFFF8xxxx; RAM is private here)
CTX = 0xFFF87E00              # struct tick_in for unit calls
OUT = 0xFFF87F00              # out parameters for unit calls
STACK_ARG = 0xFFF87F40
TX_BUF = {2: 0xFFF8AB28, 1: 0xFFF8AB20}

# struct tick_in layout (cave.h, pinned by _Static_assert there): name -> (offset, kind, stock address or None)
TICK_IN = {
  "p_rx": (0, "u8", C.P_RX), "p_err": (1, "u8", C.P_ERR), "p_ctr": (2, "u8", C.P_CTR), "p_pc": (3, "u8", C.P_PC),
  "p_req": (4, "u16", C.P_REQ), "p_p8": (6, "u16", C.P_P8), "p_pa": (8, "u16", C.P_PA),
  "lk_state": (10, "u8", C.LK_STATE), "lk_torque_on": (11, "u8", C.LK_TORQUE_ON), "variant": (12, "u8", C.LK_VARIANT),
  "sas_invalid": (13, "u8", C.SAS_INVALID), "fault_word": (14, "u16", C.FAULT_WORD), "abs_ok_w": (16, "u16", C.ABS_OK_W),
  "abs_ok_b": (18, "u8", C.ABS_OK_B), "abs_bad_b": (19, "u8", C.ABS_BAD_B), "fade_state": (20, "u8", C.FADE_STATE),
  "buzz": (21, "u8", C.BUZZ_FLAG), "speed": (22, "s16", C.SPEED), "m_rel": (24, "s16", C.M_REL),
  "m_abs": (26, "s16", C.M_ABS), "sas": (28, "s16", C.SAS), "motor_w": (30, "s16", C.MOTOR_W),
  "driver_t": (32, "s16", C.DRIVER_T), "g": (34, "s16", C.G_ADDR), "slot_entry": (36, "s16", C.SLOT),
  "stock_lim": (38, "s16", C.STOCK_LIM), "motor_cmd": (40, "s16", C.MOTOR_CMD),
  "speed_target": (42, "s16", C.SPEED_TARGET), "speed_bad": (44, "u8", C.SPEED_BAD),     # revision 2.2
  "tick_t0": (46, "u16", C.TICK_T0), "tick_c50": (48, "u16", C.TICK_C50),                  # revision 2.4
  "fade_gain": (50, "s16", C.FADE_GAIN), "crc_b": (52, "u32", C.CRC_PTR_B),
  "seed_magic": (56, "u32", C.SEED_BASE + C.SEED_FIELDS["magic"][0]),                        # revision 2.5
  "seed_count": (60, "u16", C.SEED_BASE + C.SEED_FIELDS["count"][0]),
  "seed_count_cmp": (62, "u16", C.SEED_BASE + C.SEED_FIELDS["count"][0] + 2),
  "stock_ovr": (64, "u16", C.STOCK_OVR_CNT),                                                 # revision 2.7 round 4
  "v_raw": (68, "s32", None), "dlim": (72, "s32", None), "lim": (76, "s32", None), "dt": (80, "s32", None),
  "stock_binds": (84, "u8", None), "auth_binds": (85, "u8", None),
  "ff": (86, "s16", None),                                                                    # revision 2.8
}
TICK_IN_SIZE = 88
# revision 2.5: struct seed_in (cave.h), the seed routine's engage_seed.SEED_SNAPSHOT
import engage_seed as ES  # noqa: E402
SEED_IN = {
  "lk_state": (0, "u8", C.LK_STATE), "f211_0": (1, "u8", C.F211[0]), "f211_1": (2, "u8", C.F211[1]),
  "f211_2": (3, "u8", C.F211[2]), "speed_bad": (4, "u8", C.SPEED_BAD), "deb_ctr": (6, "u16", C.DEB_CTR),
  "p_rx": (8, "u8", C.P_RX), "p_err": (9, "u8", C.P_ERR), "p_ctr": (10, "u8", C.P_CTR), "p_pc": (11, "u8", C.P_PC),
  "p_req": (12, "u16", C.P_REQ), "p_p8": (14, "u16", C.P_P8), "tick_c50": (16, "u16", C.TICK_C50),
  "main_magic": (20, "u32", C.STATE_BASE + C.STATE_FIELDS["magic"][0]),
  "permit": (24, "u16", C.STATE_BASE + C.STATE_FIELDS["permit"][0]),
  "permit_cmp": (26, "u16", C.STATE_BASE + C.STATE_FIELDS["permit_cmp"][0]),
}
SEED_IN_SIZE = 28
assert [(a, k) for _, (o, k, a) in SEED_IN.items()] == list(ES.SEED_SNAPSHOT), "SEED_IN != spec SEED_SNAPSHOT"
SEED_STUB = C.SEED_HOOK_STOCK           # 0x4B734: stubbed in the bare-core harness (its callees touch peripherals)
SEED_RET = ENTRIES["seed"]["pr"]        # 0x48B3C: the seed entry returns here
# revision 2.1: the harness table must be the spec's SNAPSHOT, in order (the build asserts the C struct the same way)
assert [(a, k) for _, (o, k, a) in TICK_IN.items() if a is not None] == list(A.SNAPSHOT), "TICK_IN != spec SNAPSHOT"
_offs = [o for _, (o, k, a) in TICK_IN.items() if a is not None]
assert _offs == sorted(_offs), "TICK_IN offsets not in SNAPSHOT order"
STOCK_INPUTS = sorted({(addr, A.SIZE[k]) for _, (o, k, addr) in TICK_IN.items() if addr is not None})
FMT = {"u8": ">B", "s8": ">b", "u16": ">H", "s16": ">h", "u32": ">I", "s32": ">i"}


def u32(v):
  return v & M32


def s32(v):
  v &= M32
  return v - (1 << 32) if v & 0x80000000 else v


def syms_of(outdir):
  syms = {}
  for line in open(os.path.join(outdir, "cave.nm")):
    p = line.split()
    if len(p) == 3:
      syms[p[2]] = int(p[0], 16)
  return syms


class CaveEmu:
  """A bare SH-2A with the test image in flash. ram = the ctypes buffer of 0xFFF80000-0xFFF8FFFF."""

  def __init__(self, image, syms, wwatch=True, cov=True):
    self.syms = syms
    self.img = bytes(image)
    self.cpu = sh2a.CPU(flat=False, exceptions=False)
    self.flash = self.cpu.add_region(0, self.img, readonly=True)
    self.ram = self.cpu.add_region(RAM0, b"", size=RAMN)
    self.cov = self.cpu.cov_on(0x50000) if cov else None
    self.cpu.stops([RET, CAN_TX, TRAMP_RET, SEED_STUB, SEED_RET])
    self.stub_calls = []           # revision 2.5: (r11, r14, sp) at each entry of the 0x4B734 stub
    if wwatch:
      self.cpu.wwatch(RAM0, RAM0 + RAMN, 1 << 16)
    self.tx_calls = []
    self.serve_stub = True
    self.refuse = ()               # handles the can_transmit stub refuses on the next call (spec input tx_refuse)
    self.steps = self.cycles = 0

  # ---- RAM ---------------------------------------------------------------------------------------------------------
  def clear(self):
    ctypes.memset(self.ram, 0, RAMN)

  def wr_bytes(self, addr, data):
    o = addr - RAM0
    self.ram[o:o + len(data)] = list(data)

  def rd_bytes(self, addr, n):
    o = addr - RAM0
    return bytes(self.ram[o:o + n])

  def wr(self, addr, kind, val):
    self.wr_bytes(addr, struct.pack(FMT[kind], val))

  def rd(self, addr, kind):
    return struct.unpack(FMT[kind], self.rd_bytes(addr, A.SIZE[kind]))[0]

  def load_mem(self, mem):
    """Copy a spec Mem (sparse dict) into emulator RAM; every other RAM byte is 0."""
    self.clear()
    for a, v in mem.b.items():
      if RAM0 <= a < RAM0 + RAMN:
        self.ram[a - RAM0] = v

  def flash_xor(self, addr, x):
    """Revision 2.4 harness input cal_poke: flip bits of the calibration in flash under the running cave (the CPU's
    flash buffer is the region it reads; the code is untouched)."""
    assert C.CAL_ADDR <= addr < C.CAL_ADDR + C.CAL_LENGTH
    self.flash[addr] ^= x

  # ---- calls -------------------------------------------------------------------------------------------------------
  def _run(self, max_steps=2_000_000):
    """Run until RET or the trampoline's tail jump; serve can_transmit stops. Returns the stop PC."""
    cpu, s = self.cpu, self.cpu.s
    while True:
      cpu.run(max_steps)
      st = cpu.status_name
      if st != "stop_pc":
        raise RuntimeError(f"emulator stopped: {st} pc {s.pc:#x} {cpu.msg}")
      if s.pc == CAN_TX:
        # can_transmit stub, modelled by its RAM effect as the spec does: accept -> the handle goes into its pending
        # halfword (C.TX_PEND), r0 = 1; refuse (handle in self.refuse) -> nothing written, r0 = 0.
        h = s.r[4] & 0xFFFF
        buf = TX_BUF.get(h)
        ok = h not in self.refuse
        if ok and h in C.TX_PEND:
          self.wr(C.TX_PEND[h], "u16", h)
        self.tx_calls.append((h, self.rd_bytes(buf, 8) if buf else None, ok, s.cycles))
        s.r[0] = 1 if ok else 0
        s.pc = s.pr
        continue
      if s.pc == SEED_STUB and self.serve_stub:
        # 0x4B734 stub (revision 2.5 seed harness): returns at once. It models a stock callee that preserves r8-r14,
        # PR's return and GBR (as 0x4B734 does [read]) and leaves r0-r7, MACH, MACL and T as garbage.
        self.stub_calls.append((s.r[11], s.r[14], s.r[15]))
        for r in range(0, 8):
          s.r[r] = u32(0xDEAD0000 | (r << 8) | len(self.stub_calls))
        s.mach, s.macl = 0x0D0D0D0D, 0x0E0E0E0E
        s.sr ^= 1
        s.pc = s.pr
        continue
      return s.pc

  def call(self, name, *args, stack_args=(), max_steps=2_000_000):
    """Call C function `name` (GCC SH ABI: r4-r7, then the stack). Returns r0 as s32. Checks r8-r14, r15, GBR."""
    s = self.cpu.s
    for i, v in enumerate(args):
      s.r[4 + i] = u32(v)
    sp = SP0
    if stack_args:
      sp -= 4 * len(stack_args)
      for i, v in enumerate(stack_args):
        self.wr(sp + 4 * i, "s32", s32(v))
    for r in range(8, 15):
      s.r[r] = u32(0xA5A50000 | (r << 8) | r)
    s.r[13] = C.STATE_BASE      # revision 3.2: r13 is the state block's base inside the cave (cave.h st_base, set by tramp.S)
    s.r[15] = sp
    s.pr = RET
    s.pc = self.syms["_" + name]
    s.sr = 0xF0
    s.gbr = 0xFFF85008
    s.mach, s.macl = 0x1111, 0x2222
    st0, cy0 = s.steps, s.cycles
    self.tx_calls = []
    self.cpu.wwatch_clear()
    pc = self._run(max_steps)
    self.steps, self.cycles = s.steps - st0, s.cycles - cy0
    if pc != RET:
      raise RuntimeError(f"{name}: returned to {pc:#x}")
    if not (all(s.r[r] == (C.STATE_BASE if r == 13 else u32(0xA5A50000 | (r << 8) | r)) for r in range(8, 15))
            and s.r[15] == sp and s.gbr == 0xFFF85008):
      raise RuntimeError(f"{name}: callee-saved registers not preserved")
    return s32(s.r[0])

  def cave_call(self, entry="main", r14=0, max_steps=2_000_000):
    """Enter a cave entry (gen/entries.py) exactly as its hook does, with every other register a marker value.
    main ("tail_jump"): jsr @r3 at 0x49044, PR = 0x49048, GBR = 0xFFF85008, r3 = 0x4BB00; runs to its tail jump to
      lkas_output. True iff r8-r15, GBR, PR, MACH, MACL are as on entry and r3 = 0x4A43A.
    seed ("call_return", revision 2.5): jsr/n @r11 at 0x48B3A, r11 = the entry, PR = 0x48B3C, GBR = 0xFFF85008,
      r14 = the speed word (s16, sign-extended); 0x4B734 is the stub above; runs to the return at PR. True iff r8-r15,
      GBR, PR, MACH, MACL are as on entry, the stub was entered exactly once, with r11 = 0x4B734 and r14 as on entry
      (exactly the registers the stock call left it). self.contract holds the details."""
    e = ENTRIES[entry]
    s = self.cpu.s
    for r in range(0, 15):
      s.r[r] = u32(0x5A5A0000 | (r << 8) | r)
    if e["kind"] == "tail_jump":
      assert e["stock_target"] == TRAMP_RET
      s.r[3] = e["org"]
    else:
      s.r[11] = e["org"]
      s.r[14] = u32(r14)
    want = {r: s.r[r] for r in range(8, 15)}
    sp = 0xFFF8BE00
    s.r[15] = sp
    s.pr = e["pr"]
    s.pc = e["org"]
    s.sr = 0x00
    s.gbr = e["gbr"]
    s.mach, s.macl = 0x0BADF00D, 0x12345678
    st0, cy0 = s.steps, s.cycles
    self.tx_calls = []
    self.stub_calls = []
    self.cpu.wwatch_clear()
    pc = self._run(max_steps)
    self.steps, self.cycles = s.steps - st0, s.cycles - cy0
    common = (all(s.r[r] == want[r] for r in range(8, 15)) and s.r[15] == sp and s.gbr == e["gbr"] and s.pr == e["pr"]
              and s.mach == 0x0BADF00D and s.macl == 0x12345678)
    if e["kind"] == "tail_jump":
      self.contract = {"stop": pc, "regs": common, "r3": s.r[3]}
      return pc == TRAMP_RET and common and s.r[3] == C.LKAS_OUTPUT
    stub_ok = len(self.stub_calls) == 1 and self.stub_calls[0][0] == C.SEED_HOOK_STOCK and self.stub_calls[0][1] == want[14]
    self.contract = {"stop": pc, "regs": common, "stub_calls": list(self.stub_calls), "stub_ok": stub_ok,
                     "stack_at_stub": sp - self.stub_calls[0][2] if self.stub_calls else None}
    return pc == SEED_RET and common and stub_ok

  def writes(self):
    """(pc, addr, size, value) of every RAM store since the last call started."""
    return self.cpu.wwatch_log()

  # ---- struct tick_in ----------------------------------------------------------------------------------------------
  def ctx_set(self, **kw):
    for k, v in kw.items():
      o, kind, _ = TICK_IN[k]
      self.wr(CTX + o, kind, int(v))

  def ctx_get(self, k):
    o, kind, _ = TICK_IN[k]
    return self.rd(CTX + o, kind)


def check_tick_in_layout(emu):
  """snapshot() must put each stock input at the offset TICK_IN says: write a distinct value to every input address,
  call snapshot(CTX), read the fields back."""
  emu.clear()
  vals = {}
  for i, (name, (o, kind, addr)) in enumerate(TICK_IN.items()):
    if addr is None:
      continue
    v = {"u8": 0x11 + i, "u16": 0x1100 + 7 * i, "s16": -(0x1100 + 7 * i), "u32": 0x11223300 + i}[kind]
    emu.wr(addr, kind, v)
    vals[name] = v
  emu.call("snapshot", CTX)
  bad = [n for n, v in vals.items() if emu.ctx_get(n) != v]
  assert not bad, f"tick_in layout mismatch: {bad}"
  return len(vals)


def check_seed_in_layout(emu):
  """Revision 2.5: seed_snapshot() must put each word at the offset SEED_IN says (same method as tick_in)."""
  emu.clear()
  vals = {}
  for i, (name, (o, kind, addr)) in enumerate(SEED_IN.items()):
    v = {"u8": 0x21 + i, "u16": 0x2100 + 7 * i, "u32": 0x21223300 + i}[kind]
    emu.wr(addr, kind, v)
    vals[name] = v
  emu.call("seed_snapshot", CTX)
  bad = [n for n, v in vals.items() if emu.rd(CTX + SEED_IN[n][0], SEED_IN[n][1]) != v]
  assert not bad, f"seed_in layout mismatch: {bad}"
  return len(vals)
