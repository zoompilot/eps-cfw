"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Pair runs the reference model and the compiled cave side by side: same inputs, and after every call the same state block,
stock cells, writes and CAN frames. make_image puts a cave build and its calibration on the stock image in memory.
"""
import os
import struct
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import cavemu as E  # noqa: E402
from cavemu import A, C  # noqa: E402
import engage_seed as ES  # noqa: E402

STOCK = open(os.environ.get("EPS_STOCK_IMAGE") or sys.exit("set EPS_STOCK_IMAGE to your own stock image backup"),
             "rb").read()
STATE = range(C.STATE_BASE, C.STATE_BASE + C.STATE_SIZE)
SEEDB = range(C.SEED_BASE, C.SEED_BASE + C.SEED_SIZE)        # the engage-seed routine's own block
OWN = set(STATE) | set(SEEDB)                                 # the emulator keeps both blocks itself, tick to tick
SP_TOP = 0xFFF8BE00
PAIRS = []
CAL53 = CAL6 = ROM_VARIANT = None    # calibration blocks of regions 2 and 3 and the ROM table's variant, set by the caller

def make_image(cave_bin, cal_blob, cal53=None, cal6=None):
  """Stock + cave + calibration + hook literals. A V6 cave from cavemu.load_cave also brings regions 2 to 4 with their
  calibration blocks (cal53, cal6; None: the spec's defaults)."""
  img = bytearray(STOCK)
  img[0x4BB00:0x4BB00 + len(cave_bin)] = cave_bin
  img[C.CAL_ADDR:C.CAL_ADDR + len(cal_blob)] = cal_blob
  E.place_region2(img, cave_bin, cal53, cal6=cal6)
  for e in E.ENTRIES.values():           # every entry's hook literal (revision 2.5: 0x490CC and 0x48C00)
    struct.pack_into(">I", img, e["hook_literal"], e["org"])
  return bytes(img)

def capture_class(base):
  class Cap(base):
    def fw_tick(self):
      self.pre = dict(self.mem.b)
      return super().fw_tick()
  return Cap

class Pair:
  def __init__(self, cave_bin, syms, blob, fill, ref_cls, seed_cls=None):
    v6 = {k: v for k, v in (("cal53", CAL53), ("cal6", CAL6), ("rom_variant", ROM_VARIANT)) if v is not None}
    self.ref = capture_class(ref_cls)(cal_blob=blob, **v6)
    self.seed = (seed_cls or ES.EngageSeed)(self.ref)         # revision 2.5: the seed routine on the same Mem
    self.seed_rec = None
    self.emu = E.CaveEmu(make_image(cave_bin, blob if blob is not None else C.serialise_cal(), CAL53, CAL6), syms)
    self.emu.clear()
    if fill is not None:
      self.ref.mem.wr_bytes(C.STATE_BASE, fill)
      self.emu.wr_bytes(C.STATE_BASE, fill)
    PAIRS.append(self)
    self.stats = {"ticks": 0, "called": 0, "max_cycles": 0, "max_steps": 0, "min_sp": SP_TOP, "cyc": [],
                  "seed_calls": 0, "seed_max_cycles": 0, "seed_min_sp": SP_TOP, "seed_writes": 0, "seed_cyc": []}

  def own(self):
    return self.emu.rd_bytes(C.STATE_BASE, C.STATE_SIZE), self.emu.rd_bytes(C.SEED_BASE, C.SEED_SIZE)

  def load_ram(self, mem_b, own):
    """Emulator RAM = the spec's Mem bytes, except the two blocks the emulator keeps itself."""
    emu = self.emu
    emu.clear()
    emu.wr_bytes(C.STATE_BASE, own[0])
    emu.wr_bytes(C.SEED_BASE, own[1])
    for a, v in mem_b.items():
      if E.RAM0 <= a < E.RAM0 + E.RAMN and a not in OWN:
        emu.ram[a - E.RAM0] = v
      elif E.PER0 <= a < E.PER0 + E.PERN:
        emu.per[a - E.PER0] = v               # TCNT_1, a plain input cell

  def seed_pre(self, mem, inp, errs):
    """Revision 2.5: the 0x48B3A call, spec and emulator side by side (lkas_model._seed_call, then the recorded stock
    post words, lkas_model.replay), before the main cave."""
    sinp, post = inp["seed_in"], inp.get("stock_post")
    emu = self.emu
    mem.wr(C.LK_STATE, "u8", sinp["lk_state"])
    mem.wr(C.DEB_CTR, "u16", sinp["deb_ctr"])
    for a, v in zip(C.F211, sinp["f211"]):
      mem.wr(a, "u8", v)
    own = self.own()
    sb = bytearray(own[1])
    for off, x in sinp.get("seed_poke", ()):
      b = mem.rd_bytes(C.SEED_BASE + off, 1)[0] ^ x
      mem.wr_bytes(C.SEED_BASE + off, bytes([b]))
      sb[off] ^= x
    own = (own[0], bytes(sb))
    self.seed_rec = None
    if sinp.get("seed_on", True):
      r14 = sinp["speed_arg"] ^ sinp.get("r14_xor", 0)
      r14 = r14 - 0x10000 if r14 >= 0x8000 else r14
      self.load_ram(mem.b, own)
      flip = sinp.get("seed_flip")
      self.seed.flip = tuple(flip) if flip else None
      if flip:                                   # a read flip: the word as the routine reads it, RAM restored after
        fa, fk, fx = flip
        emu.wr(fa, fk, emu.rd(fa, fk) ^ fx)
      ok = emu.cave_call("seed", r14=r14)
      w = emu.writes()
      self.seed_last = (emu.cycles, emu.steps, min([a for _, a, n, _ in w if SP_TOP - 0x800 <= a < SP_TOP], default=SP_TOP))
      wrote_addrs = {a + i for _, a, n, _ in w for i in range(n)}
      if flip and not set(range(fa, fa + A.SIZE[fk])) & wrote_addrs:
        emu.wr(fa, fk, emu.rd(fa, fk) ^ fx)
      rec = self.seed.tick(r14)
      self.seed.flip = None
      self.seed_rec = rec
      st = self.stats
      st["seed_calls"] += 1
      st["seed_max_cycles"] = max(st["seed_max_cycles"], emu.cycles)
      st["seed_cyc"].append(emu.cycles)
      stack = [a for _, a, n, _ in w if SP_TOP - 0x800 <= a < SP_TOP]
      if stack:
        st["seed_min_sp"] = min(st["seed_min_sp"], min(stack))
      if not ok:
        errs.append(f"seed entry contract {emu.contract}")
      if emu.rd_bytes(C.SEED_BASE, C.SEED_SIZE) != mem.rd_bytes(C.SEED_BASE, C.SEED_SIZE):
        errs.append("seed block differs")
      if emu.rd(C.DEB_CTR, "u16") != mem.rd(C.DEB_CTR, "u16"):
        errs.append(f"DEB_CTR {emu.rd(C.DEB_CTR, 'u16')} want {mem.rd(C.DEB_CTR, 'u16')}")
      got_w = wrote_addrs - set(SEEDB) - set(range(SP_TOP - 0x800, SP_TOP))
      want_w = {a + i for a, n in rec["writes"] for i in range(n)}
      if got_w != want_w:
        errs.append(f"seed stock writes {sorted(hex(a) for a in got_w ^ want_w)[:6]}")
      if C.DEB_CTR in got_w:
        st["seed_writes"] += 1
      self.seed_emu_wrote = emu.rd(C.DEB_CTR, "u16") if C.DEB_CTR in got_w else None
      own = self.own()
    else:
      self.seed_emu_wrote = None
    # the emulator's own blocks after the seed call; the main cave below reloads RAM from the spec's Mem
    self._own_after_seed = own
    if post is not None:
      mem.wr(C.LK_STATE, "u8", post["lk_state"])
      mem.wr(C.LK_TORQUE_ON, "u8", post["lk_torque_on"])
      mem.wr(C.FADE_STATE, "u8", post["fade_state"])
      mem.wr(C.FADE_GAIN, "s16", post["fade_gain"])
      mem.wr(C.FADE_INTEG, "s32", post["fade_integ"])
      mem.wr(C.DEB_CTR, "u16", post["deb_ctr"])
      mem.wr(C.DEB_FLAG, "u8", post["deb_flag"])

  def tick(self, inp):
    ref, emu = self.ref, self.emu
    # revision 2.4 attack inputs, applied to the emulator exactly as the spec harness applies them to its own Mem and
    # flash (before the tick, called or not): state-block bit flips and calibration flash bit flips
    for name, xv in inp.get("poke", ()):
      off, kind = C.STATE_FIELDS[name]
      n = A.SIZE[kind]
      a = C.STATE_BASE + off
      v = int.from_bytes(emu.rd_bytes(a, n), "big") ^ xv
      emu.wr_bytes(a, v.to_bytes(n, "big"))
    for off, xv in inp.get("cal_poke", ()):
      emu.flash_xor(C.CAL_ADDR + off, xv)
    for off, xv in inp.get("cal6_poke", ()):
      emu.flash_xor(C.CAL6_ADDR + off, xv)
    seed_errs = []
    self._own_after_seed = None
    pre = None
    if "seed_in" in inp:
      pre = lambda mem: self.seed_pre(mem, inp, seed_errs)            # noqa: E731
    core = {k: v for k, v in inp.items() if k not in ("seed_in", "stock_post")}
    o = ref.tick(core, pre=pre)
    self.stats["ticks"] += 1
    if not o["called"]:
      if self._own_after_seed is not None:
        self.emu.wr_bytes(C.SEED_BASE, self._own_after_seed[1])
      return o, None, seed_errs
    self.stats["called"] += 1
    emu.refuse = tuple(inp.get("tx_refuse", ()))
    self.load_ram(ref.pre, self._own_after_seed or self.own())
    regs_ok = emu.cave_call()
    errs = list(seed_errs)
    if not regs_ok:
      errs.append("registers not preserved / no tail jump")
    s = self.stats
    s["max_cycles"] = max(s["max_cycles"], emu.cycles)
    s["max_steps"] = max(s["max_steps"], emu.steps)
    s["cyc"].append(emu.cycles)
    w = emu.writes()
    stack = [a for _, a, n, _ in w if SP_TOP - 0x800 <= a < SP_TOP]
    if stack:
      s["min_sp"] = min(s["min_sp"], min(stack))
    # state block, slot, fade pair
    post = ref.mem
    got_st = emu.rd_bytes(C.STATE_BASE, C.STATE_SIZE)
    want_st = post.rd_bytes(C.STATE_BASE, C.STATE_SIZE)
    if got_st != want_st:
      d = [i for i in range(C.STATE_SIZE) if got_st[i] != want_st[i]]
      names = sorted({n for n, (off, k) in C.STATE_FIELDS.items() for i in d if off <= i < off + A.SIZE.get(k, 8)})
      errs.append(f"state block differs at {len(d)} bytes {names[:6]}")
    for addr, kind in ((C.SLOT, "s16"), (C.FADE_GAIN, "s16"), (C.FADE_INTEG, "s32")):
      # spec writes STOCK_LIM after the cave (lkas_output's job); not compared here
      if emu.rd(addr, kind) != post.rd(addr, kind):
        errs.append(f"{addr:#x} {emu.rd(addr, kind)} want {post.rd(addr, kind)}")
    # stock writes: the cave's own (CPU write watch) plus the can_transmit stub's pending halfword on accept, against
    # the spec's fw_tick writes plus its tx_send writes (buffers, pending halfwords)
    got_w = {a for _, a, n, _ in w for a in range(a, a + n)} - set(STATE) - set(range(SP_TOP - 0x800, SP_TOP))
    got_w |= {C.TX_PEND[h] + i for h, b, ok, _ in emu.tx_calls if ok for i in range(2)}
    want_w = {a + i for a, n in o["writes"] + o["tx_writes"] for i in range(n)} - set(STATE)
    if got_w != want_w:
      errs.append(f"stock writes {sorted(hex(a) for a in got_w ^ want_w)[:6]}")
    # transmit: handle order, bytes, accepted/refused
    want_tx = []
    if o["tx_pending"] & 1:
      want_tx.append((2, o["tx_fast"], 2 not in o["tx_refused"]))
    # revision 2.5.4: the 0x6B3 is expected only if the spec's tx_send handed it over (sent or refused); after a 0x6B2
    # hand-back it is not
    if o["tx_pending"] & 2 and (1 in o["tx_sent"] or 1 in o["tx_refused"]):
      want_tx.append((1, o["tx_slow"], 1 not in o["tx_refused"]))
    got_tx = [(h, b, ok) for h, b, ok, _ in emu.tx_calls]
    if got_tx != want_tx:
      errs.append(f"tx {[(h, b.hex(), ok) for h, b, ok in got_tx]} want {[(h, b.hex(), ok) for h, b, ok in want_tx]}")
    return o, got_tx, errs

