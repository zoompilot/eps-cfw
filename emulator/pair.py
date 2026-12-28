"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Pair runs the reference model and the compiled code side by side on the same inputs. After every call it compares the state block, the
stock cells, the set of stores and the CAN frames. Build puts a build directory of firmware/build.sh on the stock image, in memory.
"""
import os
import struct
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import cavemu as E  # noqa: E402
from cavemu import A, C, CR  # noqa: E402

CAL = "R-S1"                                               # the release's calibration (consts.V6_CALS)
CAVE_DIR = os.path.join(E.ROOT, "firmware", "out", "cave")
STATE = set(range(C.STATE_BASE, C.STATE_BASE + C.STATE_SIZE))
SEED = set(range(C.SEED_BASE, C.SEED_BASE + C.SEED_SIZE))  # the engage routine's own block
STACK = set(range(E.SP_ENTRY - E.STACK_WINDOW, E.SP_ENTRY))
KNOT = C.ROM_LIM_KNOT                                      # the one word of the raised limit table that our code reads itself


def cells(stores):
  """{every byte address} of [(address, size)]"""
  return {a + i for a, n in stores for i in range(n)}


def stock_image():
  return open(os.environ.get("EPS_STOCK_IMAGE") or sys.exit("set EPS_STOCK_IMAGE to your own stock image backup (env.example.sh)"),
              "rb").read()


class Build:
  """A build directory with the release's calibration: the image, its symbols, and reference models with the same calibration.
  The image has our code, the calibration, the two hooks and the one table word our code reads. The limit tables that only stock code
  reads stay as in stock, and nothing is sealed: it is for the bare core, not for a boot."""

  def __init__(self, outdir):
    self.main, self.cal53, self.cal6 = C.v6_blobs(CAL)
    blocks = [(C.CAL_ADDR, self.main), (CR.CAL53_ADDR, self.cal53), (CR.CAL6_ADDR, self.cal6)]
    img = CR.place(stock_image(), CR.load(outdir, C), blocks)
    for e in E.ENTRIES.values():
      struct.pack_into(">I", img, e["hook_literal"], e["org"])
    self.knot_word = C.ROM_R_VALS[(KNOT - 0x5666C) // 2]     # 0x5666C: the first value of the limit table
    struct.pack_into(">H", img, KNOT, self.knot_word)
    self.image, self.syms = bytes(img), CR.syms(outdir)

  def cpu(self):
    return E.CaveEmu(self.image, self.syms)

  def reference(self, cls=A.AngleRef):
    ref = cls(cal_blob=self.main, cal53=self.cal53, cal6=self.cal6, rom_variant=C.V6_CALS[CAL]["rom_variant"])
    ref.mem.wr(KNOT, "u16", self.knot_word)
    return ref


def keep_entry_ram(cls):
  """cls, keeping the RAM as the controller finds it: that is what the compiled code starts from"""
  class Kept(cls):
    def fw_tick(self):
      self.entry_ram = dict(self.mem.b)
      return super().fw_tick()
  return Kept


class Pair:
  """tick(inputs) runs one call on both sides and returns (what the reference put out, [every difference]). inputs: as in
  reference_model.default_inputs and its extras, and "cells": [(address, kind, value), ...], stock RAM written just before the call."""

  def __init__(self, build, cls=A.AngleRef):
    self.ref, self.emu = build.reference(keep_entry_ram(cls)), build.cpu()
    self.longest = 0                       # cycles of the longest call

  def tick(self, inp):
    ref, emu = self.ref, self.emu
    # bit flips in the state block and in the calibration, as the reference applies them to its own
    for name, x in inp.get("poke", ()):
      off, kind = C.STATE_FIELDS[name]
      n = A.SIZE[kind]
      v = int.from_bytes(emu.rd_bytes(C.STATE_BASE + off, n), "big") ^ x
      emu.wr_bytes(C.STATE_BASE + off, v.to_bytes(n, "big"))
    for key, base in (("cal_poke", C.CAL_ADDR), ("cal6_poke", C.CAL6_ADDR)):
      for off, x in inp.get(key, ()):
        emu.flash[base + off] ^= x
    out = ref.tick(inp, pre=lambda mem: [mem.wr(*c) for c in inp.get("cells", ())])
    if not out["called"]:
      return out, []
    # the compiled code keeps its own two blocks from call to call; everything else comes from the reference's RAM
    own = emu.rd_bytes(C.STATE_BASE, C.STATE_SIZE), emu.rd_bytes(C.SEED_BASE, C.SEED_SIZE)
    emu.load({a: v for a, v in ref.entry_ram.items() if a not in STATE and a not in SEED})
    emu.wr_bytes(C.STATE_BASE, own[0])
    emu.wr_bytes(C.SEED_BASE, own[1])
    emu.refuse = tuple(inp.get("tx_refuse", ()))
    diff = [] if emu.enter() else ["registers not preserved, or no jump to lkas_output"]
    self.longest = max(self.longest, emu.cycles)
    got, want = emu.rd_bytes(C.STATE_BASE, C.STATE_SIZE), ref.mem.rd_bytes(C.STATE_BASE, C.STATE_SIZE)
    if got != want:
      at = [i for i in range(C.STATE_SIZE) if got[i] != want[i]]
      names = sorted({n for n, (off, k) in C.STATE_FIELDS.items() for i in at if off <= i < off + A.SIZE[k]})
      diff.append(f"state block differs at {len(at)} bytes {names[:6]}")
    for addr, kind in ((C.SLOT, "s16"), (C.FADE_GAIN, "s16"), (C.FADE_INTEG, "s32")):
      if emu.rd(addr, kind) != ref.mem.rd(addr, kind):
        diff.append(f"{addr:#x} {emu.rd(addr, kind)} want {ref.mem.rd(addr, kind)}")
    # stores outside our own block and the stack: the code's own, plus the pending halfword can_transmit writes
    got = cells(emu.writes()) - STATE - STACK | cells((C.TX_PEND[h], 2) for h, _b, ok in emu.tx_calls if ok)
    want = cells(out["writes"] + out["tx_writes"]) - STATE
    if got != want:
      diff.append(f"stores into stock RAM {sorted(hex(a) for a in got ^ want)[:6]}")
    # frames, in order: the fast one (handle 2), then the slow one (handle 1). When the reference takes back a refused fast frame it does
    # not hand over the slow one.
    fast, slow, refused = C.TX_HANDLE_FAST, C.TX_HANDLE_SLOW, out["tx_refused"]
    want = [(fast, out["tx_fast"], fast not in refused)] if out["tx_pending"] & 1 else []
    if out["tx_pending"] & 2 and slow in out["tx_sent"] + refused:
      want.append((slow, out["tx_slow"], slow not in refused))
    if emu.tx_calls != want:
      diff.append(f"frames {emu.tx_calls} want {want}")
    return out, diff
