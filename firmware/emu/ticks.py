"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

WP6 proof 2 (tick level): the whole cave, entered at 0x4BB00 through the trampoline exactly as the hook enters it,
run tick by tick on the emulator's SH-2A core next to the spec (AngleRef.tick), from the same stock inputs.

Per called tick:
  - the spec harness writes this tick's stock inputs into its Mem (stock_parse_into, INPUT_ADDR, the ABS flags,
    STOCK_LIM); every byte of Mem outside the state block is copied into emulator RAM (all other stock bytes 0).
    The emulator keeps its OWN state block from tick to tick: nothing of the spec's state is copied in after start.
  - the cave runs 0x4BB00 .. tail jump to 0x4A43A, with can_transmit stubbed (records handle and buffer bytes).
  - compared byte for byte: the 0x300-byte state block; the slot 0xFFF85094; the fade pair; the set of stock
    addresses written (state block, stack and the two TX buffers excluded) against the spec's writes; the transmit
    calls (handle order, 8 payload bytes) against tx_pending/tx_fast/tx_slow; registers preserved across the call
    (r8-r15, GBR, PR, MACH, MACL; r3 = 0x4A43A at the tail jump).
  - golden scenarios: the per-tick record built from the EMULATOR's outputs (reason from its state block, slot only if
    it wrote 0xFFF85094, stock_writes, tx_6b2/tx_6b3 from the bytes handed to can_transmit) must equal the golden
    file's expect list.
Skipped ticks ({"called": False}) run only the spec harness (stock RAM changes; the cave does not run).

usage: python3 ticks.py OUTDIR [--rand N] [--ref CLASS] [--seed-ref NAME] [--json F] [--stop-first]
  --ref CLASS  compare against spec/negative_controls.CLASS instead of the spec (used to show that a negative-control
               build is the intended mutation); revision 2.5: also a class of neg/refs25.py
  --seed-ref NAME  revision 2.5, the seed side: a spec tests/test_seed_controls.MUTANTS name (the spec's own patch,
               held for the whole run) or an EngageSeed class of neg/refs25.py
  --rand25 N / --len25 T  revision 2.5 corpus random25 (gen25.py: closed-loop lkas_model runs with random stops and
               seed-path attacks, replayed open loop); --only25: goldens and random25 only
"""
import argparse
import json
import os
import random
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import cavemu as E  # noqa: E402
from cavemu import A, C  # noqa: E402
import helpers as H  # noqa: E402
import scenarios as S  # noqa: E402
import test_properties as TP  # noqa: E402
import negative_controls as NC  # noqa: E402
from unit import make_image  # noqa: E402
import gen22  # noqa: E402
import gen23  # noqa: E402
import gen24  # noqa: E402
import engage_seed as ES  # noqa: E402
import lkas_model as L  # noqa: E402
import gen25  # noqa: E402
sys.path.insert(0, os.path.join(E.FW, "neg"))
import refs25  # noqa: E402  (revision 2.5 negative controls: reference classes the spec has none for)

GOLD = os.path.join(E.SPEC, "tests", "golden", "rev27")   # 2.7 TRIAL: the 2.7 goldens (spec27/tests/conftest.py)
STATE = range(C.STATE_BASE, C.STATE_BASE + C.STATE_SIZE)
SEEDB = range(C.SEED_BASE, C.SEED_BASE + C.SEED_SIZE)        # revision 2.5: the seed routine's own block
OWN = set(STATE) | set(SEEDB)                                 # the emulator keeps both blocks itself, tick to tick
TXB = set(range(0xFFF8AB20, 0xFFF8AB30))
SP_TOP = 0xFFF8BE00
# the spec's property calibrations (spec23: instant, release, ff_clip, first_drive, pd, fd_v3, target_v3)
CALS = dict(TP.CALS)
REFUSE_P = 0.02
PAIRS = []


def capture_class(base):
  class Cap(base):
    def fw_tick(self):
      self.pre = dict(self.mem.b)
      return super().fw_tick()
  return Cap


# V6: the calibration blocks of regions 2 and 3 and the ROM table's variant, the same on both sides (v6_pair.py sets them;
# None: V5.2, or the spec's defaults)
CAL53 = CAL6 = ROM_VARIANT = None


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

  def emu_record(self, got_tx):
    """The golden-format record from the emulator's own outputs."""
    emu = self.emu
    w = emu.writes()
    rec = {"reason": emu.rd(C.STATE_BASE + C.STATE_FIELDS["reason"][0], "u8"),
           "slot": emu.rd(C.SLOT, "s16") if any(a <= C.SLOT < a + n for _, a, n, _ in w) else None}
    others = sorted({a for _, a, n, _ in w} - {C.SLOT} - set(STATE) - TXB - set(range(SP_TOP - 0x800, SP_TOP)))
    if others:
      rec["stock_writes"] = [f"0x{a:08X}" for a in others]
    for h, b, ok in got_tx:
      rec["tx_6b2" if h == 2 else "tx_6b3"] = b.hex()
    refused = [h for h, b, ok in got_tx if not ok]
    if refused:
      rec["tx_refused"] = refused
    return rec


def run_random25(cave_bin, syms, ref_cls, seed_cls, n_seq, n_ticks, stop_first):
  """Revision 2.5 (gen25.py): closed-loop runs of the spec's lkas_model with random drives and seed-path attacks,
  replayed open loop here like the seed goldens (seed routine and main cave on the emulator next to the spec)."""
  out = {"sequences": [], "ticks": 0, "called": 0, "seed_calls": 0, "spec_mismatch_ticks": 0, "first": None,
         "max_cycles": 0, "seed_max_cycles": 0, "stack_bytes": 0, "seed_stack_bytes": 0, "spec_raised": []}
  ex = {"seeds_spec": 0, "seeds_emu": 0, "why": {}, "attacks": {}, "attack_ticks": 0, "attack_on_seed_tick": 0,
        "attack_within_10_of_seed": 0, "stock_frame_runs": 0, "stock_frame_seeds": 0, "pullaways": 0,
        "state6_entries": 0, "seed_values": {}}
  for k in range(n_seq):
    seed = 0x2525 + 7919 * k
    cal, inputs, desc = gen25.sequence(random.Random(seed), n_ticks)
    desc["seed"] = hex(seed)
    if inputs is None:
      out["spec_raised"].append(f"seed {seed:#x} (closed loop): {desc['spec_raised']}")
      out["sequences"].append(desc)
      continue
    p = Pair(cave_bin, syms, S.cal_blob(cal), None, ref_cls, seed_cls)
    seed_ticks, att_ticks = [], []
    mism = 0
    for i, inp in enumerate(inputs):
      sinp = inp["seed_in"]
      attacked = bool(sinp.get("seed_flip") or sinp.get("seed_poke") or sinp.get("r14_xor") or inp.get("poke")
                      or inp.get("cal_poke"))
      try:
        o, _, errs = p.tick(inp)
      except Exception as e:                 # noqa: BLE001 (a spec exception ends the sequence; reported)
        out["spec_raised"].append(f"seed {seed:#x} tick {i}: {type(e).__name__}: {str(e)[:120]}")
        break
      sr = p.seed_rec
      if sr is not None:
        ex["why"][sr["why"]] = ex["why"].get(sr["why"], 0) + 1
        if sr["wrote"] is not None:
          ex["seeds_spec"] += 1
          ex["seed_values"][sr["wrote"]] = ex["seed_values"].get(sr["wrote"], 0) + 1
          seed_ticks.append(i)
          ex["stock_frame_seeds"] += desc["torque_frames"]
          ex["attack_on_seed_tick"] += attacked
      if p.seed_emu_wrote is not None:
        ex["seeds_emu"] += 1
      if attacked:
        att_ticks.append(i)
      if errs:
        mism += 1
        if out["first"] is None:
          out["first"] = f"seed {seed:#x} tick {i}: {errs[:3]}"
        if stop_first:
          break
    ex["attack_ticks"] += len(att_ticks)
    ex["attack_within_10_of_seed"] += sum(1 for a in att_ticks if any(0 <= s_ - a <= 10 for s_ in seed_ticks))
    # attacks within +-2 ticks of where the same drive seeds without attacks (gen25 anchors): the seed decision itself
    # attacked, whether or not the attack then prevented the seed
    anc = desc.get("anchor_seed_ticks", [])
    ex["attack_on_unattacked_seed_tick_pm2"] = ex.get("attack_on_unattacked_seed_tick_pm2", 0) + sum(
      1 for a in att_ticks if any(abs(s_ - a) <= 2 for s_ in anc))
    ex["seeds_prevented_vs_unattacked"] = ex.get("seeds_prevented_vs_unattacked", 0) + max(0, len(anc) - len(seed_ticks))
    for a, c in desc["attacks"].items():
      ex["attacks"][a] = ex["attacks"].get(a, 0) + c
    ex["stock_frame_runs"] += desc["torque_frames"]
    ex["pullaways"] += desc["pullaways"]
    ex["state6_entries"] += desc["state6_entries"]
    desc["mismatch_ticks"] = mism
    desc["emu_seeds_at"] = seed_ticks[:12]
    out["sequences"].append(desc)
    st = p.stats
    out["ticks"] += st["ticks"]
    out["called"] += st["called"]
    out["seed_calls"] += st["seed_calls"]
    out["spec_mismatch_ticks"] += mism
    out["max_cycles"] = max(out["max_cycles"], st["max_cycles"])
    out["seed_max_cycles"] = max(out["seed_max_cycles"], st["seed_max_cycles"])
    out["stack_bytes"] = max(out["stack_bytes"], SP_TOP - st["min_sp"])
    out["seed_stack_bytes"] = max(out["seed_stack_bytes"], SP_TOP - st["seed_min_sp"])
    if stop_first and mism:
      break
  out["exercised"] = ex
  return out


def run_golden(cave_bin, syms, ref_cls, stop_first):
  out = {}
  for name in sorted(S.SCENARIOS):
    doc = json.load(open(os.path.join(GOLD, f"ticks_{name}.json")))
    fill = bytes.fromhex(doc["init_fill"]) if doc["init_fill"] else None
    p = Pair(cave_bin, syms, S.cal_blob(doc["cal_overrides"]), fill, ref_cls)
    bad_spec = bad_gold = 0
    first = None
    raised = None
    for i, (inp, exp) in enumerate(zip(S.dec_inputs(doc["inputs"]), doc["expect"])):
      try:
        o, got_tx, errs = p.tick(inp)
      except Exception as e:                 # noqa: BLE001 (a negative-control class may raise; counted, reported)
        raised = f"tick {i}: {type(e).__name__}: {str(e)[:100]}"
        bad_spec += 1
        first = first or (i, [raised], None)
        break
      rec = {"called": False} if got_tx is None else p.emu_record(got_tx)
      g_bad = rec != exp
      bad_spec += bool(errs)
      bad_gold += g_bad
      if (errs or g_bad) and first is None:
        first = (i, errs[:3], None if not g_bad else (rec, exp))
        if stop_first:
          break
    out[name] = {"ticks": p.stats["ticks"], "called": p.stats["called"], "spec_mismatch_ticks": bad_spec,
                 "golden_mismatch_ticks": bad_gold, "first": str(first) if first else None,
                 "max_cycles": p.stats["max_cycles"], "max_steps": p.stats["max_steps"],
                 "stack_bytes": SP_TOP - p.stats["min_sp"], "ref_raised": raised}
  return out


def run_seed_golden(cave_bin, syms, ref_cls, stop_first, seed_cls=None):
  """Revision 2.5: the 14 seed_*.json goldens (tests/seed_scenarios.py), replayed open loop as lkas_model.replay does:
  per tick the seed routine (spec and emulator side by side), the recorded stock post words, then the main cave. The
  record built from the EMULATOR (wrote = the value the seed entry stored at 0xFFF85C6E, seed_writes, and the main
  cave's record) must equal the golden; "seed" (the spec's decide() outcome; the firmware has no reason code) is taken
  from the spec and checked against the golden separately."""
  out = {}
  names = sorted(f[5:-5] for f in os.listdir(GOLD) if f.startswith("seed_") and f.endswith(".json"))
  for name in names:
    doc = json.load(open(os.path.join(GOLD, f"seed_{name}.json")))
    p = Pair(cave_bin, syms, S.cal_blob(doc["cal"]), None, ref_cls, seed_cls)
    bad_spec = bad_gold = 0
    first = None
    seeds = []
    for i, (inp, exp) in enumerate(zip(L.dec(doc["inputs"]), doc["expect"])):
      try:
        o, got_tx, errs = p.tick(inp)
      except Exception as e:                 # noqa: BLE001
        bad_spec += 1
        first = first or (i, [f"{type(e).__name__}: {str(e)[:100]}"], None)
        break
      sr = p.seed_rec
      rec = {"seed": sr["why"] if sr else "absent", "wrote": p.seed_emu_wrote}
      if sr is not None and sr["writes"] != [] and p.seed_emu_wrote is not None:
        rec["seed_writes"] = [f"0x{C.DEB_CTR:08X}"]
      if p.seed_emu_wrote is not None:
        seeds.append(i)
      if got_tx is not None:
        rec.update(p.emu_record(got_tx))
      g_bad = rec != exp
      bad_spec += bool(errs)
      bad_gold += g_bad
      if (errs or g_bad) and first is None:
        first = (i, errs[:3], None if not g_bad else (rec, exp))
        if stop_first:
          break
    out[name] = {"ticks": p.stats["ticks"], "called": p.stats["called"], "seed_calls": p.stats["seed_calls"],
                 "seed_writes_at": seeds, "spec_mismatch_ticks": bad_spec, "golden_mismatch_ticks": bad_gold,
                 "first": str(first) if first else None, "max_cycles": p.stats["max_cycles"],
                 "seed_max_cycles": p.stats["seed_max_cycles"], "stack_bytes": SP_TOP - p.stats["min_sp"],
                 "seed_stack_bytes": SP_TOP - p.stats["seed_min_sp"]}
  return out


def run_random(cave_bin, syms, ref_cls, n_seq, n_ticks, stop_first):
  out = {}
  for cal in sorted(CALS):
    tot = {"ticks": 0, "called": 0, "spec_mismatch_ticks": 0, "first": None, "max_cycles": 0, "stack_bytes": 0}
    for k in range(n_seq):
      seed = 0x5EED + 1000 * len(cal) + k
      r = random.Random(seed)
      seq = TP._gap_sequence(r, n_ticks) if k % 2 else H.random_sequence(r, n_ticks)
      # ours, not the spec's generator: refuse transmits at random (2 % of ticks, either or both handles), from a
      # separate stream so the spec's sequence itself is unchanged
      rr = random.Random(seed ^ 0xBEEF)
      for inp in seq:
        if rr.random() < REFUSE_P:
          inp["tx_refuse"] = rr.choice([[C.TX_HANDLE_FAST], [C.TX_HANDLE_SLOW], [C.TX_HANDLE_FAST, C.TX_HANDLE_SLOW]])
          # revision 2.5.4: the 0x6B2 pending halfword as can_transmit leaves it: our own previous frame still in the
          # mailbox (hand-back), freed (-1), or a value no accept stores
          inp["tx_pend_fast"] = rr.choice([C.TX_HANDLE_FAST, C.TX_HANDLE_FAST, 0xFFFF, 0x7E7E])
      p = Pair(cave_bin, syms, CALS[cal], None, ref_cls)
      for i, inp in enumerate(seq):
        _, _, errs = p.tick(inp)
        if errs:
          tot["spec_mismatch_ticks"] += 1
          if tot["first"] is None:
            tot["first"] = f"seed {seed:#x} tick {i}: {errs[:3]}"
          if stop_first:
            break
      tot["ticks"] += p.stats["ticks"]
      tot["called"] += p.stats["called"]
      tot["max_cycles"] = max(tot["max_cycles"], p.stats["max_cycles"])
      tot["stack_bytes"] = max(tot["stack_bytes"], SP_TOP - p.stats["min_sp"])
      if stop_first and tot["spec_mismatch_ticks"]:
        break
    out[cal] = tot
  return out


def run_random26(cave_bin, syms, ref_cls, n_seq, n_ticks, stop_first):
  """Revision 2.6.0 (from control/r8_trial): r8_props.r8_sequence (steering-heavy: saturation both ways with both error signs,
  authority ramps, law dips and latches, i_max above the stock limit, large errors, resets mid-motion, corrupted stock
  limit words) on the six R8 property calibrations (filter set and clear, fast integrators, r5, FB0) and, when the spec
  has it, the target calibration cal_target_r8f ("r8f"), and for 2.6.1 r8g, r8k, r8kx and the kv corner calibrations
  of tests/kv_props.py (kvmax, kvknots, kvround, kvsat0), with random
  transmit refusals as run_random. Counts the new-line coverage per calibration (r8_cover.Cover on the spec side)."""
  import r8_props as RP
  import r8_cover as RC
  out = {}
  cals = dict(RP.R8_CALS)
  import cal_sources as CS
  if "cal_target_r8f" in CS.SOURCES:   # revision 2.6.0: the target calibration R8f too (the six others as the trial)
    cals["r8f"] = "cal_target_r8f"
  if "cal_target_r8k" in CS.SOURCES:   # revision 2.6.1: r8g (kv 0), the kv proposals, and kv at its bounds / corners
    import kv_props as KP
    cals["r8g"] = "cal_target_r8g"
    cals.update({k: v for k, v in KP.KV_CALS.items() if k != "kvnocap"})
  if "cal_target_r8n" in CS.SOURCES:   # revision 2.6.3: the two proposals, and calibrations where the clamp binds
    cals["r8m"] = "cal_target_r8m"
    cals["r8n"] = "cal_target_r8n"
    cals["ffseg"] = S.FF_CLAMP_SEG_CAL
    cals["ffclear"] = S.FF_CLAMP_CLEAR_CAL
  if "cal_target_r8p" in CS.SOURCES:   # revision 2.6.4: the highway tuning package
    cals["r8p"] = "cal_target_r8p"
  if os.environ.get("TICKS26_ONLY"):   # a comma list of the names above (a supplement run on new calibrations)
    cals = {k: v for k, v in cals.items() if k in os.environ["TICKS26_ONLY"].split(",")}
  for cal in sorted(cals):
    blob = S.cal_blob(cals[cal])
    tot = {"ticks": 0, "called": 0, "spec_mismatch_ticks": 0, "first": None, "max_cycles": 0, "stack_bytes": 0,
           "exercised": {}}
    for k in range(n_seq):
      seed = 0x2626 + 1009 * k + 131 * sum(map(ord, cal))
      seq = RP.r8_sequence(random.Random(seed), n_ticks)
      rr = random.Random(seed ^ 0xBEEF)
      for inp in seq:
        if rr.random() < REFUSE_P:
          inp["tx_refuse"] = rr.choice([[C.TX_HANDLE_FAST], [C.TX_HANDLE_SLOW], [C.TX_HANDLE_FAST, C.TX_HANDLE_SLOW]])
          inp["tx_pend_fast"] = rr.choice([C.TX_HANDLE_FAST, C.TX_HANDLE_FAST, 0xFFFF, 0x7E7E])
      cls = type("Cov" + ref_cls.__name__, (RC.Cover, ref_cls), {}) if ref_cls is A.AngleRef else ref_cls
      p = Pair(cave_bin, syms, blob, None, cls)
      for i, inp in enumerate(seq):
        _, _, errs = p.tick(inp)
        if errs:
          tot["spec_mismatch_ticks"] += 1
          if tot["first"] is None:
            tot["first"] = f"seed {seed:#x} tick {i}: {errs[:3]}"
          if stop_first:
            break
      for kk, vv in getattr(p.ref, "n", {}).items():
        tot["exercised"][kk] = tot["exercised"].get(kk, 0) + vv
      tot["ticks"] += p.stats["ticks"]
      tot["called"] += p.stats["called"]
      tot["max_cycles"] = max(tot["max_cycles"], p.stats["max_cycles"])
      tot["stack_bytes"] = max(tot["stack_bytes"], SP_TOP - p.stats["min_sp"])
      if stop_first and tot["spec_mismatch_ticks"]:
        break
    out[cal] = tot
  return out


CALS22 = dict(CALS, taper=C.serialise_cal(C.cal_values(S.TAPER_CAL)))
FAMILIES22 = {"steer": 0, "lock_pos": 1, "lock_neg": -1}


def run_random22(cave_bin, syms, ref_cls, n_seq, n_ticks, stop_first):
  """Revision 2.2 sequences (gen22.py): speed-flag ticks, bursts, near-lock both signs, restarts with refusals."""
  out = {}
  for cal in sorted(CALS22):
    for fam, side in FAMILIES22.items():
      cls = gen22.wrap_burst_counter(ref_cls)
      st = gen22.Stats()
      tot = {"ticks": 0, "called": 0, "spec_mismatch_ticks": 0, "first": None, "max_cycles": 0, "stack_bytes": 0}
      for k in range(n_seq):
        seed = 0x2202 + 7919 * k + 131 * sum(map(ord, cal)) + 17 * (side + 2)
        seq = gen22.steer_sequence(random.Random(seed), n_ticks, near_lock=side)
        p = Pair(cave_bin, syms, CALS22[cal], None, cls)
        for i, inp in enumerate(seq):
          o, _, errs = p.tick(inp)
          st.after(p.ref, inp, o)
          if errs:
            tot["spec_mismatch_ticks"] += 1
            if tot["first"] is None:
              tot["first"] = f"seed {seed:#x} tick {i}: {errs[:3]}"
            if stop_first:
              break
        tot["ticks"] += p.stats["ticks"]
        tot["called"] += p.stats["called"]
        tot["max_cycles"] = max(tot["max_cycles"], p.stats["max_cycles"])
        tot["stack_bytes"] = max(tot["stack_bytes"], SP_TOP - p.stats["min_sp"])
        if stop_first and tot["spec_mismatch_ticks"]:
          break
      tot["exercised"] = dict(st.c, burst_accepts_beyond_21=cls.beyond21, reasons=dict(sorted(st.reasons.items())))
      out[f"{cal}/{fam}"] = tot
      if stop_first and tot["spec_mismatch_ticks"]:
        return out
  return out


def run_random23(cave_bin, syms, ref_cls, n_per_kind, n_seq, n_ticks, stop_first):
  """Revision 2.3: random A / F tables and flags (gen23.random_cal23, every kind) on saturating sequences that move the
  speed through the knots and start releases at the cap (gen23.sat_sequence). The spec's P1a / P1b / P2 checks run on
  the reference alongside (counted)."""
  out = {}
  for kind in gen23.KINDS:
    for j in range(n_per_kind):
      crng = random.Random(0x2303 + 1009 * j + 31 * gen23.KINDS.index(kind))
      blob, desc = gen23.random_cal23(crng, kind)
      cls = gen23.wrap_ff_raw(ref_cls)
      st = gen23.Stats23()
      tot = {"ticks": 0, "called": 0, "spec_mismatch_ticks": 0, "first": None, "max_cycles": 0, "stack_bytes": 0,
             "cal": desc, "cal_id": f"0x{C.cal_id_of(blob):04X}"}
      for k in range(n_seq):
        seed = 0x2323 + 7919 * k + 104729 * j + 13 * gen23.KINDS.index(kind)
        seq = gen23.sat_sequence(random.Random(seed), n_ticks)
        p = Pair(cave_bin, syms, blob, None, cls)
        st.consumed, st.prev = 0, None
        for i, inp in enumerate(seq):
          st.before(p.ref, inp)
          o, _, errs = p.tick(inp)
          st.after(p.ref, inp, o)
          if errs:
            tot["spec_mismatch_ticks"] += 1
            if tot["first"] is None:
              tot["first"] = f"seed {seed:#x} tick {i}: {errs[:3]}"
            if stop_first:
              break
        tot["ticks"] += p.stats["ticks"]
        tot["called"] += p.stats["called"]
        tot["max_cycles"] = max(tot["max_cycles"], p.stats["max_cycles"])
        tot["stack_bytes"] = max(tot["stack_bytes"], SP_TOP - p.stats["min_sp"])
        if stop_first and tot["spec_mismatch_ticks"]:
          break
      tot["exercised"] = dict(st.c)
      out[f"{kind}/{j}"] = tot
      if stop_first and tot["spec_mismatch_ticks"]:
        return out
  return out


def run_random24(cave_bin, syms, ref_cls, n_seq, n_ticks, fams, stop_first):
  """Revision 2.4 (gen24.py): unpredicted and tester-path gaps, forced tick words, overruns and slow calls, state-field
  flips, calibration flash flips, on the spec's property calibrations plus four random validated ones. A spec
  exception (WidthError or any other) ends that sequence and is reported, not counted as a mismatch."""
  out = {}
  cals = gen24.cals()
  for fam in fams:
    for cal in sorted(cals):
      cls = gen24.wrap_witness(ref_cls)
      st = gen24.Stats24()
      tot = {"ticks": 0, "called": 0, "spec_mismatch_ticks": 0, "first": None, "max_cycles": 0, "stack_bytes": 0,
             "spec_raised": []}
      split = gen24.SPLIT.get(fam, 1)
      for k in range(n_seq * split):
        seed = 0x2424 + 7919 * k + 131 * sum(map(ord, cal)) + 17 * gen24.FAMILIES.index(fam)
        rng = random.Random(seed)
        seq = gen24.sequence(rng, n_ticks // split, fam, cals[cal])
        p = Pair(cave_bin, syms, cals[cal], None, cls)
        side = gen24.StockSide()
        for i, inp in enumerate(seq):
          side.before(p.ref, inp)
          st.before(p.ref, inp, side)
          try:
            o, _, errs = p.tick(inp)
          except Exception as e:             # noqa: BLE001 (a spec exception is a finding, reported below)
            tot["spec_raised"].append(f"seed {seed:#x} tick {i}: {type(e).__name__}: {str(e)[:120]}")
            break
          side.after(inp, o)
          st.after(p.ref, inp, o)
          if errs:
            tot["spec_mismatch_ticks"] += 1
            if tot["first"] is None:
              tot["first"] = f"seed {seed:#x} tick {i}: {errs[:3]}"
            if stop_first:
              break
        st.finish(p.ref)
        tot["ticks"] += p.stats["ticks"]
        tot["called"] += p.stats["called"]
        tot["max_cycles"] = max(tot["max_cycles"], p.stats["max_cycles"])
        tot["stack_bytes"] = max(tot["stack_bytes"], SP_TOP - p.stats["min_sp"])
        if stop_first and tot["spec_mismatch_ticks"]:
          break
      tot["exercised"] = dict(st.c, reasons=dict(sorted(st.reasons.items())))
      out[f"{fam}/{cal}"] = tot
      if stop_first and tot["spec_mismatch_ticks"]:
        return out
  return out


def main():
  ap = argparse.ArgumentParser()
  ap.add_argument("outdir")
  ap.add_argument("--rand", type=int, default=6, help="sequences per calibration")
  ap.add_argument("--len", type=int, default=400)
  ap.add_argument("--ref", default=None)
  ap.add_argument("--json")
  ap.add_argument("--stop-first", action="store_true")
  ap.add_argument("--golden-only", action="store_true")
  ap.add_argument("--rand22", type=int, default=3, help="revision 2.2 sequences per calibration and family")
  ap.add_argument("--len22", type=int, default=1500)
  ap.add_argument("--rand23", type=int, default=4, help="revision 2.3 random calibrations per kind (gen23.KINDS)")
  ap.add_argument("--seq23", type=int, default=2, help="revision 2.3 sequences per random calibration")
  ap.add_argument("--len23", type=int, default=1500)
  ap.add_argument("--rand24", type=int, default=1, help="revision 2.4 sequences per family and calibration")
  ap.add_argument("--len24", type=int, default=2000)
  ap.add_argument("--fam24", default=",".join(gen24.FAMILIES), help="comma list of gen24 families")
  ap.add_argument("--only24", action="store_true", help="goldens and random24 only (skip random, random22, random23)")
  ap.add_argument("--seed-ref", default=None, help="revision 2.5: seed-side reference (test_seed_controls.MUTANTS name "
                  "or a neg/refs25.py class)")
  ap.add_argument("--rand25", type=int, default=24, help="revision 2.5 random25 closed-loop sequences (gen25.py)")
  ap.add_argument("--len25", type=int, default=6000, help="revision 2.5: max ticks per random25 sequence")
  ap.add_argument("--only25", action="store_true", help="goldens and random25 only")
  ap.add_argument("--rand26", type=int, default=4 if C.BUILD_ID >= 0x0C else 0,
                  help="revision 2.6.0: random26 sequences per R8 calibration (r8_props; default 4 from BUILD 0x0C, else 0)")
  ap.add_argument("--len26", type=int, default=3000)
  ap.add_argument("--only26", action="store_true", help="revision 2.6.0: goldens, seed goldens and random26 only")
  x = ap.parse_args()
  seed_cls, seed_ctx = refs25.seed_ref(x.seed_ref)
  with seed_ctx:
    _main(x, seed_cls)


def _main(x, seed_cls):
  cave_bin = open(os.path.join(x.outdir, "cave.bin"), "rb").read()
  syms = E.syms_of(x.outdir)
  ref_cls = refs25.main_ref(x.ref)
  res = {"build": x.outdir, "ref": x.ref or "AngleRef", "seed_ref": x.seed_ref or "EngageSeed",
         "golden": run_golden(cave_bin, syms, ref_cls, x.stop_first)}
  res["seed_golden"] = run_seed_golden(cave_bin, syms, ref_cls, x.stop_first, seed_cls)
  fams = [f for f in x.fam24.split(",") if f]
  if not x.golden_only and x.rand26:
    res["random26"] = run_random26(cave_bin, syms, ref_cls, x.rand26, x.len26, x.stop_first)
  if not x.golden_only and not x.only26:
    if x.rand25:
      res["random25"] = run_random25(cave_bin, syms, ref_cls, seed_cls, x.rand25, x.len25, x.stop_first)
  if not x.golden_only and not x.only25 and not x.only26:
    if not x.only24:
      res["random"] = run_random(cave_bin, syms, ref_cls, x.rand, x.len, x.stop_first)
      if x.rand22:
        res["random22"] = run_random22(cave_bin, syms, ref_cls, x.rand22, x.len22, x.stop_first)
      if x.rand23:
        res["random23"] = run_random23(cave_bin, syms, ref_cls, x.rand23, x.seq23, x.len23, x.stop_first)
    if x.rand24:
      res["random24"] = run_random24(cave_bin, syms, ref_cls, x.rand24, x.len24, fams, x.stop_first)
  r5 = res.get("random25")
  r5t = r5s = r5raised = 0
  if r5:
    r5t, r5s, r5raised = r5["ticks"], r5["spec_mismatch_ticks"], len(r5["spec_raised"])
    for d in r5["sequences"]:
      print(f"rand25 {d['seed']} {d['cal']:14s} {d['ticks']:5d} ticks {'/'.join(d['kinds']):24s} pullaways {d['pullaways']} "
            f"torque {int(d['torque_frames'])} attacks {d['attacks']} spec seeds {d.get('spec_seeds')} at "
            f"{d.get('emu_seeds_at')} mismatch {d.get('mismatch_ticks')}" + (f" SPEC RAISED {d['spec_raised']}"
                                                                             if "spec_raised" in d else ""))
    print(f"rand25 ticks {r5t} called {r5['called']} seed calls {r5['seed_calls']} mismatch {r5s} max {r5['max_cycles']} "
          f"cyc (seed {r5['seed_max_cycles']}) stack {r5['stack_bytes']} (seed {r5['seed_stack_bytes']})"
          + (f"  first {r5['first'][:200]}" if r5["first"] else "") + (f"  SPEC RAISED {r5['spec_raised'][:3]}"
                                                                         if r5["spec_raised"] else ""))
    print(f"rand25 exercised {r5['exercised']}")
  g = res["golden"]
  gt = sum(v["ticks"] for v in g.values())
  gs = sum(v["spec_mismatch_ticks"] for v in g.values())
  gg = sum(v["golden_mismatch_ticks"] for v in g.values())
  for k, v in g.items():
    print(f"golden {k:20s} ticks {v['ticks']:4d} called {v['called']:4d} spec-mismatch {v['spec_mismatch_ticks']:4d} "
          f"golden-mismatch {v['golden_mismatch_ticks']:4d} max {v['max_cycles']:5d} cyc stack {v['stack_bytes']}"
          + (f"  first {v['first'][:160]}" if v["first"] else ""))
  sg = res.get("seed_golden", {})
  sgt = sum(v["ticks"] for v in sg.values())
  sgs = sum(v["spec_mismatch_ticks"] for v in sg.values())
  sgg = sum(v["golden_mismatch_ticks"] for v in sg.values())
  for k, v in sg.items():
    print(f"seedgold {k:20s} ticks {v['ticks']:4d} called {v['called']:4d} seed calls {v['seed_calls']:4d} seeds at "
          f"{v['seed_writes_at']} spec-mismatch {v['spec_mismatch_ticks']:4d} golden-mismatch {v['golden_mismatch_ticks']:4d} "
          f"max {v['max_cycles']:5d} cyc (seed {v['seed_max_cycles']}) stack {v['stack_bytes']} (seed {v['seed_stack_bytes']})"
          + (f"  first {v['first'][:200]}" if v["first"] else ""))
  rt = rs = 0
  for k, v in res.get("random", {}).items():
    rt += v["ticks"]
    rs += v["spec_mismatch_ticks"]
    print(f"random {k:12s} ticks {v['ticks']:5d} called {v['called']:5d} mismatch {v['spec_mismatch_ticks']:4d} "
          f"max {v['max_cycles']:5d} cyc stack {v['stack_bytes']}" + (f"  first {v['first'][:160]}" if v["first"] else ""))
  r2t = r2s = 0
  for k, v in res.get("random22", {}).items():
    r2t += v["ticks"]
    r2s += v["spec_mismatch_ticks"]
    print(f"rand22 {k:20s} ticks {v['ticks']:5d} called {v['called']:5d} mismatch {v['spec_mismatch_ticks']:4d} "
          f"max {v['max_cycles']:5d} cyc stack {v['stack_bytes']} {v['exercised']}"
          + (f"  first {v['first'][:160]}" if v["first"] else ""))
  r3t = r3s = 0
  for k, v in res.get("random23", {}).items():
    r3t += v["ticks"]
    r3s += v["spec_mismatch_ticks"]
    cd = v["cal"]
    print(f"rand23 {k:14s} {cd['base']:15s} A {cd['auth_d']} F {cd['ffcap_d']} flags {cd['flags']} ticks {v['ticks']:5d} "
          f"called {v['called']:5d} mismatch {v['spec_mismatch_ticks']:4d} max {v['max_cycles']:5d} cyc stack "
          f"{v['stack_bytes']} {v['exercised']}" + (f"  first {v['first'][:160]}" if v["first"] else ""))
  r4t = r4s = r4raised = 0
  agg = {}
  for k, v in res.get("random24", {}).items():
    r4t += v["ticks"]
    r4s += v["spec_mismatch_ticks"]
    r4raised += len(v["spec_raised"])
    for kk, vv in v["exercised"].items():
      if kk != "reasons":
        agg[kk] = agg.get(kk, 0) + vv
    print(f"rand24 {k:16s} ticks {v['ticks']:5d} called {v['called']:5d} mismatch {v['spec_mismatch_ticks']:4d} "
          f"max {v['max_cycles']:5d} cyc stack {v['stack_bytes']} {v['exercised']}"
          + (f"  first {v['first'][:160]}" if v["first"] else "")
          + (f"  SPEC RAISED {v['spec_raised'][:2]}" if v["spec_raised"] else ""))
  r6t = r6s = 0
  for k, v in res.get("random26", {}).items():
    r6t += v["ticks"]
    r6s += v["spec_mismatch_ticks"]
    print(f"rand26 {k:10s} ticks {v['ticks']:5d} called {v['called']:5d} mismatch {v['spec_mismatch_ticks']:4d} "
          f"max {v['max_cycles']:5d} cyc stack {v['stack_bytes']} {v['exercised']}"
          + (f"  first {v['first'][:160]}" if v["first"] else ""))
  if "random26" in res:
    print(f"rand26 total ticks {r6t} mismatch {r6s}")
  if agg:
    print(f"rand24 exercised (sum) {agg}")
    res["random24_exercised"] = agg
  # corpus composition, so every count above explains itself
  comp = {"golden": f"{len(g)} scenarios (spec tests/scenarios.SCENARIOS, golden files in {GOLD}) = {gt} ticks",
          "seed_golden": f"{len(sg)} seed scenarios (tests/seed_scenarios.SEED_SCENARIOS, seed_*.json) = {sgt} ticks"}
  if "random" in res:
    comp["random"] = (f"{len(CALS)} cals {sorted(CALS)} x {x.rand} sequences x {x.len} ticks = "
                      f"{len(CALS) * x.rand * x.len} ticks")
  if "random22" in res:
    comp["random22"] = (f"{len(CALS22)} cals {sorted(CALS22)} x {len(FAMILIES22)} families {list(FAMILIES22)} x "
                        f"{x.rand22} sequences x {x.len22} ticks = {len(CALS22) * len(FAMILIES22) * x.rand22 * x.len22} ticks")
  if "random23" in res:
    comp["random23"] = (f"{len(gen23.KINDS)} kinds {gen23.KINDS} x {x.rand23} cals x {x.seq23} sequences x {x.len23} "
                        f"ticks = {len(gen23.KINDS) * x.rand23 * x.seq23 * x.len23} ticks")
  if "random25" in res:
    comp["random25"] = (f"{x.rand25} closed-loop sequences (gen25.py; calibrations {sorted(gen25.CALS)} + random seed_n; "
                        f"1-4 stops / creeps / slow pull-aways; attacks {list(gen25.ATTACKS)}), at most {x.len25} ticks "
                        f"each = {res['random25']['ticks']} ticks")
  if "random24" in res:
    n_cals = len(gen24.cals())
    comp["random24"] = (f"{len(fams)} families {fams} x {n_cals} cals {sorted(gen24.cals())} x {x.rand24} sequences x "
                        f"{x.len24} main ticks = {len(fams) * n_cals * x.rand24 * x.len24} main ticks (called and skipped)")
  for k, v in comp.items():
    print(f"corpus {k}: {v}")
  res["composition"] = comp
  n_cave = len(cave_bin)
  cov = set()
  for p in PAIRS:
    cov |= {2 * i for i in range(0x4BB00 // 2, (0x4BB00 + n_cave) // 2) if p.emu.cov[i]}
  open(os.path.join(x.outdir, "ticks_executed_pcs.txt"), "w").write("\n".join(f"{a:#07x}" for a in sorted(cov)) + "\n")
  res["covered_pcs"] = len(cov)
  print(f"{len(cov)} distinct cave PCs executed")
  res["total"] = {"golden_ticks": gt, "golden_spec_mismatch": gs, "golden_file_mismatch": gg, "seed_golden_ticks": sgt,
                  "seed_golden_spec_mismatch": sgs, "seed_golden_file_mismatch": sgg, "random_ticks": rt,
                  "random_mismatch": rs, "random22_ticks": r2t, "random22_mismatch": r2s, "random23_ticks": r3t,
                  "random23_mismatch": r3s, "random24_ticks": r4t, "random24_mismatch": r4s,
                  "random24_spec_raised": r4raised, "random25_ticks": r5t, "random25_mismatch": r5s,
                  "random25_spec_raised": r5raised}
  if "random26" in res:   # revision 2.6.0 only (a 2.5.x run keeps its record and summary line)
    res["total"].update(random26_ticks=r6t, random26_mismatch=r6s)
  print(f"TOTAL golden {gt} ticks: {gs} spec-mismatch, {gg} golden-mismatch; seed golden {sgt} ticks: {sgs} "
        f"spec-mismatch, {sgg} golden-mismatch; random {rt} ticks: {rs} mismatch; "
        f"random22 {r2t} ticks: {r2s} mismatch; random23 {r3t} ticks: {r3s} mismatch; random24 {r4t} ticks: {r4s} "
        f"mismatch, {r4raised} spec exceptions; random25 {r5t} ticks: {r5s} mismatch, {r5raised} spec exceptions"
        + (f"; random26 {r6t} ticks: {r6s} mismatch" if "random26" in res else ""))
  if x.json:
    res["spec_id"] = E.SPEC_ID
    json.dump(res, open(x.json, "w"), indent=1)
  sys.exit(1 if (gs or gg or sgs or sgg or rs or r2s or r3s or r4s or r5s or r6s) else 0)


if __name__ == "__main__":
  main()
