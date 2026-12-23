"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

WP6 proof 1 (function level): every arithmetic helper and every stage function of the compiled cave, executed on the
emulator's SH-2A core, against the spec (angle_ref_mazda.py) on the same inputs.

usage: python3 unit.py OUTDIR [--cap N] [--seed S]
  OUTDIR = a build directory (cave.bin, cave.nm), e.g. out/cave

1. Helpers (rtz, mul_shr0/8/14/16, sat, ssat, iabs, imin, imax, recip24, rate_limit, tx_checksum): boundary values
   (INT32_MIN and its neighbours, 0, +-1, powers of two +-1, INT32_MAX) crossed with each other, plus dense random
   vectors; recip24 exhaustively over g = 1..32767.
2. Stage functions: every call of every spec method made while the reference runs the 15 golden scenarios and
   seeded random sequences (helpers.random_sequence, the gap generator) is a candidate vector; a reservoir keeps up
   to --cap per function. For each kept call, the spec Mem before the call is loaded into emulator RAM, the stock
   inputs are snapshotted into struct tick_in by the cave's own snapshot(), the per-tick values the spec keeps in
   Python attributes (_dlim, _stock_binds, _lim, v_raw) are set in tick_in, the C function is called, and the result
   and every byte of the spec's Mem after the call (state block and stock RAM) are compared. Every RAM store the C
   makes is checked against the allowed set (state block, slot, fade pair, tick_in, out area, stack).
3. cal_ok() against calibration blocks with each check broken in turn.
Zero mismatches required. Exit 1 on any.
"""
import argparse
import collections
import json
import os
import random
import struct
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import cavemu as E  # noqa: E402
from cavemu import A, C  # noqa: E402
import helpers as H  # noqa: E402  (spec/tests)
import scenarios as S  # noqa: E402
import test_properties as TP  # noqa: E402

STOCK = open(os.environ.get("EPS_STOCK_IMAGE") or sys.exit("set EPS_STOCK_IMAGE to your own stock image backup"),
             "rb").read()
INT_MIN, INT_MAX = -(1 << 31), (1 << 31) - 1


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


# ------------------------------------------------------------------------------------------------------- helpers ---
def edge32():
  e = {0, 1, -1, 2, -2, 3, -3, INT_MIN, INT_MIN + 1, INT_MIN + 2, INT_MAX, INT_MAX - 1, 0x7FFF, -0x7FFF, -0x8000, 0x8000,
       0xFFFF, -0xFFFF, 0x10000, -0x10000, 1 << 24, (1 << 24) - 1, -(1 << 24), 16383, 16384, -16383, -16384, 255, 256, -255, -256}
  for k in range(31):
    e |= {(1 << k) - 1, 1 << k, (1 << k) + 1, -(1 << k), -(1 << k) - 1, -(1 << k) + 1}
  return sorted(x for x in e if INT_MIN <= x <= INT_MAX)


def rnd32(rng):
  k = rng.random()
  if k < 0.3:
    return rng.choice(edge32())
  if k < 0.7:
    return E.s32(rng.getrandbits(32)) >> rng.randrange(32)
  return E.s32(rng.getrandbits(32))


def run_helpers(emu, rng, n):
  res = collections.OrderedDict()
  ed = edge32()

  def chk(name, cargs, want, stack=()):
    if "_" + name not in emu.syms:
      # 2.8 round 3 (A2, rate_limit inlined): no out-of-line copy to call; the inlined code is covered tick by tick
      # (ticks.py golden and random) instead
      res.setdefault(name + " (inlined, no symbol: covered by ticks.py)", [0, 0, []])
      return
    got = emu.call(name, *cargs, stack_args=stack)
    ok = got == E.s32(want)
    r = res.setdefault(name, [0, 0, []])
    r[0] += 1
    if not ok:
      r[1] += 1
      if len(r[2]) < 5:
        r[2].append((cargs, got, want))

  # rtz: every n 0..31 on the edge set, plus random
  for x in ed:
    for nn in range(32):
      chk("rtz", (x, nn), A.rtz(x, nn))
  for _ in range(n):
    x, nn = rnd32(rng), rng.choice([2, 8, 12, 14, 16, rng.randrange(32)])
    chk("rtz", (x, nn), A.rtz(x, nn))
  # mul_shr: edges crossed with edges (a sample), plus random
  for fn, sh in (("mul_shr0", 0), ("mul_shr8", 8), ("mul_shr14", 14), ("mul_shr16", 16)):
    for a in ed:
      for b in ed[::3]:
        chk(fn, (a, b), A.mul_shr(a, b, sh))
    for _ in range(n):
      a, b = rnd32(rng), rnd32(rng)
      chk(fn, (a, b), A.mul_shr(a, b, sh))
  for _ in range(n):
    x, lo, hi = rnd32(rng), rnd32(rng), rnd32(rng)
    if rng.random() < 0.8:
      lo, hi = min(lo, hi), max(lo, hi)
    chk("sat", (x, lo, hi), A.sat(x, lo, hi))
    m = rng.choice([abs(rnd32(rng)) if rnd32(rng) != INT_MIN else 5, 0, 1, 2047, 32767, INT_MAX, rng.randrange(1 << 20)])
    m = min(m, INT_MAX)
    chk("ssat", (x, m), A.ssat(x, m))
    chk("iabs", (x, m), A.iabs(x, m))
    a, b = rnd32(rng), rnd32(rng)
    chk("imin", (a, b), min(a, b))
    chk("imax", (a, b), max(a, b))
  for x in ed:
    for m in (0, 1, 2047, 32767, INT_MAX):
      chk("ssat", (x, m), A.ssat(x, m))
      chk("iabs", (x, m), A.iabs(x, m))
  for g in range(1, 32768):
    chk("recip24", (g,), A.recip24(g))
  # revision 2.5.2 udiv24(n, d) = floor(n / d), 0 <= n < 2^24, 1 <= d <= 2^24 (init only): edges and random
  ued = sorted({0, 1, 2, (1 << 24) - 1, (1 << 24) - 2, 1 << 23, (1 << 23) - 1, (1 << 23) + 1, 65535, 65536, 65537})
  for nn in ued:
    for d in sorted({1, 2, 3, 7, 255, 256, 65535, 65536, 65537, (1 << 23), (1 << 24) - 1, 1 << 24} | {max(1, nn)}):
      chk("udiv24", (nn, d), nn // d)
  for _ in range(n):
    nn = rng.choice([rng.randrange(1 << 24), rng.randrange(1 << rng.randrange(1, 25))])
    d = rng.choice([rng.randint(1, 1 << 24), rng.randint(1, 1 << rng.randrange(1, 25)), max(1, nn), nn + 1])
    chk("udiv24", (nn, d), nn // d)
  for _ in range(n):
    prev = rng.randint(-32768, 32767)
    rl = rng.choice([1, 2, 3, rng.randint(1, 3000), rng.randint(1, 1 << 20)])
    req = rng.choice([rng.randint(-32767, 32767), prev, prev + rl, prev - rl, prev + rl + 1, prev - rl - 1, 32767, -32767])
    req = max(-32767, min(32767, req))
    chk("rate_limit", (req, prev, rl), A.rate_limit(req, prev, rl))
  for _ in range(n):
    b = bytes(rng.randrange(256) for _ in range(7))
    addr = rng.choice([C.ADDR_FB_FAST, C.ADDR_FB_SLOW, rng.randrange(0x800)])
    emu.wr_bytes(E.OUT, b)
    chk("tx_checksum", (addr, E.OUT), A.tx_checksum(addr, b))
  return res


# ----------------------------------------------------------------------------------------------- stage functions ---
STAGES = ["stage_magic", "frame_is_good", "target_a", "latch_fault", "stage_intake", "jump_allow", "accept", "stage_feedback", "mm_tol",
          "g_ok", "stage_gate", "reset_loop", "gate_to_zero", "release", "write_slot", "interp", "interp_floor", "auth_cap", "ff_cap", "steer", "stage_clamp",
          "set_flag", "d_limit", "stage_shaper", "taper", "taper_freezes", "stage_loop", "stage_ff", "stage_authority", "stage_blend",
          "stage_law", "stage_output", "stage_telemetry", "next_ctr", "armed_bit", "frame_fast", "frame_slow",
          "path_next_tick", "stock_inhibit", "disarm", "gap_reset", "tx_restart", "fw_tick",
          # revision 2.4
          "stage_scrub", "stage_ticks", "state_ok", "state_fault", "stale_due", "fade_entry",
          # revision 2.5
          "write_permit", "segment", "_scrub_sum",
          # revision 2.6.4 (the spec's slew_trip is inlined in write_slot; mon_follow_stock is the SET_MON in fw_tick_body)
          "slew_ok"]
if getattr(C, "REV27_LAW", False):   # 2.8 round 3: the engage blend is gone (cave and spec), no stage_blend to test
  STAGES.remove("stage_blend")
PRIV = ("_dlim", "_stock_binds", "_lim", "_auth_binds", "_dt", "_fault_seen", "_c")   # 2.9: _c, the clamped target
C_NAME = {"_scrub_sum": "scrub_sum"}        # spec method -> C function where the names differ
WOP_ARG = "wop_h0" in C.STATE_FIELDS        # revision 2.6.2: reset_loop / gate_to_zero / state_fault take the motor word


class Recorder:
  def __init__(self, cap, rng):
    self.cap, self.rng = cap, rng
    self.seen = collections.Counter()
    self.keep = collections.defaultdict(list)

  def want(self, name):
    self.seen[name] += 1
    k = self.seen[name]
    if len(self.keep[name]) < self.cap:
      return -1
    j = self.rng.randrange(k)
    return j if j < self.cap else None


def make_rec_class(rec):
  class Rec(A.AngleRef):
    pass

  def wrap(name):
    orig = getattr(A.AngleRef, name)

    def f(self, *args, **kw):
      key = name
      if name == "stage_telemetry" and (args[0] if args else kw.get("force", False)):
        key = "stage_telemetry_forced"     # closing-frame calls get their own reservoir (they are ~4 % of calls)
      slot = rec.want(key)
      if slot is None:
        return orig(self, *args, **kw)
      pre = dict(self.mem.b)
      priv = {k: getattr(self, k) for k in PRIV if hasattr(self, k)}
      # revision 2.4: the stock words as the spec reads them in this call (its entry snapshot inside fw_tick; FADE_GAIN
      # is written by stage_authority after the snapshot, so stock RAM is not the snapshot any more after it)
      snap = dict(self._snap) if self._snap is not None else None
      blob = bytes(self.cal.blob)              # revision 2.4: flash can be flipped between ticks (cal_poke)
      res = orig(self, *args, **kw)
      if name == "stage_telemetry":          # revision 2.1: force (closing frame), keyword in the spec
        args = (bool(args[0] if args else kw.get("force", False)),)
      priv["_snap"] = snap
      item = (blob, args, pre, priv, res, dict(self.mem.b),
              {k: getattr(self, k) for k in PRIV if hasattr(self, k)}, self._vraw)
      if slot < 0:
        rec.keep[key].append(item)
      else:
        rec.keep[key][slot] = item
      return res
    setattr(Rec, name, f)
  for nm in STAGES:
    wrap(nm)

  # v_raw is a local of fw_tick in the spec; the C keeps it in tick_in. Record it per tick.
  orig_fw = Rec.fw_tick

  def fw(self):
    self._vraw = A.sat(self.rd(C.SPEED, "s16"), 0, C.SPEED_MAX_RAW)
    return orig_fw(self)
  Rec.fw_tick = fw
  Rec._vraw = 0
  return Rec


CORPUS_RAISED = []


def corpus(rec, rng, n_rand):
  import gen24
  Rec = make_rec_class(rec)
  for name, (fn, fill, cal) in S.SCENARIOS.items():
    ref = S.make_ref(Rec, cal_overrides=cal, fill=fill)
    for inp in fn():
      ref.tick(dict(inp))
  # revision 2.4: the gen24 families (gaps, forced tick words, overruns, flips, calibration flips, stock exits) on
  # the property calibrations, so the new stages are recorded on the states that reach them
  g24 = gen24.cals()
  for fam in gen24.FAMILIES:
    for cal in sorted(g24):
      r = random.Random(0x24C0DE + 101 * gen24.FAMILIES.index(fam) + len(cal) + sum(map(ord, cal)))
      ref = Rec(cal_blob=g24[cal])
      side = gen24.StockSide()
      for inp in gen24.sequence(r, 600, fam, g24[cal]):
        side.before(ref, inp)
        try:
          o = ref.tick(dict(inp))
        except (A.WidthError, A.SpecError) as e:
          CORPUS_RAISED.append((fam, cal, type(e).__name__))   # spec undefined from here (reported); sequence ends
          break
        side.after(inp, o)
  cals = dict(TP.CALS)                       # revision 2.1: includes pd and first_drive
  for cal in sorted(cals):
    for k in range(n_rand):
      r = random.Random(0xC0DE + 97 * k + len(cal))
      ref = Rec(cal_blob=cals[cal])
      seq = TP._gap_sequence(r, 400) if k % 2 else H.random_sequence(r, 400)
      for inp in seq:
        try:
          ref.tick(dict(inp))
        except A.WidthError:
          raise


ALLOWED = [(C.STATE_BASE, C.STATE_SIZE), (C.SLOT, 2), (C.FADE_GAIN, 2), (C.FADE_INTEG, 4), (E.CTX, E.TICK_IN_SIZE), (E.OUT, 64),
           (E.STACK_ARG, 64), (E.SP0 - 0x400, 0x400)]


def allowed(addr, n):
  return any(lo <= addr and addr + n <= lo + ln for lo, ln in ALLOWED)


def opt_theta(t):
  return (0, 0) if t is None else (1, t)


def replay_record(emu, name, item):
  name = "stage_telemetry" if name == "stage_telemetry_forced" else name
  blob, args, pre, priv, res, post, priv_post, vraw = item
  mem = A.Mem()
  mem.b = dict(pre)
  emu.load_mem(mem)
  emu.flash[C.CAL_ADDR:C.CAL_ADDR + len(blob)] = list(blob)
  emu.call("snapshot", E.CTX)
  if priv.get("_snap") is not None:
    for f, (o, kind, addr) in E.TICK_IN.items():
      if addr is not None:
        emu.ctx_set(**{f: priv["_snap"][(addr, kind)]})
  emu.ctx_set(v_raw=vraw)
  if "_dt" in priv:
    emu.ctx_set(dt=priv["_dt"])
  if "_dlim" in priv:
    emu.ctx_set(dlim=priv["_dlim"], stock_binds=1 if priv["_stock_binds"] else 0)
  if "_auth_binds" in priv:
    emu.ctx_set(auth_binds=1 if priv["_auth_binds"] else 0)
  if "_lim" in priv:
    emu.ctx_set(lim=priv["_lim"])
  want_post = dict(post)
  cmp_ret = None
  cargs, stack = (), ()
  # revision 2.6.2: reset_loop, gate_to_zero and state_fault take the call's MOTOR_W read (the spec's wop_reset reads
  # it from the snapshot inside fw_tick, from Mem outside it)
  wop_m = (priv["_snap"][(C.MOTOR_W, "s16")] if priv.get("_snap") is not None
           else int.from_bytes(bytes(pre.get(C.MOTOR_W + i, 0) for i in range(2)), "big", signed=True))
  wop_arg = (wop_m,) if WOP_ARG else ()
  if name in ("stage_magic", "release", "disarm", "gap_reset", "tx_restart", "armed_bit", "state_ok",
              "state_fault", "_scrub_sum"):
    cargs = ()
    if name == "state_fault":
      assert args[0] is None                 # the spec calls state_fault(None) only
      cargs = wop_arg
  elif name in ("stage_ticks", "stale_due"):
    cargs = (E.CTX,)
  elif name in ("fade_entry", "segment"):
    cargs = tuple(args)
  elif name == "stage_scrub":                # revision 2.5: (v_raw, mode_prev)
    cargs = tuple(args) if args else (0, 0)
  elif name == "write_permit":               # revision 2.5: the spec's _fault_seen is the C argument
    cargs = (1 if priv.get("_fault_seen") else 0,)
  elif name == "stage_telemetry":
    cargs = (E.CTX, 1 if args[0] else 0)
  elif name in ("frame_is_good", "mm_tol", "g_ok", "stage_authority", "path_next_tick", "stock_inhibit",
                "fw_tick"):
    cargs = (E.CTX,)
  elif name == "write_slot":                 # revision 2.6.4: (s, g); the gate paths call write_slot(s), g 0
    cargs = (args[0], args[1] if len(args) > 1 else 0)
  elif name in ("target_a", "latch_fault", "accept", "set_flag", "taper", "taper_freezes",
                "jump_allow", "slew_ok"):
    cargs = tuple(args)
  elif name == "stage_intake":
    emu.ctx_set(v_raw=args[0])
    cargs = (E.CTX,)
  elif name == "stage_feedback":
    cargs = (E.CTX, E.OUT)
  elif name == "stage_gate":
    cargs = (E.CTX, 1 if args[0] else 0)
  elif name == "reset_loop":
    cargs = opt_theta(args[0]) + wop_arg
  elif name == "gate_to_zero":
    cargs = opt_theta(args[0]) + (args[1],) + wop_arg
  elif name in ("interp", "interp_floor"):
    if args[0] in C.CAL_OFFSETS:
      cargs = (C.CAL_OFFSETS[args[0]][0], args[1])
    else:   # 2.8: the self-check tables are code constants (cave.c TC_TAB: the table's address less CAL_ADDR)
      cargs = ((emu.syms["_" + args[0].upper()[:-2] + "_T"] - C.CAL_ADDR) & 0xFFFFFFFF, args[1])
  elif name == "auth_cap":
    cargs = (args[0],)
  elif name == "ff_cap":
    cargs = (args[0], E.OUT)
  elif name == "steer":
    emu.ctx_set(v_raw=args[1])
    cargs = (E.CTX, args[0])
  elif name == "stage_clamp":
    emu.ctx_set(v_raw=args[0])
    cargs = (E.CTX,)
  elif name == "d_limit":
    cargs = (E.CTX,)
  elif name == "stage_shaper":
    cargs = (E.CTX, args[0])
  elif name == "stage_loop":                 # revision 2.9: C stage_loop(in, theta_a, c_a, &taper_k); c_a = spec _c
    emu.ctx_set(v_raw=args[1])
    cargs = (E.CTX, args[0], priv.get("_c", 0), E.OUT)
  elif name == "stage_ff":
    cargs = (args[0],)
  elif name == "stage_law":                  # revision 2.9: C stage_law(in) (theta_a no longer used)
    cargs = (E.CTX,)
  elif name == "stage_blend":                # revision 2.7: spec stage_blend(c_a, v_raw), C stage_blend(in, c_a)
    emu.ctx_set(v_raw=args[1])
    cargs = (E.CTX, args[0])
  elif name == "stage_output":
    cargs = (E.CTX, args[0], args[1], args[2])
    stack = (args[3],)
  elif name == "next_ctr":
    cargs = ({"ctr_fast": 1, "ctr_slow": 2}[args[0]],)   # revision 2.2: spec next_ctr(name), C next_ctr(which)
  elif name in ("frame_fast",):
    cargs = (E.CTX, args[0])
    off = C.STATE_BASE + C.STATE_FIELDS["tx_fast"][0]
    for i, x in enumerate(res):
      want_post[off + i] = x
  elif name in ("frame_slow",):
    cargs = (E.CTX, args[0], args[1])
    off = C.STATE_BASE + C.STATE_FIELDS["tx_slow"][0]
    for i, x in enumerate(res):
      want_post[off + i] = x
  else:
    raise KeyError(name)
  got = emu.call(C_NAME.get(name, name), *cargs, stack_args=stack)
  errs = []
  # return value
  if name == "stage_feedback":
    ok = got
    if (res is None) != (ok == 0) or (res is not None and emu.rd(E.OUT, "s32") != res):
      errs.append(f"ret {got}/{emu.rd(E.OUT, 's32')} want {res}")
  elif name == "stage_loop":
    if got != res[0] or emu.rd(E.OUT, "s32") != res[1]:
      errs.append(f"ret {got},{emu.rd(E.OUT, 's32')} want {res}")
  elif name == "ff_cap":
    if (res is None) != (got == 0) or (res is not None and emu.rd(E.OUT, "s32") != res):
      errs.append(f"ret {got}/{emu.rd(E.OUT, 's32')} want {res}")
  elif name == "d_limit":
    if emu.ctx_get("dlim") != res[0] or emu.ctx_get("stock_binds") != (1 if res[1] else 0):
      errs.append(f"ctx {emu.ctx_get('dlim')},{emu.ctx_get('stock_binds')} want {res}")
  elif isinstance(res, bool):
    if got != int(res):
      errs.append(f"ret {got} want {res}")
  elif isinstance(res, int):
    if got != res:
      errs.append(f"ret {got} want {res}")
  if name == "stage_ticks" and emu.ctx_get("dt") != priv_post["_dt"]:
    errs.append(f"ctx.dt {emu.ctx_get('dt')} want {priv_post['_dt']}")
  if name in ("stage_clamp", "steer") and "_lim" in priv_post and emu.ctx_get("lim") != priv_post["_lim"]:
    errs.append(f"ctx.lim {emu.ctx_get('lim')} want {priv_post['_lim']}")
  if name == "steer" and "_dlim" in priv_post and emu.ctx_get("dlim") != priv_post["_dlim"]:
    errs.append("ctx.dlim")
  if name == "steer" and "_auth_binds" in priv_post and emu.ctx_get("auth_binds") != (1 if priv_post["_auth_binds"] else 0):
    errs.append("ctx.auth_binds")
  if name == "steer" and "_stock_binds" in priv_post and emu.ctx_get("stock_binds") != (1 if priv_post["_stock_binds"] else 0):
    errs.append("ctx.stock_binds")
  # memory: every byte the spec has, and every byte the C wrote
  for a in set(pre) | set(want_post):
    if E.RAM0 <= a < E.RAM0 + E.RAMN:
      gv = emu.ram[a - E.RAM0]
      wv = want_post.get(a, 0)
      if gv != wv:
        errs.append(f"mem {a:#x} {gv:#x} want {wv:#x}")
        break
  for pc, addr, n, v in emu.writes():
    if not allowed(addr, n):
      errs.append(f"stray write {addr:#x}/{n} at pc {pc:#x}")
      break
    if C.STATE_BASE <= addr < C.STATE_BASE + C.STATE_SIZE or addr in (C.SLOT, C.FADE_GAIN, C.FADE_INTEG):
      for i in range(n):
        if (addr + i) not in want_post and emu.ram[addr + i - E.RAM0] != 0:
          errs.append(f"write {addr + i:#x} not in spec")
  return errs, emu.cycles


def interp_floor_tables(rng):
  """Cap tables for the interp_floor sweep: the rev3 A and F tables, monotone rising / falling, flat, steep alternating,
  single-unit steps, and random tables (values 0..d_max for ffcap_d, 1..d_max for auth_d)."""
  import cal_sources as CS
  base = dict(CS.overrides("cal_fd_v3")[0])
  d_max = C.cal_values(base)["d_max"]
  out = []
  for nm in ("cal_fd_v3", "cal_target_v3"):
    o = CS.overrides(nm)[0]
    out.append((f"{nm}", list(o["auth_d"]), list(o["ffcap_d"])))
  n = C.N_SPD
  fixed = {
    "rising": [1 + i * (d_max - 1) // (n - 1) for i in range(n)],
    "falling": [d_max - i * (d_max - 1) // (n - 1) for i in range(n)],
    "flat_dmax": [d_max] * n, "flat_1": [1] * n,
    "alt_1_dmax": [1 if i % 2 else d_max for i in range(n)], "alt_dmax_1": [d_max if i % 2 else 1 for i in range(n)],
    "unit_steps_up": [100 + i for i in range(n)], "unit_steps_down": [100 - i for i in range(n)],
    "two_steps": [500, 502, 500, 498, 500, 501],
  }
  for k, a in fixed.items():
    out.append((k, a, [rng.randint(0, x) for x in a]))
  for i in range(40):
    a = [rng.choice([1, d_max, rng.randint(1, d_max), rng.randint(1, 50)]) for _ in range(n)]
    out.append((f"random{i}", a, [rng.choice([0, x, rng.randint(0, x)]) for x in a]))
  return base, out


def run_interp_floor(cave_bin, syms, rng):
  """Revision 2.3: interp_floor (both tables, through interp_floor and through auth_cap / ff_cap) on every speed raw
  0..SPEED_MAX_RAW (every knot, knot +-1 and every point between) for every table of interp_floor_tables, against the
  spec, and against the exact line: exact at a knot, lower knot <= result <= floor(exact), exact - result < 2."""
  import fractions
  base, tabs = interp_floor_tables(rng)
  res = {"tables": len(tabs), "vectors": 0, "spec_mismatch": 0, "property_fail": 0, "knot_vectors": 0,
         "rising_segment_vectors": 0, "falling_segment_vectors": 0, "flat_segment_vectors": 0, "max_below_exact": 0,
         "examples": []}
  for name, auth, ff in tabs:
    for flags in (0, C.FLAG_FF_CAP):
      ov = dict(base, auth_d=auth, ffcap_d=ff, flags=(base.get("flags", 0) & C.FLAG_LOOP_PD) | flags)
      cal = C.cal_values(ov)
      try:
        C.validate_cal(cal)
      except ValueError:
        # revision 2.4 refuses tables steeper than the cap slope rule; interp_floor itself is still swept on them
        # (the interpolation does not depend on the rule), and they are counted
        res["refused_by_validate"] = res.get("refused_by_validate", 0) + 1
      keep, C.validate_cal = C.validate_cal, lambda c: None      # serialise without the slope rule, this sweep only
      try:
        blob = C.serialise_cal(cal)
      finally:
        C.validate_cal = keep
      ref = A.AngleRef(cal_blob=blob)
      emu = E.CaveEmu(make_image(cave_bin, blob), syms, cov=False)
      ax = [ref.cal.s32("spd_axis", i) for i in range(C.N_SPD)]
      for v in range(0, C.SPEED_MAX_RAW + 1):
        for tab, ys in (("auth_d", auth), ("ffcap_d", ff)):
          if flags and tab == "auth_d":
            continue                                  # the auth sweep once per table is enough
          want = ref.interp_floor(tab, v)
          got = emu.call("interp_floor", C.CAL_OFFSETS[tab][0], v)
          res["vectors"] += 1
          bad = got != want
          if tab == "auth_d":
            got2 = emu.call("auth_cap", v)
            res["vectors"] += 1
            bad |= got2 != ref.auth_cap(v)
          else:
            ok = emu.call("ff_cap", v, E.OUT)
            res["vectors"] += 1
            w2 = ref.ff_cap(v)
            bad |= (w2 is None) != (ok == 0) or (w2 is not None and emu.rd(E.OUT, "s32") != w2)
          if bad:
            res["spec_mismatch"] += 1
            if len(res["examples"]) < 5:
              res["examples"].append((name, tab, v, got, want))
          # property against the exact line (rational arithmetic)
          if v >= ax[-1]:
            ex, lo_k, at_knot, kind = fractions.Fraction(ys[-1]), ys[-1], True, "flat"
          else:
            i = max(k for k in range(C.N_SPD - 1) if ax[k] <= v)
            ex = fractions.Fraction(ys[i]) + fractions.Fraction(ys[i + 1] - ys[i]) * fractions.Fraction(v - ax[i], ax[i + 1] - ax[i])
            lo_k, at_knot = min(ys[i], ys[i + 1]), v == ax[i]
            kind = "rising" if ys[i + 1] > ys[i] else "falling" if ys[i + 1] < ys[i] else "flat"
          fl = ex.numerator // ex.denominator
          prop = (got == ex) if at_knot else (lo_k <= got <= fl and ex - got < 2)
          if at_knot:
            res["knot_vectors"] += 1
          else:
            res[f"{kind}_segment_vectors"] += 1
          res["max_below_exact"] = max(res["max_below_exact"], float(ex - got))
          if not prop:
            res["property_fail"] += 1
            if len(res["examples"]) < 5:
              res["examples"].append(("property", name, tab, v, got, float(ex)))
  return res


# ------------------------------------------------------------------------------------------ revision 2.4 sweeps ---
def _direct(emu, name, ref, call, priv=None, vraw=0):
  """Run a spec method on ref outside fw_tick (stock words read from Mem, as the C reads them through snapshot()),
  then the same C function from the same RAM, flash and tick_in; compare as replay_record does."""
  pre = dict(ref.mem.b)
  priv = dict(priv or {}, _snap=None)
  for k, v in priv.items():
    if k != "_snap":
      setattr(ref, k, v)
  res, args = call(ref)
  item = (bytes(ref.cal.blob), args, pre, priv, res, dict(ref.mem.b),
          {k: getattr(ref, k) for k in PRIV if hasattr(ref, k)}, vraw)
  errs, _ = replay_record(emu, name, item)
  return res, errs


def _fresh_ref(blob=None, steering=0):
  ref = A.AngleRef(cal_blob=blob if blob is not None else C.serialise_cal())
  ref.tick(dict(A.default_inputs(), frame=None))       # magic init
  ref.set("steering", steering)
  return ref


def _witnesses(prev_c, prev_t0, c, t0, p_crc, crc, steering, gain, fade, inhibit):
  dt = (t0 - prev_t0) & 0xFFFF
  want_c = C.TICK_C50_PERIOD - 1 if prev_c == 0 else prev_c - 1
  return {"c50": c != want_c, "dt": not C.TICK_CNT <= dt <= C.CALL_DT_MAX,
          "crc": not (crc == p_crc + C.CRC_B_STEP or (crc == C.CRC_B_LO and p_crc >= C.CRC_B_HI - C.CRC_B_STEP)),
          "fade": steering == 1 and gain < C.FADE_FULL_GAIN and fade != 3 and not inhibit}


def run_detector(emu, rng):
  """stage_ticks against the spec on constructed tick words: every gap of 0..5000 skipped ticks (steering with the
  fade zeroed, and idle), the 51200-multiples up to 50 x 51200 at three tick lengths (the blind set), overruns
  10001..40000, both CRC wraps, the fade witness against stock exits, and random words. Counts the vectors on which
  each witness fires alone."""
  out = {"vectors": 0, "mismatch": 0, "detected": 0, "not_detected": 0, "examples": [],
         "only": dict.fromkeys(("c50", "dt", "crc", "fade"), 0), "none": 0, "multi": 0, "first_call": 0}
  crc_of = lambda i: C.CRC_B_LO + C.CRC_B_STEP * (i % C.CRC_B_PERIOD)   # noqa: E731

  def one(prev_c, prev_t0, c, t0, p_crc, crc, steering=0, gain=0x400, fade=2, lk=6, ok=1, fw=0, variant=2):
    ref = _fresh_ref(steering=steering)
    ref.set("tick_ok", ok)
    ref.set("tick_c50", prev_c)
    ref.set("tick_t0", prev_t0)
    ref.set("crc_b", p_crc)
    m = ref.mem
    m.wr(C.TICK_C50, "u16", c)
    m.wr(C.TICK_T0, "u16", t0)
    m.wr(C.CRC_PTR_B, "u32", crc)
    m.wr(C.FADE_GAIN, "s16", gain)
    m.wr(C.FADE_STATE, "u8", fade)
    m.wr(C.LK_STATE, "u8", lk)
    m.wr(C.FAULT_WORD, "u16", fw)
    m.wr(C.LK_VARIANT, "u8", variant)
    inh = ref.stock_inhibit()
    res, errs = _direct(emu, "stage_ticks", ref, lambda r: (r.stage_ticks(), ()))
    out["vectors"] += 1
    out["detected" if res else "not_detected"] += 1
    if errs:
      out["mismatch"] += 1
      if len(out["examples"]) < 5:
        out["examples"].append((prev_c, prev_t0, c, t0, p_crc, crc, steering, gain, fade, lk, ok, errs[:2]))
    if ok:
      w = _witnesses(prev_c, prev_t0, c, t0, p_crc, crc, steering, gain, fade, inh)
      f = [k for k, v in w.items() if v]
      if not f:
        out["none"] += 1
      elif len(f) == 1:
        out["only"][f[0]] += 1
      else:
        out["multi"] += 1
    else:
      out["first_call"] += 1

  def gap(n, dt=C.TICK_CNT, c0=30, t00=1000, i0=100, **kw):
    k = n + 1
    one(c0, t00, (c0 - k) % C.TICK_C50_PERIOD, (t00 + k * dt) & 0xFFFF, crc_of(i0), crc_of(i0 + k), **kw)

  for n in range(0, 5001):
    gap(n, steering=1, gain=0 if n else 0x400, fade=0 if n else 2, c0=n % 50, i0=(7 * n) % 2048)
    gap(n, steering=0)
  for mm in range(1, 51):
    n = mm * 51200
    for dt in (C.TICK_CNT, 5003, 5011):
      gap(n, dt, steering=0)
      gap(n, dt, steering=1, gain=0, fade=0)           # the fade witness alone sees these
  for dt in list(range(C.CALL_DT_MAX - 3, 40000, 97)) + [ms * 1250 for ms in range(22, 30)] + [4999, 5000, 10000, 10001]:
    gap(0, dt)
  for last in (C.CRC_B_HI, C.CRC_B_HI - C.CRC_B_STEP, C.CRC_B_HI - 2 * C.CRC_B_STEP, C.CRC_B_LO):
    for now in (C.CRC_B_LO, C.CRC_B_LO + C.CRC_B_STEP, last + C.CRC_B_STEP, last):
      one(10, 0, 9, C.TICK_CNT, last, now)
  for p_crc in (0, 0xFFFFFFE0, 0xFFFFFFF0, 0xFFFFFFFF):        # u32 wrap of p_crc + 32 (the spec adds unbounded)
    for now in ((p_crc + 32) & 0xFFFFFFFF, 0x10, C.CRC_B_LO):
      one(10, 0, 9, C.TICK_CNT, p_crc, now)
  for gain in (-1, 0, 2, 0x3FF, 0x400, 0x401, -32768):
    for fade in (0, 1, 2, 3):
      for lk, fw, var in ((6, 0, 2), (7, 0, 2), (6, C.FAULT_MASK & -C.FAULT_MASK, 2), (6, 0, 0), (6, 0, 5)):
        for steering in (0, 1, 2):
          one(10, 0, 9, C.TICK_CNT, crc_of(3), crc_of(4), steering=steering, gain=gain, fade=fade, lk=lk, fw=fw,
              variant=var)
  for _ in range(4000):
    pc = rng.choice([0, 1, 49, 50, 255, rng.randrange(256)])
    c = rng.choice([(pc - 1) % 50 if pc else 49, rng.randrange(65536), 0, 49, 255, 256])
    pt = rng.randrange(65536)
    t = rng.choice([(pt + rng.randint(5000, 10000)) & 0xFFFF, rng.randrange(65536), (pt + 4999) & 0xFFFF])
    pk = rng.choice([crc_of(rng.randrange(2048)), rng.getrandbits(32), C.CRC_B_HI])
    k = rng.choice([(pk + 32) & 0xFFFFFFFF, C.CRC_B_LO, rng.getrandbits(32)])
    one(pc, pt, c, t, pk, k, steering=rng.choice([0, 1, 1, 3]), gain=rng.choice([0, 2, 0x200, 0x3FF, 0x400]),
        fade=rng.choice([0, 1, 2, 3]), lk=rng.choice([6, 6, 7]), ok=rng.choice([0, 1, 1, 1, 2]))
  return out


STATE_CHECKED = ("slot_consumed", "slot_cmp", "mode_class", "armed", "steering", "law_latched", "ref_latched", "fault",
                 "g_auth", "gl", "i_q16", "r_q8", "v_q8", "tgt_acc", "ref_m16")
if C.BUILD_ID >= 0x0C and "wop_f" in C.STATE_FIELDS:   # revision 2.6.0: state_ok also bounds wop_f (the flip census missed
  STATE_CHECKED += ("wop_f",)                          # neg_no_wop_state_check)
if "wop_h0" in C.STATE_FIELDS:   # revision 2.6.2: the history words have no range term; flipped, the cave must accept
  STATE_CHECKED += tuple(f"wop_h{k}" for k in range(C.WOP_NH))   # them exactly as the spec does (flips_missed)


def run_state_ok(emu, rng):
  """state_ok against the spec: reachable state blocks sampled from gen24 runs (steering ticks and others), each as
  recorded and with every bit of every checked field flipped in turn (the spec's flip census at the function level).
  Also state_fault on each base state."""
  import gen24
  out = {"bases": 0, "vectors": 0, "mismatch": 0, "flips_caught": 0, "flips_missed": 0, "base_ok": 0, "base_bad": 0,
         "state_fault_vectors": 0, "examples": []}
  cals = gen24.cals()
  bases = []
  for j, cal in enumerate(sorted(cals)):
    ref = A.AngleRef(cal_blob=cals[cal])
    side = gen24.StockSide()
    r = random.Random(0x5A7E + j)
    seq = gen24.sequence(r, 900, "mixed" if j % 2 else "gaps", cals[cal])
    for i, inp in enumerate(seq):
      side.before(ref, inp)
      try:
        o = ref.tick(dict(inp))
      except (A.WidthError, A.SpecError) as e:   # spec undefined from here (reported in corpus_spec_raised)
        out.setdefault("spec_raised", []).append((cal, i, type(e).__name__))
        break
      side.after(inp, o)
      if o.get("called") and i > 40 and r.random() < (0.02 if o["reason"] == C.R_STEERING else 0.004):
        bases.append((cals[cal], dict(ref.mem.b)))
  for blob, mem in bases:
    out["bases"] += 1
    ref = A.AngleRef(cal_blob=blob)
    ref.mem.b = dict(mem)
    ok0, errs = _direct(emu, "state_ok", ref, lambda r: (r.state_ok(), ()))
    out["vectors"] += 1
    out["base_ok" if ok0 else "base_bad"] += 1
    if errs:
      out["mismatch"] += 1
    for f in STATE_CHECKED:
      off, kind = C.STATE_FIELDS[f]
      nb = A.SIZE[kind]
      for b in range(8 * nb):
        ref = A.AngleRef(cal_blob=blob)
        ref.mem.b = dict(mem)
        a = C.STATE_BASE + off
        v = int.from_bytes(ref.mem.rd_bytes(a, nb), "big") ^ (1 << b)
        ref.mem.wr_bytes(a, v.to_bytes(nb, "big"))
        ok, errs = _direct(emu, "state_ok", ref, lambda r: (r.state_ok(), ()))
        out["vectors"] += 1
        out["flips_missed" if ok else "flips_caught"] += 1
        if errs:
          out["mismatch"] += 1
          if len(out["examples"]) < 5:
            out["examples"].append((f, b, errs[:2]))
    ref = A.AngleRef(cal_blob=blob)
    ref.mem.b = dict(mem)
    _, errs = _direct(emu, "state_fault", ref, lambda r: (r.state_fault(None), (None,)))
    out["state_fault_vectors"] += 1
    out["vectors"] += 1
    if errs:
      out["mismatch"] += 1
      if len(out["examples"]) < 5:
        out["examples"].append(("state_fault", errs[:2]))
  return out


def _reseal(buf):
  so = C.CAL_OFFSETS["sum_fix"][0]
  struct.pack_into(">H", buf, so, 0)
  tot = sum(struct.unpack_from(">H", buf, i)[0] for i in range(0, C.CAL_LENGTH, 2)) & 0xFFFF
  struct.pack_into(">H", buf, so, (-tot) & 0xFFFF)
  return bytes(buf)


def _put_word(buf, name, i, v):
  off, kind, _ = C.CAL_OFFSETS[name]
  if kind == "u16":
    struct.pack_into(">H", buf, off + 2 * i, v & 0xFFFF)
  else:
    struct.pack_into(">I", buf, off + 4 * i, v & 0xFFFFFFFF)


def run_ranges(emu, rng):
  """Revision 2.5: word_ok(row, i) for every word of fw_range_table(), ranges_ok and cal_ok, against the spec
  (Cal.word_ok, Cal.ranges_ok, Cal.ok) on blocks with one word moved to each edge of its row (lo - 1, lo, hi, hi + 1,
  and the extremes of its width; the d_max-relative rows at this block's d_max), the sum re-sealed so only the range
  rule can refuse; d_max itself at 0, 1, STOCK_OUT_CLAMP, STOCK_OUT_CLAMP + 1, -1 (every d_max-relative word then
  checked too); the seed_n pair broken; then random corruptions of several words at once."""
  import cal_sources as CS
  rows = C.fw_range_table()
  out = {"blocks": 0, "mismatch": 0, "spec_accept": 0, "spec_refuse": 0, "rows": len(rows), "words": 0,
         "word_ok_vectors": 0, "examples": []}
  import scenarios as SC     # 2.8 round 4: cal_fd_v3 with auth_d at the cave's floor in 2.7 (cross rule auth_at_limit)
  bases = [SC.cal_blob(SC._v3_at_limit(n)) if n == "cal_fd_v3" else C.serialise_cal(CS.load(n))
           for n in ("cal_first_drive", "cal_fd_v3", "cal_fd_r5", "cal_target_r5")]
  bases.append(C.serialise_cal())
  row_of = {r[0]: k for k, r in enumerate(rows)}

  def check(blob, tag, words=()):
    emu.flash[C.CAL_ADDR:C.CAL_ADDR + len(blob)] = list(blob)
    cal = A.Cal(blob)
    want_r, want_ok = int(cal.ranges_ok()), int(cal.ok())
    got_r, got_ok = emu.call("ranges_ok"), emu.call("cal_ok")
    bad = (got_r, got_ok) != (want_r, want_ok)
    # revision 2.8: word_ok is gone from the cave (dead code); row_ok(row) against every word of the row in the spec
    for name in dict.fromkeys(name for name, i in words):
      out["word_ok_vectors"] += 1
      if emu.call("row_ok", row_of[name]) != int(all(cal.word_ok(name, j) for j in range(rows[row_of[name]][1]))):
        bad = True
        tag = (tag, "row_ok", name)
    out["blocks"] += 1
    out["spec_accept" if want_r else "spec_refuse"] += 1
    if bad:
      out["mismatch"] += 1
      if len(out["examples"]) < 6:
        out["examples"].append((tag, got_r, got_ok, want_r, want_ok))

  rel_words = [(name, i) for name, n, lo, hi in rows if hi is None for i in range(n)]
  for base in bases:
    d_max = A.Cal(base).s32("d_max")
    check(base, "base", [(name, i) for name, n, lo, hi in rows for i in range(n)])
    for name, n, lo, hi in rows:
      lo_v = 0 if lo is None else lo
      hi_v = (d_max << 16 if name == "i_max_q16" else d_max) if hi is None else hi
      u16 = C.CAL_OFFSETS[name][1] == "u16"
      ext = (0, 0xFFFF, 0x8000, 0x7FFF) if u16 else (-(1 << 31), (1 << 31) - 1)
      for i in range(n):
        out["words"] += 1
        for v in (lo_v - 1, lo_v, hi_v, hi_v + 1) + ext:
          buf = bytearray(base)
          _put_word(buf, name, i, v)
          if name == "seed_n":                       # keep the pair intact so only the range can refuse
            _put_word(buf, "seed_n_cmp", 0, ~v)
          check(_reseal(buf), (name, i, v), [(name, i)])
    for v in (0, 1, C.STOCK_OUT_CLAMP, C.STOCK_OUT_CLAMP + 1, -1):
      buf = bytearray(base)
      struct.pack_into(">i", buf, C.CAL_OFFSETS["d_max"][0], v)
      check(_reseal(buf), ("d_max", v), [("d_max", 0)] + rel_words)
    for x in (1, 0x100, 0xFFFF):                       # the seed_n pair broken (one bit, high byte, all)
      buf = bytearray(base)
      _put_word(buf, "seed_n_cmp", 0, struct.unpack_from(">H", buf, C.CAL_OFFSETS["seed_n_cmp"][0])[0] ^ x)
      check(_reseal(buf), ("seed_n_cmp", x))
  for _ in range(400):
    buf = bytearray(rng.choice(bases))
    touched = []
    for _ in range(rng.randint(1, 4)):
      name, n, lo, hi = rng.choice(rows)
      i = rng.randrange(n)
      off, kind, _ = C.CAL_OFFSETS[name]
      w = 2 if kind == "u16" else 4
      old = int.from_bytes(buf[off + w * i: off + w * i + w], "big")
      new = rng.choice([old ^ (1 << rng.randrange(8 * w)), old + 1, old - 1, rng.getrandbits(8 * w - 1)])
      _put_word(buf, name, i, new)
      touched.append((name, i))
    check(_reseal(buf) if rng.random() < 0.8 else bytes(buf), "random", touched)
  return out


# words the revision 2.5.2 cross-field rules read (consts.cross_field_fail)
CROSS_WORDS = ("spd_axis", "spd_recip_q16", "ff_knee_q8", "ff_knee_recip_q24", "g_min", "g_max", "d_max",
               "global_scale_q16", "rl_release_d", "law_latch_n", "ffcap_d", "auth_d", "cap_a", "lock_a",
               "taper_zero_a", "clamp_row", "law_toff", "law_hi", "rl_q10",
               "hands_t_on", "hands_t_off", "law_stock_n")     # revision 2.7 (round 4: hand_over reads law_stock_n, not H)
if getattr(C, "FFCAP_KV_RULE", False):   # revision 2.6.2: ffcap_le_auth also reads kv_q16 and kv_sat
  CROSS_WORDS += ("kv_q16", "kv_sat")
CROSS_WORDS = tuple(w for w in CROSS_WORDS if w in C.CAL_OFFSETS)   # 2.8 round 3: removed words left the block


def run_cross(emu, rng):
  """Revision 2.5.2: cross_ok() and cal_ok() against the spec (Cal.cross_ok, Cal.ok) on every golden cross_* / bounds_*
  calibration, and on the confirmed calibrations with one or two cross-rule words moved by +-1, +-2, to a neighbour's
  value, or by a random step (sum re-sealed, so only the range or cross rules can refuse); counts per first failing
  rule (consts.cross_field_fail)."""
  import cal_sources as CS
  import glob as _g
  import scenarios as S_
  out = {"blocks": 0, "mismatch": 0, "spec_cross_refuse": 0, "spec_ok": 0, "by_rule": {}, "examples": []}
  bases = [C.serialise_cal(CS.load(nm)) for nm in ("cal_first_drive", "cal_fd_r5", "cal_target_r5")]
  bases.append(C.serialise_cal())
  if getattr(C, "FFCAP_KV_RULE", False):   # revision 2.6.2: blocks with kv > 0 (the kv term of ffcap_le_auth is live)
    bases += [C.serialise_cal(CS.load(nm)) for nm in ("cal_target_r8k", "cal_target_r8kx")]
  gdir = os.path.join(os.environ["EPS_SPEC_DIR"], "tests", "golden", "rev27")   # 2.7 TRIAL
  for fn in sorted(_g.glob(os.path.join(gdir, "ticks_cross_*.json")) + _g.glob(os.path.join(gdir, "ticks_bounds_*.json"))):
    doc = json.load(open(fn))
    if doc.get("cal_overrides"):
      bases.append(bytes(S_.cal_blob(doc["cal_overrides"])))   # as ticks.py builds the golden's block

  def check(blob, tag):
    emu.flash[C.CAL_ADDR:C.CAL_ADDR + len(blob)] = list(blob)
    cal = A.Cal(blob)
    want_x, want_ok = int(cal.cross_ok()), int(cal.ok())
    got_x, got_ok = emu.call("cross_ok"), emu.call("cal_ok")
    out["blocks"] += 1
    rule = C.cross_field_fail(cal.get) or "ok"
    out["by_rule"][rule] = out["by_rule"].get(rule, 0) + 1
    out["spec_ok"] += want_ok
    out["spec_cross_refuse"] += not want_x
    # cross_ok is only defined after ranges_ok (the cave runs it last); compare it there, cal_ok always
    bad = got_ok != want_ok or (cal.ranges_ok() and got_x != want_x)
    if bad:
      out["mismatch"] += 1
      if len(out["examples"]) < 6:
        out["examples"].append((tag, rule, got_x, got_ok, want_x, want_ok))

  for base in bases:
    check(base, "base")
  for _ in range(3000):
    buf = bytearray(rng.choice(bases))
    for _ in range(rng.choice((1, 1, 2))):
      name = rng.choice(CROSS_WORDS)
      off, kind, n = C.CAL_OFFSETS[name]
      i = rng.randrange(n)
      w = 2 if kind == "u16" else 4
      old = int.from_bytes(buf[off + w * i: off + w * i + w], "big", signed=kind != "u16")
      nb = None
      if n > 1:
        j = min(n - 1, max(0, i + rng.choice((-1, 1))))
        nb = int.from_bytes(buf[off + w * j: off + w * j + w], "big", signed=kind != "u16")
      new = rng.choice([old + 1, old - 1, old + 2, old - 2, nb if nb is not None else old + 1,
                        old + rng.randint(-1000, 1000), old * 2, old // 2])
      _put_word(buf, name, i, new)
    check(_reseal(buf), "perturb")
  return out


def run_scrub(emu, rng):
  """Revision 2.5 stage_scrub(v_raw, mode_prev) against the spec: cal_state 0..2; mode_prev 0, 1 and 2 (a corrupt
  value); v_raw at every knot, either side of it and inside every segment of spd_axis (the knot words checked depend
  on it); range_ix at every 8th, the last ones, 126 and 0xFFFF; scrub_ix at every pass position, the last ones and
  out-of-block ones; partial sums correct or flipped; on a good block and blocks with one word out of range in each
  list (IO, STEER, a knot table, spd_recip, seed_n, a word only the rotation reads), one flipped bit anywhere, and
  sum-neutral pairs; plus 80-call runs with a flip at a random call, each call checked from the spec's own state."""
  import cal_sources as CS
  import gen24
  out = {"vectors": 0, "mismatch": 0, "to_invalid": 0, "stayed_valid": 0, "examples": []}
  good = C.serialise_cal(CS.load("cal_first_drive"))
  n_all = C.CAL_LENGTH // 2
  axis = [A.Cal(good).s32("spd_axis", i) for i in range(C.N_SPD)]
  vraws = sorted({0, C.SPEED_MAX_RAW} | set(axis) | {a + 1 for a in axis} | {a - 1 for a in axis}
                 | {(a + b) // 2 for a, b in zip(axis, axis[1:])})
  vraws = [v for v in vraws if 0 <= v <= C.SPEED_MAX_RAW]

  def run(blob, cal_state, ix, ssum, rix, mode_prev, v):
    ref = _fresh_ref(blob)
    ref.set("cal_state", cal_state)
    ref.set("scrub_ix", ix)
    ref.set("scrub_sum", ssum)
    ref.set("range_ix", rix)
    _, errs = _direct(emu, "stage_scrub", ref, lambda r: (r.stage_scrub(v, mode_prev), (v, mode_prev)))
    out["vectors"] += 1
    if cal_state == 1:
      out["to_invalid" if ref.st("cal_state") == 2 else "stayed_valid"] += 1
    if errs:
      out["mismatch"] += 1
      if len(out["examples"]) < 5:
        out["examples"].append((cal_state, ix, ssum, rix, mode_prev, v, errs[:2]))

  def partial(blob, ix):
    return sum(struct.unpack_from(f">{ix}H", blob, 0)) & 0xFFFFFFFF if ix else 0

  def bad_word(name, i):
    b = bytearray(good)
    lo, hi, n = A.Cal.bounds()[name]
    if rng.random() < 0.5:
      v = (hi if hi is not None else A.Cal(good).s32("d_max") << 16) + 1
    else:
      v = (lo if lo is not None else 0) - 1
    _put_word(b, name, i, v)
    if name == "seed_n":
      _put_word(b, "seed_n_cmp", 0, ~v)
    return _reseal(b)

  blobs = [good]
  for name in (rng.choice(C.IO_WORDS), rng.choice(C.STEER_WORDS), rng.choice(C.KNOT_TABLES), "spd_recip_q16",
               "seed_n", rng.choice(C.STEER_WORDS)):
    n = A.Cal.bounds()[name][2]
    blobs.append(bad_word(name, rng.randrange(n)))
  for _ in range(4):
    b = bytearray(good)
    b[rng.randrange(C.CAL_LENGTH)] ^= 1 << rng.randrange(8)
    blobs.append(bytes(b))
  for _ in range(3):
    flips, _k = gen24.cal_flip(rng, good)
    b = bytearray(good)
    for off, x in flips:
      b[off] ^= x
    blobs.append(bytes(b))
  n_words = len(A.Cal.range_words())
  idx = list(range(0, n_all, C.SCRUB_HALFWORDS)) + [n_all - 1, n_all, n_all + 1, 0xFFFF, 1, 65]
  ridx = list(range(0, n_words, C.RANGE_WORDS_PER_CALL)) + [n_words - 1, n_words - 7, n_words, n_words + 1, 0xFFFF]
  for blob in blobs:
    for cs in (0, 1, 2):
      for mp in (0, 1, 2):
        for _ in range(6):
          v = rng.choice(vraws)
          ix = rng.choice(idx)
          p = partial(blob, min(ix, n_all))
          run(blob, cs, ix, rng.choice((p, p ^ 1)), rng.choice(ridx), mp, v)
    for v in vraws:
      run(blob, 1, 0, 0, 0, 1, v)
    for rix in ridx:
      run(blob, 1, 0, 0, rix, 0, 0)
  for _ in range(40):
    ref = _fresh_ref(good)
    k = rng.randrange(80)
    for call in range(80):
      if call == k:
        off = rng.randrange(C.CAL_LENGTH)
        ref.cal.blob[off] ^= 1 << rng.randrange(8)
      v, mp = rng.choice(vraws), rng.choice((0, 1))
      _, errs = _direct(emu, "stage_scrub", ref, lambda r: (r.stage_scrub(v, mp), (v, mp)))
      out["vectors"] += 1
      if errs:
        out["mismatch"] += 1
        if len(out["examples"]) < 5:
          out["examples"].append(("run", k, call, errs[:2]))
  return out


def run_stale(emu, rng):
  """stale_due against the spec: stale_cnt near 0, near the threshold and near the u32 ceiling, dt 0..65535 edges,
  stale_ticks across its bound 2..25 and outside it (a block the range check would refuse, where stage_intake still
  runs with cal_state 2)."""
  out = {"vectors": 0, "mismatch": 0, "due": 0, "not_due": 0, "examples": []}
  for st_ticks in (2, 3, 10, 24, 25, 0, -1, 1, 26, 1000, -400000):
    buf = bytearray(C.serialise_cal())
    struct.pack_into(">i", buf, C.CAL_OFFSETS["stale_ticks"][0], st_ticks)
    blob = _reseal(buf)
    thr = st_ticks * C.TICK_CNT
    cnts = {0, 1, 4999, 5000, thr - 1, thr, thr + 1, thr - 5000, 0xFFFFFFFF, 0xFFFFFFFF - 5000, 0xFFFF0000,
            rng.getrandbits(32), rng.getrandbits(20)}
    for cnt in sorted(x & 0xFFFFFFFF for x in cnts):
      for dt in (0, 1, 4999, 5000, 5001, 9000, 10000, 65535, rng.randrange(65536)):
        ref = _fresh_ref(blob)
        ref.set("stale_cnt", cnt)
        try:
          res, errs = _direct(emu, "stale_due", ref, lambda r: (r.stale_due(), ()), priv={"_dt": dt})
        except A.WidthError:
          continue
        out["vectors"] += 1
        out["due" if res else "not_due"] += 1
        if errs:
          out["mismatch"] += 1
          if len(out["examples"]) < 5:
            out["examples"].append((st_ticks, cnt, dt, errs[:2]))
  return out


def run_fade_entry(emu, rng):
  """fade_entry against the spec: slot_consumed over -32768..32767 (every 37th value plus the edges) x gain_in at 0,
  1, 2, 4, the powers of two and 0x3FF; checks slot_consumed and its complement slot_cmp."""
  out = {"vectors": 0, "mismatch": 0, "examples": []}
  slots = sorted(set(range(-32768, 32768, 37)) | {-32768, -32767, -1, 0, 1, 32766, 32767})
  for sc in slots:
    for g in (0, 1, 2, 3, 4, 255, 256, 511, 512, 1000, 1022, 1023):
      ref = _fresh_ref()
      ref.set("slot_consumed", sc)
      _, errs = _direct(emu, "fade_entry", ref, lambda r: (r.fade_entry(g), (g,)))
      out["vectors"] += 1
      if errs:
        out["mismatch"] += 1
        if len(out["examples"]) < 5:
          out["examples"].append((sc, g, errs[:2]))
  return out


def run_slew(emu, rng, n=6000):
  """Revision 2.6.4 (P2): slew_ok and write_slot against the spec on random and edge (p, s, G, pair) vectors: p and s
  over the whole s16 range and near each other (steps 0..40 slot units either way, across 0), G over -8..8200 (inside
  and outside 64..4096, and 0 as the gate paths pass it), the pair intact or broken in one bit; write_slot also with
  slot_consumed apart from mon_slot (the refused value replaced by 0, fault 14 latched, reason 14)."""
  out = {"vectors": 0, "mismatch": 0, "refused": 0, "examples": []}
  gs = (0, 1, 63, 64, 65, 344, 1024, 4095, 4096, 4097, -344, 8200)
  for k in range(n):
    p = rng.choice((rng.randrange(-32768, 32768), rng.randrange(-600, 600), 0))
    s = rng.choice((rng.randrange(-32767, 32768), A.ssat(p + rng.randrange(-40, 41), C.S16_SYM), rng.randrange(-40, 41), 0))
    g = rng.choice(gs) if k % 2 else rng.randrange(-8, 8200)
    pair = rng.random() < 0.9
    for nm in ("slew_ok", "write_slot"):
      ref = _fresh_ref(steering=1)
      ref.set("mon_slot", p)
      ref.set("slot_consumed", A.ssat(p + rng.randrange(-30, 31), C.S16_SYM) if rng.random() < 0.3 else p)
      if not pair:
        ref.mem.wr(C.STATE_BASE + C.STATE_FIELDS["mon_cmp"][0], "u16", (~p ^ (1 << rng.randrange(16))) & 0xFFFF)
      if nm == "slew_ok":
        res, errs = _direct(emu, nm, ref, lambda r: (r.slew_ok(s, g), (s, g)))
        out["refused"] += not res
      else:
        _, errs = _direct(emu, nm, ref, lambda r: (r.write_slot(s, g), (s, g)))
      out["vectors"] += 1
      if errs:
        out["mismatch"] += 1
        if len(out["examples"]) < 5:
          out["examples"].append((nm, p, s, g, pair, errs[:2]))
  return out


def run_g_ok_raw(cave_bin, syms, rng):
  """Revision 2.6.4 (P1): g_ok on blocks whose rl_d / rl_release_d words are written raw (0..70, past the range check,
  which a valid block never is): the C's code caps against the spec's (rl_slot from min(rl_d, 5), rl_rel_slot from
  min(rl_release_d, 8)) at G 70, 344, 1000 and 4096."""
  out = {"vectors": 0, "mismatch": 0, "examples": []}
  good = C.serialise_cal(C.cal_values({"g_min": 70, "g_max": 4096}))
  # revision 2.7: the rate word is rl_q10 (1/1024 unit per tick), capped in code at RL_Q10_MAX = 5296
  for rl, rel in [(a, b) for a in (0, 1, 1024, 5120, 5295, 5296, 5297, 8192, 16384, 71680) for b in (0, 1, 7, 8, 9, 16, 64, 70)]:
    blob = bytearray(good)
    struct.pack_into(">i", blob, C.CAL_OFFSETS["rl_q10"][0], rl)
    struct.pack_into(">i", blob, C.CAL_OFFSETS["rl_release_d"][0], rel)
    blob = bytes(blob)
    emu = E.CaveEmu(make_image(cave_bin, blob), syms, cov=False)
    for g in (70, 344, 1000, 4096):
      ref = _fresh_ref(blob)
      ref.mem.wr(C.G_ADDR, "s16", g)
      _, errs = _direct(emu, "g_ok", ref, lambda r: (r.g_ok(), ()))
      want = (max(1, ((min(rl, 5296)) * ((1 << 24) // g)) >> 24),
              -(-(min(rel, 8) * ((1 << 24) // g)) // (1 << 14)) if rel > 0 else 0)
      if (ref.st("rl_slot"), ref.st("rl_rel_slot")) != want:
        errs = errs + [f"spec {ref.st('rl_slot')},{ref.st('rl_rel_slot')} want {want}"]
      out["vectors"] += 1
      if errs:
        out["mismatch"] += 1
        if len(out["examples"]) < 5:
          out["examples"].append((rl, rel, g, errs[:2]))
  return out


def run_interp_corrupt(cave_bin, syms, rng):
  """Revision 2.4 B2: interp and interp_floor against the spec on blocks whose words are each inside their range but
  inconsistent (spec tests/test_rev24.corner_block: all upper, all lower, and lo/hi mixes), where the fraction
  saturation acts; every s32 speed table, speed 0..600."""
  import test_rev24 as R24
  out = {"blocks": 0, "vectors": 0, "mismatch": 0, "sat_active": 0, "examples": []}
  blocks = [R24.corner_block(lambda n, i: "hi"), R24.corner_block(lambda n, i: "lo")]
  for k in range(10):
    r = random.Random(0x24C0 + k)
    choice = {}
    blocks.append(R24.corner_block(lambda n, i, choice=choice, r=r: choice.setdefault((n, i), r.choice(("lo", "hi")))))
  tabs = [nm for nm, kind, n, off in C.CAL_LAYOUT if kind == "s32" and n == C.N_SPD and nm not in ("spd_axis", "spd_recip_q16")]
  emu = E.CaveEmu(make_image(cave_bin, blocks[0]), syms, cov=False)
  for blob in blocks:
    out["blocks"] += 1
    emu.flash[C.CAL_ADDR:C.CAL_ADDR + len(blob)] = list(blob)
    ref = A.AngleRef(cal_blob=blob)
    ax = [ref.cal.s32("spd_axis", i) for i in range(C.N_SPD)]
    rq = [ref.cal.s32("spd_recip_q16", i) for i in range(C.N_SPD - 1)]
    for v in range(0, C.SPEED_MAX_RAW + 1, 2):
      for i in range(C.N_SPD - 1):
        if v < ax[i + 1]:
          raw = (v - ax[i]) * rq[i]
          out["sat_active"] += not 0 <= raw <= C.Q16
          break
      for nm in tabs:
        for fn in ("interp", "interp_floor"):
          want = getattr(ref, fn)(nm, v)
          got = emu.call(fn, C.CAL_OFFSETS[nm][0], v)
          out["vectors"] += 1
          if got != want:
            out["mismatch"] += 1
            if len(out["examples"]) < 5:
              out["examples"].append((fn, nm, v, got, want))
  return out


def run_cal_ok(cave_bin, syms):
  """cal_ok on: good block; magic, version, length broken; one data byte changed (sum); sum_fix off by one."""
  good = C.serialise_cal()
  cases = {"good": (good, 1)}
  # revision 2.6: the neighbouring versions are refused (2.5.x: 7, as before; 2.6: 6, a 2.5.x block, and 8)
  bad_ver = (7,) if C.CAL_VERSION == 6 else (C.CAL_VERSION - 1, C.CAL_VERSION + 1)
  for name, val in ((("magic", 0x4D5A4130), ("version", 1), ("version", 3), ("version", 4), ("version", 5))
                    + tuple(("version", v) for v in bad_ver) + (("length", C.CAL_LENGTH + 2),)):
    b = bytearray(good)
    struct.pack_into(">i", b, C.CAL_OFFSETS[name][0], val)
    cases[f"bad_{name}_{val}"] = (bytes(b), 0)
    # revision 2.3: the same with the u16 sum re-sealed, so only the field itself can refuse it
    so = C.CAL_OFFSETS["sum_fix"][0]
    struct.pack_into(">H", b, so, 0)
    tot = sum(struct.unpack_from(">H", b, i)[0] for i in range(0, C.CAL_LENGTH, 2)) & 0xFFFF
    struct.pack_into(">H", b, so, (-tot) & 0xFFFF)
    cases[f"bad_{name}_{val}_resealed"] = (bytes(b), 0)
  b = bytearray(good)
  b[C.CAL_OFFSETS["d_max"][0] + 3] ^= 1
  cases["bad_sum_data"] = (bytes(b), 0)
  b = bytearray(good)
  b[C.CAL_LENGTH - 1] ^= 1
  cases["bad_sum_fix"] = (bytes(b), 0)
  cases["byte_after_block"] = (good + b"\0\x5a", 1)   # bytes after the block do not count
  # revision 2.4: a block the sum accepts but the range table refuses (rl_d 17 > 16, re-sealed)
  b = bytearray(good)
  struct.pack_into(">i", b, C.CAL_OFFSETS["rl_q10"][0], 17 << 10)
  cases["bad_range_rl_q10_resealed"] = (_reseal(b), 0)
  # revision 2.6.4 (P1, P3): the tighter bounds, each just past its new bound (each passed 2.6.3's), and just inside
  if getattr(C, "SLEW_MON", False):
    for name, i, val, ok in (("rl_q10", 0, 5297, 0), ("rl_q10", 0, 5296, 1), ("rl_q10", 0, 1023, 0),
                             ("eng_q8", 2, 65536, 0), ("eng_q8", 5, 65535, 1),
                             ("law_latch_n", 0, 0, 0), ("law_latch_n", 0, 189, 0), ("law_latch_n", 0, 1, 1), ("law_hi", 0, 769, 0),
                             ("h_n", 0, 26, 0), ("h_n", 0, 25, 1), ("law_stock_n", 0, 0, 0), ("law_stock_n", 0, 351, 0), ("h_dmin", 0, 65, 0), ("h_dmin", 0, 64, 1), ("h_k_q16", 0, 0, 1), ("h_lo", 0, 768, 1),
                             ("hands_n_on", 0, 0, 0), ("hands_n_off", 0, 256, 0), ("h_lo", 0, 127, 0), ("h_k_q16", 0, 65537, 0), ("h_k_q16", 0, 65536, 1), ("h_up_q16", 0, 0, 0), ("h_dmin", 0, 2048, 0), ("rl_release_d", 0, 9, 0), ("rl_release_d", 0, 8, 1),
                             ("kpo_q16", 0, 0, 0), ("kpo_q16", 3, 0, 0), ("kpi_q16", 0, 0, 0), ("kpi_q16", 5, 0, 0),
                             ("kpo_q16", 0, 1, 1), ("kpi_q16", 5, 1, 1)):
      if name not in C.CAL_OFFSETS:   # 2.8 round 3: removed words left the block
        continue
      b = bytearray(good)
      struct.pack_into(">i", b, C.CAL_OFFSETS[name][0] + 4 * i, val)
      cases[f"r264_{name}{i}_{val}_resealed"] = (_reseal(b), ok)
  # revision 2.5: the seed_n pair broken (re-sealed), and seed_n below its range with the pair intact
  b = bytearray(good)
  b[C.CAL_OFFSETS["seed_n_cmp"][0] + 1] ^= 1
  cases["bad_seed_pair_resealed"] = (_reseal(b), 0)
  b = bytearray(good)
  struct.pack_into(">HH", b, C.CAL_OFFSETS["seed_n"][0], 24, ~24 & 0xFFFF)
  cases["bad_seed_n_24_resealed"] = (_reseal(b), 0)
  out = {}
  for k, (blob, want) in cases.items():
    emu = E.CaveEmu(make_image(cave_bin, blob), syms, cov=False)
    got = emu.call("cal_ok")
    py = 1 if A.Cal(blob[:C.CAL_LENGTH]).ok() else 0
    out[k] = (got, want, py, got == want == py)
  return out


def sweeps24(cave_bin, syms, report):
  emu24 = E.CaveEmu(make_image(cave_bin, C.serialise_cal()), syms)
  fails = 0
  sweeps = (("detector", lambda: run_detector(emu24, random.Random(2401))),
            ("state_ok", lambda: run_state_ok(emu24, random.Random(2402))),
            ("ranges", lambda: run_ranges(emu24, random.Random(2403))),
            ("cross", lambda: run_cross(emu24, random.Random(2408))),
            ("scrub", lambda: run_scrub(emu24, random.Random(2404))),
            ("stale", lambda: run_stale(emu24, random.Random(2405))),
            ("fade_entry", lambda: run_fade_entry(emu24, random.Random(2406))),
            ("interp_corrupt", lambda: run_interp_corrupt(cave_bin, syms, random.Random(2407))),
            ("slew", lambda: run_slew(emu24, random.Random(2641))),
            ("g_ok_raw", lambda: run_g_ok_raw(cave_bin, syms, random.Random(2642))))
  report["sweeps24"] = {}
  for nm, fn in sweeps:
    r = fn()
    report["sweeps24"][nm] = r
    fails += r["mismatch"]
    print(f"sweep24 {nm:14s} " + " ".join(f"{k} {v}" for k, v in r.items() if k != "examples")
          + ("  PASS" if not r["mismatch"] else f"  FAIL {r['examples'][:3]}"), flush=True)
  return fails


def main24(cave_bin, syms, report, x):
  fails = sweeps24(cave_bin, syms, report)
  for k, (got, want, py, ok) in run_cal_ok(cave_bin, syms).items():
    report["cal_ok"][k] = {"c": got, "want": want, "spec": py, "ok": ok}
    fails += not ok
  print(f"TOTAL only24: {fails} failures")
  if x.json:
    report["spec_id"] = E.SPEC_ID
    json.dump(report, open(x.json, "w"), indent=1)
  sys.exit(1 if fails else 0)


def main():
  ap = argparse.ArgumentParser()
  ap.add_argument("outdir")
  ap.add_argument("--cap", type=int, default=1500)
  ap.add_argument("--rand", type=int, default=12, help="random sequences per property calibration")
  ap.add_argument("--n", type=int, default=20000, help="random vectors per helper")
  ap.add_argument("--json")
  ap.add_argument("--only24", action="store_true", help="only the revision 2.4 sweeps (negative controls)")
  x = ap.parse_args()
  cave_bin = open(os.path.join(x.outdir, "cave.bin"), "rb").read()
  syms = E.syms_of(x.outdir)
  rng = random.Random(20261205)
  report = {"helpers": {}, "stages": {}, "cal_ok": {}}
  fails = 0

  emu = E.CaveEmu(make_image(cave_bin, C.serialise_cal()), syms)
  print(f"tick_in layout checked on {E.check_tick_in_layout(emu)} fields")
  if x.only24:
    return main24(cave_bin, syms, report, x)
  for name, (n, bad, ex) in run_helpers(emu, rng, x.n).items():
    report["helpers"][name] = {"vectors": n, "mismatches": bad, "examples": [str(e) for e in ex]}
    fails += bad
    print(f"helper {name:12s} vectors {n:7d}  {'PASS' if not bad else f'FAIL {bad} {ex[:2]}'}")

  rec = Recorder(x.cap, random.Random(7))
  corpus(rec, random.Random(11), x.rand)
  report["corpus_spec_raised"] = CORPUS_RAISED
  print(f"corpus: {len(CORPUS_RAISED)} gen24 sequences ended early on a spec WidthError {CORPUS_RAISED}", flush=True)
  emus = {}
  cyc = collections.defaultdict(int)
  emu_any = E.CaveEmu(make_image(cave_bin, C.serialise_cal()), syms)
  emus[b""] = emu_any
  for name in STAGES + ["stage_telemetry_forced"]:
    items = rec.keep.get(name, [])
    bad, ex = 0, []
    for item in items:
      errs, cy = replay_record(emu_any, name, item)   # the item's calibration is written into flash first
      cyc[name] = max(cyc[name], cy)
      if errs:
        bad += 1
        if len(ex) < 3:
          ex.append(errs[:3])
    fails += bad
    report["stages"][name] = {"vectors": len(items), "seen": rec.seen[name], "mismatches": bad, "max_cycles": cyc[name],
                              "examples": [str(e) for e in ex]}
    print(f"stage  {name:16s} vectors {len(items):5d} (of {rec.seen[name]:7d} calls)  max {cyc[name]:5d} cyc  "
          f"{'PASS' if not bad else f'FAIL {bad} {ex[:2]}'}")
    if not items:
      print(f"  WARNING: no vectors for {name}")
      fails += 1
  ifl = run_interp_floor(cave_bin, syms, random.Random(2303))
  report["interp_floor"] = ifl
  fails += ifl["spec_mismatch"] + ifl["property_fail"]
  print(f"interp_floor sweep: {ifl['tables']} tables x speed 0..{C.SPEED_MAX_RAW}: {ifl['vectors']} vectors "
        f"(knots {ifl['knot_vectors']}, rising {ifl['rising_segment_vectors']}, falling {ifl['falling_segment_vectors']}, "
        f"flat {ifl['flat_segment_vectors']}), spec mismatches {ifl['spec_mismatch']}, property failures "
        f"{ifl['property_fail']}, max below the exact line {ifl['max_below_exact']:.4f}  "
        f"{'PASS' if not (ifl['spec_mismatch'] or ifl['property_fail']) else 'FAIL ' + str(ifl['examples'][:3])}")
  fails += sweeps24(cave_bin, syms, report)
  for k, (got, want, py, ok) in run_cal_ok(cave_bin, syms).items():
    report["cal_ok"][k] = {"c": got, "want": want, "spec": py, "ok": ok}
    fails += not ok
    print(f"cal_ok {k:18s} c {got} spec {py} want {want}  {'PASS' if ok else 'FAIL'}")
  # coverage of the cave code by this proof
  cov = set()
  for em in list(emus.values()) + [emu]:
    cov |= {2 * i for i in range(0x4BB00 // 2, (0x4BB00 + len(cave_bin)) // 2) if em.cov[i]}
  report["covered_pcs"] = len(cov)
  open(os.path.join(x.outdir, "unit_executed_pcs.txt"), "w").write("\n".join(f"{p:#07x}" for p in sorted(cov)) + "\n")
  tot_h = sum(v["vectors"] for v in report["helpers"].values())
  tot_s = sum(v["vectors"] for v in report["stages"].values())
  print(f"TOTAL helpers {tot_h} vectors, stages {tot_s} vectors, {fails} failures; {len(cov)} distinct cave PCs executed")
  if x.json:
    report["spec_id"] = E.SPEC_ID
    json.dump(report, open(x.json, "w"), indent=1)
  sys.exit(1 if fails else 0)


if __name__ == "__main__":
  main()
