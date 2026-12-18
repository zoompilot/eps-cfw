"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

WP8 proof 8.7 (closed loop), spec 2.5.4: the compiled cave of a final image, run on the bare SH-2A core
(firmware/emu/cavemu.py), wired into rev4's Loop2 (control/rev4/r4lib.py, read-only, loaded with its BUILD guard set
to this spec's BUILD, as the spec author's n2_lock.py does) on family_v3 members.

EmuRef stands where Loop2 expects the spec AngleRef. On every tick:
  1. the spec AngleRef (the witness) runs its own tick on the inputs Loop2 built (tick(inp, pre=...)); its Mem just
     before the cave (after the harness loaded the stock words) is captured, as firmware/emu/ticks.py Pair does;
  2. if the tick is called, emulator RAM = those stock bytes, except the cave's own two blocks, which the emulator
     keeps itself from tick to tick (nothing of the spec's state is ever copied in); the main entry runs exactly as
     its hook enters it (cavemu.CaveEmu.cave_call);
  3. the emulator's result drives the loop: slot, reason, tx_pending, tx_fast and every st() read come from the
     emulator's RAM. The spec's result is only compared (ticks.Pair.tick's comparison: state block, slot, fade pair,
     stock writes, transmit). A mismatch is recorded; the witness is then re-synchronised to the emulator's state
     block so each differing tick counts once.
Independent per-tick checks on the emulator (C4): |slot| never above the slot of min(d_max, stock limit, A(v)) at G
(+1 rounding, as verify/redteam251/rtb.py), a growing slot never moves more than the rate limit in slot units (+1),
no RAM store outside the allowed list (state block, consts.ALLOWED_STOCK_WRITES, consts.ALLOWED_TX_WRITES, the
main stack window [SP - 0x300, SP)), the entry's register contract.

Optional stock model (stock=True, for C3): the stock LKAS state machine (6 -> 3 on the stock override: LPF(|driver|)
> 768 for 375 consecutive ticks, the "opposing" condition NOT modelled so the stock override fires no later than the
real one; 3 -> 4 after the 750-tick gate at 1-180 km/h; 4 -> 6 on the next tick), the stock fade (lkas_model
StockLkas rules) and the call predicate (state 6 or fade != 0 at the end of the previous tick). The delivered output
handed back to Loop2 is then slot x fade gain / 0x400 (lkas_output), instead of Loop2's fixed full gain. No seed
routine: no episode stops.
"""
import glob
import hashlib
import os
import sys
import types

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
EA = os.path.abspath(os.path.join(HERE, "..", ".."))
SPEC = os.path.join(EA, "spec30")   # revision 3.1 copy of verify/closedloop87_30 (criteria_31.md U1: same thresholds, 3.1 pins; the folder keeps the name spec30)
if os.path.abspath(os.environ.get("EPS_SPEC_DIR", "")) != SPEC:
  raise SystemExit(f"EPS_SPEC_DIR must be {SPEC}")
R4 = os.path.join(EA, "control", "rev4")
FWE = os.path.join(EA, "firmware", "emu")
sys.path[:0] = [SPEC, os.path.join(SPEC, "tests"), R4]
import consts as C  # noqa: E402
if ((C.BUILD_ID, C.CAL_VERSION) != (0x13, 12) or getattr(C, "R_TRACK_FAULT", None) != 15 or not getattr(C, "REV29", False) or not getattr(C, "REV30", False) or not getattr(C, "REV31", False)
    or getattr(C, "GATE_TOL16", None) != 36 or getattr(C, "SLEW_MON", False) is not True):
  # the 2.8 profile key of proof/suite.py (criteria_28.md U0)
  raise SystemExit("closedloop87_31 needs spec 3.1 (BUILD 0x13, REV31, REV30, CAL_VERSION 12, R_TRACK_FAULT 15, GATE_TOL16 36, REV29)")
_src = open(os.path.join(R4, "r4lib.py")).read()
assert "BUILD_ID_EXPECTED = 5" in _src
R = types.ModuleType("r4lib")
R.__file__ = os.path.join(R4, "r4lib.py")
sys.modules["r4lib"] = R
exec(compile(_src.replace("BUILD_ID_EXPECTED = 5", f"BUILD_ID_EXPECTED = {C.BUILD_ID}"), R.__file__, "exec"), R.__dict__)
sys.path.insert(0, FWE)
import cavemu as E  # noqa: E402
import angle_ref_mazda as A  # noqa: E402
import family_v3 as F3  # noqa: E402
assert E.A is A and E.C is C and R.A is A and R.C is C, "spec modules bound twice"

R4_SHA = hashlib.sha256(_src.encode()).hexdigest()
CAVE_DIR = os.environ.get("CL87_CAVE_DIR", os.path.join(EA, "firmware", "out", "cave"))   # `firmware/build.sh cave`
CAVE_SHA = "1b70b75d3a7af49b20468e77f957119013fd902b98296f11e8497d67da042aaf"   # revision 3.1 (criteria_31.md U0)
CAVE_ORG = 0x4BB00
# the TEST images, one builder directory per calibration: builder/out/final31_<suffix> for cal_target_<suffix> (today
# r9b; a newly built calibration is picked up from its directory, no edit here), e.g. `builder/build_m1.py --cave-dir
# firmware/out/cave --cal cal_target_r9c --test --out builder/out/final31_r9c` (3.1: r9c, the proposed calibration)
IMG_DIRS = {"cal_target_" + os.path.basename(d)[len("final31_"):]: d
            for d in sorted(glob.glob(os.path.join(EA, "builder", "out", "final31_*"))) if os.path.isdir(d)}
IMAGES = {c: os.path.basename(next(iter(sorted(glob.glob(os.path.join(d, "TEST-ONLY-NOT-FOR-CAR_*.bin")))), "missing.bin"))
          for c, d in IMG_DIRS.items()}
STATE = range(C.STATE_BASE, C.STATE_BASE + C.STATE_SIZE)
SEEDB = range(C.SEED_BASE, C.SEED_BASE + C.SEED_SIZE)
OWN = set(STATE) | set(SEEDB)
SP_MAIN = 0xFFF8BE00                       # cavemu.cave_call's r15
STACK_MAIN = range(SP_MAIN - 0x300, SP_MAIN)   # criteria 8.2: main stack bound 0x300
ALLOWED = (set(STATE) | {a + i for a, n in C.ALLOWED_STOCK_WRITES.items() for i in range(n)}
           | {a + i for a, n in C.ALLOWED_TX_WRITES.items() for i in range(n)} | set(STACK_MAIN))
SUPPORTED = [m for m in F3.NAMES if F3.CLASS[m] == "supported"]
STRESS = [m for m in F3.NAMES if F3.CLASS[m] == "stress"]
TICK = C.TICK_S


def sha(b):
  return hashlib.sha256(b).hexdigest()


def load_image(cal):
  p = os.path.join(IMG_DIRS[cal], IMAGES[cal])
  img = open(p, "rb").read()
  want = open(p + ".sha256").read().split()[0]
  assert sha(img) == want, "image sha256 differs from its .sha256 file"
  cave = open(os.path.join(CAVE_DIR, "cave.bin"), "rb").read()
  assert sha(cave) == CAVE_SHA
  assert img[CAVE_ORG:CAVE_ORG + len(cave)] == cave, "image does not carry cave 1b70b75d"
  return img, E.syms_of(CAVE_DIR)


def mutant_image(img, cave_dir, cal_blob=None):
  """Negative-control image: the final image with another cave build (and optionally another calibration block)
  spliced in. Bare core only: image CRCs and sums are not re-sealed (the bare core does not run the boot checks)."""
  base_cave = open(os.path.join(CAVE_DIR, "cave.bin"), "rb").read()
  mc = open(os.path.join(cave_dir, "cave.bin"), "rb").read()
  b = bytearray(img)
  n = max(len(base_cave), len(mc))
  assert CAVE_ORG + n <= C.CAL_ADDR
  b[CAVE_ORG:CAVE_ORG + n] = mc + b"\xFF" * (n - len(mc))
  if cal_blob is not None:
    b[C.CAL_ADDR:C.CAL_ADDR + len(cal_blob)] = cal_blob
  return bytes(b), E.syms_of(cave_dir)


def cal_blob_of(img):
  return bytes(img[C.CAL_ADDR:C.CAL_ADDR + C.CAL_LENGTH])


def rtz15(s):
  return -((-s) >> 15) if s < 0 else s >> 15


class StockModel:
  """Stock LKAS state machine, gate, fade and stock override detector (module docstring). Harness only."""

  def __init__(self):
    self.lk, self.fstate, self.integ = 6, 2, C.FADE_FULL_INTEG
    self.deb, self.flag = 0, 0
    self.ovr_s, self.ovr_cnt = 0, 0
    self.ovr_fired = []            # ticks the stock override fired (6 -> 3)
    self.entered6 = []             # ticks of 4 -> 6
    self.called_next = True

  def step(self, t, speed_raw, drv, prev_slot=None):
    """Before the cave on tick t (lkas_step order: state machine and fade, then the hook). drv = the driver word.
    2.8: prev_slot = the slot the previous tick left. Stock's lkas_override 0x4AD8A as the 2.8 spec models it
    (angle_ref_mazda.stock_override_model, round 4): the count rises only while LK_STATE is 4..6 and the driver word
    and the previous slot are strictly opposite, else it resets; the 2.6.4 harness counted on |driver| alone."""
    self.ovr_s = C.STOCK_OVR_LPF_K * (min(abs(drv), 0x7FFF) - rtz15(self.ovr_s)) + self.ovr_s
    if prev_slot is None:
      self.ovr_cnt = self.ovr_cnt + 1 if rtz15(self.ovr_s) > C.STOCK_OVR_THRESH else 0
    else:
      opp = (drv > 0 and prev_slot < 0) or (drv < 0 and prev_slot > 0)
      self.ovr_cnt = (min(self.ovr_cnt + 1, C.STOCK_OVR_TICKS)
                      if self.lk in (4, 5, 6) and opp and rtz15(self.ovr_s) > C.STOCK_OVR_THRESH else 0)
    ovr = self.ovr_cnt >= C.STOCK_OVR_TICKS
    q = self.lk == 3 and C.GATE_SPEED_MIN <= speed_raw <= C.GATE_SPEED_MAX
    if q:
      self.deb = min(self.deb + 1, C.DEB_LIMIT)
      self.flag = 1 if self.deb >= C.DEB_LIMIT else 0
    else:
      self.deb, self.flag = 0, 0
    lk = self.lk
    if lk in (5, 6) and speed_raw < C.DROP_SPEED:
      lk = 3
    elif lk == 6 and ovr:
      lk = 3
      self.ovr_fired.append(t)
    elif lk == 4:
      lk = 6
      self.entered6.append(t)
    elif lk == 3 and self.flag:
      lk = 4
    self.lk = lk
    if lk == 6:
      if self.fstate in (0, 3):
        self.fstate = 1
      elif self.fstate == 1:
        self.integ = min(C.FADE_FULL_INTEG, self.integ + (2 << 15))
        if self.integ >= C.FADE_FULL_INTEG:
          self.fstate = 2
    else:
      if self.fstate in (1, 2):
        self.fstate = 3
      if self.fstate == 3:
        self.integ -= (self.integ * 65) >> 15
        if (self.integ >> 15) <= 10:
          self.fstate, self.integ = 0, 0

  def inputs(self):
    return {"lk_state": self.lk, "lk_torque_on": 1 if self.lk == 6 else 0, "fade_state": self.fstate,
            "fade_gain": self.integ >> 15, "fade_integ": self.integ}

  def after_cave(self, fade_integ_written):
    """The cave may force the fade full (stage_authority); stock reads the words back."""
    if fade_integ_written is not None:
      self.integ = max(0, min(C.FADE_FULL_INTEG, fade_integ_written))
      if self.fstate == 1 and self.integ >= C.FADE_FULL_INTEG:
        self.fstate = 2
    self.called_next = self.lk == 6 or self.fstate != 0


class EmuRef:
  """The emulated cave in Loop2's place (module docstring). Factory: EmuRef.factory(img, syms, **opts)."""

  @classmethod
  def factory(cls, img, syms, **opts):
    def make(cal_blob=None):
      return cls(img, syms, cal_blob, **opts)
    return make

  def __init__(self, img, syms, cal_blob, stock=False, inject_slot_at=None, witness=True):
    self.img = img
    blob = cal_blob_of(img)
    assert cal_blob is None or bytes(cal_blob) == blob, "Loop2 calibration differs from the image's block"
    self.spec = (_capture(A.AngleRef))(cal_blob=blob)
    self.cal = self.spec.cal
    self.emu = E.CaveEmu(img, syms, wwatch=True, cov=False)
    self.emu.clear()
    self.witness = witness
    self.stock = StockModel() if stock else None
    self.inject_slot_at = inject_slot_at
    self.t = 0
    self.prev_slot = 0
    self.mism = []            # (t, what)
    self.viol = []            # (t, kind, detail)
    self.max_cyc = 0
    self.n_called = 0
    self.log = []             # per tick: (t, called, slot, reason, steering, armed, fault, lk, gain, law_latched, gl)

  # ---- Loop2's view of the reference: every read comes from the emulator --------------------------------------
  def st(self, name):
    off, kind = C.STATE_FIELDS[name]
    if kind == "b8":
      return self.emu.rd_bytes(C.STATE_BASE + off, 8)
    return self.emu.rd(C.STATE_BASE + off, kind)

  def interp(self, name, v_raw):
    return self.spec.interp(name, v_raw)

  def mm_tol(self):
    return self.spec.mm_tol()

  # ---- one tick ------------------------------------------------------------------------------------------------
  def tick(self, inp):
    t = self.t
    self.t += 1
    emu = self.emu
    inp = dict(inp)
    sm = self.stock
    if sm is not None:
      sm.step(t, inp["speed_raw"], inp["drv_raw"], self.prev_slot)
      inp.update(sm.inputs())
      inp["called"] = sm.called_next
    o = self.spec.tick(inp)
    if not o["called"]:
      if sm is not None:
        sm.after_cave(None)
      self.prev_slot = 0
      self.log.append((t, 0, 0, -1, 0, 0, 0, sm.lk if sm else 6, sm.integ >> 15 if sm else 0x400, 0, 0))
      return o
    self.n_called += 1
    own = emu.rd_bytes(C.STATE_BASE, C.STATE_SIZE), emu.rd_bytes(C.SEED_BASE, C.SEED_SIZE)
    emu.clear()
    emu.wr_bytes(C.STATE_BASE, own[0])
    emu.wr_bytes(C.SEED_BASE, own[1])
    for a, v in self.spec.pre.items():
      if E.RAM0 <= a < E.RAM0 + E.RAMN and a not in OWN:
        emu.ram[a - E.RAM0] = v
    g = emu.rd(C.G_ADDR, "s16")
    v_raw = emu.rd(C.SPEED, "s16")
    ok = emu.cave_call("main")
    self.max_cyc = max(self.max_cyc, emu.cycles)
    if not ok:
      self.viol.append((t, "contract", str(emu.contract)))
    w = emu.writes()
    wrote = {a + i for _, a, n, _ in w for i in range(n)}
    stray = sorted(wrote - ALLOWED)
    if stray:
      self.viol.append((t, "write_outside_allowed", [hex(a) for a in stray[:6]]))
    if self.inject_slot_at is not None and t == self.inject_slot_at:      # negative control (C1)
      emu.wr(C.SLOT, "s16", emu.rd(C.SLOT, "s16") + 1)
    slot = emu.rd(C.SLOT, "s16")
    slot_written = C.SLOT in wrote
    # ---- comparison with the witness (firmware/emu/ticks.py Pair.tick) ----
    post = self.spec.mem
    if self.witness:
      errs = []
      if emu.rd_bytes(C.STATE_BASE, C.STATE_SIZE) != post.rd_bytes(C.STATE_BASE, C.STATE_SIZE):
        errs.append("state")
      for addr, kind in ((C.SLOT, "s16"), (C.FADE_GAIN, "s16"), (C.FADE_INTEG, "s32")):
        if emu.rd(addr, kind) != post.rd(addr, kind):
          errs.append(f"{addr:#x}")
      got_w = (wrote - set(STATE) - set(STACK_MAIN)) | {C.TX_PEND[h] + i for h, b, ok_, _ in emu.tx_calls if ok_
                                                        for i in range(2)}
      want_w = {a + i for a, n in o["writes"] + o["tx_writes"] for i in range(n)} - set(STATE)
      if got_w != want_w:
        errs.append("stock_writes")
      want_tx = []
      if o["tx_pending"] & 1:
        want_tx.append((2, o["tx_fast"], True))
      if o["tx_pending"] & 2:
        want_tx.append((1, o["tx_slow"], True))
      if [(h, b, ok_) for h, b, ok_, _ in emu.tx_calls] != want_tx:
        errs.append("tx")
      if errs:
        self.mism.append((t, errs, post.rd(C.SLOT, "s16"), slot))
        post.wr_bytes(C.STATE_BASE, emu.rd_bytes(C.STATE_BASE, C.STATE_SIZE))
        for addr, kind in ((C.SLOT, "s16"), (C.FADE_GAIN, "s16"), (C.FADE_INTEG, "s32")):
          post.wr(addr, kind, emu.rd(addr, kind))
    # ---- independent limits on the emulator (C4) ----
    reason = self.st("reason")
    if slot_written:
      prev = self.prev_slot
      grows = abs(slot) > abs(prev) or (slot != 0 and prev != 0 and (slot > 0) != (prev > 0)) or (prev == 0 and slot != 0)
      lim = slot_lim(self.cal, v_raw, g)
      if abs(slot) > lim:
        self.viol.append((t, "over_cap", (prev, slot, lim, v_raw)))
      if grows:
        # 2.8: the block holds rl_q10 (rl_d x 1024 when the calibration has no own value); the same bound as 2.6.4's
        # rl_d x 1024 / G, now rl_q10 x floor(2^24 / G) >> 24
        rls = ((self.cal.s32("rl_q10") * ((1 << 24) // max(g, 1))) >> 24) + 1 if g > 0 else 0
        if abs(slot - prev) > rls + 1:
          self.viol.append((t, "rate", (prev, slot, rls)))
        if reason != C.R_STEERING:
          self.viol.append((t, "grow_not_steering", (prev, slot, reason)))
        if sm is not None and sm.lk != 6:
          self.viol.append((t, "grow_not_stock6", (prev, slot, sm.lk)))
    self.prev_slot = slot
    fi = emu.rd(C.FADE_INTEG, "s32") if (C.FADE_INTEG in wrote) else None
    if sm is not None:
      sm.after_cave(fi)
    gain = (sm.integ >> 15) if sm is not None else 0x400
    self.log.append((t, 1, slot, reason, self.st("steering"), self.st("armed"), self.st("fault"),
                     sm.lk if sm else 6, gain, self.st("law_latched"), self.st("gl")))
    out = {"called": True, "slot": slot, "reason": reason, "fault": self.st("fault"), "steering": self.st("steering"),
           "tx_pending": self.st("tx_pending"), "tx_fast": self.st("tx_fast"), "tx_slow": self.st("tx_slow")}
    if sm is not None:
      # Loop2 applies full gain (rtz(0x400 slot, 10) = slot); hand it the gain-scaled slot so its lkas_output equals
      # rtz(G rtz(gain slot, 10), 10)
      out["slot"] = A.rtz(gain * slot, 10)
    return out


def _capture(base):
  class Cap(base):
    def fw_tick(self):
      self.pre = dict(self.mem.b)
      return super().fw_tick()
  return Cap


def slot_lim(cal, v_raw, g):
  """Independent bound (verify/redteam251/rtb.py slot_lim): slot of min(d_max, stock limit, A(v)) at G, +1."""
  ax = [cal.s32("spd_axis", i) for i in range(C.N_SPD)]
  tab = [cal.s32("auth_d", i) for i in range(C.N_SPD)]
  a = tab[-1]
  for i in range(C.N_SPD - 1):
    if v_raw < ax[i + 1]:
      a = max(tab[i], tab[i + 1])
      break
  d = min(cal.s32("d_max"), C.stock_limit(v_raw), a)
  if g <= 0:
    return 0
  return (d * ((1 << 24) // g) >> 14) + 1


class Loop(R.Loop2):
  """Loop2 unchanged except that it tolerates st() names the spec no longer has (none expected for 2.5.3)."""


def make_loop(member, v, img, syms, plant=None, ref_opts=None, **kw):
  pl = plant if plant is not None else F3.make(member, v)
  ref = EmuRef.factory(img, syms, **(ref_opts or {}))
  L = Loop(pl, v, cal_blob_of(img), ref_cls=ref, **kw)
  return L
