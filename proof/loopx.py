"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Proof-side wrapper around firmware/emu/loop.py (criteria 2.5.3 lead amendments L3 and L8). loop.py itself is imported
and run unchanged; this file only adds, from outside:

  --stackwatch OUT.npz   (L3) a passive copy of loop.py's own RAM write watch: every store to the stack bytes outside
                         the cave's window ([STK_LO, WIN_LO) and [ENTRY_SP, STK_HI)) is copied before loop.py reads or
                         clears the watch log, with the monitor-tick label (number of ramhash snapshots taken before
                         the store), whether it fell inside a seed window (SEED_CALL .. SEED_RET), the store PC, address,
                         size and value. Nothing loop.py sees or stores changes (checked by the evaluator: the run's
                         ramhash_stk must equal the proof run's).
  --m1 seed_torque_rx    (L8) the stop scenario of stop_go, but from stop0 to the end of the run a logged torque frame
                         after every 3 angle frames (to the end: a first run that stopped at go + 1 s seeded 20 ms
                         later, while the seed was still permitted), and every frame closer than ISO_S to the previous SENT frame dropped, so
                         each torque frame is alone in its tick and is actually received (no mailbox overrun).
  --m1 seed_gap_pre      (L8) the stop scenario of stop_go with every 0x243 frame dropped in
                         [--pre-gap-at - --pre-gap-s, --pre-gap-at]: a gap of 10+ ticks right before the would-be seed
                         tick (--pre-gap-at = stop_go_125's seed call time on this image).

  --specside OUT.pkl     (amendment A86, 8.6 refuse) for every call of the main spec reference (the first AngleRef
                         loop.py makes): the spec state block before fw_tick (which includes the previous call's
                         tx_send), the 36 stock inputs it was fed, the slot after fw_tick and the state block after
                         fw_tick. Passive: nothing loop.py computes or stores changes (the evaluator checks that the
                         run's log, TX and per-call inputs and slots equal the proof run's). The recorder of
                         proof/diag254_86.py, moved here so the suite produces it.
  --neg86-spec NAME      (amendment A86 negative control) the spec reference is proof/neg86.py's class NAME, the spec
                         half of the deliberately wrong cave/spec pair; used only for the neg86 runs.

usage (cwd firmware/emu): python3 -I ../../proof/loopx.py [--stackwatch OUT.npz] [--pre-gap-at T] [--pre-gap-s S]
                          [--specside OUT.pkl] [--neg86-spec NAME] -- <loop.py arguments>
"""
import argparse
import os
import sys

sys.path.insert(0, os.getcwd())
import numpy as np  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("--stackwatch", default=None)
ap.add_argument("--pre-gap-at", type=float, default=None)
ap.add_argument("--pre-gap-s", type=float, default=0.050)
ap.add_argument("--specside", default=None)
ap.add_argument("--neg86-spec", default=None)
k = sys.argv.index("--")
X = ap.parse_args(sys.argv[1:k])
sys.argv = ["loop.py"] + sys.argv[k + 1:]

import loop  # noqa: E402
import sh2a  # noqa: E402

ENTRY_SP = 0xFFF8BF78
STK_LO, STK_HI = 0xFFF8BE00, 0xFFF8BFC0
WIN_LO = ENTRY_SP - 304                       # criteria R2: D = 304
# revision 2.6.0 (criteria "spec revision 2.6.0" S3): from BUILD 0x0C the window depth is stack_window_26.json's D
import re as _re  # noqa: E402
_bid = _re.search(r"^BUILD_ID = (0x[0-9A-Fa-f]+|\d+)", open(os.path.join(os.environ["EPS_SPEC_DIR"], "consts.py")).read(), _re.M)
if _bid and int(_bid.group(1), 0) >= 0x0C:
  import json as _json  # noqa: E402
  # revision 2.6.4 (proof/criteria_264_restatement.md): CAL_VERSION 8 with the w_op FIR, the feed-forward clamp
  # (FF_CLAMP_AUTH) and the slew monitor (SLEW_MON) reads stack_window_264.json; 2.6.3, 2.6.2, 2.6.1 and 2.6.0 are
  # superseded and refused, as in suite.py
  _ct = open(os.path.join(os.environ["EPS_SPEC_DIR"], "consts.py")).read()
  _cv = _re.search(r"^CAL_VERSION = (\d+)", _ct, _re.M)
  # revision 2.8 (proof/criteria_28.md, owner-approved 2026-12-11): BUILD 0x10, CAL_VERSION 12, R_TRACK_FAULT 15 and
  # GATE_TOL16 36 read stack_window_28.json; as suite.py's R28
  _r28 = (int(_bid.group(1), 0) == 0x10 and _cv is not None and int(_cv.group(1)) == 12
          and _re.search(r"^R_TRACK_FAULT = 15\b", _ct, _re.M) and _re.search(r"^GATE_TOL16 = 36\b", _ct, _re.M))
  # revision 2.9 (proof/criteria_29.md): BUILD 0x11 with the 2.8 key plus REV29 reads stack_window_29.json
  _r29 = (int(_bid.group(1), 0) in (0x11, 0x12, 0x13, 0x14) and _cv is not None and int(_cv.group(1)) == 12
          and _re.search(r"^R_TRACK_FAULT = 15\b", _ct, _re.M) and _re.search(r"^GATE_TOL16 = 36\b", _ct, _re.M)
          and _re.search(r"^REV29 = True\b", _ct, _re.M))
  _r28 = _r28 or _r29
  if not _r28 and (not _cv or int(_cv.group(1)) != 8 or not _re.search(r"^WOP_FIR_W = ", _ct, _re.M)
      or not _re.search(r"^FF_CLAMP_AUTH = True", _ct, _re.M) or not _re.search(r"^SLEW_MON = True", _ct, _re.M)):
    raise SystemExit("build 12 means spec 2.6.4 (CAL_VERSION 8, the w_op FIR, FF_CLAMP_AUTH, SLEW_MON); 2.6.3, 2.6.2, "
                     "2.6.1 and 2.6.0 are superseded")
  _sw = _json.load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                      # revision 3.1: each build its own window (the V5 tree read the 2.9 file, D 372,
                                      # under BUILD 0x12 too, whose measured D is 376: stack_window_30.json)
                                      {0x14: "stack_window_32.json", 0x13: "stack_window_31.json", 0x12: "stack_window_30.json"}.get(int(_bid.group(1), 0), "stack_window_29.json")
                                      if _r29 else "stack_window_28.json" if _r28 else "stack_window_264.json")))
  assert _sw["entry_sp"] == hex(ENTRY_SP)
  WIN_LO = ENTRY_SP - _sw["depth"]
ISO_S = 0.0055                                # > one 4 ms tick plus jitter
NEW = ("seed_torque_rx", "seed_gap_pre")

# ---- L8: the two negative-seed scenarios -------------------------------------------------------------------------
_orig_stream = loop.m1_stream


def m1_stream(variant, t_switch):
  if variant not in NEW:
    return _orig_stream(variant, t_switch)
  base = _orig_stream("stop_go", t_switch)
  S = loop.SCEN
  st = {"last": None, "run": 0, "torque": 0, "dropped": 0}
  info = S.setdefault("loopx", {"variant": variant, "torque_sent": [], "dropped": 0})

  def fr(t, ctr):
    d = base(t, ctr)
    in_win = S.get("stop0") is not None and S["stop0"] <= t   # to the end of the run: every seed chance covered
    if variant == "seed_gap_pre":
      if X.pre_gap_at is not None and X.pre_gap_at - X.pre_gap_s <= t <= X.pre_gap_at:
        info["dropped"] += 1
        return None
      return d
    if not in_win:
      st["last"] = t
      return d
    if st["last"] is not None and t - st["last"] < ISO_S:
      info["dropped"] += 1                     # would share a tick with the previous frame: dropped
      return None
    st["last"] = t
    if st["run"] >= 3:
      st["run"] = 0
      info["torque_sent"].append(round(t, 4))
      return loop.LOG                          # the logged frame: stock's torque-mode LKAS frame
    st["run"] += 1
    return d
  return fr


loop.m1_stream = m1_stream

# ---- L3: passive copy of the RAM write watch ---------------------------------------------------------------------
H = {"tick": 0, "in_seed": False, "k": 0, "b": None}
ROWS = []


def grab(cpu):
  n = sh2a._l.sh2a_wwatch_n(cpu._p)
  if n > H["k"]:
    p = sh2a._l.sh2a_wwatch_ptr(cpu._p)
    a = np.ctypeslib.as_array(p, shape=(n * 4,)).reshape(n, 4)[H["k"]:n].astype(np.uint64)
    ad, sz = a[:, 1], a[:, 2]
    m = ((ad + sz > STK_LO) & (ad < WIN_LO)) | ((ad + sz > ENTRY_SP) & (ad < STK_HI))
    if m.any():
      pc = int(cpu.s.pc)
      ins = pc == loop.SEED_RET or (pc != loop.SEED_CALL and H["in_seed"])
      sel = a[m]
      ROWS.append(np.column_stack([np.full(len(sel), H["tick"], np.uint64), np.full(len(sel), int(ins), np.uint64),
                                   sel]))
  H["k"] = n
  pc = int(cpu.s.pc)
  if pc == loop.SEED_CALL:
    H["in_seed"] = True
  elif pc == loop.SEED_RET:
    H["in_seed"] = False


if X.stackwatch:
  _orig_setup = loop.replay.setup

  def setup(*a, **kw):
    r = _orig_setup(*a, **kw)
    C_ = type(r[0].cpu)
    ol, oc, ow = C_.wwatch_log, C_.wwatch_clear, C_.wwatch

    def wl(self):
      grab(self)
      return ol(self)

    def wc(self):
      grab(self)
      H["k"] = 0
      return oc(self)

    def ww(self, *a_, **k_):
      H["k"] = 0
      return ow(self, *a_, **k_)
    C_.wwatch_log, C_.wwatch_clear, C_.wwatch = wl, wc, ww
    H["b"] = r[0]
    return r
  loop.replay.setup = setup
  _fb = np.frombuffer

  class NP:                                      # loop.np proxy: frombuffer = one ramhash snapshot (monitor tick)
    def __getattr__(self, k_):
      return getattr(np, k_)

    @staticmethod
    def frombuffer(*a, **kw):
      grab(H["b"].cpu)
      H["tick"] += 1
      return _fb(*a, **kw)
  loop.np = NP()

# ---- A86: the spec half of the negative-control pair, and the per-call spec state recorder ------------------------
if X.neg86_spec:
  sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
  import neg86  # noqa: E402
  loop.A.AngleRef = neg86.spec_class(X.neg86_spec, loop.A)
SIDE, OWNER = [], []
if X.specside:
  _AR = loop.A.AngleRef
  _init, _fw = _AR.__init__, _AR.fw_tick

  def _ar_init(self, *a, **kw):
    _init(self, *a, **kw)
    OWNER.append(self)

  def _ar_fw(self, *a, **kw):
    if not OWNER or self is not OWNER[0]:
      return _fw(self, *a, **kw)
    m, C_, E_ = self.mem, loop.C, loop.E
    pre = m.rd_bytes(C_.STATE_BASE, C_.STATE_SIZE)
    inp = {addr: int.from_bytes(m.rd_bytes(addr, n), "big") for addr, n in E_.STOCK_INPUTS}
    out = _fw(self, *a, **kw)
    SIDE.append({"pre": pre, "inputs": inp, "slot": m.rd(C_.SLOT, "s16"), "post": m.rd_bytes(C_.STATE_BASE, C_.STATE_SIZE)})
    return out
  _AR.__init__, _AR.fw_tick = _ar_init, _ar_fw

try:
  loop.main()
finally:
  if X.specside:
    import pickle
    with open(X.specside + ".tmp", "wb") as f:
      pickle.dump({"rec": SIDE, "sizes": dict(loop.E.STOCK_INPUTS), "spec_class": X.neg86_spec or "AngleRef",
                   "state_size": loop.C.STATE_SIZE}, f)
    os.replace(X.specside + ".tmp", X.specside)
    print(f"specside: {len(SIDE)} reference calls recorded")
  if X.stackwatch and H["b"] is not None:
    rows = np.concatenate(ROWS) if ROWS else np.zeros((0, 6), np.uint64)
    tmp = X.stackwatch + ".tmp.npz"
    np.savez_compressed(tmp, rows=rows.astype(np.uint32), snapshots=np.array([H["tick"]]),
                        ranges=np.array([STK_LO, WIN_LO, ENTRY_SP, STK_HI], np.uint64))
    os.replace(tmp, X.stackwatch)
    print(f"stackwatch rows {len(rows)} snapshots {H['tick']}")
