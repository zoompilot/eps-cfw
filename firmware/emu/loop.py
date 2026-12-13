"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

WP6 proof 3: the test image (stock + cave + cal_first_drive) inside the whole emulated firmware, replaying a logged
drive (emulator worktree replay.py, Mazda target, from segment 0 so the start-up rules run).

usage: python3 loop.py IMG OUT.pkl [--seg PKL] [--dur S] [--free-cave] [--m1 VARIANT] [--switch-after S]

Recorded per run (on_stop at 0x1D200 / 0x4BB00 / 0x4A43A / 0x49048):
  - the 17-column output-stage log row at the monitor entry 0x1D200 (WP1 probe format) and every CAN TX frame;
  - callee-saved registers at lkas_output entry 0x4A43A (r8-r15, GBR, PR, MACH, MACL) and on return to 0x49048;
  - at every cave entry, the stock inputs the cave reads (every address of struct tick_in, read from emulator RAM);
    the cave's RAM stores between entry and the tail jump (write watch, with PC), so stray writes are seen;
  - after every cave call, the spec (AngleRef.fw_tick on a Mem holding those captured inputs and the spec's own
    state block, seeded once from the emulator's block at the first entry) is run and compared: the 0x300-byte state
    block, the slot, the fade pair, the set of stock addresses written, tx_pending/tx_fast/tx_slow;
  - the 0x6B2/0x6B3 frames actually transmitted (mailbox 0x35/0x36) are matched, in order, against the spec's.
--m1 replaces every logged 0x243 frame from (state 6 + switch-after) on with M1 frames built by the spec's
angle_frame(): STANDBY for 0.6 s, then DRIVE with a +-3 deg 0.4 Hz target sine; VARIANT names a deliberately bad
stream started 3 s into DRIVE (inertness sweep): good | bad_checksum | repeat_ctr | wrong_marker | reserved_bits |
pc_poison | mode_invalid | req_nonzero.
"""
import argparse
import collections
import numpy as np
import ctypes
import hashlib
import math
import os
import pickle
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import cavemu as E  # noqa: E402
from cavemu import A, C  # noqa: E402
import replay  # noqa: E402  (emulator worktree, on sys.path via cavemu)
from replay import F  # noqa: E402
import periph  # noqa: E402
import engage_seed as ES  # noqa: E402  (spec dir, via cavemu)
HK = np.random.default_rng(0x25).integers(1, 1 << 63, size=8, dtype=np.uint64) | np.uint64(1)

# Inputs that are not in this repository (README "Inputs"): your own stock image, its SRAM seed and data-flash image,
# and recorded drive segments for the replay (EPS_DRIVES_DIR/279.pkl, cx5_0.pkl, 29a.pkl).
STOCK_IMAGE = os.environ.get("EPS_STOCK_IMAGE", "")
SRAM = os.environ.get("EPS_STOCK_SRAM", "")
EEPROM = os.environ.get("EPS_STOCK_EEPROM", "")
DRIVES = os.environ.get("EPS_DRIVES_DIR", "")
OUT_ENTRY, MON, CAVE, RET = 0x4A43A, 0x1D200, 0x4BB00, 0x49048
CAVE_LO, CAVE_HI = 0x4BAB1, 0x50000
STATE = range(C.STATE_BASE, C.STATE_BASE + C.STATE_SIZE)
TXB = set(range(0xFFF8AB20, 0xFFF8AB30))
CAN_TX_LO, CAN_TX_HI = 0x38AA4, 0x38D30      # can_transmit + its copy routine 0x38C24 [read]
# LKAS state 6 first seen (stock probe of the same drive; re-checked by every stock run, analyze21.py)
STATE6_T = {"279": 36.496, "cx5_0": 19.668}   # seg_0000029a never reaches state 6
STANDBY_S, BAD_AFTER_S = 0.6, 3.0
SILENCE_S = 2.0               # gap_silence: no 0x243 at all for this long, then STANDBY, then DRIVE again
OVERRIDE_S, OVERRIDE_CNT = 2.0, -80.0  # override_torque: logged driver torque - 80 counts (0x240 byte 0 units) for 2 s
SPIN_RATE, SPIN_AMP, SPIN_N = 1000.0, 250.0, 3   # spin_*: +-1000 deg/s triangles to +250 deg, 3 times (1.5 s)
LOG = "LOG"                   # m1 stream: keep the logged frame
TX_PEND_BUSY = {2: 0xFFF8A966, 1: 0xFFF8A968}   # can_transmit's pending halfwords (-1 = mailbox free) [read]
WAIT0, WAIT1 = 0x3C540, 0x3C544   # main loop: bsr to the pacing busy-wait 0x3C54A, and its return [read]
PRED_DONE = 0x48B0C           # lkas_step: r9 = 1 here means "skip the output path this tick" (0x48AEC-0x48B0A) [read]
LK_SM, LK_FLAGS = 0x4AE6E, 0xFFF85C85   # LKAS state machine entry; the flag byte it copies to +10 first [read]
EXIT_BIT, EXIT_TICKS = 0x02, 50        # exit_inject: flag bit 1 (state 6 -> 3, C21 = 0) held for 50 ticks;
                                       # *_hard: bit 3 (state 6 -> 7, C21 = 2), the hard-fault class (0x4B84E)
GAP_TICKS = 50                # gap_inject_*: 50 ticks (200 ms) with the output path skipped, then normal again
BUSY_MARK = 0x7E7E            # injected "busy" value, distinct from a handle number the API would store on accept
# revision 2.2, reason 11 through the stock speed path: 0x202 ENGINE_DATA feeds the EPS speed buffer 0xFFF8ABE4..7
# (byte 1 & 3 = the status 0xFFF8A152, bytes 2-3 = the raw speed 0xFFF8A05E) [read 0x22602, 0x3D1A2, 0x3D1D0;
# emulated: speed_src below]. speed_status: byte 1 low bits cleared (status 0) on every 0x202 for SPD_WIN;
# speed_silence: no 0x202 at all for SPD_WIN. Both from t_bad, with M1 DRIVE frames throughout.
# _long variants: 1.5 s, past the 250-call substitute (stock then leaves state 6 itself); the others 0.5 s.
SPD_ID = 0x202
# speed_silence (0.5 s) dropped in revision 2.4: in proof 3 of 2.3 it never reached reason 11 on either drive (stock
# keeps the last speed status through a 0.5 s 0x202 silence, so the cave keeps steering [emulated, proof3_23.json]).
# speed_silence_long stays: it reaches SPEED_INVALID on one call before stock itself inhibits, which is the silence
# behaviour to keep watching. Reason 11 proper is exercised by the speed_status variants.
SPD_WIN = {"speed_status": 0.5, "speed_status_long": 1.5, "speed_silence_long": 1.5}
SPD_WORDS = (0xFFF8A168, 0xFFF8A152, 0xFFF8A13A, 0xFFF8A13E, 0xFFF8A14C, 0xFFF8A1A0, 0xFFF8A05E, 0xFFF8AD4C)
TICK_IN_SIZE = E.TICK_IN_SIZE  # sizeof(struct tick_in) (cave.h _Static_assert; 84 at revision 2.5)
# ---- revision 2.5: the engage-seed entry (gen/entries.py "seed") ----
SEED_CALL, SEED_RET, STUB = 0x48B3A, 0x48B3C, 0x4B734   # jsr/n @r11 in lkas_step, its return, the stock callee [read]
PATHB_PC = 0x27458            # task 0x27440: T = bit 3 of 0xFFF8A484 here; T = 0 takes path B (lkas_step not called) [read]
SEEDB = range(C.SEED_BASE, C.SEED_BASE + C.SEED_SIZE)
DEB = (C.DEB_CTR, C.DEB_CTR + 1)
STOP_V0 = 1500                # stop scenarios: 15 km/h (0x202 bytes 2-3, 0.01 km/h) held 0.5 s, then the stop
STOP_DECEL_S = 1.5            # 15 -> 0 km/h in 1.5 s
STOP_ACC = 360.0              # pull-away 1 m/s^2 = 3.6 km/h/s = 360 raw/s, up to STOP_V0
SCEN = {}                     # scenario times (virtual s), set by main() before the frames are built


def m1_stream(variant, t_switch):
  """A function (t_virt_s, ctr) -> 8 bytes for the 0x243 frame at that time."""
  def fr(t, ctr):
    if variant in ("torque_gap", "torque_override", "spin_log", "torque_exit_inject", "torque_exit_inject_hard"):   # logged frames throughout (stock's own LKAS torque)
      return LOG
    dt = t - t_switch
    if variant in ("torque_stop", "torque_flap"):      # revision 2.5: stock frames through a stop / creep
      return LOG
    if variant in ("stop_go", "r157", "seed_torque_mix", "seed_sparse", "seed_permit_flip", "seed_conditions",
                   "seed_block_flip", "seed_pathb"):
      # revision 2.5: STANDBY 0.6 s, DRIVE (target sine) until the stop starts, STANDBY through the stop and until
      # 1 s into the pull-away (openpilot holding STANDBY while stopped), then DRIVE again
      if dt < STANDBY_S:
        return A.angle_frame(ctr, C.MODE_STANDBY, 0)
      tg = int(round(30 * math.sin(2 * math.pi * 0.4 * (dt - STANDBY_S))))
      if SCEN["stop0"] <= t < SCEN["go"] + 1.0:
        k = SCEN.setdefault("_k", [0])
        k[0] += 1
        if variant == "seed_torque_mix" and k[0] % 4 == 0:
          return LOG                     # a torque frame every 4th frame: never 5 angle frames in a row
        if variant == "seed_sparse" and SCEN["stand0"] <= t and k[0] % 3:
          return None                    # 2 of 3 frames dropped: 9+ ticks without a frame
        return A.angle_frame(ctr, C.MODE_STANDBY, 0)
      return A.angle_frame(ctr, C.MODE_DRIVE, tg)
    if variant in ("flap", "first_engage"):
      if dt < STANDBY_S:
        return A.angle_frame(ctr, C.MODE_STANDBY, 0)
      return A.angle_frame(ctr, C.MODE_DRIVE, int(round(30 * math.sin(2 * math.pi * 0.4 * (dt - STANDBY_S)))))
    if variant == "torque_silence":      # logged frames, then the camera goes silent at t_bad (stock exits state 6)
      return LOG if dt < STANDBY_S + BAD_AFTER_S else None
    if dt < STANDBY_S:
      return A.angle_frame(ctr, C.MODE_STANDBY, 0)
    tgt = int(round(30 * math.sin(2 * math.pi * 0.4 * (dt - STANDBY_S))))
    if variant in ("good", "refuse", "override_torque", "spin_m1", "exit_inject", "exit_inject_hard", "inject",
                   "pathb", "slow") or variant in SPD_WIN or dt < STANDBY_S + BAD_AFTER_S:
      return A.angle_frame(ctr, C.MODE_DRIVE, tgt)
    if variant in ("gap_inject_predicted", "gap_inject_unpredicted"):
      # DRIVE goes on through the injected gap (the cave must not resume on it), then a fresh STANDBY 0.5-1.1 s after
      # the gap start and DRIVE again
      d2 = dt - STANDBY_S - BAD_AFTER_S
      if 0.5 <= d2 < 0.5 + STANDBY_S:
        return A.angle_frame(ctr, C.MODE_STANDBY, 0)
      return A.angle_frame(ctr, C.MODE_DRIVE, tgt)
    if variant == "back_to_torque":
      return LOG
    if variant == "gap_silence":
      d2 = dt - STANDBY_S - BAD_AFTER_S
      if d2 < SILENCE_S:
        return None
      if d2 < SILENCE_S + STANDBY_S:
        return A.angle_frame(ctr, C.MODE_STANDBY, 0)
      tgt = int(round(30 * math.sin(2 * math.pi * 0.4 * (d2 - SILENCE_S - STANDBY_S))))
      return A.angle_frame(ctr, C.MODE_DRIVE, tgt)
    if variant == "bad_checksum":
      good = A.angle_frame(ctr, C.MODE_DRIVE, tgt)
      return A.angle_frame(ctr, C.MODE_DRIVE, tgt, chk=(good[7] ^ 0x5A))
    if variant == "repeat_ctr":
      return A.angle_frame(7, C.MODE_DRIVE, tgt)
    if variant == "wrong_marker":
      return A.angle_frame(ctr, C.MODE_DRIVE, tgt, marker=C.MARKER ^ 0x01)
    if variant == "reserved_bits":
      return A.angle_frame(ctr, C.MODE_DRIVE, tgt, reserved=0x4)
    if variant == "pc_poison":
      return A.angle_frame(ctr, C.MODE_DRIVE, tgt, pc=0x01)
    if variant == "mode_invalid":
      return A.angle_frame(ctr, 0, tgt)
    if variant == "req_nonzero":
      return A.angle_frame(ctr, C.MODE_DRIVE, tgt, req=C.REQ_ZERO + 0x10)
    raise KeyError(variant)
  return fr


def install_m1(variant, t_switch):
  orig = replay.fill_capture_gaps
  info = {"replaced": 0, "first_ctr": None}

  def wrapped(frames, *a, **kw):
    frames, holes = orig(frames, *a, **kw)
    gen = m1_stream(variant, t_switch)
    out, ctr = [], None
    t_bad_ = t_switch + STANDBY_S + BAD_AFTER_S
    for f in frames:
      t, addr = f[0], f[1]
      if addr == SPD_ID and SCEN.get("speed") is not None:
        v = SCEN["speed"](t / F)
        if v is not None:                # revision 2.5 stop / creep scenarios: the raw speed (bytes 2-3) replaced
          dd = bytearray(f[4])
          dd[2], dd[3] = (int(v) >> 8) & 0xFF, int(v) & 0xFF
          f = (t, addr, f[2], f[3], bytes(dd), f[5])
          info["spd_set"] = info.get("spd_set", 0) + 1
      if addr == SPD_ID and variant in SPD_WIN and t_bad_ * F <= t < (t_bad_ + SPD_WIN[variant]) * F:
        if variant.startswith("speed_silence"):
          info["spd_dropped"] = info.get("spd_dropped", 0) + 1
          continue
        dd = bytearray(f[4])
        dd[1] &= 0xFC
        f = (t, addr, f[2], f[3], bytes(dd), f[5])
        info["spd_modified"] = info.get("spd_modified", 0) + 1
      if addr == 0x243 and t >= t_switch * F:
        if ctr is None:
          ctr = ((f[4][0] >> 4) + 1) & 0xF
          info["first_ctr"] = ctr
        data = gen(t / F, ctr)
        if data is None:                 # dropped: the camera is silent (gap_silence)
          info["dropped"] = info.get("dropped", 0) + 1
          continue
        if data is LOG:                  # logged torque frame kept (back_to_torque)
          info["logged_kept"] = info.get("logged_kept", 0) + 1
          out.append(f)
          continue
        ctr = (ctr + 1) & 0xF
        f = (t, addr, f[2], f[3], bytes(data), "m1")
        info["replaced"] += 1
      out.append(f)
    return out, holes
  replay.fill_capture_gaps = wrapped
  if variant in ("spin_log", "spin_m1"):
    # the driver spins the wheel by hand: from t_bad the logged angle gets a triangle of SPIN_RATE deg/s, out to
    # +SPIN_AMP deg and back to the logged angle (SPIN_N times), then the log again
    orig_ss2 = replay.mazda_sensor_series
    t_bad2 = t_switch + STANDBY_S + BAD_AFTER_S

    def ss2(d, smooth=True):
      import sensors
      angle, torque = orig_ss2(d, smooth)
      tl0 = replay.TimeMap(0.0, 1.0).log(t_bad2)
      half = SPIN_AMP / SPIN_RATE
      tl1 = tl0 + 2 * half * SPIN_N

      def off(t):
        if not tl0 <= t < tl1:
          return 0.0
        ph = (t - tl0) % (2 * half)
        return SPIN_RATE * (ph if ph < half else 2 * half - ph)
      grid = [tl0 + k * 0.002 for k in range(int((tl1 - tl0) / 0.002) + 1)]
      pts = [(t, v) for t, v in zip(angle.ts, angle.vs) if not tl0 <= t < tl1]
      pts += [(t, angle.at(t) + off(t)) for t in grid]
      pts.sort()
      info["spin_window_virtual_s"] = (t_bad2, t_bad2 + (tl1 - tl0), SPIN_RATE, SPIN_AMP, SPIN_N)
      return sensors.Series(*zip(*pts)), torque
    replay.mazda_sensor_series = ss2
  if SCEN.get("tq156") is not None:
    # revision 2.6.0 behaviour runs (from control/r8_trial): route 156's logged driver torque replaces the drive's torque series from t_bad on, sample for sample
    orig_ss3 = replay.mazda_sensor_series
    t_bad3 = t_switch + STANDBY_S + BAD_AFTER_S

    def ss3(d, smooth=True):
      import sensors
      angle, torque = orig_ss3(d, smooth)
      a_, b_, tt_, tv_ = SCEN["tq156"]
      tl0 = replay.TimeMap(0.0, 1.0).log(t_bad3)
      tl1 = tl0 + (b_ - a_)
      pts = [(t, v) for t, v in zip(torque.ts, torque.vs) if not tl0 <= t < tl1]
      pts += [(tl0 + (t - a_), float(v)) for t, v in zip(tt_, tv_)]
      pts.sort()
      info["tq156_window_virtual_s"] = (t_bad3, t_bad3 + (b_ - a_), a_, b_, len(tt_))
      return angle, sensors.Series(*zip(*pts))
    replay.mazda_sensor_series = ss3
  if variant in ("override_torque", "torque_override"):
    # the driver grabs the wheel: the logged torque series gets +OVERRIDE_CNT counts for OVERRIDE_S, from t_bad
    # (time base: the series is in log time; replay maps virtual time to log time, the window is set in log time
    # from the drive's state-6 time, so it is approximate to a few ms)
    orig_ss = replay.mazda_sensor_series
    t_bad = t_switch + STANDBY_S + BAD_AFTER_S

    def ss(d, smooth=True):
      import sensors
      angle, torque = orig_ss(d, smooth)
      tl0 = replay.TimeMap(0.0, 1.0).log(t_bad)      # loop.py runs --start 0 --boot 1.0: log = virtual - 1 s
      tl1 = tl0 + OVERRIDE_S
      pts = [(t, v + (OVERRIDE_CNT if tl0 <= t < tl1 else 0.0)) for t, v in zip(torque.ts, torque.vs)]
      pts += [(tl0, torque.at(tl0) + OVERRIDE_CNT), (tl1, torque.at(tl1))]   # sharp edges at the window ends
      pts.sort()
      info["override_window_virtual_s"] = (t_bad, t_bad + OVERRIDE_S)
      return angle, sensors.Series(*zip(*pts))
    replay.mazda_sensor_series = ss
  return info


def main():
  ap = argparse.ArgumentParser()
  ap.add_argument("img"); ap.add_argument("out")
  ap.add_argument("--seg", default=os.path.join(DRIVES, "279.pkl"))
  ap.add_argument("--dur", type=float, default=60)
  ap.add_argument("--free-cave", action="store_true")
  ap.add_argument("--m1", default=None)
  ap.add_argument("--switch-after", type=float, default=1.0)
  ap.add_argument("--cal", default="cal_first_drive", help="calibration in the image (for the spec side)")
  ap.add_argument("--no-spec", action="store_true", help="stock image: no cave, nothing to compare")
  ap.add_argument("--build", default=os.path.join(E.FW, "out", "cave"), help="build dir of the cave in IMG (symbols)")
  ap.add_argument("--slow", type=int, default=0, help="STRESS: every instruction costs cyc*(1+SLOW/1024) from boot on "
                  "(sh2a_core.c, the stress_run.py mechanism): 1075 = 205 %% load, 1331 = 230 %%")
  ap.add_argument("--burn", default=None, help="STRESS: LO,HI,CYC extra cycles per instruction in [LO,HI) (hex ok)")
  # revision 2.5
  ap.add_argument("--stand", type=float, default=None, help="stop scenario: standstill seconds (0x202 speed replaced)")
  ap.add_argument("--flap", action="store_true", help="creep at 3 km/h with 5 dips to 0.2 km/h 1 s apart (0x202)")
  ap.add_argument("--inject", default=None, help="one-shot injections from t_bad: state_flip | cal_flip_range | "
                  "cal_flip_table | cal_flip_seed_n | cal_extreme | gap_n1 | gap_n5 | gap_n250")
  ap.add_argument("--pathb", type=int, default=0, help="path B (lkas_step not called) for N passes from t_bad / the stop")
  ap.add_argument("--slow-ms", default=None, help="stretch the passes to MS (comma list, 100 passes each) from t_bad")
  ap.add_argument("--switch-at", type=float, default=None, help="absolute virtual time of the M1 switch (first_engage)")
  ap.add_argument("--gap-ticks", type=int, default=0, help="gap_inject_*: passes with the output path skipped")
  ap.add_argument("--ramhash", action="store_true", help="per monitor tick: a hash of every 64-byte RAM line")
  # revision 2.6.0 behaviour runs (from control/r8_trial): the route-157 stop and the route-156 driver-torque override
  ap.add_argument("--r157", default=None, help="rlog pickle; with --m1 r157 the 0x202 speed of the log's stop replaces "
                  "the drive's (log 366.5..381.5 s mapped to virtual 40.0 s)")
  ap.add_argument("--r157-v0", type=float, default=40.0, help="virtual time of log 366.5 s")
  ap.add_argument("--tq156", default=None, help="T0,T1: route-156 logged driver torque over log [T0, T1] s from t_bad")
  ap.add_argument("--r156", default=None, help="rlog pickle of route 156 (needed with --tq156)")
  ap.add_argument("--loopw", action="store_true", help="record the loop words of the cave's state block per call "
                  "(on with --tq156; off by default, so older runs keep their record layout)")
  ap.add_argument("--refuse-mark", choices=("own", "other"), default="own",
                  help="--m1 refuse (revision 2.5.4): the busy mailbox's pending halfword holds its own handle (the "
                       "previous frame still in it: the 0x6B2 hand-back case) or BUSY_MARK (refused, not ours)")
  x = ap.parse_args()
  if x.r157:
    import pickle as _pk
    _D = _pk.load(open(x.r157, "rb"))
    _t0 = _D["carState"]["t"][0]
    _et = np.asarray(_D["ENGINE_DATA_0"]["t"]) - _t0
    _ev = np.round(np.asarray(_D["ENGINE_DATA_0"]["SPEED"]) * 100).astype(int)
    _off = x.r157_v0 - 366.5
    SCEN.update(stop0=368.474 + _off, stand0=368.698 + _off, go=378.868 + _off, r157_off=_off)

    def spd_r(t, et=_et, ev=_ev, off=_off):
      tl = t - off
      if tl < 366.5 or tl > 381.5:
        return None
      i = int(np.searchsorted(et, tl, side="right")) - 1
      return int(ev[max(i, 0)])
    SCEN["speed"] = spd_r
  if x.loopw or x.tq156:   # only then (a run without it keeps the 2.5.x record layout, scen included)
    SCEN["loopw"] = True
  if x.tq156:
    import pickle as _pk
    if not x.r156:
      ap.error("--tq156 needs --r156")
    _D = _pk.load(open(x.r156, "rb"))
    _t0 = _D["carState"]["t"][0]
    _a, _b = (float(v) for v in x.tq156.split(","))
    _tt = np.asarray(_D["STEER_TORQUE_0"]["t"]) - _t0
    _tv = np.asarray(_D["STEER_TORQUE_0"]["STEER_TORQUE_SENSOR"], float)
    _m = (_tt >= _a) & (_tt <= _b)
    SCEN["tq156"] = (_a, _b, _tt[_m], _tv[_m])
  img = open(x.img, "rb").read()
  img_sha = hashlib.sha256(img).hexdigest()
  seg = os.path.basename(x.seg).replace(".pkl", "")
  m1 = None
  t_switch = (x.switch_at if x.switch_at is not None else STATE6_T.get(seg, 0) + x.switch_after) if x.m1 else None
  if x.stand is not None:                # revision 2.5 stop scenario times
    st0 = (t_switch if t_switch is not None else STATE6_T.get(seg, 0) + x.switch_after) + STANDBY_S + 1.5
    SCEN.update(stop0=st0, stand0=st0 + STOP_DECEL_S, go=st0 + STOP_DECEL_S + x.stand)

    def spd(t, S=SCEN):
      if t < S["stop0"] - 0.5:
        return None
      if t < S["stop0"]:
        return STOP_V0
      if t < S["stand0"]:
        return STOP_V0 * (S["stand0"] - t) / STOP_DECEL_S
      if t < S["go"]:
        return 0
      return min(STOP_V0, STOP_ACC * (t - S["go"]))
    SCEN["speed"] = spd
  if x.flap:
    f0 = (t_switch if t_switch is not None else STATE6_T.get(seg, 0) + x.switch_after) + STANDBY_S + 1.0
    SCEN.update(flap0=f0)

    def spd_f(t, f0=f0):
      if t < f0 - 0.5:
        return None
      if t < f0:
        return 300
      k, ph = int((t - f0) // 1.0), (t - f0) % 1.0
      if k >= 5:
        return 300
      if ph < 0.2:
        return 300 - 280 * ph / 0.2
      if ph < 0.24:
        return 20
      if ph < 0.44:
        return 20 + 280 * (ph - 0.24) / 0.2
      return 300
    SCEN["speed"] = spd_f
  if x.m1:
    m1 = install_m1(x.m1, t_switch)
  elif SCEN.get("speed") is not None:
    m1 = install_m1("torque_stop", 0.0)  # logged frames throughout, only the 0x202 speed replaced
  a = replay.make_parser().parse_args([x.seg, "--target", "mazda-cx5", "--img", x.img, "--sram-init",
                                       SRAM, "--eeprom", EEPROM, "--start", "0",
                                       "--dur", str(x.dur)])
  # the instruction after snapshot() returns inside angle_tick: struct tick_in is then complete at r15
  SNAP = None
  if not x.no_spec:
    blk = open(os.path.join(x.build, "cave.dis")).read().split("<_angle_tick>:")[1].split("\n\n")[0]
    jsr = [int(ln.split(":")[0], 16) for ln in blk.split("\n") if "\tjsr\t" in ln][0]
    SNAP = jsr + 4
  inject = x.m1 in ("gap_inject_predicted", "gap_inject_unpredicted", "torque_gap")
  exit_inj = x.m1 in ("exit_inject", "torque_exit_inject", "exit_inject_hard", "torque_exit_inject_hard")
  exit_bit = 0x08 if x.m1 and x.m1.endswith("_hard") else EXIT_BIT
  t_bad = (t_switch + STANDBY_S + BAD_AFTER_S) if x.m1 else None
  SEED_TICK = E.syms_of(x.build)["_seed_tick"] if not x.no_spec else None
  b, m, can, tx, sens, d = replay.setup(a, [OUT_ENTRY, MON, CAVE, RET, WAIT0, WAIT1, SEED_CALL, SEED_RET, STUB,
                                            PATHB_PC] + ([SNAP] if SNAP else []) + ([SEED_TICK] if SEED_TICK else [])
                                        + ([PRED_DONE] if inject else []) + ([LK_SM] if exit_inj else []))
  cpu = b.cpu
  burn = tuple(int(v, 0) for v in x.burn.split(",")) if x.burn else (0, 0, 0)
  if x.slow or x.burn:
    cpu.set_stress(x.slow, *burn)
  cpu.sp_track(1)
  if x.free_cave:
    cpu.set_free(0, 0x4BB00, 0x50000)
  cov = cpu.cov_on(0x50000)
  cpu.wwatch(E.RAM0, E.RAM0 + E.RAMN, 1 << 15)
  rd = cpu.read

  def s16(ad):
    v = rd(ad, 2); return v - 65536 if v >= 32768 else v

  def s32(ad):
    v = rd(ad, 4); return v - (1 << 32) if v >= 1 << 31 else v

  def rbytes(ad, n):
    return bytes(rd(ad + i, 1) for i in range(n))

  cal_blob = bytes(img[C.CAL_ADDR:C.CAL_ADDR + C.CAL_LENGTH])
  ref = None if x.no_spec else A.AngleRef(cal_blob=cal_blob)
  # independent width check (review item 4): a second AngleRef fed straight from emulator RAM, each input read with
  # the store width the STOCK writers use (stock_widths.py, from the listing), at the same instant as the snapshot
  import stock_widths as SW
  width_check = bool(SW.LISTING and SW.DATAREFS)   # needs your own disassembly (EPS_LISTING, EPS_DATAREFS)
  if not width_check:
    print("width check skipped: EPS_LISTING / EPS_DATAREFS not set", file=sys.stderr)
  SWT = (SW.stock_widths([a_ for a_, k_ in A.SNAPSHOT]) if width_check
         else {a_: {"sizes": []} for a_, k_ in A.SNAPSHOT})
  SWT_OWN = sorted(hex(a_) for a_, k_ in A.SNAPSHOT if not SWT[a_]["sizes"])   # revision 2.5: no stock writer
  ref2 = None if (x.no_spec or not width_check) else A.AngleRef(cal_blob=cal_blob)
  wchk = {"no_stock_writer": SWT_OWN, "ticks": 0, "ref2_mismatch": 0, "first": None, "snap_vs_ram_differ": 0, "topbit": collections.Counter(),
          "over_byte": collections.Counter(), "negative_s16": collections.Counter()}
  log, regs_in, regs_ret, calls, ext, spd = [], [], [], [], [], []
  t_drive = (t_switch + STANDBY_S) if x.m1 else None

  def refuse_now(k):
    """--m1 refuse: hold a mailbox busy across this cave call (pattern per 250 calls after DRIVE starts)."""
    j = k % 250
    if j < 6:
      return (2,)
    if 80 <= j < 86:
      return (1,)
    if 160 <= j < 166:
      return (2, 1)
    return ()
  st = {"t6": None, "tick6": None, "pending": None, "mismatch": 0, "first_mismatch": None, "stray": [],
        "wwatch_overflow": 0, "cave_cycles": [], "cave_steps": [], "api_writes": set(), "min_sp": 0, "isr_changed": []}

  passes = []          # (t of WAIT0, busy-wait slack s) per main-loop pass
  wst = {}
  # ---- revision 2.5: seed entry tracing, attribution, injections ----
  seed_ref = None if ref is None else ES.EngageSeed(ref)
  SST = {"cur": None, "calls": [], "mismatch": 0, "first_mismatch": None, "contract_bad": [], "stray": [],
         "seeds": [], "stub_stack": collections.Counter(), "stack": 0, "cycles": [], "cycles_excl": [],
         "attr": collections.Counter(), "seeded_spec_block": False, "flips": [], "mach_macl_changed": 0,
         "stub_calls_per_pass": collections.Counter(), "pathb": 0, "slow": [], "ramhash": [], "inj": []}
  flash = b.cpu._bufs[0]                 # the image region (readonly to the CPU; the harness flips calibration bits)

  def classify(ad, r15):
    if ad in STATE:
      return "main_state"
    if ad in SEEDB:
      return "seed_block"
    if ad in DEB:
      return "deb_ctr"
    if ad in TXB:
      return "tx_buffers"
    if ad == C.SLOT or ad == C.SLOT + 1:
      return "slot"
    if C.FADE_GAIN <= ad < C.FADE_GAIN + 2 or C.FADE_INTEG <= ad < C.FADE_INTEG + 4:
      return "fade_pair"
    if r15 - 0x800 <= ad < r15:
      return "stack"
    return "OTHER"

  def both_xor(addr, n, xv, what):
    """Flip bits in emulator RAM and in the spec's Mem (state or seed block), same value on both sides."""
    v = rd(addr, n) ^ xv
    cpu.write(addr, n, v)
    if ref is not None:
      ref.mem.wr_bytes(addr, v.to_bytes(n, "big"))
    SST["flips"].append((round(bb_now(), 4), what, hex(addr), n, xv))

  def cal_set(off, data, what):
    for i, bv in enumerate(data):
      flash[C.CAL_ADDR + off + i] = bv
      if ref is not None:
        ref.cal.blob[off + i] = bv
        ref2.cal.blob[off + i] = bv
    SST["flips"].append((round(bb_now(), 4), what, hex(C.CAL_ADDR + off), data.hex()))

  def bb_now():
    return b.m.now() / F

  def speculate(r14):
    """Would the routine seed on this call? (the spec on a copy of its Mem, the stock words as now in RAM)"""
    class R:
      pass
    r_ = R()
    r_.mem = A.Mem()
    r_.mem.b = dict(ref.mem.b)
    r_.cal = ref.cal
    for a_, k_ in ES.SEED_SNAPSHOT:
      if not C.STATE_BASE <= a_ < C.STATE_BASE + C.STATE_SIZE:
        r_.mem.wr_bytes(a_, rbytes(a_, A.SIZE[k_]))
    es = ES.EngageSeed(r_)
    return es.tick(r14)["why"]

  def on_stop(bb, pc):
    s = bb.cpu.s
    t = bb.m.now() / F
    if pc == SEED_CALL:
      SST["cur"] = {"t": t, "tick": len(log), "regs": tuple(s.r[8:16]), "gbr": s.gbr, "mach": s.mach, "macl": s.macl,
                    "cy": s.cycles, "r14": s.r[14], "stub": [], "r15": s.r[15], "restore": []}
      cpu.wwatch_clear()
      # injections that act just before the routine's call
      if x.m1 == "seed_block_flip" and SCEN.get("stand0") and SCEN["stand0"] + 0.1 <= t and len(SST["inj"]) < 4:
        k_ = len(SST["inj"])
        if t >= SCEN["stand0"] + 0.1 * (k_ + 1):
          off = (C.SEED_FIELDS["magic"][0], C.SEED_FIELDS["stop"][0], C.SEED_FIELDS["good"][0],
                 C.SEED_FIELDS["count"][0])[k_]
          both_xor(C.SEED_BASE + off, 1, 1 << (k_ + 1), f"seed_block +{off:#x}")
          SST["inj"].append((t, "seed_block", off))
          cpu.wwatch_clear()                         # the harness's flip is not one of the routine's stores
      return True
    if pc == STUB and SST["cur"] is not None:
      SST["cur"]["stub"].append((s.r[11], s.r[14], s.r[15], s.pr, s.cycles))
      return True
    if SEED_TICK is not None and pc == SEED_TICK and SST["cur"] is not None:
      cur = SST["cur"]
      cur["cy_tick"] = s.cycles
      r14v = s.r[4] & 0xFFFF
      r14v = r14v - 0x10000 if r14v >= 0x8000 else r14v
      cur["r14_arg"] = r14v
      if seed_ref is not None:
        if not SST["seeded_spec_block"]:           # seed the spec's copy of the block once, as the main block
          ref.mem.wr_bytes(C.SEED_BASE, rbytes(C.SEED_BASE, C.SEED_SIZE))
          SST["seeded_spec_block"] = True
        if x.m1 in ("seed_permit_flip", "seed_conditions") and SCEN.get("go") and t >= SCEN["stand0"]:
          done = {w for _, w in SST["inj"]}
          n_w0 = len(cpu.wwatch_log())               # the harness's own stores below are not the routine's
          if speculate(r14v) == "seed":
            if x.m1 == "seed_permit_flip" and "permit" not in done:
              both_xor(C.STATE_BASE + C.STATE_FIELDS["permit"][0], 2, 1 << 3, "permit")
              SST["inj"].append((t, "permit"))
            elif x.m1 == "seed_conditions":
              for what, addr in (("f211", C.F211[1]), ("speed_bad", C.SPEED_BAD)):
                if what not in done:
                  old = rd(addr, 1)
                  cpu.write(addr, 1, old | 0x01)       # read flip: restored when the routine returns
                  cur["restore"].append((addr, old))
                  SST["inj"].append((t, what))
                  break
          cur["harness_w"] = (n_w0, len(cpu.wwatch_log()))
        for a_, k_ in ES.SEED_SNAPSHOT:                # the stock words as the routine reads them
          if not C.STATE_BASE <= a_ < C.STATE_BASE + C.STATE_SIZE:
            ref.mem.wr_bytes(a_, rbytes(a_, A.SIZE[k_]))
        cur["pre_block"] = ref.mem.rd_bytes(C.SEED_BASE, C.SEED_SIZE)
      return True
    if pc == SEED_RET and SST["cur"] is not None:
      cur, SST["cur"] = SST["cur"], None
      w = cpu.wwatch_log()
      if cur.get("harness_w"):                         # drop the injection's own stores (harness, not the routine)
        h0, h1 = cur["harness_w"]
        w = list(w[:h0]) + list(w[h1:])
      r15 = cur["r15"]
      cave_w = [(p, ad, n, v) for p, ad, n, v in w if CAVE_LO <= p < CAVE_HI]
      for p, ad, n, v in cave_w:
        for i in range(n):
          SST["attr"][("seed", classify(ad + i, r15))] += 1
      stack_w = [ad for p, ad, n, v in w if r15 - 0x800 <= ad < r15]
      depth = r15 - min(stack_w) if stack_w else 0
      SST["stack"] = max(SST["stack"], depth)
      regs_ok = tuple(s.r[8:16]) == cur["regs"] and s.gbr == cur["gbr"] and s.pr == SEED_RET
      if (s.mach, s.macl) != (cur["mach"], cur["macl"]):
        SST["mach_macl_changed"] += 1
      nstub = len(cur["stub"])
      SST["stub_calls_per_pass"][nstub] += 1
      stub_ok = nstub == 1 and cur["stub"][0][0] == STUB and cur["stub"][0][1] == cur["r14"]
      if nstub:
        SST["stub_stack"][r15 - cur["stub"][0][2]] += 1
      if not (regs_ok and stub_ok):
        SST["contract_bad_n"] = SST.get("contract_bad_n", 0) + 1      # every pass counted; the first 20 listed
        if len(SST["contract_bad"]) < 20:
          SST["contract_bad"].append((cur["tick"], t, regs_ok, stub_ok, nstub))
      cyc = s.cycles - cur["cy"]
      SST["cycles"].append(cyc)
      if nstub and "cy_tick" in cur:
        SST["cycles_excl"].append(cyc - (cur["cy_tick"] - cur["stub"][0][4]))
      stray = sorted({hex(ad + i) for p, ad, n, v in cave_w for i in range(n)
                      if classify(ad + i, r15) not in ("seed_block", "deb_ctr", "stack")})
      if stray:
        SST["stray"].append((cur["tick"], stray[:6]))
      rec = {"t": t, "tick": cur["tick"], "cycles": cyc, "stack": depth}
      if seed_ref is not None and "r14_arg" in cur:
        r = seed_ref.tick(cur["r14_arg"])
        rec["why"], rec["wrote"] = r["why"], r["wrote"]
        errs = []
        if rbytes(C.SEED_BASE, C.SEED_SIZE) != ref.mem.rd_bytes(C.SEED_BASE, C.SEED_SIZE):
          errs.append("seed block")
        got_deb = any(classify(ad + i, r15) == "deb_ctr" for p, ad, n, v in cave_w for i in range(n))
        want_deb = any(a_ == C.DEB_CTR for a_, _ in r["writes"])
        if got_deb != want_deb or (want_deb and rd(C.DEB_CTR, 2) != ref.mem.rd(C.DEB_CTR, "u16")):
          errs.append(f"DEB_CTR written {got_deb} {rd(C.DEB_CTR, 2)} want {want_deb} {r['wrote']}")
        if got_deb:
          SST["seeds"].append((t, cur["tick"], rd(C.DEB_CTR, 2), rd(0xFFF85C20, 1)))
        if errs:
          SST["mismatch"] += 1
          if SST["first_mismatch"] is None:
            SST["first_mismatch"] = (cur["tick"], t, errs, r["why"])
        rec["errs"] = errs
      for addr, old in cur["restore"]:
        cpu.write(addr, 1, old)
      SST["calls"].append(rec)
      return True
    if pc == PATHB_PC:
      t0b = SCEN.get("stand0") if x.m1 == "seed_pathb" else t_bad
      if x.pathb and t0b is not None and t >= t0b and SST["pathb"] < x.pathb:
        SST["pathb"] += 1
        s.sr &= ~1                       # T = 0: bit 3 of 0xFFF8A484 read as clear on this pass (path B)
      return True
    if pc == WAIT0:
      wst["w0"] = t
      if x.slow_ms and t_bad is not None and t >= t_bad:
        # stretch passes: burn cycles in the cave on the window's passes (adaptive per-instruction burn)
        plan = [float(v_) for v_ in x.slow_ms.split(",")]
        if len(passes) >= 2 and SST["slow"]:
          got_ms = (t - passes[-1][0]) * 1e3
          want_ms = SST["slow"][-1][1]
          kk = SST.setdefault("burn_k", {})
          c0 = kk.get(want_ms, 200)
          kk[want_ms] = max(1, int(c0 * (1 + 0.5 * (want_ms - got_ms) / max(got_ms, 1.0))))
          SST.setdefault("slow_got", []).append((round(t, 4), want_ms, round(got_ms, 3), c0))
        k_ = len(SST["slow"])
        seg_ = k_ // 100
        if seg_ < len(plan):
          SST["slow"].append((t, plan[seg_]))
      return True
    if pc == WAIT1:
      if "w0" in wst:
        passes.append((wst.pop("w0"), t))
      return True
    if pc == LK_SM and exit_inj:
      # injected stock exit: the state machine sees flag bit 1 set (as its owner would set it) on EXIT_TICKS ticks
      if t >= t_bad and st.get("exit_n", 0) < EXIT_TICKS:
        st["exit_n"] = st.get("exit_n", 0) + 1
        v = rd(LK_FLAGS, 1)
        cpu.write(LK_FLAGS, 1, v | exit_bit)
        st.setdefault("exit_ticks", []).append((t, v))
      return True
    if pc == PRED_DONE and inject:
      # injected call gap: on GAP_TICKS consecutive ticks from the window start, lkas_step takes the skip path
      # (lkas_reset_ctrl 0x48740 instead of lkas_output) as if C21 != 1 and 0x5055 = 0x505D = 0 on that tick.
      # Only r9 is forced; no stock RAM is written by the harness.
      if "gap_from" not in st and x.m1 != "gap_inject_predicted" and t >= t_bad:
        st["gap_from"] = t               # unpredicted: the cave saw a normal tick before this one
      w0 = st.get("gap_from")
      if w0 is not None and st.get("gap_n", 0) < (x.gap_ticks or GAP_TICKS) and t >= w0:
        st["gap_n"] = st.get("gap_n", 0) + 1
        st.setdefault("gap_ticks", []).append((t, s.r[9]))
        s.r[9] = 1
      return True
    if pc == SNAP and st["pending"] is not None:
      if x.m1 == "gap_inject_predicted" and "gap_from" not in st and t >= t_bad:
        # the cave sees the predicate false for the next tick in its snapshot (C21 = 0, 0x5055 = 0x505D = 0) and
        # predicts the gap; the stock RAM itself is not touched
        for f in ("lk_torque_on", "fade_state", "buzz"):
          cpu.write(s.r[15] + E.TICK_IN[f][0], 1, 0)
        st["gap_from"] = t + 0.001
        st["gap_call_t"] = t
      raw = rbytes(s.r[15], TICK_IN_SIZE)
      snap = {}
      for k, (o, kind, addr) in E.TICK_IN.items():
        if addr is not None:
          n = E.A.SIZE[kind]
          snap[addr] = int.from_bytes(raw[o:o + n], "big")
      st["snap"] = snap
      # revision 2.5: the seed block words in the snapshot have no stock writer (the seed routine owns them): read
      # with the spec's width (SWT_OWN), the independent width check does not apply to them
      st["direct"] = {a_: rbytes(a_, SWT[a_]["sizes"][0] if SWT[a_]["sizes"] else A.SIZE[k_]) for a_, k_ in A.SNAPSHOT}
      return True
    if pc == CAVE:
      if ref is not None and calls and x.inject and t_bad is not None and t >= t_bad:
        done = {w_ for _, w_ in SST["inj"]}
        if x.inject == "state_flip":
          for k_, (dt_, f_, xv) in enumerate(((0.0, "slot_cmp", 1), (1.0, "armed", 2), (2.0, "fault", 6))):
            if t >= t_bad + dt_ and f_ not in done and rd(C.STATE_BASE + C.STATE_FIELDS["steering"][0], 1) == 1:
              off_, kind_ = C.STATE_FIELDS[f_]
              n_ = A.SIZE[kind_]
              cur_ = rd(C.STATE_BASE + off_, n_)
              xv_ = xv if f_ != "fault" else (cur_ ^ 6)
              both_xor(C.STATE_BASE + off_, n_, xv_, f_)
              SST["inj"].append((t, f_))
              break
        elif x.inject.startswith("cal_flip") and "cal" not in done:
          if x.inject == "cal_flip_range":
            nm = C.IO_WORDS[0]
            off_ = C.CAL_OFFSETS[nm][0]
            cal_set(off_, bytes([flash[C.CAL_ADDR + off_] ^ 0x80]), f"{nm} top bit (out of range, read every call)")
          elif x.inject == "cal_flip_table":
            nm = C.KNOT_TABLES[-1]
            off_ = C.CAL_OFFSETS[nm][0] + 4 * (C.N_SPD - 1) + 3
            cal_set(off_, bytes([flash[C.CAL_ADDR + off_] ^ 0x01]), f"{nm}[{C.N_SPD - 1}] bit 0 (in range)")
          else:
            off_ = C.CAL_OFFSETS["seed_n"][0] + 1
            cal_set(off_, bytes([flash[C.CAL_ADDR + off_] ^ 0x01]), "seed_n bit 0")
          SST["inj"].append((t, "cal"))
        elif x.inject == "cal_extreme" and "cal" not in done:
          for nm, v_ in (("stale_ticks", 0x7FFFFFFF), ("mm_tol16", 0x7FFFFFFF), ("mm_kw_q16", 0x80000000)):
            cal_set(C.CAL_OFFSETS[nm][0], v_.to_bytes(4, "big"), f"{nm} {v_:#x}")
          SST["inj"].append((t, "cal"))
      inputs = {addr: rd(addr, n) for addr, n in E.STOCK_INPUTS}
      st["pending"] = (t, len(log), inputs, s.cycles, s.steps, s.r[15])
      st["refuse"] = ()
      if x.m1 == "refuse" and t >= t_drive:
        st["n_drive"] = st.get("n_drive", -1) + 1
        hs = refuse_now(st["n_drive"])
        saved = {h: rd(TX_PEND_BUSY[h], 2) for h in hs}
        # not -1, so can_transmit refuses [read 0x38BA4]: the handle itself (its previous frame still in the mailbox,
        # what can_transmit leaves while a frame is pending) or BUSY_MARK (a value no accept stores)
        marks = {h: (h if x.refuse_mark == "own" else BUSY_MARK) for h in hs}
        for h in hs:
          cpu.write(TX_PEND_BUSY[h], 2, marks[h])
        st["refuse"] = (hs, saved, marks)
      cpu.wwatch_clear()
      if SST["slow"] and SST["slow"][-1][0] >= t - 0.02 and len(SST["slow"]) <= 100 * len(x.slow_ms.split(",")):
        want_ms = SST["slow"][-1][1]
        k_ = SST.setdefault("burn_k", {})
        cyc_ = k_.get(want_ms, 200)
        cpu.set_stress(0, CAVE, CAVE_HI, cyc_)
        SST["burning"] = (want_ms, cyc_, t)
      if ref is not None and not calls:
        ref.mem.wr_bytes(C.STATE_BASE, rbytes(C.STATE_BASE, C.STATE_SIZE))   # seed once, never again
        ref2.mem.wr_bytes(C.STATE_BASE, rbytes(C.STATE_BASE, C.STATE_SIZE))
    elif pc == OUT_ENTRY:
      regs_in.append((len(log), tuple(s.r), s.gbr, s.pr, s.sr, s.mach, s.macl))
      if st["pending"] is not None:
        t0, tick, inputs, cy0, sp0, r15 = st["pending"]
        snap = st.pop("snap", None) or inputs
        changed = sorted(hex(k) for k in inputs if inputs[k] != snap.get(k))
        if changed:
          st["isr_changed"].append((tick, changed))
        st["pending"] = None
        refused = ()
        if st.get("refuse"):
          hs, saved, marks = st["refuse"]
          # untouched: can_transmit refused (or, after a 0x6B2 hand-back, was never called for the 0x6B3)
          refused = tuple(h for h in hs if rd(TX_PEND_BUSY[h], 2) == marks[h])
          for h in hs:
            cpu.write(TX_PEND_BUSY[h], 2, saved[h])
        w = cpu.wwatch_log()
        if len(w) >= (1 << 15):
          st["wwatch_overflow"] += 1
        cave_w = [(p, ad, n, v) for p, ad, n, v in w if CAVE_LO <= p < CAVE_HI or CAN_TX_LO <= p < CAN_TX_HI]
        for p, ad, n, v in cave_w:
          for i in range(n):
            SST["attr"][("main" if CAVE_LO <= p < CAVE_HI else "main/can_transmit", classify(ad + i, r15))] += 1
        in_stack = lambda ad: r15 - 0x400 <= ad < r15  # noqa: E731
        stray = sorted({ad for p, ad, n, v in cave_w if CAVE_LO <= p < CAVE_HI and ad not in STATE and ad not in TXB
                        and not in_stack(ad) and ad not in (C.SLOT, C.FADE_GAIN, C.FADE_INTEG)})
        api = sorted({(ad, n) for p, ad, n, v in cave_w if CAN_TX_LO <= p < CAN_TX_HI and not in_stack(ad)})
        if api:
          st["api_writes"] |= set(api)
        st["min_sp"] = min(st["min_sp"], min([ad for p, ad, n, v in cave_w if in_stack(ad)], default=r15) - r15)
        if stray:
          st["stray"].append((tick, [hex(a_) for a_ in stray]))
        rec = {"t": t0, "tick": tick, "inputs": snap, "entry_inputs_changed": changed, "cycles": s.cycles - cy0, "steps": s.steps - sp0,
               "writes": sorted({(ad, n) for p, ad, n, v in cave_w}),
               "slot": s16(C.SLOT), "state": rbytes(C.STATE_BASE, C.STATE_SIZE),
               "fade": (s16(C.FADE_GAIN), s32(C.FADE_INTEG)), "refused_injected": refused}
        if ref is not None:
          mem = ref.mem
          for addr, n in E.STOCK_INPUTS:
            mem.wr_bytes(addr, snap[addr].to_bytes(n, "big"))
          mem.writes = []
          ref_pre_state = mem.rd_bytes(C.STATE_BASE, C.STATE_SIZE)
          mem.recording = True
          ref.fw_tick()
          mem.recording = False
          ref_post_fw = mem.rd_bytes(C.STATE_BASE, C.STATE_SIZE)
          fw_w = list(mem.writes)
          # revision 2.5.4: the spec's transmit step too, with this call's injected refusals and the pending halfwords
          # the cave found (the mark on a refused handle); the busy-0x6B2 hand-back changes the state block
          if st.get("refuse"):
            for h, mk in st["refuse"][2].items():
              mem.wr(C.TX_PEND[h], "u16", mk)
          ref_refuse = tuple(h for h in (st["refuse"][0] if st.get("refuse") else ()))
          _, tx_sent, tx_refused = ref.tx_send(ref_refuse)
          mem.writes = fw_w
          rec["ref_tx_send"] = (tuple(tx_sent), tuple(tx_refused))
          errs = []
          if mem.rd_bytes(C.STATE_BASE, C.STATE_SIZE) != rec["state"]:
            d_ = [i for i in range(C.STATE_SIZE) if mem.rd_bytes(C.STATE_BASE + i, 1) != rec["state"][i:i + 1]]
            errs.append(f"state {len(d_)} bytes from +{d_[0]:#x}")
          want_slot_written = any(a_ == C.SLOT for a_, _ in mem.writes)
          got_slot_written = any(ad <= C.SLOT < ad + n for ad, n in rec["writes"])
          if want_slot_written != got_slot_written or (want_slot_written and mem.rd(C.SLOT, "s16") != rec["slot"]):
            errs.append(f"slot {rec['slot']} written {got_slot_written} want {mem.rd(C.SLOT, 's16')} {want_slot_written}")
          want_fade = any(a_ in (C.FADE_GAIN, C.FADE_INTEG) for a_, _ in mem.writes)
          got_fade = any(ad in (C.FADE_GAIN, C.FADE_INTEG) for ad, n in rec["writes"])
          if want_fade != got_fade:
            errs.append(f"fade write {got_fade} want {want_fade}")
          rec["ref_tx"] = (mem.rd(C.STATE_BASE + C.STATE_FIELDS["tx_pending"][0], "u8"),
                           mem.rd_bytes(C.STATE_BASE + C.STATE_FIELDS["tx_fast"][0], 8),
                           mem.rd_bytes(C.STATE_BASE + C.STATE_FIELDS["tx_slow"][0], 8))
          rec["ref_reason"] = mem.rd(C.STATE_BASE + C.STATE_FIELDS["reason"][0], "u8")
          if errs:
            st["mismatch"] += 1
            if st["first_mismatch"] is None:
              st["first_mismatch"] = (tick, t0, errs)
          rec["errs"] = errs
        direct = st.pop("direct", None)
        if ref2 is not None and direct is not None:
          wchk["ticks"] += 1
          m2 = ref2.mem
          tick_differs = False
          for a_, k_ in A.SNAPSHOT:
            b_ = direct[a_]
            if b_[0] & 0x80:
              wchk["topbit"][hex(a_)] += 1
            if len(b_) == 2 and b_[0] != 0 and b_[0] != 0xFF:
              wchk["over_byte"][hex(a_)] += 1
            if len(b_) == 2 and b_[0] & 0x80:
              wchk["negative_s16"][hex(a_)] += 1
            if int.from_bytes(b_, "big") != snap.get(a_):
              wchk["snap_vs_ram_differ"] += 1
              wchk.setdefault("diffs", []).append((tick, hex(a_), snap.get(a_), int.from_bytes(b_, "big")))
              tick_differs = True
          for addr, n in E.STOCK_INPUTS:
            m2.wr_bytes(addr, rbytes(addr, n) if addr not in direct else direct[addr].rjust(n, b"\0")[-n:])
          if ref is not None:
            m2.wr_bytes(C.STATE_BASE, ref_pre_state)   # same state before every tick: a mismatch is this tick's inputs
          m2.writes = []
          m2.recording = True
          ref2.fw_tick()
          m2.recording = False
          if (m2.rd_bytes(C.STATE_BASE, C.STATE_SIZE) != ref_post_fw
                  or m2.rd(C.SLOT, "s16") != ref.mem.rd(C.SLOT, "s16")):
            wchk["ref2_mismatch"] += 1
            wchk["ref2_mismatch_on_isr_tick"] = wchk.get("ref2_mismatch_on_isr_tick", 0) + tick_differs
            if not tick_differs:
              wchk["ref2_mismatch_same_inputs"] = wchk.get("ref2_mismatch_same_inputs", 0) + 1
            if wchk["first"] is None:
              wchk["first"] = (tick, t0)
        if SCEN.get("loopw"):   # revision 2.6.0 behaviour runs: loop words of the emulator's own state block after the call
          _sb = rec["state"]
          rec["loopw"] = {k_: int.from_bytes(_sb[C.STATE_FIELDS[k_][0]:C.STATE_FIELDS[k_][0] + E.A.SIZE[C.STATE_FIELDS[k_][1]]],
                                             "big", signed=C.STATE_FIELDS[k_][1].startswith("s"))
                          for k_ in ("d_pre", "i_q16", "gl", "g_auth", "reason", "law_latched", "theta16", "wop_f", "wop_h0")
                          if k_ in C.STATE_FIELDS}
        rec.pop("state")
        st["cave_cycles"].append(rec["cycles"])
        calls.append(rec)
    elif pc == RET:
      if SST.get("burning"):
        cpu.set_stress(0, 0, 0, 0)
        SST.pop("burning")
      regs_ret.append((len(log), tuple(s.r[8:16]), s.gbr, s.mach, s.macl))
    elif pc == MON:
      state = rd(0xFFF85C20, 1)
      if state == 6 and st["t6"] is None:
        st["t6"], st["tick6"] = t, len(log)
      if x.ramhash:
        arr = np.frombuffer(bytes(b.ram), dtype=">u8").astype(np.uint64).reshape(1024, 8)
        SST["ramhash"].append(((arr * HK).sum(axis=1) >> np.uint64(32)).astype(np.uint32).tobytes())
        SST.setdefault("ramhash_sp", []).append(s.r[15])
        # the live part of the line holding SP ([SP, end of line)), raw, so the analysis can compare it exactly
        SST.setdefault("ramhash_spline", []).append(bytes(b.ram[(s.r[15] - 0xFFF80000):((s.r[15] | 63) + 1 - 0xFFF80000)]))
        # 2.5.3 (criteria L1): the stack around the cave's window, raw, [0xFFF8BE00, 0xFFF8BFC0), for a byte-exact check
        SST.setdefault("ramhash_stk", []).append(bytes(b.ram[0xBE00:0xBFC0]))
      log.append((t, state, 0, s16(0xFFF85094), s16(0xFFF85056), s16(0xFFF85038), s16(0xFFF8503C),
                  s16(0xFFF8504E), s16(0xFFF850DC), s16(0xFFF850DE), rd(0xFFF819F4, 2), rd(0xFFF819F6, 2), rd(0xFFF819F8, 2),
                  s32(0xFFF8502C), s16(0xFFF85030), s16(0xFFF85032), s16(0xFFF8504C)))
      # per monitor tick: the call predicate words and the stock fault bitmap 0xFFF81040-57
      mo = (ctypes.c_double * 4)()
      periph._L.pm_motor_get(bb.m._p, mo)
      ext.append((rd(0xFFF85C21, 1), rd(0xFFF85055, 1), rd(0xFFF8505D, 1), rbytes(0xFFF81040, 24),
                  round(mo[0], 4), round(mo[1], 4), bb.m.wdt.refreshes))
      # revision 2.2: the stock speed path per monitor tick: A168, A152, A13A, A13E, A14C, A1A0, A05E, AD4C, ABE4..7
      spd.append((rd(0xFFF8A168, 1), rd(0xFFF8A152, 1), s16(0xFFF8A13A), s16(0xFFF8A13E), rd(0xFFF8A14C, 4),
                  rd(0xFFF8A1A0, 4), rd(0xFFF8A05E, 2), rd(0xFFF8AD4C, 2), rbytes(0xFFF8ABE4, 4)))
    return True

  end = int((a.boot + a.dur) * F)
  reason = None
  while m.now() < end:
    r = b.run(10**12, min(end, m.now() + int(0.5 * F)), on_stop=on_stop)
    if r != "virtual-time budget reached":
      reason = r; print("STOP:", r); break
  ram = bytes(rd(0xFFF80000 + i, 1) for i in range(0x10000))
  spm = cpu.sp_min()
  cave_cov = sorted(2 * i for i in range(CAVE_LO // 2, CAVE_HI // 2) if cov[i])
  res = {"passes": passes, "sp_min": spm, "slow": x.slow, "burn": burn,
         "wdt": {"started": b.m.wdt.started, "refreshes": b.m.wdt.refreshes, "fired": b.m.wdt.fired,
                 "period_ms": b.m.wdt.period() / F * 1e3 if b.m.wdt.started else None},
         "log": log, "ext": ext, "spd": spd, "spec_id": E.SPEC_ID, "tx": tx, "ram": ram, "regs_in": regs_in, "regs_ret": regs_ret, "calls": calls,
         "cave_cov": cave_cov, "t6": st["t6"], "tick6": st["tick6"], "F": F, "boot": a.boot, "img": x.img,
         "img_sha256": img_sha, "seg": x.seg, "dur": x.dur, "free_cave": x.free_cave, "m1": x.m1, "m1_info": m1,
         "reason": reason or b.reason, "steps": cpu.s.steps, "mismatch": st["mismatch"],
         "first_mismatch": st["first_mismatch"], "stray": st["stray"], "api_writes": sorted(st["api_writes"]), "stack_depth": -st["min_sp"], "isr_changed": st["isr_changed"], "wwatch_overflow": st["wwatch_overflow"],
         "frames243": [(f[0], f[4], f[5]) for f in a.frames if f[1] == 0x243],
         "exit_inject": st.get("exit_ticks", []),
         "width_check": {k_: (dict(v_) if isinstance(v_, collections.Counter) else v_) for k_, v_ in wchk.items()},
         "gap_inject": {"from": st.get("gap_from"), "call_t": st.get("gap_call_t"), "ticks": st.get("gap_ticks", [])},
         "frames082": [f[0] for f in a.frames if f[1] == 0x082],
         "frames202": [(f[0], f[4]) for f in a.frames if f[1] == SPD_ID],
         # revision 2.5
         "seed": {k_: (dict(v_) if isinstance(v_, collections.Counter) else v_) for k_, v_ in SST.items()
                  if k_ not in ("cur", "ramhash", "ramhash_sp", "ramhash_spline", "ramhash_stk")},
         "ramhash": SST["ramhash"], "ramhash_sp": SST.get("ramhash_sp", []),
         "ramhash_spline": SST.get("ramhash_spline", []), "ramhash_stk": SST.get("ramhash_stk", []), "scen": {k_: v_ for k_, v_ in SCEN.items()
                                                                                    if not callable(v_)},
         "inject": x.inject, "stand": x.stand, "flap": x.flap, "pathb_n": x.pathb, "slow_ms": x.slow_ms,
         "attr": {f"{k_[0]}:{k_[1]}": v_ for k_, v_ in SST["attr"].items()},
         "cal_blob_end": bytes(flash[C.CAL_ADDR:C.CAL_ADDR + C.CAL_LENGTH])}
  with open(x.out, "wb") as f:
    pickle.dump(res, f)
  tx_ids = {}
  for t_, j, mb in tx:
    tx_ids[j] = tx_ids.get(j, 0) + 1
  if ref2 is None:
    print("width check (RAM-direct AngleRef vs snapshot AngleRef): not run (" + ("--no-spec: stock image, no cave, no "
          "reference)" if x.no_spec else "no EPS_LISTING / EPS_DATAREFS)"))
  else:
   print(f"width check (RAM-direct AngleRef vs snapshot AngleRef): ticks {wchk['ticks']} mismatches {wchk['ref2_mismatch']} (on ticks where an ISR rewrote an input after the snapshot: {wchk.get('ref2_mismatch_on_isr_tick', 0)}, with identical raw inputs: {wchk.get('ref2_mismatch_same_inputs', 0)}) diffs {wchk.get('diffs', [])[:6]} "
         f"first {wchk['first']} snapshot!=RAM {wchk['snap_vs_ram_differ']} top-bit {dict(wchk['topbit'])} "
         f">1 byte {dict(wchk['over_byte'])} negative {dict(wchk['negative_s16'])}")
  n168 = sum(1 for r_ in spd if r_[0])
  print(f"speed path: ticks {len(spd)} with 0xFFF8A168 set {n168}; m1_info {m1}")
  sc = SST
  print(f"seed entry: calls {len(sc['calls'])} spec mismatches {sc['mismatch']} first {sc['first_mismatch']} seeds "
        f"{sc['seeds'][:6]} contract bad {sc.get('contract_bad_n', 0)} {sc['contract_bad'][:2]} stub calls/pass "
        f"{dict(sc['stub_calls_per_pass'])} stray {sc['stray'][:3]} stack {sc['stack']} stub-entry stack "
        f"{dict(sc['stub_stack'])} cycles max {max(sc['cycles'], default=0)} excl-0x4B734 max "
        f"{max(sc['cycles_excl'], default=0)} mach/macl changed {sc['mach_macl_changed']} injections {sc['inj'][:8]} "
        f"flips {sc['flips'][:6]} pathb {sc['pathb']}")
  print(f"attribution {sorted((f'{k_[0]}:{k_[1]}', v_) for k_, v_ in sc['attr'].items())}")
  print(f"img {os.path.basename(x.img)} {img_sha[:12]} seg {seg} m1 {x.m1} free {x.free_cave}: ticks {len(log)} "
        f"state6 at {st['t6']} cave calls {len(calls)} spec mismatches {st['mismatch']} first {st['first_mismatch']} "
        f"inputs changed entry->snapshot {len(st['isr_changed'])} {st['isr_changed'][:3]} stray {st['stray'][:3]} api-writes {[(hex(a_), n) for a_, n in sorted(st['api_writes'])]} stack {-st['min_sp']} wwatch-overflow {st['wwatch_overflow']} tx per mailbox {sorted(tx_ids.items())} "
        f"19F4/F6/F8 {ram[0x19F4:0x19FA].hex()} sp_min {spm[0]:#x}@{spm[1]:#x} wdt {res['wdt']} slow {x.slow} burn {burn} reason {res['reason']}")


if __name__ == "__main__":
  main()
