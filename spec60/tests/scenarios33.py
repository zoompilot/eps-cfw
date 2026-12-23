"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Revision 3.3 (V5.3) test rig: an open-loop steering drive on the r9c family, the wheel on the law's reference (an ideal
plant, as scenarios._p1_open), with the V5.3 stock cells, the coarse latch words and call gaps under the test's control.
"""
import struct

import scenarios as S
from scenarios import A, C

R9C = S.R9C
R9D = "cal_target_r9d"

# A stock cell value that sets each item's condition (one dict per item). S uses a non-default UDS session; J the
# two-phase flag; G a set outside the r9c mask (0x120: sets 5 and 8) with its consistent offsets; I the authority cell.
COND = {
  "I": {"allowed": 1000},
  "J": {"mode_e0": 1},
  "S": {"uds_session": 0x03},
  # G's condition: an invalid set word (set 11, as FE10 / CCP force it, with a consistent decode). It was set 6 while the
  # default mask was 0x130; since the owner ruling of 2026-12-20 every set 1..10 is allowed and G refuses only an
  # invalid set word.
  "G": {"set_raw": 11, "a488": 10 * C.SET_STRIDE_A488, "a490": 10 * C.SET_STRIDE_A490},
}
HEALTHY = {"allowed": 8868, "req_word": 0, "req_test": 0, "midpt_arm": 0, "mode_e0": 0, "mode_e45": 0, "svc_fcfd": 0,
           "svc_a45a": 0, "uds_session": C.UDS_DEFAULT, "ccp_flags": 0, "ccp_unlock": 0, "config_word": 0x123456,
           "set_raw": 5, "assist_mode": 0x0F, "a488": 4 * C.SET_STRIDE_A488, "a490": 4 * C.SET_STRIDE_A490,
           "fine_bad": 0, "m_offset": 0}


def cal_en(en, base=R9C, **extra):
  """[base, {v53_en: en, ...}]: r9c (all items off) with the given enable word."""
  return [base, dict(v53_en=en, **extra)]


def set_cells(s):
  """The stock cells of assist set s (consistent decode)."""
  return {"set_raw": s, "a488": ((s - 1) * C.SET_STRIDE_A488) & 0xFFFFFFFF, "a490": ((s - 1) * C.SET_STRIDE_A490) & 0xFFFFFFFF}


def cal53_raw(magic=C.CAL53_MAGIC, en=0, mask=0x120, en_c=None, mask_c=None):
  """A hand-made cal53 block (complements default to the right ones)."""
  en_c = (en ^ 0xFFFF) if en_c is None else en_c
  mask_c = (mask ^ 0xFFFF) if mask_c is None else mask_c
  return struct.pack(">IHHHH", magic, en, mask, en_c, mask_c)


class Rig:
  """One AngleRef driven tick by tick. tick(**kw):
    mode   "D" DRIVE (target tgt, walked at `step` 0.1 deg per frame), "S" STANDBY, "T" stock torque frames, None no frame
    speed  the speed word (0.5 km/h)
    sas    the SAS offset from the wheel (1/16 deg, op sign added to -wheel)
    cells  stock-cell inputs (persist in Mem until changed), plus any other input key (drv_raw, abs_ok, fine_bad, ...)
    rel    M_REL - wheel (1/16 deg): the relative angle's own offset; abs_err: M_ABS - wheel; m_offset follows `cells`
    conf   0xFFF842D4 written after load_inputs (the harness writes 1 there); b431: 0xFFF8431B likewise (None = harness)
    called False: a tick on which the cave is not called (an unpredicted call gap when the next tick is called)
    poke   [[field, value]]: the state word set to value on this tick (before the cave runs)
  The wheel: w = (ref_m16 - rel if latched else 0) - r/10, so theta (1/16 deg) sits on the shaped reference."""

  def __init__(self, cal=R9C, cal53=None, cls=None, step=10):
    cls = cls or A.AngleRef
    if cal53 is None:
      self.ref = S.make_ref(cls=cls, cal_overrides=cal)
    else:
      self.ref = cls(cal_blob=S.cal_blob(cal), cal53=cal53)
    self.feed, self.rp = S.Feed(), S.Ramp(step)
    self.t = 0
    self.inputs = []
    self.rel, self.abs_err = 0, 0
    self.conf, self.b431 = None, None

  def st(self, name):
    return self.ref.st(name)

  def tick(self, mode="D", tgt=0, speed=200, sas=0, cells=None, called=True, poke=None, rel=None, abs_err=None,
           conf=None, b431=None, mw=None):
    ref, t = self.ref, self.t
    if rel is not None:
      self.rel = rel
    if abs_err is not None:
      self.abs_err = abs_err
    if conf is not None:
      self.conf = conf
    if b431 is not None:
      self.b431 = b431
    inp = A.default_inputs()
    ra = A.rtz(ref.st("r_q8"), 8) - A.rtz(ref.st("trim_app") * C.A_PER_M16, 8)
    m16 = ref.st("ref_m16")
    base = (m16 - self.rel) if (ref.st("ref_latched") and abs(m16 - self.rel) < 4096) else 0
    w = base - ra // 10
    inp.update({"speed_raw": speed, "motor_w": S._noise(t) if mw is None else mw, "m_rel": w + self.rel,
                "m_abs": w + self.abs_err, "sas16": -w + sas})
    if cells:
      inp.update(cells)
    if poke:
      inp["poke"] = [S._set(ref, k, v) for k, v in poke]
    if mode == "D":
      fr = self.rp.to(C.MODE_DRIVE, tgt)
    elif mode == "S":
      fr = self.rp.to(C.MODE_STANDBY, 0)
    elif mode == "T":
      fr = (lambda ctr: A.torque_frame(ctr, 0x800))
    else:
      fr = None
    inp["frame"] = fr(self.feed.next_ctr()) if (fr is not None and self.feed.due(t)) else None
    inp["called"] = called
    conf_v, b431_v = self.conf, self.b431

    def pre(mem):
      if conf_v is not None:
        mem.wr(C.ABS_OK_W, "u16", conf_v)
      if b431_v is not None:
        mem.wr(C.ABS_OK_B, "u8", b431_v)
    o = ref.tick(dict(inp), pre=pre if (conf_v is not None or b431_v is not None) else None)
    self.inputs.append(inp)
    self.t += 1
    if not o["called"]:
      return dict(o, armed=0)
    o["armed"] = ref.armed_bit()
    o["v53f"], o["v53e"], o["auth_n"], o["set_id"] = ref.st("v53f"), ref.st("v53e"), ref.st("auth_n"), ref.st("set_id")
    o["ref_latched"], o["ref_m16"] = ref.st("ref_latched"), ref.st("ref_m16")
    return o

  def run(self, n, **kw):
    return [self.tick(**kw) for _ in range(n)]

  def engage(self, speed=200, tgt=0, n_standby=40, n_max=400, **kw):
    """STANDBY for n_standby ticks, then DRIVE until the cave steers (reason R_STEERING), then 50 more steering ticks.
    Returns the tick index of the first steering tick."""
    for _ in range(n_standby):
      self.tick(mode="S", speed=speed, **kw)
    for _ in range(n_max):
      o = self.tick(mode="D", tgt=tgt, speed=speed, **kw)
      if o["reason"] == C.R_STEERING:
        first = self.t - 1
        for _ in range(50):
          o = self.tick(mode="D", tgt=tgt, speed=speed, **kw)
          assert o["reason"] == C.R_STEERING, ("lost steering while engaging", self.t, o["reason"])
        return first
    raise AssertionError(f"never steered: reason {o['reason']}")

  def rearm(self, speed=200, tgt=0, n_standby=40, n_max=200, **kw):
    """STANDBY then DRIVE; True when the cave steers again within n_max DRIVE ticks."""
    for _ in range(n_standby):
      self.tick(mode="S", speed=speed, **kw)
    for _ in range(n_max):
      if self.tick(mode="D", tgt=tgt, speed=speed, **kw)["reason"] == C.R_STEERING:
        return True
    return False


def steering(en=0, cal=None, speed=200, tgt=50, **kw):
  """A rig on r9c with v53_en = en, armed, latched and steering toward tgt (0.1 deg)."""
  rig = Rig(cal=cal if cal is not None else cal_en(en), **kw)
  rig.engage(speed=speed, tgt=tgt)
  return rig
