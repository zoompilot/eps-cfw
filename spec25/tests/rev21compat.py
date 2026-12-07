"""Revision 2.1 behaviour rebuilt on the revision 2.2 code, one switch per 2.2 change, for the attribution of every
golden change against the 2.1 vectors kept in tests/golden/rev21/. In spec23 the 2.2 code is itself rebuilt by
rev22compat with every 2.3 change off; compat() enters that first, so these switches act on 2.2 as before.

  compat(changes_on=()) -> context manager; inside it AngleRef (and every subclass, so the older attribution tests
  run unchanged inside it) behaves as revision 2.1 except for the 2.2 changes named in changes_on. With changes_on = () it must reproduce every 2.1 golden byte for byte.

Changes (names used in the report's change table):
  rate_row    item 1: shaper rate min(rate_max, rate_row[v]); off = rate_max only
  bounds      item 3: shaper defaults 250 deg/s / 1250 deg/s^2 and the validate_cal bounds; off = 2.1 defaults
  freeze      item 4: taper freezes the integrator only while the output points outward; off = in either direction
  margin      item 5b: speed margin 7 counts; off = 4
  speed_gate  item 5c: SPEED_INVALID gate (no 2.1 vector sets 0xFFF8A168, so never visible there)
  jump_budget item 6: jump gate budget; off = jump_row x min(since, stale_ticks)
  restart2    item 7: two counter-0 frame pairs at a restart; off = one
  wire        BUILD_ID 4, layout 3, page SPEED in PAGE_SEQ, cal version 3 (cal_id on IDENT); off = 2.1 wire
"""
import contextlib
import struct

import angle_ref_mazda as A
import consts as C
import rev22compat as R22

CHANGES = ("rate_row", "bounds", "freeze", "margin", "speed_gate", "jump_budget", "restart2", "wire")
OLD_PAGE_SEQ = (C.PAGE_LOOP, C.PAGE_MOTOR, C.PAGE_TBAR, C.PAGE_LAW, C.PAGE_LOOP, C.PAGE_MOTOR, C.PAGE_TBAR,
                C.PAGE_IDENT)
OLD_SHAPER = {"shaper_rate_max_q8": (320 * C.Q8, C.PLACEHOLDER), "shaper_acc_max_q8": (3277, C.PLACEHOLDER)}
ON = set()


def legacy_cal_id(blob):
  """cal_id of the same calibration in the 2.1 layout: no rate_row, version 2, length 2874."""
  off = C.CAL_OFFSETS["rate_row"][0]
  b = bytearray(blob[:off] + blob[off + 2 * C.ROW_LEN:C.CAL_LENGTH])
  struct.pack_into(">i", b, C.CAL_OFFSETS["version"][0], 2)
  struct.pack_into(">i", b, C.CAL_OFFSETS["length"][0], len(b))
  struct.pack_into(">i", b, C.CAL_OFFSETS["cal_id"][0], 0)
  struct.pack_into(">H", b, len(b) - 2, 0)
  assert len(b) == 2874
  return C.crc16(bytes(b))


_NAMES = ("shaper_rate", "taper_freezes", "speed_untrusted", "jump_allow", "frame_slow")
_BASE = {}     # the 2.2 methods, captured inside R22.compat(()) at each compat() entry


def _shaper_rate(self, v_raw):
  return _BASE["shaper_rate"](self, v_raw) if "rate_row" in ON else self.cal.s32("shaper_rate_max_q8")


def _taper_freezes(self, taper_k, d_sat, theta_a):
  return _BASE["taper_freezes"](self, taper_k, d_sat, theta_a) if "freeze" in ON else taper_k < C.Q16


def _speed_untrusted(self):
  return _BASE["speed_untrusted"](self) if "speed_gate" in ON else False


def _jump_allow(self, v_raw):
  if "jump_budget" in ON:
    return _BASE["jump_allow"](self, v_raw)
  return A.mul(self.cal.u16("jump_row", v_raw), min(self.st("since_acc"), self.cal.s32("stale_ticks")))


def _frame_slow(self, ctr, page):
  b = _BASE["frame_slow"](self, ctr, page)
  if "wire" in ON or page != C.PAGE_IDENT:
    return b
  b = b[:5] + struct.pack(">H", legacy_cal_id(self.cal.blob)) + b[7:]
  return b[:7] + bytes([A.tx_checksum(C.ADDR_FB_SLOW, b[:7])])


_PATCH = {"shaper_rate": _shaper_rate, "taper_freezes": _taper_freezes, "speed_untrusted": _speed_untrusted,
          "jump_allow": _jump_allow, "frame_slow": _frame_slow}
Rev21 = A.AngleRef        # inside compat() the patched AngleRef (and every subclass of it) is the 2.1 behaviour


@contextlib.contextmanager
def compat(changes_on=()):
  """Patch consts for the switches that live in constants, and set Rev21's switches. Restores everything."""
  with R22.compat(()), _compat21(changes_on) as cls:
    yield cls


@contextlib.contextmanager
def _compat21(changes_on):
  _BASE.clear()
  _BASE.update({k: getattr(A.AngleRef, k) for k in _NAMES})
  saved = {k: getattr(C, k) for k in ("CTR_RESTART_FRAMES", "PAGE_SEQ", "LAYOUT_VERSION", "BUILD_ID",
                                       "CLAMP_SPEED_MARGIN_RAW", "gen_rate_row", "ACC_CAP_Q8", "RATE_CAP_Q8")}
  saved_default = {k: C.CAL_DEFAULT[k] for k in OLD_SHAPER}
  ON.clear()
  ON.update(changes_on)
  for k, f in _PATCH.items():
    setattr(A.AngleRef, k, f)
  try:
    if "restart2" not in ON:
      C.CTR_RESTART_FRAMES = 1
    if "wire" not in ON:
      C.PAGE_SEQ, C.LAYOUT_VERSION, C.BUILD_ID = OLD_PAGE_SEQ, 2, 0x03
    if "margin" not in ON:
      C.CLAMP_SPEED_MARGIN_RAW = 4
    row = saved["gen_rate_row"]() if "rate_row" in ON else [1] * C.ROW_LEN    # unused while rate_row is off
    C.gen_rate_row = lambda n=C.ROW_LEN: list(row)
    if "bounds" not in ON:
      C.CAL_DEFAULT.update(OLD_SHAPER)
      C.ACC_CAP_Q8 = C.RATE_CAP_Q8 = 1 << 30
    yield Rev21
  finally:
    for k, v in saved.items():
      setattr(C, k, v)
    C.CAL_DEFAULT.update(saved_default)
    for k, f in _BASE.items():
      setattr(A.AngleRef, k, f)
    ON.clear()
