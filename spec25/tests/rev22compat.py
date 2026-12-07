"""Revision 2.2 behaviour rebuilt on the revision 2.3 code, one switch per 2.3 change, for the attribution of every
golden change against the 2.2 vectors kept in tests/golden/rev22/ (2.2 = spec22, firmware BUILD 0x04).

  compat(changes_on=()) -> context manager; inside it AngleRef (and every subclass) behaves as revision 2.2 except for
  the 2.3 changes named in changes_on. With changes_on = () it must reproduce every 2.2 golden byte for byte.

Changes (names used in the report's change table):
  auth    item 1 (P1): d_lim = min(d_max, stock limit, A(v)); off = min(d_max, stock limit)
  ffcap   item 2 (P2): |FF| <= F(v) when FLAG_FF_CAP is set; off = never capped
  margin  item 3: speed margin 4 counts; off = 7 (the 2.2 rows)
  calv4   item 4: calibration v4 layout (auth_d, ffcap_d after i_max_q16); off = v3 layout (only the cal_id on page
          IDENT can show it). auth and ffcap need calv4 (their tables live in it).
  wire    BUILD_ID 5, layout 4 (AUTH_CLIP in 0x6B3 byte 1 bit 3, SHAPER_CLAMP in page MOTOR byte 6); off = 2.2 wire
"""
import contextlib

import angle_ref_mazda as A
import consts as C
import rev23compat as R23

CHANGES = ("auth", "ffcap", "margin", "calv4", "wire")
ON = set()
_SAVED_NAMES = ("CLAMP_SPEED_MARGIN_RAW", "CAL_VERSION", "CAL_LAYOUT", "CAL_LENGTH", "CAL_OFFSETS", "TABLE_NAMES",
                "LAYOUT_VERSION", "BUILD_ID")
TABLES_22 = ("kpo_q16", "kff_q16", "kpi_q16", "ki_q16", "kp_pd_q16", "kd_pd_q16", "ks_q16", "kf_d", "i_max_q16")
_BASE = {k: getattr(A.AngleRef, k) for k in ("auth_cap", "ff_cap", "frame_slow")}


def _auth_cap(self, v_raw):
  return _BASE["auth_cap"](self, v_raw) if "auth" in ON else 1 << 30


def _ff_cap(self, v_raw):
  return _BASE["ff_cap"](self, v_raw) if "ffcap" in ON else None


def _frame_slow(self, ctr, page):
  b = _BASE["frame_slow"](self, ctr, page)
  if "wire" in ON:
    return b
  # 2.2 byte 1: bit 3 = SHAPER_CLAMP (no AUTH_CLIP); page MOTOR byte 6 = 0
  flags = self.st("id_flags") | (C.ID_TGT_CLAMP if self.st("clamp_flag") else 0)
  f22 = (flags & (C.ID_D_SAT | C.ID_RL_ACTIVE | C.ID_STOCK_CLIP | C.ID_TGT_CLAMP)) | (8 if flags & C.ID_SHAPER_CLAMP else 0)
  b = bytearray(b)
  b[1] = (page << 5) | f22
  if page == C.PAGE_MOTOR:
    b[6] = 0
  b[7] = A.tx_checksum(C.ADDR_FB_SLOW, bytes(b[:7]))
  return bytes(b)


_PATCH = {"auth_cap": _auth_cap, "ff_cap": _ff_cap, "frame_slow": _frame_slow}


@contextlib.contextmanager
def compat(changes_on=()):
  """spec24: revision 2.2 = revision 2.3 (rev23compat with every 2.4 change off) minus the 2.3 changes."""
  with R23.compat(()):
    with _compat22(changes_on) as cls:
      yield cls


@contextlib.contextmanager
def _compat22(changes_on=()):
  """Patch consts for the switches that live in constants, and the AngleRef hooks. Restores everything."""
  if ("auth" in changes_on or "ffcap" in changes_on) and "calv4" not in changes_on:
    raise ValueError("auth / ffcap need calv4")
  saved = {k: getattr(C, k) for k in _SAVED_NAMES}
  ON.clear()
  ON.update(changes_on)
  for k, f in _PATCH.items():
    setattr(A.AngleRef, k, f)
  try:
    if "margin" not in ON:
      C.CLAMP_SPEED_MARGIN_RAW = 7
    if "wire" not in ON:
      C.LAYOUT_VERSION, C.BUILD_ID = 3, 0x04
    if "calv4" not in ON:
      C.TABLE_NAMES = TABLES_22
      C.CAL_VERSION = 3
      C.CAL_LAYOUT, C.CAL_LENGTH = C.cal_layout()
      C.CAL_OFFSETS = {name: (off, kind, n) for name, kind, n, off in C.CAL_LAYOUT}
      assert C.CAL_LENGTH == 4076
    yield A.AngleRef
  finally:
    for k, v in saved.items():
      setattr(C, k, v)
    for k, f in _BASE.items():
      setattr(A.AngleRef, k, f)
    ON.clear()


def cal_id_22(cal):
  """cal_id of a calibration serialised in the 2.2 layout (for the report's cal_id table)."""
  with compat(()):
    return C.cal_id_of(C.serialise_cal(cal))
