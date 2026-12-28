"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The tables of the torque limit once more, written independently of consts.py, and fast numpy forms of the interpolation.
"""
import functools
import struct

import numpy as np

from helpers import C, NAMES, Model, blobs, cal_of


def mon6_row(v):
  """consts.MON6 at a speed, written out with its numbers."""
  if v < 40:
    return 12818
  if v < 80:
    return 12818 if v == 40 else 9031 + (3787 * ((80 - v) * 1638) >> 16)
  if v < 90:
    return 9031 if v == 80 else 8157 + (874 * ((90 - v) * 6552) >> 16)
  if v < 120:
    return 8157 if v == 90 else 5535 + (2622 * ((120 - v) * 2184) >> 16)
  if v < 160:
    return 5535 if v == 120 else 5296 + (239 * ((160 - v) * 1638) >> 16)
  return 5296


def all_tables():
  """Every table that interp6 reads."""
  out = [C.STK6, C.MON6]
  for name in NAMES:
    c6 = cal_of(name)[1]
    out += [c6["ceil6"], c6["rl6"]]
  return out


@functools.lru_cache(maxsize=None)
def ref_axis6():
  """A model whose calibration has interp6's axis, so that its interp_floor can be compared with interp6. No image may
  have such a block: validate_cal refuses it."""
  m = bytearray(blobs("R-S1")[0])
  for word, vals in (("spd_axis", C.AXIS6), ("spd_recip_q16", C.RECIP6)):
    struct.pack_into(f">{len(vals)}i", m, C.CAL_OFFSETS[word][0], *vals)
  return Model("R-S1", main=bytes(m))


def interp_floor(table, v):
  """The model's own interp_floor on any table, on interp6's axis."""
  C.CODE_TABLES["_test"] = tuple(table)
  try:
    return ref_axis6().interp_floor("_test", v)
  finally:
    del C.CODE_TABLES["_test"]


def _segment(v):
  return int(np.searchsorted(C.AXIS6, v, side="right") - 1)


def np_interp6(tabs, v):
  """interp6 on many tables at once."""
  if v < C.AXIS6[0]:
    return tabs[:, 0].copy()
  if v >= C.AXIS6[5]:
    return tabs[:, 5].copy()
  i = _segment(v)
  a0, a1, rq, y0, y1 = C.AXIS6[i], C.AXIS6[i + 1], C.RECIP6[i], tabs[:, i], tabs[:, i + 1]
  if v == a0:
    return y0.copy()
  return np.where(y1 >= y0, y0 + ((y1 - y0) * ((v - a0) * rq) >> 16), y1 + ((y0 - y1) * ((a1 - v) * rq) >> 16))


def np_interp_floor(tabs, v):
  """interp_floor with its saturation on many tables at once, on interp6's axis."""
  if v >= C.AXIS6[5]:
    return tabs[:, 5].copy()
  i = _segment(v)
  a0, a1, rq, y0, y1 = C.AXIS6[i], C.AXIS6[i + 1], C.RECIP6[i], tabs[:, i], tabs[:, i + 1]
  if v == a0:
    return y0.copy()
  up, down = np.clip((v - a0) * rq, 0, 65536), np.clip((a1 - v) * rq, 0, 65536)
  return np.where(y1 >= y0, y0 + ((y1 - y0) * up >> 16), y1 + ((y0 - y1) * down >> 16))


def np_interp6_int32(tabs, v):
  """interp6 as the C code computes it: 32 bits that wrap, and >> on a signed number."""
  t = tabs.astype(np.int32)
  if v < C.AXIS6[0]:
    return t[:, 0]
  if v >= C.AXIS6[5]:
    return t[:, 5]
  i = _segment(v)
  a0, a1, rq, y0, y1 = C.AXIS6[i], C.AXIS6[i + 1], C.RECIP6[i], t[:, i], t[:, i + 1]
  if v == a0:
    return y0
  with np.errstate(over="ignore"):
    up = y0 + ((y1 - y0) * np.int32((v - a0) * rq) >> np.int32(16))
    down = y1 + ((y0 - y1) * np.int32((a1 - v) * rq) >> np.int32(16))
  return np.where(y1 >= y0, up, down)
