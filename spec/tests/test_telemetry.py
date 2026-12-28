"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The reports 0x219 and 0x6B3: the pages, the checksum, page LIMIT and its flags.
"""
import copy
import random
import struct

from helpers import A, C, STEER, IdealWheel, Model, blobs, cal_of, set_state


def page(b):
  return b[1] >> 5


def slow_frames(rows):
  return [bytes(o["tx_slow"]) for o in rows if o["tx_pending"] & 2]


def test_tx_checksum():
  """The inverted sum of the seven data bytes and both bytes of the ID, for every ID."""
  rng = random.Random(68)
  for addr in range(0x10000):
    b = bytes(rng.getrandbits(8) for _ in range(7))
    assert A.tx_checksum(addr, b) == ~(b[0] + b[1] + b[2] + b[3] + b[4] + b[5] + b[6] + (addr >> 8) + (addr & 0xFF)) & 0xFF


def test_the_pages_in_a_drive():
  """A drive past the clamp. Of the eight sub-pages of TRIM the 4th and the 6th go out as page LIMIT and the 8th carries
  the pass timer. LIMIT reports the set, the envelope's slope, and the fade when the wheel was in it."""
  rig = IdealWheel()
  rig.engage(speed=120, tgt=100)
  rows = rig.run(500, tgt=1000, speed=120)
  for v in range(120, 300):
    rows += rig.run(2, tgt=1000, speed=v)
  frames = slow_frames(rows)
  assert all(A.tx_checksum(C.ADDR_FB_SLOW, b[:7]) == b[7] for b in frames)
  passes = [b for b in frames if page(b) == C.PAGE_TRIM and b[6] >> 1 & 0xF == C.MEAS_PASS]
  assert passes
  kind = "".join("L" if page(b) == C.PAGE_LIMIT else "P" if b in passes else "T"
                 for b in frames if page(b) in (C.PAGE_TRIM, C.PAGE_LIMIT))
  assert "TTTLTLTPTTTLTLTP" in kind and not any(x in kind for x in ("PP", "LL", "TLTPL"))
  limit = [b for b in frames if page(b) == C.PAGE_LIMIT]
  assert len(limit) >= 6
  slopes = {min(k >> 2, 255) for k in C.ENV_K_T + (C.ENV_K_240,)} | {0}
  for b in limit:
    assert b[4] == 5 and b[5] in slopes and b[6] & 3 == 3
  assert sum(b[5] != 0 for b in limit) >= 3 and any(b[6] >> 2 & 1 for b in limit)
  assert rig.st("v6f") & C.V6F_TWIN == 0


def test_ident_carries_the_build_and_the_calibration():
  rig = IdealWheel("K-S0")
  idents = [b for b in slow_frames(rig.run(200, mode="S", speed=60)) if page(b) == C.PAGE_IDENT]
  cal_id = struct.unpack_from(">i", blobs("K-S0")[0], C.CAL_OFFSETS["cal_id"][0])[0] & 0xFFFF
  assert idents and all(b[4] == 0x16 and b[5] << 8 | b[6] == cal_id for b in idents)


# ---- page LIMIT -----------------------------------------------------------------------------------------------------
def limit_frame(ref):
  """The next slow frame, made to be a LIMIT sub-page."""
  set_state(ref, v53e=C.EN_T | C.EN_M, tele_ix=C.LIMIT_SUBPAGES[0])
  return ref.frame_slow(3, C.PAGE_TRIM)


def test_page_limit():
  """Every field of byte 6. The flags since the last page go out once: afterwards only RAISED and the switch are left."""
  ref = Model()
  set_state(ref, v6f=0x0F, set_id=5, c6_ok=1, rel_x=2, env_k=512, id_flags=0x1F)
  ref.mem.wr(C.SPEED, "s16", 100)
  ref.mem.wr(C.MOTOR_W, "s16", 30000)
  b = limit_frame(ref)
  assert page(b) == C.PAGE_LIMIT == 6 and b[1] & 0x1F == 0x1F and (b[4], b[5]) == (5, 128)
  assert b[6] == 1 | 2 | 4 | 8 | 2 << 4 | 1 << 6
  assert ref.st("v6f") == 1 and A.tx_checksum(C.ADDR_FB_SLOW, b[:7]) == b[7]
  for before, after in ((0xF1, 0x21), (0xFE, 0x20), (0x0F, 0x01), (0xDF, 0x01)):
    set_state(ref, v6f=before)
    limit_frame(ref)
    assert ref.st("v6f") == after


def rate_threshold(row, v):
  return (row[v] * C.RATE_K_Q16 >> 16) + C.RATE_OFF


def test_rate_bit():
  """Set when the wheel turns faster than 1.5 times the reference's rate at this speed, plus a margin."""
  ref = Model()
  row = cal_of("R-S1")[0]["rate_row"]
  for v in (0, 100, 600):
    ref.mem.wr(C.SPEED, "s16", v)
    top = rate_threshold(row, v)
    for mw, want in ((top, 0), (top + 1, 1), (-top, 0), (-top - 1, 1), (top - 1, 0)):
      ref.mem.wr(C.MOTOR_W, "s16", mw)
      assert ref.rate_bit() == want


def test_rate_bit_on_the_frame_of_a_state_fault():
  """There it takes the threshold of speed 0, because the speed is not read yet."""
  v = 200
  row = cal_of("R-S1")[0]["rate_row"]
  at_0, at_v = rate_threshold(row, 0), rate_threshold(row, v)
  mw = min(at_0, at_v) + 1
  rig = IdealWheel()
  rig.engage(speed=v, tgt=100)
  for _ in range(300):
    fault = copy.deepcopy(rig)
    fault.ref.set("mode_class", 7)
    o = fault.tick(tgt=100, speed=v, mw=mw)
    if o["reason"] == C.R_STATE_FAULT and o["tx_pending"] & 2 and page(o["tx_slow"]) == C.PAGE_LIMIT:
      break
    assert rig.tick(tgt=100, speed=v)["reason"] == STEER
  else:
    raise AssertionError("no such frame")
  assert o["tx_slow"][6] >> 6 & 1 == (mw > at_0) != (mw > at_v)
