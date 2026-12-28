"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The three CAN messages of the angle interface, as bytes: 0x243 in (commands), 0x219 and 0x6B3 out (reports). The
page docs/protocol.md describes every field.
"""
import struct

import consts as C


# ---- 0x243, the command --------------------------------------------------------------------------------------------
def checksum_243(ctr, req, b2, p7, p8, pa, pc, p13):
  """The checksum stock's parser works out (0x48342)."""
  s = (b2 + (req >> 8) + ctr + req + (((p7 & 3) << 4) | (p8 >> 8)) + p8 + (pa >> 6)
       + (((pa & 0x3F) << 2) | (pc & 3)) + (p13 & 1))
  return (~s) & 0xFF


def parse_243(data):
  """The fields stock's parser stores (0x481C6), named after their cells in stock_map.py."""
  b = data
  return {"ctr": b[0] >> 4, "req": ((b[0] & 0xF) << 8) | b[1], "b2": b[2], "p4": b[2] >> 6, "p5": (b[2] >> 3) & 7,
          "p6": b[2] & 7, "p7": b[3] >> 6, "p8": ((b[3] & 0x3F) << 6) | (b[4] >> 2),
          "pa": ((b[4] & 3) << 10) | (b[5] << 2) | (b[6] >> 6), "pc": (b[6] >> 4) & 3, "p13": (b[6] >> 3) & 1,
          "chk": b[7]}


def frame_checksum(data):
  f = parse_243(data)
  return checksum_243(f["ctr"], f["req"], f["b2"], f["p7"], f["p8"], f["pa"], f["pc"], f["p13"])


def build_243(ctr, req, b2=0, p7=0, p8=0x800, pa=0x800, pc=0, p13=0, chk=None):
  b = bytearray(8)
  b[0] = ((ctr & 0xF) << 4) | ((req >> 8) & 0xF)
  b[1] = req & 0xFF
  b[2] = b2 & 0xFF
  b[3] = ((p7 & 3) << 6) | ((p8 >> 6) & 0x3F)
  b[4] = ((p8 & 0x3F) << 2) | ((pa >> 10) & 3)
  b[5] = (pa >> 2) & 0xFF
  b[6] = ((pa & 3) << 6) | ((pc & 3) << 4) | ((p13 & 1) << 3)
  b[7] = checksum_243(ctr & 0xF, req, b2, p7, p8, pa, pc, p13) if chk is None else chk
  return bytes(b)


def angle_frame(ctr, mode, target, reserved=0, marker=C.MARKER, req=C.REQ_ZERO, pc=0, chk=None):
  """An angle frame: mode MODE_STANDBY or MODE_DRIVE, target in 0.1 deg (14 bits, signed)."""
  t = target & 0x3FFF
  p8 = ((marker & 0xF) << 8) | ((mode & 3) << 6) | ((reserved & 0xF) << 2) | (t >> 12)
  return build_243(ctr, req, p8=p8, pa=t & 0xFFF, pc=pc, chk=chk)


def torque_frame(ctr, req):
  """A stock LKAS frame as openpilot sends it in torque mode."""
  return build_243(ctr, req)


# ---- 0x219 and 0x6B3, the reports ----------------------------------------------------------------------------------
def tx_checksum(addr, b):
  """The last byte of both: the complement of the sum of the ID's two bytes and the seven bytes before it."""
  return (~(sum(b) + (addr >> 8) + (addr & 0xFF))) & 0xFF


def s12(x):
  return x - 0x1000 if x & 0x800 else x


def decode_fast(b):
  theta, ref = struct.unpack(">hh", b[:4])
  rate = s12((b[4] << 4) | (b[5] >> 4))
  return {"theta16": theta, "ref_01deg": ref, "rate_4w": rate, "running": b[5] >> 3 & 1, "ref_latched": b[5] >> 2 & 1,
          "armed": b[5] >> 1 & 1, "fault": b[5] & 1, "reason": b[6] >> 4, "ctr": b[6] & 0xF,
          "chk_ok": tx_checksum(C.ADDR_FB_FAST, b[:7]) == b[7]}


def decode_slow(b):
  """The fields the tests need, not the whole message. Left out: page LIMIT, the bits SET_BAD, FINE_BAD and LIMP on page
  MOTOR, the set and the bits AUTH_LOST, MODE and SERVICE on page TRIM, and the warning on page SPEED. A TRIM page with
  code MEAS_PASS carries the pass timer in the two bytes that "trim" shows."""
  page = b[1] >> 5
  d = {"layout": b[0] >> 4, "ctr": b[0] & 0xF, "page": page, "d_sat": b[1] & 1, "rl_active": b[1] >> 1 & 1,
       "stock_clip": b[1] >> 2 & 1, "at_limit": b[1] >> 3 & 1, "tgt_clamp": b[1] >> 4 & 1,
       "slot": struct.unpack(">h", b[2:4])[0], "chk_ok": tx_checksum(C.ADDR_FB_SLOW, b[:7]) == b[7]}
  if page == C.PAGE_IDENT:
    d.update(build=b[4], cal_id=(b[5] << 8) | b[6])
  elif page == C.PAGE_LAW:
    d.update(auth=b[4], law_latched=b[5] >> 7, seeds=b[5] & 0x7F, driver_counts=struct.unpack(">b", b[6:7])[0])
  elif page == C.PAGE_LOOP:
    w = (b[4] << 16) | (b[5] << 8) | b[6]
    d.update(i_units=s12(w >> 12), d_pre=s12(w & 0xFFF))
  elif page == C.PAGE_MOTOR:
    d.update(motor_cmd=struct.unpack(">h", b[4:6])[0], shaper_clamp=b[6] & 1, hands=(b[6] >> 1) & 3,
             drv_oppose=(b[6] >> 3) & 1, assist=(b[6] >> 6) & 1)
  elif page == C.PAGE_TRIM:
    d.update(trim=struct.unpack(">h", b[4:6])[0], learn=b[6] & 1)
  elif page == C.PAGE_SPEED:
    w = (b[4] << 16) | (b[5] << 8) | b[6]
    d.update(speed_bad=w >> 23 & 1, speed_subst=w >> 22 & 1, speed_target=w >> 10 & 0x3FF, speed_used=w & 0x3FF)
  return d
