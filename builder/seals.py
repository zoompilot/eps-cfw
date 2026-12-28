"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The EPS's own checksums: two CRC-32 words, one 16-bit sum and the validity key. The EPS refuses an image in which one of
them is wrong. Written from the stock code that checks them (0x5C232 and 0x5CF50), not from an existing checksum tool.
"""
import struct

from check_log import BuildError

CRC_A = (0x0C000, 0x10000, 0x1FFE0)               # data [start, end), address of the stored word
CRC_B = (0x10000, 0x1FFE0, 0x1FFE4)
SUM = (0x0C000, 0x5FF80, 0x5FF80)                 # 16-bit sum of big-endian halfwords
CRC_RESIDUE = 0xC704DD7B                          # what the stock check compares with (literals 0x5C37C and 0x5C5A0)
# the boot code (0x2102) wants KEY at KEY_LO and its complement at KEY_HI
KEY_LO, KEY_HI, KEY = 0x0C000, 0x5FFFE, 0x4837

SEAL_STEPS = {   # name: (data ranges it covers, words it writes)
  "crc_a": ([(CRC_A[0], CRC_A[1])], [(CRC_A[2], 4)]),
  "crc_b": ([(CRC_B[0], CRC_B[1])], [(CRC_B[2], 4)]),
  "sum16": ([(SUM[0], SUM[1])], [(SUM[2], 2)]),
}
SEAL_ORDER = ("crc_a", "crc_b", "sum16")          # the sum covers both CRC words, so it comes last


def _crc_table():
  out = []
  for i in range(256):
    c = i << 24
    for _ in range(8):
      c = ((c << 1) ^ 0x04C11DB7) & 0xFFFFFFFF if c & 0x80000000 else (c << 1) & 0xFFFFFFFF
    out.append(c)
  return out


_TABLE = _crc_table()


def crc32_reg(data, crc=0xFFFFFFFF):
  for b in data:
    crc = ((crc << 8) & 0xFFFFFFFF) ^ _TABLE[(crc >> 24) ^ b]
  return crc


def crc_word(img, blk):
  return crc32_reg(img[blk[0]:blk[1]]) ^ 0xFFFFFFFF


def crc_residue_ok(img, blk):
  return crc32_reg(img[blk[2]:blk[2] + 4], crc32_reg(img[blk[0]:blk[1]])) == CRC_RESIDUE


def sum16(img):
  n = (SUM[1] - SUM[0]) // 2
  return sum(struct.unpack_from(f">{n}H", img, SUM[0])) & 0xFFFF


def check_seal_order(order):
  """A seal must come after every seal that writes a word inside the data it covers. Raises BuildError."""
  if sorted(order) != sorted(SEAL_STEPS):
    raise BuildError(f"seal order {order}: must name each of {sorted(SEAL_STEPS)} once")
  for i, first in enumerate(order):
    covered = SEAL_STEPS[first][0]
    for later in order[i + 1:]:
      for at, n in SEAL_STEPS[later][1]:
        if any(lo <= at and at + n <= hi for lo, hi in covered):
          raise BuildError(f"seal order {order}: {first} covers the word {later} writes at {at:#x}; "
                           f"{later} must be sealed first (CRC words before the 16-bit sum)")


def apply_seals(img, order):
  for s in order:
    if s == "crc_a":
      struct.pack_into(">I", img, CRC_A[2], crc_word(img, CRC_A))
    elif s == "crc_b":
      struct.pack_into(">I", img, CRC_B[2], crc_word(img, CRC_B))
    elif s == "sum16":
      struct.pack_into(">H", img, SUM[2], sum16(img))


def seal(img, order=SEAL_ORDER):
  check_seal_order(order)
  apply_seals(img, order)


def verify_seals(img):
  """[(name, stored, computed, ok)] for the four start-up and background checks."""
  out = []
  for name, blk in (("CRC-32 A 0xC000-0xFFFF @0x1FFE0", CRC_A), ("CRC-32 B 0x10000-0x1FFDF @0x1FFE4", CRC_B)):
    stored, computed = struct.unpack_from(">I", img, blk[2])[0], crc_word(img, blk)
    out.append((name, stored, computed, stored == computed and crc_residue_ok(img, blk)))
  stored = struct.unpack_from(">H", img, SUM[2])[0]
  out.append(("SUM-16 0xC000-0x5FF7F @0x5FF80", stored, sum16(img), stored == sum16(img)))
  lo, hi = struct.unpack_from(">H", img, KEY_LO)[0], struct.unpack_from(">H", img, KEY_HI)[0]
  out.append(("validity key 0xC000/0x5FFFE", (lo << 16) | hi, (KEY << 16) | (0xFFFF - KEY),
              lo == KEY and hi == 0xFFFF - KEY))
  return out
