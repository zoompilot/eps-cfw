"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The firmware's arithmetic, in Python: C on a 32-bit SH-2A, without floats and without the divide instruction.

Python integers never overflow, so every step says how wide its result may be, and check() raises WidthError when a
value does not fit. add, sub and mul are the 32-bit operations. A WidthError is always a mistake in the model or a
calibration that must not exist; width_proof.py shows that no accepted calibration can cause one.

Shifts to the right round toward zero, so that a value and its negative always give mirrored results: the controller
behaves the same to the left and to the right.
"""


class SpecError(Exception):
  """Something the model relies on does not hold."""


class WidthError(Exception):
  """A value does not fit its type."""


S32_MIN, S32_MAX = -(1 << 31), (1 << 31) - 1
RANGES = {"u8": (0, 0xFF), "s8": (-128, 127), "u16": (0, 0xFFFF), "s16": (-32768, 32767),
          "u32": (0, 0xFFFFFFFF), "s32": (S32_MIN, S32_MAX), "s64": (-(1 << 63), (1 << 63) - 1)}
FMT = {"u8": ">B", "s8": ">b", "u16": ">H", "s16": ">h", "u32": ">I", "s32": ">i"}
SIZE = {"u8": 1, "s8": 1, "u16": 2, "s16": 2, "u32": 4, "s32": 4, "b8": 8}
UDIV24_MAX = 1 << 24


def check(x, kind):
  lo, hi = RANGES[kind]
  if not lo <= x <= hi:
    raise WidthError(f"{x} exceeds {kind}")
  return x


def sat(x, lo, hi):
  return lo if x < lo else hi if x > hi else x


def ssat(x, m):
  """x saturated to +-m."""
  return sat(x, -m, m)


def rtz(x, n):
  """x shifted right by n, rounded toward zero."""
  return -((-x) >> n) if x < 0 else x >> n


def add(a, b, kind="s32"):
  return check(a + b, kind)


def sub(a, b, kind="s32"):
  return check(a - b, kind)


def mul(a, b, kind="s32"):
  check(a, "s32")
  check(b, "s32")
  return check(a * b, kind)


def mul_shr(a, b, n):
  """A 64-bit product, shifted right by n and saturated to 32 bits."""
  return sat(rtz(mul(a, b, "s64"), n), -S32_MAX, S32_MAX)


def iabs(x, m=S32_MAX):
  """|x| saturated to m: the smallest s32 has no positive twin."""
  return min(-x if x < 0 else x, m)


def udiv24(n, d):
  """floor(n / d) for n below 2^24, by shifts and subtractions in the firmware."""
  assert 0 <= n < UDIV24_MAX and 1 <= d <= UDIV24_MAX, (n, d)
  return n // d


def recip24(g):
  """floor(2^24 / g) for g in 1..32767, the way the firmware works it out: 25 steps of shift and subtract."""
  assert check(g, "s16") > 0
  num, q, rem = 1 << 24, 0, 0
  for bit in range(24, -1, -1):
    rem = (rem << 1) | ((num >> bit) & 1)
    q <<= 1
    if rem >= g:
      rem -= g
      q |= 1
  return check(q, "s32")
