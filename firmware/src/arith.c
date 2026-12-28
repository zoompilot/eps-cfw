/*
 * Copyright (c) 2026-, Zeph Leggett.
 *
 * This file is part of zoompilot and is licensed under the MIT License.
 * See the LICENSE.md file in the root directory for more details.
 *
 * Integer helpers: rounding, saturation, fixed point products, a divide, a checksum. Called from controller.c and from
 * the other regions. They write nothing. Region 1 (cave.h).
 *
 * The results are exact for every int32_t input and equal those of the functions of the same name in
 * spec/reference_model.py. The build uses -fwrapv, so signed overflow wraps; the model asserts that none happens.
 */
#include "cave.h"

/* x / 2^n, rounded toward zero. Negated as uint32_t so that INT32_MIN is exact too. */
NOINLINE int32_t rtz(int32_t x, int32_t n) {
  if (x < 0) {
    uint32_t m = (0u - (uint32_t)x) >> n;
    return (int32_t)(0u - m);
  }
  return x >> n;
}

/* a x b / 2^n, rounded toward zero, limited to +-(2^31 - 1). There is one function per shift count, because a 64-bit
 * shift by a variable would need libgcc. */
static NOINLINE int32_t mul_shr_n(int32_t a, int32_t b, int32_t n) {
  int64_t p = (int64_t)a * (int64_t)b;
  uint64_t m = (p < 0) ? ((uint64_t)0 - (uint64_t)p) : (uint64_t)p;
  uint32_t hi = (uint32_t)(m >> 32), lo = (uint32_t)m;
  if (n) { lo = (lo >> n) | (hi << (32 - n)); hi >>= n; }
  if (hi || lo > 0x7FFFFFFFu) lo = 0x7FFFFFFFu;
  return (p < 0) ? -(int32_t)lo : (int32_t)lo;
}
NOINLINE int32_t mul_shr0(int32_t a, int32_t b) { return mul_shr_n(a, b, 0); }
NOINLINE int32_t mul_shr8(int32_t a, int32_t b) { return mul_shr_n(a, b, 8); }
NOINLINE int32_t mul_shr14(int32_t a, int32_t b) { return mul_shr_n(a, b, 14); }
NOINLINE int32_t mul_shr16(int32_t a, int32_t b) { return mul_shr_n(a, b, 16); }

/* x limited to -m..m. */
NOINLINE int32_t ssat(int32_t x, int32_t m) { return sat(x, -m, m); }

/* |x|, at most m (m >= 0). */
NOINLINE int32_t iabs(int32_t x, int32_t m) {
  uint32_t u = (x < 0) ? (0u - (uint32_t)x) : (uint32_t)x;
  return (u > (uint32_t)m) ? m : (int32_t)u;
}

/* 2^24 / g, rounded down (g in 1..32767). */
NOINLINE int32_t recip24(int32_t g) { return (int32_t)udiv24(1u << GINV_SHIFT, (uint32_t)g); }

/* n / d, rounded down, for 0 <= n < 2^24 and 1 <= d <= 2^24: 25 steps of shift and subtract. */
NOINLINE uint32_t udiv24(uint32_t n, uint32_t d) {
  uint32_t q = 0, rem = 0;
  for (int32_t bit = 24; bit >= 0; bit--) {
    rem = (rem << 1) | ((n >> bit) & 1u);
    q <<= 1;
    if (rem >= d) {
      rem -= d;
      q |= 1u;
    }
  }
  return q;
}

/* The checksum of our CAN frames: the complement of the sum of 7 data bytes and both bytes of the ID. */
NOINLINE uint32_t tx_checksum(uint32_t addr, const volatile uint8_t *b) {
  uint32_t s = (addr >> 8) + (addr & 0xFFu);
  for (int32_t i = 0; i < 7; i++) s += b[i];
  return (~s) & 0xFFu;
}
