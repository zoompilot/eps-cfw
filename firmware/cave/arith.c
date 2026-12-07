/*
 * Copyright (c) 2026-, Zeph Leggett.
 *
 * This file is part of zoompilot and is licensed under the MIT License.
 * See the LICENSE.md file in the root directory for more details.
 *
 * WP6: the spec's integer helpers (angle_ref_mazda.py top of file), bit-exact on the whole s32 domain where the spec
 * defines them. Built with -fwrapv: every s32 add/sub/mul wraps instead of being undefined; the spec proves (check())
 * that none of its own operations overflow, so wrapping is never observed on spec inputs. No division anywhere.
 */
#include "cave.h"

/* rtz(x, n): signed shift right rounding toward zero. Negation is done on uint32 so x = INT32_MIN is also exact
 * (spec: -((-x) >> n) if x < 0 else x >> n). */
NOINLINE int32_t rtz(int32_t x, int32_t n) {
  if (x < 0) {
    uint32_t m = (0u - (uint32_t)x) >> n;
    return (int32_t)(0u - m);
  }
  return x >> n;
}

/* mul_shr(a, b, n): 64-bit product (dmuls.l), rtz shift by n, saturated to +-S32_MAX (symmetric). One function per
 * shift count so every 64-bit shift is by a constant (a variable 64-bit shift would need libgcc). */
#define MUL_SHR_BODY(N)                                                       \
  int64_t p = (int64_t)a * (int64_t)b;                                        \
  uint64_t m = (p < 0) ? ((uint64_t)0 - (uint64_t)p) : (uint64_t)p;           \
  m >>= (N);                                                                  \
  if (m > (uint64_t)0x7FFFFFFF) m = (uint64_t)0x7FFFFFFF;                     \
  return (p < 0) ? -(int32_t)(uint32_t)m : (int32_t)(uint32_t)m;

NOINLINE int32_t mul_shr0(int32_t a, int32_t b) { MUL_SHR_BODY(0) }
NOINLINE int32_t mul_shr8(int32_t a, int32_t b) { MUL_SHR_BODY(8) }
NOINLINE int32_t mul_shr14(int32_t a, int32_t b) { MUL_SHR_BODY(14) }
NOINLINE int32_t mul_shr16(int32_t a, int32_t b) { MUL_SHR_BODY(16) }

/* sat(x, lo, hi): lo if x < lo else hi if x > hi else x (spec order: the lower bound is tested first). */
NOINLINE int32_t sat(int32_t x, int32_t lo, int32_t hi) {
  if (x < lo) return lo;
  if (x > hi) return hi;
  return x;
}

/* ssat(x, m): symmetric saturation to +-m. */
NOINLINE int32_t ssat(int32_t x, int32_t m) { return sat(x, -m, m); }

/* iabs(x, m): |x| saturated to m (m >= 0); |INT32_MIN| = 2^31 > m always. */
NOINLINE int32_t iabs(int32_t x, int32_t m) {
  uint32_t u = (x < 0) ? (0u - (uint32_t)x) : (uint32_t)x;
  return (u > (uint32_t)m) ? m : (int32_t)u;
}

NOINLINE int32_t imin(int32_t a, int32_t b) { return (b < a) ? b : a; }
NOINLINE int32_t imax(int32_t a, int32_t b) { return (b > a) ? b : a; }

/* recip24(g): floor(2^24 / g) by the spec's 25-step restoring shift-subtract (g in 1..32767). No divide unit. */
NOINLINE int32_t recip24(int32_t g) {
  uint32_t num = 1u << GINV_SHIFT, q = 0, rem = 0;
  for (int32_t bit = GINV_SHIFT; bit >= 0; bit--) {
    rem = (rem << 1) | ((num >> bit) & 1u);
    q <<= 1;
    if (rem >= (uint32_t)g) {
      rem -= (uint32_t)g;
      q |= 1u;
    }
  }
  return (int32_t)q;
}

/* Revision 2.5.2: udiv24(n, d) = floor(n / d) for 0 <= n < 2^24 and 1 <= d <= 2^24, by the same restoring
 * shift-subtract (24 steps; rem < 2 d <= 2^25). Init only (cross_ok, the release rule's two ceilings). */
NOINLINE uint32_t udiv24(uint32_t n, uint32_t d) {
  uint32_t q = 0, rem = 0;
  for (int32_t bit = 23; bit >= 0; bit--) {
    rem = (rem << 1) | ((n >> bit) & 1u);
    q <<= 1;
    if (rem >= d) {
      rem -= d;
      q |= 1u;
    }
  }
  return q;
}

/* rate_limit(s_req, s_prev, rl): sat(s_req, s_prev - rl, s_prev + rl). The only rate limit in the system. */
NOINLINE int32_t rate_limit(int32_t s_req, int32_t s_prev, int32_t rl) {
  return sat(s_req, s_prev - rl, s_prev + rl);
}

/* tx_checksum(addr, b[0..6]): ~(sum(b) + (addr >> 8) + (addr & 0xFF)) & 0xFF. */
NOINLINE uint32_t tx_checksum(uint32_t addr, const volatile uint8_t *b) {
  uint32_t s = (addr >> 8) + (addr & 0xFFu);
  for (int32_t i = 0; i < 7; i++) s += b[i];
  return (~s) & 0xFFu;
}
