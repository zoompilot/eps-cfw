/*
 * Copyright (c) 2026-, Zeph Leggett.
 *
 * This file is part of zoompilot and is licensed under the MIT License.
 * See the LICENSE.md file in the root directory for more details.
 *
 * Regions 2 and 4 (cave.h): checks of the EPS, of our memory and of our output, and the torque limit. Most functions
 * here take the place of one in controller.c or arith.c and call the original for the part that has not changed.
 *
 * Region 2, 0x5B1DC..0x5BFE3, in call order:
 *   fw_tick_body_v53         one tick in angle mode or stock mode, for fw_tick_body
 *     scrub_v6               the calibration words in use, on every tick; calls stage_scrub for the rest
 *     state_ok_v53           state_ok, and the bounds of the state words that this file adds
 *     stage_v53              is the EPS in its normal state? Which assist setting does it run?
 *       scrub6               one word of the raised-torque block per call
 *     feedback_v53           stage_feedback, with a check of the angle that the reference starts from
 *     frame_slow_v53         frame_slow, then more page bytes
 *   write_permit_v6          the last step of every call: read the output back and check it; ends in write_permit
 *   mul_shr16_v53, interp_v53, interp_floor_v53     the same results as the originals, in fewer cycles
 *   sec_w                    part of sec_check, below
 * Region 4, 0x479F0..0x47FFF, the functions marked R4, called from steer():
 *   d_limit_v6               the torque limit of this tick, for d_limit
 *   sec_check                works the demand out a second time; called for stage_authority, which it calls at its end
 *
 * Writes: the state block, the slot, and in write_permit_v6 also stock's words RQ_CELL and DAMP_CELL, which it puts
 * back, and stock's fade gain and fault word after a second failure (hit_v6 in raised_torque.c).
 *
 * The enable block at CAL53_ADDR (12 bytes, not part of the main calibration) turns parts of this file on. Its bits are
 * EN_*. If the block is damaged all of them are off, no assist setting is known, and the torque limit is stock's.
 */
#include "cave.h"

/* The largest trim (TRIM_MAX, 1 deg) has to stay below the tolerance of the start gate (GATE_TOL16, 2.25 deg), so that
 * a trim at its limit can neither hold nor refuse a start. */
_Static_assert(TRIM_MAX < (GATE_TOL16 << 16), "TRIM_MAX must stay below GATE_TOL16");
#define CAL53_U16(off) (*(const volatile uint16_t *)(CAL53_ADDR + (off)))
#define CAL53_U32(off) (*(const volatile uint32_t *)(CAL53_ADDR + (off)))

/* rtz and ssat of arith.c, inlined: a call costs more cycles. */
static inline __attribute__((always_inline)) int32_t rtz_i(int32_t x, int32_t n) {
  if (x < 0) {
    uint32_t m = (0u - (uint32_t)x) >> n;
    return (int32_t)(0u - m);
  }
  return x >> n;
}
static inline __attribute__((always_inline)) int32_t ssat_i(int32_t x, int32_t m) { return sat(x, -m, m); }
#define rtz rtz_i
#define ssat ssat_i
#define INL53 static inline __attribute__((always_inline))
void stage_v53(const struct tick_in *in);
INL53 int32_t state_ok_v53(void);
int32_t feedback_v53(struct tick_in *in, int32_t *theta_a);
int32_t fw_tick_body_v53(struct tick_in *in);
void frame_slow_v53(const struct tick_in *in, int32_t ctr, int32_t page);
int32_t armed_bit(void);
void scrub_v6(int32_t v_raw, int32_t live);
void stage_telemetry(const struct tick_in *in, int32_t force);
void frame_slow(const struct tick_in *in, int32_t ctr, int32_t page);
NOINLINE void scrub6(void);                /* below */

/* Is the EPS in its normal state? Sets the flags v53f, the enable bits v53e and the assist setting set_id (0: unknown).
 * Runs on every tick. fw_tick_body_v53 does not steer while a flag is set whose EN_ bit is on.
 *   V53F_MODE       motor control in a backup mode, or a wrong motor speed scale. Stays until the next start.
 *   V53F_SERVICE    a service tool is connected, or a test or service function runs
 *   V53F_SET_BAD    the assist setting is missing, inconsistent or not in set_mask
 *   V53F_FINE_BAD   stock's fine zero of the motor position failed (used by feedback_v53)
 *   V53F_LIMP       stock limits the motor. For the telemetry; REQ_WORD, where it comes from, also sets SERVICE
 * v53f above V53F_ALL is a damaged byte and counts as MODE. Without a valid main calibration (cal_state 1) or a valid
 * enable block nothing is enabled and nothing else is written. Stock's cells are read here directly, once each, and not
 * through tick_in, which keeps the stack frame as it is. */
NOINLINE void stage_v53(const struct tick_in *in) {
  scrub6();                                /* one word on every call: a pass takes 18 calls, 72 ms */
  int32_t f = ST->v53f;
  f = f > V53F_ALL ? V53F_MODE : (f & V53F_MODE);      /* MODE is the only flag that stays */
  ST->v53f = (uint8_t)f;
  uint32_t en = CAL53_U16(4), mask = CAL53_U16(6);
  if (ST->cal_state != 1 || CAL53_U32(0) != CAL53_MAGIC || (en ^ CAL53_U16(8)) != 0xFFFFu ||
      (mask ^ CAL53_U16(10)) != 0xFFFFu || en > EN_ALL || mask > SET_MASK_ALL) {
    ST->v53e = 0;
    ST->v53e_hi = 0;
    ST->set_id = 0;                        /* no setting is known on this call, so the limit is not raised */
    return;
  }
  ST->v53e = (uint8_t)en;
  ST->v53e_hi = (uint8_t)(en >> 8);
  uint32_t req = RAM_U16(REQ_WORD);
  uint32_t limp = req & LIMP_BIT;
  /* Stock writes REQ_WORD anew on every pass, so one damaged pass may not end the steering: it has to be set on two
   * passes in a row. */
  uint32_t svc = (ST->req_l ? req : 0u) | RAM_U16(REQ_TEST) | RAM_U8(MIDPT_ARM);
  ST->req_l = (uint8_t)(req != 0);
  /* The scale of the motor speed. Stock writes it once at the start and compares it with nothing. If it is not the
   * value that this EPS's flash gives on two passes in a row, we do not steer until the next start. */
  uint32_t sw = RAM_U16(SPD_SCALE) != SPD_SCALE_OK;
  if (sw & ST->scl_l) f |= V53F_MODE;
  ST->scl_l = (uint8_t)sw;
  if (RAM_U8(MODE_E0) | RAM_U16(MODE_E45)) f |= V53F_MODE;
  uint32_t a45a = RAM_U8(SVC_A45A);
  svc |= RAM_U16(SVC_FCFD) | a45a | (RAM_U8(CCP_FLAGS) & CCP_CONNECTED) |
         RAM_U8(CCP_UNLOCK);
  if (svc) f |= V53F_SERVICE;
  uint32_t cfg = RAM_U32(CONFIG_WORD), sv = RAM_U32(SET_ID);
  int32_t ok = a45a == 0 && cfg != CONFIG_ERASED && (RAM_U8(ASSIST_MODE) & 1) && sv - 1 < SET_MAX &&
               RAM_U32(SET_OFF_A488) == (sv - 1) * SET_STRIDE_A488 &&
               RAM_U32(SET_OFF_A490) == (sv - 1) * SET_STRIDE_A490;
  if (!ok || !((mask >> sv) & 1)) f |= V53F_SET_BAD;
  if (RAM_U8(FINE_BAD) != 0 || in->abs_ok_b != 1) f |= V53F_FINE_BAD;
  if (limp) f |= V53F_LIMP;
  ST->v53f = (uint8_t)f;
  ST->set_id = (uint8_t)(ok ? sv : 0);
}

/* ---- the raised-torque block ------------------------------------------------------------------------------------- */
/* Check one 32-bit word of the block per call; stage_v53 calls this on every tick.
 *   word 0       the magic
 *   word 1       raise_mask << 16 | its complement; only settings in QUAL_SETS
 *   word 2       makes the sum of the block's 36 halfwords 0 (mod 2^16)
 *   words 4-9    the ceiling at the knots of AXIS6: 1..D_LIMIT_V6_MAX (2208)
 *   word 16      the speed at which the raise ends << 16 | the largest word of stock's torque table in this image
 *   word 17      two limits of taper_v6's runaway check: 32..0x7FFF and 70..600
 * The other words are read by nobody. A wrong value in them, or in word 16, is found by the sum at the end of the pass.
 * c6_ok becomes 1 after a clean pass. Any failure, and an impossible c6_ix, clears c6_ok and starts a new pass. The
 * torque limit is then not raised, and the runaway checks and the warning of taper_v6 are off. Steering goes on;
 * cal_state does not change. */
#define C6W(n)  (*(const volatile uint32_t *)(CAL6_ADDR + 4u * (uint32_t)(n)))
NOINLINE void scrub6(void) {
  uint32_t ix = ST->c6_ix;
  if (ix > CAL6_WORDS - 1) goto bad;
  uint32_t w = C6W(ix);
  uint32_t hh = w >> 16, lh = w & 0xFFFFu, acc = ST->c6_acc + hh + lh;
  if (ix == 0) {
    if (w != CAL6_MAGIC) goto bad;
  } else if (ix == CAL6_W_MASK) {
    if ((hh ^ lh) != 0xFFFFu || (hh & ~(uint32_t)QUAL_SETS) != 0) goto bad;
  } else if (ix == CAL6_W_TCWA) {
    if (hh - 32u > 0x7FFFu - 32u || lh - 70u > 600u - 70u) goto bad;
  } else if (ix - CAL6_W_CEIL < N_SPD) {
    if (w - 1u > (uint32_t)D_LIMIT_V6_MAX - 1u) goto bad;
  }
  if (ix == CAL6_WORDS - 1) {
    if ((acc & 0xFFFFu) != 0) goto bad;
    ST->c6_ok = 1;
    ix = 0;
    acc = 0;
  } else {
    ix++;
  }
  ST->c6_ix = (uint8_t)ix;
  ST->c6_acc = (uint16_t)acc;
  return;
bad:
  ST->c6_ok = 0;
  ST->c6_ix = 0;
  ST->c6_acc = 0;
}

/* state_ok, and the bounds of the state words that stage_v53 writes. */
INL53 int32_t state_ok_v53(void) {
  return state_ok() && ST->v53f <= V53F_ALL && ST->set_id <= SET_MAX &&
         ST->v53e_hi <= (EN_ALL >> 8);
}

/* stage_feedback, with a check of the angle that the reference starts from (EN_K).
 *
 * Until the reference is latched, stage_feedback takes the wheel's angle from stock's absolute position M_ABS. Stock's
 * fine zero after the start may have moved M_ABS. M_REL - M_OFFSET is the coarse angle, which does not move. If the
 * two differ by more than K_MOVED16 (1.5 deg), the coarse angle is used instead, provided that it can be trusted: the
 * confidence in->abs_ok_w is at least K_CONF_MIN, the offset within K_OFF_MAX, and the result fits 16 bits. If the fine
 * zero failed as well (V53F_FINE_BAD), the absolute angle is reported as bad and stage_feedback does not latch. A
 * smaller difference is normal: stock renews M_ABS only every 12 ms, which is a step or two on a moving wheel.
 *
 * There is no condition on the driver's torque here, on purpose: a hand on the wheel may not prevent engaging. Both
 * fields of tick_in get their values back after the call. */
NOINLINE int32_t feedback_v53(struct tick_in *in, int32_t *theta_a) {
  int32_t en = ST->v53e;
  int16_t m_abs0 = in->m_abs;
  uint8_t bad0 = in->abs_bad_b;
  if ((en & EN_K) && !ST->ref_latched) {
    int32_t off = RAM_S16(M_OFFSET);
    int32_t c = in->m_rel - off;
    int32_t fits = (uint32_t)(c + 32768) <= 65535u;
    if (in->abs_ok_w >= K_CONF_MIN && (uint32_t)(off + K_OFF_MAX) <= 2 * K_OFF_MAX && fits &&
        (uint32_t)(c - m_abs0 + K_MOVED16) > 2u * K_MOVED16) {
      in->m_abs = (int16_t)c;
      if (ST->v53f & V53F_FINE_BAD) in->abs_bad_b = 1;
    }
  }
  int32_t ok = stage_feedback(in, theta_a);
  in->m_abs = m_abs0;
  in->abs_bad_b = bad0;
  return ok;
}

/* frame_slow, with a page change before it and more page bytes after it. The checksum is a sum of bytes, so it moves by
 * the difference of the bytes that change.
 *
 * Before: with EN_T, the first frame with counter 1 after a restart of the counter carries page SPEED (spd_first). With
 * EN_M, a restart sets the sub-page counter tele_ix of page TRIM to 0.
 *
 * After, by page:
 *   IDENT   byte 4 = BUILD_ID_V6
 *   TRIM    byte 6: bit 0 learning, bits 7:5 v53f bits 2:0. With EN_M, tele_ix & 7 selects what else is in the page:
 *             3, 5    the page number becomes LIMIT. Byte 4 the assist setting; byte 5 env_k / 4, at most 255; byte 6:
 *                     bit 0 the limit is raised, bit 1 the raised-torque block is good, bit 2 ZONE, bit 3 TWIN (both
 *                     since the last such page), bits 5:4 the low two bits of rel_x, so the slow release (REL_X_SLOW,
 *                     4) shows as 0, bit 6 the wheel turns faster than 1.5 x rate_row + 5 deg/s, bit 7 the limit is
 *                     held down after a hand (rl_hi)
 *             7       bytes 4-5 the time since the start of this tick, in counts of TCNT_1; byte 6 bits 4:1 MEAS_PASS
 *             other   the trim, and the assist setting in byte 6 bits 4:1
 *   MOTOR   byte 6: bit 4 SET_BAD, bit 5 FINE_BAD, bit 7 LIMP
 *   SPEED   byte 4 bit 5: the warning of taper_v6 stands */
_Static_assert(RATE_K_Q16 > 0 && 65535LL * RATE_K_Q16 < (1LL << 31), "the rate comparison fits 32 bits");
_Static_assert(LIMIT_SUBPAGE0 == 3 && LIMIT_SUBPAGE1 == 5, "page LIMIT is on sub-pages 3 and 5");
NOINLINE void frame_slow_v53(const struct tick_in *in, int32_t ctr, int32_t page) {
  int32_t en = ST->v53e;
  if (en & EN_T) {
    int32_t sf = ST->spd_first;
    if (ctr == CTR_RESTART) sf = 1;
    else if (ctr != 1) sf = 0;
    ST->spd_first = (uint8_t)sf;
    if (sf && ctr == 1) page = PAGE_SPEED;
  }
  if ((en & EN_M) && ctr == CTR_RESTART) ST->tele_ix = 0;
  frame_slow(in, ctr, page);
  volatile uint8_t *b = ST->tx_slow;
  int32_t f = ST->v53f;
  int32_t ds = 0;                          /* sum of old - new over the changed bytes */
#define SETB(ix, nv) do { int32_t o_ = b[ix], n_ = (uint8_t)(nv); b[ix] = (uint8_t)n_; ds += o_ - n_; } while (0)
  if (page == PAGE_IDENT) {
    SETB(4, BUILD_ID_V6);
  } else if (!(en & EN_T)) {
    return;
  } else if (page == PAGE_TRIM) {
    int32_t b6 = (b[6] & 1) | ((f & 7) << 5);          /* learning, and three flags, on every sub-page */
    int32_t k = 1;
    if (en & EN_M) { k = ST->tele_ix & 7; ST->tele_ix = (uint8_t)((k + 1) & 7); }
    if (k != 7) {
      b6 |= ST->set_id << 1;
      if (k == 3 || k == 5) {
        int32_t f6 = ST->v6f, ek = ST->env_k >> 2, mw = in->motor_w;
        int32_t rate = (mw < 0 ? -mw : mw) >
                       (((int32_t)CAL_U16I(CAL_rate_row, in->v_raw) * RATE_K_Q16) >> 16) + RATE_OFF;
        SETB(1, (b[1] & ID_BYTE1_MASK) | (PAGE_LIMIT << 5));
        SETB(4, ST->set_id);
        SETB(5, ek > 255 ? 255 : ek);
        b6 = (f6 & V6F_RAISED) | ((ST->c6_ok == 1) << 1) | ((f6 & (V6F_ZONE | V6F_TWIN)) << 1) |
             ((ST->rel_x & 3) << 4) | (rate << 6) | (ST->rl_hi & 0x80);      /* rl_hi is 0 or -1 */
        ST->v6f = (uint8_t)(f6 & (V6F_RAISED | V6F_ON));
      }
    } else {
      int32_t pt = (uint16_t)(RAM_U16(TCNT_1) - in->tick_t0);
      SETB(4, pt >> 8);
      SETB(5, pt);
      b6 |= MEAS_PASS << 1;
    }
    SETB(6, b6);
  } else if (page == PAGE_MOTOR) {
    SETB(6, b[6] | ((f & (V53F_SET_BAD | V53F_FINE_BAD)) << 1) | ((f & V53F_LIMP) << 2));
  } else if (page == PAGE_SPEED) {
    SETB(4, b[4] | (((uint32_t)(int32_t)ST->warn >> 26) & 0x20));      /* warn is -1 while the warning stands */
  } else {
    return;
  }
#undef SETB
  b[7] = (uint8_t)(b[7] + ds);
}

/* ---- faster helpers ---------------------------------------------------------------------------------------------- */
/* mul_shr16 (arith.c), interp and interp_floor (controller.c) give the same results as these for any argument and any
 * calibration words, valid or not. Region 1 reaches these through 13 of its call literals. There are no loops, so the
 * time of a call has a fixed bound. */
#define FAST_ATTR __attribute__((noinline, optimize("O2")))
/* bits 47..16 of p */
INL53 uint32_t hl16(uint64_t p) { return ((uint32_t)(p >> 32) << 16) | ((uint32_t)p >> 16); }
/* |p| >> 16 is above 0x7FFFFFFF exactly when |p| >> 32 is above 0x7FFF. */
FAST_ATTR int32_t mul_shr16_v53(int32_t a, int32_t b) {
  int64_t p = (int64_t)a * (int64_t)b;
  if (p < 0) {
    uint64_t m = (uint64_t)0 - (uint64_t)p;
    if ((uint32_t)(m >> 32) > 0x7FFFu) {
      int32_t s = 0x7FFFFFFF;
      __asm__("" : "+r"(s));               /* keeps GCC from storing a second literal for the negative value */
      return -s;
    }
    return -(int32_t)hl16(m);
  }
  if ((uint32_t)((uint64_t)p >> 32) > 0x7FFFu) return 0x7FFFFFFF;
  return (int32_t)hl16((uint64_t)p);
}
/* The knot search without branches. Bit 4 - i of the mask is v >= axis[i + 1]. The original loop stops at the first i
 * for which that is false, which is the number of leading ones in the mask, whatever the axis words are. KNOT_IX gives
 * 4 x that number, the byte offset of the segment; 20 means past the last knot. */
_Static_assert(N_SPD == 6, "KNOT_IX is written for six knots");
static const uint8_t KNOT_IX[32] = {[16] = 4, 4, 4, 4, 4, 4, 4, 4, 8, 8, 8, 8, 12, 12, 16, 20};
#define KNOT_LAST (4u * (N_SPD - 1))
#define SPD_AX (CAL_ADDR + CAL_spd_axis)
#define RQ_OFF (CAL_spd_recip_q16 - CAL_spd_axis)
#define ATB(p, off) (*(const volatile int32_t *)((uintptr_t)(p) + (uintptr_t)(off)))   /* the word off bytes after p */
INL53 uint32_t knot_ix(uintptr_t ax, int32_t v) {
  uint32_t m = v >= ATB(ax, 4);
  m = (m << 1) | (uint32_t)(v >= ATB(ax, 8));
  m = (m << 1) | (uint32_t)(v >= ATB(ax, 12));
  m = (m << 1) | (uint32_t)(v >= ATB(ax, 16));
  m = (m << 1) | (uint32_t)(v >= ATB(ax, 20));
  return KNOT_IX[m];
}
/* sat(x, 0, Q16) */
INL53 int32_t satq(int32_t x) { return (uint32_t)x > (uint32_t)Q16 ? (int32_t)((uint32_t)(x >= 0) << 16) : x; }
/* y0 + mul_shr16(y1 - y0, f) for f in 0..Q16. |d| x f >> 16 is at most 2^31, and that only for d = -2^31 and f = Q16,
 * where mul_shr16 limits to -(2^31 - 1). */
INL53 int32_t lerp_i(int32_t y0, int32_t y1, int32_t f) {
  int32_t d = y1 - y0;
  if (d >= 0) return y0 + (int32_t)hl16((uint64_t)(uint32_t)d * (uint32_t)f);
  uint32_t r = hl16((uint64_t)(0u - (uint32_t)d) * (uint32_t)f);
  return y0 - (int32_t)(r - (r >> 31));
}
/* One table; p is the first word of its segment. st is 4, or 0 where the result is that word itself (past the last
 * knot, or exactly on a knot): then y1 = y0. fl and fr are the fractions from the left and from the right knot. */
FAST_ATTR int32_t lerp_v53(uintptr_t p, uint32_t st, int32_t fl) {
  int32_t y0 = ATB(p, 0), y1 = ATB(p, st);
  return lerp_i(y0, y1, fl);
}
FAST_ATTR int32_t lerp_floor_v53(uintptr_t p, uint32_t st, int32_t fl, int32_t fr) {
  int32_t y0 = ATB(p, 0), y1 = ATB(p, st);
  if (y1 < y0) { int32_t t = y0; y0 = y1; y1 = t; fl = fr; }
  return lerp_i(y0, y1, fl);
}
FAST_ATTR int32_t interp_v53(uint32_t tab, int32_t v_raw) {
  uintptr_t ax = SPD_AX;
  __asm__("" : "+r"(ax));                  /* one base register for the axis, the reciprocals and the table */
  uint32_t ix = knot_ix(ax, v_raw);
  uintptr_t a = ax + ix, p = a + (uintptr_t)(intptr_t)(int32_t)(tab - CAL_spd_axis);
  if (ix == KNOT_LAST) return ATB(p, 0);
  return lerp_v53(p, 4, satq((v_raw - ATB(a, 0)) * ATB(a, RQ_OFF)));
}
FAST_ATTR int32_t interp_floor_v53(uint32_t tab, int32_t v_raw) {
  uintptr_t ax = SPD_AX;
  __asm__("" : "+r"(ax));
  uint32_t ix = knot_ix(ax, v_raw);
  uintptr_t a = ax + ix, p = a + (uintptr_t)(intptr_t)(int32_t)(tab - CAL_spd_axis);
  int32_t dv;
  if (ix == KNOT_LAST || (dv = v_raw - ATB(a, 0)) == 0) return ATB(p, 0);
  int32_t rq = ATB(a, RQ_OFF);
  return lerp_floor_v53(p, 4, satq(dv * rq), satq((ATB(a, 4) - v_raw) * rq));
}

/* ---- one tick ---------------------------------------------------------------------------------------------------- */
/* fw_tick_body of controller.c, whose comments explain the steps, with scrub_v6, state_ok_v53, stage_v53 and
 * feedback_v53 in it. Returns whether a fault was seen on this call. */
NOINLINE int32_t fw_tick_body_v53(struct tick_in *in) {
  stage_magic();
  int32_t seen = ST->fault != 0;
  int32_t live = ST->mode_class != 0 || ST->armed != 0 || ST->steering != 0;
  int32_t v_raw = sat(in->speed, 0, SPEED_MAX_RAW);
  scrub_v6(v_raw, live);
  int32_t mode_prev = ST->mode_class;
  int32_t armed_prev = armed_bit();
  int32_t gap = 0;
  if (stage_ticks(in)) {
    gap = mode_prev == 1 || ST->armed != 0 || ST->steering != 0;
    seen |= ST->fault != 0;
    gap_reset();
    ST->mode_class = (uint8_t)mode_prev;
  }
  if (live && ST->cal_state == 1 && !state_ok_v53()) {
    ST->d_pre = 0;
    ST->id_flags = 0;
    state_fault(in->motor_w);
    stage_telemetry(in, 1);
    return seen | (ST->fault != 0);
  }
  int32_t fault_prev = ST->fault;
  int32_t slot_entry = in->slot_entry;
  ST->tx_pending = 0;
  stage_v53(in);
  in->v_raw = v_raw;
  /* V6F_ON: do the functions for the raised torque act at this speed? From FAR_V_RAW (40 km/h) up to SEAM_ON (3.5 km/h)
   * past ve, the speed at which the raise ends. A run that is steering keeps it on down to GAP_V_RAW (38.5 km/h) and up
   * to SEAM_OFF (5 km/h) past ve, so that it does not switch back and forth. */
  {
    int32_t f6 = ST->v6f, hold = (f6 & V6F_ON) && ST->steering, ve = (int32_t)(C6W(CAL6_W_LIM) >> 16);
    int32_t on = v_raw >= (hold ? GAP_V_RAW : FAR_V_RAW) && v_raw < ve + (hold ? SEAM_OFF : SEAM_ON);
    ST->v6f = (uint8_t)(on ? (f6 | V6F_ON) : (f6 & ~V6F_ON));
  }
  stage_intake(in);
  int32_t theta_a = 0;
  int32_t theta_ok = feedback_v53(in, &theta_a);
  int32_t gap_next = !path_next_tick(in);
  ST->d_pre = 0;
  ST->id_flags = 0;
  if (ST->mode_class == 0) {
    reset_loop(theta_ok, theta_a, in->motor_w);
    ST->steering = 0;
    ST->reason = R_NO_REQUEST;
    SET_SLOT_CONSUMED(slot_entry);
    ST->rel_x = 0;                         /* g_ok_v6 does not run in stock mode, and an old value may not wait here */
    SET_MON(slot_entry);
    if (armed_prev) stage_telemetry(in, 1);
    tx_restart();
    seen |= ST->fault != 0;
    if (gap_next) gap_reset();
    return seen;
  }
  /* the flags V53F_MODE, SERVICE and SET_BAD sit at the same bits as EN_J, EN_S and EN_G, which enable them */
  int32_t inhibit = gap_next || stock_inhibit(in) || (ST->v53f & ST->v53e & EN_INHIBIT) != 0;
  int32_t reason = stage_gate(in, inhibit);
  if (reason == R_STATE_FAULT) {
    state_fault(in->motor_w);
    stage_telemetry(in, 1);
    return seen | (ST->fault != 0);
  }
  if (inhibit) disarm();
  if (gap && reason != R_CAL_INVALID) reason = R_CALL_GAP;
  if (gap) disarm();
  if (reason != R_STEERING) {
    gate_to_zero(theta_ok, theta_a, reason, in->motor_w);
  } else {
    steer(in, theta_a);
  }
  int32_t closing = gap_next || (armed_prev && !armed_bit()) || (fault_prev == 0 && ST->fault != 0) || gap;
  stage_telemetry(in, closing);
  seen |= ST->fault != 0;
  if (gap_next) gap_reset();
  return seen;
}

/* ---- the last step of every call --------------------------------------------------------------------------------- */
/* write_permit_v6 runs right before stock's output stage 0x4A43A, on every call, whatever the control law does. fw_tick
 * calls it in place of write_permit, which runs at its end.
 *
 *  1. Three memory cells: SLOT, stock's damping term DAMP_CELL and stock's request RQ_CELL are read, written with all
 *     bits inverted, read, and written back. A bit that does not take the inverted value is a failure. No interrupt
 *     reads or writes these cells; everything that reads them runs in this same main loop.
 *  2. In angle mode (mode_class 1) our frames ask stock for nothing, so RQ_CELL and DAMP_CELL are close to 0 once
 *     stock's filters have settled. From the RQ_ARM-th call on (0.5 s), more than RQ_LIM is a failure. 18 is the most
 *     that was seen in a healthy EPS, at the worst hand-over.
 *  3. In stock mode camera_v6 holds the camera's request to stock's original torque line, because the table in the
 *     image is raised.
 *  4. In angle mode the word in SLOT, which stock takes next, is checked against what the law may have asked for.
 *     a and b are slot x G of this pass and of the last one, positive on the demand's side. x is |d_pre|, at most
 *     the limit, times the smallest gain, times 1024; 0 while not steering. A word is right if a <= x, or if it falls:
 *     a <= b - od. On the other side the same holds with x = 0. od = MON_LIM - 2 G is a little less than every normal
 *     step down: the slew step is floor(MON_LIM / G), and the release steps are 6 u or more, rounded up. The limit is
 *     lim6, which the law formed on this pass. Stock's own limit word takes its place if it is valid and lower on two
 *     passes in a row (lo6), since lim6 is formed from that word. The last pass's slot is this function's own copy
 *     (OUT_R, OUT_L). A word that follows one that the law did not write is not judged by that one.
 *
 * One wrong tick may be a damage that is gone on the next, so everything acts on the second wrong tick within WRONG_WIN
 * ticks (0.1 s). 1 and 2 share one counter (rb_n), 4 has its own (ow_n).
 *   1 and 2: hit_v6 sets stock's fault bit. No lane keeping until the ignition is off; power assist stays.
 *   4:       steering ends with R_SLEW. The slot becomes the law's word, or if that is the wrong one, the last right
 *            word one release step nearer to 0. While we are not steering, every wrong tick is put right at once.
 *
 * hit_v6, tail_v6 and camera_v6 are in raised_torque.c, because region 2 has no room. The parts jump on to one another
 * and do not return here. */
/* Test one 16-bit cell: x becomes its value, bad collects the bits that did not take the inverted value. */
#define RBC(a, x) do { \
    volatile int16_t *p_ = (volatile int16_t *)(uintptr_t)(a); \
    int32_t y_; \
    x = *p_; \
    y_ = ~x; \
    *p_ = (int16_t)y_; \
    bad |= *p_ ^ y_; \
    *p_ = (int16_t)x; \
    __asm__("" : "+r"(bad)); \
  } while (0)
void tail_v6(int32_t seen, int32_t bad);
void camera_v6(int32_t seen, int32_t bad, int32_t rq, int32_t o);
/* Our copy of the last slot, in the state word fp_b. OUT_R: the last word read from SLOT that was not noted as wrong.
 * OUT_L: the same again if the law wrote it, its complement if not. Any other value means that the pair is damaged. */
#define OUT_R (((int16_t *)(void *)&ST->fp_b)[0])
#define OUT_L (((int16_t *)(void *)&ST->fp_b)[1])
NOINLINE void write_permit_v6(int32_t seen) {
  int32_t bad = 0, sl, dp, rq;
  RBC(SLOT, sl);
  RBC(DAMP_CELL, dp);
  RBC(RQ_CELL, rq);
  int32_t p = OUT_R, l = p ^ OUT_L;
  OUT_R = OUT_L = (int16_t)sl;
  if (ST->mode_class != 1) {
    camera_v6(seen, bad, rq, sl + dp);
    return;
  }
  {
    int32_t sc = ST->slot_consumed, own = -(sl != sc), g = RAM_S16(G_ADDR), d = ST->d_pre,
            L = RAM_S16(STOCK_LIM), x = 0;
    if ((uint32_t)(l + 1) > 1u) p = 0;             /* a damaged pair counts as 0 */
    int32_t a = sl * g, b = p * g, od = MON_LIM - 2 * g;
    if (d > 0) { a = -a; b = -b; }
    else d = -d;
    if (ST->steering) {
      int32_t lw = ST->lim6, lo = 1 <= L && L < lw;
      if (!(lo & ST->lo6)) L = lw;
      ST->lo6 = (uint8_t)lo;
      x = ((imin(d, L) * imin(imin(ST->g_auth, ST->gl), ST->gh)) >> 16) << 10;
    }
    int32_t ow = ST->ow_n;
    /* The law's word stands in SLOT and did not on the last pass: that word is no measure for it. */
    if (l & ~own) a = 0;
    int32_t on = ST->steering;    /* 0 on every pass after an end */
    /* Not steering: whatever the law did not write is wrong, a weaker word too. */
    if (own & (on - 1)) a = 0x7FFFFFFF;
    if (a >= 0 ? (a > x && a > b - od) : (a < b + od)) {
      /* While not steering, every wrong tick is put right at once and none of them is an end. */
      if (on) {
        if (ow == 0) {                             /* the first: noted; the word before it stays the measure */
          ow = WRONG_WIN + 1;
          sl = p;
          goto noted;
        }
        ST->fault = R_SLEW;
        ST->armed = 0;
        ST->steering = 0;
        ST->v6f = (uint8_t)(ST->v6f | V6F_OUT);
      }
      /* The end: the law's own word of this pass. If that is the wrong one, or steering is over already: one release
       * step down from the last right word, on every wrong tick until 0. */
      sl = sc;
      if (own == 0 || on == 0) {
        int32_t rr = imax(ST->rl_rel_slot, 1);
        sl = (p > rr) ? p - rr : (p < -rr) ? p + rr : 0;
      }
      RAM_S16(SLOT) = (int16_t)sl;
      SET_SLOT_CONSUMED(sl);
      SET_MON(sl);
    }
noted:
    OUT_R = (int16_t)sl;
    OUT_L = (int16_t)(sl ^ own);
    ST->ow_n = (uint8_t)(ow - (ow != 0));
  }
  int32_t n = ST->rq_n;
  if (n < RQ_ARM) ST->rq_n = (uint8_t)(n + 1);
  else if ((uint32_t)(rq + RQ_LIM) > 2u * RQ_LIM || (uint32_t)(dp + RQ_LIM) > 2u * RQ_LIM) bad = 1;
  tail_v6(seen, bad);
}

/* ---- the calibration words in use -------------------------------------------------------------------------------- */
/* scrub_v6(v_raw, live) gives the same verdict and leaves the same state as stage_scrub(v_raw, live) in controller.c,
 * in fewer cycles. stage_scrub walks its lists one row at a time. Here the words of STEER_WORDS are compared in runs
 * over region 1's row table (R1_CAL_ROWS: lowest value and span) and the calibration, both in address order; then come
 * the knots of KNOT_TABLES around this speed. stage_scrub(v_raw, 0) does the rest: the input words, the rotation and
 * the sum.
 *
 * A word x is in range if u = x - lo <= span (unsigned). span is below 2^31, so that is bit 31 of u | (span - u) being
 * 0, and the bits of many words can be collected with OR. gen_consts.py makes RUNS6 and KNOTS6 from the same rows as
 * STEER_WORDS and KNOT_TABLES. */
#define R1ROW(k) ((const struct cal_row *)(uintptr_t)R1_CAL_ROWS + (k))
#define CW(off) ((const volatile uint32_t *)(uintptr_t)(CAL_ADDR + (off)))
#define INL6 static inline __attribute__((always_inline))
INL6 uint32_t out_of(uint32_t x, uint32_t lo, uint32_t span) { uint32_t u = x - lo; return u | (span - u); }
static const uint8_t RUNS6[] = SCRUB6_RUNS;            /* {first row, offset / 4, words}, ...: rows of one word each */
static const uint8_t KNOTS6[] = SCRUB6_KNOTS;          /* rows of KNOT_TABLES */
NOINLINE void scrub_v6(int32_t v_raw, int32_t live) {
  if (live && ST->cal_state == 1) {
    uint32_t d_max = (uint32_t)CAL_S32(CAL_d_max), acc = out_of(d_max, 1u, STOCK_OUT_CLAMP - 1u);
    const uint8_t *t = RUNS6;
    do {
      const struct cal_row *r = R1ROW(t[0]);
      const volatile uint32_t *p = CW((uint32_t)t[1] << 2);
      int32_t n = t[2];
      do { acc |= out_of(*p++, (uint32_t)r->lo, r->span); r++; } while (--n);
      t += 3;
    } while (t != RUNS6 + sizeof RUNS6);
    const volatile uint32_t *q = CW(CAL_spd_axis), *m = CW(CAL_i_max_q16);
    int32_t n = N_SPD;
    do { acc |= out_of(*q++, SCRUB6_AXIS) | out_of(*m++, 0u, d_max << 16); } while (--n);
    if ((int32_t)acc < 0) goto bad;                 /* the axis is good from here on */
    int32_t seg = segment(v_raw), last = seg >= N_SPD - 1;
    if (!last) acc = out_of(*(CW(CAL_spd_recip_q16) + seg), SCRUB6_RECIP);
    t = KNOTS6;
    do {
      const struct cal_row *r = R1ROW(*t++);
      uint32_t lo = (uint32_t)r->lo, sp = (ROW_KINDOF(r) == ROW_S32) ? r->span : d_max - lo;
      const volatile uint32_t *p = CW(ROW_OFF(r)) + seg;
      acc |= out_of(p[0], lo, sp) | out_of(p[last ? 0 : 1], lo, sp);
    } while (t != KNOTS6 + sizeof KNOTS6);
    if ((int32_t)acc < 0) goto bad;
  }
  stage_scrub(v_raw, 0);
  return;
bad:
  ST->cal_state = 2;
}

/* ---- region 4: the torque limit ---------------------------------------------------------------------------------- */
/* The limit is raised on every assist setting 1..10, so "is this setting in QUAL_SETS" is "is it known". state_ok_v53
 * has checked set_id <= SET_MAX before stage_gate runs. */
_Static_assert(QUAL_SETS == 0x7FE && SET_MAX == 10, "RAISED_CODE: (QUAL_SETS >> sid) & 1 for sid 0..10");
#define RAISED_CODE(sid) ((uint32_t)((sid) != 0))
#define C6TAB(n) ((const volatile int32_t *)(CAL6_ADDR + 4u * (uint32_t)(n)))
#define R4 __attribute__((section(".text4")))
static const int32_t STK6[N_SPD] = STK6_INIT;
/* A row over the code's speed axis AXIS6 at speed v (0..600): flat below the first and from the last knot, and between
 * two knots rounded down like interp_floor. RECIP6 is 65520 / segment width, so (v - a0) x f is below 2^16. The
 * difference of two words of a valid table is below 2^12, so the product is below 2^28 and not negative, and the shift
 * rounds down. */
static const uint8_t AXIS6[N_SPD] = AXIS6_INIT;
static const uint16_t RECIP6[N_SPD - 1] = RECIP6_INIT;
_Static_assert(AXIS6_0 == 40 && AXIS6_1 == 80 && AXIS6_2 == 90 && AXIS6_3 == 120 && AXIS6_4 == 160 && AXIS6_5 == 240,
               "row6 has these knots written out");
INL6 int32_t row6(const volatile int32_t *tab, int32_t v) {
  v = imin(v, 240);
  int32_t i = (v < 90) ? (v >= 80) : (v < 120) ? 2 : 3 + (v >= 160);
  int32_t a0 = AXIS6[i], y0 = tab[i], y1 = tab[i + 1], f = RECIP6[i];
  if (v <= a0) return y0;
  if (y1 >= y0) return y0 + (((y1 - y0) * ((v - a0) * f)) >> 16);
  return y1 + (((y0 - y1) * ((AXIS6[i + 1] - v) * f)) >> 16);
}

/* The torque limit of this tick, in place of d_limit: min(d_max, max(row(v), STK_FLOOR), stock's own limit word).
 *
 * The row is the ceiling in the raised-torque block if the raise applies, else STK6, the code's copy of stock's line.
 * The raise applies if the assist setting is known and in the block's mask, the block has passed its check (c6_ok),
 * stock's limit word is valid, no hand holds the limit down (rl_hi), and the speed is below the end of the raise.
 *
 * Stock's limit word is valid from 1 up to the largest word of the image's own table. A larger one is damaged; then the
 * limit is STK6 at every speed, never the raised one.
 *
 * After the driver has overruled us (gh below 1, or law_latched), rl_hi is -1 and the limit stays at STK6 until
 * taper_v6 sees the wheel back at the reference. This function reads the value of the last tick.
 *
 * Runs on every tick of steering, before stage_clamp_v6 and stage_loop. The result is at most D_LIMIT_V6_MAX (2208). */
R4 NOINLINE void d_limit_v6(struct tick_in *in) {
  int32_t v = in->v_raw;
  int32_t L = in->stock_lim;
  uint32_t lw = C6W(CAL6_W_LIM);      /* speed at which the raise ends << 16 | largest word of the image's own table */
  int32_t own = 1 <= L && L <= (int32_t)(lw & 0xFFFFu);
  if (!own) L = D_LIMIT_V6_MAX;                                    /* no limit from stock: STK6 below is the limit */
  int32_t sid = ST->set_id;
  int32_t raised = (int32_t)(RAISED_CODE(sid) & (ST->c6_ok == 1) & (C6W(CAL6_W_MASK) >> (16 + sid)));
  const volatile int32_t *row = STK6;
  if (raised && own && ST->rl_hi >= 0 && v < (int32_t)(lw >> 16)) {
    row = C6TAB(CAL6_W_CEIL);
  }
  int32_t m = imin(CAL_S32(CAL_d_max), imax(row6(row, v), STK_FLOOR));
  int32_t dl = imin(m, L);
  in->dlim = dl;
  ST->lim6 = (int16_t)dl;                                          /* for write_permit_v6 */
  in->stock_binds = L < m;
  /* the driver overrules us */
  if (ST->gh < Q16 || ST->law_latched) ST->rl_hi = -1;
  ST->v6f = (uint8_t)((ST->v6f & ~V6F_RAISED) | raised);
}

/* ---- region 4: the second computation ---------------------------------------------------------------------------- */
/* sec_check works out the demand a second time, from the same inputs and with other expressions than the law. It covers
 * one part per tick: the demand on every other tick, and the feed-forward and the integrator in turn on the ticks
 * between. A difference is a wrong tick, and so is, on any tick, an integrator more than 2 u larger than the own copy.
 * The second wrong tick within WRONG_WIN ticks (0.1 s) sets tc_ctr so high that track_check, later on the same tick,
 * ends the steering with TRACK_FAULT.
 *
 * steer() calls it in place of stage_authority, which it calls at its end. It writes its own four words and tc_ctr
 * only.
 *   SEC_I   own copy of the integrator
 *   SEC_H   the oldest wheel speed
 *   SEC_P   whose turn it is
 *   SEC_N   ticks left in which a second wrong one counts
 * In the functions below: p the address of the axis word of the knot below this speed, f the fraction from there (Q16),
 * e the angle error (A), i the integrator before this tick's step. The difference they return is 0 if all is well. */
#define SEC_I ST->sec_i
#define SEC_H ST->sec_h
#define SEC_P ST->sec_p
#define SEC_N ST->sec_n
#define CB(off) (*(const volatile int32_t *)(c + (off) - CAL_i_step_max_q16))  /* one calibration word */
#define LK(off) lerp_v53(p + (off) - CAL_spd_axis, 4, f)                       /* a table at this speed */
#define LM(off, x) sec_lm(p + (off) - CAL_spd_axis, x, f)                      /* a table at this speed, times x */
#define BASE uintptr_t c = CAL_ADDR + CAL_i_step_max_q16; __asm__("" : "+r"(c))
/* iabs(x, 0x7FFFFFFF), inlined */
INL6 int32_t abs6(int32_t x) { uint32_t u = (x < 0) ? 0u - (uint32_t)x : (uint32_t)x; return (int32_t)(u - (u >> 31)); }

R4 NOINLINE int32_t sec_lm(uintptr_t p, int32_t x, int32_t f) { return mul_shr16_v53(lerp_v53(p, 4, f), x); }

/* The wheel's speed over 12 ticks, rounded: the low-pass of stage_loop. The weights are 17 12 9 7 5 4 3 2 2 1 1 1,
 * newest first. */
NOINLINE int32_t sec_w(void) {
  const volatile int16_t *h = ST->wop_h;
  int32_t h0 = h[0], h1 = h[1], h2 = h[2], h3 = h[3], h4 = h[4], w = SEC_H, x, y;
  y = h2 + h1 + 2 * h0;
  x = h[5]; x += h4 + h3 + h1 + 2 * y;
  y = h[6]; w += y; y += h[7]; y += h[8]; y += h3 + 2 * x;
  w += h[9]; w += h[10]; w += h4 + h3 + h2 + h0 + 2 * y;
  return rtz(w + (w < 0 ? -32 : 32), 6);
}

/* The demand. */
R4 NOINLINE int32_t sec_d(uintptr_t p, int32_t f, int32_t e, int32_t i, const struct tick_in *in) {
  BASE;
  int32_t w = sec_w();
  int32_t d = ssat(LM(CAL_kpo_q16, e) + mul_shr16_v53(ST->v_q8, CB(CAL_rate_a2w_q8)), CB(CAL_w_ref_max));
  d = LM(CAL_kpi_q16, ssat(d + w, CB(CAL_ew_sat))) + rtz(i, 16) + in->ff;
  if (ST->tcf && (in->driver_t < 0 ? d < 0 : d > 0)) d = 0;    /* the hand turns to the reference, the demand away */
  return d + ST->stall_s - ST->d_pre;
}

/* The feed-forward. From 40 km/h up its cap is the same at every knot, so the word at 60 km/h stands for all of them;
 * below that it comes from the table as in stage_ff. stage_ff's last limit, auth_d, is left out: 2208 u is more than
 * the terms can reach (862 + 450 u). */
R4 NOINLINE int32_t sec_ff(uintptr_t p, int32_t f, const struct tick_in *in) {
  BASE;
  int32_t v = ST->v_q8;
  int32_t a = LM(CAL_ks_q16, rtz(ST->r_q8, 8)) +
              LM(CAL_kf_d, ssat(mul_shr16_v53(v << 8, CB(CAL_ff_knee_recip_q24)), Q16));
  a = ssat(a, in->v_raw >= 80 ? CB(CAL_ffcap_d + 12)
              : f == 0 ? ATB(p + CAL_ffcap_d - CAL_spd_axis, 0)
                       : lerp_floor_v53(p + CAL_ffcap_d - CAL_spd_axis, 4, f,
                                        (ATB(p, 4) - in->v_raw) * ATB(p, 24))) +
      ssat(LM(CAL_kv_q16, v), CB(CAL_kv_sat));
  return ssat(a, in->dlim) - in->ff;
}

/* The integrator: one step from the own copy to what it has to be now. */
R4 NOINLINE int32_t sec_i(uintptr_t p, int32_t f, int32_t e, int32_t i, const struct tick_in *in) {
  BASE;
  int32_t d = ST->d_pre, L = in->dlim, n = ST->i_q16;
  if (e < 0) { i = -i; d = -d; e = -e; n = -n; }    /* mirrored, so that the error is not negative */
  if (abs6(in->driver_t) <= CB(CAL_t_freeze) && abs6(ST->v_q8) <= CB(CAL_v_freeze_q8) && (d <= L || e == 0) &&
      (ST->g_auth & ST->gh & Q16) && !(ST->law_latched | ST->tcf | ST->stall_s)) {
    int32_t s = imin(LK(CAL_ki_q16) * imin(e, E_INT_SAT), CB(CAL_i_step_max_q16));
    if (i < 0 && e > I_FAST_E_A) s = imin(s * I_FAST, -i);
    i += s;
  }
  return ssat(i, imin(LK(CAL_i_max_q16), L << 16)) - n;
}

R4 NOINLINE void sec_check(const struct tick_in *in) {
  int32_t v = in->v_raw, h = ST->wop_h[WOP_NH - 1], n = SEC_P + 1, wn = SEC_N;
  SEC_P = (uint8_t)n;
  if (ST->g_auth == 0) { SEC_I = 0; SEC_H = (int16_t)h; wn = 0; }    /* first tick of steering: reset_loop has run */
  /* Past 400 deg the lock taper may stop the integrator: no comparison there. */
  if (abs6(ST->theta16) <= SEC_TURN16) {
    uintptr_t p = CAL_ADDR + CAL_spd_axis;
    int32_t i = SEC_I, r = ST->r_q8, sp = ST->v_q8, b;
    if (v >= 40) p += 4;
    if (v >= 80) p += 4;
    if (v >= 120) p += 4;
    if (v >= 160) p += 4;
    if (v >= 240) { v = 240; p += 4; }
    int32_t f = (v - *(const volatile int32_t *)p) * *(const volatile int32_t *)(p + 24);
    /* the angle that the law uses is the wheel's with the trim */
    int32_t e = r / 256 - ST->theta16 * A_PER_M16 - ST->trim_app * A_PER_M16 / 256;
    if (sp < 0) { r = -r; sp = -sp; }
    /* the reference has crossed 0 on this tick */
    if (r > 0 && r < sp && sp > *(const volatile int32_t *)(CAL_ADDR + CAL_v_freeze_q8)) i = ssat(i, I_ZC << 16);
    if (ST->law_latched) i = 0;
    b = (n & 1) ? sec_d(p, f, e, i, in) : (n & 2) ? sec_ff(p, f, in) : sec_i(p, f, e, i, in);
    if (b || abs6(ST->i_q16) - abs6(i) > 2 << 16) {
      if (wn != 0) ST->tc_ctr = (uint16_t)(TC_CTR_BOUND);
      wn = WRONG_WIN + 1;
    }
    SEC_N = (uint8_t)(wn - (wn != 0));
  }
  SEC_I = ST->i_q16;
  SEC_H = (int16_t)h;
  stage_authority(in);
}
