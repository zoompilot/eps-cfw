/*
 * Copyright (c) 2026-, Zeph Leggett.
 *
 * This file is part of zoompilot and is licensed under the MIT License.
 * See the LICENSE.md file in the root directory for more details.
 *
 * Revision 3.3 (V5.3) region 2: the code V5.3 adds, linked at R2_ORG (0x5B200, the erased stock run 0x5B1CC-0x5BFFF)
 * against region 1's symbols (V5.2's cave.elf, --just-symbols). Region 1 is V5.2's cave byte for byte except two
 * call-target literals (consts.R2_LITERALS): fw_tick calls fw_tick_body_v53 instead of fw_tick_body, and
 * stage_telemetry calls frame_slow_v53 instead of frame_slow. Everything else, every monitor included, runs from
 * region 1 unchanged: the functions below call it.
 *
 *   fw_tick_body_v53  V5.2's fw_tick_body, plus: a detected call gap zeroes auth_n; state_ok_v53 for state_ok;
 *                     stage_v53 after the state check; feedback_v53 for stage_feedback; the V5.3 inhibit beside
 *                     stock_inhibit (STOCK_INHIBIT, disarm: a fresh STANDBY is needed to steer again)
 *   stage_v53         items I, J, S, G and the FINE_BAD / LIMP flags (spec AngleRef.stage_v53)
 *   state_ok_v53      state_ok plus the bounds of the V5.3 state words
 *   feedback_v53      item K (rewrites the latch's two inputs only while the reference is not latched, restores them
 *                     after stage_feedback) and item A (redoes the trim step with A's speed gate and k = 1)
 *   frame_slow_v53    frame_slow, then IDENT byte 4 = BUILD 0x15 and (item T) the V5.3 bits in TRIM / MOTOR byte 6;
 *                     rc4: item S (SPEED page on a run's first counter-1 frame), item M (measurement sub-pages on the
 *                     TRIM-id slot, EN_M) and item I's AUTH_HELD on SPEED bit 20
 *   iabs_5a           rc4 item 5a (EN_U), build_i form: stage_loop's iabs literal 0x4DA20; 4|e| for the unwind
 *                     compare (so |e| > 80 there), iabs otherwise
 *   mul_shr16_v53, interp_v53, interp_floor_v53   rc4 build_i S2 (cycle review var r2g): region 1's helpers, the same
 *                     expressions without loops, reached through 13 region-1 call literals
 * With every v53_en bit clear, or the cal53 block invalid, each function computes exactly what V5.2 did (IDENT's
 * BUILD byte aside).
 * V6 (V6_IMPL_SPEC revision 2, V6-L2): only these changes. V6-T1: IDENT byte 4 = BUILD_ID_V6 (0x16), and with EN_T and
 * EN_M the TRIM-id sub-pages k = 3 and 5 carry page 6 (LIMIT). V6-C5: scrub6 (D19: in this region) is called from stage_v53's
 * first statement (D05 step 9 is withdrawn, D08 item 4). V6-C8 is withdrawn (D08a): rel_x = 0 in fw_tick_body_v53's
 * mode_class == 0 arm (D08 item 5). D08 item 6.4: stage_v53's early return also writes set_id = 0. V6-I1:
 * AUTH_LOST_BELOW is 2560 (gen_consts.h, no code change).
 */
#include "cave.h"

/* HAZARDS R-A3: the trim bound (TRIM_MAX, 1 deg) below the engage gate (GATE_TOL16, 2.25 deg); the calibration's
   latch_tol16 is checked between them by consts.serialise_cal53 when item A is on. No code. */
_Static_assert(TRIM_MAX < (GATE_TOL16 << 16), "R-A3: TRIM_MAX must stay below GATE_TOL16");
#define CAL53_U16(off) (*(const volatile uint16_t *)(CAL53_ADDR + (off)))
#define CAL53_U32(off) (*(const volatile uint32_t *)(CAL53_ADDR + (off)))

/* cycle review: arith.c's rtz and ssat, inlined (same expressions) */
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
NOINLINE void scrub6(void);                /* V6-C5, below (D19: moved here from region 3) */
#if V6_COND_STEP9
#error "D05 step 9 is withdrawn (D08 item 4: tx_send's page hand-back stalls a scrub on slow frames)"
#endif

/* Spec AngleRef.stage_v53. v53f's latch (V6: MODE alone, item I is out) lives in the kept last word: a value above V53F_ALL is read as
 * latched. Without a valid calibration (cal_state != 1) or a valid cal53 block, v53e = v53e_hi = 0: every item off, nothing else
 * written. Every cell is read once, directly (not in the entry snapshot: no stack growth). */
NOINLINE void stage_v53(const struct tick_in *in) {
  scrub6();                                /* V6-C5: one cal6 word on every call (pass 72 ms; a flip found within 36 calls) */
  int32_t f = ST->v53f;
  f = f > V53F_ALL ? V53F_MODE : (f & V53F_MODE);      /* V6: item I is out, so MODE is the only latch */
  ST->v53f = (uint8_t)f;
  uint32_t en = CAL53_U16(4), mask = CAL53_U16(6);
  if (ST->cal_state != 1 || CAL53_U32(0) != CAL53_MAGIC || (en ^ CAL53_U16(8)) != 0xFFFFu ||
      (mask ^ CAL53_U16(10)) != 0xFFFFu || en > EN_ALL || mask > SET_MASK_ALL) {
    ST->v53e = 0;
    ST->v53e_hi = 0;
    ST->set_id = 0;                        /* D08 6.4: no live set decode on this call, so no set (not raised) */
    return;
  }
  ST->v53e = (uint8_t)en;
  ST->v53e_hi = (uint8_t)(en >> 8);
  uint32_t req = RAM_U16(REQ_WORD);
  uint32_t limp = req & LIMP_BIT;
  /* REQ_WORD is the one watched cell the factory writes anew on every pass: one damaged pass may not end the steering, so it needs two in a row (note 7) */
  uint32_t svc = (ST->req_l ? req : 0u) | RAM_U16(REQ_TEST) | RAM_U8(MIDPT_ARM);
  ST->req_l = (uint8_t)(req != 0);
  /* the motor speed's scale (RAM, written once at start, compared by nobody): two looks in a row other than the value this EPS's flash gives end our steering until the next start */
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
               RAM_U32(SET_OFF_A488) == (sv - 1) * SET_STRIDE_A488 && RAM_U32(SET_OFF_A490) == (sv - 1) * SET_STRIDE_A490;
  if (!ok || !((mask >> sv) & 1)) f |= V53F_SET_BAD;
  if (RAM_U8(FINE_BAD) != 0 || in->abs_ok_b != 1) f |= V53F_FINE_BAD;
  if (limp) f |= V53F_LIMP;
  ST->v53f = (uint8_t)f;
  ST->set_id = (uint8_t)(ok ? sv : 0);
}

/* ---- V6-C5: scrub6, one cal6 word per call (D19: in region 2, called only from stage_v53) --------------------------------
 * Word c6_ix (0..17): both halfwords into c6_acc; its rule (word 0: == magic; words 4-9: 1..2208; word 17: high half 32..0x7FFF, low half 70..600; every other word: none, the
 * sum below finds a wrong value of a word nobody reads by the end of the pass, 18 calls); word 1 also raise_mask_c ==
 * ~raise_mask and raise_mask within QUAL_SETS. At word 17 the u16 sum of the 36 halfwords must be 0.
 * Any failure, or c6_ix > 17: c6_ok, c6_ix, c6_acc = 0. A clean pass sets c6_ok = 1 and restarts at word 0. Never touches cal_state: an invalid cal6
 * only means "not raised". */
#define C6W(n)  (*(const volatile uint32_t *)(CAL6_ADDR + 4u * (uint32_t)(n)))
NOINLINE void scrub6(void) {
  uint32_t ix = ST->c6_ix;
  if (ix > CAL6_WORDS - 1) goto bad;
  uint32_t w = C6W(ix);
  uint32_t hh = w >> 16, lh = w & 0xFFFFu, acc = ST->c6_acc + hh + lh;
  if (ix == 0) {                                          /* (lo, span) = (magic, 0) */
    if (w != CAL6_MAGIC) goto bad;
  } else if (ix == CAL6_W_MASK) {                         /* (0, 0xFFFFFFFF), and the mask pair */
    if ((hh ^ lh) != 0xFFFFu || (hh & ~(uint32_t)QUAL_SETS) != 0) goto bad;
  } else if (ix == CAL6_W_TCWA) {                         /* D19: tc_wa << 16 | tc_wv */
    if (hh - 32u > 0x7FFFu - 32u || lh - 70u > 600u - 70u) goto bad;
  } else if (ix - CAL6_W_CEIL < N_SPD) {                  /* the ceiling row: 1..2208 */
    if (w - 1u > (uint32_t)D_LIMIT_V6_MAX - 1u) goto bad;
  }                                                       /* words 2, 3 and 10..16: nobody reads them or the sum is their only rule */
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

/* Spec state_ok, revision 3.3: V5.2's invariants, then the V5.3 state words' bounds. rc4: v53_en is 9 bits (EN_U), so
 * (v53e | v53e_hi << 8) <= EN_ALL is v53e_hi <= EN_ALL >> 8 (v53e is a byte); tele_ix and spd_first have no bound.
 * V6, image 5: items F and V are out (stage_ff_v53, KV53, fp_b's bound and seed); 0x4DA18 names V5.2's stage_ff. */
INL53 int32_t state_ok_v53(void) {
  return state_ok() && ST->v53f <= V53F_ALL && ST->set_id <= SET_MAX &&
         ST->v53e_hi <= (EN_ALL >> 8);
}

/* stage_feedback (region 1, unchanged) with items K and A around it.
 * K (EN_K; spec stage_feedback, latch branch): stage_feedback reads M_ABS and the absolute-angle flags only in its
 * latch branch (ref_latched 0), so the rewrite is applied only when ref_latched is 0 at entry and both fields are
 * restored after the call. M_ABS := M_REL - 0xFFF842D2 (the coarse angle, frozen from the coarse latch) when the
 * confidence 0xFFF842D4 >= 100, |0xFFF842D2| <= 24000 and the result fits s16; else M_ABS as read. Only when that
 * coarse angle differs from M_ABS as read by more than K_MOVED16 = 24 (1.5 deg = latch_tol16; after the stock fine burst has moved
 * M_ABS; within it the gap is stock's 12 ms M_ABS refresh against the fresh M_REL, a quantum or two on a moving wheel), ABS_BAD_B := 1 (V5.2's abs_ok
 * then refuses the latch) on FINE_BAD (0xFFF8432E != 0 or 0xFFF8431B != 1); no driver-torque condition (owner ruling
 * 2026-12-20, third freeze: "We do not want to prevent engagement"; R-K4 dropped). Otherwise
 * the latch inputs are V5.2's values (owner ruling 2026-12-20: no start delay or lockout when engaging; the power-up
 * latch, before any burst, has the coarse angle equal to M_ABS). Tolerances, mismatch and drift monitors: V5.2's.
 * V6, image 5: items A and U are out; 0x4DA20 names V5.2's iabs.
 * A (EN_A; spec stage_trim): when stage_feedback returned a theta, the trim step is redone from the entry trim with
 * learning from TRIM_V_LEARN_A (20 km/h) and k = 1 at every speed (app = rtz(trim, 8)); same clamp, tau and slew. */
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

/* frame_slow, then: IDENT byte 4 = BUILD_ID_V6 (V6-T1; was BUILD_ID_V53); with EN_T, TRIM byte 6 |= set_id << 1 | (v53f & 7) << 5 and MOTOR
 * byte 6 |= SET_BAD << 4 | FINE_BAD << 5 | LIMP << 7; the checksum moved by the bytes changed (a byte sum).
 * rc4 (LATCH_IMPL_SPEC 1.1, 2.1, 3.2), before frame_slow: S (EN_T) a run's first counter-1 frame carries page SPEED
 * (spd_first set on counter 0, cleared on the first counter neither 0 nor 1); M (EN_M) counter 0 restarts tele_ix.
 * After it: M's pass timer on TRIM-id sub-page 7 (V6: its other measurements and item I's bit are out).
 * V6-T1 (EN_T and EN_M): sub-pages k = 3 and 5, built as the odd-k TRIM page, then byte 1's page field = PAGE_LIMIT,
 * byte 4 = set_id, byte 5 = min(env_k >> 2, 255), byte 6 = RAISED | (c6_ok == 1) << 1 | ZONE << 2 | TWIN << 3 |
 * (rel_x & 3) << 4 | RATE << 6, the checksum moved by the deltas; RATE = |motor_w| > ((rate_row[v_raw] x RATE_K_Q16) >> 16)
 * + RATE_OFF on this tick (u16 x RATE_K_Q16 < 2^31, asserted below; motor_w is s16). ZONE and
 * TWIN clear when the page is sent (RATE is never stored). Sub-page 7 (MEAS_PASS) untouched. */
_Static_assert(RATE_K_Q16 > 0 && 65535LL * RATE_K_Q16 < (1LL << 31), "V6-T1 RATE: the product fits s32");
_Static_assert(LIMIT_SUBPAGE0 == 3 && LIMIT_SUBPAGE1 == 5, "V6-T1: LIMIT on the odd TRIM-id sub-pages 3 and 5 (k != 1, 7)");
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
  int32_t ds = 0;                          /* sum of (old - new) over the bytes changed: the checksum moves by it */
#define SETB(ix, nv) do { int32_t o_ = b[ix], n_ = (uint8_t)(nv); b[ix] = (uint8_t)n_; ds += o_ - n_; } while (0)
  if (page == PAGE_IDENT) {
    SETB(4, BUILD_ID_V6);
  } else if (!(en & EN_T)) {
    return;
  } else if (page == PAGE_TRIM) {
    int32_t b6 = (b[6] & 1) | ((f & 7) << 5);          /* LEARN and the three flags: on every TRIM-id page */
    int32_t k = 1;
    if (en & EN_M) { k = ST->tele_ix & 7; ST->tele_ix = (uint8_t)((k + 1) & 7); }
    if (k != 7) {                                       /* V6: k = 0, 2, 4, 6 are the ordinary trim page too */
      b6 |= ST->set_id << 1;                            /* rc3's TRIM page, bytes 4-5 untouched */
      if (k == 3 || k == 5) {                           /* V6-T1: k = 3, 5 are the LIMIT page */
        int32_t f6 = ST->v6f, ek = ST->env_k >> 2, mw = in->motor_w;
        int32_t rate = (mw < 0 ? -mw : mw) > (((int32_t)CAL_U16I(CAL_rate_row, in->v_raw) * RATE_K_Q16) >> 16) + RATE_OFF;
        SETB(1, (b[1] & ID_BYTE1_MASK) | (PAGE_LIMIT << 5));
        SETB(4, ST->set_id);
        SETB(5, ek > 255 ? 255 : ek);
        b6 = (f6 & V6F_RAISED) | ((ST->c6_ok == 1) << 1) | ((f6 & (V6F_ZONE | V6F_TWIN)) << 1) | ((ST->rel_x & 3) << 4) |
             (rate << 6) | (ST->rl_hi & 0x80);      /* bit 7: rl_hi is 0 or -1, the lower limit after a hand */
        ST->v6f = (uint8_t)(f6 & (V6F_RAISED | V6F_ON));
      }
    } else {
      int32_t pt = (uint16_t)(RAM_U16(TCNT_1) - in->tick_t0);      /* rc4 pass timer: code 15, TCNT_1 less the tick's start */
      SETB(4, pt >> 8);
      SETB(5, pt);
      b6 |= MEAS_PASS << 1;
    }
    SETB(6, b6);
  } else if (page == PAGE_MOTOR) {
    SETB(6, b[6] | ((f & (V53F_SET_BAD | V53F_FINE_BAD)) << 1) | ((f & V53F_LIMP) << 2));
  } else if (page == PAGE_SPEED) {
    SETB(4, b[4] | (((uint32_t)(int32_t)ST->warn >> 26) & 0x20));      /* bit 21: V6's warning */
  } else {
    return;
  }
#undef SETB
  b[7] = (uint8_t)(b[7] + ds);
}

/* D16 (cycle bound): region 1's mul_shr16 (arith.c), interp and interp_floor (controller.c), the same value for ANY argument
 * and ANY calibration words, validated or not (helper_diff.py, old against new). Region 1 reaches them through 13 call
 * literals (consts.R2_LITERALS). No loops: the bound tools walk an acyclic graph. */
#ifndef FAST_ATTR
#define FAST_ATTR __attribute__((noinline, optimize("O2")))
#endif
/* bits 47..16 of a u64 */
INL53 uint32_t hl16(uint64_t p) { return ((uint32_t)(p >> 32) << 16) | ((uint32_t)p >> 16); }
/* the saturation tested on the high word: |p| >> 16 > 0x7FFFFFFF exactly when |p| >> 32 > 0x7FFF */
FAST_ATTR int32_t mul_shr16_v53(int32_t a, int32_t b) {
  int64_t p = (int64_t)a * (int64_t)b;
  if (p < 0) {
    uint64_t m = (uint64_t)0 - (uint64_t)p;
    if ((uint32_t)(m >> 32) > 0x7FFFu) {
      int32_t s = 0x7FFFFFFF;
      __asm__("" : "+r"(s));               /* one literal for both signs (4 bytes) */
      return -s;
    }
    return -(int32_t)hl16(m);
  }
  if ((uint32_t)((uint64_t)p >> 32) > 0x7FFFu) return 0x7FFFFFFF;
  return (int32_t)hl16((uint64_t)p);
}
/* The knot search without branches: bit 4 - i of the mask is v >= axis[i + 1], so region 1's "first i < N_SPD - 1 with
 * v < axis[i + 1]" is the mask's count of leading ones whatever the axis words are. KNOT_IX = 4 x that count (byte offset
 * of the segment; 20: past the last knot, or no i). */
_Static_assert(N_SPD == 6, "KNOT_IX is written for six knots");
static const uint8_t KNOT_IX[32] = {[16] = 4, 4, 4, 4, 4, 4, 4, 4, 8, 8, 8, 8, 12, 12, 16, 20};
#define KNOT_LAST (4u * (N_SPD - 1))
#define SPD_AX (CAL_ADDR + CAL_spd_axis)
#define RQ_OFF (CAL_spd_recip_q16 - CAL_spd_axis)
#define ATB(p, off) (*(const volatile int32_t *)((uintptr_t)(p) + (uintptr_t)(off)))   /* the s32 word off bytes past p */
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
/* y0 + mul_shr16(y1 - y0, f), f in 0..Q16 (|d| x f >> 16 <= 2^31, and 2^31 only for d = -2^31, f = Q16, where mul_shr16
 * saturates to -(2^31 - 1)) */
INL53 int32_t lerp_i(int32_t y0, int32_t y1, int32_t f) {
  int32_t d = y1 - y0;
  if (d >= 0) return y0 + (int32_t)hl16((uint64_t)(uint32_t)d * (uint32_t)f);
  uint32_t r = hl16((uint64_t)(0u - (uint32_t)d) * (uint32_t)f);
  return y0 - (int32_t)(r - (r >> 31));
}
/* One table at p = its segment's first word. st = 4, or 0 where the function returns that word itself (past the last
 * knot; v on the knot): then y1 = y0 and the result is y0. fl / fr: the fraction from the left / the right knot. */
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

/* V5.2 fw_tick_body (controller.c) line for line; the V5.3 lines are marked "3.3". */
NOINLINE int32_t fw_tick_body_v53(struct tick_in *in) {
  stage_magic();
  int32_t seen = ST->fault != 0;
  int32_t live = ST->mode_class != 0 || ST->armed != 0 || ST->steering != 0;
  int32_t v_raw = sat(in->speed, 0, SPEED_MAX_RAW);
  scrub_v6(v_raw, live);                   /* V6-C13 */
  int32_t mode_prev = ST->mode_class;
  int32_t armed_prev = armed_bit();
  int32_t gap = 0;
  if (stage_ticks(in)) {
    gap = mode_prev == 1 || ST->armed != 0 || ST->steering != 0;
    seen |= ST->fault != 0;
    gap_reset();
    ST->mode_class = (uint8_t)mode_prev;
  }
  if (live && ST->cal_state == 1 && !state_ok_v53()) {   /* 3.3: state_ok_v53 */
    ST->d_pre = 0;
    ST->id_flags = 0;
    state_fault(in->motor_w);
    stage_telemetry(in, 1);
    return seen | (ST->fault != 0);
  }
  int32_t fault_prev = ST->fault;
  int32_t slot_entry = in->slot_entry;
  ST->tx_pending = 0;
  stage_v53(in);                           /* 3.3 */
  in->v_raw = v_raw;
  {                                        /* V6's switch: on from 40.0 km/h, off only under 38.5; off again from 5 km/h past the end of the raise, on from there only 1.5 km/h lower; in the gap only a run that steers keeps it (REVIEW 11.204) */
    int32_t f6 = ST->v6f, hold = (f6 & V6F_ON) && ST->steering, ve = (int32_t)(C6W(CAL6_W_LIM) >> 16);
    int32_t on = v_raw >= (hold ? GAP_V_RAW : FAR_V_RAW) && v_raw < ve + (hold ? SEAM_OFF : SEAM_ON);
    ST->v6f = (uint8_t)(on ? (f6 | V6F_ON) : (f6 & ~V6F_ON));
  }
  stage_intake(in);
  int32_t theta_a = 0;
  int32_t theta_ok = feedback_v53(in, &theta_a);         /* 3.3: feedback_v53 */
  int32_t gap_next = !path_next_tick(in);
  ST->d_pre = 0;
  ST->id_flags = 0;
  if (ST->mode_class == 0) {
    reset_loop(theta_ok, theta_a, in->motor_w);
    ST->steering = 0;
    ST->reason = R_NO_REQUEST;
    SET_SLOT_CONSUMED(slot_entry);
    ST->rel_x = 0;                         /* D08a: g_ok_v6 does not run in stock mode; an old 3 may not wait there */
    SET_MON(slot_entry);
    if (armed_prev) stage_telemetry(in, 1);
    tx_restart();
    seen |= ST->fault != 0;
    if (gap_next) gap_reset();
    return seen;
  }
  /* 3.3: the V5.3 inhibit (v53f bits I, J, S, G sit at their items' v53_en bits) acts as a stock inhibit */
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
    steer(in, theta_a);                    /* rc4 build_i 5a: inside stage_loop, through iabs_5a */
  }
  int32_t closing = gap_next || (armed_prev && !armed_bit()) || (fault_prev == 0 && ST->fault != 0) || gap;
  stage_telemetry(in, closing);
  seen |= ST->fault != 0;
  if (gap_next) gap_reset();
  return seen;
}

/* ---- V6-C12 (image 5; NUMBER5_readback_design.md, REVIEW 11.131 / 11.132): write_permit_v6, the last step of every call, right before stock's output
 * stage 0x4A43A (literal 0x4E7FC in fw_tick; ends in V5.2's write_permit). It runs on every call, whatever the law does.
 *  1. Dead cells: SLOT, stock's damping term DAMP_CELL and stock's request RQ_CELL are read, written with the opposite, read and written back. A bit that
 *     does not take the opposite: a hit. No interrupt reads or writes them (rw_watch.py); their readers run in this same main loop.
 *  2. While our frames are on (mode_class 1) they ask stock for nothing, so RQ_CELL and DAMP_CELL are about 0 once stock's filters have died away:
 *     from the RQ_ARM-th call on (0.5 s) more than RQ_LIM is a hit (healthy: 18 or less, worst hand-over).
 *  3. The camera's own steering (mode_class not 1) keeps the FACTORY's table, up to 110 km/h, in an image whose table is raised: RQ_CELL is held so that
 *     (request + slot + damping) x fade gain x G stays at the factory's line. Before stock's slew limiter, so stock's monitors see one consistent request.
 *  4. The output check (D19 18.44): on the value just read from SLOT, the word stock takes over next. a, b: this pass's and the last pass's slot x G, positive on the
 *     demand's side; X = min(|d_pre|, the limit) x the smallest gain, x 1024, 0 while not steering. Right: a <= X, or fallen by a step: a <= b - OUT_D; on the
 *     other side the same with X = 0. OUT_D = MON_LIM - 2 G is under every healthy step: the slew step floor(MON_LIM / G) and the releases, 6 u and more rounded up.
 *     The limit is the one the law formed on this pass (lim6); stock's word instead if it is sound and under it on two passes in a row (lo6): lim6 is formed from it.
 *     The last pass's slot is this function's own word (twice, or value and complement if it wasn't the law's; a broken pair counts as 0), kept on every call. A right word after one that wasn't the law's isn't judged by that one. The second
 *     miss: the slot is the law's word; if that is the wrong one, the last right one, one release step nearer to 0, R_SLEW latched if no fault was, disarmed, V6F_OUT set.
 * One wrong tick may be a damage that is gone on the next, so all of it acts on the SECOND wrong tick within WRONG_WIN ticks (0.1 s), 1 and 2 with one count, 4 with its own.
 * While a fault is latched 4 acts on every wrong tick: nothing is let through after an end.
 * The second hit: stock's fade gain is 0 for this pass (stock writes it anew each pass) and stock's own
 * fault bit FAULT_LKAS is set: state 7, no lane keeping until the ignition is off, power assist stays. Interrupts are held off for the bit's
 * read-change-write, as stock does for its shared words (0xC2E4). */
/* Split in three that jump on to one another (no return, no saved registers on the healthy steering path). */
#define RBC(a, x) do { volatile int16_t *p_ = (volatile int16_t *)(uintptr_t)(a); int32_t y_; x = *p_; y_ = ~x; *p_ = (int16_t)y_; bad |= *p_ ^ y_; *p_ = (int16_t)x; __asm__("" : "+r"(bad)); } while (0)
void tail_v6(int32_t seen, int32_t bad);                              /* hit_v6, tail_v6, camera_v6: in raised_torque.c (region 3), for room */
void camera_v6(int32_t seen, int32_t bad, int32_t rq, int32_t o);
#define OUT_R (((int16_t *)(void *)&ST->fp_b)[0])   /* 0x0CC, item F's old word: the last word read from SLOT that was not noted as wrong ... */
#define OUT_L (((int16_t *)(void *)&ST->fp_b)[1])   /* ... and the same again if the law had written it, its complement if not; anything else: damaged */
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
    int32_t sc = ST->slot_consumed, own = -(sl != sc), g = RAM_S16(G_ADDR), d = ST->d_pre, L = RAM_S16(STOCK_LIM), x = 0;
    if ((uint32_t)(l + 1) > 1u) p = 0;             /* a damaged pair */
    int32_t a = sl * g, b = p * g, od = MON_LIM - 2 * g;
    if (d > 0) { a = -a; b = -b; }
    else d = -d;
    if (ST->steering) {
      int32_t lw = ST->lim6, lo = 1 <= L && L < lw;
      if (!(lo & ST->lo6)) L = lw;
      ST->lo6 = (uint8_t)lo;
      x = ((imin(d, L) * imin(imin(ST->g_auth, ST->gl), ST->gh)) >> 16) << 10;
    }
#ifdef HOST_OUT                                /* D19's library only, never in an image (build.sh does not define it): look without acting, passes, misses, the smallest slack */
    { extern int32_t host_out_act, host_out_n, host_out_miss, host_out_slack;
      int32_t sl_ = a >= 0 ? imax(x, b - od) - a : a - (b + od);
      host_out_n++;
      if (a != 0 && sl_ < host_out_slack) host_out_slack = sl_;
      if (sl_ < 0 && a != 0) host_out_miss++;
      if (!host_out_act) a = 0; }
#endif
    int32_t ow = ST->ow_n;
    if (l & ~own) a = 0;      /* the law's word stands in SLOT and did not on the last pass: that word is no measure for it */
    int32_t on = ST->steering;    /* 0 on every pass after an end */
    if (own & (on - 1)) a = 0x7FFFFFFF;      /* not steering: whatever the law didn't write is wrong, a weaker word too */
    if (a >= 0 ? (a > x && a > b - od) : (a < b + od)) {
      if (on) {                                    /* not steering: every wrong tick is put right at once, and none is an end */
        if (ow == 0) {                             /* the first wrong tick: noted, the word before it stays the measure */
          ow = WRONG_WIN + 1;
          sl = p;
          goto noted;
        }
        ST->fault = R_SLEW;
        ST->armed = 0;
        ST->steering = 0;
        ST->v6f = (uint8_t)(ST->v6f | V6F_OUT);
      }
      sl = sc;                                     /* the end: the law's own word of this pass; if that is the wrong one, or it is over already: one release step down from the last right one, on every wrong tick until 0 */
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

/* ---- V6-C13: scrub_v6 = V5.2's stage_scrub(v_raw, live), the same verdict and the same state on every call.
 * stage_scrub walks its row lists one row at a time (about 37 cycles a word). Here the words of STEER_WORDS and, for KNOT_TABLES, the knots of this call's
 * segment are compared in runs over region 1's own row table (R1_CAL_ROWS: lo, span) and the block, both in address order; then stage_scrub(v_raw, 0) does
 * the I/O words, the rotation and the sum as ever. A word x is in range iff u = x - lo <= span (u32); span < 2^31, so that is bit 31 of u | (span - u) being 0.
 * The runs are STEER_WORDS and KNOT_TABLES exactly (gen_consts.py makes them from the same rows). */
#define R1ROW(k) ((const struct cal_row *)(uintptr_t)R1_CAL_ROWS + (k))
#define CW(off) ((const volatile uint32_t *)(uintptr_t)(CAL_ADDR + (off)))
#define INL6 static inline __attribute__((always_inline))
INL6 uint32_t out_of(uint32_t x, uint32_t lo, uint32_t span) { uint32_t u = x - lo; return u | (span - u); }
static const uint8_t RUNS6[] = SCRUB6_RUNS;            /* {row, offset / 4, words}, ... : rows of one word each */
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

/* ==== region 4 (.text4): d_limit_v6 and the second computation ==== */
#if !V6_COND_STEP7
#error "the envelope setup is in stage_clamp_v6 (D05 step 7)"
#endif
/* every set 1..10 is qualified, so the list's bit is "a set is known": set_id is 0..SET_MAX on every live call (state_ok_v53 before stage_gate) */
_Static_assert(QUAL_SETS == 0x7FE && SET_MAX == 10, "RAISED_CODE: (QUAL_SETS >> sid) & 1 for sid 0..10");
#define RAISED_CODE(sid) ((uint32_t)((sid) != 0))
#define C6TAB(n) ((const volatile int32_t *)(CAL6_ADDR + 4u * (uint32_t)(n)))
#define R4 __attribute__((section(".text4")))
static const int32_t STK6[N_SPD] = STK6_INIT;
/* ---- V6-C0: the ceiling row at v (0..600), interp_floor's expressions (controller.c) on the code axis: the knots and 65520 / segment, tables; flat below the first and from the last knot.
 * (v - a0) x rq <= 65520 < 2^16; a valid table's difference is under 2^12, so the product is < 2^28 and non-negative: the shift is the floor. No loop: the bound tools walk an acyclic graph. */
static const uint8_t AXIS6[N_SPD] = AXIS6_INIT;
static const uint16_t RECIP6[N_SPD - 1] = RECIP6_INIT;
_Static_assert(AXIS6_0 == 40 && AXIS6_1 == 80 && AXIS6_2 == 90 && AXIS6_3 == 120 && AXIS6_4 == 160 && AXIS6_5 == 240, "V6-C0: the segment tests below");
INL6 int32_t row6(const volatile int32_t *tab, int32_t v) {
  v = imin(v, 240);
  int32_t i = (v < 90) ? (v >= 80) : (v < 120) ? 2 : 3 + (v >= 160);
  int32_t a0 = AXIS6[i], y0 = tab[i], y1 = tab[i + 1], f = RECIP6[i];
  if (v <= a0) return y0;
  if (y1 >= y0) return y0 + (((y1 - y0) * ((v - a0) * f)) >> 16);
  return y1 + (((y0 - y1) * ((AXIS6[i + 1] - v) * f)) >> 16);
}

/* ---- V6-C1: d_limit_v6, replaces d_limit (controller.c) --------------------------------------------------------------------
 * dlim = min(d_max, max(row(v), floor), Lc), Lc = the stock word when in 1..the image's largest table word (cal6 word 16, low half), else no limit of its own and row = STK6; row and
 * floor: cal6's ceil6 when raised, else the code copy of the stock line (STK6); the floor is STK_FLOOR for both (cal6's word is not read, the builder refuses another value). Both rows
 * are evaluated fresh at in->v_raw (0..600, controller.c fw_tick_body) on every steering tick, before stage_clamp and
 * stage_loop. rel_x is not written
 * here (D08a). Raised: rl_slot from cal6's rl6
 * row, capped at MON6[0]; g_ok wrote the main calibration's value earlier in this call. dlim <= 2208; rl <= 12818,
 * ginv <= 2^24 / g_min, product kept 64-bit as g_ok does; rl_slot <= 100. */
R4 NOINLINE void d_limit_v6(struct tick_in *in) {
  int32_t v = in->v_raw;
  int32_t L = in->stock_lim;
  uint32_t lw = C6W(CAL6_W_LIM);                                   /* the raw speed at which the raise ends << 16 | the largest word of the image's own table */
  int32_t own = 1 <= L && L <= (int32_t)(lw & 0xFFFFu);            /* a larger word is a damaged one */
  if (!own) L = D_LIMIT_V6_MAX;                                    /* damaged: the copy of stock's row below is the limit, at every speed, never the raised one */
  int32_t sid = ST->set_id;
  int32_t raised = (int32_t)(RAISED_CODE(sid) & (ST->c6_ok == 1) & (C6W(CAL6_W_MASK) >> (16 + sid)));
  const volatile int32_t *row = STK6;
  if (raised && own && ST->rl_hi >= 0 && v < (int32_t)(lw >> 16)) {      /* D20's hand cure: rl_hi < 0 (last tick's value): the override law acted, or the wheel is not back yet: V5.3's ceiling */
    row = C6TAB(CAL6_W_CEIL);
  }
  int32_t m = imin(CAL_S32(CAL_d_max), imax(row6(row, v), STK_FLOOR));
  int32_t dl = imin(m, L);
  in->dlim = dl;
  ST->lim6 = (int16_t)dl;                                          /* for the output check, write_permit_v6 */
  in->stock_binds = L < m;
  /* V5.3's override law acts: its ceiling holds until taper_v6 sees the wheel back (rl_hi: 0 or -1, a flag; the faster rate it once held is gone) */
  if (ST->gh < Q16 || ST->law_latched) ST->rl_hi = -1;
  ST->v6f = (uint8_t)((ST->v6f & ~V6F_RAISED) | raised);
}


/* ---- V6-C14: the second computation of the demand (D19 / designer, PROTECTION_design.md part 1, second.h, full size), at EVERY speed (the draft: 40 km/h and more).
 * One part a tick beside the law: the demand on every other tick, the feed-forward and the integrator in turn, from the law's inputs, with other expressions.
 * A difference is a wrong tick; the second one within WRONG_WIN ticks puts tc_ctr at tc_n + 1, so track_check, later in this tick, ends the steering (TRACK_FAULT).
 * It writes its own four words and that counter, nothing else. Called in place of stage_authority (literal V6-L1), which it runs at the end.
 * SEC_I: own copy of the integrator. SEC_H: the oldest wheel speed. SEC_P: whose turn it is. SEC_N: ticks left in which a second wrong one counts.
 * p: the calibration word of the speed axis at the knot below; f: the fraction from there (Q16); e: the error (A); i: the integrator before this tick's step. */
#define SEC_I ST->sec_i
#define SEC_H ST->sec_h
#define SEC_P ST->sec_p
#define SEC_N ST->sec_n
#define CB(off) (*(const volatile int32_t *)(c + (off) - CAL_i_step_max_q16))  /* a single word */
#define LK(off) lerp_v53(p + (off) - CAL_spd_axis, 4, f)                       /* a table */
#define LM(off, x) sec_lm(p + (off) - CAL_spd_axis, x, f)                      /* a table times x */
#define BASE uintptr_t c = CAL_ADDR + CAL_i_step_max_q16; __asm__("" : "+r"(c))
/* iabs of region 1 to the bit (0x7FFFFFFF for -2^31), in line: a call costs about 12 cycles more */
INL6 int32_t abs6(int32_t x) { uint32_t u = (x < 0) ? 0u - (uint32_t)x : (uint32_t)x; return (int32_t)(u - (u >> 31)); }

R4 NOINLINE int32_t sec_lm(uintptr_t p, int32_t x, int32_t f) { return mul_shr16_v53(lerp_v53(p, 4, f), x); }

/* the wheel's speed over 12 ticks, rounded: the weights are 17 12 9 7 5 4 3 2 2 1 1 1, newest first */
NOINLINE int32_t sec_w(void) {
  const volatile int16_t *h = ST->wop_h;
  int32_t h0 = h[0], h1 = h[1], h2 = h[2], h3 = h[3], h4 = h[4], w = SEC_H, x, y;
  y = h2 + h1 + 2 * h0;
  x = h[5]; x += h4 + h3 + h1 + 2 * y;
  y = h[6]; w += y; y += h[7]; y += h[8]; y += h3 + 2 * x;
  w += h[9]; w += h[10]; w += h4 + h3 + h2 + h0 + 2 * y;
  return rtz(w + (w < 0 ? -32 : 32), 6);
}

/* the demand */
R4 NOINLINE int32_t sec_d(uintptr_t p, int32_t f, int32_t e, int32_t i, const struct tick_in *in) {
  BASE;
  int32_t w = sec_w();
  int32_t d = ssat(LM(CAL_kpo_q16, e) + mul_shr16_v53(ST->v_q8, CB(CAL_rate_a2w_q8)), CB(CAL_w_ref_max));
  d = LM(CAL_kpi_q16, ssat(d + w, CB(CAL_ew_sat))) + rtz(i, 16) + in->ff;
  if (ST->tcf && (in->driver_t < 0 ? d < 0 : d > 0)) d = 0;                                /* the hand turns to the target, the demand the other way */
  return d + ST->stall_s - ST->d_pre;
}

/* the feed-forward. Its cap is flat from 40 km/h up (the word at 60 stands for all), under it region 1's table; and the cap of all torque (2208 u) lies over what it can reach (862 + 450 u). */
R4 NOINLINE int32_t sec_ff(uintptr_t p, int32_t f, const struct tick_in *in) {
  BASE;
  int32_t v = ST->v_q8;
  int32_t a = LM(CAL_ks_q16, rtz(ST->r_q8, 8)) + LM(CAL_kf_d, ssat(mul_shr16_v53(v << 8, CB(CAL_ff_knee_recip_q24)), Q16));
  a = ssat(a, in->v_raw >= 80 ? CB(CAL_ffcap_d + 12) : f == 0 ? ATB(p + CAL_ffcap_d - CAL_spd_axis, 0) : lerp_floor_v53(p + CAL_ffcap_d - CAL_spd_axis, 4, f, (ATB(p, 4) - in->v_raw) * ATB(p, 24))) + ssat(LM(CAL_kv_q16, v), CB(CAL_kv_sat));
  return ssat(a, in->dlim) - in->ff;
}

/* the integrator's step on this tick, from the own copy to what it has to be now */
R4 NOINLINE int32_t sec_i(uintptr_t p, int32_t f, int32_t e, int32_t i, const struct tick_in *in) {
  BASE;
  int32_t d = ST->d_pre, L = in->dlim, n = ST->i_q16;
  if (e < 0) { i = -i; d = -d; e = -e; n = -n; }                                /* the error is now + */
  if (abs6(in->driver_t) <= CB(CAL_t_freeze) && abs6(ST->v_q8) <= CB(CAL_v_freeze_q8) && (d <= L || e == 0) &&
      (ST->g_auth & ST->gh & Q16) && !(ST->law_latched | ST->tcf | ST->stall_s)) {
    int32_t s = imin(LK(CAL_ki_q16) * imin(e, E_INT_SAT), CB(CAL_i_step_max_q16));
    if (i < 0 && e > I_FAST_E_A) s = imin(s * I_FAST, -i);
    i += s;
  }
  return ssat(i, imin(LK(CAL_i_max_q16), L << 16)) - n;
}

/* called in place of stage_authority: the demand on every other tick, the feed-forward and the integrator in turn */
R4 NOINLINE void sec_check(const struct tick_in *in) {
  int32_t v = in->v_raw, h = ST->wop_h[WOP_NH - 1], n = SEC_P + 1, wn = SEC_N;
  SEC_P = (uint8_t)n;
  if (ST->g_auth == 0) { SEC_I = 0; SEC_H = (int16_t)h; wn = 0; }                       /* the first tick of steering: reset_loop has just run */
  if (abs6(ST->theta16) <= SEC_TURN16) {                                     /* past 400 deg the lock taper may hold the integrator: not compared there */
    uintptr_t p = CAL_ADDR + CAL_spd_axis;
    int32_t i = SEC_I, r = ST->r_q8, sp = ST->v_q8, b;
    if (v >= 40) p += 4;
    if (v >= 80) p += 4;
    if (v >= 120) p += 4;
    if (v >= 160) p += 4;
    if (v >= 240) { v = 240; p += 4; }
    int32_t f = (v - *(const volatile int32_t *)p) * *(const volatile int32_t *)(p + 24);
    int32_t e = r / 256 - ST->theta16 * A_PER_M16 - ST->trim_app * A_PER_M16 / 256;   /* the law's angle: the wheel's and the slow trim */
    if (sp < 0) { r = -r; sp = -sp; }
    if (r > 0 && r < sp && sp > *(const volatile int32_t *)(CAL_ADDR + CAL_v_freeze_q8)) i = ssat(i, I_ZC << 16);   /* the reference has crossed 0 on this tick */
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
