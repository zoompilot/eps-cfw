/*
 * Copyright (c) 2026-, Zeph Leggett.
 *
 * This file is part of zoompilot and is licensed under the MIT License.
 * See the LICENSE.md file in the root directory for more details.
 *
 * V6 region 3 (V6_IMPL_SPEC revision 2, V6-L3): the code V6 adds, linked at R3_ORG (0x57500, inside the erased stock run
 * 0x5749E-0x57BFF) against region 1's symbols (--just-symbols), same flags as region 2. Region 1 is byte-pinned; it
 * reaches these functions through call-target literals (V6-L1, consts.R2_LITERALS):
 *   (d_limit_v6, V6-C1, is in safety_checks.c with the rest of region 4)
 *   g_ok_v6         V6-C2  stage_gate's g_ok literal 0x4D0F4: g_ok, then the held release step
 *   slew_ok_v6      V6-C3  write_slot's slew_ok literal 0x4D21C: the slew monitor, per-speed row and the twin
 *   taper_v6        V6-C4  stage_loop's taper literal 0x4DA1C: the lock taper (returned) and the angle envelope's k2
 *   mul_shr14_env   V6-C9  stage_output's mul_shr14 literal 0x4DE68: mul_shr14's product, cut by the envelope factor when
 *                          the output is outward, no faster than the slew limiter follows (D09, D10, D13)
 *   stage_clamp_v6  V6-C6  steer's stage_clamp literal 0x4E114 (D05 step 7 only): stage_clamp, then the envelope setup
 *   tx_checksum_v6  V6-C7  frame_fast / frame_slow literals 0x4E298 / 0x4E4B8 (D05 step 8 only): loop-free copy
 * and region 2 calls scrub6 (V6-C5, from stage_v53). No loops, no jump tables, no division (sign tests are comparisons), no write outside
 * the state block and the slot path (the slot itself is written by region 1's write_slot). The calibration words this
 * file reads are named at each use; the cal6 block (CAL6_ADDR, 18 big-endian words) is read only as whole 32-bit words.
 *
 * raised_code = (QUAL_SETS >> set_id) & 1; raised = raised_code && c6_ok == 1 && ((raise_mask >> set_id) & 1), the
 * mask read from flash at the use. set_id <= SET_MAX (state_ok_v53 on every live call before stage_gate), so the shift
 * counts are 0..10 and 16..26.
 */
#include "cave.h"

#if !defined(V6_COND_STEP7) || !defined(V6_COND_STEP8)
#error "gen_consts.h names no V6_COND_STEP7/8 (D05's conditional steps built or not)"
#endif
#if defined(V6_COND_STEP9) && V6_COND_STEP9
#error "D05 step 9 is withdrawn (D08 item 4)"
#endif
_Static_assert(N_SPD == 6, "the code axis has six knots");
_Static_assert(REL_STEP_D == 8, "V6-C2: V5.3's release step (D02 4.3)");
_Static_assert(D_LIMIT_V6_MAX == 2208 && D_LIMIT_V6_MAX == STOCK_OUT_CLAMP, "V6-C1: the stock word's trust range 1..0x8A0");
_Static_assert(RL6_CAP == MON6_0, "V6-C1: the raised limiter row is capped at MON6[0]");
_Static_assert(CAL6_W_MAGIC == 0 && CAL6_W_MASK == 1 && CAL6_W_SUM == 2 && CAL6_W_CEIL == 4 &&
               CAL6_W_TCWA == 17 && CAL6_WORDS == 18, "cal6 layout (spec section 2)");
_Static_assert(ENV_R2_MAX == 8192 && ENV_MIN_A == 240 && ENV_K_240 == 65536 / ENV_MIN_A, "V6-C1 / C4 envelope constants");
_Static_assert(offsetof(struct cave_state, far) % 4 == 0 && offsetof(struct cave_state, far_s) == offsetof(struct cave_state, far) + 2, "far, far_s: one 32-bit store");
_Static_assert(REL_SLOW_D < REL_STEP_D && REL_S_MAX == REL_SLOW_D * REL_TICKS_MAX && ((int64_t)REL_S_MAX << 10) < (1LL << 31), "E: the slower step brings its largest slot to 0 in N1's ticks");
_Static_assert(REL_FAST_D > REL_STEP_D && REL_T0 < D_LIMIT_V6_MAX, "V6-C2: one faster release step (D08a)");
_Static_assert(((int64_t)REL_T0 << 10) < (1LL << 31), "V6-C2: the threshold x 1024 fits s32");
/* N1 / hand-over: every tier releases within 216 ticks at its own step. Region 1's cross_ok computes its ramp from STOCK_TABLE_MAX (1724), not from
 * the raised ceiling; it accepts only rl_release_d 7 and 8 (or 0, instant), and for both its result is the true tier-0 bound (REL_T0).
 * build.sh checks both in the canonical build (N1 GATE); not here, or the planted release tiers would not compile. */

#define INL6 static inline __attribute__((always_inline))
/* cal6: word n (0..15) of the block, read from flash at every use, as one 32-bit word (big-endian on the SH-2A; a
   halfword split is done on the word's value, so no access depends on the byte order) */
#define C6W(n)  (*(const volatile uint32_t *)(CAL6_ADDR + 4u * (uint32_t)(n)))
/* every set 1..10 is qualified, so the list's bit is "a set is known": set_id is 0..SET_MAX on every live call (state_ok_v53 before stage_gate) */
_Static_assert(QUAL_SETS == 0x7FE && SET_MAX == 10, "RAISED_CODE: (QUAL_SETS >> sid) & 1 for sid 0..10");
#define RAISED_CODE(sid) ((uint32_t)((sid) != 0))

/* Code constants. AXIS6, RECIP6 and MON6 are only ever indexed by constants, so they fold into immediates and
 * occupy no bytes; STK6 is a table (indexed by the knot). ENV_K4 is a compact encoding of the spec's
 * ENV_K_T (every entry is a multiple of 16 below 4096). build.sh checks their bytes in cave3.bin against
 * gen_consts.h's ENV_K_T_INIT and CAL6_RULES_INIT, entry by entry. */
static const uint8_t ENV_K4[20] = {32, 16, 8, 8, 4, 4, 4, 4, 2, 2, 2, 2, 2, 2, 2, 2, 1, 1, 1, 1};   /* ENV_K_T >> 4 */

/* ---- envelope setup (V6-C1 "base build only" block; V6-C6 with D05 step 7) ---------------------------------------
 * lim = this tick's clamp (controller.c stage_clamp's expression), w = max(lim >> 4, ENV_MIN_A). lim <= cap_a <= 75200
 * (V6-B5), so w <= 4700 and w >> 8 <= 18; the index is clamped to 19 anyway. env_z <= 75200 + 4700. */
/* V6 acts from 40 km/h up; under it the law is V5.2's and nothing of V6 watches it (REVIEW 11.239) */
#define V6_ON (ST->v6f & V6F_ON)            /* set by fw_tick_body_v53 on every call, before anything here asks */
INL6 void env_set(int32_t lim, int32_t sid) {
  if (RAISED_CODE(sid) && V6_ON) {
    int32_t w = imax(lim >> 4, ENV_MIN_A);
    ST->env_z = lim + w;
    ST->env_k = (uint16_t)((w == ENV_MIN_A) ? ENV_K_240 : (ENV_K4[imin(w >> 8, 19)] << 4));
  } else {
    ST->env_k = 0;
  }
}

#if V6_COND_STEP7
/* ---- V6-C6: stage_clamp_v6, replaces stage_clamp (controller.c), D05 step 7 ----------------------------------------------
 * stage_clamp's expressions unchanged (set_flag inlined: the same OR into id_flags), then the envelope from the lim it
 * computed. Runs after d_limit_v6 and before stage_loop. */
__attribute__((section(".text1t"))) NOINLINE int32_t stage_clamp_v6(struct tick_in *in) {      /* linked at R1T_ORG, region 1's tail, for room in region 3 */
  int32_t vr = in->v_raw;
  if (V6_ON) vr = imax(vr, FAR_V_RAW);      /* in the gap the word for 40 km/h */
  int32_t lim = (int32_t)CAL_U16I(CAL_clamp_row, vr) * A_PER_TGT;
  lim = imin(lim, CAL_S32(CAL_cap_a));
  int32_t t = ST->tgt_acc;
  int32_t c = sat(t, -lim, lim);
  if (c != t) ST->id_flags = (uint8_t)(ST->id_flags | ID_TGT_CLAMP);
  in->lim = lim;
  env_set(lim, ST->set_id);
  return c;
}
#endif

/* ---- V6-C2: g_ok_v6, wraps g_ok (controller.c) ------------------------------------------------------------------------------
 * g_ok has written ginv, rl_slot and rl_rel_slot from the main calibration. rel_x is 0 or 3: 3 once |slot_consumed| x G is over 1728 << 10, 0 again at slot 0; at 3 the
 * release step is REL_FAST_D x ginv rounded up at 2^14, as g_ok's own (controller.c g_ok). |slot| x G < 2^28: g_ok has accepted G first. */
NOINLINE int32_t g_ok_v6(const struct tick_in *in) {
  if (ST->steering) {
    ST->rel_x &= 3;          /* E's slower release belongs to the end that set it: a run that starts again before the slot is 0 drops it */
  } else {
    ST->ang_f = LEAD_NEW;    /* A4: the first steering tick starts the low-pass from the angle */
    ST->away = -TC_HT;       /* V6-C10: a run starts with nothing counted, after stock too */
    *(volatile uint32_t *)&ST->far = 0;      /* far and far_s */
    ST->warn = 0;
  }
  if (!g_ok(in)) return 0;
  /* D08a: a slot over 1728 u (|slot| x G over REL_T0 << 10, the unshifted compare) releases at 11 a tick, held until the slot is 0. Only the value 3 counts */
  int32_t s = ST->slot_consumed;
  if (s == 0) {
    ST->rel_x = 0;      /* nothing to release: the rest below has no effect */
    /* the angle clamp's call word, read from flash: if it is not stage_clamp_v6's address no engagement starts (stage_gate: CAL_INVALID). Only while not steering and with the slot at 0: no torque is cut */
    return ST->steering || *(const volatile uint32_t *)CLAMP_WORD == R1T_ORG;
  }
  if ((s < 0 ? -s : s) * in->g > (REL_T0 << 10))
    ST->rel_x = 3;
  int32_t rs = (ST->rel_x == 3) ? REL_FAST_D : (ST->rel_x == REL_X_SLOW) ? REL_SLOW_D : 0;      /* E: 6 a tick after an end by A */
  if (rs != 0)      /* rl_release_d is 8 in every V6 image (the builder refuses another), so never "instant" (0) */
    ST->rl_rel_slot = (rs * ST->ginv + ((1 << SLOT_SHIFT) - 1)) >> SLOT_SHIFT;
  return 1;
}

/* ---- V6-C3: slew_ok_v6, replaces slew_ok (controller.c) ---------------------------------------------------------------------
 * s == 0, the pair test, the toward-zero test, the G range test and d: slew_ok's text. Then, for a qualified set
 * (raised_code), the twin and the per-speed row; otherwise slew_ok's MON_LIM. Reads: mon_slot / mon_cmp, theta16, set_id,
 * the speed cell, and for the twin only clamp_row[vm] and cap_a. No law word, no cal6 word, no other calibration word
 * (the row and its axis are the code constants MON6 / AXIS6 / RECIP6, written out). th < 0 is "the slot is outward".
 * |s|, |p| <= 2^15 and G <= 4096: d x G <= 2^27; |th| x 10 < 2^19; z <= 79900. */
NOINLINE int32_t slew_ok_v6(int32_t s, int32_t g) {
  if (!slew_ok(s, g)) return 0;                          /* V5.2's monitor, its own bytes in region 1: a refusal is final */
  int32_t p = ST->mon_slot, th = ST->theta16;
  if (s < 0) { s = -s; p = -p; th = -th; }
  int32_t vm = sat(RAM_S16(SPEED) - 2, 0, SPEED_MAX_RAW - SEAM_LAG);
  if (th < 0 && s > imax(p, 0) && RAISED_CODE(ST->set_id) && V6_ON) {      /* a slot that grows (0 never does), outward: the envelope's twin may refuse as well, it never allows */
    vm = imax(vm, FAR_V_RAW);              /* never the wider word of under 40 km/h, as stage_clamp_v6 */
    /* the row rises from the end of the raise to V5.2's: the wider of the words 0 and 4 above, so the twin never refuses what the envelope, read up to 4 raw higher, allows */
    int32_t lim = imin(imax((int32_t)CAL_U16I(CAL_clamp_row, vm), (int32_t)CAL_U16I(CAL_clamp_row, vm + SEAM_LAG)) * A_PER_TGT, CAL_S32(CAL_cap_a));
    int32_t z = lim + imax(lim >> 4, ENV_MIN_A);
    if (-th * A_PER_M16 >= z + TWIN_MARGIN_A) {
      ST->v6f = (uint8_t)(ST->v6f | V6F_TWIN);
      return 0;
    }
  }
  return 1;
}

/* ---- V6-C4 / V6-C9: taper_v6, replaces taper (controller.c) -------------------------------------------------------------------
 * k = taper's expressions inline (iabs's saturating form), returned for every s32 input and every state (V6-C9, D09
 * section 7 and D10): stage_loop's freeze and stall terms, stage_output's lock-taper multiply and track_check all see
 * V5.3's lock taper, so TRACK_FAULT counts as in V5.3. The envelope factor goes to mul_shr14_env through env_w:
 * f = k2 when the envelope is on and k2 = min(env_z - a, 8192) x env_k < Q16 (0 when a >= env_z; <= 8192 x 65535 < 2^29
 * for any stored env_k), else Q16; env_w = f, complemented when theta_a < 0 (the side the factor applies on). */
NOINLINE int32_t taper_v6(int32_t theta_a) {
  uint32_t u = (theta_a < 0) ? (0u - (uint32_t)theta_a) : (uint32_t)theta_a;
  int32_t a = (int32_t)(u - (u >> 31));   /* u <= 2^31: min(u, 0x7FFFFFFF), iabs's saturation, without a literal */
  int32_t room = CAL_S32(CAL_taper_zero_a) - a;
  int32_t k = (room <= 0) ? 0 : imin(Q16, room * CAL_S32(CAL_taper_slope_q16));
  /* A4 (D22): x, the envelope's lead, is the angle less its own low-pass over 16 ticks: 64 ms of the wheel's speed, without MOTOR_W. Over LEAD_X_MAX (250 deg/s) the low-pass is fresh
   * (LEAD_NEW, set while not steering), stale or damaged: it starts from the angle, lead 0 */
  int32_t y = ST->ang_f, x = theta_a - (y >> 4);
  if ((uint32_t)(x + LEAD_X_MAX) > 2u * LEAD_X_MAX) {
    y = theta_a * 16;
    x = 0;
  }
  ST->ang_f = y + x;
  int32_t ek = ST->env_k;
  uint32_t f = Q16;
  if (ek != 0) {
    /* A4o (D22): only an outward lead counts, so a wrong low-pass can take room away but never give any. d > 0 first: never outward torque at or past the border */
    int32_t d = ST->env_z - a, k2 = 0;
    if (d > 0) k2 = imax(imin(d - imax((theta_a < 0) ? -x : x, 0), ENV_R2_MAX), 0) * ek;
    if (k2 < Q16) {
      ST->v6f = (uint8_t)(ST->v6f | V6F_ZONE);
      f = (uint32_t)k2;
    }
  }
  uint32_t pin = ST->env_w;                       /* 1: on the tick before, mul_shr14_env saw a request outward at 7/8 of stock's limit word or more */
  ST->env_w = f ^ (uint32_t)(theta_a >> 31);
  if (!(ST->v6f & V6F_RAISED)) {
    ST->away = -TC_HT;
    *(volatile uint32_t *)&ST->far = 0;      /* far and far_s */
    ST->warn = 0;
  } else {
    int32_t e = (ST->r_q8 >> 8) - theta_a, sp = ST->slot_consumed;
    /* V6-C10, D19b form r12 (replaces the text of aw.inc 3e949690 from `int32_t mw` up to `int32_t n`; e and sp as before).
     * AWAY (away, s16, state 0x0E2) + tc_ctr reaching tc_n is TRACK_FAULT. Signs on the reference's side: mw > 0 the wheel moves away, t > 0 (256 up) a hand pushes
     * away, t < -1 (under -256) a hand pushes toward, sp < -128 the output pushes toward, th the wheel's angle, th < 0 beyond centre.
     * Good side (output toward, wheel on the reference's side): never counts, - 2 a tick when the wheel stands: a torque limit or a wheel unwinding by itself, not a runaway.
     * Hand AND output toward the reference, wheel not on its side: only a fault or a blocked wheel does that. No hold-off (paid back at 3 a tick), counts over
     * 10 km/h (v raw 20) and with the wheel standing. wa = 0x7FFF: neither rate limit can be reached and aw stays <= 0: V5.3 exactly. */
    int32_t mw = ST->wop_h[0], dt = RAM_S16(DRIVER_T), t = dt >> 8, aw = ST->away, th = theta_a;
    int32_t l = ST->far_s, du = dt;                          /* the slot of the tick before; the hand's word */
    ST->far_s = (int16_t)sp;
    if (e < 0) { e = -e; sp = -sp; mw = -mw; t = ~t; th = -th; l = -l; du = -du; }
    uint32_t w = C6W(CAL6_W_TCWA);
    int32_t wa = (int32_t)(w >> 16), v = RAM_S16(SPEED), vm = (int32_t)(w & 0xFFFFu), wc = wa, wh = 5 * wa, lo = -TC_W;
    if (sp < -128) {
      if (th >= 128) { wc = 0x7FFF; lo = wa + 1; }      /* good side: never counts (mw is an s16), drains when it stands, holds while it moves away */
      else if (t < -1) { t = 0; vm = 20; wc = 2 * wa - 113; if (aw < -2) aw += 2; }
    }
    /* "End, 40 km/h and more" (D19's end A3; under 40 km/h it is 0 on every tick): the wheel far from the reference (distance x speed) and a slot of over 250 counts still pushing it away, no less than on the tick before.
     * A hand of 0.5 Nm or more along with the slot asks for more distance; no hand clears it. Between the two distances it holds, nearer it runs down. FAR_N of it is TRACK_FAULT */
    int32_t q = e * imin(v, 240), c = ST->far, pw = sp * ST->g_cached;      /* v under 0 (a damaged cell): q may wrap, but then nothing below counts or holds by it */
    if (q >= ((du >= FAR_HAND) ? FAR_HI_ALONG : FAR_HI) && sp >= l && pw > FAR_SLOT) c++;
    else if (q < FAR_LO) c = imax(c - 1, 0);
    if (t > 0 ? mw >= -wa : (t < -1 && mw <= wa)) aw = imax(aw - TC_HD, -TC_HT);
    else if (aw < 0) aw++;
    else if (v <= vm || q < AW_EV || mw < lo) aw = imax(aw - 2, 0);
    else if (mw > wc) aw += 1 + (mw > wh);
    /* the envelope holds the output at 0 and a hand pushes away from the reference: V5.3 still pushed and did not count there. Takes back what track_check adds on this tick */
    if (f < (uint32_t)Q16 && sp == 0 && t > 0 && (int8_t)wa >= 0 && ST->tc_ctr != 0) ST->tc_ctr--;
    /* the warning (D19 18.16): the request at the limit with the wheel at or past the reference; it ends nothing. A hand against the request (past 0.5 Nm slower, past 2.5 Nm slowest)
     * slows it and never clears it; at WARN_N the word becomes -1 and stays so until the angle run ends (page SPEED bit 21). pst: how far the wheel is past the reference, outward */
    int32_t wn = ST->warn, pst = (th < 0) ? e : -e;
    if (wn >= 0) {
      int32_t ht = (theta_a < 0) ? -dt : dt;      /* over 0: the hand against the request, which is outward here */
      if (pin != 1) wn -= 40;
      else if (ht > WARN_HOLD) wn += 3;
      else if (pst >= 77) wn += ((uint32_t)(dt + 127) <= 254u) ? 40 : 14;
      else if (pst < -31) wn -= 20;
      wn = imax(wn, 0);
      if (wn >= WARN_N) wn = -1;                /* the warning stands */
    }
    if (!V6_ON) {                  /* under 40 km/h nothing of V6 counts: away at its start value, far and the warning 0 */
      c = wn = 0;
      aw = -TC_HT;
    }
    ST->warn = (int16_t)wn;
    int32_t n = CAL_S32(CAL_tc_n);
    /* n + 1: inside its band track_check takes one off before it compares */
    if (c >= FAR_N || aw + ST->tc_ctr >= n) {
      if (c == FAR_N && ST->rel_x == 0 && pw <= REL_S_MAX << 10) ST->rel_x = REL_X_SLOW;      /* E; a larger slot releases at V5.3's step: at 0 in N1's 216 ticks either way */
      ST->tc_ctr = (uint16_t)(n + 1);
      aw = 0;
      c = 0;
    }
    ST->away = (int16_t)aw;
    ST->far = (int16_t)c;
    /* D20's rule 266: after an override the raised ceiling is back only with the wheel within 1.38 deg of the reference and slow there (|MOTOR_W| <= STALL_W, 10 deg/s) */
    if (ST->rl_hi < 0 && e <= BACK_A && (uint32_t)(mw + STALL_W) <= 2u * STALL_W) ST->rl_hi = 0;
  }
  return k;
}

/* ---- V6-C9: mul_shr14_env, replaces stage_output's mul_shr14 (literal 0x4DE68; D10, D13) --------------------------------
 * stage_output calls it once, as s_req's mul_shr14(x, ginv), x = this tick's output after the lock taper and dlim.
 * m = |x| x ginv >> 14, the magnitude region 1's mul_shr14 returns. f = env_w, complemented when x < 0: f < Q16 exactly
 * when x is on theta_a's side (x outward) and the envelope is in its zone; any other case, and any other stored env_w,
 * leaves m as it is. In the zone m is cut to (m x f) >> 16, but not below e = (the consumed slot on x's side) - rl_slot,
 * one slew step down: the envelope lowers the request no faster than the slew limiter follows, so its cut alone never
 * makes s != s_req and never sets sat_last (D13: a set sat_last held back the fault counter). The cut only reduces m.
 * Domain: the products are the low 32 bits. |x| x ginv equals mul_shr14's 64-bit product only below 2^32, and m x f needs
 * m <= 65537. Every path keeps |x| x ginv <= 2208 x 2^18 = 578,813,952: stage_output runs only from steer, steer only when
 * stage_gate returned R_STEERING, which needs g_ok to have rewritten or confirmed ginv = floor(2^24 / G) with G >= g_min
 * >= 64 on this call (ginv <= 2^18), and d_limit_v6 wrote dlim <= D_LIMIT_V6_MAX earlier in this steer; g_min's and d_max's
 * ranges are checked on this call before that (stage_scrub's io rows). One bad cal6 word cannot make dlim < 1 (row and
 * floor would both have to be). Past the domain (several bad words, RAM hit in between) |result| < 2^18, and the slew step
 * and the slew monitor bound the slot, as with region 1's product. Asserted below and by build.sh's hook gate. */
_Static_assert(((int64_t)D_LIMIT_V6_MAX << (GINV_SHIFT - 6)) < (1LL << 32), "D13: |x| x ginv fits u32 (G >= 64)");
_Static_assert((((int64_t)D_LIMIT_V6_MAX << (GINV_SHIFT - 6)) >> 14) * (Q16 - 1) < (1LL << 32), "D13: m x f fits u32");
NOINLINE int32_t mul_shr14_env(int32_t a, int32_t b) {
  uint32_t t = (uint32_t)(a >> 31);
  uint32_t f = ST->env_w ^ t;
  int32_t x = (int32_t)(((uint32_t)a ^ t) - t), L = RAM_S16(STOCK_LIM);
  int32_t m = (int32_t)(((uint32_t)x * (uint32_t)b) >> 14);   /* |a| x ginv >> 14: mul_shr14's magnitude */
  /* the warning's mark, read by taper_v6 on the next tick (f is taken; taper_v6 writes env_w again): the request outward, |a| >= 7/8 of stock's limit word */
  ST->env_w = (f <= (uint32_t)Q16) & ((x - L) * 8 + L >= 0);
  if (f < (uint32_t)Q16) {
    int32_t e = -(int32_t)(((uint32_t)ST->slot_consumed ^ t) - t) - ST->rl_slot;   /* the slot on a's side, one slew step down */
    m = imin(m, imax((int32_t)(((uint32_t)m * f) >> 16), e));
  }
  return (int32_t)(((uint32_t)m ^ t) - t);
}

/* ---- V6-C12's ends (here for room; write_permit_v6 in safety_checks.c jumps to them): the second wrong tick, the healthy way out, the camera's own steering ---- */
NOINLINE void hit_v6(int32_t seen) {
  int32_t n = ST->rb_n;
  if (n != 0) {
    uint32_t sr;
    RAM_S16(FADE_GAIN) = 0;
    __asm__ volatile("stc sr,%0" : "=r"(sr));
    __asm__ volatile("ldc %0,sr" : : "r"(sr | 0xF0u) : "memory");
    *(volatile uint16_t *)FAULT_WORD |= FAULT_LKAS;
    __asm__ volatile("ldc %0,sr" : : "r"(sr) : "memory");
  }
  ST->rb_n = WRONG_WIN;
  write_permit(seen);
}
NOINLINE void tail_v6(int32_t seen, int32_t bad) {
  if (bad) {
    hit_v6(seen);
    return;
  }
  ST->rb_n = (uint8_t)(ST->rb_n - (ST->rb_n != 0));
  write_permit(seen);
}
NOINLINE void camera_v6(int32_t seen, int32_t bad, int32_t rq, int32_t o) {
  int32_t v = RAM_S16(SPEED), g = (RAM_S16(G_ADDR) * RAM_S16(FADE_GAIN)) >> 10;
  ST->rq_n = 0;
  ST->ow_n = 0;
  if (*(const volatile uint16_t *)ROM_LIM_KNOT > STK_FLOOR && v < FAC_V1 && g >= FAC_G_MIN) {
    int32_t k = imax(v, FAC_VL) - FAC_V0;      /* the factory's line: flat to 20 km/h, then its two falling pieces */
    int32_t l = (int32_t)udiv24((uint32_t)imax(FAC_T0 - ((k * (k < 0 ? FAC_KL : FAC_K)) >> 6), STK_FLOOR) << 10, (uint32_t)g);
    RAM_S16(RQ_CELL) = (int16_t)sat(rq, imin(-l - o, 0), imax(l - o, 0));      /* only ever nearer to 0, never the other sign */
  }
  tail_v6(seen, bad);
}

#if V6_COND_STEP8
/* ---- V6-C7: tx_checksum_v6, replaces tx_checksum (arith.c), D05 step 8 ----------------------------------------------
 * tx_checksum's expressions without the loop: ~((addr >> 8) + (addr & 0xFF) + b[0] + ... + b[6]) & 0xFF, the bytes
 * read in the same order. */
NOINLINE uint32_t tx_checksum_v6(uint32_t addr, const volatile uint8_t *b) {
  uint32_t s = (addr >> 8) + (addr & 0xFFu);
  s += b[0];
  s += b[1];
  s += b[2];
  s += b[3];
  s += b[4];
  s += b[5];
  s += b[6];
  return (~s) & 0xFFu;
}
#endif

/* ---- V6-C11 (D19; in region 3 for room): udiv24_v6, replaces track_check's udiv24 (literal 0x4E14C in steer) -----------------------------------
 * The hand-drain allowance divides by h_lo - hands_t_on, 358 in every image (the builder fails otherwise): n / 358 = (n x 11997116) >> 32 for
 * every n < 2^24, udiv24's own domain; the one call has n <= 3200 x 358 (band x the hand above hands_t_on, at most dd). Any other divisor goes to
 * region 1's udiv24. */
NOINLINE uint32_t udiv24_v6(uint32_t n, uint32_t d) {
  if (d != 358u) return udiv24(n, d);
  return (uint32_t)(((uint64_t)n * 11997116u) >> 32);
}
