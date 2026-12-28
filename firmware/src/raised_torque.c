/*
 * Copyright (c) 2026-, Zeph Leggett.
 *
 * This file is part of zoompilot and is licensed under the MIT License.
 * See the LICENSE.md file in the root directory for more details.
 *
 * Region 3, 0x574B0..0x57B9F, and stage_clamp_v6 in the tail of region 1 (cave.h): what the raised torque limit needs
 * around it. d_limit_v6 in safety_checks.c raises the limit; the functions here make sure that the extra torque ends
 * where it should. Each one takes the place of a function of controller.c or arith.c.
 *
 * On a tick of steering, in call order:
 *   g_ok_v6          for g_ok, from stage_gate: also picks the release step for a large slot
 *   stage_clamp_v6   for stage_clamp, from steer: also sets up the angle envelope
 *   taper_v6         for taper, from stage_loop: also the envelope's factor, two checks of a wheel that runs away, and
 *                    the warning
 *   mul_shr14_env    for mul_shr14, from stage_output: also applies the envelope's factor
 *   udiv24_v6        for udiv24, from track_check: faster
 *   slew_ok_v6       for slew_ok, from write_slot: also a second look at the envelope
 * After it, from write_permit_v6 in safety_checks.c, and here because there is no room in region 2:
 *   camera_v6, tail_v6, hit_v6
 *
 * The angle envelope. Torque that pushes the wheel outward, away from straight ahead, fades to 0 around the largest
 * angle that is allowed at this speed (the clamp). Torque toward straight ahead is never reduced.
 *
 * Most of this acts only from 40 km/h up to a little past the end of the raise (V6_ON, set in fw_tick_body_v53). The
 * raised-torque block at CAL6_ADDR is read as whole 32-bit words.
 *
 * Writes: the state block. camera_v6 also writes stock's request word, and hit_v6 stock's fade gain and fault word.
 * There are no loops and no jump tables.
 */
#include "cave.h"

_Static_assert(N_SPD == 6, "the code axis has six knots");
_Static_assert(REL_STEP_D == 8, "the release step of the calibration");
_Static_assert(D_LIMIT_V6_MAX == 2208 && D_LIMIT_V6_MAX == STOCK_OUT_CLAMP, "largest limit = stock's output clamp");
_Static_assert(RL6_CAP == MON6_0, "RL6_CAP is MON6[0]");
_Static_assert(CAL6_W_MAGIC == 0 && CAL6_W_MASK == 1 && CAL6_W_SUM == 2 && CAL6_W_CEIL == 4 &&
               CAL6_W_TCWA == 17 && CAL6_WORDS == 18, "layout of the raised-torque block");
_Static_assert(ENV_R2_MAX == 8192 && ENV_MIN_A == 240 && ENV_K_240 == 65536 / ENV_MIN_A, "envelope constants");
_Static_assert(offsetof(struct cave_state, far) % 4 == 0 &&
               offsetof(struct cave_state, far_s) == offsetof(struct cave_state, far) + 2,
               "far and far_s are cleared by one 32-bit store");
_Static_assert(REL_SLOW_D < REL_STEP_D && REL_S_MAX == REL_SLOW_D * REL_TICKS_MAX &&
               ((int64_t)REL_S_MAX << 10) < (1LL << 31), "the slow step brings its largest slot to 0 in REL_TICKS_MAX");
_Static_assert(REL_FAST_D > REL_STEP_D && REL_T0 < D_LIMIT_V6_MAX, "one faster release step");
_Static_assert(((int64_t)REL_T0 << 10) < (1LL << 31), "the threshold x 1024 fits 32 bits");
/* Every release brings the slot to 0 within REL_TICKS_MAX (216) ticks at its own step. cross_ok in region 1 works its
 * ramp out from STOCK_TABLE_MAX (1724) and not from the raised limit. It accepts the release steps 7 and 8 (and 0, at
 * once), and for both its result is also right for REL_T0. build.sh checks both. */

#define INL6 static inline __attribute__((always_inline))
/* Word n of the raised-torque block. Halves are taken from the word's value, not from its address. */
#define C6W(n)  (*(const volatile uint32_t *)(CAL6_ADDR + 4u * (uint32_t)(n)))
/* The limit is raised on every assist setting 1..10, so "is this setting in QUAL_SETS" is "is it known". state_ok_v53
 * has checked set_id <= SET_MAX before any of this runs. */
_Static_assert(QUAL_SETS == 0x7FE && SET_MAX == 10, "RAISED_CODE: (QUAL_SETS >> sid) & 1 for sid 0..10");
#define RAISED_CODE(sid) ((uint32_t)((sid) != 0))

/* The envelope's slope at each width, as ENV_K_T >> 4 to fit into bytes: every entry of ENV_K_T is a multiple of 16
 * below 4096. build.sh compares the bytes in cave3.bin with ENV_K_T_INIT. */
static const uint8_t ENV_K4[20] = {32, 16, 8, 8, 4, 4, 4, 4, 2, 2, 2, 2, 2, 2, 2, 2, 1, 1, 1, 1};

/* ---- the angle envelope ------------------------------------------------------------------------------------------ */
/* Set up the envelope for this tick from the clamp lim: its zero env_z, and its slope env_k. w is the width of the
 * fade: lim / 16, at least ENV_MIN_A (1.5 deg). With lim at most 75200 (470 deg) w is at most 4700, so w >> 8 is at
 * most 18. The index is limited to 19 anyway. env_k 0 means no envelope. */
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

/* stage_clamp, then the envelope from the limit it has worked out. Runs after d_limit_v6 and before stage_loop. It is
 * linked into the tail of region 1 because region 3 has no room. */
__attribute__((section(".text1t"))) NOINLINE int32_t stage_clamp_v6(struct tick_in *in) {
  int32_t vr = in->v_raw;
  if (V6_ON) vr = imax(vr, FAR_V_RAW);      /* a run that goes on below 40 km/h keeps the limit for 40 km/h */
  int32_t lim = (int32_t)CAL_U16I(CAL_clamp_row, vr) * A_PER_TGT;
  lim = imin(lim, CAL_S32(CAL_cap_a));
  int32_t t = ST->tgt_acc;
  int32_t c = sat(t, -lim, lim);
  if (c != t) ST->id_flags = (uint8_t)(ST->id_flags | ID_TGT_CLAMP);
  in->lim = lim;
  env_set(lim, ST->set_id);
  return c;
}

/* ---- the release step -------------------------------------------------------------------------------------------- */
/* g_ok, then the release step for a slot that has to go to 0. g_ok has written ginv, rl_slot and rl_rel_slot from the
 * calibration. rel_x selects a different step:
 *   0            the calibration's (REL_STEP_D, 8 u a tick)
 *   3            REL_FAST_D, 9 u a tick, from when the slot x G went over REL_T0 (1728 u) until the slot is 0. The
 *                larger slots that the raised limit allows then come down in the same 216 ticks.
 *   REL_X_SLOW   REL_SLOW_D, 6 u a tick, after an end by the check far in taper_v6
 * |slot| x G is below 2^28, because g_ok has accepted G first. */
NOINLINE int32_t g_ok_v6(const struct tick_in *in) {
  if (ST->steering) {
    ST->rel_x &= 3;          /* drops the slow release: it belongs to the run that has ended */
  } else {
    ST->ang_f = LEAD_NEW;    /* the first tick of steering starts the low-pass of the angle afresh */
    ST->away = -TC_HT;       /* a run starts with nothing counted */
    *(volatile uint32_t *)&ST->far = 0;      /* clears far and far_s */
    ST->warn = 0;
  }
  if (!g_ok(in)) return 0;
  int32_t s = ST->slot_consumed;
  if (s == 0) {
    ST->rel_x = 0;      /* nothing to release */
    /* CLAMP_WORD is the call literal that leads to stage_clamp_v6. If it does not hold that address, no steering starts
     * (stage_gate then returns R_CAL_INVALID). Only looked at while not steering and with the slot at 0, so it never
     * cuts torque. */
    return ST->steering || *(const volatile uint32_t *)CLAMP_WORD == R1T_ORG;
  }
  if ((s < 0 ? -s : s) * in->g > (REL_T0 << 10))
    ST->rel_x = 3;
  int32_t rs = (ST->rel_x == 3) ? REL_FAST_D : (ST->rel_x == REL_X_SLOW) ? REL_SLOW_D : 0;
  if (rs != 0)      /* rounded up, as in g_ok; the builder refuses a calibration with a step other than 8 */
    ST->rl_rel_slot = (rs * ST->ginv + ((1 << SLOT_SHIFT) - 1)) >> SLOT_SHIFT;
  return 1;
}

/* ---- the slew monitor -------------------------------------------------------------------------------------------- */
/* slew_ok, whose refusal is final, and then a second look at the envelope: a slot that grows, outward, with the wheel
 * more than TWIN_MARGIN_A (1 deg) past the envelope's zero, is refused too. This works from the calibration's clamp row
 * and the wheel's angle alone, not from the law's values. It never allows what slew_ok refuses. th < 0 means that the
 * slot pushes outward. Nothing overflows: |th| x 10 is below 2^19 and z at most 79900. */
NOINLINE int32_t slew_ok_v6(int32_t s, int32_t g) {
  if (!slew_ok(s, g)) return 0;
  int32_t p = ST->mon_slot, th = ST->theta16;
  if (s < 0) { s = -s; p = -p; th = -th; }
  int32_t vm = sat(RAM_S16(SPEED) - 2, 0, SPEED_MAX_RAW - SEAM_LAG);
  /* outward, and a slot that grows (0 never does) */
  if (th < 0 && s > imax(p, 0) && RAISED_CODE(ST->set_id) && V6_ON) {
    vm = imax(vm, FAR_V_RAW);              /* never the wider limit from below 40 km/h, as in stage_clamp_v6 */
    /* The larger of the words at vm and 2 km/h above it: the clamp row rises where the raise ends, and stage_clamp_v6
     * may have read it at a speed up to SEAM_LAG higher. So this never refuses what the envelope allows. */
    int32_t lim = imin(imax((int32_t)CAL_U16I(CAL_clamp_row, vm),
                            (int32_t)CAL_U16I(CAL_clamp_row, vm + SEAM_LAG)) * A_PER_TGT, CAL_S32(CAL_cap_a));
    int32_t z = lim + imax(lim >> 4, ENV_MIN_A);
    if (-th * A_PER_M16 >= z + TWIN_MARGIN_A) {
      ST->v6f = (uint8_t)(ST->v6f | V6F_TWIN);
      return 0;
    }
  }
  return 1;
}

/* ---- the lock taper, and what runs beside it --------------------------------------------------------------------- */
/* Returns taper's value for every input. stage_loop, stage_output and track_check all see the plain lock taper. On the
 * way it does four more things, each explained where it starts:
 *   (1) the envelope's factor for mul_shr14_env, in env_w
 *   (2) a wheel that is far from the reference while the slot pushes it further away (far)
 *   (3) a wheel that moves away from the reference (away)
 *   (4) the warning (warn)
 * (2) and (3) end the steering by setting tc_ctr above its limit, so that track_check latches TRACK_FAULT on this tick.
 * (2) to (4) run only while the limit is raised. With a damaged raised-torque block the limit is not raised, and only
 * track_check itself is left. */
NOINLINE int32_t taper_v6(int32_t theta_a) {
  uint32_t u = (theta_a < 0) ? (0u - (uint32_t)theta_a) : (uint32_t)theta_a;
  int32_t a = (int32_t)(u - (u >> 31));   /* min(u, 0x7FFFFFFF) */
  int32_t room = CAL_S32(CAL_taper_zero_a) - a;
  int32_t k = (room <= 0) ? 0 : imin(Q16, room * CAL_S32(CAL_taper_slope_q16));
  /* (1) The envelope. x is how far the angle is ahead of its own low-pass over 16 ticks: what the wheel turns in 64 ms
   * at its present speed, without using the motor's speed word. A lead above LEAD_X_MAX (250 deg/s) means that the
   * low-pass is fresh (LEAD_NEW, set while not steering), stale or damaged: it starts from the angle, with lead 0. */
  int32_t y = ST->ang_f, x = theta_a - (y >> 4);
  if ((uint32_t)(x + LEAD_X_MAX) > 2u * LEAD_X_MAX) {
    y = theta_a * 16;
    x = 0;
  }
  ST->ang_f = y + x;
  int32_t ek = ST->env_k;
  uint32_t f = Q16;
  if (ek != 0) {
    /* The factor falls from 1 to 0 as the wheel comes to env_z. Only an outward lead counts, so a wrong low-pass can
     * take room away but never give any. At or past env_z (d <= 0) there is no outward torque at all. */
    int32_t d = ST->env_z - a, k2 = 0;
    if (d > 0) k2 = imax(imin(d - imax((theta_a < 0) ? -x : x, 0), ENV_R2_MAX), 0) * ek;
    if (k2 < Q16) {
      ST->v6f = (uint8_t)(ST->v6f | V6F_ZONE);
      f = (uint32_t)k2;
    }
  }
  /* pin is 1 if the last tick's request was outward and at 7/8 of stock's limit or more (mul_shr14_env). */
  uint32_t pin = ST->env_w;
  ST->env_w = f ^ (uint32_t)(theta_a >> 31);
  if (!(ST->v6f & V6F_RAISED)) {
    ST->away = -TC_HT;
    *(volatile uint32_t *)&ST->far = 0;      /* clears far and far_s */
    ST->warn = 0;
  } else {
    int32_t e = (ST->r_q8 >> 8) - theta_a, sp = ST->slot_consumed;
    /* From here on the signs are those of the reference's side: the reference is ahead of the wheel (e >= 0). mw > 0:
     * the wheel moves away from it. t > 0: a hand of 256 counts (1 Nm) or more pushes away; t < -1: one of more than
     * that pushes toward it. sp < -128: the output pushes toward it. th: the wheel's angle, below 0 beyond straight
     * ahead.
     *
     * (3) away counts the ticks on which the wheel moves away faster than wa, and counts double above 5 x wa. This
     * needs a speed above vm and a distance x speed of AW_EV or more. A hand that explains the movement sets the count
     * back by TC_HD a tick. TRACK_FAULT comes when away + tc_ctr reaches tc_n. The start value -TC_HT makes the first
     * second free.
     *   - Output toward the reference and the wheel on the reference's side: does not count, and runs down by 2 a tick
     *     when the wheel stands. That is a torque limit, or a wheel that unwinds by itself.
     *   - Hand and output both toward the reference, and the wheel not on its side: only a fault or a blocked wheel
     *     does that. The first second is over sooner (3 a tick), and it counts above 10 km/h and also with the wheel
     *     standing.
     * wa and the speed limit vm come from word 17 of the raised-torque block. With wa = 0x7FFF nothing is ever
     * counted. */
    int32_t mw = ST->wop_h[0], dt = RAM_S16(DRIVER_T), t = dt >> 8, aw = ST->away, th = theta_a;
    int32_t l = ST->far_s, du = dt;                          /* the slot of the last tick; the hand's torque */
    ST->far_s = (int16_t)sp;
    if (e < 0) { e = -e; sp = -sp; mw = -mw; t = ~t; th = -th; l = -l; du = -du; }
    uint32_t w = C6W(CAL6_W_TCWA);
    int32_t wa = (int32_t)(w >> 16), v = RAM_S16(SPEED), vm = (int32_t)(w & 0xFFFFu), wc = wa, wh = 5 * wa, lo = -TC_W;
    if (sp < -128) {
      if (th >= 128) { wc = 0x7FFF; lo = wa + 1; }      /* the first case; mw is 16 bits */
      else if (t < -1) { t = 0; vm = 20; wc = 2 * wa - 113; if (aw < -2) aw += 2; }
    }
    /* (2) far counts the ticks on which the wheel is far from the reference (distance x speed above FAR_HI) and a slot
     * of more than 250 counts pushes it away, no less than on the last tick. A hand of 0.5 Nm or more along with the
     * slot asks for more distance; no hand clears the count. Between FAR_LO and FAR_HI it holds, below that it runs
     * down. FAR_N ticks (0.2 s) are TRACK_FAULT. A speed below 0 is a damaged cell: q may wrap then, but nothing below
     * counts or holds because of it. */
    int32_t q = e * imin(v, 240), c = ST->far, pw = sp * ST->g_cached;
    if (q >= ((du >= FAR_HAND) ? FAR_HI_ALONG : FAR_HI) && sp >= l && pw > FAR_SLOT) c++;
    else if (q < FAR_LO) c = imax(c - 1, 0);
    if (t > 0 ? mw >= -wa : (t < -1 && mw <= wa)) aw = imax(aw - TC_HD, -TC_HT);
    else if (aw < 0) aw++;
    else if (v <= vm || q < AW_EV || mw < lo) aw = imax(aw - 2, 0);
    else if (mw > wc) aw += 1 + (mw > wh);
    /* The envelope holds the output at 0 and a hand pushes away from the reference: take back what track_check adds on
     * this tick, because the output is 0 on purpose. (int8_t)wa < 0 is wa = 0x7FFF. */
    if (f < (uint32_t)Q16 && sp == 0 && t > 0 && (int8_t)wa >= 0 && ST->tc_ctr != 0) ST->tc_ctr--;
    /* (4) The warning ends nothing; it is a bit on page SPEED. It counts while the request is at the limit with the
     * wheel at or past the reference. A hand of more than 0.5 Nm slows it, and more than WARN_HOLD (2.5 Nm) against the
     * request slows it most, but never clears it. At WARN_N it becomes -1 and stays so until this run of angle frames
     * ends. pst: how far the wheel is past the reference, outward. */
    int32_t wn = ST->warn, pst = (th < 0) ? e : -e;
    if (wn >= 0) {
      int32_t ht = (theta_a < 0) ? -dt : dt;      /* above 0: the hand against the request, which is outward here */
      if (pin != 1) wn -= 40;
      else if (ht > WARN_HOLD) wn += 3;
      else if (pst >= 77) wn += ((uint32_t)(dt + 127) <= 254u) ? 40 : 14;
      else if (pst < -31) wn -= 20;
      wn = imax(wn, 0);
      if (wn >= WARN_N) wn = -1;                /* the warning stands */
    }
    if (!V6_ON) {                  /* outside the speeds of the raise nothing counts */
      c = wn = 0;
      aw = -TC_HT;
    }
    ST->warn = (int16_t)wn;
    int32_t n = CAL_S32(CAL_tc_n);
    /* n + 1, because inside its band track_check takes one off before it compares */
    if (c >= FAR_N || aw + ST->tc_ctr >= n) {
      /* the slow release, if it brings this slot to 0 in 216 ticks */
      if (c == FAR_N && ST->rel_x == 0 && pw <= REL_S_MAX << 10) ST->rel_x = REL_X_SLOW;
      ST->tc_ctr = (uint16_t)(n + 1);
      aw = 0;
      c = 0;
    }
    ST->away = (int16_t)aw;
    ST->far = (int16_t)c;
    /* After the driver has overruled us, the raised limit comes back only with the wheel within BACK_A (1.38 deg) of
     * the reference and slower than STALL_W (10 deg/s). */
    if (ST->rl_hi < 0 && e <= BACK_A && (uint32_t)(mw + STALL_W) <= 2u * STALL_W) ST->rl_hi = 0;
  }
  return k;
}

/* stage_output calls this as s_req = mul_shr14(x, ginv), with x this tick's output after the lock taper and the limit.
 *
 * m is the magnitude that mul_shr14 returns. f is env_w, complemented when x < 0: it is below Q16 exactly when x pushes
 * outward and the wheel is in the envelope's fade. Any other env_w leaves m as it is. In the fade m becomes m x f, but
 * not less than one slew step below the slot on that side. So the envelope lowers the request no faster than the slew
 * limiter can follow. A faster cut would set sat_last, and that would hold back track_check's counter. The cut only
 * ever reduces m.
 *
 * The products here are 32 bits wide, those of mul_shr14 are 64. Both are the same because |x| x ginv is at most
 * 2208 x 2^18: stage_gate has returned R_STEERING on this call, so g_ok has accepted G >= g_min >= 64 (ginv <= 2^18),
 * and d_limit_v6 has set the limit to at most D_LIMIT_V6_MAX. The ranges of g_min and d_max were checked on this call
 * before that. build.sh checks that the code still says so. If several words are damaged in between, the result is
 * still below 2^18, and the slew step and the slew monitor bound the slot. */
_Static_assert(((int64_t)D_LIMIT_V6_MAX << (GINV_SHIFT - 6)) < (1LL << 32), "|x| x ginv fits 32 bits (G >= 64)");
_Static_assert((((int64_t)D_LIMIT_V6_MAX << (GINV_SHIFT - 6)) >> 14) * (Q16 - 1) < (1LL << 32), "m x f fits 32 bits");
NOINLINE int32_t mul_shr14_env(int32_t a, int32_t b) {
  uint32_t t = (uint32_t)(a >> 31);
  uint32_t f = ST->env_w ^ t;
  int32_t x = (int32_t)(((uint32_t)a ^ t) - t), L = RAM_S16(STOCK_LIM);
  int32_t m = (int32_t)(((uint32_t)x * (uint32_t)b) >> 14);   /* |a| x ginv >> 14 */
  /* For the warning in taper_v6 on the next tick: is the request outward, and |a| at least 7/8 of stock's limit word? f
   * has been read, and taper_v6 writes env_w again. */
  ST->env_w = (f <= (uint32_t)Q16) & ((x - L) * 8 + L >= 0);
  if (f < (uint32_t)Q16) {
    /* the slot on a's side, one slew step down */
    int32_t e = -(int32_t)(((uint32_t)ST->slot_consumed ^ t) - t) - ST->rl_slot;
    m = imin(m, imax((int32_t)(((uint32_t)m * f) >> 16), e));
  }
  return (int32_t)(((uint32_t)m ^ t) - t);
}

/* ---- the ends of write_permit_v6 --------------------------------------------------------------------------------- */
/* A memory cell or stock's request was wrong on this tick. The second time within WRONG_WIN ticks: stock's fade gain is
 * 0 for this pass (stock writes it anew on each), and stock's own fault bit for lane keeping is set. Lane keeping of
 * any kind is then off until the ignition is off, and power assist stays. Interrupts are masked while the shared word
 * is changed, as stock does it (0xC2E4). */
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
/* The normal way out. A failure is forgotten after WRONG_WIN ticks. */
NOINLINE void tail_v6(int32_t seen, int32_t bad) {
  if (bad) {
    hit_v6(seen);
    return;
  }
  ST->rb_n = (uint8_t)(ST->rb_n - (ST->rb_n != 0));
  write_permit(seen);
}
/* Stock mode. The torque table in the image is raised, so that stock's code lets our torque through. Up to 110 km/h the
 * camera's request is held here to the line of stock's original table: (request + o) x fade gain x G stays within it,
 * where o is the slot and the damping term. It is done before stock's slew limiter, so that stock's monitors see one
 * consistent request. Does nothing if the image's table is not raised (ROM_LIM_KNOT). */
NOINLINE void camera_v6(int32_t seen, int32_t bad, int32_t rq, int32_t o) {
  int32_t v = RAM_S16(SPEED), g = (RAM_S16(G_ADDR) * RAM_S16(FADE_GAIN)) >> 10;
  ST->rq_n = 0;
  ST->ow_n = 0;
  if (*(const volatile uint16_t *)ROM_LIM_KNOT > STK_FLOOR && v < FAC_V1 && g >= FAC_G_MIN) {
    int32_t k = imax(v, FAC_VL) - FAC_V0;      /* stock's line: flat to 20 km/h, then falling in two pieces */
    int32_t l = (int32_t)udiv24((uint32_t)imax(FAC_T0 - ((k * (k < 0 ? FAC_KL : FAC_K)) >> 6), STK_FLOOR) << 10,
                                (uint32_t)g);
    /* only ever nearer to 0, never the other sign */
    RAM_S16(RQ_CELL) = (int16_t)sat(rq, imin(-l - o, 0), imax(l - o, 0));
  }
  tail_v6(seen, bad);
}

/* ---- a faster divide --------------------------------------------------------------------------------------------- */
/* track_check divides by h_lo - hands_t_on, which is 358 in every image (the builder refuses another). n / 358 is
 * (n x 11997116) >> 32 for every n below 2^24, which is all that udiv24 takes. Any other divisor goes to udiv24. */
NOINLINE uint32_t udiv24_v6(uint32_t n, uint32_t d) {
  if (d != 358u) return udiv24(n, d);
  return (uint32_t)(((uint64_t)n * 11997116u) >> 32);
}
