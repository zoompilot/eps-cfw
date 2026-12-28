/*
 * Copyright (c) 2026-, Zeph Leggett.
 *
 * This file is part of zoompilot and is licensed under the MIT License.
 * See the LICENSE.md file in the root directory for more details.
 *
 * Lets stock engage lane keeping sooner after a stop. Region 1 (cave.h); implements spec/engage_seed.py.
 *
 * Stock's LKAS state machine waits in state 3 until its counter 0xFFF85C6E has reached 750 passes before it lets lane
 * keeping engage. When the car has stopped with lane keeping on and moves off again, this file sets that counter to
 * 750 - seed_n, so that only seed_n passes are left. It does so only if every condition in seed_decide() holds. Stock
 * checks its own conditions right after that on the same pass, and sets the counter back to 0 if one of them fails. If
 * that happens before lane keeping engages, the counter is set again as soon as every condition holds.
 *
 * seed_tick() runs on every pass of the state machine, just before it. entry_engage.S calls it, with the speed word
 * that the state machine is about to get.
 *
 * It writes its own block (0xFFF85F00, 0x40 bytes) and stock's counter. Of the main state block it reads the magic and
 * the permit that write_permit() leaves there; ST is not available here (cave.h). Every other input is read once, at
 * entry, into struct seed_in.
 */
#include "cave.h"

/* A field of the block at SEED_BASE + off, followed by its complement. */
#define SEED_V(off)  RAM_U16(SEED_BASE + (off))
#define SEED_C(off)  RAM_U16(SEED_BASE + (off) + 2)

NOINLINE void seed_put(int32_t off, int32_t v) {
  SEED_V(off) = (uint16_t)v;
  SEED_C(off) = (uint16_t)~(uint16_t)v;
}

NOINLINE void seed_tick(int32_t r14) {
  struct seed_in in;
  seed_snapshot(&in);
  seed_body(&in, (int16_t)r14);
}

NOINLINE void seed_snapshot(struct seed_in *in) {
  in->lk_state = RAM_U8(LK_STATE);
  in->f211_0 = RAM_U8(F211_0);
  in->f211_1 = RAM_U8(F211_1);
  in->f211_2 = RAM_U8(F211_2);
  in->speed_bad = RAM_U8(SPEED_BAD);
  in->deb_ctr = RAM_U16(DEB_CTR);
  in->p_rx = RAM_U8(P_RX);
  in->p_err = RAM_U8(P_ERR);
  in->p_ctr = RAM_U8(P_CTR);
  in->p_pc = RAM_U8(P_PC);
  in->p_req = RAM_U16(P_REQ);
  in->p_p8 = RAM_U16(P_P8);
  in->tick_c50 = RAM_U16(TICK_C50);
  in->main_magic = RAM_U32(STATE_BASE + offsetof(struct cave_state, magic));
  in->permit = RAM_U16(STATE_BASE + offsetof(struct cave_state, permit));
  in->permit_cmp = RAM_U16(STATE_BASE + offsetof(struct cave_state, permit_cmp));
}

/* Is the magic there and does every field match its complement? */
NOINLINE int32_t seed_block_ok(void) {
  if (RAM_U32(SEED_BASE + SEED_F_MAGIC) != SEED_MAGIC) return 0;
  static const uint8_t offs[] = {SEED_F_STOP, SEED_F_GOOD, SEED_F_AGE, SEED_F_LAST_CTR, SEED_F_C50, SEED_F_COUNT};
  for (uint32_t k = 0; k < sizeof(offs); k++)
    if ((uint16_t)(SEED_V(offs[k]) ^ SEED_C(offs[k])) != 0xFFFFu) return 0;
  return 1;
}

/* Start the block again: no stop seen, no good frames. */
NOINLINE void seed_init_block(void) {
  volatile uint32_t *w = (volatile uint32_t *)SEED_BASE;
  for (int32_t i = 0; i < SEED_SIZE / 4; i++) w[i] = 0;
  RAM_U32(SEED_BASE + SEED_F_MAGIC) = SEED_MAGIC;
  seed_put(SEED_F_STOP, 0);
  seed_put(SEED_F_GOOD, 0);
  seed_put(SEED_F_AGE, SEED_CNT_MAX);
  seed_put(SEED_F_LAST_CTR, 0xFF);
  seed_put(SEED_F_C50, 0xFFFF);
  seed_put(SEED_F_COUNT, 0);
}

NOINLINE void seed_body(const struct seed_in *in, int32_t speed) {
  /* a damaged or new block: start it again and decide nothing on this call */
  if (!seed_block_ok()) {
    seed_init_block();
    seed_put(SEED_F_C50, in->tick_c50);
    return;
  }
  /* did this call follow the last one directly? stock's 200 ms countdown must have gone down by one; if not, forget the
   * frames seen so far */
  int32_t c50 = in->tick_c50;
  int32_t p_c50 = SEED_V(SEED_F_C50);
  int32_t want = p_c50 == 0 ? TICK_C50_PERIOD - 1 : p_c50 - 1;
  if (p_c50 == 0xFFFF || c50 != want) {
    seed_put(SEED_F_GOOD, 0);
    seed_put(SEED_F_AGE, SEED_CNT_MAX);
  }
  seed_put(SEED_F_C50, c50);
  /* good: valid angle frames in a row; age: calls since the last one */
  int32_t good = SEED_V(SEED_F_GOOD), age = SEED_V(SEED_F_AGE);
  if (in->p_rx & P_RX_NEW) {
    int32_t ok = (in->p_err & (P_ERR_CHECKSUM | P_ERR_CTR_REPEAT)) == 0 && in->p_ctr != SEED_V(SEED_F_LAST_CTR);
    if (ok) seed_put(SEED_F_LAST_CTR, in->p_ctr);
    int32_t p8 = in->p_p8;
    int32_t mode = (p8 >> 6) & 3;
    int32_t angle = ok && in->p_req == REQ_ZERO && (p8 >> 8) == MARKER &&
                    (mode == MODE_STANDBY || mode == MODE_DRIVE) && ((p8 >> 2) & 0xF) == 0 && in->p_pc == 0;
    if (angle) {
      good = imin(good + 1, SEED_CNT_MAX);
      age = 0;
    } else {
      good = 0;
      age = imin(age + 1, SEED_CNT_MAX);
    }
  } else {
    age = imin(age + 1, SEED_CNT_MAX);
  }
  seed_put(SEED_F_GOOD, good);
  seed_put(SEED_F_AGE, age);
  /* remember a stop with lane keeping on: state 6 below DROP_SPEED sets it, state 6 at or above clears it */
  int32_t state = in->lk_state;
  if (state == 6) seed_put(SEED_F_STOP, speed < DROP_SPEED ? 1 : 0);
  if (!seed_decide(in, state, speed, good, age)) return;
  int32_t val = DEB_LIMIT - (int32_t)CAL_U16(CAL_seed_n);
  RAM_U16(DEB_CTR) = (uint16_t)val;                       /* the only write to stock's RAM */
  seed_put(SEED_F_COUNT, (SEED_V(SEED_F_COUNT) + 1) & 0xFFFF);
}

/* May the counter be set on this call? 1 only if every condition holds. */
NOINLINE int32_t seed_decide(const struct seed_in *in, int32_t state, int32_t speed, int32_t good, int32_t age) {
  if (in->main_magic != STATE_MAGIC) return 0;
  if (in->permit != SEED_PERMIT_YES || in->permit_cmp != (uint16_t)~(uint16_t)SEED_PERMIT_YES) return 0;
  int32_t n = CAL_U16(CAL_seed_n);
  if ((n ^ (int32_t)CAL_U16(CAL_seed_n_cmp)) != 0xFFFF) return 0;
  if (!(SEED_N_MIN <= n && n <= SEED_N_OFF)) return 0;
  if (state != 3) return 0;
  if (!(GATE_SPEED_MIN <= speed && speed <= GATE_SPEED_MAX)) return 0;
  if (in->f211_0 | in->f211_1 | in->f211_2) return 0;
  if (in->speed_bad != 0) return 0;
  if (SEED_V(SEED_F_STOP) != 1) return 0;
  if (good < SEED_K_FRAMES) return 0;
  if (age > SEED_FRESH_TICKS) return 0;
  if (in->deb_ctr >= DEB_LIMIT - n) return 0;
  return 1;
}
