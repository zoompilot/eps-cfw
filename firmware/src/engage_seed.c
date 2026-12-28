/*
 * Copyright (c) 2026-, Zeph Leggett.
 *
 * This file is part of zoompilot and is licensed under the MIT License.
 * See the LICENSE.md file in the root directory for more details.
 *
 * WP6 revision 2.5: the engage-seed routine, the second entry (spec eps_angle/spec25/engage_seed.py, class
 * EngageSeed). Called from entry_engage.S after the stock 0x4B734, with the speed word r14 as the argument, on every
 * lkas_step pass, before the stock state machine. One call of seed_tick() is one EngageSeed.tick(r14).
 *
 * Shares nothing writable with the main cave (controller.c): reads the main block's magic and permit pair, the stock words
 * of SEED_SNAPSHOT and the flash pair seed_n / seed_n_cmp; writes its own block (0xFFF85F00, 0x40 bytes) and, only
 * when every condition of decide() holds, the stock engage counter 0xFFF85C6E := 750 - seed_n. Nothing else.
 * Every stock and main-block word is read once, at entry, into struct seed_in (the spec's snapshot()).
 */
#include "cave.h"

/* One field pair of the block: value at SEED_BASE + off, its one's complement at + 2 (spec put / get). */
#define SEED_V(off)  RAM_U16(SEED_BASE + (off))
#define SEED_C(off)  RAM_U16(SEED_BASE + (off) + 2)

NOINLINE void seed_put(int32_t off, int32_t v) {
  SEED_V(off) = (uint16_t)v;
  SEED_C(off) = (uint16_t)~(uint16_t)v;
}

/* EngageSeed.tick: snapshot, then the routine. r14 is the speed word as the s16 the state machine stores (mov.w at
 * 0x4A880); the spec asserts it is an s16. */
NOINLINE void seed_tick(int32_t r14) {
  struct seed_in in;
  seed_snapshot(&in);
  seed_body(&in, (int16_t)r14);
}

/* EngageSeed.snapshot (SEED_SNAPSHOT order; asserted in gen_snapshot.h). */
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

/* EngageSeed.block_ok: magic, and every field pair intact. */
NOINLINE int32_t seed_block_ok(void) {
  if (RAM_U32(SEED_BASE + SEED_F_MAGIC) != SEED_MAGIC) return 0;
  static const uint8_t offs[] = {SEED_F_STOP, SEED_F_GOOD, SEED_F_AGE, SEED_F_LAST_CTR, SEED_F_C50, SEED_F_COUNT};
  for (uint32_t k = 0; k < sizeof(offs); k++)
    if ((uint16_t)(SEED_V(offs[k]) ^ SEED_C(offs[k])) != 0xFFFFu) return 0;
  return 1;
}

/* EngageSeed.init_block: zero the block, magic, then every field to its INIT value (spec INIT order). */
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

/* EngageSeed._tick. */
NOINLINE void seed_body(const struct seed_in *in, int32_t speed) {
  /* (0) own block: any doubt re-initialises it, and nothing is decided on that call */
  if (!seed_block_ok()) {
    seed_init_block();
    seed_put(SEED_F_C50, in->tick_c50);
    return;
  }
  /* (1) call continuity: TICK_C50 must be the previous value - 1 (mod 50), else the frame history is dropped */
  int32_t c50 = in->tick_c50;
  int32_t p_c50 = SEED_V(SEED_F_C50);
  int32_t want = p_c50 == 0 ? TICK_C50_PERIOD - 1 : p_c50 - 1;
  if (p_c50 == 0xFFFF || c50 != want) {
    seed_put(SEED_F_GOOD, 0);
    seed_put(SEED_F_AGE, SEED_CNT_MAX);
  }
  seed_put(SEED_F_C50, c50);
  /* (2) frame history: good angle frames in a row, and calls since the last one */
  int32_t good = SEED_V(SEED_F_GOOD), age = SEED_V(SEED_F_AGE);
  if (in->p_rx & P_RX_NEW) {
    int32_t ok = (in->p_err & (P_ERR_CHECKSUM | P_ERR_CTR_REPEAT)) == 0 && in->p_ctr != SEED_V(SEED_F_LAST_CTR);
    if (ok) seed_put(SEED_F_LAST_CTR, in->p_ctr);
    int32_t p8 = in->p_p8;
    int32_t mode = (p8 >> 6) & 3;
    int32_t angle = ok && in->p_req == REQ_ZERO && (p8 >> 8) == MARKER && (mode == MODE_STANDBY || mode == MODE_DRIVE) &&
                    ((p8 >> 2) & 0xF) == 0 && in->p_pc == 0;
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
  /* (3) the stop latch: set on a call that sees state 6 with speed < 1, cleared by state 6 with speed >= 1 */
  int32_t state = in->lk_state;
  if (state == 6) seed_put(SEED_F_STOP, speed < DROP_SPEED ? 1 : 0);
  if (!seed_decide(in, state, speed, good, age)) return;
  int32_t val = DEB_LIMIT - (int32_t)CAL_U16(CAL_seed_n);
  RAM_U16(DEB_CTR) = (uint16_t)val;                       /* the one allowed stock write */
  seed_put(SEED_F_COUNT, (SEED_V(SEED_F_COUNT) + 1) & 0xFFFF);
}

/* EngageSeed.decide: 1 = "seed", every condition holds on this call. */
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
