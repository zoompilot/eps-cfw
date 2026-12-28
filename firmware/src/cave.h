/*
 * Copyright (c) 2026-, Zeph Leggett.
 *
 * This file is part of zoompilot and is licensed under the MIT License.
 * See the LICENSE.md file in the root directory for more details.
 *
 * WP6: KSD5 angle cave, spec revision 2.4 (eps_angle/spec24/reference_model.py). Declarations shared by arith.c and
 * controller.c. Every function named after a spec method implements exactly that method; see review/ for the mapping.
 */
#ifndef CAVE_H
#define CAVE_H

#include <stddef.h>
#include <stdint.h>
#include "gen_consts.h"

#define NOINLINE __attribute__((noinline))

/* ---- memory access ------------------------------------------------------------------------------------------------
 * Stock RAM and the state block are accessed through volatile pointers to fixed addresses (no .data/.bss exists).
 * The calibration is read from flash at CAL_ADDR on every use (spec: "from flash on every use, never copied"). */
/* Revision 3.2 (code space for P1): the state block's base lives in r13 for the whole cave, a GCC global register
 * variable declared at the end of this header (every cave file includes it, so no cave function allocates, saves or
 * writes r13). The main entry stub (entry_main.S) saves stock's r13, sets it to STATE_BASE and restores it on exit; the seed
 * entry neither sets nor reads it (seed.c never uses ST; the builder's walk of the seed entry would find any such access
 * unresolved). Stock functions the cave calls (can_transmit) preserve r8-r14 (SH ABI), as the cave already relied on.
 * Saves the 115 state-base loads (about 450 bytes) of 3.1's build. */
#define ST            st_base
#define RAM_U8(a)     (*(volatile uint8_t *)(a))
#define RAM_U16(a)    (*(volatile uint16_t *)(a))
#define RAM_S16(a)    (*(volatile int16_t *)(a))
#define RAM_S32(a)    (*(volatile int32_t *)(a))
#define RAM_U32(a)    (*(volatile uint32_t *)(a))
#define CAL_S32(off)       (*(const volatile int32_t *)(CAL_ADDR + (off)))
#define CAL_S32I(off, i)   (*(const volatile int32_t *)(CAL_ADDR + (off) + 4u * (uint32_t)(i)))
#define CAL_U16I(off, i)   (*(const volatile uint16_t *)(CAL_ADDR + (off) + 2u * (uint32_t)(i)))
#define CAL_U16(off)       CAL_U16I(off, 0)

/* Revision 2.4 D: every write of slot_consumed also writes its one's complement to slot_cmp (spec AngleRef.set). */
#define SET_SLOT_CONSUMED(v) do { int16_t s_c_ = (int16_t)(v); ST->slot_consumed = s_c_; \
                                  ST->slot_cmp = (uint16_t)~(uint16_t)s_c_; } while (0)
/* Revision 2.6.4 (P2): so does every write of the slew monitor's word (spec AngleRef.set "mon_slot"). */
#define SET_MON(v) do { int16_t m_s_ = (int16_t)(v); ST->mon_slot = m_s_; \
                        ST->mon_cmp = (uint16_t)~(uint16_t)m_s_; } while (0)

/* Revision 2.5: one row of consts.fw_range_table() (generated, gen_consts.range_table), 12 bytes. */
struct cal_row {
  int32_t lo;
  uint32_t span;         /* hi - lo (fixed kinds; 0 for the d_max kinds) */
  uint16_t offk;         /* byte offset of the row's first word (bits 12-0) | kind << 13 */
  uint8_t n;             /* words */
  uint8_t first;         /* index of the first word in the rotation (Cal.range_words) */
};
#define ROW_OFF(r)   ((r)->offk & 0x1FFFu)
#define ROW_KINDOF(r) ((r)->offk >> 13)   /* ROW_S32, ROW_DMAX (lo..d_max), ROW_DMAX16 (lo..d_max << 16), ROW_U16 */
_Static_assert(sizeof(struct cal_row) == 12, "cal_row");

/* ---- one tick's stock inputs ----------------------------------------------------------------------------------------
 * Every stock RAM location the spec reads is read exactly once, at cave entry, in snapshot() (controller.c). The spec
 * assumes stock RAM does not change during a cave call; reading once makes the C independent of any interrupt that
 * might update a sensor word mid-tick, and every stage sees one consistent set. The cave writes SLOT and the fade
 * pair but never reads them back after entry, so a snapshot is exactly the spec's semantics. */
struct tick_in {
  uint8_t p_rx, p_err, p_ctr, p_pc;            /* P+0x14, P+0x12, P+0, P+0xC */
  uint16_t p_req, p_p8, p_pa;                  /* P+2, P+8, P+0xA */
  uint8_t lk_state, lk_torque_on, variant, sas_invalid;
  uint16_t fault_word, abs_ok_w;
  uint8_t abs_ok_b, abs_bad_b, fade_state, buzz;
  int16_t speed, m_rel, m_abs, sas, motor_w, driver_t, g, slot_entry, stock_lim, motor_cmd;
  int16_t speed_target;                        /* revision 2.2: 0xFFF8A13A, the speed slew target (page SPEED) */
  uint8_t speed_bad;                           /* revision 2.2: 0xFFF8A168, speed not trusted (reason 11) */
  uint16_t tick_t0, tick_c50;                  /* revision 2.4: 0xFFF8B110 TCNT_1 at tick start, 0xFFF8B112 200 ms countdown */
  int16_t fade_gain;                           /* revision 2.4: 0xFFF85056 as stock left it (fade witness, fade_entry) */
  uint32_t crc_b;                              /* revision 2.4: 0xFFF84DA4 background CRC block B pointer */
  uint32_t seed_magic;                         /* revision 2.5: 0xFFF85F00, the seed routine's magic (telemetry only) */
  uint16_t seed_count, seed_count_cmp;         /* revision 2.5: its count pair (page TBAR byte 6) */
  uint16_t stock_ovr;                          /* revision 2.7 round 4: 0xFFF85C76, stock's override-exit counter */
  /* per-tick values the spec keeps in Python attributes (self._dlim, self._stock_binds, self._lim, self._auth_binds,
   * self._dt) */
  int32_t v_raw;                               /* sat(SPEED, 0, SPEED_MAX_RAW) */
  int32_t dlim;                                /* d_limit()[0] */
  int32_t lim;                                 /* stage_clamp's lim (A) */
  int32_t dt;                                  /* revision 2.4: stage_ticks' dt, TCNT_1 counts since the previous call */
  uint8_t stock_binds;                         /* d_limit()[1], cleared when the authority table binds (rev 2.3) */
  uint8_t auth_binds;                          /* revision 2.3 P1: A(v) < min(d_max, stock limit) */
  int16_t ff;                                  /* revision 2.8: stage_ff's result this tick (spec self._ffo); 3.1: after the dlim clamp */
};
/* layout pinned for the emulator harness (emu/cavemu.py TICK_IN), which also checks it against snapshot() */
_Static_assert(offsetof(struct tick_in, p_req) == 4 && offsetof(struct tick_in, lk_state) == 10 &&
               offsetof(struct tick_in, fault_word) == 14 && offsetof(struct tick_in, abs_ok_b) == 18 &&
               offsetof(struct tick_in, speed) == 22 && offsetof(struct tick_in, motor_cmd) == 40 &&
               offsetof(struct tick_in, speed_target) == 42 && offsetof(struct tick_in, speed_bad) == 44 &&
               offsetof(struct tick_in, tick_t0) == 46 && offsetof(struct tick_in, tick_c50) == 48 &&
               offsetof(struct tick_in, fade_gain) == 50 && offsetof(struct tick_in, crc_b) == 52 &&
               offsetof(struct tick_in, seed_magic) == 56 && offsetof(struct tick_in, seed_count) == 60 &&
               offsetof(struct tick_in, seed_count_cmp) == 62 &&
               offsetof(struct tick_in, stock_ovr) == 64 &&
               offsetof(struct tick_in, v_raw) == 68 && offsetof(struct tick_in, dlim) == 72 &&
               offsetof(struct tick_in, lim) == 76 && offsetof(struct tick_in, dt) == 80 &&
               offsetof(struct tick_in, stock_binds) == 84 && offsetof(struct tick_in, auth_binds) == 85 && offsetof(struct tick_in, ff) == 86 &&
               sizeof(struct tick_in) == 88, "tick_in layout");

/* ---- revision 2.5: the seed routine's inputs (spec engage_seed.SEED_SNAPSHOT, read once at entry) ------------------- */
struct seed_in {
  uint8_t lk_state, f211_0, f211_1, f211_2, speed_bad;   /* 0xFFF85C20, the three 0x211 bytes, 0xFFF8A168 */
  uint16_t deb_ctr;                                     /* 0xFFF85C6E */
  uint8_t p_rx, p_err, p_ctr, p_pc;
  uint16_t p_req, p_p8;
  uint16_t tick_c50;
  uint32_t main_magic;                                  /* the main block's magic and permit pair (read only) */
  uint16_t permit, permit_cmp;
};
_Static_assert(sizeof(struct seed_in) == 28, "seed_in layout");
/* revision 2.1 and later: struct tick_in is the spec's SNAPSHOT field for field, and (2.5) struct seed_in is
 * engage_seed.SEED_SNAPSHOT (generated asserts; the build fails otherwise) */
#include "gen_snapshot.h"

/* ---- arith.c: the spec's integer helpers, bit-exact ---------------------------------------------------------------- */
int32_t rtz(int32_t x, int32_t n);
int32_t mul_shr0(int32_t a, int32_t b);
int32_t mul_shr8(int32_t a, int32_t b);
int32_t mul_shr14(int32_t a, int32_t b);
int32_t mul_shr16(int32_t a, int32_t b);
static inline int32_t sat(int32_t x, int32_t lo, int32_t hi) { return x < lo ? lo : (x > hi ? hi : x); }
int32_t ssat(int32_t x, int32_t m);
int32_t iabs(int32_t x, int32_t m);
static inline int32_t imin(int32_t a, int32_t b) { return a < b ? a : b; }
static inline int32_t imax(int32_t a, int32_t b) { return a > b ? a : b; }
int32_t recip24(int32_t g);
uint32_t udiv24(uint32_t n, uint32_t d);
int32_t rate_limit(int32_t s_req, int32_t s_prev, int32_t rl);
uint32_t tx_checksum(uint32_t addr, const volatile uint8_t *b);

/* ---- controller.c ---------------------------------------------------------------------------------------------------------- */
void angle_tick(void);
void snapshot(struct tick_in *in);
void fw_tick(struct tick_in *in);
int32_t fw_tick_body(struct tick_in *in);
void write_permit(int32_t fault_seen);
void tx_send(void);
/* seed.c (revision 2.5) */
void seed_tick(int32_t r14);
void seed_snapshot(struct seed_in *in);
void seed_put(int32_t off, int32_t v);
int32_t seed_block_ok(void);
void seed_init_block(void);
void seed_body(const struct seed_in *in, int32_t speed);
int32_t seed_decide(const struct seed_in *in, int32_t state, int32_t speed, int32_t good, int32_t age);
int32_t path_next_tick(const struct tick_in *in);
int32_t stock_inhibit(const struct tick_in *in);
void disarm(void);
void gap_reset(void);
void tx_restart(void);
void stage_magic(void);
int32_t tk_count(void);
int32_t cal_ok(void);
int32_t ranges_ok(void);
int32_t cross_ok(void);
int32_t row_ok(int32_t k);
uint32_t halfword_sum(int32_t ix, int32_t n);
void stage_scrub(int32_t v_raw, int32_t live);
int32_t segment(int32_t v_raw);
void scrub_sum(void);
int32_t stage_ticks(struct tick_in *in);
int32_t state_ok(void);
void state_fault(int32_t m);
int32_t stale_due(const struct tick_in *in);
void fade_entry(int32_t gain_in);
int32_t frame_is_good(const struct tick_in *in);
int32_t target_a(int32_t p8, int32_t pa);
void latch_fault(int32_t reason);
void stage_intake(const struct tick_in *in);
void accept(int32_t tgt);
int32_t jump_allow(int32_t v_raw);
int32_t stage_feedback(const struct tick_in *in, int32_t *theta_a);
int32_t mm_tol(const struct tick_in *in);
int32_t theta_none(void);
int32_t g_ok(const struct tick_in *in);
int32_t stage_gate(const struct tick_in *in, int32_t inhibit);
void reset_loop(int32_t theta_ok, int32_t theta_a, int32_t m);
void gate_to_zero(int32_t theta_ok, int32_t theta_a, int32_t reason, int32_t m);
int32_t release(void);
void write_slot(int32_t s, int32_t g);
int32_t slew_ok(int32_t s, int32_t g);
int32_t interp(uint32_t tab, int32_t v_raw);
int32_t interp_floor(uint32_t tab, int32_t v_raw);
int32_t auth_cap(int32_t v_raw);
int32_t ff_cap(int32_t v_raw, int32_t *cap);
void steer(struct tick_in *in, int32_t theta_a);
int32_t stage_clamp(struct tick_in *in);
void set_flag(int32_t bit);
void d_limit(struct tick_in *in);
void stage_shaper(const struct tick_in *in, int32_t c_a);
int32_t taper(int32_t theta_a);
int32_t taper_freezes(int32_t taper_k, int32_t d_sat, int32_t theta_a);
int32_t stage_loop(struct tick_in *in, int32_t theta_a, int32_t c_a, int32_t *taper_k);
int32_t stage_ff(int32_t v_raw);
void stage_authority(const struct tick_in *in);
int32_t stage_law(const struct tick_in *in);
int32_t stage_output(const struct tick_in *in, int32_t d, int32_t gain, int32_t taper_k, int32_t theta_a);
void stage_telemetry(const struct tick_in *in, int32_t force);
int32_t next_ctr(int32_t which);
int32_t armed_bit(void);
void frame_fast(const struct tick_in *in, int32_t ctr);
void frame_slow(const struct tick_in *in, int32_t ctr, int32_t page);

register volatile struct cave_state *st_base __asm__("r13");   /* revision 3.2: STATE_BASE, set by entry_main.S */

#endif
