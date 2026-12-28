/*
 * Copyright (c) 2026-, Zeph Leggett.
 *
 * This file is part of zoompilot and is licensed under the MIT License.
 * See the LICENSE.md file in the root directory for more details.
 *
 * What all of the firmware's C files share, and the rules they follow. Read this first.
 *
 * What it is. The EPS keeps its stock firmware. Our code is linked into stretches of flash that stock leaves erased
 * (0xFF); such a stretch is called a cave. Two words of stock's flash that hold the address of a function are changed
 * to name ours instead: 0x490CC, used on every 4 ms tick on which stock's LKAS output runs (entry_main.S), and 0x48C00,
 * used on every pass of stock's LKAS state machine (entry_engage.S). The image builder in builder/ writes both words.
 *
 * Where it sits. There are four regions. Bytes that are free at the edges of a stretch stay 0xFF.
 *   region 1  0x4BB00..0x4EFFB  controller.c, arith.c, engage_seed.c, entry_main.S, entry_engage.S, and at its end
 *                               ("the tail", 0x4EF50) stage_clamp_v6. The main calibration follows at 0x4F00C.
 *   region 2  0x5B1DC..0x5BFE3  safety_checks.c. The enable block (CAL53_ADDR) follows at 0x5BFE4.
 *   region 3  0x574B0..0x57B9F  raised_torque.c. The raised-torque block (CAL6_ADDR) follows at 0x57BA0.
 *   region 4  0x479F0..0x47FFF  the functions of safety_checks.c that are marked R4.
 *
 * How the regions reach each other. Region 1 is the code of an earlier version, and build.sh refuses any other bytes. A
 * function in it that has to behave differently is not edited but replaced. The compiler calls a function through a
 * 32-bit word behind the calling function that holds the target's address (a "literal"). The build changes such a word
 * to the address of the replacement in region 2, 3 or 4. So where stage_loop in controller.c says interp(...),
 * interp_v53 runs. Replacements have the name of the original and end in _v53 or _v6; there are two with other names,
 * sec_check for stage_authority and mul_shr14_env for mul_shr14. consts.R2_LITERALS lists the 24 words, and the table
 * at the top of controller.c shows them in call order. Regions 2, 3 and 4 call region 1 and each other directly.
 *
 * Rules for the code.
 *   - No .data and no .bss. There is no start-up code that could fill them. The state is struct cave_state at the fixed
 *     address STATE_BASE, always reached through ST.
 *   - The calibration is read from flash at every use and never copied to RAM.
 *   - No division, no floating point and no libgcc helpers; build.sh refuses them. udiv24 divides by shift and
 *     subtract.
 *   - One C function per method of the model in spec/reference_model.py, with the same name.
 *   - No constant is typed by hand: gen_consts.h is generated from spec/consts.py by gen/gen_consts.py.
 *
 * Units.
 *   tick   one call, 4 ms
 *   A      angle, 1/160 deg. The motor position counts 1/16 deg (A_PER_M16), openpilot's frame 0.1 deg (A_PER_TGT).
 *   v_raw  speed, 0.5 km/h
 *   u      output unit of torque: what the demand d is in. The slot value is -d x 1024 / G, G = stock's gain word.
 *   T      the torque of the driver's hands (DRIVER_T), 256 counts per Nm
 *   _q8, _q16   fixed point with 8 or 16 fraction bits; Q16 is 1.0
 * Our angles and torques have openpilot's sign, which is the opposite of stock's for the slot, the motor and T.
 */
#ifndef CAVE_H
#define CAVE_H

#include <stddef.h>
#include <stdint.h>
#include "gen_consts.h"

#define NOINLINE __attribute__((noinline))

/* ---- memory access --------------------------------------------------------------------------------------------------
 * Stock's RAM, the state block and the calibration are read and written through volatile pointers to fixed addresses.
 *
 * ST, the base of the state block, is in register r13 in all of our code (the declaration at the end of this file).
 * entry_main.S saves stock's r13, sets it and puts it back. entry_engage.S does not set it, so engage_seed.c must not
 * use ST. Stock functions that we call keep r13. This saves loading the address at every access. */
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

/* slot_consumed, the slot value that stock took over, is stored with its complement so that damage shows. */
#define SET_SLOT_CONSUMED(v) do { int16_t s_c_ = (int16_t)(v); ST->slot_consumed = s_c_; \
                                  ST->slot_cmp = (uint16_t)~(uint16_t)s_c_; } while (0)
/* So is the slew monitor's own copy of the slot. */
#define SET_MON(v) do { int16_t m_s_ = (int16_t)(v); ST->mon_slot = m_s_; \
                        ST->mon_cmp = (uint16_t)~(uint16_t)m_s_; } while (0)

/* One row of the calibration's range table (consts.fw_range_table()): the allowed range of n words. */
struct cal_row {
  int32_t lo;
  uint32_t span;         /* highest - lowest value; 0 for the kinds that go up to d_max */
  uint16_t offk;         /* byte offset of the row's first word (bits 12-0) | kind << 13 */
  uint8_t n;             /* words */
  uint8_t first;         /* index of the first word in the rotating check */
};
#define ROW_OFF(r)   ((r)->offk & 0x1FFFu)
#define ROW_KINDOF(r) ((r)->offk >> 13)   /* ROW_S32, ROW_DMAX (lo..d_max), ROW_DMAX16 (lo..d_max << 16), ROW_U16 */
_Static_assert(sizeof(struct cal_row) == 12, "cal_row");

/* ---- one tick's inputs ----------------------------------------------------------------------------------------------
 * Every stock RAM word that region 1 uses is read once, at the start of the tick, by snapshot() in controller.c. An
 * interrupt that updates a sensor word in the middle of a tick then changes nothing, and all stages see the same
 * values. We write SLOT and the fade words, but never read them back from here. */
struct tick_in {
  uint8_t p_rx, p_err, p_ctr, p_pc;            /* P+0x14, P+0x12, P+0, P+0xC */
  uint16_t p_req, p_p8, p_pa;                  /* P+2, P+8, P+0xA */
  uint8_t lk_state, lk_torque_on, variant, sas_invalid;
  uint16_t fault_word, abs_ok_w;
  uint8_t abs_ok_b, abs_bad_b, fade_state, buzz;
  int16_t speed, m_rel, m_abs, sas, motor_w, driver_t, g, slot_entry, stock_lim, motor_cmd;
  int16_t speed_target;                        /* 0xFFF8A13A: the speed that stock's speed word moves to */
  uint8_t speed_bad;                           /* 0xFFF8A168: stock does not trust the speed */
  uint16_t tick_t0, tick_c50;                  /* 0xFFF8B110: TCNT_1 at tick start; 0xFFF8B112: 200 ms countdown */
  int16_t fade_gain;                           /* 0xFFF85056: stock's fade gain as stock left it */
  uint32_t crc_b;                              /* 0xFFF84DA4: where stock's background CRC of block B is */
  uint32_t seed_magic;                         /* 0xFFF85F00: the magic of engage_seed.c's block (telemetry only) */
  uint16_t seed_count, seed_count_cmp;         /* and its count with complement (telemetry only) */
  uint16_t stock_ovr;                          /* 0xFFF85C76: stock's counter of ticks in which the driver overrides */
  /* Values that the stages compute on this tick and pass on. */
  int32_t v_raw;                               /* SPEED limited to 0..SPEED_MAX_RAW */
  int32_t dlim;                                /* torque limit, u */
  int32_t lim;                                 /* limit of the target angle, A */
  int32_t dt;                                  /* TCNT_1 counts since the previous call */
  uint8_t stock_binds;                         /* stock's own limit word is the one that limits dlim */
  uint8_t auth_binds;                          /* unused, always 0 */
  int16_t ff;                                  /* the feed-forward, u, limited to dlim */
};
/* emulator/cavemu.py builds this struct by hand (its TICK_IN), so the layout is fixed here. */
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
               offsetof(struct tick_in, stock_binds) == 84 && offsetof(struct tick_in, auth_binds) == 85 &&
               offsetof(struct tick_in, ff) == 86 && sizeof(struct tick_in) == 88, "tick_in layout");

/* ---- the inputs of engage_seed.c, read once at its entry --------------------------------------------------------- */
struct seed_in {
  uint8_t lk_state, f211_0, f211_1, f211_2, speed_bad;   /* LKAS state; three bytes of CAN 0x211; as above */
  uint16_t deb_ctr;                                     /* 0xFFF85C6E: stock's engage counter */
  uint8_t p_rx, p_err, p_ctr, p_pc;
  uint16_t p_req, p_p8;
  uint16_t tick_c50;
  uint32_t main_magic;                                  /* the main state block's magic and permit (read only) */
  uint16_t permit, permit_cmp;
};
_Static_assert(sizeof(struct seed_in) == 28, "seed_in layout");
/* Generated asserts: both structs have the fields, order and widths of the model's SNAPSHOT and SEED_SNAPSHOT. */
#include "gen_snapshot.h"

/* ---- arith.c ----------------------------------------------------------------------------------------------------- */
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
uint32_t tx_checksum(uint32_t addr, const volatile uint8_t *b);

/* ---- controller.c ------------------------------------------------------------------------------------------------ */
void angle_tick(void);
void snapshot(struct tick_in *in);
void fw_tick(struct tick_in *in);
int32_t fw_tick_body(struct tick_in *in);
void write_permit(int32_t fault_seen);
void tx_send(void);
/* ---- engage_seed.c ----------------------------------------------------------------------------------------------- */
void seed_tick(int32_t r14);
void seed_snapshot(struct seed_in *in);
void seed_put(int32_t off, int32_t v);
int32_t seed_block_ok(void);
void seed_init_block(void);
void seed_body(const struct seed_in *in, int32_t speed);
int32_t seed_decide(const struct seed_in *in, int32_t state, int32_t speed, int32_t good, int32_t age);
/* ---- controller.c again ------------------------------------------------------------------------------------------ */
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

register volatile struct cave_state *st_base __asm__("r13");   /* STATE_BASE, set by entry_main.S */

#endif
