/*
 * Copyright (c) 2026-, Zeph Leggett.
 *
 * This file is part of zoompilot and is licensed under the MIT License.
 * See the LICENSE.md file in the root directory for more details.
 *
 * WP6: the KSD5 angle cave, integer spec revision 2.5 (eps_angle/spec25/reference_model.py, class AngleRef). The
 * engage-seed routine (second entry, spec engage_seed.py) is a separate file, seed.c.
 *
 * One call of angle_tick() is one AngleRef.fw_tick() plus the telemetry transmit. It is called by the trampoline
 * (entry_main.S) from the hook at 0x49044 inside lkas_step, in the 4 ms main loop, only on ticks where lkas_step takes the
 * LKAS output path; lkas_output 0x4A43A runs right after and consumes the slot and the fade gain.
 *
 * Structure: one C function per spec method, same name, same order of reads and writes on the state block, so the
 * disassembly can be checked against the spec line by line (review/). Arithmetic helpers are in arith.c.
 * Conventions:
 *   - spec `self.st(x)` / `self.set(x, v)` = ST->x; spec `self.rd(addr)` of stock RAM = the tick_in snapshot;
 *   - spec `self.cal.s32(name)` = CAL_S32(CAL_name), read from flash at every use;
 *   - spec theta_a None = theta_ok 0;
 *   - spec add/sub/mul (checked) = plain s32 arithmetic (wraps under -fwrapv; the spec proves no overflow).
 * Writes outside the state block: SLOT (write_slot), FADE_INTEG/FADE_GAIN (stage_authority, steering with fade state
 * 1 only), and in tx_send the two TX buffers of handles 2/1 plus whatever can_transmit itself writes.
 * Revision 2.4 reads four more stock words (TICK_T0, TICK_C50, FADE_GAIN, CRC_PTR_B, all in the snapshot) and writes
 * nothing new outside the state block. Revision 2.5 reads the seed routine's magic and count pair (telemetry only),
 * writes the permit pair at the end of every call (inside the state block), and nothing new outside it.
 * Revision 2.6.2 (spec26): the w_op low-pass is a 12-tap FIR on the raw MOTOR_W history wop_h[] (state 0x08C..0x0A1,
 * primed with the call's read in reset_loop), and cross_ok's ffcap_le_auth counts kv_sat where kv_q16 > 0. Nothing new
 * is read or written outside the state block.
 * Revision 2.6.3 (spec26): stage_ff saturates the whole feed-forward (capped part plus kv) to +-A(v) = auth_cap(v_raw).
 * No new state, no new calibration word, nothing new read or written outside the state block.
 * Revision 3.1 (spec30 at 3.1, BUILD 0x13): stage_loop saturates the feed-forward to this tick's dlim as well (spec
 * ff_dlim), and track_check judges the wrong-way push against the feed-forward and holds while the slew limiter brings
 * the output round toward r. The integrator unwinds I_FAST times as fast against an opposing error above I_FAST_E_A
 * (stage_loop) and is cut to I_ZC when the reference crosses zero above v_freeze (stage_shaper). No new state, no new
 * calibration word, nothing new read or written outside the state block.
 * Revision 3.2 (spec30 at 3.2, BUILD 0x14): the fast feedback frame goes out on ADDR_FB_FAST (0x219) instead of 0x6B2.
 * The ID itself is the stock transmit table's entry for handle 2, which the builder rewrites (consts.TX_ID_SITE); here
 * only the checksum, which covers both address bytes, follows it. No other code change.
 */
#include "cave.h"

static const uint8_t page_seq[N_PAGES] = PAGE_SEQ_INIT;
/* revision 2.5: consts.fw_range_table() rows in table order, the rotation's word -> row map, and the check-before-use
 * lists (consts.IO_WORDS, STEER_WORDS, KNOT_TABLES) as row indices (all generated) */
static const struct cal_row cal_rows[N_CAL_ROWS] = CAL_ROWS_INIT;
static const uint8_t cal_word_row[N_CAL_WORDS] = CAL_WORD_ROW_INIT;
static const uint8_t io_rows[N_IO_ROWS] = IO_ROWS_INIT;
static const uint8_t steer_rows[N_STEER_ROWS] = STEER_ROWS_INIT;
static const uint8_t knot_rows[N_KNOT_ROWS] = KNOT_ROWS_INIT;

typedef int32_t (*can_transmit_fn)(int32_t handle);
#define can_transmit ((can_transmit_fn)CAN_TRANSMIT)

/* ======================================================================================================== entry === */

/* Called from entry_main.S. Not part of the spec: snapshot, the spec tick, then the transmit of what the tick built. */
NOINLINE void angle_tick(void) {
  struct tick_in in;
  snapshot(&in);
  fw_tick(&in);
  tx_send();
}

/* Read every stock input once, at entry (spec AngleRef.snapshot, SNAPSHOT order; asserted in gen_snapshot.h). */
NOINLINE void snapshot(struct tick_in *in) {
  in->p_rx = RAM_U8(P_RX);
  in->p_err = RAM_U8(P_ERR);
  in->p_ctr = RAM_U8(P_CTR);
  in->p_pc = RAM_U8(P_PC);
  in->p_req = RAM_U16(P_REQ);
  in->p_p8 = RAM_U16(P_P8);
  in->p_pa = RAM_U16(P_PA);
  in->lk_state = RAM_U8(LK_STATE);
  in->lk_torque_on = RAM_U8(LK_TORQUE_ON);
  in->variant = RAM_U8(LK_VARIANT);
  in->sas_invalid = RAM_U8(SAS_INVALID);
  in->fault_word = RAM_U16(FAULT_WORD);
  in->abs_ok_w = RAM_U16(ABS_OK_W);
  in->abs_ok_b = RAM_U8(ABS_OK_B);
  in->abs_bad_b = RAM_U8(ABS_BAD_B);
  in->fade_state = RAM_U8(FADE_STATE);
  in->buzz = RAM_U8(BUZZ_FLAG);
  in->speed = RAM_S16(SPEED);
  in->m_rel = RAM_S16(M_REL);
  in->m_abs = RAM_S16(M_ABS);
  in->sas = RAM_S16(SAS);
  in->motor_w = RAM_S16(MOTOR_W);
  in->driver_t = RAM_S16(DRIVER_T);
  in->g = RAM_S16(G_ADDR);
  in->slot_entry = RAM_S16(SLOT);
  in->stock_lim = RAM_S16(STOCK_LIM);
  in->motor_cmd = RAM_S16(MOTOR_CMD);
  in->speed_target = RAM_S16(SPEED_TARGET);
  in->speed_bad = RAM_U8(SPEED_BAD);
  in->tick_t0 = RAM_U16(TICK_T0);
  in->tick_c50 = RAM_U16(TICK_C50);
  in->fade_gain = RAM_S16(FADE_GAIN);
  in->crc_b = RAM_U32(CRC_PTR_B);
  in->seed_magic = RAM_U32(SEED_BASE + SEED_F_MAGIC);                  /* revision 2.5: telemetry only */
  in->seed_count = RAM_U16(SEED_BASE + SEED_F_COUNT);
  in->seed_count_cmp = RAM_U16(SEED_BASE + SEED_F_COUNT + 2);
  in->stock_ovr = RAM_U16(STOCK_OVR_CNT);                              /* revision 2.7 round 4: stock's exit counter */
  in->v_raw = 0;
  in->dlim = 0;
  in->lim = 0;
  in->dt = 0;
  in->stock_binds = 0;
  in->auth_binds = 0;
}

/* Telemetry transmit (spec AngleRef.tx_send): bit 0 = the fast frame (handle 2; 0x6B2 up to 3.1, ADDR_FB_FAST 0x219 from
 * 3.2, by the patched ID table: the names below keep "6B2"), bit 1 = 0x6B3 (handle 1), the fast frame first as the
 * stock sender 0x22108 does. The 8 payload bytes go to the handle's stock buffer, then can_transmit(handle) copies
 * them to the handle's dedicated mailbox. A refused frame (stack offline, group disabled, mailbox still busy) is
 * dropped. Revision 2.5.4 (spec tx_hand_back): 0x6B2/0x6B3 are the lowest-priority ids on the bus, so in a burst the
 * previous 0x6B2 can still sit in its mailbox at the next send; can_transmit then returns 0 and its pending halfword
 * still holds handle 2. Then, unless the refused counter is 0 (a run's restart is never taken back), the counters
 * and the page are handed back so the next pair reuses them, and this tick's 0x6B3 is not sent. Any other refusal
 * (pending halfword not 2, or a 0x6B3) changes nothing and the receiver sees the gap in the counter. */
NOINLINE void tx_send(void) {
  int32_t p = ST->tx_pending;
  if (p & 1) {
    for (int32_t i = 0; i < 8; i++) RAM_U8(TX_BUF_6B2 + i) = ST->tx_fast[i];
    int32_t c = ST->tx_fast[6] & 15;
    if (can_transmit(TX_HANDLE_6B2) == 0 && c != 0 && RAM_U16(TX_PEND_6B2) == TX_HANDLE_6B2) {
      c = (c == 1) ? 15 : c - 1;
      ST->ctr_fast = (uint8_t)c;
      ST->ctr_slow = (uint8_t)c;
      ST->page_ix = (uint8_t)((ST->page_ix - 1) & PAGE_MASK);
      return;
    }
  }
  if (p & 2) {
    for (int32_t i = 0; i < 8; i++) RAM_U8(TX_BUF_6B3 + i) = ST->tx_slow[i];
    can_transmit(TX_HANDLE_6B3);
  }
}

/* ====================================================================================================== fw_tick === */

/* Revision 2.5: one call = fw_tick_body, then the permit pair as the last step of every call (spec fw_tick). The body
 * returns the spec's _fault_seen: a fault latched at entry (after the magic), latched during the call, or cleared by
 * a gap reset on this call. Every other writer of `fault` either sets it (latch_fault) or clears it before any latch
 * of the same call can happen (the torque-frame and STANDBY branches of the intake, which return), so sampling it
 * after the magic, before each gap_reset() and at the end gives exactly the spec's flag. */
NOINLINE void fw_tick(struct tick_in *in) {
  write_permit(fw_tick_body(in));
}

NOINLINE void write_permit(int32_t fault_seen) {
  int32_t r = ST->reason;
  int32_t p = (ST->magic == STATE_MAGIC && ST->cal_state == 1 && !fault_seen && ST->fault == 0 &&
               ST->ref_latched == 1 && r != R_CAL_INVALID && r != R_STATE_FAULT) ? SEED_PERMIT_YES : 0;
  ST->permit = (uint16_t)p;
  ST->permit_cmp = (uint16_t)~(uint16_t)p;
}

NOINLINE int32_t fw_tick_body(struct tick_in *in) {
  stage_magic();
  int32_t seen = ST->fault != 0;
  /* revision 2.5.1 (spec entry_live): the entry state may steer this call if mode_class, armed or steering is set; in
   * every reachable state that is mode_class == 1. Gates the before-use steering words and the state check. */
  int32_t live = ST->mode_class != 0 || ST->armed != 0 || ST->steering != 0;
  stage_scrub(sat(in->speed, 0, SPEED_MAX_RAW), live);
  /* revision 2.4: a call gap the cave did not predict is handled as a predicted one, before the frame is looked at */
  int32_t mode_prev = ST->mode_class;
  /* revision 2.1: ARMED as of the end of the previous called tick, for the closing frame (read before a gap disarms) */
  int32_t armed_prev = armed_bit();
  int32_t gap = 0;
  if (stage_ticks(in)) {
    /* reported (reason 12, frames forced) only if the cave was in angle mode, armed or steering; reset on every gap */
    gap = mode_prev == 1 || ST->armed != 0 || ST->steering != 0;
    seen |= ST->fault != 0;
    gap_reset();
    ST->mode_class = (uint8_t)mode_prev;
  }
  /* revision 2.4 D, 2.5.1: the state words checked before anything reads them, on every call whose entry state may
   * steer (live). A mode_class outside {0, 1}, or mode_class 0 with armed or steering set, fails state_ok(): that call
   * is a STATE_FAULT (spec 2.5.1 F1 and D1). */
  if (live && ST->cal_state == 1 && !state_ok()) {
    ST->d_pre = 0;
    ST->id_flags = 0;
    state_fault(in->motor_w);
    stage_telemetry(in, 1);
    return seen | (ST->fault != 0);
  }
  int32_t fault_prev = ST->fault;
  int32_t slot_entry = in->slot_entry;
  ST->tx_pending = 0;
  int32_t v_raw = sat(in->speed, 0, SPEED_MAX_RAW);
  in->v_raw = v_raw;
  stage_intake(in);
  int32_t theta_a = 0;
  int32_t theta_ok = stage_feedback(in, &theta_a);
  int32_t gap_next = !path_next_tick(in);
  ST->d_pre = 0;
  ST->id_flags = 0;
  if (ST->mode_class == 0) {
    /* Stock mode: nothing outside the state block. lkas_output consumes stock's own slot value at once. */
    reset_loop(theta_ok, theta_a, in->motor_w);
    ST->steering = 0;
    ST->reason = R_NO_REQUEST;
    SET_SLOT_CONSUMED(slot_entry);
    SET_MON(slot_entry);                   /* revision 2.6.4: the monitor follows stock's own slot */
    /* revision 2.1: leaving angle mode while ARMED was 1: one closing frame showing ARMED = 0 */
    if (armed_prev) stage_telemetry(in, 1);
    tx_restart();
    seen |= ST->fault != 0;
    if (gap_next) gap_reset();
    return seen;
  }
  int32_t inhibit = gap_next || stock_inhibit(in);
  int32_t reason = stage_gate(in, inhibit);
  if (reason == R_STATE_FAULT) {           /* revision 2.5.1 D3: as the state check */
    state_fault(in->motor_w);
    stage_telemetry(in, 1);
    return seen | (ST->fault != 0);
  }
  if (inhibit) disarm();
  if (gap && reason != R_CAL_INVALID) reason = R_CALL_GAP;
  if (gap) disarm();                       /* revision 2.5 gap_disarm: the CALL_GAP call always shows ARMED 0 */
  if (reason != R_STEERING) {
    gate_to_zero(theta_ok, theta_a, reason, in->motor_w);
  } else {
    steer(in, theta_a);
  }
  /* revision 2.1 closing frame: predicted gap, ARMED falling, or a fault latching on this tick; revision 2.4: or a
   * detected gap (CALL_GAP, counter 0, ARMED 0) */
  int32_t closing = gap_next || (armed_prev && !armed_bit()) || (fault_prev == 0 && ST->fault != 0) || gap;
  stage_telemetry(in, closing);
  seen |= ST->fault != 0;
  if (gap_next) gap_reset();
  return seen;
}

/* ==================================================================================================== call gaps === */

/* The 0x48AEC predicate for the next tick: D[1] == 1 or fade state != 0 or buzz flag != 0. */
NOINLINE int32_t path_next_tick(const struct tick_in *in) {
  return in->lk_torque_on == 1 || in->fade_state != 0 || in->buzz != 0;
}

NOINLINE int32_t stock_inhibit(const struct tick_in *in) {
  int32_t variant = in->variant;
  return in->lk_state != 6 || !(1 <= variant && variant <= 4) || (in->fault_word & FAULT_MASK) != 0;
}

NOINLINE void disarm(void) {
  ST->armed = 0;
  ST->req_mode = 0;
  ST->rej = 0;
}

NOINLINE void gap_reset(void) {
  disarm();
  ST->mode_class = 0;
  ST->fault = 0;
  ST->last_ctr = 0xFF;
  ST->stale_cnt = 0;
  ST->since_acc = 0;
  ST->jump_credit = 0;
  ST->steering = 0;
  SET_SLOT_CONSUMED(0);
  tx_restart();
}

NOINLINE void tx_restart(void) {
  ST->tx_c3 = 0;
  ST->tx_restart = CTR_RESTART_FRAMES;   /* revision 2.2: two frame pairs with counter 0, both 0x6B3 page IDENT */
  ST->page_ix = N_PAGES - 1;
}

/* ================================================================================================ stage 0: magic === */

/* Round 5 (review finding 2): the kept trip count; a broken pair counts as TC_TRIPS_MAX (no arming). */
/* TC_BAND_A_V52_INIT is in V6's gen_consts.h only: without it this is V5.2's build. */
#if defined(TK_COUNT_V52) || !defined(TC_BAND_A_V52_INIT)
/* V5.2's form: V5.2's own build, and V6's reference build of V5.2's region 1 (build.sh, -DTK_COUNT_V52). GCC 15.2's SH-2A
 * SMIN/SMAX split (sh.md:8841, no operand-overlap check) drops the t <= TC_TRIPS_MAX test from this source: the binary
 * returns t for every consistent pair. */
NOINLINE int32_t tk_count(void) {
  int32_t t = ST->tk;
  return ((t ^ ST->tk_cmp) == 0xFF && t <= TC_TRIPS_MAX) ? t : TC_TRIPS_MAX;
}
#else
/* V6: the same function at the same size and address, with no min/max
 * left to miscompile. One 16-bit read of the pair (tk at 0x1FC, tk_cmp at 0x1FD, big-endian: tk << 8 | tk_cmp; the
 * offsets are pinned by gen_consts.h's _Static_asserts) and the legal set listed: (0, 0xFF) is 0, (1, 0xFE) is 1,
 * every other pair TC_TRIPS_MAX, as the spec's tk_count reads them. The volatile keeps it one access. */
_Static_assert(TC_TRIPS_MAX == 2, "tk_count lists the legal pairs below TC_TRIPS_MAX");
NOINLINE int32_t tk_count(void) {
  switch (*(volatile uint16_t *)&ST->tk) {
    case 0x00FF: return 0;
    case 0x01FE: return 1;
    default: return TC_TRIPS_MAX;
  }
}
#endif

NOINLINE void stage_magic(void) {
  if (ST->magic == STATE_MAGIC) return;
  volatile uint32_t *w = (volatile uint32_t *)STATE_BASE;
  /* round 5: the last word (the kept trip pair tk / tk_cmp) is not zeroed; only the boot RAM march clears it */
  for (int32_t i = 0; i < TK_KEEP_OFF / 4; i++) w[i] = 0;
  if (ST->tk == 0 && ST->tk_cmp == 0) ST->tk_cmp = 0xFF;   /* the power-up pattern: no trips yet */
  ST->magic = STATE_MAGIC;
  ST->last_ctr = 0xFF;
  ST->gl = Q16;
  SET_SLOT_CONSUMED(0);                  /* revision 2.4: slot_cmp = 0xFFFF */
  ST->mon_cmp = 0xFFFFu;                 /* revision 2.6.4: mon_slot 0 (zeroed above) and its complement */
  ST->cal_state = cal_ok() ? 1 : 2;
  ST->reason = R_NO_REQUEST;
  tx_restart();
}

/* Cal.ok(): magic, version, length, the u16 sum of the whole block 0 mod 2^16, and Cal.ranges_ok (revision 2.5: every
 * word of fw_range_table() and the seed_n complement pair). */
NOINLINE int32_t cal_ok(void) {
  if (CAL_S32(CAL_magic) != (int32_t)CAL_MAGIC || CAL_S32(CAL_version) != CAL_VERSION ||
      CAL_S32(CAL_length) != CAL_LENGTH)
    return 0;
  return (halfword_sum(0, CAL_HALFWORDS) & 0xFFFFu) == 0 && ranges_ok() && cross_ok();
}

/* Revision 2.5.2 (spec Cal.cross_ok, consts.cross_field_fail): the cross-field rules, once per magic init, after
 * ranges_ok (every word inside its single range, so the products below are bounded: int64 where they can pass 2^31).
 * Same order as consts.CROSS_RULES; the result is all-or-nothing. */
NOINLINE int32_t cross_ok(void) {
  int32_t ax[N_SPD];
  for (int32_t i = 0; i < N_SPD; i++) ax[i] = CAL_S32I(CAL_spd_axis, i);
  /* spd_axis_order */
  if (ax[0] != 0) return 0;
  for (int32_t i = 0; i < N_SPD - 1; i++)
    if (ax[i + 1] <= ax[i]) return 0;
  /* spd_recip: q = floor(Q16 / dx) */
  for (int32_t i = 0; i < N_SPD - 1; i++) {
    int32_t dx = ax[i + 1] - ax[i], q = CAL_S32I(CAL_spd_recip_q16, i);
    if (!(q * dx <= Q16 && Q16 < (q + 1) * dx)) return 0;
  }
  /* ff_knee_recip: q = floor(2^24 / knee), knee in 1..Q16 (ff_knee_q8 has no single range: checked here) */
  {
    int32_t k = CAL_S32(CAL_ff_knee_q8);
    int64_t q = CAL_S32(CAL_ff_knee_recip_q24);
    if (!(1 <= k && k <= Q16) || !(q * k <= (1 << 24) && (1 << 24) < (q + 1) * k)) return 0;
  }
  /* g_pair */
  if (!(CAL_S32(CAL_g_min) <= CAL_S32(CAL_g_max) && CAL_S32(CAL_g_min) * 32 >= CAL_S32(CAL_d_max))) return 0;
  /* release_bound (revision 2.7: the ramp alone): ceil(x / rl_release_d) <= RELEASE_BOUND_TICKS */
  {
    int32_t x = imin(CAL_S32(CAL_d_max), STOCK_TABLE_MAX);
    int32_t rel = CAL_S32(CAL_rl_release_d);
    int32_t ticks = rel > 0 ? (int32_t)udiv24((uint32_t)(x + rel - 1), (uint32_t)rel) : 0;
    if (ticks > RELEASE_BOUND_TICKS) return 0;
    /* hand_over (revision 2.7 round 4, spec hand_over_ticks): the stock-counter latch count (law_stock_n 1..350,
     * range row) plus the release ramp from the FULL output (`ticks` above, no credit for H or for the cave's own
     * counter) is inside HAND_OVER_TICKS: stock's own 375-tick exit cannot fire.
     * x <= 6528 (d_max <= STOCK_TABLE_MAX, scale <= Q16), x + rel - 1 < 2^24, the sum <= 350 + 6528. */
    if (CAL_S32(CAL_law_stock_n) + ticks > HAND_OVER_TICKS) return 0;
  }
  /* ffcap_le_auth (revision 2.6.2: plus kv_sat at the knots where kv_q16 > 0; ranges_ok bounds every term) */
  {
    int32_t kv_sat = CAL_S32(CAL_kv_sat);
    for (int32_t i = 0; i < N_SPD; i++) {
      int32_t kvt = CAL_S32I(CAL_kv_q16, i) > 0 ? kv_sat : 0;
      if (CAL_S32I(CAL_ffcap_d, i) + kvt > CAL_S32I(CAL_auth_d, i)) return 0;
    }
  }
  /* cap_le_lock, taper_le_cap */
  int32_t cap = CAL_S32(CAL_cap_a);
  if (CAL_S32(CAL_taper_zero_a) > cap) return 0;
  /* clamp_le_cap: every clamp_row word x A_PER_TGT <= cap (the max of the row, word by word) */
  for (int32_t i = 0; i < ROW_LEN; i++)
    if ((int32_t)CAL_U16I(CAL_clamp_row, i) * A_PER_TGT > cap) return 0;
  /* cap_slope (revision 2.7): |dy| x slew x 1024 <= rl_q10 x dx x 32768 on every segment of auth_d */
  {
    int64_t rl = CAL_S32(CAL_rl_q10);
    for (int32_t i = 0; i < N_SPD - 1; i++) {
      int32_t dy = CAL_S32I(CAL_auth_d, i + 1) - CAL_S32I(CAL_auth_d, i);
      int64_t slew = dy > 0 ? SPEED_SLEW_DN_Q15 : SPEED_SLEW_UP_Q15;
      if ((int64_t)iabs(dy, 0x7FFFFFFF) * slew * 1024 > rl * (ax[i + 1] - ax[i]) * 32768) return 0;
    }
  }
  /* 2.8 round 4: auth_at_limit: auth_d >= min(d_max, STOCK_TABLE_MAX) at every knot; spd_axis_fixed: the code tables' axis */
  {
    static const int32_t AX[N_SPD] = SPD_AXIS_CODE_INIT;
    int32_t lim = imin(CAL_S32(CAL_d_max), STOCK_TABLE_MAX);
    for (int32_t i = 0; i < N_SPD; i++)
      if (CAL_S32I(CAL_auth_d, i) < lim || ax[i] != AX[i]) return 0;
  }
  return 1;
}

/* Cal.ranges_ok: d_max in 1..STOCK_OUT_CLAMP, every row, then seed_n ^ seed_n_cmp == 0xFFFF. */
NOINLINE int32_t ranges_ok(void) {
  for (int32_t k = 0; k < N_CAL_ROWS; k++)
    if (!row_ok(k)) return 0;
  return (CAL_U16(CAL_seed_n) ^ CAL_U16(CAL_seed_n_cmp)) == 0xFFFFu;
}

/* Revision 2.8: word_ok (the single-word form) is deleted: no entry reaches it (CAVESPACE A1, 128 bytes); emu/unit.py
 * checks every word's edges through row_ok. */

/* Revision 2.5.2 (cost, from the J_disasm2 study): words i0 .. i0+cnt-1 of row k (cnt >= 1, inside the row), all in
 * range. The row is decoded once and d_max checked once per row; the same result as the spec's Cal.word_ok on each word (flash is
 * constant within a call; a bad d_max fails the row as it fails every word of it). cnt >= 1 because every row has
 * n >= 1 and the rotation passes min(n - i, left) with i < n, left > 0 (gen_consts.py asserts n >= 1 and that the
 * rows tile the rotation's index space in order). */
static inline __attribute__((always_inline)) int32_t row_words_ok_i(const struct cal_row *r, int32_t i0, int32_t cnt) {
  uint32_t lo = (uint32_t)r->lo, span = r->span, off = ROW_OFF(r), kind = ROW_KINDOF(r);
  if (kind == ROW_S32) {
    const volatile uint32_t *p = (const volatile uint32_t *)(CAL_ADDR + off) + i0;
    do { if (*p++ - lo > span) return 0; } while (--cnt);
    return 1;
  }
  if (kind == ROW_U16) {
    const volatile uint16_t *p = (const volatile uint16_t *)(CAL_ADDR + off) + i0;
    do { if ((uint32_t)*p++ - lo > span) return 0; } while (--cnt);
    return 1;
  }
  int32_t d_max = CAL_S32(CAL_d_max);
  if (!(1 <= d_max && d_max <= STOCK_OUT_CLAMP)) return 0;
  span = ((uint32_t)d_max << (kind == ROW_DMAX16 ? 16 : 0)) - lo;
  const volatile uint32_t *p = (const volatile uint32_t *)(CAL_ADDR + off) + i0;
  do { if (*p++ - lo > span) return 0; } while (--cnt);
  return 1;
}

static int32_t row_words_ok(int32_t k, int32_t i0, int32_t cnt) {
  const struct cal_row *r = &cal_rows[k];
  uint32_t lo = (uint32_t)r->lo, span = r->span, off = ROW_OFF(r), kind = ROW_KINDOF(r);
  if (kind == ROW_U16) {
    const volatile uint16_t *p = (const volatile uint16_t *)(CAL_ADDR + off) + i0;
    do { if ((uint32_t)*p++ - lo > span) return 0; } while (--cnt);
    return 1;
  }
  if (kind != ROW_S32) {
    int32_t d_max = CAL_S32(CAL_d_max);
    if (!(1 <= d_max && d_max <= STOCK_OUT_CLAMP)) return 0;
    span = ((uint32_t)d_max << (kind == ROW_DMAX16 ? 16 : 0)) - lo;
  }
  const volatile uint32_t *p = (const volatile uint32_t *)(CAL_ADDR + off) + i0;
  do { if (*p++ - lo > span) return 0; } while (--cnt);
  return 1;
}

NOINLINE int32_t row_ok(int32_t k) {
  return row_words_ok(k, 0, cal_rows[k].n);
}

/* Cal.halfword_sum: the exact sum of halfwords ix .. ix+n-1 of the block (n >= 0, ix + n <= CAL_HALFWORDS). Two
 * halfwords per 32-bit load from a 4-aligned address: with S = sum of the words and H = sum of their high halves
 * (mod 2^32), the low halves sum to S - (H << 16) mod 2^32, exact since it is below 2^32 (n < 2^17). An odd ix (only
 * reachable with a flipped scrub_ix) takes one halfword first. */
NOINLINE uint32_t halfword_sum(int32_t ix, int32_t n) {
  const volatile uint16_t *h = (const volatile uint16_t *)(CAL_ADDR + 2u * (uint32_t)ix);
  uint32_t s = 0;
  if ((ix & 1) && n > 0) {
    s = *h++;
    n--;
  }
  const volatile uint32_t *w = (const volatile uint32_t *)h;
  uint32_t sw = 0, sh = 0;
  for (; n >= 8; n -= 8, w += 4) {
    uint32_t a = w[0], b = w[1], c = w[2], d = w[3];
    sw += a + b + c + d;
    sh += (a >> 16) + (b >> 16) + (c >> 16) + (d >> 16);
  }
  for (; n >= 2; n -= 2, w++) {
    uint32_t a = *w;
    sw += a;
    sh += a >> 16;
  }
  s += sh + (sw - (sh << 16));
  if (n > 0) s += *(const volatile uint16_t *)w;
  return s;
}

/* Revision 2.5 (spec stage_scrub): only while cal_state is 1. (1) Before use: IO_WORDS; after an angle-mode call also
 * STEER_WORDS and, for the KNOT_TABLES, the knots of this call's speed segment (after that segment's spd_recip_q16).
 * (2) Rotation: RANGE_WORDS_PER_CALL words of the range table from range_ix (out of its space = invalid). (3) The
 * rolling u16 sum, SCRUB_HALFWORDS per call. Any failure sets cal_state 2 and returns. */
NOINLINE void stage_scrub(int32_t v_raw, int32_t live) {
  if (ST->cal_state != 1) return;
  {
    /* io_rows and steer_rows are adjacent in rodata only by accident; walk them as two lists, one inlined loop */
    const uint8_t *lst = io_rows;
    int32_t cnt = N_IO_ROWS;
    for (int32_t pass = 0; pass < 2; pass++) {
      for (int32_t k = 0; k < cnt; k++) {
        const struct cal_row *r = &cal_rows[lst[k]];
        if (!row_words_ok_i(r, 0, r->n)) goto bad;
      }
      if (!live) break;
      lst = steer_rows;
      cnt = N_STEER_ROWS;
    }
  }
  if (live) {
    int32_t seg = segment(v_raw);
    int32_t last = seg >= N_SPD - 1;
    if (!last && !row_words_ok(ROW_SPD_RECIP, seg, 1)) goto bad;
    for (int32_t k = 0; k < N_KNOT_ROWS; k++)
      if (!row_words_ok(knot_rows[k], seg, last ? 1 : 2)) goto bad;
  }
  {
    int32_t ix = ST->range_ix;
    if (ix >= N_CAL_WORDS) goto bad;
    int32_t k = cal_word_row[ix], i = ix - cal_rows[k].first, left = RANGE_WORDS_PER_CALL;
    while (left > 0) {
      int32_t n = cal_rows[k].n - i;
      if (n > left) n = left;
      if (!row_words_ok(k, i, n)) goto bad;
      left -= n;
      i = 0;
      if (++k == N_CAL_ROWS) k = 0;
    }
    ix += RANGE_WORDS_PER_CALL;
    if (ix >= N_CAL_WORDS) ix -= N_CAL_WORDS;
    ST->range_ix = (uint16_t)ix;
  }
  scrub_sum();
  return;
bad:
  ST->cal_state = 2;
}

/* AngleRef.segment: the first i with v_raw < spd_axis[i+1], else N_SPD - 1 (spd_axis already range-checked). */
NOINLINE int32_t segment(int32_t v_raw) {
  for (int32_t i = 0; i < N_SPD - 1; i++)
    if (v_raw < CAL_S32I(CAL_spd_axis, i + 1)) return i;
  return N_SPD - 1;
}

/* AngleRef._scrub_sum: SCRUB_HALFWORDS halfwords per call; at the end of the block the sum must be 0 mod 2^16. */
NOINLINE void scrub_sum(void) {
  int32_t ix = ST->scrub_ix;
  if (ix >= CAL_HALFWORDS) {
    ST->cal_state = 2;
    return;
  }
  int32_t n = imin(SCRUB_HALFWORDS, CAL_HALFWORDS - ix);
  uint32_t acc = ST->scrub_sum + halfword_sum(ix, n);
  ix += n;
  if (ix >= CAL_HALFWORDS) {
    if (acc & 0xFFFFu) ST->cal_state = 2;
    ix = 0;
    acc = 0;
  }
  ST->scrub_ix = (uint16_t)ix;
  ST->scrub_sum = acc;
}

/* ================================================================================= revision 2.4: tick words, state === */

/* The call-gap detector (spec stage_ticks): 1 if this call does not follow the previous one by exactly one main tick of
 * at most CALL_DT_MAX counts, or stock reset the fade under a steering cave. Stores this call's words and in->dt. */
NOINLINE int32_t stage_ticks(struct tick_in *in) {
  uint32_t t0 = in->tick_t0, c = in->tick_c50, crc = in->crc_b;
  int32_t ok_prev = ST->tick_ok;
  uint32_t p_t0 = ST->tick_t0, p_c = ST->tick_c50, p_crc = ST->crc_b;
  ST->tick_t0 = (uint16_t)t0;
  ST->tick_c50 = (uint8_t)(c > 255 ? 255 : c);
  ST->crc_b = crc;
  ST->tick_ok = 1;
  in->dt = TICK_CNT;
  if (!ok_prev) return 0;
  uint32_t dt = (t0 - p_t0) & 0xFFFFu;
  in->dt = (int32_t)dt;
  uint32_t want_c = (p_c == 0) ? TICK_C50_PERIOD - 1 : p_c - 1;
  int32_t w_c50 = c != want_c;
  int32_t w_dt = dt < TICK_CNT || dt > CALL_DT_MAX;
  int32_t w_crc = !((crc >= CRC_B_STEP && crc - CRC_B_STEP == p_crc) || (crc == CRC_B_LO && p_crc >= CRC_B_HI - CRC_B_STEP));
  int32_t w_fade = ST->steering == 1 && in->fade_gain < FADE_FULL_GAIN && in->fade_state != 3 && !stock_inhibit(in);
  return w_c50 || w_dt || w_crc || w_fade;
}

/* Revision 2.4 D (spec state_ok): the invariants of the words the output is built from. */
NOINLINE int32_t state_ok(void) {
  int32_t imax_v = CAL_S32I(CAL_i_max_q16, 0);
  for (int32_t k = 1; k < N_SPD; k++) imax_v = imax(imax_v, CAL_S32I(CAL_i_max_q16, k));
  int32_t f = ST->fault;
  int32_t i = ST->i_q16, r = ST->r_q8, v = ST->v_q8, t = ST->tgt_acc, m = ST->ref_m16, ga = ST->g_auth, gl = ST->gl;
  return (uint16_t)(ST->slot_consumed ^ ST->slot_cmp) == 0xFFFFu &&
         ST->mode_class <= 1 && ST->armed <= 1 && ST->steering <= 1 && ST->law_latched <= 1 && ST->ref_latched <= 1 &&
         (ST->mode_class != 0 || (ST->armed == 0 && ST->steering == 0)) &&   /* revision 2.5.1 */
         f < 16 && ((STATE_FAULT_MASK >> f) & 1) &&
         0 <= ga && ga <= Q16 && 0 <= gl && gl <= Q16 &&
         -imax_v <= i && i <= imax_v &&
         -R_Q8_BOUND <= r && r <= R_Q8_BOUND &&
         -RATE_CAP_Q8 <= v && v <= RATE_CAP_Q8 &&
         -TGT_ACC_BOUND <= t && t <= TGT_ACC_BOUND &&
         -REF_M16_BOUND <= m && m <= REF_M16_BOUND &&
         0 <= ST->gh && ST->gh <= Q16 &&   /* revision 2.7 */
         ST->tc_ctr <= TC_CTR_BOUND && ST->tcf <= 3 && ST->tc_trips <= TC_TRIPS_MAX && ST->dr_ctr <= DR_N &&
         iabs(ST->stall_s, 0x7FFFFFFF) <= CAL_S32(CAL_d_max) && ST->s_fall <= 1;   /* revision 3.0 */                                                /* revision 2.8 */
}

/* A state word outside its invariant: slot 0 at once, disarmed, reason 13, magic cleared (block re-initialised on the
 * next call). Spec state_fault(None): theta None. */
NOINLINE void state_fault(int32_t m) {
  reset_loop(0, 0, m);
  ST->steering = 0;
  disarm();
  ST->reason = R_STATE_FAULT;
  write_slot(0, 0);                      /* revision 2.6.4: 0 passes the monitor before G is read */
  ST->magic = 0;
}

/* Revision 2.4 A2: staleness in TCNT_1 counts since the last good frame (saturating u32), against stale_ticks x 5000. */
NOINLINE int32_t stale_due(const struct tick_in *in) {
  uint32_t s = ST->stale_cnt;
  uint32_t n = s + (uint32_t)in->dt;
  if (n < s) n = 0xFFFFFFFFu;
  ST->stale_cnt = n;
  return (int64_t)n >= (int64_t)CAL_S32(CAL_stale_ticks) * (int64_t)TICK_CNT;
}

/* ========================================================================================== stage 1: frame intake === */

NOINLINE int32_t frame_is_good(const struct tick_in *in) {
  return (in->p_rx & P_RX_NEW) != 0 && (in->p_err & (P_ERR_CHECKSUM | P_ERR_CTR_REPEAT)) == 0 &&
         in->p_ctr != ST->last_ctr;
}

NOINLINE int32_t target_a(int32_t p8, int32_t pa) {
  int32_t t = ((p8 & 3) << 12) | pa;
  if (t & 0x2000) t -= 0x4000;
  return t * A_PER_TGT;
}

NOINLINE void latch_fault(int32_t reason) {
  if (ST->fault == 0) ST->fault = (uint8_t)reason;
  ST->armed = 0;
}

NOINLINE void stage_intake(const struct tick_in *in) {
  ST->since_acc = (uint8_t)imin(ST->since_acc + 1, 255);
  /* revision 2.2 (F4): the jump budget gains jump_row[v] every called tick, capped at stale_ticks x jump_row[v].
   * Revision 2.5: with cal_state != 1 no calibration word enters arithmetic: budget 0, no staleness (stale_cnt still
   * counts, saturating), and a DRIVE frame is neither accepted nor counted as a rejection. */
  int32_t cal_live = ST->cal_state == 1;
  int32_t stale = 0;
  if (cal_live) {
    int32_t jr = CAL_U16I(CAL_jump_row, in->v_raw);
    ST->jump_credit = imin(ST->jump_credit + jr, jr * CAL_S32(CAL_stale_ticks));
    stale = stale_due(in);
  } else {
    ST->jump_credit = 0;
    uint32_t sc = ST->stale_cnt, sn = sc + (uint32_t)in->dt;
    ST->stale_cnt = sn < sc ? 0xFFFFFFFFu : sn;
  }
  if (!frame_is_good(in)) {
    if (ST->mode_class == 1 && stale) latch_fault(R_STALE);
    return;
  }
  int32_t ctr = in->p_ctr;
  ST->last_ctr = (uint8_t)ctr;
  ST->stale_cnt = 0;
  int32_t req = in->p_req;
  int32_t p8 = in->p_p8;
  int32_t pa = in->p_pa;
  if (req != REQ_ZERO || (p8 >> 8) != MARKER) {
    /* Torque frame, or no marker: stock. Everything resets; DRIVE needs a STANDBY again. */
    ST->mode_class = 0;
    ST->armed = 0;
    ST->fault = 0;
    ST->req_mode = 0;
    ST->rej = 0;
    return;
  }
  ST->mode_class = 1;
  int32_t mode = (p8 >> 6) & 3;
  int32_t reserved = (p8 >> 2) & 0xF;
  int32_t pc = in->p_pc;
  if ((mode != MODE_STANDBY && mode != MODE_DRIVE) || reserved != 0 || pc != 0) {
    latch_fault(R_PROTOCOL);
    ST->req_mode = 0;
    return;
  }
  int32_t tgt = target_a(p8, pa);
  ST->req_mode = (uint8_t)mode;
  if (mode == MODE_STANDBY) {
    /* revision 2.8 round 4 (review finding 1): from the second TRACK_FAULT of the power cycle the fault stays and the
     * cave never arms again until the boot RAM march. Round 5: either copy at the limit, or the kept pair broken (tc_trips is
     * cleared by any magic init, the kept pair only by the boot RAM march) */
    int32_t held = ST->tc_trips >= TC_TRIPS_MAX || tk_count() >= TC_TRIPS_MAX;
    ST->fault = (uint8_t)(held ? R_TRACK_FAULT : 0);
    ST->armed = (uint8_t)!held;
    accept(tgt);
    return;
  }
  if (ST->fault || !ST->armed) return;
  if (!cal_live) return;
  if (ST->law_latched) {
    accept(tgt);               /* Honda B.9: while latched the accepted target follows the frames */
    return;
  }
  int32_t allow = jump_allow(in->v_raw);
  int32_t step = iabs(tgt - ST->tgt_acc, 0x7FFFFFFF);
  if (step <= allow) {
    accept(tgt);
    ST->jump_credit = allow - step;   /* an accepted DRIVE step spends |step| of the budget */
  } else {
    ST->rej = (uint8_t)(ST->rej + 1);
    if (ST->rej >= CAL_S32(CAL_rej_max)) latch_fault(R_JUMP);
  }
}

/* revision 2.2: the budget, never less than 2.1's allowance jump_row[v] x min(since, stale_ticks) */
NOINLINE int32_t jump_allow(int32_t v_raw) {
  int32_t since = imin(ST->since_acc, CAL_S32(CAL_stale_ticks));
  return imax(ST->jump_credit, (int32_t)CAL_U16I(CAL_jump_row, v_raw) * since);
}

/* STANDBY and law-latched accepts empty the budget; a DRIVE accept then restores what is left after its step. */
NOINLINE void accept(int32_t tgt) {
  ST->tgt_acc = tgt;
  ST->rej = 0;
  ST->since_acc = 0;
  ST->jump_credit = 0;
}

/* ============================================================================================ stage 2: feedback === */

/* Revision 3.2 P1 (ERRATA N6): the speed-gated THETA trim. On a quiet tick (>= 55 km/h, SAS valid, wheel still, no hand,
 * small output) the trim moves toward SAS - theta (clamped to +-1 deg) with tau 10 s, at most 0.05 deg/s, within +-1 deg.
 * Applied with k(v) = sat((v - 40 km/h) / 15 km/h, 0, 1): exactly 0 at and below 40 km/h. Returns the applied part, A.
 * |x| <= K is tested as (uint32)(x + K) <= 2K (x is s16 here, no wrap). */
static inline __attribute__((always_inline)) int32_t stage_trim(const struct tick_in *in, int32_t theta16, int32_t sas_ok) {
  int32_t v = in->v_raw;
  int32_t trim = ssat(ST->trim_q16, TRIM_MAX);
  int32_t quiet = v >= TRIM_V_LEARN && sas_ok && (uint32_t)(in->motor_w + TRIM_W) <= 2 * TRIM_W &&
                  (uint32_t)(in->driver_t + TRIM_T) <= 2 * TRIM_T &&
                  (uint32_t)(ST->slot_consumed + TRIM_SLOT) <= 2 * TRIM_SLOT;
  if (quiet) trim = ssat(trim + ssat(rtz((ssat(in->sas - theta16, TRIM_MAX >> 16) * Q16 - trim) * TRIM_K_TAU, 16), TRIM_SLEW), TRIM_MAX);
  ST->trim_q16 = trim;
  ST->trim_learn = (uint8_t)quiet;
  int32_t app = rtz(sat((v - TRIM_V0) * TRIM_K_RECIP, 0, TRIM_Q15) * rtz(trim, 8), 15);
  ST->trim_app = (int16_t)app;
  return rtz(app * A_PER_M16, 8);
}

/* Returns theta_ok (0 = spec None); *theta_a = theta in A, op sign, when theta_ok. */
NOINLINE int32_t stage_feedback(const struct tick_in *in, int32_t *theta_a) {
  int32_t m_rel = in->m_rel;
  int32_t m_abs = in->m_abs;
  int32_t sas = in->sas;
  int32_t sas_ok = in->sas_invalid != 1;
  int32_t abs_ok = in->abs_ok_b != 0 && in->abs_ok_w != 0 && in->abs_bad_b != 1;
  int32_t cal_live = ST->cal_state == 1;
  if (!ST->ref_latched && !cal_live) {
    ST->latch_ctr = 0;            /* revision 2.5: no latch attempt without a valid calibration */
    return theta_none();
  }
  if (!ST->ref_latched) {
    /* revision 2 (11b): latch ticks count only while the wheel is still, |0x406A| <= latch_w_max */
    int32_t still = iabs(in->motor_w, 0x7FFFFFFF) <= CAL_S32(CAL_latch_w_max);
    int32_t agree = abs_ok && sas_ok && still && iabs(-m_abs - sas, 0x7FFFFFFF) <= CAL_S32(CAL_latch_tol16);
    int32_t n = agree ? imin(ST->latch_ctr + 1, 255) : 0;
    ST->latch_ctr = (uint8_t)n;
    /* revision 3.0 (F1): SAS - (-m_abs) summed over the first LATCH_AVG_N agreeing ticks; on the latch theta is set
     * to -m_abs plus its rounded mean (no mean with latch_ticks < LATCH_AVG_N) */
    int32_t ls = ST->latch_sum;
    if (agree && n <= LATCH_AVG_N) {
      ls = (n > 1 ? ls : 0) + sas + m_abs;
      ST->latch_sum = (int16_t)ls;
    }
    if (n >= CAL_S32(CAL_latch_ticks)) {
      int32_t mean = 0;
      if (n >= LATCH_AVG_N) mean = rtz(ls + (ls >= 0 ? (LATCH_AVG_N >> 1) : -(LATCH_AVG_N >> 1)), LATCH_AVG_SHIFT);
      ST->ref_m16 = m_rel - m_abs + mean;
      ST->ref_latched = 1;
      ST->mm_ctr = 0;
      ST->dr_ctr = 0;
    } else {
      return theta_none();
    }
  }
  int32_t ref = ST->ref_m16;
  if (ref < -REF_M16_BOUND || ref > REF_M16_BOUND) {
    /* revision 2.5.1 D2: a reference outside what a latch can store is dropped before it enters arithmetic, on every
     * call (stock mode included); as the mismatch unlatch, without a fault */
    ST->ref_latched = 0;
    ST->latch_ctr = 0;
    return theta_none();
  }
  int32_t theta16 = -(m_rel - ref);
  ST->theta16 = (int16_t)ssat(theta16, S16_SYM);
  int32_t n;
  if (!cal_live) {
    n = ST->mm_ctr;             /* revision 2.5: the monitor holds its count without a valid calibration */
  } else if (!sas_ok) {
    n = ST->mm_ctr;             /* revision 2 (11c): an invalid SAS holds the count, never resets it */
  } else if (iabs(theta16 - sas, 0x7FFFFFFF) > mm_tol(in)) {
    n = imin(ST->mm_ctr + 1, 255);
  } else {
    n = 0;
  }
  ST->mm_ctr = (uint8_t)n;
  /* revision 2.8 round 4 (review finding 6): the quiet drift count. Wheel still, no hand, SAS valid, calibration live:
   * +1 with |theta - SAS| over latch_tol16 + DR_ADD16, -1 inside; at DR_N the reference drops as below */
  int32_t dc = ST->dr_ctr;
  if (cal_live && sas_ok && iabs(in->motor_w, 0x7FFFFFFF) <= CAL_S32(CAL_latch_w_max) &&
      iabs(in->driver_t, 0x7FFFFFFF) <= CAL_S32(CAL_hands_t_on)) {
    dc = iabs(theta16 - sas, 0x7FFFFFFF) > CAL_S32(CAL_latch_tol16) + DR_ADD16 ? dc + 1 : imax(dc - 1, 0);
    ST->dr_ctr = (uint8_t)dc;
  }
  if (cal_live && (n >= CAL_S32(CAL_mm_ticks) || dc >= DR_N)) {
    ST->ref_latched = 0;
    ST->latch_ctr = 0;
    if (ST->mode_class == 1) latch_fault(R_ANGLE_MISMATCH);
    return theta_none();
  }
  /* revision 3.2 P1: the law's theta is theta_law = theta + k(v) x trim; everything above (latch, mismatch, drift) and the
   * engage gate (ST->theta16) keep raw theta */
  *theta_a = theta16 * A_PER_M16 + stage_trim(in, theta16, sas_ok);
  return 1;
}

/* Revision 3.2 P1: no reference this tick (not latched, or just unlatched): THETA 0 and the trim reset with it. */
/* AngleRef.theta_none: no reference this tick (not latched, or dropped on this call): THETA 0 and (revision 3.2 P1)
 * the trim reset with it, so every new latch starts the trim from 0. Returns 0 (theta_ok false). */
NOINLINE int32_t theta_none(void) {
  ST->theta16 = 0;
  ST->trim_q16 = 0;
  ST->trim_app = 0;
  ST->trim_learn = 0;
  return 0;
}

/* mm_tol16 + rtz(mm_kw_q16 * |0x406A|, 16) + rtz(mm_kt_q16 * |0xFFF8500C|, 16), 1/16 deg */
NOINLINE int32_t mm_tol(const struct tick_in *in) {
  int32_t w = iabs(in->motor_w, S16_SYM);
  return CAL_S32(CAL_mm_tol16) + rtz(CAL_S32(CAL_mm_kw_q16) * w, 16);
}

/* ================================================================================================ stage 4: gate === */

/* G in range; GINV cache checked by GINV*G <= 2^24 < GINV*G + G (64-bit), re-derived on failure or a G change.
 * rl_slot and rl_rel_slot recomputed from flash every tick. */
NOINLINE int32_t g_ok(const struct tick_in *in) {
  int32_t g = in->g;
  if (!(CAL_S32(CAL_g_min) <= g && g <= CAL_S32(CAL_g_max))) return 0;
  int32_t ginv = ST->ginv;
  int64_t p = (int64_t)ginv * (int64_t)g;
  if (g != ST->g_cached || !(0 <= p && p <= ((int64_t)1 << GINV_SHIFT) && ((int64_t)1 << GINV_SHIFT) < p + g)) {
    ginv = recip24(g);
    ST->g_cached = (int16_t)g;
    ST->ginv = ginv;
  }
  /* Revision 2.6.4 (P1): both rates capped by code constants whatever the block holds (the range check refuses a word
   * above them first; this is the second, independent barrier). */
  /* Revision 2.7: the rate is rl_q10 / 1024 output units per tick, capped at floor(stock's own step x 1024); the slot
   * step floor(rl_q10 x GINV / 2^24) is never above stock's rate (both factors >= 0: the shift is the floor). */
  int32_t rl = CAL_S32(CAL_rl_q10), rel = CAL_S32(CAL_rl_release_d);
  if (rl > RL_Q10_MAX) rl = RL_Q10_MAX;
  if (rel > RL_RELEASE_D_MAX) rel = RL_RELEASE_D_MAX;
  ST->rl_slot = imax(1, (int32_t)(((int64_t)rl * ginv) >> GINV_SHIFT));
  /* Release rounds UP: at least rl_release_d output units per tick at every G. */
  ST->rl_rel_slot = (rel > 0) ? rtz(rel * ginv + ((1 << SLOT_SHIFT) - 1), SLOT_SHIFT) : 0;
  return 1;
}

NOINLINE int32_t stage_gate(const struct tick_in *in, int32_t inhibit) {
  if (ST->cal_state != 1 || !g_ok(in)) return R_CAL_INVALID;
  int32_t f = ST->fault;
  /* revision 2.5.1 D3: a fault word outside {3, 4, 5, 9} is a STATE_FAULT, never the low bits of the word */
  if (f) return (f == R_PROTOCOL || f == R_STALE || f == R_JUMP || f == R_ANGLE_MISMATCH || f == R_SLEW || f == R_TRACK_FAULT) ? f : R_STATE_FAULT;
  if (inhibit) return R_STOCK_INHIBIT;
  if (ST->req_mode != MODE_DRIVE) return R_NO_REQUEST;
  if (!ST->armed) return R_MODE_SWITCH_PENDING;
  if (!ST->ref_latched || in->sas_invalid == 1) return R_ANGLE_INVALID;
  /* revision 2.8 (engage reference gate): a run starts only with |THETA - SAS| <= GATE_TOL16 (round 5: its own code
   * tolerance, 2.25 deg; was latch_tol16) */
  /* |d| > t as (uint32)(d + t) > (uint32)(2 t): t = GATE_TOL16 = 36, |d| <= 65534, no wrap */
  if (!ST->steering) {
    if ((uint32_t)(ST->theta16 - in->sas + GATE_TOL16) > (uint32_t)(2 * GATE_TOL16)) return R_ANGLE_INVALID;
  }
  if (in->speed_bad != 0) return R_SPEED_INVALID;   /* revision 2.2: 0xFFF8A168 set; not latched */
  return R_STEERING;
}

NOINLINE void reset_loop(int32_t theta_ok, int32_t theta_a, int32_t m) {
  ST->r_q8 = theta_ok ? theta_a * Q8 : 0;
  ST->v_q8 = 0;
  ST->i_q16 = 0;
  ST->g_auth = 0;
  ST->gl = Q16;
  ST->law_latched = 0;
  ST->off_ctr = 0;
  ST->sat_last = 0;
  ST->gh = Q16;
  ST->hands = 0;
  ST->hand_ctr = 0;
  ST->h_ctr = 0;
  ST->stall_s = 0;               /* revision 3.0 */
  ST->s_fall = 0;
  ST->tc_ctr = 0;              /* revision 2.8 */
  ST->tcf = 0;
  for (int32_t k = 0; k < WOP_NH; k++) ST->wop_h[k] = (int16_t)m;   /* revision 2.6.2: history primed (spec wop_reset) */
}

NOINLINE void gate_to_zero(int32_t theta_ok, int32_t theta_a, int32_t reason, int32_t m) {
  reset_loop(theta_ok, theta_a, m);
  ST->steering = 0;
  ST->reason = (uint8_t)reason;
  write_slot(reason == R_CAL_INVALID ? 0 : release(), 0);   /* revision 2.6.4: g 0, only 0 or toward 0 */
}

/* |slot| falls by exactly rl_rel_slot per tick toward 0 (instant when 0), never past 0, never grows. */
NOINLINE int32_t release(void) {
  int32_t rr = ST->rl_rel_slot;
  int32_t p = ST->slot_consumed;
  if (rr == 0) return 0;
  if (p > rr) return p - rr;
  if (p < -rr) return p + rr;
  return 0;
}

/* Revision 2.6.4 (P2): every slot value passes the slew monitor first; a refused one is never written. g = this call's
 * G read (the snapshot) while steering, 0 on the gate and state-fault paths (outside steering the slot may only fall
 * toward 0: G outside MON_G_MIN..MON_G_MAX refuses every step away from 0). The spec's slew_trip is the block under the
 * first test (inlined): fault R_SLEW latched (disarmed; later calls gate to zero until a fresh STANDBY), reason R_SLEW on
 * this call, and 0 written at once, as stock's own hard-fault exit does (the release ramp is computed from
 * slot_consumed and rl_rel_slot, law words the monitor does not trust). */
NOINLINE void write_slot(int32_t s, int32_t g) {
  if (!slew_ok(s, g)) {
    latch_fault(R_SLEW);
    ST->reason = R_SLEW;
    s = 0;
  }
  RAM_S16(SLOT) = (int16_t)ssat(s, S16_SYM);
  SET_SLOT_CONSUMED(s);
  ST->slot_last = (int16_t)s;
  SET_MON(s);
}

/* Revision 2.6.4 (P2): the slew monitor (spec slew_ok). p = mon_slot, the value handed over on the previous call, from
 * the monitor's own pair; G from the snapshot. No law word (slot_consumed, rl_slot, rl_rel_slot, ginv) and no
 * calibration word is read. Allowed: 0; toward 0 without crossing it; one stock-rate step from p or from 0
 * (min(|s - p|, |s|) x G <= RL_D_MAX x 1024, i.e. at most 5 output units). A broken pair allows only 0, G outside
 * MON_G_MIN..MON_G_MAX only 0 and the toward-0 values. |s|, |p| <= 2^15 and G <= 4096, so nothing overflows.
 * (int16_t)(p ^ mon_cmp) == -1 is the pair test: p is sign-extended, mon_cmp zero-extended, the low 16 bits decide. */
NOINLINE int32_t slew_ok(int32_t s, int32_t g) {
  if (s == 0) return 1;
  int32_t p = ST->mon_slot;
  if ((int16_t)(p ^ ST->mon_cmp) != -1) return 0;
  if (s > 0 ? s <= p : s >= p) return 1;
  if ((uint32_t)(g - MON_G_MIN) > (uint32_t)(MON_G_MAX - MON_G_MIN)) return 0;
  /* min(|s - p|, |s|): past the test above s grows away from 0 on p's side (|s - p| < |s|) or crosses or leaves 0
   * (|s| <= |s - p|); either way d has the sign of s. */
  int32_t d = ((s > 0) != (p > 0)) ? s : s - p;
  if (s < 0) d = -d;
  return d * g <= MON_LIM;
}

/* ============================================================================================== steering path === */

/* Piecewise-linear table over spd_axis with the precomputed per-segment reciprocals. tab = CAL_<table> offset. */
NOINLINE int32_t interp(uint32_t tab, int32_t v_raw) {
  for (int32_t i = 0; i < N_SPD - 1; i++) {
    if (v_raw < CAL_S32I(CAL_spd_axis, i + 1)) {
      int32_t y0 = CAL_S32I(tab, i), y1 = CAL_S32I(tab, i + 1);
      /* revision 2.4: the fraction saturated to 0..Q16 (a no-op on a validated axis; bounds a corrupted one) */
      int32_t frac = sat((v_raw - CAL_S32I(CAL_spd_axis, i)) * CAL_S32I(CAL_spd_recip_q16, i), 0, Q16);
      return y0 + mul_shr16(y1 - y0, frac);
    }
  }
  return CAL_S32I(tab, N_SPD - 1);
}

/* Revision 2.3: a cap table interpolated so the result is never above the exact line between the knots and never below
 * the lower knot: exactly the knot value at a knot; between knots the LOWER knot value plus the floored fraction of the
 * rise, the fraction taken from the lower knot's side (rising: from the left knot; falling: from the right knot). The
 * products are non-negative, so mul_shr16's rounding toward zero is a floor. Not the gain interp. */
NOINLINE int32_t interp_floor(uint32_t tab, int32_t v_raw) {
  for (int32_t i = 0; i < N_SPD - 1; i++) {
    int32_t a1 = CAL_S32I(CAL_spd_axis, i + 1);
    if (v_raw < a1) {
      int32_t a0 = CAL_S32I(CAL_spd_axis, i);
      int32_t y0 = CAL_S32I(tab, i), y1 = CAL_S32I(tab, i + 1);
      if (v_raw == a0) return y0;
      int32_t rq = CAL_S32I(CAL_spd_recip_q16, i);
      if (y1 >= y0) return y0 + mul_shr16(y1 - y0, sat((v_raw - a0) * rq, 0, Q16));
      return y1 + mul_shr16(y0 - y1, sat((a1 - v_raw) * rq, 0, Q16));
    }
  }
  return CAL_S32I(tab, N_SPD - 1);
}

/* Revision 2.3 P1: A(v), output units (1 <= A <= d_max at every knot, validated by the spec's validate_cal). */
NOINLINE int32_t auth_cap(int32_t v_raw) { return interp_floor(CAL_auth_d, v_raw); }

/* Revision 2.3 P2: F(v) into *cap and 1 when FLAG_FF_CAP is set; 0 (the spec's None) when it is clear. */
inline __attribute__((always_inline)) int32_t ff_cap(int32_t v_raw, int32_t *cap) {
  *cap = interp_floor(CAL_ffcap_d, v_raw);
  return 1;
}

/* Revision 2.3 P1 (spec steer, after d_limit): A(v) tightens d_lim only when strictly below min(d_max, stock limit);
 * on a tie the older limit is reported (a no-op table changes no bit); STOCK_CLIP only when A does not bind. */

/* Revision 2.8 (spec stage_assist): ASSIST = ast_t > 0, |T| > ast_t, the hand's direction hd (T < 0 is op-positive)
 * equal to the side of a reference beyond ast_db, the wheel past that reference by at most ast_a(v). Revision 2.9: the
 * reference is the shaped one (ra) OR the clamped target this tick (c_a). Writes tcf = ASSIST (bit 1 cleared); *dir =
 * hd when ASSIST, else 0. |theta_a|, |ra|, |c_a| <= THETA_A: the differences fit. */
static inline __attribute__((always_inline)) int32_t ast_on(int32_t ref, int32_t hd, int32_t theta_a, int32_t aa) {
  int32_t dr = ref > AST_DB ? 1 : (ref < -AST_DB ? -1 : 0);
  return dr == hd && (theta_a - ref) * dr <= aa;
}
static inline __attribute__((always_inline)) int32_t stage_assist(const struct tick_in *in, int32_t theta_a, int32_t ra, int32_t c_a, int32_t *dir) {
  int32_t at = CAL_S32(CAL_ast_t), tm = in->driver_t, ast = 0, hd = 0;
  if (at > 0 && iabs(tm, S16_SYM) > at) {
    hd = tm < 0 ? 1 : -1;
    int32_t aa = interp_floor(CAL_ast_a, in->v_raw);
    ast = ast_on(ra, hd, theta_a, aa) || ast_on(c_a, hd, theta_a, aa);
  }
  ST->tcf = (uint8_t)ast;
  *dir = ast ? hd : 0;
  return ast;
}

/* Revision 2.8 (spec track_check): the tracking self-check. tw = +-1, so e x tw = |e|, T x tw > tc_t, w x tw > tc_w and
 * theta x tw >= stall are the spec's tests exactly. |s| <= 2^15, G <= 4096 (g_ok): |s x G| <= 2^27; TC_FRAC_Q8 x 4 x
 * dlim <= 716 x 1724; dlim x 128 <= 2^18; the counter stays <= tc_n - 1 + TC_KW <= TC_CTR_BOUND (a trip resets it).
 * Revision 3.1: |in->ff| <= dlim <= 1724, so in->ff x tw x 1024 < 2^21; d_pre is this tick's D before saturation
 * (stage_loop wrote it), |d_pre| < 2^31 by the spec's width proof, x tw = +-1. */
/* the band and stall tables are code constants read through interp_floor's calibration-relative offset (the
 * subtraction wraps mod 2^32, so CAL_ADDR + off is the table's own address) */
#if defined(TK_COUNT_V52) && defined(TC_BAND_A_V52_INIT)      /* V6's reference build of V5.2's region 1 (build.sh); V5.2's own header has V5.2's row already */
#undef TC_BAND_A_INIT
#define TC_BAND_A_INIT TC_BAND_A_V52_INIT
#endif
static const int32_t TC_BAND_T[N_SPD] = TC_BAND_A_INIT, TC_STALL_T[N_SPD] = TC_STALL_A_INIT;
#define TC_TAB(t) ((uint32_t)(t) - (uint32_t)CAL_ADDR)
static inline __attribute__((always_inline)) int32_t track_check(const struct tick_in *in, int32_t theta_a, int32_t s, int32_t gain, int32_t taper_k) {
  int32_t n = CAL_S32(CAL_tc_n);
  if (n == 0) return 0;
  int32_t e = rtz(ST->r_q8, 8) - theta_a;
  int32_t tw = e > 0 ? 1 : -1;
  int32_t dlim = in->dlim, v_raw = in->v_raw;
  int32_t dtw = -(s * in->g) * tw;
  int32_t rl = ST->sat_last, f = ST->tcf;
  int32_t lim = rl == 1 || dtw >= TC_FRAC_Q8 * 4 * dlim;
  int32_t c = ST->tc_ctr;
  int32_t band = interp_floor(TC_TAB(TC_BAND_T), v_raw), ae = e * tw;
  /* a hand pushing away from the reference explains up to hb, only while the output is not pushing away. 2.8 round 4
   * (review finding 3): hb grows with the hand, band at hands_t_on to 2 x band at h_lo (divisor at least 1: with
   * h_lo <= hands_t_on, 2 x band for any hand over hands_t_on; band x x <= 3200 x 768 < 2^24) */
  int32_t ton = CAL_S32(CAL_hands_t_on), ht = in->driver_t * tw, dd = imax(CAL_S32(CAL_h_lo) - ton, 1);
  int32_t hnd = ht > ton;
  /* 2.8 round 4 (owner, review finding 4): a hand of 15 counts or more holding the wheel against an output toward the
   * reference: the error is the driver's, the counter holds (no count, no drain) */
  if (ht >= TC_HOLD_T && dtw > 0) {
  } else if (ae <= band || (hnd && dtw >= 0 && ae <= band + (int32_t)udiv24((uint32_t)(band * imin(ht - ton, dd)), (uint32_t)dd))) {
    if (c > 0) c--;
  } else if (!(gain < Q16 || taper_k < Q16 || (f & 1) || -(int32_t)in->motor_w * tw > TC_W || (hnd && dtw < 0 && dtw >= in->ff * tw * 1024) ||
               (rl == 1 && dtw < 0 && ST->d_pre * tw > 0) ||   /* revision 3.1: the slew limiter unwinding the output toward r */
               (lim && (v_raw <= TC_V0 || theta_a * tw >= interp_floor(TC_TAB(TC_STALL_T), v_raw))))) {
    /* revision 3.1: wrong-way only beyond the feed-forward's own push away from r (in->ff, after the dlim clamp) */
    c += (rl == 0 && dtw < -(dlim * 128) && dtw < in->ff * tw * 1024) ? TC_KW : 1;
  }
  ST->tc_ctr = (uint16_t)c;
  return c >= n;
}

NOINLINE void steer(struct tick_in *in, int32_t theta_a) {
  int fresh = !ST->steering;
  if (fresh) {
    reset_loop(1, theta_a, in->motor_w);
    ST->steering = 1;
  }
  d_limit(in);
  int32_t c_a = stage_clamp(in);
  stage_shaper(in, c_a);
  int32_t taper_k;
  int32_t d = stage_loop(in, theta_a, c_a, &taper_k);
  stage_authority(in);
  int32_t gain = stage_law(in);
  /* gain 0 with the latch set: the hand-over (AUTHORITY_ZERO, release ramp). A zero made by H (not latched) is
   * ordinary steering with gain 0: stage_output asks for 0 and the slot goes there at the normal slew. */
  if (gain == 0 && ST->law_latched) {
    ST->reason = R_AUTHORITY_ZERO;
    ST->sat_last = 0;
    write_slot(release(), in->g);
    return;
  }
  int32_t s = stage_output(in, d, gain, taper_k, theta_a);
  /* revision 2.8: the self-check on the slot about to be written; a trip goes the fault's way on this tick */
  if (track_check(in, theta_a, s, gain, taper_k)) {
    latch_fault(R_TRACK_FAULT);
    int32_t n = imin(imax(ST->tc_trips, tk_count()) + 1, TC_TRIPS_MAX);
    ST->tc_trips = (uint8_t)n;
    ST->tk = (uint8_t)n;
    ST->tk_cmp = (uint8_t)(n ^ 0xFF);
    gate_to_zero(1, theta_a, R_TRACK_FAULT, in->motor_w);
    return;
  }
  ST->reason = R_STEERING;
  write_slot(s, in->g);
}

NOINLINE int32_t stage_clamp(struct tick_in *in) {
  int32_t lim = (int32_t)CAL_U16I(CAL_clamp_row, in->v_raw) * A_PER_TGT;
  lim = imin(lim, CAL_S32(CAL_cap_a));
  int32_t t = ST->tgt_acc;
  int32_t c = ssat(t, lim);
  if (c != t) set_flag(ID_TGT_CLAMP);
  in->lim = lim;
  return c;
}

NOINLINE void set_flag(int32_t bit) { ST->id_flags = (uint8_t)(ST->id_flags | bit); }

/* (d_lim, stock_binds) = (min(d_max, L), L < d_max), L = 0xFFF8504E if in 1..STOCK_TABLE_MAX else STOCK_TABLE_MAX. */
NOINLINE void d_limit(struct tick_in *in) {
  int32_t d_max = CAL_S32(CAL_d_max);
  int32_t lim = in->stock_lim;
  if (!(1 <= lim && lim <= STOCK_TABLE_MAX)) lim = STOCK_TABLE_MAX;
  in->dlim = imin(d_max, lim);
  in->stock_binds = lim < d_max;
}

NOINLINE void stage_shaper(const struct tick_in *in, int32_t c_a) {
  int32_t r = ST->r_q8, v_old = ST->v_q8;
  int32_t a = CAL_S32(CAL_shaper_acc_max_q8);
  int32_t e = c_a * Q8 - r;
  int32_t acc = mul_shr16(CAL_S32(CAL_shaper_k1), e) - mul_shr16(CAL_S32(CAL_shaper_k2), v_old);
  acc = ssat(acc, a);
  /* revision 2.2: rate limit min(rate_max, rate_row[v]) (spec computes it in stage_clamp; same flash, same v_raw) */
  int32_t v = ssat(v_old + acc, imin(CAL_S32(CAL_shaper_rate_max_q8), (int32_t)CAL_U16I(CAL_rate_row, in->v_raw)));
  int32_t lim8 = in->lim * Q8;
  int32_t at_clamp = 0;
  if (v != 0) {
    int32_t sg = (v > 0) ? 1 : -1;
    int32_t av = iabs(v, 0x7FFFFFFF);
    int32_t dist = lim8 - sg * r;
    if ((int64_t)(av - a) * (int64_t)av > (int64_t)(2 * a) * (int64_t)(dist - av)) {
      av = imin(av, imax(0, sg * v_old - a));
      v = sg * av;
      at_clamp = 1;
    }
  }
  r = r + v;
  if (r > lim8 || r < -lim8) {
    r = ssat(r, lim8);
    v = 0;
  }
  if (at_clamp || r == lim8 || r == -lim8) set_flag(ID_SHAPER_CLAMP);
  /* revision 3.1 (spec stage_shaper, ERRATA Q6): the reference crossed zero on this update (old and new r_q8 strictly
   * on opposite sides: the 64-bit product is negative; 0 on either side gives 0) above v_freeze (|v| > vf, vf >= 0):
   * |I| <= I_ZC output units. ST->r_q8 is still the word stage_shaper read at entry. The product form is 20 bytes
   * shorter than the four sign tests, and the code window is nearly full. */
  int32_t vf = CAL_S32(CAL_v_freeze_q8);
  if ((int64_t)ST->r_q8 * (int64_t)r < 0 && (v > vf || v < -vf))
    ST->i_q16 = ssat(ST->i_q16, I_ZC * Q16);
  ST->r_q8 = r;
  ST->v_q8 = v;
}

/* Lock taper k (Q16): full inside, 0 at taper_zero_a. */
NOINLINE int32_t taper(int32_t theta_a) {
  int32_t room = CAL_S32(CAL_taper_zero_a) - iabs(theta_a, 0x7FFFFFFF);
  if (room <= 0) return 0;
  return imin(Q16, room * CAL_S32(CAL_taper_slope_q16));
}

/* revision 2.2: the taper freezes the integrator only while the output points outward (sign d_sat == sign theta) */
NOINLINE int32_t taper_freezes(int32_t taper_k, int32_t d_sat, int32_t theta_a) {
  return taper_k < Q16 && ((d_sat > 0 && theta_a > 0) || (d_sat < 0 && theta_a < 0));
}

/* revision 3.0 predictive release (spec stall_term): the reference closing on the wheel at c = -sg x v_q8 (A/256 a
 * tick) reaches it in |e| x 256 / c ticks, S needs |S| / rl_release_d to release; true within STALL_LEAD x that.
 * |S| <= d_max, c <= RATE_CAP_Q8, |e| <= e_sat_a: both products fit s32. A leaf, so stage_loop's frame does not grow. */
NOINLINE static int32_t stall_closing(int32_t sv, int32_t e, int32_t sg) {
  int32_t c = -sg * ST->v_q8;
  int32_t rr = imax(1, imin(CAL_S32(CAL_rl_release_d), RL_RELEASE_D_MAX));
  return c > 0 && iabs(sv, 0x7FFFFFFF) * c * STALL_LEAD >= iabs(e, 0x7FFFFFFF) * Q8 * rr;
}

/* revision 2.6.2: the w_op FIR's weights (consts.WOP_FIR_W via gen_consts.h) */
static const int8_t WOP_W[WOP_NH + 1] = WOP_FIR_W_INIT;

/* Returns d_sat; *taper_k = taper(theta_a). */

NOINLINE int32_t stage_loop(struct tick_in *in, int32_t theta_a, int32_t c_a, int32_t *taper_k) {
  int32_t v_raw = in->v_raw;
  int32_t r = ST->r_q8, v = ST->v_q8;
  int32_t ra = rtz(r, 8);   /* revision 2.8: also stage_assist's reference (r_q8 is not written in between) */
  int32_t e = ssat(ra - theta_a, CAL_S32(CAL_e_sat_a));
  /* revision 2.6.2 (spec stage_wop): w_op = -round_half_away(sum WOP_W[k] x MOTOR_W[i - k] / 2^WOP_FIR_SHIFT) over
   * this read and the history wop_h (newest first), |s| <= 2^21; raw w_op with FLAG_WOP_LPF clear. The history shifts
   * on every steering tick, flag set or clear. */
  int32_t m = in->motor_w;
  int32_t w_op = -m;
  {
    int32_t s = WOP_W[0] * m;
    for (int32_t k = 0; k < WOP_NH; k++) s += WOP_W[k + 1] * ST->wop_h[k];
    w_op = -rtz(s + (s < 0 ? -(1 << (WOP_FIR_SHIFT - 1)) : (1 << (WOP_FIR_SHIFT - 1))), WOP_FIR_SHIFT);
  }
  for (int32_t k = WOP_NH - 1; k > 0; k--) ST->wop_h[k] = ST->wop_h[k - 1];
  ST->wop_h[0] = (int16_t)m;
  int32_t w_ff = mul_shr16(v, CAL_S32(CAL_rate_a2w_q8));
  int32_t i_term = rtz(ST->i_q16, 16);
  /* revision 2.6: the PD branch (FLAG_LOOP_PD) is removed */
  int32_t w_ref = ssat(mul_shr16(interp(CAL_kpo_q16, v_raw), e) + w_ff, CAL_S32(CAL_w_ref_max));
  int32_t ew = ssat(w_ref - w_op, CAL_S32(CAL_ew_sat));
  int32_t d = mul_shr16(interp(CAL_kpi_q16, v_raw), ew) + i_term;
  /* revision 3.1 (spec ff_dlim): the whole feed-forward also saturated to this tick's dlim = min(d_max, stock
   * limit) >= 1, so |FF| <= min(A(v), dlim): no part of it lies beyond the saturation of D */
  in->ff = (int16_t)ssat(stage_ff(v_raw), in->dlim);   /* |FF| <= A(v) <= d_max: fits */
  d = d + in->ff;
  /* revision 2.8 (spec stage_assist): no demand against an assisting hand; dr = +-1 whenever ast is 1, so
   * (d ^ dr) < 0 is "d of the other sign" (d = 0 gives 0 either way) */
  int32_t dr, ast = stage_assist(in, theta_a, ra, c_a, &dr);
  if (ast && (dr > 0 ? d < 0 : d > 0)) d = 0;   /* not (d ^ dr) < 0: gcc emits div0s for it */
  int32_t dlim = in->dlim;
  int32_t tk = taper(theta_a);
  *taper_k = tk;
  int32_t t_abs = iabs(in->driver_t, S16_SYM);
  /* revision 3.0 (F2, spec stall_term): S fills the gap to dlim in a stall, 0 <= sg x S <= dlim - sg x D */
  int32_t sg = e > 0 ? 1 : (e < 0 ? -1 : 0);
  int32_t free_ok = t_abs <= CAL_S32(CAL_t_freeze) && ST->g_auth >= Q16 && ST->gh >= Q16 && !ST->law_latched && !ast &&
                    tk >= Q16;
  int32_t sv = ST->stall_s;
  if (sg == 0 || !free_ok || sv * sg < 0) {
    sv = 0;
  } else {
    int32_t ws = sg > 0 ? CAL_S32(CAL_w_ref_max) : -CAL_S32(CAL_w_ref_max);
    /* revision 3.0 predictive release (stall_closing): not a stall while the reference is closing on the wheel */
    if (iabs(w_op, 0x7FFFFFFF) <= STALL_W && iabs(e, 0x7FFFFFFF) >= STALL_E_A && w_ref == ws && !stall_closing(sv, e, sg)) {
      sv = sv + sg * STALL_STEP;
    } else {
      sv = sg * imax(0, sv * sg - STALL_DECAY);
    }
    sv = sg * imin(sv * sg, imax(0, dlim - sg * d));
  }
  ST->stall_s = (int16_t)sv;
  if (sv != 0) ST->s_fall = 1;
  d = d + sv;
  ST->d_pre = d;
  int32_t d_sat = ssat(d, dlim);
  if (d_sat != d) {
    set_flag(ID_D_SAT);
    if (in->stock_binds) set_flag(ID_STOCK_CLIP);
  }
  /* revision 2.6: directional saturation freeze (no sat_last term) */
  int32_t sat_out = (d > dlim && e > 0) || (d < -dlim && e < 0);
  int32_t frozen = t_abs > CAL_S32(CAL_t_freeze) || ST->g_auth < Q16 || iabs(v, 0x7FFFFFFF) > CAL_S32(CAL_v_freeze_q8) ||
                   sat_out || taper_freezes(tk, d_sat, theta_a) || ST->law_latched ||
                   ST->gh < Q16 ||   /* revision 2.7: frozen while H holds the gain below full (previous tick's gh) */
                   ast ||            /* revision 2.8: and while an assisting hand carries the wheel */
                   sv != 0;          /* revision 3.0: and while the stall term is on (at the limit) */
  if (sat_out || sv != 0) set_flag(ID_AT_LIMIT);   /* revision 3.0 (F4) */
  int32_t i = ST->i_q16;
  if (!frozen) {
    int32_t step = ssat(mul_shr0(interp(CAL_ki_q16, v_raw), ssat(e, E_INT_SAT)), CAL_S32(CAL_i_step_max_q16));
    /* revision 3.1 (ERRATA Q6): the integrator opposing an error above I_FAST_E_A unwinds I_FAST times as fast and
     * stops at zero. |step| <= I_FAST x i_step_max, |i| <= i_max: the sums fit (width_proof). "Opposes" and "would
     * pass through zero" are the spec's sign tests as the sign of a 64-bit product (strictly opposite signs). */
    if ((int64_t)i * (int64_t)e < 0 && iabs(e, 0x7FFFFFFF) > I_FAST_E_A) {
      step = step * I_FAST;
      if ((int64_t)i * (int64_t)(i + step) < 0) step = -i;
    }
    i = i + step;
  }
  /* revision 2.6: |I| <= min(i_max(v), dlim) on every steering tick, frozen or not */
  ST->i_q16 = ssat(i, imin(interp(CAL_i_max_q16, v_raw), dlim * Q16));
  return d_sat;
}

/* KS(v) x r + KF(v) x sat(v_shaped / knee, +-1), output units, op sign; capped to F(v) with FLAG_FF_CAP (rev 2.3).
 * Revision 2.6.1: plus the target-rate term ssat(kv(v) x v_q8 >> 16, kv_sat) after the cap (v_q8 is this tick's
 * shaped rate, written by stage_shaper before stage_loop). So |FF| <= F(v) + kv_sat; revision 2.6.2 ties that sum to A at
 * every knot in cross_ok (ffcap_le_auth). Revision 2.6.3 (spec ff_clamp): the sum is saturated to +-A(v) =
 * auth_cap(v_raw), so |FF| <= A(v) at every speed, flag set or clear. */
NOINLINE int32_t stage_ff(int32_t v_raw) {
  int32_t r_a = rtz(ST->r_q8, 8);
  int32_t ff_s = mul_shr16(interp(CAL_ks_q16, v_raw), r_a);
  int32_t frac = ssat(mul_shr8(ST->v_q8, CAL_S32(CAL_ff_knee_recip_q24)), Q16);
  int32_t ff_f = mul_shr16(interp(CAL_kf_d, v_raw), frac);
  int32_t ff = ff_s + ff_f;
  int32_t cap;
  /* revision 2.3 P2: with FLAG_FF_CAP set the sum is saturated to +-F(v) before it joins D */
  if (ff_cap(v_raw, &cap)) ff = ssat(ff, cap);
  /* revision 2.6.1: the kv target-rate feed-forward, not counted against F(v), saturated to +-kv_sat */
  ff = ff + ssat(mul_shr16(interp(CAL_kv_q16, v_raw), ST->v_q8), CAL_S32(CAL_kv_sat));
  /* revision 2.6.3: the whole feed-forward saturated to +-A(v) */
  return ssat(ff, auth_cap(v_raw));
}

/* Authority 0 -> Q16 in auth_step_q16 steps; while steering also completes a stock fade still in state 1. Revision 2.4
 * A3: forcing it full from below full restarts the rate-limit reference from the delivered output (fade_entry). */
NOINLINE void stage_authority(const struct tick_in *in) {
  ST->g_auth = imin(Q16, ST->g_auth + CAL_S32(CAL_auth_step_q16));
  if (in->fade_state == 1) {
    int32_t gain_in = in->fade_gain;
    RAM_S32(FADE_INTEG) = FADE_FULL_INTEG;
    RAM_S16(FADE_GAIN) = FADE_FULL_GAIN;
    if (gain_in < FADE_FULL_GAIN) fade_entry(imax(0, gain_in));
  }
}

/* Revision 2.4 A3: slot_consumed = what stock delivered, |slot_consumed| x gain >> 10 with the sign kept (truncated
 * toward 0). |slot_consumed| <= 2^15 and gain < 2^10, so the product fits. */
NOINLINE void fade_entry(int32_t gain_in) {
  int32_t sc = ST->slot_consumed;
  int32_t m = (iabs(sc, 0x7FFFFFFF) * gain_in) >> 10;
  SET_SLOT_CONSUMED(sc >= 0 ? m : -m);
}

/* Revision 2.7 (spec stage_law27 and stage_h): no gain ramp. 2.8 round 3 (owner 2026-12-10): the hand-over latch is
 * stock's own exit counter at law_stock_n alone (the raw counter law_hi / law_latch_n is gone); HANDS 3 latched, 0
 * otherwise; H. Returns the output gain min(g_auth, GL, GH): 0 while latched, and 0 while H holds it there. */
NOINLINE int32_t stage_law(const struct tick_in *in) {
  int32_t tm = in->driver_t;
  int32_t t = iabs(tm, S16_SYM);
  if (!ST->law_latched) {
    /* round 4: or stock's own exit counter (0xFFF85C76, this tick's value, read only) at law_stock_n */
    if ((int32_t)in->stock_ovr >= CAL_S32(CAL_law_stock_n)) {
      ST->law_latched = 1;
      ST->off_ctr = 0;
    }
  } else {
    /* revision 2.9: an assisting hand (tcf bit 0, this tick) counts toward the release like a quiet one, once the slot
     * is 0 or on the hand's side (stock's exit counter is then 0) */
    int32_t sc = ST->slot_consumed;
    int32_t agree = (ST->tcf & 1) && !((tm > 0 && sc < 0) || (tm < 0 && sc > 0));
    int32_t off = (t < CAL_S32(CAL_law_toff) || agree) ? imin(ST->off_ctr + 1, 255) : 0;
    ST->off_ctr = (uint8_t)off;
    if (off >= CAL_S32(CAL_law_release_n)) {
      ST->law_latched = 0;
    }
  }
  int32_t latched = ST->law_latched;
  ST->hands = (uint8_t)(latched ? 3 : 0);
  if (latched) {
    ST->gl = 0;
    /* revision 2.9: the reference is not pinned to the wheel; the shaper keeps following the target */
    ST->i_q16 = 0;
    ST->rej = 0;
    ST->since_acc = 0;
    ST->jump_credit = 0;
    return 0;
  }
  int32_t gl = imin(Q16, ST->gl + CAL_S32(CAL_law_up_q16));
  ST->gl = gl;
  /* H (spec stage_h): the hand against the loop's demand scales the gain down at once, back up at h_up */
  int32_t d = ST->d_pre;
  /* persistence: the target is taken only after more than h_n consecutive ticks against the demand above h_lo */
  int32_t x = 0;
  if (((tm > 0 && d > 0) || (tm < 0 && d < 0)) && iabs(d, 0x7FFFFFFF) > CAL_S32(CAL_h_dmin))
    x = imin(1024, imax(0, t - CAL_S32(CAL_h_lo)));
  int32_t hc = x > 0 ? imin(ST->h_ctr + 1, 255) : 0;
  ST->h_ctr = (uint8_t)hc;
  int32_t gt = Q16;
  if (hc > CAL_S32(CAL_h_n)) gt = Q16 - imin(Q16, x * CAL_S32(CAL_h_k_q16));
  int32_t gh = ST->gh;
  gh = gt < gh ? gt : imin(gt, gh + CAL_S32(CAL_h_up_q16));
  ST->gh = gh;
  return imin(imin(ST->g_auth, gl), gh);
}

/* gain, outward lock taper, global scale, saturate to d_lim = min(d_max, stock limit, A(v)), scale to slot units with GINV, then the rate limit. */
NOINLINE int32_t stage_output(const struct tick_in *in, int32_t d, int32_t gain, int32_t taper_k, int32_t theta_a) {
  int32_t x = mul_shr16(d, gain);
  if ((x > 0 && theta_a > 0) || (x < 0 && theta_a < 0)) x = mul_shr16(x, taper_k);
  x = ssat(x, in->dlim);
  /* Native sign: slot = -D x 1024 / G. */
  int32_t s_req = ssat(-mul_shr14(x, ST->ginv), S16_SYM);
  int32_t sp_ = ST->slot_consumed, rl_ = ST->rl_slot;
  int32_t s = sat(s_req, sp_ - rl_, sp_ + rl_);
  /* revision 2.9 (spec fast_fall / fall_fast): while H holds the gain below full, or an assisting hand has the slot
   * strictly against it, the slot falls toward max(s_req, 0) (mirrored) by up to rl_rel_slot, never slower than the
   * rate limit and never further past 0 than it */
  int32_t tm = in->driver_t;
  /* revision 3.0: also after a stall (s_fall), until the slot has caught up with the request */
  if (ST->gh < Q16 || ((ST->tcf & 1) && ((tm > 0 && sp_ < 0) || (tm < 0 && sp_ > 0))) || ST->s_fall) {
    int32_t rr = ST->rl_rel_slot;
    if (sp_ > 0 && s_req < sp_) s = imin(s, imax(imax(sp_ - rr, s_req), 0));
    else if (sp_ < 0 && s_req > sp_) s = imax(s, imin(imin(sp_ + rr, s_req), 0));
  }
  ST->sat_last = (s != s_req) ? 1 : 0;
  if (s != s_req) set_flag(ID_RL_ACTIVE);
  else ST->s_fall = 0;
  return s;
}

/* ============================================================================================ telemetry layout 4 === */

/* Both frames every TX_FAST_PERIOD ticks; force (a closing frame, revision 2.1) sends them now and restarts the
 * divider. Revision 2.2: while tx_restart > 0 the pair carries counter 0 and the 0x6B3 is page IDENT; the page
 * sequence resumes at its start after the last of them. */
NOINLINE void stage_telemetry(const struct tick_in *in, int32_t force) {
  int32_t pend = 0;
  int32_t c3 = ST->tx_c3;
  if (c3 == 0 || force) {
    int32_t rs = ST->tx_restart;
    int32_t cf, cs, page;
    if (rs) {
      ST->tx_restart = (uint8_t)(rs - 1);
      cf = cs = CTR_RESTART;
      ST->ctr_fast = (uint8_t)cf;
      ST->ctr_slow = (uint8_t)cs;
      page = PAGE_IDENT;
      ST->page_ix = 0;
    } else {
      cf = next_ctr(1);
      cs = cf;
      ST->ctr_slow = (uint8_t)cf;
      int32_t ix = ST->page_ix & PAGE_MASK;
      ST->page_ix = (uint8_t)((ix + 1) & PAGE_MASK);
      page = page_seq[ix];
    }
    frame_fast(in, cf);
    frame_slow(in, cs, page);
    pend = 3;
    c3 = TX_FAST_PERIOD;
  }
  ST->tx_c3 = (uint8_t)(c3 - 1);
  ST->tx_pending = (uint8_t)pend;
}

/* which = 1: ctr_fast; which = 2: ctr_slow. 1..15 cycling (0 only on the restart frames). */
NOINLINE int32_t next_ctr(int32_t which) {
  (void)which;
  int32_t c = ST->ctr_fast;
  c = (c >= 15) ? 1 : c + 1;
  ST->ctr_fast = (uint8_t)c;
  return c;
}

NOINLINE int32_t armed_bit(void) {
  return ST->armed == 1 && ST->fault == 0 && (ST->req_mode == MODE_STANDBY || ST->req_mode == MODE_DRIVE) &&
         ST->reason != R_CAL_INVALID;
}

/* The fast frame (0x6B2 up to 3.1, ADDR_FB_FAST from 3.2): THETA s16, REF s16 (0.1 deg), RATE s12 + flags, REASON | ctr,
 * checksum over ADDR_FB_FAST. Built in ST->tx_fast. */
NOINLINE void frame_fast(const struct tick_in *in, int32_t ctr) {
  volatile uint8_t *b = ST->tx_fast;
  int32_t theta = ssat(ST->theta16 + rtz(ST->trim_app, 8), S16_SYM);   /* revision 3.2 P1: theta_law, 1/16 deg */
  int32_t ref = ssat(rtz(ST->r_q8, 12), S16_SYM);
  int32_t rate = sat(rtz(-(int32_t)in->motor_w, 2), -2047, 2047);
  int32_t reason = ST->reason;
  int32_t flags = (reason == R_STEERING ? FB_RUNNING : 0) | (ST->ref_latched ? FB_REF_LATCHED : 0) |
                  (armed_bit() ? FB_ARMED : 0) | (ST->fault ? FB_FAULT : 0);
  b[0] = (uint8_t)(theta >> 8);
  b[1] = (uint8_t)theta;
  b[2] = (uint8_t)(ref >> 8);
  b[3] = (uint8_t)ref;
  b[4] = (uint8_t)(rate >> 4);
  b[5] = (uint8_t)(((rate & 0xF) << 4) | flags);
  b[6] = (uint8_t)((reason << 4) | ctr);
  b[7] = (uint8_t)tx_checksum(ADDR_FB_FAST, b);
}

/* 0x6B3: LAYOUT | ctr, PAGE | ID flags, SLOT s16 native, 3 page bytes, checksum. Built in ST->tx_slow. */
NOINLINE void frame_slow(const struct tick_in *in, int32_t ctr, int32_t page) {
  volatile uint8_t *b = ST->tx_slow;
  int32_t flags = ST->id_flags;
  int32_t slot = ST->slot_last;
  b[0] = (uint8_t)((LAYOUT_VERSION << 4) | ctr);
  b[1] = (uint8_t)((page << 5) | (flags & ID_BYTE1_MASK));   /* layout 4: bit 3 = AUTH_CLIP */
  b[2] = (uint8_t)(slot >> 8);
  b[3] = (uint8_t)slot;
  if (page == PAGE_IDENT) {
    int32_t cid = CAL_S32(CAL_cal_id) & 0xFFFF;
    b[4] = BUILD_ID;
    b[5] = (uint8_t)(cid >> 8);
    b[6] = (uint8_t)cid;
  } else if (page == PAGE_LAW) {
    int32_t drv = sat(rtz(-(int32_t)in->driver_t * 10, 8), -127, 127);
    int32_t auth = imin(255, imin(imin(ST->g_auth, ST->gl), ST->gh) >> 8);
    b[4] = (uint8_t)auth;
    b[5] = (uint8_t)((ST->law_latched << 7) | ((in->seed_magic == SEED_MAGIC && (uint16_t)(in->seed_count ^ in->seed_count_cmp) == 0xFFFFu) ? (in->seed_count & 0x7F) : 0));   /* LAW byte 5: LAW_LATCHED << 7; bits 6:0 SEEDS (2.8 round 3) */
    b[6] = (uint8_t)drv;
  } else if (page == PAGE_LOOP) {
    int32_t i12 = ssat(rtz(ST->i_q16, 16), 2047);
    int32_t d12 = ssat(ST->d_pre, 2047);
    uint32_t w = ((uint32_t)(i12 & 0xFFF) << 12) | (uint32_t)(d12 & 0xFFF);
    b[4] = (uint8_t)(w >> 16);
    b[5] = (uint8_t)(w >> 8);
    b[6] = (uint8_t)w;
  } else if (page == PAGE_MOTOR) {
    int32_t m = in->motor_cmd;
    b[4] = (uint8_t)(m >> 8);
    b[5] = (uint8_t)m;
    /* MOTOR byte 6: bit 0 SHAPER_CLAMP, bits 2:1 HANDS (0 or 3: latched-only since 2.8 round 3), bit 3 DRV_OPPOSE,
     * bits 4-5 0 (DRV_SIGN, AT_LIMIT gone), bit 6 (0x40) ASSIST */
    /* DRV_OPPOSE (round 4): H's own input: steering, not latched, the hand above h_lo against the pre-saturation
     * demand (|d_pre| > h_dmin) for more than h_n consecutive ticks */
    int32_t h = ST->hands, f = ST->tcf;
    int32_t run = ST->steering && !ST->law_latched;
    if (run && (int32_t)ST->h_ctr > CAL_S32(CAL_h_n)) h |= 4;
    /* revision 2.8: bit 5 AT_LIMIT (steering), bit 6 ASSIST (steering, not latched) */
    if (run && (f & 1)) h |= 32;
    b[6] = (uint8_t)(((flags & ID_SHAPER_CLAMP) ? 1 : 0) | (h << 1));
  } else if (page == PAGE_TRIM) {
    /* revision 3.2 P1: TRIM s16 (1/4096 deg), byte 6 bit 0 LEARN */
    int32_t t = ssat(rtz(ST->trim_q16, 8), TRIM_MAX >> 8);
    b[4] = (uint8_t)(t >> 8);
    b[5] = (uint8_t)t;
    b[6] = (uint8_t)(ST->trim_learn & 1);
  } else {
    /* revision 2.2: bit 23 SPEED_BAD, bit 22 SUBST, bits 19-10 0xFFF8A13A, bits 9-0 the speed used, 0..600 each */
    int32_t bad = in->speed_bad != 0;
    int32_t tgt = sat(in->speed_target, 0, SPEED_MAX_RAW);
    int32_t subst = bad && tgt == SPEED_SUBST_RAW;
    int32_t used = sat(in->speed, 0, SPEED_MAX_RAW);
    uint32_t w = ((uint32_t)bad << 23) | ((uint32_t)subst << 22) | ((uint32_t)tgt << 10) | (uint32_t)used;
    b[4] = (uint8_t)(w >> 16);
    b[5] = (uint8_t)(w >> 8);
    b[6] = (uint8_t)w;
  }
  b[7] = (uint8_t)tx_checksum(ADDR_FB_SLOW, b);
}
