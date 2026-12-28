/*
 * Copyright (c) 2026-, Zeph Leggett.
 *
 * This file is part of zoompilot and is licensed under the MIT License.
 * See the LICENSE.md file in the root directory for more details.
 *
 * The angle controller: region 1 of the firmware, at flash 0x4BB00 (cave.h explains the regions; read it first).
 *
 * openpilot sends a target angle for the steering wheel. This file reads that frame, works out the motor torque that
 * brings the wheel to the target, and hands the torque to stock as if it were a normal lane keeping request.
 *
 * When it runs. Stock calls lkas_output (0x4A43A) from 0x49044 in lkas_step, in its 4 ms main loop, on every tick on
 * which lkas_step takes the LKAS output path. That call is redirected to entry_main.S, which calls angle_tick() and
 * then jumps on to lkas_output, so stock takes over the torque word ("the slot") right after it was written.
 *
 * What it may write. The state block (0xFFF85D00, 0x200 bytes, `ST`), and of stock's RAM:
 *   SLOT                    the torque request, in write_slot
 *   FADE_INTEG, FADE_GAIN   stock's fade-in, in stage_authority: only while steering and with the fade in state 1
 *   the two TX buffers      in tx_send, plus what stock's own can_transmit writes
 * The checks in safety_checks.c and raised_torque.c write a few more words; they are listed there.
 *
 * The stages of one tick, in call order. "->" names the function that runs in place of the one written here; cave.h
 * says how that works. A replaced function stays in this file because region 1's bytes do not change. Some
 * replacements call the original; the originals that nothing calls any more are marked (unused).
 *
 *   angle_tick
 *     snapshot                 read every stock input once
 *     fw_tick
 *       fw_tick_body           -> fw_tick_body_v53. The body of the tick, down to stage_telemetry. (unused)
 *         stage_magic          first call after power-up or a state fault: clear the state, check the calibration
 *                              (cal_ok)
 *         stage_scrub          -> scrub_v6. Check a part of the calibration again. scrub_v6 calls stage_scrub.
 *         stage_ticks          did this call come exactly one tick after the last one? If not: gap_reset
 *         state_ok             -> state_ok_v53. Are the state words inside their bounds? If not: state_fault
 *         stage_v53            (only in safety_checks.c) is the EPS in a condition in which we must not steer?
 *         stage_intake         read openpilot's frame: target angle, mode, frame faults
 *         stage_feedback       -> feedback_v53. The wheel's angle, from the motor position and the angle sensor.
 *         stage_gate           may we steer on this tick? Gives the reason code. Its g_ok -> g_ok_v6
 *         gate_to_zero         no: reset the loop, let the slot fall to 0
 *         steer                yes:
 *           d_limit            -> d_limit_v6. The torque limit of this tick. (unused)
 *           stage_clamp        -> stage_clamp_v6. Limit the target angle for this speed. (unused)
 *           stage_shaper       move the reference to the target with limited acceleration and rate
 *           stage_loop         angle loop, speed loop, integrator: the demand. Its taper -> taper_v6 (unused)
 *             stage_ff         the feed-forward from the reference
 *             stage_assist     is the driver turning the wheel toward the reference?
 *             stall_closing    part of the term that breaks a wheel loose that stands still at the limit
 *           stage_authority    -> sec_check. Fade our torque in. sec_check calls stage_authority.
 *           stage_law          the driver's override: scales the demand down, or hands the wheel over
 *           stage_output       gain, limits, slew rate: the slot value. Its mul_shr14 -> mul_shr14_env (unused)
 *           track_check        does the wheel follow the reference? If not for long enough: TRACK_FAULT
 *         write_slot           writes SLOT after the slew monitor. Its slew_ok -> slew_ok_v6
 *         stage_telemetry      build the two feedback frames: frame_fast, and frame_slow -> frame_slow_v53
 *       write_permit           -> write_permit_v6. Checks the output, then calls write_permit: may engage_seed.c act?
 *     tx_send                  send the two frames
 *
 * mul_shr16, interp and interp_floor are replaced by their _v53 forms (same results, no loops) at every call in the
 * steering path, and track_check's udiv24 by udiv24_v6.
 *
 * Each function implements the method of the same name of AngleRef in spec/reference_model.py, with the same order of
 * reads and writes on the state block, so that the two can be compared line by line:
 *   self.st(x), self.set(x, v)   ST->x
 *   self.rd(address)             the field of struct tick_in that snapshot() filled
 *   self.cal.s32(name)           CAL_S32(CAL_name)
 *   theta_a None                 theta_ok 0
 *   add, sub, mul (checked)      plain int32_t arithmetic; the model asserts that nothing overflows
 */
#include "cave.h"

static const uint8_t page_seq[N_PAGES] = PAGE_SEQ_INIT;
/* The calibration's range table (consts.fw_range_table()), the row of each word in the rotating check, and the rows
 * that are checked before use on every call, while steering, and at the knots of the current speed. All generated. */
static const struct cal_row cal_rows[N_CAL_ROWS] = CAL_ROWS_INIT;
static const uint8_t cal_word_row[N_CAL_WORDS] = CAL_WORD_ROW_INIT;
static const uint8_t io_rows[N_IO_ROWS] = IO_ROWS_INIT;
static const uint8_t steer_rows[N_STEER_ROWS] = STEER_ROWS_INIT;
static const uint8_t knot_rows[N_KNOT_ROWS] = KNOT_ROWS_INIT;

typedef int32_t (*can_transmit_fn)(int32_t handle);
#define can_transmit ((can_transmit_fn)CAN_TRANSMIT)

/* ===================================================================================================== entry === */

/* Called from entry_main.S on every tick. Takes the snapshot, runs the tick, sends the frames the tick built. */
NOINLINE void angle_tick(void) {
  struct tick_in in;
  snapshot(&in);
  fw_tick(&in);
  tx_send();
}

/* Read every stock input once, in the order of SNAPSHOT in the model (gen_snapshot.h asserts that the struct
 * matches). */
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
  in->seed_magic = RAM_U32(SEED_BASE + SEED_F_MAGIC);                  /* telemetry only, as the count below */
  in->seed_count = RAM_U16(SEED_BASE + SEED_F_COUNT);
  in->seed_count_cmp = RAM_U16(SEED_BASE + SEED_F_COUNT + 2);
  in->stock_ovr = RAM_U16(STOCK_OVR_CNT);                              /* stock's own override counter */
  in->v_raw = 0;
  in->dlim = 0;
  in->lim = 0;
  in->dt = 0;
  in->stock_binds = 0;
  in->auth_binds = 0;
}

/* Send the frames that stage_telemetry built: bit 0 of tx_pending is the fast frame (handle 2, ID ADDR_FB_FAST =
 * 0x219), bit 1 the slow frame (handle 1, ID 0x6B3), in the order in which stock's sender 0x22108 sends them. Handle
 * 2's ID is 0x6B2 in stock; the image builder changes it in stock's ID table, and the names here keep "6B2".
 *
 * The 8 bytes go to stock's buffer of the handle, then can_transmit(handle) copies them to the handle's own mailbox. A
 * refused frame (CAN off, group disabled, mailbox still busy) is dropped.
 *
 * On a busy bus the previous fast frame can still sit in its mailbox when the next one is due. can_transmit then
 * returns 0 and its pending halfword still holds handle 2. In that case the counters and the page are handed back, so
 * the next pair uses them again, and the slow frame of this tick is not sent. The restart frames (counter 0) are never
 * handed back. Any other refusal changes nothing, and the receiver sees a gap in the counter. */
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

/* =================================================================================================== fw_tick === */

/* One tick, then the permit for engage_seed.c as the last step of every call. fw_tick_body returns whether a fault was
 * seen on this call: latched at entry (after stage_magic), latched during the call, or cleared by a gap reset. It
 * samples `fault` after stage_magic, before each gap_reset() and at the end. That is enough: every other place that
 * clears `fault` does so before a fault can latch on the same call. */
NOINLINE void fw_tick(struct tick_in *in) {
  write_permit(fw_tick_body(in));
}

/* The permit word for engage_seed.c: everything is in order and the angle reference is held. */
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
  /* live: the state at entry may steer on this call. Decides whether the steering part of the calibration check and the
   * check of the state words run. */
  int32_t live = ST->mode_class != 0 || ST->armed != 0 || ST->steering != 0;
  stage_scrub(sat(in->speed, 0, SPEED_MAX_RAW), live);
  /* a gap in the calls that the last tick did not foresee is treated like a foreseen one, before the frame is read */
  int32_t mode_prev = ST->mode_class;
  /* ARMED at the end of the previous tick, for the closing frame; read before a gap clears it */
  int32_t armed_prev = armed_bit();
  int32_t gap = 0;
  if (stage_ticks(in)) {
    /* the reset happens on every gap; it is reported (R_CALL_GAP, frames sent now) only if we were in use */
    gap = mode_prev == 1 || ST->armed != 0 || ST->steering != 0;
    seen |= ST->fault != 0;
    gap_reset();
    ST->mode_class = (uint8_t)mode_prev;
  }
  /* Check the state words before anything uses them. A mode_class other than 0 and 1, or mode_class 0 with armed or
   * steering set, fails as well. */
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
    /* Torque frames or none: stock steers. Write nothing outside the state block; follow stock's own slot. */
    reset_loop(theta_ok, theta_a, in->motor_w);
    ST->steering = 0;
    ST->reason = R_NO_REQUEST;
    SET_SLOT_CONSUMED(slot_entry);
    SET_MON(slot_entry);                   /* the slew monitor follows it too */
    /* leaving angle mode while ARMED was 1: one closing frame that shows ARMED = 0 */
    if (armed_prev) stage_telemetry(in, 1);
    tx_restart();
    seen |= ST->fault != 0;
    if (gap_next) gap_reset();
    return seen;
  }
  int32_t inhibit = gap_next || stock_inhibit(in);
  int32_t reason = stage_gate(in, inhibit);
  if (reason == R_STATE_FAULT) {           /* handled like a failed state check */
    state_fault(in->motor_w);
    stage_telemetry(in, 1);
    return seen | (ST->fault != 0);
  }
  if (inhibit) disarm();
  if (gap && reason != R_CAL_INVALID) reason = R_CALL_GAP;
  if (gap) disarm();                       /* a tick that reports CALL_GAP always shows ARMED 0 */
  if (reason != R_STEERING) {
    gate_to_zero(theta_ok, theta_a, reason, in->motor_w);
  } else {
    steer(in, theta_a);
  }
  /* send the frames now if the calls stop, ARMED fell, a fault latched on this tick, or a gap was found */
  int32_t closing = gap_next || (armed_prev && !armed_bit()) || (fault_prev == 0 && ST->fault != 0) || gap;
  stage_telemetry(in, closing);
  seen |= ST->fault != 0;
  if (gap_next) gap_reset();
  return seen;
}

/* ================================================================================================= call gaps === */

/* Will stock call us again on the next tick? The same test as stock's at 0x48AEC: torque on, a fade in progress, or the
 * buzzer flag. */
NOINLINE int32_t path_next_tick(const struct tick_in *in) {
  return in->lk_torque_on == 1 || in->fade_state != 0 || in->buzz != 0;
}

/* Stock is not in its LKAS state 6, the variant is unknown, or stock has a fault: do not steer. */
NOINLINE int32_t stock_inhibit(const struct tick_in *in) {
  int32_t variant = in->variant;
  return in->lk_state != 6 || !(1 <= variant && variant <= 4) || (in->fault_word & FAULT_MASK) != 0;
}

NOINLINE void disarm(void) {
  ST->armed = 0;
  ST->req_mode = 0;
  ST->rej = 0;
}

/* The calls stop or have stopped: forget the run and the frame history. */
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
  ST->tx_restart = CTR_RESTART_FRAMES;   /* the first frame pairs carry counter 0 and page IDENT */
  ST->page_ix = N_PAGES - 1;
}

/* =============================================================================== start and calibration check === */

#if defined(TK_COUNT_V52) || !defined(TC_BAND_A_V52_INIT)
NOINLINE int32_t tk_count(void) {
  int32_t t = ST->tk;
  return ((t ^ ST->tk_cmp) == 0xFF && t <= TC_TRIPS_MAX) ? t : TC_TRIPS_MAX;
}
#else
/* How many TRACK_FAULTs this power cycle has had: 0, 1, or TC_TRIPS_MAX (then we never arm again). tk and tk_cmp are
 * the count and its complement in the last word of the state block, which stage_magic does not clear. A broken pair
 * counts as TC_TRIPS_MAX.
 *
 * The legal pairs are listed on purpose. Written as a comparison and a minimum, GCC 15.2 for SH-2A compiles this
 * function wrongly and drops the test against TC_TRIPS_MAX (checks/smin_gate.py, checks/smin_hazard.c). The pair is
 * read as one 16-bit word: tk at 0x1FC in the high byte, tk_cmp at 0x1FD in the low one. */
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
  /* not the last word (tk, tk_cmp): only the RAM test at power-up clears that one */
  for (int32_t i = 0; i < TK_KEEP_OFF / 4; i++) w[i] = 0;
  if (ST->tk == 0 && ST->tk_cmp == 0) ST->tk_cmp = 0xFF;   /* just powered up: no trips yet */
  ST->magic = STATE_MAGIC;
  ST->last_ctr = 0xFF;
  ST->gl = Q16;
  SET_SLOT_CONSUMED(0);
  ST->mon_cmp = 0xFFFFu;                 /* the complement of mon_slot = 0 */
  ST->cal_state = cal_ok() ? 1 : 2;
  ST->reason = R_NO_REQUEST;
  tx_restart();
}

/* The whole calibration block: magic, version, length, a 16-bit sum of 0, every word in its range, and the rules
 * between words. Runs once, in stage_magic. */
NOINLINE int32_t cal_ok(void) {
  if (CAL_S32(CAL_magic) != (int32_t)CAL_MAGIC || CAL_S32(CAL_version) != CAL_VERSION ||
      CAL_S32(CAL_length) != CAL_LENGTH)
    return 0;
  return (halfword_sum(0, CAL_HALFWORDS) & 0xFFFFu) == 0 && ranges_ok() && cross_ok();
}

/* The rules between calibration words, after ranges_ok has checked each word alone (so the products below are bounded;
 * int64_t where they can pass 2^31). Same rules and order as consts.CROSS_RULES. One broken rule refuses the block. */
NOINLINE int32_t cross_ok(void) {
  int32_t ax[N_SPD];
  for (int32_t i = 0; i < N_SPD; i++) ax[i] = CAL_S32I(CAL_spd_axis, i);
  /* spd_axis_order: starts at 0 and rises */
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
  /* release_bound: ceil(x / rl_release_d) <= RELEASE_BOUND_TICKS: from full output the slot is at 0 in time */
  {
    int32_t x = imin(CAL_S32(CAL_d_max), STOCK_TABLE_MAX);
    int32_t rel = CAL_S32(CAL_rl_release_d);
    int32_t ticks = rel > 0 ? (int32_t)udiv24((uint32_t)(x + rel - 1), (uint32_t)rel) : 0;
    if (ticks > RELEASE_BOUND_TICKS) return 0;
    /* hand_over: when the driver takes over, stock counts up to 375 ticks and then ends lane keeping by itself. Our
     * latch (law_stock_n ticks on stock's own counter) plus the release from full output has to end before that. */
    if (CAL_S32(CAL_law_stock_n) + ticks > HAND_OVER_TICKS) return 0;
  }
  /* ffcap_le_auth: the feed-forward, with kv_sat where kv is used, stays inside the authority table */
  {
    int32_t kv_sat = CAL_S32(CAL_kv_sat);
    for (int32_t i = 0; i < N_SPD; i++) {
      int32_t kvt = CAL_S32I(CAL_kv_q16, i) > 0 ? kv_sat : 0;
      if (CAL_S32I(CAL_ffcap_d, i) + kvt > CAL_S32I(CAL_auth_d, i)) return 0;
    }
  }
  /* taper_le_cap */
  int32_t cap = CAL_S32(CAL_cap_a);
  if (CAL_S32(CAL_taper_zero_a) > cap) return 0;
  /* clamp_le_cap: every word of clamp_row x A_PER_TGT <= cap_a */
  for (int32_t i = 0; i < ROW_LEN; i++)
    if ((int32_t)CAL_U16I(CAL_clamp_row, i) * A_PER_TGT > cap) return 0;
  /* cap_slope: auth_d may not change faster with speed than the output can follow: |dy| x slew x 1024 <= rl_q10 x dx x
   * 32768 on every segment, slew = how fast stock lets the speed word fall or rise */
  {
    int64_t rl = CAL_S32(CAL_rl_q10);
    for (int32_t i = 0; i < N_SPD - 1; i++) {
      int32_t dy = CAL_S32I(CAL_auth_d, i + 1) - CAL_S32I(CAL_auth_d, i);
      int64_t slew = dy > 0 ? SPEED_SLEW_DN_Q15 : SPEED_SLEW_UP_Q15;
      if ((int64_t)iabs(dy, 0x7FFFFFFF) * slew * 1024 > rl * (ax[i + 1] - ax[i]) * 32768) return 0;
    }
  }
  /* auth_at_limit: auth_d >= min(d_max, STOCK_TABLE_MAX) at every knot. spd_axis_fixed: the axis is the one that the
   * tables in the code (TC_BAND_T, TC_STALL_T) are written for. */
  {
    static const int32_t AX[N_SPD] = SPD_AXIS_CODE_INIT;
    int32_t lim = imin(CAL_S32(CAL_d_max), STOCK_TABLE_MAX);
    for (int32_t i = 0; i < N_SPD; i++)
      if (CAL_S32I(CAL_auth_d, i) < lim || ax[i] != AX[i]) return 0;
  }
  return 1;
}

/* Every row of the range table, and the seed_n pair (value and complement). */
NOINLINE int32_t ranges_ok(void) {
  for (int32_t k = 0; k < N_CAL_ROWS; k++)
    if (!row_ok(k)) return 0;
  return (CAL_U16(CAL_seed_n) ^ CAL_U16(CAL_seed_n_cmp)) == 0xFFFFu;
}

/* Are words i0 .. i0 + cnt - 1 of a row in range? cnt >= 1 and inside the row. The row is decoded once, and d_max, the
 * upper limit of the d_max kinds, is checked once. row_words_ok below is the same test as a function of its own. */
static inline __attribute__((always_inline)) int32_t row_words_ok_i(const struct cal_row *r, int32_t i0,
                                                                    int32_t cnt) {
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

/* The sum of halfwords ix .. ix + n - 1 of the calibration block (n >= 0, ix + n <= CAL_HALFWORDS).
 * It loads 32 bits at a time from a 4-aligned address. With S the sum of the words and H the sum of their high halves
 * (mod 2^32), the low halves sum to S - (H << 16) mod 2^32, which is exact since n < 2^17 keeps it below 2^32. An odd
 * ix (only possible with a damaged scrub_ix) takes one halfword first. */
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

/* Keep checking the calibration while it is in use. Each call checks:
 *   1. before use: the rows of IO_WORDS; if live, also STEER_WORDS and, of KNOT_TABLES, the knots around this speed
 *   2. in rotation: the next RANGE_WORDS_PER_CALL words of the range table
 *   3. the sum: the next SCRUB_HALFWORDS halfwords
 * Any failure sets cal_state to 2, which ends the steering until the next start. scrub_v6 does the live part itself and
 * calls this with live = 0. */
NOINLINE void stage_scrub(int32_t v_raw, int32_t live) {
  if (ST->cal_state != 1) return;
  {
    /* two lists, one loop */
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

/* The first i with v_raw < spd_axis[i + 1], else N_SPD - 1. The axis has been checked before. */
NOINLINE int32_t segment(int32_t v_raw) {
  for (int32_t i = 0; i < N_SPD - 1; i++)
    if (v_raw < CAL_S32I(CAL_spd_axis, i + 1)) return i;
  return N_SPD - 1;
}

/* The next SCRUB_HALFWORDS halfwords of the running sum. At the end of the block it has to be 0 mod 2^16. */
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

/* ================================================================================ tick words and state check === */

/* Returns 1 if this call did not follow the previous one by exactly one main loop tick. Three stock clocks have to
 * agree: the 200 ms countdown went down by one, TCNT_1 says TICK_CNT..CALL_DT_MAX counts (4..8 ms) passed, and stock's
 * background CRC of block B moved on by one step. It also returns 1 if stock restarted its fade while we steered. Keeps
 * this call's words for the next call and in->dt for the stale timer. */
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
  int32_t w_crc = !((crc >= CRC_B_STEP && crc - CRC_B_STEP == p_crc) ||
                    (crc == CRC_B_LO && p_crc >= CRC_B_HI - CRC_B_STEP));
  int32_t w_fade = ST->steering == 1 && in->fade_gain < FADE_FULL_GAIN && in->fade_state != 3 && !stock_inhibit(in);
  return w_c50 || w_dt || w_crc || w_fade;
}

/* Are the state words that the output is built from inside the bounds they can have? Catches damaged RAM. Runs through
 * state_ok_v53. */
NOINLINE int32_t state_ok(void) {
  int32_t imax_v = CAL_S32I(CAL_i_max_q16, 0);
  for (int32_t k = 1; k < N_SPD; k++) imax_v = imax(imax_v, CAL_S32I(CAL_i_max_q16, k));
  int32_t f = ST->fault;
  int32_t i = ST->i_q16, r = ST->r_q8, v = ST->v_q8, t = ST->tgt_acc, m = ST->ref_m16, ga = ST->g_auth, gl = ST->gl;
  return (uint16_t)(ST->slot_consumed ^ ST->slot_cmp) == 0xFFFFu &&
         ST->mode_class <= 1 && ST->armed <= 1 && ST->steering <= 1 && ST->law_latched <= 1 && ST->ref_latched <= 1 &&
         (ST->mode_class != 0 || (ST->armed == 0 && ST->steering == 0)) &&
         f < 16 && ((STATE_FAULT_MASK >> f) & 1) &&
         0 <= ga && ga <= Q16 && 0 <= gl && gl <= Q16 &&
         -imax_v <= i && i <= imax_v &&
         -R_Q8_BOUND <= r && r <= R_Q8_BOUND &&
         -RATE_CAP_Q8 <= v && v <= RATE_CAP_Q8 &&
         -TGT_ACC_BOUND <= t && t <= TGT_ACC_BOUND &&
         -REF_M16_BOUND <= m && m <= REF_M16_BOUND &&
         0 <= ST->gh && ST->gh <= Q16 &&
         ST->tc_ctr <= TC_CTR_BOUND && ST->tcf <= 3 && ST->tc_trips <= TC_TRIPS_MAX && ST->dr_ctr <= DR_N &&
         iabs(ST->stall_s, 0x7FFFFFFF) <= CAL_S32(CAL_d_max) && ST->s_fall <= 1;
}

/* A state word is damaged: slot to 0 at once, disarmed, R_STATE_FAULT, and the magic cleared so that the next call
 * starts the state block again. */
NOINLINE void state_fault(int32_t m) {
  reset_loop(0, 0, m);
  ST->steering = 0;
  disarm();
  ST->reason = R_STATE_FAULT;
  write_slot(0, 0);                      /* the slew monitor always lets 0 through */
  ST->magic = 0;
}

/* Time since the last good frame, in TCNT_1 counts (saturating), against stale_ticks x 5000. */
NOINLINE int32_t stale_due(const struct tick_in *in) {
  uint32_t s = ST->stale_cnt;
  uint32_t n = s + (uint32_t)in->dt;
  if (n < s) n = 0xFFFFFFFFu;
  ST->stale_cnt = n;
  return (int64_t)n >= (int64_t)CAL_S32(CAL_stale_ticks) * (int64_t)TICK_CNT;
}

/* ========================================================================================= openpilot's frame === */

/* A new frame, with a good checksum and a new counter. */
NOINLINE int32_t frame_is_good(const struct tick_in *in) {
  return (in->p_rx & P_RX_NEW) != 0 && (in->p_err & (P_ERR_CHECKSUM | P_ERR_CTR_REPEAT)) == 0 &&
         in->p_ctr != ST->last_ctr;
}

/* The frame's 14-bit signed target, 0.1 deg, in A. */
NOINLINE int32_t target_a(int32_t p8, int32_t pa) {
  int32_t t = ((p8 & 3) << 12) | pa;
  if (t & 0x2000) t -= 0x4000;
  return t * A_PER_TGT;
}

/* The first fault stays until a STANDBY frame clears it. */
NOINLINE void latch_fault(int32_t reason) {
  if (ST->fault == 0) ST->fault = (uint8_t)reason;
  ST->armed = 0;
}

/* Openpilot's frame has the shape of stock's torque frame, which is why both can arrive here. In an angle frame the
 * torque word p_req is REQ_ZERO and p_p8 holds MARKER in the high byte, the mode in bits 7-6, zeros in bits 5-2 and the
 * top of the target in bits 1-0; p_pa is the rest of the target. DRIVE steers only after a STANDBY frame has armed
 * it. */
NOINLINE void stage_intake(const struct tick_in *in) {
  ST->since_acc = (uint8_t)imin(ST->since_acc + 1, 255);
  /* The jump budget: how far the next target may be from the last one. It grows by jump_row[v] every tick, up to
   * stale_ticks of them. Without a valid calibration no calibration word enters the arithmetic: no budget, no stale
   * fault (the time still counts), and DRIVE frames are ignored. */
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
    /* A stock torque frame, or no marker: stock steers. Everything resets; DRIVE needs a STANDBY frame first. */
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
    /* STANDBY arms and clears a fault, except after the second TRACK_FAULT of this power cycle: then the fault stays
     * and we never arm again until the EPS has been without power. tc_trips is cleared with the state block, tk_count()
     * is not. */
    int32_t held = ST->tc_trips >= TC_TRIPS_MAX || tk_count() >= TC_TRIPS_MAX;
    ST->fault = (uint8_t)(held ? R_TRACK_FAULT : 0);
    ST->armed = (uint8_t)!held;
    accept(tgt);
    return;
  }
  if (ST->fault || !ST->armed) return;
  if (!cal_live) return;
  if (ST->law_latched) {
    accept(tgt);               /* the driver has the wheel: follow the frames without a jump check */
    return;
  }
  int32_t allow = jump_allow(in->v_raw);
  int32_t step = iabs(tgt - ST->tgt_acc, 0x7FFFFFFF);
  if (step <= allow) {
    accept(tgt);
    ST->jump_credit = allow - step;   /* an accepted step spends its size of the budget */
  } else {
    ST->rej = (uint8_t)(ST->rej + 1);
    if (ST->rej >= CAL_S32(CAL_rej_max)) latch_fault(R_JUMP);
  }
}

/* The budget, but never less than jump_row[v] for each tick since the last accepted frame. */
NOINLINE int32_t jump_allow(int32_t v_raw) {
  int32_t since = imin(ST->since_acc, CAL_S32(CAL_stale_ticks));
  return imax(ST->jump_credit, (int32_t)CAL_U16I(CAL_jump_row, v_raw) * since);
}

/* Take the target. Empties the jump budget; the caller puts back what a DRIVE step has left. */
NOINLINE void accept(int32_t tgt) {
  ST->tgt_acc = tgt;
  ST->rej = 0;
  ST->since_acc = 0;
  ST->jump_credit = 0;
}

/* =============================================================================================== wheel angle === */

/* A slow trim of theta toward the wheel angle sensor. On a quiet tick (55 km/h and more, sensor valid, wheel still, no
 * hand on it, small output) the trim moves toward SAS - theta: time constant 10 s, at most 0.05 deg/s, within +-1 deg.
 * It is applied with a factor that is 0 up to 40 km/h and 1 from 55 km/h on. Returns the applied part in A.
 * (uint32_t)(x + K) <= 2K below is a cheap |x| <= K. */
static inline __attribute__((always_inline)) int32_t stage_trim(const struct tick_in *in, int32_t theta16,
                                                                int32_t sas_ok) {
  int32_t v = in->v_raw;
  int32_t trim = ssat(ST->trim_q16, TRIM_MAX);
  int32_t quiet = v >= TRIM_V_LEARN && sas_ok && (uint32_t)(in->motor_w + TRIM_W) <= 2 * TRIM_W &&
                  (uint32_t)(in->driver_t + TRIM_T) <= 2 * TRIM_T &&
                  (uint32_t)(ST->slot_consumed + TRIM_SLOT) <= 2 * TRIM_SLOT;
  if (quiet)
    trim = ssat(trim + ssat(rtz((ssat(in->sas - theta16, TRIM_MAX >> 16) * Q16 - trim) * TRIM_K_TAU, 16), TRIM_SLEW),
                TRIM_MAX);
  ST->trim_q16 = trim;
  ST->trim_learn = (uint8_t)quiet;
  int32_t app = rtz(sat((v - TRIM_V0) * TRIM_K_RECIP, 0, TRIM_Q15) * rtz(trim, 8), 15);
  ST->trim_app = (int16_t)app;
  return rtz(app * A_PER_M16, 8);
}

/* The wheel's angle. Returns 1 with *theta_a = theta in A, or 0 if there is no reference.
 *
 * theta comes from the motor's relative position M_REL, which is fine but has no zero. While no reference is held, this
 * waits until the absolute motor angle M_ABS and the steering angle sensor SAS agree for latch_ticks ticks with the
 * wheel still, and then sets ref_m16, the zero of M_REL. From then on two monitors compare theta with the sensor and
 * drop the reference when they differ. Units here are 1/16 deg. */
NOINLINE int32_t stage_feedback(const struct tick_in *in, int32_t *theta_a) {
  int32_t m_rel = in->m_rel;
  int32_t m_abs = in->m_abs;
  int32_t sas = in->sas;
  int32_t sas_ok = in->sas_invalid != 1;
  int32_t abs_ok = in->abs_ok_b != 0 && in->abs_ok_w != 0 && in->abs_bad_b != 1;
  int32_t cal_live = ST->cal_state == 1;
  if (!ST->ref_latched && !cal_live) {
    ST->latch_ctr = 0;
    return theta_none();
  }
  if (!ST->ref_latched) {
    /* only ticks with the wheel still count */
    int32_t still = iabs(in->motor_w, 0x7FFFFFFF) <= CAL_S32(CAL_latch_w_max);
    int32_t agree = abs_ok && sas_ok && still && iabs(-m_abs - sas, 0x7FFFFFFF) <= CAL_S32(CAL_latch_tol16);
    int32_t n = agree ? imin(ST->latch_ctr + 1, 255) : 0;
    ST->latch_ctr = (uint8_t)n;
    /* the mean of SAS - (-M_ABS) over the first LATCH_AVG_N agreeing ticks is added to the reference; without it if
     * latch_ticks is smaller */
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
    /* no latch can have stored this value: drop it before it enters arithmetic, without a fault */
    ST->ref_latched = 0;
    ST->latch_ctr = 0;
    return theta_none();
  }
  int32_t theta16 = -(m_rel - ref);
  ST->theta16 = (int16_t)ssat(theta16, S16_SYM);
  int32_t n;
  if (!cal_live) {
    n = ST->mm_ctr;             /* no valid calibration: keep the count */
  } else if (!sas_ok) {
    n = ST->mm_ctr;             /* sensor invalid: keep the count, never reset it */
  } else if (iabs(theta16 - sas, 0x7FFFFFFF) > mm_tol(in)) {
    n = imin(ST->mm_ctr + 1, 255);
  } else {
    n = 0;
  }
  ST->mm_ctr = (uint8_t)n;
  /* The mismatch count above needs a large error. This second count finds a small one that stays: with the wheel still
   * and no hand on it, +1 when theta is more than latch_tol16 + DR_ADD16 from the sensor, else -1. */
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
  /* only the control loop sees the trim; the checks above and the gate use theta16 without it */
  *theta_a = theta16 * A_PER_M16 + stage_trim(in, theta16, sas_ok);
  return 1;
}

/* No reference on this tick: theta 0, and the trim starts from 0 with the next reference. */
NOINLINE int32_t theta_none(void) {
  ST->theta16 = 0;
  ST->trim_q16 = 0;
  ST->trim_app = 0;
  ST->trim_learn = 0;
  return 0;
}

/* The allowed difference between theta and the sensor, 1/16 deg: mm_tol16 plus a part for the wheel's speed. */
NOINLINE int32_t mm_tol(const struct tick_in *in) {
  int32_t w = iabs(in->motor_w, S16_SYM);
  return CAL_S32(CAL_mm_tol16) + rtz(CAL_S32(CAL_mm_kw_q16) * w, 16);
}

/* ============================================================================================= gate and slot === */

/* G is stock's gain word: stock multiplies the slot with it, so a torque of D output units is a slot of D x 1024 / G.
 * Returns 0 if G is out of range. ginv = floor(2^24 / G) is kept between calls and checked with
 * ginv x G <= 2^24 < ginv x G + G. Then the slew rate and the release step are converted to slot units. */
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
  /* Both rates are capped in code too, whatever the calibration says. RL_Q10_MAX is stock's own slew rate, in 1/1024
   * output units per tick; the slot step below is rounded down, so it is never faster than stock's. */
  int32_t rl = CAL_S32(CAL_rl_q10), rel = CAL_S32(CAL_rl_release_d);
  if (rl > RL_Q10_MAX) rl = RL_Q10_MAX;
  if (rel > RL_RELEASE_D_MAX) rel = RL_RELEASE_D_MAX;
  ST->rl_slot = imax(1, (int32_t)(((int64_t)rl * ginv) >> GINV_SHIFT));
  /* the release step is rounded up: at least rl_release_d output units per tick at every G */
  ST->rl_rel_slot = (rel > 0) ? rtz(rel * ginv + ((1 << SLOT_SHIFT) - 1), SLOT_SHIFT) : 0;
  return 1;
}

/* May we steer on this tick? Returns R_STEERING, or the first reason against it. */
NOINLINE int32_t stage_gate(const struct tick_in *in, int32_t inhibit) {
  if (ST->cal_state != 1 || !g_ok(in)) return R_CAL_INVALID;
  int32_t f = ST->fault;
  /* a fault word that no code writes is damaged RAM */
  if (f)
    return (f == R_PROTOCOL || f == R_STALE || f == R_JUMP || f == R_ANGLE_MISMATCH || f == R_SLEW ||
            f == R_TRACK_FAULT) ? f : R_STATE_FAULT;
  if (inhibit) return R_STOCK_INHIBIT;
  if (ST->req_mode != MODE_DRIVE) return R_NO_REQUEST;
  if (!ST->armed) return R_MODE_SWITCH_PENDING;
  if (!ST->ref_latched || in->sas_invalid == 1) return R_ANGLE_INVALID;
  /* a run of steering starts only with |theta - SAS| <= GATE_TOL16 (2.25 deg) */
  if (!ST->steering) {
    if ((uint32_t)(ST->theta16 - in->sas + GATE_TOL16) > (uint32_t)(2 * GATE_TOL16)) return R_ANGLE_INVALID;
  }
  if (in->speed_bad != 0) return R_SPEED_INVALID;   /* stock does not trust the speed; not latched */
  return R_STEERING;
}

/* The control loop as it is before the first tick of steering. Runs on every tick on which we do not steer. */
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
  ST->stall_s = 0;
  ST->s_fall = 0;
  ST->tc_ctr = 0;
  ST->tcf = 0;
  for (int32_t k = 0; k < WOP_NH; k++) ST->wop_h[k] = (int16_t)m;   /* the speed filter starts from this tick's value */
}

/* A tick without steering in angle mode: reset the loop and let the slot fall to 0, at once if G or the calibration is
 * bad. */
NOINLINE void gate_to_zero(int32_t theta_ok, int32_t theta_a, int32_t reason, int32_t m) {
  reset_loop(theta_ok, theta_a, m);
  ST->steering = 0;
  ST->reason = (uint8_t)reason;
  write_slot(reason == R_CAL_INVALID ? 0 : release(), 0);   /* with g = 0 the monitor allows only steps toward 0 */
}

/* The next slot value on the way to 0: rl_rel_slot closer, never past 0, never larger. With rl_rel_slot 0: 0 at
 * once. */
NOINLINE int32_t release(void) {
  int32_t rr = ST->rl_rel_slot;
  int32_t p = ST->slot_consumed;
  if (rr == 0) return 0;
  if (p > rr) return p - rr;
  if (p < -rr) return p + rr;
  return 0;
}

/* Every slot value goes through the slew monitor first (slew_ok -> slew_ok_v6). g is this tick's G while steering, and
 * 0 on every other path, where the slot may only fall to 0. A refused value is never written: R_SLEW latches and 0 is
 * written at once, as stock's own exit after a hard fault does. The release ramp is not used for that, because it is
 * made from words that the monitor does not trust. */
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

/* The slew monitor. p is the slot value of the previous call, from a pair of words that only the monitor uses. It reads
 * no word of the control law and no calibration. It allows 0, a step toward 0 that does not cross it, and one step of
 * stock's slew rate: min(|s - p|, |s|) x G <= MON_LIM. If the pair is broken it allows only 0; if G is outside
 * MON_G_MIN..MON_G_MAX, only 0 and steps toward 0. |s|, |p| <= 2^15 and G <= 4096, so nothing overflows. */
NOINLINE int32_t slew_ok(int32_t s, int32_t g) {
  if (s == 0) return 1;
  int32_t p = ST->mon_slot;
  if ((int16_t)(p ^ ST->mon_cmp) != -1) return 0;
  if (s > 0 ? s <= p : s >= p) return 1;
  if ((uint32_t)(g - MON_G_MIN) > (uint32_t)(MON_G_MAX - MON_G_MIN)) return 0;
  /* min(|s - p|, |s|): here s either grows away from 0 on p's side, then |s - p| is the smaller one, or crosses or
   * leaves 0, then |s| is. In both cases d has the sign of s. */
  int32_t d = ((s > 0) != (p > 0)) ? s : s - p;
  if (s < 0) d = -d;
  return d * g <= MON_LIM;
}

/* ================================================================================================== steering === */

/* A table over speed, linear between the knots of spd_axis. tab is the table's offset in the calibration (CAL_<name>);
 * spd_recip_q16 holds 2^16 / segment width, so no division is needed. The fraction is limited to 0..1, which only
 * matters for a damaged axis. */
NOINLINE int32_t interp(uint32_t tab, int32_t v_raw) {
  for (int32_t i = 0; i < N_SPD - 1; i++) {
    if (v_raw < CAL_S32I(CAL_spd_axis, i + 1)) {
      int32_t y0 = CAL_S32I(tab, i), y1 = CAL_S32I(tab, i + 1);
      int32_t frac = sat((v_raw - CAL_S32I(CAL_spd_axis, i)) * CAL_S32I(CAL_spd_recip_q16, i), 0, Q16);
      return y0 + mul_shr16(y1 - y0, frac);
    }
  }
  return CAL_S32I(tab, N_SPD - 1);
}

/* The same for a table of limits: the result is never above the straight line between the knots and never below the
 * lower knot. It starts from the lower knot and adds the rounded down part of the rise. */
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

/* The authority table auth_d at this speed, in output units. */
NOINLINE int32_t auth_cap(int32_t v_raw) { return interp_floor(CAL_auth_d, v_raw); }

/* The cap on the first part of the feed-forward (stage_ff) at this speed. Always returns 1. */
inline __attribute__((always_inline)) int32_t ff_cap(int32_t v_raw, int32_t *cap) {
  *cap = interp_floor(CAL_ffcap_d, v_raw);
  return 1;
}

/* Is the driver turning the wheel to where the reference is? Yes if the hand's torque is above ast_t and points to the
 * side of the reference, and the wheel is past that reference by at most ast_a(v). The reference may be the shaped one
 * (ra) or this tick's limited target (c_a), and has to be more than AST_DB away from straight ahead. Writes tcf (1 or
 * 0); *dir is the hand's direction (+1 or -1) if yes, else 0. */
static inline __attribute__((always_inline)) int32_t ast_on(int32_t ref, int32_t hd, int32_t theta_a, int32_t aa) {
  int32_t dr = ref > AST_DB ? 1 : (ref < -AST_DB ? -1 : 0);
  return dr == hd && (theta_a - ref) * dr <= aa;
}
static inline __attribute__((always_inline)) int32_t stage_assist(const struct tick_in *in, int32_t theta_a,
                                                                  int32_t ra, int32_t c_a, int32_t *dir) {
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

/* The two tables below are in the code, not in the calibration. interp_floor takes an offset from CAL_ADDR, so TC_TAB
 * gives it the distance from there (the subtraction wraps). */
#if defined(TK_COUNT_V52) && defined(TC_BAND_A_V52_INIT)
#undef TC_BAND_A_INIT
#define TC_BAND_A_INIT TC_BAND_A_V52_INIT
#endif
static const int32_t TC_BAND_T[N_SPD] = TC_BAND_A_INIT, TC_STALL_T[N_SPD] = TC_STALL_A_INIT;
#define TC_TAB(t) ((uint32_t)(t) - (uint32_t)CAL_ADDR)

/* Does the wheel follow the reference? tc_ctr counts the ticks on which it does not and nothing explains it; at tc_n
 * this returns 1 and steer() latches TRACK_FAULT. tw is the side of the error, so x tw makes a value positive when it
 * points from the wheel to the reference: ae is |e|, dtw the output, ht the hand (positive: away from the reference).
 * On each tick the first of these that is true decides:
 *   - The hand pushes away with TC_HOLD_T or more and the output toward the reference. The driver holds the wheel: no
 *     change.
 *   - The error is inside the band, which is wider while a hand explains it: count down.
 *   - Something else explains the error: no change. That is a reduced gain, the lock taper, a helping hand, a wheel
 *     that already moves toward the reference, an output that the feed-forward alone turns away while a hand is on the
 *     wheel, a slew limiter still turning the output round, or an output at its limit at low speed or a large angle.
 *   - Else count up, by TC_KW if the output pushes the wrong way.
 * Nothing overflows: |s| <= 2^15 and G <= 4096. */
static inline __attribute__((always_inline)) int32_t track_check(const struct tick_in *in, int32_t theta_a, int32_t s,
                                                                 int32_t gain, int32_t taper_k) {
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
  /* A hand that pushes away from the reference explains an error of up to twice the band, unless our output pushes away
   * as well. The allowance grows with the hand, from the band at hands_t_on to twice the band at h_lo. */
  int32_t ton = CAL_S32(CAL_hands_t_on), ht = in->driver_t * tw, dd = imax(CAL_S32(CAL_h_lo) - ton, 1);
  int32_t hnd = ht > ton;
  if (ht >= TC_HOLD_T && dtw > 0) {
  } else if (ae <= band || (hnd && dtw >= 0 &&
                            ae <= band + (int32_t)udiv24((uint32_t)(band * imin(ht - ton, dd)), (uint32_t)dd))) {
    if (c > 0) c--;
  } else if (!(gain < Q16 || taper_k < Q16 || (f & 1) || -(int32_t)in->motor_w * tw > TC_W ||
               (hnd && dtw < 0 && dtw >= in->ff * tw * 1024) ||
               (rl == 1 && dtw < 0 && ST->d_pre * tw > 0) ||   /* the slew limiter is still turning the output round */
               (lim && (v_raw <= TC_V0 || theta_a * tw >= interp_floor(TC_TAB(TC_STALL_T), v_raw))))) {
    /* the wrong way counts only beyond what the feed-forward itself pushes away */
    c += (rl == 0 && dtw < -(dlim * 128) && dtw < in->ff * tw * 1024) ? TC_KW : 1;
  }
  ST->tc_ctr = (uint16_t)c;
  return c >= n;
}

/* A tick of steering. */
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
  /* Gain 0 with law_latched: the driver has the wheel, let the slot fall to 0. Gain 0 without it is ordinary steering:
   * stage_output asks for 0 and the slot goes there at the normal rate. */
  if (gain == 0 && ST->law_latched) {
    ST->reason = R_AUTHORITY_ZERO;
    ST->sat_last = 0;
    write_slot(release(), in->g);
    return;
  }
  int32_t s = stage_output(in, d, gain, taper_k, theta_a);
  /* checked before the slot is written; a trip is handled like any other fault, on this tick */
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

/* The target limited to what is allowed at this speed. in->lim is that limit. stage_clamp_v6 is called instead. */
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

/* dlim = min(d_max, stock's own limit word), and whether stock's word is the smaller one. A stock word outside
 * 1..STOCK_TABLE_MAX is replaced by STOCK_TABLE_MAX. Does not run in this image: d_limit_v6 is called instead. */
NOINLINE void d_limit(struct tick_in *in) {
  int32_t d_max = CAL_S32(CAL_d_max);
  int32_t lim = in->stock_lim;
  if (!(1 <= lim && lim <= STOCK_TABLE_MAX)) lim = STOCK_TABLE_MAX;
  in->dlim = imin(d_max, lim);
  in->stock_binds = lim < d_max;
}

/* The reference r follows the target with limited rate and acceleration, and brakes in time before the clamp. r_q8 is
 * in A x 256, v_q8 its change per tick. */
NOINLINE void stage_shaper(const struct tick_in *in, int32_t c_a) {
  int32_t r = ST->r_q8, v_old = ST->v_q8;
  int32_t a = CAL_S32(CAL_shaper_acc_max_q8);
  int32_t e = c_a * Q8 - r;
  int32_t acc = mul_shr16(CAL_S32(CAL_shaper_k1), e) - mul_shr16(CAL_S32(CAL_shaper_k2), v_old);
  acc = ssat(acc, a);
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
  /* The reference crossed zero on this tick, faster than v_freeze: cut the integrator to I_ZC output units. ST->r_q8 is
   * still the old value here, and the product of old and new is negative exactly when they are on opposite sides. */
  int32_t vf = CAL_S32(CAL_v_freeze_q8);
  if ((int64_t)ST->r_q8 * (int64_t)r < 0 && (v > vf || v < -vf))
    ST->i_q16 = ssat(ST->i_q16, I_ZC * Q16);
  ST->r_q8 = r;
  ST->v_q8 = v;
}

/* Less torque near the steering lock: 1 (Q16) far from it, 0 at taper_zero_a. taper_v6 is called instead. */
NOINLINE int32_t taper(int32_t theta_a) {
  int32_t room = CAL_S32(CAL_taper_zero_a) - iabs(theta_a, 0x7FFFFFFF);
  if (room <= 0) return 0;
  return imin(Q16, room * CAL_S32(CAL_taper_slope_q16));
}

/* The taper stops the integrator only while the output pushes further toward the lock. */
NOINLINE int32_t taper_freezes(int32_t taper_k, int32_t d_sat, int32_t theta_a) {
  return taper_k < Q16 && ((d_sat > 0 && theta_a > 0) || (d_sat < 0 && theta_a < 0));
}

/* Is the reference on its way to the wheel, so that the stall term S has to go now? The reference closes at c (A/256
 * per tick) and meets the wheel in |e| x 256 / c ticks; S needs |S| / rl_release_d ticks to go. True if the reference
 * arrives within STALL_LEAD times that. A function of its own so that stage_loop's stack frame does not grow. */
NOINLINE static int32_t stall_closing(int32_t sv, int32_t e, int32_t sg) {
  int32_t c = -sg * ST->v_q8;
  int32_t rr = imax(1, imin(CAL_S32(CAL_rl_release_d), RL_RELEASE_D_MAX));
  return c > 0 && iabs(sv, 0x7FFFFFFF) * c * STALL_LEAD >= iabs(e, 0x7FFFFFFF) * Q8 * rr;
}

/* the weights of the low-pass on the wheel's speed, newest first; they sum to 2^WOP_FIR_SHIFT */
static const int8_t WOP_W[WOP_NH + 1] = WOP_FIR_W_INIT;

/* The control loop. Two loops, one inside the other:
 *   angle error e = r - theta         -> kpo(v), plus the reference's rate   -> wanted wheel speed w_ref
 *   speed error ew = w_ref - w_op     -> kpi(v), plus the integrator         -> demand d
 * then the feed-forward, and the stall term S that adds torque up to the limit while the wheel stands still short of
 * the reference. Writes the integrator, the stall term, d_pre (the demand before its limit) and in->ff. Returns the
 * demand limited to dlim; *taper_k is the lock taper. */
NOINLINE int32_t stage_loop(struct tick_in *in, int32_t theta_a, int32_t c_a, int32_t *taper_k) {
  int32_t v_raw = in->v_raw;
  int32_t r = ST->r_q8, v = ST->v_q8;
  int32_t ra = rtz(r, 8);
  int32_t e = ssat(ra - theta_a, CAL_S32(CAL_e_sat_a));
  /* w_op: the wheel's speed (from the motor speed), low-passed over this tick and the last WOP_NH, rounded */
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
  int32_t w_ref = ssat(mul_shr16(interp(CAL_kpo_q16, v_raw), e) + w_ff, CAL_S32(CAL_w_ref_max));
  int32_t ew = ssat(w_ref - w_op, CAL_S32(CAL_ew_sat));
  int32_t d = mul_shr16(interp(CAL_kpi_q16, v_raw), ew) + i_term;
  /* the feed-forward stays inside this tick's torque limit */
  in->ff = (int16_t)ssat(stage_ff(v_raw), in->dlim);
  d = d + in->ff;
  /* no demand against a hand that turns toward the reference */
  int32_t dr, ast = stage_assist(in, theta_a, ra, c_a, &dr);
  if (ast && (dr > 0 ? d < 0 : d > 0)) d = 0;   /* written this way because GCC emits div0s for (d ^ dr) < 0 */
  int32_t dlim = in->dlim;
  int32_t tk = taper(theta_a);
  *taper_k = tk;
  int32_t t_abs = iabs(in->driver_t, S16_SYM);
  /* the stall term S fills the gap between the demand and the limit: 0 <= sg x S <= dlim - sg x d */
  int32_t sg = e > 0 ? 1 : (e < 0 ? -1 : 0);
  int32_t free_ok = t_abs <= CAL_S32(CAL_t_freeze) && ST->g_auth >= Q16 && ST->gh >= Q16 && !ST->law_latched && !ast &&
                    tk >= Q16;
  int32_t sv = ST->stall_s;
  if (sg == 0 || !free_ok || sv * sg < 0) {
    sv = 0;
  } else {
    int32_t ws = sg > 0 ? CAL_S32(CAL_w_ref_max) : -CAL_S32(CAL_w_ref_max);
    /* a stall: the wheel stands, is far from the reference, and the loop asks for full speed */
    if (iabs(w_op, 0x7FFFFFFF) <= STALL_W && iabs(e, 0x7FFFFFFF) >= STALL_E_A && w_ref == ws &&
        !stall_closing(sv, e, sg)) {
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
  /* The integrator stands still while a hand is on the wheel, our torque is fading in, the reference moves fast, the
   * demand is over its limit in the direction of the error, the lock taper acts, the driver has reduced the gain, a
   * hand helps, or the stall term is on. */
  int32_t sat_out = (d > dlim && e > 0) || (d < -dlim && e < 0);
  int32_t frozen = t_abs > CAL_S32(CAL_t_freeze) || ST->g_auth < Q16 ||
                   iabs(v, 0x7FFFFFFF) > CAL_S32(CAL_v_freeze_q8) ||
                   sat_out || taper_freezes(tk, d_sat, theta_a) || ST->law_latched ||
                   ST->gh < Q16 ||
                   ast ||
                   sv != 0;
  if (sat_out || sv != 0) set_flag(ID_AT_LIMIT);
  int32_t i = ST->i_q16;
  if (!frozen) {
    int32_t step = ssat(mul_shr0(interp(CAL_ki_q16, v_raw), ssat(e, E_INT_SAT)), CAL_S32(CAL_i_step_max_q16));
    /* An integrator that works against an error above I_FAST_E_A unwinds I_FAST times as fast, but stops at zero. The
     * 64-bit products are negative exactly when the two factors have opposite signs. */
    if ((int64_t)i * (int64_t)e < 0 && iabs(e, 0x7FFFFFFF) > I_FAST_E_A) {
      step = step * I_FAST;
      if ((int64_t)i * (int64_t)(i + step) < 0) step = -i;
    }
    i = i + step;
  }
  /* limited on every tick, also while it stands still */
  ST->i_q16 = ssat(i, imin(interp(CAL_i_max_q16, v_raw), dlim * Q16));
  return d_sat;
}

/* The feed-forward: torque from the reference alone, without waiting for an error.
 *   ks(v) x r                     in proportion to the reference angle
 *   kf(v) x sat(rate / knee)      a fixed amount in the direction in which the reference moves
 *   kv(v) x rate                  in proportion to the reference's rate, limited to kv_sat
 * The first two are limited to ffcap_d(v), the whole to auth_d(v). The rate is this tick's, from stage_shaper. */
NOINLINE int32_t stage_ff(int32_t v_raw) {
  int32_t r_a = rtz(ST->r_q8, 8);
  int32_t ff_s = mul_shr16(interp(CAL_ks_q16, v_raw), r_a);
  int32_t frac = ssat(mul_shr8(ST->v_q8, CAL_S32(CAL_ff_knee_recip_q24)), Q16);
  int32_t ff_f = mul_shr16(interp(CAL_kf_d, v_raw), frac);
  int32_t ff = ff_s + ff_f;
  int32_t cap;
  if (ff_cap(v_raw, &cap)) ff = ssat(ff, cap);
  ff = ff + ssat(mul_shr16(interp(CAL_kv_q16, v_raw), ST->v_q8), CAL_S32(CAL_kv_sat));
  return ssat(ff, auth_cap(v_raw));
}

/* Fade our own torque in: g_auth goes from 0 to 1 (Q16) in steps of auth_step_q16. If stock is still in its own fade-in
 * (state 1) it is completed at once, and fade_entry corrects slot_consumed for it. */
NOINLINE void stage_authority(const struct tick_in *in) {
  ST->g_auth = imin(Q16, ST->g_auth + CAL_S32(CAL_auth_step_q16));
  if (in->fade_state == 1) {
    int32_t gain_in = in->fade_gain;
    RAM_S32(FADE_INTEG) = FADE_FULL_INTEG;
    RAM_S16(FADE_GAIN) = FADE_FULL_GAIN;
    if (gain_in < FADE_FULL_GAIN) fade_entry(imax(0, gain_in));
  }
}

/* Stock's fade was not complete, so what it delivered was slot x gain / 1024. The rate limit has to start from that
 * value, or completing the fade would make a step. */
NOINLINE void fade_entry(int32_t gain_in) {
  int32_t sc = ST->slot_consumed;
  int32_t m = (iabs(sc, 0x7FFFFFFF) * gain_in) >> 10;
  SET_SLOT_CONSUMED(sc >= 0 ? m : -m);
}

/* The driver's override. Returns the output gain, min(g_auth, gl, gh).
 *
 *   Hand-over (gl): when stock's own override counter reaches law_stock_n, law_latched sets and the gain is 0. It ends
 *     after law_release_n ticks in a row with the hand below law_toff, or with the hand helping; then gl rises again.
 *   Scaling H (gh): a hand above h_lo against a demand above h_dmin, for more than h_n ticks in a row, reduces the gain
 *     at once, by h_k_q16 per count of torque. It comes back by h_up_q16 per tick.
 * hands is what the telemetry shows: 3 while handed over, else 0. */
NOINLINE int32_t stage_law(const struct tick_in *in) {
  int32_t tm = in->driver_t;
  int32_t t = iabs(tm, S16_SYM);
  if (!ST->law_latched) {
    if ((int32_t)in->stock_ovr >= CAL_S32(CAL_law_stock_n)) {
      ST->law_latched = 1;
      ST->off_ctr = 0;
    }
  } else {
    /* a helping hand counts like no hand, once the slot is 0 or on the hand's side */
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
    ST->i_q16 = 0;
    ST->rej = 0;
    ST->since_acc = 0;
    ST->jump_credit = 0;
    return 0;
  }
  int32_t gl = imin(Q16, ST->gl + CAL_S32(CAL_law_up_q16));
  ST->gl = gl;
  int32_t d = ST->d_pre;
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

/* From the demand to the slot: the gain, the lock taper if the torque points toward the lock, the limit dlim, the
 * conversion to slot units, then the slew limit around the last slot value. mul_shr14 -> mul_shr14_env adds the angle
 * envelope. */
NOINLINE int32_t stage_output(const struct tick_in *in, int32_t d, int32_t gain, int32_t taper_k, int32_t theta_a) {
  int32_t x = mul_shr16(d, gain);
  if ((x > 0 && theta_a > 0) || (x < 0 && theta_a < 0)) x = mul_shr16(x, taper_k);
  x = ssat(x, in->dlim);
  /* stock's sign is the opposite of ours: slot = -D x 1024 / G */
  int32_t s_req = ssat(-mul_shr14(x, ST->ginv), S16_SYM);
  int32_t sp_ = ST->slot_consumed, rl_ = ST->rl_slot;
  int32_t s = sat(s_req, sp_ - rl_, sp_ + rl_);
  /* The slot may fall faster than the slew limit, by up to rl_rel_slot per tick, but not past the request or past 0.
   * This holds while the driver's hand reduces the gain, while a helping hand has the slot against it, and after a
   * stall until the slot has caught up with the request. */
  int32_t tm = in->driver_t;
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

/* ================================================================================================= telemetry === */

/* Build both feedback frames every TX_FAST_PERIOD ticks; tx_send sends them. force builds them now and restarts the
 * period. While tx_restart counts down, the pair carries counter 0 and the slow frame is page IDENT; after that the
 * pages follow page_seq from its start. */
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

/* The frame counter: 1..15 in a circle. 0 is only used on the restart frames. */
NOINLINE int32_t next_ctr(int32_t which) {
  (void)which;
  int32_t c = ST->ctr_fast;
  c = (c >= 15) ? 1 : c + 1;
  ST->ctr_fast = (uint8_t)c;
  return c;
}

/* The ARMED flag of the feedback frames. */
NOINLINE int32_t armed_bit(void) {
  return ST->armed == 1 && ST->fault == 0 && (ST->req_mode == MODE_STANDBY || ST->req_mode == MODE_DRIVE) &&
         ST->reason != R_CAL_INVALID;
}

/* The fast frame, 0x219:
 *   bytes 0-1  THETA, s16, 1/16 deg, with the trim
 *   bytes 2-3  REF, s16, 0.1 deg
 *   bytes 4-5  RATE, s12, wheel speed / 4; low 4 bits: RUNNING, REF_LATCHED, ARMED, FAULT
 *   byte 6     reason code << 4 | counter
 *   byte 7     checksum */
NOINLINE void frame_fast(const struct tick_in *in, int32_t ctr) {
  volatile uint8_t *b = ST->tx_fast;
  int32_t theta = ssat(ST->theta16 + rtz(ST->trim_app, 8), S16_SYM);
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

/* The slow frame, 0x6B3:
 *   byte 0     layout version << 4 | counter
 *   byte 1     page << 5 | flags (ID_*)
 *   bytes 2-3  the slot, s16, stock's sign
 *   bytes 4-6  depend on the page
 *   byte 7     checksum
 * frame_slow_v53 calls this and then changes some page bytes. */
NOINLINE void frame_slow(const struct tick_in *in, int32_t ctr, int32_t page) {
  volatile uint8_t *b = ST->tx_slow;
  int32_t flags = ST->id_flags;
  int32_t slot = ST->slot_last;
  b[0] = (uint8_t)((LAYOUT_VERSION << 4) | ctr);
  b[1] = (uint8_t)((page << 5) | (flags & ID_BYTE1_MASK));
  b[2] = (uint8_t)(slot >> 8);
  b[3] = (uint8_t)slot;
  if (page == PAGE_IDENT) {                /* frame_slow_v53 replaces BUILD_ID by BUILD_ID_V6 */
    int32_t cid = CAL_S32(CAL_cal_id) & 0xFFFF;
    b[4] = BUILD_ID;
    b[5] = (uint8_t)(cid >> 8);
    b[6] = (uint8_t)cid;
  } else if (page == PAGE_LAW) {
    /* the output gain; hand-over flag and how often engage_seed.c has acted; the hand's torque, 0.1 Nm */
    int32_t drv = sat(rtz(-(int32_t)in->driver_t * 10, 8), -127, 127);
    int32_t auth = imin(255, imin(imin(ST->g_auth, ST->gl), ST->gh) >> 8);
    b[4] = (uint8_t)auth;
    b[5] = (uint8_t)((ST->law_latched << 7) |
                     ((in->seed_magic == SEED_MAGIC && (uint16_t)(in->seed_count ^ in->seed_count_cmp) == 0xFFFFu)
                          ? (in->seed_count & 0x7F) : 0));
    b[6] = (uint8_t)drv;
  } else if (page == PAGE_LOOP) {
    /* integrator and demand, 12 bits each */
    int32_t i12 = ssat(rtz(ST->i_q16, 16), 2047);
    int32_t d12 = ssat(ST->d_pre, 2047);
    uint32_t w = ((uint32_t)(i12 & 0xFFF) << 12) | (uint32_t)(d12 & 0xFFF);
    b[4] = (uint8_t)(w >> 16);
    b[5] = (uint8_t)(w >> 8);
    b[6] = (uint8_t)w;
  } else if (page == PAGE_MOTOR) {         /* stock's motor command */
    int32_t m = in->motor_cmd;
    b[4] = (uint8_t)(m >> 8);
    b[5] = (uint8_t)m;
    /* byte 6: bit 0 SHAPER_CLAMP, bits 2:1 HANDS (0 or 3), bit 3 DRV_OPPOSE, bit 6 ASSIST; bits 4, 5 and 7 are added by
     * frame_slow_v53. DRV_OPPOSE: the hand has been against the demand for more than h_n ticks (stage_law). */
    int32_t h = ST->hands, f = ST->tcf;
    int32_t run = ST->steering && !ST->law_latched;
    if (run && (int32_t)ST->h_ctr > CAL_S32(CAL_h_n)) h |= 4;
    if (run && (f & 1)) h |= 32;
    b[6] = (uint8_t)(((flags & ID_SHAPER_CLAMP) ? 1 : 0) | (h << 1));
  } else if (page == PAGE_TRIM) {
    /* the trim, s16, 1/4096 deg; byte 6 bit 0: learning on this tick */
    int32_t t = ssat(rtz(ST->trim_q16, 8), TRIM_MAX >> 8);
    b[4] = (uint8_t)(t >> 8);
    b[5] = (uint8_t)t;
    b[6] = (uint8_t)(ST->trim_learn & 1);
  } else {
    /* bit 23: stock does not trust the speed; bit 22: it uses its substitute; bits 19-10: the speed stock slews to;
     * bits 9-0: the speed used here. Both 0..600, 0.5 km/h. */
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
