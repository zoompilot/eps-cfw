"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

WP6 negative controls: each is the real cave.c with one deliberate error, patched into a COPY of the sources in the
build directory (build.sh neg_<name>). The release sources are never edited. Each mirrors a spec negative control
($EPS_SPEC_DIR/negative_controls.py, named in CONTROLS[...][0]) where one exists, so ticks.py can also show the mutant build
equals that Python class tick for tick (the mutation is the one intended), while differing from the spec.

usage: apply.py neg_<name> SRC_DIR     |     apply.py --list [--rev25]

Revision 2.5: an edit is (old, new) on cave.c or (file, old, new) on another source (seed.c, tramp_seed.S). A class
"seed:NAME" names the seed-side reference (ticks.py / seed_unit.py --seed-ref NAME), not a main-side --ref class.
"""
import os
import sys

# name: (spec class or None, [(old, new), ...]); every old string must occur exactly once in cave.c
CONTROLS = {
  "neg_floor_shift": ("FloorShift", [
    ("int32_t s_req = ssat(-mul_shr14(x, ST->ginv), S16_SYM);",
     "int32_t s_req = ssat(-((x * ST->ginv) >> SLOT_SHIFT), S16_SYM);"),
    # FloorShift also saturates to d_max instead of d_lim
    ("  x = ssat(x, in->dlim);\n  /* Native sign", "  x = ssat(x, CAL_S32(CAL_d_max));\n  (void)in;\n  /* Native sign"),
    # and, like the spec class, does not raise the RL flag
    ("  if (s != s_req) set_flag(ID_RL_ACTIVE);\n  return s;", "  return s;"),
  ]),
  "neg_no_rate_limit": ("NoRateLimit", [
    ("NOINLINE int32_t stage_output(const struct tick_in *in, int32_t d, int32_t gain, int32_t taper_k, int32_t theta_a) {\n",
     "NOINLINE int32_t stage_output(const struct tick_in *in, int32_t d, int32_t gain, int32_t taper_k, int32_t theta_a) {\n"
     "  ST->rl_slot = 1 << 20;\n"),
  ]),
  "neg_sign_flip": ("SignFlip", [
    ("  int32_t x = mul_shr16(d, gain);", "  int32_t x = mul_shr16(-d, gain);"),
  ]),
  "neg_ff_sign_wrong": ("FFSignWrong", [
    ("  return ff;\n}", "  return -ff;\n}"),
  ]),
  "neg_ff_outside_gain": ("FFOutsideGain", [
    ("NOINLINE int32_t stage_ff(int32_t v_raw) {", "static int32_t stage_ff_real(int32_t v_raw);\n"
     "NOINLINE int32_t stage_ff(int32_t v_raw) { (void)v_raw; return 0; }\n"
     "NOINLINE static int32_t stage_ff_real(int32_t v_raw) {"),
    ("  int32_t x = mul_shr16(d, gain);", "  int32_t x = mul_shr16(d, gain) + stage_ff_real(in->v_raw);"),
  ]),
  "neg_release_round_down": ("ReleaseRoundDown", [
    ("  ST->rl_rel_slot = (rel > 0) ? rtz(rel * ginv + ((1 << SLOT_SHIFT) - 1), SLOT_SHIFT) : 0;",
     "  ST->rl_rel_slot = (rel > 0) ? imax(1, mul_shr14(rel, ginv)) : 0;"),
  ]),
  "neg_reset_on_invalid_sas": ("ResetOnInvalidSAS", [
    ("    n = ST->mm_ctr;             /* revision 2 (11c)", "    n = 0;             /* revision 2 (11c)"),
  ]),
  "neg_mm_rate_ignored": ("MmRateIgnored", [
    ("  return CAL_S32(CAL_mm_tol16) + rtz(CAL_S32(CAL_mm_kw_q16) * w, 16) + rtz(CAL_S32(CAL_mm_kt_q16) * t, 16);",
     "  (void)w; (void)t;\n  return CAL_S32(CAL_mm_tol16);"),
  ]),
  "neg_stock_clip_ignored": ("StockClipIgnored", [
    ("  in->dlim = imin(d_max, lim);\n  in->stock_binds = lim < d_max;", "  in->dlim = d_max;\n  in->stock_binds = 0;"),
  ]),
  "neg_shaper_hard_stop": ("ShaperHardStop", [
    ("  if (v != 0) {\n    int32_t sg", "  if (0) {\n    int32_t sg"),
    ("  if (at_clamp || r == lim8 || r == -lim8) set_flag(ID_SHAPER_CLAMP);\n", "  (void)at_clamp;\n"),
  ]),
  "neg_imax_ignored": ("IMaxTableIgnored", [
    ("  ST->i_q16 = ssat(i, interp(CAL_i_max_q16, v_raw));",
     "  int32_t im = CAL_S32I(CAL_i_max_q16, 0);\n  for (int32_t k = 1; k < N_SPD; k++) im = imax(im, CAL_S32I(CAL_i_max_q16, k));\n"
     "  ST->i_q16 = ssat(i, im);"),
  ]),
  "neg_gap_flag_missing": ("GapFlagMissing", [
    ("  ST->tx_c3 = 0;\n  ST->tx_restart = CTR_RESTART_FRAMES;", "  ST->tx_c3 = 0;\n  if (0) ST->tx_restart = CTR_RESTART_FRAMES;"),
    ("  ST->page_ix = N_PAGES - 1;\n}", "  if (0) ST->page_ix = N_PAGES - 1;\n}"),
  ]),
  "neg_armed_stuck": ("ArmedStuck", [
    ("NOINLINE int32_t armed_bit(void) {\n  return", "NOINLINE int32_t armed_bit(void) {\n  return 1;\n  return"),
  ]),
  # revision 2.2 spec classes
  "neg_rate_table_ignored": ("RateTableIgnored", [
    ("imin(CAL_S32(CAL_shaper_rate_max_q8), (int32_t)CAL_U16I(CAL_rate_row, in->v_raw))", "CAL_S32(CAL_shaper_rate_max_q8)"),
  ]),
  "neg_taper_freeze_never": ("TaperFreezeNever", [
    ("  return taper_k < Q16 && ((d_sat > 0 && theta_a > 0) || (d_sat < 0 && theta_a < 0));",
     "  (void)taper_k; (void)d_sat; (void)theta_a;\n  return 0;"),
  ]),
  "neg_taper_freeze_either_way": ("TaperFreezeEitherWay", [
    ("  return taper_k < Q16 && ((d_sat > 0 && theta_a > 0) || (d_sat < 0 && theta_a < 0));",
     "  (void)d_sat; (void)theta_a;\n  return taper_k < Q16;"),
  ]),
  "neg_jump_budget_never_spent": ("JumpBudgetNeverSpent", [
    ("  return imax(ST->jump_credit, (int32_t)CAL_U16I(CAL_jump_row, v_raw) * since);",
     "  (void)since;\n  return (int32_t)CAL_U16I(CAL_jump_row, v_raw) * CAL_S32(CAL_stale_ticks);"),
  ]),
  "neg_jump_per_tick_only": ("JumpPerTickOnly", [
    ("  return imax(ST->jump_credit, (int32_t)CAL_U16I(CAL_jump_row, v_raw) * since);",
     "  return (int32_t)CAL_U16I(CAL_jump_row, v_raw) * since;"),
  ]),
  "neg_speed_flag_ignored": ("SpeedFlagIgnored", [
    ("  if (in->speed_bad != 0) return R_SPEED_INVALID;", "  if (0) return R_SPEED_INVALID;"),
  ]),
  "neg_single_zero_restart": ("SingleZeroRestart", [
    ("  ST->tx_restart = CTR_RESTART_FRAMES;", "  ST->tx_restart = 1;"),
  ]),
  # revision 2.3 spec classes
  "neg_auth_cap_ignored": ("AuthCapIgnored", [
    ("NOINLINE int32_t auth_cap(int32_t v_raw) { return interp_floor(CAL_auth_d, v_raw); }",
     "NOINLINE int32_t auth_cap(int32_t v_raw) { (void)v_raw; return 1 << 30; }"),
  ]),
  "neg_auth_rounds_up": ("AuthRoundsUp", [
    ("NOINLINE int32_t auth_cap(int32_t v_raw) { return interp_floor(CAL_auth_d, v_raw); }",
     "NOINLINE int32_t auth_cap(int32_t v_raw) { return interp(CAL_auth_d, v_raw); }"),
  ]),
  "neg_auth_after_rate_limit": ("AuthAfterRateLimit", [
    ("  int32_t a = auth_cap(in->v_raw);\n  in->auth_binds", "  int32_t a = 1 << 30;\n  in->auth_binds"),
    ("  if (s != s_req) set_flag(ID_RL_ACTIVE);\n  return s;",
     "  if (s != s_req) set_flag(ID_RL_ACTIVE);\n  s = ssat(s, mul_shr14(auth_cap(in->v_raw), ST->ginv));\n  return s;"),
  ]),
  "neg_auth_outside_anti_windup": ("AuthOutsideAntiWindup", [
    ("  int32_t a = auth_cap(in->v_raw);\n  in->auth_binds", "  int32_t a = 1 << 30;\n  in->auth_binds"),
    ("  x = ssat(x, in->dlim);\n  /* Native sign", "  x = ssat(x, imin(in->dlim, auth_cap(in->v_raw)));\n  /* Native sign"),
  ]),
  "neg_auth_clip_as_stock": ("AuthClipAsStock", [
    ("    if (in->auth_binds) set_flag(ID_AUTH_CLIP);", "    if (in->auth_binds) set_flag(ID_STOCK_CLIP);"),
  ]),
  "neg_ffcap_ignored": ("FFCapIgnored", [
    ("  if (ff_cap(v_raw, &cap)) ff = ssat(ff, cap);", "  (void)cap;"),
  ]),
  "neg_ffcap_on_total": ("FFCapOnTotal", [
    ("  if (ff_cap(v_raw, &cap)) ff = ssat(ff, cap);", "  (void)cap;"),
    ("  int32_t d_sat = ssat(d, in->dlim);",
     "  int32_t dl = in->dlim, fcap;\n  if (ff_cap(v_raw, &fcap)) dl = imin(dl, fcap);\n  int32_t d_sat = ssat(d, dl);"),
  ]),
  "neg_shaper_clamp_in_byte1": ("ShaperClampInByte1", [
    ("  b[1] = (uint8_t)((page << 5) | (flags & ID_BYTE1_MASK));",
     "  b[1] = (uint8_t)((page << 5) | (flags & ID_BYTE1_MASK & ~ID_AUTH_CLIP) | ((flags & ID_SHAPER_CLAMP) ? ID_AUTH_CLIP : 0));"),
    ("    b[6] = (flags & ID_SHAPER_CLAMP) ? 1 : 0;", "    b[6] = 0;"),
  ]),
  # revision 2.4 spec classes
  "neg_gap_detector_off": ("GapDetectorOff", [
    ("  return w_c50 || w_dt || w_crc || w_fade;", "  (void)w_c50; (void)w_dt; (void)w_crc; (void)w_fade;\n  return 0;"),
  ]),
  "neg_counter_off": ("CounterOff", [("  return w_c50 || w_dt || w_crc || w_fade;", "  (void)w_c50;\n  return w_dt || w_crc || w_fade;")]),
  "neg_timer_off": ("TimerOff", [("  return w_c50 || w_dt || w_crc || w_fade;", "  (void)w_dt;\n  return w_c50 || w_crc || w_fade;")]),
  "neg_crc_witness_off": ("CrcWitnessOff", [("  return w_c50 || w_dt || w_crc || w_fade;", "  (void)w_crc;\n  return w_c50 || w_dt || w_fade;")]),
  "neg_fade_witness_off": ("FadeWitnessOff", [("  return w_c50 || w_dt || w_crc || w_fade;", "  (void)w_fade;\n  return w_c50 || w_dt || w_crc;")]),
  "neg_gap_keeps_armed": ("GapKeepsArmed", [
    ("NOINLINE void gap_reset(void) {\n  disarm();", "NOINLINE void gap_reset(void) {\n  return;\n  disarm();"),
  ]),
  "neg_stale_in_calls": ("StaleInCalls", [
    ("NOINLINE int32_t stale_due(const struct tick_in *in) {\n",
     "NOINLINE int32_t stale_due(const struct tick_in *in) {\n  (void)in;\n"
     "  return ST->since_good >= CAL_S32(CAL_stale_ticks);\n"),
  ]),
  "neg_fade_force_no_ref": ("FadeForceNoRef", [
    ("NOINLINE void fade_entry(int32_t gain_in) {\n", "NOINLINE void fade_entry(int32_t gain_in) {\n  return;\n"),
  ]),
  "neg_fade_entry_zero": ("FadeEntryZero", [
    ("  SET_SLOT_CONSUMED(sc >= 0 ? m : -m);", "  (void)m;\n  SET_SLOT_CONSUMED(0);"),
  ]),
  # revision 2.5 ports: stage_scrub(v_raw, mode_prev) is split into before-use words, the rotation and the sum
  # (2.5.1 renamed the second parameter mode_prev -> live; the patterns key on neither)
  "neg_no_scrub": ("NoScrub", [
    # 2.5.2 re-expressed (the body was rewritten): an early return keyed on the signature
    ("NOINLINE void stage_scrub(int32_t v_raw, int32_t live) {\n",
     "NOINLINE void stage_scrub(int32_t v_raw, int32_t live) {\n"
     "  (void)v_raw; (void)live;\n  if (ST->magic) return;                    /* control: no scrub at all */\n"),
  ]),
  "neg_scrub_sum_only": ("ScrubSumOnly", [     # every per-word check inside stage_scrub passes; index checks and sum kept
    # 2.5.2 re-expressed: stage_scrub checks words with row_words_ok_i / row_words_ok, not row_ok / word_ok
    ("NOINLINE void stage_scrub(int32_t v_raw, int32_t ",
     "#define row_words_ok_i(r, i, c) ((void)(r), (void)(i), (void)(c), 1)\n"
     "#define row_words_ok(k, i, c) ((void)(k), (void)(i), (void)(c), 1)\n"
     "NOINLINE void stage_scrub(int32_t v_raw, int32_t "),
    ("/* AngleRef.segment: the first i", "#undef row_words_ok_i\n#undef row_words_ok\n/* AngleRef.segment: the first i"),
  ]),
  "neg_no_range_check": ("NoRangeCheck", [     # no range check anywhere: init (ranges_ok) and per word (word_ok)
    ("NOINLINE int32_t ranges_ok(void) {\n", "NOINLINE int32_t ranges_ok(void) {\n  return 1;\n"),
    ("NOINLINE int32_t word_ok(int32_t k, int32_t i) {\n",
     "NOINLINE int32_t word_ok(int32_t k, int32_t i) {\n  (void)k; (void)i;\n  return 1;\n"),
    # 2.5.2: the scrub's per-word checks moved to row_words_ok_i / row_words_ok (word_ok is now unit-test only)
    ("int32_t row_words_ok_i(const struct cal_row *r, int32_t i0, int32_t cnt) {\n",
     "int32_t row_words_ok_i(const struct cal_row *r, int32_t i0, int32_t cnt) {\n"
     "  if (r) return 1;                         /* control */\n"),
    ("static int32_t row_words_ok(int32_t k, int32_t i0, int32_t cnt) {\n",
     "static int32_t row_words_ok(int32_t k, int32_t i0, int32_t cnt) {\n  if (k >= 0) return 1;                     /* control */\n"),
  ]),
  "neg_no_state_check": ("NoStateCheck", [
    ("NOINLINE int32_t state_ok(void) {\n", "NOINLINE int32_t state_ok(void) {\n  return 1;\n"),
  ]),
  "neg_state_fault_no_reinit": ("StateFaultNoReinit", [
    ("  ST->magic = 0;\n}", "  ST->magic = 0;\n  ST->magic = STATE_MAGIC;\n}"),
  ]),
  # revision 2.4, no spec class: port slips
  "neg_slot_cmp_stock_path": (None, [          # the stock-mode copy of slot_consumed without its complement
    ("    SET_SLOT_CONSUMED(slot_entry);", "    ST->slot_consumed = (int16_t)slot_entry;"),
  ]),
  "neg_crc_wrap_2048_only": (None, [           # the wrap accepted only from 0x1FFE0 (period 2048), not 0x1FFC0
    ("(crc == CRC_B_LO && p_crc >= CRC_B_HI - CRC_B_STEP)", "(crc == CRC_B_LO && p_crc >= CRC_B_HI)"),
  ]),
  "neg_scrub_no_index_check": (None, [         # a flipped scrub_ix outside the block is summed instead of refused
    ("  if (ix >= CAL_HALFWORDS) {\n    ST->cal_state = 2;\n    return;\n  }\n", ""),
  ]),
  "neg_range_imax_rel": (None, [               # i_max_q16 bounded by d_max instead of d_max << 16
    ("      span = ((uint32_t)d_max << (kind == ROW_DMAX16 ? 16 : 0)) - (uint32_t)r->lo;",
     "      span = (uint32_t)d_max - (uint32_t)r->lo;"),
    # 2.5.2: the same in row_words_ok_i and row_words_ok (the scrub's and ranges_ok's checks)
    ("  span = ((uint32_t)d_max << (kind == ROW_DMAX16 ? 16 : 0)) - lo;\n  const volatile uint32_t *p = (const volatile "
     "uint32_t *)(CAL_ADDR + off) + i0;\n  do {", "  span = (uint32_t)d_max - lo;\n  const volatile uint32_t *p = "
     "(const volatile uint32_t *)(CAL_ADDR + off) + i0;\n  do {"),
    ("    span = ((uint32_t)d_max << (kind == ROW_DMAX16 ? 16 : 0)) - lo;\n", "    span = (uint32_t)d_max - lo;\n"),
  ]),
  "neg_interp_no_sat": (None, [                # the 2.4 fraction saturation dropped from interp (a no-op on valid axes)
    ("      int32_t frac = sat((v_raw - CAL_S32I(CAL_spd_axis, i)) * CAL_S32I(CAL_spd_recip_q16, i), 0, Q16);",
     "      int32_t frac = (v_raw - CAL_S32I(CAL_spd_axis, i)) * CAL_S32I(CAL_spd_recip_q16, i);"),
  ]),
  "neg_stale_cnt_kept_on_frame": (None, [      # a good frame does not restart the wall clock
    ("  ST->last_ctr = (uint8_t)ctr;\n  ST->since_good = 0;\n  ST->stale_cnt = 0;",
     "  ST->last_ctr = (uint8_t)ctr;\n  ST->since_good = 0;"),
  ]),
  "neg_gap_not_reported": (None, [             # the gap is reset but reported as whatever the gate said
    ("  if (gap && reason != R_CAL_INVALID) reason = R_CALL_GAP;\n", ""),
  ]),
  # ---- revision 2.5, main cave (spec negative_controls.py classes; NoGapDisarm25 and PermitAlways are neg/refs25.py
  # classes: the spec has the first only as the tests/rev24compat.py "gaparm" switch and the second only as the
  # tests/test_seed_controls.py patch "permit_always") ----
  "neg_no_before_use25": ("NoBeforeUse25", [   # before-use lists empty; the segment's spd_recip check stays (as the spec)
    # two edits that leave the gate line itself alone (spec 2.5.1 may change "if (mode_prev == 1)" in stage_scrub)
    # 2.5.2 re-expressed: io and steer rows are one two-pass loop over row_words_ok_i, the knots row_words_ok
    ("        if (!row_words_ok_i(r, 0, r->n)) goto bad;\n", "        (void)r;                                /* control */\n"),
    ("    for (int32_t k = 0; k < N_KNOT_ROWS; k++)\n      if (!row_words_ok(knot_rows[k], seg, last ? 1 : 2)) goto bad;\n",
     "    (void)knot_rows;                         /* control */\n"),
  ]),
  "neg_no_cal_total25": ("NoCalTotal25", [      # intake and feedback use the calibration whatever cal_state (2.4)
    ("  int32_t cal_live = ST->cal_state == 1;\n  int32_t stale = 0;", "  int32_t cal_live = 1;\n  int32_t stale = 0;"),
    ("  int32_t cal_live = ST->cal_state == 1;\n  if (!ST->ref_latched && !cal_live)",
     "  int32_t cal_live = 1;\n  if (!ST->ref_latched && !cal_live)"),
  ]),
  "neg_no_gap_disarm": ("NoGapDisarm", [        # spec class NoGapDisarm: no disarm at all, no reset before a predicted gap
    ("NOINLINE int32_t path_next_tick(const struct tick_in *in) {\n",
     "NOINLINE int32_t path_next_tick(const struct tick_in *in) {\n  (void)in;\n  return 1;\n"),
    ("NOINLINE void disarm(void) {\n", "NOINLINE void disarm(void) {\n  return;\n"),
  ]),
  "neg_no_gap_disarm25": ("NoGapDisarm25", [    # only the 2.5 gap_disarm dropped (2.4 behaviour: ARMED may show on 12)
    ("  if (gap) disarm();                       /* revision 2.5 gap_disarm", "  /* dropped: revision 2.5 gap_disarm"),
  ]),
  "neg_permit_always": ("PermitAlways", [       # permit whenever the magic is set (test_seed_controls "permit_always")
    ("  int32_t p = (ST->magic == STATE_MAGIC && ST->cal_state == 1 && !fault_seen && ST->fault == 0 &&\n"
     "               ST->ref_latched == 1 && r != R_CAL_INVALID && r != R_STATE_FAULT) ? SEED_PERMIT_YES : 0;",
     "  (void)fault_seen; (void)r;\n  int32_t p = (ST->magic == STATE_MAGIC) ? SEED_PERMIT_YES : 0;"),
  ]),
  # ---- revision 2.5.1 (spec negative_controls.py classes for D1, F1, D2, D3) ----
  "neg_state_check_only_after_mode1": ("StateCheckOnlyAfterMode1", [   # the 2.5 gate: live only on mode_class == 1
    ("  int32_t live = ST->mode_class != 0 || ST->armed != 0 || ST->steering != 0;",
     "  int32_t live = ST->mode_class == 1;"),
  ]),
  "neg_state_gate_mode_only": ("StateGateModeOnly", [   # the first 2.5.1 gate: mode_class only, no armed/steering
    ("  int32_t live = ST->mode_class != 0 || ST->armed != 0 || ST->steering != 0;",
     "  int32_t live = ST->mode_class != 0;"),
  ]),
  "neg_no_ref_bound_at_use": ("NoRefBoundAtUse", [   # ref_m16 enters arithmetic unbounded (spec: the theta and return)
    ("  if (ref < -REF_M16_BOUND || ref > REF_M16_BOUND) {\n",
     "  if (ref < -REF_M16_BOUND || ref > REF_M16_BOUND) {\n"
     "    int32_t th = -(m_rel - ref);           /* control: no bound */\n"
     "    ST->theta16 = (int16_t)ssat(th, S16_SYM);\n    *theta_a = th * A_PER_M16;\n    return 1;\n"),
  ]),
  "neg_raw_fault_reason": ("RawFaultReason", [   # the fault word returned as the reason whatever its value
    ("  if (f) return (f == R_PROTOCOL || f == R_STALE || f == R_JUMP || f == R_ANGLE_MISMATCH) ? f : R_STATE_FAULT;",
     "  if (f) return f;"),
  ]),
  # ---- revision 2.5.2 / 2.5.3 (spec negative_controls.py NoCrossCheck, NO_CROSS, OLD_BOUNDS) ----
  "neg_no_cross_check": ("NoCrossCheck", [       # cal_ok without any cross-field rule (2.5 behaviour)
    ("NOINLINE int32_t cross_ok(void) {\n", "NOINLINE int32_t cross_ok(void) {\n  if (CAL_ADDR) return 1;                  /* control */\n"),
  ]),
  "neg_no_cross_spd_axis_order": ("NoCross_spd_axis_order", [   # cross_ok without the spd_axis_order rule
    ('  if (ax[0] != 0) return 0;\n  for (int32_t i = 0; i < N_SPD - 1; i++)\n    if (ax[i + 1] <= ax[i]) return 0;\n',
     ''),
  ]),
  "neg_no_cross_spd_recip": ("NoCross_spd_recip", [   # cross_ok without the spd_recip rule
    ('    if (!(q * dx <= Q16 && Q16 < (q + 1) * dx)) return 0;\n',
     '    (void)q; (void)dx;\n'),
  ]),
  "neg_no_cross_law_order": ("NoCross_law_order", [   # cross_ok without the law_order rule
    ('  if (!(t0 < t1 && t1 <= t2 && t2 < t3 && t1 - t0 >= LAW_MIN_GAP && t3 - t2 >= LAW_MIN_GAP)) return 0;\n',
     ''),
  ]),
  "neg_no_cross_law_slopes": ("NoCross_law_slopes", [   # cross_ok without the law_slopes rule
    ('      if (num[k] < 0 || !(q[k] * den[k] <= num[k] && num[k] < (q[k] + 1) * den[k])) return 0;\n',
     '      { (void)num[k]; (void)q[k]; (void)den[k]; }\n'),
  ]),
  "neg_no_cross_ff_knee_recip": ("NoCross_ff_knee_recip", [   # cross_ok without the ff_knee_recip rule
    ('    if (!(1 <= k && k <= Q16) || !(q * k <= (1 << 24) && (1 << 24) < (q + 1) * k)) return 0;\n',
     '    (void)k; (void)q;\n'),
  ]),
  "neg_no_cross_g_pair": ("NoCross_g_pair", [   # cross_ok without the g_pair rule
    ('  if (!(CAL_S32(CAL_g_min) <= CAL_S32(CAL_g_max) && CAL_S32(CAL_g_min) * 32 >= CAL_S32(CAL_d_max))) return 0;\n',
     ''),
  ]),
  "neg_no_cross_release_bound": ("NoCross_release_bound", [   # cross_ok without the release_bound rule
    ('    if (law + ramp > RELEASE_BOUND_TICKS) return 0;\n',
     '    (void)law; (void)ramp;\n'),
  ]),
  "neg_no_cross_ffcap_le_auth": ("NoCross_ffcap_le_auth", [   # cross_ok without the ffcap_le_auth rule
    ('  for (int32_t i = 0; i < N_SPD; i++)\n    if (CAL_S32I(CAL_ffcap_d, i) > CAL_S32I(CAL_auth_d, i)) return 0;\n',
     ''),
  ]),
  "neg_no_cross_cap_le_lock": ("NoCross_cap_le_lock", [   # cross_ok without the cap_le_lock rule
    ('  if (cap > CAL_S32(CAL_lock_a) || CAL_S32(CAL_taper_zero_a) > cap) return 0;\n',
     '  if (CAL_S32(CAL_taper_zero_a) > cap) return 0;\n'),
  ]),
  "neg_no_cross_taper_le_cap": ("NoCross_taper_le_cap", [   # cross_ok without the taper_le_cap rule
    ('  if (cap > CAL_S32(CAL_lock_a) || CAL_S32(CAL_taper_zero_a) > cap) return 0;\n',
     '  if (cap > CAL_S32(CAL_lock_a)) return 0;\n'),
  ]),
  "neg_no_cross_clamp_le_cap": ("NoCross_clamp_le_cap", [   # cross_ok without the clamp_le_cap rule
    ('  for (int32_t i = 0; i < ROW_LEN; i++)\n    if ((int32_t)CAL_U16I(CAL_clamp_row, i) * A_PER_TGT > cap) return 0;\n',
     ''),
  ]),
  "neg_no_cross_toff_le_hi": ("NoCross_toff_le_hi", [   # cross_ok without the toff_le_hi rule
    ('  if (CAL_S32(CAL_law_toff) > CAL_S32(CAL_law_hi)) return 0;\n',
     ''),
  ]),
  "neg_no_cross_cap_slope": ("NoCross_cap_slope", [   # cross_ok without the cap_slope rule
    ('      if ((int64_t)iabs(dy, 0x7FFFFFFF) * slew > rl * (ax[i + 1] - ax[i]) * 32768) return 0;\n',
     '      (void)dy; (void)slew; (void)rl;\n'),
  ]),
  # 2.5.3: the 2.5.2 bounds (640 deg) kept in the cave's row table for lock_a / cap_a / taper_zero_a. The C table also
  # serves the per-call rotation, the spec class only overrides ranges_ok (init): see the report for the class match.
  "neg_old_lock_bounds": ("OldLockBounds", [
    ("gen_consts.h", "  {1, 78399u, 0x0078, 1, 26},", "  {1, 102399u, 0x0078, 1, 26},"),
    ("gen_consts.h", "  {1, 76799u, 0x007C, 1, 27},", "  {1, 102399u, 0x007C, 1, 27},"),
    ("gen_consts.h", "  {0, 76800u, 0x0080, 1, 28},", "  {0, 102400u, 0x0080, 1, 28},"),
  ]),
  "neg_old_lock_bound_lock_a": ("OldLockBound_lock_a", [
    ("gen_consts.h", "  {1, 78399u, 0x0078, 1, 26},", "  {1, 102399u, 0x0078, 1, 26},"),
  ]),
  "neg_old_lock_bound_cap_a": ("OldLockBound_cap_a", [
    ("gen_consts.h", "  {1, 76799u, 0x007C, 1, 27},", "  {1, 102399u, 0x007C, 1, 27},"),
  ]),
  # ---- revision 2.5, seed routine (seed.c, tramp_seed.S). Class "seed:NAME" = ticks.py / seed_unit.py --seed-ref NAME:
  # the spec's own tests/test_seed_controls.py MUTANTS where it has one, else a neg/refs25.py EngageSeed subclass ----
  "neg_seed_no_main_magic": ("seed:no_main_magic", [
    ("seed.c", "  if (in->main_magic != STATE_MAGIC) return 0;\n", ""),
  ]),
  "neg_seed_no_permit": ("seed:no_permit_check", [
    ("seed.c", "  if (in->permit != SEED_PERMIT_YES || in->permit_cmp != (uint16_t)~(uint16_t)SEED_PERMIT_YES) return 0;\n", ""),
  ]),
  "neg_seed_no_n_pair": ("seed:SeedNoNPair", [
    ("seed.c", "  if ((n ^ (int32_t)CAL_U16(CAL_seed_n_cmp)) != 0xFFFF) return 0;\n", ""),
  ]),
  "neg_seed_no_n_range": ("seed:SeedNoNRange", [
    ("seed.c", "  if (!(SEED_N_MIN <= n && n <= SEED_N_OFF)) return 0;\n", ""),
  ]),
  "neg_seed_no_state": ("seed:SeedNoState", [
    ("seed.c", "  if (state != 3) return 0;\n", "  (void)state;\n"),
  ]),
  "neg_seed_no_speed": ("seed:SeedNoSpeed", [
    ("seed.c", "  if (!(GATE_SPEED_MIN <= speed && speed <= GATE_SPEED_MAX)) return 0;\n", "  (void)speed;\n"),
  ]),
  "neg_seed_no_f211": ("seed:no_f211", [
    ("seed.c", "  if (in->f211_0 | in->f211_1 | in->f211_2) return 0;\n", ""),
  ]),
  "neg_seed_no_speed_bad": ("seed:no_speed_bad", [
    ("seed.c", "  if (in->speed_bad != 0) return 0;\n", ""),
  ]),
  "neg_seed_no_stop_latch": ("seed:no_stop_latch", [   # spec _skip("no_stop") also stores stop = 1 in the block
    ("seed.c", "  if (SEED_V(SEED_F_STOP) != 1) return 0;\n", "  if (SEED_V(SEED_F_STOP) != 1) seed_put(SEED_F_STOP, 1);\n"),
  ]),
  "neg_seed_no_frames": ("seed:no_frames", [            # spec _skip("frames") continues with good = K, age = 0
    ("seed.c", "  if (good < SEED_K_FRAMES) return 0;\n", "  if (good < SEED_K_FRAMES) age = 0;\n"),
  ]),
  "neg_seed_no_freshness": ("seed:no_freshness", [
    ("seed.c", "  if (age > SEED_FRESH_TICKS) return 0;\n", "  (void)age;\n"),
  ]),
  "neg_seed_no_counter": ("seed:SeedNoCounter", [   # neg/refs25.py: the spec MUTANT still refuses at seed_n 750
    ("seed.c", "  if (in->deb_ctr >= DEB_LIMIT - n) return 0;\n", ""),
  ]),
  "neg_seed_value_too_low": ("seed:value_too_low", [    # wrong seed value: one tick shorter than N
    ("seed.c", "  int32_t val = DEB_LIMIT - (int32_t)CAL_U16(CAL_seed_n);",
     "  int32_t val = DEB_LIMIT - (int32_t)CAL_U16(CAL_seed_n) + 1;"),
  ]),
  "neg_seed_no_pair_check": ("seed:no_pair_check", [
    ("seed.c", "  if (RAM_U32(SEED_BASE + SEED_F_MAGIC) != SEED_MAGIC) return 0;\n",
     "  if (RAM_U32(SEED_BASE + SEED_F_MAGIC) != SEED_MAGIC) return 0;\n  return 1;\n"),
  ]),
  "neg_seed_latch_never_cleared": ("seed:latch_never_cleared", [
    ("seed.c", "  if (state == 6) seed_put(SEED_F_STOP, speed < DROP_SPEED ? 1 : 0);",
     "  if (state == 6 && speed < DROP_SPEED) seed_put(SEED_F_STOP, 1);"),
  ]),
  "neg_seed_no_continuity": ("seed:no_continuity", [    # spec: the snapshot c50 replaced by the expected value
    ("seed.c", "  if (p_c50 == 0xFFFF || c50 != want) {", "  if (p_c50 != 0xFFFF) c50 = want;\n  if (p_c50 == 0xFFFF || c50 != want) {"),
  ]),
  "neg_seed_in_stock_mode": ("seed:SeedAnyFrame", [      # any good frame counts, torque frames included
    ("seed.c", "    int32_t angle = ok && in->p_req == REQ_ZERO && (p8 >> 8) == MARKER && (mode == MODE_STANDBY || mode == MODE_DRIVE) &&\n"
     "                    ((p8 >> 2) & 0xF) == 0 && in->p_pc == 0;",
     "    (void)p8; (void)mode;\n    int32_t angle = ok;"),
  ]),
  "neg_seed_write_outside": (None, [                     # one byte past the routine's block, on every decided call
    ("seed.c", "  int32_t state = in->lk_state;\n", "  int32_t state = in->lk_state;\n  RAM_U8(SEED_BASE + SEED_SIZE) = 0;\n"),
  ]),
  "neg_seed_no_r11_restore": (None, [                    # register clobber: r11 popped into nothing (0x4B734 left)
    ("tramp_seed.S", "\tmov.l\t@r15+, r11\n", "\tadd\t#4, r15\n"),
  ]),
  "neg_seed_no_pr_restore": (None, [                     # register clobber: PR not restored (returns into the routine)
    ("tramp_seed.S", "\tlds.l\t@r15+, pr\t/* PR = 0x48B3C again */\n", "\tadd\t#4, r15\n"),
  ]),
  # no spec class: C-only slips a port could make
  "neg_slot_no_sat": (None, [
    ("  RAM_S16(SLOT) = (int16_t)ssat(s, S16_SYM);", "  RAM_S16(SLOT) = (int16_t)s;"),
  ]),
  "neg_stale_off_by_one": (None, [
    ("  return (int64_t)n >= (int64_t)CAL_S32(CAL_stale_ticks) * (int64_t)TICK_CNT;",
     "  return (int64_t)n > (int64_t)CAL_S32(CAL_stale_ticks) * (int64_t)TICK_CNT;"),
  ]),
  "neg_cal_sum_short": (None, [
    # 2.5.2 re-expressed: keyed on the sum term only (cal_ok gained "&& cross_ok()")
    ("  return (halfword_sum(0, CAL_HALFWORDS) & 0xFFFFu) == 0 && ranges_ok()",
     "  return (halfword_sum(0, CAL_HALFWORDS - 1) & 0xFFFFu) == 0 && ranges_ok()"),
  ]),
  "neg_telemetry_order": (None, [
    ("  b[4] = (uint8_t)(rate >> 4);", "  b[4] = (uint8_t)(rate >> 3);"),
  ]),
  # revision 2.1: no closing frame at all (neither the angle-mode one nor the one on leaving angle mode)
  "neg_no_closing_frame": (None, [
    ("  stage_telemetry(in, closing);", "  (void)closing;\n  stage_telemetry(in, 0);"),
    ("    if (armed_prev) stage_telemetry(in, 1);", "    (void)armed_prev;"),
  ]),
  # revision 2.1: the closing frame goes out but the divider keeps its phase (next periodic frame not 3 ticks later)
  "neg_closing_no_divider_restart": (None, [
    ("    c3 = TX_FAST_PERIOD;\n", "    c3 = (c3 == 0) ? TX_FAST_PERIOD : c3;\n"),
  ]),
}


def main():
  if sys.argv[1] == "--list":
    names = list(CONTROLS)
    if "--rev25" in sys.argv:
      names = names[names.index("neg_no_before_use25"):names.index("neg_slot_no_sat")]
    print(" ".join(names))
    return
  name, src = sys.argv[1], sys.argv[2]
  _, edits = CONTROLS[name]
  for e in edits:
    fn, old, new = e if len(e) == 3 else ("cave.c", *e)     # revision 2.5: (file, old, new) for seed.c / tramp_seed.S
    p = os.path.join(src, fn)
    s = open(p).read()
    n = s.count(old)
    if n != 1:
      sys.exit(f"{name}: pattern occurs {n} times in {fn}: {old!r}")
    open(p, "w").write(s.replace(old, new))


if __name__ == "__main__":
  main()
