"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

WP6 negative controls: each is the real cave.c with one deliberate error, patched into a COPY of the sources in the
build directory (build.sh neg_<name>). The release sources are never edited. Each mirrors a spec negative control
($EPS_SPEC_DIR/negative_controls.py, named in CONTROLS[...][0]) where one exists, so ticks.py can also show the mutant build
equals that Python class tick for tick (the mutation is the one intended), while differing from the spec.

usage: apply.py neg_<name> SRC_DIR     |     apply.py --list [--rev25 | --rev26 | --rev261 | --rev262 | --rev263 | --rev264]

Revision 2.6.0: the sources are 2.6.0 (R8). neg_imax_ignored and neg_ffcap_on_total are re-anchored on the 2.6.0 lines
(the 2.5.4 forms are pinned in builder/out/inputs/neg_apply_0b9185b9.py); 13 R8 controls are added at the end
(--rev26 lists them).

Revision 2.6.1: 9 kv controls are added at the end (--rev261 lists them; --rev26 lists the R8 and kv controls).

Revision 2.6.2: the w_op IIR controls (neg_wop_floor, neg_wop_shift1/3, neg_no_wop_reset, neg_no_wop_state_check) are
gone with the IIR (their 2.6.1 forms are pinned in builder/out/inputs/neg_apply_*.py); the two flag controls and
neg_no_cross_ffcap_le_auth are re-anchored on the 2.6.2 lines; 8 FIR controls and 3 cross-rule controls are added at the
end (--rev262 lists them; --rev26 lists every R8, kv and 2.6.2 control).

Revision 2.6.3: neg_ff_sign_wrong is re-anchored on stage_ff's new last line (the clamp to A(v)); 4 controls for the
feed-forward clamp are added at the end (--rev263 lists them; --rev262 stops before them; --rev26 lists every R8, kv,
2.6.2 and 2.6.3 control). Wop13Tap's 13th tap (H11, the s16 at 0x0A2) is unchanged: 2.6.3
adds no state word, so 0x0A2 is still the first byte past STATE_USED.

Revision 2.6.4 phase 1: neg_raw_fault_reason is re-anchored on stage_gate's fault set with R_SLEW; 16 controls for the
code caps, the slew monitor and the tighter range rows are added at the end (--rev264 lists them; --rev263 stops before
them). The 2.6.4 state words (mon_slot 0x086, mon_cmp 0x088) sit in what was padding, so 0x0A2 is still free.

Revision 2.5: an edit is (old, new) on cave.c or (file, old, new) on another source (seed.c, tramp_seed.S). A class
"seed:NAME" names the seed-side reference (ticks.py / seed_unit.py --seed-ref NAME), not a main-side --ref class.
"""
import os
import sys

# revision 2.5.4: lines of tx_send's hand-back, the anchors of the neg_tx_* controls
IF = '    if (can_transmit(TX_HANDLE_6B2) == 0 && c != 0 && RAM_U16(TX_PEND_6B2) == TX_HANDLE_6B2) {\n'
STEP = '      c = (c == 1) ? 15 : c - 1;\n'
PAGE = '      ST->page_ix = (uint8_t)((ST->page_ix - 1) & PAGE_MASK);\n'

# revision 2.6.0: lines of stage_loop's R8 law and of reset_loop / state_ok, the anchors of the R8 controls
SAT = "  int32_t sat_out = (d > dlim && e > 0) || (d < -dlim && e < 0);\n"
EINT = "ssat(mul_shr0(interp(CAL_ki_q16, v_raw), ssat(e, E_INT_SAT)), CAL_S32(CAL_i_step_max_q16));"
I26 = "  ST->i_q16 = ssat(i, imin(interp(CAL_i_max_q16, v_raw), dlim * Q16));"

# revision 2.6.1: the kv line of stage_ff and the two places v_q8 is zeroed, the anchors of the kv controls
KV = "  ff = ff + ssat(mul_shr16(interp(CAL_kv_q16, v_raw), ST->v_q8), CAL_S32(CAL_kv_sat));\n"
CAP = "  if (ff_cap(v_raw, &cap)) ff = ssat(ff, cap);\n"

# revision 2.6.2: lines of the w_op FIR (stage_loop), its weights, the prime (reset_loop) and the kv term of cross_ok
WOPW = "static const int8_t WOP_W[WOP_NH + 1] = WOP_FIR_W_INIT;\n"
WOPIF = "  if (CAL_S32(CAL_flags) & FLAG_WOP_LPF) {\n"
WOPSUM = "    for (int32_t k = 0; k < WOP_NH; k++) s += WOP_W[k + 1] * ST->wop_h[k];\n"
WOPRND = "    w_op = -rtz(s + (s < 0 ? -(1 << (WOP_FIR_SHIFT - 1)) : (1 << (WOP_FIR_SHIFT - 1))), WOP_FIR_SHIFT);\n"
WOPSH = "  for (int32_t k = WOP_NH - 1; k > 0; k--) ST->wop_h[k] = ST->wop_h[k - 1];\n"
PRIME = "  for (int32_t k = 0; k < WOP_NH; k++) ST->wop_h[k] = (int16_t)m;   /* revision 2.6.2: history primed (spec wop_reset) */\n"
H11 = "(*(int16_t *)(void *)ST->_tail)"      # the s16 at 0x0A2, after wop_h[10] (Wop13Tap's 13th tap)
FFK = ("  /* ffcap_le_auth (revision 2.6.2: plus kv_sat at the knots where kv_q16 > 0; ranges_ok bounds every term) */\n"
       "  {\n"
       "    int32_t kv_sat = CAL_S32(CAL_kv_sat);\n"
       "    for (int32_t i = 0; i < N_SPD; i++) {\n"
       "      int32_t kvt = CAL_S32I(CAL_kv_q16, i) > 0 ? kv_sat : 0;\n"
       "      if (CAL_S32I(CAL_ffcap_d, i) + kvt > CAL_S32I(CAL_auth_d, i)) return 0;\n"
       "    }\n"
       "  }\n")
KVC = "  /* revision 2.6.1: the kv target-rate feed-forward, not counted against F(v), saturated to +-kv_sat */\n"

# revision 2.6.3: stage_ff's last line (the clamp to A(v))
FFRET = "  /* revision 2.6.3: the whole feed-forward saturated to +-A(v) */\n  return ssat(ff, auth_cap(v_raw));\n}\n"

# name: (spec class or None, [(old, new), ...]); every old string must occur exactly once in cave.c
CONTROLS = {
  "neg_floor_shift": ("FloorShift", [
    ("int32_t s_req = ssat(-mul_shr14(x, ST->ginv), S16_SYM);",
     "int32_t s_req = ssat(-((x * ST->ginv) >> SLOT_SHIFT), S16_SYM);"),
    # FloorShift also saturates to d_max instead of d_lim
    ("  x = ssat(x, in->dlim);\n  /* Native sign", "  x = ssat(x, CAL_S32(CAL_d_max));\n  (void)in;\n  /* Native sign"),
    # and, like the spec class, does not raise the RL flag
    ("  if (s != s_req) set_flag(ID_RL_ACTIVE);\n  else ST->s_fall = 0;\n  return s;", "  if (s == s_req) ST->s_fall = 0;\n  return s;"),   # 3.0: s_fall kept
  ]),
  "neg_no_rate_limit": ("NoRateLimit", [
    ("NOINLINE int32_t stage_output(const struct tick_in *in, int32_t d, int32_t gain, int32_t taper_k, int32_t theta_a) {\n",
     "NOINLINE int32_t stage_output(const struct tick_in *in, int32_t d, int32_t gain, int32_t taper_k, int32_t theta_a) {\n"
     "  ST->rl_slot = 1 << 20;\n"),
  ]),
  "neg_sign_flip": ("SignFlip", [
    ("  int32_t x = mul_shr16(d, gain);", "  int32_t x = mul_shr16(-d, gain);"),
  ]),
  "neg_ff_sign_wrong": ("FFSignWrong", [       # revision 2.6.3: stage_ff ends with the clamp to A(v)
    ("  return ssat(ff, auth_cap(v_raw));\n}", "  return -ssat(ff, auth_cap(v_raw));\n}"),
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
  "neg_imax_ignored": ("IMaxTableIgnored", [    # revision 2.6.0: re-anchored on the min(i_max, dlim) bound
    (I26,
     "  int32_t im = CAL_S32I(CAL_i_max_q16, 0);\n  for (int32_t k = 1; k < N_SPD; k++) im = imax(im, CAL_S32I(CAL_i_max_q16, k));\n"
     "  ST->i_q16 = ssat(i, imin(im, dlim * Q16));"),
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
    # revision 2.6.0: re-anchored on the dlim local (the capped limit also feeds the freeze and the I bound, as the
    # spec class's capped _dlim does)
    ("  int32_t dlim = in->dlim;\n",
     "  int32_t dlim = in->dlim, fcap;\n  if (ff_cap(v_raw, &fcap)) dlim = imin(dlim, fcap);\n"),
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
    ("  if (f) return (f == R_PROTOCOL || f == R_STALE || f == R_JUMP || f == R_ANGLE_MISMATCH || f == R_SLEW) ? f : R_STATE_FAULT;",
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
  "neg_no_cross_ffcap_le_auth": ("NoCross_ffcap_le_auth", [   # cross_ok without the ffcap_le_auth rule (2.6.2 lines)
    (FFK, ''),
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
  # revision 2.5.4: the busy-0x6B2 hand-back in tx_send, one deviation each (spec negative_controls.TX_HAND_BACK)
  "neg_tx_no_hand_back": ("TxNoHandBack", [
    (IF, "    if (can_transmit(TX_HANDLE_6B2) == 0 && c != 0 && RAM_U16(TX_PEND_6B2) == TX_HANDLE_6B2 && c == 99) {\n"),
  ]),
  "neg_tx_hand_back_not_ours": ("TxHandBackNotOurs", [
    (IF, "    if (can_transmit(TX_HANDLE_6B2) == 0 && c != 0) {\n"),
  ]),
  "neg_tx_hand_back_on_restart": ("TxHandBackOnRestart", [
    (IF, "    if (can_transmit(TX_HANDLE_6B2) == 0 && RAM_U16(TX_PEND_6B2) == TX_HANDLE_6B2) {\n"),
  ]),
  "neg_tx_hand_back_twice": ("TxHandBackTwice", [
    (STEP, STEP + STEP),
    (PAGE, "      ST->page_ix = (uint8_t)((ST->page_ix - 2) & PAGE_MASK);\n"),
  ]),
  "neg_tx_hand_back_counter_only": ("TxHandBackCounterOnly", [(PAGE, "")]),
  "neg_tx_hand_back_page_only": ("TxHandBackPageOnly", [
    ("      ST->ctr_fast = (uint8_t)c;\n      ST->ctr_slow = (uint8_t)c;\n", ""),
  ]),
  "neg_tx_hand_back_fast_only": ("TxHandBackFastOnly", [("      ST->ctr_slow = (uint8_t)c;\n", "")]),
  "neg_tx_hand_back_on_sent": ("TxHandBackOnSent", [
    (IF, "    int32_t ok_ = can_transmit(TX_HANDLE_6B2);\n"
         "    if (ok_ != 0 && c != 0) {\n"
         "      int32_t q_ = (c == 1) ? 15 : c - 1;\n"
         "      ST->ctr_fast = (uint8_t)q_;\n      ST->ctr_slow = (uint8_t)q_;\n"
         "      ST->page_ix = (uint8_t)((ST->page_ix - 1) & PAGE_MASK);\n    }\n"
         "    if (ok_ == 0 && c != 0 && RAM_U16(TX_PEND_6B2) == TX_HANDLE_6B2) {\n"),
  ]),
  "neg_tx_hand_back_sends_6b3": ("TxHandBackSends6B3", [
    (PAGE + "      return;\n", PAGE),
  ]),
  "neg_tx_hand_back_on_slow": ("TxHandBackOnSlow", [
    ("    can_transmit(TX_HANDLE_6B3);\n",
     "    int32_t c3_ = ST->tx_fast[6] & 15;\n"
     "    if (can_transmit(TX_HANDLE_6B3) == 0 && c3_ != 0 && RAM_U16(TX_PEND_6B2 + 2) == TX_HANDLE_6B3) {\n"
     "      c3_ = (c3_ == 1) ? 15 : c3_ - 1;\n"
     "      ST->ctr_fast = (uint8_t)c3_;\n      ST->ctr_slow = (uint8_t)c3_;\n"
     "      ST->page_ix = (uint8_t)((ST->page_ix - 1) & PAGE_MASK);\n    }\n"),
  ]),
  "neg_tx_hand_back_steps_divider": ("TxHandBackStepsDivider", [
    (PAGE + "      return;\n", PAGE + "      ST->tx_c3 = 0;\n      return;\n"),
  ]),
  "neg_tx_hand_back_writes_pend": (None, [       # C-only slip: the cave frees the mailbox's pending halfword itself
    (PAGE + "      return;\n", PAGE + "      RAM_U16(TX_PEND_6B2) = 0xFFFF;\n      return;\n"),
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
  # revision 2.6.0 (R8): one control per new line of the loop law, each mirroring a spec26 negative control
  "neg_sat_nondirectional": ("SatNonDirectional", [(SAT, "  int32_t sat_out = d_sat != d;\n")]),
  "neg_sat_out_inverted": ("SatOutInverted", [(SAT, "  int32_t sat_out = (d > dlim && e < 0) || (d < -dlim && e > 0);\n")]),
  "neg_sat_last_in_freeze": ("SatLastInFreeze", [(SAT, "  int32_t sat_out = d_sat != d || ST->sat_last;\n")]),
  "neg_no_dlim_clamp": ("NoDlimClamp", [(I26, "  ST->i_q16 = ssat(i, interp(CAL_i_max_q16, v_raw));")]),
  "neg_no_eint_sat": ("NoEIntSat", [(EINT, EINT.replace("ssat(e, E_INT_SAT)", "e"))]),
  "neg_eint_sat_wrong": ("EIntSatWrong", [(EINT, EINT.replace("ssat(e, E_INT_SAT)", "ssat(e, 2 * E_INT_SAT)"))]),
  # revision 2.6.1 (kv): one control per piece of the target-rate term, each mirroring a spec26 negative control
  "neg_kv_dropped": ("KvDropped", [(KV, "")]),
  "neg_kv_no_sat": ("KvNoSat", [(KV, "  ff = ff + mul_shr16(interp(CAL_kv_q16, v_raw), ST->v_q8);\n")]),
  "neg_kv_wrong_sign": ("KvWrongSign", [(KV, KV.replace("ff = ff + ssat", "ff = ff - ssat"))]),
  "neg_kv_wrong_row": ("KvWrongRow", [(KV, KV.replace("CAL_kv_q16", "CAL_ffcap_d"))]),
  "neg_kv_knot_off_by_one": ("KvKnotOffByOne", [(KV, KV.replace("CAL_kv_q16", "CAL_kv_q16 + 4"))]),
  "neg_kv_floor": ("KvFloor", [(KV, "  ff = ff + ssat((int32_t)(((int64_t)interp(CAL_kv_q16, v_raw) * ST->v_q8) >> 16), "
                                    "CAL_S32(CAL_kv_sat));\n")]),
  "neg_kv_inside_cap": ("KvInsideCap", [(CAP + KVC + KV, KV + CAP)]),
  "neg_kv_v_not_reset": ("NoVReset", [("  ST->v_q8 = 0;\n  ST->i_q16 = 0;\n  ST->g_auth = 0;\n",
                                       "  ST->i_q16 = 0;\n  ST->g_auth = 0;\n")]),
  "neg_kv_v_not_zeroed_on_latch": ("NoVZeroOnLatch", [("    ST->v_q8 = 0;\n    ST->i_q16 = 0;\n    ST->rej = 0;\n",
                                                       "    ST->i_q16 = 0;\n    ST->rej = 0;\n")]),
  # revision 2.6.2: the w_op FIR, one control per piece, each mirroring a spec26 negative control
  "neg_wop_hist_stale": ("WopHistStale", [(PRIME, "  (void)m;\n")]),
  "neg_wop_zero_prime": ("WopZeroPrime", [(PRIME, "  (void)m;\n  for (int32_t k = 0; k < WOP_NH; k++) ST->wop_h[k] = 0;\n")]),
  "neg_wop_wrong_weight": ("WopWrongWeight", [(WOPW, "static const int8_t WOP_W[WOP_NH + 1] = {17, 12, 9, 7, 5, 4, 2, 3, 2, 1, 1, 1};\n")]),
  "neg_wop_round_floor": ("WopRoundFloor", [(WOPRND, "    w_op = -((s + (1 << (WOP_FIR_SHIFT - 1))) >> WOP_FIR_SHIFT);\n")]),
  "neg_wop_round_trunc": ("WopRoundTrunc", [(WOPRND, "    w_op = -rtz(s, WOP_FIR_SHIFT);\n")]),
  "neg_wop_13tap": ("Wop13Tap", [
    (WOPW, "static const int8_t WOP_W[WOP_NH + 2] = {16, 12, 9, 7, 5, 4, 3, 2, 2, 1, 1, 1, 1};\n"),
    (WOPSUM, WOPSUM + f"    s += WOP_W[WOP_NH + 1] * {H11};\n"),
    (WOPSH, f"  {H11} = ST->wop_h[WOP_NH - 1];\n" + WOPSH),
  ]),
  "neg_wop_flag_ignored_on": ("WopFlagIgnoredOn", [(WOPIF, "  if (1) {\n")]),
  "neg_wop_flag_ignored_off": ("WopFlagIgnoredOff", [(WOPIF, "  if (0) {\n")]),
  # revision 2.6.2: the kv term of the ffcap_le_auth cross rule (the rule missing is neg_no_cross_ffcap_le_auth)
  "neg_cross_ffcap_kv_off_by_one": ("CrossFfcapKvOffByOne", [
    ("      if (CAL_S32I(CAL_ffcap_d, i) + kvt > CAL_S32I(CAL_auth_d, i)) return 0;\n",
     "      if (CAL_S32I(CAL_ffcap_d, i) + kvt > CAL_S32I(CAL_auth_d, i) + 1) return 0;\n")]),
  "neg_cross_ffcap_ignores_kv": ("CrossFfcapIgnoresKv", [
    ("    int32_t kv_sat = CAL_S32(CAL_kv_sat);\n", "    int32_t kv_sat = 0;\n")]),
  "neg_cross_ffcap_kv_ungated": ("CrossFfcapKvUngated", [
    ("      int32_t kvt = CAL_S32I(CAL_kv_q16, i) > 0 ? kv_sat : 0;\n", "      int32_t kvt = kv_sat;\n")]),
  # revision 2.6.3: the feed-forward clamp to A(v), each mirroring a spec26 negative control
  "neg_ff_clamp_missing": ("FfClampMissing", [(FFRET, "  return ff;\n}\n")]),
  "neg_ff_clamp_uses_ffcap": ("FfClampUsesFfcap", [(FFRET, "  return ssat(ff, interp_floor(CAL_ffcap_d, v_raw));\n}\n")]),
  "neg_ff_clamp_one_sided": ("FfClampOneSided", [(FFRET, "  return imin(ff, auth_cap(v_raw));\n}\n")]),
  "neg_ff_clamp_before_kv": ("FfClampBeforeKv", [
    (KVC + KV + FFRET, "  ff = ssat(ff, auth_cap(v_raw)) + ssat(mul_shr16(interp(CAL_kv_q16, v_raw), ST->v_q8), "
                       "CAL_S32(CAL_kv_sat));\n  return ff;\n}\n")]),
}


# revision 2.6.4: lines of the slew monitor (slew_ok, write_slot), the code caps (g_ok) and the stock-mode SET_MON
MON0 = "  if (s == 0) return 1;\n"
MONP = "  int32_t p = ST->mon_slot;\n  if ((int16_t)(p ^ ST->mon_cmp) != -1) return 0;\n"
MONZ = "  if (s > 0 ? s <= p : s >= p) return 1;\n"
MONG = "  if ((uint32_t)(g - MON_G_MIN) > (uint32_t)(MON_G_MAX - MON_G_MIN)) return 0;\n"
MONL = "  return d * g <= MON_LIM;\n"
TRIP = "    latch_fault(R_SLEW);\n    ST->reason = R_SLEW;\n    s = 0;\n"
CAPS = "  if (rl > RL_Q10_MAX) rl = RL_Q10_MAX;\n  if (rel > RL_RELEASE_D_MAX) rel = RL_RELEASE_D_MAX;\n"
RLS = "  ST->rl_slot = imax(1, (int32_t)(((int64_t)rl * ginv) >> GINV_SHIFT));\n"
CONTROLS.update({
  "neg_slew_mon_off": ("SlewMonOff", [(MON0, "  if (s == 0 || s) return 1;\n")]),
  "neg_slew_mon_ceiling16": ("SlewMonCeiling16", [(MONL, "  return d * g <= (16 << 10);\n")]),
  "neg_slew_mon_ceiling6": ("SlewMonCeiling6", [(MONL, "  return d * g <= MON_LIM + 1024;\n")]),
  "neg_slew_mon_uses_law_ref": ("SlewMonUsesLawRef", [(MONP, "  int32_t p = ST->slot_consumed;\n")]),
  "neg_slew_mon_crosses_zero": ("SlewMonCrossesZero", [(MONZ, "  if (s * s <= p * p) return 1;\n")]),   # |s| <= |p| (|s|, |p| <= 2^15: no overflow)
  "neg_slew_mon_no_pair_check": ("SlewMonNoPairCheck", [(MONP, "  int32_t p = ST->mon_slot;\n")]),
  "neg_slew_mon_no_g_range": ("SlewMonNoGRange", [(MONG, "")]),
  "neg_slew_mon_no_track": ("SlewMonNoTrack", [("    SET_MON(slot_entry);", "    (void)0;")]),
  "neg_slew_trip_no_latch": ("SlewTripNoLatch", [(TRIP, "    ST->reason = R_SLEW;\n    s = 0;\n")]),
  "neg_slew_trip_writes": ("SlewTripWrites", [(TRIP, "    latch_fault(R_SLEW);\n    ST->reason = R_SLEW;\n")]),
  "neg_rl_limiter_16": ("RlLimiter16", [(RLS, "  ST->rl_slot = imax(1, mul_shr14(16, ginv));\n")]),
  "neg_rl_limiter_skipped": ("RlLimiterSkipped", [("  if (s != s_req) set_flag(ID_RL_ACTIVE);\n  else ST->s_fall = 0;\n  return s;\n",
                                                   "  if (s != s_req) set_flag(ID_RL_ACTIVE);\n  else ST->s_fall = 0;\n  return s_req;\n")]),
  "neg_rl_cap_removed": ("RlCapRemoved", [(CAPS, "")]),
  # the range rows: the 2.6.3 bounds back (each a validator control in the spec: validate_rl_bounds_263, validate_kp_zero_ok)
  "neg_range_rl_d_263": (None, [("gen_consts.h", "  {1, 4u, 0x0034, 1, 9},", "  {1, 15u, 0x0034, 1, 9},")]),
  "neg_range_rl_release_263": (None, [("gen_consts.h", "  {0, 8u, 0x0038, 1, 10},", "  {0, 64u, 0x0038, 1, 10},")]),
  "neg_range_kp_zero": (None, [("gen_consts.h", "  {1, 1048575u, 0x00FC, 6, 45},", "  {0, 1048576u, 0x00FC, 6, 45},"),
                               ("gen_consts.h", "  {1, 262143u, 0x012C, 6, 57},", "  {0, 262144u, 0x012C, 6, 57},")]),
})

# revision 2.7 TRIAL (round 3): H, the hand-over latch, the hands level, the engage blend, the stock-rate step
# the range-table row of law_latch_n in gen_consts.h ({lo, hi - lo, offset, count, row}) and the same row as 0..255
LATCH_ROW, LATCH_ROW_BAD = "  {1, 187u, 0x0048, 1, 13},", "  {0, 255u, 0x0048, 1, 13},"   # 2.8 round 3 layout
OPP = "    int32_t opp = t > CAL_S32(CAL_law_hi) && ((tm > 0 && sc < 0) || (tm < 0 && sc > 0));\n"
CONTROLS.update({
  "neg_r27_rate_rounds_up": (None, [(RLS, "  ST->rl_slot = imax(1, (int32_t)(((int64_t)rl * ginv + ((1 << GINV_SHIFT) - 1)) >> GINV_SHIFT));\n")]),
  "neg_r27_hands_bits_missing": (None, [("    b[6] = (uint8_t)(((flags & ID_SHAPER_CLAMP) ? 1 : 0) | (h << 1));", "    b[6] = (uint8_t)((flags & ID_SHAPER_CLAMP) ? 1 : 0);")]),
  "neg_r27_oppose_inverted": (None, [('    if (run && (int32_t)ST->h_ctr > CAL_S32(CAL_h_n)) h |= 4;', '    if (run && (int32_t)ST->h_ctr <= CAL_S32(CAL_h_n)) h |= 4;')]),
  # round 3
  "neg_r27_oppose_on_slot": (None, [('    if (run && (int32_t)ST->h_ctr > CAL_S32(CAL_h_n)) h |= 4;', '    int32_t t = in->driver_t, d = ST->slot_consumed;\n    if ((t > 0 && d < 0) || (t < 0 && d > 0)) h |= 4;')]),
  "neg_r27_oppose_no_persistence": (None, [('    if (run && (int32_t)ST->h_ctr > CAL_S32(CAL_h_n)) h |= 4;', '    if (run && ST->h_ctr > 0) h |= 4;')]),
  "neg_r27_oppose_while_latched": (None, [('    if (run && (int32_t)ST->h_ctr > CAL_S32(CAL_h_n)) h |= 4;', '    if (ST->steering && (int32_t)ST->h_ctr > CAL_S32(CAL_h_n)) h |= 4;')]),
  "neg_r27_stock_latch_removed": (None, [('    if ((int32_t)in->stock_ovr >= CAL_S32(CAL_law_stock_n)) {', '    if (0) {')]),
  "neg_r27_stock_latch_off_by_one": (None, [('    if ((int32_t)in->stock_ovr >= CAL_S32(CAL_law_stock_n)) {', '    if ((int32_t)in->stock_ovr > CAL_S32(CAL_law_stock_n)) {')]),
  "neg_r27_handover_bound_widened": (None, [(" + ticks > HAND_OVER_TICKS) return 0;", " + ticks > 375) return 0;")]),
  "neg_r27_handover_ignores_stock_n": (None, [("    if (CAL_S32(CAL_law_stock_n) + ticks > HAND_OVER_TICKS) return 0;", "    if (ticks > HAND_OVER_TICKS) return 0;")]),
  "neg_r27_h_ctr_not_reset": (None, [("  ST->h_ctr = 0;\n", "")]),
  "neg_r28_stock_latch_reads_half": (None, [('    if ((int32_t)in->stock_ovr >= CAL_S32(CAL_law_stock_n)) {', "    if ((int32_t)in->stock_ovr >= 2 * CAL_S32(CAL_law_stock_n)) {")]),
  "neg_r28_stock_latch_unlatched_by_hand": (None, [("    int32_t off = (t < CAL_S32(CAL_law_toff) || agree) ? imin(ST->off_ctr + 1, 255) : 0;", "    int32_t off = (agree || 1) ? imin(ST->off_ctr + 1, 255) : 0;")]),
  "neg_r27_toff_boundary": (None, [("t < CAL_S32(CAL_law_toff)", "t <= CAL_S32(CAL_law_toff)")]),
  "neg_r27_handover_rule_removed": (None, [(" + ticks > HAND_OVER_TICKS) return 0;", " + ticks > 100000) return 0;")]),
  "neg_r27_h_integrator_not_frozen": (None, [("                   ST->gh < Q16 ||   /* revision 2.7: frozen while H holds the gain below full (previous tick's gh) */\n", "")]),
  "neg_r27_h_zero_fast_release": (None, [("  if (gain == 0 && ST->law_latched) {", "  if (gain == 0) {")]),
  "neg_r27_h_zero_reported_as_fault": (None, [("  ST->reason = R_STEERING;\n  write_slot(s, in->g);", "  ST->reason = gain ? R_STEERING : R_AUTHORITY_ZERO;\n  write_slot(s, in->g);")]),
  "neg_r27_h_persistence_removed": (None, [("  if (hc > CAL_S32(CAL_h_n)) gt =", "  if (hc > 0) gt =")]),
  # 2.8 round 3: LAW byte 5 bits 6:0 carry SEEDS (they were the always-0 YIELD field)
  "neg_r28_seeds_not_reported": (None, [("? (in->seed_count & 0x7F) : 0));", "? 0 : 0));")]),
  "neg_r27_h_direction_blind": (None, [("  if (((tm > 0 && d > 0) || (tm < 0 && d < 0)) && iabs(d, 0x7FFFFFFF) > CAL_S32(CAL_h_dmin))\n    x =", "  if (iabs(d, 0x7FFFFFFF) > CAL_S32(CAL_h_dmin))\n    x =")]),
  "neg_r27_h_direction_inverted": (None, [("  if (((tm > 0 && d > 0) || (tm < 0 && d < 0)) && iabs(d, 0x7FFFFFFF) > CAL_S32(CAL_h_dmin))\n    x =", "  if (((tm > 0 && d < 0) || (tm < 0 && d > 0)) && iabs(d, 0x7FFFFFFF) > CAL_S32(CAL_h_dmin))\n    x =")]),
  "neg_r27_h_removed": (None, [("  return imin(imin(ST->g_auth, gl), gh);", "  return imin(ST->g_auth, gl);")]),
  "neg_r27_h_up_at_once": (None, [("  gh = gt < gh ? gt : imin(gt, gh + CAL_S32(CAL_h_up_q16));", "  gh = gt;")]),
  "neg_r27_h_no_dmin": (None, [("  if (((tm > 0 && d > 0) || (tm < 0 && d < 0)) && iabs(d, 0x7FFFFFFF) > CAL_S32(CAL_h_dmin))\n    x =", "  if ((tm > 0 && d > 0) || (tm < 0 && d < 0))\n    x =")]),
})

# revision 2.8: the tracking self-check (TRACK_FAULT), the assisting hand, the engage reference gate, the two wire bits
CONTROLS.update({
  "neg_r28_selfcheck_removed": (None, [("  if (track_check(in, theta_a, s, gain, taper_k)) {", "  if (0 && track_check(in, theta_a, s, gain, taper_k)) {")]),
  "neg_r28_wrongway_removed": (None, [("    c += (rl == 0 && dtw < -(dlim * 128) && dtw < in->ff * tw * 1024) ? TC_KW : 1;", "    c += 1;")]),
  "neg_r28_ceiling_excuse_always": (None, [("               (lim && (v_raw <= TC_V0 || theta_a * tw >= interp_floor(TC_TAB(TC_STALL_T), v_raw))))) {",
                                            "               ((lim || 1) && (v_raw <= TC_V0 || theta_a * tw >= interp_floor(TC_TAB(TC_STALL_T), v_raw))))) {")]),
  "neg_r28_stall_table_ignored": (None, [("theta_a * tw >= interp_floor(TC_TAB(TC_STALL_T), v_raw)", "(1 || theta_a * tw >= interp_floor(TC_TAB(TC_STALL_T), v_raw))")]),
  "neg_r28_hand_excuse_unconditional": (None, [("(hnd && dtw >= 0 && ae <= band + (int32_t)udiv24((uint32_t)(band * imin(ht - ton, dd)), (uint32_t)dd))", "((void)dd, 1)")]),
  "neg_r28_trip_not_latched": (None, [("    latch_fault(R_TRACK_FAULT);\n", "")]),
  "neg_r28_band_ignored": (None, [("  } else if (ae <= band ||", "  } else if (0 ||")]),
  "neg_r28_assist_no_floor": (None, [("  if (ast && (dr > 0 ? d < 0 : d > 0)) d = 0;   /* not (d ^ dr) < 0: gcc emits div0s for it */\n", "")]),
  "neg_r28_assist_no_past_bound": (None, [("  return dr == hd && (theta_a - ref) * dr <= aa;", "  return dr == hd && ((theta_a - ref) * dr <= aa || 1);")]),
  "neg_r28_assist_direction_inverted": (None, [("    hd = tm < 0 ? 1 : -1;", "    hd = tm < 0 ? -1 : 1;")]),
  "neg_r28_ref_gate_removed": (None, [("    if ((uint32_t)(ST->theta16 - in->sas + GATE_TOL16) > (uint32_t)(2 * GATE_TOL16)) return R_ANGLE_INVALID;\n", "")]),
  "neg_r28_assist_bit_missing": (None, [("    if (run && (f & 1)) h |= 32;\n", "    (void)f;\n")]),
  # lead 2026-12-10: the self-check is mandatory on 0x0E (range row tc_n 1..250)
  "neg_r28_hand_drain_ignores_wrong_way": (None, [("(hnd && dtw >= 0 && ae <=", "(hnd && ae <=")]),
  "neg_r28_hand_drain_unbounded": (None, [("(hnd && dtw >= 0 && ae <= band + (int32_t)udiv24((uint32_t)(band * imin(ht - ton, dd)), (uint32_t)dd))", "(hnd && dtw >= 0 && dd)")]),
  "neg_r28_led_excuse_any_output": (None, [("(hnd && dtw < 0 && dtw >= in->ff * tw * 1024)", "(hnd && dtw < 0)")]),
  "neg_r28_tc_n_row_allows_zero": (None, [("gen_consts.h", "  {1, 249u, 0x01D0, 1, 95},", "  {0, 250u, 0x01D0, 1, 95},")]),
  "neg_r28_tc_n_row_allows_slow": (None, [("gen_consts.h", "  {1, 249u, 0x01D0, 1, 95},", "  {1, 999u, 0x01D0, 1, 95},")]),
})

# revision 2.8 round 4 (review findings 1, 3, 6, 10): the trip counter, the hand-scaled drain, the quiet drift count and
# the two new cross rules
CONTROLS.update({
  "neg_r28r4_hand_drain_flat": (None, [("(hnd && dtw >= 0 && ae <= band + (int32_t)udiv24((uint32_t)(band * imin(ht - ton, dd)), (uint32_t)dd))", "(hnd && dtw >= 0 && ae <= 2 * band + 0 * dd)")]),
  "neg_r28r4_trips_ignored": (None, [("    int32_t held = ST->tc_trips >= TC_TRIPS_MAX || tk_count() >= TC_TRIPS_MAX;", "    int32_t held = 0;")]),
  "neg_r28r4_trips_cleared_by_standby": (None, [("    ST->armed = (uint8_t)!held;", "    ST->armed = (uint8_t)!held;\n    ST->tc_trips = 0;\n    ST->tk = 0;\n    ST->tk_cmp = 0xFF;")]),
  "neg_r28r4_trips_not_counted": (None, [("    ST->tc_trips = (uint8_t)n;\n    ST->tk = (uint8_t)n;\n    ST->tk_cmp = (uint8_t)(n ^ 0xFF);\n", "    (void)n;\n")]),
  "neg_r28r4_drift_removed": (None, [("(n >= CAL_S32(CAL_mm_ticks) || dc >= DR_N)", "(n >= CAL_S32(CAL_mm_ticks))")]),
  "neg_r28r4_drift_tol_is_latch_tol": (None, [("CAL_S32(CAL_latch_tol16) + DR_ADD16 ?", "CAL_S32(CAL_latch_tol16) ?")]),
  "neg_r28r4_drift_not_reset_at_latch": (None, [("      ST->mm_ctr = 0;\n      ST->dr_ctr = 0;\n", "      ST->mm_ctr = 0;\n")]),
  "neg_r28r4_hold_removed": (None, [("  if (ht >= TC_HOLD_T && dtw > 0) {\n  } else if (ae <= band ||", "  if (ae <= band ||")]),
  "neg_r28r4_hold_any_output": (None, [("  if (ht >= TC_HOLD_T && dtw > 0) {", "  if (ht >= TC_HOLD_T) {")]),
  "neg_r28r4_hold_below_15": (None, [("  if (ht >= TC_HOLD_T && dtw > 0) {", "  if (ht > ton && dtw > 0) {")]),
  "neg_no_cross_auth_at_limit": (None, [("      if (CAL_S32I(CAL_auth_d, i) < lim || ax[i] != AX[i]) return 0;", "      if (ax[i] != AX[i] && lim) return 0;")]),
  "neg_no_cross_spd_axis_fixed": (None, [("      if (CAL_S32I(CAL_auth_d, i) < lim || ax[i] != AX[i]) return 0;", "      if (CAL_S32I(CAL_auth_d, i) < lim && AX[i] >= 0) return 0;")]),
})

# revision 2.8 round 5 (review findings 1 and 2): the gate's own tolerance, and the trip count kept over a re-init
CONTROLS.update({
  "neg_r28r5_gate_is_latch_tol": (None, [("    if ((uint32_t)(ST->theta16 - in->sas + GATE_TOL16) > (uint32_t)(2 * GATE_TOL16)) return R_ANGLE_INVALID;\n", "    if ((uint32_t)(ST->theta16 - in->sas + CAL_S32(CAL_latch_tol16)) > (uint32_t)(2 * CAL_S32(CAL_latch_tol16))) return R_ANGLE_INVALID;\n")]),
  "neg_r28r5_gate_one_wider": (None, [("    if ((uint32_t)(ST->theta16 - in->sas + GATE_TOL16) > (uint32_t)(2 * GATE_TOL16)) return R_ANGLE_INVALID;\n", "    if ((uint32_t)(ST->theta16 - in->sas + GATE_TOL16 + 1) > (uint32_t)(2 * GATE_TOL16 + 2)) return R_ANGLE_INVALID;\n")]),
  "neg_r28r5_tk_not_kept": (None, [("  for (int32_t i = 0; i < TK_KEEP_OFF / 4; i++) w[i] = 0;", "  for (int32_t i = 0; i < STATE_SIZE / 4; i++) w[i] = 0;")]),
  "neg_r28r5_tk_not_read": (None, [("    int32_t held = ST->tc_trips >= TC_TRIPS_MAX || tk_count() >= TC_TRIPS_MAX;", "    int32_t held = ST->tc_trips >= TC_TRIPS_MAX;")]),
  "neg_r28r5_tk_broken_reads_zero": (None, [("  return ((t ^ ST->tk_cmp) == 0xFF && t <= TC_TRIPS_MAX) ? t : TC_TRIPS_MAX;", "  return ((t ^ ST->tk_cmp) == 0xFF && t <= TC_TRIPS_MAX) ? t : 0;")]),
  "neg_r28r5_tk_not_written": (None, [("    ST->tk = (uint8_t)n;\n    ST->tk_cmp = (uint8_t)(n ^ 0xFF);\n", "")]),
  "neg_r28r5_tk_no_powerup_init": (None, [("  if (ST->tk == 0 && ST->tk_cmp == 0) ST->tk_cmp = 0xFF;   /* the power-up pattern: no trips yet */\n", "")]),
})

# revision 2.9 (tester drives 2026-12-11): the stall table from the cars, assist judged on the target too, the release
# on an assisting hand, the fast fall, the reference not pinned while latched
CONTROLS.update({
  "neg_r29_stall_table_28": (None, [("gen_consts.h", "#define TC_STALL_A_INIT {0, 6400, 960, 544, 544, 480}", "#define TC_STALL_A_INIT {0, 6400, 2400, 960, 640, 480}")]),
  "neg_r29_assist_target_ignored": (None, [("    ast = ast_on(ra, hd, theta_a, aa) || ast_on(c_a, hd, theta_a, aa);", "    ast = ast_on(ra, hd, theta_a, aa) || (c_a && 0);")]),
  "neg_r29_assist_reference_ignored": (None, [("    ast = ast_on(ra, hd, theta_a, aa) || ast_on(c_a, hd, theta_a, aa);", "    ast = (ra && 0) || ast_on(c_a, hd, theta_a, aa);")]),
  "neg_r29_assist_release_removed": (None, [("    int32_t off = (t < CAL_S32(CAL_law_toff) || agree) ? imin(ST->off_ctr + 1, 255) : 0;", "    int32_t off = (t < CAL_S32(CAL_law_toff) || (agree && 0)) ? imin(ST->off_ctr + 1, 255) : 0;")]),
  "neg_r29_assist_release_any_slot": (None, [("    int32_t agree = (ST->tcf & 1) && !((tm > 0 && sc < 0) || (tm < 0 && sc > 0));", "    int32_t agree = (ST->tcf & 1) && (sc || 1);")]),
  "neg_r29_fast_fall_removed": (None, [("    int32_t rr = ST->rl_rel_slot;\n    if (sp_ > 0", "    int32_t rr = 0;\n    if (sp_ > 0")]),
  "neg_r29_fast_fall_h_only": (None, [("  if (ST->gh < Q16 || ((ST->tcf & 1) && ", "  if (ST->gh < Q16 || (0 && (ST->tcf & 1) && ")]),
  "neg_r29_fast_fall_assist_only": (None, [("  if (ST->gh < Q16 || ((ST->tcf & 1) && ", "  if ((ST->gh < Q16 && 0) || ((ST->tcf & 1) && ")]),
  "neg_r29_fast_fall_crosses_zero": (None, [("    if (sp_ > 0 && s_req < sp_) s = imin(s, imax(imax(sp_ - rr, s_req), 0));", "    if (sp_ > 0 && s_req < sp_) s = imin(s, imax(sp_ - rr, s_req));")]),
  "neg_r29_ref_rate_zeroed_on_latch": (None, [("    /* revision 2.9: the reference is not pinned to the wheel; the shaper keeps following the target */\n", "    ST->v_q8 = 0;\n")]),
  # revision 3.0 (criteria_30 U1)
  "neg_r30_stall_removed": (None, [("      sv = sv + sg * STALL_STEP;", "      sv = sv + sg * 0;")]),
  "neg_r30_stall_past_dlim": (None, [("    sv = sg * imin(sv * sg, imax(0, dlim - sg * d));", "    sv = sg * imin(sv * sg, CAL_S32(CAL_d_max));")]),
  "neg_r30_stall_ignores_freeze": (None, [("  if (sg == 0 || !free_ok || sv * sg < 0) {", "  if (sg == 0 || (!free_ok && 0) || sv * sg < 0) {")]),
  "neg_r30_stall_moving_wheel": (None, [("    if (iabs(w_op, 0x7FFFFFFF) <= STALL_W && iabs(e, 0x7FFFFFFF) >= STALL_E_A && w_ref == ws && !stall_closing(sv, e, sg)) {", "    if (iabs(e, 0x7FFFFFFF) >= STALL_E_A && w_ref == ws && !stall_closing(sv, e, sg)) {")]),
  "neg_r30_stall_any_wref": (None, [("    if (iabs(w_op, 0x7FFFFFFF) <= STALL_W && iabs(e, 0x7FFFFFFF) >= STALL_E_A && w_ref == ws && !stall_closing(sv, e, sg)) {", "    if (iabs(w_op, 0x7FFFFFFF) <= STALL_W && iabs(e, 0x7FFFFFFF) >= STALL_E_A && (ws || 1) && !stall_closing(sv, e, sg)) {")]),
  "neg_r30_stall_no_lead": (None, [("w_ref == ws && !stall_closing(sv, e, sg)) {", "w_ref == ws && (stall_closing(sv, e, sg) || 1)) {")]),
  "neg_r30_stall_keeps_sign": (None, [("  if (sg == 0 || !free_ok || sv * sg < 0) {", "  if (sg == 0 || !free_ok) {")]),
  "neg_r30_integrator_runs": (None, [("                   sv != 0;          /* revision 3.0: and while the stall term is on (at the limit) */", "                   (sv != 0 && 0);   /* revision 3.0: and while the stall term is on (at the limit) */")]),
  "neg_r30_s_fall_removed": (None, [("  if (sv != 0) ST->s_fall = 1;", "  if (sv != 0 && 0) ST->s_fall = 1;")]),
  "neg_r30_s_fall_never_clears": (None, [("  else ST->s_fall = 0;", "  else ST->s_fall = ST->s_fall;")]),
  "neg_r30_latch_single_sample": (None, [("      if (n >= LATCH_AVG_N) mean = rtz(", "      if (n >= LATCH_AVG_N) mean = (ls - (ST->latch_sum - (sas + m_abs))) + 0 * rtz(")]),
  "neg_r30_at_limit_missing": (None, [("  if (sat_out || sv != 0) set_flag(ID_AT_LIMIT);", "  if ((sat_out || sv != 0) && 0) set_flag(ID_AT_LIMIT);")]),
})

# revision 3.1 (criteria_31.md U1): the feed-forward clamp to dlim, the wrong-push rule against the feed-forward,
# the unwind hold. Each mirrors a spec control of tests/test_rev27.py (R31NoFfDlim, R31FfDlimOneSided, R31WrongPush30,
# R31UnwindNever, R31UnwindAlways, R31UnwindWrongSign, R31UnwindAnyOutput)
FFD = "  in->ff = (int16_t)ssat(stage_ff(v_raw), in->dlim);   /* |FF| <= A(v) <= d_max: fits */\n"
UNW = "               (rl == 1 && dtw < 0 && ST->d_pre * tw > 0) ||   /* revision 3.1: the slew limiter unwinding the output toward r */\n"
IFC = "    if ((int64_t)i * (int64_t)e < 0 && iabs(e, 0x7FFFFFFF) > I_FAST_E_A) {\n"
IZC = ("  if ((int64_t)ST->r_q8 * (int64_t)r < 0 && (v > vf || v < -vf))\n"
       "    ST->i_q16 = ssat(ST->i_q16, I_ZC * Q16);\n")
WRP = "    c += (rl == 0 && dtw < -(dlim * 128) && dtw < in->ff * tw * 1024) ? TC_KW : 1;\n"
CONTROLS.update({
  "neg_r31_ff_dlim_removed": (None, [(FFD, "  in->ff = (int16_t)stage_ff(v_raw);\n")]),
  "neg_r31_ff_dlim_one_sided": (None, [(FFD, "  in->ff = (int16_t)imin(stage_ff(v_raw), in->dlim);\n")]),
  "neg_r31_wrong_push_30": (None, [(WRP, "    c += (rl == 0 && dtw < -(dlim * 128)) ? TC_KW : 1;\n")]),
  "neg_r31_unwind_never": (None, [(UNW, "")]),
  "neg_r31_unwind_always": (None, [(UNW, "               (rl == 1 || rl != 1) ||\n")]),
  "neg_r31_unwind_wrong_sign": (None, [(UNW, UNW.replace("ST->d_pre * tw > 0", "ST->d_pre * tw < 0"))]),
  "neg_r31_unwind_any_output": (None, [(UNW, UNW.replace("dtw < 0 && ", ""))]),
  # the integrator rules (ERRATA Q6): the fast unwind in stage_loop, the zero-crossing clamp in stage_shaper
  "neg_r31_i_fast_removed": (None, [("      step = step * I_FAST;\n", "      step = step * 1;\n")]),
  "neg_r31_i_fast_no_zero_stop": (None, [("      if ((int64_t)i * (int64_t)(i + step) < 0) step = -i;\n", "")]),
  "neg_r31_i_fast_wrong_sign": (None, [(IFC, IFC.replace("(int64_t)i * (int64_t)e < 0", "(int64_t)i * (int64_t)e > 0"))]),
  "neg_r31_i_zc_removed": (None, [(IZC, IZC.replace("ssat(ST->i_q16, I_ZC * Q16)", "ST->i_q16"))]),
  "neg_r31_i_zc_ungated": (None, [(IZC, IZC.replace(" && (v > vf || v < -vf))", " && (vf || 1))"))]),
  "neg_r31_i_zc_on_zero": (None, [(IZC, IZC.replace("(int64_t)r < 0 &&", "(int64_t)r <= 0 &&"))]),
})
# revision 3.2 (the fast frame on ADDR_FB_FAST, 0x219): the checksum left on the old ID (spec control R32OldId in
# tests/test_rev27.py), killed by the golden named in test_neg_direct.MUT32
CONTROLS.update({
  "neg_r32_old_id": ("R32OldId", [("  b[7] = (uint8_t)tx_checksum(ADDR_FB_FAST, b);\n", "  b[7] = (uint8_t)tx_checksum(0x6B2, b);\n")]),
})
# revision 3.2 P1 (the THETA trim, ERRATA N6): spec controls P1WrongApplySpeed, P1NoClamp, P1MonitorTrimmed,
# P1NoUnlatchReset in tests/test_rev27.py, each killed by the golden named in test_neg_direct.MUT32
TRIM_LEARN = ("  if (quiet) trim = ssat(trim + ssat(rtz((ssat(in->sas - theta16, TRIM_MAX >> 16) * Q16 - trim) * TRIM_K_TAU, 16), "
              "TRIM_SLEW), TRIM_MAX);\n")
CONTROLS.update({
  "neg_r32_trim_apply_20": ("P1WrongApplySpeed", [("sat((v - TRIM_V0) * TRIM_K_RECIP", "sat((v - (TRIM_V0 >> 1)) * TRIM_K_RECIP")]),
  "neg_r32_trim_no_clamp": ("P1NoClamp", [("  int32_t trim = ssat(ST->trim_q16, TRIM_MAX);\n", "  int32_t trim = ST->trim_q16;\n"),
                                          (TRIM_LEARN, TRIM_LEARN.replace("trim = ssat(trim + ", "trim = trim + ")
                                           .replace("TRIM_SLEW), TRIM_MAX);", "TRIM_SLEW);"))]),
  "neg_r32_trim_monitor": ("P1MonitorTrimmed", [
    ("  } else if (iabs(theta16 - sas, 0x7FFFFFFF) > mm_tol(in)) {\n",
     "  } else if (iabs(theta16 + rtz(ST->trim_app, 8) - sas, 0x7FFFFFFF) > mm_tol(in)) {\n"),
    ("    dc = iabs(theta16 - sas, 0x7FFFFFFF) > CAL_S32(CAL_latch_tol16)",
     "    dc = iabs(theta16 + rtz(ST->trim_app, 8) - sas, 0x7FFFFFFF) > CAL_S32(CAL_latch_tol16)")]),
  "neg_r32_trim_no_reset": ("P1NoUnlatchReset", [("  ST->trim_q16 = 0;\n", "")]),
})


def main():
  if sys.argv[1] == "--list":
    names = list(CONTROLS)
    if "--rev25" in sys.argv:
      names = names[names.index("neg_no_before_use25"):names.index("neg_slot_no_sat")]
    if "--rev26" in sys.argv:
      names = names[names.index("neg_sat_nondirectional"):]
    if "--rev261" in sys.argv:
      names = names[names.index("neg_kv_dropped"):names.index("neg_wop_hist_stale")]
    if "--rev262" in sys.argv:
      names = names[names.index("neg_wop_hist_stale"):names.index("neg_ff_clamp_missing")]
    if "--rev263" in sys.argv:
      names = names[names.index("neg_ff_clamp_missing"):names.index("neg_slew_mon_off")]
    if "--rev264" in sys.argv:
      names = names[names.index("neg_slew_mon_off"):names.index("neg_r27_rate_rounds_up")]
    if "--rev27" in sys.argv:
      names = names[names.index("neg_r27_rate_rounds_up"):]
    if "--rev28" in sys.argv:
      names = names[names.index("neg_r28_selfcheck_removed"):]
    if "--rev29" in sys.argv:
      names = names[names.index("neg_r29_stall_table_28"):]
    if "--rev30" in sys.argv:
      names = names[names.index("neg_r30_stall_removed"):]
    if "--rev31" in sys.argv:
      names = names[names.index("neg_r31_ff_dlim_removed"):names.index("neg_r32_old_id")]
    if "--rev32" in sys.argv:
      names = names[names.index("neg_r32_old_id"):]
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
