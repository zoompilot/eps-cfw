"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Writes the files that the C code and the linker take from the spec, so that no constant is typed twice:

  gen_consts.h              every constant and table of the C code, and struct cave_state with a check of each offset
  gen_snapshot.h            compile-time checks that struct tick_in and struct seed_in have the fields that the spec reads
  gen_layout.ld             addresses for cave.ld, which links region 1
  gen_entries.ld, .txt      the two entries at their fixed addresses, for cave.ld and for the checks
  gen_region3.ld            links region 3 and region 1's tail
  gen_region2.ld            links regions 2 and 4
  cave_all.ld               links all regions into one file, cave.elf
  gen_call_literals.txt     the words of region 1 that assemble.py changes, one per line:
                            address, old function, old value, new function, the function that the word belongs to

usage: python3 -I gen_consts.py
  EPS_SPEC_DIR      the spec (default: spec/ next to firmware/)
  EPS_STOCK_IMAGE   your own backup of the stock flash. The CAN send function and its tables are looked up in it.
  CAVE_GEN_DIR      where the files go (default: firmware/out/gen; build.sh uses the build's own folder)
"""
import hashlib
import os
import struct
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
FW = os.path.dirname(HERE)
SPEC = os.path.abspath(os.environ.get("EPS_SPEC_DIR") or os.path.join(os.path.dirname(FW), "spec"))
GEN = os.path.abspath(os.environ.get("CAVE_GEN_DIR") or os.path.join(FW, "out", "gen"))
IMG = os.environ.get("EPS_STOCK_IMAGE", "")
STOCK_SHA256 = "a7cb3861d8477bf17005695272feeb0a875b9ddba7be82d2e68b6358f7d6528c"
sys.path[:0] = [HERE, SPEC]
import consts as C  # noqa: E402
import engage_seed as ES  # noqa: E402
import entries as ENT  # noqa: E402
import reference_model as AR  # noqa: E402

SPEC_SHA = C.spec_sha256()
SIZES = {"u8": 1, "s8": 1, "u16": 2, "s16": 2, "u32": 4, "s32": 4, "b8": 8}
CTYPE = {"u8": "uint8_t", "s8": "int8_t", "u16": "uint16_t", "s16": "int16_t", "u32": "uint32_t", "s32": "int32_t"}
SNAP_CTYPE = {"u8": (1, 0), "u16": (2, 0), "s16": (2, 1), "u32": (4, 0)}      # kind: (bytes, signed)
# State fields that the C struct holds as one array: name -> length. The spec names them name0, name1, ...
STATE_ARRAYS = {"wop_h": 11}

# The C code was written and tested with these values of the spec. Some are built into it: a shift, the size of a table,
# the order of a list. A spec with another value is refused, so that nobody gets firmware that quietly differs from its
# spec. To change one, first read the C code that uses it, then change the value here too.
EXPECTED = {
  # identity and layout
  "BUILD_ID_R1": 0x14, "BUILD_ID": 0x16, "LAYOUT_VERSION": 5, "CAL_VERSION": 12,
  "CAL_ADDR": 0x4F00C, "CAL_LENGTH": 4084, "STATE_SIZE": 0x200, "STATE_USED": 0x100, "TK_KEEP_OFF": 0x1FC,
  "R2_GUARD_LO": 0x5B1CC, "R2_ORG": 0x5B1DC, "R2_END": 0x5BFE4, "CAL53_ADDR": 0x5BFE4, "CAL53_LENGTH": 12,
  "R2_GUARD_HI": 0x5C000,
  "R3_GUARD_LO": 0x5749E, "R3_ORG": 0x574B0, "R3_END": 0x57BA0, "CAL6_ADDR": 0x57BA0, "CAL6_LENGTH": 72,
  "R3_GUARD_HI": 0x57C00,
  "CAL6_MAGIC": 0x43363043, "QUAL_SETS": 0x7FE, "V53_WORDS": ("v53_en", "set_mask"),
  # CAN and telemetry
  "ADDR_FB_FAST": 0x219, "ADDR_FB_SLOW": 0x6B3, "TX_ID_SITE": 0x42C78, "TX_ID_PATCH": bytes.fromhex("0864"),
  "ID_AT_LIMIT": 8, "PAGE_TRIM": 4, "R_SLEW": 14, "R_TRACK_FAULT": 15,
  # the enable bits and the check of the motor control loop
  "EN_J": 2, "EN_S": 4, "EN_G": 8, "EN_K": 16, "EN_T": 32, "EN_M": 128, "EN_ALL": 2047, "V53F_ALL": 127,
  "MEAS_PASS": 15, "TCNT_1": 0xFFFF8386, "K_CONF_MIN": 100, "K_OFF_MAX": 24000, "K_MOVED16": 24,
  # the control law and its limits
  "N_SPD": 6, "SPD_AXIS_CODE": (0, 40, 80, 120, 160, 240), "AXIS6": (40, 80, 90, 120, 160, 240),
  "RL_Q10_MAX": 5296, "MON_LIM": 5296, "RL_RELEASE_D_MAX": 8, "SCRUB_HALFWORDS": 64, "HAND_OVER_TICKS": 350,
  "I_FAST": 4, "I_FAST_E_A": 320, "I_ZC": 100, "E_INT_SAT": 160, "WOP_NH": 11, "WOP_FIR_SHIFT": 6,
  "STALL_W": 80, "STALL_E_A": 800, "STALL_STEP": 8, "STALL_DECAY": 32, "STALL_LEAD": 8, "LATCH_AVG_SHIFT": 4,
  "DR_N": 250, "DR_ADD16": 24, "TC_HOLD_T": 384, "TC_CTR_BOUND": 251, "TC_TRIPS_MAX": 2, "GATE_TOL16": 36,
  "TC_BAND_A": (3200, 1600, 800, 480, 400, 240), "TC_STALL_A": (0, 6400, 960, 544, 544, 480),
  "TC_FRAC_Q8": 179, "TC_KW": 2, "TC_V0": 12, "TC_W": 16, "AST_DB": 480,
  "TRIM_V_LEARN": 110, "TRIM_W": 16, "TRIM_T": 77, "TRIM_SLOT": 300, "TRIM_K_TAU": 26, "TRIM_SLEW": 210,
  "TRIM_MAX": 16 << 16, "TRIM_V0": 80, "TRIM_K_RECIP": 1093, "TRIM_Q15": 1 << 15,
  # the raised torque: its limits, the envelope, the runaway checks and the second computation
  "D_LIMIT_V6_MAX": 2208, "MON6": (12818, 9031, 8157, 5535, 5296, 5296), "SEAM_LAG": 4, "BACK_A": 220,
  "TWIN_MARGIN_A": 160, "AW_EV": 90000, "TC_HT": 250, "TC_HD": 4, "TC_WA_OFF": 0x7FFF, "WARN_HOLD": 640,
  "CLAMP_SPEED_MARGIN_RAW": 4, "SEC_TURN16": 6400, "FAC_K": 1654, "FAC_KL": 552, "FAC_G_MIN": 64, "FAULT_LKAS": 0x200,
  # the rules between calibration words, in the order in which cross_ok tests them
  "CROSS_RULES": ("spd_axis_order", "spd_recip", "ff_knee_recip", "g_pair", "release_bound", "hand_over", "ffcap_le_auth",
                  "taper_le_cap", "clamp_le_cap", "cap_slope", "auth_at_limit", "spd_axis_fixed"),
}
# The same for the state block: name -> (offset, kind). The emulator and the telemetry tools use these offsets too.
EXPECTED_STATE = {
  "mon_slot": (0x086, "s16"), "mon_cmp": (0x088, "u16"), "hands": (0x0A4, "u8"), "hand_ctr": (0x0A5, "u8"),
  "h_ctr": (0x0A6, "u8"), "blend": (0x0A8, "s32"), "gh": (0x0AC, "s32"), "tc_ctr": (0x0B0, "u16"),
  "tcf": (0x0B2, "u8"), "tc_trips": (0x0B3, "u8"), "dr_ctr": (0x0B4, "u8"), "s_fall": (0x0B5, "u8"),
  "stall_s": (0x0B6, "s16"), "latch_sum": (0x0B8, "s16"), "trim_q16": (0x0BC, "s32"), "trim_app": (0x0C0, "s16"),
  "trim_learn": (0x0C2, "u8"), "tele_ix": (0x0C3, "u8"), "auth_n": (0x0C4, "u8"), "set_id": (0x0C5, "u8"),
  "v53e": (0x0C6, "u8"), "spd_first": (0x0C7, "u8"), "v53e_hi": (0x0C8, "u8"), "lo6": (0x0C9, "u8"),
  "lim6": (0x0CA, "s16"), "fp_b": (0x0CC, "s32"), "c6_ok": (0x0D0, "u8"), "c6_ix": (0x0D1, "u8"),
  "c6_acc": (0x0D2, "u16"), "env_z": (0x0D4, "s32"), "env_k": (0x0D8, "u16"), "rel_x": (0x0DA, "u8"),
  "v6f": (0x0DB, "u8"), "env_w": (0x0DC, "u32"), "rl_hi": (0x0E0, "s16"), "away": (0x0E2, "s16"),
  "far": (0x0E4, "s16"), "far_s": (0x0E6, "s16"), "warn": (0x0E8, "s16"), "rb_n": (0x0EA, "u8"),
  "rq_n": (0x0EB, "u8"), "ang_f": (0x0EC, "s32"), "tk": (0x1FC, "u8"), "tk_cmp": (0x1FD, "u8"), "v53f": (0x1FE, "u8"),
  **{f"wop_h{k}": (0x08C + 2 * k, "s16") for k in range(11)},
}

# The constants of gen_consts.h that go in under the spec's own name.
STOCK_RAM = """
  P P_CTR P_REQ P_P8 P_PA P_PC P_ERR P_RX P_ERR_CTR_REPEAT P_ERR_CHECKSUM P_RX_NEW LK_STATE LK_TORQUE_ON
  LK_VARIANT FAULT_WORD FAULT_MASK SPEED SPEED_MAX_RAW M_REL M_ABS ABS_OK_B ABS_OK_W ABS_BAD_B SAS SAS_INVALID
  MOTOR_W DRIVER_T G_ADDR FADE_STATE FADE_GAIN FADE_INTEG FADE_FULL_GAIN FADE_FULL_INTEG BUZZ_FLAG SLOT STOCK_LIM
  STOCK_TABLE_MAX MOTOR_CMD SPEED_TARGET SPEED_BAD SPEED_SUBST_RAW TICK_T0 TICK_C50 CRC_PTR_B STOCK_OUT_CLAMP
  STOCK_OVR_CNT"""
MOTOR_CONTROL = """
  REQ_WORD REQ_TEST MIDPT_ARM LIMP_BIT MODE_E0 MODE_E45 SVC_FCFD SVC_A45A CCP_FLAGS CCP_CONNECTED CCP_UNLOCK
  CONFIG_WORD CONFIG_ERASED SET_ID ASSIST_MODE SET_OFF_A488 SET_OFF_A490 SET_STRIDE_A488 SET_STRIDE_A490 SET_MAX
  SET_MASK_ALL FINE_BAD M_OFFSET K_CONF_MIN K_OFF_MAX K_MOVED16 MEAS_PASS TCNT_1 CAL53_ADDR CAL53_MAGIC EN_J
  EN_S EN_G EN_K EN_T EN_M EN_ALL EN_INHIBIT V53F_MODE V53F_SERVICE V53F_SET_BAD V53F_FINE_BAD V53F_LIMP V53F_ALL"""
LAYOUT = """
  R1_CODE_END R1T_ORG R1T_END CLAMP_WORD R2_ORG R2_END R3_ORG R3_END R4_ORG R4_END CAL6_ADDR CAL6_LENGTH
  CAL6_WORDS CAL6_MAGIC CAL6_W_MAGIC CAL6_W_MASK CAL6_W_CEIL CAL6_W_LIM CAL6_W_TCWA CAL6_W_SUM"""
RAISED_TORQUE = """
  QUAL_SETS STK_FLOOR L_FALLBACK D_LIMIT_V6_MAX ROM_LIM_KNOT PAGE_LIMIT REL_STEP_D REL_FAST_D
  REL_SLOW_D REL_X_SLOW REL_S_MAX REL_T0 REL_TICKS_MAX ENV_MIN_A TWIN_MARGIN_A ENV_K_240 ENV_R2_MAX RATE_K_Q16
  RATE_OFF V6F_RAISED V6F_ZONE V6F_TWIN V6F_OUT V6F_ON GAP_V_RAW AW_EV FAR_LO FAR_HI FAR_HI_ALONG FAR_HAND
  FAR_V_RAW FAR_SLOT FAR_N WARN_N WARN_HOLD LEAD_X_MAX LEAD_NEW BACK_A TC_HT TC_HD RQ_CELL DAMP_CELL FAULT_LKAS
  WRONG_WIN RQ_ARM RQ_LIM SPD_SCALE SPD_SCALE_OK SEAM_OFF SEAM_ON SEAM_LAG SEC_TURN16 FAC_VL FAC_KL FAC_V0 FAC_V1
  FAC_T0 FAC_K FAC_G_MIN"""
STATE_AND_CAL_CHECKS = "CRC_B_LO CRC_B_STEP CRC_B_HI TICK_CNT TICK_C50_PERIOD CALL_DT_MAX SCRUB_HALFWORDS RATE_CAP_Q8"
HOOK_AND_STATE = """
  HOOK_LITERAL LKAS_OUTPUT CAVE_START CAL_ADDR STATE_BASE STATE_SIZE STATE_MAGIC LAYOUT_VERSION SEED_PERMIT_YES"""
SEED = """
  SEED_HOOK_LITERAL SEED_HOOK_STOCK SEED_CALL_SITE DEB_CTR DEB_LIMIT GATE_SPEED_MIN GATE_SPEED_MAX DROP_SPEED
  SEED_BASE SEED_SIZE SEED_MAGIC SEED_K_FRAMES SEED_FRESH_TICKS SEED_N_MIN SEED_N_OFF SEED_CNT_MAX"""
MESSAGES = """
  ADDR_FB_FAST ADDR_FB_SLOW REQ_ZERO MARKER MODE_STANDBY MODE_DRIVE TX_FAST_PERIOD CTR_RESTART CTR_RESTART_FRAMES
  FB_RUNNING FB_REF_LATCHED FB_ARMED FB_FAULT ID_D_SAT ID_RL_ACTIVE ID_STOCK_CLIP ID_AT_LIMIT ID_SHAPER_CLAMP
  ID_TGT_CLAMP ID_BYTE1_MASK PAGE_IDENT PAGE_LAW PAGE_LOOP PAGE_MOTOR PAGE_TRIM PAGE_SPEED"""
LAW = """
  A_PER_M16 A_PER_TGT Q16 Q8 S16_SYM GINV_SHIFT SLOT_SHIFT WOP_FIR_SHIFT WOP_NH E_INT_SAT N_SPD ROW_LEN
  RELEASE_BOUND_TICKS SPEED_SLEW_DN_Q15 SPEED_SLEW_UP_Q15 RL_Q10_MAX RL_RELEASE_D_MAX MON_G_MIN MON_G_MAX MON_LIM
  HAND_OVER_TICKS TC_CTR_BOUND TC_TRIPS_MAX TK_KEEP_OFF GATE_TOL16 DR_N DR_ADD16 TC_HOLD_T TC_FRAC_Q8 TC_KW TC_V0
  TC_W AST_DB STALL_W STALL_E_A STALL_STEP STALL_DECAY STALL_LEAD LATCH_AVG_SHIFT LATCH_AVG_N I_FAST I_FAST_E_A
  I_ZC TRIM_V_LEARN TRIM_W TRIM_T TRIM_SLOT TRIM_K_TAU TRIM_SLEW TRIM_MAX TRIM_V0 TRIM_K_RECIP TRIM_Q15"""

# struct tick_in's field for each address in the spec's SNAPSHOT, by the address's name in consts.py
TICK_IN_FIELD = {
  "P_RX": "p_rx", "P_ERR": "p_err", "P_CTR": "p_ctr", "P_PC": "p_pc", "P_REQ": "p_req", "P_P8": "p_p8", "P_PA": "p_pa",
  "LK_STATE": "lk_state", "LK_TORQUE_ON": "lk_torque_on", "LK_VARIANT": "variant", "SAS_INVALID": "sas_invalid",
  "FAULT_WORD": "fault_word", "ABS_OK_W": "abs_ok_w", "ABS_OK_B": "abs_ok_b", "ABS_BAD_B": "abs_bad_b",
  "FADE_STATE": "fade_state", "BUZZ_FLAG": "buzz", "SPEED": "speed", "M_REL": "m_rel", "M_ABS": "m_abs", "SAS": "sas",
  "MOTOR_W": "motor_w", "DRIVER_T": "driver_t", "G_ADDR": "g", "SLOT": "slot_entry", "STOCK_LIM": "stock_lim",
  "MOTOR_CMD": "motor_cmd", "SPEED_TARGET": "speed_target", "SPEED_BAD": "speed_bad", "TICK_T0": "tick_t0",
  "TICK_C50": "tick_c50", "FADE_GAIN": "fade_gain", "CRC_PTR_B": "crc_b", "STOCK_OVR_CNT": "stock_ovr",
}


def check_spec():
  """Refuse a spec that is not the one the C code was written for (EXPECTED)."""
  bad = [f"{k} is {getattr(C, k, 'missing')!r}, the C code needs {v!r}"
         for k, v in EXPECTED.items() if getattr(C, k, None) != v]
  bad += [f"state field {k} is {C.STATE_FIELDS.get(k)}, want {v}"
          for k, v in EXPECTED_STATE.items() if C.STATE_FIELDS.get(k) != v]
  deg = C.A_PER_DEG
  lists = {
    "the last three KNOT_TABLES": (C.KNOT_TABLES[-3:], ("ffcap_d", "kv_q16", "ast_a")),
    "the last three STEER_WORDS": (C.STEER_WORDS[-3:], ("law_stock_n", "tc_n", "ast_t")),
    "the order of the telemetry pages": (page_order(), (C.PAGE_LOOP, C.PAGE_MOTOR, C.PAGE_LAW, C.PAGE_TRIM, C.PAGE_MOTOR,
                                                       C.PAGE_LAW, C.PAGE_SPEED, C.PAGE_IDENT)),
    "the range of h_dmin": (C.CAL_BOUNDS["h_dmin"][:2], (0, 64)),
    "the range of law_stock_n": (C.CAL_BOUNDS["law_stock_n"][:2], (1, 350)),
    "the upper limits of rl_q10, cap_a, taper_zero_a": (
      tuple(C.CAL_BOUNDS[k][1] for k in ("rl_q10", "cap_a", "taper_zero_a")),
      (C.RL_Q10_MAX, 480 * deg, 480 * deg)),
    "the place of sum_fix": (C.CAL_OFFSETS["sum_fix"][0], C.CAL_LENGTH - 2),
    "the end of the calibration": (C.CAL_ADDR + C.CAL_LENGTH, C.CAVE_END + 1),
    "the number of call literals": (len(C.R2_LITERALS), 24),
    "set_mask and v53_en in the main calibration": (set(C.V53_WORDS) & (set(C.IO_WORDS) | set(C.CAL_OFFSETS)), set()),
  }
  bad += [f"{what}: {got}, want {want}" for what, (got, want) in lists.items() if got != want]
  if bad:
    sys.exit(f"{SPEC} is not the spec that the C code was written for:\n  " + "\n  ".join(bad))
  assert C.v6_asserts()


def page_order():
  """The order in which the slow frame's pages go out."""
  return tuple(C.PAGE_CYCLE)


def image_tx_api():
  """The CAN send function and its tables, looked up in the stock image: (address of can_transmit, {"6B2": ..., "6B3": ...})
  with the handle, buffer and mailbox of each message. Every step is checked, so another image stops here instead of
  giving wrong addresses.

  Stock's own sender at 0x22108 calls the function whose address is at 0x223F0: at 0x2219A for 0x6B2 (handle 2) and at
  0x222C4 for 0x6B3 (handle 1). That is can_transmit. Behind it are the addresses of its tables."""
  if not IMG:
    sys.exit(f"set EPS_STOCK_IMAGE to your own backup of the stock flash (sha256 {STOCK_SHA256[:16]}...)")
  b = open(IMG, "rb").read()
  assert hashlib.sha256(b).hexdigest() == STOCK_SHA256, f"{IMG} is not the stock image that this firmware is for"
  w = lambda a: struct.unpack_from(">I", b, a)[0]   # noqa: E731
  h = lambda a: struct.unpack_from(">H", b, a)[0]   # noqa: E731
  assert h(0x22192) == 0xE402 and h(0x22198) == 0xDB95 and h(0x2219A) == 0x4B0B, "stock's 0x6B2 send site moved"
  assert h(0x222C4) == 0x4B0B and h(0x222C6) == 0xE401, "stock's 0x6B3 send site moved"
  can_tx = w(0x223F0)
  assert can_tx == 0x38AA4 == C.CAN_TRANSMIT, hex(can_tx)
  ids_tab, mb_tab, ptr_tab, dlc_tab = w(0x38DB8), w(0x38DA4), w(0x38DC0), w(0x38DBC)
  assert (ids_tab, mb_tab, ptr_tab, dlc_tab) == (0x42C74, 0x42E22, 0x42C8C, 0x42C82)
  n = 7                                                  # handles
  ids = [h(ids_tab + 2 * i) >> 2 for i in range(n)]      # the table holds each ID shifted left by 2
  mailboxes = [b[mb_tab + i] for i in range(n)]
  # The image builder changes the ID of handle 2 at TX_ID_SITE from 0x6B2 to C.ADDR_FB_FAST. Here it is still stock's.
  assert ids_tab + 2 * C.TX_HANDLE_FAST == C.TX_ID_SITE
  assert h(C.TX_ID_SITE) == int.from_bytes(C.TX_ID_STOCK, "big") == 0x6B2 << 2
  out = {}
  for name, can_id, handle in (("6B2", 0x6B2, C.TX_HANDLE_FAST), ("6B3", C.ADDR_FB_SLOW, C.TX_HANDLE_SLOW)):
    assert ids.count(can_id) == 1 and ids.index(can_id) == handle, (hex(can_id), ids)
    assert b[dlc_tab + handle] == 8, f"{name} is not 8 bytes long"
    buf, mailbox = w(ptr_tab + 4 * handle), mailboxes[handle]
    assert mailboxes.count(mailbox) == 1, f"{name}'s mailbox is used by another message"
    assert buf == C.TX_BUF[handle], f"{name}: consts.TX_BUF is not the image's buffer"
    assert 0xFFF8A95E + 2 * (mailbox - 0x31) == C.TX_PEND[handle], f"{name}: consts.TX_PEND is not its mailbox's word"
    out[name] = {"handle": handle, "buf": buf, "mailbox": mailbox}
  return can_tx, out


# ---- the range table of the main calibration ----------------------------------------------------------------------------
ROW_KIND = {"s32": 0, "dmax": 1, "dmax16": 2, "u16": 3}


def range_table():
  """consts.fw_range_table() as rows (name, offset, words, index of the first word, kind, lowest, span) for struct cal_row.
  A range that the spec leaves open at the top goes up to the block's own d_max (ROW_DMAX), or d_max << 16 for i_max_q16
  (ROW_DMAX16); its span is 0 here and is worked out at use. The order of the words is that of the model's rotating
  check, Cal.range_words()."""
  rows, first = [], 0
  for name, n, lo, hi in C.fw_range_table():
    off, kind, count = C.CAL_OFFSETS[name]
    assert kind in ("s32", "u16") and count == n, (name, kind, count, n)
    lo = lo if lo is not None else (1 if name == "auth_d" else 0)
    if hi is None:
      assert kind == "s32" and 0 <= lo <= 1, name          # the check of d_max accepts nothing below 1
      k, span = ROW_KIND["dmax16" if name == "i_max_q16" else "dmax"], 0
    else:
      assert lo <= hi, name
      k, span = ROW_KIND[kind], hi - lo
    # the widths of struct cal_row's fields: offset 13 bits, words and index 8 bits
    assert -(1 << 31) <= lo < (1 << 31) and 0 <= span < (1 << 32), name
    assert 0 < n < 256 and off < (1 << 13) and first < 256, name
    rows.append((name, off, n, first, k, lo, span))
    first += n
  assert first < 256
  assert [(r[0], i) for r in rows for i in range(r[2])] == AR.Cal.range_words(), "the order differs from the spec's"
  return rows


def scrub6_lists(rows, ix, a):
  """What scrub_v6 checks on every tick, from the same rows: the single words of STEER_WORDS as runs of neighbours
  (first row, first word, words), then i_max_q16, the speed axis, the tables over speed and the reciprocals of the axis."""
  single = sorted((ix[n] for n in C.STEER_WORDS if rows[ix[n]][2] == 1), key=lambda k: rows[k][1])
  assert all(rows[k][4] == 0 and 0 <= rows[k][6] < 1 << 31 for k in single)
  runs, i = [], 0
  while i < len(single):
    j = i
    while j + 1 < len(single) and single[j + 1] == single[j] + 1 and rows[single[j + 1]][1] == rows[single[j]][1] + 4:
      j += 1
    runs += [single[i], rows[single[i]][1] >> 2, j - i + 1]
    i = j + 1
  assert all(0 <= x < 256 for x in runs)
  assert sorted(n for n in C.STEER_WORDS if rows[ix[n]][2] > 1) == ["i_max_q16", "spd_axis"]
  i_max, axis, recip = (rows[ix[n]] for n in ("i_max_q16", "spd_axis", "spd_recip_q16"))
  assert i_max[2] == axis[2] == C.N_SPD and i_max[4:6] == (2, 0) and axis[4] == 0 and recip[2] == C.N_SPD - 1
  assert all(rows[ix[n]][2] == C.N_SPD and rows[ix[n]][4] in (0, 1) and rows[ix[n]][6] < 1 << 31 for n in C.KNOT_TABLES)
  a(f"#define SCRUB6_RUNS   {init_list(runs)}")
  a(f"#define SCRUB6_AXIS   {axis[5]}u, {axis[6]}u")
  a(f"#define SCRUB6_KNOTS  {init_list(ix[n] for n in C.KNOT_TABLES)}")
  a(f"#define SCRUB6_RECIP  {recip[5]}u, {recip[6]}u")
  a(f"#define R1_CAL_ROWS   {C.R1_CAL_ROWS:#x}  /* where region 1 keeps CAL_ROWS_INIT (cal_rows) */")


# ---- gen_consts.h -------------------------------------------------------------------------------------------------------
def init_list(xs):
  return "{ " + ", ".join(str(x) for x in xs) + " }"


def consts_header(can_tx, tx):
  L = []
  a = L.append

  def d(name, val, comment=""):
    v = f"0x{val:X}" if isinstance(val, int) and val >= 0 else f"({val})"
    a(f"#define {name:28s} {v}" + (f"  /* {comment} */" if comment else ""))

  def section(title, names=""):
    a("")
    a(f"/* ---- {title} ---- */")
    for n in names.split():
      d(n, getattr(C, n))

  rel = os.path.relpath(SPEC, os.path.dirname(FW))
  a("/*")
  a(" * GENERATED by firmware/gen/gen_consts.py from the spec and the stock image. Do not edit.")
  a(f" * spec dir {SPEC if rel.startswith('..') else rel}")          # the image builder reads this line and the next
  a(f" * spec sha256 {SPEC_SHA}")
  a(" */")
  a("#ifndef GEN_CONSTS_H")
  a("#define GEN_CONSTS_H")
  section("stock RAM that we read or write", STOCK_RAM)
  section("stock's motor control, service modes and assist setting; the enable block", MOTOR_CONTROL)

  section("regions 2, 3 and 4, region 1's tail, and the raised-torque block", LAYOUT)
  section("raised torque and the checks around it", RAISED_TORQUE)
  for i, k in enumerate(C.LIMIT_SUBPAGES):
    d(f"LIMIT_SUBPAGE{i}", k, "value of tele_ix & 7 at which page TRIM's turn carries page LIMIT")
  a(f"#define AXIS6_INIT     {init_list(C.AXIS6)}  /* speeds of the ceiling, 0.5 km/h */")
  a(f"#define RECIP6_INIT    {init_list(C.RECIP6)}  /* floor(2^16 / width) of its segments */")
  a(f"#define STK6_INIT      {init_list(C.STK6)}  /* stock's torque limit at these speeds, at least STK_FLOOR */")
  a(f"#define ENV_K_T_INIT   {init_list(C.ENV_K_T)}  /* by min(w >> 8, 19) */")
  for i, v in enumerate(C.AXIS6):
    d(f"AXIS6_{i}", v)
  a("/* the raised-torque block, word by word: a word w is valid if (uint32_t)(w - first) <= second */")
  a("#define CAL6_RULES_INIT { \\")
  for k, (lo, span) in enumerate(C.CAL6_RULES):
    a(f"  {{0x{lo & 0xFFFFFFFF:08X}u, 0x{span:08X}u}},  /* word {k} */ \\")
  a("}")

  section("time between calls, stock's background CRC, checks of the state block", STATE_AND_CAL_CHECKS)
  assert AR.STATE_BOOLS == ("mode_class", "armed", "steering", "law_latched", "ref_latched"), AR.STATE_BOOLS
  assert all(0 <= f < 32 for f in AR.STATE_FAULTS)
  d("R_Q8_BOUND", AR.R_Q8_BOUND, "largest |r_q8|")
  d("TGT_ACC_BOUND", 8192 * C.A_PER_TGT, "largest |tgt_acc|")
  d("REF_M16_BOUND", 2 * (1 << 15), "largest |ref_m16|")
  d("STATE_FAULT_MASK", sum(1 << f for f in set(AR.STATE_FAULTS)), f"bit f is set if fault may be f: {AR.STATE_FAULTS}")

  section("the ranges of the main calibration's words (range_table() in gen_consts.py)")
  rows = range_table()
  ix = {r[0]: k for k, r in enumerate(rows)}
  n_words = sum(r[2] for r in rows)
  assert C.RANGE_WORDS_PER_CALL < n_words
  d("N_CAL_ROWS", len(rows))
  d("N_CAL_WORDS", n_words)
  d("RANGE_WORDS_PER_CALL", C.RANGE_WORDS_PER_CALL, "words of the rotating check on each tick")
  for k, v in ROW_KIND.items():
    d(f"ROW_{k.upper()}", v)
  a("#define CAL_ROWS_INIT { \\")
  for name, off, n, first, k, lo, span in rows:
    a(f"  {{{lo}, {span}u, 0x{off | (k << 13):04X}, {n}, {first}}},  /* {name}: off 0x{off:X}, kind {k} */ \\")
  a("}")
  a("/* the row of each word */")
  a(f"#define CAL_WORD_ROW_INIT {init_list(k for k, r in enumerate(rows) for _ in range(r[2]))}")
  a("/* rows that are checked before use: on every tick, on every tick that steers, and at the two speeds in use */")
  for nm, names in (("IO", C.IO_WORDS), ("STEER", C.STEER_WORDS), ("KNOT", C.KNOT_TABLES)):
    d(f"N_{nm}_ROWS", len(names))
    a(f"#define {nm}_ROWS_INIT {init_list(ix[n] for n in names)}  /* {' '.join(names)} */")
  d("ROW_SPD_RECIP", ix["spd_recip_q16"])
  scrub6_lists(rows, ix, a)

  section("hook, main entry, state block", HOOK_AND_STATE)
  d("BUILD_ID", C.BUILD_ID_R1, "region 1's own frame_slow sends this; frame_slow_v53 puts BUILD_ID_V6 over it")
  d("BUILD_ID_V6", C.BUILD_ID)
  section("engage_seed.c and its entry", SEED)
  assert len(C.F211) == 3 and set(C.ALLOWED_SEED_STOCK_WRITES) == {C.DEB_CTR}
  for i, addr in enumerate(C.F211):
    d(f"F211_{i}", addr)
  for k, (off, kind) in C.SEED_FIELDS.items():
    d(f"SEED_F_{k.upper()}", off, kind)

  section("CAN messages and telemetry pages", MESSAGES)
  pages = page_order()
  assert len(pages) & (len(pages) - 1) == 0, "the number of pages has to be a power of two: the index wraps with a mask"
  d("N_PAGES", len(pages))
  d("PAGE_MASK", len(pages) - 1)
  a(f"#define PAGE_SEQ_INIT {init_list(pages)}")
  reasons = sorted(k for k in dir(C) if k.startswith("R_") and isinstance(getattr(C, k), int))
  section("reasons for not steering", " ".join(reasons))

  section("the control law", LAW)
  assert len(C.WOP_FIR_W) == C.WOP_NH + 1 and all(0 < w < 128 for w in C.WOP_FIR_W)
  assert sum(C.WOP_FIR_W) == 1 << C.WOP_FIR_SHIFT
  a(f"#define WOP_FIR_W_INIT {init_list(C.WOP_FIR_W)}")
  a(f"#define TC_BAND_A_INIT {init_list(C.TC_BAND_A)}")
  a(f"#define TC_STALL_A_INIT {init_list(C.TC_STALL_A)}")
  a(f"#define SPD_AXIS_CODE_INIT {init_list(C.SPD_AXIS_CODE)}")

  section("the main calibration at CAL_ADDR, big endian: CAL_<name> is the byte offset", "CAL_MAGIC CAL_VERSION CAL_LENGTH")
  for name, kind, n, off in C.CAL_LAYOUT:
    a(f"#define CAL_{name:24s} 0x{off:04X}  /* {kind} x {n} */")
  assert C.CAL_LENGTH % 2 == 0
  d("CAL_HALFWORDS", C.CAL_LENGTH // 2)

  section("stock's CAN send function, looked up in the stock image")
  d("CAN_TRANSMIT", can_tx, "can_transmit(handle), result in r0")
  d("TX_HANDLE_6B2", tx["6B2"]["handle"], f"mailbox 0x{tx['6B2']['mailbox']:X}")
  d("TX_BUF_6B2", tx["6B2"]["buf"])
  d("TX_PEND_6B2", C.TX_PEND[tx["6B2"]["handle"]], "0xFFFF while the mailbox is free")
  d("TX_HANDLE_6B3", tx["6B3"]["handle"], f"mailbox 0x{tx['6B3']['mailbox']:X}")
  d("TX_BUF_6B3", tx["6B3"]["buf"])
  a("")
  a("#ifndef __ASSEMBLER__")
  a("#include <stdint.h>")
  a("#include <stddef.h>")
  state_struct(a)
  a("#endif")
  a("")
  a("#endif")
  return L


def state_struct(a):
  """struct cave_state: consts.STATE_FIELDS at their exact offsets, so that the block in RAM can be compared byte for byte
  with the model's."""
  fields = sorted(C.STATE_FIELDS.items(), key=lambda kv: kv[1][0])
  member = {name: name for name, _ in fields}
  for base, n in STATE_ARRAYS.items():
    off0, kind0 = C.STATE_FIELDS[f"{base}0"]
    assert all(C.STATE_FIELDS[f"{base}{k}"] == (off0 + k * SIZES[kind0], kind0) for k in range(n)), base
    assert f"{base}{n}" not in C.STATE_FIELDS, base
    member.update({f"{base}{k}": f"{base}[{k}]" for k in range(n)})
  a("")
  a("struct cave_state {")
  pos = pad = 0
  for name, (off, kind) in fields:
    size = SIZES[kind]
    assert off >= pos and off % min(size, 4) == 0, f"{name}: overlaps the field before it, or is misaligned"
    in_array = member[name] != name
    if in_array and not member[name].endswith("[0]"):
      assert off == pos, name
      pos = off + size
      continue                                # declared with its element 0
    if off > pos:
      a(f"  uint8_t _pad{pad}[{off - pos}];")
      pad += 1
    if in_array:
      base = member[name][:-3]
      a(f"  {CTYPE[kind]} {base}[{STATE_ARRAYS[base]}];")
    else:
      a(f"  uint8_t {name}[8];" if kind == "b8" else f"  {CTYPE[kind]} {name};")
    pos = off + size
  # The last word holds the count of trips, which is kept when the rest of the block is cleared (TK_KEEP_OFF).
  assert all(off + SIZES[kind] <= C.STATE_USED or off >= C.TK_KEEP_OFF for _, (off, kind) in fields)
  assert C.STATE_USED <= C.TK_KEEP_OFF and pos <= C.STATE_SIZE
  a(f"  uint8_t _tail[{C.STATE_SIZE - pos}];")
  a("};")
  a(f"_Static_assert(sizeof(struct cave_state) == {C.STATE_SIZE}, \"state block size\");")
  for name, (off, _) in fields:
    a(f"_Static_assert(offsetof(struct cave_state, {member[name]}) == 0x{off:03X}, \"{name}\");")


# ---- gen_snapshot.h -----------------------------------------------------------------------------------------------------
def snapshot_header():
  """Compile-time checks that struct tick_in (cave.h) is the spec's SNAPSHOT and struct seed_in its SEED_SNAPSHOT: the same
  fields in the same order, with the same width and sign."""
  seed = lambda name: C.SEED_BASE + C.SEED_FIELDS[name][0]      # noqa: E731
  state = lambda name: C.STATE_BASE + C.STATE_FIELDS[name][0]   # noqa: E731
  tick_in = {getattr(C, k): f for k, f in TICK_IN_FIELD.items()}
  tick_in.update({seed("magic"): "seed_magic", seed("count"): "seed_count", seed("count") + 2: "seed_count_cmp"})
  assert len(tick_in) == len(TICK_IN_FIELD) + 3
  seed_in = {C.LK_STATE: "lk_state", C.F211[0]: "f211_0", C.F211[1]: "f211_1", C.F211[2]: "f211_2",
             C.SPEED_BAD: "speed_bad", C.DEB_CTR: "deb_ctr", C.P_RX: "p_rx", C.P_ERR: "p_err", C.P_CTR: "p_ctr",
             C.P_PC: "p_pc", C.P_REQ: "p_req", C.P_P8: "p_p8", C.TICK_C50: "tick_c50", state("magic"): "main_magic",
             state("permit"): "permit", state("permit_cmp"): "permit_cmp"}
  L = ["/* GENERATED by firmware/gen/gen_consts.py from the spec's SNAPSHOT and SEED_SNAPSHOT. Do not edit. */",
       "#ifndef GEN_SNAPSHOT_H", "#define GEN_SNAPSHOT_H"]
  for name, fields, snapshot in (("tick_in", tick_in, AR.SNAPSHOT), ("seed_in", seed_in, ES.SEED_SNAPSHOT)):
    assert len(fields) == len(snapshot), f"struct {name} and the spec's snapshot differ in the number of fields"
    pos = 0
    for addr, kind in snapshot:
      f, (n, signed) = fields[addr], SNAP_CTYPE[kind]
      pos = (pos + n - 1) // n * n
      expr = f"((struct {name} *)0)->{f}"
      L.append(f"_Static_assert(offsetof(struct {name}, {f}) == {pos} && sizeof({expr}) == {n} && "
               f"((__typeof__({expr}))-1 < 0) == {signed}, \"{name}.{f} is not the spec's 0x{addr:08X} {kind}\");")
      pos += n
    L.append(f"#define {'SEED_' if name == 'seed_in' else ''}SNAPSHOT_BYTES {pos}")
  return L + ["#endif"]


# ---- linker scripts -----------------------------------------------------------------------------------------------------
NO_RAM = """  .data_forbidden 0xFFF85D00 (NOLOAD) :
  { *(.data .data.* .sdata .sdata.* .got .got.* .ctors .dtors .init_array .fini_array) }
  .bss_forbidden 0xFFF85E00 (NOLOAD)  : { *(.bss .bss.* .sbss .sbss.* COMMON) }
  /DISCARD/ : { *(.comment) *(.note .note.*) *(.eh_frame) *(.debug*) }
}
ASSERT(SIZEOF(.data_forbidden) == 0 && SIZEOF(.bss_forbidden) == 0, ".data or .bss is not allowed (cave.h)");"""


def memory(*regions):
  rows = [f"  {name} (rx) : ORIGIN = 0x{lo:X}, LENGTH = 0x{hi - lo:X}" for name, lo, hi in regions]
  return "\n".join(["MEMORY", "{", *rows, "}"])


def linker_scripts(ents):
  """{file name: text}. The code windows are the MEMORY regions, so the linker refuses code that does not fit."""
  gen = "/* GENERATED by firmware/gen/gen_consts.py. Do not edit. {} */"
  r2, r3, r4 = ("CODE2", C.R2_ORG, C.R2_END), ("CODE3", C.R3_ORG, C.R3_END), ("CODE4", C.R4_ORG, C.R4_END)
  layout = [gen.format("Addresses for cave.ld."),
            f"CAVE_CODE_ORG = 0x{C.CAVE_START:X};",
            f"CAVE_CAL_ORG  = 0x{C.CAL_ADDR:X};",
            f"stock_su      = 0x{C.SEED_HOOK_STOCK:X};   /* the stock function that the seed entry calls first */"]
  layout += [f"ASSERT({e['symbol']} == 0x{e['org']:X}, \"entry {e['name']} ({e['symbol']}) is not at 0x{e['org']:X}\");"
             for e in ents]
  layout += [memory(("CODE", C.CAVE_START, C.CAL_ADDR))]
  entry_places = [gen.format("The entry sections at fixed offsets in .text.")]
  for e in ents:
    entry_places += [f". = 0x{e['org'] - C.CAVE_START:X};", f"KEEP(*({e['section']}))"]
  head = ["OUTPUT_FORMAT(\"elf32-sh\")", "OUTPUT_ARCH(sh)"]
  region2 = [gen.format("Regions 2 and 4."), *head, "ENTRY(_fw_tick_body_v53)", memory(r2, r4), "SECTIONS", "{",
             f"  .text2 0x{C.R2_ORG:X} : {{ *(.text .text.*) }} > CODE2",
             "  .rodata2 ALIGN(4) : { *(.rodata .rodata.*) } > CODE2",
             f"  .text4 0x{C.R4_ORG:X} : {{ *(.text4) }} > CODE4", NO_RAM]
  region3 = [gen.format("Region 3 and region 1's tail."), *head, "ENTRY(_g_ok_v6)",
             memory(r3, ("CODE1T", C.R1T_ORG, C.R1T_END)), "SECTIONS", "{",
             f"  .text1t 0x{C.R1T_ORG:X} : {{ *(.text1t) }} > CODE1T",
             f"  .text3 0x{C.R3_ORG:X} : {{ *(.text .text.*) }} > CODE3",
             "  .rodata3 ALIGN(4) : { *(.rodata .rodata.*) } > CODE3", NO_RAM]
  # build.sh renames the sections of the objects of regions 2 and 3 for this link, or cave.ld would take them
  everything = [gen.format("All regions in one file."), "INCLUDE cave.ld", memory(r2, r3, r4), "SECTIONS", "{",
                f"  .text1t 0x{C.R1T_ORG:X} : {{ *(.text1t) }} > CODE",
                f"  .text2 0x{C.R2_ORG:X} : {{ *(.text2) }} > CODE2", "  .rodata2 ALIGN(4) : { *(.rodata2) } > CODE2",
                f"  .text4 0x{C.R4_ORG:X} : {{ *(.text4) }} > CODE4",
                f"  .text3 0x{C.R3_ORG:X} : {{ *(.text3) }} > CODE3", "  .rodata3 ALIGN(4) : { *(.rodata3) } > CODE3", "}"]
  return {"gen_layout.ld": layout, "gen_entries.ld": entry_places, "gen_region2.ld": region2, "gen_region3.ld": region3,
          "cave_all.ld": everything}


def main():
  check_spec()
  can_tx, tx = image_tx_api()
  ents = ENT.entries(C)
  files = {
    "gen_consts.h": consts_header(can_tx, tx),
    "gen_snapshot.h": snapshot_header(),
    **linker_scripts(ents),
    "gen_entries.txt": [f"{e['name']} {e['symbol']} {e['org']:08x} {e['hook_literal']:08x} {e['stock_target']:08x}"
                        for e in ents],
    "gen_call_literals.txt": [f"{at:08x} {old} {value:08x} {new} {C.R2_LITERAL_FUNCS[at]}"
                              for at, (old, value, new) in sorted(C.R2_LITERALS.items())],
  }
  os.makedirs(GEN, exist_ok=True)
  for name, lines in files.items():
    with open(os.path.join(GEN, name), "w") as f:
      f.write("\n".join(lines) + "\n")
  print(f"{', '.join(files)} written to {GEN} from {SPEC}")


if __name__ == "__main__":
  main()
