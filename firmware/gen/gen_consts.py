"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

WP6: generate the cave's constant header from the spec (EPS_SPEC_DIR or eps_angle/spec: consts.py, read-only) and the stock image.
No number in the cave's C or assembly is typed by hand: every address, offset, field width and protocol constant comes
from here.

  python3 -I gen/gen_consts.py            writes cave/gen_consts.h and cave/gen_layout.ld

Image-derived constants (the CAN transmit API) are read from in/2025CX5_EPS.bin through a chain of literals that is
asserted at every step, so a different image fails the generator instead of producing a wrong header:
  stock sender 0x22108 calls the literal at 0x223F0 (jsr at 0x2219A with r4 = 2 and at 0x222C4 with r4 = 1)
  -> can_transmit; its literal pool gives the id table (0x38DB8), the data pointer table (0x38DC0) and the
  mailbox table (0x38DA4); the handles of 0x6B2/0x6B3 are found by searching the id table (ids stored << 2).
"""
import hashlib
import os
import struct
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
FW = os.path.dirname(HERE)
# The spec directory: EPS_SPEC_DIR if set (revision 2.3 lives in eps_angle/spec23), else the sibling "spec".
SPEC = os.path.abspath(os.environ.get("EPS_SPEC_DIR") or os.path.join(os.path.dirname(FW), "spec"))
sys.path.insert(0, SPEC)
import consts as C  # noqa: E402
# One generator for both caves. The spec given decides: spec has set_rev6 and gives V6 (BUILD 0x16), spec30 gives V5.2
# (BUILD 0x14). V6 is switched on here, because consts keeps its V5.3 base as the default.
V6 = hasattr(C, "set_rev6")
if V6:
  C.set_rev6(True)
# where the generated files go: the sources' own folder, or CAVE_GEN_DIR (build.sh: the build's private copy)
GEN = os.path.abspath(os.environ.get("CAVE_GEN_DIR") or os.path.join(FW, "out", "gen"))
sys.path.insert(0, HERE)
import entries as ENT  # noqa: E402
# revision guard: the cave sources are revision 2.6.3 (calibration v8, layout 4, BUILD 0x0C, split scrub, permit pair,
# engage-seed routine at the second entry, the entry_live gate, cross-field rules in cal_ok, lock-zone bounds 490/480,
# the busy-0x6B2 counter hand-back in tx_send, the R8 loop law, the kv target-rate feed-forward with kv_q16 a knot table
# and kv_sat a steering word; 2.6.2: the w_op FIR on the history wop_h0..wop_h10 at 0x08C (an array in the C struct)
# and the kv term of the ffcap_le_auth cross rule; 2.6.3: the feed-forward clamped to +-A(v), FF_CLAMP_AUTH; 2.6.4: the
# output rate capped in code at the stock slew, the slew monitor on mon_slot/mon_cmp at 0x086/0x088, R_SLEW 14, SLEW_MON)
# revision 2.8 TRIAL (BUILD 0x0E, calibration v10, 4240 bytes; the tracking self-check, reason 15, the assisting hand,
# state tc_ctr / tcf at 0x0B0 / 0x0B2). Revision 2.7 TRIAL, round 3 (BUILD 0x0D, calibration v9, layout 4; the block's address is asserted below): the
# opposing-hand gain H (state gh), the mandatory hand-over latch (range row and cross rule hand_over), the hands-on
# level (hands, hand_ctr), the engage blend (stage_blend, state blend), no gain ramp, no driver yield, rl_q10 and the
# stock-rate monitor limit.
assert (getattr(C, "REV27_LAW", False) is True and getattr(C, "REV27_LAYOUT", False) is True
        and getattr(C, "FF_CLAMP_AUTH", False) is True and getattr(C, "SLEW_MON", False) is True
        and C.RL_Q10_MAX == 5296 and C.MON_LIM == 5296 and C.CAL_BOUNDS["rl_q10"][1] == C.RL_Q10_MAX
        and C.RL_RELEASE_D_MAX == 8 and C.R_SLEW == 14 and not hasattr(C, "YIELD_TX_K")
        and C.STATE_FIELDS.get("mon_slot") == (0x086, "s16") and C.STATE_FIELDS.get("mon_cmp") == (0x088, "u16")
        and "yld" not in C.STATE_FIELDS and C.STATE_FIELDS.get("hands") == (0x0A4, "u8")
        and C.STATE_FIELDS.get("hand_ctr") == (0x0A5, "u8") and C.STATE_USED == (0x100 if V6 else 0x0C4) and "rhold" not in C.STATE_FIELDS and C.STATE_FIELDS.get("s_fall") == (0x0B5, "u8") and C.STATE_FIELDS.get("stall_s") == (0x0B6, "s16") and C.STATE_FIELDS.get("latch_sum") == (0x0B8, "s16") and C.REV30 is True and getattr(C, "REV31", False) is True and getattr(C, "REV32", False) is True and "tx_retry" not in C.STATE_FIELDS and (C.ADDR_FB_FAST, getattr(C, "ADDR_FB_FAST_31", None), C.ADDR_FB_SLOW) == (0x219, 0x6B2, 0x6B3) and C.TX_ID_SITE == 0x42C78 and C.TX_ID_PATCH == bytes.fromhex("0864") and (getattr(C, "I_FAST", 0), getattr(C, "I_FAST_E_A", 0), getattr(C, "I_ZC", 0)) == (4, 320, 100) and (C.STALL_W, C.STALL_E_A, C.STALL_STEP, C.STALL_DECAY, C.STALL_LEAD, C.LATCH_AVG_SHIFT) == (80, 800, 8, 32, 8, 4) and C.ID_AT_LIMIT == 8 and C.STATE_FIELDS.get("dr_ctr") == (0x0B4, "u8") and (C.DR_N, C.DR_ADD16, C.TC_HOLD_T) == (250, 24, 384) and C.STATE_FIELDS.get("tc_ctr") == (0x0B0, "u16") and C.STATE_FIELDS.get("tcf") == (0x0B2, "u8") and C.R_TRACK_FAULT == 15 and C.TC_CTR_BOUND == 251 and C.TC_TRIPS_MAX == 2 and C.STATE_FIELDS.get("tc_trips") == (0x0B3, "u8") and C.STATE_FIELDS.get("tk") == (0x1FC, "u8") and C.STATE_FIELDS.get("tk_cmp") == (0x1FD, "u8") and C.TK_KEEP_OFF == 0x1FC and C.GATE_TOL16 == 36 and "tc_st" not in C.STATE_FIELDS and C.TC_BAND_A == (3200, 1600, 800, 480, 400 if V6 else 320, 240) and C.TC_STALL_A == (0, 6400, 960, 544, 544, 480) and (C.TC_FRAC_Q8, C.TC_KW, C.TC_V0, C.TC_W, C.AST_DB) == (179, 2, 12, 16, 480) and C.STATE_FIELDS.get("blend") == (0x0A8, "s32") and C.STATE_FIELDS.get("gh") == (0x0AC, "s32")
        and "law_latch_n" not in C.CAL_OFFSETS and "law_hi" not in C.CAL_OFFSETS and C.HAND_OVER_TICKS == 350
        and C.CAL_VERSION == 12 and C.LAYOUT_VERSION == 5 and C.BUILD_ID == (0x16 if V6 else 0x14)
        and C.KNOT_TABLES[-3:] == ("ffcap_d", "kv_q16", "ast_a")
        and C.PAGE_SEQ == (C.PAGE_LOOP, C.PAGE_MOTOR, C.PAGE_LAW, C.PAGE_LOOP, C.PAGE_MOTOR, C.PAGE_LAW, C.PAGE_SPEED, C.PAGE_IDENT)
        and C.trim_on() and C.page_seq() == C.PAGE_SEQ_32 == (C.PAGE_LOOP, C.PAGE_MOTOR, C.PAGE_LAW, C.PAGE_TRIM, C.PAGE_MOTOR, C.PAGE_LAW, C.PAGE_SPEED, C.PAGE_IDENT) and C.PAGE_TRIM == 4
        and C.STATE_FIELDS.get("trim_q16") == (0x0BC, "s32") and C.STATE_FIELDS.get("trim_app") == (0x0C0, "s16") and C.STATE_FIELDS.get("trim_learn") == (0x0C2, "u8")
        and (C.TRIM_V_LEARN, C.TRIM_W, C.TRIM_T, C.TRIM_SLOT, C.TRIM_K_TAU, C.TRIM_SLEW, C.TRIM_MAX, C.TRIM_V0, C.TRIM_K_RECIP, C.TRIM_Q15) == (110, 16, 77, 300, 26, 210, 16 << 16, 80, 1093, 1 << 15)
        and not any(k in C.CAL_OFFSETS for k in C.DEAD_28_SCALARS + C.DEAD_28_TABLES + C.DEAD_28_YLD) and C.STEER_WORDS[-3:] == ("law_stock_n", "tc_n", "ast_t") and C.CAL_BOUNDS["h_dmin"][:2] == (0, 64) and C.CAL_BOUNDS["law_stock_n"][:2] == (1, 350) and C.STATE_FIELDS.get("h_ctr") == (0x0A6, "u8")
        and "law_t0" not in C.CAL_OFFSETS and "kp_pd_q16" not in C.CAL_OFFSETS and "rl_d" not in C.CAL_OFFSETS
        and getattr(C, "WOP_NH", 0) == 11 and getattr(C, "WOP_FIR_SHIFT", 0) == 6
        and all(C.STATE_FIELDS.get(f"wop_h{k}") == (0x08C + 2 * k, "s16") for k in range(11))
        and getattr(C, "E_INT_SAT", 0) == 160
        and C.CROSS_RULES == ("spd_axis_order", "spd_recip", "ff_knee_recip", "g_pair", "release_bound",
                              "hand_over", "ffcap_le_auth", "taper_le_cap", "clamp_le_cap",
                              "cap_slope", "auth_at_limit", "spd_axis_fixed")
        and C.CAL_BOUNDS["lock_a"][1] == 490 * C.A_PER_DEG and C.CAL_BOUNDS["cap_a"][1] == 480 * C.A_PER_DEG
        and C.CAL_BOUNDS["taper_zero_a"][1] == 480 * C.A_PER_DEG
        and C.CAL_ADDR == 0x4F00C and C.CAL_LENGTH == 4084 and C.CAL_ADDR + C.CAL_LENGTH + C.CAL_RESERVE == C.CAVE_END + 1
        and C.STATE_SIZE == 0x200 and "permit" in C.STATE_FIELDS and "range_ix" in C.STATE_FIELDS
        and hasattr(C, "SEED_BASE") and hasattr(C, "IO_WORDS") and C.SCRUB_HALFWORDS == 64), \
  f"{SPEC} is neither spec 3.2 (spec30, BUILD 0x14) nor the V6 spec (spec, BUILD 0x16); set EPS_SPEC_DIR"
if V6:
  assert (C.BUILD_ID_R1 == 0x14 and C.BUILD_ID_53 == 0x15 and C.TC_BAND_A_V52 == (3200, 1600, 800, 480, 320, 240)
          and getattr(C, "REV33", False) is True and C.v53_on() and C.V53_WORDS == ("v53_en", "set_mask")
          and not set(C.V53_WORDS) & set(C.IO_WORDS) and not set(C.V53_WORDS) & set(C.CAL_OFFSETS)
          and C.CAL_OFFSETS["sum_fix"][0] == C.CAL_LENGTH - 2
          and (C.R2_GUARD_LO, C.R2_ORG, C.R2_END, C.CAL53_ADDR, C.CAL53_LENGTH, C.R2_GUARD_HI) == (0x5B1CC, 0x5B1DC, 0x5BFE4, 0x5BFE4, 12, 0x5C000)
          and [C.STATE_FIELDS.get(k) for k in ("auth_n", "set_id", "v53e", "v53f")] == [(0x0C4, "u8"), (0x0C5, "u8"), (0x0C6, "u8"), (0x1FE, "u8")]
          and [C.STATE_FIELDS.get(k) for k in ("tele_ix", "spd_first", "v53e_hi", "fp_b")] == [(0x0C3, "u8"), (0x0C7, "u8"), (0x0C8, "u8"), (0x0CC, "s32")]
          and (C.EN_I, C.EN_J, C.EN_S, C.EN_G, C.EN_K, C.EN_T, C.EN_A, C.EN_M, C.EN_U, C.EN_F, C.EN_V, C.EN_ALL) == (1, 2, 4, 8, 16, 32, 64, 128, 256, 512, 1024, 2047)
          and (C.MEAS_PASS, C.TCNT_1, C.FP_X8, C.FP_LEAK, len(C.KV53_Q16), C.N_SPD) == (15, 0xFFFF8386, 4096, 6, 6, 6)
          and (C.V53F_AUTH_HELD, C.V53F_ALL, C.AUTH_REGAIN_SHORT_N, C.I_FAST_E_A_U) == (64, 127, 2, 80)
          and (C.MEAS_LAG_A, C.MEAS_OFF, C.MEAS_CONF, C.MEAS_LAG_F) == (11, 12, 13, 14)
          and (C.AUTH_LOST_BELOW, C.AUTH_FULL, C.AUTH_REGAIN_N, C.K_CONF_MIN, C.K_OFF_MAX, C.TRIM_V_LEARN_A, C.K_MOVED16) == (2560, 8800, 250, 100, 24000, 40, 24)
          # V6-B7: V6 on, its state map, region 3 and cal6, the section-2 asserts (C.v6_asserts)
          and getattr(C, "REV6", False) is True and C.AUTH_LOST_BELOW == C.AUTH_LOST_BELOW_V6 == 2560
          and [C.STATE_FIELDS.get(k) for k in ("c6_ok", "c6_ix", "c6_acc", "env_z", "env_k", "rel_x", "v6f")] == [
            (0x0D0, "u8"), (0x0D1, "u8"), (0x0D2, "u16"), (0x0D4, "s32"), (0x0D8, "u16"), (0x0DA, "u8"), (0x0DB, "u8")]
          and (C.R3_GUARD_LO, C.R3_END, C.CAL6_ADDR, C.CAL6_LENGTH, C.R3_GUARD_HI) == (0x5749E, 0x57BA0, 0x57BA0, 72, 0x57C00) and C.R3_ORG == 0x574B0
          and C.CAL6_MAGIC == 0x43363043 and C.QUAL_SETS == 0x7FE and C.AXIS6 == (40, 80, 90, 120, 160, 240) and C.SPD_AXIS_CODE == (0, 40, 80, 120, 160, 240)
          and C.STATE_FIELDS.get("rl_hi") == (0x0E0, "s16") and C.STATE_FIELDS.get("away") == (0x0E2, "s16")
          and C.STATE_FIELDS.get("far") == (0x0E4, "s16") and C.STATE_FIELDS.get("far_s") == (0x0E6, "s16") and C.STATE_FIELDS.get("warn") == (0x0E8, "s16") and C.STATE_FIELDS.get("ang_f") == (0x0EC, "s32") and C.STATE_FIELDS.get("rb_n") == (0x0EA, "u8") and C.STATE_FIELDS.get("rq_n") == (0x0EB, "u8") and C.STATE_FIELDS.get("lim6") == (0x0CA, "s16") and C.STATE_FIELDS.get("lo6") == (0x0C9, "u8")
          and len(C.R2_LITERALS) == 23 + (7 in C.V6_STEPS) + 2 * (8 in C.V6_STEPS)
          and C.v6_asserts()), f"{SPEC} is not the V6 spec (BUILD 0x16)"
SPEC_SHA = hashlib.sha256(open(os.path.join(SPEC, "consts.py"), "rb").read()).hexdigest()

IMG = os.environ.get("EPS_STOCK_IMAGE", "")   # your own stock image backup (read only)

SIZES = {"u8": 1, "s8": 1, "u16": 2, "s16": 2, "u32": 4, "s32": 4, "b8": 8}
# revision 2.6.2: state fields the C struct holds as one array: base -> count. consts names them base0..base{n-1}, at
# consecutive offsets of one kind (asserted); the struct has "int16_t wop_h[11]" and the cave indexes it.
STATE_ARRAYS = {"wop_h": 11}
CTYPE = {"u8": "uint8_t", "s8": "int8_t", "u16": "uint16_t", "s16": "int16_t", "u32": "uint32_t", "s32": "int32_t"}


def image_tx_api():
  if not IMG:
    sys.exit("set EPS_STOCK_IMAGE to your own stock image backup (sha256 a7cb3861...6528c)")
  b = open(IMG, "rb").read()
  assert hashlib.sha256(b).hexdigest() == C.__dict__.get("IMAGE_SHA256", "a7cb3861d8477bf17005695272feeb0a875b9ddba7be82d2e68b6358f7d6528c")
  w = lambda a: struct.unpack_from(">I", b, a)[0]   # noqa: E731
  h = lambda a: struct.unpack_from(">H", b, a)[0]   # noqa: E731
  # stock sender: 0x22198 mov.l @(0x223f0,pc),r11 ; 0x2219A jsr @r11 ; 0x2219C (delay slot) ; 0x22192 mov #2,r4
  assert h(0x22192) == 0xE402 and h(0x22198) == 0xDB95 and h(0x2219A) == 0x4B0B, "stock 0x6B2 send site moved"
  assert h(0x222C4) == 0x4B0B and h(0x222C6) == 0xE401, "stock 0x6B3 send site moved"
  can_tx = w(0x223F0)
  assert can_tx == 0x38AA4, hex(can_tx)
  # can_transmit's literals: id table, mailbox table, data pointers
  ids_tab, mb_tab, ptr_tab, dlc_tab = w(0x38DB8), w(0x38DA4), w(0x38DC0), w(0x38DBC)
  assert (ids_tab, mb_tab, ptr_tab, dlc_tab) == (0x42C74, 0x42E22, 0x42C8C, 0x42C82)
  n = 7
  ids = [h(ids_tab + 2 * i) >> 2 for i in range(n)]
  out = {}
  # revision 3.2: the stock table still holds 0x6B2 for handle 2 (the builder rewrites that entry to C.ADDR_FB_FAST,
  # consts.TX_ID_SITE); the handle is found by its stock ID
  assert ids_tab + 2 * C.TX_HANDLE_FAST == C.TX_ID_SITE and struct.unpack_from(">H", b, C.TX_ID_SITE)[0] == \
    int.from_bytes(C.TX_ID_STOCK, "big") == C.ADDR_FB_FAST_31 << 2
  for name, cid in (("6B2", C.ADDR_FB_FAST_31), ("6B3", C.ADDR_FB_SLOW)):
    assert ids.count(cid) == 1, (hex(cid), ids)
    hnd = ids.index(cid)
    assert b[dlc_tab + hnd] == 8
    out[name] = {"handle": hnd, "buf": w(ptr_tab + 4 * hnd), "mailbox": b[mb_tab + hnd]}
  # the mailboxes of our handles are not used by any other handle
  mbs = [b[mb_tab + i] for i in range(n)]
  for v in out.values():
    assert mbs.count(v["mailbox"]) == 1
  return can_tx, out


# struct tick_in (cave/cave.h) field for each stock address of the spec's SNAPSHOT (revision 2.1 and later)
TICK_IN_FIELD = {
  "P_RX": "p_rx", "P_ERR": "p_err", "P_CTR": "p_ctr", "P_PC": "p_pc", "P_REQ": "p_req", "P_P8": "p_p8", "P_PA": "p_pa",
  "LK_STATE": "lk_state", "LK_TORQUE_ON": "lk_torque_on", "LK_VARIANT": "variant", "SAS_INVALID": "sas_invalid",
  "FAULT_WORD": "fault_word", "ABS_OK_W": "abs_ok_w", "ABS_OK_B": "abs_ok_b", "ABS_BAD_B": "abs_bad_b",
  "FADE_STATE": "fade_state", "BUZZ_FLAG": "buzz", "SPEED": "speed", "M_REL": "m_rel", "M_ABS": "m_abs", "SAS": "sas",
  "MOTOR_W": "motor_w", "DRIVER_T": "driver_t", "G_ADDR": "g", "SLOT": "slot_entry", "STOCK_LIM": "stock_lim",
  "MOTOR_CMD": "motor_cmd", "SPEED_TARGET": "speed_target", "SPEED_BAD": "speed_bad",
  "TICK_T0": "tick_t0", "TICK_C50": "tick_c50", "FADE_GAIN": "fade_gain", "CRC_PTR_B": "crc_b",     # revision 2.4
  "STOCK_OVR_CNT": "stock_ovr",                                                                     # revision 2.7 round 4
}
# revision 2.5: snapshot words without a consts name (the seed routine's block, read for page TBAR byte 6 only)
TICK_IN_FIELD_ADDR = {"seed_magic": lambda: C.SEED_BASE + C.SEED_FIELDS["magic"][0],
                      "seed_count": lambda: C.SEED_BASE + C.SEED_FIELDS["count"][0],
                      "seed_count_cmp": lambda: C.SEED_BASE + C.SEED_FIELDS["count"][0] + 2}
SNAP_CTYPE = {"u8": ("uint8_t", 1, 0), "u16": ("uint16_t", 2, 0), "s16": ("int16_t", 2, 1), "u32": ("uint32_t", 4, 0)}


ROW_KIND = {"s32": 0, "dmax": 1, "dmax16": 2, "u16": 3}


def range_table():
  """Revision 2.5: consts.fw_range_table() as the cave's rodata, one row per entry, in table order (the rotating check's
  word index space is the words of these rows in this order, reference_model.Cal.range_words):
    {off, first, kind, lo, span}: off = byte offset of the row's first word; first = index of that word in the rotation;
    kind 0 s32 fixed, 1 s32 lo..d_max, 2 s32 lo..d_max << 16 (i_max_q16), 3 u16 fixed (seed_n);
    span = hi - lo for the fixed kinds (0 for the d_max kinds, computed from the block's d_max at use).
  Same rule as Cal.word_ok: lo None -> 0 (1 for auth_d), hi None -> d_max or d_max << 16."""
  rows, first = [], 0
  for name, n, lo, hi in C.fw_range_table():
    off, kind, cnt = C.CAL_OFFSETS[name]
    assert kind in ("s32", "u16") and cnt == n, (name, kind, cnt, n)
    lo_v = lo if lo is not None else (1 if name == "auth_d" else 0)
    if hi is None:
      assert kind == "s32"
      k = ROW_KIND["dmax16" if name == "i_max_q16" else "dmax"]
      span = 0
      assert 0 <= lo_v <= 1, name               # <= every d_max the d_max check accepts (>= 1)
    else:
      k = ROW_KIND[kind]
      assert lo_v <= hi, name
      span = hi - lo_v
    assert -(1 << 31) <= lo_v < (1 << 31) and 0 <= span < (1 << 32) and 0 < n < 256 and off < (1 << 16) and first < 256
    rows.append((name, off, n, first, k, lo_v, span))
    first += n
  return rows


def snapshot_header():
  """gen_snapshot.h: _Static_asserts that struct tick_in is the spec's SNAPSHOT, field for field: same addresses,
  same order (offsets ascending in SNAPSHOT order, natural alignment), same width and signedness. Included at the end
  of cave.h, so a divergence fails the build."""
  import reference_model as AR
  by_addr = {getattr(C, k): f for k, f in TICK_IN_FIELD.items()}
  by_addr.update({fn(): f for f, fn in TICK_IN_FIELD_ADDR.items()})
  assert len(by_addr) == len(TICK_IN_FIELD) + len(TICK_IN_FIELD_ADDR) == len(AR.SNAPSHOT), \
    "SNAPSHOT and tick_in differ in field count"
  L = ["/* GENERATED by firmware/gen/gen_consts.py from spec reference_model.SNAPSHOT: struct tick_in must equal it. */",
       "#ifndef GEN_SNAPSHOT_H", "#define GEN_SNAPSHOT_H", "#define TI_F(f) (((struct tick_in *)0)->f)"]
  pos = 0
  for addr, kind in AR.SNAPSHOT:
    f = by_addr[addr]                      # KeyError = an address in SNAPSHOT the struct does not hold
    ct, n, sgn = SNAP_CTYPE[kind]
    pos = (pos + n - 1) // n * n
    L.append(f"_Static_assert(offsetof(struct tick_in, {f}) == {pos} && sizeof(TI_F({f})) == {n} && "
             f"((__typeof__(TI_F({f})))-1 < 0) == {sgn}, \"tick_in.{f} != SNAPSHOT 0x{addr:08X} {kind}\");")
    pos += n
  L += [f"#define SNAPSHOT_BYTES {pos}"]
  # revision 2.5: struct seed_in is engage_seed.SEED_SNAPSHOT field for field
  import engage_seed as ES
  seed_field = {C.LK_STATE: "lk_state", C.F211[0]: "f211_0", C.F211[1]: "f211_1", C.F211[2]: "f211_2",
                C.SPEED_BAD: "speed_bad", C.DEB_CTR: "deb_ctr", C.P_RX: "p_rx", C.P_ERR: "p_err", C.P_CTR: "p_ctr",
                C.P_PC: "p_pc", C.P_REQ: "p_req", C.P_P8: "p_p8", C.TICK_C50: "tick_c50",
                C.STATE_BASE + C.STATE_FIELDS["magic"][0]: "main_magic",
                C.STATE_BASE + C.STATE_FIELDS["permit"][0]: "permit",
                C.STATE_BASE + C.STATE_FIELDS["permit_cmp"][0]: "permit_cmp"}
  assert len(seed_field) == len(ES.SEED_SNAPSHOT)
  L.append("#define SI_F(f) (((struct seed_in *)0)->f)")
  pos = 0
  for addr, kind in ES.SEED_SNAPSHOT:
    f = seed_field[addr]
    ct, n, sgn = SNAP_CTYPE[kind]
    pos = (pos + n - 1) // n * n
    L.append(f"_Static_assert(offsetof(struct seed_in, {f}) == {pos} && sizeof(SI_F({f})) == {n} && "
             f"((__typeof__(SI_F({f})))-1 < 0) == {sgn}, \"seed_in.{f} != SEED_SNAPSHOT 0x{addr:08X} {kind}\");")
    pos += n
  L += [f"#define SEED_SNAPSHOT_BYTES {pos}", "#endif", ""]
  open(os.path.join(GEN, "gen_snapshot.h"), "w").write("\n".join(L))
  return len(AR.SNAPSHOT)


def init_list(xs):
  return "{ " + ", ".join(str(x) for x in xs) + " }"


def v6_block(a, d):
  """V6 (V6_IMPL_SPEC section 2, V6-L3, V6-T1): the code constants, region 3 and the cal6 rule table."""
  a("/* ---- V6 (BUILD 0x16): V6_IMPL_SPEC revision 5 section 2 and V6-L3, V6-T1 (consts.py, V6 block) ---- */")
  steps = sorted(C.V6_STEPS)
  a(f"#define V6_COND_STEP7                {int(7 in C.V6_STEPS)}  /* COND steps built: {steps or 'none (base build)'} */")
  a(f"#define V6_COND_STEP8                {int(8 in C.V6_STEPS)}")
  for nm in ("BUILD_ID_V6", "QUAL_SETS", "STK_FLOOR", "L_FALLBACK", "D_LIMIT_V6_MAX", "RL6_CAP", "REL_STEP_D",
             "REL_TICKS_MAX", "ENV_MIN_A", "TWIN_MARGIN_A", "ENV_K_240", "ENV_R2_MAX", "CAP_A_MAX_V6",
             "AUTH_LOST_BELOW_V6", "RATE_K_Q16", "RATE_OFF", "PAGE_LIMIT", "V6F_RAISED", "V6F_ZONE", "V6F_TWIN",
             "V6F_RATE", "V6F_OUT", "V6F_ON", "GAP_V_RAW", "R1_CODE_END", "CLAMP_WORD", "R1T_ORG", "R1T_END", "R4_GUARD_LO", "R4_ORG", "R4_END", "R3_GUARD_LO", "R3_ORG", "R3_END", "CAL6_ADDR", "CAL6_LENGTH", "CAL6_WORDS", "R3_GUARD_HI",
             "CAL6_MAGIC", "CAL6_W_MAGIC", "CAL6_W_MASK", "CAL6_W_SUM", "CAL6_W_CEIL",
             "CAL6_W_TCWA", "AW_EV", "REL_SLOW_D", "REL_X_SLOW", "REL_S_MAX", "FAR_LO", "FAR_HI", "FAR_HI_ALONG", "FAR_HAND", "FAR_V_RAW", "RQ_CELL", "DAMP_CELL", "FAULT_LKAS", "WRONG_WIN", "SPD_SCALE", "SPD_SCALE_OK", "SEAM_OFF", "SEAM_ON", "SEAM_LAG", "SEC_TURN16", "CAL6_W_LIM", "FAC_VL", "FAC_KL", "RQ_ARM", "RQ_LIM", "ROM_LIM_KNOT", "FAC_V0", "FAC_V1", "FAC_T0", "FAC_K", "FAC_G_MIN", "FAR_SLOT", "FAR_N", "WARN_N", "WARN_HOLD", "LEAD_X_MAX", "LEAD_NEW", "BACK_A", "TC_HT", "TC_HD"):
    d(nm, getattr(C, nm))
  d("ENV_LIT", 0x4DE68, "V6-C9 (rev 5, D10): stage_output's mul_shr14(x, ginv) literal, retargeted to mul_shr14_env")
  assert C.R2_LITERALS[0x4DE68] == ("mul_shr14", 0x4BBD4, "mul_shr14_env") and C.R2_LITERAL_FUNCS[0x4DE68] == "stage_output"
  assert C.R2_LITERALS[0x4DE60] == ("mul_shr16", 0x4BBE0, "mul_shr16_v53")
  assert C.R2_LITERALS[0x4E7FC] == ("write_permit", 0x4BF4A, "write_permit_v6") and not {0x4DA18, 0x4DA20} & set(C.R2_LITERALS)     # image 5
  assert C.STATE_FIELDS["env_w"] == (0x0DC, "u32") and "env_q" not in C.STATE_FIELDS and "env_s" not in C.STATE_FIELDS
  d("REL_T0", C.REL_T0, "V6-C2 (D08a): |slot| x G over REL_T0 << 10 releases at REL_FAST_D a tick, s32, unshifted")
  d("REL_FAST_D", C.REL_FAST_D)
  for i, k in enumerate(C.LIMIT_SUBPAGES):
    d(f"LIMIT_SUBPAGE{i}", k, "TRIM-id sub-pages (tele_ix & 7) that carry page LIMIT")
  a(f"#define AXIS6_INIT     {init_list(C.AXIS6)}  /* V6-C0 axis (raw 0.5 km/h) */")
  a(f"#define RECIP6_INIT    {init_list(C.RECIP6)}  /* floor(2^16 / segment) */")
  a(f"#define STK6_INIT      {init_list(C.STK6)}  /* stock table on AXIS6 (with STK_FLOOR) */")
  a(f"#define MON6_INIT      {init_list(C.MON6)}  /* the monitor row, rl_q10 units (write it out on these) */")
  a(f"#define ENV_K_T_INIT   {init_list(C.ENV_K_T)}  /* index min(w >> 8, 19) */")
  for i, v in enumerate(C.AXIS6):
    d(f"AXIS6_{i}", v)
  for i, v in enumerate(C.RECIP6):
    d(f"RECIP6_{i}", v)
  for i, v in enumerate(C.STK6):
    d(f"STK6_{i}", v)
  for i, v in enumerate(C.MON6):
    d(f"MON6_{i}", v)
  # V6-C5's (lo, span) per word: valid iff (uint32_t)(w - lo) <= span; word 1 (mask pair) and the rl6 order are special
  a("#define CAL6_RULES_INIT { \\")
  for k, (lo, span) in enumerate(C.CAL6_RULES):
    a(f"  {{0x{lo & 0xFFFFFFFF:08X}u, 0x{span:08X}u}},  /* word {k} */ \\")
  a("}")


def main():
  can_tx, tx = image_tx_api()
  # revision 2.1: the spec now names the transmit path; the image-derived values must equal it
  assert can_tx == C.CAN_TRANSMIT, "can_transmit differs from consts"
  assert tx["6B2"]["handle"] == C.TX_HANDLE_FAST and tx["6B3"]["handle"] == C.TX_HANDLE_SLOW
  for k in ("6B2", "6B3"):
    h = tx[k]["handle"]
    assert tx[k]["buf"] == C.TX_BUF[h], (k, hex(tx[k]["buf"]))
    assert 0xFFF8A95E + 2 * (tx[k]["mailbox"] - 0x31) == C.TX_PEND[h], (k, "pending halfword")
  n_snap = snapshot_header()
  L = []
  a = L.append
  a("/*")
  a(" * GENERATED by firmware/gen/gen_consts.py from the spec and the stock image.")
  # recorded relative to eps_angle (the build location is not part of the record); builder check 4.20 reads its basename
  rel = os.path.relpath(SPEC, os.path.dirname(FW))
  a(f" * spec dir {SPEC if rel.startswith('..') else rel}")
  a(f" * consts.py sha256 {SPEC_SHA}")
  a(" * Do not edit. Every number the cave uses comes from here.")
  a(" */")
  a("#ifndef GEN_CONSTS_H")
  a("#define GEN_CONSTS_H")
  a("")

  def d(name, val, cmt=""):
    v = f"0x{val:X}" if isinstance(val, int) and val >= 0 else f"({val})"
    a(f"#define {name:28s} {v}" + (f"  /* {cmt} */" if cmt else ""))

  a("/* ---- stock RAM the cave reads or writes (consts.py) ---- */")
  for nm in ("P", "P_CTR", "P_REQ", "P_B2", "P_P7", "P_P8", "P_PA", "P_PC", "P_CHK", "P_PREV_CTR", "P_ERR", "P_P13", "P_RX",
             "P_ERR_CTR_REPEAT", "P_ERR_CHECKSUM", "P_RX_NEW",
             "LK_STATE", "LK_TORQUE_ON", "LK_VARIANT", "FAULT_WORD", "FAULT_MASK", "SPEED", "SPEED_MAX_RAW", "M_REL", "M_ABS",
             "ABS_OK_B", "ABS_OK_W", "ABS_BAD_B", "SAS", "SAS_INVALID", "MOTOR_W", "DRIVER_T", "G_ADDR", "FADE_STATE",
             "FADE_GAIN", "FADE_INTEG", "BUZZ_FLAG", "SLOT", "STOCK_LIM", "STOCK_TABLE_MAX", "MOTOR_CMD",
             "SPEED_TARGET", "SPEED_BAD", "SPEED_SUBST_RAW",
             "FADE_FULL_GAIN", "FADE_FULL_INTEG",
             "TICK_T0", "TICK_C50", "CRC_PTR_B", "STOCK_OUT_CLAMP", "STOCK_OVR_CNT"):
    d(nm, getattr(C, nm))
  if V6:
    a("")
    a("/* ---- revision 3.3: stage_v53's direct reads (consts.V53_READS), the K latch, the items' constants ---- */")
    for nm in ("ALLOWED", "REQ_WORD", "REQ_TEST", "MIDPT_ARM", "LIMP_BIT", "MODE_E0", "MODE_E45", "SVC_FCFD", "SVC_A45A",
               "UDS_SESSION", "UDS_DEFAULT", "CCP_FLAGS", "CCP_CONNECTED", "CCP_UNLOCK", "CONFIG_WORD", "CONFIG_ERASED",
               "SET_ID", "ASSIST_MODE", "SET_OFF_A488", "SET_OFF_A490", "FINE_BAD", "M_OFFSET",
               "AUTH_LOST_BELOW", "AUTH_FULL", "AUTH_REGAIN_N", "K_CONF_MIN", "K_OFF_MAX", "K_MOVED16", "TRIM_V_LEARN_A",
               "EN_I", "EN_J", "EN_S", "EN_G", "EN_K", "EN_T", "EN_A", "EN_M", "EN_U", "EN_ALL", "EN_INHIBIT",
               "V53F_AUTH_LOST", "V53F_MODE", "V53F_SERVICE", "V53F_SET_BAD", "V53F_FINE_BAD", "V53F_LIMP", "V53F_AUTH_HELD",
               "V53F_LATCHES", "V53F_ALL", "AUTH_REGAIN_SHORT_N", "MEAS_LAG_A", "MEAS_OFF", "MEAS_CONF", "MEAS_LAG_F",
               "I_FAST_E_A_U", "EN_F", "EN_V", "MEAS_PASS", "TCNT_1", "FP_X8", "FP_LEAK",
               "SET_MAX", "SET_STRIDE_A488", "SET_STRIDE_A490", "SET_MASK_ALL", "CAL53_ADDR", "CAL53_MAGIC", "R2_ORG", "R2_END",
               "UNWIND_RET"):
      d(nm, getattr(C, nm))
    d("BUILD_ID_V53", C.BUILD_ID_53)  # the V5.3 identity (0x15); V6-T1: frame_slow_v53 writes BUILD_ID_V6 instead
    a("#define KV53_Q16_INIT { " + ", ".join(str(v) for v in C.KV53_Q16) + " }  /* rc4 item V: kv_q16 at the six knots */")
    a("")
    v6_block(a, d)
  a("")
  a("/* ---- revision 2.4: call-gap detector, wall-clock stale, rolling calibration check, state checks ---- */")
  for nm in ("CRC_B_LO", "CRC_B_STEP", "CRC_B_HI", "TICK_CNT", "TICK_C50_PERIOD", "CALL_DT_MAX", "SCRUB_HALFWORDS",
             "RATE_CAP_Q8"):
    d(nm, getattr(C, nm))
  import reference_model as AR
  # state_ok bounds, from the spec's own expressions (AngleRef.state_ok)
  assert AR.STATE_BOOLS == ("mode_class", "armed", "steering", "law_latched", "ref_latched"), AR.STATE_BOOLS
  d("R_Q8_BOUND", AR.R_Q8_BOUND, "|r_q8| bound")
  if V6:
    d("FPB_BOUND", AR.R_Q8_BOUND + C.FP_X8, "rc4 item F: |fp_b| bound with EN_F (R_Q8_BOUND + FP_X8)")
    assert 2 * (AR.R_Q8_BOUND + C.FP_X8) < (1 << 31)
  d("TGT_ACC_BOUND", 8192 * C.A_PER_TGT, "|tgt_acc| bound (spec 8192 x A_PER_TGT)")
  d("REF_M16_BOUND", 2 * (1 << 15), "|ref_m16| bound (spec 2 x 2^15)")
  assert all(0 <= f < 32 for f in AR.STATE_FAULTS)
  d("STATE_FAULT_MASK", sum(1 << f for f in set(AR.STATE_FAULTS)), f"fault in {AR.STATE_FAULTS}")
  rows = range_table()
  ix = {r[0]: k for k, r in enumerate(rows)}
  n_words = sum(r[2] for r in rows)
  import reference_model as AR2
  assert [(r[0], i) for r in rows for i in range(r[2])] == AR2.Cal.range_words(), "rotation order differs from the spec"
  d("N_CAL_ROWS", len(rows), f"consts.fw_range_table(): {len(rows)} rows")
  d("N_CAL_WORDS", n_words, "the rotating check's index space (Cal.range_words)")
  d("RANGE_WORDS_PER_CALL", C.RANGE_WORDS_PER_CALL)
  assert C.RANGE_WORDS_PER_CALL < n_words
  for k, v in ROW_KIND.items():
    d(f"ROW_{k.upper()}", v)
  # revision 2.5.2: the scrub walks the rotation row by row (row_words_ok over a run of words): every row has at least
  # one word and the rows tile the rotation's index space in order
  assert all(r[2] >= 1 for r in rows) and all(r[3] == sum(q[2] for q in rows[:k]) for k, r in enumerate(rows))
  assert n_words < 256 and all(r[2] < 256 for r in rows)
  a("#define CAL_ROWS_INIT { \\")
  for name, off, n, first, k, lo, span in rows:
    assert off < (1 << 13)
    a(f"  {{{lo}, {span}u, 0x{off | (k << 13):04X}, {n}, {first}}},  /* {name}: off 0x{off:X}, kind {k} */ \\")
  a("}")
  a("#define CAL_WORD_ROW_INIT { " + ", ".join(str(k) for k, r in enumerate(rows) for _ in range(r[2])) + " }")
  # check-before-use lists (consts.IO_WORDS, STEER_WORDS, KNOT_TABLES): row indices
  for nm, lst in (("IO", C.IO_WORDS), ("STEER", C.STEER_WORDS), ("KNOT", C.KNOT_TABLES)):
    d(f"N_{nm}_ROWS", len(lst), f"consts.{nm}_WORDS" if nm != "KNOT" else "consts.KNOT_TABLES")
    a(f"#define {nm}_ROWS_INIT {{ " + ", ".join(f"{ix[n]}" for n in lst) + " }  /* " + " ".join(lst) + " */")
  for n in C.KNOT_TABLES:
    assert rows[ix[n]][2] == C.N_SPD
  d("ROW_SPD_RECIP", ix["spd_recip_q16"])
  d("ROW_D_MAX", ix["d_max"])
  assert rows[ix["spd_recip_q16"]][2] == C.N_SPD - 1
  if V6:
    # V6-C13 (scrub_v6): STEER_WORDS and KNOT_TABLES as runs in address order, from these same rows; every word once, nothing else
    s1 = sorted((ix[n] for n in C.STEER_WORDS if rows[ix[n]][2] == 1), key=lambda k: rows[k][1]); runs, i = [], 0
    assert all(rows[k][4] == 0 and 0 <= rows[k][6] < 1 << 31 for k in s1)
    while i < len(s1):
      j = i
      while j + 1 < len(s1) and s1[j + 1] == s1[j] + 1 and rows[s1[j + 1]][1] == rows[s1[j]][1] + 4:
        j += 1
      runs += [s1[i], rows[s1[i]][1] >> 2, j - i + 1]
      i = j + 1
    assert all(0 <= x < 256 for x in runs) and [n for n in C.STEER_WORDS if rows[ix[n]][2] > 1] in (["i_max_q16", "spd_axis"], ["spd_axis", "i_max_q16"])
    assert rows[ix["i_max_q16"]][2] == rows[ix["spd_axis"]][2] == C.N_SPD and rows[ix["i_max_q16"]][4:6] == (2, 0) and rows[ix["spd_axis"]][4] == 0
    a("#define SCRUB6_RUNS   { " + ", ".join(map(str, runs)) + " }")
    a(f"#define SCRUB6_AXIS   {rows[ix['spd_axis']][5]}u, {rows[ix['spd_axis']][6]}u")
    assert all(rows[ix[n]][2] == C.N_SPD and rows[ix[n]][4] in (0, 1) and rows[ix[n]][6] < 1 << 31 for n in C.KNOT_TABLES)
    a("#define SCRUB6_KNOTS  { " + ", ".join(str(ix[n]) for n in C.KNOT_TABLES) + " }")
    a(f"#define SCRUB6_RECIP  {rows[ix['spd_recip_q16']][5]}u, {rows[ix['spd_recip_q16']][6]}u")
    a(f"#define R1_CAL_ROWS   {C.R1_CAL_ROWS:#x}  /* region 1's cal_rows, in cave.nm */")
  a("")
  a("/* ---- hook, cave, state block ---- */")
  for nm in ("HOOK_LITERAL", "LKAS_OUTPUT", "CAVE_START", "CAVE_END", "CAL_ADDR", "STATE_BASE", "STATE_SIZE", "STATE_MAGIC",
             "BUILD_ID", "LAYOUT_VERSION", "SEED_PERMIT_YES"):
    d(nm, C.BUILD_ID_R1 if V6 and nm == "BUILD_ID" else getattr(C, nm))      # V6's region 1 is V5.2's code: its frame_slow keeps 0x14
  a("")
  a("/* ---- revision 2.5: engage-seed routine (second entry, literal 0x48C00) ---- */")
  for nm in ("SEED_HOOK_LITERAL", "SEED_HOOK_STOCK", "SEED_CALL_SITE", "DEB_CTR", "DEB_LIMIT", "GATE_SPEED_MIN",
             "GATE_SPEED_MAX", "DROP_SPEED", "SEED_BASE", "SEED_SIZE", "SEED_MAGIC", "SEED_K_FRAMES", "SEED_FRESH_TICKS",
             "SEED_N_MIN", "SEED_N_OFF", "SEED_CNT_MAX"):
    d(nm, getattr(C, nm))
  for i, addr in enumerate(C.F211):
    d(f"F211_{i}", addr)
  assert len(C.F211) == 3 and set(C.ALLOWED_SEED_STOCK_WRITES) == {C.DEB_CTR}
  for k, (off, kind) in C.SEED_FIELDS.items():
    d(f"SEED_F_{k.upper()}", off, kind)
  a("")
  a("/* ---- wire protocol M1 and telemetry layout 4 ---- */")
  for nm in ("ADDR_FB_FAST", "ADDR_FB_SLOW", "REQ_ZERO", "MARKER", "MODE_STANDBY", "MODE_DRIVE", "TX_FAST_PERIOD",
             "CTR_RESTART", "FB_RUNNING", "FB_REF_LATCHED", "FB_ARMED", "FB_FAULT", "ID_D_SAT", "ID_RL_ACTIVE",
             "ID_STOCK_CLIP", "ID_AUTH_CLIP", "ID_AT_LIMIT", "ID_SHAPER_CLAMP", "ID_TGT_CLAMP", "ID_BYTE1_MASK", "PAGE_IDENT", "PAGE_LAW", "PAGE_LOOP", "PAGE_MOTOR",
             "PAGE_TBAR", "PAGE_TRIM", "PAGE_SPEED", "CTR_RESTART_FRAMES"):
    d(nm, getattr(C, nm))
  n_pages = len(C.page_seq())
  assert n_pages & (n_pages - 1) == 0, "PAGE_SEQ length must be a power of two (index wraps with a mask, no division)"
  d("N_PAGES", n_pages)
  d("PAGE_MASK", n_pages - 1)
  a(f"#define PAGE_SEQ_INIT {{{', '.join(str(p) for p in C.page_seq())}}}")   # revision 3.2 P1: PAGE_SEQ_32
  a("")
  a("/* reason codes */")
  for nm in sorted(k for k in dir(C) if k.startswith("R_") and isinstance(getattr(C, k), int)):
    d(nm, getattr(C, nm))
  a("")
  a("/* ---- fixed point ---- */")
  for nm in ("A_PER_M16", "A_PER_TGT", "Q16", "Q8", "S16_SYM", "GINV_SHIFT", "SLOT_SHIFT", "FLAG_WOP_LPF", "WOP_FIR_SHIFT",
             "WOP_NH", "E_INT_SAT", "FLAG_FF_CAP", "N_SPD",
             "ROW_LEN", "LAW_MIN_GAP", "RELEASE_BOUND_TICKS", "SPEED_SLEW_DN_Q15", "SPEED_SLEW_UP_Q15", "UDIV24_MAX",
             "RL_Q10_MAX", "RL_RELEASE_D_MAX", "MON_G_MIN", "MON_G_MAX", "MON_LIM", "BLEND_BOUND", "HAND_OVER_TICKS", "TC_CTR_BOUND", "TC_TRIPS_MAX", "TK_KEEP_OFF", "GATE_TOL16", "DR_N", "DR_ADD16", "TC_HOLD_T", "TC_FRAC_Q8", "TC_KW", "TC_V0", "TC_W", "AST_DB",
             "STALL_W", "STALL_E_A", "STALL_STEP", "STALL_DECAY", "STALL_LEAD", "LATCH_AVG_SHIFT", "LATCH_AVG_N",
             "I_FAST", "I_FAST_E_A", "I_ZC",
             "TRIM_V_LEARN", "TRIM_W", "TRIM_T", "TRIM_SLOT", "TRIM_K_TAU", "TRIM_SLEW", "TRIM_MAX", "TRIM_V0", "TRIM_K_RECIP",
             "TRIM_Q15"):
    d(nm, getattr(C, nm))
  # revision 2.6.2: the w_op FIR's weights (rodata int8_t[WOP_NH + 1]; each fits s8, they sum to 2^WOP_FIR_SHIFT)
  assert len(C.WOP_FIR_W) == C.WOP_NH + 1 and all(0 < w < 128 for w in C.WOP_FIR_W)
  assert sum(C.WOP_FIR_W) == 1 << C.WOP_FIR_SHIFT
  a(f"#define WOP_FIR_W_INIT {{{', '.join(str(w) for w in C.WOP_FIR_W)}}}")
  a(f"#define TC_BAND_A_INIT {{{', '.join(str(w) for w in C.TC_BAND_A)}}}")
  if V6:
    a(f"#define TC_BAND_A_V52_INIT {{{', '.join(str(w) for w in C.TC_BAND_A_V52)}}}")
  a(f"#define TC_STALL_A_INIT {{{', '.join(str(w) for w in C.TC_STALL_A)}}}")
  a(f"#define SPD_AXIS_CODE_INIT {{{', '.join(str(w) for w in C.SPD_AXIS_CODE)}}}")
  a("")
  a("/* ---- calibration block (big endian, at CAL_ADDR): CAL_<name> = byte offset, CALN_<name> = count ---- */")
  for nm in ("CAL_MAGIC", "CAL_VERSION", "CAL_LENGTH"):
    d(nm, getattr(C, nm))
  for name, kind, n, off in C.CAL_LAYOUT:
    a(f"#define CAL_{name:24s} 0x{off:04X}  /* {kind} x {n} */")
    a(f"#define CALN_{name:23s} {n}")
  assert C.CAL_LENGTH % 2 == 0
  d("CAL_HALFWORDS", C.CAL_LENGTH // 2)
  a("")
  a("/* ---- stock CAN transmit API (derived from the image by the generator; see its docstring) ---- */")
  d("CAN_TRANSMIT", can_tx, "can_transmit(handle): r4 = handle, returns r0")
  d("TX_HANDLE_6B2", tx["6B2"]["handle"], f"mailbox 0x{tx['6B2']['mailbox']:X}")
  d("TX_BUF_6B2", tx["6B2"]["buf"])
  d("TX_PEND_6B2", C.TX_PEND[tx["6B2"]["handle"]], "can_transmit's pending halfword for handle 2 (-1 = free; rev 2.5.4)")
  d("TX_HANDLE_6B3", tx["6B3"]["handle"], f"mailbox 0x{tx['6B3']['mailbox']:X}")
  d("TX_BUF_6B3", tx["6B3"]["buf"])
  a("")
  a("#ifndef __ASSEMBLER__")
  a("#include <stdint.h>")
  a("#include <stddef.h>")
  a("")
  a("/* cave state block: consts.STATE_FIELDS at their exact offsets (so RAM compares byte for byte with the spec Mem) */")
  a("struct cave_state {")
  pos = 0
  pad = 0
  fields = sorted(C.STATE_FIELDS.items(), key=lambda kv: kv[1][0])
  arrays = {}
  for base, n in STATE_ARRAYS.items():
    off0, kind0 = C.STATE_FIELDS[f"{base}0"]
    assert all(C.STATE_FIELDS[f"{base}{k}"] == (off0 + k * SIZES[kind0], kind0) for k in range(n)), base
    assert f"{base}{n}" not in C.STATE_FIELDS, base
    arrays.update({f"{base}{k}": (base, k, n) for k in range(n)})
  for name, (off, kind) in fields:
    assert off >= pos, name
    sz = SIZES[kind]
    if name in arrays and arrays[name][1] > 0:
      assert off == pos, name             # inside the array declared at its element 0
      pos = off + sz
      continue
    if off > pos:
      a(f"  uint8_t _pad{pad}[{off - pos}];")
      pad += 1
    assert off % min(sz, 4) == 0, f"{name} misaligned"
    if name in arrays:
      a(f"  {CTYPE[kind]} {arrays[name][0]}[{arrays[name][2]}];")
    elif kind == "b8":
      a(f"  uint8_t {name}[8];")
    else:
      a(f"  {CTYPE[kind]} {name};")
    pos = off + sz
  # round 5: every field below STATE_USED except the kept trip pair in the last word (TK_KEEP_OFF)
  assert all(o + SIZES[k] <= C.STATE_USED or o >= C.TK_KEEP_OFF for _, (o, k) in fields) and pos <= C.STATE_SIZE
  assert C.STATE_USED <= C.TK_KEEP_OFF
  a(f"  uint8_t _tail[{C.STATE_SIZE - pos}];")
  a("};")
  a(f"_Static_assert(sizeof(struct cave_state) == {C.STATE_SIZE}, \"state block size\");")
  for name, (off, kind) in fields:
    member = f"{arrays[name][0]}[{arrays[name][1]}]" if name in arrays else name
    a(f"_Static_assert(offsetof(struct cave_state, {member}) == 0x{off:03X}, \"{name}\");")
  a("#endif")
  a("")
  a("#endif")
  open(os.path.join(GEN, "gen_consts.h"), "w").write("\n".join(L) + "\n")

  assert C.CAVE_START == 0x4BB00 and C.CAL_ADDR % 4 == 0 and C.CAVE_START < C.CAL_ADDR
  assert C.CAL_ADDR + C.CAL_LENGTH <= C.CAVE_END + 1
  ents = ENT.entries(C)
  ld = ["/* GENERATED by firmware/gen/gen_consts.py from consts.py and gen/entries.py. Do not edit. */",
        f"CAVE_CODE_ORG = 0x{C.CAVE_START:X};",
        f"CAVE_CAL_ORG  = 0x{C.CAL_ADDR:X};",
        f"CAVE_CAL_END  = 0x{C.CAL_ADDR + C.CAL_LENGTH:X};",
        f"CAVE_END      = 0x{C.CAVE_END + 1:X};",
        f"stock_su      = 0x{C.SEED_HOOK_STOCK:X};   /* revision 2.5: the stock function the seed entry calls first */"]
  for e in ents:
    ld.append(f"CAVE_ENTRY_{e['name'].upper()} = 0x{e['org']:X};")
    ld.append(f"ASSERT({e['symbol']} == 0x{e['org']:X}, \"cave: entry {e['name']} ({e['symbol']}) not at 0x{e['org']:X}\");")
  ld += ["MEMORY", "{",
         f"  CODE (rx) : ORIGIN = 0x{C.CAVE_START:X}, LENGTH = 0x{C.CAL_ADDR - C.CAVE_START:X}",
         "}"]
  open(os.path.join(GEN, "gen_layout.ld"), "w").write("\n".join(ld) + "\n")
  if V6:
    # revision 3.3: region 2 (safety_checks.c), linked against region 1's symbols; code ends before the cal53 block
    assert C.R2_GUARD_LO < C.R2_ORG < C.R2_END <= C.CAL53_ADDR and C.CAL53_ADDR + C.CAL53_LENGTH <= C.R2_GUARD_HI
    ld2 = ["/* GENERATED by firmware/gen/gen_consts.py from consts.py (revision 3.3 region 2). Do not edit. */",
           "OUTPUT_FORMAT(\"elf32-sh\")", "OUTPUT_ARCH(sh)", "ENTRY(_fw_tick_body_v53)",
           "MEMORY", "{", f"  CODE2 (rx) : ORIGIN = 0x{C.R2_ORG:X}, LENGTH = 0x{C.R2_END - C.R2_ORG:X}",
           f"  CODE4 (rx) : ORIGIN = 0x{C.R4_ORG:X}, LENGTH = 0x{C.R4_END - C.R4_ORG:X}", "}",
           "SECTIONS", "{",
           "  .text2 0x%X : { *(.text .text.*) } > CODE2" % C.R2_ORG,
           "  .rodata2 ALIGN(4) : { *(.rodata .rodata.*) } > CODE2",
           "  .text4 0x%X : { *(.text4) } > CODE4" % C.R4_ORG,
           "  .data_forbidden 0xFFF85D00 (NOLOAD) : { *(.data .data.* .sdata .sdata.* .got .got.* .ctors .dtors .init_array .fini_array) }",
           "  .bss_forbidden 0xFFF85E00 (NOLOAD)  : { *(.bss .bss.* .sbss .sbss.* COMMON) }",
           "  /DISCARD/ : { *(.comment) *(.note .note.*) *(.eh_frame) *(.debug*) }",
           "}",
           "ASSERT(SIZEOF(.data_forbidden) == 0 && SIZEOF(.bss_forbidden) == 0, \"cave53: .data/.bss not allowed\");"]
    open(os.path.join(GEN, "gen_layout53.ld"), "w").write("\n".join(ld2) + "\n")
    # V6-L3: region 3 (raised_torque.c), linked like region 2 against region 1's (and region 2's) symbols; code ends before cal6
    assert C.R3_GUARD_LO < C.R3_ORG < C.R3_END <= C.CAL6_ADDR and C.CAL6_ADDR + C.CAL6_LENGTH <= C.R3_GUARD_HI
    ld3 = ["/* GENERATED by firmware/gen/gen_consts.py from consts.py (V6 region 3). Do not edit. */",
           "OUTPUT_FORMAT(\"elf32-sh\")", "OUTPUT_ARCH(sh)", "ENTRY(_g_ok_v6)",
           f"CAL6_ORG = 0x{C.CAL6_ADDR:X};",
           "MEMORY", "{", f"  CODE3 (rx) : ORIGIN = 0x{C.R3_ORG:X}, LENGTH = 0x{C.R3_END - C.R3_ORG:X}",
           f"  CODE1T (rx) : ORIGIN = 0x{C.R1T_ORG:X}, LENGTH = 0x{C.R1T_END - C.R1T_ORG:X}",
           "}",
           "SECTIONS", "{",
           "  .text1t 0x%X : { *(.text1t) } > CODE1T" % C.R1T_ORG,
           "  .text3 0x%X : { *(.text .text.*) } > CODE3" % C.R3_ORG,
           "  .rodata3 ALIGN(4) : { *(.rodata .rodata.*) } > CODE3",
           "  .data_forbidden 0xFFF85D00 (NOLOAD) : { *(.data .data.* .sdata .sdata.* .got .got.* .ctors .dtors .init_array .fini_array) }",
           "  .bss_forbidden 0xFFF85E00 (NOLOAD)  : { *(.bss .bss.* .sbss .sbss.* COMMON) }",
           "  /DISCARD/ : { *(.comment) *(.note .note.*) *(.eh_frame) *(.debug*) }",
           "}",
           "ASSERT(SIZEOF(.data_forbidden) == 0 && SIZEOF(.bss_forbidden) == 0, \"cave6: .data/.bss not allowed\");"]
    open(os.path.join(GEN, "gen_layout6.ld"), "w").write("\n".join(ld3) + "\n")
    open(os.path.join(GEN, "gen_r2_literals.txt"), "w").write(
      "".join(f"{lit:08x} {old} {val:08x} {new} {C.R2_LITERAL_FUNCS[lit]}\n" for lit, (old, val, new) in sorted(C.R2_LITERALS.items())))
  # entry placement inside the .text output section: each entry section at its fixed offset, in address order
  el = ["/* GENERATED by firmware/gen/gen_consts.py from gen/entries.py: entry sections at fixed offsets. */"]
  for e in ents:
    el.append(f". = 0x{e['org'] - C.CAVE_START:X};")
    el.append(f"KEEP(*({e['section']}))")
  open(os.path.join(GEN, "gen_entries.ld"), "w").write("\n".join(el) + "\n")
  open(os.path.join(GEN, "gen_entries.txt"), "w").write(
    "".join(f"{e['name']} {e['symbol']} {e['org']:08x} {e['hook_literal']:08x} {e['stock_target']:08x}\n" for e in ents))
  print(f"spec {SPEC} consts.py sha256 {SPEC_SHA}")
  print(f"layout: cave code 0x{C.CAVE_START:X}..0x{C.CAL_ADDR - 1:X} (linker region), calibration 0x{C.CAL_ADDR:X}.."
        f"0x{C.CAL_ADDR + C.CAL_LENGTH - 1:X} ({C.CAL_LENGTH} B), {C.CAVE_END + 1 - C.CAL_ADDR - C.CAL_LENGTH} B free above it to 0x{C.CAVE_END + 1:X}")
  print("entries: " + ", ".join(f"{e['name']} {e['symbol']} at 0x{e['org']:X} (literal 0x{e['hook_literal']:X})" for e in ents))
  print(f"gen_consts.h: {len(L)} lines; gen_snapshot.h: {n_snap} SNAPSHOT fields asserted; BUILD_ID 0x{C.BUILD_ID:02X}; state block {len(fields)} fields; cal {len(C.CAL_LAYOUT)} entries, "
        f"{C.CAL_LENGTH} bytes at 0x{C.CAL_ADDR:X}; {f'V6 steps {sorted(C.V6_STEPS)}, {len(C.R2_LITERALS)} literals; ' if V6 else ''}can_transmit 0x{can_tx:X}, 0x6B2 handle {tx['6B2']['handle']} buf "
        f"0x{tx['6B2']['buf']:X}, 0x6B3 handle {tx['6B3']['handle']} buf 0x{tx['6B3']['buf']:X}")


if __name__ == "__main__":
  main()
