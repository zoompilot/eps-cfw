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
SPEC = os.path.abspath(os.environ.get("EPS_SPEC_DIR") or os.path.join(os.path.dirname(FW), "spec25"))
sys.path.insert(0, SPEC)
import consts as C  # noqa: E402
sys.path.insert(0, HERE)
import entries as ENT  # noqa: E402
# revision guard: the cave sources are revision 2.5.3 (calibration v6, layout 4, BUILD 0x0A, split scrub, permit pair,
# engage-seed routine at the second entry, the entry_live gate, cross-field rules in cal_ok, lock-zone bounds 490/480)
assert (getattr(C, "CAL_VERSION", 0) == 6 and getattr(C, "LAYOUT_VERSION", 0) == 4 and getattr(C, "BUILD_ID", 0) == 10
        and getattr(C, "CROSS_RULES", None) == ("spd_axis_order", "spd_recip", "law_order", "law_slopes",
                                                 "ff_knee_recip", "g_pair", "release_bound", "ffcap_le_auth",
                                                 "cap_le_lock", "taper_le_cap", "clamp_le_cap", "toff_le_hi",
                                                 "cap_slope")
        and C.CAL_BOUNDS["lock_a"][1] == 490 * C.A_PER_DEG and C.CAL_BOUNDS["cap_a"][1] == 480 * C.A_PER_DEG
        and C.CAL_BOUNDS["taper_zero_a"][1] == 480 * C.A_PER_DEG
        and C.CAL_ADDR == 0x4EC00 and C.STATE_SIZE == 0x200 and "permit" in C.STATE_FIELDS and "range_ix" in C.STATE_FIELDS
        and hasattr(C, "SEED_BASE") and hasattr(C, "IO_WORDS") and C.SCRUB_HALFWORDS == 64), \
  f"{SPEC} is not spec revision 2.5.3; the cave sources are 2.5.3 (BUILD 0x0A; set EPS_SPEC_DIR to that spec)"
SPEC_SHA = hashlib.sha256(open(os.path.join(SPEC, "consts.py"), "rb").read()).hexdigest()

IMG = os.environ.get("EPS_STOCK_IMAGE", "")   # your own stock image backup (read only)

SIZES = {"u8": 1, "s8": 1, "u16": 2, "s16": 2, "u32": 4, "s32": 4, "b8": 8}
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
  for name, cid in (("6B2", C.ADDR_FB_FAST), ("6B3", C.ADDR_FB_SLOW)):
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
}
# revision 2.5: snapshot words without a consts name (the seed routine's block, read for page TBAR byte 6 only)
TICK_IN_FIELD_ADDR = {"seed_magic": lambda: C.SEED_BASE + C.SEED_FIELDS["magic"][0],
                      "seed_count": lambda: C.SEED_BASE + C.SEED_FIELDS["count"][0],
                      "seed_count_cmp": lambda: C.SEED_BASE + C.SEED_FIELDS["count"][0] + 2}
SNAP_CTYPE = {"u8": ("uint8_t", 1, 0), "u16": ("uint16_t", 2, 0), "s16": ("int16_t", 2, 1), "u32": ("uint32_t", 4, 0)}


ROW_KIND = {"s32": 0, "dmax": 1, "dmax16": 2, "u16": 3}


def range_table():
  """Revision 2.5: consts.fw_range_table() as the cave's rodata, one row per entry, in table order (the rotating check's
  word index space is the words of these rows in this order, angle_ref_mazda.Cal.range_words):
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
  import angle_ref_mazda as AR
  by_addr = {getattr(C, k): f for k, f in TICK_IN_FIELD.items()}
  by_addr.update({fn(): f for f, fn in TICK_IN_FIELD_ADDR.items()})
  assert len(by_addr) == len(TICK_IN_FIELD) + len(TICK_IN_FIELD_ADDR) == len(AR.SNAPSHOT), \
    "SNAPSHOT and tick_in differ in field count"
  L = ["/* GENERATED by firmware/gen/gen_consts.py from spec angle_ref_mazda.SNAPSHOT: struct tick_in must equal it. */",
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
  open(os.path.join(FW, "cave", "gen_snapshot.h"), "w").write("\n".join(L))
  return len(AR.SNAPSHOT)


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
  a(f" * spec dir {os.path.relpath(SPEC, os.path.dirname(FW))}")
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
             "TICK_T0", "TICK_C50", "CRC_PTR_B", "STOCK_OUT_CLAMP"):
    d(nm, getattr(C, nm))
  a("")
  a("/* ---- revision 2.4: call-gap detector, wall-clock stale, rolling calibration check, state checks ---- */")
  for nm in ("CRC_B_LO", "CRC_B_STEP", "CRC_B_HI", "TICK_CNT", "TICK_C50_PERIOD", "CALL_DT_MAX", "SCRUB_HALFWORDS",
             "RATE_CAP_Q8"):
    d(nm, getattr(C, nm))
  import angle_ref_mazda as AR
  # state_ok bounds, from the spec's own expressions (AngleRef.state_ok)
  assert AR.STATE_BOOLS == ("mode_class", "armed", "steering", "law_latched", "ref_latched"), AR.STATE_BOOLS
  d("R_Q8_BOUND", AR.R_Q8_BOUND, "|r_q8| bound")
  d("TGT_ACC_BOUND", 8192 * C.A_PER_TGT, "|tgt_acc| bound (spec 8192 x A_PER_TGT)")
  d("REF_M16_BOUND", 2 * (1 << 15), "|ref_m16| bound (spec 2 x 2^15)")
  assert all(0 <= f < 32 for f in AR.STATE_FAULTS)
  d("STATE_FAULT_MASK", sum(1 << f for f in set(AR.STATE_FAULTS)), f"fault in {AR.STATE_FAULTS}")
  rows = range_table()
  ix = {r[0]: k for k, r in enumerate(rows)}
  n_words = sum(r[2] for r in rows)
  import angle_ref_mazda as AR2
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
  a("")
  a("/* ---- hook, cave, state block ---- */")
  for nm in ("HOOK_LITERAL", "LKAS_OUTPUT", "CAVE_START", "CAVE_END", "CAL_ADDR", "STATE_BASE", "STATE_SIZE", "STATE_MAGIC",
             "BUILD_ID", "LAYOUT_VERSION", "SEED_PERMIT_YES"):
    d(nm, getattr(C, nm))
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
             "ID_STOCK_CLIP", "ID_AUTH_CLIP", "ID_SHAPER_CLAMP", "ID_TGT_CLAMP", "ID_BYTE1_MASK", "PAGE_IDENT", "PAGE_LAW", "PAGE_LOOP", "PAGE_MOTOR",
             "PAGE_TBAR", "PAGE_SPEED", "CTR_RESTART_FRAMES"):
    d(nm, getattr(C, nm))
  n_pages = len(C.PAGE_SEQ)
  assert n_pages & (n_pages - 1) == 0, "PAGE_SEQ length must be a power of two (index wraps with a mask, no division)"
  d("N_PAGES", n_pages)
  d("PAGE_MASK", n_pages - 1)
  a(f"#define PAGE_SEQ_INIT {{{', '.join(str(p) for p in C.PAGE_SEQ)}}}")
  a("")
  a("/* reason codes */")
  for nm in sorted(k for k in dir(C) if k.startswith("R_") and isinstance(getattr(C, k), int)):
    d(nm, getattr(C, nm))
  a("")
  a("/* ---- fixed point ---- */")
  for nm in ("A_PER_M16", "A_PER_TGT", "Q16", "Q8", "S16_SYM", "GINV_SHIFT", "SLOT_SHIFT", "FLAG_LOOP_PD", "FLAG_FF_CAP", "N_SPD",
             "ROW_LEN", "LAW_MIN_GAP", "RELEASE_BOUND_TICKS", "SPEED_SLEW_DN_Q15", "SPEED_SLEW_UP_Q15", "UDIV24_MAX"):
    d(nm, getattr(C, nm))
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
  for name, (off, kind) in fields:
    assert off >= pos, name
    if off > pos:
      a(f"  uint8_t _pad{pad}[{off - pos}];")
      pad += 1
    sz = SIZES[kind]
    assert off % min(sz, 4) == 0, f"{name} misaligned"
    if kind == "b8":
      a(f"  uint8_t {name}[8];")
    else:
      a(f"  {CTYPE[kind]} {name};")
    pos = off + sz
  assert pos <= C.STATE_USED <= C.STATE_SIZE
  a(f"  uint8_t _tail[{C.STATE_SIZE - pos}];")
  a("};")
  a(f"_Static_assert(sizeof(struct cave_state) == {C.STATE_SIZE}, \"state block size\");")
  for name, (off, kind) in fields:
    a(f"_Static_assert(offsetof(struct cave_state, {name}) == 0x{off:03X}, \"{name}\");")
  a("#endif")
  a("")
  a("#endif")
  open(os.path.join(FW, "cave", "gen_consts.h"), "w").write("\n".join(L) + "\n")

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
  open(os.path.join(FW, "cave", "gen_layout.ld"), "w").write("\n".join(ld) + "\n")
  # entry placement inside the .text output section: each entry section at its fixed offset, in address order
  el = ["/* GENERATED by firmware/gen/gen_consts.py from gen/entries.py: entry sections at fixed offsets. */"]
  for e in ents:
    el.append(f". = 0x{e['org'] - C.CAVE_START:X};")
    el.append(f"KEEP(*({e['section']}))")
  open(os.path.join(FW, "cave", "gen_entries.ld"), "w").write("\n".join(el) + "\n")
  open(os.path.join(FW, "cave", "gen_entries.txt"), "w").write(
    "".join(f"{e['name']} {e['symbol']} {e['org']:08x} {e['hook_literal']:08x} {e['stock_target']:08x}\n" for e in ents))
  print(f"spec {SPEC} consts.py sha256 {SPEC_SHA}")
  print(f"layout: cave code 0x{C.CAVE_START:X}..0x{C.CAL_ADDR - 1:X} (linker region), calibration 0x{C.CAL_ADDR:X}.."
        f"0x{C.CAL_ADDR + C.CAL_LENGTH - 1:X} ({C.CAL_LENGTH} B), {C.CAVE_END + 1 - C.CAL_ADDR - C.CAL_LENGTH} B free above it to 0x{C.CAVE_END + 1:X}")
  print("entries: " + ", ".join(f"{e['name']} {e['symbol']} at 0x{e['org']:X} (literal 0x{e['hook_literal']:X})" for e in ents))
  print(f"gen_consts.h: {len(L)} lines; gen_snapshot.h: {n_snap} SNAPSHOT fields asserted; BUILD_ID 0x{C.BUILD_ID:02X}; state block {len(fields)} fields; cal {len(C.CAL_LAYOUT)} entries, "
        f"{C.CAL_LENGTH} bytes at 0x{C.CAL_ADDR:X}; can_transmit 0x{can_tx:X}, 0x6B2 handle {tx['6B2']['handle']} buf "
        f"0x{tx['6B2']['buf']:X}, 0x6B3 handle {tx['6B3']['handle']} buf 0x{tx['6B3']['buf']:X}")


if __name__ == "__main__":
  main()
