"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The numbers of the angle controller: where its code and data sit in flash and RAM, the wire format, every fixed limit,
and the format and bounds of the calibration. The builder, the header generator (firmware/gen/gen_consts.py), the
emulator checks and the reference model all read them from here, so no number is typed twice.

  import consts as C      gives these names plus the ones of stock_map.py (what the stock firmware has) and
                          vehicle_model.py (the car and panda's limits).

calibration.py holds the tuning values. The rule: a value a car could reasonably be tuned with is a calibration word, a
value that keeps the car safe is a constant here, so that no calibration can loosen it.

The controller runs once per 4 ms tick, right before stock's own LKAS output function. reference_model.py lists the
stages of a tick in order; the sections below follow the same order.

Units:
  A              the internal angle, 1/160 deg of the steering wheel. 1/16 deg (the sensors) is 10 A and 0.1 deg (the
                 wire) is 16 A, both exact.
  Q8, Q16, ...   fixed point: the value times 2^8, 2^16.
  output units   torque, as the EPS counts it. One is 0.7217 counts of message 0x241; stock's largest request is 1724.
  slot units     the same torque divided by stock's gain G: slot = output units x 1024 / G.
  speed          0.5 km/h per count, 0..600 ("raw").
  motor speed    0.1245 deg/s of the steering wheel per count.
  driver torque  256 = 1 Nm = 10 counts of message 0x240.
  ticks          4 ms. 250 ticks are one second.
"""
import hashlib
import math
import os
import struct

import calibration
from stock_map import *  # noqa: F401,F403
from vehicle_model import *  # noqa: F401,F403

# Every file of this folder whose values can reach the generated C header or the calibration blocks. The header carries
# spec_sha256(), and the builder refuses compiled code whose header was made from another spec than the one it loads.
SPEC_FILES = ("consts.py", "stock_map.py", "vehicle_model.py", "calibration.py", "confirmed_cals.py",
              "reference_model.py", "engage_seed.py", "can_frames.py", "fixed_point.py")


def spec_sha256():
  """One SHA-256 over SPEC_FILES: of each its name, a zero byte, its content and a zero byte."""
  h = hashlib.sha256()
  for name in SPEC_FILES:
    with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), name), "rb") as f:
      h.update(name.encode() + b"\0" + f.read() + b"\0")
  return h.hexdigest()


# ---- fixed point ---------------------------------------------------------------------------------------------------
TICK_S = 0.004
A_PER_DEG = 160
A_PER_M16 = 10              # A per 1/16 deg
A_PER_TGT = 16              # A per 0.1 deg
Q16 = 1 << 16
Q8 = 1 << 8
S16_SYM = 32767             # every signed value is saturated to the same size both ways, so left and right behave alike
N_SPD = 6                   # knots of a table over speed
RATE_A2W_Q8 = 3213          # motor speed counts per A per tick, Q8: 1 A per tick is 1.5625 deg/s
UDIV24_MAX = 1 << 24        # the CPU's divide is not used; udiv24 divides numbers below 2^24 by shifts and subtractions

# ---- the patch in flash --------------------------------------------------------------------------------------------
# Four runs of erased flash hold the code. Around each of them at least 16 bytes stay erased, and the builder checks
# that. All of it lies inside stock's start-up sum (0xC000-0x5FF7F), which the builder works out again.
#
# Region 1 holds the main part of the controller and the calibration. Its code is frozen: it is kept byte for byte, and
# what has to change is added in the other regions instead. Region 1 calls its own functions through pointers in flash,
# so a replacement only needs its pointer changed; R2_LITERALS lists them.
CAVE_START = 0x4BB00        # region 1, controller.c. The byte at 0x4BAB1 belongs to stock's start-up data.
CAVE_END = 0x4FFFF
R1_CODE_END = 0x4EF4E       # end of the frozen code (exclusive)
R1T_ORG = 0x4EF50           # stage_clamp_v6 alone, in the space between the frozen code and the calibration
R1T_END = 0x4EFFC
CAL_ADDR = 0x4F00C          # the main calibration block, up to the end of region 1
R1_CAL_ROWS = 0x4ECA0       # region 1's table of calibration ranges; the code in region 2 reads it there
R2_GUARD_LO = 0x5B1CC       # region 2, safety_checks.c. Stock's self-test pointers end right before the guard.
R2_ORG = 0x5B1DC
R2_END = 0x5BFE4
CAL53_ADDR = 0x5BFE4        # the monitors' calibration block
CAL53_LENGTH = 12
R2_GUARD_HI = 0x5C000       # stock code goes on here
R3_GUARD_LO = 0x5749E       # region 3, raised_torque.c
R3_ORG = 0x574B0
R3_END = 0x57BA0
CAL6_ADDR = 0x57BA0         # the calibration block of the raised torque limit
CAL6_LENGTH = 72
R3_GUARD_HI = 0x57C00
R4_GUARD_LO = 0x479E0       # region 4, the rest of safety_checks.c
R4_ORG = 0x479F0
R4_END = 0x48000
CAVE2_START, CAVE2_END = R2_ORG, R2_END - 1
CAVE_REGIONS = ((CAVE_START, CAL_ADDR), (R2_ORG, R2_END), (R3_ORG, R3_END))     # (start, end exclusive)

BUILD_ID = 0x16             # sent on page IDENT; openpilot decides by it and by the calibration's ID what it may ask for
BUILD_ID_R1 = 0x14          # what the frozen code of region 1 would send; frame_slow_v53 puts BUILD_ID in its place

# Pointers in region 1 that name a function in another region: address -> (the function region 1 was built with, that
# function's address, the function it names now). Names ending in _v53 and _v6 say which region the replacement is in.
R2_LITERALS = {
  0x4E7F8: ("fw_tick_body", 0x4E560, "fw_tick_body_v53"),       # a tick, with the checks of region 2
  0x4E554: ("frame_slow", 0x4E29C, "frame_slow_v53"),           # message 0x6B3, with the pages added since
  # the same arithmetic without loops, to save time
  0x4D304: ("mul_shr16", 0x4BBE0, "mul_shr16_v53"),
  0x4D3A4: ("mul_shr16", 0x4BBE0, "mul_shr16_v53"),
  0x4D5AC: ("mul_shr16", 0x4BBE0, "mul_shr16_v53"),
  0x4D6C4: ("mul_shr16", 0x4BBE0, "mul_shr16_v53"),
  0x4DA10: ("mul_shr16", 0x4BBE0, "mul_shr16_v53"),
  0x4DE60: ("mul_shr16", 0x4BBE0, "mul_shr16_v53"),
  0x4D6C0: ("interp", 0x4D298, "interp_v53"),
  0x4DA14: ("interp", 0x4D298, "interp_v53"),
  0x4D3B4: ("interp_floor", 0x4D308, "interp_floor_v53"),
  0x4D3D4: ("interp_floor", 0x4D308, "interp_floor_v53"),
  0x4D6D0: ("interp_floor", 0x4D308, "interp_floor_v53"),
  0x4DB28: ("interp_floor", 0x4D308, "interp_floor_v53"),
  0x4E138: ("interp_floor", 0x4D308, "interp_floor_v53"),
  0x4E14C: ("udiv24", 0x4BC0C, "udiv24_v6"),
  # the raised torque limit and what guards it
  0x4E110: ("d_limit", 0x4D440, "d_limit_v6"),
  0x4D0F4: ("g_ok", 0x4CF80, "g_ok_v6"),
  0x4D21C: ("slew_ok", 0x4D178, "slew_ok_v6"),
  0x4DA1C: ("taper", 0x4D5C0, "taper_v6"),
  0x4DE68: ("mul_shr14", 0x4BBD4, "mul_shr14_env"),
  0x4E7FC: ("write_permit", 0x4BF4A, "write_permit_v6"),
  0x4E120: ("stage_authority", 0x4DB7C, "sec_check"),
  0x4E114: ("stage_clamp", 0x4D3E4, "stage_clamp_v6"),
}
# the region-1 function that calls through each pointer; the build looks for the pointer inside it
R2_LITERAL_FUNCS = {
  0x4E7F8: "fw_tick", 0x4E554: "stage_telemetry", 0x4D304: "interp", 0x4D3A4: "interp_floor", 0x4D5AC: "stage_shaper",
  0x4D6C4: "stage_ff", 0x4DA10: "stage_loop", 0x4DE60: "stage_output", 0x4D6C0: "stage_ff", 0x4DA14: "stage_loop",
  0x4D3B4: "auth_cap", 0x4D3D4: "ff_cap", 0x4D6D0: "stage_ff", 0x4DB28: "stage_loop", 0x4E138: "steer",
  0x4E14C: "steer", 0x4E110: "steer", 0x4D0F4: "stage_gate", 0x4D21C: "write_slot", 0x4DA1C: "stage_loop",
  0x4DE68: "stage_output", 0x4E7FC: "fw_tick", 0x4E120: "steer", 0x4E114: "steer",
}
CLAMP_WORD = 0x4E114        # the pointer to the angle clamp. g_ok_v6 compares it before steering starts.

# ---- the patch's RAM -----------------------------------------------------------------------------------------------
# Two blocks nothing in stock refers to: the controller's state and, behind it, the engage-seed routine's.
STATE_BASE = 0xFFF85D00
STATE_SIZE = 0x200
STATE_USED = 0x100          # bytes in use at the start of the block
STATE_MAGIC = 0x414E4731    # "ANG1". Any other value (after power-up, or cleared on a state fault): the block starts anew.
TK_KEEP_OFF = 0x1FC         # the last word of the block survives that; only stock's RAM test at power-up clears it
# The stock cells the stages of a tick write, only while they steer, with their size. After them dead_cells writes SLOT,
# DAMP_CELL and RQ_CELL on every call, normally with the value they had, and on a fault FADE_GAIN and FAULT_WORD.
ALLOWED_STOCK_WRITES = {SLOT: 2, FADE_GAIN: 2, FADE_INTEG: 4}
# the cells a transmit writes: the two message buffers and can_transmit's own pending words
ALLOWED_TX_WRITES = {TX_BUF[TX_HANDLE_SLOW]: 8, TX_BUF[TX_HANDLE_FAST]: 8, TX_PEND[TX_HANDLE_FAST]: 2,
                     TX_PEND[TX_HANDLE_SLOW]: 2}

# name -> (offset, type). The C struct is generated from this table. Types: u8, s16, u32 ... big-endian; b8 = 8 bytes.
STATE_FIELDS = {
  "magic": (0x000, "u32"),
  # the command
  "mode_class": (0x004, "u8"),      # 1: the last good 0x243 was an angle frame, 0: a stock frame
  "armed": (0x005, "u8"),           # a STANDBY frame has come since the last end; DRIVE may start steering
  "fault": (0x006, "u8"),           # the latched reason code, or 0
  "reason": (0x007, "u8"),          # this tick's reason code
  "last_ctr": (0x008, "u8"),        # counter of the last good frame, 0xFF = none
  "since_good": (0x009, "u8"),      # not used
  "since_acc": (0x00A, "u8"),       # ticks since a target was accepted
  "rej": (0x00B, "u8"),             # targets refused in a row
  "tgt_acc": (0x00C, "s32"),        # the accepted target, A
  "req_mode": (0x010, "u8"),        # MODE_STANDBY, MODE_DRIVE or 0
  # the angle reference
  "ref_latched": (0x011, "u8"),
  "latch_ctr": (0x012, "u8"),       # ticks in a row on which the two angle sources agreed
  "mm_ctr": (0x013, "u8"),          # ticks in a row on which they differed too much
  "ref_m16": (0x014, "s32"),        # what M_REL reads at 0 deg, 1/16 deg
  # steering
  "steering": (0x018, "u8"),
  "law_latched": (0x019, "u8"),     # handed over to the driver
  "hi_ctr": (0x01A, "u8"),          # not used
  "off_ctr": (0x01B, "u8"),         # ticks in a row on which the driver had let go
  "r_q8": (0x01C, "s32"),           # the shaped reference, A << 8
  "v_q8": (0x020, "s32"),           # its speed, A per tick << 8
  "i_q16": (0x024, "s32"),          # integrator, output units << 16
  "g_auth": (0x028, "s32"),         # gain of the engage ramp, Q16
  "gl": (0x02C, "s32"),             # gain of the return after a hand-over, Q16
  "sat_last": (0x030, "u8"),        # the slew limiter held the output back on this tick
  "cal_state": (0x031, "u8"),       # 1: the calibration is sound, 2: it is not (until the next power-up)
  # stock's gain G and what follows from it
  "g_cached": (0x032, "s16"),       # G as last seen
  "ginv": (0x034, "s32"),           # floor(2^24 / G)
  "rl_slot": (0x038, "s32"),        # the output's step per tick, slot units
  "slot_consumed": (0x03C, "s16"),  # the slot value stock used last: ours, or its own after a stock tick
  "clamp_flag": (0x03E, "u8"),      # not used
  # telemetry
  "tx_pending": (0x03F, "u8"),      # bit 0: send the fast frame now, bit 1: the slow one
  "tx_c3": (0x040, "u8"),           # ticks until the next pair
  "tx_restart": (0x041, "u8"),      # pairs still to send with counter 0
  "ctr_fast": (0x042, "u8"),
  "ctr_slow": (0x043, "u8"),
  "theta16": (0x044, "s16"),        # the measured wheel angle, 1/16 deg
  "slot_last": (0x046, "s16"),
  "tx_fast": (0x048, "b8"),
  "tx_slow": (0x050, "b8"),
  "rl_rel_slot": (0x058, "s32"),    # the output's step per tick on the way to 0 after an end, slot units
  "d_pre": (0x05C, "s32"),          # the law's demand before it is limited, output units
  "id_flags": (0x060, "u8"),        # ID_* bits of this tick
  "page_ix": (0x061, "u8"),         # place in the page cycle
  "jump_credit": (0x064, "s32"),    # how far the target may still move, A
  # missed calls and the rolling check of the calibration
  "tick_t0": (0x068, "u16"),        # TICK_T0, TICK_C50 and CRC_PTR_B (crc_b) as read on the previous call
  "tick_c50": (0x06A, "u8"),
  "tick_ok": (0x06B, "u8"),         # 1 once they have been read
  "stale_cnt": (0x06C, "u32"),      # TCNT_1 counts since the last good frame
  "scrub_ix": (0x070, "u16"),       # next halfword of the rolling sum
  "scrub_sum": (0x074, "u32"),
  "slot_cmp": (0x078, "u16"),       # ~slot_consumed, written with it, so that one flipped bit shows
  "crc_b": (0x07C, "u32"),
  "permit": (0x080, "u16"),         # for the engage-seed routine: SEED_PERMIT_YES or 0 ...
  "permit_cmp": (0x082, "u16"),     # ... and its complement
  "range_ix": (0x084, "u16"),       # next word of the rolling range check
  # the last eleven motor speeds, newest first
  **{f"wop_h{k}": (0x08C + 2 * k, "s16") for k in range(11)},
  # the slew monitor's own copy of the last slot, and its complement. No other code reads or writes the two.
  "mon_slot": (0x086, "s16"),
  "mon_cmp": (0x088, "u16"),
  # the driver
  "hands": (0x0A4, "u8"),           # 3 handed over, else 0
  "hand_ctr": (0x0A5, "u8"),        # not used
  "h_ctr": (0x0A6, "u8"),           # ticks in a row the hand has pushed against the output
  "blend": (0x0A8, "s32"),          # not used
  "gh": (0x0AC, "s32"),             # gain against an opposing hand, Q16
  # the self-check
  "tc_ctr": (0x0B0, "u16"),
  "tcf": (0x0B2, "u8"),             # bit 0: a hand helps on this tick
  "tc_trips": (0x0B3, "u8"),        # TRACK_FAULT ends so far
  "dr_ctr": (0x0B4, "u8"),          # quiet ticks on which the two angle sources have drifted apart
  # the push against a stalled wheel
  "s_fall": (0x0B5, "u8"),          # 1 until the output has come down again after one
  "stall_s": (0x0B6, "s16"),        # its size, output units
  "latch_sum": (0x0B8, "s16"),      # sum of the differences while the reference latches, 1/16 deg
  # the trim of the angle reference
  "trim_q16": (0x0BC, "s32"),       # learned, 1/16 deg << 16
  "trim_app": (0x0C0, "s16"),       # applied on this tick, 1/4096 deg
  "trim_learn": (0x0C2, "u8"),
  # the monitors of region 2
  "auth_n": (0x0C4, "u8"),          # not used
  "set_id": (0x0C5, "u8"),          # stock's assist set, or 0 if it can't be trusted
  "v53e": (0x0C6, "u8"),            # the items in force (EN_*): the low byte ...
  "tele_ix": (0x0C3, "u8"),         # place in the measurement cycle on page TRIM
  "spd_first": (0x0C7, "u8"),       # after a restart: page SPEED goes out next
  "v53e_hi": (0x0C8, "u8"),         # ... and the high byte
  "fp_b": (0x0CC, "s32"),           # the output check's memory: the last slot value, twice (or with its complement)
  # the raised torque limit
  "c6_ok": (0x0D0, "u8"),           # its calibration block passed the last full check
  "c6_ix": (0x0D1, "u8"),           # next word of the check, and the sum so far
  "c6_acc": (0x0D2, "u16"),
  "env_z": (0x0D4, "s32"),          # the angle at which no outward torque is left, A
  "env_k": (0x0D8, "u16"),          # slope towards it, Q16 per A; 0 = off
  "rel_x": (0x0DA, "u8"),           # release step: 3 the fast one, REL_X_SLOW the slow one, else the normal one
  "v6f": (0x0DB, "u8"),             # V6F_* bits
  "env_w": (0x0DC, "u32"),          # the gain it gives, inverted for angles below 0
  "rl_hi": (0x0E0, "s16"),          # -1: stock's limit until the wheel is back at the reference after an override
  "away": (0x0E2, "s16"),           # the runaway counter
  "far": (0x0E4, "s16"),            # the counter of a wheel far off the reference
  "far_s": (0x0E6, "s16"),          # the slot on the tick before
  "warn": (0x0E8, "s16"),           # the counter of the warning; -1 once it has been given
  "ang_f": (0x0EC, "s32"),          # low-passed angle, A x 16
  "rb_n": (0x0EA, "u8"),            # ticks left in which a second bad read-back counts
  "rq_n": (0x0EB, "u8"),            # ticks in angle mode, up to RQ_ARM
  "lim6": (0x0CA, "s16"),           # the torque limit of this tick
  "lo6": (0x0C9, "u8"),             # stock's limit was under it on the last tick
  "ow_n": (0x0F0, "u8"),            # ticks left in which a second wrong output counts
  "scl_l": (0x0F1, "u8"),           # the last tick's look at the motor speed's scale ...
  "req_l": (0x0F2, "u8"),           # ... and at REQ_WORD
  "sec_p": (0x0F3, "u8"),           # the second computation: whose turn it is, ...
  "sec_i": (0x0F4, "s32"),          # ... its integrator, ...
  "sec_h": (0x0F8, "s16"),          # ... the motor speed that has left wop_h, ...
  "sec_n": (0x0FA, "u8"),           # ... and ticks left in which a second difference counts
  # the last word of the block, which a restart of the block leaves alone
  "tk": (0x1FC, "u8"),              # TRACK_FAULT ends since power-up ...
  "tk_cmp": (0x1FD, "u8"),          # ... and the complement
  "v53f": (0x1FE, "u8"),            # what stage_v53 found (V53F_*)
}


def _state_map_ok():
  """No two fields share a byte, each is aligned to its size, and each lies in the used part or in the kept word."""
  size = {"u8": 1, "u16": 2, "s16": 2, "u32": 4, "s32": 4, "b8": 8}
  used = {}
  for name, (off, kind) in STATE_FIELDS.items():
    n = size[kind]
    assert kind == "b8" or off % n == 0, f"state field {name} at {off:#x} is not aligned"
    assert off + n <= STATE_USED or TK_KEEP_OFF <= off <= STATE_SIZE - n, f"state field {name} at {off:#x} is outside"
    for b in range(off, off + n):
      assert b not in used, f"state fields {name} and {used[b]} overlap at {b:#x}"
      used[b] = name
  return True


assert _state_map_ok()

# ---- the commands: message 0x243 -----------------------------------------------------------------------------------
# An angle frame is a stock LKAS frame with the torque request at 0 and a marker where stock's camera sends 0x8. The
# marker, the mode and the target lie in fields stock parses and does not use for torque.
ADDR_LKAS = 0x243
REQ_ZERO = 0x800            # LKAS_REQUEST of every angle frame: no torque
MARKER = 0x5                # P_P8 bits 11:8
MODE_STANDBY = 1            # P_P8 bits 7:6: arms the controller, and clears a latched fault
MODE_DRIVE = 2              # steer
TARGET_BITS = 14            # P_P8 bits 1:0 and P_PA: 0.1 deg, the sign and zero of STEER_ANGLE in message 0x082

# ---- the reports: messages 0x219 and 0x6B3 -------------------------------------------------------------------------
# A pair goes out every 3 ticks (12 ms) in angle mode, and at once on a tick that ends steering. Nothing is sent in
# stock mode. 0x219 is the highest free ID below the extended frames panda sends in the radar race (base 0x21A): those
# hold back every higher ID for up to 50 ms, and panda stops commanding angles without this message.
ADDR_FB_FAST = 0x219
ADDR_FB_SLOW = 0x6B3
LAYOUT_VERSION = 5          # 0x6B3 byte 0, high nibble
TX_FAST_PERIOD = 3
TX_SLOW_PERIOD = 3
# The counter runs 1..15. The first two pairs after a pause carry 0, both with page IDENT, so that the receiver sees the
# start even if one is lost.
CTR_RESTART = 0
CTR_RESTART_FRAMES = 2
# 0x219 byte 5, low nibble
FB_RUNNING, FB_REF_LATCHED, FB_ARMED, FB_FAULT = 8, 4, 2, 1
# 0x6B3 byte 1, bits 4:0. The state word id_flags holds them with one more bit that travels on page MOTOR.
ID_D_SAT = 1                # the demand is above the torque limit
ID_RL_ACTIVE = 2            # the slew limiter holds the output back
ID_STOCK_CLIP = 4           # ID_D_SAT, and the limit is stock's
ID_AT_LIMIT = 8             # the torque is at its limit and the error asks for more
ID_TGT_CLAMP = 16           # the target was cut to the clamp row
ID_BYTE1_MASK = 0x1F
ID_SHAPER_CLAMP = 32        # the reference is slowing down for the edge of the clamp

# 0x6B3 byte 1, bits 7:5: what bytes 4 to 6 carry. protocol/ describes every page.
PAGE_IDENT, PAGE_LAW, PAGE_LOOP, PAGE_MOTOR, PAGE_TRIM, PAGE_SPEED, PAGE_LIMIT = 0, 1, 2, 3, 4, 5, 6
PAGE_CYCLE = (PAGE_LOOP, PAGE_MOTOR, PAGE_LAW, PAGE_TRIM, PAGE_MOTOR, PAGE_LAW, PAGE_SPEED, PAGE_IDENT)
# Page TRIM runs through eight sub-pages (tele_ix). Two of them go out as page LIMIT, one carries the pass timer, the
# rest the trim itself. Byte 6 bits 4:1 hold the assist set (0..10) or, on the pass timer, this code.
LIMIT_SUBPAGES = (3, 5)
MEAS_PASS = 15              # bytes 4 and 5: TCNT_1 counts (0.8 us) from the start of the tick to the building of the frame

# ---- reason codes --------------------------------------------------------------------------------------------------
# 0x219 byte 6, high nibble. Why the controller does not steer, or R_STEERING.
R_STEERING = 0
R_NO_REQUEST = 1            # stock frames, or STANDBY
R_MODE_SWITCH_PENDING = 2   # DRIVE without a STANDBY before it
R_PROTOCOL = 3              # an angle frame with a reserved bit set or an unknown mode
R_JUMP = 4                  # targets moved faster than panda allows
R_STALE = 5                 # no good frame for stale_ticks
R_ANGLE_INVALID = 6         # no angle reference yet, or message 0x082 is invalid
R_AUTHORITY_ZERO = 7        # handed over to the driver
R_STOCK_INHIBIT = 8         # stock has left its torque-on state, or a monitor of stage_v53 forbids steering
R_ANGLE_MISMATCH = 9        # the two angle sources disagree
R_CAL_INVALID = 10          # the calibration or G is not sound
R_SPEED_INVALID = 11        # stock does not trust the speed
R_CALL_GAP = 12             # the controller was not called on every tick
R_STATE_FAULT = 13          # a state word is outside its range: output 0 at once, and the block starts anew
R_SLEW = 14                 # the slew monitor or the output check found an output that must not be
R_TRACK_FAULT = 15          # the wheel does not follow and nothing explains it
REASON_NAMES = {0: "STEERING", 1: "NO_REQUEST", 2: "MODE_SWITCH_PENDING", 3: "PROTOCOL", 4: "JUMP", 5: "STALE",
                6: "ANGLE_INVALID", 7: "AUTHORITY_ZERO", 8: "STOCK_INHIBIT", 9: "ANGLE_MISMATCH", 10: "CAL_INVALID",
                11: "SPEED_INVALID", 12: "CALL_GAP", 13: "STATE_FAULT", 14: "SLEW", 15: "TRACK_FAULT"}
# PROTOCOL, JUMP, STALE, ANGLE_MISMATCH, SLEW and TRACK_FAULT latch in the state word fault: only a fresh STANDBY frame
# or a stock frame clears them. The others end with their cause.

# ---- missed calls and the rolling check of the calibration ---------------------------------------------------------
# The calibration stays in flash and is read there on every use. On every call three things are checked: the words this
# call uses (IO_WORDS, STEER_WORDS and the two knots of KNOT_TABLES around the speed), 8 words of the range table in
# turn, and 64 halfwords of the rolling sum (the whole block in 32 calls). So a word out of its range is never used, and
# any flipped bit is found within 64 calls (a quarter of a second).
CALL_DT_MAX = 10000         # TCNT_1 counts: a call more than 8 ms after the previous one is a gap
SCRUB_HALFWORDS = 64
RANGE_WORDS_PER_CALL = 8

# ---- stage_v53: modes in which it must not steer -------------------------------------------------------------------
# The calibration word v53_en switches the items on, one bit each. The bits of items that no longer have code (EN_I,
# EN_A, EN_U, EN_F, EN_V) are at the end of this file; v6_cal refuses a calibration that sets one.
EN_J = 2                    # end when stock runs the motor in a fallback mode
EN_S = 4                    # end in service and test modes
EN_G = 8                    # steer only on assist sets named in set_mask
EN_K = 16                   # latch the angle reference on the coarse angle once stock has moved the fine one
EN_T = 32                   # report all of this on pages TRIM, MOTOR and SPEED
EN_M = 128                  # the sub-pages of page TRIM (needs EN_T)
EN_ALL = 2047               # the bits the firmware accepts
EN_INHIBIT = 15             # the items that end steering: V53F_* bits 0 to 3
# state word v53f
V53F_AUTH_LOST = 1          # not set any more
V53F_MODE = 2               # stays until power-off
V53F_SERVICE = 4
V53F_SET_BAD = 8
V53F_FINE_BAD = 16          # the fine zero of the motor angle is not plausible
V53F_LIMP = 32              # stock limits the motor voltage (reported only)
V53F_AUTH_HELD = 64         # not set any more
V53F_ALL = 127
SET_MASK_ALL = 0x7FE        # assist sets 1 to 10. Set 11 is stock's service set.
V53_WORDS = ("v53_en", "set_mask")
# the stock cells it reads itself, in this order, once per call. The rest of the controller reads stock RAM only through
# one snapshot at the start of the call; the stack has no room for these there.
V53_READS = ((ALLOWED, "s16"), (REQ_WORD, "u16"), (REQ_TEST, "u16"), (MIDPT_ARM, "u8"), (MODE_E0, "u8"),
             (MODE_E45, "u16"), (SVC_FCFD, "u16"), (SVC_A45A, "u8"), (SPD_SCALE, "u16"), (CCP_FLAGS, "u8"),
             (CCP_UNLOCK, "u8"), (CONFIG_WORD, "u32"), (SET_ID, "u32"), (ASSIST_MODE, "u8"), (SET_OFF_A488, "u32"),
             (SET_OFF_A490, "u32"), (FINE_BAD, "u8"))
V53_READS_LATCH = ((M_OFFSET, "s16"),)                                      # while the reference latches
V53_READS_TELE = ((M_OFFSET, "s16"), (FINE_BAD, "u8"), (TCNT_1, "u16"))     # on page TRIM

# ---- stage_feedback: the angle reference ---------------------------------------------------------------------------
# M_REL is fast and exact but starts anywhere at each ignition. The reference is its value at 0 deg, latched once the
# absolute motor angle and message 0x082 have agreed long enough, and corrected by their mean difference.
LATCH_AVG_SHIFT = 4         # the mean is over the first 16 ticks of agreement
LATCH_AVG_N = 1 << LATCH_AVG_SHIFT
# Stock's fine correction can move M_ABS by up to 2.4 deg in the middle of a drive. With EN_K the latch then uses the
# coarse angle M_REL - M_OFFSET instead, which the correction leaves alone.
K_CONF_MIN = 100            # only with this confidence (ABS_OK_W),
K_OFF_MAX = 24000           # an offset of at most this (1500 deg),
K_MOVED16 = 24              # and the two more than 1.5 deg apart: M_ABS is 12 ms old on a moving wheel, and stock's fine
                            # zero leaves it up to 1 deg off on ordinary drives
GATE_TOL16 = 36             # steering starts only with the reference within 2.25 deg of message 0x082
DR_N = 250                  # a slow drift: this many quiet ticks (wheel still, no hand) with the two more than
DR_ADD16 = 24               # latch_tol16 + 1.5 deg apart drop the reference
assert GATE_TOL16 < 24 + DR_ADD16

# stage_trim: twist and play of the column leave a constant offset of up to about 0.8 deg per ignition, which would hold
# the car off the lane's centre at speed. The trim learns it on straight, quiet road and takes it out at speed only.
TRIM_V_LEARN = 110          # learn from 55 km/h,
TRIM_W = 16                 # with the wheel slower than 2 deg/s,
TRIM_T = 77                 # no hand on it (0.3 Nm)
TRIM_SLOT = 300             # and little output
TRIM_K_TAU = 26             # Q16 per tick: a time constant of 10 s
TRIM_SLEW = 210             # at most 0.05 deg/s
TRIM_MAX = 16 << 16         # at most 1 deg (Q16 sixteenths)
TRIM_V0 = 80                # none of it up to 40 km/h,
TRIM_K_RECIP = 1093         # all of it from 55 km/h
TRIM_Q15 = 1 << 15

# ---- stage_shaper and stage_loop -----------------------------------------------------------------------------------
RATE_CAP_Q8 = 40960         # the reference never moves faster than 250 deg/s,
ACC_CAP_Q8 = 819            # nor speeds up by more than 1250 deg/s^2: upper bounds of the calibration words
# The motor speed is low-passed over 12 ticks: 64 x 0.25 x 0.75^k, cut off so that the sum is 64. The delay is 10.6 ms.
# A finite filter forgets: no reading stays in the state for longer than 12 ticks.
WOP_FIR_W = (17, 12, 9, 7, 5, 4, 3, 2, 2, 1, 1, 1)
WOP_FIR_SHIFT = 6
WOP_NH = len(WOP_FIR_W) - 1
assert sum(WOP_FIR_W) == 1 << WOP_FIR_SHIFT
# integrator
E_INT_SAT = 160             # it sees an error of at most 1 deg
I_FAST = 4                  # it runs back 4 times as fast while it works against
I_FAST_E_A = 320            # an error of more than 2 deg
I_ZC = 100                  # and is cut to 100 output units when a fast reference passes through straight ahead: what it
                            # learned in one curve has the wrong sign in the next
# A stalled wheel: the loop alone may ask for less than the limit allows, so an extra push fills the gap.
STALL_W = 80                # the wheel is slower than 10 deg/s
STALL_E_A = 800             # and 5 deg or more off the reference
STALL_STEP = 8              # the push grows by this much per tick, output units
STALL_DECAY = 32            # and goes away by this much
STALL_LEAD = 8              # it starts to go away 8 times earlier than it would have to before the reference arrives

# ---- the torque limit and the slew limiter -------------------------------------------------------------------------
D_LIMIT_V6_MAX = STOCK_OUT_CLAMP    # 2208: no ceiling and no word of a limit table may be larger
L_FALLBACK = 862            # stock's limit at speed, also the lowest value any ceiling takes (STK_FLOOR)
GINV_SHIFT = 24             # GINV = floor(2^24 / G), worked out by shifts and subtractions
SLOT_SHIFT = 14             # slot = output units x GINV >> 14
# 1/1024 output unit per tick: stock's own rate, rounded down. The rate limit of the output and the slew monitor
# (slew_ok) use it, the monitor with G read again from stock's RAM and with none of the law's own words.
RL_Q10_MAX = STOCK_SLEW_Q15 >> 5
assert RL_Q10_MAX == 5296
MON_LIM = RL_Q10_MAX
MON_G_MIN, MON_G_MAX = 64, 4096     # G outside this range: the monitor lets the slot only fall
# On the way to 0 after an end the output falls faster: stock itself drops to 0 in one tick on a hard fault. Whatever the
# ceiling was, 0 is reached within REL_TICKS_MAX ticks.
RL_RELEASE_D_MAX = 8        # output units per tick; also the only value rl_release_d may have
REL_STEP_D = 8
REL_T0 = 1728               # from an output above this,
REL_FAST_D = 9              # this many per tick until it is 0
REL_TICKS_MAX = 216
REL_SLOW_D = 6              # after an end by the FAR counter below: slower,
REL_X_SLOW = 4              # marked by this value in rel_x,
REL_S_MAX = 1296            # if the output is not above this (6 x 216)
RELEASE_BOUND_TICKS = 250   # what the calibration's own release may take
# The hand-over to the driver must be over before stock's own one comes at 375 ticks: law_stock_n + the release.
HAND_OVER_TICKS = 350
YLD_T_MAX = 768             # no threshold for the driver's torque may be higher: stock's own one

# ---- track_check: the wheel does not follow --------------------------------------------------------------------------
# A counter runs up on every tick with an error above the band that nothing explains, and down inside the band. At tc_n
# steering ends. Lists of six belong to the speeds of SPD_AXIS_CODE.
SPD_AXIS_CODE = (0, 40, 80, 120, 160, 240)
TC_BAND_A = (3200, 1600, 800, 480, 400, 240)        # 20, 10, 5, 3, 2.5, 1.5 deg
TC_STALL_A = (0, 6400, 960, 544, 544, 480)          # at the torque limit and this far from centre a stalled wheel is
                                                    # plausible: 1.5 times below every such stall logged on cars
CODE_TABLES = {"tc_band_a": TC_BAND_A, "tc_stall_a": TC_STALL_A}
TC_N_MAX = 250              # the largest tc_n: one second
TC_KW = 2                   # a tick counts double when the output pushes away from the reference
TC_CTR_BOUND = TC_N_MAX - 1 + TC_KW
TC_FRAC_Q8 = 179            # "at the limit" is 0.7 of it
TC_V0 = 12                  # up to 6 km/h any stall at the limit is plausible: the tyres scrub
TC_W = 16                   # the wheel is on its way with more than 2 deg/s
TC_HOLD_T = 384             # 1.5 Nm against the output: the driver holds the wheel, and the counter stands still
TC_TRIPS_MAX = 2            # after the second end by this check the controller stays off until power-off
AST_DB = 3 * A_PER_DEG      # stage_assist: within 3 deg of straight ahead there is no direction a hand could help in

# ---- the raised torque limit (region 3) ----------------------------------------------------------------------------
# On the assist sets named by raise_mask the torque limit is raised above stock's between 20 km/h and v_end. The image
# carries a raised copy of stock's own limit table for it, in the application and in its monitor. The controller takes
# the lowest of its own ceiling (ceil6), the word stock computed from that table, and d_max.
QUAL_SETS = 0x07FE          # assist sets the code accepts in raise_mask: 1 to 10
STK_FLOOR = 862             # stock's limit from 50 km/h up; no ceiling is ever taken lower
L_FALLBACK = STK_FLOOR
D_LIMIT_V6_MAX = STOCK_OUT_CLAMP    # 2208: no ceiling and no word of a limit table may be larger
# Tables over speed in this part have their own knots, fixed in code: 20, 40, 45, 60, 80, 120 km/h.
AXIS6 = (40, 80, 90, 120, 160, 240)
RECIP6 = (1638, 6552, 2184, 1638, 819)          # 65520 / width of each segment, exact
STK6 = (1724, 1379, 1120, 346, 345, 345)        # with STK_FLOOR: stock's limit, at most 1 unit under it
MON6 = (12818, 9031, 8157, 5535, 5296, 5296)    # upper bounds of the calibration words rl6
RL6_CAP = MON6[0]
# What MON6 itself must stay under: the slew that gives 5 m/s^3 of lateral jerk, by km/h, in counts of 0x241 per second.
JERK5_KMH = (20, 30, 40, 50, 60, 80, 100, 120)
JERK5_CNT = (3498, 2692, 2383, 1949, 1891, 1745, 1420, 1212)
STOCK_SLEW_CNT = 909        # RL_Q10_MAX in the same unit
# The switch: the raise and its monitors act from 40 km/h up and go off only under 38.5. At the top they go off 5 km/h
# past v_end and come back only 1.5 km/h under that.
FAR_V_RAW = 80
GAP_V_RAW = 77
SEAM_OFF, SEAM_ON = 10, 7
SEAM_LAG = 4                # speed counts by which the slew monitor may read its row below the law's speed
BACK_A = 220                # after an override the raised limit comes back only with the wheel within 1.4 deg
# state word v6f; also byte 6 of page LIMIT
V6F_RAISED, V6F_ZONE, V6F_TWIN, V6F_RATE, V6F_OUT, V6F_ON = 1, 2, 4, 8, 16, 32
RATE_K_Q16 = 4819           # page LIMIT reports a motor speed above 1.5 x the reference's own rate limit
RATE_OFF = 40               # + 5 deg/s

# The envelope: outward torque fades to 0 between the clamp row and a little past it, so a raised torque cannot carry
# the wheel far beyond the largest angle a target may have at that speed.
ENV_MIN_A = 240             # the fade is 1/16 of the clamp wide, at least 1.5 deg
ENV_K_240 = 273             # its slope at that width, Q16 per A
ENV_K_T = (512, 256, 128, 128) + (64,) * 4 + (32,) * 8 + (16,) * 4      # and by width >> 8 for a wider one
ENV_R2_MAX = 8192           # the room left, saturated to this before the multiplication
TWIN_MARGIN_A = 160         # the slew monitor refuses a growing outward output 1 deg beyond the end of the fade
CAP_A_MAX_V6 = 75200        # cap_a may not be larger: the width stays inside ENV_K_T
LEAD_X_MAX = 2560           # the fade starts earlier for a wheel moving outward: by the angle less its low-pass, up to
LEAD_NEW = 0x7FFFFFFF       # 16 deg. This value in ang_f: start the low-pass anew.

# The runaway counter (away): the wheel moves away from the reference and the torque goes with it.
AW_EV = 90000               # counts only with |error| x speed at this or more, A x speed counts
TC_HT = 250                 # with a hand moving the wheel the count starts this far below 0,
TC_HD = 4                   # reached in steps of this per tick
TC_WA_OFF = 0x7FFF          # tc_wa with this value: no counting
# The second counter (far): the wheel is far off and the output pushes it further.
FAR_LO, FAR_HI, FAR_HI_ALONG = 86400, 115200, 144000    # |error| x speed: count down under / count up from / the same
                                                        # with a hand that pushes the way the output does
FAR_HAND = 128              # that hand, 0.5 Nm
FAR_SLOT = 354728           # slot x G: an output of 346 units
FAR_N = 50                  # ticks
# The warning: at the torque limit and still past the reference, for long. It ends nothing; openpilot shows it.
WARN_N = 5000
WARN_HOLD = 640             # a hand of 2.5 Nm against the output is an explanation

# ---- the output check (write_permit_v6), region 4 ------------------------------------------------------------------
# After each tick: does the slot in RAM follow from the law's demand and the slot before it? Do the three RAM cells the
# output passes through still take a write? And in stock mode: is the camera's own request inside stock's limit?
WRONG_WIN = 25              # one wrong tick is noted; a second one within 25 ticks (0.1 s) ends steering
RQ_ARM = 125                # after this long in angle mode stock's own request must have faded out ...
RQ_LIM = 90                 # ... to this (healthy: 18 or less)
# The raised table would also raise the limit of stock's own LKAS. In stock mode the request is therefore held to
# stock's table: 862, below 110 km/h 1379 - ((v - 80) x 1654 >> 6), below 40 km/h 1379 + ((80 - v) x 552 >> 6).
FAC_V0, FAC_V1, FAC_T0, FAC_K = 80, 220, 1379, 1654
FAC_VL, FAC_KL = 40, 552
FAC_G_MIN = 64
# The second computation (sec_check): the demand, the feed-forward and the integrator are worked out again, by separate
# code, in turn on every other tick.
SEC_TURN16 = 6400           # up to 400 deg of the wheel; the end-stop taper starts at 430

# ---- the engage-seed routine (engage_seed.py) ----------------------------------------------------------------------
SEED_BASE = 0xFFF85F00      # its own RAM block, so that a restart of the controller's block leaves it alone
SEED_SIZE = 0x40
SEED_USED = 0x1C
SEED_MAGIC = 0x53454431     # "SED1"
SEED_PERMIT_YES = 0x5AA5    # the controller's permit: sound calibration, no fault, reference latched
SEED_K_FRAMES = 5           # good angle frames in a row it needs (50 ms),
SEED_FRESH_TICKS = 8        # the last one no older than this (32 ms)
SEED_N_MIN = 25             # range of the calibration word seed_n
SEED_N_OFF = 750            # with this one it does nothing
SEED_CNT_MAX = 255
# name -> (offset, type). A pair is a value and its complement; a broken pair restarts the block.
SEED_FIELDS = {
  "magic": (0x00, "u32"),
  "stop": (0x04, "pair"),       # 1: LKAS dropped out because the car stopped
  "good": (0x08, "pair"),       # good angle frames in a row
  "age": (0x0C, "pair"),        # ticks since the last one
  "last_ctr": (0x10, "pair"),
  "c50": (0x14, "pair"),        # TICK_C50 on the previous call, 0xFFFF = none
  "count": (0x18, "pair"),      # how often it has acted; the low bits go out on page LAW
}
assert SEED_USED <= SEED_SIZE and STATE_BASE + STATE_SIZE <= SEED_BASE and SEED_BASE + SEED_SIZE <= 0xFFF86000
ALLOWED_SEED_STOCK_WRITES = {DEB_CTR: 2}        # the one stock cell it writes

# ---- the calibration's speed rows ----------------------------------------------------------------------------------
# One word per speed count, made from the limits panda applies, so that a target panda lets through is never refused.
ROW_LEN = SPEED_MAX_RAW + 1
# Panda uses the lowest of its last six speed samples, up to 60 ms old. In that time the EPS's speed can rise by 2.1
# counts (its slew is 17.5 km/h per second): 3 counts, and one more because stock can also bypass the slew.
CLAMP_SPEED_MARGIN_RAW = 4
CLAMP_QUANT_MARGIN = 2      # 0.2 deg on top of panda's limit
JT_MARGIN_A = 16            # 0.1 deg on top of panda's step


def eps_speed_to_panda_floor_ms(v_raw):
  """The lowest speed panda can be using, m/s, while the EPS reads v_raw."""
  return max(0, v_raw - CLAMP_SPEED_MARGIN_RAW) * 0.5 / 3.6


def gen_clamp_and_jump(n=ROW_LEN):
  """clamp_row, the largest target in 0.1 deg, and jump_row, how far the target may move per tick in A."""
  clamp, jump = [], []
  for v in range(n):
    angle, step = panda_angle_limits(eps_speed_to_panda_floor_ms(v))
    clamp.append(min(CAP_DEG * 10, angle + CLAMP_QUANT_MARGIN))
    jump.append(min(0xFFFF, step * A_PER_TGT + JT_MARGIN_A))
  return clamp, jump


def rate_q8_of_delta(step):
  """The angle rate, Q8 A per tick, of panda's largest step on every frame it can pass, at most 250 deg/s."""
  return min(RATE_CAP_Q8, -(-step * A_PER_TGT * PANDA_RT_FRAMES_PER_S * 4 * Q8 // 1000))


def gen_rate_row(n=ROW_LEN):
  """rate_row, how fast the reference may move: never slower than panda lets a target move for long."""
  return [rate_q8_of_delta(panda_angle_limits(eps_speed_to_panda_floor_ms(v))[1]) for v in range(n)]


# ---- the main calibration block ------------------------------------------------------------------------------------
# calibration.py holds the values and says what each word does. Here: where they sit in flash, their ranges, and the
# rules between them. All big-endian. sum_fix makes the sum of all halfwords 0.
CAL_MAGIC = 0x4D5A4131      # "MZA1"
CAL_VERSION = 12
CAL_LENGTH = 4084
CAL_LAYOUT = [              # (name, type, count, offset)
  ("magic", "s32", 1, 0), ("version", "s32", 1, 4), ("length", "s32", 1, 8), ("cal_id", "s32", 1, 12),
  ("g_min", "s32", 1, 16), ("g_max", "s32", 1, 20), ("d_max", "s32", 1, 24), ("shaper_k1", "s32", 1, 28),
  ("shaper_k2", "s32", 1, 32), ("shaper_rate_max_q8", "s32", 1, 36), ("shaper_acc_max_q8", "s32", 1, 40),
  ("rl_q10", "s32", 1, 44), ("rl_release_d", "s32", 1, 48), ("stale_ticks", "s32", 1, 52), ("rej_max", "s32", 1, 56),
  ("auth_step_q16", "s32", 1, 60), ("law_up_q16", "s32", 1, 64), ("law_toff", "s32", 1, 68),
  ("law_release_n", "s32", 1, 72), ("cap_a", "s32", 1, 76), ("taper_zero_a", "s32", 1, 80),
  ("taper_slope_q16", "s32", 1, 84), ("i_step_max_q16", "s32", 1, 88), ("t_freeze", "s32", 1, 92),
  ("v_freeze_q8", "s32", 1, 96), ("rate_a2w_q8", "s32", 1, 100), ("w_ref_max", "s32", 1, 104),
  ("ew_sat", "s32", 1, 108), ("e_sat_a", "s32", 1, 112), ("latch_tol16", "s32", 1, 116),
  ("latch_ticks", "s32", 1, 120), ("mm_tol16", "s32", 1, 124), ("mm_ticks", "s32", 1, 128),
  ("mm_kw_q16", "s32", 1, 132), ("latch_w_max", "s32", 1, 136), ("ff_knee_q8", "s32", 1, 140),
  ("spd_axis", "s32", 6, 144), ("spd_recip_q16", "s32", 5, 168), ("ff_knee_recip_q24", "s32", 1, 188),
  ("kpo_q16", "s32", 6, 192), ("kpi_q16", "s32", 6, 216), ("ki_q16", "s32", 6, 240), ("ks_q16", "s32", 6, 264),
  ("kf_d", "s32", 6, 288), ("i_max_q16", "s32", 6, 312), ("auth_d", "s32", 6, 336), ("ffcap_d", "s32", 6, 360),
  ("kv_q16", "s32", 6, 384), ("ast_a", "s32", 6, 408), ("kv_sat", "s32", 1, 432), ("hands_t_on", "s32", 1, 436),
  ("h_lo", "s32", 1, 440), ("h_k_q16", "s32", 1, 444), ("h_up_q16", "s32", 1, 448), ("h_dmin", "s32", 1, 452),
  ("h_n", "s32", 1, 456), ("law_stock_n", "s32", 1, 460), ("tc_n", "s32", 1, 464), ("ast_t", "s32", 1, 468),
  ("clamp_row", "u16", 601, 472), ("jump_row", "u16", 601, 1674), ("rate_row", "u16", 601, 2876),
  ("seed_n", "u16", 1, 4078), ("seed_n_cmp", "u16", 1, 4080), ("sum_fix", "u16", 1, 4082),
]
CAL_OFFSETS = {name: (off, kind, n) for name, kind, n, off in CAL_LAYOUT}
assert CAL_ADDR + CAL_LENGTH == CAVE_END + 1

# The ranges. The firmware checks them itself (fw_range_table), so they also hold for a damaged block: inside them no
# monitor can be switched off and no product leaves its width (width_proof.py). (lo, hi, why); lo and hi may depend on
# the block's own d_max.
CAL_BOUNDS = {
  "g_min": (64, 1024, "with g_pair below: the slot value of d_max fits s16"),
  "g_max": (64, 4096, "G is 344 in the emulator; this only keeps nonsense out"),
  "d_max": (1, STOCK_OUT_CLAMP, "stock's last clamp"),
  "shaper_k1": (1, 2048, "5 times the value in use"),
  "shaper_k2": (0, Q16 // 2, "3 times the value in use"),
  "shaper_rate_max_q8": (1, RATE_CAP_Q8, "250 deg/s"),
  "shaper_acc_max_q8": (1, ACC_CAP_Q8, "1250 deg/s^2"),
  "rl_release_d": (0, RL_RELEASE_D_MAX, "0 would be an instant drop"),
  "stale_ticks": (2, 25, "at most 100 ms"),
  "rej_max": (1, 10, "never off"),
  "auth_step_q16": (1, Q16 // 25, "an engage ramp of at least 0.1 s"),
  "law_up_q16": (1, Q16, ""),
  "law_toff": (0, STOCK_OVR_THRESH, ""),
  "law_release_n": (1, 255, "its counter stops at 255"),
  "cap_a": (1, 480 * A_PER_DEG, "inside the mechanical stop, measured at 484 to 491 deg"),
  "taper_zero_a": (0, 480 * A_PER_DEG, "the same"),
  "taper_slope_q16": (1, Q16 // A_PER_DEG, "a taper at least 1 deg wide"),
  "i_step_max_q16": (1, 32 * Q16, ""),
  "t_freeze": (0, 32767, ""),
  "v_freeze_q8": (0, RATE_CAP_Q8, ""),
  "rate_a2w_q8": (RATE_A2W_Q8 // 2, RATE_A2W_Q8 * 2, "a conversion of units, within a factor of 2"),
  "w_ref_max": (1, 16384, "2.5 times the value in use"),
  "ew_sat": (1, 32768, "2 times the value in use"),
  "e_sat_a": (1, (1 << 17) - 1, "819 deg"),
  "latch_tol16": (8, 32, "0.5 to 2 deg"),
  "latch_ticks": (1, 255, "its counter stops at 255"),
  "mm_tol16": (16, 160, "1 to 10 deg: the angle check is never off"),
  "mm_ticks": (1, 25, "at most 100 ms"),
  "mm_kw_q16": (0, 3917, "30 ms of the wheel's travel"),
  "latch_w_max": (0, 32767, ""),
  "ff_knee_q8": (1, Q16, ""),
  "kpo_q16": (1, 16 * Q16, "not 0: without angle feedback there is no loop"),
  "kpi_q16": (1, 4 * Q16, "not 0, the same"),
  "ki_q16": (0, 4096, ""),
  "ks_q16": (0, 2 * Q16, ""),
  "kf_d": (0, lambda c: c["d_max"], ""),
  "i_max_q16": (0, lambda c: c["d_max"] << 16, ""),
  "auth_d": (1, lambda c: c["d_max"], ""),
  "ffcap_d": (0, lambda c: c["d_max"], ""),
  "seed_n": (SEED_N_MIN, SEED_N_OFF, "0.1 to 3 s"),
  "v53_en": (0, EN_ALL, "known bits only"),
  "set_mask": (0, SET_MASK_ALL, "sets 1 to 10 only"),
  "kv_q16": (0, 8000, "times the largest |v_q8| it stays below 2^31"),
  "kv_sat": (0, 600, "a third of stock's limit at low speed"),
  "rl_q10": (1024, RL_Q10_MAX, "1 unit per tick up to stock's own rate"),
  "hands_t_on": (128, YLD_T_MAX, ""),
  "h_lo": (128, YLD_T_MAX, "0.5 Nm or more"),
  "h_k_q16": (0, Q16, "times 1024 it stays below 2^31"),
  "h_up_q16": (1, Q16, ""),
  "h_dmin": (0, 64, "small, so that it can't switch the fade off"),
  "h_n": (0, 25, "the fade starts no later than 0.1 s"),
  "law_stock_n": (1, 350, "the rule hand_over bounds it further"),
  "tc_n": (1, TC_N_MAX, "the self-check is never off"),
  "ast_t": (0, YLD_T_MAX, ""),
  "ast_a": (0, 90 * A_PER_DEG, ""),
}
# the words the builder works out from others
DERIVED_BOUNDS = {
  "spd_axis": (0, SPEED_MAX_RAW, ""),
  "spd_recip_q16": (1, Q16, "floor(2^16 / width)"),
  "ff_knee_recip_q24": (1 << 8, 1 << 24, "floor(2^24 / ff_knee_q8)"),
}

# Words checked right before use: IO_WORDS on every call, STEER_WORDS and KNOT_TABLES on a call that may steer.
IO_WORDS = ("d_max", "stale_ticks", "rej_max", "latch_w_max", "latch_tol16", "latch_ticks", "mm_tol16", "mm_kw_q16",
            "mm_ticks", "g_min", "g_max", "rl_q10", "rl_release_d")
STEER_WORDS = ("shaper_k1", "shaper_k2", "shaper_rate_max_q8", "shaper_acc_max_q8", "auth_step_q16", "law_up_q16",
               "law_toff", "law_release_n", "cap_a", "taper_zero_a", "taper_slope_q16", "i_step_max_q16", "t_freeze",
               "v_freeze_q8", "rate_a2w_q8", "w_ref_max", "ew_sat", "e_sat_a", "ff_knee_recip_q24", "spd_axis",
               "i_max_q16", "kv_sat", "hands_t_on", "h_lo", "h_k_q16", "h_up_q16", "h_dmin", "h_n", "law_stock_n",
               "tc_n", "ast_t")
KNOT_TABLES = ("kpo_q16", "kpi_q16", "ki_q16", "ks_q16", "kf_d", "auth_d", "ffcap_d", "kv_q16", "ast_a")

# A calibration in Python is a dict: these words, the three speed rows, and "_cal6" with the words of the raised limit.
# The default is the calibration for cars with every item of stage_v53 off. It is for tests; calibration.py has what
# goes into an image.
CAL_DEFAULT = dict(calibration.MAIN, v53_en=0)


def cal_values(overrides=None):
  """A calibration: the default, some words replaced, and the generated speed rows."""
  cal = {k: (list(v) if isinstance(v, list) else v) for k, v in CAL_DEFAULT.items()}
  cal["clamp_row"], cal["jump_row"] = gen_clamp_and_jump()
  cal["rate_row"] = gen_rate_row()
  for k, v in (overrides or {}).items():
    if k not in cal:
      raise KeyError(k)
    cal[k] = v
  return cal


def fw_range_table():
  """The ranges as the firmware checks them: (name, count, lo, hi), None for a bound that depends on d_max."""
  return [(name, CAL_OFFSETS[name][2], None if callable(lo) else lo, None if callable(hi) else hi)
          for name, (lo, hi, _) in list(CAL_BOUNDS.items()) + list(DERIVED_BOUNDS.items()) if name in CAL_OFFSETS]


def release_ticks_max(cal):
  """Ticks from the largest possible output to 0 at rl_release_d, for the worst G the calibration accepts."""
  rel = cal["rl_release_d"]
  if rel == 0:
    return 0
  worst = 0
  for g in range(max(1, cal["g_min"]), cal["g_max"] + 1):
    ginv = (1 << GINV_SHIFT) // g
    slot = min((min(cal["d_max"], STOCK_TABLE_MAX) * ginv) >> SLOT_SHIFT, S16_SYM)
    step = (rel * ginv + (1 << SLOT_SHIFT) - 1) >> SLOT_SHIFT       # rounded up, as in the firmware
    worst = max(worst, -(-slot // step))
  return worst


def hand_over_ticks(get):
  """Ticks of a hand against the output until it is 0: stock's count at the hand-over, then the release."""
  out, rel = min(get("d_max"), STOCK_TABLE_MAX), get("rl_release_d")
  return get("law_stock_n") + ((out + rel - 1) // rel if rel > 0 else 0)


# Rules between words. The firmware checks them once, when its state block starts: a block that breaks one never steers.
CROSS_RULES = ("spd_axis_order", "spd_recip", "ff_knee_recip", "g_pair", "release_bound", "hand_over", "ffcap_le_auth",
               "taper_le_cap", "clamp_le_cap", "cap_slope", "auth_at_limit", "spd_axis_fixed")


def cross_field_fail(get, rules=None):
  """The first rule a block breaks, or None. get(name, i=0) returns a word; rules: only these (for tests)."""
  ax = [get("spd_axis", i) for i in range(N_SPD)]
  segments = range(N_SPD - 1)

  def broken(rule):
    if rule == "spd_axis_order":
      return ax[0] != 0 or any(b <= a for a, b in zip(ax, ax[1:]))
    if rule == "spd_recip":         # the reciprocals belong to the axis
      return any(not (ax[i + 1] > ax[i] and get("spd_recip_q16", i) * (ax[i + 1] - ax[i]) <= Q16
                      < (get("spd_recip_q16", i) + 1) * (ax[i + 1] - ax[i])) for i in segments)
    if rule == "ff_knee_recip":
      k, q = get("ff_knee_q8"), get("ff_knee_recip_q24")
      return not (1 <= k <= Q16 and q * k <= 1 << 24 < (q + 1) * k)
    if rule == "g_pair":
      return not (get("g_min") <= get("g_max") and get("g_min") * 32 >= get("d_max"))
    if rule == "release_bound":
      rel = get("rl_release_d")
      return rel > 0 and (min(get("d_max"), STOCK_TABLE_MAX) + rel - 1) // rel > RELEASE_BOUND_TICKS
    if rule == "hand_over":         # ours is over before stock's own
      return hand_over_ticks(get) > HAND_OVER_TICKS
    if rule == "ffcap_le_auth":     # the whole feed-forward stays inside the torque limit at every knot
      return any(get("ffcap_d", i) + (get("kv_sat") if get("kv_q16", i) > 0 else 0) > get("auth_d", i)
                 for i in range(N_SPD))
    if rule == "taper_le_cap":
      return get("taper_zero_a") > get("cap_a")
    if rule == "clamp_le_cap":
      return max(get("clamp_row", i) for i in range(ROW_LEN)) * A_PER_TGT > get("cap_a")
    if rule == "cap_slope":         # a limit that falls with speed falls no faster than the output can follow
      for i in segments:
        dy, dx = get("auth_d", i + 1) - get("auth_d", i), ax[i + 1] - ax[i]
        slew = SPEED_SLEW_DN_Q15 if dy > 0 else SPEED_SLEW_UP_Q15
        if abs(dy) * slew * 1024 > get("rl_q10") * dx * 32768:
          return True
      return False
    if rule == "auth_at_limit":     # auth_d is not a limit of its own: the code does not apply it to the demand
      return any(get("auth_d", i) < min(get("d_max"), STOCK_TABLE_MAX) for i in range(N_SPD))
    if rule == "spd_axis_fixed":    # the tables in code are read on the same knots
      return tuple(ax) != SPD_AXIS_CODE
    raise KeyError(rule)

  return next((rule for rule in (CROSS_RULES if rules is None else rules) if broken(rule)), None)


def cal_getter(cal):
  """get(name, i) for cross_field_fail over a calibration dict, with the derived words."""
  ax, knee = cal["spd_axis"], cal["ff_knee_q8"]
  vals = dict(cal, spd_recip_q16=[Q16 // (b - a) if b > a else 0 for a, b in zip(ax, ax[1:])],
              ff_knee_recip_q24=(1 << 24) // knee if knee > 0 else 0)

  def get(name, i=0):
    v = vals[name]
    return v[i] if isinstance(v, list) else v
  return get


def clamp_edge(cal, v):
  """The angle at which the envelope has taken all outward torque away at speed v, A."""
  lim = min(cal["clamp_row"][v] * A_PER_TGT, cal["cap_a"])
  return lim + max(lim >> 4, ENV_MIN_A)


ROW_RISE_MAX = 4            # past the end of the raise the clamp may rise again, by at most 0.4 deg per speed count


def clamp_step_fail(cal):
  """The first speeds (v, w) at which the envelope's edge is wider at v than at the lower speed w the slew monitor may
  read, or None. A rise is allowed only from the end of the raise to where its monitors go off."""
  edge = [clamp_edge(cal, v) for v in range(ROW_LEN)]
  end = cal["_cal6"]["v_end"] if "_cal6" in cal else None
  for v in range(1, ROW_LEN):
    if edge[v] > edge[v - 1] and not (end is not None and end < v <= end + SEAM_OFF):
      return v, v - 1
    if end is not None and v > end and cal["clamp_row"][v] > cal["clamp_row"][v - 1] + ROW_RISE_MAX:
      return v, v - 1
    if end is None or v < end + SEAM_OFF:
      for w in range(max(0, v - SEAM_LAG), v + 1):
        if max(edge[w], edge[min(w + SEAM_LAG, SPEED_MAX_RAW)]) < edge[v]:
          return v, w
  return None


def clamp_floor_ok(cal):
  """The clamp is never 0. So straight ahead is never inside the envelope's fade, and the sign of an angle is enough to
  tell which way is outward."""
  return all(min(cal["clamp_row"][v] * A_PER_TGT, cal["cap_a"]) >= 1 for v in range(ROW_LEN))


def _is_int(x):
  return isinstance(x, int) and not isinstance(x, bool)


def validate_cal(cal):
  """Raise ValueError unless the calibration is inside every range and rule: the firmware's own and some it can't
  check. serialise_cal calls it, so no block leaves this file without it."""
  for name, default in CAL_DEFAULT.items():
    v = cal[name]
    if isinstance(default, list):
      if not isinstance(v, list) or len(v) != N_SPD or not all(_is_int(x) for x in v):
        raise ValueError(f"{name} must be a list of {N_SPD} integers")
    elif not _is_int(v):
      raise ValueError(f"{name} must be an integer")
  for row in ("clamp_row", "jump_row", "rate_row"):
    if len(cal[row]) != ROW_LEN:
      raise ValueError(f"{row} must have {ROW_LEN} words")
  for name in CAL_DEFAULT:
    if name not in CAL_BOUNDS:      # spd_axis: checked by the rules below
      continue
    lo, hi, _ = CAL_BOUNDS[name]
    lo, hi = lo(cal) if callable(lo) else lo, hi(cal) if callable(hi) else hi
    vals = cal[name] if isinstance(cal[name], list) else [cal[name]]
    if min(vals) < lo or max(vals) > hi:
      raise ValueError(f"{name} outside {lo}..{hi} (CAL_BOUNDS)")
  if min(cal["rate_row"]) <= 0 or max(cal["rate_row"]) > RATE_CAP_Q8:
    raise ValueError(f"rate_row must be in 1..{RATE_CAP_Q8} (250 deg/s)")
  if cal["spd_axis"][-1] > SPEED_MAX_RAW:
    raise ValueError("spd_axis ends above the largest speed")
  bad = cross_field_fail(cal_getter(cal))
  if bad:
    raise ValueError(f"the rule {bad} is broken")
  if release_ticks_max(cal) > RELEASE_BOUND_TICKS:
    raise ValueError(f"the release takes {release_ticks_max(cal)} ticks, more than {RELEASE_BOUND_TICKS}")
  # what the raised torque limit needs
  if cal["rl_release_d"] != REL_STEP_D:     # 0 would turn the fast and the slow step of g_ok_v6 into ramps after a drop
    raise ValueError(f"rl_release_d must be {REL_STEP_D}")
  if cal["law_stock_n"] + REL_TICKS_MAX > HAND_OVER_TICKS:
    raise ValueError(f"law_stock_n + {REL_TICKS_MAX} is above {HAND_OVER_TICKS} ticks")
  if cal["cap_a"] > CAP_A_MAX_V6:
    raise ValueError(f"cap_a above {CAP_A_MAX_V6}")
  bad = clamp_step_fail(cal)
  if bad:
    raise ValueError(f"clamp_row: the envelope is wider at speed {bad[0]} than at {bad[1]}")
  serialise_cal53(cal)      # the calibration's ID covers this block too


# udiv24_v6 divides by multiplying with 2^32 / 358. That is right only for this divisor, which is what the calibration
# must give it: h_lo - hands_t_on.
UDIV_D = 358
UDIV_M = 11997116


def udiv_rule(cal):
  """Raise ValueError unless the self-check's division stays inside what udiv24_v6 can do."""
  if max(TC_BAND_A) * UDIV_D >= 1 << 24:
    raise ValueError("the largest dividend of track_check is outside udiv24_v6's range")
  if cal["h_lo"] - cal["hands_t_on"] != UDIV_D:
    raise ValueError(f"h_lo - hands_t_on is {cal['h_lo'] - cal['hands_t_on']}, udiv24_v6 needs {UDIV_D}")


def crc16(data):
  """CRC-16/CCITT-FALSE."""
  c = 0xFFFF
  for b in data:
    c ^= b << 8
    for _ in range(8):
      c = ((c << 1) ^ 0x1021) & 0xFFFF if c & 0x8000 else (c << 1) & 0xFFFF
  return c


def serialise_cal(cal=None, for_car=False):
  """The main calibration block as bytes. Its cal_id is a CRC over all three blocks. for_car=True refuses a calibration
  that is not the confirmed one (car_refusals)."""
  cal = cal or cal_values()
  validate_cal(cal)
  if for_car:
    udiv_rule(cal)
    bad = car_refusals(cal)
    if bad:
      raise ValueError("; ".join(f"{rule}: {', '.join(names)}" for rule, names in bad))
  ax = cal["spd_axis"]
  vals = dict(cal, magic=CAL_MAGIC, version=CAL_VERSION, length=CAL_LENGTH, cal_id=0, sum_fix=0,
              seed_n_cmp=~cal["seed_n"] & 0xFFFF, spd_recip_q16=[Q16 // (b - a) for a, b in zip(ax, ax[1:])],
              ff_knee_recip_q24=(1 << 24) // cal["ff_knee_q8"])
  buf = bytearray()
  for name, kind, n, off in CAL_LAYOUT:
    v = vals[name]
    v = v if isinstance(v, list) else [v]
    assert len(buf) == off and len(v) == n, name
    try:
      buf += struct.pack(f">{n}{'i' if kind == 's32' else 'H'}", *v)
    except struct.error as e:
      raise ValueError(f"{name} does not fit {kind}") from e
  assert len(buf) == CAL_LENGTH
  cid = crc16(bytes(buf) + serialise_cal53(cal) + serialise_cal6(cal.get("_cal6")))
  struct.pack_into(">i", buf, CAL_OFFSETS["cal_id"][0], cid)
  struct.pack_into(">H", buf, CAL_LENGTH - 2, -sum(struct.unpack(f">{CAL_LENGTH // 2}H", buf)) & 0xFFFF)
  return bytes(buf)


def cal_id_of(blob, cal53=None, cal6=None):
  """The calibration ID of a main block together with the other two blocks (12 and 72 bytes), as the receiver sees it."""
  b = bytearray(blob[:CAL_LENGTH])
  struct.pack_into(">i", b, CAL_OFFSETS["cal_id"][0], 0)
  struct.pack_into(">H", b, CAL_LENGTH - 2, 0)
  return crc16(bytes(b) + bytes(cal53 or b"") + bytes(cal6 or b""))


# ---- the monitors' calibration block (cal53) -----------------------------------------------------------------------
CAL53_MAGIC = 0x43353343    # "C53C"


def serialise_cal53(cal=None):
  """The 12 bytes at CAL53_ADDR: magic, v53_en, set_mask and the complements of the two. A damaged block turns every item
  off, and the set counts as unknown, so nothing is raised."""
  cal = cal or cal_values()
  en, mask = cal["v53_en"], cal["set_mask"]
  for name, v, hi in (("v53_en", en, EN_ALL), ("set_mask", mask, SET_MASK_ALL)):
    if not _is_int(v) or not 0 <= v <= hi or v & ~hi:
      raise ValueError(f"{name} {v!r} outside 0..{hi:#x}")
  if en & EN_M and not en & EN_T:
    raise ValueError("EN_M needs EN_T: the sub-pages travel on page TRIM")
  return struct.pack(">IHHHH", CAL53_MAGIC, en, mask, en ^ 0xFFFF, mask ^ 0xFFFF)


# ---- the calibration block of the raised limit (cal6) --------------------------------------------------------------
# 18 words. scrub6 checks one per tick; until a whole pass is clean, or after a bad word, nothing is raised.
CAL6_MAGIC = 0x43363043     # "C60C"
CAL6_WORDS = CAL6_LENGTH // 4
CAL6_W_MAGIC = 0
CAL6_W_MASK = 1             # raise_mask << 16 | ~raise_mask
CAL6_W_SUM = 2              # stage << 24 | rom_variant << 16 | the halfword that makes the sum 0
CAL6_W_FLOOR = 3            # ceil_floor
CAL6_W_CEIL = 4             # ceil6, six words
CAL6_W_RL = 10              # rl6, six words
CAL6_W_LIM = 16             # v_end << 16 | lim_max
CAL6_W_TCWA = 17            # tc_wa << 16 | tc_wv
V_END_RANGE = (120, 590)    # 60 km/h or more, with room for the switch above it
LIM_MAX_RANGE = (STOCK_TABLE_MAX, D_LIMIT_V6_MAX)
TC_WA_RANGE, TC_WV_RANGE = (32, 0x7FFF), (70, 600)
# (lo, span) per word: valid if (u32)(word - lo) <= span. The mask pair, the order of rl6 and the two halves of words 16
# and 17 have their own checks.
CAL6_RULES = ([(CAL6_MAGIC, 0), (0, 0xFFFFFFFF), (0, 0xFFFFFFFF)] + [(1, D_LIMIT_V6_MAX - 1)] * 7
              + [(RL_Q10_MAX, m - RL_Q10_MAX) for m in MON6] + [(0, 0xFFFFFFFF)] * 2)
# The default is for tests: stock's torque limit, with the end of the raise at 110 km/h as in the recorded drives.
CAL6_DEFAULT = dict(calibration.CALIBRATIONS["K-S0"]["cal6"], v_end=220)
V6_IMAGE_NO = calibration.IMAGE_NO      # part of rl6[0], so that two images never share a calibration ID


def wrap32(x):
  """What a 32-bit signed operation leaves (the code is compiled with -fwrapv)."""
  return ((x + (1 << 31)) & 0xFFFFFFFF) - (1 << 31)


def interp6(tab, v):
  """A table on AXIS6 at speed v, rounded towards the lower of the two knots. Flat below the first and from the last knot
  on. The wrap32 matter only for a damaged block, where the model must still give what the C code gives."""
  if v < AXIS6[0]:
    return tab[0]
  if v >= AXIS6[5]:
    return tab[5]
  i = next(k for k in range(5) if v < AXIS6[k + 1])
  y0, y1 = tab[i], tab[i + 1]
  if v == AXIS6[i]:
    return y0
  if y1 >= y0:
    return wrap32(y0 + (wrap32(wrap32(y1 - y0) * ((v - AXIS6[i]) * RECIP6[i])) >> 16))
  return wrap32(y1 + (wrap32(wrap32(y0 - y1) * ((AXIS6[i + 1] - v) * RECIP6[i])) >> 16))


def env_k_of(w):
  """The envelope's slope, Q16 per A, for a fade of w A."""
  return ENV_K_240 if w == ENV_MIN_A else ENV_K_T[min(w >> 8, 19)]


def cal6_values(over=None):
  """The words of a cal6 block: CAL6_DEFAULT with some of them replaced."""
  c = {k: (list(v) if isinstance(v, list) else v) for k, v in CAL6_DEFAULT.items()}
  for k, v in (over or {}).items():
    if k not in c:
      raise KeyError(k)
    c[k] = list(v) if isinstance(v, (list, tuple)) else v
  return c


def cal6_words(c6, fix_sum=True):
  """The 18 words of a cal6 dict."""
  m = c6["raise_mask"]
  w = [CAL6_MAGIC, (m << 16) | (m ^ 0xFFFF), (c6["stage"] << 24) | (c6["rom_variant"] << 16)]
  w += [x & 0xFFFFFFFF for x in [c6["ceil_floor"]] + list(c6["ceil6"]) + list(c6["rl6"])]
  w += [(c6["v_end"] & 0xFFFF) << 16 | c6["lim_max"] & 0xFFFF, (c6["tc_wa"] & 0xFFFF) << 16 | c6["tc_wv"] & 0xFFFF]
  assert len(w) == CAL6_WORDS
  if fix_sum:
    w[CAL6_W_SUM] |= -sum((x >> 16) + (x & 0xFFFF) for x in w) & 0xFFFF
  return w


def cal6_bytes(words):
  return struct.pack(f">{CAL6_WORDS}I", *words)


def _s32(x):
  return x - (1 << 32) if x & 0x80000000 else x


def cal6_check(blob):
  """The first word of a cal6 block that breaks a rule, CAL6_WORDS if only the sum is wrong, None if it is sound. Stricter
  than the firmware's scrub6, which leaves ceil_floor, rl6 and word 16 to the sum."""
  b = bytes(blob)
  if len(b) < CAL6_LENGTH:
    return 0
  w = struct.unpack(f">{CAL6_WORDS}I", b[:CAL6_LENGTH])
  for k, x in enumerate(w):
    lo, span = CAL6_RULES[k]
    hi_half, lo_half = x >> 16, x & 0xFFFF
    ok = (x - lo) & 0xFFFFFFFF <= span
    if k == CAL6_W_MASK:
      ok = lo_half == hi_half ^ 0xFFFF and hi_half & ~QUAL_SETS == 0
    elif CAL6_W_RL < k < CAL6_W_LIM:
      ok = ok and x <= w[k - 1]
    elif k == CAL6_W_LIM:
      ok = V_END_RANGE[0] <= hi_half <= V_END_RANGE[1] and LIM_MAX_RANGE[0] <= lo_half <= LIM_MAX_RANGE[1]
    elif k == CAL6_W_TCWA:
      ok = TC_WA_RANGE[0] <= hi_half <= TC_WA_RANGE[1] and TC_WV_RANGE[0] <= lo_half <= TC_WV_RANGE[1]
    if not ok:
      return k
  return None if sum((x >> 16) + (x & 0xFFFF) for x in w) & 0xFFFF == 0 else CAL6_WORDS


def cal6_fields(blob):
  """The cal6 dict of a block's bytes, unchecked."""
  w = struct.unpack(f">{CAL6_WORDS}I", bytes(blob[:CAL6_LENGTH]))
  return {"raise_mask": w[1] >> 16, "stage": w[2] >> 24, "rom_variant": (w[2] >> 16) & 0xFF, "ceil_floor": _s32(w[3]),
          "ceil6": [_s32(x) for x in w[4:10]], "rl6": [_s32(x) for x in w[10:16]],
          "v_end": w[CAL6_W_LIM] >> 16, "lim_max": w[CAL6_W_LIM] & 0xFFFF,
          "tc_wa": w[CAL6_W_TCWA] >> 16, "tc_wv": w[CAL6_W_TCWA] & 0xFFFF}


def validate_cal6(c6):
  """Raise ValueError unless the words of the raised limit are inside every range and rule."""
  for k, default in CAL6_DEFAULT.items():
    if isinstance(default, list):
      if len(c6[k]) != N_SPD or not all(_is_int(x) for x in c6[k]):
        raise ValueError(f"cal6 {k} must be {N_SPD} integers")
    elif not _is_int(c6[k]):
      raise ValueError(f"cal6 {k} must be an integer")
  if not 0 <= c6["raise_mask"] <= 0xFFFF or c6["raise_mask"] & ~QUAL_SETS:
    raise ValueError(f"cal6 raise_mask {c6['raise_mask']:#x} has sets outside {QUAL_SETS:#x}")
  if not 0 <= c6["stage"] <= 2 or not 0 <= c6["rom_variant"] <= 1:
    raise ValueError("cal6 stage must be 0..2, rom_variant 0..1")
  if min(c6["ceil6"]) < 1 or max(c6["ceil6"]) > D_LIMIT_V6_MAX:
    raise ValueError(f"cal6 ceil6 outside 1..{D_LIMIT_V6_MAX}")
  if c6["ceil6"][5] > c6["ceil6"][4]:       # the C code reads the last knot exactly only on a segment that does not rise
    raise ValueError("cal6 ceil6 must not rise from 80 to 120 km/h")
  if c6["ceil_floor"] != STK_FLOOR:         # the firmware accepts any value here, but nothing reads it
    raise ValueError(f"cal6 ceil_floor must be {STK_FLOOR}")
  rl = c6["rl6"]
  if any(not RL_Q10_MAX <= x <= m for x, m in zip(rl, MON6)) or any(b > a for a, b in zip(rl, rl[1:])):
    raise ValueError(f"cal6 rl6 must fall, from {RL_Q10_MAX} up to MON6")
  for k, (lo, hi) in (("v_end", V_END_RANGE), ("lim_max", LIM_MAX_RANGE), ("tc_wa", TC_WA_RANGE),
                      ("tc_wv", TC_WV_RANGE)):
    if not lo <= c6[k] <= hi:
      raise ValueError(f"cal6 {k} {c6[k]} outside {lo}..{hi}")
  if c6["tc_wa"] > 127 and c6["tc_wa"] != TC_WA_OFF:        # bit 7 switches the hand rule of away_v6 off
    raise ValueError(f"cal6 tc_wa {c6['tc_wa']} must be 32..127, or 0x7FFF for off")
  if c6["raise_mask"] == 0 and c6["tc_wa"] != TC_WA_OFF:
    raise ValueError("cal6: without a raise tc_wa must be 0x7FFF")
  if c6["stage"] and c6["raise_mask"] and rl[0] <= rl[1]:
    raise ValueError("cal6: a raised image carries its number in rl6[0]")
  if cal6_check(cal6_bytes(cal6_words(c6))) is not None:
    raise ValueError("cal6: cal6_check refuses the block")


def serialise_cal6(c6=None):
  """The 72 bytes at CAL6_ADDR."""
  c6 = cal6_values() if c6 is None else c6
  validate_cal6(c6)
  return cal6_bytes(cal6_words(c6))


# ---- the calibrations ----------------------------------------------------------------------------------------------
V6_CALS = calibration.CALIBRATIONS      # R-S1 for cars, R-S0 and K-S0 for tests
assert calibration.RAISED["rl6"][0] == calibration.RAISED["rl6"][1] + V6_IMAGE_NO and V6_IMAGE_NO >= 1
ROM_R_AXIS = calibration.ROM_R_AXIS     # the image's raised limit table
ROM_R_VALS = calibration.ROM_R_VALS


def _row(name):
  """A row of V6_CALS by its name. A test may pass a row of its own instead."""
  return name if isinstance(name, dict) else V6_CALS[name]


def v6_cal(name):
  """(main calibration, words of the raised limit) of a calibration; the second is also in the first, as "_cal6"."""
  row = _row(name)
  cal = cal_values(row["main"])
  no_code = cal["v53_en"] & ~(EN_J | EN_S | EN_G | EN_K | EN_T | EN_M)
  if no_code:
    raise ValueError(f"v53_en {cal['v53_en']:#x}: the items of the bits {no_code:#x} do not exist")
  cal["_cal6"] = cal6_values(row["cal6"])
  udiv_rule(cal)
  cal.update(RETIRED_WORDS, _tags={})       # to remove at the merge
  return cal, cal["_cal6"]


def v6_blobs(name):
  """The three blocks of a calibration as bytes: main, cal53, cal6."""
  cal, c6 = v6_cal(name)
  return serialise_cal(cal), serialise_cal53(cal), serialise_cal6(c6)


def car_refusals(cal):
  """Why a calibration may not go into a car: [(rule, [names])], empty if it may. Every word must be equal to its second
  copy in confirmed_cals.py, which is kept by hand."""
  import confirmed_cals as K
  out = []
  c6 = cal.get("_cal6")
  if c6 is None:
    out.append(("no words for the raised limit", ["_cal6"]))
  norm = lambda v: list(v) if isinstance(v, (list, tuple)) else v   # noqa: E731
  other = [k for k in CAL_DEFAULT if k not in K.MAIN or norm(cal.get(k)) != norm(K.MAIN[k])]
  other += [k for k in K.MAIN if k not in CAL_DEFAULT]
  other += [k for k in CAL6_DEFAULT if c6 is not None and (k not in K.RAISED or norm(c6[k]) != norm(K.RAISED[k]))]
  if norm(cal.get("clamp_row")) != norm(K.CLAMP_ROW):
    other.append("clamp_row")
  if other:
    out.append(("not the confirmed value (confirmed_cals.py)", other))
  # what no confirmed table may change: the hand-over is bounded, and the self-check is on
  if not (1 <= cal.get("law_stock_n", 0) and hand_over_ticks(cal.__getitem__) <= HAND_OVER_TICKS):
    out.append(("no bounded hand-over", ["law_stock_n"]))
  if not 1 <= cal.get("tc_n", 0) <= TC_N_MAX:
    out.append(("no tracking self-check", ["tc_n"]))
  return out


# ---- which image may go into a car ---------------------------------------------------------------------------------
# A raised image is for a car only if its SHA-256 stands in both tables: the hold is lifted for it, and its largest
# ceiling and table word are the ones listed with it. Set V6_HOLD to "" only when every raised image may.
V6_HOLD = "a raised image is for a car only if its checksum is listed in V6_HOLD_LIFTED_FOR"
V6_HOLD_LIFTED_FOR = ("19393dc82d1a317326345b8faa19387c25295dc0de23da93e0667cd013ee8c08",
                      "59f571e2d2d318f991e5ac56a5ca1f1a32407a431219e69ab7037013b41945d7")
# image -> (largest word of ceil6, largest word of its limit table)
V6_OVER_REL_T0 = {"19393dc82d1a317326345b8faa19387c25295dc0de23da93e0667cd013ee8c08": (1850, 1887),
                  "59f571e2d2d318f991e5ac56a5ca1f1a32407a431219e69ab7037013b41945d7": (1850, 1887)}


def v6_over_ok(image_sha, ceiling, table):
  """Is the limit low enough for a car: both numbers up to REL_T0, or a listed image with no more than its own two."""
  c, t = V6_OVER_REL_T0.get(image_sha, (0, 0))
  return max(ceiling, table) <= REL_T0 or (ceiling <= c and table <= t and REL_FAST_D * REL_TICKS_MAX >= c)


def v6_for_car(name, image_sha=None):
  """May the image with this calibration and checksum go into a car?"""
  if name not in V6_CALS:
    return False
  c6 = V6_CALS[name]["cal6"]
  held = V6_HOLD and image_sha not in V6_HOLD_LIFTED_FOR and list(c6["ceil6"]) != list(STK6)
  return not held and v6_over_ok(image_sha, max(c6["ceil6"]), c6["lim_max"])


# ---- checks of the tables ------------------------------------------------------------------------------------------
def rom_limit_fw(v_raw, variant=1):
  """The word stock computes from the image's limit table: 0 the stock table, 1 the raised one."""
  return rom_line_fw(ROM_R_AXIS, ROM_R_VALS, v_raw) if variant else stock_limit_fw(v_raw)


def ceiling_of(name, v):
  """The controller's own ceiling at a speed, output units, with a calibration of V6_CALS."""
  row = _row(name)
  c6 = row["cal6"]
  return min(row["main"]["d_max"], max(interp6(c6["ceil6"] if v < c6["v_end"] else STK6, v), STK_FLOOR))


def jerk5_ok(v, q10):
  """Is a slew limit of q10 (1/1024 output unit per tick) at speed v within 5 m/s^3 of lateral jerk? JERK5_CNT is linear
  between its knots and flat outside them. In integers: q10 / RL_Q10_MAX x STOCK_SLEW_CNT <= the table."""
  a, b = JERK5_KMH, JERK5_CNT
  x = min(max(v, 2 * a[0]), 2 * a[-1])
  i = min(sum(2 * k <= x for k in a), len(a) - 1) - 1
  num, den = b[i] * 2 * (a[i + 1] - a[i]) + (b[i + 1] - b[i]) * (x - 2 * a[i]), 2 * (a[i + 1] - a[i])
  return q10 * STOCK_SLEW_CNT * den <= num * RL_Q10_MAX


def v6_asserts():
  """Check the constants of the raised limit against each other, and every calibration of V6_CALS."""
  speeds = range(ROW_LEN)
  # stock's table on our axis: at most 1 unit under stock's
  assert all(0 <= stock_limit(v) - max(interp6(STK6, v), STK_FLOOR) <= 1 for v in speeds)
  assert STK_FLOOR == min(STOCK_LIM_VALS)
  assert all(r * (b - a) == 65520 for r, a, b in zip(RECIP6, AXIS6, AXIS6[1:]))
  assert min(MON6) >= MON_LIM and all(jerk5_ok(v, interp6(MON6, v)) for v in speeds)
  # slew_ok_v6 reads MON6 with one shared multiplication: four falling segments, then flat, no product above 2^31
  assert all(a > b for a, b in zip(MON6[:4], MON6[1:])) and MON6[4] == MON6[5] and RECIP6[0] == RECIP6[3]
  assert (MON6[0] - MON6[4]) * 65520 < 1 << 31
  # the envelope: the slope of ENV_K_T never takes the torque to 0 before its edge
  assert len(ENV_K_T) == 20 and ENV_K_240 == Q16 // ENV_MIN_A and ENV_R2_MAX * max(ENV_K_T) == 1 << 22
  assert all(ENV_K_T[w >> 8] == Q16 >> (w.bit_length() - 1) for w in range(ENV_MIN_A + 1, CAP_A_MAX_V6 // 16 + 1))
  # the release: every output is 0 within REL_TICKS_MAX ticks, whichever step it falls with
  assert REL_T0 == REL_STEP_D * REL_TICKS_MAX and REL_STEP_D == RL_RELEASE_D_MAX
  assert REL_S_MAX == REL_SLOW_D * REL_TICKS_MAX
  assert all(x <= REL_FAST_D * REL_TICKS_MAX for row in V6_CALS.values() for x in row["cal6"]["ceil6"])
  assert RATE_K_Q16 == (3 * RATE_A2W_Q8) >> 1 and RATE_OFF == int(5 / 0.1245) and 0xFFFF * RATE_K_Q16 < 1 << 31
  assert TC_N_MAX + 1 <= TC_CTR_BOUND       # away_v6 ends steering by setting tc_ctr to tc_n + 1
  assert UDIV_M == -(-(1 << 32) // UDIV_D) and (UDIV_M * UDIV_D - (1 << 32)) * ((1 << 24) - 1) < 1 << 32
  assert TC_WA_OFF & 0x80                   # "off" also switches away_v6's hand rule off
  assert QUAL_SETS == SET_MASK_ALL
  # flash: the regions don't touch stock or each other
  assert R1_CODE_END <= R1T_ORG and R1T_ORG % 4 == 0 and R1T_END + 16 == CAL_ADDR
  assert R2_ORG - R2_GUARD_LO >= 16 and R2_ORG % 4 == 0 and CAL53_ADDR == R2_END
  assert CAL53_ADDR + CAL53_LENGTH + 16 <= R2_GUARD_HI
  assert R3_ORG - R3_GUARD_LO >= 16 and R3_ORG % 4 == 0 and CAL6_ADDR == R3_END
  assert CAL6_ADDR + CAL6_LENGTH + 16 <= R3_GUARD_HI
  # the raised table: never under stock's. It may rise only from 50 to 60 km/h, and there stays under the line through the
  # higher of the two.
  r = [rom_limit_fw(v, 1) for v in speeds]
  k = ROM_R_AXIS.index(100)
  assert len(ROM_R_AXIS) == len(ROM_R_VALS) == len(STOCK_LIM_AXIS) and ROM_R_AXIS[k + 1] == 120
  top = tuple(ROM_R_VALS[:k]) + (max(ROM_R_VALS[k:k + 2]),) + tuple(ROM_R_VALS[k + 1:])
  top = [rom_line_fw(ROM_R_AXIS, top, v) for v in speeds]
  assert max(ROM_R_VALS) <= STOCK_OUT_CLAMP and all(r[v] >= stock_limit_fw(v) for v in speeds)
  assert all(a >= b for a, b in zip(top, top[1:])) and all(a <= b for a, b in zip(r, top))
  assert all(r[v] >= r[v + 1] for v in range(SPEED_MAX_RAW) if not 100 <= v < 120)
  for name, row in V6_CALS.items():
    cal, c6 = v6_cal(name)
    validate_cal6(c6)
    assert cal["rate_a2w_q8"] == RATE_A2W_Q8 and clamp_floor_ok(cal), name
    ceiling = [ceiling_of(name, v) for v in speeds]
    table = [rom_limit_fw(v, row["rom_variant"]) for v in speeds]
    assert all(a <= b for a, b in zip(ceiling, table)), (name, "a ceiling above the image's own table")
    if c6["stage"] == 0:                    # stock's limit: at most 2 units under it, each of two roundings one
      assert all(0 <= stock_limit_fw(v) - ceiling[v] <= 2 for v in speeds), name
    # the slew limit stays under the monitor's, also when the monitor reads its row up to SEAM_LAG speed counts lower
    assert all(interp6(c6["rl6"], v) <= interp6(MON6, max(v - SEAM_LAG, 0)) for v in speeds), name
    if c6["tc_wa"] != TC_WA_OFF:            # away_v6 takes 7/8 of the table for "at the limit"
      assert all(100 * a >= 88 * b for a, b in zip(ceiling, table)), (name, "a ceiling under 0.88 of the table")
  return True

# ---- to remove at the merge ----------------------------------------------------------------------------------------
# Names that builder/, firmware/gen/ and emulator/ still ask for and that spec/ itself does not need: switches that are
# always on, items without code, retired calibration words and old spellings.
REV27_LAW = REV27_LAYOUT = REV30 = REV31 = REV32 = REV33 = REV6 = FF_CLAMP_AUTH = SLEW_MON = True
V6_STEPS = frozenset((7,))
V6_ROW_SET = "G4_1850"
V6_ROM_EXCEED = {name: ((), 0) for name in V6_CALS}
V6_LITERALS_BASE = {a: R2_LITERALS[a] for a in (0x4E110, 0x4D0F4, 0x4D21C, 0x4DA1C, 0x4DE68, 0x4E14C, 0x4E7FC, 0x4E120)}
BUILD_ID_V6, BUILD_ID_53, AUTH_LOST_BELOW, AUTH_LOST_BELOW_V6 = BUILD_ID, 0x15, 2560, 2560
CAL_RESERVE = 0
EN_I, EN_A, EN_U, EN_F, EN_V = 1, 64, 256, 512, 1024
AUTH_FULL, AUTH_REGAIN_N, AUTH_REGAIN_SHORT_N = 8800, 250, 2
V53F_LATCHES = V53F_AUTH_LOST | V53F_MODE | V53F_AUTH_HELD
MEAS_LAG_A, MEAS_OFF, MEAS_CONF, MEAS_LAG_F = 11, 12, 13, 14
FP_X8, FP_LEAK = 4096, 6
KV53_Q16 = (6400, 6400, 4800, 0, 4200, 5400)
TRIM_V_LEARN_A, I_FAST_E_A_U = 40, 80
UNWIND_RET = 0x4D9BE
TC_BAND_A_V52 = (3200, 1600, 800, 480, 320, 240)
ADDR_FB_FAST_STOCK = 0x6B2
PAGE_TBAR = 4
PAGE_SEQ, PAGE_SEQ_32 = (2, 3, 1, 2, 3, 1, 5, 0), PAGE_CYCLE
ID_AUTH_CLIP = ID_AT_LIMIT
FLAG_WOP_LPF, FLAG_FF_CAP = 1, 2
LAW_MIN_GAP = 3
BLEND_BOUND = 503316480
DEAD_27_DERIVED = ("law_s01_q16", "law_s23_q16")
DEAD_28_SCALARS = ("flags", "global_scale_q16", "mm_kt_q16", "lock_a", "law_hi", "law_latch_n")
DEAD_28_TABLES = ("kff_q16",)
DEAD_28_YLD = ("hands_t_off", "hands_n_on", "hands_n_off", "eng_q8")
CAL_BOUNDS["lock_a"] = (1, 490 * A_PER_DEG, "")
RETIRED_WORDS = {"law_t0": 435, "law_t1": 512, "law_t2": 512, "law_t3": 640, "law_shelf_q16": 16384, "law_floor_q16": 0}


def v53_on():
  return True


def trim_on():
  return True


def page_seq():
  return PAGE_CYCLE


def rl_q10_of(cal):
  return cal["rl_q10"]


def v6_literals():
  return {**V6_LITERALS_BASE, CLAMP_WORD: R2_LITERALS[CLAMP_WORD]}


def set_rev6(on, steps=None):
  assert on


def set_rev33(on):
  assert on
