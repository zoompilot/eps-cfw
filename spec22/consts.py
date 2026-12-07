"""WP3: every constant of the KSD5 angle cave, revision 2.2 (wire protocol M1, telemetry layout 3, calibration v3).

This file is the single source for the integer spec (angle_ref_mazda.py), the builder (WP7), the DBC generator
and the panda row. Python stdlib only.

Tags: [read] = re-read in the stock image or listing; [emulated] = seen in the emulator; [fitted] = fitted on logged
drives; [inferred] = argued from [read] facts, not observed directly; [open] = not settled, says what would settle it;
[decision] = chosen in WP3 (reason given in REPORT.md); [owner] = owner decision recorded in PLAN.md;
[PLACEHOLDER] = a tunable WP3 must not choose. Placeholders are by tag, not by value: a value stays a placeholder until
a calibration source (cal_sources.py) tags it chosen, whatever the number is.
Image: in/2025CX5_EPS.bin, SHA256 a7cb3861d8477bf17005695272feeb0a875b9ddba7be82d2e68b6358f7d6528c.
"""
import math
import struct

# ---------------------------------------------------------------------------------------------------------------------
# Timing
TICK_S = 0.004              # main tick, 5000 timer counts at 0x3C5D4 [read]
ANGLE_FRAME_HZ = 100        # openpilot 0x243 rate: median 10 ms, 7.1-25 ms seen (3 drives, 14795 frames) [fitted]

# ---------------------------------------------------------------------------------------------------------------------
# Stock RAM the cave reads (all big-endian). (address, type, sign convention, tag, meaning)
# "m-sign" = the firmware's native sign = minus the sign of opendbc STEER.STEER_ANGLE (0x082).
P = 0xFFF8A0A8              # cam243_parse 0x481C6 output struct [read]
P_CTR = P + 0x00            # u8 counter, byte0 >> 4 [read]
P_REQ = P + 0x02            # u16 LKAS_REQUEST 12 bit [read]
P_B2 = P + 0x04             # u8 byte2 >> 6 (P+4), P+5 = (b2 >> 3) & 7, P+6 = b2 & 7 [read]
P_P7 = P + 0x07             # u8 byte3 >> 6 [read]
P_P8 = P + 0x08             # u16 (b3 & 0x3F) << 6 | b4 >> 2, helper 0x3CFC8; 0xFFF8A0B0 [read]
P_PA = P + 0x0A             # u16 (b4 & 3) << 10 | b5 << 2 | b6 >> 6, helper 0x3CFF6; 0xFFF8A0B2 [read]
P_PC = P + 0x0C             # u8 (b6 >> 4) & 3 (DBC ANGLE_ENABLED = bit 0 of it) [read]
P_CHK = P + 0x0D            # u8 byte7 [read]
P_PREV_CTR = P + 0x0E       # u8 previous counter [read]
P_ERR = P + 0x12            # u8 0x80 counter repeated, 0x40 checksum bad; stale on no-frame ticks [read]
P_P13 = P + 0x13            # u8 (b6 >> 3) & 1 [read]
P_RX = P + 0x14             # u8 |= 0xC0 on a new frame, 0x40 cleared otherwise, 0x20 set at the end [read]
P_ERR_CTR_REPEAT = 0x80
P_ERR_CHECKSUM = 0x40
P_RX_NEW = 0x40

LK_STATE = 0xFFF85C20       # u8 LKAS state, 6 = torque on [read]
LK_TORQUE_ON = 0xFFF85C21   # u8 torque-on flag D[1] [read]
LK_VARIANT = 0xFFF85050     # u8 LKAS variant, valid 1..4 [read]
FAULT_WORD = 0xFFF81048     # u16, & 0x600 zeroes 0xFFF8503C in lkas_output [read]
FAULT_MASK = 0x0600
SPEED = 0xFFF8A13E          # s16 0.5 km/h per count [inferred unit], 0..600, slew limited, 200 on speed fault [read]
SPEED_MAX_RAW = 600
# Revision 2.2: the speed writer 0x23C2E (called from 0x22CC4, which the main task 0x3C37C calls [read]) [read]:
#   0xFFF8A05E (raw, 0.01 km/h) x 0x51F >> 16, clamped 0..600 -> 0xFFF8A138 and the slew target 0xFFF8A13A while
#   the speed status 0xFFF8A152 == 3; otherwise 0xFFF8A138 holds, 0xFFF8A13A holds for 250 calls (counter 0xFFF8AD4C)
#   and then becomes 200; bit 22 of 0xFFF8A14C forces 0xFFF8A13A = 200 at once. 0xFFF8A13E follows 0xFFF8A13A
#   through a Q15 slew (0xFFF8AD48): up 0x11EB / 2^15 = 0.140 raw per call, down 0x23D7 / 2^15 = 0.280 raw per call,
#   bypassed (0xFFF8A13E = 0xFFF8A13A) when bit 0 of byte 1 of the struct 0x34924 returns (0xFFF8A878) is set.
#   0xFFF8A168 = 1 whenever the supply window flag 0xFFF8A1A0 is 0 (set by 0x22CD4 iff 0x900 <= w <= 0x1000, [inferred]
#   9-16 V at 1/256 V), the status is not 3, or bit 22 is set; else 0. Its only writer is 0x23C2E; no reader found.
SPEED_TARGET = 0xFFF8A13A   # s16 the slew target: the speed before the slew, 200 while substituted [read]
SPEED_BAD = 0xFFF8A168      # u8 1 = speed not trusted this tick (status, substitute, or supply window) [read writer]
SPEED_SUBST_RAW = 200       # the substitute value of 0xFFF8A13A [read 0x23CB4, 0x23CCC]
SPEED_SLEW_UP_Q15 = 0x11EB  # [read 0x23CEA]
SPEED_SLEW_DN_Q15 = 0x23D7  # [read 0x23CFE]
M_REL = 0xFFF8434C          # s16 motor angle 1/16 deg, relative per ignition, m-sign [read; sign read via 0x28716]
M_ABS = 0xFFF8431C          # s16 absolute motor angle 1/16 deg, m-sign [read]
ABS_OK_B = 0xFFF8431B       # u8 != 0  } absolute angle available (0x2329E-0x232AE) [read]
ABS_OK_W = 0xFFF842D4       # u16 != 0 }  only "!= 0" is used, so the sign does not matter (stock loads it sign-
                            #             extending and compares it signed; firmware REPORT 6.4) [read]
ABS_BAD_B = 0xFFF84328      # u8 != 1  }
SAS = 0xFFF8A15E            # s16 SAS from 0x082, 1/16 deg (x 0.99999), op sign, clamp +-0x5140 [read]
SAS_INVALID = 0xFFF8A160    # u8 1 = invalid (0x23D60) [read]
MOTOR_W = 0xFFF8406A        # s16 motor speed, 1 unit = 0.1245 deg/s of column, m-sign [read + fitted]
DRIVER_T = 0xFFF8500C       # s16 LPF driver torque, 25.6 per 0x240 count, m-sign [read]
G_ADDR = 0xFFF84A7C         # s16 G, set at init; 344 in the emulator, unknown on the car [read]
FADE_STATE = 0xFFF85055     # u8 fade state 0..3 [read]
FADE_GAIN = 0xFFF85056      # s16 fade gain 0..0x400 [read]
FADE_INTEG = 0xFFF85058     # s32 fade integrator 0..0x2000000 [read]
BUZZ_FLAG = 0xFFF8505D      # u8 fade struct +9, written by 0x4A3C4 (0x4A438); part of the 0x48AEC path predicate [read]
SLOT = 0xFFF85094           # s16 injection slot, written every tick by lkas_fb_term (LPF) [read]
# Stock speed limit of the slot path. lkas_output computes it from SPEED (0xFFF8A138 + 6, via 0x2318E) with the
# interpolator 0x35D14 over ROM axis 0x5665A / values 0x5666C (9 points, speed saturated to +-600) at 0x4A6C0-0x4A6DC,
# clamps the summed slot-path term to +-it at 0x4A6E2-0x4A6F2, and stores it at 0x4A7E6 (mov.w r2,@(0x3a,r10)),
# i.e. AFTER the hook. lkas_reset_ctrl writes 0x6BC at 0x4885E, init 0x48530 at 0x486B6. Units: output units (the
# units of D and d_max; 0.7217 0x241 counts each); positive magnitude, applied as +-. [read]
# At cave entry it therefore holds the value of the previous output-path tick (or 0x6BC after a reset). [read]
STOCK_LIM = 0xFFF8504E
STOCK_LIM_AXIS = (20, 40, 60, 80, 100, 120, 160, 200, 240)             # ROM 0x5665A, 0.5 km/h [read]
STOCK_LIM_VALS = (1724, 1724, 1552, 1379, 862, 862, 862, 862, 862)    # ROM 0x5666C, output units [read]
STOCK_LIM_RESET = 0x6BC     # 1724, written by init and lkas_reset_ctrl [read]
STOCK_TABLE_MAX = 1724      # no value of the table, its interpolation or the reset value exceeds this [read]
# Motor command: 0x4A800, called from the task 0x2803C (address held as data at 0x3B9CC; 1000.02 calls/s [emulated WP6
# F4]) when bit 3
# of 0xFFF8A484 is set: 0xFFF850DC = r4 (the non-LKAS term from 0x2AD14), 0xFFF850DE = sat(0xFFF8503C + r4, +-0x7FFF)
# at 0x4A836. Native sign, output units. 0xFFF8503C is written by lkas_output at 0x4A7E2 (after the hook), so at cave
# entry 0xFFF850DE holds the PREVIOUS main tick's LKAS term plus the latest non-LKAS term. [read; task rate emulated:
# 0x4A836 ran 4 times between consecutive cave calls on 3625 of 3625, age at the cave 0.25-0.65 ms, WP6 F4/F5]
MOTOR_CMD = 0xFFF850DE
MOTOR_OTHER = 0xFFF850DC

# Never written by the cave (hard rules): output 0xFFF85038, fault-zeroed 0xFFF8503C, buzz path, ROM 0x55108.
FORBIDDEN_WRITES = (0xFFF85038, 0xFFF8503C)
STOCK_LKAS_OUT = 0xFFF85038

# The only stock RAM the cave may write, and only while steering in angle mode:
ALLOWED_STOCK_WRITES = {SLOT: 2, FADE_GAIN: 2, FADE_INTEG: 4}

# Telemetry transmit (revision 2.1; WP6 firmware REPORT section 2) [read]. After fw_tick, tx_send copies tx_fast to the
# handle 2 buffer and calls can_transmit(2), then copies tx_slow to the handle 1 buffer and calls can_transmit(1): the
# stock sender 0x22108's order. can_transmit 0x38AA4 either refuses (stack offline, group disabled, or mailbox busy:
# the frame is DROPPED, never queued; it then writes no RAM) or stores the handle in its pending halfword and loads
# the mailbox. The cave ignores the return value: a refused frame changes no cave state; the receiver sees a counter
# jump. Mailboxes 0x35/0x36 are dedicated to these two handles; their stock sender is gated off (0xFFF8A87E bit 1,
# CCP key only) [read; emulated: never sent in any stock run].
CAN_TRANSMIT = 0x38AA4
TX_HANDLE_FAST, TX_HANDLE_SLOW = 2, 1        # 0x6B2, 0x6B3 (ID table 0x42C74, buffer pointers 0x42C8C)
TX_BUF = {TX_HANDLE_FAST: 0xFFF8AB28, TX_HANDLE_SLOW: 0xFFF8AB20}     # 8 bytes each, written by the cave
TX_PEND = {TX_HANDLE_FAST: 0xFFF8A966, TX_HANDLE_SLOW: 0xFFF8A968}    # u16, written by can_transmit on accept
TX_MAILBOX = {TX_HANDLE_FAST: 0x35, TX_HANDLE_SLOW: 0x36}             # registers 0xFF600000 + 16 mb, MCTL 0xFF600500 + mb
# Every RAM write the transmit makes on a cave call (addr: size). Mailbox registers and IMASK are not RAM; the
# confirm path (0x38FE0) later writes the pending halfword back to -1 and 0xFFF8A932, outside the cave call.
# The cave-written TX buffers, explicitly (rev 2.2, firmware REPORT 7.2): 0xFFF8AB20-0xFFF8AB27 (0x6B3, handle 1)
# and 0xFFF8AB28-0xFFF8AB2F (0x6B2, handle 2), 8 bytes each, written only by tx_send after fw_tick.
TX_BUF_RANGE = (0xFFF8AB20, 0xFFF8AB2F)
ALLOWED_TX_WRITES = {TX_BUF[TX_HANDLE_SLOW]: 8, TX_BUF[TX_HANDLE_FAST]: 8, TX_PEND[TX_HANDLE_FAST]: 2,
                     TX_PEND[TX_HANDLE_SLOW]: 2}

FADE_FULL_GAIN = 0x400      # [read 0x4A31A]
FADE_FULL_INTEG = 0x2000000 # [read 0x4A31A]

# Stock override detector 0x4AD8A, for the backstop test [read]
STOCK_OVR_THRESH = 768      # LPF(|driver|) > 768
STOCK_OVR_TICKS = 375       # opposing for 375 ticks -> flag 0xFFF85C74
STOCK_OVR_LPF_K = 412       # via 0x3580C
STOCK_OUT_CLAMP = 0x8A0     # final clamp in lkas_output [read]

# ---------------------------------------------------------------------------------------------------------------------
# Hook and cave (WP7 builds these; listed so every tool reads them from one place)
HOOK_LITERAL = 0x490CC      # = 0x0004A43A in stock [read]
LKAS_OUTPUT = 0x4A43A       # [read]
CAVE_START = 0x4BB00        # never place anything at 0x4BAB1 (init-data end word 0x43888) [read]
CAVE_END = 0x4FFFF
CAL_ADDR = 0x4F000          # calibration block, 4-aligned, inside the cave [decision; WP7 may move it]
STATE_BASE = 0xFFF85D00     # cave RAM block, no literal or decoded reference in the image [read]
STATE_SIZE = 0x300          # 0xFFF85D00-0xFFF85FFF; the CCP kernel uses 0xFFF86000+ [read]
STATE_MAGIC = 0x414E4731    # 'ANG1'

# Software ID: change only the immediate of `mov #0x2d,r2` at 0x37ED6 (byte 0x37ED7, 0x2D -> 0x2B). That one
# register feeds positions 4, 10 and 12 of F188, so the string becomes "KSD5+3210X+C+00". F111-F113 (0x37E38, '-' in r6)
# and the three "G0H7480A" copies stay stock. [read 0x37ED0-0x37F1E]
SWID_PATCH_ADDR = 0x37ED7
SWID_STOCK_BYTE = 0x2D
SWID_PATCH_BYTE = 0x2B
SWID_F188 = b"KSD5+3210X+C+00"
BUILD_ID = 0x04             # code build: 0x01 rev 1, 0x02 rev 2, 0x03 rev 2.1, 0x04 rev 2.2; 0x6B3 page IDENT
LAYOUT_VERSION = 3          # 0x6B2/0x6B3 layout version, 0x6B3 byte 0 high nibble (3: page SPEED added, rev 2.2)

# ---------------------------------------------------------------------------------------------------------------------
# Wire protocol M1 (protocol_m1.md)
ADDR_LKAS = 0x243
ADDR_FB_FAST = 0x6B2        # every 3rd cave tick in angle mode
ADDR_FB_SLOW = 0x6B3        # every 3rd cave tick in angle mode (layout 2; was every 6th), paged
REQ_ZERO = 0x800            # LKAS_REQUEST held here in every angle frame
MARKER = 0x5                # P+8 [11:8]; stock camera and today's openpilot send 0x8 there
MODE_STANDBY = 1            # P+8 [7:6]
MODE_DRIVE = 2
TARGET_BITS = 14            # P+8 [1:0] : P+0xA [11:0], signed, 0.1 deg, sign and zero of 0x082
TARGET_MIN = -(1 << 13)
TARGET_MAX = (1 << 13) - 1
TX_FAST_PERIOD = 3
TX_SLOW_PERIOD = 3
# Telemetry counters run 1..15 while telemetry is continuous; 0 is sent only on the first frame after a restart
# (magic init, a stock-mode tick, or a predicted call gap). [decision]
# Revision 2.1: a CLOSING frame pair goes out at once, whatever the divider, on a called tick where (a) ARMED was 1 at
# the end of the previous called tick and is 0 now (also on the tick that leaves angle mode), or, in angle mode,
# (b) a call gap is predicted or (c) a fault latches. It is an ordinary frame: next counter, next page; the divider
# then restarts (next periodic frame 3 ticks later). [decision]
CTR_RESTART = 0
# Revision 2.2 (F11): a restart sends counter 0 on the first TWO frame pairs of the new run (both 0x6B3 of them page
# IDENT), so one lost frame can no longer make the new run look continuous with the old one. [decision]
CTR_RESTART_FRAMES = 2
# 0x6B2 byte 5 low nibble
FB_RUNNING, FB_REF_LATCHED, FB_ARMED, FB_FAULT = 8, 4, 2, 1
# 0x6B3 byte 1 low 5 bits
ID_D_SAT, ID_RL_ACTIVE, ID_STOCK_CLIP, ID_SHAPER_CLAMP, ID_TGT_CLAMP = 1, 2, 4, 8, 16
PAGE_IDENT, PAGE_LAW, PAGE_LOOP, PAGE_MOTOR, PAGE_TBAR, PAGE_SPEED = 0, 1, 2, 3, 4, 5
PAGE_LAST = PAGE_SPEED
# Layout 3 (revision 2.2): SPEED takes the second TBAR slot, so TBAR goes from every 4th to every 8th 0x6B3 (48 -> 96 ms)
PAGE_SEQ = (PAGE_LOOP, PAGE_MOTOR, PAGE_TBAR, PAGE_LAW, PAGE_LOOP, PAGE_MOTOR, PAGE_SPEED, PAGE_IDENT)
# Page SPEED payload, 24 bits big-endian: bit 23 SPEED_BAD (0xFFF8A168 != 0), bit 22 SUBST (0xFFF8A13A == 200 while
# SPEED_BAD), bits 21-20 0, bits 19-10 0xFFF8A13A (slew target, saturated 0..600), bits 9-0 the speed the cave used
# (0xFFF8A13E saturated 0..600). 0.5 km/h per count.

# Reason codes (4 bits). 0-8 as Honda; 9-10 added for Mazda.
R_STEERING = 0
R_NO_REQUEST = 1            # stock frames or STANDBY
R_MODE_SWITCH_PENDING = 2   # DRIVE without a STANDBY since init/fault/stock frames
R_PROTOCOL = 3
R_JUMP = 4
R_STALE = 5
R_ANGLE_INVALID = 6         # reference not latched or SAS invalid
R_AUTHORITY_ZERO = 7        # override law has the gain at 0
R_STOCK_INHIBIT = 8         # LKAS state != 6, variant invalid, or fault word
R_ANGLE_MISMATCH = 9        # theta disagrees with the SAS
R_CAL_INVALID = 10          # calibration magic/version/length/sum wrong, or G out of range
R_SPEED_INVALID = 11        # revision 2.2: 0xFFF8A168 set (speed not trusted); not latched, stays ARMED
REASON_NAMES = {0: "STEERING", 1: "NO_REQUEST", 2: "MODE_SWITCH_PENDING", 3: "PROTOCOL", 4: "JUMP", 5: "STALE",
                6: "ANGLE_INVALID", 7: "AUTHORITY_ZERO", 8: "STOCK_INHIBIT", 9: "ANGLE_MISMATCH", 10: "CAL_INVALID",
                11: "SPEED_INVALID"}
LATCHED_FAULTS = (R_PROTOCOL, R_JUMP, R_STALE, R_ANGLE_MISMATCH)

# ---------------------------------------------------------------------------------------------------------------------
# Internal fixed-point formats
A_PER_DEG = 160             # internal angle unit A = 1/160 deg: 1/16 deg x 10 and 0.1 deg x 16 are exact
A_PER_M16 = 10
A_PER_TGT = 16
Q16 = 1 << 16
Q8 = 1 << 8
S16_SYM = 32767             # every s16 saturation is symmetric (keeps the path odd-symmetric)
GINV_SHIFT = 24             # GINV = floor(2^24 / G); slot = rtz(D * GINV, 14) = D * 1024 / G
SLOT_SHIFT = 14

# ---------------------------------------------------------------------------------------------------------------------
# State block layout: name -> (offset, type). Every cave variable lives here; nothing else in RAM is cave state.
STATE_FIELDS = {
  "magic": (0x000, "u32"),
  "mode_class": (0x004, "u8"),     # 0 stock, 1 angle (from the last good frame)
  "armed": (0x005, "u8"),
  "fault": (0x006, "u8"),          # latched fault reason or 0
  "reason": (0x007, "u8"),
  "last_ctr": (0x008, "u8"),       # 0xFF = none
  "since_good": (0x009, "u8"),
  "since_acc": (0x00A, "u8"),
  "rej": (0x00B, "u8"),
  "tgt_acc": (0x00C, "s32"),       # last accepted target, A
  "req_mode": (0x010, "u8"),
  "ref_latched": (0x011, "u8"),
  "latch_ctr": (0x012, "u8"),
  "mm_ctr": (0x013, "u8"),
  "ref_m16": (0x014, "s32"),
  "steering": (0x018, "u8"),
  "law_latched": (0x019, "u8"),
  "hi_ctr": (0x01A, "u8"),
  "off_ctr": (0x01B, "u8"),
  "r_q8": (0x01C, "s32"),          # shaped reference, A << 8
  "v_q8": (0x020, "s32"),          # shaped rate, A/tick << 8
  "i_q16": (0x024, "s32"),         # integrator, output units << 16
  "g_auth": (0x028, "s32"),        # authority Q16
  "gl": (0x02C, "s32"),            # law gain Q16
  "sat_last": (0x030, "u8"),
  "cal_state": (0x031, "u8"),      # 0 unchecked, 1 ok, 2 bad
  "g_cached": (0x032, "s16"),      # G the GINV cache belongs to (the only cache: G-derived)
  "ginv": (0x034, "s32"),          # floor(2^24 / g_cached), checked against G every tick
  "rl_slot": (0x038, "s32"),       # rate limit in slot units; recomputed every tick from flash rl_d and GINV
  "slot_consumed": (0x03C, "s16"), # what lkas_output consumed last tick (cave write, or stock value at entry)
  "clamp_flag": (0x03E, "u8"),
  "tx_pending": (0x03F, "u8"),     # bit0 0x6B2, bit1 0x6B3, set this tick
  "tx_c3": (0x040, "u8"),
  "tx_restart": (0x041, "u8"),     # frame pairs still to send with counter 0 (rev 2.2: CTR_RESTART_FRAMES at a restart)
  "ctr_fast": (0x042, "u8"),
  "ctr_slow": (0x043, "u8"),
  "theta16": (0x044, "s16"),       # last theta, 1/16 deg op sign (telemetry)
  "slot_last": (0x046, "s16"),
  "tx_fast": (0x048, "b8"),
  "tx_slow": (0x050, "b8"),
  "rl_rel_slot": (0x058, "s32"),   # release rate in slot units, 0 = instant; recomputed every tick (not a cache)
  "d_pre": (0x05C, "s32"),         # D before saturation this tick, output units (telemetry)
  "id_flags": (0x060, "u8"),       # ID_* bits of this tick (telemetry)
  "page_ix": (0x061, "u8"),        # index into PAGE_SEQ of the next 0x6B3 frame
  "jump_credit": (0x064, "s32"),   # rev 2.2 jump gate budget, A: + jump_row per tick, capped, spent by accepted steps
}
STATE_USED = 0x068
assert STATE_USED <= STATE_SIZE

# ---------------------------------------------------------------------------------------------------------------------
# Vehicle model (opendbc, read 2026-12-05): MAZDA_CX5_2022 wheelbase 2.698, steerRatio 18.1, tireStiffnessFactor 1.0,
# centerToFront = 0.41 x wheelbase (mazda/interface.py), stiffness per mass from VehicleDynamicsParams, m = 1. [read]
WHEELBASE = 2.698
STEER_RATIO = 18.1
CENTER_TO_FRONT = 0.41 * WHEELBASE
TIRE_STIFFNESS_FACTOR = 1.0
VDP_MASS, VDP_WB, VDP_CF, VDP_CR = 1462.0, 2.70, 192150.0, 202500.0
VDP_C2F = VDP_WB * 0.4
VDP_C2R = VDP_WB - VDP_C2F
# panda safety/lateral.h [read]
ISO_LATERAL_ACCEL = 3.0
EARTH_G = 9.81
AVERAGE_ROAD_ROLL = 0.06
PANDA_ANGLE_DEG_TO_CAN = 10.0   # the M1 target is 0.1 deg
PANDA_FREQ_HZ = ANGLE_FRAME_HZ


def tire_stiffness_per_mass():
  c2r = WHEELBASE - CENTER_TO_FRONT
  cf = (VDP_CF * TIRE_STIFFNESS_FACTOR) / VDP_MASS * (c2r / WHEELBASE) / (VDP_C2R / VDP_WB)
  cr = (VDP_CR * TIRE_STIFFNESS_FACTOR) / VDP_MASS * (CENTER_TO_FRONT / WHEELBASE) / (VDP_C2F / VDP_WB)
  return cf, cr


def slip_factor():
  cf, cr = tire_stiffness_per_mass()
  a_f, a_r = CENTER_TO_FRONT, WHEELBASE - CENTER_TO_FRONT
  return 1.0 * (cf * a_f - cr * a_r) / (WHEELBASE ** 2 * cf * cr)


SLIP_FACTOR = slip_factor()


def f32(x):
  """Round to IEEE single, as panda computes."""
  return struct.unpack(">f", struct.pack(">f", x))[0]


def panda_angle_limits(v_ms):
  """panda steer_angle_cmd_checks_vm at vehicle_speed.min = v_ms: (max_angle_can, max_angle_delta_can), 0.1 deg.
  float32 rounding at each step, limit_to_can = (int)(x * to_can + 1.0)."""
  sf, wb, sr = f32(SLIP_FACTOR), f32(WHEELBASE), f32(STEER_RATIO)
  acc = f32(f32(ISO_LATERAL_ACCEL) + f32(f32(EARTH_G) * f32(AVERAGE_ROAD_ROLL)))
  jerk = f32(f32(3.0) + f32(f32(EARTH_G) * f32(AVERAGE_ROAD_ROLL)))
  fs = f32(max(f32(f32(v_ms) - 1.0), 1.0))
  cfac = f32(f32(1.0 / f32(1.0 - f32(sf * f32(fs * fs)))) / wb)

  def ang(curv):
    return f32(f32(f32(curv * sr) / cfac) * f32(57.29577951308232))

  max_angle = ang(f32(acc / f32(fs * fs)))
  max_rate = ang(f32(jerk / f32(fs * fs)))
  max_delta = f32(max_rate / f32(PANDA_FREQ_HZ))
  return int(f32(f32(max_angle * PANDA_ANGLE_DEG_TO_CAN) + 1.0)), int(f32(f32(max_delta * PANDA_ANGLE_DEG_TO_CAN) + 1.0))


# Clamp / jump-table generation [decision, REPORT.md "Clamp"]
LOCK_DEG = 520              # [open] wheel lock; logs reach +-487 deg. Settle: full-lock sweep, 0x082 at both stops.
CAP_DEG = LOCK_DEG - 50     # absolute cap = panda max_angle; equal so the EPS is never tighter than panda
TAPER_ZERO_DEG = LOCK_DEG - 50    # taper k = 0 here (outward torque only)
TAPER_WIDTH_DEG = 40              # k reaches full 40 deg inside that
# Revision 2.2 (F3): how far the EPS speed may read above panda's vehicle_speed.min, in 0.5 km/h counts:
#   source offset (the EPS speed message is not ENGINE_DATA [inferred]; offset not measured)  2.00 km/h [decision, 2.1]
# + panda's window: min of the last 6 ENGINE_DATA samples at 100 Hz is up to 50 ms old, plus up to 10 ms until the
#   next sample, while the EPS reading can rise at most at its up-slew 0x11EB / 2^15 raw per 4 ms call = 17.5 km/h/s
#   [read slew; inferred call rate]: 0.060 s x 17.5 km/h/s                                    1.05 km/h
# + EPS conversion x 0x51F / 2^16 = 1.0002 x (0.01 km/h / 50): at most +0.12 raw at 600 [read]   0.06 km/h
#   = 3.11 km/h -> 7 counts (3.5 km/h), rounded up. The reviewer's fuzz saw 2.27 km/h with a 2 km/h source bias.
SPEED_SOURCE_OFFSET_KPH = 2.0
PANDA_VMIN_AGE_S = 0.060
SPEED_SLEW_UP_KPH_S = SPEED_SLEW_UP_Q15 / 32768 * 0.5 / TICK_S
SPEED_CONV_KPH = 0.06
CLAMP_SPEED_MARGIN_RAW = math.ceil((SPEED_SOURCE_OFFSET_KPH + PANDA_VMIN_AGE_S * SPEED_SLEW_UP_KPH_S + SPEED_CONV_KPH)
                                   / 0.5)
assert CLAMP_SPEED_MARGIN_RAW == 7
CLAMP_QUANT_MARGIN = 2      # + 0.2 deg on top of panda's integer limit [decision]
JT_MARGIN_A = 16            # + 0.1 deg on top of panda's per-frame delta [decision]


def eps_speed_to_panda_floor_ms(v_raw):
  """Lowest speed panda can be using while the EPS reads v_raw (0.5 km/h counts)."""
  return max(0, v_raw - CLAMP_SPEED_MARGIN_RAW) * 0.5 / 3.6


def gen_clamp_and_jump(n=SPEED_MAX_RAW + 1):
  """EPS clamp row (0.1 deg) and jump row (A per tick since last accepted frame), indexed by EPS speed raw.
  Clamp >= panda's lateral-accel limit at every speed panda can then hold, capped at CAP (= panda max_angle).
  Jump >= panda's per-frame delta, so a frame panda passes is never rejected even one tick after the previous one."""
  cap = CAP_DEG * 10
  clamp, jump = [], []
  for r in range(n):
    a_can, d_can = panda_angle_limits(eps_speed_to_panda_floor_ms(r))
    clamp.append(min(cap, a_can + CLAMP_QUANT_MARGIN))
    jump.append(min(0xFFFF, d_can * A_PER_TGT + JT_MARGIN_A))
  return clamp, jump


# Revision 2.2 (F6, F7, Honda 1): shaper rate limit by speed, from the same lateral-jerk limit and the same speed floor
# as the jump row. panda passes at most d_can (its per-frame delta) per frame and, through rt_angle_rate_limit_check,
# at most rt_max_msgs(100) + 1 = 32 frames per 250 ms (lateral.h:15-18, 167-186) [read]: sustained 128 frames/s.
# rate_row[v] = d_can(panda floor speed) x 0.1 deg x 128/s in A/tick Q8, rounded up, capped at RATE_CAP (250 deg/s).
# Integer form: d_can x A_PER_TGT x 128 x TICK_S x 256 = d_can x 2097.152, rounded up.
PANDA_RT_FRAMES_PER_S = 128
RATE_CAP_DEG_S = 250
RATE_CAP_Q8 = RATE_CAP_DEG_S * A_PER_DEG * 4 * Q8 // 1000      # 250 deg/s = 160 A/tick = 40960 Q8
ACC_CAP_Q8 = 819                                               # 1250 deg/s^2: 1250 x 160 x 0.004^2 x 256 = 819.2
assert RATE_CAP_Q8 == 40960


def rate_q8_of_delta(d_can):
  num = d_can * A_PER_TGT * PANDA_RT_FRAMES_PER_S * 4 * Q8      # x TICK_S = 4/1000
  return min(RATE_CAP_Q8, -(-num // 1000))


def gen_rate_row(n=SPEED_MAX_RAW + 1):
  """Shaper rate limit by EPS speed raw, A/tick Q8: never below panda's sustained target rate at any speed panda can
  then hold (same floor as the jump row), never above 250 deg/s."""
  return [rate_q8_of_delta(panda_angle_limits(eps_speed_to_panda_floor_ms(r))[1]) for r in range(n)]


def panda_row():
  """The panda side of the same model: AngleSteeringParams / limits for the Mazda angle mode (WP panda)."""
  return {
    "slip_factor": SLIP_FACTOR, "steer_ratio": STEER_RATIO, "wheelbase": WHEELBASE,
    "angle_deg_to_can": PANDA_ANGLE_DEG_TO_CAN, "frequency": PANDA_FREQ_HZ, "max_angle": CAP_DEG * 10,
    "c": ("static const AngleSteeringParams MAZDA_CX5_2022_ANGLE_PARAMS = {\n"
          f"  .slip_factor = {SLIP_FACTOR!r}f,\n  .steer_ratio = {STEER_RATIO}f,\n  .wheelbase = {WHEELBASE}f,\n}};\n"
          f"// AngleSteeringLimits: .max_angle = {CAP_DEG * 10}, .angle_deg_to_can = 10, .frequency = {PANDA_FREQ_HZ}U\n"),
  }


# ---------------------------------------------------------------------------------------------------------------------
# Shaper: critically damped second order, wn 20 rad/s, dt 4 ms [owner/plan]; Honda K1 419, K2 10486 reproduced.
SHAPER_WN = 20.0
SHAPER_ZETA = 1.0
SHAPER_K1 = round(SHAPER_WN ** 2 * TICK_S ** 2 * Q16)          # 419
SHAPER_K2 = round(2 * SHAPER_ZETA * SHAPER_WN * TICK_S * Q16)  # 10486
assert (SHAPER_K1, SHAPER_K2) == (419, 10486)

# Motor speed unit -> A/tick: 1 A/tick = 1.5625 deg/s; 1 W = 0.1245 deg/s [read + fitted]
RATE_A2W_Q8 = round(1.5625 / 0.1245 * Q8)                      # 3213

# ---------------------------------------------------------------------------------------------------------------------
# Calibration block (big-endian, at CAL_ADDR). Scalars are s32; the two speed rows are u16[601]; a final u16 makes the
# sum of all u16 halfwords 0 mod 2^16. Interpolated tables use SPD_AXIS with per-segment reciprocals (Q16) precomputed
# here so the firmware never divides.
CAL_MAGIC = 0x4D5A4131      # 'MZA1'
CAL_VERSION = 3             # 3 = revision 2.2 (rate_row added); any other version is refused, and the other way round
FLAG_LOOP_PD = 0x1          # 1 = PD fallback instead of the cascade
N_SPD = 6

PLACEHOLDER = "PLACEHOLDER"
PENDING_OWNER = "owner confirmation pending"   # a chosen value whose tag contains this is listed by pending_owner()
OPEN = "[open]"             # a tag STARTING with this is an unsettled value: listed by open_values(), refused for a car
TEST_ONLY = "[test only]"   # a tag containing this marks a test calibration: refused for a car
CAL_DEFAULT = {
  # name: (value, tag). Every value tagged PLACEHOLDER stays a placeholder until a calibration source re-tags it.
  "flags": (0, "[decision] cascade"),
  "global_scale_q16": (16384, "[decision] 25 %: the revision 1 default; named calibrations set their own"),
  "g_min": (128, "[decision] slot of D_MAX fits s16 for G >= 69"),
  "g_max": (1024, "[decision] garbage guard; emulator G = 344"),
  "d_max": (STOCK_OUT_CLAMP, "[read] stock final clamp 0x8A0"),
  "shaper_k1": (SHAPER_K1, "[owner] wn 20"),
  "shaper_k2": (SHAPER_K2, "[owner] zeta 1, dt 4 ms"),
  "shaper_rate_max_q8": (RATE_CAP_Q8, "[lead 2.2 item 3] 250 deg/s, the validate_cal bound"),
  "shaper_acc_max_q8": (ACC_CAP_Q8, "[lead 2.2 item 3] 1250 deg/s^2, the validate_cal bound"),
  "rl_d": (8, PLACEHOLDER),                             # output rate limit, output units per tick (WP4 + owner)
  "rl_release_d": (0, "[decision] 0 = instant drop; WP4 may set a release rate"),
  "stale_ticks": (25, "[owner/plan]"),
  "rej_max": (3, "[plan] Honda"),
  "auth_step_q16": (772, "[owner] 0.34 s = 85 ticks"),
  "law_t0": (128, PLACEHOLDER), "law_t1": (256, PLACEHOLDER), "law_t2": (384, PLACEHOLDER), "law_t3": (640, PLACEHOLDER),
  "law_shelf_q16": (32768, PLACEHOLDER), "law_floor_q16": (0, PLACEHOLDER),
  "law_dn_q16": (2048, PLACEHOLDER), "law_up_q16": (256, PLACEHOLDER),
  "law_hi": (640, PLACEHOLDER), "law_latch_n": (13, "[plan] Honda"),
  "law_toff": (128, PLACEHOLDER), "law_release_n": (50, "[plan] Honda"),
  "lock_a": (LOCK_DEG * A_PER_DEG, "[open] lock"),
  "cap_a": (CAP_DEG * A_PER_DEG, "[open] from lock"),
  "taper_zero_a": (TAPER_ZERO_DEG * A_PER_DEG, "[open] from lock"),
  "taper_slope_q16": (Q16 // (TAPER_WIDTH_DEG * A_PER_DEG), "[decision]"),
  "i_step_max_q16": (Q16, PLACEHOLDER),
  "t_freeze": (256, PLACEHOLDER), "v_freeze_q8": (328, PLACEHOLDER),
  "rate_a2w_q8": (RATE_A2W_Q8, "[fitted] 0.1245 deg/s per unit"),
  "w_ref_max": (4000, PLACEHOLDER), "ew_sat": (8000, PLACEHOLDER), "e_sat_a": ((1 << 17) - 1, "[decision]"),
  "latch_tol16": (32, PLACEHOLDER), "latch_ticks": (25, "[decision]"),
  "mm_tol16": (160, PLACEHOLDER), "mm_ticks": (25, PLACEHOLDER),
  # revision 2 item 11 (angle_tol): rate- and torque-dependent mismatch tolerance and a still-wheel latch gate.
  # Defaults reproduce revision 1 exactly: k = 0 adds nothing; latch_w_max 32767 never blocks (|0x406A| <= 32767).
  "mm_kw_q16": (0, "[decision] 0 = flat tolerance (revision 1)"),     # 1/16 deg per 0x406A unit, Q16
  "mm_kt_q16": (0, "[decision] 0 = no torque term (revision 1)"),     # 1/16 deg per 0xFFF8500C unit, Q16
  "latch_w_max": (32767, "[decision] 32767 = no still-wheel gate (revision 1)"),   # 0x406A units
  "ff_knee_q8": (328, "[WP4 9.1] 2 deg/s of shaped rate gives full friction feed-forward"),
  "spd_axis": ([0, 40, 80, 120, 160, 240], "[decision] 0/20/40/60/80/120 km/h"),
  "kpo_q16": ([32768] * N_SPD, PLACEHOLDER),
  "kff_q16": ([Q16] * N_SPD, PLACEHOLDER),
  "kpi_q16": ([3277] * N_SPD, PLACEHOLDER),
  "ki_q16": ([64] * N_SPD, PLACEHOLDER),
  "kp_pd_q16": ([6554] * N_SPD, PLACEHOLDER),
  "kd_pd_q16": ([3277] * N_SPD, PLACEHOLDER),
  # revision 2 tables
  "ks_q16": ([0] * N_SPD, "[decision] 0 = no stiffness feed-forward (revision 1 behaviour)"),  # output units per A
  "kf_d": ([0] * N_SPD, "[decision] 0 = no friction feed-forward (revision 1 behaviour)"),     # output units
  "i_max_q16": ([64 * Q16] * N_SPD, PLACEHOLDER),       # integrator authority per speed, output units << 16
}

TABLE_NAMES = ("kpo_q16", "kff_q16", "kpi_q16", "ki_q16", "kp_pd_q16", "kd_pd_q16", "ks_q16", "kf_d", "i_max_q16")
SCALAR_NAMES = tuple(k for k, (v, _) in CAL_DEFAULT.items() if not isinstance(v, list))
ROW_LEN = SPEED_MAX_RAW + 1

# validate_cal bounds [decision, REPORT.md section "Calibration rules"]
LAW_MIN_GAP = 3             # t1 - t0 and t3 - t2: with the shelf at 0, a gap of 2 gives a slope of exactly 2^31
RELEASE_BOUND_TICKS = 250   # time to zero after the law acts, <= 2/3 of the stock override's 375 ticks
CRC16_POLY, CRC16_INIT = 0x1021, 0xFFFF   # CRC-16/CCITT-FALSE for cal_id


def cal_layout():
  """[(name, kind, count, offset)] in block order."""
  out, off = [], 0
  for name, kind, n in ([("magic", "s32", 1), ("version", "s32", 1), ("length", "s32", 1), ("cal_id", "s32", 1)]
                        + [(s, "s32", 1) for s in SCALAR_NAMES]
                        + [("spd_axis", "s32", N_SPD), ("spd_recip_q16", "s32", N_SPD - 1)]
                        + [("law_s01_q16", "s32", 1), ("law_s23_q16", "s32", 1), ("ff_knee_recip_q24", "s32", 1)]
                        + [(t, "s32", N_SPD) for t in TABLE_NAMES]
                        + [("clamp_row", "u16", ROW_LEN), ("jump_row", "u16", ROW_LEN), ("rate_row", "u16", ROW_LEN),
                           ("sum_fix", "u16", 1)]):
    out.append((name, kind, n, off))
    off += n * (4 if kind == "s32" else 2)
  return out, off


CAL_LAYOUT, CAL_LENGTH = cal_layout()
CAL_OFFSETS = {name: (off, kind, n) for name, kind, n, off in CAL_LAYOUT}


def cal_values(overrides=None, tags=None):
  """Plain dict of calibration values (defaults + overrides), with generated rows. cal["_tags"] holds each value's
  tag: the default tag, replaced only by `tags` (a calibration source marking a value chosen). Overriding a value
  without a tag leaves it a placeholder."""
  cal = {k: (list(v) if isinstance(v, list) else v) for k, (v, _) in CAL_DEFAULT.items()}
  clamp, jump = gen_clamp_and_jump()
  cal["clamp_row"], cal["jump_row"] = clamp, jump
  cal["rate_row"] = gen_rate_row()
  for k, v in (overrides or {}).items():
    if k not in cal:
      raise KeyError(k)
    cal[k] = v
  t = {k: tag for k, (_, tag) in CAL_DEFAULT.items()}
  for k, tag in (tags or {}).items():
    if k not in t:
      raise KeyError(k)
    t[k] = tag
  cal["_tags"] = t
  return cal


def placeholders(cal=None):
  """Names whose tag is still PLACEHOLDER (by tag, whatever the value)."""
  cal = cal or cal_values()
  tags = cal.get("_tags") or {k: tag for k, (_, tag) in CAL_DEFAULT.items()}
  return [k for k in CAL_DEFAULT if tags[k] == PLACEHOLDER]


def pending_owner(cal):
  return [k for k in CAL_DEFAULT if PENDING_OWNER in (cal.get("_tags") or {}).get(k, "")]


def _tags(cal):
  return cal.get("_tags") or {k: tag for k, (_, tag) in CAL_DEFAULT.items()}


def open_values(cal):
  """Names whose tag starts with [open] (revision 2.1: these were accepted for a car before; now refused)."""
  return [k for k in CAL_DEFAULT if _tags(cal)[k].startswith(OPEN)]


def test_only(cal):
  return [k for k in CAL_DEFAULT if TEST_ONLY in _tags(cal)[k]]


def car_refusals(cal):
  """Everything that makes serialise_cal(for_car=True) refuse cal, by rule: [(rule, [names])], empty when accepted."""
  out = []
  for rule, names in (("placeholders not replaced", placeholders(cal)), ("owner confirmation pending", pending_owner(cal)),
                      ("open", open_values(cal)), ("test calibration", test_only(cal))):
    if names:
      out.append((rule, names))
  return out


def stock_limit(v_raw):
  """The stock slot-path limit at EPS speed v_raw (output units), as 0x35D14 interpolates ROM 0x5665A/0x5666C:
  constant below the first and above the last axis point, linear between. Rounding inside a segment is [inferred]
  (0x35D14 uses a Q16 slope table at 0xFFF85C00 built at init); the end values and the range are [read]."""
  v = max(-SPEED_MAX_RAW, min(SPEED_MAX_RAW, v_raw))
  ax, vals = STOCK_LIM_AXIS, STOCK_LIM_VALS
  if v < ax[0]:
    return vals[0]
  for i in range(len(ax) - 1):
    if v < ax[i + 1]:
      return vals[i] + (vals[i + 1] - vals[i]) * (v - ax[i]) // (ax[i + 1] - ax[i])
  return vals[-1]


def release_ticks_max(cal):
  """Ticks the release ramp needs from the largest reachable |slot| to 0, worst over every accepted G.
  The largest reachable pre-slot value is min(d_max, STOCK_TABLE_MAX) x global scale: D is saturated to the stock
  limit (never above the table maximum), and gain, taper and scale only shrink it. 0 when the release is instant."""
  rel = cal["rl_release_d"]
  if rel == 0:
    return 0
  x = (min(cal["d_max"], STOCK_TABLE_MAX) * cal["global_scale_q16"]) >> 16   # |x| <= d_lim x scale (rtz chain)
  worst = 0
  for g in range(max(1, cal["g_min"]), cal["g_max"] + 1):
    ginv = (1 << GINV_SHIFT) // g
    slot = min((x * ginv) >> SLOT_SHIFT, S16_SYM)
    rr = (rel * ginv + (1 << SLOT_SHIFT) - 1) >> SLOT_SHIFT     # rounded up, as the firmware does
    worst = max(worst, -(-slot // rr))
  return worst


def release_bound_ticks(cal):
  """Worst ticks from the law acting to a zero slot: the law needs max(latch_n, Q16/dn) ticks to bring the gain to 0
  (the output falls only at rl_d meanwhile), then the release ramp runs from at most the largest reachable slot."""
  dn = cal["law_dn_q16"]
  return max(cal["law_latch_n"], -(-Q16 // dn) if dn > 0 else 1 << 30) + release_ticks_max(cal)


GAIN_TABLES = ("kpo_q16", "kff_q16", "kpi_q16", "ki_q16", "kp_pd_q16", "kd_pd_q16", "ks_q16", "kf_d", "i_max_q16")


def validate_cal(cal):
  """Safety invariants a calibration must meet before it is serialised. Raises ValueError."""
  for name in SCALAR_NAMES:
    v = cal[name]
    if isinstance(v, bool) or not isinstance(v, int):
      raise ValueError(f"{name} must be an integer scalar")
  for name in TABLE_NAMES + ("spd_axis",):
    v = cal[name]
    if not isinstance(v, list) or len(v) != N_SPD or not all(isinstance(x, int) and not isinstance(x, bool) for x in v):
      raise ValueError(f"{name} must be a list of {N_SPD} integers")
  for name in GAIN_TABLES:
    if min(cal[name]) < 0:
      raise ValueError(f"{name} must not be negative (a negative gain is a sign error)")
  ax = cal["spd_axis"]
  if any(b <= a for a, b in zip(ax, ax[1:])) or ax[0] != 0 or ax[-1] > SPEED_MAX_RAW:
    raise ValueError("spd_axis must start at 0 and increase")
  if not (cal["law_t0"] < cal["law_t1"] <= cal["law_t2"] < cal["law_t3"]):
    raise ValueError("law breakpoints must increase")
  if cal["law_t1"] - cal["law_t0"] < LAW_MIN_GAP or cal["law_t3"] - cal["law_t2"] < LAW_MIN_GAP:
    raise ValueError(f"law_t1 - law_t0 and law_t3 - law_t2 must be >= {LAW_MIN_GAP} (slopes must fit s32)")
  if not (0 <= cal["law_floor_q16"] <= cal["law_shelf_q16"] <= Q16):
    raise ValueError("law gains out of order")
  for k, v in law_slopes(cal).items():
    if not 0 <= v <= 0x7FFFFFFF:
      raise ValueError(f"{k} out of s32")
  if not (0 < cal["law_dn_q16"] <= Q16 and 0 < cal["law_up_q16"] <= Q16):
    raise ValueError("law_dn / law_up")
  # The law must zero the loop before the stock override (LPF |T| > 768 opposing for 375 ticks) can fire:
  if cal["law_hi"] > STOCK_OVR_THRESH or cal["law_t3"] > STOCK_OVR_THRESH or cal["law_floor_q16"] != 0:
    raise ValueError("law_hi and law_t3 must be <= 768 and the floor 0 (stock override backstop)")
  if cal["law_latch_n"] >= STOCK_OVR_TICKS // 4:
    raise ValueError("latch must come well before the stock override")
  if not (0 < cal["global_scale_q16"] <= Q16):
    raise ValueError("global scale")
  if cal["d_max"] > STOCK_OUT_CLAMP or cal["d_max"] <= 0:
    raise ValueError("d_max must not exceed the stock clamp")
  if not (1 <= cal["g_min"] <= cal["g_max"] <= 32767):
    raise ValueError("g_min / g_max")
  if cal["g_min"] * 32 < cal["d_max"]:
    raise ValueError("g_min too small: slot of d_max would not fit s16")
  if cal["rl_d"] <= 0:
    raise ValueError("rl_d must be > 0")
  if cal["rl_release_d"] < 0:
    raise ValueError("rl_release_d")
  if release_bound_ticks(cal) > RELEASE_BOUND_TICKS:
    raise ValueError(f"release: law {release_bound_ticks(cal) - release_ticks_max(cal)} + ramp "
                     f"{release_ticks_max(cal)} ticks > {RELEASE_BOUND_TICKS} (stock override fires at 375)")
  if max(cal["i_max_q16"]) > cal["d_max"] << 16:
    raise ValueError("i_max above d_max")
  if max(cal["kf_d"]) > cal["d_max"]:
    raise ValueError("kf above d_max")
  if not 1 <= cal["ff_knee_q8"] <= Q16:
    raise ValueError("ff_knee_q8")
  if not (0 <= cal["mm_kw_q16"] <= Q16 and 0 <= cal["mm_kt_q16"] <= Q16):
    raise ValueError("mm_kw_q16 / mm_kt_q16 must be in 0..Q16 (keeps the tolerance products inside s32)")
  if not (0 <= cal["latch_w_max"] <= 32767 and cal["mm_ticks"] >= 1 and cal["latch_ticks"] >= 1
          and cal["mm_tol16"] >= 0 and cal["latch_tol16"] >= 0):
    raise ValueError("latch / mismatch scalars")
  if cal["auth_step_q16"] <= 0 or cal["stale_ticks"] < 2 or cal["stale_ticks"] > 250:
    raise ValueError("auth/stale")
  if cal["cap_a"] > cal["lock_a"]:
    raise ValueError("cap beyond lock")
  if len(cal["clamp_row"]) != ROW_LEN or len(cal["jump_row"]) != ROW_LEN or len(cal["rate_row"]) != ROW_LEN:
    raise ValueError("rows")
  # revision 2.2 item 3 (control 14 proposal 1; Honda: hard requirement): shaper bounds
  if not 0 < cal["shaper_acc_max_q8"] <= ACC_CAP_Q8:
    raise ValueError(f"shaper_acc_max_q8 must be in 1..{ACC_CAP_Q8} (1250 deg/s^2)")
  if not 0 < cal["shaper_rate_max_q8"] <= RATE_CAP_Q8:
    raise ValueError(f"shaper_rate_max_q8 must be in 1..{RATE_CAP_Q8} (250 deg/s)")
  if min(cal["rate_row"]) <= 0 or max(cal["rate_row"]) > RATE_CAP_Q8:
    raise ValueError(f"rate_row must be in 1..{RATE_CAP_Q8} (250 deg/s)")
  if max(cal["clamp_row"]) * A_PER_TGT > cal["cap_a"]:
    raise ValueError("clamp row beyond cap")


def law_slopes(cal):
  """Per-segment slopes of GT(T), Q16 per torque unit, so the firmware never divides."""
  sh, fl = cal["law_shelf_q16"], cal["law_floor_q16"]
  return {"law_s01_q16": ((Q16 - sh) << 16) // (cal["law_t1"] - cal["law_t0"]),
          "law_s23_q16": ((sh - fl) << 16) // (cal["law_t3"] - cal["law_t2"])}


def crc16(data):
  c = CRC16_INIT
  for b in data:
    c ^= b << 8
    for _ in range(8):
      c = ((c << 1) ^ CRC16_POLY) & 0xFFFF if c & 0x8000 else (c << 1) & 0xFFFF
  return c


def serialise_cal(cal=None, for_car=False):
  """Big-endian calibration block. for_car=True refuses any value still tagged PLACEHOLDER, owner-pending, [open]
  (tag starts with it) or [test only] (car_refusals).
  cal_id = CRC-16/CCITT-FALSE of the block with cal_id and sum_fix zero; then sum_fix makes the u16 sum 0."""
  cal = cal or cal_values()
  validate_cal(cal)
  if for_car:
    bad = car_refusals(cal)
    if bad:
      raise ValueError("; ".join(f"{rule}: {', '.join(names)}" for rule, names in bad))
  ax = cal["spd_axis"]
  vals = dict(cal, magic=CAL_MAGIC, version=CAL_VERSION, length=CAL_LENGTH, cal_id=0,
              spd_recip_q16=[Q16 // (b - a) for a, b in zip(ax, ax[1:])],
              ff_knee_recip_q24=(1 << 24) // cal["ff_knee_q8"], **law_slopes(cal))
  buf = bytearray()
  for name, kind, n, off in CAL_LAYOUT:
    assert len(buf) == off
    if name == "sum_fix":
      buf += b"\0\0"
      continue
    v = vals[name]
    seq = v if isinstance(v, list) else [v]
    assert len(seq) == n, name
    for x in seq:
      if kind == "s32":
        if not -(1 << 31) <= x < (1 << 31):
          raise ValueError(f"{name} out of s32")
        buf += struct.pack(">i", x)
      else:
        if not 0 <= x <= 0xFFFF:
          raise ValueError(f"{name} out of u16")
        buf += struct.pack(">H", x)
  assert len(buf) == CAL_LENGTH
  cid = crc16(bytes(buf))
  struct.pack_into(">i", buf, CAL_OFFSETS["cal_id"][0], cid)
  s = sum(struct.unpack(f">{(len(buf) - 2) // 2}H", bytes(buf[:-2]))) & 0xFFFF
  struct.pack_into(">H", buf, CAL_LENGTH - 2, (-s) & 0xFFFF)
  return bytes(buf)


def cal_id_of(blob):
  """Recompute the cal_id of a block (what the builder stored), for tests and the receiver."""
  b = bytearray(blob[:CAL_LENGTH])
  struct.pack_into(">i", b, CAL_OFFSETS["cal_id"][0], 0)
  struct.pack_into(">H", b, CAL_LENGTH - 2, 0)
  return crc16(bytes(b))


def emit_tables():
  """Human-readable dump: python3 -I consts.py"""
  cal = cal_values()
  print(f"slip_factor {SLIP_FACTOR!r}  K1 {SHAPER_K1}  K2 {SHAPER_K2}  RATE_A2W_Q8 {RATE_A2W_Q8}")
  print(f"cal length {CAL_LENGTH} bytes at 0x{CAL_ADDR:X}; placeholders: {', '.join(placeholders(cal))}")
  print("stock limit (units) at 0/10/20/30/40/50/60 km/h:", [stock_limit(r) for r in (0, 20, 40, 60, 80, 100, 120)])
  for r in (0, 20, 40, 60, 80, 100, 120, 160, 200, 240, 300, 400, 600):
    print(f"  v_raw {r:3d} ({r / 2:5.1f} km/h): clamp {cal['clamp_row'][r] / 10:6.1f} deg, "
          f"jump {cal['jump_row'][r] / A_PER_DEG:6.3f} deg/tick, rate {cal['rate_row'][r] * 1.5625 / Q8:6.1f} deg/s, "
          f"panda {panda_angle_limits(r * 0.5 / 3.6)}")
  print(panda_row()["c"])


if __name__ == "__main__":
  emit_tables()
