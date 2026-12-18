"""WP3: every constant of the KSD5 angle cave, revision 2.7 TRIAL (wire protocol M1, telemetry layout 4, calibration
v9; ERRATA "Revision 2.7 TRIAL"). Derived from revision 2.6.4 (layout 4, calibration v8), which tests/rev264compat.py
restores.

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
# Source (revision 2.3, 2.2 erratum E1): the EPS speed buffer 0xFFF8ABE4..7 holds bytes 0-3 of the last 0x202
#   ENGINE_DATA frame; byte 1 bits 1:0 are the status 0xFFF8A152 and bytes 2-3 the raw speed 0xFFF8A05E (0.01 km/h),
#   the same 16-bit field panda's angle mode reads [emulated: 279 12498/0, cx5_0 9994/5, 29a 14499/0 frames matched;
#   read rx 0x22602 -> 0x3D1A2 / 0x3D1D0, firmware REPORT 2.2 sections 1 and 6].
# Revision 2.2: the speed writer 0x23C2E (called from 0x22CC4, which the main task 0x3C37C calls [read]) [read]:
#   0xFFF8A05E (raw, 0.01 km/h) x 0x51F >> 16, clamped 0..600 -> 0xFFF8A138 and the slew target 0xFFF8A13A while
#   the speed status 0xFFF8A152 == 3; otherwise 0xFFF8A138 holds, 0xFFF8A13A holds for 250 calls (counter 0xFFF8AD4C)
#   and then becomes 200; bit 22 of 0xFFF8A14C forces 0xFFF8A13A = 200 at once. 0xFFF8A13E follows 0xFFF8A13A
#   through a Q15 slew (0xFFF8AD48): up 0x11EB / 2^15 = 0.140 raw per call, down 0x23D7 / 2^15 = 0.280 raw per call,
#   bypassed (0xFFF8A13E = 0xFFF8A13A) when bit 0 of byte 1 of the struct 0x34924 returns (0xFFF8A878) is set.
#   0xFFF8A168 = 1 whenever the supply window flag 0xFFF8A1A0 is 0 (set by 0x22CD4 iff 0x900 <= w <= 0x1000, [inferred]
#   9-16 V at 1/256 V), the status is not 3, or bit 22 is set; else 0. Its only writer is 0x23C2E. It has no
#   direct-reference reader, but stock reads it through base 0xFFF8A166 + 2 at 0x2B7D2, 0x2E1C6 and 0x4B792
#   [emulated census; erratum E3]; the cave only reads it.
#   Latency (erratum E4): 0x202 SILENCE sets it only through the bit-22 timeout, about 1.0 s after the last frame
#   [emulated]; until then the speed is held and the cave steers on it, as stock steers its own torque on it.
#   Substitute (E5): at the 250-call substitute stock itself leaves LK state 6 for 7, so SUBST with steering lasts about
#   one called tick before STOCK_INHIBIT [emulated]. Meaning (E6): 0 means "no reason to distrust the speed this tick",
#   NOT "a speed frame was received": it reads 0 from 0.22 s after reset, before the first 0x202 [emulated].
SPEED_TARGET = 0xFFF8A13A   # s16 the slew target: the speed before the slew, 200 while substituted [read]
SPEED_BAD = 0xFFF8A168      # u8 1 = speed not trusted this tick (status, substitute, or supply window) [read writer]
# Revision 2.4: the main loop's own tick words, the cave's call-gap detector [read FUN_3c54a 0x3C54A-0x3C5EC, the last
# call of the main loop 0x3C37C, main-loop context, interrupts unmasked]. Only resolved writers are listed; a write
# through a computed pointer is not excluded by the listing [open, the same limit as the reviewer's I1 addendum].
TICK_T0 = 0xFFF8B110        # u16 TCNT_1 (0xFFFF8386, MTU ch1, 80 MHz / 64 = 1.25 MHz, 0.8 us per count, free running,
                            # wraps every 65536 counts = 52.4 ms) as read when the previous tick's wait ended, i.e. the
                            # start of the current main tick; written once per main tick at 0x3C5EC (delay slot of the
                            # jmp to 0x5CA2C) [read]. Successive values differ by the tick length, >= 5000 counts: the
                            # wait loop 0x3C5D8 exits only when (u16)(TCNT_1 - last) >= 0x1388, and the stored value is
                            # read after that [read 0x3C5D4-0x3C5EC]
TICK_C50 = 0xFFF8B112       # u16 the 200 ms rate counter: 0x31 (49) on reload, else -1, once per main tick, before
                            # the wait (0x3C54C-0x3C568) [read]; so 49, 48, ..., 0, 49, ... (period 50 ticks); 0 at boot
                            # (RAM march clears it) [read 0x5D134 per red-team diag_prefill; emulated]
CRC_PTR_B = 0xFFF84DA4      # u32 background CRC-32 block B pointer: +32 bytes per main-loop pass (written byte by byte
                            # at 0x5C340 inside the pass, so +32 from one pass to the next), 0x10000 .. 0x1FFE0, then
                            # back to 0x10000 (0x5C402); called unconditionally from 0x11CB0 at 0x11D74, main-loop
                            # context; 0x10000 at init (0x3E4D4) [read and executed by verify/stock_skip; write census
                            # out/writers_seg279.txt checked here]. A pass counter of period 2047 or 2048 [open: which
                            # one; the cave accepts a wrap to 0x10000 from either of the last two values]
CRC_B_LO = 0x10000
CRC_B_STEP = 32
CRC_B_HI = 0x1FFE0
CRC_B_PERIOD = (CRC_B_HI - CRC_B_LO) // CRC_B_STEP + 1     # harness model: 2048
TICK_CNT = 5000             # TCNT_1 counts per nominal main tick (4 ms) [read 0x3C5D4]
TICK_C50_PERIOD = 50
CALL_DT_MAX = 10000         # [decision rev 2.4] a call more than 8 ms (2 nominal ticks) after the previous call's tick
                            # start is a call gap (a main-loop overrun the controller's per-tick constants were not made
                            # for: stress runs at 205-215 % load called the cave every 22-29 ms)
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
# the mailbox. Revision 2.5.4 (hand-back): a 0x6B2 refused while its pending halfword still reads 2 (the previous
# 0x6B2 is still in its mailbox) and whose counter is not 0 gives its counter and page back and skips this tick's
# 0x6B3, so the wire counter stays continuous; every other refusal changes no cave state and the receiver sees a
# counter jump (2.1 to 2.5.3: no refusal changed cave state).
# Mailboxes 0x35/0x36 are dedicated to these two handles; their stock sender is gated off (0xFFF8A87E bit 1,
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
# Round 4: stock's own exit counter, u16 at flag + 2 (the filtered |T| is the s16 at flag + 4) [read: FUN_0004ad8a,
# decompile eps_resolved.c: counts +1 per tick, saturating at ROM 0x5643E = 375, while LK_STATE is 4, 5 or 6, DRIVER_T
# and 0xFFF85012 are strictly opposite and the filtered |T| > ROM 0x5643C = 768; written 0 on every other tick].
# Written only by that function, which lkas_step runs through its state machine 0x4A860 on EVERY tick, before the
# output path that holds the cave's hook: the cave reads this tick's count. The cave only reads it.
STOCK_OVR_FLAG = 0xFFF85C74
STOCK_OVR_CNT = 0xFFF85C76
STOCK_OVR_OPP = 0xFFF85012  # s16: sat((STOCK_LKAS_OUT << 10) / G, 0x1980), set at the top of lkas_step from the previous tick's output [read]
STOCK_OUT_CLAMP = 0x8A0     # final clamp in lkas_output [read]

# ---------------------------------------------------------------------------------------------------------------------
# Hook and cave (WP7 builds these; listed so every tool reads them from one place)
HOOK_LITERAL = 0x490CC      # = 0x0004A43A in stock [read]
LKAS_OUTPUT = 0x4A43A       # [read]
CAVE_START = 0x4BB00        # never place anything at 0x4BAB1 (init-data end word 0x43888) [read]
CAVE_END = 0x4FFFF
# Revision 2.3: the block grew past 0x4F000 + 4096 (2.2 ended 20 bytes before 0x50000), so it moves down to 0x4E000
# [decision]. The cave code ends at 0x4D38B in BUILD 0x04 (firmware REPORT 2.2 section 0): 3188 bytes of code headroom
# below 0x4E000; the block (CAL_LENGTH) leaves 0x50000 - 0x4E000 - CAL_LENGTH bytes above it (CAL_HEADROOM).
# The stock word at 0x42FEC = 0x0004F000 (record table, a u16 pair; builder PINNED_WORDS) equalled the 2.2 block
# start by coincidence. At 0x4E000 that value names a byte INSIDE the block (offset 0x1000, in rate_row), no longer its
# start; it is still pinned by value and is never a reference [read builder build_m1.py 3.2].
# Revision 2.5 (firmware REPORT_24_partial: the BUILD 0x06 cave is 8772 bytes, 0x4BB00..0x4DD43, 700 bytes below
# 0x4E000; 2.5 adds the seed routine, the split range check and the cal-invalid guards): the block moves UP to 0x4EC00,
# 0x4EC00..0x4FC1F (4128 bytes), 992 bytes free above it to 0x50000 for calibration growth, and 3772 bytes of code
# headroom above the BUILD 0x06 end (2.5 additions estimated 0.8 KB, 1.6 KB at the 2x the 2.4 estimate missed by: at
# least 2.1 KB left) [decision]. 0x4F000 (the pinned stock VALUE at 0x42FEC) is now offset 0x400 inside the block (a
# clamp_row byte): still pinned by value, still not a reference. 0x4F000 itself is refused (4.7: a v6 block would end
# at 0x50020). 1 KB aligned, so a calibration-only reflash could erase from a sector-aligned start [open: the
# flasher's sector size]. The start-up ROM sum range 0xC000-0x5FF7F covers it (recomputed, STOCK_BYTES_CHANGED).
CAL_ADDR_264 = 0x4EC00      # revision 2.5 .. 2.6.4
# Revision 2.7 (CAVESPACE_REPORT A0): the block moves up into the erased tail of the same erase block. The v9 block
# is 4132 bytes; CAL_RESERVE bytes stay free above it for calibration growth [proposal: 132 = 33 words, owner to fix].
# As built (round 3, 2026-12-10: engage-blend table, hands and H words, no yield words) the block is 4136 bytes (round 4: law_stock_n):
# 0x50000 - 4136 - 132 = 0x4EF54, the code window 0x4BB00..0x4EF53 is 13396 bytes (2.6.4: 12544). gen_consts.py asserts
# CAL_ADDR + CAL_LENGTH + CAL_RESERVE == 0x50000.
CAL_RESERVE = 0                       # revision 2.8: the block grew 80 bytes and moved up 52 (code window +52): 132 - 80 - 52; no growth room left
CAL_ADDR_27 = 0x4F00C                 # revision 2.8 round 3 (2.8: 0x4EFB8, 2.7: 0x4EF54): 0x50000 - 4084; code window 0x4BB00..0x4F00B, 13580 bytes
CAL_ADDR = CAL_ADDR_27                # calibration block, 4-aligned, inside the cave [proposal rev 2.7; 2.5-2.6.4: 0x4EC00]
CAL_ADDR_24 = 0x4E000
CODE_END_BUILD6 = 0x4DD44   # BUILD 0x06 cave end, exclusive [emulated, firmware REPORT_24_partial]
STATE_BASE = 0xFFF85D00     # cave RAM block, no literal or decoded reference in the image [read]
STATE_SIZE = 0x200          # revision 2.5: 0xFFF85D00-0xFFF85EFF, the main cave's block (2.4: 0x300, the whole window).
                            # 0xFFF85F00-0xFFF85FFF holds the engage-seed routine's own block (SEED_BASE), so the
                            # main cave's magic init can never touch it. The CCP kernel uses 0xFFF86000+ [read]
STATE_MAGIC = 0x414E4731    # 'ANG1'

# Software ID: change only the immediate of `mov #0x2d,r2` at 0x37ED6 (byte 0x37ED7, 0x2D -> 0x2B). That one
# register feeds positions 4, 10 and 12 of F188, so the string becomes "KSD5+3210X+C+00". F111-F113 (0x37E38, '-' in r6)
# and the three "G0H7480A" copies stay stock. [read 0x37ED0-0x37F1E]
SWID_PATCH_ADDR = 0x37ED7
SWID_STOCK_BYTE = 0x2D
SWID_PATCH_BYTE = 0x2B
SWID_F188 = b"KSD5+3210X+C+00"
BUILD_ID = 0x14             # 0x14 rev 3.2 (V5.2: the fast feedback frame goes out on ADDR_FB_FAST_32 (0x219), below every frame a radar-race hold or its backlog keeps back, instead of 0x6B2; one stock ID-table halfword changed, no law, layout, state or calibration change). 0x13 rev 3.1 (V5.1: the integrator unwinds fast against an opposing error and is cut to I_ZC when the reference crosses zero; the whole feed-forward clamped to min(A(v), dlim of the tick); the self-check's wrong-push rule judged against the feed-forward, and its hold while the slew limiter unwinds the output toward r; layout 5, state and block layout as 3.0). 0x12 rev 3.0 (V5: stall term filling the gap to dlim, reference hold at the limit, AT_LIMIT in byte 1 bit 3, latch on the SAS mean; layout 5). 0x11 rev 2.9 (tester drives: stall table from real cars; hand-over: assist judged on the target too, release on an assisting hand, fast fall while H cuts or the output opposes an assisting hand, reference not pinned while latched). 0x10 rev 2.8 TRIAL round 4 (review: TRACK_FAULT trip counter, scaled hand drain, drift check, cross rules ton_lt_hlo / auth_at_limit / spd_axis_fixed). 0x0F rev 2.8 TRIAL round 3 (group-a space cuts: options at identity, HANDS latched-only, TBAR page dropped, SEEDS in LAW byte 5; cal v11). 0x0E rev 2.8 TRIAL (tracking self-check TRACK_FAULT 15, assisting hand, MOTOR byte 6 bits 5-6; cal v10). 0x0D rev 2.7 TRIAL (opposing-hand gain H, bounded hand-over latch, hands-on level, engage blend, stock-rate slew; layout 4, cal v9). Code build: 0x01 rev 1, 0x02 rev 2, 0x03 rev 2.1, 0x04 rev 2.2, 0x05 rev 2.3, 0x06 rev 2.4,
                            # 0x07 rev 2.5 (engage seed routine, permit words, seed count on page TBAR byte 6),
                            # 0x08 rev 2.5.1 (state check and before-use steering words gated on mode_class, armed or
                            # steering at entry; stock mode never armed or steering), 0x09 rev 2.5.2 (cross-field
                            # calibration rules in cal_ok at init; the scrub's word checks decoded once per row),
                            # 0x0A rev 2.5.3 (lock_a <= 490 deg, cap_a and taper_zero_a <= 480 deg in the range table),
                            # 0x0B rev 2.5.4 (a 0x6B2 refused as busy hands its counter and page back),
                            # 0x0C rev 2.6.0 (R8 inner loop: w_op filter, directional saturation freeze, integrator
                            # error saturation, |I| <= min(i_max, dlim); the PD branch removed). 12 belongs to 2.6.0;
                            # the drive2 tx_silence heartbeat trial must take another number. Revision 2.6.1 (the kv
                            # target-rate feed-forward) keeps 0x0C: it has never left the bench, and CAL_VERSION 8
                            # tells a 2.6.1 block from a 2.6.0 one (each cave refuses the other's blocks). Revision
                            # 2.6.2 (the finite w_op filter, control/wopf_2026-12-08, and the kv term in the
                            # ffcap_le_auth cross rule) keeps 0x0C too: 2.6.1 never left the bench, so the build-12
                            # profile means 2.6.2 from here on. Revision 2.6.3 (the feed-forward clamped to +-A(v),
                            # FF_CLAMP_AUTH below) keeps 0x0C and CAL_VERSION 8 (same block); 2.6.2 never left the
                            # bench, so the build-12 profile means 2.6.3 from here on.
LAYOUT_VERSION = 5          # revision 3.0: 0x6B3 byte 1 bit 3 is AT_LIMIT (was AUTH_CLIP, 0 since 2.8). Revision 2.7 keeps 4 (interface contract): versus 2.6.4, page LAW byte 5 bits 6:0 read 0 (was GL >> 9),
                            # byte 4 AUTH includes the law gains, page MOTOR byte 6 bits 4:1 carry HANDS / DRV_OPPOSE / DRV_SIGN (were 0);
                            # the receiver decodes by the (BUILD, CAL_ID) pair. 0x6B2/0x6B3 layout version, 0x6B3 byte 0 high nibble (3: page SPEED, rev 2.2; 4: AUTH_CLIP
                            # in byte 1 bit 3, SHAPER_CLAMP moved to page MOTOR byte 6 bit 0, rev 2.3)

# ---------------------------------------------------------------------------------------------------------------------
# Wire protocol M1 (protocol_m1.md)
ADDR_LKAS = 0x243
# Revision 3.2 (V5.2): the fast feedback frame's ID. 3.1 and earlier sent it on 0x6B2, the stock ID-table entry of
# handle 2 (TX_ID_TABLE), the lowest-priority ID on bus 0: the panda's radar-race holds (extended frames with base ID
# 0x21A, ~4-5 ms per 20 ms) and the backlog that drains after each one kept it off the bus for 40-50 ms (drive
# 00000200). 0x219 is a standard ID below 0x21A, so it wins arbitration over every hold frame (a standard frame also
# beats an extended frame with the same base) and over the post-hold backlog; it is the highest such ID no supported
# Mazda uses on bus 0 or 2 (ERRATA "Revision 3.2" N1). can_transmit writes a handle's ID from the ROM table into its
# mailbox on every send, so the move is one table halfword (STOCK_BYTES_CHANGED). 0x6B3 stays (N2).
ADDR_FB_FAST_31 = 0x6B2     # revision 3.1 and earlier, and the stock table's entry for handle 2
ADDR_FB_FAST_32 = 0x219     # revision 3.2
ADDR_FB_FAST = ADDR_FB_FAST_32   # every 3rd cave tick in angle mode (the cave's ID; fb_fast_addr() is the spec's, REV32-gated)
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
# 0x6B3 byte 1 low 5 bits (id_flags bits 0-4). Revision 2.3: bit 3 is AUTH_CLIP (D saturated by the authority table
# A(v), strictly below min(d_max, stock limit)); SHAPER_CLAMP keeps id_flags bit 5, which is not in byte 1: it is sent in
# page MOTOR byte 6 bit 0 (byte 1 had no free bit; SHAPER_CLAMP is diagnostic only, no receiver acts on it).
ID_D_SAT, ID_RL_ACTIVE, ID_STOCK_CLIP, ID_AUTH_CLIP, ID_TGT_CLAMP = 1, 2, 4, 8, 16
ID_SHAPER_CLAMP = 32
ID_BYTE1_MASK = 0x1F
# Revision 3.0 (layout 5): byte 1 bit 3 is AT_LIMIT (AUTH_CLIP has been 0 since 2.8 round 3): D saturated outward, or
# the stall term S active (stage_loop)
ID_AT_LIMIT = ID_AUTH_CLIP

# ---------------------------------------------------------------------------------------------------------------------
# Revision 3.0 (V5, 2026-12-13; v5_2026-12-13/PLAN.md section 1a). Code constants, not calibration words: the
# calibration block, its CAL_ID and every limit stay those of cal_target_r9b.
REV30 = True                # tests switch it off to run the 2.9 law on the same state layout
# Revision 3.1 (V5.1, 2026-12-14; first V5 drive 000001ce: TRACK_FAULT after an assisted curve, v51_2026-12-14/dropout).
# Code only: no state word, no calibration word, no layout change (ERRATA "Revision 3.1" Q1-Q3). The two table changes
# that go with it are a calibration, cal_sources cal_target_r9c.
REV31 = True                # tests switch it off to run the 3.0 law on the same state layout; needs REV30
# Revision 3.2 (V5.2, 2026-12-17; drive 00000200 on 3b6c53852: 0x6B2 kept off the bus 40-50 ms by the panda's
# radar-race holds and their backlog, the panda's feedback window closed and it refused DRIVE frames). Wire ID only
# (ERRATA "Revision 3.2" N1-N3): the fast frame goes out on ADDR_FB_FAST_32 instead of 0x6B2, so its checksum (which
# covers both address bytes) changes with it. No law, state, wire layout or calibration change.
REV32 = True                # tests switch it off to run 3.1 (0x6B2) on the same code


def fb_fast_addr():
  """The fast feedback frame's ID as the spec sends it: ADDR_FB_FAST_32 under revision 3.2, else 0x6B2."""
  return ADDR_FB_FAST_32 if REV32 else ADDR_FB_FAST_31


# Revision 3.2 P1 (ERRATA "Revision 3.2" N6-N9; v51_highspeed_review_2026-12-17 REPORT section 6 P1; owner sign-off
# 2026-12-17): the speed-gated THETA trim. The reference latch stores column twist and lash as a per-ignition offset
# between 0x082 and THETA (-0.71 to +0.85 deg on 19 drives) that rides the car off lane centre at speed. On quiet ticks at
# speed the trim learns SAS - THETA; the law steers by theta_law = theta + k(v) x trim, k 0 at and below 40 km/h. The
# latch, the mismatch and drift monitors and the engage gate keep raw theta. Code constants, not calibration words
# (CAL_ID 0xFA90 unchanged). New state words trim_q16, trim_app, trim_learn; page TRIM (id 4) on 0x6B3.
REV32_TRIM = True           # tests switch it off to run 3.2 without the trim (V5.2 as first drafted); needs REV32
TRIM_V_LEARN = 110          # learn at >= 55 km/h (v_raw, 0.5 km/h)
TRIM_W = 16                 # |MOTOR_W| <= 16 x 0.1245 = 2.0 deg/s: the wheel still (the snapshot has no SAS rate; 0x082
                            # comes at 67 Hz in 1/16 deg, too coarse for 2 deg/s at 250 Hz)
TRIM_T = 77                 # |DRIVER_T| <= 77 = 3.0 counts of 0x240 (25.6 per count): no hand
TRIM_SLOT = 300             # |slot_consumed| <= 300: no large output (a straight)
TRIM_K_TAU = 26             # Q16 gain per quiet tick: tau = 65536 / 26 = 2521 ticks = 10.08 s
TRIM_SLEW = 210             # at most 210 / 2^16 sixteenths a tick: 0.0501 deg/s
TRIM_MAX = 16 << 16         # |trim| <= 1.0 deg (Q16 sixteenths), below latch_tol16's 1.5 deg
TRIM_V0 = 80                # applied from 40 km/h (k = 0 at and below)
TRIM_K_RECIP = 1093         # k_q15 = sat((v_raw - TRIM_V0) x 1093, 0, 2^15): full (1.0) from 55 km/h (v_raw 110)
TRIM_Q15 = 1 << 15


def trim_on():
  """Revision 3.2 P1 is live: the 3.2 law (REV32) with the trim (REV32_TRIM), on the 2.8+ layout."""
  return REV27_LAW and REV30 and REV31 and REV32 and REV32_TRIM
# the integrator rules of 3.1 (ERRATA Q6; 2026-12-15, the 0.6 road-stiffness plant: one curve's integrator carried into
# the mirrored curve with the wrong sign)
I_FAST = 4                  # the integrator unwinds 4 times as fast while it opposes an error above I_FAST_E_A
I_FAST_E_A = 320            # 2 deg (A = 1/160 deg)
I_ZC = 100                  # |I| <= 100 output units when the shaped reference crosses zero faster than v_freeze
STALL_W = 80                # |w_op| <= 80 x 0.1245 = 10 deg/s: the wheel counts as stalled
STALL_E_A = 800             # |e| >= 5 deg (A = 1/160 deg): no stall term at small errors
STALL_STEP = 8              # S grows by 8 output units a tick in a stall (a 600-unit gap in 0.3 s)
STALL_DECAY = 32            # and falls by 32 a tick out of one
STALL_LEAD = 8              # revision 3.0 predictive release: start S's release this many times early
LATCH_AVG_SHIFT = 4         # the latch averages SAS - theta over the first 2^4 agreeing ticks
LATCH_AVG_N = 1 << LATCH_AVG_SHIFT
PAGE_IDENT, PAGE_LAW, PAGE_LOOP, PAGE_MOTOR, PAGE_TBAR, PAGE_SPEED = 0, 1, 2, 3, 4, 5
PAGE_LAST = PAGE_SPEED
# Revision 3.2 P1: page 4 is TRIM (layout 5 has not sent TBAR since 2.8 round 3; the ID is free and inside every receiver's
# page range). Bytes 4-5 TRIM s16 (1/4096 deg, |.| <= 4096), byte 6 bit 0 LEARN (this tick was a quiet tick).
PAGE_TRIM = PAGE_TBAR
# Layout 3 (revision 2.2): SPEED takes the second TBAR slot, so TBAR goes from every 4th to every 8th 0x6B3 (48 -> 96 ms)
# revision 2.8 round 3: TBAR dropped (it duplicated LAW DRIVER and 0x240), LAW twice per cycle (2.6.4: _ID_264)
PAGE_SEQ = (PAGE_LOOP, PAGE_MOTOR, PAGE_LAW, PAGE_LOOP, PAGE_MOTOR, PAGE_LAW, PAGE_SPEED, PAGE_IDENT)
PAGE_SEQ_31 = PAGE_SEQ
# revision 3.2 P1: TRIM takes the second LOOP slot (LOOP every 96 ms, as SPEED and IDENT; MOTOR and LAW keep 48 ms)
PAGE_SEQ_32 = (PAGE_LOOP, PAGE_MOTOR, PAGE_LAW, PAGE_TRIM, PAGE_MOTOR, PAGE_LAW, PAGE_SPEED, PAGE_IDENT)


def page_seq():
  """The 0x6B3 page cycle: PAGE_SEQ_32 while the trim is live (trim_on), else PAGE_SEQ (3.1's, or a compat run's)."""
  return PAGE_SEQ_32 if (trim_on() and PAGE_SEQ == PAGE_SEQ_31) else PAGE_SEQ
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
R_CALL_GAP = 12             # revision 2.4: a call gap the cave did not predict, detected from the stock tick words;
                            # handled as a predicted gap (stock mode, disarmed, slot from 0, telemetry restart); not latched
R_STATE_FAULT = 13          # revision 2.4: a state word outside its invariant (slot, authority, law gain, integrator,
                            # reference, rate): slot 0 at once, magic cleared so the next tick re-initialises the block
R_SLEW = 14                 # revision 2.6.4: the slew monitor refused a slot value (step above the stock rate, see
                            # RL_D_MAX); latched like 3/4/5/9, the slot falls toward 0 with the release ramp
R_TRACK_FAULT = 15          # revision 2.8: the EPS judged that the wheel does not follow its reference for a reason it
                            # cannot explain (track_check); latched like 3/4/5/9/14, the slot on the release ramp
REASON_NAMES = {0: "STEERING", 1: "NO_REQUEST", 2: "MODE_SWITCH_PENDING", 3: "PROTOCOL", 4: "JUMP", 5: "STALE",
                6: "ANGLE_INVALID", 7: "AUTHORITY_ZERO", 8: "STOCK_INHIBIT", 9: "ANGLE_MISMATCH", 10: "CAL_INVALID",
                11: "SPEED_INVALID", 12: "CALL_GAP", 13: "STATE_FAULT", 14: "SLEW", 15: "TRACK_FAULT"}
LATCHED_FAULTS = (R_PROTOCOL, R_JUMP, R_STALE, R_ANGLE_MISMATCH, R_SLEW, R_TRACK_FAULT)
# R_STATE_FAULT is not in the list: it does not latch in `fault`, it re-initialises the whole state block (stage_magic),
# which leaves the cave disarmed, so the clear rule is the same (a fresh STANDBY, then DRIVE) plus a reference re-latch.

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
  # revision 2.4
  "tick_t0": (0x068, "u16"),       # TICK_T0 as read on the previous call
  "tick_c50": (0x06A, "u8"),       # TICK_C50 as read on the previous call
  "tick_ok": (0x06B, "u8"),        # 1 once tick_t0 / tick_c50 hold a previous call's values (0 after magic init)
  "stale_cnt": (0x06C, "u32"),     # TCNT_1 counts since the last good frame (wall clock), saturated
  "scrub_ix": (0x070, "u16"),      # next calibration halfword the rolling sum reads
  "scrub_sum": (0x074, "u32"),     # running u16 sum of the calibration block since scrub_ix was 0
  "slot_cmp": (0x078, "u16"),      # one's complement of slot_consumed, written with it (revision 2.4 D)
  "crc_b": (0x07C, "u32"),         # CRC_PTR_B as read on the previous call
  # revision 2.5: the seed permit, written at the end of every call (SEED_PERMIT_YES or 0), with its complement. The
  # engage-seed routine reads both and acts only on the exact pair (YES, ~YES); the main cave never reads them.
  "permit": (0x080, "u16"),
  "permit_cmp": (0x082, "u16"),
  "range_ix": (0x084, "u16"),      # revision 2.5: next fw_range_table word the rotating range check reads
  # revision 2.6: 0x086 / 0x088 stay free (the tx_silence heartbeat trial's hb, hb_cmp; not in 2.6.0); 0x08A-0x08B
  # spare. Revision 2.6.2 (control/wopf_2026-12-08): wop_f (s32 at 0x08C, the IIR state) is gone; wop_h0..wop_h10 are
  # the last WOP_NH raw MOTOR_W words (0x406A as read, not negated, so every s16 is a valid value and there is no
  # range invariant to check), newest first. They are the w_op filter's whole memory: a word read on call i has left
  # the block at the end of call i + WOP_NH. reset_loop fills all of them with the call's own read (primed window).
  **{f"wop_h{k}": (0x08C + 2 * k, "s16") for k in range(11)},
  # revision 2.6.4: the slew monitor's own words (0x086 / 0x088, free since 2.6.0). mon_slot is the slot value handed
  # to lkas_output on the previous call (the cave's write, or stock's own slot after a stock-mode call); mon_cmp its
  # one's complement. Written only by the monitor (write_slot, the stock-mode call, the magic init); no law code reads
  # them.
  "mon_slot": (0x086, "s16"),
  "mon_cmp": (0x088, "u16"),
  # revision 2.7: the hands-on level (0 none, 1 pressed, 3 latched: the wire's HANDS field) and the press debounce counter
  "hands": (0x0A4, "u8"),
  "hand_ctr": (0x0A5, "u8"),
  # revision 2.7 H persistence: consecutive ticks with the hand against the demand above h_lo (saturating at 255)
  "h_ctr": (0x0A6, "u8"),
  # revision 2.7 (engage blend): what is left of the gap between the wheel and the target at the engage, Q8 A; it
  # decays to 0 at eng_q8(v) per tick (|blend| <= BLEND_BOUND, state check)
  "blend": (0x0A8, "s32"),
  # revision 2.7 H: the opposing-hand gain, Q16, 0..Q16 (state check); down at once, up by h_up_q16 per tick
  "gh": (0x0AC, "s32"),
  # revision 2.8: the tracking self-check's leaky counter (0..TC_CTR_BOUND, state check) and the per-tick flags
  # tcf (bit 0 ASSIST: an assisting hand this tick, stage_assist; bit 1 AT_LIMIT: track_check), 0..3 (state check)
  "tc_ctr": (0x0B0, "u16"),
  "tcf": (0x0B2, "u8"),
  # revision 2.8 round 4 (review finding 1): TRACK_FAULT trips this power cycle, 0..TC_TRIPS_MAX (state check). The
  # magic init clears it (power-up, and the re-init after a STATE_FAULT); STANDBY and gap_reset do not. The count that
  # survives a re-init is the pair tk / tk_cmp below. At TC_TRIPS_MAX in either copy the cave refuses to arm.
  "tc_trips": (0x0B3, "u8"),
  # revision 2.8 round 4 (review finding 6): the quiet drift counter, 0..DR_N (state check). On a quiet tick (wheel
  # still, |0x406A| <= latch_w_max; no hand, |T| <= hands_t_on; SAS valid) +1 with |theta - SAS| over
  # latch_tol16 + DR_ADD16, -1 inside it; at DR_N the reference is dropped as by the mismatch monitor
  "dr_ctr": (0x0B4, "u8"),
  # revision 2.8 round 5 (review finding 2): the kept trip count, a byte and its one's complement, in the last word of
  # the block, which the magic init does not zero (it zeroes 0x000..TK_KEEP_OFF - 1). Only the boot RAM march clears
  # it (to 0 / 0, the power-up pattern, which the magic init turns into 0 / 0xFF). Read: tk when tk ^ tk_cmp == 0xFF
  # and tk <= TC_TRIPS_MAX, else TC_TRIPS_MAX (a broken pair counts as tripped out). 0x1FE..0x1FF stay zero.
  # revision 3.0 (V5): the stall term S (output units, |S| <= dlim <= d_max, state check) and the latch's running sum
  # of SAS - theta over the first LATCH_AVG_N agreeing ticks (|sum| <= LATCH_AVG_N x latch_tol16 max). s_fall (0..1):
  # set while S is on, cleared once the slot has caught up with the request: until then the slot may fall toward the
  # request at the release step (stage_output, fall_fast)
  "s_fall": (0x0B5, "u8"),
  "stall_s": (0x0B6, "s16"),
  "latch_sum": (0x0B8, "s16"),
  # revision 3.2 P1: the THETA trim. trim_q16: SAS - THETA learned on quiet ticks at speed, Q16 sixteenths of a degree,
  # |.| <= TRIM_MAX (saturated on every read, so a corrupted word is at most what learning could store); 0 while the
  # reference is not latched. trim_app: the part applied this tick, k(v) x trim, 1/4096 deg (|.| <= 4096; wire THETA
  # adds rtz(trim_app, 8)). trim_learn: 1 when this tick was a quiet tick (page TRIM byte 6 bit 0).
  "trim_q16": (0x0BC, "s32"),
  "trim_app": (0x0C0, "s16"),
  "trim_learn": (0x0C2, "u8"),
  "tk": (0x1FC, "u8"),
  "tk_cmp": (0x1FD, "u8"),
}
TK_KEEP_OFF = 0x1FC
TC_TRIPS_MAX = 2
DR_N = 250          # 1.0 s of quiet ticks
DR_ADD16 = 24       # 1.5 deg over the latch tolerance: 3 deg at latch_tol16 24 (study/s22: quiet |theta - SAS|
                    # sustained over 250 ticks <= 2.1 deg on 66 h of the owner's drives, 1.45 deg peak on the cave's
                    # own THETA in the three angle drives)
STATE_USED = 0x0C4
assert STATE_USED <= STATE_SIZE and STATE_USED <= TK_KEEP_OFF and TK_KEEP_OFF % 4 == 0 and TK_KEEP_OFF + 4 == STATE_SIZE
# revision 2.8 round 5 (review finding 1): the engage reference gate's own tolerance, a code constant (sixteenths):
# 2.25 deg. A run starts only with |THETA - SAS| <= GATE_TOL16; the reference latch keeps latch_tol16 (1.5 deg at
# r9b) and the drift check keeps latch_tol16 + DR_ADD16 (3 deg at r9b). Below the drift threshold for every proven
# latch_tol16 (24..32). Measured (study/s24_gate.py, 660 chains): no engage ends in the accept fault.
GATE_TOL16 = 36
assert GATE_TOL16 < 24 + DR_ADD16

# ---------------------------------------------------------------------------------------------------------------------
# Revision 2.5: the engage-seed routine (DECISIONS.md 2026-12-07, the one exception to "never loosen a stock gate":
# the 750-tick engage debounce, preferably in angle mode only). Mechanism (a) of verify/standstill/REPORT_debounce.md.
# Stock path [read in notes/.../decompile/listing.txt, re-checked for 2.5]:
#   0x48B38 mov.l @(0x48c00,pc),r11 ; 0x48B3A jsr/n @r11 -> 0x4B734 (the start-up qualification su), on every
#   lkas_step path (both input paths merge at 0x48B38), before the LKAS state machine call 0x4A860 at 0x48C38. The
#   literal 0x48C00 (= 0x0004B734) has exactly one reader (0x48B38). r14 holds the speed word the state machine gets
#   (0x48C3A mov r14,r4; 0x4A880 stores it at 0xFFF85C80, which the gate reads at 0x4AC54). 0x4B734 saves r8-r14, PR
#   and GBR and restores them (0x4B734-0x4B744, 0x4B838-0x4B84x); its inputs are RAM (GBR set inside); its r0 is
#   overwritten at 0x48B3C before any use. After the call 0x48B3C reads @(0x30,gbr) (GBR = 0xFFF85008 must survive);
#   r1, r5, r6 are reloaded at 0x48B3E-0x48B48 and r11 at 0x48C16 [read].
#   The gate 0x4AC62-0x4ACB0: counter u16 0xFFF85C6E (mov.w), state 0xFFF85C20 == 3, 2 <= speed 0xFFF85C80 <= 360
#   (0x5a << 2), the three 0x211 bytes 0xFFF8A17A..C (pointer from 0x2319A) all 0: if counter (extu.w) < ROM[0x56438]
#   (0x2EE = 750) counter += 1; flag 0xFFF85C6C = (counter >= 750). Any miss (or state != 3): counter 0, flag 0. The
#   counter's only reader is 0x4AC62, its only writer 0x4ACB0 [read]; the flag's readers are 0x4B0EE (3 -> 4) and the
#   recorder 0x31260/0x31616 [read].
SEED_HOOK_LITERAL = 0x48C00     # stock 0x0004B734 -> the seed routine [decision rev 2.5]
SEED_HOOK_STOCK = 0x4B734       # su qualification, called by the routine first
SEED_CALL_SITE = 0x48B3A
DEB_CTR = 0xFFF85C6E            # u16 engage debounce counter, the one new stock write
DEB_FLAG = 0xFFF85C6C           # u8 gate flag (read only, harness)
DEB_LIMIT = 750                 # ROM 0x56438 (0x02EE) [read]; the routine uses this constant, the builder pins the ROM word
DEB_LIMIT_ROM = 0x56438
F211 = (0xFFF8A17A, 0xFFF8A17B, 0xFFF8A17C)   # the three 0x211 bytes the gate tests [read 0x2319A, 0x22FA6-0x22FAC]
GATE_SPEED_MIN = 2              # 1.0 km/h [read 0x4AC6E]
GATE_SPEED_MAX = 360            # 180 km/h [read 0x4AC74-0x4AC78]
DROP_SPEED = 1                  # state 5/6 -> 3 when speed < 1 (0.5 km/h) [read 0x4AD52]
SEED_BASE = 0xFFF85F00          # the routine's own block (no literal or decoded reference in the image [read: no
SEED_SIZE = 0x40                # 0xFFF85Exx / 0xFFF85Fxx reference in listing.txt])
SEED_MAGIC = 0x53454431         # 'SED1'
SEED_PERMIT_YES = 0x5AA5        # main-cave permit value; 0 = no. Distance from 0 and from any 1-bit flip of 0 is 8 bits
SEED_K_FRAMES = 5               # [decision rev 2.5] consecutive good angle frames needed (~50 ms at 100 Hz)
SEED_FRESH_TICKS = 8            # [decision rev 2.5] last good angle frame at most 8 calls (32 ms) old; logged frame
                                # spacing 7.1-25 ms [fitted, consts.ANGLE_FRAME_HZ]
SEED_N_MIN = 25                 # [owner brief 2.5] validator bounds of the calibration field seed_n (ticks)
SEED_N_OFF = 750                # seed_n = 750: the seed value 750 - N = 0, never above the counter: feature off
SEED_CNT_MAX = 255              # saturation of the routine's own counters (good, age)
# The routine's own block: a magic and complement pairs (value u16, ~value u16). Any pair that does not match, or a
# wrong magic, re-initialises the block (the stop latch is lost, so no seed until a new stop seen from state 6).
SEED_FIELDS = {
  "magic": (0x00, "u32"),
  "stop": (0x04, "pair"),       # 1: the routine saw state 6 with speed < 1 (the stock drop-out) since the last state 6
  "good": (0x08, "pair"),       # consecutive good angle frames, saturated at 255
  "age": (0x0C, "pair"),        # calls since the last good angle frame, saturated at 255
  "last_ctr": (0x10, "pair"),   # counter of the last good 0x243 (0xFF none)
  "c50": (0x14, "pair"),        # TICK_C50 as read on the previous call (0xFFFF none)
  "count": (0x18, "pair"),      # seeds performed, mod 2^16 (telemetry: low byte on page TBAR byte 6)
}
SEED_USED = 0x1C
assert SEED_USED <= SEED_SIZE and STATE_BASE + STATE_SIZE <= SEED_BASE and SEED_BASE + SEED_SIZE <= 0xFFF86000
# The only stock RAM the routine writes (DEB_CTR), besides its own block:
ALLOWED_SEED_STOCK_WRITES = {DEB_CTR: 2}
# Every stock byte the 2.5 image changes outside the cave window 0x4BB00..0x4FFFF (builder and proofs). The cave
# window itself holds the cave code, rodata and the calibration block. [read stock values]
# Revision 3.2: the stock transmit ID table (can_transmit 0x38AA4 reads it at 0x38C44, `mov.w @(r0,r2),r13` with the
# literal 0x38DB8, and writes the halfword to the mailbox's ID register on every send; no other reader in the listing).
# Entries are the 11-bit ID << 2 (standard frame, RTR 0): handle 2 = 0x6B2 -> 0x1AC8. Stock sends handle 2 only from
# its measurement sender 0x22108, gated by 0xFFF8A87E bit 1 (CCP key only, never set in any stock run): there the
# patched table would put stock's measurement frame on 0x219 too; nothing else in stock mode reads the entry.
TX_ID_TABLE = 0x42C74
TX_ID_SITE = TX_ID_TABLE + 2 * TX_HANDLE_FAST          # 0x42C78
TX_ID_STOCK = bytes.fromhex("1AC8")                     # 0x6B2 << 2
TX_ID_PATCH = (ADDR_FB_FAST_32 << 2).to_bytes(2, "big")  # 0x219 << 2 = 0x0864
STOCK_BYTES_CHANGED = (
  (0x37ED7, bytes([0x2D]), "F188 separator immediate (SWID), 0x2D -> 0x2B, unchanged since rev 1"),
  (TX_ID_SITE, TX_ID_STOCK, "revision 3.2: transmit ID table, handle 2: 0x6B2 -> ADDR_FB_FAST_32 (ID << 2)"),
  (0x48C00, bytes.fromhex("0004B734"), "revision 2.5: seed hook literal -> the seed routine"),
  (0x490CC, bytes.fromhex("0004A43A"), "main hook literal -> the cave entry (unchanged since rev 1)"),
  (0x5FF80, None, "16-bit start-up ROM sum word over 0xC000-0x5FF7F (fix_checksums.py), recomputed"),
)
# Pinned by value (must still read these stock values in the patched image): the gate limit and the 0x42FEC word.
PINNED_STOCK_WORDS = ((DEB_LIMIT_ROM, bytes.fromhex("02EE")), (0x42FEC, bytes.fromhex("0004F000")))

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
# Revision 2.5: lock 484 deg and cap 470 deg accepted by the owner (DECISIONS.md 2026-12-07 item 1; evidence
# control/rev4/REPORT.md section 1: the mechanical stop at 484.1-488.0 deg on 0x086 (46 left / 18 right events, median
# 485.9), 485.4-491.3 deg on SAS; smallest credible lock about 484 deg). 2.4 had LOCK_DEG 520 tagged [open].
LOCK_DEG = 484              # [owner 2026-12-07] wheel lock, the smallest credible stop (control/rev4 REPORT 1)
CAP_DEG = 470               # [owner 2026-12-07] absolute cap = panda max_angle; 14 deg inside the lock
TAPER_ZERO_DEG = CAP_DEG    # taper k = 0 at the cap (outward torque only), as in 2.4 (where it was LOCK_DEG - 50 = 470)
LOCK_TAG = "[owner 2026-12-07] lock 484 deg, evidence control/rev4/REPORT.md section 1"
CAP_TAG = "[owner 2026-12-07] cap 470 deg (14 deg inside the 484 deg lock), evidence control/rev4/REPORT.md section 1"
TAPER_TAG = "[owner 2026-12-07] taper zero at the 470 deg cap, evidence control/rev4/REPORT.md section 1"
TAPER_WIDTH_DEG = 40              # k reaches full 40 deg inside that
# How far the EPS speed may read above panda's vehicle_speed.min, in 0.5 km/h counts (revision 2.3, erratum E1):
#   source offset: none, the EPS and panda read the same field (bytes 2-3) of the same 0x202 frame [emulated, above]
# + panda's window: min of the last 6 ENGINE_DATA samples at 100 Hz is up to 50 ms old, plus up to 10 ms until the
#   next sample, while the EPS reading can rise at most at its up-slew 0x11EB / 2^15 raw per 4 ms call = 17.5 km/h/s
#   [read slew; emulated call rate: 12725 0xFFF8A13A writes in 12694 ticks on drive 279]: 0.060 x 17.5   1.05 km/h
# + EPS conversion x 0x51F / 2^16 = 1.0002 x (0.01 km/h / 50): at most +0.12 raw at 600 [read]   0.06 km/h
#   = 1.11 km/h -> 3 counts, rounded up,
# + 1 count while the slew-bypass bit (byte 1 bit 0 of the struct 0x34924 returns) is [open]: bypassed, the up-slew
#   no longer bounds the 1.05 km/h term [decision rev 2.3]. Drop it to 3 once the bit is shown off on the car.
#   Every other effect makes the EPS read LOWER than panda (it samples the frame later, truncates to 0.5 km/h, its
#   slew lags a rise): the safe side for the rows. 2.2 had 7 counts with a 2.0 km/h source offset that has no source.
SPEED_SOURCE_OFFSET_KPH = 0.0
PANDA_VMIN_AGE_S = 0.060
SPEED_SLEW_UP_KPH_S = SPEED_SLEW_UP_Q15 / 32768 * 0.5 / TICK_S
SPEED_CONV_KPH = 0.06
SPEED_BYPASS_ALLOW_RAW = 1
CLAMP_SPEED_MARGIN_RAW = math.ceil((SPEED_SOURCE_OFFSET_KPH + PANDA_VMIN_AGE_S * SPEED_SLEW_UP_KPH_S + SPEED_CONV_KPH)
                                   / 0.5) + SPEED_BYPASS_ALLOW_RAW
assert CLAMP_SPEED_MARGIN_RAW == 4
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
CAL_VERSION = 12            # 12 = revision 2.8 round 3 b (owner 2026-12-10: law_hi, law_latch_n leave the block; the own raw latch counter is gone). 11 = revision 2.8 round 3 (flags, global_scale_q16, mm_kt_q16, lock_a, kff_q16, eng_q8, hands_t_off, hands_n_on, hands_n_off leave the block). 10 = revision 2.8 (the self-check and assist words after law_stock_n and eng_q8). 9 = revision 2.7 (REV27_LAYOUT: the gain-ramp words, the PD tables and rl_d leave the block;
                            # rl_q10, the hands, H and engage-blend words join it; 4132 bytes). 8 = revision 2.6.1 (the kv target-rate feed-forward: table kv_q16 after ffcap_d and the
                            # word kv_sat after it, 28 bytes, so every row moves; same law as 7 with kv 0) and 2.6.2
                            # (same layout, words and bounds; a block 2.6.1 accepts is refused by 2.6.2 only if it
                            # breaks the kv term of the ffcap_le_auth cross rule); 7 = revision 2.6.0 (same layout and bounds as 6; flags bit 0 now means FLAG_WOP_LPF,
                            # and the loop law changed, so a 2.5.x block must not be read as a 2.6 one, nor a 2.6 block
                            # by 2.5.x code, which would run its PD branch on bit 0); 6 = revision 2.5 (seed_n, seed_n_cmp before sum_fix, 4128 bytes); 5 = revision 2.4 (same layout as 4; every field bounded, CAL_BOUNDS, so a v4 block that 2.4
                            # would refuse is not re-read as valid); 4 = 2.3 (auth_d, ffcap_d); any other is refused
FLAG_LOOP_PD = 0x1          # revision <= 2.5.4 only: 1 = PD fallback instead of the cascade (tests/rev254compat.py)
FLAG_WOP_LPF = 0x1          # revision 2.6: 1 = w_op low-passed in the cave (bit 0 was FLAG_LOOP_PD; the PD branch is
                            # removed in 2.6 and CAL_VERSION is 7). Revision 2.6.2: the low-pass is the finite FIR
                            # below, not the 2.6.0 IIR; the bit, the block and CAL_VERSION 8 are unchanged.
# revision 2.6.2 (control/wopf_2026-12-08): w_op = -round(sum(WOP_FIR_W[k] * MOTOR_W[i - k], k = 0..11) / 64), round
# half away from zero. The weights are 64 * 0.25 * 0.75^k truncated after 12 taps (the 2.6.0 one-pole IIR's impulse
# response, tail dropped), summing to 64: DC delay 10.6 ms (IIR 12.0), gain/phase 0.80/-34 deg at 10 Hz (IIR
# 0.76/-34), white-noise variance 0.152 (IIR 0.143). Finite memory: a read reaches no state after call i + 11.
WOP_FIR_W = (17, 12, 9, 7, 5, 4, 3, 2, 2, 1, 1, 1)
WOP_FIR_SHIFT = 6
WOP_NH = len(WOP_FIR_W) - 1
assert sum(WOP_FIR_W) == 1 << WOP_FIR_SHIFT
E_INT_SAT = 160             # revision 2.6: the integrator's error input is saturated to +-160 A (1 deg)
FLAG_FF_CAP = 0x2           # revision 2.3 P2: 1 = |feed-forward| saturated to F(v) (ffcap_d) before it is summed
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
  "rl_d": (5, PLACEHOLDER),                             # output rate limit, output units per tick (WP4 + owner);
                                                        # revision 2.6.4: 5 = RL_D_MAX, the stock rate (2.6.3: 8)
  "rl_release_d": (0, "[decision] 0 = instant drop; WP4 may set a release rate"),
  "stale_ticks": (25, "[owner/plan]"),
  "rej_max": (3, "[plan] Honda"),
  "auth_step_q16": (772, "[owner] 0.34 s = 85 ticks"),
  "law_t0": (128, PLACEHOLDER), "law_t1": (256, PLACEHOLDER), "law_t2": (384, PLACEHOLDER), "law_t3": (640, PLACEHOLDER),
  "law_shelf_q16": (32768, PLACEHOLDER), "law_floor_q16": (0, PLACEHOLDER),
  "law_dn_q16": (2048, PLACEHOLDER), "law_up_q16": (256, PLACEHOLDER),
  "law_hi": (640, PLACEHOLDER), "law_latch_n": (13, "[plan] Honda"),
  "law_toff": (128, PLACEHOLDER), "law_release_n": (50, "[plan] Honda"),
  "lock_a": (LOCK_DEG * A_PER_DEG, LOCK_TAG),
  "cap_a": (CAP_DEG * A_PER_DEG, CAP_TAG),
  "taper_zero_a": (TAPER_ZERO_DEG * A_PER_DEG, TAPER_TAG),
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
  # revision 2.3 tables (control rev3 9.4, proposals P1 / P2). None: auth_d = this calibration's d_max at every knot
  # (the no-op, D is already saturated to d_max), ffcap_d = auth_d (unused while FLAG_FF_CAP is clear). cal_values.
  "auth_d": (None, "[decision rev 2.3] no-op: d_max at every knot"),     # P1 A(v), output units, caps |D|
  "ffcap_d": (None, "[decision rev 2.3] no-op: FLAG_FF_CAP clear; table = auth_d"),  # P2 F(v), output units
  # revision 2.5: engage-seed debounce length, ticks (u16, stored with its complement seed_n_cmp). 750 = off.
  "seed_n": (SEED_N_OFF, "[decision rev 2.5] 750 = engage seed off (stock 3.0 s)"),
  # revision 2.6.1 (control/turnff_2026-12-08 REPORT section 5): target-rate feed-forward
  # ssat(rtz(kv(v) x v_q8, 16), kv_sat), added to the capped feed-forward. kv in Q16 output units per shaper-rate unit
  # (v_q8: 1/40960 deg per tick, 163.84 per deg/s): kv_q16 = 400 x (output units per deg/s). 0 = 2.6.0 behaviour.
  "kv_q16": ([0] * N_SPD, "[decision rev 2.6.1] 0 = no target-rate feed-forward (2.6.0 behaviour)"),
  "kv_sat": (0, "[decision rev 2.6.1] 0 = the kv term saturated to 0 (2.6.0 behaviour)"),
  # revision 2.7 (ERRATA "Revision 2.7 TRIAL" Q1-Q4). rl_q10: the output rate limit in 1/1024 output unit per tick;
  # None = rl_d << 10 (the 2.6.4 rate). (The driver yield, a reference shift by driver torque, was built in rounds 1-2
  # and removed in round 3: with H 24-36 it changed the torque-mode score by at most 0.26, study/s9_yield.py.)
  "rl_q10": (None, "[decision rev 2.7] None = rl_d << 10"),
  # revision 2.7 engage blend: at the first steering tick the gap wheel - target is taken into the state word blend and
  # the target the shaper sees is target + blend; blend decays to 0 by eng_q8(v) Q8 A per tick (a wheel rate by speed
  # = a lateral-jerk bound). 0 at the tick's speed = no blend (2.6.4: the shaper alone closes the gap).
  "eng_q8": ([0] * N_SPD, "[decision rev 2.7] 0 = no engage blend"),
  # hands-on level 1 (pressed): |T| > hands_t_on for hands_n_on ticks; cleared after hands_n_off ticks below hands_t_off
  "hands_t_on": (384, PLACEHOLDER), "hands_t_off": (256, PLACEHOLDER),
  "hands_n_on": (12, PLACEHOLDER), "hands_n_off": (50, PLACEHOLDER),
  # revision 2.7 H (torque mode's own hand rule): while the hand torque is AGAINST the loop's demand (T and d_pre of
  # the same sign: the hand pushes the way the output does not) and |d_pre| > h_dmin, the gain target is
  # Q16 - min(Q16, min(1024, max(0, |T| - h_lo)) x h_k_q16); otherwise Q16. The gain gh drops to the target at once and
  # rises by h_up_q16 per tick. h_k_q16 = 0: no H (the default).
  "h_lo": (384, PLACEHOLDER), "h_k_q16": (0, "[decision rev 2.7] 0 = no opposing-hand gain"),
  "h_up_q16": (1311, PLACEHOLDER), "h_dmin": (28, PLACEHOLDER),
  # H persistence: the gain target is taken only after more than h_n consecutive ticks against the demand above h_lo
  # (hands-off torque is spiky: single samples reach 26-31 counts, wheel inertia adds 20-30 counts for one or two CAN
  # samples in fast turns [measured, HANDSNOISE_FLASHER_REPORT]; nothing hands-off lasts 100 ms). 0 = at once.
  "h_n": (0, "[decision rev 2.7] 0 = H acts on the first tick"),
  # Round 4: the cave also latches when STOCK's own exit counter (STOCK_OVR_CNT, read) reaches law_stock_n: ahead of
  # stock by construction for every hand pattern (cross rule hand_over).
  "law_stock_n": (134, "[decision rev 2.7 round 4] stock's count at which the cave hands over"),
  # Revision 2.8 tracking self-check (track_check; tc_n 0 = off). A leaky counter: +1 per steering tick with
  # |r - theta| > tc_band_a(v) that nothing explains (+tc_kw if the delivered output pushes away from the reference by
  # more than 1/8 of the limit, the slew limiter not active), -1 per tick inside the band, held otherwise; TRACK_FAULT at
  # tc_n. Explained: gain below full (authority ramp, H, post-latch ramp), the hand holding the wheel away from the
  # reference (|T| > tc_t that way), an assisting hand, the lock taper, the wheel approaching the reference faster than
  # tc_w, and a plausible stall at the limit (delivered output toward the reference >= tc_frac_q8/256 of the limit or
  # slew-limited, AND speed <= tc_v0 or the push outward with |theta| >= tc_stall_a(v)).
  # MANDATORY on BUILD 0x0E (lead, 2026-12-10: openpilot drops its own tracking monitors): the range row is 1..TC_N_MAX,
  # so a block with tc_n 0 or above 1 s is refused by the cave (ranges_ok) and by the builder (validate_cal). The band
  # and stall tables are CODE constants (TC_BAND_A, TC_STALL_A at the block's speed knots), not calibration words.
  "tc_n": (250, "[decision rev 2.8] self-check count, ticks (1.0 s)"),
  # Revision 2.8 assisting hand (stage_assist; ast_t 0 = off): direction of travel = the sign of the shaped reference
  # beyond ast_db from centre (0 = straight). Driver torque above ast_t that way, with the wheel past the reference by
  # at most ast_a(v): no output against the hand (demand floored at 0), integrator frozen, H and the own latch do not count.
  "ast_t": (0, "[decision rev 2.8] 0 = no assisting-hand rule"),
  "ast_a": ([0] * N_SPD, PLACEHOLDER),
}
AUTO_TABLES = ("auth_d", "ffcap_d")     # default None -> auth_d = [d_max] * N_SPD, ffcap_d = auth_d (cal_values)

TABLE_NAMES_260 = ("kpo_q16", "kff_q16", "kpi_q16", "ki_q16", "kp_pd_q16", "kd_pd_q16", "ks_q16", "kf_d", "i_max_q16",
                   "auth_d", "ffcap_d")
KV_TABLES = ("kv_q16",)     # revision 2.6.1: after ffcap_d
YLD_TABLES = ("eng_q8", "ast_a")   # revision 2.7: after kv_q16 (the name is historical: the yield table left in round 3)
YLD_SCALARS = ("hands_t_on", "hands_t_off", "hands_n_on", "hands_n_off", "h_lo", "h_k_q16", "h_up_q16",
               "h_dmin", "h_n", "law_stock_n",   # revision 2.7: after kv_sat
               "tc_n", "ast_t")   # revision 2.8
# revision 2.7: words that leave the block (the 17-25 count gain ramp is deleted; the PD branch went in 2.6.0)
DEAD_27_SCALARS = ("law_t0", "law_t1", "law_t2", "law_t3", "law_shelf_q16", "law_floor_q16", "law_dn_q16")
DEAD_27_DERIVED = ("law_s01_q16", "law_s23_q16")
DEAD_27_TABLES = ("kp_pd_q16", "kd_pd_q16")
# revision 2.8 round 3 (CAVESPACE_AUDIT_2 group a): options at their identity in every 2.8 calibration leave the block,
# the law uses the identity (flags = FLAG_WOP_LPF | FLAG_FF_CAP, global scale 1.0, mm_kt 0, kff 1.0, no engage blend),
# and the HANDS level machine (logs only) and lock_a (read by one cross rule only) go with their words
DEAD_28_SCALARS = ("flags", "global_scale_q16", "mm_kt_q16", "lock_a",
                   "law_hi", "law_latch_n")    # owner 2026-12-10: the own raw latch counter goes; law_stock_n alone
DEAD_28_TABLES = ("kff_q16",)
DEAD_28_YLD = ("hands_t_off", "hands_n_on", "hands_n_off", "eng_q8")
IDENT_28 = {"flags": 3, "global_scale_q16": 1 << 16, "mm_kt_q16": 0, "kff_q16": [1 << 16] * 6, "eng_q8": [0] * 6}
KV_SCALARS = ("kv_sat",)    # revision 2.6.1: one s32 after kv_q16 (not among the scalars, so no 2.6.0 offset before
                            # the tables moves)
TABLE_NAMES_264 = TABLE_NAMES_260 + KV_TABLES
TABLE_NAMES = (tuple(k for k in TABLE_NAMES_264 if k not in DEAD_27_TABLES + DEAD_28_TABLES)
               + tuple(k for k in YLD_TABLES if k not in DEAD_28_YLD))
U16_SCALARS = ("seed_n",)   # revision 2.5: u16 scalars, stored after rate_row with their complement (seed_n_cmp)
SCALAR_NAMES = tuple(k for k, (v, _) in CAL_DEFAULT.items()
                     if not isinstance(v, list) and k not in AUTO_TABLES and k not in U16_SCALARS
                     and k not in KV_SCALARS and k not in YLD_SCALARS and k != "rl_q10")   # every revision's scalars


def block_scalars():
  """The scalars the block holds, in order: 2.7 drops the gain-ramp words and stores rl_q10 where rl_d was."""
  if not REV27_LAYOUT:
    return SCALAR_NAMES
  return tuple("rl_q10" if k == "rl_d" else k for k in SCALAR_NAMES if k not in DEAD_27_SCALARS + DEAD_28_SCALARS)


def yld_scalars():
  """The 2.7 scalars the block holds (2.8 round 3 drops the HANDS machine words)."""
  return tuple(k for k in YLD_SCALARS if k not in DEAD_28_YLD)
ROW_LEN = SPEED_MAX_RAW + 1

# validate_cal bounds [decision, REPORT.md section "Calibration rules"]
LAW_MIN_GAP = 3             # t1 - t0 and t3 - t2: with the shelf at 0, a gap of 2 gives a slope of exactly 2^31
RELEASE_BOUND_TICKS = 250   # time to zero after the law acts, <= 2/3 of the stock override's 375 ticks
CRC16_POLY, CRC16_INIT = 0x1021, 0xFFFF   # CRC-16/CCITT-FALSE for cal_id


def cal_layout():
  """[(name, kind, count, offset)] in block order."""
  out, off = [], 0
  for name, kind, n in ([("magic", "s32", 1), ("version", "s32", 1), ("length", "s32", 1), ("cal_id", "s32", 1)]
                        + [(s, "s32", 1) for s in block_scalars()]
                        + [("spd_axis", "s32", N_SPD), ("spd_recip_q16", "s32", N_SPD - 1)]
                        + ([] if REV27_LAYOUT else [("law_s01_q16", "s32", 1), ("law_s23_q16", "s32", 1)])
                        + [("ff_knee_recip_q24", "s32", 1)]
                        + [(t, "s32", N_SPD) for t in TABLE_NAMES]
                        + ([(s, "s32", 1) for s in KV_SCALARS] if REV261_LAYOUT else [])
                        + ([(s, "s32", 1) for s in yld_scalars()] if REV27_LAYOUT else [])
                        + [("clamp_row", "u16", ROW_LEN), ("jump_row", "u16", ROW_LEN), ("rate_row", "u16", ROW_LEN)]
                        + ([("seed_n", "u16", 1), ("seed_n_cmp", "u16", 1)] if REV25_LAYOUT else [])
                        + [("sum_fix", "u16", 1)]):
    out.append((name, kind, n, off))
    off += n * (4 if kind == "s32" else 2)
  return out, off


REV25_LAYOUT = True             # tests/rev24compat.py switches the v6 layout off (2.4: no seed_n words, 4124 bytes)
REV27_LAYOUT = True             # tests/rev264compat.py switches the v9 layout off (2.6.4: v8, 4156 bytes)
REV29 = True                    # revision 2.9 hand-over and assist rules (stage_assist, stage_law27, stage_output); tests/rev264compat.py turns it off with REV27_LAW
REV27_LAW = True                # tests/rev264compat.py: off = the 2.6.4 law (gain ramp, sign-blind latch, rl_d, layout 4)
REV261_LAYOUT = True            # tests/rev260compat.py switches the v8 layout off (2.6.0: no kv words, 4128 bytes)
CAL_LAYOUT, CAL_LENGTH = cal_layout()
CAL_OFFSETS = {name: (off, kind, n) for name, kind, n, off in CAL_LAYOUT}
CAL_HEADROOM = CAVE_END + 1 - CAL_ADDR - CAL_LENGTH


def set_rev25_layout(on):
  """Recompute the layout globals (tests/rev24compat.py: off = the 2.4 v5 layout, 4124 bytes)."""
  global REV25_LAYOUT, CAL_LAYOUT, CAL_LENGTH, CAL_OFFSETS, CAL_HEADROOM
  REV25_LAYOUT = bool(on)
  CAL_LAYOUT, CAL_LENGTH = cal_layout()
  CAL_OFFSETS = {name: (off, kind, n) for name, kind, n, off in CAL_LAYOUT}
  CAL_HEADROOM = CAVE_END + 1 - CAL_ADDR - CAL_LENGTH


def set_rev261_layout(on):
  """Revision 2.6.1 layout on / off (tests/rev260compat.py: off = the 2.6.0 v7 layout, no kv words, 4128 bytes; the
  kv words also leave the before-use lists, so nothing reads a word the block does not hold)."""
  global REV261_LAYOUT, TABLE_NAMES, STEER_WORDS, KNOT_TABLES, CAL_LAYOUT, CAL_LENGTH, CAL_OFFSETS, CAL_HEADROOM
  REV261_LAYOUT = bool(on)
  TABLE_NAMES = _tables27(TABLE_NAMES_260 + (KV_TABLES if on else ()))
  STEER_WORDS = tuple(k for k in STEER_WORDS if k not in KV_SCALARS) + (KV_SCALARS if on else ())
  KNOT_TABLES = tuple(k for k in KNOT_TABLES if k not in KV_TABLES) + (KV_TABLES if on else ())
  CAL_LAYOUT, CAL_LENGTH = cal_layout()
  CAL_OFFSETS = {name: (off, kind, n) for name, kind, n, off in CAL_LAYOUT}
  CAL_HEADROOM = CAVE_END + 1 - CAL_ADDR - CAL_LENGTH


_ID_27 = dict(BUILD_ID=0x14, LAYOUT_VERSION=5, CAL_VERSION=12, STATE_USED=0x0C4,
              PAGE_SEQ=(PAGE_LOOP, PAGE_MOTOR, PAGE_LAW, PAGE_LOOP, PAGE_MOTOR, PAGE_LAW, PAGE_SPEED, PAGE_IDENT))
_ID_264 = dict(BUILD_ID=0x0C, LAYOUT_VERSION=4, CAL_VERSION=8, STATE_USED=0x0A2,
               PAGE_SEQ=(PAGE_LOOP, PAGE_MOTOR, PAGE_TBAR, PAGE_LAW, PAGE_LOOP, PAGE_MOTOR, PAGE_SPEED, PAGE_IDENT))
_DEFAULT_27 = {}
_LATCH_BOUND_27 = (1, (STOCK_OVR_TICKS + 1) // 2, "rev 2.7: the hand-over latch is mandatory, within half of stock's 375 ticks (2.6.4: 1..92)")
_LATCH_BOUND_264 = (1, 375 // 4 - 1, "")


def set_rev27(on):
  """Revision 2.7 on / off (tests/rev264compat.py: off = revision 2.6.4: the gain-ramp law, the v8 block at 0x4EC00,
  layout 4, BUILD 0x0C, rl_d, the 2.6.4 cross rules and monitor limit)."""
  global REV27_LAYOUT, REV27_LAW, TABLE_NAMES, STEER_WORDS, KNOT_TABLES, IO_WORDS, CAL_LAYOUT, CAL_LENGTH, CAL_OFFSETS
  global CAL_HEADROOM, CROSS_RULES, MON_LIM, CAL_ADDR, BUILD_ID, LAYOUT_VERSION, CAL_VERSION, STATE_USED, PAGE_SEQ, REV30, REV31, REV32
  REV27_LAYOUT = REV27_LAW = bool(on)
  REV30 = REV30 and bool(on)      # revision 3.0 builds on 2.9 only: the 2.6.4 law runs without it
  REV31 = REV31 and bool(on)      # revision 3.1 builds on 3.0 only
  REV32 = REV32 and bool(on)      # revision 3.2 (the fast frame on 0x219) is not part of any 2.6.4 compatibility run
  # the 2.7 words exist in CAL_DEFAULT (and so in every calibration dict and pin set) only while 2.7 is on
  for k in ("rl_q10",) + YLD_SCALARS + YLD_TABLES:
    if on and k not in CAL_DEFAULT:
      CAL_DEFAULT[k] = _DEFAULT_27[k]
    elif not on and k in CAL_DEFAULT:
      _DEFAULT_27[k] = CAL_DEFAULT.pop(k)
  kv_t = KV_TABLES if REV261_LAYOUT else ()
  kv_s = KV_SCALARS if REV261_LAYOUT else ()
  TABLE_NAMES = _tables27(TABLE_NAMES_260 + kv_t)
  if on:
    STEER_WORDS = tuple(k for k in STEER_WORDS_264 if k not in DEAD_27_SCALARS + DEAD_28_SCALARS + DEAD_27_DERIVED + KV_SCALARS) + kv_s + yld_scalars()
    KNOT_TABLES = tuple(k for k in KNOT_TABLES_264 if k not in DEAD_27_TABLES + DEAD_28_TABLES + KV_TABLES) + kv_t + tuple(k for k in YLD_TABLES if k not in DEAD_28_YLD)
    IO_WORDS = tuple("rl_q10" if k == "rl_d" else k for k in IO_WORDS_264 if k not in DEAD_28_SCALARS)
  else:
    STEER_WORDS = tuple(k for k in STEER_WORDS_264 if k not in KV_SCALARS) + kv_s
    KNOT_TABLES = tuple(k for k in KNOT_TABLES_264 if k not in KV_TABLES) + kv_t
    IO_WORDS = IO_WORDS_264
  CROSS_RULES = CROSS_RULES_27 if on else CROSS_RULES_264
  MON_LIM = (STOCK_SLEW_Q15 >> 5) if on else MON_LIM_264
  CAL_ADDR = CAL_ADDR_27 if on else CAL_ADDR_264
  globals().update(_ID_27 if on else _ID_264)
  CAL_BOUNDS["law_latch_n"] = _LATCH_BOUND_27 if on else _LATCH_BOUND_264
  CAL_LAYOUT, CAL_LENGTH = cal_layout()
  CAL_OFFSETS = {name: (off, kind, n) for name, kind, n, off in CAL_LAYOUT}
  CAL_HEADROOM = CAVE_END + 1 - CAL_ADDR - CAL_LENGTH


def _tables27(t264):
  return (tuple(k for k in t264 if k not in DEAD_27_TABLES + DEAD_28_TABLES) + tuple(k for k in YLD_TABLES if k not in DEAD_28_YLD)
          if REV27_LAYOUT else tuple(t264))


CODE_END_BUILD4 = 0x4D38C       # BUILD 0x04 cave .text/.rodata end, exclusive [emulated, firmware REPORT 2.2 section 0]
CODE_HEADROOM_BUILD4 = CAL_ADDR - CODE_END_BUILD4
assert CAL_ADDR % 4 == 0 and CAVE_START < CODE_END_BUILD4 <= CAL_ADDR and CAL_HEADROOM >= 0
assert CAL_ADDR - CODE_END_BUILD6 >= 2048 + 1024 or CAL_ADDR == CAL_ADDR_24   # 2 KB after a ~1 KB 2.5 growth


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
  if cal["auth_d"] is None:
    cal["auth_d"] = [cal["d_max"]] * N_SPD
  if cal["ffcap_d"] is None:
    cal["ffcap_d"] = list(cal["auth_d"])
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


def confirmed_mismatch(cal):
  """Revision 2.5: fields of a calibration that claims an owner-confirmed set (any tag carries
  confirmed_cals.CONFIRMED_TAG followed by the set's name) whose value differs from that pinned set. Every field of the
  block is compared, tagged or not. A tag naming no known set refuses every field (no silent acceptance)."""
  import confirmed_cals as K
  tags = cal.get("_tags") or {}
  claimed = set()
  for k, tag in tags.items():
    if K.CONFIRMED_TAG in tag:
      rest = tag.split(K.CONFIRMED_TAG, 1)[1].split()
      claimed.add(rest[0].rstrip(":") if rest else "")
  if not claimed:
    return []
  if len(claimed) != 1 or next(iter(claimed)) not in K.CONFIRMED:
    return list(CAL_DEFAULT)
  ref = K.CONFIRMED[next(iter(claimed))]
  return [k for k in CAL_DEFAULT if k not in ref or cal[k] != ref[k]]


HAND_OVER_TICKS = 350      # revision 2.7: latch count + the release ramp from full output, <= stock's 375 ticks less 0.1 s


def hand_over_ticks(get):
  """Cross rule hand_over (round 4): law_stock_n + the release ramp from the cave's FULL output (x as release_bound;
  no credit for H, and the cave's own counter law_latch_n does not enter: it is a feel word with its range row
  1..188 only [lead 2026-12-10]). The cave latches on the tick it reads stock's counter at law_stock_n;
  stock can count on only while the slot is still on the release ramp, so its count never passes
  law_stock_n + ramp <= HAND_OVER_TICKS < 375, whatever the hand does. get(name) -> the block's word."""
  x = (min(get("d_max"), STOCK_TABLE_MAX) * (Q16 if REV27_LAYOUT else get("global_scale_q16"))) >> 16
  rel = get("rl_release_d")
  return get("law_stock_n") + ((x + rel - 1) // rel if rel > 0 else 0)


def car_refusals(cal):
  """Everything that makes serialise_cal(for_car=True) refuse cal, by rule: [(rule, [names])], empty when accepted."""
  out = []
  pend = pending_owner(cal) + [k for k in confirmed_mismatch(cal) if k not in pending_owner(cal)]
  for rule, names in (("placeholders not replaced", placeholders(cal)), ("owner confirmation pending", pend),
                      ("open", open_values(cal)), ("test calibration", test_only(cal))):
    # revision 2.7: a word the block does not hold decides nothing (2.7 off: the hands / H / blend / rl_q10 words;
    # 2.7 on: the gain-ramp words, the PD tables; rl_d only as the source of rl_q10 when that is None)
    names = [k for k in names if _in_block(cal, k)]
    if names:
      out.append((rule, names))
  # revision 2.7 [review 2026-12-10]: no block goes to a car without a bounded hand-over of the cave's own: the
  # opposing latch on, at or below stock's level (768 = 30 counts), within half of stock's 375 ticks. Round 3: the cave
  # refuses such a block itself (range row law_latch_n 1..188, law_hi <= 768, cross rule hand_over); this is the
  # builder's copy of the same rule.
  # 2.8 round 3 (owner 2026-12-10): the hand-over rests on law_stock_n alone (range row 1..350, cross rule hand_over)
  if REV27_LAW and not (1 <= cal.get("law_stock_n", 0) and hand_over_ticks(cal.__getitem__) <= HAND_OVER_TICKS):
    out.append(("no bounded hand-over", ["law_stock_n"]))
  # revision 2.8 (lead, 2026-12-10): no block goes to a car on BUILD 0x0E without the tracking self-check inside the
  # bound the acceptance table was made with (validate_cal refuses it already; this is the for-car path's own copy)
  if REV27_LAYOUT:
    # 2.8 round 3: the options that left the block must be at their identity, or the car would run something other
    # than what the calibration says; A(v) no longer tightens D, so it must not sit below the other limits either
    off = [k for k, v in IDENT_28.items() if k in cal and cal[k] != v]
    if any(a < min(cal["d_max"], STOCK_TABLE_MAX) for a in cal.get("auth_d", [])):
      off.append("auth_d")
    if off:
      out.append(("option removed in 2.8 round 3 (identity required)", off))
  if REV27_LAW and not (1 <= cal.get("tc_n", 0) <= TC_N_MAX):
    out.append(("no tracking self-check", ["tc_n"]))
  return out


def _in_block(cal, k):
  if k in CAL_OFFSETS:
    return True
  if k == "rl_d":
    return REV27_LAYOUT and cal.get("rl_q10") is None
  return k not in CAL_DEFAULT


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
  x = (min(cal["d_max"], STOCK_TABLE_MAX) * (Q16 if REV27_LAYOUT else cal["global_scale_q16"])) >> 16   # |x| <= d_lim x scale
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


# ---------------------------------------------------------------------------------------------------------------------
# Revision 2.5 item 3: the inert-frame release bound, one named rule, for the proof suite's 8.6 inert scenarios (the
# suite's own "slot 0 after t_bad + 100 ms" was tighter than the spec and failed on runs with 0 spec mismatches).
# t_bad = the time the first inert 0x243 is put on the bus; every later 0x243 is inert. Classes [derived from the
# acceptance rules, protocol_m1.md 2.1]:
#   stock    (wrong_marker, req_nonzero): the first inert frame is a good stock frame: stock mode on the call that
#            parses it, the cave writes nothing more (the slot holds stock's own value; with P+0xC = 0 that is 0)
#   protocol (reserved_bits, pc_poison, mode_invalid): PROTOCOL latches on that call; release from there
#   stale    (bad_checksum, repeat_ctr): no good frame after the last one before t_bad; STALE latches once stale_ticks x
#            5000 counts have passed since that frame's call (wall clock); release from there
# Terms, in main ticks of 4 ms (the cave runs on every tick while steering, and a call later than CALL_DT_MAX after
# the previous one is a detected gap with slot 0 at once):
#   INERT_RX_TICKS  the last frame sent before t_bad (good) or the first inert frame is parsed on the next main tick
#                   at the latest: 1 [inferred: CAN frame time 0.25 ms < 4 ms, parse once per pass, cam243_parse]
#   detect          stock/protocol: 0 (the parsing call); stale: stale_ticks calls after the last good call (every
#                   call adds dt >= 5000 counts, consts.TICK_CNT, so stale_ticks calls always reach the threshold)
#   release         release_ticks_max(cal) calls: |slot| falls by rl_rel_slot per call from at most the largest
#                   reachable slot (0 at once if rl_release_d = 0)
# Bound: no STEERING call later than t_bad + INERT_RX_TICKS + detect - 1 ticks (the detecting call does not steer);
# slot 0 on every call from t_bad + INERT_RX_TICKS + detect + max(release, 1) - 1 ticks on. At 4 ms per tick (the
# nominal pass; under overload the stale term is wall clock, at most stale_ticks x 4 ms + one call of <= 8 ms, and
# each release call is <= 8 ms apart). cal_first_drive: steer <= 25 ticks (100 ms), slot 0 from 241 ticks (964 ms).
# Wall clock (what the proof suite measures; an emulated or real pass may be longer than 4 ms): every call that is not
# a detected gap comes at most CALL_DT_MAX (8 ms) after the previous one, STALE latches on the first call whose summed
# dt since the last good frame's call reaches stale_ticks x 5000 counts, so the last STEERING call is less than
# stale_ticks x 4 ms after that frame's call, which is at most one pass (8 ms) after t_bad. Release calls are each at
# most 8 ms apart (a later one is a detected gap: slot 0 at once). The proof suite's 100 ms guess omitted the 8 ms
# receive term (proof/REPORT.md 8.6: 2 STEERING calls after 100 ms on repeat_ctr) and the release ramp.
INERT_RX_TICKS = 1
INERT_PASS_MS_MAX = CALL_DT_MAX * 1000 // (TICK_CNT * 250)        # 8 ms


def inert_release_bound_ms(cal, variant):
  """(steer_last_ms, slot_zero_ms) after t_bad, wall clock, passes of 4..8 ms. The rule the proof suite applies."""
  cls = INERT_CLASSES[variant]
  stale_ms = cal["stale_ticks"] * 4 if cls == "stale" else 0
  rx = INERT_PASS_MS_MAX
  if cls == "stock":
    return rx, rx
  return rx + stale_ms, rx + stale_ms + max(release_ticks_max(cal), 1) * INERT_PASS_MS_MAX
INERT_CLASSES = {"wrong_marker": "stock", "req_nonzero": "stock", "reserved_bits": "protocol",
                 "pc_poison": "protocol", "mode_invalid": "protocol", "bad_checksum": "stale", "repeat_ctr": "stale"}


def inert_release_bound(cal, variant):
  """(steer_last_tick, slot_zero_tick): ticks after t_bad (4 ms each) by which the cave has stopped steering and the
  slot is 0 for good, for the proof suite's 8.6 inert rule. cal is a calibration dict (cal_values)."""
  cls = INERT_CLASSES[variant]
  detect = cal["stale_ticks"] if cls == "stale" else 0
  steer = INERT_RX_TICKS + detect - 1
  if cls == "stock":
    return steer, steer          # nothing after the stock-mode call; the slot is stock's (0 with P+0xC = 0)
  # the detecting call writes the first release step; R = release_ticks_max steps reach 0 (R = 0: instant, on it)
  return steer, INERT_RX_TICKS + detect + max(release_ticks_max(cal), 1) - 1


GAIN_TABLES = ("kpo_q16", "kff_q16", "kpi_q16", "ki_q16", "kp_pd_q16", "kd_pd_q16", "ks_q16", "kf_d", "i_max_q16",
               "auth_d", "ffcap_d", "kv_q16")


def validate_cal(cal):
  """Safety invariants a calibration must meet before it is serialised. Raises ValueError."""
  for name in SCALAR_NAMES + U16_SCALARS + (KV_SCALARS if REV261_LAYOUT else ()) + (YLD_SCALARS if REV27_LAYOUT else ()):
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
  if REV27_LAW:
    # Revision 2.7: no gain ramp. The cave's own latch is mandatory (round 3, bounded hand-over): 1..188 counted ticks
    # at or below stock's level, and latch + release ramp inside HAND_OVER_TICKS, so the output is at 0 before stock's
    # own exit (768 opposing a delivered output for 375 ticks) can fire, with or without H.
    if not 0 < cal["law_up_q16"] <= Q16:
      raise ValueError("law_up")
    if cal["law_hi"] > STOCK_OVR_THRESH:
      raise ValueError("law_hi must be <= 768 (stock's own override level)")
    if not 1 <= cal["law_latch_n"] <= (STOCK_OVR_TICKS + 1) // 2:
      raise ValueError("law_latch_n must be 1..188 (bounded hand-over)")
    if hand_over_ticks(cal.__getitem__) > HAND_OVER_TICKS:
      raise ValueError(f"hand-over: latch + release ramp above {HAND_OVER_TICKS} ticks (stock's exit fires at 375)")
    if cal["hands_t_off"] > cal["hands_t_on"]:
      raise ValueError("hands_t_off above hands_t_on")
  else:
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
  if REV27_LAW and release_ticks_max(cal) > RELEASE_BOUND_TICKS:
    raise ValueError(f"release ramp {release_ticks_max(cal)} ticks > {RELEASE_BOUND_TICKS}")
  if not REV27_LAW and release_bound_ticks(cal) > RELEASE_BOUND_TICKS:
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
  if not REV27_LAYOUT and cal["cap_a"] > cal["lock_a"]:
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
  # revision 2.3 P1 / P2: the authority table only tightens, the feed-forward cap never exceeds it
  if min(cal["auth_d"]) < 1 or max(cal["auth_d"]) > cal["d_max"]:
    raise ValueError("auth_d must be in 1..d_max at every knot (it only tightens d_max and the stock limit)")
  if any(f > a for f, a in zip(cal["ffcap_d"], cal["auth_d"])):
    raise ValueError("ffcap_d must not exceed auth_d at any knot")
  # revision 2.6.2 (spec_review_261 finding 1, control/turn1020_2026-12-08 section 5 rule (a)): the kv term sits after
  # the F(v) cap with its own saturation kv_sat, so the measurement-free part of D is bounded by F(v) + kv_sat where kv
  # is on; that sum must not exceed the authority cap A(v) at any knot (cross rule ffcap_le_auth, as the cave checks it)
  if REV261_LAYOUT and FFCAP_KV_RULE and any(
      f + (cal["kv_sat"] if k > 0 else 0) > a for f, k, a in zip(cal["ffcap_d"], cal["kv_q16"], cal["auth_d"])):
    raise ValueError("ffcap_d + kv_sat (at knots where kv_q16 > 0) must not exceed auth_d at any knot")
  if cal["flags"] & ~(FLAG_WOP_LPF | FLAG_FF_CAP):
    raise ValueError("unknown flag bits")
  if not REV24_BOUNDS:
    return
  # revision 2.4 (red-team finding 2): every field inside CAL_BOUNDS, so that the checked arithmetic cannot overflow for
  # any validated calibration at any state the cave can reach (width_proof.py; tests/test_rev24.py), and so that no
  # monitor (angle mismatch, jump, stale) can be switched off by calibration.
  for name, (lo, hi, _) in CAL_BOUNDS.items():
    if REV27_LAYOUT and (name in DEAD_27_SCALARS + DEAD_28_SCALARS + DEAD_28_YLD or name in DEAD_27_TABLES + DEAD_28_TABLES):
      continue                      # not in the v9 block: nothing reads them
    if not REV27_LAYOUT and (name == "rl_q10" or name in YLD_SCALARS or name in YLD_TABLES):
      continue
    v0 = rl_q10_of(cal) if name == "rl_q10" else cal[name]
    vals = v0 if isinstance(v0, list) else [v0]
    lo_v = lo(cal) if callable(lo) else lo
    hi_v = hi(cal) if callable(hi) else hi
    if min(vals) < lo_v or max(vals) > hi_v:
      raise ValueError(f"{name} outside {lo_v}..{hi_v} (CAL_BOUNDS)")
  if not 0 <= cal["taper_zero_a"] <= cal["cap_a"]:
    raise ValueError("taper_zero_a must be in 0..cap_a")
  if cal["law_toff"] > cal["law_hi"]:
    raise ValueError("law_toff above law_hi")
  if cap_slope_excess(cal["spd_axis"], cal["auth_d"], min(cal["rl_d"], rl_q10_of(cal) >> 10) if REV27_LAYOUT else cal["rl_d"]) > 0:
    raise ValueError("auth_d falls faster than rl_d per tick at the stock speed slew (cap slope x slew > rl_d)")
  # revision 2.5.2: the cave's own cross-field rules (cal_ok at init) on the block this calibration serialises to, so
  # the builder never produces a block the cave refuses
  bad = cross_field_fail(cal_getter(cal)) if CROSS_ON else None
  if bad:
    raise ValueError(f"cave cross-field rule {bad}")



# ---------------------------------------------------------------------------------------------------------------------
# Revision 2.5.2 (red-team finding N1): cross-field rules the cave checks in cal_ok, once per magic init, after the range
# check. Flash is constant under a running image and run-time corruption is the rolling sum's job, so they are init
# only and cost nothing on a steering call. A correctly sealed block that passes every single-word range but breaks one
# of these gives cal_state 2: reason 10 CAL_INVALID for the whole ignition. They are validate_cal's cross-field safety
# rules plus the consistency of the derived words the builder computes (a hand-sealed block can carry any value).
# No division: products in 64 bits, and the two ceilings of the release rule by the cave's shift-subtract udiv24 (the
# exact quotient; the spec writes //). The release rule is validate_cal's with the ramp term bounded above by
# ceil(x / rl_release_d) instead of the per-G maximum (no G loop): slot <= x * GINV / 2^14 and rr >= rl_release_d *
# GINV / 2^14 at every G, so release_ticks_max(cal) <= ceil(x / rl_release_d) [derived]; equal on every calibration
# source and scenario calibration [tested, tests/test_rev252]. Returns the first rule broken, or None.
CROSS_RULES_264 = ("spd_axis_order", "spd_recip", "law_order", "law_slopes", "ff_knee_recip", "g_pair",
                   "release_bound", "ffcap_le_auth", "cap_le_lock", "taper_le_cap", "clamp_le_cap", "toff_le_hi",
                   "cap_slope")
# Revision 2.7: the ramp's order and slope rules go with the ramp; release_bound is the ramp term alone (the latch is
# mandatory since round 3: range row); hand_over: law_stock_n + ceil(x / rl_release_d) <= HAND_OVER_TICKS at the
# full output, no credit for H (hand_over_ticks: the output is at 0 before stock's 375-tick exit can fire); cap_slope reads rl_q10; hands_order (hands_t_off <= hands_t_on).
CROSS_RULES_27 = ("spd_axis_order", "spd_recip", "ff_knee_recip", "g_pair", "release_bound", "hand_over", "ffcap_le_auth",
                  "taper_le_cap", "clamp_le_cap", "cap_slope",   # 2.8 round 3: cap_le_lock, hands_order, toff_le_hi gone
                  # 2.8 round 4 (review finding 10): auth_d at its limit (A(v) is an identity option since round 3),
                  # the axis the code band and stall tables were made on
                  "auth_at_limit", "spd_axis_fixed")
SPD_AXIS_CODE = (0, 40, 80, 120, 160, 240)   # 2.8 round 4: TC_BAND_A / TC_STALL_A are read over this axis only
CROSS_RULES = CROSS_RULES_27
UDIV24_MAX = 1 << 24            # udiv24: numerator below 2^24, divisor 1..2^24
CROSS_ON = True    # the cross-field rules in cal_ok and validate_cal; tests/rev24compat turns them off (2.4 and 2.5 had none)
# Revision 2.6.2: ffcap_le_auth also counts the kv term: ffcap_d[i] + (kv_q16[i] > 0 ? kv_sat : 0) <= auth_d[i] at every
# knot (F(v) + kv_sat bounds the feed-forward, stage_ff). tests/rev261compat turns the kv term off (2.6.1 checked
# ffcap_d[i] <= auth_d[i] only). Without the v8 layout (no kv words) the term is 0.
FFCAP_KV_RULE = True
# Revision 2.6.3 (ERRATA N2): stage_ff saturates the whole feed-forward (capped part plus the kv term) to +-A(v) =
# interp_floor(auth_d, v_raw), flag set or clear, so |FF| <= A(v) <= d_max at every speed. No new word, no new state,
# the block layout unchanged. firmware/gen and proof/suite.py read this line as the 2.6.3 marker.
FF_CLAMP_AUTH = True
# Revision 2.6.4 phase 1 (control/expert_review_2026-12-09 section 4 items 2, 6, 11; DECISIONS 2026-12-09): the output
# rate stays at the stock slew. RL_D_MAX = 5 output units per tick = 1250 units/s x 0.7217 counts per unit = 902
# counts/s, the stock rate (3.6 counts per 4 ms tick) [owner rule: slew stays as stock]. RL_RELEASE_D_MAX = 8, the
# owner-confirmed release (DECISIONS 2026-12-06); the release only moves toward 0, and stock itself drops to 0 in one
# tick on its hard-fault exit (path_next_tick), so a falling ramp is never above stock's own fastest fall. Both are
# code constants: g_ok takes min(word, constant), and the slew monitor (write_slot) checks every slot step against
# RL_D_MAX with G read from stock RAM, outside the law's state. firmware/gen and proof/suite.py read SLEW_MON as the
# 2.6.4 marker.
RL_D_MAX = 5
RL_RELEASE_D_MAX = 8
# Revision 2.7 (ERRATA Q4): stock's own limiter adds ROM 0x56620 = 169490 (Q15 output units) per tick to its main-term
# accumulator [read: image bytes 00029612; notes 10 section 3.11], 5.17245 output units per tick = 933 counts/s. In
# 1/1024 unit that is 169490 / 32 = 5296.56; RL_Q10_MAX = 5296 is the largest integer at or below it. The slot step is
# floor(rl_q10 x GINV / 2^24) slot units (15 at G 344 = 5.039 units = 909 counts/s; 2.6.4: floor(5 x GINV / 2^14) = 14
# = 4.703 units = 849 counts/s [measured on drive 3: 42 slot units per 12 ms frame]). No slot step, and therefore no
# window of steps, is above stock's rate. The monitor's limit is the same constant.
STOCK_SLEW_Q15 = 169490
RL_Q10_MAX = STOCK_SLEW_Q15 >> 5
assert RL_Q10_MAX == 5296
# Revision 2.8 self-check code constants (calibration words cost 17 bytes each in the code window): AT_LIMIT at
# TC_FRAC_Q8 / 256 = 0.70 of the output limit (the exit-trip report's pinned wheels deliver 0.83-0.91), a wrong-way tick
# counts TC_KW, any stall at the limit is plausible at or below TC_V0 = 6 km/h (tyre scrub; the plant has none).
# The hand that explains an error is the HANDS press level hands_t_on (r9a: 10 counts); the wheel approaches when it
# moves toward the reference faster than TC_W = 16 x 0.1245 = 2 deg/s; the straight-ahead band of the direction of
# travel is AST_DB = 3 deg.
TC_FRAC_Q8, TC_KW, TC_V0, TC_W, AST_DB = 179, 2, 12, 16, 3 * A_PER_DEG
# 2.8 round 4 (owner decision on review finding 4): a driver correcting the steering. The LPF driver torque (0xFFF8500C,
# 25.6 per 0x240 count) at 15 counts or more (openpilot's steeringPressed level; law_toff on r9a/r9b) pushing the wheel
# away from the reference against an output toward it holds the self-check counter: no count, no drain. A code
# constant, so no calibration can lower it.
TC_HOLD_T = 15 * 256 // 10   # 384
TC_N_MAX = 250                  # range row of tc_n (1..250): the acceptance table's detection times hold for every block
                                # the cave accepts; tc_ctr <= TC_N_MAX - 1 + TC_KW (state check)
# Revision 2.8: the self-check's error band and plausible-stall tables, A, at the calibration's six speed knots
# (0 / 20 / 40 / 60 / 80 / 120 km/h on every shipped block). Code constants, so no block can widen the band or lower the
# stall angle: 20 / 10 / 5 / 3 / 2 / 1.5 deg and 0 / 40 / 15 / 6 / 4 / 3 deg (study/s12_stall.py: about half the
# smallest stall angle at the limit over the plant family).
TC_BAND_A = (3200, 1600, 800, 480, 320, 240)
TC_STALL_A = (0, 6400, 960, 544, 544, 480)   # revision 2.9: from the cars (corpus + tester drives), 1.5 x below every logged stall at the limit
CODE_TABLES = {"tc_band_a": TC_BAND_A, "tc_stall_a": TC_STALL_A}
# TC_STALL_STUDY (comma-separated six values, A) overrides TC_STALL_A for the trade-off study only (study/s13 "stall");
# gen_consts.py asserts the shipped table.
import os as _os
if _os.environ.get("TC_STALL_STUDY"):
  TC_STALL_A = tuple(int(x) for x in _os.environ["TC_STALL_STUDY"].split(","))
  CODE_TABLES["tc_stall_a"] = TC_STALL_A
TC_CTR_BOUND = TC_N_MAX - 1 + TC_KW
YLD_T_MAX = 768                 # stock's own override level: no hands or H threshold looks above it
BLEND_BOUND = 2 * 3 * (1 << 15) * A_PER_M16 * Q8    # |r_q8 - target x Q8| <= R_Q8_BOUND + clamp < 2 x R_Q8_BOUND
MON_G_MIN, MON_G_MAX = 64, 4096   # the monitor's own G range (the CAL_BOUNDS extremes of g_min and g_max)
MON_LIM_264 = RL_D_MAX << (GINV_SHIFT - SLOT_SHIFT)   # 2.6.4: |step| x G <= RL_D_MAX x 1024
MON_LIM = STOCK_SLEW_Q15 >> 5   # revision 2.7: |step| x G <= 5296 = floor(stock's step x 1024) (see RL_Q10_MAX below)
SLEW_MON = True


def release_ticks_cave(x, rel, dn, latch_n):
  """The cave's release bound in ticks: max(latch_n, ceil(Q16 / dn)) + ceil(x / rel) (0 if rel is 0); dn >= 1."""
  law = max(latch_n, (Q16 + dn - 1) // dn)
  return law + ((x + rel - 1) // rel if rel > 0 else 0)


def cross_field_fail(get, rules=None):
  """get(name, i=0) -> the block's word. rules: the subset to check (negative controls drop one); None = CROSS_RULES."""
  rules = CROSS_RULES if rules is None else rules
  ax = [get("spd_axis", i) for i in range(N_SPD)]
  for r in rules:
    if r == "spd_axis_order":
      if ax[0] != 0 or any(b <= a for a, b in zip(ax, ax[1:])):
        return r
    elif r == "spd_recip":
      for i in range(N_SPD - 1):
        dx, q = ax[i + 1] - ax[i], get("spd_recip_q16", i)
        if dx <= 0 or not q * dx <= Q16 < (q + 1) * dx:
          return r
    elif r == "law_order":
      t0, t1, t2, t3 = (get(f"law_t{k}") for k in range(4))
      if not (t0 < t1 <= t2 < t3 and t1 - t0 >= LAW_MIN_GAP and t3 - t2 >= LAW_MIN_GAP):
        return r
    elif r == "law_slopes":
      sh, fl = get("law_shelf_q16"), get("law_floor_q16")
      for s_, num, den in (("law_s01_q16", (Q16 - sh) << 16, get("law_t1") - get("law_t0")),
                           ("law_s23_q16", (sh - fl) << 16, get("law_t3") - get("law_t2"))):
        q = get(s_)
        if den <= 0 or num < 0 or not q * den <= num < (q + 1) * den:
          return r
    elif r == "ff_knee_recip":
      k, q = get("ff_knee_q8"), get("ff_knee_recip_q24")
      if not 1 <= k <= Q16 or not q * k <= (1 << 24) < (q + 1) * k:
        return r
    elif r == "g_pair":
      if not (get("g_min") <= get("g_max") and get("g_min") * 32 >= get("d_max")):
        return r
    elif r == "release_bound":
      x = (min(get("d_max"), STOCK_TABLE_MAX) * (Q16 if REV27_LAYOUT else get("global_scale_q16"))) >> 16
      if REV27_LAW:
        rel = get("rl_release_d")
        if rel > 0 and (x + rel - 1) // rel > RELEASE_BOUND_TICKS:
          return r
      elif release_ticks_cave(x, get("rl_release_d"), get("law_dn_q16"), get("law_latch_n")) > RELEASE_BOUND_TICKS:
        return r
    elif r == "hand_over":
      if hand_over_ticks(get) > HAND_OVER_TICKS:
        return r
    elif r == "hands_order":
      if get("hands_t_off") > get("hands_t_on"):
        return r
    elif r == "ffcap_le_auth":
      kv = REV261_LAYOUT and FFCAP_KV_RULE        # revision 2.6.2: plus kv_sat where kv_q16 > 0
      if any(get("ffcap_d", i) + (get("kv_sat") if kv and get("kv_q16", i) > 0 else 0) > get("auth_d", i)
             for i in range(N_SPD)):
        return r
    elif r == "cap_le_lock":
      if get("cap_a") > get("lock_a"):
        return r
    elif r == "taper_le_cap":
      if get("taper_zero_a") > get("cap_a"):
        return r
    elif r == "clamp_le_cap":
      if max(get("clamp_row", i) for i in range(ROW_LEN)) * A_PER_TGT > get("cap_a"):
        return r
    elif r == "toff_le_hi":
      if get("law_toff") > get("law_hi"):
        return r
    elif r == "auth_at_limit":
      if any(get("auth_d", i) < min(get("d_max"), STOCK_TABLE_MAX) for i in range(N_SPD)):
        return r
    elif r == "spd_axis_fixed":
      if tuple(ax) != SPD_AXIS_CODE:
        return r
    elif r == "cap_slope":
      for i in range(N_SPD - 1):
        dy, dx = get("auth_d", i + 1) - get("auth_d", i), ax[i + 1] - ax[i]
        slew = SPEED_SLEW_DN_Q15 if dy > 0 else SPEED_SLEW_UP_Q15
        if REV27_LAYOUT:
          if abs(dy) * slew * 1024 > get("rl_q10") * dx * 32768:
            return r
        elif abs(dy) * slew > get("rl_d") * dx * 32768:
          return r
    else:
      raise KeyError(r)
  return None


def cal_getter(cal):
  """get(name, i) over a calibration dict, with the derived words serialise_cal stores."""
  ax = cal["spd_axis"]
  vals = dict(cal, spd_recip_q16=[Q16 // (b - a) if b > a else 0 for a, b in zip(ax, ax[1:])],
              ff_knee_recip_q24=(1 << 24) // cal["ff_knee_q8"] if cal["ff_knee_q8"] > 0 else 0)
  vals["rl_q10"] = rl_q10_of(cal)
  sh, fl = cal["law_shelf_q16"], cal["law_floor_q16"]     # as law_slopes(), which a negative control replaces
  d01, d23 = cal["law_t1"] - cal["law_t0"], cal["law_t3"] - cal["law_t2"]   # (2.6.4 words; unused by the 2.7 rules)
  vals.update(law_s01_q16=((Q16 - sh) << 16) // d01 if d01 > 0 else 0,
              law_s23_q16=((sh - fl) << 16) // d23 if d23 > 0 else 0)

  def get(name, i=0):
    v = vals[name]
    return v[i] if isinstance(v, list) else v
  return get


# ---------------------------------------------------------------------------------------------------------------------
# Revision 2.4: bounds of every calibration field [decision rev 2.4 unless tagged]. (lo, hi, why); lo / hi may be a
# function of the calibration. The upper bounds are about 2x to 4x the largest value any calibration source uses (the
# survey is in REPORT.md 2.4) and far inside the width proof (width_proof.py). Lower bounds keep every monitor on.
MM_TOL16_RANGE = (16, 160)      # 1 .. 10 deg of column; proven 96 (cal_first_drive, 6 deg) and 160 (default)
MM_TICKS_RANGE = (1, 25)        # 4 .. 100 ms; proven 10 and 25. mm_ctr saturates at 255: above 255 the monitor was off
LATCH_TOL16_RANGE = (8, 32)     # 0.5 .. 2 deg; proven 24 and 32
MM_KW_MAX = 3917                # 30 ms of wheel rate (1.5 x the proven 2611 = 20 ms); 0x406A unit = 0.1245 deg/s
MM_KT_MAX = 256                 # 1/256 of |0xFFF8500C|: no calibration uses it (0); at |T| = 5000 it adds 1.2 deg
KV_MAX_Q16 = 8000               # revision 2.6.1: kv_q16 upper bound (20 output units per deg/s of shaper rate)
KV_SAT_MAX = 600                # revision 2.6.1: kv_sat upper bound, output units
LOCK_BOUND_DEG = 490            # revision 2.5.3: upper bound of lock_a (measured stop 486 deg on 0x086, 489 on SAS)
CAP_BOUND_DEG = 480             # revision 2.5.3: upper bound of cap_a and taper_zero_a
def rl_q10_of(cal):
  """The block's rl_q10 word: the calibration's own value, or rl_d << 10 when it has none (None)."""
  v = cal.get("rl_q10")
  return cal["rl_d"] << 10 if v is None else v


CAL_BOUNDS = {
  "flags": (0, FLAG_WOP_LPF | FLAG_FF_CAP, "known bits only"),
  "global_scale_q16": (1, Q16, "<= 100 %"),
  "g_min": (64, 1024, "slot of d_max fits s16 (g_min x 32 >= d_max, checked above); emulator G 344"),
  "g_max": (64, 4096, "garbage guard; GINV >= 4096 keeps rl_slot >= 1 for rl_d >= 4"),
  "d_max": (1, STOCK_OUT_CLAMP, "stock final clamp 0x8A0"),
  "shaper_k1": (1, 2048, "[owner] wn 20 gives 419"),
  "shaper_k2": (0, Q16 // 2, "[owner] zeta 1 gives 10486"),
  "shaper_rate_max_q8": (1, RATE_CAP_Q8, "rev 2.2"),
  "shaper_acc_max_q8": (1, ACC_CAP_Q8, "rev 2.2"),
  "rl_d": (1, RL_D_MAX, "rev 2.6.4: the stock rate is the ceiling (2.6.3: 1..16); [owner] 5 everywhere"),
  "rl_release_d": (0, RL_RELEASE_D_MAX, "rev 2.6.4: the confirmed 8 is the ceiling (2.6.3: 0..64)"),
  "stale_ticks": (2, 25, "100 ms; the owner's value is the ceiling: staleness may only get stricter"),
  "rej_max": (1, 10, "rej is a u8 that only counts to the limit; 3 proven"),
  "auth_step_q16": (1, Q16 // 25, "authority ramp at least 25 ticks (0.1 s); 772 = 85 ticks proven"),
  "law_t0": (0, STOCK_OVR_THRESH, ""), "law_t1": (1, STOCK_OVR_THRESH, ""),
  "law_t2": (1, STOCK_OVR_THRESH, ""), "law_t3": (1, STOCK_OVR_THRESH, ""),
  "law_shelf_q16": (0, Q16, ""), "law_floor_q16": (0, 0, "stock override backstop"),
  "law_dn_q16": (1, Q16, ""), "law_up_q16": (1, Q16, ""),
  "law_hi": (1, STOCK_OVR_THRESH, ""), "law_latch_n": (1, (STOCK_OVR_TICKS + 1) // 2, "rev 2.7: the hand-over latch is mandatory, within half of stock's 375 ticks (2.6.4: 1..92)"),
  "law_toff": (0, STOCK_OVR_THRESH, ""), "law_release_n": (1, 255, "off_ctr saturates at 255"),
  # revision 2.5.3 (owner decision 2026-12-06, red-team N1): the lock-zone words bounded near the measured stop, so a
  # sealed block cannot move the cap or the lock past it. Stop at about 486 deg on 0x086 and 489 on SAS, 64 events on
  # 60 routes, both sides [read control/rev4/REPORT.md section 1]. 2.5.2 and earlier: 640 deg each (LOCK_BOUNDS_25).
  "lock_a": (1, LOCK_BOUND_DEG * A_PER_DEG, "[decision 2026-12-06] measured stop 486-489 deg [read rev4 REPORT 1]"),
  "cap_a": (1, CAP_BOUND_DEG * A_PER_DEG, "[decision 2026-12-06] below the measured stop; <= lock_a (cross rule)"),
  "taper_zero_a": (0, CAP_BOUND_DEG * A_PER_DEG, "[decision 2026-12-06] as cap_a; <= cap_a (cross rule)"),
  "taper_slope_q16": (1, Q16 // A_PER_DEG, "taper at least 1 deg wide; proven 10 (40 deg)"),
  "i_step_max_q16": (1, 32 * Q16, "32 output units per tick; proven 1 and 2, test calibration imax_table 20"),
  "t_freeze": (0, 32767, "0xFFF8500C range"),
  "v_freeze_q8": (0, RATE_CAP_Q8, ""),
  "rate_a2w_q8": (RATE_A2W_Q8 // 2, RATE_A2W_Q8 * 2, "[fitted] 3213, a unit conversion; +-2x"),
  "w_ref_max": (1, 16384, "2 x the largest used (8032)"),
  "ew_sat": (1, 32768, "2 x the largest used (16000)"),
  "e_sat_a": (1, (1 << 17) - 1, "the default (819 deg)"),
  "latch_tol16": (LATCH_TOL16_RANGE[0], LATCH_TOL16_RANGE[1], "reference latch: never switched off"),
  "latch_ticks": (1, 255, "latch_ctr saturates at 255: above it the reference never latches (safe side)"),
  "mm_tol16": (MM_TOL16_RANGE[0], MM_TOL16_RANGE[1], "angle-mismatch monitor: never switched off"),
  "mm_ticks": (MM_TICKS_RANGE[0], MM_TICKS_RANGE[1], "angle-mismatch monitor: never switched off"),
  "mm_kw_q16": (0, MM_KW_MAX, "angle-mismatch rate term"),
  "mm_kt_q16": (0, MM_KT_MAX, "angle-mismatch torque term"),
  "latch_w_max": (0, 32767, "32767 = no still-wheel gate (rev 1 behaviour)"),
  "ff_knee_q8": (1, Q16, ""),
  "kpo_q16": (1, 16 * Q16, "2.9 x the largest used (5.65); rev 2.6.4: > 0, the cascade needs angle feedback"),
  "kff_q16": (0, 8 * Q16, "1.3 x the largest used (6.0)"),
  "kpi_q16": (1, 4 * Q16, "the HOT test calibration's 4.0 (saturates the loop); 28 x the largest proposal (0.14); "
              "rev 2.6.4: > 0, the cascade needs the speed loop"),
  "ki_q16": (0, 4096, "14 x the largest used (295)"),
  "kp_pd_q16": (0, 2 * Q16, "5 x the largest used (0.39)"),
  "kd_pd_q16": (0, Q16, "7 x the largest used (0.14)"),
  "ks_q16": (0, 2 * Q16, "4.4 x the largest used (0.45)"),
  "kf_d": (0, lambda c: c["d_max"], "<= d_max"),
  "i_max_q16": (0, lambda c: c["d_max"] << 16, "<= d_max"),
  "auth_d": (1, lambda c: c["d_max"], "rev 2.3: only tightens"),
  "ffcap_d": (0, lambda c: c["d_max"], "rev 2.3: <= auth_d per knot (checked above)"),
  "seed_n": (SEED_N_MIN, SEED_N_OFF, "rev 2.5 owner brief: 25 (0.1 s) .. 750 (off, stock 3.0 s)"),
  # revision 2.6.1: the kv target-rate feed-forward (ERRATA L1 has the reasons)
  "kv_q16": (0, KV_MAX_Q16, "20 units per deg/s, 1.67 x the proposal's 12; x |v_q8| <= 40960 stays below 2^31"),
  "kv_sat": (0, KV_SAT_MAX, "2 x the proposal's 300; 0.35 x the 0-20 km/h stock ceiling 1724"),
  # revision 2.7
  "rl_q10": (1024, RL_Q10_MAX, "rev 2.7: 1 unit per tick .. floor(stock's 169490 / 32); the stock slew is the ceiling"),
  "eng_q8": (0, 65535, "0 = no engage blend at this knot; 65535 = 400 deg/s"),
  "hands_t_on": (128, YLD_T_MAX, "press level"), "hands_t_off": (0, YLD_T_MAX, "<= hands_t_on (cross rule)"),
  "hands_n_on": (1, 255, "u8 counter"), "hands_n_off": (1, 255, "u8 counter"),
  "h_lo": (128, YLD_T_MAX, "the opposing torque the gain starts to fall at (>= 5 counts)"),
  "h_k_q16": (0, Q16, "gain lost per DRIVER_T unit above h_lo, Q16; 0 = H off; x 1024 stays below 2^31"),
  "h_up_q16": (1, Q16, "gain back per tick (1311 = 0.2 s)"),
  "h_dmin": (0, 64, "demand below this never counts as opposed (no chatter around zero demand); round 4: small, H must not be switched off by it"),
  "h_n": (0, 25, "H persistence, ticks (0 = none, 25 = 0.1 s: the fade is never later than that)"),
  "law_stock_n": (1, 350, "stock's own exit count at which the cave latches (cross rule hand_over bounds it with the release ramp)"),
  # revision 2.8
  "tc_n": (1, TC_N_MAX, "self-check count, ticks (mandatory on 0x0E: 0 refused; at most 1.0 s)"),
  "ast_t": (0, YLD_T_MAX, "assisting torque, DRIVER_T units (0 = off)"),
  "ast_a": (0, 90 * A_PER_DEG, "largest angle past the reference an assisting hand is yielded, A"),
}
# The proven values sit inside: mm_tol16 96..160, mm_ticks 10..25, latch_tol16 24..32, mm_kw 0..2611 (cal_sources).
WIDTH_LIMIT = (1 << 31) - 1
# Revision 2.5.2 and earlier bounds of the three lock-zone words (tests/rev24compat restores them; negative control
# OldLockBounds keeps them).
LOCK_BOUNDS_25 = {"lock_a": (1, 640 * A_PER_DEG, "[open] lock; 640 deg is above any measured column travel"),
                  "cap_a": (1, 640 * A_PER_DEG, "<= lock_a (checked above)"),
                  "taper_zero_a": (0, 640 * A_PER_DEG, "<= cap_a")}
REV24_BOUNDS = True             # tests/rev23compat.py switches the 2.4 validate rules and the v3 reshape off together
REV24_RESHAPE = True
SCRUB_HALFWORDS = 64            # [decision rev 2.5, lead: cost] rolling calibration sum: 64 halfwords per call, the
                                # whole block (2064 halfwords; 2078 in 2.6.1) every 33 calls (132 ms); 2.4: 256, every 9 calls.
                                # 128 (the lead's halving) leaves the worst steering tick at 6050-6220 cycles by the
                                # protocol 2.6 estimate; 64 brings it to 5790-5960. Single-flip bound: 66 calls.
SCRUB_HALFWORDS_24 = 256
RANGE_WORDS_PER_CALL = 8        # [decision rev 2.5] rotating range check: 8 fw_range_table words per call, all 126
                                # every 16 calls (64 ms); 2.4 checked all 126 on every call. Revision 2.6.1: 133 words
                                # (kv_q16 6, kv_sat 1), all every 17 calls (68 ms)
# Revision 2.5: words range-checked BEFORE use on every call that can read them (the rest only by the rotation):
# IO_WORDS are read by intake and feedback on every call (jump budget, staleness, rejection count, reference latch,
# mismatch monitor); STEER_WORDS by the steering path and state_ok, checked on calls that follow an angle-mode call
# (the only calls that can steer [derived: steering needs ARMED, which a stock-mode tick or a gap clears, and a
# STANDBY on the same call leaves req_mode STANDBY]); KNOT_TABLES are checked at the two knots this call's speed
# interpolates between (spd_axis and spd_recip_q16 of that segment checked first).
IO_WORDS_264 = ("d_max", "stale_ticks", "rej_max", "latch_w_max", "latch_tol16", "latch_ticks", "mm_tol16", "mm_kw_q16",
                "mm_kt_q16", "mm_ticks", "g_min", "g_max", "rl_d", "rl_release_d")   # the last four: g_ok, any angle call
IO_WORDS = tuple("rl_q10" if k == "rl_d" else k for k in IO_WORDS_264 if k not in DEAD_28_SCALARS)
STEER_WORDS_264 = ("flags", "global_scale_q16", "shaper_k1", "shaper_k2", "shaper_rate_max_q8",
               "shaper_acc_max_q8", "auth_step_q16", "law_t0", "law_t1", "law_t2", "law_t3",
               "law_shelf_q16", "law_floor_q16", "law_dn_q16", "law_up_q16", "law_hi", "law_latch_n", "law_toff",
               "law_release_n", "cap_a", "taper_zero_a", "taper_slope_q16", "i_step_max_q16", "t_freeze",
               "v_freeze_q8", "rate_a2w_q8", "w_ref_max", "ew_sat", "e_sat_a", "law_s01_q16", "law_s23_q16",
               "ff_knee_recip_q24", "spd_axis", "i_max_q16", "kv_sat")
KNOT_TABLES_264 = ("kpo_q16", "kff_q16", "kpi_q16", "ki_q16", "kp_pd_q16", "kd_pd_q16", "ks_q16", "kf_d", "auth_d",
                   "ffcap_d", "kv_q16")       # revision 2.6.1: kv_q16 (STEER_WORDS: kv_sat)
STEER_WORDS = tuple(k for k in STEER_WORDS_264 if k not in DEAD_27_SCALARS + DEAD_28_SCALARS + DEAD_27_DERIVED) + yld_scalars()
KNOT_TABLES = tuple(k for k in KNOT_TABLES_264 if k not in DEAD_27_TABLES + DEAD_28_TABLES) + tuple(k for k in YLD_TABLES if k not in DEAD_28_YLD)
# Revision 2.4: the derived words the builder computes (not calibration choices), bounded for the cave's range check
# so that a flipped derived word cannot take the arithmetic outside the width proof either.
DERIVED_BOUNDS = {
  "spd_axis": (0, SPEED_MAX_RAW, "knots"),
  "spd_recip_q16": (1, Q16, "floor(2^16 / spacing), spacing >= 1"),
  "law_s01_q16": (0, (Q16 << 16) // LAW_MIN_GAP, "slope with the 3-unit minimum gap"),
  "law_s23_q16": (0, (Q16 << 16) // LAW_MIN_GAP, ""),
  "ff_knee_recip_q24": (1 << 8, 1 << 24, "2^24 / ff_knee_q8, knee 1..2^16"),
}


def fw_range_table():
  """Revision 2.4 (red-team findings 2 and 4): the range check the cave runs on the block at magic init AND on every
  call: every CAL_BOUNDS entry and every DERIVED_BOUNDS entry. [(name, count, lo, hi)], a bound that depends on d_max
  given as None (the cave substitutes the block's d_max, itself checked first). Only single-word ranges: the width
  proof (width_proof.py) uses nothing else, so every call's arithmetic is inside it even with a corrupted block.
  Cross-field rules (law order, release bound, cap slope, F <= A) stay with validate_cal and the builder; a corrupted
  block that breaks only those is caught by the rolling sum within 66 calls (264 ms; 2.4: 17 calls)."""
  out = []
  for name, (lo, hi, _) in list(CAL_BOUNDS.items()) + list(DERIVED_BOUNDS.items()):
    if name not in CAL_OFFSETS:       # seed_n under the 2.4 layout (tests/rev24compat.py)
      continue
    n = CAL_OFFSETS[name][2]
    out.append((name, n, None if callable(lo) else lo, None if callable(hi) else hi))
  return out


def cap_slope_excess(axis, table, rl_d):
  """Revision 2.4: max over falling-cap directions of (cap change per tick at the stock speed slew) - rl_d, as an exact
  fraction (> 0 refused). A rising segment (cap grows with speed) falls when the speed falls: the down-slew applies
  (SPEED_SLEW_DN_Q15 = 0.280 counts per tick [read 0x23CFE]); a falling segment falls when the speed rises: the
  up-slew (0.140 [read 0x23CEA]). Both are per main tick, the cave's call rate. [open: the slew-bypass bit 0x34924
  steps the speed; the cave is then not protected by this rule, only by the rate limiter.]"""
  from fractions import Fraction
  worst = Fraction(-10 ** 9)
  for i in range(len(axis) - 1):
    dy, dx = table[i + 1] - table[i], axis[i + 1] - axis[i]
    slew = SPEED_SLEW_DN_Q15 if dy > 0 else SPEED_SLEW_UP_Q15
    worst = max(worst, Fraction(abs(dy) * slew, dx * 32768) - rl_d)
  return worst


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
              seed_n_cmp=~cal["seed_n"] & 0xFFFF,
              spd_recip_q16=[Q16 // (b - a) for a, b in zip(ax, ax[1:])],
              ff_knee_recip_q24=(1 << 24) // cal["ff_knee_q8"], **({} if REV27_LAYOUT else law_slopes(cal)))
  vals["rl_q10"] = rl_q10_of(cal)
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
  print(f"cal length {CAL_LENGTH} bytes at 0x{CAL_ADDR:X} ({CAL_HEADROOM} bytes free to 0x50000); "
        f"placeholders: {', '.join(placeholders(cal))}")
  print("stock limit (units) at 0/10/20/30/40/50/60 km/h:", [stock_limit(r) for r in (0, 20, 40, 60, 80, 100, 120)])
  for r in (0, 20, 40, 60, 80, 100, 120, 160, 200, 240, 300, 400, 600):
    print(f"  v_raw {r:3d} ({r / 2:5.1f} km/h): clamp {cal['clamp_row'][r] / 10:6.1f} deg, "
          f"jump {cal['jump_row'][r] / A_PER_DEG:6.3f} deg/tick, rate {cal['rate_row'][r] * 1.5625 / Q8:6.1f} deg/s, "
          f"panda {panda_angle_limits(r * 0.5 / 3.6)}")
  print(panda_row()["c"])


if __name__ == "__main__":
  emit_tables()
