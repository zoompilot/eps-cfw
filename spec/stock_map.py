"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

What we know about the stock KSD5 firmware: the RAM cells the patch reads or writes, the ROM tables and gates it works
with, and the few stock bytes it changes. consts.py re-exports every name here, so `import consts as C` is enough.

Addresses are for the stock image with SHA-256 a7cb3861d8477bf17005695272feeb0a875b9ddba7be82d2e68b6358f7d6528c.
Everything is big-endian. "m-sign" in a comment means the firmware's own sign, which is the opposite of the steering
angle's sign in opendbc (STEER_ANGLE, message 0x082). "Output units" are the units of the LKAS torque request inside
the EPS; one unit is 0.7217 counts of message 0x241.
"""

# ---- the main loop -------------------------------------------------------------------------------------------------
# The main tick is 4 ms: 5000 counts of TCNT_1, a free-running u16 timer at 1.25 MHz (0.8 us a count, wraps every
# 52.4 ms).
TICK_CNT = 5000
TCNT_1 = 0xFFFF8386
TICK_T0 = 0xFFF8B110        # u16 TCNT_1 at the start of the current main tick, stored at 0x3C5EC. The wait loop leaves
                            # only after 5000 counts, so two values in a row differ by the length of the tick.
TICK_C50 = 0xFFF8B112       # u8 counts 49, 48 .. 0, 49, one step per main tick; 0 at boot
TICK_C50_PERIOD = 50
CRC_PTR_B = 0xFFF84DA4      # u32 pointer of the background CRC over 0x10000..0x1FFFF: +32 per main loop pass, then
CRC_B_LO = 0x10000          # back to 0x10000. The patch uses it as a pass counter that a long gap can't alias.
CRC_B_STEP = 32
CRC_B_HI = 0x1FFE0          # not settled whether the pointer reaches this value: both possible wraps are accepted
CRC_B_PERIOD = (CRC_B_HI - CRC_B_LO) // CRC_B_STEP + 1

# ---- message 0x243 (LKAS request) after stock's parser 0x481C6 -----------------------------------------------------
P = 0xFFF8A0A8
P_CTR = P + 0x00            # u8 counter, byte 0 >> 4
P_REQ = P + 0x02            # u16 LKAS_REQUEST, 12 bits
P_B2 = P + 0x04             # u8 byte 2 >> 6; P+5 = (byte 2 >> 3) & 7, P+6 = byte 2 & 7
P_P7 = P + 0x07             # u8 byte 3 >> 6
P_P8 = P + 0x08             # u16 (byte 3 & 0x3F) << 6 | byte 4 >> 2
P_PA = P + 0x0A             # u16 (byte 4 & 3) << 10 | byte 5 << 2 | byte 6 >> 6
P_PC = P + 0x0C             # u8 (byte 6 >> 4) & 3
P_CHK = P + 0x0D            # u8 byte 7
P_PREV_CTR = P + 0x0E       # u8 the previous counter
P_ERR = P + 0x12            # u8 error bits, below; keeps its last value on ticks without a frame
P_P13 = P + 0x13            # u8 (byte 6 >> 3) & 1
P_RX = P + 0x14             # u8 bit 0x40 is set on a tick with a new frame and cleared on one without
P_ERR_CTR_REPEAT = 0x80
P_ERR_CHECKSUM = 0x40
P_RX_NEW = 0x40

# ---- stock LKAS state ----------------------------------------------------------------------------------------------
LK_STATE = 0xFFF85C20       # u8 state machine; 6 = torque on
LK_TORQUE_ON = 0xFFF85C21   # u8 torque-on flag
LK_VARIANT = 0xFFF85050     # u8 variant, 1..4 valid
FAULT_WORD = 0xFFF81048     # u16; any bit of FAULT_MASK makes stock zero its LKAS output
FAULT_MASK = 0x0600
FAULT_LKAS = 0x200          # the bit stock's own LKAS monitor sets: state 7, LKAS output 0, power assist stays on

# ---- speed (message 0x202, 0.5 km/h per count) ---------------------------------------------------------------------
# Stock keeps a target (the received speed) and slews the speed it uses toward it. If 0x202 goes silent the speed is
# held for about 1 s; after 250 calls the target becomes 200 (100 km/h) and SPEED_BAD is set. SPEED_BAD is also set
# outside the supply voltage window (about 9 to 16 V). It reads 0 before the first frame after a reset, so 0 means "no
# reason to distrust the speed", not "a speed was received". Panda checks the same field of the same message.
SPEED = 0xFFF8A13E          # s16 the speed stock uses, 0..600
SPEED_TARGET = 0xFFF8A13A   # s16 the speed before the slew
SPEED_BAD = 0xFFF8A168      # u8 1 = the speed is not trusted on this tick
SPEED_MAX_RAW = 600
SPEED_SUBST_RAW = 200
SPEED_SLEW_UP_Q15 = 0x11EB  # 0.140 counts per tick
SPEED_SLEW_DN_Q15 = 0x23D7  # 0.280 counts per tick

# ---- angles, wheel speed, driver torque ----------------------------------------------------------------------------
M_REL = 0xFFF8434C          # s16 motor angle, 1/16 deg, relative to the start of the ignition cycle, m-sign
M_ABS = 0xFFF8431C          # s16 absolute motor angle, 1/16 deg, m-sign; refreshed every 12 ms
ABS_OK_B = 0xFFF8431B       # the absolute angle is available when this u8 is not 0,
ABS_OK_W = 0xFFF842D4       # this u16 is not 0 (it is the confidence of the coarse angle),
ABS_BAD_B = 0xFFF84328      # and this u8 is not 1
M_OFFSET = 0xFFF842D2       # s16 offset of the coarse absolute angle: M_REL - M_OFFSET
FINE_BAD = 0xFFF8432E       # u8 not 0: the fine zero failed its plausibility check (more than 25 deg)
SAS = 0xFFF8A15E            # s16 steering angle from message 0x082, 1/16 deg, opendbc's sign
SAS_INVALID = 0xFFF8A160    # u8 1 = invalid
MOTOR_W = 0xFFF8406A        # s16 motor speed, 0.1245 deg/s of the column per count (fitted on drives), m-sign;
                            # stock clamps it to +-24000
SPD_SCALE, SPD_SCALE_OK = 0xFFF84A7E, 8853      # u16 the scale of MOTOR_W and its right value. Written once at start as
                                                # (11250 << 16) / the ROM word at 0x55104
DRIVER_T = 0xFFF8500C       # s16 low-passed driver torque, 25.6 per count of message 0x240 (256 = 1 Nm), m-sign

# ---- the LKAS output path ------------------------------------------------------------------------------------------
SLOT = 0xFFF85094           # s16 stock's feedback term of the LKAS output. The patch puts its torque here.
G_ADDR = 0xFFF84A7C         # s16 gain G, set at start: output units = SLOT x G / 1024. 344 in the emulator
FADE_STATE = 0xFFF85055     # u8 stock's fade-in, 0..3
FADE_GAIN = 0xFFF85056      # s16 0..0x400
FADE_INTEG = 0xFFF85058     # s32 0..0x2000000
FADE_FULL_GAIN = 0x400
FADE_FULL_INTEG = 0x2000000
BUZZ_FLAG = 0xFFF8505D      # u8 stock also runs the output path while this is not 0
RQ_CELL = 0xFFF85066        # s16 stock's own request after its map, and
DAMP_CELL = 0xFFF850C0      # s16 its damping term. Both are read by the output function 0x4A43A only.
STOCK_LKAS_OUT = 0xFFF85038
FORBIDDEN_WRITES = (STOCK_LKAS_OUT, 0xFFF8503C)     # stock's output and its fault-zeroed copy: never ours to write
STOCK_OUT_CLAMP = 0x8A0     # 2208, the last clamp in stock's output function
MOTOR_CMD = 0xFFF850DE      # s16 the motor command: the LKAS term of the previous tick plus stock's own assist

# Stock limits the LKAS term by speed, with one table in the application and a copy in its monitor. The output function
# interpolates the table and stores the result here after the patch has run, so the patch reads the previous tick's.
STOCK_LIM = 0xFFF8504E      # s16 output units
STOCK_LIM_AXIS = (20, 40, 60, 80, 100, 120, 160, 200, 240)              # ROM 0x5665A, 0.5 km/h
STOCK_LIM_VALS = (1724, 1724, 1552, 1379, 862, 862, 862, 862, 862)      # ROM 0x5666C
STOCK_LIM_RESET = 0x6BC     # 1724, written at start and at a reset of the LKAS controller
STOCK_TABLE_MAX = 1724
ROM_LIM_KNOT = 0x5666C + 2 * 4      # the fifth table value: 862 in the stock table, more in the raised one


def rom_line_fw(axis, vals, v_raw):
  """The word stock computes from a speed table (axis, vals), to the unit. The slope of each segment is
  (dy << 15) / dx truncated toward zero, and the step from the lower knot is rounded down, so on a falling segment the
  result can be 1 unit above the exact line. The builder and the emulator checks call this function too."""
  v = max(-SPEED_MAX_RAW, min(SPEED_MAX_RAW, v_raw))
  if v < axis[0]:
    return vals[0]
  for i in range(len(axis) - 1):
    if v < axis[i + 1]:
      dy, dx = vals[i + 1] - vals[i], axis[i + 1] - axis[i]
      step = ((v - axis[i]) * ((abs(dy) << 15) // dx)) >> 15
      return vals[i] + (step if dy >= 0 else -step)
  return vals[-1]


def rom_line_floor(axis, vals, v_raw):
  """The same table, rounded down everywhere: at most 1 unit under rom_line_fw."""
  v = max(-SPEED_MAX_RAW, min(SPEED_MAX_RAW, v_raw))
  if v < axis[0]:
    return vals[0]
  for i in range(len(axis) - 1):
    if v < axis[i + 1]:
      return vals[i] + (vals[i + 1] - vals[i]) * (v - axis[i]) // (axis[i + 1] - axis[i])
  return vals[-1]


def stock_limit_fw(v_raw):
  """Stock's torque limit at a speed, as the firmware computes it."""
  return rom_line_fw(STOCK_LIM_AXIS, STOCK_LIM_VALS, v_raw)


def stock_limit(v_raw):
  """Stock's torque limit at a speed, rounded down."""
  return rom_line_floor(STOCK_LIM_AXIS, STOCK_LIM_VALS, v_raw)


# Stock's rate limiter adds this much per tick, Q15 output units: 5.17 units a tick, 933 counts of 0x241 per second.
STOCK_SLEW_Q15 = 169490

# Stock's hand-over to the driver (0x4AD8A): the low-passed |driver torque| above 768 (3 Nm) against the LKAS torque
# for 375 ticks (1.5 s) ends LKAS. The patch reads the counter and hands over earlier by itself.
STOCK_OVR_THRESH = 768
STOCK_OVR_TICKS = 375
STOCK_OVR_CNT = 0xFFF85C76  # u16 +1 per opposing tick, 0 on any other; updated before the patch runs

# ---- modes in which the patch must not steer -----------------------------------------------------------------------
ALLOWED = 0xFFF848BE        # s16 the motor torque stock allows now (temperature, voltage, stall), 8868 = all
REQ_WORD = 0xFFF8A878       # u16 motor test requests; LIMP_BIT clamps the motor command to +-388
LIMP_BIT = 0x200
REQ_TEST = 0xFFF8A87C       # u16 the same from CCP, before the latch
MIDPT_ARM = 0xFFF8A887      # u8 the torque midpoint learner is armed (only CCP can do that)
MODE_E0 = 0xFFF813E0        # u8 not 0: the motor runs on two phases
MODE_E45 = 0xFFF813E4       # u16 two flags: torque sensor on one channel; motor angle sensor lost
SVC_FCFD = 0xFFF8A4FC       # u16 two flags: CCP control, UDS routine FE10. Both select a service assist without monitors
SVC_A45A = 0xFFF8A45A       # u8 not 0: a configuration write is pending, or the configuration is erased
UDS_SESSION = 0xFFF8AAC1    # u8 the diagnostic session; 0x10 = default
UDS_DEFAULT = 0x10
CCP_FLAGS = 0xFFF80010      # u8; CCP_CONNECTED is set while a CCP tool is connected
CCP_CONNECTED = 0x20
CCP_UNLOCK = 0xFFF8029D     # u8 the CCP resources that are unlocked; 0 = none
CONFIG_WORD = 0xFFF8A47C    # u32 the decoded configuration
CONFIG_ERASED = 0xFFFFFF
# The assist set (1..10) stock chose from the configuration for this car. Two offsets are derived from it.
SET_ID = 0xFFF8A480         # u32 1..11; 11 = the service set
SET_MAX = 10
ASSIST_MODE = 0xFFF8A484    # u8 bit 0: the set has been decoded
SET_OFF_A488 = 0xFFF8A488   # u32 (set - 1) x SET_STRIDE_A488
SET_OFF_A490 = 0xFFF8A490   # u32 (set - 1) x SET_STRIDE_A490
SET_STRIDE_A488 = 0x300
SET_STRIDE_A490 = 0x80

# ---- CAN transmit --------------------------------------------------------------------------------------------------
# can_transmit(handle) either stores the handle in its pending word and loads the mailbox, or refuses (bus off, group
# disabled or mailbox busy). A refused frame is dropped, never queued. The two handles below belong to a stock
# measurement sender that only a CCP tool can start.
CAN_TRANSMIT = 0x38AA4
TX_HANDLE_FAST, TX_HANDLE_SLOW = 2, 1
TX_BUF = {TX_HANDLE_FAST: 0xFFF8AB28, TX_HANDLE_SLOW: 0xFFF8AB20}     # 8 bytes each
TX_PEND = {TX_HANDLE_FAST: 0xFFF8A966, TX_HANDLE_SLOW: 0xFFF8A968}    # u16, written by can_transmit on accept
TX_ID_TABLE = 0x42C74       # u16 per handle: the 11-bit ID << 2. can_transmit reads it on every send.

# ---- the engage delay ----------------------------------------------------------------------------------------------
# Stock lets LKAS engage only after 750 ticks (3 s) in state 3 with 1 to 180 km/h and three bytes of message 0x211 at 0;
# any miss starts the count again. LKAS drops back to state 3 when the car stops, so stop-and-go costs 3 s each time.
DEB_CTR = 0xFFF85C6E        # u16 the counter
DEB_FLAG = 0xFFF85C6C       # u8 counter >= 750
DEB_LIMIT = 750
DEB_LIMIT_ROM = 0x56438     # the ROM word that holds the limit. We don't change it, the builder checks it.
F211 = (0xFFF8A17A, 0xFFF8A17B, 0xFFF8A17C)
GATE_SPEED_MIN = 2          # 1 km/h
GATE_SPEED_MAX = 360        # 180 km/h
DROP_SPEED = 1              # LKAS leaves state 5 or 6 when the speed is under this

# ---- the stock bytes the patch changes -----------------------------------------------------------------------------
HOOK_LITERAL = 0x490CC      # stock's pointer to its LKAS output function; the patch puts its own entry here
LKAS_OUTPUT = 0x4A43A
SEED_HOOK_LITERAL = 0x48C00     # stock's pointer to the start-up qualification; the engage-seed entry goes here and
SEED_HOOK_STOCK = 0x4B734       # calls the stock function first
SEED_CALL_SITE = 0x48B3A        # the only call through that pointer
TX_ID_SITE = TX_ID_TABLE + 2 * TX_HANDLE_FAST
TX_ID_STOCK = bytes.fromhex("1AC8")                 # 0x6B2 << 2
TX_ID_PATCH = (0x219 << 2).to_bytes(2, "big")
# One character of the software ID (UDS F188) turns from "-" to "+", so a tester can see that the EPS is patched.
SWID_PATCH_ADDR = 0x37ED7
SWID_STOCK_BYTE = 0x2D
SWID_PATCH_BYTE = 0x2B
SWID_F188 = b"KSD5+3210X+C+00"
# (address, stock bytes, what changes). None: a checksum the builder works out again.
STOCK_BYTES_CHANGED = (
  (SWID_PATCH_ADDR, bytes([SWID_STOCK_BYTE]), "software ID: one separator character, 0x2D -> 0x2B"),
  (TX_ID_SITE, TX_ID_STOCK, "transmit ID table, handle 2: 0x6B2 -> 0x219 (ID << 2)"),
  (SEED_HOOK_LITERAL, bytes.fromhex("0004B734"), "engage-seed hook: pointer to the patch's engage-seed entry"),
  (HOOK_LITERAL, bytes.fromhex("0004A43A"), "main hook: pointer to the patch's main entry"),
  (0x5FF80, None, "16-bit start-up sum word over 0xC000-0x5FF7F"),
)
# Words that must still read their stock value in the patched image: the engage limit, and a record table entry that
# looks like a pointer into the patch's area but isn't one.
PINNED_STOCK_WORDS = ((DEB_LIMIT_ROM, bytes.fromhex("02EE")), (0x42FEC, bytes.fromhex("0004F000")))
