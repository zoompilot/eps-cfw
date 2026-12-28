<!--
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
-->

# CAN protocol

How openpilot and the EPS (the power steering unit) talk to each other, as the V6 firmware does it (BUILD `0x16`,
feedback layout 5). If this page and the code disagree, trust the code: `spec/reference_model.py` and `firmware/src/`.
The [glossary](glossary.md) explains the other words.

| ID | Direction | Period | Content |
|---|---|---|---|
| `0x243` | to the EPS | 10 ms | Command: mode and target angle |
| `0x219` | from the EPS | 12 ms | Fast feedback: angle, flags, reason |
| `0x6B3` | from the EPS | 12 ms, right after `0x219` | Slow feedback: one of seven pages |

Every frame has 8 bytes. b0 is the first, and `b3[7:6]` means bits 7 and 6 of b3. Multi-byte fields are big-endian,
signed fields two's complement.

`0x243` is also Mazda's own lane-keep frame, which the camera sends. Ours carries a marker. Whenever the last good frame
had none, the EPS runs Mazda's lane keep. Our controller in the EPS runs once per tick, 4 ms.

## Signs and units

- Positive is left, as for `STEER_ANGLE` in `0x082`.
- SLOT and MOTOR are the exception. They have the motor's sign, so a positive SLOT turns the wheel right.
- Torque is in output units. One unit is 0.7217 counts of `LKAS_EFFECTIVE` in `0x241`.
- SLOT is torque before Mazda's scale factor G: output units = SLOT x G / 1024. G isn't on the bus.
- Speeds are in 0.5 km/h.

## Command: 0x243

| Field | Bits | Value |
|---|---|---|
| CTR | `b0[7:4]` | Counter, 0 to 15. Must differ from the last frame's |
| Request | `b0[3:0]` `b1` | `0x800`, Mazda's zero torque |
| | `b2` | 0 |
| Marker | `b3[7:2]` | 5 (`b3[7:6]` = 0, `b3[5:2]` = 5) |
| MODE | `b3[1:0]` | 1 STANDBY, 2 DRIVE |
| | `b4[7:4]` | 0 |
| TARGET | `b4[3:0]` `b5` `b6[7:6]` | Signed 14 bit, 0.1 deg |
| | `b6[5:0]` | 0 |
| Checksum | `b7` | See below |

With T = TARGET & `0x3FFF`:

```
checksum = ~(CTR + 13 + (MODE << 6) + (T >> 12) + ((T >> 6) & 0x3F) + ((T & 0x3F) << 2)) & 0xFF
```

This is Mazda's checksum with the fixed fields filled in, so it holds only for a frame built as above.

Example: CTR 2, DRIVE, +12.3 deg. T = 123 = `0x07B`. The sum is 2 + 13 + 128 + 0 + 1 + 236 = 380 = `0x17C`, its low byte
`0x7C`, inverted `0x83`. The frame is `28 00 00 16 00 1E C0 83`.

STANDBY with CTR 1 and 0.0 deg is `18 00 00 15 00 00 00 B1`.

### What the EPS does with a frame

| Frame | Effect |
|---|---|
| Wrong checksum, or same CTR as the last frame or the last good one | Ignored, as if it never came |
| Good, but request or `b3[5:2]` differ (a camera frame) | Back to Mazda's lane keep at once. Faults are cleared |
| Marker right, but MODE 0 or 3, or `b4[7:4]` or `b6[5:4]` not 0 | Fault 3 |
| STANDBY | Clears the fault, arms, stores TARGET. No steering |
| DRIVE while armed, no fault | Steers to TARGET, if it passes the jump rule |
| DRIVE while not armed | No steering, reason 2 (or the fault's own) |

Apart from the checksum, our code doesn't look at `b2`, `b3[7:6]` and `b6[3:0]`. Send 0 there.

### Stale commands

After 100 ms without a good frame, in STANDBY or DRIVE, the EPS latches fault 5 and stops steering.

### Jump rule

Each tick adds an allowance, up to 25 ticks' worth. An accepted DRIVE frame spends its distance from the last accepted
target. A frame that asks for more than is left is refused, and the EPS keeps the old target. The third refusal in a row
is fault 4. STANDBY is always accepted and sets the allowance to zero. While the driver has taken over (reason 7), DRIVE
is always accepted too.

### Clamp

The EPS cuts the accepted target to the largest one allowed at this speed, and shows it as TGT_CLAMP. That doesn't count
as a refusal. With CAL_ID `0x3FB6` the numbers are:

| Speed, km/h | up to 9 | 10 | 20 | 30 | 50 | 80 | 120 | 200 |
|---|---|---|---|---|---|---|---|---|
| Jump allowance, deg per tick | 100.6 | 67.4 | 6.5 | 2.4 | 0.9 | 0.4 | 0.3 | 0.2 |
| Largest target, deg | 470 | 470 | 470 | 225.1 | 72.5 | 30.0 | 16.4 | 9.9 |

panda's own limits are tighter, so a sender within them doesn't meet the jump rule, unless panda blocked some of its
frames.

## Starting and stopping

1. Send STANDBY at 100 Hz with TARGET at the measured wheel angle.
2. Mazda's lane keep has to engage first. It wants 1 to 180 km/h for 3.0 s. After a stop, the EPS shortens this to 0.2 s
   if angle frames kept coming.
3. Feedback starts. Until then there is none.
4. Wait for ARMED = 1, REF_LATCHED = 1 and FAULT = 0, then send DRIVE. Its first TARGET is the last STANDBY's.
5. RUNNING = 1: the EPS steers. Its torque builds up over about 0.2 s.

REF_LATCHED means the EPS has matched its motor angle to the steering angle sensor. It needs 0.1 s with the wheel nearly
still and the two angles within 1.5 deg.

STANDBY ends steering and stays armed. The torque goes to zero on a ramp, 0.86 s at most. A camera frame ends steering
too, and Mazda's own request takes over at once. Below 0.5 km/h Mazda's lane keep drops out and takes steering with it
(reason 8).

## Fast feedback: 0x219

| Field | Bits | Meaning |
|---|---|---|
| THETA | `b0` `b1` | Wheel angle, signed, 1/16 deg. 0 until REF_LATCHED |
| REF | `b2` `b3` | Angle the loop tracks now, signed, 0.1 deg. When not steering, the wheel's angle (but not with reason 7) |
| RATE | `b4` `b5[7:4]` | Wheel speed, signed 12 bit, 0.498 deg/s |
| RUNNING | `b5[3]` | 1 = steering (reason 0) |
| REF_LATCHED | `b5[2]` | THETA is valid |
| ARMED | `b5[1]` | A DRIVE frame would be acted on |
| FAULT | `b5[0]` | A fault is latched |
| REASON | `b6[7:4]` | Why it isn't steering, see [Reasons](#reasons) |
| COUNTER | `b6[3:0]` | See below |
| Checksum | `b7` | `~(b0 + ... + b6 + 0x02 + 0x19) & 0xFF` |

The two added bytes are the ID.

Both feedback frames are sent only while Mazda's lane keep is active or fading out and the last good `0x243` was an
angle frame. Otherwise silence is normal. When ARMED falls or a fault latches, a pair is sent on that tick without
waiting for the 12 ms.

### Counter

Both frames of a pair have the same counter. After every silence a new run starts. Its first two pairs have counter 0,
then it goes 1, 2, ... 15, 1, 2, ... Don't rely on seeing both zeros, because a frame can get lost on the bus. If the
EPS can't send because the previous `0x219` is still waiting, it drops the pair and uses the same counter for the next.

## Slow feedback: 0x6B3

Common to every page:

| Field | Bits | Meaning |
|---|---|---|
| LAYOUT | `b0[7:4]` | 5 |
| COUNTER | `b0[3:0]` | As in `0x219` |
| PAGE | `b1[7:5]` | 0 to 6 |
| TGT_CLAMP | `b1[4]` | The target was clamped |
| AT_LIMIT | `b1[3]` | The torque limit holds the wheel short of REF |
| STOCK_CLIP | `b1[2]` | Mazda's limit was the one that cut the torque |
| RL_ACTIVE | `b1[1]` | The torque's rate limit is acting |
| D_SAT | `b1[0]` | The torque demand was cut to the limit |
| SLOT | `b2` `b3` | Last torque request handed to Mazda's code, signed |
| | `b4` to `b6` | The page's own fields |
| Checksum | `b7` | `~(b0 + ... + b6 + 0x06 + 0xB3) & 0xFF` |

Page order: LOOP, MOTOR, LAW, TRIM, MOTOR, LAW, SPEED, IDENT, and again. So MOTOR and LAW come after 36 and 60 ms in
turn, the others every 96 ms. Frames with counter 0 are always IDENT. The first frame with counter 1 has SPEED in place
of LOOP.

| Page | Field | Bits | Meaning |
|---|---|---|---|
| 0 IDENT | BUILD | `b4` | `0x16` |
| | CAL_ID | `b5` `b6` | CRC of the calibration |
| 1 LAW | AUTH | `b4` | Share of the torque in use, 255 = all. Falls when the driver steers |
| | LAW_LATCHED | `b5[7]` | The driver has taken over |
| | SEEDS | `b5[6:0]` | How often the 3.0 s wait was shortened, low 7 bits |
| | DRIVER | `b6` | Driver torque, signed, counts of `0x240` |
| 2 LOOP | I_TERM | `b4` `b5[7:4]` | Integrator, signed 12 bit, output units |
| | D_PRE | `b5[3:0]` `b6` | Torque demand before the limit, signed 12 bit, output units |
| 3 MOTOR | MOTOR | `b4` `b5` | Mazda's motor command, signed, output units, one tick old |
| | SHAPER_CLAMP | `b6[0]` | REF is braking into or held at the clamp |
| | HANDS | `b6[2:1]` | 3 = the driver has taken over, else 0 |
| | DRV_OPPOSE | `b6[3]` | The driver pushes against the torque |
| | SET_BAD | `b6[4]` | The car's assist setting isn't usable: no steering |
| | FINE_BAD | `b6[5]` | The motor angle's fine part isn't usable |
| | ASSIST | `b6[6]` | The driver pushes along with the torque |
| | LIMP | `b6[7]` | Mazda's reduced-assist flag |
| 4 TRIM | TRIM | `b4` `b5` | Learned angle correction, signed, 1/4096 deg, 1 deg at most |
| | LEARN | `b6[0]` | Learning on this tick |
| | SET | `b6[4:1]` | Assist setting 1 to 10, 0 = invalid. 15: `b4` `b5` hold a timer instead of TRIM |
| | | `b6[5]` | 0 |
| | MODE | `b6[6]` | Mazda's firmware is in a backup mode: no steering until restart |
| | SERVICE | `b6[7]` | A service tool is active: no steering |
| 5 SPEED | SPEED_BAD | `b4[7]` | The EPS doesn't trust its speed |
| | SUBST | `b4[6]` | It uses its fixed substitute, 100 km/h |
| | WARNING | `b4[5]` | At the torque limit with the wheel past REF for a while. Information only |
| | | `b4[4]` | 0 |
| | SPD_TARGET | `b4[3:0]` `b5[7:2]` | Speed received, 0 to 600 |
| | SPD_USED | `b5[1:0]` `b6` | Speed in use, 0 to 600 |
| 6 LIMIT | SET | `b4` | Assist setting, as on TRIM |
| | ENV_K | `b5` | Slope of the torque fade past the clamp, 0 = fade off |
| | RAISED | `b6[0]` | The higher torque limit is allowed on this setting |
| | C6_OK | `b6[1]` | The raised-torque calibration has passed its check |
| | ZONE | `b6[2]` | The fade past the clamp acted since the last LIMIT page |
| | TWIN | `b6[3]` | The second angle check refused a torque since the last LIMIT page |
| | RELEASE | `b6[5:4]` | 3 = the faster release ramp, else 0 |
| | RATE | `b6[6]` | The wheel turns faster than 1.5 times REF's speed limit plus 5 deg/s |
| | HAND_LIMIT | `b6[7]` | The higher limit is paused after a driver override |

LIMIT and the timer (0.8 us steps) borrow turns from TRIM. Of every eight TRIM turns in a run, the 4th and 6th are LIMIT
and the 8th is the timer.

THETA is the angle the EPS steers by. It includes TRIM, which fades in from 40 to 55 km/h.

## Reasons

| Code | Name | Meaning | Ends |
|---|---|---|---|
| 0 | STEERING | | |
| 1 | NO_REQUEST | Last frame was STANDBY | With DRIVE |
| 2 | MODE_SWITCH_PENDING | DRIVE without a STANDBY since the last stop | With STANDBY |
| 3 | PROTOCOL | Malformed angle frame | With STANDBY |
| 4 | JUMP | Three targets refused in a row | With STANDBY |
| 5 | STALE | No good frame for 100 ms | With STANDBY |
| 6 | ANGLE_INVALID | Angle not latched, sensor invalid, or the two more than 2.25 deg apart at the start | By itself |
| 7 | AUTHORITY_ZERO | The driver has taken over | By itself, 0.1 s after the hand lets go |
| 8 | STOCK_INHIBIT | Mazda's lane keep isn't active, or MODE, SERVICE or SET_BAD | With STANDBY, once the cause is gone |
| 9 | ANGLE_MISMATCH | Motor angle and steering sensor drifted apart | With STANDBY |
| 10 | CAL_INVALID | Calibration damaged, or Mazda's scale factor for the torque request outside 128 to 1024. Before steering starts also: the pointer to our angle limit is wrong. FAULT can be 0 | Calibration: at restart. The others: by themselves |
| 11 | SPEED_INVALID | Speed not trusted | By itself |
| 12 | CALL_GAP | Mazda's code skipped the controller. Counter 0, one frame | With STANDBY |
| 13 | STATE_FAULT | The controller's memory was damaged and is set up again. One frame | With STANDBY |
| 14 | SLEW | A torque check refused the value | With STANDBY |
| 15 | TRACK_FAULT | The wheel didn't follow, ran away, or the torque's second calculation differed | First: with STANDBY. Second: at restart |

- 3, 4, 5, 9, 14 and 15 are latched: FAULT = 1, ARMED = 0. A camera frame clears them too, but not the second 15.
- 6, 7 and 11 leave ARMED = 1. The EPS steers again without a new STANDBY.
- "With STANDBY" means one good STANDBY frame, then DRIVE.
- Reason 8 lasts until restart if MODE is set, or if a memory check has set Mazda's own lane-keep fault. Power assist
  stays on.
- With 10, 12 and 13 the torque goes to zero at once, and with 14 if the controller's own value was refused. The others
  use the ramp.

openpilot is stricter than the EPS: after 14 or 15 it doesn't steer again until the car is restarted.

## Identification

| What | Where | V6 |
|---|---|---|
| Layout | Every `0x6B3`, `b0[7:4]` | 5 |
| BUILD | Page IDENT | `0x16` |
| CAL_ID | Page IDENT | `0x3FB6`, or `0x1A15` for the first V6 release |
| Software ID | Diagnostic read of ID `F188` | `KSD5+3210X+D+00` |

Mazda's own ID is `KSD5-3210X-C-00`. The `+` marks a modified image and the letter `D` a V6. Older angle firmware has
`+` and `C`. BUILD names the code, CAL_ID the tune. Accept only pairs you know.

## Rules for a sender

- Send every 10 ms, always with a new CTR. When you take over from the camera, don't start with the CTR it sent last.
- Send DRIVE only on fresh feedback with ARMED, REF_LATCHED and no FAULT, from a known BUILD and CAL_ID.
- Keep TARGET at the measured angle in STANDBY, and move it in steps the limits allow in DRIVE.
- To stop, send STANDBY. If your DRIVE frames were blocked on the way, send STANDBY before the next one.
- After a reason marked "With STANDBY", send STANDBY until ARMED is 1 again. A 15 that is still there after 0.3 s of
  STANDBY is the second one.

## Rules for a receiver

| Check | Value |
|---|---|
| Feedback is fresh | Two frames in sequence. The first may have counter 0 |
| `0x219` is too old to steer on | panda: 48 ms. openpilot: 100 ms |
| No RUNNING after DRIVE | Give up after 0.1 s. With reason 6 after 1 s, or 3 s with a hand on the wheel |
| SPEED page too old | 1 s |
| Flags on MOTOR and TRIM too old | 0.25 s |

These are openpilot's values. Refuse the EPS for the rest of the drive if you see another layout, an unknown BUILD or
CAL_ID, page 7, counter 0 on a page other than IDENT, reason 10, or reason 12 with ARMED = 1 or a counter other than 0.
