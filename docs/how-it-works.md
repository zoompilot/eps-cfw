<!--
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
-->

# How it works

The steering loop runs inside the EPS, next to the motor and its sensors. openpilot sends an angle 100 times a second,
and the EPS works out the torque for it 250 times a second.

Words that are new to you are in the [glossary](glossary.md).

## What the EPS does as Mazda ships it

The motor adds to what your hands do. How much depends on speed and on the assist setting, one of ten tables that the
car's own configuration picks.

Lane keep comes on top. The camera sends a torque request in CAN frame `0x243`, and the EPS adds it to the assist. On
the way it cuts the request to a limit that falls with speed, lets it change only so fast, and keeps a second copy of
those limits to check itself. It starts from 1 km/h, after 3 seconds, and stops under 0.5 km/h. When you steer against
it with 3 Nm for 1.5 seconds, it lets go.

## What the patch adds

A second way to use the same frame. When `0x243` asks for zero torque and carries our marker, its spare bits hold a
target angle. Our controller then writes the torque request, in the place where Mazda's code expects it. Everything
after that place is Mazda's: the limits, the monitor, the motor control.

A frame without the marker puts Mazda's lane keep back at once.

![The loop: target angle, limit, smoothing, angle error, wheel speed error, torque limit, your hand, and into Mazda's torque request. The measured angle and speed come back from the motor.](img/loop.svg)

There are two loops, one inside the other. The outer one turns the angle error into a wheel speed. The inner one turns
the error in wheel speed into torque. A third part, the feed-forward, adds the torque that holding this angle usually
takes, so the loops only have to correct the rest.

## One tick, step by step

One tick is 4 ms. Mazda's main loop calls us just before its own lane keep output runs, and only while Mazda's lane keep
is active or fading out. The Python model in `spec/reference_model.py` has a method for each step, mostly with the same
name as the C function.

| Step | What happens | Function | File in `firmware/src/` |
|---|---|---|---|
| 1 | Mazda's code jumps to our entry. The controller reads its inputs once, so its steps see the same values. Some checks read them again later | `cave_entry`, `snapshot` | `entry_main.S`, `controller.c` |
| 2 | Is our memory intact, is the calibration sound, did the last call come 4 ms ago? | `stage_magic`, `scrub_v6`, `stage_ticks`, `state_ok_v53` | `controller.c`, `safety_checks.c` |
| 3 | Is the EPS in its normal state: motor mode, no service tool, a valid assist setting? | `stage_v53` | `safety_checks.c` |
| 4 | Read the last `0x243` frame. Take over its target, or refuse it | `stage_intake` | `controller.c` |
| 5 | Work out the wheel angle from the motor's sensor and compare it with the car's | `feedback_v53`, `stage_feedback` | `safety_checks.c`, `controller.c` |
| | *Without our marker we don't steer: it goes on at step 16, where Mazda's request is held to Mazda's old torque line* | | |
| 6 | May we steer? If not, the torque goes to zero on a ramp | `stage_gate`, `gate_to_zero` | `controller.c` |
| 7 | The most torque for this speed, and the largest angle | `d_limit_v6`, `stage_clamp_v6` | `safety_checks.c`, `raised_torque.c` |
| 8 | Smooth the target | `stage_shaper` | `controller.c` |
| 9 | Angle error to wheel speed to torque. Count how long the wheel runs away from the target | `stage_loop`, `stage_ff`, `taper_v6` | `controller.c`, `raised_torque.c` |
| 10 | Work out the torque a second time, in another way | `sec_check` | `safety_checks.c` |
| 11 | Turn it down at the start of steering, and for your hand | `stage_authority`, `stage_law` | `controller.c` |
| 12 | Limit the torque and how fast it changes | `stage_output` | `controller.c` |
| 13 | Does the wheel follow? | `track_check` | `controller.c` |
| 14 | Write the torque request, if a separate check of its speed of change agrees | `write_slot`, `slew_ok_v6` | `controller.c`, `raised_torque.c` |
| 15 | Build the feedback frames | `stage_telemetry` | `controller.c` |
| 16 | Read the torque request back and check it | `write_permit_v6` | `safety_checks.c` |
| 17 | Send the frames and jump on into Mazda's output code | `tx_send` | `controller.c` |

`fw_tick_body_v53` in `safety_checks.c` calls steps 2 to 6 and 15 in this order, and `steer` in `controller.c` calls
steps 7 to 14. What each check does when it trips is in [safety.md](safety.md).

There is a second, much smaller entry: `cave_entry` has a twin called `seed_entry` (`entry_engage.S`, `engage_seed.c`).
After a stop, Mazda's lane keep waits 3 seconds at 1 km/h or more before it starts again. In angle mode this routine
shortens the wait to 0.2 seconds.

## The wheel angle

The motor's own angle sensor is fine and fast, but it doesn't know where straight ahead is. So the EPS copies that once
from the car's steering angle sensor (`0x082`), when the wheel is nearly still and both have agreed within 1.5 deg for
0.1 seconds.

The copy can be a little off. From 55 km/h (34 mph), with the wheel still and no hand on it, the EPS slowly learns the
difference, 1 deg at most. It uses it fully from 55 km/h, partly down to 40 km/h (25 mph), and not at all below that.
The checks that compare the two sensors use the angle without this correction.

## Torque and its limits

![Highest lane keep torque by speed. Mazda: 100 % up to 12 mph, then falling to 50 % at 31 mph and above. This firmware: 107 % up to 12 mph, falling to 70 % at 28 mph and to 50 % at 65 mph.](img/torque.svg)

| mph | km/h | Mazda | This firmware |
|---|---|---|---|
| up to 12 | up to 20 | 100 % | 107 % |
| 25 | 40 | 80 % | 82 % |
| 28 | 45 | 65 % | 70 % |
| 31 | 50 | 50 % | 69 % |
| 37 | 60 | 50 % | 67 % |
| 65 and up | 105 and up | 50 % | 50 % |

100 % is Mazda's highest lane keep limit, 1724 of the EPS's own output units. The line is `ceil6` in
[`spec/calibration.py`](../spec/calibration.py).

It's a ceiling. The loop only asks for what the angle needs, and the angle limits don't go up with it. So the car can
hold a turn better, but openpilot can't ask for a sharper one.

These limit the torque as well:

- **How fast it changes.** It rises as fast as Mazda's lane keep does, 5.17 units a tick. From zero to the most it may
  use takes 1.4 seconds at low speed, 0.9 at 37 mph and 0.7 on the highway. When steering ends, it is back at zero
  within 0.9 seconds.
- **The edge of the allowed angle.** From 40 to about 110 km/h, torque that pushes the wheel further out fades to zero
  just past the largest allowed angle.
- **Near the lock.** Torque that pushes outward fades from about 430 deg and is zero at 470 deg.
- **Mazda's table and its copy.** Both are raised, a little above our line, or Mazda's own code would cut our torque.
  With Mazda's lane keep, the camera's request is held to Mazda's old line (`camera_v6`).
- **What Mazda has on top:** its absolute cap (128 % on this scale) and its motor protection, both unchanged.

## Your hand

Push against it, and it gives way almost at once. The harder you push, the less torque it asks for, down to none. Keep
pushing, and it hands over completely, before Mazda's own override would act. Let go, and the torque comes back.

Help it in a turn, and it doesn't push against you, as long as the wheel isn't too far past the target.

After it has given way, the extra torque stays off until the wheel is back at the target and nearly still. Until then it
has Mazda's limit.

The numbers are in [safety.md](safety.md#your-hand).

## The checks

Every tick checks the message, the speed, the angle sensors, whether the wheel follows, the EPS's own state, our memory
and our output. Some checks only pause the steering until the input is good again. After others it stays off until the
car is restarted: openpilot sees to that, and for some of them the EPS too. The list with thresholds is in
[safety.md](safety.md).

## CAN

openpilot sends `0x243` with mode and target angle. The EPS answers with `0x219` (angle, state, reason) and `0x6B3`
(details, in turns), each every 12 ms. Every bit is in [protocol.md](protocol.md).

## In the flash

![The flash from 0 to 0x5FFFF with the boot block at the start and our four regions at 0x479F0, 0x4BB00, 0x574B0 and 0x5B1DC.](img/flash-map.svg)

Our code is 20.0 KB and the calibration 4.1 KB, in space that Mazda left erased.

| Region | Space for code | Calibration | Source |
|---|---|---|---|
| 1 | `0x4BB00` to `0x4EFFB` | `0x4F00C`, 4084 bytes | `controller.c`, `engage_seed.c`, `arith.c`, the two entries, `stage_clamp_v6` |
| 2 | `0x5B1DC` to `0x5BFE3` | `0x5BFE4`, 12 bytes: which checks are on, which assist settings may steer | `safety_checks.c` |
| 3 | `0x574B0` to `0x57B9F` | `0x57BA0`, 72 bytes: the torque ceiling | `raised_torque.c` |
| 4 | `0x479F0` to `0x47FFF` | | `d_limit_v6` and `sec_check` of `safety_checks.c` |

These bytes of Mazda's are changed:

| Address | Size | What |
|---|---|---|
| `0x1D11A` | 36 bytes | Torque limit by speed, the copy that Mazda's monitor uses |
| `0x1FFE4` | 4 bytes | Checksum (CRC-32) over the area with that copy |
| `0x37ED7`, `0x37F17` | 1 byte each | Software ID: the separator, which it uses three times, and the letter. `KSD5+3210X+D+00` instead of `KSD5-3210X-C-00` |
| `0x42C78` | 2 bytes | Transmit ID for our fast feedback frame, `0x219` |
| `0x48C00` | 4 bytes | Pointer to our second entry, the wait after a stop |
| `0x490CC` | 4 bytes | Pointer to our main entry |
| `0x5665A` | 36 bytes | Torque limit by speed, the table that Mazda's lane keep output uses |
| `0x5FF80` | 2 bytes | Checksum (16 bit sum) over the application |

In RAM we have 576 bytes that Mazda's code doesn't use, at `0xFFF85D00` and `0xFFF85F00`.

`firmware/cave_regions.py` holds the regions, and the builder refuses an image with any other byte changed.
