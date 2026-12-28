<!--
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
-->

# Glossary

## The car

| Word | Meaning |
|---|---|
| EPS | Electric power steering: the motor on the steering column and its computer. We patch the computer's firmware. |
| KSD5 | Mazda's part number family for this EPS. The CPU is a Renesas SH-2A, big-endian. |
| Stock | Mazda's own firmware, or anything it does. |
| LKAS | Mazda's lane keep. The camera asks for a torque in CAN frame `0x243` and the EPS adds it to the power assist. |
| Assist setting | One of ten steering-feel settings in Mazda's firmware. The car's configuration picks one; a US CX-5 has setting 5. In the code it's `set`, as in `set_id` and `set_mask`. |
| panda | comma's CAN interface. It checks every frame openpilot sends and blocks what is outside its limits. |
| CCP, UDS | Two diagnostic protocols. A tester reads the software ID over UDS. The EPS stops steering by angle while CCP is connected. |

## The patch

| Word | Meaning |
|---|---|
| Cave | Erased flash in Mazda's image where our code goes. Also our code itself. |
| Region 1 to 4 | The four caves. 1: the controller (`controller.c`). 2: safety checks and the `0x6B3` pages (`safety_checks.c`). 3: the raised torque (`raised_torque.c`). 4: the torque limit and the second computation (in `safety_checks.c`). |
| Call literal | A function's address stored in flash next to the code that calls it. Change the word and the call goes elsewhere. |
| Hook | A call literal of Mazda's that we point at our code. There are two: `0x490CC` runs the controller, `0x48C00` the engage routine. Each also runs the function it replaced. |
| Calibration block | Our tables and limits, apart from the code. *main* (`0x4F00C`) has gains and limits, *cal53* (`0x5BFE4`) switches functions on and lists the allowed assist settings, *cal6* (`0x57BA0`) has the raised torque. |
| R-S1, R-S0, K-S0 | The names of three calibrations in `spec/calibration.py`. R-S1 is the one for cars, with the raised torque. The other two keep Mazda's torque limit and are for tests: in R-S0 Mazda's torque table is raised, in K-S0 it's Mazda's. |
| CAL_ID | A CRC-16 over the three blocks. It names the tune. |
| BUILD | One byte that names the code. V6 is `0x16`. |
| Seal, checksum | Mazda's start-up checks: two CRC-32 words and a 16-bit sum over the flash. The builder works them out again ("re-seals") after a change. |
| `_v53`, `_v6` | Endings of function names. `_v53` functions came with the safety checks, `_v6` ones with the raised torque. Many replace a function of the same name without the ending. Region 1 reaches them through changed call literals, so the old one may still be in flash, unused. |

## The controller

| Word | Meaning |
|---|---|
| Tick | One run of the controller: every 4 ms, 250 a second. |
| Slot | The RAM word (`0xFFF85094`) where Mazda's lane keep puts its torque request. We write ours there, and Mazda's code limits it and drives the motor. |
| G | Mazda's scale for the slot. Output units = slot x G / 1024. |
| Law | The control law: the arithmetic that makes torque from the target angle, all of `reference_model.py`. As part of a name (`stage_law`, `law_latched`, `law_...`) and as the page LAW of `0x6B3` it means less: your hand against the torque, and the hand-over to you. |
| Target | The angle in openpilot's last accepted command. |
| Reference | The smoothed target the loop follows, with limits on angle, speed and acceleration. |
| Latch | Something stored until a set event clears it, such as a fault. *Reference latch*: storing the offset between the motor's angle and the steering angle sensor, so the motor's finer angle can be used. *Override latch*: the driver has taken over. |
| Gate | The decision on every tick whether to steer. If not, it gives a [reason](protocol.md#reasons). |
| Authority | A gain that rises from 0 to 1 over 0.2 s when steering starts. |
| Release | The ramp of the slot down to zero when steering ends: 0.86 s at most. |
| Fade | Mazda's own gain on the lane-keep torque, up at the start and down at the end. |
| Feed-forward | Torque worked out from the reference alone, before any error shows. |
| Stall term | Extra torque up to the limit when the wheel stands still 5 deg or more from the reference. |
| Trim | A slowly learned correction of our angle toward the steering angle sensor, 1 deg at most. |
| Ceiling | The largest torque allowed at a speed. |
| Raise | Our ceiling where it is higher than Mazda's: below about 105 km/h. |

## The safety checks

| Word | Meaning |
|---|---|
| Clamp | The largest target angle at a speed, 470 deg at most. |
| Envelope | From 40 to about 110 km/h, outward torque fades to zero as the wheel goes past the clamp. |
| Taper | The same near the end of the steering's travel: outward torque fades from 429 deg to zero at 470. |
| Slew check | Refuses a slot value that rises faster than Mazda's own rate limit. A step toward zero is always allowed. |
| Twin | A second check of a limit, written apart from the first. Mostly: the slew check also refuses outward torque about 1 deg past the end of the envelope. |
| Runaway check | Ends steering if the wheel moves away from the reference, or stays far from it while pushed further. |
| Second computation | Works out parts of the torque a second time and compares. |
| Output check | The last step of a tick: reads the slot back and compares it with what the controller wrote. |

For the last two, one wrong tick is allowed. A second within 0.1 s ends steering.

## Working on the code

| Word | Meaning |
|---|---|
| Spec, reference model | `spec/reference_model.py`: the controller in Python, integer for integer. The C code has to match it on every tick. |
| Golden | A recorded test run (`spec/tests/golden/`): inputs and expected outputs. |
| Stock image | Your own backup of Mazda's firmware. You need it to build; it isn't in this repo. |

## Units

| Unit | Meaning |
|---|---|
| Raw speed | 0.5 km/h. 80 is 40 km/h. |
| A | 1/160 deg, the controller's angle unit. 16 A = 0.1 deg (a command), 10 A = 1/16 deg (the sensors). |
| Output unit | Torque after G. One is 0.7217 counts of `LKAS_EFFECTIVE` in CAN frame `0x241`. This repo has no measured value for it in Nm. |
| Driver torque | 256 is 1 Nm. One count in CAN frame `0x240` is 25.6. |
| MOTOR_W | Wheel speed from the motor, 0.1245 deg/s. |
| `_q8`, `_q16`, ... | Fixed point: the number of fraction bits. In `_q16`, 65536 is 1.0. |
