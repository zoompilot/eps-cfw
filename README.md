<!--
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
-->

# eps-cfw

Angle control on the stock power steering unit (EPS) of the 2022-2025 Mazda CX-5, for
[zoompilot](https://github.com/zoompilot/zoompilot).

It is Mazda's firmware with a patch that moves the steering loop into the EPS, close to the motor and its sensors.
openpilot sends a target angle and our controller tracks it at 250 Hz. Mazda's own output code still drives the motor.
Without angle commands, Mazda's lane keep works as usual, at Mazda's limits.

**[Overview with diagrams (PDF, 4 pages)](docs/eps_angle_overview.pdf)**: how V6 works, its torque, safety checks, CAN
frames and flash changes.

**This is experimental.** Testers drive V3 to V5.2 on their cars, under supervision. V6 was first driven on 22 December
2026, in one car. That doesn't make any of it finished or safe: flashing steering firmware can leave you without power
steering, and the firmware can still be wrong. You carry the risk; it ships with no warranty.

**This is an independent project.** It is not affiliated with or endorsed by Mazda.

## Versions

| Version | Spec revision | BUILD | Calibration | Image sha256 |
|---|---|---|---|---|
| **V5.2** | 3.2 | `0x14` | `cal_target_r9c` (CAL_ID `0xFA90`) | `64d140e769d595c1991e520d1a063f478a13791507255e8553277e94d1accd09` |
| V5.1 | 3.1 | `0x13` | `cal_target_r9c` (CAL_ID `0xFA90`) | `cedbe5c7e45751ba2728418f7c1aca81946921bae673f5edb8c6c5b306616df1` |
| V5 | 3.0 | `0x12` | `cal_target_r9b` (CAL_ID `0x13B7`) | `24c06ac3a230df0dc0bae04d8a3a9d646e0a591a7581f057142e5b1497a1595c` |
| V4 | 2.9 | `0x11` | `cal_target_r9b` (CAL_ID `0x13B7`) | `36e29edb8c8a40b88a72fc0e3fbabe7dce34034f7f252dcaa83eb67aa4eb6ce8` |
| V3 | 2.8 | `0x10` | `cal_target_r9b` (CAL_ID `0x13B7`) | `040128a6ae9e0d43a43f2aac51cb79b06d0e89455cae61b4526b1cbee01bf3eb` |
| V6, **not released** | `spec60` | `0x16` | `R-S1` (CAL_ID `0x1A15`) | `19393dc82d1a317326345b8faa19387c25295dc0de23da93e0667cd013ee8c08` |

This repository builds V5.2 and V6. **V5.2 is the released one.** Its spec folder keeps the name `spec30`; its revision is
3.2. V6 is in `spec60`. V5.3 was dropped and never released.

**V6** is V5.2's control law with more torque below 65 mph and more checks. **V5.2** differs from what's described below
in three ways:

- It never uses more torque than Mazda's lane keep.
- It doesn't have the checks marked V6.
- After a steering check trips it can come back after about a second. V6 stays off until the car is restarted.

V5.1 kept V5's limits and fixed a tracking fault seen after the driver helped through a curve and let go. It moved to
a new calibration, `cal_target_r9c`. V5.2 is V5.1 plus two changes, on the same calibration and telemetry layout:

1. **The fast telemetry frame is on CAN ID 0x219 instead of 0x6B2.** 0x6B2 is the lowest priority ID on the bus, so on
   a busy bus it could arrive too late for openpilot's freshness check. 0x219 is unused on every Mazda we've logged and
   sits high in arbitration. One entry in the stock transmit ID table changes for this (0x42C78, `1AC8` -> `0864`).
2. **Zero offset trim.** Above 55 km/h, driving straight with hands off, the unit slowly learns the steady offset
   between its own angle and the steering angle sensor openpilot steers by (up to 0.84 deg on logged drives). The trim
   is capped at 1 deg and applied in full from 55 km/h. Below 40 km/h nothing is applied and V5.2 behaves exactly like
   V5.1. The monitors that compare the unit with the sensor keep using the raw angle. Page 4 of 0x6B3 reports it.

zoompilot accepts V5.1 and V5.2, each on its own frame ID. V6 keeps V5.2's. Details are in `DECISIONS.md` and
`spec30/ERRATA.md` ("Revision 3.1", "Revision 3.2"). Older revisions are in the git history.

## How it works

With torque steering, openpilot closes the loop itself, over CAN at 100 Hz. Here it sends an angle, and the EPS closes the
loop on the motor's own angle and speed sensors:

```
openpilot   plans the path, sends a target angle
   |  0x243, angle + mode, 100 Hz
panda       checks every frame
   |  0x243
EPS         our controller, every 4 ms
   |  torque request, into Mazda's own path
Mazda's torque output -> motor

0x219 status goes back to openpilot and panda every 12 ms
```

Every 4 ms the controller goes through these steps:

1. **Clamp:** limits the target by speed, to panda's lateral acceleration limit.
2. **Shape:** makes a smooth reference, limited in rate and acceleration.
3. **Angle loop:** turns the angle error into a wheel speed target, plus the reference's own rate.
4. **Speed loop:** turns the speed error into torque (PI), plus a feedforward for what it takes to hold the angle.
5. **Driver:** scales the output down with your torque on the wheel.
6. **Zero offset:** the motor angle has no absolute zero, so it's copied once from the angle sensor, with the wheel nearly
   still. The copy can be a little off, so it re-learns while driving straight above 34 mph with hands off, 1 deg at most.
   The monitors use the raw angle.
7. **Monitors:** tracking, runaway (V6), output, sensor agreement and timing.

**When something is wrong:**

- No valid angle command: we don't steer, and Mazda's lane keep works as usual.
- A message, the speed or the angle sensor drops out: steering stops, and can come back once the input is good again.
- A steering check trips: our torque fades out, and in V6 the steering stays off until the car is restarted. Power
  steering stays on.

The full protocol is in `spec30/protocol_m1.md`. What V6 adds is in `spec60/ERRATA.md`.

## Torque

The most torque by speed, in percent of Mazda's highest lane keep limit (1,724 of the unit's own counts):

| Speed | Mazda and V5.2 | V6 | V6 over Mazda |
|---|---|---|---|
| up to 12 mph | 100% | 107% | +7% |
| 19 mph | 90% | 94% | +5% |
| 25 mph | 80% | 82% | +3% |
| 28 mph | 65% | 70% | +8% |
| 31 mph | 50% | 69% | +38% |
| 37 mph | 50% | 67% | +34% |
| 43 mph | 50% | 65% | +29% |
| 50 mph | 50% | 61% | +23% |
| 56 mph | 50% | 57% | +14% |
| 62 mph | 50% | 52% | +4% |
| 65 mph and up | 50% | 50% | same |

- **What it's for:** tighter turns without your help. Of 1,130 turns from recorded drives, 28 to 65 mph, 997 fit under
  Mazda's limit and 1,089 under V6's. That is calculated, not driven.
- **A ceiling, not a constant push.** The loop only asks for what the angle needs. The angle limits don't go up with it, so
  it can hold a turn better, but not ask for a sharper one.
- **It doesn't rise faster than Mazda's lane keep,** at any speed. Zero to the most it may use takes about 1.5 s at low
  speed, 0.9 s at 37 mph and 0.7 s on the highway. When steering ends it fades to zero in 0.4 to 0.9 s.
- **Your hand wins.** It starts to give way at about 2.4 Nm, and by 3.6 Nm it asks for nothing. Keep turning and it hands
  back before Mazda's own override would. The extra torque only returns once the wheel is back on target. In simulated
  bends, overruling V6 took up to 0.5 Nm and 0.2 s more than at Mazda's limit.
- **Only with assist setting 5**, which the US CX-5s we've logged have. The EPS holds 10 settings, picked by the car's own
  config. With any other one V6 stays at Mazda's limit.
- **What still limits it:** Mazda's monitor, against its own copy of the raised table; Mazda's absolute cap, unchanged, at
  128% on this scale; Mazda's motor protection for heat, stall and low voltage; and our own checks.

## Safety checks

The EPS limits are panda's plus a small margin, so the EPS never refuses a frame that panda lets through.

| Check | EPS firmware | panda |
|---|---|---|
| Max angle | 470 deg | 470 deg |
| Angle by speed | table from panda's 3.6 m/s² limit, +0.2 deg. V6, 25 to 65 mph: torque pushing further out fades to zero just past it | 3.6 m/s² lateral acceleration, CX-5 vehicle model |
| Rate | 250 deg/s, and panda's jerk limit by speed | 250 deg/s, 3.6 m/s³ lateral jerk |
| Command frame | checksum, counter, fixed bits. STANDBY before any DRIVE | angle frames only, no torque request, no repeated counter. STANDBY at the wheel angle |
| Timeouts | drops out 100 ms after the last good 0x243 | no DRIVE unless the EPS status is at most 48 ms and 0x082 at most 50 ms old |
| Speed | stops if its speed input isn't trusted or its scale is wrong | 0x202 at most 50 ms old, checked against the wheel speeds |
| Angle sensor | has to agree with 0x082 within 6 deg, or drops out in 40 ms | 0x082 checksum on every frame |
| Firmware | calibration checked at startup and while running. Damaged: no steering. V6's torque block damaged: Mazda's limit | DRIVE only with a firmware and calibration it knows |
| Driver | output scales down with your torque. Hands back within 1.4 s, stock does at 1.5 s | openpilot's STANDBY allowed for 100 ms after it stops |
| Tracking (`TRACK_FAULT`) | wheel not following the target. V6 allows a little more from 37 to 75 mph: 2.5 deg at 50 mph, V5.2 2.0 | |
| Runaway (V6) | wheel turning away from the target (30 mph up), or far off it with torque pushing the wrong way (25 mph up) | |
| Output | torque rising faster than Mazda allows (`SLEW`). V6: the demand is computed twice and the torque word is read back after writing. Two wrong ones within 0.1 s end the steering | |
| EPS state | missed 4 ms calls, bad memory. V6: motor fallback mode, service tool connected, unknown assist setting | |

## CAN frames

| ID | Direction | Rate | Content |
|---|---|---|---|
| `0x243` | in | 100 Hz | stock LKAS frame with torque request 0, angle and mode in the spare bits |
| `0x082` | in | stock | steering angle sensor, reference for the zero offset |
| `0x219` | out | 83 Hz | fast status: angle, state, stop reason, counter, checksum |
| `0x6B3` | out | 83 Hz | pages in rotation: version, control, motor, speed, offset, limit |
| `0x738` | out | on request | UDS, F188 is the software ID |

Status frames only go out in angle mode. Flashing uses stock CCP and UDS.

## Changes to flash

Our code sits in flash Mazda left empty, and two stock pointers lead to it. When it's done it hands back to Mazda's code.
The app flash is 384 KB; V6 has 20.0 KB of code and 4.1 KB of calibration in it.

| Address | Size | Change | V5.2 or V6 |
|---|---|---|---|
| `0x1D11A` | 36 B | torque limits by speed, the copy Mazda's monitor checks against | V6 |
| `0x1FFE4` | 4 B | CRC-32 of the region that copy sits in | V6 |
| `0x37ED7` | 1 B | software ID, so it can be told from stock | both |
| `0x37F17` | 1 B | software ID, last letter | V6 |
| `0x42C78` | 2 B | transmit ID table entry set to 0x219, for the fast status | both |
| `0x479F0` | 1.5 KB | our code: torque limit, second computation | V6 |
| `0x48C00` | 4 B | hook 2: after a stop Mazda waits 3 s to steer, 0.2 s in angle mode | both |
| `0x490CC` | 4 B | hook 1: calls our controller every 4 ms | both |
| `0x4BB00` | 13.2 KB | our code: the controller | both |
| `0x4F00C` | 4.0 KB | calibration: gains, limits, speed tables. Range-checked before use | both |
| `0x5665A` | 36 B | torque limits by speed, the table Mazda's output uses | V6 |
| `0x574B0` | 1.8 KB | our code: runaway checks, and our torque ceiling by speed | V6 |
| `0x5B1DC` | 3.5 KB | our code: EPS state, output check, status, allowed settings | V6 |
| `0x5FF80` | 2 B | 16-bit checksum | both |

Not modified: the boot loader, flashing, the first CRC-32 region (0x0C000-0x0FFFF), power steering, and Mazda's absolute
torque cap, rate limit, driver override and motor protection. Mazda's lane keep doesn't get the raised torque limits.

**Flashing V6 has a risk of its own.** The monitor's copy at 0x1D11A is in flash block 0x10000, which no earlier version
erases. One unit has taken it so far. If another one refuses, it may not take V6, or may not come back from it. If the
erase fails halfway, there is no power steering until a later try works or the unit is replaced.

## Which unit

Application `KSD5-3210X-C-00`, boot `KJ01-3210X-A-00`. Every tool checks the SHA256 of your stock backup and refuses
anything else:

```
a7cb3861d8477bf17005695272feeb0a875b9ddba7be82d2e68b6358f7d6528c
```

## No Mazda code in here

There's no stock image, no piece of one, no disassembly and no security keys in this repo. You build the image from
**your own backup** of a stock unit. zoompilot's on-device flasher does this for you.

`tools/check_clean.py` proves it. It fails if any file holds 16 bytes or more that match the stock image. It looks inside
gzip files and PDFs too.

```
python3 tools/check_clean.py "$EPS_STOCK_IMAGE"
```

## Build it

Copy `env.example.sh` to `env.sh`, fill in your paths, then:

```
. ./env.sh
firmware/build.sh cave
python3 -I builder/build_m1.py --cave-dir firmware/out/cave --cal cal_target_r9c --test --out builder/out/release
```

You should get exactly these bytes:

| Output | sha256 |
|---|---|
| `cave.bin` | `b83708f0b3c2ed3b719a09adf31cee452c27578f6fddece04eccf8f2572acc96` |
| `cave.elf` | `eace264352619393d908f25815058602fedca9315b95f0efcced6651043d2d48` |
| image, `cal_target_r9c` | `64d140e769d595c1991e520d1a063f478a13791507255e8553277e94d1accd09` |

The `--test` image is byte for byte the V5.2 car image. `--for-car` refuses to build until the image has a proof stamp
and a signed-off decision.

V6 has its own spec and needs `V6=1`. Without it, or with V5.2's spec, the build refuses:

```
export V6=1 EPS_SPEC_DIR=$PWD/spec60
firmware/build.sh cave firmware/out/cave60
python3 builder/build_m1.py --v6 --test --cave-dir firmware/out/cave60 --cal R-S1 --letter D --out builder/out/v6
```

That gives `19393dc82d1a317326345b8faa19387c25295dc0de23da93e0667cd013ee8c08`. `--test` doesn't prove anything about it.
`--for-car` also needs the owner file, the proof list and a lifted hold, and none of those is in this repo.

You need:

| Variable | What |
|---|---|
| `EPS_SPEC_DIR` | `spec30` in this repo (spec revision 3.2), or `spec60` for V6. Always set it. |
| `EPS_STOCK_IMAGE` | your own stock backup |
| `SH_TC` | an sh-elf gcc and binutils install |
| `SH2A_EMU` | the `sh2a_emu` folder of [zoompilot/sh2a-eps-emu](https://github.com/zoompilot/sh2a-eps-emu) at `ead92b4`. The builder's review step uses it, and so does every emulator run. |

The optional ones are listed in `env.example.sh`. Without `EPS_LISTING`, `EPS_FIX_CHECKSUMS` and `EPS_CAPSTONE_PY` a
`--test` build skips the checks that need them and says so.

## Test it

```
cd spec30 && python3 -m pytest -n 10 tests            # every older revision's tests, on the 3.2 code
cd spec30 && REV27=1 python3 -m pytest -n 10 tests    # revisions 2.9 to 3.2
cd builder && python3 -m pytest -n 10 test_build_m1.py
cd flash_driver && python3 build.py && shasum -a 256 -c SHA256SUMS && python3 sim_driver.py
```

V6's own, in a shell of their own. The builder tests need a V6 cave (above) and, for some, V5.2's and V6's images:

```
cd spec60 && python3 -m pytest -n 10 tests
export V6=1 EPS_SPEC_DIR=$PWD/spec60 WP7_V6_CAVE_DIR=$PWD/firmware/out/cave60
cd builder && python3 -m pytest test_build_m1.py::V6 test_build_m1_v6.py test_v6_layout.py test_v6_car_hold.py test_v6_fixed_list.py
cd builder && python3 test_v6_gate.py && python3 test_v6_register.py
cd builder && V6_IMAGE=... V6_CAVE=$WP7_V6_CAVE_DIR V52_IMAGE=... python3 -m pytest test_region_checks.py::Region3
python3 firmware/emu/v6_output_check.py firmware/out/cave60        # compiled output check against the reference
python3 firmware/emu/v6_pair.py firmware/out/cave60 1 30 3000      # the whole cave against the reference, damage included
python3 verify/rom_fullscale_v6.py IMG OUT.json                    # the raised table in the whole firmware, needs a drive
```

`python3 -m pytest test_region_checks.py` without `V6` and `EPS_SPEC_DIR` runs the V5.2 half.

`REV27=1` picks the 2.9 tests (the name is from the trial that became 2.8 and 2.9). They include
`tests/test_neg_direct.py`, which needs `SH_TC` and `SH2A_EMU` and is skipped without them. One scenario,
`r28_helping_hand`, replays a captured drive log; the log is private, so that scenario and its two tests are skipped.

`proof/build_neg32.sh` builds the 3.2 negative controls (deliberately broken caves). `proof/run_full.sh cal_target_r9c`
runs the full proof suite in the emulator against `proof/criteria_32.md`. It takes many hours and needs your own drive
recordings. A public checkout can't issue a stamp: proof 8.10 runs study scripts on private tester-drive data
(`EPS_STUDY_DIR`), and the P0 identity check compares against older images that aren't built here.

## Where it stands

**V6 (`19393dc8`) is not released, and it did not pass the proof suite below.** That suite (P0, 8.1 to 8.15, X1) was
never run on V6's final code. A fixed list of 141 rows took its place, for this one image:

| Result | Rows |
|---|---|
| met | 24 |
| not met as written, the reviewer had no objection | 12 |
| not run (gap) | 17 |
| not run, another row stands in | 67 |
| doesn't apply | 21 |

- **Not met as written:** the factory's own program beside ours (V6 lets go about 0.1 s sooner at 31 and 62 mph),
  computing time (9,872 cycles added up, line 9,840), the fade after cancel at speed, a runaway or stuck law or motor (up to
  3.5 m further off than V5.2), a sudden loss of torque, a law that is too weak (found after 1.88 s at the latest, V5.2 1.77),
  damaged limit and output words, a stuck filter memory in the stock code, sameness with V5.2 from 68 mph (equal from 75),
  and the driver's hand from 25 to 67 mph (gives way up to 0.16 s later, and after letting go it is worse in more cases).
- **Not run on this image:** wind, pushes and S-bends from 25 to 68 mph and turn exits from 37 mph (only on the version
  before), wet road, a loaded car, a hand with stiffness, the ladder of planted code errors, and anything in a real car.
- **Since then:** driven in one car, from 22 December 2026. That doesn't fill in any row above.

`builder/v6_fixed_list.py` has every row and lets the car build take that list for `19393dc8` only. The logs behind it
are private. Every other image needs the full list in `builder/v6_gate.py`.

V5.2 (`64d140e7`) passed every proof in `proof/criteria_32.md`, has a proof stamp, and has an owner release decision.
One owner ruling from the V5.2 run is recorded beside the criteria: `proof/ruling_2026-12-18_a86a_v52.md` (proof 8.6
(a) on its bounded rule: a one-count difference in one motor speed read between two runs, gone within 28 calls).

V5.1 (`cedbe5c7`) passed every proof in `proof/criteria_31.md` under the ruling in `proof/ruling_2026-12-15_a86a_l6.md`,
and was released.

V5 (`24c06ac3`) passed every proof in `proof/criteria_30.md`, has a proof stamp, and has an owner release decision.
Two owner rulings from the V5 run are recorded beside the criteria: `proof/ruling_2026-12-14_m2_reuse.md` (one-time
reuse of the mutant verdicts across a test-file fix) and `proof/ruling_2026-12-14_l6_stack.md` (under timing stress
the V5 stack may go up to 16 bytes below stock's deepest point; it goes 4 and 8 bytes below at two levels).

V4 (`36e29edb`) passed every proof in `proof/criteria_29.md`, has a proof stamp, and has an owner release decision.

**Proven in the emulator:**
- The compiled code matches the spec on every tick, over millions of ticks.
- With stock messages, the unit behaves exactly like stock. V6 does up to Mazda's limit; at full request it eases off about
  0.1 s sooner.
- The checksums are accepted at boot.
- On models of the steering column, it holds the angle and stays inside stock's torque ceiling and slew. V6 has its own
  ceiling below 65 mph.
- Replays of the tester drives give no tracking fault and hand back in time.
- Deliberately broken builds are caught.

**Not proven:**
- Behaviour across many cars and roads: only a few testers have driven V3 to V5.2, and one car V6.
- Real-MCU timing.
- The column models above 3 Hz, near full lock and at highway stiffness.

`DECISIONS.md` lists the decisions and the limits we accepted.

## License

MIT, see `LICENSE.md`.
