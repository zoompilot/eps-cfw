<!--
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
-->

# eps-cfw

Custom firmware for the power steering unit in the 2022-2025 Mazda CX-5. It adds an angle-steering mode for
[zoompilot](https://github.com/zoompilot/zoompilot): openpilot sends the angle it wants, and the steering unit holds
it. The stock torque steering is untouched. With normal openpilot messages it behaves exactly like stock.

**This is experimental.** Testers now drive it on their cars, under supervision, as V3 to V5.2. That doesn't make it
finished or safe: flashing steering firmware can leave you without power steering, and the firmware can still be wrong.
You carry the risk; it ships with no warranty.

**This is an independent project.** It is not affiliated with or endorsed by Mazda.

## Versions

| Version | Spec revision | BUILD | Calibration | Image sha256 |
|---|---|---|---|---|
| **V5.2** | 3.2 | `0x14` | `cal_target_r9c` (CAL_ID `0xFA90`) | `64d140e769d595c1991e520d1a063f478a13791507255e8553277e94d1accd09` |
| V5.1 | 3.1 | `0x13` | `cal_target_r9c` (CAL_ID `0xFA90`) | `cedbe5c7e45751ba2728418f7c1aca81946921bae673f5edb8c6c5b306616df1` |
| V5 | 3.0 | `0x12` | `cal_target_r9b` (CAL_ID `0x13B7`) | `24c06ac3a230df0dc0bae04d8a3a9d646e0a591a7581f057142e5b1497a1595c` |
| V4 | 2.9 | `0x11` | `cal_target_r9b` (CAL_ID `0x13B7`) | `36e29edb8c8a40b88a72fc0e3fbabe7dce34034f7f252dcaa83eb67aa4eb6ce8` |
| V3 | 2.8 | `0x10` | `cal_target_r9b` (CAL_ID `0x13B7`) | `040128a6ae9e0d43a43f2aac51cb79b06d0e89455cae61b4526b1cbee01bf3eb` |
| V6, **not driven yet** | `spec60` | `0x16` | `R-S1` (CAL_ID `0x1A15`) | `19393dc82d1a317326345b8faa19387c25295dc0de23da93e0667cd013ee8c08` |

This repository builds V5.2 and V6. **V5.2 is the one to use.** Its spec folder keeps the name `spec30`; its revision is
3.2. V6 is in `spec60` and has only run in the emulator, see "V6" below. V5.3 was dropped and never released.

V5.1 kept V5's limits and fixed a tracking fault seen after the driver helped through a curve and let go. It moved to
a new calibration, `cal_target_r9c`. V5.2 is V5.1 plus two changes, on the same calibration and telemetry layout:

1. **The fast telemetry frame is on CAN ID 0x219 instead of 0x6B2.** 0x6B2 is the lowest priority ID on the bus, so on
   a busy bus it could arrive too late for openpilot's freshness check. 0x219 is unused on every Mazda we've logged and
   sits high in arbitration. One entry in the stock transmit ID table changes for this (0x42C78, `1AC8` -> `0864`).
2. **Zero offset trim.** Above 55 km/h, driving straight with hands off, the unit slowly learns the steady offset
   between its own angle and the steering angle sensor openpilot steers by (up to 0.84 deg on logged drives). The trim
   is capped at 1 deg and applied in full from 55 km/h. Below 40 km/h nothing is applied and V5.2 behaves exactly like
   V5.1. The monitors that compare the unit with the sensor keep using the raw angle. Page 4 of 0x6B3 reports it.

zoompilot accepts V5.1 and V5.2, each on its own frame ID. V6 keeps V5.2's. Details are in `DECISIONS.md` and `spec30/ERRATA.md`
("Revision 3.1", "Revision 3.2"). Older revisions are in the git history.

## V6

V6 is V5.2's control law with more torque and more checks. **No car has had it.** Everything below is from the emulator
and from simulated cars.

- **More torque, only with assist setting 5** (one of the unit's ten factory setups). With any other setting the limit
  is V5.2's.
- **New checks:** motor mode, workshop tool, assist setting, wheel angle at the start, a wheel that runs away from its
  target, and a second look at its own output. **After a fault or one of these checks, steering stays off until the car
  is restarted.** V5.2 comes back after about a second.
- **The torque may also change faster:** about 65% faster up to 25 mph, 50% at 28, 33% at 31, the same from 37.
- The old tracking check is a little wider from 37 to 75 mph (2.5 deg instead of 2.0 at 50 mph).

| Speed | Most torque, V5.2 | V6 | More |
|---|---|---|---|
| 12 mph | 1,724 | 1,850 | 7% |
| 19 mph | 1,542 | 1,622 | 5% |
| 25 mph | 1,379 | 1,417 | 3% |
| 28 mph | 1,120 | 1,213 | 8% |
| 31 mph | 862 | 1,193 | 38% |
| 37 mph | 862 | 1,157 | 34% |
| 43 mph | 862 | 1,115 | 29% |
| 50 mph | 862 | 1,060 | 23% |
| 56 mph | 862 | 981 | 14% |
| 62 mph | 862 | 898 | 4% |
| 65 mph and up | 862 | 862 | same |

The numbers are the unit's own torque counts. Of 1,130 turns from recorded drives, V5.2 has enough torque for 997 and V6
for 1,089. That is calculated, not driven.

**The flash itself is a new risk.** V6 changes the monitor's copy of the torque table, in flash block 0x10000. No earlier
version erased that block, and nobody has seen a unit do it. If it refuses, the unit may not take V6, or may not come
back from it. If the erase fails halfway, there is no power steering until a later try works or the unit is replaced.

What isn't proven is under "Where it stands". Details are in `DECISIONS.md` and `spec60/ERRATA.md`.

## Which unit

Application `KSD5-3210X-C-00`, boot `KJ01-3210X-A-00`. Every tool checks the SHA256 of your stock backup and refuses
anything else:

```
a7cb3861d8477bf17005695272feeb0a875b9ddba7be82d2e68b6358f7d6528c
```

## No Mazda code in here

There's no stock image, no piece of one, no disassembly and no security keys in this repo. You build the image from
**your own backup** of a stock unit. zoompilot's on-device flasher does this for you.

`tools/check_clean.py` proves it. It fails if any file holds 16 bytes or more that match the stock image.

```
python3 tools/check_clean.py "$EPS_STOCK_IMAGE"
```

## How it works

- **The cave.** Our code lives in unused flash. Two stock pointers are redirected to it, and it hands back to the
  stock code when it's done. Nothing stock is removed, and every stock monitor, clamp and limit still runs.
- **Angle mode.** When openpilot sends an angle in the spare bits of the LKAS message, the unit steers to it with its
  own controller at 250 Hz, inside stock's torque ceiling and slew rate. It reports what it's doing, and why it
  stopped, on two new messages.
- **Your hands win.** Torque against the wheel turns the output down and hands control back before stock's own
  override would. A hand that helps the turn doesn't fault it.
- **It checks itself.** If the wheel doesn't follow the output the way a working column should, it stops steering
  (`TRACK_FAULT`). A separate monitor stops it if the output ever moves faster than stock's slew (`SLEW`).

The full protocol is in `spec30/protocol_m1.md`.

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
- With stock messages, the unit behaves exactly like stock.
- The checksums are accepted at boot.
- On models of the steering column, it holds the angle and stays inside stock's torque ceiling and slew.
- Replays of the tester drives give no tracking fault and hand back in time.
- Deliberately broken builds are caught.

**Not proven:**
- Behaviour across many cars and roads: only a few testers have driven it.
- Real-MCU timing.
- The column models above 3 Hz, near full lock and at highway stiffness.

`DECISIONS.md` lists the decisions and the limits we accepted.

## License

MIT, see `LICENSE.md`.
