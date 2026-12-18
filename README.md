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

This repository builds V5.2. The spec folder keeps the name `spec30`; its revision is 3.2.

V5.1 kept V5's limits and fixed a tracking fault seen after the driver helped through a curve and let go. It moved to
a new calibration, `cal_target_r9c`. V5.2 is V5.1 plus two changes, on the same calibration and telemetry layout:

1. **The fast telemetry frame is on CAN ID 0x219 instead of 0x6B2.** 0x6B2 is the lowest priority ID on the bus, so on
   a busy bus it could arrive too late for openpilot's freshness check. 0x219 is unused on every Mazda we've logged and
   sits high in arbitration. One entry in the stock transmit ID table changes for this (0x42C78, `1AC8` -> `0864`).
2. **Zero offset trim.** Above 55 km/h, driving straight with hands off, the unit slowly learns the steady offset
   between its own angle and the steering angle sensor openpilot steers by (up to 0.84 deg on logged drives). The trim
   is capped at 1 deg and applied in full from 55 km/h. Below 40 km/h nothing is applied and V5.2 behaves exactly like
   V5.1. The monitors that compare the unit with the sensor keep using the raw angle. Page 4 of 0x6B3 reports it.

zoompilot accepts V5.1 and V5.2, each on its own frame ID. Details are in `DECISIONS.md` and `spec30/ERRATA.md`
("Revision 3.1", "Revision 3.2"). Older revisions are in the git history.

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

You need:

| Variable | What |
|---|---|
| `EPS_SPEC_DIR` | `spec30` in this repo (spec revision 3.2). Always set it. |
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

`REV27=1` picks the 2.9 tests (the name is from the trial that became 2.8 and 2.9). They include
`tests/test_neg_direct.py`, which needs `SH_TC` and `SH2A_EMU` and is skipped without them. One scenario,
`r28_helping_hand`, replays a captured drive log; the log is private, so that scenario and its two tests are skipped.

`proof/build_neg32.sh` builds the 3.2 negative controls (deliberately broken caves). `proof/run_full.sh cal_target_r9c`
runs the full proof suite in the emulator against `proof/criteria_32.md`. It takes many hours and needs your own drive
recordings. A public checkout can't issue a stamp: proof 8.10 runs study scripts on private tester-drive data
(`EPS_STUDY_DIR`), and the P0 identity check compares against older images that aren't built here.

## Where it stands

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
