<!--
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
-->

# eps-cfw

Custom firmware for the power steering unit in the 2022-2025 Mazda CX-5. It adds an angle-steering mode for
[zoompilot](https://github.com/zoompilot/zoompilot): openpilot sends the angle it wants, and the steering unit holds
it. The stock torque steering is untouched. With normal openpilot messages it behaves exactly like stock.

**This is experimental.** Testers now drive it on their cars, under supervision, as V3, V4 and V5. That doesn't make it
finished or safe: flashing steering firmware can leave you without power steering, and the firmware can still be wrong.
You carry the risk; it ships with no warranty.

**This is an independent project.** It is not affiliated with or endorsed by Mazda.

## Versions

| Version | Spec revision | BUILD | Calibration | Image sha256 |
|---|---|---|---|---|
| **V5** | 3.0 | `0x12` | `cal_target_r9b` (CAL_ID `0x13B7`) | `b882d078ce1278b87d2cbbb293ca820353bfd026c311e913e1c6791d5bd55746` |
| V4 | 2.9 | `0x11` | `cal_target_r9b` (CAL_ID `0x13B7`) | `36e29edb8c8a40b88a72fc0e3fbabe7dce34034f7f252dcaa83eb67aa4eb6ce8` |
| V3 | 2.8 | `0x10` | `cal_target_r9b` (CAL_ID `0x13B7`) | `040128a6ae9e0d43a43f2aac51cb79b06d0e89455cae61b4526b1cbee01bf3eb` |

This repository builds V5. V5 keeps the V3/V4 calibration and every limit value. It uses the full stock torque limit
when the wheel stalls at low speed (V4 could stop at 30-75% of it), falls back faster after such a stall, latches the
reference on the averaged steering angle sensor, and reports AT_LIMIT in telemetry layout 5 (see
`spec30/protocol_m1.md`, revision 3.0). Older revisions are in the git history.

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
python3 -I builder/build_m1.py --cave-dir firmware/out/cave --cal cal_target_r9b --test --out builder/out/release
```

You should get exactly these bytes:

| Output | sha256 |
|---|---|
| `cave.bin` | `55a28bce28dec0431306037727561f7199c225e9835d8bcb95abfa2c3b122581` |
| `cave.elf` | `2805fdce4360e13ca57ff001b85cbacb03b682e7f0ba8a2fc0a9b1d722032be2` |
| image, `cal_target_r9b` | `b882d078ce1278b87d2cbbb293ca820353bfd026c311e913e1c6791d5bd55746` |

The `--test` image is byte for byte the V5 car image. `--for-car` refuses to build until the image has a proof stamp
and a signed-off decision.

You need:

| Variable | What |
|---|---|
| `EPS_SPEC_DIR` | `spec30` in this repo (spec revision 3.0). Always set it. |
| `EPS_STOCK_IMAGE` | your own stock backup |
| `SH_TC` | an sh-elf gcc and binutils install |
| `SH2A_EMU` | the `sh2a_emu` folder of [zoompilot/sh2a-eps-emu](https://github.com/zoompilot/sh2a-eps-emu) at `ead92b4`. The builder's review step uses it, and so does every emulator run. |

The optional ones are listed in `env.example.sh`. Without `EPS_LISTING`, `EPS_FIX_CHECKSUMS` and `EPS_CAPSTONE_PY` a
`--test` build skips the checks that need them and says so.

## Test it

```
cd spec30 && python3 -m pytest -n 10 tests            # every older revision's tests, on the 3.0 code
cd spec30 && REV27=1 python3 -m pytest -n 10 tests    # revisions 2.9 and 3.0
cd builder && python3 -m pytest -n 10 test_build_m1.py
cd flash_driver && python3 build.py && shasum -a 256 -c SHA256SUMS && python3 sim_driver.py
```

`REV27=1` picks the 2.9 tests (the name is from the trial that became 2.8 and 2.9). They include
`tests/test_neg_direct.py`, which needs `SH_TC` and `SH2A_EMU` and is skipped without them. One scenario,
`r28_helping_hand`, replays a captured drive log; the log is private, so that scenario and its two tests are skipped.

`proof/build_neg29.sh` builds the 2.9 negative controls (deliberately broken caves). `proof/run_all.sh cal_target_r9b`
runs the full proof suite in the emulator against `proof/criteria_29.md`. It takes many hours and needs your own drive
recordings. A public checkout can't issue a stamp: proof 8.10 runs study scripts on private tester-drive data
(`EPS_STUDY_DIR`), and the P0 identity check compares against older images that aren't built here.

## Where it stands

V5 (`b882d078`) passed the spec suites, the emulator equivalence runs and the builder's checks, and has an owner
release decision for tester driving. With the 3.0 additions switched off it reproduces every 2.9 golden, so the V4
proofs carry over except for the new stall term and fast fall, which were checked in closed loop on 25 column models
and on replays of seven tester drives. The full `proof/run_all.sh` stamp has not been re-run for V5.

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
