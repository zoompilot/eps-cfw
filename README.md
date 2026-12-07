<!--
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
-->

# eps-cfw

Custom firmware for the power steering unit in the 2022-2025 Mazda CX-5. It adds an angle-steering mode for
[zoompilot](https://github.com/zoompilot/zoompilot): openpilot sends the angle it wants, and the steering unit holds
it. The stock torque steering is untouched. With normal openpilot messages it behaves exactly like stock.

**This is experimental and has not been on a car yet.** Every image it builds is a test image. Flashing steering
firmware can leave you without power steering. You carry the risk; it ships with no warranty.

**This is an independent project.** It is not affiliated with or endorsed by Mazda.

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
  own controller at 250 Hz, inside stock's torque limits. It reports what it's doing, and why it stopped, on two new
  messages.
- **Your hands win.** Torque on the wheel releases angle mode faster than stock's own override would.

The full protocol is in `spec25/protocol_m1.md`.

## Build it

Copy `env.example.sh` to `env.sh`, fill in your paths, then:

```
. ./env.sh
firmware/build.sh cave
python3 -I builder/build_m1.py --cave-dir firmware/out/cave --cal cal_target_r5 --test --out builder/out/release
```

You should get exactly these bytes:

| Output | sha256 |
|---|---|
| `cave.bin` | `13896af93d6866a95c824fbc9c9a7ac2f41fdee061999b3b4bdf2b1e1d197c38` |
| image, `cal_target_r5` | `a2785ae31f5e344fe9c51e6dde5f0164855f422c8e62de67e6539dd5aeb58b8d` |
| image, `cal_fd_r5` | `00ef3160f157adce4039be0697c9002b1fbc4812955bbd50bdaff7f5d0bf82df` |

`--for-car` refuses to build until the image has a proof stamp and a signed-off decision.

You need:

| Variable | What |
|---|---|
| `EPS_SPEC_DIR` | `spec25` in this repo. Always set it. |
| `EPS_STOCK_IMAGE` | your own stock backup |
| `SH_TC` | an sh-elf gcc and binutils install |
| `SH2A_EMU` | the `sh2a_emu` folder of [zoompilot/sh2a-eps-emu](https://github.com/zoompilot/sh2a-eps-emu) at `ead92b4`, for the emulator runs |

The optional ones are listed in `env.example.sh`.

## Test it

```
cd spec25 && python3 -m pytest -n 10 tests
cd builder && python3 -m pytest -n 10 test_build_m1.py
cd flash_driver && python3 build.py && shasum -a 256 -c SHA256SUMS && python3 sim_driver.py
```

`proof/run_all.sh` runs the full proof suite in the emulator. It takes a long time.

## Where it stands

**Proven in the emulator:**
- The compiled code matches the spec on every tick, over millions of ticks.
- With stock messages, the unit behaves exactly like stock.
- The checksums are accepted at boot.
- On a model of the steering column, it holds within 0.25 deg and settles with under 1% overshoot.
- Deliberately broken builds are caught.

**Not proven yet:**
- Anything on a real chip, including the flash driver in `flash_driver/`.
- How it feels on the road.
- The column model above 3 Hz, near full lock, and at highway stiffness.
- Tracking above about 54 km/h is behind stock in simulation.

`cal_target_r5` (`a2785ae3`) passes every proof and has a stamp. It's the first test image. `proof/criteria.md` has the
rules and `DECISIONS.md` lists the limits we accepted.

## License

MIT, see `LICENSE.md`.
