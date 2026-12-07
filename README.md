<!--
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
-->

# eps-cfw

Custom firmware for the power steering unit in the 2022-2025 Mazda CX-5. It adds an angle-steering mode for
openpilot: openpilot sends the angle it wants, and the steering unit holds it. The stock torque steering is left as
it was.

It's built for [zoompilot](https://github.com/zoompilot/zoompilot), my Mazda fork of sunnypilot. The goal is steering
that's more precise and responsive than the stock torque path can give openpilot.

**This is experimental and has not been on a car yet.** Every image it builds is a test image (named
`TEST-ONLY-NOT-FOR-CAR_...`). Flashing steering firmware can leave you without power steering. You carry the risk;
it ships with no warranty and no liability for any damage or injury.

**eps-cfw is an independent project.** It is not affiliated with, endorsed by or supported by Mazda or its
suppliers. Mazda and CX-5 are named only to say what hardware it fits.

## Which unit

The steering unit has to report application `KSD5-3210X-C-00` (boot `KJ01-3210X-A-00`), on a Renesas SH72A0.
Every tool checks your backup's SHA256 and refuses anything else:

```
a7cb3861d8477bf17005695272feeb0a875b9ddba7be82d2e68b6358f7d6528c
```

## No Mazda code in here

Everything here is ours: the C and assembly, the spec, the tools and the docs. There's no stock image, no piece of
one, no disassembly and no security keys. The only stock facts are addresses (where to hook, where the speed and
torque live in RAM), kept as plain numbers under our own names.

You build the image from **your own backup** of a stock unit. zoompilot's on-device flasher does this for you: it backs
up the unit first, then builds the image from that backup plus a small patch.

`tools/check_clean.py` proves it. It fails if any file holds 16 bytes or more that match the stock image, in any
form (raw, hex, C or Python arrays, listings), or any large binary.

```
python3 tools/check_clean.py "$EPS_STOCK_IMAGE"
```

## How it works

- **The cave.** Our code lives in unused flash. Two pointers in the stock firmware are redirected to it, and it hands
  back to the stock code when it's done. Nothing stock is removed.
- **Stock stays stock.** With normal openpilot messages, the unit behaves exactly like the factory firmware. Every
  stock monitor, clamp and limit still runs.
- **Angle mode.** When openpilot sends an angle in the spare bits of the LKAS message, the unit steers to it with its
  own controller at 250 Hz, inside stock's torque limits.
- **Feedback.** It reports back on two new messages: what it's doing, and why it stopped if it did.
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

`tools/mk_patch.py` turns an image into a patch: only our bytes, plus the stock and result SHA256. It never touches
the boot block.

### What you need

| Variable | What |
|---|---|
| `EPS_SPEC_DIR` | `spec25` in this repo. Always set it. |
| `EPS_STOCK_IMAGE` | your own stock backup (0x60000 bytes) |
| `SH_TC` | an sh-elf gcc and binutils install |
| `SH2A_EMU` | the `sh2a_emu` folder of [zoompilot/sh2a-eps-emu](https://github.com/zoompilot/sh2a-eps-emu) at `ead92b4`, the version every result here came from |
| `EPS_STOCK_SRAM`, `EPS_STOCK_EEPROM`, `EPS_DRIVES_DIR` | your unit's RAM and data flash, and recorded drives, for whole-firmware replays |
| `EPS_CAPSTONE_PY`, `EPS_LISTING`, `EPS_DATAREFS`, `EPS_FIX_CHECKSUMS` | optional second-opinion checks. Without them a test build marks those checks SKIP and a car build refuses. |
| `EPS_PLANT_CACHE`, `EPS_LOGGED_243` | optional drive-derived data for the closed-loop check and one spec test |

## Test it

```
cd spec25 && python3 -m pytest -n 10 tests
cd builder && python3 -m pytest -n 10 test_build_m1.py
cd flash_driver && python3 build.py && shasum -a 256 -c SHA256SUMS && python3 sim_driver.py
```

The emulator runs are long: `firmware/emu/unit.py` checks the compiled code against the spec tick by tick,
`loop.py` replays a real drive through the whole firmware, and `proof/run_all.sh` runs the full proof suite.

## Flash driver

`flash_driver/` is our own RAM flash driver for the unit's bootloader, with the assembler we wrote for it.
`python3 build.py` builds it; `SHA256SUMS` pins the result. The binaries aren't committed because the standard
register save/restore sequence also appears in stock and would trip the clean check. `DESIGN.md` explains how it
works. It has run in the emulator, not on hardware.

## Where it stands

**Proven in the emulator:**
- The compiled code matches the spec on every tick, over millions of ticks.
- With stock messages, the unit behaves exactly like stock.
- The checksums are accepted at boot.
- On a model of the steering column, it holds within 0.25 deg and settles with under 1% overshoot. It only starts to
  oscillate at about 10x the tuned gain.
- Deliberately broken builds are caught.

**Not proven yet:**
- Anything on a real chip: timing, the flash controller, real lock bits.
- How it feels on the road.
- The column model above 3 Hz, near full lock, and at highway stiffness.
- Tracking above about 54 km/h is behind stock in simulation.

The full proof set is still being finished, and no image has a proof stamp yet. `proof/criteria.md` has the rules,
written before the first run, plus every later change and why. `DECISIONS.md` lists the limits we accepted.

## License

MIT, see `LICENSE.md`. It covers every file here. The spec files in `spec25/` and the generated `firmware/cave/gen_*`
headers carry no header of their own, so they stay byte-identical to the versions the images were proven with.
