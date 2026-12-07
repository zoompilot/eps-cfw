<!--
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
-->

# eps-cfw

Custom firmware patch for the electric power steering unit of the 2022-2025 Mazda CX-5 (application
`KSD5-3210X-C-00`, Renesas SH72A0): it adds an angle-steering mode for openpilot next to the stock torque path, plus
the RAM flash driver used to write it.

**eps-cfw is an independent project. It is not affiliated with, endorsed by or supported by Mazda or its suppliers.**
Mazda and CX-5 are named only to say which hardware this works with.

**Nothing in this repository is ready for a car.** Every image it builds is a test image (file names start with
`TEST-ONLY-NOT-FOR-CAR_`). What has and has not been shown is listed below under "What is proven, and what is not".

## No Mazda code or data in here

The repository holds only our own work: C and assembly we wrote, our spec, our tools and our documents. It contains no
stock image, no part of one, no disassembly, no copied routines, no security-access secrets and no drive logs. Stock
addresses (hook sites, RAM variables, table locations) appear as plain numbers with our own names, because the patch
has to know where to attach.

You build the image from **your own backup** of a stock `KSD5-3210X-C-00` unit. Every tool checks that backup by
SHA256 (`a7cb3861d8477bf17005695272feeb0a875b9ddba7be82d2e68b6358f7d6528c`) and refuses anything else.

`tools/check_clean.py` checks this mechanically: it fails if any tracked file holds a run of 16 or more bytes equal to a
run in the stock image (raw, as hex text, as C or Python arrays, or as a listing's opcode column; runs of only 0x00 or
only 0xFF are ignored), or if any binary file is 64 KiB or larger.

```
python3 tools/check_clean.py "$EPS_STOCK_IMAGE"
```

## Layout

| Folder | What |
|---|---|
| `spec25/` | the reference spec (integer Python model), constants, calibrations, protocol `protocol_m1.md`, tests and golden vectors |
| `firmware/cave/`, `firmware/gen/`, `firmware/build.sh` | the cave (C + two trampolines), its linker scripts, the header generator |
| `firmware/mk_image.py` | quick test image for the emulator harnesses |
| `firmware/emu/`, `firmware/neg/`, `firmware/review/` | emulator harnesses, negative controls (mutants), machine-code review tools |
| `builder/` | release builder `build_m1.py` (every changed byte attributed, checks numbered), its tests, boot acceptance |
| `proof/` | proof suite runner and evaluator, `criteria.md` (rules written before the first run) |
| `verify/closedloop87/` | emulator-in-the-loop check against the steering plant family |
| `control/`, `plant/`, `override/` | plant models and calibration sources the spec and proofs import |
| `flash_driver/` | RAM flash driver for the unit's boot loader: source, assembler, builder, static checks, simulator |
| `tools/` | `check_clean.py`, `mk_patch.py` (patch format) |

## Inputs (not in this repository)

Copy `env.example.sh` to `env.sh`, fill in your paths, and `. ./env.sh`.

| Variable | Needed for | What |
|---|---|---|
| `EPS_SPEC_DIR` | everything | `spec25` in this repo (set it always) |
| `EPS_STOCK_IMAGE` | build, emulator, checks | your own stock image backup, 0x60000 bytes |
| `SH_TC` | cave build, builder | sh-elf gcc and binutils install prefix |
| `SH2A_EMU` | emulator runs | the `sh2a_emu` folder of [zoompilot/sh2a-eps-emu](https://github.com/zoompilot/sh2a-eps-emu) at commit `ead92b4` (the version these results were produced with) |
| `EPS_STOCK_SRAM`, `EPS_STOCK_EEPROM` | whole-firmware runs | RAM seed and data-flash images from your own unit |
| `EPS_DRIVES_DIR` | whole-firmware runs | recorded CAN segments to replay: `279.pkl`, `cx5_0.pkl`, `29a.pkl` |
| `EPS_CAPSTONE_PY` | builder check 4.19 | a python with capstone (second disassembler) |
| `EPS_LISTING`, `EPS_DATAREFS`, `EPS_FIX_CHECKSUMS` | optional | your own disassembly and an independent checksum tool; without them the builder marks those checks SKIP in a test build and refuses a car build |
| `EPS_PLANT_CACHE`, `EPS_LOGGED_243` | optional | drive-derived plant windows (closed loop) and logged 0x243 frames (one spec test) |

## Build from your own backup

```
. ./env.sh
firmware/build.sh cave                       # -> firmware/out/cave/cave.bin, prints its sha256 prefix
python3 -I builder/build_m1.py --cave-dir firmware/out/cave --cal cal_target_r5 --test --out builder/out/release
python3 -I builder/build_m1.py --cave-dir firmware/out/cave --cal cal_fd_r5     --test --out builder/out/release
```

Expected, with spec 2.5.3 and the stock image above:

| Output | sha256 |
|---|---|
| `cave.bin` | `13896af93d6866a95c824fbc9c9a7ac2f41fdee061999b3b4bdf2b1e1d197c38` |
| image, `cal_target_r5` | `a2785ae31f5e344fe9c51e6dde5f0164855f422c8e62de67e6539dd5aeb58b8d` |
| image, `cal_fd_r5` | `00ef3160f157adce4039be0697c9002b1fbc4812955bbd50bdaff7f5d0bf82df` |

The build is reproducible: the same inputs give the same bytes from any directory. `--for-car` refuses until a proof
stamp and an owner decision file exist for the exact image (`build_m1.py --checklist`).

### Patch files

`tools/mk_patch.py make STOCK IMAGE OUT.json` writes a patch that carries only the bytes this project writes (plus
0xFF over erased flash), with the stock and result SHA256. `apply` rebuilds the image from your own backup and refuses
a wrong input, a wrong result or any run inside the boot block 0x0000-0x7FFF.

## Tests

```
cd spec25 && python3 -m pytest -n 10 tests          # spec: unit, property, golden, negative-control tests
cd builder && python3 -m pytest -n 10 test_build_m1.py   # builder refusals (needs the stock image and the cave build)
cd flash_driver && python3 build.py && shasum -a 256 -c SHA256SUMS && python3 selfcheck.py flashdrv.bin && python3 sim_driver.py
```

Emulator harnesses (need `SH2A_EMU`): `firmware/emu/unit.py` and `seed_unit.py` run the compiled cave on the bare
SH-2A core against the spec; `loop.py` and `run25.sh` replay a recorded drive through the whole firmware; `proof/run_all.sh
CAL` runs the proof suite. These are long runs.

## Flash driver

`flash_driver/` is a RAM flash driver for the unit's boot loader, written and assembled here (`flashdrv.s`,
`sh2asm.py`, `build.py`). `python3 build.py` builds the eleven `.bin` files; `SHA256SUMS` (tracked) pins their
bytes. The binaries themselves are not tracked: each contains the standard SH register save/restore sequence
(push r8-r14 and pr, and its reverse), which is 16 bytes long and also occurs in the stock image, so
`check_clean.py` would flag them. `DESIGN.md` gives
the design, the boot call contract and its open risks. It has run in an emulator with a model of the flash controller
and in `sim_driver.py`; it has not run on hardware.

## What is proven, and what is not

Shown here, from this repository:
- the cave, both images and all eleven flash drivers rebuild byte-exact from source;
- the spec's own tests pass (`spec25/tests`);
- `check_clean.py` finds no stock bytes in any tracked file.

In the research history this repository was cut from (not re-run here) there are emulator runs of every part:
the compiled cave against the spec on the bare SH-2A core, whole-firmware replays with stock and angle frames, and
boot acceptance with checksum handling (proof 8.8, passed). The full proof set on these exact images was not
complete when this repository was made, earlier rounds had literal failures still being re-judged (8.1: the
software ID differs by design; 8.4; 8.6; 8.7 closed loop), and no proof stamp exists.

Not shown anywhere: behaviour on a real chip (timing, RAM error handling, the flash controller), steering feel, and
tracking above 54 km/h, which is below stock in simulation. The steering plant model is fitted from logs and is
unverified above 3 Hz and near the steering lock. With stock authority a wrong target can move the wheel as far as the
stock torque path can. See `DECISIONS.md` for the limits that were accepted and why.

## Other documents

- `DECISIONS.md`: summary of the design decisions and known limits.
- `spec25/protocol_m1.md`: the CAN protocol between openpilot and the EPS (0x243 angle frame, 0x6B2/0x6B3 status).
- `proof/criteria.md`: the proof rules, written before the first run, with every later amendment.
- `flash_driver/DESIGN.md`: the flash driver.

## License

MIT, see `LICENSE.md`. Copyright (c) 2026-, Zeph Leggett. It covers every file here. The spec files in `spec25/` and
the generated headers in `firmware/cave/gen_*` carry no header of their own: they are kept byte-identical to the
versions the images were built and proven with, whose SHA256 values are recorded in build reports.
