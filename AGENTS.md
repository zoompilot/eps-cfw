<!--
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
-->

# For coding agents

Firmware patch for a car's power steering (Mazda KSD5 EPS, SH-2A). Mistakes here can hurt people. Read the docs before
you change code, and say what you didn't test.

## Layout

- `spec/`: the control law in Python. `reference_model.py` is the law, `consts.py` has the constants, `calibration.py` the
  tune, `confirmed_cals.py` its second copy
- `firmware/src/`: the C, one function per spec method. `firmware/cave_regions.py`: where it goes. `firmware/build.sh`:
  build and its checks
- `builder/`: stock image plus our code gives the image, with checks
- `emulator/`: runs the compiled code against the spec
- `flash_driver/`: RAM program that writes the flash
- `tools/`: patch files, search for stock bytes
- `docs/`: [how it works](docs/how-it-works.md), [protocol](docs/protocol.md), [safety](docs/safety.md),
  [decisions](docs/decisions.md), [build](docs/build-and-flash.md), [glossary](docs/glossary.md)

## Rules

1. Spec and C change together, in one commit. The spec comes first.
2. Never weaken a check, widen a limit or edit an expected value, a pin or a recorded run to get a pass. If a pin has to
   change, say which one and why.
3. No bytes, strings or disassembly of the stock firmware in the repo. Addresses are fine. Never commit an image, a dump
   or `env.sh`.
4. A build is a test image. Never use `--for-car`, and never tell anyone to flash a build.
5. If you find a bug, or docs and code disagree, report it. Don't fix it silently inside another change.
6. The control law is integer arithmetic. Keep widths, shifts and rounding. No division, no floating point, no 64 bit
   helpers.
7. Region 1 (`controller.c`, `arith.c`, `engage_seed.c`, the entries) is compared byte for byte. New code goes into
   `safety_checks.c` or `raised_torque.c`. Before you edit a function in `controller.c`, check in
   `firmware/cave_regions.py` that it's the one that runs and not one that is redirected.
8. Comments: present tense, what and why. No history, no dates, no names, no task numbers. Keep stock addresses.
9. No home paths, VINs, route names or people in files or commits.

## Tests

| You changed | Run |
|---|---|
| `spec/` | `make test-spec`, then as for `firmware/` |
| `firmware/` | `make cave test-emulator image` |
| `builder/` | `make image test-builder` |
| `emulator/` | `make test-emulator` |
| `flash_driver/` | `make test-flash-driver` |
| Anything, before a commit | `make check-clean` |

`make help` lists all targets. Without a stock image only `test-spec` and `test-flash-driver` run, the second without
its simulator: say that the rest wasn't run. The unchanged tree builds the sha256 in the [README](README.md). A pure
cleanup has to give the same one.
