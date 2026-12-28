<!--
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
-->

# eps-cfw

Angle steering on the stock Mazda KSD5 EPS (CX-5 2022-2025, and any Mazda with the same unit), for [zoompilot](https://github.com/zoompilot/zoompilot).

It's Mazda's firmware plus a patch. openpilot sends a target angle, and our controller inside the EPS tracks it at 250
Hz. Mazda's own code still drives the motor. Without angle commands, Mazda's lane keep works as usual.

**[How it works, with diagrams](docs/how-it-works.md)**: control loop, torque, your hand, flash map.
**[What protects the driver](docs/safety.md)**: every check, and what isn't covered.
**[Glossary](docs/glossary.md)**: assist setting, panda, BUILD, CAL_ID and the rest.

> **Experimental.** A bad flash can leave you without power steering.
> No warranty, your risk. Not affiliated with Mazda.

## What you get

- **More torque than Mazda's lane keep** below 65 mph, the same above, on all ten assist settings. Only setting 5, a US
  CX-5, has been driven with it, and with the image before this one.
- **Your hand wins.** It gives way from about 2.4 Nm and asks for nothing by 3.6 Nm.
- **panda's limits, checked again in the EPS:** 470 deg, 250 deg/s, 3.6 m/s² lateral, plus a small margin.
- **If a steering check trips,** our steering is off until you restart the car. Power steering stays on.

| Most torque | 12 mph | 25 mph | 31 mph | 37 mph | 50 mph | 65 mph and up |
|---|---|---|---|---|---|---|
| Mazda | 100% | 80% | 50% | 50% | 50% | 50% |
| Ours | 107% | 82% | 69% | 67% | 61% | 50% |

## Which EPS

Application `KSD5-3210X-C-00`, boot `KJ01-3210X-A-00`. The tools refuse any stock image but this one (sha256):

```
a7cb3861d8477bf17005695272feeb0a875b9ddba7be82d2e68b6358f7d6528c
```

There's no Mazda code in this repo. You build from your own backup, or let zoompilot's flasher do it on the device.
`make check-clean` checks that no file here holds 16 bytes in a row of the stock image.

## Build

You need your stock backup, an sh-elf gcc and [sh2a-eps-emu](https://github.com/zoompilot/sh2a-eps-emu) at `ead92b4`.
Copy `env.example.sh` to `env.sh`, fill in the paths, then:

```
make setup-check    # is everything there?
make image
```

You should get exactly this image (V6, BUILD `0x16`, CAL_ID `0x3FB6`):

```
59f571e2d2d318f991e5ac56a5ca1f1a32407a431219e69ab7037013b41945d7
```

This makes a test build. The image has not been in a car. The image of 2026-12-24 (`19393dc8`, CAL_ID `0x1A15`), raised
on assist setting 5 alone, is the one that has.

[Build, test and flash](docs/build-and-flash.md) has the details, and how to get back to stock.

## Test

```
make test-spec      # the control law alone, needs no stock backup
make test           # everything your inputs allow: builder, flash driver, compiled code against the spec, tick by tick
```

## Where things are

| Folder | What's in it |
|---|---|
| `firmware/` | Our code for the EPS, in C, and its build |
| `spec/` | The control law as a Python model, with tests. The C is checked against it |
| `builder/` | Puts our code into your stock image and checks the result |
| `emulator/` | Runs the compiled code in an emulator of the EPS's processor |
| `flash_driver/` | The small program that writes the flash |
| `tools/` | Patch files, and the search for stock bytes |
| `docs/` | [How it works](docs/how-it-works.md), [CAN protocol](docs/protocol.md), [safety](docs/safety.md), [why it's built this way](docs/decisions.md), [build and flash](docs/build-and-flash.md), [glossary](docs/glossary.md) |

Older versions are tags: `v5.2-64d140e7`, `v6-19393dc8` (the image that has been in a car) and `v6-59f571e2` (this
image, in the old layout of the repo).

Want to change something? See [CONTRIBUTING.md](CONTRIBUTING.md).

MIT, see `LICENSE.md`.
