<!--
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
-->

# eps-cfw

Angle steering on the stock Mazda KSD5 EPS (CX-5 2022-2025, and any Mazda with the same unit), for [zoompilot](https://github.com/zoompilot/zoompilot).

It's Mazda's firmware plus a patch. openpilot sends a target angle, and our controller inside the EPS tracks it at 250 Hz.
Mazda's own code still drives the motor. Without angle commands, Mazda's lane keep works as usual.

**[How it works, with diagrams (PDF)](docs/eps_angle_overview.pdf)**: control loop, torque, safety checks, CAN, flash map.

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
`python3 tools/check_clean.py "$EPS_STOCK_IMAGE"` checks that no file here holds 16 bytes in a row of the stock image.

## Build

You need your stock backup, an sh-elf gcc and [sh2a-eps-emu](https://github.com/zoompilot/sh2a-eps-emu) at `ead92b4`.
Copy `env.example.sh` to `env.sh`, fill in the paths, then:

```
. ./env.sh
export V6=1 EPS_SPEC_DIR=$PWD/spec60
firmware/build.sh cave firmware/out/cave60
python3 builder/build_m1.py --v6 --test --cave-dir firmware/out/cave60 --cal R-S1 --letter D --out builder/out/v6
```

You should get exactly this image (V6, BUILD `0x16`, CAL_ID `0x3FB6`):

```
59f571e2d2d318f991e5ac56a5ca1f1a32407a431219e69ab7037013b41945d7
```

This command makes a test build. The image has not been in a car. The image of 2026-12-24 (`19393dc8`, CAL_ID `0x1A15`), raised on assist
setting 5 alone, is the one that has.

## Test

In the same shell:

```
(cd spec60 && python3 -m pytest -n 10 tests)
(cd builder && WP7_V6_CAVE_DIR=$PWD/../firmware/out/cave60 python3 -m pytest test_build_m1_v6.py test_v6_layout.py)
python3 firmware/emu/v6_output_check.py firmware/out/cave60      # output check against the spec
python3 firmware/emu/v6_pair.py firmware/out/cave60 1 30 3000    # whole controller against the spec, tick by tick
```

## More

- `spec30/protocol_m1.md`: the CAN protocol
- `spec60/`: the control spec, as a reference model with tests
- `DECISIONS.md`: why it's built this way

MIT, see `LICENSE.md`.
