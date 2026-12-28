<!--
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
-->

# Contributing

This is firmware for a car's steering. A small, well explained change is easier to accept than a big one.

> **A changed image is a test image.** Don't flash it to a car. There is no way in this repo to approve one.

## What you can do without a stock backup

The docs, the control law in `spec/`, and its tests. Python 3 with three packages is enough:

```
pip install pytest pytest-xdist numpy
make test-spec
```

`make test-flash-driver` runs too, but skips its simulator. For everything else you need your own stock image, the
compiler and the emulator.
[build-and-flash.md](docs/build-and-flash.md) says how to get them. Nobody will send you a stock image, and please don't
ask for one or attach one to an issue.

## Changing the control law

In this order:

1. **Read why it is as it is** in [decisions.md](docs/decisions.md), and what it protects in
   [safety.md](docs/safety.md).
2. **Change the spec**: `spec/reference_model.py`, constants in `spec/consts.py`, the tune in `spec/calibration.py`. Add a test in `spec/tests/` that
   fails without your change. Run `make test-spec`. If the recorded runs in `spec/tests/golden/` differ,
   `spec/tests/make_golden.py` records them again: look at every difference and explain it. They cover the check of the
   torque's rate at Mazda's torque limit, so most changes don't show in them.
3. **Change the C** in `firmware/src/`: the function with the same name, with the same steps. Run `make cave`.
4. **Compare the two** with `make test-emulator`. It has to find no difference, with damaged inputs too.
5. **Update the pins** that refuse your build (next section), and run `make image` and `make test`.

In the pull request, say what the driver notices, what can go wrong, and which pins you changed and why.

## Example: more torque at 50 km/h

No code changes here, only the calibration and its pins.

1. **Find the number.** The torque ceiling is `ceil6` in `spec/calibration.py`, in output units, at 20, 40, 45, 60, 80
   and 120 km/h. 50 km/h lies between 45 (1213) and 60 (1156), so it is 1194 there.
2. **See how much room there is.** The ceiling has to stay below `ROM_R_VALS` in the same file, the table that Mazda's
   code gets, and above 88 % of it. That table has 1238 at 45 km/h, 1216 at 50 and 1180 at 60. This example takes 1218
   and 1175 for our two numbers, which gives 1203 at 50 km/h. That is almost all there is: with more at 45 km/h,
   `test_a_knot_in_the_wrong_place_is_seen` fails, because it wants some distance to the table.
3. **Change `ceil6`** in `spec/calibration.py`.
4. **Type the same numbers** into its copies: `RAISED` in `spec/confirmed_cals.py`, `R-S1` in `PINNED` in
   `builder/image_values.py`, and `test_the_words_of_every_calibration` in `spec/tests/test_calibration.py`. They are
   there so that nobody changes the torque by accident. `make test-spec` and the builder name the ones you forgot.
5. **`make test-spec`** passes again.
6. **Build**, with a register of your own (see [Pins](#pins)): `V6_IMAGE_REGISTER=/tmp/register.jsonl make image`. It
   says that the sha256 is different from the published one, as it should be. If the builder refuses,
   the last line says why, and `out/image/log.txt` has the rest.
7. **`make test-emulator`** finds no difference.
8. **`make test-builder`**: only the tests `Gate` in `builder/test_car_gate.py` fail. They try the approval for a car
   with your image, and only the released ones may have it. Leave them as they are.
9. **Change the text** that has the old numbers: the torque table and the picture in
   [how-it-works.md](docs/how-it-works.md#torque-and-its-limits), and the table in the README.

For more than that, Mazda's table has to go up too: `ROM_R_VALS` in `spec/calibration.py`, `ROM_R` in
`builder/limit_tables.py`, and `test_the_words_of_every_calibration`. `builder/rom_cap_check.py` allows at most 1213 at
55 km/h and 1180 at 60. Don't widen that check to get a pass.

What you have then is a test image. It isn't for a car.

## Pins

Some checks compare the build with fixed values, so that nothing changes without somebody noticing.

| What is fixed | Where | You meet it when |
|---|---|---|
| Every byte of region 1 | Two hashes in `firmware/checks/region1_pin.py`, and the same two again in `builder/`. Search for `b83708f0` and `d3fe5842` | You change `controller.c`, `arith.c`, `engage_seed.c` or an entry, or use another compiler |
| Raised torque, its table, the enabled checks and the main calibration | `spec/confirmed_cals.py`, `spec/tests/test_calibration.py`, `builder/limit_tables.py` (`ROM_R`), `builder/image_values.py` and `builder/reference_main_calibration.json` | You change a value in `spec/calibration.py`, `ROM_R_VALS` included |
| Constants that the C is written for | `EXPECTED` in `firmware/gen/gen_consts.py` | You change one of them in `spec/`. Read the C that uses it first |
| The spec that the C was generated from | The header made by `make cave` | You edit a file in `spec/` and don't run `make cave` again |
| One image for each BUILD and CAL_ID | `builder/image_register.jsonl` | You build other code with the same calibration. A register of your own is enough for a test build, see below. Otherwise the image needs a new number |
| The image number, a part of the calibration that only makes its CAL_ID different | `IMAGE_NO` and the first word of `rl6` in `spec/calibration.py`, `rl6` in `spec/confirmed_cals.py` and `spec/tests/test_calibration.py`, `ROW_SET_OF_IMAGE` in `builder/limit_tables.py`, `EN_BITS_OF_IMAGE` in `builder/image_values.py` | The code changes and the calibration doesn't. A changed calibration has a new CAL_ID anyway |
| The finished image | The sha256 in the [README](README.md) | Any change |

New code belongs in region 2, 3 or 4 (`safety_checks.c`, `raised_torque.c`). Nothing there is compared byte for byte,
but space is short. To replace a function of region 1, add your address to the lists of redirected calls in
`firmware/cave_regions.py` and `spec/consts.py`, which must agree.

If region 1 itself has to change, both hashes change, in both places. The build refuses and prints the new ones. If a
function in it moves, these addresses have to follow:

- `CALL_LITERALS` and `R1_CODE_LEN` in `firmware/cave_regions.py`
- `R2_LITERALS`, `R2_LITERAL_FUNCS`, `R1_CODE_END` and `R1_CAL_ROWS` in `spec/consts.py`
- the fixed addresses in `firmware/checks/build_checks.py` and `CALL_WORD` in `firmware/checks/hook_gate.py`

For a test build, give the register a file of your own, and leave the one in the repo alone:

```
V6_IMAGE_REGISTER=/tmp/register.jsonl make image
```

openpilot only steers an EPS whose BUILD and CAL_ID it knows, so a new calibration also needs a change in
[zoompilot/opendbc](https://github.com/zoompilot/opendbc).

## What isn't accepted

- Bytes or disassembly of Mazda's firmware, in any form. `make check-clean` finds them if you have a backup.
- A check that is weaker, slower or gone, without a reason that stands on its own.
- An expected value that was edited until a test passed.
- Changes to the boot block, to Mazda's monitor switch, or to what Mazda's lane keep does without angle commands.
- Logs, VINs, route names or other data of a person.

## Style

Follow the file you are in. Comments say what the code does and why, in the present tense, not how it came about. Commit
subjects are under 72 characters: `spec: hold the integrator near the lock`.
