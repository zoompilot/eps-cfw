<!--
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
-->

# V6 (BUILD 0x16, 2026-12-22)

What V6 adds to V5.2. Everything V6 takes over is in `spec30/ERRATA.md` (revisions 2.2 to 3.2) and `spec30/protocol_m1.md`.
The numbers are in `consts.py`; this file says what they are for. V6 was first
driven on 2026-12-22, in one car.

V5.3 (BUILD 0x15, revision 3.3) was dropped and never released. Parts of its code are in V6 (section 2), so names with
`33` and `v53` stay. `consts.set_rev6(False)` is that base. It isn't a version, and nothing here builds it.

## 1. Where the code and the values are

| Place | What |
|---|---|
| 0x4BB00-0x4EF4D | region 1: V5.2's cave, with the 23 literal words of `consts.R2_LITERALS` pointed at the new functions, `tk_count` rewritten at the same size, and one table value (section 5) |
| 0x4EF50-0x4EFFB | region 1's tail: `stage_clamp_v6` |
| 0x4F00C | main calibration, same place and version as V5.2 |
| 0x5B1DC-0x5BFE3 | region 2 (`cave53.c`), then the 12-byte block `cal53` at 0x5BFE4: which parts of section 2 are on, and the assist sets |
| 0x574B0-0x57B9F | region 3 (`cave6.c`), then the 72-byte block `cal6` at 0x57BA0: the raise |
| 0x479F0-0x47FFF | region 4: the rest of V6's code |
| 0x5665A, 0x1D11A | stock's torque table and its monitor's copy, both raised the same way |
| 0x37F17 | the part number's last letter, `D` |

The table's copy at 0x1D11A is in flash block 0x10000, which no earlier version changed. The other changed blocks are
0x30000, 0x40000 and 0x50000. `CAL_ID` is a checksum over all three calibration blocks: 0x3FB6 (0x1A15 for
the image of 2026-12-24, raised with assist set 5 alone).

## 2. Checks taken over from V5.3 (`cal53`, enable word 190)

- **J, motor mode:** angle steering ends when the motor control leaves its normal mode.
- **S, workshop tool:** angle steering ends in a diagnostic or service state.
- **G, assist set:** it steers only with a valid set, one of the ten that exist.
- **K, start angle:** the angle reference latches against stock's own measured offset, with stricter conditions.
- **T, M:** more telemetry on the existing pages.
- Off: I (loss of authority), A (trim below 55 km/h), U (faster unwinding), F and V (other feed-forward). The control
  law and the trim are V5.2's.

## 3. The raise

- **With every assist set, 1 to 10** (until 2026-12-27: set 5 alone). The code has its own list (`QUAL_SETS`), and `cal6`
  has a mask. With an invalid set, and from 105 km/h up, V5.2's torque limit applies. An invalid `cal6` block does the same; it doesn't end the steering.
- **Ceiling** by speed (`v6_rows.json`, set `G4_1850`), never under 862 counts, and never over stock's own limit word.
- **Slew:** V5.2's at every speed, 5296 (stock's 909 counts/s), and so is the slew monitor. `cal6` still holds a faster row,
  `rl6`, and `consts.py` a monitor row, `MON6`. The firmware acts on neither: a faster rise was tried and dropped.
- **Letting go:** a slot over 1728 is taken down in steps of 9 instead of 8, so every release still ends within 216 ticks.
- **Edge of the allowed angle:** output that pushes the wheel further out fades to 0 near the angle limit
  (`taper_v6`, `mul_shr14_env`), and the monitor refuses it beyond (`slew_ok_v6`).
- After a hand override the raise stays away until the wheel is within 1.38 deg of the target again.

## 4. Checks new in V6

- **Runaway** (`away_v6`): counts while the wheel turns away from its target at 6 deg/s or more, double from about
  30 deg/s. From 48.5 km/h.
- **Far from the target:** a wheel that stays far off while the output pushes it further away ends the steering.
- **Second computation** (`sec_check`): the feed-forward and the integrator are worked out again from the inputs.
- **Output check** (`write_permit_v6`, the last step of every call): the output word, stock's request and the memory
  cells they pass through.
- One wrong tick may be a glitch, so these act on the second one within 0.1 s.
- **After an end by a fault or one of these checks, steering stays off until the car is restarted.** V5.2 comes back
  after about a second.

## 5. A line that moved

The old tracking check (`TC_BAND_A`) allows 2.5 deg at 80 km/h, V5.2 2.0. Between 60 and 120 km/h it is a little wider.

## 6. Telemetry

Same frames, IDs, periods and layout as V5.2. IDENT says 0x16. Page 6 (LIMIT) is new: assist set, raise on or off, the
edge and slew flags. The SPEED page has one new bit, a warning: the
wheel has stayed past its target for long with the request near the limit. It ends nothing.

## 7. Tests

`tests/test_v6*.py`, run from `spec60` (`conftest.py` switches V6 on). Files that are the same as V5.2's are links to
`spec30`. `tests/golden/rev6` was made with `gen_golden6.py`.
