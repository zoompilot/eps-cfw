<!--
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
-->

# Decisions (summary)

Condensed from the project's decision log up to spec revision 2.5.3 (2026-12-07). Each line is a decision that shapes
the code here, with the reason or the consequence that was accepted with it.

## Hard rules

- With stock frames the patched image must behave exactly like stock (logic identity: a stock driver must not notice a
  difference). No stock monitor, clamp, limit or fault check is removed, widened or bypassed.
- One exception, granted by the owner: the stock 3.0 s (750-tick) engage wait after every stop may be shortened, in
  angle mode only. The ROM limit at 0x56438 stays 0x02EE; only the seed routine writes the counter at 0xFFF85C6E.
  Stock frames keep the stock 3.0 s.
- Never written or set: RAM 0xFFF85038 and 0xFFF8503C, the buzzer path, ROM 0x55108; the boot block 0x0000-0x7FFF is
  never modified.
- No image is ever called ready for a car. Reports say what is proven in the emulator, what is not, and what could be
  wrong.

## Design

- The cave lives in erased flash 0x4BB00-0x4EA19 with a calibration block at 0x4EC00; it is reached through two
  repointed stock literals (main hook 0x490CC, engage-seed hook 0x48C00). Every changed byte is attributed by the
  builder; the software ID (F188) changes one separator so a patched unit can be told from stock.
- Stock authority: no output cap below the stock limit table ("we should meet stock authority"). Consequence accepted:
  a wrong target can move the wheel as far as the stock torque path can.
- Steering lock 484 deg, angle cap 470 deg, taper tied to the cap; calibration bounds narrowed to lock <= 490 deg,
  cap and taper <= 480 deg.
- No steering while stopped; steering from just above 0 (openpilot minSteerSpeed 0, steerAtStandstill false), inside
  the stock 1 km/h entry floor and 0.5 km/h drop-out, which stay untouched.
- Engage wait after a stop: 0.5 s (125 ticks) in angle mode. 0.1 s (25 ticks) is a later candidate.
- openpilot's measured steering angle is in the frame of the EPS's own angle (0x082 plus the slewed latched offset).
- Release is ramped (`rl_release_d` 8, because 4 breaks the 250-tick release bound at full authority).
- Driver override law from the override work package, accepted with the comfort criterion restated as "authority is
  not cut by hands-off or resting-hand torque itself".
- Calibration only by reflash, one tune per image; the tune is iterated from on-car reports. The first image uses the
  target tune `cal_target_r5` (CAL_ID 0xF272); `cal_fd_r5` (0x5F86) is built for comparison. The owner confirmed both
  sets of gain values exactly as given; any changed value needs a new confirmation, and the spec enforces that
  (`spec25/confirmed_cals.py`).
- Receiver rules (protocol): a malformed reason-12 frame gives a sticky PROTOCOL refusal; a self-clearing fault stays
  silent for at most 5 s; CAL_INVALID latches on any CAL_INVALID frame. Each fails toward refusing or alerting.
- A single corrupted RAM word (mode class, reference, fault word) must not reach a call the spec calls undefined:
  fixed in spec and C together (2.5.1).
- Honda team practice is adopted where they validated it on their own firmware; their guesses are weighed, not
  adopted, and nothing overrides the hard rules.

## Known limits (open)

- Tracking is below stock above 54 km/h in simulation; a small hold oscillation at 60-80 km/h in the model.
- The plant model is fitted from logs: inertia unpinned, nothing above 3 Hz observed, highway and near-lock stiffness
  not measured.
- The tracking monitor catches a zero-stuck output only 13-15 % of the time.
- The engage-seed fallback is "never less than N ticks", not "always stock".
- Three bits of the 0x211 frame have unknown meaning and are filtered only by the debounce.
- Unverified: RAM ECC behaviour on an uncorrectable error, real-MCU timing, the CRC pointer period (2047 vs 2048),
  whether the telemetry frames reach openpilot, the emulator's data-flash variant vs a real unit, whether 460-470 deg
  can be held at standstill.
- Flash driver: not run on hardware; lock-bit state of the application blocks, the FCU reset hold time and NMI wiring
  are unknown (`flash_driver/DESIGN.md` section 9).
