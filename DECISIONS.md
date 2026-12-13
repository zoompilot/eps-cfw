<!--
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
-->

# Decisions (summary)

Condensed from the project's decision log up to spec revision 2.9 (V4, 2026-12-12). Each line is a decision that
shapes the code here, with the reason or the consequence that was accepted with it. The full history of each
revision is in `spec29/ERRATA.md`.

## Hard rules

- With stock frames the patched image must behave exactly like stock (logic identity: a stock driver must not notice a
  difference). No stock monitor, clamp, limit or fault check is removed, widened or bypassed.
- Stock limits stay stock. The torque ceiling and the slew rate are stock's, in angle mode too. A study of raising
  them (2026-12-12) was not adopted.
- One exception, granted by the owner: the stock 3.0 s (750-tick) engage wait after every stop may be shortened, in
  angle mode only. The ROM limit at 0x56438 stays 0x02EE; only the seed routine writes the counter at 0xFFF85C6E.
  Stock frames keep the stock 3.0 s.
- Never written or set: RAM 0xFFF85038 and 0xFFF8503C, the buzzer path, ROM 0x55108; the boot block 0x0000-0x7FFF is
  never modified.
- Only the owner releases an image for a car, by its sha256, and only after it passes every proof and has a stamp.
  Reports say what is proven in the emulator, what is not, and what could be wrong.

## Design

- The cave lives in erased flash from 0x4BB00, with the calibration block (version 12, 4084 bytes) at 0x4F00C up to
  0x50000. It is reached through two repointed stock literals (main hook 0x490CC, engage-seed hook 0x48C00). Every
  changed byte is attributed by the builder; the software ID (F188) changes one separator so a patched unit can be
  told from stock.
- Stock authority: no output cap below the stock limit table ("we should meet stock authority"). Consequence accepted:
  a wrong target can move the wheel as far as the stock torque path can.
- The output rate is capped twice at stock's slew (5 output units per tick): by the law, with the cap fixed in code
  whatever the calibration says, and by an independent slew monitor that reads no law or calibration word. A refused
  step is never written; the unit stops steering with reason `SLEW`.
- Steering lock 484 deg, angle cap 470 deg, taper tied to the cap; calibration bounds narrowed to lock <= 490 deg,
  cap and taper <= 480 deg.
- No steering while stopped; steering from just above 0 (openpilot minSteerSpeed 0, steerAtStandstill false), inside
  the stock 1 km/h entry floor and 0.5 km/h drop-out, which stay untouched.
- openpilot's measured steering angle is in the frame of the EPS's own angle (0x082 plus the slewed latched offset).
- Release is ramped (`rl_release_d` 8, because 4 breaks the 250-tick release bound at full authority).
- Feed-forward: a target-rate term was added for town turns, and the whole feed-forward is clamped to the authority
  at each speed.
- Calibration only by reflash, one tune per image; the tune is iterated from on-car reports. V3 and V4 use
  `cal_target_r9b` (CAL_ID 0x13B7). The owner confirmed it exactly as given; any changed value needs a new
  confirmation, and the spec enforces that (`spec29/confirmed_cals.py`).
- Receiver rules (protocol): a malformed reason-12 frame gives a sticky PROTOCOL refusal; a self-clearing fault stays
  silent for at most 5 s; CAL_INVALID latches on any CAL_INVALID frame. Each fails toward refusing or alerting.
- A busy telemetry frame gives its counter and page back, so the counter on the wire stays continuous.
- A single corrupted RAM word (mode class, reference, fault word) must not reach a call the spec calls undefined.
- Honda team practice is adopted where they validated it on their own firmware; their guesses are weighed, not
  adopted, and nothing overrides the hard rules.

## Driver hand-over (2.8)

- The firmware only has to make driver override safe like stock. There is no gain ramp: the output gain is the
  smallest of the authority ramp and two hand rules.
- A hand pushing against the output turns the gain down; it comes back slowly once the hand lets go.
- A hand-over latch hands control back to the driver. It reads stock's own override counter (never writes it), so it
  always lets go before stock's own override would: the latch delay plus the release ramp stays within 350 ticks
  (1.4 s) at full output. While latched the unit reports `AUTHORITY_ZERO` and ramps the output to 0.
- An assisting hand (one that helps the turn) never faults the unit.
- The tracking self-check stops steering with `TRACK_FAULT` when the wheel doesn't follow the output. It excuses a
  stall at the torque limit up to a per-speed angle, and a held wheel.

## Revision 2.9 (V4), from the tester drives

- The stall excuse table `TC_STALL_A` is now (0, 6400, 960, 544, 544, 480) A at 0, 20, 40, 60, 80 and 120 km/h, taken
  from stalls logged on real cars: every logged stall at the limit is at least 1.5 times the new threshold. 2.8's
  table faulted on a tester's car at 55 km/h.
- An assisting hand is judged on the commanded target as well as on the shaped reference.
- Assist ticks count toward release: while latched, an assisting hand counts once the delivered output is 0 or on the
  hand's side.
- Fast fall: while the hand rule holds the gain below full, or a hand assists while the output pushes the other way,
  the output falls toward the request at the release rate (`rl_release_d` 8), never past 0.
- While latched, the reference keeps following the target instead of being pinned to the wheel, so the release
  starts from where the target is.
- Unchanged from 2.8: the stock ceiling and slew, the 250 deg/s target rate limit, the speed rows, the calibration
  block and `cal_target_r9b`.
- openpilot side: the "Turn Exceeds Steering Limit" alert is kept. The low-speed hold and roll boost trial switches
  were removed.
- V4 (image `36e29edb`) passed every proof of `proof/criteria_29.md`, has a proof stamp and an owner release decision.

## Known limits (open)

- The plant models are fitted from logs: inertia unpinned, nothing above 3 Hz observed, highway and near-lock stiffness
  not measured.
- The hand rules are tuned on a few testers' drives and on simulated hands, not on a validated hand model.
- The engage-seed fallback is "never less than N ticks", not "always stock".
- Three bits of the 0x211 frame have unknown meaning and are filtered only by the debounce.
- Unverified: RAM ECC behaviour on an uncorrectable error, real-MCU timing, the CRC pointer period (2047 vs 2048),
  the emulator's data-flash variant vs a real unit, whether 460-470 deg can be held at standstill.
- Flash driver (`flash_driver/`): lock-bit state of the application blocks, the FCU reset hold time and NMI wiring
  are unknown (`flash_driver/DESIGN.md` section 9).
