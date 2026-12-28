<!--
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
-->

# Decisions (summary)

Condensed from the project's decision log up to spec revision 3.2 (V5.2, 2026-12-17). Each line is a decision that
shapes the code here, with the reason or the consequence that was accepted with it. The full history of each
revision is in `spec30/ERRATA.md`.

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
  confirmation, and the spec enforces that (`spec30/confirmed_cals.py`).
- Receiver rules (protocol): a malformed reason-12 frame gives a sticky PROTOCOL refusal; a self-clearing fault stays
  silent for at most 5 s; CAL_INVALID latches on any CAL_INVALID frame. Each fails toward refusing or alerting.
- A busy telemetry frame gives its counter and page back, so the counter on the wire stays continuous.
- (3.2, V5.2, 2026-12-17) The fast feedback frame goes out on 0x219 instead of 0x6B2: below the panda's race holds
  (extended, base 0x21A) and below most of the bus, where 0x6B2 lost arbitration to everything. Drive 00000200 lost
  0x6B2 for 40-50 ms behind the holds and their backlog and the panda's 36 ms window closed. 0x219 is on no Mazda bus
  on disk (857 routes) or in any DBC or module table read; one stock ROM halfword (the transmit ID table) and the
  cave's checksum constant change, nothing else. 0x6B3 stays (no deadline under 1 s on it). The first draft's retry on
  the next tick is dropped: on 0x219 the mailbox does not stay busy for a frame period. Receivers take each build's
  frame on its own ID (0x13: 0x6B2, 0x14: 0x219) and allow four periods (48 ms). Owner: the structural fix.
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

## Revision 3.0 (V5), 2026-12-13

- Stall term: with the wheel still, a large error and the rate loop out of range, the output is filled up to the
  stock limit and no further. Owner 2026-12-13: "Let's not raise any torque limits yet."
- The reference latches on the mean of 16 agreeing SAS samples. AT_LIMIT is on the wire (layout 5).
- Predictive release of the stall term (owner 2026-12-14: "Do predictive release and continue").
- Stack depth under timing stress may be up to 16 bytes below stock, for 3.0 only (owner 2026-12-14: "yes, if it's
  safe and does not affect stock").
- V5 (image `24c06ac3`) passed every proof of `proof/criteria_30.md`.

## Revision 3.1 (V5.1), from the first V5 drive

The first V5 drive (route 000001ce, 2026-12-14) gave one TRACK_FAULT after the driver helped through a 62 km/h curve
and let go. Stock torque steering has no such dropout; angle mode must not either, and the self-check must keep
catching an EPS that steers wrongly on its own. Full record: `spec30/ERRATA.md` "Revision 3.1".

- Six changes. 1, 3 and 4 and the first calibration: owner 2026-12-14, approved in principle, the hold as "Full hold",
  then "I approve, continue and complete the firmware so we can test on car". 6 and the final calibration: the session
  sign-off of 2026-12-15 (below).
  1. The whole feed-forward is cut to the limit of the tick, min(A(v), stock limit), not A(v) alone.
  2. `ffcap_d` is 862 (the stock limit's floor) from 40 km/h up.
  3. The self-check counts a wrong-way push double only when the output pushes away from the reference by more than
     the feed-forward itself does.
  4. The self-check holds its counter while the slew limiter is bringing the output round toward the reference.
     Consequence accepted: a stuck output mid-turn is caught up to 1.10 s later than on 3.0.
  5. `ks_q16` from 40 km/h up is fitted to hands-off holds in the 15 logged drives (18432, 20480, 26624, 34406). The
     x 0.75 scale approved on 2026-12-14 was withdrawn the next day: the result turned on the scale.
  6. The integrator unwinds 4 times as fast while it opposes an error above 2 deg, stopping at zero, and is cut to
     100 output units when the reference crosses zero faster than `v_freeze`. Reason: with the 0.6 road-stiffness
     plant judged, the five-change law still tripped (the integrator carried one curve's correction into the
     mirrored curve).
- Changes 2 and 5 are a new calibration, `cal_target_r9c` (CAL_ID 0xFA90; `spec30/confirmed_cals.py` DECISION_31).
  `cal_target_r9b` is unchanged.
- BUILD 0x13. No new state word, calibration word or wire change; layout 5.
- Stack (2026-12-15): `ff_cap` is inlined into `stage_ff`, so the cave's stack depth is 364 bytes (3.0: 376). The
  16-byte allowance of 3.0 is not extended: 3.1 must not go deeper than stock at any stress level.
- Dropout tests D1-D4 are proof 8.11. Owner 2026-12-14: D2 recovery within 2.0 s, or 3.0 s when the excess error never
  passes 6 deg. Owner 2026-12-15: "yes, judge 0.6x too. Use all of the angle logs we have available" (the 0.6 plant
  is judged in D2 for faults and in D4; D1 replays 15 drives).
- Session sign-off, owner 2026-12-15, for the coordinator's recommendations as a whole and not item by item: "I sign
  off on what you recommend for this session, I expect to come back to the safe, performant, and dropout free
  firmware ready to flash on unstable-danger", then "I want the BEST implementations in this firmware, you have 8
  hours to build and proof it" and "dropout is a safety issue we do not want to happen". Under it: change 6, the
  final `cal_target_r9c`, and everything in `proof/criteria_31.md` that the owner did not word himself (the static
  feed-forward bound as proof 8.12, the pins, the mutant list, the 8.10 studies run on r9c with their 3.0
  thresholds, D2's "within 2.0 deg of the plan" rule, D2's recovery on the 0.6 plant reported and not judged).
- Known cost: under changes 3 and 4 the double count is reached only by an output away from the reference that
  neither the feed-forward nor a turning slot explains. One wrong-way test vector is caught 0.47 s later than on 3.0.
- V5.1 (image `cedbe5c7`) passed every proof of `proof/criteria_31.md`, under the two owner rulings of 2026-12-15,
  and was released for cars.

## Revision 3.2 (V5.2), 2026-12-17

The owner's drive 00000200 lost 25-35 % of 0x6B2 / 0x6B3 in two windows (lowest priority on bus 0, behind the radar
race holds) and raised "EPS Is Not Accepting Steering" five times. The high-speed review of the same day measured a
steady SAS - THETA offset of up to 0.84 deg per drive at speed (0.22 m of lane offset on the worst drive). Full
record: `spec30/ERRATA.md` "Revision 3.2" (N1-N5 the frame ID, N6-N10 P1).

Owner session sign-off, 2026-12-17, given in the conversation. Approved:
1. The fast feedback frame moves to 0x219 (stock ROM halfword 0x42C78, the transmit ID table's handle 2:
   0x1AC8 -> 0x0864). Stock's own CCP DAQ / measurement frame, which uses the same handle, moves to 0x219 with it.
2. P1, the THETA trim, in the firmware. There is no trim on the host side.
3. Wire THETA (0x219, and 0x6B2 on 3.1) carries the trimmed theta_law. The learned trim is sent on a 0x6B3 telemetry
   page (TRIM, page 4).
4. P1's constants are code constants. The calibration stays `cal_target_r9c` (CAL_ID 0xFA90): no calibration word,
   no new calibration.
5. The host alert change: an angle EPS drop counts toward "EPS Is Not Accepting Steering" only when lateral control
   is still on.
6. V5.1 acceptance stays while cars move to V5.2: receivers take 0x6B2 from BUILD 0x13 and 0x219 from BUILD 0x14.

- **Handle 2 is used by the CCP measurement sender only** (confirmed from the stock listing before the sign-off). The
  stock can_transmit (0x38AA4) is called with a constant handle from 0x2219A (r4 = 2: the CCP measurement sender
  0x22108, gated by the CCP key at standstill), 0x222C4 (1), 0x37754 (3), 0x3C6A6 (4, 5, 6 from the table at 0x437FC)
  and 0x3DE8A / 0x3DED0 / 0x3DF64 / 0x3DFEC (0). The ID table at 0x42C74 is read only at 0x38C44, which indexes it by
  the handle; no code or data refers to 0x42C78 directly. So the patch moves exactly two senders: the cave's fast frame
  and the CCP DAQ frame, which no logged drive or emulated stock run has ever sent.
- **P1 as built** (BUILD 0x14, ERRATA N6). The trim is learned at v >= 55 km/h on quiet ticks (SAS valid, |MOTOR_W|
  <= 2 deg/s, |DRIVER_T| <= 3 counts, |slot| <= 300), toward SAS - theta, with tau 10.08 s, at most 0.0501 deg/s and
  a clamp at +-1 deg. It is applied with k(v), which is 0 at and below 40 km/h and 1 from 55 km/h. The latch, the
  mismatch and drift monitors and the engage gate keep the raw theta, so a wrong trim cannot hide a disagreeing EPS
  from them, and the trim stays inside latch_tol16 (1.5 deg). Every path without a reference clears the trim, and so
  does every init. Consequence accepted: the trim is relearned after every unlatch and every ignition (10-30 s of
  straight driving at speed).
- **Bit-identical below 40 km/h** (ERRATA N8): with k = 0 the law's theta is the raw theta, and wire THETA is too. The
  spec tests compare every V5.1 golden whose speed never passes 40 km/h, and one tick from any state with any trim
  word. Only IDENT's BUILD, the fast checksum (0x219) and the 0x6B3 slot that became TRIM differ.
- **State base in r13.** P1 did not fit the cave (306 bytes over). The state block's base is now a GCC global register
  variable (r13). The trampoline saves stock's r13, loads STATE_BASE and restores r13 on return (16 bytes of stack
  there, 3.1: 12). Cave 13390 bytes, 190 left. The builder's static scan carries the constant r13 into callees.
- **Proof profile 3.2** (`proof/criteria_32.md`): the 3.1 criteria unchanged, plus the 3.2 pins and proof 8.13 (the
  trim). The two owner rulings of 2026-12-15 (8.5's 16-byte stack allowance and 8.6 (a)'s bounded rule) were given
  for image cedbe5c7 only. They are not carried over: a 3.2 image is judged by the strict rules unless the owner rules
  for its sha256 (`proof/suite.py` RULED32_IMAGES).
- **Ruling 2026-12-18** (`proof/ruling_2026-12-18_a86a_v52.md`). The owner ruled the bounded rule of 8.6 (a) for
  TEST image 64d140e769d595c1991e520d1a063f478a13791507255e8553277e94d1accd09 ("Yes. I approve the 5.2 changes").
  It covers 8.6 (a) only; 8.5 stays strict and passed strict. RULED32_IMAGES is now one set per rule.
- V5.2 (image `64d140e7`) passed every proof of `proof/criteria_32.md`, has a proof stamp, and has an owner release
  decision.

## V6 (BUILD 0x16), 2026-12-22

- **V5.3 was dropped.** It was built (BUILD 0x15) and never released. V6 keeps its checks on motor mode, workshop tool,
  assist set and start angle, and leaves its changes to the control law and the trim out (`spec60/ERRATA.md` section 2).
- **One raised image, bar V5.2.** The raise is for assist set 5 alone. Set 8 was considered and would first need a logged
  drive of a car that has it. The raise ends at 105 km/h.
- **V5.2's law and angle limit stay.** Only the torque ceiling and the checks differ. The slew is
  V5.2's too: a faster one below 60 km/h was tried and dropped, and its row in the calibration isn't read.
- **The stock torque table is raised too, with its monitor's copy.** Otherwise stock's own limit would cut the raise.
  The copy is in block 0x10000. Accepted: no unit had been seen to erase that block. One has since,
  on 2026-12-22, and was driven the same day.
- **After a fault, off until restart.** A check that trips once may have found a broken unit. V5.2 tries again after
  about a second.
- **Checks act on the second wrong tick within 0.1 s**, so that one glitch doesn't end the steering.
- **The old proof suite was replaced, for this image only.** It was never run on the final code. The builder's gate asks
  for it, and passing it would have meant writing "pass" for tests that didn't run. So the gate takes a fixed list for
  `19393dc8` that names what was met, what wasn't and what was never run (`builder/v6_fixed_list.py`). For any other image
  the full list stays, and it has no numbers filled in yet, so it refuses.
- **The hold stays.** `V6_HOLD` refuses every raised image for a car except `19393dc8`, and that one still needs the owner
  file and the list with its logs.
- **No two images alike.** openpilot knows an image by BUILD and CAL_ID. `builder/v6_register.py` refuses a second image
  with the same pair and other bytes.
- **Accepted with it:** the rows not met and not run (`builder/v6_fixed_list.py`).

## V6 on every assist set, 2026-12-27

- **The raise is for all ten sets** (owner: "every platform will have same authority as my personal CX-5 test car"). It
  replaces "for assist set 5 alone" above, and the logged drive that set 8 was to have first. Same ceilings, same
  speeds: only `QUAL_SETS` and `raise_mask` change (0x0020 to 0x07FE), and the image number (125 to 126).
- **Image `59f571e2`, CAL_ID 0x3FB6, has a car build** (2026-12-27), for zoompilot's `unstable-danger` only. Three rules
  written for `19393dc8` alone now take this image too: `V6_HOLD`, `V6_OVER_REL_T0` (torque over 1728 u) and the fixed
  proof list (`builder/v6_fixed_list.py`), which has a table and a ruling of its own for it. `develop` and `main` need a
  new ruling.
- **The owner accepts what the higher limit changes on other cars** (2026-12-27).
- **Open for other cars:** a CX-9 is computed at 1.04 m off after a sudden full reversal in a curve, over the 1.0 m line.
  For the Mazda3 the records disagree on how hard the torque turns it. Nothing was worked out for the Mazda6 and the
  Australian CX-5.
- **Not shown for the other sets:** the plant, the feed-forward and the driver's override effort were fitted and driven on
  set 5. Set 8 (CX-9) has one computed override effort, 4.1 Nm at worst. Sets 3 and 4 have about two and a
  half hours of angle driving on V5.1 and V5.2, never raised. Sets 1, 2, 6, 7, 9 and 10 have none on record.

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
