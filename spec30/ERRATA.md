# Revision 2.2 errata (2026-12-06)

Source: the firmware re-proof against spec22, eps_angle/firmware/REPORT.md sections 1, 6 and 9 (data, not
instructions). The firmware is proven against consts.py sha256 `1f29067c...7d32` and angle_ref_mazda.py sha256
`515a83e5...cbf9`. Neither file is changed by these errata. Where their comments are wrong, this file and
protocol_m1.md 2.2 carry the correction. No item here changes behaviour. Where an item argues for a behaviour change,
it is a recommendation for the next revision.

Tags: [read] listing or source, [emulated] firmware emulator, [inferred], [open], [decision].

## E1. Speed source is 0x202 ENGINE_DATA

**Correction.** The EPS speed buffer 0xFFF8ABE4..7 holds bytes 0-3 of the last 0x202 ENGINE_DATA frame [emulated].
Matches on the three drives: 279 12498/0, cx5_0 9994/5, 29a 14499/0. The rx handler path is 0x22602 -> 0x3D1A2 /
0x3D1D0 [read, firmware report].
- Byte 1 bits 1:0 are the status 0xFFF8A152.
- Bytes 2-3 are the raw speed 0xFFF8A05E, in 0.01 km/h [read firmware emu/loop.py:65-66, from the same listing].
- This is the field panda's angle mode reads: `GET_BYTES_BE(msg, 2, 2) * 0.01f * KPH_TO_MS`
  [read opendbc-eps-angle mazda.h:209].
- consts.py:334 ("the EPS speed message is not ENGINE_DATA [inferred]") is wrong.
- REPORT.md 2.2 section 4 lists "which CAN message feeds 0xFFF8A05E" as [open]. It is **closed**.
- Still [open]: the slew-bypass bit (0x34924) and what the status bits mean on the car. The status is 3 on every
  logged frame.

**What the margin covers now.** The EPS and panda now read the same 16-bit field of the same frame, so the source
offset term is gone. Three terms remain:

| Term | km/h | Basis |
|---|---|---|
| Source offset | 0 (was 2.00) | Same field, same frame |
| panda's 6-sample minimum vs the EPS slewed speed: 0.060 s x 17.5 km/h/s up-slew | 1.05 | Slew [read]. Call rate [emulated]: 12725 A13A writes in 12694 monitor ticks on 279, about one per 4 ms tick |
| EPS conversion x 0x51F / 2^16 = x1.0002, at most +0.12 raw at 600 | 0.06 | [read] |
| **Total** | **1.11** | **3 counts (1.5 km/h)** |

- Every other timing effect makes the EPS read *lower* than panda's, which is the safe side for the rows:
  - the EPS samples the frame after panda does;
  - its conversion truncates to 0.5 km/h;
  - its slew lags a rise.
- The reviewer's worst fuzz case was 2.27 km/h with a 2.0 km/h injected bias, so 0.27 km/h net, below 1.11.

**Verdict.** 7 counts is over-generous by 4 counts (2.0 km/h, the retired source term). Cost of the extra 4 counts,
EPS clamp row against panda's limit at the true speed:

| v (m/s) | panda (deg) | margin 3 | margin 4 | margin 7 (2.2) |
|---|---|---|---|---|
| 10 | 130.3 | 142.8 | 147.3 | 162.3 |
| 15 | 57.5 | 60.9 | 62.0 | 65.7 |
| 20 | 34.1 | 35.6 | 36.0 | 37.4 |
| 30 | 18.2 | 18.8 | 18.9 | 19.3 |

- The rate row is the same at margin 3 and 7 from 15 m/s up. At 10 m/s it is 192.0 vs 217.6 deg/s, against panda's 179.2.

**Recommendation for the next revision** [decision deferred to the lead]:
- Set CLAMP_SPEED_MARGIN_RAW = 4 (2.0 km/h): the 3 derived counts plus 1 count while the 0x34924 slew-bypass bit is
  [open]. With the slew bypassed, the up-slew no longer bounds the 1.05 km/h term; only the wheel-speed signal's own
  rise over 60 ms does.
- Go to 3 once the bypass bit is shown to be off on the car.
- Drop SPEED_SOURCE_OFFSET_KPH from the derivation and fix the consts.py comment in the same revision.
- tests/test_errata22.py::test_same_message_margin pins the 1.11 km/h and the 3 counts.

## E2. Negative control ShaperHardStop now uses the 2.2 rate saturation

- The class saturated v to `shaper_rate_max_q8` (2.1). It now saturates to `self._rate` = min(rate_max,
  rate_row[v]), set by stage_clamp exactly as in the 2.2 shaper.
- It now differs from the spec only in the revision 1 hard stop at the clamp, which is what its firmware mutant
  (neg_shaper_hard_stop) builds.
- The firmware's 354 golden / 45 random22 mismatch ticks between class and mutant were all rate-row binds.
- tests/test_errata22.py::test_shaper_hard_stop_class_keeps_the_rate_row, on override_release:
  - the class never exceeds the row and binds on it;
  - the spec never exceeds it;
  - the pre-E2 class does exceed it.
- The class is still caught (golden).

## E3. Stock readers of 0xFFF8A168

consts.py:55 says "no reader found". That is true only for direct references. Three stock readers load it as
`mov.b @(2,rN)` with rN = 0xFFF8A166 (base + 2) [emulated, rwatch22 census]:

| PC | Reads on 279 M1 |
|---|---|
| 0x2B7D2 | 12695 |
| 0x2E1C6 | 4232 |
| 0x4B792 | 4944 |

- The listing's direct-reference scan cannot see base-relative loads.
- The cave reads A168 once per call (snapshot read at 0x4BD8A) and never writes it, nor A13A.
- Stock reader PCs and counts, writer PCs, write counts and value histograms are identical in the stock and test images
  [emulated].
- What the three readers do with the flag is [open]. It does not matter to the cave, which only reads.

## E4. Speed-loss latency: the first second after 0x202 stops

**Fact** [emulated, speed_silence runs, stock and test images identical]:
- When 0x202 stops, the status bits are not refreshed. The flag is set only by the A14C bit-22 timeout, about 1.0 s
  after the last frame.
- At that point A13A = 200 at once, reason 11 for one call, and stock exits state 6 for 7 (E5).
- For the first ~1.0 s:
  - A168 = 0;
  - A13A holds the last value;
  - A13E slews to it and stays;
  - the cave steers on the held speed, exactly as stock steers its own torque on that held speed.
- Reason 11 covers status loss (byte 1 bits 1:0 != 3, immediate) but not silence.

**What bounds the hazard in that second.**

1. *The rows match panda's.* Both sides hold the last 0x202 sample. panda's vehicle_speed buffer is updated only by
   0x202 [read mazda.h:207-209], so panda's limits are evaluated at the same held speed. The EPS rows are never
   tighter than panda's there (test_held_speed_rows_match_panda_at_the_held_speed). Within the first second the cave
   and panda agree with each other; both are off from the *true* speed.
2. *panda blocks DRIVE only after 1.0-2.0 s.* The rx check for 0x202 is 100 Hz with `.ignore_counter` and
   `.ignore_checksum`. It turns lagging when more than 1 000 000 us have passed since the last frame, and it is
   evaluated only in safety_tick at 1 Hz. exit_controls / mads_exit_controls then clear lateral, and DRIVE is refused
   [read opendbc-eps-angle safety.h:281-310]. So panda reacts 1.0 to 2.0 s after the last frame, never before the
   EPS's own bit-22 timeout (~1.0 s).
3. *The openpilot car port drops DRIVE first.*
   - CarState reads `cp.vl["ENGINE_DATA"]`. CANParser adds the message on first access and learns its frequency
     (capped at 100 Hz). It is invalid when more than 10 periods (~100 ms) pass without a frame, and `can_valid`
     falls after CAN_INVALID_CNT = 5 invalid updates (~50 ms at 100 Hz) [read opendbc parser.py:25-215].
   - selfdrived adds canError (IMMEDIATE_DISABLE) on `not CS.canValid` [read selfdrived.py:448].
   - The angle sender returns to STANDBY as soon as latActive drops [read opendbc-eps-angle car/mazda/angle.py:30].
   - Result: a compliant openpilot leaves DRIVE about 150-160 ms after 0x202 stops [inferred from those constants; not
     run]. The 1 s window is reached only by a sender that keeps sending DRIVE on a dead bus, which panda then passes
     for 1-2 s.
4. *The stock analogue.* With stock torque LKAS, the same held speed drives stock's own speed-scheduled limits for the
   same ~1.0 s. The cave does not open a window stock does not already have.

**Worst case.**
- The rows are evaluated at the held speed v_h while the car moves at v_h + dv.
- Longitudinal acceleration of a CX-5 2.5 NA [inferred, not measured]: at most about 4 m/s² below 15 m/s and about
  2 m/s² at 30 m/s. Over the 1.0 s window that gives dv ≤ 4 m/s at low speed and ≤ 2 m/s at 30 m/s; over panda's
  2.0 s, twice that.
- Braking only makes the held speed higher than the true one, so the rows are tighter than the truth (availability,
  not hazard).
- Steady lateral acceleration of the clamp-row angle, using the model panda and the rows share
  (tests/test_errata22.py::test_held_speed_worst_case and scratchpad held_speed.py):

| v_h (m/s) | dv (m/s) | clamp row (deg) | a_lat at v_h | a_lat at v_h + dv |
|---|---|---|---|---|
| 10 | 0.64 (compliant openpilot, 0.16 s × 4 m/s²) | 162.3 | 5.46 | 6.14 |
| 10 | 4.0 | 162.3 | 5.46 | 10.13 |
| 20 | 4.0 | 37.4 | 4.28 | 5.67 |
| 30 | 2.0 | 19.3 | 3.98 | 4.31 |
| 5 | 4.0 | 470 (cap) | 4.14 | 12.95 |

- The rate row behaves the same way. At v_h = 10 it allows 217.6 deg/s, which is 7.3 m/s³ of lateral jerk at the held
  speed and 13.6 m/s³ at 14 m/s.
- So in the worst case (a non-compliant sender, hard acceleration, the full window), low-speed angles the rows allow
  can exceed tyre grip at the true speed. At highway speed the error is about 10 %.
- The jump row is held the same way, at panda's per-frame delta for the held speed, which is again what panda itself
  passes.

**Recommendation for the next revision.**
- **Primary, panda (opendbc).** In angle mode, block DRIVE when the last 0x202 is older than a few periods (for
  example 50 ms = 5 periods). Do it with a timestamp, the same way MAZDA_ANGLE_MEAS_MAX_AGE gates on 0x082
  [read mazda.h:199-201]. This shrinks the panda-passed window from 1-2 s to 50 ms with no EPS change. Strongly
  recommended.
- **Cave-side 0x202 freshness check: yes, next revision, but only as a read of stock's own rx timeout state.** 0x202
  has no counter or checksum the EPS checks (panda ignores both), and bytes 0-3 do not have to change between frames,
  so the cave cannot infer freshness from the buffer. The counter or timestamp behind A14C bit 22 has to be found
  first [open]. If it is found, gate reason 11 on "0x202 older than N ms" (N ≈ 50) as a snapshot read. This is not a
  stock monitor change, and it narrows only the cave's own authority.
- If it is not found, the cave's held-speed behaviour stays identical to stock's, and the panda rule above carries the
  protection.

## E5. The substitute is a stock exit

- At the 250-call substitute (A13A = 200 after status loss), stock leaves LK state 6 for state 7 by itself: C21 0,
  fade 3, a transient fault-bitmap bit 0x20 (0x08 on the bit-22 path).
- This happens identically in the test and stock images [emulated, speed_status 1.5 s and speed_silence 1.5 s].
- The SUBST path in the cave (reason 11 with SUBST = 1 on PAGE_SPEED) is therefore live for about one called tick.
  After that the cave sees STOCK_INHIBIT and releases at the release rate.
- SUBST stays useful as telemetry: it shows why stock left.
- The 2.2 golden speed_invalid keeps LK state 6 through its substitute phase. That is a synthetic input combination
  that stock does not hold for more than about one tick. The vector still exercises the gate correctly (the gate
  must hold whatever stock does), but it is not a stock-realistic trace.

## E6. A168 == 0 does not mean a speed frame was received

**Fact.** A168 reads 0 from 0.22 s after reset, about 0.78 s before the first 0x202 frame (~1.0 s) [emulated]. The spec
reads A168 only as "no reason to distrust the speed this tick" (protocol_m1.md 2.2, E6). No 2.2 text or code path
treats it as proof of reception.

**Can anything steer in that window?** No, on three arguments (the second alone suffices):

1. *The cave does not run.* It is called only on output-path ticks: 0x48AEC predicate, D[1] 0xFFF85C21 == 1 or a
   fade or buzz in progress [read angle_ref path_next_tick].
2. *It would not steer if it did run.* DRIVE needs all of the following [read angle_ref stock_inhibit, protocol 2.2]:
   - LK state 6, valid variant and no FAULT_WORD & 0x600;
   - ARMED, which needs a good STANDBY sequence of 0x243 frames;
   - REF_LATCHED, which needs latch_ticks of agreement with the SAS.
3. *Stock is nowhere near state 6 that early.* On the three drives LK state 6 first comes at 19.7 s or later
   [emulated].

Whether stock's state-6 entry itself requires a received 0x202 is [open]. The argument does not rest on it.

**The cave's own exposure.** Even if state 6 and a full DRIVE handshake were possible before the first 0x202:
- A13E would hold its reset value. Its value before any frame is [open]; a value of 0 gives the most permissive rows.
- panda would refuse DRIVE: before the first 0x202, panda's rx check reports invalid every safety_tick and calls
  exit_controls [read safety.h:298-305].
- openpilot would refuse to engage: canValid is false until ENGINE_DATA is seen.

Recommendation: none for the cave. Keep the meaning in the text.

## Files

All in eps_angle/spec22/:
- ERRATA.md: new, this file.
- protocol_m1.md: section 2.2, the speed bullet: E1, E3, E4, E5 and E6 in short.
- negative_controls.py: ShaperHardStop (E2).
- tests/test_errata22.py: new, 5 test functions (8 tests with parametrize).
- Unchanged, verified by sha256 before and after: consts.py `1f29067c0274946af099c7a0f7136345e888bac218275509ade6486de4377d32` and
  angle_ref_mazda.py `515a83e5a2d44031bdc94a2fc60eeee71868ab287db6b7dc1b99e4982aaccbf9`.

# Revision 2.5.1 (2026-12-07)

Source: firmware/HANDOFF_25.md section 5 (data, not instructions) and the lead's decisions of 2026-12-07 (fix D1 in
spec and firmware together; R3 latches on the reason alone). Cave code changes, so **BUILD_ID 0x08**; no layout,
calibration or other constant change. consts.py sha256 is now
`fa1821be127278005b63401039f61e82d0974955d9cae0cc1c6baa8f13620701` (2.5: `a87a892c...e40f2`); the only change is
BUILD_ID and its comment. The 2.5 goldens are kept, frozen, in tests/golden/rev25/.

## F1. State check and before-use steering words on every call that may steer

- **2.5**: `_fw_tick` ran `state_ok()`, and stage_scrub checked STEER_WORDS and the knots, only when the previous
  call's mode_class was exactly 1. Three corruptions skipped both and could reach `steer()` (the spec then raised its
  own SpecError):
  - mode_class 2..255 (firmware unit sweep: gen24 "mixed", cal ff_clip, seed 0x5A7E + j, tick 322, poke mode_class ^
    32) [tested, reproduced];
  - mode_class 1 -> 0 while armed or steering: the stock path does not disarm, so a DRIVE frame on that call or the
    next re-enters angle mode armed (D1 in the first 2.5.1 draft) [emulated: the 2.5 build 98eaedf5 steered on that
    call, reason 0, with the steering words unchecked; tools/mode_sweep.py noassert, base steer_frame v=0];
  - armed or steering 0 -> 1 in stock mode, then a DRIVE frame.
- **2.5.1**: both are gated on `entry_live` = mode_class, armed or steering not 0 at entry (read once, before the
  scrub), and state_ok also requires `mode_class != 0 or (armed == 0 and steering == 0)`. Every one of the three is a
  STATE_FAULT on its own call (slot 0, both frames at once, block re-initialised next call). cave.c gets the same
  change (BUILD 0x08).
- **Reachable states are unchanged** [tested]: armed or steering at entry implies mode_class 1 (armed is set only by a
  STANDBY, which sets mode_class 1 first; torque frames, gap_reset and the magic init clear armed; the stock path and
  gap_reset clear steering). Evidence: with BUILD_ID held at 0x07, every 2.5 golden (36 tick, 14 seed) reproduces byte
  for byte (tests/test_rev251); a probe at every call entry of every unpoked golden finds entry_live == (mode_class 1);
  all goldens were regenerated before the BUILD bump and were byte-identical.
- **Stock mode**: a corrupted flag there now gives one STATE_FAULT call (slot 0 instead of stock's value on that call,
  one frame pair, counter 0). 2.5 also wrote the slot on such a call without a frame (one release step) and sent a
  frame pair. Needs a corrupted state block, so stock-frame identity is unaffected.
- **Goldens**: new `ticks_mode_class_flip` (mode_class 1 -> 33, 129, 3 while steering; 0 -> 4, 64 in stock mode) and
  `ticks_flag_flip` (mode_class 1 -> 0 with a DRIVE frame on the call, without one, and while armed in STANDBY; armed
  0 -> 1, steering 0 -> 1 and armed 0 -> 1 followed by DRIVE frames, in stock mode). Each flip is reason 13 on its own
  call and nothing steers until STANDBY then DRIVE. All other goldens change only in the IDENT page's BUILD byte and
  checksum (1810 frames, tools/ident_only.py: 0 other differences).
- **Negative controls**: `StateCheckOnlyAfterMode1` (the 2.5 gate; caught by mode_class_flip, raises SpecError) and
  `StateGateModeOnly` (the first 2.5.1 draft, mode_class != 0 only; caught by flag_flip, raises SpecError).
  detect_golden now also counts a SpecError as caught.
- **Property** (tests/poke_property.py, in test_rev251 at 2 runs per scenario): random bit flips of random state-block
  fields (half of them flags, forced 0/1 flips included) at 6 random ticks of every golden scenario; the spec never
  raises SpecError. The first 2.5.1 gate does (6 of 38 runs at 1 run per scenario).

### Site by site, spec vs firmware, after the change

| Site | spec (angle_ref_mazda.py) | cave.c (2.5.1 copy) | Agree |
|---|---|---|---|
| entry gate | entry_live: mode_class, armed or steering != 0, read before the scrub | `live`, same expression, before stage_scrub | yes |
| before-use STEER_WORDS and knots | `if live` | `if (live)` | yes |
| spec `_live_ok` (steer() assertion) | = live when the checks passed | none | steer() is unreachable with live 0 (needs ARMED at entry) |
| gap reported (reason 12) | mode_prev == 1 or armed or steering | same | yes |
| mode restored after gap_reset | set(mode_prev) | (uint8_t)mode_prev | yes |
| state check gate | live and cal_state == 1 | same | yes |
| state_ok flag terms | each in (0, 1); mode_class != 0 or (armed, steering both 0) | `<= 1` unsigned; same implication | yes |
| stock path | mode_class == 0 | == 0 | yes |
| STALE latch, ANGLE_MISMATCH latch | mode_class == 1 | == 1 | yes |
| intake writes, gap_reset, magic | 0 / 1, 0, zeroed | same | yes |
| permit, telemetry, armed_bit, seed routine | no mode_class read | same | yes |

The gate is read before stage_ticks, so a gap on the same call (gap_reset disarms, clears steering and restores
mode_class) is checked on the post-reset words: mode_class 0 with armed 1 plus a gap passes the check, and the stock
path runs disarmed. Same in both.

Emulator evidence [emulated], cave build a5ce25b4 (2.5.1 copy) next to this spec: mode_sweep over 0..255 of
mode_class, armed and steering, 8 bases each, poke call and 5 after: 0 mismatch ticks in all three; mode_class 1 -> 0
in the steer bases is now reason 13 (2.5 build: reason 0, steering); armed or steering 0 -> 1 in stock mode is reason
13. ticks --golden-only: 38 scenarios / 21780 ticks and 14 seed scenarios / 22800 ticks, 0 mismatches. Cost: +8
cycles on every steering call and every stock-mode call, +4..10 on other angle-mode calls (paired by tick on the 36
common goldens, before build 98eaedf5); image 10850 -> 10902 bytes, 1642 bytes free below CAL_ADDR 0x4EC00.

## D2. A corrupted ref_m16 on a call the state check does not cover (fixed in 2.5.1)

The property run found it: ref_m16 with a high bit flipped while the cave is not live (stock mode, or a live call with
cal_state not 1) entered stage_feedback's theta = m_rel - ref_m16 unbounded, and reset_loop's theta_a x Q8 overflowed
s32 (spec WidthError; golden `gaps`, poke at t 143, raise at t 160). The 2.5 firmware wrapped and stored a garbage r_q8.
- **Fix (spec and cave.c)**: in stage_feedback, after the latch block and before any arithmetic, a latched reference
  outside |ref_m16| <= REF_M16_BOUND (2^16, the most a latch can store: m_rel - m_abs of two s16 words, and the bound
  state_ok already uses) is dropped: ref_latched 0, latch_ctr 0, theta16 0, no angle on that call. As the mismatch
  monitor's unlatch, without a fault; it re-latches from the absolute angle.
- **Why this and not the state check on every call**: one compare and branch on calls with a latched reference,
  stock mode included (measured +84 bytes for D2 and D3 together; cycles below); state_ok on every stock call would
  cost about 180 cycles each [emulated: state_ok inclusive 179 cycles on an angle-mode call, tools/cyc_profile.py] and
  shift stock timing. A reachable state never trips it (|m_rel - m_abs| <= 65535), so every existing golden is
  byte-identical.

## D3. A corrupted fault word sent as a reason (fixed in 2.5.1)

Same run: fault xor 32 on the call that enters angle mode from stock mode (not live, so no state check). stage_gate
returned the fault word as the reason; the spec's frame encoder refused (reason << 4) above a byte (ValueError), and the
2.5 firmware sent its low four bits: reason 0, which reads as STEERING on the wire.
- **Fix (spec and cave.c)**: stage_gate returns a non-zero fault word as the reason only if it is 3, 4, 5 or 9; any
  other value returns 13 STATE_FAULT, and _fw_tick handles it as the state check does (state_fault: slot 0, disarmed,
  magic cleared, both frames at once). A STANDBY clears the word before the gate (as for a latched fault), so a
  corrupted word on a STANDBY call has no effect. No cost while the word is 0.
- Golden `ticks_word_poke`: ref_m16 xor 2^20 (t 250) and xor 2^31 (t 300) in stock mode drop and re-latch the
  reference with stock's slot and reason; fault xor 32 on a STANDBY call (t 400) is cleared; fault xor 0x81 on the
  DRIVE call entering angle mode (t 700) is reason 13, slot 0, FAULT 1. Negative controls `NoRefBoundAtUse`
  (WidthError on it) and `RawFaultReason` (ValueError on it). Every other golden is byte-identical.
- Property, same size and seed as before (12 runs per scenario, seed 0x2511): 0 SpecError, 0 WidthError, 0 ValueError
  for AngleRef; the strict assertion (all three 0) is restored in tests/test_rev251.py test_poke_property.

## F4. Cycle cost of 2.5 against the 2.4 figure

Question from the lead: steering calls measure about 10500-11200 cycles on the emulator, against 7269 (2.4 cost.py
worst) and the ~6000 target. Answer: nothing extra is counted; 2.5 really costs that much on this cycle model, and the
cost is the calibration scrub on every angle-mode call [emulated].
- Same method as cost.py: cost.py and ticks.Pair use the same Pair, the same can_transmit stub (served at 0 cycles by
  the harness) and the same entry-to-tail-jump count; init calls are their own class in cost.py. firmware
  results25/cost25.log (cost.py on the 2.5 build) already shows steering/no tx median 10420, steering/tx median 11061,
  max 11885, and gated/no tx median 8216, against 5985 / 6633 / 7269 / 3794 in results24/cost24.log. The rise is the
  same on every angle-mode class (+4400), while steering minus gated is unchanged (2190 vs 2204): it is not the
  steering path.
- Per function, one typical steering call without frames (tools/cyc_profile.py on golden first_drive, mean of 621
  calls, exclusive cycles from the emulator's per-instruction trace; trace total = emulator total on every call):
  stage_scrub with its callees 6930 of 10506 (66%): word_ok 3609 (87 calls, 41.5 each), row_ok 1944 (48 calls, 40.5
  each), stage_scrub itself 1033, halfword_sum 250, segment 39, scrub_sum 47. steer 2196 (interp 464, mul_shr16 448,
  sat 219, stage_loop 170, stage_shaper 125, ...). The rest about 1380: stage_feedback 220, fw_tick_body 198,
  stage_intake 196, stage_gate 183, state_ok 179, snapshot 114, stage_ticks 73, armed_bit 42, write_permit 37,
  telemetry 24. A frame-building call adds about 640 (stage_telemetry 492, tx_send 182).
- The 87 word checks are IO_WORDS 14 + STEER_WORDS 44 + the speed segment's spd_recip and 10 knot tables x 2 (21) +
  RANGE_WORDS_PER_CALL 8. Each costs about 76 cycles with its share of row_ok and the loop in stage_scrub (6586 / 87):
  a call per word, the row descriptor loaded and decoded every time, and d_max re-read and re-checked for every
  d_max-relative word. Protocol 2.6 priced a word at c_w = 12.5-16.5 cycles (load, compare), so its "about 5860-6020"
  estimate is low by about 64 x 60 = 3800 cycles; that, not a counting difference, is the gap to 7269 and ~6000.
- A stock-mode call checks only IO_WORDS and the rotation (26.5 word_ok per call on golden flag_flip): about 2120 of
  scrub in a ~3000-3500 cycle call.
- Not optimised here (as asked). Cheap levers, for a later revision: inline the compare per row (one descriptor
  decode per row, not per word), check d_max once per call, or check STEER_WORDS by a rolling sum instead of ranges.
- Revision 2.5.2 (G2) took the first two levers: steering call 10451 -> 6511 cycles median (scrub about 6930 -> about
  2990), stock call 2940 -> 1903 (scrub about 2120 -> about 1080) [emulated, cost.py medians; the scrub figures are
  the class differences, consistent with the reviewer's 6904 -> 2905 and 2101 -> 1052].

## F2. STEER_WORDS is 44 words, not 41

consts.STEER_WORDS has 34 names: 32 scalars plus spd_axis and i_max_q16 (6 words each), 44 words. protocol 2.6 and
REPORT.md said 41. Fixed in both. The cycle estimate in protocol 2.6 follows: a call that may steer adds 64 words
(44 + 20), the worst steering tick is 6521 - 40 c_w = about 5860-6020 cycles (was 5810-5980) [inferred, not measured].

## F3. Receiver rules R1-R3 (protocol section 3)

- **R1** (reason-12 0x6B2 with counter != 0 or ARMED 1: sticky PROTOCOL refusal): the EPS never sends one [tested:
  121 reason-12 frames in the goldens, all counter 0, ARMED 0]. FAULT 1 on a reason-12 frame is legal (protocol-error
  0x243 on the gap call) [tested]. No conflict.
- **R2** (self-clearing for at most 5 s of not-ready): the EPS sets no bound of its own. No conflict.
- **R3** (changed by the lead after the first draft): the receiver latches CAL_INVALID on **any** frame with reason 10,
  whatever FAULT says: sticky for the ignition, refused, reported as a fault, never self-clearing. The first draft
  (latch only with FAULT 1) missed the ordinary case: the EPS sends reason 10 with FAULT 0 (all 41 reason-10 frames in
  the goldens), FAULT 1 only alongside another latched fault [tested, test_rev251 test_cal_invalid_facts]. Latching is
  consistent with the EPS: reason 10 lasts until power-off, and no other reason follows the first reason-10 frame in
  any golden [tested].
- **What the opendbc port must change for R3** [read opendbc-eps-angle at f8057a0ce5, not edited]:
  `opendbc/car/mazda/angle.py` around line 567: `if fast["fault"] and fast["reason"] == Reason.CAL_INVALID:` becomes
  `if fast["reason"] == Reason.CAL_INVALID:` (checksum-good frame, fresh or not, as for protocol_bad); the comments at
  lines 140 and 509 ("reason 10 with FAULT", "a 0x6B2 with FAULT and reason CAL_INVALID"); any test that feeds reason
  10 with FAULT 0 and expects no CAL_INVALID (and the car mutant that drops the FAULT term); panda `mazda.h` if it has
  its own CAL_INVALID rule (none found at f8057a0ce5: panda refuses DRIVE through ARMED 0).

# Revision 2.5.2 (2026-12-07)

Source: the lead's round 2.5.2 (red-team findings N1 and N2, a reviewer's cost prototype J_disasm2/build/proto2). Cave
code changes, so **BUILD_ID 0x09**; no layout, calibration format or wire change. consts.py changes: BUILD_ID, the
cross-field rules (CROSS_RULES, cross_field_fail, release_ticks_cave, cal_getter, UDIV24_MAX) and validate_cal calling
them. The 2.5.1 goldens are kept, frozen, in tests/golden/rev251/ and reproduce byte for byte with BUILD held at 0x08
(tests/test_rev252.py).

## G1. Cross-field calibration rules in cal_ok (N1)

- **Finding** [tested by the red team, I_redteam rt_exp.crossfield]: a correctly sealed block whose every word is
  inside its single-word range but which breaks a rule validate_cal enforces between fields (rl_release_d 1 or 2:
  about 5.5 s release; taper_zero_a above cap_a; inverted law breakpoints) passed the cave's checks and steered.
- **Change**: protocol 2.6 "Cross-field rules in the cave": 13 rules, once per magic init, after the sum and the
  ranges, CAL_INVALID on any failure. validate_cal runs the same function, so a block the builder makes always
  passes the cave's. Two red-team cases are not violations: cap = lock = taper_zero = 640 deg and law_hi = law_t3 =
  768 are inside validate_cal's own single-field bounds and break no rule; validate_cal accepts them too
  (test_rev252.test_640_is_in_bounds). Narrowing those bounds is a calibration-bounds decision, not N1.
- **release_bound in the cave** is one ramp term, ceil(x / rl_release_d) with x the largest reachable output in output
  units, instead of validate_cal's worst over every G (a division per G). It is never below validate_cal's
  release_bound_ticks and equals it on every calibration source (232 ticks; 154 on cal_low_authority) [tested].
- **Tests**: 13 goldens ticks_cross_<rule> (cal_target_r5 sealed with one rule broken, reason 10, slot 0 on all 150
  calls); 14 negative controls (NoCrossCheck, NoCross_<rule> for each rule, each caught by its own golden; each
  patch breaks only its own rule); test_rev252 checks every calibration source and both confirmed calibrations
  (cal_fd_r5, cal_target_r5) pass. The firmware's cal_ok / cross_ok equals the spec's on the goldens and on the
  differential in G2.
- **Compat layers**: consts.CROSS_ON switches the rules off inside tests/rev24compat (and so every older compat
  layer, which all enter it): 2.4 and 2.5 had none, and some of their vectors and tests build calibrations the rules
  refuse (rev23 goldens auth_knot_transit, auth_wrong_target, release_from_cap) or lack fields the rules read.

## G2. Cost: the scrub decoded once per row, and the init cost of the cross rules

- **Scrub** (adopted from the reviewer's prototype, reviewed line by line): row_words_ok checks a run of words of one
  row with the row decoded once and d_max checked once; the per-call lists, the knots (`seg, last ? 1 : 2` words) and
  the 8-word rotation (walked row by row) use it. Same result as word_ok on each word: the compare is the same
  unsigned (v - lo) <= span, flash is constant within a call, a bad d_max fails every d_max-relative word of the row
  as it failed each one before, and the result is all-or-nothing. Needs every row n >= 1 and rows tiling the index
  space in order; gen_consts.py asserts both. word_ok stays (emu/unit.py tests it word by word).
- **Measured** [emulated, firmware emu/cost.py at research HEAD fe521db, same golden and random call sets; cycles
  median / max]. 2.5.1 = committed cave 85303428; proto = 2.5.1 with the prototype's cave.c (23395b09); 2.5.2 = this
  revision (f64b70ac):

  | class | 2.5.1 | proto | 2.5.2 |
  |---|---|---|---|
  | steering, no tx | 10451 / 11260 | 6511 / 7514 | 6511 / 7514 |
  | steering, tx | 11088 / 11907 | 7141 / 8080 | 7141 / 8080 |
  | gated, no tx | 8239 / 8726 | 4251 / 4965 | 4248 / 4965 |
  | stock, no tx | 2940 / 7979 | 1903 / 4233 | 1903 / 4233 |
  | init, no tx | 19507 / 19684 | 13839 / 14016 | 20744 / 20783 |
  | init, tx | 20789 / 20944 | 15276 / 15276 | 22026 / 22032 |

  Steering and stock calls are identical between proto and 2.5.2 (the cross rules run at init only): steering -3940
  (median), stock -1037, gated -3991. The steering median 6511 is above the ~6000 target by about 500 and the worst
  steering call with frames is 8080. Init calls (once per magic init) rise by about 6900 over the prototype for the
  cross rules, ending about 1090 above 2.5.1's worst init call. cross_ok alone is 6569-6905 cycles on an accepted
  block, 60-6661 on a refused one; cal_ok 17599-17935 on an accepted block [emulated, A_spec252/tools/cross_diff.py,
  3017 blocks]. The 601-word clamp_row loop is most of cross_ok [inferred: 601 iterations at about 10 cycles].
- **Differential** [emulated, cross_diff.py, seed 0x2520]: 3017 sealed blocks (the four bases, the 13 rule patches,
  3000 random edits of 1-3 cross-field words at range edges, near the current value and at the lock/cap/taper
  values): firmware cal_ok and cross_ok equal the spec's Cal.ok and cross_ok on every block, 0 mismatches; 563
  accepted, 870 refused by a range, 1584 by a cross rule (every rule hit, cap_slope once).

## G3. Outward lock taper before the rate limiter (N2): analysis only, no change

- **Mechanism** [read stage_output]: the taper scales the outward request to 0 at taper_zero_a (470 deg), but the rate
  limiter then lets the slot fall by only rl_slot per tick, so an outward slot of up to ~5130 decays for up to ~1.8 s
  past 470 deg.
- **family_v3, cal_target_r5** [simulated; rev4 Loop2 driving this spec's AngleRef, A_spec252/tools/n2_lock.py]: 25
  members (18 supported, 7 stress) x 0.3 / 0.7 / 1.5 / 3.0 m/s x targets 800 deg at 500 and 150 deg/s and 470 deg at
  500 deg/s (the clamp row caps every target at 470 deg at these speeds): the wheel never passes 470 deg. Peak 52.6 deg
  on supported members (v2_k_lo), 105.2 on stress (s_k_half). The members' column stiffness (k 11-37 counts/deg at the
  1.5 m/s node, held below it) balances the full stock output (~1244 counts) far inside the lock. This is outside the
  family's fitted range (driving speeds, small angles): parking-speed stiffness near lock is [open], as in protocol 2.6.
- **Low-stiffness constructions** (not members: k and ka scaled by 0.1 / 0.05 / 0.02 on 9 members, 1.5 and 0.3 m/s,
  identical results at both): at 0.1 nothing passes 470. At 0.05 every member passes: up to 36 deg past (v2_damp_lo,
  1.0 s past 470) on supported-based members, 110 deg (s_corner) on stress-based. At 0.02: 175 deg (v2_damp_lo,
  3.2 s) and 262 deg (s_corner, 4.5 s). At the peak the slot still points outward (-1757, -1127): the rate limiter's
  decay, not plant momentum alone.
- **Candidate fix F1** [simulated, not adopted]: inside the taper zone only (taper_k < Q16), after the rate limiter, an
  outward slot may not exceed the outward part of the request (it may fall to it, or to 0, at once; it never rises
  faster, and inward output is untouched). Same constructions: 0.05 -> 0 deg past on supported-based members, 11 deg
  on s_corner; 0.02 -> 0 and 38 deg (0.9 s). Settled angles on supported-based members within 3 deg of before. It loosens the rate limit only
  toward 0, only for outward torque, only in the last 40 deg before taper zero. Decision for the lead.

# Revision 2.5.3 (2026-12-07)

Source: the owner's decision of 2026-12-06 (narrow the calibration bounds now) via the lead's round 2.5.3. The cave's
range table changes (gen_consts.h rows lock_a, cap_a, taper_zero_a; cave.c unchanged), so **BUILD_ID 0x0A**. The
2.5.2 goldens are frozen in tests/golden/rev252/ and reproduce byte for byte with BUILD held at 0x09
(tests/test_rev253.py).

## H1. Lock-zone bounds near the measured stop

- **Change**: CAL_BOUNDS lock_a 1..490 deg, cap_a 1..480 deg, taper_zero_a 0..480 deg (2.5.2: 640 deg each, kept as
  consts.LOCK_BOUNDS_25). Evidence: control/rev4/REPORT.md section 1, the rack stop at about 486 deg (0x086) and
  489 deg (SAS), 64 events, both sides [read]. law_hi / law_t3 unchanged.
- **Effect**: the red-team block cap = lock = taper_zero = 640 deg (G1: "accepted by both") is now refused by
  validate_cal and by the cave's range check. Every calibration source and both confirmed calibrations (484 / 470 /
  470) pass.
- **Tests**: goldens ticks_bounds_lock_491 (lock 491), ticks_bounds_cap_481 (lock 490, cap 481),
  ticks_bounds_491_481_481 and ticks_bounds_640: cal_target_r5 sealed, reason 10 and slot 0 on all 150 calls, refused
  by the range table alone (every cross rule holds). taper_zero_a past 480 cannot be isolated: it needs cap_a past 480
  or breaks taper_le_cap, so it has no golden of its own. Negative controls OldLockBounds (all three at 640),
  OldLockBound_lock_a, OldLockBound_cap_a are each caught. lock 490 / cap 480 / taper 480 is accepted
  (test_edges_accepted).
- **Compat**: tests/rev24compat restores the 640 deg bounds inside compat (2.4's lock is 520 deg).
- **Test vectors moved**: the cross_cap_le_lock patch was cap = lock + 1 (485 deg), now past cap_a's range, so the
  range check refused it before the cross rule and NoCross_cap_le_lock went uncaught. It is now lock = cap - 1
  (469 deg), inside every range; ticks_cross_cap_le_lock regenerated (the only golden that changed besides IDENT). The
  red-team taper case in test_rev252 moved from 640 to 475 deg for the same reason.

# Revision 2.5.4 (2026-12-07)

Source: the first drive of BUILD 0x0A (cal_target_r5, CAL_ID 0xF272), route 00000156, and the analysis and trial
build in drive1_2026-12-07/tx_skip/ (owner approved adopting it). Cave code change, so **BUILD_ID 0x0B**; no wire
layout, calibration format or calibration value change (cal_target_r5 and cal_fd_r5 are byte-identical blocks; their
CAL_IDs do not change). The 2.5.3 goldens are frozen in tests/golden/rev253/ and reproduce byte for byte with BUILD
held at 0x0A, ticks_tx_refused under the 2.5.3 transmit rule (tests/test_rev254.py).

## J1. A busy 0x6B2 hands its counter and page back

- **Finding** [fitted, drive1_2026-12-07/tx_skip a1-a13]: 0x6B2/0x6B3 skipped a counter about every 3.5 s on the
  drive, phase-locked to the other ECUs' 100 ms traffic pattern. They are the lowest-priority ids on bus 0: in a burst
  the previous 0x6B2 is still in mailbox 0x35 at the next send, can_transmit refuses (returns 0, pending halfword
  0xFFF8A966 still 2), and the cave had already consumed the counter and the page. Each skip ended DRIVE on the
  receiver for 80 ms and reset the EPS loop.
- **Old rule** (revision 2.1, protocol 3.0, consts comment): "The cave ignores the return value: a refused frame
  changes no cave state (counter, page and divider advance as if it went out). The receiver sees a counter jump."
- **New rule** (protocol 3.0, AngleRef.tx_send / tx_hand_back, cave.c tx_send): when can_transmit(2) returns 0, the
  pending halfword 0xFFF8A966 still reads 2 and the refused frame's counter c is not 0, the cave sets ctr_fast =
  ctr_slow = c's predecessor (c - 1, 15 for c = 1), steps page_ix back by one and does not hand this tick's 0x6B3 to
  can_transmit. The divider is untouched, so the next pair carries counter c and the same page. Every other refusal
  (pending halfword not 2: offline, group disabled, mailbox already freed; a counter-0 frame; a 0x6B3 alone) changes
  no cave state, as before.
- **Why these limits**: the pending halfword reading 2 is the only refusal the cave can tell is "our previous frame is
  still on its way", where reusing the counter keeps the wire sequence continuous. A counter-0 frame is a run's
  restart and is never taken back (a later frame must not look like the continuation of an older run). The 0x6B3 of
  the refused pair is dropped because it would carry the counter the next pair reuses.
- **What it writes**: ctr_fast, ctr_slow and page_ix only (state block); no stock RAM beyond what the 2.5.3 step
  writes (the 0x6B3 buffer copy and can_transmit(1) are skipped). It reads one more stock word, 0xFFF8A966 (main
  entry, read only; firmware review/addresses.py lists it).
- **Model**: can_transmit's pending halfwords are Mem words; a harness gives them with the new inputs tx_pend_fast /
  tx_pend_slow (0xFFFF = the confirm path freed the mailbox). Without them Mem keeps the last accept's handle.
  tx_send's returned write list excludes the hand-back's state-block writes. scenarios.replay records a 0x6B3 only if
  it was handed over.
- **Tests**: golden ticks_tx_refused rewritten (scenarios.TX_REFUSED_EVENTS): both counter-0 frames refused busy
  (no hand-back), one busy 0x6B2 (handed back), one 0x6B2 refused with the mailbox free (consumed, a jump), one 0x6B3
  alone, two busy refusals in a row, a busy refusal of a counter-1 frame (handed back to 15), and the bus jammed to
  the end. tests/test_rev254.py checks each, the wire continuity, a strict 2.1 receiver, the write set, and random
  refusals with random pending values. tests/test_rev21.py's two refusal tests are restated for the new golden.
  Every other golden changed only in the BUILD byte of page IDENT (test_only_build_byte_and_tx_refused_changed).
- **Negative controls** (negative_controls.TX_HAND_BACK, each caught by golden:tx_refused): TxNoHandBack (the 2.5.3
  rule), TxHandBackNotOurs (any pending value), TxHandBackOnRestart (counter 0 too), TxHandBackTwice (two steps),
  TxHandBackCounterOnly (page kept), TxHandBackPageOnly (counters kept), TxHandBackFastOnly (ctr_slow kept),
  TxHandBackOnSent (also on an accepted 0x6B2), TxHandBackSends6B3 (0x6B3 still handed over), TxHandBackOnSlow (also
  on a refused 0x6B3), TxHandBackStepsDivider (divider restarted). TxRefusalChangesState (any refusal, mod 16) stays.
- **Compat**: inside rev24compat.compat the hand-back is off (2.4 to 2.5.3 had none); test_rev251-253 replay their
  frozen goldens with it off.
- **Receivers**: a continuous counter can now arrive late, and while the mailbox stays busy the counter does not
  advance. Freshness stays judged by arrival age (36 ms). The opendbc / panda branch eps-angle-m1 pins BUILD 0x0A
  (angle.py BUILD_ID, mazda.h MAZDA_ANGLE_BUILD): it refuses a 0x0B image on its first IDENT page until it is bumped.

# Revision 2.6.0 (2026-12-08)

Source: control/rev7_verify/final/REPORT.md section 4 (R8), REPORT_R8Y/R8Z/R8V (R8f and why), and the trial build
control/r8_trial/REPORT.md (spec 2.6 TRIAL, 0 cave/spec mismatches), merged onto 2.5.4 as the canonical spec. This
folder (spec26/) is new; spec25/ stays 2.5.4 and is not edited. Loop law change, so **BUILD_ID 0x0C** and
**CAL_VERSION 7** (flags bit 0 changes meaning: a version 6 block is refused by 2.6.0, and a version 7 block by every
2.5.x cave). BUILD_ID 12 belongs to 2.6.0; the drive2 tx_silence heartbeat trial used 12 in its own copy and must take
another number. The heartbeat is not part of 2.6.0 (owner, 2026-12-08). The law and the code are the trial's, unchanged
(cave.bin identical to the trial's); only labels changed. Every calibration value is a proposal for the owner;
nothing here is for a car.

## K1. R8 loop law

- **w_op filter**: FLAG_WOP_LPF (flags bit 0, was FLAG_LOOP_PD): wop_f += rtz(w_op - wop_f, 2); flag clear: wop_f =
  w_op. New state word wop_f (s32, 0x08C, STATE_USED 0x090; 0x086/0x088 stay free for the heartbeat pair). Zeroed by
  reset_loop; state_ok refuses |wop_f| > WOP_F_BOUND (32768, above the s16 motor word).
- **rtz, not floor (fix against R8 as written)**: R8's `>> 2` is an arithmetic (floor) shift; it leaves a steady
  w_op of +5 at 2 and -5 at -5 (bias 0..3 LSB low on both signs, about 0.19 deg/s mean) and breaks the declared odd
  symmetry. The spec uses rtz like every other signed shift (test_rev26 test_floor_filter_breaks_odd_symmetry,
  negative control WopFloor). The simulation (fl2.py wf = 2) uses the floor form.
- **PD branch removed**: kp_pd_q16 / kd_pd_q16 stay in the layout (unused), FLAG_LOOP_PD kept as a name for compat.
- **Directional saturation freeze**: sat_out = (d > dlim and e > 0) or (d < -dlim and e < 0) replaces
  `d_sat != d or sat_last`. sat_last is still written (stage_output, steer) and read by nothing (dead state).
- **E_INT_SAT 160**: the integrator input is ssat(e, 160) (1 deg).
- **I bound**: |I| <= min(i_max(v), dlim << 16) on every steering tick, frozen or not. dlim is min(d_max, the stock
  limit word of the previous tick, A(v)); it holds no g_auth, law gain or taper term, so a law dip or a resting hand
  does not wipe I.
- **Calibration**: validate_cal / CAL_BOUNDS flags mask FLAG_WOP_LPF | FLAG_FF_CAP. cal_sources: cal_target_fb0 (r5 +
  law_t0 435, law_t1 = law_t2 512, shelf 16384, law_t3 640, floor 0, w_ref_max 2410), cal_target_r8 (FB0 + the R8
  table), cal_target_r8f (R8 with REPORT_R8Y section 3's knots, w_ref_max 1205; CAL_ID 0xF697; the 2.6.0 target
  calibration) and cal_target_fb0_1205, all owner-pending. R8f's i_max at each knot equals the stock torque ceiling
  there (owner, 2026-12-08), its 120 km/h knot is ks 66 / kf 95 (owner) and w_ref_max stays 1205 (REPORT_R8V). No fd
  (first-drive family) calibration exists for 2.6.0. cal_target_r5 / cal_fd_r5 still serialise (as version 7 blocks,
  for the 2.5.x goldens and tests), but r5 on the 2.6.0 law is not r5 on 2.5.4 and is not proven (open).
- **Tests**: tests/test_rev26.py (rev254 goldens reproduced under rev254compat.law254, attribution, R1-R7 properties
  r8_props.py, odd symmetry with the filter, flag rules, cross-version refusal, engage transient bound). New goldens
  r8_steps, r8_sat_reverse(_clear), r8_auth_cap, r8_reset_motion. 2.5.4 goldens frozen in tests/golden/rev254/.
  width_proof rows "w_op filter" and "dlim << 16". Negative controls R8_VARIANTS, NoWopReset, NoWopStateCheck,
  PdBranchKept, validate_flags_any.
- **Compat**: rev254compat.law254 restores the 2.5.4 law, CAL_VERSION 6 and BUILD 0x0B; rev24compat.compat runs inside
  it, so every older golden chain is unchanged.

# Revision 2.6.1 (2026-12-08)

Source: control/turnff_2026-12-08/REPORT.md (the gap to torque mode in town turns is target-rate feed-forward missing
at the low crawl kpi) and its simulator option kvm 1 / kvs 0 (tff_lib.py). Merge record: control/kv_merge/. One
term added to the 2.6.0 law; calibration v8; **BUILD_ID stays 0x0C** (lead's instruction; protocol_m1.md 2.6.1 says
why the identification still holds); **CAL_VERSION 8**. Every calibration value is a proposal for the owner; nothing
here is for a car.

## L1. kv target-rate feed-forward

- **Law**: stage_ff returns ff + ssat(mul_shr(interp(kv_q16, v), v_q8, 16), kv_sat), where ff is the 2.6.0
  feed-forward after its FLAG_FF_CAP clamp and v_q8 is this tick's shaped rate (stage_shaper runs before stage_loop).
  The sum joins D before d_sat, so the saturation to dlim, the directional integrator freeze, the law gain, the
  latch, the authority, the taper, the 5 units/tick rate limit and every stock clamp apply to it unchanged. Units:
  v_q8 is 1/40960 deg per tick (163.84 = 1 deg/s), so kv_q16 = 400 x output units per deg/s (kv 12 = 4800).
- **Calibration v8**: kv_q16 s32[6] (a gain table on the speed axis, interpolated like ks / kf) and kv_sat s32, after
  ffcap_d; everything after them moves 28 bytes (4156 bytes, 964 free above the block). Defaults 0 / 0: the term is 0
  and the law is 2.6.0's tick for tick (tests/test_rev261.py on every 2.6.0 golden; control/kv_merge/kv0_equiv.py on
  the full random26 volume, 84000 ticks, 0 differ). kv_sat 0 is a term of 0 whatever kv is (the study's kvsat 0 meant
  unsaturated; no calibration uses that). kv_q16 is a KNOT_TABLES table and kv_sat a STEER_WORDS word: both are
  range-checked before use on every steering call, in the rotating range table (133 words, all within 17 calls) and
  in the rolling sum (2078 halfwords).
- **Bounds** (CAL_BOUNDS): kv_q16 0..8000 (20 units per deg/s, 1.67 x the proposal's 12), kv_sat 0..600 (2 x the
  proposal's 300; 0.35 of the stock ceiling 1724). No negative values: a negative kv would subtract a rate term, which
  no study asked for. No cross-field rule: the term is bounded by kv_sat on its own, D is saturated to dlim <= A(v)
  after it, kv_sat does not depend on speed so the cap-slope rule has nothing to check, and the width proof needs only
  the single-word ranges (|interp(kv)| <= 24000, |v_q8| <= 40960: |product >> 16| <= 15000 before ssat).
- **Zero when it must be**: reset_loop and every latched tick set v_q8 to 0, so no rate survives an engage or a latch
  (kv_props.py V3). Within a tick the shaper runs first, so on the first steering tick after a reset, on latched ticks
  and on law-zero ticks the term is computed from one shaper step, |t| <= kv(v) x shaper_acc_max >> 16 (at most 99 at
  the bounds, 59 at kv 4800). On those ticks the output gain is 0 or (first tick) 772/65536: the slot is release() or
  at most 1 unit off, and a twin with the term forced to 0 writes the same slot, r and v on every gain-0 tick (V4). It
  shows in D_PRE and, through the directional freeze, can hold I on such ticks; I is 0 on a latched tick anyway.
  ks and kf in 2.6.0 behave the same way.
- **Odd symmetry**: interp of a non-negative table, mul_shr rounding toward zero and a symmetric ssat: the mirrored
  input gives the mirrored term and slot (V5; KvFloor is the control that breaks it).
- **Calibrations** (cal_sources, all owner-pending, 2.6.1 TEST ONLY): cal_target_r8g = R8f + FLAG_FF_CAP, ffcap_d
  650 / 900 / 1400 at 0 / 20 / 40 km/h, i_max 200 units at 0 and 20 km/h, kv 0 (the town study's G20); cal_target_r8k
  = r8g + kv 4800 at 0 / 20 / 40 and 0 above, kv_sat 300, w_ref_max 2410 (the turnff study's F0w3); cal_target_r8kx =
  r8k with w_ref_max 4000 (F0wx). v8 CAL_IDs: r8f 0xCCB1, r8g 0xFC18, r8k 0xA07B, r8kx 0x5DEF, r5 0x862B, fd_r5 0x2A2D.
  cal_target_r5 / cal_fd_r5 are refused for a car: the owner's confirmation pins the v7 fields, and kv_q16 / kv_sat
  are not in it (DECISIONS, lead 2026-12-08: refuse the r5 blocks for the car under the R8 law).
- **Study cross-check** (control/kv_merge/xcheck_tff.py): the study's fl2 + kv patch running F0w3 / F0wx / G20 on 9
  town events x 2 plants (49344 ticks each), replayed open loop through the spec with r8k / r8kx / r8g: slot, v_q8 and
  the kv term identical on every tick once fl2 reads the previous tick's stock limit word as the spec does (fl2 option
  dlprev 1). As the study ran it (dlprev 0), 8 (F0w3) and 20 (F0wx) of 49344 ticks differ by one rate-limit step at
  23-25 km/h, where the stock limit slopes; G20 0. Re-scoring the turn and roundabout rows with dlprev 1 moves the
  medians by at most a few tenths of a degree.
- **Tests**: tests/test_rev261.py (identity and layout, 2.6.0 goldens under rev260compat.law260, kv 0 = 2.6.0 on every
  2.6.0 golden and on random26, V1-V5 on seven kv calibrations, bounds and refusals, cross-version refusal, the
  proposals' fields), tests/kv_props.py. New goldens kv_turns, kv_knots, kv_max, kv_sat0, kv_reset_latch, kv_round;
  2.6.0 goldens frozen in tests/golden/rev260/. width_proof rows "D + FF" (bound + kv_sat) and "FF + kv term".
  Negative controls KV_VARIANTS (KvDropped, KvNoSat, KvWrongSign, KvWrongRow, KvKnotOffByOne, KvFloor, KvInsideCap,
  NoVReset, NoVZeroOnLatch; detector detect_kv) and validate_kv_unbounded; each has a firmware mutant
  (firmware/neg/apply.py --rev261) equal to it tick for tick on the goldens.
- **Compat**: rev260compat.law260 restores the 2.6.0 feed-forward, the v7 layout and CAL_VERSION 7; rev254compat.law254
  enters it first, so every older golden chain is unchanged.

# Revision 2.6.2 (2026-12-08)

Source: control/wopf_2026-12-08/REPORT.md (texp12p: the w_op filter's infinite memory is why 8.6 part (d) failed on
build 11, and the 2.6.1 IIR's rounding held small steady speeds at a wrong value) and control/spec_review_261 findings
1 and 4. Merge record: control/rev262_2026-12-08/. **BUILD_ID stays 0x0C, CAL_VERSION stays 8, LAYOUT 4, every
calibration block byte-identical** (r8k: CAL_ID 0xA07B, sha256 073e5e61...). Nothing here is for a car.

Identity caveat: 2.6.1 and 2.6.2 accept the same blocks, so (BUILD, CAL_ID) does not tell the two caves apart; only
the cave sha256 does. 2.6.1 never left the bench, so no device can carry it; the build-12 proof profile now means
2.6.2 and refuses the 2.6.1 cave 07c4b2d4 and the 2.6.0 cave 41f4db1a.

## M1. w_op FIR on the raw MOTOR_W history

- **Law** (stage_wop): S = sum over k = 0..11 of W[k] x MOTOR_W[i - k], W = 17, 12, 9, 7, 5, 4, 3, 2, 2, 1, 1, 1
  (sum 64: 64 x 0.25 x 0.75^k cut at 12 taps, first tap taking the remainder); w_op = -round_half_away(S / 64), so
  w_op is odd in the input sequence. With FLAG_WOP_LPF clear w_op = -MOTOR_W as before. |S| <= 64 x 32768 = 2^21:
  no s32 term can overflow (width_proof rows "w_op FIR first tap", "partial sums", "rounding").
- **State**: wop_f (s32 at 0x08C) is replaced by wop_h0..wop_h10 (s16 at 0x08C + 2k, newest first); STATE_USED
  0x090 -> 0x0A2. The history shifts on every steering tick, flag set or clear. Every s16 is a valid history word,
  so state_ok has no term for it (WOP_F_BOUND and its range term are removed: a stored read cannot be out of range).
- **Prime**: reset_loop sets every history word to the call's MOTOR_W read (wop_reset). reset_loop runs on every path
  that leaves steering (stock mode, gate_to_zero for every non-steering reason, state_fault) and on steer's first
  tick, so the first steering tick after any reset filters a flat window and gives w_op = -MOTOR_W exactly (R5).
  2.6.1 started wop_f at 0, which undercounted motion for a few ticks after an engage while the wheel turned.
- **Finite memory**: a read leaves the window after 11 more steering ticks. Two runs whose reads differ at one tick
  have equal history from 12 ticks later (tests/test_rev262.py test_finite_memory_one_differing_read). The 2.6.1 IIR
  kept 12.6 % of a difference for ever through its rounding.
- **Steady small speeds**: -3 / -5 held give w_op 3 / 5 from the first tick; the IIR's rtz dead band gave 0 / 2.
- **Tests**: tests/test_rev262.py (layout and weights; 2.6.1 goldens under rev261compat.law261; attribution of every
  changed golden; flag clear = 2.6.1 on random26; section 3.9 corners: 0x8000 held, +32767 held, extremes alternating
  and in blocks, running-sum range, -3 / -5 / +-1 / +-32 / +-33, odd symmetry on 608 sequences, round half away at
  every half; prime on nine reset paths). r8_props.py R3-R7 restated on the history with an exact-rational model.
  Goldens changed: the flag-set steering ones (kv_knots, kv_max, kv_reset_latch, kv_round, kv_sat0, kv_turns, pd_loop,
  r8_auth_cap, r8_reset_motion, r8_sat_reverse, r8_steps); every other golden is byte-identical. 2.6.1 goldens frozen
  in tests/golden/rev261/.
- **Negative controls**: WopHistStale, WopZeroPrime, WopWrongWeight, WopRoundFloor, WopRoundTrunc, Wop13Tap,
  WopFlagIgnoredOn, WopFlagIgnoredOff, each with a firmware mutant (firmware/neg/apply.py --rev262). The IIR controls
  WopShift1, WopShift3, WopFloor, NoWopReset and NoWopStateCheck have nothing left to mutate and are retired.

## M2. ffcap_le_auth counts kv_sat

- **Rule**: for every knot i, ffcap_d[i] + (kv_q16[i] > 0 ? kv_sat : 0) <= auth_d[i]. It replaces the 2.6.1 form
  (ffcap_d[i] <= auth_d[i]) under the same rule name, which it implies; a separate rule would leave the old one as an
  equivalent mutant. Enforced in consts.validate_cal, in Cal.cross_ok / consts.cross_field_fail, and in the cave's
  cross_ok (cal_ok at magic init). consts.FFCAP_KV_RULE (True) gates the kv term; rev261compat.law261 clears it.
- **Blocks**: r5, fd_r5, r8, r8f, r8g, r8k, r8kx and fb0 all pass (tests/test_rev262.py). r8k: at 0 / 20 / 40 km/h
  ffcap 650 / 900 / 1400 + kv_sat 300 <= A. Refused: the spec_review_261 scenario (A = F = 300, kv 8000, kv_sat 600),
  the sealed r5 block cross_ffcap_kv (kv_q16[2] = 1, kv_sat 1, F = A at that knot; golden ticks_cross_ffcap_kv,
  CAL_INVALID), and the 2.6.1 kv corner calibrations of kv_props.py, whose ffcap is lowered for 2.6.2
  (KV_FFCAP_600 / KV_FFCAP_3; the 2.6.1 forms stay in the frozen goldens). Edge accepted: cross_ok_ffcap_kv_edge.
- **It is a knot rule** (stage_ff docstring): between a knot with kv > 0 and one with kv = 0, F(v) + min(kv_sat,
  kv(v) x v_max >> 16) is not bounded by A(v). On r8k (and r8kx) it exceeds A(v) by up to 219 units at v_raw 116,
  between the 80 and 120 knots, at the rate cap. d_sat (dlim <= A(v)) still bounds D, so no output exceeds A(v); the
  rule bounds the feed-forward's share, not the output. A segment-exact rule would need kv's interpolant against F's
  and A's and is left to the owner.
- **Negative controls**: NoCross_ffcap_le_auth (rule missing; re-anchored), CrossFfcapKvOffByOne, CrossFfcapIgnoresKv,
  CrossFfcapKvUngated, and validators validate_ffcap_ignores_kv, validate_ffcap_kv_off_by_one,
  validate_ffcap_kv_ungated; firmware mutants neg_no_cross_ffcap_le_auth, neg_cross_ffcap_kv_off_by_one,
  neg_cross_ffcap_ignores_kv, neg_cross_ffcap_kv_ungated.

# Revision 2.6.3 (2026-12-08)

Source: my 2.6.2 finding (ERRATA M2 above, stage_ff docstring) that ffcap_le_auth bounds F(v) + kv_sat by A(v) only at
the knots: on r8k the capped feed-forward plus the kv term exceeds A(v) by up to 219 units at v_raw 116, between the
80 and 120 knots. Merge record: control/rev263_2026-12-08/. **BUILD_ID stays 0x0C, CAL_VERSION stays 8, LAYOUT 4,
every calibration block byte-identical** (r8k: CAL_ID 0xA07B, sha256 073e5e61...). The speed-scheduled w_ref cap
table that was briefed with this revision was dropped before any commit (control/turn1020_2026-12-08/REPORT.md
addendum 3: from 40 km/h up the w_ref cap never binds for any law, and a scalar reproduces the table variants within
noise); there is no N1. Nothing here is for a car.

Identity caveat: 2.6.2 and 2.6.3 accept the same blocks, so (BUILD, CAL_ID) does not tell the two caves apart; only the
cave sha256 does. 2.6.2 never left the bench; the build-12 proof profile now means 2.6.3 and refuses the 2.6.2 cave
9ec01e5b with the 2.6.1 and 2.6.0 ones. consts.FF_CLAMP_AUTH is the spec-text marker suite.py, loopx.py, evaluate.py,
firmware/gen and verify/closedloop87_263 key on.

## N2. The whole feed-forward clamped to +-A(v)

- **Law** (stage_ff, then ff_clamp): FF = ssat(ff_c + kv_t, A(v)), where ff_c is the 2.6.2 feed-forward (KS(v) x r +
  KF(v) x sat(v_shaped / knee, +-1), saturated to +-F(v) = interp_floor(ffcap_d) when FLAG_FF_CAP is set),
  kv_t = ssat(rtz(kv(v) x v_q8, 16), kv_sat) as 2.6.1, and A(v) = auth_cap(v_raw) = interp_floor(auth_d, v_raw), the
  same A that steer() takes into dlim. ssat(x, a) = max(-a, min(a, x)) with a >= 1 (validate_cal and ranges_ok:
  1 <= auth_d <= d_max). The clamp is after the kv term, on the sum; nothing else in the loop changes. In C:
  `return ssat(ff, auth_cap(v_raw));` as stage_ff's last line.
- **Guarantee**: on every steering tick, at every speed, flag set or clear, |FF| <= A(v) <= d_max; with FLAG_FF_CAP
  set also |FF| <= F(v) + kv_sat, so |FF| <= min(F(v) + kv_sat, A(v)). FF is the clamped sum exactly when
  |ff_c + kv_t| <= A(v) (the clamp is then the identity). It says nothing about D: d_sat (dlim <= A(v)) bounds D as
  before. The knot rule ffcap_le_auth (M2) stays: it keeps the clamp idle at the knots; the clamp covers the segments
  between them (and, flag clear, the uncapped KS r + KF + kv).
- **Width**: the sum is the 2.6.1 "FF + kv term" row (width_proof.py, now on `self._ffk`); ssat cannot overflow.
- **Where it differs from 2.6.2** (tests/test_rev263.py): on the 2.6.2 tick goldens (67 files, 43780 calls) only
  ticks_ff_clip differs (FLAG_FF_CAP clear, KS r + KF above A = d_max): 298 calls from call 186; the clamp binds on
  360 calls from call 160 (FF 2221 against A 2208). Every other golden, and every seed golden, is byte-identical (the
  2.6.2 ticks_ff_clip is frozen in tests/golden/rev262/). On random26 sequences (3000 calls x 2 seeds per calibration)
  any difference starts at or after the first binding call: r8k, r8g and fb0 never bind; r5 seed 1 296 calls differ
  (296 binding), r8 408 / 805 (232 / 655 binding), r8f 554 / 27 (493 / 27), r8kx seed 1 5 (5), fd_r5 seed 0 109 (109).
  The binding cases are flag-clear or KS-heavy steering where KS r + KF already exceeded A.
- **New vectors**: ticks_ff_clamp_seg and ticks_ff_clamp_seg_neg (r8k with KS x 2, kv at its bounds on the 0-40 km/h
  knots, F 1608 / 2208 against A 2208: F + kv above A on the 40-60 km/h segment; the clamp binds 206 times on each,
  positive and negative) and ticks_ff_clamp_clear (r8k with FLAG_FF_CAP clear: binds 1385 times). Each differs from
  2.6.2. kv_props V6: FF = ssat(ff_c + kv_t, A) and |FF| <= A on every steering tick.
- **Calibrations** (calibration only; cal_sources.py): cal_target_r8n, OWNER-CONFIRMED 2026-12-08 (DECISIONS.md,
  "Let's do the 600"; confirmed_cals.DECISION_263, all 60 fields pinned): r8k with kv_q16 6400 / 6400 / 4800 / 0 / 0 /
  0, kv_sat 450, w_ref_max 4819 = 600 deg/s; CAL_ID 0x7D80, block sha256 30955de8.... cal_target_r8m (same kv,
  w_ref_max 3213 = 400 deg/s; CAL_ID 0xB2A5, sha256 bf2c1f23...) stays a TEST ONLY comparison, not pinned. Both pass
  validate_cal and every cross rule, ffcap_le_auth with the kv term included.
- **Negative controls** (negative_controls.py, each with a firmware mutant, firmware/neg/apply.py --rev263):
  FfClampMissing (the 2.6.2 return), FfClampBeforeKv (the clamp on the capped part, kv added after), FfClampUsesFfcap
  (clamped to F(v), not A(v)), FfClampOneSided (imin(ff, A): no lower bound). The mirrors of AuthAfterRateLimit,
  AuthOutsideAntiWindup and KvInsideCap keep the real A(v) in the clamp, as their firmware mutants do (those edit
  auth_limit / stage_ff's middle, not the new last line). neg_ff_sign_wrong is re-anchored on the new last line.
- **Resolved from the 2.6.2 report**: no new state word and no new calibration word, so gen_consts.py's layout
  assertions are unchanged (its guard only adds FF_CLAMP_AUTH) and the word at 0x0A2 that Wop13Tap / neg_wop_13tap use
  as the 13th tap is still the first byte past STATE_USED.

# Revision 2.6.4 phase 1 (safety hardening; control/expert_review_2026-12-09 sections 1.4, 2, 4; DECISIONS 2026-12-09)

BUILD 0x0C, CAL_VERSION 8 and the calibration layout kept. Every confirmed block is byte for byte the 2.6.3 one
(cal_target_r8n CAL_ID 0x7D80 sha256 30955de8..., r8k 0xA07B, r5, fd_r5), so the owner's pins hold. On those
calibrations 2.6.4 equals 2.6.3 call for call (tests/test_rev264.py: slot, frames, reason and every state byte but the
two new words). consts.SLEW_MON is the spec-text marker.

## P1. The output rate fixed at the stock slew

- Stock's slew is 5 output units per tick (3.6 counts, 902 counts/s). Stock's own soft release multiplies the gain by
  1 - 65/32768 per tick (at most about 4.4 units per tick from 2208); its hard-fault exit drops to 0 in one tick. The
  confirmed release rate is 8 (DECISIONS 2026-12-05/06), kept as the ceiling.
- **Bounds**: rl_d 1..5 (was 1..16), rl_release_d 0..8 (was 0..64). validate_cal and the firmware range table refuse
  a word above them (CAL_INVALID from magic init: ticks_bounds264_rl_d_6 / _16, ticks_bounds264_rl_release_9).
- **Code caps**: g_ok computes rl_slot from min(rl_d, RL_D_MAX = 5) and rl_rel_slot from min(rl_release_d,
  RL_RELEASE_D_MAX = 8), code constants. On a valid block this is the identity (the range check runs first); it is the
  second, independent barrier for a block whose range check is bypassed or broken.
- **Guarantee**: whatever the calibration block holds, the law's rate limit is at most floor(5 x GINV / 2^14) slot units
  per tick (<= 5 output units), the release at most ceil(8 x GINV / 2^14) (8 output units plus under one slot unit of
  rounding). The default calibration's rl_d is 5 (was 8): the 15 goldens on it changed and the 2.6.3 forms are frozen
  in tests/golden/rev263/ (with sign_example); they reproduce under tests/rev263compat.law263.

## P2. The slew monitor

- **Words**: mon_slot (s16, 0x086) and mon_cmp (u16, 0x088) = ~mon_slot, in what was padding (STATE_USED unchanged).
  Written in write_slot (the value handed over), in the stock-mode branch (stock's own slot, which lkas_output then
  consumes) and at magic init (0 / 0xFFFF). Read by nothing but the monitor.
- **Rule** (slew_ok(s, g), every slot write, before SLOT is written): allowed iff s == 0; or the pair is intact and
  0 < s <= p or p <= s < 0 (toward 0, never past it); or the pair is intact, 64 <= G <= 4096 and
  min(|s - p|, |s|) x G <= 5 x 1024 (one stock step from the last hand-over, or from 0). p = mon_slot; G = this call's
  snapshot on the steering path, 0 on the gate and state-fault paths (there the slot may only fall toward 0). It reads
  no law word (slot_consumed, rl_slot, rl_rel_slot, ginv) and no calibration word. The exceptions cover the release
  ramp and authority 0 (toward 0), gate to zero and CAL_INVALID / STATE_FAULT (0), engage and the first step after a gap
  or a fade entry (one step from 0).
- **Trip**: latch_fault(14) (disarmed; later calls gate to zero until a good STANDBY), reason 14 SLEW on this call (the
  frames go at once: the fault rises on this call), and 0 is written instead of the refused value, as stock's
  hard-fault exit does. Not the release ramp: release() reads slot_consumed and rl_rel_slot, which the monitor does not
  trust. In C the spec's slew_trip is inlined in write_slot.
- **Detection**: 0 calls. A refused value is never written to SLOT, so lkas_output never consumes it.
- **Guarantee**: on every call, the value handed to lkas_output is 0, or toward 0 from the previous hand-over without
  crossing it, or within 5 output units of the previous hand-over or of 0, at the G of that call, whatever the law, its
  words or the calibration hold, as long as the monitor's own code and its two words are intact (a broken pair allows
  only 0). Not covered: G itself wrong but inside 64..4096 (stock's word; the monitor scales by it); the stock path after
  SLOT (lkas_output, the stock clip and fade).
- **Read-back of 0xFFF85038** (stock's motor command word): not done. It is written by stock after the cave returns, so
  the monitor would compare the previous call's output, scaled by the fade gain and clipped by the stock limit, and would
  need those as exceptions; about 40-60 bytes more, with 18 free (P4). Never written.
- **Goldens**: ticks_slew_pokes (r8n) and ticks_slew_pokes_default: law reference moved far, monitor pair broken,
  monitor reference moved 2 units against the motion (one step of 5.4 units), law reference moved across 0, and a
  stock-mode stretch with stock's own slot of the other sign followed by a release. Every other golden: reason 14 never.
- **Negative controls** (negative_controls.W264_VARIANTS, each with a firmware mutant, firmware/neg/apply.py --rev264):
  SlewMonOff, SlewMonCeiling16, SlewMonCeiling6, SlewMonUsesLawRef, SlewMonCrossesZero, SlewMonNoPairCheck,
  SlewMonNoTrack, SlewTripNoLatch, SlewTripWrites (caught by the goldens); SlewMonNoGRange and RlCapRemoved (equivalent
  on every golden; killed by tests/test_rev264.py and by unit.py's slew and g_ok_raw sweeps). RlLimiter16 and
  RlLimiterSkipped (the law's limiter broken) are caught by the monitor alone: reason 14 on the first call whose step
  exceeds the stock rate.

## P3. Tighter bounds

- kpo_q16 and kpi_q16: lower bound 1 (was 0) at every knot; the R8 law divides the error band by them and assumes a
  positive gain (bounds264_kpo_0 / _kpi_0). ki, kff, ks, kf and kv keep 0 (0 = the term off; the law assumes >= 0).
- Not changed (reported): shaper_k2 lower bound 0 (zeta 0; for the shaper study), w_ref_max up to 16384, i_step_max 32
  per tick, i_max at 40-120 km/h equal to the whole stock ceiling (862 units at 60-120 km/h on r8n).
- No confirmed, study or test calibration source is refused (smallest kpo 26320, kpi 2261, every rl_d 5, rl_release_d
  4..8). Test calibrations that used rl_d 16 are 2.6.3-only cases in test_rev2.py.

## P4. Budget

- Phase 1 adds 172 bytes of code (slew_ok 96, write_slot +40, g_ok +16, fw_tick_body +8, stage_magic +4, stage_gate
  +4, steer +4): cave 12526 bytes (2.6.3: 12354), 18 bytes left below CAL_ADDR 0x4EC00. Two state words used (0x086,
  0x088); 2 bytes of padding remain at 0x08A, and the block past STATE_USED 0x0A2 is unused. Stack 300 bytes below the
  entry SP (unchanged), seed entry 88. Worst steering call 8944 cycles (2.6.3: 8881), worst init 22415.
- The trip writes 0 instead of the release step (P2) partly for size: the release-then-recheck form cost 36 bytes more
  and did not fit.


## Revision 2.7 TRIAL (control/rev27_trial_2026-12-10; BUILD 0x0D, calibration v9, telemetry layout 4)

This entry describes the trial AS BUILT after round 4 (2026-12-10). It replaces the round-1 and round-2 entries, which
described a driver yield (reference shift by driver torque), a reason 15, layout 5 and block addresses that no longer
exist. Not a release: every calibration value is owner-pending and the proof criteria files are unchanged.

- **Block.** v9, 4136 bytes at 0x4EF54 (CAL_ADDR_27), 132 bytes erased reserve above it to 0x50000; the code window is
  0x4BB00..0x4EF53. The gain-ramp words, the PD tables and rl_d left the block; rl_q10, eng_q8, hands_t_on/off,
  hands_n_on/off, h_lo, h_k_q16, h_up_q16, h_dmin, h_n, law_stock_n joined it. No yield words.
- **Slew.** rl_q10 (1/1024 output unit per tick) replaces rl_d; cap and monitor limit 5296 = floor(169490 / 32).
- **Override law.** No gain ramp. Output gain = min(authority ramp, GL, GH).
  - H (stage_h, state gh, h_ctr): while the driver torque is against the pre-saturation demand d_pre (same sign in
    the motor convention, |d_pre| > h_dmin) and above h_lo for more than h_n consecutive ticks, the gain target is
    Q16 - min(Q16, (|T| - h_lo) x h_k_q16); else Q16. Down at once, up by h_up_q16 per tick. While gh < Q16 the
    integrator is frozen. At gh = 0 the slot goes to 0 at the normal slew; reason stays STEERING.
  - Hand-over latch (mandatory), two triggers (round 4). (a) The cave's own counter: ticks with raw |T| > law_hi
    against the DELIVERED slot, leaking by 1 otherwise, latch at law_latch_n. (b) Stock's own exit counter, read:
    u16 0xFFF85C76, written only by stock's lkas_override 0x4AD8A, which lkas_step runs (through 0x4A860) on every
    tick before the output path that holds the cave's hook, so the cave reads this tick's count; it counts to 375
    while LK_STATE is 4/5/6 (the cave steers only at 6), the low-passed |T| (k 412) is above 768 and T is strictly
    opposite 0xFFF85012 (the previous tick's LKAS output over G), and is 0 otherwise. Latch when it reaches
    law_stock_n. The cave never writes it. Range rows: law_latch_n 1..188, law_stock_n 1..350, law_hi 1..768,
    h_dmin 0..64. Cross rule hand_over: law_stock_n + ceil(x / rl_release_d) <= 350 ticks at the
    FULL output x, no credit for H or for law_latch_n, which is a feel word (r9a: 134 + 216; law_latch_n 188). Trigger (a) alone is not a bound on stock's exit (a wobbling or
    pulsed hand keeps stock counting while it leaks: independent review 2); trigger (b) is, by construction.
    Latched: reason 7, slot on the release ramp, reference pinned to the wheel, integrator 0; released after
    law_release_n ticks strictly below law_toff, GL back at law_up_q16.
  - Known characteristic (review 2 finding 3, not changed): after a hold that H took to zero WITHOUT a latch the
    reference has stayed on the plan, so the return is the loop's saturated proportional demand at stock's ceiling
    and slew: junction test 30 km/h, 60-count hand, from 105 deg: 26 deg left after 0.5 s (2.6.4: 43), peak wheel rate
    186 deg/s (175), overshoot 5.1 deg (1.1), peak output 516 counts (274). A reference pin there was tried by the
    reviewer and makes H chatter; not built.
- **Engage blend** (stage_blend, state blend, table eng_q8; all 0 in cal_target_r9a): the gap wheel - target taken at
  the engage and on latched ticks decays by eng_q8(v) per tick; the blended target is saturated to the clamp row.
- **Hands level** (state hands = the wire value): 0 none, 1 pressed (|T| > hands_t_on for hands_n_on ticks, cleared
  after hands_n_off ticks at or below hands_t_off), 3 latched. 2 is never set.
- **Telemetry** (layout nibble stays 4; decode by the (BUILD, CAL_ID) pair). 0x6B2 unchanged; reason 7 = latched;
  reason 15 does not exist. Page LAW byte 4 AUTH = min(authority, GL, GH) >> 8; byte 5 = LAW_LATCHED << 7, bits 6:0 = 0.
  Page MOTOR byte 6: bit 0 SHAPER_CLAMP, bits 2:1 HANDS, bit 3 DRV_OPPOSE (round 4: H's input: steering, not latched, |T| > h_lo against d_pre with |d_pre| > h_dmin for more than
  h_n consecutive ticks),
  bit 4 DRV_SIGN (T < 0), bits 7:5 = 0.
- **Authority.** auth_step_q16 and seed_n are calibration as before (r9a: 0.2 s and 0.2 s).
- **Snapshot.** One more stock word is read at entry: STOCK_OVR_CNT (struct tick_in.stock_ovr, 37 words).
- **State.** hands 0x0A4, hand_ctr 0x0A5, h_ctr 0x0A6, blend 0x0A8, gh 0x0AC; STATE_USED 0x0B0.
- **2.6.4 mode.** consts.set_rev27(False) (tests/rev264compat.py, the default of pytest tests) rebuilds 2.6.4 on this
  code: the 2.6.4 goldens reproduce byte for byte.


# Revision 3.1 (V5.1, 2026-12-14)

Source: the first V5 drive (route 000001ce, 2026-12-14): one TRACK_FAULT after the driver helped through a 62 km/h curve
and let go, and the dropout tests written from it (v51_2026-12-14/dropout, D1-D4). The law changes were prototyped in
v51_2026-12-14/candidates/v51_fflimit; this is their clean form. **BUILD_ID 0x13. CAL_VERSION 12, LAYOUT 5, the state
block (STATE_USED 0x0BC), the calibration layout and the snapshot are 3.0's: no new state word, no new calibration
word, nothing new read or written outside the state block.** consts.REV31 gates the law changes (Q1-Q3, Q6; REV31 off, or
REV30 off, is the 3.0 law on the same layout; tests/golden/rev30 holds the released 3.0 goldens and
test_r31_off_is_30_on_every_30_scenario replays them). Owner: Q1-Q3 approved in principle 2026-12-14, Q3 as "Full hold"; Q6 and the calibration under the session sign-off of
2026-12-15 ("I sign off on what you recommend for this session...", "I want the BEST implementations in this
firmware", "dropout is a safety issue we do not want to happen").
Nothing here is for a car until the image has its proof stamp and the owner's release.

## Q1. The whole feed-forward clamped to this tick's dlim

- **Finding.** 2.6.3 (N2) clamps the feed-forward to A(v). Since 2.8 A = d_max at every knot (cross rule
  auth_at_limit) and D is cut to dlim = min(d_max, stock limit), which is 862 from 50 km/h up. So the feed-forward
  could be up to 2208 against a limit of 862: D stayed saturated whatever the feedback asked, and through a reversal
  the integrator and the stall excuse carried the excess (D4 on 3.0: FF up to 1346 units beyond the limit).
- **Law** (ff_dlim, called by stage_loop on stage_ff's result): FF = ssat(stage_ff(v_raw), dlim), dlim = this tick's
  value from steer() (>= 1). stage_ff and ff_clamp are unchanged, so FF = ssat(ssat(ff_c + kv_t, A(v)), dlim) =
  ssat(ff_c + kv_t, min(A(v), dlim)). _ffo, the copy track_check reads, is the clamped value. In C:
  `in->ff = (int16_t)ssat(stage_ff(v_raw), in->dlim);` in stage_loop.
- **Guarantee**: on every steering tick |FF| <= min(A(v), dlim) <= min(d_max, STOCK_TABLE_MAX)
  (test_r31_ff_inside_dlim_on_every_tick, every scenario).
- **Width**: an ssat on the "D + FF" row's operand; no new row.

## Q2. The self-check's wrong-push rule judged against the feed-forward

- **Old rule** (2.8): outside the band and not explained, a tick counts TC_KW when the limiter is idle and the
  delivered output pushes away from r by more than dlim / 8.
- **New rule**: and by more than this tick's feed-forward pushes away from r: `wrong = rl == 0 and dtw < -(dlim x 128)
  and dtw < FF x tw x 1024`. Otherwise the tick counts 1. With the wheel past r on the feed-forward's side (a hand that
  helped has let go), an outward output up to the feed-forward is the hold the law asks for at r. A feed-forward
  toward r, or none, leaves the 2.8 rule. Nothing is excused: the tick still counts.

## Q3. The self-check holds while the slew limiter unwinds the output toward r

- **Rule** (owner 2026-12-14, "Full hold"): a tick is explained (the counter held) when the limiter is active
  (sat_last == 1), the delivered output still pushes away from r (dtw < 0) and this tick's demand is toward r
  (d_pre x tw > 0). The EPS is doing all it may: the slot is coming round at the slew, and the wheel cannot follow
  before the output has crossed zero.
- **Bound**: the limiter takes the slot from the limit through zero in at most 1724 / 5.17 = 334 ticks (216 with the
  3.0 post-stall fall); from then dtw >= 0 and the tick is judged as before.
- **Cost accepted** (dropout D3 amendment): a stuck output mid-turn looks the same from inside the EPS and is caught
  up to 1.02 s later than 3.0 (allowance 1.10 s); every other fault within 0.10 s.
- The limiter flag is implied by the other two terms (with the limiter idle the slot has the demand's sign); it is
  kept as the owner's wording has it.

## Q4. Calibration cal_target_r9c (owner session sign-off 2026-12-15)

- cal_target_r9b with two tables changed (cal_sources.R9C_CHANGES): ffcap_d [650, 900, 862, 862, 862, 862] (r9b
  [650, 900, 1400, 2208, 2208, 2208]) and ks_q16 [15324, 18729, 18432, 20480, 26624, 34406] (r9b [15324, 18729,
  24688, 34592, 31328, 43076]): about 45 / 50 / 65 / 84 output units per deg at 40 / 60 / 80 / 120 km/h, a fit to
  hands-off holds in the 15 logged drives. CAL_ID 0xFA90, block sha256 11567325.... Passes validate_cal and every
  cross rule.
- History: the first r9c (2026-12-14, owner-approved that day) had ks_q16 x 0.75 from 40 km/h, CAL_ID 0x2A73. It
  was withdrawn on 2026-12-15: with the 0.6 road-stiffness plant judged the result turned on the scale (x 0.52 trips
  the nominal plant, x 0.6 passes, x 0.68 trips the 0.6 plant). No image with 0x2A73 was released.
- Confirmation: confirmed_cals.DECISION_31, the owner's session sign-off of 2026-12-15 for the coordinator's
  recommendations as a whole (all 75 fields pinned, test_r9c_confirmed_pin). cal_target_r9b is untouched (CAL_ID
  0x13B7, same bytes, still confirmed).
- Static bound on r9c (test_r31_static_ff_bound_on_r9c): F(v) <= dlim(v) at every speed word; F(v) + kv is above
  dlim(v) only on the 40-60 km/h segment (speed words 83-119, by at most 450), where Q1's clamp binds.

## Q6. The integrator: fast unwind against an opposing error, and a cut at the zero crossing (2026-12-15)

- **Finding.** With the 0.6 road-stiffness plant judged, the five-change law still tripped (D4: 40 km/h, a_lat 1.0,
  S-curve; D2: 60 km/h). The integrator learns one curve's feed-forward mismatch, is frozen while the reference
  moves (v_freeze), and arrives in the mirrored curve with the wrong sign, where it unwinds at one step a tick.
- **Fast unwind** (stage_loop, where the integrator steps): step = ssat(ki x ssat(e, E_INT_SAT), i_step_max) as
  before; if the integrator opposes the error ((i > 0 and e < 0) or (i < 0 and e > 0), i = i_q16, e the loop error)
  and |e| > I_FAST_E_A (320 A, 2 deg), step = step x I_FAST (4), and a step that would take i through zero is -i: it
  stops at zero. Sign tests, not i x e (the product leaves s32).
- **Zero-crossing cut** (stage_shaper): when this update takes r_q8 from one side of zero to the other (old > 0 and
  new < 0, or the reverse; 0 on either side is no crossing) and the new |v_q8| > v_freeze_q8, i_q16 = ssat(i_q16,
  I_ZC x Q16), I_ZC = 100 output units. Only above v_freeze: a manoeuvre, not a wiggle about centre on a straight,
  where the integrator holds the road's bias and keeps it. No state: the old r is the word stage_shaper read.
- **Against the prototype** (candidates/v51_fflimit, which kept the previous r in a Python attribute and compared at
  the top of stage_loop): the same on every tick of 142 of the 143 goldens. They differ only on r31_i_zc from tick
  3231, where the golden sets r_q8 to exactly 0 between two ticks (a state upset): the prototype still holds the
  value from before the upset and sees a crossing, the rule here does not. Every other write of r_q8 outside the
  shaper is reset_loop, which zeroes the integrator too.
- I_FAST, I_FAST_E_A, I_ZC are code constants (gen_consts.h), not calibration words. |I| <= min(i_max(v), dlim) is
  unchanged: both rules only move i toward zero or by a bounded step before the existing saturation
  (test_r31_integrator_bound_holds).
- **Width**: step x I_FAST <= 4 x i_step_max, i + step <= i_max + 4 x i_step_max (width_proof rows).

## Q5. Vectors, controls

- **Goldens** (tests/golden/rev27, regenerated by tests/gen_golden.py; the released 3.0 files are kept gzipped in
  tests/golden/rev30). Every tick and seed file changes in page IDENT, which carries BUILD 0x13. Beyond that byte
  98 of the 135 tick files are identical and 37 change (25 with Q1-Q3 alone; the integrator rules move 12 more:
  engage_step_neg, engage_step_pos, first_drive, kv_reset_latch, kv_round, override_release, pd_loop, r27_pinned_20,
  r28_assist_30, r28_backstop_ff0, taper_unwind, tx_refused). The 25:
  - the clamp on the old calibrations, whose feed-forward was above the stock limit: ff_clamp_clear, ff_clamp_seg,
    ff_clamp_seg_neg, ff_clip, kv_knots, kv_max, kv_sat0, kv_turns (r8k and its variants), r8_steps, r8_reset_motion
    (r8), slew_pokes (r8n), r27_backstop, r27_latch, r27_parking, r27_pinned_60, r27_pinned_110, r27_release,
    r27_sensor (r9a), r28_assist_60, r28_counter_push_22, r28_hand_closed_25, r28_hand_closed_35,
    r28_track_stall_60, r29_stall_55 (r9b). 17 of them are toy-column closed loops, so their recorded inputs change
    too.
  - First TRACK_FAULT tick, 3.0 -> 3.1, where it differs (14 files; the toy column has no aligning torque, so a
    car's feed-forward pushes it past its target and many of these runs end in a trip on either law): no longer
    trip: ff_clamp_seg 900, ff_clamp_seg_neg 903, ff_clip 352, kv_knots 659, kv_max 890. Later: ff_clamp_clear 654
    -> 1472, kv_sat0 379 -> 499, kv_turns 485 -> 499, r27_parking 1633 -> 2921, r27_sensor 4559 -> 4650,
    r28_track_wrongway 913 -> 1031. Earlier, each on a closed loop whose recorded wheel differs from 3.0's:
    r27_backstop 618 -> 601, r27_latch 376 -> 358, r27_release 350 -> 343.
  - r28_track_wrongway (a wrong-way output on a held wheel) trips at tick 1031, 3.0 at 913: 0.47 s later. Its output
    points away from r by less than the feed-forward while the target walks back, so Q2 counts those ticks once, and
    Q3 holds while the limiter turns the slot. test_r28_wrong_way_trips still passes.
  - Three tests pin closed-loop numbers that moved with the clamp and were updated: test_pinned_torque_word_cannot_steer
    (the end slots at 60 and 110 km/h) and test_release_after_h_is_bumpless (the second hold's integrator value).
  Mutant coverage lost and restored: under Q2 and Q3 no 3.0 golden counts TC_KW any more (r28_track_wrongway counts
  once and is held while the slot turns), so the 2.8 controls neg_r28_wrongway_removed and
  neg_r28_led_excuse_any_output, which those goldens killed on 3.0, matched the spec on every golden tick. Two new
  files restore it: r31_wrong_way and r31_wrong_way_led (r9c with the feed-forward tables zero and the integrator
  word upset to +800 units, so the output pushes away from r beyond the feed-forward; the second with a leading hand
  at 120 km/h). In normal running the TC_KW branch now needs an output away from r that neither the feed-forward
  nor a turning slot explains.
  The same happened to the clamp to A(v) (N2): A(v) >= dlim on every block the cave accepts (cross rule
  auth_at_limit), so with Q1 that clamp is idle there, and neg_auth_cap_ignored, neg_ff_clamp_missing,
  neg_ff_clamp_before_kv and neg_ff_clamp_one_sided matched the spec on every golden and random tick (found by the
  first full 3.1 proof, 2026-12-15). The clamp still binds when auth_d changes in flash, inside its range, after the
  block was accepted and before the rolling sum finds it: r31_auth_flip and r31_auth_flip_neg are that case (auth_d
  at the 20 km/h knot 2208 -> 160 at tick 200, CAL_INVALID at tick 255) and kill all four.
  For Q6: r31_i_unwind (wound to +300 units, then an opposing error of 2.5 deg: down at 4 steps a tick, exactly 0 for
  one tick, then the plain step) and r31_i_zc (cut to +100 at a fast crossing, kept at a slow one, kept when the
  reference is set to exactly 0).
  The four other new files: r31_ff_dlim (r9b at 110 km/h, the clamp binding both ways), r31_ff_dlim_kv (r9c at 50 km/h,
  F + kv above the stock limit), r31_wrong_push and r31_unwind (r9c; each trips on the 3.0 law inside its window and
  steers through on 3.1).
- **Controls** (tests/test_rev27.py, each with a firmware mutant, firmware/neg/apply.py --rev31): R31NoFfDlim,
  R31FfDlimOneSided, R31WrongPush30, R31UnwindNever, R31UnwindAlways, R31UnwindWrongSign, R31UnwindAnyOutput,
  R31IFastRemoved, R31IFastNoZeroStop, R31IFastWrongSign, R31IZcRemoved, R31IZcUngated, R31IZcOnZero.


# Revision 3.2 (V5.2, 2026-12-17)

Source: the owner's drive 00000200 (2026-12-17, zoompilot 3b6c53852, panda b5070975, EPS V5.1 build 0x13 / 0xFA90).
In two windows (50-80 s and 290-340 s of the drive) 25-35 % of 0x6B2 and 0x6B3 never reached the bus while every other
frame on bus 0 arrived complete (no CAN error, no lost frame, no buffer overflow on the panda). Every one of the five
panda refusals that raised "EPS Is Not Accepting Steering" (angleEpsNotSteering, three DRIVE ends in 10 s) sat on a
0x6B2 gap of 40-50 ms, past the panda's 36 ms window (MAZDA_ANGLE_FB_MAX_AGE). 0x6B2 and 0x6B3 were the lowest-priority
IDs on bus 0: they lose arbitration to every other frame, including the panda's radar race holds (extended frames,
base 0x21A) and the backlog that drains behind each hold. **BUILD_ID 0x14. CAL_VERSION 12, LAYOUT 5; the calibration
layout and the snapshot are 3.1's. N1-N5 change no law; N6-N10 (P1, the THETA trim, added the same day) add three state
words (STATE_USED 0x0C4), a 0x6B3 page and a speed-gated trim on the law's theta.** The fast frame moves to **0x219**:
the cave's code is 3.1's apart from the checksum's ID constant and BUILD, and the builder changes one stock ROM
halfword (the transmit ID table). consts.REV32 gates it (REV32 off is 3.1 on 0x6B2; tests/golden/rev31 holds the 3.1
goldens and test_r32_off_is_31_on_every_31_scenario replays them). Owner, 2026-12-17: the structural fix (move the
frame below 0x21A) over the retry of the first 3.2 draft; with it the panda's window goes from 36 to 48 ms (four
periods). Calibration unchanged: cal_target_r9c (CAL_ID 0xFA90). Nothing here is for a car until the image has its
proof stamp and the owner's release.

## N1. The fast frame on 0x219

- **Rule** (consts.ADDR_FB_FAST = 0x219, fb_fast_addr(); spec frame_fast / decode_fast; firmware frame_fast through
  gen_consts.h): the fast frame's checksum is computed over 0x219, and it goes out on 0x219. Layout, cadence, counters,
  pages, the 2.5.4 hand-back and the closing pair are 3.1's. 0x6B3 unchanged.
- **Where the ID comes from** [read]: can_transmit (0x38AA4) loads the ID table pointer from literal 0x38DB8
  (= 0x42C74, loaded once, at 0x38C36 `mov.l @(disp,PC),r2`) and reads handle r0's entry with `mov.w @(r0,r2),r13`
  at 0x38C44, on every send, into the mailbox ID register. The table holds ID << 2 for handles 0-6: 0x738, 0x6B3,
  0x6B2, 0x6B1, 0x241, 0x240, 0x086. The builder changes handle 2's entry at **0x42C78: 0x1AC8 -> 0x0864**
  (consts.TX_ID_SITE / TX_ID_STOCK / TX_ID_PATCH; a new STOCK_BYTES_CHANGED entry, builder check 2.14 on the stock
  image: the literal, its single loader, the single pointer to the table, the reader opcode, the stock entry, standard
  IDs only and 0x219 not already listed; 7.8 reads the patch back, 7.17 holds the changed sites to the spec's list).
  No other code changes: the cave calls can_transmit(2) as in 3.1.
- **Stock's own use of handle 2**: the CCP measurement sender 0x22108, gated by 0xFFF8A87E bit 1 (CCP key 0x55AA at
  standstill), never seen in a logged drive or an emulated stock run. On a patched unit that frame also goes out on
  0x219 (owner decision, below).
- **Why 0x219** (census 2026-12-17, 857 routes, 893 files, 0 read errors; scratchpad idcensus): absent on bus 0 and
  bus 2 of every car on disk (CX-5 2022+: the owner's and eight testers'; CX-5 2021 KF; CX-5 KE; Mazda3 2017; CX-9
  Oceania and 2025), from every DBC, the old upstream fingerprints and the module RX/TX tables read so far (DSC, PCM
  PX2G and PW8G, radar, FSC, EPS, CMU). 0x21A is the race's base and unused by any ECU; 0x20A is used (CX-9 PCM, 67 Hz),
  and 0x219, the next ID down, is free. No log exists for the first CX-9, Mazda6 or CX-8
  (fingerprints only). Still outranking 0x219 on bus 0: 26 IDs, about 1327 frames/s (100 Hz 0x075 0x076 0x0FE 0x165
  0x202 0x215; 83 Hz 0x086; 67 Hz 0x082; 50 Hz 0x078 0x079 0x0FD 0x130 0x131 0x167 0x200 0x203 0x211 0x217; 20 Hz
  0x166; 10 Hz 0x050 0x091 0x09A 0x09D 0x09E; 5 Hz 0x09F; 2 Hz 0x09B), CX-9 about 1494/s (0x08A at 100 Hz, 0x20A).
  At 500 kbit/s and about 0.25 ms a frame that is about a third of the bus at most, so the frame waits for a few of
  them, never for a hold or a burst of the higher IDs. Now outranked by it: 0x240/0x241 (the EPS's own, 83 Hz),
  0x21B-0x21F and 0x228, 0x25E, 0x260 (50 Hz) and about 75 IDs at 1-20 Hz, about 1000 frames/s in all, each delayed by
  at most one 0x219 frame (0.25 ms) every 12 ms. On bus 2 every camera ID is above 0x219; the panda forwards the frame
  there as it forwarded 0x6B2, and the camera's RX table does not list it.
- **What a receiver sees**: BUILD 0x14 on page IDENT and the fast frame on 0x219; BUILD 0x13 and it on 0x6B2. The
  checksum covers the ID, so a frame read on the other ID fails it (by 0x9D, every frame). The two mailboxes are
  separate, so a 0x219 may now go out before the previous pair's 0x6B3; every receiver checks each frame on its own.

## N2. 0x6B3 stays on 0x6B3

No receiver deadline on 0x6B3 is shorter than a second: the SPEED page times out after 1 s, IDENT is needed once per
run, TGT_CLAMP / AT_LIMIT count good frames in a row (a late or lost frame costs a count, never a trip). eps_flash
reads IDENT on 0x6B3 (canio RX_IDS) for both builds. Moving it as well would put a second frame per pair above most of
the bus for no receiver benefit. 0x6B3 keeps its mailbox (0x36) and table entry.

## N3. Receivers: each build on its own ID, four periods

panda (opendbc safety mazda_angle.h) and opendbc (car/mazda/angle.py) accept the fast frame on 0x219 from BUILD 0x14 and
on 0x6B2 from BUILD 0x13 while cars move to V5.2. One sequence at a time: a frame on the other ID before any IDENT page
restarts the sequence; once a good IDENT page names the build, the other ID is ignored; an IDENT page naming a build
whose ID differs from the sequence's drops it. The freshness window is four frame periods (48 ms), not three: one
bus-delayed period of margin over the unchanged 12 ms cadence. Stock firmware and torque mode are untouched: none of
it runs outside the angle path, and the torque path reads neither ID.

## N4. The retry of the first draft is gone

The first 3.2 draft (cave 13550 bytes, state byte tx_retry at 0x062, TX_RETRY_MAX 6) rebuilt a handed-back 0x6B2 on the
next tick, on 0x6B2. It is removed, not kept beside the move: on 0x219 the mailbox stays busy past the next divider
tick only if frames below 0x219 hold the bus for 12 ms, which their rate (above) does not approach; a bus-off or a
missing ACK fails every offer alike. The 2.5.4 hand-back stays the rule. 0x062 is padding again; before P1 the cave
was 3.1's size (13514 bytes, 66 bytes left below CAL_ADDR 0x4F00C; cave fa802330) and differed from 3.1's in 3 bytes (the checksum ID 0x06B2 -> 0x0219,
BUILD 0x13 -> 0x14). The retry's goldens (r32_busy_*, r32_bound, r32_restart, r32_closing, r32_other_refusals), its
spec controls and its mutants are gone with it; the retry tree is kept outside the repository for reference.

## N5. Vectors, controls

- **Goldens** (tests/golden/rev27, regenerated): every 3.1 golden, tx_refused included, is 3.1's apart from page IDENT
  (BUILD 0x14) and fast byte 7 (the checksum over 0x219): test_r32_only_the_fast_checksum_changes checks all 145.
  tests/golden/rev31 stays the frozen 3.1 set; REV32 off reproduces it (test_r32_off_is_31_on_every_31_scenario).
- **Controls** (tests/test_rev27.py with a firmware mutant, firmware/neg/apply.py --rev32): R32OldId (the checksum over
  0x6B2, a 3.1 frame on the 3.2 build), killed on first_drive, tx_refused and gaps in the spec and on first_drive by the
  emulated mutant (test_neg_direct). Builder: 2.14 refusals (stock entry not 0x6B2, the new ID already listed, a second
  pointer to the table, a second loader of its literal, a spec TX_ID_PATCH that is not ADDR_FB_FAST << 2) and 7.17 (a
  spec list without the transmit ID).
- **Emulated** (cave 3.2, every golden through firmware/emu/ticks.py --golden-only): 145 goldens, 306870 ticks and the
  14 seed goldens (22800 ticks), 0 spec and 0 golden mismatches.
- **Closed loop** (emulator, whole TEST image 6cee1140, loop.py on drive 279, 50 s, 3625 cave calls): --m1 refuse and
  --m1 good: 0 spec mismatches, stack 372, no watch overflow, watchdog quiet. Mailbox 0x35's ID register reads 0x0864
  (0x219) on every one of its frames, 0x36's 0x1ACC (0x6B3); 3.1's image on the same run 0x1AC8 (0x6B2). Frames per
  mailbox with refuse: 1073 / 1047, as on 3.1 (the retry draft: 1082 / 1056); good: 1125 / 1125.

## N6. P1, the THETA trim (owner session sign-off 2026-12-17)

Source: the high-speed review of 2026-12-17 (v51_highspeed_review_2026-12-17, 19 V5.1 drives on four cars). At speed
the steady SAS - THETA offset per drive ranged from -0.71 to +0.84 deg (the reference latches once, and the EPS's own
angle and the SAS drift apart by up to a degree over a drive). At 0.262 m of lane offset per degree that is up to
0.22 m. The host steers the SAS; the EPS holds THETA. Owner, 2026-12-17: the trim in the firmware, no host-side trim,
wire THETA trimmed, the learned value on a telemetry page, code constants, calibration unchanged.

- **Rule** (spec stage_trim, called at the end of stage_feedback once the reference is latched and both monitors have
  passed; cave.c stage_trim, inlined into stage_feedback). All words are integers. v = the speed word, sat 0..600.
  - Quiet tick: v >= TRIM_V_LEARN (110, 55 km/h), SAS valid, |MOTOR_W| <= TRIM_W (16, 2.0 deg/s), |DRIVER_T| <= TRIM_T
    (77, 3 counts of 0x240), |slot_consumed| <= TRIM_SLOT (300).
  - trim = ssat(trim_q16, TRIM_MAX) on every read (TRIM_MAX = 16 << 16, 1 deg in Q16 sixteenths), so a corrupted word
    acts as at most what learning could have stored.
  - On a quiet tick: trim = ssat(trim + ssat(rtz((ssat(sas - theta16, 16) x 2^16 - trim) x TRIM_K_TAU, 16),
    TRIM_SLEW), TRIM_MAX). TRIM_K_TAU 26 gives tau = 65536 / 26 = 2521 ticks = 10.08 s. TRIM_SLEW 210 per tick is 0.0501
    deg/s. An error of 0.505 deg or more is slew-bound and a smaller one tau-bound. Errors below 2520 / 2^16 sixteenths
    (0.0024 deg) round to a zero step (the dead band).
  - trim_learn = quiet. k_q15 = sat((v - TRIM_V0) x TRIM_K_RECIP, 0, 2^15) with TRIM_V0 80 (40 km/h) and TRIM_K_RECIP
    1093, so k is 0 at and below 40 km/h and 1.0 from 55 km/h. trim_app = rtz(k_q15 x rtz(trim, 8), 15) in 1/4096 deg
    (|.| <= 4096). The return value is theta16 x A_PER_M16 + rtz(trim_app x A_PER_M16, 8) (A).
  - Widths: |target - trim| <= 2^21 and x 26 < 2^26; k_q15 x 4096 <= 2^27. No product leaves s32.
    width_proof.py carries a row per P1 site (theta_law, target, step, trim + step, the speed weight, the applied
    trim, wire THETA) and its theta-in-A bound THETA_A now includes the trim's 160 A. One consequence of the wider
    bound: a pinned r_q8 can exceed R_Q8_BOUND (unchanged, 3 x 2^15 x 10 x 256) only with |theta16| above 3 x 2^15 - 16,
    which needs both m_rel and ref_m16 at their rails and the SAS invalid (a valid SAS unlatches long before); the
    next call's state check takes state_fault (slot 0, disarmed, re-initialised, reason 13), as for any word out of range.
- **Who reads what.** theta_law (the return value) feeds reset_loop's pin, stage_loop, the feed-forward's hold, the stall
  term, ASSIST, the taper and TRACK_FAULT. The raw theta16 (state) feeds the latch, the mismatch monitor, the drift
  monitor and the engage gate (GATE_TOL16). So the monitors that compare the EPS with the SAS cannot be quieted by the
  trim, and the trim (at most 1 deg) stays inside latch_tol16 (1.5 deg).
- **Reset.** theta_none() (every return without a reference: not latched, a mismatch or drift unlatch, a reference
  out of bounds, no calibration before the latch) clears trim_q16, trim_app and trim_learn with theta16. The magic
  init zeroes the whole block. An invalid SAS on one tick only stops learning (quiet false); the trim stays.
- **State** (STATE_USED 0x0BC -> 0x0C4): trim_q16 s32 0x0BC, trim_app s16 0x0C0, trim_learn u8 0x0C2, 0x0C3 pad.
- **Wire.** Fast frame THETA = ssat(theta16 + rtz(trim_app, 8), S16_SYM): the theta the law holds. 0x6B3 page TRIM
  (page 4, TBAR's ID, unused since 2.8 round 3): bytes 4-5 TRIM = ssat(rtz(trim_q16, 8), 4096) s16 1/4096 deg, byte 6
  bit 0 LEARN. PAGE_SEQ_32 = LOOP, MOTOR, LAW, TRIM, MOTOR, LAW, SPEED, IDENT (TRIM in the second LOOP slot). Layout
  stays 5.
- **Gate.** consts.trim_on() = REV27_LAW and REV30 and REV31 and REV32 and REV32_TRIM. With REV32_TRIM off the spec is
  3.2 as first drafted (N1-N5), which the tests use as the reference ("law32pre").

## N7. The state base in r13

P1 made the cave 306 bytes too large for the window (0x4BB00..0x4F00C, 13580 bytes). Every ST-> access built the
state base from a literal (mov.l @(disp,PC) plus the literal word). Now the base is a GCC global register variable:
`register volatile struct cave_state *st_base __asm__("r13")`, and `#define ST st_base` (cave.h). The cave is 13390
bytes, 190 left. cave.bin b83708f0b3c2ed3b719a09adf31cee452c27578f6fddece04eccf8f2572acc96.

- tramp.S saves stock's r13 (`mov.l r13,@-r15`), loads STATE_BASE, calls angle_tick and restores r13 before the tail
  jump. Stack there is 16 bytes (3.1: 12). The seed path never uses r13 (seed.o has no r13 instruction), and its stub
  is unchanged.
- Stack (cost.py, every corpus): 360 bytes below the entry SP including the trampoline (3.1: 364), seed 88 (as 3.1).
  Worst steering tick 8945 cycles (3.1: 8880).
- Builder (sh2a_scan): SymExec carries constant callee-saved registers listed in pass_const (13) into callees, as part
  of the memo context, and the contract check compares a callee's r13 on return with the value passed in.
  decode_cave(..., fixed={13: STATE_BASE}) resets the register file to the fixed values at every function start, label
  and rts, so the linear decode resolves ST-> addresses as before (checks 4.16 BUILD_ID, 4.10a-c stack, 2.0b). The
  WP6 review (firmware/review/addresses.py) fixes r13 per main-cave function the same way.
- Emulator: cavemu.call() enters a function with r13 = STATE_BASE and checks r13 on return. cave_call (through the
  trampoline) sets r13 to a marker and checks it comes back.

## N8. Bit-identical to 3.1 below 40 km/h

Argument: with v <= 80, k_q15 = sat((v - 80) x 1093, 0, 2^15) = 0, so trim_app = 0 and the return value is
theta16 x A_PER_M16, which is 3.1's. Wire THETA is theta16 + rtz(0, 8) = 3.1's. Learning needs v >= 110, so the trim
word does not move either. Neither stage_trim nor theta_none touches anything outside the trim words. The page cycle
is the only other change: the second LOOP slot carries TRIM 0, LEARN 0.

Checked (spec30/tests/test_rev27.py):
- test_p1_below_40_is_31_on_every_low_speed_31_golden: every V5.1 golden (tests/golden/rev31, frozen) whose speed
  word never exceeds 80, replayed with P1 on. Every tick is 3.1's (reasons, slots, stock writes, refusals, fast-frame
  bytes 0-6 with THETA), apart from IDENT's BUILD, the fast checksum (0x219) and the TRIM slot, which shows TRIM 0 and
  LEARN 0. That is 60 scenarios or more and more than 1000 TRIM frames.
- test_p1_tick_identity_below_40 (one per golden): on every 5th tick at or below 40 km/h, the spec with P1 and without
  it (law32pre) run one tick from the same memory, with the trim word set anywhere in +-1 deg or corrupt (0x7FFFFFFF).
  Outputs, stock writes and the whole state block apart from the trim words (and 0x6B3 on a TRIM frame) are equal.
- test_r32_only_the_fast_checksum_changes (under law32pre) and test_r32_off_is_31_on_every_31_scenario as before.

## N9. Vectors, controls

- **Goldens** (tests/golden/rev27, regenerated: the page cycle changed in every scenario that sends 0x6B3). There are 7
  new P1 scenarios. p1_learn: 100 km/h with an SAS offset learned. p1_gates: each quiet condition broken in turn.
  p1_clamp: the trim word poked to 0x00FF0000 and to -(17 << 16), clamped on read. p1_ramp: 30 -> 70 -> 30 km/h with a
  learned trim, so k(v) rises and falls. p1_low: 30 km/h with a 1 deg trim word, nothing applied. p1_unlatch: stock
  frames, STANDBY, a mismatch unlatch without a fault and a STATE_FAULT re-init, each clearing the trim. p1_monitor: a
  1 deg trim with the SAS drifting, dropped by the drift monitor on the raw theta.
- **Spec controls** (P1_CONTROLS; each breaks its golden, and each with its fault switched off is the spec):
  P1WrongApplySpeed (k from 20 km/h) on p1_low, P1NoClamp on p1_clamp, P1MonitorTrimmed (both monitors on the
  trimmed theta) on p1_monitor, P1NoUnlatchReset on p1_unlatch.
- **Firmware mutants** (firmware/neg/apply.py --rev32): neg_r32_trim_apply_20, neg_r32_trim_no_clamp,
  neg_r32_trim_monitor and neg_r32_trim_no_reset. Each is killed on its golden by the emulated mutant
  (tests/test_neg_direct.py, 47 passed) and is on 8.2's ladder (proof/build_neg32.sh: 235 mutants, 25 not applicable,
  as 3.1).
- **Emulated** (cave b83708f0, firmware/emu/ticks.py --golden-only): 152 goldens, 326970 ticks, and the 14 seed
  goldens (22800 ticks). 0 spec mismatches and 0 golden mismatches. Max stack 360.
- **Spec suite** REV27=1: 683 passed, 66 skipped (the skips are the per-golden identity test on goldens with no tick
  at or below 40 km/h).

## N10. Evidence on logged drives and in closed loop

- **The 19 review drives** (work/p1_evidence/drive_replay.py --emu --carry): each logged V5.1 tick is replayed through
  the spec's stage_feedback and the emulated cave's, word for word: 0 mismatches over 5.96 M ticks (1.6 M of them
  learning). The reference is
  pinned to the logged THETA (the car's own latch) after every gap. The trim carries across STANDBY and stock-frame
  gaps, as the firmware's reference does, and is cleared after a gap with reason 6 or 9. Results: lane offset at
  >= 60 km/h 0.078 -> 0.024 m (weighted by time), worst drive 0.218 -> 0.065 m, as the review's floating-point model
  predicted (0.024, worst 0.046). The applied trim is 0 at or below 40 km/h on every drive. Clearing the trim at every
  gap instead (no --carry, pessimistic) gives 0.078 -> 0.039 m. The replay's own mismatch monitor (raw theta, as
  V5.1) dropped the reference 3 times over the 19 drives.
- **Closed loop** (work/p1_evidence/closedloop_trim.py; the emulated cave of TEST image 64d140e7 in rev4 Loop2 on
  v2_nom, with the spec as witness and the C4 limits on the emulator). Cases: hold, 3 deg steps and a 2 deg 0.3 Hz sine
  at 100 km/h; a 35 -> 60 -> 35 km/h ramp with a 1 deg sine; each with the trim word held at 0, +1 deg and -1 deg from
  2 s (a 1 deg step in one tick, worse than learning can make) and free. Results: 0 spec mismatches, 0 C4
  violations, no TRACK_FAULT, no fault, no steering lost, mismatch counter 0 throughout. AT_LIMIT duty is within 1.5
  points of the trim-0 run. On the ramp the applied trim moves at most 0.10 deg/s and is 0 at or below 40 km/h.
  With an EPS - SAS offset of +-0.8 deg (Loop2 ref_offset) at 100 km/h, the trim held at 0 (3.1's behaviour) leaves
  0.75-0.81 deg of SAS error, and the free trim learns -0.77 / +0.77 deg and the error falls to 0 (at the SAS
  resolution).
- **Panda.** mazda_angle.h reads only the fast frame's flags and counter, never THETA; its angle limits use the SAS
  (0x082). Its margins do not depend on the trim.

# V6 (BUILD 0x16)

V6 has its own spec folder: `spec60/ERRATA.md`.
