# Wire protocol M1, telemetry layout 5: in-EPS angle steering, KSD5 revision 3.2 (draft)

Status: specification (WP3 revision 2.5 draft, 2026-12-07). Nothing here has run on a car; nothing here is ready for a
car. Revisions 2.2-2.4 (spec22/ to spec24/, BUILD 0x04-0x06) stay frozen; this folder is selected with EPS_SPEC_DIR.
**Revision 3.2** (V5.2, BUILD_ID 0x14, LAYOUT 5; ERRATA.md "Revision 3.2"): no layout or calibration layout change.
**P1, the THETA trim** (ERRATA N6-N10, owner session sign-off 2026-12-17): the EPS learns SAS - theta on quiet ticks
at 55 km/h and above (tau 10.08 s, at most 0.05 deg/s, clamped to +-1 deg) and adds it to the law's theta with a
speed weight k(v) that is exactly 0 at and below 40 km/h and 1 from 55 km/h; the latch, the mismatch and drift
monitors and the engage gate keep the raw theta. THETA on the wire is the law's (trimmed) theta; page 4 (TRIM, in the
second LOOP slot) carries the learned trim and LEARN. State words trim_q16 0x0BC, trim_app 0x0C0, trim_learn 0x0C2;
STATE_USED 0x0C4. The fast feedback frame ("0x6B2" in this document) goes out on **0x219** instead of 0x6B2:
a standard ID below the panda's radar race holds (extended, base 0x21A) and below most of the bus, where 0x6B2 was the
lowest-priority ID on it (section 3, "The fast frame's ID"). The cave changes one constant (the checksum's ID) and the
builder one stock ROM halfword (the transmit ID table, 0x42C78: 0x1AC8 -> 0x0864). 0x6B3 stays. Receivers tell 3.2 from
3.1 by BUILD on page IDENT and take each build's fast frame on its own ID only (3.1: 0x6B2, 3.2: 0x219); the
calibration is 3.1's (cal_target_r9c, CAL_ID 0xFA90).
**Revision 3.1** (V5.1, BUILD_ID 0x13, LAYOUT 5; ERRATA.md "Revision 3.1"): no wire change, no state or calibration
layout change. The feed-forward is saturated to this tick's dlim as well as A(v); the tracking self-check counts a
wrong-way push double only beyond the feed-forward's own push away from r, and holds its counter while the slew
limiter brings the output round toward r; the integrator unwinds 4 times as fast against an opposing error above
2 deg and is cut to 100 output units when the reference crosses zero faster than v_freeze. Receivers tell 3.1 from
3.0 by BUILD on page IDENT. Its calibration is cal_target_r9c (CAL_ID 0xFA90, owner session sign-off 2026-12-15);
cal_target_r9b (0x13B7) is unchanged.
**Revision 3.0** (V5, BUILD_ID 0x12, LAYOUT 5; calibration unchanged, cal_target_r9b / CAL_ID 0x13B7; design and
evidence in v5_2026-12-13/PLAN.md): (F1) the reference latches on the SAS mean (section on the angle reference);
(F2) the stall term S in stage_loop: with the wheel still (|w_op| <= STALL_W), |e| >= STALL_E_A and the outer loop
out of range (w_ref at sign(e) x w_ref_max), S grows by
STALL_STEP a tick toward sign(e), else falls by STALL_DECAY; 0 at once on a sign change of e or any hand, gain, latch,
assist or taper freeze; cut every tick to 0 <= sign(e) x S <= dlim - sign(e) x D, so D + S never passes dlim the way
of e. Predictive release (owner 2026-12-14): a tick on which the reference is closing on the wheel (rate c = -sign(e) x v_q8 > 0) and |S| x c x STALL_LEAD (8) >= |e| x 256 x rl_release_d is not a stall, so S decays before the reference reaches the wheel; a slow return (tester Y) keeps S. D_PRE includes S. The integrator is frozen while S is on. After a stall (s_fall: set while S is on, cleared once the slot equals the request) the slot may fall toward the request at the release step (fall_fast, the slew monitor's toward-0 line). (F4) 0x6B3 byte 1 bit 3 AT_LIMIT. State 0x0B5 s_fall, 0x0B6 stall_s, 0x0B8
latch_sum; STATE_USED 0x0BC. Every limit (d_max, stock table, slew, release) is 2.9's.
**Revision 2.5** (section 2.7 has all of it; no control-law change): a second hook, the engage-seed routine on literal
0x48C00, shortens the stock 3.0 s engage debounce after a stop in angle mode only (owner exception, DECISIONS.md
2026-12-07); calibration v6 (seed_n and its complement, 4128 bytes); lock 484 deg / cap 470 deg settled (owner); the
control rev5 calibrations, owner-confirmed values pinned in confirmed_cals.py; a reported CALL_GAP call always
disarms (car-port finding, 3.3); the telemetry counter rule restated for receivers (3); the inert release bound as one
named rule (consts.inert_release_bound_ms); what 0x241 shows in angle mode (2.7); BUILD_ID 0x07. LAYOUT stays 4.
**Revision 2.5.1** (ERRATA.md; cave code change, so BUILD_ID 0x08; no layout or calibration change): the state
check and the before-use steering words run on every call whose entry state may steer (mode_class, armed or steering
not 0), and state_ok also requires that stock mode is neither armed nor steering (2.6, goldens `ticks_mode_class_flip`
and `ticks_flag_flip`); ref_m16 and the fault word are bounded where they are used on calls the check does not cover
(2.6, golden `ticks_word_poke`); three receiver rules R1-R3 (3); STEER_WORDS is 44 words, not 41 (2.6, cycle estimate).
**Revision 2.5.4** (ERRATA.md "Revision 2.5.4"; cave code change, so BUILD_ID 0x0B; no layout or calibration change):
a 0x6B2 that can_transmit refuses because the previous 0x6B2 is still in its mailbox hands its counter and page back,
so the next pair carries the same counter and the wire sequence stays continuous (3.0, golden `ticks_tx_refused`).
This replaces the 2.1 rule "a refused frame changes no cave state" for that one case.
**Revision 2.6.0** (ERRATA.md "Revision 2.6.0"; loop law change R8, so BUILD_ID 0x0C and CAL_VERSION 7; no wire
layout change): IDENT page byte 4 reads 0x0C. Receivers pin BUILD and CAL_ID, so they refuse a 2.6.0 image until both
are added. Telemetry fields are unchanged in meaning; D_PRE and I come from the new law.
**Revision 2.6.1** (ERRATA.md "Revision 2.6.1"; no wire layout change): a target-rate feed-forward, D += ssat(kv(v) x
v_q8 >> 16, kv_sat) after the feed-forward cap (2.5 P2), so it is not counted against F(v); calibration v8 (kv_q16
s32[6] and kv_sat s32 after ffcap_d, 4156 bytes). BUILD_ID stays 0x0C (lead's instruction), an exception to the rule
in 5 that any cave code change bumps it: a 2.6.0 cave refuses every v8 block and a 2.6.1 cave every v7 block, so a
running image's (BUILD 0x0C, CAL_ID) still names one code and one calibration as long as no v7 and v8 block share a
CAL_ID; receivers keep the two lists disjoint (checked for the blocks that exist). D_PRE includes the kv term.
**Revision 2.6.2** (ERRATA.md "Revision 2.6.2"; no wire layout change, no calibration layout or value change): the
w_op low-pass is a 12-tap FIR on the raw motor-speed history (finite memory; the window is primed with the current read
on every loop reset), and the cross rule ffcap_le_auth counts kv_sat at knots where kv_q16 > 0. BUILD_ID stays 0x0C
and CAL_VERSION stays 8 (lead's instruction): 2.6.1 never left the bench (its only image, 7a4dce3f, is a TEST image),
so the build-12 identity means 2.6.2 from here on. Unlike the 2.6.0 / 2.6.1 exception, the two caves accept the same
blocks, so (BUILD 0x0C, CAL_ID) does not tell a 2.6.1 image from a 2.6.2 one: only the cave bytes (the proof suite's
P0 pins the 2.6.2 cave sha and refuses the 2.6.1 cave 07c4b2d4) do. No 2.6.1 image may leave the bench. A v8 block
that 2.6.1 accepts and 2.6.2 refuses (it breaks the kv term of ffcap_le_auth) is CAL_INVALID on 2.6.2.
Revision 2.4 answers
the red team (verify/redteam/REPORT.md): the cave detects call gaps it did not predict and treats them as predicted
ones (reason 12 CALL_GAP), counts staleness in wall-clock time, restarts its rate-limit reference from the delivered
output when it forces the stock fade, bounds every calibration word (validate_cal and, in the cave, a range check at
init and on every call plus a rolling sum), checks its state words every call (reason 13 STATE_FAULT), adds the cap
slope rule, and moves to BUILD_ID 0x06 and CAL_VERSION 5 (same layout, 4124 bytes, LAYOUT 4 unchanged). Section 2.6
has all of it. Revision 2.3 adds the output authority table A(v)
and the feed-forward cap F(v) (2.5), calibration v4 at 0x4E000, the speed margin 4 counts (2.1, Speed), telemetry
layout 4 (AUTH_CLIP in 0x6B3 byte 1 bit 3, SHAPER_CLAMP moved to page MOTOR byte 6, 3.2), BUILD_ID 0x05, and folds
the six 2.2 errata into the text (2.1 Speed, 2.5). The command frame 0x243 is
unchanged from revision 1; the feedback frames are layout 3 (section 3; what moved is listed in 3.4). Revision 2.1
added the closing frame (3.3), the transmit path (3.0) and the receiver wording (3). Revision 2.2 adds page SPEED
and LAYOUT 3 (3.2), two counter-0 frames per restart (3), reason 11 SPEED_INVALID (4), the jump budget (2.1), the
jerk-limited reference rate (2.3), sender rules for the 0x243 counter and for panda blocks (2.4) and BUILD_ID 0x04. Constants live in `consts.py`; the integer
reference is `angle_ref_mazda.py`; worked frames are `tests/golden/frames_m1.json` and `tests/golden/sign_example.json`.

Tags: [read] stock image / listing, [emulated], [fitted] logged drives, [inferred], [open], [decision] (WP3 choice).

## 1. Signs (read this first)

There are two sign conventions. Every quantity below names its own.

| quantity | where | sign | tag |
|---|---|---|---|
| target (M1 frame) | 0x243 P+8[1:0]:P+0xA, 0.1 deg | **0x082 sign** (openpilot `steeringAngleDeg`, left positive) | [decision] |
| 0x082 STEER_ANGLE, 0x086 angle 1, SAS 0xFFF8A15E | CAN / RAM | 0x082 sign | [read] 0x086 carries `-0xFFF8434C` (0x28716 `neg` at 0x28724) |
| motor angle 0xFFF8434C, absolute 0xFFF8431C | RAM, 1/16 deg | **native = minus 0x082 sign** | [read] 0x28724, 0x2872E |
| motor speed 0xFFF8406A | RAM, 0.1245 deg/s | native (positive while 0x434C rises) | [read] neg at 0x28740; [fitted] vs d(0x082)/dt; [emulated] lead bench |
| driver torque 0xFFF84284, LPF 0xFFF8500C | RAM | native; 0x240 STEER_TORQUE_SENSOR is its negation | [read] neg at 0x28738 |
| LKAS output 0xFFF85038 | RAM | native; 0x241 LKAS_EFFECTIVE = -0.7217 x 0xFFF85038 | [read] 0x28748, 0x22D90; [fitted] logs; [emulated] lead bench |
| slot 0xFFF85094 | RAM, written by the cave | native: positive slot -> positive 0xFFF85038 -> 0x434C rises -> 0x082 falls | [read] for the chain to 0xFFF85038; wheel direction [emulated] (bench plant fit) + [inferred] (stock override compares raw signs) |

The spec's internal angle `theta`, rate `w_op`, torque `T_op` and loop output `D` are all in **0x082 sign**: the cave
negates the native inputs once at intake (`theta = -(0x434C - ref) x 10`, `w_op = -0x406A`, `T_op = -0xFFF8500C`) and
negates once at the output (`slot = -D x 1024 / G`). The firmware's own convention (theta = 0x434C - ref, positive
slot increases it) is the same physics with every sign flipped; the wire angle is minus that theta.

Signed worked example (`tests/golden/sign_example.json`, hot test calibration): wheel at 0x082 = 0.0 deg, target
+5.0 deg. Error e = +800 A, D > 0, slot = -8, -31, -54, ... (native, negative). lkas_output gives 0xFFF85038 < 0, so
LKAS_EFFECTIVE > 0, 0xFFF8434C falls and 0x082 rises toward +5.0.

## 2. Command frame 0x243 (openpilot -> EPS, 100 Hz)

An M1 frame is a normal 0x243 with LKAS_REQUEST held at 0x800 (zero torque) and the two spare 12-bit fields reused.
Field extraction is cam243_parse 0x481C6 [read]; DBC bit numbers are Motorola (`start|len@0`).

| byte | bits | P field | content in an M1 frame | DBC (new signal) |
|---|---|---|---|---|
| 0 | 7:4 | P+0 | CTR, increments | `CTR 7\|4@0+` (existing) |
| 0-1 | 3:0, 7:0 | P+2 | LKAS_REQUEST = **0x800** exactly | `LKAS_REQUEST 3\|12@0+` (existing) |
| 2 | 7:0 | P+4..6 | as the torque path sends today: 0x00 | existing |
| 3 | 7:6 | P+7 | 0 (ERR_BIT_2 = bit 30 = 0) | existing |
| 3 | 5:2 | P+8[11:8] | **marker 0x5** (stock camera and today's openpilot: 0x8, i.e. BIT_1 = 1) | `ANG_MARKER 29\|4@0+` |
| 3 | 1:0 | P+8[7:6] | **mode**: 1 STANDBY, 2 DRIVE; 0 and 3 = protocol error | `ANG_MODE 25\|2@0+` |
| 4 | 7:4 | P+8[5:2] | reserved, must be 0 | `ANG_RSVD 39\|4@0+` |
| 4-6 | 4[3:0], 5, 6[7:6] | P+8[1:0], P+0xA | **target**, signed 14 bit, 0.1 deg, 0x082 sign and zero, -8192..8191 | `ANG_TARGET 35\|14@0-` (0.1,0) |
| 6 | 5:4 | P+0xC | 0 (ANGLE_ENABLED = bit 52 must be 0: stock acts on it) | existing |
| 6 | 3 | P+0x13 | as today: 0 | existing |
| 6 | 2:0 | - | 0 (not parsed) | - |
| 7 | 7:0 | P+0xD | checksum | `CHKSUM 63\|8@0+` (existing) |

Checksum [read 0x48342-0x483C2; fitted on 14795 sent + 546 received logged frames, all match]:

```
ctr = b0 >> 4; req = (b0 & 0xF) << 8 | b1; P7 = b3 >> 6
P8 = (b3 & 0x3F) << 6 | b4 >> 2; PA = (b4 & 3) << 10 | b5 << 2 | b6 >> 6; PC = (b6 >> 4) & 3; P13 = (b6 >> 3) & 1
chk = ~(b2 + (req >> 8) + ctr + req + ((P7 & 3) << 4 | P8 >> 8) + P8 + (PA >> 6) + ((PA & 0x3F) << 2 | PC & 3) + P13) & 0xFF
```

Worked frames (all from `frames_m1.json`):

| frame | hex | P+8 | P+0xA | meaning |
|---|---|---|---|---|
| standby_zero | `18000015000000b1` | 0x540 | 0x000 | ctr 1, STANDBY, 0.0 deg |
| drive_pos | `28000016001ec083` | 0x580 | 0x07B | ctr 2, DRIVE, +12.3 deg |
| drive_neg | `380000160f8e0054` | 0x583 | 0xE38 | ctr 3, DRIVE, -45.6 deg |
| drive_max | `4800001607ffc032` | 0x581 | 0xFFF | DRIVE, +819.1 deg (EPS clamps) |
| drive_min | `580000160800006b` | 0x582 | 0x000 | DRIVE, -819.2 deg (EPS clamps) |
| err_mode3 | `780000170000002b` | 0x5C0 | 0x000 | protocol error |
| err_angle_enabled | `9800001600001068` | 0x580 | 0x000 | protocol error (P+0xC = 1) |
| stock_marker_req | `a801001600000067` | 0x580 | 0x000 | marker, req 0x801: a torque frame, stock handles it |
| today_torque | `b9a0002002000023` | 0x800 | 0x800 | today's openpilot torque frame |

### 2.1 Acceptance rules (what the cave does with a frame)

- A frame is **good** only if, this tick, stock set rx flag P+0x14 bit 0x40, error flags P+0x12 & 0xC0 are clear
  (0x40 bad checksum, 0x80 repeated counter) and the counter differs from the cave's own last good counter. Fields of
  any other frame are ignored: stock writes P before checking anything [read], so stale and bad fields sit in P.
- Classification is updated only by good frames. `req != 0x800` or marker != 0x5: **stock frame**. The cave writes
  nothing outside its RAM block, drops any authority (instant), disarms, clears faults.
- Marker 0x5 and req 0x800: **angle mode**. mode not 1/2, reserved != 0 or P+0xC != 0: PROTOCOL fault (latched).
- STANDBY: clears latched faults, arms, takes the target as the last accepted one. No steering, slot 0.
- DRIVE steers only when armed: a good STANDBY since init, since stock frames, since any fault, since any tick with
  a stock exit (LKAS state != 6, variant not 1..4, fault word & 0x600), and since any call gap. Otherwise
  MODE_SWITCH_PENDING.
- **Call gaps.** The cave runs only when lkas_step takes the output path (D[1] 0xFFF85C21 == 1, or fade state
  0xFFF85055 != 0, or 0xFFF8505D != 0 at 0x48AEC) [read]; otherwise it is not called, possibly for minutes, while
  frames keep arriving. **Which stock exits make a gap** (revision 2.2, firmware REPORT 6.3) [read 0x4B416, 0x49004]:
  every exit from state 6 sets a new LKAS state and a fade command C21; lkas_output copies C21 into the fade command
  0x5054. C21 = 0 (every exit except one) starts fade state 3, a ramp (ROM 0x5661A), so the predicate stays true:
  **no gap**; the cave stays called, sees LKAS state != 6 (STOCK_INHIBIT, disarm) and releases the slot with
  `release()`, while stock fades its own term. The one exception is the hard-fault class (flag 0x5C85 bit 3 from
  0x4B84E: state 7, C21 = 2): fade state 0, gain 0 at once, the predicate goes false on the next tick and
  lkas_reset_ctrl writes the slot 0 (0x487EC), a one-tick drop to 0, the same step stock makes with its own LKAS
  torque on that exit [emulated: stock -1405 -> 0, test image +244 -> 0 in one tick, 0x50DE the same in both]. The
  cave predicts that gap on the exit tick and sends its closing frame (3.3). [open: the paired injections with a
  non-zero slot at a real stock exit had not finished in WP6] The cave evaluates the same predicate on its own tick (all three bytes are final by then) and,
  when the next tick will skip it, returns to stock mode: disarmed, faults and counters cleared, last counter
  forgotten, rate-limit reference 0. After a gap nothing steers before a fresh STANDBY and then a fresh DRIVE, and no
  pre-gap target is used. All counters (stale, since-accept, telemetry) count cave ticks only.
- DRIVE target gatekeeper (revision 2.2 budget): every called tick adds jump_row[v] (A) to a budget capped at
  25 x jump_row[v]; a DRIVE target is accepted if |target - last accepted| <= max(budget, jump_row[v] x min(ticks since
  last accept, 25)) and the step is then spent from it. STANDBY, a law-latched accept and a gap empty the budget.
  jump_row is panda's per-frame lateral-jerk delta + 0.1 deg (at the speed floor, 2.3), so a panda-legal stream is
  never rejected even when frames bunch: a catch-up burst after a host stall spends budget saved while frames were
  small (2.1 reset the allowance on every accept, F4). Worst accepted travel in any 100 ms (25 ticks) at a constant
  speed: 49 x jump_row[v], the same as 2.1; the largest single step: 25 x jump_row[v], as 2.1, but now also reachable
  while streaming (2.1 only after 100 ms without an accept). Rejected targets are held; 3 rejects in a row: JUMP
  fault (latched). 2.2 accepts every frame 2.1 accepts.
- No good frame for 25 ticks (100 ms) in angle mode: STALE fault (latched).
- **Speed** (revision 2.2): while 0xFFF8A168 != 0 (stock's speed writer 0x23C2E: speed status lost, the 100 km/h
  substitute, or the supply window), reason SPEED_INVALID: not latched, stays ARMED, slot released, loop reset; the
  first trusted tick re-engages with the authority ramp. The rows are indexed by 0xFFF8A13E (the slewed speed).
  - Source (2.2 erratum E1, now in the text): the EPS speed buffer 0xFFF8ABE4..7 is 0x202 ENGINE_DATA bytes 0-3;
    byte 1 bits 1:0 are the status 0xFFF8A152 and bytes 2-3 the raw speed 0xFFF8A05E, the same 0.01 km/h field panda
    reads [emulated, read rx 0x22602 -> 0x3D1A2 / 0x3D1D0]. consts.py's comment is corrected.
  - **Margin 4 counts** (revision 2.3, was 7): the rows are generated at v - 4 counts (2 km/h). Same message, so no
    source offset; what remains is panda's 6-sample minimum against the EPS up-slew (0.06 s x 17.5 km/h/s = 1.05 km/h)
    plus the conversion (0.06 km/h): 1.11 km/h = ceil(2.22) = 3 counts [inferred from read constants], plus 1 count
    while the slew-bypass bit 0x34924 is [open]. Rows at 10 / 15 / 20 / 30 m/s, 2.2 -> 2.3: clamp 162.3 -> 147.3,
    65.7 -> 62.0, 37.4 -> 36.0, 19.3 -> 18.9 deg; jump 288 -> 256, 128, 80, 48 A per tick (unchanged above 15 m/s);
    rate 217.6 -> 192.0, 89.6, 51.2, 25.6 deg/s. Every row stays at or above panda's limit at the lowest speed panda
    can hold (tested for margins 3 and 4; 0, 1 and 2 fail).
  - Readers (2.2 E3): 0xFFF8A168 has no direct-reference reader, but stock reads it through base 0xFFF8A166 + 2 at
    0x2B7D2, 0x2E1C6 and 0x4B792 [emulated]. The cave only reads it.
  - Latency (2.2 E4): 0x202 silence sets 0xFFF8A168 only through the bit-22 timeout, about 1.0 s after the last frame
    [emulated]. For that second the flag is 0 and the cave steers on the held speed, as stock does with its own
    torque. openpilot's own check ends DRIVE first (about 150 ms); panda blocks it only after 1-2 s.
  - Substitute (2.2 E5): at the 250-call substitute stock leaves LK state 6 for 7 itself, so SUBST with steering lasts about
    one tick before STOCK_INHIBIT [emulated].
  - Meaning (2.2 E6): 0xFFF8A168 == 0 means "no reason to distrust the speed this tick", not "a speed frame has been
    received": it reads 0 from 0.22 s after reset, before the first 0x202 [emulated]. Nothing in the cave relies on the
    stronger reading; the cave is not called outside LK state 6.
- **Angle reference and cross-check** (revision 2). The reference latches from 0x431C after `latch_ticks` consecutive
  ticks with |0x431C - SAS| <= latch_tol16 **and** |0x406A| <= latch_w_max (wheel still). Until then reason
  ANGLE_INVALID and REF_LATCHED = 0: some drives latch seconds after the first LKAS tick. A tick counts toward
  ANGLE_MISMATCH when |THETA - SAS| > mm_tol16 + rtz(mm_kw_q16 x |0x406A|, 16) + rtz(mm_kt_q16 x |0xFFF8500C|, 16)
  (1/16 deg); an invalid SAS **holds** the count (neither counts nor resets); mm_ticks in a row unlatch the reference
  and, in angle mode, latch ANGLE_MISMATCH. With mm_kw = mm_kt = 0 and latch_w_max = 32767 this is revision 1's flat
  check. cal_first_drive: 6 deg + 20 ms of wheel rate, 10 ticks; latch 1.5 deg at <= 5 deg/s.
  Revision 3.0: on the latch tick THETA is set to -0x431C plus the rounded mean of SAS - (-0x431C) over the first
  LATCH_AVG_N (16) agreeing ticks, so the reference starts on the SAS the host steers by (no mean with
  latch_ticks < 16). latch_tol16 stays the plausibility gate.
  Revision 3.2 (P1, ERRATA N6): the latch, this cross-check, the drift monitor and the engage gate all read the raw
  theta (THETA in this paragraph is the raw one). The law, the feed-forward, the stall check, TRACK_FAULT, the reset
  pin, ASSIST and the taper read theta_law = theta + k(v) x trim. Every unlatched path clears the trim.
- Gate-to-zero (and law gain 0) write `release(previous slot)`: 0 when `rl_release_d` = 0 (no named calibration uses that; all use a ramp); with
  `rl_release_d` > 0, |slot| falls by exactly `rl_rel_slot` per tick (rl_release_d in slot units, rounded **up**, so
  never slower than calibrated at any G), never changes sign and never grows. CAL_INVALID is always instant.
  validate_cal refuses a calibration whose worst law-plus-ramp time exceeds 250 ticks (REPORT.md 4.5). A stock (torque)
  frame arriving mid-steer switches to stock mode and the cave writes nothing, so stock's own fb_term value (0) is
  consumed at once, whatever `rl_release_d` is.
- Faults latch until a good STANDBY frame. Expected openpilot sequence: STANDBY with the current wheel angle as target
  until a 0x6B2 shows `ARMED` = 1 and `REF_LATCHED` = 1 (FAULT = 0), then DRIVE; back to STANDBY (or a torque frame)
  to let go.

### 2.3 Reference rate (revision 2.2)

The shaped reference moves at most min(shaper_rate_max, rate_row[v]) per tick. rate_row comes from the same
constants and speed floor as jump_row: panda's per-frame delta d (3.6 m/s^3 lateral jerk, panda's curvature-to-angle
conversion, vehicle_speed.min - 1 m/s) at the lowest speed panda can hold while the EPS reads v, times panda's
sustained frame cap 128/s (rt_angle_rate_limit_check: 32 frames per 250 ms), rounded up in Q8, capped at 250 deg/s.
So the reference is never slower than any target panda passes, sustained, and an override release or an engagement
offset closes at the jerk-limited rate (25.6 deg/s at 30 m/s), not at 250 deg/s. Acceleration stays 1250 deg/s^2
at every speed. One exception, toward zero only: if the speed rises so the clamp row falls under the reference, the
clamp backstop cuts the reference to the clamp in one tick (the reference is never outside the clamp).

### 2.5 Output authority A(v) and feed-forward cap F(v) (revision 2.3)

Source: control/rev3 REPORT 9.1, 9.4, 9.5 (proposals P1, P2) [decision rev 2.3 for the mechanism; the table values are
calibration, owner confirmation pending].

- **Tables.** `auth_d` (A) and `ffcap_d` (F), s32[6] in output units (0.7217 counts), on the gain tables' speed axis
  (raw 0 / 40 / 80 / 120 / 160 / 240 = 0 / 20 / 40 / 60 / 80 / 120 km/h). Same knots as the gain tables because both
  rev3 proposals were fitted on those knots and the firmware already has the axis; no reason found to differ.
- **Interpolation** (`interp_floor`, both tables): exactly the knot value at a knot; between knots, from the LOWER of
  the two knot values plus floor(|rise| x frac), frac = (distance from that knot) x floor(2^16 / knot spacing) >> 16.
  Never above the straight line between the knots, less than 2 units below it, never below the lower knot. The gain
  tables' `interp` (from the left knot, rounded toward zero) would round a falling segment **up** past the line, so
  it is not used for caps (negative control AuthRoundsUp).
- **P1, where it acts.** d_lim = min(d_max, stock limit, A(v)), computed once per steering tick before the loop. It
  is the existing saturation of D (P + I + D-term + feed-forward, after the sum) and the existing pre-slot saturation,
  so the anti-windup (`d_sat != d` freezes the integrator) sees A exactly as it sees the stock limit. Nothing is added
  after the rate limiter: a falling cap is followed through the rate limiter at rl_d per tick, never stepped (negative
  controls AuthAfterRateLimit, AuthOutsideAntiWindup). The release path starts from the last written slot, which is
  inside the cap, and only falls.
- **P1 properties** (tests/test_properties._stock_lim_ok, every steering tick, every random sequence and calibration):
  (a) the pre-slot value |x| <= floor(exact A(v)), min'd with d_max and the stock limit; (b) |slot| <= slot(d_lim), or
  |slot| == |previous| - rl_slot (falling at the full rate toward it); never growing while above it. The literal
  "|output| <= A(v) on every tick" cannot hold for every input: the speed is an input, and A can fall faster than rl_d
  per tick. cal_fd_v3's 20-40 km/h segment falls 20.8 units per raw count; at the EPS down-slew (0.28 raw per tick)
  that is 5.8 units/tick against rl_d 5, so under full braking through that segment the output lags the cap by up to
  0.8 units/tick (golden auth_knot_transit) [inferred]. cal_target_v3's steepest (17.3 units/count) falls 4.85
  units/tick: it keeps up. A validate rule "slope x down-slew <= rl_d" would make (b) the literal property; proposed,
  not adopted (it would refuse cal_fd_v3 as written).
- **Only tightens.** validate_cal: 1 <= A <= d_max at every knot. A default (None) is d_max at every knot. With every
  entry >= min(d_max, stock table maximum 1724) A never binds: byte-identical on every 2.2 vector (tested with A = d_max,
  A = 1724 and random entries above it).
- **P2.** With FLAG_FF_CAP (flags bit 1) set, the feed-forward sum (KS x reference rate + KF term) is saturated to
  +-F(v) before it is added to P + I + D. Revision 2.6.1: the kv target-rate term is added after this cap, with its
  own saturation kv_sat; F(v) does not bound it, the saturation of D (dlim) does. Revision 2.6.2: per knot
  F + kv_sat <= A where kv > 0 (cross rule ffcap_le_auth); between a knot with kv > 0 and one with kv = 0 the sum is
  not bounded by A(v) (spec stage_ff docstring), dlim still is. validate_cal: 0 <= F <= A per knot; unknown flag bits refused. Flag clear:
  F is ignored, byte-identical. A flag rather than "F large means no-op" because F <= A <= d_max, and the feed-forward
  can exceed d_max before the sum is saturated (golden ff_clip: |FF| up to 4892 against d_max 2208), so no table value
  is a no-op there.
- **Telemetry.** 0x6B3 byte 1 bit 3 AUTH_CLIP: D saturated and A was strictly below min(d_max, stock limit) this tick.
  STOCK_CLIP is set only when the stock limit binds and A does not (a tie reports the older limit, so a no-op A never
  shows). D_SAT as before (any of the three). SHAPER_CLAMP leaves byte 1 (no free bit) for page MOTOR byte 6 bit 0.

### 2.6 Call gaps, staleness, calibration and state checks (revision 2.4)

**Detector** [decision; words read]. Every call reads three stock words written once per main-loop pass whether or
not the cave runs, snapshotted at entry: TICK_T0 0xFFF8B110 (u16, TCNT_1 0xFFFF8386 at the start of the pass, 0.8 us
per count, wraps every 52.4 ms; written at 0x3C5EC; the pacer makes every pass at least 5000 counts), TICK_C50
0xFFF8B112 (u16, a 200 ms countdown 49..0, reloads at 0; 0 at boot), both in FUN_3c54a (main loop 0x3C37C) [read],
and CRC_PTR_B 0xFFF84DA4 (u32, the background CRC-32 block B pointer, +32 per pass from 0x10000 to 0x1FFE0 then back
to 0x10000, called unconditionally at 0x11D74; period 2047 or 2048 passes [read and executed, verify/stock_skip;
the write census checked here]). A call is a gap when any of:
1. TICK_C50 is not the previous call's value minus 1 (mod 50).
2. CRC_PTR_B is not the previous value + 32, or the wrap to 0x10000 from either of the last two values.
3. dt = (u16)(TICK_T0 - previous) is outside 5000..CALL_DT_MAX (10000 counts, 8 ms): a stretched pass (the red
   team's 22-29 ms stress is always a gap).
4. the cave was steering on its previous call and the fade gain 0xFFF85056 is now below full (0x400) with LKAS state
   6, fade state not 3 and no inhibit: lkas_reset_ctrl (0x48740) zeroes the fade on every skipped tick [read].
Witnesses 1 and 2 count passes (together modulo lcm(50, 2048) = 51200, 204.8 s), 3 times them, 4 is alias-free but
only for path A while steering.

Blind case [derived; tested exhaustively for 1..5000 and on the multiples of 51200]: a gap of a multiple of 51200
passes (102350 if the period is 2047) whose u16 time remainder falls in 5000..10000 counts, not seen by witness 4.
That is at least 204.8 s without a call. Golden `alias50` episode B forces the words such a gap leaves: the cave is
not steering, the next DRIVE is acted on without a fresh STANDBY, from slot 0 (the forced fade restarts the
reference from the delivered output, which stock zeroed).
Reachability of the blind case (revision 2.5, car-port finding 3) [derived from the reachability paragraph below]: in
the emulator only by forcing the witness words, as alias50 does. On a car, stock alone never leaves the cave uncalled
while it believes it is armed (path A skips are decided before the state machine; a stop or any other exit is a
predicted gap, whose reset already happened on the predicting call, so an aliased gap after it changes nothing). The
only real route is path B: a tester holding lkas_step off (CCP test word, or UDS FE10 in an unlocked extended session)
for 51200 x k passes (k >= 1, at least 204.8 s) with the u16 time remainder in 5000..10000 counts. Then the counter
continues with no restart and the receiver must not rely on a restart: its own 36 ms freshness limit has already
dropped DRIVE (no 0x6B2 for 204.8 s), and openpilot then needs a fresh ARMED frame and STANDBY_HOLD_FRAMES again.

Reachability [read, verify/stock_skip, not re-derived here]: lkas_step has one skip (r9 != 0 at 0x48C40), decided
from values before the state machine runs, so a pass that starts in LKAS state 6 always reaches the hook; stock alone
never gives "hook sees 6, skipped pass, hook sees 6". The only stock overlap is the cold-entry pass into 6, which the
previous call already predicted. The other gap, lkas_step not called at all (0xFFF8A484 bit 3 clear: the CCP test
word or UDS RoutineControl FE10 in an unlocked extended session), needs a tester on the bus; the state and the fade
are frozen there, not reset (golden `pathb_gap`, caught by the counters). The detector is kept anyway: defence in
depth, and the emulator's timing is not the real MCU's; overruns (witness 3) are a real-MCU question [open].

On every detected gap: exactly the predicted-gap reset (disarmed, faults and counters cleared, slot reference 0, so
even an idle cave forgets the stock slot value it held; telemetry restart). If the previous call was in angle mode,
armed or steering, angle mode is kept so this call's frame says why: reason **12 CALL_GAP** (overrides every reason but CAL_INVALID), slot 0, both frames at once (counter 0,
page IDENT, ARMED 0: revision 2.5 disarms after the intake of that call, so even a good STANDBY on the gap call does
not arm; 2.4 armed on it and sent ARMED 1, goldens rev24/alias50 t 200 and 670 and rev24/stress). A fresh STANDBY on a
later call, then DRIVE, is needed. The first call after magic init is never a gap (no
previous words).

**Staleness** is wall-clock: stale_cnt adds dt each call and clears on a good frame; STALE once stale_cnt >=
stale_ticks x 5000 counts (100 ms at 25). At the nominal tick this equals 2.3's call count; with slow calls it is
earlier, never later.

**Fade on (re)entry** [decision]. When the cave, steering, forces the stock fade full (state 1 seen), and the gain it
found was below full, its rate-limit reference becomes what stock delivered on the previous tick:
slot_consumed x gain / 0x400, truncated toward 0 [inferred: the fade gain scales the output, 13_angle_mode_port.md].
After any gap that is 0 (stock zeroed gain and slot), so the output rises from 0 at rl_d per tick; on a stock
re-activation from a part-decayed fade it continues from the delivered output, no step either way (golden
`fade_reentry`; 2.3 continued from the unfaded slot).

**Calibration bounds** (validate_cal, consts.CAL_BOUNDS) [decision]: every field has a lower and an upper bound, and
the derived words (spd_axis, spd_recip_q16, law slopes, ff_knee_recip_q24) have DERIVED_BOUNDS. Revision 2.5.3
(owner decision 2026-12-06): lock_a <= 490 deg, cap_a <= 480 deg, taper_zero_a <= 480 deg (2.5.2: 640 deg each), from
the measured rack stop at about 486 deg on 0x086 and 489 deg on SAS (64 events on 60 routes, both sides; control/rev4
REPORT.md section 1) [read]. They are in the cave's range table, so a sealed block past them is CAL_INVALID at init
and on the rotating check. taper_zero_a <= cap_a <= 480 already follows from the cross rules; its own bound is kept
for the range table (a single-word check). The confirmed calibrations use 484 / 470 / 470. The angle-mismatch
monitor and the reference latch cannot be switched off: mm_tol16 16..160 (1..10 deg; proven 96), latch_tol16 8..32
(proven 24), mm_ticks 1..25 (proven 10). Cap slope rule: for every segment of auth_d, |dA| x slew / dx <= rl_d, slew
the stock speed slew per tick (0.280 counts rising segments, falling speed, SPEED_SLEW_DN_Q15 [read 0x23CFE]; 0.140
falling segments [read 0x23CEA]); a slew-bypass speed step (0x34924) is not covered [open]. cal_fd_v3's 1108 knot is
lowered to 991 (the minimal change at rl_d 5); cal_target_v3 passes unchanged. `width_proof.py` bounds every checked
operation (50 sites) from the single-word ranges alone, so no WidthError is possible for any block whose words are
each in range, validated or not; the interpolation fraction is saturated to 0..Q16 (a no-op on a validated block).

**Calibration checks in the cave** (revision 2.5; 2.4 range-checked all 126 words and summed 256 halfwords on every
call, measured +2600 to +3100 cycles on every call class) [decision]: at magic init the whole block (sum and every
range; revision 2.5.2: then the cross-field rules below). Then on every call, first, while cal_state is 1:
1. before use: IO_WORDS (14 words: d_max, the intake and feedback words, g_min, g_max, rl_d, rl_release_d); on a call
   that may steer (revision 2.5.1: mode_class, armed or steering set at entry; 2.5: after an angle-mode call; the only
   calls that can steer [derived; steer() asserts it]) also STEER_WORDS (44 words
   from 34 names: 32 scalars plus spd_axis and i_max_q16, 6 each; all the steering path and state_ok read; 2.5 said 41,
   corrected in 2.5.1) and, for the 10 KNOT_TABLES, the two
   knots of this call's speed segment (and that segment's spd_recip_q16): 20 words;
2. rotation: 8 words of fw_range_table() (126 words, all every 16 calls, 64 ms; range_ix in the state block, out of
   its index space = CAL_INVALID);
3. the rolling u16 sum, 64 halfwords per call, the whole 2064-halfword block every 33 calls (132 ms).
A word out of range or a pass sum other than 0 sets CAL_INVALID for good. Bounds: any single flipped bit is detected
within 66 calls (264 ms; tested on all 4016 bits of the 126 range words while steering), well inside the 250-tick
release bound (about a quarter of it); a flip that takes a word out of range is caught before that word enters any
arithmetic (before-use set), and within 16 calls if no call reads it. Kept from 2.4: no out-of-range word ever reaches
arithmetic; single-bit detection. Given up: detection of an in-range flip goes from 17 to 66 calls, of an out-of-range
word nobody reads from 1 to 16 calls; a multi-bit change can keep the u16 sum (it could in 2.4 too). The lead's
halving (128 halfwords) was not enough for the 6000-cycle target by the estimate below, so the sum is quartered.
The scrub keeps running in stock mode (corruption found before engagement).

**Cross-field rules in the cave** (revision 2.5.2, red-team N1) [decision]: tune iteration is by calibration reflash,
so a correctly sealed block that breaks a rule validate_cal enforces between fields must not steer. At magic init only
(cal_ok, after the sum and every single-word range; flash is constant and run-time corruption is the scrub's job), the
cave checks consts.CROSS_RULES in this order, division-free (64-bit products; two ceilings by a 24-step shift-subtract)
and all-or-nothing; any failure is CAL_INVALID for good:
1. spd_axis_order: spd_axis[0] = 0 and strictly increasing;
2. spd_recip: each spd_recip_q16 = floor(Q16 / dx) (q dx <= Q16 < (q + 1) dx);
3. law_order: law_t0 < law_t1 <= law_t2 < law_t3, both gaps >= LAW_MIN_GAP (3);
4. law_slopes: law_s01_q16 = floor(((Q16 - shelf) << 16) / (t1 - t0)), law_s23_q16 = floor(((shelf - floor) << 16) /
   (t3 - t2)), numerators >= 0;
5. ff_knee_recip: 1 <= ff_knee_q8 <= Q16 (it has no single-word range) and ff_knee_recip_q24 = floor(2^24 / knee);
6. g_pair: g_min <= g_max and 32 g_min >= d_max;
7. release_bound: max(law_latch_n, ceil(Q16 / law_dn_q16)) + ceil(x / rl_release_d) <= RELEASE_BOUND_TICKS (250),
   x = (min(d_max, STOCK_TABLE_MAX) x global_scale_q16) >> 16. One ramp term at the largest reachable output in
   output units: at least validate_cal's per-G worst (release_bound_ticks), equal on every calibration source (232
   ticks; 154 on cal_low_authority) [tested, test_rev252];
8. ffcap_le_auth: ffcap_d <= auth_d at every knot;
9. cap_le_lock: cap_a <= lock_a;
10. taper_le_cap: taper_zero_a <= cap_a;
11. clamp_le_cap: every clamp_row word x A_PER_TGT <= cap_a;
12. toff_le_hi: law_toff <= law_hi;
13. cap_slope: |auth_d[i+1] - auth_d[i]| x slew <= rl_d x dx x 32768 on every segment (slew SPEED_SLEW_DN_Q15 for a
    rising segment, SPEED_SLEW_UP_Q15 for a falling one; validate_cal's cap_slope_excess as a product).
validate_cal runs the same function (consts.cross_field_fail), so the builder never produces a block the cave refuses.
Not cave-checked (validate_cal only): the per-G exact release time (needs a division per G), the rate table, the
table shapes. Values inside every single-field bound and every rule (law_hi = law_t3 = 768) are accepted by
validate_cal and the cave alike; cap = lock = taper_zero = 640 deg was accepted in 2.5.2 and is refused by the 2.5.3
bounds below. Cost: init calls only, measured in ERRATA G2.

**With an invalid calibration (cal_state != 1) no calibration word enters arithmetic** (revision 2.5, firmware
finding: 2.4's reference raised WidthError in the intake on stale_ticks and in the monitor on mm_tol16 / mm_kw_q16 /
mm_kt_q16 while the C wrapped). Then: the intake keeps the jump budget 0, does not evaluate staleness (stale_cnt
still counts), still classifies the frame (mode, PROTOCOL, a STANDBY arms as before), and neither accepts nor counts a
DRIVE step; the feedback makes no latch attempt (latch_ctr 0) and, if latched, computes theta but holds the mismatch
count; the gate gives reason 10 CAL_INVALID, slot 0 at once, telemetry as usual (it reads no calibration word except
CAL_ID, which is sent as stored). Property (tests/test_rev25): no WidthError for any block content: every range word set
to 7 corner values at run time (882 cases) and 60 random or corner blocks at init; golden `ticks_cal_extreme`
(stale_ticks and mm_tol16 INT_MAX, mm_kw_q16 the top bit, at once, while steering).

**Measured** (revision 2.5.1, ERRATA F4) [emulated]: a steering call without frames is about 10500 cycles, of which
the scrub is about 6930: 87 word checks at about 76 cycles each, not 12.5-16.5. The estimate below is kept as written
and is wrong by that factor; the target of about 6000 is not met by the 2.5 cave.
Revision 2.5.2 (ERRATA G2) [emulated, cost.py]: with the word checks decoded once per row, a steering call without
frames is 6511 cycles median, 7514 max (8080 max with frames; 2.5.1: 10451 / 11260 / 11907), a stock-mode call 1903
median (2.5.1: 2940), a gated call 4248 (8239). The cross-field rules run at init only: an init call is 20744-22032
(2.5.1: 19507-20944). The ~6000 target is still missed by about 500 cycles at the steering median.

**Cycle estimate** (revision 2.5) [inferred from the firmware author's 2.4 measurement, not measured]: let c_h be the
cost of one summed halfword and c_w of one range-checked word; 2.4's flat delta 2600-3100 = 256 c_h + 126 c_w + fixed.
With c_h = 4 (load, add) that gives c_w = 12.5-16.5. 2.5 per call: 64 c_h + (14 + 8) c_w in stock mode = 530-620
(2.4: 2600-3100): the stock-mode call drops by about 2100-2500 cycles, so a 2.4 stock-mode call of 3216 becomes about
750-1100 [the class median the firmware author quoted; to be measured]. A call after an angle-mode call adds 64 words
(44 + 20): the worst steering tick is 7269 - (1024 + 126 c_w) + (256 + 86 c_w) + ~20 (permit write) = 6521 - 40 c_w =
about 5860-6020, so at the low end of the inferred c_w range it is about 20 cycles above 6000 (with 128 halfwords it
would be 6120-6280). Revision 2.5.1: 2.5 used 41 STEER_WORDS here (61, 83, 43 c_w, 5810-5980, 6070-6240); the word count
was wrong (consts.STEER_WORDS gives 44), the method is unchanged, and the firmware measurement decides. If the build
measures above 6000, the next lever is the 44 STEER_WORDS: check them by rotation only, gated on a single
complement-checked word the builder writes) is intact, [open] for 2.6.

**State checks** [decision], at the start of every call whose entry state may steer (revision 2.5.1: mode_class,
armed or steering not 0; 2.5 and earlier: mode_class exactly 1), with cal_state 1, before any reader. In every
reachable state armed or steering set at entry implies mode_class 1 (armed is set only by a STANDBY, which sets
mode_class 1 first; every path to mode_class 0 disarms and clears steering), so this is the 2.5 rule there [tested:
every 2.5 golden reproduces with BUILD held at 0x07, and a probe at every call entry of the goldens]. A corrupted flag
used to skip the check and the before-use STEER_WORDS yet reach steer(): mode_class 2..255 (firmware HANDOFF_25 section
5), mode_class 1 -> 0 while armed (a DRIVE frame re-enters angle mode), or armed / steering 0 -> 1 in stock mode. Each
now fails the check below (goldens `ticks_mode_class_flip`, `ticks_flag_flip`). That includes stock-mode calls: one
STATE_FAULT call (slot 0 on that call instead of stock's own value, and one frame pair, counter 0), then the block
re-initialises and stock mode goes on; 2.5 also wrote the slot on such a call without a frame (one release step and a
frame pair). None of this happens without a corrupted state block, so the stock-frame identity is unaffected. The
check:
slot_consumed has a one's-complement copy slot_cmp (written together); mode_class, armed, steering, law_latched,
ref_latched in {0, 1}; mode_class 0 only with armed 0 and steering 0 (revision 2.5.1); fault in {0, 3, 4, 5, 9}; 0 <= g_auth, gl <= Q16; |i_q16| <= max i_max; |r_q8| <= 3 x 2^15 x
10 x 256; |v_q8| <= RATE_CAP_Q8; |tgt_acc| <= 8192 x 16; |ref_m16| <= 2^16. A violation gives reason **13
STATE_FAULT**: slot 0, disarmed, both frames at once, magic cleared so the next call re-initialises the block
(counter 0, reference re-latch, calibration re-checked). No SEU immunity is claimed: flips that stay inside a range
(low bits of r_q8, v_q8, tgt_acc, i_q16, ref_m16; a 1 -> 0 of a flag, which disarms) are not detected; their effect is
bounded by the rate limit and A(v) like any wrong target, and a ref_m16 offset above the mismatch tolerance is caught
by the monitor within mm_ticks.

**Words used on calls the state check does not cover** (revision 2.5.1, D2 and D3) [decision]. Two state words are
read on every call or on the call that enters angle mode from stock mode, and are bounded where they are used, so every
value of them has a defined result:
- ref_m16 (feedback, every call while the reference is latched): outside |ref_m16| <= 2^16 it is dropped before it
  enters arithmetic: reference unlatched, latch counter 0, theta 0 (no angle on that call), as the mismatch monitor's
  unlatch but with no fault; it re-latches from the absolute angle as at power-on. One compare per call (stock mode
  included); the state check would have cost about 180 cycles on every stock call instead.
- fault (gate, every angle-mode call): a value outside {0, 3, 4, 5, 9, 14} (2.6.4: 14) is handled as STATE_FAULT (reason 13, slot 0,
  both frames at once, block re-initialised next call), never sent as the low bits of the word. A STANDBY clears the
  word before the gate reads it, as it clears a latched fault. Costs nothing while the word is 0.
Golden `ticks_word_poke`.

**Fault classes** (e1) [decision]: 3, 4, 5, 9 and (2.6.4) 14 SLEW latch until a good STANDBY; 12 needs STANDBY then DRIVE (it disarms);
13 re-initialises the block on the next call, then STANDBY; 10 never clears (power cycle). 6, 7, 8, 11 do not latch.
A replayed or recorded frame stream cannot be told apart without a MAC; the cave does not try (panda's job).

### 2.7 Engage seed, lock, 0x241 (revision 2.5)

**What the owner allowed** (DECISIONS.md 2026-12-07): the stock 750-tick (3.0 s) engage debounce, ROM 0x56438 /
counter 0xFFF85C6E, may be shortened, preferably only in angle mode. Nothing else: the 1 km/h entry floor, the
0.5 km/h drop-out and every other monitor, clamp and limit stay stock. Mechanism (a) of
verify/standstill/REPORT_debounce.md, chosen because it is angle-mode only (option 1 of the decision).

**The gate** [read listing 0x4AC62-0x4ACB0]: on every run of the state machine 0x4A860, with the counter 0xFFF85C6E
(u16), if state 0xFFF85C20 == 3, 2 <= speed word 0xFFF85C80 <= 360 and the three bytes at the pointer from 0x2319A
(0xFFF8A17A +0, +1, +2; the 0x211 bits, undecoded) are 0: counter +1 while below ROM[0x56438] = 750, flag 0xFFF85C6C =
counter >= 750; any miss: counter 0, flag 0. Single writer of the counter 0x4ACB0, single reader 0x4AC62. The speed
word is r4 = r14 (0x48C3A), stored at 0x4A880.

**The hook** [read]: 0x48B38 `mov.l @(0x48C00,pc),r11`, 0x48B3A `jsr/n @r11` (no delay slot), stock target 0x4B734
(su qualification; saves and restores r8-r14, PR, GBR). Literal 0x48C00 has exactly one reader. The call is on every
lkas_step path, before the state machine (0x48C38). The image points 0x48C00 at the seed routine
(engage_seed.py), which calls 0x4B734 exactly as stock did and then decides.

**Register and GBR contract**: on return r8-r15, GBR (0xFFF85008, read at 0x48B3C right after the call) and the
caller's PR are as on entry; r0-r7, MACH/MACL and T are free. The routine saves PR, never changes GBR, uses no stack
beyond its own frame, has no data-dependent loop, and runs in main-loop context (the counter's other writer, 0x4ACB0,
is in the same context: no race).

**Conditions, all on the same call** (decide(), first failure wins; any failure = no write, the stock 750):
1. main cave block magic set (the main cave has run since power-up), and the permit pair (state block +0x080 = 0x5AA5,
   +0x082 = its complement) intact. The main cave writes the pair at the end of every call: 0x5AA5 only when the
   calibration is valid, no fault is latched, the reference is latched and the call was not a gap or a state fault;
   otherwise 0. So a CAL_INVALID, a latched fault or a flipped permit word gives no seed;
2. flash seed_n and seed_n_cmp complementary, 25 <= seed_n <= 750 (750 = off: the counter check below then never
   passes);
3. state == 3; 2 <= r14 <= 360; the three 0x211 bytes 0; SPEED_BAD 0xFFF8A168 == 0 (the gate itself ignores it);
4. the stop latch is set: it is set on a call that sees state 6 with speed < 1 (the drop-out tick, 0x4AD52) and cleared
   on a call that sees state 6 with speed >= 1. Any other exit from 6 (driver override, 0x211 bits, camera fields), the
   first engagement after ignition and a re-initialised block keep the stock 3.0 s. (verify's latch definition, "came
   from a stop", is looser: it would also seed after an override that ended at low speed.)
5. angle frames present: the last K = 5 received good 0x243 frames were angle frames (req 0x800, marker 5, mode
   STANDBY or DRIVE, reserved 0, P+0xC 0; checksum and repeat flags clear; counter moved), the newest at most 8 calls
   old; a TICK_C50 discontinuity (passes without the call) drops the history. Any torque or bad frame restarts the
   count. So with stock frames the routine never writes;
6. counter < 750 - seed_n. Then it writes counter := 750 - seed_n (u16) and counts the write in its block.

**Seed timing** [derived; goldens]: the seed tick is the first qualifying gate tick (the routine writes 750 - N, the
gate adds 1 on the same tick), the flag is set on the N-th consecutive qualifying tick (state 4), state 6 on the next
tick. N is "qualifying gate ticks including the seed tick". Stock is the case N = 750.

**The routine's own block** 0xFFF85F00..0xFFF85F3F (0x1C bytes used): magic 'SED1', and stop, good, age, last_ctr,
c50, count each as a u16 with its complement. Any mismatch re-initialises the block, and that call decides nothing
(the stop latch is lost: no seed until the next stop). The main state block is now 0x200 bytes (0xFFF85D00-0xFFF85EFF,
was 0x300; 0x84 used), so the main cave's magic init can never touch the seed block; the routine never writes the main
block. Shared state: the routine reads the main block's magic and permit pair and the stock 0x243 parse words; the main
cave reads nothing of the routine's block except, for telemetry, the count (page TBAR byte 6, SEEDS).

**Stock bytes changed** by a 2.5 image (consts.STOCK_BYTES_CHANGED): 0x37ED7 (F188 separator, since revision 1),
literal 0x48C00 (0x0004B734 -> the seed routine, new in 2.5), literal 0x490CC (0x0004A43A -> the cave entry, since
revision 1), the start-up sum word 0x5FF80. Nothing else outside the cave window. Pinned by value: ROM 0x56438 = 0x02EE
(the limit is NOT changed) and 0x42FEC. **New allowed stock RAM write**: 0xFFF85C6E, u16, by the seed routine only
(consts.ALLOWED_SEED_STOCK_WRITES). The main cave's allowed stock writes are unchanged (slot, fade gain, fade
integrator).

**Stock identity** [tested, golden seed_stock_frames and test_stock_frames_identity]: with stock torque frames only,
the routine writes nothing outside its block on any tick, and every stock word evolves exactly as with the routine
absent. The only stock-visible differences of a 2.5 image with stock frames are the four bytes above and the 0x40
bytes of RAM at 0xFFF85F00 (no stock reference [read]).

**Fallback** [tested; test_rev25]: anything that fails, is corrupted or is in doubt leaves the stock 750. Single-bit
flips of every redundant word (main magic, permit pair, seed_n pair, every field of the seed block) never seed. Single
words without redundancy (state, the 0x211 bytes, SPEED_BAD, the 0x243 parse words, the counter, r14) can, flipped,
produce a seed the unflipped routine would not make; for state, the 0x211 bytes and r14 the gate re-checks the same
condition on the same tick and zeroes the counter; for the others the result is the debounce N instead of 750. In
every flipped run the gate is never shorter than N qualifying ticks and the only value ever written is 750 - N. This
is the guarantee: never less than N, never a write other than 0xFFF85C6E := 750 - N.

**Gap detector interaction**: the routine sits in lkas_step, so it is skipped with it (path B) and never sees a pass
the main cave does not also miss; its TICK_C50 check drops its frame history over such a gap. It writes no word the
main cave's witnesses read. In the stop-and-go goldens no CALL_GAP is reported: the stop is a predicted gap (the cave
saw state 3 and the fade decaying); after a long stop (the fade idle, the cave uncalled) the first call is a detected
gap after a predicted one, a silent reset (reason not 12).

**Fade re-entry** (6 -> 3 -> 6 inside the fade tail, now possible 0.5 s / 0.1 s after a pull-away): goldens
seed_flap_125 and seed_flap_25 (cave steering before the stop, five dips): each re-entry finds the fade gain between
0 and full (752 at N = 125, 918 at N = 25), but the delivered output is already 0 there: openpilot released lateral
below 0.3 m/s and the cave's release ramp ran out, and state 3 disarmed the cave (STOCK_INHIBIT), so after re-entry it
stays 0 until a fresh STANDBY and DRIVE are accepted, then rises at the rate limit (at most ceil(rl_d x 1024 / G) + 1
slot units per tick, tested). No CALL_GAP occurs [simulated]. Within the release after a re-entry the delivered
magnitude cannot rise [derived: a rise needs the decayed gain below 2 x slot / rr <= 500, and over the at most 250
release ticks the gain stays >= 1024 x e^-0.5 = 621; fade model inferred].

**STANDBY -> DRIVE after a stop** (lkas_model.py, openpilot reduced from opendbc-eps-angle angle.py: FB_STREAK 2,
STANDBY_HOLD_FRAMES 5, lateral active above 0.3 m/s) [simulated]. Ticks of 4 ms from the first tick at 1 km/h (speed
word 2), 1 m/s^2 pull-away:

| cal, N | stop | state 6 | first DRIVE frame | first torque |
|---|---|---|---|---|
| cal_target_r5, 25 | 0.8 s | 25 | 40 | 40 (160 ms) |
| cal_target_r5, 125 | 0.8 s | 125 | 140 | 140 (560 ms) |
| cal_target_r5, 25 | 10.8 s | 25 | 47 | 47 |
| cal_target_r5, 125 | 10.8 s | 125 | 147 | 147 (588 ms) |
| cal_first_drive, 125 | 0.8 s | 125 | 140 | 147 |
| cal_first_drive, 750 (stock) | 0.8 s | 750 | 767 | 774 (3.1 s) |

The handshake runs in series after state 6, not in parallel with the debounce: in state 3 the cave is uncalled or
reports STOCK_INHIBIT (disarmed), so ARMED, the two continuous frames and the five STANDBY frames all start at state 6:
15 ticks (60 ms) after a short stop, 22 after a long one (the telemetry restart after the silent reset). cal_first_drive
adds 7 ticks of output ramp.

**0x241 in angle mode** (car-port item 5) [read 0x22CC4, 10_lkas_45000.md 3.9, 04_app_20000.md]: the cave and the seed
routine write none of the words 0x241 is built from. LKAS_BLOCK (D[3] == 1, every state but 6), TRACK_STATE and
LKAS_FAULT (D[2]) and HANDS_OFF_5_SECONDS (D[3] == 2) still follow the stock state machine exactly; the counter and the
steering-rate field are stock. Two fields change meaning: LKAS_REQUEST echo shows the 0x243 request field, 0x800 in an
M1 frame; LKAS_EFFECTIVE is the stock scaling of 0xFFF85038, the delivered LKAS torque after stock slew and limit,
which now carries the cave's slot x fade gain. What changes in timing: with a seed, state 6 and so LKAS_BLOCK = 0 come
N - 1 ticks after the seed tick instead of 750. LKAS_BLOCK = 0 means "stock state 6", not "the cave is steering": the
cave may be disarmed, in STANDBY or stock mode in state 6.

**Lock, cap, taper** (owner 2026-12-07, evidence control/rev4/REPORT.md section 1; car-port item 4): lock_a 484 deg,
cap_a 470 deg (= panda max_angle), taper_zero_a = cap_a 470 deg, taper width 40 deg (full outward authority to 430
deg, 0 at 470). 2.4 derived taper_zero from LOCK - 50 (= 470 at the old 520); keeping that rule at 484 would give 434,
inside the cap, and outward authority would end 36 deg short of the angles the panda and the EPS allow. Outward torque
limit (d_max 2208 x k; auth_d is 2208 at every speed in the r5 calibrations, so this is the whole low-speed authority):

| wheel angle | 400 | 420 | 430 | 434 | 440 | 450 | 460 | 470 |
|---|---|---|---|---|---|---|---|---|
| k, taper zero at cap 470 (2.5) | 1 | 1 | 1 | 0.90 | 0.75 | 0.50 | 0.25 | 0 |
| outward limit, units | 2208 | 2208 | 2208 | 1987 | 1656 | 1104 | 552 | 0 |
| k, taper zero at lock - 50 = 434 | 0.85 | 0.35 | 0.10 | 0 | 0 | 0 | 0 | 0 |

Decision: taper_zero_a is tied to the cap (validate_cal keeps taper_zero_a <= cap_a). Parking-lot targets up to 430
deg get full authority; 430-470 deg is reached with tapering outward torque (inward torque, toward centre, is never
tapered). Whether the rack holds a target near 460-470 deg against the parking self-aligning torque at standstill
with a quarter or less of the authority is [open] (no low-speed load data near lock); the 14 deg from cap to lock is
the margin that keeps the cave from driving the rack into the stop.

### 2.4 Sender rules (revision 2.2)

- **0x243 counter** (F8): every frame's counter must differ from the previous frame's (the stock parser flags a
  repeat, and the cave also ignores a counter equal to its last good one). A sender that repeats the counter is not
  steering: STALE latches 100 ms later. panda should block a DRIVE whose counter equals the previous 0x243's.
- **After a panda block** (F1): a sender whose DRIVE frame panda blocked must send STANDBY (target = 0x082) before
  the next DRIVE. panda measures the next step from the wheel, the EPS from its last accepted target, so a DRIVE
  "resumed from the wheel" can be rejected three times by the EPS (JUMP) although panda passes it. openpilot's sender
  drops to STANDBY on any blocked DRIVE (angle.py 559, 586) [read].
- **CAL_ID** (F12): which calibrations openpilot accepts is an openpilot-side choice; panda checks LAYOUT, page and
  BUILD only. Nothing in the EPS depends on it.

### 2.2 Proof obligations

1. **Inert on stock firmware** (an M1 frame on a stock KSD5 gives zero LKAS torque):
   - LKAS_REQUEST 0x800 is the zero torque request; ANGLE_ENABLED (P+0xC) is 0, so stock `lkas_fb_term` stays off and
     the slot stays 0 [read].
   - P+8 (0xFFF8A0B0) is written only by 0x21F54 (reset to 0x800) and the parse 0x4822C; read only by the checksum
     0x4834A [read, literal and decoded references].
   - P+0xA (0xFFF8A0B2) is read by the checksum (0x48350), by 0x23056 (-> 0xFFF8A1AA = rtz((PA x 1464 - 0x2DC000)/1024)
     clamped +-0xB6F, read back only by its own function at 0x23054), by 0x3157C (copied into a record at 0xFFF8A3A6,
     filled by 0x31260 [open: consumer, probably a freeze-frame record]) and by DID 0xD905 (raw readout). None feeds the
     LKAS path [read; register-indexed reads cannot be excluded statically].
   - Sweep of both spare fields 0..0xFFF with a valid checksum: LKAS path identical in 15195 ticks [emulated in the
     research session, PLAN section 2; not re-run in WP3. WP6 re-runs it with the M1 frames above].
2. **Not producible by the stock camera**: 546/546 logged camera frames and 14795/14795 openpilot frames have
   P+8 = P+0xA = 0x800 (byte3 bits 5:2 = 1000) [fitted, 3 drives]. An M1 DRIVE needs marker 0101, mode bits 01 then 10,
   reserved 0000, req exactly 0x800 and a matching checksum, over a STANDBY-then-DRIVE sequence. This cannot be proven
   from the EPS image; it rests on the camera always sending its constant bits. [fitted]
3. **Panda** [read safety/modes/mazda.h]: panda checks LKAS_REQUEST torque only, so it passes every M1 frame
   unconditionally today. The panda angle row (`consts.panda_row()`) and a speed source (no UPDATE_VEHICLE_SPEED in
   mazda.h yet) must land before any car use.

## 3. Feedback frames (EPS -> openpilot), layout 4, sent only in angle mode

Payloads are built by the cave into its RAM block (`tx_fast`, `tx_slow`) with a pending bit, and sent by the cave's
transmit step right after the tick (3.0). Neither 0x6B2 nor 0x6B3 was seen on bus 0 in the three logged drives
[fitted]; 0x219 in none of the 857 logged routes (below).

**The fast frame's ID** (revision 3.2; ERRATA "Revision 3.2" N1). "0x6B2" names the fast frame throughout this
document; from BUILD 0x14 it goes out on **0x219** (consts.ADDR_FB_FAST; 3.1 and earlier: 0x6B2, ADDR_FB_FAST_31).
Why: 0x6B2 and 0x6B3 were the lowest-priority IDs on bus 0, so they waited out every burst, and the panda's radar race
(extended frames, base ID 0x21A) plus the backlog that drains behind each hold kept 0x6B2 off the bus for 40-50 ms
(drive 00000200), past the receivers' window. A standard frame with an 11-bit ID at or below 0x21A wins arbitration
against those holds (the base ID is compared first, and a standard frame wins a tie on the SRR/IDE bits), and one
below 0x21A also against the radar's own 0x21B-0x21F and everything above. 0x219: absent on bus 0 and bus 2 of every
car on disk (CX-5 2022+, CX-5 2021 KF, CX-5 KE, Mazda3 2017, CX-9 2016+ Oceania and 2025; 857 routes), from every DBC
and the module RX tables read so far, and not in the old upstream fingerprints of the Mazda6, CX-8 or the first CX-9;
0x21A is the race's own base, 0x20A is used (CX-9 PCM). What still outranks it on bus 0: about 26 IDs, about 1330
frames/s (CX-9: about 1490/s), far from filling the bus, so the frame waits at most for those, not for a hold.
The ID is the stock transmit table's (0x42C74, ID << 2, read by can_transmit at 0x38C44 on every send): the builder
changes handle 2's entry, so the same can_transmit call puts 0x219 in mailbox 0x35. Stock sends handle 2 only from
its CCP measurement sender (0x22108, standstill, CCP key), which on a patched unit therefore also goes out on 0x219.
**0x6B3 stays**: no receiver deadline on it is shorter than a second (SPEED page timeout 1 s; IDENT is needed once;
TGT_CLAMP / AT_LIMIT count good frames, so a late one costs nothing), eps_flash reads IDENT on it, and moving it would
put a second frame per pair above most of the bus. The two frames are separate mailboxes, so a 0x219 can now go out
before the 0x6B3 of the previous pair; receivers judge every frame on its own (counter, checksum, page), so that
order is not relied on.

### 3.0 Transmit path (revision 2.1; WP6 firmware REPORT section 2)

- **Stock driver** [read]: `can_transmit(r4 = handle)` at 0x38AA4. Handle 2 = 0x6B2 (3.2: 0x219; mailbox 0x35, buffer
  0xFFF8AB28), handle 1 = 0x6B3 (mailbox 0x36, buffer 0xFFF8AB20); tables 0x42C74 (IDs), 0x42C82 (DLC), 0x42C8C
  (buffer pointers), 0x42E22 (mailboxes). The two mailboxes are dedicated to these handles. The stock sender of both,
  0x22108, is gated by bit 1 of 0xFFF8A87E, settable only through the CCP key 0x55AA at standstill; no frame went out
  on 0x35/0x36 in any stock run [emulated, WP6].
- **The cave's step** (`AngleRef.tx_send`, firmware `tx_send`): after the tick, if 0x6B2 is pending copy `tx_fast`
  to 0xFFF8AB28 and call `can_transmit(2)`; then if 0x6B3 is pending copy `tx_slow` to 0xFFF8AB20 and call
  `can_transmit(1)`. 0x6B2 first, then 0x6B3: the stock sender's order. Both are pending on the same ticks.
- **Accept** [read]: can_transmit stores the handle in its pending halfword (0xFFF8A966 for handle 2, 0xFFF8A968 for
  handle 1), copies ID, DLC and data into the mailbox (registers 0xFF600000 + 16 x mb, MCTL 0xFF600500 + mb), sets
  the transmit request, and restores IMASK (raised to 2 inside). Cave call to bus 0.02-0.18 ms [emulated].
- **Refuse** [read]: stack offline (0xFFF8A96E bit 0 clear; returns 0), the handle's group disabled (0xFFF8A96F;
  returns 2), or the mailbox still busy (pending halfword != -1 or MCTL SENTDATA; returns 0). The frame is **dropped,
  not queued**, and no RAM is written.
- **Busy 0x6B2: counter handed back** (revision 2.5.4; revisions 2.1 to 2.5.3 had "a refused frame changes no cave
  state" for every refusal). 0x6B2/0x6B3 are the lowest-priority ids on bus 0, so in a traffic burst the previous
  0x6B2 can still sit in mailbox 0x35 at the next send (first drive, route 00000156: 0x6B2 counter skips about every
  3.5 s, phase-locked to the other ECUs' 100 ms traffic pattern; drive1_2026-12-07/tx_skip). Rule: **when
  can_transmit(2) returns 0, the pending halfword 0xFFF8A966 still reads 2 and the refused frame's counter c is not
  0, the cave sets ctr_fast = ctr_slow = c's predecessor (c - 1, and 15 for c = 1), steps page_ix back by one and
  does not hand this tick's 0x6B3 to can_transmit.** The divider is not touched: the next pair (3 ticks later, or at
  once on a closing tick) carries counter c and the same page again, built from that tick's state, so the wire
  sequence stays continuous. Every other refusal changes no cave state, as before, and the receiver sees a counter
  jump: a 0x6B2 refused with the pending halfword not 2 (offline, group disabled, or the mailbox already freed), a
  refused counter-0 frame (a run's restart is never taken back), and a refused 0x6B3 alone (its page is lost; the
  0x6B3 counter jumps while the 0x6B2 counter stays continuous). The hand-back writes only ctr_fast, ctr_slow and
  page_ix (state block) and returns before the 0x6B3 buffer copy, so no stock RAM is written that the 2.5.3 step
  would not write [tested: tests/test_rev254.py; emulated: firmware ticks.py, loop.py --m1 refuse].
- **No retry** (revision 3.2; ERRATA "Revision 3.2" N4). A first 3.2 draft rebuilt a handed-back 0x6B2 on the next
  tick (up to 6 times). With the frame on 0x219 the mailbox stays busy only while frames below 0x219 hold the bus for
  a whole frame period, which their rate (about 1330 frames/s, 26 IDs) does not reach; bus-off or a missing ACK is not
  helped by offering the frame again. The 2.5.4 hand-back is the whole rule, as in 3.1.
- **Writes** on a cave call: the cave writes the buffers 0xFFF8AB20-0xFFF8AB2F (both, 8 bytes each; listed
  explicitly in `consts.ALLOWED_TX_WRITES`); can_transmit writes 0xFFF8A966/A968, its
  own stack frame, mailbox 0x35/0x36 registers and IMASK. Later, outside the call, the confirm path 0x38FE0 sets the
  pending halfword back to -1 and ORs a bit into 0xFFF8A932 (never read). These are in `consts.ALLOWED_TX_WRITES`
  and checked on every tick of every property run.

**Contract.**
- Both frames go out together on every 3rd cave tick (83.3 Hz at the 4 ms tick) while the cave is called and the last
  good frame was an M1 frame, plus a **closing frame** pair on the tick where ARMED falls, a call gap is predicted or
  a fault latches (3.3). Absent in stock mode (after its closing frame) and for the whole of a call gap.
  Absence is normal, not a fault.
- **Counters, what a receiver may assume** (revision 2.5, car-port finding 2; replaces "two counter-0 frames per
  restart" as a rule): (a) a run begins with one or more counter-0 frames; the EPS sends two when it can, but a lost
  frame leaves one and every detected call gap restarts the run, so passes slower than 8 ms give an unbounded series of
  counter-0 frames (rev24/stress: 101 in a row, each reason 12); (b) a counter-0 frame is never fresh, and after it the
  next frame is either counter 0 again or counter 1; (c) every reason-12 frame has counter 0, page IDENT and ARMED 0;
  (d) apart from (b), 0 never appears in a run. A receiver must not count zeros (one, two or many are all legal) and
  must not treat a continued counter as proof that no gap happened (the path-B blind case, 2.6).
- **Counters** (both frames, 4 bit): 0 only on the first **two** frames of a telemetry run (revision 2.2, F11), i.e.
  after power-up / magic init, after any stock-mode tick, and after a call gap; then 1, 2, ..., 15, 1, 2, ... (0 never
  appears in a continuous run). next(c) = c % 15 + 1. The first frame of a run goes out on the first cave tick of the
  run; both counter-0 0x6B3 are page IDENT. Two frames so that one refused or lost frame cannot hide a restart: in
  2.1 a lost counter-0 frame after a run that ended on 15 made the new run's 1 look continuous. Two losses are still
  needed to fake it. [decision]
- **Receiver (panda and opendbc) contract** (revision 2.1 wording; panda implements exactly this, opendbc_port
  REPORT_layout2 4.1, 4.2):
  - a 0x6B2 with a bad checksum is ignored;
  - a 0x6B2 is *continuous* iff ctr == next(previous ctr);
  - **ctr 0 starts a sequence and is never fresh alone**: it drops all freshness and engage-hold state for the EPS;
    the next continuous frame is the first that can be fresh (2.2: the second counter 0 restarts again, so the
    first fresh frame is the counter-1 frame, 24 ms after the run starts; panda needs no change for this). A resumed frame can therefore
    never pass as the continuation of a pre-gap sequence, and a transmitter stuck on one counter-0 frame is never
    fresh;
  - **a jumped frame counts for nothing** (any ctr other than 0 or next(previous)): two continuous frames after it are
    needed before one is fresh. **The first counter ever seen** is treated the same way: it only seeds the sequence;
  - **(3.2) each build on its own ID**: once a good IDENT page has named the build, only that build's fast-frame ID
    counts (BUILD 0x13: 0x6B2, 0x14: 0x219); a frame on the other ID is ignored, a frame on the other ID before any
    IDENT starts the sequence over (one sequence at a time), and an IDENT page naming a build whose ID differs from the
    current sequence's drops it. A frame on the wrong ID for its build is never fresh (its checksum, which covers the
    ID, would not check anyway);
  - DRIVE is allowed only while the latest fresh 0x6B2 is young enough and shows ARMED = 1,
    REF_LATCHED = 1, FAULT = 0. Young enough: 3 frame periods (36 ms) up to 3.1; the receivers allow four periods
    (48 ms, panda MAZDA_ANGLE_FB_MAX_AGE, 2026-12-17), one bus-delayed period of margin over the 12 ms cadence, which
    3.2 does not change and does not rely on. ARMED replaces the "5 STANDBY frames with NO_REQUEST" inference (opendbc_port item
    6); the hold may stay as an extra. Any good 0x6B2 with ARMED = 0 ends the permission at once;
  - **0x6B3**: LAYOUT 4 on every frame (revision 2.3); pages 6-7 are invalid (page 5 SPEED is new in layout 3); a non-IDENT page must not carry ctr 0, i.e. **the
    first 0x6B3 of a run is page IDENT**, a rule the receiver can and does enforce; BUILD is checked on IDENT pages
    only. Any violation is a sticky refusal of angle mode.
- **Receiver rules, revision 2.5.1** [decision: lead, 2026-12-07, adopting the car port's stricter readings,
  opendbc_port/REPORT_rev25 items 2, 5, 6]. Normative for every receiver (panda and opendbc). "Frame" here means a
  checksum-good 0x6B2; freshness is not required, these rules look at every good frame:
  - **(R1) Malformed gap frame.** A 0x6B2 with reason 12 CALL_GAP and a counter other than 0, or with ARMED 1, is a
    protocol violation. The receiver refuses angle mode for the rest of the ignition (sticky PROTOCOL refusal, the same
    class as a wrong BUILD or a counter-0 0x6B3 that is not page IDENT). The EPS never sends one: reason 12 is set
    only on the call that detected the gap, after gap_reset (telemetry restart: counter 0, page IDENT) and gap_disarm
    (ARMED 0), and the frame is forced on that call [derived from angle_ref_mazda._fw_tick; tested: tests/test_rev25
    test_gap_frame_disarmed, 121 reason-12 frames in the goldens, all counter 0, ARMED 0]. Not violations: FAULT 1 on
    a reason-12 frame (a protocol-error 0x243 on the gap call latches PROTOCOL after the reset, and reason 12 overrides
    it [tested: tests/test_rev251]); a lost or refused gap frame (it is simply absent).
  - **(R2) Self-clearing faults, 5 s at most.** A receiver may treat a fault as self-clearing, and so not show it to
    the driver, only while the EPS has been not ready for less than 5 s in a row. After 5 s of not-ready it reports
    the fault like any other. The EPS has no time bound of its own here: reasons 12 and 13 are one-call reasons, but a
    run of slow passes repeats reason 12 on every call for as long as it lasts (rev24/stress: 101 in a row), and after
    a 13 the reference re-latch waits for a still wheel. The 5 s bound is the receiver's, and nothing the EPS sends
    conflicts with it.
  - **(R3) CAL_INVALID latch.** Any frame with reason 10 CAL_INVALID, whatever its FAULT bit says, makes the receiver
    latch CAL_INVALID for the rest of the ignition: angle mode refused, reported to the driver as a fault, never
    treated as self-clearing. (Revision 2.5.1 first draft latched only on FAULT 1 with reason 10; changed by the lead,
    2026-12-07.) Why the FAULT bit must not be required: FAULT is the latched-fault word (3, 4, 5, 9) and CAL_INVALID
    is not one of them, so the EPS normally sends reason 10 with FAULT 0; FAULT 1 comes with it only when another fault
    was already latched, or a protocol-error 0x243 arrives while the calibration is invalid [tested: tests/test_rev251
    test_cal_invalid_facts; all 41 reason-10 frames in the goldens have FAULT 0]. Why latching is right: on the EPS
    reason 10 lasts until power-off (cal_state 2 is left only through a re-initialised block, which re-checks the whole
    calibration; the other source, G outside g_min..g_max, reads a word written once at init [read consts.G_ADDR]); in
    every golden no other reason follows the first reason-10 frame [tested]. ARMED is 0 on every reason-10 frame
    (armed_bit excludes CAL_INVALID), so DRIVE is refused by the ARMED rule even before the latch.
- openpilot sends STANDBY (never DRIVE) until that holds; if 0x6B2 stops, resend STANDBY until it is back.

Checksum for both: `chk = ~(sum(b0..b6) + (addr >> 8) + (addr & 0xFF)) & 0xFF` (unchanged), addr the ID the frame
goes out on: 0x6B3, and for the fast frame 0x219 from 3.2 (0x6B2 before). A 3.2 fast frame read as 0x6B2, or a 3.1
frame read as 0x219, fails the checksum by (0x06 + 0xB2) - (0x02 + 0x19) = 0x9D.

### 3.1 0x6B2 (3.2: on 0x219), every 3rd cave tick and on closing ticks (layout 2 and 3, unchanged)

| bytes | content | DBC |
|---|---|---|
| 0-1 | THETA s16, 1/16 deg, 0x082 sign: -(0x434C - ref); 0 until REF_LATCHED. Revision 3.2: the law's theta, sat(theta + rtz(trim_app, 8)) (the applied trim in 1/16 deg; equal to the raw theta at and below 40 km/h) | `THETA 7\|16@0-` (0.0625,0) |
| 2-3 | REF s16, 0.1 deg, 0x082 sign: shaped reference (pinned to the wheel when not steering) | `REF 23\|16@0-` (0.1,0) |
| 4, 5[7:4] | RATE s12, units of 4 x 0.1245 deg/s, 0x082 sign | `RATE 39\|12@0-` (0.498,0) |
| 5[3] | RUNNING: reason STEERING | `RUNNING 43\|1@0+` |
| 5[2] | REF_LATCHED | `REF_LATCHED 42\|1@0+` |
| 5[1] | **ARMED** (layout 2; was CLAMP): armed (good STANDBY since the last exit), no latched fault, req_mode STANDBY or DRIVE, calibration and G valid. Evaluated after this tick's disarm; the tick on which it falls always sends a frame (closing frame, 3.3) | `ARMED 41\|1@0+` |
| 5[0] | FAULT: a latched fault (3, 4, 5, 9) | `FAULT 40\|1@0+` |
| 6 | REASON[7:4], COUNTER[3:0] (0 = first frame of a run) | `REASON 55\|4@0+`, `COUNTER 51\|4@0+` |
| 7 | checksum | `CHECKSUM 63\|8@0+` |

### 3.2 0x6B3, with every 0x6B2, paged (layout 4)

| bytes | content | DBC |
|---|---|---|
| 0 | LAYOUT_VERSION (4) [7:4], COUNTER [3:0] (same value as the 0x6B2 of the same tick) | `LAYOUT 7\|4@0+`, `COUNTER 3\|4@0+` |
| 1[7:5] | PAGE (multiplexor) | `PAGE M 15\|3@0+` |
| 1[4] | TGT_CLAMP: the accepted target was clamped this tick (was 0x6B2 CLAMP) | `TGT_CLAMP 12\|1@0+` |
| 1[3] | AT_LIMIT (layout 5; layout 4: AUTH_CLIP, 0 since 2.8): D saturated outward or the stall term S on (revision 3.0) | `AT_LIMIT 11\|1@0+` |
| 1[2] | STOCK_CLIP: D saturated by the stock speed limit (stock limit < d_max, and A not lower) | `STOCK_CLIP 10\|1@0+` |
| 1[1] | RL_ACTIVE: the slot rate limit bound this tick | `RL_ACTIVE 9\|1@0+` |
| 1[0] | D_SAT: D saturated (by d_max, the stock limit or A(v)) | `D_SAT 8\|1@0+` |
| 2-3 | SLOT s16, **native** sign: the slot written this tick (what lkas_output consumes next), at the 0x6B2 rate | `SLOT 23\|16@0-` |
| 4-6 | page payload, below | |
| 7 | checksum | `CHECKSUM 63\|8@0+` |

Pages, in the repeating order LOOP, MOTOR, TBAR, LAW, LOOP, MOTOR, SPEED, IDENT (LOOP and MOTOR 20.8 Hz, TBAR, LAW,
SPEED and IDENT 10.4 Hz, closing frames aside; layout 3: SPEED took the second TBAR slot, so TBAR went from 20.8 to
10.4 Hz); a run starts with two IDENT. Since 2.8 round 3 (layout 5) the order is LOOP, MOTOR, LAW, LOOP, MOTOR, LAW,
SPEED, IDENT (consts.PAGE_SEQ; TBAR no longer sent). Revision 3.2 with P1 (consts.PAGE_SEQ_32): LOOP, MOTOR, LAW,
**TRIM**, MOTOR, LAW, SPEED, IDENT: TRIM (page 4, TBAR's ID, inside every receiver's page range) takes the second
LOOP slot, so LOOP, TRIM, SPEED and IDENT come every 96 ms and MOTOR and LAW every 48 ms.
PAGE 6-7 are never sent and are invalid (a receiver refuses them, sticky):

| PAGE | bytes 4-6 | DBC (multiplexed) |
|---|---|---|
| 0 IDENT | BUILD_ID u8; CAL_ID u16 = CRC-16/CCITT-FALSE of the calibration block (cal_id and sum_fix zeroed), stored in the block by the builder | `BUILD m0 39\|8@0+`, `CAL_ID m0 47\|16@0+` |
| 1 LAW | AUTH = min(255, authority Q16 >> 8); LAW_LATCHED [7] + law gain Q16 >> 9 sat 127 [6:0]; DRIVER s8, 0x240 counts, 0x082 sign | `AUTH m1 39\|8@0+`, `LAW_LATCHED m1 47\|1@0+`, `LAW_GL m1 46\|7@0+`, `DRIVER m1 55\|8@0-` |
| 2 LOOP | I_TERM s12 and D_PRE s12, output units (0.7217 counts), 0x082 sign, saturated +-2047: integrator term and D before saturation (feed-forward included) | `I_TERM m2 39\|12@0-`, `D_PRE m2 43\|12@0-` |
| 3 MOTOR | MOTOR s16 = 0xFFF850DE as read at cave entry, native sign, output units; byte 6 bit 0 SHAPER_CLAMP (layout 4: the shaper is braking into, or sits on, the clamp edge), bits 7:1 = 0 | `MOTOR m3 39\|16@0-`, `SHAPER_CLAMP m3 48\|1@0+` |
| 4 TBAR | TBAR s16 = -0xFFF8500C, 0x082 sign, 25.6 per 0x240 count: the torque the override law compares; byte 6 = SEEDS (revision 2.5): low byte of the engage-seed routine's write count since its block was initialised (0 when it has never seeded, so 2.4-identical then) | `TBAR m4 39\|16@0-`, `SEEDS m4 55\|8@0+` |
| 4 TRIM (3.2) | TRIM s16 = the learned trim, rtz(trim_q16, 8) saturated to +-4096: 1/4096 deg, 0x082 sign, \|.\| <= 1 deg (the stored word, not the speed-weighted part the law applies); byte 6 bit 0 LEARN = this tick was a quiet tick, bits 7:1 = 0 | `TRIM m4 39\|16@0-` (0.000244140625,0), `TRIM_LEARN m4 48\|1@0+` |
| 5 SPEED | 24 bits: [23] SPEED_BAD = 0xFFF8A168 != 0 (the cave gates on it); [22] SUBST = SPEED_BAD and 0xFFF8A13A == 200 (the 100 km/h substitute); [21:20] 0; [19:10] SPD_TARGET = 0xFFF8A13A sat 0..600 (before the slew); [9:0] SPD_USED = 0xFFF8A13E sat 0..600 (what the rows were indexed with); 0.5 km/h | `SPD_BAD m5 39\|1@0+`, `SPD_SUBST m5 38\|1@0+`, `SPD_TARGET m5 35\|10@0+` (0.5,0), `SPD_USED m5 41\|10@0+` (0.5,0) |

**Which tick MOTOR belongs to** [read]: 0xFFF850DE = sat(0xFFF8503C + 0xFFF850DC, +-0x7FFF) is written at 0x4A836 by
0x4A800, called from the task 0x2803C (pointer held as data at 0x3B9CC; WP5 infers 1 kHz) when bit 3 of 0xFFF8A484 is
set. 0xFFF8503C is lkas_output's output, written at 0x4A7E2 after the hook. So MOTOR in a frame built on tick k is
the LKAS term of tick k-1 (from the slot written on k-1) plus the non-LKAS term 0xFFF850DC of the latest fast-task run.
The fitter pairs MOTOR(k) with SLOT(k-1); the slot moves at most rl_slot per tick, so using SLOT(k) instead is off by
at most rl_d output units. 0xFFF850DC is not sent (no room); MOTOR - (LKAS term) gives it [inferred].

**Bus load** [inferred: 500 kbit/s, standard 11-bit IDs, worst-case bit stuffing 135 bits per 8-byte frame]: two
frames at 83.3 Hz = 22.5 kbit/s = 4.5 % of the bus (revision 1: 125 frames/s, 3.4 %). Only while in angle mode.

Example (golden `ticks_engage_step_pos`, last tick with telemetry): 0x6B2 `0013ffc5ffee0182` (THETA +19/16 deg,
REF -5.9 deg, RUNNING, REF_LATCHED, ARMED, reason 0, ctr 1), 0x6B3 `21600011000000b4` (layout 2, ctr 1, page MOTOR,
slot +17, MOTOR 0). The IDENT page two frames earlier: `2e00000b03150de8` (BUILD 0x03, CAL_ID 0x150D, the default
calibration). Closing frame (golden `ticks_gaps`, tick 100, the gap predicted, ticks 101-159 not called): 0x6B2
`00000000000484bf` (REF_LATCHED only, ARMED 0, reason 8 STOCK_INHIBIT, ctr 4, continuous after tick 99's ctr 3),
0x6B3 `24600000000000c2` (page MOTOR, slot 0).

### 3.3 Rates, the closing frame and the call gap

The cave builds both frames on the same tick and sends 0x6B2 first (3.0).

**Closing frame** (revision 2.1) [decision]. On a called tick, both frames go out at once, whatever the divider, when:
- (a) ARMED was 1 at the end of the previous called tick and is 0 now: a stock inhibit, a fault, CAL_INVALID, or
  leaving angle mode (a torque or unmarked frame: the frame goes out on that first stock-mode tick, then stock mode
  is silent); or, in angle mode,
- (b) a call gap is predicted for the next tick (always, even if ARMED was already 0), or
- (c) a fault latches (FAULT = 1 is on the wire at once).

The closing frame is an ordinary frame: counter next(c) (continuous, so the receiver acts on its ARMED = 0), the next
page in the sequence, this tick's reason. The divider **restarts**: the next periodic frame goes out 3 ticks later.
Two closing ticks in a row send two frames 4 ms apart (a mailbox frame takes about 0.2 ms [emulated]).

Consequences, each a tested property:
- **the last frame sent before any not-called tick shows ARMED = 0** (or no frame was ever sent), and more
  generally, while the last 0x6B2 sent shows ARMED = 1, the EPS is still armed at the end of every tick
  (`tests/test_properties._tele_ok`, `_not_called_ok`);
- with stock frames only, ARMED is never 1, so no frame is ever sent (property iii);
- frames are built at least 1 tick and at most 3 ticks apart while the cave is called in angle mode; on the wire a
  frame can be held back by bus traffic, and a 0x6B2 refused as busy is replaced by the next build with the same
  counter (3.0, revision 2.5.4).

A refused closing 0x6B2 (3.0) leaves the receiver on its last fresh frame until the 36 ms age limit; the EPS needs a
STANDBY after any disarm, so a DRIVE in that window is not acted on [inferred from 2.1]. Revision 2.5.4: if it was
refused as busy, its counter goes out on the next pair (3 ticks later, the divider having restarted), which shows
that tick's ARMED; if the cave is not called again (a predicted gap), nothing more is sent and the next run starts at
counter 0 as always.

**A detected call gap** (revision 2.4, 2.6): the first call after an unpredicted gap sends both frames at once with
reason 12, counter 0, page IDENT and ARMED 0 (there was no closing frame before it). A state fault (reason 13) also
sends both frames at once, with the ordinary counter; the next call restarts at counter 0.

**A call gap** ends a run: the last frame before it is the closing frame of the predicting tick, with ARMED = 0 and
reason STOCK_INHIBIT. The first frame after it has ctr 0 and page IDENT, and ARMED = 0 unless that tick's frame was a
good STANDBY (a predicted gap: reason is not 12; an unpredicted one is reported as 12 and is always ARMED 0). Revision 2 sent no frame on the predicting tick unless it fell on the divider, so the last frame before
a gap could show ARMED = 1 (golden `rev2/ticks_gaps`, tick 99; opendbc_port REPORT_layout2 4.3).

### 3.4 What changed from layout 1

| frame | layout 1 | layout 2 |
|---|---|---|
| 0x6B2 | byte 5 bit 1 CLAMP | ARMED (CLAMP moves to 0x6B3 byte 1 bit 4 as TGT_CLAMP) |
| 0x6B2 | counter 0..15 free running, carried on across gaps | 0 = first frame of a run, then 1..15 |
| 0x6B2 | THETA, REF, RATE, RUNNING, REF_LATCHED, FAULT, REASON, checksum | unchanged, same bits |
| 0x6B3 | every 6th tick | every 3rd tick, same tick as 0x6B2 |
| 0x6B3 | byte 0 LAYOUT 1, counter | LAYOUT 2, counter with the 0x6B2 rule |
| 0x6B3 | byte 1 BUILD_ID | page + 5 identification flags; BUILD_ID moves to page IDENT byte 4 |
| 0x6B3 | bytes 2-3 AUTH, LAW_LATCHED/GL | SLOT (bytes 2-3); AUTH, LAW_LATCHED/GL move to page LAW bytes 4-5 |
| 0x6B3 | bytes 4-5 SLOT (every 6th tick) | SLOT in bytes 2-3 of every frame (every 3rd tick) |
| 0x6B3 | byte 6 DRIVER | page LAW byte 6 |
| 0x6B3 | - | new: CAL_ID, I_TERM, D_PRE, MOTOR, TBAR, D_SAT, RL_ACTIVE, STOCK_CLIP, SHAPER_CLAMP |
| both | - | revision 2.1: closing frames off the divider (3.3), BUILD_ID 0x03; no bit moved |
| 0x6B3 | layout 2 | revision 2.2, layout 3: page 5 SPEED in the second TBAR slot; LAYOUT 3 |
| both | one counter-0 frame per run | revision 2.2: two counter-0 frames (both 0x6B3 IDENT); BUILD_ID 0x04 |
| 0x6B3 | layout 3: byte 1 bit 3 SHAPER_CLAMP, MOTOR byte 6 = 0 | revision 2.3, layout 4: byte 1 bit 3 AUTH_CLIP; SHAPER_CLAMP in page MOTOR byte 6 bit 0; LAYOUT 4; BUILD_ID 0x05 |
| both | reasons 0..11 | revision 2.4: reasons 12 CALL_GAP and 13 STATE_FAULT in the same 4-bit field; BUILD_ID 0x06; no bit moved, LAYOUT 4 |
| both | a refused frame's counter is consumed | revision 2.5.4: a 0x6B2 refused as busy hands its counter and page back (3.0); BUILD_ID 0x0B; no bit moved, LAYOUT 4 |

## 4. Reason codes (4 bits)

0 STEERING, 1 NO_REQUEST (stock frames or STANDBY), 2 MODE_SWITCH_PENDING, 3 PROTOCOL, 4 JUMP, 5 STALE,
6 ANGLE_INVALID (reference not latched or SAS invalid), 7 AUTHORITY_ZERO (override law), 8 STOCK_INHIBIT
(LKAS state != 6, variant not 1..4, fault word & 0x600, or a call gap predicted for the next tick; disarms),
9 ANGLE_MISMATCH (theta vs SAS), 10 CAL_INVALID (calibration magic/version/length/sum, or G outside g_min..g_max),
11 SPEED_INVALID (revision 2.2: 0xFFF8A168 set; not latched, ARMED stays 1), 12 CALL_GAP (revision 2.4: a call gap
the cave did not predict, detected on the first call after it; disarms), 13 STATE_FAULT (revision 2.4: a state word
outside its invariant; slot 0, block re-initialised next call).
Priority, high first: 13 (checked before everything), 10, 12, latched fault, 8, 1, 2, 6, 11, 7, 0. Latched: 3, 4, 5,
9 (until STANDBY). 10 never clears. 12 and 13 are one-call reasons; ARMED is 0 after them. The 0x6B2 FAULT bit is set
only by a non-zero fault word (a latched 3, 4, 5 or 9; or a corrupted word, then with reason 13): reason 10 normally
goes out with FAULT 0; a receiver latches it on the reason alone
(receiver rule R3, section 3).

## 5. Identification

- F188 becomes `KSD5+3210X+C+00` by one byte: the immediate of `mov #0x2d,r2` at 0x37ED6 (byte 0x37ED7, 0x2D -> 0x2B).
  r2 supplies positions 4, 10 and 12, so all three separators change together [read 0x37ED0-0x37F1E].
  opendbc's Mazda fingerprint regex `[A-Z0-9-]{11,16}` rejects '+'; opendbc needs the new string and a wider regex.
- F111-F113 ("KSD5-3210X-A-", r6 at 0x37E4C) and the three "G0H7480A" copies (0x20800, 0x409C4/0x409D0 read by
  0x30D54) stay stock [read].
- BUILD_ID 0x0B (revision 2.5.4), 0x0A (revision 2.5.3), 0x09 (revision 2.5.2), 0x08 (revision 2.5.1), 0x07 (revision 2.5), 0x06 (revision 2.4; 0x05 revision 2.3; 0x04 revision 2.2, 0x03 revision 2.1, 0x02 revision 2) and CAL_ID (16-bit CRC of the
  calibration block) in 0x6B3 page IDENT; LAYOUT_VERSION 4 in every 0x6B3. A layout change bumps LAYOUT_VERSION; any cave code change bumps BUILD_ID; any calibration change
  changes CAL_ID by itself (the builder computes it). Two images with the same BUILD_ID and CAL_ID have the same code
  and calibration (Honda review row 20). CAL_VERSION 8 (revision 2.6.1: kv_q16 s32[6] and kv_sat s32 after ffcap_d,
  4156 bytes; revision 2.6.2 reads the same blocks, BUILD 0x0C kept, see the 2.6.2 note at the top). CAL_VERSION 7 (revision 2.6.0: flags bit 0 is FLAG_WOP_LPF, 4128 bytes). CAL_VERSION 6 (revision 2.5: seed_n u16 and seed_n_cmp u16 before sum_fix, 4128 bytes). CAL_VERSION 5 (revision 2.4: the v4 layout, 4124 bytes, under the 2.4 bounds; a v4 block is refused, so a
  block built before the bounds cannot be flashed with 2.4 code). CAL_VERSION 4 (revision 2.3: auth_d and ffcap_d
  after i_max_q16, 4124 bytes; 3 = revision 2.2 with rate_row, 4076 bytes): a block of any other version is refused (CAL_INVALID) and
  the other way round.
- **Calibration address** (revision 2.5): CAL_ADDR 0x4EC00, block 0x4EC00..0x4FC1F (4128 bytes), 992 bytes free above
  it to 0x50000 (revision 2.6.1: 0x4EC00..0x4FC3B, 4156 bytes, 964 free); code window 0x4BB00..0x4EBFF, 3772 bytes above the BUILD 0x06 end (0x4DD43, firmware
  REPORT_24_partial). The 2.5 additions are estimated at 0.8 KB (seed routine about 0.3 KB, split range check and index
  lists 0.3 KB, guards and permit 0.2 KB) [inferred]; at twice that, 2.1 KB stay free. 0x4F000 is refused by builder
  check 4.7 (a v6 block would end at 0x50020). The stock word at 0x42FEC (VALUE 0x0004F000, not a pointer) now names
  offset 0x400 inside the block (a clamp_row byte); it stays pinned by value. Compact range-table rows were not
  adopted (the move gives the room; they stay an option). Builder: take CAL_ADDR from consts, re-check 4.7 and the
  cave/link window end at CAL_ADDR, patch the second literal 0x48C00, pin ROM 0x56438 = 0x02EE, attribute allowed RAM
  writes per entry (0xFFF85C6E to the seed routine's PC range only). Firmware: linker script code end 0x4EBFF, the
  seed routine and its unit harness (bare core, 0x4B734 stubbed as a stop: its callees touch peripherals; the entry
  stop at 0x48B3C after the jsr/n), stack depth of the seed path = its frame + 0x4B734's depth (unmeasured).
  Flasher notes: the image changes as a whole (no address-specific step); a calibration-only reflash, if ever used,
  starts at 0x4EC00 [open: sector size].
- **Calibration address** (revision 2.3): CAL_ADDR 0x4E000 (was 0x4F000), block 0x4E000..0x4F01B, 4068 bytes free
  above it to 0x50000; the BUILD 0x04 cave code ends at 0x4D38B, leaving 3188 bytes for code growth below the block.
  Inside the builder's cave window 0x4BB00..0x4FFFF. The stock word at 0x42FEC equals 0x0004F000, the 2.2 CAL_ADDR, by
  coincidence; the builder pins it as a non-reference by value. With CAL_ADDR 0x4E000 the coincidence is gone (no word
  names the block's start); 0x4F000 is now offset 0x1000 inside the block (a rate_row entry), so the pinned word still
  points into calibration data and the builder's pin stays meaningful and must stay.
