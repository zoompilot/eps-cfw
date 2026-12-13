# ADOPTED amendment to 8.6 refuse, spec 2.5.4 (accepted by the owner 2026-12-08; criteria.md amendment A86)

Status (2026-12-08, later the same day): ADOPTED. The owner accepted the restated rule of section 4. It is now
criteria.md "Amendment A86", appended as a dated amendment written after the failing run, with the literal rule kept
there as history, and proof/evaluate.py implements it from the run files with its own negative controls. The rest of
this file is the proposal and its diagnosis as written before the decision, unchanged; its status line read:

> Status: proposal only. criteria.md is unchanged. The 2.5.4 suite result for 8.6 on cal_target_r5 stays **fail**
> against the literal rule "refuse: 0x5038 equal to m1_good of this image on every tick". Nothing in this file turns
> that into a pass. Written 2026-12-08 after the run, so it is a post-hoc proposal and should be weighed as one.

## 1. Literal result

Image 802b4f42c62d... (BUILD 0x0B, cal_target_r5), drive 279, 50 s, `--m1 refuse` against `--m1 good`:

- 12694 monitor rows; 0x5038 differs on exactly one: row 10654, t = 42.8402 s, refuse 25, good 24.
- The same row's slot 0xFFF85094 also differs: 77 against 74. The rows before and after are equal.
- Both runs: 0 spec mismatches over 3625 cave calls, no stray writes, no 0x6B2 counter jumps on the wire.
- cx5_0/refuse passes literally. The 2.5.3 image a2785ae3 (BUILD 0x0A, same calibration) passed literally on 279.

Evidence: proof/out/802b4f42.../p3/279/m1_{refuse,good}.pkl; proofs/wp8.6-fault-injection.json.

## 2. Diagnosis

The cave computed a different slot because it read a different stock input, not because of anything the refusal
changed in its control state.

**Input words read at call 10654** (the cave's own entry snapshot, all 36 words compared):

- The only word that differs is 0xFFF8434C (M_REL, motor angle in 1/16 deg): refuse read 65439 (-97), good read
  65441 (-95).
- Every other word is equal, 0xFFF8406A included (335 in both).
- In the good run an ISR rewrote 0xFFF8434C between cave entry and the snapshot read. In the refuse run it did
  not, so the two runs sampled the motor angle on opposite sides of an ISR update, 2 counts (1/8 deg) apart.

**Spec cross-feed** (proof/diag254_86.py: loop.py imported unchanged, spec state recorded per call; both reruns
reproduce the proof runs' logs and inputs byte for byte):

| spec pre-state | inputs | slot |
|---|---|---|
| refuse run's | refuse run's reads | 77 |
| refuse run's | good run's reads | 74 |
| good run's | refuse run's reads | 77 |
| good run's | good run's reads | 74 |

- The slot is a function of the reads alone.
- The two pre-states differ only in the transmit fields that the hand-back is meant to change: ctr_fast, ctr_slow,
  tx_fast, tx_slow, page_ix.
- The stock code then turns slot 77 into 0x5038 = 25 and slot 74 into 24.

**After the tick** (whole run, all 3625 calls):

- The control fields (slot_last, slot_consumed, theta16, d_pre, slot_cmp) differ for one call only (10655, the
  previous-tick memory). They are equal again from 10656.
- At 10655 stock 0xFFF850DE is 1428 against 1427, the stock response to 25 against 24. The slot is 74 in both.
- Only one other call ever has a differing control field: 11101, d_pre 239 against 240, after a one-count
  0xFFF8406A difference at 11100. The slot is 0 in both, so 0x5038 is equal.
- Over the run, 34 calls read a differing input: 0xFFF8406A on 29 calls, 0xFFF8431C on 3, 0xFFF850DE on 3, and
  0xFFF8434C on 1. Only one of them, 10654, changed a slot.

Files: diag/cross_10654.txt, diag/state_check.txt and diag/x_m1_*.{pkl,side.pkl,log}, all under
proof/out/802b4f42.../.

**Why the read point moved.** These are whole-firmware timing differences; the control behaviour is unchanged:

- With `--free-cave` (the cave costs no cycles), refuse and good are equal on every row.
- With `--refuse-mark other`, the busy mark is not the cave's own handle, so there is no hand-back. The timed run is
  then also equal on every row.
- What moved is the cost of the hand-back path. Under 2.5.3 a refused can_transmit(2) still went on to call
  can_transmit(1) for the 0x6B3; those calls cost 149 cycles less than the good run on average.
- Under 2.5.4 the hand-back skips the 0x6B3 call. The 52 calls where the spec reports 0x6B2 refused (hand-back)
  cost about 950 cycles less on average than the good run, 609 to 2517 less. The 26 calls where only the 0x6B3 is
  refused cost 425 less on average.
- The emulated bus also carries 26 fewer 0x6B3 frames: 1047 against 1073 on mailbox 54.
- Cave entry is anchored to the 4 ms tick, but these differences shift later entries by fractions of a
  microsecond. The first drift appears at tick 9470, right after the first hand-back at 9469.
- Whenever such a shift moves an entry across an ISR firing, that ISR lands inside the cave's entry-to-snapshot
  window in one run and outside it in the other. On those ticks the whole call moves by the ISR's length, about
  92 us (7300 cycles), as at tick 9475.
- 0x0B: 10 ticks where only one run's window holds an ISR, 34 calls reading a differing input, 1 slot change.

**The 2.5.3 base image has the same effect, only smaller and with no visible result:**

- Entry drift above 0.05 us appears on 165 calls, starting at 9470.
- Two calls (11556, 11557) read 0xFFF8406A one count apart.
- The ISR-in-window ticks are the same set in both runs, and no slot differs.
- It passed literally because no differing read happened to change a slot. The rule did not establish
  equivalence on 2.5.3 either; it was not tripped.

## 3. Could this happen on the car

Yes. On the real EPS, where the motor-angle and motor-speed ISRs land relative to the 1 kHz / 4 ms task is not
fixed. It moves with bus load, CAN interrupt timing and any change in the cycles spent before the cave call. Stock
code has the same property. So a refusal, or any other timing change, can make one tick sample the motor angle a few
hundred microseconds earlier or later.

Why this is benign:

- The effect is one tick's motor-angle sample: here 1/8 deg, giving slot 77 against 74 and 0x5038 25 against 24.
- That is the same size as a sample taken on either side of an ISR update in normal running.
- No cave state diverges beyond the next call's previous-tick memory, which reconverges.
- No limit, clamp or monitor is involved, and the spec still matches the cave exactly on every call.

## 4. Proposed restated rule for refuse (8.6)

The refuse scenario passes when all of the following hold:

- (a) **Free-cave identity:** with `--free-cave`, refuse equals m1_good on 0x5038 on every tick.
- (b) **Zero mismatches:** in the timed refuse run, 0 spec mismatches, no stray writes and no 0x6B2 counter jumps.
- (c) **Every difference traced:** in the timed run, every tick where 0x5038 or the slot differs from m1_good is a
  call whose cave-read input snapshot differs from m1_good's. The spec, fed that snapshot from either run's
  pre-state, must give each run's slot (the cross-feed above).
- (d) **Control state reconverges:** within 2 calls of a differing read, the control part of the state block (all
  fields except ctr_fast, ctr_slow, tx_fast, tx_slow, page_ix and tx_pending) is equal again.
- (e) **Stated in the result:** the result lists the differing ticks, the words, and the size of each 0x5038
  difference.

This is the same move L6 made for stress, where identity is measured with the cave's time cost removed.

**Under this rule:**

- 279/refuse on 802b4f42 would pass:
  - (a) 0 rows differ;
  - (b) holds;
  - (c) 1 differing tick, traced to 0xFFF8434C;
  - (d) reconverges at the next call.
- Additional check, already run: `--refuse-mark other`, timed, gives 0 rows differing.

The literal 2.5.3 rule stays in criteria.md until the owner decides. If the amendment is adopted, it should be
appended to criteria.md as a dated amendment, and evaluate.py should implement (a)-(d) from the run files, with its
own negative control. Neither has been done.
