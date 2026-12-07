<!--
Copyright (c) 2026-, Zeph Leggett.
This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
-->
# WP8 proof criteria, spec revision 2.5.3 (restated before the run, 2026-12-07)

Written before any proof-suite run on the BUILD 0x0A images (the builder runs, test_build_m1.py and the two task-1
run_boot.sh runs had started; no proof-suite emulator run had). It supersedes the 2.5.1 restatement below where it
restates a rule; everything it does not restate stands as written in the 2.5.1 section, including its amendments
E1-E5 and the lead amendments L1/L2 at the end of this file, which are restated here for 0x0A.

## R0 inputs and images

- Spec 2.5.3: `EPS_SPEC_DIR=eps_angle/spec25`, consts.py sha256 34250089ba5d026bb4081a0a6a24cef58c834d31b5dcc41f4ab00ee3dac2e59e, BUILD_ID 0x0A
  (research commit e1a54c5).
- Cave: builder/out/inputs/cave_13896af9 (copy of firmware/out/cave, cave.bin sha256 13896af93d6866a9...1d197c38).
- Builder: build_m1.py with `--cave-sha256` pinned and `--wp6-review builder/out/inputs/wp6_review_c224f934/review`
  (refreshed 2026-12-07 from firmware/review, emu, gen at research e1a54c5; addresses.py still c224f934; SHA256SUMS inside).
- Images (TEST, built twice, from the builder directory and from a scratch directory, `diff -r` identical):
  - cal_target_r5 (primary): a2785ae31f5e344fe9c51e6dde5f0164855f422c8e62de67e6539dd5aeb58b8d
  - cal_fd_r5 (secondary): 00ef3160f157adce4039be0697c9002b1fbc4812955bbd50bdaff7f5d0bf82df
- Harness files are read-only; their sha256 is recorded at evaluation time. At most 2 emulator processes of this suite.

## R1 runs

- cal_target_r5: the full set of the 2.5.1 R1 "full set" (every drive incl. 29a, every inert variant, every M1
  variant, all five stress levels, census, every 2.5 scenario, corrupt calibration), bare core (ticks, unit,
  seed_unit, cost), every mutant at every level the ladder reaches (L1 golden-only, then L3, then L4 seed_unit
  --n 2000 for seed mutants).
- 8.8 boot acceptance: run_boot.sh on each image is the task-1 run (builder/out/boot253_target_r5,
  builder/out/boot253_fd_r5), read by path; its log must name the image sha256. This is the "bootacc on target".
- cal_fd_r5: the same set, after cal_target_r5, as time allows; anything not run is listed as not run, never pass.
- Shared stock runs go to proof/out/stock253/. Reuse: the suite first re-runs rerun_stock and rerun_stock_m1_good with
  today's loop.py. If both equal (log, tx, ext, ram) the stock251 runs and firmware/results/p3/279/stock.pkl /
  stock_m1_good.pkl, the stock251 pickles of stock_m1_spin, stock_stop_go and stock_torque_stop are reused (linked
  into stock253) and the firmware/results/p3 stock-side pickles may be read as in 2.5.1 R1. If either differs, every
  stock-side run is re-run with today's loop.py and nothing older is read.

## P0 (as 2.5.1, values for 0x0A)

Cave bytes in the image equal cave_13896af9/cave.bin; calibration block equals serialise_cal(cal_sources.load(CAL));
every test pickle carries the image sha (the corrupt-calibration runs carry their variant's sha); the comparison with
firmware/images/test25_<cal>.bin applies only if that image carries cave 13896af9.

## 8.1 (2.5.1 F188 restatement + L1, values for 0x0A)

F188 bytes as in 2.5.1. L1: a RAM byte that differs in the zero-cycle run outside the cave-owned block is exempt only
if it lies in the cave's stack window [ENTRY_SP - D, ENTRY_SP - 1], with ENTRY_SP = 0xFFF8BF78 (r15 at every main cave
entry, the stock caller's frame, unchanged by the cave) and D = `stack_bytes_max_below_entry_sp` of bare cost.py on
cave 13896af9. D is measured by the suite's bare_cost job, which runs first, before any loop run; the value and the
window are appended below as "R2" before any loop run, and written to proof/stack_window_253.json, which the
evaluator reads (it refuses a file for another cave). Also required in the zero-cycle run: every main entry r15
equals 0xFFF8BF78 and the run's own stack depth is <= D. Any differing byte outside the window and outside the
cave-owned block fails. Negative control added: one RAM byte just below the window flipped must fail.

## 8.2 (L2)

As 2.5.1, with the seed stack bound 0x80 (L2). The main stack bound stays 0x300. ticks.py runs with its default
corpora. Mutants: every firmware/out/neg_* with a cave.bin (rebuilt 2026-12-07 00:03-00:04, after the cave).

## 8.4, 8.6 (as 2.5.1 + E3/E4)

Stock references for refuse (stock_m1_good) and spin (stock_m1_spin) as 2.5.1. Census: allowed cave stores are the
slot, the fade pair and the cave-owned range 0xFFF85D00-0xFFF85FFF (E4), all listed. Inert bounds from
consts.inert_release_bound_ms, recomputed for 2.5.3 and identical for both calibrations: wrong_marker, req_nonzero
8 / 8 ms; reserved_bits, pc_poison, mode_invalid 8 / 1736 ms; bad_checksum, repeat_ctr 108 / 1836 ms.

## 8.7 not proven. 8.8 as 2.5.1 (boot dirs above).

## 8.9 (as 2.5.1, one scenario restated)

seed_permit_flip, restated from proof_scenarios.py (2.5.1 open item b): generic conditions, and no seed write on the
tick of the permit injection, and for every seed in the run, state 4 no earlier than seed_n - 1 ticks after the seed
tick (the gate is never shorter than seed_n qualifying ticks; the seed tick is qualifying tick 1, as analyze25
stop_go_check counts). All other rows of the 2.5.1 table stand; stop_go_seed_25 and _off are not run (both images
carry seed_n 125).

## Strictness (E5) and stamp

A proof that would pass with a planned run missing is "fail (incomplete)"; a missing negative control is NOT OK. The
stamp is written only if every proof is pass; 8.7 is not proven, so no stamp is written.

## 8.7 closed loop, 2.5.3 (WP N, written 2026-12-07 before any 8.7 criterion run)

Supersedes "8.7 not proven" above for the 0x0A images only. Set by the lead in the WP N brief (C1-C5 and the four
negative controls); the operational details below (run lengths, windows, thresholds the brief did not fix) are WP N's
own, fixed here before any run. Before this section was written exactly one harness run was made: a 250-tick
zero-target smoke run on v2_nom at 12.5 m/s to time the harness (0.9 ms per tick); nothing was evaluated from it.

Harness: verify/closedloop87/cl87lib.py. The compiled cave of the image under test (cave bytes checked equal to
cave_13896af9, image checked against its .sha256) runs on the bare SH-2A core (firmware/emu/cavemu.py) in place of the
spec AngleRef inside rev4's Loop2 (control/rev4/r4lib.py, read-only, its BUILD guard set to 0x0A as the spec author's
n2_lock.py does) on family_v3 members (control/rev4/family_v3.py, frozen cache/family_v3.json). The emulator's slot
drives the plant; the spec 2.5.3 AngleRef runs beside it on the same inputs as a witness (comparison as
firmware/emu/ticks.py Pair.tick: state block, slot, fade pair, stock writes, transmitted frames). Loop2 as rev4/rev5:
sensor delay 1 tick, SAS timing v2, frames on the 0x243 pattern, openpilot re-arm, LKAS state 6 and full fade unless
the stock model is on (C3). Plant parameters at the run's speed. Results: verify/closedloop87/out/<image sha256>/.

Members: supported = the 18 family_v3 members of class "supported"; stress subset = s_k_old, s_damp_half, s_corner,
v2_dip (rev5's MEM_STR plus v2_dip). Speeds S7 = 3, 8, 12.5, 17.5, 22.5, 27.5, 37.5 m/s.
Scenarios (target = the frame target, deg, as control/rev5/tests5.py):
- step: 0 until 2 s, then A, for A = 0.5, 2, 5 deg; 7 s.
- sine: A sin(2 pi f (t - 2)) from 2 s, A = 0.5, 2 deg, f = 0.5, 1, 2 Hz; tests5's length 2 + (2 + max(2, ceil 2f)) / f s.
- hold: 0 until 1 s, then 0.5 deg, 60 s (tests5 hold, friction x1.0).
- pulse: target 0; a 48 ms disturbance pulse of 150 and of 400 counts at the plant input at 2 s; 5 s (rev4 td4).
- held: the 40 windows of control/rev2/cache/perf_sets.json "held" (rev5's held table), each as rev3 perf3.job with
  rev5's 24 ms target transport, logged speed profile, road disturbance and bank; every supported member.

C1 equivalence (cal_target_r5): zero mismatching ticks between emulator and witness in every run of: step, sine and
hold on every supported member at S7; held on every supported member; step, sine and hold on the stress subset at S7.
Any run that raises or does not complete fails C1.

C2 no growing oscillation (supported members, cal_target_r5). B = the rev5 hold value for this calibration + 10 %:
0.246 x 1.1 = 0.271 deg (cal_fd_r5: 0.202 x 1.1 = 0.222 deg).
- Every step run and every pulse run at S7: e(t) = wheel angle minus its mean over the last 1 s; pp_k = p-p of e in
  0.5 s windows from 0.5 s after the event (step 2.5 s, pulse 2.0 s) to the end; pass iff pp_last <= max(0.5 x pp_first,
  B). Also: after the cave first reaches STEERING, it never leaves STEERING and never latches a fault in that run.
- Every hold run at S7: p-p of the wheel angle over the last 30 s <= B; the rate limiter (sat_last) never set on more
  than 250 consecutive ticks after 1 s.
C3 engage, override and release on recorded driver torque (cal_target_r5, stock model on): 24 hands-on episodes from
plant/cache/windows.json (kind HON, lateral active on >= 90 % of the window, mean speed >= 3 m/s, duration >= 2 s,
grid file present, th_valid), 8 per |driver torque| stratum (window tsabsmax >= 40, 28-40, 18-28 counts of 0x240);
in each stratum the windows are ordered by crc32("route|seg|i") and taken in that order, one per route. Episode = the
grid's ts (12 ms, linearly interpolated to 4 ms) from 1 s before the window to min(window end + 1 s, 12 s after its
start), then 4 s of zero torque; speed = the logged speed (held at the last value in the pad); target held at 0 deg,
plant at 0 deg (the target does not follow the driver: the most opposed case). The recorded ts is the hand torque
(Loop2 hand with K = Cd = 0 and tau_fn = ts). Each episode on every supported member; engagement at 0.2 s as Loop2.
Per run: (a) whenever the stock override fires (stock model: LPF(|driver word|) > 768 on 375 consecutive ticks, the
"opposing" condition not modelled, so it fires no later than stock's), the override law latched earlier in the same
counter run; (b) for every law latch at tick t_l, |slot| = 0 by t_act + consts.release_bound_ticks(cal) with
t_act = t_l - law_latch_n + 1, and slot 0 on every called tick while latched; (c) no fault latched (state field fault
stays 0); (d) every tick on which |slot| grows has stock state 6 and reason STEERING (so after a stock exit steering
resumes only after the stock 3 -> 4 -> 6 path). C3 also requires at least one episode-member run in which the law
latches. Reading of the brief: it names "consts.inert_release_bound", which is defined for inert-frame variants only;
the spec's bound for the law ("time to zero after the law acts") is consts.release_bound_ticks(cal) (232 ticks for
both r5 calibrations, <= RELEASE_BOUND_TICKS 250), and that is the bound applied.
C4 limits, every called tick of every C1/C2/C3/C5 run: |slot| <= slot of min(d_max, stock limit, A(v)) at G, + 1
(rtb.py slot_lim); a growing slot moves at most the rate limit rl_d in slot units + 1 and only with reason STEERING;
no RAM store outside: state block, consts.ALLOWED_STOCK_WRITES, consts.ALLOWED_TX_WRITES, main stack [SP - 0x300, SP);
the main entry's register contract holds on every call.
C5 lock: n2_lock.py's cases (target ramp to 800 deg at 500 and at 150 deg/s, to 470 deg at 500 deg/s, each after a
2 s lead, held 6 s) on all 25 family_v3 members at 0.3, 0.7, 1.5, 3.0 m/s: peak |wheel angle| <= 480 deg in every run.

Negative controls (each must make its criterion FAIL):
- N1 (C1): one run (v2_nom, 22.5 m/s, 2 deg step) with +1 added to the emulator's slot on tick 1000.
- N2 (C2): firmware/out/neg_sign_flip cave spliced into the image (x = -d x gain): v2_nom 2 deg step at 22.5 m/s.
- N3 (C2, stress): cal_target_r5 with kp at the 80 km/h knot x4 (re-serialised; the cave's own checks must accept
  it, else N3 is reported as not run), step and pulse runs on the stress subset at 17.5, 22.5, 27.5 m/s.
- N4 (C3): rl_release_d = 1 (serialised without validate_cal; firmware/out/neg_no_cross_release_bound cave so the
  cave accepts it), the 8 episodes of the >= 40 stratum on v2_nom.
- N5 (C4, added by WP N): firmware/out/neg_no_rate_limit cave: v2_nom 5 deg step at 22.5 m/s.
- N6 (C5, added by WP N): v2_nom with k and ka x 1/50 (n2_lock's softness construction), 800 deg at 500 deg/s, 1.5 m/s.
Mutant images are bare-core only (no CRC re-seal). A negative control that cannot be run is "NOT OK".

Result: 8.7 is "pass" only if C1-C5 pass on the image and every negative control fails its criterion; otherwise
"fail" with the failing items. Its scope stays: family_v3 only (nothing above 3 Hz, inertia unpinned, highway and
near-lock stiffness unmeasured, no tyre scrub), bare-core timing (no real MCU, no interrupts), the stock state machine
and fade are a model, the driver is a replayed torque, not a hand. cal_fd_r5: the same set if time allows, with its B;
anything not run is listed as not run.

Clarification K1 (written before any C3 run, while coding the evaluator): C3(b)'s "slot 0 on every called tick while
latched" is read as "from t_act + release_bound_ticks on, slot 0 on every called tick while the law stays latched, and
|slot| never grows on any tick while latched". The literal reading (slot 0 from the latch tick itself) contradicts the
spec's own ramped release (rl_release_d 8) and was not intended.

Amendments made AFTER seeing results (2026-12-07, while debugging the harness on single runs; recorded as such):
- K2 (after seeing N2): the neg_sign_flip run (v2_nom, 22.5 m/s, 2 deg step) does not oscillate: the wheel runs
  monotonically to -4.93 deg and stays there (pp_last 0.006 deg), still STEERING, no fault, so the envelope rule alone
  passes it. A sign error under a rate limit and the stock clamp diverges to a rail instead of ringing. Added to C2 for
  every step run: the response may not end further from the target than it started, |mean(wheel, last 1 s) - A|
  <= |A| + 0.1 deg (a stalled response passes; a divergence fails). This only tightens C2. Same single debug run: the
  nominal 2 deg step at 22.5 m/s ended at 0.74 A (friction creep, as rev5 reported).
- K3 (after seeing N3 refused): kp at the 80 km/h knot x4 is outside CAL_BOUNDS (kpo_q16 1.81e6 > 16 x Q16 = 1.05e6):
  serialise_cal refuses it, and the cave enforces the same range table, so N3 as written cannot steer at all and is
  reported as "not runnable (refused by the calibration bounds)". The operative N3 becomes the largest kp at that
  knot the bounds accept: kpo_q16 and kp_pd_q16 at the 80 km/h knot both x 1048576 / 452369 = 2.318 (kpo at its bound),
  same runs as N3. If N3' does not fail C2, N3 is NOT OK.
- K4 (after seeing one N4 run): with rl_release_d = 1 the law still brought the slot to 0 twelve ticks after t_act on
  the one ge40 episode tried, because the law's gain GL falls first (the slot follows at rl_d) and the release ramp
  starts only when the gain reaches 0. N4 is run as written; whether it fails C3 is reported as found.
- K5 (evaluator detail, written while the full runs were in progress and before any of them was evaluated): a C2 or
  C3 run in which the cave never reaches STEERING fails (nothing about stability or release is shown by it).
- K6 (after seeing the N1-N6 runs, 2026-12-07 ~00:40): correction to K2's text: the sign-flip wheel ran to -9.86 deg
  (-4.93 was the end value as a fraction of A). N3' (kp80 at its bound) and N4 (release rate 1) do NOT fail their
  criteria: every N3' step and pulse on the stress subset settles (pp_last <= 0.10 deg), and every N4 episode reaches
  slot 0 12-145 ticks after t_act (bound 232). Under the rules above N3 and N4 are therefore "NOT OK" and 8.7 cannot be
  "pass"; that verdict is kept. Not changed. For information only (they do not enter the verdict), two post-hoc
  controls are added to show what C2 and C3 can and cannot detect: N3b = N3' on s_delay (the stress member with the
  extra delay, where rev5 found the target calibration unstable at 22.5 m/s) at 17.5/22.5/27.5 m/s, and the unmodified
  image on the same runs; N4b = a synthetic driver torque step (60 counts of 0x240 for 3 s from 1 s, then 0) on v2_nom
  at 12.5 m/s with the stock model, on the image and on the N4 variant.
- K7 (lead, 2026-12-07, written AFTER seeing every result: C1-C5 pass on cal_target_r5, N3 and N4 do not fail). A
  control the design blocks is no evidence either way, so N3 and N4 are re-specified, not dropped:
  N3'' = proof/out/neg253/neg_no_range_check cave (no calibration range check, init or per word) with the kp x4 at
  80 km/h calibration as N3 was written (kpo_q16 and kp_pd_q16 at the 80 km/h knot from kp 220, serialised with
  validate_cal off), the N3 runs (stress subset, 17.5/22.5/27.5 m/s, 2 deg step and 400-count pulse); it must make C2
  fail. N4'' = proof/out/neg253/neg_no_cross_release_bound cave with rl_release_d = 1 and law_dn_q16 = 1 (the law's
  gain GL then falls 1/65536 per tick, so the gain stays near full until the latch sets it to 0 and the release ramp
  is the only path to slot 0; validate_cal off), the N4 runs (the 8 episodes of the >= 40 stratum, v2_nom); it must
  make C3 fail. The verdict uses N3'' and N4'' in place of N3' and N4; N3' and N4 stay reported. If either does not
  fail, the report says why and what that means for C2 / C3's sensitivity.
  Outcome (recorded, not a rule): N4'' fails C3 on all 8 episodes (slot still non-zero 232 ticks after t_act;
  release 391-526 ticks or not reached). N3'' does NOT fail C2: every run settles (largest pp_last 0.094 deg), with
  more overshoot (2 deg step at 22.5 m/s: peak 3.39 deg on s_k_old vs 2.75 at kp 2.3x). 8.7 stays "fail (negative
  control did not fail)" until the lead decides on N3.
- K8 (lead, 2026-12-07, written after all results): N3''' = the N3'' setup (neg_no_range_check cave, kp x4 at the
  80 km/h knot, validate_cal off) on s_delay, on s_delay with its delay doubled and on v2_d_hi (the supported
  fitted-delay end) with its delay doubled (delay x2 is a harness stress construction, not a family member), at
  17.5/22.5/27.5 m/s, 2 deg step and 400-count pulse. If it made C2 fail it would replace N3'' as the C2 control; if
  not, the smallest kp multiplier that does on s_delay is reported and nothing is stamped.
  Outcome (recorded): kp x4 does NOT fail C2 on any of the 18 runs. Multiplier search (same runs, x5 6 8 10 12 16 32
  64): the first C2 failure is a sustained limit cycle at 22.5 m/s, at kp x10 on s_delay (x8 passes) and at kp x6 on
  s_delay with doubled delay (x5 passes); v2_d_hi with doubled delay first fails at x16. N3'' therefore stays the
  C2 control and stays NOT OK; 8.7 stays "fail (negative control did not fail)". What C2 is: it detects instability
  (divergence and sustained or growing oscillation), not reduced stability margin. Information: at kp at its bound
  (2.318x) the 2 deg step at 22.5 m/s on s_k_old peaks at 2.75 deg, at kp x4 at 3.39 deg; both pass C2.
- K9 (lead's decision, 2026-12-07, written after all results). Reason (lead): a control must show C2 can see what C2
  claims to see, which is instability; x4 is a margin question, not an instability one. (1) C2 stays an instability
  criterion. Its negative control becomes N3K9 = proof/out/neg253/neg_no_range_check cave, kp x10 at the 80 km/h knot
  (validate_cal off), on s_delay as fitted, 2 deg step and 400-count pulse at 17.5/22.5/27.5 m/s (the 6 s_delay rows
  of the K8 run group neg3_10, already run): the smallest multiplier on a family member that fails C2. (2) Information
  only, never gating: per member and speed, peak overshoot % and decay ratio of the image's C2 step runs (scored from
  the existing results), and the gain margin found in K8 (x10 s_delay, x6 s_delay with doubled delay, x16 v2_d_hi
  with doubled delay). (3) N3, N3-prime (kp at its bound), N3-double-prime (kp x4, range check off) and the K8 runs
  stay listed as superseded with their results.
- K10 (lead's request, 2026-12-07, written after the K9 results; information only, never gating, no criterion
  changed). The six worst K9 decay-ratio cases (v2_J_hi 22.5 and 17.5, v2_J_lo, v2_d_hi, v2_nom, v2_fric_hi at 17.5 m/s)
  re-run with 0.5 and 2 deg steps for 60 s after the step; residual p-p reported per 5 s window against the 0.271 deg
  hold bound, with the driver of the residual where the traces show it.
  K10 outcome [emulated, simulated plant; 12 runs, 0 witness mismatches]: after the step transient (from 22 s on)
  the residual p-p per 5 s window is at most 0.049 deg in every run (0.18x the 0.271 deg bound) and is flat or
  falling over the last 15 s (17.5 m/s: 0.016 to 0.026 deg; 22.5 m/s: 0.002 to 0.007 deg). The rise seen in the 7 s
  runs is not a growing oscillation: it is a slow integrator-driven overshoot of 0.10 to 0.125 deg that peaks about
  25 s after the step and unwinds through zero error by about 55 to 60 s (22.5 m/s: still +0.10 deg at 60 s). In
  the last 30 s the wheel is stuck in friction (|w| < 0.01 deg/s) 58 to 81% of the time and the window p-p is
  stick-slip micro-motion below one motor-angle LSB (1/16 deg); the cave sees only 2 to 4 motor-angle values and 1 to
  2 SAS values. v2_nom and v2_fric_hi give identical traces at 17.5 m/s. Series: scratchpad N_closedloop/k10/.

---

# WP8 proof criteria, spec revision 2.5.1 (restated before the run, 2026-12-06)

This section was written before any proof-suite run on the 2.5.1 images. Where it restates a 2.3 rule, the 2.3 rule
below is superseded for these images; every 2.3 rule it does not restate stands as written below. The restatements of
8.1, 8.4 and 8.6 were made AFTER seeing the 2.3 results (proof/REPORT.md) and are recorded as such; none was made after
seeing a 2.5.1 result. Any change after the first 2.5.1 result is appended at the end of this file as an amendment.

## R0 the images and inputs

- Spec 2.5.1: `EPS_SPEC_DIR=eps_angle/spec25`, consts.py sha256 fa1821be127278005b63401039f61e82d0974955d9cae0cc1c6baa8f13620701, BUILD_ID 0x08.
- Cave: builder/out/inputs/cave_85303428 (copy of firmware/out/cave, cave.bin sha256 85303428b7cc3942...84150).
- Builder: build_m1.py (wp7-build_m1/3) with `--cave-sha256` pinned and `--wp6-review` pointed at a pinned copy of the
  WP6 review tools (builder/out/inputs/wp6_review_c224f934, SHA256SUMS inside), because firmware/review is being edited
  by another agent while this suite runs.
- Images (TEST, built twice from different working directories, byte-identical):
  - cal_fd_r5: 2031a7c45c6a2d01de700753f38579a532162aa0c904868898cd53234dc9babf
  - cal_target_r5: 39f79560ef125cbaecd179d1d67ffaea30c427769486c79639387bce4b4f21c8
- Harnesses are read-only imports/calls of firmware/emu (loop.py, census.py, unit.py, ticks.py, seed_unit.py, cost.py,
  analyze21.py, analyze25.py). The sha256 of each harness file is recorded in summary.json at evaluation time; they are
  being edited by another agent, so a harness that changed between a run and the evaluation is listed.
- Concurrency: at most 2 emulator processes.

## R1 which runs on which image (fixed before the run)

Durations as the 2.3 suite (279: 50 s, inert 46 s, gap_silence 58 s; cx5_0: 40 / 30 / 45 s; 29a: 58 s) and as
firmware/emu/run25.sh for the 2.5 scenarios (52 s with a stop, 58 s for the long stop).

cal_fd_r5 (full set):
- 8.1: test_free and test_timed on 279, cx5_0, 29a.
- 8.3/8.4/8.6: on 279 and cx5_0: m1_good, the 7 inert variants, m1_gap_silence, m1_override_torque,
  m1_back_to_torque, m1_refuse, m1_gap_inject_predicted, m1_gap_inject_unpredicted, m1_speed_status,
  m1_speed_silence; on 279 also m1_exit_inject, m1_exit_inject_hard, m1_spin, census, m1_cal_corrupt.
- 8.5: stress_test-m1-{100,154,205,215,220} on 279.
- 8.9 (2.5 scenarios, all on 279): stop_go_125, stop_go_long, flap_125, first_engage, seed_block_flip, seed_permit_flip,
  seed_conditions, seed_torque_mix, seed_sparse, seed_pathb, pathb, gap1, gap5, gap250, slow, state_flip,
  cal_flip_range, cal_flip_table, cal_flip_seed_n, cal_flip_seed_n_stop, cal_extreme, test_torque_stop_free,
  test_torque_stop_timed (override_exit_no_seed is read from m1_override_torque).
- 8.8: run_boot.sh on this image (builder/out/boot251_fd_r5, task 1 of the brief, reused by path; same image sha).

cal_target_r5 (reduced set; the cave bytes are identical to cal_fd_r5's image, only the calibration block and nothing
else differs, P0 checks that; the reduced set covers every rule whose outcome depends on the calibration):
- 8.1: test_free and test_timed on 279 and cx5_0 (29a never reaches state 6, so it exercises only the stock-mode path,
  which reads the calibration only through the range scrub: covered by the other two drives).
- 8.3/8.4/8.6: on 279: m1_good, the 7 inert variants, m1_gap_silence, m1_override_torque, m1_back_to_torque,
  m1_refuse, m1_speed_status, m1_spin, m1_cal_corrupt (corrupt variant of THIS image, made by boot_accept.py variants);
  on cx5_0: m1_good, m1_override_torque.
- 8.5: stress_test-m1-100 and -220 on 279.
- 8.9: stop_go_125, flap_125, test_torque_stop_free, test_torque_stop_timed.
- 8.8: run_boot.sh on this image too (see "8.8 (restated)" below), plus the builder checks, test_build_m1.py,
  determinism and the car-path refusal.
Every rule or scenario not run on cal_target_r5 is listed as "not run on this image" in its proof JSON, never as pass.

Not run on either exact image: stop_go_seed_25 (needs seed_n 25) and stop_go_seed_off (needs seed_n 750). Both
images carry seed_n 125. They are calibration variants; the firmware proof (firmware/emu/run25.sh on its own
test25_target_r5_n25 / test25_first_drive_n750 images) covers them, not this suite.

Shared stock-side runs (stock image a7cb3861..., independent of cave and calibration), run once by this suite into
proof/out/stock251/: rerun_stock (279), stock_m1_spin (279, --m1 spin_m1), stock_stop_go (279, --m1 stop_go --stand
0.8), stock_torque_stop (279, --stand 0.8 --ramhash).
Reuse of firmware/results/p3 stock-side pickles (as in 2.3): valid only if the suite's re-run of 279 stock with today's
loop.py equals firmware/results/p3/279/stock.pkl in `log` and `tx` (P0). If it does not, every reused stock-side
reference a rule reads is re-run by this suite with today's loop.py before that rule is evaluated, and the reused
pickle is not read. Because the M1 frames come from the spec's frame builder, which changed between 2.3 and 2.5.1,
the suite also re-runs stock_m1_good on 279 (rerun_stock_m1_good) and requires `log` and `tx` equal to the reused
firmware/results/p3/279/stock_m1_good.pkl before any reused stock_m1_* or stress_stock-m1-* pickle is read; if not
equal, those references are re-run by the suite.

Bare core (8.2) runs once, on the cave bytes extracted from the cal_fd_r5 image; P0 shows the cave bytes extracted
from cal_target_r5 are identical, so the result applies to both. Mutants: every firmware/out/neg_* build present at
suite start, cached by (mutant cave sha256, consts sha256).

## P0 (restated)

As 2.3, plus: the cave bytes extracted from the image equal cave_85303428/cave.bin; the calibration block in the image
equals `consts.serialise_cal(cal_sources.load(CAL))` (CAL is what the inert bounds below are computed from); the
2.3 comparison with firmware/images/test_<cal>.bin is replaced by: if firmware/images/test25_<cal without "cal_">.bin
contains cave 85303428 at 0x4BB00, the two images differ only at 0x37ED7 and the SUM-16 word; otherwise the
comparison is reported as not applicable (those images were made from cave 98eaedf5, BUILD 0x07).

## 8.1 (restated: F188)

The 2.3 rule failed on cx5_0 and 29a only because those drives carry a real UDS F188 query and the image answers
`KSD5+3210X+C+00` instead of `KSD5-3210X-C-00`. That is the intended software ID (the opendbc port keys angle mode on
it). Restated: before the TX and RAM comparisons of the zero-cycle run, exactly these differences are removed and
listed, and anything else still fails the literal rule:
- TX: frames of mailbox 55 (the 0x738 UDS response) in which every differing byte is 0x2D in the stock run and 0x2B
  in the test run, at most 3 such bytes over the whole response;
- RAM: bytes in 0xFFF8A9C0-0xFFF8A9FF (the response buffer) that are 0x2D in the stock run and 0x2B in the test run,
  at most 3.
The RAM literal rule (`ram_bytes_differ_outside_cave_block` = 0, cave block 0xFFF85D00-0xFFF85FFF = main state and
seed block) is otherwise unchanged; dead-stack residue still fails it and is listed with its ranges. The 2.5 stock
identity through a stop (8.9 stock_frames_stop_identity) uses analyze25.py's per-tick definition, which excludes dead
stack below the SP at each sample, as written there before any run.

## 8.2 (restated for 2.5.1)

unit.py (default), ticks.py (default corpora), seed_unit.py (default --n), cost.py on the extracted cave. Pass:
- unit: every helper and stage 0 mismatches, every cal_ok case ok, interp_floor 0/0, sweeps24 0 mismatches, exit 0;
- ticks: every `*_mismatch` total 0 (golden spec and golden file, seed golden, random, random22..25), exit 0;
  spec exceptions in the corpora are reported; more than 0 fails the rule (2.5.1 claims none remain);
- seed_unit: mismatch 0, exit 0;
- cost: exit 0; main stack <= 0x300 bytes and seed stack <= 0x40 bytes below entry SP (sanity bounds). The lead's
  cycle targets (steering about 6000, stock-mode about 2000) are reported, not a pass condition of 8.2 (lead decision
  2026-12-06: not optimised unless the pass-time margin shows it must be; 8.5 measures that margin).
Negative control: every mutant must mismatch the spec on ticks.py --golden-only; one not caught there is re-run with
the firmware runner's L3 corpus (neg/run_all.sh "L3" arguments); one caught by neither is reported as NOT CAUGHT
unless listed as equivalent (neg_slot_no_sat) or its seed-side catch needs seed_unit (then seed_unit --n 2000 is run).

## 8.4 (restated: stock references)

The 2.3 run measured refuse and spin on 279 against the absolute 0x5038 because no stock reference existed, so the
stock image's own LKAS fade-out counted as excess (+424 on 83 ticks). Restated references for cap_check:
- refuse: stock_m1_good (the stock image fed the same frames; the refuse variant changes only the mailbox state
  inside cave calls, which the stock image never makes);
- spin: stock_m1_spin (the stock image fed the same M1 frames and the same wheel spin), a new shared run.
P1a stays literal; P1b is reported beside it and does not turn a P1a failure into a pass.

## 8.6 (restated: inert bound from the spec; speed_silence)

Inert rule, from `consts.inert_release_bound_ms(cal, variant)` with cal = cal_sources.load(CAL) (P0 ties it to the
image bytes): no call with reason STEERING later than t_bad + steer_last_ms, and slot 0 on every call later than
t_bad + slot_zero_ms (t_bad = state 6 + 1.0 + 0.6 + 3.0 s, the first inert frame). Values for both calibrations
(computed before the run): wrong_marker, req_nonzero (stock class) 8 / 8 ms; reserved_bits, pc_poison, mode_invalid
(protocol) 8 / 1736 ms; bad_checksum, repeat_ctr (stale) 108 / 1836 ms. The 2.3 rule (100 ms) was the suite's own
guess and is withdrawn. Negative control: m1_good through the inert rule with the bad_checksum bound; it must fail.
speed_silence: if reason 11 never occurs in the run, the scenario is `not proven` (the scenario does not exercise
speed loss), not `fail`; spec mismatches and stray writes still fail it.
Other 8.6 rules unchanged (refuse: 0x5038 equal to m1_good on every tick, literal).

Census (8.4 writes), restated: the 2.3 rule compared the writer set with the firmware agent's census on its own 2.3
image, which is not the same cave. Restated: no wwatch overflow; every SNAPSHOT word written; every writer PC of every
SNAPSHOT word lies in stock code (outside 0x4BB00-0x4FFFF), except cave stores to the cave's allowed stock writes
(slot 0xFFF85094, fade pair 0xFFF85056/0xFFF85058), which are listed.

## 8.8 (restated): run_boot.sh also on cal_target_r5

Added before any result was read: the suite runs builder/run_boot.sh on the cal_target_r5 image too (into
proof/out/<sha>/bootacc/), so 8.8 is evaluated in full on both images. cal_fd_r5's boot acceptance is the brief's task 1
run (builder/out/boot251_fd_r5), read by path; its log names the image sha256, which must equal this image's.
Rules as 2.3 8.8; the plain-boot SUM-16 and the stale CRC-B negatives must behave as there.

## 8.7 unchanged: not proven (no trustworthy plant in the emulator).

## 8.9 the 2.5 scenarios (spec25/proof_scenarios.py), new

Every 8.9 run (and every other run of an image with the seed hook): main spec mismatch calls 0, main stray writes 0,
and analyze25.seed_summary(run)["FAILURES"] empty (seed spec mismatches 0, register contract failures 0, seed stray
writes 0, seed-entry stores only to its stack, its block and 0xFFF85C6E, 2 bytes of 0xFFF85C6E per seed, main entry
never stores to the seed block or 0xFFF85C6E). This is seed_register_contract in every run. Specific conditions:

| scenario | run(s) | specific condition |
|---|---|---|
| stop_go_seed_125 | stop_go_125 | exactly one seed, value 750 - 125 = 625, at or after the pull-away; state 4 on the 125th qualifying tick (analyze25 stop_go_check ok_* all true); a STEERING call within 200 ms of max(state 6, first DRIVE frame after the stop) |
| stop_go_seed_long | stop_go_long | one seed of 625; no reason-12 call from the stop start on (the gap after the stop is silent); a STEERING call within 200 ms as above |
| stop_go_seed_25, stop_go_seed_off | - | not run on these images (R1) |
| stock_frames_stop_identity | stock_torque_stop vs test_torque_stop_free / _timed | free: analyze25 identity_block identical true (ramhash, TX with time, monitor rows, fault bitmap equal, no seed write); timed: differences listed and classified, identical required only of the free run (analyze25 definition) |
| override_exit_no_seed | m1_override_torque | no seed write |
| first_engage_no_seed | first_engage | no seed write |
| seed_conditions | seed_conditions | generic conditions (the spec decides each tick; equality is the check); seeds and decide() outcomes listed |
| seed_block_flip | seed_block_flip | no seed write; flips listed |
| seed_permit_flip | seed_permit_flip | generic conditions; seeds listed |
| gap_pathb | seed_pathb, pathb | at least one reason-12 call after the path-B window on the main side; generic conditions |
| gap_n1 / n5 / n250 | gap1, gap5, gap250 | at least one reason-12 call after t_bad; slot 0 on every reason-12 call |
| slow_calls | slow | generic conditions; measured pass stretch (slow_got) and reasons listed (loop.py's stretch is an approximation, HANDOFF_25 traps) |
| cal_flip_runtime | cal_flip_range, cal_flip_table, cal_flip_seed_n, cal_flip_seed_n_stop | a CAL_INVALID call within 66 calls of the injection; slot 0 on every call from the first CAL_INVALID on; cal_flip_seed_n_stop: no seed write |
| cal_extreme_runtime | cal_extreme | slot 0 on every call from the first CAL_INVALID on; a CAL_INVALID call exists |
| state_flip | state_flip | a reason-13 call exists; slot 0 on it |
| flap_creep | flap_125 | 5 seed writes of 625; no reason-12 call after the creep starts |
| inert_frames | 8.6 inert runs | the 8.6 inert rule above |
| cycle_classes | cost.py (8.2) | reported; not a pass condition (8.2) |
| seed_register_contract | every seed-hook run | generic conditions |

8.9 is `pass` only if every scenario run on the image passes; scenarios not run on the image are listed.

## Stamp (unchanged): written only if every proof is `pass`; 8.7 is `not proven`, so no stamp is written.

---

# WP8 proof criteria, revision 2.3 (written before the first suite run, 2026-12-06)

Every proof below runs on ONE file: the TEST image that `builder/build_m1.py --test` writes for the named calibration,
identified by its sha256. `proof/run_all.sh <cal>` builds it, copies it to `proof/out/<sha>/image.bin`, and every
emulator result that the rules read must carry that sha256 (`img_sha256` in each loop.py pickle; the `img` path of each
census pickle). A result made from any other file is not evidence for this image, and the evaluator refuses it (P0).

Each rule is evaluated by `proof/evaluate.py` into `proof/out/<sha>/proofs/<id>.json` with `result` = `pass`, `fail`,
or `not proven`. The negative control for each rule is in the same file (`negative_control`). It feeds the rule a
deliberately broken input and must come out `fail`. A rule whose negative control does not fail is itself a
failure.

The thresholds below were chosen knowing the firmware agent's 2.3 results on its own images
(`firmware/results/proof3_23*.json`). They were not tuned on this suite's runs.

Reused results. The stock-image runs (stock, stock_m1_*, stock_torque_*, stock_spin_log, stress_stock-*) and the noise
baselines (noise139, noise278) are taken read-only from `firmware/results/p3/`. They do not depend on the cave
or the calibration: same stock file, same drives, same loop.py, same emulator worktree. The suite re-runs `stock` on
drive 279 itself. P0 requires that run to equal the reused pickle in log rows and TX frames. Otherwise every reused
stock result is void and every proof that reads one fails.

## P0 provenance (precondition of every proof)

- The image's sha256 equals the one the builder reported. The builder run exited 0 with every check `ok`.
- If `firmware/images/test_<cal without "cal_">.bin` exists, it differs from the image only at 0x37ED7 (software
  ID) and 0x5FF80-0x5FF81 (SUM-16 word).
- The cave bytes 0x4BB00..0x4BB00+len(cave.bin) extracted FROM THE IMAGE equal the builder's input cave.bin.
- Every loop.py pickle of a test run carries `img_sha256` = the image sha256.
- The re-run stock pickle equals the reused one: identical `log` rows and `tx` frames.

Negative control: the same check with the firmware agent's test image in place of the builder's image. The sha256
differs, so P0 must fail.

## 8.1 stock identity (drives 279, cx5_0, 29a; stock frames)

Zero-cycle runs (`--free-cave`, cave cost 0) against the stock image. All of these must hold:
- `log_rows_differ` = 0 and `ext_rows_differ` = 0;
- `tx_equal` true;
- `regs_in_callee_saved_equal` and `regs_ret_equal` true;
- `ram_bytes_differ_outside_cave_block` = 0. This is the literal rule. A dead-stack residue is a failure of this rule
  and is reported as such, with its ranges.
- fault bitmap `ticks_differ` = 0.

Real-timing runs against the stock image, classified bit by bit (analyze21 `classify_payload_diffs`):
- `n_failures` = 0: no counter, checksum-without-data, state, fault, header or frame-count difference.
- The monitor columns that differ are a subset of those that differ in the noise baselines (noise139 or noise278) on
  the same drive.
- fault bitmap `ticks_differ` = 0.

Fields of class `unknown` or `unmapped` are listed and do not fail the rule.

Negative control: the rule applied to a copy of the zero-cycle pickle with one TX payload byte of mailbox 0x31 flipped
and one log row changed. It must fail.

## 8.2 cave equals spec (bare core, cave bytes extracted from the image)

`firmware/emu/unit.py`, `ticks.py` (default corpora: goldens, random, random22, random23) and `cost.py`, run on a
directory holding the cave bytes extracted from the image and the build's `cave.nm`. All must hold:
- unit: every helper and stage has 0 mismatches; every `cal_ok` case is `ok`; interp_floor has
  `spec_mismatch` = 0 and `property_fail` = 0; exit 0.
- ticks: `golden_spec_mismatch` = `golden_file_mismatch` = `random_mismatch` = `random22_mismatch` =
  `random23_mismatch` = 0; exit 0.
- cost: exit 0, and `stack_bytes_max_below_entry_sp` <= 0x300 (cave state block size, a sanity bound only).

Negative controls: every mutant build in `firmware/out/neg_*` is copied (cave.bin, cave.nm) and run against the spec
with ticks.py (`--rand 2 --rand22 1 --rand23 1 --seq23 1`, the firmware runner's corpus). Every mutant must mismatch,
except those the firmware report names as equivalent mutants (`neg_slot_no_sat`); those are listed.

## 8.3 motor output (drives 279 and cx5_0, M1 good)

On the steering window [t_bad + 0.2 s, t_bad + 8 s) (analyze21 `motor_follow`):
- the best of corr(slot, 0xFFF85038) at lags 0..3 is >= 0.99;
- the motor-command delta follows 0x5038: corr(0x5038 test - 0x5038 stock, 0x50DE test - 0x50DE stock) is >= 0.95 at
  the best lag 0..3. The stock side is the stock image fed the same frames (stock_m1_good).

Negative control: the same rule with the slot series negated and reversed in time. It must fail.

## 8.4 limits (whole firmware, every steering tick of every M1 scenario on 279 and cx5_0)

Runs: good, override_torque, refuse, spin, speed_status, back_to_torque. Measurement: analyze21 `cap_check`, which
compares |0x5038 test - 0x5038 stock| against bound = min(d_max, stock limit word, floor(A(v))) on every angle-mode
row.
- **P1a (literal):** `rows_5038_over_bound` = 0 in every run. The worst excess and the tick count are reported.
  Any excess is a FAIL of P1a, even when P1b explains it.
- **P1b (falling cap):** every row over the bound has the cave's slot magnitude falling on that call
  (`rows_over_bound_not_falling` = 0). P1b is reported separately. It does not turn a P1a failure into a pass.
- **Stock clamp:** |0x5038| (absolute) <= consts.STOCK_OUT_CLAMP on every row of every test run.
- **Monitor and fault bitmap:** in each M1 run with a stock counterpart (stock_m1_<v>), the monitor words
  0x19F4/0x19F6/0x19F8 and the fault bitmap 0xFFF81040..57 are equal on every tick.
- **Writes:** no cave store outside the allowed list (`stray` = [] in every test run). `api_writes` is a subset of
  {0xFFF8A966, 0xFFF8A968} (can_transmit's own words). The census run has no wwatch overflow, sees every SNAPSHOT
  word written, and its writer set equals the firmware agent's census on its own image.

The 8.4 result is `pass` only if P1a, the stock clamp, the monitor/fault-bitmap equality and the write rules all
pass.

Negative controls:
- P1a: cap_check on the good run, measured against a copy of the image's calibration with every auth_d entry
  halved. It must report rows over the bound.
- Monitor rule: a copy of one pickle with one monitor word changed. It must fail.

## 8.5 timing and stress (drive 279, M1 good, slowed clock)

Test image at 100, 154, 205, 215 and 220 %, each against the reused stock-image run at the same level.
- 100 %: stops on the time budget, WDT not fired, min slack after t6 > 0, no main-loop pass over 4.05 ms.
- 154, 205, 215 %: the same stop reason and WDT state as stock, and the same LK-state sequence (state order). The
  set of fault-bitmap values is equal, and the non-zero fault-bitmap tick count is within 1 % of stock's.
- 220 %: the WDT fires in both runs, with the same stop reason string (pc included) and the same monitor tick count.
- Stack: at every level, the test image's lowest SP is not deeper than stock's at the same level, and is above
  0xFFF8B138 (the stack limit).

Negative control: the rule fed the 220 % test run in place of the 215 % one. It must fail.

## 8.6 fault injection (whole firmware, drives 279 and cx5_0 where the run exists)

For every scenario: spec mismatches = 0, and the motor command 0x5038 compared with the stock image's run under the
same stock-side event:
- `excess`: ticks after the event where |test| > |stock|, and the worst excess;
- `later_to_fall`: ms from the event until |0x5038| <= max(10 % of its value at the event, 2), test minus stock.

The scenario passes if spec mismatches = 0 AND (excess = 0 and later_to_fall <= 0) or the difference is listed in the
scenario JSON. Every difference is listed automatically, so the binding part of the rule is: zero spec mismatches,
stray = [], and for each pair below the specific condition.

| Scenario (test run) | Stock-side reference | Specific condition |
|---|---|---|
| 7 inert-frame variants | stock_m1_good | slot 0 on every call later than t_bad + 0.1 s; no STEERING call after it |
| gap_silence (frame loss) | stock_torque_silence | transition listed |
| gap_inject_predicted / unpredicted | stock_torque_gap | transition listed |
| exit_inject / exit_inject_hard | stock_torque_exit_inject[_hard] | transition listed |
| refuse | m1_good of this image | 0x5038 equal on every tick |
| speed_status / speed_silence | stock_m1_speed_* | LK state, C21 and fault bitmap differ on 0 ticks vs stock; slot monotone to 0 under reason 11 |
| corrupt calibration (re-sealed) | stock_m1_good | every call CAL_INVALID or NO_REQUEST; slot 0 on every call; 0x5038 equal on every tick |
| spin | stock_spin_log | fault-bitmap value set and monitor-nonzero row count equal |
| back_to_torque | stock_m1_back_to_torque | after convergence, TX classification `n_failures` = 0 |
| override_torque | stock_m1_override_torque | monitor words and fault bitmap equal (as in 8.4) |

Negative control: the inert rule fed the m1_good run, which steers after t_bad. It must fail.

## 8.7 closed loop

Not available in the emulator with a trustworthy plant. Result `not proven`, pointing at `control/rev3/REPORT.md`.
There is no negative control. Because 8.7 is in the builder's REQUIRED_PROOFS, no stamp can be written while it
stays `not proven`.

## 8.8 builder and boot acceptance

- `builder/test_build_m1.py`: every test passes. These are the builder's negative controls; each must refuse.
- The builder run for this image exited 0. Two builds from different working directories are byte-identical (`diff -r`).
- `builder/run_boot.sh` on this image:
  - With replay, 13 s: stock and test both reach the main loop, with no CRC fault bit (0x20000000 in 0xFFF813E8).
  - Plain boot, 2 s: stock and test pass the SUM-16. The cave flip, calibration flip and stale sum variants hang
    in the sum.
  - The stale CRC B variants set the fault bit.
  - UDS F188 returns the builder's string.
  - The corrupt-calibration image (re-sealed) runs M1 frames with every call CAL_INVALID or NO_REQUEST and the slot
    never non-zero.
- `--for-car` refuses this calibration in serialise_cal, and the car gate refuses without a stamp and owner file.

Negative control: the boot negatives above. Each is an image the acceptance must reject, and does.

## Stamp

`proof/out/<sha>/stamp.json` (builder `STAMP_FORMAT`) is written only if 8.1-8.8 are all `pass`. While 8.7 is
`not proven`, it is never written. The suite then shows that `build_m1.py --for-car` still refuses.

## Amendments after the first run (cal_first_drive, 2026-12-06)

The first run exposed three evaluator bugs and one weak negative control. The pass rules above are NOT changed. In
particular, the 8.6 inert and refuse conditions and the 8.1 literal RAM/TX rules stay as written, and the runs fail
them.
- E1 (bug): the 8.8 F188 comparison read the builder's report line including its trailing comment. It now compares
  the string up to the first comma.
- E2 (bug): the 8.4 census check also required "no writer PC inside the cave". That is not in the rule above, and the
  cave's store to its own output word (the slot 0xFFF85094, a SNAPSHOT word) is expected. The check now follows the
  rule as written and lists the cave's writes.
- A1 (negative control): halving auth_d cannot fail P1a on a calibration where auth_d never binds (cal_first_drive:
  d_max binds). The halved control is still reported but no longer counted. The counted control sets the A(v) cap to
  1 count.

## Amendments after the first 2.5.1 evaluation (2026-12-06)

- E1 (evaluator bug, rule unchanged): P0's comparison with firmware/images/test25_<cal>.bin required all three bytes
  0x37ED7, 0x5FF80 and 0x5FF81 to differ. The rule as written says "differ only at 0x37ED7 and the SUM-16 word"; the
  firmware agent's rebuilt test25_target_r5.bin (cave 85303428) differs at 0x37ED7 and 0x5FF81 only (the high byte of
  the sum word is equal). The evaluator now checks "0x37ED7 differs and nothing outside 0x37ED7, 0x5FF80, 0x5FF81".

- E2 (run set changed on the lead's instruction, 2026-12-06 ~20:30): the owner chose cal_target_r5 for the first car
  image, so cal_target_r5 (39f79560...) is the primary image and gets the full R1 set (every rule, every drive,
  every 2.5 scenario, census, all stress levels), plus run_boot.sh into proof/out/<sha>/bootacc. cal_fd_r5 keeps the
  full set as secondary and is scheduled after the target runs; any fd_r5 run not finished is listed as not run.
  Results seen before this change: the reuse checks (rerun_stock and rerun_stock_m1_good equal to the
  firmware/results/p3 pickles), and on cal_fd_r5 a partial evaluation of 8.3/8.4/8.9 with only 279 m1_good present.
  No cal_target_r5 run had been made. No pass condition changed; only which runs are made on which image.

- E3 (census rule, changed after a code-path check, not after a 2.5.1 result): running the census block of the
  evaluator on the firmware agent's 2.3 census pickle (another image, used only to exercise the code) showed that
  A21.A.SNAPSHOT in spec25 now lists the seed-block words 0xFFF85F00, 0xFFF85F18 and 0xFFF85F1A. Those are cave-owned
  RAM written only by the cave's seed entry by design, so "cave stores only to the slot or the fade pair" would fail
  on every 2.5 image for a reason the spec requires. The allowed cave stores now also include 0xFFF85F00-0xFFF85F3F
  (the seed block), still listed. "Every SNAPSHOT word written" is unchanged; whether 0xFFF8B110/B112/84DA4 are
  written in a 50 s m1_good census on the 2.5 image is not yet known (they were not on the 2.3 image).

- E4 (census rule, changed AFTER seeing a 2.5.1 result): the first census on the cal_target_r5 image
  (proof/out/39f79560.../p3/279/census_test_m1.pkl, 44 SNAPSHOT words, none unwritten, overflow 0) lists cave stores
  to 0xFFF85D00, 0xFFF85D80 and 0xFFF85D82 (PCs 0x4c1b0, 0x4c1b8, 0x4beda, 0x4bee0): census.py's 2.5 SNAPSHOT also
  covers words of the cave's own main state block, which only the cave writes. Under E3 these counted as "cave writes
  not allowed". The rule's intent (the cave writes no stock RAM except the slot and the fade pair) is unchanged; the
  allowed set is widened from the seed block to the whole cave-owned range 0xFFF85D00-0xFFF85FFF, which is also the
  range 8.1 already excludes. Changed because of that result; the stores stay listed in the proof JSON.

- E5 (evaluator, stricter, no rule loosened): a proof that would pass while any planned run of the image (R1/E2) has
  no output is reported as "fail (incomplete: N planned runs missing)"; summary.json lists the missing runs. A proof
  whose negative control could not run because its input run is missing is reported NOT OK, not skipped.
- Open for the 2.5.2 restatement (not changed here): (a) the 8.2 seed stack sanity bound 0x40 is this suite's own
  guess, no spec value exists; the bare cost/seed_unit on cave 85303428 measure 88 bytes, so it fails as written;
  (b) proof_scenarios.py's seed_permit_flip check ("no write on that tick; the gate is never shorter than seed_n
  qualifying ticks") is stricter than the generic-only condition restated above.

## Lead amendments for the 2.5.2 restatement (2026-12-06, made after seeing 2.5.1 results)
- L1 (8.1): RAM differences in the stack are exempt only when every differing byte lies between the cave's deepest
  frame and its entry SP (0xFFF8BE4C..0xFFF8BF77 at 2.5.1; recompute for 0x09). Why: the 45 bytes at
  0xFFF8BF00-0xFFF8BF33 are cave stack frames left below SP, as in 2.3; any byte outside that window still fails.
- L2 (8.2): seed stack bound 0x80 (88 B measured at 2.5.1). Why: the 0x40 was the suite's own sanity guess, not a
  spec bound; stack margin is about 2.7 KB in the worst additive case (firmware REPORT_251_partial.md).

- R2 (2.5.3 L1 window, fixed 2026-12-07 00:18:51 from bare cost.py before any loop run): D = 304 bytes below entry SP 0xFFF8BF78, window 0xfff8be48..0xfff8bf77 (seed entry: 88 bytes, L2 bound 0x80). File proof/stack_window_253.json.
- R3 (2026-12-07, before any image loop run; on the lead's message): loop.py --ramhash now stores stack bytes
  (firmware commit 9f62980), so the stock251 stock_torque_stop pickle (old format) is never reused; the suite re-runs
  it. With 4 lanes the cost is small, so no stock251 run is linked at all: every stock-side run of R1 is re-run with
  today's loop.py into stock253 (the equality check is still made and reported). All 0x0A
  harness runs of this suite (bare_cost 00:13, bare_unit 00:13, stock reruns 00:18) started after the last harness
  change (00:11; loop.py 1bec823b, unit.py ded1e646, analyze25.py 86105ea9). Mutants: all 101 controls of
  neg/apply.py f4791458 (pinned as builder/out/inputs/neg_apply_f4791458.py, committed 9f62980) are built by
  proof/build_neg.sh from the pinned cave_13896af9 sources (its plain build reproduces cave.bin 13896af9...) into
  proof/out/neg253/, and only those are run; firmware/out/neg_* is not read. run on cal_target_r5 only this round
  (lead); cal_fd_r5 later.
