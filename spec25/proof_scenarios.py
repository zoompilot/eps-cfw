"""Revision 2.5 item 3: scenarios that must exist in the proof suite's whole-firmware run (emulated image, every
lkas_step path) for the 2.4 and 2.5 features, with what each must show. Spec side only: the proof suite builds them
on its own harness and states pass/fail against "check". Times in main ticks (4 ms) unless said; "spec" = the
reference model replayed on the logged inputs, compared tick for tick (0 mismatches, no stray writes) in every one.

where: "main" = the main cave hook (0x490CC literal), "seed" = the engage-seed hook (0x48C00 literal), "both".
"""

SCENARIOS = [
  # ---- 2.4: call gaps (protocol_m1.md 2.6) ----
  dict(name="gap_n1", rev="2.4", where="main",
       how="while STEERING, make lkas_step skip the output path (path A) for exactly 1 pass",
       check="first call after it: reason 12 CALL_GAP, slot 0, both frames at once, counter 0, page IDENT, ARMED 0 "
             "(2.5); the cave then needs STANDBY then DRIVE; output rises from 0 at rl_d per tick"),
  dict(name="gap_n5", rev="2.4", where="main", how="as gap_n1 with 5 passes", check="as gap_n1"),
  dict(name="gap_n250", rev="2.4", where="main", how="as gap_n1 with 250 passes (1 s; TICK_C50 wraps 5 times)",
       check="as gap_n1 (witness 2 or 3 catches what witness 1 cannot)"),
  dict(name="gap_pathb", rev="2.4", where="both",
       how="path B: lkas_step not called (0xFFF8A484 bit 3 clear by the CCP test word) for 50 passes while STEERING",
       check="as gap_n1 on the main cave; the seed routine is not called either (it sits in lkas_step) and drops its "
             "frame history on its next call (TICK_C50 discontinuity); no seed write on that call"),
  dict(name="slow_calls", rev="2.4", where="main",
       how="stretch passes to 6, 8 and 9 ms (dt 7500, 10000, 11250 counts) for 100 passes while STEERING",
       check="6 and 8 ms: no gap, STALE after stale_ticks x 5000 counts of summed dt (fewer calls than 25); 9 ms: every "
             "call a gap (reason 12 each time, counter 0 each time: a run of counter-0 frames is legal, 3.3)"),
  dict(name="cal_flip_runtime", rev="2.4", where="both",
       how="flip one bit of the calibration block in flash (emulated memory) while STEERING, at 3 offsets: a range-"
           "checked word, a table word inside its range, seed_n",
       check="CAL_INVALID within 66 calls (264 ms) at the latest (2.5: 64 halfwords per call), on the same call for an "
             "out-of-range word that call reads, within 16 calls for any other out-of-range word; slot 0 at once; the "
             "permit pair stops being written: the seed routine never writes after it"),
  dict(name="cal_extreme_runtime", rev="2.5", where="main",
       how="while STEERING set stale_ticks and mm_tol16 to 0x7FFFFFFF and mm_kw_q16 to 0x80000000 in emulated flash, "
           "then keep sending STANDBY and DRIVE frames for 100 ticks",
       check="CAL_INVALID with slot 0 on that call and every later one; no trap, no wrap visible in telemetry "
             "(golden ticks_cal_extreme)"),
  dict(name="cycle_classes", rev="2.5", where="both",
       how="cycle count per call class (stock mode, angle mode not steering, steering, gap, state fault) and of the seed "
           "routine, on the final build",
       check="worst steering tick <= 6000 cycles, stock-mode call <= 2000 (lead targets); seed routine (0x4B734 "
             "excluded) reported"),
  dict(name="state_flip", rev="2.4", where="main",
       how="flip one bit of slot_cmp, of armed (0 -> 2) and of fault (to 6) in the state block while STEERING",
       check="reason 13 STATE_FAULT on the next call, slot 0, magic cleared, re-init (counter 0) on the call after"),
  dict(name="inert_frames", rev="2.4", where="main",
       how="the 8.6 inert classes: wrong_marker, req_nonzero, reserved_bits, pc_poison, mode_invalid, bad_checksum, "
           "repeat_ctr, from t_bad while STEERING",
       check="consts.inert_release_bound_ms(cal, variant): no STEERING call after steer_last_ms, slot 0 on every call "
             "from slot_zero_ms (cal_first_drive repeat_ctr: 108 ms, 1836 ms; protocol class 8 ms, 1736 ms)"),
  # ---- 2.5: the engage seed (engage_seed.py) ----
  dict(name="stop_go_seed_125", rev="2.5", where="both",
       how="STEERING at 20 km/h, brake to a stop (stock drop-out 6 -> 3), stand 0.8 s, pull away at 1 m/s^2, "
           "openpilot sending STANDBY through the stop; cal seed_n 125",
       check="exactly one seed write (0xFFF85C6E := 625) on the first tick with the speed word >= 2; state 4 on the "
             "125th qualifying tick; first DRIVE frame accepted 15 ticks after state 6 (golden seed_stop_go_125); "
             "the routine's only stock write is that one u16"),
  dict(name="stop_go_seed_25", rev="2.5", where="both", how="as stop_go_seed_125 with seed_n 25",
       check="as stop_go_seed_125 with 725 and 25"),
  dict(name="stop_go_seed_long", rev="2.5", where="both", how="as stop_go_seed_125 with a 10.8 s stop",
       check="the first main-cave call after the stop is a detected, unreported gap (silent reset); seed as before; "
             "first DRIVE 22 ticks after state 6"),
  dict(name="stop_go_seed_off", rev="2.5", where="both", how="as stop_go_seed_125 with seed_n 750",
       check="no write by the seed routine; state 4 on the 750th qualifying tick: identical to the stock image"),
  dict(name="stock_frames_stop_identity", rev="2.5", where="both",
       how="stock torque frames only (today's openpilot), drive, stop, pull away; and the same with the stock image",
       check="every stock RAM word and every CAN frame identical to the stock image on every tick; the seed routine "
             "writes nothing (its own block aside); 0x241 LKAS_BLOCK clears 750 ticks after 1 km/h in both"),
  dict(name="override_exit_no_seed", rev="2.5", where="both",
       how="STEERING at 20 km/h, driver override (6 -> 3) without stopping, openpilot keeps sending STANDBY",
       check="no seed write: the stock 3.0 s"),
  dict(name="first_engage_no_seed", rev="2.5", where="both",
       how="ignition on, angle frames from the start, pull away from rest without the cave ever having been called",
       check="no seed write (main magic not set): the stock 3.0 s"),
  dict(name="seed_conditions", rev="2.5", where="seed",
       how="at the seed tick: one 0x211 bit set; SPEED_BAD set; a torque frame among the last 5; no frame for 9 ticks",
       check="no write on that tick (the 0x211 case may seed on the next clean tick, the gate then restarts from 0)"),
  dict(name="seed_block_flip", rev="2.5", where="seed",
       how="flip one bit of the seed block (0xFFF85F00..0xFFF85F1B) during the stop, at 4 offsets (magic, stop, good, "
           "count)",
       check="the block re-initialises; no seed on that pull-away: the stock 750"),
  dict(name="seed_permit_flip", rev="2.5", where="both",
       how="flip one bit of the permit word (state block +0x080) just before the seed tick",
       check="no write on that tick; the gate is never shorter than seed_n qualifying ticks"),
  dict(name="flap_creep", rev="2.5", where="both",
       how="creep at 3 km/h with 5 dips to standstill 1 s apart, STEERING before the first dip, seed_n 125 and 25",
       check="each pull-away seeds once; re-entry to 6 inside the fade tail with no CALL_GAP and no output step "
             "(delivered changes at most the rate limit per tick); goldens seed_flap_125 / seed_flap_25"),
  dict(name="seed_register_contract", rev="2.5", where="seed",
       how="trace r8-r15, GBR, PR and the stack pointer across the 0x48B3A call on every pass of the above runs",
       check="identical on return to the stock image's values; 0x4B734 called once per pass, as in stock"),
]
