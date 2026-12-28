<!--
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
-->

# What protects the driver

This page says what the code does. It isn't a safety assessment. The numbers come from `spec/consts.py`
and `spec/calibration.py`, and the last two sections say what is not covered.

A tick is 4 ms. Steps are explained in [how-it-works.md](how-it-works.md), codes in [protocol.md](protocol.md#reasons).
The line "Where" under a table names the code. Functions without a file are in `firmware/src/controller.c`, the other
`.c` files are beside it.

## What never changes

- **Mazda's lane keep works as before, but for two small things.** A `0x243` frame without our marker puts Mazda's
  request back at once. In that mode our code does two things beside its own bookkeeping. It holds the camera's request
  to Mazda's old torque line, because the table is raised, and it tests three memory cells (see
  [below](#memory-and-output)). At full request, Mazda's lane keep eases off about 0.1 s sooner than stock in the
  emulator.
- **The boot block, `0x0000` to `0x7FFF`, is never written.** It holds the code that takes a new flash. The builder, the
  patch tool and the flash driver each refuse it.
- **Mazda's protections stay on.** The builder refuses a change to the switch that turns Mazda's monitor off
  (`0x55108`), Mazda's absolute torque cap and its slew limit, both with their second copies, the driver override and
  the 3 second wait (`0x56438` to `0x5643F`).
- **Power steering isn't touched.** We only write the lane keep request. When our steering ends, the assist goes on.

These are the only cells of Mazda's RAM that we write:

| Cell | When |
|---|---|
| Torque request, `0xFFF85094` | Every tick in angle mode. With camera frames it is only tested and put back |
| Mazda's fade-in | While steering, to finish a fade-in that has started |
| Camera request `0xFFF85066` and damping term `0xFFF850C0` | Tested and put back every tick. With camera frames, the request is also held to Mazda's line |
| Wait counter `0xFFF85C6E` | After a stop, in angle mode. Again if Mazda's count starts over before lane keep is on |
| Mazda's fade gain, and the lane keep bit in its fault word `0xFFF81048` | Only when a memory check has failed twice |
| Two transmit buffers | When a feedback frame goes out |

Where, row by row: `write_slot`; `stage_authority`; `write_permit_v6` (`safety_checks.c`) and `camera_v6`
(`raised_torque.c`); `seed_tick` (`engage_seed.c`); `hit_v6` (`raised_torque.c`); `tx_send`.

## What is changed on purpose

- **Mazda's torque table and the copy its monitor uses.** Without this, Mazda's own code would cut the extra torque. It
  also means that Mazda's monitor doesn't object to the extra torque. Above the new table, the monitor, the slew limit
  and the absolute cap work as before.
- **The wait after a stop.** Mazda waits 3 seconds at 1 km/h or more before lane keep starts. In angle mode it is 0.2
  seconds, if the EPS has seen the stop, angle frames kept coming, and the speed is trusted. If anything is in doubt,
  the counter is left alone and Mazda's 3 seconds apply.
- **No torque while stopped.** This one is Mazda's and stays: nothing under 0.5 km/h, and a start only from 1 km/h. We
  don't hold the wheel at a red light.

## Limits on the target

| Limit | Value |
|---|---|
| Angle | 470 deg. With speed less: what 3.6 m/s² of lateral acceleration needs at 5.6 km/h (3.5 mph) below the car's speed, plus 0.2 deg |
| Speed of the target | 250 deg/s after smoothing, less from 33 km/h (20 mph) on |
| Jump between two frames | An allowance per tick, smaller with speed. A frame that asks for more is refused |
| Torque | [By speed](how-it-works.md#torque-and-its-limits). It never rises faster than Mazda's slew limit |

At the car's real speed that is more than 3.6 m/s²:

| km/h (mph) | 30 (19) | 40 (25) | 50 (31) | 60 (37) | 80 (50) | 120 (75) |
|---|---|---|---|---|---|---|
| Largest angle, deg | 225.1 | 116.5 | 72.5 | 50.5 | 30.0 | 16.4 |
| Lateral acceleration there, m/s² | 5.4 | 4.8 | 4.5 | 4.3 | 4.1 | 3.9 |
| Fastest target, deg/s | 250 | 154 | 102 | 77 | 38 | 26 |

They are panda's limits, most of them with a small margin, so the EPS doesn't refuse what panda lets through. panda
works out its angle limit the same way, at 3.6 km/h below the lowest speed it has just seen. The EPS takes off another 2
km/h, because its own speed can be a little ahead of panda's. The accelerations hold for a CX-5.

Where: `panda_angle_limits` (`spec/vehicle_model.py`), `gen_clamp_and_jump` and `gen_rate_row` (`spec/consts.py`) make
the numbers. `stage_clamp_v6` (`raised_torque.c`), `stage_shaper` and `stage_intake` use them. Torque: `d_limit_v6`
(`safety_checks.c`), `stage_output`, `slew_ok_v6` (`raised_torque.c`).

## Your hand

| What you do | What happens |
|---|---|
| Push against the torque | After 50 ms it starts to fall, from 2.4 Nm on. From 3.6 Nm it goes to zero, in 0.86 s at most |
| Keep pushing with more than 3 Nm | It hands over (reason 7) once Mazda's own counter has seen your push for 0.5 s. The torque is gone at most 0.86 s later. Mazda's override acts at 1.5 s on the same counter |
| Let go | The torque comes back over 0.2 s. After a hand-over it waits until your hand is under 1.5 Nm, or helps, for 0.1 s, and takes 0.5 s. A large torque takes longer, because of the slew limit |
| Help it in a turn, with more than 1 Nm | It doesn't push against you while the target is more than 3 deg from straight ahead and the wheel isn't too far past it, see below |

Mazda's counter reads your push through a filter, and only while there is torque to push against. Simulated, with a
model of that filter and a steady hand: at 3.2 Nm we hand over after 1.4 s, at 3.05 Nm after 1.8 s, at 3.0 Nm never.
From 3.6 Nm the torque is often gone first, and then no hand-over comes.

How far past the target you can help it. Further out, and near straight ahead, it pushes back like against any hand:

| km/h (mph) | 0 | 20 (12) | 40 (25) | 60 (37) | 80 (50) | 120 (75) |
|---|---|---|---|---|---|---|
| deg | 90 | 51 | 17 | 8 | 3.6 | 2.2 |

After you have overruled it, the extra torque stays off until the wheel is within 1.4 deg of the target again and turns
slower than 10 deg/s.

Where: `stage_law` and `stage_assist`, with `h_lo`, `h_k_q16`, `h_n`, `h_up_q16`, `law_stock_n`, `law_toff`,
`law_release_n`, `law_up_q16`, `ast_t` and `ast_a` in `spec/calibration.py`. Mazda's 3 Nm and 1.5 s are
`STOCK_OVR_THRESH` and `STOCK_OVR_TICKS` in `spec/stock_map.py`. The extra torque: `d_limit_v6` and `taper_v6`.

## The checks

When steering ends, the torque goes to zero on a ramp, in 0.86 seconds at most. Where the table says "at once", there is
no ramp.

Two sides can keep the steering off afterwards. The EPS does it by itself, and openpilot does it by not asking again.
Steering comes back when both allow it, so the later of the two counts. The tables name both:

- **input good**: as soon as the cause is gone
- **STANDBY**: when the cause is gone and a STANDBY frame has come. openpilot sends one right away
- **1 s**: openpilot waits a second after the fault before it steers again
- **restart**: not before the car has been switched off and on

The number after a check is its reason code. openpilot here is zoompilot, and its rules are in
[`angle.py`](https://github.com/zoompilot/opendbc/blob/develop/opendbc/car/mazda/angle.py). If you write your own
sender, you need the same rules, because the EPS alone forgets some of its faults.

### Message, speed and angle

| Check | Limit | Acts after | Torque | EPS off until | openpilot off until |
|---|---|---|---|---|---|
| No good `0x243` frame (5) | | 100 ms | ramp | STANDBY | 1 s |
| Angle frame with a wrong mode or a reserved bit set (3) | | 1 frame | ramp | STANDBY | 1 s |
| Target jumps (4) | [see protocol.md](protocol.md#what-the-eps-does-with-a-frame) | third refused frame in a row | ramp | STANDBY | 1 s |
| Mazda's code doesn't trust its speed (11) | its own flag | 1 tick | ramp | input good | input good |
| Car's angle sensor invalid (6) | Mazda's flag | 1 tick | ramp | input good | input good |
| Start of steering: motor angle against the car's sensor (6) | 2.25 deg | | no start | input good | input good |
| While steering: motor angle against the car's sensor (9) | 6 deg, plus 20 ms of wheel speed | 40 ms | ramp | STANDBY | 1 s |
| The same, wheel nearly still, no hand (9) | 3 deg | 1 s | ramp | STANDBY | 1 s |

Where: `stage_intake` (5, 3, 4), `stage_gate` (11, 6), `stage_feedback` (9).

### Does the wheel follow?

| Check | Acts at | Acts after | Torque | EPS off until | openpilot off until |
|---|---|---|---|---|---|
| Wheel off the target (15) | any speed | 1 s, or 0.5 s if our torque pushes the wrong way | ramp | STANDBY, the second time restart | restart |
| Wheel runs away from the target (15), over 6 deg/s | 48.5 to about 110 km/h (30 to 68 mph) | 1 s, or 0.5 s over 30 deg/s | ramp | STANDBY, the second time restart | restart |
| Wheel far off and our torque, over 20 %, pushes it further (15) | 40 to about 110 km/h (25 to 68 mph) | 0.2 s | ramp | STANDBY, the second time restart | restart |

How far off the wheel has to be, in deg:

| km/h (mph) | 0 | 20 (12) | 40 (25) | 50 (31) | 60 (37) | 80 (50) | 108 (67) | 120 (75) |
|---|---|---|---|---|---|---|---|---|
| Off the target | 20 | 10 | 5 | 4 | 3 | 2.5 | 1.8 | 1.5 |
| Runs away | off | off | off | 5.6 | 4.7 | 3.5 | 2.6 | off |
| Far off. A quarter more with a hand along | off | off | 9 | 7.2 | 6 | 4.5 | 3.3 | off |

The first check waits while one of these explains why the wheel is off:

- Your hand pushes it away with more than 1 Nm. From 1.5 Nm against our torque at any distance, else up to twice the
  distance in the table. Also if our torque pushes the same way, but only with the feed-forward.
- Your hand helps in a turn.
- The torque is still building up at the start, or is turned down for your hand.
- The torque is still turning round from the other side.
- The wheel is on its way to the target, at more than 2 deg/s.
- The angle is near the lock, from about 430 deg.
- The torque is at 70 % of its limit or more, or still rising as fast as it may, and the wheel is already well into the
  turn: 40 deg at 20 km/h (12 mph), 6 at 40 (25), 3.4 from 60 to 80 (37 to 50), 3 from 120 (75). Up to 6 km/h (4 mph) at
  any angle.

The runaway check adds its count to the first one's. It doesn't count in the first second of steering, nor while our
torque pushes toward the target in a turn. A hand that explains the movement sets it back. One case counts from 40 km/h
(25 mph, 7 deg off) and also with the wheel standing: your hand and our torque both push toward the target, and the
wheel doesn't leave straight ahead or the other side.

The last two checks also need the raised torque calibration, and are off when that is damaged. The first one always
runs.

Where: `track_check`, and `taper_v6` (`raised_torque.c`) for the last two.

### The EPS itself

| Check | Limit | Acts after | Torque | EPS off until | openpilot off until |
|---|---|---|---|---|---|
| Mazda's lane keep isn't active (8) | | 1 tick | ramp | STANDBY | input good |
| Service tool connected or a diagnostic state (8) | | 1 tick, one of the cells 2 | ramp | STANDBY | input good |
| Assist setting missing or inconsistent (8) | 1 to 10 | 1 tick | ramp | STANDBY | restart, if it lasts 0.5 s |
| Motor control in a backup mode (8) | | 1 tick | ramp | restart | restart |
| Scale of the motor speed is wrong (8) | | 2 ticks | ramp | restart | restart |
| A call came late, Mazda's cycle counters don't fit, or its fade-in started over while we steer (12) | 8 ms | 1 tick | at once | STANDBY | input good |

Where: `stock_inhibit` for the first row, `stage_ticks` for the last, `stage_v53` (`safety_checks.c`) for the others.

### Memory and output

| Check | Limit | Acts after | Torque | EPS off until | openpilot off until |
|---|---|---|---|---|---|
| Our state in RAM is out of its bounds (13) | | 1 tick | at once | STANDBY | input good |
| Calibration damaged (10) | Words in use: their ranges, on every tick. The whole block: its sum, one pass every 0.13 s | the tick it's found. The sum finds it within 0.26 s | at once | restart | restart |
| Mazda's scale factor for the torque request is out of range (10) | 128 to 1024 | 1 tick | at once | input good | restart |
| Pointer to the angle limit is wrong (10) | | before steering starts | no start | input good | restart |
| Raised torque calibration damaged | one pass every 72 ms | | goes on with Mazda's limit, without the two runaway checks and the warning | | |
| Torque worked out a second time gives another result (15), up to 400 deg | any difference | second time within 0.1 s | ramp | STANDBY, the second time restart | restart |
| Torque request changes too fast, or pushes outward more than 1 deg past the fade (14) | Mazda's slew limit | before it's written | at once | STANDBY | restart |
| Torque request read back isn't the one we wrote, or is too large (14) | | second time within 0.1 s | ramp | STANDBY | restart |
| One of three memory cells doesn't take a value, or the camera's request isn't zero in angle mode | 90, after 0.5 s | second time within 0.1 s | Mazda's lane keep fault | restart | restart |

Where: `state_ok_v53`, `scrub_v6`, `scrub6`, `sec_check` and `write_permit_v6` (`safety_checks.c`), `g_ok_v6` (scale
factor and pointer) and `slew_ok_v6` (`raised_torque.c`).

The second computation takes turns: the torque demand on every other tick, the feed-forward and the integrator in
between. It uses other expressions than the first.

For the last row we use Mazda's own fault bit, so there is no lane keep of any kind until the ignition is off. Power
steering stays.

### The restart

Reason 15 has a counter in the EPS that survives a reset of our memory. The first one of a drive is cleared by a STANDBY
frame, from the second one on the EPS doesn't steer again until it has been switched off. For reason 14 the EPS keeps no
such count, any STANDBY frame clears it.

openpilot is stricter. After any 14 or 15 it doesn't steer again for the rest of the drive, also when its own car
process starts anew. It forgets this when the ignition comes on again, or when the comma itself restarts. It does the
same if it measures steering torque that nobody has asked for. That one is openpilot's own check, the EPS doesn't report
it.

## What the checks don't cover

- **A wrong target inside the limits.** The EPS doesn't know the road. It steers to any target that panda and its own
  limits allow, with all the torque it may use.
- **A wheel that stays short of the target at the torque limit.** That is allowed, or tight turns would end in a fault.
  The EPS only reports it (AT_LIMIT).
- **The warning bit** on the SPEED page (at the limit for long, wheel past the target) ends nothing by itself. It works
  from 40 to about 110 km/h (25 to 68 mph). openpilot tells the driver to take over, and once the car has stopped, it
  doesn't steer again until the restart.
- **An output that gets stuck in the middle of a turn** can take up to 1.1 seconds longer to be noticed, in our
  simulations.
- **Mazda's scale factor for the torque request**, if it's wrong but still between 128 and 1024. Our limit on the slew
  uses it.
- **Everything after our torque request.** Mazda's own monitor looks after that part.
- **Speed frames (`0x202`) that stop.** Mazda's code holds the last speed for up to about a second, and so do we.
- **Three bits of frame `0x211`.** The wait after a stop runs while certain bytes of this frame are zero, and we don't
  know what three of the bits mean. Mazda's 3 seconds filter out a short blip there. In angle mode only 0.2 seconds do.

## What is only shown in the emulator or by calculation

The simulated and computed figures here, the 1.1 seconds above and the 0.1 s in the first section come from our own
runs. Their records aren't in this repo.

- The image `59f571e2` has not been in a car. The image before it, `19393dc8`, raised on assist setting 5 alone, has
  been driven in one US CX-5.
- The response to the torque, the feed-forward and the effort to overrule it were fitted on cars with setting 5.
  Settings 3 and 4 have been driven with older versions at Mazda's limit. For 1, 2, 6, 7, 9 and 10 there is no drive on
  record, and for 8, the CX-9, only calculations.
- For a CX-9, a sudden full reversal of the target in a curve is computed to put the car 1.04 m off its line. The goal
  was 1.0 m.
- In simulated bends, overruling the raised torque took up to 0.5 Nm and 0.2 s more than at Mazda's limit.
- No drives cover a wet road, side wind, pushes, S-bends from 40 to 110 km/h (25 to 68 mph), or leaving a turn above 60
  km/h (37 mph).
- The car model comes from drive logs. The wheel's inertia isn't pinned down, nothing above 3 Hz was seen, and the
  stiffness on the highway and near the lock isn't measured.
- The hand rules are tuned on a few drivers and on simulated hands.
- Not checked on a real EPS: the exact timing, what it does on a RAM error that can't be corrected, and whether it holds
  460 to 470 deg at standstill.

Faults are tried in the emulator and in the spec tests, by damaging memory, messages and sensors there. That shows what
our code does with them. It doesn't show every way a real EPS can break.
