<!--
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
-->

# What protects the driver

This page says what the code does. It isn't a safety assessment. The numbers come from `spec/consts.py`,
`spec/v6_rows.json` and the calibration, and the last two sections say what is not covered.

A tick is 4 ms. Steps are explained in [how-it-works.md](how-it-works.md), codes in [protocol.md](protocol.md#reasons).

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
| Wait counter `0xFFF85C6E` | Once after a stop, in angle mode |
| Mazda's fade gain, and the lane keep bit in its fault word `0xFFF81048` | Only when a memory check has failed twice |
| Two transmit buffers | When a feedback frame goes out |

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
| Angle | 470 deg. With speed less: what 3.6 m/s² of lateral acceleration needs, plus 0.2 deg |
| Speed of the target | 250 deg/s, after smoothing |
| Jump between two frames | An allowance per tick, smaller with speed. A frame that asks for more is refused |
| Torque | [By speed](how-it-works.md#torque-and-its-limits), and never faster than Mazda's slew limit |

They are panda's limits, most of them with a small margin, so the EPS doesn't refuse what panda lets through.

## Your hand

| What you do | What happens |
|---|---|
| Push against the torque for 50 ms | Less torque from 2.4 Nm, none at 3.6 Nm. Back over 0.2 s when you let go |
| Keep pushing with 3 Nm for 0.5 s | It hands over (reason 7). The torque is gone within 1.4 s of the first push. Mazda's own override acts at 1.5 s |
| Let go, under 1.5 Nm for 0.1 s | After a hand-over: the torque comes back over 0.5 s |
| Turn the wheel the way the target goes | It doesn't push against you |

After you have overruled it, the extra torque stays off until the wheel is within 1.4 deg of the target again and turns
slower than 10 deg/s.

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

### Does the wheel follow?

| Check | Limit | Acts after | Torque | EPS off until | openpilot off until |
|---|---|---|---|---|---|
| Wheel off the target (15) | 20 / 10 / 5 / 3 / 2.5 / 1.5 deg at 0 / 20 / 40 / 60 / 80 / 120 km/h | 1 s, or 0.5 s if our torque pushes the wrong way | ramp | STANDBY, the second time restart | restart |
| Wheel runs away from the target (15), from 48.5 km/h | over 6 deg/s, and off by 5.8 deg at 48.5 km/h, 3.5 at 80, 2.3 from 120 | 1 s, or 0.5 s over 30 deg/s | ramp | STANDBY, the second time restart | restart |
| Wheel far off and our torque pushes it further (15), from 40 km/h | 9 deg at 40 km/h, 4.5 at 80, 3 from 120, a quarter more with a hand along. Torque over 20 % | 0.2 s | ramp | STANDBY, the second time restart | restart |

The first check knows a few excuses, where the wheel is off for a good reason: your hand holds it or pushes it away, the
torque is still building up or turning round, or it's at its limit and the wheel is already well into the turn (from 6
deg at 40 km/h, 3.4 deg at 60). While an excuse holds, the counter waits.

The runaway check works together with the first one: their counters are added. It doesn't count in the first second of
steering, and a hand that explains the movement sets it back.

These last two are off below 40 km/h and above about 110 km/h. They use the raised torque calibration, so they are also
off when that is damaged. The first check always runs.

### The EPS itself

| Check | Limit | Acts after | Torque | EPS off until | openpilot off until |
|---|---|---|---|---|---|
| Mazda's lane keep isn't active (8) | | 1 tick | ramp | STANDBY | input good |
| Service tool connected or a diagnostic state (8) | | 1 tick, one of the cells 2 | ramp | STANDBY | input good |
| Assist setting missing or inconsistent (8) | 1 to 10 | 1 tick | ramp | STANDBY | restart, if it lasts 0.5 s |
| Motor control in a backup mode (8) | | 1 tick | ramp | restart | restart |
| Scale of the motor speed is wrong (8) | | 2 ticks | ramp | restart | restart |
| A call came late, or Mazda's cycle counters don't fit (12) | 8 ms | 1 tick | at once | STANDBY | input good |

### Memory and output

| Check | Limit | Acts after | Torque | EPS off until | openpilot off until |
|---|---|---|---|---|---|
| Our state in RAM is out of its bounds (13) | | 1 tick | at once | STANDBY | input good |
| Calibration damaged (10) | Words in use are checked against their ranges on every tick, the sum of the whole block every 0.13 s | 1 tick after it's found | at once | restart | restart |
| Mazda's scale factor for the torque request is out of range (10) | 128 to 1024 | 1 tick | at once | input good | restart |
| Raised torque calibration damaged | one pass every 72 ms | | goes on with Mazda's limit | | |
| Torque worked out a second time gives another result (15), up to 400 deg | any difference | second time within 0.1 s | ramp | STANDBY, the second time restart | restart |
| Torque request changes too fast, or pushes outward more than 1 deg past the fade (14) | Mazda's slew limit | before it's written | at once | STANDBY | restart |
| Torque request read back isn't the one we wrote, or is too large (14) | | second time within 0.1 s | ramp | STANDBY | restart |
| One of three memory cells doesn't take a value, or the camera's request isn't zero in angle mode | 90, after 0.5 s | second time within 0.1 s | Mazda's lane keep fault | restart | restart |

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
- **The warning bit** on the SPEED page (at the limit for long, wheel past the target) ends nothing by itself. openpilot
  tells the driver to take over, and once the car has stopped, it doesn't steer again until the restart.
- **An output that gets stuck in the middle of a turn** can take up to 1.1 seconds longer to be noticed.
- **Mazda's scale factor for the torque request**, if it's wrong but still between 128 and 1024. Our limit on the slew
  uses it.
- **Everything after our torque request.** Mazda's own monitor looks after that part.
- **Speed frames (`0x202`) that stop.** Mazda's code holds the last speed for up to about a second, and so do we.
- **Three bits of frame `0x211`.** The wait after a stop runs while certain bytes of this frame are zero, and we don't
  know what three of the bits mean. Mazda's 3 seconds filter out a short blip there. In angle mode only 0.2 seconds do.

## What is only shown in the emulator or by calculation

- The image `59f571e2` has not been in a car. The image before it, `19393dc8`, raised on assist setting 5 alone, has
  been driven in one US CX-5.
- The response to the torque, the feed-forward and the effort to overrule it were fitted on cars with setting 5.
  Settings 3 and 4 have been driven with older versions at Mazda's limit. For 1, 2, 6, 7, 9 and 10 there is no drive on
  record.
- For a CX-9, a sudden full reversal of the target in a curve is computed to put the car 1.04 m off its line. The goal
  was 1.0 m.
- In simulated bends, overruling the raised torque took up to 0.5 Nm and 0.2 s more than at Mazda's limit.
- No drives cover a wet road, side wind, pushes, S-bends from 25 to 68 mph, or leaving a turn above 37 mph.
- The car model comes from drive logs. The wheel's inertia isn't pinned down, nothing above 3 Hz was seen, and the
  stiffness on the highway and near the lock isn't measured.
- The hand rules are tuned on a few drivers and on simulated hands.
- Not checked on a real EPS: the exact timing, what it does on a RAM error that can't be corrected, and whether it holds
  460 to 470 deg at standstill.

Faults are tried in the emulator and in the spec tests, by damaging memory, messages and sensors there. That shows what
our code does with them. It doesn't show every way a real EPS can break.
