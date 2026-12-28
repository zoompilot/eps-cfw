<!--
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
-->

# Why it's built this way

The decisions behind the code, each with its reason and what it costs. If you want to change one of these, start here.
The thresholds and times are in [safety.md](safety.md).

## Living next to Mazda's code

**Mazda's lane keep has to work as if we weren't there.** A driver without openpilot shouldn't notice a difference. So
the EPS goes back to Mazda's request on the first frame without our marker. The cost: our steering only runs while
Mazda's lane keep state is active, and ends with it.

**Our code sits in erased flash and is reached through two pointers.** Mazda's code stays where it is, and a comparison
with stock shows exactly what we did. The cost: four separate places with 20 KB of code, and little room left.

**The only way out is Mazda's torque request.** Everything we ask for still passes Mazda's limits, its monitor and its
motor protection. The cost: we can't do what that path doesn't allow, such as holding the wheel at a stop.

**Every changed byte is accounted for.** The builder has a reason for each byte that differs from stock and refuses an
image with any other. The cost: some changes need an edit in the builder too.

**Region 1 is fixed, additions go elsewhere.** The build compares this part of the code byte for byte with a known
version. New functions live in the other regions, and a changed address in region 1 leads to them. So code that has been
driven stays as it was. The cost: it's harder to follow. `d_limit` in `controller.c`, for one, is still there, but
`d_limit_v6` in `safety_checks.c` is what runs.

**The software ID differs from stock.** Two bytes are changed, so that a patched EPS can be told from a stock one.

**No two images look the same to openpilot.** openpilot knows an EPS by its build number and a 16 bit checksum of the
calibration. The builder keeps a register and refuses a second image with the same pair and other bytes. The cost: a
test image needs a number or a register of its own.

## Spec first

**The control law is a Python model.** `spec/reference_model.py` says what the firmware has to do, and the C follows it
function by function. You can read and test it without an EPS. The cost: every change is written twice.

**The compiled code is compared with the model tick by tick.** It runs in an emulator of the EPS's processor. All its
outputs and state have to match, with the same integer arithmetic. That checks the compiler's work too, and not only the
C.

**No division, no floating point, no helper functions from the compiler.** The processor has no floating point unit, and
we link no library. The build fails if one of the three slips in. The cost: fixed point arithmetic with precomputed
reciprocals.

**The calibration only changes with a flash.** There is one per image, and nothing on CAN can alter it. The cost: a
build and a flash for every try.

**The calibration is checked while driving.** Each word has a range and the block has a sum. The words in use are
checked right before they're used. Some words also have rules between them, and those are checked only at the start. The
cost: part of every tick, and one bad word ends the steering until the restart.

**A damaged torque block doesn't end the steering.** The raised ceiling has a block of its own. Without it, steering
works at Mazda's limit. The cost: the two runaway checks and the warning at the limit go with the extra torque.

## Torque

**The torque ceiling is raised between a stop and 65 mph.** Some turns need more than Mazda allows, most of all from 28
mph up. The cost: Mazda's own table and the copy that its monitor uses had to be raised too, or they would cut the extra
torque. That monitor no longer stands at Mazda's line.

**It is raised for all ten assist settings.** Every car with this EPS gets the same torque. The cost: only setting 5 has
been driven with it, and the feed-forward and the hand rules were fitted there.

**The torque rises no faster than Mazda's.** Our request keeps Mazda's slew limit, and a second check that reads neither
the control law nor the calibration holds it to the same value. The cost: 1.4 seconds from zero to the most torque at
low speed.

**No lower cap of our own.** The loop may use what the table allows, so that it's never weaker than Mazda's lane keep.
The cost: a wrong target can move the wheel as hard as the table allows.

**It ends on a ramp.** After most faults the torque goes to zero in under a second. Where the state or the step of the
output can't be trusted, it goes to zero at once. A higher torque ramps down a little faster, so the time stays the
same.

**With the wheel stuck, the torque fills up to the limit.** If the wheel stands still far from the target, the loop
alone doesn't always use what it may. This part starts only then, never goes over the limit, and is taken back while the
target is coming closer.

## The loop

**The feed-forward never exceeds the torque limit.** With more, the output stays at the limit whatever the loop says,
and in a quick change of direction the integrator has to carry the rest.

**The integrator lets go fast.** While it works against an error of more than 2 deg it unwinds four times as fast, and
it's cut when the target crosses the middle at speed. Otherwise it takes the correction of one curve into the opposite
one, and the check that the wheel follows can trip. It doesn't add up at all while a hand is on the wheel, at the torque
limit, near the lock, or while the torque is still fading in.

**Wheel speed comes from a filter with a finite memory.** It uses the last twelve values. One wrong value is gone after
twelve ticks, and two runs that saw the same twelve values are in the same state.

## The angle

**The limit is 470 deg.** The wheel's stop is at about 484, and the torque fades out before 470. Whether the EPS can
hold 460 to 470 deg at standstill isn't known.

**The motor's sensor steers, the car's sensor sets the zero.** The zero is a mean of 16 values, taken while the wheel is
nearly still and both agree. The cost: no steering before that has happened.

**The zero is corrected at speed, by 1 deg at most.** The two sensors have been up to 0.84 deg apart on a drive, enough
to put a car 0.2 m off the middle of the lane. The correction is learned from 55 km/h and not used below 40. The checks
that compare the sensors look at the angle without it, so a wrong correction can't hide a broken sensor. The cost: it's
learned anew after every start.

**A run starts only when both sensors agree closely.** The limit is tighter than the one while steering, which has to
allow for a moving wheel.

## Your hand

**Your hand turns the torque down directly.** You don't wait for a timer to run out, only a moment, and the torque comes
back slowly. The numbers come from a few drivers and from simulated hands. A validated model of a hand doesn't exist
here.

**We hand over before Mazda does.** Mazda's code counts how long you push, and then stops lane keep. We read that
counter, never write it, and let go early enough that our torque is gone before Mazda acts.

**Helping isn't a fault.** When you help it in a turn, the torque doesn't work against you, and the integrator waits.
That holds up to a distance past the target. On a straight every hand counts as against, because there is no direction
to help in.

**After an override the extra torque waits.** It comes back when the wheel is on target and nearly still. Until then
your hand only has to beat Mazda's limit.

## Faults

**Most checks of memory and output act on the second wrong tick within a short time.** One glitch shouldn't end the
steering in the middle of a curve. The cost: a wrong value can stand for that long.

**After a fault in the steering itself, it stays off until a restart.** Such a fault may mean that the EPS is broken, so
we don't try again. openpilot enforces this from the first time, the EPS itself only from the second fault 15 of a
drive. Lost messages and bad sensor values are different: steering comes back when they do.

**The torque is computed twice, in two ways.** The demand, the feed-forward and the integrator are worked out again from
the inputs, with other expressions. A word that goes wrong on the way shows up as a difference. The cost: more code, and
time in every tick, so the three take turns.

**The torque request is read back.** It's the one thing Mazda's code takes from us. If the memory cell itself is broken,
our code can't help any more, so we set Mazda's own lane keep fault. The cost: the camera's lane keep is gone too, until
the restart.

**Being at the limit isn't a fault.** In a tight turn the wheel can stand short of the target with all the torque in
use. The check that the wheel follows excuses this above a certain angle, with angles taken from real drives. The cost:
an output that gets stuck in a turn is found later.

## Stopping and starting

**No steering while stopped.** Mazda's lane keep stops under 0.5 km/h and starts from 1 km/h. We leave both alone.

**The wait after a stop is much shorter than Mazda's.** Only in angle mode, only after a stop the EPS has seen, and only
by moving Mazda's counter forward. If Mazda's count starts over before lane keep is on, it's moved forward again.
Mazda's own test still runs on every tick after that. Whenever something is in doubt, Mazda's wait stays. The cost: a
short blip in the camera's frame is filtered for less time.

## On the bus

**The command uses Mazda's own frame, `0x243`.** The EPS already receives it and checks its counter and checksum. A
camera frame in its place is a clear sign to give Mazda's lane keep back.

**The answer goes out on `0x219`.** panda stops the steering when it's late, and a low ID gets through on a busy bus. No
Mazda we have logged uses this ID. The cost: two more changed bytes, in Mazda's table of transmit IDs.

**A frame that can't be sent gives its counter back.** Otherwise the receiver would see a gap and take it for a fault.
