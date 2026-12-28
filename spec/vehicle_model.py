"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The car's geometry and the limits panda puts on an angle command. The EPS checks every target against the same model, so
a frame panda lets through is never refused here. consts.py builds the calibration's speed rows from it.
"""
import math
import struct

LOCK_DEG = 484              # the wheel's mechanical stop; the smallest measured is 484.1 deg on message 0x086
CAP_DEG = 470               # largest target, here and in panda: 14 deg inside the stop

# opendbc's values for the 2022 CX-5
WHEELBASE = 2.698
STEER_RATIO = 18.1
CENTER_TO_FRONT = 0.41 * WHEELBASE
TIRE_STIFFNESS_FACTOR = 1.0
# opendbc's VehicleDynamicsParams: the car the tyre stiffness is scaled from
VDP_MASS, VDP_WB, VDP_CF, VDP_CR = 1462.0, 2.70, 192150.0, 202500.0
VDP_C2F = VDP_WB * 0.4
VDP_C2R = VDP_WB - VDP_C2F

# panda's limits (safety/lateral.h)
ISO_LATERAL_ACCEL = 3.0     # m/s^2
ISO_LATERAL_JERK = 3.0      # m/s^3
EARTH_G = 9.81
AVERAGE_ROAD_ROLL = 0.06
ANGLE_DEG_TO_CAN = 10.0     # the target is sent in 0.1 deg
ANGLE_FRAME_HZ = 100
PANDA_RT_FRAMES_PER_S = 128     # panda passes at most 32 frames in 250 ms


def slip_factor():
  c2r = WHEELBASE - CENTER_TO_FRONT
  cf = (VDP_CF * TIRE_STIFFNESS_FACTOR) / VDP_MASS * (c2r / WHEELBASE) / (VDP_C2R / VDP_WB)
  cr = (VDP_CR * TIRE_STIFFNESS_FACTOR) / VDP_MASS * (CENTER_TO_FRONT / WHEELBASE) / (VDP_C2F / VDP_WB)
  return 1.0 * (cf * CENTER_TO_FRONT - cr * c2r) / (WHEELBASE ** 2 * cf * cr)


SLIP_FACTOR = slip_factor()


def f32(x):
  """Round to IEEE single, as panda computes."""
  return struct.unpack(">f", struct.pack(">f", x))[0]


def panda_angle_limits(v_ms):
  """(largest target, largest step per frame) in 0.1 deg that panda allows when its lowest recent speed is v_ms: panda's
  steer_angle_cmd_checks_vm with the float32 rounding of every step."""
  sf, wb, sr = f32(SLIP_FACTOR), f32(WHEELBASE), f32(STEER_RATIO)
  acc = f32(f32(ISO_LATERAL_ACCEL) + f32(f32(EARTH_G) * f32(AVERAGE_ROAD_ROLL)))
  jerk = f32(f32(ISO_LATERAL_JERK) + f32(f32(EARTH_G) * f32(AVERAGE_ROAD_ROLL)))
  fs = f32(max(f32(f32(v_ms) - 1.0), 1.0))
  cfac = f32(f32(1.0 / f32(1.0 - f32(sf * f32(fs * fs)))) / wb)

  def ang(curv):
    return f32(f32(f32(curv * sr) / cfac) * f32(180 / math.pi))

  max_angle = ang(f32(acc / f32(fs * fs)))
  max_rate = ang(f32(jerk / f32(fs * fs)))
  max_delta = f32(max_rate / f32(ANGLE_FRAME_HZ))
  return int(f32(f32(max_angle * ANGLE_DEG_TO_CAN) + 1.0)), int(f32(f32(max_delta * ANGLE_DEG_TO_CAN) + 1.0))


def panda_row():
  """The values panda needs for the same model (AngleSteeringParams and the angle limits)."""
  return {
    "slip_factor": SLIP_FACTOR, "steer_ratio": STEER_RATIO, "wheelbase": WHEELBASE,
    "angle_deg_to_can": ANGLE_DEG_TO_CAN, "frequency": ANGLE_FRAME_HZ, "max_angle": CAP_DEG * 10,
  }
