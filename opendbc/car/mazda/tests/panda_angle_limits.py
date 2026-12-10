"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

mazda.h's angle limits for the angle EPS, as the panda computes them in float32: steer_angle_cmd_checks_vm
with MAZDA_ANGLE_PARAMS at vehicle_speed.min = v_ms. The same computation as the spec's
consts.panda_angle_limits (zoompilot-research eps_angle/spec), which a test checks when the spec is present.
"""
import struct

from opendbc.car.mazda import angle

ISO_LATERAL_ACCEL = 3.0
EARTH_G = 9.81
AVERAGE_ROAD_ROLL = 0.06


def f32(x: float) -> float:
  return struct.unpack(">f", struct.pack(">f", x))[0]


def panda_angle_limits(v_ms: float) -> tuple[int, int]:
  """(max angle, max per-frame delta) in 0.1 deg, before the 4700 cap."""
  sf, wb, sr = f32(angle.PANDA_SLIP_FACTOR), f32(angle.PANDA_WHEELBASE), f32(angle.PANDA_STEER_RATIO)
  acc = f32(f32(ISO_LATERAL_ACCEL) + f32(f32(EARTH_G) * f32(AVERAGE_ROAD_ROLL)))
  jerk = f32(f32(3.0) + f32(f32(EARTH_G) * f32(AVERAGE_ROAD_ROLL)))
  fs = f32(max(f32(f32(v_ms) - 1.0), 1.0))
  cfac = f32(f32(1.0 / f32(1.0 - f32(sf * f32(fs * fs)))) / wb)

  def ang(curv):
    return f32(f32(f32(curv * sr) / cfac) * f32(57.29577951308232))

  max_angle = ang(f32(acc / f32(fs * fs)))
  max_delta = f32(ang(f32(jerk / f32(fs * fs))) / f32(angle.PANDA_FREQUENCY))
  to_can = float(angle.DEG_TO_CAN)
  return int(f32(f32(max_angle * to_can) + 1.0)), int(f32(f32(max_delta * to_can) + 1.0))
