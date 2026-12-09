"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import numpy as np

from opendbc.car import DT_CTRL, rate_limit
from opendbc.car.mazda.values import CarControllerParams

# Frames the brake release may hold the command above the plan.
BRAKE_RELEASE_FRAMES = int(CarControllerParams.ACCEL_BRAKE_RELEASE_T / DT_CTRL)


class AccelShaper:
  """openpilot's accel request between the plan and the panda's race slot, shaped like stock MRCC's.

  The plan is slew-limited, and positive commands are capped by a ceiling and build rate keyed on
  speed and lift at stock's rate. A plan that is done braking walks the command up until the DSC
  lets go, because until then the PCM keeps the engine at fuel cut and the car coasts whatever the
  command says. The standstill hold is the radar's (the panda keeps its command while it holds).
  accel_last is the command the PCM had the frame before: ours while racing, the radar's otherwise,
  so a takeover starts from where the radar left the car.
  """

  def __init__(self):
    self.brake_release_frames = 0

  def update(self, long_active: bool, plan_accel: float, accel_last: float, standstill: bool, v_ego: float,
             friction_braking: bool = False) -> float:
    # Each release is one bounded attempt, so a DSC that keeps braking is not leaned on.
    if not (friction_braking and long_active) or plan_accel < 0.:
      self.brake_release_frames = 0
    if not long_active:
      return 0.

    accel = float(np.clip(plan_accel, CarControllerParams.ACCEL_MIN, CarControllerParams.ACCEL_MAX))
    accel = rate_limit(accel, accel_last, CarControllerParams.ACCEL_WINDDOWN_LIMIT, CarControllerParams.ACCEL_WINDUP_LIMIT)
    if accel > 0.:
      # Cap positive commands by speed: ceiling and build rate.
      ceiling = float(np.interp(v_ego, CarControllerParams.ACCEL_CEILING_BP, CarControllerParams.ACCEL_CEILING_V))
      build = float(np.interp(v_ego, CarControllerParams.ACCEL_BUILD_BP, CarControllerParams.ACCEL_BUILD_V)) * DT_CTRL
      accel = min(accel, ceiling, max(accel_last, 0.) + build)
    if accel_last > 0. and plan_accel >= 0.:
      # Lift the throttle at stock's rate; a brake request bypasses this above.
      accel = max(accel, accel_last + CarControllerParams.ACCEL_LIFT_LIMIT * DT_CTRL)
    if friction_braking and plan_accel >= 0. and not standstill and self.brake_release_frames < BRAKE_RELEASE_FRAMES:
      # The plan is done braking but the DSC is not: cross the PCM's release threshold.
      self.brake_release_frames += 1
      accel = max(accel, min(accel_last + CarControllerParams.ACCEL_BRAKE_RELEASE_RAMP * DT_CTRL,
                             CarControllerParams.ACCEL_BRAKE_RELEASE_MAX))
    return accel
