"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

from opendbc.car import structs
from opendbc.car.mazda.values import MazdaFlags, MazdaSafetyFlags

# The driver's choice of how alpha long takes the car, read at car start: the radar teardown (RADAR_MODE_TEARDOWN,
# the default), which silences the radar over UDS and stands in for it, or the radar race (RADAR_MODE_RACE), still
# being proven on the car, and offered only on the PCM classes it has been driven on (MazdaFlags.RACE_PCM).
RADAR_MODE_PARAM = "MazdaRadarMode"
RADAR_MODE_TEARDOWN = 0
RADAR_MODE_RACE = 1


def radar_teardown_on(params_dict: dict[str, str]) -> bool:
  """Anything but an explicit race is the teardown."""
  try:
    return int(params_dict.get(RADAR_MODE_PARAM) or RADAR_MODE_TEARDOWN) != RADAR_MODE_RACE
  except (TypeError, ValueError):
    return True


def race_offered(CP: structs.CarParams) -> bool:
  return CP.brand == "mazda" and CP.alphaLongitudinalAvailable and bool(CP.flags & MazdaFlags.RACE_PCM)


def apply_long_mode(CP: structs.CarParams, params_dict: dict[str, str]) -> None:
  """Alpha long by radar teardown unless the driver chose the race on a PCM it is offered on: the radar is put
  in its programming session over UDS (car/mazda/radar_session.py) and openpilot stands in for it on
  both sides of the harness, so openpilot has no radar tracks and the panda runs the teardown mode,
  not the race. Runs before the interface builds its CarState and CarController, which read the flag."""
  if CP.brand != "mazda" or not CP.openpilotLongitudinalControl or (race_offered(CP) and not radar_teardown_on(params_dict)):
    return
  CP.flags |= MazdaFlags.RADAR_TEARDOWN.value
  safety = CP.safetyConfigs[0]
  safety.safetyParam &= ~(MazdaSafetyFlags.RADAR_RACE.value | MazdaSafetyFlags.PCM_HOLD.value)
  safety.safetyParam |= MazdaSafetyFlags.LONG.value
  CP.radarUnavailable = True
