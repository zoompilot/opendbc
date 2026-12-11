"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

from opendbc.car import structs
from opendbc.car.mazda.values import MazdaFlags, MazdaSafetyFlags

# The driver's choice of how alpha long takes the car: the radar race (default) or the radar teardown,
# which silences the radar over UDS and stands in for it. Read at car start.
RADAR_TEARDOWN_PARAM = "MazdaRadarTeardown"


def radar_teardown_on(params_dict: dict[str, str]) -> bool:
  return str(params_dict.get(RADAR_TEARDOWN_PARAM, "0")).strip() in ("1", "True", "true")


def apply_long_mode(CP: structs.CarParams, params_dict: dict[str, str]) -> None:
  """Alpha long by radar teardown instead of the radar race, when the driver chose it: the radar is put
  in its programming session over UDS (car/mazda/radar_session.py) and openpilot stands in for it on
  both sides of the harness, so openpilot has no radar tracks and the panda runs the teardown mode,
  not the race. Runs before the interface builds its CarState and CarController, which read the flag."""
  if CP.brand != "mazda" or not CP.openpilotLongitudinalControl or not radar_teardown_on(params_dict):
    return
  CP.flags |= MazdaFlags.RADAR_TEARDOWN.value
  safety = CP.safetyConfigs[0]
  safety.safetyParam &= ~(MazdaSafetyFlags.RADAR_RACE.value | MazdaSafetyFlags.PCM_HOLD.value)
  safety.safetyParam |= MazdaSafetyFlags.LONG.value
  CP.radarUnavailable = True
