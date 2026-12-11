"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

from opendbc.car import Bus, structs
from opendbc.car.mazda.values import DBC, MazdaFlags, MazdaSafetyFlags, race_pcm, race_safety_param

# The driver's choice of how alpha long takes the car, read at car start: the radar teardown (RADAR_MODE_TEARDOWN,
# the interface's default), which silences the radar over UDS and stands in for it, or the radar race
# (RADAR_MODE_RACE), still being proven, and offered only on the PCM classes it has been driven on (values.race_pcm).
RADAR_MODE_PARAM = "MazdaRadarMode"
RADAR_MODE_TEARDOWN = 0
RADAR_MODE_RACE = 1


def race_chosen(params_dict: dict[str, str]) -> bool:
  """Only an explicit race; anything else is the teardown."""
  try:
    return int(params_dict.get(RADAR_MODE_PARAM) or RADAR_MODE_TEARDOWN) == RADAR_MODE_RACE
  except (TypeError, ValueError):
    return False


def engine_fw(CP: structs.CarParams) -> list[bytes]:
  return [fw.fwVersion for fw in CP.carFw if fw.ecu == 'engine']


def race_offered(CP: structs.CarParams) -> bool:
  """From the engine part in carFw, not a flag, so the settings show it from a CarParams any build cached: right
  after an install, before the car starts."""
  return CP.brand == "mazda" and CP.alphaLongitudinalAvailable and race_pcm(engine_fw(CP))


def apply_long_mode(CP: structs.CarParams, params_dict: dict[str, str]) -> None:
  """Switch alpha long from the interface's radar teardown to the radar race (mazda.h, mazda_race_build) where it is
  offered and the driver chose it: the radar keeps engagement, the dash, the standstill hold and the camera's AEB
  inputs, and openpilot keeps its tracks. Runs before the interface builds its CarState and CarController, which
  read the flag."""
  if not (CP.openpilotLongitudinalControl and race_offered(CP) and race_chosen(params_dict)):
    return
  CP.flags &= ~MazdaFlags.RADAR_TEARDOWN.value
  safety = CP.safetyConfigs[0]
  safety.safetyParam = (safety.safetyParam & ~MazdaSafetyFlags.LONG.value) | race_safety_param(engine_fw(CP))
  # the live radar's tracks, as the interface's radar verdict has them
  CP.radarUnavailable = Bus.radar not in DBC[CP.carFingerprint] or bool(CP.flags & MazdaFlags.G46L_RADAR)
