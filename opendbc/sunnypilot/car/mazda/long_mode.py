"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

from collections.abc import Callable
from typing import Any, NamedTuple

from opendbc.car import Bus, structs
from opendbc.car.mazda.values import DBC, RACE_PLATFORMS, MazdaFlags, MazdaSafetyFlags, long_capable, race_denied

# How openpilot longitudinal takes a Mazda, settled at car start. Two ways to do it: the radar race (the panda
# splices openpilot's accel into the live radar's CRZ_INFO: the radar keeps engagement, the dash, the standstill
# hold, its tracks and the car's emergency braking) and the radar teardown (the radar silenced over UDS and openpilot
# standing in for it: no tracks, no radar emergency braking). And two ways a car is offered them (long_offer):
#
# - by default: a platform the race is driven on (values.RACE_PLATFORMS), its engine part read and not one the race
#   is known to fail on. Longitudinal is on, by the race, with no alpha switch; the one setting hands cruise back to
#   the car's own MRCC (STOCK_CRUISE_PARAM)
# - by the alpha switch: every other car longitudinal can run on, and a default car held on this interface
#   (HOLD_PARAM). By the teardown, unless the driver picks the race (RADAR_MODE_PARAM) where it is offered
RADAR_MODE_PARAM = "MazdaRadarMode"
RADAR_MODE_TEARDOWN = 0
RADAR_MODE_RACE = 1
STOCK_CRUISE_PARAM = "MazdaStockCruise"
# Why a car the race is the default on is on the alpha interface all the same. Unset until the device's settings
# have been carried over once (sunnypilot params_migration).
HOLD_PARAM = "MazdaAlphaLong"
HOLD_NONE = 0
HOLD_KEPT = 1         # set up on alpha long by the teardown before the default existed
HOLD_RACE_FAILED = 2  # the race failed its first drives here (sunnypilot selfdrive/car/race_trial.py)


class LongOffer(NamedTuple):
  """How a car is offered openpilot longitudinal, and what its settings make of it. For card, the settings screens
  and sunnylink alike, so they cannot disagree."""
  alpha_switch: bool = False   # the alpha switch turns longitudinal on
  stock_switch: bool = False   # longitudinal is the default: STOCK_CRUISE_PARAM hands cruise back to the car
  radar_method: bool = False   # under the alpha switch the driver may pick the race (RADAR_MODE_PARAM)
  untested: bool = False       # ... on a platform the race has not been driven on
  failed: bool = False         # ... after it failed here
  on: bool = False             # openpilot longitudinal, as the settings stand
  race: bool = False           # ... by the race


def long_offer(candidate, capable: bool, car_fw, get: Callable[[str], Any], alpha_long: bool) -> LongOffer:
  """From the platform, the firmware and the settings alone: card asks before CarParams exists (capable from
  values.long_capable), the settings screens of a CarParams from any earlier start (its alphaLongitudinalAvailable).
  An unread engine part cannot be held against the deny list, so the race is not offered on one."""
  if not capable:
    return LongOffer()
  engine = [fw.fwVersion for fw in car_fw if fw.ecu == 'engine']
  offered = bool(engine) and not race_denied(engine)
  supported = offered and candidate in RACE_PLATFORMS
  hold = _int(get(HOLD_PARAM))
  if supported and hold == HOLD_NONE:
    on = not get(STOCK_CRUISE_PARAM)
    return LongOffer(stock_switch=True, on=on, race=on)
  return LongOffer(alpha_switch=True, radar_method=offered, untested=offered and not supported, failed=hold == HOLD_RACE_FAILED,
                   on=alpha_long, race=alpha_long and offered and _int(get(RADAR_MODE_PARAM)) == RADAR_MODE_RACE)


def car_long_offer(CP: structs.CarParams, get: Callable[[str], Any], alpha_long: bool) -> LongOffer:
  return long_offer(CP.carFingerprint, CP.alphaLongitudinalAvailable, CP.carFw, get, alpha_long)


def long_on(candidate, car_fw, get: Callable[[str], Any], alpha_long: bool) -> bool:
  """What card builds CarParams on in place of the alpha switch."""
  return long_offer(candidate, long_capable(candidate, car_fw), car_fw, get, alpha_long).on


def apply_long_mode(CP: structs.CarParams, params_dict: dict) -> None:
  """Longitudinal goes from the interface's radar teardown to the radar race (mazda.h, mazda_race_build) where the
  race is the default or the driver chose it. Runs before the interface builds its CarState and CarController,
  which read the flag."""
  if not car_long_offer(CP, params_dict.get, CP.openpilotLongitudinalControl).race:
    return
  CP.flags &= ~MazdaFlags.RADAR_TEARDOWN.value
  safety = CP.safetyConfigs[0]
  safety.safetyParam = (safety.safetyParam & ~MazdaSafetyFlags.LONG.value) | MazdaSafetyFlags.RADAR_RACE.value
  # the live radar's tracks, as the interface's radar verdict has them
  CP.radarUnavailable = Bus.radar not in DBC[CP.carFingerprint] or bool(CP.flags & MazdaFlags.G46L_RADAR)


def _int(value) -> int:
  try:
    return int(value or 0)
  except (TypeError, ValueError):
    return 0
