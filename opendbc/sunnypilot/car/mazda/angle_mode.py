"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

from opendbc.car import structs
from opendbc.car.mazda.values import ANGLE_EPS_FW

# The driver's choice on an angle EPS: steer by angle (default) or by torque, as on stock firmware.
ANGLE_MODE_PARAM = "MazdaEpsAngleMode"


def angle_mode_on(params_dict: dict[str, str]) -> bool:
  return str(params_dict.get(ANGLE_MODE_PARAM, "1")).strip() not in ("0", "False", "false")


def car_fw_for_params(car_fw: list[structs.CarParams.CarFw], params_dict: dict[str, str]) -> list[structs.CarParams.CarFw]:
  """The firmware list the car setup is built from. With angle mode off, the angle EPS is set up as the stock
  image it was built from (KSD5+3210X+C+00 is KSD5-3210X-C-00 plus the angle loop). With stock frames it
  behaves exactly like that image, so torque control, its tune and its panda limits are the stock unit's.
  CarParams.carFw keeps what the EPS reported."""
  if angle_mode_on(params_dict):
    return car_fw
  out = []
  for fw in car_fw:
    if fw.ecu == 'eps' and fw.fwVersion in ANGLE_EPS_FW:
      # card's cached CarParams (every start after the first since boot) hands in readers, which have no copy()
      fw = fw.as_builder() if hasattr(fw, "as_builder") else fw.copy()
      fw.fwVersion = fw.fwVersion.replace(b'+', b'-')
    out.append(fw)
  return out
