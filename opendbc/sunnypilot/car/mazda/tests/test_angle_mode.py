"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import pytest

from opendbc.car import structs
from opendbc.car.car_helpers import get_car
from opendbc.car.mazda.angle import Cause
from opendbc.car.mazda.interface import CarInterface
from opendbc.car.mazda.values import CAR, MazdaFlags, MazdaSafetyFlags
from opendbc.sunnypilot.car.interfaces import car_fw_for_params
from opendbc.sunnypilot.car.mazda.angle_mode import ANGLE_MODE_PARAM
from opendbc.sunnypilot.car.mazda.values import MazdaFlagsSP

ANGLE_FW = b'KSD5+3210X+C+00' + b'\x00' * 9
STOCK_FW = b'KSD5-3210X-C-00' + b'\x00' * 9
V6_FW = b'KSD5+3210X+D+00' + b'\x00' * 9
FINGERPRINT = {0: {0x477: 8}, 1: {}, 2: {}}


def _fw(version, ecu="eps", address=0x730):
  return structs.CarParams.CarFw(ecu=ecu, fwVersion=version, address=address, brand="mazda")


def _car_fw(eps):
  return [_fw(eps), _fw(b'PX2G-188K2-H\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00', "engine", 0x7e0)]


def _params(car_fw, alpha_long=False):
  CP = CarInterface.get_params(CAR.MAZDA_CX5_2022, FINGERPRINT, car_fw, alpha_long, False, False)
  CP_SP = CarInterface.get_params_sp(CP, CAR.MAZDA_CX5_2022, FINGERPRINT, car_fw, alpha_long, False, False)
  return CP, CP_SP


def _setup(eps, params_list, alpha_long=False):
  return _params(car_fw_for_params(_car_fw(eps), params_list), alpha_long)


@pytest.mark.parametrize("params_list", [None, [], [{ANGLE_MODE_PARAM: "1"}], [{ANGLE_MODE_PARAM: True}], [{"MazdaTjaButton": "0"}]])
def test_angle_mode_is_the_default(params_list):
  CP, _ = _setup(ANGLE_FW, params_list)
  assert CP.flags & MazdaFlags.ANGLE_EPS
  assert CP.steerControlType == structs.CarParams.SteerControlType.angle
  assert CP.safetyConfigs[0].safetyParam & MazdaSafetyFlags.ANGLE


@pytest.mark.parametrize("alpha_long", [False, True])
@pytest.mark.parametrize("off", ["0", "False", False])  # card passes Params.get, a bool
def test_torque_mode_is_the_stock_unit(off, alpha_long):
  # every field of the car setup, panda safety included, is the stock KSD5-3210X-C-00 unit's
  CP, CP_SP = _setup(ANGLE_FW, [{ANGLE_MODE_PARAM: off}], alpha_long)
  CP_stock, CP_SP_stock = _params(_car_fw(STOCK_FW), alpha_long)
  assert CP.to_dict() == CP_stock.to_dict()
  assert CP_SP == CP_SP_stock
  assert not CP.flags & MazdaFlags.ANGLE_EPS
  assert CP.steerControlType == structs.CarParams.SteerControlType.torque
  assert not CP.safetyConfigs[0].safetyParam & MazdaSafetyFlags.ANGLE
  assert not CP.dashcamOnly


def test_torque_mode_touches_only_the_angle_eps():
  others = [_fw(b'KSD5+3210X+Z+00' + b'\x00' * 9), _fw(STOCK_FW), _fw(ANGLE_FW, "engine", 0x7e0)]
  assert [f.fwVersion for f in car_fw_for_params(others, [{ANGLE_MODE_PARAM: "0"}])] == [f.fwVersion for f in others]


@pytest.mark.parametrize("platform", [CAR.MAZDA_CX5, CAR.MAZDA_CX5_2022])
@pytest.mark.parametrize("mode", ["0", "1"])
def test_cached_car_params_start(platform, mode):
  # every start after the first since boot fingerprints from CarParamsCache, whose carFw are capnp readers
  cached = structs.CarParams(carVin="JM3KF0000N0000000", carFw=_car_fw(ANGLE_FW))
  with structs.car.CarParams.from_bytes(cached.to_bytes()) as cached_params:
    CI = get_car(lambda wait_for_one=False: [[]], lambda msgs: None, lambda obd: None, False, False, cached_params,
                 str(platform), [{ANGLE_MODE_PARAM: mode == "1"}])
  assert bool(CI.CP.flags & MazdaFlags.ANGLE_EPS) == (mode == "1")
  assert [fw.fwVersion for fw in CI.CP.carFw] == [ANGLE_FW, _car_fw(ANGLE_FW)[1].fwVersion]


def test_reported_firmware_is_kept():
  car_fw = _car_fw(ANGLE_FW)
  mapped = car_fw_for_params(car_fw, [{ANGLE_MODE_PARAM: "0"}])
  assert mapped[0].fwVersion == STOCK_FW
  assert car_fw[0].fwVersion == ANGLE_FW and car_fw[0].address == mapped[0].address == 0x730


def test_angle_car_params_delay():
  # CarParams carry v5.1's measured delay from the start (the firmware's own number follows on carStateSP once it reports)
  from opendbc.car.mazda import angle
  cached = structs.CarParams(carVin="JM3KF0000N0000000", carFw=_car_fw(ANGLE_FW))
  with structs.car.CarParams.from_bytes(cached.to_bytes()) as cached_params:
    CI = get_car(lambda wait_for_one=False: [[]], lambda msgs: None, lambda obd: None, False, False, cached_params,
                 str(CAR.MAZDA_CX5_2022), [{ANGLE_MODE_PARAM: "1"}])
  assert CI.CP.flags & MazdaFlags.ANGLE_EPS
  assert CI.CP.steerActuatorDelay == pytest.approx(angle.STEER_ACTUATOR_DELAY) == pytest.approx(0.18)


# ---- V6 never steers by torque: a part number of its own, and with the switch off no steering at all ----

def _car(eps, mode, platform=CAR.MAZDA_CX5_2022):
  cached = structs.CarParams(carVin="JM3KF0000N0000000", carFw=_car_fw(eps))
  return get_car(lambda wait_for_one=False: [[]], lambda msgs: None, lambda obd: None, False, False, cached, str(platform), [{ANGLE_MODE_PARAM: mode}])


@pytest.mark.parametrize("platform", [CAR.MAZDA_CX5, CAR.MAZDA_CX5_2022])
@pytest.mark.parametrize("mode,off", [("1", False), (True, False), ("0", True), (False, True), ("False", True)])
def test_v6_is_the_angle_eps_whatever_the_switch_says(platform, mode, off):
  CI = _car(V6_FW, mode, platform)
  CP = CI.CP
  assert CP.flags & MazdaFlags.ANGLE_EPS and CP.flags & MazdaFlags.ANGLE_EPS_V6 and not CP.dashcamOnly
  assert CP.steerControlType == structs.CarParams.SteerControlType.angle
  assert CP.safetyConfigs[0].safetyParam & MazdaSafetyFlags.ANGLE            # where the panda lets no torque request through
  assert bool(CI.CP_SP.flags & MazdaFlagsSP.V6_ANGLE_MODE_OFF) is off
  assert CI.CS.angle_fb.angle_mode_off is off and CI.CS.angle_fb.permanent_fault is off and CI.CS.angle_fb.v6_part is True
  assert (CI.CS.angle_fb.cause == Cause.ANGLE_MODE_OFF) is off


@pytest.mark.parametrize("mode", ["0", "1"])
@pytest.mark.parametrize("eps", [ANGLE_FW, STOCK_FW])
def test_the_other_epss_are_as_before(eps, mode):
  CI = _car(eps, mode)
  assert not CI.CP.flags & MazdaFlags.ANGLE_EPS_V6 and not CI.CP_SP.flags & MazdaFlagsSP.V6_ANGLE_MODE_OFF
  assert bool(CI.CP.flags & MazdaFlags.ANGLE_EPS) is (eps == ANGLE_FW and mode == "1")
  assert not CI.CS.angle_fb.angle_mode_off
