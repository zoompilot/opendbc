"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import numpy as np
import pytest

from opendbc.car import structs
from opendbc.car.car_helpers import interfaces
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.gm import eps_model
from opendbc.car.gm.values import CAR, CarControllerParams
from opendbc.car.interfaces import get_torque_params
from opendbc.sunnypilot.car.lateral_tune import get_steer_rail_schedule, get_tune_scale, nnlc_model_valid

SPEEDS = (10., 30., 45., 60., 90., 110., 150.)

# What the EPS's own curve code returned for these inputs, run instruction by instruction from the flash
# image: (km/h, hand + request Nm, assist Nm)
FIRMWARE_RUNS = (
  (16.0, -2.9, -14.094), (16.0, -1.2, -1.703), (16.0, 0.25, 0.172),
  (16.0, 0.9, 1.016), (16.0, 1.7, 3.297), (16.0, 2.4, 8.0),
  (16.0, 3.0, 15.625), (26.0, -2.9, -10.953), (26.0, -1.2, -1.578),
  (26.0, 0.25, 0.172), (26.0, 0.9, 0.953), (26.0, 1.7, 3.0),
  (26.0, 2.4, 6.625), (26.0, 3.0, 12.0), (50.0, -2.9, -8.266),
  (50.0, -1.2, -1.469), (50.0, 0.25, 0.172), (50.0, 0.9, 0.906),
  (50.0, 1.7, 2.75), (50.0, 2.4, 5.469), (50.0, 3.0, 8.922),
  (80.0, -2.9, -7.094), (80.0, -1.2, -1.406), (80.0, 0.25, 0.172),
  (80.0, 0.9, 0.875), (80.0, 1.7, 2.578), (80.0, 2.4, 4.875),
  (80.0, 3.0, 7.594), (120.0, -2.9, -6.719), (120.0, -1.2, -1.375),
  (120.0, 0.25, 0.172), (120.0, 0.9, 0.859), (120.0, 1.7, 2.516),
  (120.0, 2.4, 4.703), (120.0, 3.0, 7.188),
)


class TestCurve:
  @pytest.mark.parametrize("kph, x, assist", FIRMWARE_RUNS)
  def test_matches_the_firmware(self, kph, x, assist):
    # the EPS works in 1/64 Nm with rounded tables
    assert eps_model.steady_output(x, kph) - x == pytest.approx(assist, abs=0.1)

  @pytest.mark.parametrize("kph", SPEEDS)
  def test_odd_and_rising(self, kph):
    x = np.linspace(-3, 3, 601)
    y = np.array([eps_model.steady_output(v, kph) for v in x])
    assert np.all(np.diff(y) > 0)
    np.testing.assert_allclose(y, -y[::-1], atol=1e-12)

  @pytest.mark.parametrize("kph", SPEEDS)
  @pytest.mark.parametrize("hand", (-2., -0.5, 0., 0.5, 1., 2.))
  def test_round_trip(self, kph, hand):
    top = eps_model.ceiling(kph)
    for command in np.linspace(-1.2, 1.2, 49):
      request = eps_model.request_for(command, kph, hand)
      assert abs(request) <= eps_model.REQUEST_MAX
      assert eps_model.command_for(request, kph, hand) == pytest.approx(np.clip(command, -top, top), abs=1e-9)


class TestHand:
  @pytest.mark.parametrize("kph", SPEEDS)
  def test_a_hand_helping_lowers_the_request(self, kph):
    requests = [eps_model.request_for(0.4, kph, hand) for hand in (0., 0.3, 0.6, 1., 1.5)]
    assert requests[0] == requests[1]
    assert all(a > b > 0 for a, b in zip(requests[1:], requests[2:], strict=False))

  @pytest.mark.parametrize("kph", SPEEDS)
  def test_a_hand_against_is_never_made_up_for(self, kph):
    for hand in (-0.3, -1., -3.):
      assert eps_model.request_for(0.4, kph, hand) == eps_model.request_for(0.4, kph)


def volt():
  CI = interfaces[CAR.CHEVROLET_VOLT]
  CP = CI.get_non_essential_params(CAR.CHEVROLET_VOLT)
  return CI(CP, CI.get_non_essential_params_sp(CP, CAR.CHEVROLET_VOLT))


def steer(CI, command, v_ego, hand=0., frames=300):
  """Runs the real carcontroller. Returns the 0x180 torques sent and the last reported actuators."""
  CC = structs.CarControl(latActive=True)
  CC.actuators.torque = command
  CI.CS.out = structs.CarState(vEgo=v_ego, vEgoRaw=v_ego, steeringTorque=hand)
  sent, out = [], None
  for i in range(frames):
    out, can_sends = CI.CC.update(CC.as_reader(), structs.CarControlSP(), CI.CS, int(i * 1e7) + 10**9)
    sent += [out.torqueOutputCan for addr, *_ in can_sends if addr == 0x180]
  return sent, out


class TestCarController:
  @pytest.mark.parametrize("v_ego", (8., 15., 25., 35.))
  @pytest.mark.parametrize("command", (-0.5, -0.1, 0.02, 0.3, 0.6))
  @pytest.mark.parametrize("hand", (0., 0.5, -0.5))
  def test_reports_what_it_was_asked_for(self, v_ego, command, hand):
    _, out = steer(volt(), command, v_ego, hand)
    assert out.torqueOutputCan == round(eps_model.request_for(command, v_ego * CV.MS_TO_KPH, hand) * 100)
    # controlsd calls a mismatch over 0.01 a limited command
    assert out.torque == pytest.approx(command, abs=5e-3)

  def test_keeps_to_the_pandas_limits(self):
    for v_ego in (8., 30.):
      CI = volt()
      sent = [0] + steer(CI, 1., v_ego)[0] + steer(CI, -1., v_ego)[0]
      assert max(sent) == CarControllerParams.STEER_MAX and min(sent) == -CarControllerParams.STEER_MAX
      for a, b in zip(sent, sent[1:], strict=False):
        up = abs(b) > abs(a) and a * b >= 0
        assert abs(b - a) <= (CarControllerParams.STEER_DELTA_UP if up else CarControllerParams.STEER_DELTA_DOWN)

  def test_reports_the_ceiling(self):
    _, out = steer(volt(), 1., 10.)
    assert out.torque == pytest.approx(eps_model.ceiling(36.)) and out.torque < 0.7


class TestTune:
  def test_torque_tune_survives_a_second_configure(self):
    CI = volt()
    for _ in range(2):
      assert CI.CP.lateralTuning.which() == 'torque'
      assert CI.CP.lateralTuning.torque.latAccelFactor == pytest.approx(eps_model.LAT_ACCEL_FACTOR)
      assert CI.CP.lateralTuning.torque.friction == pytest.approx(eps_model.FRICTION)
      CI.configure_torque_tune(CAR.CHEVROLET_VOLT, CI.CP.lateralTuning)

  def test_rail_and_scale(self):
    CP = volt().CP
    bp, rail = get_steer_rail_schedule(CP)
    assert rail[-1] == 1. and rail == sorted(rail)
    assert bp[0] * CV.MS_TO_KPH == pytest.approx(27.)
    fitted = get_torque_params()[CAR.CHEVROLET_VOLT]['LAT_ACCEL_FACTOR']
    assert get_tune_scale(CP) == pytest.approx(eps_model.LAT_ACCEL_FACTOR / fitted, rel=1e-3)
    assert not nnlc_model_valid(CP)

  @pytest.mark.parametrize("car", (CAR.CHEVROLET_BOLT_EUV, CAR.CHEVROLET_VOLT_2019, CAR.BUICK_LACROSSE))
  def test_other_cars_are_unchanged(self, car):
    CP = interfaces[car].get_non_essential_params(car)
    assert not CarControllerParams(CP).EPS_MODEL and nnlc_model_valid(CP)
    assert get_steer_rail_schedule(CP) is None and get_tune_scale(CP) == 1.
