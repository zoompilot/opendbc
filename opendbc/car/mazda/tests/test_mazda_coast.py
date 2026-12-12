"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The PCM's coast line (coast.py), logged under the race: the firmware model's numbers, the fade, the
grade observer's holds, and that only the race runs it, without ever gating canValid.
"""
import pytest

from opendbc.car import Bus, DT_CTRL
from opendbc.car.mazda.coast import BRAKE_ON_OFFSET, GRADE_HOLD, OBSERVER_SLEW, CoastModel, coast_flat, fade
from opendbc.car.mazda.tests.conftest import car_interface

BRAKE = 0x78


def run(model, seconds, **kwargs):
  args = dict(v_ego=27.8, gear=6, rpm=1800., acc_x=0., a_ego=0., dsc_braking=False) | kwargs
  out = None
  for _ in range(round(seconds / DT_CTRL)):
    out = model.update(**args)
  return out


@pytest.mark.parametrize("v_kph, gear, rpm, expected", [
  # the research model (brake_path_2026-12-11 scripts/handoff.py coast_flat, T_DRAG -30) at these points
  (100, 6, 1800, -0.46359), (60, 4, 1700, -0.39729), (40, 3, 1500, -0.43709), (30, 3, 1000, -0.19698),
  (110, 6, 2000, -0.51148),
])
def test_coast_matches_the_firmware_model(v_kph, gear, rpm, expected):
  assert coast_flat(v_kph, gear, rpm) == pytest.approx(expected, abs=1e-4)


def test_coast_fades_out_at_low_speed():
  assert fade(-0.4, 25.) == -0.4
  assert fade(-0.4, 11.) == pytest.approx(-0.2)
  assert fade(-0.4, 1.) == 0.


def test_brake_line_is_the_coast_less_the_offset():
  out = run(CoastModel(), 2.)
  assert out.valid
  assert out.coast == pytest.approx(coast_flat(100.08, 6, 1800.), abs=1e-3)
  assert out.brake_line == pytest.approx(out.coast - BRAKE_ON_OFFSET)


def test_grade_lowers_the_coast_and_is_slewed():
  m = CoastModel()
  flat = run(m, 3.).coast
  # 0.5 m/s2 more on the accelerometer than at the wheels: the observer slews toward it
  out = run(m, 0.1, acc_x=0.5)
  assert out.grade <= OBSERVER_SLEW * 0.1 + 1e-6
  out = run(m, 3., acc_x=0.5)
  assert out.grade == pytest.approx(0.5, abs=0.01)
  assert out.coast == pytest.approx(flat - 0.5, abs=0.01)


@pytest.mark.parametrize("cause", ["dsc", "shift"])
def test_grade_holds_through_braking_and_shifts(cause):
  m = CoastModel()
  run(m, 3.)
  if cause == "dsc":
    run(m, 1., acc_x=1.0, dsc_braking=True)
  else:
    run(m, DT_CTRL, gear=5)
  out = run(m, GRADE_HOLD - 0.05, acc_x=1.0, gear=5 if cause == "shift" else 6)
  assert out.observer_frozen and out.grade == pytest.approx(0., abs=1e-6)
  out = run(m, 1., acc_x=1.0, gear=5 if cause == "shift" else 6)
  assert not out.observer_frozen and out.grade > 0.5


def test_unknown_gear_is_not_valid():
  out = run(CoastModel(), 1., gear=0)
  assert not out.valid


def test_only_the_race_runs_it():
  race = car_interface(alpha_long=True)
  assert race.CS.coast_model is not None
  # the accelerometer is read without a liveness check, so a car without it keeps canValid
  assert race.can_parsers[Bus.pt].message_states[BRAKE].ignore_alive
  for CI in (car_interface(alpha_long=True, teardown=True), car_interface(alpha_long=False)):
    assert CI.CS.coast_model is None
    CI.update([])
    assert CI.CS.coast is None


def test_carstate_feeds_it():
  CI = car_interface(alpha_long=True)
  for _ in range(5):
    CI.update([])
  assert CI.CS.coast is not None and not CI.CS.coast.valid  # no gear frame yet
