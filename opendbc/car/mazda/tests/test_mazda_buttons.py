"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

CRZ_BTNS from the controller: the resume button, which releases stock MRCC's standstill hold in
both longitudinal modes, and the cancel settle.
"""
import pytest

from opendbc.car.mazda.carcontroller import CANCEL_SETTLE_FRAMES
from opendbc.car.mazda.tests.conftest import CRZ_BTNS, LongCtrlState, addrs, car_controller, mazda_car_state, step


class TestResumeButton:

  @pytest.mark.parametrize("alpha_long", [True, False])
  def test_resume_button_releases_the_stock_hold(self, alpha_long):
    # the radar owns the hold in both modes (under the radar race the panda keeps its command
    # while it holds), and the button is the lever openpilot has on it
    controller = car_controller(alpha_long=alpha_long)
    cs = mazda_car_state(controller.CP, controller.CP_SP)
    held = dict(accel=0.3, cruise_engaged=True, standstill=True)
    assert CRZ_BTNS not in drive(controller, cs, 10, resume=False, **held)
    assert CRZ_BTNS in drive(controller, cs, 10, resume=True, **held)


def cancel_kwargs(**over):
  """openpilot disengaged, the car still reporting cruise on, controlsd asking for a cancel."""
  kw = dict(long_active=False, enabled=False, accel=0., long_state=LongCtrlState.off, available=False,
            cruise_engaged=True, cancel=True)
  kw.update(over)
  return kw


def drive(cc, cs, frames, **kw) -> set[int]:
  sent = []
  for _ in range(frames):
    sent.extend(step(cc, cs, **kw)[1])
  return addrs(sent)


def cancel_frames(cc, cs, **over) -> set[int]:
  """Everything sent through the settle wait and the first cancel-cadence slot after it."""
  return drive(cc, cs, CANCEL_SETTLE_FRAMES + 10, **cancel_kwargs(**over))


class TestCancel:
  """controlsd raises cruiseControl.cancel whenever cruiseState.enabled has no matching
  CC.enabled (mazda reports pcmCruise in both modes). Stock MRCC owns the engagement under the
  radar race too, so the cancel is the same press."""

  def test_cancel_sent_under_the_radar_race(self, cc, cs):
    assert CRZ_BTNS in cancel_frames(cc, cs)

  def test_cancel_sent_under_stock_longitudinal(self, stock_cc, stock_cs):
    assert CRZ_BTNS in cancel_frames(stock_cc, stock_cs)

  def test_no_cancel_while_the_cruise_brake_is_on(self, cc, cs):
    # a fault or lockout mid-stop: the radar's command keeps the car braking until the brake is done,
    # then the cancel goes (route 000001a8 t=416.4: the radar's own command was still +0.5 there)
    assert CRZ_BTNS not in cancel_frames(cc, cs, friction_braking=True)
    assert CRZ_BTNS in cancel_frames(cc, cs, friction_braking=False)

  def test_stock_longitudinal_cancels_through_the_brake(self, stock_cc, stock_cs):
    # stock MRCC is the car's own longitudinal: openpilot cancels it as before
    assert CRZ_BTNS in cancel_frames(stock_cc, stock_cs, friction_braking=True)

  def test_radar_teardown_cancels_through_the_brake(self, teardown_cc, teardown_cs):
    # no live radar to take the car back: the teardown's cancel is unchanged
    teardown_cs.radar_was_silenced = True
    assert CRZ_BTNS in cancel_frames(teardown_cc, teardown_cs, friction_braking=True)


class TestCancelSettle:
  """The car answers its own cancels 60 to 90 ms after openpilot disengages on them (brake, the
  wheel CANCEL through MADS), and a CANCEL of ours landing with cruise already off is the stock
  main-off. The first press waits for the request to hold CANCEL_SETTLE_T; a request the car
  answers inside that never produces a press. See mazda-longitudinal.md, The driver's own CANCEL."""

  def test_first_press_waits_out_the_settle(self, stock_cc, stock_cs):
    assert CRZ_BTNS not in drive(stock_cc, stock_cs, CANCEL_SETTLE_FRAMES, **cancel_kwargs())
    assert CRZ_BTNS in drive(stock_cc, stock_cs, 10, **cancel_kwargs())

  def test_request_the_car_answers_never_presses(self, stock_cc, stock_cs):
    # the wheel-cancel shape: the request lasts 6 to 10 frames, then cruise reports off
    assert CRZ_BTNS not in drive(stock_cc, stock_cs, 10, **cancel_kwargs())
    assert CRZ_BTNS not in drive(stock_cc, stock_cs, CANCEL_SETTLE_FRAMES, **cancel_kwargs(cancel=False, cruise_engaged=False))

  def test_request_dropping_restarts_the_wait(self, stock_cc, stock_cs):
    drive(stock_cc, stock_cs, CANCEL_SETTLE_FRAMES - 1, **cancel_kwargs())
    drive(stock_cc, stock_cs, 1, **cancel_kwargs(cancel=False, cruise_engaged=False))
    assert CRZ_BTNS not in drive(stock_cc, stock_cs, CANCEL_SETTLE_FRAMES, **cancel_kwargs())
