"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

openpilot's accel request to the panda's race slot, driven through the real
CarController.update_longitudinal: the request's rate and bus, when it is sent at all, the
takeover from the radar's command, the radar's standstill hold, and the command shaping.
"""
import numpy as np
import pytest

from opendbc.car import DT_CTRL
from opendbc.car.mazda import mazdacan
from opendbc.car.mazda.tests.conftest import (CRZ_BTNS, CRZ_CTRL, CRZ_INFO, LongCtrlState, accel_cmd_raw, addrs, frame, frames,
                                              parse_frame, step, step_long)
from opendbc.car.mazda.longitudinal import AccelShaper, StandstillHold
from opendbc.car.mazda.values import CarControllerParams
from opendbc.sunnypilot.car.stock_ecu import StockEcuState

OFF = LongCtrlState.off


def seconds(t):
  return int(t / DT_CTRL)


def test_request_is_bus_0_crz_info_at_50hz(cc, cs):
  """One CRZ_INFO per two control frames on the main bus, nothing else of the old takeover: no
  CRZ_CTRL, no tracks, no UDS, nothing on the camera bus (the camera keeps the radar's frames)."""
  sent = []
  for _ in range(100):
    sends = step_long(cc, cs, accel=0.5, cruise_engaged=True, v_ego=10.)
    sent.extend(sends)
  assert len(frames(sent, CRZ_INFO, 0)) == 50
  assert set(addrs(sent)) == {CRZ_INFO}
  assert all(b == 0 for _, _, b in sent)


@pytest.mark.parametrize("lead_visible", [False, True])
def test_the_dash_lead_stays_the_radars(cc, cs, lead_visible):
  """No CRZ_CTRL of ours under the race, engaged or not: a second sender makes the dash lead blink."""
  for engaged in (True, False):
    for _ in range(seconds(1.5)):
      sends = step_long(cc, cs, lead_visible=lead_visible, long_active=engaged, cruise_engaged=True, v_ego=10.)
      assert not frames(sends, CRZ_CTRL)


def test_request_carries_the_shaped_command(cc, cs):
  for _ in range(seconds(2.0)):
    sends = step_long(cc, cs, accel=-1.0, cruise_engaged=True, v_ego=10.)
    dat = frame(sends, CRZ_INFO)
    if dat is not None:
      assert accel_cmd_raw(sends) == round(cc.accel_last * 1024)
      assert mazdacan.crz_info_checksum(dat) == dat[7]
      assert parse_frame(CRZ_INFO, dat)["ACC_ACTIVE"] == 1
  assert cc.accel_last == pytest.approx(-1.0, abs=1e-6)


@pytest.mark.parametrize("kwargs", [
  dict(radar_acc_active=False),                                     # the radar is not controlling: nothing to race
  dict(long_active=False, enabled=False, long_state=OFF),           # openpilot disengaged
], ids=["radar_idle", "disengaged"])
def test_no_request_unless_racing(cc, cs, kwargs):
  """The panda drops a request older than three radar frames, so not sending is how the radar's
  own command comes back."""
  for _ in range(20):
    sends = step_long(cc, cs, accel=0.5, cruise_engaged=True, **kwargs)
    assert frame(sends, CRZ_INFO) is None


# ---- before the panda has measured the PCM's read (CarControlSP.raceReadNeeded)

def read_requests(cc, cs, n, **kwargs):
  sent = []
  for _ in range(n):
    sent.extend(step_long(cc, cs, read_needed=True, **kwargs))
  return [parse_frame(CRZ_INFO, dat) for dat in frames(sent, CRZ_INFO)]


def test_read_requests_go_out_stopped_with_the_cruise_off(cc, cs):
  """50 Hz, ACC_ACTIVE clear (the panda takes them as no command), a deceleration that moves every frame."""
  reqs = read_requests(cc, cs, 200, long_active=False, enabled=False, long_state=OFF, radar_acc_active=False, standstill=True)
  assert len(reqs) == 100
  assert all(r["ACC_ACTIVE"] == 0 for r in reqs)
  accels = [r["ACCEL_CMD"] for r in reqs]
  assert CarControllerParams.RACE_READ_ACCEL_MIN - 0.01 <= min(accels) and max(accels) <= CarControllerParams.RACE_READ_ACCEL_MAX + 0.01
  assert max(accels) < 0
  steps = np.abs(np.diff(accels))
  assert steps.min() > 2 / 31.75 and steps.max() < 0.1
  assert [r["COUNTER"] for r in reqs[:17]] == [i % 16 for i in range(17)]


@pytest.mark.parametrize("kwargs", [
  dict(radar_acc_active=False, standstill=False, v_ego=3.),         # rolling
  dict(radar_acc_active=True, standstill=True),                     # the radar's cruise on: its frames are commands
], ids=["moving", "cruise_on"])
def test_no_read_request_otherwise(cc, cs, kwargs):
  assert read_requests(cc, cs, 40, long_active=False, enabled=False, long_state=OFF, **kwargs) == []


def test_no_read_request_once_measured(cc, cs):
  for _ in range(40):
    sends = step_long(cc, cs, long_active=False, enabled=False, long_state=OFF, radar_acc_active=False, standstill=True)
    assert frame(sends, CRZ_INFO) is None
  assert cc.stock_ecu_state == StockEcuState.NOT_NEEDED


def test_the_radar_keeps_the_car_until_the_read_is_measured(cc, cs):
  """Engaged on the radar's cruise with the read unmeasured: no accel request, so the panda races nothing."""
  assert read_requests(cc, cs, 40, accel=0.5, cruise_engaged=True, v_ego=10.) == []
  assert cc.stock_ecu_state == StockEcuState.STOCK_CRUISE_ON
  # measured: the race starts
  sent = []
  for _ in range(4):
    sent.extend(step_long(cc, cs, accel=0.5, cruise_engaged=True, v_ego=10.))
  assert parse_frame(CRZ_INFO, frames(sent, CRZ_INFO)[-1])["ACC_ACTIVE"] == 1
  assert cc.stock_ecu_state == StockEcuState.NOT_NEEDED


def test_the_radar_keeps_the_car_once_the_race_is_off(cc, cs):
  """A car taken off the race mid-drive (CarControlSP.raceOff, which card sends with the read requests cleared): no
  accel request while engaged, none at a stop, and longitudinal reported as handed back to the car's cruise."""
  for _ in range(40):
    sends = step_long(cc, cs, race_off=True, accel=0.5, cruise_engaged=True, v_ego=10.)
    assert frame(sends, CRZ_INFO) is None
  for _ in range(40):
    sends = step_long(cc, cs, race_off=True, long_active=False, enabled=False, long_state=OFF,
                      radar_acc_active=False, standstill=True)
    assert frame(sends, CRZ_INFO) is None
  assert cc.stock_ecu_state == StockEcuState.HANDED_BACK


def test_a_car_with_an_earlier_drives_read_measures_without_waiting(cc, cs):
  """raceReadMeasure alone: the requests go out at a stop with the cruise off, and nothing is held back."""
  off = dict(long_active=False, enabled=False, long_state=OFF, radar_acc_active=False)
  sent = []
  for _ in range(40):
    sent.extend(step_long(cc, cs, read_measure=True, standstill=True, **off))
  assert len(frames(sent, CRZ_INFO)) == 20
  assert all(parse_frame(CRZ_INFO, dat)["ACC_ACTIVE"] == 0 for dat in frames(sent, CRZ_INFO))
  assert cc.stock_ecu_state == StockEcuState.NOT_NEEDED
  # engaged: the race, as on any drive
  sent = []
  for _ in range(4):
    sent.extend(step_long(cc, cs, read_measure=True, accel=0.5, cruise_engaged=True, v_ego=10.))
  assert parse_frame(CRZ_INFO, frames(sent, CRZ_INFO)[-1])["ACC_ACTIVE"] == 1


def test_the_wait_silences_nothing(cc, teardown_cc):
  """Card hands back only a silenced ECU (stock_ecu.py): the race's wait is not one, the teardown's states are."""
  assert not cc.stock_ecu_silenced
  assert teardown_cc.stock_ecu_silenced


def test_the_driver_is_told_to_stay_stopped_while_it_measures(cc, cs):
  off = dict(long_active=False, enabled=False, long_state=OFF, radar_acc_active=False)
  read_requests(cc, cs, 2, standstill=True, **off)
  assert cc.stock_ecu_state == StockEcuState.STARTING
  read_requests(cc, cs, 2, standstill=False, v_ego=5., **off)
  assert cc.stock_ecu_state == StockEcuState.PARK_TO_TAKE_OVER


def test_takeover_starts_from_the_radars_command(cc, cs):
  """Before the race the PCM runs on the radar's command; the first request is slewed from it, not
  from zero, so the handover is invisible."""
  for _ in range(10):
    step_long(cc, cs, long_active=False, enabled=False, long_state=OFF, radar_accel=-1.5, cruise_engaged=True)
  assert cc.accel_last == pytest.approx(-1.5)
  step_long(cc, cs, accel=1.0, radar_accel=-1.5, cruise_engaged=True, v_ego=10.)
  assert cc.accel_last == pytest.approx(-1.5 + CarControllerParams.ACCEL_WINDUP_LIMIT, abs=1e-6)


def test_gas_override_keeps_the_plan(cc, cs):
  """Through the driver's gas the request is the plan's, as stock MRCC keeps its own in: the PCM
  lets the pedal win, and the radar's command never gets the PCM for the press."""
  for _ in range(100):
    step_long(cc, cs, accel=-2.0, cruise_engaged=True, v_ego=10.)
  sent = []
  for _ in range(100):
    sent.extend(step_long(cc, cs, long_active=False, enabled=True, long_state=OFF, gas=True, accel=0., plan_accel=-0.5,
                          radar_accel=-0.8, cruise_engaged=True, v_ego=10.))
  assert len(frames(sent, CRZ_INFO)) == 50
  assert cc.accel_last == pytest.approx(-0.5)
  assert all(stop_bits(d) == (0, 0, 0) for d in frames(sent, CRZ_INFO))
  # the gas ends: openpilot's own request picks up from the plan's, not the radar's
  step_long(cc, cs, accel=-0.5, radar_accel=-0.8, cruise_engaged=True, v_ego=10.)
  assert cc.accel_last == pytest.approx(-0.5)


@pytest.mark.parametrize("plan, radar, expected", [(-2.0, -0.3, -0.3), (-2.0, 0.5, 0.), (0.5, -1.0, 0.5)])
def test_gas_override_brakes_no_harder_than_the_radar(cc, cs, plan, radar, expected):
  """As the panda enforces (mazda_race.h): stock's braking envelope through a press."""
  for _ in range(300):
    step_long(cc, cs, long_active=False, enabled=True, long_state=OFF, gas=True, plan_accel=plan, radar_accel=radar,
              cruise_engaged=True, v_ego=10.)
  assert cc.accel_last == pytest.approx(expected)


def test_radar_hold_keeps_the_radars_command(cc, cs):
  """While the radar holds the car at a stop the panda keeps the radar's command, so the shaper
  follows it; the request still flows, so the race does not drop and pick up again around the hold."""
  sent = []
  for _ in range(20):
    sent.extend(step_long(cc, cs, accel=0.5, radar_hold=True, radar_accel=-1.0, standstill=True, cruise_engaged=True))
    assert cc.accel_last == pytest.approx(-1.0)
  assert len(frames(sent, CRZ_INFO)) == 10


STOPPING = LongCtrlState.stopping


def stop_bits(dat):
  sig = parse_frame(CRZ_INFO, dat)
  return int(sig["STOPPING"]), int(sig["STOPPING_2"]), int(sig["RESUME_UNLATCHING"])


def stop(cc, cs, t, **kwargs):
  """openpilot holding its own stop for t seconds; returns the requests sent."""
  sent = []
  for _ in range(seconds(t)):
    sent.extend(frames(step_long(cc, cs, accel=-1.0, long_state=STOPPING, standstill=True, cruise_engaged=True, **kwargs), CRZ_INFO))
  return sent


def test_own_stop_asks_the_body_to_hold(cc, cs):
  """The radar sets STOPPING only at a stop it planned. At openpilot's own the request carries the
  bits, or the body gives the stop up about 2.7 s in (route 00000189 t+72 and t+779)."""
  moving = frames(step_long(cc, cs, accel=-1.0, cruise_engaged=True, v_ego=3.), CRZ_INFO)
  assert stop_bits(moving[0]) == (0, 0, 0)
  for dat in stop(cc, cs, 5.0)[1:]:
    assert stop_bits(dat) == (1, 1, 0)
  # the plan's own hold value under the bits, as stock holds raw -1024
  assert cc.accel_last == pytest.approx(-1.0, abs=1e-6)


def test_own_stop_relaxes_once_the_body_holds(cc, cs):
  stop(cc, cs, 3.0)
  held = stop(cc, cs, 1.0, body_hold=True)
  for dat in held[1:]:
    assert stop_bits(dat) == (0, 0, 0)
  assert accel_cmd_raw([(CRZ_INFO, held[-1], 0)]) == -1


def test_own_latched_hold_releases_on_one_pulse(cc, cs):
  stop(cc, cs, 3.0)
  stop(cc, cs, 1.0, body_hold=True)
  sent = []
  for _ in range(seconds(1.0)):
    sent.extend(frames(step_long(cc, cs, accel=0.8, standstill=True, body_hold=True, cruise_engaged=True), CRZ_INFO))
  bits = [stop_bits(d) for d in sent]
  pulse = [b for b in bits if b[2]]
  # 0.18 s of RESUME_UNLATCHING at 50 Hz, never together with STOPPING, and the command stays
  # under stock's pulse ceiling while the body still holds
  assert 8 <= len(pulse) <= 10 and all(b[:2] == (0, 0) for b in pulse)
  assert all(accel_cmd_raw([(CRZ_INFO, d, 0)]) <= 250 for d in sent)


def test_still_stopped_launch_climbs_at_stocks_release_ramp(cc, cs):
  """Stock lets a stop go at +25 raw a frame (1.22 m/s3) the whole way to motion. The breakaway
  climbed at 2.5 and reached its 1.45 ceiling the moment the car moved, 0.5 over stock's command at
  motion; motion came 0.76 to 0.82 s after the DSC let go whatever the ramp (routes 000001ad-b1).
  Race only: teardown keeps its 2.5 climb, which its golden transmit pins."""
  assert cc.accel_shaper.race
  stop(cc, cs, 3.0)
  cmds = []
  for _ in range(seconds(3.0)):
    step_long(cc, cs, accel=0.8, standstill=True, cruise_engaged=True)
    cmds.append(cc.accel_last)
  # from stock's one-frame relax on
  relaxed = cmds.index(pytest.approx(CarControllerParams.ACCEL_RELEASE_BAND, abs=1e-6))
  climb = np.diff(cmds[relaxed:])
  assert climb.max() <= CarControllerParams.ACCEL_RELEASE_RAMP * DT_CTRL + 1e-9
  # it still gets there: the full breakaway ceiling while the car has not moved
  assert cmds[-1] == pytest.approx(CarControllerParams.ACCEL_BREAKAWAY_MAX, abs=1e-6)


def test_radar_hold_takes_the_bits_back(cc, cs):
  stop(cc, cs, 1.0)
  for dat in stop(cc, cs, 1.0, radar_hold=True, radar_accel=-1.0):
    assert stop_bits(dat) == (0, 0, 0)
  assert not cc.standstill_hold.holding


def test_gas_at_a_held_stop_releases_the_hold(cc, cs):
  stop(cc, cs, 3.0)
  sent = []
  for _ in range(4):
    sent.extend(step_long(cc, cs, long_active=False, enabled=True, long_state=OFF, gas=True, plan_accel=0.5,
                          standstill=True, cruise_engaged=True))
  assert frames(sent, CRZ_INFO) and all(stop_bits(d) == (0, 0, 0) for d in frames(sent, CRZ_INFO))
  assert not cc.standstill_hold.holding


def test_resume_presses_res_under_the_race(cc, cs):
  """The radar owns the standstill hold, so the plan's go is a RES press as on stock long."""
  sent = []
  for _ in range(10):
    _, sends = step(cc, cs, resume=True, cruise_engaged=True, standstill=True, radar_hold=True)
    sent.extend(sends)
  presses = [parse_frame(CRZ_BTNS, d) for d in frames(sent, CRZ_BTNS)]
  assert presses and all(p["RES"] == 1 for p in presses)


def test_command_slew_is_rate_limited(cc, cs):
  """The plan can step; the wire should not. Windup is limited tightly because dumping the
  brake in one frame is what the driver feels, winddown loosely so braking is never delayed."""
  for _ in range(200):
    step_long(cc, cs, accel=-2.0, cruise_engaged=True, v_ego=10.)
  assert cc.accel_last == pytest.approx(-2.0, rel=1e-6, abs=1e-12)

  # plan jumps straight to +1.0: the command must ramp, not step; brake release at the windup
  # limit, then the positive part at the town build rate
  prev = cc.accel_last
  for _ in range(5):
    step_long(cc, cs, accel=1.0, cruise_engaged=True, v_ego=10.)
    assert cc.accel_last - prev == pytest.approx(CarControllerParams.ACCEL_WINDUP_LIMIT, abs=1e-6)
    prev = cc.accel_last
  while cc.accel_last <= 0.:
    step_long(cc, cs, accel=1.0, cruise_engaged=True, v_ego=10.)
  prev = cc.accel_last
  for _ in range(5):
    step_long(cc, cs, accel=1.0, cruise_engaged=True, v_ego=10.)
    assert cc.accel_last - prev == pytest.approx(CarControllerParams.ACCEL_BUILD_V[0] * DT_CTRL, abs=1e-6)
    prev = cc.accel_last

  # and the other way, at the looser winddown limit
  for _ in range(200):
    step_long(cc, cs, accel=1.0, cruise_engaged=True, v_ego=10.)
  prev = cc.accel_last
  for _ in range(5):
    step_long(cc, cs, accel=-3.0, cruise_engaged=True, v_ego=10.)
    assert cc.accel_last - prev == pytest.approx(CarControllerParams.ACCEL_WINDDOWN_LIMIT, abs=1e-6)
    prev = cc.accel_last


def test_build_rate_by_speed(cc, cs):
  """In town the positive command builds at 3.0 m/s3, inside the 3-4 m/s3 other ports send. From
  16 m/s it follows stock MRCC (0.59 m/s3 once rolling, +12 raw per 50 Hz frame, 99.3% of rising stock
  frames across 158 routes) to hold the gear. The build rate governs the positive region only; brake
  release below zero keeps the windup limit."""
  town = CarControllerParams.ACCEL_BUILD_V[0]
  for v_ego, jerk in ((0., town), (6., town), (12., town), (14., (town + 0.8) / 2), (16., 0.8), (18., 0.7), (20., 0.6),
                      (30., 0.6)):
    cc.accel_last = 0.
    step_long(cc, cs, accel=2.0, cruise_engaged=True, v_ego=v_ego)
    assert cc.accel_last == pytest.approx(jerk * DT_CTRL, abs=1e-6), f"v_ego={v_ego}"
  cc.accel_last = -1.0
  step_long(cc, cs, accel=0., cruise_engaged=True, v_ego=20.)
  assert cc.accel_last == pytest.approx(-1.0 + CarControllerParams.ACCEL_WINDUP_LIMIT, abs=1e-6)


def test_throttle_lift_follows_stock_but_braking_does_not_wait(cc, cs):
  """Stock lifts the throttle at no more than 2.0 m/s3 (99.98% of falling positive frames). A plan
  easing off toward zero follows that; a plan asking for brake drops at the winddown limit."""
  for _ in range(seconds(3.0)):
    step_long(cc, cs, accel=1.0, cruise_engaged=True, v_ego=10.)
  assert cc.accel_last == pytest.approx(1.0, abs=1e-6)
  prev = cc.accel_last
  for _ in range(5):
    step_long(cc, cs, accel=0., cruise_engaged=True, v_ego=10.)
    assert cc.accel_last - prev == pytest.approx(CarControllerParams.ACCEL_LIFT_LIMIT * DT_CTRL, abs=1e-6)
    prev = cc.accel_last
  step_long(cc, cs, accel=-1.0, cruise_engaged=True, v_ego=10.)
  assert cc.accel_last - prev == pytest.approx(CarControllerParams.ACCEL_WINDDOWN_LIMIT, abs=1e-6)


def release_top(v_ego):
  return float(np.interp(v_ego, CarControllerParams.ACCEL_BRAKE_RELEASE_BP, CarControllerParams.ACCEL_BRAKE_RELEASE_V))


def test_brake_release_walks_the_command_up_until_the_dsc_lets_go(cc, cs):
  """With the DSC braking the PCM holds the engine at fuel cut until the DSC lets go: 132 times in 113 engaged
  minutes the plan sat at zero or above while the car still coasted down, half of them for over 0.37 s and a
  tenth for over 1.45 s. The command climbs past the plan until the DSC answers, then drops back to the plan in
  one frame, because the PCM gives the engine its torque back the frame the DSC's report falls."""
  ramp = CarControllerParams.ACCEL_BRAKE_RELEASE_RAMP * DT_CTRL
  cc.accel_last = 0.02
  prev = cc.accel_last
  for _ in range(seconds(0.1)):
    step_long(cc, cs, accel=0.02, cruise_engaged=True, v_ego=15., friction_braking=True)
    assert cc.accel_last - prev == pytest.approx(ramp, abs=1e-6)
    prev = cc.accel_last
  step_long(cc, cs, accel=0.02, cruise_engaged=True, v_ego=15.)
  assert cc.accel_last == pytest.approx(0.02, abs=1e-6)


@pytest.mark.parametrize("v_ego, top", [(3., 0.45), (7., 0.45), (8.5, 0.40), (10., 0.35), (15., 0.27), (20., 0.23),
                                        (30., 0.23)])
def test_brake_release_stops_at_the_dscs_release_point(cc, cs, v_ego, top):
  """The p90 of the command the DSC let go at, by speed. The command holds there for as long as the DSC still
  brakes, within the bound."""
  cc.accel_last = 0.
  for _ in range(seconds(0.6)):
    step_long(cc, cs, accel=0., cruise_engaged=True, v_ego=v_ego, friction_braking=True)
  assert cc.accel_last == pytest.approx(top, abs=1e-6)


def test_brake_release_hands_back_to_a_rising_plan_where_it_would_be(cc, cs):
  """The plan's own shaping runs underneath the release, so the frame the DSC lets go the command is where it
  would have been without the release, not at the release's level and not back at the start."""
  # at 20 m/s the plan builds at stock's 0.6 m/s3, slower than the release's 1.5
  cc.accel_last = 0.
  n = seconds(0.15)
  for _ in range(n):
    step_long(cc, cs, accel=1.0, cruise_engaged=True, v_ego=20., friction_braking=True)
  assert cc.accel_last == pytest.approx(n * CarControllerParams.ACCEL_BRAKE_RELEASE_RAMP * DT_CTRL, abs=1e-6)
  step_long(cc, cs, accel=1.0, cruise_engaged=True, v_ego=20.)
  build = CarControllerParams.ACCEL_BUILD_V[-1] * DT_CTRL
  assert cc.accel_last == pytest.approx((n + 1) * build, abs=1e-6)


def test_brake_release_hands_back_to_braking_at_once(cc, cs):
  # the plan asking to brake again while the release is up: straight down, not at the winddown limit from +0.25
  cc.accel_last = 0.
  for _ in range(seconds(0.3)):
    step_long(cc, cs, accel=0., cruise_engaged=True, v_ego=15., friction_braking=True)
  step_long(cc, cs, accel=-0.05, cruise_engaged=True, v_ego=15., friction_braking=True)
  assert cc.accel_last == pytest.approx(-0.05, abs=1e-6)


def test_brake_release_is_bounded_and_gives_up(cc, cs):
  cc.accel_last = 0.
  peak = 0.
  for _ in range(seconds(CarControllerParams.ACCEL_BRAKE_RELEASE_T_RACE)):
    step_long(cc, cs, accel=0., cruise_engaged=True, v_ego=15., friction_braking=True)
    peak = max(peak, cc.accel_last)
    assert cc.accel_last > 0.
  assert peak == pytest.approx(release_top(15.), abs=1e-6)
  # a DSC that keeps braking is not leaned on: back to the plan at once, and no second try in this episode
  step_long(cc, cs, accel=0., cruise_engaged=True, v_ego=15., friction_braking=True)
  assert cc.accel_last == pytest.approx(0., abs=1e-6)
  for _ in range(seconds(1.0)):
    step_long(cc, cs, accel=0., cruise_engaged=True, v_ego=15., friction_braking=True)
  assert cc.accel_last == pytest.approx(0., abs=1e-6)
  # the next braking episode gets its own attempt
  step_long(cc, cs, accel=-0.5, cruise_engaged=True, v_ego=15., friction_braking=True)
  cc.accel_last = 0.
  step_long(cc, cs, accel=0., cruise_engaged=True, v_ego=15., friction_braking=True)
  assert cc.accel_last > 0.


def test_teardown_keeps_its_brake_release():
  """The radar teardown keeps the release it drove with: up to +0.45 at any speed, back down at the lift rate."""
  shaper, sm = AccelShaper(race=False), StandstillHold()

  def step(accel, friction_braking=True):
    return shaper.update(True, 0., accel, sm, False, False, 15., friction_braking=friction_braking)

  accel, peak = 0., 0.
  for _ in range(seconds(0.5)):
    accel = step(accel)
    peak = max(peak, accel)
  assert peak == pytest.approx(CarControllerParams.ACCEL_BRAKE_RELEASE_MAX, abs=1e-6)
  after = step(accel, friction_braking=False)
  assert after == pytest.approx(accel + CarControllerParams.ACCEL_LIFT_LIMIT * DT_CTRL, abs=1e-6)
  # and gives up after its own 0.75 s
  shaper = AccelShaper(race=False)
  for _ in range(seconds(CarControllerParams.ACCEL_BRAKE_RELEASE_T)):
    accel = step(accel)
  assert accel == pytest.approx(CarControllerParams.ACCEL_BRAKE_RELEASE_MAX, abs=1e-6)
  accel = step(accel)
  assert accel < CarControllerParams.ACCEL_BRAKE_RELEASE_MAX


@pytest.mark.parametrize("kwargs", [
  dict(accel=-0.1, v_ego=15.),                   # the plan still wants to slow: the hysteresis is the PCM's to keep
  dict(accel=0.2, v_ego=0., standstill=True),    # a stopped car's release is the radar's
])
def test_brake_release_leaves_braking_and_standstill_alone(cc, cs, kwargs):
  cc.accel_last = min(kwargs["accel"], 0.)
  for _ in range(seconds(0.3)):
    step_long(cc, cs, cruise_engaged=True, friction_braking=True, **kwargs)
    assert cc.accel_last <= max(kwargs["accel"], 0.) + 1e-6


def test_brake_release_never_lowers_a_plan_already_past_it(cc, cs):
  cc.accel_last = 1.0
  step_long(cc, cs, accel=1.0, cruise_engaged=True, v_ego=8., friction_braking=True)
  assert cc.accel_last == pytest.approx(1.0, abs=1e-6)


def test_ceiling_by_speed(cc, cs):
  """In town the wire may ask for the panda's 2.0; from 14 m/s never more than stock's own
  accelerating command at that speed."""
  top = CarControllerParams.ACCEL_MAX
  for v_ego, ceiling in ((4., top), (11., top), (12.5, (top + 0.95) / 2), (14., 0.95), (25., 0.65), (35., 0.65)):
    cc.accel_last = 2.0
    for _ in range(seconds(1.0)):  # settles through the lift limit
      step_long(cc, cs, accel=2.0, cruise_engaged=True, v_ego=v_ego)
    assert cc.accel_last == pytest.approx(ceiling, abs=1e-6), f"v_ego={v_ego}"
  # the ceiling shapes the plan; a plan under it passes through
  cc.accel_last = 0.5
  step_long(cc, cs, accel=0.5, cruise_engaged=True, v_ego=14.)
  assert cc.accel_last == pytest.approx(0.5, abs=1e-6)


def tap(cc, cs, t=0.6):
  """The driver's gas at a stop openpilot holds, then off it."""
  stop(cc, cs, 2.0)
  for _ in range(seconds(t)):
    step_long(cc, cs, long_active=False, enabled=True, long_state=OFF, gas=True, plan_accel=0., radar_accel=0.9,
              standstill=True, cruise_engaged=True)


def test_stop_after_a_gas_tap_is_asked_for_at_once(cc, cs):
  """The press released the brake and the DSC takes nothing above about -0.4: long control's stopping ramp from
  zero left the car creeping on idle (route 00000207 t+276.6)."""
  tap(cc, cs)
  sent = []
  for accel in (-0.04, -0.08, -0.12, -0.16, -0.2, -0.24, -0.28, -0.32, -0.36, -0.4, -0.44, -0.48):
    sent.extend(frames(step_long(cc, cs, accel=accel, long_state=STOPPING, standstill=True, cruise_engaged=True), CRZ_INFO))
  assert cc.accel_last == pytest.approx(-1.0)
  # brake first: the request carries the panda's marker, STOPPING_2 without STOPPING
  assert all(stop_bits(dat) == (0, 1, 0) for dat in sent)


def test_gas_tap_stop_outlasts_the_stopping_state_and_the_radars_restart(cc, cs):
  """Rolling past 0.3 m/s put long control back on the plan's -0.1, and the radar's own stop then started over
  from -0.24 (route 00000207 t+276.9, t+277.2). The request stays at the stop command, with the stop bits the
  panda needs to take it under the radar's hold."""
  tap(cc, cs)
  step_long(cc, cs, accel=-0.08, long_state=STOPPING, standstill=True, cruise_engaged=True)
  for _ in range(seconds(0.3)):
    step_long(cc, cs, accel=-0.1, v_ego=0.6, cruise_engaged=True)
  assert cc.accel_last == pytest.approx(-1.0)
  sent = []
  for _ in range(seconds(1.0)):
    sent.extend(frames(step_long(cc, cs, accel=-0.1, v_ego=0.9, radar_hold=True, radar_accel=-0.24, cruise_engaged=True), CRZ_INFO))
  assert cc.accel_last == pytest.approx(-1.0)
  assert all(stop_bits(dat) == (0, 1, 0) for dat in sent)
  assert all(accel_cmd_raw([(CRZ_INFO, dat, 0)]) == -1024 for dat in sent)


def rolling_tap_stop(cc, cs, t, **kwargs):
  tap(cc, cs)
  step_long(cc, cs, accel=-0.08, long_state=STOPPING, standstill=True, cruise_engaged=True)
  sent = []
  for _ in range(seconds(t)):
    sent.extend(frames(step_long(cc, cs, accel=-0.1, cruise_engaged=True, **kwargs), CRZ_INFO))
  return sent


def test_gas_tap_stop_adds_the_stop_bits_once_the_dsc_brakes_a_crawl(cc, cs):
  """Under STOPPING the DSC took 0.6 to 2.6 s to start on a rolling car and 0.35 s without (routes 185 on), so the
  bits wait for it, and for stock's speed for them."""
  assert all(stop_bits(d) == (0, 1, 0) for d in rolling_tap_stop(cc, cs, 0.3, v_ego=0.7, friction_braking=True))
  sent = frames(step_long(cc, cs, accel=-0.1, v_ego=0.7, friction_braking=True, cruise_engaged=True), CRZ_INFO)
  for _ in range(seconds(0.3)):
    sent = frames(step_long(cc, cs, accel=-0.1, v_ego=0.4, friction_braking=True, cruise_engaged=True), CRZ_INFO) or sent
  assert stop_bits(sent[-1]) == (1, 1, 0)
  assert cc.accel_last == pytest.approx(-1.0)


@pytest.mark.parametrize("radar_hold", [False, True])
def test_gas_tap_stop_brakes_first_only_so_long(cc, cs, radar_hold):
  sent = rolling_tap_stop(cc, cs, 3.0, v_ego=0.7, radar_hold=radar_hold, radar_accel=-0.3)
  assert all(stop_bits(d) == (0, 1, 0) for d in sent[:seconds(1.4) // 2])
  assert all(stop_bits(d) == (1, 1, 0) for d in sent[seconds(1.6) // 2:])
  assert cc.accel_last == pytest.approx(-1.0)


def test_gas_tap_stop_ends_once_the_brake_holds_the_car(cc, cs):
  tap(cc, cs)
  step_long(cc, cs, accel=-0.08, long_state=STOPPING, standstill=True, cruise_engaged=True)
  assert cc.gas_tap_stop.active
  step_long(cc, cs, accel=-0.3, long_state=STOPPING, standstill=True, friction_braking=True, cruise_engaged=True)
  assert not cc.gas_tap_stop.active
  # and the radar's hold is the radar's again
  for _ in range(seconds(0.5)):
    step_long(cc, cs, accel=-0.3, long_state=STOPPING, standstill=True, friction_braking=True, radar_hold=True, radar_accel=-0.5,
              cruise_engaged=True)
  assert cc.accel_last == pytest.approx(-0.5)


@pytest.mark.parametrize("after", [
  dict(accel=0.5, standstill=True),                       # the lead left: the plan launches
  dict(accel=0.1, v_ego=0.4),                             # the plan creeps up
  dict(accel=-0.3, v_ego=3.0),                            # driven off, a moving car's braking is the plan's
])
def test_no_gas_tap_stop_without_a_stop_to_take_back(cc, cs, after):
  tap(cc, cs)
  for _ in range(seconds(0.5)):
    step_long(cc, cs, cruise_engaged=True, **after)
    assert not cc.gas_tap_stop.active


def test_gas_tap_stop_gives_way_to_the_plan_and_the_driver(cc, cs):
  for ending in (dict(accel=0.3, v_ego=0.6), dict(accel=-0.1, v_ego=1.2),
                 dict(long_active=False, enabled=True, long_state=OFF, gas=True, plan_accel=0., v_ego=0.6)):
    tap(cc, cs)
    step_long(cc, cs, accel=-0.08, long_state=STOPPING, standstill=True, cruise_engaged=True)
    step_long(cc, cs, accel=-0.1, v_ego=0.6, cruise_engaged=True)
    assert cc.gas_tap_stop.active
    step_long(cc, cs, cruise_engaged=True, **ending)
    assert not cc.gas_tap_stop.active, ending


def test_a_stop_without_a_press_ramps_as_before(cc, cs):
  for accel in (-0.1, -0.2, -0.3):
    step_long(cc, cs, accel=accel, long_state=STOPPING, standstill=True, cruise_engaged=True)
    assert not cc.gas_tap_stop.active
  assert cc.accel_last == pytest.approx(-0.3, abs=0.05)
