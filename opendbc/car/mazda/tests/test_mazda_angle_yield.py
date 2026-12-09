"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The angle sender's driver yield (angle.DriverYield): the target is pulled toward THETA as the driver's torque opposes
the plan, and handed back after a hold.
"""
import numpy as np
import pytest

from opendbc.car.lateral import get_max_angle_delta_vm
from opendbc.car.mazda import angle
from opendbc.car.mazda.angle import DriverYield, Reason
from opendbc.car.mazda.tests.test_mazda_angle import Run
from opendbc.car.mazda.values import CarControllerParams

T0, T1 = angle.YIELD_BP
NS = 10_000_000   # one 100 Hz frame


def engaged(v=3.):
  r = Run(Reason.STEERING)
  for _ in range(angle.STANDBY_HOLD_FRAMES + 1):
    r.step(v=v, reason=Reason.NO_REQUEST)
  assert r.s.drive
  return r


class TestDriverYield:
  def test_band(self):
    for tq, share in ((0., 0.), (T0, 0.), ((T0 + T1) / 2, 0.5), (T1, 1.), (40., 1.)):
      y = DriverYield()
      # plan at 0, wheel at +10: the plan pulls toward negative; the driver opposes with positive torque
      assert y.update(0, -10., tq) == pytest.approx(share)

  def test_only_against_the_plan(self):
    y = DriverYield()
    assert y.update(0, -10., -30.) == 0.     # the driver steers the way the plan pulls: nothing to yield
    assert y.update(NS, 10., -30.) == 1.     # the plan pulls the other way: the same torque opposes it

  def test_no_direction_below_the_error_minimum(self):
    y = DriverYield()
    assert y.update(0, angle.YIELD_ERR_MIN_DEG * 0.9, -30.) == 0.
    assert y.update(NS, angle.YIELD_ERR_MIN_DEG, -30.) == 1.

  def test_hold_then_linear_release(self):
    y = DriverYield()
    y.update(0, -20., 30.)
    hold = round(angle.YIELD_HOLD_S * 100)
    shares = [y.update(k * NS, -20., 0.) for k in range(1, 200)]
    assert all(s == 1. for s in shares[:hold - 1])
    falling = [s for s in shares if 0. < s < 1.]
    assert len(falling) == pytest.approx(angle.YIELD_RELEASE_S * 100, abs=2)
    assert all(b <= a for a, b in zip(shares, shares[1:], strict=False)) and shares[-1] == 0.

  def test_attack_is_instant_and_refreshes_the_hold(self):
    y = DriverYield()
    assert y.update(0, -20., T0 + 3.) == pytest.approx(0.25)
    assert y.update(NS, -20., T1) == 1.
    k = 2
    for _ in range(round(angle.YIELD_HOLD_S * 100) + 20):
      y.update(k * NS, -20., T1)          # still asking for all of it: held, however long
      k += 1
    assert y.share == 1.

  def test_dropped_when_the_plan_reaches_the_wheel(self):
    y = DriverYield()
    y.update(0, -20., 30.)
    assert y.update(NS, -2., 0.) == 1.              # inside the hold
    assert y.update(2 * NS, 0.5, 0.) == 0.          # the plan passed the wheel the way the driver steered
    assert y.target(5., 4.5) == 5.

  def test_target_blend(self):
    y = DriverYield()
    y.update(0, -10., (T0 + T1) / 2)
    assert y.target(0., 10.) == pytest.approx(5.)

  def test_band_below_the_stock_exit(self):
    # the stock EPS leaves LKAS at 30 counts for 1.5 s, the cave's law latches out at 28: all of it is given up below both;
    # the bottom is where the angle path's steeringPressed starts counting
    assert T1 < 28. and T0 == CarControllerParams.ANGLE_PRESS_ON
    assert tuple(CarControllerParams.STEER_OVERRIDE_BP) == angle.YIELD_BP


class TestSenderYield:
  def test_hands_off_is_unchanged(self):
    # torsion noise below the band (hands off p99.9 13.5-15.5 counts in turns, eps_angle r8h section 1) moves nothing
    rng = np.random.default_rng(0)
    a, b = engaged(20.), engaged(20.)
    for k in range(600):
      desired, theta = 5. * np.sin(k / 50.), 5. * np.sin((k - 20) / 50.)
      tq = float(np.clip(rng.normal(0., 5.), -T0, T0))
      ta = a.step(desired=desired, wheel=theta, v=20., reason=Reason.STEERING, theta_deg=theta, torque=tq)
      tb = b.step(desired=desired, wheel=theta, v=20., reason=Reason.STEERING, theta_deg=theta)
      assert ta == tb
    assert a.s.driver_yield.yields == 0

  def test_follows_the_wheel_under_full_yield(self):
    v = 3.
    r = engaged(v)
    targets = [r.step(desired=0., wheel=60., v=v, reason=Reason.STEERING, theta_deg=60., torque=T1)[1] for _ in range(40)]
    # walked over at the rate cap (2.5 deg a frame), never in one frame, and then on THETA
    assert all(abs(b - a) <= 25 for a, b in zip([0] + targets, targets, strict=False))
    assert targets[-1] == 600 and not r.s.resyncing

  def test_partial_yield(self):
    v = 3.
    r = engaged(v)
    for _ in range(40):
      _, t = r.step(desired=0., wheel=60., v=v, reason=Reason.STEERING, theta_deg=60., torque=(T0 + T1) / 2)
    assert t == 300

  def test_release_hands_the_plan_back_smoothly(self):
    v = 3.
    r = engaged(v)
    for _ in range(40):
      _, last = r.step(desired=0., wheel=60., v=v, reason=Reason.STEERING, theta_deg=60., torque=T1)
    hold = round(angle.YIELD_HOLD_S * 100)
    targets = [r.step(desired=0., wheel=60., v=v, reason=Reason.STEERING, theta_deg=60.)[1] for _ in range(200)]
    assert all(t == last for t in targets[:hold - 1])     # held
    assert all(abs(b - a) <= 25 for a, b in zip([last] + targets, targets, strict=False))
    assert all(b <= a for a, b in zip(targets, targets[1:], strict=False))
    assert targets[-1] == 0

  def test_keeps_the_jerk_limit_at_speed(self):
    v = 30.
    r = engaged(v)
    step = get_max_angle_delta_vm(v, r.s.VM, angle.AngleLimits) * angle.DEG_TO_CAN + 1
    last = 0
    for _ in range(100):
      _, t = r.step(desired=0., wheel=4., v=v, reason=Reason.STEERING, theta_deg=4., torque=40.)
      assert abs(t - last) <= step
      last = t
    assert last == 40

  def test_authority_zero_target_unchanged(self):
    # under the EPS's law latch the target is THETA, with or without torque
    v = 3.
    a, b = engaged(v), engaged(v)
    for _ in range(60):
      ta = a.step(desired=0., wheel=60., v=v, reason=Reason.AUTHORITY_ZERO, theta_deg=60., torque=35.)
      tb = b.step(desired=0., wheel=60., v=v, reason=Reason.AUTHORITY_ZERO, theta_deg=60.)
      assert ta == tb and a.s.resyncing
    # the law lets go with the driver still on the wheel: the yield hands the plan back through its hold and release
    # instead of at the rate cap; with the hands gone (b) the plan takes over at once, as before
    _, ta = a.step(desired=0., wheel=60., v=v, reason=Reason.STEERING, theta_deg=60.)
    _, tb = b.step(desired=0., wheel=60., v=v, reason=Reason.STEERING, theta_deg=60.)
    assert ta == 600 and 600 - 25 <= tb < 600

  def test_aiding_torque_does_not_yield(self):
    # a driver steering the way the plan goes (a lane-change nudge after the plan has started): the plan, unchanged
    v = 20.
    a, b = engaged(v), engaged(v)
    for r in (a, b):
      for _ in range(round(angle.ENGAGE_FADE_S * 100) + 10):   # past the engage fade, whose plan starts at the wheel
        r.step(desired=10., wheel=5., v=v, reason=Reason.STEERING, theta_deg=5.)
    for _ in range(200):
      ta = a.step(desired=10., wheel=5., v=v, reason=Reason.STEERING, theta_deg=5., torque=25.)
      tb = b.step(desired=10., wheel=5., v=v, reason=Reason.STEERING, theta_deg=5.)
      assert ta == tb

  def test_no_tracking_trip_while_the_driver_holds_the_wheel(self):
    # the driver holds the wheel 30 deg off the plan before steeringPressed has latched: the target follows the wheel, so
    # the host tracking monitor (stuck output) has no error to count
    v = 8.
    r = engaged(v)
    for _ in range(round((angle.TRACK_HOLDOFF_S + angle.TRACK_TRIP_S) * 100) + 50):
      mode, _ = r.step(desired=0., wheel=30., v=v, reason=Reason.STEERING, theta_deg=30., torque=T1, u=0.)
      assert mode == angle.MODE_DRIVE
    assert r.s.track_trips == 0

  def test_reset_on_a_new_drive(self):
    v = 3.
    r = engaged(v)
    r.step(desired=0., wheel=60., v=v, reason=Reason.STEERING, theta_deg=60., torque=T1)
    assert r.s.driver_yield.share == 1.
    r.step(lat_active=False)
    for _ in range(angle.STANDBY_HOLD_FRAMES + 1):
      r.step(reason=Reason.NO_REQUEST)
    assert r.s.drive and r.s.driver_yield.share == 0.

  @pytest.mark.parametrize("sign", [1, -1])
  def test_lets_go_past_the_ceiling(self, sign):
    # a driver swerving the wheel past the lateral-accel ceiling against the plan (review finding 1): the yield's target
    # would be cut to the ceiling and the EPS would push the wheel back toward it, so DRIVE ends and STANDBY at the wheel
    # hands it over; with the wheel back inside the ceiling, DRIVE resumes from the wheel as usual
    v = 30.
    r = engaged(v)
    ceiling = r.s.max_angle(v)
    wheel = sign * (ceiling + 5.)
    out = [r.step(desired=0., wheel=wheel, v=v, reason=Reason.STEERING, theta_deg=wheel, torque=sign * T1) for _ in range(20)]
    assert out[0] == (angle.MODE_STANDBY, round(wheel * angle.DEG_TO_CAN)) and not r.s.drive
    assert all(o == (angle.MODE_STANDBY, round(wheel * angle.DEG_TO_CAN)) for o in out)
    assert r.s.cause == angle.Cause.NONE
    # the wheel back inside the ceiling: the usual STANDBY hold, then DRIVE from the wheel
    inside = sign * (ceiling - 5.)
    modes = [r.step(desired=0., wheel=inside, v=v, reason=Reason.NO_REQUEST, theta_deg=inside)[0]
             for _ in range(angle.STANDBY_HOLD_FRAMES + 1)]
    assert modes[-1] == angle.MODE_DRIVE

  def test_inside_the_ceiling_stays_in_drive(self):
    # a partial yield whose target the ceiling does not cut, and a hands-off plan past the ceiling: DRIVE, as before
    v = 30.
    r = engaged(v)
    ceiling = r.s.max_angle(v)
    for _ in range(40):
      mode, t = r.step(desired=0., wheel=ceiling + 5., v=v, reason=Reason.STEERING, theta_deg=ceiling + 5.,
                       torque=T0 + 0.25 * (T1 - T0))
      assert mode == angle.MODE_DRIVE
    assert abs(t / angle.DEG_TO_CAN - 0.25 * (ceiling + 5.)) < 0.2
    r = engaged(v)
    for _ in range(round(angle.ENGAGE_FADE_S * 100) + 50):
      mode, t = r.step(desired=ceiling + 5., wheel=ceiling, v=v, reason=Reason.STEERING, theta_deg=ceiling)
      assert mode == angle.MODE_DRIVE
    assert ceiling - 1. < t / angle.DEG_TO_CAN <= ceiling + 0.05   # on the 0.1 deg grid
