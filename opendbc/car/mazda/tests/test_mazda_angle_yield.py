"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The angle sender's driver yield (angle_legacy.DriverYield): the target is pulled toward THETA as the driver's torque opposes
the plan, and handed back after a hold.
"""
import numpy as np
import pytest

from opendbc.car.lateral import get_max_angle_delta_vm
from opendbc.car.mazda import angle
from opendbc.car.mazda import angle_legacy
from opendbc.car.mazda.angle import Reason
from opendbc.car.mazda.angle_legacy import DriverYield
from opendbc.car.mazda.tests.test_mazda_angle import Run
from opendbc.car.mazda.values import CarControllerParams, LKAS_LIMITS

T0, T1 = angle_legacy.YIELD_BP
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
    assert y.update(0, angle_legacy.YIELD_ERR_MIN_DEG * 0.9, -30.) == 0.
    assert y.update(NS, angle_legacy.YIELD_ERR_MIN_DEG, -30.) == 1.

  def test_hold_then_linear_release(self):
    y = DriverYield()
    y.update(0, -20., 30.)
    hold = round(angle_legacy.YIELD_HOLD_S * 100)
    shares = [y.update(k * NS, -20., 0.) for k in range(1, 200)]
    assert all(s == 1. for s in shares[:hold - 1])
    falling = [s for s in shares if 0. < s < 1.]
    assert len(falling) == pytest.approx(angle_legacy.YIELD_RELEASE_S * 100, abs=2)
    assert all(b <= a for a, b in zip(shares, shares[1:], strict=False)) and shares[-1] == 0.

  def test_attack_is_instant_and_refreshes_the_hold(self):
    y = DriverYield()
    assert y.update(0, -20., T0 + 3.) == pytest.approx(0.25)
    assert y.update(NS, -20., T1) == 1.
    k = 2
    for _ in range(round(angle_legacy.YIELD_HOLD_S * 100) + 20):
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
    # the bottom is where steeringPressed starts counting, on the angle path as on the torque path
    assert T1 < 28. and T0 == LKAS_LIMITS.STEER_THRESHOLD
    assert tuple(CarControllerParams.STEER_OVERRIDE_BP) == angle_legacy.YIELD_BP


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
    hold = round(angle_legacy.YIELD_HOLD_S * 100)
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

  @pytest.mark.usefixtures("no_plausibility")   # the scripted wheel stays put
  def test_aiding_torque_does_not_yield(self):
    # a driver steering the way the plan goes (a lane-change nudge after the plan has started): the plan, unchanged
    v = 20.
    a, b = engaged(v), engaged(v)
    for r in (a, b):
      for _ in range(round(angle_legacy.ENGAGE_FADE_S * 100) + 10):   # past the engage fade, whose plan starts at the wheel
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
    for _ in range(round((angle_legacy.TRACK_HOLDOFF_S + angle_legacy.TRACK_TRIP_S) * 100) + 50):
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
    for _ in range(round(angle_legacy.ENGAGE_FADE_S * 100) + 50):
      mode, t = r.step(desired=ceiling + 5., wheel=ceiling, v=v, reason=Reason.STEERING, theta_deg=ceiling)
      assert mode == angle.MODE_DRIVE
    assert ceiling - 1. < t / angle.DEG_TO_CAN <= ceiling + 0.05   # on the 0.1 deg grid


class TestCeilingEdge:
  """The yield past the ceiling at its edge: the wheel just past the ceiling and a small, spurious share (the driver's
  torque one count over YIELD_BP[0]). STANDBY lasts while the wheel is past the ceiling and the resume margin after it,
  DRIVE comes back with nothing latched and no alert, and a hand hovering at the ceiling does not flip DRIVE / STANDBY."""
  V = 30.

  def _settled(self, sign=1):
    r = engaged(self.V)
    ceiling = r.s.max_angle(self.V)
    plan = sign * (ceiling - 0.1)
    for _ in range(round(angle_legacy.ENGAGE_FADE_S * 100) + 50):
      r.step(desired=plan, wheel=plan, v=self.V, reason=Reason.STEERING, theta_deg=plan)
    assert r.s.drive and r.s.driver_yield.share == 0.
    return r, ceiling, plan

  def _eps(self, r):
    # the EPS's answer: STEERING in DRIVE, NO_REQUEST to a STANDBY
    return Reason.STEERING if r.s.drive else Reason.NO_REQUEST

  def _clean(self, r):
    # nothing latched and nothing for carstate to raise: the sender's cause is NONE (no PANDA_REFUSED, no block), no
    # tracking trip or clamp hold, and the feedback is ready with no cause of its own (carstate's fault reads only that)
    assert r.s.cause == angle.Cause.NONE
    assert r.s.track_trips == 0 and r.s.track_block_ns is None and r.s.clamp_block_ns is None
    assert r.fb.ready and not r.fb.permanent_fault and r.fb.cause == angle.Cause.NONE

  @pytest.mark.usefixtures("no_plausibility")   # the scripted wheel stays put
  @pytest.mark.parametrize("sign", [1, -1])
  def test_small_share_just_past_the_ceiling(self, sign):
    r, ceiling, plan = self._settled(sign)
    # 1.5 deg past the ceiling, one count over the yield's band: share 1/12, enough to put the yield's target past it
    wheel = sign * (ceiling + 1.5)
    held = []
    for _ in range(30):
      held.append(r.step(desired=plan, wheel=wheel, v=self.V, reason=self._eps(r), theta_deg=wheel, torque=sign * (T0 + 1.))[0])
      self._clean(r)
    assert held == [angle.MODE_STANDBY] * 30 and r.s.yield_standby
    # the hand eases off and the wheel comes back in at 10 deg/s: STANDBY until it is YIELD_ERR_MIN_DEG inside the
    # ceiling and the STANDBY hold is done, then DRIVE from the wheel, nothing latched
    modes = []
    for k in range(80):
      w = sign * (ceiling + 1.5 - min(k, 40) * 0.1)
      modes.append(r.step(desired=plan, wheel=w, v=self.V, reason=self._eps(r), theta_deg=w)[0])
      self._clean(r)
    first = modes.index(angle.MODE_DRIVE)
    inside = next(k for k in range(80) if 1.5 - k * 0.1 <= -angle_legacy.YIELD_ERR_MIN_DEG + 1e-9)   # 25 frames in
    assert first == inside
    assert modes[first:] == [angle.MODE_DRIVE] * (80 - first) and not r.s.yield_standby
    # STANDBY lasted the 30 frames held past the ceiling and 25 more back in: 0.55 s, once (0.45 s without the margin)
    assert 30 + first == 55
    # and DRIVE stays: the plan back from the wheel through the engage fade, hands off, no flip
    for _ in range(200):
      mode, t = r.step(desired=plan, wheel=sign * (ceiling - 2.5), v=self.V, reason=Reason.STEERING, theta_deg=sign * (ceiling - 2.5))
      assert mode == angle.MODE_DRIVE
      self._clean(r)

  def test_band_edge_is_no_yield(self):
    # at YIELD_BP[0] itself the share is 0: DRIVE, the target at the plan
    r, ceiling, plan = self._settled()
    for _ in range(50):
      mode, _ = r.step(desired=plan, wheel=ceiling + 1.5, v=self.V, reason=Reason.STEERING, theta_deg=ceiling + 1.5, torque=T0)
      assert mode == angle.MODE_DRIVE
    assert r.s.driver_yield.share == 0.

  def test_hovering_at_the_ceiling_does_not_chatter(self):
    # the wheel swapping between 1.2 deg past the ceiling and 0.3 deg inside it every 0.1 s, a light hand against the
    # plan. Resuming as soon as the wheel was inside flipped DRIVE / STANDBY on every swap (119 flips in 6 s, DRIVE for
    # 1-3 frames at a time); with the resume YIELD_ERR_MIN_DEG inside the ceiling it is STANDBY throughout, once
    r, ceiling, plan = self._settled()
    modes = []
    for k in range(600):
      w = ceiling + (1.2 if (k // 10) % 2 == 0 else -0.3)
      modes.append(r.step(desired=plan, wheel=w, v=self.V, reason=self._eps(r), theta_deg=w, torque=T0 + 5.)[0])
      self._clean(r)
    assert modes == [angle.MODE_STANDBY] * 600
    # the wheel well inside: DRIVE at once (the STANDBY hold has long been met), and it stays
    modes = [r.step(desired=plan, wheel=ceiling - 1.5, v=self.V, reason=self._eps(r), theta_deg=ceiling - 1.5)[0] for _ in range(10)]
    assert modes == [angle.MODE_DRIVE] * 10
    self._clean(r)

  def test_other_standby_resumes_at_the_ceiling(self):
    # the margin is only for a yield past the ceiling: any other STANDBY resumes with the wheel just inside, as before
    r, ceiling, plan = self._settled()
    r.step(lat_active=False, desired=plan, wheel=ceiling - 0.3, v=self.V, reason=Reason.NO_REQUEST)
    assert not r.s.drive and not r.s.yield_standby
    modes = [r.step(desired=plan, wheel=ceiling - 0.3, v=self.V, reason=self._eps(r), theta_deg=ceiling - 0.3)[0] for _ in range(10)]
    assert angle.MODE_DRIVE in modes
