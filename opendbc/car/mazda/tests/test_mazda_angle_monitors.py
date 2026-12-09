"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The angle path's monitors from the 2026-12-09 design review: the wheel against the targets sent (TargetPlausibility),
0x082's curvature against the yaw rate (YawConsistency), ENGINE_DATA against the wheel speeds, and the sender's own frame
(SenderCheck).
"""
import numpy as np
import pytest

from opendbc.can import CANPacker
from opendbc.car.mazda import angle, mazdacan
from opendbc.car.mazda.angle import Cause, Reason
from opendbc.car.mazda.tests.test_mazda_angle_yield import engaged

NS = 10_000_000   # one 100 Hz frame
TIERS = angle.PLAUS_TIERS_R5
DELAY = angle.STEER_ACTUATOR_DELAY   # the tests' EPS reports build 10 / r5


def _expected_hold(offset, v):
  """The hold of the first tier whose tolerance the offset is over at v, or None."""
  holds = [hold for accel, hold in TIERS if offset > max(angle.PLAUS_FLOOR_DEG, angle.accel_angle_deg(accel, v))]
  return min(holds) if holds else None


class FollowingEps:
  """An EPS that follows the target sent after the firmware's delay through a first-order lag, plus an injected offset."""

  def __init__(self, r, delay=DELAY, lag_s=0.1):
    self.r, self.delay, self.lag_s = r, delay, lag_s
    self.sent: list[float] = []
    self.wheel = r.s.apply_angle_last

  def step(self, desired, v, offset=0., **kw):
    n = round(self.delay * 100)
    goal = self.sent[-n] if len(self.sent) >= n else (self.sent[0] if self.sent else self.wheel)
    self.wheel += (goal - self.wheel) * min(0.01 / self.lag_s, 1.)
    w = self.wheel + offset
    mode, target = self.r.step(desired=desired, wheel=w, v=v, reason=Reason.STEERING if self.r.s.drive else Reason.NO_REQUEST,
                               theta_deg=w, **kw)
    self.sent.append(target / angle.DEG_TO_CAN)
    return mode


class TestTargetPlausibility:
  @pytest.mark.parametrize("kph", [60, 90, 120])
  @pytest.mark.parametrize("offset", [2., 4., 6.])
  def test_injected_offset(self, kph, offset):
    # negative control: a steady plan the EPS follows, then a constant offset on the wheel. It trips after the first tier
    # whose tolerance the offset is over has held; under every tolerance (the offset's lateral accel through the panda's
    # vehicle model below the slow tier's 0.2 m/s^2) it never does. Both signs.
    v = kph / 3.6
    for sign in (1, -1):
      r = engaged(v)
      eps = FollowingEps(r)
      for _ in range(round((angle.PLAUS_ENGAGE_S + 1.) * 100)):
        assert eps.step(1., v) == angle.MODE_DRIVE
      assert r.fb.plaus.trips == 0
      hold = _expected_hold(offset, v)
      modes, causes = [], []
      for _ in range(500):
        modes.append(eps.step(1., v, offset=sign * offset))
        causes.append((r.s.cause, r.fb.cause))
      if hold is None:
        assert modes == [angle.MODE_DRIVE] * 500 and r.fb.plaus.trips == 0
        continue
      drop = modes.index(angle.MODE_STANDBY)
      # the frame the offset first shows, then the hold; the STANDBY goes out on the frame after the trip
      assert hold * 100 <= drop <= hold * 100 + 3, (kph, offset, drop)
      assert causes[drop] == (Cause.PLAUSIBILITY, Cause.PLAUSIBILITY)

  def test_detection_matrix(self):
    # the stated times: 2 deg trips at 90 and 120 km/h on the slow tier (2 s), not at 60 (0.17 m/s^2); 4 deg on the slow
    # tier at 60 and the fast one (0.3 s) at 90 and 120; 6 deg on the fast tier everywhere
    expect = {(60, 2.): None, (60, 4.): 2.0, (60, 6.): 0.3, (90, 2.): 2.0, (90, 4.): 0.3, (90, 6.): 0.3,
              (120, 2.): 2.0, (120, 4.): 0.3, (120, 6.): 0.3}
    assert TIERS == ((0.5, 0.3), (0.2, 2.0))
    for (kph, off), hold in expect.items():
      assert _expected_hold(off, kph / 3.6) == hold, (kph, off)

  @pytest.mark.parametrize("kph", [60, 90, 120])
  def test_lane_change_and_curve_do_not_trip(self, kph):
    # a lane change (1.5 m/s^2 peak, one sine over 4 s) and a curve (ramp to 2 m/s^2 over 2 s, held 4 s, out over 2 s), the
    # EPS following through the firmware's delay and a lag, and again 0.12 s slower than the delay it is credited with
    v = kph / 3.6
    for extra in (0., 0.12):
      r = engaged(v)
      eps = FollowingEps(r, delay=DELAY + extra)
      t = np.arange(0., 16., 0.01)
      lane = np.where((t >= 3.) & (t < 7.), 1.5 * np.sin(2 * np.pi * (t - 3.) / 4.), 0.)
      curve = np.interp(t, [8., 10., 14., 16.], [0., 2., 2., 0.])
      for a in lane + curve:
        assert eps.step(angle.accel_angle_deg(abs(a), v) * np.sign(a), v) == angle.MODE_DRIVE
      assert r.fb.plaus.trips == 0

  def test_not_while_the_eps_reports_a_limit(self, monkeypatch):
    # RL_ACTIVE / D_SAT / STOCK_CLIP on the latest 0x6B3 (the EPS saying it is not delivering all it is asked): no count. 4 deg
    # at 108 km/h is over the fast tier's 2.4 deg and under the tracking monitor's 5 deg + 10 %
    v = 30.
    r = engaged(v)
    eps = FollowingEps(r)
    for _ in range(round((angle.PLAUS_ENGAGE_S + 1.) * 100)):
      eps.step(1., v)
    decode = angle.decode_slow
    for bit in ("rl_active", "d_sat", "stock_clip", "auth_clip", "tgt_clamp"):
      r.fb.slow = {**r.fb.slow, bit: True}
      # every 0x6B3 the harness sends carries the bit
      monkeypatch.setattr(angle, "decode_slow", lambda d, bit=bit: {**decode(d), bit: True})
      for _ in range(300):
        eps.step(1., v, offset=4.)   # a held TGT_CLAMP drops DRIVE on its own (Cause.TARGET_CLAMP)
        assert r.fb.plaus.trips == 0 and r.s.cause != Cause.PLAUSIBILITY, bit
      monkeypatch.setattr(angle, "decode_slow", decode)
      r.fb.slow = {**r.fb.slow, bit: False}

  def test_not_with_the_driver_or_in_the_engage_window(self):
    v = 30.
    r = engaged(v)
    eps = FollowingEps(r)
    # inside PLAUS_ENGAGE_S: the fade's plan starts at the wheel
    for _ in range(round(angle.PLAUS_ENGAGE_S * 100) - 5):
      assert eps.step(1., v, offset=4.) == angle.MODE_DRIVE
    # the driver's torque at the yield band's edge (no yield yet, but a hand on the wheel)
    for _ in range(300):
      assert eps.step(1., v, offset=4., torque=angle.YIELD_BP[0]) == angle.MODE_DRIVE
    assert r.fb.plaus.trips == 0

  def test_trip_is_temporary(self):
    v = 30.
    r = engaged(v)
    eps = FollowingEps(r)
    for _ in range(round((angle.PLAUS_ENGAGE_S + 1.) * 100)):
      eps.step(1., v)
    modes = [eps.step(1., v, offset=6.) for _ in range(40)]
    drop = modes.index(angle.MODE_STANDBY)
    assert r.fb.monitor_blocked and not r.fb.steerable and r.fb.cause == Cause.PLAUSIBILITY
    # the offset gone: STANDBY for PLAUS_BLOCK_S, then DRIVE through the usual hold, nothing latched
    modes = [eps.step(1., v) for _ in range(round(angle.PLAUS_BLOCK_S * 100) + 20)]
    back = modes.index(angle.MODE_DRIVE)
    assert angle.PLAUS_BLOCK_S * 100 - (40 - drop) - 2 <= back <= angle.PLAUS_BLOCK_S * 100 + angle.STANDBY_HOLD_FRAMES + 2
    assert not r.fb.monitor_blocked and r.fb.cause == Cause.NONE and not r.fb.permanent_fault

  def test_short_pause_keeps_the_time_held(self):
    m = angle.TargetPlausibility()
    tiers = ((0.5, 0.3),)
    for k in range(100):
      m.add_sent(k * NS, 0.)
    now = 100 * NS
    tol = angle.accel_angle_deg(0.5, 30.)
    trips = []
    for k in range(60):   # 0.2 s over, 0.2 s paused, 0.1 s over: trips on the 0.3 s counted
      now += NS
      m.add_sent(now, 0.)
      counting = not (20 <= k < 40)
      trips.append(m.update(now, counting, tol + 1., 30., DELAY, tiers))
    assert trips.index(True) == 50   # 20 counted frames, the pause, 10 more: 0.30 s (the first frame over counts 0)
    m = angle.TargetPlausibility()
    for k in range(100):
      m.add_sent(k * NS, 0.)
    now, trips = 100 * NS, []
    for k in range(120):   # a pause longer than PLAUS_GAP_S starts over
      now += NS
      m.add_sent(now, 0.)
      trips.append(m.update(now, not (20 <= k < 20 + round(angle.PLAUS_GAP_S * 100) + 2), tol + 1., 30., DELAY, tiers))
    assert trips.index(True) == 20 + round(angle.PLAUS_GAP_S * 100) + 2 + 30

  def test_target_on_the_move_is_no_error(self):
    # the wheel anywhere between the targets of the window: no error
    m = angle.TargetPlausibility()
    for k in range(100):
      m.add_sent(k * NS, k * 0.1)   # 10 deg/s
    now = 100 * NS
    lo_t = now - int((DELAY + angle.PLAUS_WINDOW_SPAN_S) * 1e9)
    first = max(x for t, x in m.sent if t <= lo_t)
    m.update(now, True, first, 30., DELAY, TIERS)
    assert m.err == 0.
    m.update(now, True, first - 0.5, 30., DELAY, TIERS)
    assert m.err == pytest.approx(0.5)


class TestYawConsistency:
  V = 25.

  def _run(self, y, seconds, offset_deg, t0=0, sas=0., noise=0., rng=None, v=None):
    v = self.V if v is None else v
    curv0 = angle.panda_vm().calc_curvature(np.radians(offset_deg), v, 0.)
    out = []
    for k in range(round(seconds * 100)):
      now = t0 + k * NS
      e = rng.normal(0., noise) if rng is not None else 0.
      y.update(now, v, sas, False, 0., curv0 + 0.001 + e * 1e-4, 0.001 * v)
      out.append(y.tripped)
    return out, t0 + round(seconds * 100) * NS

  def test_trips_on_a_steady_offset_and_clears(self):
    y = angle.YawConsistency()
    out, t = self._run(y, 10., 0.)
    assert not any(out)
    out, t = self._run(y, 10., 3., t0=t)
    first = out.index(True)
    # the filter reaches YAW_TRIP_DEG (tau 1 s: ln(3 / 1.5) = 0.69 s), then YAW_TRIP_S
    assert 1.6 * 100 <= first <= 1.8 * 100
    out, t = self._run(y, 10., 0., t0=t)
    cleared = out.index(False)
    # from about 3 deg down to YIELD_CLEAR_DEG (ln 4 = 1.39 s), then YAW_CLEAR_S
    assert 2.2 * 100 <= cleared <= 2.5 * 100
    assert y.trips == 1

  def test_not_off_a_steady_wheel_or_below_its_speed(self):
    y = angle.YawConsistency()
    # the wheel moving 2 deg/s: never steady, nothing counts
    for k in range(1000):
      y.update(k * NS, self.V, 0.02 * k, False, 0., angle.panda_vm().calc_curvature(np.radians(5.), self.V, 0.), 0.)
    assert not y.tripped and y.filt == 0.
    y = angle.YawConsistency()
    out, _ = self._run(y, 10., 5., v=angle.YAW_MIN_SPEED - 0.5)
    assert not any(out)
    # no pose (carControl.angularVelocity empty)
    y = angle.YawConsistency()
    for k in range(1000):
      y.update(k * NS, self.V, 0., False, 0., 0.001, None)
    assert not y.tripped

  def test_noise_under_the_bound(self):
    y = angle.YawConsistency()
    out, _ = self._run(y, 60., 0.6, noise=10., rng=np.random.default_rng(0))
    assert not any(out)

  def test_trip_refuses_drive(self):
    r = engaged(self.V)
    for _ in range(round(angle.ENGAGE_FADE_S * 100) + 20):
      r.step(desired=0., v=self.V, reason=Reason.STEERING)
    curv = angle.panda_vm().calc_curvature(np.radians(4.), self.V, 0.)
    modes = [r.step(desired=0., v=self.V, reason=Reason.STEERING if r.s.drive else Reason.NO_REQUEST,
                    curvature=curv, yaw_rate=0.)[0] for _ in range(400)]
    assert angle.MODE_STANDBY in modes and r.fb.yaw.tripped and r.fb.cause == Cause.YAW_CHECK


class TestWheelSpeed:
  V = 80. / 3.6

  def test_mismatch_held_drops_drive(self):
    r = engaged(self.V)
    over = 80. + angle.WHEEL_SPEED_MISMATCH_KPH + 0.5
    hold = round(angle.WHEEL_SPEED_MISMATCH_S * 100)
    modes = [r.step(v=self.V, reason=Reason.STEERING if r.s.drive else Reason.NO_REQUEST, wheel_speed=over)[0] for _ in range(hold)]
    assert modes == [angle.MODE_DRIVE] * hold and not r.fb.wheel_speed_mismatch
    mode, _ = r.step(v=self.V, reason=Reason.STEERING, wheel_speed=over)
    assert r.fb.wheel_speed_mismatch and not r.fb.speed_ok and r.fb.cause == Cause.SPEED_MISMATCH
    assert mode == angle.MODE_STANDBY and r.s.cause == Cause.SPEED_MISMATCH
    # back within the band but not the match: stays; within WHEEL_SPEED_MATCH_KPH: clears, and DRIVE comes back
    r.step(v=self.V, reason=Reason.NO_REQUEST, wheel_speed=81.5)
    assert r.fb.wheel_speed_mismatch
    modes = [r.step(v=self.V, reason=Reason.STEERING if r.s.drive else Reason.NO_REQUEST, wheel_speed=80.9)[0] for _ in range(20)]
    assert not r.fb.wheel_speed_mismatch and angle.MODE_DRIVE in modes

  def test_short_or_small_disagreement_is_not(self):
    r = engaged(self.V)
    for k in range(200):   # 0.2 s over, back, again: never 0.3 s in a row
      ws = 85. if (k // 20) % 2 == 0 else 80.
      assert r.step(v=self.V, reason=Reason.STEERING, wheel_speed=ws)[0] == angle.MODE_DRIVE
    for _ in range(200):
      assert r.step(v=self.V, reason=Reason.STEERING, wheel_speed=80. + angle.WHEEL_SPEED_MISMATCH_KPH)[0] == angle.MODE_DRIVE
    assert not r.fb.wheel_speed_mismatch and r.fb.speed_ok


class TestSenderCheck:
  def _wire(self, r, mode, target):
    packer = CANPacker("mazda_2017")
    r._test_frame = getattr(r, "_test_frame", -1) + 1   # one frame per call, as CarController's counter
    return mazdacan.create_angle_control(packer, r._test_frame, mode, target)[1]

  def test_healthy_frames_never_trip(self):
    packer = CANPacker("mazda_2017")
    v = 30.
    r = engaged(v)
    eps = FollowingEps(r)
    t = np.arange(0., 12., 0.01)
    for frame, a in enumerate(1.5 * np.sin(2 * np.pi * t / 4.)):
      eps.step(angle.accel_angle_deg(abs(a), v) * np.sign(a), v)
      r.s.check_wire(r.fb, mazdacan.create_angle_control(packer, frame, angle.MODE_DRIVE if r.s.drive else angle.MODE_STANDBY,
                                                         round(eps.sent[-1] * angle.DEG_TO_CAN))[1])
    assert r.fb.sender_check.trips == 0

  def test_frame_other_than_computed(self):
    r = engaged(30.)
    mode, target = r.step(desired=0., v=30., reason=Reason.STEERING)
    r.s.check_wire(r.fb, self._wire(r, mode, target + 1))
    assert r.fb.sender_check.trips == 1 and r.fb.cause == Cause.SENDER_CHECK
    mode, _ = r.step(desired=0., v=30., reason=Reason.STEERING)
    assert mode == angle.MODE_STANDBY and r.s.cause == Cause.SENDER_CHECK

  def test_frozen_target_with_a_moving_plan(self):
    # a packer that keeps sending the first target while the counter runs and the plan ramps away: stuck after
    # SENDER_STUCK_FRAMES, not before; a plan that does not move never is
    v = 30.
    r = engaged(v)
    for _ in range(round(angle.ENGAGE_FADE_S * 100) + 20):
      mode, target = r.step(desired=0., v=v, reason=Reason.STEERING)
      r.s.check_wire(r.fb, self._wire(r, mode, target))
    frozen = target
    for _ in range(50):
      r.step(desired=0., v=v, reason=Reason.STEERING)
      r.s.check_wire(r.fb, self._wire(r, angle.MODE_DRIVE, frozen))
    assert r.fb.sender_check.trips == 0
    trips = []
    for k in range(30):
      mode, target = r.step(desired=0.1 * (k + 1), v=v, reason=Reason.STEERING)
      # the sender's own value follows the plan; the wire does not
      e = r.fb.sender_check.expect
      r.fb.sender_check.expect = {**e, "target": frozen}
      r.s.check_wire(r.fb, self._wire(r, angle.MODE_DRIVE, frozen))
      trips.append(r.fb.sender_check.trips)
    first = trips.index(1)
    assert angle.SENDER_STUCK_FRAMES <= first <= angle.SENDER_STUCK_FRAMES + 3


class TestSenderCounter:
  """The counter rule on its own: consecutive calls only."""

  def _check(self, r, frame, call_update=True):
    if call_update:
      r.step(desired=0., v=30., reason=Reason.STEERING if r.s.drive else Reason.NO_REQUEST)
    e = r.fb.sender_check.expect
    dat = mazdacan.create_angle_control(CANPacker("mazda_2017"), frame, e["mode"] if e else angle.MODE_STANDBY,
                                        e["target"] if e else 0)[1]
    r.s.check_wire(r.fb, dat)
    return r.fb.sender_check.trips

  def test_first_frame_any_counter(self):
    r = engaged(30.)
    r.fb.sender_check = angle.SenderCheck()   # a fresh start: nothing checked yet
    assert self._check(r, 7) == 0 and self._check(r, 8) == 0

  def test_skip_and_repeat_trip(self):
    for second in (10, 8):   # skip one, repeat
      r = engaged(30.)
      r.fb.sender_check = angle.SenderCheck()
      assert self._check(r, 8) == 0
      assert self._check(r, second) == 1 and r.fb.cause == Cause.SENDER_CHECK

  def test_wraps(self):
    r = engaged(30.)
    r.fb.sender_check = angle.SenderCheck()
    for frame in range(10, 40):
      assert self._check(r, frame) == 0

  def test_not_across_a_call_without_a_frame(self):
    # a controller call whose frame was never read back (a send gap): the next frame's counter is not compared
    r = engaged(30.)
    r.fb.sender_check = angle.SenderCheck()
    assert self._check(r, 3) == 0
    r.step(desired=0., v=30., reason=Reason.STEERING)
    r.fb.sender_check.expect = None
    assert self._check(r, 9) == 0 and self._check(r, 10) == 0
