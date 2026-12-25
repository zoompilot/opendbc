#!/usr/bin/env python3
"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

mazda_angle.h, MAZDA_PARAM_ANGLE: the angle EPS (wire protocol M1, opendbc car/mazda/angle.py).

0x243 carries M1 angle frames only. STANDBY must carry the wheel angle; DRIVE is checked against the
CX-5 2022 vehicle model at speed - 1 m/s (3.6 m/s^2, 3.6 m/s^3), 250 deg/s, the EPS's 470 deg cap, and is
gated on telemetry layout 4: the latest fresh 0x6B2 (the second of an unbroken counter sequence or later;
counter 0 starts one, next(c) = c % 15 + 1) at most 48 ms old, showing ARMED, REF_LATCHED and no FAULT, and
no later good 0x6B2 with any of them wrong or with counter 0; a 0x6B3 IDENT page with a listed (BUILD, CAL_ID) pair
((0x0A, 0xF272) revision 2.5.3 r5, (0x0C, 0x7D80) revision 2.6.x r8n), and no 0x6B3 this mode does not speak (sticky); and a fresh
0x082.
No 0x243 repeats the counter of the last one on the bus.
0x6B2 / 0x6B3 are not rx checks: their absence keeps DRIVE out and nothing else.
"""
import json
import os
import unittest

import numpy as np

from opendbc.car.lateral import get_max_angle_vm
from opendbc.car.mazda import angle
from opendbc.car.mazda import angle as m1   # for the overrides whose parameter the common class names "angle"
from opendbc.car.mazda.tests.panda_angle_limits import panda_angle_limits
from opendbc.car.mazda.values import MazdaSafetyFlags
from opendbc.car.structs import CarParams
from opendbc.car.vehicle_model import VehicleModel
from opendbc.safety.tests.libsafety import libsafety_py
import opendbc.safety.tests.common as common
from opendbc.safety.tests.common import CANPackerSafety, MAX_SAMPLE_VALS
from opendbc.safety.tests import test_mazda as tm

GOLDEN = os.path.join(os.path.dirname(os.path.abspath(__file__)), "../../car/mazda/tests/golden_m1")
SPEC = os.path.abspath(os.environ.get("EPS_SPEC_DIR", os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                                                   "../../../../zoompilot-research/eps_angle/spec25")))

ANGLE = MazdaSafetyFlags.ANGLE
TORQUE_PARAMS = (0, MazdaSafetyFlags.EPS_HW, tm.RACE, tm.RACE | tm.RETIRED_PCM_HOLD)
DT_US = 10000  # 100 Hz
RATE_MAX = 25  # 0.1 deg per frame, mazda_angle.h MAZDA_ANGLE_RATE_MAX: 250 deg/s
CAL_ID = angle.CAL_ID  # the newest listed pair's (mazda_angle.h MAZDA_ANGLE_CAL_ID)
# each listed build's CAL_ID (v5.1 / v5.2: cal_target_r9c, v5.3: cal_target_r9g, V6: its first listed image)
CAL_OF = {**dict(angle.FIRMWARES.keys()), angle.V6_BUILD: angle.CAL_IDS_V6[0]}
# every pair an earlier firmware was driven on, the void 2.8 trials' and r9a's v12 block: refused now
OLD_PAIRS = ((0x0A, 0xF272), (0x0C, 0x7D80), (0x0C, 0xDAA2), (0x0D, 0x1598), (0x0E, 0x7228), (0x0E, 0xEF73), (0x0F, 0x6073),
             (0x10, 0x6073), (0x10, 0x1598), (0x10, 0x7228), (0x10, 0xEF73),
             # v3 (revision 2.8): the same calibration block as v4, refused on its build alone
             (0x10, 0x13B7),
             # v4 (revision 2.9): the bridge is gone (2026-12-16), on either layout
             (0x11, 0x13B7),
             # v5 (revision 3.0): not accepted (its dropouts are why v5.1 exists); the same block as v4
             (0x12, 0x13B7))


def angle_frame(ctr, mode, target, req=0x800, marker=5, reserved=0, b2=0, p7=0, pc=0, p13=0, low=0, chk=None):
  """An M1 0x243 with any field set, checksum computed unless given (the spec's angle_frame / build_243)."""
  t = target & 0x3FFF
  p8 = (marker << 8) | (mode << 6) | (reserved << 2) | (t >> 12)
  pa = t & 0xFFF
  d = bytearray(8)
  d[0] = ((ctr & 0xF) << 4) | (req >> 8)
  d[1] = req & 0xFF
  d[2] = b2
  d[3] = (p7 << 6) | (p8 >> 6)
  d[4] = ((p8 & 0x3F) << 2) | (pa >> 10)
  d[5] = (pa >> 2) & 0xFF
  d[6] = ((pa & 0x3) << 6) | (pc << 4) | (p13 << 3) | low
  d[7] = angle.lkas_checksum(d) if chk is None else chk
  return bytes(d)


def fb_frame(addr, b0_6):
  b = bytes(b0_6)
  return b + bytes([angle.fb_checksum(addr, b)])


def fast_bytes(counter, ref_latched=True, fault=False, reason=1, armed=True, addr=angle.FB_FAST_ADDR):
  flags = (int(ref_latched) << 2) | (int(armed) << 1) | int(fault)
  return fb_frame(addr, [0, 0, 0, 0, 0, flags, (reason << 4) | (counter & 0xF)])


# a LIMIT page's bytes 4-6 (V6-T1): set 5, env_k 512, RAISED, C6_OK, ZONE, TWIN, REL_X 3, RATE
V6_LIMIT = [5, 128, 0x7F]


def slow_bytes(counter=0, page=angle.Page.IDENT, build=angle.BUILD_ID, layout=angle.LAYOUT_VERSION, payload=None):
  """A layout 4 0x6B3; payload is bytes 4-6, by default the IDENT page's build and a CAL_ID."""
  if payload is None:
    payload = [build, *CAL_OF.get(build, CAL_ID).to_bytes(2, "big")] if page == angle.Page.IDENT else [0, 0, 0]
  return fb_frame(angle.FB_SLOW_ADDR, [(layout << 4) | (counter & 0xF), (page << 5) & 0xFF, 0, 0, *payload])


def steer_bytes(angle_01deg, ctr=0, bad_checksum=False):
  """0x082 as the car sends it: 0.05 deg - 1600 deg, LSB 0, byte 4 checksum over the angle and the counter."""
  v15 = angle_01deg + 16000
  raw = v15 << 1
  d = bytearray(8)
  d[2], d[3] = raw >> 8, raw & 0xFF
  d[5] = (ctr & 0xF) << 4
  d[4] = (~(((v15 >> 8) & 0x7F) + (v15 & 0xFF) + (ctr & 0xF))) & 0xFF
  if bad_checksum:
    d[4] ^= 0x01
  return bytes(d)


class MazdaAngleBase(common.CarSafetyTest, common.AngleSteeringSafetyTest):
  TX_MSGS = [[0x243, 0], [0x09d, 0], [0x440, 0]]
  STANDSTILL_THRESHOLD = .1
  RELAY_MALFUNCTION_ADDRS = {0: (0x243, 0x440)}
  FWD_BLACKLISTED_ADDRS = {2: []}

  SAFETY_PARAM = MazdaSafetyFlags.EPS_HW | ANGLE

  STEER_ANGLE_MAX = angle.PANDA_MAX_ANGLE / angle.DEG_TO_CAN  # 470 deg
  DEG_TO_CAN = angle.DEG_TO_CAN
  LATERAL_FREQUENCY = angle.PANDA_FREQUENCY

  def setUp(self):
    self.packer = CANPackerSafety("mazda_2017")
    self.safety = libsafety_py.libsafety
    self.safety.set_safety_hooks(CarParams.SafetyModel.mazda, self.SAFETY_PARAM)
    self.safety.init_tests()
    self.VM = VehicleModel(angle.get_safety_CP())
    self.timer = 0
    self.fb_ctr = 0
    self.steer_ctr = 0
    self.cmd_ctr = 0
    self.last_meas = 0
    self.last_speed = None
    self.auto_fb = True

  # ---- inputs ----
  def _rx_raw(self, addr, dat, bus=0):
    return self._rx(libsafety_py.make_CANPacket(addr, bus, dat))

  def _fast(self, **kw):
    self.fb_ctr = angle.next_counter(self.fb_ctr)
    return self._rx_raw(kw.get("addr", angle.FB_FAST_ADDR), fast_bytes(self.fb_ctr, **kw))

  def _fast_ctr(self, counter, **kw):
    self.fb_ctr = counter
    return self._rx_raw(kw.get("addr", angle.FB_FAST_ADDR), fast_bytes(counter, **kw))

  def _slow(self, **kw):
    kw.setdefault("counter", self.fb_ctr)
    return self._rx_raw(angle.FB_SLOW_ADDR, slow_bytes(**kw))

  def _restart(self, **kw):
    """The first tick of a run: 0x6B3 IDENT and 0x6B2, both counter 0."""
    self._rx_raw(angle.FB_SLOW_ADDR, slow_bytes(0))
    return self._fast_ctr(0, **kw)

  def _arm(self):
    """The EPS armed and reporting from wherever its counter is: an IDENT page and three continuous 0x6B2,
    enough after a jump (a fresh panda state has seen no counter yet)."""
    self._slow(page=angle.Page.IDENT)
    for _ in range(3):
      self._fast()

  def _angle_meas_msg(self, angle: float):
    self.last_meas = int(round(angle * self.DEG_TO_CAN))
    self.steer_ctr = (self.steer_ctr + 1) & 0xF
    return libsafety_py.make_CANPacket(0x082, 0, steer_bytes(self.last_meas, self.steer_ctr))

  def _advance(self, us=DT_US):
    self.timer += us
    self.safety.set_timer(self.timer)

  def _angle_cmd_msg(self, angle: float, enabled: bool, increment_timer: bool = True):
    if increment_timer:
      self._advance()
    if self.auto_fb:
      # the EPS reports every frame and the wheel angle and speed stay fresh, as on the car
      self._arm()
      self._rx(self._angle_meas_msg(self.last_meas / self.DEG_TO_CAN))
      self._rx(self._speed_msg(self.last_speed if self.last_speed is not None else 0.))
    self.cmd_ctr += 1
    mode = m1.MODE_DRIVE if enabled else m1.MODE_STANDBY
    target = int(np.clip(round(angle * self.DEG_TO_CAN), m1.TARGET_MIN, m1.TARGET_MAX))
    return libsafety_py.make_CANPacket(0x243, 0, angle_frame(self.cmd_ctr, mode, target))

  def _frame(self, dat):
    return libsafety_py.make_CANPacket(0x243, 0, dat)

  def _speed_msg(self, speed):
    self.last_speed = speed
    return self.packer.make_can_msg_safety("ENGINE_DATA", 0, {"SPEED": speed * 3.6})

  def _speed_msg_2(self, speed):
    # P4: the ABS's wheel speeds (0x215), the second speed source (common test_rx_hook_speed_mismatch)
    return self.packer.make_can_msg_safety("WHEEL_SPEEDS", 0, {w: speed * 3.6 for w in ("FL", "FR", "RL", "RR")})

  def test_wheel_speeds_mean(self):
    # the mean of the four wheels is compared: one wheel off by 4 m/s is 1 m/s on the mean, two are 2 m/s
    for off, ok in ((1, True), (2, True), (3, False)):
      self._rx(self._speed_msg(20.))
      self.safety.set_controls_allowed(True)
      wheels = {w: (20. + (4.0 if i < off else 0.)) * 3.6 for i, w in enumerate(("FL", "FR", "RL", "RR"))}
      self._rx(self.packer.make_can_msg_safety("WHEEL_SPEEDS", 0, wheels))
      self.assertEqual(ok, self.safety.get_controls_allowed(), off)

  def _vehicle_moving_msg(self, speed):
    # STANDSTILL_THRESHOLD is in kph, as the torque classes' ENGINE_DATA
    return self.packer.make_can_msg_safety("ENGINE_DATA", 0, {"SPEED": speed})

  # the torque classes' messages
  _torque_driver_msg = tm.TestMazdaSafety._torque_driver_msg
  _laneinfo_msg = tm.TestMazdaSafety._laneinfo_msg
  _user_brake_msg = tm.TestMazdaSafety._user_brake_msg
  _user_gas_msg = tm.TestMazdaSafety._user_gas_msg
  GAS_PRESSED_THRESHOLD = tm.TestMazdaSafety.GAS_PRESSED_THRESHOLD
  GAS_PRESSED_HOLD = tm.TestMazdaSafety.GAS_PRESSED_HOLD
  test_gas_pressed_bits = tm.TestMazdaSafety.test_gas_pressed_bits
  test_gas_pressed_hold = tm.TestMazdaSafety.test_gas_pressed_hold
  _pcm_status_msg = tm.TestMazdaSafety._pcm_status_msg
  _button_msg = tm.TestMazdaSafety._button_msg
  test_buttons = tm.TestMazdaSafety.test_buttons
  test_tja_button_never_pressed_on_the_car_side = tm.TestMazdaSafety.test_tja_button_never_pressed_on_the_car_side

  def _get_steer_cmd_angle_max(self, speed):
    return get_max_angle_vm(max(speed, 1), self.VM, angle.AngleLimits)

  def _drive(self, target, **kw):
    return self._tx(self._angle_cmd_msg(target / self.DEG_TO_CAN, True, **kw))

  def _standby(self, target, **kw):
    return self._tx(self._angle_cmd_msg(target / self.DEG_TO_CAN, False, **kw))

  # the common breakpoint test does not apply to a vehicle-model mode: the boundary tests below replace it
  def test_angle_cmd_when_enabled(self):
    pass

  test_controls_allowed_lateral_steering = tm.TestMazdaSafety.test_controls_allowed_lateral_steering

  def test_angle_cmd_when_disabled(self):
    # the common test, except that not controlling, the camera owns 0x243 (test_not_controlling_sends_nothing):
    # STANDBY at the wheel is refused then too, past the 100 ms release window (test_release_*)
    for controls_allowed in (True, False):
      self.safety.set_controls_allowed(controls_allowed)
      for steer_control_enabled in (True, False):
        for angle_meas in range(-90, 91, 10):
          self._reset_angle_measurement(angle_meas)
          for angle_cmd in range(-90, 91, 10):
            self._set_prev_desired_angle(angle_cmd)
            should_tx = controls_allowed and (steer_control_enabled or angle_cmd == angle_meas)
            self.assertEqual(should_tx, self._tx(self._angle_cmd_msg(angle_cmd, steer_control_enabled)))

  # ---- the vehicle-model rows, exact at the boundary ----
  def test_lateral_accel_limit_exact(self):
    for speed in np.linspace(0, 40, 81):
      self._reset_speed_measurement(speed)
      v = self.safety.get_vehicle_speed_min()
      max_can, _ = panda_angle_limits(v)
      cap = min(max_can, angle.PANDA_MAX_ANGLE)
      for sign in (-1, 1):
        for target, ok in ((cap, True), (cap + 1, False)):
          self.safety.set_controls_allowed(True)
          self.safety.set_desired_angle_last(sign * target)  # no rate limit in the way
          self.assertEqual(ok, self._drive(sign * target), (speed, v, sign, target))

  def test_lateral_jerk_limit_exact(self):
    for speed in np.linspace(0, 40, 81):
      self._reset_speed_measurement(speed)
      v = self.safety.get_vehicle_speed_min()
      _, delta = panda_angle_limits(v)
      delta = min(delta, RATE_MAX)
      for sign in (-1, 1):
        for start in (0, 100 * sign):
          for step, ok in ((delta, True), (delta + 1, False)):
            self.safety.set_controls_allowed(True)
            self.safety.set_desired_angle_last(start)
            self.assertEqual(ok, self._drive(start + sign * step), (speed, sign, start, step))
            self.safety.set_desired_angle_last(start)
            self.assertEqual(ok, self._drive(start - sign * step), (speed, sign, start, -step))

  def test_cap_at_a_crawl(self):
    # the model allows hundreds of degrees below ~5 m/s; the EPS's cap holds there
    self._reset_speed_measurement(0)
    for sign in (-1, 1):
      self.safety.set_controls_allowed(True)
      self.safety.set_desired_angle_last(sign * angle.PANDA_MAX_ANGLE)
      self.assertTrue(self._drive(sign * angle.PANDA_MAX_ANGLE))
      self.safety.set_desired_angle_last(sign * (angle.PANDA_MAX_ANGLE + 1))
      self.assertFalse(self._drive(sign * (angle.PANDA_MAX_ANGLE + 1)))

  def test_rate_cap_at_a_crawl(self):
    # [F10] below about 6.4 m/s the vehicle model allows more than 2.5 deg a frame (100 deg at 1 m/s): the
    # panda's own 250 deg/s binds there, from whatever the last angle was, in both directions
    for speed in (0., 0.5, 1., 2., 3., 4., 5.):
      self._reset_speed_measurement(speed)
      v = self.safety.get_vehicle_speed_min()
      _, delta = panda_angle_limits(v)
      self.assertGreater(delta, RATE_MAX, speed)
      for sign in (-1, 1):
        for start in (0, 1000 * sign, -2000 * sign):
          for step, ok in ((RATE_MAX, True), (RATE_MAX + 1, False), (delta, False)):
            self.safety.set_controls_allowed(True)
            self.safety.set_desired_angle_last(start)
            self.assertEqual(ok, self._drive(start + sign * step), (speed, sign, start, step))
    # and the cap is the sender's: 250 deg/s, 0.1 deg units, 100 Hz
    self.assertEqual(RATE_MAX, round(angle.MAX_ANGLE_RATE_DEG_S * angle.DT_CTRL * angle.DEG_TO_CAN))
    with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "../modes/mazda_angle.h")) as f:
      self.assertIn(f"#define MAZDA_ANGLE_RATE_MAX     {RATE_MAX} ", f.read())

  def test_rate_cap_is_drive_only(self):
    # STANDBY is held to the wheel instead, however far it is from the last DRIVE target
    self._reset_speed_measurement(1.)
    self._reset_angle_measurement(-100.)
    self.safety.set_controls_allowed(True)
    self.safety.set_desired_angle_last(1000)
    self.assertTrue(self._standby(-1000))
    self.assertTrue(self._drive(-1000 + RATE_MAX))

  def test_row_matches_angle_py(self):
    # the C row and angle.py's constants: same limits at every speed through the panda itself
    for speed in (1., 3., 8., 16., 25., 35.):
      self._reset_speed_measurement(speed)
      v = self.safety.get_vehicle_speed_min()
      max_can, delta = panda_angle_limits(v)
      delta = min(delta, RATE_MAX)
      cap = min(max_can, angle.PANDA_MAX_ANGLE)
      self.safety.set_controls_allowed(True)
      self.safety.set_desired_angle_last(cap)
      self.assertTrue(self._drive(cap))
      self.assertTrue(self._drive(cap - delta))
      self.assertFalse(self._drive(cap - 2 * delta - 1))

  # ---- STANDBY ----
  def test_standby_is_the_wheel(self):
    self.safety.set_controls_allowed(True)
    for wheel in (-4700, -1234, -1, 0, 1, 456, 4700):
      self._reset_angle_measurement(wheel / 10.)
      for target, ok in ((wheel, True), (wheel + 1, True), (wheel - 1, True), (wheel + 2, False), (wheel - 2, False)):
        self.assertEqual(ok and abs(target) <= 4701, self._standby(target), (wheel, target))

  def test_standby_past_the_cap(self):
    # owner decision 3: lock 484 deg, cap 470. With the wheel between them the sender's STANDBY at the cap passes
    # (the inactive check clamps the measured angle to the cap as well), the wheel's own value does not. DRIVE at the cap
    # passes (the EPS's own cap is the same 470 deg, so the panda is not looser; the sender never engages out there),
    # DRIVE at the wheel does not
    self.safety.set_controls_allowed(True)
    for wheel in (4702, 4760, 4840, -4702, -4840):
      self._reset_angle_measurement(wheel / 10.)
      cap = 4700 if wheel > 0 else -4700
      self.assertTrue(self._standby(cap), wheel)
      self.assertFalse(self._standby(wheel), wheel)
      self.assertTrue(self._drive(cap), wheel)
      self._reset_angle_measurement(wheel / 10.)
      self.assertFalse(self._drive(wheel), wheel)

  def test_standby_needs_no_feedback(self):
    # STANDBY steers nothing: it goes out whether the EPS reports or not
    self.auto_fb = False
    self.safety.set_controls_allowed(True)
    self._reset_angle_measurement(12.3)
    self.assertTrue(self._standby(123))
    self.assertFalse(self._drive(123))

  def test_not_controlling_sends_nothing(self):
    # the camera owns 0x243 while openpilot is not steering, in either mode (no release window: openpilot never
    # steered here)
    self._reset_angle_measurement(0)
    self.safety.set_controls_allowed(False)
    self.safety.set_controls_allowed_lateral(False)
    self.assertFalse(self._standby(0))
    self.assertFalse(self._drive(0))
    self.assertEqual(0, self.safety.safety_fwd_hook(2, 0x243))

  # ---- the release window (review F5) ----
  def _steer_then_drop(self, wheel=0.):
    self._reset_speed_measurement(20)
    self._reset_angle_measurement(wheel)
    self.safety.set_controls_allowed(True)
    self.safety.set_desired_angle_last(round(wheel * self.DEG_TO_CAN))
    self.assertTrue(self._drive(round(wheel * self.DEG_TO_CAN)))
    self.safety.set_controls_allowed(False)
    self.safety.set_controls_allowed_lateral(False)

  def test_release_standby_after_steering(self):
    # openpilot's STANDBY at the wheel still reaches the EPS after it stopped steering, for 100 ms after its last
    # frame while steering (MAZDA_ANGLE_RELEASE_MAX); DRIVE, STANDBY off the wheel and 0x440 never do
    for wheel in (0., -12.3, 25.6):
      self._steer_then_drop(wheel)
      w = round(wheel * self.DEG_TO_CAN)
      self.assertFalse(self._drive(w))
      self.assertFalse(self._standby(w + 2))
      self.assertFalse(self._tx(libsafety_py.make_CANPacket(0x440, 0, bytes(8))))
      n = 0
      while self._standby(w):
        n += 1
        self.assertLess(n, 20)
        # inside the open window too: 0x440 stays the camera's
        self.assertFalse(self._tx(libsafety_py.make_CANPacket(0x440, 0, bytes(8))))
      # 10 ms a frame: the last DRIVE at 0, the refused DRIVE at 10 and STANDBY off the wheel at 20 ms, then
      # STANDBY at 30 to 100 ms
      self.assertEqual(n, 8)

  def test_release_is_a_subset_of_the_inactive_rule(self):
    # P8 (owner decision 1): the 100 ms window passes only frames the generic inactive-angle rule (the STANDBY openpilot
    # may always send while it controls) passes: same wheel, same target, never more
    passed = 0
    for wheel in (0., -12.3, 25.6, 469.9, -470., 476.):
      w = round(wheel * self.DEG_TO_CAN)
      for target in sorted({w + d for d in (-30, -3, -2, -1, 0, 1, 2, 3, 30)} | {4700, -4700, 4701, -4701}):
        self._reset_speed_measurement(20)
        self._reset_angle_measurement(wheel)
        self.safety.set_controls_allowed(True)
        generic = self._standby(target)
        self.safety.safety_a.state.rt_angle_msgs = self.safety.safety_b.state.rt_angle_msgs = 0
        self._steer_then_drop(0.)
        self._reset_angle_measurement(wheel)
        window = self._standby(target)
        self.assertTrue(generic or not window, (wheel, target))
        passed += window
    self.assertGreater(passed, 6)

  def test_release_window_boundary(self):
    for dt, ok in ((10000, True), (100000, True), (100001, False), (1000000, False)):
      self._steer_then_drop()
      self._advance(dt)
      self.assertEqual(ok, self._standby(0, increment_timer=False), dt)

  def test_release_ends_on_the_camera(self):
    # the first camera 0x243 forwarded after the drop gives 0x243 back to the camera
    self._steer_then_drop()
    self.assertTrue(self._standby(0))
    self._rx_raw(0x243, angle_frame(9, 0, 0, req=0x800, marker=8), bus=2)
    self.assertEqual(0, self.safety.safety_fwd_hook(2, 0x243))
    self.assertFalse(self._standby(0))
    self.assertFalse(self._standby(0))

  def test_release_keeps_the_counter_rule(self):
    self._steer_then_drop()
    last = self.safety.safety_a.state.mazda_angle_tx_ctr
    self.assertFalse(self._tx(self._frame(angle_frame(last, angle.MODE_STANDBY, 0))))
    self.assertTrue(self._tx(self._frame(angle_frame(angle.next_counter(last), angle.MODE_STANDBY, 0))))

  def test_no_release_without_steering(self):
    # a window opens only on a frame openpilot sent while steering: from a fresh mode, never
    self._reset_angle_measurement(0)
    self.safety.set_controls_allowed(False)
    self.safety.set_controls_allowed_lateral(False)
    for _ in range(5):
      self.assertFalse(self._standby(0))
    # nor again after the window ran out, until openpilot steers again
    self._steer_then_drop()
    self._advance(200000)
    self.assertFalse(self._standby(0))
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._standby(0))
    self.safety.set_controls_allowed(False)
    self.assertTrue(self._standby(0))

  # ---- the DRIVE gate ----
  def _gate_case(self, setup, speed_fresh=True):
    """A DRIVE frame that passes every other check, after setup() shaped the feedback (and, with speed_fresh, a
    0x202 right after it: the speed's own age is test_gate_speed_freshness's)."""
    self.setUp()
    self.auto_fb = False
    self._reset_speed_measurement(20)
    self._advance()
    self._reset_angle_measurement(0)
    self.safety.set_controls_allowed(True)
    setup()
    if speed_fresh:
      self._rx(self._speed_msg(20))
    self.safety.set_desired_angle_last(0)
    return self._drive(0, increment_timer=False)

  def test_gate_ok(self):
    self.assertTrue(self._gate_case(self._arm))

  def test_gate_no_feedback(self):
    self.assertFalse(self._gate_case(lambda: None))

  def test_gate_first_frames_only_seed(self):
    # mid-run with no counter seen yet: the first frame seeds, the next two continue it
    self.assertFalse(self._gate_case(lambda: (self._slow(), self._fast_ctr(7))))
    self.assertFalse(self._gate_case(lambda: (self._slow(), self._fast_ctr(7), self._fast_ctr(8))))
    self.assertTrue(self._gate_case(lambda: (self._slow(), self._fast_ctr(7), self._fast_ctr(8), self._fast_ctr(9))))
    # counter 1 first does not continue a counter nobody saw
    self.assertFalse(self._gate_case(lambda: (self._slow(), self._fast_ctr(1), self._fast_ctr(2))))

  # ---- counters (layouts 3 and 4): 0 starts a run, then 1..15, next(c) = c % 15 + 1 ----
  def test_gate_restart_frame_alone_is_not_fresh(self):
    # counter 0 is the first frame of a sequence: alone it never allows DRIVE (stricter than the spec's
    # "latest continuous or counter 0"), the next continuous frame does
    self.assertFalse(self._gate_case(lambda: self._restart()))
    self.assertTrue(self._gate_case(lambda: (self._restart(), self._fast())))
    # a stuck transmitter repeating a counter-0 frame never gets there
    self.assertFalse(self._gate_case(lambda: [self._restart() for _ in range(10)]))

  def test_gate_restart_drops_freshness(self):
    # a fresh, armed stream, then counter 0: DRIVE is gone at once, even with ARMED set on the restart frame
    self.assertFalse(self._gate_case(lambda: (self._arm(), self._restart())))
    self.assertTrue(self._gate_case(lambda: (self._arm(), self._restart(), self._fast())))
    # a restart frame can never continue a pre-restart sequence: 0 then a counter that does not follow 0
    self.assertFalse(self._gate_case(lambda: (self._arm(), self._restart(), self._fast_ctr(2))))
    self.assertFalse(self._gate_case(lambda: (self._arm(), self._restart(), self._fast_ctr(0))))

  def test_gate_counter_wraps_past_zero(self):
    # 15 is followed by 1; 15 then 0 is a restart, not a continuation
    self.assertTrue(self._gate_case(lambda: (self._slow(), [self._fast_ctr(c) for c in (13, 14, 15, 1)])))
    self.assertFalse(self._gate_case(lambda: (self._slow(), [self._fast_ctr(c) for c in (12, 13, 14, 15, 0)])))
    self.assertTrue(self._gate_case(lambda: (self._slow(), [self._fast_ctr(c) for c in (12, 13, 14, 15, 0, 1)])))
    # the layout 1 wrap (15 then 0 then 1 continuing) is not one sequence: 0 restarts it
    self.assertFalse(self._gate_case(lambda: (self._slow(), [self._fast_ctr(c) for c in (14, 15, 0)])))

  def test_gate_counter_wrap_keeps_the_streak(self):
    # 15 -> 1 continues the sequence: two frames after the wrap, 25 ms apart, keep DRIVE fresh once the frame at 15 is past
    # its 48 ms. Read as a break (a 16-count or 0..15 counter), 1 would start the streak over and 2 alone is not enough
    def frames(before, after):
      self._slow()
      for c in before:
        self._fast_ctr(c)
      for c in after:
        self._advance(25000)
        self._rx(self._angle_meas_msg(0))
        self._fast_ctr(c)
    self.assertTrue(self._gate_case(lambda: frames((13, 14, 15), (1, 2))))
    self.assertFalse(self._gate_case(lambda: frames((13, 14, 15), (0, 2))))
    # one missed frame next to the wrap (1, 15 or 2) is tolerated like any other; two are a break
    for before, after, ok in (((13, 14, 15), (2, 3), True), ((12, 13, 14), (1, 2), True), ((14, 15, 1), (3, 4), True),
                              ((13, 14, 15), (3, 4), False), ((12, 13, 14), (2, 3), False), ((14, 15, 1), (4, 5), False)):
      self.assertEqual(ok, self._gate_case(lambda before=before, after=after: frames(before, after)), (before, after))

  def test_gate_counter_jump(self):
    # [F9] the receiver contract: a jumped frame (flags right) counts for nothing, either way. The last fresh
    # frame keeps its 48 ms; two continuous frames after the jump are needed before one is fresh again.
    for skipped in (2, 7, 13):
      def jumped(skipped=skipped, extra=0, gap=12000):
        self._arm()
        c = self.fb_ctr
        for _ in range(skipped + 1):
          c = angle.next_counter(c)
        for i in range(extra + 1):
          self._advance(gap)
          self._rx(self._angle_meas_msg(0))
          if i == 0:
            self._fast_ctr(c)
          else:
            self._fast()
      self.assertTrue(self._gate_case(lambda skipped=skipped: jumped(skipped, 0, 12000)), skipped)
      self.assertTrue(self._gate_case(lambda skipped=skipped: jumped(skipped, 0, 48000)), skipped)
      self.assertFalse(self._gate_case(lambda skipped=skipped: jumped(skipped, 0, 48001)), skipped)
      # the first continuous frame after the jump is not fresh either: the last fresh one is 2 x 12 ms old ...
      self.assertTrue(self._gate_case(lambda skipped=skipped: jumped(skipped, 1, 12000)), skipped)
      # ... 2 x 24 ms: still the old frame's window; 2 x 24.5 ms: past it
      self.assertTrue(self._gate_case(lambda skipped=skipped: jumped(skipped, 1, 24000)), skipped)
      self.assertFalse(self._gate_case(lambda skipped=skipped: jumped(skipped, 1, 24500)), skipped)
      # the second is fresh again, whatever the gaps
      self.assertTrue(self._gate_case(lambda skipped=skipped: jumped(skipped, 2, 24500)), skipped)

  def test_gate_one_lost_frame_is_kept(self):
    # first drive (route 00000156): the EPS drops a telemetry pair about every 4 s. One missed 0x6B2 in an
    # established sequence keeps it: the frame after the gap is fresh and renews the 48 ms window
    def lost(check_at_ms, frames=((24, 2), (36, 1), (48, 1))):
      self._arm()                                     # last fresh frame at t = 0
      c = self.fb_ctr
      t = 0
      for at, step in frames:
        if at > check_at_ms:
          break
        for _ in range(step):
          c = angle.next_counter(c)
        self._advance((at - t) * 1000)
        t = at
        self._rx(self._angle_meas_msg(0))
        self._fast_ctr(c)
      self._advance(round((check_at_ms - t) * 1000))
      self._rx(self._angle_meas_msg(0))
    for at, ok in ((24, True), (36, True), (40, True), (47.9, True), (48, True)):
      self.assertEqual(ok, self._gate_case(lambda at=at: lost(at)), at)
    # the frame after the gap carries its own 48 ms: nothing after it, gone at 24 + 48 ms
    only = ((24, 2),)
    self.assertTrue(self._gate_case(lambda: lost(72, only)))
    self.assertFalse(self._gate_case(lambda: lost(72.001, only)))
    # the last fresh frame's window still ends on time when the frame after the gap is late
    self.assertFalse(self._gate_case(lambda: lost(48.001, ((49, 2),))))
    # and a frame after the gap that comes too late does not reopen it: two continuous frames do
    self.assertFalse(self._gate_case(lambda: lost(49, ((49, 2),))))
    self.assertFalse(self._gate_case(lambda: lost(61, ((49, 2), (61, 1)))))
    self.assertTrue(self._gate_case(lambda: lost(73, ((49, 2), (61, 1), (73, 1)))))

  def test_gate_two_lost_frames_in_a_row_lapse(self):
    # a second miss straight after the first is a jump: no freshness from it, nor from a third, and the first one's
    # window runs out before two continuous frames make one fresh again
    def lost2(check_at_ms, frames):
      self._arm()
      c = self.fb_ctr
      t = 0
      for at, step in frames:
        if at > check_at_ms:
          break
        for _ in range(step):
          c = angle.next_counter(c)
        self._advance((at - t) * 1000)
        t = at
        self._rx(self._angle_meas_msg(0))
        self._fast_ctr(c)
      self._advance(round((check_at_ms - t) * 1000))
      self._rx(self._angle_meas_msg(0))
    twice = ((24, 2), (48, 2), (72, 2), (84, 1), (96, 1))
    for at, ok in ((48, True), (72, True), (72.001, False), (95.9, False), (96, True)):
      self.assertEqual(ok, self._gate_case(lambda at=at: lost2(at, twice)), at)
    # a continuous frame in between: both misses are single ones
    apart = ((24, 2), (36, 1), (60, 2), (72, 1))
    for at in (60, 72, 96):
      self.assertTrue(self._gate_case(lambda at=at: lost2(at, apart)), at)

  def test_gate_lost_frame_needs_an_established_armed_sequence(self):
    # a miss straight after a jump's first continuous frame is not kept: the frame after it would otherwise be fresh
    def after_jump():
      self._arm()                                     # last fresh frame at t = 0
      c = self.fb_ctr
      for step in (3, 1, 2, 1):
        for _ in range(step):
          c = angle.next_counter(c)
        self._advance(4000)
        self._rx(self._angle_meas_msg(0))
        self._fast_ctr(c)
      self._advance(36000)                            # 52 ms after the last fresh frame, 36 ms after the last one
      self._rx(self._angle_meas_msg(0))
    self.assertFalse(self._gate_case(after_jump))

    # nor a miss after a frame that took the permission away (ARMED 0), inside the old window or not
    def after_disarm():
      self._arm()
      self._advance(12000)
      self._rx(self._angle_meas_msg(0))
      self._fast(armed=False)
      self._advance(12000)
      self._rx(self._angle_meas_msg(0))
      self._fast_ctr(angle.next_counter(angle.next_counter(self.fb_ctr)))
    self.assertFalse(self._gate_case(after_disarm))

    # an unarmed frame ends the permission at once wherever it falls: two missed frames on, a jump
    def unarmed_jump():
      self._arm()
      self._advance(12000)
      self._rx(self._angle_meas_msg(0))
      c = self.fb_ctr
      for _ in range(3):
        c = angle.next_counter(c)
      self._fast_ctr(c, armed=False)
    self.assertFalse(self._gate_case(unarmed_jump))

  def test_gate_lost_frame_at_the_start_of_a_run_lapses(self):
    # 0 then 2: nothing is established, so the miss is a jump; 0, 1, 3 is established and kept
    self.assertFalse(self._gate_case(lambda: (self._arm(), self._restart(), self._fast_ctr(2))))
    self.assertFalse(self._gate_case(lambda: (self._arm(), self._restart(), self._fast_ctr(2), self._fast_ctr(3))))
    self.assertTrue(self._gate_case(lambda: (self._arm(), self._restart(), self._fast_ctr(1), self._fast_ctr(3))))

  def test_gate_counter_repeated(self):
    # a repeated counter is a jump: no freshness, none taken away; aged past 48 ms it is gone
    def repeated(n, gap):
      self._arm()
      for _ in range(n):
        self._advance(gap)
        self._rx(self._angle_meas_msg(0))
        self._fast_ctr(self.fb_ctr)
    for n in (1, 3):
      self.assertTrue(self._gate_case(lambda n=n: repeated(n, 48000 // n)), n)
      self.assertFalse(self._gate_case(lambda n=n: repeated(n, 48000 // n + 1)), n)

  def test_gate_restart_two_zeros(self):
    # revision 2.2: a run starts with two counter-0 frames; neither is fresh, the counter-1 frame after them is
    self.assertFalse(self._gate_case(lambda: (self._restart(), self._restart())))
    self.assertTrue(self._gate_case(lambda: (self._restart(), self._restart(), self._fast())))
    # a fresh run, then a restart of which the first zero was lost: the second zero still restarts (F11)
    self.assertFalse(self._gate_case(lambda: (self._slow(), [self._fast_ctr(c) for c in (13, 14, 15)], self._restart())))
    self.assertTrue(self._gate_case(lambda: (self._slow(), [self._fast_ctr(c) for c in (13, 14, 15)], self._restart(),
                                             self._fast())))
    # both zeros lost: the new run's 1 continues the old 15, as the spec accepts for two losses
    self.assertTrue(self._gate_case(lambda: (self._slow(), [self._fast_ctr(c) for c in (13, 14, 15, 1)])))

  def test_gate_bad_checksum(self):
    def bad():
      self._arm()
      d = bytearray(fast_bytes(angle.next_counter(self.fb_ctr), armed=False))
      d[7] ^= 0x80
      self._rx_raw(angle.FB_FAST_ADDR, bytes(d))
    # a bad frame is ignored: the good stream before it still counts
    self.assertTrue(self._gate_case(bad))

    def bad_only():
      self._slow()
      for c in (0, 1, 2, 3):
        d = bytearray(fast_bytes(c))
        d[7] ^= 0x01
        self._rx_raw(angle.FB_FAST_ADDR, bytes(d))
    self.assertFalse(self._gate_case(bad_only))

  def test_gate_flags(self):
    # ARMED = 0, REF_LATCHED = 0 or FAULT = 1 in the latest frame: no DRIVE, in sequence or not, and a
    # stream that never shows all three right never gets there
    for kw in ({"armed": False}, {"ref_latched": False}, {"fault": True}, {"armed": False, "ref_latched": False}):
      def in_seq(kw=kw):
        self._arm()
        self._fast(**kw)
      self.assertFalse(self._gate_case(in_seq), kw)

      def jumped(kw=kw):
        self._arm()
        self._fast_ctr(angle.next_counter(angle.next_counter(self.fb_ctr)), **kw)
      self.assertFalse(self._gate_case(jumped), kw)

      def recovered(kw=kw):
        # the next continuous frame with the flags right counts again
        self._arm()
        self._fast(**kw)
        self._fast()
      self.assertTrue(self._gate_case(recovered), kw)

      def stream(kw=kw):
        self._restart(**kw)
        for _ in range(5):
          self._fast(**kw)
      self.assertFalse(self._gate_case(stream), kw)

  def test_gate_stale_armed(self):
    # the latest fresh 0x6B2 no older than four 0x6B2 periods: 48 ms. Not three: the radar race's bus holds can
    # delay 0x6B2 a couple of ms past 36 ms (37.8 ms on drive 00000202)
    for age, ok in ((36001, True), (37800, True), (47900, True), (48000, True), (48001, False), (50000, False)):
      def aged(age=age):
        self._arm()
        self._rx(self._angle_meas_msg(0))
        self._advance(age)
        self._rx(self._angle_meas_msg(0))  # the wheel stays fresh
      self.assertEqual(ok, self._gate_case(aged), age)

  def test_gate_unarmed_inside_the_window(self):
    # a later frame without ARMED clears the gate at once, well inside the age window
    def f():
      self._arm()
      self._advance(12000)
      self._fast(armed=False)
    self.assertFalse(self._gate_case(f))

  def test_gate_v53_stand_down(self):
    # v5.3 (0x15) hands back on lost authority, a motor-control mode, a service mode or a refused assist set with ARMED 0
    # and REASON 8, as on a stock inhibit: ARMED 0 ends DRIVE here, nothing build-specific. Its flags ride on pages TRIM and
    # MOTOR byte 6, which this mode never reads: with every flag bit set and the 0x6B2 armed, the gate is the 0x6B2's
    self.assertGreaterEqual(angle.BUILD_ID, angle.V53_BUILD)
    self.assertFalse(self._gate_case(lambda: (self._arm(), self._fast(reason=m1.Reason.STOCK_INHIBIT, armed=False))))
    for page in (angle.Page.TRIM, angle.Page.MOTOR):
      self.assertTrue(self._gate_case(lambda p=page: (self._arm(), self._slow(page=p, payload=[0, 0, 0xFE]), self._fast())), page)
      self.assertFalse(self._gate_case(lambda p=page: (self._arm(), self._slow(page=p, payload=[0, 0, 0xFE]),
                                                       self._fast(reason=m1.Reason.STOCK_INHIBIT, armed=False))), page)

  def test_gate_reason_is_the_controllers(self):
    # the panda gates on the flags only; the controller reads REASON. Reason 12 is the exception (revision 2.5): it
    # must come with counter 0 and ARMED 0, which these continuing, armed frames break (test_gate_event_reasons); and
    # reason 10 (revision 2.5.1, R3) refuses for good (test_gate_cal_invalid_is_sticky)
    for reason in range(16):
      if reason not in (m1.Reason.CALL_GAP, m1.Reason.CAL_INVALID):
        self.assertTrue(self._gate_case(lambda r=reason: (self._slow(), [self._fast(reason=r) for _ in range(3)])), reason)

  # ---- 0x6B3: LAYOUT 4 on every frame, BUILD on IDENT, a run starts on IDENT, sticky ----
  def test_gate_no_ident(self):
    self.assertFalse(self._gate_case(lambda: [self._fast() for _ in range(3)]))
    # pages without IDENT carry no build
    for page in (angle.Page.LAW, angle.Page.LOOP, angle.Page.MOTOR, angle.Page.TRIM, angle.Page.SPEED):
      self.assertFalse(self._gate_case(lambda p=page: (self._fast(), self._slow(page=p), self._fast(), self._fast())), page)

  # ---- revision 3.2: the fast frame on 0x219 (build 0x14), 0x6B2 on 0x13; each build's frames count only on its ID ----
  def _ident(self, build):
    self._slow(payload=[build, *CAL_OF[build].to_bytes(2, "big")])

  def test_fb_ids_match_angle_py(self):
    import re
    with open(os.path.join(os.path.dirname(angle.__file__), "../../safety/modes/mazda_angle.h")) as f:
      src = f.read()
    ids = {n: int(v, 16) for n, v in re.findall(r"#define (MAZDA_ANGLE_FB\w*)\s+0x([0-9A-F]{3})U", src)}
    self.assertEqual(ids, {"MAZDA_ANGLE_FB": angle.FB_FAST_ADDRS[angle.BUILD_ID], "MAZDA_ANGLE_FB_PREV": angle.FB_FAST_ADDRS[0x13]})
    self.assertEqual((angle.FB_FAST_ADDR, angle.FB_FAST_ADDR_PREV), (0x219, 0x6B2))

  def test_v6_cal_ids_match_angle_py(self):
    # V6's car images: one list here and in mazda_angle.h, no CAL_ID twice or shared with another build's
    import re
    with open(os.path.join(os.path.dirname(angle.__file__), "../../safety/modes/mazda_angle.h")) as f:
      src = f.read()
    build = int(re.search(r"#define MAZDA_ANGLE_BUILD_V6\s+0x([0-9A-F]{2})U", src).group(1), 16)
    listed = re.search(r"#define MAZDA_ANGLE_CAL_IDS_V6\s+\{([^}]*)\}", src).group(1)
    cal_ids = tuple(int(v, 16) for v in re.findall(r"0x([0-9A-F]{4})U", listed))
    self.assertEqual((build, cal_ids), (angle.V6_BUILD, angle.CAL_IDS_V6))
    self.assertEqual(len(set(cal_ids)), len(cal_ids))
    self.assertFalse(set(cal_ids) & {angle.CAL_ID_R9G, angle.CAL_ID_R9C, angle.CAL_ID_UNFROZEN})
    self.assertFalse(set(cal_ids) & {0x205E, 0xAB6A, 0xA730, 0x7B8B, 0x0DB3})       # another public firmware's (refill_v6.sh)
    self.assertEqual(angle.FB_FAST_ADDRS[angle.V6_BUILD], 0x219)

  def test_gate_wrong_id_for_the_build(self):
    # a whole run on the other build's ID: never fresh, whether the IDENT page comes first or after the frames
    for build, wrong in ((0x16, 0x6B2), (0x15, 0x6B2), (0x14, 0x6B2), (0x13, 0x219)):
      self.assertFalse(self._gate_case(lambda b=build, w=wrong: (self._ident(b), [self._fast(addr=w) for _ in range(5)])),
                       hex(build))
      self.assertFalse(self._gate_case(lambda b=build, w=wrong: ([self._fast(addr=w) for _ in range(5)], self._ident(b),
                                                                 self._fast(addr=w))), hex(build))
      # and the right ID still works on the same sequence of events
      right = angle.FB_FAST_ADDRS[build]
      self.assertTrue(self._gate_case(lambda b=build, r=right: ([self._fast(addr=r) for _ in range(5)], self._ident(b),
                                                                self._fast(addr=r))), hex(build))

  def test_gate_other_id_ignored_once_the_build_is_known(self):
    # armed on the build's ID: the other ID's frames, well-formed, with counter 0, FAULT, ARMED 0, CAL_INVALID or a
    # malformed gap frame, take nothing away and latch nothing
    for build in angle.BUILDS:
      right = angle.FB_FAST_ADDRS[build]
      wrong = 0x219 if right == 0x6B2 else 0x6B2

      def setup(b=build, r=right, w=wrong):
        self._ident(b)
        for _ in range(3):
          self._fast(addr=r)
        c = self.fb_ctr
        for kw in ({"fault": True}, {"armed": False}, {"reason": 10, "armed": False}, {"reason": 12}, {}):
          self._rx_raw(w, fast_bytes(0, addr=w, **kw))
          self._rx_raw(w, fast_bytes(5, addr=w, **kw))
        self.fb_ctr = c
      self.assertTrue(self._gate_case(setup), hex(build))

  def test_gate_ident_restarts_a_sequence_on_the_wrong_id(self):
    # 0x6B2 frames before any IDENT build a sequence; an IDENT page naming v5.2 drops it and three 0x219 are needed
    # (the first only seeds its counter), as after any jump
    def setup(n):
      for _ in range(3):
        self._fast(addr=0x6B2)
      self._ident(0x14)
      for _ in range(n):
        self._fast(addr=0x219)
    self.assertFalse(self._gate_case(lambda: setup(0)))
    self.assertFalse(self._gate_case(lambda: setup(2)))
    self.assertTrue(self._gate_case(lambda: setup(3)))

  def test_gate_switching_id_before_ident_starts_over(self):
    # one sequence at a time: the next counter on the other ID is the first frame of a new sequence
    self.assertFalse(self._gate_case(lambda: ([self._fast(addr=0x219) for _ in range(3)], self._fast(addr=0x6B2),
                                              self._ident(0x13))))
    self.assertTrue(self._gate_case(lambda: ([self._fast(addr=0x219) for _ in range(3)], self._fast(addr=0x6B2),
                                             self._ident(0x13), self._fast(addr=0x6B2), self._fast(addr=0x6B2))))

  def test_gate_wrong_build_on_ident(self):
    # every earlier build (0x0A, 0x0C, 0x0D, 0x10 and 0x12 were driven; eps_flash updates them), 0x0E and 0x0F (never
    # shipped), 0x17 and anything after
    for build in (0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08, 0x09, 0x0A, 0x0B, 0x0C, 0x0D, 0x0E, 0x0F, 0x10, 0x11, 0x12, 0x17, 0x1A,
                  0x1C, 0x1D, 0x8A, 0x8D, 0x90, 0xFF):
      self.assertFalse(self._gate_case(lambda b=build: (self._slow(build=b), [self._fast() for _ in range(3)])), build)
      # sticky: a right build after a wrong one does not clear it, nor a wrong one after a right one
      self.assertFalse(self._gate_case(lambda b=build: (self._slow(build=b), self._slow(), [self._fast() for _ in range(3)])), build)
      self.assertFalse(self._gate_case(lambda b=build: (self._arm(), self._slow(build=b), self._fast())), build)
      # with the listed calibration or an older one
      for cal_id in (*angle.CAL_IDS_V6, angle.CAL_ID_R9G, angle.CAL_ID_R9C, 0xF272, 0xDAA2):
        payload = [build, *cal_id.to_bytes(2, "big")]
        self.assertFalse(self._gate_case(lambda p=payload: (self._slow(payload=p), [self._fast() for _ in range(3)])),
                         (hex(build), hex(cal_id)))

  def test_gate_listed_pair(self):
    # the IDENT page's (BUILD, CAL_ID) must be a listed pair (angle.FIRMWARES, mazda_angle.h mazda_angle_firmware_known)
    # r9g's CAL_ID is the V5.3 freeze's (angle.CAL_ID_R9G); V6 lists every image's (angle.CAL_IDS_V6)
    self.assertEqual(set(angle.FIRMWARES), {(0x13, 0xFA90), (0x14, 0xFA90), (0x15, angle.CAL_ID_R9G),
                                            *((0x16, c) for c in angle.CAL_IDS_V6)})
    self.assertEqual((angle.BUILDS, angle.CAL_ID, angle.CAL_ID_R9C), ((0x13, 0x14, 0x15, 0x16), angle.CAL_IDS_V6[0], 0xFA90))
    # V6 with each of its images, v5.3 with cal_target_r9g and, while cars move to it, v5.2 and v5.1 with cal_target_r9c: the
    # same layout, each build's fast frame on its own ID
    for b, c in angle.FIRMWARES:
      payload = [b, *c.to_bytes(2, "big")]
      a = angle.FB_FAST_ADDRS[b]
      self.assertTrue(self._gate_case(lambda p=payload, a=a: (self._slow(payload=p), [self._fast(addr=a) for _ in range(3)])),
                      hex(b))
      self.assertTrue(self._gate_case(lambda p=payload, a=a: ([self._fast(addr=a) for _ in range(3)], self._slow(payload=p),
                                                              self._fast(addr=a))), hex(b))
    payload = [angle.BUILD_ID, *CAL_ID.to_bytes(2, "big")]
    # the v4 bridge is gone (2026-12-16): v4 (0x11) with its own block refused on its layout 4 too, and the current build
    # only on layout 5; v4 with the current block, and the current build with v4's, are not pairs
    v4 = [0x11, *(0x13B7).to_bytes(2, "big")]
    for cross, lay in (([0x11, *CAL_ID.to_bytes(2, "big")], 4), ([angle.BUILD_ID, *(0x13B7).to_bytes(2, "big")], 5)):
      self.assertFalse(self._gate_case(lambda p=cross, y=lay: (self._slow(layout=y, payload=p), [self._fast() for _ in range(3)])))
    # v5 (0x12) with its block, on its layout: unknown
    v5 = [0x12, *(0x13B7).to_bytes(2, "big")]
    self.assertFalse(self._gate_case(lambda: (self._slow(layout=5, payload=v5), [self._fast() for _ in range(3)])))
    self.assertFalse(self._gate_case(lambda: (self._arm(), self._slow(layout=5, payload=v5), self._fast())))
    self.assertFalse(self._gate_case(lambda: (self._slow(layout=4, payload=v4), [self._fast() for _ in range(3)])))
    self.assertFalse(self._gate_case(lambda: (self._slow(layout=5, payload=v4), [self._fast() for _ in range(3)])))
    self.assertFalse(self._gate_case(lambda: (self._slow(layout=4, payload=payload), [self._fast() for _ in range(3)])))

  def test_gate_old_and_cross_pairs(self):
    # build and calibration are one check: every pair an earlier firmware had, the listed calibration on any other build
    # and any other calibration on the listed build, sticky like a wrong build
    v6 = angle.CAL_IDS_V6
    pairs = (*OLD_PAIRS, *((b, c) for b in (0x0A, 0x0C, 0x0D, 0x0E, 0x0F, 0x10, 0x11, 0x12, 0x17) for c in (*v6, angle.CAL_ID_R9G, angle.CAL_ID_R9C)),
             *((b, c) for b in angle.BUILDS for _, c in OLD_PAIRS if c != CAL_OF[b]),
             *((b, c ^ x) for b, c in angle.FIRMWARES for x in (0x0001, 0x8000, 0x0100) if (b, c ^ x) not in angle.FIRMWARES),
             # the listed calibrations on each other's builds, and r9c's block under the 3.3 CRC (cal53 with v53_en 0)
             (0x16, angle.CAL_ID_R9G), (0x16, angle.CAL_ID_R9C), *((b, c) for b in (0x13, 0x14, 0x15) for c in v6),
             (0x15, angle.CAL_ID_R9C), (0x14, angle.CAL_ID_R9G), (0x13, angle.CAL_ID_R9G), (0x15, 0xFA78),
             # 0xFA78: r9c under the 3.3 CRC; 0x16A2, 0x00C9: r9d with the superseded set_masks 0x120 and 0x130
             (0x15, 0x16A2), (0x15, 0x00C9),
             # listed while V6's S0 images and R-S2 were: only the images released for a car are
             (0x16, 0x6000), (0x16, 0x6111), (0x16, 0x6333),
             # another public firmware's, on our build numbers and later ones
             (0x14, 0x205E), (0x15, 0xAB6A), (0x16, 0xAB6A), (0x17, 0xA730), (0x18, 0x7B8B), (0x19, 0x0DB3))
    for build, cal_id in pairs:
      payload = [build, *cal_id.to_bytes(2, "big")]
      self.assertFalse(self._gate_case(lambda p=payload: (self._slow(payload=p), [self._fast() for _ in range(3)])),
                       (hex(build), hex(cal_id)))
      self.assertFalse(self._gate_case(lambda p=payload: (self._slow(payload=p), self._slow(), [self._fast() for _ in range(3)])),
                       (hex(build), hex(cal_id)))
      self.assertFalse(self._gate_case(lambda p=payload: (self._arm(), self._slow(payload=p), self._fast())),
                       (hex(build), hex(cal_id)))

  def test_gate_unknown_cal_id(self):
    # any other CAL_ID is refused like a wrong build, and sticky the same way: the revision 2.4 list (0xBC7B, 0x7010,
    # 0x083A), the spec's other v6 blocks it refuses for the car (0xC8A5, 0x5FA9, 0x0E69), a revision 2.3 build (0x4586),
    # FB0 itself (0x5636, dropped by the owner), with w_ref_max 1205 (0xEB42) and as a v7 block (0xDD5E); revision 2.6.x
    # blocks never to be flashed: R8f as v7 and v8 (0xF697, 0xCCB1), r8g (0xFC18), r8kx (0x5DEF), r5 / fd_r5 as v8 (0x862B,
    # 0x2A2D) and v7 (0xD4EE, 0x791A); r8k (0xA07B) and cal_fd_r5 (0x5F86), dropped; one bit off a dropped one, 0 and
    # 0xFFFF. On the listed build
    for build in (angle.BUILD_ID,):
      for cal_id in (0x0000, 0x150D, 0x4586, 0xBC7B, 0x7010, 0x083A, 0xC8A5, 0x5FA9, 0x0E69, 0x5F87, 0x5F06, 0xDF86, 0xF273,
                     0xF262, 0x5637, 0xD636, 0x5636, 0xEB42, 0xDD5E, 0xF697, 0xCCB1, 0xFC18, 0x5DEF, 0x862B, 0x2A2D, 0xD4EE,
                     0x791A, 0xA07A, 0xA07F, 0xA0FB, 0x207B, 0xA07B, 0x5F86, 0x7D81, 0x7D00, 0xFD80, 0x7C80, 0xFFFF):
        payload = [build, *cal_id.to_bytes(2, "big")]
        self.assertFalse(self._gate_case(lambda p=payload: (self._slow(payload=p), [self._fast() for _ in range(3)])),
                         (hex(build), hex(cal_id)))
        self.assertFalse(self._gate_case(lambda p=payload: (self._slow(payload=p), self._slow(), [self._fast() for _ in range(3)])),
                         (hex(build), hex(cal_id)))
        self.assertFalse(self._gate_case(lambda p=payload: (self._arm(), self._slow(payload=p), self._fast())),
                         (hex(build), hex(cal_id)))

  def test_gate_cal_id_only_on_ident(self):
    # bytes 5-6 are the CAL_ID on IDENT only: any value on another page is payload
    for page in (angle.Page.LAW, angle.Page.LOOP, angle.Page.MOTOR, angle.Page.TRIM, angle.Page.SPEED):
      self.assertTrue(self._gate_case(lambda p=page: (self._arm(), self._slow(page=p, payload=[0x06, 0x12, 0x34]), self._fast())), page)

  def test_gate_event_reasons(self):
    # revision 2.4: reason 12 CALL_GAP comes on a restart frame (counter 0) and reason 13 STATE_FAULT with ARMED 0:
    # neither is fresh on its own, and either ends DRIVE at once (the panda reads the flags and the counter only)
    self.assertFalse(self._gate_case(lambda: (self._arm(), self._slow(counter=0), self._fast_ctr(0, reason=12, armed=False))))
    self.assertFalse(self._gate_case(lambda: (self._arm(), self._slow(counter=0), self._fast_ctr(0, reason=12, armed=True))))
    self.assertFalse(self._gate_case(lambda: (self._arm(), self._fast(reason=13, armed=False))))
    # revision 2.6.4: reason 14 SLEW is a latched fault like 3, 4, 5 and 9 (FAULT 1, ARMED 0)
    for reason in (3, 4, 5, 9, 14):
      self.assertFalse(self._gate_case(lambda r=reason: (self._arm(), self._fast(reason=r, fault=True, armed=False))), reason)
    # a well-formed reason-12 frame (counter 0, ARMED 0) is a restart like any other: the run after it is fresh again,
    # after one or many of them (revision 2.5: the number of counter-0 frames is never counted)
    for zeros in (1, 2, 101):
      def gaps(zeros=zeros):
        self._arm()
        for _ in range(zeros):
          self._slow(counter=0)
          self._fast_ctr(0, reason=12, armed=False)
        [self._fast() for _ in range(2)]
      self.assertTrue(self._gate_case(gaps), zeros)

  def test_gate_gap_frame_breaking_the_rule_is_sticky(self):
    # revision 2.5: every reason-12 0x6B2 has counter 0 and ARMED 0. One with ARMED 1 or another counter is a firmware
    # this mode does not speak: no DRIVE for good, even after a clean run (as a wrong build)
    for ctr, armed in ((0, True), (1, False), (5, False), (5, True), (15, False)):
      def bad(ctr=ctr, armed=armed):
        self._arm()
        self._slow(counter=ctr, page=angle.Page.IDENT if ctr == 0 else angle.Page.LOOP)
        self._fast_ctr(ctr, reason=12, armed=armed)
        self._restart()
        [self._fast() for _ in range(3)]
      self.assertFalse(self._gate_case(bad), (ctr, armed))

  def test_gate_cal_invalid_is_sticky(self):
    # revision 2.5.1, receiver rule R3: any good 0x6B2 with reason 10 CAL_INVALID, whatever FAULT says, refuses DRIVE for
    # good: the EPS keeps it until power-off. The EPS sends it with FAULT 0 and ARMED 0; the latch holds even after a
    # clean run that says otherwise, on a restart frame too
    for ctr, fault, armed in ((None, False, False), (None, True, False), (None, False, True), (0, False, False), (0, True, False)):
      def bad(ctr=ctr, fault=fault, armed=armed):
        self._arm()
        if ctr is None:
          self._fast(reason=10, fault=fault, armed=armed)
        else:
          self._slow(counter=0)
          self._fast_ctr(0, reason=10, fault=fault, armed=armed)
        self._restart()
        [self._fast() for _ in range(3)]
      self.assertFalse(self._gate_case(bad), (ctr, fault, armed))

    # a bad checksum is not a frame: ignored
    def bad_checksum():
      self._arm()
      dat = bytearray(fast_bytes(angle.next_counter(self.fb_ctr), reason=10, armed=False))
      dat[7] ^= 0xFF
      self._rx_raw(angle.FB_FAST_ADDR, bytes(dat))
      self._fast()
    self.assertTrue(self._gate_case(bad_checksum))

  def test_gate_build_byte_only_on_ident(self):
    # byte 4 is payload on every other page: any value there is fine
    for page in (angle.Page.LAW, angle.Page.LOOP, angle.Page.MOTOR, angle.Page.TRIM, angle.Page.SPEED):
      self.assertTrue(self._gate_case(lambda p=page: (self._arm(), self._slow(page=p, payload=[0x01, 0xFF, 0x80]), self._fast())), page)

  def test_gate_wrong_layout(self):
    for layout in (0, 1, 2, 3, 6, 15):  # 3: revision 2.2 (4: the v4 bridge, test_gate_listed_pair)
      for page in (angle.Page.IDENT, angle.Page.LOOP):
        def wrong(layout=layout, page=page):
          self._arm()
          self._slow(layout=layout, page=page)
          self._slow()
          self._fast()
        self.assertFalse(self._gate_case(wrong), (layout, page))
    # a layout 1 frame as the revision 1 EPS sends it: LAYOUT 1 | ctr, BUILD 0x01 in byte 1
    layout1 = fb_frame(angle.FB_SLOW_ADDR, [0x13, 0x01, 0x7F, 0, 0, 0, 0])
    self.assertFalse(self._gate_case(lambda: (self._arm(), self._rx_raw(angle.FB_SLOW_ADDR, layout1), self._fast())))

  def test_gate_run_starts_on_ident(self):
    # the first 0x6B3 of a run (counter 0) must be IDENT: any other page is a firmware this mode does not speak
    for page in (angle.Page.LAW, angle.Page.LOOP, angle.Page.MOTOR, angle.Page.TRIM, angle.Page.SPEED):
      def non_ident_first(page=page):
        self._arm()
        self._rx_raw(angle.FB_SLOW_ADDR, slow_bytes(0, page))
        self._fast_ctr(0)
        self._slow(counter=1, page=angle.Page.LOOP)
        self._fast()
        self._fast()
      self.assertFalse(self._gate_case(non_ident_first), page)
    # IDENT first is fine, and so is another page from counter 1 on
    self.assertTrue(self._gate_case(lambda: (self._arm(), self._restart(), self._fast(), self._fast())))
    self.assertTrue(self._gate_case(lambda: (self._arm(), self._slow(counter=1, page=angle.Page.LAW), self._fast())))

  def test_gate_unknown_page(self):
    # page 7 does not exist in layout 5, whatever the build
    for build in angle.BUILDS:
      a = angle.FB_FAST_ADDRS[build]
      self.assertFalse(self._gate_case(lambda b=build, a=a: (self._slow(build=b), [self._fast(addr=a) for _ in range(3)],
                                                             self._slow(page=7), self._fast(addr=a))), build)

  def _limit_run(self, build, before_ident=False, after=True):
    """A run of build: (a LIMIT page before its IDENT page, a run joined late), the IDENT page and three 0x6B2, then (a LIMIT
    page, then) a LAW page and one more 0x6B2."""
    a = angle.FB_FAST_ADDRS[build]
    if before_ident:
      self._fast_ctr(7, addr=a)
      self._slow(page=angle.Page.LIMIT, payload=V6_LIMIT)
    self._slow(build=build)
    for _ in range(3):
      self._fast(addr=a)
    if after:
      self._slow(page=angle.Page.LIMIT, payload=V6_LIMIT)
    self._fast(addr=a)
    self._slow(page=angle.Page.LAW)
    self._fast(addr=a)

  def test_gate_limit_page_only_from_v6(self):
    # V6's LIMIT page (6, mazda_angle.h MAZDA_ANGLE_PAGE_LIMIT): a status frame from a run whose IDENT page named V6, and from
    # one no IDENT page has named yet (a run joined late, its IDENT decides, as the controller's PAGES_ANY_BUILD); from a
    # build before V6 a firmware this mode does not speak (sticky). Nothing here reads its content
    self.assertEqual(angle.Page.LIMIT, 6)
    for build in angle.BUILDS:
      self.assertEqual(self._gate_case(lambda b=build: self._limit_run(b)), build == angle.V6_BUILD, build)
      self.assertTrue(self._gate_case(lambda b=build: self._limit_run(b, before_ident=True, after=False)), build)
      self.assertEqual(self._gate_case(lambda b=build: self._limit_run(b, before_ident=True)), build == angle.V6_BUILD, build)
    # any payload from V6
    for payload in ([0, 0, 0], [0xFF, 0xFF, 0xFF], [10, 68, 0x40]):
      self.assertTrue(self._gate_case(lambda p=payload: (self._arm(), self._slow(page=angle.Page.LIMIT, payload=p), self._fast())),
                      payload)
    # nor is V6's SPEED page bit 21 (LAW_SUSPECT) read, alone or with any other bits: it is for the driver, the EPS goes on steering
    for payload in ([0x20, 0, 0], [0x30, 0xFF, 0xFF], [0x24, 0x90, 0x90]):
      self.assertTrue(self._gate_case(lambda p=payload: (self._arm(), self._slow(page=angle.Page.SPEED, payload=p), self._fast())), payload)
    # layout 5 only, and never a run's first frame
    for layout in (0, 4, 6, 15):
      self.assertFalse(self._gate_case(lambda lay=layout: (self._arm(), self._slow(page=angle.Page.LIMIT, payload=V6_LIMIT, layout=lay),
                                                           self._fast())), layout)
    self.assertFalse(self._gate_case(lambda: (self._arm(), self._slow(page=angle.Page.LIMIT, payload=V6_LIMIT, counter=0),
                                              [self._fast() for _ in range(3)])))
    # the latest IDENT page decides: V6 after v5.3 allows it again, v5.3 after V6 refuses it

    def switch(first, second):
      self._limit_run(first, after=False)
      self._limit_run(second)
    self.assertTrue(self._gate_case(lambda: switch(0x15, angle.V6_BUILD)))
    self.assertFalse(self._gate_case(lambda: switch(angle.V6_BUILD, 0x15)))

  def test_gate_trim_page_is_a_status_frame(self):
    # v5.2 (0x14) THETA trim on page 4 (TBAR's old id): a status frame like any page up to SPEED, for logs only. The panda
    # does not keep a cadence per build: page 4 from 0x13 is the controller's protocol error (angle.py PAGE_CYCLES)
    for counts, learn in ((0, 0), (4096, 1), (-4096 & 0xFFFF, 1), (0x1234, 0)):
      payload = [counts >> 8, counts & 0xFF, learn]
      self.assertTrue(self._gate_case(lambda p=payload: (self._arm(), self._slow(page=angle.Page.TRIM, payload=p), self._fast())),
                      payload)

  def test_gate_v53_speed_first_and_measurement_pages(self):
    # revision 3.3 changes S and M (no code here: this mode reads no page content, only the layout, the page number and "a run
    # starts on IDENT"): a run whose first counter-1 0x6B3 is SPEED (with bit 20 AUTH_HELD set), and TRIM pages with SET 11-15 (a
    # measurement page, flags on or off), leave the build accepted and the gate open
    def speed_first():
      self._restart()
      self._restart()
      self._slow(counter=1, page=angle.Page.SPEED, payload=[0x10, 0x28, 0x28])
      self._fast_ctr(1)
      self._fast()
    self.assertTrue(self._gate_case(speed_first))
    for sel in range(11, 16):
      for flags in (0x00, 0xE0):
        payload = [0x80, 0x01, flags | sel << 1 | 1]
        self.assertTrue(self._gate_case(lambda p=payload: (self._arm(), self._slow(page=angle.Page.TRIM, payload=p), self._fast(),
                                                           self._slow(page=angle.Page.LAW), self._fast())), payload)

  def test_gate_status_bad_checksum_ignored(self):
    d = bytearray(slow_bytes(3, build=0x01))
    d[7] ^= 1
    self.assertTrue(self._gate_case(lambda: (self._arm(), self._rx_raw(angle.FB_SLOW_ADDR, bytes(d)), self._fast())))
    d2 = bytearray(slow_bytes())
    d2[7] ^= 1
    self.assertFalse(self._gate_case(lambda: (self._rx_raw(angle.FB_SLOW_ADDR, bytes(d2)), [self._fast() for _ in range(3)])))

  def test_gate_wrong_bus_or_length(self):
    for bus in (1, 2):
      def other_bus(bus=bus):
        self._rx_raw(angle.FB_SLOW_ADDR, slow_bytes(), bus)
        for c in (0, 1, 2, 3):
          self._rx_raw(angle.FB_FAST_ADDR, fast_bytes(c), bus)
      self.assertFalse(self._gate_case(other_bus), bus)

    def short():
      self._slow()
      for c in (0, 1, 2, 3):
        self._rx_raw(angle.FB_FAST_ADDR, fast_bytes(c)[:7])
    self.assertFalse(self._gate_case(short))

    def short_status():
      self._rx_raw(angle.FB_SLOW_ADDR, slow_bytes()[:7])
      for _ in range(3):
        self._fast()
    self.assertFalse(self._gate_case(short_status))

  def test_gate_closing_frame(self):
    # revision 2.1: the tick ARMED falls on sends a frame at once, off the 12 ms divider and continuous
    # (next counter). Received 4 ms after the last armed frame, it ends DRIVE on that frame.
    def closing(dt):
      self._arm()
      self._advance(dt)
      self._rx(self._angle_meas_msg(0))
      self._fast(armed=False, reason=angle.Reason.STOCK_INHIBIT)
    for dt in (4000, 8000, 12000):
      self.assertFalse(self._gate_case(lambda dt=dt: closing(dt)), dt)
    # the frame that follows it 12 ms later (divider restarted) is not armed either; the run then ends or
    # resumes with counter 0, which is not fresh alone
    self.assertFalse(self._gate_case(lambda: (closing(4000), self._advance(12000), self._fast(armed=False))))
    self.assertFalse(self._gate_case(lambda: (closing(4000), self._advance(240000), self._rx(self._angle_meas_msg(0)),
                                              self._restart())))
    # a fault closing frame (FAULT = 1, ARMED = 0) the same
    self.assertFalse(self._gate_case(lambda: (self._arm(), self._advance(4000), self._fast(armed=False, fault=True))))

  def test_gate_refused_closing_frame(self):
    # a closing 0x6B2 can_transmit refused never reaches the panda: the last armed frame keeps DRIVE for its
    # 48 ms and no longer (protocol_m1.md 3.3; the EPS itself needs a STANDBY after any disarm)
    for age, ok in ((4000, True), (48000, True), (48001, False)):
      def refused(age=age):
        self._arm()
        self._advance(age)
        self._rx(self._angle_meas_msg(0))
      self.assertEqual(ok, self._gate_case(refused), age)
    # the next frame that does arrive is one missed frame on: armed and inside the last armed frame's 48 ms it
    # is fresh (the EPS cannot have re-armed without a STANDBY), past them it reopens nothing, and it ends DRIVE
    # at once if it is not armed

    def after(armed, age):
      self._arm()
      self._advance(age)
      self._rx(self._angle_meas_msg(0))
      self._fast_ctr(angle.next_counter(angle.next_counter(self.fb_ctr)), armed=armed)
    self.assertFalse(self._gate_case(lambda: after(False, 24000)))
    self.assertTrue(self._gate_case(lambda: after(True, 24000)))
    self.assertFalse(self._gate_case(lambda: after(True, 48001)))

  def test_gate_meas_freshness(self):
    for age, ok in ((50000, True), (50001, False)):
      def aged(age=age):
        self._rx(self._angle_meas_msg(0))
        self._advance(age)
        self._arm()
      self.assertEqual(ok, self._gate_case(aged), age)

  def test_gate_speed_freshness(self):
    # [ERRATA E4] 0x202 is the EPS's speed too: DRIVE only on a 0x202 at most 50 ms old (MAZDA_ANGLE_SPEED_MAX_AGE)
    for age, ok in ((0, True), (10000, True), (50000, True), (50001, False), (1000000, False)):
      def aged(age=age):
        self._rx(self._speed_msg(20))
        self._advance(age)
        self._rx(self._angle_meas_msg(0))
        self._arm()
      self.assertEqual(ok, self._gate_case(aged, speed_fresh=False), age)

  def test_gate_speed_age_is_drive_only(self):
    # STANDBY steers nothing and is still the way back: it goes out on a stale speed
    self.auto_fb = False
    self._reset_speed_measurement(20)
    self.safety.set_controls_allowed(True)
    self._advance(200000)
    self._rx(self._angle_meas_msg(0))
    self._arm()
    self.assertTrue(self._standby(0, increment_timer=False))
    self.assertFalse(self._drive(0, increment_timer=False))
    self._rx(self._speed_msg(20))
    self.assertTrue(self._drive(0, increment_timer=False))

  def test_gate_no_speed_ever(self):
    self.auto_fb = False
    self.safety.set_controls_allowed(True)
    self._rx(self._angle_meas_msg(0))
    self._arm()
    self.assertFalse(self._drive(0, increment_timer=False))
    self._rx(self._speed_msg(0))
    self.assertTrue(self._drive(0, increment_timer=False))

  def test_speed_age_define(self):
    with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "../modes/mazda_angle.h")) as f:
      self.assertIn("#define MAZDA_ANGLE_SPEED_MAX_AGE 50000U", f.read())

  def test_gate_no_meas_ever(self):
    # fresh feedback, but no 0x082 since the mode was set: no DRIVE (the rx check would also be missing)
    self.auto_fb = False
    self._reset_speed_measurement(20)
    self.safety.set_controls_allowed(True)
    self._arm()
    self.assertFalse(self._drive(0, increment_timer=False))
    self._rx(self._angle_meas_msg(0))
    self.assertTrue(self._drive(0, increment_timer=False))

  def test_meas_bad_checksum_ignored(self):
    self._reset_angle_measurement(10.)
    self._rx_raw(0x082, steer_bytes(500, 1, bad_checksum=True))
    self.assertEqual(100, self.safety.get_angle_meas_min())
    self.assertEqual(100, self.safety.get_angle_meas_max())

  def test_feedback_absence_is_not_an_rx_fault(self):
    # every rx check fresh, no 0x6B2 / 0x6B3 at all for seconds: the mode stays valid and engaged
    self.safety.set_controls_allowed(True)
    for _ in range(300):
      self._advance(10000)
      self.safety.set_rx_checks_received(-1, 0)
      self.safety.safety_tick()
    self.assertTrue(self.safety.safety_config_valid())
    self.assertFalse(self.safety.get_safety_rx_checks_invalid())
    self.assertTrue(self.safety.get_controls_allowed())

  def test_steer_angle_is_an_rx_check(self):
    cfg = libsafety_py.libsafety.safety_a.setup.current_safety_config
    addrs = {cfg.rx_checks[i].msg[0].addr for i in range(self.safety.get_rx_checks_len())}
    self.assertIn(0x082, addrs)
    self.assertNotIn(angle.FB_FAST_ADDR, addrs)
    self.assertNotIn(angle.FB_SLOW_ADDR, addrs)

  # ---- frame hygiene: every reject path ----
  def _hygiene(self, **kw):
    self.setUp()
    self._reset_speed_measurement(20)
    self._reset_angle_measurement(0)
    self.safety.set_controls_allowed(True)
    self.safety.set_desired_angle_last(0)
    self._arm()
    self._rx(self._angle_meas_msg(0))
    return self._tx(self._frame(angle_frame(1, kw.pop("mode", angle.MODE_DRIVE), 0, **kw)))

  def test_hygiene(self):
    self.assertTrue(self._hygiene())
    self.assertTrue(self._hygiene(mode=angle.MODE_STANDBY))
    cases = [{"req": r} for r in (0x000, 0x7FF, 0x801, 0xFFF)]
    cases += [{"marker": m} for m in range(16) if m != 5]
    cases += [{"mode": m} for m in (0, 3)]
    cases += [{"reserved": r} for r in range(1, 16)]
    cases += [{"b2": b} for b in (0x01, 0x08, 0x80, 0xFF)]
    cases += [{"p7": p} for p in (1, 2, 3)]
    cases += [{"pc": p} for p in (1, 2, 3)]
    cases += [{"p13": 1}]
    cases += [{"low": low} for low in range(1, 8)]
    for kw in cases:
      self.assertFalse(self._hygiene(**kw), kw)
    for chk in range(256):
      good = angle_frame(1, angle.MODE_DRIVE, 0)[7]
      self.assertEqual(chk == good, self._hygiene(chk=chk), chk)

  def test_golden_frames(self):
    with open(os.path.join(GOLDEN, "frames_m1.json")) as f:
      frames = json.load(f)
    for g in frames:
      valid = (g["checksum_ok"] and g["mode"] in (1, 2) and g["req"] == 0x800 and g["marker"] == 5 and g["reserved"] == 0
               and g["pc"] == 0 and g["p13"] == 0)
      self.setUp()
      self._reset_speed_measurement(0)
      target = g["target_01deg"]
      wheel = int(np.clip(target, -angle.PANDA_MAX_ANGLE, angle.PANDA_MAX_ANGLE))
      self._reset_angle_measurement(wheel / 10.)
      self.safety.set_controls_allowed(True)
      self.safety.set_desired_angle_last(target)
      self._arm()
      self._rx(self._angle_meas_msg(wheel / 10.))
      ok = valid and abs(target) <= angle.PANDA_MAX_ANGLE
      self.assertEqual(ok, self._tx(self._frame(bytes.fromhex(g["hex"]))), g["name"])

  def test_torque_frames_rejected(self):
    with open(os.path.join(GOLDEN, "logged_243.json")) as f:
      logged = json.load(f)
    self.safety.set_controls_allowed(True)
    self._reset_angle_measurement(0)
    for g in logged:
      self.assertFalse(self._tx(self._frame(bytes.fromhex(g["hex"]))), g["hex"])
    for torque in (-100, 0, 100):
      self.assertFalse(self._tx(self.packer.make_can_msg_safety("CAM_LKAS", 0, {"LKAS_REQUEST": torque, "BIT_1": 1})))

  # ---- [F8] the 0x243 counter: never the one the EPS saw last ----
  def _counter_setup(self):
    self._reset_speed_measurement(20)
    self._reset_angle_measurement(0)
    self.safety.set_controls_allowed(True)
    self.safety.set_desired_angle_last(0)
    self._arm()
    self._rx(self._angle_meas_msg(0))

  def test_counter_repeat_blocked(self):
    for first, second in ((angle.MODE_STANDBY, angle.MODE_STANDBY), (angle.MODE_STANDBY, angle.MODE_DRIVE),
                          (angle.MODE_DRIVE, angle.MODE_DRIVE), (angle.MODE_DRIVE, angle.MODE_STANDBY)):
      self.setUp()
      self._counter_setup()
      self.assertTrue(self._tx(self._frame(angle_frame(5, first, 0))))     # the first frame: nothing to repeat
      self.assertFalse(self._tx(self._frame(angle_frame(5, second, 0))), (first, second))
      # a blocked frame never reached the EPS: the counter to avoid is still 5
      self.assertFalse(self._tx(self._frame(angle_frame(5, second, 0))), (first, second))
      self.assertTrue(self._tx(self._frame(angle_frame(6, second, 0))), (first, second))
      self.assertTrue(self._tx(self._frame(angle_frame(5, second, 0))), (first, second))

  def test_counter_not_set_by_refused_frames(self):
    # a frame refused for any other reason (here a gate violation) does not move the counter either
    self._counter_setup()
    self.assertTrue(self._tx(self._frame(angle_frame(3, angle.MODE_STANDBY, 0))))
    self.assertFalse(self._tx(self._frame(angle_frame(4, angle.MODE_DRIVE, 5000))))
    self.assertTrue(self._tx(self._frame(angle_frame(4, angle.MODE_DRIVE, 0))))

  def test_counter_follows_the_forwarded_camera(self):
    # openpilot not steering: the camera's 0x243 goes to the EPS, and openpilot's first frame after taking over
    # must not repeat its counter (the EPS's stock parser flags a repeat)
    self._counter_setup()
    self.safety.set_controls_allowed(False)
    self.safety.set_controls_allowed_lateral(False)
    for ctr in (1, 2, 7):
      self._rx_raw(0x243, angle_frame(ctr, 0, 0, req=0x800, marker=8), bus=2)
      self.assertEqual(0, self.safety.safety_fwd_hook(2, 0x243))
    self.safety.set_controls_allowed(True)
    self.assertFalse(self._tx(self._frame(angle_frame(7, angle.MODE_STANDBY, 0))))
    self.assertTrue(self._tx(self._frame(angle_frame(8, angle.MODE_STANDBY, 0))))
    # steering: the camera's frames are blocked, so they no longer set the counter
    self._rx_raw(0x243, angle_frame(9, 0, 0, req=0x800, marker=8), bus=2)
    self.assertNotEqual(0, self.safety.safety_fwd_hook(2, 0x243))
    self.assertTrue(self._tx(self._frame(angle_frame(9, angle.MODE_STANDBY, 0))))

  # ---- reset after a violation ----
  def test_violation_resets_to_the_wheel(self):
    self._reset_speed_measurement(20)
    self._reset_angle_measurement(30.)
    self.safety.set_controls_allowed(True)
    self.safety.set_desired_angle_last(300)
    self.assertTrue(self._drive(300))
    self.assertTrue(self._drive(301))
    # a gate violation: the next DRIVE must start at the wheel, not at the last target
    self.auto_fb = False
    self._advance(60000)
    self._rx(self._angle_meas_msg(-20.))
    for _ in range(MAX_SAMPLE_VALS):
      self._rx(self._angle_meas_msg(-20.))
    self.assertFalse(self._drive(301, increment_timer=False))
    self.auto_fb = True
    self.assertFalse(self._drive(301))
    self.assertTrue(self._drive(-200))

  def test_hygiene_violation_resets_to_the_wheel(self):
    self._reset_speed_measurement(20)
    self._reset_angle_measurement(-15.)
    self.safety.set_controls_allowed(True)
    self.safety.set_desired_angle_last(200)
    self._arm()
    self._rx(self._angle_meas_msg(-15.))
    self.assertFalse(self._tx(self._frame(angle_frame(1, angle.MODE_DRIVE, 200, reserved=1))))
    self.assertFalse(self._drive(200))
    self.assertTrue(self._drive(-150))


class TestMazdaAngleSafety(MazdaAngleBase):
  pass


class TestMazdaAngleLongSafety(unittest.TestCase):
  """Alpha long (the radar race) on the angle EPS: the race rx checks plus 0x082 and 0x215, the race slot, and the
  same angle rules (TestMazdaRadarRaceSafety in test_mazda.py covers the race itself, which the angle bit does not touch)."""
  PARAM = tm.RACE | ANGLE

  def setUp(self):
    self.safety = libsafety_py.libsafety
    self.safety.set_safety_hooks(CarParams.SafetyModel.mazda, self.PARAM)
    self.safety.init_tests()

  def test_long_rx_checks(self):
    cfg = self.safety.safety_a.setup.current_safety_config
    addrs = {cfg.rx_checks[i].msg[0].addr for i in range(self.safety.get_rx_checks_len())}
    self.assertEqual({0x21c, 0x09d, 0x240, 0x202, 0x165, 0x21b, 0x082, 0x215}, addrs)

  def test_race_slot_offered(self):
    slot = self.safety.safety_race_slot()
    self.assertNotEqual(libsafety_py.ffi.NULL, slot)
    self.assertEqual((0x21b, 0, 20000), (slot.addr, slot.bus, slot.period_us))

  def test_race_builds_with_angle(self):
    packer = CANPackerSafety("mazda_2017")
    self.safety.set_controls_allowed(True)
    op = tm.race_accel_msg(packer, 0.75)
    self.assertTrue(self.safety.safety_tx_hook(op))
    built, dat = tm.race_build(self.safety, tm.race_radar_msg(packer, ctr=3), op)
    self.assertTrue(built)
    self.assertEqual(4, dat[6] & 0xF)

  def test_angle_rules_apply(self):
    def rx(addr, dat):
      return self.safety.safety_rx_hook(libsafety_py.make_CANPacket(addr, 0, dat))

    def tx(dat):
      return self.safety.safety_tx_hook(libsafety_py.make_CANPacket(0x243, 0, dat))
    self.safety.set_controls_allowed(True)
    for i in range(MAX_SAMPLE_VALS):
      rx(0x082, steer_bytes(0, i))
      rx(0x202, bytes(8))
    self.assertTrue(tx(angle_frame(0, angle.MODE_STANDBY, 0)))
    self.assertFalse(tx(angle_frame(1, angle.MODE_DRIVE, 0)))  # no feedback yet
    rx(angle.FB_SLOW_ADDR, slow_bytes(0))
    rx(angle.FB_FAST_ADDR, fast_bytes(0))
    self.assertFalse(tx(angle_frame(1, angle.MODE_DRIVE, 0)))  # a restart frame alone
    rx(angle.FB_FAST_ADDR, fast_bytes(1))
    self.assertTrue(tx(angle_frame(2, angle.MODE_DRIVE, 0)))
    self.assertFalse(tx(bytes.fromhex("b9a0002002000023")))  # a torque frame


class TestMazdaAngleTeardownSafety(unittest.TestCase):
  """Alpha long by radar teardown on the angle EPS (interface.py sets LONG and ANGLE together): the teardown's rx checks
  and TX list plus 0x082 and 0x215, no race slot, and the same angle rules."""
  PARAM = MazdaSafetyFlags.EPS_HW | MazdaSafetyFlags.LONG | ANGLE

  def setUp(self):
    self.safety = libsafety_py.libsafety
    self.safety.set_safety_hooks(CarParams.SafetyModel.mazda, self.PARAM)
    self.safety.init_tests()

  def test_rx_checks(self):
    cfg = self.safety.safety_a.setup.current_safety_config
    addrs = {cfg.rx_checks[i].msg[0].addr for i in range(self.safety.get_rx_checks_len())}
    self.assertEqual({0x09d, 0x240, 0x202, 0x165, 0x082, 0x215}, addrs)

  def test_teardown_tx_list(self):
    tester_present = libsafety_py.make_CANPacket(0x764, 0, bytes.fromhex("023e800000000000"))
    self.assertTrue(self.safety.safety_tx_hook(tester_present))

  def test_no_race_slot(self):
    self.assertEqual(libsafety_py.ffi.NULL, self.safety.safety_race_slot())

  test_angle_rules_apply = TestMazdaAngleLongSafety.test_angle_rules_apply


class TestMazdaTorqueConfigRejectsAngle(unittest.TestCase):
  """Every torque configuration refuses every angle frame: the marker never reaches a stock EPS."""

  def test_torque_ignores_wheel_speeds(self):
    # P4 is the angle configs' alone: a torque configuration neither checks 0x215 nor reacts to it
    safety = libsafety_py.libsafety
    packer = CANPackerSafety("mazda_2017")
    for param in TORQUE_PARAMS:
      safety.set_safety_hooks(CarParams.SafetyModel.mazda, param)
      safety.init_tests()
      cfg = safety.safety_a.setup.current_safety_config
      self.assertNotIn(0x215, {cfg.rx_checks[i].msg[0].addr for i in range(safety.get_rx_checks_len())})
      safety.safety_rx_hook(packer.make_can_msg_safety("ENGINE_DATA", 0, {"SPEED": 72.}))
      safety.set_controls_allowed(True)
      safety.safety_rx_hook(packer.make_can_msg_safety("WHEEL_SPEEDS", 0, {w: 150. for w in ("FL", "FR", "RL", "RR")}))
      self.assertTrue(safety.get_controls_allowed(), param)

  def test_angle_frames_rejected(self):
    safety = libsafety_py.libsafety
    for param in TORQUE_PARAMS:
      safety.set_safety_hooks(CarParams.SafetyModel.mazda, param)
      safety.init_tests()
      safety.set_controls_allowed(True)
      for mode in (1, 2):
        for target in (-4700, -1, 0, 1, 4700):
          frame = angle_frame(0, mode, target)
          self.assertFalse(safety.safety_tx_hook(libsafety_py.make_CANPacket(0x243, 0, frame)), (param, mode, target))
      # and the marker bits alone, on a zero-torque frame otherwise as openpilot sends it
      for p8_low in (1 << 8, 1 << 6, 1 << 2, 1):
        d = bytearray.fromhex("08000020000000ff")
        p8 = 0x800 | p8_low
        d[3] = p8 >> 6
        d[4] = (p8 & 0x3F) << 2
        d[7] = angle.lkas_checksum(d)
        self.assertFalse(safety.safety_tx_hook(libsafety_py.make_CANPacket(0x243, 0, bytes(d))), (param, p8_low))

  def test_torque_config_counter_unchecked(self):
    # the 0x243 counter rule is the angle mode's: a torque configuration passes a repeated counter as before
    safety = libsafety_py.libsafety
    packer = CANPackerSafety("mazda_2017")
    for param in TORQUE_PARAMS:
      safety.set_safety_hooks(CarParams.SafetyModel.mazda, param)
      safety.init_tests()
      safety.set_controls_allowed(True)
      for _ in range(3):
        msg = packer.make_can_msg_safety("CAM_LKAS", 0, {"LKAS_REQUEST": 0, "BIT_1": 1, "CTR": 4})
        self.assertTrue(safety.safety_tx_hook(msg), param)
      self.assertFalse(safety.safety_a.state.mazda_angle_tx_ctr_seen)

  def test_torque_config_ignores_angle_inputs(self):
    # 0x6B2 / 0x6B3 / 0x082 change no torque-config state that a decision reads (and the fixture
    # in test_mazda_angle_torque_unchanged.py pins every decision)
    safety = libsafety_py.libsafety
    for param in TORQUE_PARAMS:
      safety.set_safety_hooks(CarParams.SafetyModel.mazda, param)
      safety.init_tests()
      safety.safety_rx_hook(libsafety_py.make_CANPacket(0x082, 0, steer_bytes(1234)))
      safety.safety_rx_hook(libsafety_py.make_CANPacket(0x202, 0, bytes([0, 0, 0x10, 0, 0, 0, 0, 0])))
      self.assertEqual(0, safety.get_angle_meas_max())
      # every configuration samples ENGINE_DATA's speed (the race reads it); only the angle mode times it
      self.assertFalse(safety.safety_a.state.mazda_angle_speed_seen)
      self.assertFalse(safety.safety_a.state.mazda_angle_meas_seen)
      cfg = safety.safety_a.setup.current_safety_config
      addrs = {cfg.rx_checks[i].msg[0].addr for i in range(safety.get_rx_checks_len())}
      self.assertNotIn(0x082, addrs)


@unittest.skipUnless(os.path.isfile(os.path.join(SPEC, "consts.py")), "the eps_angle spec is not checked out beside this repo")
class TestSpecRow(unittest.TestCase):
  """The panda row is the spec's (consts.panda_row) and the EPS's clamp and jump rows are never tighter."""

  @classmethod
  def setUpClass(cls):
    import importlib.util
    spec = importlib.util.spec_from_file_location("eps_angle_consts", os.path.join(SPEC, "consts.py"))
    assert spec is not None and spec.loader is not None
    cls.C = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(cls.C)

  def test_row_equal(self):
    row = self.C.panda_row()
    self.assertEqual(row["slip_factor"], angle.PANDA_SLIP_FACTOR)
    self.assertEqual(row["steer_ratio"], angle.PANDA_STEER_RATIO)
    self.assertEqual(row["wheelbase"], angle.PANDA_WHEELBASE)
    self.assertEqual(row["max_angle"], angle.PANDA_MAX_ANGLE)
    self.assertEqual(row["frequency"], angle.PANDA_FREQUENCY)
    self.assertEqual(row["angle_deg_to_can"], angle.DEG_TO_CAN)
    with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "../modes/mazda_angle.h")) as f:
      src = f.read()
    self.assertIn(f".slip_factor = {row['slip_factor']!r}f,", src)
    self.assertIn(f".steer_ratio = {row['steer_ratio']}f,", src)
    self.assertIn(f".wheelbase = {row['wheelbase']}f,", src)
    self.assertIn(f"#define MAZDA_ANGLE_MAX          {row['max_angle']}", src)

  def test_cap_lock_taper(self):
    # revision 2.5 (owner 2026-12-07): cap 470 deg = the panda's max_angle, lock 484 deg, the EPS's taper reaching zero at
    # the cap (not LOCK - 50); this side never targets past the cap, so the taper's zero is where the target ends
    self.assertEqual((self.C.CAP_DEG, self.C.LOCK_DEG, self.C.TAPER_ZERO_DEG), (470, 484, 470))
    self.assertEqual(self.C.CAP_DEG * 10, angle.PANDA_MAX_ANGLE)
    self.assertEqual(self.C.LOCK_DEG, angle.WHEEL_LOCK_DEG)

  def test_limits_equal(self):
    for v in np.linspace(0, 45, 451):
      self.assertEqual(self.C.panda_angle_limits(v), panda_angle_limits(v), v)

  def test_eps_rows_never_tighter(self):
    clamp, jump = self.C.gen_clamp_and_jump()
    for r in range(len(clamp)):
      a_can, d_can = panda_angle_limits(self.C.eps_speed_to_panda_floor_ms(r))
      self.assertGreaterEqual(clamp[r], min(a_can, angle.PANDA_MAX_ANGLE), r)
      self.assertGreaterEqual(jump[r], d_can * self.C.A_PER_TGT, r)


if __name__ == "__main__":
  unittest.main()
