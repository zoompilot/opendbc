#!/usr/bin/env python3
"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

mazda.h with MAZDA_PARAM_ANGLE: the angle EPS (wire protocol M1, opendbc car/mazda/angle.py).

0x243 carries M1 angle frames only. STANDBY must carry the wheel angle; DRIVE is checked against the
CX-5 2022 vehicle model at speed - 1 m/s (3.6 m/s^2, 3.6 m/s^3), the EPS's 470 deg cap, and is gated on
a fresh, counted, latched, fault-free 0x6B2, a 0x6B3 with the build this mode speaks, and a fresh 0x082.
0x6B2 / 0x6B3 are not rx checks: their absence keeps DRIVE out and nothing else.
"""
import json
import os
import unittest

import numpy as np

from opendbc.car.lateral import get_max_angle_vm
from opendbc.car.mazda import angle
from opendbc.car.mazda.tests.panda_angle_limits import panda_angle_limits
from opendbc.car.mazda.values import MazdaSafetyFlags
from opendbc.car.structs import CarParams
from opendbc.car.vehicle_model import VehicleModel
from opendbc.safety.tests.libsafety import libsafety_py
import opendbc.safety.tests.common as common
from opendbc.safety.tests.common import CANPackerSafety, MAX_SAMPLE_VALS
from opendbc.safety.tests import test_mazda as tm

GOLDEN = os.path.join(os.path.dirname(os.path.abspath(__file__)), "../../car/mazda/tests/golden_m1")
SPEC = os.environ.get("ZOOMPILOT_EPS_ANGLE_SPEC",
                      os.path.join(os.path.dirname(os.path.abspath(__file__)), "../../../../zoompilot-research/eps_angle/spec"))

ANGLE = MazdaSafetyFlags.ANGLE
TORQUE_PARAMS = (0, MazdaSafetyFlags.EPS_HW, MazdaSafetyFlags.EPS_HW | MazdaSafetyFlags.LONG)
DT_US = 10000  # 100 Hz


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


def fast_bytes(counter, ref_latched=True, fault=False, reason=1):
  flags = (int(ref_latched) << 2) | int(fault)
  return fb_frame(angle.FB_FAST_ADDR, [0, 0, 0, 0, 0, flags, (reason << 4) | (counter & 0xF)])


def slow_bytes(build=angle.BUILD_ID, layout=angle.LAYOUT_VERSION):
  return fb_frame(angle.FB_SLOW_ADDR, [layout << 4, build, 0x7F, 0, 0, 0, 0])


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
    self.auto_fb = True

  # ---- inputs ----
  def _rx_raw(self, addr, dat, bus=0):
    return self._rx(libsafety_py.make_CANPacket(addr, bus, dat))

  def _fast(self, **kw):
    self.fb_ctr = (self.fb_ctr + 1) & 0xF
    return self._rx_raw(angle.FB_FAST_ADDR, fast_bytes(self.fb_ctr, **kw))

  def _slow(self, **kw):
    return self._rx_raw(angle.FB_SLOW_ADDR, slow_bytes(**kw))

  def _arm(self):
    """The EPS armed and reporting: a 0x6B3 and two counted 0x6B2."""
    self._slow()
    self._fast()
    self._fast()

  def _angle_meas_msg(self, angle_deg: float):
    self.last_meas = int(round(angle_deg * self.DEG_TO_CAN))
    self.steer_ctr = (self.steer_ctr + 1) & 0xF
    return libsafety_py.make_CANPacket(0x082, 0, steer_bytes(self.last_meas, self.steer_ctr))

  def _advance(self, us=DT_US):
    self.timer += us
    self.safety.set_timer(self.timer)

  def _angle_cmd_msg(self, angle_deg: float, enabled: bool, increment_timer: bool = True):
    if increment_timer:
      self._advance()
    if self.auto_fb:
      # the EPS reports every frame and the wheel angle stays fresh, as on the car
      self._arm()
      self._rx(self._angle_meas_msg(self.last_meas / self.DEG_TO_CAN))
    self.cmd_ctr += 1
    mode = angle.MODE_DRIVE if enabled else angle.MODE_STANDBY
    target = int(np.clip(round(angle_deg * self.DEG_TO_CAN), angle.TARGET_MIN, angle.TARGET_MAX))
    return libsafety_py.make_CANPacket(0x243, 0, angle_frame(self.cmd_ctr, mode, target))

  def _frame(self, dat):
    return libsafety_py.make_CANPacket(0x243, 0, dat)

  def _speed_msg(self, speed):
    return self.packer.make_can_msg_safety("ENGINE_DATA", 0, {"SPEED": speed * 3.6})

  def _vehicle_moving_msg(self, speed):
    # STANDSTILL_THRESHOLD is in kph, as the torque classes' ENGINE_DATA
    return self.packer.make_can_msg_safety("ENGINE_DATA", 0, {"SPEED": speed})

  # the torque classes' messages
  _torque_driver_msg = tm.TestMazdaSafety._torque_driver_msg
  _laneinfo_msg = tm.TestMazdaSafety._laneinfo_msg
  _user_brake_msg = tm.TestMazdaSafety._user_brake_msg
  _user_gas_msg = tm.TestMazdaSafety._user_gas_msg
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
    # STANDBY at the wheel is refused then too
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

  def test_row_matches_angle_py(self):
    # the C row and angle.py's constants: same limits at every speed through the panda itself
    for speed in (1., 3., 8., 16., 25., 35.):
      self._reset_speed_measurement(speed)
      v = self.safety.get_vehicle_speed_min()
      max_can, delta = panda_angle_limits(v)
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

  def test_standby_needs_no_feedback(self):
    # STANDBY steers nothing: it goes out whether the EPS reports or not
    self.auto_fb = False
    self.safety.set_controls_allowed(True)
    self._reset_angle_measurement(12.3)
    self.assertTrue(self._standby(123))
    self.assertFalse(self._drive(123))

  def test_not_controlling_sends_nothing(self):
    # the camera owns 0x243 while openpilot is not steering, in either mode
    self._reset_angle_measurement(0)
    self.safety.set_controls_allowed(False)
    self.safety.set_controls_allowed_lateral(False)
    self.assertFalse(self._standby(0))
    self.assertFalse(self._drive(0))
    self.assertEqual(0, self.safety.safety_fwd_hook(2, 0x243))

  # ---- the DRIVE gate ----
  def _gate_case(self, setup):
    """A DRIVE frame that passes every other check, after setup() shaped the feedback."""
    self.setUp()
    self.auto_fb = False
    self._reset_speed_measurement(20)
    self._advance()
    self._reset_angle_measurement(0)
    self.safety.set_controls_allowed(True)
    setup()
    self.safety.set_desired_angle_last(0)
    return self._drive(0, increment_timer=False)

  def test_gate_ok(self):
    self.assertTrue(self._gate_case(self._arm))

  def test_gate_no_feedback(self):
    self.assertFalse(self._gate_case(lambda: None))

  def test_gate_first_frame_only_seeds(self):
    self.assertFalse(self._gate_case(lambda: (self._slow(), self._fast())))

  def test_gate_counter_must_follow(self):
    def jumped():
      self._slow()
      self._rx_raw(angle.FB_FAST_ADDR, fast_bytes(3))
      self._rx_raw(angle.FB_FAST_ADDR, fast_bytes(5))
    self.assertFalse(self._gate_case(jumped))

    def repeated():
      self._slow()
      for _ in range(5):
        self._rx_raw(angle.FB_FAST_ADDR, fast_bytes(3))
    self.assertFalse(self._gate_case(repeated))

    def wraps():
      self._slow()
      self._rx_raw(angle.FB_FAST_ADDR, fast_bytes(15))
      self._rx_raw(angle.FB_FAST_ADDR, fast_bytes(0))
    self.assertTrue(self._gate_case(wraps))

  def test_gate_bad_checksum(self):
    def bad():
      self._slow()
      self._fast()
      d = bytearray(fast_bytes(self.fb_ctr + 1))
      d[7] ^= 0x80
      self._rx_raw(angle.FB_FAST_ADDR, bytes(d))
    self.assertFalse(self._gate_case(bad))

    def bad_then_good():
      # a bad frame is ignored: its counter does not count, the next good frame still follows the last good one
      bad()
      self._fast()
    self.assertTrue(self._gate_case(bad_then_good))

  def test_gate_unlatched_or_fault(self):
    for kw in ({"ref_latched": False}, {"fault": True}):
      def flags(kw=kw):
        self._arm()
        self._fast(**kw)
      self.assertFalse(self._gate_case(flags), kw)

      def flags_jumped(kw=kw):
        # bad news counts even from a frame whose counter does not follow
        self._arm()
        self._rx_raw(angle.FB_FAST_ADDR, fast_bytes(self.fb_ctr + 5, **kw))
      self.assertFalse(self._gate_case(flags_jumped), kw)

      def recovered(kw=kw):
        self._arm()
        self._fast(**kw)
        self._fast()
      self.assertTrue(self._gate_case(recovered), kw)

  def test_gate_reason_is_the_controllers(self):
    # the panda gates on the flags only; the controller reads REASON
    for reason in range(16):
      self.assertTrue(self._gate_case(lambda r=reason: (self._slow(), self._fast(reason=r), self._fast(reason=r))))

  def test_gate_build(self):
    self.assertFalse(self._gate_case(lambda: (self._fast(), self._fast())))
    for kw in ({"build": 0x02}, {"build": 0x00}, {"layout": 2}, {"layout": 0}):
      self.assertFalse(self._gate_case(lambda kw=kw: (self._slow(**kw), self._fast(), self._fast())), kw)
      # sticky: a right build after a wrong one does not clear it
      self.assertFalse(self._gate_case(lambda kw=kw: (self._slow(**kw), self._slow(), self._fast(), self._fast())), kw)
    d = bytearray(slow_bytes())
    d[7] ^= 1
    self.assertFalse(self._gate_case(lambda: (self._rx_raw(angle.FB_SLOW_ADDR, bytes(d)), self._fast(), self._fast())))

  def test_gate_wrong_bus_or_length(self):
    for bus in (1, 2):
      def other_bus(bus=bus):
        self._rx_raw(angle.FB_SLOW_ADDR, slow_bytes(), bus)
        for c in (1, 2, 3):
          self._rx_raw(angle.FB_FAST_ADDR, fast_bytes(c), bus)
      self.assertFalse(self._gate_case(other_bus), bus)

    def short():
      self._slow()
      for c in (1, 2, 3):
        self._rx_raw(angle.FB_FAST_ADDR, fast_bytes(c)[:7])
    self.assertFalse(self._gate_case(short))

  def test_gate_freshness(self):
    for age, ok in ((50000, True), (50001, False)):
      def aged(age=age):
        self._arm()
        self._rx(self._angle_meas_msg(0))
        self._advance(age)
        self._rx(self._angle_meas_msg(0))  # the wheel stays fresh
      self.assertEqual(ok, self._gate_case(aged), age)

  def test_gate_meas_freshness(self):
    for age, ok in ((50000, True), (50001, False)):
      def aged(age=age):
        self._rx(self._angle_meas_msg(0))
        self._advance(age)
        self._arm()
      self.assertEqual(ok, self._gate_case(aged), age)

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
  """Alpha long on the angle EPS: the long rx checks plus 0x082, and the same angle rules (the long
  classes in test_mazda.py cover the long messages, which the angle bit does not touch)."""
  PARAM = MazdaSafetyFlags.EPS_HW | MazdaSafetyFlags.LONG | ANGLE

  def setUp(self):
    self.safety = libsafety_py.libsafety
    self.safety.set_safety_hooks(CarParams.SafetyModel.mazda, self.PARAM)
    self.safety.init_tests()

  def test_long_rx_checks(self):
    cfg = self.safety.safety_a.setup.current_safety_config
    addrs = {cfg.rx_checks[i].msg[0].addr for i in range(self.safety.get_rx_checks_len())}
    self.assertEqual({0x09d, 0x240, 0x202, 0x165, 0x082}, addrs)

  def test_angle_rules_apply(self):
    def rx(addr, dat):
      return self.safety.safety_rx_hook(libsafety_py.make_CANPacket(addr, 0, dat))

    def tx(dat):
      return self.safety.safety_tx_hook(libsafety_py.make_CANPacket(0x243, 0, dat))
    self.safety.set_controls_allowed(True)
    for i in range(MAX_SAMPLE_VALS):
      rx(0x082, steer_bytes(0, i))
    self.assertTrue(tx(angle_frame(0, angle.MODE_STANDBY, 0)))
    self.assertFalse(tx(angle_frame(1, angle.MODE_DRIVE, 0)))  # no feedback yet
    rx(angle.FB_SLOW_ADDR, slow_bytes())
    rx(angle.FB_FAST_ADDR, fast_bytes(1))
    rx(angle.FB_FAST_ADDR, fast_bytes(2))
    self.assertTrue(tx(angle_frame(2, angle.MODE_DRIVE, 0)))
    self.assertFalse(tx(bytes.fromhex("b9a0002002000023")))  # a torque frame


class TestMazdaTorqueConfigRejectsAngle(unittest.TestCase):
  """Every torque configuration refuses every angle frame: the marker never reaches a stock EPS."""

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
      self.assertEqual(0, safety.get_vehicle_speed_max())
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
    with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "../modes/mazda.h")) as f:
      src = f.read()
    self.assertIn(f".slip_factor = {row['slip_factor']!r}f,", src)
    self.assertIn(f".steer_ratio = {row['steer_ratio']}f,", src)
    self.assertIn(f".wheelbase = {row['wheelbase']}f,", src)
    self.assertIn(f"#define MAZDA_ANGLE_MAX          {row['max_angle']}", src)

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
