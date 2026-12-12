#!/usr/bin/env python3
import os
import re
import unittest

from opendbc.car.mazda.mazdacan import CRZ_INFO_IDLE, crz_info_accel, crz_info_checksum
from opendbc.car.mazda.values import GAS_PRESSED_HOLD, GAS_PRESSED_ON, CarControllerParams, MazdaSafetyFlags
from opendbc.car.structs import CarParams
from opendbc.sunnypilot.car.mazda.values import MazdaSafetyFlagsSP
from opendbc.safety.tests.libsafety import libsafety_py
import opendbc.safety.tests.common as common
from opendbc.safety.tests.common import CANPackerSafety, make_msg

RACE = MazdaSafetyFlags.RADAR_RACE | MazdaSafetyFlags.EPS_HW
DEBOUNCE = CarControllerParams.MAIN_OFF_DEBOUNCE_SAMPLES
# safety params no longer read, which a new flag must not take: an older car side may still send them
RETIRED_PARAMS = (4,)


class TestMazdaSafetyParams(unittest.TestCase):
  def test_flags_match_the_safety_model(self):
    with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "modes", "mazda.h")) as f:
      defines = {m[1]: int(m[2]) for m in re.finditer(r"#define MAZDA_PARAM_(\w+) (\d+)U", f.read()) if not m[1].startswith("SP_")}
    self.assertEqual({f.name: f.value for f in MazdaSafetyFlags}, defines)
    values = list(defines.values()) + list(RETIRED_PARAMS)
    self.assertTrue(all(v & (v - 1) == 0 for v in values), "one bit each")
    self.assertEqual(len(values), len(set(values)), "no two flags or a retired bit share a value")


class TestMazdaSafety(common.CarSafetyTest, common.DriverTorqueSteeringSafetyTest):
  """Upstream's envelope with no safety param bit. The interface no longer emits it for any
  Mazda; the panda keeps it as the default, so it stays proven."""

  TX_MSGS = [[0x243, 0], [0x09d, 0], [0x440, 0]]
  STANDSTILL_THRESHOLD = .1
  # PEDAL_GAS above MAZDA_GAS_PRESSED_ON, held down to MAZDA_GAS_PRESSED_HOLD: the car's values, so the
  # tests below fail if mazda.h disagrees
  GAS_PRESSED_THRESHOLD = GAS_PRESSED_ON
  GAS_PRESSED_HOLD = GAS_PRESSED_HOLD
  RELAY_MALFUNCTION_ADDRS = {0: (0x243, 0x440)}
  # camera 0x243/0x440 frames forward while openpilot is not controlling
  FWD_BLACKLISTED_ADDRS = {2: []}

  SAFETY_PARAM = 0

  MAX_RATE_UP = 10
  MAX_RATE_DOWN = 25
  MAX_TORQUE_LOOKUP = [0], [800]

  MAX_RT_DELTA = 300

  DRIVER_TORQUE_ALLOWANCE = 15
  DRIVER_TORQUE_FACTOR = 1

  # Mazda actually does not set any bit when requesting torque
  NO_STEER_REQ_BIT = True

  def setUp(self):
    self.packer = CANPackerSafety("mazda_2017")
    self.safety = libsafety_py.libsafety
    self.safety.set_safety_hooks(CarParams.SafetyModel.mazda, self.SAFETY_PARAM)
    self.safety.init_tests()

  def test_controls_allowed_lateral_steering(self):
    # under MADS only controls_allowed_lateral steers: cruise alone must not take the LKAS addresses from the camera
    results = []
    for controls_allowed, controls_allowed_lateral in ((True, False), (False, True), (False, False)):
      self.setUp()
      self.safety.set_mads_params(True, False, False)
      msg = self._lateral_steer_msg()
      self.safety.set_controls_allowed(controls_allowed)
      self.safety.set_controls_allowed_lateral(controls_allowed_lateral)
      results.append(self._tx(msg))
    self.assertEqual([False, True, False], results)

  def _torque_driver_msg(self, torque):
    values = {"STEER_TORQUE_SENSOR": torque}
    return self.packer.make_can_msg_safety("STEER_TORQUE", 0, values)

  def _torque_cmd_msg(self, torque, steer_req=1):
    values = {"LKAS_REQUEST": torque}
    return self.packer.make_can_msg_safety("CAM_LKAS", 0, values)

  def _laneinfo_msg(self):
    values = {"LINE_VISIBLE": 0}
    return self.packer.make_can_msg_safety("CAM_LANEINFO", 0, values)

  def _speed_msg(self, speed):
    values = {"SPEED": speed}
    return self.packer.make_can_msg_safety("ENGINE_DATA", 0, values)

  def _user_brake_msg(self, brake):
    values = {"BRAKE_ON": brake}
    return self.packer.make_can_msg_safety("PEDALS", 0, values)

  def test_gas_pressed_bits(self):
    # the common test steps through values without a release between them, which the hold would carry over
    for raw in sorted({0, 1, 15, 16, 31, 32, 33, 4095} | {1 << bit for bit in range(12)}):
      self._rx(self._user_gas_msg(0))
      self._rx(self._user_gas_msg(raw))
      self.assertEqual(raw > self.GAS_PRESSED_THRESHOLD, self.safety.get_gas_pressed_prev(), raw)

  def test_gas_pressed_hold(self):
    on, hold = self.GAS_PRESSED_THRESHOLD, self.GAS_PRESSED_HOLD
    steps = [(0, False), (on, False), (on + 1, True), (hold, True), (on, True), (hold - 1, False), (hold, False),
             (on, False), (4095, True), (0, False)]
    for gas, pressed in steps:
      self._rx(self._user_gas_msg(gas))
      self.assertEqual(pressed, self.safety.get_gas_pressed_prev(), gas)

  def _user_gas_msg(self, gas):
    values = {"PEDAL_GAS": gas}
    return self.packer.make_can_msg_safety("ENGINE_DATA", 0, values)

  def _pcm_status_msg(self, enable):
    values = {"CRZ_ACTIVE": enable}
    return self.packer.make_can_msg_safety("CRZ_CTRL", 0, values)

  def _button_msg(self, resume=False, cancel=False, set_m=False, set_p=False, tja=False, bus=0):
    values = {
      "TJA_BUTTON": tja,
      "CAN_OFF": cancel,
      "CAN_OFF_INV": (cancel + 1) % 2,
      "RES": resume,
      "RES_INV": (resume + 1) % 2,
      "SET_M": set_m,
      "SET_M_INV": (set_m + 1) % 2,
      "SET_P": set_p,
      "SET_P_INV": (set_p + 1) % 2,
    }
    return self.packer.make_can_msg_safety("CRZ_BTNS", bus, values)

  def test_buttons(self):
    # only cancel allows while controls not allowed
    self.safety.set_controls_allowed(0)
    self.assertTrue(self._tx(self._button_msg(cancel=True)))
    self.assertFalse(self._tx(self._button_msg(resume=True)))

    # do not block resume if we are engaged already
    self.safety.set_controls_allowed(1)
    self.assertTrue(self._tx(self._button_msg(cancel=True)))
    self.assertTrue(self._tx(self._button_msg(resume=True)))

  def test_steer_safety_check(self):
    # the common test, except that disengaged the camera owns 0x243 (test_stock_passthrough),
    # so the zero-torque frame upstream's rule lets through is vetoed too
    for speed in self._torque_speed_range:
      self._reset_speed_measurement(speed)
      max_torque = self._get_max_torque(speed)
      for enabled in [0, 1]:
        for t in range(int(-max_torque * 1.5), int(max_torque * 1.5)):
          self.safety.set_controls_allowed(enabled)
          self._set_prev_torque(t)
          self.assertEqual(bool(enabled) and abs(t) <= max_torque, self._tx(self._torque_cmd_msg(t)))

  def test_stock_passthrough(self):
    # one sender per address, the Tesla test_stock_lkas_passthrough shape: the camera owns
    # 0x243/0x440 whenever openpilot is not steering (stock lane keep, TJA/CTS and dash LDW
    # stay live); steering hands them to openpilot. The fwd hook forwards the camera copy
    # exactly while the tx hook vetoes ours, and vice versa. Under MADS lateral is its own
    # axis, so cruise alone leaves the camera in charge; with MADS off lateral follows cruise
    for mads in (False, True):
      self.safety.set_mads_params(mads, False, False)
      for controls_allowed, controls_allowed_lateral in [(False, False), (True, False), (False, True), (True, True)]:
        stock_active = not (controls_allowed_lateral or (controls_allowed and not mads))
        self.safety.set_controls_allowed(controls_allowed)
        self.safety.set_controls_allowed_lateral(controls_allowed_lateral)
        for addr, msg in ((0x243, self._torque_cmd_msg(0)), (0x440, self._laneinfo_msg())):
          fwd_bus = 0 if stock_active else -1
          self.assertEqual(fwd_bus, self.safety.safety_fwd_hook(2, addr), f"{mads=} {controls_allowed=} {controls_allowed_lateral=} {addr=:#x}")
          self.assertEqual(not stock_active, self._tx(msg), f"openpilot tx {mads=} {controls_allowed=} {controls_allowed_lateral=} {addr=:#x}")
    self.safety.set_mads_params(False, False, False)

  def test_the_cars_safety_frames_always_pass(self):
    # The car's own safety systems are never cut off, engaged or not: every camera frame but the two lane-keep
    # ones reaches the car (its brake request and collision warning in 0x25D, its display in 0x21D), and every
    # car frame reaches the camera (the radar's, which its emergency braking fuses). See mazda-longitudinal.md,
    # The car's emergency braking under the race.
    for mads in (False, True):
      self.safety.set_mads_params(mads, False, False)
      for controls_allowed, controls_allowed_lateral in [(False, False), (True, False), (False, True), (True, True)]:
        self.safety.set_controls_allowed(controls_allowed)
        self.safety.set_controls_allowed_lateral(controls_allowed_lateral)
        for addr in self.SCANNED_ADDRS:
          state = f"{mads=} {controls_allowed=} {controls_allowed_lateral=} {addr=:#x}"
          self.assertEqual(2, self.safety.safety_fwd_hook(0, addr), state)
          if addr not in (0x243, 0x440):
            self.assertEqual(0, self.safety.safety_fwd_hook(2, addr), state)
    self.safety.set_mads_params(False, False, False)

  def _cam_tja_press(self, ctr=5, **overrides):
    # the wheel's idle pattern with the TJA bit: 00 09 ff Cx 00 00 00 00
    values = {"TJA_BUTTON": 1, "DISTANCE_LESS_INV": 1, "BIT1": 1, "BIT2": 1, "BIT3": 1, "CAN_OFF_INV": 1, "RES_INV": 1,
              "SET_P_INV": 1, "SET_M_INV": 1, "DISTANCE_MORE_INV": 1, "MODE_X_INV": 1, "MODE_Y_INV": 1, "CTR": ctr}
    values.update(overrides)
    return self.packer.make_can_msg_safety("CRZ_BTNS", 2, values)

  def test_no_button_reaches_the_camera(self):
    # openpilot never writes CRZ_BTNS on the camera bus: the TJA press there switches the
    # car's own lane-keep setting off (CAM_SETTINGS), after which the EPS applies no LKAS torque
    for mads in (False, True):
      self.safety.set_mads_params(mads, False, False)
      for controls_allowed, controls_allowed_lateral in [(False, False), (True, False), (False, True), (True, True)]:
        self.safety.set_controls_allowed(controls_allowed)
        self.safety.set_controls_allowed_lateral(controls_allowed_lateral)
        for ctr in range(16):
          self.assertFalse(self._tx(self._cam_tja_press(ctr=ctr)), f"{mads=} {controls_allowed=} {controls_allowed_lateral=} {ctr=}")
        self.assertFalse(self._tx(make_msg(2, 0x09d, 8)))
    self.safety.set_mads_params(False, False, False)

  def test_tja_button_never_pressed_on_the_car_side(self):
    # bit 11 on bus 0 would toggle MADS through the rx hook and arm MRCC in the body
    for controls_allowed in (False, True):
      self.safety.set_controls_allowed(controls_allowed)
      self.assertFalse(self._tx(self._button_msg(tja=True)))
      self.assertFalse(self._tx(self._button_msg(tja=True, resume=True)))
      self.assertFalse(self._tx(self._button_msg(tja=True, cancel=True)))
      self.assertEqual(controls_allowed, self._tx(self._button_msg(resume=True)))


class TestMazdaEpsSafety(TestMazdaSafety):
  """Every gen1 Mazda EPS, steer-to-zero and legacy firmware alike: MazdaSafetyFlags.EPS_HW selects
  the 1320-count envelope with the EPS's own 10/10 slew, widened inside the EPS map's flat zone.
  The numbers are the controller's, so the panda is proven against exactly what the car side runs."""

  SAFETY_PARAM = MazdaSafetyFlags.EPS_HW

  MAX_RATE_UP = CarControllerParams.STEER_DELTA_UP
  MAX_RATE_DOWN = CarControllerParams.STEER_DELTA_DOWN
  MAX_TORQUE_LOOKUP = [0], [CarControllerParams.EPS_STEER_MAX]

  MAX_RT_DELTA = CarControllerParams.STEER_RT_DELTA

  DRIVER_TORQUE_ALLOWANCE = CarControllerParams.STEER_DRIVER_ALLOWANCE
  DRIVER_TORQUE_FACTOR = CarControllerParams.STEER_DRIVER_MULTIPLIER

  def _accepts(self, last, new, rt_last=None):
    self.safety.set_desired_torque_last(last)
    self.safety.set_rt_torque_last(last if rt_last is None else rt_last)
    return self._tx(self._torque_cmd_msg(new))

  def test_against_torque_driver(self):
    # max_torque is the flat zone's top, where the least retreat under the driver is 32, not 10
    P, top = CarControllerParams, CarControllerParams.EPS_STEER_MAX
    self.MAX_RATE_DOWN = next(s for s in range(1, top) if s >= P.request_delta(top, top - s))
    super().test_against_torque_driver()

  def test_flat_zone_rate(self):
    # 10 a frame outside the zone between the map's knee (660) and plateau (1320), 35 inside it,
    # on both sides of zero: the most the request may climb, and the least it must retreat while
    # the driver pushes against it
    self.safety.set_controls_allowed(True)
    for sign in (1, -1):
      self._reset_torque_driver_measurement(0)
      for last, step in ((0, 10), (300, 10), (649, 10), (650, 10), (660, 35), (900, 35), (1285, 35), (655, 22)):
        with self.subTest(sign=sign, last=last, step=step):
          self.assertTrue(self._accepts(sign * last, sign * (last + step)))
          self.assertFalse(self._accepts(sign * last, sign * (last + step + 1)))
      top = CarControllerParams.EPS_STEER_MAX
      self.assertFalse(self._accepts(sign * top, sign * (top + 1)))
      self._reset_torque_driver_measurement(-sign * 127)
      # the least retreat is the smallest step that covers its own allowance: 32 inside the zone
      for last, step, least in ((300, 10, 10), (660, 10, 10), (670, 17, 17), (1000, 35, 32), (1320, 35, 32)):
        with self.subTest(sign=sign, last=last, down=step):
          self.assertTrue(self._accepts(sign * last, sign * (last - step)))
          self.assertTrue(self._accepts(sign * last, sign * (last - step - 1)))
          self.assertTrue(self._accepts(sign * last, sign * (last - least)))
          self.assertFalse(self._accepts(sign * last, sign * (last - least + 1)))

  def test_flat_zone_rate_is_the_controllers(self):
    # every request the controller may hold. Hands off: its largest step away from zero is
    # accepted and one more is not. Driver against it: its retreat is accepted, one less is not.
    self.safety.set_controls_allowed(True)
    P = CarControllerParams
    for sign in (1, -1):
      for mag in range(P.EPS_STEER_MAX + 1):
        last = sign * mag
        up, down = P.request_deltas(last)
        self._reset_torque_driver_measurement(0)
        if mag + up <= P.EPS_STEER_MAX:
          self.assertTrue(self._accepts(last, sign * (mag + up)), (last, up))
          self.assertFalse(self._accepts(last, sign * (mag + up + 1)), (last, up))
        if mag > down and not mag % 7:
          self._reset_torque_driver_measurement(-sign * 127)
          for step in range(1, down + 3):
            new = sign * (mag - step)
            self.assertEqual(step >= P.request_delta(last, new), self._accepts(last, new), (last, new))

  def test_flat_zone_realtime_limit(self):
    # 320 in 250 ms outside the zone; a count inside it weighs 2/7
    self.safety.set_controls_allowed(True)
    self._reset_torque_driver_measurement(0)
    for sign in (1, -1):
      for rt_last, most in ((0, 320), (300, 620), (500, 1220), (520, 1290)):
        with self.subTest(sign=sign, rt_last=rt_last):
          self.assertTrue(self._accepts(sign * (most - 5), sign * most, sign * rt_last))
          self.assertFalse(self._accepts(sign * (most - 4), sign * (most + 1), sign * rt_last))

  def test_flat_zone_ramp_fits_the_realtime_limit(self):
    # the fastest ramp the rate allows, zero to the top, with the timer advancing 10 ms a frame
    self.safety.set_controls_allowed(True)
    self._reset_torque_driver_measurement(0)
    for sign in (1, -1):
      self.safety.init_tests()
      self.safety.set_controls_allowed(True)
      self._set_prev_torque(0)
      torque, frames = 0, 0
      while abs(torque) < CarControllerParams.EPS_STEER_MAX:
        torque = sign * min(abs(torque) + CarControllerParams.request_deltas(torque)[0], CarControllerParams.EPS_STEER_MAX)
        frames += 1
        self.safety.set_timer(frames * 10000)
        self.assertTrue(self._tx(self._torque_cmd_msg(torque)), (frames, torque))
      self.assertEqual(frames, 66 + 19)

  def test_upstream_envelope_without_the_bit(self):
    # with it clear upstream's limits refuse the very first frame above 800.
    # 4, the retired legacy-firmware bit, selects nothing: a car side that still sends it alone
    # gets the stricter limits, never looser ones
    for param in (0, 4):
      with self.subTest(param=param):
        self.safety.set_safety_hooks(CarParams.SafetyModel.mazda, param)
        self.safety.init_tests()
        self.safety.set_controls_allowed(True)
        self._reset_torque_driver_measurement(0)
        self._set_prev_torque(0)
        self.assertFalse(self._tx(self._torque_cmd_msg(TestMazdaSafety.MAX_RATE_UP + 1)))
        self._set_prev_torque(800)
        self.assertFalse(self._tx(self._torque_cmd_msg(801)))

def race_accel_msg(packer, accel: float, active: bool = True, stopping: bool = False, resume: bool = False):
  """openpilot's CRZ_INFO: only the accel request the race splices in."""
  values = {"ACCEL_CMD": accel, "ACC_ACTIVE": active, "STOPPING": stopping, "STOPPING_2": stopping, "RESUME_UNLATCHING": resume}
  return packer.make_can_msg_safety("CRZ_INFO", 0, values)


def race_radar_msg(packer, accel=-0.5, active=True, ctr=0, stopping=False, stopping_2=False, resume=False):
  """The radar's own CRZ_INFO, a plain cruise frame; the packer computes its checksum (mazdacan.mazda_checksum)."""
  values = {**CRZ_INFO_IDLE, "ACCEL_CMD": accel, "ACC_ACTIVE": active, "COUNTER": ctr, "STOPPING": stopping,
            "STOPPING_2": stopping_2, "RESUME_UNLATCHING": resume, "ACC_SET_ALLOWED": 1}
  return packer.make_can_msg_safety("CRZ_INFO", 0, values)


# (byte, mask) flipped from a plain cruise frame: the Mazda 6 radar's emergency-brake fields in CRZ_INFO
# (GHP9-67Y10, read by the ADVICS brake ECU), the deceleration level 7|6 (60: -6.5 m/s2), the stage flags
# 20|3 and 46|3 and the active flag 53; and the other bits a cruise frame never has, with the second accel
# field (1|13) off 0.0.
RADAR_EMERGENCY_BITS = {
  "level": ((0, 60 << 2),), "stage_20": ((2, 0x04),), "stage_46": ((5, 0x40),), "active_53": ((6, 0x20),),
  "bit_32": ((4, 0x01),), "bit_35": ((4, 0x08),), "bit_36": ((4, 0x10),), "bit_41": ((5, 0x02),), "bit_43": ((5, 0x08),),
  "bit_55": ((6, 0x80),), "accel_2": ((1, 0x10),),
}
RADAR_EMERGENCY_BITS["full_aeb"] = sum((RADAR_EMERGENCY_BITS[k] for k in ("level", "stage_20", "stage_46", "active_53")), ())


def full_sum_checksum(dat) -> int:
  """The Mazda 6 brake ECU's CRZ_INFO checksum: every bit of bytes 0..6."""
  return 0xFF - (sum(dat[:7]) & 0xFF)


def radar_emergency_msg(packer, bits, checksum=crz_info_checksum, **kwargs):
  """A radar CRZ_INFO with emergency bits set and its checksum taken by the given rule: the radar's sum
  over bits nobody has seen set is unknown, so the race must carry whatever it is."""
  msg = race_radar_msg(packer, **kwargs)  # held: the packet's memory goes with it
  dat = bytearray(bytes(msg[0].data[0:8]))
  for byte, mask in bits:
    dat[byte] ^= mask
  dat[7] = checksum(dat)
  return make_msg(0, 0x21b, 8, bytes(dat))


def race_build(safety, stock, op, age_us=0):
  out = libsafety_py.ffi.new('CANPacket_t *')
  built = safety.safety_race_build(stock, op, age_us, out)
  return built, bytes(out[0].data[0:8])


class TestMazdaRadarRaceSafety(TestMazdaEpsSafety, common.LongitudinalAccelSafetyTest):
  """Radar-race longitudinal: the radar stays alive and owns engagement through CRZ_CTRL; the
  panda splices openpilot's accel into the radar's next CRZ_INFO (mazda_race_build)."""

  TX_MSGS = [[0x243, 0], [0x09d, 0], [0x440, 0], [0x21b, 0]]
  SAFETY_PARAM = RACE

  def _accel_msg(self, accel: float, active: bool = True, stopping: bool = False, resume: bool = False):
    return race_accel_msg(self.packer, accel, active, stopping, resume)

  def _radar(self, **kwargs):
    return race_radar_msg(self.packer, **kwargs)

  def _build(self, stock, op, age_us=0):
    return race_build(self.safety, stock, op, age_us)

  @staticmethod
  def _accel_raw(dat):
    return round(crz_info_accel(dat) * 1024)

  def _engage(self):
    self.safety.set_controls_allowed(True)

  def test_race_slot(self):
    slot = self.safety.safety_race_slot()
    self.assertNotEqual(libsafety_py.ffi.NULL, slot)
    self.assertEqual((0x21b, 0, 0, 60000), (slot.addr, slot.bus, slot.delay_us, slot.max_age_us))
    # Denso PCMs check every frame: no hold, no probe
    self.assertEqual((0, False), (slot.period_us, slot.probe))

  def test_hold_slot_holds_the_bus(self):
    self.safety.set_safety_hooks(CarParams.SafetyModel.mazda, RACE | MazdaSafetyFlags.PCM_HOLD)
    slot = self.safety.safety_race_slot()
    self.assertEqual((0x21b, 0, 0, 60000), (slot.addr, slot.bus, slot.delay_us, slot.max_age_us))
    self.assertEqual((20000, 0xfd, False), (slot.period_us, slot.beacon_addr, slot.probe))
    # an extended ID whose base beats 0x21B and that no Mazda ECU accepts
    self.assertEqual(0x21a, slot.hold_addr >> 18)
    self.assertLess(slot.hold_addr, 1 << 29)
    # held when the radar's frame and ours would not both be done before 0xFD, until 0xFD is seen
    self.assertEqual((800, 400, 200), (slot.hold_gap_us, slot.hold_after_us, slot.hold_lead_us))

  def _moving(self, moving):
    self._rx(self._speed_msg(20 if moving else 0))

  def test_a_fresh_request_races_as_sent(self):
    self._engage()
    self._moving(True)
    built, out = self._build(self._radar(accel=-0.5), self._accel_msg(1.0), age_us=59999)
    self.assertTrue(built)
    self.assertEqual(1024, self._accel_raw(out))

  def test_a_stale_request_hands_back_the_lesser_command(self):
    # openpilot stopped sending with the radar still in control: never the radar's own command if
    # it asks for more than openpilot last did, nor more than the radar asks for
    self._engage()
    self._moving(True)
    for op_accel, radar_accel, expected in ((-1.0, 1.9, -1.0), (1.0, -0.5, -0.5), (-2.0, -1.0, -2.0), (0.5, 1.0, 0.5)):
      with self.subTest(op=op_accel, radar=radar_accel):
        built, out = self._build(self._radar(accel=radar_accel, ctr=5), self._accel_msg(op_accel), age_us=60000)
        self.assertTrue(built)
        self.assertEqual(round(expected * 1024), self._accel_raw(out))
        self.assertEqual(6, out[6] & 0xF)
        self.assertEqual(crz_info_checksum(out), out[7])

  def test_a_stale_request_never_accelerates_from_a_standstill(self):
    self._engage()
    self._moving(False)
    # nor lets the PCM drop its brake request: that takes an accel under -0.5
    for op_accel in (0.5, 0.0, -0.3):
      built, out = self._build(self._radar(accel=1.9), self._accel_msg(op_accel), age_us=60000)
      self.assertTrue(built)
      self.assertEqual(-614, self._accel_raw(out))
    built, out = self._build(self._radar(accel=1.9), self._accel_msg(-1.0), age_us=60000)
    self.assertEqual(-1024, self._accel_raw(out))

  def test_the_radars_hard_braking_goes_through(self):
    # under openpilot's own floor the radar is not doing cruise control: its request wins,
    # fresh or stale, and its frame's other bits are kept
    self._engage()
    self._moving(True)
    for age_us in (0, 60000):
      for radar_accel, op_accel, expected in ((-3.9, 1.0, -3.9), (-3.9, -3.5, -3.9), (-3.5, 1.0, 1.0), (-3.4, -1.0, -1.0)):
        with self.subTest(age=age_us, radar=radar_accel, op=op_accel):
          if age_us and expected == op_accel:
            expected = min(op_accel, radar_accel)  # the hand-back rule
          stock = self._radar(accel=radar_accel, ctr=9)
          built, out = self._build(stock, self._accel_msg(op_accel), age_us=age_us)
          self.assertTrue(built)
          self.assertEqual(round(expected * 1024), self._accel_raw(out))
          self.assertEqual(10, out[6] & 0xF)
          self.assertEqual(crz_info_checksum(out), out[7])

  # The CX-5 radar's cruise frames, one of each pattern its ACC-active frames took in drives 000001a5-a9
  # (36,000 frames): cruising, holding a stop, and the release pulse; and whether the radar holds.
  CX5_CRUISE_FRAMES = (("01ffe230a68006c1", False), ("01ffe200868418ff", True), ("01ffe1ffe68043b6", False))

  def test_the_cx5_radars_cruise_frames_are_not_emergencies(self):
    self._engage()
    self._speed(0)
    for hexdat, radar_holds in self.CX5_CRUISE_FRAMES:
      with self.subTest(frame=hexdat):
        dat = bytes.fromhex(hexdat)
        self.assertEqual(crz_info_checksum(dat), dat[7])
        built, out = self._build(make_msg(0, 0x21b, 8, dat), self._accel_msg(-1.0, stopping=True))
        self.assertTrue(built)
        if radar_holds:
          # the radar's own hold stays the radar's, accel and all: an emergency would splice ours in
          self.assertEqual(dat[0:6], out[0:6])
        else:
          # openpilot's accel and stop bits go in, which an emergency never takes
          self.assertEqual(-1024, self._accel_raw(out))
          self.assertEqual((True, True, False), self._stop_bits(out))

  def _emergency(self, bits, **kwargs):
    return radar_emergency_msg(self.packer, RADAR_EMERGENCY_BITS[bits], **kwargs)

  def test_an_emergency_takes_the_harder_accel(self):
    # route 000001a8 t=416.4: the radar warned while its own cruise command still asked for +0.5 and
    # openpilot braked at -2.4. Whatever the radar's frame carries, the car never gets less braking
    # than either asks for
    self._engage()
    self._moving(True)
    cases = [("full_aeb", *case) for case in ((-2.4, 0.5, -2.4), (-1.0, -2.0, -2.0), (1.0, -0.5, -0.5), (0.5, 1.0, 0.5))]
    # each pattern is an emergency: a plain frame would race openpilot's +1.0
    cases += [(bits, 1.0, -0.5, -0.5) for bits in RADAR_EMERGENCY_BITS]
    for bits, op_accel, radar_accel, expected in cases:
      for age_us in (0, 60000):
        with self.subTest(bits=bits, op=op_accel, radar=radar_accel, age=age_us):
          built, out = self._build(self._emergency(bits, accel=radar_accel, ctr=4), self._accel_msg(op_accel), age_us=age_us)
          self.assertTrue(built)
          self.assertEqual(round(expected * 1024), self._accel_raw(out))
          self.assertEqual(5, out[6] & 0xF)

  def test_an_emergency_frame_is_the_radars_but_for_accel_and_counter(self):
    self._engage()
    radar_states = ((dict(), self._accel_msg(-1.0, stopping=True)), (dict(resume=True), self._accel_msg(0.5)),
                    (dict(stopping=True, stopping_2=True), self._accel_msg(0.3, resume=True)))
    # every radar state at every speed on the full AEB, and each pattern where a plain frame takes our stop bits
    cases = [(kph, "full_aeb", radar_kw, op) for kph in (0, 2, 60) for radar_kw, op in radar_states]
    cases += [(0, bits, *radar_states[0]) for bits in RADAR_EMERGENCY_BITS]
    for kph, bits, radar_kw, op in cases:
      with self.subTest(kph=kph, bits=bits, radar=radar_kw):
        self._speed(kph)
        stock = self._emergency(bits, accel=-0.5, ctr=11, **radar_kw)
        sent = bytes(stock[0].data[0:8])
        built, out = self._build(stock, op)
        self.assertTrue(built)
        # no stop or release bit of ours, the radar's own kept: every bit outside the accel field
        # (bits 17..29), the counter and the checksum is the radar's
        keep = (0xFF, 0xFF, 0xFC, 0x00, 0x1F, 0xFF, 0xF0)
        self.assertEqual([a & m for a, m in zip(sent[:7], keep, strict=True)], [b & m for b, m in zip(out[:7], keep, strict=True)])
        self.assertEqual(12, out[6] & 0xF)

  def test_an_emergency_frame_keeps_the_radars_checksum_rule(self):
    # the radar's sum over bits it has never been seen to set is unknown: ours (which leaves bits 40-43
    # and 54-55 out) or the Mazda 6 brake ECU's (all of bytes 0..6). The race frame passes whichever
    # the radar's did, so the brake ECU takes it as it would the radar's
    self._engage()
    self._moving(True)
    for rule in (crz_info_checksum, full_sum_checksum):
      for bits in RADAR_EMERGENCY_BITS:
        with self.subTest(rule=rule.__name__, bits=bits):
          stock = self._emergency(bits, checksum=rule, accel=0.5, ctr=15)
          built, out = self._build(stock, self._accel_msg(-2.4))
          self.assertTrue(built)
          self.assertEqual(rule(out), out[7])
          self.assertEqual(0, out[6] & 0xF)

  def test_the_hand_back_lasts_through_an_emergency(self):
    # openpilot stopped sending (a fault mid-stop): the harder of its last request and the radar's
    # holds past the second for as long as the radar's frame shows the emergency
    self._engage()
    self._moving(True)
    built, out = self._build(self._emergency("full_aeb", accel=0.5), self._accel_msg(-2.4), age_us=5000000)
    self.assertTrue(built)
    self.assertEqual(round(-2.4 * 1024), self._accel_raw(out))
    self.assertFalse(self._build(self._radar(accel=0.5), self._accel_msg(-2.4), age_us=5000000)[0])

  def test_an_emergency_under_the_gas_is_the_radars_braking(self):
    # the driver's pedal: never more braking than the radar's, which in an emergency is all of it
    self._engage()
    self._speed(60)
    self._press_gas()
    for op_accel, radar_accel, expected in ((0.5, -2.0, -2.0), (-1.0, 0.5, 0.0), (-3.0, -1.0, -1.0)):
      with self.subTest(op=op_accel, radar=radar_accel):
        built, out = self._build(self._emergency("full_aeb", accel=radar_accel), self._accel_msg(op_accel))
        self.assertTrue(built)
        self.assertEqual(round(expected * 1024), self._accel_raw(out))

  def test_an_emergency_never_races_disengaged_or_in_the_probe(self):
    self._moving(True)
    self.safety.set_controls_allowed(False)
    self.assertFalse(self._build(self._emergency("full_aeb"), self._accel_msg(-1.0))[0])
    self.safety.set_safety_hooks(CarParams.SafetyModel.mazda, RACE | MazdaSafetyFlags.RACE_PROBE)
    self.safety.init_tests()
    self._moving(False)
    self.assertTrue(self._build(self._radar(active=False), self._accel_msg(-1.0))[0])
    self.assertFalse(self._build(self._emergency("full_aeb", active=False), self._accel_msg(-1.0))[0])

  def test_the_hand_back_lasts_a_second_moving_and_through_a_standstill(self):
    self._engage()
    self._moving(True)
    self.assertTrue(self._build(self._radar(accel=1.9), self._accel_msg(-1.0), age_us=999999)[0])
    self.assertFalse(self._build(self._radar(accel=1.9), self._accel_msg(-1.0), age_us=1000000)[0])
    self._moving(False)
    self.assertTrue(self._build(self._radar(accel=1.9), self._accel_msg(-1.0), age_us=0xFFFFFFFF)[0])

  def test_the_hand_back_keeps_the_radars_hold(self):
    self._engage()
    self._moving(False)
    stock = self._radar(accel=-1.5, ctr=2, stopping=True)
    built, out = self._build(stock, self._accel_msg(-0.5), age_us=60000)
    self.assertTrue(built)
    self.assertEqual(bytes(stock[0].data[0:6]), out[0:6])

  @staticmethod
  def _stop_bits(out):
    return bool(out[5] & 0x04), bool(out[6] & 0x10), bool(out[6] & 0x40)

  def _speed(self, kph):
    for _ in range(6):
      self._rx(self._speed_msg(kph))

  def _press_gas(self):
    self._rx(self._user_gas_msg(self.GAS_PRESSED_THRESHOLD + 1))
    self.assertTrue(self.safety.get_gas_pressed_prev())

  def test_the_race_runs_through_the_gas(self):
    # the PCM lets the pedal win over the cruise command, as it does over stock MRCC's: the race
    # keeps openpilot's command in, so the radar's never gets the PCM for the press
    self._engage()
    self._speed(60)
    self._press_gas()
    for accel in (-2.0, 0.5):
      self.assertTrue(self._tx(self._accel_msg(accel)), accel)
      built, out = self._build(self._radar(accel=-2.5), self._accel_msg(accel))
      self.assertTrue(built)
      self.assertEqual(round(accel * 1024), self._accel_raw(out))
    # out of range or disengaged, still nothing
    self.assertFalse(self._tx(self._accel_msg(-3.75)))
    self.safety.set_controls_allowed(False)
    self.assertFalse(self._tx(self._accel_msg(-1.0)))
    self.assertFalse(self._build(self._radar(accel=0.3), self._accel_msg(-1.0))[0])

  def test_no_more_braking_than_the_radar_under_gas(self):
    # under a press the PCM gets no more braking than stock would send: the radar's, or none
    self._engage()
    self._speed(60)
    cases = [(-2.0, -0.3, -0.3), (-2.0, 0.5, 0.0), (0.5, -1.0, 0.5), (-0.2, -1.0, -0.2), (-2.0, -3.8, -3.8)]
    for gas in (False, True):
      self._rx(self._user_gas_msg(self.GAS_PRESSED_THRESHOLD + 1 if gas else 0))
      for op, radar, pressed in cases:
        built, out = self._build(self._radar(accel=radar), self._accel_msg(op))
        self.assertTrue(built)
        expected = pressed if gas else (radar if radar < -3.5 else op)
        self.assertAlmostEqual(expected, self._accel_raw(out) / 1024, delta=0.01, msg=(gas, op, radar))

  def test_no_stop_bits_against_the_gas(self):
    self._engage()
    self._speed(0)
    self._press_gas()
    # openpilot's stop, its release pulse, and a stale request handing back at a standstill
    for op, age_us in ((self._accel_msg(-1.0, stopping=True), 0), (self._accel_msg(0.1, resume=True), 0),
                       (self._accel_msg(-1.0), 200000)):
      built, out = self._build(self._radar(accel=1.9), op, age_us=age_us)
      self.assertTrue(built)
      self.assertEqual((False, False, False), self._stop_bits(out))

  def test_openpilots_stop_bits_go_into_the_race_frame(self):
    # the radar asks the body to hold only at a stop it planned: openpilot's own needs the bits
    self._engage()
    self._speed(0)
    built, out = self._build(self._radar(accel=1.9, ctr=7), self._accel_msg(-1.0, stopping=True))
    self.assertTrue(built)
    self.assertEqual((True, True, False), self._stop_bits(out))
    self.assertEqual(-1024, self._accel_raw(out))
    self.assertEqual(8, out[6] & 0xF)
    self.assertEqual(crz_info_checksum(out), out[7])
    # the release pulse
    built, out = self._build(self._radar(accel=1.9), self._accel_msg(0.1, resume=True))
    self.assertEqual((False, False, True), self._stop_bits(out))
    self.assertEqual(crz_info_checksum(out), out[7])
    # nothing asked, nothing added
    built, out = self._build(self._radar(accel=1.9), self._accel_msg(-1.0))
    self.assertEqual((False, False, False), self._stop_bits(out))

  def test_stop_bits_only_at_a_crawl(self):
    self._engage()
    for kph, expected in ((0, True), (2.9, True), (3.1, False), (30, False)):
      with self.subTest(kph=kph):
        self._speed(kph)
        _, out = self._build(self._radar(accel=1.9), self._accel_msg(-1.0, stopping=True))
        self.assertEqual((expected, expected, False), self._stop_bits(out))
        _, out = self._build(self._radar(accel=1.9), self._accel_msg(0.1, resume=True))
        self.assertEqual((False, False, expected), self._stop_bits(out))
        # the accel races either way
        self.assertEqual(round(0.1 * 1024), self._accel_raw(out))

  def test_stopping_never_rides_an_accelerating_request(self):
    self._engage()
    self._speed(0)
    _, out = self._build(self._radar(accel=1.9), self._accel_msg(0.5, stopping=True))
    self.assertEqual((False, False, False), self._stop_bits(out))
    _, out = self._build(self._radar(accel=1.9), self._accel_msg(0.0, stopping=True))
    self.assertEqual((True, True, False), self._stop_bits(out))
    # and never together with the release pulse
    msg = self.packer.make_can_msg_safety("CRZ_INFO", 0, {"ACCEL_CMD": -1.0, "ACC_ACTIVE": 1, "STOPPING": 1, "RESUME_UNLATCHING": 1})
    _, out = self._build(self._radar(accel=1.9), msg)
    self.assertEqual((True, True, False), self._stop_bits(out))

  def test_the_radars_hold_keeps_its_own_bits(self):
    self._engage()
    self._speed(0)
    for kwargs in (dict(stopping=True), dict(stopping_2=True)):
      with self.subTest(**kwargs):
        stock = self._radar(accel=-1.0, ctr=2, **kwargs)
        _, out = self._build(stock, self._accel_msg(-0.5, stopping=True))
        self.assertEqual(bytes(stock[0].data[0:6]), out[0:6])
        self.assertEqual(stock[0].data[6] & 0xF0, out[6] & 0xF0)

  def test_the_radars_release_pulse_is_kept_only_for_a_launch(self):
    # openpilot is launching: the pulse is the radar's answer to our release, keep it whole
    self._engage()
    self._speed(0)
    stock = self._radar(accel=1.2, ctr=2, resume=True)
    _, out = self._build(stock, self._accel_msg(0.5))
    self.assertEqual(bytes(stock[0].data[0:6]), out[0:6])
    self.assertEqual(stock[0].data[6] & 0xF0, out[6] & 0xF0)
    self.assertEqual(crz_info_checksum(out), out[7])

  def test_the_radars_release_pulse_never_breaks_openpilots_stop(self):
    # the radar pulses when the body starts a hold it did not plan, with its own go accel: passed
    # through, each pulse released the body and pushed the car on (route 1542a9aa677a0bcb/000001b6)
    self._engage()
    for kph in (0, 1):
      with self.subTest(kph=kph):
        self._speed(kph)
        built, out = self._build(self._radar(accel=1.98, ctr=4, resume=True), self._accel_msg(-0.4, stopping=True))
        self.assertTrue(built)
        self.assertEqual((True, True, False), self._stop_bits(out))
        self.assertEqual(round(-0.4 * 1024), self._accel_raw(out))
        self.assertEqual(5, out[6] & 0xF)
        self.assertEqual(crz_info_checksum(out), out[7])
    # braking without the stop bits: ours, and no pulse
    _, out = self._build(self._radar(accel=1.98, resume=True), self._accel_msg(-0.4))
    self.assertEqual((False, False, False), self._stop_bits(out))
    self.assertEqual(round(-0.4 * 1024), self._accel_raw(out))
    # nor a stopped request that still reads zero
    _, out = self._build(self._radar(accel=1.98, resume=True), self._accel_msg(0.0, stopping=True))
    self.assertEqual((True, True, False), self._stop_bits(out))
    self.assertEqual(0, self._accel_raw(out))

  def test_the_hand_back_ignores_the_radars_release_pulse(self):
    # openpilot went quiet at a stop: still nothing positive, still the hold
    self._engage()
    self._speed(0)
    _, out = self._build(self._radar(accel=1.9, resume=True), self._accel_msg(-1.0), age_us=60000)
    self.assertEqual((True, True, False), self._stop_bits(out))
    self.assertEqual(-1024, self._accel_raw(out))
    self.assertEqual(crz_info_checksum(out), out[7])

  def test_the_hand_back_asks_the_body_to_hold_a_standstill(self):
    # openpilot went quiet stopped: without STOPPING the body gives the stop up 2.7 s in
    self._engage()
    self._speed(0)
    _, out = self._build(self._radar(accel=1.9), self._accel_msg(-1.0), age_us=60000)
    self.assertEqual((True, True, False), self._stop_bits(out))
    self.assertEqual(crz_info_checksum(out), out[7])
    self._speed(2)
    _, out = self._build(self._radar(accel=1.9), self._accel_msg(-1.0), age_us=60000)
    self.assertEqual((False, False, False), self._stop_bits(out))

  def test_the_hand_back_ends_with_the_radar_or_a_disengage(self):
    cases = {
      "radar_idle": dict(stock=dict(active=False)),
      "not_allowed": dict(allowed=False),
    }
    for name, case in cases.items():
      with self.subTest(case=name):
        self.setUp()
        self.safety.set_controls_allowed(case.get("allowed", True))
        self.assertFalse(self._build(self._radar(**case.get("stock", {})), self._accel_msg(-1.0), age_us=60000)[0])

  def test_radar_crz_info_is_checked(self):
    good = self._radar(ctr=0)
    self.assertTrue(self._rx(good))
    bad = bytearray(good[0].data[0:8])
    bad[6] = (bad[6] & 0xF0) | 1
    self.assertFalse(self._rx(make_msg(0, 0x21b, 8, bytes(bad))))  # checksum no longer matches
    bad[7] = crz_info_checksum(bad)
    self.assertTrue(self._rx(make_msg(0, 0x21b, 8, bytes(bad))))

  def test_radar_crz_info_is_no_relay_malfunction(self):
    for _ in range(10):
      self._rx(self._radar())
    self.assertFalse(self.safety.get_relay_malfunction())

  def test_stopping_2_alone_asks_for_the_hold(self):
    self._engage()
    self._speed(0)
    msg = self.packer.make_can_msg_safety("CRZ_INFO", 0, {"ACCEL_CMD": -1.0, "ACC_ACTIVE": 1, "STOPPING_2": 1})
    _, out = self._build(self._radar(accel=1.9), msg)
    self.assertEqual((True, True, False), self._stop_bits(out))

  def test_a_malformed_request_never_races(self):
    self._engage()
    self._moving(True)
    op = self._accel_msg(1.0)
    dat = bytes(op[0].data[0:8])
    stock = self._radar()
    self.assertTrue(self._build(stock, op)[0])
    for name, s, o in (("op_addr", stock, make_msg(0, 0x21c, 8, dat)),
                       ("op_len", stock, make_msg(0, 0x21b, 7, dat[:7])),
                       ("stock_len", make_msg(0, 0x21b, 7, bytes(stock[0].data[0:7])), op),
                       ("op_accel", stock, self._accel_msg(2.5))):
      with self.subTest(case=name):
        self.assertFalse(self._build(s, o)[0])

  def test_no_race_without_the_race_param(self):
    self.safety.set_safety_hooks(CarParams.SafetyModel.mazda, MazdaSafetyFlags.EPS_HW)
    self.assertEqual(libsafety_py.ffi.NULL, self.safety.safety_race_slot())
    self._engage()
    self.assertFalse(self._build(self._radar(), self._accel_msg(1.0))[0])

  def test_no_race_in_a_mode_without_a_slot(self):
    self.safety.set_safety_hooks(CarParams.SafetyModel.noOutput, 0)
    self.assertEqual(libsafety_py.ffi.NULL, self.safety.safety_race_slot())
    self.assertFalse(self._build(self._radar(), self._accel_msg(1.0))[0])

  def test_no_race_under_a_relay_malfunction(self):
    self._engage()
    self.safety.set_relay_malfunction(True)
    self.assertFalse(self._build(self._radar(), self._accel_msg(1.0))[0])
    self.safety.set_relay_malfunction(False)

  def test_copies_that_offer_different_slots_offer_none(self):
    self.safety.safety_b.setup.mazda_pcm_hold = True
    self.assertEqual(libsafety_py.ffi.NULL, self.safety.safety_race_slot())
    self.assertTrue(self.safety.safety_redundancy_fault)
    self.setUp()  # clears the fault tearDown checks

  # Parked race calibration (race_probe.py, MazdaSafetyFlags.RACE_PROBE): the race runs only parked with
  # the radar's ACC off, where the PCM ignores the accel, and any in-range request may be sent there.
  def _probe(self):
    self.safety.set_safety_hooks(CarParams.SafetyModel.mazda, RACE | MazdaSafetyFlags.RACE_PROBE)
    self.safety.init_tests()
    self._speed(0)

  def test_probe_slot(self):
    self._probe()
    slot = self.safety.safety_race_slot()
    self.assertEqual((0x21b, 0, True), (slot.addr, slot.period_us, slot.probe))

  def test_probe_races_only_parked_with_the_radar_off(self):
    self._probe()
    op = self._accel_msg(1.5)
    built, out = self._build(self._radar(active=False, ctr=4), op)
    self.assertTrue(built)
    self.assertEqual(round(1.5 * 1024), self._accel_raw(out))
    self.assertEqual(5, out[6] & 0xF)
    # never the stop bits, even when openpilot's request carries them
    _, out = self._build(self._radar(active=False), self._accel_msg(-1.0, stopping=True))
    self.assertEqual((False, False, False), self._stop_bits(out))
    for name, stock, msg, age_us in (("radar_on", self._radar(active=True), op, 0),
                                     ("stale", self._radar(active=False), op, 60000),
                                     ("out_of_range", self._radar(active=False), self._accel_msg(2.5), 0)):
      with self.subTest(case=name):
        self.assertFalse(self._build(stock, msg, age_us=age_us)[0])
    self._moving(True)
    self.assertFalse(self._build(self._radar(active=False), op)[0])

  def test_probe_requests_need_no_engagement_parked(self):
    self._probe()
    self.assertTrue(self._tx(self._accel_msg(1.5)))
    self.assertFalse(self._tx(self._accel_msg(2.5)))
    self._moving(True)
    self.assertFalse(self._tx(self._accel_msg(1.5)))


class TestMazdaRadarTeardownSafety(TestMazdaEpsSafety, common.LongitudinalAccelSafetyTest):
  """Radar-teardown longitudinal (the alternative to the race): the radar is silenced over UDS and
  openpilot replaces its frames on both sides of the harness. LONG always travels with the EPS bit."""

  TX_MSGS = [[0x243, 0], [0x09d, 0], [0x440, 0], [0x21b, 0], [0x21c, 0], [0x499, 0],
             [0x361, 0], [0x362, 0], [0x363, 0], [0x364, 0], [0x365, 0], [0x366, 0], [0x764, 0],
             [0x21b, 2], [0x21c, 2], [0x499, 2], [0x361, 2], [0x362, 2], [0x363, 2], [0x364, 2], [0x365, 2], [0x366, 2]]

  SAFETY_PARAM = MazdaSafetyFlags.LONG | MazdaSafetyFlags.EPS_HW
  # develop's gas reading: any pedal is a press, no hold
  GAS_PRESSED_THRESHOLD = 0

  def setUp(self):
    self.packer = CANPackerSafety("mazda_2017")
    self.safety = libsafety_py.libsafety
    self.safety.set_safety_hooks(CarParams.SafetyModel.mazda, self.SAFETY_PARAM)
    self.safety.init_tests()

  def test_gas_pressed_hold(self):
    for gas in (0, 1, 16, 32, 4095, 15, 0):
      self._rx(self._user_gas_msg(gas))
      self.assertEqual(gas > 0, self.safety.get_gas_pressed_prev(), gas)

  def _pcm_status_msg(self, enable):
    values = {"ACC_ACTIVE": enable, "BRAKE_ON": 0}
    return self.packer.make_can_msg_safety("PEDALS", 0, values)

  def _accel_msg(self, accel: float, bus: int = 0, active: bool = False):
    values = {"ACCEL_CMD": accel, "ACC_ACTIVE": active}
    return self.packer.make_can_msg_safety("CRZ_INFO", bus, values)

  def _crz_ctrl_cmd_msg(self, active: bool, bus: int = 0):
    values = {"CRZ_ACTIVE": active}
    return self.packer.make_can_msg_safety("CRZ_CTRL", bus, values)

  def _press_set(self):
    # arm the driver-intent qualifier the way every logged engagement does: a wheel press
    # lands 30-70 ms before PEDALS.ACC_ACTIVE rises
    self._rx(self._button_msg(set_m=True))

  def test_enable_control_allowed_from_cruise(self):
    # the common test plus the driver-intent qualifier this mode requires
    self._press_set()
    super().test_enable_control_allowed_from_cruise()

  def test_cruise_without_button_never_arms(self):
    # PEDALS.ACC_ACTIVE alone is the body answering our own fabricated frames; without a
    # SET/RES press heard from the wheel it must not arm controls
    self._rx(self._pcm_status_msg(False))
    for _ in range(12):
      self._rx(self._pcm_status_msg(True))
      self.assertFalse(self.safety.get_controls_allowed())

  def test_button_window_expires(self):
    self._press_set()
    # 10 Hz CRZ_BTNS: run the countdown past the 1 s window with idle button frames
    for _ in range(12):
      self._rx(self._button_msg())
    self._rx(self._pcm_status_msg(True))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_button_window_counts_each_frame_once(self):
    # both safety copies count CRZ_BTNS frames, each once per frame: the window is 10 frames
    for idle, allowed in ((9, True), (10, False)):
      with self.subTest(idle=idle):
        self._reset_safety_hooks()
        self._rx(self._pcm_status_msg(False))
        self._press_set()
        for _ in range(idle):
          self._rx(self._button_msg())
        self._rx(self._pcm_status_msg(True))
        self.assertEqual(allowed, self.safety.get_controls_allowed())

  def test_armed_controls_latch_past_the_window(self):
    self._press_set()
    self._rx(self._pcm_status_msg(True))
    self.assertTrue(self.safety.get_controls_allowed())
    # the window expiring must not drop an active engagement
    for _ in range(12):
      self._rx(self._button_msg())
      self._rx(self._pcm_status_msg(True))
      self.assertTrue(self.safety.get_controls_allowed())
    self._rx(self._pcm_status_msg(False))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_each_engage_button_arms(self):
    for btn in ("set_m", "set_p", "resume"):
      self._rx(self._button_msg(**{btn: True}))
      self._rx(self._pcm_status_msg(True))
      self.assertTrue(self.safety.get_controls_allowed(), btn)
      self._rx(self._pcm_status_msg(False))

  def test_cancel_button_exits_controls(self):
    self._press_set()
    self._rx(self._pcm_status_msg(True))
    self.assertTrue(self.safety.get_controls_allowed())
    # the driver's cancel press always exits controls
    self._rx(self._button_msg(cancel=True))
    self.assertFalse(self.safety.get_controls_allowed())
    # ACC_ACTIVE alone does not re-arm without a fresh button press
    self._rx(self._pcm_status_msg(True))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_camera_bus_accel_actuation_limits(self):
    # the synthetic radar frames are duplicated onto the camera bus; same limits apply there
    for accel in (self.MIN_ACCEL - 1, self.MIN_ACCEL, self.INACTIVE_ACCEL, self.MAX_ACCEL, self.MAX_ACCEL + 1):
      for controls_allowed in (True, False):
        self.safety.set_controls_allowed(controls_allowed)
        should_tx = controls_allowed and self.MIN_ACCEL <= accel <= self.MAX_ACCEL
        should_tx = should_tx or accel == self.INACTIVE_ACCEL
        self.assertEqual(should_tx, self._tx(self._accel_msg(accel, bus=2)))

  def test_stock_crz_info_standby_allowed(self):
    # every not-controlling stock pattern pegs the command field high: main-off standby and
    # both armed-idle variants (ACC_SET_ALLOWED follows the brake). All must pass byte-exactly,
    # checksum included, instead of being decoded as a huge accel command.
    def pegged_frame(d4, d5, counter):
      dat = bytes([0x01, 0xff, 0xe3, 0xff, d4, d5, counter])
      return dat + bytes([(0xff - sum(dat)) & 0xff])

    for controls_allowed in (False, True):
      self.safety.set_controls_allowed(controls_allowed)
      for bus in (0, 2):
        for d4, d5 in ((0xc0, 0x00), (0xc0, 0x80), (0xc4, 0x80)):
          for counter in range(16):
            self.assertTrue(self._tx(common.make_msg(bus, 0x21b, 8, pegged_frame(d4, d5, counter))))

        bad_checksum = bytes.fromhex("01ffe3ffc0000000")
        self.assertFalse(self._tx(common.make_msg(bus, 0x21b, 8, bad_checksum)))
        # a pegged frame claiming ACC_ACTIVE must never ride the standby allowance
        self.assertFalse(self._tx(common.make_msg(bus, 0x21b, 8, pegged_frame(0xc6, 0x80, 0x00))))
        # and pegged with stop bits set is not a stock pattern either
        self.assertFalse(self._tx(common.make_msg(bus, 0x21b, 8, pegged_frame(0xc0, 0x84, 0x00))))

  def test_stock_crz_info_standby_is_byte_exact(self):
    # one byte off the stock standby frame, checksum valid: the pegged command is read as a
    # command and fails the accel limits
    standby = bytes([0x01, 0xff, 0xe3, 0xff, 0xc0, 0x00, 0x00])
    self.safety.set_controls_allowed(True)
    for bus in (0, 2):
      for i, val in ((0, 0x00), (1, 0xfe), (2, 0xe7), (3, 0xfe), (6, 0x10)):
        dat = bytearray(standby)
        dat[i] = val
        dat.append((0xff - sum(dat)) & 0xff)
        self.assertFalse(self._tx(common.make_msg(bus, 0x21b, 8, bytes(dat))), f"{bus=} byte {i}")

  def test_empty_radar_tracks_allowed(self):
    radar_messages = {
      0x499: bytes.fromhex("0008c00000000000"),
      0x361: bytes.fromhex("fff7fefe1fc00080"),
      0x362: bytes.fromhex("fff7fefe1fc78c80"),
      0x363: bytes.fromhex("fff7fefe1fc00000"),
      0x364: bytes.fromhex("fff7fefe1fc00000"),
      0x365: bytes.fromhex("fff7fe7ffbff3fc0"),
      0x366: bytes.fromhex("fff7fe7ffbff3fc0"),
    }

    for controls_allowed in (False, True):
      self.safety.set_controls_allowed(controls_allowed)
      for bus in (0, 2):
        for addr, dat in radar_messages.items():
          self.assertTrue(self._tx(common.make_msg(bus, addr, 8, dat)))

    # the tracks carry the controller's counter in byte 7's low nibble; the static frame has none
    self.safety.set_controls_allowed(True)
    for addr, dat in radar_messages.items():
      for counter in range(1, 16):
        counted = dat[:7] + bytes([dat[7] | counter])
        self.assertEqual(addr != 0x499, self._tx(common.make_msg(0, addr, 8, counted)), f"{addr=:#x} {counter=}")

  def test_g46l_radar_static_allowed(self):
    # the 2016.5 G46L body's own static capture; the 2022 one above is not its frame, and
    # the G46L never sends track messages at all
    for controls_allowed in (False, True):
      self.safety.set_controls_allowed(controls_allowed)
      for bus in (0, 2):
        self.assertTrue(self._tx(common.make_msg(bus, 0x499, 8, bytes.fromhex("0098400000000000"))))

    self.safety.set_controls_allowed(True)
    for bus in (0, 2):
      self.assertFalse(self._tx(common.make_msg(bus, 0x499, 8, bytes.fromhex("0098400100000000"))))

  def test_unexpected_radar_tracks_blocked(self):
    bad_messages = {
      0x499: bytes.fromhex("0008c00100000000"),
      0x361: bytes.fromhex("fff7fefe1fc00180"),
      0x362: bytes.fromhex("fff7fefe1fc00080"),
      0x363: bytes.fromhex("fff7fefe1fc00080"),
      0x364: bytes.fromhex("fff7fefe1fc00080"),
      0x365: bytes.fromhex("fff7fe7ffbff3f80"),
      0x366: bytes.fromhex("fff7fe7ffbff3f80"),
    }

    self.safety.set_controls_allowed(True)
    for bus in (0, 2):
      for addr, dat in bad_messages.items():
        self.assertFalse(self._tx(common.make_msg(bus, addr, 8, dat)))

    # no lead is advertised, so an occupied track is never ours, engaged or not
    occupied = [
      "0a4000001c000000",  # stopped lead at 10.25 m, the retired straight-ahead template
      "229e00007c00000e",  # lead at 34.56 m at the retired capture's -8 deg angle
    ]
    for controls_allowed in (False, True):
      self.safety.set_controls_allowed(controls_allowed)
      for bus in (0, 2):
        for addr in range(0x361, 0x367):
          for hexdat in occupied:
            self.assertFalse(self._tx(common.make_msg(bus, addr, 8, bytes.fromhex(hexdat))))

  def test_radar_uds_allowlist(self):
    # tester present and session control only, main bus only
    self.assertTrue(self._tx(common.make_msg(0, 0x764, 8, bytes.fromhex("023e800000000000"))))
    self.assertTrue(self._tx(common.make_msg(0, 0x764, 8, bytes.fromhex("0210010000000000"))))
    self.assertTrue(self._tx(common.make_msg(0, 0x764, 8, bytes.fromhex("0210020000000000"))))
    self.assertFalse(self._tx(common.make_msg(0, 0x764, 8, bytes.fromhex("0210030000000000"))))
    self.assertFalse(self._tx(common.make_msg(0, 0x764, 8, bytes.fromhex("0227010000000000"))))
    self.assertFalse(self._tx(common.make_msg(2, 0x764, 8, bytes.fromhex("023e800000000000"))))

  def test_crz_ctrl_active_gated_on_controls(self):
    for bus in (0, 2):
      self.safety.set_controls_allowed(False)
      self.assertFalse(self._tx(self._crz_ctrl_cmd_msg(True, bus)))
      self.assertTrue(self._tx(self._crz_ctrl_cmd_msg(False, bus)))

      self.safety.set_controls_allowed(True)
      self.assertTrue(self._tx(self._crz_ctrl_cmd_msg(True, bus)))

  def _pedals_msg(self, armed, brake=0):
    # PEDALS with MRCC armed-but-idle (ACC_OFF), the state that persists across ignition
    values = {"ACC_OFF": armed, "BRAKE_ON": brake}
    return self.packer.make_can_msg_safety("PEDALS", 0, values)

  def _armed(self):
    # one armed PEDALS sample is main: no radar takeover, no synthetic frame, no latch
    self.safety.set_mads_params(True, False, False)
    self._rx(self._pedals_msg(True))
    self.assertTrue(self.safety.get_acc_main_on())
    self.assertTrue(self.safety.get_controls_allowed_lateral())

  def test_acc_main_follows_armed_state_from_boot(self):
    # MADS lateral needs only the main switch; the radar takeover gates cruise (controls_allowed
    # needs a SET-qualified engaged edge)
    self._armed()
    self.assertTrue(self._tx(self._torque_cmd_msg(5)))
    self.assertFalse(self.safety.get_controls_allowed())

  def _main_off(self, samples, brake):
    for _ in range(samples):
      self._rx(self._pedals_msg(armed=False, brake=brake))

  def test_acc_main_follows_armed_state_both_ways(self):
    # acc_main_on tracks PEDALS arming both ways (main off must still exit)
    self._armed()
    self._main_off(DEBOUNCE, brake=False)
    self.assertFalse(self.safety.get_acc_main_on())
    self._rx(self._pedals_msg(True))
    self.assertTrue(self.safety.get_acc_main_on())
    self.assertTrue(self.safety.get_controls_allowed_lateral())

  def test_main_off_lands_after_the_debounce(self):
    # brake or no brake: a cancel mashed under braking (route 7f9e3ff336), the KE's MODE_X
    # main-off at a stop (route_ke_0b), and a main-off with no visible button all land
    for brake in (False, True):
      self._armed()
      self._main_off(DEBOUNCE - 1, brake)
      self.assertTrue(self.safety.get_acc_main_on())
      self.assertTrue(self.safety.get_controls_allowed_lateral())
      self._main_off(1, brake)
      self.assertFalse(self.safety.get_acc_main_on())
      self.assertFalse(self.safety.get_controls_allowed_lateral())

  def test_main_stays_off_past_the_debounce(self):
    self._armed()
    self._main_off(3 * DEBOUNCE, brake=False)
    self.assertFalse(self.safety.get_acc_main_on())
    self.assertFalse(self.safety.get_controls_allowed_lateral())
    self._rx(self._pedals_msg(True))
    self.assertTrue(self.safety.get_acc_main_on())

  def test_short_dropout_is_held(self):
    self._armed()
    for _ in range(3):
      self._main_off(DEBOUNCE - 1, brake=True)
      self.assertTrue(self.safety.get_acc_main_on())
      self._rx(self._pedals_msg(armed=True, brake=True))

  def test_main_toggled_at_a_stop_re_arms(self):
    # route 000001c9--0b2a64a214 seg 0: main toggled at a red light with the brake held. If
    # main does not fall here, the next press has no rising edge, lateral never re-arms, and
    # MADS runs into Controls Mismatch: Lateral
    self._armed()
    self._main_off(DEBOUNCE, brake=True)
    self.assertFalse(self.safety.get_controls_allowed_lateral())
    self._rx(self._pedals_msg(armed=True, brake=True))
    self.assertTrue(self.safety.get_acc_main_on())
    self.assertTrue(self.safety.get_controls_allowed_lateral())

  def test_cancel_exits_controls_at_once(self):
    self._armed()
    self.safety.set_controls_allowed(True)
    self._rx(self._button_msg(cancel=True))
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertTrue(self.safety.get_acc_main_on())

  def test_crz_info_active_gated_on_controls(self):
    # ACC_ACTIVE mirrors CRZ_CTRL's gate: an engaged-claiming accel frame must not flow while
    # controls are not allowed. The body raises PEDALS.ACC_ACTIVE off the SET press before
    # our first engaged frame in every logged engagement, so there is no deadlock.
    for bus in (0, 2):
      for active in (False, True):
        msg = self._accel_msg(self.INACTIVE_ACCEL, bus=bus, active=active)
        self.safety.set_controls_allowed(False)
        self.assertEqual(not active, self._tx(msg))
        self.safety.set_controls_allowed(True)
        self.assertTrue(self._tx(msg))

  def test_both_longitudinal_modes_set_run_neither(self):
    # LONG and RADAR_RACE exclude each other: with both bits set no longitudinal frame goes out
    self.safety.set_safety_hooks(CarParams.SafetyModel.mazda, self.SAFETY_PARAM | MazdaSafetyFlags.RADAR_RACE)
    self.safety.init_tests()
    self.safety.set_controls_allowed(True)
    self.assertFalse(self._tx(self._accel_msg(0., bus=2)))
    self.assertFalse(self._tx(self._crz_ctrl_cmd_msg(False)))
    self.assertFalse(self._tx(common.make_msg(0, 0x764, 8, bytes.fromhex("023e800000000000"))))


class MazdaTjaButtonBase(common.SafetyTestBase):
  """MADS on, the TJA button declared (or not) through the sunnypilot safety param."""

  TJA_BUTTON = False

  def setUp(self):
    self.packer = CANPackerSafety("mazda_2017")
    self.safety = libsafety_py.libsafety
    self._init(tja_button=self.TJA_BUTTON)

  def _init(self, tja_button, param=0):
    # _reset_safety_hooks rebuilds the hooks from _safety_param_sp
    self._safety_param_sp = MazdaSafetyFlagsSP.TJA_BUTTON if tja_button else 0
    self.safety.set_current_safety_param_sp(self._safety_param_sp)
    self.safety.set_safety_hooks(CarParams.SafetyModel.mazda, param)
    self.safety.init_tests()
    self.safety.set_mads_params(True, False, False)

  def tearDown(self):
    super().tearDown()
    self.safety.set_current_safety_param_sp(0)
    self.safety.set_mads_params(False, False, False)

  def _crz_ctrl(self, main_on):
    return self.packer.make_can_msg_safety("CRZ_CTRL", 0, {"CRZ_AVAILABLE": main_on})

  def _pedals(self, acc_off, brake=False):
    return self.packer.make_can_msg_safety("PEDALS", 0, {"ACC_OFF": acc_off, "BRAKE_ON": brake})


class TestMazdaTjaMads(MazdaTjaButtonBase):
  """The physical TJA button as the MADS lateral switch, declared by the driver.

  The button is fitted to some trims only and neither MAZDA_CX5_2022 nor MAZDA_CX9_2021
  predicts it, so a sunnypilot safety param carries the driver's declaration. Declared, bit 11
  drives the MADS button and MRCC no longer touches the main edge in either direction: its
  falling edge would otherwise exit the panda's lateral while the software's MADS stays on.
  Undeclared cars keep the MRCC-derived main edge and bit 11 is ignored.
  """

  def _btns(self, tja=False):
    return self.packer.make_can_msg_safety("CRZ_BTNS", 0, {"TJA_BUTTON": tja})

  def test_undeclared_keeps_mrcc_path_and_ignores_the_bit(self):
    self.safety.safety_rx_hook(self._btns(True))
    self.safety.safety_rx_hook(self._btns(False))
    self.assertEqual(0, self.safety.get_mads_button_press())  # NOT_PRESSED
    self.assertFalse(self.safety.get_controls_allowed_lateral())

    self.safety.safety_rx_hook(self._crz_ctrl(True))
    self.assertTrue(self.safety.get_acc_main_on())
    self.assertTrue(self.safety.get_controls_allowed_lateral())
    self.safety.safety_rx_hook(self._crz_ctrl(False))
    self.assertFalse(self.safety.get_acc_main_on())
    self.assertFalse(self.safety.get_controls_allowed_lateral())

  def test_declared_button_allows_lateral_without_mrcc(self):
    self._init(tja_button=True)
    self.safety.safety_rx_hook(self._btns(False))
    self.assertEqual(0, self.safety.get_mads_button_press())  # NOT_PRESSED
    self.assertFalse(self.safety.get_controls_allowed_lateral())

    self.safety.safety_rx_hook(self._btns(True))
    self.assertEqual(1, self.safety.get_mads_button_press())  # PRESSED
    self.assertTrue(self.safety.get_controls_allowed_lateral())

    self.safety.safety_rx_hook(self._btns(False))
    self.assertTrue(self.safety.get_controls_allowed_lateral())

  def test_declared_button_mrcc_does_not_drive_the_main_edge(self):
    self._init(tja_button=True)
    self.safety.safety_rx_hook(self._crz_ctrl(True))
    self.assertFalse(self.safety.get_acc_main_on())
    self.assertFalse(self.safety.get_controls_allowed_lateral())

    self.safety.safety_rx_hook(self._btns(True))
    self.safety.safety_rx_hook(self._btns(False))
    self.assertTrue(self.safety.get_controls_allowed_lateral())

    # the MRCC master button (route 00000018 seg 12) disarms MRCC and the camera, not MADS:
    # no falling edge here, so the panda's lateral stays with the software's
    self.safety.safety_rx_hook(self._crz_ctrl(False))
    self.assertFalse(self.safety.get_acc_main_on())
    self.assertTrue(self.safety.get_controls_allowed_lateral())

  def test_declared_button_under_openpilot_longitudinal(self):
    # the radar race keeps the stock CRZ_CTRL main edge, guarded the same way
    self._init(tja_button=True, param=RACE)
    self.safety.safety_rx_hook(self._crz_ctrl(True))
    self.assertFalse(self.safety.get_acc_main_on())
    self.safety.safety_rx_hook(self._btns(True))
    self.safety.safety_rx_hook(self._btns(False))
    self.assertTrue(self.safety.get_controls_allowed_lateral())
    self.safety.safety_rx_hook(self._crz_ctrl(False))
    self.assertTrue(self.safety.get_controls_allowed_lateral())

  def test_declared_button_under_radar_teardown(self):
    # the PEDALS-derived main edge of the radar teardown is guarded the same way
    self._init(tja_button=True, param=MazdaSafetyFlags.LONG | MazdaSafetyFlags.EPS_HW)
    self.safety.safety_rx_hook(self._pedals(True))
    self.assertFalse(self.safety.get_acc_main_on())
    self.safety.safety_rx_hook(self._btns(True))
    self.safety.safety_rx_hook(self._btns(False))
    self.assertTrue(self.safety.get_controls_allowed_lateral())
    self.safety.safety_rx_hook(self._pedals(False))
    self.assertTrue(self.safety.get_controls_allowed_lateral())

  def test_declaration_is_read_at_init(self):
    self._init(tja_button=True)
    self.safety.safety_rx_hook(self._crz_ctrl(True))
    self.assertFalse(self.safety.get_acc_main_on())

    self._init(tja_button=False)
    self.safety.safety_rx_hook(self._crz_ctrl(True))
    self.assertTrue(self.safety.get_acc_main_on())


class TestMazdaMainOnMads(MazdaTjaButtonBase):
  def _btns(self, on=False, off=False, bus=0):
    return self.packer.make_can_msg_safety("CRZ_BTNS", bus, {"MODE_Y": on, "MODE_X": off})

  def _standby(self, longitudinal=False, tja=False):
    self._init(tja_button=tja, param=RACE if longitudinal else 0)
    self.safety.safety_rx_hook(self._crz_ctrl(True))
    self.safety.safety_rx_hook(self._btns())
    # The boot-time main edge expires before selfdrived sends an engaged heartbeat.
    self._expire_lateral()

  def _expire_lateral(self):
    self.safety.set_heartbeat_engaged_mads(False)
    for _ in range(3):
      self.safety.mads_heartbeat_check()
    self.assertFalse(self.safety.get_controls_allowed_lateral())

  def test_on_rearms_standby_without_engaging_cruise(self):
    for longitudinal in (False, True):
      with self.subTest(longitudinal=longitudinal):
        self._standby(longitudinal)
        self.safety.safety_rx_hook(self._btns(on=True))
        self.assertTrue(self.safety.get_controls_allowed_lateral())
        self.assertFalse(self.safety.get_controls_allowed())
        self.assertTrue(self.safety.get_acc_main_on())
        self.safety.safety_rx_hook(self._btns())
        self.safety.safety_rx_hook(self._crz_ctrl(False))
        self.assertFalse(self.safety.get_controls_allowed_lateral())

  def test_held_on_does_not_rearm_after_heartbeat_exit(self):
    self._standby()
    self.safety.safety_rx_hook(self._btns(on=True))
    self._expire_lateral()
    self.safety.safety_rx_hook(self._btns(on=True))
    self.assertFalse(self.safety.get_controls_allowed_lateral())
    self.safety.safety_rx_hook(self._btns())
    self.safety.safety_rx_hook(self._btns(on=True))
    self.assertTrue(self.safety.get_controls_allowed_lateral())

  def test_off_and_camera_bus_do_not_rearm(self):
    self._standby()
    for msg in (self._btns(off=True), self._btns(), self._btns(on=True, bus=2)):
      self.safety.safety_rx_hook(msg)
      self.assertFalse(self.safety.get_controls_allowed_lateral())

  def test_requires_main_on_and_mads_enabled(self):
    self.safety.safety_rx_hook(self._crz_ctrl(False))
    self.safety.safety_rx_hook(self._btns(on=True))
    self.assertFalse(self.safety.get_controls_allowed_lateral())
    self._standby()
    self.safety.set_mads_params(False, False, False)
    self.safety.safety_rx_hook(self._btns(on=True))
    self.assertFalse(self.safety.get_controls_allowed_lateral())

  def test_declared_tja_ignores_on(self):
    self._standby(tja=True)
    self.safety.safety_rx_hook(self._btns(on=True))
    self.assertFalse(self.safety.get_controls_allowed_lateral())

  def test_pause_on_brake_keeps_request_until_release(self):
    self._standby()
    self.safety.set_mads_params(True, False, True)
    self.safety.safety_rx_hook(self._crz_ctrl(True))
    self.safety.safety_rx_hook(self._pedals(False, brake=True))
    self.safety.safety_rx_hook(self._btns(on=True))
    self.assertFalse(self.safety.get_controls_allowed_lateral())
    self.assertTrue(self.safety.get_controls_requested_lateral())
    self.safety.safety_rx_hook(self._pedals(False))
    self.assertTrue(self.safety.get_controls_allowed_lateral())


class TestMazdaIgnition(common.CanIgnitionSafetyTest):
  IGNITION_VALUES = range(8)
  IGNITION_ON_VALUES = {6}  # 0x9E byte 0 high 3 bits

  def _ignition_msg(self, value, counter=None, bus=0):
    return make_msg(bus, 0x9E, dat=bytes([value << 5]) + b"\x00" * 7)


class TestMazdaMrccOffCleanup(MazdaTjaButtonBase):
  """The exact-bytes MRCC master tap that undoes the arm a physical TJA press causes."""

  # Nonzero signals only; unlisted DBC signals pack as 0 (see create_mrcc_off_cmd).
  MRCC_OFF_VALUES = {
    "CAN_OFF_INV": 1, "SET_P_INV": 1, "RES_INV": 1, "SET_M_INV": 1,
    "DISTANCE_LESS_INV": 1, "DISTANCE_MORE_INV": 1, "MODE_X_INV": 1, "MODE_Y_INV": 1,
    "BIT1_INV": 1, "BIT2": 1, "BIT3": 1, "CTR": 4,
  }
  TJA_BUTTON = True

  def _mrcc_off(self, **over):
    values = dict(self.MRCC_OFF_VALUES)
    values.update(over)
    return self.packer.make_can_msg_safety("CRZ_BTNS", 0, values)

  def test_exact_tap_allowed_declared_and_armed(self):
    # not controlling: this is the whole point of the exception
    self.safety.safety_rx_hook(self._pedals(True))
    self.assertTrue(self.safety.safety_tx_hook(self._mrcc_off()))

  def test_exact_tap_allowed_after_reset_safety_hooks(self):
    # rebuilt from the same declaration
    self._reset_safety_hooks()
    self.safety.safety_rx_hook(self._pedals(True))
    self.assertTrue(self.safety.safety_tx_hook(self._mrcc_off()))

  def test_exact_tap_blocked_undeclared(self):
    self._init(tja_button=False)
    self.safety.safety_rx_hook(self._pedals(True))
    self.assertFalse(self.safety.safety_tx_hook(self._mrcc_off()))

  def test_exact_tap_blocked_when_cruise_not_armed(self):
    self.safety.safety_rx_hook(self._pedals(False))
    self.assertFalse(self.safety.safety_tx_hook(self._mrcc_off()))

  def test_arm_reads_pedals_not_the_radar_under_stock_long(self):
    # carstate sends on PEDALS; the radar's CRZ_CTRL bit lags it and must not be the gate
    self.safety.safety_rx_hook(self._crz_ctrl(True))
    self.assertFalse(self.safety.safety_tx_hook(self._mrcc_off()))
    self.safety.safety_rx_hook(self._pedals(True))
    self.assertTrue(self.safety.safety_tx_hook(self._mrcc_off()))
    self.safety.safety_rx_hook(self._crz_ctrl(False))
    self.assertTrue(self.safety.safety_tx_hook(self._mrcc_off()))
    self.safety.safety_rx_hook(self._pedals(False))
    self.assertFalse(self.safety.safety_tx_hook(self._mrcc_off()))

  def test_armed_tracks_pedals_under_the_race(self):
    self._init(tja_button=True, param=RACE)
    self.safety.safety_rx_hook(self._pedals(True))
    self.assertTrue(self.safety.safety_tx_hook(self._mrcc_off()))
    self.safety.safety_rx_hook(self._pedals(False))
    self.assertFalse(self.safety.safety_tx_hook(self._mrcc_off()))

  def test_lookalike_tap_is_blocked_everywhere(self):
    self.safety.safety_rx_hook(self._pedals(True))
    for over in ({"SET_P": 1}, {"RES": 1}, {"TJA_BUTTON": 1}, {"BIT2": 0}, {"CTR": 12}):
      with self.subTest(over=over):
        msg = self._mrcc_off(**over)
        # only the CTR variation stays valid; anything else is a composite command
        allowed = over == {"CTR": 12}
        self.assertEqual(allowed, self.safety.safety_tx_hook(msg))

  def test_tap_is_byte_exact(self):
    # the packed tap, then one bit off in each byte the counter does not own
    tap = bytes([0x00, 0x81, 0xfe, 0xc0 | (self.MRCC_OFF_VALUES["CTR"] << 2), 0x00, 0x00, 0x00, 0x00])
    self.safety.safety_rx_hook(self._pedals(True))
    self.assertTrue(self.safety.safety_tx_hook(common.make_msg(0, 0x9d, 8, tap)))
    for i, val in ((3, tap[3] | 0x01), (3, tap[3] | 0x02), (3, tap[3] & 0x7f), (3, tap[3] & 0xbf), (4, 0x01), (5, 0x01), (6, 0x01), (7, 0x01)):
      dat = bytearray(tap)
      dat[i] = val
      self.assertFalse(self.safety.safety_tx_hook(common.make_msg(0, 0x9d, 8, bytes(dat))), f"byte {i} = {val:#x}")

  def test_master_button_at_rest_is_not_a_tap(self):
    # BIT1 high is the MRCC master button at rest, as the controller's own button frames carry it
    self.safety.safety_rx_hook(self._crz_ctrl(False))
    for bit1_inv in (0, 1):
      msg = self.packer.make_can_msg_safety("CRZ_BTNS", 0, {"CAN_OFF": 1, "BIT1": 1, "BIT1_INV": bit1_inv})
      self.assertTrue(self.safety.safety_tx_hook(msg))
    # pressed beside a cancel it is a composite command
    msg = self.packer.make_can_msg_safety("CRZ_BTNS", 0, {"CAN_OFF": 1, "BIT1": 0, "BIT1_INV": 1})
    self.assertFalse(self.safety.safety_tx_hook(msg))

  def test_cancel_still_allowed_while_not_controlling(self):
    self.safety.safety_rx_hook(self._crz_ctrl(False))
    msg = self.packer.make_can_msg_safety("CRZ_BTNS", 0, {"CAN_OFF": 1})
    self.assertTrue(self.safety.safety_tx_hook(msg))

  def test_tja_bit_still_blocked_on_the_main_bus(self):
    self.safety.safety_rx_hook(self._crz_ctrl(True))
    msg = self.packer.make_can_msg_safety("CRZ_BTNS", 0, {"TJA_BUTTON": 1})
    self.assertFalse(self.safety.safety_tx_hook(msg))


if __name__ == "__main__":
  unittest.main()
