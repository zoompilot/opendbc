"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

carstate through the real CarInterface and its parsers: stockFcw, the body hold, the radar
race monitor, the speed sign unit, cancel under braking, cruiseState.standstill, the start-up
hold and the refusal alert.
"""
import pytest

from opendbc.car import Bus, DT_CTRL
from opendbc.car import structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.mazda import mazdacan
from opendbc.car.mazda.carstate import ButtonType, LKAS_REARM_FRAMES, LKAS_REARM_FAULT_FRAMES, STEER_REFUSED_ALERT_FRAMES
from opendbc.car.mazda.tests.conftest import CRZ_CTRL, CRZ_INFO, car_interface, car_params, car_params_sp, packer, parse_frame
from opendbc.car.mazda.values import CAR, GAS_PRESSED_HOLD, GAS_PRESSED_ON, CarControllerParams
from opendbc.sunnypilot.car.mazda.values import MazdaFlagsSP

CAM_LANEINFO = 0x440
CAM_LKAS = 0x243
CAM_EMPTY = 0x21d
CAM_PEDESTRIAN = 0x25d
CAM_TRAFFIC_SIGNS = 0x35f
NAV_SPEED_LIMIT = 0x3d1
CLUSTER_DISPLAY = 0x4f3
CRZ_EVENTS = 0x21f
DSC_CRUISE_BRAKE = 0x21e

# Real CAM_LANEINFO prefixes, captured on two CX-5 2022s running the same FSC firmware
# (GSH7-67XK2-U). Only byte 1 differs: bit 5 is BIT2, bit 6 is NO_ERR_BIT.
BOOTING = bytes([0x42, 0b01000001, 0, 0, 0, 0, 0, 0])       # NO_ERR_BIT set: still booting
SETTLED = bytes([0x42, 0b00000001, 0, 0, 0, 0, 0, 0])       # markers clear: settled
BIT2_LATCHED = bytes([0x41, 0b00100001, 0, 0, 0, 0, 0, 0])  # BIT2 (HBC armed) high for a whole cycle
FAULTED = bytes([0x42, 0b00000001, 0, 0, 0, 0x01, 0, 0])    # ERR_BIT (bit 40) set

# Exercise CAM_LANEINFO at its longest measured period, 0.563 s, so freshness tests match the bus cadence.
CAM_LANEINFO_PERIOD_FRAMES = int(0.563 / DT_CTRL)

def t_ns(i):
  return int(i * DT_CTRL * 1e9)


def feed(CI, i, *msgs):
  """One CarInterface.update with the packer tuples (or (addr, dat, bus) triples) given."""
  return CI.update([(t_ns(i), [(m[0], m[1], m[2]) for m in msgs])])


@pytest.mark.parametrize("alpha_long", [False, True])
def test_carstate_runs_with_real_parsers(alpha_long):
  # vl_all requires every accessed message to be registered by get_can_parsers.
  CI = car_interface(alpha_long)
  assert CI.CP.openpilotLongitudinalControl == alpha_long
  for _ in range(10):
    CI.update([])


class TestStockFcw:
  """0x21d (CAM_EMPTY) is not a warning: it leaves its idle 0x7f for any close object ahead in drive,
  counting down with the range (0x51 to 0x47 creeping up to a garage wall), and goes back on reverse.
  The payloads are from a96a55132ec522c9/00000115, which raised a false FCW at 1.1 m/s."""

  IDLE = bytes.fromhex("7f3fff06502affff")
  NEAR_WALL = (bytes.fromhex("51114706502ace73"), bytes.fromhex("4d0d3706502ad294"), bytes.fromhex("47071f06502ad294"))

  def feed_21d(self, CI, payload, i=0):
    ret, _ = feed(CI, i, (CAM_EMPTY, payload, 2))
    return ret

  def test_close_object_is_not_fcw(self):
    CI = car_interface()
    assert self.feed_21d(CI, self.IDLE).stockFcw is False
    for i, payload in enumerate(self.NEAR_WALL, 1):
      assert self.feed_21d(CI, payload, i).stockFcw is False

  def test_no_fcw_before_first_camera_frame(self):
    # the parser reads every camera signal as 0 before the first frame
    ret, _ = car_interface().update([(0, [])])
    assert ret.stockFcw is False

  def test_ped_warning_bit_sets_fcw(self):
    # never observed in 1.57M corpus frames, wired for coverage: PED_WARNING is bit 9
    CI = car_interface()
    self.feed_21d(CI, self.IDLE)
    ret, _ = feed(CI, 1, (CAM_PEDESTRIAN, bytes.fromhex("07fa3c0000000000"), 2), (CAM_EMPTY, self.IDLE, 2))
    assert ret.stockFcw is True


class TestStockRadarAlerts:
  """The radar's own pre-collision warning (CRZ_CTRL 46|4 = 3 with 51|4 = 7) and emergency braking (CRZ_INFO
  level 7|6 and flag 53, the Mazda 6 radar's fields), and the camera's brake request (0x25D byte 0 bit 3).
  CRZ_CTRL frames from route 000001a8 t=416.2-416.9, the radar warning during a hard stop under the race."""

  BEFORE = bytes.fromhex("0a010f0000001000")
  WARNING = bytes.fromhex("0a018f6000181700")
  CRUISE = bytes.fromhex("01ffe230a68006c1")  # the radar's plain cruise CRZ_INFO (drives 000001a5-a9)

  @staticmethod
  def with_bits(dat, byte, mask, checksum=False):
    d = bytearray(dat)
    d[byte] ^= mask
    if checksum:
      d[7] = mazdacan.crz_info_checksum(d)
    return bytes(d)

  @pytest.mark.parametrize("alpha_long", [False, True])
  def test_radar_warning_is_stock_fcw(self, alpha_long):
    CI = car_interface(alpha_long)
    assert feed(CI, 0, (CRZ_CTRL, self.BEFORE, 0))[0].stockFcw is False
    assert feed(CI, 1, (CRZ_CTRL, self.WARNING, 0))[0].stockFcw is True
    assert feed(CI, 2, (CRZ_CTRL, self.BEFORE, 0))[0].stockFcw is False

  @pytest.mark.parametrize("display, alarm", [(7, 0), (0, 1), (0, 6), (0, 7), (3, 0)])
  def test_other_display_states_are_not(self, display, alarm):
    # 46|4 = 7 on every cruise cancel, 51|4 = 1 the hands-off echo, 6 with the disengage alert; never alone
    d = bytearray(self.BEFORE)
    d[5] = (d[5] & 0x87) | (display << 3)
    d[6] = (d[6] & 0xF0) | alarm
    assert feed(car_interface(), 0, (CRZ_CTRL, bytes(d), 0))[0].stockFcw is False

  @pytest.mark.parametrize("alpha_long", [False, True])
  @pytest.mark.parametrize("byte, mask", [(0, 60 << 2), (0, 25 << 2), (6, 0x20)])
  def test_radar_emergency_braking_is_stock_aeb(self, alpha_long, byte, mask):
    CI = car_interface(alpha_long)
    assert feed(CI, 0, (CRZ_INFO, self.CRUISE, 0))[0].stockAeb is False
    assert feed(CI, 1, (CRZ_INFO, self.with_bits(self.CRUISE, byte, mask, checksum=True), 0))[0].stockAeb is True
    # read from the frames of each update only
    assert feed(CI, 2)[0].stockAeb is False

  def test_camera_brake_request_is_stock_aeb(self):
    CI = car_interface()
    idle = bytes.fromhex("0700000000000000")  # PED_BRAKE 3, as in all 13.7 M logged frames
    assert feed(CI, 0, (CAM_PEDESTRIAN, idle, 2))[0].stockAeb is False
    assert feed(CI, 1, (CAM_PEDESTRIAN, self.with_bits(idle, 0, 0x08), 2))[0].stockAeb is True

  def test_teardown_reads_no_radar(self):
    # the teardown silences the radar: its frames are never registered, so canValid does not wait on them
    CI = car_interface(alpha_long=True, teardown=True)
    ret, _ = feed(CI, 0, (CRZ_CTRL, self.WARNING, 0))
    assert ret.stockFcw is False
    assert CRZ_CTRL not in CI.can_parsers[Bus.pt].addresses


class TestFrictionBraking:
  """The PCM asks the DSC to brake in CRZ_EVENTS (0x21F) and the DSC answers in 0x21E while it
  does. Frames from route 0000016d, with the command openpilot was sending."""

  @pytest.mark.parametrize("crz_events, dsc, expected", [
    ("32acc15926b33855", "00000000080002f5", True),    # -1.2 m/s2, the DSC braking
    ("32acc17926f2e46a", "0000000000000df2", False),   # -0.2 m/s2, asked but not yet applied
    ("32acc18d071ccc77", "00000000000006f9", False),   # +0.45 m/s2
  ])
  def test_needs_the_request_and_the_dsc_answer(self, crz_events, dsc, expected):
    CI = car_interface(alpha_long=True)
    for i in range(2):
      feed(CI, i, (CRZ_EVENTS, bytes.fromhex(crz_events), 0), (DSC_CRUISE_BRAKE, bytes.fromhex(dsc), 0))
    assert CI.CS.friction_braking is expected

  def test_the_pcm_request_is_the_command_it_forwards(self):
    vl = parse_frame(CRZ_EVENTS, bytes.fromhex("32acc15926b33855"))
    assert vl["BRAKE_REQUEST"] == 1
    assert vl["ACCEL_REQUEST"] == pytest.approx(-1.2, abs=2e-3)

  def test_stock_longitudinal_never_reads_it(self):
    CI = car_interface(alpha_long=False)
    for i in range(2):
      feed(CI, i, (CRZ_EVENTS, bytes.fromhex("32acc15926b33855"), 0), (DSC_CRUISE_BRAKE, bytes.fromhex("00000000080002f5"), 0))
    assert not CI.CS.friction_braking

  def test_a_car_without_the_dsc_frame_keeps_can_valid(self):
    pt = car_interface(alpha_long=True).can_parsers[Bus.pt]
    assert pt.message_states[DSC_CRUISE_BRAKE].ignore_alive


def speed_limit(*msgs):
  """carStateSP.speedLimit after two frames of the given messages."""
  CI = car_interface()
  ret_sp = None
  for i in range(2):
    _, ret_sp = feed(CI, i, *msgs)
  return ret_sp.speedLimit


class TestSpeedSignLimit:
  """CAM_TRAFFIC_SIGNS.SPEED_SIGN_UNIT is the 2-bit field carrying the display unit (upstream's
  1-bit SPEED_SIGN_ON at bit 12 is its low bit): 1 = limit displayed in mph, 2 = displayed in
  km/h, 0 = none. Which value an FSC emits tracks its market, not the cluster's unit setting.
  Payloads are real captures: mph frames from a US CX-5 2022 (drive_1x local set), km/h
  frames from a NZ CX-5, where the old 1-bit decode at bit 12 read 0 and SLA never saw a limit."""

  @pytest.mark.parametrize("payload, expected_ms", [
    ("0000000002005300", 0.0),                 # no limit displayed
    ("0650000002005300", 25 * CV.MPH_TO_MS),   # US 25 mph
    ("0a10000003001300", 40 * CV.MPH_TO_MS),   # US 40 mph
    ("0b50000002005300", 45 * CV.MPH_TO_MS),   # US 45 mph
    ("0a20000002000900", 40 * CV.KPH_TO_MS),   # NZ 40 km/h
    ("0ca0000002000900", 50 * CV.KPH_TO_MS),   # NZ 50 km/h
    ("1920000002010900", 100 * CV.KPH_TO_MS),  # NZ 100 km/h
  ])
  def test_unit_comes_from_the_frame(self, payload, expected_ms):
    assert speed_limit((CAM_TRAFFIC_SIGNS, bytes.fromhex(payload), 2)) == pytest.approx(expected_ms, rel=1e-6, abs=1e-12)

  @pytest.mark.parametrize("sign_on, speed_sign", [
    (1, 120),  # above any real mph posting
    (2, 127),  # all-ones: invalid sentinel
    (3, 50),   # undefined state
    (1, 0),    # displayed-but-zero
  ])
  def test_implausible_frames_read_as_no_limit(self, sign_on, speed_sign):
    assert speed_limit(packer().make_can_msg("CAM_TRAFFIC_SIGNS", 2, {"SPEED_SIGN_UNIT": sign_on, "SPEED_SIGN": speed_sign})) == 0.0


class TestNavSpeedLimit:
  """NAV_SPEED_LIMIT (0x3D1, car bus) is the navigation unit's map limit, in the same 7-bit value
  plus 2-bit unit layout as CAM_TRAFFIC_SIGNS, at bytes 3-4. A 2021 CX-5 without camera sign
  recognition sends CAM_TRAFFIC_SIGNS all zero and the limit only here. On a CX-5 2022 with both,
  the two agree on 81% of frames and the camera's reading of a posted sign wins the rest.
  Payloads are real US captures (routes 0000026e-0000027f); the km/h case is packed, by analogy
  with CAM_TRAFFIC_SIGNS, as no metric nav capture exists yet."""

  @pytest.mark.parametrize("nav, cam, expected_ms", [
    ("000000000011091a", "0000000002005300", 0.0),                # no limit on either
    ("000000065011051a", "0000000002005300", 25 * CV.MPH_TO_MS),  # blank camera: the map fills in
    ("0000000b5011091a", "0000000002005300", 45 * CV.MPH_TO_MS),
    ("000000065011051a", None, 25 * CV.MPH_TO_MS),                # no camera frame at all
    ("000000065011051a", "0b50000002005300", 45 * CV.MPH_TO_MS),  # the camera's sign beats the map
  ])
  def test_camera_first_then_nav(self, nav, cam, expected_ms):
    msgs = [(NAV_SPEED_LIMIT, bytes.fromhex(nav), 0)]
    if cam is not None:
      msgs.append((CAM_TRAFFIC_SIGNS, bytes.fromhex(cam), 2))
    assert speed_limit(*msgs) == pytest.approx(expected_ms, rel=1e-6, abs=1e-12)

  def test_metric_nav_limit(self):
    assert speed_limit(packer().make_can_msg("NAV_SPEED_LIMIT", 0, {"SPEED_SIGN_UNIT": 2, "SPEED_SIGN": 60})) == pytest.approx(60 * CV.KPH_TO_MS)


class TestHudFitted:
  """CLUSTER_DISPLAY (0x4F3, car bus) is the cluster's display frame. HUD_TYPE (byte 7 bits 4-3) is its own
  report of the head-up display: 2 on every car that has one, 0 without, constant from the first
  frame of an ignition. Named from the infotainment firmware, which reads the same field as
  MULTIDISPLD_HUD_TYPE. Payloads are real captures."""

  @pytest.mark.parametrize("payload, expected", [
    ("2410008403800970", True),   # CX-5 2023 Premium Plus (route 00000278), head-up display
    ("2410006c03800170", True),   # the same car in park at the end of a drive: HUD_ACTIVE (byte 6 bit 3) down
    ("1a88009605b40970", True),   # CX-9 (cx9_route_04)
    ("2450000003c50160", False),  # CX-5 2025 Select (route_27), none
    ("24100000038e0100", False),  # CX-5 2016 (route_ke_0b), none
    (None, False),                # the frame never arrives
  ], ids=["cx5_hud", "cx5_hud_dark", "cx9_hud", "cx5_select", "cx5_ke", "no_frame"])
  def test_follows_the_cluster(self, payload, expected):
    CI = car_interface(alpha_long=False)
    feed(CI, 0, *([(CLUSTER_DISPLAY, bytes.fromhex(payload), 0)] if payload else []))
    assert CI.CS.hud_fitted == expected


class TestCruiseStandstill:
  """The cruise standstill is the hold stock MRCC owns: controlsd presses RES on it, and LongControl
  waits for it to end before starting (starting_condition needs `not cruise_standstill`).

  PEDALS.STANDSTILL is the PCM's wheel-speed "stopped" bit, not a hold. Under the radar race the
  radar's own CRZ_INFO stop bits are the hold, since the panda keeps the radar's command while they
  are set; reporting PEDALS.STANDSTILL there would pin LongControl in stopping at every stop
  (route 000000fa--6b21bd7e7e, 2026-08-25, under the old teardown)."""

  @staticmethod
  def standstill(alpha_long, **crz_info):
    pk = packer()
    CI = car_interface(alpha_long)
    ret = None
    for i in range(2):  # CANParser registers a message lazily, so the first frame only arms it
      msgs = [pk.make_can_msg("PEDALS", 0, {"STANDSTILL": 1}), pk.make_can_msg("ENGINE_DATA", 0, {"SPEED": 0})]
      if alpha_long:
        msgs.append(pk.make_can_msg("CRZ_INFO", 0, {"ACC_ACTIVE": 1, "COUNTER": i, **crz_info}))
      ret, _ = feed(CI, i, *msgs)
    return ret.cruiseState.standstill

  def test_stock_long_reports_the_pcm_bit(self):
    assert self.standstill(False)

  def test_race_reports_the_radars_hold(self):
    assert not self.standstill(True)
    for bit in ("STOPPING", "STOPPING_2"):
      assert self.standstill(True, **{bit: 1}), bit

  def test_radars_release_pulse_is_not_a_hold(self):
    """The radar answers openpilot's release of a held stop with its own RESUME_UNLATCHING pulse.
    Read as a hold, that restarted openpilot's standstill logic mid-launch, which asked the body
    to hold again (route f0ffadc70bb6477d/00000003 t+965)."""
    assert not self.standstill(True, RESUME_UNLATCHING=1)


class TestRaceMonitor:
  """The PCM echoes the accel it accepted in CRZ_EVENTS (0x21F byte 3), so carstate checks that
  the echo is one of the race frames the panda sent (src 128) and faults ACC when it is not."""

  @staticmethod
  def drive(CI, secs, race_accel=None, echo=0.5, inhibit=0, start=0, radar_accel=-0.4, gas=None):
    """gas(i): the pedal is pressed on frame i; the panda races through it."""
    press = GAS_PRESSED_ON + 32
    pk = packer()
    ret = None
    n = int(secs / DT_CTRL)
    for i in range(start, start + n):
      echo_now = echo(i) if callable(echo) else echo
      gas_now = bool(gas and gas(i))
      msgs = [pk.make_can_msg("ENGINE_DATA", 0, {"SPEED": 30, "PEDAL_GAS": press if gas_now else 0})]
      if i % 2 == 0:
        # 0x21F and 0x21B at 50 Hz, as on the car
        msgs.append(pk.make_can_msg("CRZ_EVENTS", 0, {"ACCEL_CMD_ECHO": echo_now, "CRUISE_INHIBIT": inhibit}))
        msgs.append(pk.make_can_msg("CRZ_INFO", 0, {"ACC_ACTIVE": 1, "ACCEL_CMD": radar_accel, "COUNTER": (i // 2) % 16}))
        if race_accel is not None:
          msgs.append((CRZ_INFO, mazdacan.create_accel_request(pk, (i // 2 + 1) % 16, race_accel)[1], 128))
      ret, _ = feed(CI, i, *msgs)
    return ret, start + n

  def test_the_measurement_of_the_pcms_read_is_not_a_race(self):
    """The panda's late frames on a stopped car's idle radar frames (race_cal.h) lose the PCM's read on purpose:
    an echo that follows none of them faults nothing, and the race that starts after it is judged from its start."""
    CI = car_interface(alpha_long=True)
    pk = packer()
    for i in range(300):
      msgs = [pk.make_can_msg("ENGINE_DATA", 0, {"SPEED": 0})]
      if i % 2 == 0:
        msgs.append(pk.make_can_msg("CRZ_EVENTS", 0, {"ACCEL_CMD_ECHO": -0.2}))
        msgs.append(pk.make_can_msg("CRZ_INFO", 0, {"ACC_ACTIVE": 0, "ACCEL_CMD": 0., "COUNTER": (i // 2) % 16}))
        msgs.append((CRZ_INFO, mazdacan.create_read_request(pk, (i // 2 + 1) % 16, mazdacan.race_read_wave(i // 2))[1], 128))
      ret, _ = feed(CI, i, *msgs)
      assert not ret.accFaulted
    assert not any(CI.CS.race_accels)
    ret, _ = self.drive(CI, 2.0, race_accel=0.5, echo=lambda i: -0.2 if i < 311 else 0.5, start=300)
    assert not ret.accFaulted

  def test_radar_fields_parsed(self):
    CI = car_interface(alpha_long=True)
    self.drive(CI, 0.1)
    assert CI.CS.radar_acc_active
    assert CI.CS.radar_accel == pytest.approx(-0.4, abs=1e-3)
    assert not CI.CS.radar_hold

  def test_echo_of_our_accel_is_healthy(self):
    CI = car_interface(alpha_long=True)
    ret, _ = self.drive(CI, 2.0, race_accel=0.5, echo=0.5)
    assert not ret.accFaulted

  def test_the_radars_command_faults_within_two_pcm_samples(self):
    CI = car_interface(alpha_long=True)
    ret, n = self.drive(CI, 1.0, race_accel=0.5, echo=0.5)
    assert not ret.accFaulted
    # five echo frames of the radar's command, 100 ms: the fifth faults
    ret, n = self.drive(CI, 0.08, race_accel=0.5, echo=-0.4, start=n)
    assert not ret.accFaulted
    ret, n = self.drive(CI, 0.02, race_accel=0.5, echo=-0.4, start=n)
    assert ret.accFaulted
    # the echo coming back clears it once the window has passed
    ret, _ = self.drive(CI, CarControllerParams.RACE_RADAR_TAKEN_WINDOW_T + 0.05, race_accel=0.5, echo=0.5, start=n)
    assert not ret.accFaulted

  def test_a_partial_loss_faults(self):
    # a late race frame loses some cycles to the radar (PW8G emulation, race 16-19 ms behind)
    CI = car_interface(alpha_long=True)
    ret, _ = self.drive(CI, 2.0, race_accel=0.5, echo=lambda i: -0.4 if i % 25 < 10 else 0.5)
    assert ret.accFaulted

  def test_one_lost_cycle_in_a_second_is_tolerated(self):
    # one of the PCM's 50 ms samples (three echo frames) per second, as the odd late race frame
    CI = car_interface(alpha_long=True)
    ret, _ = self.drive(CI, 5.0, race_accel=0.5, echo=lambda i: -0.4 if 50 <= i % 100 < 56 else 0.5)
    assert not ret.accFaulted

  def test_echo_lag_at_the_start_never_faults(self):
    # the echo trails the first race frames by up to 110 ms
    CI = car_interface(alpha_long=True)
    ret, _ = self.drive(CI, 2.0, race_accel=0.5, echo=lambda i: -0.4 if i < 11 else 0.5)
    assert not ret.accFaulted

  def test_a_frozen_echo_faults(self):
    # the PCM stops updating its echo: neither ours nor the radar's (route 21d103861daeed11/163)
    CI = car_interface(alpha_long=True)
    ret, n = self.drive(CI, 1.0, race_accel=0.5, echo=0.5)
    # stale once our 0.5 has left the echo's window
    P = CarControllerParams
    ret, n = self.drive(CI, P.RACE_ECHO_WINDOW_T + P.RACE_FREEZE_T - 0.05, race_accel=0.2, echo=0.5, start=n)
    assert not ret.accFaulted
    ret, _ = self.drive(CI, 0.1, race_accel=0.2, echo=0.5, start=n)
    assert ret.accFaulted

  def test_a_stale_read_never_faults(self):
    # PXFG-188K2-C held an old echo for 0.2 s (route 7c735af5fce56485/00000260 t+1730.7)
    CI = car_interface(alpha_long=True)
    ret, n = self.drive(CI, 1.0, race_accel=0.5, echo=0.5)
    ret, n = self.drive(CI, 0.2, race_accel=0.2, echo=0.5, start=n)
    ret, _ = self.drive(CI, 1.0, race_accel=0.2, echo=0.2, start=n)
    assert not ret.accFaulted

  # The tap pattern of route 7c735af5fce56485/00000260 t+322.4-323.3, as presses. The panda races
  # through them, and the echo follows the command the PCM took through every press in 11 fleet
  # drives (27,812 echoes, presses up to 54 s, 2026-12-11), so the monitor keeps counting.
  GAS_TAPS = [(0, 3), (9, 12), (33, 36), (36, 39), (69, 72)]  # frames pressed, per 0.9 s

  @classmethod
  def flicker(cls, i):
    return any(a <= i % 90 < b for a, b in cls.GAS_TAPS)

  @pytest.mark.parametrize("gas", ["flicker", "held"])
  def test_our_echo_under_gas_never_faults(self, gas):
    CI = car_interface(alpha_long=True)
    ret, _ = self.drive(CI, 5.0, race_accel=0.5, echo=0.5, gas=self.flicker if gas == "flicker" else lambda i: True)
    assert not ret.accFaulted

  @pytest.mark.parametrize("gas", ["flicker", "held"])
  def test_a_loss_under_gas_faults(self, gas):
    CI = car_interface(alpha_long=True)
    ret, n = self.drive(CI, 1.0, race_accel=0.5, echo=0.5)
    ret, _ = self.drive(CI, 0.2, race_accel=0.5, echo=-0.4, gas=self.flicker if gas == "flicker" else lambda i: True, start=n)
    assert ret.accFaulted

  def test_no_race_frames_never_faults(self):
    CI = car_interface(alpha_long=True)
    ret, _ = self.drive(CI, 2.0, echo=-0.4)
    assert not ret.accFaulted

  def test_inhibit_faults_at_once(self):
    CI = car_interface(alpha_long=True)
    ret, _ = self.drive(CI, 0.05, race_accel=0.5, echo=0.5, inhibit=1)
    assert ret.accFaulted

  def test_stock_long_ignores_the_echo(self):
    CI = car_interface(alpha_long=False)
    ret, _ = self.drive(CI, 1.0, race_accel=0.5, echo=-0.4, inhibit=1)
    assert not ret.accFaulted

  def test_the_radar_frame_gates_can_valid(self):
    # the race copies it, so a missing or corrupt radar CRZ_INFO is a CAN fault under alpha long
    state = car_interface(alpha_long=True).can_parsers[Bus.pt].message_states[CRZ_INFO]
    assert not state.ignore_alive
    assert not state.ignore_checksum


class SteerRateRig:
  """A stock-long CX-5 2022 fed STEER_RATE / WHEEL_SPEEDS / STEER_TORQUE frame by frame."""

  def __init__(self):
    self.CI = car_interface(alpha_long=False)
    self.CS = self.CI.CS
    self.packer = packer()
    self.frame = 0

  def step(self, request, effective, blocked, speed_kph=40., driver_torque=0, track_state=0, lkas_fault=0, extra=()):
    self.frame += 1
    ret, _ = feed(self.CI, self.frame, *extra,
                  self.packer.make_can_msg("STEER_RATE", 0, {"LKAS_REQUEST": request, "LKAS_EFFECTIVE": effective, "LKAS_BLOCK": blocked,
                                                             "LKAS_TRACK_STATE": track_state, "LKAS_FAULT": lkas_fault}),
                  self.packer.make_can_msg("WHEEL_SPEEDS", 0, {"FL": speed_kph, "FR": speed_kph, "RL": speed_kph, "RR": speed_kph}),
                  self.packer.make_can_msg("STEER_TORQUE", 0, {"STEER_TORQUE_SENSOR": driver_torque}))
    return ret


class TestRejectionReport:
  """The panda puts every frame its tx hook refused back on the can stream with src = bus + 0xC0;
  carstate counts our refused torque requests so the controller can restart its ramp."""

  @staticmethod
  def lkas(request):
    return packer().make_can_msg("CAM_LKAS", 0, {"LKAS_REQUEST": request})[1]

  def test_a_refused_torque_request_is_counted_once(self):
    rig = SteerRateRig()
    rig.step(0, 0, 0)
    assert rig.CS.lkas_rejected == 0
    feed(rig.CI, rig.frame + 1, (0x243, self.lkas(312), 192))
    assert rig.CS.lkas_rejected == 1
    # the count is per cycle: nothing refused next frame means zero
    rig.step(0, 0, 0)
    assert rig.CS.lkas_rejected == 0

  def test_several_in_one_cycle_are_all_counted(self):
    rig = SteerRateRig()
    feed(rig.CI, 1, (0x243, self.lkas(312), 192), (0x243, self.lkas(324), 192))
    assert rig.CS.lkas_rejected == 2

  def test_only_the_rejected_bus_counts(self):
    # the camera's own 0x243 (bus 2), the panda's echo of an accepted one (bus 128) and a frame
    # on the main bus are not rejections
    rig = SteerRateRig()
    for src in (0, 2, 128):
      feed(rig.CI, 1, (0x243, self.lkas(312), src))
      assert rig.CS.lkas_rejected == 0

  def test_a_refused_zero_request_is_not_counted(self):
    # the panda refuses every LKA frame while it is not controlling; those carry nothing
    rig = SteerRateRig()
    feed(rig.CI, 1, (0x243, self.lkas(0), 192), (0x243, self.lkas(0), 192))
    assert rig.CS.lkas_rejected == 0
    feed(rig.CI, 2, (0x243, self.lkas(0), 192), (0x243, self.lkas(-12), 192))
    assert rig.CS.lkas_rejected == 1

  def test_the_report_never_touches_can_validity(self):
    # nothing is ever refused on a clean drive, and the parser must not miss it
    rig = SteerRateRig()
    for _ in range(300):  # 3 s, past every timeout the parser knows
      rig.step(300, 300, 0)
    loopback = rig.CI.can_parsers[Bus.loopback]
    assert loopback.can_valid
    assert not loopback.bus_timeout


class TestRefusalAlert:
  """steerFaultTemporary on the steer-to-zero EPS: LKAS_BLOCK without TRACK_STATE is the EPS engaged
  but refusing torque (its states 4/5, the camera's own frames reaching it) or faulted. Its standby,
  TRACK_STATE set, is a stop, a driver override or the 3 s re-arm and never alerts."""

  def hold(self, rig, frames, request=600, track_state=0, speed_kph=40.):
    ret = None
    for _ in range(frames):
      ret = rig.step(request, 0, 1, speed_kph=speed_kph, track_state=track_state)
    return ret

  def test_a_refusal_alerts_after_its_hold(self):
    rig = SteerRateRig()
    for _ in range(100):
      rig.step(600, 600, 0)
    frames = STEER_REFUSED_ALERT_FRAMES
    ret = self.hold(rig, frames - 1)
    assert not ret.steerFaultTemporary
    ret = self.hold(rig, 2)
    assert ret.steerFaultTemporary
    # torque back clears it
    ret = rig.step(600, 600, 0)
    assert not ret.steerFaultTemporary

  def test_the_standby_never_alerts(self):
    rig = SteerRateRig()
    ret = self.hold(rig, 600, track_state=1)
    assert not ret.steerFaultTemporary

  def test_not_below_road_speed(self):
    rig = SteerRateRig()
    v = CarControllerParams.STEER_REFUSED_ALERT_MIN_SPEED - 0.5
    ret = self.hold(rig, 600, speed_kph=v * CV.MS_TO_KPH)
    assert not ret.steerFaultTemporary

  def test_not_without_a_request(self):
    # the panda forwarding the camera's own frames while we are not steering is not our loss
    rig = SteerRateRig()
    ret = self.hold(rig, 600, request=0)
    assert not ret.steerFaultTemporary

  def test_lateral_switched_off_before_the_block_never_alerts(self):
    # route 00000171 seg 13, 00000183 segs 3 and 8: lateral off at speed, then the EPS's block with
    # only zeros behind it. The request before the block is not ours to report.
    rig = SteerRateRig()
    for _ in range(100):
      rig.step(600, 600, 0)
    ret = self.hold(rig, 600, request=0)
    assert not ret.steerFaultTemporary

  def test_a_request_the_panda_refused_counts(self):
    # routes 00000116, 00000148: our frames refused, the EPS sees zeros; the rejection report says we tried
    rig = SteerRateRig()
    refused = (0x243, TestRejectionReport.lkas(312), 192)
    ret = None
    for _ in range(STEER_REFUSED_ALERT_FRAMES + 5):
      ret = rig.step(0, 0, 1, track_state=0, extra=(refused,))
    assert ret.steerFaultTemporary

  def test_the_cameras_own_request_never_alerts(self):
    # route 000001a6 seg 15: cruise main off, so the panda turns our zero frames away and the camera's lane
    # keep reaches the EPS, which refused it. The echo was counted as ours and held steerFaultTemporary until
    # main came back on, a frame after MADS had engaged: "Steering Assist Temporarily Unavailable".
    rig = SteerRateRig()
    blocked = (0x243, TestRejectionReport.lkas(0), 192)
    for _ in range(100):
      rig.step(0, 0, 0, extra=(blocked,))
    ret = None
    for _ in range(STEER_REFUSED_ALERT_FRAMES + 50):
      ret = rig.step(-258, 0, 1, track_state=0, extra=(blocked,))
    assert not ret.steerFaultTemporary

  def test_lane_keep_setting_off_never_alerts(self):
    for off in ({"LKAS_INERVENTION_ON1": 0, "ILKAS_NTERVENTION_ON2": 0}, None):
      rig = SteerRateRig()
      if off is not None:
        msg = rig.packer.make_can_msg("CAM_SETTINGS", 2, off)
      else:
        msg = rig.packer.make_can_msg("CAM_LANEINFO", 2, {"LANE_LINES": 0})
      rig.frame += 1
      ret, _ = feed(rig.CI, rig.frame, msg)
      assert ret.invalidLkasSetting
      ret = self.hold(rig, 400)
      assert not ret.steerFaultTemporary


class TestTjaButtonEvents:
  """The physical TJA button is published as an lkas event alongside, not instead of,
  mainCruise, once the driver has declared the button. Undeclared, bit 11 is ignored so a
  stray press can never toggle lateral on a car that runs the ACC-main path."""

  ButtonType = structs.CarState.ButtonEvent.Type

  def _btns(self, CI, pk, i, **values):
    ret, _ = feed(CI, i, pk.make_can_msg("CRZ_BTNS", 0, values))
    return ret

  def _declared(self):
    CI = car_interface(alpha_long=False)
    CI.CP_SP.flags |= MazdaFlagsSP.TJA_BUTTON
    return CI

  def test_tja_press_emits_an_lkas_event(self):
    CI, pk = self._declared(), packer()
    self._btns(CI, pk, 0, TJA_BUTTON=0, BIT1=1)
    ret = self._btns(CI, pk, 1, TJA_BUTTON=1, BIT1=1)
    assert [be.type for be in ret.buttonEvents] == [self.ButtonType.lkas]
    assert ret.buttonEvents[0].pressed

  def test_no_event_without_the_button(self):
    CI, pk = self._declared(), packer()
    for i in range(10):
      ret = self._btns(CI, pk, i, TJA_BUTTON=0, BIT1=1)
      assert not [be for be in ret.buttonEvents if be.type == self.ButtonType.lkas]

  def test_undeclared_ignores_the_bit(self):
    CI, pk = car_interface(alpha_long=False), packer()
    self._btns(CI, pk, 0, TJA_BUTTON=0)
    ret = self._btns(CI, pk, 1, TJA_BUTTON=1)
    assert not [be for be in ret.buttonEvents if be.type == self.ButtonType.lkas]

  @pytest.mark.parametrize("mode_x, mode_y", [(1, 1), (0, 1), (1, 0)], ids=["both", "mode_y", "ke_mode_x"])
  def test_main_cruise_event(self, mode_x, mode_y):
    # either bit alone is a whole main press
    CI, pk = car_interface(alpha_long=False), packer()
    self._btns(CI, pk, 0, MODE_X=0, MODE_Y=0)
    ret = self._btns(CI, pk, 1, MODE_X=mode_x, MODE_Y=mode_y)
    assert [be.type for be in ret.buttonEvents] == [self.ButtonType.mainCruise]


class TestStartupHold:
  """The EPS's start-up check (firmware 0x4B734) watches for 0.24 s of exactly zero requests once the
  car first moves and latches LKAS_FAULT on anything else (routes 0000001a, 000001bb, 000001e8). It
  passes before the EPS can first leave standby, so carstate holds the request at zero until then."""

  def test_holds_until_the_eps_first_applies_torque(self):
    rig = SteerRateRig()
    for _ in range(30):
      rig.step(0, 0, 1, speed_kph=1., track_state=1)
      assert rig.CS.steer_startup_hold
    rig.step(0, 0, 0, speed_kph=4.)
    rig.step(0, 0, 0, speed_kph=4.)
    assert not rig.CS.steer_startup_hold
    # the same standby later in the drive is left alone
    for _ in range(30):
      rig.step(100, 0, 1, speed_kph=0., track_state=1)
      assert not rig.CS.steer_startup_hold

  def test_nothing_received_is_not_an_engagement(self):
    rig = SteerRateRig()
    rig.frame += 1
    feed(rig.CI, rig.frame)  # the parser's LKAS_BLOCK default, no 0x241 yet
    assert rig.CS.steer_startup_hold

  def test_an_eps_already_steering_needs_no_hold(self):
    # a device restart inside an ignition cycle
    rig = SteerRateRig()
    rig.step(0, 0, 0)
    rig.step(0, 0, 0)
    assert not rig.CS.steer_startup_hold


def test_intervention_bits_become_an_invalid_lkas_setting():
  CI, pk = car_interface(alpha_long=False), packer()
  healthy = pk.make_can_msg("CAM_SETTINGS", 2, {"LKAS_INERVENTION_ON1": 1, "ILKAS_NTERVENTION_ON2": 1})
  assert not feed(CI, 0, healthy)[0].invalidLkasSetting
  off = pk.make_can_msg("CAM_SETTINGS", 2, {"LKAS_INERVENTION_ON1": 0, "ILKAS_NTERVENTION_ON2": 0})
  assert feed(CI, 1, off)[0].invalidLkasSetting
  # the flag holds through the silent cycles between the message's arrivals
  for i in range(2, 12):
    assert feed(CI, i)[0].invalidLkasSetting
  # either bit alone is a live setting: cameras assert them unevenly, so the
  # single-bit states must not read as off
  on1_only = pk.make_can_msg("CAM_SETTINGS", 2, {"LKAS_INERVENTION_ON1": 1, "ILKAS_NTERVENTION_ON2": 0})
  assert not feed(CI, 12, on1_only)[0].invalidLkasSetting
  on2_only = pk.make_can_msg("CAM_SETTINGS", 2, {"LKAS_INERVENTION_ON1": 0, "ILKAS_NTERVENTION_ON2": 1})
  assert not feed(CI, 13, on2_only)[0].invalidLkasSetting


def test_faulted_camera_is_not_the_las_switch():
  # A faulted camera sends LANE_LINES 0 like the LAS switch, but with ERR_BIT set. Route
  # 55b9388c74f60c82/00000157 (AU CX-5 2022) held this frame from power-on: read as the switch, the
  # mici showed "LKAS is off" over the camera fault.
  CI = car_interface(alpha_long=False)
  las_off = bytes([0x42, 0, 0, 0, 0, 0, 0, 0])
  faulted = bytes.fromhex("4300000000011040")
  assert feed(CI, 0, (CAM_LANEINFO, las_off, 2))[0].invalidLkasSetting
  assert not feed(CI, 1, (CAM_LANEINFO, faulted, 2))[0].invalidLkasSetting

  # CAM_LKAS ERR_BIT_1 alone also marks the camera as faulted; same route's frames
  CI = car_interface(alpha_long=False)
  feed(CI, 0, (CAM_LKAS, bytes.fromhex("f8000960020000a7"), 2))
  feed(CI, 1, (CAM_LKAS, bytes.fromhex("08000960020000b6"), 2))
  ret = feed(CI, 2, (CAM_LANEINFO, las_off, 2))[0]
  assert not ret.invalidLkasSetting


class TestPermanentFault:
  """steerFaultPermanent is the EPS's LKAS_FAULT; the camera's ERR_BIT_1 alone is sun glare."""

  @staticmethod
  def camera(rig, fault):
    return [rig.packer.make_can_msg("CAM_LKAS", 2, {"ERR_BIT_1": fault, "ERR_BIT_2": fault})]

  @pytest.mark.parametrize("blocked", [0, 1])
  def test_camera_glare_is_not_a_permanent_fault(self, blocked):
    rig = SteerRateRig()
    rig.step(0, 0, 0)
    ret = rig.step(0, 0, blocked, extra=self.camera(rig, 1))
    assert rig.CS.cam_lkas["ERR_BIT_1"] == 1
    assert not ret.steerFaultPermanent

  def test_eps_fault_is_permanent_before_the_camera_follows(self):
    rig = SteerRateRig()
    rig.step(0, 0, 0)
    assert rig.step(0, 0, 1, lkas_fault=1).steerFaultPermanent
    assert rig.step(0, 0, 1, lkas_fault=1, extra=self.camera(rig, 1)).steerFaultPermanent


class TestLkasRearm:
  """lkas_arming spans the EPS's re-arm after the car's lane keep comes back on (LKAS_REARM_T)."""

  SETTING_OFF = {"LKAS_INERVENTION_ON1": 0, "ILKAS_NTERVENTION_ON2": 0}
  SETTING_ON = {"LKAS_INERVENTION_ON1": 1, "ILKAS_NTERVENTION_ON2": 1}

  def setting(self, rig, values):
    rig.frame += 1
    return feed(rig.CI, rig.frame, rig.packer.make_can_msg("CAM_SETTINGS", 2, values))[0]

  def off_then_on(self, rig):
    assert self.setting(rig, self.SETTING_OFF).invalidLkasSetting
    assert not rig.CS.lkas_arming
    for _ in range(50):
      rig.step(0, 0, 0)
    assert not self.setting(rig, self.SETTING_ON).invalidLkasSetting
    assert rig.CS.lkas_arming

  def test_armed_through_the_block_and_back_when_it_lifts(self):
    rig = SteerRateRig()
    self.off_then_on(rig)
    for _ in range(LKAS_REARM_FRAMES + 7):
      ret = rig.step(600, 0, 1, track_state=1)
      assert rig.CS.lkas_arming
      assert not ret.steerFaultTemporary
    rig.step(0, 0, 0)
    assert not rig.CS.lkas_arming

  def test_the_gap_before_the_block_rises_does_not_end_it(self):
    # route 00000105: no block while the setting is off, set 0.02 s after the edge
    rig = SteerRateRig()
    self.off_then_on(rig)
    rig.step(0, 0, 0)
    rig.step(0, 0, 0)
    assert rig.CS.lkas_arming
    for _ in range(LKAS_REARM_FRAMES - 3):
      rig.step(0, 0, 1, track_state=1)
    assert rig.CS.lkas_arming

  def test_a_clear_block_past_the_window_ends_it_without_a_request(self):
    # a straight road: small requests deliver nothing even when healthy
    rig = SteerRateRig()
    self.off_then_on(rig)
    for _ in range(LKAS_REARM_FRAMES):
      rig.step(50, 0, 0)
    assert not rig.CS.lkas_arming

  def test_delivery_ends_it_early(self):
    rig = SteerRateRig()
    self.off_then_on(rig)
    rig.step(600, 200, 0)
    assert not rig.CS.lkas_arming

  def test_switched_off_again_hands_back_to_the_setting(self):
    rig = SteerRateRig()
    self.off_then_on(rig)
    assert self.setting(rig, self.SETTING_OFF).invalidLkasSetting
    assert not rig.CS.lkas_arming

  def test_the_las_switch_arms_it_too(self):
    # on a CX-5 2022 the LAS switch reads as LANE_LINES 0 (0x9e, routes 0000024d, 0000027c)
    rig = SteerRateRig()
    rig.frame += 1
    assert feed(rig.CI, rig.frame, rig.packer.make_can_msg("CAM_LANEINFO", 2, {"LANE_LINES": 0}))[0].invalidLkasSetting
    rig.frame += 1
    assert not feed(rig.CI, rig.frame, rig.packer.make_can_msg("CAM_LANEINFO", 2, {"LANE_LINES": 2}))[0].invalidLkasSetting
    assert rig.CS.lkas_arming

  def test_never_armed_without_the_setting_going_off(self):
    rig = SteerRateRig()
    assert not self.setting(rig, self.SETTING_ON).invalidLkasSetting
    for _ in range(20):
      rig.step(600, 0, 1, track_state=1)
      assert not rig.CS.lkas_arming

  def test_the_older_eps_does_not_soft_disable_over_the_rearm(self):
    # its steerFaultTemporary is LKAS_BLOCK at road speed: 3 s of it is a soft disable, and MADS
    # would lose the lateral it is handing back. Past the window a block is a fault again.
    rig = SteerRateRig()
    rig.CI = car_interface(alpha_long=False, candidate=CAR.MAZDA_CX5)
    rig.CS = rig.CI.CS
    for _ in range(3):  # its LKAS speed gate reads ENGINE_DATA; one lone frame did not register
      rig.frame += 1
      feed(rig.CI, rig.frame, rig.packer.make_can_msg("ENGINE_DATA", 0, {"SPEED": 80.}))
    for _ in range(5):
      rig.step(0, 0, 0, speed_kph=80.)
    assert rig.step(0, 0, 1, speed_kph=80.).steerFaultTemporary, "a block at speed is a fault on this EPS"
    rig.step(0, 0, 0, speed_kph=80.)
    self.off_then_on(rig)
    for _ in range(LKAS_REARM_FAULT_FRAMES - 60):
      assert not rig.step(600, 0, 1, speed_kph=80.).steerFaultTemporary
    for _ in range(60):
      ret = rig.step(600, 0, 1, speed_kph=80.)
    assert ret.steerFaultTemporary


def test_cam_settings_absence_never_reads_as_off():
  # the parser's default zeros must not read as off on a car that never sends CAM_SETTINGS
  CI = car_interface(alpha_long=False)
  for i in range(10):
    assert not feed(CI, i)[0].invalidLkasSetting


class TestMrccButtonEvent:
  """The wheel's MRCC master press (CRZ_BTNS BIT1, active low) as a buttonEvent.

  Declared cars publish mainCruise like any master button; undeclared cars never read the
  bit, so an unknown idle level there cannot produce events.
  """

  def test_press_publishes_maincruise_on_a_declared_car(self):
    CI = car_interface()
    CI.CP_SP.flags |= MazdaFlagsSP.TJA_BUTTON
    pk = packer()
    ret, _ = feed(CI, 0, pk.make_can_msg("CRZ_BTNS", 0, {"BIT1": 1}))
    assert not ret.buttonEvents
    ret, _ = feed(CI, 1, pk.make_can_msg("CRZ_BTNS", 0, {"BIT1": 0, "BIT1_INV": 1}))
    assert [(be.type, be.pressed) for be in ret.buttonEvents] == [(ButtonType.mainCruise, True)]

  def test_press_is_invisible_on_an_undeclared_car(self):
    CI = car_interface()
    pk = packer()
    ret, _ = feed(CI, 0, pk.make_can_msg("CRZ_BTNS", 0, {"BIT1": 1}))
    ret, _ = feed(CI, 1, pk.make_can_msg("CRZ_BTNS", 0, {"BIT1": 0, "BIT1_INV": 1}))
    assert not ret.buttonEvents
    assert CI.CS.mrcc_button == 0


class TestOceaniaCluster:
  """A NZ CX-9 2021 cluster shows the held cruise speed over-read: displayed = held / 0.98 + 1
  (zoompilot/opendbc#7, four samples). speed stays the CAN value, speedCluster is the dash."""

  SAMPLES = [(6176, 32), (7352, 38), (10098, 52), (19504, 100)]  # raw CRZ_SPEED, cluster km/h

  @staticmethod
  def _feed(CI, raw):
    # the parser wants two counted frames before it trusts the message
    pk = packer()
    ret = None
    for i in range(2):
      ret = feed(CI, i, pk.make_can_msg("CRZ_EVENTS", 0, {"CRZ_SPEED": raw / 200. - 0.5, "CTR": i}))[0]
    return ret

  @pytest.mark.parametrize("raw, cluster", SAMPLES)
  def test_oceania_publishes_the_dash_number_as_speed_cluster(self, raw, cluster):
    CI = car_interface(alpha_long=False, candidate=CAR.MAZDA_CX9_2021)
    CI.CP_SP.flags |= MazdaFlagsSP.OCEANIA_CLUSTER
    ret = self._feed(CI, raw)
    assert round(ret.cruiseState.speedCluster * CV.MS_TO_KPH) == cluster
    assert abs(ret.cruiseState.speed * CV.MS_TO_KPH - (raw / 200. - 0.5)) < 0.01

  @pytest.mark.parametrize("raw, cluster", SAMPLES)
  def test_other_clusters_show_the_can_value(self, raw, cluster):
    CI = car_interface(alpha_long=False, candidate=CAR.MAZDA_CX9_2021)
    ret = self._feed(CI, raw)
    assert ret.cruiseState.speedCluster == ret.cruiseState.speed

  def test_the_flag_follows_the_oceania_wmi(self):
    for wmi, expect in (("JM0", True), ("JM3", False), ("JM7", False), ("RN2", False)):
      CP = car_params(CAR.MAZDA_CX9_2021)
      CP.carVin = wmi + "TCBDY5M0123456"[:14]
      CP_SP = car_params_sp(CP, CAR.MAZDA_CX9_2021)
      assert bool(CP_SP.flags & MazdaFlagsSP.OCEANIA_CLUSTER) == expect, wmi


class TestDistanceButtons:
  """DISTANCE_LESS is upstream's one gapAdjustCruise button; DISTANCE_MORE is read as a level
  for the fork's opposite-direction step and never becomes a button event."""

  def _press(self, CI, less, more, i):
    pk = packer()
    return feed(CI, i, pk.make_can_msg("CRZ_BTNS", 0, {"DISTANCE_LESS": less, "DISTANCE_MORE": more, "CTR": i % 16}))[0]

  def test_closer_is_the_gap_button_and_farther_is_a_level(self):
    CI = car_interface(alpha_long=True)
    self._press(CI, 0, 0, 0)
    ret = self._press(CI, 1, 0, 1)
    assert [be.type for be in ret.buttonEvents] == [structs.CarState.ButtonEvent.Type.gapAdjustCruise]
    assert CI.CS.distance_more_button == 0
    ret = self._press(CI, 0, 1, 2)
    assert CI.CS.distance_more_button == 1
    assert not any(be.type == structs.CarState.ButtonEvent.Type.gapAdjustCruise and be.pressed for be in ret.buttonEvents)

  @pytest.mark.parametrize("setting, bars", [(0, 0), (1, 4), (2, 3), (3, 2), (4, 1), (5, 0)])
  def test_the_radars_distance_setting_is_read_as_dash_bars(self, setting, bars):
    CI = car_interface(alpha_long=True)
    for i in range(2):
      feed(CI, i, packer().make_can_msg("CRZ_CTRL", 0, {"DISTANCE_SETTING": setting}))
    assert CI.CS.gap_bars == bars

  def test_no_bars_on_stock_longitudinal(self):
    CI = car_interface(alpha_long=False)
    for i in range(2):
      feed(CI, i, packer().make_can_msg("CRZ_CTRL", 0, {"DISTANCE_SETTING": 2}))
    assert CI.CS.gap_bars == 0


class TestGasPressed:
  """PEDAL_GAS is a press above GAS_PRESSED_ON and stays one down to GAS_PRESSED_HOLD, on every frame
  as the panda reads them (MAZDA_GAS_PRESSED_ON/HOLD in safety/modes/mazda.h)."""

  @staticmethod
  def run(CI, frames_per_update, start=0):
    pk = packer()
    out = []
    for i, frames in enumerate(frames_per_update, start):
      ret, _ = feed(CI, i, *[pk.make_can_msg("ENGINE_DATA", 0, {"SPEED": 80, "PEDAL_GAS": g}) for g in frames])
      out.append(ret.gasPressed)
    return out

  def test_a_resting_foot_is_not_a_press(self):
    # route 98673c0899e64dff/00000194 t+301: 4-20, flickering to 0, for 6 s at 88 km/h
    CI = car_interface(alpha_long=True)
    assert not any(self.run(CI, [[g] for g in [4, 0, 8, 12, 0, 16, 20, 4, 0, 4] * 10]))

  def test_press_and_hold(self):
    CI = car_interface(alpha_long=True)
    seq = [0, GAS_PRESSED_ON, GAS_PRESSED_ON + 1, GAS_PRESSED_HOLD, GAS_PRESSED_ON, GAS_PRESSED_HOLD - 1,
           GAS_PRESSED_HOLD, GAS_PRESSED_ON]
    assert self.run(CI, [[g] for g in seq]) == [False, False, True, True, True, False, False, False]

  def test_every_frame_counts(self):
    # a press and its release inside one update, as the panda sees both
    CI = car_interface(alpha_long=True)
    assert self.run(CI, [[0], [GAS_PRESSED_ON + 1, GAS_PRESSED_HOLD], [], [GAS_PRESSED_HOLD - 1]]) == [False, True, True, False]

  def test_radar_teardown_keeps_develops_reading(self):
    # any pedal is a press, as the panda reads it under LONG
    CI = car_interface(alpha_long=True, teardown=True)
    assert self.run(CI, [[g] for g in [0, 4, 0, GAS_PRESSED_HOLD, GAS_PRESSED_ON + 1, 1, 0]]) == \
      [False, True, False, True, True, True, False]


class TestKeyOff:
  """key_off follows 0x9E leaving the run state, the car's own key-off (route 0000007d, D at standstill)."""

  RUN = bytes.fromhex("d000a37000476f84")       # IGNITION_STATE 6
  KEY_OFF = bytes.fromhex("5000007000000084")   # IGNITION_STATE 2, 80 ms before ignitionCan drops

  def setup_method(self):
    self.CI = car_interface(alpha_long=False)
    self.frame = 0

  def step(self, dat=None):
    self.frame += 1
    ret, _ = feed(self.CI, self.frame, *([(0x9E, dat, 0)] if dat is not None else []))
    return ret

  def test_run_then_key_off(self):
    self.step(self.RUN)
    assert not self.CI.CS.key_off
    self.step(self.KEY_OFF)
    assert self.CI.CS.key_off
    # 0x9E keeps sending state 2 while everything else goes quiet, and holds it with nothing new
    self.step(self.KEY_OFF)
    self.step()
    assert self.CI.CS.key_off

  def test_back_to_run_clears_it(self):
    self.step(self.RUN)
    self.step(self.KEY_OFF)
    self.step(self.RUN)
    assert not self.CI.CS.key_off

  def test_nothing_before_the_run_state_is_seen(self):
    # the parser reads 0 before the first frame, and a drive that starts mid shutdown is not a key-off
    self.step()
    assert not self.CI.CS.key_off
    self.step(self.KEY_OFF)
    assert not self.CI.CS.key_off

  def test_the_shutdown_raises_no_can_fault(self):
    # only 0x9E is sent, so the parsers read invalid until the car reports key-off
    assert not self.step(self.RUN).canValid
    for _ in range(300):  # past the bus timeout
      ret = self.step(self.KEY_OFF)
      assert ret.canValid and not ret.canTimeout
