"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Alpha long by radar teardown, the driver's alternative to the radar race (MazdaRadarMode): the
toggle's CarParams, then carstate through the real CarInterface and its parsers (the FSC settle gate,
the radar session response, the two-master guard, the PEDALS main-off debounce) and the frames the
controller puts on both sides of the harness.
"""
import pytest

from opendbc.can import CANParser
from opendbc.car import Bus, DT_CTRL
from opendbc.car.mazda import mazdacan
from opendbc.car.mazda.carstate import CarState
from opendbc.car.mazda.tests.conftest import (CRZ_CTRL, CRZ_INFO, DBC_NAME, RADAR_STATIC, car_interface, car_params, eps_fw, frames, packer, pcm_fw,
                                              set_up_car,
                                              parse_frame, step, step_teardown)
from opendbc.car.mazda.values import CAR, DBC, RACE_PLATFORMS, STEER_TO_ZERO_EPS_FW, CarControllerParams, MazdaFlags, MazdaSafetyFlags
from opendbc.sunnypilot.car.mazda.long_mode import HOLD_KEPT, HOLD_PARAM, HOLD_RACE_FAILED, RADAR_MODE_PARAM, RADAR_MODE_RACE, STOCK_CRUISE_PARAM, \
  LongOffer, apply_long_mode, car_long_offer
from opendbc.sunnypilot.car.stock_ecu import StockEcuState

MAIN_OFF_DEBOUNCE_SAMPLES = CarControllerParams.MAIN_OFF_DEBOUNCE_SAMPLES
CAM_LANEINFO = 0x440

def teardown_ci():
  return car_interface(alpha_long=True, teardown=True)


CAM_EMPTY = 0x21d
CAM_PEDESTRIAN = 0x25d
RADAR_UDS_RESP = 0x76c

# Real CAM_LANEINFO prefixes, captured on two CX-5 2022s running the same FSC firmware
# (GSH7-67XK2-U). Only byte 1 differs: bit 5 is BIT2, bit 6 is NO_ERR_BIT.
BOOTING = bytes([0x42, 0b01000001, 0, 0, 0, 0, 0, 0])       # NO_ERR_BIT set: still booting
SETTLED = bytes([0x42, 0b00000001, 0, 0, 0, 0, 0, 0])       # markers clear: settled
BIT2_LATCHED = bytes([0x41, 0b00100001, 0, 0, 0, 0, 0, 0])  # BIT2 (HBC armed) high for a whole cycle
FAULTED = bytes([0x42, 0b00000001, 0, 0, 0, 0x01, 0, 0])    # ERR_BIT (bit 40) set

# Exercise CAM_LANEINFO at its longest measured period, 0.563 s, so freshness tests match the bus cadence.
CAM_LANEINFO_PERIOD_FRAMES = int(0.563 / DT_CTRL)

SETTLE_T = CarControllerParams.FSC_SETTLE_T
GUARD_T = CarControllerParams.STOCK_RADAR_GUARD_T
ACK_GUARD_T = CarControllerParams.STOCK_RADAR_ACK_GUARD_T
PROGRAMMING_ACK = bytes.fromhex("065002001901f400")  # route 00000025 t+10.538


def t_ns(i):
  return int(i * DT_CTRL * 1e9)


def feed_laneinfo(CI, payload, secs):
  # payload None = a camera dropout, nothing on the bus at all
  n = int(secs / DT_CTRL)
  for i in range(n):
    msgs = [(CAM_LANEINFO, payload, 2)] if payload is not None and i % CAM_LANEINFO_PERIOD_FRAMES == 0 else []
    CI.update([(t_ns(i), msgs)])
  return CI.CS.fsc_settled


def feed(CI, i, *msgs):
  """One CarInterface.update with the packer tuples (or (addr, dat, bus) triples) given."""
  return CI.update([(t_ns(i), [(m[0], m[1], m[2]) for m in msgs])])


class TestFscSettleGate:
  """The gate that holds the radar teardown until the camera (FSC) has booted.

  It must hold while the camera is booting or faulted, and must not be vetoed indefinitely
  by a bit that carries no boot information.
  """

  def test_never_settles_while_boot_marker_is_set(self):
    assert not feed_laneinfo(teardown_ci(), BOOTING, SETTLE_T * 2)

  def test_never_settles_while_err_bit_is_set(self):
    # a latched i-ACTIVSENSE fault shows the boot markers clear, so ERR_BIT must veto on its own
    assert not feed_laneinfo(teardown_ci(), FAULTED, SETTLE_T * 2)

  def test_settles_once_the_boot_marker_clears(self):
    CI = teardown_ci()
    assert not feed_laneinfo(CI, BOOTING, 3.0)
    assert not feed_laneinfo(CI, SETTLED, SETTLE_T - 1.0)
    assert feed_laneinfo(CI, SETTLED, 1.5)

  def test_a_latched_bit2_does_not_block_the_teardown_forever(self):
    # BIT2 may remain high for an entire ignition cycle without indicating an incomplete boot.
    assert feed_laneinfo(teardown_ci(), BIT2_LATCHED, SETTLE_T * 1.5)

  def test_settles_at_the_longest_observed_camera_period(self):
    # The freshness window must span the longest measured CAM_LANEINFO period.
    assert feed_laneinfo(teardown_ci(), SETTLED, SETTLE_T * 1.5)

  def test_camera_dropout_resets_the_settle_timer(self):
    # A genuine camera dropout restarts the settle timer.
    CI = teardown_ci()
    feed_laneinfo(CI, SETTLED, SETTLE_T * 0.8)
    feed_laneinfo(CI, None, CarControllerParams.CAM_LANEINFO_FRESH_T + 0.5)
    assert not feed_laneinfo(CI, SETTLED, SETTLE_T * 0.5)
    assert feed_laneinfo(CI, SETTLED, SETTLE_T * 0.6)

  def test_hbc_arming_follows_bit2_while_fresh(self):
    # BIT2 is the camera's auto high-beam arming, relayed to the cluster through CRZ_CTRL
    CI = teardown_ci()
    feed_laneinfo(CI, BIT2_LATCHED, 1.0)
    assert CI.CS.hbc_request
    feed_laneinfo(CI, SETTLED, 1.0)
    assert not CI.CS.hbc_request
    # a silent camera relays nothing
    feed_laneinfo(CI, BIT2_LATCHED, 1.0)
    feed_laneinfo(CI, None, CarControllerParams.CAM_LANEINFO_FRESH_T + 0.5)
    assert not CI.CS.hbc_request

  def test_gate_starts_closed_before_any_camera_frame(self):
    # the parser reads all-zero before the first frame, which would otherwise look settled
    CI = teardown_ci()
    for i in range(int(SETTLE_T * 2 / DT_CTRL)):
      CI.update([(t_ns(i), [])])
    assert not CI.CS.fsc_settled


class TestStockFcw:
  """0x21d (CAM_EMPTY) is not a warning: it leaves its idle 0x7f for any close object ahead in drive,
  counting down with the range, and goes back on reverse. The payloads are from the teardown drive
  a96a55132ec522c9/00000115, which raised a false FCW creeping up to a garage wall at 1.1 m/s."""

  IDLE = bytes.fromhex("7f3fff06502affff")
  NEAR_WALL = (bytes.fromhex("51114706502ace73"), bytes.fromhex("4d0d3706502ad294"), bytes.fromhex("47071f06502ad294"))

  def feed_21d(self, CI, payload, i=0):
    ret, _ = feed(CI, i, (CAM_EMPTY, payload, 2))
    return ret

  def test_close_object_is_not_fcw(self):
    CI = teardown_ci()
    assert self.feed_21d(CI, self.IDLE).stockFcw is False
    for i, payload in enumerate(self.NEAR_WALL, 1):
      assert self.feed_21d(CI, payload, i).stockFcw is False

  def test_no_fcw_before_first_camera_frame(self):
    # the parser reads every camera signal as 0 before the first frame
    ret, _ = teardown_ci().update([(0, [])])
    assert ret.stockFcw is False

  def test_ped_warning_bit_sets_fcw(self):
    # never observed in 1.57M corpus frames, wired for coverage: PED_WARNING is bit 9
    CI = teardown_ci()
    self.feed_21d(CI, self.IDLE)
    ret, _ = feed(CI, 1, (CAM_PEDESTRIAN, bytes.fromhex("07fa3c0000000000"), 2), (CAM_EMPTY, self.IDLE, 2))
    assert ret.stockFcw is True


class TestRadarSessionResponse:
  """The radar answers session requests within ~10 ms (route 000000fe t+15.0), and the
  session manager consumes the flag on the same control frame it is set."""

  def test_negative_response_sets_refused(self):
    CI = teardown_ci()
    assert not CI.CS.radar_session_refused
    # 03 7F 10 22: conditionsNotCorrect to a session-control request
    feed(CI, 0, (RADAR_UDS_RESP, bytes.fromhex("037f102200000000"), 0))
    assert CI.CS.radar_session_refused
    feed(CI, 1)
    assert not CI.CS.radar_session_refused, "the flag is same-frame, not latched"

  def test_positive_response_is_not_a_refusal(self):
    CI = teardown_ci()
    # the real capture: 06 50 02 with the session parameter record (P2*=5.0 s)
    feed(CI, 0, (RADAR_UDS_RESP, bytes.fromhex("065002001901f400"), 0))
    assert not CI.CS.radar_session_refused

  def test_response_pending_is_not_a_refusal(self):
    CI = teardown_ci()
    # 03 7F 10 78: requestCorrectlyReceived-ResponsePending; UDS clients wait through it
    feed(CI, 0, (RADAR_UDS_RESP, bytes.fromhex("037f107800000000"), 0))
    assert not CI.CS.radar_session_refused


def feed_guard(CI, secs, radar_alive, start_frame=0, acc_active=False):
  pk = packer()
  ret = None
  n = int(secs / DT_CTRL)
  CI.CC.radar_session.control_active = not radar_alive  # the controller's claim, from its session in production
  for i in range(start_frame, start_frame + n):
    msgs = [pk.make_can_msg("PEDALS", 0, {"ACC_OFF": 0 if acc_active else 1, "ACC_ACTIVE": 1 if acc_active else 0})]
    msgs.append(pk.make_can_msg("ENGINE_DATA", 0, {"SPEED": 0}))
    if radar_alive:
      msgs.append(mazdacan.create_acc_command(pk, 0, i, 0., long_active=False, acc_available=True))
    ret, _ = feed(CI, i, *msgs)
  return ret, start_frame + n


class TestTwoMasterGuard:
  """Availability is the main switch from the first frame (lateral needs only that, and the
  panda reads the same PEDALS sample). The radar guard gates cruise: before the first teardown
  it is the expected boot phase and must only hold enabled low (no fault alert); once the radar
  has been silenced, hearing it again is a genuine two-master conflict and must raise accFaulted."""

  def test_boot_phase_is_not_a_fault(self):
    # radar broadcasting, teardown not started: main on shows (MADS may arm), cruise is not
    # owned, no Cruise Fault
    CI = teardown_ci()
    ret, _ = feed_guard(CI, 5.0, radar_alive=True)
    assert not ret.accFaulted
    assert ret.cruiseState.available
    assert not ret.cruiseState.enabled
    assert not CI.CS.radar_owned

  def test_ownership_arrives_with_radar_silence(self):
    CI = teardown_ci()
    ret, n = feed_guard(CI, 5.0, radar_alive=True)
    ret, n = feed_guard(CI, GUARD_T + 0.5, radar_alive=False, start_frame=n)
    assert not ret.accFaulted
    assert CI.CS.radar_owned
    assert ret.cruiseState.available

  def test_ownership_needs_the_whole_guard(self):
    CI = teardown_ci()
    ret, n = feed_guard(CI, 5.0, radar_alive=True)
    ret, n = feed_guard(CI, GUARD_T - 0.1, radar_alive=False, start_frame=n)
    assert not CI.CS.radar_owned
    assert not CI.CS.stock_radar_gone
    assert ret.cruiseState.available  # the main switch never waited
    ret, n = feed_guard(CI, 0.2, radar_alive=False, start_frame=n)
    assert CI.CS.radar_owned
    assert CI.CS.stock_radar_gone

  def ack(self, CI, n, requested=True):
    # the radar's positive reply to our programming request, on a healthy bus
    CI.CC.radar_session.programming_sent = requested
    pk = packer()
    feed(CI, n, pk.make_can_msg("PEDALS", 0, {"ACC_OFF": 1}), pk.make_can_msg("ENGINE_DATA", 0, {"SPEED": 0}),
         (RADAR_UDS_RESP, PROGRAMMING_ACK, 0))
    return n + 1

  def test_an_acknowledged_request_shortens_the_guard(self):
    CI = teardown_ci()
    ret, n = feed_guard(CI, 5.0, radar_alive=True)
    n = self.ack(CI, n)
    ret, n = feed_guard(CI, ACK_GUARD_T - 0.05, radar_alive=False, start_frame=n)
    assert not CI.CS.radar_owned
    ret, n = feed_guard(CI, 0.1, radar_alive=False, start_frame=n)
    assert CI.CS.radar_owned

  def test_stock_traffic_after_the_ack_needs_the_whole_guard(self):
    CI = teardown_ci()
    ret, n = feed_guard(CI, 5.0, radar_alive=True)
    n = self.ack(CI, n)
    ret, n = feed_guard(CI, 0.1, radar_alive=True, start_frame=n)
    ret, n = feed_guard(CI, ACK_GUARD_T + 0.1, radar_alive=False, start_frame=n)
    assert not CI.CS.radar_owned
    ret, n = feed_guard(CI, GUARD_T, radar_alive=False, start_frame=n)
    assert CI.CS.radar_owned

  def test_an_ack_without_our_request_counts_for_nothing(self):
    CI = teardown_ci()
    ret, n = feed_guard(CI, 5.0, radar_alive=True)
    n = self.ack(CI, n, requested=False)
    ret, n = feed_guard(CI, ACK_GUARD_T + 0.1, radar_alive=False, start_frame=n)
    assert not CI.CS.radar_owned

  def test_radar_return_after_teardown_is_a_fault(self):
    CI = teardown_ci()
    ret, n = feed_guard(CI, 5.0, radar_alive=True)
    ret, n = feed_guard(CI, GUARD_T + 0.5, radar_alive=False, start_frame=n)
    ret, n = feed_guard(CI, 0.5, radar_alive=True, start_frame=n)
    assert ret.accFaulted
    # A returned radar revokes ownership (cruise), not the main switch: lateral stays.
    assert not CI.CS.radar_owned
    assert ret.cruiseState.available
    ret, n = feed_guard(CI, GUARD_T + 0.5, radar_alive=False, start_frame=n)
    assert not ret.accFaulted
    assert CI.CS.radar_owned

  def test_a_bus_blip_does_not_rerun_the_guard(self):
    # the radar is in its diagnostic session whatever the vehicle bus does: a witness gap the
    # CANParser would also see as invalid (canValid blocks engagement on its own) neither
    # revokes ownership nor re-runs the 1.27 s guard once the bus is back
    CI = teardown_ci()
    ret, n = feed_guard(CI, 5.0, radar_alive=True)
    ret, n = feed_guard(CI, GUARD_T + 0.5, radar_alive=False, start_frame=n)
    assert ret.cruiseState.available
    for i in range(n, n + 30):  # 0.3 s of nothing at all, past both witness windows
      ret, _ = feed(CI, i)
    n += 30
    assert not CI.CS.radar_bus_healthy
    assert not CI.CS.stock_radar_gone  # the silence is the bus, not evidence
    assert ret.cruiseState.available
    assert not ret.accFaulted
    ret, n = feed_guard(CI, 0.05, radar_alive=False, start_frame=n)
    assert CI.CS.radar_bus_healthy
    assert ret.cruiseState.available

  def test_a_dead_bus_is_not_adopted_as_a_silenced_radar(self):
    # boot with no vehicle traffic at all: the silence is the bus, not a teardown
    CI = teardown_ci()
    ret = None
    for i in range(int((GUARD_T + 1.0) / DT_CTRL)):
      ret, _ = feed(CI, i)
    assert not CI.CS.stock_radar_gone
    assert not ret.cruiseState.available

  def test_stock_engagement_inside_the_guard_is_not_reported(self):
    # A stock MRCC engagement before the takeover is the body's: main shows, enabled does not.
    ret, _ = feed_guard(teardown_ci(), 5.0, radar_alive=True, acc_active=True)
    assert ret.cruiseState.available
    assert not ret.cruiseState.enabled

  def test_engagement_still_live_when_the_guard_lifts_is_not_adopted(self):
    # Silence alone must not turn a pre-existing stock engagement into an openpilot engage:
    # that edge would arrive with no driver input behind it.
    CI = teardown_ci()
    ret, n = feed_guard(CI, 5.0, radar_alive=True, acc_active=True)
    ret, n = feed_guard(CI, GUARD_T + 0.5, radar_alive=False, acc_active=True, start_frame=n)
    assert ret.cruiseState.available
    assert not ret.cruiseState.enabled

  def test_engagement_after_an_idle_sample_is_adopted(self):
    CI = teardown_ci()
    ret, n = feed_guard(CI, 5.0, radar_alive=True, acc_active=True)
    ret, n = feed_guard(CI, GUARD_T + 0.5, radar_alive=False, acc_active=True, start_frame=n)
    ret, n = feed_guard(CI, 0.2, radar_alive=False, acc_active=False, start_frame=n)
    assert not ret.cruiseState.enabled
    ret, n = feed_guard(CI, 0.2, radar_alive=False, acc_active=True, start_frame=n)
    assert ret.cruiseState.enabled


class TestMainOffDebounce:
  """Under alpha long, main is PEDALS arming, debounced off: both bits low for
  MAIN_OFF_DEBOUNCE_SAMPLES samples is a main-off, brake or no brake. It replaces a brake-hold that
  let a both-low run under braking land only inside a button's context, which missed a cancel
  mashed under braking (route 7f9e3ff336 t+484-488), the KE's MODE_X main-off at a stop
  (route_ke_0b seg 3), and a main-off with no visible button (000001f0--b507914e9e seg 0 t+10.69).
  No both-low run that came back on its own appears in 4026 segments."""

  @staticmethod
  def armed_and_silent(CI):
    # get past the two-master guard with the main armed so availability starts True
    pk = packer()
    CI.CC.radar_session.control_active = True
    n = int((GUARD_T + 0.5) / DT_CTRL)
    for i in range(n):
      ret, _ = feed(CI, i, pk.make_can_msg("PEDALS", 0, {"ACC_OFF": 1}), pk.make_can_msg("ENGINE_DATA", 0, {"SPEED": 0}))
    assert ret.cruiseState.available
    return pk, n

  @staticmethod
  def feed_pedals(CI, pk, n0, samples, brake, armed=False):
    # one PEDALS sample per feed
    ret = None
    for i in range(n0, n0 + samples):
      ret, _ = feed(CI, i, pk.make_can_msg("ENGINE_DATA", 0, {"SPEED": 0}), pk.make_can_msg("PEDALS", 0, {"ACC_OFF": int(armed), "BRAKE_ON": int(brake)}))
    return ret, n0 + samples

  @pytest.mark.parametrize("brake", [True, False], ids=["brake", "no_brake"])
  def test_main_off_lands_after_the_debounce(self, brake):
    CI = teardown_ci()
    pk, n = self.armed_and_silent(CI)
    ret, n = self.feed_pedals(CI, pk, n, MAIN_OFF_DEBOUNCE_SAMPLES - 1, brake)
    assert ret.cruiseState.available
    ret, n = self.feed_pedals(CI, pk, n, 1, brake)
    assert not ret.cruiseState.available

  def test_short_dropout_is_held(self):
    CI = teardown_ci()
    pk, n = self.armed_and_silent(CI)
    for _ in range(3):
      ret, n = self.feed_pedals(CI, pk, n, MAIN_OFF_DEBOUNCE_SAMPLES - 1, brake=True)
      assert ret.cruiseState.available
      ret, n = self.feed_pedals(CI, pk, n, 1, brake=True, armed=True)

  def test_main_on_lands_on_one_sample(self):
    CI = teardown_ci()
    pk, n = self.armed_and_silent(CI)
    _, n = self.feed_pedals(CI, pk, n, MAIN_OFF_DEBOUNCE_SAMPLES, brake=True)
    ret, n = self.feed_pedals(CI, pk, n, 1, brake=True, armed=True)
    assert ret.cruiseState.available

  def test_debounce_counts_pedals_samples(self):
    # the panda counts PEDALS messages: a carstate frame without a fresh sample (a late or lost
    # PEDALS) must not count, or carstate's main falls ahead of the panda's
    CI = teardown_ci()
    pk, n = self.armed_and_silent(CI)
    ret = None
    for i in range(n, n + 2 * (MAIN_OFF_DEBOUNCE_SAMPLES - 1)):
      msgs = [pk.make_can_msg("ENGINE_DATA", 0, {"SPEED": 0})]
      if (i - n) % 2 == 0:
        msgs.append(pk.make_can_msg("PEDALS", 0, {"ACC_OFF": 0, "BRAKE_ON": 1}))
      ret, _ = feed(CI, i, *msgs)
    assert ret.cruiseState.available

  def test_debounce_is_the_panda_s(self):
    import os
    import re
    import opendbc.safety
    header = open(os.path.join(os.path.dirname(opendbc.safety.__file__), "modes", "mazda_teardown.h")).read()
    samples = int(re.search(r"#define MAZDA_MAIN_OFF_DEBOUNCE\s+(\d+)U", header).group(1))
    assert samples == MAIN_OFF_DEBOUNCE_SAMPLES


def offer(CP, alpha_long=True, **settings) -> LongOffer:
  return car_long_offer(CP, settings.get, alpha_long)


class TestLongModeToggle:
  """Under alpha long the driver's choice, read at car start: the teardown is the default and stock longitudinal
  never changes."""

  @pytest.mark.parametrize("value, race", [(None, False), (0, False), (1, True), ("1", True), ("0", False), (2, False), ("x", False)])
  def test_param_values(self, value, race):
    CP = car_params(alpha_long=True)
    assert offer(CP, **{HOLD_PARAM: HOLD_KEPT} | ({} if value is None else {RADAR_MODE_PARAM: value})).race == race

  def test_teardown_by_default(self):
    # the interface builds the teardown; only a chosen race changes it
    CP = car_params(alpha_long=True, teardown=True)
    apply_long_mode(CP, {HOLD_PARAM: HOLD_KEPT})
    assert CP.flags & MazdaFlags.RADAR_TEARDOWN

  def test_race_when_chosen(self):
    CP = car_params(alpha_long=True)
    apply_long_mode(CP, {HOLD_PARAM: HOLD_KEPT, RADAR_MODE_PARAM: RADAR_MODE_RACE})
    param = CP.safetyConfigs[0].safetyParam
    assert param & MazdaSafetyFlags.RADAR_RACE and not param & MazdaSafetyFlags.LONG
    assert not CP.flags & MazdaFlags.RADAR_TEARDOWN
    assert not CP.radarUnavailable

  def test_the_race_is_untested_off_its_platforms(self):
    CP = car_params(CAR.MAZDA_CX5, alpha_long=True, car_fw=eps_fw(sorted(STEER_TO_ZERO_EPS_FW)[0]))
    assert offer(CP).radar_method and offer(CP).untested
    # and still races where the driver picks it
    param = CP.safetyConfigs[0].safetyParam
    assert param & MazdaSafetyFlags.RADAR_RACE and not param & MazdaSafetyFlags.LONG
    assert not CP.flags & MazdaFlags.RADAR_TEARDOWN

  def test_a_denied_pcm_runs_the_teardown_whatever_the_param(self, monkeypatch):
    monkeypatch.setattr("opendbc.car.mazda.values.RACE_DENIED_PCM_PREFIXES", (b'DENY-',))
    CP = car_params(alpha_long=True, teardown=True, car_fw=[pcm_fw(b'DENY-188K2-A\x00\x00')])
    assert not offer(CP).radar_method
    apply_long_mode(CP, {RADAR_MODE_PARAM: RADAR_MODE_RACE})
    assert CP.flags & MazdaFlags.RADAR_TEARDOWN
    assert CP.safetyConfigs[0].safetyParam & MazdaSafetyFlags.LONG

  @pytest.mark.parametrize(("platform", "part"), [
    (CAR.MAZDA_CX8_2023, b'SH32-188K2-B\x00\x00'), (CAR.MAZDA_6, b'SHBT-188K2-F\x00\x00'),
    (CAR.MAZDA_6, b'SH07-188K2-W\x00\x00'), (CAR.MAZDA_6, b'SH08-188K2-W\x00\x00'),
  ])
  def test_the_diesels_race(self, platform, part):
    eps = eps_fw(sorted(STEER_TO_ZERO_EPS_FW)[0])
    assert offer(car_params(platform, alpha_long=True, car_fw=eps + [pcm_fw(part)])).stock_switch

  def test_teardown_replaces_the_race(self):
    CP = car_params(alpha_long=True, teardown=True)
    param = CP.safetyConfigs[0].safetyParam
    assert param & MazdaSafetyFlags.LONG
    assert not param & MazdaSafetyFlags.RADAR_RACE
    assert param & MazdaSafetyFlags.EPS_HW
    assert CP.flags & MazdaFlags.RADAR_TEARDOWN
    # the radar is silenced: no tracks
    assert CP.radarUnavailable
    assert CP.openpilotLongitudinalControl and CP.pcmCruise

  def test_stock_longitudinal_is_untouched(self):
    CP = car_params(alpha_long=False, teardown=True)
    assert not CP.flags & MazdaFlags.RADAR_TEARDOWN
    assert not CP.safetyConfigs[0].safetyParam & (MazdaSafetyFlags.LONG | MazdaSafetyFlags.RADAR_RACE)

  def test_other_brands_are_untouched(self):
    CP = car_params(alpha_long=True)
    CP.brand = "toyota"
    before = (CP.flags, CP.safetyConfigs[0].safetyParam)
    apply_long_mode(CP, {})
    assert (CP.flags, CP.safetyConfigs[0].safetyParam) == before

  def test_the_parsers_follow_the_mode(self):
    # the race checks the live radar's CRZ_INFO; the teardown silences it, so it never gates canValid
    for teardown, ignored in ((False, False), (True, True)):
      CP = car_params(alpha_long=True, teardown=teardown)
      pt = CarState.get_can_parsers(CP, None)[Bus.pt]
      assert pt.message_states[CRZ_INFO].ignore_alive == ignored

  def test_race_controller_publishes_no_takeover(self):
    CI = car_interface(alpha_long=True)
    assert CI.CC.stock_ecu_state == StockEcuState.NOT_NEEDED
    assert not CI.CS.radar_teardown


def owned_step(cc, cs, **kwargs):
  """One frame with the radar silenced and owned, openpilot engaged."""
  kwargs.setdefault("cruise_engaged", True)
  return step_teardown(cc, cs, stock_radar_alive=False, **kwargs)


class TestLongOffer:
  """How longitudinal is offered and set up, from the platform, the firmware and the car's settings
  (long_mode.long_offer), on the car as get_car hands it to card."""
  STZ = eps_fw(sorted(STEER_TO_ZERO_EPS_FW)[0])

  def test_the_race_platforms_have_a_radar(self):
    assert RACE_PLATFORMS and all(Bus.radar in DBC[platform] for platform in RACE_PLATFORMS)

  @pytest.mark.parametrize("alpha_long", [False, True])
  def test_default_is_the_race_with_no_alpha_switch(self, alpha_long):
    CP = set_up_car(alpha_long=alpha_long, car_fw=[pcm_fw()])
    assert offer(CP, alpha_long) == LongOffer(stock_switch=True, on=True, race=True)
    assert CP.openpilotLongitudinalControl
    param = CP.safetyConfigs[0].safetyParam
    assert param & MazdaSafetyFlags.RADAR_RACE and not param & MazdaSafetyFlags.LONG
    assert not CP.flags & MazdaFlags.RADAR_TEARDOWN
    # the radar is live: its tracks, and the long tune the teardown gets
    assert not CP.radarUnavailable and CP.pcmCruise and CP.stopAccel == -1.0

  @pytest.mark.parametrize("candidate", sorted(RACE_PLATFORMS))
  def test_default_on_every_race_platform_with_a_steer_to_zero_eps(self, candidate):
    CP = set_up_car(candidate, car_fw=self.STZ + [pcm_fw(b'PYKB-188K2-B\x00\x00')])
    assert offer(CP).stock_switch and CP.openpilotLongitudinalControl
    assert CP.safetyConfigs[0].safetyParam & MazdaSafetyFlags.RADAR_RACE

  @pytest.mark.parametrize("alpha_long", [False, True])
  def test_stock_cruise_is_the_car_untouched(self, alpha_long):
    params = {STOCK_CRUISE_PARAM: True}
    CP = set_up_car(alpha_long=alpha_long, car_fw=[pcm_fw()], params=params)
    assert offer(CP, alpha_long, **params) == LongOffer(stock_switch=True)
    assert not CP.openpilotLongitudinalControl
    assert not CP.flags & MazdaFlags.RADAR_TEARDOWN
    assert not CP.safetyConfigs[0].safetyParam & (MazdaSafetyFlags.LONG | MazdaSafetyFlags.RADAR_RACE)

  @pytest.mark.parametrize("hold", [HOLD_KEPT, HOLD_RACE_FAILED])
  def test_a_car_held_on_the_alpha_interface(self, hold):
    # set up that way before the default existed, or taken off the race by its first drives
    params = {HOLD_PARAM: hold, STOCK_CRUISE_PARAM: True}  # the stock cruise switch means nothing here
    held = LongOffer(alpha_switch=True, radar_method=True, failed=hold == HOLD_RACE_FAILED)
    CP = set_up_car(alpha_long=False, car_fw=[pcm_fw()], params=params)
    assert offer(CP, False, **params) == held and not CP.openpilotLongitudinalControl
    CP = set_up_car(alpha_long=True, car_fw=[pcm_fw()], params=params)
    assert offer(CP, **params) == held._replace(on=True)
    assert CP.flags & MazdaFlags.RADAR_TEARDOWN and CP.safetyConfigs[0].safetyParam & MazdaSafetyFlags.LONG and CP.radarUnavailable
    params[RADAR_MODE_PARAM] = RADAR_MODE_RACE
    CP = set_up_car(alpha_long=True, car_fw=[pcm_fw()], params=params)
    assert offer(CP, **params) == held._replace(on=True, race=True)
    assert CP.safetyConfigs[0].safetyParam & MazdaSafetyFlags.RADAR_RACE

  @pytest.mark.parametrize("fw", [
    [pcm_fw(b'DENY-188K2-A\x00\x00')],  # a part the race fails on
    [],                                   # unread: nothing to hold against the deny list
  ])
  def test_no_race_without_a_part_it_can_be_trusted_on(self, fw, monkeypatch):
    monkeypatch.setattr("opendbc.car.mazda.values.RACE_DENIED_PCM_PREFIXES", (b'DENY-',))
    params = {RADAR_MODE_PARAM: RADAR_MODE_RACE}
    for alpha_long in (False, True):
      CP = set_up_car(CAR.MAZDA_6, alpha_long=alpha_long, car_fw=self.STZ + fw, params=params)
      assert offer(CP, alpha_long, **params) == LongOffer(alpha_switch=True, on=alpha_long)
      assert CP.openpilotLongitudinalControl == alpha_long
      assert bool(CP.flags & MazdaFlags.RADAR_TEARDOWN) == alpha_long
      assert not CP.safetyConfigs[0].safetyParam & MazdaSafetyFlags.RADAR_RACE

  def test_the_older_bodies_stay_under_alpha(self):
    CP = set_up_car(CAR.MAZDA_CX5, alpha_long=False, car_fw=self.STZ + [pcm_fw(b'PX2H-188K2-E\x00\x00')])
    assert offer(CP, False) == LongOffer(alpha_switch=True, radar_method=True, untested=True)
    assert not CP.openpilotLongitudinalControl

  def test_no_longitudinal_on_a_stock_older_eps(self):
    CP = set_up_car(CAR.MAZDA_3, alpha_long=True, car_fw=eps_fw(b'KJ01-3210X-G-00\x00\x00\x00\x00\x00\x00\x00\x00\x00') + [pcm_fw()])
    assert offer(CP) == LongOffer()
    assert not CP.openpilotLongitudinalControl and not CP.alphaLongitudinalAvailable

  def test_the_offer_reads_from_a_car_set_up_any_way(self):
    # the settings pages hold the last start's CarParams, and a setting may have changed since
    for built_on in ({}, {STOCK_CRUISE_PARAM: True}, {HOLD_PARAM: HOLD_KEPT}):
      CP = set_up_car(alpha_long=True, car_fw=[pcm_fw()], params=built_on)
      assert offer(CP).stock_switch and offer(CP).on
      assert offer(CP, **{STOCK_CRUISE_PARAM: True}) == LongOffer(stock_switch=True)
      assert offer(CP, **{HOLD_PARAM: HOLD_KEPT}).alpha_switch

class TestTeardownFrames:
  def test_takeover_sends_the_radar_replacement_on_both_buses(self, teardown_cc, teardown_cs):
    cc, cs = teardown_cc, teardown_cs
    sends = []
    for _ in range(20):
      sends += owned_step(cc, cs, accel=0.5)
    for bus in (0, 2):
      assert frames(sends, CRZ_INFO, bus) and frames(sends, CRZ_CTRL, bus) and frames(sends, RADAR_STATIC, bus)
    info = parse_frame(CRZ_INFO, frames(sends, CRZ_INFO, 0)[-1])
    assert info["ACC_ACTIVE"] == 1 and info["ACCEL_CMD"] > 0
    assert parse_frame(CRZ_CTRL, frames(sends, CRZ_CTRL, 0)[-1])["CRZ_ACTIVE"] == 1

  def test_crz_info_checksum_is_both_rules(self, teardown_cc, teardown_cs):
    # the packer's rule is the PCM's; on every bit the teardown sets it agrees with the radar's own
    def radar_rule(dat):
      return (0xFF - ((sum(dat[:7]) - (dat[5] & 0x04) - (dat[6] & 0x40)) & 0xFF)) & 0xFF

    pk = packer()
    for long_active, stopping, resume in ((False, False, False), (True, False, False), (True, True, False), (True, False, True)):
      for counter in range(16):
        dat = mazdacan.create_acc_command(pk, 0, counter, -1.0, long_active=long_active, acc_available=True,
                                          stopping=stopping, resume_unlatching=resume)[1]
        assert dat[7] == radar_rule(dat) == mazdacan.crz_info_checksum(dat)

  def test_frames_parse_with_the_parser_s_checks(self, teardown_cc, teardown_cs):
    # the frames another node (and our own tools) read back pass the CRZ_INFO counter and checksum checks
    cc, cs = teardown_cc, teardown_cs
    sends = []
    for _ in range(40):
      sends += owned_step(cc, cs, accel=-0.5)
    cp = CANParser(DBC_NAME, [("CRZ_INFO", 50)], 0)
    for i, dat in enumerate(frames(sends, CRZ_INFO, 0)):
      cp.update([(int(i * 0.02e9), [(CRZ_INFO, dat, 0)])])
    assert cp.can_valid

  def test_no_resume_button_under_the_teardown(self, teardown_cc, teardown_cs):
    # the hold is released in-protocol: RES belongs to stock longitudinal and the race
    sends = []
    for _ in range(20):
      _, s = step(teardown_cc, teardown_cs, resume=True, cruise_engaged=True)
      sends += s
    assert not frames(sends, 0x9d, 0)

  def test_the_dash_lead_holds_through_a_flicker(self, teardown_cc, teardown_cs):
    # LeadIcon: leadVisible shows after 0.5 s and hides after 1 s
    def lead(t, lead_visible):
      sends = []
      for _ in range(int(t / DT_CTRL)):
        sends += step_teardown(teardown_cc, teardown_cs, lead_visible=lead_visible, v_ego=10., standstill=False)
      ctrl = parse_frame(CRZ_CTRL, frames(sends, CRZ_CTRL, 0)[-1])
      return ctrl["RADAR_HAS_LEAD"], ctrl["RADAR_LEAD_RELATIVE_DISTANCE"]

    assert lead(0.4, True) == (0, 0)
    assert lead(0.2, True) == (1, 2)
    assert lead(0.9, False) == (1, 2)
    assert lead(0.2, False) == (0, 0)

  def test_nothing_on_the_wire_before_the_takeover(self, teardown_cc, teardown_cs):
    # radar alive and not yet silenced: no stand-in frames, no openpilot accel
    sends = []
    for _ in range(20):
      sends += step_teardown(teardown_cc, teardown_cs, stock_radar_alive=True, standstill=False, fsc_settled=False)
    assert not frames(sends, CRZ_INFO, 0) and not frames(sends, CRZ_INFO, 2)
