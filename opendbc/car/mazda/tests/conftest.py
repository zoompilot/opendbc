"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Shared builders for the Mazda tests. Everything the controller and carstate read is a real
object here: CarParams from CarInterface.get_params, capnp CarState / CarControl messages,
the port's own CarState class seeded through its public attributes, and CANPacker /
CANParser round trips for the frames on the wire.
"""
import inspect
import os
import re

import pytest

from opendbc.can import CANPacker, CANParser
from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.mazda.carcontroller import CarController
from opendbc.car.mazda.carstate import CarState, CAM_LANEINFO_FRESH_FRAMES, FSC_SETTLE_FRAMES, STOCK_RADAR_ALIVE_FRAMES, \
  STOCK_RADAR_GUARD_FRAMES
from opendbc.car.mazda.interface import CarInterface
from opendbc.car.mazda.values import CAR, CarControllerParams
from opendbc.car.car_helpers import get_car
from opendbc.sunnypilot.car.mazda.long_mode import HOLD_KEPT, HOLD_PARAM, RADAR_MODE_PARAM, RADAR_MODE_RACE, RADAR_MODE_TEARDOWN, apply_long_mode

DBC_NAME = "mazda_2017"

Ecu = structs.CarParams.Ecu

LongCtrlState = structs.CarControl.Actuators.LongControlState
VisualAlert = structs.CarControl.HUDControl.VisualAlert
SendButtonState = structs.IntelligentCruiseButtonManagement.SendButtonState

# addresses the tests read back off the bus
CRZ_BTNS = 0x9d
CRZ_INFO = 0x21b
CRZ_CTRL = 0x21c
CAM_LKAS = 0x243
CAM_LANEINFO = 0x440
# radar teardown
RADAR_STATIC = 0x499
RADAR_UDS = 0x764
SESSION_PROG_DAT = bytes([0x02, 0x10, 0x02, 0, 0, 0, 0, 0])
SESSION_DFLT_DAT = bytes([0x02, 0x10, 0x01, 0, 0, 0, 0, 0])
TESTER_PRESENT_DAT = bytes([0x02, 0x3e, 0x80, 0, 0, 0, 0, 0])

MSG_NAMES = {
  CRZ_BTNS: "CRZ_BTNS",
  CRZ_INFO: "CRZ_INFO",
  CRZ_CTRL: "CRZ_CTRL",
  CAM_LKAS: "CAM_LKAS",
  CAM_LANEINFO: "CAM_LANEINFO",
  0x21f: "CRZ_EVENTS",
}

# V6's freeze (EPS_V6_FREEZE=1): a V6 test that is skipped has shown nothing, so it counts as failed. Which tests are V6's is told by their names

FREEZE = os.environ.get("EPS_V6_FREEZE") == "1"


def fail_a_skipped_v6_test(report) -> None:
  if FREEZE and report.skipped and re.search(r"v6|d11", report.nodeid, re.I):
    why = report.longrepr[2] if isinstance(report.longrepr, tuple) else str(report.longrepr)
    report.outcome, report.longrepr = "failed", f"at the freeze no V6 test may be skipped: {why}"


@pytest.hookimpl(hookwrapper=True)
def pytest_runtest_makereport(item, call):
  fail_a_skipped_v6_test((yield).get_result())


@pytest.hookimpl(hookwrapper=True)
def pytest_make_collect_report(collector):
  fail_a_skipped_v6_test((yield).get_result())


# CarParams and port objects

def car_fw(ecu, address: int, version: bytes) -> structs.CarParams.CarFw:
  fw = structs.CarParams.CarFw()
  fw.ecu = ecu
  fw.address = address
  fw.subAddress = 0
  fw.fwVersion = version
  fw.brand = 'mazda'
  return fw


def eps_fw(version: bytes) -> list[structs.CarParams.CarFw]:
  return [car_fw(Ecu.eps, 0x730, version)]


def radar_fw(version: bytes) -> structs.CarParams.CarFw:
  return car_fw(Ecu.fwdRadar, 0x764, version)


# The test car's engine: a PX2 part, as on the CX-5 2022.
TEST_PCM_FW = b'PX2G-188K2-H\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00'


def pcm_fw(version: bytes = TEST_PCM_FW) -> structs.CarParams.CarFw:
  return car_fw(Ecu.engine, 0x7e0, version)


def car_params(candidate=CAR.MAZDA_CX5_2022, alpha_long=False, car_fw=None, teardown=False) -> structs.CarParams:
  # a test that names no engine gets the race-capable test PCM
  fw = list(car_fw or [])
  if not any(f.ecu == Ecu.engine for f in fw):
    fw.append(pcm_fw())
  CP = CarInterface.get_params(candidate, gen_empty_fingerprint(), fw,
                               alpha_long=alpha_long, is_release=False, docs=False)
  CP.carFw = fw  # as get_car sets it
  # The driver's choice, as setup_interfaces applies it before the interface is built. On the alpha long
  # interface, where the alpha switch and the radar method are both the driver's: the suite's cars are set up
  # by the two of them. set_up_car is the car as its settings alone leave it.
  apply_long_mode(CP, {HOLD_PARAM: HOLD_KEPT, RADAR_MODE_PARAM: RADAR_MODE_TEARDOWN if teardown else RADAR_MODE_RACE})
  return CP


def set_up_car(candidate=CAR.MAZDA_CX5_2022, alpha_long=False, car_fw=None, params=None) -> structs.CarParams:
  """CarParams as card gets them from the alpha switch and the car's settings: get_car itself, on a cached
  fingerprint."""
  cached = structs.CarParams(carVin="JM3KF0000N0000000", carFw=list(car_fw or []))
  with structs.car.CarParams.from_bytes(cached.to_bytes()) as cached_params:
    return get_car(lambda wait_for_one=False: [[]], lambda msgs: None, lambda obd: None, alpha_long, False, cached_params,
                   str(candidate), [dict(params or {})]).CP


def car_params_sp(CP, candidate=CAR.MAZDA_CX5_2022, alpha_long=False, car_fw=None) -> structs.CarParamsSP:
  return CarInterface.get_params_sp(CP, candidate, gen_empty_fingerprint(), car_fw or [],
                                    alpha_long=alpha_long, is_release_sp=False, docs=False)


def cx5_2022_params(alpha_long=False) -> structs.CarParams:
  return car_params(CAR.MAZDA_CX5_2022, alpha_long=alpha_long)


def controller_params(candidate=CAR.MAZDA_CX5_2022, car_fw=None) -> CarControllerParams:
  """CarControllerParams for a real CarParams: the CX-5 2022 tune, a swapped EPS, or stock."""
  return CarControllerParams(car_params(candidate, car_fw=car_fw))


def car_interface(alpha_long=True, candidate=CAR.MAZDA_CX5_2022, car_fw=None, teardown=False) -> CarInterface:
  CP = car_params(candidate, alpha_long=alpha_long, car_fw=car_fw, teardown=teardown)
  CP_SP = car_params_sp(CP, candidate, alpha_long=alpha_long, car_fw=car_fw)
  return CarInterface(CP, CP_SP)


def car_controller(alpha_long=True, candidate=CAR.MAZDA_CX5_2022, teardown=False) -> CarController:
  CP = car_params(candidate, alpha_long=alpha_long, teardown=teardown)
  CP_SP = car_params_sp(CP, candidate, alpha_long=alpha_long)
  assert CP.openpilotLongitudinalControl == alpha_long
  return CarController({Bus.pt: DBC_NAME}, CP, CP_SP)


# capnp messages

def car_state(standstill=False, gas=False, brake_pressed=False, v_ego=0., driver_torque=0.,
              steering_pressed=False, available=True, cruise_engaged=False, can_valid=True) -> structs.CarState:
  """structs.CarState with the fields the controller reads off CS.out."""
  ret = structs.CarState()
  ret.canValid = can_valid
  ret.standstill = standstill
  ret.gasPressed = gas
  ret.brakePressed = brake_pressed
  ret.vEgoRaw = v_ego
  ret.vEgo = v_ego
  ret.steeringTorque = driver_torque
  ret.steeringPressed = steering_pressed
  ret.cruiseState.available = available
  ret.cruiseState.enabled = cruise_engaged
  return ret


def car_control(enabled=None, long_active=True, lat_active=False, accel=0.5, torque=0.,
                long_state=LongCtrlState.pid, cancel=False, resume=False, lead_visible=True, gap=2,
                visual_alert=VisualAlert.none):
  """structs.CarControl reader, as card hands it to the controller. openpilot is enabled
  whenever it is longitudinally active; a gas override is the case where it stays enabled
  with longActive low."""
  cc = structs.CarControl()
  cc.enabled = long_active if enabled is None else enabled
  cc.longActive = long_active
  cc.latActive = lat_active
  cc.actuators.accel = accel
  cc.actuators.torque = torque
  cc.actuators.longControlState = long_state
  cc.cruiseControl.cancel = cancel
  cc.cruiseControl.resume = resume
  cc.cruiseControl.override = cc.enabled and not cc.longActive  # as controlsd sets it under openpilot long
  cc.hudControl.leadVisible = lead_visible
  cc.hudControl.leadDistanceBars = gap
  cc.hudControl.visualAlert = visual_alert
  return cc.as_reader()


def car_control_sp(handback=False, lead_d_rel=12.0, lead_v_rel=0.0, send_button=SendButtonState.none,
                    mads_active=False, plan_accel=0., read_needed=False, read_measure=False, race_off=False) -> structs.CarControlSP:
  cc_sp = structs.CarControlSP()
  cc_sp.stockEcuHandBack = handback
  cc_sp.raceReadNeeded = read_needed
  cc_sp.raceReadMeasure = read_measure or read_needed  # as card sets them
  cc_sp.raceOff = race_off
  cc_sp.leadOne.dRel = lead_d_rel
  cc_sp.leadOne.vRel = lead_v_rel
  cc_sp.intelligentCruiseButtonManagement.sendButton = send_button
  cc_sp.mads.active = mads_active
  cc_sp.zoompilot.planAccel = plan_accel
  return cc_sp


# CarState seeded without a bus

def set_car_state(cs: CarState, out=None, *, friction_braking=False,
                  radar_acc_active=True, radar_accel=0., radar_hold=False, body_hold=False,
                  lkas_blocked=False, lkas_effective=0, steer_startup_hold=False, lkas_allowed_speed=True, hud_fitted=True, lkas_rejected=0,
                  crz_btns_counter=0,
                  cancel_button=0, accel_button=0, decel_button=0,
                  tja_button=0, mrcc_button=0,
                  mrcc_armed_raw=False, cruise_available=None, cruise_enabled=None,
                  cam_laneinfo_raw=None, cam_laneinfo_live=False,
                  **out_kwargs) -> CarState:
  """Put the controller-facing state of a real CarState where a test wants it.

  Every keyword is reset to its default on each call, so a test that drives frame by frame
  gets the same semantics as a fresh state each frame. The radar fields are the live radar's
  CRZ_INFO under the radar race: controlling, at 0 m/s2, not holding by default.
  The filtered cruise fields mirror cruiseState unless a test overrides them explicitly,
  which is how a brake-dropout (raw low, filtered held) is staged.
  """
  cs.out = out if out is not None else car_state(**out_kwargs)
  cs.eps_speed = cs.out.vEgoRaw
  cs.friction_braking = friction_braking
  cs.cruise_enabled = cs.out.cruiseState.enabled if cruise_enabled is None else cruise_enabled
  cs.cruise_available = cs.out.cruiseState.available if cruise_available is None else cruise_available
  cs.radar_acc_active = radar_acc_active
  cs.radar_accel = radar_accel
  cs.radar_hold = radar_hold
  cs.body_hold = body_hold
  cs.lkas_blocked = lkas_blocked
  cs.lkas_effective = lkas_effective
  cs.steer_startup_hold = steer_startup_hold
  cs.lkas_allowed_speed = lkas_allowed_speed
  cs.hud_fitted = hud_fitted
  cs.lkas_rejected = lkas_rejected
  cs.crz_btns_counter = crz_btns_counter
  cs.cancel_button = cancel_button
  cs.accel_button = accel_button
  cs.decel_button = decel_button
  cs.tja_button = tja_button
  cs.mrcc_button = mrcc_button
  cs.mrcc_armed_raw = mrcc_armed_raw
  cs.cam_laneinfo_raw = cam_laneinfo_raw
  cs.cam_laneinfo_stale_frames = 0 if cam_laneinfo_live else CAM_LANEINFO_FRESH_FRAMES
  return cs


def mazda_car_state(CP, CP_SP, **kwargs) -> CarState:
  """The port's own CarState, with the camera pass-through dicts a real parser hands it."""
  cs = CarState(CP, CP_SP)
  parsers = CarState.get_can_parsers(CP, CP_SP)
  cs.cam_lkas = parsers[Bus.cam].vl["CAM_LKAS"]
  cs.cam_laneinfo = parsers[Bus.cam].vl["CAM_LANEINFO"]
  return set_car_state(cs, **kwargs)


def set_teardown_state(cs: CarState, out=None, *, stock_radar_alive=False, stock_radar_gone=None, fsc_settled=True,
                       radar_was_silenced=False, radar_session_refused=False, radar_bus_healthy=True, hbc_request=False,
                       **kwargs) -> CarState:
  """set_car_state plus the radar teardown's fields. The stock-radar and FSC properties are derived from
  their frame counters, so those are what get seeded: a silent radar reads as gone (guard-long silence)
  unless a test is about the gap between the two windows."""
  set_car_state(cs, out, **kwargs)
  cs.stock_radar_seen = True
  cs.radar_bus_healthy = radar_bus_healthy
  if stock_radar_gone is None:
    stock_radar_gone = not stock_radar_alive
  if stock_radar_alive:
    cs.stock_radar_silent_frames = 0
  elif stock_radar_gone:
    cs.stock_radar_silent_frames = STOCK_RADAR_GUARD_FRAMES
  else:
    cs.stock_radar_silent_frames = STOCK_RADAR_ALIVE_FRAMES
  cs.fsc_settled_frames = FSC_SETTLE_FRAMES if fsc_settled else 0
  cs.radar_was_silenced = radar_was_silenced
  cs.radar_session_refused = radar_session_refused
  cs.hbc_request = hbc_request
  return cs


_CC_KEYS = set(inspect.signature(car_control).parameters)
_CC_SP_KEYS = set(inspect.signature(car_control_sp).parameters)
_OUT_KEYS = set(inspect.signature(car_state).parameters)
_CS_KEYS = (set(inspect.signature(set_car_state).parameters) | set(inspect.signature(set_teardown_state).parameters)) - \
  {"cs", "out", "out_kwargs", "kwargs"}


def split_inputs(kwargs):
  """Route one flat keyword set to car_control, car_control_sp and set_car_state."""
  cc_kw, cc_sp_kw, cs_kw = {}, {}, {}
  for k, v in kwargs.items():
    if k in _CC_KEYS:
      cc_kw[k] = v
    elif k in _CC_SP_KEYS:
      cc_sp_kw[k] = v
    elif k in _CS_KEYS or k in _OUT_KEYS:
      cs_kw[k] = v
    else:
      raise TypeError(f"unknown input {k!r}")
  return cc_kw, cc_sp_kw, cs_kw


def step(cc: CarController, cs: CarState, **kwargs):
  """One full CarController.update() frame. Returns (actuators, can_sends)."""
  cc_kw, cc_sp_kw, cs_kw = split_inputs(kwargs)
  set_car_state(cs, **cs_kw)
  return cc.update(car_control(**cc_kw), car_control_sp(**cc_sp_kw), cs, 0)


def step_teardown(cc: CarController, cs: CarState, **kwargs):
  """One radar-teardown update_teardown() frame, advancing the controller's frame counter."""
  cc_kw, cc_sp_kw, cs_kw = split_inputs(kwargs)
  set_teardown_state(cs, **cs_kw)
  sends = cc.update_teardown(car_control(**cc_kw), car_control_sp(**cc_sp_kw), cs)
  cc.frame += 1
  return sends


def step_long(cc: CarController, cs: CarState, **kwargs):
  """One update_longitudinal() frame, advancing the controller's frame counter."""
  cc_kw, cc_sp_kw, cs_kw = split_inputs(kwargs)
  set_car_state(cs, **cs_kw)
  sends = cc.update_longitudinal(car_control(**cc_kw), car_control_sp(**cc_sp_kw), cs)
  cc.frame += 1
  return sends


# Wire frames

def packer() -> CANPacker:
  return CANPacker(DBC_NAME)


def parse_frame(addr, dat, bus=0) -> dict:
  """The DBC's view of one frame, so a test can assert on signal values."""
  msg = MSG_NAMES[addr]
  cp = CANParser(DBC_NAME, [(msg, float("nan"))], bus)
  cp.update([(0, [(addr, dat, bus)])])
  return dict(cp.vl[msg])


def frames(sends, addr, bus=0) -> list[bytes]:
  return [d for a, d, b in sends if a == addr and b == bus]


def frame(sends, addr, bus=0) -> bytes | None:
  return next(iter(frames(sends, addr, bus)), None)


def addrs(sends) -> list[int]:
  return [a for a, _, _ in sends]


def hands_code(dat) -> tuple[int, int, int]:
  """(HANDS_WARN_3_BITS, HANDS_ON_STEER_WARN, HANDS_ON_STEER_WARN_2) from a CAM_LANEINFO frame."""
  v = parse_frame(CAM_LANEINFO, dat)
  return int(v["HANDS_WARN_3_BITS"]), int(v["HANDS_ON_STEER_WARN"]), int(v["HANDS_ON_STEER_WARN_2"])


def accel_cmd_raw(sends, bus=0) -> int | None:
  """ACCEL_CMD of the race request on the bus, in raw 1/1024 m/s2 counts."""
  dat = frame(sends, CRZ_INFO, bus)
  return None if dat is None else round(parse_frame(CRZ_INFO, dat)["ACCEL_CMD"] * 1024)


# fixtures

@pytest.fixture(name="packer")
def packer_fixture() -> CANPacker:
  return packer()


@pytest.fixture
def cc() -> CarController:
  """An alpha-long CX-5 2022 controller."""
  return car_controller(alpha_long=True)


@pytest.fixture
def teardown_cc() -> CarController:
  """An alpha-long CX-5 2022 controller on the radar teardown."""
  return car_controller(alpha_long=True, teardown=True)


@pytest.fixture
def teardown_cs(teardown_cc) -> CarState:
  return mazda_car_state(teardown_cc.CP, teardown_cc.CP_SP)


@pytest.fixture
def stock_cc() -> CarController:
  """A CX-5 2022 controller with the stock MRCC still in charge of longitudinal."""
  return car_controller(alpha_long=False)


@pytest.fixture
def cs(cc) -> CarState:
  return mazda_car_state(cc.CP, cc.CP_SP)


@pytest.fixture
def stock_cs(stock_cc) -> CarState:
  return mazda_car_state(stock_cc.CP, stock_cc.CP_SP)
