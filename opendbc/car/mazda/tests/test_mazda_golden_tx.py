"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Golden transmit capture for the Mazda CarController.

One fixed scripted drive through the real CarController.update(): boot, MRCC armed idle, an
engaged steer ramp against driver torque, the highway rail, a stop the radar holds and the RES
press that releases it, a gas override, the start-up hold, a cancel, ICBM taps and a radar that
stops controlling mid-engagement.
Every tx frame (address, bus, bytes) and the reported actuator outputs are hashed per control
frame and compared against the checked-in fixture. Any change to what goes on the wire, in
any of those states, fails here with the phase and the frame that moved.

That scenario seeds CarState attributes directly. The full-stack scenarios below feed synthetic
CAN through CarInterface.update and apply, and every frame through the panda's safety model, so
carstate, the interface and mazda.h are pinned too, on each configuration the port treats
differently: alpha long, stock long, the legacy-firmware EPS, the G46L radar, the TJA button
with the MADS white wheel. Under alpha long the panda's race slot runs too (safety_race_build on
the frame after each radar CRZ_INFO), and the simulated PCM takes frames by the counter rule the
race relies on: a repeated counter is dropped.

Regenerate the fixtures only for a deliberate behavior change:

  python opendbc/car/mazda/tests/test_mazda_golden_tx.py --update [--dump PATH]
"""
import functools
import hashlib
import json
import os
import sys

import pytest

from opendbc.can import CANPacker
from opendbc.car import DT_CTRL
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.mazda.tests.eps_sim import EpsModel
from opendbc.car.mazda.interface import CarInterface
from opendbc.car.mazda.mazdacan import crz_info_accel
from opendbc.car.mazda.tests.conftest import (DBC_NAME, LongCtrlState, SendButtonState, VisualAlert, car_control, car_control_sp, car_controller, car_params,
                                              car_params_sp, eps_fw, mazda_car_state, radar_fw, set_car_state, split_inputs)
from opendbc.car.mazda.values import CAR, G46L_RADAR_FW
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.sunnypilot.car.mazda.values import MazdaFlagsSP, MazdaSafetyFlagsSP

FIXTURE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "mazda_golden_tx.json")
STACK_FIXTURE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "mazda_golden_stack.json")
HASH_CHARS = 12
STACK_HASH_CHARS = 10

# the driver-torque run from route 00000148 seg 10, the one that put every frame over the panda's ceiling
FIGHTING_DRIVER = [-25, -25, -25, -27, -28, -29, -30, -28, -26, -26, -29, -29, -31, -31, -31]


def _phase(name, n, base, per_frame=None):
  return name, n, base, per_frame


def _driver_fight(i, _):
  if i < 100:
    dt = 0.
  elif i < 120:
    dt = -20.
  elif i < 120 + len(FIGHTING_DRIVER):
    dt = FIGHTING_DRIVER[i - 120]
  else:
    dt = 0.
  return {"torque": min(i, 100) / 100, "driver_torque": dt, "steering_pressed": dt != 0.,
          "visual_alert": VisualAlert.steerRequired if 150 <= i < 200 else VisualAlert.none}


def _highway(i, _):
  return {"torque": 1.0 if i < 50 else -0.8, "driver_torque": 0. if i < 50 else 10.}


def _approach(i, _):
  return {"v_ego": max(5.0 - i * 0.05, 0.)}


def _drive_off(i, _):
  return {"v_ego": min(i * 0.03, 3.0)}


def _startup_hold(i, _):
  return {"steer_startup_hold": i < 20}


def _cancel(i, _):
  return {"brake_pressed": i < 30}


DISENGAGED = dict(enabled=False, long_active=False, lat_active=False, accel=0., long_state=LongCtrlState.off,
                  lead_visible=False, lead_d_rel=0., gap=0)
BOOT = dict(DISENGAGED, available=False, standstill=True, brake_pressed=True, radar_acc_active=False)
ENGAGED = dict(enabled=True, long_active=True, lat_active=True, long_state=LongCtrlState.pid,
               available=True, cruise_engaged=True, gap=2, radar_acc_active=True)
LEAD_30 = dict(lead_visible=True, lead_d_rel=30.0, lead_v_rel=-1.0)
LEAD_4 = dict(lead_visible=True, lead_d_rel=4.0, lead_v_rel=0.0)
NO_LEAD = dict(lead_visible=False, lead_d_rel=0.0, lead_v_rel=0.0)
HOLD = dict(ENGAGED, **LEAD_4, standstill=True, radar_hold=True, radar_accel=-1.0)

SCENARIO = [
  _phase("boot", 100, BOOT),
  _phase("armed_idle", 100, dict(BOOT, available=True),
         lambda i, _: {"brake_pressed": i < 50}),
  _phase("engage_steer_ramp", 220, dict(ENGAGED, **LEAD_30, v_ego=10.0, accel=1.0, radar_accel=0.3), _driver_fight),
  _phase("highway_rail", 190, dict(ENGAGED, **NO_LEAD, v_ego=20.0, accel=0.2), _highway),
  _phase("approach_stop", 100, dict(ENGAGED, lead_visible=True, lead_d_rel=6.0, lead_v_rel=-1.0,
                                     long_state=LongCtrlState.stopping, accel=-1.5, torque=0.1), _approach),
  _phase("radar_holds", 150, dict(HOLD, long_state=LongCtrlState.stopping, accel=-1.0, torque=0.1)),
  _phase("resume_press", 60, dict(HOLD, accel=1.0, resume=True, torque=0.1)),
  _phase("drive_off", 100, dict(ENGAGED, **LEAD_4, accel=0.6, torque=0.1), _drive_off),
  _phase("gas_override", 60, dict(ENGAGED, **LEAD_30, long_active=False, long_state=LongCtrlState.off, accel=0., gas=True,
                                   plan_accel=0.4, v_ego=5.0, torque=0.2, radar_accel=0.2)),
  _phase("steer_startup_hold", 40, dict(ENGAGED, **LEAD_30, accel=0.3, v_ego=3.0, torque=0.8), _startup_hold),
  _phase("radar_stops_controlling", 60, dict(ENGAGED, **LEAD_30, accel=0.3, v_ego=8.0, radar_acc_active=False)),
  _phase("cancel", 60, dict(DISENGAGED, available=True, cruise_engaged=True, cancel=True, v_ego=5.0), _cancel),
  _phase("icbm_taps", 40, dict(ENGAGED, **LEAD_30, accel=0.3, v_ego=15.0, send_button=SendButtonState.increase)),
]


def run_scenario():
  """Drive a fresh alpha-long controller through SCENARIO. Yields one record per control frame."""
  cc = car_controller(alpha_long=True)
  cs = mazda_car_state(cc.CP, cc.CP_SP)
  frame = 0
  for name, n, base, per_frame in SCENARIO:
    for i in range(n):
      kwargs = dict(base)
      if per_frame is not None:
        kwargs.update(per_frame(i, cc))
      cc_kw, cc_sp_kw, cs_kw = split_inputs(kwargs)
      set_car_state(cs, **cs_kw)
      actuators, sends = cc.update(car_control(**cc_kw), car_control_sp(**cc_sp_kw), cs, int(frame * DT_CTRL * 1e9))
      yield {
        "frame": frame,
        "phase": name,
        "tx": [[addr, bus, dat.hex()] for addr, dat, bus in sends],
        "torque_can": int(actuators.torqueOutputCan),
        "accel": round(float(actuators.accel), 4),
      }
      frame += 1


RECORD_KEYS = ("tx", "torque_can", "accel")
STACK_RECORD_KEYS = ("tx", "fwd", "race", "cs", "torque_can", "accel")


def frame_hash(rec, keys=RECORD_KEYS, chars=HASH_CHARS) -> str:
  payload = json.dumps([rec[k] for k in keys], separators=(",", ":"))
  return hashlib.sha256(payload.encode()).hexdigest()[:chars]


def build_fixture(records, keys=RECORD_KEYS, chars=HASH_CHARS):
  phases = []
  keyframes = {}
  for rec in records:
    if not phases or phases[-1]["name"] != rec["phase"]:
      phases.append({"name": rec["phase"], "start": rec["frame"]})
      keyframes[str(rec["frame"])] = {k: rec[k] for k in keys}
  return {
    "frames": len(records),
    "phases": phases,
    "hashes": [frame_hash(r, keys, chars) for r in records],
    "keyframes": keyframes,
  }


def load_fixture(path=FIXTURE):
  with open(path) as f:
    return json.load(f)


def test_scenario_shape():
  fixture = load_fixture()
  assert [p["name"] for p in fixture["phases"]] == [name for name, *_ in SCENARIO]
  assert fixture["frames"] == sum(n for _, n, *_ in SCENARIO) == len(fixture["hashes"])


def test_golden_tx_matches():
  fixture = load_fixture()
  records = list(run_scenario())
  assert len(records) == fixture["frames"]
  for rec, expected in zip(records, fixture["hashes"], strict=True):
    if frame_hash(rec) != expected:
      key = fixture["keyframes"].get(str(rec["frame"]))
      golden = f"\ngolden keyframe: {json.dumps(key)}" if key else ""
      now = f"now: tx={rec['tx']} torque_can={rec['torque_can']} accel={rec['accel']}"
      raise AssertionError(f"tx diverged at frame {rec['frame']} ({rec['phase']}):\n{now}{golden}")


def test_keyframes_match_byte_for_byte():
  # the first frame of every phase is stored in full, so a divergence there reads as a diff
  fixture = load_fixture()
  by_frame = {r["frame"]: r for r in run_scenario()}
  for frame, key in fixture["keyframes"].items():
    rec = by_frame[int(frame)]
    assert rec["tx"] == key["tx"], f"frame {frame} ({rec['phase']})"
    assert rec["torque_can"] == key["torque_can"], f"frame {frame} ({rec['phase']})"
    assert rec["accel"] == key["accel"], f"frame {frame} ({rec['phase']})"


def test_scenario_reaches_every_state():
  # the scenario is only a regression net if it actually visits the states it names
  by_phase = {}
  for rec in run_scenario():
    by_phase.setdefault(rec["phase"], []).append(rec)

  def tx_addrs(phase):
    return {addr for r in by_phase[phase] for addr, _, _ in r["tx"]}

  assert tx_addrs("boot") == {0x243, 0x440}
  assert 0x21b not in tx_addrs("armed_idle")
  # the race request only, at 50 Hz on the main bus: no CRZ_CTRL, tracks or UDS ever
  assert all(addr not in (0x21c, 0x499, 0x361, 0x764) for r in by_phase.values() for rec in r for addr, _, _ in rec["tx"])
  assert all(bus == 0 for r in by_phase.values() for rec in r for addr, bus, _ in rec["tx"] if addr == 0x21b)
  assert sum(addr == 0x21b for r in by_phase["highway_rail"] for addr, _, _ in r["tx"]) == 95
  # 10 m/s (36 km/h): climbing at the EPS's own slew (9.33 delivered counts a frame at the map's
  # 1.41 gain) to the request that reaches its 1045-count delivered ceiling
  ramp = [r["torque_can"] for r in by_phase["engage_steer_ramp"]]
  assert ramp[1:4] == [7, 14, 21]
  assert max(ramp) == 1065
  # the 10 m/s command winds down at STEER_DELTA_DOWN a frame, settles on the request that reaches
  # the 622-count highway ceiling, then walks to the opposite one
  assert by_phase["highway_rail"][49]["torque_can"] == 668
  assert min(r["torque_can"] for r in by_phase["highway_rail"]) == -668
  # the radar holds the stop: its command is ours, then RES releases it
  assert {r["accel"] for r in by_phase["radar_holds"]} == {-1.0}
  assert 0x9d in tx_addrs("resume_press")
  # through a gas override the request stays in, on the plan's accel, as stock MRCC's does
  assert by_phase["gas_override"][-1]["accel"] == 0.4
  assert 0x21b in tx_addrs("gas_override") and 0x21b not in tx_addrs("radar_stops_controlling")
  assert by_phase["steer_startup_hold"][0]["torque_can"] == 0
  assert 0x9d in tx_addrs("cancel")
  assert 0x9d in tx_addrs("icbm_taps")


# Full stack: synthetic CAN through CarInterface and the panda

P, D = 1, 4  # GEAR
IDLE_LANEINFO = bytes.fromhex("4201000000001040")  # a settled camera, the white wheel's canonical base
BOOT_LANEINFO = bytes.fromhex("4241000000001040")  # NO_ERR_BIT: the camera still booting
HBC_LANEINFO = bytes.fromhex("4221000000001040")   # BIT2: auto high beam armed
SWAPPED_EPS_FW = b'KSD5-3210X-C-00' + b'\x00' * 9
G46L_FW = sorted(G46L_RADAR_FW)[0].ljust(24, b'\x00')

# what the car sends, with each message's period in 100 Hz frames
PT_PERIODS = {"ENGINE_DATA": 1, "PEDALS": 1, "STEER_TORQUE": 1, "WHEEL_SPEEDS": 2, "STEER": 2, "STEER_RATE": 2,
              "CRZ_EVENTS": 2, "GEAR": 5, "EPB": 5, "BLINK_INFO": 10, "BSM": 10, "SEATBELT": 10, "DOORS": 10, "CRZ_BTNS": 10,
              "CLUSTER_DISPLAY": 10}
RADAR_PERIODS = {"CRZ_CTRL": 2, "CRZ_INFO": 2}
CAM_PERIODS = {"CAM_LKAS": 2, "CAM_EMPTY": 10, "CAM_PEDESTRIAN": 10, "CAM_SETTINGS": 20, "CAM_TRAFFIC_SIGNS": 20}
CAM_LANEINFO_PERIOD = 50

IDLE_BUTTONS = {"CAN_OFF_INV": 1, "SET_P_INV": 1, "RES_INV": 1, "SET_M_INV": 1, "DISTANCE_LESS_INV": 1,
                "DISTANCE_MORE_INV": 1, "MODE_X_INV": 1, "MODE_Y_INV": 1, "BIT1": 1, "BIT2": 1, "BIT3": 1}
BUTTONS = {None: {}, "main": {"MODE_Y": 1, "MODE_Y_INV": 0}, "set": {"SET_M": 1, "SET_M_INV": 0},
           "set_plus": {"SET_P": 1, "SET_P_INV": 0}, "tja": {"TJA_BUTTON": 1}, "mrcc": {"BIT1": 0, "BIT1_INV": 1}}


class SimCar:
  """The car's side of the bus: what carstate parses, at the car's own rates, and the closed loops
  the port relies on. The EPS applies the torque the panda let through as its firmware does
  (eps_model.EpsModel), the radar holds a stop until a RES press and the body disarms MRCC on a
  master press. The PCM takes CRZ_INFO by the counter rule the race relies on: a frame repeating
  the last accepted counter is dropped, any other is taken, and CRZ_EVENTS echoes what it took."""

  def __init__(self):
    self.packer = CANPacker(DBC_NAME)
    self.state = dict(v=0., gear=P, brake=True, gas=0, driver_torque=0, armed=False, active=False, crz_speed=0., button=None,
                      laneinfo=IDLE_LANEINFO, lkas_block=False, lkas_track=False, lane_keep=True, hold=False, speed_sign=0,
                      radar_accel=0., radar_hold=False, radar_resume=False)
    self.frame = 0
    self.eps_request = 0
    self.eps = EpsModel()
    self.eps_effective = 0.
    self.btn_counter = 0
    self.disarm_at: int | None = None
    self.release_at: int | None = None
    self.res = self.packer.dbc.name_to_msg["CRZ_BTNS"].sigs["RES"]
    # the PCM's last accepted CRZ_INFO: counter and accel
    self.pcm_ctr: int | None = None
    self.pcm_accel = 0.
    # the panda's race slot: the held request and the radar frame that armed it
    self.race_op: tuple[int, bytes] | None = None
    self.race_live = False
    self.race_stock: tuple[int, bytes] | None = None

  def pcm_take(self, dat):
    ctr = dat[6] & 0x0f
    if ctr != self.pcm_ctr:
      self.pcm_ctr, self.pcm_accel = ctr, crz_info_accel(dat)

  def can(self):
    s, f = self.state, self.frame
    kph = s["v"] * CV.MS_TO_KPH
    hold = s["active"] and s["radar_hold"]
    signals = {
      "ENGINE_DATA": {"SPEED": kph, "PEDAL_GAS": s["gas"]},
      "PEDALS": {"ACC_OFF": s["armed"], "ACC_ACTIVE": s["active"], "BRAKE_ON": s["brake"], "STANDSTILL": kph <= 0.1},
      "STEER_TORQUE": {"STEER_TORQUE_SENSOR": s["driver_torque"]},
      "WHEEL_SPEEDS": {w: kph for w in ("FL", "FR", "RL", "RR")},
      "STEER": {"STEER_ANGLE": 0.},
      "STEER_RATE": {"LKAS_REQUEST": self.eps_request, "LKAS_EFFECTIVE": 0 if s["lkas_block"] else self.eps_effective,
                     "LKAS_BLOCK": s["lkas_block"], "LKAS_TRACK_STATE": s["lkas_track"]},
      "CRZ_EVENTS": {"CRZ_SPEED": s["crz_speed"], "ACCEL_CMD_ECHO": self.pcm_accel},
      "GEAR": {"GEAR": s["gear"]},
      "EPB": {"HOLD_STATE": 3 if s["hold"] else 2},
      "BLINK_INFO": {}, "BSM": {}, "DOORS": {},
      "CLUSTER_DISPLAY": {"HUD_TYPE": 2},
      "SEATBELT": {"DRIVER_SEATBELT": 1},
      "CRZ_BTNS": {"CTR": self.btn_counter, **IDLE_BUTTONS, **BUTTONS[s["button"]]},
      "CRZ_CTRL": {"CRZ_AVAILABLE": s["armed"] or s["active"], "CRZ_ACTIVE": s["active"]},
      # the CX-5 radar's idle fields (byte 0 0x01, the second accel field at 0.0): a frame without them is an
      # emergency to the panda's race (mazda.h, mazda_radar_frame_acc_only)
      "CRZ_INFO": {"COUNTER": f // 2 % 16, "ACC_ACTIVE": s["active"], "ACCEL_CMD": -1.0 if hold else s["radar_accel"],
                   "STOPPING": hold, "STOPPING_2": hold, "RESUME_UNLATCHING": s["active"] and s["radar_resume"],
                   "ERROR_STATUS": 1, "STATIC_1": 0x7FF},
      "CAM_LKAS": {"CTR": f // 2 % 16, "BIT_1": 1},
      "CAM_EMPTY": {"STATUS": 0x7f}, "CAM_PEDESTRIAN": {},
      "CAM_SETTINGS": {"LKAS_INERVENTION_ON1": s["lane_keep"]},
      "CAM_TRAFFIC_SIGNS": {"SPEED_SIGN": s["speed_sign"], "SPEED_SIGN_UNIT": 2 if s["speed_sign"] else 0},
    }
    periods = [(PT_PERIODS, 0), (RADAR_PERIODS, 0), (CAM_PERIODS, 2)]
    msgs = [self.packer.make_can_msg(name, bus, signals[name]) for table, bus in periods for name, period in table.items() if f % period == 0]
    if f % PT_PERIODS["CRZ_BTNS"] == 0:
      self.btn_counter = (self.btn_counter + 1) % 16
    if f % CAM_LANEINFO_PERIOD == 0:
      msgs.append((0x440, s["laneinfo"], 2))
    for addr, dat, bus in msgs:
      if addr == 0x21b and bus == 0:
        self.pcm_take(dat)
        self.race_stock = (f, dat)
    return msgs

  def race(self, safety) -> list:
    """The panda's race slot (board/drivers/race.h): 4 ms after the radar's CRZ_INFO (the next
    10 ms frame here), safety_race_build makes the frame from the held request and its age. A
    request 60 ms old or more only extends an unbroken race (the hand-back). The frame reaches the
    PCM and comes back to openpilot as its TX echo (src 128)."""
    if self.race_stock is None or self.race_op is None or self.race_stock[0] != self.frame - 1:
      return []
    age_us = (self.frame - self.race_op[0]) * 10000
    if age_us >= 60000 and not self.race_live:
      return []
    out = libsafety_py.ffi.new('CANPacket_t *')
    stock = libsafety_py.make_CANPacket(0x21b, 0, self.race_stock[1])
    op = libsafety_py.make_CANPacket(0x21b, 0, self.race_op[1])
    self.race_live = bool(safety.safety_race_build(stock, op, age_us, out))
    if not self.race_live:
      return []
    dat = bytes(out[0].data[0:8])
    self.pcm_take(dat)
    return [(0x21b, dat, 128)]

  def react(self, sends, allowed):
    self.frame += 1
    self.eps_request = 0  # the panda forwards the camera's zero instead of a refused frame
    for (addr, dat, bus), ok in zip(sends, allowed, strict=True):
      if not ok or bus != 0:
        continue
      if addr == 0x243:
        self.eps_request = (((dat[0] & 0x0f) << 8) | dat[1]) - 2048
      elif addr == 0x21b:
        self.race_op = (self.frame - 1, dat)  # the panda holds it for the slot
      elif addr == 0x9d and dat[:3] == b"\x00\x81\xfe" and self.disarm_at is None:
        self.disarm_at = self.frame + 8
      elif addr == 0x9d and self.res.get_raw_value(dat) and self.state["radar_hold"] and self.release_at is None:
        self.release_at = self.frame + 4
    self.eps_effective = self.eps.step(self.eps_request, self.state["v"] * CV.MS_TO_KPH, not self.state["lkas_block"], DT_CTRL)
    if self.disarm_at == self.frame:
      self.state["armed"], self.disarm_at = False, None
    if self.release_at == self.frame:
      self.state["radar_hold"], self.release_at = False, None


def stack_interface(candidate, alpha_long=False, car_fw=None, tja_button=False) -> CarInterface:
  CP = car_params(candidate, alpha_long=alpha_long, car_fw=car_fw)
  CP_SP = car_params_sp(CP, candidate, alpha_long=alpha_long, car_fw=car_fw)
  if tja_button:
    CP_SP.flags |= MazdaFlagsSP.TJA_BUTTON
    CP_SP.safetyParam |= MazdaSafetyFlagsSP.TJA_BUTTON
  return CarInterface(CP, CP_SP)


def carstate_record(ci, cs, cs_sp, safety) -> dict:
  """What card publishes from carstate and the controller, and the panda's view of the same frame."""
  c = cs.cruiseState
  return {
    "vEgoRaw": round(cs.vEgoRaw, 4), "standstill": cs.standstill, "gear": str(cs.gearShifter), "brake": cs.brakePressed,
    "gas": cs.gasPressed, "steeringPressed": cs.steeringPressed, "steeringTorque": round(cs.steeringTorque, 2),
    "available": c.available, "enabled": c.enabled, "speed": round(c.speed, 4), "speedCluster": round(c.speedCluster, 4),
    "cruiseStandstill": c.standstill, "accFaulted": cs.accFaulted, "invalidLkasSetting": cs.invalidLkasSetting,
    "lowSpeedAlert": cs.lowSpeedAlert, "steerFaultTemporary": cs.steerFaultTemporary,
    "steerFaultPermanent": cs.steerFaultPermanent, "stockFcw": cs.stockFcw, "canValid": cs.canValid,
    "canTimeout": cs.canTimeout, "buttonEnable": cs.buttonEnable,
    "buttons": [[str(b.type), b.pressed] for b in cs.buttonEvents], "speedLimit": round(cs_sp.speedLimit, 4),
    "radarHold": ci.CS.radar_hold, "raceLost": sum(ci.CS.race_radar_taken) + ci.CS.race_stale_frames,
    "distanceFarther": int(ci.CS.distance_more_button), "lkasArming": ci.CS.lkas_arming,
    "pandaControls": safety.get_controls_allowed(), "pandaLateral": safety.get_controls_allowed_lateral(),
    "pandaMain": safety.get_acc_main_on(),
  }


STACK_CC = dict(enabled=False, long_active=False, lat_active=False, accel=0., long_state=LongCtrlState.off, lead_visible=False, gap=2)


def run_stack(ci, phases, mads=False):
  """One configuration: per control frame, the car's frames reach the panda and carstate, the controller
  answers, and the panda judges every frame it sends. Its refusals come back on src 192 as on the car."""
  sim = SimCar()
  safety = libsafety_py.libsafety
  safety.set_current_safety_param_sp(ci.CP_SP.safetyParam)
  cfg = ci.CP.safetyConfigs[0]
  assert safety.set_safety_hooks(cfg.safetyModel.raw, cfg.safetyParam) == 0
  safety.init_tests()
  safety.set_mads_params(mads, False, False)
  loopback: list = []
  try:
    for name, n, base, per_frame in phases:
      sim.state.update({k: v for k, v in base.items() if k in sim.state})
      for i in range(n):
        kwargs = dict(STACK_CC, **{k: v for k, v in base.items() if k not in sim.state})
        for k, v in (per_frame(i, sim) if per_frame is not None else {}).items():
          if k in sim.state:
            sim.state[k] = v
          else:
            kwargs[k] = v
        cc_kw, cc_sp_kw, cs_kw = split_inputs(kwargs)
        assert not cs_kw, f"not a car or CarControl input: {cs_kw}"
        t = int(sim.frame * DT_CTRL * 1e9)

        safety.set_timer(sim.frame * 10_000)
        msgs = sim.can()
        fwd = []
        for addr, dat, bus in msgs:
          safety.safety_rx_hook(libsafety_py.make_CANPacket(addr, bus, dat))
          if bus == 2 and addr in (0x243, 0x440):
            fwd.append([addr, safety.safety_fwd_hook(bus, addr)])
        safety.safety_tick()
        race = sim.race(safety)

        cs, cs_sp = ci.update([(t, msgs + race + loopback)])
        actuators, sends = ci.apply(car_control(**cc_kw), car_control_sp(**cc_sp_kw), t)
        allowed = [bool(safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, dat))) for addr, dat, bus in sends]
        loopback = [(addr, dat, bus + 192) for (addr, dat, bus), ok in zip(sends, allowed, strict=True) if not ok]
        yield {
          "frame": sim.frame,
          "phase": name,
          "tx": [[addr, bus, dat.hex(), ok] for (addr, dat, bus), ok in zip(sends, allowed, strict=True)],
          "fwd": fwd,
          "race": [dat.hex() for _, dat, _ in race],
          "cs": carstate_record(ci, cs, cs_sp, safety),
          "torque_can": int(actuators.torqueOutputCan),
          "accel": round(float(actuators.accel), 4),
        }
        sim.react(sends, allowed)
  finally:
    safety.set_mads_params(False, False, False)
    safety.set_current_safety_param_sp(0)


def _ramp(x, rate, limit):
  return min(x + rate, limit) if rate > 0 else max(x + rate, limit)


def _press(button, i, frames=20):
  return {"button": button if i < frames else None}


ENGAGED_LONG = dict(enabled=True, long_active=True, lat_active=True, long_state=LongCtrlState.pid)
ENGAGED_STOCK = dict(enabled=True, lat_active=True)
MADS_LATERAL = dict(lat_active=True, mads_active=True, torque=0.2)
PARKED = dict(v=0., gear=P, brake=True)


def _set_engages(engaged):
  # SET reaches the body on CRZ_BTNS, the body engages a cycle later, openpilot follows its cruise state
  return lambda i, _: {**_press("set", i), "gear": D, "brake": False, "active": i >= 10, **(engaged if i >= 15 else {})}


def _boot(laneinfo_frames):
  return [
    ("boot_camera_booting", laneinfo_frames, dict(PARKED, laneinfo=BOOT_LANEINFO), None),
    ("camera_settled", 100, dict(laneinfo=IDLE_LANEINFO), None),
    ("main_on", 60, {}, lambda i, _: {**_press("main", i), "armed": i >= 10}),
    ("set_engages", 60, {}, _set_engages(ENGAGED_LONG)),
  ]


ALPHA_LONG_DRIVE = _boot(150) + [
  ("follow", 300, dict(ENGAGED_LONG, lead_visible=True, lead_d_rel=30., lead_v_rel=-1., gap=3, radar_accel=0.3),
   lambda i, sim: {"v": _ramp(sim.state["v"], 0.05, 12.), "accel": 1.0 if i < 200 else 0.3, "torque": min(i, 100) / 200,
                   "driver_torque": FIGHTING_DRIVER[i - 120] if 120 <= i < 120 + len(FIGHTING_DRIVER) else 0,
                   "visual_alert": VisualAlert.steerRequired if 220 <= i < 280 else VisualAlert.none,
                   "laneinfo": HBC_LANEINFO if i >= 150 else IDLE_LANEINFO}),
  ("stop", 200, dict(ENGAGED_LONG, lead_visible=True, lead_d_rel=6., torque=0.1, driver_torque=0, radar_accel=-1.5),
   lambda i, sim: {"v": _ramp(sim.state["v"], -0.12, 0.), "accel": -1.5 if i < 100 else -1.0,
                   "long_state": LongCtrlState.stopping if i >= 80 else LongCtrlState.pid}),
  ("radar_holds", 150, dict(ENGAGED_LONG, lead_visible=True, lead_d_rel=4., long_state=LongCtrlState.stopping, accel=-1.0),
   lambda i, _: {"radar_hold": i >= 50}),
  ("res_releases", 150, dict(ENGAGED_LONG, lead_visible=True, lead_d_rel=4., accel=1.0, radar_accel=0.5),
   lambda i, sim: {"resume": sim.state["radar_hold"], "v": 0. if sim.state["radar_hold"] else _ramp(sim.state["v"], 0.03, 3.)}),
  ("gas_override", 60, dict(ENGAGED_LONG, long_active=False, long_state=LongCtrlState.off, gas=120, torque=0.2, plan_accel=0.3),
   lambda i, sim: {"v": _ramp(sim.state["v"], 0.02, 5.)}),
  ("brake_cancels", 80, dict(brake=True, gas=0, active=False),
   lambda i, sim: {"cancel": i < 40, "v": _ramp(sim.state["v"], -0.05, 0.)}),
  ("parked", 100, PARKED, None),
]

STOCK_LONG_DRIVE = [
  ("parked_main_off", 50, PARKED, None),
  ("main_on", 50, {}, lambda i, _: {**_press("main", i), "armed": i >= 10}),
  ("lateral_before_the_panda", 40, dict(gear=D, brake=False, v=15., lat_active=True, torque=0.3), None),
  ("set_engages", 50, dict(crz_speed=54., speed_sign=50), _set_engages(ENGAGED_STOCK)),
  ("steer_against_the_driver", 200, ENGAGED_STOCK,
   lambda i, _: {"torque": min(i, 100) / 100, "driver_torque": -20 if 100 <= i < 120 else 0}),
  ("steer_required", 300, dict(ENGAGED_STOCK, torque=0.3),
   lambda i, _: {"visual_alert": VisualAlert.steerRequired if 50 <= i < 250 else VisualAlert.none}),
  ("eps_undelivered", 200, dict(ENGAGED_STOCK, torque=0.8, lkas_block=True), None),
  ("lane_keep_off", 100, dict(ENGAGED_STOCK, torque=0.3, lkas_block=False, lane_keep=False), None),
  ("lane_keep_back", 400, dict(ENGAGED_STOCK, torque=0.3, lane_keep=True), lambda i, _: {"lkas_block": i < 305}),
  ("resume_button", 40, dict(ENGAGED_STOCK, resume=True), None),
  ("icbm_tap", 40, dict(ENGAGED_STOCK, send_button=SendButtonState.increase), None),
  ("brake_cancels", 60, dict(brake=True, active=False), lambda i, _: {"cancel": i < 40}),
]

LEGACY_EPS_DRIVE = [
  ("engaged_below_the_floor", 150, dict(v=40. * CV.KPH_TO_MS, armed=True, lkas_block=True),
   lambda i, sim: {**_set_engages(dict(ENGAGED_STOCK, torque=0.3, visual_alert=VisualAlert.steerRequired))(i, sim)}),
  ("past_the_floor", 200, dict(ENGAGED_STOCK, torque=0.3),
   lambda i, _: {"v": (40. + i * 0.1) * CV.KPH_TO_MS, "lkas_block": i < 150}),
  ("block_above_the_floor", 100, dict(ENGAGED_STOCK, torque=0.3, lkas_block=True), None),
  ("under_the_floor", 150, dict(ENGAGED_STOCK, torque=0.3, lkas_block=False),
   lambda i, _: {"v": (60. - i * 0.2) * CV.KPH_TO_MS}),
]

G46L_DRIVE = _boot(100) + [
  ("follow", 150, dict(ENGAGED_LONG, lead_visible=True, lead_d_rel=20., accel=0.8, torque=0.2),
   lambda i, sim: {"v": _ramp(sim.state["v"], 0.05, 6.)}),
]

TJA_MADS_DRIVE = [
  ("cruising_mads_off", 50, dict(gear=D, brake=False, v=15.), None),
  # the press arms MRCC in the body; the controller undoes it with the wheel's master press
  ("tja_press_arms_mrcc", 200, {}, lambda i, _: {**_press("tja", i, 15), **({"armed": True} if i == 8 else {}),
                                                  **(MADS_LATERAL if i >= 5 else {})}),
  ("white_wheel", 150, MADS_LATERAL, None),
  ("set_plus_withdraws_it", 60, MADS_LATERAL, lambda i, _: _press("set_plus", i)),
  ("white_wheel_again", 100, MADS_LATERAL, None),
  ("driver_arms_mrcc", 80, MADS_LATERAL, lambda i, _: {**_press("mrcc", i, 15), **({"armed": True} if i == 8 else {})}),
]

STACK_CONFIGS = {
  "alpha_long_cx5_2022": (lambda: stack_interface(CAR.MAZDA_CX5_2022, alpha_long=True), ALPHA_LONG_DRIVE, False),
  "stock_long_cx5_2022": (lambda: stack_interface(CAR.MAZDA_CX5_2022), STOCK_LONG_DRIVE, False),
  "legacy_eps_cx9_2021": (lambda: stack_interface(CAR.MAZDA_CX9_2021), LEGACY_EPS_DRIVE, False),
  "g46l_cx5_ke_swapped_eps": (lambda: stack_interface(CAR.MAZDA_CX5_KE, alpha_long=True,
                                                      car_fw=eps_fw(SWAPPED_EPS_FW) + [radar_fw(G46L_FW)]), G46L_DRIVE, False),
  "tja_mads_cx5_2022": (lambda: stack_interface(CAR.MAZDA_CX5_2022, tja_button=True), TJA_MADS_DRIVE, True),
}


@functools.cache
def stack_records(name) -> list:
  make_ci, phases, mads = STACK_CONFIGS[name]
  return list(run_stack(make_ci(), phases, mads))


@pytest.mark.parametrize("name", STACK_CONFIGS)
def test_stack_matches(name):
  fixture = load_fixture(STACK_FIXTURE)[name]
  _, phases, _ = STACK_CONFIGS[name]
  assert [p["name"] for p in fixture["phases"]] == [p[0] for p in phases]
  records = stack_records(name)
  assert len(records) == fixture["frames"]
  for rec, expected in zip(records, fixture["hashes"], strict=True):
    if frame_hash(rec, STACK_RECORD_KEYS, STACK_HASH_CHARS) != expected:
      key = fixture["keyframes"].get(str(rec["frame"]))
      golden = f"\ngolden keyframe: {json.dumps(key)}" if key else ""
      now = json.dumps({k: rec[k] for k in STACK_RECORD_KEYS})
      raise AssertionError(f"{name} diverged at frame {rec['frame']} ({rec['phase']}):\nnow: {now}{golden}")


def test_stack_reaches_every_state():
  def phase(name, phase_name):
    return [r for r in stack_records(name) if r["phase"] == phase_name]

  def sent(recs, addr, allowed=True, bus=0):
    return [bytes.fromhex(d) for r in recs for a, b, d, ok in r["tx"] if a == addr and b == bus and ok == allowed]

  def cs(recs, field):
    return [r["cs"][field] for r in recs]

  def races(recs):
    return [bytes.fromhex(d) for r in recs for d in r["race"]]

  # alpha long: race frames the PCM takes and the echo confirms, the radar's hold, RES, no teardown
  alpha = "alpha_long_cx5_2022"
  follow = phase(alpha, "follow")
  assert len(races(follow)) > 100
  assert not any(cs(follow, "accFaulted")) and all(cs(follow, "canValid")[10:])
  assert not races(phase(alpha, "main_on"))  # nothing to race before the radar controls
  assert cs(phase(alpha, "radar_holds"), "cruiseStandstill")[-1]
  assert any(d[5] & 0x04 for d in races(phase(alpha, "radar_holds")))  # the radar's stop bits ride the race
  assert any(d[0] & 0x04 for d in sent(phase(alpha, "res_releases"), 0x9d))  # RES
  assert not cs(phase(alpha, "res_releases"), "cruiseStandstill")[-1]
  # the race runs through the gas, with no hold asked against it
  assert races(phase(alpha, "gas_override")) and not any(d[5] & 0x04 or d[6] & 0x50 for d in races(phase(alpha, "gas_override")))
  assert all(not sent(phase(alpha, p[0]), a) for p in ALPHA_LONG_DRIVE for a in (0x21c, 0x499, 0x361, 0x764))
  # stock long: a refusal fed back on src 192, the non-delivery alert, the lane-keep setting, the buttons
  stock = "stock_long_cx5_2022"
  assert sent(phase(stock, "lateral_before_the_panda"), 0x243, allowed=False)
  assert any(cs(phase(stock, "eps_undelivered"), "steerFaultTemporary"))
  assert all(cs(phase(stock, "lane_keep_off"), "invalidLkasSetting")[10:])
  assert any(cs(phase(stock, "lane_keep_back"), "lkasArming"))
  assert sent(phase(stock, "resume_button"), 0x9d) and sent(phase(stock, "icbm_tap"), 0x9d)
  assert sent(phase(stock, "brake_cancels"), 0x9d) and sent(phase(alpha, "brake_cancels"), 0x9d)
  # legacy firmware: the speed floor's alert and its block fault
  legacy = "legacy_eps_cx9_2021"
  assert any(cs(phase(legacy, "engaged_below_the_floor"), "lowSpeedAlert"))
  assert any(cs(phase(legacy, "block_above_the_floor"), "steerFaultTemporary"))
  # the G46L races like any other radar, and nothing of its own is sent
  g46l = phase("g46l_cx5_ke_swapped_eps", "follow")
  assert races(g46l) and not sent(g46l, 0x499) and not sent(g46l, 0x499, bus=2)
  # TJA: the MRCC undo press, the white wheel on the wire, the panda's lateral from the button
  tja = "tja_mads_cx5_2022"
  assert any(d[:3] == b"\x00\x81\xfe" for d in sent(phase(tja, "tja_press_arms_mrcc"), 0x9d))
  assert any(d[4] & 0x20 for d in sent(phase(tja, "white_wheel"), 0x440))
  assert all(cs(phase(tja, "white_wheel"), "pandaLateral"))


def test_radars_release_pulse_does_not_restart_the_hold():
  """Route f0ffadc70bb6477d/00000003 t+965 and t+1061 (2025 CX-5, PW8G): a stop the radar planned,
  the body latched and the radar relaxed. openpilot's RESUME_UNLATCHING released the body and the
  radar answered with a pulse of its own. That pulse read as the radar's hold, StandstillHold
  restarted at a standstill and sent STOPPING for a debounce; each time it dropped, the radar
  pulsed again, its launch accel went through with the pulse, and the loop ran every 120 ms until
  the car rolled. The body and radar here do what the log shows them doing."""
  car = dict(hold=True, radar_resume_until=-1, radar_pulses=0, released_at=None, stopping=False)

  def launch(i, sim):
    f = sim.frame
    # the radar's launch ramp starts four of its frames into its pulse and climbs 1.75 m/s3 to its peak
    radar_accel = 0. if car["released_at"] is None else min(max(0.0175 * (f - car["released_at"] - 8), 0.), 1.97)
    return {"hold": car["hold"], "radar_resume": f < car["radar_resume_until"], "radar_accel": radar_accel,
            "accel": min(0.02 + 0.006 * i, 0.8)}

  stop = dict(ENGAGED_LONG, lead_visible=True, lead_d_rel=5., long_state=LongCtrlState.stopping, accel=-1.0)
  phases = _boot(150) + [
    ("radar_stops", 150, dict(stop, radar_hold=True), None),
    ("body_latched", 150, dict(stop, radar_hold=False, hold=True), None),
    ("launch", 150, dict(ENGAGED_LONG, lead_visible=True, lead_d_rel=5.), launch),
  ]
  races = []
  for rec in run_stack(stack_interface(CAR.MAZDA_CX5_2022, alpha_long=True), phases):
    if rec["phase"] != "launch":
      continue
    for dat in map(bytes.fromhex, rec["race"]):
      stopping, resume = bool(dat[5] & 0x04 or dat[6] & 0x10), bool(dat[6] & 0x40)
      # the slot answers the radar frame of the control frame before
      races.append((stopping, resume, crz_info_accel(dat), rec["frame"] - 1 < car["radar_resume_until"]))
      if car["hold"] and resume:
        # the body lets go on the pulse (HOLD_STATE 3 -> 5 -> 2) and the radar answers with 8 frames of its own
        car.update(hold=False, released_at=rec["frame"], radar_resume_until=rec["frame"] + 18, radar_pulses=1)
      elif car["stopping"] and not stopping and not car["hold"]:
        # STOPPING dropped against a released body: HOLD_STATE blips to 5 and the radar pulses one frame
        car.update(radar_resume_until=rec["frame"] + 4, radar_pulses=car["radar_pulses"] + 1)
      car["stopping"] = stopping

  released = next(i for i, r in enumerate(races) if r[1])
  assert not any(stopping for stopping, *_ in races[released:]), "STOPPING sent into the launch"
  assert car["radar_pulses"] == 1
  # one pulse of ours, in stock's 9 frames, and a command that only climbs from the relaxed hold
  assert sum(resume for _, resume, _, radar in races if not radar) <= 9
  ours = [accel for _, _, accel, radar in races[released:] if not radar]
  assert min(ours) > -0.01 and all(b >= a - 1e-6 for a, b in zip(ours, ours[1:], strict=False))
  # the radar's accel rides only its one pulse, inside stock's range for one
  assert max(accel for _, _, accel, radar in races[released:] if radar) <= 0.35


def test_radars_release_pulse_does_not_push_through_openpilots_stop():
  """Route 1542a9aa677a0bcb/000001b6 t+1407 and t+1418 (2022 CX-5, PX2D): openpilot stopping with
  no stop of the radar's own, the radar asking to go (+0.7 to +2.0). Each time the body started
  the hold openpilot's STOPPING asked for (HOLD_STATE 2 -> 5 -> 2), the radar answered with a
  RESUME_UNLATCHING frame carrying its go accel, and the panda passed it whole: the PCM took
  +2.0 every other frame for 0.7 s and the car crept on until the driver braked."""
  radar = dict(until=-1, pulses=0)

  def go(_i, sim):
    return {"radar_resume": sim.frame < radar["until"], "radar_accel": 1.98}

  stop = dict(ENGAGED_LONG, long_state=LongCtrlState.stopping, accel=-0.4)
  races = []
  for rec in run_stack(stack_interface(CAR.MAZDA_CX5_2022, alpha_long=True), _boot(150) + [("stopping", 200, stop, go)]):
    if rec["phase"] != "stopping":
      continue
    for dat in map(bytes.fromhex, rec["race"]):
      stopping, resume = bool(dat[5] & 0x04 or dat[6] & 0x10), bool(dat[6] & 0x40)
      races.append((stopping, resume, crz_info_accel(dat)))
      if stopping and rec["frame"] >= radar["until"] + 2:
        # the body starts the hold, the radar answers with one frame of release
        radar.update(until=rec["frame"] + 2, pulses=radar["pulses"] + 1)

  assert radar["pulses"] > 3
  held = races[next(i for i, r in enumerate(races) if r[0]):]
  assert all(stopping and not resume for stopping, resume, _ in held), "the radar's pulse broke openpilot's stop"
  assert max(accel for *_, accel in held) <= 0.


if __name__ == "__main__":
  if "--update" not in sys.argv:
    print(__doc__)
    sys.exit(1)
  recs = list(run_scenario())
  with open(FIXTURE, "w") as f:
    json.dump(build_fixture(recs), f, separators=(",", ":"))
  print(f"wrote {FIXTURE}: {len(recs)} frames, {os.path.getsize(FIXTURE)} bytes")
  stack = {name: build_fixture(stack_records(name), STACK_RECORD_KEYS, STACK_HASH_CHARS) for name in STACK_CONFIGS}
  with open(STACK_FIXTURE, "w") as f:
    json.dump(stack, f, separators=(",", ":"))
  print(f"wrote {STACK_FIXTURE}: {sum(c['frames'] for c in stack.values())} frames, {os.path.getsize(STACK_FIXTURE)} bytes")
  if "--dump" in sys.argv:
    dump = sys.argv[sys.argv.index("--dump") + 1]
    with open(dump, "w") as f:
      json.dump(recs, f)
    print(f"wrote {dump}: {os.path.getsize(dump)} bytes")
