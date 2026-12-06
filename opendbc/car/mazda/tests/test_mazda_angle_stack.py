"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The angle EPS end to end: synthetic CAN through CarInterface.update and apply, every frame through
the panda's safety model in the angle configuration, and a behavioural stand-in for the M1 EPS that
answers on 0x6B2 / 0x6B3 as the spec says (protocol_m1.md): it arms on STANDBY, steers on DRIVE once
armed, reports only while called with angle frames, and can be told to fault or fall silent.

The stand-in is not the EPS reference (angle_ref_mazda.py): it does not model the loop, the law or the
tables, only the contract the controller and the panda depend on.
"""
import math

from opendbc.car import DT_CTRL, structs
from opendbc.car.mazda import angle
from opendbc.car.mazda.angle import Reason
from opendbc.car.mazda.tests.conftest import car_control_sp, eps_fw
from opendbc.car.mazda.tests.test_mazda_golden_tx import D, SimCar, stack_interface
from opendbc.car.mazda.values import CAR, MazdaFlags
from opendbc.safety.tests.libsafety import libsafety_py

ANGLE_FW = b'KSD5+3210X+C+00' + b'\x00' * 9


def steer_frame(angle_01deg, ctr):
  v15 = angle_01deg + 16000
  raw = v15 << 1
  d = bytearray(8)
  d[2], d[3] = raw >> 8, raw & 0xFF
  d[5] = (ctr & 0xF) << 4
  d[4] = (~(((v15 >> 8) & 0x7F) + (v15 & 0xFF) + (ctr & 0xF))) & 0xFF
  return bytes(d)


class AngleEpsCar(SimCar):
  """SimCar with a wheel angle on 0x082 and the M1 EPS's contract."""

  def __init__(self):
    super().__init__()
    self.wheel = 0.          # deg
    self.armed = False
    self.drive = False
    self.called = 0          # frames since the last angle frame
    self.reason = Reason.NO_REQUEST
    self.fault = False
    self.latched = False
    self.silent = False      # the EPS stops reporting
    self.inject_fault = False
    self.fb_ctr = 0
    self.slow_ctr = 0
    self.steer_ctr = 0
    self.tick = 0

  def can(self):
    msgs = [m for m in super().can() if m[0] != 0x082]
    if self.frame % 2 == 0:
      self.steer_ctr = (self.steer_ctr + 1) & 0xF
      msgs.append((0x082, steer_frame(int(round(self.wheel * 10)), self.steer_ctr), 0))
    # 0x6B2 every 12 ms, 0x6B3 every 24 ms: about 5 of 6 control frames carry one
    if self.called <= 3 and not self.silent:
      t_prev, self.tick = self.tick, self.frame * 10 // 12
      if self.tick != t_prev:
        self.fb_ctr = (self.fb_ctr + 1) & 0xF
        theta = int(round(self.wheel * 16)) & 0xFFFF
        flags = (int(self.drive and self.reason == Reason.STEERING) << 3) | (int(self.latched) << 2) | int(self.fault)
        b = bytes([theta >> 8, theta & 0xFF, 0, 0, 0, flags, (int(self.reason) << 4) | self.fb_ctr])
        msgs.append((angle.FB_FAST_ADDR, b + bytes([angle.fb_checksum(angle.FB_FAST_ADDR, b)]), 0))
        if self.tick % 2 == 0:
          self.slow_ctr = (self.slow_ctr + 1) & 0xF
          b = bytes([(angle.LAYOUT_VERSION << 4) | self.slow_ctr, angle.BUILD_ID, 0x7F, 0x7F, 0, 0, 0])
          msgs.append((angle.FB_SLOW_ADDR, b + bytes([angle.fb_checksum(angle.FB_SLOW_ADDR, b)]), 0))
    return msgs

  def react(self, sends, allowed):
    super().react(sends, allowed)
    self.called += 1
    for (addr, dat, bus), ok in zip(sends, allowed, strict=True):
      if addr != 0x243 or bus != 0:
        continue
      if not ok:
        # the panda forwards the camera's stock frame instead: the EPS disarms
        self.armed = self.drive = False
        self.reason = Reason.NO_REQUEST
        continue
      f = angle.decode_m1(dat)
      assert f["marker"] == angle.MARKER and f["req"] == 0x800, dat.hex()
      self.called = 0
      self.latched = True
      if self.inject_fault:
        self.fault, self.reason, self.armed, self.drive = True, Reason.JUMP, False, False
        if f["mode"] == angle.MODE_STANDBY:
          self.inject_fault = False  # latched faults clear on STANDBY
        continue
      if f["mode"] == angle.MODE_STANDBY:
        self.fault, self.armed, self.drive, self.reason = False, True, False, Reason.NO_REQUEST
      elif self.armed:
        self.drive, self.reason = True, Reason.STEERING
        # the wheel follows the target with a short lag
        self.wheel += (f["target"] / 10. - self.wheel) * 0.3
      else:
        self.reason = Reason.MODE_SWITCH_PENDING


def car_control(lat_active, angle_deg):
  cc = structs.CarControl()
  cc.enabled = lat_active
  cc.latActive = lat_active
  cc.actuators.steeringAngleDeg = angle_deg
  return cc.as_reader()


def run(phases, v=20.):
  """phases: (name, frames, lat_active, desired(i) -> deg, sim setup(sim, i) or None)."""
  ci = stack_interface(CAR.MAZDA_CX5_2022, car_fw=eps_fw(ANGLE_FW))
  assert ci.CP.flags & MazdaFlags.ANGLE_EPS
  sim = AngleEpsCar()
  sim.state.update(v=v, gear=D, brake=False, armed=True)
  safety = libsafety_py.libsafety
  safety.set_current_safety_param_sp(0)
  cfg = ci.CP.safetyConfigs[0]
  assert safety.set_safety_hooks(cfg.safetyModel.raw, cfg.safetyParam) == 0
  safety.init_tests()
  safety.set_mads_params(False, False, False)
  loopback, records = [], []
  for name, n, lat_active, desired, setup in phases:
    for i in range(n):
      if setup is not None:
        setup(sim, i)
      sim.state["active"] = lat_active
      t = int(sim.frame * DT_CTRL * 1e9)
      safety.set_timer(sim.frame * 10_000)
      msgs = sim.can()
      for addr, dat, bus in msgs:
        safety.safety_rx_hook(libsafety_py.make_CANPacket(addr, bus, dat))
      safety.safety_tick()
      cs, _ = ci.update([(t, msgs + loopback)])
      actuators, sends = ci.apply(car_control(lat_active, desired(i)), car_control_sp(), t)
      allowed = [bool(safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, dat))) for addr, dat, bus in sends]
      loopback = [(addr, dat, bus + 192) for (addr, dat, bus), ok in zip(sends, allowed, strict=True) if not ok]
      lkas = [(dat, ok) for (addr, dat, bus), ok in zip(sends, allowed, strict=True) if addr == 0x243 and bus == 0]
      assert len(lkas) == 1
      f = angle.decode_m1(lkas[0][0])
      records.append({"phase": name, "i": i, "mode": f["mode"], "target": f["target"], "ok": lkas[0][1], "frame": f, "dat": lkas[0][0],
                      "torque_can": actuators.torqueOutputCan, "angle_out": actuators.steeringAngleDeg,
                      "fault_temp": cs.steerFaultTemporary, "fault_perm": cs.steerFaultPermanent, "wheel": cs.steeringAngleDeg,
                      "panda_lat": safety.get_controls_allowed()})
      sim.react(sends, allowed)
  return records


def _sine(amp, period_frames):
  return lambda i: amp * math.sin(2 * math.pi * i / period_frames)


def phase(recs, name):
  return [r for r in recs if r["phase"] == name]


class TestAngleStack:
  def test_every_frame_is_an_angle_frame(self):
    recs = run([("idle", 100, False, lambda i: 0., None), ("engaged", 400, True, _sine(10., 300), None)])
    for r in recs:
      f = r["frame"]
      assert (f["req"], f["marker"], f["reserved"], f["b2"], f["p7"], f["pc"], f["p13"], f["low"]) == (0x800, 5, 0, 0, 0, 0, 0, 0)
      assert angle.lkas_checksum(r["dat"]) == r["dat"][7]
      assert r["torque_can"] == 0

  def test_engage_and_steer(self):
    recs = run([("idle", 100, False, lambda i: 0., None), ("engaged", 600, True, _sine(10., 300), None)])
    idle, engaged = phase(recs, "idle"), phase(recs, "engaged")
    # not controlling: STANDBY at the wheel, refused by the panda (the camera owns 0x243)
    assert all(r["mode"] == angle.MODE_STANDBY and not r["ok"] for r in idle)
    # engaged: STANDBY while the EPS arms, then DRIVE, every frame passed by the panda
    first_drive = next(r["i"] for r in engaged if r["mode"] == angle.MODE_DRIVE)
    assert angle.STANDBY_HOLD_FRAMES <= first_drive <= 20
    assert all(r["ok"] for r in engaged), [r["i"] for r in engaged if not r["ok"]]
    assert all(r["mode"] == angle.MODE_DRIVE for r in engaged[first_drive:])
    assert not any(r["fault_temp"] or r["fault_perm"] for r in engaged)
    # the wheel follows the plan
    assert max(abs(r["wheel"]) for r in engaged[300:]) > 8.

  def test_fault_drops_to_standby_and_reengages(self):
    def inject(sim, i):
      if i == 0:
        sim.inject_fault = True
    recs = run([("engage", 200, True, _sine(5., 200), None), ("fault", 200, True, _sine(5., 200), inject)])
    fault = phase(recs, "fault")
    assert all(r["ok"] for r in recs if r["phase"] in ("engage", "fault"))
    drop = next(r["i"] for r in fault if r["mode"] == angle.MODE_STANDBY)
    assert drop <= 5
    back = next(r["i"] for r in fault[drop:] if r["mode"] == angle.MODE_DRIVE)
    assert back - drop >= angle.STANDBY_HOLD_FRAMES
    assert not any(r["fault_perm"] for r in fault)

  def test_silent_eps(self):
    # telemetry stops: DRIVE ends within a few frames, the panda refuses nothing because none is sent,
    # and after a second at road speed the driver is told
    def silence(sim, i):
      sim.silent = True
    recs = run([("engage", 200, True, lambda i: 2., None), ("silent", 200, True, lambda i: 2., silence)])
    silent = phase(recs, "silent")
    drop = next(r["i"] for r in silent if r["mode"] == angle.MODE_STANDBY)
    assert drop <= angle.FB_SEND_FRAMES + 3
    assert all(r["mode"] == angle.MODE_STANDBY and r["ok"] for r in silent[drop:])
    alert = next(r["i"] for r in silent if r["fault_temp"])
    assert 100 <= alert - drop <= 105

  def test_silent_eps_never_alerts_below_alert_speed(self):
    recs = run([("silent", 300, True, lambda i: 0., lambda sim, i: setattr(sim, "silent", True))], v=3.)
    assert not any(r["fault_temp"] for r in recs)
    assert all(r["mode"] == angle.MODE_STANDBY for r in recs)

  def test_disengage(self):
    recs = run([("engage", 200, True, _sine(5., 100), None), ("off", 50, False, _sine(5., 100), None)])
    off = phase(recs, "off")
    assert all(r["mode"] == angle.MODE_STANDBY for r in off)
    assert abs(off[0]["target"] / 10. - off[0]["wheel"]) <= 0.1

  def test_drive_within_panda_row_at_speed(self):
    # a plan far past the lateral limits: the controller clamps it, the panda passes every frame
    recs = run([("engage", 400, True, _sine(200., 50), None)], v=25.)
    assert all(r["ok"] for r in recs)
    assert any(r["mode"] == angle.MODE_DRIVE for r in recs)
