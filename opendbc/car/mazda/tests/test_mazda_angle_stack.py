"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The angle EPS end to end: synthetic CAN through CarInterface.update and apply, every frame through
the panda's safety model in the angle configuration, and a behavioural stand-in for the M1 EPS that
answers on 0x6B2 / 0x6B3 as the spec says (protocol_m1.md, telemetry layout 2): it arms on STANDBY,
steers on DRIVE once armed, reports ARMED, sends both frames every 12 ms only in angle mode, starts every
run (after stock frames or a call gap) with counter 0 and the IDENT page, and can be told to fault or to
stop being called (a call gap).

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


PAGE_SEQ = (angle.Page.LOOP, angle.Page.MOTOR, angle.Page.TBAR, angle.Page.LAW, angle.Page.LOOP, angle.Page.MOTOR, angle.Page.TBAR,
            angle.Page.IDENT)


class AngleEpsCar(SimCar):
  """SimCar with a wheel angle on 0x082 and the M1 EPS's contract, telemetry layout 2."""

  def __init__(self):
    super().__init__()
    self.wheel = 0.          # deg
    self.stock = True        # the last frame the EPS took was a stock frame: no telemetry
    self.armed = False
    self.drive = False
    self.reason = Reason.NO_REQUEST
    self.fault = False
    self.latched = False
    self.silent = False      # a call gap: the EPS's hook is not called, no telemetry, disarmed
    self.inject_fault = False
    self.restart = True      # the next telemetry frame starts a run: counter 0, page IDENT
    self.ctr = 0
    self.page_ix = len(PAGE_SEQ) - 1  # index of the next page
    self.steer_ctr = 0
    self.tick = 0
    self.drive_unarmed = 0   # DRIVE frames the EPS got while not armed (MODE_SWITCH_PENDING)
    self.runs = 0

  def end_run(self):
    self.armed = self.drive = False
    self.restart = True

  def can(self):
    msgs = [m for m in super().can() if m[0] != 0x082]
    if self.frame % 2 == 0:
      self.steer_ctr = (self.steer_ctr + 1) & 0xF
      msgs.append((0x082, steer_frame(int(round(self.wheel * 10)), self.steer_ctr), 0))
    if self.silent:
      self.end_run()
    # both frames every 12 ms on the same EPS tick: about 5 of 6 control frames carry a pair
    t_prev, self.tick = self.tick, self.frame * 10 // 12
    if self.tick != t_prev and not self.stock and not self.silent:
      if self.restart:
        self.restart = False
        self.ctr = angle.CTR_RESTART
        self.page_ix = len(PAGE_SEQ) - 1
        self.runs += 1
      else:
        self.ctr = angle.next_counter(self.ctr)
      # the spec's stage_telemetry: page_ix is the next page, a restart points it at IDENT
      page = PAGE_SEQ[self.page_ix]
      self.page_ix = (self.page_ix + 1) % len(PAGE_SEQ)
      theta = int(round(self.wheel * 16)) & 0xFFFF
      flags = ((int(self.drive and self.reason == Reason.STEERING) << 3) | (int(self.latched) << 2) |
               (int(self.armed and not self.fault) << 1) | int(self.fault))
      b = bytes([theta >> 8, theta & 0xFF, 0, 0, 0, flags, (int(self.reason) << 4) | self.ctr])
      msgs.append((angle.FB_FAST_ADDR, b + bytes([angle.fb_checksum(angle.FB_FAST_ADDR, b)]), 0))
      payload = [angle.BUILD_ID, 0x15, 0x0D] if page == angle.Page.IDENT else [0, 0, 0]
      b = bytes([(angle.LAYOUT_VERSION << 4) | self.ctr, page << 5, 0, 0, *payload])
      msgs.append((angle.FB_SLOW_ADDR, b + bytes([angle.fb_checksum(angle.FB_SLOW_ADDR, b)]), 0))
    return msgs

  def react(self, sends, allowed):
    super().react(sends, allowed)
    for (addr, dat, bus), ok in zip(sends, allowed, strict=True):
      if addr != 0x243 or bus != 0:
        continue
      if self.silent:
        continue  # not called: the frame changes nothing
      if not ok:
        # the panda forwards the camera's stock frame instead: stock mode, the run ends
        self.stock = True
        self.reason = Reason.NO_REQUEST
        self.fault = False
        self.end_run()
        continue
      f = angle.decode_m1(dat)
      assert f["marker"] == angle.MARKER and f["req"] == 0x800, dat.hex()
      self.stock = False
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
        self.drive_unarmed += 1


def car_control(lat_active, angle_deg):
  cc = structs.CarControl()
  cc.enabled = lat_active
  cc.latActive = lat_active
  cc.actuators.steeringAngleDeg = angle_deg
  return cc.as_reader()


def run(phases, v=20., sim=None):
  """phases: (name, frames, lat_active, desired(i) -> deg, sim setup(sim, i) or None)."""
  ci = stack_interface(CAR.MAZDA_CX5_2022, car_fw=eps_fw(ANGLE_FW))
  assert ci.CP.flags & MazdaFlags.ANGLE_EPS
  sim = AngleEpsCar() if sim is None else sim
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
                      "panda_lat": safety.get_controls_allowed(), "eps_runs": sim.runs, "eps_armed": sim.armed})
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

  def test_engage_waits_for_armed(self):
    # the first DRIVE comes only after a fresh 0x6B2 with ARMED, and the EPS never gets a DRIVE it is not armed for
    sim = AngleEpsCar()
    recs = run([("idle", 50, False, lambda i: 0., None), ("engaged", 300, True, _sine(5., 150), None)], sim=sim)
    engaged = phase(recs, "engaged")
    first_drive = next(i for i, r in enumerate(engaged) if r["mode"] == angle.MODE_DRIVE)
    assert all(r["eps_armed"] for r in engaged[first_drive - angle.STANDBY_HOLD_FRAMES:first_drive])
    assert sim.drive_unarmed == 0
    # idle was stock mode (the panda refused every frame): the engaged run started at counter 0
    assert sim.runs == 1

  def test_call_gap_resume(self):
    # the EPS stops being called mid-drive and comes back: the controller drops to STANDBY, the new run
    # starts at counter 0 disarmed, and DRIVE returns only after a STANDBY armed it and the hold ran again
    sim = AngleEpsCar()

    def gap(sim, i):
      sim.silent = True

    def back(sim, i):
      sim.silent = False
    recs = run([("engage", 200, True, _sine(5., 200), None), ("gap", 30, True, _sine(5., 200), gap),
                ("resume", 200, True, _sine(5., 200), back)], sim=sim)
    assert all(r["ok"] for r in recs if r["phase"] != "idle")
    gap_recs, resume = phase(recs, "gap"), phase(recs, "resume")
    drop = next(r["i"] for r in gap_recs if r["mode"] == angle.MODE_STANDBY)
    assert drop <= angle.FB_SEND_FRAMES + 2
    assert all(r["mode"] == angle.MODE_STANDBY for r in gap_recs[drop:])
    assert resume[-1]["eps_runs"] == 2
    first_drive = next(r["i"] for r in resume if r["mode"] == angle.MODE_DRIVE)
    assert first_drive >= angle.STANDBY_HOLD_FRAMES + 1
    assert all(r["mode"] == angle.MODE_DRIVE for r in resume[first_drive:])
    assert sim.drive_unarmed == 0
