"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The angle EPS end to end: synthetic CAN through CarInterface.update and apply, every frame through
the panda's safety model in the angle configuration, and a behavioural stand-in for the M1 EPS that
answers on 0x6B2 / 0x6B3 as the spec says (protocol_m1.md revision 2.3, telemetry layout 4): it arms on
STANDBY, steers on DRIVE once armed, reports ARMED, sends both frames every 3rd 4 ms EPS tick only in angle
mode, starts every run (after stock frames or a call gap) with two counter-0 frames on the IDENT page,
reports its speed on page SPEED (ENGINE_DATA's, plus a settable offset), and can be
told to fault or to stop being called (a call gap). On the tick ARMED falls, a fault latches, a call gap is
predicted or the EPS leaves angle mode it sends a closing frame at once, off the divider, with the next
counter and page, and restarts the divider (protocol_m1.md 3.3).

The stand-in is not the EPS reference (angle_ref_mazda.py): it does not model the loop, the law or the
tables, only the contract the controller and the panda depend on.
"""
import json
import math
import os
from typing import cast

import numpy as np
import pytest

from opendbc.car import DT_CTRL, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.mazda import angle, eps_model
from opendbc.car.mazda import angle_legacy
from opendbc.car.mazda.angle import Reason
from opendbc.car.mazda.carstate import CarState
from opendbc.car.mazda.tests.conftest import car_control_sp, eps_fw
from opendbc.car.mazda.tests.test_mazda_golden_tx import D, SimCar, stack_interface
from opendbc.car.mazda.values import CAR, LKAS_LIMITS, MazdaFlags
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.sunnypilot.car.lateral_tune import get_steer_rail_schedule

ANGLE_FW = b'KSD5+3210X+C+00' + b'\x00' * 9


def steer_frame(angle_01deg, ctr):
  v15 = angle_01deg + 16000
  raw = v15 << 1
  d = bytearray(8)
  d[2], d[3] = raw >> 8, raw & 0xFF
  d[5] = (ctr & 0xF) << 4
  d[4] = (~(((v15 >> 8) & 0x7F) + (v15 & 0xFF) + (ctr & 0xF))) & 0xFF
  return bytes(d)


PAGE_SEQ = angle.PAGE_CYCLE_LAYOUT4   # the older pairs' cadence; each stand-in sends its firmware's (angle.page_cycle)
RESTART_FRAMES = 2   # counter-0 frames per run (revision 2.2)


class AngleEpsCar(SimCar):
  """SimCar with a wheel angle on 0x082 and the M1 EPS's contract, telemetry layout 4, revision 2.3."""

  TICK_MS = 4
  DIVIDER = 3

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
    self.fault_reason = Reason.JUMP   # the latched reason inject_fault reports
    self.in_run = False      # a telemetry run is going: the next frame continues its counter
    self.ctr = 0
    self.page_ix = len(PAGE_SEQ) - 1  # index of the next page
    self.div = 0             # ticks since the last frame
    self.armed_sent = False  # ARMED and FAULT in the last frame sent
    self.fault_sent = False
    self.steer_ctr = 0
    self.next_tick = 0
    self.drive_unarmed = 0   # DRIVE frames the EPS got while not armed (MODE_SWITCH_PENDING)
    self.runs = 0
    self.sent = []           # (tick, 0x6B2 bytes, closing) of every frame pair sent
    self.theta_offset = 0.   # a latched reference error, deg: THETA = theta_sign x wheel + offset
    self.theta_sign = 1
    self.restart_left = 0    # counter-0 frames still to send in this run
    self.speed_offset_kph = 0.   # SPD_USED - ENGINE_DATA
    self.speed_bad = False
    self.tgt_clamp = False
    self.auth_clip = False          # layout 4: the authority table A(v) limits the output
    self.engine_data_lost = False   # 0x202 stops (spec22 ERRATA E4): the EPS holds its last speed
    self.held_kph = None            # the EPS's speed from the last 0x202, while it is lost
    self.lost_frames = 0
    self.cal_id = angle.CAL_ID_R5   # the IDENT page's CAL_ID: cal_target_r5, build 0x0A's pair
    self.build = angle.BUILD_IDS[0]  # the IDENT page's BUILD
    # the stock LKAS gate around the angle loop (the EPS's state 6): left below 0.5 km/h of its 0x202 speed, entered again
    # after 750 ticks (3.0 s) in a row at 1.0 km/h or more [read in the KSD5 listing, 0x4AD14 / 0x4AC54, by the eps_angle
    # authors]. On the exit stock fades its own term out (fade state 3, about 4 s to zero at a stop [executed,
    # verify/standstill]): the loop stays called through it and reports STOCK_INHIBIT, disarmed; after it, not called: no
    # telemetry. 0x241 LKAS_BLOCK is set while the gate is closed (stock state not 6), and means nothing more.
    self.stock_gate = True
    self.gate_open = True
    self.gate_ticks = 0       # the stock counter 0xFFF85C6E
    self.FADE_S = 4.0
    self.fade_left_s = 0.
    self.stock_exit = False   # a stock exit at road speed (driver override, the camera's fields): state 3 while set
    # the gate closed in state 4, 5 or 7 (engaged but refusing, or faulted), not standby 3: LKAS_BLOCK, TRACK_STATE clear
    self.track_clear = False
    # revision 2.5's engage seed (protocol_m1.md 2.7): on the first qualifying gate tick the routine writes the counter to
    # 750 - seed_n, so the gate opens after seed_n ticks instead of 750, only when all of these hold on that tick: the
    # permit (calibration valid, no fault latched, reference latched, the cave's last call not a gap), seed_n 25..750
    # (750 = off), the stop latch (set on the drop-out tick at a stop, cleared when the gate opens again: a driver
    # override, the camera's fields and the first engagement after ignition keep stock's 750), the last SEED_K 0x243 the
    # EPS took angle frames, the newest at most SEED_AGE ticks old, and the counter below 750 - seed_n. 750 here: the
    # stand-in is stock unless a test sets it
    self.seed_n = self.GATE_TICKS
    self.seed_stop = False
    self.seed_frames = 0      # angle frames in a row the EPS took (any stock frame starts it over)
    self.seed_frame_tick = -1
    self.seeds = 0            # seed writes (page TBAR SEEDS)
    self.cal_valid = True
    self.gap_storm = False    # every call a detected call gap: reason 12, counter 0, IDENT, ARMED 0 (rev24 stress)
    self.lose = 0             # telemetry pairs still to lose on the bus: built (counter and page advance), never received
    # a driver override (the EPS's law at gain zero: AUTHORITY_ZERO while it takes DRIVE): the driver holds the wheel here
    self.override_wheel: float | None = None
    self.stuck = False        # a fault: the EPS reports STEERING and the wheel does not move
    self.limit_flags = 0      # 0x6B3 byte 1 [2:0]: STOCK_CLIP 4, RL_ACTIVE 2, D_SAT 1 (a loop that is saturated sets them)

  GATE_TICKS = 750
  SEED_K = 5
  SEED_AGE = 8

  def _seed_ok(self, tick):
    permit = self.cal_valid and self.latched and not self.fault and not self.silent
    frames = self.seed_frames >= self.SEED_K and tick - self.seed_frame_tick <= self.SEED_AGE
    return (permit and 25 <= self.seed_n <= self.GATE_TICKS and self.seed_stop and frames and
            self.gate_ticks < self.GATE_TICKS - self.seed_n)

  def end_run(self):
    self.armed = self.drive = False

  def _send(self, msgs, tick, closing):
    if not self.in_run:
      self.in_run = True
      self.restart_left = RESTART_FRAMES
      self.runs += 1
    # the spec's stage_telemetry: the run's counter-0 frames on IDENT, then the page sequence from its start
    if self.restart_left:
      self.restart_left -= 1
      self.ctr, page, self.page_ix = angle.CTR_RESTART, angle.Page.IDENT, 0
    else:
      self.ctr = angle.next_counter(self.ctr)
      seq = angle.page_cycle((self.build, self.cal_id))
      page = seq[self.page_ix % len(seq)]
      self.page_ix = (self.page_ix + 1) % len(seq)
    armed = self.armed and not self.fault
    theta = int(round((self.theta_sign * self.wheel + self.theta_offset) * 16)) & 0xFFFF
    flags = ((int(self.drive and self.reason == Reason.STEERING) << 3) | (int(self.latched) << 2) |
             (int(armed) << 1) | int(self.fault))
    b = bytes([theta >> 8, theta & 0xFF, 0, 0, 0, flags, (int(self.reason) << 4) | self.ctr])
    fast = b + bytes([angle.fb_checksum(angle.FB_FAST_ADDR, b)])
    msgs.append((angle.FB_FAST_ADDR, fast, 0))
    if page == angle.Page.IDENT:
      payload = [self.build, *self.cal_id.to_bytes(2, "big")]
    elif page == angle.Page.TBAR:
      payload = [0, 0, self.seeds & 0xFF]
    elif page == angle.Page.SPEED:
      # 0x202 lost: SPD_USED holds the last frame's speed until the EPS's ~1.0 s rx timeout (A14C bit 22), then
      # SPEED_BAD (spec22 ERRATA E4)
      kph = self.held_kph if self.engine_data_lost and self.held_kph is not None else self.state["v"] * 3.6
      timed_out = self.engine_data_lost and self.lost_frames > 100
      used = max(0, min(0x3FF, round((kph + self.speed_offset_kph) * 2)))
      w = (int(self.speed_bad or timed_out) << 23) | (used << 10) | used
      payload = list(w.to_bytes(3, "big"))
    else:
      payload = self.page_payload(page)
    b = bytes([(angle.LAYOUT_VERSION << 4) | self.ctr,
               (page << 5) | (int(self.tgt_clamp) << 4) | (int(self.auth_clip) << 3) | self.limit_flags, 0, 0, *payload])
    msgs.append((angle.FB_SLOW_ADDR, b + bytes([angle.fb_checksum(angle.FB_SLOW_ADDR, b)]), 0))
    if self.lose and self.ctr != angle.CTR_RESTART:
      del msgs[-2:]
      self.lose -= 1
    self.armed_sent, self.fault_sent, self.div = armed, self.fault, 0
    self.sent.append((tick, fast, closing))

  def page_payload(self, page):
    """Bytes 4-6 of the pages this stand-in does not model (LAW, LOOP, MOTOR)."""
    return [0, 0, 0]

  def _eps_tick(self, msgs, tick):
    if self.stock_gate:
      kph = (self.held_kph if self.engine_data_lost and self.held_kph is not None else self.state["v"] * 3.6)
      if kph < 0.5 or self.stock_exit:
        if self.gate_open:
          self.fade_left_s = self.FADE_S
          self.seed_stop = kph < 0.5   # the drop-out tick at a stop sets the latch; any other exit leaves it clear
        self.gate_open, self.gate_ticks = False, 0
      elif not self.gate_open:
        if kph >= 1.0:
          if self._seed_ok(tick):
            self.gate_ticks = self.GATE_TICKS - self.seed_n
            self.seeds += 1
          self.gate_ticks += 1
        else:
          self.gate_ticks = 0
        self.gate_open = self.gate_ticks >= self.GATE_TICKS
        if self.gate_open:
          self.seed_stop = False
      self.state["lkas_block"] = not self.gate_open
      # TRACK_STATE is the standby states (all but 4, 5 and 6): what a closed gate is here unless track_clear
      self.state["lkas_track"] = not self.gate_open and not self.track_clear
      self.fade_left_s = 0. if self.gate_open else max(self.fade_left_s - self.TICK_MS / 1000., 0.)
    if self.gap_storm and self.gate_open and not self.silent and not self.stock:
      self.armed, self.drive, self.reason = False, False, Reason.CALL_GAP
      self.div += 1
      if self.div >= self.DIVIDER or not self.in_run:
        self.in_run = False   # each one a new run: its counter-0 IDENT frames
        self._send(msgs, tick, False)
      return
    if not self.gate_open and self.fade_left_s > 0. and not self.silent and not self.stock and self.in_run:
      # stock's fade: called, STOCK_INHIBIT, disarmed (the first such frame closes: ARMED 1 -> 0)
      self.armed, self.drive, self.reason = False, False, Reason.STOCK_INHIBIT
      self.div += 1
      closing = self.armed_sent
      if closing or self.div >= self.DIVIDER:
        self._send(msgs, tick, closing)
      return
    if self.silent or self.stock or not self.gate_open:
      if self.in_run:
        # the last called tick before a gap (predicted), or the first stock-mode tick: a closing frame
        # with ARMED = 0, then nothing until the next run
        if self.silent or not self.gate_open:
          self.end_run()
          self.reason = Reason.STOCK_INHIBIT
        self._send(msgs, tick, True)
        self.in_run = False
      return
    self.div += 1
    armed = self.armed and not self.fault
    closing = self.in_run and ((self.armed_sent and not armed) or (self.fault and not self.fault_sent))
    if not self.in_run or closing or self.div >= self.DIVIDER:
      self._send(msgs, tick, closing)

  def can(self):
    msgs = [m for m in super().can() if m[0] != 0x082 and not (self.engine_data_lost and m[0] == 0x202)]
    if self.engine_data_lost:
      self.lost_frames += 1
    else:
      self.held_kph, self.lost_frames = self.state["v"] * 3.6, 0
    if self.frame % 2 == 0:
      self.steer_ctr = (self.steer_ctr + 1) & 0xF
      msgs.append((0x082, steer_frame(int(round(self.wheel * 10)), self.steer_ctr), 0))
    # the EPS ticks (4 ms) up to the next control frame (10 ms); state changes from this frame's
    # commands (react) land on the first tick after it
    while self.next_tick * self.TICK_MS < (self.frame + 1) * 10:
      self._eps_tick(msgs, self.next_tick)
      self.next_tick += 1
    return msgs

  def react(self, sends, allowed):
    super().react(sends, allowed)
    for (addr, dat, bus), ok in zip(sends, allowed, strict=True):
      if addr != 0x243 or bus != 0:
        continue
      # the seed routine's view (it runs in lkas_step, whether the cave steers or not): angle frames the EPS took
      m1 = ok and angle.decode_m1(dat)["marker"] == angle.MARKER
      self.seed_frames = self.seed_frames + 1 if m1 and not self.silent else 0
      self.seed_frame_tick = self.next_tick
      if self.silent or not self.gate_open:
        continue  # not called, or called in stock's fade (STOCK_INHIBIT, disarmed whatever it is sent): changes nothing
      if not ok:
        # the panda forwards the camera's stock frame instead: stock mode, the run ends (with a closing
        # frame on the next tick)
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
        self.fault, self.reason, self.armed, self.drive = True, self.fault_reason, False, False
        if f["mode"] == angle.MODE_STANDBY:
          self.inject_fault = False  # latched faults clear on STANDBY
        continue
      if f["mode"] == angle.MODE_STANDBY:
        self.fault, self.armed, self.drive, self.reason = False, True, False, Reason.NO_REQUEST
      elif self.armed and self.override_wheel is not None:
        self.drive, self.reason, self.wheel = True, Reason.AUTHORITY_ZERO, self.override_wheel
      elif self.armed:
        self.drive, self.reason = True, Reason.STEERING
        # the EPS closes its loop on THETA (= theta_sign x wheel + theta_offset): the wheel follows the target
        # in THETA's frame with a short lag
        wheel_target = (f["target"] / 10. - self.theta_offset) * self.theta_sign
        self.follow(wheel_target)
      else:
        self.reason = Reason.MODE_SWITCH_PENDING
        self.drive_unarmed += 1

  def follow(self, wheel_target):
    if not self.stuck:
      self.wheel += (wheel_target - self.wheel) * 0.3


class Rev27EpsCar(AngleEpsCar):
  """The stand-in as a revision 2.7 EPS (build 0x0D), as far as this side depends on it, after spec27 stage_h,
  stage_law27 and wire_hands with cal_target_r9a's numbers at 100 Hz. The driver's torque is the sim's driver_torque
  (0x240 counts, positive toward positive 0x082).
  - H: against the loop's demand above 24 counts for more than 5 frames (h_n 12 ticks, 48 ms) the gain drops at once,
    to 0 at 36 counts, and comes back over 0.2 s; a helping hand keeps full gain. At gain zero the output goes to zero
    at the slew (9 counts a frame), the frame still says STEERING with RUNNING set, and the hand moves the wheel.
  - the latch: over 30 counts against the DELIVERED output for a net 0.75 s (leaky), or stock's own exit counter at
    0.54 s (it runs while stock's low-passed |torque| is over 30 counts and the torque is against the output, and
    starts over on any other frame); so a hand that H has taken the output from does not latch. Latched: reason 7,
    LAW_LATCHED, HANDS 3, until 0.1 s under 15 counts; then the gain comes back over 0.5 s. Reason 7 only while latched
    (the first frame of an engage is STEERING with a small AUTH).
  - HANDS 1 after 0.2 s over 10 counts, until 0.2 s at 8 or under. DRV_OPPOSE: H's input (steering, not latched, the
    torque over 24 counts against the demand for more than 5 frames). DRV_SIGN: the hand pushes op-positive.
  - YIELD reads 0, HANDS is never 2.
  Not the spec's reference: no loop, no tables."""

  H_LO, H_HI, H_FRAMES, RAMP_FRAMES = 24., 36., 5, 20
  LATCH_T, LATCH_FRAMES, STOCK_FRAMES, RELEASE_T, RELEASE_FRAMES, LATCH_RAMP_FRAMES = 30., 75, 54, 15., 10, 50
  STOCK_LPF = 0.031            # stock's low-pass of |torque| per frame (k 412 / 32768 per 4 ms tick)
  HANDS_T_ON, HANDS_T_OFF, HANDS_FRAMES = 10., 8., 20
  DEMAND_MIN = 0.05            # deg: a demand under this opposes nobody (h_dmin)
  SLEW = 9.                    # counts a frame (909 counts/s)
  HAND_DEG_PER_COUNT = 0.004   # deg per frame per count of driver torque the EPS does not resist
  FOLLOW = 0.3                 # share of the demand the wheel closes per frame at full gain

  def __init__(self, cal_id=angle.CAL_ID_R9A):
    super().__init__()
    self.build, self.cal_id = angle.BUILD_13, cal_id
    self.g_auth = 0.          # the authority ramp, 0..1
    self.gh = 1.              # the opposing-hand gain
    self.h_ctr = 0            # frames in a row against the demand above H_LO
    self.hands = 0            # the hands-on level less the latch (0 / 1)
    self.hand_ctr = 0
    self.demand = 0.          # the loop's demand, deg
    self.out = 0.             # the output delivered, LKAS_EFFECTIVE counts, slewed
    self.gain_fault = False   # a fault: every gain at zero with no hand, the frame still STEERING
    self.hands_noise: int | None = None   # HANDS as reported whatever the torque
    self.oppose_stuck = False             # a fault: DRV_OPPOSE reported 1 whatever the torque (with DRV_SIGN the torque's)
    self.drop_driver_pages = False        # pages LAW and MOTOR stop coming
    self.torque_is_noise = False          # driver_torque is the sensor's reading only: nothing pushes the wheel
    self.law_latched = 0                  # the backstop latch: 1 while latched
    self.latch_ctr = 0                    # leaky: frames over 30 counts against the delivered output
    self.stock_l = 0.                     # stock's low-passed |torque|
    self.stock_ctr = 0                    # stock's exit counter: frames in a row with that over 30 counts against the output
    self.calm_frames = 0                  # frames under 15 counts while latched (release at RELEASE_FRAMES)
    self.gl = 1.                          # the post-latch ramp, 0.5 s
    self.auth_seen: list[int] = []        # AUTH of every LAW page sent
    self.gain_seen: list[float] = []      # the gain on every steering frame

  @property
  def gain(self):
    return 0. if self.gain_fault or self.law_latched else min(self.g_auth, self.gh, self.gl)

  def page_payload(self, page):
    t = self.state["driver_torque"]
    if page == angle.Page.LAW:
      auth = min(255, int(self.gain * 65536) >> 8)
      self.auth_seen.append(auth)
      return [auth, self.law_latched << 7, 0]
    if page == angle.Page.MOTOR:
      hands = 3 if self.law_latched else self.hands
      if self.hands_noise is not None:
        hands = self.hands_noise
      steering = self.drive and self.reason == Reason.STEERING
      oppose = steering and (self.oppose_stuck or (not self.law_latched and self.h_ctr > self.H_FRAMES))
      return [0, 0, (hands << 1) | (int(oppose) << 3) | (int(t > 0) << 4)]
    return [0, 0, 0]

  def _send(self, msgs, tick, closing):
    n = len(msgs)
    super()._send(msgs, tick, closing)
    if self.drop_driver_pages and len(msgs) > n and msgs[-1][0] == angle.FB_SLOW_ADDR and \
       (msgs[-1][1][1] >> 5) in (angle.Page.LAW, angle.Page.MOTOR):
      # the frame goes out with its counter, as a page this side reads nothing from
      b = bytearray(msgs[-1][1][:7])
      b[1] = (angle.Page.LOOP << 5) | (b[1] & 0x1F)
      b[4:7] = bytes(3)
      msgs[-1] = (angle.FB_SLOW_ADDR, bytes(b) + bytes([angle.fb_checksum(angle.FB_SLOW_ADDR, bytes(b))]), 0)

  def react(self, sends, allowed):
    super().react(sends, allowed)
    t = abs(self.state["driver_torque"])
    if self.hands:
      self.hand_ctr = self.hand_ctr + 1 if t <= self.HANDS_T_OFF else 0
    else:
      self.hand_ctr = self.hand_ctr + 1 if t > self.HANDS_T_ON else 0
    if self.hand_ctr >= self.HANDS_FRAMES:
      self.hands, self.hand_ctr = 1 - self.hands, 0
    steering = self.drive and self.reason in (Reason.STEERING, Reason.AUTHORITY_ZERO) and self.override_wheel is None
    if not steering:
      self.g_auth, self.gh, self.h_ctr, self.demand, self.out = 0., 1., 0, 0., 0.
      self.law_latched, self.latch_ctr, self.stock_ctr, self.gl = 0, 0, 0, 1.
      self.eps_effective = 0.
      return
    # latched: reason 7 with RUNNING clear, LAW_LATCHED and HANDS 3; otherwise STEERING, at gain zero too
    self.reason = Reason.AUTHORITY_ZERO if self.law_latched else Reason.STEERING
    self.g_auth = min(1., self.g_auth + 1. / self.RAMP_FRAMES)

  def follow(self, wheel_target):
    t = self.state["driver_torque"]
    # latched, the reference is on the wheel: no demand
    self.demand = demand = 0. if self.law_latched else wheel_target - self.wheel
    against = t * demand < 0 and abs(demand) > self.DEMAND_MIN
    if self.law_latched:
      self.calm_frames = self.calm_frames + 1 if abs(t) < self.RELEASE_T else 0
      if self.calm_frames >= self.RELEASE_FRAMES:
        self.law_latched, self.latch_ctr, self.stock_ctr, self.gl = 0, 0, 0, 0.
    else:
      self.gl = min(1., self.gl + 1. / self.LATCH_RAMP_FRAMES)
      # the latch counts on the DELIVERED output (last frame's), as stock's own exit does
      delivered = abs(t) > self.LATCH_T and t * self.out < 0
      self.latch_ctr = min(self.latch_ctr + 1, 255) if delivered else max(self.latch_ctr - 1, 0)
      self.stock_l += self.STOCK_LPF * (abs(t) - self.stock_l)
      self.stock_ctr = min(self.stock_ctr + 1, 255) if self.stock_l > self.LATCH_T and t * self.out < 0 else 0
      if self.latch_ctr >= self.LATCH_FRAMES or self.stock_ctr >= self.STOCK_FRAMES:
        self.law_latched, self.calm_frames, self.stock_ctr = 1, 0, 0
    self.h_ctr = min(self.h_ctr + 1, 255) if against and abs(t) > self.H_LO else 0
    target_gain = 1. - min(1., (abs(t) - self.H_LO) / (self.H_HI - self.H_LO)) if self.h_ctr > self.H_FRAMES else 1.
    self.gh = target_gain if target_gain < self.gh else min(target_gain, self.gh + 1. / self.RAMP_FRAMES)
    g = 0. if self.stuck else self.gain   # stuck: a dead output the EPS does not report (AUTH stays what it was)
    self.gain_seen.append(g)
    # the output, slewed; a positive output turns the wheel positive
    want = float(np.clip(300. * g * demand, -2047, 2047))
    self.out = self.eps_effective = float(np.clip(want, self.out - self.SLEW, self.out + self.SLEW))
    self.wheel += g * demand * self.FOLLOW + (0. if self.torque_is_noise else (1. - 0.9 * g) * t * self.HAND_DEG_PER_COUNT)


def car_control(lat_active, angle_deg):
  cc = structs.CarControl()
  cc.enabled = lat_active
  cc.latActive = lat_active
  cc.actuators.steeringAngleDeg = angle_deg
  return cc.as_reader()


def run(phases, v=20., sim=None, controlsd=False, pause=None):
  """phases: (name, frames, lat_active, desired(i) -> deg, sim setup(sim, i) or None). lat_active may be a
  function of the records so far (selfdrived's view: it sees the previous carState).
  controlsd: lat_active is what openpilot wants (cruise or MADS lateral engaged, which the panda follows), and
  CC.latActive is gated on it the way controlsd gates it: off on the previous carState's steerFaultTemporary or
  steerFaultPermanent, and at |vEgo| <= max(minSteerSpeed, 0.3) or standstill (steerAtStandstill False)."""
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
      lat = lat_active(records) if callable(lat_active) else lat_active
      sim.state["active"] = lat
      if controlsd:
        prev = records[-1] if records else None
        standstill = prev is not None and (abs(prev["v_ego"]) <= max(ci.CP.minSteerSpeed, 0.3) or prev["standstill"])
        lat = lat and not (prev is not None and (prev["fault_temp"] or prev["fault_perm"])) and not (standstill and not ci.CP.steerAtStandstill)
        lat = lat and not (pause is not None and pause(len(records)))
      t = int(sim.frame * DT_CTRL * 1e9)
      safety.set_timer(sim.frame * 10_000)
      msgs = sim.can()
      for addr, dat, bus in msgs:
        safety.safety_rx_hook(libsafety_py.make_CANPacket(addr, bus, dat))
      safety.safety_tick()
      cs, _ = ci.update([(t, msgs + loopback)])
      actuators, sends = ci.apply(car_control(lat, desired(i)), car_control_sp(), t)
      allowed = [bool(safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, dat))) for addr, dat, bus in sends]
      # the panda reports what it refused (src 192) and returns what it sent (src 128)
      loopback = [(addr, dat, bus + (128 if ok else 192)) for (addr, dat, bus), ok in zip(sends, allowed, strict=True)]
      lkas = [(dat, ok) for (addr, dat, bus), ok in zip(sends, allowed, strict=True) if addr == 0x243 and bus == 0]
      assert len(lkas) == 1
      f = angle.decode_m1(lkas[0][0])
      records.append({"phase": name, "i": i, "mode": f["mode"], "target": f["target"], "ok": lkas[0][1], "frame": f, "dat": lkas[0][0],
                      "torque_can": actuators.torqueOutputCan, "angle_out": actuators.steeringAngleDeg, "torque": actuators.torque,
                      "fault_temp": cs.steerFaultTemporary, "fault_perm": cs.steerFaultPermanent, "wheel": cs.steeringAngleDeg,
                      "panda_lat": safety.get_controls_allowed(), "eps_runs": sim.runs, "eps_armed": sim.armed,
                      "sim_frame": sim.frame, "sas": cast(CarState, ci.CS).sas_deg,
                      "meas_offset": cast(CarState, ci.CS).angle_fb.meas_offset, "can_valid": cs.canValid,
                      "lat": lat, "t_us": sim.frame * 10_000, "auth_clipped": cast(CarState, ci.CS).angle_auth_clipped,
                      "v_ego": cs.vEgo, "standstill": cs.standstill, "reason": sim.reason, "eps_drive": sim.drive,
                      "cause": ci.CC.angle_sender.cause, "pressed": cs.steeringPressed,
                      "sender_trips": cast(CarState, ci.CS).angle_fb.sender_check.trips,
                      "fault_cause": cast(CarState, ci.CS).angle_fault_cause,
                      "monitor": cast(CarState, ci.CS).angle_fb.monitor_cause,
                      "self_clearing": cast(CarState, ci.CS).angle_fault_self_clearing,
                      "fade_s": getattr(ci.CC.angle_sender, "fade_s", angle_legacy.ENGAGE_FADE_S), "desired": desired(i),
                      "hand": (lambda h: (h.hold, h.pause, h.latch_fault, h.lost))(ci.CC.angle_sender.eps_hand),
                      "led": ci.CC.angle_sender.eps_hand.led, "plaus_trips": cast(CarState, ci.CS).angle_fb.plaus.trips,
                      "track_trips": ci.CC.angle_sender.track_trips,
                      "track_frames": ci.CC.angle_sender.track.frames, "u": cast(CarState, ci.CS).lkas_effective})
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
    # (the reference check first needs REF_OFFSET_SAMPLES still pairs, about one per 0x082, every 20 ms here)
    assert angle_legacy.REF_OFFSET_SAMPLES <= first_drive <= 2 * angle_legacy.REF_OFFSET_SAMPLES + angle.STANDBY_HOLD_FRAMES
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
    # the fault latches on the EPS on frame 0's DRIVE; its closing frame arrives on frame 1 and ends DRIVE there
    assert drop == 1
    back = next(r["i"] for r in fault[drop:] if r["mode"] == angle.MODE_DRIVE)
    assert back - drop >= angle.STANDBY_HOLD_FRAMES
    assert not any(r["fault_perm"] for r in fault)

  def test_silent_eps(self):
    # telemetry stops: DRIVE ends within a few frames, the panda refuses nothing because none is sent,
    # and after a second at road speed the driver is told (once carstate's model of the stock LKAS gate is open:
    # 3.5 s at 1 km/h or more since ignition here)
    def silence(sim, i):
      sim.silent = True
    recs = run([("engage", 400, True, lambda i: 2., None), ("silent", 200, True, lambda i: 2., silence)])
    silent = phase(recs, "silent")
    drop = next(r["i"] for r in silent if r["mode"] == angle.MODE_STANDBY)
    # the closing frame of the predicting tick (ARMED = 0) ends DRIVE on the same frame
    assert drop == 0
    assert all(r["mode"] == angle.MODE_STANDBY and r["ok"] for r in silent[drop:])
    alert = next(r["i"] for r in silent if r["fault_temp"])
    # (+ 0.1 s: the closing frame's STOCK_INHIBIT holds the count while it is fresh)
    assert 99 <= alert - drop <= 112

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
    assert drop == 0
    assert all(r["mode"] == angle.MODE_STANDBY for r in gap_recs[drop:])
    assert resume[-1]["eps_runs"] == 2
    first_drive = next(r["i"] for r in resume if r["mode"] == angle.MODE_DRIVE)
    assert first_drive >= angle.STANDBY_HOLD_FRAMES + 1
    assert all(r["mode"] == angle.MODE_DRIVE for r in resume[first_drive:])
    assert sim.drive_unarmed == 0

  def test_closing_frames(self):
    # revision 2.1 (protocol_m1.md 3.3), through the whole stack: a fault, a call gap and a disengage (stock
    # mode) each send a closing frame off the divider with the next counter and ARMED = 0, the divider
    # restarts there, and the controller is in STANDBY on the carState frame that carries it
    sim = AngleEpsCar()

    def fault(sim, i):
      sim.inject_fault = i == 0

    def gap(sim, i):
      sim.silent = i < 20
    recs = run([("idle", 20, False, lambda i: 0., None), ("engage", 150, True, _sine(5., 150), None),
                ("fault", 150, True, _sine(5., 150), fault), ("gap", 150, True, _sine(5., 150), gap),
                ("off", 30, False, lambda i: 0., None)], sim=sim)
    by_frame = {r["sim_frame"]: r for r in recs}
    closing, short, prev = [], 0, None
    for tick, fast, is_closing in sim.sent:
      f = angle.decode_fast(fast)
      if f["counter"] != angle.CTR_RESTART:
        assert prev is not None and f["counter"] == angle.next_counter(prev[1]["counter"]), tick
        gap_ticks = tick - prev[0]
        assert gap_ticks == AngleEpsCar.DIVIDER or (is_closing and 1 <= gap_ticks <= 2), (tick, gap_ticks)
        short += gap_ticks < AngleEpsCar.DIVIDER
      if is_closing:
        assert not f["armed"] and prev is not None and prev[1]["armed"], tick
        closing.append((tick, f))
      prev = (tick, f)
    reasons = [f["reason"] for _, f in closing]
    # fault (JUMP, FAULT = 1), call gap (STOCK_INHIBIT), disengage (the panda refuses, stock: NO_REQUEST)
    assert reasons == [Reason.JUMP, Reason.STOCK_INHIBIT, Reason.NO_REQUEST], reasons
    assert closing[0][1]["fault"] and short >= 1
    for tick, _ in closing:
      assert by_frame[tick * AngleEpsCar.TICK_MS // 10]["mode"] == angle.MODE_STANDBY, tick
    # every DRIVE the panda saw was allowed, and the EPS never got one it was not armed for
    assert all(r["ok"] for r in recs if r["mode"] == angle.MODE_DRIVE)
    assert sim.drive_unarmed == 0 and sim.runs == 2   # the engage run and the one after the gap

  def test_latched_offset_refused_until_it_is_gone(self):
    # the EPS latched its reference 2 deg off (control/rev2 6): it arms, but openpilot's still-wheel estimate
    # refuses DRIVE and says so (steerFaultTemporary); not latching: when THETA agrees again, DRIVE returns
    sim = AngleEpsCar()
    sim.theta_offset = 2.
    recs = run([("off", 150, True, lambda i: 0., None),
                ("ok", 150, True, lambda i: 0., lambda sim, i: setattr(sim, "theta_offset", 0.))], sim=sim)
    off, ok = phase(recs, "off"), phase(recs, "ok")
    assert all(r["mode"] == angle.MODE_STANDBY and r["ok"] for r in off)
    assert any(r["eps_armed"] for r in off)
    shown = next(r["i"] for r in off if r["fault_temp"])
    # shown by the reference check itself, before the generic no-DRIVE alert (1 s of lateral without DRIVE)
    from opendbc.car.mazda.carstate import ANGLE_UNAVAILABLE_ALERT_FRAMES
    assert shown < ANGLE_UNAVAILABLE_ALERT_FRAMES and all(r["fault_temp"] for r in off[shown:])
    first_drive = next(r["i"] for r in ok if r["mode"] == angle.MODE_DRIVE)
    # the estimate turns (half a window of pairs, every 20 ms here), then the measured angle slews 1.5 deg back
    settle = round(angle_legacy.REF_OFFSET_MAX_DEG / angle_legacy.REF_MEAS_SLEW_DEG_S / DT_CTRL)
    assert first_drive <= angle_legacy.REF_OFFSET_SAMPLES + settle + angle.STANDBY_HOLD_FRAMES + 5
    # (carState runs before the controller: the no-DRIVE alert of the "off" phase clears one frame later)
    assert not any(r["fault_temp"] for r in ok[first_drive + 1:])
    assert sim.drive_unarmed == 0

  def test_offset_within_the_gate_steers(self):
    sim = AngleEpsCar()
    sim.theta_offset = 1.4
    recs = run([("engaged", 200, True, _sine(5., 150), None)], sim=sim)
    assert any(r["mode"] == angle.MODE_DRIVE for r in recs) and not any(r["fault_temp"] for r in recs)

  def test_sign_flip_ends_drive_and_stays_off(self):
    # THETA's sign flips mid-drive (the fault a latched offset can mask from the EPS's own check): the
    # dynamic check drops to STANDBY, shows it, and keeps it off for this reference even with the wheel back
    sim = AngleEpsCar()
    recs = run([("engage", 200, True, _sine(8., 150), None),
                ("flip", 200, True, _sine(8., 150), lambda sim, i: setattr(sim, "theta_sign", -1)),
                ("centre", 100, True, lambda i: 0., None)], sim=sim)
    engage, flip, centre = phase(recs, "engage"), phase(recs, "flip"), phase(recs, "centre")
    assert engage[-1]["mode"] == angle.MODE_DRIVE
    drop = next(r["i"] for r in flip if r["mode"] == angle.MODE_STANDBY)
    assert drop <= 40
    assert all(r["mode"] == angle.MODE_STANDBY and r["fault_temp"] for r in flip[drop:] + centre)

  def test_driver_torque_holds_the_estimate(self):
    # carState's 0x240 torque reaches the reference check: with the driver holding 8 counts the wheel is not
    # quiet, so no offset is estimated and no DRIVE is sent; with the hands off it engages
    def held(sim, i):
      sim.state["driver_torque"] = angle_legacy.REF_STILL_TORQUE + 3
    recs = run([("held", 150, True, lambda i: 0., held),
                ("free", 150, True, lambda i: 0., lambda sim, i: sim.state.update(driver_torque=0))])
    assert all(r["mode"] == angle.MODE_STANDBY for r in phase(recs, "held"))
    assert any(r["mode"] == angle.MODE_DRIVE for r in phase(recs, "free"))

  def test_measured_angle_is_0x082_and_the_wire_thetas_frame(self):
    # a latched offset of 1 deg: openpilot's measured angle is 0x082 itself, and the sender adds the estimate (reached
    # by a slew, never a step) to the plan, so a held plan of 3 deg ends with the wheel (0x082) at 3 deg and THETA at 4
    # (a plan sent as it is would settle the wheel at 2 deg while openpilot asked for 3: a standing error)
    sim = AngleEpsCar()
    sim.theta_offset = 1.
    recs = run([("hold", 400, True, lambda i: 3., None),
                ("silent", 50, True, lambda i: 3., lambda sim, i: setattr(sim, "silent", True)),
                ("back", 300, True, lambda i: 3., lambda sim, i: setattr(sim, "silent", False))], sim=sim)
    hold, silent, back = phase(recs, "hold"), phase(recs, "silent"), phase(recs, "back")
    for a, b in zip(recs, recs[1:], strict=False):
      assert abs(b["meas_offset"] - a["meas_offset"]) <= angle_legacy.REF_MEAS_SLEW_DEG_S * DT_CTRL + 1e-9
    assert all(r["wheel"] == pytest.approx(r["sas"], abs=1e-4) for r in recs)   # float32 in carState
    assert hold[-1]["meas_offset"] == pytest.approx(1., abs=0.07)
    assert abs(hold[-1]["wheel"] - 3.) < 0.15 and abs(sim.wheel - 3.) < 0.15 and abs(hold[-1]["target"] / 10. - 4.) < 0.15
    # no step when the telemetry goes: the offset is held
    assert all(r["meas_offset"] == hold[-1]["meas_offset"] for r in silent)
    # nor when it comes back as a new run without an estimate yet: held until the new estimate, then DRIVE again
    assert back[0]["eps_runs"] > hold[-1]["eps_runs"] and back[0]["meas_offset"] == hold[-1]["meas_offset"]
    assert any(r["mode"] == angle.MODE_DRIVE for r in back)
    assert abs(back[-1]["wheel"] - 3.) < 0.15
    # the panda passed every frame: STANDBY at 0x082, DRIVE from there
    assert all(r["ok"] for r in recs if r["mode"] == angle.MODE_DRIVE or r["panda_lat"])
    first = next(i for i, r in enumerate(hold) if r["mode"] == angle.MODE_DRIVE)
    assert hold[first]["target"] == hold[first - 1]["target"] == round(hold[first - 1]["sas"] * 10)
    # actuatorsOutput.steeringAngleDeg is in openpilot's frame, the plan's (rev 2.5 item 5): in STANDBY the measured angle
    # (so a plan that matches it is never "limited by safety"), in DRIVE the wire target less the offset it carries
    assert all(r["angle_out"] == pytest.approx(r["wheel"], abs=1e-4) for r in recs if r["mode"] == angle.MODE_STANDBY)
    assert all(r["angle_out"] == pytest.approx(r["target"] / 10. - r["meas_offset"], abs=1e-4)
               for r in recs if r["mode"] == angle.MODE_DRIVE)

  def test_measured_angle_does_not_step_with_a_new_run(self):
    # review 2026-12-08 (openpilot finding 4): the EPS latches a different reference on a new run (0 -> 0.3 deg here, the
    # size seen between runs on route 00000156). openpilot's measured angle is 0x082 throughout: it never moves while
    # the wheel holds still, and the wheel holds the plan once the sender's offset has followed the new estimate
    sim = AngleEpsCar()

    def gap(s, i):
      s.silent = i < 20
      if i == 10:
        s.theta_offset = 0.3
    recs = run([("hold", 400, True, lambda i: 2., None), ("gap", 400, True, lambda i: 2., gap)], sim=sim)
    hold, after = phase(recs, "hold"), phase(recs, "gap")
    assert sim.runs == 2 and hold[-1]["meas_offset"] == pytest.approx(0., abs=0.05)
    assert after[-1]["meas_offset"] == pytest.approx(0.3, abs=0.05)
    assert all(r["wheel"] == pytest.approx(r["sas"], abs=1e-4) for r in recs)
    assert abs(hold[-1]["wheel"] - 2.) < 0.15 and abs(after[-1]["wheel"] - 2.) < 0.15
    assert after[-1]["mode"] == angle.MODE_DRIVE and all(r["ok"] for r in after if r["mode"] == angle.MODE_DRIVE)

  def test_moving_estimate_does_not_end_drive(self):
    # review item E1: the latched offset moves by 0.5 deg mid-drive (here THETA's frame itself, as a lash change moves the
    # quiet pairs): the estimate moves with it, meas_offset follows at its slew, and DRIVE goes on throughout, every
    # frame inside the panda's limits; the wheel (0x082) stays on the plan
    sim = AngleEpsCar()

    def shift(s, i):
      s.theta_offset = 0.5
    recs = run([("hold", 400, True, lambda i: 2., None), ("shift", 300, True, lambda i: 2., shift)], sim=sim, v=27.)
    sh = phase(recs, "shift")
    assert phase(recs, "hold")[-1]["mode"] == angle.MODE_DRIVE
    assert all(r["mode"] == angle.MODE_DRIVE and r["ok"] for r in sh)
    assert sh[-1]["meas_offset"] == pytest.approx(0.5, abs=0.05) and abs(sh[-1]["wheel"] - 2.) < 0.15
    assert abs(sh[-1]["target"] / 10. - 2.5) < 0.15

  def test_every_reengage_resumes_from_the_wheel(self):
    # after a fault (closing frame), a call gap (closing frame, new run) and a disengage: the first DRIVE target
    # is the last STANDBY target, which was 0x082, and the steps after it stay inside the rate limits
    def fault(sim, i):
      sim.inject_fault = i == 0

    def gap(sim, i):
      sim.silent = i < 20
    recs = run([("engage", 200, True, _sine(10., 120), None), ("fault", 200, True, _sine(10., 120), fault),
                ("gap", 250, True, _sine(10., 120), gap), ("off", 20, False, lambda i: 0., None),
                ("again", 200, True, _sine(10., 120), None)], v=8.)
    engages = [i for i in range(1, len(recs)) if recs[i]["mode"] == angle.MODE_DRIVE and recs[i - 1]["mode"] == angle.MODE_STANDBY]
    assert len(engages) == 4, engages
    for i in engages:
      assert recs[i]["target"] == recs[i - 1]["target"] == round(recs[i - 1]["sas"] * 10), i
      steps = [abs(recs[j + 1]["target"] - recs[j]["target"]) for j in range(i, i + 20) if recs[j + 1]["mode"] == angle.MODE_DRIVE]
      assert max(steps) <= round(angle.MAX_ANGLE_RATE_DEG_S * DT_CTRL * 10) + 1
    assert all(r["ok"] for r in recs if r["mode"] == angle.MODE_DRIVE)

  @pytest.mark.parametrize("v", [8., 12., 25.])
  @pytest.mark.parametrize("share", [0.5, -0.25])
  def test_reported_torque_is_the_eps_output(self, v, share):
    # actuatorsOutput.torque is 0x241 LKAS_EFFECTIVE on the torque path's scale while DRIVE: over the rail (the torque
    # bar's scale) it is the share of the ceiling the EPS delivers, signed; zero while not steering
    ceiling = eps_model.ceiling(v * CV.MS_TO_KPH)
    effective = 4 * round(share * ceiling / 4)   # LKAS_EFFECTIVE's resolution

    def eps(sim, i):
      sim.eps_effective = effective
    recs = run([("idle", 100, False, lambda i: 0., eps), ("engaged", 300, True, lambda i: 0., eps)], v=v)
    rail = float(np.interp(v, *get_steer_rail_schedule(stack_interface(CAR.MAZDA_CX5_2022, car_fw=eps_fw(ANGLE_FW)).CP)))
    drive = [r for r in recs if r["mode"] == angle.MODE_DRIVE]
    assert len(drive) > 100
    assert all(r["torque"] / rail == pytest.approx(effective / ceiling, abs=0.01) for r in drive)
    assert all(r["torque"] == 0. for r in recs if r["mode"] == angle.MODE_STANDBY)


def test_auth_clip_is_reported_not_acted_on():
  # AUTH_CLIP held: carstate reports it after about 0.5 s, DRIVE goes on
  def clip(sim, i):
    sim.auth_clip = True
  recs = run([("engage", 300, True, lambda i: 2., None), ("clip", 100, True, lambda i: 2., clip)])
  clipped = phase(recs, "clip")
  assert all(r["mode"] == angle.MODE_DRIVE and r["ok"] for r in clipped)
  first = next(r["i"] for r in clipped if r["auth_clipped"])
  assert 40 <= first <= 60 and all(r["auth_clipped"] for r in clipped[first:])
  assert not any(r["auth_clipped"] for r in phase(recs, "engage"))


def test_engine_data_mismatch_blocks_drive():
  # carstate hands ENGINE_DATA to the comparison: an EPS reading 2.5 km/h above it (one count beyond the spec's
  # allowance) never gets DRIVE; 1.5 km/h above is fine
  sim = AngleEpsCar()
  sim.speed_offset_kph = angle.SPEED_MISMATCH_KPH + .5
  recs = run([("engaged", 300, True, lambda i: 2., None)], sim=sim)
  assert not any(r["mode"] == angle.MODE_DRIVE for r in recs)
  sim = AngleEpsCar()
  sim.speed_offset_kph = angle.SPEED_MISMATCH_KPH - .5
  recs = run([("engaged", 300, True, lambda i: 2., None)], sim=sim)
  assert any(r["mode"] == angle.MODE_DRIVE for r in recs)


class TestEngineDataLoss:
  """spec22 ERRATA E4: 0x202 ENGINE_DATA is the EPS's speed source and the panda's. When it stops while DRIVE is steady
  and the car accelerates, the panda's age gate (MAZDA_ANGLE_SPEED_MAX_AGE, 50 ms) ends DRIVE even for a sender that
  ignores it; the car port's own path is CANParser's timeout -> canValid False -> selfdrived's canError (immediate
  disable, modelled here as latActive following the previous carState's canValid) -> STANDBY."""

  @staticmethod
  def _run(v, accel, compliant):
    def lose(sim, i):
      sim.engine_data_lost = True
      sim.state["v"] = v + accel * (i + 1) * DT_CTRL

    def lat(recs):
      return not compliant or not recs or recs[-1]["can_valid"]
    recs = run([("engage", 300, True, lambda i: 2., None), ("lost", 300, lat, lambda i: 2., lose)], v=v)
    engage, lost = phase(recs, "engage"), phase(recs, "lost")
    assert engage[-1]["mode"] == angle.MODE_DRIVE and engage[-1]["ok"]
    t0 = engage[-1]["t_us"]   # the last 0x202 went out with this frame
    last_drive = max((r["t_us"] for r in lost if r["mode"] == angle.MODE_DRIVE and r["ok"]), default=t0)
    can_invalid = next((r["t_us"] for r in lost if not r["can_valid"]), None)
    return (last_drive - t0) / 1e3, None if can_invalid is None else (can_invalid - t0) / 1e3, lost

  @pytest.mark.parametrize("v, accel", [(10., 4.), (30., 2.)])
  def test_panda_ends_drive_within_its_age(self, v, accel):
    # a sender that keeps DRIVE on a dead 0x202: the panda's own gate, about 50 ms (1-2 s without it)
    passed_ms, _, lost = self._run(v, accel, compliant=False)
    assert 40. <= passed_ms <= 50., passed_ms
    assert not any(r["mode"] == angle.MODE_DRIVE and r["ok"] for r in lost[10:])

  @pytest.mark.parametrize("v, accel", [(10., 4.), (30., 2.)])
  def test_car_port_drops_to_standby(self, v, accel):
    # the car port's own reaction, measured: canValid falls about 150 ms after the last 0x202 and lateral ends on
    # the next frame; before that the panda's gate has already refused a DRIVE, and the sender's drop on a
    # refusal puts it in STANDBY at about 60 ms. STANDBY at the wheel keeps passing.
    passed_ms, invalid_ms, lost = self._run(v, accel, compliant=True)
    t_lost = lost[0]["t_us"] - 10_000
    standby_ms = (next(r for r in lost if r["mode"] == angle.MODE_STANDBY)["t_us"] - t_lost) / 1e3
    lat_off_ms = (next(r for r in lost if not r["lat"])["t_us"] - t_lost) / 1e3
    assert invalid_ms is not None and 100. <= invalid_ms <= 200., invalid_ms
    assert lat_off_ms == invalid_ms + 10.
    assert passed_ms <= 50. and standby_ms <= 70.
    assert all(r["ok"] for r in lost if r["mode"] == angle.MODE_STANDBY and r["lat"])


class TestFaultHolds:
  """P1: the angle EPS's temporary fault against controlsd's latActive gating (zoompilot-research
  eps_angle/openpilot_side/fault_loop.py). controlsd clears latActive on the previous carState's steerFaultTemporary,
  so a fault counted on latActive pulsed (10 of 600 frames in 5 pulses with the EPS silent)."""

  def test_silent_eps_fault_holds(self):
    sim = AngleEpsCar()
    recs = run([("engage", 400, True, lambda i: 2., None),
                ("silent", 600, True, lambda i: 2., lambda s, i: setattr(s, "silent", True))], sim=sim, controlsd=True)
    silent = phase(recs, "silent")
    first = next(r["i"] for r in silent if r["fault_temp"])
    assert 99 <= first <= 112
    # held from there on, while latActive is off and the sender stays in STANDBY at the wheel, which the panda passes
    assert all(r["fault_temp"] for r in silent[first:])
    assert not any(r["lat"] for r in silent[first + 1:])
    assert all(r["mode"] == angle.MODE_STANDBY and r["ok"] for r in silent)

  def test_fault_clears_when_the_eps_is_back(self):
    def gap(s, i):
      s.silent = i < 300
    recs = run([("engage", 400, True, lambda i: 2., None), ("gap", 900, True, lambda i: 2., gap)], controlsd=True)
    g = phase(recs, "gap")
    assert all(r["fault_temp"] for r in g[110:300])
    back = next(r["i"] for r in g[300:] if not r["fault_temp"])
    # the EPS answers the STANDBY the sender kept sending: a new run, armed and the reference estimated again, then
    # the fault clears (5 s window while only the estimate is pending), latActive returns and DRIVE follows
    assert back < 300 + 200
    assert any(r["mode"] == angle.MODE_DRIVE for r in g[back:])
    assert not any(r["fault_temp"] for r in g[back:])

  def test_reference_check_fault_holds(self):
    sim = AngleEpsCar()
    sim.theta_offset = 2.
    recs = run([("x", 600, True, lambda i: 0., None)], sim=sim, controlsd=True)
    first = next(i for i, r in enumerate(recs) if r["fault_temp"])
    assert all(r["fault_temp"] for r in recs[first:])

  def test_controlsd_pause_is_not_a_fault(self):
    # lateral wanted and the panda engaged, but controlsd keeps latActive off (blinker pause): the sender sends STANDBY by
    # choice, the EPS is ready, nothing is raised
    sim = AngleEpsCar()
    recs = run([("engage", 400, True, lambda i: 2., None)], sim=sim, controlsd=True)
    assert not any(r["fault_temp"] for r in recs)
    recs = run([("paused", 800, True, lambda i: 2., None)], sim=sim, controlsd=True, pause=lambda i: 200 <= i < 700)
    paused = recs[205:700]
    assert all(r["mode"] == angle.MODE_STANDBY and not r["lat"] for r in paused)
    assert not any(r["fault_temp"] for r in recs)

  def test_fault_class(self):
    # rev 2.5 item 6: the class of the angle path's fault, for openpilot's alert choice. Indefinite causes are never
    # self-clearing (a silent EPS: NO_TELEMETRY; the reference check: REF_CHECK); a storm of call gaps is CALL_GAP and
    # self-clearing, but only for ANGLE_REF_PENDING_ALERT_T of not-ready, then indefinite too
    sim = AngleEpsCar()
    recs = run([("engage", 400, True, lambda i: 2., None),
                ("silent", 300, True, lambda i: 2., lambda s, i: setattr(s, "silent", True))], sim=sim, controlsd=True)
    faulted = [r for r in phase(recs, "silent") if r["fault_temp"]]
    assert faulted and all(r["fault_cause"] == angle.Cause.NO_TELEMETRY and not r["self_clearing"] for r in faulted)
    assert all(r["fault_cause"] == angle.Cause.NONE and not r["self_clearing"] for r in recs if not r["fault_temp"])
    sim = AngleEpsCar()
    sim.theta_offset = 2.
    recs = run([("x", 600, True, lambda i: 0., None)], sim=sim, controlsd=True)
    faulted = [r for r in recs if r["fault_temp"]]
    assert faulted and not any(r["self_clearing"] for r in faulted)
    assert {r["fault_cause"] for r in faulted} <= {angle.Cause.REF_CHECK, angle.Cause.REF_PENDING}
    sim = AngleEpsCar()
    recs = run([("engage", 400, True, lambda i: 2., None),
                ("storm", 800, True, lambda i: 2., lambda s, i: setattr(s, "gap_storm", True))], sim=sim, controlsd=True)
    storm = phase(recs, "storm")
    first = next(r["i"] for r in storm if r["fault_temp"])
    assert 99 <= first <= 112 and all(r["fault_temp"] and r["fault_cause"] == angle.Cause.CALL_GAP for r in storm[first:])
    assert all(r["self_clearing"] for r in storm[first:490]) and not any(r["self_clearing"] for r in storm[510:])
    assert not any(r["fault_perm"] for r in storm)

  def test_disengaged_is_not_a_fault(self):
    # the panda not letting openpilot own 0x243: the EPS is silent by design, no frame of openpilot's is returned
    recs = run([("engage", 400, True, lambda i: 2., None), ("off", 600, False, lambda i: 2., None)], controlsd=True)
    assert not any(r["fault_temp"] for r in recs)


def _angle_state(CS):
  """CarState's angle attributes and the feedback's, as plain values (objects by their own plain attributes)."""
  def plain(o, depth=0):
    if isinstance(o, (bool, int, float, str, bytes, type(None))):
      return o
    if isinstance(o, (list, tuple)):
      return tuple(plain(x, depth + 1) for x in o)
    if isinstance(o, dict):
      return tuple(sorted((str(k), plain(v, depth + 1)) for k, v in o.items()))
    if hasattr(o, "__dict__") and depth < 3:
      return plain(vars(o), depth + 1)
    return repr(type(o))
  keys = sorted(k for k in vars(CS) if "angle" in k or k in ("eps_speed", "sas_deg"))
  return keys, plain({k: vars(CS)[k] for k in keys})


def test_controller_writes_nothing_into_carstate():
  # P6: the angle controller's state stays in the controller; carstate's angle attributes (and the feedback) are the bus
  from opendbc.car.mazda import carcontroller
  seen = []
  orig = carcontroller.CarController.update

  def update(self, CC, CC_SP, CS, now_nanos):
    before = _angle_state(CS)
    r = orig(self, CC, CC_SP, CS, now_nanos)
    seen.append(before == _angle_state(CS) and not hasattr(CS, "angle_cause"))
    return r
  carcontroller.CarController.update = update
  try:
    run([("engage", 300, True, _sine(5., 100), None), ("off", 50, False, lambda i: 0., None)])
  finally:
    carcontroller.CarController.update = orig
  assert len(seen) == 350 and all(seen)


def stop_and_go(sim=None, pull_setup=None):
  """Owner refinement 2026-12-07: engaged at 8 m/s, brake to a stop at 2 m/s^2, 3 s stopped, pull away at 1.5 m/s^2 while
  the plan asks for a turn from the first frame (30 deg/s up to 90 deg). controlsd gates latActive (steerAtStandstill
  False, minSteerSpeed 0: off at |vEgo| <= 0.3 m/s); the stand-in models the stock LKAS gate (closed below 0.5 km/h,
  open again after 750 ticks, 3.0 s, at 1.0 km/h or more, or seed_n ticks with revision 2.5's seed)."""
  def ramp(v, dv, lim):
    return min(v + dv, lim) if dv > 0 else max(v + dv, lim)

  def pull(s, i):
    s.state.update(v=ramp(s.state["v"], 0.015, 12.))
    if pull_setup is not None:
      pull_setup(s, i)
  sim = sim or AngleEpsCar()
  recs = run([("cruise", 400, True, lambda i: 3. * math.sin(i / 50.), None),
              ("brake", 500, True, lambda i: 0., lambda s, i: s.state.update(v=ramp(s.state["v"], -0.02, 0.))),
              ("stopped", 300, True, lambda i: 0., lambda s, i: s.state.update(v=0.)),
              ("pull", 1500, True, lambda i: min(i * 0.3, 90.), pull)],
             v=8., sim=sim, controlsd=True)
  return sim, recs


def seeded(n):
  sim = AngleEpsCar()
  sim.seed_n = n
  return sim


class TestStopAndGo:
  def test_fast_pull_away_is_quiet(self):
    # lead 2026-12-07: the stock engage gate after a stop (STOCK_INHIBIT, LKAS_BLOCK, then silence) never raises the
    # fault, even pulling away hard enough (3 m/s^2) to pass the alert speed inside the gate's 3 s
    def ramp(v, dv, lim):
      return min(v + dv, lim) if dv > 0 else max(v + dv, lim)
    sim = AngleEpsCar()
    recs = run([("cruise", 400, True, lambda i: 2., None),
                ("brake", 500, True, lambda i: 0., lambda s, i: s.state.update(v=ramp(s.state["v"], -0.03, 0.))),
                ("stopped", 300, True, lambda i: 0., None),
                ("pull", 1000, True, lambda i: 5., lambda s, i: s.state.update(v=ramp(s.state["v"], 0.03, 20.)))],
               v=12., sim=sim, controlsd=True)
    pull = phase(recs, "pull")
    assert any(r["lat"] and not r["eps_armed"] and r["v_ego"] >= 12. * 0.44704 for r in pull)
    assert not any(r["fault_temp"] for r in recs)
    assert any(r["mode"] == angle.MODE_DRIVE for r in pull) and sim.drive_unarmed == 0

  @pytest.mark.parametrize("exit_s,pressed,fault", [(2.0, True, False), (6.0, True, False), (2.0, False, True), (8.0, False, True)])
  def test_road_speed_stock_exit(self, exit_s, pressed, fault):
    # a stock exit at road speed (state 3 while its cause lasts, then stock's 3 s debounce: the seed never applies, the
    # stop latch is clear). A driver override (steeringPressed through it) is quiet: the 3.5 s run from the last press.
    # One with no cause on the bus (the 0x211 bits) is the fault 3.5 s from its onset + the 1 s alert, as the torque path
    # alerts a road-speed block
    sim = seeded(125)
    n = int(exit_s * 100)

    def exit_(s, i):
      s.stock_exit = i < n
      s.state["driver_torque"] = 400 if pressed and i < n else 0
    recs = run([("engage", 400, True, lambda i: 2., None), ("exit", n + 800, True, lambda i: 2., exit_)], sim=sim, controlsd=True)
    ex = phase(recs, "exit")
    assert any(r["fault_temp"] for r in ex) == fault
    if fault:
      first = next(r["i"] for r in ex if r["fault_temp"])
      assert 350 + 99 <= first <= 350 + 112
    assert ex[-1]["mode"] == angle.MODE_DRIVE and not ex[-1]["fault_temp"] and sim.seeds == 0

  @pytest.mark.parametrize("track_clear,lane_keep", [(False, True), (True, True), (True, False)])
  def test_road_speed_block_with_track_state(self, track_clear, lane_keep):
    # 0x241 LKAS_BLOCK read with TRACK_STATE, as the torque path reads it: a standby (TRACK_STATE set) that began rolling
    # with nothing on the bus to explain it is the fault 3.5 s from its onset + the 1 s alert (test_road_speed_stock_exit);
    # a block with TRACK_STATE clear (states 4, 5, 7: the EPS engaged but refusing, or faulted) is no stock gate, so an
    # EPS silent through it raises the fault after the 1 s alert alone. With the car's own lane keep off the block is the
    # EPS's by design, as on the torque path: no fault at all, through the setting's return and the re-arm
    sim = seeded(125)

    def exit_(s, i):
      s.stock_exit = s.silent = i < 800
      s.track_clear = track_clear
      s.state["lane_keep"] = lane_keep or i >= 800
    recs = run([("engage", 400, True, lambda i: 2., None), ("exit", 1600, True, lambda i: 2., exit_)], sim=sim, controlsd=True)
    ex = phase(recs, "exit")
    assert ex[-1]["mode"] == angle.MODE_DRIVE and not ex[-1]["fault_temp"]
    if not lane_keep:
      assert not any(r["fault_temp"] for r in ex)
      return
    first = next(r["i"] for r in ex if r["fault_temp"])
    lo, hi = (99, 112) if track_clear else (350 + 99, 350 + 112)
    assert lo <= first <= hi, first

  @pytest.mark.parametrize("seed_n,lo,hi", [(750, 3.0, 4.0), (125, 0.5, 1.5), (25, 0.1, 1.0)])
  def test_stop_and_go(self, seed_n, lo, hi):
    # revision 2.5: the stand-in's engage seed at seed_n ticks (125 on cal_fd_r5 / cal_target_r5, 25 the bound, 750 off)
    sim, recs = stop_and_go(seeded(seed_n))
    assert sim.seeds == (seed_n < AngleEpsCar.GATE_TICKS)
    # nothing refused by the panda, no DRIVE the EPS was not armed for, no fault, from the stop to the pull-away
    assert all(r["ok"] for r in recs) and sim.drive_unarmed == 0
    assert not any(r["fault_temp"] or r["fault_perm"] for r in recs)
    brake = phase(recs, "brake")
    off = next(r["i"] for r in brake if not r["lat"])
    # (controlsd sees the previous carState)
    assert brake[off - 2]["v_ego"] > 0.3 >= brake[off - 1]["v_ego"] and not brake[off - 1]["standstill"]
    # latActive dropping at the stop: STANDBY at the wheel from the next frame on, through the stop
    assert all(r["mode"] == angle.MODE_STANDBY and abs(r["target"] / 10. - r["sas"]) <= 0.1 for r in brake[off + 1:])
    assert all(r["mode"] == angle.MODE_STANDBY for r in phase(recs, "stopped"))
    pull = phase(recs, "pull")
    i03 = next(r["i"] for r in pull if r["v_ego"] > 0.3)
    drive = next(r["i"] for r in pull if r["mode"] == angle.MODE_DRIVE)
    steer = next(r["i"] for r in pull if r["eps_drive"] and r["reason"] == Reason.STEERING)
    # re-armed through STANDBY (a new run, armed on the frames before), DRIVE from the measured angle
    assert sim.runs == 2
    assert all(r["mode"] == angle.MODE_STANDBY for r in pull[:drive])
    assert all(r["eps_armed"] for r in pull[drive - angle.STANDBY_HOLD_FRAMES:drive])
    assert abs(pull[drive]["target"] / 10. - pull[drive]["sas"]) <= 0.1
    # 0.3 m/s to the EPS steering: the gate's seed_n ticks at 1 km/h (3.0 s stock), then the re-arm (rev25 stopgo25.py:
    # 0.74 / 1.14 / 3.64 s for 25 / 125 / 750)
    assert lo <= (steer - i03) * DT_CTRL <= hi
    assert all(r["mode"] == angle.MODE_DRIVE for r in pull[drive:])

  @pytest.mark.parametrize("case", ["first_after_ignition", "permit_off", "stock_frame"])
  def test_seed_conditions_keep_stock_debounce(self, case):
    # the seed needs the stop latch (a drop-out at a stop; not the first engagement after ignition), the permit
    # (calibration valid, no fault, reference latched) and the last K 0x243 angle frames: without any one, stock's 3.0 s
    def ramp(v, dv, lim):
      return min(v + dv, lim) if dv > 0 else max(v + dv, lim)
    sim = seeded(125)
    if case == "first_after_ignition":
      sim.gate_open = sim.seed_stop = False
      recs = run([("stopped", 300, True, lambda i: 0., None),
                  ("pull", 1500, True, lambda i: 5., lambda s, i: s.state.update(v=ramp(s.state["v"], 0.015, 12.)))],
                 v=0., sim=sim, controlsd=True)
    elif case == "permit_off":
      sim.cal_valid = False
      _, recs = stop_and_go(sim)
    else:
      # the EPS not taking angle frames through the debounce (stock frames: the camera's, forwarded): the history of K
      # frames never fills while the counter is below 750 - N, so no seed (one stock frame only delays it: the routine
      # may seed on any qualifying tick while the counter is below 750 - N)
      def refuse(s, i):
        s.seed_frames = s.seed_frames if s.gate_open else 0
      _, recs = stop_and_go(sim, pull_setup=refuse)
    pull = phase(recs, "pull")
    i1k = next(r["i"] for r in pull if r["v_ego"] >= 1. / 3.6)
    steer = next(r["i"] for r in pull if r["eps_drive"] and r["reason"] == Reason.STEERING)
    assert sim.seeds == 0 and 3.0 <= (steer - i1k) * DT_CTRL <= 4.0
    assert not any(r["fault_temp"] or r["fault_perm"] for r in recs)

  def test_fault_follows_the_gate_not_a_model_of_it(self):
    # the quiet window ends when LKAS_BLOCK clears, not 3.5 s after 1 km/h: a seeded gate (0.5 s) that opens onto an EPS
    # that stays silent raises the fault 1 s later, as soon as the car is at the alert speed (3 m/s^2 pull-away)
    def ramp(v, dv, lim):
      return min(v + dv, lim) if dv > 0 else max(v + dv, lim)

    def pull(s, i):
      s.state.update(v=ramp(s.state["v"], 0.03, 20.))
      s.silent = s.silent or s.gate_open
    sim = seeded(125)
    recs = run([("cruise", 400, True, lambda i: 2., None),
                ("brake", 500, True, lambda i: 0., lambda s, i: s.state.update(v=ramp(s.state["v"], -0.03, 0.))),
                ("stopped", 300, True, lambda i: 0., None),
                ("pull", 600, True, lambda i: 2., pull)], v=12., sim=sim, controlsd=True)
    p = phase(recs, "pull")
    i03 = next(r["i"] for r in p if r["v_ego"] > 0.3)
    first = next(r["i"] for r in p if r["fault_temp"])
    alert_speed = next(r["i"] for r in p if r["v_ego"] >= 12. * 0.44704)
    assert sim.seeds == 1 and first == alert_speed and (first - i03) * DT_CTRL < 2.

  @pytest.mark.parametrize("seed_n", [25, 125, 750])
  def test_block_from_a_stop_is_quiet_however_long(self, seed_n):
    # the fault follows the bus, not a model of the gate: a block that began at a stop is the engage debounce, however
    # long it lasts below road speed (here the camera's fields keep it closed for 8 s of creeping at 5 m/s) and whatever
    # seed_n is; then the pull-away to 12 m/s with stock's 3 s debounce, most of it above the alert speed
    def hold(s, i):
      s.stock_exit = i < 800
      if i < 800:
        s.state["v"] = min(s.state["v"], 5.)
    sim, recs = stop_and_go(seeded(seed_n), pull_setup=hold)
    pull = phase(recs, "pull")
    assert any(r["v_ego"] >= 12. * 0.44704 and not r["eps_drive"] for r in pull)
    assert not any(r["fault_temp"] or r["fault_perm"] for r in recs)
    assert any(r["mode"] == angle.MODE_DRIVE for r in pull[800:])

  @pytest.mark.parametrize("accel", [2.5, 4.])
  def test_pull_away_never_trips_the_road_bound(self, accel):
    # stock's 3 s debounce from 1 km/h (no seed) under a hard pull-away to 25 m/s: the gate opens before the inhibit has
    # lasted ANGLE_STOCK_GATE_T at road speed, so nothing counts
    def pull(s, i):
      s.state["v"] = min(s.state["v"] + accel * DT_CTRL, 25.)
    sim = AngleEpsCar()
    recs = run([("cruise", 400, True, lambda i: 2., None), ("brake", 500, True, lambda i: 0., lambda s, i: s.state.update(v=0.)),
                ("pull", 1000, True, lambda i: 2., pull)], v=12., sim=sim, controlsd=True)
    p = phase(recs, "pull")
    assert not any(r["fault_temp"] or r["fault_perm"] for r in recs)
    assert any(r["v_ego"] >= 12. * 0.44704 and not r["eps_drive"] for r in p)
    assert p[-1]["mode"] == angle.MODE_DRIVE

  def test_stuck_inhibit_from_a_stop_faults_at_road_speed(self):
    # review finding 6: the EPS stays in its standby after a pull-away (the gate never reopens) while openpilot owns
    # lateral: once the inhibit has lasted ANGLE_STOCK_GATE_T at the alert speed or above, it counts (+ the 1 s alert)
    def hold(s, i):
      s.stock_exit = True
    sim, recs = stop_and_go(AngleEpsCar(), pull_setup=hold)
    pull = phase(recs, "pull")
    assert all(r["mode"] == angle.MODE_STANDBY for r in pull)
    at_speed = next(r["i"] for r in pull if r["v_ego"] >= 12. * 0.44704)
    first = next(r["i"] for r in pull if r["fault_temp"])
    assert at_speed + 350 + 99 <= first <= at_speed + 350 + 112, (at_speed, first)
    assert pull[first]["fault_cause"] == angle.Cause.NO_TELEMETRY and not pull[first]["self_clearing"]


class TestCeilingStep:
  """Review item F (route 00000156 t=898.0): the lateral-accel ceiling falls with the speed, and a target held at it (a plan
  past it, or THETA followed through a driver override beyond it) must walk down at the jerk step, never jump: the panda
  checks the step from its last target on every frame. Random speed profiles, steps in the speed signal included, through
  the sender and the panda's own checks: no DRIVE frame is ever refused."""

  @staticmethod
  def _profile(seed):
    rng = np.random.default_rng(seed)
    n = 1500
    v = float(rng.uniform(6., 25.))
    vs, accel = [], 0.
    for i in range(n):
      if i % 100 == 0:
        accel = float(rng.uniform(-2., 3.))
      v += accel * DT_CTRL
      if rng.random() < 0.05:
        v += float(rng.choice([-1., 1.]) * rng.uniform(0.03, 0.12))   # a step in the speed signal
      v = float(np.clip(v, 5.5, 32.))
      vs.append(v)
    sign = float(rng.choice([-1., 1.]))
    # the plan past the ceiling, then a driver override holding the wheel past it while the speed rises, then the plan again
    over = [(int(rng.integers(300, 700)), int(rng.integers(150, 400)))]
    return vs, sign, over

  @pytest.mark.parametrize("seed", range(12))
  def test_no_refused_drive_frame(self, seed):
    vs, sign, over = self._profile(seed)
    sim = AngleEpsCar()
    (o0, olen), = over

    def setup(s, i):
      s.state["v"] = vs[i]
      s.override_wheel = sign * 300. if o0 <= i < o0 + olen else None
    recs = run([("x", len(vs), True, lambda i: sign * 300., setup)], sim=sim, v=vs[0])
    drive = [r for r in recs if r["mode"] == angle.MODE_DRIVE]
    refused = [(r["i"], r["target"], r["v_ego"]) for r in drive if not r["ok"]]
    assert not refused, refused[:5]
    assert len(drive) > 800 and sim.drive_unarmed == 0
    assert any(r["reason"] == Reason.AUTHORITY_ZERO and r["mode"] == angle.MODE_DRIVE for r in recs)


class TestQuickResume:
  """Review finding 3: a short break in DRIVE (here telemetry pairs lost on the bus, a counter jump the one-skip rule
  does not cover) re-enters through STANDBY as before, but with the engage fade shortened in proportion to the break."""

  PLAN = staticmethod(_sine(5., 300))

  def _run(self, setup, v=25., refused=0):
    sim = AngleEpsCar()
    recs = run([("engage", 600, True, self.PLAN, None), ("break", 400, True, self.PLAN, setup)], sim=sim, v=v)
    brk = phase(recs, "break")
    # (a telemetry silence past the panda's 36 ms but inside the car side's 100 ms host age: the panda refuses the DRIVE
    # frames in between, and the refusal ends DRIVE here too; see FB_HOST_MAX_AGE_S)
    assert sum(not r["ok"] for r in brk) == refused and sim.drive_unarmed == 0
    assert all(r["ok"] for r in brk if r["mode"] == angle.MODE_STANDBY)
    assert all(r["mode"] == angle.MODE_DRIVE for r in brk[:145])
    s0 = next(r["i"] for r in brk if r["mode"] == angle.MODE_STANDBY)
    back = next(r["i"] for r in brk[s0:] if r["mode"] == angle.MODE_DRIVE)
    # panda's and the spec's re-entry: STANDBY at the wheel, and the first DRIVE target is the last STANDBY target
    assert brk[back]["target"] == brk[back - 1]["target"]
    assert abs(brk[back - 1]["target"] / 10. - brk[back - 1]["sas"]) <= 0.1
    return sim, brk, s0, back

  def test_counter_jump_resumes_with_a_short_fade(self):
    # two pairs lost at the sine's steepest point: the panda's 36 ms window runs out, DRIVE drops, the plan moves on
    def setup(s, i):
      if i == 148:
        s.lose = 2
    sim, brk, s0, back = self._run(setup)
    assert back - s0 <= 12 and sim.runs == 1
    assert brk[back]["fade_s"] < 0.5 * angle_legacy.ENGAGE_FADE_S
    # the resume's fade is a cap: sizing it again on the frames after never takes it past ENGAGE_FADE_S x gap / RESUME_WINDOW_S
    assert max(r["fade_s"] for r in brk[back:back + 60]) == pytest.approx(0.4, abs=0.06)
    # back on the plan 0.4 s after the re-entry (the full fade would still be a quarter of the way there)
    assert max(abs(r["target"] / 10. - r["desired"]) for r in brk[back + 40:back + 125]) <= 0.3
    assert not any(r["fault_temp"] for r in brk)

  def test_long_break_takes_the_sized_fade(self):
    def setup(s, i):
      if i == 148:
        s.lose = 30
    _, brk, s0, back = self._run(setup, refused=1)
    assert (back - s0) * DT_CTRL > angle_legacy.RESUME_WINDOW_S
    # no quick resume: the fade is the one the gap needs, as on any engage: 4.7 deg at 25 m/s at the re-entry (0.93 s), then
    # as much as the plan moving away asks for, the full fade at most
    assert brk[back]["fade_s"] == pytest.approx(0.93, abs=0.05)
    assert 1.0 <= max(r["fade_s"] for r in brk[back:]) <= 1.25

  def test_new_run_takes_the_sized_fade(self):
    # a call gap of a few frames: the EPS starts a new run (counter 0), re-arms, and DRIVE comes back with the fade a fresh engage gets
    def setup(s, i):
      s.silent = 148 <= i < 151
    sim, brk, s0, back = self._run(setup)
    assert sim.runs == 2 and (back - s0) * DT_CTRL <= angle_legacy.RESUME_WINDOW_S
    # 2.3 deg at 25 m/s at the re-entry (0.46 s), growing with the plan past the 0.4 s a quick resume would be capped at
    assert brk[back]["fade_s"] == pytest.approx(0.46, abs=0.05)
    assert 1.0 <= max(r["fade_s"] for r in brk[back:]) <= 1.25


class TestLkaSetting:
  """The car's own lane keep (CAM_SETTINGS) switched off while angle steering at road speed: the EPS goes to stock standby
  by design and stockLkasOff is the message. As on the torque path (update_lkas_state), no steerFaultTemporary for it."""

  @staticmethod
  def _off(back_at=None):
    def setup(s, i):
      off = back_at is None or i < back_at
      s.state["lane_keep"] = not off   # CAM_SETTINGS intervention bits clear: invalidLkasSetting
      s.stock_exit = off               # the EPS leaves state 6 (standby, TRACK_STATE): no telemetry
    return setup

  def test_lka_off_is_no_fault(self):
    recs = run([("engage", 400, True, lambda i: 2., None), ("lka_off", 800, True, lambda i: 2., self._off())], v=20.)
    off = phase(recs, "lka_off")
    assert all(r["mode"] == angle.MODE_STANDBY for r in off[10:])
    assert not any(r["fault_temp"] for r in off)

  def test_lka_back_on_rearms_without_fault(self):
    # the setting returns after 8 s: the EPS's 3 s re-arm (stock's debounce), a new run, DRIVE again, no fault throughout
    sim = AngleEpsCar()
    recs = run([("engage", 400, True, lambda i: 2., None), ("lka", 2000, True, lambda i: 2., self._off(back_at=800))],
               v=20., sim=sim, controlsd=True)
    lka = phase(recs, "lka")
    assert not any(r["fault_temp"] or r["fault_perm"] for r in lka)
    assert lka[-1]["mode"] == angle.MODE_DRIVE and sim.runs == 2 and sim.drive_unarmed == 0

  def test_no_telemetry_with_lka_on_still_faults(self):
    # the same stock exit and silence with the setting on: the fault 3.5 s from its onset + the 1 s alert, as before
    def setup(s, i):
      s.stock_exit = True
    recs = run([("engage", 400, True, lambda i: 2., None), ("exit", 800, True, lambda i: 2., setup)], v=20.)
    ex = phase(recs, "exit")
    first = next(r["i"] for r in ex if r["fault_temp"])
    assert 350 + 99 <= first <= 350 + 112
    assert ex[first]["fault_cause"] == angle.Cause.NO_TELEMETRY and not ex[first]["self_clearing"]


class TestSteeringPressed:
  """steeringPressed on the angle EPS is the torque path's rule since 2026-12-10: 15 counts of 0x240, 5 frames
  (values.py; it was 0.5 s over 15 counts and missed two of five lane-change nudges on route 0000016a)."""

  DRIVE3 = json.load(open(os.path.join(os.path.dirname(__file__), "mazda_angle_drive3_windows.json")))

  def _run(self, torque, n=300):
    def setup(s, i):
      s.state["driver_torque"] = torque(i)
    return run([("x", n, True, lambda i: 0., setup)], controlsd=True)

  def test_same_rule_as_the_torque_path(self):
    # frame by frame against CarStateBase.update_steering_pressed on the same torque
    def tq(i):
      return (0, 25, 14, -30, 16, 0, -16, 15)[(i // 7) % 8] if i > 20 else 0
    recs = self._run(tq)
    cnt, want = 0, []
    for i in range(len(recs)):
      cnt = min(max(cnt + (1 if abs(tq(i)) > LKAS_LIMITS.STEER_THRESHOLD else -1), 0), 11)
      want.append(cnt > 5)
    got = [r["pressed"] for r in recs]
    lag = next(k for k in range(4) if got[k:] == want[:len(want) - k])   # the simulated bus delivers the torque a frame or two late
    assert lag <= 2 and any(got)

  def test_short_runs_are_not_presses(self):
    # the longest strictly hands-off run over 15 counts in 23 h is 40 ms
    recs = self._run(lambda i: 25 if 50 <= i < 54 else 0)
    assert not any(r["pressed"] for r in recs)
    # 15 counts itself is not over the threshold, however long
    assert not any(r["pressed"] for r in self._run(lambda i: 15 if i >= 50 else 0))

  @pytest.mark.parametrize("sign", [1, -1])
  def test_press_and_release(self, sign):
    recs = self._run(lambda i: sign * 25 if 50 <= i < 200 else 0)
    on = next(r["i"] for r in recs if r["pressed"])
    assert 50 + 5 <= on <= 50 + 8
    off = next(r["i"] for r in recs[on:] if not r["pressed"])
    assert 200 + 5 <= off <= 200 + 8

  @pytest.mark.parametrize("window", DRIVE3["torque"], ids=lambda w: f"t{w['t_start']}")
  def test_logged_nudges_are_presses(self, window):
    # route 0000016a t=87.0 and 280.1 s: 0.44 s over 15 counts each, missed by the 0.5 s rule. Pressed within 0.2 s of the
    # torque first passing 15 counts (the second sits on 15/16 for 0.1 s first), with the torque toward the blinker, and
    # for well over one 20 Hz sample of the desire helper
    tq = window["torque"]
    recs = self._run(lambda i: tq[i - 50] if 50 <= i < 50 + len(tq) else 0, n=200)
    over = 50 + next(k for k, x in enumerate(tq) if abs(x) > 15)
    on = next(r["i"] for r in recs if r["pressed"])
    assert on - over <= 20
    assert sum(r["pressed"] for r in recs) >= 30
    assert all(tq[r["i"] - 50] < 0 for r in recs if r["pressed"] and 50 <= r["i"] < 50 + len(tq))   # right


class TestHandsOnWiring:
  """The sender's monitors are gated on the sustained hand on the wheel (angle.HandsOn), not on carState.steeringPressed."""

  def _run(self, monkeypatch, torque):
    seen = []
    real = angle_legacy.LegacyAngleSender.update

    def spy(self, lat_active, desired_deg, wheel_deg, v_ego_raw, fb, drive_rejected, hands_on=False, *a, **kw):
      seen.append(hands_on)
      return real(self, lat_active, desired_deg, wheel_deg, v_ego_raw, fb, drive_rejected, hands_on, *a, **kw)
    monkeypatch.setattr(angle_legacy.LegacyAngleSender, "update", spy)

    def setup(s, i):
      s.state["driver_torque"] = torque(i)
    return run([("x", 400, True, lambda i: 0., setup)], controlsd=True), seen

  def test_blips_press_but_are_not_hands_on(self, monkeypatch):
    # 16 counts for 60 ms every 0.95 s (the review's case): steeringPressed comes and goes, the monitors' gate never sets
    recs, seen = self._run(monkeypatch, lambda i: 16 if i % 95 < 6 else 0)
    assert len(seen) == len(recs) and any(r["pressed"] for r in recs) and not any(seen)

  def test_a_held_wheel_is_both(self, monkeypatch):
    recs, seen = self._run(monkeypatch, lambda i: 25 if 50 <= i < 250 else 0)
    on = seen.index(True)
    assert 50 + 48 <= on <= 50 + 53 and next(r["i"] for r in recs if r["pressed"]) <= 50 + 8
    assert 250 + 18 <= on + seen[on:].index(False) <= 250 + 23


class _MutedBus(AngleEpsCar):
  """The car's bus silent (a bus-off) for frames in mute: nothing received, the controller keeps packing frames."""

  def __init__(self, mute):
    super().__init__()
    self.mute = mute

  def can(self):
    msgs = super().can()
    return [] if self.frame in self.mute else msgs


class TestSenderCounter:
  """SenderCheck's counter rule on the whole stack (CarController's own counter, carstate, the panda)."""

  def test_healthy_stack_never_trips(self):
    # start, steering, and a 0.5 s bus-off in the middle: the read-back is of the frame packed, whose counter moves once
    # per call whatever the bus did
    sim = _MutedBus(mute=range(500, 550))
    recs = run([("engage", 400, True, _sine(5., 200), None), ("busoff", 600, True, _sine(5., 200), None)], sim=sim)
    assert not any(r["cause"] == angle.Cause.SENDER_CHECK or r["sender_trips"] for r in recs)
    ctrs = [r["frame"]["ctr"] for r in recs]
    assert all(b == (a + 1) % 16 for a, b in zip(ctrs, ctrs[1:], strict=False))

  @pytest.mark.parametrize("bug", ["skip", "repeat"])
  def test_counter_bug_is_a_sender_fault(self, monkeypatch, bug):
    # negative control: a packer whose counter skips one (or repeats one) once, mid-drive. The frame goes out (the EPS never
    # checks a skip; a repeat is the panda's to refuse), the next frame is STANDBY, Cause.SENDER_CHECK, not permanent, and
    # DRIVE comes back after the block
    from opendbc.car.mazda import mazdacan
    real = mazdacan.create_angle_control
    calls = [0]

    def packer(p, frame, mode, target):
      calls[0] += 1
      if calls[0] >= 300:
        frame += 1 if bug == "skip" else -1
      return real(p, frame, mode, target)

    monkeypatch.setattr(mazdacan, "create_angle_control", packer)
    recs = run([("engage", 299, True, _sine(5., 200), None), ("bug", 400, True, _sine(5., 200), None)])
    bugged = phase(recs, "bug")
    assert all(r["mode"] == angle.MODE_DRIVE for r in recs[200:299])
    assert bugged[0]["mode"] == angle.MODE_DRIVE and bugged[0]["sender_trips"] == 1 and recs[298]["sender_trips"] == 0
    assert bugged[1]["mode"] == angle.MODE_STANDBY and bugged[1]["fault_temp"] and not bugged[1]["fault_perm"]
    # a skip reaches the EPS as a good frame, so the sender check is the only reaction; a repeat the panda also refuses
    # (and the EPS ignores), so the sender's cause may name that instead
    assert bugged[1]["cause"] == angle.Cause.SENDER_CHECK or bug == "repeat"
    assert all(r["sender_trips"] == 1 for r in bugged)
    # the offset stays one, so the rule sees consecutive counters again and the block runs out
    assert any(r["mode"] == angle.MODE_DRIVE for r in bugged[round(angle_legacy.SENDER_BLOCK_S * 100) + 1:])


def _session_sha(build, cal_id):
  """One fixed session (a fault, lost telemetry, a disengage, a step past the ceiling) for an EPS reporting this pair:
  the sha of every 0x243 sent with the panda's verdict on it, and the DRIVE frames it took."""
  import hashlib
  sim = AngleEpsCar()
  sim.build, sim.cal_id = build, cal_id

  def setup(s, i):
    if i == 300:
      s.inject_fault = True
    if i == 700:
      s.lose = 3
  recs = run([("standby", 300, True, lambda i: 0., None), ("sine", 1500, True, lambda i: 25. * math.sin(i / 80.), setup),
              ("off", 100, False, lambda i: 0., None), ("step", 800, True, lambda i: 200. if i > 100 else 0., None)], sim=sim)
  h = hashlib.sha256()
  for r in recs:
    h.update(r["dat"] + bytes([int(r["ok"]), int(r["panda_lat"])]))
  return h.hexdigest(), sum(r["mode"] == angle.MODE_DRIVE and r["ok"] for r in recs)


class TestListedPairs:
  def test_one_session_for_every_listed_pair(self):
    # adding a pair adds a row to two lists and nothing else: an EPS that reports any listed pair (and nothing on the new
    # fields) gets the same frames and the same verdicts, bit for bit. Measured the same way against mazda.h before
    # build 0x0D was listed: the three older pairs gave this sha there too (the port report)
    # (the pairs that check themselves run the standard path, TestThinPath, and are a session of their own)
    out = {pair: _session_sha(*pair) for pair in angle.FIRMWARES if pair not in angle.THIN_FIRMWARES}
    assert len(set(out.values())) == 1, out
    assert next(iter(out.values()))[1] > 2000

  @pytest.mark.parametrize("build,cal_id", [(0x0D, 0xAC27), (0x0D, 0x19B9), (0x0D, 0xF2CD), (0x0D, 0xB85B), (0x0D, 0x539A), (0x0D, 0xFF17),
                                            (0x0D, 0xB581), (0x0D, 0x62E4), (0x0D, 0x6427), (0x0D, 0xD3D5), (0x0D, 0x4DA6), (0x0D, 0xDAA2),
                                            (0x0D, angle.CAL_ID_R9A ^ 1),
                                            (0x0C, angle.CAL_ID_R9A), (0x0A, 0x4DA6), (0x10, angle.CAL_ID_R9A),
                                            (0x0D, angle.CAL_ID_R9B), (0x0E, angle.CAL_ID_R9B), (0x11, angle.CAL_ID_R9B),
                                            (0x0D, 0x6073), (0x10, 0x6073),   # r9a v12: not listed
                                            # builds 0x0E and 0x0F never shipped: their pairs are void
                                            (0x0E, 0x7228), (0x0E, 0xEF73), (0x0F, angle.CAL_ID_R9B), (0x0F, 0x6073)])
  def test_wrong_or_unknown_pair_never_drives(self, build, cal_id):
    # the trial's earlier CAL_IDs, its swing block (not listed), an older calibration on the new build, the new one on an older build, one bit off, a
    # later build: STANDBY only, a fault the driver sees, for good
    sim = AngleEpsCar()
    sim.build, sim.cal_id = build, cal_id
    recs = run([("x", 400, True, lambda i: 5., None)], sim=sim)
    assert all(r["mode"] == angle.MODE_STANDBY for r in recs)
    # (a build not listed at all, 0x0E, between listed ones: the plain build cause)
    want = (angle.Cause.BUILD_NEW if build > angle.BUILD_IDS[-1] else angle.Cause.CAL_UNKNOWN if build in angle.BUILD_IDS
            else angle.Cause.BUILD)
    assert recs[-1]["cause"] == want and recs[-1]["fault_temp"]


class ThinEpsCar(AngleEpsCar):
  """The stand-in reporting build 0x10's pair (revision 2.8, angle.THIN_FIRMWARES): the EPS checks itself, this side runs
  the standard angle-car path. Its tracking self-check is modelled minimally, after spec27 track_check without its
  excuses: a leaky counter, +1 per STEERING frame with |target - wheel| over TRACK_BAND, -1 inside it, TRACK_FAULT at
  TRACK_N (1.0 s, tc_n 250 ticks). The trip counter is spec27's tc_trips: the first trip of the power cycle is latched
  until a STANDBY, from the TRIPS_MAX-th (TC_TRIPS_MAX 2) FAULT, ARMED 0 and REASON 15 stay on every frame until power-off.
  REASON 9 ANGLE_MISMATCH (raised by a test: the drift check, or the mismatch monitor) drops the reference as the cave
  does: REF_LATCHED 0 from the fault on, and the reference re-latches on a taken frame once the fault is cleared and
  |THETA - 0x082| is within the gate (start_gap), which a fresh latch then passes on the same tick. Its other checks
  are not modelled; a test raises their outcome itself."""

  def __init__(self):
    super().__init__()
    self.build, self.cal_id = angle.BUILD_16, angle.CAL_ID_R9B
    self.blackout = False   # the telemetry is lost on the bus (both frames, every one): the EPS goes on as it was
    # revision 2.8's run-start gate: |THETA - 0x082| over the reference's latch tolerance (a wheel turning fast, 0x082
    # behind). A test sets the gap; over the gate tolerance a DRIVE that is not steering yet gets REASON 6, not latched.
    # 2.25 deg: the firmware's engage gate tolerance from round 4 (REV28R4_REVIEW)
    self.start_gap = 0.
    self.START_TOL = 2.25
    self.ref_dropped = False   # REASON 9 dropped the reference: REF_LATCHED 0 until the gap is within START_TOL
    self.track_ctr = 0
    self.track_trips = 0
    self.TRACK_BAND = 2.
    self.TRACK_N = 100
    self.TRIPS_MAX = 2
    self.lose_closing = False
    self.dropping = False
    self.closings_lost = 0

  def react(self, sends, allowed):
    gated = self.armed and not self.drive and not self.fault and abs(self.start_gap) > self.START_TOL
    super().react(sends, allowed)
    if self.fault and self.fault_reason == Reason.ANGLE_MISMATCH:
      self.ref_dropped = True
    if self.ref_dropped:
      if not self.fault and abs(self.start_gap) <= self.START_TOL:
        self.ref_dropped = False   # re-latched: the base sets REF_LATCHED on the next taken frame
      else:
        self.latched = False
    for (addr, dat, bus), ok in zip(sends, allowed, strict=True):
      if addr != 0x243 or bus != 0 or not ok or self.silent:
        continue
      f = angle.decode_m1(dat)
      if gated and f["mode"] == angle.MODE_DRIVE:
        self.drive, self.armed, self.reason = False, True, Reason.ANGLE_INVALID
      if self.drive and self.reason == Reason.STEERING and not self.fault:
        out = abs(f["target"] / 10. - self.wheel) > self.TRACK_BAND
        self.track_ctr = self.track_ctr + 1 if out else max(self.track_ctr - 1, 0)
        if self.track_ctr >= self.TRACK_N:
          # latched until a STANDBY (the stand-in's latched-fault path), the run's frame says so on the next tick
          self.fault, self.reason, self.armed, self.drive = True, Reason.TRACK_FAULT, False, False
          self.fault_reason, self.inject_fault, self.track_ctr = Reason.TRACK_FAULT, True, 0
          self.track_trips += 1
      elif not self.drive:
        self.track_ctr = 0
    if self.track_trips >= self.TRIPS_MAX:
      # held until power-off: no STANDBY clears it
      self.fault, self.reason, self.armed, self.drive = True, Reason.TRACK_FAULT, False, False

  def can(self):
    msgs = super().can()
    return [m for m in msgs if m[0] not in (angle.FB_FAST_ADDR, angle.FB_SLOW_ADDR)] if self.blackout else msgs

  def page_payload(self, page):
    # revision 2.8: SEEDS on page LAW byte 5 (no TBAR page)
    return [0, self.seeds & 0x7F, 0] if page == angle.Page.LAW else super().page_payload(page)

  def _send(self, msgs, tick, closing):
    if not self.in_run:
      self.dropping = False
    super()._send(msgs, tick, closing)
    if self.lose_closing and (closing or self.dropping):
      # the run's closing frame pair is lost on the bus, and the rest of the run with it (stock's fade frames): the last
      # 0x6B2 seen says ARMED, then silence
      del msgs[-2:]
      self.closings_lost += closing
      self.dropping = True


class TestThinPath:
  """Build 0x10 end to end: the sender, carstate and the panda on the standard angle path (Tesla's, VW MEB's). DRIVE from
  the wheel under the panda row's limits with no reference wait, an EPS fault that is a temporary steer fault and recovers
  through STANDBY, the driver's latch (reason 7) that is not, a telemetry timeout that is, and steeringPressed from 0x240."""

  V = 15.

  @staticmethod
  def _first_drive(recs):
    return next(k for k, r in enumerate(recs) if r["mode"] == angle.MODE_DRIVE)

  def test_runs_the_thin_path(self):
    recs = run([("x", 200, True, lambda i: 2., None)], v=self.V, sim=ThinEpsCar())
    assert recs[-1]["mode"] == angle.MODE_DRIVE and all(r["ok"] for r in recs)

  def test_engage_far_from_the_plan_is_rate_limited_with_no_wait(self):
    # the wheel at -6 deg, the plan at +6: DRIVE starts at the wheel and walks to the plan under the panda row's step, every
    # frame taken; it starts as soon as the stream is ready and STANDBY was held, not after a reference estimate
    v = 10.
    sims = {}
    for name, sim in (("thin", ThinEpsCar()), ("legacy", AngleEpsCar())):
      sim.wheel = -6.
      sims[name] = (run([("x", 400, True, lambda i: 6., None)], v=v, sim=sim), sim)
    recs, _ = sims["thin"]
    k = self._first_drive(recs)
    assert recs[k]["target"] == recs[k - 1]["target"] == -60   # no jump: the first DRIVE target is the last STANDBY's
    drive = [r["target"] for r in recs[k:] if r["mode"] == angle.MODE_DRIVE]
    assert all(r["ok"] for r in recs) and all(r["mode"] == angle.MODE_DRIVE for r in recs[k:])
    step = max(abs(b - a) for a, b in zip(drive, drive[1:], strict=False))
    assert 0 < step <= angle.AngleLimits.ANGLE_LIMITS.MAX_ANGLE_RATE * angle.DEG_TO_CAN + 1e-6
    assert drive[-1] == 60 and len(set(drive[:5])) == 5          # moving from the first frame, no fade's slow start
    # no wait: within the stream's start and the STANDBY hold, and earlier than the older pairs' reference check allows
    legacy_k = self._first_drive(sims["legacy"][0])
    assert k <= 30 and k < legacy_k, (k, legacy_k)
    assert not any(r["fault_temp"] for r in recs)

  def _steer_then(self, setup, n=600, controlsd=True, plan=3.):
    sim = ThinEpsCar()
    recs = run([("steer", 200, True, lambda i: plan, None), ("event", n, True, lambda i: plan, setup)], v=self.V, sim=sim,
               controlsd=controlsd)
    assert all(r["mode"] == angle.MODE_DRIVE for r in phase(recs, "steer")[100:])
    return phase(recs, "event"), sim

  def test_track_fault_is_a_temporary_fault_that_recovers(self):
    # REASON 15 TRACK_FAULT, latched with FAULT until the host sends STANDBY: steerFaultTemporary at once, STANDBY, and DRIVE
    # again once EPS_FAULT_HOLD_S has passed and STANDBY was held, with the EPS's latch cleared
    def setup(s, i):
      if i == 10:
        s.fault_reason, s.inject_fault = Reason.TRACK_FAULT, True
    recs, sim = self._steer_then(setup)
    trip = next(r["i"] for r in recs if r["fault_temp"])
    assert trip <= 13 and recs[trip]["fault_cause"] == angle.Cause.EPS_FAULT
    assert recs[trip + 1]["mode"] == angle.MODE_STANDBY
    clear = next(r["i"] for r in recs[trip:] if not r["fault_temp"])
    back = next(r["i"] for r in recs[clear:] if r["mode"] == angle.MODE_DRIVE)
    hold = angle.EPS_FAULT_HOLD_S / DT_CTRL
    assert hold - 5 <= clear - trip <= hold + 5, (trip, clear)
    assert back - clear <= angle.STANDBY_HOLD_FRAMES + 5, (clear, back)
    assert all(r["mode"] == angle.MODE_DRIVE and r["ok"] for r in recs[back:]) and not any(r["fault_temp"] for r in recs[back:])
    assert not sim.fault and sim.reason == Reason.STEERING and all(r["ok"] for r in recs)

  def test_reason_7_is_the_driver_not_a_fault(self):
    # the EPS's hand-over latch: it reports AUTHORITY_ZERO in DRIVE while the driver holds the wheel; DRIVE goes on
    def setup(s, i):
      s.override_wheel = 10. if 10 <= i < 300 else None
    recs, _ = self._steer_then(setup)
    held = [r for r in recs if 20 <= r["i"] < 300]
    assert all(r["reason"] == Reason.AUTHORITY_ZERO for r in held)
    assert all(r["mode"] == angle.MODE_DRIVE and r["ok"] for r in recs) and not any(r["fault_temp"] for r in recs)

  def test_lost_telemetry_is_a_fault_within_the_timeout(self):
    # the stream stops without a closing frame (the EPS still ARMED): a message timeout. DRIVE ends (the panda refuses it
    # first, on its own freshness rule) and steerFaultTemporary is raised within FB_HOST_MAX_AGE_S of the last frame (frames
    # come every 12 ms), at once and at any speed
    def setup(s, i):
      s.blackout = i >= 10
    recs, _ = self._steer_then(setup, n=200, controlsd=False)
    trip = next(r["i"] for r in recs if r["fault_temp"])
    assert trip - 10 <= angle.FB_HOST_MAX_AGE_S / DT_CTRL + 2 and recs[trip]["fault_cause"] == angle.Cause.NO_TELEMETRY
    assert all(r["mode"] == angle.MODE_STANDBY for r in recs[trip:]) and all(r["fault_temp"] for r in recs[trip:])

  def test_a_closing_frame_is_not_a_timeout(self):
    # lateral off: the EPS ends its run (stock frames, a closing frame with ARMED 0) and the silence after it is no fault
    sim = ThinEpsCar()
    recs = run([("steer", 200, True, lambda i: 2., None), ("off", 300, False, lambda i: 0., None)], v=self.V, sim=sim)
    assert not any(r["fault_temp"] for r in recs)

  def test_a_run_start_refused_while_the_wheel_spins_waits_quietly(self):
    # REASON 6 at the run's start (|THETA - 0x082| over the gate, 2.25 deg, while the wheel turns, here at 30 deg/s): DRIVE is held with
    # the measured angle as the target (under the panda row's step) and nothing is shown; once the wheel slows the EPS
    # starts the run and the plan follows
    sim = ThinEpsCar()

    def spin(s, i):
      if i < 60:
        s.wheel, s.start_gap = -10. + 0.3 * i, 3.
      else:
        s.start_gap = 0.
    recs = run([("idle", 150, False, lambda i: 0., lambda s, i: setattr(s, "wheel", -10.)),
                ("x", 300, True, lambda i: 5., spin)], v=self.V, sim=sim)
    x = phase(recs, "x")
    k = next(r["i"] for r in x if r["mode"] == angle.MODE_DRIVE)
    waiting = [r for r in x if k + 3 <= r["i"] < 60]
    assert len(waiting) > 30 and all(r["mode"] == angle.MODE_DRIVE and r["ok"] and r["reason"] == Reason.ANGLE_INVALID for r in waiting)
    # the target follows the measured angle (0x082 comes every other frame: within that travel)
    assert all(abs(r["target"] / 10. - r["sas"]) <= 0.65 for r in waiting)
    assert not any(r["fault_temp"] for r in x) and all(r["ok"] for r in x)
    assert x[-1]["reason"] == Reason.STEERING and x[-1]["target"] == 50 and all(r["mode"] == angle.MODE_DRIVE for r in x[k:])

  def test_a_run_never_started_is_the_standard_fault_until_a_new_run(self):
    # REASON 6 that does not clear: 1.0 s of DRIVE with nothing shown (ENGAGE_ACCEPT_S), then steerFaultTemporary
    # (NOT_RUNNING) and STANDBY, held with no DRIVE asked again (no silent cycling) for as long as the run lasts, as Tesla and
    # MEB stay faulted while the EPS refuses control. A new run (here a call gap) clears it; the gap cleared too, steering
    sim = ThinEpsCar()

    def stuck(s, i):
      s.start_gap = 3. if i < 600 else 0.
      s.silent = 600 <= i < 610
    recs = run([("idle", 150, False, lambda i: 0., None), ("x", 900, True, lambda i: 2., stuck)], v=self.V, sim=sim, controlsd=True)
    x = phase(recs, "x")
    k = next(r["i"] for r in x if r["mode"] == angle.MODE_DRIVE)
    trip = next(r["i"] for r in x if r["fault_temp"])
    assert abs((trip - k) - 100) <= 3, (k, trip)   # 1.0 s
    # (the sender drops DRIVE on the frame before carstate shows the fault)
    assert all(r["mode"] == angle.MODE_DRIVE for r in x[k:trip - 1]) and x[trip]["fault_cause"] == angle.Cause.NOT_RUNNING
    assert all(r["mode"] == angle.MODE_STANDBY and r["fault_temp"] for r in x[trip:600])
    assert x[599]["eps_runs"] == x[k]["eps_runs"] and all(r["ok"] for r in x)
    back = next(r["i"] for r in x[600:] if r["mode"] == angle.MODE_DRIVE)
    assert x[back]["eps_runs"] == x[k]["eps_runs"] + 1 and back <= 650
    assert x[-1]["mode"] == angle.MODE_DRIVE and x[-1]["reason"] == Reason.STEERING and not any(r["fault_temp"] for r in x[back:])

  def test_a_refusal_after_the_runs_wait_is_a_fault_at_once(self):
    # the run's one silent wait was had (0.3 s of REASON 6), DRIVE ended without the EPS ever steering (the EPS's speed
    # invalid for 0.2 s): the next DRIVE that meets REASON 6 in the same run is the accept fault at once
    sim = ThinEpsCar()

    def setup(s, i):
      s.start_gap = 3.
      s.speed_bad = 30 <= i < 50
    recs = run([("idle", 150, False, lambda i: 0., None), ("x", 400, True, lambda i: 2., setup)], v=self.V, sim=sim, controlsd=True)
    x = phase(recs, "x")
    drives = [r["i"] for r in x if r["mode"] == angle.MODE_DRIVE]
    first, second = drives[0], next(i for i in drives if i > 50)
    assert first < 30 and not any(r["fault_temp"] for r in x[:second])
    trip = next(r["i"] for r in x if r["fault_temp"])
    assert trip - second <= 3 and x[trip]["fault_cause"] == angle.Cause.NOT_RUNNING
    assert all(r["fault_temp"] and r["mode"] == angle.MODE_STANDBY for r in x[trip:])

  def test_no_accept_fault_while_the_driver_turns_the_wheel(self):
    # REASON 6 for 2 s while the driver holds the wheel (0x240 HandsOn): DRIVE waits on, nothing raised; 0.2 s after the
    # hand lets go (HandsOn off) with the gap still there, the accept fault (past ENGAGE_ACCEPT_S)
    sim = ThinEpsCar()

    def setup(s, i):
      s.start_gap = 3.
      s.state["driver_torque"] = 30 if i < 200 else 0
    recs = run([("idle", 150, False, lambda i: 0., None), ("x", 400, True, lambda i: 2., setup)], v=self.V, sim=sim, controlsd=True)
    x = phase(recs, "x")
    k = next(r["i"] for r in x if r["mode"] == angle.MODE_DRIVE)
    assert k < 60 and all(r["mode"] == angle.MODE_DRIVE and not r["fault_temp"] for r in x[k:200])
    trip = next(r["i"] for r in x if r["fault_temp"])
    assert 200 + 20 <= trip <= 200 + 25 and x[trip]["fault_cause"] == angle.Cause.NOT_RUNNING

  def test_the_hands_on_wait_has_a_time_limit(self):
    # review finding 9: REASON 6 that does not clear while the driver keeps turning the wheel. The wait ends
    # ENGAGE_ACCEPT_HANDS_S (3.0 s) after the DRIVE began, in the accept fault, held with no DRIVE asked again until a new run
    sim = ThinEpsCar()

    def setup(s, i):
      s.start_gap = 3.
      s.state["driver_torque"] = 30
    recs = run([("idle", 150, False, lambda i: 0., None), ("x", 700, True, lambda i: 2., setup)], v=self.V, sim=sim, controlsd=True)
    x = phase(recs, "x")
    k = next(r["i"] for r in x if r["mode"] == angle.MODE_DRIVE)
    trip = next(r["i"] for r in x if r["fault_temp"])
    assert abs((trip - k) - 300) <= 3, (k, trip)
    assert all(r["mode"] == angle.MODE_DRIVE for r in x[k:trip - 1]) and x[trip]["fault_cause"] == angle.Cause.NOT_RUNNING
    assert all(r["mode"] == angle.MODE_STANDBY and r["fault_temp"] for r in x[trip:])
    assert not any(r["fault_perm"] for r in x) and all(r["ok"] for r in x)

  def test_a_drift_mismatch_at_rest_ends_in_a_clear_fault(self):
    # build 0x10's drift check (REV28R4_REVIEW finding 4): steering with the wheel at rest and hands off, the EPS raises
    # REASON 9 ANGLE_MISMATCH and drops its reference. The cave's sequence: EPS_FAULT for EPS_FAULT_HOLD_S; then REF_LATCHED 0,
    # so no DRIVE is tried and the ordinary unavailable alert names ANGLE_INVALID; once 0x082 agrees within the gate the
    # reference re-latches, passes the gate on the same tick (no REASON 6) and DRIVE steers again. Never a silent hang:
    # every frame from the mismatch to the re-latch shows a fault; never a permanent fault
    sim = ThinEpsCar()

    def setup(s, i):
      if i == 50:
        s.fault_reason, s.inject_fault = Reason.ANGLE_MISMATCH, True
      s.start_gap = 3. if 50 <= i < 400 else 0.
    recs = run([("steer", 200, True, lambda i: 2., None), ("rest", 700, True, lambda i: 2., setup)], v=self.V, sim=sim,
               controlsd=True)
    x = phase(recs, "rest")
    trip = next(r["i"] for r in x if r["fault_temp"])
    assert 50 <= trip <= 53 and x[trip]["fault_cause"] == angle.Cause.EPS_FAULT
    hold = round(angle.EPS_FAULT_HOLD_S / DT_CTRL)
    # the 1 s EPS fault hold (the monitor's EPS_FAULT; the shown cause is the reference's from the frame the EPS reports
    # REF_LATCHED 0), then unavailable with the reference gone: the alert timer counted from the fault, so no gap between
    held = [r["i"] for r in x if r["monitor"] == angle.Cause.EPS_FAULT]
    assert held[0] == trip and abs(len(held) - hold) <= 5 and held == list(range(held[0], held[-1] + 1)), (trip, len(held))
    assert all(r["fault_temp"] and r["fault_cause"] == angle.Cause.ANGLE_INVALID for r in x[trip + 2:400])
    assert all(r["monitor"] is None for r in x[held[-1] + 1:])
    assert all(r["mode"] == angle.MODE_STANDBY for r in x[trip + 1:400])
    assert not any(r["reason"] == Reason.ANGLE_INVALID for r in x) and not sim.ref_dropped
    # 0x082 agrees at 400: re-latched, DRIVE within the STANDBY hold, steering, no fault after
    back = next(r["i"] for r in x[400:] if r["mode"] == angle.MODE_DRIVE)
    assert back <= 400 + angle.STANDBY_HOLD_FRAMES + 10, back
    steer = next(r["i"] for r in x[back:] if r["reason"] == Reason.STEERING)
    assert steer - back <= 5 and all(r["mode"] == angle.MODE_DRIVE for r in x[back:])
    assert not any(r["fault_temp"] for r in x[back:]) and not any(r["fault_perm"] for r in x) and all(r["ok"] for r in x)

  def test_a_second_track_fault_is_permanent(self):
    # the wheel never follows: the EPS's self-check trips (1.0 s), STANDBY clears the first trip, DRIVE again after
    # EPS_FAULT_HOLD_S, the second trip; that one the EPS holds through STANDBY until power-off. Exactly 2 trips, then
    # steerFaultPermanent within TRACK_FAULT_STANDBY_S, and no DRIVE asked again: no cycling
    sim = ThinEpsCar()

    def setup(s, i):
      s.stuck = i >= 10
    recs = run([("steer", 200, True, lambda i: 3., None), ("event", 1500, True, lambda i: 8. if i >= 10 else 3., setup)], v=self.V,
               sim=sim, controlsd=True)
    x = phase(recs, "event")
    assert sim.track_trips == 2 and sim.fault and sim.reason == Reason.TRACK_FAULT and not sim.armed
    onsets = [r["i"] for a, r in zip(x, x[1:], strict=False) if r["fault_temp"] and not a["fault_temp"]]
    first, second = onsets[0], onsets[1]
    assert recs[0]["fault_perm"] is False and not any(r["fault_perm"] for r in x[:second])
    perm = next(r["i"] for r in x if r["fault_perm"])
    assert 0 < (perm - second) * DT_CTRL <= angle.TRACK_FAULT_STANDBY_S + 0.06, (second, perm)
    assert all(r["fault_perm"] and r["mode"] == angle.MODE_STANDBY for r in x[perm:])
    assert not any(r["mode"] == angle.MODE_DRIVE for r in x[second:]) and first < second and all(r["ok"] for r in x)

  def test_a_low_speed_plan_step_is_held_to_the_rate_cap(self):
    # 3 m/s, the plan stepping 40 deg: the jerk step is wide there, so the panda row's MAX_ANGLE_RATE (2.5 deg a frame,
    # 25 counts) is what limits; every step at most 25 counts, most of the walk at it, every frame taken
    def plan(i):
      return 40. if i >= 50 else 0.
    recs = run([("x", 300, True, plan, None)], v=3., sim=ThinEpsCar())
    k = self._first_drive(recs)
    assert k < 40
    drive = [r["target"] for r in recs[k:]]
    steps = [abs(b - a) for a, b in zip(drive, drive[1:], strict=False)]
    assert max(steps) == round(angle.AngleLimits.ANGLE_LIMITS.MAX_ANGLE_RATE * angle.DEG_TO_CAN) == 25
    assert sum(st == 25 for st in steps) >= 12 and drive[-1] == 400
    assert all(r["ok"] and r["mode"] == angle.MODE_DRIVE for r in recs[k:]) and not any(r["fault_temp"] for r in recs)

  def test_the_eps_self_check_raises_track_fault(self):
    # the wheel stops following (a dead output the EPS knows of only by its tracking self-check, the stand-in's): 1.0 s of
    # |target - wheel| over the band, then the EPS ends steering with TRACK_FAULT (not injected by the test); this side
    # shows steerFaultTemporary at once, STANDBY clears the latch, DRIVE again after EPS_FAULT_HOLD_S (1.0 s) once the
    # wheel follows again
    sim = ThinEpsCar()

    def setup(s, i):
      s.stuck = 10 <= i < 300
    recs = run([("steer", 200, True, lambda i: 3., None), ("event", 700, True, lambda i: 8. if i >= 10 else 3., setup)], v=self.V,
               sim=sim, controlsd=True)
    recs = phase(recs, "event")
    assert sim.track_trips == 1
    trip = next(r["i"] for r in recs if r["fault_temp"])
    # the target is more than 2 deg past the stuck wheel within a few frames of the plan's step, then 1.0 s of it
    assert 10 + 100 <= trip <= 10 + 115, trip
    assert recs[trip]["fault_cause"] == angle.Cause.EPS_FAULT and recs[trip]["reason"] == Reason.TRACK_FAULT
    clear = next(r["i"] for r in recs[trip:] if not r["fault_temp"])
    assert abs((clear - trip) - 100) <= 5, (trip, clear)
    assert recs[-1]["mode"] == angle.MODE_DRIVE and recs[-1]["reason"] == Reason.STEERING and all(r["ok"] for r in recs)

  def test_a_lost_closing_frame_at_a_stop_is_no_fault(self):
    # review finding 1 (R1): steering, the car stops, the stock gate closes and the EPS's closing frame (ARMED 0) is lost on
    # the bus: the last 0x6B2 seen says ARMED. The stream is not expected while the gate is closed: no fault in 60 s
    sim = ThinEpsCar()

    def setup(s, i):
      s.state["v"] = self.V if i < 100 else 0.
      s.lose_closing = True
    recs = run([("steer", 200, True, lambda i: 2., None), ("stop", 6000, True, lambda i: 2., setup)], v=self.V, sim=sim,
               controlsd=True)
    assert sim.closings_lost >= 1
    assert sum(r["fault_temp"] for r in recs) == 0

  def test_hand_nudge_sets_steering_pressed(self):
    # 0x240 at HANDS_ON counts for 5 frames: steeringPressed, whatever the EPS reports; a brush under it is not
    def setup(s, i):
      s.state["driver_torque"] = 20 if 20 <= i < 60 else (10 if 100 <= i < 150 else 0)
    recs, _ = self._steer_then(setup, n=200, controlsd=False)
    on = next(r["i"] for r in recs if r["pressed"])
    assert 23 <= on <= 26 and not any(r["pressed"] for r in recs if 100 <= r["i"] < 150)
    assert not any(r["fault_temp"] for r in recs)


class TestRev27:
  """Build 0x0D end to end (Rev27EpsCar): the EPS owns the driver override. A hand on the wheel is never a fault, an
  alert or a reason to leave DRIVE; a gain that is down with no hand, a latch with no hand and a lost report still are,
  each within a stated time (TestRev27Bounds)."""

  PLAN = 8.

  def _run(self, torque, n, sim=None, plan=None, v=60 / 3.6, setup=None):
    sim = Rev27EpsCar() if sim is None else sim

    def each(s, i):
      s.state["driver_torque"] = torque(i)
      if setup is not None:
        setup(s, i)
    plan = (lambda i: self.PLAN) if plan is None else plan
    return run([("x", n, True, plan, each)], v=v, sim=sim, controlsd=True), sim

  @staticmethod
  def _quiet(recs, start):
    """From the first DRIVE on: DRIVE on every frame, every frame taken by the panda, no steer fault, no cause, one EPS
    run, the sender's check never tripped."""
    tail = recs[start:]
    assert all(r["mode"] == angle.MODE_DRIVE and r["ok"] for r in tail), next(r for r in tail if r["mode"] != angle.MODE_DRIVE or not r["ok"])
    assert not any(r["fault_temp"] or r["fault_perm"] for r in recs)
    assert all(r["cause"] == angle.Cause.NONE for r in tail)
    assert tail[-1]["eps_runs"] == tail[0]["eps_runs"] and tail[-1]["sender_trips"] == 0

  @staticmethod
  def _first_drive(recs):
    return next(i for i, r in enumerate(recs) if r["mode"] == angle.MODE_DRIVE)

  @staticmethod
  def _plan_goes_out(recs):
    """No host-side yield and no following of the wheel: the target is the plan, to the 0.1 deg grid, and never steps."""
    assert all(abs(r["target"] / 10. - r["desired"] - r["meas_offset"]) <= 0.06 for r in recs)
    assert max(abs(b["target"] - a["target"]) for a, b in zip(recs, recs[1:], strict=False)) <= 1
    assert len({r["fade_s"] for r in recs}) == 1
    # openpilot's own view: the angle reported as sent is the plan (not "limited")
    assert all(abs(r["angle_out"] - r["desired"]) <= 0.06 for r in recs)

  def test_hands_off_baseline(self):
    recs, sim = self._run(lambda i: 0, 600)
    d = self._first_drive(recs)
    self._quiet(recs, d)
    assert recs[-1]["wheel"] == pytest.approx(self.PLAN, abs=0.2) and recs[-1]["target"] == round(self.PLAN * 10)
    assert max(sim.auth_seen) == 255 and not any(r["pressed"] for r in recs)
    assert not any(any(r["hand"]) for r in recs)
    # reason 7 only while latched: the first frames of the engage are STEERING with a small AUTH
    assert not any(r["reason"] == Reason.AUTHORITY_ZERO for r in recs) and min(sim.auth_seen) < 255

  @pytest.mark.parametrize("sign,counts,frames", [(1, 30, 400), (-1, 40, 100)], ids=["helping", "opposing"])
  def test_a_steady_hand(self, sign, counts, frames):
    # from 3 s in, while the plan asks for 4 deg more: 30 counts toward it for 4 s (helping: full gain, the wheel on the
    # plan), or 40 counts against it for 1 s (the gain goes to zero and the hand takes the wheel away)
    end = 300 + frames
    recs, sim = self._run(lambda i: sign * counts if 300 <= i < end else 0, end + 500, plan=lambda i: self.PLAN + (4. if 300 <= i < end else 0.))
    d = self._first_drive(recs)
    self._quiet(recs, d)
    hand = [r for r in recs if 320 <= r["i"] < end]
    if sign > 0:
      assert min(sim.gain_seen[100:]) == 1. and min(sim.auth_seen[len(sim.auth_seen) // 4:]) == 255   # a helping hand keeps full gain
      assert hand[-1]["wheel"] == pytest.approx(self.PLAN + 4., abs=0.3)
      assert not any(r["hand"][0] for r in recs)
    else:
      assert min(sim.auth_seen) == 0 and min(r["wheel"] for r in hand) < self.PLAN - 5.   # released: the hand has the wheel
      # a hold from the page that says so (within 0.25 s of the push) to the end of the push
      assert all(r["hand"][0] for r in recs if 325 <= r["i"] < end) and not any(r["hand"][0] for r in recs[:305])
      assert not any(r["reason"] == Reason.AUTHORITY_ZERO for r in recs)   # 40 counts: H has the output, no latch
    # the plan goes out as it is all along (no host-side yield): once past its own steps' rate limit the target is the
    # plan, to the 0.1 deg grid, with the hand on and after it
    settled = [r for r in recs[d + 200:] if not (300 <= r["i"] < 350 or end <= r["i"] < end + 50)]
    assert all(abs(r["target"] / 10. - r["desired"] - r["meas_offset"]) <= 0.06 for r in settled)
    # pressed by the torque path's rule within 5-8 frames of the torque, on this build too
    on = next(r["i"] for r in recs if r["pressed"])
    assert 300 + 5 <= on <= 300 + 8
    # and the wheel is back on the plan afterwards
    assert recs[-1]["wheel"] == pytest.approx(self.PLAN, abs=0.3)

  @pytest.mark.parametrize("period", [30, 50, 110])
  def test_a_hand_hovering_across_the_gain_window(self, period):
    # the contract's case: for 10 s a hand against the demand, 20 to 40 counts and back several times a second, so the
    # EPS's gain falls and comes back each time. Zero faults, DRIVE never left, no new engage (no fade restart, no
    # STANDBY), no target jump: the target is the plan on every frame
    def tq(i):
      return -(30 + 10 * math.sin(2 * math.pi * i / period)) if 300 <= i < 1300 else 0
    sim = Rev27EpsCar()
    sim.FOLLOW = 0.03   # the loop's real pace: the hand has the wheel off the plan while it pushes
    recs, sim = self._run(tq, 1600, sim=sim)
    d = self._first_drive(recs)
    self._quiet(recs, d)
    seen = sim.gain_seen
    assert min(seen[300:]) < 0.3 and max(sim.auth_seen[len(sim.auth_seen) // 2:]) == 255
    assert sum(1 for a, b in zip(seen, seen[1:], strict=False) if b < a) >= 900 // period   # down and back, every swing
    self._plan_goes_out(recs[d + 200:])
    assert all(r["pressed"] for r in recs if 310 <= r["i"] < 1300)
    assert recs[-1]["wheel"] == pytest.approx(self.PLAN, abs=0.3)

  def test_short_pushes_that_never_reach_hands_on(self):
    # 0.3 s of 40 counts against the plan every 0.8 s for 10 s: never the 0x240 HandsOn state (it needs 0.5 s), the gain
    # at zero in every push and the wheel 2 deg and more off after each. No trip, no fault
    # (the wheel comes back at the loop's real pace here, about 0.3 s, not the stand-in's usual 30 ms)
    sim = Rev27EpsCar()
    sim.FOLLOW = 0.03
    recs, sim = self._run(lambda i: -40 if 300 <= i < 1300 and i % 80 < 30 else 0, 1600, v=30., sim=sim)
    self._quiet(recs, self._first_drive(recs))
    assert min(sim.auth_seen) == 0
    assert min(r["wheel"] for r in recs if 300 <= r["i"] < 1300) < self.PLAN - 2.

  @pytest.mark.parametrize("sign", [1, -1])
  def test_lane_change_nudge(self, sign):
    # a 0.44 s nudge of 25 counts on a straight (route 0000016a's two missed ones were that long): pressed in 5-8 frames
    recs, _ = self._run(lambda i: sign * 25 if 300 <= i < 344 else 0, 600, plan=lambda i: 0.)
    self._quiet(recs, self._first_drive(recs))
    on = next(r["i"] for r in recs if r["pressed"])
    assert 300 + 5 <= on <= 300 + 8 and sum(r["pressed"] for r in recs) >= 35

  @pytest.mark.parametrize("off", [7., 12.])
  @pytest.mark.parametrize("hi,lo,dip,period", [(40, 5, 3, 40), (40, 12, 5, 45), (45, 0, 2, 30), (40, 5, 10, 45), (38, 14, 8, 40)])
  def test_a_hand_whose_torque_dips_is_never_dropped(self, off, hi, lo, dip, period):
    # review 3 finding 3 (p2c.py): a hand holding the wheel 7 or 12 deg off the plan at gain zero for 60 s, its torque
    # dipping for 2-10 frames two or three times a second, so the 0x240 HandsOn state never sets. As the spec builds it
    # the EPS does not latch (H has taken the output): reason 0, AUTH 0, for the whole minute. No drop, no fault
    sim = Rev27EpsCar()
    sim.FOLLOW = 0.03
    follow = sim.follow

    def held(wheel_target):
      follow(wheel_target)
      sim.wheel = max(sim.wheel, wheel_target - off)   # the hand holds it there
    sim.follow = held
    n = 6600
    recs, sim = self._run(lambda i: (-hi if i % period >= dip else -lo) if 300 <= i < n - 300 else 0, n, sim=sim)
    d = self._first_drive(recs)
    self._quiet(recs, d)
    held_recs = [r for r in recs if 400 <= r["i"] < n - 300]
    assert not any(r["reason"] == Reason.AUTHORITY_ZERO for r in recs) and min(sim.auth_seen) == 0
    # (in the longer dips the gain is half back and the loop pulls the wheel part of the way before the hand has it again)
    assert all(r["wheel"] < self.PLAN - off / 2 for r in held_recs)
    assert sum(r["hand"][0] for r in held_recs) >= 0.97 * len(held_recs)
    self._plan_goes_out(recs[d + 200:])
    assert recs[-1]["wheel"] == pytest.approx(self.PLAN, abs=0.3)

  def test_backstop_latch(self):
    # 33 counts against the plan: H leaves a quarter of the gain, so the output is still delivered against the hand and
    # the backstop latches after 0.75 s of it (reason 7, RUNNING clear, LAW_LATCHED, HANDS 3); the driver holds 2 s more
    # and lets go; the EPS releases 0.1 s later and ramps back over 0.5 s. No fault, no cause, DRIVE on every frame, one
    # engage, and the target is the plan on every frame, so nothing steps when the latch lets go
    sim = Rev27EpsCar()
    sim.FOLLOW = 0.03
    recs, sim = self._run(lambda i: -33 if 300 <= i < 600 else 0, 1100, sim=sim)
    d = self._first_drive(recs)
    self._quiet(recs, d)
    latched = [r for r in recs if r["reason"] == Reason.AUTHORITY_ZERO]
    assert 195 <= len(latched) <= 240 and latched[0]["i"] in range(374, 400) and latched[-1]["i"] in range(608, 613)
    assert all(r["hand"][1] and not r["hand"][2] for r in latched[12:])    # paused: the torque bears the latch out
    assert min(r["wheel"] for r in latched) < self.PLAN - 15.              # the driver took it well away
    self._plan_goes_out(recs[d + 200:])
    assert all(r["pressed"] for r in recs if 310 <= r["i"] < 600)
    assert recs[-1]["wheel"] == pytest.approx(self.PLAN, abs=0.3)

  def test_a_wobbling_hand_latches_on_stocks_counter(self):
    # the latch's second trigger (no wire change: reason 7 and LAW_LATCHED as before): 60 counts and 20 counts against
    # the plan, 0.15 s each. The leaky counter gains nothing (as many frames under 30 counts as over), stock's low-passed
    # torque stays over 30 and its counter runs to the latch. This side: paused as for any latch, no fault, the target the
    # plan, and DRIVE on every frame through the release
    sim = Rev27EpsCar()
    sim.FOLLOW = 0.03
    recs, sim = self._run(lambda i: (-60 if i % 30 < 15 else -20) if 300 <= i < 700 else 0, 1200, sim=sim)
    d = self._first_drive(recs)
    self._quiet(recs, d)
    latched = [r for r in recs if r["reason"] == Reason.AUTHORITY_ZERO]
    assert latched and latched[0]["i"] in range(354, 520) and latched[-1]["i"] in range(700, 725) and sim.latch_ctr < sim.LATCH_FRAMES
    assert all(r["hand"][1] and not r["hand"][2] for r in latched[12:-12])
    self._plan_goes_out(recs[d + 200:])
    assert recs[-1]["wheel"] == pytest.approx(self.PLAN, abs=0.3)

  @staticmethod
  def _deeper(sim, n, off=8., out=260.):
    """From 3 s to 3 s before the end the driver has the wheel `off` deg past the plan, and the EPS's output still points
    into the turn (review 4's case: about 260 counts at 60 km/h, where hands off it holds the turn with 600)."""
    follow = sim.follow

    def held(wheel_target):
      follow(wheel_target)
      if 300 <= sim.frame - sim.frame0 < n - 300:
        sim.wheel = min(max(sim.wheel, sim.wheel_was + 0.1), wheel_target + off)
        sim.out = sim.eps_effective = out
      sim.wheel_was = sim.wheel
    sim.FOLLOW, sim.follow, sim.frame0, sim.wheel_was = 0.03, held, sim.frame, 0.
    return sim

  @pytest.mark.parametrize("tq", [lambda i: 5 if i % 40 < 3 else 22, lambda i: 4 if i % 45 < 5 else 20, lambda i: 16 if i % 35 < 5 else 0],
                           ids=["dips_3_in_40", "dips_5_in_45", "5_frames_every_0.35s"])
  def test_a_hand_deeper_into_the_turn_is_never_dropped(self, tq):
    # review 4 finding 1 (repro_turn.py): the hand takes the wheel 8 deg further into the turn than the plan with 16-22
    # counts, dipping under 15 so the 0x240 HandsOn state never sets. To the EPS that hand is helping: full authority,
    # no DRV_OPPOSE, no latch. A minute of it: DRIVE on every frame, no fault, neither monitor trips, the target is
    # the plan; and nothing trips while the wheel comes back after it
    n = 6600
    recs, sim = self._run(lambda i: tq(i) if 300 <= i < n - 300 else 0, n, sim=self._deeper(Rev27EpsCar(), n))
    d = self._first_drive(recs)
    self._quiet(recs, d)
    held = [r for r in recs if 500 <= r["i"] < n - 300]
    assert all(r["wheel"] == pytest.approx(self.PLAN + 8., abs=0.3) for r in held) and min(sim.auth_seen[len(sim.auth_seen) // 10:]) == 255
    assert all(r["led"] for r in held) and not any(r["hand"][0] or r["hand"][1] for r in held)
    assert recs[-1]["track_trips"] == 0 and recs[-1]["plaus_trips"] == 0
    self._plan_goes_out(recs[d + 200:])
    assert recs[-1]["wheel"] == pytest.approx(self.PLAN, abs=0.3)

  @pytest.mark.parametrize("tq", [lambda i: 0, lambda i: 14, lambda i: -5 if i % 40 < 3 else -22, lambda i: 40 if i % 10 < 4 else 0],
                           ids=["none", "resting", "toward_the_plan", "runs_of_4"])
  def test_the_same_wheel_without_a_leading_hand_is_a_trip(self, tq):
    # the wheel 8 deg past the plan with the output pointing away from it (a wrong-way output) and nobody steering it
    # there: no hand, a hand resting under 15 counts, torque toward the plan, spikes. DRIVE ends as on every firmware
    # (the plausibility monitor's fast tier at this speed; the tracking monitor where the torque keeps that one out)
    n = 1500
    recs, _ = self._run(lambda i: tq(i) if 300 <= i < n - 300 else 0, n, sim=self._deeper(Rev27EpsCar(), n))
    out = next(r for r in recs[300:] if r["mode"] != angle.MODE_DRIVE)
    assert out["cause"] in (angle.Cause.TRACKING, angle.Cause.PLAUSIBILITY) and out["i"] <= 300 + 80 + 160 + 150 + 20
    assert not any(r["led"] for r in recs)

  def test_lost_driver_pages(self):
    # pages LAW and MOTOR stop while the rest of the stream goes on (not something one stream does by itself): a hold for
    # EPS_REPORT_LOST_S, then no DRIVE and a steer fault the driver sees (NO_TELEMETRY), no DRIVE while they stay away;
    # DRIVE again once they are back
    def setup(s, i):
      s.drop_driver_pages = 400 <= i < 1200
    recs, _ = self._run(lambda i: 0, 1800, setup=setup)
    assert all(r["mode"] == angle.MODE_DRIVE for r in recs[300:400])
    out = next(r["i"] for r in recs[400:] if r["mode"] != angle.MODE_DRIVE)
    assert 400 + 100 <= out <= 400 + 100 + 40
    assert recs[out]["cause"] == angle.Cause.NO_TELEMETRY and any(r["fault_temp"] for r in recs[out:out + 5])
    assert all(r["mode"] == angle.MODE_STANDBY for r in recs[out:1200]) and not any(r["fault_perm"] for r in recs)
    # (the fault takes lateral away, the block runs out without a stream, lateral comes back, the page is still missing)
    assert sum(r["fault_temp"] for r in recs[out:1200]) >= 0.3 * (1200 - out)
    assert all(r["mode"] == angle.MODE_DRIVE and not r["fault_temp"] and r["cause"] == angle.Cause.NONE for r in recs[1600:])


class TestRev27Bounds(TestRev27):
  """How long a fault can hide behind the driver report on build 0x0D, in seconds, against the same fault on an older
  pair (reviews 2 and 3). Each scenario: the fault from 4 s, the plan stepping away at 5 s; the time is from the step
  to the first frame out of DRIVE."""
  __test__ = True
  test_hands_off_baseline = test_a_steady_hand = test_a_hand_hovering_across_the_gain_window = None
  test_short_pushes_that_never_reach_hands_on = test_lane_change_nudge = test_a_hand_whose_torque_dips_is_never_dropped = None
  test_backstop_latch = test_lost_driver_pages = test_a_wobbling_hand_latches_on_stocks_counter = None
  test_a_hand_deeper_into_the_turn_is_never_dropped = test_the_same_wheel_without_a_leading_hand_is_a_trip = None

  def _out(self, sim, fault, torque=lambda i: 0, step=20., v=60 / 3.6, n=3000, noise=True):
    """(s after the plan's step, cause) of the first frame out of DRIVE, None if never in n frames. fault(sim, i) from
    4 s. The torque is the sensor's reading only (noise: nobody pushes the wheel)."""
    if hasattr(sim, "torque_is_noise"):
      sim.torque_is_noise = noise

    def setup(s, i):
      if i >= 400:
        fault(s, i)
    recs, _ = self._run(torque, n, sim=sim, plan=lambda i: step if i >= 500 else 0., v=v, setup=setup)
    assert all(r["mode"] == angle.MODE_DRIVE for r in recs[300:500])
    return next((((r["i"] - 500) / 100., r["cause"]) for r in recs[500:] if r["mode"] != angle.MODE_DRIVE), None)

  @staticmethod
  def _dead(s, i):
    if isinstance(s, Rev27EpsCar):
      s.gain_fault = True      # AUTH 0 reported, reason STEERING
    else:
      s.stuck = True

  @staticmethod
  def _dead_and_lying(s, i):
    s.gain_fault = s.oppose_stuck = True   # and DRV_OPPOSE set whatever the torque

  NOISE = {
    "none": lambda i: 0,
    "20 counts, 1 frame every 0.9 s": lambda i: 20 if i % 90 == 0 else 0,
    "20 counts, 1 frame every 1.25 s": lambda i: 20 if i % 125 == 0 else 0,
    "31 counts, 2 frames every 0.3 s": lambda i: 31 if i % 30 < 2 else 0,
    "16 counts, 1 frame every 2.5 s": lambda i: 16 if i % 250 == 0 else 0,
    "16 counts, 40 of 45 frames": lambda i: 16 if i >= 450 and i % 45 < 40 else 0,
    "16 counts, 47 of 49 frames": lambda i: 16 if i >= 450 and i % 49 < 47 else 0,
    "-16 counts, 47 of 49 frames": lambda i: -16 if i >= 450 and i % 49 < 47 else 0,
    "-19 counts, 47 of 49 frames": lambda i: -19 if i >= 450 and i % 49 < 47 else 0,
  }

  @pytest.mark.parametrize("noise", list(NOISE))
  @pytest.mark.parametrize("step,v", [(3., 30.), (20., 60 / 3.6)], ids=["3deg_30ms", "20deg_60kph"])
  def test_dead_output_under_torque_noise(self, noise, step, v):
    # review 3 findings 1 and 4 (p2b.py B and C): the output dead, nobody on the wheel, the torque sensor reading single
    # samples or hands-off levels up to 96 % of the time, either sign. 3 deg at 30 m/s is the plausibility monitor's case
    # (under the tracking monitor's 5 deg + 10 %), 20 deg the tracking monitor's. Build 0x0D reporting AUTH 0, and
    # reporting DRV_OPPOSE with it whatever the torque (a faulty EPS), against an older pair's stuck wheel: out of DRIVE
    # within 2 s and never later than the older pair by more than 0.15 s
    tq = self.NOISE[noise]
    old = self._out(AngleEpsCar(), self._dead, tq, step, v)
    for fault in (self._dead, self._dead_and_lying):
      new = self._out(Rev27EpsCar(), fault, tq, step, v)
      if old is None:
        # 16 counts or more 89-96 % of the time with the wheel 3 deg off: the plausibility monitor leaves out every frame
        # at 15 counts or more on every firmware (and so does stock's own override), and 3 deg is under the tracking
        # monitor. Not this build's: the older pair never sees it either
        assert step == 3. and "of 4" in noise
        continue
      assert new is not None and new[1] == old[1] and new[0] <= old[0] + 0.15, (noise, fault.__name__, new, old)
      assert old[0] <= 2.0 or (step == 3. and "of 4" in noise), old

  def test_missing_report_with_a_stuck_wheel(self):
    # review 3 finding 2 (p2.py D): the LAW / MOTOR pages missing and the wheel stuck 20 deg from the plan. With the
    # pages it is the tracking or plausibility trip; without them DRIVE ends EPS_REPORT_LOST_S after the page went
    # unknown (0.25 s after the last one), with a steer fault: never more than 1.4 s after whichever came last
    def stuck(s, i):
      s.stuck = True
    with_pages = self._out(Rev27EpsCar(), stuck)
    assert with_pages is not None and with_pages[0] <= 1.3

    def stuck_no_pages(s, i):
      s.stuck = s.drop_driver_pages = True
    out = self._out(Rev27EpsCar(), stuck_no_pages)       # pages gone 1 s before the plan steps: the fault 0.25 s after it
    assert out is not None and out[1] == angle.Cause.NO_TELEMETRY and out[0] <= 0.4

    def pages_go_with_the_step(s, i):
      s.stuck, s.drop_driver_pages = True, i >= 500
    out = self._out(Rev27EpsCar(), pages_go_with_the_step)
    assert out is not None and out[0] <= angle_legacy.DRIVER_PAGE_MAX_AGE_S + angle_legacy.EPS_REPORT_LOST_S + 0.15

  @pytest.mark.parametrize("torque,name", [(lambda i: 0, "none"), (lambda i: 40 if i % 100 == 0 else 0, "40 counts, 1 frame a second"),
                                           (lambda i: 14 if i >= 300 else 0, "14 counts steady"),
                                           (lambda i: 12 if i % 190 < 5 else 0, "12 counts, 5 frames every 1.9 s")])
  def test_latch_reported_with_no_hand(self, torque, name):
    # review 3 finding 2 (p2.py D2): LAW_LATCHED and reason 7 with nobody on the wheel (an EPS logic fault), the plan 20
    # deg away. The firmware lets go 0.1 s after the torque is under 15 counts, so EPS_LATCH_QUIET_S of it without torque
    # is a fault: the monitors then judge it as STEERING. Bound from the latch's first frame: the 2 s, the hold-off, the
    # stuck tier
    def latch(s, i):
      s.law_latched, s.calm_frames = 1, 0
    out = self._out(Rev27EpsCar(), latch, torque)
    bound = angle_legacy.EPS_LATCH_QUIET_S + angle_legacy.TRACK_HOLDOFF_S + angle_legacy.TRACK_TRIP_S - 1.0   # the latch began 1 s before the step
    assert bound == 2.0 and out is not None and out[1] in (angle.Cause.TRACKING, angle.Cause.PLAUSIBILITY) and out[0] <= bound + 0.2, (name, out)

  @pytest.mark.parametrize("step,v,fault", [(3., 30., "dead"), (20., 60 / 3.6, "pushing")], ids=["dead_3deg_30ms", "stuck_20deg_60kph"])
  def test_limit_flags_excuse_for_two_seconds_not_for_good(self, step, v, fault):
    # review 4 finding 2: an output that is dead or stuck saturates the EPS's loop, so D_SAT and STOCK_CLIP are set on
    # every 0x6B3 from then on, and the plausibility monitor leaves such frames out. Dead, 3 deg off at 30 m/s (under
    # the tracking monitor's bound), and a stuck wheel 20 deg off with the EPS reporting 600 counts toward the plan
    # (not the tracking monitor's case either): an older pair never trips. Build 0x0D: PLAUS_LIMIT_MAX_S of it with the
    # error over the tolerance, then (the wheel is at centre, not held out toward the target) the fast tier's 0.3 s
    def setup(s, i):
      s.limit_flags = 5
      if fault == "dead":
        self._dead(s, i)
      else:
        s.stuck, s.eps_effective = True, 600.
    assert self._out(AngleEpsCar(), setup, step=step, v=v) is None
    out = self._out(Rev27EpsCar(), setup, step=step, v=v)
    assert out is not None and out[1] == angle.Cause.PLAUSIBILITY and 2.3 <= out[0] <= 3.5, out

    # the flags on one frame in three (a loop at its limit now and then): no excuse lasts, the trip is the usual one
    def now_and_then(s, i):
      setup(s, i)
      s.limit_flags = 5 if i % 3 == 0 else 0
    late = self._out(Rev27EpsCar(), now_and_then, step=step, v=v)
    assert late is not None and late[0] <= out[0] - 0.5

  def test_an_eps_at_its_limit_in_a_tight_turn_is_excused_while_it_holds_the_wheel_out(self):
    # the other side of the same rule: 20 km/h, the plan 100 deg, the EPS pushing toward it (D_SAT and STOCK_CLIP on
    # every 0x6B3, 800 counts on 0x241: under 0.7 of the 1244-count ceiling) with the wheel held at 60 deg: 40 deg short,
    # over the slow tier's 18.5. Hands off for 25 s: no trip on either pair (no flags: the slow tier's 2 s). Then the
    # output dies and the wheel comes back to 5 deg, under the 9.2 deg that shows an output at this speed: build 0x0D
    # trips within the fast tier's time, the older pair never does
    def held(flags, lost=None, u=800.):
      def f(s, i):
        s.limit_flags, s.stuck, s.eps_effective = flags, True, u
        if i >= 500:
          s.wheel = 60. if lost is None or i < lost else 5.
      return f
    kw = dict(step=100., v=20 / 3.6)
    for car in (AngleEpsCar, Rev27EpsCar):
      slow = self._out(car(), held(0), **kw)
      assert slow is not None and slow[1] == angle.Cause.PLAUSIBILITY and 2.0 <= slow[0] <= 3.6
      assert self._out(car(), held(5), **kw) is None
      # the flags clear and the output at 0.9 of the ceiling (the first second of the turn's exit): limited all the same
      assert self._out(car(), held(0, u=1120.), **kw) is None
      # until the wheel is no longer held out there
      out = self._out(car(), held(0, lost=1500, u=1120.), **kw)
      assert out is not None and out[1] == angle.Cause.PLAUSIBILITY and 10.3 <= out[0] <= 10.6, out
    assert self._out(AngleEpsCar(), held(5, lost=1500), **kw) is None
    out = self._out(Rev27EpsCar(), held(5, lost=1500), **kw)
    assert out is not None and out[1] == angle.Cause.PLAUSIBILITY and 10.3 <= out[0] <= 10.6, out

  def test_a_dead_output_the_eps_does_not_know_of_under_a_sensor_that_reads_a_leading_hand(self):
    # what the led rule cannot see, stated: an output that is dead while the EPS still reports full authority, AND 0x240
    # reading 15 counts or more on the side the wheel is off the plan on, 5 frames in a row at least every 0.35 s, without
    # ever staying 0.5 s (that would be the 0x240 HandsOn state, which pauses the monitors on every firmware). Held for
    # as long as it lasts; the older pair trips there (its yield gives up a third of the target at 19 counts, not all).
    # Under 15 counts, the other sign, or shorter runs: the usual trip, in the older pair's time or sooner
    def unknown(s, i):
      s.stuck = True
    for tq in (lambda i: 0, lambda i: -14, lambda i: 19 if i % 49 < 47 else 0, lambda i: -40 if i % 10 < 4 else 0):
      old = self._out(AngleEpsCar(), unknown, lambda i, tq=tq: tq(i) if i >= 450 else 0)
      new = self._out(Rev27EpsCar(), unknown, lambda i, tq=tq: tq(i) if i >= 450 else 0)
      # (the older pair never trips under the 40-count runs: its yield gives the whole target up to them)
      assert new is not None and new[0] <= 1.7 and (old is None or new[0] <= old[0] + 0.15), (new, old)
    old = self._out(AngleEpsCar(), unknown, lambda i: -19 if i >= 450 and i % 49 < 47 else 0)
    assert old is not None and old[0] <= 1.7
    assert self._out(Rev27EpsCar(), unknown, lambda i: -19 if i >= 450 and i % 49 < 47 else 0) is None
    assert self._out(Rev27EpsCar(), unknown, lambda i: -16 if i >= 450 and i % 35 < 5 else 0) is None

  def test_a_faulty_eps_with_a_sensor_that_reads_a_hand(self):
    # what is left, stated: AUTH 0 and DRV_OPPOSE for no reason AND 0x240 reading 30 counts against the demand for 6
    # frames in a row every 0.3 s. Nothing tells that from a hand: held for as long as it lasts with no fault and no
    # alert (the target stays the plan), as the 0x240 HandsOn state would be on any firmware if the torque stayed 0.5 s.
    # The same sensor with the EPS not saying so, or saying it with the other sign, is caught as above
    tq = lambda i: -30 if i >= 450 and i % 30 < 6 else 0   # noqa: E731
    assert self._out(Rev27EpsCar(), self._dead_and_lying, tq) is None
    for fault, torque in ((self._dead, lambda i: 30 if i >= 450 and i % 30 < 6 else 0),):
      out = self._out(Rev27EpsCar(), fault, torque)
      assert out is not None and out[0] <= 2.0
