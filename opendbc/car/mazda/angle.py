"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

In-EPS angle steering for the KSD5 EPS, wire protocol M1 with telemetry layout 2
(zoompilot-research eps_angle/spec/protocol_m1.md, revision 2.1).

openpilot sends a target steering angle in the existing LKAS frame 0x243 and a position loop inside the
modified EPS turns it into torque. The EPS answers with 0x6B2 and 0x6B3, both every 3rd EPS tick (12 ms),
but only while it is in angle mode and the stock LKAS has it on its output path. Their absence is normal.
On the tick ARMED falls, a call gap is predicted or a fault latches it sends a closing pair at once (4-8 ms
after the last), so the last frame before any silence shows ARMED 0.

The contract with the EPS:
- Both telemetry counters are 0 on the first frame of a run (after power-up, a stock-mode tick or a call
  gap), then 1..15 with next(c) = c % 15 + 1. A 0x6B2 counts as fresh only as the second continuous frame
  of its sequence or later; counter 0 drops all freshness and the engage hold and starts them again.
- STANDBY (mode 1), target = the wheel angle (0x082), until a fresh 0x6B2 shows ARMED, REF_LATCHED and no FAULT,
  and a 0x6B3 IDENT page shows BUILD 0x03 (every 0x6B3: LAYOUT 2). STANDBY_HOLD_FRAMES of that, answered
  with NO_REQUEST, are kept as an extra on top of ARMED.
- openpilot's own check of the EPS's latched reference (RefCheck): THETA (0x6B2) against 0x082. No DRIVE
  until a still-wheel estimate of the latched offset exists and is small, and none while |THETA - 0x082 -
  offset| stays above a rate-dependent bound; both clear by themselves.
- openpilot's measured angle (carState steeringAngleDeg) is 0x082 plus that offset: THETA's frame, the one
  the EPS closes its loop in, so a latched offset is not a standing target error. The panda still gets
  0x082 in STANDBY, and the first DRIVE target is the last STANDBY target.
- DRIVE (mode 2) with the planned angle while that holds. Back to STANDBY as soon as it stops holding,
  when the EPS has not reported STEERING within ENGAGE_GRACE_FRAMES of DRIVE, or when the panda refused
  a DRIVE frame. Never a torque frame: an angle EPS gets zero torque from this side, whatever happens.

Every angle on the wire is in the sign and zero of 0x082 STEER_ANGLE (openpilot steeringAngleDeg).
"""
from collections import deque
from enum import IntEnum

import numpy as np

from opendbc.car import DT_CTRL, structs
from opendbc.car.lateral import AngleSteeringLimitsVM, apply_steer_angle_limits_vm, get_max_angle_vm
from opendbc.car.vehicle_model import VehicleModel

# ---- 0x243, M1 frame (protocol_m1.md section 2) ----
LKAS_ADDR = 0x243
REQ_ZERO = 0x800          # LKAS_REQUEST held at zero torque in every angle frame
MARKER = 0x5              # P+8 [11:8]; the stock camera and the torque path send 0x8 (BIT_1) there
MODE_STANDBY = 1
MODE_DRIVE = 2
TARGET_MIN = -(1 << 13)   # signed 14 bit, 0.1 deg
TARGET_MAX = (1 << 13) - 1
DEG_TO_CAN = 10

# ---- 0x6B2 / 0x6B3 (protocol_m1.md section 3) ----
FB_FAST_ADDR = 0x6B2
FB_SLOW_ADDR = 0x6B3
SAS_ADDR = 0x082          # STEER: the angle the target, THETA and the panda all use
BUILD_ID = 0x03           # the only EPS build this code speaks to (revision 2.1), 0x6B3 page IDENT
LAYOUT_VERSION = 2        # telemetry layout, every 0x6B3 byte 0 [7:4]
CTR_RESTART = 0           # both counters: the first frame of a run, never inside one


class Page(IntEnum):
  """0x6B3 byte 1 [7:5]: which payload bytes 4-6 carry. A run starts with IDENT."""
  IDENT = 0               # BUILD_ID, CAL_ID
  LAW = 1                 # AUTH, LAW_LATCHED / LAW_GL, DRIVER
  LOOP = 2                # I_TERM, D_PRE
  MOTOR = 3               # MOTOR (0xFFF850DE)
  TBAR = 4                # TBAR (-0xFFF8500C)


def next_counter(c: int) -> int:
  """The counter that continues c: 1..15 cycling, 0 never inside a run."""
  return c % 15 + 1


class Reason(IntEnum):
  STEERING = 0
  NO_REQUEST = 1          # stock frames or STANDBY
  MODE_SWITCH_PENDING = 2
  PROTOCOL = 3
  JUMP = 4
  STALE = 5
  ANGLE_INVALID = 6
  AUTHORITY_ZERO = 7      # the EPS's override law holds the gain at zero: the driver has the wheel
  STOCK_INHIBIT = 8
  ANGLE_MISMATCH = 9
  CAL_INVALID = 10        # never clears on the EPS


# Reasons under which a DRIVE stream is working as intended
DRIVE_REASONS = (Reason.STEERING, Reason.AUTHORITY_ZERO)

# ---- the panda's row: mazda.h MAZDA_ANGLE_LIMITS / MAZDA_ANGLE_PARAMS, the spec's consts.panda_row() ----
# The EPS clamp and jump rows were generated never tighter than this model, so the panda is the
# limit that binds. The vehicle model is the CX-5 2022's (MAZDA_CX5_2022: wheelbase 2.698,
# steerRatio 18.1, centerToFront 0.41 wb, tireStiffnessFactor 1.0).
PANDA_MAX_ANGLE = 4700    # 0.1 deg: the EPS's absolute cap (CAP_DEG 470)
PANDA_FREQUENCY = 100     # Hz
PANDA_SLIP_FACTOR = -0.0006216761363459784
PANDA_STEER_RATIO = 18.1
PANDA_WHEELBASE = 2.698

# the platforms whose vehicle model the panda row is
ANGLE_PLATFORMS = ("MAZDA_CX5_2022",)

# ---- timing ----
# The car side's age limit on the latest fresh 0x6B2, in host time (the CAN batch times card gets). The
# panda enforces the spec's three 0x6B2 periods (36 ms, MAZDA_ANGLE_FB_MAX_AGE) on its own MCU clock, at
# RX interrupt and TX hook, so host delivery jitter cannot reach it. Host-side delivery jitters by up to
# 43 ms on a comma device (honda_review RESPONSE 5), where a 32 ms window tripped 5-26 times a minute; so
# this side only keeps DRIVE off when telemetry has really stopped and leaves the 36 ms to the panda. A
# DRIVE the panda refuses in between ends DRIVE here too (drive_rejected).
FB_HOST_MAX_AGE_S = 0.1
FB_STREAK = 2               # continuous 0x6B2 a fresh one needs after a jump; counter 0 counts as the first
STANDBY_HOLD_FRAMES = 5     # STANDBY frames with ARMED and NO_REQUEST before any DRIVE: an extra on top of ARMED
ENGAGE_GRACE_FRAMES = 10    # DRIVE frames the EPS gets to report STEERING (0x6B2 lags by up to 3 EPS ticks)
ENGAGE_GRACE_S = 0.1        # and at least this much host time, whatever the frame cadence
MISMATCH_FRAMES = 10        # the gross THETA vs 0x082 check must fail this long (Honda's 100 ms)

# ---- openpilot's reference check: d = THETA - 0x082 (RefCheck) ----
# Sources: zoompilot-research eps_angle/angle_tol/REPORT.md sections 4 and 5 (owner's car, 454 routes, 82.7 h
# after the latch, dev 62.0 h and held out 20.7 h) and control/rev2/REPORT.md section 6.
# Each 0x6B2 is paired with the mean of the two 0x082 frames around it in arrival order (continuous 0x082
# counter): the 0x082 period is 15 ms, so the residual skew is about +-7.5 ms plus the sensor's bus lag
# (fitted 0-14 ms), within the firmware-timing variants v2 / v3 the tables were made with.
# (a) the latched offset x: the median of d over REF_OFFSET_SAMPLES pairs taken on quiet ticks, the
# definition angle_tol's x uses (|w| < 3 deg/s, |ts| < 5 counts; median of SAS - angle 1), here also near
# centre, which keeps the scale error (0.25 % median, 1.05 % p5) under 0.16 deg. Its spread with the
# first-drive calibration's still-wheel latch (latch_tol 1.5 deg, latch_w_max 5 deg/s; angle_tol
# tables/dev_latch.md, heldout_latch.md "still, cave proxy, 1.5"): |x| p99 1.17, max 1.26 deg dev (183
# drives), max 0.90 held out (47). REF_OFFSET_MAX_DEG is the spec's 1.5 deg (REPORT known limit 3). A
# latch taken while the wheel moves (no still gate) reaches 2.42 deg and would be refused: the safe side.
REF_STILL_RATE = 3.         # deg/s, |0x6B2 RATE|
REF_STILL_TORQUE = 5        # 0x240 torque sensor counts (carState steeringTorque); twist 0.038 deg per count
REF_STILL_ANGLE = 15.       # deg, |0x082|
REF_OFFSET_SAMPLES = 50     # quiet pairs per estimate, about 0.75 s at the 0x082 rate; again after every new run
REF_OFFSET_MAX_DEG = 1.5    # |offset| above this: no DRIVE (not latching: the estimate follows the latest pairs)
# (b) the consistency check, every pair (one per 0x6B2, 12 ms), on d minus the offset estimate, so that a
# constant offset alone never trips it (the offset gate above handles that, and does not latch):
# |d - offset| > T0 + KW |rate| + KT |torque| on REF_DYN_SAMPLES pairs in a row (96 ms) drops to STANDBY.
# Temporary (honda_review RESPONSE 2: a latching op-side check blocked a whole drive): it clears by itself
# once THETA is seen to follow 0x082 again, REF_RECOVER_SAMPLES pairs inside REF_RECOVER_BAND_DEG of the
# offset frozen at the trip (kept across a new run), in a row, at |rate| <= REF_RECOVER_RATE, spread over REF_RECOVER_SPAN_DEG of wheel
# angle. A sign flip cannot show that: its d - offset is -2 x (wheel - where it flipped), inside 1 deg only
# within 0.5 deg of one angle. A new reference (REF_LATCHED 0) clears it too. Largest sustained excess
# on the logs at KW 20-30 ms, KT 0.05, M = 25 ticks (100 ms), worst timing model v3 (angle_tol
# tables/dev_alt.md, heldout_alt.md): 3.13 deg dev, 2.28 held out (4.10 / 3.18 without the torque term).
# T0 4 deg leaves margin 1.28 on dev and 1.75 held out, against the firmware's 6 deg static term over 40 ms.
REF_DYN_T0_DEG = 4.
REF_DYN_KW_S = 0.03         # s of wheel rate: covers the pairing skew and the 0x082's lag
REF_DYN_KT_DEG = 0.05       # deg per 0x240 count: twist, fitted 0.038
REF_DYN_SAMPLES = 8
REF_RECOVER_BAND_DEG = 1.
REF_RECOVER_RATE = 20.      # deg/s
REF_RECOVER_SPAN_DEG = 3.
REF_RECOVER_SAMPLES = 25
# (a') openpilot's measured angle is THETA's frame: 0x082 plus the offset estimate (clipped to the gate), moved
# toward a new estimate at most REF_MEAS_SLEW_DEG_S and held when there is none (no telemetry, a new run),
# so steeringAngleDeg never steps. DRIVE waits until it is within REF_MEAS_SETTLED_DEG of the estimate.
REF_MEAS_SLEW_DEG_S = 2.
REF_MEAS_SETTLED_DEG = 0.2


def get_safety_CP():
  # The panda's row is the CX-5 2022's vehicle model, whatever the CarParams carry later.
  from opendbc.car.mazda.interface import CarInterface
  return CarInterface.get_non_essential_params("MAZDA_CX5_2022")


# The commanded angle never moves faster than this (spec revision 2.1, opendbc / panda changes): on top of
# the vehicle model's jerk limit, which allows far more below about 9 m/s (10000 deg/s at 1 m/s).
MAX_ANGLE_RATE_DEG_S = 250.


class AngleLimits:
  # apply_steer_angle_limits_vm's view: the 3.6 m/s^2 and 3.6 m/s^3 limits, the EPS cap, and the rate cap
  # (MAX_ANGLE_RATE is per frame)
  STEER_STEP = 1
  ANGLE_LIMITS = AngleSteeringLimitsVM(PANDA_MAX_ANGLE / DEG_TO_CAN, MAX_ANGLE_RATE=MAX_ANGLE_RATE_DEG_S * DT_CTRL * STEER_STEP)


# ---- checksums ----
def lkas_checksum(dat: bytes | bytearray) -> int:
  """0x243 checksum (the EPS's, 0x48342-0x483C2): the stock torque frames and the M1 frames alike."""
  ctr = dat[0] >> 4
  req = ((dat[0] & 0xF) << 8) | dat[1]
  p7 = dat[3] >> 6
  p8 = ((dat[3] & 0x3F) << 6) | (dat[4] >> 2)
  pa = ((dat[4] & 0x3) << 10) | (dat[5] << 2) | (dat[6] >> 6)
  pc = (dat[6] >> 4) & 0x3
  p13 = (dat[6] >> 3) & 0x1
  s = (dat[2] + (req >> 8) + ctr + req + (((p7 & 0x3) << 4) | (p8 >> 8)) + p8 + (pa >> 6) +
       (((pa & 0x3F) << 2) | (pc & 0x3)) + p13)
  return ~s & 0xFF


def fb_checksum(addr: int, dat: bytes | bytearray) -> int:
  """0x6B2 / 0x6B3 checksum: byte 7 = ~(sum of bytes 0-6 + both address bytes)."""
  return ~(sum(dat[:7]) + (addr >> 8) + (addr & 0xFF)) & 0xFF


def decode_m1(dat: bytes | bytearray) -> dict:
  """The fields of a 0x243 as the EPS parses them (cam243_parse), with the M1 view of P+8 / P+0xA."""
  p8 = ((dat[3] & 0x3F) << 6) | (dat[4] >> 2)
  pa = ((dat[4] & 0x3) << 10) | (dat[5] << 2) | (dat[6] >> 6)
  target = ((p8 & 0x3) << 12) | pa
  if target & 0x2000:
    target -= 0x4000
  return {"ctr": dat[0] >> 4, "req": ((dat[0] & 0xF) << 8) | dat[1], "b2": dat[2], "p7": dat[3] >> 6, "p8": p8, "pa": pa,
          "marker": p8 >> 8, "mode": (p8 >> 6) & 0x3, "reserved": (p8 >> 2) & 0xF, "target": target,
          "pc": (dat[6] >> 4) & 0x3, "p13": (dat[6] >> 3) & 0x1, "low": dat[6] & 0x7, "chk": dat[7]}


def _s12(x: int) -> int:
  return x - 0x1000 if x & 0x800 else x


def decode_fast(dat: bytes | bytearray) -> dict:
  """0x6B2, layout 2 (protocol_m1.md 3.1)."""
  theta = int.from_bytes(dat[0:2], "big", signed=True)
  ref = int.from_bytes(dat[2:4], "big", signed=True)
  rate = _s12((dat[4] << 4) | (dat[5] >> 4))
  return {"theta_deg": theta / 16., "ref_deg": ref / 10., "rate_deg_s": rate * 0.498,
          "running": bool(dat[5] & 0x8), "ref_latched": bool(dat[5] & 0x4), "armed": bool(dat[5] & 0x2), "fault": bool(dat[5] & 0x1),
          "reason": dat[6] >> 4, "counter": dat[6] & 0xF}


def decode_slow(dat: bytes | bytearray) -> dict:
  """0x6B3, layout 2 (protocol_m1.md 3.2): the flags and the slot in every frame, then the page payload.
  Raw units: slot and MOTOR native EPS sign, I_TERM / D_PRE output units, TBAR and DRIVER 0x082 sign."""
  page = dat[1] >> 5
  d = {"layout": dat[0] >> 4, "counter": dat[0] & 0xF, "page": page,
       "tgt_clamp": bool(dat[1] & 0x10), "shaper_clamp": bool(dat[1] & 0x8), "stock_clip": bool(dat[1] & 0x4),
       "rl_active": bool(dat[1] & 0x2), "d_sat": bool(dat[1] & 0x1), "slot": int.from_bytes(dat[2:4], "big", signed=True)}
  if page == Page.IDENT:
    d.update(build=dat[4], cal_id=int.from_bytes(dat[5:7], "big"))
  elif page == Page.LAW:
    d.update(authority=dat[4], law_latched=bool(dat[5] & 0x80), law_gain=dat[5] & 0x7F,
             driver=int.from_bytes(dat[6:7], "big", signed=True))
  elif page == Page.LOOP:
    w = int.from_bytes(dat[4:7], "big")
    d.update(i_term=_s12(w >> 12), d_pre=_s12(w & 0xFFF))
  elif page == Page.MOTOR:
    d.update(motor=int.from_bytes(dat[4:6], "big", signed=True))
  elif page == Page.TBAR:
    d.update(tbar=int.from_bytes(dat[4:6], "big", signed=True))
  return d


def slow_frame_ok(slow: dict) -> bool:
  """A 0x6B3 this code speaks (mazda.h mazda_angle_rx_unchecked): LAYOUT 2 on every frame, a page layout 2
  has, BUILD_ID on IDENT pages, and a run (counter 0) that starts on IDENT. Anything else is sticky."""
  if slow["layout"] != LAYOUT_VERSION or slow["page"] > max(Page):
    return False
  if slow["page"] == Page.IDENT:
    return slow["build"] == BUILD_ID
  return slow["counter"] != CTR_RESTART


def sas_angle(dat: bytes | bytearray) -> float | None:
  """0x082 STEER_ANGLE in deg, or None if its checksum (byte 4, mazda.h mazda_steer_checksum_valid) fails."""
  if len(dat) != 8:
    return None
  raw15 = int.from_bytes(dat[2:4], "big") >> 1
  if (~(((raw15 >> 8) & 0x7F) + (raw15 & 0xFF) + (dat[5] >> 4)) & 0xFF) != dat[4]:
    return None
  return (raw15 - 16000) / 10.


class RefCheck:
  """openpilot's check of the EPS's latched reference: d = THETA - 0x082, which the firmware cannot see
  (control/rev2/REPORT.md 6). A wrong latch makes the EPS steer to the target minus the error and hold it,
  and it masks a later sign flip from the firmware's own mismatch check.

  - offset: the median of d over the last REF_OFFSET_SAMPLES quiet pairs, None until there are that
    many. DRIVE needs it known and within REF_OFFSET_MAX_DEG. Not latching: it follows the latest quiet
    pairs. Started over on every new telemetry run and every new reference.
  - tripped: |d - offset| stayed above the rate-dependent bound for REF_DYN_SAMPLES pairs. Not latching:
    it clears once THETA follows 0x082 over a span of wheel angle (see the constants), or with a new
    reference. Nothing here can make the EPS re-latch.
  """

  def __init__(self):
    self.window: deque[float] = deque(maxlen=REF_OFFSET_SAMPLES)
    self.over = 0
    self.tripped = False
    self.trip_offset: float | None = None   # the offset the recovery is judged against, frozen at the trip
    self.agree = 0
    self.agree_lo = self.agree_hi = 0.
    self.trips = 0                    # for logs
    self.d: float | None = None       # the latest d, for logs
    self.samples = 0                  # pairs since the last reset, for logs

  def reset(self, keep_trip: bool) -> None:
    """A new run (keep_trip): the offset is estimated again; a trip stays, still judged against the offset
    frozen at the trip (the reference is the same one, and a new estimate could be taken under the fault).
    A new reference: everything goes."""
    self.window.clear()
    self.over = 0
    self.tripped = self.tripped and keep_trip
    if not self.tripped:
      self.trip_offset = None
    self.agree = 0

  def add(self, d: float, rate: float, sas: float, torque: float) -> None:
    self.d = d
    self.samples += 1
    if abs(rate) <= REF_STILL_RATE and abs(torque) <= REF_STILL_TORQUE and abs(sas) <= REF_STILL_ANGLE:
      self.window.append(d)
    off = self.offset
    if not self.tripped:
      if off is None:
        return      # no offset to judge against: nothing is steered then either
      tol = REF_DYN_T0_DEG + REF_DYN_KW_S * abs(rate) + REF_DYN_KT_DEG * abs(torque)
      self.over = min(self.over + 1, 255) if abs(d - off) > tol else 0
      if self.over >= REF_DYN_SAMPLES:
        self.tripped, self.trip_offset, self.agree = True, off, 0
        self.trips += 1
      return
    # recovery: an unbroken run of pairs inside the band of the frozen offset, any other pair starts it over
    assert self.trip_offset is not None
    if abs(d - self.trip_offset) <= REF_RECOVER_BAND_DEG and abs(rate) <= REF_RECOVER_RATE:
      self.agree_lo, self.agree_hi = (sas, sas) if self.agree == 0 else (min(self.agree_lo, sas), max(self.agree_hi, sas))
      self.agree += 1
      if self.agree >= REF_RECOVER_SAMPLES and self.agree_hi - self.agree_lo >= REF_RECOVER_SPAN_DEG:
        self.tripped, self.trip_offset, self.over, self.agree = False, None, 0, 0
    else:
      self.agree = 0

  @property
  def offset(self) -> float | None:
    return float(np.median(self.window)) if len(self.window) == REF_OFFSET_SAMPLES else None

  @property
  def offset_bad(self) -> bool:
    off = self.offset
    return off is not None and abs(off) > REF_OFFSET_MAX_DEG

  @property
  def ok(self) -> bool:
    off = self.offset
    return off is not None and abs(off) <= REF_OFFSET_MAX_DEG and not self.tripped


class AngleFeedback:
  """The EPS's angle telemetry, from raw 0x6B2 / 0x6B3 frames on the main bus.

  Kept out of the CANParser on purpose: the frames come and go with the EPS's output path, so they
  must never count toward canValid, and their checksum and counter are checked here exactly as the
  panda checks them (mazda.h mazda_angle_rx_unchecked):
  - a frame counts only with a good checksum and length;
  - counter 0 starts a new run: everything before it stops counting (freshness, the engage hold);
  - a counter that is neither 0 nor next(previous) is a missed or repeated frame;
  - a 0x6B2 is fresh only as the FB_STREAK-th frame of an unbroken sequence or later (counter 0 counts
    as the first), and only its own flags count: ARMED, REF_LATCHED, FAULT.
  The interface also feeds 0x082 in arrival order, for RefCheck's pairing, and the host time of each CAN
  batch (t_ns): the age of the latest fresh 0x6B2 is judged on that clock (FB_HOST_MAX_AGE_S). Bursts and
  gaps in delivery move both ends of that age together.
  """

  def __init__(self):
    self.counter: int | None = None   # last good 0x6B2's counter
    self.streak = 0                   # continuous 0x6B2 up to the last good one, counter 0 counting as one
    self.fast: dict | None = None     # last good 0x6B2
    self.slow: dict | None = None     # last good 0x6B3
    self.pages: dict[int, dict] = {}  # last good 0x6B3 of each page, for logs
    self.restart_this_frame = False
    self.restarted = False            # a counter 0 arrived in the last carState frame
    self.now_ns = 0                   # newest CAN batch time seen
    self.fast_ns: int | None = None   # batch time of the latest good 0x6B2
    self.last_update_ns: int | None = None
    self.meas_offset = 0.             # deg added to 0x082 for openpilot's measured angle (THETA's frame)
    self.seen = False                 # any good 0x6B2 this ignition
    self.restarts = 0                 # runs started (counter 0), for logs
    self.build_ok = False             # an IDENT page with BUILD_ID
    self.build_bad = False            # a good 0x6B3 this code does not speak: sticky
    self.mismatch_frames = 0
    self.bad_frames = 0               # checksum or length failures, for logs
    self.ref = RefCheck()
    self.sas: float | None = None     # last good 0x082 and its counter
    self.sas_ctr: int | None = None
    self.pending: list[tuple[float, float]] = []   # (THETA, RATE) of latched 0x6B2 since that 0x082
    self.pairs: list[tuple[float, float, float]] = []  # (d, RATE, 0x082) not yet given to RefCheck

  def add_frame(self, addr: int, dat: bytes, t_ns: int | None = None) -> None:
    t = self.now_ns if t_ns is None else t_ns
    self.now_ns = max(self.now_ns, t)
    if addr == SAS_ADDR:
      self._add_sas(dat)
      return
    if len(dat) != 8 or fb_checksum(addr, dat) != dat[7]:
      self.bad_frames += 1
      return
    if addr == FB_FAST_ADDR:
      fast = decode_fast(dat)
      c = fast["counter"]
      if c == CTR_RESTART:
        # resumed after a call gap or a stock period: a new run, nothing before it counts
        self.streak = 1
        self.restart_this_frame = True
        self.restarts += 1
        self.mismatch_frames = 0
        # a new run may carry a reference latched while no telemetry was sent: estimate it again
        self.ref.reset(keep_trip=True)
        self.pairs.clear()
        self.pending.clear()
      elif self.counter is not None and c == next_counter(self.counter):
        self.streak = min(self.streak + 1, FB_STREAK)
      else:
        self.streak = 0
      self.counter = c
      self.seen = True
      self.fast = fast
      self.fast_ns = t
      if fast["ref_latched"]:
        self.pending.append((fast["theta_deg"], fast["rate_deg_s"]))
      else:
        # no reference (yet, or the EPS dropped it on ANGLE_MISMATCH): whatever was learnt about the old one goes
        self.ref.reset(keep_trip=False)
        self.pairs.clear()
        self.pending.clear()
    elif addr == FB_SLOW_ADDR:
      slow = decode_slow(dat)
      self.slow = slow
      self.pages[slow["page"]] = slow
      if not slow_frame_ok(slow):
        self.build_bad = True
      elif slow["page"] == Page.IDENT:
        self.build_ok = True

  def _add_sas(self, dat: bytes) -> None:
    sas = sas_angle(dat)
    if sas is None:
      return
    ctr = dat[5] >> 4
    if self.sas is not None and self.sas_ctr is not None and ctr == (self.sas_ctr + 1) % 16:
      mid = (self.sas + sas) / 2.
      self.pairs.extend((theta - mid, rate, mid) for theta, rate in self.pending)
    self.pending.clear()
    self.sas, self.sas_ctr = sas, ctr

  def update(self, sas_deg: float, torque: float = 0., now_ns: int | None = None) -> None:
    """Once per carState frame, after the frame's 0x6B2 / 0x6B3 / 0x082 were added. sas_deg: 0x082 as parsed,
    torque: 0x240 counts, now_ns: the newest CAN batch time of this frame."""
    if now_ns is not None:
      self.now_ns = max(self.now_ns, now_ns)
    for d, rate, sas in self.pairs:
      self.ref.add(d, rate, sas, torque)
    self.pairs.clear()
    # openpilot's measured angle follows THETA's frame: 0x082 + the offset estimate, slewed, held without one
    dt = 0. if self.last_update_ns is None else min(max((self.now_ns - self.last_update_ns) * 1e-9, 0.), 0.1)
    self.last_update_ns = self.now_ns
    target = self.meas_target
    if target is not None:
      step = REF_MEAS_SLEW_DEG_S * dt
      self.meas_offset += float(np.clip(target - self.meas_offset, -step, step))
    self.restarted = self.restart_this_frame
    self.restart_this_frame = False
    # Gross cross-check of the EPS's own angle against 0x082 (Honda's linear-angle guard): catches a
    # sign or reference error on the EPS side. Not sticky: the EPS can re-latch its reference.
    if self.fresh and self.fast["ref_latched"] and abs(self.fast["theta_deg"] - sas_deg) > 10. + 0.25 * abs(sas_deg):
      self.mismatch_frames = min(self.mismatch_frames + 1, 255)
    else:
      self.mismatch_frames = 0

  @property
  def in_sequence(self) -> bool:
    """The last good 0x6B2 is far enough into an unbroken sequence to count."""
    return self.streak >= FB_STREAK

  @property
  def fresh(self) -> bool:
    return (self.fast is not None and self.in_sequence and self.fast_ns is not None
            and self.now_ns - self.fast_ns <= FB_HOST_MAX_AGE_S * 1e9)

  @property
  def meas_target(self) -> float | None:
    """Where meas_offset is heading: the offset estimate, clipped to the gate (a refused offset never moves
    openpilot's angle by more than REF_OFFSET_MAX_DEG)."""
    off = self.ref.offset
    return None if off is None else float(np.clip(off, -REF_OFFSET_MAX_DEG, REF_OFFSET_MAX_DEG))

  @property
  def meas_settled(self) -> bool:
    target = self.meas_target
    return target is not None and abs(self.meas_offset - target) <= REF_MEAS_SETTLED_DEG

  @property
  def reason(self) -> int | None:
    return self.fast["reason"] if self.fast is not None else None

  @property
  def cal_id(self) -> int | None:
    ident = self.pages.get(Page.IDENT)
    return ident["cal_id"] if ident is not None else None

  @property
  def mismatch(self) -> bool:
    return self.mismatch_frames >= MISMATCH_FRAMES

  @property
  def ref_blocked(self) -> bool:
    """openpilot's reference check refuses DRIVE for a reason the driver should see: the latched offset is too
    large, or THETA and 0x082 disagreed. Not while the offset is still being estimated."""
    return self.ref.offset_bad or self.ref.tripped

  @property
  def ref_pending(self) -> bool:
    """The EPS is ready and the reference check has found nothing wrong, it only has no settled estimate yet."""
    return self.eps_ready and not self.ref_blocked and not (self.ref.ok and self.meas_settled)

  @property
  def eps_ready(self) -> bool:
    """The EPS's side, what the panda also checks: a fresh 0x6B2 with ARMED, REF_LATCHED and no FAULT, the
    right build; and no gross mismatch."""
    return (self.fresh and self.fast["armed"] and self.fast["ref_latched"] and not self.fast["fault"] and self.build_ok
            and not self.build_bad and not self.mismatch)

  @property
  def ready(self) -> bool:
    """DRIVE may be sent: eps_ready, openpilot's reference check passed, and openpilot's measured angle is in
    THETA's frame (meas_offset settled on the estimate)."""
    return self.eps_ready and self.ref.ok and self.meas_settled

  @property
  def permanent_fault(self) -> bool:
    """Nothing this ignition can fix: a build or layout this code does not speak, or a bad EPS calibration."""
    return self.build_bad or (self.fast is not None and self.fast["fault"] and self.fast["reason"] == Reason.CAL_INVALID)


class AngleSender:
  """STANDBY -> DRIVE -> STANDBY, and the angle on the wire. Limits: apply_steer_angle_limits_vm with the
  panda's own vehicle model at ENGINE_DATA speed (the panda's speed source, which it reads 1 m/s lower)."""

  def __init__(self):
    self.VM = VehicleModel(get_safety_CP())
    self.drive = False
    self.standby_frames = 0
    self.drive_frames = 0
    self.apply_angle_last = 0.
    self.standby_target = 0         # 0.1 deg: the last STANDBY target sent, the EPS's and the panda's last angle
    self.drive_start_ns = 0
    self.not_running = False        # the last DRIVE ended because the EPS never reported STEERING

  def max_angle(self, v_ego_raw: float) -> float:
    return min(get_max_angle_vm(max(v_ego_raw, 1.), self.VM, AngleLimits), AngleLimits.ANGLE_LIMITS.STEER_ANGLE_MAX)

  def update(self, lat_active: bool, desired_deg: float, wheel_deg: float, v_ego_raw: float, fb: AngleFeedback,
             drive_rejected: bool) -> tuple[int, int]:
    """(mode, target in 0.1 deg) for this frame. wheel_deg is 0x082 as the panda measures it (not openpilot's
    measured angle, which is in THETA's frame); desired_deg is in openpilot's frame, as THETA is."""
    if fb.restarted:
      # a new telemetry run (counter 0): the EPS came back from a call gap or a stock period and is not
      # steering. Whatever was held before it does not count, even if the run is already fresh again.
      self.drive = False
      self.standby_frames = 0
    if self.drive:
      keep = lat_active and fb.ready and not drive_rejected
      running = (fb.reason in DRIVE_REASONS or self.drive_frames < ENGAGE_GRACE_FRAMES
                 or fb.now_ns - self.drive_start_ns < ENGAGE_GRACE_S * 1e9)
      self.not_running = keep and not running
      if not (keep and running):
        self.drive = False
        self.standby_frames = 0
    elif (lat_active and fb.ready and fb.reason == Reason.NO_REQUEST and self.standby_frames >= STANDBY_HOLD_FRAMES
          and not drive_rejected and abs(wheel_deg) <= self.max_angle(v_ego_raw)):
      # Resume from the wheel: the first DRIVE target is exactly the last STANDBY target, which the EPS took
      # as its last accepted target and the panda holds as its last angle; the rate limits apply from there.
      self.drive = True
      self.drive_frames = 1
      self.drive_start_ns = fb.now_ns
      self.apply_angle_last = self.standby_target / DEG_TO_CAN
      return MODE_DRIVE, self.standby_target

    if self.drive:
      self.apply_angle_last = apply_steer_angle_limits_vm(desired_deg, self.apply_angle_last, v_ego_raw, wheel_deg, True,
                                                          AngleLimits, self.VM)
      self.drive_frames += 1
      return MODE_DRIVE, int(round(self.apply_angle_last * DEG_TO_CAN))

    # STANDBY: the wheel angle, which the EPS takes as its last accepted target and the panda requires.
    # ARMED in a fresh 0x6B2 (part of fb.ready) is the EPS's own word that it took a STANDBY. The hold
    # is an extra on top of it, not a replacement: it counts only frames the EPS is taking (lateral
    # active, so the panda passes them), reporting ready and NO_REQUEST, and starts over on any other.
    taking = lat_active and not drive_rejected and fb.ready and fb.reason == Reason.NO_REQUEST and not fb.restarted
    self.standby_frames = min(self.standby_frames + 1, 255) if taking else 0
    self.apply_angle_last = wheel_deg
    self.standby_target = int(np.clip(round(wheel_deg * DEG_TO_CAN), -PANDA_MAX_ANGLE, PANDA_MAX_ANGLE))
    return MODE_STANDBY, self.standby_target


def angle_eps_fw(car_fw: list[structs.CarParams.CarFw]) -> set[bytes]:
  return {fw.fwVersion for fw in car_fw if fw.ecu == 'eps'}
