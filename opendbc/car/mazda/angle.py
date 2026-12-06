"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

In-EPS angle steering for the KSD5 EPS, wire protocol M1 with telemetry layout 2
(zoompilot-research eps_angle/spec/protocol_m1.md, revision 2).

openpilot sends a target steering angle in the existing LKAS frame 0x243 and a position loop inside the
modified EPS turns it into torque. The EPS answers with 0x6B2 and 0x6B3, both every 3rd EPS tick (12 ms),
but only while it is in angle mode and the stock LKAS has it on its output path. Their absence is normal.

The contract with the EPS:
- Both telemetry counters are 0 on the first frame of a run (after power-up, a stock-mode tick or a call
  gap), then 1..15 with next(c) = c % 15 + 1. A 0x6B2 counts as fresh only as the second continuous frame
  of its sequence or later; counter 0 drops all freshness and the engage hold and starts them again.
- STANDBY (mode 1), target = the wheel angle, until a fresh 0x6B2 shows ARMED, REF_LATCHED and no FAULT,
  and a 0x6B3 IDENT page shows BUILD 0x02 (every 0x6B3: LAYOUT 2). STANDBY_HOLD_FRAMES of that, answered
  with NO_REQUEST, are kept as an extra on top of ARMED.
- DRIVE (mode 2) with the planned angle while that holds. Back to STANDBY as soon as it stops holding,
  when the EPS has not reported STEERING within ENGAGE_GRACE_FRAMES of DRIVE, or when the panda refused
  a DRIVE frame. Never a torque frame: an angle EPS gets zero torque from this side, whatever happens.

Every angle on the wire is in the sign and zero of 0x082 STEER_ANGLE (openpilot steeringAngleDeg).
"""
from enum import IntEnum

import numpy as np

from opendbc.car import structs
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
BUILD_ID = 0x02           # the only EPS build this code speaks to (revision 2), 0x6B3 page IDENT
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

# ---- timing, in carState / control frames (100 Hz) ----
# A fresh 0x6B2 older than this many frames no longer allows DRIVE. The spec allows three 0x6B2 periods
# (36 ms, the panda's MAZDA_ANGLE_FB_MAX_AGE); two carState frames stay inside that.
FB_SEND_FRAMES = 2
FB_STREAK = 2               # continuous 0x6B2 a fresh one needs after a jump; counter 0 counts as the first
STANDBY_HOLD_FRAMES = 5     # STANDBY frames with ARMED and NO_REQUEST before any DRIVE: an extra on top of ARMED
ENGAGE_GRACE_FRAMES = 10    # DRIVE frames the EPS gets to report STEERING (0x6B2 lags by up to 3 EPS ticks)
MISMATCH_FRAMES = 10        # the gross THETA vs 0x082 check must fail this long (Honda's 100 ms)


def get_safety_CP():
  # The panda's row is the CX-5 2022's vehicle model, whatever the CarParams carry later.
  from opendbc.car.mazda.interface import CarInterface
  return CarInterface.get_non_essential_params("MAZDA_CX5_2022")


class AngleLimits:
  # apply_steer_angle_limits_vm's view: the 3.6 m/s^2 and 3.6 m/s^3 limits and the EPS cap
  ANGLE_LIMITS = AngleSteeringLimitsVM(PANDA_MAX_ANGLE / DEG_TO_CAN)
  STEER_STEP = 1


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
  """

  def __init__(self):
    self.counter: int | None = None   # last good 0x6B2's counter
    self.streak = 0                   # continuous 0x6B2 up to the last good one, counter 0 counting as one
    self.fast: dict | None = None     # last good 0x6B2
    self.slow: dict | None = None     # last good 0x6B3
    self.pages: dict[int, dict] = {}  # last good 0x6B3 of each page, for logs
    self.fresh_this_frame = False
    self.restart_this_frame = False
    self.restarted = False            # a counter 0 arrived in the last carState frame
    self.frames_since_fresh = FB_SEND_FRAMES + 1
    self.seen = False                 # any good 0x6B2 this ignition
    self.restarts = 0                 # runs started (counter 0), for logs
    self.build_ok = False             # an IDENT page with BUILD_ID
    self.build_bad = False            # a good 0x6B3 this code does not speak: sticky
    self.mismatch_frames = 0
    self.bad_frames = 0               # checksum or length failures, for logs

  def add_frame(self, addr: int, dat: bytes) -> None:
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
      elif self.counter is not None and c == next_counter(self.counter):
        self.streak = min(self.streak + 1, FB_STREAK)
      else:
        self.streak = 0
      self.counter = c
      self.seen = True
      self.fast = fast
      self.fresh_this_frame |= self.in_sequence
    elif addr == FB_SLOW_ADDR:
      slow = decode_slow(dat)
      self.slow = slow
      self.pages[slow["page"]] = slow
      if not slow_frame_ok(slow):
        self.build_bad = True
      elif slow["page"] == Page.IDENT:
        self.build_ok = True

  def update(self, sas_deg: float) -> None:
    """Once per carState frame, after the frame's 0x6B2 / 0x6B3 were added."""
    self.frames_since_fresh = 0 if self.fresh_this_frame else min(self.frames_since_fresh + 1, 255)
    self.fresh_this_frame = False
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
    return self.fast is not None and self.in_sequence and self.frames_since_fresh <= FB_SEND_FRAMES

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
  def ready(self) -> bool:
    """DRIVE may be sent: a fresh 0x6B2 with ARMED, REF_LATCHED and no FAULT, the right build, no gross mismatch."""
    return (self.fresh and self.fast["armed"] and self.fast["ref_latched"] and not self.fast["fault"] and self.build_ok
            and not self.build_bad and not self.mismatch)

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
    self.not_running = False        # the last DRIVE ended because the EPS never reported STEERING

  def max_angle(self, v_ego_raw: float) -> float:
    return min(get_max_angle_vm(max(v_ego_raw, 1.), self.VM, AngleLimits), AngleLimits.ANGLE_LIMITS.STEER_ANGLE_MAX)

  def update(self, lat_active: bool, desired_deg: float, wheel_deg: float, v_ego_raw: float, fb: AngleFeedback,
             drive_rejected: bool) -> tuple[int, int]:
    """(mode, target in 0.1 deg) for this frame."""
    if fb.restarted:
      # a new telemetry run (counter 0): the EPS came back from a call gap or a stock period and is not
      # steering. Whatever was held before it does not count, even if the run is already fresh again.
      self.drive = False
      self.standby_frames = 0
    if self.drive:
      keep = lat_active and fb.ready and not drive_rejected
      running = fb.reason in DRIVE_REASONS or self.drive_frames < ENGAGE_GRACE_FRAMES
      self.not_running = keep and not running
      if not (keep and running):
        self.drive = False
        self.standby_frames = 0
    elif (lat_active and fb.ready and fb.reason == Reason.NO_REQUEST and self.standby_frames >= STANDBY_HOLD_FRAMES
          and not drive_rejected and abs(wheel_deg) <= self.max_angle(v_ego_raw)):
      # the first DRIVE target is one step from the wheel, as the panda requires
      self.drive = True
      self.drive_frames = 0
      self.apply_angle_last = wheel_deg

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
    return MODE_STANDBY, int(np.clip(round(wheel_deg * DEG_TO_CAN), -PANDA_MAX_ANGLE, PANDA_MAX_ANGLE))


def angle_eps_fw(car_fw: list[structs.CarParams.CarFw]) -> set[bytes]:
  return {fw.fwVersion for fw in car_fw if fw.ecu == 'eps'}
