"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

In-EPS angle steering for the KSD5 EPS, wire protocol M1 with telemetry layout 5
(zoompilot-research eps_angle/spec25/protocol_m1.md, revision 2.5; eps_angle/spec26, revision 2.6.x, the same wire).

openpilot sends a target steering angle in the existing LKAS frame 0x243 and a position loop inside the
modified EPS turns it into torque. The EPS answers with 0x6B2 and 0x6B3, both every 3rd EPS tick (12 ms),
but only while it is in angle mode and the stock LKAS has it on its output path. Their absence is normal.
On the tick ARMED falls, a call gap is predicted or a fault latches it sends a closing pair at once (4-8 ms
after the last), so the last frame before any silence shows ARMED 0.

The contract with the EPS:
- Both telemetry counters are 0 on the first two frames of a run (after power-up, a stock-mode tick or a
  call gap), then 1..15 with next(c) = c % 15 + 1. A 0x6B2 counts as fresh only as the second continuous
  frame of its sequence or later; counter 0 drops all freshness and the engage hold and starts them again
  (the second 0 of a run is the same restart).
- STANDBY (mode 1), target = the wheel angle (0x082), until a fresh 0x6B2 shows ARMED, REF_LATCHED and no FAULT,
  and a 0x6B3 IDENT page shows a (BUILD, CAL_ID) pair on this side's list (every 0x6B3: LAYOUT 5).
  STANDBY_HOLD_FRAMES STANDBY frames answered with ARMED and NO_REQUEST are kept as an extra on top of ARMED.
- openpilot's measured angle (carState steeringAngleDeg) is 0x082, as on the torque path. The panda gets 0x082 in
  STANDBY, and the first DRIVE target is the last STANDBY target.
- DRIVE (mode 2) with the planned angle while that holds. Back to STANDBY as soon as it stops holding,
  when the EPS has not reported STEERING within ENGAGE_GRACE_FRAMES of DRIVE, or when the panda refused
  a DRIVE frame. Never a torque frame: an angle EPS gets zero torque from this side, whatever happens.

This file is the standard angle-car path (Tesla's and VW MEB's shape): the EPS checks itself (its tracking self-check,
the driver override), so this side sends the plan under the panda row's limits and turns the EPS's reasons into faults.

Every angle on the wire has the sign of 0x082 STEER_ANGLE (openpilot steeringAngleDeg).
"""
from enum import IntEnum

import numpy as np

from opendbc.car import DT_CTRL, structs
from opendbc.car.carlog import carlog
from opendbc.car.lateral import AngleSteeringLimitsVM, apply_steer_angle_limits_vm, get_max_angle_delta_vm, get_max_angle_vm
from opendbc.car.mazda.angle_v6_rows import CLAMP_ROWS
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

# ---- the fast feedback frame and 0x6B3 (protocol_m1.md section 3) ----
# v5.2 (revision 3.2) sends the fast frame on 0x219, a standard ID below the radar race's holds (extended, base 0x21A)
# and the backlog that drains after them, which kept v5.1's 0x6B2 (the lowest-priority ID on the bus) off it for 40-50 ms.
# Same layout; the checksum covers the ID, so a frame checks only on the ID it was built for. FB_FAST_ADDRS below says
# which build sends on which; the names keep "0x6B2" for the fast frame wherever the ID does not matter.
FB_FAST_ADDR = 0x219        # v5.2
FB_FAST_ADDR_PREV = 0x6B2   # v5.1
FB_SLOW_ADDR = 0x6B3
# The EPS firmware angle mode runs on, as the (BUILD, CAL_ID) pair the 0x6B3 IDENT page reports (mazda_angle.h
# mazda_angle_firmware_known, the same pair, checked by test). CAL_ID is the CRC-16/CCITT-FALSE of the calibration block
# (spec consts.cal_id_of), so the pair pins both the code and the tune openpilot steers with. One pair (owner, 2026-12-11:
# every car runs the current firmware, no backwards compatibility): any other build or calibration is refused for the
# ignition with a permanent cause that says which side needs updating (Cause.BUILD_OLD: the EPS, flash it; BUILD_NEW:
# openpilot; CAL_UNKNOWN: the EPS's calibration, flash it). The earlier firmwares (0x0A, 0x0C, 0x0D, 0x10) are no longer driven;
# eps_flash keeps their release lines to recognise and update them. A new firmware is a new pair here and in mazda_angle.h, in
# the same change. v3 (0x10), v4 (0x11) and v5 (0x12) share one calibration block (0x13B7), so its id alone does not
# tell them apart: the build is checked with it. v5.1 only (owner, 2026-12-16): the v4 bridge is gone, and an older EPS,
# v4 on its layout 4 included, gets BUILD_OLD: update the EPS. v5.2 (0x14, revision 3.2) moves the fast frame
# (0x6B2 -> 0x219) and adds the THETA trim (page TRIM in the second LOOP slot, PAGE_CYCLES; THETA trimmed at speed): its
# layout number and calibration are v5.1's, so both builds are listed with cal_target_r9c while cars move to v5.2, each on
# its own ID (FB_FAST_ADDRS) and page cadence. v5.3 (0x15, revision 3.3) keeps v5.2's wire, IDs and cadence, and runs
# cal_target_r9g: r9c's v12 block unchanged plus a 12-byte block in its second code region (v53_en, set_mask), whose CRC
# continues the v12 block's, so its CAL_ID is its own (spec30 consts.cal_id_of(blob, cal53)). It adds stand-downs the EPS
# reports as STOCK_INHIBIT (no new REASON) and names on existing pages (V53_BUILD). V6 (0x16) keeps v5.3's wire, IDs, cadence
# and flags, adds page LIMIT on two of TRIM's sub-pages (BUILD_PAGES, for logs), and raises the EPS's torque envelope (no
# limit here changes). Only the image for a car is listed (CAL_IDS_V6, with mazda_angle.h MAZDA_ANGLE_CAL_IDS_V6): R-S1, the
# first raised one; until it exists, a placeholder. Its CAL_ID has to be its own: CAL_ID is a checksum of the calibration alone,
# so the same calibration under other code or another ROM torque table looks the same from here. The builder's register refuses a
# second image of a pair, and V6_IMAGE_SHA256 says which image is meant. The stock-authority images (K-S0, R-S0) are proof
# fixtures and are refused; D17a: one final raised image. V6_IMAGES names each, in the same order (the host's
# log-only limit telemetry reads its rows by that name, angle_v6.py). BUILDS is the list; BUILD_ID the newest.
# The EPS checks itself: its tracking self-check ends steering with REASON 15 TRACK_FAULT (the first trip of a power cycle
# clears on a STANDBY, from the second the fault holds until power-off), and it owns the driver override (the hand-over
# latch, REASON 7 / LAW_LATCHED, from stock's exit counter). A run starts only with |THETA - 0x082| within its latch
# tolerance: otherwise REASON 6 ANGLE_INVALID, not latched, tried again every tick (ENGAGE_ACCEPT_S).
V6_BUILD = 0x16
BUILD_ID = V6_BUILD
BUILDS = (0x13, 0x14, 0x15, BUILD_ID)  # v5.1, v5.2, v5.3 and V6: one layout
# cal_target_r9g's CAL_ID (spec30 consts.cal_id_of over the v12 block and the cal53 block: v53_en, set_mask V53_SET_MASK),
# with mazda_angle.h MAZDA_ANGLE_CAL_ID: the V5.3 freeze's value (INTERFACE_CHANGES.md FROZEN). CAL_ID_UNFROZEN is the
# placeholder test_v53_cal_id_is_frozen refuses. r9d's 0x00C9 (set_mask 0x130) is superseded and refused
CAL_ID_UNFROZEN = 0xDEAD
CAL_ID_R9G = 0x6ADB
CAL_ID_R9C = 0xFA90       # cal_target_r9c as calibration v12, v5.1's and v5.2's
# PLACEHOLDER: R-S1's CAL_ID until its image is final (refill_v6.sh fills it here and in mazda_angle.h)
CAL_ID_V6_PLACEHOLDER = 0x6222
CAL_IDS_V6 = (0x1A15,)
V6_IMAGES = ("R-S1",)
# the one image each listed CAL_ID stands for, by its sha256; empty while the CAL_ID is the placeholder. Nothing here can see the image:
# the kit pins the same sha (eps_flash session.V6_RESULT_SHA256), and the tests hold image, CAL_ID and pin together (test_mazda_v6_identity.py)
V6_IMAGE_SHA256: dict[int, str] = {0x1A15: "19393dc82d1a317326345b8faa19387c25295dc0de23da93e0667cd013ee8c08"}
CAL_ID = CAL_IDS_V6[0]    # the newest build's first image
CLAMP_ROW_LEN = 601       # raw 0.5 km/h, 0 to 300 km/h
V6_CLAMP = {(V6_BUILD, c): CLAMP_ROWS[name] for c, name in zip(CAL_IDS_V6, V6_IMAGES, strict=True)
            if len(CLAMP_ROWS.get(name, ())) == CLAMP_ROW_LEN}
FIRMWARES = {(0x13, CAL_ID_R9C): "cal_target_r9c", (0x14, CAL_ID_R9C): "cal_target_r9c", (0x15, CAL_ID_R9G): "cal_target_r9g",
             **{(V6_BUILD, c): f"v6_{name}" for c, name in zip(CAL_IDS_V6, V6_IMAGES, strict=True)}}
# the fast frame's ID, by build (mazda_angle.h)
FB_FAST_ADDRS = {0x13: FB_FAST_ADDR_PREV, 0x14: FB_FAST_ADDR, 0x15: FB_FAST_ADDR, V6_BUILD: FB_FAST_ADDR}
FB_ADDRS = (*sorted(set(FB_FAST_ADDRS.values())), FB_SLOW_ADDR)    # every ID the interface feeds AngleFeedback
LAYOUT_VERSION = 5        # telemetry layout, every 0x6B3 byte 0 [7:4] (5: byte 1 bit 3 AT_LIMIT)
LAYOUTS_NAMING_BUILD = (4, LAYOUT_VERSION)   # IDENT pages whose BUILD names an older or newer EPS for the alert (4: v3/v4)
CTR_RESTART = 0           # both counters: the first frame of a run, never inside one


class Page(IntEnum):
  """0x6B3 byte 1 [7:5]: which payload bytes 4-6 carry. A run starts with IDENT."""
  IDENT = 0               # BUILD, CAL_ID
  LAW = 1                 # AUTH, LAW_LATCHED, SEEDS, DRIVER
  LOOP = 2                # I_TERM, D_PRE
  MOTOR = 3               # MOTOR (0xFFF850DE), SHAPER_CLAMP, HANDS, DRV_OPPOSE, ASSIST
  # v5.2 (0x14): TRIM, LEARN (THETA trim). The id was TBAR's (layout 4 and before), which 0x13 never sends: on 0x13 it is
  # still a protocol error (PAGE_CYCLES)
  TRIM = 4
  SPEED = 5               # SPEED_BAD, SUBST, SPD_TARGET, SPD_USED (layout 3)
  # V6 (0x16, V6-T1): set id, env_k >> 2, the envelope flags. Sent on two of the TRIM slot's eight sub-pages (3 and 5),
  # so not in the cadence's slots (PAGE_CYCLES) but in BUILD_PAGES. A build before 0x16 never sends it: from one it is a
  # protocol error
  LIMIT = 6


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
  SPEED_INVALID = 11      # the EPS does not trust its speed (0xFFF8A168): gated to zero, not latched, stays ARMED
  # revision 2.4: a call gap the EPS did not predict, on the first call after it: disarmed, slot 0, both frames at once
  # with counter 0 and IDENT (a new run). Needs STANDBY then DRIVE. Revision 2.5: every reason-12 frame has counter 0,
  # page IDENT and ARMED 0; one that does not is a firmware this code does not speak (AngleFeedback.protocol_bad)
  CALL_GAP = 12
  # revision 2.4: a state word outside its invariant: slot 0, disarmed, both frames at once with the ordinary counter;
  # the block re-initialises on the next call (counter 0, reference re-latch)
  STATE_FAULT = 13
  # revision 2.6.4: the EPS's own slew monitor refused a slot value (a step above the stock rate, or a broken monitor
  # pair) and wrote 0. A latched fault like PROTOCOL / JUMP / STALE / ANGLE_MISMATCH: FAULT 1, disarmed, frames at once;
  # it clears on a good STANDBY (protocol_m1.md 2.6.4 P2). Nothing reason-specific here: FAULT ends DRIVE (EPS_FAULT)
  SLEW = 14
  # revision 2.8: the EPS's own tracking self-check ended steering. Latched as reasons 3, 4, 5, 9 and 14 (FAULT 1), cleared
  # only by a STANDBY; it holds DRIVE off and raises steerFaultTemporary (EPS_FAULT_HOLD_S)
  TRACK_FAULT = 15


# Reasons under which a DRIVE stream is working as intended
DRIVE_REASONS = (Reason.STEERING, Reason.AUTHORITY_ZERO)


class Cause(IntEnum):
  """Why DRIVE is not available, for logs and a user-facing alert (AngleFeedback.cause, AngleSender.cause)."""
  NONE = 0
  NO_TELEMETRY = 1        # no fresh 0x6B2 (stock mode, a call gap, a new run, lost frames)
  BUILD = 2               # no IDENT page yet, or a build / layout this code does not speak (a build between listed ones)
  EPS_FAULT = 3           # FAULT, or ARMED 0
  ANGLE_INVALID = 4       # REF_LATCHED 0: the EPS has no angle reference yet
  SPEED_INVALID = 5       # reason 11 / SPEED_BAD: the EPS does not trust its speed (not a fault)
  SPEED_UNKNOWN = 6       # no SPEED page this run yet
  SPEED_MISMATCH = 7      # SPD_USED and ENGINE_DATA disagree beyond the spec's speed allowance
  TARGET_CLAMP = 10       # the EPS clamped the target (TGT_CLAMP) on TGT_CLAMP_FRAMES 0x6B3 in a row
  PANDA_REFUSED = 11      # the panda refused a DRIVE frame
  NOT_RUNNING = 12        # the EPS never reported STEERING after DRIVE
  CALL_GAP = 13           # reason 12: the EPS detected a call gap it did not predict and restarted its run (re-arm)
  STATE_FAULT = 14        # reason 13: the EPS found its own state corrupt and re-initialises (logged; STANDBY re-arms)
  CAL_UNKNOWN = 15        # an IDENT page with the listed BUILD and another CAL_ID: the EPS needs flashing (permanent)
  BUILD_OLD = 17          # an IDENT page with a BUILD older than BUILD_ID: the EPS needs the current firmware (permanent)
  BUILD_NEW = 18          # an IDENT page with a BUILD newer than BUILD_ID: openpilot needs updating (permanent)
  CAL_INVALID = 19        # any reason-10 frame (R3): the EPS refuses its own calibration block, never clears (permanent)
  PROTOCOL = 20           # a reason-12 0x6B2 with a counter other than 0 or ARMED 1: not revision 2.5's EPS (permanent)
  # v5.3's stand-downs (V53_STAND_DOWN): the EPS hands back as on a stock inhibit and names why on pages TRIM and MOTOR
  # the EPS's assist authority fell (stall, limp, a derate): back after 1 s at full and a STANDBY
  AUTH_LOST = 21
  # the motor control left its normal mode (two-phase, one torque channel, resolver backup): the EPS holds it until
  # power-off (permanent once confirmed)
  MOTOR_MODE = 22
  # a diagnostic session, a service routine or a CCP connection on the EPS: back once it ends
  SERVICE = 23
  # the EPS reads the car's assist set word as invalid (not 1..10, or its decode inconsistent): never arms (permanent once
  # confirmed)
  SET_INVALID = 24
  # V6 with openpilot's "steer by angle" switched off: it never steers by torque (values.V6_EPS_FW), so not at all (permanent)
  ANGLE_MODE_OFF = 25

# The causes that clear by themselves: the EPS re-arms on its own after a call gap or a state fault, and the next STANDBY
# takes it back to DRIVE. Every other cause can last indefinitely (no telemetry, an EPS fault, the angle or the speed
# invalid, unknown or mismatched, a build or calibration this side refuses), and
# must not be hidden behind a silent banner (rev 2.5 item 6). carstate exposes the class of the fault it raises:
# CarState.angle_fault_self_clearing, true only while the angle path's steerFaultTemporary rests on one of these alone.
SELF_CLEARING_CAUSES = frozenset({Cause.CALL_GAP, Cause.STATE_FAULT})

# ---- the panda's row: mazda_angle.h MAZDA_ANGLE_LIMITS / MAZDA_ANGLE_PARAMS, the spec's consts.panda_row() ----
# The EPS clamp and jump rows were generated never tighter than this model, so the panda is the
# limit that binds. The vehicle model is the CX-5 2022's (MAZDA_CX5_2022: wheelbase 2.698,
# steerRatio 18.1, centerToFront 0.41 wb, tireStiffnessFactor 1.0).
PANDA_MAX_ANGLE = 4700    # 0.1 deg: the EPS's absolute cap (CAP_DEG 470)
# The wheel's lock, owner-accepted 2026-12-07 (logs reach +-487 deg of 0x082; spec25 consts.LOCK_DEG 484, CAP_DEG 470).
# Between the cap and the lock the wheel is out of the angle path's reach: STANDBY goes out at the cap, which the
# panda's inactive check takes (it clamps the measured angle to the cap too), and DRIVE never engages there.
WHEEL_LOCK_DEG = 484.
PANDA_FREQUENCY = 100     # Hz
PANDA_SLIP_FACTOR = -0.0006216761363459784
PANDA_STEER_RATIO = 18.1
PANDA_WHEELBASE = 2.698

# What angle mode needs is the 2022-25 EPS (KSD5, ANGLE_EPS_FW), on any Mazda (owner, 2026-12-07; a 2021 CX-5
# carries it). The KF CX-5 bodies (2017-25) run on the CX-5 2022's vehicle model (interface.py), the one the panda
# row is: same body and rack; the 2017-21 specs differ only in tire stiffness (0.7, never tuned) and wheelbase.
# Every other body keeps its own wheelbase, under the panda and EPS rows built for the CX-5: on a body that needs less
# wheel angle per lateral accel they allow more lateral accel and jerk than intended (owner-accepted 2026-12-07:
# Mazda3 x1.29, Mazda6 x1.11; CX-9 / CX-8 x0.95, stricter; measured on the cars' own drives the Mazda3 is x1.2-1.3).
ANGLE_MODEL_BODIES = ("MAZDA_CX5_2022", "MAZDA_CX5")
ANGLE_MODEL_PLATFORM = "MAZDA_CX5_2022"

# The model openpilot steers with on the angle EPS (CarParams: the curvature to angle conversion and the measured
# curvature), per platform: (steerRatio, tireStiffnessFactor). The platform rows (CX-5 18.1 / -0.00062, CX-9 17.6 /
# -0.00082, Mazda3 14.0 / -0.00089) under-read the understeer: the cars need 12-50 % more angle than they predict at
# 80-125 km/h, and paramsd's angle offset covered the gap about 3 s late in every highway curve. Fitted on steady curves
# from yaw rate and speed against SAS, per car, every route with its own offset (2026-12-20):
#  - CX-5 (KF, 2017-25; 8 cars, angle and torque mode): slip factor -0.0014 (tire stiffness 0.444 of the platform's;
#    the slip factor scales with its inverse), steer ratio 16.2. Single cars fit -0.0012 to -0.0018 and 15.3 to 17.5;
#    paramsd learns each car's ratio, the shape is what it cannot learn. The roll term uses the same slip factor and
#    fits 1.1x this one's (the platform row's was 2x too weak). 16.6 / -0.0012 left 5-10 % at 60-125 km/h.
#  - CX-9 / CX-8 (TC body; one angle car, 54 segments, two torque cars agree): 17.9 / -0.0012 (0.477).
#  - Mazda3 (BM; one torque car, mostly 100+ km/h): 15.5 / -0.0011 (0.565). Thin below 80 km/h.
#  - Mazda6 and the KE CX-5 keep their specs: too little data to move them.
# The limits stay on the row's model (get_safety_CP), as the panda and the EPS rows do: they bound the wheel angle,
# so the lateral accel they allow is the car's, whatever model openpilot steers with.
ANGLE_DRIVE_MODEL = {
  "MAZDA_CX5_2022": (16.2, 0.444),
  "MAZDA_CX5": (16.2, 0.444),
  "MAZDA_CX9": (17.9, 0.477),
  "MAZDA_CX9_2021": (17.9, 0.477),
  "MAZDA_CX8_2023": (17.9, 0.477),
  "MAZDA_3": (15.5, 0.565),
}

# ---- CarParams for the angle EPS (interface.py) ----
# steerActuatorDelay: openpilot's lagd starts from it plus 0.2 s and measures desired lateral accel (controlsState
# desiredCurvature x v^2) against the car's (yaw rate x v), so the parameter is the end-to-end delay minus 0.2 s;
# modeld then looks that far ahead in the plan. lagd itself cannot learn it on this car (it needs 80 km/h and an NCC of
# 0.95), so the constant holds the whole of it. Measured on v5.1: lagd's estimator replayed on its first four drives
# (MIN_VEGO lowered to 30 km/h) gives 0.377 s desired to achieved (113 windows at NCC 0.95, sd 0.05; 0.38 at 30-70 km/h,
# 0.33 above). The plan lead older firmwares needed (their loop was 0.2 s slower) is gone with them.
# AngleFeedback.steer_actuator_delay reports it once the IDENT page names the listed pair, carStateSP carries it and lagd
# starts from it (openpilot sunnypilot/livedelay).
STEER_ACTUATOR_DELAY = 0.18

# The 0x6B3 page cadence, by build (spec27 PAGE_SEQ; the run's counter-0 frames are IDENT, so the build is known before
# any other page, then the cycle from its start; one 0x6B3 every FB_FRAME_S). 0x13: LOOP / MOTOR / LAW twice a cycle, SPEED
# and IDENT once, no page 4. 0x14: TRIM takes the second LOOP slot, so LOOP, SPEED, TRIM and IDENT come every 96 ms, MOTOR
# and LAW every 48 ms; 0x15 and 0x16 the same as 0x14. A page not in the build's cadence is a protocol error.
FB_FRAME_S = 0.012
_CYCLE_TRIM = (Page.LOOP, Page.MOTOR, Page.LAW, Page.TRIM, Page.MOTOR, Page.LAW, Page.SPEED, Page.IDENT)
PAGE_CYCLES = {
  0x13: (Page.LOOP, Page.MOTOR, Page.LAW, Page.LOOP, Page.MOTOR, Page.LAW, Page.SPEED, Page.IDENT),
  0x14: _CYCLE_TRIM,
  0x15: _CYCLE_TRIM,
  V6_BUILD: _CYCLE_TRIM,
}
PAGE_CYCLE = PAGE_CYCLES[BUILD_ID]
# the pages each build sends: its cadence, and V6's LIMIT page in the TRIM slot
BUILD_PAGES = {b: frozenset(cycle) | (frozenset((Page.LIMIT,)) if b >= V6_BUILD else frozenset()) for b, cycle in PAGE_CYCLES.items()}
# before an IDENT page names the build (a run joined late), a page of any build passes; the next IDENT decides
PAGES_ANY_BUILD = frozenset(p for pages in BUILD_PAGES.values() for p in pages)


def page_period_s(page: Page, build: int = BUILD_ID) -> float:
  """How often a page comes on a build (the SPEED page: every 96 ms; LOOP: 48 ms on 0x13, 96 ms on 0x14)."""
  cycle = PAGE_CYCLES[build]
  return len(cycle) * FB_FRAME_S / cycle.count(page)
# A latched EPS fault (any 0x6B2 with FAULT, or REASON 15 TRACK_FAULT: the EPS has ended
# steering itself and clears it only on a STANDBY): no DRIVE and steerFaultTemporary for this long after the last such
# frame, then STANDBY re-arms the EPS and DRIVE comes back as after any engage (the "existing block time" of the 2.8
# contract).
EPS_FAULT_HOLD_S = 1.0
# The EPS clears only the first TRACK_FAULT of a power cycle on a STANDBY; from the second, FAULT, ARMED 0 and REASON 15
# stay until power-off. A REASON 15 that is still on a fresh 0x6B2 this long into the STANDBY that followed it (the stream
# expected, so the STANDBY frames reach the EPS) survived the STANDBY: steerFaultPermanent for the drive and no DRIVE again,
# rather than a temporary fault that re-engages into the same refusal. The EPS clears a first trip on the first STANDBY it
# takes and reports it within 3 of its ticks (36 ms); 0x6B2 delivery jitters by up to 43 ms on the host (FB_HOST_MAX_AGE_S).
TRACK_FAULT_STANDBY_S = 0.3
# steerLimitTimer: how long latcontrol_angle's 2.5 deg desired-vs-measured error must last (above 5 m/s, not while
# steeringPressed) before openpilot calls the steering saturated. Chosen from the tuned loop's simulated tracking error
# on the held logged windows (rev24 track24.py / sat24.py, see the port report).
STEER_LIMIT_TIMER = 0.8
# minSteerSpeed: the lowest speed the EPS steers at in angle mode. The angle loop runs only inside the stock LKAS state,
# which the eps_angle authors are establishing from the EPS listing; until then the torque path's value on this EPS
# (STEER_TO_ZERO_EPS: 0, as interface.py sets it). steerAtStandstill stays False: controlsd drops latActive at
# |vEgo| <= max(minSteerSpeed, 0.3) and the sender goes to STANDBY at the wheel; it re-arms through STANDBY on the way out.
MIN_STEER_SPEED = 0.

# ---- timing ----
# The car side's age limit on the latest fresh 0x6B2, in host time (the CAN batch times card gets). The
# panda enforces four 0x6B2 periods (48 ms, MAZDA_ANGLE_FB_MAX_AGE: the spec's three, plus one for the radar
# race's bus holds) on its own MCU clock, at RX interrupt and TX hook, so host delivery jitter cannot reach it.
# Host-side delivery jitters by up to 43 ms on a comma device (honda_review RESPONSE 5), where a 32 ms window
# tripped 5-26 times a minute; so this side only keeps DRIVE off when telemetry has really stopped and leaves
# the 48 ms to the panda. A DRIVE the panda refuses in between ends DRIVE here too (drive_rejected).
FB_HOST_MAX_AGE_S = 0.1
FB_STREAK = 2               # continuous 0x6B2 a fresh one needs after a jump; counter 0 counts as the first
# STANDBY frames answered on a fresh 0x6B2 with ARMED, no FAULT and NO_REQUEST (AngleFeedback.hold_ok) before any DRIVE.
# ARMED on a fresh frame already says the EPS took a STANDBY; two more cover one lost frame. Counted from ARMED, so the hold
# runs while the reference latches and the run's SPEED page is awaited (revision 3.3 H1: was 5, counted from ready)
STANDBY_HOLD_FRAMES = 2
ENGAGE_GRACE_FRAMES = 10    # DRIVE frames the EPS gets to report STEERING (0x6B2 lags by up to 3 EPS ticks)
ENGAGE_GRACE_S = 0.1        # and at least this much host time, whatever the frame cadence
# How long DRIVE is held while the EPS refuses to start the run with REASON 6 ANGLE_INVALID (|THETA - 0x082|
# over its latch tolerance, a wheel turning fast; not latched, tried every tick). The target meanwhile is the measured angle
# and nothing is shown. Once per run: the wait is had on the first DRIVE that meets reason 6 after a run starts (or after the
# EPS last steered); past it, or on reason 6 at any later DRIVE of the run, the standard temporary fault (steerFaultTemporary,
# NOT_RUNNING), which stays until a new run starts, as Tesla and MEB stay faulted while the EPS refuses control
# (EAC_INHIBITED, HCA REJECTED). The references have no "not yet" state, so its length is the time this side already allows
# any steer-unavailable state before it alerts (CarControllerParams.ANGLE_UNAVAILABLE_ALERT_T, 1.0 s).
ENGAGE_ACCEPT_S = 1.0
# While the driver turns the wheel (HandsOn) the wait is had on any DRIVE of the run, as Tesla waits for the hand at engage,
# but not for ever (review finding 9): ENGAGE_ACCEPT_HANDS_S from the DRIVE's start, three times the hands-off wait, long
# enough for a hand-over-hand turn at a junction; past it the same accept fault.
ENGAGE_ACCEPT_HANDS_S = 3.0
# The accept fault clears itself (revision 3.3 H2): in STANDBY, once the EPS is armed with its reference latched and its wire
# THETA has agreed with 0x082 within ACCEPT_RETRY_TOL_DEG for ACCEPT_RETRY_AGREE_S, and at least ACCEPT_RETRY_MIN_S after the
# fault latched; at most ACCEPT_RETRIES_MAX times in a run without steering, then it holds until a new run as before. 1.0 deg on
# the wire THETA: the raw THETA the EPS gates on is within 1.0 + |TRIM| <= 2.0 deg, under its 2.25 deg latch tolerance
ACCEPT_RETRY_TOL_DEG = 1.0
ACCEPT_RETRY_AGREE_S = 0.2
ACCEPT_RETRY_MIN_S = 1.0
ACCEPT_RETRIES_MAX = 3

# ---- the EPS's speed (0x6B3 page SPEED) ----
# The EPS indexes its clamp, jump and rate rows with its own slewed speed (SPD_USED). The rows assume it reads
# at most CLAMP_SPEED_MARGIN_RAW x 0.5 km/h above the panda's: beyond that its clamp can bind on panda-legal
# targets (review F2, F3). The value is the spec's (consts.CLAMP_SPEED_MARGIN_RAW, 4 since revision 2.3, erratum
# E1: the EPS reads the same 0x202 field as the panda); test_mazda_angle.py checks it against the spec's consts when the
# spec is beside this repo.
# DRIVE is withheld while |SPD_USED - ENGINE_DATA| is above SPEED_MISMATCH_KPH (the allowance itself), judged on
# each SPEED page (every 8th 0x6B3, 96 ms), and comes back once it is within SPEED_MATCH_KPH. In normal driving
# the difference is the 0.5 km/h truncation plus host skew times acceleration (rev22_checks/rev23/speed_compare.py
# on the owner's logs and on +-4 m/s^2 profiles). Either sign: reading low, the EPS's rows are looser than the
# panda's (which still binds), but its speed is then not the one the spec's margins were made for.
CLAMP_SPEED_MARGIN_RAW = 4
SPEED_MARGIN_KPH = CLAMP_SPEED_MARGIN_RAW * 0.5
SPEED_MISMATCH_KPH = SPEED_MARGIN_KPH
SPEED_MATCH_KPH = SPEED_MARGIN_KPH - 1.
# The SPEED page is a message with a timeout, as on CANParser (ten periods: the page comes every 96 ms): until then its last
# value stands and DRIVE goes on, past it the speed is unknown and that is a message timeout (AngleFeedback.timed_out), a
# fault at once. No silent window between the two (the first drive's stream lost up to three pages in a row).
SPEED_PAGE_TIMEOUT_S = 1.0
# The EPS's clamp row at SPD_USED (spec consts.gen_clamp_and_jump): the panda's lateral-accel angle at the
# lowest speed the panda can then hold, SPD_USED - SPEED_MARGIN_KPH, plus 0.2 deg. The sender keeps its target inside
# that row without the + 0.2 and the panda's + 1 count, so it never pushes past the clamp; TGT_CLAMP set on
# TGT_CLAMP_FRAMES 0x6B3 in a row anyway (this side's copy of the row is wrong, or the speed moved) drops to
# STANDBY, and DRIVE waits TGT_CLAMP_HOLD_S before it comes back.
# Every build has the same row, V6 too since 2026-12-22 (COORD-659), so openpilot's own ISO limit (AngleSender.max_angle) is what holds the target at
# every speed. On the wire it stays 0.5 deg or more inside the row at a steady speed up to 176 km/h, 0.3 above; 0.2 while the speed changes and
# vEgoRaw reads 1.5 km/h low; and never over the row 2 km/h ahead, which D22's loss-of-torque proof rests on (tests/v6_image.py cap_problems).
# V6's row is kept in angle_v6_rows.py all the same: an image with another one is not listed.
TGT_CLAMP_FRAMES = 3
TGT_CLAMP_HOLD_S = 1.
# AT_LIMIT (layout 5, every 0x6B3, revision 3.0): the EPS is at its torque limit: its demand saturated outward or its
# stall term filling the gap to the limit. Telemetry only: DRIVE
# goes on. AT_LIMIT_FRAMES 0x6B3 in a row (about 0.3 s) make it persistent, which carstate reports (angle_at_limit)
# for the soft "steering at limit" cue; openpilot's own angle saturation check (THETA not following the plan) still
# raises steerSaturated.
AT_LIMIT_FRAMES = 25
# offset_check: THETA - 0x082 averaged over 1 s of still frames after the latch, a warning above 0.3 deg
OFFSET_N = 100
OFFSET_STILL_DEG_S = 2.
OFFSET_WARN_DEG = 0.3
# THETA trim (page TRIM, 0x14 on): 0x082 minus the EPS's raw angle, learned on quiet ticks at >= 55 km/h, |TRIM| <= TRIM_MAX
# (1.0 deg). On 0x14 the fast frame's THETA is the trimmed angle, raw + k(v) x TRIM with k = clip((kph - 40) / 15, 0, 1) on the
# EPS's speed, so offset_check trends to 0 at speed there; 0x15 (revision 3.3 A) learns from 20 km/h and applies it with k = 1
# at every speed. Logs only. LEARN (byte 6 bit 0) counts for TRIM_LEARN_AGE_S
# after its page: two TRIM periods plus host delivery jitter, so it goes False when telemetry stops.
TRIM_SCALE = 4096         # counts per deg
TRIM_MAX = 4096
TRIM_LEARN_AGE_S = 0.25
# v5.3 (0x15, revision 3.3 T): the stand-down flags, on the existing pages, only from a build that has them (V53_BUILD;
# on 0x13 / 0x14 those bits are reserved 0 and never read). Bit values are the spec's v53f (consts.V53F_*):
# - TRIM byte 6: bits 4:1 SET (the stock assist set 0xFFF8A480 when its decode is consistent, else 0), bit 5 AUTH_LOST
#   (latched: ALLOWED 0xFFF848BE under 2048 or limp; cleared after 1 s at full), bit 6 MODE (latched to power-off: motor
#   control two-phase / single torque channel / resolver backup), bit 7 SERVICE (this tick: UDS session not default,
#   FE10 / 0E08, test requests, CCP connected or unlocked);
# - MOTOR byte 6: bit 4 SET_BAD (the set word invalid: not 1..10, or its decode inconsistent), bit 5 FINE_BAD
#   (the stock fine angle not valid: the EPS does not latch a reference), bit 7 LIMP.
# AUTH_LOST, MODE, SERVICE and SET_BAD each disarm the EPS with REASON 8 STOCK_INHIBIT (its v53_en bit on, as
# cal_target_r9g has them); FINE_BAD shows as REF_LATCHED 0 (ANGLE_INVALID), LIMP sets AUTH_LOST too.
V53_BUILD = 0x15
V53_AUTH_LOST, V53_MODE, V53_SERVICE, V53_SET_BAD, V53_FINE_BAD, V53_LIMP = 1, 2, 4, 8, 16, 32
V53_STAND_DOWN = V53_AUTH_LOST | V53_MODE | V53_SERVICE | V53_SET_BAD   # the flags that hand back
# cal_target_r9g's set_mask (bit s = stock assist set s): every set, 1 to 10 (owner, 2026-12-20), so SET_BAD only ever
# means an invalid set word. eps_flash offers V5.3 to every car; it reads the set during the backup for support only
V53_SET_MASK = 0x7FE
V53_ALLOWED_SETS = tuple(s for s in range(1, 11) if V53_SET_MASK >> s & 1)
# A flag counts for this long after its page (TRIM every 96 ms, MOTOR every 48 ms): two TRIM periods plus host jitter, so
# it goes when telemetry stops
V53_FLAG_AGE_S = 0.25
# MODE does not clear before power-off on the EPS, and SET_BAD not without a re-decode of the configuration: on this many
# pages in a row with the flag (about 1.0 s of TRIM, 0.5 s of MOTOR) they are permanent for the drive. Fewer, and it is a
# temporary stand-down (shown at once either way), so one page read early or a transient never ends angle steering
V53_STICKY_PAGES = 10
# Item I (the lost-authority hand-back: the EPS disarms on AUTH_LOST until 1 s at full authority) is a calibration bit, v53_en
# bit 0 (EN_I). The host reads it from the (BUILD, CAL_ID) pair the IDENT page names: CAL_ID is the CRC over the calibration,
# cal53 and its v53_en included, so a listed pair pins it. Owner (2026-12-20): V5.3 ships with item I off, the flags kept on
# the wire as a log (LATCH_IMPL_SPEC 3.7). With it off the EPS stays armed through an authority loss, as V5.2 does, and the host
# neither alerts nor waits on AUTH_LOST: logged only (mazdaAngleEpsFlags). A V5.3 pair missing here counts as item I on.
V53_ITEM_I = {(V53_BUILD, CAL_ID_R9G): False}
# V6 has no item I: it was taken out of the code (cave53.c stage_v53, 2026-12-22), whatever the calibration bit says. True only in tests
V6_ITEM_I = False
# Item I on, a loss the EPS did not see while armed or steering (SPEED page bit 20 AUTH_HELD clear: an i-stop at a standstill,
# a loss after a driver override) waits silently this long while the stream is expected before it is a fault; a loss with
# AUTH_HELD is one at once (revision 3.3 H4)
AUTH_WAIT_S = 0.5
# Change M (build 0x15): TRIM byte 6 SET codes the assist set never takes (it is 1..10, 0 for an invalid decode) select a
# measurement page; bytes 4-5 then carry it. LEARN and the three stand-down flags stay on every TRIM-id page
TRIM_SET_MAX = 10
MEAS_LAG_A, MEAS_OFF, MEAS_CONF, MEAS_LAG_F = 11, 12, 13, 14
# rc4 (build g): sub-page 7 of the rotation, bytes 4-5 the pass timer, big-endian u16 = (u16)(TCNT_1 - TICK_T0): MTU ch1
# counts (80 MHz / 64, 0.8 us each) from the main tick's start to this frame's build. It takes one of rc3's four TRIM pages
# in eight, so trim_deg and SET refresh on three in eight (192, 192, 384 ms); LEARN and the flags stay on all eight
MEAS_PASS = 15
PASS_TIMER_US = 0.8       # us per pass-timer count
MEAS_SAS_INVALID = -128   # the lag sample's value when the SAS was invalid on that tick
# V6 (0x16, V6-T1 with D05 amendment A10): page LIMIT on TRIM-id sub-pages 3 and 5 (with EN_T and EN_M; real TRIM pages then
# come on sub-page 1 only, every 768 ms, and the flags on every TRIM-id page but these two). Byte 4 the assist set the EPS
# decoded (set_id), byte 5 min(env_k >> 2, 255) (the envelope's taper gain: 0 off, 273 at its narrowest zone, else 16 to 512;
# read back as byte 5 << 2), byte 6: RAISED (the raised tables apply), C6_OK (the cal6 block scrubbed clean), ZONE (the
# envelope tapered outward output), TWIN (the slew monitor's twin refused a slot past the envelope), REL_X bits 5:4 (the
# release tier), RATE (|motor_w| above 1.5 x rate_row + 5 deg/s on the page's own tick), HAND_LIMIT (after the driver has overruled it
# the EPS keeps to stock's limit until the wheel is back at the target, while RAISED stays set). ZONE and TWIN stand for the time
# since the last LIMIT page. Logs only (angle_v6.LimitWatch): nothing on this side acts on the page.
V6_RAISED, V6_C6_OK, V6_ZONE, V6_TWIN, V6_RATE, V6_HAND_LIMIT = 0x01, 0x02, 0x04, 0x08, 0x40, 0x80
V6_REL_X_SHIFT = 4
# V6: a TRACK_FAULT (the EPS ended steering on its own tracking check) counts as LAW_SUSPECT does, because it can come before a
# SPEED page has carried that bit: no steering until the car is restarted. False: as on v5.3, it comes back by itself
V6_TRACK_FAULT_IS_SUSPECT = True
# V6: REASON 14 too. It says that the torque word was not the EPS's own on two ticks (its output check), or that the check of its angle limit
# refused a word. The EPS forgets it on the next STANDBY, so without this openpilot would steer again a second later, on damaged memory
V6_SLEW_IS_FINAL = True
# below this speed (m/s) steering that is off has ended at a stop: with a suspect law it does not come back when the car moves off
LAW_STOP_SPEED = 0.5


def get_safety_CP():
  # The panda's row is the CX-5 2022's vehicle model, whatever the CarParams carry later.
  from opendbc.car.mazda.interface import CarInterface
  return CarInterface.get_non_essential_params("MAZDA_CX5_2022")


# The commanded angle never moves faster than this (spec revision 2.1, opendbc / panda changes): on top of
# the vehicle model's jerk limit, which allows far more below about 9 m/s (10000 deg/s at 1 m/s).
MAX_ANGLE_RATE_DEG_S = 250.


class AngleLimits:
  # apply_steer_angle_limits_vm's view: the 3.6 m/s^2 and 3.6 m/s^3 limits, the EPS cap, and the rate cap
  # (MAX_ANGLE_RATE is per frame; the panda checks the same 2.5 deg, MAZDA_ANGLE_RATE_MAX)
  STEER_STEP = 1
  ANGLE_LIMITS = AngleSteeringLimitsVM(PANDA_MAX_ANGLE / DEG_TO_CAN, MAX_ANGLE_RATE=MAX_ANGLE_RATE_DEG_S * DT_CTRL * STEER_STEP)


_CLAMP_VM: VehicleModel | None = None


def panda_vm() -> VehicleModel:
  """The panda row's vehicle model (the CX-5 2022's), built once."""
  global _CLAMP_VM
  if _CLAMP_VM is None:
    _CLAMP_VM = VehicleModel(get_safety_CP())
  return _CLAMP_VM


def eps_clamp_vm(floor_ms: float) -> float:
  """The panda's lateral-accel angle limit (deg) at panda speed floor_ms, i.e. with its own 1 m/s fudge."""
  return get_max_angle_vm(max(floor_ms - 1., 1.), panda_vm(), AngleLimits)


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
  """The fast frame, layout 5 (protocol_m1.md 3.1; unchanged since layout 2). THETA is the EPS's raw angle on 0x13 and its
  trimmed angle on 0x14 (raw below 40 km/h, raw + TRIM from 55 km/h: TRIM_SCALE) and on 0x15 (raw + TRIM at every speed)."""
  theta = int.from_bytes(dat[0:2], "big", signed=True)
  ref = int.from_bytes(dat[2:4], "big", signed=True)
  rate = _s12((dat[4] << 4) | (dat[5] >> 4))
  return {"theta_deg": theta / 16., "ref_deg": ref / 10., "rate_deg_s": rate * 0.498,
          "running": bool(dat[5] & 0x8), "ref_latched": bool(dat[5] & 0x4), "armed": bool(dat[5] & 0x2), "fault": bool(dat[5] & 0x1),
          "reason": dat[6] >> 4, "counter": dat[6] & 0xF}


def decode_slow(dat: bytes | bytearray, build: int | None = None) -> dict:
  """0x6B3, layout 5 (protocol_m1.md 3.2): the flags and the slot in every frame, then the page payload.
  Raw units: slot and MOTOR native EPS sign, I_TERM / D_PRE output units, DRIVER 0x082 sign. Page LAW: AUTH is the smallest
  of the authority ramp, the post-latch ramp and the opposing-hand gain; byte 5 bit 7 LAW_LATCHED, bits 6:0 SEEDS (the
  engage-seed routine's write count). Page MOTOR byte 6: HANDS (bits 2:1) 3 while latched and 0 otherwise, DRV_OPPOSE
  (bit 3: counter-torque against the direction of travel, or any torque on a straight), bits 4-5 reserved 0, ASSIST (bit 6:
  the driver helping in the direction of travel); all of it for logs, nothing acts on it beyond the soft cue. AT_LIMIT
  (layout 5) is the EPS at its torque limit. Page TRIM (0x14 on, PAGE_CYCLES): TRIM in deg (0x082 sign), LEARN. build: the
  listed BUILD of the latest IDENT page; from V53_BUILD on, MOTOR and TRIM also carry the v5.3 flags (V53_*), and before it
  (or before any IDENT page) the result is the same as v5.2's. From V53_BUILD on, a TRIM page whose SET code is above
  TRIM_SET_MAX is a measurement page (change M: meas, and lag16 with abs_ok_b or fine_bad_raw, coarse_offset, coarse_conf or pass_timer)
  with no trim_deg or assist_set, and the SPEED page carries auth_held (bit 20). From V6_BUILD on it also carries law_suspect
  (bit 21), and page LIMIT carries set_id,
  env_k, the flag byte (limit_flags) and its bits (V6_*); before it, or before any IDENT page, page LIMIT decodes to the common
  fields only, as any page this code has no payload for."""
  page = dat[1] >> 5
  d = {"layout": dat[0] >> 4, "counter": dat[0] & 0xF, "page": page,
       "tgt_clamp": bool(dat[1] & 0x10), "at_limit": (dat[0] >> 4) == LAYOUT_VERSION and bool(dat[1] & 0x8), "stock_clip": bool(dat[1] & 0x4),
       "rl_active": bool(dat[1] & 0x2), "d_sat": bool(dat[1] & 0x1), "slot": int.from_bytes(dat[2:4], "big", signed=True)}
  if page == Page.IDENT:
    d.update(build=dat[4], cal_id=int.from_bytes(dat[5:7], "big"))
  elif page == Page.LAW:
    d.update(authority=dat[4], law_latched=bool(dat[5] & 0x80), seeds=dat[5] & 0x7F, driver=int.from_bytes(dat[6:7], "big", signed=True))
  elif page == Page.LOOP:
    w = int.from_bytes(dat[4:7], "big")
    d.update(i_term=_s12(w >> 12), d_pre=_s12(w & 0xFFF))
  elif page == Page.MOTOR:
    d.update(motor=int.from_bytes(dat[4:6], "big", signed=True), shaper_clamp=bool(dat[6] & 0x1), hands=(dat[6] >> 1) & 0x3,
             drv_oppose=bool(dat[6] & 0x8), assist=bool(dat[6] & 0x40))
    if build is not None and build >= V53_BUILD:
      d.update(set_bad=bool(dat[6] & 0x10), fine_bad=bool(dat[6] & 0x20), limp=bool(dat[6] & 0x80))
  elif page == Page.TRIM:
    sel = (dat[6] >> 1) & 0xF
    if build is None or build < V53_BUILD or sel <= TRIM_SET_MAX:
      d.update(trim_deg=int.from_bytes(dat[4:6], "big", signed=True) / TRIM_SCALE)
    d.update(trim_learn=bool(dat[6] & 0x1))
    if build is not None and build >= V53_BUILD:
      d.update(auth_lost=bool(dat[6] & 0x20), motor_mode=bool(dat[6] & 0x40), service=bool(dat[6] & 0x80))
      if sel <= TRIM_SET_MAX:
        d.update(assist_set=sel)
      else:
        # change M: a measurement page (MEAS_*), not a TRIM value or a set
        d.update(meas=sel)
        if sel in (MEAS_LAG_A, MEAS_LAG_F):
          lag = int.from_bytes(dat[4:5], "big", signed=True)
          d.update({"lag16": None if lag == MEAS_SAS_INVALID else lag, "abs_ok_b" if sel == MEAS_LAG_A else "fine_bad_raw": dat[5]})
        elif sel == MEAS_OFF:
          d.update(coarse_offset=int.from_bytes(dat[4:6], "big", signed=True))
        elif sel == MEAS_CONF:
          d.update(coarse_conf=int.from_bytes(dat[4:6], "big"))
        elif sel == MEAS_PASS:
          d.update(pass_timer=int.from_bytes(dat[4:6], "big"))
  elif page == Page.SPEED:
    w = int.from_bytes(dat[4:7], "big")
    d.update(speed_bad=bool(w >> 23 & 1), speed_subst=bool(w >> 22 & 1), speed_target_kph=(w >> 10 & 0x3FF) * 0.5,
             speed_used_kph=(w & 0x3FF) * 0.5)
    if build is not None and build >= V53_BUILD:
      # bit 20 (reserved 0 before): the EPS's AUTH_LOST was raised on a call that found it armed or steering (a loss while
      # moving)
      d.update(auth_held=bool(w >> 20 & 1))
    if build is not None and build >= V6_BUILD:
      # bit 21 (0 in every build before): the EPS suspects its own steering law and goes on steering; the driver has to be told
      # now. It is 0 again once the angle run ends, so the first page with it counts (AngleFeedback.law_suspect)
      d.update(law_suspect=bool(w >> 21 & 1))
  elif page == Page.LIMIT:
    if build is not None and build >= V6_BUILD:
      f = dat[6]
      d.update(set_id=dat[4], env_k=dat[5] << 2, limit_flags=f, raised=bool(f & V6_RAISED), c6_ok=bool(f & V6_C6_OK),
               zone=bool(f & V6_ZONE), twin=bool(f & V6_TWIN), rel_x=(f >> V6_REL_X_SHIFT) & 3, rate=bool(f & V6_RATE),
               hand_limit=bool(f & V6_HAND_LIMIT))
  return d


def slow_frame_ok(slow: dict) -> bool:
  """A 0x6B3 this code speaks (mazda_angle.h mazda_angle_rx_unchecked): LAYOUT_VERSION on every frame, a page that
  layout has, a listed build (BUILDS) on IDENT pages, and a run (counter 0) that starts on IDENT. Anything else is sticky."""
  if slow["layout"] != LAYOUT_VERSION or slow["page"] > max(Page):
    return False
  if slow["page"] == Page.IDENT:
    return slow["build"] in BUILDS
  return slow["counter"] != CTR_RESTART


class AngleFeedback:
  """The EPS's angle telemetry, from raw 0x6B2 / 0x6B3 frames on the main bus.

  Kept out of the CANParser on purpose: the frames come and go with the EPS's output path, so they
  must never count toward canValid, and their checksum and counter are checked here exactly as the
  panda checks them (mazda_angle.h mazda_angle_rx_unchecked):
  - a frame counts only with a good checksum and length;
  - counter 0 starts a new run: everything before it stops counting (freshness, the engage hold). A run starts with
    one or more counter-0 frames (revision 2.5): each one restarts again, and their number is never counted;
  - every reason-12 (CALL_GAP) 0x6B2 has counter 0 and ARMED 0 (and its 0x6B3, counter 0 too, is IDENT): any other
    is sticky (protocol_bad), like a build this code does not speak;
  - a counter that is neither 0 nor next(previous) is a missed or repeated frame. One missed frame inside a run
    (next(next(previous)), not straight after another miss or a counter 0, and while the last frame is still
    fresh) keeps the sequence: the EPS drops a telemetry pair now and then (0.3 % on the first drive, route
    00000156). Anything else breaks it;
  - a 0x6B2 is fresh only as the FB_STREAK-th frame of an unbroken sequence or later (counter 0 counts
    as the first), and only its own flags count: ARMED, REF_LATCHED, FAULT;
  - "0x6B2" is the fast frame on either build's ID (FB_FAST_ADDRS): one sequence at a time, started over by a frame on
    the other ID or by an IDENT page whose build sends on another ID than the sequence's; once an IDENT page names the
    build, a frame on the other build's ID counts for nothing.
  The interface also feeds the host time of each CAN batch (t_ns): the age of the latest fresh 0x6B2 is judged on that clock (FB_HOST_MAX_AGE_S). Bursts and
  gaps in delivery move both ends of that age together.
  """

  def __init__(self):
    self.counter: int | None = None   # last good 0x6B2's counter
    self.fast_addr: int | None = None  # the fast frame ID of the current sequence (FB_FAST_ADDRS)
    self.fast_want: int | None = None  # the fast frame ID of the build the last good IDENT page named
    self.streak = 0                   # continuous 0x6B2 up to the last good one, counter 0 counting as one
    self.skipped = False              # the last good 0x6B2 came after one missed frame
    self.skips = 0                    # missed frames the sequence survived, for logs
    self.fast: dict | None = None     # last good 0x6B2
    self.slow: dict | None = None     # last good 0x6B3
    self.pages: dict[int, dict] = {}  # last good 0x6B3 of each page, for logs
    self.page_ns: dict[int, int] = {} # and its batch time
    self.restart_this_frame = False
    self.restarted = False            # a counter 0 arrived in the last carState frame
    self.now_ns = 0                   # newest CAN batch time seen
    self.fast_ns: int | None = None   # batch time of the latest good 0x6B2
    self.fault_ns: int | None = None  # batch time of the latest good 0x6B2 with FAULT or TRACK_FAULT (EPS_FAULT_HOLD_S)
    # REASON 6 at a run's start (ENGAGE_ACCEPT_S): the run's one silent wait was had, and the accept fault it ended in (both
    # until a new run; the sender sets them)
    self.accept_used = False
    self.accept_latched = False
    # its self-clearing (ACCEPT_RETRY_*, the sender sets them; until a new run): when the fault latched, when THETA and 0x082
    # began agreeing (None while they do not), and the faults cleared this run without steering
    self.accept_ns: int | None = None
    self.accept_agree_ns: int | None = None
    self.accept_retries = 0
    # a good 0x6B2 with REF_LATCHED this host process: until then a missing reference is the first latch's wait
    # (first_latch_wait), never cleared (the host cannot see the EPS's history before it started)
    self.ref_seen = False
    # that wait has once run out into the unavailable alert (carstate sets it): one-shot, so a car that cannot latch gets the
    # normal ANGLE_UNAVAILABLE_ALERT_T on every later engagement, not 3 s of silent non-steering each time. Like ref_seen, only
    # a new host process (ignition) clears it, not a counter-0 run
    self.first_latch_spent = False
    # item I on: AUTH_LOST without AUTH_HELD while the stream is expected, since (auth_tick; AUTH_WAIT_S)
    self.auth_wait_since_ns: int | None = None
    # change M: the last real TRIM page (SET 0..10: trim, set), apart from pages[Page.TRIM], which measurement pages also take;
    # the coarse latch's offset and confidence, logged on change (mazdaAngleEpsCoarse); the latest lag sample as sent (s8,
    # 1/16 deg, MEAS_SAS_INVALID when the SAS was invalid) and the two flag bytes (abs_ok_b, LAG_A; fine_bad_raw, LAG_F), for
    # carStateSP; None until the first of each
    self.trim_page: dict | None = None
    self.coarse_offset: int | None = None
    self.coarse_conf: int | None = None
    self.meas_lag: int | None = None
    self.abs_ok_b: int | None = None
    self.fine_bad_raw: int | None = None
    # the latest pass timer (MEAS_PASS, TCNT_1 counts of PASS_TIMER_US) and the largest this ignition, for carStateSP
    self.pass_timer: int | None = None
    self.pass_timer_max: int | None = None
    # V6's LIMIT page (build 0x16): the latest and how many this ignition, for the log-only telemetry (angle_v6.LimitWatch);
    # the last (set_id, raised, c6_ok) logged
    self.limit: dict | None = None
    self.limit_pages = 0
    self.limit_logged: tuple[int, bool, bool] | None = None
    # V6: a SPEED page said that the steering law is suspect (LAW_SUSPECT), or the EPS ended steering on its own tracking check
    # (TRACK_FAULT, or SLEW), which can come before a SPEED page has carried the bit. Both for the rest of the drive. law_fault
    # outlives this process too: openpilot keeps steering_over and says it at the next start of the process with the ignition
    # still on (kept_off), which counts once the EPS has named itself as V6
    self.law_suspect = False
    self.law_fault = False
    self.kept_off = False
    self.unasked_torque = False   # the EPS gave torque that nobody asked for (carstate, unasked_torque.py): no DRIVE for the rest of the drive
    # carstate's word that the EPS should be talking: openpilot's frames reach it and the stock gate is open
    # (set_stream_expected); the telemetry timeout counts only then, from expect_since_ns at the earliest
    self.stream_expected = False
    self.expect_since_ns: int | None = None
    self.hands_on = False             # carstate's HandsOn (the sustained hand on the wheel), for the accept wait
    # REASON 15 survived a STANDBY (TRACK_FAULT_STANDBY_S; the sender sets it): the EPS's second trip, held until power-off.
    # Sticky for the drive (permanent_fault)
    self.track_fault_stuck = False
    self.seen = False                 # any good 0x6B2 this ignition
    self.restarts = 0                 # runs started (counter 0), for logs and the sender's quick resume
    self.ref_losses = 0               # 0x6B2 frames with REF_LATCHED 0: the reference the EPS steers in was dropped
    self.build_ok = False             # an IDENT page with a listed build
    self.build_bad = False            # a good 0x6B3 this code does not speak: sticky
    self.angle_mode_off = False       # carstate: V6, and the driver has switched "steer by angle" off
    self.v6_part: bool | None = None  # carstate: the EPS answers V6's part number, or another angle EPS's
    self.bad_build: int | None = None # the BUILD of the first IDENT page with another BUILD (same LAYOUT)
    self.cal_bad = False              # an IDENT page with a listed build and another CAL_ID: sticky
    self.firmware: tuple[int, int] | None = None  # (BUILD, CAL_ID) once an IDENT page names the listed pair
    self.build: int | None = None     # the listed BUILD of the latest good IDENT page: its page cadence (PAGE_CYCLES)
    self.cal_invalid = False          # any 0x6B2 with reason CAL_INVALID (R3): sticky (the EPS never clears it)
    self.protocol_bad = False         # a reason-12 0x6B2 with counter not 0 or ARMED 1, or a page not in the cadence: sticky
    self.call_gaps = 0                # 0x6B2 with reason CALL_GAP / STATE_FAULT this ignition, for logs
    self.state_faults = 0
    self.bad_frames = 0               # checksum or length failures, for logs
    self.speed: dict | None = None    # latest SPEED page of this run
    self.speed_ns: int | None = None
    self.run_start_ns: int | None = None   # batch time of this run's counter 0: the SPEED page's age before its first
    self.speed_new = False            # a SPEED page arrived since the last update
    self.speed_mismatch = False       # |SPD_USED - ENGINE_DATA| beyond SPEED_MISMATCH_KPH, with hysteresis
    self.tgt_clamp_frames = 0         # 0x6B3 in a row with TGT_CLAMP
    self.seeds: int | None = None     # SEEDS (page LAW): the engage-seed routine's writes, for logs
    self.at_limit_frames = 0         # 0x6B3 in a row with AT_LIMIT
    self.offset_sum, self.offset_n, self.offset_done = 0., 0, False   # THETA - 0x082 after the latch (offset_check)
    # the latest TRIM page (0x14), for logs: the EPS's learned trim survives a new run, its LEARN tick does not
    self.trim_deg: float | None = None
    self.trim_learn_page = False
    # v5.3's flags (V53_*): MOTOR_MODE and SET_INVALID once confirmed (V53_STICKY_PAGES of their pages in a row), sticky for
    # the drive as the EPS holds them; the pages in a row each flag was on; the last (flags, set) logged
    self.motor_mode_held = False
    self.set_invalid = False
    self.mode_pages = 0
    self.set_bad_pages = 0
    self.v53_logged: tuple[int, int | None] = (0, None)

  def add_frame(self, addr: int, dat: bytes, t_ns: int | None = None) -> None:
    t = self.now_ns if t_ns is None else t_ns
    self.now_ns = max(self.now_ns, t)
    if len(dat) != 8 or fb_checksum(addr, dat) != dat[7]:
      self.bad_frames += 1
      return
    if addr in FB_FAST_ADDRS.values():
      if self.fast_want is not None and addr != self.fast_want:
        return   # the other build's ID: not this EPS's feedback
      if addr != self.fast_addr:
        self._fast_restart(addr)
      fast = decode_fast(dat)
      c = fast["counter"]
      if c == CTR_RESTART:
        # resumed after a call gap or a stock period: a new run, nothing before it counts. Since revision 2.2 a
        # run starts on two counter-0 frames and each restarts again (protocol_m1.md 3), so one lost or refused
        # frame cannot make the new run's 1 look continuous; the first fresh frame is the counter-1 one.
        self.streak = 1
        self.skipped = False
        self.restart_this_frame = True
        self.restarts += self.counter != CTR_RESTART   # runs, for logs: the second zero is the same run
        self.accept_used = self.accept_latched = False
        self.accept_ns = self.accept_agree_ns = None
        self.accept_retries = 0
        self.speed = self.speed_ns = None
        self.run_start_ns = t
        self.speed_mismatch = False
        self.tgt_clamp_frames = 0
        self.at_limit_frames = 0
        self.trim_learn_page = False
      elif self.counter is not None and c == next_counter(self.counter):
        self.streak = min(self.streak + 1, FB_STREAK)
        self.skipped = False
      elif (self.counter is not None and self.counter != CTR_RESTART and not self.skipped and self.fresh
            and c == next_counter(next_counter(self.counter))):
        # one missed frame in an established sequence: the streak neither grows nor resets
        self.skipped = True
        self.skips += 1
      else:
        self.streak = 0
        self.skipped = False
      self.counter = c
      self.seen = True
      self.fast = fast
      self.ref_seen = self.ref_seen or fast["ref_latched"]
      if fast["reason"] == Reason.CALL_GAP and (c != CTR_RESTART or fast["armed"]):
        if not self.protocol_bad:
          carlog.error({"event": "mazdaAngleEpsGapFrameBad", "counter": c, "armed": fast["armed"]})
        self.protocol_bad = True
      if fast["reason"] == Reason.CAL_INVALID:
        self.cal_invalid = True
      if fast["reason"] in (Reason.CALL_GAP, Reason.STATE_FAULT):
        # revision 2.4: the EPS has already dropped to slot 0 and disarmed on this frame (ARMED 0 ends DRIVE here and
        # in the panda); a call gap also started a new run (counter 0). Logged: neither should happen on a healthy EPS.
        gap = fast["reason"] == Reason.CALL_GAP
        if gap:
          self.call_gaps += 1
        else:
          self.state_faults += 1
        (carlog.warning if gap else carlog.error)({"event": "mazdaAngleEps" + ("CallGap" if gap else "StateFault"),
                                                   "count": self.call_gaps if gap else self.state_faults, "counter": c})
      self.fast_ns = t
      if fast["fault"] or fast["reason"] == Reason.TRACK_FAULT:
        self.fault_ns = t
      if V6_TRACK_FAULT_IS_SUSPECT and fast["reason"] == Reason.TRACK_FAULT and self.build is not None and self.build >= V6_BUILD:
        self.law_fault = True
      if V6_SLEW_IS_FINAL and fast["reason"] == Reason.SLEW and self.build is not None and self.build >= V6_BUILD:
        self.law_fault = True
      if not fast["ref_latched"]:
        # no reference (yet, or the EPS dropped it on ANGLE_MISMATCH)
        self.ref_losses += 1
    elif addr == FB_SLOW_ADDR:
      slow = decode_slow(dat, self.build)
      self.slow = slow
      self.pages[slow["page"]] = slow
      self.page_ns[slow["page"]] = t
      self.tgt_clamp_frames = min(self.tgt_clamp_frames + 1, 255) if slow["tgt_clamp"] else 0
      self.at_limit_frames = min(self.at_limit_frames + 1, 255) if slow["at_limit"] else 0
      if not slow_frame_ok(slow):
        self.build_bad = True
        if slow["page"] == Page.IDENT and slow["layout"] in LAYOUTS_NAMING_BUILD and self.bad_build is None:
          self.bad_build = slow["build"]   # the first one, for the alert: older or newer than this side
      elif slow["page"] not in (BUILD_PAGES[self.build] if self.build is not None else PAGES_ANY_BUILD):
        # a page the build does not send (page 4 from 0x13, page 6 before 0x16): a protocol error, sticky
        if not self.protocol_bad:
          carlog.error({"event": "mazdaAngleEpsProtocol", "page": slow["page"], "build": self.build, "firmware": self.firmware})
        self.protocol_bad = True
      elif slow["page"] == Page.IDENT:
        self.build_ok = True
        self.build = slow["build"]
        self.fast_want = FB_FAST_ADDRS[slow["build"]]
        if self.fast_addr != self.fast_want:
          self._fast_restart(None)
        pair = (slow["build"], slow["cal_id"])
        other_part = self.v6_part is not None and self.v6_part != (pair[0] == V6_BUILD)
        if pair not in FIRMWARES or (pair[0] == V6_BUILD and pair not in V6_CLAMP) or other_part:
          self.cal_bad = True             # unknown, a V6 image whose clamp row this side does not have, or V6 under another part number
        elif (slow["build"], slow["cal_id"]) != self.firmware:
          # the firmware the steering delay is chosen for (steer_actuator_delay), logged once per change
          self.firmware = (slow["build"], slow["cal_id"])
          if self.kept_off and self.build >= V6_BUILD and not self.law_fault:
            self.law_fault = True
            carlog.error({"event": "mazdaAngleEpsKeptOff", "firmware": self.firmware})
          delay = self.steer_actuator_delay
          (carlog.info if delay is not None else carlog.warning)(
            {"event": "mazdaAngleEpsFirmware", "build": slow["build"], "cal_id": slow["cal_id"], "cal": FIRMWARES[self.firmware],
             "steer_actuator_delay": delay})
      elif slow["page"] == Page.SPEED:
        self.speed, self.speed_ns, self.speed_new = slow, t, True
        if slow.get("law_suspect") and not self.law_suspect:
          self.law_suspect = True
          carlog.error({"event": "mazdaAngleEpsLawSuspect", "firmware": self.firmware, "speed_kph": slow["speed_used_kph"]})
      elif slow["page"] == Page.TRIM:
        if "trim_deg" in slow:
          # a real TRIM page (not a measurement page, change M): the trim, its LEARN and the set
          self.trim_page = slow
          self.trim_deg, self.trim_learn_page = slow["trim_deg"], slow["trim_learn"]
        else:
          self._meas_page(slow)
        self._v53_page(slow)
      elif slow["page"] == Page.MOTOR:
        self._v53_page(slow)
      elif slow["page"] == Page.LIMIT:
        self._limit_page(slow)
      elif "seeds" in slow:
        # SEEDS (page LAW). Each seed is one engage after a stop that the EPS let
        # through early (N ticks instead of stock's 750): logged
        if self.seeds is not None and slow["seeds"] != self.seeds:
          carlog.info({"event": "mazdaAngleEpsSeed", "seeds": slow["seeds"], "was": self.seeds})
        self.seeds = slow["seeds"]

  @property
  def steering_over(self) -> bool:
    """V6: no DRIVE until the car is switched off, also for the next process of this drive (kept_off): the EPS ended steering on its
    own checks, or gave torque that nobody asked for. Never on an older build, which goes by this process's memory alone."""
    return self.build is not None and self.build >= V6_BUILD and (self.law_fault or self.unasked_torque)

  def _v53_page(self, slow: dict) -> None:
    """v5.3's flags on a good TRIM or MOTOR page (decode_slow gives them from V53_BUILD only): MODE and SET_BAD confirmed
    on V53_STICKY_PAGES of their pages in a row, and every change of the flags or the set logged."""
    if "motor_mode" in slow:
      self.mode_pages = min(self.mode_pages + 1, 255) if slow["motor_mode"] else 0
      if self.mode_pages >= V53_STICKY_PAGES and not self.motor_mode_held:
        self.motor_mode_held = True
        carlog.error({"event": "mazdaAngleEpsMotorMode", "firmware": self.firmware})
    if "set_bad" in slow:
      self.set_bad_pages = min(self.set_bad_pages + 1, 255) if slow["set_bad"] else 0
      if self.set_bad_pages >= V53_STICKY_PAGES and not self.set_invalid:
        self.set_invalid = True
        carlog.error({"event": "mazdaAngleEpsSetInvalid", "set": self.assist_set, "firmware": self.firmware})
    logged = (self.v53_flags, self.assist_set)
    if logged != self.v53_logged:
      self.v53_logged = logged
      (carlog.warning if logged[0] & V53_STAND_DOWN else carlog.info)(
        {"event": "mazdaAngleEpsFlags", "flags": logged[0], "set": logged[1], "firmware": self.firmware})

  def _meas_page(self, slow: dict) -> None:
    """Change M's measurement page: the coarse latch's offset and confidence logged when either changes. The lag samples are
    in the rlog's raw frames; the analysis is offline."""
    if "lag16" in slow:
      self.meas_lag = MEAS_SAS_INVALID if slow["lag16"] is None else slow["lag16"]
    for key in ("abs_ok_b", "fine_bad_raw", "pass_timer"):
      if key in slow:
        setattr(self, key, slow[key])
    if "pass_timer" in slow:
      self.pass_timer_max = max(slow["pass_timer"], self.pass_timer_max or 0)
    changed = False
    for key in ("coarse_offset", "coarse_conf"):
      if key in slow and slow[key] != getattr(self, key):
        setattr(self, key, slow[key])
        changed = True
    if changed:
      carlog.info({"event": "mazdaAngleEpsCoarse", "offset": self.coarse_offset, "conf": self.coarse_conf, "firmware": self.firmware})

  def _limit_page(self, slow: dict) -> None:
    """V6's LIMIT page (decode_slow gives its fields from V6_BUILD only), kept for logs: the set, RAISED and C6_OK logged on
    change, and a TWIN (the slew monitor refused a slot past the envelope, which a correct build never does) as an error."""
    if "set_id" not in slow:
      return
    self.limit = slow
    self.limit_pages += 1
    logged = (slow["set_id"], slow["raised"], slow["c6_ok"])
    if logged != self.limit_logged:
      self.limit_logged = logged
      carlog.info({"event": "mazdaAngleEpsLimit", "set": logged[0], "raised": logged[1], "c6_ok": logged[2], "firmware": self.firmware})
    if slow["twin"]:
      carlog.error({"event": "mazdaAngleEpsTwin", "set": slow["set_id"], "env_k": slow["env_k"], "firmware": self.firmware})

  def _recent_page(self, page: Page) -> dict | None:
    """The latest good page of this kind, if it is no older than V53_FLAG_AGE_S."""
    t = self.page_ns.get(page)
    return self.pages.get(page) if t is not None and self.now_ns - t <= V53_FLAG_AGE_S * 1e9 else None

  @property
  def v53_flags(self) -> int:
    """v5.3's flags (V53_* bits) on the latest TRIM and MOTOR pages no older than V53_FLAG_AGE_S. Always 0 on 0x13 / 0x14."""
    flags = 0
    trim, motor = self._recent_page(Page.TRIM), self._recent_page(Page.MOTOR)
    if trim is not None and "auth_lost" in trim:
      flags |= ((V53_AUTH_LOST if trim["auth_lost"] else 0) | (V53_MODE if trim["motor_mode"] else 0) |
                (V53_SERVICE if trim["service"] else 0))
    if motor is not None and "set_bad" in motor:
      flags |= (V53_SET_BAD if motor["set_bad"] else 0) | (V53_FINE_BAD if motor["fine_bad"] else 0) | (V53_LIMP if motor["limp"] else 0)
    return flags

  @property
  def assist_set(self) -> int | None:
    """The stock assist set the EPS decoded (page TRIM, v5.3; 0 when its decode is inconsistent), for logs. None before."""
    trim = self.trim_page
    return trim.get("assist_set") if trim is not None else None

  @property
  def item_i(self) -> bool:
    """The EPS has item I on (V53_ITEM_I, by the pair its IDENT page named; V6_ITEM_I for V6): AUTH_LOST hands back."""
    if self.firmware is not None and self.firmware[0] == V6_BUILD:
      return V6_ITEM_I
    return V53_ITEM_I.get(self.firmware, True) if self.firmware is not None else True

  @property
  def auth_held(self) -> bool:
    """The SPEED page, no older than V53_FLAG_AGE_S, says the EPS raised AUTH_LOST while armed or steering."""
    speed = self._recent_page(Page.SPEED)
    return bool(speed is not None and speed.get("auth_held"))

  @property
  def stand_down_cause(self) -> Cause | None:
    """While the 0x6B2 is fresh, the v5.3 stand-down its flags name: the EPS has disarmed and reports STOCK_INHIBIT, which
    here is not the stock LKAS gate (stock_inhibit) and is a fault (monitor_cause). None on 0x13 / 0x14. AUTH_LOST counts only
    on a 0x6B2 with ARMED 0 (a TRIM page up to 96 ms old never holds DRIVE off an EPS that has re-armed) and only with item I
    on; with it off the flag is a log (mazdaAngleEpsFlags)."""
    if not self.fresh:
      return None
    flags = self.v53_flags
    if flags & V53_MODE:
      return Cause.MOTOR_MODE
    if flags & V53_SET_BAD:
      return Cause.SET_INVALID
    if flags & V53_SERVICE:
      return Cause.SERVICE
    if flags & V53_AUTH_LOST and not self.fast["armed"] and self.item_i:
      return Cause.AUTH_LOST
    return None

  def auth_tick(self, expected: bool) -> None:
    """carstate, each frame after set_stream_expected: AUTH_LOST without AUTH_HELD while the stream is expected starts the
    silent wait (AUTH_WAIT_S); anything else ends it."""
    if self.stand_down_cause == Cause.AUTH_LOST and not self.auth_held and expected:
      if self.auth_wait_since_ns is None:
        self.auth_wait_since_ns = self.now_ns
    else:
      self.auth_wait_since_ns = None

  @property
  def hold_ok(self) -> bool:
    """A STANDBY the EPS is taking (STANDBY_HOLD_FRAMES): a fresh 0x6B2 with ARMED, no FAULT and NO_REQUEST."""
    return self.fresh and self.fast["armed"] and not self.fast["fault"] and self.fast["reason"] == Reason.NO_REQUEST

  @property
  def first_latch_wait(self) -> bool:
    """The first reference of this host process is awaited: nothing else keeps DRIVE away (cause ANGLE_INVALID), no 0x6B2
    has shown REF_LATCHED yet and no such wait has run out into the alert (first_latch_spent). carstate allows it
    CarControllerParams.ANGLE_FIRST_LATCH_ALERT_T."""
    return not self.ref_seen and not self.first_latch_spent and self.cause == Cause.ANGLE_INVALID

  def _fast_restart(self, addr: int | None) -> None:
    """The fast frame's sequence starts over on addr: nothing before it counts."""
    self.fast_addr = addr
    self.counter = None
    self.streak = 0
    self.skipped = False

  def update(self, now_ns: int | None = None, speed_kph: float | None = None) -> None:
    """Once per carState frame, after the frame's 0x6B2 / 0x6B3 were added. now_ns: the newest CAN batch time of this
    frame, speed_kph: ENGINE_DATA (the panda's speed source) for the comparison with the EPS's own."""
    if now_ns is not None:
      self.now_ns = max(self.now_ns, now_ns)
    if self.speed_new and self.speed is not None and speed_kph is not None:
      diff = abs(self.speed["speed_used_kph"] - speed_kph)
      if diff > SPEED_MISMATCH_KPH:
        self.speed_mismatch = True
      elif diff <= SPEED_MATCH_KPH:
        self.speed_mismatch = False
    self.speed_new = False
    self.restarted = self.restart_this_frame
    self.restart_this_frame = False

  def set_stream_expected(self, expected: bool) -> None:
    """carstate, each frame before it reads the faults: openpilot's frames reach the EPS and the stock gate is open, so the
    EPS should be talking (on the other angle cars, the message being expected at all)."""
    if expected and not self.stream_expected:
      self.expect_since_ns = self.now_ns
    self.stream_expected = expected

  @property
  def in_sequence(self) -> bool:
    """The last good 0x6B2 is far enough into an unbroken sequence to count."""
    return self.streak >= FB_STREAK

  @property
  def fresh(self) -> bool:
    return (self.fast is not None and self.in_sequence and self.fast_ns is not None
            and self.now_ns - self.fast_ns <= FB_HOST_MAX_AGE_S * 1e9)

  @property
  def reason(self) -> int | None:
    return self.fast["reason"] if self.fast is not None else None

  @property
  def cal_id(self) -> int | None:
    ident = self.pages.get(Page.IDENT)
    return ident["cal_id"] if ident is not None else None

  @property
  def steer_actuator_delay(self) -> float | None:
    """The steering delay to tell openpilot (STEER_ACTUATOR_DELAY), or None: before an IDENT page names the listed pair,
    or after anything that refuses DRIVE for good. None leaves CarParams' value in force."""
    if self.firmware is None or self.permanent_fault:
      return None
    return STEER_ACTUATOR_DELAY

  @property
  def eps_ready(self) -> bool:
    """The EPS's side, what the panda also checks: a fresh 0x6B2 with ARMED, REF_LATCHED and no FAULT, the
    right build. (THETA against 0x082 is the EPS's own ANGLE_MISMATCH, reason 9, latched.)"""
    return (self.fresh and self.fast["armed"] and self.fast["ref_latched"] and not self.fast["fault"] and self.build_ok
            and not self.angle_mode_off and not self.build_bad and not self.cal_bad and not self.protocol_bad and not self.cal_invalid
            and not self.track_fault_stuck and not self.motor_mode_held and not self.set_invalid
            and self.stand_down_cause is None)

  @property
  def steerable(self) -> bool:
    """DRIVE may go on: eps_ready, the EPS's speed known, trusted and agreeing with ours, and no fault held."""
    return self.eps_ready and self.speed_ok and not self.monitor_blocked

  @property
  def fault_held(self) -> bool:
    """A latched EPS fault (FAULT, or REASON 15 TRACK_FAULT) within the last EPS_FAULT_HOLD_S."""
    return self.fault_ns is not None and self.now_ns - self.fault_ns < EPS_FAULT_HOLD_S * 1e9

  @property
  def timed_out(self) -> bool:
    """A message timeout, as a missing RxCheck message is on the other angle cars, counted only while the message is
    expected (stream_expected: openpilot's frames reach the EPS and the stock gate is open; a lost closing frame at a stop
    is then never one): the latest 0x6B2 was ARMED (no closing frame) and is older than FB_HOST_MAX_AGE_S, or the SPEED page
    is older than SPEED_PAGE_TIMEOUT_S (from the run's start before its first), the moment speed_known ends, so DRIVE is
    never refused with nothing shown. The 0x6B2's age counts from expect_since_ns at the earliest; the SPEED page's only
    once a 0x6B2 came while expected (before that the 0x6B2's age decides; after it the run is going, and a run without its
    SPEED page is the fault)."""
    if not self.stream_expected or self.fast is None or self.fast_ns is None or not self.fast["armed"]:
      return False
    since = self.expect_since_ns or 0
    if self.now_ns - max(self.fast_ns, since) > FB_HOST_MAX_AGE_S * 1e9:
      return True
    if self.fast_ns < since:
      return False
    ref = self.speed_ns if self.speed_ns is not None else self.run_start_ns
    return ref is not None and self.now_ns - ref > SPEED_PAGE_TIMEOUT_S * 1e9

  @property
  def monitor_cause(self) -> Cause | None:
    """Why DRIVE is refused for now with a fault raised at once: the EPS ended steering on a latched fault (it re-arms on
    the STANDBY that follows, and DRIVE waits EPS_FAULT_HOLD_S), it refused to start the run (ENGAGE_ACCEPT_S: until a new
    run), its telemetry timed out, or a v5.3 EPS stood down (stand_down_cause: until its flags clear). AUTH_LOST only with
    AUTH_HELD (a loss while armed or steering) or once its silent wait has lasted AUTH_WAIT_S; before that it is no monitor
    cause, though eps_ready stays False and cause names it."""
    if self.fault_held:
      return Cause.EPS_FAULT
    stand_down = self.stand_down_cause
    if stand_down == Cause.AUTH_LOST:
      if self.auth_held or (self.auth_wait_since_ns is not None and self.now_ns - self.auth_wait_since_ns >= AUTH_WAIT_S * 1e9):
        return stand_down
    elif stand_down is not None:
      return stand_down
    if self.accept_latched:
      return Cause.NOT_RUNNING
    if self.timed_out:
      return Cause.NO_TELEMETRY
    return None

  @property
  def monitor_blocked(self) -> bool:
    """carstate raises steerFaultTemporary at once, at any speed, while this holds (monitor_cause)."""
    return self.monitor_cause is not None

  @property
  def ready(self) -> bool:
    """DRIVE may start."""
    return self.steerable

  @property
  def speed_known(self) -> bool:
    """A SPEED page this run, its value standing until SPEED_PAGE_TIMEOUT_S."""
    return self.speed is not None and self.speed_ns is not None and self.now_ns - self.speed_ns <= SPEED_PAGE_TIMEOUT_S * 1e9

  @property
  def speed_invalid(self) -> bool:
    """Reason 11 in the latest 0x6B2, or SPEED_BAD on the latest SPEED page (in STANDBY the EPS reports
    NO_REQUEST over it, so the page is what tells). Not a fault: the EPS stays ARMED."""
    return self.reason == Reason.SPEED_INVALID or (self.speed is not None and self.speed["speed_bad"])

  @property
  def speed_ok(self) -> bool:
    return self.speed_known and not self.speed_invalid and not self.speed_mismatch

  def offset_check(self, sas_deg: float) -> None:
    """THETA - 0x082 over the first OFFSET_N still frames after the reference latch, logged once per ignition
    (revision 3.0 latches on the SAS mean, so it should be about 0; 2.9 kept up to 1.5 deg; on 0x14 THETA is trimmed at
    speed, so a check made there reads the trimmed offset). Logs only."""
    f = self.fast
    if self.offset_done or f is None or not f["ref_latched"] or abs(f["rate_deg_s"]) > OFFSET_STILL_DEG_S:
      return
    self.offset_sum += f["theta_deg"] - sas_deg
    self.offset_n += 1
    if self.offset_n >= OFFSET_N:
      self.offset_done = True
      off = self.offset_sum / self.offset_n
      (carlog.warning if abs(off) > OFFSET_WARN_DEG else carlog.info)(
        {"event": "mazdaAngleEpsOffset", "offset_deg": round(off, 3), "firmware": self.firmware})

  @property
  def trim_learn(self) -> bool:
    """The latest TRIM page of this run, no older than TRIM_LEARN_AGE_S, came from a learning tick."""
    t = self.page_ns.get(Page.TRIM)
    return self.trim_learn_page and t is not None and self.now_ns - t <= TRIM_LEARN_AGE_S * 1e9

  @property
  def at_limit(self) -> bool:
    """AT_LIMIT held for AT_LIMIT_FRAMES 0x6B3: the EPS is at its torque limit (telemetry, the soft cue)."""
    return self.at_limit_frames >= AT_LIMIT_FRAMES

  @property
  def eps_clamp_deg(self) -> float | None:
    """The EPS's target clamp at its SPD_USED, without its + 0.2 deg (a lower bound of what it accepts)."""
    if self.speed is None:
      return None
    floor_ms = max(self.speed["speed_used_kph"] - SPEED_MARGIN_KPH, 0.) / 3.6
    return min(eps_clamp_vm(floor_ms), PANDA_MAX_ANGLE / DEG_TO_CAN)

  @property
  def cause(self) -> Cause:
    """The first reason, in this order, that DRIVE is not available on the feedback's side; NONE if it is."""
    if self.angle_mode_off:
      return Cause.ANGLE_MODE_OFF
    if self.bad_build is not None:
      # the EPS's software and this side's are from different revisions: which one to update
      return Cause.BUILD_OLD if self.bad_build < min(BUILDS) else Cause.BUILD_NEW
    if self.protocol_bad:
      return Cause.PROTOCOL
    if self.build_bad or not self.build_ok:
      return Cause.BUILD
    if self.cal_bad:
      return Cause.CAL_UNKNOWN
    if self.cal_invalid:
      return Cause.CAL_INVALID
    if self.motor_mode_held:
      return Cause.MOTOR_MODE
    if self.set_invalid:
      return Cause.SET_INVALID
    if self.track_fault_stuck:
      return Cause.EPS_FAULT
    if self.eps_event is not None:
      return self.eps_event
    if not self.fresh:
      return Cause.NO_TELEMETRY
    stand_down = self.stand_down_cause
    if stand_down is not None:
      return stand_down
    if self.fast["fault"]:
      return Cause.EPS_FAULT
    if not self.fast["ref_latched"]:
      return Cause.ANGLE_INVALID
    if self.speed_invalid:
      return Cause.SPEED_INVALID
    if not self.fast["armed"]:
      return Cause.EPS_FAULT
    if not self.speed_known:
      return Cause.SPEED_UNKNOWN
    if self.speed_mismatch:
      return Cause.SPEED_MISMATCH
    monitor = self.monitor_cause
    if monitor is not None:
      return monitor
    return Cause.NONE

  @property
  def eps_event(self) -> Cause | None:
    """CALL_GAP or STATE_FAULT while the latest 0x6B2 (within the host age limit) carries reason 12 or 13: the frame the EPS
    sends on the call it detected one. The next frame says what follows (a new run, a re-initialised block)."""
    if self.fast is None or self.fast_ns is None or self.now_ns - self.fast_ns > FB_HOST_MAX_AGE_S * 1e9:
      return None
    return {Reason.CALL_GAP: Cause.CALL_GAP, Reason.STATE_FAULT: Cause.STATE_FAULT}.get(self.fast["reason"])

  @property
  def stock_inhibit(self) -> bool:
    """The latest 0x6B2 (within the host age limit) carries STOCK_INHIBIT: the stock LKAS state left 6 (a stop, a driver
    override, the camera's fields) and the angle loop is held off by stock's own gates. Not when a v5.3 EPS names its own
    stand-down (stand_down_cause): that one is a fault at once, not the stock gate's wait."""
    if self.fast is None or self.fast_ns is None or self.now_ns - self.fast_ns > FB_HOST_MAX_AGE_S * 1e9:
      return False
    return self.fast["reason"] == Reason.STOCK_INHIBIT and self.stand_down_cause is None

  @property
  def permanent_fault(self) -> bool:
    """Nothing this ignition can fix: a build or layout this code does not speak, a reason-12 frame that breaks the
    counter rule, a calibration not on the list, a calibration the EPS refuses (CAL_INVALID), a TRACK_FAULT the EPS
    holds until power-off (track_fault_stuck), v5.3's confirmed motor-mode latch or invalid assist set word, or V6 with
    angle mode switched off."""
    return (self.angle_mode_off or self.build_bad or self.protocol_bad or self.cal_bad or self.cal_invalid or self.track_fault_stuck
            or self.motor_mode_held or self.set_invalid)


# ---- a hand on the wheel, sustained (HandsOn) ----
# carState.steeringPressed is the torque path's fast rule (15 counts, 5 frames), right for a lane-change nudge. This slower
# state (over HANDS_ON for HANDS_ON_S in a row, until under HANDS_OFF for HANDS_OFF_S in a row) is what holds carstate's
# stock-gate alert timers and lets a refused run start wait (ENGAGE_ACCEPT_HANDS_S): 60 ms blips of 16 counts every 0.95 s
# (a light hand, the wheel's own inertia in a fault) would otherwise keep restarting them. Hands-off torque runs over 15
# counts last 40 ms (values.py), so a fault cannot hold it; a driver steering for half a second does.
HANDS_ON = 15.
HANDS_OFF = 10.
HANDS_ON_S = 0.5
HANDS_OFF_S = 0.2


class HandsOn:
  def __init__(self):
    self.on = False
    self.on_frames = self.off_frames = 0

  def update(self, torque: float) -> bool:
    """torque: 0x240 counts, once per 100 Hz frame."""
    torque = abs(torque)
    self.on_frames = self.on_frames + 1 if torque > HANDS_ON else 0
    self.off_frames = self.off_frames + 1 if torque < HANDS_OFF else 0
    if not self.on and self.on_frames >= round(HANDS_ON_S / DT_CTRL):
      self.on = True
    elif self.on and self.off_frames >= round(HANDS_OFF_S / DT_CTRL):
      self.on = False
    return self.on


class AngleSender:
  """STANDBY -> DRIVE -> STANDBY, and the angle on the wire: the standard angle-car path (Tesla's, VW MEB's). In STANDBY the
  target is the measured angle (0x082); DRIVE starts from it and moves to the plan under Tesla's apply_steer_angle_limits_vm
  with the panda row's limits and the panda's own vehicle model (the jerk and rate step from the last target, then the
  lateral-accel ceiling), clipped to the EPS's clamp at its own speed too. No fade, no reference wait, no monitors: the EPS
  checks itself and says so on 0x6B2 (AngleFeedback)."""

  def __init__(self):
    self.lat_active = False           # openpilot steers (the latest update)
    self.law_off = False              # V6, the steering law suspect: DRIVE is over for this drive (AngleFeedback.law_suspect, law_fault)
    self.VM = VehicleModel(get_safety_CP())
    self.drive = False
    self.standby_frames = 0
    self.drive_frames = 0
    self.apply_angle_last = 0.
    # the angle openpilot reports as sent (actuatorsOutput.steeringAngleDeg), in 0x082's frame as the plan and openpilot's
    # measured angle are: the DRIVE target on the wire; in STANDBY the wheel
    self.output_deg = 0.
    self.standby_target = 0         # 0.1 deg: the last STANDBY target sent, the EPS's and the panda's last angle
    self.drive_start_ns = 0
    self.not_running = False        # the last DRIVE ended because the EPS never reported STEERING
    self.steering_seen = False      # the EPS reported STEERING (or reason 7) since this DRIVE began
    self.waited = False             # this DRIVE met REASON 6 before steering (ENGAGE_ACCEPT_S)
    self.wait_allowed = False       # and it was the run's first to: the silent wait is its own
    self.clamp_block_ns: int | None = None   # a TGT_CLAMP drop: no DRIVE until TGT_CLAMP_HOLD_S after it
    self.track_standby_ns: int | None = None  # STANDBY with REASON 15 on a fresh 0x6B2 since (TRACK_FAULT_STANDBY_S)
    self.cause = Cause.NONE

  def max_step(self, v_ego_raw: float) -> float:
    """The most a DRIVE target moves in one frame: the vehicle model's jerk step, at most the rate cap (as
    apply_steer_angle_limits_vm takes it, and the panda checks)."""
    return min(get_max_angle_delta_vm(max(v_ego_raw, 1.), self.VM, AngleLimits), AngleLimits.ANGLE_LIMITS.MAX_ANGLE_RATE)

  def max_angle(self, v_ego_raw: float) -> float:
    return min(get_max_angle_vm(max(v_ego_raw, 1.), self.VM, AngleLimits), AngleLimits.ANGLE_LIMITS.STEER_ANGLE_MAX)

  def update(self, lat_active: bool, desired_deg: float, wheel_deg: float, v_ego_raw: float, fb: AngleFeedback,
             drive_rejected: bool) -> tuple[int, int]:
    """(mode, target in 0.1 deg) for this frame. wheel_deg is 0x082 as the panda measures it, openpilot's measured angle;
    desired_deg, the plan, is in the same frame."""
    self.lat_active = lat_active
    # the warning itself ends nothing. But steering that has ended by itself, at a stop or because the EPS gave up, stays off
    if not self.law_off and (fb.law_fault or (fb.law_suspect and not self.drive and v_ego_raw < LAW_STOP_SPEED)):
      self.law_off = True
      carlog.error({"event": "mazdaAngleEpsLawOff", "fault": fb.law_fault, "v_ego": v_ego_raw})
    if fb.restarted:
      # a new telemetry run (counter 0): the EPS came back from a call gap or a stock period and is not
      # steering. Whatever was held before it does not count, even if the run is already fresh again.
      self.drive = False
      self.standby_frames = 0
    clamped = fb.tgt_clamp_frames >= TGT_CLAMP_FRAMES
    clamp_hold = self.clamp_block_ns is not None and fb.now_ns - self.clamp_block_ns < TGT_CLAMP_HOLD_S * 1e9
    if self.drive:
      # a CALL_GAP or STATE_FAULT frame ends DRIVE at once, inside the engage grace too (the EPS has disarmed); a latched
      # fault ends it through fb.steerable (FAULT, and the hold after it)
      keep = lat_active and fb.steerable and not drive_rejected and not clamped and fb.eps_event is None and not self.law_off
      self.steering_seen = self.steering_seen or fb.reason in DRIVE_REASONS
      if self.steering_seen:
        fb.accept_used = False      # the EPS steered: a later refusal in this run is a first one again
        fb.accept_retries = 0       # and the accept fault's self-clearing count starts over
      since_s = (fb.now_ns - self.drive_start_ns) * 1e-9
      # REASON 6 before the run started: the EPS waits for THETA and 0x082 to agree (a wheel turning fast). Silently for
      # ENGAGE_ACCEPT_S on the run's first such DRIVE, for ENGAGE_ACCEPT_HANDS_S on any while the driver turns the wheel
      # (HandsOn); past that, or on any other, the accept fault
      waiting = not self.steering_seen and fb.reason == Reason.ANGLE_INVALID
      if waiting and not self.waited:
        self.waited, self.wait_allowed = True, not fb.accept_used
        fb.accept_used = True
      wait_ok = waiting and ((fb.hands_on and since_s < ENGAGE_ACCEPT_HANDS_S) or (self.wait_allowed and since_s < ENGAGE_ACCEPT_S))
      grace = self.drive_frames < ENGAGE_GRACE_FRAMES or since_s < ENGAGE_GRACE_S
      running = fb.reason in DRIVE_REASONS or wait_ok or (grace and not waiting)
      self.not_running = keep and not running
      if not (keep and running):
        self.drive = False
        self.standby_frames = 0
        if self.not_running and waiting:
          # steerFaultTemporary until a new run starts, or until it clears itself (ACCEPT_RETRY_*)
          fb.accept_latched = True
          fb.accept_ns, fb.accept_agree_ns = fb.now_ns, None
        if clamped:
          self.clamp_block_ns = fb.now_ns
        self.cause = (Cause.PANDA_REFUSED if drive_rejected else Cause.TARGET_CLAMP if clamped else
                      Cause.NOT_RUNNING if self.not_running else fb.cause)
    elif (lat_active and fb.ready and fb.reason == Reason.NO_REQUEST and self.standby_frames >= STANDBY_HOLD_FRAMES
          and not drive_rejected and not clamp_hold and not self.law_off and not fb.unasked_torque
          and abs(wheel_deg) <= self.max_angle(v_ego_raw) and abs(wheel_deg) <= (fb.eps_clamp_deg or 0.)):
      # Engage from the wheel: the first DRIVE target is exactly the last STANDBY target, which the EPS took as its last
      # accepted target and the panda holds as its last angle; the limits move it to the plan from there.
      self.drive = True
      self.drive_frames = 1
      self.drive_start_ns = fb.now_ns
      self.steering_seen = self.waited = False
      self.cause = Cause.NONE
      self.apply_angle_last = self.output_deg = self.standby_target / DEG_TO_CAN
      return MODE_DRIVE, self.standby_target

    if self.drive:
      # Reason 7 (the EPS's hand-over latch: the driver has the wheel) is DRIVE as usual: the target stays the plan, and
      # the EPS brings its gain back from the wheel when the hand lets go. While the EPS holds the run's start (reason 6)
      # the target is the measured angle, as in STANDBY.
      plan = wheel_deg if not self.steering_seen and fb.reason == Reason.ANGLE_INVALID else desired_deg
      angle = apply_steer_angle_limits_vm(plan, self.apply_angle_last, v_ego_raw, wheel_deg, True, AngleLimits, self.VM)
      clamp = fb.eps_clamp_deg
      if clamp is not None:
        angle = float(np.clip(angle, -clamp, clamp))
      # the step again, after the lateral-accel ceiling and the EPS's clamp: at a crawl in a tight turn the ceiling moves
      # with each wobble of vEgoRaw (3.8 deg in one frame at 6 km/h), and the panda checks the step on every frame. Its
      # own ceiling is taken 1 m/s slower, looser than this one, so a target that comes down to it over a few frames passes
      step = self.max_step(v_ego_raw)
      angle = float(np.clip(angle, self.apply_angle_last - step, self.apply_angle_last + step))
      # on the 0.1 deg grid the panda sees, so the next step is measured from what went out (the panda's 2.5 deg
      # cap is exact: a float step of 2.5 must never round to 26 counts)
      target = int(np.clip(round(angle * DEG_TO_CAN), -PANDA_MAX_ANGLE, PANDA_MAX_ANGLE))
      self.apply_angle_last = self.output_deg = target / DEG_TO_CAN
      self.drive_frames += 1
      return MODE_DRIVE, target

    # STANDBY: the wheel angle, which the EPS takes as its last accepted target and the panda requires.
    # ARMED in a fresh 0x6B2 is the EPS's own word that it took a STANDBY. The hold is an extra on top of it: it counts only
    # frames the EPS is taking (lateral active, so the panda passes them) answered with ARMED, no FAULT and NO_REQUEST
    # (fb.hold_ok), and starts over on any other. It runs while the reference latches and the SPEED page is awaited; DRIVE
    # still needs fb.ready.
    taking = lat_active and not drive_rejected and fb.hold_ok and not fb.restarted
    self.standby_frames = min(self.standby_frames + 1, 255) if taking else 0
    if fb.accept_latched:
      # the accept fault clears itself once THETA and the wheel have agreed for ACCEPT_RETRY_AGREE_S on an armed, latched EPS,
      # ACCEPT_RETRY_MIN_S after it latched, at most ACCEPT_RETRIES_MAX times a run (accept_used stays: a refusal after it
      # faults at once, or waits ENGAGE_ACCEPT_HANDS_S under HandsOn)
      agree = fb.hold_ok and fb.fast["ref_latched"] and abs(fb.fast["theta_deg"] - wheel_deg) <= ACCEPT_RETRY_TOL_DEG
      if not agree:
        fb.accept_agree_ns = None
      elif fb.accept_agree_ns is None:
        fb.accept_agree_ns = fb.now_ns
      if (agree and fb.accept_retries < ACCEPT_RETRIES_MAX and fb.now_ns - fb.accept_agree_ns >= ACCEPT_RETRY_AGREE_S * 1e9
          and fb.accept_ns is not None and fb.now_ns - fb.accept_ns >= ACCEPT_RETRY_MIN_S * 1e9):
        fb.accept_latched = False
        fb.accept_retries += 1
    # REASON 15 that outlives the STANDBY sent after it: the EPS holds the fault until power-off (TRACK_FAULT_STANDBY_S)
    if fb.stream_expected and fb.fresh and fb.reason == Reason.TRACK_FAULT:
      if self.track_standby_ns is None:
        self.track_standby_ns = fb.now_ns
      elif fb.now_ns - self.track_standby_ns >= TRACK_FAULT_STANDBY_S * 1e9 and not fb.track_fault_stuck:
        carlog.error({"event": "mazdaAngleEpsTrackFaultHeld", "firmware": fb.firmware})
        fb.track_fault_stuck = True
    else:
      self.track_standby_ns = None
    # what keeps DRIVE away now; with nothing on the feedback's side, the reason the last DRIVE ended
    if not lat_active:
      self.cause = Cause.NONE
    elif clamp_hold:
      self.cause = Cause.TARGET_CLAMP
    elif fb.cause != Cause.NONE:
      self.cause = fb.cause
    self.apply_angle_last = self.output_deg = wheel_deg
    self.standby_target = int(np.clip(round(wheel_deg * DEG_TO_CAN), -PANDA_MAX_ANGLE, PANDA_MAX_ANGLE))
    return MODE_STANDBY, self.standby_target


def angle_eps_fw(car_fw: list[structs.CarParams.CarFw]) -> set[bytes]:
  return {fw.fwVersion for fw in car_fw if fw.ecu == 'eps'}