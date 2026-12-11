"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

In-EPS angle steering for the KSD5 EPS, wire protocol M1 with telemetry layout 4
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
  and a 0x6B3 IDENT page shows a (BUILD, CAL_ID) pair on this side's list (every 0x6B3: LAYOUT 4).
  STANDBY_HOLD_FRAMES of that, answered with NO_REQUEST, are kept as an extra on top of ARMED.
- openpilot's measured angle (carState steeringAngleDeg) is 0x082, as on the torque path. The panda gets 0x082 in
  STANDBY, and the first DRIVE target is the last STANDBY target.
- DRIVE (mode 2) with the planned angle while that holds. Back to STANDBY as soon as it stops holding,
  when the EPS has not reported STEERING within ENGAGE_GRACE_FRAMES of DRIVE, or when the panda refused
  a DRIVE frame. Never a torque frame: an angle EPS gets zero torque from this side, whatever happens.

This file is the standard angle-car path (Tesla's and VW MEB's shape) for the pairs whose EPS checks itself
(THIN_FIRMWARES). The older pairs keep this side's own checks (the reference check against 0x082 and the target in THETA's
frame, the monitors, the engage fade): angle_legacy.py.

Every angle on the wire has the sign of 0x082 STEER_ANGLE (openpilot steeringAngleDeg).
"""
from enum import IntEnum

import numpy as np

from opendbc.car import DT_CTRL, structs
from opendbc.car.carlog import carlog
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
# The EPS firmwares DRIVE is allowed with, as (BUILD, CAL_ID) pairs from the 0x6B3 IDENT page (mazda.h
# mazda_angle_firmware_known, the same pairs, checked by test). CAL_ID is the CRC-16/CCITT-FALSE of the calibration
# block (spec consts.cal_id_of), so a pair pins both the code and the tune openpilot steers with (review F12). Build and
# calibration are checked together: a listed CAL_ID on the other listed build is refused (Cause.CAL_UNKNOWN), and so is
# any other build (Cause.BUILD_OLD below the first, BUILD_NEW above the last, BUILD between) or calibration. A new
# firmware is a new pair here and there, and its delay in FIRMWARE_STEER_DELAYS, in the same change.
# - 0x0A, revision 2.5.3 (spec25, calibration v6): cal_target_r5, the firmware on the tester's car.
# - 0x0C, revision 2.6.x (spec26, calibration v8; the final revision keeps the build byte): cal_target_r8n, owner-confirmed
#   2026-12-08 (eps_angle DECISIONS.md): cal_target_r8k with w_ref_max 4819, kv_q16 [6400, 6400, 4800, 0, 0, 0] and
#   kv_sat 450. 0x0C changes the EPS's loop law (spec26 ERRATA K1 and L1) and calibration format, not the wire: the same
#   reasons, counters and pages, every telemetry field keeping its meaning (I_TERM and D_PRE come from the R8 law; this
#   side only logs them).
#   cal_target_r8q (0xDAA2), revision 2.6.4's chosen tuning (2026-12-09): r8n with ki_q16 / ks_q16 / kf_d changed at the
#   60 / 80 / 120 km/h knots only. r8n stays accepted (owner-confirmed, an image on the same firmware); r8p (0x7ED5)
#   was not chosen and is refused.
# Dropped 2026-12-08, refused again: cal_fd_r5 (0x5F86), BUILD 0x0B (revision 2.5.4) and cal_target_r8k (0xA07B, never
# off the bench, superseded by r8n).
CAL_ID_R5 = 0xF272
# r8n's CAL_ID: the spec26 serialiser's for the block above, the value the firmware build reports. A different build
# report is corrected here and in mazda.h MAZDA_ANGLE_CAL_ID_R8N.
CAL_ID_R8N = 0x7D80
CAL_ID_R8Q = 0xDAA2       # the spec26 serialiser's for cal_target_r8q; mazda.h MAZDA_ANGLE_CAL_ID_R8Q
BUILD_12 = 0x0C
# BUILD 0x0C's accepted calibrations, {CAL_ID: spec26 name}. Choosing the final tuning is one entry here and one row in
# mazda.h's MAZDA_ANGLE_FIRMWARES (the pins in the tests then name it); FIRMWARES, FIRMWARE_STEER_DELAYS and PLAUS_TIERS
# follow from this. Its delay and plausibility tiers are build 12's (r8n's simulated delay, r5's tiers) until it has its own.
BUILD_12_CALS = {
  CAL_ID_R8N: "cal_target_r8n",
  CAL_ID_R8Q: "cal_target_r8q",
}
# - 0x0D, revision 2.7 (spec27, calibration v9), NOT FINAL (2026-12-10: a trial image, not cleared for a car): the driver
#   override moves into the EPS (a gain that falls while a hand opposes the loop's demand for more than 48 ms: 1 at 24
#   counts, 0 at 36, back over 0.2 s; a backstop latch after 0.75 s over 30 counts against a delivered output, or on
#   stock's own exit count at 0.54 s), and it
#   reports both. The wire is unchanged (layout 4,
#   0x6B2 as before, ANG_RSVD 0, reason 14 still SLEW); page MOTOR byte 6 and page LAW bytes 4-5 carry the new fields
#   (decode_slow rev27). No tracking self-check, no low-speed hold, the engage blend off: those stay on this side.
#   Its tracking words are r8q's, so it takes r8q's loop delay, plan lead and plausibility tiers until it has a drive.
#   The CAL_ID changes with every rebuild of the block: THE ONE LINE TO EDIT here is CAL_ID_R9A, with mazda.h
#   MAZDA_ANGLE_CAL_ID_R9A; every table below follows from BUILD_13_CALS. The swing study's A/B block
#   (cal_target_r9a_swing, 0x4DA6 as built with 0x1598) is not listed: one more entry here and one row in mazda.h, once
#   the firmware review clears it.
BUILD_13 = 0x0D
CAL_ID_R9A = 0x1598        # the spec27 serialiser's for cal_target_r9a; mazda.h MAZDA_ANGLE_CAL_ID_R9A
BUILD_13_CALS = {
  CAL_ID_R9A: "cal_target_r9a",
}
# - 0x10, revision 2.8 (calibration v12; the final contract, round 4, 2026-12-10): the EPS checks itself (its tracking
#   self-check ends steering with REASON 15 TRACK_FAULT; the first trip of a power cycle clears on a STANDBY, from the
#   second the fault holds until power-off; the driver override, its hand-over latch REASON 7 / LAW_LATCHED from stock's
#   exit counter only), so this side runs the standard angle-car path on it (THIN_FIRMWARES). Wire and layout 4 as
#   before, its own page cadence (PAGE_CYCLE_REV28: no TBAR) and pages LAW / MOTOR (decode_slow rev28). A run starts only
#   with |THETA - 0x082| within the tolerance the reference was latched with (it replaces this side's RefCheck): otherwise
#   REASON 6 ANGLE_INVALID, not latched, tried again every tick (ENGAGE_ACCEPT_S). Builds 0x0E and 0x0F (the 2.8 trials)
#   never shipped: every pair on them is refused. BUILD_16 and its CAL_IDs are the only place these numbers are written on
#   this side; mazda.h MAZDA_ANGLE_BUILD_16 / MAZDA_ANGLE_CAL_ID_R9B are the panda's. r9b only, as on the earlier builds
#   (coordinator, round 4): cal_target_r9a as calibration v12 (0x6073) is built by the spec but not listed.
BUILD_16 = 0x10
CAL_ID_R9B = 0x13B7        # cal_target_r9b as calibration v12, the spec27 serialiser's
BUILD_16_CALS = {
  CAL_ID_R9B: "cal_target_r9b",
}
FIRMWARES = {
  (0x0A, CAL_ID_R5): "cal_target_r5",
  **{(BUILD_12, cal_id): name for cal_id, name in BUILD_12_CALS.items()},
  **{(BUILD_13, cal_id): name for cal_id, name in BUILD_13_CALS.items()},
  **{(BUILD_16, cal_id): name for cal_id, name in BUILD_16_CALS.items()},
}
BUILD_IDS = tuple(sorted({build for build, _ in FIRMWARES}))
CAL_IDS = {cal_id: name for (_, cal_id), name in FIRMWARES.items()}
LAYOUT_VERSION = 4        # telemetry layout, every 0x6B3 byte 0 [7:4]
CTR_RESTART = 0           # both counters: the first frame of a run, never inside one


class Page(IntEnum):
  """0x6B3 byte 1 [7:5]: which payload bytes 4-6 carry. A run starts with IDENT."""
  IDENT = 0               # BUILD, CAL_ID
  LAW = 1                 # AUTH, LAW_LATCHED / LAW_GL (revision 2.7: AUTH the smallest gain, the YIELD field 0), DRIVER
  LOOP = 2                # I_TERM, D_PRE
  MOTOR = 3               # MOTOR (0xFFF850DE), SHAPER_CLAMP (layout 4); revision 2.7: HANDS, DRV_OPPOSE, DRV_SIGN
  TBAR = 4                # TBAR (-0xFFF8500C), SEEDS (revision 2.5)
  SPEED = 5               # SPEED_BAD, SUBST, SPD_TARGET, SPD_USED (layout 3)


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
  # only by a STANDBY; on a THIN_FIRMWARES pair it holds DRIVE off and raises steerFaultTemporary (EPS_FAULT_HOLD_S)
  TRACK_FAULT = 15


# Reasons under which a DRIVE stream is working as intended
DRIVE_REASONS = (Reason.STEERING, Reason.AUTHORITY_ZERO)


class Cause(IntEnum):
  """Why DRIVE is not available, for logs and a user-facing alert (AngleFeedback.cause, AngleSender.cause)."""
  NONE = 0
  NO_TELEMETRY = 1        # no fresh 0x6B2 (stock mode, a call gap, a new run, lost frames)
  BUILD = 2               # no IDENT page yet, or a build / layout this code does not speak (a build between listed ones)
  EPS_FAULT = 3           # FAULT, or ARMED 0 / a gross THETA vs 0x082 mismatch (older pairs)
  ANGLE_INVALID = 4       # REF_LATCHED 0: the EPS has no angle reference yet
  SPEED_INVALID = 5       # reason 11 / SPEED_BAD: the EPS does not trust its speed (not a fault)
  SPEED_UNKNOWN = 6       # no SPEED page this run yet
  SPEED_MISMATCH = 7      # SPD_USED and ENGINE_DATA disagree beyond the spec's speed allowance
  REF_PENDING = 8         # the reference check's estimate, or the measured angle's slew to it
  REF_CHECK = 9           # the reference check refused (offset over the gate, or THETA - 0x082 tripped)
  TARGET_CLAMP = 10       # the EPS clamped the target (TGT_CLAMP) on TGT_CLAMP_FRAMES 0x6B3 in a row
  PANDA_REFUSED = 11      # the panda refused a DRIVE frame
  NOT_RUNNING = 12        # the EPS never reported STEERING after DRIVE
  CALL_GAP = 13           # reason 12: the EPS detected a call gap it did not predict and restarted its run (re-arm)
  STATE_FAULT = 14        # reason 13: the EPS found its own state corrupt and re-initialises (logged; STANDBY re-arms)
  CAL_UNKNOWN = 15        # an IDENT page whose (BUILD, CAL_ID) is not in FIRMWARES: never DRIVE (permanent)
  TRACKING = 16           # this side's tracking monitor tripped: STANDBY, no DRIVE for TRACK_BLOCK_S (temporary)
  BUILD_OLD = 17          # an IDENT page with a BUILD older than BUILD_IDS: the EPS needs this side's firmware
  BUILD_NEW = 18          # an IDENT page with a BUILD newer than BUILD_IDS: this side needs the EPS's software
  CAL_INVALID = 19        # any reason-10 frame (R3): the EPS refuses its own calibration block, never clears (permanent)
  PROTOCOL = 20           # a reason-12 0x6B2 with a counter other than 0 or ARMED 1: not revision 2.5's EPS (permanent)
  PLAUSIBILITY = 21       # the wheel did not reach the target sent (TargetPlausibility): no DRIVE for PLAUS_BLOCK_S (temporary)
  YAW_CHECK = 22          # 0x082's curvature and the yaw rate disagree (YawConsistency): no DRIVE until they agree (temporary)
  SENDER_CHECK = 23       # the frame on the wire is not the target computed, or stuck while the plan moves (older pairs)

# The causes that clear by themselves: the EPS re-arms on its own after a call gap or a state fault, and the next STANDBY
# takes it back to DRIVE. Every other cause can last indefinitely (no telemetry, an EPS fault, the angle or the speed
# invalid, unknown or mismatched, the reference check pending or refused, a build or calibration this side refuses), and
# must not be hidden behind a silent banner (rev 2.5 item 6). carstate exposes the class of the fault it raises:
# CarState.angle_fault_self_clearing, true only while the angle path's steerFaultTemporary rests on one of these alone.
SELF_CLEARING_CAUSES = frozenset({Cause.CALL_GAP, Cause.STATE_FAULT})

# ---- the panda's row: mazda.h MAZDA_ANGLE_LIMITS / MAZDA_ANGLE_PARAMS, the spec's consts.panda_row() ----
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
# Every other body steers with its own specs, under the panda and EPS rows built for the CX-5: on a body whose
# steerRatio x wheelbase is smaller they allow more lateral accel and jerk than intended (owner-accepted 2026-12-07:
# Mazda3 x1.29, Mazda6 x1.11; CX-9 / CX-8 x0.95, stricter).
ANGLE_MODEL_BODIES = ("MAZDA_CX5_2022", "MAZDA_CX5")
ANGLE_MODEL_PLATFORM = "MAZDA_CX5_2022"

# ---- CarParams for the angle EPS (interface.py) ----
# steerActuatorDelay: openpilot's lagd starts from it plus 0.2 s and measures desired lateral accel (controlsState
# desiredCurvature x v^2) against the car's (yaw rate x v), so the parameter is the end-to-end delay minus 0.2 s;
# modeld then looks that far ahead in the plan. End to end for angle mode at 15-45 m/s, 0.5-1 Hz [inferred, from the
# eps_angle control/rev4 REPORT section 4]: about 24 ms carControl to 0x243 [read, stock], 178-309 ms 0x243 target to
# column angle [simulated, angsim4 nominal at 22.5 / 37.5 m/s], about 75 ms column angle to curvature [read, stock:
# desired curvature to curvature 208-248 ms minus desired curvature to angle 134-170 ms]: 0.28-0.41 s, middle 0.35. The
# torque path's lagd learns 0.32-0.37 s on the owner's car [read].
# Measured on cal_target_r5 [read, 2026-12-08 drive r157, lagd's own estimator replayed at 22-35 m/s]: 0.53 s in the
# best-correlated windows (median 0.533, p10-p90 0.525-0.54); the EPS's slow-band stick-slip adds to the 0.2 s it takes at
# 0.15-2 Hz. Their NCC peaks at 0.94, under lagd's 0.95, so lagd holds this start value rather than learning one.
# The delay is the firmware's, not the car's: F188 is the same for every build, so CarParams (built before any telemetry)
# cannot tell r5 from r8n. FIRMWARE_STEER_DELAYS holds each firmware's number by the (BUILD, CAL_ID) its IDENT page
# reports, AngleFeedback.steer_actuator_delay reads it once an IDENT page with a pair in FIRMWARES has arrived (before
# DRIVE can start), carStateSP carries it, and lagd starts from it in place of CarParams' (openpilot
# sunnypilot/livedelay). The CarParams value is the longest of them, so until the firmware is known, and on any openpilot
# side that does not read the field, the delay is the long one: the plan is taken further ahead than a faster firmware
# needs, which steers a little early, never later than the plan [inferred: a delay assumed short of the real one is the
# phase lag that makes the model's closed loop weave].
# - r5 (BUILD 0x0A): 0.33, measured as above.
# - r8n (BUILD 0x0C): LOOP_DELAY_R8N, re-measured for r8n in simulation on the refitted plant: 0.20 s, +-0.06
#   [simulated; not measured on a car], the same as r8k's simulated figure it first carried over (eps_angle
#   control/receiver_261 delay_r8k.py: target to THETA, lagd's NCC form; that harness put r5 about a third long against
#   its measured 0.33). lagd measures only above 80 km/h (its MIN_VEGO); below, the fixed number is all there is.
# - r8q (BUILD 0x0C): LOOP_DELAY_R8Q 0.25 s [simulated: 0.24-0.28 s at 90-130 km/h, eps_angle control/turn1020_2026-12-08
#   ADDENDUM 10 item 4; measured on the third drive, route 0000016a: target to wheel 0.20-0.32 s at 15-90 km/h].
#
# Two numbers per firmware since 2026-12-10, because the third drive showed they are not the same thing:
# - FIRMWARE_LOOP_DELAYS: the 0x243 target to the wheel, the EPS loop alone. It times TargetPlausibility's window (how far
#   back a target the wheel may still be answering, angle_legacy) and nothing else.
# - FIRMWARE_STEER_DELAYS: what openpilot is told (steerActuatorDelay), as on every other car the end-to-end delay less
#   lagd's 0.2 s. For build 12 it is the loop delay plus PLAN_LEAD_S: on route 0000016a the model was told 0.45 s and the
#   desired-to-achieved curvature lag measured 0.55-0.61 s at 45-86 km/h (drive3_plans WEAVE_REPORT: the column, tyres and
#   camera take 0.25-0.33 s on this car, not 0.2), and lagd, which would learn it, never ran (it needs 80 km/h and an NCC
#   of 0.95). Replayed in closed loop on the low-speed turn set, the target sent 0.15 s earlier cuts the time over 1.5 deg
#   off from 28-31 % to 19-27 % (drive 3) and 25-29 % to 18-20 % (the r5 drives); 0.25 s starts to overshoot [simulated,
#   drive3_plans LOWSPEED_REPORT and the 2026-12-10 sweep at 0.05 s steps]. r5's number was measured end to end and stays.
#   The lead is flat over speed: both reports ask for the same 0.10-0.16 s, at 15-35 and at 45-86 km/h, and lagd carries
#   one number. Tesla's is a fixed 0.1 s and lagd learns the rest; here lagd cannot, so the table holds the whole of it.
#   AngleFeedback.plan_lead (False from CP_SP's ANGLE_NO_PLAN_LEAD, param MazdaEpsAnglePlanLead off) reports the loop delay
#   instead, the value before this change, for an A/B on the car. Only r8q's loop words, the ones driven, have it
#   (PLAN_LEAD_FIRMWARES: r8q, build 0x0D, build 0x10); r8n keeps its loop delay until it has a drive of its own.
PLAN_LEAD_S = 0.15
LOOP_DELAY_R8N = 0.20   # re-measured in simulation for r8n (+-0.06 s), not measured on a car
LOOP_DELAY_R8Q = 0.25   # simulated for r8q (0.24-0.28 s at 90-130 km/h); third drive: 0.20-0.32 s target to wheel
FIRMWARE_LOOP_DELAYS = {
  (0x0A, CAL_ID_R5): 0.33,
  **{(BUILD_12, cal_id): LOOP_DELAY_R8N for cal_id in BUILD_12_CALS},
  (BUILD_12, CAL_ID_R8Q): LOOP_DELAY_R8Q,
  **{(BUILD_13, cal_id): LOOP_DELAY_R8Q for cal_id in BUILD_13_CALS},   # r8q's tracking words
  # revision 2.8: r8q's loop words (through r9a and r9b), the only driven loop, so r8q's end-to-end number with its lead:
  # told 0.60 s with lagd's 0.2. lagd cannot learn the rest here (it learns above 80 km/h only, at NCC 0.95) and drive 3
  # measured 0.55-0.61 s desired to achieved at 45-86 km/h
  **{(BUILD_16, cal_id): LOOP_DELAY_R8Q for cal_id in BUILD_16_CALS},
}
PLAN_LEAD_FIRMWARES = frozenset({(BUILD_12, CAL_ID_R8Q), *((BUILD_13, cal_id) for cal_id in BUILD_13_CALS),
                                 *((BUILD_16, cal_id) for cal_id in BUILD_16_CALS)})
FIRMWARE_STEER_DELAYS = {pair: delay + (PLAN_LEAD_S if pair in PLAN_LEAD_FIRMWARES else 0.) for pair, delay in FIRMWARE_LOOP_DELAYS.items()}
STEER_ACTUATOR_DELAY = max(FIRMWARE_STEER_DELAYS.values())   # CarParams': the longest, until the firmware is known
# (The 0.70 s band above 45 km/h, off by default, is sunnypilot's livedelay/firmware_lag.py PLAN_LEAD_HIGH_*, on these pairs.)
# Which side checks the steering, by firmware (owner, 2026-12-10: "The safety needs to be done in the eps firmware and we
# should not diverge too far from existing angle implementations like Tesla and ID4").
# - THIN_FIRMWARES: the pairs whose EPS checks itself (revision 2.8 on: its own tracking self-check, reported as REASON 15
#   TRACK_FAULT, and the driver override). This side runs the standard angle-car path on them, as Tesla and VW MEB do:
#   the plan as the target, under the panda row's limits from the last target, starting from the measured angle; the
#   EPS's fault reasons as steerFaultTemporary; steeringPressed from 0x240. AngleFeedback and AngleSender below.
# - every other pair in FIRMWARES (0x0A, 0x0C, the 0x0D trial images) has no self-check in the EPS, so this side keeps one:
#   angle_legacy.py, behaviour frozen as driven, to be deleted with the last of them.
THIN_FIRMWARES: frozenset[tuple[int, int]] = frozenset((BUILD_16, cal_id) for cal_id in BUILD_16_CALS)
# The pairs whose EPS owns the driver override and reports it on pages LAW and MOTOR (decode_slow rev27): logged, and on
# 0x0D read by angle_legacy's EpsHand.
EPS_OVERRIDE_FIRMWARES: frozenset[tuple[int, int]] = frozenset((BUILD_13, cal_id) for cal_id in BUILD_13_CALS) | THIN_FIRMWARES
YIELD_DEG = 0.25          # page LAW YIELD, deg per count: reads 0 (no yield is built); decoded for logs

# The 0x6B3 page cadence, by firmware: the one table the pages' order and rate come from (the run's counter-0 frames are
# IDENT, then the cycle from its start; one 0x6B3 every FB_FRAME_S). The older pairs: TBAR (and its SEEDS) once a
# cycle. THIN_FIRMWARES (revision 2.8's final contract, spec27 PAGE_SEQ): no TBAR page (one is a protocol error),
# LOOP / MOTOR / LAW twice a cycle, SPEED and IDENT once as before; SEEDS moves to page LAW byte 5 bits 6:0 (decode_slow
# rev28).
FB_FRAME_S = 0.012
PAGE_CYCLE_LAYOUT4 = (Page.LOOP, Page.MOTOR, Page.TBAR, Page.LAW, Page.LOOP, Page.MOTOR, Page.SPEED, Page.IDENT)
PAGE_CYCLE_REV28 = (Page.LOOP, Page.MOTOR, Page.LAW, Page.LOOP, Page.MOTOR, Page.LAW, Page.SPEED, Page.IDENT)


def page_cycle(firmware: tuple[int, int] | None) -> tuple[Page, ...]:
  return PAGE_CYCLE_REV28 if firmware in THIN_FIRMWARES else PAGE_CYCLE_LAYOUT4


def page_period_s(firmware: tuple[int, int] | None, page: Page) -> float:
  """How often a page comes on this firmware (the SPEED page: 96 ms on both cadences)."""
  cycle = page_cycle(firmware)
  return len(cycle) * FB_FRAME_S / cycle.count(page)
# A latched EPS fault on a pair in THIN_FIRMWARES (any 0x6B2 with FAULT, or REASON 15 TRACK_FAULT: the EPS has ended
# steering itself and clears it only on a STANDBY): no DRIVE and steerFaultTemporary for this long after the last such
# frame, then STANDBY re-arms the EPS and DRIVE comes back as after any engage. The older pairs' tracking block's time
# (angle_legacy TRACK_BLOCK_S), the "existing block time" of the 2.8 contract.
EPS_FAULT_HOLD_S = 1.0
# Build 0x10 clears only the first TRACK_FAULT of a power cycle on a STANDBY; from the second, FAULT, ARMED 0 and REASON 15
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
# THIN_FIRMWARES: how long DRIVE is held while the EPS refuses to start the run with REASON 6 ANGLE_INVALID (|THETA - 0x082|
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

# ---- the EPS's speed (0x6B3 page SPEED) ----
# The EPS indexes its clamp, jump and rate rows with its own slewed speed (SPD_USED). The rows assume it reads
# at most CLAMP_SPEED_MARGIN_RAW x 0.5 km/h above the panda's: beyond that its clamp can bind on panda-legal
# targets (review F2, F3). The value is the spec's (consts.CLAMP_SPEED_MARGIN_RAW, 4 since revision 2.3, erratum
# E1: the EPS reads the same 0x202 field as the panda). It cannot drift: gen_golden_m1.py writes the spec's value
# into golden_m1/telemetry_m1.json, its --check fails when that is stale, and test_mazda_angle.py requires this
# constant to equal the golden's.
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
TGT_CLAMP_FRAMES = 3
TGT_CLAMP_HOLD_S = 1.
# AUTH_CLIP (layout 4, every 0x6B3): the EPS's output saturated on its authority table A(v), below both d_max and
# the stock limit. Telemetry only: DRIVE goes on, the EPS just steers less hard than asked. AUTH_CLIP_FRAMES
# 0x6B3 in a row (about 0.5 s) make it persistent, which carstate reports (angle_auth_clipped) so a "steering
# limited" alert can name the EPS's table as the reason; openpilot's own angle saturation check (THETA not
# following the plan) is what raises the alert.
AUTH_CLIP_FRAMES = 42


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
  """0x6B2, layout 4 (protocol_m1.md 3.1; unchanged since layout 2)."""
  theta = int.from_bytes(dat[0:2], "big", signed=True)
  ref = int.from_bytes(dat[2:4], "big", signed=True)
  rate = _s12((dat[4] << 4) | (dat[5] >> 4))
  return {"theta_deg": theta / 16., "ref_deg": ref / 10., "rate_deg_s": rate * 0.498,
          "running": bool(dat[5] & 0x8), "ref_latched": bool(dat[5] & 0x4), "armed": bool(dat[5] & 0x2), "fault": bool(dat[5] & 0x1),
          "reason": dat[6] >> 4, "counter": dat[6] & 0xF}


def decode_slow(dat: bytes | bytearray, rev27: bool = False, rev28: bool = False) -> dict:
  """0x6B3, layout 4 (protocol_m1.md 3.2): the flags and the slot in every frame, then the page payload.
  Raw units: slot and MOTOR native EPS sign, I_TERM / D_PRE output units, TBAR and DRIVER 0x082 sign.
  rev27: the frame is from a firmware in EPS_OVERRIDE_FIRMWARES (the same layout number, so the caller says so from the
  IDENT page; spec27 angle_ref_mazda.frame_slow / wire_hands). Page LAW: AUTH is the smallest of the authority ramp, the
  post-latch ramp and the opposing-hand gain, and byte 5's low 7 bits are the YIELD field (two's complement, 0.25 deg per
  count, op sign; no yield is built, it reads 0) in place of LAW_GL. Page MOTOR byte 6 adds HANDS (bits 2:1: 0, 1 or 3),
  DRV_OPPOSE (bit 3: while steering and not latched, the driver torque above H's threshold against the loop's
  pre-saturation demand for H's 48 ms, so it stays 1 while the hand holds the output at zero) and DRV_SIGN (bit 4: 1 =
  the hand pushes op-positive, left). Revision 2.8 adds ASSIST (bit 6: the driver helping in the direction of travel; bit 5
  is reserved, always 0), and DRV_OPPOSE there means counter-torque against the direction of travel (or any torque on a
  straight); all of it for logs, nothing acts on it. Other firmwares send 0 in those bits and decode as before.
  rev28: a pair in THIN_FIRMWARES, revision 2.8's final telemetry: page LAW byte 5 bits 6:0 are SEEDS (bit 7 LAW_LATCHED
  stays; no YIELD); page MOTOR byte 6: HANDS 3 while latched and 0 otherwise, DRV_OPPOSE, bit 4 (DRV_SIGN before) and bit 5
  reserved 0, bit 6 ASSIST; no TBAR page (PAGE_CYCLE_REV28). AUTH_CLIP reads 0 on it."""
  page = dat[1] >> 5
  d = {"layout": dat[0] >> 4, "counter": dat[0] & 0xF, "page": page,
       "tgt_clamp": bool(dat[1] & 0x10), "auth_clip": bool(dat[1] & 0x8), "stock_clip": bool(dat[1] & 0x4),
       "rl_active": bool(dat[1] & 0x2), "d_sat": bool(dat[1] & 0x1), "slot": int.from_bytes(dat[2:4], "big", signed=True)}
  if page == Page.IDENT:
    d.update(build=dat[4], cal_id=int.from_bytes(dat[5:7], "big"))
  elif page == Page.LAW:
    d.update(authority=dat[4], law_latched=bool(dat[5] & 0x80), driver=int.from_bytes(dat[6:7], "big", signed=True))
    if rev28:
      d.update(seeds=dat[5] & 0x7F)
    elif rev27:
      y = dat[5] & 0x7F
      d.update(yield_deg=(y - 0x80 if y & 0x40 else y) * YIELD_DEG)
    else:
      d.update(law_gain=dat[5] & 0x7F)
  elif page == Page.LOOP:
    w = int.from_bytes(dat[4:7], "big")
    d.update(i_term=_s12(w >> 12), d_pre=_s12(w & 0xFFF))
  elif page == Page.MOTOR:
    d.update(motor=int.from_bytes(dat[4:6], "big", signed=True), shaper_clamp=bool(dat[6] & 0x1))
    if rev28:
      d.update(hands=(dat[6] >> 1) & 0x3, drv_oppose=bool(dat[6] & 0x8), assist=bool(dat[6] & 0x40))
    elif rev27:
      d.update(hands=(dat[6] >> 1) & 0x3, drv_oppose=bool(dat[6] & 0x8), drv_sign=bool(dat[6] & 0x10), assist=bool(dat[6] & 0x40))
  elif page == Page.TBAR:
    # byte 6 SEEDS (revision 2.5): the engage-seed routine's write count since its block was initialised, low byte
    d.update(tbar=int.from_bytes(dat[4:6], "big", signed=True), seeds=dat[6])
  elif page == Page.SPEED:
    w = int.from_bytes(dat[4:7], "big")
    d.update(speed_bad=bool(w >> 23 & 1), speed_subst=bool(w >> 22 & 1), speed_target_kph=(w >> 10 & 0x3FF) * 0.5,
             speed_used_kph=(w & 0x3FF) * 0.5)
  return d


def slow_frame_ok(slow: dict) -> bool:
  """A 0x6B3 this code speaks (mazda.h mazda_angle_rx_unchecked): LAYOUT 4 on every frame, a page layout 4
  has, a BUILD in BUILD_IDS on IDENT pages, and a run (counter 0) that starts on IDENT. Anything else is sticky."""
  if slow["layout"] != LAYOUT_VERSION or slow["page"] > max(Page):
    return False
  if slow["page"] == Page.IDENT:
    return slow["build"] in BUILD_IDS
  return slow["counter"] != CTR_RESTART


class AngleFeedback:
  """The EPS's angle telemetry, from raw 0x6B2 / 0x6B3 frames on the main bus.

  Kept out of the CANParser on purpose: the frames come and go with the EPS's output path, so they
  must never count toward canValid, and their checksum and counter are checked here exactly as the
  panda checks them (mazda.h mazda_angle_rx_unchecked):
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
    as the first), and only its own flags count: ARMED, REF_LATCHED, FAULT.
  The interface also feeds 0x082 in arrival order (the older pairs' reference check, angle_legacy), and the host time of
  each CAN batch (t_ns): the age of the latest fresh 0x6B2 is judged on that clock (FB_HOST_MAX_AGE_S). Bursts and
  gaps in delivery move both ends of that age together.
  """

  def __init__(self):
    self.counter: int | None = None   # last good 0x6B2's counter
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
    self.build_ok = False             # an IDENT page with a BUILD in BUILD_IDS
    self.build_bad = False            # a good 0x6B3 this code does not speak: sticky
    self.bad_build: int | None = None # the BUILD of the first IDENT page with another BUILD (same LAYOUT)
    self.cal_bad = False              # an IDENT page with a listed BUILD and a pair not in FIRMWARES: sticky
    self.firmware: tuple[int, int] | None = None  # (BUILD, CAL_ID) of the latest IDENT page with a pair in FIRMWARES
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
    self.seeds: int | None = None     # SEEDS (revision 2.5; page TBAR, page LAW on 2.8): the engage-seed routine's writes, for logs
    self.auth_clip_frames = 0         # 0x6B3 in a row with AUTH_CLIP
    # openpilot is told the firmware's loop delay plus PLAN_LEAD_S (FIRMWARE_STEER_DELAYS); False: the loop delay alone,
    # the value before 2026-12-10 (CP_SP ANGLE_NO_PLAN_LEAD, set by carstate), for an A/B on the car
    self.plan_lead = True

  def add_frame(self, addr: int, dat: bytes, t_ns: int | None = None) -> None:
    t = self.now_ns if t_ns is None else t_ns
    self.now_ns = max(self.now_ns, t)
    if addr == SAS_ADDR:
      return
    if len(dat) != 8 or fb_checksum(addr, dat) != dat[7]:
      self.bad_frames += 1
      return
    if addr == FB_FAST_ADDR:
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
        self.speed = self.speed_ns = None
        self.run_start_ns = t
        self.speed_mismatch = False
        self.tgt_clamp_frames = 0
        self.auth_clip_frames = 0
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
      if not fast["ref_latched"]:
        # no reference (yet, or the EPS dropped it on ANGLE_MISMATCH)
        self.ref_losses += 1
    elif addr == FB_SLOW_ADDR:
      slow = decode_slow(dat, self.firmware in EPS_OVERRIDE_FIRMWARES, self.firmware in THIN_FIRMWARES)
      self.slow = slow
      self.pages[slow["page"]] = slow
      self.page_ns[slow["page"]] = t
      self.tgt_clamp_frames = min(self.tgt_clamp_frames + 1, 255) if slow["tgt_clamp"] else 0
      self.auth_clip_frames = min(self.auth_clip_frames + 1, 255) if slow["auth_clip"] else 0
      if not slow_frame_ok(slow):
        self.build_bad = True
        if slow["page"] == Page.IDENT and slow["layout"] == LAYOUT_VERSION and self.bad_build is None:
          self.bad_build = slow["build"]   # the first one, for the alert: older or newer than this side
      elif slow["page"] not in page_cycle(self.firmware):
        # a page this firmware's cadence does not have (TBAR on a pair in THIN_FIRMWARES): a protocol error, sticky
        if not self.protocol_bad:
          carlog.error({"event": "mazdaAngleEpsProtocol", "page": slow["page"], "firmware": self.firmware})
        self.protocol_bad = True
      elif slow["page"] == Page.IDENT:
        self.build_ok = True
        if (slow["build"], slow["cal_id"]) not in FIRMWARES:
          self.cal_bad = True
        elif (slow["build"], slow["cal_id"]) != self.firmware:
          # the firmware the steering delay is chosen for (steer_actuator_delay), logged once per change
          self.firmware = (slow["build"], slow["cal_id"])
          delay = self.steer_actuator_delay
          (carlog.info if delay is not None else carlog.warning)(
            {"event": "mazdaAngleEpsFirmware", "build": slow["build"], "cal_id": slow["cal_id"], "cal": FIRMWARES[self.firmware],
             "steer_actuator_delay": delay, "loop_delay": FIRMWARE_LOOP_DELAYS.get(self.firmware), "plan_lead": self.plan_lead,
             "car_params_delay": STEER_ACTUATOR_DELAY})
      elif slow["page"] == Page.SPEED:
        self.speed, self.speed_ns, self.speed_new = slow, t, True
      elif "seeds" in slow:
        # SEEDS: page TBAR, or page LAW on revision 2.8 (decode_slow). Each seed is one engage after a stop that the EPS let
        # through early (N ticks instead of stock's 750): logged
        if self.seeds is not None and slow["seeds"] != self.seeds:
          carlog.info({"event": "mazdaAngleEpsSeed", "seeds": slow["seeds"], "was": self.seeds})
        self.seeds = slow["seeds"]

  def update(self, sas_deg: float, torque: float = 0., now_ns: int | None = None, speed_kph: float | None = None,
             wheel_speed_kph: float | None = None) -> None:
    """Once per carState frame, after the frame's 0x6B2 / 0x6B3 / 0x082 were added. sas_deg: 0x082 as parsed,
    torque: 0x240 counts, now_ns: the newest CAN batch time of this frame, speed_kph: ENGINE_DATA (the panda's
    speed source) for the comparison with the EPS's own, wheel_speed_kph: the mean of the four wheel speeds (the older
    pairs' check, angle_legacy; the panda keeps its own)."""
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
    """The steering delay of the firmware the EPS reports (FIRMWARE_STEER_DELAYS by its IDENT page's BUILD and CAL_ID), or
    None: before an IDENT page with a pair in FIRMWARES, after anything that refuses DRIVE for good, or for a listed pair the
    table has no number for. None leaves CarParams' STEER_ACTUATOR_DELAY, the longest, in force."""
    if self.firmware is None or self.permanent_fault:
      return None
    return (FIRMWARE_STEER_DELAYS if self.plan_lead else FIRMWARE_LOOP_DELAYS).get(self.firmware)

  @property
  def eps_owns_override(self) -> bool:
    """The EPS's own law handles the driver's torque and reports it on pages LAW and MOTOR (EPS_OVERRIDE_FIRMWARES)."""
    return self.firmware in EPS_OVERRIDE_FIRMWARES

  @property
  def thin(self) -> bool:
    """The EPS checks itself (THIN_FIRMWARES): the standard angle-car path. False until an IDENT page names the pair."""
    return self.firmware in THIN_FIRMWARES

  @property
  def eps_ready(self) -> bool:
    """The EPS's side, what the panda also checks: a fresh 0x6B2 with ARMED, REF_LATCHED and no FAULT, the
    right build. (THETA against 0x082 is the EPS's own ANGLE_MISMATCH, reason 9, latched.)"""
    return (self.fresh and self.fast["armed"] and self.fast["ref_latched"] and not self.fast["fault"] and self.build_ok
            and not self.build_bad and not self.cal_bad and not self.protocol_bad and not self.cal_invalid
            and not self.track_fault_stuck)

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
    run), or its telemetry timed out."""
    if self.fault_held:
      return Cause.EPS_FAULT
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
  def ready_pending(self) -> bool:
    """Nothing is wrong, DRIVE only waits on something that takes a while (the older pairs' reference check estimate): the
    unavailable alert waits longer. Never on this path."""
    return False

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

  @property
  def auth_clipped(self) -> bool:
    """AUTH_CLIP held for AUTH_CLIP_FRAMES 0x6B3: the EPS's authority table is limiting the steering (telemetry)."""
    return self.auth_clip_frames >= AUTH_CLIP_FRAMES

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
    if self.bad_build is not None and not BUILD_IDS[0] <= self.bad_build <= BUILD_IDS[-1]:
      # the EPS's software and this side's are from different revisions: which one to update
      return Cause.BUILD_OLD if self.bad_build < BUILD_IDS[0] else Cause.BUILD_NEW
    if self.protocol_bad:
      return Cause.PROTOCOL
    if self.build_bad or not self.build_ok:
      return Cause.BUILD
    if self.cal_bad:
      return Cause.CAL_UNKNOWN
    if self.cal_invalid:
      return Cause.CAL_INVALID
    if self.track_fault_stuck:
      return Cause.EPS_FAULT
    if self.eps_event is not None:
      return self.eps_event
    if not self.fresh:
      return Cause.NO_TELEMETRY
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
    override, the camera's fields) and the angle loop is held off by stock's own gates."""
    if self.fast is None or self.fast_ns is None or self.now_ns - self.fast_ns > FB_HOST_MAX_AGE_S * 1e9:
      return False
    return self.fast["reason"] == Reason.STOCK_INHIBIT

  @property
  def permanent_fault(self) -> bool:
    """Nothing this ignition can fix: a build or layout this code does not speak, a reason-12 frame that breaks the
    counter rule, a calibration not on the list, a calibration the EPS refuses (CAL_INVALID), or a TRACK_FAULT the EPS
    holds until power-off (track_fault_stuck)."""
    return self.build_bad or self.protocol_bad or self.cal_bad or self.cal_invalid or self.track_fault_stuck


# ---- a hand on the wheel, sustained (HandsOn) ----
# carState.steeringPressed is the torque path's fast rule (15 counts, 5 frames), right for a lane-change nudge. This slower
# state (over HANDS_ON for HANDS_ON_S in a row, until under HANDS_OFF for HANDS_OFF_S in a row) is what holds carstate's
# stock-gate alert timers, on every pair, and what stops the older pairs' monitors counting (angle_legacy): 60 ms blips of
# 16 counts every 0.95 s (a light hand, the wheel's own inertia in a fault) would otherwise keep restarting them. Hands-off
# torque runs over 15 counts last 40 ms (values.py), so a fault cannot hold it; a driver steering for half a second does.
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

  def max_angle(self, v_ego_raw: float) -> float:
    return min(get_max_angle_vm(max(v_ego_raw, 1.), self.VM, AngleLimits), AngleLimits.ANGLE_LIMITS.STEER_ANGLE_MAX)

  def update(self, lat_active: bool, desired_deg: float, wheel_deg: float, v_ego_raw: float, fb: AngleFeedback,
             drive_rejected: bool) -> tuple[int, int]:
    """(mode, target in 0.1 deg) for this frame. wheel_deg is 0x082 as the panda measures it, openpilot's measured angle;
    desired_deg, the plan, is in the same frame."""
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
      keep = lat_active and fb.steerable and not drive_rejected and not clamped and fb.eps_event is None
      self.steering_seen = self.steering_seen or fb.reason in DRIVE_REASONS
      if self.steering_seen:
        fb.accept_used = False      # the EPS steered: a later refusal in this run is a first one again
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
          fb.accept_latched = True   # steerFaultTemporary until a new run starts
        if clamped:
          self.clamp_block_ns = fb.now_ns
        self.cause = (Cause.PANDA_REFUSED if drive_rejected else Cause.TARGET_CLAMP if clamped else
                      Cause.NOT_RUNNING if self.not_running else fb.cause)
    elif (lat_active and fb.ready and fb.reason == Reason.NO_REQUEST and self.standby_frames >= STANDBY_HOLD_FRAMES
          and not drive_rejected and not clamp_hold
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
      # on the 0.1 deg grid the panda sees, so the next step is measured from what went out (the panda's 2.5 deg
      # cap is exact: a float step of 2.5 must never round to 26 counts)
      target = int(np.clip(round(angle * DEG_TO_CAN), -PANDA_MAX_ANGLE, PANDA_MAX_ANGLE))
      self.apply_angle_last = self.output_deg = target / DEG_TO_CAN
      self.drive_frames += 1
      return MODE_DRIVE, target

    # STANDBY: the wheel angle, which the EPS takes as its last accepted target and the panda requires.
    # ARMED in a fresh 0x6B2 (part of fb.ready) is the EPS's own word that it took a STANDBY. The hold
    # is an extra on top of it, not a replacement: it counts only frames the EPS is taking (lateral
    # active, so the panda passes them), reporting ready and NO_REQUEST, and starts over on any other.
    taking = lat_active and not drive_rejected and fb.ready and fb.reason == Reason.NO_REQUEST and not fb.restarted
    self.standby_frames = min(self.standby_frames + 1, 255) if taking else 0
    # REASON 15 that outlives the STANDBY sent after it: the EPS holds the fault until power-off (TRACK_FAULT_STANDBY_S)
    if fb.thin and fb.stream_expected and fb.fresh and fb.reason == Reason.TRACK_FAULT:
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