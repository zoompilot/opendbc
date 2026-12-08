"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

In-EPS angle steering for the KSD5 EPS, wire protocol M1 with telemetry layout 4
(zoompilot-research eps_angle/spec25/protocol_m1.md, revision 2.5; eps_angle/spec26, revision 2.6.1, the same wire).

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
  and a 0x6B3 IDENT page shows a BUILD and a CAL_ID on this side's lists (every 0x6B3: LAYOUT 4).
  STANDBY_HOLD_FRAMES of that, answered with NO_REQUEST, are kept as an extra on top of ARMED.
- openpilot's own check of the EPS's latched reference (RefCheck): THETA (0x6B2) against 0x082. No DRIVE
  until a still-wheel estimate of the latched offset exists and is small, and none while |THETA - 0x082 -
  offset| stays above a rate-dependent bound; both clear by themselves.
- openpilot's measured angle (carState steeringAngleDeg) is 0x082, as on the torque path; a DRIVE target is the
  plan plus that offset, THETA's frame, the one the EPS closes its loop in, so a latched offset is not a standing
  target error and openpilot's frame does not move with each run's reference. The panda gets 0x082 in STANDBY,
  and the first DRIVE target is the last STANDBY target.
- DRIVE (mode 2) with the planned angle while that holds. Back to STANDBY as soon as it stops holding,
  when the EPS has not reported STEERING within ENGAGE_GRACE_FRAMES of DRIVE, or when the panda refused
  a DRIVE frame. Never a torque frame: an angle EPS gets zero torque from this side, whatever happens.

Every angle on the wire has the sign of 0x082 STEER_ANGLE (openpilot steeringAngleDeg); a DRIVE target's zero is THETA's.
"""
from collections import deque
from enum import IntEnum

import numpy as np

from opendbc.car import DT_CTRL, structs
from opendbc.car.carlog import carlog
from opendbc.car.lateral import AngleSteeringLimitsVM, get_max_angle_delta_vm, get_max_angle_vm, rate_limit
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
# The EPS builds this code speaks to, 0x6B3 page IDENT, oldest first and without gaps (mazda.h MAZDA_ANGLE_BUILDS, the
# same list, checked by test): 0x0A revision 2.5.3, 0x0B revision 2.5.4 and 0x0C revision 2.6.1. 2.5.4 changed one
# thing, a busy 0x6B2 hands its counter back (spec25 ERRATA J1): no wire, layout, calibration format or CAL_ID change.
# Its counters are only ever more continuous than 0x0A's, which this side already reads (one missed frame keeps a
# sequence), and freshness stays judged by arrival age, so both builds run under the same rules. 0x0C changes the EPS's
# loop law (spec26 ERRATA K1, the R8 law, and L1, the kv target-rate feed-forward) and its calibration format (v8): no
# wire or layout change, the same reasons, counters and pages, and every telemetry field keeps its meaning (I_TERM and
# D_PRE now come from the R8 law, D_PRE with the kv term in it; this side only logs them). BUILD 0x0C was first given to
# revision 2.6.0 (calibration v7), which never left the bench; a 2.6.1 EPS refuses a v7 block and a 2.5.x EPS a v8
# block (REASON 10 CAL_INVALID, its own check), so a listed CAL_ID only arrives from the build its block was made for.
# Any other build is refused for good (Cause.BUILD_OLD below the first, BUILD_NEW above the last). A new build is a new
# entry here and there, in the same change.
BUILD_IDS = (0x0A, 0x0B, 0x0C)
LAYOUT_VERSION = 4        # telemetry layout, every 0x6B3 byte 0 [7:4]
CTR_RESTART = 0           # both counters: the first frame of a run, never inside one
# The calibrations DRIVE is allowed with, by CAL_ID (0x6B3 page IDENT: the CRC-16/CCITT-FALSE of the calibration block,
# spec consts.cal_id_of). Two images with the same BUILD and CAL_ID have the same code and calibration (protocol_m1.md
# section 5), so this list is what pins the tune openpilot steers with (review F12). An EPS reporting any other CAL_ID
# never gets DRIVE (steerFaultPermanent, Cause.CAL_UNKNOWN), and neither does the panda (mazda.h MAZDA_ANGLE_CAL_IDS,
# the same list, checked by test). A new calibration is a new entry here and there, in the same change.
# Revision 2.5 (spec25 cal_sources.py, calibration v6, BUILD 0x0A and 0x0B; test_mazda_angle.py recomputes them from
# the spec when it is beside this repo): cal_fd_r5 and cal_target_r5, owner-confirmed (confirmed_cals.py, DECISIONS.md
# 2026-12-07), both seed_n 125. Every CAL_ID changed with layout v6, so no 2.4 block is on the list. FB0 (0x5636) was
# dropped by the owner on 2026-12-08 and is refused again.
# Revision 2.6.1 (spec26 cal_sources.py, calibration v8, BUILD 0x0C only): cal_target_r8k (r8g + kv 12 sat 300,
# w_ref_max 300 deg/s, eps_angle/control/kv_merge), listed ahead of the spec: it is owner-pending there, so the for-car
# test fails until the owner's confirmation is recorded. Only the one calibration that may be flashed is listed; r8g
# (0xFC18), r8kx (0x5DEF) and R8f in either format (0xF697 v7, 0xCCB1 v8) stay refused. Adding one is three entries in
# the same change: here, in mazda.h MAZDA_ANGLE_CAL_IDS, and its steering delay in FIRMWARE_STEER_DELAYS below.
# The list says which blocks this code accepts, not that any image is ready (the builder's proof stamp is still needed).
CAL_IDS = {
  0x5F86: "cal_fd_r5",
  0xF272: "cal_target_r5",
  0xA07B: "cal_target_r8k",
}


class Page(IntEnum):
  """0x6B3 byte 1 [7:5]: which payload bytes 4-6 carry. A run starts with IDENT."""
  IDENT = 0               # BUILD, CAL_ID
  LAW = 1                 # AUTH, LAW_LATCHED / LAW_GL, DRIVER
  LOOP = 2                # I_TERM, D_PRE
  MOTOR = 3               # MOTOR (0xFFF850DE), SHAPER_CLAMP (layout 4)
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


# Reasons under which a DRIVE stream is working as intended
DRIVE_REASONS = (Reason.STEERING, Reason.AUTHORITY_ZERO)


class Cause(IntEnum):
  """Why DRIVE is not available, for logs and a user-facing alert (AngleFeedback.cause, AngleSender.cause)."""
  NONE = 0
  NO_TELEMETRY = 1        # no fresh 0x6B2 (stock mode, a call gap, a new run, lost frames)
  BUILD = 2               # no IDENT page yet, or a build / layout this code does not speak
  EPS_FAULT = 3           # FAULT, or ARMED 0 / a gross THETA vs 0x082 mismatch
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
  CAL_UNKNOWN = 15        # an IDENT page with a CAL_ID not in CAL_IDS: never DRIVE (permanent)
  TRACKING = 16           # this side's tracking monitor tripped: STANDBY, no DRIVE for TRACK_BLOCK_S (temporary)
  BUILD_OLD = 17          # an IDENT page with a BUILD older than BUILD_IDS: the EPS needs this side's firmware
  BUILD_NEW = 18          # an IDENT page with a BUILD newer than BUILD_IDS: this side needs the EPS's software
  CAL_INVALID = 19        # any reason-10 frame (R3): the EPS refuses its own calibration block, never clears (permanent)
  PROTOCOL = 20           # a reason-12 0x6B2 with a counter other than 0 or ARMED 1: not revision 2.5's EPS (permanent)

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
# cannot tell r5 from r8k. FIRMWARE_STEER_DELAYS holds each firmware's number by the (BUILD, CAL_ID) its IDENT page
# reports, AngleFeedback.steer_actuator_delay reads it once an IDENT page both lists accept has arrived (before DRIVE
# can start), carStateSP carries it, and lagd starts from it in place of CarParams' (openpilot sunnypilot/livedelay). The
# CarParams value is the longest of them, so until the firmware is known, and on any openpilot side that does not read
# the field, the delay is the long one: the plan is taken further ahead than a faster firmware needs, which steers a
# little early, never later than the plan [inferred: a delay assumed short of the real one is the phase lag that makes
# the model's closed loop weave].
# - r5 (BUILD 0x0A / 0x0B): 0.33, measured as above.
# - r8k (BUILD 0x0C, spec 2.6.1) [simulated, eps_angle control/receiver_261 delay_r8k.py: target to THETA, lagd's NCC
#   form]: 0.075-0.12 s at 90-130 km/h (r8_merge's 0.10 for R8f holds there: kv is 0 from 60 km/h), 0.27 s at 70 km/h,
#   0.30-0.36 s at 35-50 km/h on the logged 70 km/h target, 0.18 s on town lane keeping and 0.08 s on town curves (the
#   measured large-angle plant). The same harness puts r5 at 0.48-0.50 s at 90-108 km/h against 0.33 measured, so it
#   reads long by about a third. lagd measures only above 80 km/h (its MIN_VEGO), where its NCC may clear 0.95 on r8k
#   (0.997 simulated); below, the fixed number is all there is. 0.20 is the middle of 0.12-0.27, the range below 80 km/h
#   with and without that correction, kept on the long side; uncertainty about +-0.08 s there, and about 0.1 s too long
#   on the highway until lagd learns. An on-car measurement replaces it.
STEER_ACTUATOR_DELAY = 0.33
FIRMWARE_STEER_DELAYS = {
  (0x0A, 0x5F86): 0.33,   # cal_fd_r5
  (0x0A, 0xF272): 0.33,   # cal_target_r5
  (0x0B, 0x5F86): 0.33,
  (0x0B, 0xF272): 0.33,
  (0x0C, 0xA07B): 0.20,   # cal_target_r8k
}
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
MISMATCH_FRAMES = 10        # the gross THETA vs 0x082 check must fail this long (Honda's 100 ms)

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
SPEED_PAGE_MAX_AGE_S = 0.25     # two SPEED pages may be lost; older than that, the speed counts as unknown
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

# ---- openpilot's reference check: d = THETA - 0x082 (RefCheck) ----
# Sources: zoompilot-research eps_angle/angle_tol/REPORT.md sections 4 and 5 (owner's car, 454 routes, 82.7 h
# after the latch, dev 62.0 h and held out 20.7 h) and control/rev2/REPORT.md section 6.
# Each 0x6B2 is paired with the mean of the two 0x082 frames around it in arrival order (continuous 0x082
# counter): the 0x082 period is 15 ms, so the residual skew is about +-7.5 ms plus the sensor's bus lag
# (fitted 0-14 ms), within the firmware-timing variants v2 / v3 the tables were made with.
# (a) the latched offset x: the median of d over REF_OFFSET_SAMPLES pairs (here the middle-ten mean, below) taken on quiet ticks, the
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
# The estimate is the mean of the middle REF_OFFSET_MID of those pairs (sorted), not their median. There is lash between
# THETA and 0x082 (review item E, routes 00000156 / 00000157): quiet d after rightward motion sits 0.23-0.26 deg above d
# after leftward motion (medians +0.19 / -0.04 and -0.38 / -0.64 deg), so the pairs are bimodal by the wheel's last
# direction and a median jumps across the gap whenever the mix passes half: up to 0.34 deg in one update on 00000157.
# The middle-ten mean moves at most gap / REF_OFFSET_MID per pair (largest per-update change on both routes 0.10 deg,
# lash_check.py), still ignores up to 20 pairs on one side, and reaches a new reference about as fast as the median
# (within REF_MEAS_SETTLED_DEG of a 1 deg step after 28 new pairs instead of 26). With both directions in the window it
# sits between the two lash positions in proportion to the mix.
REF_OFFSET_MID = 10
# A new run of the same reference does not wait for REF_OFFSET_SAMPLES quiet pairs again: the estimate the last
# run had is taken back once REF_RUN_SAMPLES pairs in a row, quiet or not, sit within REF_RUN_T0_DEG of it plus
# the same rate and torque terms as the consistency check. A pair outside drops it and the full estimate runs
# as before. Only an estimate within REF_RUN_OFFSET_MAX_DEG is carried, so what is accepted stays inside
# REF_OFFSET_MAX_DEG, and the estimate goes on following the latest quiet pairs. Route 00000157: the EPS sends
# nothing for about 1.5 s around the pull-away after a stop and starts a new run; with the driver's hands on
# the wheel only 38 of 50 quiet pairs came in 5 s and steering showed as unavailable.
REF_RUN_T0_DEG = 0.5
REF_RUN_SAMPLES = 8
REF_OFFSET_MAX_DEG = 1.5    # |offset| above this: no DRIVE (not latching: the estimate follows the latest pairs)
REF_RUN_OFFSET_MAX_DEG = REF_OFFSET_MAX_DEG - REF_RUN_T0_DEG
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
# (a') the offset the sender adds to the plan for THETA's frame (meas_offset): the estimate (clipped to the gate),
# moved toward a new estimate at most REF_MEAS_SLEW_DEG_S and held when there is none (no telemetry, a new run),
# so a DRIVE target never steps with it. DRIVE waits until it is within REF_MEAS_SETTLED_DEG of the estimate.
# openpilot's measured angle is plain 0x082 (review 2026-12-08, openpilot finding 4: with the offset added there the
# frame paramsd learns on stepped with every EPS run).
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
  # (MAX_ANGLE_RATE is per frame; the panda checks the same 2.5 deg, MAZDA_ANGLE_RATE_MAX)
  STEER_STEP = 1
  ANGLE_LIMITS = AngleSteeringLimitsVM(PANDA_MAX_ANGLE / DEG_TO_CAN, MAX_ANGLE_RATE=MAX_ANGLE_RATE_DEG_S * DT_CTRL * STEER_STEP)


_CLAMP_VM: VehicleModel | None = None


def eps_clamp_vm(floor_ms: float) -> float:
  """The panda's lateral-accel angle limit (deg) at panda speed floor_ms, i.e. with its own 1 m/s fudge."""
  global _CLAMP_VM
  if _CLAMP_VM is None:
    _CLAMP_VM = VehicleModel(get_safety_CP())
  return get_max_angle_vm(max(floor_ms - 1., 1.), _CLAMP_VM, AngleLimits)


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


def decode_slow(dat: bytes | bytearray) -> dict:
  """0x6B3, layout 4 (protocol_m1.md 3.2): the flags and the slot in every frame, then the page payload.
  Raw units: slot and MOTOR native EPS sign, I_TERM / D_PRE output units, TBAR and DRIVER 0x082 sign."""
  page = dat[1] >> 5
  d = {"layout": dat[0] >> 4, "counter": dat[0] & 0xF, "page": page,
       "tgt_clamp": bool(dat[1] & 0x10), "auth_clip": bool(dat[1] & 0x8), "stock_clip": bool(dat[1] & 0x4),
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
    d.update(motor=int.from_bytes(dat[4:6], "big", signed=True), shaper_clamp=bool(dat[6] & 0x1))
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

  - offset: the mean of the middle REF_OFFSET_MID of the last REF_OFFSET_SAMPLES quiet pairs, None until there are that
    many. DRIVE needs it known and within REF_OFFSET_MAX_DEG. Not latching: it follows the latest quiet
    pairs. Started over on every new reference, and on a new telemetry run unless the run's first pairs
    agree with the last estimate (REF_RUN_*).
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
    self.carry: float | None = None   # the last run's estimate, while the new run's first pairs are checked against it
    self.carry_n = 0
    self.carried = 0                  # for logs

  def reset(self, keep_trip: bool) -> None:
    """A new run (keep_trip): the offset is estimated again; a trip stays, still judged against the offset
    frozen at the trip (the reference is the same one, and a new estimate could be taken under the fault).
    A new reference: everything goes."""
    off = self.offset if self.carry is None else self.carry
    self.carry = off if keep_trip and not self.tripped and off is not None and abs(off) <= REF_RUN_OFFSET_MAX_DEG else None
    self.carry_n = 0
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
    if self.carry is not None:
      if abs(d - self.carry) <= REF_RUN_T0_DEG + REF_DYN_KW_S * abs(rate) + REF_DYN_KT_DEG * abs(torque):
        self.carry_n += 1
        if self.carry_n >= REF_RUN_SAMPLES:
          # the same reference: the old estimate stands in for the quiet pairs this run has not had yet
          quiet = list(self.window)
          self.window.extend([self.carry] * (REF_OFFSET_SAMPLES - len(quiet)) + quiet)
          self.carry = None
          self.carried += 1
      else:
        self.carry = None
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
    if len(self.window) != REF_OFFSET_SAMPLES:
      return None
    lo = (REF_OFFSET_SAMPLES - REF_OFFSET_MID) // 2
    return sum(sorted(self.window)[lo:lo + REF_OFFSET_MID]) / REF_OFFSET_MID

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
  The interface also feeds 0x082 in arrival order, for RefCheck's pairing, and the host time of each CAN
  batch (t_ns): the age of the latest fresh 0x6B2 is judged on that clock (FB_HOST_MAX_AGE_S). Bursts and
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
    self.restart_this_frame = False
    self.restarted = False            # a counter 0 arrived in the last carState frame
    self.now_ns = 0                   # newest CAN batch time seen
    self.fast_ns: int | None = None   # batch time of the latest good 0x6B2
    self.last_update_ns: int | None = None
    self.meas_offset = 0.             # deg the sender adds to the plan for THETA's frame (THETA - 0x082, slewed)
    self.seen = False                 # any good 0x6B2 this ignition
    self.restarts = 0                 # runs started (counter 0), for logs and the sender's quick resume
    self.ref_losses = 0               # 0x6B2 frames with REF_LATCHED 0: the reference the EPS steers in was dropped
    self.build_ok = False             # an IDENT page with a BUILD in BUILD_IDS
    self.build_bad = False            # a good 0x6B3 this code does not speak: sticky
    self.bad_build: int | None = None # the BUILD of the first IDENT page with another BUILD (same LAYOUT)
    self.cal_bad = False              # an IDENT page with a CAL_ID not in CAL_IDS: sticky
    self.firmware: tuple[int, int] | None = None  # (BUILD, CAL_ID) of the latest IDENT page both lists accept
    self.cal_invalid = False          # any 0x6B2 with reason CAL_INVALID (R3): sticky (the EPS never clears it)
    self.protocol_bad = False         # a reason-12 0x6B2 with counter not 0 or ARMED 1: sticky
    self.call_gaps = 0                # 0x6B2 with reason CALL_GAP / STATE_FAULT this ignition, for logs
    self.state_faults = 0
    self.mismatch_frames = 0
    self.bad_frames = 0               # checksum or length failures, for logs
    self.ref = RefCheck()
    self.sas: float | None = None     # last good 0x082 and its counter
    self.sas_ctr: int | None = None
    self.pending: list[tuple[float, float]] = []   # (THETA, RATE) of latched 0x6B2 since that 0x082
    self.pairs: list[tuple[float, float, float]] = []  # (d, RATE, 0x082) not yet given to RefCheck
    self.speed: dict | None = None    # latest SPEED page of this run
    self.speed_ns: int | None = None
    self.speed_new = False            # a SPEED page arrived since the last update
    self.speed_mismatch = False       # |SPD_USED - ENGINE_DATA| beyond SPEED_MISMATCH_KPH, with hysteresis
    self.tgt_clamp_frames = 0         # 0x6B3 in a row with TGT_CLAMP
    self.seeds: int | None = None     # page TBAR's SEEDS (revision 2.5): the engage-seed routine's writes, low byte, for logs
    self.auth_clip_frames = 0         # 0x6B3 in a row with AUTH_CLIP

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
        # resumed after a call gap or a stock period: a new run, nothing before it counts. Since revision 2.2 a
        # run starts on two counter-0 frames and each restarts again (protocol_m1.md 3), so one lost or refused
        # frame cannot make the new run's 1 look continuous; the first fresh frame is the counter-1 one.
        self.streak = 1
        self.skipped = False
        self.restart_this_frame = True
        self.restarts += self.counter != CTR_RESTART   # runs, for logs: the second zero is the same run
        self.mismatch_frames = 0
        self.speed = self.speed_ns = None
        self.speed_mismatch = False
        self.tgt_clamp_frames = 0
        self.auth_clip_frames = 0
        # a new run may carry a reference latched while no telemetry was sent: estimate it again, or take the
        # last estimate back once the run's pairs agree with it (REF_RUN_*). Not after a call gap: the EPS's own
        # state was not kept up through it
        self.ref.reset(keep_trip=True)
        if fast["reason"] == Reason.CALL_GAP:
          self.ref.carry = None
        self.pairs.clear()
        self.pending.clear()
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
      if fast["ref_latched"]:
        self.pending.append((fast["theta_deg"], fast["rate_deg_s"]))
      else:
        # no reference (yet, or the EPS dropped it on ANGLE_MISMATCH): whatever was learnt about the old one goes
        self.ref_losses += 1
        self.ref.reset(keep_trip=False)
        self.pairs.clear()
        self.pending.clear()
    elif addr == FB_SLOW_ADDR:
      slow = decode_slow(dat)
      self.slow = slow
      self.pages[slow["page"]] = slow
      self.tgt_clamp_frames = min(self.tgt_clamp_frames + 1, 255) if slow["tgt_clamp"] else 0
      self.auth_clip_frames = min(self.auth_clip_frames + 1, 255) if slow["auth_clip"] else 0
      if not slow_frame_ok(slow):
        self.build_bad = True
        if slow["page"] == Page.IDENT and slow["layout"] == LAYOUT_VERSION and self.bad_build is None:
          self.bad_build = slow["build"]   # the first one, for the alert: older or newer than this side
      elif slow["page"] == Page.IDENT:
        self.build_ok = True
        if slow["cal_id"] not in CAL_IDS:
          self.cal_bad = True
        elif (slow["build"], slow["cal_id"]) != self.firmware:
          # the firmware the steering delay is chosen for (steer_actuator_delay), logged once per change
          self.firmware = (slow["build"], slow["cal_id"])
          delay = FIRMWARE_STEER_DELAYS.get(self.firmware)
          (carlog.info if delay is not None else carlog.warning)(
            {"event": "mazdaAngleEpsFirmware", "build": slow["build"], "cal_id": slow["cal_id"], "cal": CAL_IDS[slow["cal_id"]],
             "steer_actuator_delay": delay, "car_params_delay": STEER_ACTUATOR_DELAY})
      elif slow["page"] == Page.SPEED:
        self.speed, self.speed_ns, self.speed_new = slow, t, True
      elif slow["page"] == Page.TBAR:
        # each seed is one engage after a stop that the EPS let through early (N ticks instead of stock's 750): logged
        if self.seeds is not None and slow["seeds"] != self.seeds:
          carlog.info({"event": "mazdaAngleEpsSeed", "seeds": slow["seeds"], "was": self.seeds})
        self.seeds = slow["seeds"]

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

  def update(self, sas_deg: float, torque: float = 0., now_ns: int | None = None, speed_kph: float | None = None) -> None:
    """Once per carState frame, after the frame's 0x6B2 / 0x6B3 / 0x082 were added. sas_deg: 0x082 as parsed,
    torque: 0x240 counts, now_ns: the newest CAN batch time of this frame, speed_kph: ENGINE_DATA (the panda's
    speed source) for the comparison with the EPS's own."""
    if now_ns is not None:
      self.now_ns = max(self.now_ns, now_ns)
    if self.speed_new and self.speed is not None and speed_kph is not None:
      diff = abs(self.speed["speed_used_kph"] - speed_kph)
      if diff > SPEED_MISMATCH_KPH:
        self.speed_mismatch = True
      elif diff <= SPEED_MATCH_KPH:
        self.speed_mismatch = False
    self.speed_new = False
    for d, rate, sas in self.pairs:
      self.ref.add(d, rate, sas, torque)
    self.pairs.clear()
    # the sender's offset to THETA's frame: the estimate, slewed, held without one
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
  def steer_actuator_delay(self) -> float | None:
    """The steering delay of the firmware the EPS reports (FIRMWARE_STEER_DELAYS by its IDENT page's BUILD and CAL_ID), or
    None: before an IDENT page both lists accept, after anything that refuses DRIVE for good, or for a listed pair the
    table has no number for. None leaves CarParams' STEER_ACTUATOR_DELAY, the longest, in force."""
    if self.firmware is None or self.permanent_fault:
      return None
    return FIRMWARE_STEER_DELAYS.get(self.firmware)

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
            and not self.build_bad and not self.cal_bad and not self.protocol_bad and not self.cal_invalid and not self.mismatch)

  @property
  def steerable(self) -> bool:
    """DRIVE may go on: eps_ready, openpilot's reference check passed (an estimate within REF_OFFSET_MAX_DEG, not
    tripped), and the EPS's speed is known, trusted and agrees with ours. Not meas_settled: once in DRIVE a moving
    estimate is followed by meas_offset's slew (REF_MEAS_SLEW_DEG_S), which is what the slew is for; route 00000157 lost
    DRIVE at 26-29 m/s each time the estimate moved more than REF_MEAS_SETTLED_DEG in one update."""
    return self.eps_ready and self.ref.ok and self.speed_ok

  @property
  def ready(self) -> bool:
    """DRIVE may start: steerable, and the sender's offset to THETA's frame is settled on the estimate (meas_offset)."""
    return self.steerable and self.meas_settled

  @property
  def speed_known(self) -> bool:
    return self.speed is not None and self.speed_ns is not None and self.now_ns - self.speed_ns <= SPEED_PAGE_MAX_AGE_S * 1e9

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
    if self.bad_build is not None:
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
    if self.eps_event is not None:
      return self.eps_event
    if not self.fresh:
      return Cause.NO_TELEMETRY
    if self.fast["fault"] or self.mismatch:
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
    if self.ref_blocked:
      return Cause.REF_CHECK
    if not (self.ref.ok and self.meas_settled):
      return Cause.REF_PENDING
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
    counter rule, a calibration not on the list, or a calibration the EPS refuses (CAL_INVALID)."""
    return self.build_bad or self.protocol_bad or self.cal_bad or self.cal_invalid


# ---- the host tracking monitor (rev24 item 7a: rev22_checks/rev24 mon24.py on the tuned loop's simulated tracking) ----
# While the EPS reports STEERING and the driver is not on the wheel, from TRACK_HOLDOFF_S after DRIVE starts: frames in
# a row with |target - THETA| > TRACK_A + TRACK_B |target| while the EPS's output (0x241 LKAS_EFFECTIVE) is not pushing
# toward the error (|u| < TRACK_U, or u the other way). TRACK_TRIP_S of them: STANDBY, no DRIVE for TRACK_BLOCK_S.
# The error bound alone does not work: the tuned loop runs 6-16 deg short of the plan for 6-16 s in a 30 deg turn at
# 8 m/s while pushing (a dev window, every family member, 599-1634 frames in a row over any a <= 8, b <= 0.2); the
# output that is not pushing separates that from a stuck one. Nominal max run 11 / 21 frames (dev, cal_first_drive /
# cal_fd_v3) against the 150 to trip; an output stuck at zero is caught once the plan leaves the bound (13-15 % of
# injected faults, median 4.5-6.6 s; 82-87 % never left it), an output stuck the other way in 1.9-2.1 s. Wrong
# direction alone: |error| > TRACK_WRONG_A with u the other way, TRACK_WRONG_S in a row (nominal max run 0 at 8 deg;
# 244 at 2 deg on cal_fd_v3), catches the stuck-the-other-way output in 1.2 s. u's sign against the angle's,
# TRACK_U_SIGN, is +1 [read, owner's logs, rev25 track_sign25.py on 120 torque-path segments]: LKAS_EFFECTIVE has the sign
# of openpilot's actuatorsOutput.torque (positive steers toward positive 0x082) on 98.7 % of 100172 frames, and hands
# off the wheel accelerates the way it points (regression with angle, aligning and rate terms: +0.13 deg/s^2 per count,
# t = +101 over 373159 frames; positive below and above 10 m/s). In angle mode 0x241 is stock's scaling of the delivered
# output, which then carries the cave's torque (spec 2.5, 2.7), so the sign carries over [read in the spec].
# Engage fade (rev24 item 7b, fade24.py on rev4's loop): for ENGAGE_FADE_S after DRIVE starts the plan is blended in
# from the wheel at engage with a smoothstep, under the same limits after it. Steps of 2-10 deg at 10-30 m/s, both
# calibrations: peak lateral jerk of the bicycle model 0.02-2.12 -> 0.02-1.17 m/s^3, peak wheel acceleration
# 8-327 -> 4-79 deg/s^2, 90 % of the settled angle 0.2-0.7 s later, no overshoot either way [simulated].
ENGAGE_FADE_S = 1.25
# Quick resume (review finding 3): DRIVE dropped for a moment (a telemetry break the one-skip rule does not cover, a
# panda refusal, the reference estimate's settle check, a late SPEED page) and back within RESUME_WINDOW_S of the last
# DRIVE frame, in the same telemetry run with the same reference. The re-entry still goes through STANDBY and its hold,
# and its first DRIVE target is still the last STANDBY target (the wheel): panda requires the first DRIVE within one
# frame's jerk step of the last STANDBY (desired_angle_last after the inactive check), the spec (2.4, F1) STANDBY before
# DRIVE, and the EPS's budget starts from the STANDBY target. The last DRIVE target is usually further from the wheel
# than that step (the loop's tracking error), so resuming at it would be refused. Only the fade is shortened instead,
# in proportion to the interruption: ENGAGE_FADE_S x gap / RESUME_WINDOW_S, the full fade at the window's edge. The
# rate, jerk, lateral-accel and clamp limits apply as on any frame; the tracking monitor's hold-offs are unchanged.
RESUME_WINDOW_S = 0.25


def smoothstep(x: float) -> float:
  x = min(max(x, 0.), 1.)
  return x * x * (3. - 2. * x)


# ---- the driver yield (DriverYield) ----
# The EPS's own driver law is the safety backstop: it cuts its output as the driver's torque rises and latches out at
# about 28 counts (AUTHORITY_ZERO), and the stock monitor under it leaves LKAS after 1.5 s at 30 counts (STOCK_INHIBIT).
# Below that the cave keeps closing its loop on the plan, so a driver turning the wheel away from it is pushed back:
# route 00000156 at 1196-1202 s (4 km/h, a deliberate parking turn), up to about 660 counts against 15-23 counts of hand.
# The feel of an override is this side's, as on the torque path (values.py STEER_OVERRIDE_BP, which scales the torque
# command the same way): as the driver's torque opposes the plan, the target is pulled toward the wheel, THETA, so the
# EPS has less and less error to push on, and none once the torque reaches the top of the band.
# - Opposing: the driver's torque (0x240 counts, carState steeringTorque, positive toward positive angles) against the
#   direction the plan pulls the wheel, sign(plan - THETA), judged only once that error is YIELD_ERR_MIN_DEG or more (a
#   smaller one has no direction worth yielding to: hands off at speed it is the loop's own tracking error).
# - share = interp(opposing, YIELD_BP, [0, 1]), the same band as the torque path: the stock exit is at 30 counts, so all of
#   it is given up below that, and 15 is where the angle path's steeringPressed starts counting (values.py ANGLE_PRESS_ON).
# - Instant attack, then the share is held YIELD_HOLD_S after the opposing torque last asked for it, and falls to zero over
#   YIELD_RELEASE_S (linear). The hold is what keeps it from chattering: the driver's torque falls as soon as the EPS stops
#   pushing, which would otherwise hand the plan back and start the push again (eps_angle control/op_override_2026-12-08).
#   It is dropped at once when the plan reaches or passes the wheel in the direction the driver was steering: there the
#   blend already equals the plan, so nothing steps (a lane-change nudge, a turn the plan catches up with).
# - target = plan + share x (THETA - plan), the plan in THETA's frame after the engage fade; then every limit as before.
#   At share 1 this is the AUTHORITY_ZERO target (THETA), which needs nothing new from the EPS or the panda.
YIELD_BP = (15., 27.)
YIELD_ERR_MIN_DEG = 1.0
YIELD_HOLD_S = 0.5
YIELD_RELEASE_S = 0.5


class DriverYield:
  """The share of the plan given up to a driver steering against it (0..1); see the constants above."""

  def __init__(self):
    self.reset()
    self.yields = 0                 # attacks from zero, for logs

  def reset(self) -> None:
    self.share = 0.
    self.direction = 0              # sign(plan - THETA) when it attacked: the way the plan was pulling
    self.held_ns = 0                # when the opposing torque last asked for the current share
    self.last_ns: int | None = None

  def update(self, now_ns: int, plan_err_deg: float, torque: float) -> float:
    """plan_err_deg: the plan less THETA (deg, THETA's frame); torque: 0x240 counts. Returns the share."""
    dt = 0. if self.last_ns is None else min(max((now_ns - self.last_ns) * 1e-9, 0.), 0.1)
    self.last_ns = now_ns
    if self.direction != 0 and plan_err_deg * self.direction <= 0.:
      # the plan is at or past the wheel in the driver's direction: no conflict left, and the blend is the plan already
      self.share, self.direction = 0., 0
    opposing = -torque * float(np.sign(plan_err_deg)) if abs(plan_err_deg) >= YIELD_ERR_MIN_DEG else 0.
    want = float(np.interp(opposing, YIELD_BP, [0., 1.]))
    if want > 0. and want >= self.share:
      if self.share == 0.:
        self.yields += 1
      self.share, self.held_ns = want, now_ns
      self.direction = 1 if plan_err_deg > 0. else -1
    elif now_ns - self.held_ns > YIELD_HOLD_S * 1e9:
      self.share = max(want, self.share - dt / YIELD_RELEASE_S)
    if self.share <= 0.:
      self.share, self.direction = 0., 0
    return self.share

  def target(self, plan_deg: float, theta_deg: float) -> float:
    return plan_deg + self.share * (theta_deg - plan_deg)


TRACK_A = 5.0
TRACK_B = 0.1
TRACK_U = 50
TRACK_TRIP_S = 1.5
TRACK_HOLDOFF_S = 1.0
TRACK_BLOCK_S = 1.0
TRACK_WRONG_A = 8.0
TRACK_WRONG_S = 0.5
TRACK_U_SIGN = 1


class TrackingMonitor:
  def __init__(self):
    self.frames = 0
    self.wrong_frames = 0

  def reset(self):
    self.frames = self.wrong_frames = 0

  def update(self, counting: bool, target_deg: float, theta_deg: float, lkas_effective: float) -> bool:
    """True when it trips. counting: DRIVE, STEERING, not pressed, past the hold-off."""
    if not counting:
      self.reset()
      return False
    err = target_deg - theta_deg
    u = TRACK_U_SIGN * lkas_effective
    against = u != 0 and (u > 0) != (err > 0)
    stuck = abs(err) > TRACK_A + TRACK_B * abs(target_deg) and (abs(u) < TRACK_U or against)
    wrong = abs(err) > TRACK_WRONG_A and against
    self.frames = self.frames + 1 if stuck else 0
    self.wrong_frames = self.wrong_frames + 1 if wrong else 0
    return self.frames >= round(TRACK_TRIP_S / DT_CTRL) or self.wrong_frames >= round(TRACK_WRONG_S / DT_CTRL)


class AngleSender:
  """STANDBY -> DRIVE -> STANDBY, and the angle on the wire. Limits: apply_steer_angle_limits_vm's (lateral accel, then
  jerk and rate, in that order here) with the panda's own vehicle model at ENGINE_DATA speed (the panda's speed source,
  which it reads 1 m/s lower)."""

  def __init__(self):
    self.VM = VehicleModel(get_safety_CP())
    self.drive = False
    self.standby_frames = 0
    self.drive_frames = 0
    self.apply_angle_last = 0.
    # the angle openpilot reports as sent (actuatorsOutput.steeringAngleDeg), in 0x082's frame as the plan and openpilot's
    # measured angle are: the DRIVE target on the wire less the offset estimate it carries; in STANDBY the wheel
    self.output_deg = 0.
    self.standby_target = 0         # 0.1 deg: the last STANDBY target sent, the EPS's and the panda's last angle
    self.drive_start_ns = 0
    self.not_running = False        # the last DRIVE ended because the EPS never reported STEERING
    self.clamp_block_ns: int | None = None   # a TGT_CLAMP drop: no DRIVE until TGT_CLAMP_HOLD_S after it
    self.resyncing = False          # the last DRIVE frame followed the wheel (AUTHORITY_ZERO)
    self.cause = Cause.NONE
    self.track = TrackingMonitor()
    self.track_block_ns: int | None = None   # a tracking trip: no DRIVE until TRACK_BLOCK_S after it
    self.track_trips = 0
    self.steering_since_ns: int | None = None  # the EPS has reported STEERING, hands off, since then
    self.fade_s = ENGAGE_FADE_S     # this DRIVE's engage fade: shorter on a quick resume
    # the last DRIVE frame: its time and the telemetry run and reference it was sent in (fb.restarts, fb.ref_losses)
    self.last_drive: tuple[int, int, int] | None = None
    self.resumes = 0                # quick resumes, for logs
    self.driver_yield = DriverYield()

  def max_angle(self, v_ego_raw: float) -> float:
    return min(get_max_angle_vm(max(v_ego_raw, 1.), self.VM, AngleLimits), AngleLimits.ANGLE_LIMITS.STEER_ANGLE_MAX)

  def update(self, lat_active: bool, desired_deg: float, wheel_deg: float, v_ego_raw: float, fb: AngleFeedback,
             drive_rejected: bool, pressed: bool = False, lkas_effective: float = 0.,
             driver_torque: float = 0.) -> tuple[int, int]:
    """(mode, target in 0.1 deg) for this frame. wheel_deg is 0x082 as the panda measures it, openpilot's measured angle;
    desired_deg is in the same frame; driver_torque is 0x240 (carState steeringTorque), for the driver yield. The EPS closes
    its loop on THETA, so a DRIVE target is the plan plus the offset estimate (fb.meas_offset, THETA - 0x082, slewed); a
    STANDBY target is 0x082 itself, as the panda requires."""
    if fb.restarted:
      # a new telemetry run (counter 0): the EPS came back from a call gap or a stock period and is not
      # steering. Whatever was held before it does not count, even if the run is already fresh again.
      self.drive = False
      self.standby_frames = 0
    clamped = fb.tgt_clamp_frames >= TGT_CLAMP_FRAMES
    clamp_hold = self.clamp_block_ns is not None and fb.now_ns - self.clamp_block_ns < TGT_CLAMP_HOLD_S * 1e9
    track_hold = self.track_block_ns is not None and fb.now_ns - self.track_block_ns < TRACK_BLOCK_S * 1e9
    tripped = False
    if self.drive:
      # The hold-off runs from the start of DRIVE and again from every return to hands-off STEERING: after the
      # override law lets go the plan is far from the wheel and the EPS's gain is still coming back, which is not
      # a stuck output (first drive, route 00000156: all 8 trips came within 0.8 s of an override release).
      steering = fb.fast is not None and fb.fast["reason"] == Reason.STEERING and not pressed
      if not steering:
        self.steering_since_ns = None
      elif self.steering_since_ns is None:
        self.steering_since_ns = fb.now_ns
      counting = (steering and fb.now_ns - self.drive_start_ns >= TRACK_HOLDOFF_S * 1e9 and
                  fb.now_ns - self.steering_since_ns >= TRACK_HOLDOFF_S * 1e9)
      tripped = self.track.update(counting, self.apply_angle_last, fb.fast["theta_deg"] if fb.fast else 0., lkas_effective)
    else:
      self.track.reset()
      self.steering_since_ns = None
    if self.drive:
      # a CALL_GAP or STATE_FAULT frame ends DRIVE at once, inside the engage grace too (the EPS has disarmed)
      keep = lat_active and fb.steerable and not drive_rejected and not clamped and fb.eps_event is None and not tripped
      running = (fb.reason in DRIVE_REASONS or self.drive_frames < ENGAGE_GRACE_FRAMES
                 or fb.now_ns - self.drive_start_ns < ENGAGE_GRACE_S * 1e9)
      self.not_running = keep and not running
      if not (keep and running):
        self.drive = False
        self.standby_frames = 0
        if clamped:
          self.clamp_block_ns = fb.now_ns
        if tripped:
          self.track_block_ns = fb.now_ns
          self.track_trips += 1
        self.cause = (Cause.PANDA_REFUSED if drive_rejected else Cause.TARGET_CLAMP if clamped else
                      Cause.TRACKING if tripped else
                      Cause.NOT_RUNNING if self.not_running else fb.cause)
    elif (lat_active and fb.ready and fb.reason == Reason.NO_REQUEST and self.standby_frames >= STANDBY_HOLD_FRAMES
          and not drive_rejected and not clamp_hold and not track_hold and abs(wheel_deg) <= self.max_angle(v_ego_raw)
          and abs(wheel_deg) <= (fb.eps_clamp_deg or 0.)):
      # Resume from the wheel: the first DRIVE target is exactly the last STANDBY target, which the EPS took
      # as its last accepted target and the panda holds as its last angle; the rate limits apply from there.
      self.drive = True
      self.drive_frames = 1
      self.drive_start_ns = fb.now_ns
      self.resyncing = False
      self.driver_yield.reset()
      self.cause = Cause.NONE
      self.fade_s = ENGAGE_FADE_S
      if self.last_drive is not None:
        last_ns, run, ref = self.last_drive
        gap_s = (fb.now_ns - last_ns) * 1e-9
        if 0. < gap_s <= RESUME_WINDOW_S and (run, ref) == (fb.restarts, fb.ref_losses):
          self.fade_s = ENGAGE_FADE_S * gap_s / RESUME_WINDOW_S
          self.resumes += 1
      self.apply_angle_last = self.standby_target / DEG_TO_CAN
      self.output_deg = self.apply_angle_last - fb.meas_offset
      self.last_drive = (fb.now_ns, fb.restarts, fb.ref_losses)
      return MODE_DRIVE, self.standby_target

    if self.drive:
      # While the EPS's override law holds the gain at zero (AUTHORITY_ZERO) it accepts any target and pins its
      # reference to the wheel; it closes whatever gap is left when the law lets go (review F6, Honda's sender).
      # So the target follows the EPS's own angle, THETA, under the same limits, and on the release the plan
      # takes over from there, under the same limits again.
      self.resyncing = fb.reason == Reason.AUTHORITY_ZERO
      # (the wire is THETA's frame: the plan plus the offset estimate)
      theta = fb.fast["theta_deg"]
      start = self.standby_target / DEG_TO_CAN
      plan = start + smoothstep((fb.now_ns - self.drive_start_ns) / (self.fade_s * 1e9)) * (desired_deg + fb.meas_offset - start)
      # the driver yield follows the driver's torque against the plan in every DRIVE frame, AUTHORITY_ZERO included, so a
      # driver still on the wheel when the EPS's law lets go is handed the plan back through its release, not at once
      self.driver_yield.update(fb.now_ns, plan - theta, driver_torque)
      want = theta if self.resyncing else self.driver_yield.target(plan, theta)
      # The limits, in the panda's order of concern: the wanted angle inside the lateral-accel ceiling (and the EPS's
      # clamp at its own speed, TGT_CLAMP), THEN the jerk / rate step from the last target. The shared
      # apply_steer_angle_limits_vm clips to the ceiling after its rate limit, so a ceiling that falls faster than the
      # jerk step (the speed signal stepping up, a target held at the ceiling or THETA followed past it in a driver
      # override) moved the target further than the panda's step check allows (route 00000156 t=898.0: 9 counts
      # where the panda allows 8.98). Here a target above the new ceiling walks down to it at the jerk step.
      v = max(v_ego_raw, 1.)
      ceiling = self.max_angle(v_ego_raw)
      clamp = fb.eps_clamp_deg
      if clamp is not None:
        ceiling = min(ceiling, clamp)
      want = float(np.clip(want, -ceiling, ceiling))
      step = min(get_max_angle_delta_vm(v, self.VM, AngleLimits), AngleLimits.ANGLE_LIMITS.MAX_ANGLE_RATE)
      angle = rate_limit(want, self.apply_angle_last, -step, step)
      # on the 0.1 deg grid the panda sees, so the next step is measured from what went out (the panda's 2.5 deg
      # cap is exact: a float step of 2.5 must never round to 26 counts)
      target = int(np.clip(round(angle * DEG_TO_CAN), -PANDA_MAX_ANGLE, PANDA_MAX_ANGLE))
      # The panda also checks the ceiling itself on every frame (steer_angle_cmd_checks_vm), at its slowest recent speed
      # less 1 m/s, so at or above eps_clamp_vm(v) of the speed here; while walking down, the target is above this side's
      # ceiling but far below that one. Only a ceiling falling by more than that margin in one frame could put both rules
      # out of reach at once: then STANDBY at the wheel, which the panda always takes, never a frame it refuses.
      if abs(target) <= eps_clamp_vm(v) * DEG_TO_CAN:
        self.apply_angle_last = target / DEG_TO_CAN
        self.output_deg = self.apply_angle_last - fb.meas_offset
        self.drive_frames += 1
        self.last_drive = (fb.now_ns, fb.restarts, fb.ref_losses)
        return MODE_DRIVE, target
      self.drive = False
      self.standby_frames = 0
      self.cause = Cause.PANDA_REFUSED

    # STANDBY: the wheel angle, which the EPS takes as its last accepted target and the panda requires.
    # ARMED in a fresh 0x6B2 (part of fb.ready) is the EPS's own word that it took a STANDBY. The hold
    # is an extra on top of it, not a replacement: it counts only frames the EPS is taking (lateral
    # active, so the panda passes them), reporting ready and NO_REQUEST, and starts over on any other.
    taking = lat_active and not drive_rejected and fb.ready and fb.reason == Reason.NO_REQUEST and not fb.restarted
    self.standby_frames = min(self.standby_frames + 1, 255) if taking else 0
    self.resyncing = False
    # what keeps DRIVE away now; with nothing on the feedback's side, the reason the last DRIVE ended
    if not lat_active:
      self.cause = Cause.NONE
    elif clamp_hold:
      self.cause = Cause.TARGET_CLAMP
    elif track_hold:
      self.cause = Cause.TRACKING
    elif fb.cause != Cause.NONE:
      self.cause = fb.cause
    self.apply_angle_last = self.output_deg = wheel_deg
    self.standby_target = int(np.clip(round(wheel_deg * DEG_TO_CAN), -PANDA_MAX_ANGLE, PANDA_MAX_ANGLE))
    return MODE_STANDBY, self.standby_target


def angle_eps_fw(car_fw: list[structs.CarParams.CarFw]) -> set[bytes]:
  return {fw.fwVersion for fw in car_fw if fw.ecu == 'eps'}
