"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The angle EPS's older firmware pairs: what this side does for an EPS that does not check itself.

The pairs driven before the EPS took over its own tracking check (BUILD 0x0A, 0x0C and the 0x0D trial images, every pair
in angle.FIRMWARES outside angle.THIN_FIRMWARES) have no self-check in the EPS, so this side carries one: the reference
check (RefCheck), the tracking and plausibility monitors, the yaw check, the driver yield (or, on 0x0D, the EPS's driver
report against 0x240, EpsHand), the engage fade, and the two trial plan shapers (LowSpeedPlan, RollBoost). Behaviour is
frozen as driven. LegacyAngleFeedback and LegacyAngleSender run it for those pairs, and the standard angle-car path of
angle.AngleFeedback / angle.AngleSender for a pair in THIN_FIRMWARES (and nothing here before the IDENT page names the
pair, as before). Delete this file, and construct the angle.py classes in carstate / carcontroller, with the last of
these firmwares.
"""
import math
from collections import deque

import numpy as np

from opendbc.car import DT_CTRL
from opendbc.car.carlog import carlog
from opendbc.car.lateral import get_max_angle_delta_vm, rate_limit
from opendbc.car.mazda.angle import (BUILD_12, BUILD_12_CALS, BUILD_13, BUILD_13_CALS, BUILD_IDS, CAL_ID_R5, CTR_RESTART, DEG_TO_CAN,
                                     DRIVE_REASONS, ENGAGE_GRACE_FRAMES, ENGAGE_GRACE_S, FB_FAST_ADDR, FIRMWARE_LOOP_DELAYS, HANDS_ON, MODE_DRIVE,
                                     MODE_STANDBY, PANDA_MAX_ANGLE, SAS_ADDR, STANDBY_HOLD_FRAMES, TGT_CLAMP_FRAMES, TGT_CLAMP_HOLD_S,
                                     MARKER, AngleFeedback, AngleLimits, AngleSender, Cause, Page, Reason, decode_m1, eps_clamp_vm,
                                     panda_vm)
from opendbc.car.vehicle_model import VehicleModel

# ---- checks the older pairs keep and a pair in THIN_FIRMWARES leaves to the EPS or the panda ----
MISMATCH_FRAMES = 10        # the gross THETA vs 0x082 check must fail this long (Honda's 100 ms)
SPEED_PAGE_MAX_AGE_S = 0.25     # two SPEED pages may be lost; older than that, the speed counts as unknown
# ENGINE_DATA against the wheel speeds (expert review 2026-12-09 hazard 7). ENGINE_DATA is the speed the EPS indexes its
# rows with (spec22 ERRATA E4), the panda its limits, and this side SPEED_MISMATCH_KPH against SPD_USED; a plausible but
# wrong ENGINE_DATA moves all three together. The panda ends controls when the mean of the four wheel speeds is more than
# 2 m/s away (mazda.h, speed_mismatch_check, on any frame). This side drops DRIVE first, at a tighter bound held for a
# while: |ENGINE_DATA - wheels| above WHEEL_SPEED_MISMATCH_KPH for WHEEL_SPEED_MISMATCH_S (Cause.SPEED_MISMATCH), back once
# within WHEEL_SPEED_MATCH_KPH. [read, routes 00000156 / 00000157, 23 min moving: |ENGINE_DATA - wheels| p99.9 0.61 km/h, max 1.73,
# largest held 0.3 s 0.53 km/h]
WHEEL_SPEED_MISMATCH_KPH = 2.
WHEEL_SPEED_MISMATCH_S = 0.3
WHEEL_SPEED_MATCH_KPH = 1.

# ---- the sender's own frame (expert review 2026-12-09, hazard 5) ----
# A frozen target under a running counter reaches the EPS as valid frames; the panda checks the counter, not the value.
# The controller decodes the 0x243 it packed (SenderCheck.check): a mode or target other than the sender's is a fault at
# once, and in DRIVE after the engage fade, hands off (no yield, no AUTHORITY_ZERO), a target on the wire that does not
# move for SENDER_STUCK_FRAMES while the plan, recomputed from the inputs (plan + offset estimate inside the ceiling), is
# SENDER_STUCK_DEG or more away and the rate step allows at least 0.1 deg is stuck. Either: STANDBY, steerFaultTemporary,
# no DRIVE for SENDER_BLOCK_S (Cause.SENDER_CHECK). The plan is the one the sender follows, AngleSender.plan_deg: below
# modeld's speed floor a target held by LowSpeedPlan is held on purpose and is not stuck. Healthy code never meets either: the rate step is 0.11 deg per frame
# or more up to 45 m/s and the target moves one grid count toward any plan 0.15 deg away.
# The counter (byte 0 [7:4]): the EPS refuses a repeat but never checks a skip, and the panda only refuses a repeat. On
# two controller calls in a row (the sender's update count, AngleSender.calls), the second frame's counter must be the
# first's + 1 mod 16; a repeat or a skip is the same fault. Not compared across a call without a frame (no check_wire),
# nor on the first frame after start; the read-back is of the frame packed, so a send gap or bus-off on the bus side
# never shows here (CarController.frame, the counter's source, moves once per call either way).
SENDER_STUCK_DEG = 0.2
SENDER_STUCK_FRAMES = 10
SENDER_BLOCK_S = 1.


class SenderCheck:
  def __init__(self):
    self.expect: dict | None = None   # what the sender computed this frame, and the inputs to recompute the plan
    self.last_target: int | None = None
    self.stuck_frames = 0
    self.last_call: int | None = None   # the sender's update count at the last frame checked
    self.last_ctr: int | None = None
    self.block_until_ns: int | None = None
    self.trips = 0

  def blocked(self, now_ns: int) -> bool:
    return self.block_until_ns is not None and now_ns < self.block_until_ns

  def check(self, now_ns: int, wire: dict, call: int | None = None) -> bool:
    """wire: decode_m1 of the 0x243 the controller packed this frame; call: the sender's update count. True when it trips."""
    e, self.expect = self.expect, None
    consecutive = call is not None and self.last_call is not None and call == self.last_call + 1
    skipped = consecutive and wire["ctr"] != (self.last_ctr + 1) % 16
    self.last_call, self.last_ctr = call, wire["ctr"]
    if e is None:
      return False
    bad = wire["marker"] != MARKER or wire["mode"] != e["mode"] or wire["target"] != e["target"] or skipped
    stuck = False
    if e["mode"] == MODE_DRIVE and e["plan"] is not None:
      frozen = self.last_target == wire["target"]
      away = abs(e["plan"] - wire["target"] / DEG_TO_CAN) >= SENDER_STUCK_DEG
      self.stuck_frames = self.stuck_frames + 1 if (frozen and away and e["step"] >= 0.1) else 0
      stuck = self.stuck_frames >= SENDER_STUCK_FRAMES
    else:
      self.stuck_frames = 0
    self.last_target = wire["target"] if e["mode"] == MODE_DRIVE else None
    if bad or stuck:
      self.trips += 1
      self.stuck_frames = 0
      self.block_until_ns = now_ns + int(SENDER_BLOCK_S * 1e9)
      carlog.error({"event": "mazdaAngleSenderCheck", "bad_frame": bad, "stuck": stuck, "counter_skip": skipped, "wire_target": wire["target"],
                    "target": e["target"], "mode": e["mode"], "trips": self.trips})
      return True
    return False


# The EPS's driver report is on two 0x6B3 pages: LAW every 96 ms, MOTOR every 48 ms. Older than this a page is unknown.
DRIVER_PAGE_MAX_AGE_S = 0.25
AUTH_FULL = 255           # page LAW AUTH with every gain at 1
HANDS_LATCHED = 3         # page MOTOR HANDS: 0 none, 1 over 10 counts for 200 ms (until 200 ms at 8 or under), 3 latched
# ---- the EPS's driver report and the sender's monitors (EpsHand; lead's rule 2026-12-10 after review 3) ----
# As built (spec27 stage_h / stage_law27 / wire_hands, cal_target_r9a; 4 ms ticks, 25.6 units per 0x240 count):
# - H: the hand against the loop's demand above 24 counts (h_lo 614) for more than 12 ticks (48 ms) lowers the gain at
#   once, to 0 at 36 counts; the gain comes back at 1311 / 65536 per tick (0.2 s). Zero from H is reason 0, RUNNING, AUTH 0.
# - DRV_OPPOSE: H's own input: steering, not latched, and the driver torque above H's 24 counts against the pre-saturation
#   demand for more than H's 48 ms (so it says "H has the gain"; under 24 counts it reads 0); it stays 1 while the hand
#   holds the output at zero. DRV_SIGN 1: the hand pushes op-positive (this side's 0x240 positive). (The first trial
#   images set DRV_OPPOSE on the torque's sign alone; the rule below never relied on its size.)
# - the latch: over 30 counts (law_hi 768) against a DELIVERED output for a net 0.75 s (leaky; law_latch_n 188, a feel
#   word), or stock's own exit counter at 134 ticks, 0.54 s (stock's low-passed |torque| over 30 counts against its
#   output: a pulsed hand keeps that one counting); reason 7 exactly while LAW_LATCHED either way; released after 25 ticks (0.1 s) under 15 counts,
#   then the gain returns at 524 / 65536 per tick (0.5 s) with the reference starting from the wheel. A hand at 40 counts
#   holds the gain at 0 through H and may never latch.
# The rule. The monitors stop for the driver only while the EPS says the driver is why AND this side's own 0x240 shows
# the hand:
# - a HOLD (the tracking monitor neither counts nor clears, the plausibility monitor does not count): AUTH below AUTH_FULL
#   with DRV_OPPOSE, said within EPS_WORD_BRIDGE_S, and |0x240| at EPS_HAND_TORQUE or more with one sign on
#   EPS_HAND_FRAMES frames in a row, the sign DRV_SIGN's, within EPS_HAND_BRIDGE_S. Why these numbers: H cannot have
#   lowered the gain unless the torque was over 24 counts for 48 ms, and the gain is back 0.2 s after it last was; so a
#   gain that is down is the driver's doing only if this side saw 5 frames (the same 48 ms) at 20 counts (24 less a
#   margin for the two samplings) within the last 0.2 s plus a page period (0.096 s) and a frame of slack: 0.35 s.
#   One sample, or two (wheel inertia), is never 5 in a row, so it neither starts nor extends a hold; hands-off torque
#   under 20 counts never does, whatever its share of the time. The EPS's word is bridged over EPS_WORD_BRIDGE_S (five
#   MOTOR pages) because DRV_OPPOSE reads 0 on a page sampled while the torque crosses zero.
# - a PAUSE as under the 0x240 HandsOn state (nothing counts, TRACK_HOLDOFF_S again after): LAW_LATCHED, while |0x240| was
#   at EPS_LATCH_TORQUE or more on EPS_HAND_FRAMES frames in a row within the last EPS_LATCH_QUIET_S. The firmware lets
#   go 0.1 s after the torque is under 15 counts (EPS_LATCH_TORQUE is that number), so a latch that outlives
#   EPS_LATCH_QUIET_S without that much torque is a fault: from then on the monitors run as if the EPS reported STEERING
#   (the target is the plan, the output is zero: a stuck output), for the rest of that latch. Torque that comes back
#   after that is a hold, not a pause: the hold-off does not start again and the counts keep what they had. The bound:
#   with no such torque DRIVE ends EPS_LATCH_QUIET_S + TRACK_HOLDOFF_S + TRACK_TRIP_S = 3.0 s after the latch's first
#   frame (sooner on the wrong-way tier or the plausibility monitor); with it, once the frames more than
#   EPS_LATCH_QUIET_S after a run of it add up to TRACK_TRIP_S. Only a sensor reading EPS_LATCH_TORQUE or more on
#   EPS_HAND_FRAMES frames in a row at least every EPS_LATCH_QUIET_S keeps a latch paused for as long as it does: that
#   is a hand by the firmware's own release rule.
# - a LED frame (review 4 finding 1): the driver steering further than the plan, the EPS at full authority (its output
#   still points into the turn, so to the EPS the hand is helping and H does nothing): AUTH_FULL on a LAW page within
#   EPS_HAND_BRIDGE_S (H flickers as the demand changes side under the hand, and its gain is back in 0.2 s), no latch,
#   and |0x240| at EPS_LEAD_TORQUE or more with one sign on EPS_HAND_FRAMES frames in a row within EPS_HAND_BRIDGE_S, that
#   sign the side the wheel is off the target on (the wheel less the target). The tracking monitor neither counts nor clears a
#   frame whose error it would count, the plausibility monitor does not count, and the wait for the wheel's return
#   applies after it. An error the driver's own hand explains is not a tracking fault: without this a hand 8 deg deeper
#   into a turn, its torque dipping under 15 counts now and then so HandsOn never set, lost DRIVE every 3.5 s with no
#   alert. With AUTH below AUTH_FULL the hold above decides instead, on the EPS's word.
#   Against a stuck sensor this is bounded as every firmware is: not at all once the torque reads over 15 counts for
#   0.5 s (HandsOn pauses both monitors until it is under 10 for 0.2 s; stock's own exit needs 30 counts for 1.5 s). What
#   this adds to that: a sensor reading 15 counts or more, the error's side, 5 frames in a row at least every 0.35 s
#   without ever staying 0.5 s, while the EPS reports full authority. An older pair yields its target to such a
#   reading (none of it at 15 counts, all of it at 27), so there a dead output under 16-19 counts of it still trips.
# - the LAW page unknown (older than DRIVER_PAGE_MAX_AGE_S): a hold, and after EPS_REPORT_LOST_S of it with lateral active
#   and the 0x6B2 stream fresh, no DRIVE and steerFaultTemporary (Cause.NO_TELEMETRY) until the page is back and
#   EPS_REPORT_BLOCK_S after. DRIVE does not start without the page.
# All of it only in DRIVE: between engagements nothing is paused (the yaw check keeps gathering).
# After a hold or a pause the wheel is away from the plan and comes back at the EPS's pace: the plausibility monitor
# waits EPS_HANDBACK_BASE_S (the gain's 0.5 s ramp after a latch, 0.2 s after H, and the loop settling) plus the gap
# over the rate limit the EPS's reference returns at (the panda's row, this side's own step), EPS_HANDBACK_MAX_S at most.
# The tracking monitor does not wait: an output that is not coming back is its case.
# What this cannot see: an EPS that reports AUTH 0 with DRV_OPPOSE for no reason WHILE the torque sensor reads 20 counts
# or more, one sign, DRV_SIGN's, for 5 frames in a row at least every 0.35 s. Nothing tells that from a hand, and it is
# held for as long as it lasts with nothing shown to the driver: the target stays the plan (no "limited" alert), there
# is no fault, and bursts of exactly 5 frames do not set steeringPressed either (it needs 6). Bursts further apart only
# delay the trip, by more the nearer they are to 0.35 s: 0.4 s apart about 5 s, 0.8 to 0.95 s apart under 3 s (the
# frames between the holds still add up). It takes both a faulty EPS word and such a sensor; an older pair trips in 1.6 s.
# HANDS is decoded for logs; nothing acts on it.
EPS_HAND_TORQUE = 20.       # 0x240 counts
EPS_HAND_FRAMES = 5
EPS_HAND_BRIDGE_S = 0.35
EPS_WORD_BRIDGE_S = 0.25
EPS_LEAD_TORQUE = 15.       # HANDS_ON
EPS_LATCH_TORQUE = 15.      # the firmware's own release threshold
EPS_LATCH_QUIET_S = 0.5
EPS_REPORT_LOST_S = 1.0
EPS_REPORT_BLOCK_S = 1.0
EPS_HANDBACK_BASE_S = 1.0
EPS_HANDBACK_MAX_S = 3.0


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


def accel_angle_deg(accel: float, v: float) -> float:
  """The wheel angle (deg) of a lateral accel (m/s^2) at v (m/s) through the panda's vehicle model, understeer included."""
  v = max(v, 1.)
  return float(np.degrees(abs(panda_vm().get_steer_from_curvature(accel / v ** 2, v, 0.))))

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
        carlog.warning({"event": "mazdaAngleEpsRefCheck", "d_deg": round(d, 2), "offset_deg": round(off, 2), "tol_deg": round(tol, 2),
                        "rate": round(rate, 1), "torque": torque, "trips": self.trips})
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
# Since 2026-12-10 the fade is only as long as the gap needs (engage_fade_s), ENGAGE_FADE_S at most and ENGAGE_FADE_MIN_S
# at least: long enough that the smoothstep's steepest slope (1.5 / T) keeps the blend at or under
# 1.5 x ENGAGE_FADE_ACCEL / ENGAGE_FADE_S = 1.2 m/s^3 of lateral jerk through the panda's vehicle model, the figure the full
# fade gave on the largest step of that study, and at or under ENGAGE_FADE_RATE of wheel angle (what the full fade gave a
# 100 deg gap at parking speed, where the accel term is nothing). A gap of ENGAGE_FADE_ACCEL or 100 deg and more gets the
# full fade as before; a wheel that already agrees with the plan (a hand-back, a pull-away on a straight) a short one: on
# route 0000016a steering came back 0.7 s after the car moved and then spent 1.25 s blending in on every DRIVE start.
# The gap is not known at engage: controlsd starts its curvature at the measured one and ramps it to the plan at 5 m/s^3
# (clip_curvature), so the first DRIVE frame sees 0.3 m/s^2 at most whatever the plan is. The fade is therefore sized again
# on every frame until it is over, and only ever longer (AngleSender; a quick resume's shorter fade stays the cap).
# No other angle car fades (Tesla, BYD: apply_steer_angle_limits_vm from the measured angle; Nissan, Toyota, PSA:
# apply_std_steer_angle_limits), and the jerk and rate limits below apply inside the fade as after it.
ENGAGE_FADE_S = 1.25
ENGAGE_FADE_ACCEL = 1.0     # m/s^2 of gap that takes the full fade
ENGAGE_FADE_RATE = 120.     # deg/s: the blend's peak wheel rate under the full fade's 100 deg
ENGAGE_FADE_MIN_S = 0.1


def gap_accel(gap_deg: float, v: float) -> float:
  """The lateral accel (m/s^2) of a wheel-angle difference at v (m/s) through the panda's vehicle model."""
  v = max(v, 1.)
  return abs(float(panda_vm().calc_curvature(np.radians(gap_deg), v, 0.))) * v ** 2


def engage_fade_s(gap_deg: float, v: float) -> float:
  if not (math.isfinite(gap_deg) and math.isfinite(v)):
    return ENGAGE_FADE_S
  need = max(ENGAGE_FADE_S * gap_accel(gap_deg, v) / ENGAGE_FADE_ACCEL, 1.5 * abs(gap_deg) / ENGAGE_FADE_RATE)
  return float(np.clip(need, ENGAGE_FADE_MIN_S, ENGAGE_FADE_S))


# ---- the plan below modeld's speed floor (LowSpeedPlan; OFF by default) ----
# modeld turns the model's lateral accel into a curvature with desired_curvature = accel / max(2.5, v)^2 (openpilot
# selfdrive/modeld/modeld.py and sunnypilot/modeld_v2, the 'action' branch). Below 2.5 m/s the same accel therefore asks
# for less and less curvature, by (v / 2.5)^2: a car stopping in a turn is told to straighten the wheel. Route 0000016a
# t=121.1 s: the plan fell from -141 to -14 deg in 0.7 s as the speed went through 2.5 m/s, with the wheel at -139; route
# 00000156 t=314.6 s the same, 145 to 17 deg. A torque car turns that into a little less torque demand and the wheel stays
# where friction holds it; an angle car executes it as a position.
# The other angle and curvature cars send the plan as it is, and their EPS follows the collapse [measured, thin: Tesla 3
# stops in a turn, none above 31 deg; drive3_plans REFCARS_REPORT section 5]. So this is OFF unless switched on
# (LOW_SPEED_HOLD, or CP_SP's ANGLE_LOW_SPEED_HOLD from param MazdaEpsAngleLowSpeedHold), for two reasons:
# - the floor exists only for models with an 'action' output. A plan-based model (get_curvature_from_plan) and
#   lateralManeuverPlan have none, the sender cannot tell which is running, and there a real unwind while slowing would be
#   resisted for LOW_SPEED_DECAY_S. No signal for it is carried from modeld (owner: no plumbing for a workaround);
# - on the three angle drives it removes one of two and one of five toward-centre sweeps: not a clear gain.
# What it does when on: it tracks how much the floor has taken off the plan since the speed began to fall (gain, from 1
# up to (2.5 / v)^2 with v never under LOW_SPEED_V_MIN), gives it back as the speed rises, and lets it decay to 1 over
# LOW_SPEED_DECAY_S, so at a steady speed the plan is followed as it comes whatever came before. The target then moves
# toward centre only as far as plan x gain, never past the angle it already holds; every move away from centre, every
# change of side, everything at or above the floor and any non-finite input pass as they come.
LOW_SPEED_HOLD = False
LOW_SPEED_FLOOR = 2.5       # m/s: modeld's max(2.5, v)
LOW_SPEED_V_MIN = 0.3       # m/s: the floor is undone down to here (latActive ends at 0.3 m/s)
LOW_SPEED_DECAY_S = 1.5


# ---- the roll term, strengthened (drive3_plans SWING_REPORT sections 2-4; simulated only, so off by default) ----
# controlsd's angle command carries the vehicle model's answer to road roll, 0.36 deg of wheel per deg of roll at 60 km/h;
# on the third drive the car needed 0.65-0.86 (as the torque cars do), and the 0.1-0.3 Hz swing at 60-75 km/h was coherent
# with roll. The sender adds (ROLL_BOOST_GAMMA - 1) x (roll term - its slow mean) to the plan: the term's moving part twice,
# its steady part (a cambered road, a pose offset) as it was. The mean is first order over ROLL_BOOST_MEAN_S; the boost
# fades in over ROLL_BOOST_KPH and is bounded by ROLL_BOOST_MAX_DEG, under openpilot's 2.5 deg saturation threshold. The
# roll is carControl's orientationNED (the calibrated pose paramsd's road roll is filtered from) through the panda row's
# vehicle model, the one this file has; the boosted plan goes through every limit the plan does. CP_SP ANGLE_ROLL_BOOST
# (param MazdaEpsAngleRollBoost) switches it on.
ROLL_BOOST = False
ROLL_BOOST_GAMMA = 2.
ROLL_BOOST_KPH = (36., 40.)
ROLL_BOOST_MEAN_S = 30.
ROLL_BOOST_MAX_DEG = 1.5


class RollBoost:
  def __init__(self, VM: VehicleModel):
    self.VM = VM
    self.mean: float | None = None  # deg, the roll term's slow mean
    self.extra = 0.                 # deg added to the plan this frame, for logs

  def update(self, roll: float | None, v: float, dt: float = DT_CTRL) -> float:
    """deg to add to the plan. roll: rad (None without a calibrated pose: nothing added, the mean starts over)."""
    if roll is None or not (math.isfinite(roll) and math.isfinite(v)):
      self.mean, self.extra = None, 0.
      return 0.
    term = math.degrees(self.VM.get_steer_from_curvature(0., max(v, 1.), roll))
    self.mean = term if self.mean is None else self.mean + (term - self.mean) * min(dt / ROLL_BOOST_MEAN_S, 1.)
    fade = float(np.interp(v * 3.6, ROLL_BOOST_KPH, (0., 1.)))
    self.extra = float(np.clip((ROLL_BOOST_GAMMA - 1.) * fade * (term - self.mean), -ROLL_BOOST_MAX_DEG, ROLL_BOOST_MAX_DEG))
    return self.extra


class LowSpeedPlan:
  def __init__(self):
    self.reset()

  def reset(self) -> None:
    self.gain = 1.              # how much of the floor's cut since the speed began to fall is still being undone
    self.factor: float | None = None   # (v / 2.5)^2 at the last frame

  def update(self, held_deg: float, plan_deg: float, v: float, dt: float = DT_CTRL) -> float:
    """The plan to follow (deg), given the one followed last frame."""
    if not (math.isfinite(held_deg) and math.isfinite(plan_deg) and math.isfinite(v)):
      self.reset()
      return plan_deg
    factor = (float(np.clip(v, LOW_SPEED_V_MIN, LOW_SPEED_FLOOR)) / LOW_SPEED_FLOOR) ** 2
    if self.factor is not None:
      self.gain *= self.factor / factor
    self.gain = float(np.clip(self.gain, 1., 1. / factor))
    self.gain = 1. + (self.gain - 1.) * math.exp(-dt / LOW_SPEED_DECAY_S)
    self.factor = factor
    if plan_deg * held_deg < 0. or abs(plan_deg) >= abs(held_deg):
      return plan_deg
    return float(np.copysign(min(abs(held_deg), abs(plan_deg) * self.gain), held_deg))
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
#   it is given up below that, and 15 is where steeringPressed starts counting (values.py LKAS_LIMITS.STEER_THRESHOLD).
# - Instant attack, then the share is held YIELD_HOLD_S after the opposing torque last asked for it, and falls to zero over
#   YIELD_RELEASE_S (linear). The hold is what keeps it from chattering: the driver's torque falls as soon as the EPS stops
#   pushing, which would otherwise hand the plan back and start the push again (eps_angle control/op_override_2026-12-08).
#   It is dropped at once when the plan reaches or passes the wheel in the direction the driver was steering: there the
#   blend already equals the plan, so nothing steps (a lane-change nudge, a turn the plan catches up with).
# - target = plan + share x (THETA - plan), the plan in THETA's frame after the engage fade; then every limit as before.
#   At share 1 this is the AUTHORITY_ZERO target (THETA), which needs nothing new from the EPS or the panda.
#   Where the ceiling would cut that target with the wheel past it, DRIVE ends instead (STANDBY at the wheel). DRIVE comes
#   back from such a STANDBY only with the wheel YIELD_ERR_MIN_DEG inside the ceiling, not just inside it: a light hand
#   hovering at the ceiling otherwise flipped DRIVE / STANDBY every few frames (test_mazda_angle_yield, TestCeilingEdge).
YIELD_BP = (15., 27.)
YIELD_ERR_MIN_DEG = 1.0
YIELD_HOLD_S = 0.5
YIELD_RELEASE_S = 0.5


class EpsHand:
  """The EPS's driver report against this side's own 0x240, for a firmware in EPS_OVERRIDE_FIRMWARES (the rule and its
  numbers are at EPS_HAND_TORQUE). update() once per sender frame; then:
  hold: a frame the monitors neither count nor clear. pause: the driver has the wheel (a latch the torque bears out).
  led: the driver's hand is why the wheel is off the target, the EPS at full authority (err_deg: the wheel less the target).
  hand: any of the three on a hand's account (the plausibility monitor then waits for the wheel's return).
  latch_fault: LAW_LATCHED with no torque for EPS_LATCH_QUIET_S, the monitors run. lost: the report has been unknown for
  EPS_REPORT_LOST_S."""

  def __init__(self):
    self.run = self.light_run = 0     # frames in a row at EPS_HAND_TORQUE with one sign / at EPS_LATCH_TORQUE
    self.sign = 0
    self.hand_ns: int | None = None   # the last frame of such a run, and its sign
    self.hand_sign = 0
    self.light_ns: int | None = None
    self.lead_run = self.lead_dir = 0  # the same at EPS_LEAD_TORQUE with one sign
    self.lead_ns: int | None = None
    self.lead_sign = 0
    self.full_ns: int | None = None   # the last frame the EPS reported AUTH_FULL, in DRIVE and not latched
    self.word_ns: int | None = None   # the last frame the EPS said "the driver, that way": AUTH low, DRV_OPPOSE, DRV_SIGN
    self.unknown_frames = 0
    self.latch_ns: int | None = None  # LAW_LATCHED first seen
    self.latch_lapsed = False         # this latch has gone EPS_LATCH_QUIET_S without torque once
    self.hold = self.pause = self.led = self.latch_fault = self.lost = False
    self.hand = False                 # this frame's hold, pause or led is a hand's (not a report gone missing)

  def update(self, fb, torque: float, lat_active: bool, drive: bool, err_deg: float = 0.) -> None:
    now = fb.now_ns
    sign = (torque > 0) - (torque < 0)
    strong = abs(torque) >= EPS_HAND_TORQUE
    self.run = 0 if not strong else self.run + 1 if sign == self.sign else 1
    self.sign = sign if strong else 0
    if self.run >= EPS_HAND_FRAMES:
      self.hand_ns, self.hand_sign = now, sign
    self.light_run = self.light_run + 1 if abs(torque) >= EPS_LATCH_TORQUE else 0
    if self.light_run >= EPS_HAND_FRAMES:
      self.light_ns = now
    lead = abs(torque) >= EPS_LEAD_TORQUE
    self.lead_run = 0 if not lead else self.lead_run + 1 if sign == self.lead_dir else 1
    self.lead_dir = sign if lead else 0
    if self.lead_run >= EPS_HAND_FRAMES:
      self.lead_ns, self.lead_sign = now, sign
    self.hold = self.pause = self.led = self.latch_fault = self.lost = self.hand = False
    if not fb.eps_owns_override:
      self.unknown_frames, self.word_ns, self.latch_ns = 0, None, None
      return
    law, motor = fb._driver_page(Page.LAW), fb._driver_page(Page.MOTOR)
    # the report missing while it should be there: lateral active (the EPS is being talked to) and its 0x6B2 fresh
    self.unknown_frames = min(self.unknown_frames + 1, 10000) if law is None and lat_active and fb.fresh else 0
    self.lost = self.unknown_frames >= round(EPS_REPORT_LOST_S / DT_CTRL)
    if not drive or law is None:
      self.hold = drive and not self.lost
      self.word_ns, self.latch_ns = None, None
      return
    if law["law_latched"]:
      if self.latch_ns is None:
        self.latch_ns, self.latch_lapsed = now, False
      # quiet since the torque was last there, or since the latch began if that is later (it latches on half a second
      # of torque this side sees too; one that comes without is given the same time)
      self.hand = now - max(self.light_ns or 0, self.latch_ns) <= EPS_LATCH_QUIET_S * 1e9
      self.latch_lapsed = self.latch_lapsed or not self.hand
      # once it has lapsed the monitors judge this latch to its end: torque that comes back holds them, no more
      self.pause, self.hold = self.hand and not self.latch_lapsed, self.hand and self.latch_lapsed
      self.latch_fault = not self.pause
      return
    self.latch_ns = None
    hand = self.hand_ns is not None and now - self.hand_ns <= EPS_HAND_BRIDGE_S * 1e9
    if (hand and law["authority"] < AUTH_FULL and motor is not None and motor["drv_oppose"]
        and motor["drv_sign"] == (self.hand_sign > 0)):
      self.word_ns = now
    self.hold = hand and self.word_ns is not None and now - self.word_ns <= EPS_WORD_BRIDGE_S * 1e9
    if law["authority"] == AUTH_FULL:
      self.full_ns = now
    self.led = (self.full_ns is not None and now - self.full_ns <= EPS_HAND_BRIDGE_S * 1e9 and self.lead_ns is not None
                and now - self.lead_ns <= EPS_HAND_BRIDGE_S * 1e9 and self.lead_sign * err_deg > 0.)
    self.hand = self.hold or self.led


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

# The unwinding output (2026-12-10; drive3_plans MONITORS_REPORT). The stock slew lets the EPS take torque off at about
# 920 counts/s (92 counts per 100 ms on all three angle drives, the same at every speed; torque mode's delivered torque
# falls at the same rate), so after the target crosses the wheel a large output is still on the old side for up to 1.35 s
# (1240 counts). Route 0000016a tripped the 0.5 s wrong-direction tier twice on exactly that (t=121.73 s and 339.65 s; the
# output 56 counts from zero and reversing at the second), and dropped steering mid-turn.
# The excuse is as narrow as that case. A spell of output against the error can be excused only if it began the way the
# logged ones did: the error changed side under an output that stayed where it was. Inside such a spell a frame whose
# output has shrunk by at least TRACK_UNWIND_MIN counts over the last TRACK_UNWIND_WIN_S (43 % of the slew) pauses both
# counts (it neither adds nor clears), for TRACK_UNWIND_MAX_S of frames in the spell in all. So does a frame of such a
# spell with a hand on the wheel short of HandsOn (0x240 at HANDS_ON or more), out of the same budget: route 00000156
# t=113.9-114.4 s (cal_target_r5), the target crossed the wheel with the output pinned at the ceiling for 0.45 s more (the
# loop's demand still far past it) while the driver turned the wheel toward the plan with 15-18 counts; 50 of 50 frames
# without this, and one of the four trips that drive had. The budget comes back only
# with a new spell, which needs the output on the right side (or zero) first. An output that went to the wrong side by
# itself, one already against the error when counting starts, a sawtooth and an oscillation in antiphase with the error
# are never excused and trip as before the excuse existed; so do a wrong output that holds, grows or decays slower.
# The one slower case is a spell that qualifies, unwinds at the slew and then goes dead short of zero: the stuck tier
# trips TRACK_TRIP_S after the unwind ends (1240 counts: 2.74 s after the error changed side, where the wrong tier alone
# would have said 0.49 s). [replayed on the three drives; reviewer's cases in test_mazda_angle TestTrackingUnwind]
TRACK_A = 5.0
TRACK_B = 0.1
TRACK_U = 50
TRACK_TRIP_S = 1.5
TRACK_HOLDOFF_S = 1.0
TRACK_BLOCK_S = 1.0
TRACK_WRONG_A = 8.0
TRACK_WRONG_S = 0.5
TRACK_U_SIGN = 1
TRACK_UNWIND_WIN_S = 0.1
TRACK_UNWIND_MIN = 40       # 0x241 counts over TRACK_UNWIND_WIN_S
TRACK_UNWIND_MAX_S = 1.6


class TrackingMonitor:
  def __init__(self):
    self.reset()
    self.tier = ""            # the tier of the last trip, for the log
    self.err = 0.
    self.u = 0.

  def reset(self):
    self.frames = self.wrong_frames = 0
    self.unwind_frames = 0    # excused frames in this spell of output against the error
    self.excusable = False    # this spell began with the error changing side under an output that stayed
    self.against = False
    self.last: tuple[float, float] | None = None   # the last frame's error and output
    self.side = 0             # the side of the last error that was not zero
    self.away: deque[float] = deque(maxlen=round(TRACK_UNWIND_WIN_S / DT_CTRL) + 1)

  def update(self, counting: bool, target_deg: float, theta_deg: float, lkas_effective: float, hand: bool = False,
             hold: bool = False, led: bool = False) -> bool:
    """True when it trips. counting: DRIVE, STEERING, no hand on the wheel (HandsOn), past the hold-off. hand: 0x240 at
    HANDS_ON or more on this frame. hold: a frame that neither counts nor clears (EpsHand.hold). led: the driver's hand
    is why the wheel is off the target (EpsHand.led): a count whose error condition holds is paused."""
    if not counting:
      self.reset()
      return False
    if hold:
      return False
    self.err = err = target_deg - theta_deg
    self.u = u = TRACK_U_SIGN * lkas_effective
    away = -u if err > 0 else u           # the output's size away from the target; > 0: pushing the wrong way
    self.away.append(away)
    against = away > 0
    if against and not self.against:
      # (against the side of the last error that was not zero: a crossing may have a frame of exactly 0.0 in it, and
      # that frame is on the new side, as `away` takes it)
      self.excusable = self.last is not None and self.side * (1 if err > 0 else -1) < 0 and self.last[1] * u > 0.
      self.unwind_frames = 0
    self.against, self.last = against, (err, u)
    if err != 0.:
      self.side = 1 if err > 0 else -1
    unwinding = (against and self.excusable and self.unwind_frames < round(TRACK_UNWIND_MAX_S / DT_CTRL) and
                 (hand or (len(self.away) == self.away.maxlen and self.away[0] > 0 and self.away[0] - away >= TRACK_UNWIND_MIN)))
    self.unwind_frames += unwinding
    unwinding = unwinding or led
    bad = against and not unwinding
    over = abs(err) > TRACK_A + TRACK_B * abs(target_deg)
    over_wrong = abs(err) > TRACK_WRONG_A
    # an unwinding frame pauses a count whose error condition holds: the time before and after it still adds up
    if not (unwinding and over):
      self.frames = self.frames + 1 if over and (abs(u) < TRACK_U or bad) else 0
    if not (unwinding and over_wrong):
      self.wrong_frames = self.wrong_frames + 1 if over_wrong and bad else 0
    stuck = self.frames >= round(TRACK_TRIP_S / DT_CTRL)
    wrong = self.wrong_frames >= round(TRACK_WRONG_S / DT_CTRL)
    if stuck or wrong:
      self.tier = "wrong" if wrong else "stuck"
    return stuck or wrong


# ---- target against wheel plausibility (expert review 2026-12-09, hazard 1) ----
# The EPS's own mismatch monitor is 6 deg plus a rate term, TrackingMonitor 5 deg + 10 % of the target: a steady wrong
# angle under that goes unseen (6 deg at 120 km/h is 1.4 m/s^2 through the panda's vehicle model, 2.4 without its
# understeer term). TargetPlausibility compares the wheel in THETA's frame, 0x082 plus the offset estimate (so not the
# EPS's own angle), with the DRIVE targets sent between PLAUS_WINDOW_MIN_S and the firmware's loop delay (FIRMWARE_LOOP_DELAYS) plus
# PLAUS_WINDOW_SPAN_S earlier: the error is how far the wheel is outside the range of those targets, so a target on the
# move is no error while the wheel is anywhere it has been asked to be in that window. Per tier (A, T): the error above
# accel_angle_deg(A, v) (never under PLAUS_FLOOR_DEG) for T in a row trips it. It counts only in DRIVE with the EPS
# reporting STEERING, hands off (not HandsOn, |0x240| under YIELD_BP[0], no driver yield), PLAUS_ENGAGE_S after
# DRIVE started and TRACK_HOLDOFF_S after hands-off STEERING came back, with no limit flag on the latest 0x6B3 (RL_ACTIVE,
# D_SAT, STOCK_CLIP, AUTH_CLIP, TGT_CLAMP: the EPS saying it is not delivering all it is asked). A trip: STANDBY,
# steerFaultTemporary and no DRIVE for PLAUS_BLOCK_S (Cause.PLAUSIBILITY), then DRIVE again as usual.
# The limit flags excuse without a limit of their own on the older pairs: an output that is dead or stuck saturates the
# EPS's loop, D_SAT and STOCK_CLIP are then set on every frame, and an error under the tracking monitor's never trips
# (review 4 finding 2: 3 deg at 108 km/h). On a firmware in EPS_OVERRIDE_FIRMWARES they excuse for PLAUS_LIMIT_MAX_S of
# frames in a row that would otherwise count with the error over the tightest tier's tolerance, and after that only
# while the wheel is short of the target and off centre on its side by accel_angle_deg(PLAUS_LIMIT_LOAD, v) or more
# (never under PLAUS_FLOOR_DEG): otherwise the tiers count as if no flag were set, until a frame without a flag or
# inside the tolerance. The time alone cannot be the rule: hands off in a tight turn the EPS is at its limit for as
# long as the turn lasts (the closed-loop spec model, 8-40 km/h, plans of 1.5-3.5 m/s^2: 8.4 s excused in a row). It
# holds the wheel out there meanwhile, at 0.14 m/s^2 or more; a dead output lets the wheel come back to centre and a
# wheel stuck at centre never leaves it. A wheel stuck off centre on the target's side stays unseen, as on the older pairs.
# The flags do not tell all of it. Pinned at the stock ceiling at 20 km/h and below, the loop's demand is only 7-15 %
# over its limit; when the target starts back the feed-forward takes that off, D_SAT and STOCK_CLIP clear, and the
# delivered output is still 0.83-0.91 of the ceiling toward a target the wheel is 100-300 deg short of: the fast tier
# tripped 0.3-0.6 s into every such exit (128 of 360 hands-off tight turns in the closed-loop spec model, 8 and 14 of 34
# logged plans replayed hands off; build 12's calibration does not reach the limit in the hold and tripped mid-turn).
# So on every pair a frame is limited as well when the wheel is short of the targets, off centre on their side by the
# PLAUS_LIMIT_LOAD test above, and the output delivered (0x241 LKAS_EFFECTIVE) pushes toward them with PLAUS_OUTPUT_SHARE
# of the stock ceiling at this speed or more (STOCK_CEILING): what an EPS that is doing all it may looks like from
# outside, and nothing a dead output (0x241 reads 0), one that does not reach the wheel (the wheel goes back to
# centre) or a wrong-way one shows. 0.5 and 0.8 give the same result on the turns; the three logged drives have no
# such frame that would otherwise count.
# Evidence [read: routes 00000156 / 00000157, cal_target_r5, 21.5 min of DRIVE up to 110 km/h, 11.6 min of it counted,
# replayed through this class]: no trip on either route. The largest error held 0.3 s is 0.54 of the fast tier's tolerance
# (00000157, 90-100 km/h, 1.48 deg against 2.68), 0.28 or less under 70 km/h; the first false trips come with both tiers'
# accel scaled to 0.5 (fast: 90-110 km/h; slow: one at 60 km/h). Without the limit-flag gate the 0.3 s error reached 0.87
# of its tolerance (00000157, 100-110 km/h). The wheel from THETA instead of 0x082 moves these by 0.1-0.2 deg. The slow tier
# was 0.25 m/s^2 for 1.0 s first: it false-trips at 0.20 for 1 s, so it takes 2 s at 0.20 (no trip down to 0.10 for 2 s).
# The spec tick vectors are no evidence here (a scripted plant that does not follow the target: 14 trips on 2.6.3's).
# Nothing above 110 km/h and nothing on cal_target_r8n: its tiers are r5's until it has drives (per firmware, to tighten).
# The tolerance cannot be the review's 1.0-1.5 deg at 100-120 km/h: 00000157 holds 1.48 deg for 0.3 s at 90-100 km/h
# under every gate above. It is 2.7 deg at 100 km/h and 2.1 at 120 for 0.3 s, 1.1 / 1.0 (the floor) for 2 s. Injected on
# the routes' counted stretches (40 starts per speed): 4 deg trips 39/40 at 90 km/h and 40/40 at 100-110, median 0.3 s; at
# 60 km/h 4 deg (0.34 m/s^2) is under the fast tier and trips on the slow one, 36/40, median 2.0 s; 2 deg at 60 km/h
# (0.17 m/s^2) is under both, by design.
PLAUS_TIERS_R5 = ((0.5, 0.3), (0.2, 2.0))   # (lateral accel m/s^2 through the panda's vehicle model, s held)
PLAUS_TIERS = {
  (0x0A, CAL_ID_R5): PLAUS_TIERS_R5,
  **{(BUILD_12, cal_id): PLAUS_TIERS_R5 for cal_id in BUILD_12_CALS},   # no build 12 drive yet: r5's, to tighten
  **{(BUILD_13, cal_id): PLAUS_TIERS_R5 for cal_id in BUILD_13_CALS},
}
PLAUS_FLOOR_DEG = 1.
PLAUS_WINDOW_MIN_S = 0.1
PLAUS_WINDOW_SPAN_S = 0.45
PLAUS_ENGAGE_S = ENGAGE_FADE_S + 0.5
PLAUS_GAP_S = 0.5            # a pause in counting (a limit flag, a touch of torque) shorter than this keeps the time held
PLAUS_BLOCK_S = 2.
PLAUS_LIMIT_MAX_S = 2.
PLAUS_LIMIT_LOAD = 0.1       # m/s^2 through the vehicle model (never under PLAUS_FLOOR_DEG): the wheel angle that shows an output
PLAUS_OUTPUT_SHARE = 0.7
# The stock LKAS output limit by speed in 0x241 counts [read: EPS ROM 0x5665A (axis, 0.5 km/h) / 0x5666C (values), spec27
# consts STOCK_LIM_AXIS / STOCK_LIM_VALS: 1724, 1724, 1552, 1379, 862 output units, 0.7217 counts each]: constant
# under the first and over the last point, linear between
STOCK_CEILING_KPH = (10., 20., 30., 40., 50.)
STOCK_CEILING = (1244., 1244., 1120., 995., 622.)


def stock_ceiling(v: float) -> float:
  """The most the stock LKAS path lets out at v (m/s), in 0x241 counts."""
  return float(np.interp(v * 3.6, STOCK_CEILING_KPH, STOCK_CEILING))


class TargetPlausibility:
  """The wheel against the targets sent (see the constants above). The sender feeds it; carstate reads blocked()."""

  def __init__(self):
    self.sent: deque[tuple[int, float]] = deque()   # (time, DRIVE target deg in THETA's frame), oldest first
    self.over_s: dict[int, float] = {}               # per tier: counted time the error has been over its tolerance
    self.last_ns: int | None = None                  # the last counted frame
    self.prev_ns: int | None = None                  # the last frame, counted or not
    self.err = 0.                                    # this frame's error (deg), for logs and tests
    self.limited_s = 0.                              # time in a row a limit flag has excused an error over the tolerance
    self.gate_ns: int | None = None                  # the last frame every gate but the limit flags let count
    self.block_until_ns: int | None = None
    self.trips = 0

  def clear(self) -> None:
    """Out of DRIVE: the targets before it are not the ones a new DRIVE answers to."""
    self.sent.clear()
    self.over_s.clear()
    self.last_ns = self.prev_ns = self.gate_ns = None
    self.err = self.limited_s = 0.

  def add_sent(self, now_ns: int, target_deg: float) -> None:
    self.sent.append((now_ns, target_deg))

  def blocked(self, now_ns: int) -> bool:
    return self.block_until_ns is not None and now_ns < self.block_until_ns

  def update(self, now_ns: int, counting: bool, wheel_deg: float, v: float, delay_s: float, tiers, limited: bool = False,
             limit_s: float | None = None, output: float = 0.) -> bool:
    """True when it trips. wheel_deg in THETA's frame; v ENGINE_DATA, m/s; delay_s the firmware's loop delay. limited: a
    limit flag is set, which excuses a frame that would count: always (limit_s None), or for limit_s in a row with the
    error over the tightest tolerance and after that while the wheel is off centre on the target's side. output: the
    0x241 output, positive toward a larger angle; near the stock ceiling toward the target it makes the frame limited."""
    frame_s = 0. if self.prev_ns is None else min(max((now_ns - self.prev_ns) * 1e-9, 0.), 0.1)
    self.prev_ns = now_ns
    t_hi = now_ns - int((delay_s + PLAUS_WINDOW_SPAN_S) * 1e9)
    t_lo = now_ns - int(PLAUS_WINDOW_MIN_S * 1e9)
    # keep the target in force at the window's start and everything after it
    while len(self.sent) >= 2 and self.sent[1][0] <= t_hi:
      self.sent.popleft()
    counting = counting and bool(self.sent) and self.sent[0][0] <= t_hi
    if counting:
      window = [x for t, x in self.sent if t <= t_lo]
      err = max(wheel_deg - max(window), min(window) - wheel_deg, 0.)
      tols = [max(PLAUS_FLOOR_DEG, accel_angle_deg(accel, v)) for accel, _ in tiers]
      # (the excuse's time is kept over a short pause of the other gates and starts over after a long one, as the tiers' is)
      if self.gate_ns is not None and now_ns - self.gate_ns > PLAUS_GAP_S * 1e9:
        self.limited_s = 0.
      self.gate_ns = now_ns
      # the wheel off centre on the target's side: an EPS at its limit is holding it there, a dead output is not
      side = 1. if wheel_deg < min(window) else -1.
      loaded = side * wheel_deg >= max(PLAUS_FLOOR_DEG, accel_angle_deg(PLAUS_LIMIT_LOAD, v))
      # held there by an output at the stock ceiling, whatever the flags say
      limited = limited or (err > 0. and loaded and side * output >= PLAUS_OUTPUT_SHARE * stock_ceiling(v))
      self.limited_s = self.limited_s + frame_s if limited and err > min(tols) else 0.
      counting = not limited or (limit_s is not None and self.limited_s >= limit_s - 0.005 and not loaded)
    if not counting:
      # a short pause keeps what was held; a long one starts over
      if self.last_ns is not None and now_ns - self.last_ns > PLAUS_GAP_S * 1e9:
        self.over_s.clear()
        self.last_ns = None
      self.err = 0.
      return False
    dt = 0. if self.last_ns is None else frame_s   # one frame's time: a pause in between is not counted
    self.last_ns = now_ns
    self.err = err
    for i, ((_, hold_s), tol) in enumerate(zip(tiers, tols, strict=True)):
      if self.err <= tol:
        self.over_s.pop(i, None)
        continue
      self.over_s[i] = self.over_s.get(i, -dt) + dt   # the first frame over counts from zero
      if self.over_s[i] >= hold_s - 0.005:
        self.trips += 1
        self.block_until_ns = now_ns + int(PLAUS_BLOCK_S * 1e9)
        carlog.warning({"event": "mazdaAngleEpsPlausibility", "err_deg": round(self.err, 2), "tol_deg": round(tol, 2),
                        "v": round(v, 2), "tier": i, "trips": self.trips})
        self.over_s.clear()
        return True
    return False


# ---- 0x082's curvature against the yaw rate (expert review 2026-12-09, hazard 4) ----
# RefCheck holds THETA to 0x082; an 0x082 that is itself off passes it, and the EPS then steers off by as much. controlsd's
# currentCurvature (carControl) is 0x082 less paramsd's learnt offset, through paramsd's vehicle model and road roll; the yaw
# rate (carControl.angularVelocity, livePose in the car frame) over v is the curvature the car drives. On a steady wheel
# their difference, as wheel angle through the panda's vehicle model, is an 0x082 offset paramsd has not learnt (yet).
# YawConsistency low-passes it over the frames that qualify (v >= YAW_MIN_SPEED, 0x082 within +-YAW_STEADY_DEG for
# YAW_STEADY_S, not HandsOn, |0x240| under YIELD_BP[0], both signals present), held between them, and trips when
# |filtered| stays above YAW_TRIP_DEG for YAW_TRIP_S of qualifying time: no DRIVE and steerFaultTemporary (Cause.YAW_CHECK)
# until it is under YAW_CLEAR_DEG for YAW_CLEAR_S. Not latched: paramsd learning the offset clears it, and then the plan
# carries the offset. Evidence [read, routes 00000156 / 00000157, 4.0 min of qualifying frames in 23 min moving]: currentCurvature = +yaw / v
# (sign), steady-state difference p0.1-p99.9 -2.7..2.7 deg unfiltered, |filtered| at most 0.73 deg through this class, no
# trip down to a 0.6 deg threshold. An 0x082 offset injected at random points above YAW_MIN_SPEED (30 per size) trips at
# 2 deg 22/30 within 30 s, median 3.0 s, 4 deg 24/30, median 2.5 s (p90 9.5 s): the wait is for a steady stretch, and a
# drive with none (city, winding) never checks. 1.5 deg trips 20/30, median 11.5 s.
YAW_MIN_SPEED = 15.
YAW_STEADY_S = 1.
YAW_STEADY_DEG = 0.5
YAW_TAU_S = 1.
YAW_TRIP_DEG = 1.5
YAW_TRIP_S = 1.
YAW_CLEAR_DEG = 0.75
YAW_CLEAR_S = 1.


class YawConsistency:
  def __init__(self):
    self.sas: deque[tuple[int, float]] = deque()
    self.filt = 0.
    self.last_ns: int | None = None   # the last qualifying frame
    self.over_s = 0.
    self.under_s = 0.
    self.tripped = False
    self.trips = 0

  def update(self, now_ns: int, v: float, sas_deg: float, pressed: bool, torque: float, curvature: float | None,
             yaw_rate: float | None) -> None:
    self.sas.append((now_ns, sas_deg))
    while self.sas and self.sas[0][0] < now_ns - int(YAW_STEADY_S * 1e9):
      self.sas.popleft()
    angles = [a for _, a in self.sas]
    steady = (now_ns - self.sas[0][0] >= (YAW_STEADY_S - 0.05) * 1e9 and max(angles) - min(angles) <= 2 * YAW_STEADY_DEG)
    ok = (v >= YAW_MIN_SPEED and steady and not pressed and abs(torque) < YIELD_BP[0] and curvature is not None and
          yaw_rate is not None and np.isfinite(curvature) and np.isfinite(yaw_rate))
    if not ok:
      return
    dt = 0. if self.last_ns is None else min(max((now_ns - self.last_ns) * 1e-9, 0.), 0.1)
    self.last_ns = now_ns
    err = float(np.degrees(panda_vm().get_steer_from_curvature(curvature - yaw_rate / v, v, 0.)))
    self.filt += (err - self.filt) * min(dt / YAW_TAU_S, 1.)
    if not self.tripped:
      self.over_s = self.over_s + dt if abs(self.filt) > YAW_TRIP_DEG else 0.
      if self.over_s >= YAW_TRIP_S:
        self.tripped, self.under_s = True, 0.
        self.trips += 1
        carlog.warning({"event": "mazdaAngleEpsYawCheck", "filt_deg": round(self.filt, 2), "v": round(v, 2), "trips": self.trips})
    else:
      self.under_s = self.under_s + dt if abs(self.filt) < YAW_CLEAR_DEG else 0.
      if self.under_s >= YAW_CLEAR_S:
        self.tripped, self.over_s = False, 0.

class LegacyAngleFeedback(AngleFeedback):
  """AngleFeedback with the older pairs' checks on top: the reference check (RefCheck, fed THETA against the 0x082 frames
  around it in arrival order), the offset the sender adds to the plan for THETA's frame (meas_offset), the sender's
  monitors (they live here because carstate raises their faults from this object) and the EPS's driver report on build
  0x0D's pages. On a pair in THIN_FIRMWARES none of it is fed or consulted: every property is angle.AngleFeedback's."""

  def __init__(self):
    super().__init__()
    self.last_update_ns: int | None = None
    self.meas_offset = 0.             # deg the sender adds to the plan for THETA's frame (THETA - 0x082, slewed)
    self.ref = RefCheck()
    self.sas: float | None = None     # last good 0x082 and its counter
    self.sas_ctr: int | None = None
    self.pending: list[tuple[float, float]] = []   # (THETA, RATE) of latched 0x6B2 since that 0x082
    self.pairs: list[tuple[float, float, float]] = []  # (d, RATE, 0x082) not yet given to RefCheck
    # the sender's monitors (hazards 1, 4, 5 of the 2026-12-09 review): the sender feeds them, they live here because
    # carstate raises its faults from this object
    self.plaus = TargetPlausibility()
    self.yaw = YawConsistency()
    self.report_block_until_ns: int | None = None   # the driver report was lost (EpsHand): no DRIVE until then
    self.mismatch_frames = 0
    self.wheel_speed_mismatch = False # |ENGINE_DATA - wheel speeds| beyond WHEEL_SPEED_MISMATCH_KPH for WHEEL_SPEED_MISMATCH_S
    self.wheel_speed_over_ns: int | None = None
    # the sender's read-back of its own frame: the sender feeds it, carstate raises its fault from this object
    self.sender_check = SenderCheck()

  def add_frame(self, addr: int, dat: bytes, t_ns: int | None = None) -> None:
    last = self.fast
    super().add_frame(addr, dat, t_ns)
    if self.thin:
      return
    if addr == SAS_ADDR:
      self._add_sas(dat)
      return
    fast = self.fast
    if addr != FB_FAST_ADDR or fast is last:
      return
    if fast["counter"] == CTR_RESTART:
      self.mismatch_frames = 0
      # a new run may carry a reference latched while no telemetry was sent: estimate it again, or take the
      # last estimate back once the run's pairs agree with it (REF_RUN_*). Not after a call gap: the EPS's own
      # state was not kept up through it
      self.ref.reset(keep_trip=True)
      if fast["reason"] == Reason.CALL_GAP:
        self.ref.carry = None
      self.pairs.clear()
      self.pending.clear()
    if fast["ref_latched"]:
      self.pending.append((fast["theta_deg"], fast["rate_deg_s"]))
    else:
      # no reference (yet, or the EPS dropped it on ANGLE_MISMATCH): whatever was learnt about the old one goes
      self.ref.reset(keep_trip=False)
      self.pairs.clear()
      self.pending.clear()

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

  def update(self, sas_deg: float, torque: float = 0., now_ns: int | None = None, speed_kph: float | None = None,
             wheel_speed_kph: float | None = None) -> None:
    super().update(sas_deg, torque, now_ns, speed_kph, wheel_speed_kph)
    if self.thin:
      return
    if speed_kph is not None and wheel_speed_kph is not None:
      diff = abs(speed_kph - wheel_speed_kph)
      if diff > WHEEL_SPEED_MISMATCH_KPH:
        if self.wheel_speed_over_ns is None:
          self.wheel_speed_over_ns = self.now_ns
        if self.now_ns - self.wheel_speed_over_ns >= WHEEL_SPEED_MISMATCH_S * 1e9:
          if not self.wheel_speed_mismatch:
            carlog.warning({"event": "mazdaAngleWheelSpeedMismatch", "engine_kph": speed_kph, "wheels_kph": wheel_speed_kph})
          self.wheel_speed_mismatch = True
      else:
        self.wheel_speed_over_ns = None
        if diff <= WHEEL_SPEED_MATCH_KPH:
          self.wheel_speed_mismatch = False
    # Gross cross-check of the EPS's own angle against 0x082 (Honda's linear-angle guard): catches a
    # sign or reference error on the EPS side. Not sticky: the EPS can re-latch its reference.
    if self.fresh and self.fast["ref_latched"] and abs(self.fast["theta_deg"] - sas_deg) > 10. + 0.25 * abs(sas_deg):
      self.mismatch_frames = min(self.mismatch_frames + 1, 255)
    else:
      self.mismatch_frames = 0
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

  @property
  def mismatch(self) -> bool:
    return self.mismatch_frames >= MISMATCH_FRAMES

  @property
  def eps_ready(self) -> bool:
    """angle.AngleFeedback's, and no gross THETA vs 0x082 mismatch."""
    return super().eps_ready and (self.thin or not self.mismatch)

  @property
  def speed_known(self) -> bool:
    if self.thin:
      return super().speed_known
    return self.speed is not None and self.speed_ns is not None and self.now_ns - self.speed_ns <= SPEED_PAGE_MAX_AGE_S * 1e9

  @property
  def speed_ok(self) -> bool:
    """angle.AngleFeedback's, and ENGINE_DATA agreeing with the wheel speeds."""
    return super().speed_ok and (self.thin or not self.wheel_speed_mismatch)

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
  def loop_delay(self) -> float:
    """The 0x243 target to the wheel on the firmware the EPS reports (FIRMWARE_LOOP_DELAYS), for TargetPlausibility's window;
    the longest of them while the firmware is unknown."""
    return FIRMWARE_LOOP_DELAYS.get(self.firmware, max(FIRMWARE_LOOP_DELAYS.values()))

  def _driver_page(self, page: Page) -> dict | None:
    """The latest page of this kind from a firmware that reports the driver on it, None if older than
    DRIVER_PAGE_MAX_AGE_S (or decoded before the IDENT page named the firmware)."""
    d = self.pages.get(page)
    if not self.eps_owns_override or d is None or self.now_ns - self.page_ns[page] > DRIVER_PAGE_MAX_AGE_S * 1e9:
      return None
    return d if ("hands" in d or "yield_deg" in d) else None

  @property
  def hands(self) -> int | None:
    """The EPS's hands-on level (page MOTOR HANDS, 0..3), None on a firmware that reports none or while it is unknown.
    For logs: nothing acts on it (EpsHand)."""
    d = self._driver_page(Page.MOTOR)
    return None if d is None else d["hands"]

  @property
  def yield_deg(self) -> float | None:
    """Page LAW YIELD, deg, op sign: an offset the EPS's override law put on its reference in the first trial images.
    The yield was taken out of the firmware (2026-12-10) and the field reads 0; decoded for logs, nothing acts on it: the
    EPS's reference is the wire target and the monitors judge against that. None as for hands."""
    d = self._driver_page(Page.LAW)
    return None if d is None else d["yield_deg"]

  @property
  def authority(self) -> int | None:
    """Page LAW AUTH (0..AUTH_FULL) under the same freshness rule; on these firmwares the smallest of the EPS's gains."""
    d = self._driver_page(Page.LAW)
    return None if d is None else d["authority"]

  @property
  def report_unknown(self) -> bool:
    """On a firmware that reports the driver: the LAW page is missing or older than DRIVER_PAGE_MAX_AGE_S."""
    return self.eps_owns_override and self._driver_page(Page.LAW) is None

  @property
  def ref_blocked(self) -> bool:
    """openpilot's reference check refuses DRIVE for a reason the driver should see: the latched offset is too
    large, or THETA and 0x082 disagreed. Not while the offset is still being estimated."""
    return not self.thin and (self.ref.offset_bad or self.ref.tripped)

  @property
  def ref_pending(self) -> bool:
    """The EPS is ready and the reference check has found nothing wrong, it only has no settled estimate yet."""
    return self.eps_ready and not self.ref_blocked and not (self.ref.ok and self.meas_settled)

  @property
  def ready_pending(self) -> bool:
    return super().ready_pending if self.thin else self.ref_pending

  @property
  def steerable(self) -> bool:
    """DRIVE may go on: eps_ready, openpilot's reference check passed (an estimate within REF_OFFSET_MAX_DEG, not
    tripped), and the EPS's speed is known, trusted and agrees with ours. Not meas_settled: once in DRIVE a moving
    estimate is followed by meas_offset's slew (REF_MEAS_SLEW_DEG_S), which is what the slew is for; route 00000157 lost
    DRIVE at 26-29 m/s each time the estimate moved more than REF_MEAS_SETTLED_DEG in one update."""
    if self.thin:
      return super().steerable
    return self.eps_ready and self.ref.ok and self.speed_ok and not self.monitor_blocked

  @property
  def monitor_cause(self) -> Cause | None:
    """A sender monitor refusing DRIVE for now: the target not reached, 0x082 against the yaw rate, the sender's frame,
    the EPS's driver report lost."""
    if self.thin:
      return super().monitor_cause
    if self.plaus.blocked(self.now_ns):
      return Cause.PLAUSIBILITY
    if self.yaw.tripped:
      return Cause.YAW_CHECK
    if self.sender_check.blocked(self.now_ns):
      return Cause.SENDER_CHECK
    if self.report_block_until_ns is not None and self.now_ns < self.report_block_until_ns:
      return Cause.NO_TELEMETRY   # the EPS's driver report went missing with the rest of the stream fresh (EpsHand)
    return None

  @property
  def monitor_blocked(self) -> bool:
    """A check of this side's refuses DRIVE at once: the reference check, or a sender monitor."""
    return self.ref_blocked or self.monitor_cause is not None

  @property
  def ready(self) -> bool:
    """DRIVE may start: steerable, and the sender's offset to THETA's frame is settled on the estimate (meas_offset)."""
    if self.thin:
      return super().ready
    return self.steerable and self.meas_settled

  @property
  def cause(self) -> Cause:
    """The first reason, in this order, that DRIVE is not available on the feedback's side; NONE if it is."""
    if self.thin:
      return super().cause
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
    if self.speed_mismatch or self.wheel_speed_mismatch:
      return Cause.SPEED_MISMATCH
    if self.ref_blocked:
      return Cause.REF_CHECK
    monitor = self.monitor_cause
    if monitor is not None:
      return monitor
    if not (self.ref.ok and self.meas_settled):
      return Cause.REF_PENDING
    return Cause.NONE


class LegacyAngleSender(AngleSender):
  """AngleSender for the older pairs: the plan in THETA's frame, the engage fade and its quick resume, the driver yield
  (or EpsHand on 0x0D), the tracking and plausibility monitors, the yaw check, and the two trial plan shapers. A pair in
  THIN_FIRMWARES takes angle.AngleSender's standard path."""

  def __init__(self):
    super().__init__()
    self.resyncing = False          # the last DRIVE frame followed the wheel (AUTHORITY_ZERO)
    self.track = TrackingMonitor()
    self.track_block_ns: int | None = None   # a tracking trip: no DRIVE until TRACK_BLOCK_S after it
    self.track_trips = 0
    self.steering_since_ns: int | None = None  # the EPS has reported STEERING, hands off, since then
    self.eps_hand = EpsHand()       # the EPS's driver report against 0x240 (a firmware in EPS_OVERRIDE_FIRMWARES)
    self.handback_until_ns: int | None = None  # after a hold, a pause or a led frame of EpsHand: the plausibility monitor waits
    self.fade_s = ENGAGE_FADE_S     # this DRIVE's engage fade (engage_fade_s, sized again each frame until it is over)
    self.fade_cap_s = ENGAGE_FADE_S  # its upper bound: shorter on a quick resume
    # the last DRIVE frame: its time and the telemetry run and reference it was sent in (fb.restarts, fb.ref_losses)
    self.last_drive: tuple[int, int, int] | None = None
    self.resumes = 0                # quick resumes, for logs
    self.driver_yield = DriverYield()
    self.yield_standby = False      # the last DRIVE ended on a yield past the ceiling: resume further inside it
    # the plan below modeld's speed floor (LowSpeedPlan), off unless CP_SP's ANGLE_LOW_SPEED_HOLD says otherwise
    self.low_speed_hold = LOW_SPEED_HOLD
    self.low_speed = LowSpeedPlan()
    # the strengthened roll term (RollBoost), off unless CP_SP's ANGLE_ROLL_BOOST says otherwise
    self.roll_boost_on = ROLL_BOOST
    self.roll_boost = RollBoost(self.VM)
    self.plan_deg = 0.              # the plan this DRIVE follows, 0x082's frame: desired_deg, or its low-speed bound
    self.calls = 0                  # update() calls, for SenderCheck's counter rule

  def update(self, lat_active: bool, desired_deg: float, wheel_deg: float, v_ego_raw: float, fb: AngleFeedback,
             drive_rejected: bool, hands_on: bool = False, lkas_effective: float = 0.,
             driver_torque: float = 0., curvature: float | None = None, yaw_rate: float | None = None,
             roll: float | None = None) -> tuple[int, int]:
    """(mode, target in 0.1 deg) for this frame. wheel_deg is 0x082 as the panda measures it, openpilot's measured angle;
    desired_deg is in the same frame; driver_torque is 0x240 (carState steeringTorque), for the driver yield. The EPS closes
    its loop on THETA, so a DRIVE target is the plan plus the offset estimate (fb.meas_offset, THETA - 0x082, slewed); a
    STANDBY target is 0x082 itself, as the panda requires. hands_on: the sustained hand on the wheel (HandsOn, carstate's
    angle_hands_on), never carState.steeringPressed: it is what stops the monitors counting. curvature and yaw_rate:
    carControl's currentCurvature and angularVelocity z, for YawConsistency (None without a calibrated pose)."""
    if fb.thin:
      return super().update(lat_active, desired_deg, wheel_deg, v_ego_raw, fb, drive_rejected)
    self.calls += 1
    # on a firmware whose EPS owns the override: its report of the driver, borne out by 0x240 (EpsHand), in DRIVE only
    hand = self.eps_hand
    hand.update(fb, driver_torque, lat_active, self.drive, fb.fast["theta_deg"] - self.apply_angle_last if fb.fast is not None else 0.)
    if hand.lost or (fb.report_block_until_ns is not None and fb.report_unknown and lat_active and fb.fresh):
      # the report lost: no DRIVE and a steer fault, until the page is back and EPS_REPORT_BLOCK_S after (while the EPS is
      # being talked to: with lateral off there is no stream to miss it in, and the block runs out)
      fb.report_block_until_ns = fb.now_ns + int(EPS_REPORT_BLOCK_S * 1e9)
    elif fb.report_block_until_ns is not None and fb.now_ns >= fb.report_block_until_ns:
      fb.report_block_until_ns = None
    hands_on = hands_on or hand.pause
    if self.drive and hand.hand and fb.fast is not None:
      # (not after a report that went missing: nobody moved the wheel then)
      rate = min(get_max_angle_delta_vm(max(v_ego_raw, 1.), self.VM, AngleLimits), AngleLimits.ANGLE_LIMITS.MAX_ANGLE_RATE) / DT_CTRL
      wait = min(EPS_HANDBACK_BASE_S + abs(self.apply_angle_last - fb.fast["theta_deg"]) / rate, EPS_HANDBACK_MAX_S)
      self.handback_until_ns = fb.now_ns + int(wait * 1e9)
    handback = self.handback_until_ns is not None and fb.now_ns < self.handback_until_ns
    if self.roll_boost_on:
      # roll: carControl's orientationNED x, rad. The plan from here on is controlsd's plus the boost
      desired_deg += self.roll_boost.update(roll, v_ego_raw)
    fb.yaw.update(fb.now_ns, v_ego_raw, wheel_deg, hands_on, driver_torque, curvature, yaw_rate)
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
      # (a latch the torque does not bear out is judged as STEERING: EpsHand.latch_fault)
      steering = (fb.fast is not None and not hands_on and
                  (fb.fast["reason"] == Reason.STEERING or (fb.fast["reason"] == Reason.AUTHORITY_ZERO and hand.latch_fault)))
      if not steering:
        self.steering_since_ns = None
      elif self.steering_since_ns is None:
        self.steering_since_ns = fb.now_ns
      counting = (steering and fb.now_ns - self.drive_start_ns >= TRACK_HOLDOFF_S * 1e9 and
                  fb.now_ns - self.steering_since_ns >= TRACK_HOLDOFF_S * 1e9)
      tripped = self.track.update(counting, self.apply_angle_last,
                                  fb.fast["theta_deg"] if fb.fast else 0., lkas_effective, abs(driver_torque) >= HANDS_ON,
                                  hold=hand.hold, led=hand.led)
      # the wheel against the targets sent (TargetPlausibility): a trip refuses DRIVE through fb.steerable below
      limiting = fb.slow is not None and any(fb.slow[k] for k in ("rl_active", "d_sat", "stock_clip", "auth_clip", "tgt_clamp"))
      plaus_counting = (steering and fb.fresh and abs(driver_torque) < YIELD_BP[0] and self.driver_yield.share == 0.
                        and not hand.hold and not handback
                        and fb.now_ns - self.drive_start_ns >= PLAUS_ENGAGE_S * 1e9
                        and fb.now_ns - self.steering_since_ns >= TRACK_HOLDOFF_S * 1e9)
      fb.plaus.update(fb.now_ns, plaus_counting, wheel_deg + fb.meas_offset, v_ego_raw,
                      fb.loop_delay, PLAUS_TIERS.get(fb.firmware, PLAUS_TIERS_R5), limiting,
                      PLAUS_LIMIT_MAX_S if fb.eps_owns_override else None, TRACK_U_SIGN * lkas_effective)
    else:
      self.track.reset()
      self.steering_since_ns = None
      self.handback_until_ns = None
      fb.plaus.clear()
    if self.drive:
      # a CALL_GAP or STATE_FAULT frame ends DRIVE at once, inside the engage grace too (the EPS has disarmed)
      keep = lat_active and fb.steerable and not drive_rejected and not clamped and fb.eps_event is None and not tripped
      running = (fb.reason in DRIVE_REASONS or self.drive_frames < ENGAGE_GRACE_FRAMES
                 or fb.now_ns - self.drive_start_ns < ENGAGE_GRACE_S * 1e9)
      self.not_running = keep and not running
      if not (keep and running):
        self.drive = False
        self.yield_standby = False
        self.standby_frames = 0
        if clamped:
          self.clamp_block_ns = fb.now_ns
        if tripped:
          self.track_block_ns = fb.now_ns
          self.track_trips += 1
          carlog.warning({"event": "mazdaAngleEpsTracking", "tier": self.track.tier, "err_deg": round(self.track.err, 2),
                          "lkas_effective": self.track.u, "target_deg": round(self.apply_angle_last, 1), "v": round(v_ego_raw, 2),
                          "frames": self.track.frames, "wrong_frames": self.track.wrong_frames,
                          "unwind_frames": self.track.unwind_frames, "trips": self.track_trips})
        self.cause = (Cause.PANDA_REFUSED if drive_rejected else Cause.TARGET_CLAMP if clamped else
                      Cause.TRACKING if tripped else
                      Cause.NOT_RUNNING if self.not_running else fb.cause)
    elif (lat_active and fb.ready and fb.reason == Reason.NO_REQUEST and self.standby_frames >= STANDBY_HOLD_FRAMES
          and not drive_rejected and not clamp_hold and not track_hold and not fb.report_unknown
          and abs(wheel_deg) <= self.max_angle(v_ego_raw) - (YIELD_ERR_MIN_DEG if self.yield_standby else 0.)
          and abs(wheel_deg) <= (fb.eps_clamp_deg or 0.)):
      # Resume from the wheel: the first DRIVE target is exactly the last STANDBY target, which the EPS took
      # as its last accepted target and the panda holds as its last angle; the rate limits apply from there.
      self.drive = True
      self.yield_standby = False
      self.drive_frames = 1
      self.drive_start_ns = fb.now_ns
      self.resyncing = False
      self.driver_yield.reset()
      self.cause = Cause.NONE
      # the fade is as long as the gap between the plan and the wheel needs (engage_fade_s), here and on the frames after
      self.plan_deg = desired_deg
      self.low_speed.reset()
      self.fade_cap_s = ENGAGE_FADE_S
      if self.last_drive is not None:
        last_ns, run, ref = self.last_drive
        gap_s = (fb.now_ns - last_ns) * 1e-9
        if 0. < gap_s <= RESUME_WINDOW_S and (run, ref) == (fb.restarts, fb.ref_losses):
          self.fade_cap_s = min(self.fade_cap_s, max(ENGAGE_FADE_S * gap_s / RESUME_WINDOW_S, ENGAGE_FADE_MIN_S))
          self.resumes += 1
      self.fade_s = min(self.fade_cap_s, engage_fade_s(self.plan_deg + fb.meas_offset - self.standby_target / DEG_TO_CAN, v_ego_raw))
      self.apply_angle_last = self.standby_target / DEG_TO_CAN
      self.output_deg = self.apply_angle_last - fb.meas_offset
      self.last_drive = (fb.now_ns, fb.restarts, fb.ref_losses)
      fb.plaus.add_sent(fb.now_ns, self.apply_angle_last)
      fb.sender_check.expect = {"mode": MODE_DRIVE, "target": self.standby_target, "plan": None, "step": 0.}
      return MODE_DRIVE, self.standby_target

    if self.drive:
      # While the EPS's override law holds the gain at zero (AUTHORITY_ZERO) it accepts any target and pins its
      # reference to the wheel; it closes whatever gap is left when the law lets go (review F6, Honda's sender).
      # So the target follows the EPS's own angle, THETA, under the same limits, and on the release the plan
      # takes over from there, under the same limits again.
      # Not on a firmware whose EPS owns the override: there reason 7 is its backstop latch (or the first tick of an
      # engage), the EPS ramps its own gain back when the driver lets go, and the target stays the plan throughout, so
      # nothing steps on the return and openpilot's "limited" flag (the target against the plan) stays clear.
      self.resyncing = fb.reason == Reason.AUTHORITY_ZERO and not fb.eps_owns_override
      # (the wire is THETA's frame: the plan plus the offset estimate)
      theta = fb.fast["theta_deg"]
      start = self.standby_target / DEG_TO_CAN
      # (switched on only) below modeld's speed floor the plan is not followed toward centre on the floor's account
      # (LowSpeedPlan); it starts over while the driver has the wheel
      if self.low_speed_hold and not self.resyncing:
        self.plan_deg = self.low_speed.update(self.plan_deg, desired_deg, v_ego_raw)
      else:
        self.plan_deg = desired_deg
        self.low_speed.reset()
      elapsed_s = (fb.now_ns - self.drive_start_ns) * 1e-9
      if elapsed_s < self.fade_s:
        # controlsd is still ramping the plan away from the wheel: the fade the gap needs now, never shorter than before
        self.fade_s = min(self.fade_cap_s, max(self.fade_s, engage_fade_s(self.plan_deg + fb.meas_offset - start, v_ego_raw)))
      plan = start + smoothstep(elapsed_s / self.fade_s) * (self.plan_deg + fb.meas_offset - start)
      # the driver yield follows the driver's torque against the plan in every DRIVE frame, AUTHORITY_ZERO included, so a
      # driver still on the wheel when the EPS's law lets go is handed the plan back through its release, not at once.
      # Not on a firmware whose EPS owns the override (EPS_OVERRIDE_FIRMWARES): there the plan goes out as it is
      if fb.eps_owns_override:
        self.driver_yield.reset()
      else:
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
      limited = float(np.clip(want, -ceiling, ceiling))
      # A driver steering against the plan with the wheel past the ceiling: clipped there, the yield's target would be
      # the ceiling, not the wheel, and the EPS would push the wheel back toward it at full gain. No target the panda
      # takes lets go there, so DRIVE ends and STANDBY at the wheel hands the wheel over; the resume from the wheel brings
      # DRIVE back once it is inside the ceiling again. (AUTHORITY_ZERO is left out: the EPS's gain is zero there.)
      yield_past_ceiling = self.driver_yield.share > 0. and not self.resyncing and abs(limited - theta) > abs(want - theta)
      want = limited
      step = min(get_max_angle_delta_vm(v, self.VM, AngleLimits), AngleLimits.ANGLE_LIMITS.MAX_ANGLE_RATE)
      angle = rate_limit(want, self.apply_angle_last, -step, step)
      # on the 0.1 deg grid the panda sees, so the next step is measured from what went out (the panda's 2.5 deg
      # cap is exact: a float step of 2.5 must never round to 26 counts)
      target = int(np.clip(round(angle * DEG_TO_CAN), -PANDA_MAX_ANGLE, PANDA_MAX_ANGLE))
      # The panda also checks the ceiling itself on every frame (steer_angle_cmd_checks_vm), at its slowest recent speed
      # less 1 m/s, so at or above eps_clamp_vm(v) of the speed here; while walking down, the target is above this side's
      # ceiling but far below that one. Only a ceiling falling by more than that margin in one frame could put both rules
      # out of reach at once: then STANDBY at the wheel, which the panda always takes, never a frame it refuses.
      if abs(target) <= eps_clamp_vm(v) * DEG_TO_CAN and not yield_past_ceiling:
        self.apply_angle_last = target / DEG_TO_CAN
        self.output_deg = self.apply_angle_last - fb.meas_offset
        self.drive_frames += 1
        self.last_drive = (fb.now_ns, fb.restarts, fb.ref_losses)
        fb.plaus.add_sent(fb.now_ns, self.apply_angle_last)
        # the plan recomputed from the inputs alone, where the target must follow it (past the fade, no yield, no resync)
        plain = (fb.now_ns - self.drive_start_ns >= self.fade_s * 1e9 and self.driver_yield.share == 0. and not self.resyncing)
        fb.sender_check.expect = {"mode": MODE_DRIVE, "target": target, "step": step,
                                  "plan": float(np.clip(self.plan_deg + fb.meas_offset, -ceiling, ceiling)) if plain else None}
        return MODE_DRIVE, target
      self.drive = False
      self.standby_frames = 0
      self.cause = Cause.NONE if yield_past_ceiling else Cause.PANDA_REFUSED
      self.yield_standby = yield_past_ceiling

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
    fb.plaus.clear()
    fb.sender_check.expect = {"mode": MODE_STANDBY, "target": self.standby_target, "plan": None, "step": 0.}
    return MODE_STANDBY, self.standby_target

  def check_wire(self, fb: AngleFeedback, dat: bytes) -> None:
    """The 0x243 the controller packed this frame, decoded, against what update() returned (SenderCheck). Not on a pair in
    THIN_FIRMWARES: the panda and the EPS check the frame, as on the other angle cars."""
    if not fb.thin:
      fb.sender_check.check(fb.now_ns, decode_m1(dat), self.calls)
