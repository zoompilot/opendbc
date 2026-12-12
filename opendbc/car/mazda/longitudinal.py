"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import numpy as np

from opendbc.car import DT_CTRL, rate_limit
from opendbc.car.mazda.values import CarControllerParams

# Stock body-latched releases use a RESUME_UNLATCHING pulse of 9 wire frames, the latched-family mode.
RESUME_UNLATCH_LATCHED_FRAMES = int(0.18 / DT_CTRL)
# Retry one unanswered body-latched release after this, the body still holding, then return control to the plan.
RESUME_REPULSE_FRAMES = int(1.0 / DT_CTRL)
# Debounce movement requests before releasing a standstill hold.
RELEASE_DEBOUNCE_FRAMES = int(0.2 / DT_CTRL)
# A plan above RELEASE_FIRM_ACCEL is a firm request to move and fills the debounce in
# RELEASE_FIRM_FRAMES instead. Of 26
# standstill blips across 683 alpha-long segments, all but one peaked at or under 0.25; that one
# (0.47) lasted 1.4 s and the debounce releases it anyway. Real launches ramp through 0.3 at a
# median 0.3 s, so this mainly speeds step requests.
RELEASE_FIRM_ACCEL = 0.3  # m/s^2
RELEASE_FIRM_FRAMES = int(0.05 / DT_CTRL)
# Arriving at a stop, the e2e plan drifts up to +0.11 for up to 0.4 s before its shouldStop lands,
# always starting within 0.2 s of standstill. For RELEASE_SETTLE_FRAMES of standstill a hold opens
# only above RELEASE_ACCEL; after that any sustained positive plan is a request to move, since a
# gentle drive-off behind a creeping lead can peak at +0.11 (routes 4a3fe2b0e8aec968/0000006e,
# 00000100 t+613). Keying this off longControlState instead releases on three arrival blips.
RELEASE_SETTLE_FRAMES = int(1.0 / DT_CTRL)
RELEASE_ACCEL = 0.25  # m/s^2
# Under this the stop is the body's to make, as stock MRCC makes it: its radar raises STOPPING at
# 0.49-0.55 m/s. openpilot's own stopping state starts at 0.3 m/s, and below about that the PCM
# cannot brake a crawl, so the car coasted at 0.3 m/s on -1.0 until the body took the hold
# (route 7c735af5fce56485/00000224 t+922). Under it a braking plan holds, and a hold already
# asserted stays until the plan or driver asks to move: openpilot leaving its stopping state
# while still rolling dropped STOPPING, the body let go (HOLD_STATE 5) and the car crept on
# (00000224 t+925.7, 0000025e t+1881.8).
STOP_SPEED = 0.5  # m/s
# The still-stopped breakaway ramp gives up after this.
BREAKAWAY_FRAMES = int(3.0 / DT_CTRL)
# Stock's release ramp holds for this long; every stock release pulse falls inside it.
RELEASE_SHAPE_FRAMES = int(0.2 / DT_CTRL)
# Frames the brake release may hold the command above the plan.
BRAKE_RELEASE_FRAMES = int(CarControllerParams.ACCEL_BRAKE_RELEASE_T / DT_CTRL)
BRAKE_RELEASE_FRAMES_RACE = int(CarControllerParams.ACCEL_BRAKE_RELEASE_T_RACE / DT_CTRL)
# Radar teardown's dash lead icon: leadVisible toggles 2.3 times a minute while moving, half its runs
# under 0.6 s, mostly on a marginal lead past 100 m. Showing it after 0.5 s and dropping it after
# 1.0 s leaves under one change a minute (routes 25e-2c1, 4a3fe2b0e8aec968/0000006e).
LEAD_SHOW_FRAMES = int(0.5 / DT_CTRL)
LEAD_HIDE_FRAMES = int(1.0 / DT_CTRL)


class LeadIcon:
  """The dash lead icon under the radar teardown: leadVisible once it has held long enough to stop it flickering."""

  def __init__(self):
    self.shown = False
    self.frames = 0

  def update(self, lead_visible: bool) -> bool:
    self.frames = self.frames + 1 if lead_visible != self.shown else 0
    if self.frames >= (LEAD_SHOW_FRAMES if lead_visible else LEAD_HIDE_FRAMES):
      self.shown = lead_visible
      self.frames = 0
    return self.shown


class StandstillHold:
  """Hold the car until the plan or driver requests movement.

  The plan supplies the hold command. It relaxes when the body ECU takes brake ownership,
  matching the stock stop-and-go sequence. Under the radar race the live radar never asks for the
  hold at a stop it did not plan, and without STOPPING the body gives the stop up about 2.7 s in
  and the car drops out of cruise (route 98673c0899e64dff/00000189, 2026-12-09). So openpilot's
  request carries the stop bits and the panda puts them in the race frame (mazda_race_build).

  Below STOP_SPEED the stop is committed: a braking plan holds, and a hold already asserted stays
  through openpilot's state flapping until the plan or the driver asks to move.

  At a stop the radar did plan, its STOPPING owns the hold (radar_hold) and this one stands by:
  no bits, no pulse, only the plan's release debounce keeps running. The stop is then held or
  released on the frame the radar lets go, instead of being held again for a fresh debounce
  while the plan already asks to move.
  """

  def __init__(self, commit_stop: bool = True):
    # The committed stop under STOP_SPEED is the race's; the radar teardown holds as develop does.
    self.commit_stop = commit_stop
    self._reset()

  def _reset(self):
    self.holding = False
    self.car_has_hold = False
    self.unlatch_frames = 0
    self.release_frames = 0
    self.latched_release = False
    self.just_released = False
    self.latched_frames = 0  # frames waiting for the body ECU to release its hold
    self.repulsed = False
    self.standstill_frames = 0

  def update(self, long_engaged: bool, stopping: bool, standstill: bool,
             plan_accel: float, body_hold: bool, gas_pressed: bool, v_ego: float, radar_hold: bool = False) -> None:
    self.just_released = False
    if not long_engaged:
      self._reset()
      return

    was_holding = self.holding
    self.standstill_frames = self.standstill_frames + 1 if standstill else 0
    # Debounce plan movement requests: opening a hold just after arriving takes RELEASE_ACCEL,
    # otherwise any positive plan. A firm plan fills the debounce faster, except inside a running
    # pulse, where the full debounce outlasts the pulse so a second release cannot fire within it.
    # Driver throttle releases the hold immediately.
    settling = self.standstill_frames <= RELEASE_SETTLE_FRAMES
    # Arriving under the radar's hold settles like arriving under our own.
    release_accel = RELEASE_ACCEL if (was_holding or radar_hold) and settling else 0.
    firm = plan_accel > RELEASE_FIRM_ACCEL and self.unlatch_frames == 0
    step = RELEASE_DEBOUNCE_FRAMES // RELEASE_FIRM_FRAMES if firm else 1
    self.release_frames = self.release_frames + step if plan_accel > release_accel else 0
    plan_wants_go = self.release_frames >= RELEASE_DEBOUNCE_FRAMES
    if radar_hold:
      # The radar's hold: its bits and command are on the wire, and ending it is the radar's.
      standstill_frames, release_frames = self.standstill_frames, self.release_frames
      self._reset()
      self.standstill_frames, self.release_frames = standstill_frames, release_frames
      return
    # Keep STOPPING off once the plan or driver requests acceleration.
    release = gas_pressed or plan_wants_go
    committed = self.commit_stop and v_ego < STOP_SPEED and (was_holding or plan_accel < 0.)
    self.holding = not release and (stopping or standstill or committed)

    if self.unlatch_frames > 0:
      self.unlatch_frames -= 1
    # Send one unlatch pulse per plan-driven body-latched release. Throttle releases use none.
    if was_holding and not self.holding and standstill and not gas_pressed and self.unlatch_frames == 0:
      # The previous frame records whether the body owned a hold that must be unlatched.
      self.latched_release = self.car_has_hold
      if self.latched_release:
        self.unlatch_frames = RESUME_UNLATCH_LATCHED_FRAMES
      self.just_released = True
      self.latched_frames = 0
      self.repulsed = False

    # Retry one unanswered body-latched release so a positive plan cannot remain blocked.
    if self.latched_release and not self.holding and standstill and body_hold and not gas_pressed:
      self.latched_frames += 1
      if self.latched_frames >= RESUME_REPULSE_FRAMES and not self.repulsed and self.unlatch_frames == 0:
        self.unlatch_frames = RESUME_UNLATCH_LATCHED_FRAMES
        self.repulsed = True
    else:
      self.latched_frames = 0

    # Body ownership is valid only while the controller still requests a hold.
    self.car_has_hold = self.holding and standstill and body_hold

  @property
  def acc_active_2(self) -> bool:
    # Radar teardown's CRZ_CTRL: stock clears ACC_ACTIVE_2 when the command relaxes.
    return not self.car_has_hold

  @property
  def stop_bits(self) -> bool:
    # Keep STOPPING and RESUME_UNLATCHING mutually exclusive, including during a re-hold.
    return self.holding and not self.car_has_hold and self.unlatch_frames == 0

  @property
  def resume_unlatching(self) -> bool:
    return self.unlatch_frames > 0


class AccelShaper:
  """openpilot's accel request between the plan and the panda's race slot, shaped like stock MRCC's.

  A hold's release ramps up from the relaxed command, with a bounded breakaway while the car is
  still stopped. Otherwise the plan is slew-limited, and positive commands are capped by a
  ceiling and build rate keyed on speed and lift at stock's rate. A plan that is done braking
  walks the command up until the DSC lets go, because until then the PCM keeps the engine at fuel
  cut and the car coasts whatever the command says. Under the race that walk stops at the DSC's
  release point for the speed, and the command drops back to the plan the frame the DSC lets go, since
  the PCM gives the engine its torque back at once. The standstill hold's own commands come last.
  accel_last is the command the PCM had the frame before: ours while racing, the radar's otherwise,
  so a takeover starts from where the radar left the car.
  """

  def __init__(self, race: bool = False):
    self.race = race
    # The race lets a stop go at stock's ramp throughout; the teardown climbs faster once past stock's release frames.
    self.breakaway_ramp = CarControllerParams.ACCEL_RELEASE_RAMP if race else CarControllerParams.ACCEL_BREAKAWAY_RAMP
    # The brake release's ceiling: by speed under the race, the teardown's fixed one at any speed.
    self.brake_release_top = (CarControllerParams.ACCEL_BRAKE_RELEASE_BP, CarControllerParams.ACCEL_BRAKE_RELEASE_V) if race else \
                             ([0.], [CarControllerParams.ACCEL_BRAKE_RELEASE_MAX])
    self.brake_release_bound = BRAKE_RELEASE_FRAMES_RACE if race else BRAKE_RELEASE_FRAMES
    self.release_ramp: float | None = None
    self.breakaway_frames = 0
    self.brake_release_frames = 0
    # Race: the command the brake release lifted last frame, which the plan's own shaping continues from.
    self.brake_release_base: float | None = None

  def update(self, long_active: bool, plan_accel: float, accel_last: float, sm: StandstillHold,
             standstill: bool, body_hold: bool, v_ego: float, friction_braking: bool = False) -> float:
    # Each release is one bounded attempt, so a DSC that keeps braking is not leaned on.
    if not (friction_braking and long_active) or plan_accel < 0.:
      self.brake_release_frames = 0
    if sm.just_released:
      # Never-latched stops relax in one frame; latched holds ramp from the relaxed command.
      self.release_ramp = CarControllerParams.ACCEL_HOLD_LATCHED if sm.latched_release else \
                          CarControllerParams.ACCEL_RELEASE_BAND
    elif sm.holding or not long_active:
      # Re-holds and driver overrides terminate the release ramp.
      self.release_ramp = None

    # Shape the plan as if the brake release had never lifted the command, so it ends in one frame.
    base_last = accel_last if self.brake_release_base is None else min(accel_last, self.brake_release_base)
    self.brake_release_base = None

    accel = 0.
    if long_active:
      accel = float(np.clip(plan_accel, CarControllerParams.ACCEL_MIN, CarControllerParams.ACCEL_MAX))
      # Continue a bounded release ramp while stopped because the plan may not break static hold.
      if self.release_ramp is None or not standstill:
        self.breakaway_frames = 0
      else:
        self.breakaway_frames += 1
      breakaway = standstill and self.breakaway_frames <= BREAKAWAY_FRAMES
      # Bound breakaway by stock authority and by the plan-relative margin.
      ramp_ceiling = max(accel, min(CarControllerParams.ACCEL_BREAKAWAY_MAX,
                                    accel + CarControllerParams.ACCEL_BREAKAWAY_OVERSHOOT))
      if self.release_ramp is not None and (self.release_ramp < accel or breakaway):
        # The release ramp owns the command until it reaches the plan. Body-latched holds remain
        # at the relaxed command until the body lets go.
        accel = self.release_ramp
        if not (sm.latched_release and body_hold):
          quick = breakaway and self.breakaway_frames > RELEASE_SHAPE_FRAMES
          ramp = self.breakaway_ramp if quick else CarControllerParams.ACCEL_RELEASE_RAMP
          if sm.resume_unlatching:
            # Stay under the pulse's clamp so the command cannot step up when it lifts.
            ramp_ceiling = min(ramp_ceiling, CarControllerParams.ACCEL_RESUME_PULSE_MAX)
          # Follow a falling plan ceiling at the winddown limit.
          self.release_ramp = rate_limit(ramp_ceiling, self.release_ramp, CarControllerParams.ACCEL_WINDDOWN_LIMIT, ramp * DT_CTRL)
      else:
        self.release_ramp = None
        # Track overrides in accel_last so control resumes through the slew limiter.
        accel = rate_limit(accel, base_last, CarControllerParams.ACCEL_WINDDOWN_LIMIT,
                           CarControllerParams.ACCEL_WINDUP_LIMIT)
        if accel > 0.:
          # Cap positive commands by speed: ceiling and build rate.
          ceiling = float(np.interp(v_ego, CarControllerParams.ACCEL_CEILING_BP, CarControllerParams.ACCEL_CEILING_V))
          build = float(np.interp(v_ego, CarControllerParams.ACCEL_BUILD_BP, CarControllerParams.ACCEL_BUILD_V)) * DT_CTRL
          accel = min(accel, ceiling, max(base_last, 0.) + build)
        if base_last > 0. and plan_accel >= 0.:
          # Lift the throttle at stock's rate; a brake request bypasses this above.
          accel = max(accel, base_last + CarControllerParams.ACCEL_LIFT_LIMIT * DT_CTRL)
        if friction_braking and plan_accel >= 0. and not standstill and self.brake_release_frames < self.brake_release_bound:
          # The plan is done braking but the DSC is not: cross the PCM's release threshold.
          self.brake_release_frames += 1
          top = float(np.interp(v_ego, *self.brake_release_top))
          lifted = min(accel_last + CarControllerParams.ACCEL_BRAKE_RELEASE_RAMP * DT_CTRL, top)
          if self.race and lifted > accel:
            self.brake_release_base = accel
          accel = max(accel, lifted)
      if sm.car_has_hold:
        # Stop requesting brake hold after the body ECU takes ownership.
        accel = CarControllerParams.ACCEL_HOLD_LATCHED
      elif sm.holding:
        # Freeze the braking command while STOPPING is asserted.
        accel = min(accel, 0.) if plan_accel <= 0. else min(accel_last, 0.)
      if sm.resume_unlatching:
        # Bound the latched release pulse to stock's command range.
        accel = min(max(accel, CarControllerParams.ACCEL_HOLD_LATCHED),
                    CarControllerParams.ACCEL_RESUME_PULSE_MAX)
    return accel
