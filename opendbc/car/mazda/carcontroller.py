from collections import deque
from types import SimpleNamespace

import numpy as np

from opendbc.can import CANPacker
from opendbc.car import Bus, DT_CTRL, rate_limit, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.lateral import apply_driver_steer_torque_limits
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.mazda import eps_model, mazdacan
from opendbc.car.mazda.angle import AngleSender
from opendbc.car.mazda.longitudinal import AccelShaper, GasTapStop, LeadIcon, StandstillHold
from opendbc.car.mazda.radar_session import RadarSessionManager, RadarSessionState
from opendbc.car.mazda.values import CarControllerParams, Buttons, MazdaFlags, radar_race, radar_teardown

from opendbc.sunnypilot.car.mazda.icbm import IntelligentCruiseButtonManagementInterface
from opendbc.sunnypilot.car.mazda.mads import MadsCarController
from opendbc.sunnypilot.car.stock_ecu import StockEcuState

VisualAlert = structs.CarControl.HUDControl.VisualAlert
# The alert frame's cadence.
HUD_ALERT_FRAMES = 50
# Radar teardown: the stand-in radar frames go to both consumers; panda does not forward locally generated frames.
LONG_BUSES = (0, 2)
CANCEL_SETTLE_FRAMES = int(CarControllerParams.CANCEL_SETTLE_T / DT_CTRL)
# The dash hands-on-wheel frame waits this long after lateral or cruise comes on: the driver is
# on the button, and the EPS-standby banner (1.8 s) can outlive the block that raised it.
DASH_STEER_WARNING_QUIET_FRAMES = int(2.0 / DT_CTRL)


class DashSteerWarning:
  """When the steerRequired alert also reaches the car's own dash.

  The device alert is the primary channel and is never touched here. The dash frame (the
  hands-on-wheel code in CAM_LANEINFO, see mazdacan.create_alert_command) mirrors the alert
  only while openpilot is steering, which keeps it off the dash at a standstill and through an
  EPS block; never inside the quiet window after lateral or cruise comes on; and, once the
  driver cancels or touches the brake while the alert is up, not again until the alert clears.
  The cluster chimes on the frame, so each rule is one chime less at a moment the driver is
  already acting.
  """

  def __init__(self):
    self.lat_active_prev = False
    self.enabled_prev = False
    self.brake_prev = False
    self.quiet_until = 0
    self.held = False

  def update(self, frame: int, steer_required: bool, lat_active: bool, enabled: bool, brake_pressed: bool) -> bool:
    if (lat_active and not self.lat_active_prev) or (enabled and not self.enabled_prev):
      self.quiet_until = frame + DASH_STEER_WARNING_QUIET_FRAMES
    if steer_required and ((self.enabled_prev and not enabled) or brake_pressed != self.brake_prev):
      self.held = True
    if not steer_required:
      self.held = False
    self.lat_active_prev, self.enabled_prev, self.brake_prev = lat_active, enabled, brake_pressed
    return steer_required and lat_active and not self.held and frame >= self.quiet_until
LongCtrlState = structs.CarControl.Actuators.LongControlState


class CarController(CarControllerBase, IntelligentCruiseButtonManagementInterface, MadsCarController):
  def __init__(self, dbc_names, CP, CP_SP):
    CarControllerBase.__init__(self, dbc_names, CP, CP_SP)
    IntelligentCruiseButtonManagementInterface.__init__(self, CP, CP_SP)
    MadsCarController.__init__(self)
    self.params = CarControllerParams(CP)
    # apply_driver_steer_torque_limits' view of the params, with this frame's request steps
    self.request_limits = SimpleNamespace(STEER_DELTA_UP=self.params.STEER_DELTA_UP, STEER_DELTA_DOWN=self.params.STEER_DELTA_DOWN,
                                          STEER_DRIVER_ALLOWANCE=self.params.STEER_DRIVER_ALLOWANCE,
                                          STEER_DRIVER_FACTOR=self.params.STEER_DRIVER_FACTOR,
                                          STEER_DRIVER_MULTIPLIER=self.params.STEER_DRIVER_MULTIPLIER)
    self.apply_torque_last = 0
    # the torque the last request commands, settled: the slew's reference. Faded only while the
    # request is making up the fade-in, so a block's fade-out never shrinks the command itself.
    self.command_last = 0.
    self.fade = eps_model.FadeEstimate(DT_CTRL)
    self.driver_torque_samples: deque[float] = deque(maxlen=self.params.STEER_DRIVER_SAMPLES)
    self.packer = CANPacker(dbc_names[Bus.pt])
    self.cancel_counter = 0
    self.long_counter = 0
    self.accel_shaper = AccelShaper(race=radar_race(CP))
    self.standstill_hold = StandstillHold(commit_stop=not radar_teardown(CP))
    self.gas_tap_stop = GasTapStop()
    self.accel_last = 0.
    self.dash_steer_warning = DashSteerWarning()
    # Radar teardown (MazdaFlags.RADAR_TEARDOWN): the radar's UDS session and the frames that stand in for it.
    self.radar_teardown = radar_teardown(CP)
    self.radar_race = radar_race(CP)
    # the race before the panda has measured the PCM's read: the driver's view of it, and the requests sent
    self.race_ecu_state = StockEcuState.NOT_NEEDED
    self.race_read_requests = 0
    self.g46l = bool(CP.flags & MazdaFlags.G46L_RADAR)
    self.radar_counter = 0
    self.radar_session = RadarSessionManager()
    self.lead_icon = LeadIcon()
    self.dash_warning_on_bus = False
    # The angle EPS (angle.py): 0x243 carries M1 angle frames only, never a torque request.
    self.angle_sender = AngleSender() if CP.flags & MazdaFlags.ANGLE_EPS else None

  def update(self, CC, CC_SP, CS, now_nanos):
    CS.update_mads_feedback(CC, CC_SP)
    can_sends = []

    apply_torque = 0

    self.driver_torque_samples.append(CS.out.steeringTorque)
    if CS.lkas_rejected:
      # The panda reports every 0x243 it refused back on the can stream (src 192). A rejection
      # zeroes its rate-limit reference, so a controller that keeps ramping is refused on every
      # later frame and the EPS loses its stream: LKAS_FAULT about 0.6 s in, the camera fault
      # 5.3 s after that, neither clearing before the next ignition cycle. Only a command
      # within one step of zero is accepted next, so the ramp restarts there. A nonzero stream
      # refused because the panda's lateral is not armed becomes a one-step sawtooth instead of
      # a blind ramp to the rail; the camera's own 0x243 is forwarded meanwhile. See
      # docs/zoompilot/mazda-lateral.md, "LKAS_FAULT".
      self.apply_torque_last = 0
      self.command_last = 0.

    speed_kph = CS.eps_speed * CV.MS_TO_KPH
    fade = self.fade.update(not CS.lkas_blocked)
    # Through the fade-in after each re-arm the EPS scales its output down; the request makes that
    # up. Not through the fade-out: that is the EPS letting go.
    boosting = CC.latActive and not CS.lkas_blocked and 0. < fade < 1.
    if CC.latActive:
      # The delivered torque wanted, inside the EPS's ceiling and at its slew, so the command
      # never asks for what the EPS will not apply or leads what it does. eps_model.py.
      ceiling = eps_model.ceiling(speed_kph)
      delivered = float(np.clip(CC.actuators.torque * self.params.STEER_MAX, -ceiling, ceiling))

      # Yield a share of the command to a driver pushing against it.
      driver_opposing = -np.sign(delivered) * CS.out.steeringTorque
      delivered *= float(np.interp(driver_opposing, self.params.STEER_OVERRIDE_BP, self.params.STEER_OVERRIDE_V))
      delivered = rate_limit(delivered, self.command_last, -self.params.EPS_SLEW, self.params.EPS_SLEW)

      # Never boosted past the map's knee: above it the request moves 3.6 counts per delivered
      # count and the panda's 10 a frame could not come back down as the fade rises, overshooting.
      if boosting:
        top = max(eps_model.linear_limit(speed_kph), abs(delivered))
        delivered = float(np.clip(delivered / fade, -top, top))
      new_torque = int(round(eps_model.request_for(delivered, speed_kph)))

      # Use the worst sample plus margin to stay inside panda's fresher driver-torque envelope.
      if new_torque >= 0:
        driver_torque = min(self.driver_torque_samples) - self.params.STEER_DRIVER_MARGIN
      else:
        driver_torque = max(self.driver_torque_samples) + self.params.STEER_DRIVER_MARGIN

      # the request's step: wider where it crosses the map's flat zone, as the panda allows
      self.request_limits.STEER_DELTA_UP, self.request_limits.STEER_DELTA_DOWN = self.params.request_deltas(self.apply_torque_last)
      apply_torque = apply_driver_steer_torque_limits(new_torque, self.apply_torque_last, driver_torque,
                                                      self.request_limits, self.params.EPS_STEER_MAX)

    # Exactly zero until the EPS first applies torque: its start-up check faults on anything else.
    if CS.steer_startup_hold:
      apply_torque = 0
    # an angle EPS gets zero torque from this side, whatever the request above came to
    if self.angle_sender is not None:
      apply_torque = 0

    # Under the radar teardown, do not cancel a stock MRCC engagement while the stock radar still owns the bus.
    stock_mrcc_owns_cruise = self.radar_teardown and not CS.radar_was_silenced
    # Under the race a disengage of openpilot's own (a fault, a lockout) does not cancel while the cruise
    # brake is on: the radar takes the PCM back and finishes the stop, where a cancel left the car coasting.
    braking_through = self.radar_race and CS.friction_braking
    if CC.cruiseControl.cancel and not stock_mrcc_owns_cruise and not braking_through:
      # A CANCEL landing with cruise already off is the stock main-off. The car answers its own
      # cancels (brake, the wheel button) 60 to 90 ms after openpilot disengages on them, and the
      # request falls with cruise; upstream waited 70 ms for the brake only. Wait it out for all.
      self.cancel_counter = self.cancel_counter + 1
      if self.frame % 10 == 0 and self.cancel_counter >= CANCEL_SETTLE_FRAMES:
        # Cancel Stock ACC if it's enabled while OP is disengaged
        # Send at a rate of 10hz until we sync with stock ACC state
        can_sends.append(mazdacan.create_button_cmd(self.packer, self.CP, CS.crz_btns_counter, Buttons.CANCEL))
    else:
      self.cancel_counter = 0
      # RES releases the standstill hold, which stock MRCC owns under stock longitudinal and the radar
      # race (there the panda keeps the radar's command while it holds). Under the radar teardown the
      # hold is released in-protocol and ICBM owns CRZ_BTNS.
      if CC.cruiseControl.resume and not self.radar_teardown and self.frame % 5 == 0:
        can_sends.append(mazdacan.create_button_cmd(self.packer, self.CP, CS.crz_btns_counter, Buttons.RESUME))

    can_sends.extend(self.update_mrcc_cleanup(CC, CC_SP, CS, self.handback_active))

    self.apply_torque_last = apply_torque
    settled = eps_model.steady_delivered(apply_torque, speed_kph)
    self.command_last = settled * fade if boosting else settled

    if self.radar_teardown:
      can_sends.extend(self.update_teardown(CC, CC_SP, CS))
    elif self.CP.openpilotLongitudinalControl:
      can_sends.extend(self.update_longitudinal(CC, CC_SP, CS))

    can_sends.extend(self.update_hud(CC, CC_SP, CS))

    # send steering command
    if self.angle_sender is None:
      can_sends.append(mazdacan.create_steering_control(self.packer, self.CP,
                                                        self.frame, apply_torque, CS.cam_lkas))
    else:
      mode, angle_target = self.angle_sender.update(CC.latActive, CC.actuators.steeringAngleDeg, CS.sas_deg,
                                                    CS.eps_speed, CS.angle_fb, CS.angle_drive_rejected > 0)
      can_sends.append(mazdacan.create_angle_control(self.packer, self.frame, mode, angle_target))

    # Suppress ICBM while cancel/resume is active or the MRCC cleanup owns CRZ_BTNS:
    # the wheel's press pattern owns the counter stream until release.
    icbm_suppress = (CC.cruiseControl.cancel or CC.cruiseControl.resume or CS.cancel_button == 1 or
                     self.mrcc_undo_pending or CS.tja_button == 1)
    if not icbm_suppress:
      can_sends.extend(IntelligentCruiseButtonManagementInterface.update_icbm(self, CC_SP, CS, self.packer, self.frame, self.last_button_frame))

    new_actuators = CC.actuators.as_builder()
    # what the EPS applies for this request, settled, with its fade
    new_actuators.torque = settled * fade / self.params.STEER_MAX
    new_actuators.torqueOutputCan = apply_torque
    if self.angle_sender is not None:
      # the angle EPS closes its own loop: what it delivers (0x241), on the same scale, while it steers, so the
      # torque bar's rail (EPS_CEILING_LOOKUP / STEER_MAX) shows the share of its ceiling in use
      new_actuators.torque = CS.lkas_effective / self.params.STEER_MAX if self.angle_sender.drive else 0.
      # the angle sent, in openpilot's frame (0x082's, the plan's): in DRIVE the target on the wire, in STANDBY the wheel
      new_actuators.steeringAngleDeg = self.angle_sender.output_deg
    # Report the command sent on the wire after clipping, holds, slew, and overrides.
    new_actuators.accel = self.accel_last

    self.frame += 1
    return new_actuators, can_sends

  def update_hud(self, CC, CC_SP, CS):
    """The alert frame at 2 Hz, mirroring the camera's own HUD state.

    The hands-on-wheel warning is the steerRequired alert above the LKAS speed floor on a car
    with the head-up display, as DashSteerWarning lets it through. The MADS white wheel rides
    the same frame.
    """
    visual_alert = CC.hudControl.visualAlert
    steer_required = visual_alert == VisualAlert.steerRequired
    # TODO: find a way to silence audible warnings so we can add more hud alerts
    steer_required = steer_required and CS.lkas_allowed_speed and CS.hud_fitted
    steer_required = self.dash_steer_warning.update(self.frame, steer_required, CC.latActive, CC.enabled,
                                                    CS.out.brakePressed)
    white = self.update_white_hud(CC, CC_SP, CS, self.handback_active)

    # Preserve the normal 2 Hz cadence; the exception is the immediate withdraw of anything
    # the last frame asserted.
    withdraw_now = (self.mads_white_hud_on_bus and not white) or (self.dash_warning_on_bus and not steer_required)
    if self.frame % HUD_ALERT_FRAMES == 0 or withdraw_now:
      alert = mazdacan.create_alert_command(self.packer, CS.cam_laneinfo, visual_alert == VisualAlert.ldw, steer_required)
      self.dash_warning_on_bus = steer_required
      return [self.white_hud_frame(CS, alert, white)]
    return []

  @property
  def handback_active(self) -> bool:
    """The radar teardown's ordered hand-back is under way or done (MADS cleanup and the white wheel wait it out)."""
    return self.radar_teardown and self.radar_session.handback_active

  @property
  def stock_ecu_state(self):
    """The stock ECU transition contract (opendbc/sunnypilot/car/stock_ecu.py): card reads this one
    name and nothing brand-specific. NOT_NEEDED unless the radar teardown silences the radar, or the radar
    race still has the PCM's read to measure (update_longitudinal)."""
    return self.radar_session.status if self.radar_teardown else self.race_ecu_state

  @property
  def stock_ecu_silenced(self) -> bool:
    """Whether that state is about a silenced ECU, which a hand-back has to bring back. The race silences nothing."""
    return self.radar_teardown

  def update_teardown(self, CC, CC_SP, CS):
    """Radar teardown: silence the radar over UDS (radar_session.py) and stand in for it on both sides
    of the harness: CRZ_INFO with openpilot's accel and the standstill bits, CRZ_CTRL with the
    engagement, gap and lead the dash shows, and the radar's static and empty track frames."""
    can_sends = []

    # Start takeover only after the FSC boot check and any stock engagement have ended.
    stock_radar_alive = CS.stock_radar_alive
    stock_engaged = stock_radar_alive and CS.cruise_enabled
    bus_healthy = CS.radar_bus_healthy
    # carstate's guard from the previous frame is the ownership the engagement path sees
    session_state = self.radar_session.update(CS.fsc_settled, stock_radar_alive, CC_SP.stockEcuHandBack,
                                              standstill=CS.out.standstill,
                                              session_refused=CS.radar_session_refused,
                                              stock_radar_gone=CS.stock_radar_gone,
                                              bus_healthy=bus_healthy and CS.out.canValid,
                                              frame=self.frame,
                                              stock_engaged=stock_engaged, owned=CS.radar_owned)
    # Continue synthetic radar frames through hand-back to avoid a camera-visible gap.
    radar_master = self.radar_session.replacement_active

    if self.radar_session.diagnostic_message is not None:
      can_sends.append(self.radar_session.diagnostic_message)

    stopping = CC.actuators.longControlState == LongCtrlState.stopping
    # Engaged bits follow CC.enabled. Gas is an override, not a disengagement.
    control_ready = self.radar_session.control_active and bus_healthy and CS.out.canValid
    long_engaged = CC.enabled and control_ready
    long_active = CC.longActive and control_ready
    sm = self.standstill_hold
    sm.update(long_engaged, stopping, CS.out.standstill, CC.actuators.accel, CS.body_hold,
              gas_pressed=CS.out.gasPressed, v_ego=CS.out.vEgo)

    accel = self.accel_shaper.update(long_active, CC.actuators.accel, self.accel_last, sm, CS.out.standstill,
                                     CS.body_hold, CS.out.vEgoRaw, CS.friction_braking)
    self.accel_last = accel
    lead_shown = self.lead_icon.update(CC.hudControl.leadVisible)

    if radar_master and self.frame % CarControllerParams.RADAR_STEP == 0:
      for bus in LONG_BUSES:
        can_sends.extend(mazdacan.create_radar_frames(bus, self.radar_counter, g46l=self.g46l))
      self.radar_counter += 1

    if radar_master and self.frame % CarControllerParams.LONG_STEP == 0:
      # Preserve the driver's main-switch state through restoration without advertising
      # openpilot engagement. CarState's public availability is already revoked.
      acc_available = CS.cruise_available if session_state == RadarSessionState.HANDBACK and bus_healthy else \
                      CS.out.cruiseState.available and control_ready
      # Mirror the driver's distance setting on the dash; stock shows 2 bars by default.
      # leadDistanceBars counts up, 1 closest to 3 farthest, and DISTANCE_SETTING counts down
      # from 4 bars, so the cluster lights 5 - DISTANCE_SETTING bars.
      bars = int(CC.hudControl.leadDistanceBars) or 2
      gap = (5 - bars) if (long_engaged or acc_available) else 0
      acc_active_2 = sm.acc_active_2 if long_engaged else False
      # Show the vision lead on the dash with stock's distance bucket: 3 behind a stopped lead,
      # 2 while following. The tracks stay empty.
      lead_distance = (3 if CS.out.standstill else 2) if lead_shown else 0
      for bus in LONG_BUSES:
        can_sends.append(mazdacan.create_acc_command(self.packer, bus, self.long_counter, accel,
                                                     long_active=long_engaged, acc_available=acc_available,
                                                     brake_pressed=CS.out.brakePressed,
                                                     stopping=sm.stop_bits, resume_unlatching=sm.resume_unlatching))
        can_sends.append(mazdacan.create_crz_ctrl(self.packer, bus, long_engaged, acc_available, gap, acc_active_2,
                                                  lead_distance=lead_distance, hbc_request=CS.hbc_request,
                                                  hands_off=self.dash_warning_on_bus))
      self.long_counter += 1

    return can_sends

  def update_longitudinal(self, CC, CC_SP, CS):
    """openpilot's request for the panda's race slot (mazda_race.h, mazda_race_build).

    Sent only while the radar is controlling and openpilot longitudinal is active: otherwise the
    request ages out in the panda within three radar frames and the radar's own command goes
    through. The shaper starts each takeover from the radar's command. At a stop the request also
    carries the standstill bits (StandstillHold): the radar asks the body to hold only at a stop it
    planned itself, and it then owns the hold (CS.radar_hold). The radar's release pulse is not a
    hold. It answers our own release with one, and treating that as the radar taking the stop back
    restarted StandstillHold at a standstill, which held again and sent STOPPING into the launch
    (route f0ffadc70bb6477d/00000003 t+965 and t+1061).

    The driver's gas does not end it. Stock MRCC keeps sending its plan through a press and the PCM
    lets the pedal win: it drives the larger of the two demands and drops its brake request while
    the driver's is larger (PX2G FUN_092da3bc, FUN_092fdc34). Handing the PCM to the radar for the
    press instead swapped its command on every flicker of the pedal (route 7c735af5fce56485/00000260
    t+320.9). So through an override the request is the plan's, as the radar's is, but braking no
    harder than the radar's and not at all while it does not brake, as the panda enforces
    (mazda_race.h, mazda_race_build): stock's envelope on any PCM.

    The dash keeps the radar's own lead. openpilot's went out as a copy behind each radar CRZ_CTRL until
    2026-12-22 and blinked: the frame has no counter to race, and the cluster takes whichever came last.
    """
    # The panda times its bus hold to where this PCM reads the radar's frame, and measures that at the start of
    # every drive: stopped with the cruise off, a few seconds (card sets both flags off the panda's own report).
    # A car with no read from an earlier drive to race on meanwhile leaves longitudinal to the radar until then:
    # a race timed to the wrong read is lost, and a lost race is a cruise fault.
    # A car whose race failed its trial keeps the radar's cruise for the rest of the drive (CarControlSP.raceOff,
    # which card sets with the read requests cleared): to the driver and the UI, longitudinal handed back.
    read_needed = CC_SP.raceReadNeeded
    self.race_ecu_state = StockEcuState.HANDED_BACK if CC_SP.raceOff else \
                          StockEcuState.NOT_NEEDED if not read_needed else \
                          StockEcuState.STOCK_CRUISE_ON if CS.radar_acc_active else \
                          StockEcuState.STARTING if CS.out.standstill else StockEcuState.PARK_TO_TAKE_OVER
    long_active = CC.enabled and CS.radar_acc_active and not read_needed and not CC_SP.raceOff  # engaged, through a gas override too
    accel_req = CC.actuators.accel
    if CC.cruiseControl.override:
      accel_req = max(CC_SP.zoompilot.planAccel, min(CS.radar_accel, 0.))
    # A stop after a gas tap at a stop goes out at the stop command, through the radar's hold too (GasTapStop).
    stopping = CC.actuators.longControlState == LongCtrlState.stopping
    gas_tap_stop = self.gas_tap_stop.update(long_active, stopping, accel_req, CS.out.gasPressed, CS.out.vEgo,
                                            CS.out.standstill, CS.friction_braking)
    if gas_tap_stop:
      accel_req = min(accel_req, self.CP.stopAccel)
    # Until the DSC brakes again the request carries no stop bits: under STOPPING it took 0.6 to 2.6 s to start
    # braking a car that was already rolling, and 0.35 s without (GAS_TAP_ARM_FRAMES). They go back in at
    # stock's speed for them, with the brake on.
    brake_first = self.gas_tap_stop.brake_first
    on_radar = not long_active or (CS.radar_hold and not gas_tap_stop)
    if on_radar:
      # The PCM is on the radar's command; ours picks up from it.
      self.accel_last = float(np.clip(CS.radar_accel, CarControllerParams.ACCEL_MIN, CarControllerParams.ACCEL_MAX)) \
                        if CS.radar_acc_active else 0.
    sm = self.standstill_hold
    sm.update(long_active, stopping or gas_tap_stop, CS.out.standstill,
              accel_req, CS.body_hold, gas_pressed=CS.out.gasPressed, v_ego=CS.out.vEgo,
              radar_hold=CS.radar_hold)
    accel = self.accel_shaper.update(long_active, accel_req, self.accel_last, sm, CS.out.standstill,
                                     CS.body_hold, CS.out.vEgoRaw, CS.friction_braking)
    if not on_radar:
      self.accel_last = accel

    can_sends = []
    if long_active and self.frame % CarControllerParams.LONG_STEP == 0:
      # Under the radar's hold the panda takes our accel only with our stop bits beside it (mazda_race_build).
      can_sends.append(mazdacan.create_accel_request(self.packer, self.long_counter, accel,
                                                     stopping=sm.stop_bits or (gas_tap_stop and CS.radar_hold),
                                                     resume_unlatching=sm.resume_unlatching and not brake_first,
                                                     brake_first=brake_first))
      self.long_counter += 1
    elif CC_SP.raceReadMeasure and not CS.radar_acc_active and CS.out.standstill and self.frame % CarControllerParams.LONG_STEP == 0:
      can_sends.append(mazdacan.create_read_request(self.packer, self.long_counter, mazdacan.race_read_wave(self.race_read_requests)))
      self.race_read_requests += 1
      self.long_counter += 1
    return can_sends
