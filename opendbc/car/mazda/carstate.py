from collections import deque

from opendbc.can import CANDefine, CANParser
from opendbc.car import Bus, DT_CTRL, create_button_events, structs, uds
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.carlog import carlog
from opendbc.car.interfaces import CarStateBase
from opendbc.car.mazda.angle import MARKER, MODE_DRIVE, SELF_CLEARING_CAUSES, V6_BUILD, AngleFeedback, Cause, HandsOn
from opendbc.car.mazda.angle_v6 import LawWarning, LawWatch, LimitWatch
from opendbc.car.mazda.coast import CoastModel
from opendbc.car.mazda.radar_session import RadarSessionManager
from opendbc.car.mazda.unasked_torque import LKAS_EFFECTIVE_MAX, LKAS_EFFECTIVE_MAX_V6, UnaskedTorque
from opendbc.car.mazda.values import DBC, GAS_PRESSED_HOLD, GAS_PRESSED_ON, LKAS_LIMITS, CarControllerParams, MazdaFlags, radar_race, \
  radar_teardown
from opendbc.sunnypilot.car.mazda.carstate_ext import CarStateExt
from opendbc.sunnypilot.car.mazda.mads import MadsCarState
from opendbc.sunnypilot.car.mazda.values import MazdaFlagsSP

ButtonType = structs.CarState.ButtonEvent.Type

CAM_LANEINFO_FRESH_FRAMES = int(CarControllerParams.CAM_LANEINFO_FRESH_T / DT_CTRL)
LKAS_REARM_FRAMES = round(CarControllerParams.LKAS_REARM_T / DT_CTRL)
LKAS_REARM_FAULT_FRAMES = round(CarControllerParams.LKAS_REARM_FAULT_T / DT_CTRL)
# The angle EPS could not be put in DRIVE for this long while lateral is active: steerFaultTemporary
ANGLE_UNAVAILABLE_ALERT_FRAMES = round(CarControllerParams.ANGLE_UNAVAILABLE_ALERT_T / DT_CTRL)
ANGLE_FIRST_LATCH_ALERT_FRAMES = round(CarControllerParams.ANGLE_FIRST_LATCH_ALERT_T / DT_CTRL)
ANGLE_SELF_CLEARING_FRAMES = round(CarControllerParams.ANGLE_SELF_CLEARING_T / DT_CTRL)
ANGLE_STOCK_GATE_FRAMES = round(CarControllerParams.ANGLE_STOCK_GATE_T / DT_CTRL)
ANGLE_STOCK_OVERRIDE_FRAMES = round(CarControllerParams.ANGLE_STOCK_OVERRIDE_T / DT_CTRL)
ANGLE_OWN_FRAME_FRAMES = round(CarControllerParams.ANGLE_OWN_FRAME_T / DT_CTRL)
STEER_REFUSED_ALERT_FRAMES = round(CarControllerParams.STEER_REFUSED_ALERT_T / DT_CTRL)
# The panda turned away one of our 0x243 frames this recently: the camera's frames are the ones reaching the EPS.
LKAS_TX_BLOCKED_FRAMES = 10
# The race frames the panda sent this long ago still explain the PCM's echo (values.RACE_*).
RACE_ECHO_WINDOW_FRAMES = round(CarControllerParams.RACE_ECHO_WINDOW_T / DT_CTRL)
RACE_RADAR_TAKEN_WINDOW_FRAMES = round(CarControllerParams.RACE_RADAR_TAKEN_WINDOW_T / DT_CTRL)
RACE_FREEZE_FRAMES = round(CarControllerParams.RACE_FREEZE_T / DT_CTRL)
RACE_SETTLE_FRAMES = round(CarControllerParams.RACE_SETTLE_T / DT_CTRL)
RACE_LIVE_FRAMES = 3
# Radar teardown (MazdaFlags.RADAR_TEARDOWN).
FSC_SETTLE_FRAMES = int(CarControllerParams.FSC_SETTLE_T / DT_CTRL)
STOCK_RADAR_ALIVE_FRAMES = int(CarControllerParams.STOCK_RADAR_ALIVE_T / DT_CTRL)
STOCK_RADAR_GUARD_FRAMES = round(CarControllerParams.STOCK_RADAR_GUARD_T / DT_CTRL)
STOCK_RADAR_ACK_GUARD_FRAMES = round(CarControllerParams.STOCK_RADAR_ACK_GUARD_T / DT_CTRL)
# Bus witnesses: vehicle messages whose silence means the bus is gone, not the radar, over the
# CANParser's own ten-period validity window. {message: (signal, fresh frames)}
MAIN_CAN_WITNESSES = {"PEDALS": ("ACC_ACTIVE", round(0.2 / DT_CTRL)), "ENGINE_DATA": ("SPEED", round(0.1 / DT_CTRL))}

# EPB.HOLD_STATE once the body ECU has taken the standstill hold
HOLD_STATE_HOLDING = 3


def body_holds(pt) -> bool:
  """Whether the body ECU owns the standstill hold, from the powertrain parser's values. The body
  takes the hold whether or not Auto Hold is on, and EPB.HOLD_STATE is what stock MRCC relaxes on.
  GEAR.BRAKE_HOLD joins it only with Auto Hold armed; on its own it still means the car is held."""
  return pt["EPB"]["HOLD_STATE"] == HOLD_STATE_HOLDING or pt["GEAR"]["BRAKE_HOLD"] == 1


class CarState(CarStateBase, MadsCarState, CarStateExt):
  def __init__(self, CP, CP_SP):
    CarStateBase.__init__(self, CP, CP_SP)
    MadsCarState.__init__(self, CP, CP_SP)
    CarStateExt.__init__(self, CP, CP_SP)

    self.gas_pressed = False

    can_define = CANDefine(DBC[CP.carFingerprint][Bus.pt])
    self.shifter_values = can_define.dv["GEAR"]["GEAR"]

    self.crz_btns_counter = 0
    self.acc_active_last = False
    self.lkas_allowed_speed = False
    self.eps_speed = 0.
    # The cluster reports a head-up display (Active Driving Display): where the car's own
    # hands-on-wheel text is drawn. A cluster without one only chimes.
    self.hud_fitted = False
    self.lkas_blocked = False
    self.lkas_effective = 0
    self.lkas_track_state = False
    # The EPS's LKAS state machine, read from its firmware (docs/zoompilot/mazda-lateral.md, "LKAS_BLOCK
    # and the EPS state machine"). Until it first applies torque in this session its start-up check
    # may still be watching for exactly zero requests, and a nonzero one there is a latched LKAS_FAULT.
    self.steer_startup_hold = bool(CP.flags & MazdaFlags.STEER_TO_ZERO_EPS)
    # LKAS_BLOCK with LKAS_TRACK_STATE clear is the EPS engaged but refusing torque (or faulted), not
    # its standby: frames since it began, and whether we have tried to steer since it began.
    self.lkas_refused_frames = 0
    self.lkas_refused_ours = False
    self.steer_refused_alert = False
    # Our 0x243 frames the panda refused since the last cycle, reported back on the can stream
    # with src 192 (bus 0 + 0xC0). Zero-torque refusals while disengaged are not counted.
    self.lkas_rejected = 0
    # updates since the panda last turned away any of our 0x243 frames, zero torque included
    self.lkas_tx_blocked_age = LKAS_TX_BLOCKED_FRAMES
    # CAM_SETTINGS intervention bits: the car's own lane-keep setting. The EPS applies nothing while
    # it is off (docs/zoompilot/mazda-lateral.md, "The car's own lane keep switched off").
    self.lkas_setting_on = True
    # Last frame's invalidLkasSetting: with the setting off the EPS applies nothing by design and
    # its block is no fault.
    self.lkas_setting_invalid = False
    # From the setting's return until the EPS has re-armed (update_lkas_arming); card publishes it
    # as CarStateZP.lkasArming, which keeps lateral reading disabled to the driver meanwhile.
    self.lkas_arming = False
    self.lkas_arming_frames = 0

    self.distance_button = 0
    # The wheel's second distance button (farther). Upstream has one gapAdjustCruise type that
    # cycles the personality one way; card publishes this level so the fork can step the other.
    self.distance_more_button = 0
    # The live radar's own distance setting under the radar race, in dash bars (1 closest to 4), 0
    # while it shows none. The radar hears the wheel's distance buttons itself, so the dash is the
    # one setting and openpilot's personality follows it (card publishes this).
    self.gap_bars = 0
    self.accel_button = 0
    self.decel_button = 0
    self.cancel_button = 0
    self.resume_button = 0
    self.main_button = 0

    # The car's own cruise state: stock MRCC owns engagement in both longitudinal modes.
    self.cruise_available = False
    self.cruise_enabled = False
    # The live radar's CRZ_INFO under the radar race: the command it would send, whether it is
    # controlling, and whether it asks the body to hold the car at a standstill (the panda then
    # keeps its command and bits). Its RESUME_UNLATCHING pulse is a release, not a hold: the radar
    # answers openpilot's own release with one, and openpilot's release has to run on through it
    # (route f0ffadc70bb6477d/00000003, 2026-12-09).
    self.radar_accel = 0.
    self.radar_acc_active = False
    self.radar_hold = False
    # Race frames the panda put on the wire (src 128), set by CarInterface.update each cycle; each
    # cycle's race and radar accels over the echo's window; per cycle, the echoes of the radar's
    # command; how long the echo has been stale; how long the race has run free of the gas.
    self.race_frames_this_update: list[float] = []
    self.race_accels: deque[list[float]] = deque(maxlen=RACE_ECHO_WINDOW_FRAMES + 1)
    self.radar_accels: deque[list[float]] = deque(maxlen=RACE_ECHO_WINDOW_FRAMES + 1)
    self.race_radar_taken: deque[int] = deque(maxlen=RACE_RADAR_TAKEN_WINDOW_FRAMES)
    self.race_echo_stale = False
    self.race_stale_frames = 0
    self.race_settled_frames = 0
    # why update_race says the race is lost, for the log (cereal RaceLost): none, inhibit, radarTaken or frozen
    self.race_lost_cause = "none"

    # Radar teardown (MazdaFlags.RADAR_TEARDOWN): the radar is silenced over UDS and openpilot stands
    # in for it, so cruise state comes from PEDALS and engagement waits on a guard that the radar is
    # really gone. The controller's radar session, shared by CarInterface: read where the last
    # control frame left it.
    self.radar_teardown = radar_teardown(CP)
    self.radar_session = RadarSessionManager()
    self.cruise_enabled_blocked = True
    self.stock_radar_silent_frames = 0
    self.stock_radar_seen = False
    self.main_can_silent_frames = {name: fresh for name, (_, fresh) in MAIN_CAN_WITNESSES.items()}
    self.radar_bus_healthy = False
    self.radar_owned = False  # the silence guard passed on an owned radar: the engagement gate
    self.radar_was_silenced = False
    self.main_off_samples = 0
    self.radar_session_refused = False
    # The radar acknowledged this episode's programming request: it is in its bootloader.
    self.radar_programming_acked = False
    self.fsc_settled_frames = 0
    # The camera's high-beam request (0x440 BIT2), relayed to CRZ_CTRL by the stock radar and, under
    # the teardown, by the controller.
    self.hbc_request = False
    # The camera's last CAM_LANEINFO payload and its staleness, latched by the interface.
    self.cam_laneinfo_raw: bytes | None = None
    self.cam_laneinfo_stale_frames = CAM_LANEINFO_FRESH_FRAMES
    # The body ECU owns the standstill brake hold.
    self.body_hold = False
    # The DSC is braking for the cruise request, which holds the engine at fuel cut.
    self.friction_braking = False
    # The PCM's coast line and brake start under the race, logged only (coast.py, CarStateZP.coastModel).
    self.coast_model = CoastModel() if radar_race(CP) else None
    self.coast = None

    # The angle EPS (angle.py): its 0x6B2 / 0x6B3 telemetry (layout 5), fed raw by the interface and
    # decoded there, every 0x6B3 page included (angle_fb.pages, angle_fb.cal_id), the DRIVE frames the
    # panda refused, and how long the controller has wanted DRIVE and could not send it.
    self.angle_eps = bool(CP.flags & MazdaFlags.ANGLE_EPS)
    self.angle_fb = AngleFeedback()
    if self.angle_eps:
      self.angle_fb.v6_part = bool(CP.flags & MazdaFlags.ANGLE_EPS_V6)
      self.angle_fb.angle_mode_off = bool(CP_SP.flags & MazdaFlagsSP.V6_ANGLE_MODE_OFF)
    self.angle_watch = LimitWatch()   # V6's log-only checks (angle_v6.py): nothing here reads it
    self.angle_law = LawWatch()       # V6: how the driver is told of a suspect steering law
    self.angle_law_warning = LawWarning.OFF
    self.unasked_torque = UnaskedTorque()   # the EPS steering on its own, openpilot engaged or not
    self.angle_asked = False                # a 0x243 that asks for torque reached the EPS in the latest CAN batch (interface)
    self.angle_hands_on = HandsOn()
    self.angle_drive_rejected = 0
    self.angle_unavailable_frames = 0
    self.angle_own_frames = 0        # openpilot's own 0x243 the panda returned (src 128) in the latest CAN batch (interface)
    self.angle_own_age = ANGLE_OWN_FRAME_FRAMES   # frames since the last of them
    self.angle_unpressed_frames = ANGLE_STOCK_OVERRIDE_FRAMES  # frames since steeringPressed (none yet)
    self.angle_inhibit_origin_speed: float | None = None  # vEgoRaw where the stock inhibit (0x241 block / STOCK_INHIBIT) began
    self.angle_inhibit_frames = 0    # frames since it began, or since the last steeringPressed in it
    self.angle_inhibit_road_frames = 0  # frames in a row of it at the alert speed or above, not pressed
    self.angle_at_limit = False   # the EPS has been at its torque limit for about 0.3 s (AT_LIMIT, layout 5)
    # The angle path's steerFaultTemporary and its class, for openpilot's alert choice (rev 2.5 item 6): the feedback's
    # cause while the angle path raises the fault (Cause.NONE when it raises none), and whether that fault may be shown
    # silently. Only the self-clearing causes (angle.SELF_CLEARING_CAUSES), with no other source of steerFaultTemporary
    # this frame, for less than ANGLE_SELF_CLEARING_T of not-ready: anything else must be shown as a fault.
    self.angle_fault_cause = Cause.NONE
    self.angle_fault_self_clearing = False
    self.sas_deg = 0.            # 0x082 STEER_ANGLE, whatever steeringAngleDeg carries

  @property
  def cam_laneinfo_live(self) -> bool:
    return self.cam_laneinfo_raw is not None and self.cam_laneinfo_stale_frames < CAM_LANEINFO_FRESH_FRAMES

  @property
  def fsc_settled(self) -> bool:
    return self.fsc_settled_frames >= FSC_SETTLE_FRAMES

  @property
  def stock_radar_alive(self) -> bool:
    return self.stock_radar_seen and self.stock_radar_silent_frames < STOCK_RADAR_ALIVE_FRAMES

  @property
  def stock_radar_gone(self) -> bool:
    # This silence duration establishes radar ownership rather than a dropped frame. A radar
    # that acknowledged our programming request has left its application, so a shorter one does.
    guard = STOCK_RADAR_ACK_GUARD_FRAMES if self.radar_programming_acked else STOCK_RADAR_GUARD_FRAMES
    return self.radar_bus_healthy and self.stock_radar_silent_frames >= guard

  def update_teardown(self, ret, cp, cp_cam, cam_laneinfo_fresh: bool) -> None:
    """Cruise state under the radar teardown, from PEDALS: the radar's CRZ_CTRL is gone (ours is not
    read back). Main follows arming and falls after MAIN_OFF_DEBOUNCE_SAMPLES both-low samples, brake
    or no brake, counted per sample so the panda's acc_main_on falls on the same one."""
    pedals = cp.vl_all["PEDALS"]
    for off, active in zip(pedals["ACC_OFF"], pedals["ACC_ACTIVE"], strict=True):
      if off or active:
        self.cruise_available = True
        self.main_off_samples = 0
      else:
        self.main_off_samples = min(self.main_off_samples + 1, CarControllerParams.MAIN_OFF_DEBOUNCE_SAMPLES)
        if self.main_off_samples >= CarControllerParams.MAIN_OFF_DEBOUNCE_SAMPLES:
          self.cruise_available = False
    self.cruise_enabled = cp.vl["PEDALS"]["ACC_ACTIVE"] == 1

    # Block engagement until stock radar ownership is clear. Radar traffic after a completed
    # teardown is a fault and triggers the alpha-long recovery path.
    self.radar_bus_healthy = True
    for name, (signal, fresh) in MAIN_CAN_WITNESSES.items():
      silent = 0 if len(cp.vl_all[name][signal]) > 0 else min(self.main_can_silent_frames[name] + 1, fresh)
      self.main_can_silent_frames[name] = silent
      self.radar_bus_healthy &= silent < fresh
    if len(cp.vl_all["CRZ_INFO"]["COUNTER"]) > 0:
      self.stock_radar_seen = True
      self.stock_radar_silent_frames = 0
      # stock traffic after an acknowledgement voids it; the full guard applies again
      self.radar_programming_acked = False
    elif self.radar_bus_healthy:
      self.stock_radar_silent_frames += 1
    else:
      # A missing vehicle bus is not proof of a silenced radar. Restart the observation
      # guard on recovery instead of adopting an outage accumulated while disconnected.
      self.stock_radar_silent_frames = STOCK_RADAR_ALIVE_FRAMES

    # Validate single-frame session refusals; firmware-query ISO-TP fragments and unrelated
    # service replies must not change session state.
    resp = cp.vl_all["RADAR_UDS_RESPONSE"]
    self.radar_session_refused = False
    for pci, sid, sub, nrc in zip(resp["PCI"], resp["SID"], resp["SUB"], resp["NRC"], strict=True):
      if pci == 3 and sid == 0x7F and sub == uds.SERVICE_TYPE.DIAGNOSTIC_SESSION_CONTROL and nrc != 0x78:
        self.radar_session_refused = True
      elif pci == 6 and sid == uds.SERVICE_TYPE.DIAGNOSTIC_SESSION_CONTROL + 0x40 and sub == uds.SESSION_TYPE.PROGRAMMING:
        self.radar_programming_acked = True
    # an acknowledgement counts only for the request this episode sent
    self.radar_programming_acked &= self.radar_session.programming_sent
    # Ownership is established by the silence guard and then held on the controller's claim:
    # the radar stays in its diagnostic session through a bus blip, so recovery does not
    # re-run the guard. Stock traffic ends the claim on the alive window either way.
    session = self.radar_session
    silenced = session.control_active and not self.stock_radar_alive and (self.stock_radar_gone or self.radar_was_silenced)
    ret.accFaulted = session.handback_failed or (self.radar_was_silenced and self.stock_radar_alive and not session.handback_active)
    self.radar_was_silenced |= silenced
    self.radar_owned = silenced

    # available follows PEDALS arming from the first frame; the radar guard gates enabled only,
    # and a live stock engagement passes through idle once before it is adopted.
    if not silenced:
      self.cruise_enabled_blocked = True
    elif not self.cruise_enabled:
      self.cruise_enabled_blocked = False

    ret.cruiseState.available = self.cruise_available
    ret.cruiseState.enabled = self.cruise_enabled and not self.cruise_enabled_blocked
    # PEDALS.STANDSTILL means wheels stopped, not ACC hold. Reporting it under openpilot
    # longitudinal would keep LongControl from leaving its stopping state.
    ret.cruiseState.standstill = False

    # The FSC teardown gate requires fresh, settled CAM_LANEINFO without ERR_BIT. BIT2 is
    # excluded: it is the auto high-beam arming bit and stays set for as long as HBC is armed.
    laneinfo = cp_cam.vl["CAM_LANEINFO"]
    settled = cam_laneinfo_fresh and not (laneinfo["NO_ERR_BIT"] or laneinfo["ERR_BIT"])
    self.fsc_settled_frames = self.fsc_settled_frames + 1 if settled else 0

  def update_race(self, cp) -> bool:
    """The live radar's CRZ_INFO, and whether the PCM still takes the race frames (values.RACE_*):
    True once its 0x21F echo shows the radar's command RACE_RADAR_TAKEN times in a window, or a
    stale value for RACE_FREEZE_T, or it latched its radar-cruise inhibit. Nothing is counted until the
    race has run RACE_SETTLE_T after it starts or after a gap in the panda's frames, which the echo
    trails. The gas does not pause it: the panda races through a press."""
    info = cp.vl["CRZ_INFO"]
    self.radar_accel = info["ACCEL_CMD"]
    self.radar_acc_active = info["ACC_ACTIVE"] == 1
    self.radar_hold = any(info[s] == 1 for s in ("STOPPING", "STOPPING_2"))

    self.race_accels.append(self.race_frames_this_update)
    self.radar_accels.append(list(cp.vl_all["CRZ_INFO"]["ACCEL_CMD"]) or [self.radar_accel])
    racing = any(self.race_accels)
    # still sending: a race frame in the last RACE_LIVE_FRAMES cycles (the panda sends at 50 Hz).
    # Once the race ends the echo trails our last frame with the radar's command: not a loss.
    live = any(list(self.race_accels)[-RACE_LIVE_FRAMES:])
    self.race_settled_frames = 0 if not live else min(self.race_settled_frames + 1, RACE_SETTLE_FRAMES)
    settled = self.race_settled_frames >= RACE_SETTLE_FRAMES

    tol = CarControllerParams.RACE_ECHO_TOL
    taken = 0
    for echo in cp.vl_all["CRZ_EVENTS"]["ACCEL_CMD_ECHO"]:
      ours = any(abs(echo - a) <= tol for frame in self.race_accels for a in frame)
      radar = not ours and any(abs(echo - a) <= tol for frame in self.radar_accels for a in frame)
      taken += radar
      self.race_echo_stale = not ours and not radar
    # the stale run is timed in cycles, so it does not hang on the echo's rate
    self.race_stale_frames = self.race_stale_frames + 1 if settled and self.race_echo_stale else 0
    if not settled:
      taken = 0
    self.race_radar_taken.append(taken)
    if not racing:
      self.race_radar_taken.clear()

    inhibit = cp.vl["CRZ_EVENTS"]["CRUISE_INHIBIT"] == 1
    taken = sum(self.race_radar_taken) >= CarControllerParams.RACE_RADAR_TAKEN
    frozen = self.race_stale_frames >= RACE_FREEZE_FRAMES
    self.race_lost_cause = "inhibit" if inhibit else "radarTaken" if taken else "frozen" if frozen else "none"
    return inhibit or taken or frozen

  def update_lkas_arming(self, lkas_setting_invalid: bool) -> None:
    # Armed on the setting's return (self.lkas_setting_invalid is still last frame's) until the EPS
    # lifts its re-arm block LKAS_REARM_T or more from the edge, or delivers torque first
    # (docs/zoompilot/mazda-lateral.md, "The EPS re-arms").
    if lkas_setting_invalid:
      self.lkas_arming = False
    elif self.lkas_setting_invalid:
      self.lkas_arming = True
      self.lkas_arming_frames = 0
    elif self.lkas_arming:
      self.lkas_arming_frames += 1
      rearmed = self.lkas_arming_frames >= LKAS_REARM_FRAMES and not self.lkas_blocked
      if rearmed or self.lkas_effective != 0:
        self.lkas_arming = False

  def update_lkas_state(self, v_ego_raw: float, lkas_request: float, steer_rate_received: bool) -> None:
    """The steer-to-zero EPS's LKAS state, from its own STEER_RATE report."""
    # The start-up check passes before the EPS can first leave standby, so a zero request until
    # then costs nothing it would have applied. Only a received frame counts: the parser reads
    # LKAS_BLOCK 0 before the first one arrives.
    if steer_rate_received and not self.lkas_blocked:
      self.steer_startup_hold = False

    refused = self.lkas_blocked and not self.lkas_track_state and not self.lkas_setting_invalid
    self.lkas_refused_frames = self.lkas_refused_frames + 1 if refused else 0
    # Ours only if torque was asked for during the refusal: the EPS echoing a nonzero request, or the
    # panda refusing one. Lateral turned off leaves the same block with nothing but zeros behind it.
    # While the panda turns our frames away the echo is the camera's own lane keep (main off, MADS off),
    # whose refusal is the car's business: counted, it held a stale fault into the next engagement.
    echo_ours = lkas_request != 0 and self.lkas_tx_blocked_age >= LKAS_TX_BLOCKED_FRAMES
    self.lkas_refused_ours = refused and (self.lkas_refused_ours or echo_ours or self.lkas_rejected > 0)
    # Armed at road speed, then held while the refusal lasts.
    self.steer_refused_alert = refused and (self.steer_refused_alert or (
      self.lkas_refused_frames >= STEER_REFUSED_ALERT_FRAMES and self.lkas_refused_ours and
      v_ego_raw >= CarControllerParams.STEER_REFUSED_ALERT_MIN_SPEED))

  def update(self, can_parsers) -> tuple[structs.CarState, structs.CarStateSP]:
    cp = can_parsers[Bus.pt]
    cp_cam = can_parsers[Bus.cam]

    ret = structs.CarState()
    ret_sp = structs.CarStateSP()

    self.parse_wheel_speeds(ret,
      cp.vl["WHEEL_SPEEDS"]["FL"],
      cp.vl["WHEEL_SPEEDS"]["FR"],
      cp.vl["WHEEL_SPEEDS"]["RL"],
      cp.vl["WHEEL_SPEEDS"]["RR"],
    )

    # Match panda's ENGINE_DATA source for the standstill decision.
    speed_kph = cp.vl["ENGINE_DATA"]["SPEED"]
    ret.standstill = speed_kph <= .1
    # The speed the EPS indexes its torque map and limit by.
    self.eps_speed = speed_kph * CV.KPH_TO_MS

    can_gear = int(cp.vl["GEAR"]["GEAR"])
    ret.gearShifter = self.parse_gear_shifter(self.shifter_values.get(can_gear, None))
    self.body_hold = body_holds(cp.vl)
    if self.CP.openpilotLongitudinalControl:
      # The PCM hands the DSC the braking (CRZ_EVENTS, 0x21F) and the DSC answers while it applies it (0x21E).
      self.friction_braking = bool(cp.vl["CRZ_EVENTS"]["BRAKE_REQUEST"]) and bool(cp.vl["NEW_MSG_33"]["BRAKE_ACTIVE"])
    if self.coast_model is not None:
      self.coast = self.coast_model.update(ret.vEgoRaw, int(cp.vl["GEAR"]["GEAR_BOX"]), cp.vl["ENGINE_DATA"]["RPM"],
                                           cp.vl["BRAKE"]["VEHICLE_ACC_X"], ret.aEgo, self.friction_braking)
    self.hud_fitted = cp.vl["CLUSTER_DISPLAY"]["HUD_TYPE"] != 0

    ret.genericToggle = bool(cp.vl["BLINK_INFO"]["HIGH_BEAMS"])
    ret.leftBlindspot = cp.vl["BSM"]["LEFT_BS_STATUS"] != 0
    ret.rightBlindspot = cp.vl["BSM"]["RIGHT_BS_STATUS"] != 0
    ret.leftBlinker, ret.rightBlinker = self.update_blinker_from_lamp(40, cp.vl["BLINK_INFO"]["LEFT_BLINK"] == 1,
                                                                      cp.vl["BLINK_INFO"]["RIGHT_BLINK"] == 1)

    ret.steeringAngleDeg = cp.vl["STEER"]["STEER_ANGLE"]
    ret.steeringTorque = cp.vl["STEER_TORQUE"]["STEER_TORQUE_SENSOR"]
    ret.steeringPressed = self.update_steering_pressed(abs(ret.steeringTorque) > LKAS_LIMITS.STEER_THRESHOLD, 5)
    # the angle EPS: the same rule (values.py), not the EPS's own hands report (its pages come every 48 and 96 ms, too slow
    # for a lane-change nudge). The sustained hand on the wheel (angle.HandsOn) is what the stock-inhibit alert's timers
    # below and a run-start refusal's wait read, never the fast steeringPressed.
    hands_on = self.angle_hands_on.update(ret.steeringTorque)

    ret.steeringTorqueEps = cp.vl["STEER_TORQUE"]["STEER_TORQUE_MOTOR"]
    ret.steeringRateDeg = cp.vl["STEER_RATE"]["STEER_ANGLE_RATE"]

    ret.brakePressed = cp.vl["PEDALS"]["BRAKE_ON"] == 1

    ret.seatbeltUnlatched = cp.vl["SEATBELT"]["DRIVER_SEATBELT"] == 0
    ret.doorOpen = any([cp.vl["DOORS"]["FL"], cp.vl["DOORS"]["FR"],
                        cp.vl["DOORS"]["BL"], cp.vl["DOORS"]["BR"]])

    if self.radar_teardown:
      # the radar teardown keeps develop's reading, as the panda does: any pedal is a press
      ret.gasPressed = cp.vl["ENGINE_DATA"]["PEDAL_GAS"] > 0
    else:
      # every frame, as the panda reads them, so both hold the same press
      for gas in cp.vl_all["ENGINE_DATA"]["PEDAL_GAS"]:
        self.gas_pressed = gas >= GAS_PRESSED_HOLD if self.gas_pressed else gas > GAS_PRESSED_ON
      ret.gasPressed = self.gas_pressed

    # Either due to low speed or hands off
    lkas_blocked = cp.vl["STEER_RATE"]["LKAS_BLOCK"] == 1

    self.lkas_blocked = lkas_blocked
    self.lkas_effective = cp.vl["STEER_RATE"]["LKAS_EFFECTIVE"]
    self.lkas_track_state = cp.vl["STEER_RATE"]["LKAS_TRACK_STATE"] == 1
    # Count the torque requests the panda turned away; a refused zero carries nothing.
    rejected = can_parsers[Bus.loopback].vl_all["CAM_LKAS"]["LKAS_REQUEST"]
    self.lkas_rejected = sum(1 for v in rejected if v != 0)
    self.lkas_tx_blocked_age = 0 if len(rejected) else min(self.lkas_tx_blocked_age + 1, LKAS_TX_BLOCKED_FRAMES)
    if self.angle_eps:
      # angle frames carry zero torque, so lkas_rejected never counts them: count the refused DRIVE frames
      lkas = can_parsers[Bus.loopback].vl_all["CAM_LKAS"]
      self.angle_drive_rejected = sum(1 for marker, mode in zip(lkas["ANG_MARKER"], lkas["ANG_MODE"], strict=True)
                                      if marker == MARKER and mode == MODE_DRIVE)
      # 0x082 as parsed: openpilot's measured angle (carState steeringAngleDeg, as on the torque path), the panda's
      # measurement and the sender's STANDBY target
      self.sas_deg = ret.steeringAngleDeg
      self.angle_fb.update(speed_kph=self.eps_speed * CV.MS_TO_KPH)
      self.angle_at_limit = self.angle_fb.at_limit
      self.unasked_torque.most = LKAS_EFFECTIVE_MAX_V6 if (self.angle_fb.build or 0) >= V6_BUILD else LKAS_EFFECTIVE_MAX
      self.unasked_torque.update(self.angle_fb.now_ns, self.angle_asked, cp.vl_all["STEER_RATE"]["LKAS_EFFECTIVE"])
      if self.unasked_torque.seen and not self.angle_fb.unasked_torque:
        carlog.error({"event": "mazdaAngleEpsUnaskedTorque", "counts": self.lkas_effective, "v_ego": ret.vEgoRaw})
      self.angle_fb.unasked_torque = self.unasked_torque.seen
      # not once the EPS has ended steering itself (law_fault): there is nothing left to press CANCEL for
      suspect = self.angle_fb.law_suspect and not self.angle_fb.law_fault
      self.angle_law_warning = self.angle_law.update(suspect, ret.steeringTorque, ret.steeringAngleDeg)
      self.angle_fb.offset_check(self.sas_deg)
      self.angle_watch.update(self.angle_fb, ret.vEgoRaw, ret.steeringAngleDeg, ret.steeringPressed or hands_on,
                              self.lkas_effective)

    if not self.CP.flags & MazdaFlags.STEER_TO_ZERO_EPS:
      # LKAS is enabled at 52kph going up and disabled at 45kph going down
      # wait for LKAS_BLOCK signal to clear when going up since it lags behind the speed sometimes
      if speed_kph > LKAS_LIMITS.ENABLE_SPEED and not lkas_blocked:
        self.lkas_allowed_speed = True
      elif speed_kph < LKAS_LIMITS.DISABLE_SPEED:
        self.lkas_allowed_speed = False
    else:
      self.lkas_allowed_speed = True
      self.update_lkas_state(ret.vEgoRaw, cp.vl["STEER_RATE"]["LKAS_REQUEST"], len(cp.vl_all["STEER_RATE"]["LKAS_BLOCK"]) > 0)

    # Require fresh CAM_LANEINFO because missing and stale parser values can appear settled.
    cam_laneinfo_fresh = self.cam_laneinfo_live

    # Not 0x21d (CAM_EMPTY): it leaves its idle 0x7f for any close object ahead in drive, counting down with
    # the range, and is back on reverse. Creeping up to a garage wall set it (a96a55132ec522c9/00000115).
    ped = cp_cam.vl["CAM_PEDESTRIAN"]
    ret.stockFcw = ped["PED_WARNING"] == 1 or ped["BRAKE_WARNING"] == 1
    # The camera's brake request, which the brake ECU acts on (0x25D byte 0 bit 3; idle in 13.7 M frames).
    ret.stockAeb = ped["BRAKE_REQUEST"] == 1
    if not self.radar_teardown:
      # The radar's own: its pre-collision warning in CRZ_CTRL (5 in about 100 h, cruise on or off, the two
      # fields only ever together), and its emergency braking in CRZ_INFO (the Mazda 6 radar's fields, never
      # set in any log). See mazda-longitudinal.md, The car's emergency braking under the race.
      crz_ctrl = cp.vl["CRZ_CTRL"]
      ret.stockFcw = ret.stockFcw or (crz_ctrl["FCW_DISPLAY"] == 3 and crz_ctrl["FCW_ALARM"] in (7, 8))
      info = cp.vl_all["CRZ_INFO"]
      ret.stockAeb = ret.stockAeb or any(info["SBS_DECEL_LEVEL"]) or any(info["SBS_ACTIVE"])

    if self.radar_teardown:
      self.update_teardown(ret, cp, cp_cam, cam_laneinfo_fresh)
    else:
      # CRZ_AVAILABLE represents adaptive-cruise availability, not the main switch.
      self.cruise_available = cp.vl["CRZ_CTRL"]["CRZ_AVAILABLE"] == 1
      self.cruise_enabled = cp.vl["CRZ_CTRL"]["CRZ_ACTIVE"] == 1
      if self.CP.openpilotLongitudinalControl:
        # DISTANCE_SETTING counts down from the dash's four bars
        distance_setting = int(cp.vl["CRZ_CTRL"]["DISTANCE_SETTING"])
        self.gap_bars = 5 - distance_setting if 1 <= distance_setting <= 4 else 0
      ret.cruiseState.available = self.cruise_available
      ret.cruiseState.enabled = self.cruise_enabled
      # Under the radar race the radar holds the car at a stop and openpilot's RES press releases it,
      # so the hold is the cruise standstill. PEDALS.STANDSTILL means wheels stopped, not ACC hold.
      if self.CP.openpilotLongitudinalControl:
        ret.accFaulted = self.update_race(cp)
        ret.cruiseState.standstill = self.radar_hold and ret.standstill
      else:
        ret.cruiseState.standstill = cp.vl["PEDALS"]["STANDSTILL"] == 1
    # CRZ_SPEED is the held speed; an Oceania cluster displays it over-read, so the dash number the
    # buttons step and ICBM reads is published separately (MazdaFlagsSP.OCEANIA_CLUSTER).
    ret.cruiseState.speed = cp.vl["CRZ_EVENTS"]["CRZ_SPEED"] * CV.KPH_TO_MS
    if self.CP_SP.flags & MazdaFlagsSP.OCEANIA_CLUSTER and ret.cruiseState.speed > 0:
      ret.cruiseState.speedCluster = (cp.vl["CRZ_EVENTS"]["CRZ_SPEED"] / 0.98 + 1.) * CV.KPH_TO_MS

    # Stock LKAS must be switched on: the EPS applies no LKAS torque otherwise. Off is LANE_LINES 0
    # (the LAS switch) or both CAM_SETTINGS intervention bits clear; a car that never sends
    # CAM_SETTINGS reads on (docs/zoompilot/mazda-lateral.md). A faulted camera also sends LANE_LINES 0,
    # with its error bits set; that is the camera fault, not the switch.
    if len(cp_cam.vl_all["CAM_SETTINGS"]["LKAS_INERVENTION_ON1"]) > 0:
      self.lkas_setting_on = any(cp_cam.vl["CAM_SETTINGS"][s] for s in ("LKAS_INERVENTION_ON1", "ILKAS_NTERVENTION_ON2"))
    camera_faulted = cp_cam.vl["CAM_LANEINFO"]["ERR_BIT"] == 1 or cp_cam.vl["CAM_LKAS"]["ERR_BIT_1"] == 1
    las_off = cam_laneinfo_fresh and cp_cam.vl["CAM_LANEINFO"]["LANE_LINES"] == 0 and not camera_faulted
    ret.invalidLkasSetting = las_off or not self.lkas_setting_on
    self.update_lkas_arming(ret.invalidLkasSetting)
    self.lkas_setting_invalid = ret.invalidLkasSetting

    if ret.cruiseState.enabled:
      if not self.lkas_allowed_speed and self.acc_active_last:
        self.low_speed_alert = True
      else:
        self.low_speed_alert = False
    ret.lowSpeedAlert = self.low_speed_alert

    # Check if LKAS is disabled due to lack of driver torque when all other states indicate
    # it should be enabled (steer lockout). Don't warn until we actually get lkas active
    # and lose it again, i.e, after initial lkas activation
    if not self.CP.flags & MazdaFlags.STEER_TO_ZERO_EPS:
      ret.steerFaultTemporary = self.lkas_allowed_speed and lkas_blocked
    else:
      # The EPS's standby (TRACK_STATE) is never a fault: a stop, a driver override or the 3 s re-arm.
      ret.steerFaultTemporary = self.steer_refused_alert
    # The re-arm's block is expected and already shown to the driver; a soft disable over it would
    # cost MADS its lateral on the older EPS just as it comes back.
    if self.lkas_arming and self.lkas_arming_frames < LKAS_REARM_FAULT_FRAMES:
      ret.steerFaultTemporary = False
    if self.angle_eps:
      # The EPS side of the angle path is not ready while openpilot's frames reach it: no or stale telemetry, not ARMED,
      # reference not latched, an EPS fault, its speed not trusted or not agreeing, or the reference check pending. Judged
      # on the bus alone, never on CC.latActive: controlsd clears latActive on this very fault, so a fault counted on
      # latActive switched itself off (fault_loop.py). openpilot's frames reach the EPS whenever the panda lets openpilot
      # own 0x243 (cruise or MADS lateral engaged), latActive or not: a frame the panda returned (src 128) is the proof.
      # A STANDBY openpilot sends by choice (blinker pause, latActive off) finds the EPS ready, so it never counts.
      # Not counted while the stock LKAS gate keeps the EPS silent by design (a stop and the engage debounce after it,
      # however long it is, a driver override), nor below the torque path's refusal alert speed. The sender's own
      # drops (panda refused, the EPS not steering on DRIVE, TGT_CLAMP) retry by themselves and are causes, not this fault.
      self.angle_own_age = 0 if self.angle_own_frames else min(self.angle_own_age + 1, ANGLE_OWN_FRAME_FRAMES)
      self.angle_unpressed_frames = 0 if hands_on else min(self.angle_unpressed_frames + 1, ANGLE_STOCK_OVERRIDE_FRAMES)
      # the stock gate as the bus shows it (0x241 LKAS_BLOCK: stock state 6 or not, nothing more; the telemetry's
      # STOCK_INHIBIT), never a model of its timing: after a stop the debounce is the calibration's seed_n ticks (25 to 750,
      # revision 2.5) or stock's 750, and only the EPS knows which. As the torque path's old undelivered alert did, an inhibit
      # that began below ANGLE_INHIBIT_ORIGIN_SPEED is the standby from a stop and counts only once it has lasted
      # ANGLE_STOCK_GATE_T at road speed; one that began rolling (a driver override, the camera's fields: always stock's 3 s)
      # counts once it outlasts that debounce.
      # LKAS_BLOCK is read with TRACK_STATE as the torque path reads it (update_lkas_state): both follow the stock state
      # machine unchanged in angle mode (protocol_m1.md 2.7), so a block with TRACK_STATE clear is states 4, 5 or the fault
      # state 7, the EPS engaged but refusing (or faulted), not its standby, and it opens the window. The M1 frame's byte 2
      # is 0, so 4 and 5 last at most the one tick of the gate's state 4 while openpilot's frames reach the EPS
      standby = self.lkas_blocked and (self.lkas_track_state or self.lkas_setting_invalid)
      inhibit = standby or self.angle_fb.stock_inhibit
      if not inhibit:
        self.angle_inhibit_origin_speed, self.angle_inhibit_frames = None, 0
      elif self.angle_inhibit_origin_speed is None:
        self.angle_inhibit_origin_speed, self.angle_inhibit_frames = ret.vEgoRaw, 0
      else:
        self.angle_inhibit_frames = 0 if hands_on else min(self.angle_inhibit_frames + 1, ANGLE_STOCK_GATE_FRAMES)
      # The upper bound on one from a stop: ANGLE_STOCK_GATE_T in a row at the alert speed or above, no steeringPressed. The
      # gate's debounce runs at 1 km/h or more and restarts only below it or on an override, so it has been running at
      # least that long by then and stock's 3.0 s (or the seed's less) is over: steering silently unavailable at speed.
      road = inhibit and ret.vEgoRaw >= CarControllerParams.ANGLE_UNAVAILABLE_ALERT_MIN_SPEED and not hands_on
      self.angle_inhibit_road_frames = min(self.angle_inhibit_road_frames + 1, ANGLE_STOCK_GATE_FRAMES) if road else 0
      from_stop = inhibit and self.angle_inhibit_origin_speed < CarControllerParams.ANGLE_INHIBIT_ORIGIN_SPEED
      stock_inhibit = inhibit and (self.angle_inhibit_road_frames < ANGLE_STOCK_GATE_FRAMES if from_stop else
                                   self.angle_inhibit_frames < ANGLE_STOCK_GATE_FRAMES)
      owned = self.angle_own_age < ANGLE_OWN_FRAME_FRAMES
      stock_gate_open = not stock_inhibit and self.angle_unpressed_frames >= ANGLE_STOCK_OVERRIDE_FRAMES
      # The car's own lane keep switched off, or re-arming after it came back, is the driver's setting, not a fault: the
      # EPS stays in stock standby by design and stockLkasOff / the re-arm says so. Not counted, as the torque path never
      # raises its refusal for it (update_lkas_state); the re-arm only for the torque path's LKAS_REARM_FAULT_T.
      lkas_setting_off = ret.invalidLkasSetting or (self.lkas_arming and self.lkas_arming_frames < LKAS_REARM_FAULT_FRAMES)
      counting = owned and stock_gate_open and not self.angle_fb.ready and not lkas_setting_off
      self.angle_unavailable_frames = min(self.angle_unavailable_frames + 1, 10000) if counting else 0
      other_fault = ret.steerFaultTemporary
      # The EPS should be talking now (its telemetry timeout counts only then: a closing frame lost at a stop is no fault),
      # and the driver's sustained hand, which lets a run-start refusal wait (angle.ENGAGE_ACCEPT_S)
      self.angle_fb.hands_on = hands_on
      self.angle_fb.set_stream_expected(owned and stock_gate_open)
      # item I's lost-authority wait (angle.AUTH_WAIT_S) counts only while the stream is expected
      self.angle_fb.auth_tick(owned and stock_gate_open)
      # A latched EPS fault (FAULT, or REASON 15 TRACK_FAULT: the EPS ended steering itself), a refused run start or a
      # telemetry timeout. At once and at any speed; it clears when the check does.
      monitor = self.angle_fb.monitor_blocked
      # the first reference of the host process gets ANGLE_FIRST_LATCH_ALERT_T, once: a wait that runs out into the alert
      # spends it (first_latch_spent) and later ones get ANGLE_UNAVAILABLE_ALERT_T; a wait that changes cause keeps its frames
      # and falls back to ANGLE_UNAVAILABLE_ALERT_T
      first_latch = self.angle_fb.first_latch_wait
      alert = ANGLE_FIRST_LATCH_ALERT_FRAMES if first_latch else ANGLE_UNAVAILABLE_ALERT_FRAMES
      unavailable = (self.angle_unavailable_frames >= alert and
                     ret.vEgoRaw >= CarControllerParams.ANGLE_UNAVAILABLE_ALERT_MIN_SPEED)
      if unavailable and first_latch:
        self.angle_fb.first_latch_spent = True
      angle_fault = unavailable or monitor
      ret.steerFaultTemporary |= angle_fault
      self.angle_fault_cause = self.angle_fb.cause if angle_fault else Cause.NONE
      self.angle_fault_self_clearing = (angle_fault and not other_fault and not monitor and
                                        self.angle_fault_cause in SELF_CLEARING_CAUSES and
                                        self.angle_unavailable_frames < ANGLE_SELF_CLEARING_FRAMES)

    self.acc_active_last = ret.cruiseState.enabled

    btns = cp.vl["CRZ_BTNS"]
    self.crz_btns_counter = btns["CTR"]

    # camera signals
    self.cam_lkas = cp_cam.vl["CAM_LKAS"]
    self.cam_laneinfo = cp_cam.vl["CAM_LANEINFO"]
    self.hbc_request = cam_laneinfo_fresh and self.cam_laneinfo["BIT2"] == 1
    # The EPS's own fault; the camera's ERR_BIT_1 follows it (docs/zoompilot/mazda-lateral.md).
    ret.steerFaultPermanent = cp.vl["STEER_RATE"]["LKAS_FAULT"] == 1
    if self.angle_eps:
      # a build or layout this code does not speak, or a calibration the EPS refuses: never DRIVE
      ret.steerFaultPermanent |= self.angle_fb.permanent_fault

    # Decode distance, set-speed, resume, cancel, and main-button events.
    prev_distance_button = self.distance_button
    prev_accel_button = self.accel_button
    prev_decel_button = self.decel_button
    prev_cancel_button = self.cancel_button
    prev_resume_button = self.resume_button
    prev_main_button = self.main_button
    self.distance_button = btns["DISTANCE_LESS"]
    self.distance_more_button = btns["DISTANCE_MORE"]
    # SET_P is the wheel's increase button; RES is a distinct resume button.
    self.accel_button = btns["SET_P"]
    self.decel_button = btns["SET_M"]
    # Publish CAN_OFF so ICBM does not transmit over a physical cancel press.
    self.cancel_button = btns["CAN_OFF"]
    self.resume_button = btns["RES"]
    # The MRCC main button sets MODE_X, MODE_Y or both (main-on and the KE's main-off).
    self.main_button = int(btns["MODE_X"] == 1 or btns["MODE_Y"] == 1)
    MadsCarState.update_mads(self, ret, can_parsers)

    ret.buttonEvents = [
      *create_button_events(self.distance_button, prev_distance_button, {1: ButtonType.gapAdjustCruise}),
      *create_button_events(self.accel_button, prev_accel_button, {1: ButtonType.accelCruise}),
      *create_button_events(self.decel_button, prev_decel_button, {1: ButtonType.decelCruise}),
      *create_button_events(self.cancel_button, prev_cancel_button, {1: ButtonType.cancel}),
      *create_button_events(self.resume_button, prev_resume_button, {1: ButtonType.resumeCruise}),
      *create_button_events(self.main_button, prev_main_button, {1: ButtonType.mainCruise}),
      # A held press of this button must freeze ICBM through the cruise button timers in the openpilot tree.
      *create_button_events(self.mrcc_button, self.prev_mrcc_button, {1: ButtonType.mainCruise}),
      *create_button_events(self.tja_button, self.prev_tja_button, {1: ButtonType.lkas}),
      *self.main_on_lkas_events(ret, btns),
    ]

    CarStateExt.update_ext(self, ret, ret_sp, can_parsers)

    return ret, ret_sp

  @staticmethod
  def get_can_parsers(CP, CP_SP):
    pt_messages = [
      # Only cars with the navigation SD card send the map speed limit.
      ("NAV_SPEED_LIMIT", float("nan")),
      # A missing frame reads as no head-up display, so it never gates canValid.
      ("CLUSTER_DISPLAY", float("nan")),
      # A body without the standstill hold never sends it a hold state, so it never gates canValid.
      ("EPB", float("nan")),
    ]
    if radar_teardown(CP):
      # Do not require liveness for frames intentionally absent after radar teardown.
      pt_messages.append(("CRZ_INFO", float("nan")))
      pt_messages.append(("RADAR_UDS_RESPONSE", float("nan")))
    elif CP.openpilotLongitudinalControl:
      # The race copies the live radar's CRZ_INFO, so it is checked like any vehicle message.
      pt_messages.append(("CRZ_INFO", 50))
    else:
      # Read for the radar's emergency braking only (stockAeb).
      pt_messages.append(("CRZ_INFO", float("nan")))
    if CP.openpilotLongitudinalControl:
      # The DSC's cruise-brake status only shapes the brake release, so it never gates canValid.
      pt_messages.append(("NEW_MSG_33", float("nan")))
    if radar_race(CP):
      # The accelerometer feeds only the logged coast line's grade, so it never gates canValid.
      pt_messages.append(("BRAKE", float("nan")))
    cam_messages = [
      # Read these optional camera messages without making them part of canValid.
      ("CAM_LANEINFO", float("nan")),
      ("CAM_SETTINGS", float("nan")),
      ("CAM_TRAFFIC_SIGNS", float("nan")),
      ("CAM_PEDESTRIAN", float("nan")),
    ]
    return {
      Bus.pt: CANParser(DBC[CP.carFingerprint][Bus.pt], pt_messages, 0),
      Bus.cam: CANParser(DBC[CP.carFingerprint][Bus.pt], cam_messages, 2),
      # Our own 0x243 frames the panda refused, reported back with src = bus + 0xC0. Sporadic by
      # nature, so never part of canValid or canTimeout.
      Bus.loopback: CANParser(DBC[CP.carFingerprint][Bus.pt], [("CAM_LKAS", float("nan"))], 192),
    }
