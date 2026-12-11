#!/usr/bin/env python3
from opendbc.car import Bus, get_safety_config, structs
from opendbc.car.carlog import carlog
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.interfaces import CarInterfaceBase
from opendbc.car.mazda.carcontroller import CarController
from opendbc.car.mazda.carstate import CarState
from opendbc.car.mazda.mazdacan import crz_info_accel
from opendbc.car.mazda.radar_interface import RadarInterface
from opendbc.car.mazda.angle import ANGLE_MODEL_BODIES, ANGLE_MODEL_PLATFORM, FB_FAST_ADDR, FB_SLOW_ADDR, LKAS_ADDR, MARKER, SAS_ADDR, decode_m1
from opendbc.car.mazda.angle import MIN_STEER_SPEED as ANGLE_MIN_STEER_SPEED, STEER_ACTUATOR_DELAY as ANGLE_STEER_ACTUATOR_DELAY, \
  STEER_LIMIT_TIMER as ANGLE_STEER_LIMIT_TIMER
from opendbc.car.mazda.values import ANGLE_EPS_FW, DBC, DENSO_PCM_PREFIXES, G46L_RADAR_FW, LKAS_LIMITS, STEER_TO_ZERO_EPS_FW, race_pcm, \
  STEER_TO_ZERO_PLATFORMS, TORQUE_TUNES, CAR, CarControllerParams, MazdaFlags, MazdaSafetyFlags, WMI, platform_from_vin
from opendbc.car.vin import Vin, is_valid_vin
from opendbc.sunnypilot.car.mazda.values import MazdaFlagsSP


class CarInterface(CarInterfaceBase):
  CarState = CarState
  CarController = CarController
  RadarInterface = RadarInterface

  def __init__(self, CP, CP_SP):
    CarInterfaceBase.__init__(self, CP, CP_SP)
    # Radar teardown: the controller runs the radar session; carstate reads its outcome on the next update.
    self.CS.radar_session = self.CC.radar_session

  @staticmethod
  def configure_torque_tune(candidate, tune, steering_angle_deadzone_deg=0.0):
    # params.toml's tunes are on upstream's STEER_MAX in request counts (TUNE_SCALE). An override
    # rather than a conversion in _get_params, so sunnypilot's second call converts as well.
    CarInterfaceBase.configure_torque_tune(candidate, tune, steering_angle_deadzone_deg)
    lat_accel_factor, friction = TORQUE_TUNES.get(candidate, (tune.torque.latAccelFactor, tune.torque.friction))
    tune.torque.latAccelFactor = lat_accel_factor * CarControllerParams.TUNE_SCALE
    tune.torque.friction = friction / CarControllerParams.TUNE_SCALE

  @staticmethod
  def _get_params(ret: structs.CarParams, candidate, fingerprint, car_fw, alpha_long, is_release, docs) -> structs.CarParams:
    ret.brand = "mazda"
    ret.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.mazda)]

    # The G46L is the one radar known never to publish 0x361-0x366 on bus 0: parsing its
    # claimed bus would starve radarTracks behind a parser that never goes valid, so it runs
    # vision-only. Any other radar keeps the platform's word — an unlisted newer revision of
    # a working radar must not silently lose its tracks.
    g46l_radar = any(fw.ecu == 'fwdRadar' and fw.fwVersion.rstrip(b'\x00') in G46L_RADAR_FW for fw in car_fw)
    if g46l_radar:
      ret.flags |= MazdaFlags.G46L_RADAR.value
    ret.radarUnavailable = Bus.radar not in DBC[candidate] or g46l_radar

    # Every gen1 Mazda EPS is the same hardware; only the firmware differs. Steer-to-zero follows
    # the EPS firmware, so a donor-EPS swap carries it and older firmware in a 2022 body loses it.
    # Only an unread EPS (docs, a failed query) falls back to the platform: a forced CX-5 2022 or CX-8
    # fingerprint on an unlisted older EPS then gets the floor and its banner, not a silent latch.
    eps_fw = {fw.fwVersion for fw in car_fw if fw.ecu == 'eps'}
    steer_to_zero = not eps_fw.isdisjoint(STEER_TO_ZERO_EPS_FW) or (not eps_fw and candidate in STEER_TO_ZERO_PLATFORMS)
    # The panda enforces the measured envelope the controller runs on every gen1 EPS.
    ret.safetyConfigs[0].safetyParam |= MazdaSafetyFlags.EPS_HW.value
    if steer_to_zero:
      ret.flags |= MazdaFlags.STEER_TO_ZERO_EPS.value
    else:
      # Same envelope and tune; only the firmware's floor, latch semantics and alpha long differ.
      ret.minSteerSpeed = LKAS_LIMITS.DISABLE_SPEED * CV.KPH_TO_MS
      ret.flags |= MazdaFlags.LEGACY_FW_EPS.value

    # A modified EPS image reports '+' separators. The angle EPS steers by angle on any Mazda; any other
    # modified image is dashcam only: its torque behaviour is unknown here (angle.py, ANGLE_EPS_FW).
    if any(b'+' in fw for fw in eps_fw):
      if not eps_fw.isdisjoint(ANGLE_EPS_FW):
        ret.flags |= MazdaFlags.ANGLE_EPS.value
        ret.steerControlType = structs.CarParams.SteerControlType.angle
        if str(candidate) in ANGLE_MODEL_BODIES:
          # the panda row's vehicle model, on the CX-5 bodies it was built for
          model = CAR[ANGLE_MODEL_PLATFORM].config.specs
          ret.wheelbase, ret.steerRatio = model.wheelbase, model.steerRatio
          ret.centerToFront = model.wheelbase * model.centerToFrontRatio
          ret.tireStiffnessFactor = model.tireStiffnessFactor
        ret.safetyConfigs[0].safetyParam |= MazdaSafetyFlags.ANGLE.value
      else:
        carlog.error({"event": "mazdaModifiedEps", "hint": "dashcamOnly: modified EPS firmware not supported on this platform",
                      "eps_fw": sorted(fw.decode(errors="replace") for fw in eps_fw)})
        ret.dashcamOnly = True

    # Alpha long races the live radar's CRZ_INFO (mazda.h, mazda_race_build): the radar keeps
    # engagement, the dash, the standstill hold and the camera's AEB inputs, and openpilot keeps its
    # tracks. Offered wherever the platform has an MRCC radar. The EPS gate stays: a stock older EPS
    # cuts lateral below 45 kph, so stop-and-go would run unsteered. The angle EPS is a steer-to-zero
    # unit in either steering mode, so the race runs under angle steering too.
    ret.alphaLongitudinalAvailable = steer_to_zero and (Bus.radar in DBC[candidate] or g46l_radar)
    ret.openpilotLongitudinalControl = alpha_long and ret.alphaLongitudinalAvailable
    engine_fw = [fw.fwVersion for fw in car_fw if fw.ecu == 'engine']
    if race_pcm(engine_fw):
      ret.flags |= MazdaFlags.RACE_PCM.value
    if ret.openpilotLongitudinalControl:
      ret.safetyConfigs[0].safetyParam |= MazdaSafetyFlags.RADAR_RACE.value
      # Hold the bus over the PCM's reads unless it is a Denso part, which checks every frame: an
      # unknown or unread PCM gets the hold, which costs a Denso only bus time.
      if not engine_fw or not all(fw.startswith(DENSO_PCM_PREFIXES) for fw in engine_fw):
        ret.safetyConfigs[0].safetyParam |= MazdaSafetyFlags.PCM_HOLD.value
      # Stock MRCC owns engagement and the setpoint; openpilot owns the accel number.
      ret.pcmCruise = True
      ret.stopAccel = -1.0  # stock MRCC standstill command, raw -1024
      # Gas responds in 0-0.2 s, the friction brake in 0.75-0.85 s.
      ret.longitudinalActuatorDelay = 0.5

    carlog.debug({"event": "mazdaRadarVerdict", "radarUnavailable": ret.radarUnavailable,
                  "platformClaim": Bus.radar in DBC[candidate], "g46lRadar": g46l_radar, "steerToZeroEps": steer_to_zero})

    if 0x477 in fingerprint[0]:
      ret.flags |= MazdaFlags.HAS_BSM.value

    if ret.flags & MazdaFlags.ANGLE_EPS:
      # the angle loop runs in the EPS: no torque tune, its own delay and saturation timer (angle.py)
      ret.steerActuatorDelay = ANGLE_STEER_ACTUATOR_DELAY
      ret.steerLimitTimer = ANGLE_STEER_LIMIT_TIMER
      ret.minSteerSpeed = ANGLE_MIN_STEER_SPEED
    else:
      # lagd starts from this plus 0.2 s; CX-5 drives learn 0.30-0.34 s.
      ret.steerActuatorDelay = 0.14
      ret.steerLimitTimer = 0.8
      CarInterface.configure_torque_tune(candidate, ret.lateralTuning)

    ret.centerToFront = ret.wheelbase * 0.41

    return ret

  @staticmethod
  def _get_params_sp(stock_cp: structs.CarParams, ret: structs.CarParamsSP, candidate, fingerprint: dict[int, dict[int, int]],
                     car_fw: list[structs.CarParams.CarFw], alpha_long: bool, is_release_sp: bool, docs: bool) -> structs.CarParamsSP:
    ret.intelligentCruiseButtonManagementAvailable = True
    # MRCC holds 30 km/h at its floor in either unit mode: an imperial dash shows 19 (18.64 mph).
    ret.zoompilot.minimumSetSpeed = 30. * CV.KPH_TO_MS

    # A carried-forward CarPlatformBundle can disagree with the physical car after a
    # hardware swap or a branch switch without reinstall.
    # Oceania clusters over-read the held cruise speed (MazdaFlagsSP.OCEANIA_CLUSTER).
    if is_valid_vin(stock_cp.carVin) and Vin(stock_cp.carVin).wmi == WMI.OCEANIA_EXPORT:
      ret.flags |= MazdaFlagsSP.OCEANIA_CLUSTER.value

    vin_platform = platform_from_vin(stock_cp.carVin)
    if vin_platform is not None and vin_platform != str(candidate):
      carlog.warning({"event": "platformBundleVinMismatch", "bundle": str(candidate), "vin_platform": vin_platform,
                      "hint": "the selected platform bundle does not match the VIN's platform"})

    return ret

  def update(self, can_packets):
    """Latch the camera's last CAM_LANEINFO payload and staleness (carstate's freshness and the white-wheel
    HUD gate), and collect the race frames the panda put on the wire (CRZ_INFO echoed back as src 128)."""
    # card sends [(t, frames), ...]; the model tests send one bare (t, frames) tuple. CANParser.update takes both.
    if can_packets and not isinstance(can_packets[0], (list, tuple)):
      can_packets = [can_packets]
    raw, received = self.CS.cam_laneinfo_raw, False
    race_accels = []
    angle_fb = self.CS.angle_fb if self.CS.angle_eps else None
    own = 0
    for _t, frames in can_packets:
      if angle_fb is not None:
        # the newest CAN batch time: the clock AngleFeedback ages the telemetry on
        angle_fb.now_ns = max(angle_fb.now_ns, _t)
      for addr, dat, src in frames:
        if addr == 0x440 and src == 2 and len(dat) == 8:
          raw, received = bytes(dat), True
        elif addr == 0x21B and src == 128 and len(dat) == 8:
          race_accels.append(crz_info_accel(bytes(dat)))
        # the angle EPS's telemetry, checked frame by frame (angle.AngleFeedback): kept out of the parser.
        # 0x082 too, in the same arrival order, so THETA pairs with the wheel angle around it (RefCheck)
        elif angle_fb is not None and src == 0 and addr in (FB_FAST_ADDR, FB_SLOW_ADDR, SAS_ADDR):
          angle_fb.add_frame(addr, bytes(dat), _t)
        # openpilot's own M1 frames the panda sent (returned, src 128): openpilot owns 0x243 (carstate's no-DRIVE fault)
        elif angle_fb is not None and src == 128 and addr == LKAS_ADDR and len(dat) == 8 and decode_m1(dat)["marker"] == MARKER:
          own += 1
    self.CS.race_frames_this_update = race_accels
    self.CS.cam_laneinfo_raw = raw
    self.CS.angle_own_frames = own
    self.CS.cam_laneinfo_stale_frames = 0 if received else self.CS.cam_laneinfo_stale_frames + 1
    return super().update(can_packets)
