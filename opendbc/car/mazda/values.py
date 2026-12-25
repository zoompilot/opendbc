from dataclasses import dataclass, field
from functools import cache
from enum import Enum, IntFlag, StrEnum

from opendbc.car import Bus, CarSpecs, DbcDict, DT_CTRL, PlatformConfig, Platforms
from opendbc.car.carlog import carlog
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.structs import CarParams
from opendbc.car.docs_definitions import CarFootnote, CarHarness, CarDocs, CarParts, Column
from opendbc.car.fw_query_definitions import FwQueryConfig, Request, StdQueries
from opendbc.car.mazda.eps_model import PLATEAU_REQUEST, SLEW_COUNTS_PER_S, ceiling_lookup, flat_span, small_signal_gain
from opendbc.car.vin import Vin, is_valid_vin

Ecu = CarParams.Ecu


# Steer torque limits

class CarControllerParams:
  # The controller commands delivered torque (eps_model.py): actuators.torque x STEER_MAX is the
  # LKAS_EFFECTIVE it wants, and the carcontroller inverts the EPS's map into the 0x243 request.
  # Evidence for every constant: the Constants tables in docs/zoompilot/mazda-lateral.md.
  STEER_MAX = 1200                # delivered counts per unit torque: the scale every tune is on
  # The request envelope, mazda.h's MAZDA_EPS_HW_STEERING_LIMITS: the panda's safety tests take
  # their numbers from here.
  EPS_STEER_MAX = PLATEAU_REQUEST # the map's plateau below 40 km/h; theoretical max_steer 2047
  STEER_DELTA_UP = 10             # request increase per refresh
  STEER_DELTA_DOWN = 10           # request decrease per refresh
  # Between the map's knee and its plateau a request count moves the delivered torque a fifth to
  # a quarter as far, so a step there counts 2/7: 35 a frame inside it, which is the same 9 or so
  # delivered counts a frame as 10 gives below the knee. request_deltas() and mazda.h's
  # mazda_flat_span() are the two copies of this rule.
  STEER_DELTA_FLAT_NUM = 5        # counts added to a step ...
  STEER_DELTA_FLAT_DEN = 7        # ... per this many of its counts in that zone
  STEER_RT_DELTA = 320            # the panda's 250 ms allowance, widened by the same rule
  STEER_DRIVER_ALLOWANCE = 15     # allowed driver torque before start limiting
  STEER_DRIVER_MULTIPLIER = 15    # weight driver torque, tuned for the 2022 EPS
  STEER_DRIVER_FACTOR = 1         # from dbc
  # The EPS's own slew on delivered torque, per refresh: the command never leads what it applies.
  EPS_SLEW = SLEW_COUNTS_PER_S * DT_CTRL
  # The share of the command given up to a driver pushing against it, the same at every speed. The
  # EPS drops LKAS for 3 s once its filtered driver torque (0x240 reports it x 10/256) exceeds 768,
  # i.e. 30 counts here, against its own LKAS torque for 1.5 s; all of it is given up before that.
  STEER_OVERRIDE_BP = [STEER_DRIVER_ALLOWANCE, 27]  # opposing driver torque, counts
  STEER_OVERRIDE_V = [1., 0.]                       # fraction of the command kept
  STEER_STEP = 1  # 100 Hz
  # params.toml's tunes and the manual torque override are on upstream's STEER_MAX in request
  # counts. TUNE_STEER_MAX requested is gain x that delivered, the map's gain from 50 km/h (0.94)
  # where those single-number tunes are fitted; the speed-dep seeds carry the rest of the range.
  TUNE_STEER_MAX = 800
  TUNE_SCALE = STEER_MAX / (TUNE_STEER_MAX * small_signal_gain(100.))
  # Upstream's proportional gain is a constant ~90 delivered counts per degree of wheel error at
  # every speed. At a crawl this wheel sticks until ~450 counts and then slips at 50-70 deg/s,
  # and the EPS's slew takes 0.5-1 s to back off: the command limit-cycles. This scale on the
  # torque controller's kp ends it on the fitted plant (docs/zoompilot/mazda-lateral.md, "Crawl");
  # below 2 m/s it gives back gain, or the wheel stays stuck short of a parking-speed target.
  LOW_SPEED_KP_SCALE_LOOKUP = ([2., 3., 7.5], [0.6, 0.4, 1.])  # m/s, factor
  # The wheel-stop prediction's plant (WheelStopModel in opendbc/sunnypilot/car/lateral_tune.py),
  # fitted on the CX-5 2022 behind KSD5-3210X-C and used behind every steer-to-zero EPS: the slew
  # is the firmware's, the spring each car's own tune. docs/zoompilot/mazda-lateral.md,
  # "Stopping the wheel on target".
  WHEEL_STOP_DAMPING_LOOKUP = ([0.75, 1.6], [4.5, 2.5])  # m/s, delivered counts per deg/s of wheel rate
  WHEEL_STOP_LAG = 0.1                                   # s: the firmware answers a reversal in 12 to 40 ms; the rest is the loop
  WHEEL_STOP_SPRING_MIN = 3.5                            # delivered counts per deg: tyre scrub, what is left at a crawl
  WHEEL_STOP_SPEED_FADE = ([3., 4.5], [1., 0.])          # m/s, factor: above it the tunes' own damping does as well or better
  # The delivered ceiling by speed: the map's plateau, then the speed limit (1117 counts to 30 km/h,
  # 995 at 40, 622 from 50). controlsd sees saturation there. Legacy firmware shares the tune and
  # adds only the 45 kph floor.
  EPS_CEILING_LOOKUP = ceiling_lookup()

  ACCEL_MAX = 2.0   # m/s2
  ACCEL_MIN = -3.5  # m/s2
  # CRZ_INFO.ACCEL_CMD resolution: stock's holds sit at raw -1024 and -410, i.e. -1.0 and -0.4 m/s2.
  ACCEL_CMD_LSB = 1 / 1024  # m/s2 per count

  # The accel request to the panda's race slot, or under the radar teardown CRZ_INFO/CRZ_CTRL, at
  # the radar's own 50 Hz (100 Hz control frames).
  LONG_STEP = 2
  # Radar teardown (MazdaFlags.RADAR_TEARDOWN): the stand-in radar static and track frames at 10 Hz.
  RADAR_STEP = 10
  FSC_SETTLE_T = 1.0           # two CAM_LANEINFO frames past the camera's boot marker before the teardown may start
  STOCK_RADAR_ALIVE_T = 0.05   # a normal CRZ_INFO gap; it does not establish ownership
  STOCK_RADAR_GUARD_T = 1.27   # silence before ownership is trusted, ~12x the longest stock gap
  STOCK_RADAR_ACK_GUARD_T = 0.25  # the same once the radar acknowledged our programming request
  # Both PEDALS cruise bits low this many samples (100 Hz) is a main-off under the teardown; mazda_teardown.h's
  # MAZDA_MAIN_OFF_DEBOUNCE.
  MAIN_OFF_DEBOUNCE_SAMPLES = 10

  # The PCM echoes the accel it accepted in 0x21F (LSB 0.0315). Each echo frame is ours when it is
  # within RACE_ECHO_TOL of a race frame the panda sent in the last RACE_ECHO_WINDOW_T (the PCM
  # samples every 50 ms and echoes 40-60 ms behind), the radar's when it matches only the radar's
  # command, else stale. The race is lost on RACE_RADAR_TAKEN echo frames (50 Hz) of the radar's
  # command in RACE_RADAR_TAKEN_WINDOW_T, two of the PCM's samples, or on stale echoes for RACE_FREEZE_T (the
  # PX2G-188K2-F freeze, route 21d103861daeed11/163; PXFG-188K2-C reads stale for up to 0.2 s).
  # 17 race drives on five PCMs took the radar's command only under gas (when the panda still
  # stopped racing for a press), at cruise-off and as the race starts, so nothing is counted until
  # RACE_SETTLE_T after the race's start: the echo trails it by up to 110 ms.
  # The measurement of the PCM's read (panda race_cal.h): the request's accel, a deceleration only
  RACE_READ_ACCEL_MAX = -0.2      # m/s2
  RACE_READ_ACCEL_MIN = -1.4
  RACE_READ_ACCEL_STEP = 0.08
  RACE_ECHO_TOL = 0.1             # m/s2
  RACE_ECHO_WINDOW_T = 0.15       # s
  RACE_RADAR_TAKEN = 5            # echo frames
  RACE_RADAR_TAKEN_WINDOW_T = 1.0  # s
  RACE_FREEZE_T = 0.3             # s
  RACE_SETTLE_T = 0.2             # s

  CAM_LANEINFO_FRESH_T = 1.5   # longer than one ~2 Hz CAM_LANEINFO period

  # The steer-to-zero EPS engaged but refusing torque (LKAS_BLOCK without TRACK_STATE) this long at
  # road speed, with torque asked for during it, is a lost steering stream: the steerFaultTemporary
  # banner. 63 h of drives: 5 such, every one a real dropout; lateral switched off never arms it.
  STEER_REFUSED_ALERT_T = 1.0
  STEER_REFUSED_ALERT_MIN_SPEED = 12. * CV.MPH_TO_MS

  # The car's lane keep back on, the EPS holds LKAS_BLOCK for ~3 s whatever it is sent.
  LKAS_REARM_T = 3.0           # no lift of the block counts before this
  LKAS_REARM_FAULT_T = 4.0     # the block it raises is not a fault for this long

  # The angle EPS not ready this long while openpilot's frames reach it, at road speed, is steerFaultTemporary.
  ANGLE_UNAVAILABLE_ALERT_T = 1.0
  # Until the first reference of the host process (AngleFeedback.first_latch_wait: no REF_LATCHED yet, nothing else wrong), the
  # same count waits this long instead, once per host process (first_latch_spent): the longest logged first latch took 2.71 s
  # (revision 3.3 H3)
  ANGLE_FIRST_LATCH_ALERT_T = 3.0
  # a self-clearing cause (angle.SELF_CLEARING_CAUSES) may be shown silently for at most this long
  ANGLE_SELF_CLEARING_T = 5.0
  ANGLE_UNAVAILABLE_ALERT_MIN_SPEED = 12. * CV.MPH_TO_MS  # the torque path's refusal alert speed (STEER_REFUSED_ALERT_MIN_SPEED)
  # The stock LKAS state the angle loop runs in (state 6) is left below 0.5 km/h of the EPS's own 0x202 speed and entered
  # again only after a debounce at 1.0 km/h or more (KSD5 0x4AD52 / 0x4AC66, ROM 0x56438 = 750 ticks, 3.0 s; a 1.5 s
  # driver override also drops it to that gate) [read in the EPS listing, eps_angle verify/standstill; owner logs:
  # LKAS_BLOCK clears a median 3.04 s after 1 km/h in 386 starts]. Revision 2.5's engage seed shortens that debounce
  # after a stop to the calibration's seed_n ticks (25 to 750; 125 = 0.5 s on cal_fd_r5 and cal_target_r5) when its
  # conditions hold; a driver override, the camera's fields and the first engagement after ignition keep stock's 3.0 s.
  # Through it the EPS reports STOCK_INHIBIT, then nothing once stock's fade ends, as designed, so the no-DRIVE fault
  # waits it out, judged on the bus and not on a model of the timing: 0x241 LKAS_BLOCK (stock state not 6) or the
  # telemetry's STOCK_INHIBIT, as the torque path's old non-delivery alert judged a block: one that began below
  # ANGLE_INHIBIT_ORIGIN_SPEED is the standby from a stop and counts only after ANGLE_STOCK_GATE_T in a row at
  # ANGLE_UNAVAILABLE_ALERT_MIN_SPEED or above without steeringPressed (the debounce, whatever N is, is over by then); one
  # that began rolling counts after ANGLE_STOCK_GATE_T from its onset or from the last steeringPressed (stock's 3.0 s
  # always applies there); and no steeringPressed for ANGLE_STOCK_OVERRIDE_T.
  ANGLE_STOCK_GATE_T = 3.5
  ANGLE_INHIBIT_ORIGIN_SPEED = 1.0  # m/s; the torque path's STEER_UNDELIVERED_ALERT_ORIGIN_SPEED until it moved to TRACK_STATE
  ANGLE_STOCK_OVERRIDE_T = 5.0
  # steeringPressed on the angle EPS is the torque path's own rule since 2026-12-10 (carstate.py: LKAS_LIMITS.STEER_THRESHOLD,
  # 15 counts of 0x240, 5 frames), which is also Tesla's, Ford's, PSA's and VW MEB's shape. It was 0.5 s over 15 counts,
  # on the reading that hands-off runs over 15 counts last up to 0.42 s (eps_angle override/tables dist_runs.md). Those runs
  # are the hand arriving about 0.4 s before the EPS's hands-off flag clears, real presses (override/REPORT.md line 106);
  # with the flag still set 0.6 s later the longest run over 15 counts is 40 ms in 23 h, and in 31.6 h of hands-off torque
  # mode 3 runs reach 50 ms and 1 reaches 100 ms. On the three angle drives (12 min strictly hands-off) the torque never
  # passed 13 counts. The 0.5 s missed 2 of 5 lane-change nudges on route 0000016a, both 0.44 s long (drive3_plans
  # NUDGE_REPORT); replayed, the torque path's rule starts the lane change in 14 of 14 blinker windows with a push (12
  # before), with the wheel a median 2.1 deg from where the push began instead of 7.3, and reports no press hands-off.
  # openpilot's own frames count as reaching the EPS while the panda returned one (src 128) in this long
  ANGLE_OWN_FRAME_T = 0.1

  CANCEL_SETTLE_T = 0.2       # s a cancel request must hold before the first press; the car answers its own inside it

  # Relax the command after the body ECU takes ownership of the brake hold.
  ACCEL_HOLD_LATCHED = -ACCEL_CMD_LSB  # m/s2, raw -1

  # Match stock's ACCEL_CMD ceiling during a latched release pulse.
  ACCEL_RESUME_PULSE_MAX = 250 * ACCEL_CMD_LSB  # m/s2, raw 250, latched releases only

  # Match stock's one-frame relaxation and subsequent release ramp.
  ACCEL_RELEASE_BAND = -260 * ACCEL_CMD_LSB  # m/s2, raw -260, the one-frame relax target at a never-latched release
  ACCEL_RELEASE_RAMP = 25 * ACCEL_CMD_LSB * 50  # m/s3, stock's release ramp (+25 raw per 50 Hz frame)

  # Permit a bounded breakaway ramp because Mazda longitudinal control has no integrator.
  ACCEL_BREAKAWAY_MAX = 1.45  # m/s2, ceiling for the still-stopped release ramp
  ACCEL_BREAKAWAY_OVERSHOOT = 0.75  # m/s2 above the plan the still-stopped ramp may climb
  ACCEL_BREAKAWAY_RAMP = 2.5  # m/s3, teardown's still-stopped climb once past stock's release frames

  # Positive command ceiling and build rate by speed. In town the plan already limits jerk, so the
  # build matches the 3-4 m/s3 other ports send and the ceiling only binds from 11 m/s. At highway
  # speed both follow stock MRCC (ceiling under stock's 1.05 from 14 m/s, build stock's 0.6 from
  # 20) to hold the gear. Positive commands only, so braking is never held longer than the plan asks.
  ACCEL_CEILING_BP = [11., 14., 18., 25.]  # m/s
  ACCEL_CEILING_V = [ACCEL_MAX, 0.95, 0.85, 0.65]  # m/s2
  ACCEL_BUILD_BP = [12., 16., 20.]   # m/s
  ACCEL_BUILD_V = [3.0, 0.8, 0.6]  # m/s3
  # Stock's throttle lift rate, while the plan is still >= 0; a brake request skips it.
  ACCEL_LIFT_LIMIT = -2.0  # m/s3
  # Once the DSC brakes for the cruise request the PCM holds the engine at fuel cut until the
  # command passes its release threshold, coasting accel plus ~0.3 (0.15 to 0.2 on the flat, up to
  # 0.45 in the low gears). A plan back at zero or above walks the command up to at most this,
  # at this rate, for no longer than this, until the DSC lets go.
  ACCEL_BRAKE_RELEASE_MAX = 0.45   # m/s2
  ACCEL_BRAKE_RELEASE_RAMP = 1.5   # m/s3
  ACCEL_BRAKE_RELEASE_T = 0.75     # s
  # Under the race the DSC's report ends the release instead: the PCM keeps the engine at fuel cut until it
  # falls and gives torque back the frame it does, so the command drops back to the plan then and a longer
  # attempt costs nothing. The walk stops at the p90 of the command the DSC let go at, by speed (196 openpilot
  # let-gos with the command above 0, 1,566 segments; the old 0.45 cap was touched 3 times). The bound
  # outlasts 92 to 97% of those releases. Below 3 m/s the PCM also drops its brake request above +0.3.
  ACCEL_BRAKE_RELEASE_BP = [7., 10., 15., 20.]       # m/s
  ACCEL_BRAKE_RELEASE_V = [0.45, 0.35, 0.27, 0.23]  # m/s2
  ACCEL_BRAKE_RELEASE_T_RACE = 1.5                  # s
  # Limit upward plan-command slew in the brake region without delaying braking response.
  ACCEL_WINDUP_LIMIT = 4.0 * DT_CTRL     # m/s2 per frame
  ACCEL_WINDDOWN_LIMIT = -10.0 * DT_CTRL  # m/s2 per frame, clips only the p99.9+ steps

  @classmethod
  def request_delta(cls, last: int, new: int) -> int:
    """The step the panda allows from one request to the next: mazda_tx_hook's rate."""
    return (cls.STEER_DELTA_UP * cls.STEER_DELTA_FLAT_DEN + cls.STEER_DELTA_FLAT_NUM * flat_span(last, new)) // cls.STEER_DELTA_FLAT_DEN

  @classmethod
  @cache  # every frame; `last` is bounded by EPS_STEER_MAX
  def request_deltas(cls, last: int) -> tuple[int, int]:
    """(up, down): the largest steps from `last` away from zero and toward it that the panda
    allows. Every smaller step in the same direction is allowed too: a step's allowance grows
    by at most 5/7 of a count per count."""
    def largest(sign: int) -> int:
      step = cls.STEER_DELTA_UP
      while cls.request_delta(last, last + sign * (step + 1)) >= step + 1:
        step += 1
      return step
    away = 1 if last >= 0 else -1
    return largest(away), largest(-away)

  def __init__(self, CP):
    # Use a sample window and margin to stay inside panda's fresher driver-torque envelope.
    self.STEER_DRIVER_SAMPLES = 10
    self.STEER_DRIVER_MARGIN = 2


@dataclass
class MazdaCarDocs(CarDocs):
  package: str = "All"
  car_parts: CarParts = field(default_factory=CarParts.common([CarHarness.mazda]))
  footnotes: list[Enum] = field(default_factory=lambda: [Footnote.COMMA_POWER_REQUIRED])
  requires_comma_power: bool = True


class Footnote(Enum):
  COMMA_POWER_REQUIRED = CarFootnote(
    "Mazda vehicles <b>require</b> comma power installation.",
    Column.MAKE, setup_note=True)


@dataclass(frozen=True, kw_only=True)
class MazdaCarSpecs(CarSpecs):
  tireStiffnessFactor: float = 0.7  # not optimized yet


@dataclass(frozen=True, kw_only=True)
class MazdaCX5_2022CarSpecs(CarSpecs):
  tireStiffnessFactor: float = 1.0


class MazdaFlags(IntFlag):
  # GEN1 platforms share CAN messages and camera hardware.
  GEN1 = 1

  # EPS firmware that steers to zero: no speed floor, the 1200-count low-speed scale, and
  # LKAS_TRACK_STATE standby semantics.
  STEER_TO_ZERO_EPS = 2
  # Every other gen1 Mazda EPS: the same hardware on firmware that keeps the 45 kph floor. Same
  # envelope and tune; the floor, the start-up hold, the refusal alert and alpha long stay with
  # steer-to-zero.
  LEGACY_FW_EPS = 4
  # Everything keyed on the measured hardware rather than on what the firmware permits.
  EPS_HW = STEER_TO_ZERO_EPS | LEGACY_FW_EPS

  # The G46L radar's dialect bit; see G46L_RADAR_FW below.
  G46L_RADAR = 8

  # Blind spot frame 0x477 present. 16 was the moving radar takeover until 2026-10: do not reuse
  # it, older logs carry it.
  HAS_BSM = 32

  # The KSD5 EPS with the in-EPS angle loop (wire protocol M1, angle.py): openpilot steers by angle.
  ANGLE_EPS = 128

  # Alpha long by radar teardown, the default: the radar is put in its programming session over UDS and
  # openpilot stands in for it (radar_session.py). Cleared where the driver picks the race (long_mode.py).
  RADAR_TEARDOWN = 256

  # With ANGLE_EPS: the EPS answers V6's part number (V6_EPS_FW), so its build has to be V6's, and any other angle EPS's must not.
  ANGLE_EPS_V6 = 1024
  # 512 was RACE_PCM until 2026-12: race_offered reads the engine part from carFw instead, since a cached
  # CarParams from before the flag hid the radar method until the next car start. Do not reuse it.


class MazdaSafetyFlags(IntFlag):
  # Longitudinal by radar teardown (MazdaFlags.RADAR_TEARDOWN): the radar silenced over UDS and its
  # frames replaced. Never set with RADAR_RACE.
  LONG = 1
  # Selects the measured EPS envelope in panda safety; the interface sets it on every gen1 EPS.
  # 4 was the legacy-firmware copy of this bit until 2026-10: do not reuse it, an older car side
  # may still send it.
  EPS_HW = 2
  # Longitudinal by racing the live radar's CRZ_INFO (mazda_race.h, mazda_race_build).
  RADAR_RACE = 8
  # 16 selected the race's bus hold (PCM_HOLD) until the race held on every PCM; the panda ignores it.
  # Parked race calibration (the Radar race test in Developer settings, raceprobed): the race runs only with
  # the radar's ACC off and the car stopped. Never set by the car interface.
  RACE_PROBE = 32
  # The angle EPS (MazdaFlags.ANGLE_EPS): 0x243 carries M1 angle frames only, checked against the
  # CX-5 2022 vehicle model and gated on the EPS's fresh 0x6B2.
  ANGLE = 64


class WMI(StrEnum):
  JAPAN_PASSENGER = "JM1"   # Japan-built passenger cars
  JAPAN_CROSSOVER = "JM3"   # Japan-built crossovers, North America
  EXPORT_CROSSOVER = "JM7"  # Japan-built crossovers, export markets; same chassis and year fields
  MEXICO_PASSENGER = "3MZ"  # Mazda de Mexico (Mazda 3)
  # Export VINs without a model-year field use the EPS-swap fallback.
  OCEANIA_EXPORT = "JM0"


@dataclass
class MazdaPlatformConfig(PlatformConfig):
  dbc_dict: DbcDict = field(default_factory=lambda: {Bus.pt: 'mazda_2017', Bus.radar: 'mazda_2017'})
  flags: int = MazdaFlags.GEN1
  wmis: set[WMI] = field(default_factory=set)
  chassis_codes: set[str] = field(default_factory=set)
  years: set[str] = field(default_factory=set)


class CAR(Platforms):
  MAZDA_CX5_KE = MazdaPlatformConfig(
    [MazdaCarDocs("Mazda CX-5 2012-16")],
    MazdaCarSpecs(wheelbase=2.7, steerRatio=18.1),  # steer ratio from the 2022 CX-5: same rack hardware
    # This radar does not publish 0x361-0x366 tracks on bus 0.
    dbc_dict={Bus.pt: 'mazda_2017'},
    wmis={WMI.JAPAN_CROSSOVER, WMI.EXPORT_CROSSOVER}, chassis_codes={'KE'}, years={'C', 'D', 'E', 'F', 'G'},  # 2012-16
  )
  MAZDA_CX5 = MazdaPlatformConfig(
    [MazdaCarDocs("Mazda CX-5 2017-21")],
    MazdaCarSpecs(wheelbase=2.7, steerRatio=18.1),  # steer ratio from the 2022 CX-5: same rack hardware
    wmis={WMI.JAPAN_CROSSOVER, WMI.EXPORT_CROSSOVER}, chassis_codes={'KF'}, years={'H', 'J', 'K', 'L', 'M'},  # 2017-21
  )
  MAZDA_CX9 = MazdaPlatformConfig(
    [MazdaCarDocs("Mazda CX-9 2016-20")],
    MazdaCarSpecs(wheelbase=2.93, steerRatio=17.6),
    # This radar does not publish 0x361-0x366 tracks on bus 0.
    dbc_dict={Bus.pt: 'mazda_2017'},
    wmis={WMI.JAPAN_CROSSOVER, WMI.EXPORT_CROSSOVER}, chassis_codes={'TC'}, years={'G', 'H', 'J', 'K', 'L'},  # 2016-20
  )
  MAZDA_3 = MazdaPlatformConfig(
    [MazdaCarDocs("Mazda 3 2017-18")],
    MazdaCarSpecs(wheelbase=2.7, steerRatio=14.0),
    wmis={WMI.JAPAN_PASSENGER, WMI.MEXICO_PASSENGER}, chassis_codes={'BN'}, years={'H', 'J'},  # 2017-18
  )
  MAZDA_6 = MazdaPlatformConfig(
    [MazdaCarDocs("Mazda 6 2017-20")],
    MazdaCarSpecs(wheelbase=2.83, steerRatio=15.5),
    wmis={WMI.JAPAN_PASSENGER}, chassis_codes={'GL'}, years={'H', 'J', 'K', 'L', 'M'},  # 2017-21
  )
  MAZDA_CX9_2021 = MazdaPlatformConfig(
    [MazdaCarDocs("Mazda CX-9 2021-23", video="https://youtu.be/dA3duO4a0O4")],
    MazdaCarSpecs(wheelbase=2.93, steerRatio=17.6),
    # 2021-23 in North America; export markets kept the TC through 2025 (a JM7 TC S VIN attested)
    wmis={WMI.JAPAN_CROSSOVER, WMI.EXPORT_CROSSOVER}, chassis_codes={'TC'}, years={'M', 'N', 'P', 'S'},
  )
  MAZDA_CX5_2022 = MazdaPlatformConfig(
    [MazdaCarDocs("Mazda CX-5 2022-25")],
    MazdaCX5_2022CarSpecs(wheelbase=2.698, steerRatio=18.1),  # learned; factory spec 15.5
    wmis={WMI.JAPAN_CROSSOVER, WMI.EXPORT_CROSSOVER}, chassis_codes={'KF'}, years={'N', 'P', 'R', 'S', 'T'},  # 2022-26; NA 2026 is KM
  )
  MAZDA_CX8_2023 = MazdaPlatformConfig(
    [MazdaCarDocs("Mazda CX-8 2023")],
    # Three-row CX-5 derivative on the CX-9 wheelbase (chassis KG): the CX-9 specs stand in. It has no
    # VIN year field to decode, so it fingerprints by firmware alone (docs/zoompilot/mazda-fingerprinting.md).
    MAZDA_CX9_2021.specs,
  )


class LKAS_LIMITS:
  STEER_THRESHOLD = 15
  DISABLE_SPEED = 45    # kph
  ENABLE_SPEED = 52     # kph


# (latAccelFactor, friction) on params.toml's scale for a platform whose params.toml entry is
# borrowed: the CX-5 2022's own learned values, not the CX-9 2021's (docs/zoompilot/lateral-tune.md).
TORQUE_TUNES = {
  CAR.MAZDA_CX5_2022: (1.222, 0.154),
}


# Keep steer-to-zero firmware synchronized with the STEER_TO_ZERO_PLATFORMS EPS entries in fingerprints.py.
STEER_TO_ZERO_EPS_FW = {
  b'K0A1-3210X-A-00\x00\x00\x00\x00\x00\x00\x00\x00\x00',  # CX-8 2023 (Japan)
  b'KBST-3210X-A-00\x00\x00\x00\x00\x00\x00\x00\x00\x00',
  b'KSD5+3210X+C+00\x00\x00\x00\x00\x00\x00\x00\x00\x00',  # the angle EPS: KSD5-3210X-C plus the angle loop
  b'KSD5+3210X+D+00\x00\x00\x00\x00\x00\x00\x00\x00\x00',  # the same, V6 (build 0x16)
  b'KSD5-3210X-C-00\x00\x00\x00\x00\x00\x00\x00\x00\x00',
}

# The in-EPS angle loop on KSD5-3210X-C, wire protocol M1 (angle.py). One byte of the image turns every
# F188 separator into '+'. F188 does not tell the builds up to 0x15 apart: the run-time check is the (BUILD, CAL_ID)
# pair on the 0x6B3 IDENT page and LAYOUT 4 on every 0x6B3. Angle mode runs for an EPS on this list on any
# Mazda (angle.ANGLE_MODEL_BODIES); with angle mode off it steers by torque as the stock KSD5-C. Any other
# '+' EPS is dashcam only.
# V6 raises the stock limit table, which torque steering would use past all of V6's own checks, and the EPS names its build only in angle
# mode. So V6 has a number of its own: it never steers by torque (sunnypilot/car/mazda/angle_mode.py), and no openpilot from before it knows it.
V6_EPS_FW = b'KSD5+3210X+D+00\x00\x00\x00\x00\x00\x00\x00\x00\x00'
ANGLE_EPS_FW = {
  b'KSD5+3210X+C+00\x00\x00\x00\x00\x00\x00\x00\x00\x00',
  V6_EPS_FW,
}

# Platforms that ship the steer-to-zero EPS from the factory: what an unread EPS falls back to.
STEER_TO_ZERO_PLATFORMS = frozenset({CAR.MAZDA_CX5_2022, CAR.MAZDA_CX8_2023})

# ENGINE_DATA PEDAL_GAS (raw 0-4095) is a press above GAS_PRESSED_ON and stays one down to
# GAS_PRESSED_HOLD; the panda's MAZDA_GAS_PRESSED_ON/HOLD (safety/modes/mazda.h) are the same values,
# so openpilot's override and the panda's gas switch on the same frame. A foot
# resting on the pedal read 4-20 and flickered 0/nonzero every 50-150 ms without moving the car (route
# 98673c0899e64dff/00000194 t+301 at 88 km/h, 30 flips in 6 s; 7c735af5fce56485/00000260 t+319);
# counted as presses, each flip showed an override. The lightest press
# that moved the car read 52-84 (98673c0899e64dff/00000195 t+216). Light presses hover around 30-60,
# so the hold keeps one from flickering at the threshold.
GAS_PRESSED_ON = 32
GAS_PRESSED_HOLD = 16

# The 2016.5-era radar an EPS-swapped older body can keep: no tracks on bus 0, one static frame
# (docs/zoompilot/mazda-longitudinal.md). Stored unpadded and matched with nulls stripped.

# The race holds the bus on every PCM, Denso or Mitsubishi (why: mazda_race.h, mazda_race_slot).
# The platforms where the race is openpilot longitudinal's default, with no alpha switch (long_mode.py): the ones
# it has been driven on. Fleet (zoomlink, 2026-12-20): about 1,800 km on 17 cars and 13 engine parts since the hold
# fix of 2026-12-17 with no race lost: CX-5 2022-25 (15 cars: PW8G, PW67, PXFG and the PX2 letter series), Mazda 3
# (PYKB-188K2-B, 708 km), CX-9 2021 (PXM7-188K2-E), CX-8 (SH32-188K2-B). No petrol Mazda 6 has raced yet: a car
# the race does not work on is found by its first drives (the race trial, sunnypilot selfdrive/car/race_trial.py)
# and goes back to the radar teardown under alpha long. The older bodies stay under alpha long, the race a choice
# there, untested. Any of them needs a steer-to-zero EPS first (long_capable).
RACE_PLATFORMS = frozenset({CAR.MAZDA_CX5_2022, CAR.MAZDA_CX8_2023, CAR.MAZDA_CX9_2021, CAR.MAZDA_3, CAR.MAZDA_6})
# Engine parts the race is known not to work on (the PCM takes the radar's command or freezes): not offered there,
# on any platform. None now. SHBT-188K2-F (Mazda 6 diesel, the SH07-188K2-W code, which SH08-188K2-W shares) was, with
# 18 races lost in 159 km (zoomlink e35248afdcdb8f0f): the hold was timed to a guessed read, let go ahead of a read that
# came late, or was paused by two stray bus errors, and the panda does none of those since 2026-12-21.
RACE_DENIED_PCM_PREFIXES: tuple[bytes, ...] = ()


def race_denied(engine_fw: list[bytes]) -> bool:
  """Any engine part is one the race is known not to work on (RACE_DENIED_PCM_PREFIXES)."""
  return any(fw.startswith(RACE_DENIED_PCM_PREFIXES) for fw in engine_fw)


def g46l_radar(car_fw) -> bool:
  """The G46L is the one radar known never to publish 0x361-0x366 on bus 0: parsing its claimed bus would starve
  radarTracks behind a parser that never goes valid, so it runs vision-only. Any other radar keeps the platform's
  word: an unlisted newer revision of a working radar must not silently lose its tracks."""
  return any(fw.ecu == 'fwdRadar' and fw.fwVersion.rstrip(b'\x00') in G46L_RADAR_FW for fw in car_fw)


def steer_to_zero_eps(candidate, car_fw) -> bool:
  """Every gen1 Mazda EPS is the same hardware; only the firmware differs. Steer-to-zero follows the EPS firmware,
  so a donor-EPS swap carries it and older firmware in a 2022 body loses it. Only an unread EPS (docs, a failed
  query) falls back to the platform: a forced CX-5 2022 or CX-8 fingerprint on an unlisted older EPS then gets the
  floor and its banner, not a silent latch."""
  eps_fw = {fw.fwVersion for fw in car_fw if fw.ecu == 'eps'}
  return not eps_fw.isdisjoint(STEER_TO_ZERO_EPS_FW) or (not eps_fw and candidate in STEER_TO_ZERO_PLATFORMS)


def long_capable(candidate, car_fw) -> bool:
  """openpilot longitudinal can run on this car: a steer-to-zero EPS (a stock older EPS cuts lateral below 45 kph,
  so stop-and-go would run unsteered) and an MRCC radar. From the platform and the firmware alone, so it is known
  before CarParams is built; CarParams carries it as alphaLongitudinalAvailable."""
  return steer_to_zero_eps(candidate, car_fw) and (Bus.radar in DBC[candidate] or g46l_radar(car_fw))


def radar_teardown(CP) -> bool:
  """Longitudinal by radar teardown: set only together with openpilot longitudinal."""
  return bool(CP.flags & MazdaFlags.RADAR_TEARDOWN)

G46L_RADAR_FW = {
  b'G46L-67XA1-C',
}


class Buttons:
  NONE = 0
  SET_PLUS = 1
  SET_MINUS = 2
  RESUME = 3
  CANCEL = 4


def radar_race(CP) -> bool:
  """Longitudinal by the radar race: the panda splices openpilot's accel into the live radar's CRZ_INFO."""
  return any(cfg.safetyParam & MazdaSafetyFlags.RADAR_RACE for cfg in CP.safetyConfigs)


def platform_from_vin(vin: str) -> str | None:
  """The one platform the VIN's fields identify, or None when the VIN is unknown to
  every platform or ambiguous.

  Shared by the fuzzy firmware fallback and the selected-car/VIN mismatch warning.
  """
  if not is_valid_vin(vin):
    return None

  vin_obj = Vin(vin)
  chassis_code = vin_obj.vds[0:2]
  year = vin_obj.vis[0]

  candidates = {platform for platform in CAR
                if vin_obj.wmi in platform.config.wmis and chassis_code in platform.config.chassis_codes
                and year in platform.config.years}
  return str(next(iter(candidates))) if len(candidates) == 1 else None


def match_fw_to_car_fuzzy(live_fw_versions, vin, offline_fw_versions) -> set[str]:
  # After firmware matching fails, require VIN fields to identify one chassis platform.
  platform = platform_from_vin(vin)
  if platform is not None:
    carlog.error(f"Fingerprinted {platform} by VIN")
    return {platform}

  # Only export VINs without model-year data continue to the EPS-swap fallback.
  if not is_valid_vin(vin) or Vin(vin).wmi != WMI.OCEANIA_EXPORT:
    return set()

  # Export-car swaps require a recognized EPS and an engine that identifies one platform.
  eps_fw = live_fw_versions.get((0x730, None), set())
  if not eps_fw & STEER_TO_ZERO_EPS_FW:
    return set()

  engine_fw = live_fw_versions.get((0x7e0, None), set())
  candidates = {platform for platform, ecus in offline_fw_versions.items()
                if engine_fw & set(ecus.get((Ecu.engine, 0x7e0, None), []))}
  if len(candidates) != 1:
    return set()

  carlog.error(f"Fingerprinted {next(iter(candidates))} by engine firmware behind a steer-to-zero EPS swap")
  return {str(c) for c in candidates}

FW_QUERY_CONFIG = FwQueryConfig(
  # '+' separators mark a modified EPS image (ANGLE_EPS_FW)
  fw_version_regex=br"[A-Z0-9+-]{11,16}\x00{8,13}",
  requests=[
    # TODO: check data to ensure ABS does not skip ISO-TP frames on bus 0
    Request(
      [StdQueries.MANUFACTURER_SOFTWARE_VERSION_REQUEST],
      [StdQueries.MANUFACTURER_SOFTWARE_VERSION_RESPONSE],
      bus=0,
    ),
  ],
  match_fw_to_car_fuzzy=match_fw_to_car_fuzzy,
)

DBC = CAR.create_dbc_map()
