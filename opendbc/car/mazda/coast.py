"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The PCM's coast line: the accel the car makes coasting in its gear on this road. The PCM asks the DSC
to brake once the cruise request is BRAKE_ON_OFFSET under it, so between the line and the brake start
a request does nothing. Log only for now (docs/zoompilot/mazda-longitudinal.md, "The brake dead zone").

A port of the PX2G-188K2-H firmware's model (mazda_re/modules/pcm/brake_path_2026-12-11, sections 1
and 2; scripts/model.py and handoff.py), with its replay settings: fuel-cut torque -30 Nm above
1150 rpm and -8 Nm below (both fitted, the second on one event), and the grade as the accelerometer
less the wheel accel, low-passed 0.5 s, held through DSC braking and gear shifts and the 2 s after.
Replayed against 11 CX-5 segments: 98.5% of engaged frames agree on BRAKE_REQUEST and 15 of 15
starts land within 1 s. The cals are this PCM's; another engine or gearbox needs its own.
"""
from dataclasses import dataclass
import math

from opendbc.car import DT_CTRL

# 6-speed automatic ratios and final drive (0x0904326C..8C)
GEAR_RATIOS = {1: 3.552, 2: 2.022, 3: 1.452, 4: 1.000, 5: 0.708, 6: 0.599}
FINAL_DRIVE = 4.624
MASS = 1789.  # kg, 0x0902B76C
J_ENGINE = 0.071 + 0.1388  # kg m2, engine side, 0x09025978 + 0x09025974
J_WHEEL = 3.0336  # kg m2, wheel side, 0x0902B778
WHEEL_RADIUS = 2.199 / (2 * math.pi)  # m, from the 2.199 m circumference, 0x0903B8A4
ROAD_LOAD = (170.59, 0.42445, 0.039647)  # N at 0, per km/h, per (km/h)^2, 0x0902B788..90

TORQUE_FUEL_CUT = -30.  # Nm net at the converter, fitted to the logged brake starts (median -34, sd 17)
TORQUE_FIRED = -8.  # Nm at minimum firing, one logged event
FUEL_CUT_RPM = 1150.  # the PCM's own rule is not unpicked; the replay's switch

FADE_KPH = (2., 20.)  # the coast fades to 0 below 20 km/h, 0x0903B728/2C
COAST_TAU = 0.1  # s, Tustin low pass, 0x0903B764
BRAKE_ON_OFFSET = 0.15  # m/s2 under the coast line, table 0x092FE26C

GRADE_TAU = 0.5  # s
GRADE_HOLD = 2.  # s the grade stays frozen after DSC braking or a shift
OBSERVER_SLEW = 2.  # m/s3, the PCM's disturbance term


def road_load(v_kph: float) -> float:
  return ROAD_LOAD[0] + ROAD_LOAD[1] * v_kph + ROAD_LOAD[2] * v_kph ** 2


def coast_flat(v_kph: float, gear: int, rpm: float) -> float:
  """Level-road coasting accel in this gear (the PCM's 0x400190A4 at fuel cut, 0x400190A0 fired)."""
  ratio = GEAR_RATIOS.get(gear, 1.0)
  torque = TORQUE_FUEL_CUT if rpm >= FUEL_CUT_RPM else TORQUE_FIRED
  m_eff = MASS + J_ENGINE * (ratio * FINAL_DRIVE) ** 2 / WHEEL_RADIUS ** 2 + J_WHEEL / WHEEL_RADIUS ** 2
  return (torque * ratio * FINAL_DRIVE / WHEEL_RADIUS - road_load(v_kph)) / m_eff


def fade(c: float, v_kph: float) -> float:
  lo, hi = FADE_KPH
  if v_kph >= hi:
    return c
  if v_kph <= lo:
    return 0.
  return c * (v_kph - lo) / (hi - lo)


@dataclass
class CoastState:
  valid: bool = False
  coast_flat: float = 0.  # level road, before fade and filter
  grade: float = 0.  # the observer's term: subtracted from the coast
  coast: float = 0.  # the line: filtered, faded, on this road
  brake_line: float = 0.  # the request under which the PCM asks for brakes
  gear: int = 0
  fuel_cut: bool = False
  observer_frozen: bool = False


class CoastModel:
  def __init__(self):
    self.coast_f: float | None = None
    self.coast_prev = 0.
    self.grade_lpf: float | None = None
    self.grade_held = 0.
    self.observer = 0.
    self.frozen_until = -1.
    self.t = 0.
    self.gear_prev = 0
    self.out = CoastState()

  def update(self, v_ego: float, gear: int, rpm: float, acc_x: float, a_ego: float, dsc_braking: bool) -> CoastState:
    """One 100 Hz frame. gear is the gearbox's (GEAR.GEAR_BOX), 0 or out of range while unknown."""
    self.t += DT_CTRL
    v_kph = v_ego * 3.6
    known = gear in GEAR_RATIOS

    # the coast reference, faded and low-passed like the PCM's
    flat = coast_flat(v_kph, gear, rpm) if known else 0.
    c = fade(flat, v_kph) if known else self.coast_prev
    k = DT_CTRL / (2 * COAST_TAU + DT_CTRL)
    if self.coast_f is None:
      self.coast_f = c
      self.coast_prev = c
    self.coast_f = (c + self.coast_prev) * k - (2 * k - 1) * self.coast_f
    self.coast_prev = c

    # the grade: accelerometer less wheel accel, held while the DSC brakes, after it and after a shift
    if dsc_braking or (known and self.gear_prev in GEAR_RATIOS and gear != self.gear_prev):
      self.frozen_until = self.t + GRADE_HOLD
    if known:
      self.gear_prev = gear
    raw = acc_x - a_ego
    alpha = DT_CTRL / (GRADE_TAU + DT_CTRL)
    self.grade_lpf = raw if self.grade_lpf is None else self.grade_lpf + alpha * (raw - self.grade_lpf)
    frozen = self.t < self.frozen_until
    if not frozen:
      self.grade_held = self.grade_lpf
    step = OBSERVER_SLEW * DT_CTRL
    self.observer = min(max(self.grade_held, self.observer - step), self.observer + step)

    coast = self.coast_f - self.observer
    self.out = CoastState(valid=known and math.isfinite(coast), coast_flat=flat, grade=self.observer, coast=coast,
                          brake_line=coast - BRAKE_ON_OFFSET, gear=gear if known else 0,
                          fuel_cut=rpm >= FUEL_CUT_RPM, observer_frozen=frozen)
    return self.out
