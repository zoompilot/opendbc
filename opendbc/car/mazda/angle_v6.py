"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The angle EPS V6 (build 0x16) on the host: log-only telemetry and checks for the first V6 drives (zoompilot-research
eps_angle v6_2026-12-21, V6_IMPL_SPEC.md W7 and V6-T1, D02 sections 5 and 10, D03, D05 M10). Nothing here feeds the
controller, the panda or an alert: carstate updates a LimitWatch after everything it acts on, and card_ext copies its
values to carStateSP for the logs and zoomlink's angle report. A failure inside it is logged once and turns it off.

- The applied ceiling and slew. The EPS sends no dlim or slew (D05 amendment A10); they follow from the image it runs (its
  CAL_ID, V6_ROWS: D03's rows), the raised flag on its LIMIT page and the speed on its SPEED page, computed here as the cave
  computes them (V6-C0, V6-C1), in table units (u) and 0x241 counts per second.
- Page LIMIT's flags counted over the drive (D06 section 9 item 8): ZONE, TWIN and RATE pages, and those that came while no
  hand was on the wheel (D02 section 10 stops a stage on a flag set hands-off).
- The wheel rate from this side's own 0x082 angle against 1.5 x rate_row(v) + 5 deg/s (D02 section 5, the rate half the EPS
  does not enforce), while the EPS steers: excursions, those hands-off, and the largest rate over the threshold. A second
  count against D02 section 10's stop line, 1.5 x rate_row(v) with no offset, hands-off only (D11 H3, G7).
- The EPS's speed (SPEED page SPD_USED) against carState's (vEgoRaw, the wheel speeds; D02 F6, recommended log-only).
- 0x241's applied command against the ceiling, frame by frame (D11 H2): a frame over the line the EPS quantizes the
  applied limit to, at the lower of the last two SPEED pages' speeds, while the EPS steers and in its release tail.
"""
from collections import deque
from enum import IntEnum

from opendbc.car import DT_CTRL
from opendbc.car.carlog import carlog
from opendbc.car.lateral import get_max_angle_delta_vm
from opendbc.car.mazda import angle
from opendbc.car.mazda.angle_v6_rows import MON6, RAISE_END_RAW, RAISED_RATE, RAISED_ROW, ROM_TABLES, STOCK_FLOOR, STOCK_ROW

# ---- the cave's rows, each with its own speeds: generated (angle_v6_rows.py), never typed here ----
RL6_CAP = MON6[0]                           # d_limit_v6's cap on the raised limiter rate, rl_q10
RL_Q10_STOCK = 5296                         # rl_q10 of stock's 909 counts/s
STOCK_SLEW_CNT = 909
SPEED_MAX_RAW = 600
# the ROM's slot-path limit table (the stock code interpolates it into 0xFFF8504E, the cave's L): stock (K) and raised (R), each its own
# speeds with its values, from the images' bytes: angle_v6_rows.ROM_TABLES

# ---- the images' rows, by the name angle.V6_IMAGES gives each listed CAL_ID; it lists only those a car may run, the two that raise
# nothing are proof fixtures ----
# rom: the ROM table variant; d_max: the main calibration's; raise_mask: the assist sets the raised rows apply to;
# ceil6 (u) and rl6 (rl_q10) on axis6, the row's own speeds (raw 0.5 km/h): every row names them
# PLACEHOLDER: the car runs one raised image, which R-S1's name stands for until it is final; its CAL_ID (angle.CAL_IDS_V6) comes from it
# v_end: the raw speed from which the cave takes stock's row, raised or not (angle_v6_rows.RAISE_END_RAW)
_RL6 = (RL_Q10_STOCK,) * 6
V6_ROWS = {
  "K-S0": {"rom": "K", "d_max": 1724, "raise_mask": 0x000, "ceil_floor": STOCK_FLOOR, "axis6": STOCK_ROW[0], "ceil6": STOCK_ROW[1], "rl6": _RL6},
  "R-S0": {"rom": "R", "d_max": 1724, "raise_mask": 0x120, "ceil_floor": STOCK_FLOOR, "axis6": STOCK_ROW[0], "ceil6": STOCK_ROW[1], "rl6": _RL6},
  "R-S1": {"rom": "R", "d_max": 2208, "raise_mask": 0x020, "ceil_floor": STOCK_FLOOR, "axis6": RAISED_ROW[0], "ceil6": RAISED_ROW[1], "rl6": RAISED_RATE,
           "v_end": RAISE_END_RAW},
}

# ---- D02 section 5: the wheel-rate flag ----
RATE_K = 1.5
RATE_OFF_DEG_S = 5.
RATE_WINDOW = 5                    # carState frames the wheel rate is taken over (50 ms; 0x082 comes every 15 ms)
RATE_Q8_CAP = 40960                # rate_row's cap, 250 deg/s in A/tick Q8
A_PER_TGT = 16                     # A (1/160 deg) per 0.1 deg
PANDA_RT_FRAMES_PER_S = 128        # the panda's sustained target rate (frames/s), as the spec's rate_row takes it

# ---- D11 H2: 0x241 against the ceiling ----
LKAS_Q = 5912                      # the EPS's own 0x241 quantization (STOCK_LIMITS): raw = u x 5912 >> 15 + 0x200
TAIL_S = 0.9                       # the release tail judged after the last steering frame (216 ticks = 0.864 s)


def image_of(firmware: tuple[int, int] | None) -> str | None:
  """The V6 image an IDENT pair names (angle.V6_IMAGES by CAL_IDS_V6), None for any other build or an unlisted CAL_ID."""
  if firmware is None or firmware[0] != angle.V6_BUILD:
    return None
  return dict(zip(angle.CAL_IDS_V6, angle.V6_IMAGES, strict=True)).get(firmware[1])


def interp6(tab, v: int, axis: tuple[int, ...]) -> int:
  """V6-C0: interp_floor's expressions on the speeds axis and their reciprocals floor(2^16 / segment); flat below the first."""
  v = max(axis[0], v)
  if v >= axis[5]:
    return tab[5]
  i = max(k for k in range(5) if axis[k] <= v)
  a0, a1 = axis[i], axis[i + 1]
  rq = (1 << 16) // (a1 - a0)
  if v == a0:
    return tab[i]
  if tab[i + 1] >= tab[i]:
    return tab[i] + (((tab[i + 1] - tab[i]) * ((v - a0) * rq)) >> 16)
  return tab[i + 1] + (((tab[i] - tab[i + 1]) * ((a1 - v) * rq)) >> 16)


def rom_line(axis, vals, v_raw: int) -> int:
  """A ROM limit table at v_raw exactly as the firmware computes it (spec consts.rom_line_fw): init 0x36068 stores each
  segment's slope as (|dy| << 15) // dx, the interpolation 0x35D14 returns y0 +- ((v - x0) x slope >> 15), the sign of dy
  choosing add or subtract. Flat below the first knot and from the last. On a falling segment this is up to 1 u above the
  floor form y0 + dy x (v - x0) // dx."""
  v = max(-SPEED_MAX_RAW, min(SPEED_MAX_RAW, v_raw))
  if v < axis[0]:
    return vals[0]
  for i in range(len(axis) - 1):
    if v < axis[i + 1]:
      dy, dx = vals[i + 1] - vals[i], axis[i + 1] - axis[i]
      step = ((v - axis[i]) * ((abs(dy) << 15) // dx)) >> 15
      return vals[i] + (step if dy >= 0 else -step)
  return vals[-1]


def rom_limit(v_raw: int, rom: str) -> int:
  """The ROM's slot-path limit word at v_raw, the L the cave runs under (spec consts.rom_limit_fw)."""
  return rom_line(*ROM_TABLES[rom], v_raw)


def ceiling(row: dict, v_raw: int, raised: bool) -> int:
  """The cave's own ceiling (u) before d_max and the ROM: the raised row under its end, else stock's."""
  if raised and v_raw < row.get("v_end", SPEED_MAX_RAW + 1):
    return max(interp6(row["ceil6"], v_raw, row["axis6"]), row["ceil_floor"])
  return max(interp6(STOCK_ROW[1], v_raw, STOCK_ROW[0]), STOCK_FLOOR)


def applied_limit(image: str, v_raw: int, raised: bool) -> int:
  """V6-C1's dlim (u) for an image at v_raw: the raised rows when raised, the stock line otherwise, under d_max and the ROM."""
  row = V6_ROWS[image]
  return min(row["d_max"], ceiling(row, v_raw, raised), rom_limit(v_raw, row["rom"]))


def cal_over_rom(image: str, rows: dict | None = None) -> list[int]:
  """D11 H4: the raw speeds 0..600 where an image's raised ceiling (max(interp6(ceil6), ceil_floor), under d_max) is above
  its ROM limit: there the ROM binds and STOCK_CLIP may set. rows: another row set (V6_ROWS by default)."""
  row = (rows or V6_ROWS)[image]
  return [v for v in range(SPEED_MAX_RAW + 1)
          if min(row["d_max"], ceiling(row, v, True)) > rom_limit(v, row["rom"])]


def ceiling_line(limit_u: int) -> int:
  """The 0x241 step (raw - 0x200) the EPS quantizes a limit of limit_u to, with one unit of margin: a frame above it on the
  positive side (below its negative on the other) is over the ceiling."""
  return ((limit_u + 1) * LKAS_Q) >> 15


def applied_slew(image: str, v_raw: int, raised: bool) -> int:
  """The limiter's slew (0x241 counts/s, rounded) for an image at v_raw: V6-C1's raised row, capped at RL6_CAP, or stock's 909."""
  if not raised:
    return STOCK_SLEW_CNT
  return (min(interp6(V6_ROWS[image]["rl6"], v_raw, V6_ROWS[image]["axis6"]), RL6_CAP) * STOCK_SLEW_CNT + RL_Q10_STOCK // 2) // RL_Q10_STOCK


_RATE_ROW: list[float] | None = None


def rate_row_deg_s(v_raw: int) -> float:
  """The EPS's shaper rate row at v_raw in deg/s (spec consts.gen_rate_row): the panda's sustained target rate at the lowest
  speed the panda can then hold (the jump row's floor), 128 frames/s of its per-frame delta, capped at 250 deg/s."""
  global _RATE_ROW
  if _RATE_ROW is None:
    row = []
    for r in range(SPEED_MAX_RAW + 1):
      floor_ms = max(0, r - angle.CLAMP_SPEED_MARGIN_RAW) * 0.5 / 3.6
      d_can = int(get_max_angle_delta_vm(max(floor_ms - 1., 1.), angle.panda_vm(), angle.AngleLimits) * angle.DEG_TO_CAN + 1.)
      q8 = min(RATE_Q8_CAP, -(-(d_can * A_PER_TGT * PANDA_RT_FRAMES_PER_S * 4 * 256) // 1000))
      row.append(q8 * 250. / RATE_Q8_CAP)
    _RATE_ROW = row
  return _RATE_ROW[max(0, min(SPEED_MAX_RAW, v_raw))]


def rate_limit_deg_s(v_raw: int) -> float:
  """D02 section 5's wheel-rate line: 1.5 x rate_row(v) + 5 deg/s."""
  return RATE_K * rate_row_deg_s(v_raw) + RATE_OFF_DEG_S


class LimitWatch:
  """V6.0's log-only checks, once per carState frame after carstate has read everything it acts on. Reads AngleFeedback and
  carState values, writes only its own attributes."""

  def __init__(self):
    self.enabled = True
    # the image the IDENT page named, the latest LIMIT page's RAISED, the SPEED page's speed, and the ceiling and slew there
    self.image: str | None = None
    self.raised = False
    self.v_raw: int | None = None
    self.dlim: int | None = None
    self.slew: int | None = None
    # page LIMIT's flags this ignition: pages with each, and pages with any of them while no hand was on the wheel
    self.limit_pages = 0
    self.zone_pages = 0
    self.twin_pages = 0
    self.rate_pages = 0
    self.flag_pages_hands_off = 0
    # the EPS's speed against carState's: at the latest SPEED page, the largest |difference|, pages beyond SPEED_MARGIN_KPH
    self.speed_ns: int | None = None
    self.speed_diff: float | None = None
    self.speed_diff_max = 0.
    self.speed_pages_over = 0
    # the wheel rate while the EPS steers, against rate_limit_deg_s
    self.angles: deque[float] = deque(maxlen=RATE_WINDOW + 1)
    self.rate_excursions = 0
    self.rate_excursions_hands_off = 0
    self.rate_ratio_max = 0.
    self.in_excursion = False
    # the same window against D02 section 10's stop line (1.5 x rate_row, no offset), hands-off only
    self.rate_excursions_stop_hands_off = 0
    self.in_stop_excursion = False
    # 0x241 against the ceiling: the previous SPEED page's speed (the bracket's other end), judged frames over the line,
    # the largest excess (raw steps), and the release tail (frames since the last steering frame, 0x241 read 0 since)
    self.v_raw_prev: int | None = None
    self.ceiling_over_frames = 0
    self.ceiling_over_max = 0
    self.tail_frames: int | None = None
    self.tail_zero = False

  def update(self, fb: angle.AngleFeedback, v_ego_raw: float, wheel_deg: float, pressed: bool,
             lkas_effective: float | None = None) -> None:
    """fb: this frame's feedback (after its update); v_ego_raw, wheel_deg: carState vEgoRaw and steeringAngleDeg (0x082);
    pressed: a hand on the wheel (steeringPressed or the sustained HandsOn); lkas_effective: 0x241 LKAS_EFFECTIVE (counts,
    4 per raw step), None when not read."""
    if not self.enabled:
      return
    try:
      self._update(fb, v_ego_raw, wheel_deg, pressed, lkas_effective)
    except Exception:
      # logs only: whatever went wrong stays here
      self.enabled = False
      carlog.exception("mazdaAngleEpsLimitWatch")

  def _update(self, fb: angle.AngleFeedback, v_ego_raw: float, wheel_deg: float, pressed: bool,
              lkas_effective: float | None = None) -> None:
    self.image = image_of(fb.firmware)
    if fb.limit_pages != self.limit_pages and fb.limit is not None:
      self.limit_pages = fb.limit_pages
      page = fb.limit
      self.raised = page["raised"]
      self.zone_pages += page["zone"]
      self.twin_pages += page["twin"]
      self.rate_pages += page["rate"]
      self.flag_pages_hands_off += (page["zone"] or page["twin"] or page["rate"]) and not pressed
    if fb.speed is not None and fb.speed_ns != self.speed_ns:
      self.speed_ns = fb.speed_ns
      self.v_raw_prev = self.v_raw
      self.v_raw = round(fb.speed["speed_used_kph"] * 2)
      self.speed_diff = fb.speed["speed_used_kph"] - v_ego_raw * 3.6
      self.speed_diff_max = max(self.speed_diff_max, abs(self.speed_diff))
      self.speed_pages_over += abs(self.speed_diff) > angle.SPEED_MARGIN_KPH
    if self.image is not None and self.v_raw is not None:
      self.dlim = applied_limit(self.image, self.v_raw, self.raised)
      self.slew = applied_slew(self.image, self.v_raw, self.raised)
    else:
      self.dlim = self.slew = None

    steering = fb.fresh and fb.reason in angle.DRIVE_REASONS
    self._ceiling(steering, lkas_effective)

    self.angles.append(wheel_deg)
    if not steering or len(self.angles) <= RATE_WINDOW:
      self.in_excursion = self.in_stop_excursion = False
      return
    rate = abs(self.angles[-1] - self.angles[0]) / (RATE_WINDOW * DT_CTRL)
    v_raw = self.v_raw if self.v_raw is not None else round(v_ego_raw * 3.6 * 2)
    limit = rate_limit_deg_s(v_raw)
    self.rate_ratio_max = max(self.rate_ratio_max, rate / limit)
    over = rate > limit
    if over and not self.in_excursion:
      self.rate_excursions += 1
      self.rate_excursions_hands_off += not pressed
    self.in_excursion = over
    over_stop = rate > RATE_K * rate_row_deg_s(v_raw)
    if over_stop and not self.in_stop_excursion:
      self.rate_excursions_stop_hands_off += not pressed
    self.in_stop_excursion = over_stop

  def _ceiling(self, steering: bool, cnt: float | None) -> None:
    """D11 H2: a judged frame (the EPS steers, or within TAIL_S after it stopped and before 0x241 reads 0) whose 0x241 step
    is beyond the line of the applied limit at the lower of the last two SPEED pages' speeds."""
    if steering:
      self.tail_frames, self.tail_zero = 0, False
    elif self.tail_frames is not None:
      self.tail_frames += 1
      if cnt is not None and round(cnt) == 0:
        self.tail_zero = True
    judged = steering or (self.tail_frames is not None and self.tail_frames * DT_CTRL <= TAIL_S + 1e-9 and not self.tail_zero)
    if not judged or cnt is None or self.image is None or self.v_raw is None:
      return
    v_lo = self.v_raw if self.v_raw_prev is None else min(self.v_raw, self.v_raw_prev)
    limit = applied_limit(self.image, v_lo, self.raised)
    step = round(cnt / 4)
    over = max(step - ceiling_line(limit), ((-(limit + 1) * LKAS_Q) >> 15) - step)
    if over > 0:
      self.ceiling_over_frames += 1
      self.ceiling_over_max = max(self.ceiling_over_max, over)


assert all(len(r[k]) == 6 for r in V6_ROWS.values() for k in ("axis6", "ceil6", "rl6"))
assert all(b > a for r in V6_ROWS.values() for a, b in zip(r["axis6"], r["axis6"][1:], strict=False))
assert all(len(a) == len(v) == 9 for a, v in ROM_TABLES.values())


# ---- the warning for a suspect steering law (LAW_SUSPECT, SPEED page bit 21): what the driver gets, by his hand ----
# When it is due is the EPS's decision, its hand rules included (decisions/BLIND_warning_line.md, D19 18.16 to 18.18). This side
# only chooses how: the ruling's bar of 2.5 Nm against the law, as a mean over 0.2 s, held for 1.0 s
LAW_HAND_BAR = 25.                # 0x240 counts, 0.1 Nm each
LAW_HAND_MEAN_FRAMES = 20         # carState frames
LAW_HAND_HOLD_FRAMES = 100


class LawWarning(IntEnum):
  OFF = 0
  TAKE_CONTROL = 1                # full size, the urgent sound
  TAKE_CONTROL_HELD = 2           # the same without the sound: the driver holds against the law
  HOLDING = 3                     # he was already holding when it came: a calm text and one chime


class LawWatch:
  """carState rate. A stuck law pushes away from straight ahead, so "against" is a hand that turns the wheel back to the
  centre: torque and wheel angle of opposite sign (both as 0x082 counts, left positive)."""
  def __init__(self):
    self.torque: deque[float] = deque(maxlen=LAW_HAND_MEAN_FRAMES)
    self.held_frames = 0
    self.state = LawWarning.OFF

  def update(self, suspect: bool, torque: float, angle_deg: float) -> LawWarning:
    self.torque.append(-torque if angle_deg > 0. else torque)
    held = sum(self.torque) / len(self.torque) > LAW_HAND_BAR
    self.held_frames = min(self.held_frames + 1, LAW_HAND_HOLD_FRAMES) if held else 0
    long = self.held_frames >= LAW_HAND_HOLD_FRAMES
    if not suspect:
      self.state = LawWarning.OFF
    elif self.state == LawWarning.OFF:
      self.state = LawWarning.HOLDING if long else LawWarning.TAKE_CONTROL
    elif self.state != LawWarning.HOLDING or not held:
      self.state = LawWarning.TAKE_CONTROL_HELD if long else LawWarning.TAKE_CONTROL
    return self.state
