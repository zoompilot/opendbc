"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
# The lane-keep torque path of the 2017 Volt EPS, read from its flash (OS 42692392, calibration
# 84076332). Addresses are given so every constant can be checked against the image.
#
#   x = 0x180 request (+-3 Nm limit, 0xC4B3B8) + the driver's hand torque     0xC82636
#   assist(x, speed): three slopes joined by two parabolas                    0xC2DCB4
#   steering output = assist(x) + the request again, 1:1                      0xC5E1EC
#
# So a request moves the steering far more near 3 Nm than near zero, and the more so the slower the
# car. The carcontroller commands the output and inverts the curve. 0x184 LKATorqueDelivered is
# taken before the curve, so the car never reports the output itself.
#
# The flash holds several assist tunes and the one in use is not known. All but one of them have the
# same shape within 4% once scaled to their own output at 3 Nm, and only that shape is used here.
# Checked on 1130 public minutes of 30 Volts: the torque needed for a lateral acceleration
# follows the inverse within about 0.1 Nm from 35 km/h, hands on or off.

import math
from bisect import bisect_right
from functools import lru_cache
from typing import NamedTuple

from opendbc.car.common.interp import interp_scalar

REQUEST_MAX = 3.0  # Nm

# km/h, the calibration's speed axis at +0xC6. One of its two copies has 6 in place of 4, below where
# openpilot steers this car (minSteerSpeed 7 mph).
SPEED = (0., 4., 16., 26., 36., 46., 56., 70., 90., 110., 130., 190.)
# Assist tune 0x21F0. Torques in 1/256 Nm, slopes in 1/256 Nm of output per Nm.
SLOPE_1 = (230, 206, 180, 180, 180, 180, 180, 180, 180, 180, 180, 180)              # +0x110
BEND_1 = (102, 76, 76, 76, 76, 78, 78, 78, 78, 78, 78, 78)                          # +0x128
BEND_1_WIDTH = (268, 346, 346, 346, 346, 346, 346, 358, 372, 372, 372, 372)         # +0x140
SLOPE_2 = (1076, 1050, 922, 820, 768, 742, 730, 718, 692, 692, 692, 692)            # +0x158
BEND_2 = (384, 436, 436, 436, 436, 436, 436, 448, 460, 460, 460, 460)               # +0x170
BEND_2_WIDTH = (358, 410, 462, 614, 718, 846, 974, 1050, 1126, 1178, 1178, 1178)    # +0x188
SLOPE_3 = (9472, 6144, 5120, 4352, 3840, 3456, 3148, 2868, 2688, 2560, 2560, 2560)  # +0x1A0

# The lateral acceleration 3 Nm holds, by speed: medians of 25 cars in the public drives. Scaling the
# command by it makes one latAccelFactor right at every speed; below the top the EPS runs out first.
LAT_ACCEL_SPEED = (27., 42., 60., 82., 112.)       # km/h
LAT_ACCEL_AT_MAX = (2.7, 2.7, 3.0, 3.6, 4.0)       # m/s2
LAT_ACCEL_FACTOR = LAT_ACCEL_AT_MAX[-1]
FRICTION = 0.08  # half the hysteresis between slow left and right wheel motion, share of the scale

# Hand torque below this is mostly the sensor and the weight of a resting hand. Past it, about half
# of 0.3 to 1.5 Nm showed up in the drives, which taking the deadband off reproduces.
HAND_DEADBAND = 0.3  # Nm


class _Curve(NamedTuple):
  """The curve at one speed as quadratic pieces: output = y + s * d + a * d * d, d = |x| - x0."""
  x0: tuple[float, ...]
  y: tuple[float, ...]
  s: tuple[float, ...]
  a: tuple[float, ...]
  reach: float  # the command at REQUEST_MAX


@lru_cache(maxsize=8)
def _at(speed_kph: float) -> _Curve:
  s1, b1, w1, s2, b2, w2, s3 = (interp_scalar(speed_kph, SPEED, t) / 256 for t in
                                (SLOPE_1, BEND_1, BEND_1_WIDTH, SLOPE_2, BEND_2, BEND_2_WIDTH, SLOPE_3))
  x0 = (0., b1, b1 + w1, b2, b2 + w2)
  # + 1: the request's direct path. The hand's own share of it reaches the rack through the column.
  s = (1 + s1, 1 + s1, 1 + s2, 1 + s2, 1 + s3)
  a = (0., (s2 - s1) / (2 * w1), 0., (s3 - s2) / (2 * w2), 0.)
  y = [0.]
  for i in range(4):
    d = x0[i + 1] - x0[i]
    y.append(y[i] + s[i] * d + a[i] * d * d)
  return _Curve(x0, tuple(y), s, a, interp_scalar(speed_kph, LAT_ACCEL_SPEED, LAT_ACCEL_AT_MAX) / LAT_ACCEL_FACTOR)


def _output(x: float, c: _Curve) -> float:
  i = bisect_right(c.x0, abs(x)) - 1
  d = abs(x) - c.x0[i]
  return math.copysign(c.y[i] + c.s[i] * d + c.a[i] * d * d, x)


def _inverse(out: float, c: _Curve) -> float:
  i = bisect_right(c.y, abs(out)) - 1
  d = abs(out) - c.y[i]
  # the root of the piece's quadratic that stays exact as its curvature goes to zero
  x = c.x0[i] + 2 * d / (c.s[i] + math.sqrt(c.s[i] ** 2 + 4 * c.a[i] * d))
  return math.copysign(x, out)


def steady_output(x: float, speed_kph: float) -> float:
  """Settled steering output, Nm, for a total of request and hand torque."""
  return _output(x, _at(speed_kph))


def ceiling(speed_kph: float) -> float:
  """The command that asks for the full 3 Nm, 1 at highway speed."""
  return _at(speed_kph).reach


def _hand(hand: float, command: float) -> float:
  """The hand torque that counts: only what pushes with the command. Making up for a driver pushing
  against it would be fighting them."""
  return math.copysign(max(0., abs(hand) - HAND_DEADBAND), hand) if hand * command > 0 else 0.


def request_for(command: float, speed_kph: float, hand: float = 0.) -> float:
  """The request, Nm, that adds `command` to the steering output on top of the driver's own hand."""
  c = _at(speed_kph)
  h = _hand(hand, command)
  out = max(-c.reach, min(c.reach, command)) / c.reach * _output(REQUEST_MAX, c)
  return max(-REQUEST_MAX, min(REQUEST_MAX, _inverse(_output(h, c) + out, c) - h))


def command_for(request: float, speed_kph: float, hand: float = 0.) -> float:
  """What a request delivers, in the command's scale: request_for's inverse."""
  c = _at(speed_kph)
  h = _hand(hand, request)
  return (_output(h + request, c) - _output(h, c)) / _output(REQUEST_MAX, c) * c.reach
