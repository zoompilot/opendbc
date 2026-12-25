"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The angle EPS gives steering torque that nobody asked for. 0x241's LKAS_EFFECTIVE is taken behind the last word our firmware writes, so it
shows a torque that hangs there after openpilot has let go, which the firmware's own telemetry does not. It is a stock signal: any build has it.
"""
NS = 1_000_000_000

LKAS_NO_REQUEST = 0x800            # 0x243 LKAS_REQUEST 0
UNASKED_TORQUE_ON = 40             # counts, 55 of the EPS's units; 0 in every frame from 0.7 s on in 15 drives, but for 4 once
UNASKED_TORQUE_OFF = 20
# From the last frame that asked. The longest healthy fade is 0.83 s, from full torque at 5 to 20 km/h with openpilot's STANDBY and no camera
# frame; after CANCEL it is under 0.2 s
UNASKED_TORQUE_S = 0.9
# V6's own end of steering lets its torque fall more slowly: the most that is healthy at each moment after it, as ((s, counts), ...), without a
# hand on the wheel, with one, and with CANCEL pressed in the fall. Nothing here is compared with it while the drive runs: the tests show that every
# curve is under UNASKED_TORQUE_ON before UNASKED_TORQUE_S is over. A slower one would be told as a fault, so no V6 is released without the curve
# of its final image: 19393dc8
V6_END_FALL_PROVISIONAL = False
V6_END_FALL: dict[str, tuple[tuple[float, float], ...]] | None = {
  "no hand": ((0.0, 1334), (0.1, 1171), (0.2, 1008), (0.3, 844), (0.4, 680), (0.5, 516), (0.6, 353), (0.7, 189), (0.8, 25), (0.9, 0)),
  "hand": ((0.0, 1223), (0.1, 1070), (0.2, 924), (0.3, 779), (0.4, 634), (0.5, 488), (0.6, 343), (0.7, 197), (0.8, 52), (0.9, 0)),
  "cancel": ((0.0, 1334), (0.1, 1171), (0.2, 1008), (0.3, 844), (0.4, 680), (0.5, 516), (0.6, 353), (0.7, 189), (0.8, 25), (0.9, 0)),
}
UNASKED_TORQUE_FRAMES = 3          # of 0x241 in a row (12 ms each), to begin and to end
LKAS_EFFECTIVE_MAX = 1300          # the EPS clamps to 1724 units, 1244 counts: more is an empty frame (raw 0 reads -2048), not a torque
LKAS_EFFECTIVE_MAX_V6 = 1800       # V6 may give up to 2208 units, 1594 counts. A limit on what is read here, on nothing that is sent
STREAM_GAP_S = 0.1                 # 0x241 away for this long: whatever asked in between was not seen, the wait starts over


def camera_asks(dat: bytes) -> bool:
  """A camera 0x243 that asks for torque: the car's own lane keeping."""
  return ((dat[0] & 0xF) << 8 | dat[1]) != LKAS_NO_REQUEST


class UnaskedTorque:
  """on: the driver has to be told, until the torque is gone. seen: it was there, for the rest of the drive."""

  def __init__(self):
    self.on = False
    self.seen = False
    self.asked_ns: int | None = None
    self.frame_ns: int | None = None
    self.over = self.under = 0
    self.most = LKAS_EFFECTIVE_MAX     # carstate: LKAS_EFFECTIVE_MAX_V6 once the EPS has said that it is V6

  def update(self, now_ns: int, asked: bool, effective: list[float]) -> None:
    """asked: a 0x243 that asks for torque reached the EPS in this update, openpilot's DRIVE or the camera's. effective: every 0x241 of it."""
    frames = [abs(v) for v in effective if abs(v) <= self.most]
    gap = self.frame_ns is None or now_ns - self.frame_ns > STREAM_GAP_S * NS
    if asked or (frames and gap):
      self.asked_ns = now_ns
    if not frames:
      return
    if gap:
      self.over = self.under = 0
    self.frame_ns = now_ns
    for torque in frames:
      self.over = min(self.over + 1, UNASKED_TORQUE_FRAMES) if torque > UNASKED_TORQUE_ON else 0
      self.under = min(self.under + 1, UNASKED_TORQUE_FRAMES) if torque < UNASKED_TORQUE_OFF else 0
    if self.on:
      self.on = self.under < UNASKED_TORQUE_FRAMES
    elif self.over >= UNASKED_TORQUE_FRAMES and now_ns - self.asked_ns >= UNASKED_TORQUE_S * NS:
      self.on = self.seen = True
