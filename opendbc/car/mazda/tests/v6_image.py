"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The tables this side keeps of a V6 image (angle_v6.py, angle_v6_rows.py) against that image's own bytes: the speed axis with
its reciprocals, the ceiling and slew rows, the ROM table's two copies and the target clamp. refill_v6.sh runs it before it
lists an image, so a host with another axis or row never does.

  python -m opendbc.car.mazda.tests.v6_image IMAGE.bin R-S1
"""
import hashlib
import json
import struct
import sys

from opendbc.car.mazda import angle, angle_v6

SIZE = 0x60000
CAL_AREA = (0x40000, 0x5FF80)                      # the cave and the calibrations
ROM_AXES, ROM_TABLES = (0x5665A, 0x1D11A), (0x5666C, 0x1D12C)       # the application's and the monitor's
CAL6, CAL6_MAGIC = (0x57BA0, 0x57BE8), b"C60C"          # D19's layout, 72 B; before it 0x57B00, 64 B
CAL_ID_AT = 0x4F018                                 # the main calibration's cal_id, s32
CAL53_AT, CAL53_MAGIC = 0x5BFE4, b"C53C"            # its second block, V6's place: magic, then v53_en (bit 0: item I)
SPEED_MAX_RAW = 600
CLAMP_AT = 0x4F1E4                                  # the main calibration's clamp_row (0x4F00C + 0x1D8), u16 x 601
AHEAD_RAW = 4                                       # D22: what is asked for is never over the row 2.0 km/h ahead
INSIDE, INSIDE_FAST, FAST_RAW = 5, 3, 354           # and stays 0.5 deg inside the row at the same speed, 0.3 from 177 km/h up (COORD-659)
SENDER = angle.AngleSender()


def _find(img: bytes, words: bytes, area) -> list[int]:
  out, at = [], img.find(words, area[0], area[1])
  while at >= 0:
    out.append(at)
    at = img.find(words, at + 1, area[1])
  return out


def asked(used: float, ego: float) -> int:
  """The largest target on the wire, 0.1 deg, with the EPS's SPD_USED at used and vEgoRaw at ego (km/h): the sender's own limit and its copy of the clamp."""
  fb = angle.AngleFeedback()
  fb.speed = {"speed_used_kph": used}
  return round(min(SENDER.max_angle(max(ego, 0.) / 3.6), fb.eps_clamp_deg) * angle.DEG_TO_CAN)


def cap_problems(img: bytes, name: str) -> list[str]:
  """What the sender asks for at most against the image's own clamp row, at all 601 speeds, by the bytes at the row's address: never over the row
  AHEAD_RAW further on (D22's proof of what the car does when the EPS loses its torque), nor closer to it than INSIDE, also where vEgoRaw reads
  0.5 km/h low. And both rows word for word."""
  row = struct.unpack_from(f">{SPEED_MAX_RAW + 1}H", img, CLAMP_AT)
  pair = (angle.V6_BUILD, angle.CAL_IDS_V6[angle.V6_IMAGES.index(name)])
  own = angle.V6_CLAMP.get(pair)
  if own is None:
    return ["target clamp: this side has no row for the image"]
  if row[0] != 4700 or any(b > a for a, b in zip(row, row[1:], strict=False)):
    return [f"target clamp: no clamp row at {CLAMP_AT:#x}"]
  out = [f"target clamp at {r / 2:g} km/h: the image has {i}, this side {o}" for r, (i, o) in enumerate(zip(row, own, strict=True)) if i != o]
  for r in range(SPEED_MAX_RAW + 1):
    ask, ahead = asked(r / 2, r / 2), row[min(r + AHEAD_RAW, SPEED_MAX_RAW)]
    if ask > ahead:
      out.append(f"the cap at {r / 2:g} km/h is {ask}, over the image's row {AHEAD_RAW / 2:g} km/h ahead, {ahead}")
    inside = INSIDE if r < FAST_RAW else INSIDE_FAST
    if row[r] < 4700 and max(ask, asked(r / 2, r / 2 - 0.5)) > row[r] - inside:
      out.append(f"the cap at {r / 2:g} km/h is {ask}, closer than {inside} to the image's row there, {row[r]}")
  return out


def problems(img: bytes, name: str) -> list[str]:
  """Where this side's tables for image `name` differ from the image. Empty: none."""
  if len(img) != SIZE:
    return ["not a 0x60000 byte image"]
  if name not in angle_v6.V6_ROWS or name not in angle.V6_IMAGES:
    return [f"{name} is not an image of this side"]
  out, row = [], angle_v6.V6_ROWS[name]
  if img[CAL6[0]:CAL6[0] + 4] != CAL6_MAGIC:
    out.append(f"cal6: no block at {CAL6[0]:#x}, an image of another layout")
  for k in ("ceil6", "rl6"):
    if len(_find(img, struct.pack(">6i", *row[k]), CAL6)) != 1:
      out.append(f"{k}: angle_v6.py's {row[k]} is not in the image's cal6 block")
  mask, inverse = struct.unpack_from(">HH", img, CAL6[0] + 4)
  if (mask, inverse) != (row["raise_mask"], row["raise_mask"] ^ 0xFFFF):
    out.append(f"raise_mask: the image raises for sets {mask:#06x} ({inverse:#06x}), this side {row['raise_mask']:#06x}")
  if (end := struct.unpack_from(">H", img, CAL6[0] + 64)[0]) != row.get("v_end"):
    out.append(f"v_end: the image's raise ends at {end / 2:g} km/h, this side's at {row.get('v_end')} (raw)")
  # speeds and values together: the one without the other gives a wrong limit
  axis, vals = angle_v6.ROM_TABLES[row["rom"]]
  for a, t in zip(ROM_AXES, ROM_TABLES, strict=True):
    if (got := (struct.unpack_from(">9h", img, a), struct.unpack_from(">9h", img, t))) != (tuple(axis), tuple(vals)):
      out.append(f"ROM table at {a:#x} and {t:#x}: the image has {got}, this side {(axis, vals)}")
  return out + cap_problems(img, name)


def identity_problems(img: bytes) -> list[str]:
  """Whether an image is the one this side means by its CAL_ID, by its bytes: the CAL_ID the EPS will send, the image's sha256
  (angle.V6_IMAGE_SHA256), and that its calibration does not ask for item I, which V6 has not (angle.V6_ITEM_I)."""
  cal_id, sha = struct.unpack_from(">i", img, CAL_ID_AT)[0], hashlib.sha256(img).hexdigest()
  out = []
  if cal_id == angle.CAL_ID_V6_PLACEHOLDER:
    out.append(f"CAL_ID {cal_id:#06x} is the placeholder's")
  if cal_id not in angle.CAL_IDS_V6:
    out.append(f"CAL_ID {cal_id:#06x} is not listed")
  if angle.V6_IMAGE_SHA256.get(cal_id) != sha:
    out.append(f"image {sha[:12]} is not the one meant by CAL_ID {cal_id:#06x} ({(angle.V6_IMAGE_SHA256.get(cal_id) or 'none')[:12]})")
  if img[CAL53_AT:CAL53_AT + 4] != CAL53_MAGIC or img[CAL53_AT + 5] & 1:
    out.append("the calibration's second block is not there, or asks for item I")
  return out


def register_problems(path: str) -> list[str]:
  """Every V6 image ever built (the builder's v6_image_register.jsonl): behind each listed CAL_ID there is one, and it is ours. A mutant
  of the proof has the release's calibration on purpose and is never for a car."""
  with open(path) as f:
    built = [json.loads(line) for line in f if line.strip()]
  out = []
  for cal_id in angle.CAL_IDS_V6:
    got = {r["image_sha256"] for r in built if (r["build"], r["cal_id"]) == (angle.V6_BUILD, cal_id) and r["kind"] != "MUTANT"}
    if got != {angle.V6_IMAGE_SHA256.get(cal_id)}:
      out.append(f"CAL_ID {cal_id:#06x}: the register has {sorted(s[:12] for s in got)}, this side means {(angle.V6_IMAGE_SHA256.get(cal_id) or 'none')[:12]}")
  return out


def main(argv) -> int:
  with open(argv[1], "rb") as f:
    bad = problems(f.read(), argv[2])
  print("\n".join(bad) or f"{argv[2]}: every table this side keeps is the image's")
  return 1 if bad else 0


if __name__ == "__main__":
  sys.exit(main(sys.argv))
