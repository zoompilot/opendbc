from opendbc.car.mazda import angle
from opendbc.car.mazda.values import Buttons, CarControllerParams, MazdaFlags


def crz_info_checksum(dat: bytes) -> int:
  # The PCM's rule (PW8G FUN_08ff774c): invert the sum of bytes 0-6 without bits 40-43 and 54-55,
  # which hold STOPPING and RESUME_UNLATCHING.
  return 0xFF - ((sum(dat[:5]) + (dat[5] & 0xF0) + (dat[6] & 0x3F)) & 0xFF)


# The radar's CRZ_INFO is the one checked frame: the race copies it (mazda.h). Its counter is the
# DBC's COUNTER, which the parser checks by name.
MAZDA_CHECKSUM_FIELDS = {0x21b: ("CHKSUM",)}


def mazda_checksum(address: int, sig, d: bytearray) -> int:
  return crz_info_checksum(d)


# CRZ_INFO's fields that never change in the radar's cruise frames (byte 0 0x01, the second accel field
# at 0.0). A frame without them is an emergency to the panda's race (mazda.h, mazda_radar_frame_acc_only).
CRZ_INFO_IDLE = {"ERROR_STATUS": 1, "STATIC_1": 0x7ff}


def create_accel_request(packer, counter, accel, stopping=False, resume_unlatching=False):
  """openpilot's request for the panda's race slot. The panda takes ACCEL_CMD and the standstill
  bits from it and puts them in the live radar's next CRZ_INFO (mazda.h, mazda_race_build); the
  rest is a well-formed engaged frame so the request reads sensibly in logs."""
  values = {
    **CRZ_INFO_IDLE,
    "COUNTER": counter % 16,
    "ACCEL_CMD": accel,
    "NEW_SIGNAL_7": 1,
    "ACC_ACTIVE": 1,
    "ACC_SET_ALLOWED": 1,
    "STOPPING": int(stopping),
    "STOPPING_2": int(stopping),
    "RESUME_UNLATCHING": int(resume_unlatching),
  }
  return packer.make_can_msg("CRZ_INFO", 0, values)  # the packer computes CHKSUM (mazda_checksum)


def crz_info_accel(dat: bytes) -> float:
  """CRZ_INFO.ACCEL_CMD in m/s2, from raw bytes (17|13, 1/1024, -4)."""
  raw = ((dat[2] & 0x03) << 11) | (dat[3] << 3) | (dat[4] >> 5)
  return raw * CarControllerParams.ACCEL_CMD_LSB - 4.


def create_steering_control(packer, CP, frame, apply_torque, lkas):

  tmp = apply_torque + 2048

  lo = tmp & 0xFF
  hi = tmp >> 8

  # copy values from camera
  b1 = int(lkas["BIT_1"])
  # Never the camera's error bits: alone they are sun glare, and the EPS stops assisting on them
  # (docs/zoompilot/mazda-lateral.md, "LKAS_FAULT and the camera's ERR_BIT_1").
  er1 = 0
  lnv = 0
  ldw = 0
  er2 = 0

  # Some older models do have these, newer models don't.
  # Either way, they all work just fine if set to zero.
  steering_angle = 0
  b2 = 0

  tmp = steering_angle + 2048
  ahi = tmp >> 10
  amd = (tmp & 0x3FF) >> 2
  amd = (amd >> 4) | ((amd & 0xF) << 4)
  alo = (tmp & 0x3) << 2

  ctr = frame % 16
  # bytes:     [    1  ] [ 2 ] [             3               ]  [           4         ]
  csum = 249 - ctr - hi - lo - (lnv << 3) - er1 - (ldw << 7) - (er2 << 4) - (b1 << 5)

  # bytes      [ 5 ] [ 6 ] [    7   ]
  csum = csum - ahi - amd - alo - b2

  if ahi == 1:
    csum = csum + 15

  if csum < 0:
    if csum < -256:
      csum = csum + 512
    else:
      csum = csum + 256

  csum = csum % 256

  values = {}
  if CP.flags & MazdaFlags.GEN1:
    values = {
      "LKAS_REQUEST": apply_torque,
      "CTR": ctr,
      "ERR_BIT_1": er1,
      "LINE_NOT_VISIBLE": lnv,
      "LDW": ldw,
      "BIT_1": b1,
      "ERR_BIT_2": er2,
      "STEERING_ANGLE": steering_angle,
      "ANGLE_ENABLED": b2,
      "CHKSUM": csum
    }

  return packer.make_can_msg("CAM_LKAS", 0, values)


def create_angle_control(packer, frame, mode, target):
  """An M1 angle frame for the angle EPS (angle.py): LKAS_REQUEST held at zero torque, the marker,
  the mode (STANDBY or DRIVE) and the target in 0.1 deg, sign of 0x082. Every other bit is 0."""
  assert mode in (angle.MODE_STANDBY, angle.MODE_DRIVE)
  assert angle.TARGET_MIN <= target <= angle.TARGET_MAX
  values = {
    "LKAS_REQUEST": 0,  # raw 0x800
    "CTR": frame % 16,
    "ANG_MARKER": angle.MARKER,
    "ANG_MODE": mode,
    "ANG_RSVD": 0,
    "ANG_TARGET": target / angle.DEG_TO_CAN,
  }
  dat = packer.make_can_msg("CAM_LKAS", 0, values)[1]
  values["CHKSUM"] = angle.lkas_checksum(dat)
  return packer.make_can_msg("CAM_LKAS", 0, values)


def create_alert_command(packer, cam_msg: dict, ldw: bool, steer_required: bool):
  # Preserve camera LKAS state. Keep TJA modes clear because its state machine does not own
  # the injected steering command.
  values = {s: cam_msg[s] for s in [
    "LINE_VISIBLE",
    "LINE_NOT_VISIBLE",
    "LANE_LINES",
    "BIT1",
    "BIT2",
    "BIT3",
    "NO_ERR_BIT",
    "ERR_BIT",
    "S1",
    "S1_HBEAM",
  ]}
  values.update({
    # Mapped on the car (2026-09-30, route 00000267): the cluster draws the hands-on-wheel text
    # only with HANDS_WARN_3_BITS=7 and HANDS_ON_STEER_WARN_2 together. Either alone, or
    # HANDS_ON_STEER_WARN alone, is mirrored by the radar into CRZ_CTRL but draws nothing.
    # The 0b111 code is also what puts the radar into its hands-off state, so the two cannot be
    # separated. The camera's own frames with HANDS_ON_STEER_WARN are lane-departure warnings
    # (LDW_WARN_LL / _RL set alongside), not a hands-off warning.
    "HANDS_WARN_3_BITS": 0b111 if steer_required else 0,
    "HANDS_ON_STEER_WARN": steer_required,
    "HANDS_ON_STEER_WARN_2": steer_required,

    # TODO: right lane works, left doesn't
    # TODO: need to do something about L/R
    "LDW_WARN_LL": 0,
    "LDW_WARN_RL": 0,
  })
  return packer.make_can_msg("CAM_LANEINFO", 0, values)


def create_button_cmd(packer, CP, counter, button):

  can = int(button == Buttons.CANCEL)
  res = int(button == Buttons.RESUME)
  inc = int(button == Buttons.SET_PLUS)
  dec = int(button == Buttons.SET_MINUS)

  if CP.flags & MazdaFlags.GEN1:
    values = {
      "CAN_OFF": can,
      "CAN_OFF_INV": (can + 1) % 2,

      "SET_P": inc,
      "SET_P_INV": (inc + 1) % 2,

      "RES": res,
      "RES_INV": (res + 1) % 2,

      "SET_M": dec,
      "SET_M_INV": (dec + 1) % 2,

      "DISTANCE_LESS": 0,
      "DISTANCE_LESS_INV": 1,

      "DISTANCE_MORE": 0,
      "DISTANCE_MORE_INV": 1,

      "MODE_X": 0,
      "MODE_X_INV": 1,

      "MODE_Y": 0,
      "MODE_Y_INV": 1,

      "BIT1": 1,
      "BIT2": 1,
      "BIT3": 1,
      "CTR": (counter + 1) % 16,
    }

    return packer.make_can_msg("CRZ_BTNS", 0, values)
