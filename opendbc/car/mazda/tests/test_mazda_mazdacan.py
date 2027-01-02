"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The message builders in mazdacan, and the CRZ_INFO checksum the packer, the parser and the panda's
race share. The stock hex values below come from real radar traffic.
"""
import pytest

from opendbc.can.dbc import DBC, SignalType
from opendbc.car.mazda import mazdacan
from opendbc.car.mazda.values import Buttons
from opendbc.car.mazda.tests.conftest import CAM_LANEINFO, car_params, hands_code, parse_frame


def crz_info_reference_checksum(dat):
  # independent reimplementation of the CRZ_INFO checksum, validated against 1.67M stock
  # frames with zero mismatches: the sum excludes the STOPPING bit (byte 5, 9,681 frames)
  # and the RESUME_UNLATCHING bit (byte 6, 269 frames)
  return (0xFF - ((sum(dat[:7]) - (dat[5] & 0x04) - (dat[6] & 0x40)) & 0xFF)) & 0xFF


def decode_accel_cmd_raw(dat):
  return (((dat[2] & 0x3) << 11) | (dat[3] << 3) | (dat[4] >> 5)) - 4096


def test_alert_command_relays_state_but_not_the_tja_churn(packer):
  # Preserve camera error and lane state, but clear TJA state that does not own the command.
  cam_msg = {"LINE_VISIBLE": 1, "LINE_NOT_VISIBLE": 0, "LANE_LINES": 2, "BIT1": 1,
             "BIT2": 0, "BIT3": 0, "NO_ERR_BIT": 0, "FAULT_CLASS": 1,
             "TJA": 4, "TJA_TRANSITION": 3, "S1": 1, "S1_HBEAM": 0}
  dat = mazdacan.create_alert_command(packer, cam_msg, ldw=False, steer_required=False)[1]
  out = parse_frame(CAM_LANEINFO, dat)
  assert out["FAULT_CLASS"] == 1 and out["LINE_VISIBLE"] == 1 and out["LANE_LINES"] == 2 and out["S1"] == 1
  assert out["TJA"] == 0 and out["TJA_TRANSITION"] == 0


# The camera's own 0x440 on route 85d88b45455d79b3/00000341, and what goes to the cluster for it: boot, idle, TJA
# in transition, the view flag (byte 7 0x20) and high beams, then the "can't see" fault (class 5) and its end.
# The class 1 frame is the camera of 55b9388c74f60c82/00000157, faulted from power-on; the glare frame (class 3) is
# 37aed7eeaaa48317/00000084. The two view faults go out as no fault.
@pytest.mark.parametrize("camera, sent", [
  ("4361000000000040", "4361000000000040"),
  ("4361000000000060", "4361000000000040"),
  ("4201000000001040", "4201000000001040"),
  ("4201000a00004040", "4201000000004040"),
  ("4201000000004060", "4201000000004040"),
  ("0201000a0000f040", "0201000000005040"),
  ("4300000000011040", "4300000000011040"),
  ("030000000005f060", "0300000000005040"),
  ("030000000003f060", "0300000000005040"),
])
def test_alert_command_relays_the_camera_fault_class_but_not_a_view_fault(packer, camera, sent):
  cam_msg = parse_frame(CAM_LANEINFO, bytes.fromhex(camera))
  assert mazdacan.create_alert_command(packer, cam_msg, ldw=False, steer_required=False)[1].hex() == sent


# the camera's bits create_alert_command passed on when it knew only ERR_BIT, the class's lowest bit
ALERT_KEEP_MASK = 0x4367000000015040


@pytest.mark.parametrize("fault_class", range(8))
def test_alert_command_changes_no_other_bit(packer, fault_class):
  """The class differs from the camera's only for the view faults (3 and 5), sent as 0; no other bit moves with it."""
  for other in (0, 0xFFFFFFFFFFF8FFFF, 0x0201000A0000F040, 0x4224000000001060):
    camera = other | fault_class << 16
    cam_msg = parse_frame(CAM_LANEINFO, camera.to_bytes(8, "big"))
    out = int.from_bytes(mazdacan.create_alert_command(packer, cam_msg, ldw=False, steer_required=False)[1], "big")
    sent = 0 if fault_class in (3, 5) else fault_class
    assert out == camera & ALERT_KEEP_MASK & ~(0b111 << 16) | sent << 16


@pytest.mark.parametrize("steer_required", [False, True])
def test_alert_command_sends_the_frame_the_cluster_draws(packer, steer_required):
  # On-car map 2026-09-30: the cluster draws the hands-on-wheel text only with the 0b111 code
  # and HANDS_ON_STEER_WARN_2 together; (0,1,0), (0,1,1), (7,1,0) and (0,0,1) draw nothing.
  cam_msg = {"LINE_VISIBLE": 0, "LINE_NOT_VISIBLE": 1, "LANE_LINES": 1, "BIT1": 1,
             "BIT2": 0, "BIT3": 0, "NO_ERR_BIT": 0, "FAULT_CLASS": 0,
             "TJA": 0, "TJA_TRANSITION": 0, "S1": 0, "S1_HBEAM": 0}
  dat = mazdacan.create_alert_command(packer, cam_msg, ldw=False, steer_required=steer_required)[1]
  assert hands_code(dat) == ((0b111, 1, 1) if steer_required else (0, 0, 0))
  out = parse_frame(CAM_LANEINFO, dat)
  assert out["LDW_WARN_LL"] == 0 and out["LDW_WARN_RL"] == 0


def test_buttons_never_carry_the_tja_bit(packer):
  # never pressed by openpilot on either bus: on the car's side it toggles MADS and arms MRCC,
  # on the camera's side it switches the car's own lane-keep setting off
  for button in (Buttons.CANCEL, Buttons.RESUME, Buttons.SET_PLUS, Buttons.SET_MINUS):
    _, dat, bus = mazdacan.create_button_cmd(packer, car_params(), 3, button)
    assert bus == 0 and not dat[1] & 0x08


# stock radar CRZ_INFO captures: standby, and armed idle with and without the brake
STOCK_CRZ_INFO = ([f"01ffe3ffc000{c:02x}{(0x5d - c) & 0xff:02x}" for c in range(16)] +
                  [f"01ffe3ffc480{c:02x}{(0xd9 - c) & 0xff:02x}" for c in range(16)] +
                  [f"01ffe3ffc080{c:02x}{(0xdd - c) & 0xff:02x}" for c in range(16)] +
                  ["01ffe18006841503", "01ffe1ffe68040b9", "01ffe20006804b8c"])


@pytest.mark.parametrize("hexdat", STOCK_CRZ_INFO)
def test_checksum_matches_stock(hexdat):
  dat = bytes.fromhex(hexdat)
  assert mazdacan.crz_info_checksum(dat) == crz_info_reference_checksum(dat) == dat[7]


@pytest.mark.parametrize("hexdat", STOCK_CRZ_INFO)
@pytest.mark.parametrize("bit", [40, 41, 42, 43, 54, 55])
def test_checksum_skips_the_bits_the_pcm_skips(hexdat, bit):
  # the PCM sums neither bits 40-43 nor 54-55 (PW8G FUN_08ff774c); stock radars set only 42 and 54
  dat = bytearray.fromhex(hexdat)
  before = mazdacan.crz_info_checksum(dat)
  dat[bit // 8] ^= 1 << (bit % 8)
  assert mazdacan.crz_info_checksum(dat) == before


@pytest.mark.parametrize("hexdat", STOCK_CRZ_INFO)
def test_packer_and_parser_check_stock_frames(packer, hexdat):
  """The DBC layer knows the radar's checksum and counter (mazdacan.MAZDA_CHECKSUM_FIELDS), so the
  parser takes stock frames and the packer reproduces them."""
  dat = bytes.fromhex(hexdat)
  v = parse_frame(0x21b, dat)
  assert v["CHKSUM"] == dat[7]
  repacked = packer.make_can_msg("CRZ_INFO", 0, {k: v[k] for k in v if k != "CHKSUM"})[1]
  assert repacked == dat


@pytest.mark.parametrize("accel, counter, expected", [
  (0.0, 0, "01ffe20006800097"),     # engaged, zero command
  (2.0, 3, "01ffe30006800393"),     # max accel, raw 2048
  (-3.5, 7, "01ffe04006800752"),    # max brake, raw -3584
])
def test_accel_request_golden_bytes(packer, accel, counter, expected):
  assert mazdacan.create_accel_request(packer, counter, accel)[1].hex() == expected


def test_accel_request_encoding_and_checksum(packer):
  for raw in range(-3584, 2049, 137):
    dat = mazdacan.create_accel_request(packer, raw % 16, raw / 1024.0)[1]
    assert decode_accel_cmd_raw(dat) == raw
    assert mazdacan.crz_info_accel(dat) == pytest.approx(raw / 1024.0)
    assert dat[7] == crz_info_reference_checksum(dat)
    assert dat[6] & 0x0f == raw % 16
    assert dat[4] & 0x02, "ACC_ACTIVE"


def test_only_crz_info_has_a_checked_counter():
  # the parser checks the increments of any mazda_2017 signal named COUNTER: a new one makes its message go
  # invalid on the car unless it counts by one. Counters that do not (the angle EPS's restart counters) are CTR.
  dbc = DBC("mazda_2017")
  counters = {(m.name, s.name) for m in dbc.msgs.values() for s in m.sigs.values() if s.type == SignalType.COUNTER}
  assert counters == {("CRZ_INFO", "COUNTER")}
