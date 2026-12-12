"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The angle EPS (wire protocol M1), car side: the frame builder against the spec's golden frames, detection, the feedback
interlock and the sender.

golden_m1/ holds verbatim copies of the spec's tests/golden/frames_m1.json and logged_243.json (SHA256 below): the 0x243
frames, unchanged since spec25. Never edit them by hand.
"""
import hashlib
import json
import math
import os

import pytest

from opendbc.can import CANPacker, CANParser
from opendbc.car import DT_CTRL, structs
from opendbc.car.lateral import get_max_angle_delta_vm
from opendbc.car.mazda import angle, mazdacan
from opendbc.car.mazda.angle import AngleFeedback, AngleSender, Page, Reason
from opendbc.car.mazda.interface import CarInterface
from opendbc.car.mazda.tests.panda_angle_limits import panda_angle_limits
from opendbc.car.mazda.values import ANGLE_EPS_FW, CAR, FW_QUERY_CONFIG, STEER_TO_ZERO_EPS_FW, MazdaFlags, MazdaSafetyFlags

GOLDEN = os.path.join(os.path.dirname(os.path.abspath(__file__)), "golden_m1")
# the angle EPS spec (zoompilot-research eps_angle), read only by the tests that check a constant against it
SPEC = os.path.abspath(os.environ.get("EPS_SPEC_DIR", os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                                                   "../../../../../zoompilot-research/eps_angle/spec25")))
SOURCE_SHA256 = {
  "frames_m1.json": "a01ab9c38614bf2f3f90799e74e538df50bd8892825bdbb5a5858f7177bdd36a",
  "logged_243.json": "3c167c7845678900511dc65e0cb4ec405e1e20621c6f54af2c01aa542daddbd6",
}
ANGLE_FW = b'KSD5+3210X+C+00' + b'\x00' * 9
STOCK_FW = b'KSD5-3210X-C-00' + b'\x00' * 9
CAL_ID = angle.CAL_ID


def _load(name):
  with open(os.path.join(GOLDEN, name), "rb") as f:
    raw = f.read()
  return raw, json.loads(raw)


def _fb_frame(addr, b0_6):
  b = bytes(b0_6)
  return b + bytes([angle.fb_checksum(addr, b)])


def fast(counter, reason=Reason.NO_REQUEST, ref_latched=True, fault=False, theta_deg=0., running=False, armed=True):
  theta = int(round(theta_deg * 16)) & 0xFFFF
  flags = (int(running) << 3) | (int(ref_latched) << 2) | (int(armed) << 1) | int(fault)
  return _fb_frame(angle.FB_FAST_ADDR, [theta >> 8, theta & 0xFF, 0, 0, 0, flags, (int(reason) << 4) | (counter & 0xF)])


def slow(counter=0, page=Page.IDENT, build=angle.BUILD_ID, layout=angle.LAYOUT_VERSION, payload=None, tgt_clamp=False,
         auth_clip=False):
  """A layout 4 0x6B3. payload: bytes 4-6, default the IDENT page's BUILD and a CAL_ID (zeros on other pages)."""
  if payload is None:
    payload = [build, *CAL_ID.to_bytes(2, "big")] if page == Page.IDENT else [0, 0, 0]
  return _fb_frame(angle.FB_SLOW_ADDR, [(layout << 4) | (counter & 0xF),
                                        ((page << 5) | (int(tgt_clamp) << 4) | (int(auth_clip) << 3)) & 0xFF, 0, 0, *payload])


def law_payload(auth=0xFF, latched=False, seeds=0, driver=0):
  """Page LAW's bytes 4-6 (decode_slow): AUTH, LAW_LATCHED << 7 | SEEDS, DRIVER."""
  return [auth, (int(latched) << 7) | (seeds & 0x7F), driver & 0xFF]


def motor_payload(hands=0, oppose=False, sign=False, motor=0, shaper_clamp=False):
  """Page MOTOR's bytes 4-6 as a revision 2.7 EPS sends them (spec27 wire_hands): MOTOR, then SHAPER_CLAMP | HANDS << 1 |
  DRV_OPPOSE << 3 | DRV_SIGN << 4."""
  return [*(motor & 0xFFFF).to_bytes(2, "big"), int(shaper_clamp) | (hands << 1) | (int(oppose) << 3) | (int(sign) << 4)]


def speed_payload(used_kph=0., target_kph=None, bad=False, subst=False):
  """Page SPEED's bytes 4-6: SPEED_BAD, SUBST, SPD_TARGET, SPD_USED (0.5 km/h)."""
  target_kph = used_kph if target_kph is None else target_kph
  w = (int(bad) << 23) | (int(subst) << 22) | ((round(target_kph * 2) & 0x3FF) << 10) | (round(used_kph * 2) & 0x3FF)
  return list(w.to_bytes(3, "big"))


# ---- golden frames ----
class TestGoldenFrames:
  def test_copies_match_source(self):
    for name, sha in SOURCE_SHA256.items():
      raw, _ = _load(name)
      assert hashlib.sha256(raw).hexdigest() == sha, name

  def test_builder_reproduces_every_buildable_frame(self):
    packer = CANPacker("mazda_2017")
    _, frames = _load("frames_m1.json")
    assert len(frames) == 14
    built = 0
    for g in frames:
      d = bytes.fromhex(g["hex"])
      assert (angle.lkas_checksum(d) == d[7]) == g["checksum_ok"], g["name"]
      fields = angle.decode_m1(d)
      for k in ("req", "p8", "pa", "marker", "mode", "reserved", "pc", "p13"):
        assert fields[k] == g[k], (g["name"], k)
      assert fields["target"] == g["target_01deg"], g["name"]
      buildable = (g["checksum_ok"] and g["mode"] in (1, 2) and g["req"] == 0x800 and g["marker"] == 5 and g["reserved"] == 0 and
                   g["pc"] == 0 and g["p13"] == 0)
      if buildable:
        addr, dat, bus = mazdacan.create_angle_control(packer, d[0] >> 4, g["mode"], g["target_01deg"])
        assert (addr, bus) == (0x243, 0)
        assert dat.hex() == g["hex"], g["name"]
        built += 1
    # the six valid frames: STANDBY, DRIVE +/-, both ends of the target range, counter 15
    assert built == 6

  def test_builder_never_builds_an_error_frame(self):
    packer = CANPacker("mazda_2017")
    for mode in (0, 3):
      with pytest.raises(AssertionError):
        mazdacan.create_angle_control(packer, 0, mode, 0)
    for target in (angle.TARGET_MIN - 1, angle.TARGET_MAX + 1):
      with pytest.raises(AssertionError):
        mazdacan.create_angle_control(packer, 0, angle.MODE_DRIVE, target)

  def test_builder_sweep_round_trips(self):
    packer = CANPacker("mazda_2017")
    for target in range(angle.TARGET_MIN, angle.TARGET_MAX + 1, 37):
      for mode in (angle.MODE_STANDBY, angle.MODE_DRIVE):
        d = mazdacan.create_angle_control(packer, target, mode, target)[1]
        f = angle.decode_m1(d)
        assert (f["ctr"], f["req"], f["marker"], f["mode"], f["reserved"], f["target"]) == (target % 16, 0x800, 5, mode, 0, target)
        assert (d[2], f["p7"], f["pc"], f["p13"], f["low"]) == (0, 0, 0, 0, 0)
        assert angle.lkas_checksum(d) == d[7]

  def test_logged_frames_checksum(self):
    # the checksum is the EPS's own, so every logged stock / openpilot torque frame passes it
    _, logged = _load("logged_243.json")
    assert len(logged) == 24
    for g in logged:
      d = bytes.fromhex(g["hex"])
      assert angle.lkas_checksum(d) == d[7]
      # and none of them is an angle frame
      assert angle.decode_m1(d)["marker"] != angle.MARKER

  def test_torque_frames_never_carry_the_marker(self):
    packer = CANPacker("mazda_2017")

    class CP:
      flags = MazdaFlags.GEN1

    for torque in range(-2048, 2048, 7):
      for bit_1 in (0, 1):
        d = mazdacan.create_steering_control(packer, CP, torque, torque, {"BIT_1": bit_1})[1]
        f = angle.decode_m1(d)
        assert f["p8"] & 0x7FF == 0
        assert f["marker"] == 8 * bit_1

  def test_dbc_decodes_angle_signals(self):
    packer = CANPacker("mazda_2017")
    parser = CANParser("mazda_2017", [("CAM_LKAS", 0)], 0)
    _, frames = _load("frames_m1.json")
    for g in frames:
      dat = bytes.fromhex(g["hex"])
      parser.update([(0, [(0x243, dat, 0)])])
      v = parser.vl["CAM_LKAS"]
      assert (v["ANG_MARKER"], v["ANG_MODE"], v["ANG_RSVD"]) == (g["marker"], g["mode"], g["reserved"])
      assert v["ANG_TARGET"] == pytest.approx(g["target_01deg"] / 10.)
      # the torque signals decode exactly as before
      assert v["LKAS_REQUEST"] == g["req"] - 2048
      assert v["BIT_1"] == (g["marker"] >> 3)
    assert packer is not None


# ---- detection ----
def _get_params(fw_versions, car=CAR.MAZDA_CX5_2022):
  car_fw = [structs.CarParams.CarFw(ecu="eps", fwVersion=fw, address=0x730, brand="mazda") for fw in fw_versions]
  return CarInterface.get_params(car, {0: {}, 1: {}, 2: {}}, car_fw, False, False, False)


class TestDetection:
  def test_regex_admits_the_angle_image(self):
    import re
    assert re.fullmatch(FW_QUERY_CONFIG.fw_version_regex, ANGLE_FW)
    assert re.fullmatch(FW_QUERY_CONFIG.fw_version_regex, STOCK_FW)

  def test_angle_eps_on_cx5_2022(self):
    CP = _get_params([ANGLE_FW])
    assert CP.flags & MazdaFlags.ANGLE_EPS
    assert CP.flags & MazdaFlags.STEER_TO_ZERO_EPS
    assert CP.steerControlType == structs.CarParams.SteerControlType.angle
    assert CP.safetyConfigs[0].safetyParam & MazdaSafetyFlags.ANGLE
    assert not CP.dashcamOnly

  def test_angle_car_params(self):
    # P2: no torque tune on the angle EPS, its own delay and timer, steering down to the named minimum, not at standstill
    CP = _get_params([ANGLE_FW])
    assert CP.lateralTuning.which() != "torque"
    assert CP.steerActuatorDelay == pytest.approx(angle.STEER_ACTUATOR_DELAY) == pytest.approx(0.40)
    assert CP.steerLimitTimer == pytest.approx(angle.STEER_LIMIT_TIMER)
    assert CP.minSteerSpeed == angle.MIN_STEER_SPEED == 0.
    assert not CP.steerAtStandstill
    # the torque path on the same platform keeps its own
    CP = _get_params([STOCK_FW])
    assert CP.lateralTuning.which() == "torque" and CP.steerActuatorDelay == pytest.approx(0.14) and CP.steerLimitTimer == pytest.approx(0.8)

  def test_stock_eps_unchanged(self):
    CP = _get_params([STOCK_FW])
    assert not CP.flags & MazdaFlags.ANGLE_EPS
    assert CP.steerControlType == structs.CarParams.SteerControlType.torque
    assert not CP.safetyConfigs[0].safetyParam & MazdaSafetyFlags.ANGLE
    assert not CP.dashcamOnly

  def test_angle_eps_on_a_2017_21_cx5_runs_the_panda_model(self):
    # a 2021 CX-5 carrying the 2022-25 EPS (a tester's car, 2026-12-07, VIN year M): the EPS is the requirement
    from opendbc.car.vehicle_model import VehicleModel, calc_slip_factor
    CP = _get_params([ANGLE_FW], CAR.MAZDA_CX5)
    assert not CP.dashcamOnly
    assert CP.flags & MazdaFlags.ANGLE_EPS and CP.safetyConfigs[0].safetyParam & MazdaSafetyFlags.ANGLE
    assert CP.steerControlType == structs.CarParams.SteerControlType.angle
    ref = _get_params([ANGLE_FW])
    for k in ("wheelbase", "steerRatio", "centerToFront", "tireStiffnessFactor", "tireStiffnessFrontPerMass",
              "tireStiffnessRearPerMass", "rotationalInertiaPerMass"):
      assert getattr(CP, k) == pytest.approx(getattr(ref, k)), k
    assert calc_slip_factor(VehicleModel(CP)) == pytest.approx(angle.PANDA_SLIP_FACTOR, rel=1e-6)
    # the same car on stock firmware keeps its own specs
    stock = _get_params([STOCK_FW], CAR.MAZDA_CX5)
    assert stock.tireStiffnessFactor == pytest.approx(0.7) and stock.steerControlType == structs.CarParams.SteerControlType.torque

  @pytest.mark.parametrize("car", [c for c in CAR if c not in (CAR.MAZDA_CX5, CAR.MAZDA_CX5_2022)])
  def test_angle_eps_in_any_other_mazda_steers_with_its_own_specs(self, car):
    # owner 2026-12-07: the EPS is the requirement, any Mazda; the panda row stays the CX-5's
    CP = _get_params([ANGLE_FW], car)
    assert not CP.dashcamOnly
    assert CP.flags & MazdaFlags.ANGLE_EPS and CP.safetyConfigs[0].safetyParam & MazdaSafetyFlags.ANGLE
    assert CP.steerControlType == structs.CarParams.SteerControlType.angle
    own = car.config.specs
    assert CP.wheelbase == pytest.approx(own.wheelbase) and CP.steerRatio == pytest.approx(own.steerRatio)
    assert CP.tireStiffnessFactor == pytest.approx(own.tireStiffnessFactor)

  def test_unknown_modified_image_is_dashcam(self):
    for fw in (b'KSD5+3210X+Z+00' + b'\x00' * 9, b'KBST+3210X+A+00' + b'\x00' * 9):
      CP = _get_params([fw])
      assert CP.dashcamOnly
      assert not CP.flags & MazdaFlags.ANGLE_EPS
      assert not CP.safetyConfigs[0].safetyParam & MazdaSafetyFlags.ANGLE

  def test_angle_platforms_are_the_panda_row(self):
    # the panda's row is one vehicle model: the CX-5 2022's
    assert angle.ANGLE_MODEL_BODIES == (CAR.MAZDA_CX5_2022, CAR.MAZDA_CX5)
    assert angle.ANGLE_MODEL_PLATFORM == CAR.MAZDA_CX5_2022
    assert ANGLE_EPS_FW <= STEER_TO_ZERO_EPS_FW
    CP = angle.get_safety_CP()
    from opendbc.car.vehicle_model import VehicleModel, calc_slip_factor
    assert calc_slip_factor(VehicleModel(CP)) == pytest.approx(angle.PANDA_SLIP_FACTOR, rel=1e-6)
    assert CP.steerRatio == pytest.approx(angle.PANDA_STEER_RATIO)
    assert CP.wheelbase == pytest.approx(angle.PANDA_WHEELBASE)


# ---- feedback interlock ----
SPEED_EVERY = 8   # carState frames between the automatic SPEED pages (the EPS sends one every 96 ms)


def _feed(fb, frames, dt=0.01, speed=0., eps_speed=None):
  """One carState frame, one CAN batch dt after the last: the given frames. speed: ENGINE_DATA in km/h. Every SPEED_EVERY
  frames that carry a 0x6B2 with a non-zero counter and no 0x6B3, a SPEED page at eps_speed (default speed) goes with it,
  unless fb._test_no_speed."""
  t = getattr(fb, "_test_t", 0) + int(dt * 1e9)
  fb._test_t = t
  ctrs = [d[6] & 0xF for addr, d in frames if addr == angle.FB_FAST_ADDR and len(d) == 8]
  if angle.CTR_RESTART in ctrs:
    fb._test_n = 0   # a new run: its first SPEED page with the next non-zero counter
  if (not getattr(fb, "_test_no_speed", False) and ctrs and ctrs[0] != angle.CTR_RESTART
      and not any(addr == angle.FB_SLOW_ADDR for addr, _ in frames)):
    n = getattr(fb, "_test_n", 0)
    fb._test_n = n + 1
    if n % SPEED_EVERY == 0:
      frames = [(angle.FB_SLOW_ADDR, slow(ctrs[0], Page.SPEED, payload=speed_payload(speed if eps_speed is None else eps_speed))),
                *frames]
  for addr, d in frames:
    fb.add_frame(addr, d, t)
  fb.update(t, speed_kph=speed)


READY_CTRS = (1, 2)


def _ready_fb(reason=Reason.NO_REQUEST, build=angle.BUILD_ID):
  """A run from its start: IDENT (BUILD build) and counter 0, then counters 1 and 2: ready as soon as the stream is."""
  fb = AngleFeedback()
  _feed(fb, [(angle.FB_SLOW_ADDR, slow(0, build=build)), (angle.FB_FAST_ADDR, fast(0, reason))])
  for c in READY_CTRS:
    _feed(fb, [(angle.FB_FAST_ADDR, fast(c, reason))])
  return fb


class TestFeedback:
  def test_ready_needs_everything(self):
    assert _ready_fb().ready
    assert not AngleFeedback().ready

    fb = AngleFeedback()  # no 0x6B3
    for c in range(3):
      _feed(fb, [(angle.FB_FAST_ADDR, fast(c))])
    assert not fb.ready

    fb = AngleFeedback()  # no IDENT page: a LOOP page carries no build
    _feed(fb, [(angle.FB_SLOW_ADDR, slow(5, Page.LOOP))])
    for c in range(3):
      _feed(fb, [(angle.FB_FAST_ADDR, fast(c))])
    assert not fb.ready and not fb.build_bad

  def test_restart_frame_alone_is_not_fresh(self):
    # counter 0 starts a sequence and is its first frame: the next continuous frame makes it fresh
    fb = AngleFeedback()
    _feed(fb, [(angle.FB_SLOW_ADDR, slow(0)), (angle.FB_FAST_ADDR, fast(0))])
    assert not fb.eps_ready
    _feed(fb, [(angle.FB_FAST_ADDR, fast(1))])
    assert fb.eps_ready and fb.ready

  def test_restart_drops_freshness(self):
    fb = _ready_fb()
    _feed(fb, [(angle.FB_FAST_ADDR, fast(0))])
    assert not fb.eps_ready and fb.restarted
    _feed(fb, [(angle.FB_FAST_ADDR, fast(1))])
    assert fb.eps_ready and not fb.restarted and fb.ready
    # a restart followed by a jump: still nothing
    fb = _ready_fb()
    _feed(fb, [(angle.FB_FAST_ADDR, fast(0))])
    _feed(fb, [(angle.FB_FAST_ADDR, fast(2))])
    assert not fb.eps_ready

  def test_restarted_is_seen_even_when_fresh_again(self):
    # counter 0 and 1 in one carState frame: fresh again at the end of it, but the restart is reported
    fb = _ready_fb()
    _feed(fb, [(angle.FB_FAST_ADDR, fast(0)), (angle.FB_FAST_ADDR, fast(1))])
    assert fb.eps_ready and fb.restarted
    _feed(fb, [(angle.FB_FAST_ADDR, fast(2))])
    assert not fb.restarted

  def test_counter_wraps_past_zero(self):
    # 15 is followed by 1: 0 never appears inside a run
    fb = _ready_fb()
    for c in list(range(3, 16)) + [1, 2, 3]:
      _feed(fb, [(angle.FB_FAST_ADDR, fast(c))])
      assert fb.ready, c
    assert angle.next_counter(15) == 1 and angle.next_counter(0) == 1

  def test_jump_needs_two_continuous(self):
    for jump in (5, 9, 15):  # 2 -> jump: two missed frames or more
      fb = _ready_fb()
      _feed(fb, [(angle.FB_FAST_ADDR, fast(jump))])
      assert not fb.ready, jump
      _feed(fb, [(angle.FB_FAST_ADDR, fast(angle.next_counter(jump)))])
      assert not fb.ready, jump
      _feed(fb, [(angle.FB_FAST_ADDR, fast(angle.next_counter(angle.next_counter(jump))))])
      assert fb.ready, jump

  def test_one_missed_frame_keeps_the_sequence(self):
    # 2 -> 4, also across the wrap (14 -> 1, 15 -> 2): still ready, and the sequence goes on from there
    for start in (2, 14, 15):
      fb = _ready_fb()
      c = 2
      while c != start:
        c = angle.next_counter(c)
        _feed(fb, [(angle.FB_FAST_ADDR, fast(c))])
      c = angle.next_counter(angle.next_counter(c))
      _feed(fb, [(angle.FB_FAST_ADDR, fast(c))])
      assert fb.ready and fb.skips == 1, start
      _feed(fb, [(angle.FB_FAST_ADDR, fast(angle.next_counter(c)))])
      assert fb.ready, start

  def test_two_missed_frames_in_a_row_break_it(self):
    # 2 -> 4 -> 6: the second miss comes straight after the first
    fb = _ready_fb()
    _feed(fb, [(angle.FB_FAST_ADDR, fast(4))])
    assert fb.ready
    _feed(fb, [(angle.FB_FAST_ADDR, fast(6))])
    assert not fb.ready
    _feed(fb, [(angle.FB_FAST_ADDR, fast(7))])
    assert not fb.ready
    _feed(fb, [(angle.FB_FAST_ADDR, fast(8))])
    assert fb.ready
    # a continuous frame between them makes the second miss a single one again
    fb = _ready_fb()
    _feed(fb, [(angle.FB_FAST_ADDR, fast(4)), (angle.FB_FAST_ADDR, fast(5)), (angle.FB_FAST_ADDR, fast(7))])
    assert fb.ready and fb.skips == 2

  def test_missed_frame_at_the_start_of_a_run_breaks_it(self):
    # 0 -> 2: the run's first counted frame is missing, nothing is established yet
    fb = _ready_fb()
    _feed(fb, [(angle.FB_FAST_ADDR, fast(0)), (angle.FB_FAST_ADDR, fast(2))])
    assert not fb.fresh
    # 0, 1 -> 3: established (two continuous), so one miss is kept
    fb = _ready_fb()
    _feed(fb, [(angle.FB_FAST_ADDR, fast(0)), (angle.FB_FAST_ADDR, fast(1)), (angle.FB_FAST_ADDR, fast(3))])
    assert fb.fresh

  def test_counter_must_move(self):
    fb = _ready_fb()
    _feed(fb, [(angle.FB_FAST_ADDR, fast(2))])  # repeated counter: at once
    assert not fb.ready
    _feed(fb, [(angle.FB_FAST_ADDR, fast(3))])
    assert not fb.ready
    _feed(fb, [(angle.FB_FAST_ADDR, fast(4))])
    assert fb.ready

  def test_stale(self):
    # no 0x6B2 while CAN batches keep coming (0x082 every 10 ms here): fresh for FB_HOST_MAX_AGE_S of host time
    fb = _ready_fb()
    for _ in range(round(angle.FB_HOST_MAX_AGE_S / 0.01)):
      _feed(fb, [])
    assert fb.ready
    _feed(fb, [])
    assert not fb.ready
    # one 50 ms gap in delivery with nothing at all, then the batch that was held up, 0x6B2 in it: fresh
    fb = _ready_fb()
    _feed(fb, [(angle.FB_FAST_ADDR, fast(3))], dt=0.05)
    assert fb.ready

  def test_host_window_covers_the_jitter(self):
    # the panda's 36 ms is on its own clock; the host's window must not trip on 43 ms of delivery jitter
    # (honda_review RESPONSE 5) on top of it, and is no tighter rule: the panda still decides
    import re
    with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "../../../safety/modes/mazda.h")) as f:
      m = re.search(r"#define MAZDA_ANGLE_FB_MAX_AGE\s+(\d+)U", f.read())
    assert m is not None
    max_age_us = int(m.group(1))
    assert max_age_us == 3 * 12000
    assert angle.FB_HOST_MAX_AGE_S * 1e6 >= max_age_us + 43000

  def test_bad_checksum_ignored(self):
    fb = _ready_fb()
    bad = bytearray(fast(3, fault=True))
    bad[7] ^= 1
    _feed(fb, [(angle.FB_FAST_ADDR, bytes(bad))])
    assert fb.ready and fb.bad_frames == 1
    _feed(fb, [(angle.FB_FAST_ADDR, fast(3)[:7])])
    assert fb.bad_frames == 2

  @pytest.mark.parametrize("kw", [{"fault": True}, {"ref_latched": False}, {"armed": False}])
  def test_flags(self, kw):
    fb = _ready_fb()
    _feed(fb, [(angle.FB_FAST_ADDR, fast(3, **kw))])  # in sequence
    assert not fb.ready
    _feed(fb, [(angle.FB_FAST_ADDR, fast(4))])  # the next good frame counts again
    assert fb.eps_ready
    # a latched fault holds DRIVE off for EPS_FAULT_HOLD_S; the others are over on the next good frame
    assert fb.ready == ("fault" not in kw)
    fb = _ready_fb()
    _feed(fb, [(angle.FB_FAST_ADDR, fast(9, **kw))])  # counter jumped: no better
    assert not fb.ready

  def test_build_and_layout(self):
    bad = [*(slow(0, build=b) for b in (0x01, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08, 0x09, 0x0B, 0x0E, 0x0F, 0x10, 0x12)),
           slow(4, build=0x00),  # wrong build
           slow(4, Page.LAW, layout=1), slow(4, layout=2), slow(4, Page.SPEED, layout=3), slow(4, layout=3), slow(4, layout=5),
           slow(4, layout=0),  # wrong layout (3 is revision 2.2's)
           slow(0, Page.LOOP), slow(0, Page.LAW), slow(0, Page.SPEED),  # a run that does not start on IDENT
           slow(4, 6), slow(4, 7),  # pages layout 4 does not have
           _fb_frame(angle.FB_SLOW_ADDR, [0x10, 0x01, 0x7F, 0, 0, 0, 0])]  # a layout 1 frame
    for frame in bad:
      fb = _ready_fb()
      _feed(fb, [(angle.FB_SLOW_ADDR, frame)])
      _feed(fb, [(angle.FB_SLOW_ADDR, slow(4)), (angle.FB_FAST_ADDR, fast(3))])
      assert not fb.ready and fb.permanent_fault, frame.hex()  # sticky

  def test_build_only_on_ident(self):
    # byte 4 is the build on IDENT only: on the other pages it is payload and never checked
    fb = _ready_fb()
    for page in (Page.LAW, Page.LOOP, Page.MOTOR):
      _feed(fb, [(angle.FB_SLOW_ADDR, slow(3, page, payload=[0xFF, 0x80, 0x01])), (angle.FB_FAST_ADDR, fast(3))])
      assert fb.ready, page
      fb = _ready_fb()

  def test_pages_decoded_for_logs(self):
    fb = _ready_fb()
    _feed(fb, [(angle.FB_SLOW_ADDR, slow(3, Page.LAW, payload=[0x80, 0x85, 0xFE]))])
    assert fb.pages[Page.LAW]["authority"] == 0x80
    assert fb.pages[Page.LAW]["law_latched"] and fb.pages[Page.LAW]["seeds"] == 5 and fb.pages[Page.LAW]["driver"] == -2
    assert fb.cal_id == CAL_ID

  def test_seeds_read_for_logs(self):
    # page LAW byte 5 bits 6:0 are SEEDS, the engage-seed routine's write count; telemetry only. Page TBAR is gone: a
    # protocol error
    fb = _ready_fb()
    assert fb.seeds is None
    _feed(fb, [(angle.FB_SLOW_ADDR, slow(3, Page.LAW, payload=law_payload(seeds=0)))])
    assert fb.seeds == 0 and fb.ready
    _feed(fb, [(angle.FB_SLOW_ADDR, slow(4, Page.LAW, payload=law_payload(latched=True, seeds=0x7E)))])
    assert fb.seeds == 0x7E and fb.ready and fb.cause == angle.Cause.NONE
    _feed(fb, [(angle.FB_SLOW_ADDR, slow(5, Page.TBAR, payload=[0, 0x10, 0xFE]))])
    assert fb.protocol_bad and fb.permanent_fault and fb.cause == angle.Cause.PROTOCOL

  def test_cal_invalid_is_permanent(self):
    fb = _ready_fb()
    _feed(fb, [(angle.FB_FAST_ADDR, fast(3, Reason.CAL_INVALID, fault=True, armed=False))])
    assert fb.permanent_fault and fb.cause == angle.Cause.CAL_INVALID
    # its own cause (rev 2.5 item 5), not EPS_FAULT, and sticky: a later good frame, a new run, or no telemetry at all
    _feed(fb, [(angle.FB_FAST_ADDR, fast(4))])
    assert fb.permanent_fault and not fb.ready and not fb.eps_ready and fb.cause == angle.Cause.CAL_INVALID
    _feed(fb, [(angle.FB_SLOW_ADDR, slow(0)), (angle.FB_FAST_ADDR, fast(0))])
    _feed(fb, [], dt=1.)
    assert fb.permanent_fault and fb.cause == angle.Cause.CAL_INVALID
    # R3 (spec 2.5.1): reason 10 latches whatever FAULT says; the EPS normally sends it with FAULT 0
    fb = _ready_fb()
    _feed(fb, [(angle.FB_FAST_ADDR, fast(3, Reason.CAL_INVALID, armed=False))])
    assert fb.permanent_fault and fb.cause == angle.Cause.CAL_INVALID
    # on any checksum-good frame, fresh or not: the first frame of a run (counter 0, never fresh) latches it too
    fb = AngleFeedback()
    _feed(fb, [(angle.FB_SLOW_ADDR, slow(0)), (angle.FB_FAST_ADDR, fast(0, Reason.CAL_INVALID, armed=False))])
    assert fb.permanent_fault and fb.cause == angle.Cause.CAL_INVALID
    for c in READY_CTRS:
      _feed(fb, [(angle.FB_FAST_ADDR, fast(c))])
    assert fb.permanent_fault and not fb.ready and fb.cause == angle.Cause.CAL_INVALID
    for reason in (Reason.PROTOCOL, Reason.JUMP, Reason.STALE, Reason.ANGLE_MISMATCH, Reason.SLEW):   # the latched faults
      fb = _ready_fb()
      _feed(fb, [(angle.FB_FAST_ADDR, fast(3, reason, fault=True, armed=False))])
      assert not fb.permanent_fault and not fb.ready and fb.cause == angle.Cause.EPS_FAULT and fb.reason == reason, reason

class TestJitter:
  """Host-side delivery jitter (honda_review RESPONSE 5: up to 43 ms on a comma device): the EPS sends on its own
  clock, pandad reads in batches at irregular times (stalls up to 50 ms), and card drains up to 5 batches in one
  carState update. Every age test on this side is on the batch clock or counts frames, so nothing trips."""

  @staticmethod
  def _drive(seed, seconds, stop_at=None):
    import random
    rng = random.Random(seed)
    fb, sender = AngleFeedback(), AngleSender()
    t_eps = 0.     # ms, next 0x6B2 on the bus
    eps_ctr, zeros, n = 0, 2, 0
    read_ms, batches, out, drive = 0., [], [], False
    while read_ms < seconds * 1000.:
      # pandad: a read every 10 ms, or a stall of up to 50 ms
      read_ms += 10. if rng.random() < 0.8 else rng.uniform(10., 50.)
      frames = []
      while t_eps <= read_ms:
        if stop_at is None or t_eps < stop_at * 1000.:
          reason = Reason.STEERING if drive else Reason.NO_REQUEST
          # both frames, the run's two counter-0 frames on IDENT, then the layout 4 page cycle
          page = Page.IDENT if zeros else angle.PAGE_CYCLE[n % len(angle.PAGE_CYCLE)]
          payload = speed_payload(72.) if page == Page.SPEED else None
          frames.append((angle.FB_SLOW_ADDR, slow(eps_ctr, page, payload=payload)))
          frames.append((angle.FB_FAST_ADDR, fast(eps_ctr, reason)))
          if zeros:
            zeros -= 1
            eps_ctr = angle.CTR_RESTART if zeros else 1
          else:
            eps_ctr = angle.next_counter(eps_ctr)
          n += 1
        t_eps += 12.
      batches.append((int(read_ms * 1e6), frames))
      # card: drains 1-5 batches in one update
      if len(batches) >= rng.randint(1, 5):
        for t, fr in batches:
          for addr, d in fr:
            fb.add_frame(addr, d, t)
        fb.update(batches[-1][0], speed_kph=72.)
        mode, _ = sender.update(True, 0., 0., 20., fb, False)
        drive = mode == angle.MODE_DRIVE
        out.append((batches[-1][0] / 1e6, len(batches), fb.eps_ready, drive, any(a == angle.FB_FAST_ADDR for _, fr in batches for a, _ in fr)))
        batches = []
    return out

  @pytest.mark.parametrize("seed", range(5))
  def test_jittered_delivery_never_drops_drive(self, seed):
    out = self._drive(seed, 60.)
    engaged = next(i for i, r in enumerate(out) if r[3])
    assert out[engaged][0] < 3000.
    assert all(r[2] and r[3] for r in out[engaged:]), [r for r in out[engaged:] if not (r[2] and r[3])][:3]
    assert max(r[1] for r in out) == 5 and max(b[0] - a[0] for a, b in zip(out, out[1:], strict=False)) >= 45.
    # a host-clock rule at the panda's 36 ms would have tripped: updates carrying a 0x6B2 lie further apart
    with_fb = [r[0] for r in out if r[4]]
    assert max(b - a for a, b in zip(with_fb, with_fb[1:], strict=False)) > 36.

  def test_telemetry_that_stops_still_goes_stale(self):
    out = self._drive(1, 10., stop_at=8.)
    gone = [r for r in out if r[0] > 8000.]
    stale_at = next(r[0] for r in gone if not r[2])
    # the last 0x6B2 went out before 8.0 s; stale within the host window plus one delivery gap
    assert stale_at - 8000. <= angle.FB_HOST_MAX_AGE_S * 1000. + 50.
    assert not any(r[3] for r in out if r[0] >= stale_at)


EPS_TICK_MS = 4
FB_MAX_AGE_MS = 36   # three 0x6B2 periods


# ---- sender ----
class Run:
  """Drives an AngleSender with fresh feedback every frame."""

  def __init__(self, reason=Reason.NO_REQUEST, build=angle.BUILD_ID):
    self.s = AngleSender()
    self.fb = _ready_fb(reason, build)
    self.ctr = 3
    self.reason = reason

  def restart(self, **kw):
    """The EPS starts a new run: counter 0."""
    self.ctr = 0
    return self.step(**kw)

  def step(self, lat_active=True, desired=0., wheel=0., v=20., rejected=False, reason=None, fresh=True, dt=0.01, **kw):
    if reason is not None:
      self.reason = reason
    if fresh:
      _feed(self.fb, [(angle.FB_FAST_ADDR, fast(self.ctr, self.reason, **kw))], dt=dt, speed=v * 3.6)
      self.ctr = angle.next_counter(self.ctr)
    else:
      _feed(self.fb, [], dt=dt, speed=v * 3.6)
    return self.s.update(lat_active, desired, wheel, v, self.fb, rejected)


class TestSender:
  def test_standby_is_the_wheel(self):
    r = Run()
    assert r.step(lat_active=False, wheel=12.34) == (angle.MODE_STANDBY, 123)
    assert r.step(lat_active=False, wheel=-45.66) == (angle.MODE_STANDBY, -457)
    assert r.step(lat_active=False, wheel=600.) == (angle.MODE_STANDBY, angle.PANDA_MAX_ANGLE)

  @pytest.mark.parametrize("sign", [1, -1])
  def test_between_cap_and_lock(self, sign):
    # owner decision 3: lock 484 deg, cap 470 deg. With the wheel past the cap (at the lock, or just past the cap)
    # STANDBY goes out at the cap and DRIVE never engages, at any speed; back inside, it does
    assert angle.PANDA_MAX_ANGLE / angle.DEG_TO_CAN == 470. < angle.WHEEL_LOCK_DEG == 484.
    assert angle.AngleLimits.ANGLE_LIMITS.STEER_ANGLE_MAX == 470.
    for wheel in (470.2, 476., angle.WHEEL_LOCK_DEG):
      for v in (0.5, 2., 5.):
        r = Run()
        out = [r.step(wheel=sign * wheel, v=v, desired=sign * wheel) for _ in range(3 * angle.STANDBY_HOLD_FRAMES)]
        assert out == [(angle.MODE_STANDBY, sign * angle.PANDA_MAX_ANGLE)] * len(out), (wheel, v)
    r = Run()
    modes = [r.step(wheel=sign * 469.9, v=0.5)[0] for _ in range(angle.STANDBY_HOLD_FRAMES + 1)]
    assert modes[-1] == angle.MODE_DRIVE

  def test_engage_after_standby_hold(self):
    r = Run()
    modes = [r.step(wheel=5.)[0] for _ in range(angle.STANDBY_HOLD_FRAMES + 1)]
    assert modes == [angle.MODE_STANDBY] * angle.STANDBY_HOLD_FRAMES + [angle.MODE_DRIVE]

  def test_first_drive_steps_from_the_last_standby(self):
    r = Run()
    for _ in range(angle.STANDBY_HOLD_FRAMES):
      r.step(wheel=5.)
    mode, target = r.step(desired=90., wheel=5.)
    step = get_max_angle_delta_vm(20., r.s.VM, angle.AngleLimits)
    assert mode == angle.MODE_DRIVE
    assert abs(target / 10. - 5.) <= step + 0.05

  @pytest.mark.parametrize("block", ["lat", "stale", "unlatched", "fault", "unarmed", "steering", "rejected", "wheel"])
  def test_no_engage(self, block):
    r = Run(Reason.STEERING if block == "steering" else Reason.NO_REQUEST)
    if block == "stale":
      # telemetry gone for longer than the host window before lateral comes on
      for _ in range(round(angle.FB_HOST_MAX_AGE_S / 0.01) + 1):
        r.step(lat_active=False, fresh=False)
    for _ in range(30):
      mode, _ = r.step(lat_active=block != "lat", fresh=block != "stale", ref_latched=block != "unlatched", fault=block == "fault",
                       armed=block != "unarmed", rejected=block == "rejected", wheel=200. if block == "wheel" else 0., v=30.)
      assert mode == angle.MODE_STANDBY

  def test_armed_alone_does_not_skip_the_hold(self):
    # ARMED replaces the inference, the hold stays as an extra: ARMED from the first frame, DRIVE only after the hold
    r = Run()
    assert r.fb.fast["armed"]
    modes = [r.step()[0] for _ in range(angle.STANDBY_HOLD_FRAMES + 1)]
    assert modes[:angle.STANDBY_HOLD_FRAMES] == [angle.MODE_STANDBY] * angle.STANDBY_HOLD_FRAMES

  def test_hold_breaks_on_unarmed(self):
    r = Run()
    for _ in range(angle.STANDBY_HOLD_FRAMES - 1):
      r.step()
    r.step(armed=False)
    modes = [r.step()[0] for _ in range(angle.STANDBY_HOLD_FRAMES + 1)]
    assert modes == [angle.MODE_STANDBY] * angle.STANDBY_HOLD_FRAMES + [angle.MODE_DRIVE]

  def test_restart_drops_drive_and_the_hold(self):
    r = self._engaged()
    r.fb.add_frame(angle.FB_FAST_ADDR, fast(0, Reason.STEERING))
    r.ctr, r.fb._test_n = 1, 0
    assert r.step(reason=Reason.STEERING)[0] == angle.MODE_STANDBY
    # fresh again on the next frame, and the hold starts over
    modes = [r.step(reason=Reason.NO_REQUEST)[0] for _ in range(angle.STANDBY_HOLD_FRAMES + 1)]
    assert modes == [angle.MODE_STANDBY] * angle.STANDBY_HOLD_FRAMES + [angle.MODE_DRIVE]

  def test_restart_inside_one_frame(self):
    # counter 0 and 1 arrive in the same carState frame: fresh at its end, and still a restart
    r = self._engaged()
    r.fb.add_frame(angle.FB_FAST_ADDR, fast(0, Reason.STEERING))
    r.ctr, r.fb._test_n = 1, 0
    assert r.step(reason=Reason.STEERING)[0] == angle.MODE_STANDBY
    assert r.step(reason=Reason.NO_REQUEST)[0] == angle.MODE_STANDBY

  def _engaged(self):
    r = Run()
    for _ in range(angle.STANDBY_HOLD_FRAMES + 1):
      r.step()
    assert r.s.drive
    return r

  @pytest.mark.parametrize("reason", [Reason.STEERING, Reason.AUTHORITY_ZERO])
  def test_stays_in_drive(self, reason):
    r = self._engaged()
    for _ in range(100):
      assert r.step(reason=reason)[0] == angle.MODE_DRIVE

  @pytest.mark.parametrize("reason", [Reason.PROTOCOL, Reason.JUMP, Reason.STALE, Reason.ANGLE_INVALID, Reason.STOCK_INHIBIT,
                                      Reason.ANGLE_MISMATCH, Reason.SPEED_INVALID])
  def test_drops_on_reason(self, reason):
    r = self._engaged()
    for _ in range(angle.ENGAGE_GRACE_FRAMES + 1):
      r.step(reason=Reason.STEERING)
    assert r.step(reason=reason)[0] == angle.MODE_STANDBY
    # and holds STANDBY before trying again
    for _ in range(angle.STANDBY_HOLD_FRAMES - 1):
      assert r.step(reason=Reason.NO_REQUEST)[0] == angle.MODE_STANDBY

  def test_grace_is_frames_and_time(self):
    # carState updates closer than 10 ms of batch time (catching up): the window is still 100 ms of batch time
    r = self._engaged()
    dt = 0.004
    n = 0
    while r.step(reason=Reason.NO_REQUEST, dt=dt)[0] == angle.MODE_DRIVE:
      n += 1
    assert n + 1 >= angle.ENGAGE_GRACE_S / dt - 1 > angle.ENGAGE_GRACE_FRAMES and r.s.not_running

  def test_grace_for_steering(self):
    r = self._engaged()
    modes = [r.step(reason=Reason.NO_REQUEST)[0] for _ in range(angle.ENGAGE_GRACE_FRAMES + 2)]
    assert modes[:angle.ENGAGE_GRACE_FRAMES - 1] == [angle.MODE_DRIVE] * (angle.ENGAGE_GRACE_FRAMES - 1)
    assert modes[-1] == angle.MODE_STANDBY
    assert r.s.not_running

  @pytest.mark.parametrize("block", ["lat", "stale", "unlatched", "fault", "unarmed", "rejected", "jump"])
  def test_drops_at_once(self, block):
    r = self._engaged()
    if block == "jump":
      r.ctr = angle.next_counter(angle.next_counter(r.ctr))  # two missed 0x6B2
    mode, _ = r.step(lat_active=block != "lat", ref_latched=block != "unlatched", fault=block == "fault", armed=block != "unarmed",
                     rejected=block == "rejected", reason=Reason.STEERING)
    if block == "stale":
      for _ in range(round(angle.FB_HOST_MAX_AGE_S / 0.01) + 1):
        mode, _ = r.step(fresh=False)
    assert mode == angle.MODE_STANDBY

  @pytest.mark.parametrize("v", [0., 1., 5., 10., 20., 33.])
  def test_drive_within_panda_limits(self, v):
    # every DRIVE target is inside what the panda allows at that speed (the spec's float32 model)
    max_can, delta_can = panda_angle_limits(v)
    r = Run(Reason.STEERING)
    for _ in range(angle.STANDBY_HOLD_FRAMES + 1):
      r.step(v=v, reason=Reason.NO_REQUEST)
    assert r.s.drive
    last = 0
    for i in range(400):
      desired = 600. * math.sin(i / 7.)
      mode, target = r.step(desired=desired, v=v, reason=Reason.STEERING)
      assert mode == angle.MODE_DRIVE
      assert abs(target) <= min(max_can, angle.PANDA_MAX_ANGLE)
      assert abs(target - last) <= delta_can
      last = target

  @pytest.mark.parametrize("v", [0., 1., 3., 5., 6., 6.5, 8., 20.])
  def test_angle_rate_cap(self, v):
    # 250 deg/s (2.5 deg per frame) on top of the vehicle model: it binds below about 6.4 m/s, where the
    # model's jerk limit allows more (10047 deg/s at 1 m/s and below, 634 at 4, 285 at 6, 163 at 8)
    vm_delta = get_max_angle_delta_vm(max(v, 1.), AngleSender().VM, type("L", (), {"ANGLE_LIMITS": angle.AngleSteeringLimitsVM(470.),
                                                                                 "STEER_STEP": 1}))
    step = min(vm_delta, angle.MAX_ANGLE_RATE_DEG_S * DT_CTRL)
    r = Run(Reason.STEERING)
    for _ in range(angle.STANDBY_HOLD_FRAMES + 1):
      r.step(v=v, reason=Reason.NO_REQUEST)
    assert r.s.drive
    last, deltas = 0, []
    for i in range(60):
      desired = 300. if i < 30 else -300.   # far past any rate
      _, target = r.step(desired=desired, v=v, reason=Reason.STEERING)
      deltas.append(abs(target - last))
      last = target
    assert max(deltas) <= round(step * angle.DEG_TO_CAN) + 1
    assert max(deltas) >= round(step * angle.DEG_TO_CAN) - 1   # and it is the limit that binds
    # the panda's MAZDA_ANGLE_RATE_MAX is exact: never 26 counts from a rounded 2.5 deg step
    assert max(deltas) <= 25
    assert (vm_delta > angle.MAX_ANGLE_RATE_DEG_S * DT_CTRL) == (v < 6.4)


# ---- revision 2.2 ----
def _spec_consts():
  import importlib.util
  path = os.path.join(SPEC, "consts.py")
  if not os.path.isfile(path):
    pytest.skip("the eps_angle spec is not beside this repo")
  s = importlib.util.spec_from_file_location("eps_spec_consts", path)
  assert s is not None and s.loader is not None
  mod = importlib.util.module_from_spec(s)
  s.loader.exec_module(mod)
  return mod


class TestRestart22:
  def test_two_zeros_then_fresh_on_one(self):
    fb = _ready_fb()
    _feed(fb, [(angle.FB_FAST_ADDR, fast(0))])
    _feed(fb, [(angle.FB_FAST_ADDR, fast(0))])
    assert not fb.eps_ready and fb.restarted
    _feed(fb, [(angle.FB_FAST_ADDR, fast(1))])
    assert fb.eps_ready and fb.restarts == 2   # _ready_fb's run and this one: the second zero is the same run

  def test_zero_never_fresh_however_often(self):
    fb = _ready_fb()
    for _ in range(5):
      _feed(fb, [(angle.FB_FAST_ADDR, fast(0))])
      assert not fb.eps_ready

  def test_one_lost_zero_cannot_fake_continuity(self):
    # the old run ended on 15; the new run's first zero is lost: the second one still restarts it
    fb = _ready_fb()
    for c in range(3, 16):
      _feed(fb, [(angle.FB_FAST_ADDR, fast(c))])
    assert fb.ready
    _feed(fb, [(angle.FB_FAST_ADDR, fast(0, Reason.STEERING))])
    assert not fb.eps_ready and fb.restarted
    _feed(fb, [(angle.FB_FAST_ADDR, fast(1))])
    assert fb.eps_ready and fb.ready   # a new run, ready as soon as its stream is


class TestSpeed22:
  def test_speed_margin_is_the_specs(self):
    assert angle.CLAMP_SPEED_MARGIN_RAW == _spec_consts().CLAMP_SPEED_MARGIN_RAW

  def test_reason_11_is_not_a_fault(self):
    fb = _ready_fb()
    _feed(fb, [(angle.FB_FAST_ADDR, fast(3, Reason.SPEED_INVALID))])
    assert fb.eps_ready and not fb.ready and not fb.permanent_fault
    assert fb.speed_invalid and fb.cause == angle.Cause.SPEED_INVALID
    _feed(fb, [(angle.FB_FAST_ADDR, fast(4))])
    assert fb.ready and fb.cause == angle.Cause.NONE

  def test_speed_bad_on_the_page(self):
    # in STANDBY the EPS reports NO_REQUEST over it: the SPEED page is what tells
    fb = _ready_fb()
    _feed(fb, [(angle.FB_SLOW_ADDR, slow(3, Page.SPEED, payload=speed_payload(0., bad=True))), (angle.FB_FAST_ADDR, fast(3))])
    assert not fb.ready and fb.cause == angle.Cause.SPEED_INVALID and not fb.permanent_fault
    _feed(fb, [(angle.FB_SLOW_ADDR, slow(4, Page.SPEED, payload=speed_payload(0.))), (angle.FB_FAST_ADDR, fast(4))])
    assert fb.ready

  def test_speed_page_needed_and_fresh(self):
    fb = _ready_fb()
    fb._test_no_speed = True
    c, n = 2, 0
    while fb.ready:
      c = angle.next_counter(c)
      _feed(fb, [(angle.FB_FAST_ADDR, fast(c))])
      n += 1
      assert n < 200
    assert fb.cause == angle.Cause.SPEED_UNKNOWN and fb.eps_ready
    assert angle.SPEED_PAGE_TIMEOUT_S - 0.1 <= n * 0.01 <= angle.SPEED_PAGE_TIMEOUT_S + 0.01
    # a restart forgets it
    fb = _ready_fb()
    _feed(fb, [(angle.FB_FAST_ADDR, fast(0))])
    assert fb.speed is None

  @pytest.mark.parametrize("sign", [1, -1])
  def test_mismatch_with_hysteresis(self, sign):
    fb = _ready_fb()
    fb._test_c = 2

    def page(eps_kph, ours=60.):
      fb._test_c = angle.next_counter(fb._test_c)
      _feed(fb, [(angle.FB_SLOW_ADDR, slow(fb._test_c, Page.SPEED, payload=speed_payload(eps_kph))),
                 (angle.FB_FAST_ADDR, fast(fb._test_c))], speed=ours)
      return fb.ready

    m, c = angle.SPEED_MISMATCH_KPH, angle.SPEED_MATCH_KPH
    assert (m, c) == (2., 1.)
    assert page(60. + sign * m)                        # the spec's allowance, 4 counts: still fine
    assert not page(60. + sign * (m + .5))             # one count beyond it
    assert fb.cause == angle.Cause.SPEED_MISMATCH and not fb.permanent_fault
    assert not page(60. + sign * (c + .5))             # held until well inside
    assert not page(60. + sign * (c + .5))
    assert page(60. + sign * c)
    assert page(60. + sign * m)

  def test_engine_data_speed_reaches_the_comparison(self):
    # carstate gives ENGINE_DATA (the panda's source) in km/h: a 0x6B3 alone, compared on the next update
    fb = _ready_fb()
    fb._test_no_speed = True
    _feed(fb, [(angle.FB_SLOW_ADDR, slow(3, Page.SPEED, payload=speed_payload(30.))), (angle.FB_FAST_ADDR, fast(3))], speed=20.)
    assert fb.speed_mismatch
    _feed(fb, [(angle.FB_FAST_ADDR, fast(4))], speed=30.)
    assert fb.speed_mismatch   # judged on SPEED pages only
    _feed(fb, [(angle.FB_SLOW_ADDR, slow(5, Page.SPEED, payload=speed_payload(30.))), (angle.FB_FAST_ADDR, fast(5))], speed=30.)
    assert not fb.speed_mismatch

  def test_sender_drops_on_mismatch(self):
    r = TestSender()._engaged()
    for _ in range(angle.ENGAGE_GRACE_FRAMES + 1):
      r.step(reason=Reason.STEERING)
    ctr = r.ctr
    _feed(r.fb, [(angle.FB_SLOW_ADDR, slow(ctr, Page.SPEED, payload=speed_payload(72. + 5.))),
                 (angle.FB_FAST_ADDR, fast(ctr, Reason.STEERING))], speed=72.)
    r.ctr = angle.next_counter(ctr)
    assert r.s.update(True, 0., 0., 20., r.fb, False)[0] == angle.MODE_STANDBY
    assert r.s.cause == angle.Cause.SPEED_MISMATCH


class TestTargetClamp22:
  def test_own_clamp_is_inside_the_eps_row(self):
    # the sender's copy of the EPS clamp (no + 0.2, float64 model) is never above the EPS's row at that speed
    C = _spec_consts()
    clamp, _ = C.gen_clamp_and_jump()
    fb = AngleFeedback()
    for raw in range(0, len(clamp), 3):
      fb.speed = {"speed_used_kph": raw * 0.5}
      assert fb.eps_clamp_deg * angle.DEG_TO_CAN <= clamp[raw], raw
      assert fb.eps_clamp_deg * angle.DEG_TO_CAN >= clamp[raw] - 6, raw   # and not far below it

  def test_target_kept_inside_the_eps_clamp(self):
    # the sender's own limits use vEgoRaw (wheel speeds) without the panda's 1 m/s fudge and so normally stay
    # inside the clamp; here vEgoRaw reads far low (1 m/s) while ENGINE_DATA and the EPS read 54 km/h, so only
    # the clamp at SPD_USED keeps the target where the EPS accepts it
    r = Run(Reason.STEERING)
    for i in range(angle.STANDBY_HOLD_FRAMES + 300):
      c = r.ctr
      _feed(r.fb, [(angle.FB_SLOW_ADDR, slow(c, Page.SPEED, payload=speed_payload(54.))),
                   (angle.FB_FAST_ADDR, fast(c, Reason.STEERING if r.s.drive else Reason.NO_REQUEST))], speed=54.)
      r.ctr = angle.next_counter(c)
      mode, target = r.s.update(True, 400., 0., 1., r.fb, False)
      if i > angle.STANDBY_HOLD_FRAMES:
        assert mode == angle.MODE_DRIVE
    assert abs(target) <= r.fb.eps_clamp_deg * angle.DEG_TO_CAN + 0.5
    assert abs(target) >= r.fb.eps_clamp_deg * angle.DEG_TO_CAN - 1   # it reached it

  def test_tgt_clamp_drops_and_holds_off(self):
    r = TestSender()._engaged()
    for _ in range(angle.ENGAGE_GRACE_FRAMES + 1):
      r.step(reason=Reason.STEERING)

    def frame(clamp, reason=Reason.STEERING):
      c = r.ctr
      _feed(r.fb, [(angle.FB_SLOW_ADDR, slow(c, Page.SPEED, payload=speed_payload(72.), tgt_clamp=clamp)),
                   (angle.FB_FAST_ADDR, fast(c, reason))], speed=72.)
      r.ctr = angle.next_counter(c)
      return r.s.update(True, 0., 0., 20., r.fb, False)[0]

    # one or two in a row: a momentary clamp, keep going
    assert [frame(True), frame(True), frame(False), frame(True)] == [angle.MODE_DRIVE] * 4
    assert frame(True) == angle.MODE_DRIVE
    assert frame(True) == angle.MODE_STANDBY and r.s.cause == angle.Cause.TARGET_CLAMP
    # no DRIVE for TGT_CLAMP_HOLD_S, however ready
    n = 1
    while frame(False, Reason.NO_REQUEST) == angle.MODE_STANDBY:
      n += 1
      assert n < 200
    assert angle.TGT_CLAMP_HOLD_S / 0.01 - 1 <= n <= angle.TGT_CLAMP_HOLD_S / 0.01 + 1


class TestCeilingStep:
  """The lateral-accel ceiling moves with vEgoRaw: where it binds, the target follows it down at the per-frame step, never
  in one frame (the panda checks the step on every frame)."""

  @staticmethod
  def _engaged_at(v=20.):
    r = Run(Reason.STEERING)
    for _ in range(angle.STANDBY_HOLD_FRAMES + 1):
      r.step(v=v, reason=Reason.NO_REQUEST)
    assert r.s.drive
    return r

  def test_ceiling_falls_at_speed(self):
    # route 00000156 t=898.0: the plan past the ceiling, the speed steps 12.683 -> 12.772 m/s and the ceiling falls 68.73 ->
    # 67.80 deg. The target walks down at the jerk step (the panda's, from its slowest recent speed less 1 m/s, + 1 count)
    r = self._engaged_at(12.683)
    for _ in range(400):
      _, last = r.step(v=12.683, desired=-90., wheel=-70.3, reason=Reason.STEERING)
    assert r.s.drive and last == round(-r.s.max_angle(12.683) * angle.DEG_TO_CAN)
    panda_step = get_max_angle_delta_vm(12.683 - 1., r.s.VM, angle.AngleLimits) * angle.DEG_TO_CAN + 1
    for _ in range(5):
      mode, t = r.step(v=12.772, desired=-90., wheel=-70.3, reason=Reason.STEERING)
      assert mode == angle.MODE_DRIVE and abs(t - last) <= panda_step, (t, last, panda_step)
      last = t
    assert last == round(-r.s.max_angle(12.772) * angle.DEG_TO_CAN)

  @pytest.mark.parametrize("v0,v1", [(6.93, 7.03), (7.03, 6.93), (6.5, 7.5)])
  def test_ceiling_jitter_at_a_crawl(self, v0, v1):
    # a tight turn at 25 km/h (v3 tester, 185.9 s): vEgoRaw wobbles and the ceiling at 210 deg moves 3.8 deg or more in one
    # frame. The target never steps more than the panda's 2.5 deg, and settles on the new ceiling
    r = self._engaged_at(v0)
    for _ in range(600):
      _, last = r.step(v=v0, desired=-400., wheel=-200., reason=Reason.STEERING)
    assert last == round(-r.s.max_angle(v0) * angle.DEG_TO_CAN)
    targets = [r.step(v=v1, desired=-400., wheel=-200., reason=Reason.STEERING)[1] for _ in range(100)]
    assert all(abs(b - a) <= 25 for a, b in zip([last, *targets], targets, strict=False))
    assert targets[-1] == round(-r.s.max_angle(v1) * angle.DEG_TO_CAN)
    # (the change is more than one step's worth: the case the panda refused)
    assert abs(r.s.max_angle(v1) - r.s.max_angle(v0)) > 2.5


class TestGrid22:
  def test_last_target_is_what_went_out(self):
    # a 2.5 deg step from 0.05 deg is 2.55 deg, which rounds to 26 counts from the 0 that went out: the next step
    # is taken from the 0.1 deg grid instead, so it is 25 counts at most
    v = 3.
    r = TestCeilingStep._engaged_at(v)
    _, t0 = r.step(desired=0.05, v=v, reason=Reason.STEERING)
    assert r.s.apply_angle_last == t0 / angle.DEG_TO_CAN
    prev = t0
    for _ in range(20):
      _, t = r.step(desired=100., v=v, reason=Reason.STEERING)
      assert abs(t - prev) <= 25 and r.s.apply_angle_last == t / angle.DEG_TO_CAN
      prev = t


class TestAuthClip23:
  """AUTH_CLIP (layout 4): telemetry only. Persistent for AUTH_CLIP_FRAMES 0x6B3 in a row, it is reported, and DRIVE
  goes on."""

  @staticmethod
  def _clip(r, clip):
    # on the SPEED page, so the speed stays fresh while every 0x6B3 is given here
    c = r.ctr
    _feed(r.fb, [(angle.FB_SLOW_ADDR, slow(c, Page.SPEED, payload=speed_payload(72.), auth_clip=clip)),
                 (angle.FB_FAST_ADDR, fast(c, Reason.STEERING))], speed=72.)
    r.ctr = angle.next_counter(c)
    return r.s.update(True, 0., 0., 20., r.fb, False)[0]

  def test_persistent_only(self):
    r = TestSender()._engaged()
    for _ in range(angle.ENGAGE_GRACE_FRAMES + 1):
      r.step(reason=Reason.STEERING)
    for i in range(angle.AUTH_CLIP_FRAMES - 1):
      assert self._clip(r, True) == angle.MODE_DRIVE
      assert not r.fb.auth_clipped, i
    assert self._clip(r, True) == angle.MODE_DRIVE and r.fb.auth_clipped
    assert r.s.cause == angle.Cause.NONE   # not a reason to leave DRIVE
    # one frame without it starts the count over
    assert self._clip(r, False) == angle.MODE_DRIVE and not r.fb.auth_clipped
    assert self._clip(r, True) == angle.MODE_DRIVE and not r.fb.auth_clipped

  def test_every_page_and_restart(self):
    fb = _ready_fb()
    pages = [Page.LOOP, Page.MOTOR, Page.TBAR, Page.LAW]
    c = 2
    for i in range(angle.AUTH_CLIP_FRAMES):
      c = angle.next_counter(c)
      _feed(fb, [(angle.FB_SLOW_ADDR, slow(c, pages[i % 4], auth_clip=True)), (angle.FB_FAST_ADDR, fast(c))])
    assert fb.auth_clipped
    # the EPS sends 0x6B2 then 0x6B3 on a tick: a new run counts from its own first 0x6B3
    _feed(fb, [(angle.FB_FAST_ADDR, fast(0)), (angle.FB_SLOW_ADDR, slow(0, auth_clip=True))])
    assert not fb.auth_clipped and fb.auth_clip_frames == 1

  def test_shaper_clamp_is_on_page_motor(self):
    d = angle.decode_slow(slow(3, Page.MOTOR, payload=[0x12, 0x34, 0x01]))
    assert d["motor"] == 0x1234 and d["shaper_clamp"] and not d["auth_clip"]
    d = angle.decode_slow(slow(3, Page.MOTOR, payload=[0x12, 0x34, 0x00], auth_clip=True))
    assert not d["shaper_clamp"] and d["auth_clip"]
    assert "shaper_clamp" not in angle.decode_slow(slow(3, Page.LOOP, payload=[0, 0, 1]))


class TestCause22:
  def test_causes(self):
    assert AngleFeedback().cause == angle.Cause.BUILD
    fb = AngleFeedback()
    _feed(fb, [(angle.FB_SLOW_ADDR, slow(0)), (angle.FB_FAST_ADDR, fast(0))])
    assert fb.cause == angle.Cause.NO_TELEMETRY
    _feed(fb, [(angle.FB_FAST_ADDR, fast(1, ref_latched=False))])
    assert fb.cause == angle.Cause.ANGLE_INVALID
    _feed(fb, [(angle.FB_FAST_ADDR, fast(2, fault=True))])
    assert fb.cause == angle.Cause.EPS_FAULT
    assert _ready_fb().cause == angle.Cause.NONE


# every calibration an earlier firmware was driven on, the void trials' and r9a's v12 block: none is listed any more
OLD_CAL_IDS = (0xF272, 0x7D80, 0xDAA2, 0x1598, 0x6073, 0x7228, 0xEF73, 0x4DA6, 0xA07B, 0x5F86)


class TestRevision24:
  """Spec revision 2.4 on: reasons 12 CALL_GAP and 13 STATE_FAULT, and the one (BUILD, CAL_ID) pair DRIVE is allowed with."""

  def test_the_one_pair(self):
    # every car runs the current firmware (owner, 2026-12-11): one pair, on the standard path, with the plan lead
    assert angle.FIRMWARES == {(0x11, 0x13B7): "cal_target_r9b"}
    assert (angle.BUILD_ID, angle.CAL_ID) == (0x11, 0x13B7)
    assert angle.PLAN_LEAD_FIRMWARES == frozenset(angle.FIRMWARES)

  def test_pair_matches_the_panda(self):
    # mazda.h's pair is the same, one named constant each
    import re
    with open(os.path.join(os.path.dirname(angle.__file__), "../../safety/modes/mazda.h")) as f:
      src = f.read()
    assert {n: int(v, 16) for n, v in re.findall(r"#define (MAZDA_ANGLE_CAL_ID\w*)\s+0x([0-9A-F]{4})U", src)} == \
      {"MAZDA_ANGLE_CAL_ID": angle.CAL_ID}
    assert {n: int(v, 16) for n, v in re.findall(r"#define (MAZDA_ANGLE_BUILD\w*)\s+0x([0-9A-F]{2})U", src)} == \
      {"MAZDA_ANGLE_BUILD": angle.BUILD_ID}

  @pytest.mark.parametrize("build", [0x06, 0x0A, 0x0C, 0x0D, 0x0E, 0x0F, 0x10, 0x12, 0xFF])
  @pytest.mark.parametrize("cal_id", [angle.CAL_ID, 0xF272, 0x1598])
  def test_other_builds_refuse_drive(self, build, cal_id):
    # any other build, with any calibration: refused for good, named older or newer than this side (the alert says which
    # to update), no firmware and no delay
    fb = AngleFeedback()
    _feed(fb, [(angle.FB_SLOW_ADDR, slow(0, build=build, payload=[build, *cal_id.to_bytes(2, "big")])), (angle.FB_FAST_ADDR, fast(0))])
    for c in (1, 2, 3, 4):
      _feed(fb, [(angle.FB_FAST_ADDR, fast(c))])
    assert fb.permanent_fault and fb.firmware is None and not fb.ready and fb.steer_actuator_delay is None
    assert fb.cause == (angle.Cause.BUILD_OLD if build < angle.BUILD_ID else angle.Cause.BUILD_NEW)

  @pytest.mark.parametrize("cal_id", [*OLD_CAL_IDS, angle.CAL_ID ^ 1, angle.CAL_ID ^ 0x8000, 0x0000, 0xFFFF])
  def test_other_cal_ids_refuse_drive(self, cal_id):
    # the listed build with any other calibration, mid-run or at the run's start: refused for good, sticky
    fb = _ready_fb()
    _feed(fb, [(angle.FB_SLOW_ADDR, slow(3, payload=[angle.BUILD_ID, *cal_id.to_bytes(2, "big")])), (angle.FB_FAST_ADDR, fast(3))])
    assert not fb.ready and not fb.eps_ready and fb.permanent_fault and fb.cause == angle.Cause.CAL_UNKNOWN
    assert fb.steer_actuator_delay is None
    _feed(fb, [(angle.FB_SLOW_ADDR, slow(4)), (angle.FB_FAST_ADDR, fast(4))])
    assert not fb.ready and fb.permanent_fault
    fb = AngleFeedback()
    _feed(fb, [(angle.FB_SLOW_ADDR, slow(0, payload=[angle.BUILD_ID, *cal_id.to_bytes(2, "big")])), (angle.FB_FAST_ADDR, fast(0))])
    assert fb.permanent_fault and fb.cause == angle.Cause.CAL_UNKNOWN and fb.firmware is None

  def test_v3_is_refused_on_its_build(self):
    # v3 (0x10, revision 2.8) carries v4's calibration block: the CAL_ID matches, the build refuses it, for good, as the
    # EPS to update
    assert angle.CAL_ID == 0x13B7 and (0x10, angle.CAL_ID) not in angle.FIRMWARES
    fb = AngleFeedback()
    _feed(fb, [(angle.FB_SLOW_ADDR, slow(0, build=0x10)), (angle.FB_FAST_ADDR, fast(0))])
    for c in (1, 2, 3, 4):
      _feed(fb, [(angle.FB_FAST_ADDR, fast(c))])
    assert fb.permanent_fault and not fb.ready and fb.firmware is None and fb.cause == angle.Cause.BUILD_OLD

  def test_listed_pair_is_accepted(self):
    fb = _ready_fb()
    _feed(fb, [(angle.FB_SLOW_ADDR, slow(3)), (angle.FB_FAST_ADDR, fast(3))])
    assert fb.ready and not fb.permanent_fault and fb.cal_id == angle.CAL_ID and fb.firmware == (angle.BUILD_ID, angle.CAL_ID)

  def _engaged(self):
    r = Run()
    for _ in range(angle.STANDBY_HOLD_FRAMES + 1):
      r.step()
    assert r.s.drive
    for _ in range(3):
      assert r.step(reason=Reason.STEERING)[0] == angle.MODE_DRIVE
    return r

  def test_call_gap_ends_drive_and_rearms(self):
    # reason 12 comes on a restart frame (counter 0, IDENT, ARMED 0; revision 2.5 always disarms on it): STANDBY at
    # once, named, then the run restarts and DRIVE needs the STANDBY hold again
    r = self._engaged()
    r.fb.add_frame(angle.FB_SLOW_ADDR, slow(0))
    assert r.restart(reason=Reason.CALL_GAP, armed=False) == (angle.MODE_STANDBY, 0)
    assert r.s.cause == angle.Cause.CALL_GAP and r.fb.cause == angle.Cause.CALL_GAP and r.fb.call_gaps == 1
    assert not r.fb.ready and not r.fb.permanent_fault
    r.ctr = 0   # the run's second counter-0 frame
    modes = [r.step(reason=Reason.NO_REQUEST)[0] for _ in range(angle.STANDBY_HOLD_FRAMES + 3)]
    first = modes.index(angle.MODE_DRIVE)
    assert first >= angle.STANDBY_HOLD_FRAMES and r.fb.cause == angle.Cause.NONE

  def test_state_fault_ends_drive_and_rearms(self):
    # reason 13 comes with the ordinary counter and ARMED 0; the next call restarts the run (counter 0) with the
    # reference re-latched (REF_LATCHED 0 until it is)
    r = self._engaged()
    assert r.step(reason=Reason.STATE_FAULT, armed=False)[0] == angle.MODE_STANDBY
    assert r.s.cause == angle.Cause.STATE_FAULT and r.fb.state_faults == 1 and not r.fb.permanent_fault
    r.fb.add_frame(angle.FB_SLOW_ADDR, slow(0))
    r.restart(reason=Reason.MODE_SWITCH_PENDING, armed=False, ref_latched=False)
    r.ctr = 0
    for _ in range(2):
      assert r.step(reason=Reason.MODE_SWITCH_PENDING, armed=False, ref_latched=False)[0] == angle.MODE_STANDBY
    assert r.fb.cause == angle.Cause.ANGLE_INVALID
    modes = [r.step(reason=Reason.NO_REQUEST)[0] for _ in range(angle.STANDBY_HOLD_FRAMES + 1)]
    assert modes[-1] == angle.MODE_DRIVE and modes.index(angle.MODE_DRIVE) >= angle.STANDBY_HOLD_FRAMES

  def test_slew_fault_is_a_latched_eps_fault(self):
    # revision 2.6.4: reason 14 SLEW (the EPS's slew monitor refused a value and wrote 0) comes as the other latched
    # faults do, FAULT 1 and ARMED 0 on the ordinary counter: STANDBY at once, an EPS fault, not a permanent one; once
    # the EPS clears it on a good STANDBY, DRIVE again through the usual hold
    assert Reason.SLEW == 14 and Reason.SLEW not in angle.DRIVE_REASONS
    r = self._engaged()
    assert r.step(reason=Reason.SLEW, fault=True, armed=False)[0] == angle.MODE_STANDBY
    assert r.s.cause == r.fb.cause == angle.Cause.EPS_FAULT and not r.fb.permanent_fault and not r.fb.eps_ready
    for _ in range(5):
      assert r.step(reason=Reason.SLEW, fault=True, armed=False)[0] == angle.MODE_STANDBY
    # (after the EPS_FAULT_HOLD_S every latched fault gets)
    hold = round(angle.EPS_FAULT_HOLD_S / DT_CTRL)
    modes = [r.step(reason=Reason.NO_REQUEST)[0] for _ in range(hold + angle.STANDBY_HOLD_FRAMES + 5)]
    assert modes[-1] == angle.MODE_DRIVE and modes.index(angle.MODE_DRIVE) >= hold - 6
    assert r.fb.cause == angle.Cause.NONE and not r.fb.permanent_fault

  @pytest.mark.parametrize("reason", [Reason.CALL_GAP, Reason.STATE_FAULT])
  def test_event_reasons_never_keep_drive(self, reason):
    assert reason not in angle.DRIVE_REASONS
    r = self._engaged()
    # even with the flags right and the counter continuing (not a frame the spec sends), and inside the engage grace,
    # the reason alone ends DRIVE at once. For reason 12 that frame also breaks the revision 2.5 rule: refused for good
    assert r.s.drive_frames < angle.ENGAGE_GRACE_FRAMES
    assert r.step(reason=reason)[0] == angle.MODE_STANDBY
    assert r.s.cause == {Reason.CALL_GAP: angle.Cause.PROTOCOL, Reason.STATE_FAULT: angle.Cause.STATE_FAULT}[reason]
    assert r.fb.permanent_fault == (reason == Reason.CALL_GAP)

  @pytest.mark.parametrize("ctr,armed", [(0, True), (5, False), (5, True), (15, False)])
  def test_gap_frame_breaking_the_rule_is_sticky(self, ctr, armed):
    # revision 2.5 (car-port finding 1 and 2): every reason-12 frame has counter 0 and ARMED 0. One that does not is not
    # the 2.5 EPS: refused for good, like a wrong build, whatever comes after it
    r = self._engaged()
    r.fb.add_frame(angle.FB_SLOW_ADDR, slow(ctr, Page.IDENT if ctr == 0 else Page.LOOP))
    r.ctr = ctr
    assert r.step(reason=Reason.CALL_GAP, armed=armed)[0] == angle.MODE_STANDBY
    assert r.fb.protocol_bad and r.fb.permanent_fault and r.fb.cause == angle.Cause.PROTOCOL
    r.restart(reason=Reason.NO_REQUEST)
    modes = [r.step(reason=Reason.NO_REQUEST)[0] for _ in range(4 * angle.STANDBY_HOLD_FRAMES)]
    assert angle.MODE_DRIVE not in modes and r.fb.cause == angle.Cause.PROTOCOL

  @pytest.mark.parametrize("zeros", [1, 2, 3, 101])
  def test_any_number_of_restart_frames(self, zeros):
    # revision 2.5: a run starts with one or more counter-0 frames (rev24 stress: 101 in a row, each reason 12); none is
    # fresh, the counter-1 frame after the last is the first that can be, and the number is never counted
    r = self._engaged()
    r.fb.add_frame(angle.FB_SLOW_ADDR, slow(0))
    runs = r.fb.restarts
    for _ in range(zeros):
      r.ctr = 0
      assert r.step(reason=Reason.CALL_GAP, armed=False)[0] == angle.MODE_STANDBY
      assert not r.fb.fresh and not r.fb.permanent_fault
    assert r.fb.call_gaps == zeros and r.fb.restarts == runs + 1
    r.step(reason=Reason.NO_REQUEST)
    assert r.fb.fresh and r.fb.counter == 1 and not r.fb.permanent_fault
    modes = [r.step(reason=Reason.NO_REQUEST)[0] for _ in range(angle.STANDBY_HOLD_FRAMES + 1)]
    assert modes[-1] == angle.MODE_DRIVE

  def test_event_cause_ages_out(self):
    r = self._engaged()
    r.fb.add_frame(angle.FB_SLOW_ADDR, slow(0))
    r.restart(reason=Reason.CALL_GAP, armed=False)
    assert r.fb.cause == angle.Cause.CALL_GAP
    for _ in range(round(angle.FB_HOST_MAX_AGE_S / 0.01) + 1):
      r.step(fresh=False)
    assert r.fb.cause == angle.Cause.NO_TELEMETRY

  def test_silence_without_restart_needs_standby(self):
    # revision 2.4's blind case (alias50 episode B): after 212 ms of silence the run goes on with the next counter,
    # ARMED, as if nothing happened. The host age limit ends DRIVE during the silence, and the sender then needs
    # STANDBY_HOLD_FRAMES of STANDBY taken before any DRIVE: the EPS gets a fresh STANDBY first
    r = self._engaged()
    for _ in range(21):
      r.step(reason=Reason.STEERING, fresh=False)
    assert not r.s.drive
    modes = [r.step(reason=Reason.NO_REQUEST)[0] for _ in range(4 * angle.STANDBY_HOLD_FRAMES)]
    assert angle.MODE_DRIVE in modes and modes.index(angle.MODE_DRIVE) >= angle.STANDBY_HOLD_FRAMES


class TestFirmwareDelay:
  """The steering delay openpilot is told: STEER_ACTUATOR_DELAY (the EPS loop and the plan lead) once the IDENT page names
  the listed pair, LOOP_DELAY with the plan lead off; CarParams carry STEER_ACTUATOR_DELAY from the start."""

  def test_values(self):
    # the loop's 0.25 s (r8q's tracking words) and the lead: told 0.40 s, 0.60 with lagd's 0.2 (the high-speed band, off
    # by default, is sunnypilot's livedelay/firmware_lag.py)
    assert angle.LOOP_DELAY == 0.25 and angle.PLAN_LEAD_S == 0.15
    assert angle.STEER_ACTUATOR_DELAY == pytest.approx(0.40)
    assert _get_params([ANGLE_FW]).steerActuatorDelay == pytest.approx(angle.STEER_ACTUATOR_DELAY)

  def test_plan_lead_switch(self):
    # the A/B switch (CP_SP ANGLE_NO_PLAN_LEAD): off, openpilot is told the loop delay alone, as before 2026-12-10
    for lead in (True, False):
      fb = _ready_fb()
      fb.plan_lead = lead
      _feed(fb, [(angle.FB_SLOW_ADDR, slow(3)), (angle.FB_FAST_ADDR, fast(3))])
      assert fb.steer_actuator_delay == pytest.approx(angle.STEER_ACTUATOR_DELAY if lead else angle.LOOP_DELAY)

  def test_unknown_until_ident(self):
    fb = AngleFeedback()
    assert fb.steer_actuator_delay is None and fb.firmware is None
    for c in range(3):
      _feed(fb, [(angle.FB_FAST_ADDR, fast(c))])
    assert fb.steer_actuator_delay is None
    _feed(fb, [(angle.FB_SLOW_ADDR, slow(3, Page.LOOP)), (angle.FB_FAST_ADDR, fast(3))])
    assert fb.steer_actuator_delay is None

  def test_reported_firmware(self):
    fb = _ready_fb()
    _feed(fb, [(angle.FB_SLOW_ADDR, slow(3)), (angle.FB_FAST_ADDR, fast(3))])
    assert fb.ready and fb.firmware == (angle.BUILD_ID, angle.CAL_ID) and fb.steer_actuator_delay == pytest.approx(0.40)

  def test_refused_firmware_has_no_delay(self):
    # an unknown CAL_ID or BUILD, or the EPS refusing its own block: never DRIVE, and no number either
    fb = _ready_fb()
    _feed(fb, [(angle.FB_SLOW_ADDR, slow(3)), (angle.FB_FAST_ADDR, fast(3))])
    assert fb.steer_actuator_delay == pytest.approx(0.40)
    _feed(fb, [(angle.FB_SLOW_ADDR, slow(4, payload=[angle.BUILD_ID, *(0xA07B).to_bytes(2, "big")])), (angle.FB_FAST_ADDR, fast(4))])
    assert fb.permanent_fault and fb.steer_actuator_delay is None
    fb = _ready_fb()
    _feed(fb, [(angle.FB_SLOW_ADDR, slow(3)), (angle.FB_FAST_ADDR, fast(3, Reason.CAL_INVALID))])
    assert fb.permanent_fault and fb.steer_actuator_delay is None
    fb = AngleFeedback()
    _feed(fb, [(angle.FB_SLOW_ADDR, slow(0, build=0x12)), (angle.FB_FAST_ADDR, fast(0))])
    assert fb.steer_actuator_delay is None and fb.firmware is None

  def test_logged_once_per_firmware(self, monkeypatch):
    logs = []
    monkeypatch.setattr(angle.carlog, "info", logs.append)
    monkeypatch.setattr(angle.carlog, "warning", logs.append)
    fb = _ready_fb()
    for c in (3, 4, 5):
      _feed(fb, [(angle.FB_SLOW_ADDR, slow(c)), (angle.FB_FAST_ADDR, fast(c))])
    ev = [x for x in logs if isinstance(x, dict) and x.get("event") == "mazdaAngleEpsFirmware"]
    # one IDENT page after another with the same pair: logged once
    assert [(x["build"], x["cal_id"], x["cal"], x["loop_delay"]) for x in ev] == [(0x11, 0x13B7, "cal_target_r9b", 0.25)]
    assert ev[0]["steer_actuator_delay"] == pytest.approx(0.40) and ev[0]["plan_lead"] is True
    assert all(x["car_params_delay"] == angle.STEER_ACTUATOR_DELAY for x in ev)


class TestThinFeedback:
  """The EPS checks itself. Ready as soon as the stream is, no reference check, no
  monitors; a latched EPS fault and a telemetry timeout are faults at once (the stack tests, TestThinPath, end to end)."""

  def test_ready_with_no_reference_check(self):
    fb = AngleFeedback()
    _feed(fb, [(angle.FB_SLOW_ADDR, slow(0, build=angle.BUILD_ID)), (angle.FB_FAST_ADDR, fast(0))])
    for c in (1, 2, 3, 4, 5, 6, 7, 8):
      _feed(fb, [(angle.FB_FAST_ADDR, fast(c))])
    assert fb.ready and fb.cause == angle.Cause.NONE
    assert fb.steer_actuator_delay == pytest.approx(angle.LOOP_DELAY + angle.PLAN_LEAD_S)

  @pytest.mark.parametrize("reason", [Reason.TRACK_FAULT, Reason.JUMP, Reason.SLEW])
  def test_a_latched_fault_holds(self, reason):
    fb = _ready_fb(build=angle.BUILD_ID)
    _feed(fb, [(angle.FB_FAST_ADDR, fast(3, reason, fault=True, armed=False))])
    assert fb.monitor_blocked and fb.monitor_cause == angle.Cause.EPS_FAULT and not fb.steerable and not fb.permanent_fault
    # the EPS took STANDBY and re-armed: DRIVE waits out EPS_FAULT_HOLD_S, then it is available
    t = fb._test_t
    c = 4
    while (fb._test_t - t) * 1e-9 < angle.EPS_FAULT_HOLD_S:
      _feed(fb, [(angle.FB_FAST_ADDR, fast(c))])
      c = angle.next_counter(c)
      assert fb.monitor_blocked or (fb._test_t - t) * 1e-9 >= angle.EPS_FAULT_HOLD_S - 0.02
    _feed(fb, [(angle.FB_FAST_ADDR, fast(c))])
    assert fb.ready and not fb.monitor_blocked

  def test_reason_15_alone_is_the_latched_fault(self):
    # TRACK_FAULT is latched by contract; a frame carrying reason 15 without the FAULT bit is held all the same
    fb = _ready_fb(build=angle.BUILD_ID)
    _feed(fb, [(angle.FB_FAST_ADDR, fast(3, Reason.TRACK_FAULT, armed=True))])
    assert fb.fault_ns is not None and fb.monitor_cause == angle.Cause.EPS_FAULT and not fb.steerable

  def test_literal_times(self):
    # the times this path's behaviour is stated in (the stack tests, TestThinPath, check them end to end)
    assert (angle.EPS_FAULT_HOLD_S, angle.ENGAGE_ACCEPT_S, angle.SPEED_PAGE_TIMEOUT_S, angle.FB_HOST_MAX_AGE_S) == (1.0, 1.0, 1.0, 0.1)
    assert (angle.ENGAGE_ACCEPT_HANDS_S, angle.TRACK_FAULT_STANDBY_S) == (3.0, 0.3)

  @pytest.mark.parametrize("expected", [True, False])
  def test_a_track_fault_that_survives_standby_is_permanent(self, expected):
    # the build's second TRACK_FAULT of a power cycle: FAULT, ARMED 0 and REASON 15 stay through the STANDBY that follows.
    # TRACK_FAULT_STANDBY_S of it on fresh frames while the stream is expected (STANDBY reaching the EPS): steerFaultPermanent,
    # never ready again, not even after a new run. With the stream not expected the STANDBY never reached it: nothing
    r = Run(build=angle.BUILD_ID)
    r.fb.set_stream_expected(expected)
    n = round(angle.TRACK_FAULT_STANDBY_S / 0.01)
    for k in range(n + 2):
      assert r.step(lat_active=False, reason=Reason.TRACK_FAULT, fault=True, armed=False)[0] == angle.MODE_STANDBY
      assert r.fb.permanent_fault == (expected and k >= n)
    if expected:
      assert r.fb.cause == angle.Cause.EPS_FAULT and r.fb.steer_actuator_delay is None
      r.restart(reason=Reason.NO_REQUEST)
      for _ in range(50):
        assert r.step(desired=2.)[0] == angle.MODE_STANDBY
      assert r.fb.permanent_fault and not r.fb.ready

  def test_a_first_track_fault_cleared_by_standby_is_not_permanent(self):
    # the first trip: REASON 15 until the STANDBY is taken, a few frames, then NO_REQUEST and ARMED; just short of
    # TRACK_FAULT_STANDBY_S is still not permanent, and a later trip starts the count over
    r = Run(build=angle.BUILD_ID)
    r.fb.set_stream_expected(True)
    n = round(angle.TRACK_FAULT_STANDBY_S / 0.01)
    for _ in range(2):
      for _ in range(n - 1):
        r.step(lat_active=False, reason=Reason.TRACK_FAULT, fault=True, armed=False)
      r.step(lat_active=False, reason=Reason.NO_REQUEST)
      assert not r.fb.permanent_fault and not r.fb.track_fault_stuck

  def test_a_lost_speed_page_is_a_timeout_after_ten_periods(self):
    # the last SPEED page stands (DRIVE goes on) until SPEED_PAGE_TIMEOUT_S, then the message timeout: no window in which
    # DRIVE is refused with nothing shown. Bounded: a timeout that never comes fails here, it does not hang
    fb = _ready_fb(build=angle.BUILD_ID)
    fb.set_stream_expected(True)
    fb._test_no_speed = True
    t0 = fb.speed_ns
    c = 3
    for _ in range(200):
      _feed(fb, [(angle.FB_FAST_ADDR, fast(c))])
      c = angle.next_counter(c)
      if fb.timed_out:
        break
      assert fb.steerable and fb.speed_known and not fb.monitor_blocked
    else:
      raise AssertionError("no timeout in 2 s")
    assert (fb.now_ns - t0) * 1e-9 == pytest.approx(1.0, abs=0.02) and fb.monitor_cause == angle.Cause.NO_TELEMETRY
    assert not fb.steerable

  def test_a_timeout_counts_only_while_the_stream_is_expected(self):
    # a closing frame lost at a stop (the last 0x6B2 ARMED, the stock gate closed): no fault however long; once the gate
    # opens again with openpilot's frames reaching the EPS, the stream gets FB_HOST_MAX_AGE_S from then (1.0 s, literal)
    fb = _ready_fb(build=angle.BUILD_ID)
    fb.set_stream_expected(False)
    for _ in range(3000):
      _feed(fb, [])
      assert not fb.timed_out and not fb.monitor_blocked
    fb.set_stream_expected(True)
    t = fb.now_ns
    for _ in range(9):
      _feed(fb, [])
      fb.set_stream_expected(True)
      assert not fb.monitor_blocked
    for _ in range(3):
      _feed(fb, [])
    assert fb.monitor_cause == angle.Cause.NO_TELEMETRY and (fb.now_ns - t) * 1e-9 <= 0.13
    # a run's frames again: not timed out
    _feed(fb, [(angle.FB_FAST_ADDR, fast(0))])
    assert not fb.timed_out

  def test_a_closing_frame_ends_the_stream_while_expected(self):
    # a call gap or a stock period while openpilot owns the EPS and the gate is open: the run's closing frame (ARMED 0),
    # then silence until the next run. Not a timeout, however long
    fb = _ready_fb(build=angle.BUILD_ID)
    fb.set_stream_expected(True)
    _feed(fb, [(angle.FB_FAST_ADDR, fast(3, Reason.STOCK_INHIBIT, armed=False))])
    for _ in range(300):
      _feed(fb, [])
      assert not fb.timed_out and not fb.monitor_blocked

  @pytest.mark.parametrize("reason", [Reason.ANGLE_INVALID, Reason.STEERING, Reason.AUTHORITY_ZERO])
  def test_engage_only_on_no_request(self, reason):
    # STANDBY held, then a frame with any reason but NO_REQUEST (the EPS ready, ARMED and REF_LATCHED): no DRIVE on it
    r = Run(build=angle.BUILD_ID)
    for _ in range(angle.STANDBY_HOLD_FRAMES):
      assert r.step(desired=2.)[0] == angle.MODE_STANDBY
    assert r.fb.ready and r.step(desired=2., reason=reason)[0] == angle.MODE_STANDBY
    assert r.step(desired=2., reason=Reason.NO_REQUEST)[0] == angle.MODE_STANDBY   # the hold starts over
    for _ in range(angle.STANDBY_HOLD_FRAMES):
      mode = r.step(desired=2.)[0]
    assert mode == angle.MODE_DRIVE

  def test_the_accept_fault_holds_until_a_new_run(self):
    fb = _ready_fb(build=angle.BUILD_ID)
    fb.accept_used = fb.accept_latched = True
    c = 3
    for _ in range(300):   # 3 s: no hold that runs out
      _feed(fb, [(angle.FB_FAST_ADDR, fast(c))])
      c = angle.next_counter(c)
      assert fb.monitor_cause == angle.Cause.NOT_RUNNING and not fb.steerable
    _feed(fb, [(angle.FB_SLOW_ADDR, slow(0, build=angle.BUILD_ID)), (angle.FB_FAST_ADDR, fast(0))])
    assert not fb.accept_latched and not fb.accept_used and fb.monitor_cause is None

  def test_reason_7_is_not_a_fault(self):
    fb = _ready_fb(build=angle.BUILD_ID)
    _feed(fb, [(angle.FB_FAST_ADDR, fast(3, Reason.AUTHORITY_ZERO))])
    assert fb.steerable and not fb.monitor_blocked and fb.fault_ns is None

class TestBuildCause:
  """Rev 2.4 item 7e: an older and a newer EPS build name different causes (which side needs updating)."""

  @pytest.mark.parametrize("build,cause", [(angle.BUILD_ID - 1, angle.Cause.BUILD_OLD), (0x01, angle.Cause.BUILD_OLD),
                                           (angle.BUILD_ID + 1, angle.Cause.BUILD_NEW), (0xFF, angle.Cause.BUILD_NEW)])
  def test_build_cause(self, build, cause):
    fb = AngleFeedback()
    fb.add_frame(angle.FB_SLOW_ADDR, slow(0, build=build))
    assert fb.cause == cause and fb.permanent_fault and not fb.ready
    # a later good IDENT does not take it back (sticky, as build_bad)
    fb.add_frame(angle.FB_SLOW_ADDR, slow(0))
    assert fb.cause == cause

  def test_no_ident_and_bad_layout_stay_build(self):
    assert AngleFeedback().cause == angle.Cause.BUILD
    fb = AngleFeedback()
    fb.add_frame(angle.FB_SLOW_ADDR, slow(0, layout=angle.LAYOUT_VERSION + 1, build=angle.BUILD_ID + 1))
    assert fb.cause == angle.Cause.BUILD

  def test_listed_build_is_accepted(self):
    # a run whose every IDENT page shows the build is ready, with no build cause
    fb = _ready_fb()
    assert not fb.build_bad and fb.build_ok and fb.bad_build is None and fb.cause == angle.Cause.NONE
    _feed(fb, [(angle.FB_SLOW_ADDR, slow(3)), (angle.FB_FAST_ADDR, fast(3))])
    assert fb.ready and not fb.permanent_fault and fb.slow["build"] == angle.BUILD_ID


class TestHandsOn:
  """The sustained hand on the wheel (carstate's stock-gate alert timers, a run-start refusal's wait)."""

  def test_hysteresis(self):
    assert (angle.HANDS_ON, angle.HANDS_OFF, angle.HANDS_ON_S, angle.HANDS_OFF_S) == (15., 10., 0.5, 0.2)
    h = angle.HandsOn()
    seq = [0.] * 10 + [25.] * 60 + [-12.] * 40 + [5.] * 30
    on = [h.update(x) for x in seq]
    assert on.index(True) == 10 + 49 and on[10 + 60 + 39]       # 0.5 s over 15; 12 counts keeps it
    assert on.index(False, 60) == 110 + 19                       # under 10 for 0.2 s
    h = angle.HandsOn()
    assert not any(h.update(16. if i % 95 < 49 else 0.) for i in range(1000))
    assert not any(h.update(15.) for i in range(200))
