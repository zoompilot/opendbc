"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The angle EPS (wire protocol M1), car side: the frame builder against the spec's golden frames, the
telemetry decode against the spec's own decode, detection, the feedback interlock and the sender.

golden_m1/ holds verbatim copies of zoompilot-research eps_angle/spec/tests/golden/frames_m1.json and
logged_243.json (SHA256 below), and telemetry_m1.json (layout 2): the 0x6B2 / 0x6B3 streams of the spec's
tick vectors and the spec's own decode of every frame. All three come from gen_golden_m1.py; never edit
them by hand.
"""
import hashlib
import json
import math
import os

import pytest

from opendbc.can import CANPacker, CANParser
from opendbc.car import structs
from opendbc.car.lateral import get_max_angle_delta_vm
from opendbc.car.mazda import angle, mazdacan
from opendbc.car.mazda.angle import AngleFeedback, AngleSender, Page, Reason
from opendbc.car.mazda.tests import gen_golden_m1
from opendbc.car.mazda.interface import CarInterface
from opendbc.car.mazda.tests.panda_angle_limits import panda_angle_limits
from opendbc.car.mazda.values import ANGLE_EPS_FW, CAR, FW_QUERY_CONFIG, STEER_TO_ZERO_EPS_FW, MazdaFlags, MazdaSafetyFlags

GOLDEN = os.path.join(os.path.dirname(os.path.abspath(__file__)), "golden_m1")
SOURCE_SHA256 = {
  "frames_m1.json": "a01ab9c38614bf2f3f90799e74e538df50bd8892825bdbb5a5858f7177bdd36a",
  "logged_243.json": "3c167c7845678900511dc65e0cb4ec405e1e20621c6f54af2c01aa542daddbd6",
}
ANGLE_FW = b'KSD5+3210X+C+00' + b'\x00' * 9
STOCK_FW = b'KSD5-3210X-C-00' + b'\x00' * 9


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


def slow(counter=0, page=Page.IDENT, build=angle.BUILD_ID, layout=angle.LAYOUT_VERSION, payload=None):
  """A layout 2 0x6B3. payload: bytes 4-6, default the IDENT page's BUILD and a CAL_ID (zeros on other pages)."""
  if payload is None:
    payload = [build, 0x15, 0x0D] if page == Page.IDENT else [0, 0, 0]
  return _fb_frame(angle.FB_SLOW_ADDR, [(layout << 4) | (counter & 0xF), (page << 5) & 0xFF, 0, 0, *payload])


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


# ---- telemetry ----
def _telemetry():
  _, data = _load("telemetry_m1.json")
  keys = {int(a): k for a, k in data["spec_keys"].items()}
  frames = [(row[0], bytes.fromhex(row[1]), dict(zip(keys[row[0]], row[2:], strict=True))) for row in data["frames"]]
  return data, frames


SPEC = os.environ.get("ZOOMPILOT_EPS_ANGLE_SPEC", gen_golden_m1.DEFAULT_SPEC)


class TestTelemetry:
  def test_golden_is_layout_2(self):
    data, frames = _telemetry()
    assert (data["layout"], data["build"]) == (angle.LAYOUT_VERSION, angle.BUILD_ID)
    assert len(frames) > 1000
    assert len(data["streams"]) == len(data["sources_sha256"]) >= 14

  @pytest.mark.skipif(not os.path.isfile(os.path.join(SPEC, "angle_ref_mazda.py")), reason="the eps_angle spec is not beside this repo")
  def test_golden_is_current(self):
    # golden_m1/ is exactly what gen_golden_m1.py makes from the spec today
    for name, data in gen_golden_m1.build(SPEC).items():
      raw, _ = _load(name)
      assert raw == data, f"{name} is stale: run gen_golden_m1.py"

  def test_decode_matches_spec(self):
    _, frames = _telemetry()
    seen_reasons, seen_pages = set(), set()
    for addr, d, e in frames:
      assert (angle.fb_checksum(addr, d) == d[7]) == bool(e["chk_ok"])
      if addr == angle.FB_FAST_ADDR:
        o = angle.decode_fast(d)
        assert o["theta_deg"] == e["theta16"] / 16.
        assert o["ref_deg"] == pytest.approx(e["ref_01deg"] / 10.)
        assert o["rate_deg_s"] == pytest.approx(e["rate_4w"] * 0.498)
        assert (o["running"], o["ref_latched"], o["armed"], o["fault"]) == (bool(e["running"]), bool(e["ref_latched"]), bool(e["armed"]),
                                                                           bool(e["fault"]))
        assert (o["reason"], o["counter"]) == (e["reason"], e["ctr"])
        seen_reasons.add(o["reason"])
      else:
        o = angle.decode_slow(d)
        assert (o["layout"], o["counter"], o["page"], o["slot"]) == (e["layout"], e["ctr"], e["page"], e["slot"])
        for k in ("tgt_clamp", "shaper_clamp", "stock_clip", "rl_active", "d_sat"):
          assert o[k] == bool(e[k]), k
        page = {Page.IDENT: (("build", "build"), ("cal_id", "cal_id")),
                Page.LAW: (("authority", "auth"), ("law_latched", "law_latched"), ("law_gain", "gl"), ("driver", "driver_counts")),
                Page.LOOP: (("i_term", "i_units"), ("d_pre", "d_pre")),
                Page.MOTOR: (("motor", "motor_cmd"),),
                Page.TBAR: (("tbar", "tbar"),)}[o["page"]]
        for mine, theirs in page:
          assert o[mine] == e[theirs], (o["page"], mine)
        seen_pages.add(o["page"])
        assert angle.slow_frame_ok(o)
    # the vectors cover the reasons the controller acts on, and every page
    assert {Reason.STEERING, Reason.NO_REQUEST, Reason.AUTHORITY_ZERO} <= seen_reasons
    assert seen_pages == set(Page)

  def test_dbc_matches_decode(self):
    _, frames = _telemetry()
    parser = CANParser("mazda_2017", [("EPS_ANGLE_FB", 0), ("EPS_ANGLE_STATUS", 0)], 0)
    for addr, d, _ in frames:
      parser.update([(0, [(addr, d, 0)])])
      if addr == angle.FB_FAST_ADDR:
        o, v = angle.decode_fast(d), parser.vl["EPS_ANGLE_FB"]
        assert v["THETA"] == o["theta_deg"]
        assert v["REF"] == pytest.approx(o["ref_deg"])
        assert v["RATE"] == pytest.approx(o["rate_deg_s"])
        assert (v["RUNNING"], v["REF_LATCHED"], v["ARMED"], v["FAULT"]) == (o["running"], o["ref_latched"], o["armed"], o["fault"])
        assert (v["REASON"], v["COUNTER"], v["CHECKSUM"]) == (o["reason"], o["counter"], d[7])
      else:
        o, v = angle.decode_slow(d), parser.vl["EPS_ANGLE_STATUS"]
        assert (v["LAYOUT"], v["COUNTER"], v["PAGE"], v["SLOT"], v["CHECKSUM"]) == (o["layout"], o["counter"], o["page"], o["slot"], d[7])
        assert (v["TGT_CLAMP"], v["SHAPER_CLAMP"], v["STOCK_CLIP"], v["RL_ACTIVE"], v["D_SAT"]) == \
               (o["tgt_clamp"], o["shaper_clamp"], o["stock_clip"], o["rl_active"], o["d_sat"])
        # the parser decodes every multiplexed signal of every frame: only the frame's own page means anything
        page = {Page.IDENT: {"BUILD": "build", "CAL_ID": "cal_id"},
                Page.LAW: {"AUTH": "authority", "LAW_LATCHED": "law_latched", "LAW_GL": "law_gain", "DRIVER": "driver"},
                Page.LOOP: {"I_TERM": "i_term", "D_PRE": "d_pre"},
                Page.MOTOR: {"MOTOR": "motor"},
                Page.TBAR: {"TBAR": "tbar"}}[o["page"]]
        for sig, key in page.items():
          assert v[sig] == o[key], (o["page"], sig)

  def test_streams_follow_the_contract(self):
    # what the receiver relies on, in every spec stream: both counters equal, 0 only at the start of a run
    # (the first frame, and the first after a tick without telemetry beyond the 3-tick period), then
    # next(); every run starts with an IDENT page; reason STEERING implies ARMED
    data, _ = _telemetry()
    restarts = 0
    for name, stream in data["streams"].items():
      prev_tick, prev_ctr = None, None
      for tick, fh, sh in stream:
        f, sl = angle.decode_fast(bytes.fromhex(fh)), angle.decode_slow(bytes.fromhex(sh))
        assert f["counter"] == sl["counter"], (name, tick)
        new_run = prev_tick is None or tick - prev_tick != 3
        if f["counter"] == angle.CTR_RESTART:
          restarts += 1
          assert sl["page"] == Page.IDENT and sl["build"] == angle.BUILD_ID, (name, tick)
        else:
          assert not new_run and f["counter"] == angle.next_counter(prev_ctr), (name, tick)
        if f["reason"] == Reason.STEERING:
          assert f["armed"], (name, tick)
        prev_tick, prev_ctr = tick, f["counter"]
    # every stream starts a run, and the gap / stock-period scenarios start more
    assert restarts > len(data["streams"])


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

  def test_stock_eps_unchanged(self):
    CP = _get_params([STOCK_FW])
    assert not CP.flags & MazdaFlags.ANGLE_EPS
    assert CP.steerControlType == structs.CarParams.SteerControlType.torque
    assert not CP.safetyConfigs[0].safetyParam & MazdaSafetyFlags.ANGLE
    assert not CP.dashcamOnly

  @pytest.mark.parametrize("car", [CAR.MAZDA_CX9_2021, CAR.MAZDA_CX5, CAR.MAZDA_3])
  def test_angle_eps_elsewhere_is_dashcam(self, car):
    CP = _get_params([ANGLE_FW], car)
    assert CP.dashcamOnly
    assert not CP.flags & MazdaFlags.ANGLE_EPS
    assert not CP.safetyConfigs[0].safetyParam & MazdaSafetyFlags.ANGLE

  def test_unknown_modified_image_is_dashcam(self):
    for fw in (b'KSD5+3210X+Z+00' + b'\x00' * 9, b'KBST+3210X+A+00' + b'\x00' * 9):
      CP = _get_params([fw])
      assert CP.dashcamOnly
      assert not CP.flags & MazdaFlags.ANGLE_EPS
      assert not CP.safetyConfigs[0].safetyParam & MazdaSafetyFlags.ANGLE

  def test_angle_platforms_are_the_panda_row(self):
    # the panda's row is one vehicle model: the CX-5 2022's
    assert angle.ANGLE_PLATFORMS == (CAR.MAZDA_CX5_2022,)
    assert ANGLE_EPS_FW <= STEER_TO_ZERO_EPS_FW
    CP = angle.get_safety_CP()
    from opendbc.car.vehicle_model import VehicleModel, calc_slip_factor
    assert calc_slip_factor(VehicleModel(CP)) == pytest.approx(angle.PANDA_SLIP_FACTOR, rel=1e-6)
    assert CP.steerRatio == pytest.approx(angle.PANDA_STEER_RATIO)
    assert CP.wheelbase == pytest.approx(angle.PANDA_WHEELBASE)


# ---- feedback interlock ----
def _feed(fb, frames, sas=0.):
  for addr, d in frames:
    fb.add_frame(addr, d)
  fb.update(sas)


def _ready_fb(reason=Reason.NO_REQUEST):
  """A run from its start: IDENT and counter 0, then counters 1 and 2."""
  fb = AngleFeedback()
  _feed(fb, [(angle.FB_SLOW_ADDR, slow(0)), (angle.FB_FAST_ADDR, fast(0, reason))])
  for c in (1, 2):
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
    assert not fb.ready
    _feed(fb, [(angle.FB_FAST_ADDR, fast(1))])
    assert fb.ready

  def test_restart_drops_freshness(self):
    fb = _ready_fb()
    _feed(fb, [(angle.FB_FAST_ADDR, fast(0))])
    assert not fb.ready and fb.restarted
    _feed(fb, [(angle.FB_FAST_ADDR, fast(1))])
    assert fb.ready and not fb.restarted
    # a restart followed by a jump: still nothing
    fb = _ready_fb()
    _feed(fb, [(angle.FB_FAST_ADDR, fast(0))])
    _feed(fb, [(angle.FB_FAST_ADDR, fast(2))])
    assert not fb.ready

  def test_restarted_is_seen_even_when_fresh_again(self):
    # counter 0 and 1 in one carState frame: fresh again at the end of it, but the restart is reported
    fb = _ready_fb()
    _feed(fb, [(angle.FB_FAST_ADDR, fast(0)), (angle.FB_FAST_ADDR, fast(1))])
    assert fb.ready and fb.restarted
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
    for jump in (4, 5, 9, 15):  # 2 -> jump: a missed frame or more
      fb = _ready_fb()
      _feed(fb, [(angle.FB_FAST_ADDR, fast(jump))])
      assert not fb.ready, jump
      _feed(fb, [(angle.FB_FAST_ADDR, fast(angle.next_counter(jump)))])
      assert not fb.ready, jump
      _feed(fb, [(angle.FB_FAST_ADDR, fast(angle.next_counter(angle.next_counter(jump))))])
      assert fb.ready, jump

  def test_counter_must_move(self):
    fb = _ready_fb()
    _feed(fb, [(angle.FB_FAST_ADDR, fast(2))])  # repeated counter: at once
    assert not fb.ready
    _feed(fb, [(angle.FB_FAST_ADDR, fast(3))])
    assert not fb.ready
    _feed(fb, [(angle.FB_FAST_ADDR, fast(4))])
    assert fb.ready

  def test_stale(self):
    fb = _ready_fb()
    for _ in range(angle.FB_SEND_FRAMES):
      _feed(fb, [])
    assert fb.ready
    _feed(fb, [])
    assert not fb.ready

  def test_fresh_window_inside_the_pandas(self):
    # a 0x6B2 that arrived FB_SEND_FRAMES carState frames ago is under (FB_SEND_FRAMES + 1) x 10 ms old: inside
    # the panda's three 0x6B2 periods, so the controller does not send DRIVE frames the panda would refuse
    import re
    with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "../../../safety/modes/mazda.h")) as f:
      m = re.search(r"#define MAZDA_ANGLE_FB_MAX_AGE\s+(\d+)U", f.read())
    assert m is not None
    max_age_us = int(m.group(1))
    assert max_age_us == 3 * 12000
    assert (angle.FB_SEND_FRAMES + 1) * 10000 <= max_age_us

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
    assert fb.ready
    fb = _ready_fb()
    _feed(fb, [(angle.FB_FAST_ADDR, fast(9, **kw))])  # counter jumped: no better
    assert not fb.ready

  def test_build_and_layout(self):
    bad = [slow(0, build=0x01), slow(0, build=0x03), slow(4, build=0x00),  # wrong build on IDENT
           slow(4, Page.LAW, layout=1), slow(4, layout=3), slow(4, layout=0),  # wrong layout, any page
           slow(0, Page.LOOP), slow(0, Page.LAW),  # a run that does not start on IDENT
           slow(4, 5), slow(4, 7),  # pages layout 2 does not have
           _fb_frame(angle.FB_SLOW_ADDR, [0x10, 0x01, 0x7F, 0, 0, 0, 0])]  # a layout 1 frame
    for frame in bad:
      fb = _ready_fb()
      _feed(fb, [(angle.FB_SLOW_ADDR, frame)])
      _feed(fb, [(angle.FB_SLOW_ADDR, slow(4)), (angle.FB_FAST_ADDR, fast(3))])
      assert not fb.ready and fb.permanent_fault, frame.hex()  # sticky

  def test_build_only_on_ident(self):
    # byte 4 is the build on IDENT only: on the other pages it is payload and never checked
    fb = _ready_fb()
    for page in (Page.LAW, Page.LOOP, Page.MOTOR, Page.TBAR):
      _feed(fb, [(angle.FB_SLOW_ADDR, slow(3, page, payload=[0xFF, 0x80, 0x01])), (angle.FB_FAST_ADDR, fast(3))])
      assert fb.ready, page
      fb = _ready_fb()

  def test_pages_decoded_for_logs(self):
    fb = _ready_fb()
    _feed(fb, [(angle.FB_SLOW_ADDR, slow(3, Page.LAW, payload=[0x80, 0x85, 0xFE]))])
    assert fb.pages[Page.LAW]["authority"] == 0x80
    assert fb.pages[Page.LAW]["law_latched"] and fb.pages[Page.LAW]["law_gain"] == 5 and fb.pages[Page.LAW]["driver"] == -2
    assert fb.cal_id == 0x150D

  def test_cal_invalid_is_permanent(self):
    fb = _ready_fb()
    _feed(fb, [(angle.FB_FAST_ADDR, fast(3, Reason.CAL_INVALID, fault=True, armed=False))])
    assert fb.permanent_fault
    fb = _ready_fb()
    _feed(fb, [(angle.FB_FAST_ADDR, fast(3, Reason.JUMP, fault=True, armed=False))])
    assert not fb.permanent_fault and not fb.ready

  def test_mismatch_guard(self):
    fb = _ready_fb()
    c = 2
    for _ in range(angle.MISMATCH_FRAMES - 1):
      c = angle.next_counter(c)
      _feed(fb, [(angle.FB_FAST_ADDR, fast(c, theta_deg=40.))], sas=20.)  # 20 > 10 + 5
    assert fb.ready
    c = angle.next_counter(c)
    _feed(fb, [(angle.FB_FAST_ADDR, fast(c, theta_deg=40.))], sas=20.)
    assert not fb.ready and fb.mismatch
    # not sticky
    c = angle.next_counter(c)
    _feed(fb, [(angle.FB_FAST_ADDR, fast(c, theta_deg=24.))], sas=20.)
    assert fb.ready
    # inside the band never trips
    fb = _ready_fb()
    for _ in range(50):
      c = angle.next_counter(c)
      _feed(fb, [(angle.FB_FAST_ADDR, fast(c, theta_deg=34.))], sas=20.)
    assert fb.ready


def contract_ready(stream):
  """The receiver contract (protocol_m1.md 3, stricter reading: counter 0 is the first frame of a sequence,
  never fresh alone), written out independently of AngleFeedback and mazda.h: per frame, whether the
  latest 0x6B2 allows DRIVE (build and age aside)."""
  out, prev, streak = [], None, 0
  for fh in stream:
    f = angle.decode_fast(bytes.fromhex(fh))
    c = f["counter"]
    if c == 0:
      streak = 1
    elif prev is not None and c == prev % 15 + 1:
      streak += 1
    else:
      streak = 0
    prev = c
    out.append(streak >= 2 and f["armed"] and f["ref_latched"] and not f["fault"])
  return out


class TestSpecStreams:
  """The spec's own telemetry streams through AngleFeedback, frame by frame, against the contract."""

  def test_feedback_follows_contract(self):
    data, _ = _telemetry()
    allowed_total = 0
    for name, stream in data["streams"].items():
      expect = contract_ready([fh for _, fh, _ in stream])
      fb = AngleFeedback()
      for (_tick, fh, sh), exp in zip(stream, expect, strict=True):
        # the 0x082 cross-check is not what this test is about: give it the EPS's own angle
        sas = angle.decode_fast(bytes.fromhex(fh))["theta_deg"]
        _feed(fb, [(angle.FB_SLOW_ADDR, bytes.fromhex(sh)), (angle.FB_FAST_ADDR, bytes.fromhex(fh))], sas)
        assert fb.ready == exp, (name, _tick)
        assert not fb.build_bad and fb.build_ok, (name, _tick)
        allowed_total += exp
      # the scenarios that steer must allow DRIVE somewhere
      if any(angle.decode_fast(bytes.fromhex(fh))["reason"] == Reason.STEERING for _, fh, _ in stream):
        assert any(expect), name
    assert allowed_total > 1000

  def test_steering_frames_allow_drive(self):
    # every frame on which the spec's EPS reports STEERING also allows DRIVE under the contract (the
    # stricter counter-0 reading included): the receiver never takes away what the EPS is doing
    data, _ = _telemetry()
    steering = 0
    for name, stream in data["streams"].items():
      expect = contract_ready([fh for _, fh, _ in stream])
      for (tick, fh, _), exp in zip(stream, expect, strict=True):
        if angle.decode_fast(bytes.fromhex(fh))["reason"] == Reason.STEERING:
          steering += 1
          assert exp, (name, tick)
    assert steering > 500


# ---- sender ----
class Run:
  """Drives an AngleSender with fresh feedback every frame."""

  def __init__(self, reason=Reason.NO_REQUEST):
    self.s = AngleSender()
    self.fb = _ready_fb(reason)
    self.ctr = 3
    self.reason = reason

  def restart(self, **kw):
    """The EPS starts a new run: counter 0."""
    self.ctr = 0
    return self.step(**kw)

  def step(self, lat_active=True, desired=0., wheel=0., v=20., rejected=False, reason=None, fresh=True, **kw):
    if reason is not None:
      self.reason = reason
    if fresh:
      _feed(self.fb, [(angle.FB_FAST_ADDR, fast(self.ctr, self.reason, **kw))], wheel)
      self.ctr = angle.next_counter(self.ctr)
    else:
      _feed(self.fb, [], wheel)
    return self.s.update(lat_active, desired, wheel, v, self.fb, rejected)


class TestSender:
  def test_standby_is_the_wheel(self):
    r = Run()
    assert r.step(lat_active=False, wheel=12.34) == (angle.MODE_STANDBY, 123)
    assert r.step(lat_active=False, wheel=-45.66) == (angle.MODE_STANDBY, -457)
    assert r.step(lat_active=False, wheel=600.) == (angle.MODE_STANDBY, angle.PANDA_MAX_ANGLE)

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
    assert r.restart(reason=Reason.STEERING)[0] == angle.MODE_STANDBY
    # fresh again on the next frame, but the hold starts over from there
    modes = [r.step(reason=Reason.NO_REQUEST)[0] for _ in range(angle.STANDBY_HOLD_FRAMES + 1)]
    assert modes == [angle.MODE_STANDBY] * angle.STANDBY_HOLD_FRAMES + [angle.MODE_DRIVE]

  def test_restart_inside_one_frame(self):
    # counter 0 and 1 arrive in the same carState frame: fresh at its end, and still a restart
    r = self._engaged()
    r.fb.add_frame(angle.FB_FAST_ADDR, fast(0, Reason.STEERING))
    r.ctr = 1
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
                                      Reason.ANGLE_MISMATCH])
  def test_drops_on_reason(self, reason):
    r = self._engaged()
    for _ in range(angle.ENGAGE_GRACE_FRAMES + 1):
      r.step(reason=Reason.STEERING)
    assert r.step(reason=reason)[0] == angle.MODE_STANDBY
    # and holds STANDBY before trying again
    for _ in range(angle.STANDBY_HOLD_FRAMES - 1):
      assert r.step(reason=Reason.NO_REQUEST)[0] == angle.MODE_STANDBY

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
      r.ctr = angle.next_counter(r.ctr)  # a missed 0x6B2
    mode, _ = r.step(lat_active=block != "lat", ref_latched=block != "unlatched", fault=block == "fault", armed=block != "unarmed",
                     rejected=block == "rejected", reason=Reason.STEERING)
    if block == "stale":
      for _ in range(angle.FB_SEND_FRAMES + 1):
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
