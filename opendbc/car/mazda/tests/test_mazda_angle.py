"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The angle EPS (wire protocol M1), car side: the frame builder against the spec's golden frames, the
telemetry decode against the spec's own decode, detection, the feedback interlock and the sender.

golden_m1/ holds verbatim copies of zoompilot-research eps_angle/spec/tests/golden/frames_m1.json and
logged_243.json (SHA256 below), and telemetry_m1.json, every 0x6B2 / 0x6B3 the spec's tick vectors
emit with the spec's decode of it. Regenerate the last from the spec (read only):

  python opendbc/car/mazda/tests/test_mazda_angle.py --update /path/to/eps_angle/spec
"""
import hashlib
import json
import math
import os
import sys

import pytest

from opendbc.can import CANPacker, CANParser
from opendbc.car import structs
from opendbc.car.lateral import get_max_angle_delta_vm
from opendbc.car.mazda import angle, mazdacan
from opendbc.car.mazda.angle import AngleFeedback, AngleSender, Reason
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


def fast(counter, reason=Reason.NO_REQUEST, ref_latched=True, fault=False, theta_deg=0., running=False):
  theta = int(round(theta_deg * 16)) & 0xFFFF
  flags = (int(running) << 3) | (int(ref_latched) << 2) | int(fault)
  return _fb_frame(angle.FB_FAST_ADDR, [theta >> 8, theta & 0xFF, 0, 0, 0, flags, (int(reason) << 4) | (counter & 0xF)])


def slow(counter=0, build=angle.BUILD_ID, layout=angle.LAYOUT_VERSION):
  return _fb_frame(angle.FB_SLOW_ADDR, [(layout << 4) | (counter & 0xF), build, 0x7F, 0, 0, 0, 0])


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
class TestTelemetry:
  def test_decode_matches_spec(self):
    raw, data = _load("telemetry_m1.json")
    frames = data["frames"]
    assert len(frames) > 100
    seen_reasons = set()
    for f in frames:
      d = bytes.fromhex(f["hex"])
      e = f["spec"]
      assert (angle.fb_checksum(f["addr"], d) == d[7]) == bool(e["chk_ok"])
      if f["addr"] == angle.FB_FAST_ADDR:
        o = angle.decode_fast(d)
        assert o["theta_deg"] == e["theta16"] / 16.
        assert o["ref_deg"] == pytest.approx(e["ref_01deg"] / 10.)
        assert o["rate_deg_s"] == pytest.approx(e["rate_4w"] * 0.498)
        assert (o["running"], o["ref_latched"], o["clamp"], o["fault"]) == (bool(e["running"]), bool(e["ref_latched"]), bool(e["clamp"]),
                                                                           bool(e["fault"]))
        assert (o["reason"], o["counter"]) == (e["reason"], e["ctr"])
        seen_reasons.add(o["reason"])
      else:
        o = angle.decode_slow(d)
        assert (o["layout"], o["counter"], o["build"], o["authority"]) == (e["layout"], e["ctr"], e["build"], e["auth"])
        assert (o["law_latched"], o["law_gain"], o["slot"], o["driver"]) == (bool(e["law_latched"]), e["gl"], e["slot"], e["driver_counts"])
    # the vectors cover the reasons the controller acts on
    assert {Reason.STEERING, Reason.NO_REQUEST, Reason.AUTHORITY_ZERO} <= seen_reasons

  def test_dbc_matches_decode(self):
    _, data = _load("telemetry_m1.json")
    parser = CANParser("mazda_2017", [("EPS_ANGLE_FB", 0), ("EPS_ANGLE_STATUS", 0)], 0)
    for f in data["frames"]:
      d = bytes.fromhex(f["hex"])
      parser.update([(0, [(f["addr"], d, 0)])])
      if f["addr"] == angle.FB_FAST_ADDR:
        o, v = angle.decode_fast(d), parser.vl["EPS_ANGLE_FB"]
        assert v["THETA"] == o["theta_deg"]
        assert v["REF"] == pytest.approx(o["ref_deg"])
        assert v["RATE"] == pytest.approx(o["rate_deg_s"])
        assert (v["RUNNING"], v["REF_LATCHED"], v["CLAMP"], v["FAULT"]) == (o["running"], o["ref_latched"], o["clamp"], o["fault"])
        assert (v["REASON"], v["COUNTER"], v["CHECKSUM"]) == (o["reason"], o["counter"], d[7])
      else:
        o, v = angle.decode_slow(d), parser.vl["EPS_ANGLE_STATUS"]
        assert (v["LAYOUT"], v["COUNTER"], v["BUILD"], v["AUTH"]) == (o["layout"], o["counter"], o["build"], o["authority"])
        assert (v["LAW_LATCHED"], v["LAW_GL"], v["SLOT"], v["DRIVER"]) == (o["law_latched"], o["law_gain"], o["slot"], o["driver"])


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
  fb = AngleFeedback()
  _feed(fb, [(angle.FB_SLOW_ADDR, slow())])
  for c in range(3):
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

    fb = AngleFeedback()  # first frame only seeds the counter
    _feed(fb, [(angle.FB_SLOW_ADDR, slow()), (angle.FB_FAST_ADDR, fast(0))])
    assert not fb.ready

  def test_counter_must_move(self):
    fb = _ready_fb()
    for _ in range(angle.FB_SEND_FRAMES + 1):
      _feed(fb, [(angle.FB_FAST_ADDR, fast(2))])  # repeated counter
    assert not fb.ready
    _feed(fb, [(angle.FB_FAST_ADDR, fast(3))])
    assert fb.ready

  def test_stale(self):
    fb = _ready_fb()
    for _ in range(angle.FB_SEND_FRAMES):
      _feed(fb, [])
    assert fb.ready
    _feed(fb, [])
    assert not fb.ready

  def test_bad_checksum_ignored(self):
    fb = _ready_fb()
    bad = bytearray(fast(3, fault=True))
    bad[7] ^= 1
    _feed(fb, [(angle.FB_FAST_ADDR, bytes(bad))])
    assert fb.ready and fb.bad_frames == 1
    _feed(fb, [(angle.FB_FAST_ADDR, fast(3)[:7])])
    assert fb.bad_frames == 2

  @pytest.mark.parametrize("kw", [{"fault": True}, {"ref_latched": False}])
  def test_bad_news_counts_at_once(self, kw):
    fb = _ready_fb()
    _feed(fb, [(angle.FB_FAST_ADDR, fast(9, **kw))])  # counter jumped, flags still count
    assert not fb.ready

  def test_build_and_layout(self):
    for kw in ({"build": 0x02}, {"layout": 2}):
      fb = _ready_fb()
      _feed(fb, [(angle.FB_SLOW_ADDR, slow(**kw))])
      _feed(fb, [(angle.FB_SLOW_ADDR, slow()), (angle.FB_FAST_ADDR, fast(3))])
      assert not fb.ready and fb.permanent_fault  # sticky

  def test_cal_invalid_is_permanent(self):
    fb = _ready_fb()
    _feed(fb, [(angle.FB_FAST_ADDR, fast(3, Reason.CAL_INVALID, fault=True))])
    assert fb.permanent_fault
    fb = _ready_fb()
    _feed(fb, [(angle.FB_FAST_ADDR, fast(3, Reason.JUMP, fault=True))])
    assert not fb.permanent_fault and not fb.ready

  def test_mismatch_guard(self):
    fb = _ready_fb()
    for i in range(angle.MISMATCH_FRAMES - 1):
      _feed(fb, [(angle.FB_FAST_ADDR, fast(3 + i, theta_deg=40.))], sas=20.)  # 20 > 10 + 5
    assert fb.ready
    _feed(fb, [(angle.FB_FAST_ADDR, fast(12, theta_deg=40.))], sas=20.)
    assert not fb.ready and fb.mismatch
    # not sticky
    _feed(fb, [(angle.FB_FAST_ADDR, fast(13, theta_deg=24.))], sas=20.)
    assert fb.ready
    # inside the band never trips
    fb = _ready_fb()
    for i in range(50):
      _feed(fb, [(angle.FB_FAST_ADDR, fast(3 + i, theta_deg=34.))], sas=20.)
    assert fb.ready


# ---- sender ----
class Run:
  """Drives an AngleSender with fresh feedback every frame."""

  def __init__(self, reason=Reason.NO_REQUEST):
    self.s = AngleSender()
    self.fb = _ready_fb(reason)
    self.ctr = 3
    self.reason = reason

  def step(self, lat_active=True, desired=0., wheel=0., v=20., rejected=False, reason=None, fresh=True, **kw):
    if reason is not None:
      self.reason = reason
    if fresh:
      _feed(self.fb, [(angle.FB_FAST_ADDR, fast(self.ctr, self.reason, **kw))], wheel)
      self.ctr += 1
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

  @pytest.mark.parametrize("block", ["lat", "stale", "unlatched", "fault", "steering", "rejected", "wheel"])
  def test_no_engage(self, block):
    r = Run(Reason.STEERING if block == "steering" else Reason.NO_REQUEST)
    for _ in range(30):
      mode, _ = r.step(lat_active=block != "lat", fresh=block != "stale", ref_latched=block != "unlatched", fault=block == "fault",
                       rejected=block == "rejected", wheel=200. if block == "wheel" else 0., v=30.)
      assert mode == angle.MODE_STANDBY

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

  @pytest.mark.parametrize("block", ["lat", "stale", "unlatched", "fault", "rejected"])
  def test_drops_at_once(self, block):
    r = self._engaged()
    mode, _ = r.step(lat_active=block != "lat", ref_latched=block != "unlatched", fault=block == "fault", rejected=block == "rejected",
                     reason=Reason.STEERING)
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


if __name__ == "__main__":
  if len(sys.argv) == 3 and sys.argv[1] == "--update":
    spec = sys.argv[2]
    sys.path.insert(0, spec)
    import angle_ref_mazda as A  # ty: ignore[unresolved-import]
    golden = os.path.join(spec, "tests", "golden")
    out, sources, seen = [], {}, set()
    for name in sorted(os.listdir(golden)):
      if not name.startswith("ticks_"):
        continue
      with open(os.path.join(golden, name), "rb") as f:
        raw = f.read()
      sources[name] = hashlib.sha256(raw).hexdigest()
      for e in json.loads(raw)["expect"]:
        for key, addr, dec in (("tx_6b2", angle.FB_FAST_ADDR, A.decode_fast), ("tx_6b3", angle.FB_SLOW_ADDR, A.decode_slow)):
          if e.get(key) and e[key] not in seen:
            seen.add(e[key])
            out.append({"addr": addr, "hex": e[key], "spec": dec(bytes.fromhex(e[key]))})
    with open(os.path.join(GOLDEN, "telemetry_m1.json"), "w") as f:
      json.dump({"note": "every 0x6B2 / 0x6B3 of the spec's tick vectors with angle_ref_mazda's decode; see test_mazda_angle.py",
                 "sources_sha256": sources, "frames": out}, f, indent=0)
      f.write("\n")
