"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The angle EPS (wire protocol M1), car side: the frame builder against the spec's golden frames, the
telemetry decode against the spec's own decode, detection, the feedback interlock, openpilot's reference
check and the sender.

golden_m1/ (BUILD 0x0A, spec25 revision 2.5.3) and golden_m1_b12/ (BUILD 0x0C, spec26 revision 2.6.4) each hold
verbatim copies of the spec's tests/golden/frames_m1.json and logged_243.json (SHA256 below), and telemetry_m1.json
(layout 4): the 0x6B2 / 0x6B3 streams of that spec's tick vectors as they reach the bus (closing frames included,
frames can_transmit refused left out) and the spec's own decode of every frame. All come from gen_golden_m1.py; never
edit them by hand. The stream tests run on both sets, each rebadged to its build's accepted pair (FIRMWARE_OF).
"""
import hashlib
import json
import math
import os

import numpy as np
import pytest

from opendbc.can import CANPacker, CANParser
from opendbc.car import DT_CTRL, structs
from opendbc.car.lateral import get_max_angle_delta_vm
from opendbc.car.mazda import angle, mazdacan
from opendbc.car.mazda import angle_legacy
from opendbc.car.mazda.angle import Page, Reason
# every test here is of the older pairs (angle_legacy) unless it names THIN_FIRMWARES
from opendbc.car.mazda.angle_legacy import LegacyAngleFeedback as AngleFeedback, LegacyAngleSender as AngleSender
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
CAL_ID = angle.CAL_ID_R5   # cal_target_r5, build 0x0A's pair (angle.FIRMWARES)
PAIR_CAL = dict(reversed(list(angle.FIRMWARES)))  # a listed build's default IDENT page: its first listed pair


GOLDEN_SETS = list(gen_golden_m1.GOLDEN_SETS)
# the accepted pair each golden set's streams are rebadged to (its streams carry the spec's test calibrations)
FIRMWARE_OF = {"golden_m1": (0x0A, angle.CAL_ID_R5), "golden_m1_b12": (0x0C, angle.CAL_ID_R8N)}


def _load(name, golden_set="golden_m1"):
  with open(os.path.join(os.path.dirname(GOLDEN), golden_set, name), "rb") as f:
    raw = f.read()
  return raw, json.loads(raw)


def _fb_frame(addr, b0_6):
  b = bytes(b0_6)
  return b + bytes([angle.fb_checksum(addr, b)])


def fast(counter, reason=Reason.NO_REQUEST, ref_latched=True, fault=False, theta_deg=0., running=False, armed=True):
  theta = int(round(theta_deg * 16)) & 0xFFFF
  flags = (int(running) << 3) | (int(ref_latched) << 2) | (int(armed) << 1) | int(fault)
  return _fb_frame(angle.FB_FAST_ADDR, [theta >> 8, theta & 0xFF, 0, 0, 0, flags, (int(reason) << 4) | (counter & 0xF)])


def slow(counter=0, page=Page.IDENT, build=angle.BUILD_IDS[0], layout=angle.LAYOUT_VERSION, payload=None, tgt_clamp=False,
         auth_clip=False):
  """A layout 4 0x6B3. payload: bytes 4-6, default the IDENT page's BUILD and a CAL_ID (zeros on other pages)."""
  if payload is None:
    payload = [build, *PAIR_CAL.get(build, CAL_ID).to_bytes(2, "big")] if page == Page.IDENT else [0, 0, 0]
  return _fb_frame(angle.FB_SLOW_ADDR, [(layout << 4) | (counter & 0xF),
                                        ((page << 5) | (int(tgt_clamp) << 4) | (int(auth_clip) << 3)) & 0xFF, 0, 0, *payload])


def law_payload(auth=angle_legacy.AUTH_FULL, latched=False, yield_deg=0., driver=0):
  """Page LAW's bytes 4-6 as a revision 2.7 EPS sends them (spec27 frame_slow): AUTH, LAW_LATCHED << 7 | YIELD (signed 7
  bit, 0.25 deg per count), DRIVER."""
  y = max(-63, min(63, int(yield_deg / angle.YIELD_DEG)))
  return [auth, (int(latched) << 7) | (y & 0x7F), driver & 0xFF]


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
  @pytest.mark.parametrize("golden_set", GOLDEN_SETS)
  def test_copies_match_source(self, golden_set):
    for name, sha in SOURCE_SHA256.items():
      raw, _ = _load(name, golden_set)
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
def _telemetry(golden_set="golden_m1"):
  _, data = _load("telemetry_m1.json", golden_set)
  keys = {int(a): k for a, k in data["spec_keys"].items()}
  frames = [(row[0], bytes.fromhex(row[1]), dict(zip(keys[row[0]], row[2:], strict=True))) for row in data["frames"]]
  return data, frames


SPEC = gen_golden_m1.SPEC_DIR   # EPS_SPEC_DIR
# revision 2.6.x's calibrations (v8, BUILD 0x0C) live in spec26, beside spec25
SPEC26 = os.environ.get("EPS_SPEC26_DIR", os.path.join(os.path.dirname(os.path.abspath(SPEC)), "spec26"))
CAL_V8 = tuple(angle.BUILD_12_CALS.values())
# revision 2.7's trial calibrations (v9, BUILD 0x0D) live in the trial's own spec27 until it is a revision
SPEC27 = os.environ.get("EPS_SPEC27_DIR", os.path.join(os.path.dirname(os.path.abspath(SPEC)), "control", "rev27_trial_2026-12-10", "spec27"))
CAL_V9 = tuple(angle.BUILD_13_CALS.values())
CAL_V12 = tuple(angle.BUILD_16_CALS.values())   # build 0x10's (cal_target_r9b as calibration v12, the trial spec's)
CAL_ID_R9A_V12 = 0x6073   # cal_target_r9a as calibration v12: built by the trial spec, not listed (r9b only on 0x10)


# per golden set: its build, spec revision, number of tick vectors, and the tx_refused scenario's refused ticks (2.5.4
# on: the busy 0x6B2s handed back, whose rows carry neither frame)
SET_FACTS = {
  "golden_m1": {"build": 0x0A, "revision": "2.5.3", "streams": 56, "refused": 11, "hand_back": 0},
  "golden_m1_b12": {"build": 0x0C, "revision": "2.6.4", "streams": 79, "refused": 21, "hand_back": 17},
}


class TestTelemetry:
  @pytest.mark.parametrize("golden_set", GOLDEN_SETS)
  def test_golden_is_layout_4(self, golden_set):
    data, frames = _telemetry(golden_set)
    facts = SET_FACTS[golden_set]
    # each set is its build's, the build of an accepted pair, from the spec revision the generator names
    assert gen_golden_m1.GOLDEN_SETS[golden_set]["build"] == data["build"] == facts["build"] == FIRMWARE_OF[golden_set][0]
    assert gen_golden_m1.GOLDEN_SETS[golden_set]["revision"] == facts["revision"]
    # one set per listed build (a build may list more than one calibration; the set is rebadged to the first)
    # (builds 0x0D and 0x10 are trial images: no golden set until their spec is a revision)
    assert FIRMWARE_OF[golden_set] in angle.FIRMWARES and {b for b, _ in FIRMWARE_OF.values()} == set(angle.BUILD_IDS) - {angle.BUILD_13, angle.BUILD_16}
    assert all(PAIR_CAL[b] == c for b, c in FIRMWARE_OF.values())
    assert data["layout"] == angle.LAYOUT_VERSION == 4
    assert len(frames) > 1000
    assert len(data["streams"]) == len(data["sources_sha256"]) == facts["streams"]

  @pytest.mark.parametrize("golden_set", GOLDEN_SETS)
  def test_speed_margin_is_the_specs(self, golden_set):
    # the speed allowance the EPS rows were made with (spec consts.CLAMP_SPEED_MARGIN_RAW), carried by the golden:
    # gen_golden_m1.py --check catches a spec change, this catches angle.py not following it
    data, _ = _telemetry(golden_set)
    assert angle.CLAMP_SPEED_MARGIN_RAW == data["clamp_speed_margin_raw"] == 4
    assert angle.SPEED_MARGIN_KPH == angle.SPEED_MISMATCH_KPH == data["clamp_speed_margin_raw"] * 0.5
    # revision 2.1: tx_refused holds only what reached the bus, the refused frames are listed apart. Revision 2.5.4
    # (ERRATA J1): a busy 0x6B2 handed back takes its 0x6B3 with it, so its row is not in the stream at all
    refused = {tick: set(addrs) for tick, addrs in data["tx_refused"]["tx_refused"]}
    hand_back = set(data.get("tx_hand_back", {}).get("tx_refused", []))
    assert list(data["tx_refused"]) == ["tx_refused"] and len(refused) == SET_FACTS[golden_set]["refused"]
    assert len(hand_back) == SET_FACTS[golden_set]["hand_back"] and hand_back <= {t for t, a in refused.items() if a == {angle.FB_FAST_ADDR}}
    assert list(data.get("tx_hand_back", {})) in ([], ["tx_refused"])
    rows = {t for t, *_ in data["streams"]["tx_refused"]}
    assert not rows & hand_back
    for tick, fh, sh in data["streams"]["tx_refused"]:
      assert (fh is None) == (angle.FB_FAST_ADDR in refused.get(tick, ())), tick
      assert (sh is None) == (angle.FB_SLOW_ADDR in refused.get(tick, ())), tick
    if golden_set == "golden_m1":
      assert not set(refused) - rows - {162, 165} - set(range(300, 320, 3))
    else:
      # 2.5.4's rewritten scenario: the run's two counter-0 frames refused busy (never handed back), so neither row is on
      # the bus; every other refusal is a row with the other frame, or a hand-back
      both = {t for t, a in refused.items() if a == {angle.FB_FAST_ADDR, angle.FB_SLOW_ADDR}}
      assert both == {0, 3} and set(refused) - rows - hand_back == both

  @pytest.mark.parametrize("golden_set", GOLDEN_SETS)
  def test_golden_is_current(self, golden_set):
    # the set is exactly what gen_golden_m1.py makes from a spec folder at the set's own revision. Spec folders move on
    # (spec25 is at 2.5.4, golden_m1 is 2.5.3's): with none at that revision on this machine there is nothing to
    # compare with, which is a skip that names the revision, never a pass
    spec_dir, why = gen_golden_m1.find_spec(golden_set)
    if spec_dir is None:
      pytest.skip(why)
    assert gen_golden_m1.spec_revision(spec_dir) == gen_golden_m1.GOLDEN_SETS[golden_set]["revision"]
    for name, made in gen_golden_m1.build(spec_dir, golden_set).items():
      raw, _ = _load(name, golden_set)
      assert raw == made, f"{golden_set}/{name} is stale: run gen_golden_m1.py {golden_set}"

  def test_spec_revision_reads_the_errata(self, tmp_path):
    (tmp_path / "ERRATA.md").write_text("# Revision 2.5.3 (2026-12-07)\n## J0\n# Revision 2.5.4 (2026-12-07)\ntext\n")
    assert gen_golden_m1.spec_revision(str(tmp_path)) == "2.5.4"
    (tmp_path / "ERRATA.md").write_text("no heading\n")
    assert gen_golden_m1.spec_revision(str(tmp_path)) is None
    assert gen_golden_m1.spec_revision(str(tmp_path / "missing")) is None

  def test_a_set_at_another_revision_is_not_compared(self, monkeypatch, tmp_path):
    # a spec folder at another revision is never used for a set: find_spec passes it over and says so
    (tmp_path / "ERRATA.md").write_text("# Revision 2.5.4 (2026-12-07)\n")
    (tmp_path / "angle_ref_mazda.py").write_text("")
    monkeypatch.setenv("EPS_SPEC253_DIR", str(tmp_path))
    monkeypatch.setenv("EPS_SPEC_DIR", str(tmp_path))
    monkeypatch.setattr(gen_golden_m1, "SPECS", str(tmp_path / "none"))
    spec_dir, why = gen_golden_m1.find_spec("golden_m1")
    assert spec_dir is None and "revision 2.5.3" in why and f"{tmp_path}: revision 2.5.4" in why
    with pytest.raises(AssertionError):
      gen_golden_m1.build(str(tmp_path), "golden_m1")

  @pytest.mark.parametrize("golden_set", GOLDEN_SETS)
  def test_decode_matches_spec(self, golden_set):
    _, frames = _telemetry(golden_set)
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
        for k in ("tgt_clamp", "auth_clip", "stock_clip", "rl_active", "d_sat"):
          assert o[k] == bool(e[k]), k
        page = {Page.IDENT: (("build", "build"), ("cal_id", "cal_id")),
                Page.LAW: (("authority", "auth"), ("law_latched", "law_latched"), ("law_gain", "gl"), ("driver", "driver_counts")),
                Page.LOOP: (("i_term", "i_units"), ("d_pre", "d_pre")),
                Page.MOTOR: (("motor", "motor_cmd"), ("shaper_clamp", "shaper_clamp")),
                Page.TBAR: (("tbar", "tbar"), ("seeds", "seed_count")),
                Page.SPEED: (("speed_bad", "speed_bad"), ("speed_subst", "speed_subst"))}[o["page"]]
        for mine, theirs in page:
          assert o[mine] == e[theirs], (o["page"], mine)
        if o["page"] == Page.SPEED:
          assert (o["speed_target_kph"], o["speed_used_kph"]) == (e["speed_target"] * 0.5, e["speed_used"] * 0.5)
        seen_pages.add(o["page"])
        assert angle.slow_frame_ok(o)
    # the vectors cover the reasons the controller acts on, and every page
    assert {Reason.STEERING, Reason.NO_REQUEST, Reason.AUTHORITY_ZERO, Reason.SPEED_INVALID} <= seen_reasons
    assert seen_pages == set(Page)

  @pytest.mark.parametrize("golden_set", GOLDEN_SETS)
  def test_dbc_matches_decode(self, golden_set):
    _, frames = _telemetry(golden_set)
    parser = CANParser("mazda_2017", [("EPS_ANGLE_FB", 0), ("EPS_ANGLE_STATUS", 0)], 0)
    for addr, d, _ in frames:
      parser.update([(0, [(addr, d, 0)])])
      if addr == angle.FB_FAST_ADDR:
        o, v = angle.decode_fast(d), parser.vl["EPS_ANGLE_FB"]
        assert v["THETA"] == o["theta_deg"]
        assert v["REF"] == pytest.approx(o["ref_deg"])
        assert v["RATE"] == pytest.approx(o["rate_deg_s"])
        assert (v["RUNNING"], v["REF_LATCHED"], v["ARMED"], v["FAULT"]) == (o["running"], o["ref_latched"], o["armed"], o["fault"])
        assert (v["REASON"], v["CTR"], v["CHECKSUM"]) == (o["reason"], o["counter"], d[7])
      else:
        o, v = angle.decode_slow(d), parser.vl["EPS_ANGLE_STATUS"]
        assert (v["LAYOUT"], v["CTR"], v["PAGE"], v["SLOT"], v["CHECKSUM"]) == (o["layout"], o["counter"], o["page"], o["slot"], d[7])
        assert (v["TGT_CLAMP"], v["AUTH_CLIP"], v["STOCK_CLIP"], v["RL_ACTIVE"], v["D_SAT"]) == \
               (o["tgt_clamp"], o["auth_clip"], o["stock_clip"], o["rl_active"], o["d_sat"])
        # the parser decodes every multiplexed signal of every frame: only the frame's own page means anything
        page = {Page.IDENT: {"BUILD": "build", "CAL_ID": "cal_id"},
                Page.LAW: {"AUTH": "authority", "LAW_LATCHED": "law_latched", "LAW_GL": "law_gain", "DRIVER": "driver"},
                Page.LOOP: {"I_TERM": "i_term", "D_PRE": "d_pre"},
                Page.MOTOR: {"MOTOR": "motor"},
                Page.TBAR: {"TBAR": "tbar", "SEEDS": "seeds"},
                Page.SPEED: {"SPD_BAD": "speed_bad", "SPD_SUBST": "speed_subst", "SPD_TARGET": "speed_target_kph",
                             "SPD_USED": "speed_used_kph"}}[o["page"]]
        for sig, key in page.items():
          assert v[sig] == o[key], (o["page"], sig)

  @pytest.mark.parametrize("golden_set", GOLDEN_SETS)
  def test_streams_follow_the_contract(self, golden_set):
    # what the receiver relies on, in every spec stream (revision 2.2): both counters equal; 0 only at the
    # start of a run (the first two frames, and the first two after a call gap or a stock period), then next();
    # every run starts with an IDENT page; reason STEERING implies ARMED. Frames are 3 ticks (12 ms) apart,
    # or 1-2 ticks (4-8 ms) when the later one is a closing frame (ARMED fell, FAULT latched, or the run
    # ends after it), and the divider restarts there. A frame can_transmit refused is missing from the
    # bus: the counters jump over it, and only there. Revision 2.5.4 on (ERRATA J1): a busy 0x6B2 handed back is
    # missing too, but its counter is not used up: the next frame, 3 ticks on, carries it
    data, _ = _telemetry(golden_set)
    restarts = closing = short = pairs = blind = gap_runs = fault_runs = late_start = 0
    for name, stream in data["streams"].items():
      hand_back = set(data.get("tx_hand_back", {}).get(name, []))
      refused = {tick for tick, addrs in data["tx_refused"].get(name, []) if angle.FB_FAST_ADDR in addrs} - hand_back
      rows = []
      for tick, fh, sh in stream:
        f = angle.decode_fast(bytes.fromhex(fh)) if fh is not None else None
        sl = angle.decode_slow(bytes.fromhex(sh)) if sh is not None else None
        if f is not None and sl is not None:
          assert f["counter"] == sl["counter"], (name, tick)
        rows.append((tick, f, sl))
      prev = None
      zeros, zero_start = 0, None   # counter-0 frames in a row on the bus, and the tick before the first of them
      zero_rows: list = []          # (tick, reason) of each of those frames
      for i, (tick, f, sl) in enumerate(rows):
        if f is None:
          continue
        nxt = next((r[1] for r in rows[i + 1:] if r[1] is not None), None)
        is_closing = prev is not None and f["counter"] != angle.CTR_RESTART and (
          (prev[1]["armed"] and not f["armed"]) or (f["fault"] and not prev[1]["fault"]) or nxt is None or nxt["counter"] == angle.CTR_RESTART)
        if f["counter"] == angle.CTR_RESTART:
          if zeros == 0:
            zero_start, zero_rows = (prev[0] if prev is not None else -1), []
          zeros += 1
          zero_rows.append((tick, f["reason"]))
        elif zeros:
          # revision 2.5.1 (protocol 2.6 state checks, 3.3): a STATE_FAULT frame goes out with the ordinary counter and
          # ends its run, the next call restarts at 0. Where the run had only just begun (stock mode, or the call that
          # enters angle mode) that is a lone counter-0 pair, then silence or the next run's zeros (goldens flag_flip,
          # word_poke). So split the zeros after each STATE_FAULT frame: a run it ended had one or two of them, and
          # it is never followed by counter 1 directly
          segs, seg, seg_start = [], [], zero_start
          for t, r in zero_rows:
            seg.append(r)
            if r == Reason.STATE_FAULT:
              segs.append(seg)
              seg, seg_start = [], t
          assert seg and all(len(s) <= 2 for s in segs), (name, tick, zero_rows)
          fault_runs += len(segs)
          # the run that goes on: two counter-0 frames, one of them only where can_transmit refused the other;
          # revision 2.4: more where every call is a detected call gap (reason 12 on each, golden stress), since each
          # restarts the run
          n, n_gaps = len(seg), sum(r == Reason.CALL_GAP for r in seg)
          lost = sum(1 for t in refused if seg_start < t < tick)
          assert n == 2 or (n == 1 and lost >= 1) or n_gaps >= n - 1, (name, tick, zero_rows)
          pairs += n == 2
          gap_runs += n > 2
          zeros = 0
        closing += is_closing
        if f["counter"] == angle.CTR_RESTART:
          restarts += 1
          assert sl is not None and sl["page"] == Page.IDENT and sl["build"] in angle.BUILD_IDS, (name, tick)
        elif prev is None:
          # 2.5.4 on: the run's counter-0 frames refused busy (no hand-back on counter 0): the stream starts on counter 1
          assert data["tx_refused"].get(name) and f["counter"] == 1, (name, tick)
          assert all(t < tick for t, _ in data["tx_refused"][name][:2]), (name, tick)
          late_start += 1
        else:
          gap = tick - prev[0]
          # frames missing from the bus in between: each refused 0x6B2 moved the counter on by one, a handed-back one
          # did not
          missed = sum(1 for t in refused if prev[0] < t < tick)
          backs = sum(1 for t in hand_back if prev[0] < t < tick)
          c = prev[1]["counter"]
          for _ in range(missed + 1):
            c = angle.next_counter(c)
          assert f["counter"] == c, (name, tick)
          if missed == 0 and name == "alias50" and gap > 3:
            # revision 2.4's documented blind case (alias50 episode B): the words a gap of 51200 passes leaves, forced,
            # so the run goes on with the next counter after the silence. The receiver's age limits and the sender's
            # STANDBY hold cover it (TestRevision24.test_silence_without_restart_needs_standby)
            blind += 1
          elif missed == 0:
            assert gap == 3 * (backs + 1) or (backs == 0 and gap in (1, 2) and is_closing), (name, tick, gap)
            short += gap in (1, 2)
        if f["reason"] == Reason.STEERING:
          assert f["armed"], (name, tick)
        if f["reason"] == Reason.CALL_GAP:
          # receiver rule (c), protocol 3.3: every reason-12 frame has counter 0, page IDENT and ARMED 0
          assert f["counter"] == angle.CTR_RESTART and not f["armed"], (name, tick)
        prev = (tick, f)
    # every stream starts a run, and the gap / stock-period scenarios start more; closing frames exist,
    # some of them off the 3-tick divider
    assert restarts > len(data["streams"])
    assert closing > 10 and short >= 5 and pairs >= len(data["streams"])
    assert blind == 1 and gap_runs >= 1
    assert fault_runs >= 4   # 2.5.1: three stock-mode flips in flag_flip, the fault-word poke entering angle mode in word_poke
    assert late_start == (golden_set == "golden_m1_b12")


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
def sas_frame(angle_deg, ctr):
  """0x082 as the SAS sends it: 15-bit angle + 16000 in 0.1 deg, shifted left once; checksum in byte 4."""
  v15 = int(round(angle_deg * 10)) + 16000
  d = bytearray(8)
  d[2], d[3] = (v15 << 1) >> 8, (v15 << 1) & 0xFF
  d[5] = (ctr & 0xF) << 4
  d[4] = (~(((v15 >> 8) & 0x7F) + (v15 & 0xFF) + (ctr & 0xF))) & 0xFF
  return bytes(d)


# the 0x6B3 page cycle of layouts 3 and 4 (protocol_m1.md 3.2)
PAGE_CYCLE = (Page.LOOP, Page.MOTOR, Page.TBAR, Page.LAW, Page.LOOP, Page.MOTOR, Page.SPEED, Page.IDENT)
SPEED_EVERY = 8   # carState frames between the automatic SPEED pages (the EPS sends one every 96 ms)


def _feed(fb, frames, sas=0., torque=0., with_sas=True, dt=0.01, speed=0., eps_speed=None, wheel_speed=None):
  """One carState frame, one CAN batch dt after the last: the given frames, then (with_sas) a 0x082 at sas with
  the next 0x082 counter. speed: ENGINE_DATA in km/h, wheel_speed the wheel speeds' mean (None: not compared).
  Every SPEED_EVERY frames that carry a 0x6B2 with a non-zero counter and no 0x6B3, a SPEED page at eps_speed
  (default speed) goes with it, unless fb._test_no_speed."""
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
  if with_sas:
    ctr = (getattr(fb, "_test_sas_ctr", -1) + 1) % 16
    fb._test_sas_ctr = ctr
    fb.add_frame(angle.SAS_ADDR, sas_frame(sas, ctr), t)
  fb.update(sas, torque, t, speed_kph=speed, wheel_speed_kph=wheel_speed)


READY_CTRS = (1, 2) + (angle_legacy.REF_OFFSET_SAMPLES // 15 + 1) * (tuple(range(3, 16)) + (1, 2))  # enough quiet pairs, ending on 2


def _ready_fb(reason=Reason.NO_REQUEST, build=angle.BUILD_IDS[0]):
  """A run from its start: IDENT (BUILD build) and counter 0, then continuous frames with the wheel still and THETA =
  0x082 until the reference check has its offset, ending on counter 2."""
  fb = AngleFeedback()
  _feed(fb, [(angle.FB_SLOW_ADDR, slow(0, build=build)), (angle.FB_FAST_ADDR, fast(0, reason))])
  for c in READY_CTRS:
    _feed(fb, [(angle.FB_FAST_ADDR, fast(c, reason))])
  # (a pair that checks itself has no reference check: ready as soon as the stream is)
  assert (fb.thin or fb.ref.offset == 0.) and fb.ready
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
    assert fb.eps_ready
    # DRIVE also waits for the reference check's still-wheel offset
    assert not fb.ready and fb.ref.offset is None and not fb.ref_blocked

  def test_restart_drops_freshness(self):
    fb = _ready_fb()
    _feed(fb, [(angle.FB_FAST_ADDR, fast(0))])
    assert not fb.eps_ready and fb.restarted
    _feed(fb, [(angle.FB_FAST_ADDR, fast(1))])
    assert fb.eps_ready and not fb.restarted
    # a new run may carry a reference latched without telemetry: the offset is estimated again
    assert fb.ref.offset is None and not fb.ready
    # a restart followed by a jump: still nothing
    fb = _ready_fb()
    _feed(fb, [(angle.FB_FAST_ADDR, fast(0))])
    _feed(fb, [(angle.FB_FAST_ADDR, fast(2))])
    assert not fb.eps_ready

  def test_new_run_takes_the_estimate_back_once_its_pairs_agree(self):
    # the pull-away after a stop: a new run, hands on the wheel (no quiet pair), THETA still 0.375 deg off the 0x082
    fb = _ref_fb(0.375)
    assert fb.ref.offset == pytest.approx(0.375) and fb.ready
    _feed(fb, [(angle.FB_FAST_ADDR, fast(0, theta_deg=0.375))], torque=15, dt=1.5)
    c = 0
    n = 0
    while fb.ref.offset is None:
      assert not fb.ready and n < angle_legacy.REF_RUN_SAMPLES
      c = angle.next_counter(c)
      _feed(fb, [(angle.FB_FAST_ADDR, fast(c, theta_deg=0.375))], torque=15)
      n += 1
    assert n >= angle_legacy.REF_RUN_SAMPLES - 2    # the pairs of the restart frame and of each frame after it
    assert fb.ref.offset == pytest.approx(0.375) and fb.ready and fb.ref.carried == 1
    # and it goes on following the quiet pairs
    for _ in range(angle_legacy.REF_OFFSET_SAMPLES):
      c = angle.next_counter(c)
      _feed(fb, [(angle.FB_FAST_ADDR, fast(c, theta_deg=0.25))])
    assert fb.ref.offset == pytest.approx(0.25)

  def test_new_run_after_a_call_gap_estimates_again(self):
    fb = _ref_fb(0.)
    _feed(fb, [(angle.FB_FAST_ADDR, fast(0, Reason.CALL_GAP, armed=False))])
    assert fb.ref.carry is None
    c = 0
    for _ in range(2 * angle_legacy.REF_RUN_SAMPLES):
      c = angle.next_counter(c)
      _feed(fb, [(angle.FB_FAST_ADDR, fast(c))], torque=15)
    assert fb.ref.offset is None and not fb.ready

  def test_new_run_with_another_reference_estimates_again(self):
    # THETA now 1 deg from where the last run's estimate puts it: one such pair and the old estimate is gone
    fb = _ref_fb(0.)
    _feed(fb, [(angle.FB_FAST_ADDR, fast(0, theta_deg=1.))], dt=1.5)
    c = 0
    for i in range(angle_legacy.REF_OFFSET_SAMPLES - 3):
      c = angle.next_counter(c)
      _feed(fb, [(angle.FB_FAST_ADDR, fast(c, theta_deg=1.))], torque=15 if i < 20 else 0)
      assert fb.ref.offset is None and not fb.ready and fb.ref.carry is None
    assert fb.ref.carried == 0

  def test_new_run_does_not_carry_a_large_or_tripped_estimate(self):
    r = angle_legacy.RefCheck()
    for _ in range(angle_legacy.REF_OFFSET_SAMPLES):
      r.add(angle_legacy.REF_RUN_OFFSET_MAX_DEG + 0.1, 0., 0., 0.)
    assert r.ok
    r.reset(keep_trip=True)
    assert r.carry is None
    r = angle_legacy.RefCheck()
    for _ in range(angle_legacy.REF_OFFSET_SAMPLES):
      r.add(0., 0., 0., 0.)
    r.tripped, r.trip_offset = True, 0.
    r.reset(keep_trip=True)
    assert r.carry is None and r.tripped
    # a new reference drops it too, and a second new run before the first is settled keeps carrying
    r = angle_legacy.RefCheck()
    for _ in range(angle_legacy.REF_OFFSET_SAMPLES):
      r.add(0.3, 0., 0., 0.)
    r.reset(keep_trip=True)
    r.add(0.3, 0., 0., 9.)
    r.reset(keep_trip=True)
    assert r.carry == pytest.approx(0.3)
    r.reset(keep_trip=False)
    assert r.carry is None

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
    # REF_LATCHED 0 means the reference is gone: its offset estimate (and any trip) with it
    assert fb.ready == ("ref_latched" not in kw)
    fb = _ready_fb()
    _feed(fb, [(angle.FB_FAST_ADDR, fast(9, **kw))])  # counter jumped: no better
    assert not fb.ready

  def test_build_and_layout(self):
    bad = [*(slow(0, build=b) for b in (0x01, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08, 0x09, 0x0B, 0x0E, 0x0F, 0x11)),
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
    for page in (Page.LAW, Page.LOOP, Page.MOTOR, Page.TBAR):
      _feed(fb, [(angle.FB_SLOW_ADDR, slow(3, page, payload=[0xFF, 0x80, 0x01])), (angle.FB_FAST_ADDR, fast(3))])
      assert fb.ready, page
      fb = _ready_fb()

  def test_pages_decoded_for_logs(self):
    fb = _ready_fb()
    _feed(fb, [(angle.FB_SLOW_ADDR, slow(3, Page.LAW, payload=[0x80, 0x85, 0xFE]))])
    assert fb.pages[Page.LAW]["authority"] == 0x80
    assert fb.pages[Page.LAW]["law_latched"] and fb.pages[Page.LAW]["law_gain"] == 5 and fb.pages[Page.LAW]["driver"] == -2
    assert fb.cal_id == CAL_ID

  def test_seeds_read_for_logs(self):
    # revision 2.5: page TBAR byte 6 is SEEDS, the engage-seed routine's write count (low byte); telemetry only
    fb = _ready_fb()
    assert fb.seeds is None
    _feed(fb, [(angle.FB_SLOW_ADDR, slow(3, Page.TBAR, payload=[0xFF, 0x38, 0]))])
    assert fb.seeds == 0 and fb.pages[Page.TBAR]["tbar"] == -200 and fb.ready
    _feed(fb, [(angle.FB_SLOW_ADDR, slow(4, Page.TBAR, payload=[0, 0x10, 0xFE]))])
    assert fb.seeds == 0xFE and fb.pages[Page.TBAR]["tbar"] == 16 and fb.ready and fb.cause == angle.Cause.NONE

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

  def test_mismatch_guard(self):
    fb = _ready_fb()
    c = 2
    for _ in range(angle_legacy.MISMATCH_FRAMES - 1):
      c = angle.next_counter(c)
      _feed(fb, [(angle.FB_FAST_ADDR, fast(c, theta_deg=40.))], sas=20.)  # 20 > 10 + 5
    # (the reference check's tighter bound has tripped by now, and holds DRIVE off on its own)
    assert fb.eps_ready and not fb.mismatch and fb.ref.tripped
    c = angle.next_counter(c)
    _feed(fb, [(angle.FB_FAST_ADDR, fast(c, theta_deg=40.))], sas=20.)
    assert not fb.eps_ready and fb.mismatch
    # not sticky
    c = angle.next_counter(c)
    _feed(fb, [(angle.FB_FAST_ADDR, fast(c, theta_deg=24.))], sas=20.)
    assert fb.eps_ready and not fb.ready
    # inside its band the gross guard never trips (the reference check's tighter bound does: TestRefCheck)
    fb = _ready_fb()
    for _ in range(50):
      c = angle.next_counter(c)
      _feed(fb, [(angle.FB_FAST_ADDR, fast(c, theta_deg=34.))], sas=20.)
    assert fb.eps_ready and not fb.mismatch and fb.ref.tripped


# ---- openpilot's reference check (RefCheck) ----
def _ref_fb(offset=0., n=None, ctr=2, **kw):
  """_ready_fb, then n more carState frames (default: a full estimate) with THETA = 0x082 + offset."""
  fb = _ready_fb()
  # default: a full estimate, then the measured angle's slew to it (at most REF_OFFSET_MAX_DEG)
  settle = round(angle_legacy.REF_OFFSET_MAX_DEG / angle_legacy.REF_MEAS_SLEW_DEG_S / 0.01) + 1
  for _ in range(angle_legacy.REF_OFFSET_SAMPLES + settle if n is None else n):
    ctr = angle.next_counter(ctr)
    _feed(fb, [(angle.FB_FAST_ADDR, fast(ctr, theta_deg=kw.get("sas", 0.) + offset))], **kw)
  fb._t_ctr = ctr
  return fb


def _step(fb, theta, sas, torque=0., rate=None):
  fb._t_ctr = angle.next_counter(fb._t_ctr)
  d = bytearray(fast(fb._t_ctr, theta_deg=theta))
  if rate is not None:
    r = int(round(rate / 0.498)) & 0xFFF
    d[4], d[5] = r >> 4, ((r & 0xF) << 4) | (d[5] & 0xF)
    d[7] = angle.fb_checksum(angle.FB_FAST_ADDR, d[:7])
  _feed(fb, [(angle.FB_FAST_ADDR, bytes(d))], sas, torque)


class TestRefCheck:
  def test_pairs_with_the_0x082_around_it(self):
    # each 0x6B2 is compared with the mean of the 0x082 before and after it: here 10 and 11 around THETA 10.5
    fb = AngleFeedback()
    fb.add_frame(angle.SAS_ADDR, sas_frame(10., 0))
    fb.add_frame(angle.FB_FAST_ADDR, fast(1, theta_deg=10.5))
    assert fb.pairs == []
    fb.add_frame(angle.SAS_ADDR, sas_frame(11., 1))
    assert fb.pairs == [(pytest.approx(0.), 0., pytest.approx(10.5))]
    # a 0x082 counter jump (a missed frame) or a bad 0x082 checksum: no pair
    fb.pairs.clear()
    fb.add_frame(angle.FB_FAST_ADDR, fast(2, theta_deg=11.))
    fb.add_frame(angle.SAS_ADDR, sas_frame(11., 3))
    assert fb.pairs == []
    fb.add_frame(angle.FB_FAST_ADDR, fast(3, theta_deg=11.))
    bad = bytearray(sas_frame(11., 4))
    bad[4] ^= 1
    fb.add_frame(angle.SAS_ADDR, bytes(bad))
    assert fb.pairs == [] and fb.pending
    # no pair before the reference is latched
    fb = AngleFeedback()
    for c in range(3):
      fb.add_frame(angle.FB_FAST_ADDR, fast(c, ref_latched=False))
      fb.add_frame(angle.SAS_ADDR, sas_frame(0., c))
    assert fb.pairs == [] and fb.ref.samples == 0

  def test_sas_decode_matches_the_dbc(self):
    parser = CANParser("mazda_2017", [("STEER", 0)], 0)
    for deg in (-470., -12.3, 0., 0.1, 35.7, 470.):
      dat = sas_frame(deg, 5)
      parser.update([(0, [(angle.SAS_ADDR, dat, 0)])])
      assert angle_legacy.sas_angle(dat) == pytest.approx(deg) == pytest.approx(parser.vl["STEER"]["STEER_ANGLE"])

  def test_no_drive_until_the_offset_is_known(self):
    fb = _ref_fb(n=0)
    fb.ref.reset(keep_trip=False)
    for i in range(angle_legacy.REF_OFFSET_SAMPLES):
      assert fb.eps_ready and not fb.ready and not fb.ref_blocked, i   # estimating is not a fault
      _step(fb, 0., 0.)
    assert fb.ready and fb.ref.offset == 0.

  def test_only_quiet_pairs_count(self):
    for kw in ({"rate": angle_legacy.REF_STILL_RATE + 0.5}, {"torque": angle_legacy.REF_STILL_TORQUE + 1},
               {"sas": angle_legacy.REF_STILL_ANGLE + 0.5}, {"sas": -angle_legacy.REF_STILL_ANGLE - 0.5}):
      fb = _ref_fb(n=0)
      fb.ref.reset(keep_trip=False)
      sas = kw.get("sas", 0.)
      for _ in range(2 * angle_legacy.REF_OFFSET_SAMPLES):
        _step(fb, sas, sas, kw.get("torque", 0.), kw.get("rate"))
      assert fb.ref.offset is None and not fb.ready, kw
    # at the limits they do
    fb = _ref_fb(n=0)
    fb.ref.reset(keep_trip=False)
    for _ in range(angle_legacy.REF_OFFSET_SAMPLES + 1):
      _step(fb, angle_legacy.REF_STILL_ANGLE, angle_legacy.REF_STILL_ANGLE, angle_legacy.REF_STILL_TORQUE, angle_legacy.REF_STILL_RATE - 0.4)
    assert fb.ref.offset is not None

  @pytest.mark.parametrize("sign", [1, -1])
  def test_offset_gate(self, sign):
    # |offset| up to 1.5 deg passes, above it no DRIVE and the state is shown (steerFaultTemporary in carstate)
    for off, ok in ((1.4, True), (1.5, True), (1.6, False), (5., False)):
      fb = _ref_fb(sign * off)
      assert fb.ref.offset == pytest.approx(sign * off, abs=0.07), off   # 1/16 deg and 0.1 deg quantisation
      assert fb.ready == ok and fb.ref_blocked == (not ok) and fb.eps_ready, off

  def test_offset_gate_is_not_latching(self):
    fb = _ref_fb(2.)
    assert fb.ref_blocked and not fb.ready
    # the estimate follows the latest quiet pairs: once it is back inside, DRIVE may resume. The middle-ten mean of 50:
    # 2 - 1.5 x (new pairs past 20) / 10, inside the 1.5 deg gate from the 24th 0.5 deg pair
    for i in range(angle_legacy.REF_OFFSET_SAMPLES):
      _step(fb, 0.5, 0.)
      assert fb.ref_blocked == (i < 23), i
    # DRIVE once openpilot's measured angle has slewed from the clipped 1.5 to 0.5 deg (2 deg/s: 0.5 s)
    n = 0
    while not fb.ready:
      _step(fb, 0.5, 0.)
      n += 1
    assert abs(fb.meas_offset - 0.5) <= angle_legacy.REF_MEAS_SETTLED_DEG and 0.35 <= (n + angle_legacy.REF_OFFSET_SAMPLES // 2) * 0.01 <= 0.55

  def test_estimate_ignores_a_few_outliers(self):
    # the middle-ten mean of 50 ignores up to 20 pairs on one side (a median 24)
    fb = _ref_fb(0.)
    for _ in range((angle_legacy.REF_OFFSET_SAMPLES - angle_legacy.REF_OFFSET_MID) // 2):
      _step(fb, 3.5, 0.)   # under the dynamic bound, over the offset gate
    assert fb.ready and fb.ref.offset == pytest.approx(0., abs=0.07)

  def test_estimate_does_not_hop_across_lash(self):
    # review item E: quiet pairs are bimodal by the wheel's last direction (lash, 0.23-0.26 deg on the owner's car). As
    # the mix passes half the estimate moves in steps of at most gap / REF_OFFSET_MID per pair; a median jumped the
    # whole gap within two pairs (route 00000157 t=175.3: 0.34 deg in one update, DRIVE lost at 26 m/s)
    gap = 0.3
    rc = angle_legacy.RefCheck()
    seq = [0.] * angle_legacy.REF_OFFSET_SAMPLES + [-gap] * angle_legacy.REF_OFFSET_SAMPLES
    offs = []
    for d in seq:
      rc.add(d, 0., 0., 0.)
      offs.append(rc.offset)
    offs = [o for o in offs if o is not None]
    assert offs[0] == 0. and offs[-1] == pytest.approx(-gap)
    assert max(abs(b - a) for a, b in zip(offs, offs[1:], strict=False)) <= gap / angle_legacy.REF_OFFSET_MID + 1e-9

  def test_estimate_tracks_a_new_reference(self):
    # a genuinely new latched reference (0 -> 1 deg): within REF_MEAS_SETTLED_DEG after 28 new pairs (a median: 26)
    rc = angle_legacy.RefCheck()
    for _ in range(angle_legacy.REF_OFFSET_SAMPLES):
      rc.add(0., 0., 0., 0.)
    n = 0
    while abs(rc.offset - 1.) > angle_legacy.REF_MEAS_SETTLED_DEG:
      rc.add(1., 0., 0., 0.)
      n += 1
    assert n <= 28

  def test_dynamic_bound(self):
    tol = angle_legacy.REF_DYN_T0_DEG
    for d, ok in ((tol - 0.1, True), (tol + 0.1, False)):
      fb = _ref_fb(0.)
      for _ in range(angle_legacy.REF_DYN_SAMPLES):
        _step(fb, 20. + d, 20.)   # off centre: the offset estimate is untouched
      assert fb.ref.tripped != ok and fb.ready == ok, d
    # one pair short of the count, then back inside: nothing
    fb = _ref_fb(0.)
    for _ in range(angle_legacy.REF_DYN_SAMPLES - 1):
      _step(fb, 30., 20.)
    _step(fb, 20., 20.)
    for _ in range(angle_legacy.REF_DYN_SAMPLES - 1):
      _step(fb, 30., 20.)
    assert not fb.ref.tripped and fb.ready

  def test_dynamic_bound_allows_for_rate_and_torque(self):
    # 0x082 lags: 30 ms of wheel rate on top of T0, and 0.05 deg of twist per torque count
    for rate, torque, d, trips in ((200., 0., 4. + 6. - 0.2, False), (200., 0., 4. + 6. + 0.2, True),
                                   (-200., 0., -(4. + 6. - 0.2), False), (0., 40., 4. + 2. - 0.2, False),
                                   (0., -40., 4. + 2. + 0.2, True), (100., 20., 4. + 3. + 1. - 0.2, False)):
      fb = _ref_fb(0.)
      for _ in range(angle_legacy.REF_DYN_SAMPLES):
        _step(fb, 20. + d, 20., torque, rate)
      assert fb.ref.tripped == trips, (rate, torque, d)

  def test_trip_recovers_by_itself(self):
    # temporary (honda_review RESPONSE 2): once THETA follows 0x082 again over a span of wheel angle, the trip
    # clears with no restart, no new run and no new reference, and DRIVE may come back
    fb = _ref_fb(0.)
    for _ in range(angle_legacy.REF_DYN_SAMPLES):
      _step(fb, 30., 20.)
    assert fb.ref.tripped and fb.ref_blocked and not fb.ready
    # agreement at one angle only is not enough (a sign flip agrees there too) ...
    for _ in range(2 * angle_legacy.REF_OFFSET_SAMPLES):
      _step(fb, 0., 0.)
    assert fb.ref.tripped
    # ... across a new telemetry run as well (the trip is judged against the new run's estimate) ...
    _feed(fb, [(angle.FB_SLOW_ADDR, slow(0)), (angle.FB_FAST_ADDR, fast(0))])
    fb._t_ctr = 0
    for _ in range(2 * angle_legacy.REF_OFFSET_SAMPLES):
      _step(fb, 0., 0.)
    assert fb.eps_ready and fb.ref.tripped and not fb.ready
    # ... agreement while the wheel moves over REF_RECOVER_SPAN_DEG clears it
    wheel = 0.
    while fb.ref.tripped:
      wheel += 0.15
      _step(fb, wheel, wheel, 0., 10.)
      assert wheel < angle_legacy.REF_RECOVER_SPAN_DEG + 0.5
    assert wheel >= angle_legacy.REF_RECOVER_SPAN_DEG and fb.ref.trips == 1
    for _ in range(5):
      _step(fb, 0., 0.)
    assert fb.ready and not fb.ref_blocked

  @staticmethod
  def _tripped(off=0.):
    r = angle_legacy.RefCheck()
    for _ in range(angle_legacy.REF_OFFSET_SAMPLES):
      r.add(off, 0., 0., 0.)
    for _ in range(angle_legacy.REF_DYN_SAMPLES):
      r.add(off + 10., 0., 0., 0.)
    assert r.tripped and r.trip_offset == off
    return r

  def test_recovery_needs_an_unbroken_run(self):
    r = self._tripped()
    for _ in range(angle_legacy.REF_RECOVER_SAMPLES - 5):
      r.add(0., 0., 0., 0.)
    r.add(1.5, 0., 0., 0.)          # outside the band, inside the dynamic bound: still starts it over
    for _ in range(5):
      r.add(0., 0., angle_legacy.REF_RECOVER_SPAN_DEG + 0.5, 0.)
    assert r.tripped
    r.add(0., angle_legacy.REF_RECOVER_RATE + 1., 0., 0.)   # too fast to count
    for _ in range(angle_legacy.REF_RECOVER_SAMPLES - 2):
      r.add(0., 0., angle_legacy.REF_RECOVER_SPAN_DEG + 0.5, 0.)
    r.add(0., 0., 0., 0.)
    assert r.tripped          # the run since the fast pair: one short
    r.add(0., 0., angle_legacy.REF_RECOVER_SPAN_DEG, 0.)
    assert not r.tripped

  def test_recovery_needs_the_samples(self):
    # the span alone is not enough: REF_RECOVER_SAMPLES pairs in a row, however far the wheel went
    r = self._tripped()
    for i in range(angle_legacy.REF_RECOVER_SAMPLES - 1):
      r.add(0., 0., float(i), 0.)
      assert r.tripped, i
    r.add(0., 0., 0., 0.)
    assert not r.tripped

  def test_recovery_is_judged_against_the_frozen_offset(self):
    # across a new run of the same reference the offset at the trip stays the yardstick: a new estimate taken
    # under the fault does not move it
    r = self._tripped(0.)
    r.reset(keep_trip=True)
    for _ in range(angle_legacy.REF_OFFSET_SAMPLES):
      r.add(5., 0., 0., 0.)
    assert r.offset == 5. and r.tripped and r.trip_offset == 0.
    for i in range(3 * angle_legacy.REF_RECOVER_SAMPLES):
      r.add(5., 0., (i % 10) * 0.5, 0.)
    assert r.tripped
    for i in range(angle_legacy.REF_RECOVER_SAMPLES):
      r.add(0., 0., i * 0.2, 0.)
    assert not r.tripped

  def test_slow_sign_flip_does_not_teach_the_recovery(self):
    # a flip, then the wheel held where it tripped and moved on at 1.2 deg/s: quiet pairs fill the live estimate
    # with the flipped d, which a live yardstick would follow (d - live median stays under 1 deg); the frozen
    # one does not
    fb = _ref_fb(0.)
    wheel = 0.
    while not fb.ref.tripped:
      wheel += 0.06
      _step(fb, -wheel, wheel, 0., 5.)
    for _ in range(200):
      _step(fb, -wheel, wheel, 0., 0.)
    for _ in range(800):
      wheel = min(wheel + 0.012, 14.)
      _step(fb, -wheel, wheel, 0., 1.)
      assert fb.ref.tripped, wheel

  def test_new_reference_clears_the_trip(self):
    fb = _ref_fb(0.)
    for _ in range(angle_legacy.REF_DYN_SAMPLES):
      _step(fb, 30., 20.)
    assert fb.ref.tripped
    # the EPS drops its reference (an ANGLE_MISMATCH unlatches it): the trip goes with it, and the new
    # reference needs its own estimate
    fb._t_ctr = angle.next_counter(fb._t_ctr)
    _feed(fb, [(angle.FB_FAST_ADDR, fast(fb._t_ctr, ref_latched=False))])
    assert not fb.ref.tripped and fb.ref.offset is None
    for _ in range(angle_legacy.REF_OFFSET_SAMPLES + 1):
      _step(fb, 0., 0.)
    assert fb.ready

  def test_ok_needs_the_offset(self):
    r = angle_legacy.RefCheck()
    assert not r.ok and not r.offset_bad
    for _ in range(angle_legacy.REF_OFFSET_SAMPLES - 1):
      r.add(0., 0., 0., 0.)
    assert not r.ok
    r.add(0., 0., 0., 0.)
    assert r.ok

  def test_persisting_sign_flip_never_recovers(self):
    # THETA = -wheel + x from some point on: agreement with the frozen offset only within 0.5 deg of one angle,
    # so no wheel motion clears it, slow or fast, however long
    fb = _ref_fb(0.)
    wheel = 0.
    while not fb.ref.tripped:
      wheel += 0.06
      _step(fb, -wheel, wheel, 0., 5.)
    for i in range(3000):
      wheel = 8. * math.sin(i / 60.)
      _step(fb, -wheel, wheel, 0., 8. * 50. / 60. * math.cos(i / 60.))
      assert fb.ref.tripped and not fb.ready, i

  @pytest.mark.parametrize("off", [0.5, 1.4, 1.6, 5., -12.])
  def test_constant_offset_never_trips_the_flip_check(self, off):
    # a constant offset alone, any size, with the wheel moving widely: only the offset gate (not latching) acts
    fb = _ref_fb(n=0)
    fb.ref.reset(keep_trip=False)
    for _ in range(angle_legacy.REF_OFFSET_SAMPLES):
      _step(fb, off, 0.)
    for i in range(2000):
      wheel = 60. * math.sin(i / 100.)
      _step(fb, wheel + off, wheel, 0., 60. * 83. / 100. * math.cos(i / 100.))
      assert not fb.ref.tripped, i
    assert fb.ref_blocked == (abs(off) > angle_legacy.REF_OFFSET_MAX_DEG)

  def test_sign_flip_under_a_latched_offset_is_caught(self):
    # the case the firmware misses (control/rev2 6): x = +1.4 deg (passes the gate), then THETA flips sign
    # while the wheel turns at 5 deg/s, one pair per 12 ms; d = -2 wheel + x, caught once |d - x| > 4 + 0.15 for
    # REF_DYN_SAMPLES pairs on d - offset = -2 wheel: wheel 2.08 deg + 8 x 0.06. The firmware's S1 check (6 deg
    # + 20 ms of rate) only starts counting at (6.1 + 1.4) / 2 = 3.75 deg.
    fb = _ref_fb(1.4)
    assert fb.ready
    wheel = 0.
    while not fb.ref.tripped:
      wheel += 5. * 0.012
      _step(fb, -wheel + 1.4, wheel, 0., 5.)
    assert not fb.ready and fb.ref_blocked
    assert 2.5 < wheel < 2.65 < 3.75


class TestJitter:
  """Host-side delivery jitter (honda_review RESPONSE 5: up to 43 ms on a comma device): the EPS sends on its own
  clock, pandad reads in batches at irregular times (stalls up to 50 ms), and card drains up to 5 batches in one
  carState update. Every age test on this side is on the batch clock or counts frames, so nothing trips."""

  @staticmethod
  def _drive(seed, seconds, stop_at=None):
    import random
    rng = random.Random(seed)
    fb, sender = AngleFeedback(), AngleSender()
    t_eps = t_sas = 0.     # ms, next 0x6B2 / 0x082 on the bus
    eps_ctr, sas_ctr, zeros, n = 0, 0, 2, 0
    read_ms, batches, out, drive = 0., [], [], False
    while read_ms < seconds * 1000.:
      # pandad: a read every 10 ms, or a stall of up to 50 ms
      read_ms += 10. if rng.random() < 0.8 else rng.uniform(10., 50.)
      frames = []
      while min(t_eps, t_sas) <= read_ms:
        if t_eps <= t_sas:
          if stop_at is None or t_eps < stop_at * 1000.:
            reason = Reason.STEERING if drive else Reason.NO_REQUEST
            # both frames, the run's two counter-0 frames on IDENT, then the layout 4 page cycle
            page = Page.IDENT if zeros else PAGE_CYCLE[n % len(PAGE_CYCLE)]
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
        else:
          frames.append((angle.SAS_ADDR, sas_frame(0., sas_ctr)))
          sas_ctr, t_sas = (sas_ctr + 1) % 16, t_sas + 15.
      batches.append((int(read_ms * 1e6), frames))
      # card: drains 1-5 batches in one update
      if len(batches) >= rng.randint(1, 5):
        for t, fr in batches:
          for addr, d in fr:
            fb.add_frame(addr, d, t)
        fb.update(0., 0., batches[-1][0], speed_kph=72.)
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


def contract_ready(stream, jump_drops=False):
  """The receiver contract (protocol_m1.md 3, revision 2.2 wording: counter 0 starts a sequence, never fresh alone),
  written out independently of AngleFeedback and mazda.h. stream: the golden [tick, 0x6B2 hex or None, ...] rows;
  per row, whether DRIVE is allowed (build aside): the latest fresh 0x6B2 had the flags right and is no older than
  36 ms, and no good 0x6B2 since then had counter 0 or any flag wrong (the contract names ARMED 0; mazda.h ends it
  on any of the three). A row without a 0x6B2 (refused by can_transmit) changes nothing but the age. Nothing is
  allowed before the stream's first IDENT page (a run whose counter-0 frames were all refused, revision 2.5.4's
  tx_refused, starts without one); which build and CAL_ID it shows is left to the allow-list tests.
  jump_drops: AngleFeedback's stricter reading, where any good 0x6B2 that is not fresh ends it too."""
  out, prev, streak, ok, ok_tick, skipped, ident = [], None, 0, False, None, False, False
  for tick, fh, *rest in stream:
    sh = rest[0] if rest else None
    if sh is not None and angle.decode_slow(bytes.fromhex(sh))["page"] == Page.IDENT:
      ident = True
    if fh is not None:
      f = angle.decode_fast(bytes.fromhex(fh))
      c = f["counter"]
      if c == 0:
        streak, skipped = 1, False
      elif prev is not None and c == prev % 15 + 1:
        streak, skipped = streak + 1, False
      elif prev not in (None, 0) and not skipped and streak >= 2 and c == (prev % 15 + 1) % 15 + 1:
        skipped = True      # one missed frame in an established sequence keeps it (first drive, route 00000156)
      else:
        streak, skipped = 0, False
      prev = c
      flags = f["armed"] and f["ref_latched"] and not f["fault"]
      if c == 0 or not flags or (jump_drops and streak < 2):
        ok = False
      elif streak >= 2:
        ok, ok_tick = True, tick
    out.append(ident and ok and (tick - ok_tick) * EPS_TICK_MS <= FB_MAX_AGE_MS)
  return out


def _hex(h):
  return bytes.fromhex(h) if h is not None else None


def rebadge(stream, cal_id=CAL_ID):
  """The stream with every IDENT page's CAL_ID set to cal_id (checksum redone). The spec's vectors use many test
  calibrations; the receiver contract is what the stream tests are about, the allow-list has its own tests."""
  out = []
  for tick, fh, sh in stream:
    if sh is not None:
      d = bytearray(bytes.fromhex(sh))
      if d[1] >> 5 == Page.IDENT:
        d[5:7] = cal_id.to_bytes(2, "big")
        d[7] = angle.fb_checksum(angle.FB_SLOW_ADDR, d)
      sh = bytes(d).hex()
    out.append([tick, fh, sh])
  return out


# (contract reading, STEERING frames withheld) per golden set, test_steering_frames_allow_drive. 2.6.x (2.5.4's hand-back)
# withholds none: a busy 0x6B2 hands its counter back, so the sequence never jumps there, and the one refusal that does
# jump (tick 120, the mailbox free) is one missed frame, which both readings keep
WITHHELD = {"golden_m1": ((False, 1), (True, 2)), "golden_m1_b12": ((False, 0), (True, 0))}


class TestSpecStreams:
  """The spec's own telemetry streams through AngleFeedback, frame by frame, against the contract."""

  @pytest.mark.parametrize("golden_set", GOLDEN_SETS)
  def test_feedback_follows_contract(self, golden_set):
    data, _ = _telemetry(golden_set)
    allowed_total = 0
    for name, stream in data["streams"].items():
      expect = contract_ready(stream, jump_drops=True)
      panda = contract_ready(stream)
      assert all(p or not e for e, p in zip(expect, panda, strict=True)), name   # never looser than the panda
      stream = rebadge(stream, FIRMWARE_OF[golden_set][1])
      fb = AngleFeedback()
      sas = 0.
      for (_tick, fh, sh), exp in zip(stream, expect, strict=True):
        # one carState update per row (rows are 4-36 ms apart); the reference checks are not what this
        # test is about: give them the EPS's own angle as the wheel
        if fh is not None:
          sas = angle.decode_fast(bytes.fromhex(fh))["theta_deg"]
        _feed(fb, [(a, d) for a, d in ((angle.FB_SLOW_ADDR, _hex(sh)), (angle.FB_FAST_ADDR, _hex(fh))) if d is not None], sas)
        assert fb.eps_ready == exp, (name, _tick)
        assert not fb.build_bad and fb.build_ok == (Page.IDENT in fb.pages) and not fb.ref_blocked, (name, _tick)
        allowed_total += exp
      # the scenarios that steer must allow DRIVE somewhere
      if any(fh and angle.decode_fast(bytes.fromhex(fh))["reason"] == Reason.STEERING for _, fh, _ in stream):
        assert any(expect), name
    assert allowed_total > 1000

  @pytest.mark.parametrize("golden_set", GOLDEN_SETS)
  def test_steering_frames_allow_drive(self, golden_set):
    # every frame on which the spec's EPS reports STEERING also allows DRIVE under the contract (the
    # stricter counter-0 reading included): the receiver never takes away what the EPS is doing, with one
    # exception the spec makes (protocol_m1.md 3.0): a 0x6B2 can_transmit refused is a counter jump, and
    # the two frames after it are not fresh. Under the contract (panda) the last fresh frame keeps its 36 ms
    # through them; AngleFeedback withholds at once (jump_drops).
    data, _ = _telemetry(golden_set)
    for jump_drops, n in WITHHELD[golden_set]:
      steering = withheld = 0
      for name, stream in data["streams"].items():
        refused = [tick for tick, addrs in data["tx_refused"].get(name, []) if angle.FB_FAST_ADDR in addrs]
        expect = contract_ready(stream, jump_drops)
        for (tick, fh, _), exp in zip(stream, expect, strict=True):
          if fh is not None and angle.decode_fast(bytes.fromhex(fh))["reason"] == Reason.STEERING:
            steering += 1
            if not exp:
              withheld += 1
              assert any(0 < tick - t <= 3 * 3 for t in refused), (name, tick)
      assert steering > 500
      # golden_m1, contract: 171, three periods after the two refused 162, 165; AngleFeedback: also 168. The single
      # refused 102 is one missed frame, which both keep
      assert withheld == n, jump_drops


# ---- sender ----
class Run:
  """Drives an AngleSender with fresh feedback every frame."""

  def __init__(self, reason=Reason.NO_REQUEST, build=angle.BUILD_IDS[0]):
    self.s = AngleSender()
    self.roll: float | None = None   # rad, as CC.orientationNED[0]
    self.fb = _ready_fb(reason, build)
    self.ctr = 3
    self.reason = reason
    # a revision 2.7 EPS's driver report (pages LAW and MOTOR), sent with every frame while set: (law_payload kwargs,
    # motor_payload kwargs). None: no such pages (an older firmware, or the pages lost)
    self.report: tuple[dict, dict] | None = ({}, {}) if self.fb.eps_owns_override else None

  def restart(self, **kw):
    """The EPS starts a new run: counter 0."""
    self.ctr = 0
    return self.step(**kw)

  def step(self, lat_active=True, desired=0., wheel=0., v=20., rejected=False, reason=None, fresh=True, dt=0.01, pressed=False,
           u=0., torque=0., curvature=None, yaw_rate=None, wheel_speed=None, **kw):
    if reason is not None:
      self.reason = reason
    if fresh:
      if self.report is not None and self.ctr != angle.CTR_RESTART:
        self.fb.add_frame(angle.FB_SLOW_ADDR, slow(self.ctr, Page.LAW, payload=law_payload(**self.report[0])))
        self.fb.add_frame(angle.FB_SLOW_ADDR, slow(self.ctr, Page.MOTOR, payload=motor_payload(**self.report[1])))
      _feed(self.fb, [(angle.FB_FAST_ADDR, fast(self.ctr, self.reason, **kw))], wheel, dt=dt, speed=v * 3.6, wheel_speed=wheel_speed)
      self.ctr = angle.next_counter(self.ctr)
    else:
      _feed(self.fb, [], wheel, dt=dt, speed=v * 3.6, wheel_speed=wheel_speed)
    return self.s.update(lat_active, desired, wheel, v, self.fb, rejected, pressed, u, torque, curvature=curvature, yaw_rate=yaw_rate,
                         roll=self.roll)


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
    assert r.restart(reason=Reason.STEERING)[0] == angle.MODE_STANDBY
    # fresh again on the next frame; the last run's offset is taken back once REF_RUN_SAMPLES pairs agree with it
    # (one pair per frame here, the restart frame's included) and the hold starts over once it is known
    modes = [r.step(reason=Reason.NO_REQUEST)[0] for _ in range(angle_legacy.REF_RUN_SAMPLES + angle.STANDBY_HOLD_FRAMES)]
    assert modes == [angle.MODE_STANDBY] * (angle_legacy.REF_RUN_SAMPLES + angle.STANDBY_HOLD_FRAMES - 2) + [angle.MODE_DRIVE] * 2

  def test_restart_drops_drive_without_the_reference_check(self, monkeypatch):
    # the sender's own restart rule, with RefCheck's re-estimate out of the way: the two are independent
    monkeypatch.setattr(angle_legacy.RefCheck, "ok", property(lambda self: True))
    monkeypatch.setattr(angle_legacy.LegacyAngleFeedback, "meas_settled", property(lambda self: True))
    r = self._engaged()
    r.fb.add_frame(angle.FB_FAST_ADDR, fast(0, Reason.STEERING))
    r.ctr, r.fb._test_n = 1, 0
    assert r.step(reason=Reason.STEERING)[0] == angle.MODE_STANDBY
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
    assert fb.eps_ready and not fb.ready   # a new run: the reference is estimated again


class TestSpeed22:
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
      assert n < 100
    assert fb.cause == angle.Cause.SPEED_UNKNOWN and fb.eps_ready
    assert angle_legacy.SPEED_PAGE_MAX_AGE_S - 0.1 <= n * 0.01 <= angle_legacy.SPEED_PAGE_MAX_AGE_S + 0.01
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
      # (the EPS's output pushing toward the target the whole time: the tracking monitor sees a loop at work)
      mode, target = r.s.update(True, 400., 0., 1., r.fb, False, False, 200.)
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


class TestOverrideResync22:
  """While the EPS's law latch holds the gain at zero (AUTHORITY_ZERO) the target follows THETA under the normal
  limits; on release the plan takes over from there (review F6, second half)."""

  @staticmethod
  def _engaged_at(v=20.):
    r = Run(Reason.STEERING)
    for _ in range(angle.STANDBY_HOLD_FRAMES + 1):
      r.step(v=v, reason=Reason.NO_REQUEST)
    assert r.s.drive
    return r

  def test_ceiling_falls_under_a_resync(self):
    # review item F, route 00000156 t=898.0: THETA followed at -68.75 deg with the driver holding the wheel past the
    # lateral-accel ceiling; the speed steps 12.683 -> 12.772 m/s and the ceiling falls 68.73 -> 67.80 deg. The target
    # walks down at the jerk step (the panda's, from its slowest recent speed less 1 m/s, + 1 count), never 9 counts
    r = self._engaged_at(12.683)
    for _ in range(400):
      _, last = r.step(v=12.683, wheel=-70.3, reason=Reason.AUTHORITY_ZERO, theta_deg=-68.75)
    assert r.s.drive and last == round(-r.s.max_angle(12.683) * angle.DEG_TO_CAN)
    panda_step = get_max_angle_delta_vm(12.683 - 1., r.s.VM, angle.AngleLimits) * angle.DEG_TO_CAN + 1
    for _ in range(5):
      mode, t = r.step(v=12.772, wheel=-70.3, reason=Reason.AUTHORITY_ZERO, theta_deg=-68.75)
      assert mode == angle.MODE_DRIVE and abs(t - last) <= panda_step, (t, last, panda_step)
      last = t
    assert last == round(-r.s.max_angle(12.772) * angle.DEG_TO_CAN)

  def test_target_tracks_theta(self):
    v = 3.
    r = self._engaged_at(v)
    targets, wheel = [], 0.
    for _ in range(100):
      wheel = min(wheel + 1., 60.)   # the driver turns at 100 deg/s and holds 60
      mode, t = r.step(desired=0., wheel=wheel, v=v, reason=Reason.AUTHORITY_ZERO, theta_deg=wheel)
      assert mode == angle.MODE_DRIVE and r.s.resyncing
      targets.append(t)
    assert targets[-1] == 600
    assert all(abs(b - a) <= 25 for a, b in zip(targets, targets[1:], strict=False))

  def test_release_ramps_from_the_wheel(self):
    v = 3.
    r = self._engaged_at(v)
    for _ in range(100):
      _, last = r.step(desired=0., wheel=60., v=v, reason=Reason.AUTHORITY_ZERO, theta_deg=60.)
    assert last == 600
    # released: the plan (0 deg) takes over at the rate limits, from the wheel, not from a stale target
    _, t = r.step(desired=0., wheel=60., v=v, reason=Reason.STEERING, theta_deg=60.)
    assert not r.s.resyncing and 600 - 25 <= t < 600

  def test_tracks_theta_not_the_wheel(self):
    # THETA is the EPS's frame (theta_sign x wheel + theta_offset): the target follows it, not openpilot's wheel
    # (1 deg apart from the start: an offset inside REF_OFFSET_MAX_DEG, so DRIVE goes on)
    v = 3.
    # (until the estimate has settled on the 1 deg: THETA here never follows the target, so the tracking monitor would
    # end DRIVE 2.5 s after it began)
    r = Run(Reason.STEERING)
    for _ in range(200):
      r.step(desired=0., wheel=10., v=v, reason=Reason.STEERING if r.s.drive else Reason.NO_REQUEST, theta_deg=11.)
      if r.s.drive and r.fb.meas_offset == 1.:
        break
    assert r.s.drive and r.fb.meas_offset == 1.
    for _ in range(30):
      mode, t = r.step(desired=0., wheel=10., v=v, reason=Reason.AUTHORITY_ZERO, theta_deg=11.)
    assert mode == angle.MODE_DRIVE and r.s.resyncing and t == 110

  def test_resync_keeps_the_limits(self):
    # a THETA far from the last target is reached at the rate cap, never in one frame
    v = 3.
    r = self._engaged_at(v)
    targets = [r.step(desired=0., wheel=60., v=v, reason=Reason.AUTHORITY_ZERO, theta_deg=60.)[1] for _ in range(30)]
    assert targets[0] <= 25 and all(abs(b - a) <= 25 for a, b in zip([0] + targets, targets, strict=False))
    assert targets[-1] == 600

  def test_no_resync_while_steering(self):
    r = self._engaged_at()
    _, t = r.step(desired=0., wheel=30., reason=Reason.STEERING, theta_deg=30.)
    assert t == 0 and not r.s.resyncing


class TestGrid22:
  def test_last_target_is_what_went_out(self):
    # a 2.5 deg step from 0.05 deg is 2.55 deg, which rounds to 26 counts from the 0 that went out: the next step
    # is taken from the 0.1 deg grid instead, so it is 25 counts at most
    v = 3.
    r = TestOverrideResync22._engaged_at(v)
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


def _spec_cal_ids(for_car=False):
  """{name: CAL_ID} recomputed from the specs' own calibrations: spec25 (v6) for the 2.5.x names and spec26 (v8,
  revision 2.6.1) for CAL_V8, each from its own spec."""
  a = _spec_cal_ids_from(SPEC, for_car, [n for n in angle.CAL_IDS.values() if n not in CAL_V8 + CAL_V9 + CAL_V12])
  b = _spec_cal_ids_from(SPEC26, for_car, [n for n in angle.CAL_IDS.values() if n in CAL_V8])
  return {**a, **{k: v for k, v in b.items() if k in CAL_V8}}


def _spec_cal_ids_from(SPEC, for_car, names):
  """{name: CAL_ID} recomputed from one spec's own calibrations (cal_sources.load, serialise_cal, cal_id_of): the given
  names, or (for_car) every calibration that spec's serialise_cal(for_car=True) accepts."""
  import importlib.util
  import sys
  sys.dont_write_bytecode = True
  sys.path.insert(0, SPEC)
  try:
    mods = {}
    for name in ("consts", "cal_sources"):
      s = importlib.util.spec_from_file_location(name, os.path.join(SPEC, name + ".py"))
      assert s is not None and s.loader is not None
      mods[name] = importlib.util.module_from_spec(s)
      sys.modules[name] = mods[name]
      s.loader.exec_module(mods[name])
    C, S = mods["consts"], mods["cal_sources"]
    if not for_car:
      return {name: C.cal_id_of(C.serialise_cal(S.load(name))) for name in names}
    out = {}
    for name in S.SOURCES:
      try:
        out[name] = C.cal_id_of(C.serialise_cal(S.load(name), for_car=True))
      except ValueError:
        pass
    return out
  finally:
    sys.path.remove(SPEC)
    for name in ("consts", "cal_sources", "confirmed_cals"):
      sys.modules.pop(name, None)


class TestRevision24:
  """Spec revision 2.4: BUILD 0x06, reasons 12 CALL_GAP and 13 STATE_FAULT, the CAL_ID allow-list."""

  @pytest.mark.skipif(not os.path.isfile(os.path.join(SPEC, "cal_sources.py")) or not os.path.isfile(os.path.join(SPEC26, "cal_sources.py")),
                      reason="the eps_angle specs are not beside this repo")
  def test_cal_ids_are_the_specs(self):
    assert _spec_cal_ids() == {name: cid for cid, name in angle.CAL_IDS.items() if name not in CAL_V9 + CAL_V12}

  @pytest.mark.skipif(not os.path.isfile(os.path.join(SPEC27, "cal_sources.py")), reason="the revision 2.7 trial spec is not beside this repo")
  def test_trial_cal_ids_are_the_trial_specs(self):
    # build 0x0D's pair is whatever the trial spec's serialiser gives its blocks today: when this fails the block was
    # rebuilt, and CAL_ID_R9A (angle.py) and MAZDA_ANGLE_CAL_ID_R9A (mazda.h) are the edit
    import re
    with open(os.path.join(SPEC27, "consts.py")) as f:
      spec_build = int(re.search(r"^BUILD_ID = 0x([0-9A-F]{2})", f.read(), re.M).group(1), 16)
    if spec_build == angle.BUILD_16:
      # the trial spec has moved on to build 0x10 (revision 2.8 round 4, calibration v12): its blocks are 0x10's pairs, and
      # build 0x0D's pair stays as driven. When this fails a block was rebuilt: CAL_ID_R9B and MAZDA_ANGLE_CAL_ID_R9B are
      # the edit. r9a's v12 block is built too and not listed
      built = _spec_cal_ids_from(SPEC27, False, list(CAL_V12))
      assert built == {name: cid for cid, name in angle.BUILD_16_CALS.items()} == {"cal_target_r9b": 0x13B7}
      assert _spec_cal_ids_from(SPEC27, False, ["cal_target_r9a"]) == {"cal_target_r9a": CAL_ID_R9A_V12}
      assert (angle.BUILD_16, CAL_ID_R9A_V12) not in angle.FIRMWARES
      return
    built = _spec_cal_ids_from(SPEC27, False, [*CAL_V9, "cal_target_r9a_swing"])
    assert {name: built[name] for name in CAL_V9} == {name: cid for cid, name in angle.BUILD_13_CALS.items()}
    # the swing A/B block: built by the same spec, refused here and by the panda until the firmware review clears it
    assert built["cal_target_r9a_swing"] == 0x4DA6 and (angle.BUILD_13, 0x4DA6) not in angle.FIRMWARES

  @pytest.mark.skipif(not os.path.isfile(os.path.join(SPEC, "cal_sources.py")) or not os.path.isfile(os.path.join(SPEC26, "cal_sources.py")),
                      reason="the eps_angle specs are not beside this repo")
  def test_cal_ids_are_what_the_spec_accepts_for_the_car(self):
    # every listed calibration is one the specs' serialise_cal(for_car=True) accept, with the same CAL_ID: r5 from spec25,
    # r8n from spec26 (revision 2.6.3, owner-confirmed). The list is narrower than the specs' (cal_fd_r5 and
    # cal_target_r8k were dropped 2026-12-08)
    accepted = _spec_cal_ids(for_car=True)
    listed = {name: cid for cid, name in angle.CAL_IDS.items()}
    # (build 0x0D's are a trial's, owner-pending: its spec refuses them for the car until they are accepted)
    listed = {name: cid for name, cid in listed.items() if name not in CAL_V9 + CAL_V12}
    assert listed == {"cal_target_r5": 0xF272, "cal_target_r8n": 0x7D80, "cal_target_r8q": 0xDAA2}
    assert {name: accepted.get(name) for name in listed} == listed

  def test_cal_ids_match_the_panda(self):
    # mazda.h MAZDA_ANGLE_FIRMWARES is the same (BUILD, CAL_ID) pairs, in the same order, and each CAL_ID is one named
    # constant on both sides
    import re
    with open(os.path.join(os.path.dirname(angle.__file__), "../../safety/modes/mazda.h")) as f:
      src = f.read()
    names = {n: int(v, 16) for n, v in re.findall(r"#define (MAZDA_ANGLE_CAL_ID_\w+)\s+0x([0-9A-F]{4})U", src)}
    assert names == {"MAZDA_ANGLE_CAL_ID_R5": angle.CAL_ID_R5, "MAZDA_ANGLE_CAL_ID_R8N": angle.CAL_ID_R8N,
                     "MAZDA_ANGLE_CAL_ID_R8Q": angle.CAL_ID_R8Q, "MAZDA_ANGLE_CAL_ID_R9A": angle.CAL_ID_R9A,
                     "MAZDA_ANGLE_CAL_ID_R9B": angle.CAL_ID_R9B}
    body = re.search(r"MAZDA_ANGLE_FIRMWARES\[\] = \{(.*?)\};", src, re.S).group(1)
    builds = {n: int(v, 16) for n, v in re.findall(r"#define (MAZDA_ANGLE_BUILD_\w+)\s+0x([0-9A-F]{2})U", src)}
    assert builds == {"MAZDA_ANGLE_BUILD_16": angle.BUILD_16}
    pairs = [(builds[b] if b in builds else int(b.rstrip("U"), 16), names[c])
             for b, c in re.findall(r"\{(0x[0-9A-F]{2}U|MAZDA_ANGLE_BUILD_\w+), (MAZDA_ANGLE_CAL_ID_\w+)\}", body)]
    assert pairs == list(angle.FIRMWARES)

  def test_accepted_pairs(self):
    # exactly these: r5 on revision 2.5.3, r8n on build 12
    # and build 0x0D's trial pair, whose CAL_ID is a named constant because it may change. Its swing A/B block (0x4DA6) is
    # not listed (lead, 2026-12-10: only once the firmware review clears it)
    assert angle.FIRMWARES == {(0x0A, 0xF272): "cal_target_r5", (0x0C, 0x7D80): "cal_target_r8n", (0x0C, 0xDAA2): "cal_target_r8q",
                               (0x0D, angle.CAL_ID_R9A): "cal_target_r9a", (0x10, 0x13B7): "cal_target_r9b"}
    assert angle.BUILD_13 == 0x0D and angle.CAL_ID_R9A == 0x1598 and len({angle.CAL_ID_R9A} | set(angle.BUILD_12_CALS) | {angle.CAL_ID_R5}) == 4
    # build 0x10 (revision 2.8 round 4, the final contract): the pairs that check themselves, and only those on 0x10 (r9b
    # only, as on the earlier builds; r9a v12, 0x6073, is refused); builds 0x0E and 0x0F (the 2.8 trials) never shipped and have no pair
    assert angle.BUILD_16 == 0x10 and angle.CAL_ID_R9B == 0x13B7 and not hasattr(angle, "CAL_ID_R9A_V12")
    assert angle.THIN_FIRMWARES == {(0x10, 0x13B7)}
    assert [p for p in angle.FIRMWARES if p[0] == angle.BUILD_16] == [(0x10, 0x13B7)]
    assert not any(b in (0x0E, 0x0F) for b, _ in angle.FIRMWARES)

  @pytest.mark.parametrize("build", [0x0E, 0x0F])
  @pytest.mark.parametrize("cal_id", [0x7228, 0xEF73, 0x2800, 0x20CB, angle.CAL_ID_R9A, angle.CAL_ID_R9B, CAL_ID_R9A_V12])
  def test_builds_0x0e_and_0x0f_never_shipped(self, build, cal_id):
    # every pair builds 0x0E and 0x0F had, and any other: not a listed build, refused for good with the build cause and no
    # firmware
    fb = AngleFeedback()
    _feed(fb, [(angle.FB_SLOW_ADDR, slow(0, build=build, payload=[build, *cal_id.to_bytes(2, "big")])), (angle.FB_FAST_ADDR, fast(0))])
    for c in (1, 2, 3, 4):
      _feed(fb, [(angle.FB_FAST_ADDR, fast(c))])
    assert build not in angle.BUILD_IDS and fb.permanent_fault and fb.cause == angle.Cause.BUILD and fb.firmware is None
    assert not fb.ready and fb.steer_actuator_delay is None

  @pytest.mark.parametrize("build,cal_id", [(0x0A, 0x7D80), (0x0C, 0xF272), (0x0A, 0xA07B), (0x0C, 0xA07B), (0x0A, 0x5F86),
                                            (0x0C, 0x5F86), (0x0A, 0xDAA2), (0x0C, 0x7ED5),
                                            # build 0x0D: every older calibration, the trial's earlier CAL_IDs (0xAC27,
                                            # 0x19B9, 0xF2CD, 0xB85B, 0x6427, 0xD3D5: rebuilt since), its swing blocks
                                            # (0x539A, 0xFF17, 0xB581, 0x62E4 and today's 0x4DA6: not listed), one bit off
                                            # the pair
                                            (0x0D, 0xDAA2), (0x0D, 0x7D80), (0x0D, 0xF272), (0x0D, 0xAC27), (0x0D, 0x19B9),
                                            (0x0D, 0xF2CD), (0x0D, 0xB85B), (0x0D, 0x539A), (0x0D, 0xFF17), (0x0D, 0xB581),
                                            (0x0D, 0x62E4), (0x0D, 0x6427), (0x0D, 0xD3D5), (0x0D, 0x4DA6),
                                            (0x0D, angle.CAL_ID_R9A ^ 1), (0x0D, angle.CAL_ID_R9A ^ 0x8000),
                                            (0x0D, 0x0000), (0x0D, 0xFFFF),
                                            # and the trial's calibrations on the older builds
                                            (0x0C, angle.CAL_ID_R9A), (0x0A, angle.CAL_ID_R9A), (0x0C, 0x4DA6),
                                            # build 0x10 with anything but its own (the void trials' pairs, 0x0D's r9a v9);
                                            # builds 0x0E and 0x0F: below
                                            (0x10, 0x7228), (0x10, 0xEF73), (0x10, angle.CAL_ID_R9A),
                                            (0x10, angle.CAL_ID_R9B ^ 1), (0x10, CAL_ID_R9A_V12),
                                            (0x0D, angle.CAL_ID_R9B), (0x0C, angle.CAL_ID_R9B), (0x0D, CAL_ID_R9A_V12)])
  def test_cross_and_dropped_pairs_refuse_drive(self, build, cal_id):
    # a listed CAL_ID on the other listed build, r8k (superseded, never off the bench) and cal_fd_r5 (dropped) on either
    fb = _ready_fb(build=build)
    _feed(fb, [(angle.FB_SLOW_ADDR, slow(3, payload=[build, *cal_id.to_bytes(2, "big")])), (angle.FB_FAST_ADDR, fast(3))])
    assert not fb.ready and fb.permanent_fault and fb.cause == angle.Cause.CAL_UNKNOWN and fb.steer_actuator_delay is None
    fb = AngleFeedback()
    _feed(fb, [(angle.FB_SLOW_ADDR, slow(0, payload=[build, *cal_id.to_bytes(2, "big")])), (angle.FB_FAST_ADDR, fast(0))])
    assert fb.permanent_fault and fb.cause == angle.Cause.CAL_UNKNOWN and fb.firmware is None

  @pytest.mark.parametrize("build", [0x0A, 0x0C])
  @pytest.mark.parametrize("cal_id", [0x0000, 0x150D, 0x5F87, 0xF273, 0x5637, 0xBC7B, 0x7010, 0x083A, 0xC8A5, 0x5FA9, 0x0E69,
                                      0x4586, 0xEB42, 0xDD5E, 0xFFFF, 0x5636, 0xF697, 0xCCB1, 0xFC18, 0x5DEF, 0x862B,
                                      0x2A2D, 0xD4EE, 0x791A, 0xA07A, 0xA07F, 0xA0FB, 0xA07B, 0x5F86, 0x7D81, 0x7D00,
                                      0xFD80, 0xF273])
  def test_unknown_cal_refuses_drive(self, cal_id, build):
    # 0xBC7B / 0x7010 / 0x083A: the revision 2.4 list (CAL_VERSION 5); 0xC8A5 / 0x5FA9 / 0x0E69: cal_first_drive, cal_fd_v3
    # and cal_target_v3 in layout v6, which the spec still refuses for the car; 0x4586: a revision 2.3 build; 0xEB42:
    # FB0 with w_ref_max 1205 instead of 2410; 0xDD5E: FB0 as a calibration v7 block (the 2.6 trial); 0x5636: FB0 itself,
    # dropped by the owner. Revision 2.6.x, none of them flashable: R8f as v7 (0xF697) and v8 (0xCCB1), r8g (0xFC18), r8kx
    # (0x5DEF), r5 / fd_r5 as v8 (0x862B / 0x2A2D) and as v7 (0xD4EE / 0x791A); one bit off r8k (0xA07A, 0xA07F, 0xA0FB).
    # Dropped 2026-12-08: r8k (0xA07B) and cal_fd_r5 (0x5F86). One bit off r8n (0x7D81, 0x7D00, 0xFD80) and r5 (0xF273).
    # On a 2.5 build and on 0x0C alike
    fb = _ready_fb(build=build)
    _feed(fb, [(angle.FB_SLOW_ADDR, slow(3, payload=[build, *cal_id.to_bytes(2, "big")])), (angle.FB_FAST_ADDR, fast(3))])
    assert not fb.ready and not fb.eps_ready and fb.permanent_fault and fb.cause == angle.Cause.CAL_UNKNOWN
    # sticky: a listed CAL_ID afterwards does not clear it
    _feed(fb, [(angle.FB_SLOW_ADDR, slow(4)), (angle.FB_FAST_ADDR, fast(4))])
    assert not fb.ready and fb.permanent_fault

  @pytest.mark.parametrize("build,cal_id", list(angle.FIRMWARES))
  def test_listed_cal_is_accepted(self, build, cal_id):
    # every listed pair
    fb = _ready_fb(build=build)
    _feed(fb, [(angle.FB_SLOW_ADDR, slow(3, payload=[build, *cal_id.to_bytes(2, "big")])), (angle.FB_FAST_ADDR, fast(3))])
    assert fb.ready and not fb.permanent_fault and fb.cal_id == cal_id

  @pytest.mark.parametrize("golden_set", GOLDEN_SETS)
  def test_spec_streams_by_their_own_cal_id(self, golden_set):
    # unrebadged, every spec stream on an accepted pair is accepted and every other one refused for good. Revision
    # 2.5's vectors all run on calibrations the car side does not list (cal_first_drive in layout v6, 0xC8A5, and test
    # blocks), and 2.6.4's on its own test blocks and r8k (0xA07B), so every one of them is refused, but for
    # ticks_slew_pokes, on r8n (0x7D80): accepted, and its reason-14 frames end DRIVE as any latched fault
    data, _ = _telemetry(golden_set)
    listed = refused = 0
    accepted = []
    for name, stream in data["streams"].items():
      fb = AngleFeedback()
      for _tick, fh, sh in stream:
        _feed(fb, [(a, d) for a, d in ((angle.FB_SLOW_ADDR, _hex(sh)), (angle.FB_FAST_ADDR, _hex(fh))) if d is not None])
      assert fb.cal_id is not None, name
      if (data["build"], fb.cal_id) in angle.FIRMWARES:
        assert not fb.cal_bad and not fb.permanent_fault, name
        listed += 1
        accepted.append(name)
      else:
        assert fb.cal_bad and fb.permanent_fault and not fb.ready and fb.cause == angle.Cause.CAL_UNKNOWN, name
        refused += 1
    assert accepted == {"golden_m1": [], "golden_m1_b12": ["slew_pokes"]}[golden_set]
    assert listed + refused == len(data["streams"]) == SET_FACTS[golden_set]["streams"]
    if accepted:
      reasons = {angle.decode_fast(_hex(fh))["reason"] for _, fh, _ in data["streams"]["slew_pokes"] if fh is not None}
      assert Reason.SLEW in reasons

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
    # once, named, then the run restarts and DRIVE needs the reference estimate and the STANDBY hold again
    r = self._engaged()
    r.fb.add_frame(angle.FB_SLOW_ADDR, slow(0))
    assert r.restart(reason=Reason.CALL_GAP, armed=False) == (angle.MODE_STANDBY, 0)
    assert r.s.cause == angle.Cause.CALL_GAP and r.fb.cause == angle.Cause.CALL_GAP and r.fb.call_gaps == 1
    assert not r.fb.ready and not r.fb.permanent_fault
    r.ctr = 0   # the run's second counter-0 frame
    modes = [r.step(reason=Reason.NO_REQUEST)[0] for _ in range(angle_legacy.REF_OFFSET_SAMPLES + angle.STANDBY_HOLD_FRAMES + 1)]
    first = modes.index(angle.MODE_DRIVE)
    assert first >= angle_legacy.REF_OFFSET_SAMPLES + angle.STANDBY_HOLD_FRAMES - 2 and r.fb.cause == angle.Cause.NONE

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
    modes = [r.step(reason=Reason.NO_REQUEST)[0] for _ in range(angle_legacy.REF_OFFSET_SAMPLES + angle.STANDBY_HOLD_FRAMES + 1)]
    assert modes[-1] == angle.MODE_DRIVE and modes.index(angle.MODE_DRIVE) >= angle_legacy.REF_OFFSET_SAMPLES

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
    modes = [r.step(reason=Reason.NO_REQUEST)[0] for _ in range(angle.STANDBY_HOLD_FRAMES + 5)]
    assert modes[-1] == angle.MODE_DRIVE and modes.index(angle.MODE_DRIVE) >= angle.STANDBY_HOLD_FRAMES - 1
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
    modes = [r.step(reason=Reason.NO_REQUEST)[0] for _ in range(angle_legacy.REF_OFFSET_SAMPLES + 4 * angle.STANDBY_HOLD_FRAMES)]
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
    modes = [r.step(reason=Reason.NO_REQUEST)[0] for _ in range(angle_legacy.REF_OFFSET_SAMPLES + angle.STANDBY_HOLD_FRAMES + 1)]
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


@pytest.mark.usefixtures("no_plausibility")
class TestTrackingMonitor:
  """Rev 2.4 item 7a: the host tracking monitor (angle_legacy.TrackingMonitor; numbers in rev24 mon24.py)."""

  def test_u_sign_is_the_logs(self):
    # rev 2.5 item 7: LKAS_EFFECTIVE has the sign of the 0x082 angle it pushes toward (rev25 track_sign25.py)
    assert angle_legacy.TRACK_U_SIGN == 1

  @staticmethod
  def _drive():
    r = Run()
    for _ in range(angle.STANDBY_HOLD_FRAMES + 1):
      r.step()
    assert r.s.drive
    return r

  def _ramp(self, r, n, theta, u, pressed=False, reason=Reason.STEERING, start=0.):
    """n frames of a plan ramping 0.1 deg a frame from start; theta(i, target) and u(i, err) give the EPS's side."""
    out, causes = [], []
    for i in range(n):
      tgt = r.s.apply_angle_last
      th = theta(i, tgt)
      # the EPS steers on DRIVE and answers a STANDBY with NO_REQUEST
      out.append(r.step(desired=start + 0.1 * (i + 1), reason=reason if r.s.drive else Reason.NO_REQUEST, theta_deg=th,
                        wheel=th, pressed=pressed, u=u(i, tgt - th), running=r.s.drive))
      causes.append(r.s.cause)
    self.causes = causes
    return out

  def test_following_never_trips(self):
    r = self._drive()
    out = self._ramp(r, 1500, lambda i, t: t - 0.5, lambda i, e: 40. * e)
    assert all(m == angle.MODE_DRIVE for m, _ in out) and r.s.track_trips == 0

  def test_pushing_short_of_the_plan_never_trips(self):
    # the dev window: 15 deg short of the plan for many seconds while the output pushes toward it
    r = self._drive()
    out = self._ramp(r, 1500, lambda i, t: t * 0.5, lambda i, e: 25. * e)
    assert all(m == angle.MODE_DRIVE for m, _ in out) and r.s.track_trips == 0

  def test_stuck_output_trips_then_rearms(self):
    r = self._drive()
    out = self._ramp(r, 1500, lambda i, t: 0., lambda i, e: 0.)
    modes = [m for m, _ in out]
    drop = modes.index(angle.MODE_STANDBY)
    # the plan leaves 5 deg + 10 % after about 0.6 s; past the 1 s hold-off, 1.5 s of frames in a row
    # (the brief's numbers: hold-off about 1 s, trip about 1.5 s)
    assert angle_legacy.TRACK_HOLDOFF_S == 1.0 and angle_legacy.TRACK_TRIP_S == 1.5 and angle_legacy.TRACK_BLOCK_S == 1.0
    assert 225 <= drop <= 255
    assert self.causes[drop] == angle.Cause.TRACKING
    back = drop + modes[drop:].index(angle.MODE_DRIVE)
    assert back - drop >= angle_legacy.TRACK_BLOCK_S * 100
    # still stuck: it trips again after every re-arm (hold-off + trip), about every 3.5 s; telling the driver is the
    # openpilot side's (Cause.TRACKING)
    assert r.s.track_trips >= 3

  def test_wrong_direction_trips_fast(self):
    r = self._drive()
    out = self._ramp(r, 400, lambda i, t: -t, lambda i, e: -300. if e > 0 else 300., start=10.)
    drop = [m for m, _ in out].index(angle.MODE_STANDBY)
    assert drop <= angle_legacy.TRACK_HOLDOFF_S * 100 + angle_legacy.TRACK_WRONG_S * 100 + 5
    assert self.causes[drop] == angle.Cause.TRACKING

  @pytest.mark.parametrize("kw", [{"pressed": True}, {"reason": Reason.AUTHORITY_ZERO}])
  def test_not_counted(self, kw):
    # the driver on the wheel, or the EPS's override law: the EPS is meant not to follow
    r = self._drive()
    out = self._ramp(r, 600, lambda i, t: 0., lambda i, e: 0., **kw)
    assert r.s.track_trips == 0 and all(m == angle.MODE_DRIVE for m, _ in out)

  @pytest.mark.parametrize("kw", [{"pressed": True}, {"reason": Reason.AUTHORITY_ZERO}])
  def test_holdoff_again_after_the_driver_lets_go(self, kw):
    # first drive (route 00000156): every trip came within 0.8 s of an override release, with the plan far from
    # the wheel and the EPS's gain still coming back. The hold-off runs again from the return to hands-off STEERING
    r = self._drive()
    self._ramp(r, 300, lambda i, t: 0., lambda i, e: 0., **kw)
    out = self._ramp(r, 400, lambda i, t: -t, lambda i, e: -300. if e > 0 else 300., start=10.)
    drop = [m for m, _ in out].index(angle.MODE_STANDBY)
    trip = (angle_legacy.TRACK_HOLDOFF_S + angle_legacy.TRACK_WRONG_S) * 100
    assert trip - 2 <= drop <= trip + 5
    assert self.causes[drop] == angle.Cause.TRACKING

  def test_holdoff_after_drive_start(self):
    r = self._drive()
    self._ramp(r, int(angle_legacy.TRACK_HOLDOFF_S * 100) - 2, lambda i, t: 0., lambda i, e: 0.)
    assert r.s.track.frames == 0


class TestFirmwareDelay:
  """The steering delay follows the firmware the IDENT page reports (FIRMWARE_STEER_DELAYS by BUILD and CAL_ID); CarParams
  carry the longest, which stands until that firmware is known."""

  def test_car_params_delay_is_the_longest(self):
    assert angle.STEER_ACTUATOR_DELAY == max(angle.FIRMWARE_STEER_DELAYS.values())
    assert _get_params([ANGLE_FW]).steerActuatorDelay == pytest.approx(angle.STEER_ACTUATOR_DELAY)

  def test_table_covers_the_lists(self):
    # every accepted pair has a number, and nothing else does
    assert set(angle.FIRMWARE_STEER_DELAYS) == set(angle.FIRMWARES)
    assert all(0. < d <= angle.STEER_ACTUATOR_DELAY for d in angle.FIRMWARE_STEER_DELAYS.values())

  def test_values(self):
    # r5 keeps the number it was measured with, end to end; build 12's are the loop's delay (r8n simulated 0.20, r8q 0.25,
    # neither measured end to end before the third drive). Only r8q, the pair that drive was on, has the lead it asked for
    assert angle.FIRMWARE_STEER_DELAYS[(0x0A, 0xF272)] == angle.FIRMWARE_LOOP_DELAYS[(0x0A, 0xF272)] == 0.33
    assert angle.FIRMWARE_LOOP_DELAYS[(0x0C, 0x7D80)] == angle.LOOP_DELAY_R8N == 0.20
    assert angle.FIRMWARE_LOOP_DELAYS[(0x0C, 0xDAA2)] == angle.LOOP_DELAY_R8Q == 0.25
    # r8q, build 0x0D and build 0x10 (r8q's tracking words) carry the lead: told 0.40 s, 0.60 with lagd's 0.2 (the
    # high-speed band, off by default, is sunnypilot's livedelay/firmware_lag.py)
    r9 = {(0x0D, angle.CAL_ID_R9A), (0x10, angle.CAL_ID_R9B)}
    assert angle.PLAN_LEAD_S == 0.15 and angle.PLAN_LEAD_FIRMWARES == {(0x0C, 0xDAA2)} | r9
    assert all(angle.FIRMWARE_LOOP_DELAYS[p] == 0.25 and angle.FIRMWARE_STEER_DELAYS[p] == pytest.approx(0.40) for p in r9)
    assert not hasattr(angle, "PLAN_LEAD_HIGH_S")
    assert angle.FIRMWARE_STEER_DELAYS[(0x0C, 0x7D80)] == 0.20
    assert angle.FIRMWARE_STEER_DELAYS[(0x0C, 0xDAA2)] == pytest.approx(0.40)

  def test_loop_delay_table_covers_the_lists(self):
    # the plausibility window's delay: every accepted pair, never longer than what openpilot is told
    assert set(angle.FIRMWARE_LOOP_DELAYS) == set(angle.FIRMWARES)
    assert all(0. < angle.FIRMWARE_LOOP_DELAYS[k] <= angle.FIRMWARE_STEER_DELAYS[k] for k in angle.FIRMWARES)
    # unknown firmware: the longest
    assert AngleFeedback().loop_delay == max(angle.FIRMWARE_LOOP_DELAYS.values())

  @pytest.mark.parametrize("build,cal_id,told,loop", [(0x0A, 0xF272, 0.33, 0.33), (0x0C, 0x7D80, 0.20, 0.20), (0x0C, 0xDAA2, 0.40, 0.25),
                                                      (0x0D, angle.CAL_ID_R9A, 0.40, 0.25), (0x10, angle.CAL_ID_R9B, 0.40, 0.25)])
  def test_plan_lead_switch(self, build, cal_id, told, loop):
    # the A/B switch (CP_SP ANGLE_NO_PLAN_LEAD): off, openpilot is told the loop delay alone, as before 2026-12-10; the
    # plausibility window's delay is the loop's either way
    for lead in (True, False):
      fb = _ready_fb(build=build)
      fb.plan_lead = lead
      _feed(fb, [(angle.FB_SLOW_ADDR, slow(3, payload=[build, *cal_id.to_bytes(2, "big")])), (angle.FB_FAST_ADDR, fast(3))])
      assert fb.steer_actuator_delay == pytest.approx(told if lead else loop)
      assert fb.loop_delay == pytest.approx(loop)

  def test_plausibility_window_uses_the_loop_delay(self, monkeypatch):
    seen = []
    r = Run()
    monkeypatch.setattr(r.fb.plaus, "update", lambda now, counting, wheel, v, delay, tiers, *limit: seen.append(delay) or False)
    for _ in range(angle.STANDBY_HOLD_FRAMES + 3):
      r.step()
    assert r.s.drive and seen and set(seen) == {angle.FIRMWARE_LOOP_DELAYS[r.fb.firmware]}

  def test_unknown_until_ident(self):
    fb = AngleFeedback()
    assert fb.steer_actuator_delay is None and fb.firmware is None
    for c in range(3):
      _feed(fb, [(angle.FB_FAST_ADDR, fast(c))])
    assert fb.steer_actuator_delay is None
    _feed(fb, [(angle.FB_SLOW_ADDR, slow(3, Page.LOOP)), (angle.FB_FAST_ADDR, fast(3))])
    assert fb.steer_actuator_delay is None

  @pytest.mark.parametrize("build,cal_id,delay", [(0x0A, 0xF272, 0.33), (0x0C, 0x7D80, 0.20), (0x0C, 0xDAA2, 0.40),
                                                  (0x0D, angle.CAL_ID_R9A, 0.40), (0x10, angle.CAL_ID_R9B, 0.40)])
  def test_reported_firmware(self, build, cal_id, delay):
    fb = _ready_fb(build=build)
    _feed(fb, [(angle.FB_SLOW_ADDR, slow(3, payload=[build, *cal_id.to_bytes(2, "big")])), (angle.FB_FAST_ADDR, fast(3))])
    assert fb.ready and fb.firmware == (build, cal_id) and fb.steer_actuator_delay == pytest.approx(delay)

  def test_pair_without_a_number_keeps_the_default(self, monkeypatch):
    # an accepted pair missing from the table (a table edit forgotten): the CarParams delay stands
    monkeypatch.setattr(angle, "FIRMWARE_STEER_DELAYS", {(0x0A, 0xF272): 0.33})
    fb = _ready_fb(build=0x0C)
    assert fb.ready and fb.firmware == (0x0C, 0x7D80) and fb.steer_actuator_delay is None

  def test_refused_firmware_has_no_delay(self):
    # an unknown CAL_ID or BUILD, or the EPS refusing its own block: never DRIVE, and no number either
    fb = _ready_fb(build=0x0C)
    _feed(fb, [(angle.FB_SLOW_ADDR, slow(3, payload=[0x0C, *(0x7D80).to_bytes(2, "big")])), (angle.FB_FAST_ADDR, fast(3))])
    assert fb.steer_actuator_delay == pytest.approx(0.20)
    _feed(fb, [(angle.FB_SLOW_ADDR, slow(4, payload=[0x0C, *(0xA07B).to_bytes(2, "big")])), (angle.FB_FAST_ADDR, fast(4))])
    assert fb.permanent_fault and fb.steer_actuator_delay is None
    fb = _ready_fb(build=0x0C)
    _feed(fb, [(angle.FB_SLOW_ADDR, slow(3, payload=[0x0C, *(0x7D80).to_bytes(2, "big")])),
               (angle.FB_FAST_ADDR, fast(3, Reason.CAL_INVALID))])
    assert fb.permanent_fault and fb.steer_actuator_delay is None
    fb = AngleFeedback()
    _feed(fb, [(angle.FB_SLOW_ADDR, slow(0, build=0x11)), (angle.FB_FAST_ADDR, fast(0))])
    assert fb.steer_actuator_delay is None and fb.firmware is None

  def test_logged_once_per_firmware(self, monkeypatch):
    logs = []
    monkeypatch.setattr(angle.carlog, "info", logs.append)
    monkeypatch.setattr(angle.carlog, "warning", logs.append)
    fb = _ready_fb(build=0x0C)
    for c in (3, 4, 5):
      _feed(fb, [(angle.FB_SLOW_ADDR, slow(c, payload=[0x0C, *(0x7D80).to_bytes(2, "big")])), (angle.FB_FAST_ADDR, fast(c))])
    ev = [x for x in logs if isinstance(x, dict) and x.get("event") == "mazdaAngleEpsFirmware"]
    # one IDENT page after another with the same pair: logged once
    assert [(x["build"], x["cal_id"], x["cal"], x["loop_delay"]) for x in ev] == [(0x0C, 0x7D80, "cal_target_r8n", 0.20)]
    assert ev[0]["steer_actuator_delay"] == pytest.approx(0.20) and ev[0]["plan_lead"] is True
    assert all(x["car_params_delay"] == angle.STEER_ACTUATOR_DELAY for x in ev)


class TestThinFeedback:
  """Build 0x10 (angle.THIN_FIRMWARES): the EPS checks itself. Ready as soon as the stream is, no reference check, no
  monitors; a latched EPS fault and a telemetry timeout are faults at once (the stack tests, TestThinPath, end to end)."""

  def test_ready_with_no_reference_check(self):
    fb = AngleFeedback()
    _feed(fb, [(angle.FB_SLOW_ADDR, slow(0, build=angle.BUILD_16)), (angle.FB_FAST_ADDR, fast(0))])
    for c in (1, 2, 3, 4, 5, 6, 7, 8):
      _feed(fb, [(angle.FB_FAST_ADDR, fast(c))], with_sas=False)
    assert fb.thin and fb.ready and not fb.ready_pending and fb.cause == angle.Cause.NONE and fb.ref.offset is None
    assert fb.steer_actuator_delay == pytest.approx(angle.LOOP_DELAY_R8Q + angle.PLAN_LEAD_S)

  @pytest.mark.parametrize("reason", [Reason.TRACK_FAULT, Reason.JUMP, Reason.SLEW])
  def test_a_latched_fault_holds(self, reason):
    fb = _ready_fb(build=angle.BUILD_16)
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
    fb = _ready_fb(build=angle.BUILD_16)
    _feed(fb, [(angle.FB_FAST_ADDR, fast(3, Reason.TRACK_FAULT, armed=True))])
    assert fb.fault_ns is not None and fb.monitor_cause == angle.Cause.EPS_FAULT and not fb.steerable

  def test_literal_times(self):
    # the times this path's behaviour is stated in (the stack tests, TestThinPath, check them end to end)
    assert (angle.EPS_FAULT_HOLD_S, angle.ENGAGE_ACCEPT_S, angle.SPEED_PAGE_TIMEOUT_S, angle.FB_HOST_MAX_AGE_S) == (1.0, 1.0, 1.0, 0.1)
    assert (angle.ENGAGE_ACCEPT_HANDS_S, angle.TRACK_FAULT_STANDBY_S) == (3.0, 0.3)

  @pytest.mark.parametrize("expected", [True, False])
  def test_a_track_fault_that_survives_standby_is_permanent(self, expected):
    # build 0x10's second TRACK_FAULT of a power cycle: FAULT, ARMED 0 and REASON 15 stay through the STANDBY that follows.
    # TRACK_FAULT_STANDBY_S of it on fresh frames while the stream is expected (STANDBY reaching the EPS): steerFaultPermanent,
    # never ready again, not even after a new run. With the stream not expected the STANDBY never reached it: nothing
    r = Run(build=angle.BUILD_16)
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
    r = Run(build=angle.BUILD_16)
    r.fb.set_stream_expected(True)
    n = round(angle.TRACK_FAULT_STANDBY_S / 0.01)
    for _ in range(2):
      for _ in range(n - 1):
        r.step(lat_active=False, reason=Reason.TRACK_FAULT, fault=True, armed=False)
      r.step(lat_active=False, reason=Reason.NO_REQUEST)
      assert not r.fb.permanent_fault and not r.fb.track_fault_stuck

  def test_older_pairs_never_hold_a_track_fault(self):
    # REASON 15 does not exist before revision 2.8; the rule is the thin path's
    r = Run(build=angle.BUILD_13)
    r.fb.set_stream_expected(True)
    for _ in range(100):
      r.step(lat_active=False, reason=Reason.TRACK_FAULT, fault=True, armed=False)
    assert not r.fb.track_fault_stuck

  def test_a_lost_speed_page_is_a_timeout_after_ten_periods(self):
    # the last SPEED page stands (DRIVE goes on) until SPEED_PAGE_TIMEOUT_S, then the message timeout: no window in which
    # DRIVE is refused with nothing shown. Bounded: a timeout that never comes fails here, it does not hang
    fb = _ready_fb(build=angle.BUILD_16)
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
    fb = _ready_fb(build=angle.BUILD_16)
    fb.set_stream_expected(False)
    for _ in range(3000):
      _feed(fb, [], with_sas=True)
      assert not fb.timed_out and not fb.monitor_blocked
    fb.set_stream_expected(True)
    t = fb.now_ns
    for _ in range(9):
      _feed(fb, [], with_sas=True)
      fb.set_stream_expected(True)
      assert not fb.monitor_blocked
    for _ in range(3):
      _feed(fb, [], with_sas=True)
    assert fb.monitor_cause == angle.Cause.NO_TELEMETRY and (fb.now_ns - t) * 1e-9 <= 0.13
    # a run's frames again: not timed out
    _feed(fb, [(angle.FB_FAST_ADDR, fast(0))])
    assert not fb.timed_out

  def test_a_closing_frame_ends_the_stream_while_expected(self):
    # a call gap or a stock period while openpilot owns the EPS and the gate is open: the run's closing frame (ARMED 0),
    # then silence until the next run. Not a timeout, however long
    fb = _ready_fb(build=angle.BUILD_16)
    fb.set_stream_expected(True)
    _feed(fb, [(angle.FB_FAST_ADDR, fast(3, Reason.STOCK_INHIBIT, armed=False))])
    for _ in range(300):
      _feed(fb, [])
      assert not fb.timed_out and not fb.monitor_blocked

  @pytest.mark.parametrize("reason", [Reason.ANGLE_INVALID, Reason.STEERING, Reason.AUTHORITY_ZERO])
  def test_engage_only_on_no_request(self, reason):
    # STANDBY held, then a frame with any reason but NO_REQUEST (the EPS ready, ARMED and REF_LATCHED): no DRIVE on it
    r = Run(build=angle.BUILD_16)
    for _ in range(angle.STANDBY_HOLD_FRAMES):
      assert r.step(desired=2.)[0] == angle.MODE_STANDBY
    assert r.fb.ready and r.step(desired=2., reason=reason)[0] == angle.MODE_STANDBY
    assert r.step(desired=2., reason=Reason.NO_REQUEST)[0] == angle.MODE_STANDBY   # the hold starts over
    for _ in range(angle.STANDBY_HOLD_FRAMES):
      mode = r.step(desired=2.)[0]
    assert mode == angle.MODE_DRIVE

  def test_the_accept_fault_holds_until_a_new_run(self):
    fb = _ready_fb(build=angle.BUILD_16)
    fb.accept_used = fb.accept_latched = True
    c = 3
    for _ in range(300):   # 3 s: no hold that runs out
      _feed(fb, [(angle.FB_FAST_ADDR, fast(c))])
      c = angle.next_counter(c)
      assert fb.monitor_cause == angle.Cause.NOT_RUNNING and not fb.steerable
    _feed(fb, [(angle.FB_SLOW_ADDR, slow(0, build=angle.BUILD_16)), (angle.FB_FAST_ADDR, fast(0))])
    assert not fb.accept_latched and not fb.accept_used and fb.monitor_cause is None

  def test_reason_7_is_not_a_fault(self):
    fb = _ready_fb(build=angle.BUILD_16)
    _feed(fb, [(angle.FB_FAST_ADDR, fast(3, Reason.AUTHORITY_ZERO))])
    assert fb.steerable and not fb.monitor_blocked and fb.fault_ns is None

  def test_older_pairs_keep_their_checks(self):
    fb = _ready_fb(build=angle.BUILD_13)
    assert not fb.thin and fb.ref.offset == 0.
    fb = _ready_fb(build=angle.BUILD_16)
    _feed(fb, [(angle.FB_FAST_ADDR, fast(3, Reason.TRACK_FAULT, fault=True, armed=False))])
    assert fb.cause == angle.Cause.EPS_FAULT


class TestBuildCause:
  """Rev 2.4 item 7e: an older and a newer EPS build name different causes (which side needs updating)."""

  @pytest.mark.parametrize("build,cause", [(angle.BUILD_IDS[0] - 1, angle.Cause.BUILD_OLD), (0x01, angle.Cause.BUILD_OLD),
                                           (angle.BUILD_IDS[-1] + 1, angle.Cause.BUILD_NEW), (0xFF, angle.Cause.BUILD_NEW)])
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
    fb.add_frame(angle.FB_SLOW_ADDR, slow(0, layout=angle.LAYOUT_VERSION + 1, build=angle.BUILD_IDS[-1] + 1))
    assert fb.cause == angle.Cause.BUILD

  def test_build_list(self):
    # the builds of the accepted pairs, oldest first: 0x0A revision 2.5.3 and 0x0C revision 2.6.x
    assert angle.BUILD_IDS == (0x0A, 0x0C, 0x0D, 0x10)

  def test_build_between_the_listed_ones(self):
    # 0x0B (revision 2.5.4, dropped 2026-12-08) is neither older nor newer than this side: the plain build cause
    fb = AngleFeedback()
    fb.add_frame(angle.FB_SLOW_ADDR, slow(0, build=0x0B, payload=[0x0B, *(0xF272).to_bytes(2, "big")]))
    assert fb.cause == angle.Cause.BUILD and fb.permanent_fault and not fb.ready

  @pytest.mark.parametrize("build", angle.BUILD_IDS)
  def test_listed_build_is_accepted(self, build):
    # a run whose every IDENT page shows this build is ready, with no build cause
    fb = _ready_fb(build=build)
    assert not fb.build_bad and fb.build_ok and fb.bad_build is None and fb.cause == angle.Cause.NONE
    _feed(fb, [(angle.FB_SLOW_ADDR, slow(3, build=build)), (angle.FB_FAST_ADDR, fast(3))])
    assert fb.ready and not fb.permanent_fault and fb.slow["build"] == build


class TestEngageFade:
  """Rev 2.4 item 7b: the plan is blended in from the wheel after DRIVE starts (fade24.py), since 2026-12-10 over a time
  sized by the gap between them at engage (angle_legacy.engage_fade_s), ENGAGE_FADE_S at most."""

  def test_fade_profile(self):
    r = Run()
    for _ in range(angle.STANDBY_HOLD_FRAMES):
      r.step(wheel=2.)
    first = r.step(wheel=2., desired=8.)
    assert first == (angle.MODE_DRIVE, 20)   # the first DRIVE target is the wheel, as before
    targets = [r.step(wheel=2., desired=8., reason=Reason.STEERING, theta_deg=2., running=True, u=100.)[1] / 10.
               for _ in range(200)]
    # 6 deg at 20 m/s is 0.69 m/s^2: 0.86 s of the 1.25
    assert r.s.fade_s == pytest.approx(angle_legacy.engage_fade_s(6., 20.)) == pytest.approx(0.859, abs=0.005)
    n = round(r.s.fade_s * 100)
    for i in (10, n // 4, n // 2, 3 * n // 4):
      want = 2. + angle_legacy.smoothstep((i + 1) / n) * 6.
      assert abs(targets[i] - want) <= 0.1, (i, targets[i], want)
    assert all(abs(t - 8.) <= 0.05 for t in targets[n + 5:])
    # monotone, no overshoot
    assert all(b >= a for a, b in zip(targets, targets[1:], strict=False)) and max(targets) <= 8.

  def test_smoothstep(self):
    assert angle_legacy.smoothstep(-1.) == 0. and angle_legacy.smoothstep(0.) == 0. and angle_legacy.smoothstep(1.) == 1. and angle_legacy.smoothstep(2.) == 1.
    assert angle_legacy.smoothstep(0.5) == 0.5


class TestEngageFadeSize:
  """2026-12-10: the fade lasts as long as the gap between the plan and the wheel needs: peak lateral jerk of the blend at
  or under 1.2 m/s^3 (the full fade's figure on a 1.0 m/s^2 gap) and peak wheel rate at or under 120 deg/s (the full
  fade's on 100 deg), sized again every frame because controlsd is still ramping the plan when DRIVE starts."""

  def test_size(self):
    assert (angle_legacy.ENGAGE_FADE_S, angle_legacy.ENGAGE_FADE_ACCEL, angle_legacy.ENGAGE_FADE_RATE, angle_legacy.ENGAGE_FADE_MIN_S) == (1.25, 1.0, 120., 0.1)
    # the wheel on the plan, or a gap that is nothing at the speed: the shortest
    assert angle_legacy.engage_fade_s(0., 30.) == 0.1 and angle_legacy.engage_fade_s(2., 10.) == 0.1
    # 6 deg at 20 m/s is 0.69 m/s^2; 40 deg at walking pace is nothing in accel and 0.5 s at 120 deg/s
    assert angle_legacy.engage_fade_s(6., 20.) == pytest.approx(0.86, abs=0.01)
    assert angle_legacy.engage_fade_s(40., 1.5) == angle_legacy.engage_fade_s(-40., 1.5) == pytest.approx(0.5)
    # 1.0 m/s^2 or 100 deg and more: the full fade, as before
    assert angle_legacy.engage_fade_s(10., 30.) == angle_legacy.engage_fade_s(-10., 30.) == 1.25
    assert angle_legacy.engage_fade_s(100., 1.) == angle_legacy.engage_fade_s(300., 2.8) == 1.25
    # nothing to size from: the full fade
    fade_s = angle_legacy.engage_fade_s
    assert fade_s(float("nan"), 10.) == fade_s(5., float("nan")) == fade_s(float("inf"), 10.) == 1.25

  @staticmethod
  def _engage(v, gap_deg, plan_rate_deg_s=None, wheel=0., frames=400):
    """latActive from frame 0, the EPS following the target. The plan is gap_deg from the wheel at once (a hand-back), or
    ramps there from the wheel at plan_rate_deg_s as controlsd's clip_curvature does on a fresh engage. Returns the
    sender and the DRIVE targets (deg)."""
    r, th, desired, out = Run(), wheel, wheel, []
    for _ in range(frames):
      if plan_rate_deg_s is None:
        desired = wheel + gap_deg
      else:
        desired = wheel + float(np.clip(desired - wheel + np.sign(gap_deg) * plan_rate_deg_s * 0.01, -abs(gap_deg), abs(gap_deg)))
      kw = {"reason": Reason.STEERING, "running": True, "u": 100.} if r.s.drive else {}
      mode, tgt = r.step(wheel=th, desired=desired, v=v, theta_deg=th, **kw)
      th = tgt / 10.
      if mode == angle.MODE_DRIVE:
        out.append(th)
    assert len(out) > frames - 10
    return r, out

  @staticmethod
  def _peak_jerk(out, v, wheel=0.):
    a = [angle_legacy.gap_accel(x - wheel, v) for x in out]
    return max(abs(a[k + 10] - a[k]) for k in range(len(a) - 10)) / 0.1

  @pytest.mark.parametrize("v", [10., 20., 30.])
  @pytest.mark.parametrize("accel", [0.3, 0.5, 1.0])
  def test_fresh_engage_with_the_plan_still_ramping(self, v, accel):
    # controlsd ramps its curvature from the measured one at 5 m/s^3, so the gap on the first DRIVE frame is 0.3 m/s^2 at
    # most whatever the plan is. Sized once there, a 1.0 m/s^2 gap got 0.375 s and 3.4-4.1 m/s^3 (review 2026-12-10)
    gap = angle_legacy.accel_angle_deg(accel, v)
    r, out = self._engage(v, gap, plan_rate_deg_s=angle_legacy.accel_angle_deg(5., v))
    assert self._peak_jerk(out, v) <= 1.3
    assert r.s.fade_s == pytest.approx(1.25 * accel, abs=0.03)
    # on the plan (THETA's frame: plus the reference offset estimate, which moves a little with the wheel), no overshoot
    assert out[-1] == pytest.approx(gap + r.fb.meas_offset, abs=0.1) and max(out) <= out[-1] + 0.15

  @pytest.mark.parametrize("v", [10., 20., 30.])
  @pytest.mark.parametrize("accel,fade", [(0.3, 0.375), (0.5, 0.625), (1.0, 1.25)])
  def test_hand_back_with_the_plan_there_already(self, v, accel, fade):
    r, out = self._engage(v, angle_legacy.accel_angle_deg(accel, v))
    assert self._peak_jerk(out, v) <= 1.3 and r.s.fade_s == pytest.approx(fade, abs=0.02)

  @pytest.mark.parametrize("v", [0.5, 1., 2., 2.8, 5.])
  def test_parking_speed_wheel_rate(self, v):
    # the wheel 100 deg from the plan at a crawl: 120 deg/s at the peak, as under the fixed 1.25 s (the accel term alone
    # gave 0.1-0.33 s and the 250 deg/s cap)
    r, out = self._engage(v, -95., wheel=100.)
    assert max(abs(b - a) for a, b in zip(out, out[1:], strict=False)) / 0.01 <= 121.
    assert out[-1] == pytest.approx(5., abs=0.1)
    # 20 deg: 0.25 s
    r, out = self._engage(v, 20.)
    assert r.s.fade_s == pytest.approx(0.25, abs=0.02 if v < 5. else 0.2)
    assert max(abs(b - a) for a, b in zip(out, out[1:], strict=False)) / 0.01 <= 121.

  def test_wheel_on_the_plan_is_not_held_back(self):
    # a pull-away on a straight, a hand-back with the wheel where the plan is: on the plan a tenth of a second later
    r, out = self._engage(25., 0.3)
    assert r.s.fade_s == 0.1 and abs(out[12] - 0.3) <= 0.05

class TestLowSpeedPlan:
  """2026-12-10: the optional bound on the plan below modeld's 2.5 m/s floor (angle_legacy.LowSpeedPlan), off by default."""

  def test_off_by_default(self):
    assert angle_legacy.LOW_SPEED_HOLD is False and AngleSender().low_speed_hold is False
    assert (angle_legacy.LOW_SPEED_FLOOR, angle_legacy.LOW_SPEED_V_MIN, angle_legacy.LOW_SPEED_DECAY_S) == (2.5, 0.3, 1.5)

  @staticmethod
  def _slow(p, v0=3., v1=0.5, n=100, held=-140., accel_plan=-140.):
    """The speed falls v0 -> v1 over n frames with the model's accel unchanged: the plan shrinks by (v / 2.5)^2 under the floor."""
    for i in range(n + 1):
      v = v0 + (v1 - v0) * i / n
      held = p.update(held, accel_plan * (min(v, 2.5) / 2.5) ** 2, v)
    return held

  def test_passes_everything_but_the_floor(self):
    p = angle_legacy.LowSpeedPlan()
    assert p.update(-140., -100., 2.5) == -100. and p.update(-140., -100., 9.) == -100.   # at and above the floor
    self._slow(p)
    assert p.gain > 5.
    assert p.update(-140., -150., 0.5) == -150. and p.update(0., 30., 0.5) == 30.          # away from centre
    assert p.update(-140., 5., 0.5) == 5. and p.update(140., -0.1, 0.5) == -0.1            # the other side
    assert p.update(-140., 0., 0.5) == 0.                                                  # a plan at zero
    for v in (2.5, 3., 30.):
      assert angle_legacy.LowSpeedPlan().update(100., 40., v) == 40.

  def test_stop_in_a_turn(self):
    # 1 s from 3 to 0.5 m/s: the plan went from -140 to -5.6 deg; the bound gave up 1 - exp(-0.8 / 1.5) of it at most
    p = angle_legacy.LowSpeedPlan()
    held = self._slow(p)
    assert -140. <= held <= -75.
    # the rest goes the same way at that speed: a third of the way back to the plan every 1.5 s x ln(1.5)
    for _ in range(300):
      held = p.update(held, -5.6, 0.5)
    assert -25. <= held <= -5.6
    for _ in range(600):
      held = p.update(held, -5.6, 0.5)
    assert held == pytest.approx(-5.6, abs=0.5) and p.gain < 1.1

  def test_steady_speed_never_holds(self):
    # the review's case: 1 m/s, a plan of 6 deg with a 0.25 s excursion to 40. The one-sided hold left 37.5 deg for good
    for v in (0.5, 1., 2.):
      p, held = angle_legacy.LowSpeedPlan(), 6.
      for i in range(400):
        held = p.update(held, 40. if 100 <= i < 125 else 6., v)
        assert held == (40. if 100 <= i < 125 else 6.)

  def test_speed_rising_gives_the_gain_back(self):
    p = angle_legacy.LowSpeedPlan()
    self._slow(p)
    p.update(-140., -140., 2.5)
    assert p.gain == 1.

  def test_gain_is_bounded(self):
    p = angle_legacy.LowSpeedPlan()
    self._slow(p, v0=3., v1=0., n=30)
    assert 1. <= p.gain <= (2.5 / 0.3) ** 2

  @pytest.mark.parametrize("held,plan,v", [(100., float("nan"), 1.), (100., 5., float("nan")), (float("nan"), 5., 1.),
                                            (100., float("inf"), 1.), (100., 5., float("-inf"))])
  def test_non_finite_input_is_the_plan(self, held, plan, v):
    p = angle_legacy.LowSpeedPlan()
    self._slow(p)
    out = p.update(held, plan, v)
    assert out == plan or (math.isnan(out) and math.isnan(plan))
    assert p.gain == 1. and p.factor is None

  def test_negative_speed_is_the_lowest(self):
    p = angle_legacy.LowSpeedPlan()
    assert p.update(100., 5., -3.) == 5. and p.factor == pytest.approx((0.3 / 2.5) ** 2)

  @staticmethod
  def _sender_stop(hold, wheel=-140., frames=100, monkeypatch=None):
    r = Run()
    r.s.low_speed_hold = hold
    packer = CANPacker("mazda_2017")
    for _ in range(angle.STANDBY_HOLD_FRAMES + 1):
      r.step(wheel=wheel, desired=wheel, v=4., theta_deg=wheel)
    assert r.s.drive
    th, out = wheel, []
    for i in range(frames):
      v = 4. - 3.6 * i / frames
      plan = wheel * (min(v, 2.5) / 2.5) ** 2
      mode, tgt = r.step(wheel=th, desired=plan, v=v, theta_deg=th, reason=Reason.STEERING, running=True, u=-100.)
      r.s.check_wire(r.fb, mazdacan.create_angle_control(packer, i, mode, tgt)[1])
      out.append((mode, tgt / 10., plan, v))
      th = tgt / 10.
    return r, out

  def test_sender_off_follows_the_plan(self):
    # the default, as every other angle car: the plan as it comes
    r, out = self._sender_stop(False)
    assert all(m == angle.MODE_DRIVE for m, *_ in out) and r.fb.sender_check.trips == 0
    assert out[-1][1] == pytest.approx(out[-1][2], abs=2.5) and out[-1][1] > -10.

  def test_sender_on_resists_the_collapse(self):
    r, out = self._sender_stop(True)
    assert all(m == angle.MODE_DRIVE for m, *_ in out)
    assert out[-1][2] > -5. and out[-1][1] < -75.
    # the held target is the plan the sender follows: its own check does not call it stuck
    assert r.fb.sender_check.trips == 0 and r.s.track_trips == 0

  def test_sender_on_starts_over_under_the_drivers_hand(self):
    # AUTHORITY_ZERO while slowing: nothing is carried into the release, the plan goes out as it comes
    r = Run()
    r.s.low_speed_hold = True
    for _ in range(angle.STANDBY_HOLD_FRAMES + 1):
      r.step(wheel=-100., desired=-100., v=3., theta_deg=-100.)
    for i in range(100):
      v = 3. - 0.02 * i
      r.step(wheel=-100., desired=-100. * (min(v, 2.5) / 2.5) ** 2, v=v, theta_deg=-100., reason=Reason.AUTHORITY_ZERO, running=True)
    assert r.s.resyncing and r.s.low_speed.gain == 1. and r.s.plan_deg == pytest.approx(-100. * (1.02 / 2.5) ** 2)

DRIVE3 = json.load(open(os.path.join(os.path.dirname(__file__), "mazda_angle_drive3_windows.json")))


def _head_tracking(u, err, n=6000):
  """The tracking rule before the unwind excuse (HEAD of 2026-12-09), for the bounds below: first trip time or None."""
  frames = wrong = 0
  for i in range(n):
    e, x = err(i), float(u(i))
    against = x != 0 and (x > 0) != (e > 0)
    frames = frames + 1 if abs(e) > angle_legacy.TRACK_A + angle_legacy.TRACK_B * abs(e) and (abs(x) < angle_legacy.TRACK_U or against) else 0
    wrong = wrong + 1 if abs(e) > angle_legacy.TRACK_WRONG_A and against else 0
    if frames >= 150 or wrong >= 50:
      return i / 100.
  return None


@pytest.mark.usefixtures("no_plausibility")
class TestTrackingUnwind:
  """2026-12-10: an output left on the old side when the target crossed the wheel, and coming off at the stock slew, is not
  a wrong output (TRACK_UNWIND_*; drive3_plans MONITORS_REPORT). Nothing else is excused (review of the same day)."""

  LEAD = 30   # frames with the output pushing the right way before the error changes side

  @staticmethod
  def _first(u, err=20., n=6000):
    """err and u by frame (err a number: constant). First trip time (s) and the monitor."""
    m = angle_legacy.TrackingMonitor()
    for i in range(n):
      e = err(i) if callable(err) else err
      if m.update(True, e, 0., float(u(i))):
        return i / 100., m
    return None, m

  def _crossing(self, u_after, n=6000):
    """The logged shape: the output large and right, then the target crosses the wheel (the error changes side) and
    u_after(k) is the output k frames after. Trip time from the crossing."""
    t, m = self._first(lambda i: -1240. if i < self.LEAD else u_after(i - self.LEAD), lambda i: -20. if i < self.LEAD else 20., n)
    return None if t is None else round(t - self.LEAD / 100., 2), m

  def test_constants(self):
    # 40 counts per 100 ms is 43 % of the stock slew (92 per 100 ms on the three angle drives); 1240 counts take 1.35 s
    assert (angle_legacy.TRACK_UNWIND_WIN_S, angle_legacy.TRACK_UNWIND_MIN, angle_legacy.TRACK_UNWIND_MAX_S) == (0.1, 40, 1.6)
    assert (angle_legacy.TRACK_WRONG_A, angle_legacy.TRACK_WRONG_S, angle_legacy.TRACK_TRIP_S) == (8.0, 0.5, 1.5)

  @pytest.mark.parametrize("name,u,trip", [
    ("unwinds at the slew, then pushes the right way", lambda k: min(-1240 + 9.2 * k, 600), None),
    ("held 0.6 s, then unwinds", lambda k: -1240 if k < 60 else min(-1240 + 9.2 * (k - 60), 600), 0.5),
    ("stays", lambda k: -1240., 0.5),
  ])
  def test_an_error_of_exactly_zero_on_the_crossing_frame_is_a_crossing(self, name, u, trip):
    # the target passes the wheel with one frame at 0.0 between the sides (0.1 deg targets against a still wheel do
    # that): the spell of output on the old side begins on that frame and is the same spell as without it. Before, it
    # was never excusable and an output coming off at the slew tripped the wrong tier 0.5 s later
    lead = self.LEAD
    t, m = self._first(lambda i: -1240. if i < lead else u(i - lead), lambda i: -20. if i < lead else 0. if i == lead else 20.)
    assert (None if t is None else round(t - lead / 100., 2)) == trip, name
    assert m.excusable
    # the same from the other side, and with the right-way output going on through the zero frame (the spell begins on
    # the frame after it: the error before the zero is what it is compared with)
    t, m = self._first(lambda i: 1240. if i < lead else -u(i - lead), lambda i: 20. if i < lead else 0. if i == lead else -20.)
    assert (None if t is None else round(t - lead / 100., 2)) == trip and m.excusable, name
    t, m = self._first(lambda i: -1240. if i <= lead else u(i - lead - 1), lambda i: -20. if i < lead - 1 else 0. if i < lead else 20.)
    assert m.excusable and (t is None) == (trip is None), name
    # and an error that only touches zero from the side the output is against is no crossing
    t, m = self._first(lambda i: -1240., lambda i: 0. if i == lead else 20.)
    assert not m.excusable and t == pytest.approx((lead + 1 + 49) / 100.)
    # nor is a crossing with no output before it: an output that appears on the wrong side is not one that stayed,
    # however fast it then comes off, through a zero frame or not
    for zero in (False, True):
      t, m = self._first(lambda i: 0. if i <= lead else min(-1240. + 9.2 * (i - lead - 1), 0.),
                         lambda i, zero=zero: -20. if i < lead else 0. if zero and i == lead else 20.)
      assert not m.excusable and t == pytest.approx((lead + 1 + 49) / 100.)

  @staticmethod
  def _lagging(u, wheel_rate, target_rate=-40., lag=12., n=500, target=400.):
    """A slow unwind: the target falls at target_rate (deg/s), the wheel behind it by lag and moving at wheel_rate(k), the
    output u(k) outward (against the error). First trip (frame) and the monitor."""
    m = angle_legacy.TrackingMonitor()
    th = target + lag
    for k in range(n):
      th += (wheel_rate(k) if callable(wheel_rate) else wheel_rate) / 100.
      if m.update(True, target + target_rate * k / 100., th, float(u(k) if callable(u) else u)):
        return k, m
    return None, m

  @pytest.mark.skipif(not os.path.isfile(os.path.join(SPEC27, "consts.py")), reason="the revision 2.7 trial spec is not beside this repo")
  def test_stock_ceiling_is_the_roms_table(self):
    # STOCK_CEILING: the spec's reading of the EPS's own limit table, in 0x241 counts (0.7217 per output unit)
    import importlib.util
    s = importlib.util.spec_from_file_location("consts27", os.path.join(SPEC27, "consts.py"))
    assert s is not None and s.loader is not None
    C = importlib.util.module_from_spec(s)
    s.loader.exec_module(C)
    n = len(angle_legacy.STOCK_CEILING)
    assert tuple(a / 2 for a in C.STOCK_LIM_AXIS[:n]) == angle_legacy.STOCK_CEILING_KPH and len(set(C.STOCK_LIM_VALS[n - 1:])) == 1
    assert tuple(float(round(x * 0.7217)) for x in C.STOCK_LIM_VALS[:n]) == angle_legacy.STOCK_CEILING
    for kph in (0, 10, 15, 20, 21, 25, 30, 35, 40, 45, 50, 80, 130):
      assert angle_legacy.stock_ceiling(kph / 3.6) == pytest.approx(C.stock_limit(2 * kph) * 0.7217, abs=1.)

  @pytest.mark.parametrize("window", DRIVE3["tracking"], ids=lambda w: f"t{w['t_end']}")
  def test_logged_trips_were_unwinding(self, window):
    # route 0000016a t=121.73 and 339.65 s: the rule before the excuse trips on the window's last frame, this one does not
    m = angle_legacy.TrackingMonitor()
    run = worst = 0
    for tgt, th, u in zip(window["target"], window["theta"], window["u"], strict=True):
      assert not m.update(True, tgt, th, u)
      err = tgt - th
      run = run + 1 if abs(err) > angle_legacy.TRACK_WRONG_A and u != 0 and (u > 0) != (err > 0) else 0
      worst = max(worst, run)
    assert worst >= round(angle_legacy.TRACK_WRONG_S * 100) - 1
    assert m.excusable and m.wrong_frames <= 10 and m.unwind_frames >= 40

  @pytest.mark.parametrize("name,u,trip", [
    ("unwinds at the slew, then pushes the right way", lambda k: min(-1240 + 9.2 * k, 600), None),
    ("unwinds at the slew, then dead", lambda k: min(-1240 + 9.2 * k, 0), 2.74),
    ("unwinds at 30 % of the slew", lambda k: min(-1240 + 2.8 * k, 0), 0.49),
    ("held 0.4 s, then unwinds and pushes", lambda k: -1240 if k < 40 else min(-1240 + 9.2 * (k - 40), 600), None),
    ("held 0.6 s, then unwinds", lambda k: -1240 if k < 60 else min(-1240 + 9.2 * (k - 60), 600), 0.49),
    ("stays", lambda k: -1240., 0.49),
    ("unwinds half way and stays", lambda k: min(-1240 + 9.2 * k, -600), 1.15),
  ])
  def test_after_the_target_crosses_the_wheel(self, name, u, trip):
    t, _ = self._crossing(u)
    assert t == trip, name

  @pytest.mark.parametrize("name,u,err", [
    ("constant against the error", lambda k: -300., 20.),
    ("dead", lambda k: 0., 20.),
    # the same unwinding output with no crossing before it: against the error when counting starts, or gone there by itself
    ("unwinding from the first counted frame", lambda k: min(-1240 + 9.2 * k, 600), 20.),
    ("jumps to the wrong side and unwinds", lambda k: 300. if k < 30 else min(-1240 + 9.2 * (k - 30), 600), 20.),
    ("monotone decay from the rail at 420 counts/s", lambda k: min(-2047 + 4.2 * k, 0), 20.),
    # the review's cases: a sawtooth of any period (each fall used to be a fresh excuse: 6.89 s at 1.7 s, 23.89 s on the
    # stuck tier) and an oscillation in antiphase with the error (never tripped)
    *[(f"sawtooth, period {p / 100} s", lambda k, p=p: -(600 + 4.5 * p) + 4.5 * (k % p), 20.) for p in (11, 20, 40, 80, 170)],
    *[(f"sawtooth, period {p / 100} s, stuck tier", lambda k, p=p: -(600 + 4.5 * p) + 4.5 * (k % p), 6.) for p in (20, 170)],
    *[(f"wrong-side sine {f} Hz", lambda k, f=f: -(700 + 500 * math.sin(2 * math.pi * f * k / 100)), 20.) for f in (0.5, 1, 2, 3)],
    ("noise on the wrong side", lambda k: -(800 + 300 * math.sin(12.9898 * k) * math.cos(78.233 * k)), 20.),
    ("antiphase oscillation 0.5 Hz", lambda k: -900 * math.sin(2 * math.pi * k / 200), lambda k: 20 * math.sin(2 * math.pi * k / 200)),
    ("antiphase oscillation 0.3 Hz", lambda k: -1500 * math.sin(2 * math.pi * k / 333), lambda k: 20 * math.sin(2 * math.pi * k / 333)),
    ("antiphase oscillation 1 Hz", lambda k: -900 * math.sin(2 * math.pi * k / 100), lambda k: 20 * math.sin(2 * math.pi * k / 100)),
    ("antiphase square 1 Hz", lambda k: -500. if (k // 50) % 2 == 0 else 500., lambda k: 20. if (k // 50) % 2 == 0 else -20.),
  ])
  def test_never_slower_than_before_the_excuse(self, name, u, err):
    head = _head_tracking(u, err if callable(err) else (lambda k: err))
    t, m = self._first(u, err)
    assert t == head, name
    assert m.unwind_frames == 0

  def test_pinned_times_of_the_reviews_cases(self):
    # the numbers themselves, not only equality with the old rule
    saw = lambda k: -(600 + 4.5 * 170) + 4.5 * (k % 170)   # noqa: E731
    assert self._first(saw)[0] == 0.49 and self._first(saw, err=6.)[0] == 1.49
    assert self._first(lambda k: -900 * math.sin(2 * math.pi * k / 200), lambda k: 20 * math.sin(2 * math.pi * k / 200))[0] == 0.63
    assert self._first(lambda k: -300.)[0] == 0.49 and self._first(lambda k: 0.)[0] == 1.49

  def test_one_budget_per_spell(self):
    # after a crossing, a sawtooth that never reaches zero: its falls are excused out of the one budget of the spell
    # (TRACK_UNWIND_MAX_S), the frames between them count and are not cleared. Each fall used to be a fresh excuse
    t, m = self._crossing(lambda k: -1240 + 9.2 * (k % 76))
    assert t is not None and t <= angle_legacy.TRACK_UNWIND_MAX_S + angle_legacy.TRACK_WRONG_S
    # an output shrinking just fast enough from far away: TRACK_UNWIND_MAX_S of excuse in the spell, then it counts
    t, m = self._crossing(lambda k: -100000. + 4.5 * k)
    assert t == pytest.approx(0.1 + angle_legacy.TRACK_UNWIND_MAX_S + angle_legacy.TRACK_WRONG_S - 0.1, abs=0.03)
    assert m.unwind_frames == round(angle_legacy.TRACK_UNWIND_MAX_S * 100)
    # in bursts: the budget is the spell's, not the burst's (0.4 s excused, 0.1 s not, over and over)
    t, m = self._crossing(lambda k: -100000. + 4.5 * k if k % 50 < 40 else -100000. + 4.5 * (k - k % 50 + 40))
    assert t is not None and t <= 0.1 + angle_legacy.TRACK_UNWIND_MAX_S + 5 * angle_legacy.TRACK_WRONG_S

  def test_light_hand_in_a_crossing_spell(self):
    # route 00000156 t=114 s: after the crossing the output stays pinned 0.45 s before it comes off, with 15-18 counts of
    # driver torque. Those frames are excused out of the spell's budget; without the hand, or without a crossing, they count
    def run(hand, crossing, n=400):
      m = angle_legacy.TrackingMonitor()
      for i in range(n):
        e = -20. if crossing and i < 30 else 20.
        u = -1240. if i < 30 + 55 else min(-1240. + 9.2 * (i - 85), 600.)
        if m.update(True, e, 0., u, hand and i >= 30):
          return i / 100.
      return None
    assert run(True, True) is None
    assert run(False, True) == 0.79 and run(True, False) == 0.49
    # and a hand never buys more than the budget: an output that stays trips TRACK_UNWIND_MAX_S + TRACK_WRONG_S after the crossing
    m = angle_legacy.TrackingMonitor()
    trips = [m.update(True, -20. if i < 30 else 20., 0., -1240., i >= 30) for i in range(400)]
    assert trips.index(True) == 30 + 160 + 49

  def test_budget_returns_only_with_a_new_crossing(self):
    def u(k):      # crossing, a full unwind to the right side; later the output goes wrong by itself and unwinds
      return min(-1240 + 9.2 * k, 600) if k < 400 else min(-1240 + 9.2 * (k - 400), 600)
    t, _ = self._crossing(u)
    assert t == 4.49
    # a second crossing (the error back to the first side under an output that stays) is the logged shape again
    m = angle_legacy.TrackingMonitor()
    trips = [m.update(True, e, 0., x) for e, x in
             [(-20., -1240.)] * 30 + [(20., min(-1240 + 9.2 * k, 600)) for k in range(300)] + [(-20., max(600 - 9.2 * k, -600)) for k in range(300)]]
    assert not any(trips)

  def test_sign_symmetric(self):
    for sign in (1, -1):
      m = angle_legacy.TrackingMonitor()
      seq = [(-20., -1240.)] * 30 + [(20., min(-1240 + 9.2 * k, 600)) for k in range(600)]
      assert not any(m.update(True, sign * e, 0., sign * x) for e, x in seq)
      m = angle_legacy.TrackingMonitor()
      assert [m.update(True, sign * 20., 0., sign * -300.) for k in range(60)].index(True) == 49

  def test_unwinding_does_not_clear_the_count(self):
    # after a crossing: 0.3 s held, 0.3 s unwinding, then held again: the 0.3 s before still count (0.5 s held in all)
    def u(k):
      return -1000. if k < 30 else (-1000. + 9.2 * (k - 30) if k < 60 else -724.)
    t, _ = self._crossing(u)
    assert t is not None and 0.75 <= t <= 0.95

  def test_not_counting_resets(self):
    m = angle_legacy.TrackingMonitor()
    for _ in range(30):
      m.update(True, 20., 0., -300.)
    assert m.wrong_frames == 30 and m.against
    m.update(False, 20., 0., -300.)
    assert m.wrong_frames == 0 and m.frames == 0 and len(m.away) == 0 and m.unwind_frames == 0
    assert not m.against and not m.excusable and m.last is None

  def test_sender_keeps_drive_through_an_unwind_and_logs_a_trip(self, monkeypatch):
    logs = []
    monkeypatch.setattr(angle.carlog, "warning", logs.append)
    t = TestTrackingMonitor()

    def wheel(i, tg):   # behind a rising target, then 20 deg past it: the target has crossed the wheel
      return tg - 20. if i < 150 else 45. + 0.1 * (i - 150)
    # the output pushing toward the target, left on the old side at the crossing, coming off at the slew and reversing
    r = t._drive()
    out = t._ramp(r, 500, wheel, lambda i, e: 900. if i < 150 else max(900. - 9.2 * (i - 150), -300.), start=10.)
    assert all(m == angle.MODE_DRIVE for m, _ in out) and r.s.track_trips == 0
    assert not [x for x in logs if isinstance(x, dict) and x.get("event") == "mazdaAngleEpsTracking"]
    # the same with the output held: the 0.5 s tier, and one log line for the trip
    r = t._drive()
    out = t._ramp(r, 500, wheel, lambda i, e: 900., start=10.)
    modes = [m for m, _ in out]
    assert 150 + 48 <= modes.index(angle.MODE_STANDBY) <= 150 + 53 and r.s.track_trips >= 1
    ev = [x for x in logs if isinstance(x, dict) and x.get("event") == "mazdaAngleEpsTracking"]
    assert len(ev) == r.s.track_trips
    assert ev[0]["tier"] == "wrong" and ev[0]["wrong_frames"] == 50 and ev[0]["err_deg"] == pytest.approx(-20., abs=0.5) and ev[0]["lkas_effective"] == 900.

  def test_stuck_tier_is_named(self, monkeypatch):
    logs = []
    monkeypatch.setattr(angle.carlog, "warning", logs.append)
    t = TestTrackingMonitor()
    r = t._drive()
    t._ramp(r, 400, lambda i, tg: 0., lambda i, e: 0.)
    ev = [x for x in logs if isinstance(x, dict) and x.get("event") == "mazdaAngleEpsTracking"]
    assert ev and ev[0]["tier"] == "stuck" and ev[0]["frames"] == 150

class TestHandsOn:
  """2026-12-10 review: steeringPressed is the fast rule now, and it must not be what stops the monitors counting."""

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

  @staticmethod
  def _stuck(blip, period, frames=1500):
    """The review's case: the wheel stuck 20 deg off the target at 20 m/s, the output constant on the wrong side, and
    16 counts of 0x240 for blip frames every period. Returns the first STANDBY (s, cause) and the frames steeringPressed
    (the torque path's 5-frame rule) was set."""
    r, hands, cnt, pressed = Run(), angle.HandsOn(), 0, 0
    for _ in range(angle.STANDBY_HOLD_FRAMES + 1):
      r.step(wheel=0., desired=0., v=20.)
    for i in range(frames):
      tq = 16. if i % period < blip else 0.
      cnt = min(max(cnt + (1 if tq > 15 else -1), 0), 11)
      pressed += cnt > 5
      mode, _ = r.step(wheel=0., desired=20., v=20., theta_deg=0., reason=Reason.STEERING, running=True, u=-300., torque=tq,
                       pressed=hands.update(tq))
      if mode == angle.MODE_STANDBY:
        return (i / 100., r.s.cause), pressed
    return None, pressed

  @pytest.mark.usefixtures("no_plausibility")
  @pytest.mark.parametrize("blip,period", [(0, 100), (6, 95), (6, 50), (10, 95), (30, 95)])
  def test_short_presses_do_not_blind_the_tracking_monitor(self, blip, period):
    # with steeringPressed as the gate none of these ever tripped (15 s); before 2026-12-10 all did at 1.49 s
    trip, pressed = self._stuck(blip, period)
    assert trip == (1.49, angle.Cause.TRACKING)
    assert (pressed > 0) == (blip > 5)

  @pytest.mark.parametrize("blip,period", [(6, 95), (30, 95)])
  def test_nor_the_plausibility_monitor(self, blip, period):
    # the plausibility monitor on its own: |0x240| under 15 counts is its own gate, so it counts between the blips once
    # PLAUS_ENGAGE_S and the hold-off are over, instead of never
    r, hands = Run(), angle.HandsOn()
    for _ in range(angle.STANDBY_HOLD_FRAMES + 1):
      r.step(wheel=0., desired=0., v=20.)
    seen = []
    for i in range(600):
      tq = 16. if i % period < blip else 0.
      r.step(wheel=0., desired=0., v=20., theta_deg=0., reason=Reason.STEERING, running=True, u=10., torque=tq, pressed=hands.update(tq))
      seen.append(r.s.steering_since_ns is not None and r.fb.now_ns - r.s.steering_since_ns >= angle_legacy.TRACK_HOLDOFF_S * 1e9)
    assert all(seen[110:])

  def test_a_real_hand_still_stops_the_count(self):
    trip, _ = self._stuck(1500, 1500, frames=600)
    assert trip is None


R27 = angle.BUILD_13


class TestEpsOwnedOverride:
  """Build 0x0D (revision 2.7): the EPS owns the driver override and reports it on pages LAW and MOTOR. This side decodes
  the report for that pair only, runs no DriverYield for it, and stops its monitors for the driver only while the EPS says
  so AND its own 0x240 bears that out (angle_legacy.EpsHand: the rule and its numbers are at angle_legacy.EPS_HAND_TORQUE);
  steeringPressed and the 0x240 HandsOn state are untouched (stack tests)."""

  def test_listed(self):
    # build 0x10 (revision 2.8) reports the same pages, in its own form (decode_slow rev28)
    assert angle.EPS_OVERRIDE_FIRMWARES == {(0x0D, angle.CAL_ID_R9A), (0x10, angle.CAL_ID_R9B)}
    assert (angle_legacy.DRIVER_PAGE_MAX_AGE_S, angle_legacy.AUTH_FULL, angle.YIELD_DEG) == (0.25, 255, 0.25)
    # the rule's numbers (EpsHand): each is derived from the firmware's own at EPS_HAND_TORQUE
    assert (angle_legacy.EPS_HAND_TORQUE, angle_legacy.EPS_HAND_FRAMES, angle_legacy.EPS_HAND_BRIDGE_S, angle_legacy.EPS_WORD_BRIDGE_S) == (20., 5, 0.35, 0.25)
    assert (angle_legacy.EPS_LATCH_TORQUE, angle_legacy.EPS_LATCH_QUIET_S, angle_legacy.EPS_REPORT_LOST_S,
            angle_legacy.EPS_REPORT_BLOCK_S) == (15., 0.5, 1.0, 1.0)
    assert (angle_legacy.EPS_HANDBACK_BASE_S, angle_legacy.EPS_HANDBACK_MAX_S, angle_legacy.EPS_LEAD_TORQUE,
            angle_legacy.PLAUS_LIMIT_MAX_S) == (1.0, 3.0, 15., 2.)

  def test_decode_matches_the_spec_encoding(self):
    # spec27 frame_slow / wire_hands: page MOTOR byte 6 = SHAPER_CLAMP | HANDS << 1 | DRV_OPPOSE << 3 | DRV_SIGN << 4; page LAW
    # byte 4 AUTH, byte 5 = LAW_LATCHED << 7 | YIELD & 0x7F with YIELD two's complement in 7 bits, 0.25 deg per count
    for hands in range(4):
      for oppose in (False, True):
        for sign in (False, True):
          for clamp in (False, True):
            b6 = int(clamp) | (hands << 1) | (int(oppose) << 3) | (int(sign) << 4)
            d = angle.decode_slow(slow(3, Page.MOTOR, payload=[0x12, 0x34, b6]), rev27=True)
            assert (d["hands"], d["drv_oppose"], d["drv_sign"], d["shaper_clamp"], d["motor"]) == (hands, oppose, sign, clamp, 0x1234)
    for y in range(-63, 64):
      for latched in (False, True):
        d = angle.decode_slow(slow(3, Page.LAW, payload=[200, (int(latched) << 7) | (y & 0x7F), 0xF6]), rev27=True)
        assert (d["authority"], d["law_latched"], d["yield_deg"], d["driver"]) == (200, latched, y * 0.25, -10)
        assert "law_gain" not in d
    assert angle.decode_slow(slow(3, Page.LAW, payload=[0, 0x40, 0]), rev27=True)["yield_deg"] == -16.   # never sent: +-63 saturates

  def test_decode_reads_revision_28s_bits(self):
    # build 0x10, the final contract (0x0F's telemetry). Page MOTOR byte 6: HANDS (bits 2:1) 3 while latched, 0 otherwise; DRV_OPPOSE bit 3;
    # bit 4 (DRV_SIGN before) and bit 5 (AT_LIMIT in the trial) reserved, never decoded; bit 6 ASSIST. Page LAW byte 5:
    # bit 7 LAW_LATCHED, bits 6:0 SEEDS (no YIELD). All of it for logs
    for b6 in range(128):
      d = angle.decode_slow(slow(3, Page.MOTOR, payload=[0, 0, b6]), rev27=True, rev28=True)
      assert {"at_limit", "drv_sign"} & set(d) == set()
      assert (d["hands"], d["drv_oppose"], d["assist"]) == ((b6 >> 1) & 3, bool(b6 & 0x8), bool(b6 & 0x40))
      assert d == angle.decode_slow(slow(3, Page.MOTOR, payload=[0, 0, b6 ^ 0x30]), rev27=True, rev28=True)
    for b5 in range(256):
      d = angle.decode_slow(slow(3, Page.LAW, payload=[200, b5, 0xF6]), rev27=True, rev28=True)
      assert (d["authority"], d["law_latched"], d["seeds"], d["driver"]) == (200, bool(b5 & 0x80), b5 & 0x7F, -10)
      assert "yield_deg" not in d and "law_gain" not in d
    fb = _ready_fb(build=angle.BUILD_16)
    _feed(fb, [(angle.FB_SLOW_ADDR, slow(3, Page.MOTOR, payload=[0, 0, 0x46])), (angle.FB_FAST_ADDR, fast(3))])
    motor = fb.pages[Page.MOTOR]
    assert fb.ready and motor["assist"] and motor["hands"] == 3 and "at_limit" not in motor and "drv_sign" not in motor

  def test_revision_28s_page_cadence(self):
    # spec27 PAGE_SEQ for build 0x10: LOOP, MOTOR, LAW twice, then SPEED and IDENT; no TBAR. SPEED every 96 ms as before
    P = Page
    assert angle.PAGE_CYCLE_REV28 == (P.LOOP, P.MOTOR, P.LAW, P.LOOP, P.MOTOR, P.LAW, P.SPEED, P.IDENT)
    assert angle.PAGE_CYCLE_LAYOUT4 == (P.LOOP, P.MOTOR, P.TBAR, P.LAW, P.LOOP, P.MOTOR, P.SPEED, P.IDENT)
    fw = (angle.BUILD_16, angle.CAL_ID_R9B)
    assert angle.page_cycle(fw) == angle.PAGE_CYCLE_REV28 and angle.page_cycle((0x0D, angle.CAL_ID_R9A)) == angle.PAGE_CYCLE_LAYOUT4
    assert angle.page_period_s(fw, P.SPEED) == pytest.approx(0.096) == angle.page_period_s((0x0C, 0xDAA2), P.SPEED)
    assert angle.page_period_s(fw, P.LAW) == pytest.approx(0.048) and angle.SPEED_PAGE_TIMEOUT_S >= 10 * 0.096
    if os.path.isfile(os.path.join(SPEC27, "consts.py")):
      import re
      with open(os.path.join(SPEC27, "consts.py")) as f:
        src = f.read()
      if int(re.search(r"^BUILD_ID = 0x([0-9A-F]{2})", src, re.M).group(1), 16) == angle.BUILD_16:
        seq = re.search(r"^PAGE_SEQ = \((.*?)\)", src, re.M).group(1)
        assert tuple(P[n.strip()[len("PAGE_"):]] for n in seq.split(",")) == angle.PAGE_CYCLE_REV28

  def test_a_tbar_page_on_revision_28_is_a_protocol_error(self):
    # build 0x10 sends no TBAR page: one is sticky, as any page a firmware does not speak. On the older pairs TBAR is theirs
    fb = _ready_fb(build=angle.BUILD_16)
    _feed(fb, [(angle.FB_SLOW_ADDR, slow(3, Page.TBAR, payload=[0, 0, 5])), (angle.FB_FAST_ADDR, fast(3))])
    assert fb.protocol_bad and fb.permanent_fault and fb.cause == angle.Cause.PROTOCOL and not fb.ready and fb.seeds is None
    fb = _ready_fb(build=angle.BUILD_13)
    _feed(fb, [(angle.FB_SLOW_ADDR, slow(3, Page.TBAR, payload=[0, 0, 5])), (angle.FB_FAST_ADDR, fast(3))])
    assert not fb.protocol_bad and fb.ready and fb.seeds == 5

  def test_revision_28s_seeds_come_on_page_law(self, monkeypatch):
    logs = []
    monkeypatch.setattr(angle.carlog, "info", logs.append)
    fb = _ready_fb(build=angle.BUILD_16)
    for c, b5 in ((3, 0x80 | 4), (4, 5)):
      _feed(fb, [(angle.FB_SLOW_ADDR, slow(c, Page.LAW, payload=[255, b5, 0])), (angle.FB_FAST_ADDR, fast(c))])
    assert fb.seeds == 5 and [x["seeds"] for x in logs if isinstance(x, dict) and x.get("event") == "mazdaAngleEpsSeed"] == [5]

  @pytest.mark.skipif(not os.path.isfile(os.path.join(SPEC27, "angle_ref_mazda.py")), reason="the revision 2.7 trial spec is not beside this repo")
  def test_decode_reads_the_specs_own_frames(self):
    # the trial spec's reference encodes, this side decodes: every field (the yield was taken out: its field reads 0)
    import importlib.util
    import sys
    sys.dont_write_bytecode = True
    sys.path.insert(0, SPEC27)
    try:
      mods = {}
      for name in ("consts", "angle_ref_mazda"):
        s = importlib.util.spec_from_file_location(name, os.path.join(SPEC27, name + ".py"))
        assert s is not None and s.loader is not None
        mods[name] = importlib.util.module_from_spec(s)
        sys.modules[name] = mods[name]
        s.loader.exec_module(mods[name])
      C, R = mods["consts"], mods["angle_ref_mazda"]
      # (the trial spec builds 0x10 now, revision 2.8 round 4's final contract: SEEDS on LAW, HANDS 0 or 3, no DRV_SIGN, ASSIST)
      assert C.BUILD_ID in (angle.BUILD_13, angle.BUILD_16) and C.LAYOUT_VERSION == angle.LAYOUT_VERSION and C.REV27_LAW
      r28 = C.BUILD_ID == angle.BUILD_16
      seeds = 0x1A5   # the seed routine's count: its low 7 bits go out on 2.8's page LAW

      class Wire:   # frame_slow / wire_hands read the state through these; nothing else of the reference runs
        def __init__(self, st, t):
          self.s, self.t, self.cal = st, t, self

        def st(self, k):
          return self.s[k]

        def rd(self, addr, kind):
          if addr == C.DRIVER_T:
            return self.t
          if hasattr(C, "SEED_BASE") and addr == C.SEED_BASE:
            return C.SEED_MAGIC
          if hasattr(C, "SEED_BASE") and addr == C.SEED_BASE + C.SEED_FIELDS["count"][0]:
            return seeds
          if hasattr(C, "SEED_BASE") and addr == C.SEED_BASE + C.SEED_FIELDS["count"][0] + 2:
            return seeds ^ 0xFFFF
          return 0

        def s32(self, k):
          return {"cal_id": angle.CAL_ID_R9A, "h_dmin": 28, "h_n": 12}[k]
        wire_hands = R.AngleRef.wire_hands if hasattr(R, "AngleRef") else None

      ref_cls = next(v for v in vars(R).values() if isinstance(v, type) and hasattr(v, "frame_slow") and hasattr(v, "wire_hands"))
      Wire.wire_hands, Wire.frame_slow = ref_cls.wire_hands, ref_cls.frame_slow
      if hasattr(ref_cls, "seed_count_byte"):
        Wire.seed_count_byte = ref_cls.seed_count_byte
      Q16 = C.Q16
      # t: DRIVER_T (motor sign: t < 0 is a hand pushing op-positive); h: H's count of ticks in a row with the torque over
      # its threshold against the pre-saturation demand (h_ctr; H acts above h_n)
      for latched, hands, t, h, steering, gains in ((0, 0, 0, 0, 1, (Q16, Q16, Q16)), (0, 1, -700, 13, 1, (Q16, Q16, Q16 // 2)),
                                                    (0, 1, 900, 255, 1, (Q16, Q16 // 4, Q16)), (0, 1, -900, 12, 1, (Q16, Q16, 0)),
                                                    (0, 1, -900, 1, 1, (Q16, Q16, 0)), (0, 1, 900, 0, 1, (Q16, Q16, Q16)),
                                                    (0, 1, 900, 40, 0, (Q16, Q16, Q16)), (1, 3, 900, 40, 1, (0, Q16, Q16)),
                                                    (0, 0, 5, 0, 1, (Q16 // 3, Q16, Q16))):
        for tcf in (0, 1, 2, 3):   # revision 2.8's track-check flags: bit 0 ASSIST (bit 1, AT_LIMIT on the wire until 2026-12-10, is not read)
          if r28:
            hands = 3 if latched else 0   # 2.8: HANDS is the latch only
          st = dict(id_flags=0, clamp_flag=0, slot_last=0, law_latched=latched, hands=hands, slot_consumed=0, d_pre=300, steering=steering,
                    h_ctr=h, g_auth=gains[0], gl=gains[1], gh=gains[2], tcf=tcf)
          w = Wire(st, t)
          law = angle.decode_slow(w.frame_slow(3, C.PAGE_LAW), rev27=True, rev28=r28)
          motor = angle.decode_slow(w.frame_slow(4, C.PAGE_MOTOR), rev27=True, rev28=r28)
          assert "at_limit" not in motor
          assert motor["assist"] == bool(r28 and steering and not latched and tcf & 1)
          assert law["authority"] == min(255, min(gains) >> 8) and law["law_latched"] == bool(latched)
          assert motor["hands"] == hands
          # DRV_OPPOSE: H's own input (steering, not latched, more than h_n ticks in a row over H's threshold against the
          # demand), whatever the torque's sign or size on the tick the page is built
          assert motor["drv_oppose"] == bool(steering and not latched and h > 12), (t, h, steering, latched)
          if r28:
            # SEEDS in LAW byte 5 bits 6:0, no YIELD, no DRV_SIGN (its bit reads 0)
            assert law["seeds"] == seeds & 0x7F and "yield_deg" not in law and "drv_sign" not in motor
            assert not w.frame_slow(4, C.PAGE_MOTOR)[6] & 0x30
          else:
            # DRV_SIGN: the hand pushes op-positive
            assert law["yield_deg"] == 0. and motor["drv_sign"] == (t < 0)
    finally:
      sys.path.remove(SPEC27)
      for name in ("consts", "angle_ref_mazda", "cal_sources", "confirmed_cals"):
        sys.modules.pop(name, None)

  def test_older_firmwares_decode_as_before(self):
    # the same bytes on a firmware not listed: LAW_GL where the yield is, no hands fields, nothing paused
    for build in (0x0A, 0x0C):
      fb = _ready_fb(build=build)
      fb.add_frame(angle.FB_SLOW_ADDR, slow(3, Page.LAW, payload=[10, 0x7F, 0]))
      fb.add_frame(angle.FB_SLOW_ADDR, slow(3, Page.MOTOR, payload=[0, 0, 0x1F]))
      assert fb.pages[Page.LAW]["law_gain"] == 0x7F and "yield_deg" not in fb.pages[Page.LAW]
      assert set(fb.pages[Page.MOTOR]) & {"hands", "drv_oppose", "drv_sign"} == set() and fb.pages[Page.MOTOR]["shaper_clamp"]
      assert (fb.hands, fb.yield_deg, fb.authority) == (None, None, None) and not fb.report_unknown

  def _fb(self, law=None, motor=None):
    fb = _ready_fb(build=R27)
    if law is not None:
      fb.add_frame(angle.FB_SLOW_ADDR, slow(3, Page.LAW, payload=law_payload(**law)))
    if motor is not None:
      fb.add_frame(angle.FB_SLOW_ADDR, slow(3, Page.MOTOR, payload=motor_payload(**motor)))
    return fb

  def test_report(self):
    fb = self._fb({"auth": 120, "yield_deg": -3.5}, {"hands": 2, "oppose": True, "sign": True})
    assert (fb.hands, fb.yield_deg, fb.authority) == (2, -3.5, 120)
    assert fb.pages[Page.MOTOR]["drv_oppose"] and fb.pages[Page.MOTOR]["drv_sign"]

  # ---- EpsHand: the EPS's word against this side's own 0x240 ----
  OPP = ({"auth": 0}, {"hands": 1, "oppose": True, "sign": True})   # "the driver, pushing op-positive, is why the gain is down"

  @staticmethod
  def _hand(steps, build=R27, drive=True):
    """steps: (0x240 torque, report or None) per frame, in DRIVE and STEERING. Returns EpsHand's (hold, pause, latch_fault,
    lost) per frame, and the Run."""
    r = Run(build=build)
    for _ in range(angle.STANDBY_HOLD_FRAMES + 1):
      r.step(lat_active=drive)
    for _ in range(50):
      r.step(lat_active=drive, reason=Reason.STEERING if drive else None, running=drive)
    out = []
    for torque, report in steps:
      r.report = report if r.report is not None or build == R27 else None
      latched = report is not None and report[0].get("latched", False)
      r.step(lat_active=drive, reason=(Reason.AUTHORITY_ZERO if latched else Reason.STEERING) if drive else None, running=drive and not latched,
             torque=torque, u=200.)
      h = r.s.eps_hand
      out.append((h.hold, h.pause, h.latch_fault, h.lost))
    return out, r

  def test_a_hold_starts_on_five_frames_never_on_fewer(self):
    out, _ = self._hand([(30., self.OPP)] * 10)
    assert [o[0] for o in out] == [False] * 4 + [True] * 6
    # one sample, two (wheel inertia), four: never a hold, however often and however large
    for n, period in ((1, 2), (1, 90), (2, 5), (2, 120), (4, 5), (4, 40)):
      out, _ = self._hand([(120. if i % period < n else 0., self.OPP) for i in range(600)])
      assert not any(o[0] for o in out), (n, period)

  @pytest.mark.parametrize("torque,report", [
    (19.9, OPP),                                                     # under the firmware's 24 counts less the margin
    (lambda i: 30. if i % 2 else -30., OPP),                         # not one sign
    (-30., OPP),                                                     # not the sign the EPS reports
    (30., ({"auth": 255}, {"hands": 1, "oppose": True, "sign": True})),   # full gain: nothing to excuse
    (30., ({"auth": 0}, {"hands": 3, "sign": True})),                # no DRV_OPPOSE: a gain that is down for another reason
    (30., ({"auth": 0}, {"hands": 1, "oppose": True})),              # DRV_SIGN the other way
    (0., OPP), (16., OPP),                                           # the EPS's word alone, or with hands-off torque
  ])
  def test_no_hold_without_both(self, torque, report):
    tq = torque if callable(torque) else (lambda i: torque)
    out, _ = self._hand([(tq(i), report) for i in range(300)])
    assert not any(o[0] or o[1] for o in out)

  def test_a_hold_bridges_what_the_firmware_does(self):
    # the torque gone: the gain needs 0.2 s to come back and the page 0.1 s to say so, so 0.35 s is still the hand's
    out, _ = self._hand([(30., self.OPP)] * 20 + [(0., self.OPP)] * 60)
    assert [o[0] for o in out[20:]] == [True] * 35 + [False] * 25
    # DRV_OPPOSE reads 0 on a page sampled as the torque crosses zero: bridged for 0.25 s, no longer
    quiet = ({"auth": 0}, {"hands": 1, "sign": True})
    out, _ = self._hand([(30., self.OPP)] * 20 + [(30., quiet)] * 60)
    assert [o[0] for o in out[20:]] == [True] * 25 + [False] * 35
    # dips of 10 frames every 0.45 s (the review's hand): held throughout
    out, _ = self._hand([(40. if i % 45 >= 10 else 5., self.OPP) for i in range(1000)])
    assert all(o[0] for o in out[20:])
    # the gain back at full: over as soon as the bridge of the EPS's word runs out
    out, _ = self._hand([(30., self.OPP)] * 20 + [(30., ({}, {"hands": 1, "sign": True}))] * 60)
    assert not any(o[0] for o in out[20 + 26:])

  def test_latch_pauses_while_the_torque_bears_it_out(self):
    latched = ({"auth": 0, "latched": True}, {"hands": 3, "sign": True})
    # a hand at 15 counts keeps a latch (the firmware lets go only under 15): paused, either sign, and with dips of 0.45 s
    for tq in (lambda i: 15., lambda i: -15., lambda i: 15. if i % 50 < 5 else 0.):
      out, _ = self._hand([(tq(i), latched) for i in range(500)])
      assert all(o[1] and not o[2] for o in out[5:])
    # the torque gone and the latch still reported: the firmware releases after 0.1 s, so 0.5 s of it is a fault and the
    # monitors run (latch_fault); single samples do not put that off, nor does any torque under 15 counts
    for tail in ([(0., latched)] * 400, [(40. if i % 50 == 0 else 0., latched) for i in range(400)], [(14., latched)] * 400,
                 [(40. if i % 10 >= 6 else 14., latched) for i in range(400)]):
      out, _ = self._hand([(30., latched)] * 100 + tail)
      assert all(o[1] for o in out[:150]) and not any(o[1] for o in out[151:]) and all(o[2] for o in out[151:])
    # a latch that comes with no torque at all gets the same 0.5 s from its first frame
    out, _ = self._hand([(0., latched)] * 400)
    assert all(o[1] for o in out[:50]) and all(o[2] and not o[1] for o in out[51:])
    # torque that comes back after that holds the monitors (a frame neither counts nor clears) and is no pause: the
    # latch stays judged, and the hold ends EPS_LATCH_QUIET_S after the torque does
    out, _ = self._hand([(0., latched)] * 300 + [(20., latched)] * 20 + [(0., latched)] * 100)
    assert out[299] == (False, False, True, False) and out[303] == (False, False, True, False)
    assert all(o == (True, False, True, False) for o in out[304:370]) and all(o == (False, False, True, False) for o in out[371:])

  def test_a_new_latch_gets_its_own_time(self):
    # (mutation: the latch clock never restarted) a latch that lapsed, then no latch, then a second one: paused for its
    # own EPS_LATCH_QUIET_S, with or without torque at its start
    latched, free = ({"auth": 0, "latched": True}, {"hands": 3, "sign": True}), ({}, {})
    out, _ = self._hand([(0., latched)] * 150 + [(0., free)] * 100 + [(0., latched)] * 150 + [(0., free)] * 100 + [(20., latched)] * 150)
    assert all(o[2] for o in out[51:150]) and not any(any(o) for o in out[150:250])
    assert all(o[1] and not o[2] for o in out[250:300]) and all(o[2] and not o[1] for o in out[301:400])
    assert all(o[1] and not o[2] for o in out[500:650])

  def test_a_latch_on_the_page_alone_pauses_too(self):
    # (mutation: the latch's pause not passed on as a hand on the wheel) LAW_LATCHED on the page with the 0x6B2 still
    # saying STEERING, the wheel 20 deg off and the output on the wrong side, 15 counts on 0x240 for 5 frames every 0.4 s
    # (never the 0x240 HandsOn state): the torque bears the latch out, nothing counts. Without that torque: the trip
    latched = ({"auth": 0, "latched": True}, {"hands": 3, "sign": True})
    assert self._stuck(latched, blip=5, period=40, torque=15., frames=1500) is None
    # (paused through the frame EPS_LATCH_QUIET_S after the first, then the hold-off and the stuck tier's 1.49 s)
    assert self._stuck(latched, blip=5, period=40, torque=14.) == (round(angle_legacy.EPS_LATCH_QUIET_S + 1.5, 2), angle.Cause.TRACKING)
    assert self._stuck(latched, blip=4, period=40, torque=40.) == (round(angle_legacy.EPS_LATCH_QUIET_S + 1.5, 2), angle.Cause.TRACKING)

  def test_the_word_and_the_latch_clock_do_not_outlive_a_missing_page(self):
    # (mutation: the EPS's word kept through an unknown page) "the driver is why" said until the pages stop, 0.3 s
    # without them (a hold on the report's account), then pages that no longer say it while 0x240 still reads 30 counts:
    # the hold ends with the first of them, not EPS_WORD_BRIDGE_S later
    quiet = ({"auth": 0}, {"hands": 1, "sign": True})
    out, _ = self._hand([(30., self.OPP)] * 20 + [(30., None)] * 56 + [(30., quiet)] * 40)
    assert all(o[0] for o in out[4:76]) and not any(o[0] for o in out[76:])
    # and a latch seen before the gap is a new latch after it: its own EPS_LATCH_QUIET_S
    latched = ({"auth": 0, "latched": True}, {"hands": 3, "sign": True})
    out, _ = self._hand([(0., latched)] * 40 + [(0., None)] * 56 + [(0., latched)] * 100)
    assert all(o[1] for o in out[96:146]) and all(o[2] for o in out[147:])

  def test_a_stale_motor_page_says_nothing(self):
    # (mutation: page MOTOR's age ignored) DRV_OPPOSE comes on page MOTOR. The MOTOR pages stop while LAW goes on
    # reporting AUTH 0 and 0x240 reads 30 counts: the last one is good for DRIVER_PAGE_MAX_AGE_S, its word for
    # EPS_WORD_BRIDGE_S after that, and then the gain is down with nobody saying why: no hold
    r = Run(build=R27)
    for _ in range(angle.STANDBY_HOLD_FRAMES + 1):
      r.step()
    for _ in range(50):
      r.step(reason=Reason.STEERING, running=True)
    r.report = self.OPP
    for _ in range(20):
      r.step(reason=Reason.STEERING, running=True, torque=30., u=200.)
    assert r.s.eps_hand.hold
    r.report, hold = None, []
    for _ in range(100):
      r.fb.add_frame(angle.FB_SLOW_ADDR, slow(r.ctr, Page.LAW, payload=law_payload(auth=0)))
      r.step(reason=Reason.STEERING, running=True, torque=30., u=200.)
      hold.append(r.s.eps_hand.hold)
    assert not r.fb.report_unknown
    end = round((angle_legacy.DRIVER_PAGE_MAX_AGE_S + angle_legacy.EPS_WORD_BRIDGE_S) * 100)
    assert all(hold[:end - 2]) and not any(hold[end + 2:])

  def test_a_silent_stream_is_not_a_lost_report(self):
    # (mutation: the report counted as lost with the 0x6B2 stream stale) the whole stream stops with lateral active: that
    # is the feedback's own fault (no telemetry), not a lost report on top of it, and DRIVE is back as soon as the stream
    # is, with no EPS_REPORT_BLOCK_S after it
    r = Run(build=R27)
    for _ in range(angle.STANDBY_HOLD_FRAMES + 1):
      r.step()
    for _ in range(100):
      assert r.step(reason=Reason.STEERING, running=True)[0] == angle.MODE_DRIVE
    for _ in range(300):
      r.step(fresh=False)
      assert not r.s.eps_hand.lost and r.fb.report_block_until_ns is None
    assert not r.s.drive and not r.fb.fresh
    modes = [r.step(reason=Reason.NO_REQUEST)[0] for _ in range(60)]
    assert angle.MODE_DRIVE in modes[:angle.STANDBY_HOLD_FRAMES + 30] and r.fb.report_block_until_ns is None

  # ---- a led frame: the driver steering further than the plan, the EPS at full authority ----
  @staticmethod
  def _led(torque, frames=1500, report=None, u=250., build=R27, wheel=23., plan=15., v=60 / 3.6, hands=None):
    """The wheel held at `wheel` against a plan of `plan` with the EPS's output still pointing into the turn (review 4's
    case: 8 deg deeper at 60 km/h), 0x240 = torque(i). Returns (first STANDBY (s, cause) or None, the Run)."""
    r, hands_on = Run(build=build), hands or angle.HandsOn()
    if r.report is not None and report is not None:
      r.report = report
    for _ in range(angle.STANDBY_HOLD_FRAMES + 1):
      r.step(wheel=plan, desired=plan, v=v, theta_deg=plan)
    for _ in range(300):
      r.step(wheel=plan, desired=plan, v=v, theta_deg=plan, reason=Reason.STEERING, running=True, u=600.)
    for i in range(frames):
      tq = torque(i)
      mode, _ = r.step(wheel=wheel, desired=plan, v=v, theta_deg=wheel, reason=Reason.STEERING, running=True, u=u, torque=tq,
                       pressed=hands_on.update(tq))
      if mode == angle.MODE_STANDBY:
        return (i / 100., r.s.cause), r
    return None, r

  @pytest.mark.parametrize("torque", [lambda i: 5. if i % 40 < 3 else 25., lambda i: 4. if i % 45 < 5 else 20.,
                                      lambda i: 25. * (1. + 0.6 * math.sin(2 * math.pi * 3 * i / 100.)), lambda i: 15. if i % 35 < 5 else 0.,
                                      lambda i: 15. if i % 45 < 15 else 0.],
                           ids=["dips_3_in_40", "dips_5_in_45", "3hz", "5_frames_every_0.35s", "dips_30_in_45"])
  def test_a_hand_leading_the_turn_is_no_tracking_fault(self, torque):
    # review 4 finding 1 (repro_turn.py): the hand deeper into the turn than the plan, its torque dipping under 15 counts
    # so the 0x240 HandsOn state never sets, the EPS at full authority and saying nothing of the driver. 60 s: no drop,
    # nothing counted by either monitor. The same on an older pair ends DRIVE (there the host-side yield is what a real
    # driver meets; this harness has no EPS to give way), and so does this pair with the hold taken out
    out, r = self._led(torque, frames=6000)
    assert out is None and r.s.track_trips == 0 and r.fb.plaus.trips == 0 and r.s.eps_hand.led
    # (the frames before the first run of five are all either monitor ever counted)
    assert r.s.track.frames <= 9 and r.s.track.wrong_frames == 0 and not r.fb.plaus.over_s

  @pytest.mark.usefixtures("no_plausibility")
  def test_what_does_not_lead(self):
    dips = lambda i: 5. if i % 40 < 3 else 25.   # noqa: E731
    base, _ = self._led(lambda i: 0.)
    assert base == (1.49, angle.Cause.TRACKING)    # nobody on the wheel: the stuck tier, as on every firmware
    # a hand merely resting (under 15 counts), single spikes, runs of four: the same trip at the same time
    for tq in (lambda i: 14., lambda i: 60. if i % 30 == 0 else 0., lambda i: 40. if i % 10 < 4 else 0.):
      assert self._led(tq)[0] == base
    # a sensor that swings (runs of three, one sign then the other: five in a row of one sign never come)
    swing = self._led(lambda i: -20. if i % 10 < 3 else 20. if i % 10 < 6 else 0.)[0]
    assert swing is not None and swing[1] == angle.Cause.TRACKING and swing[0] <= base[0] + 0.2, swing
    # torque the other way (toward the plan: it does not explain a wheel that is further out)
    assert self._led(lambda i: -dips(i))[0] == base
    # the wheel on the other side of the plan with the same torque
    assert self._led(dips, wheel=7., u=-250.)[0] == base
    # an EPS that does not report full authority and does not say the driver is why (EpsHand's hold decides there)
    assert self._led(dips, report=({"auth": 0}, {}))[0] == base
    assert self._led(dips, report=({"auth": 200}, {"hands": 1, "sign": True}))[0] == base
    # a latch the torque does not bear out (the dips are under 15 counts for 3 frames only: this one is borne out)
    assert self._led(lambda i: 14. if i % 40 < 3 else 25., report=({"auth": 0, "latched": True}, {"hands": 3}))[0] is None
    # an older pair: no such state (there the host-side yield takes the target to the wheel)
    out, r = self._led(dips, build=0x0C)
    assert out is None and not r.s.eps_hand.led and r.s.driver_yield.share > 0.

  @pytest.mark.usefixtures("no_plausibility")
  def test_a_led_frame_neither_counts_nor_clears(self):
    # bursts of 5 frames at 15 counts 0.8 s apart: each is a led stretch of 0.36 s (the 5th frame to 0.35 s after), and the
    # 0.44 s between them still add up to the stuck tier's 1.5 s. Only bursts within 0.35 s of each other hold it for good
    out, _ = self._led(lambda i: 15. if i % 80 < 5 else 0., frames=3000)
    assert out is not None and out[1] == angle.Cause.TRACKING and 1.49 < out[0] <= 1.5 * 80 / 44 + 0.8
    assert self._led(lambda i: 15. if i % 35 < 5 else 0., frames=3000)[0] is None
    # full authority last reported longer ago than the bridge: no longer led, and the count goes on from what it had
    # before the hand's first run of five (led frames did not clear it)
    out, r = self._led(lambda i: 5. if i % 40 < 3 else 25., frames=200)
    had = r.s.track.frames
    assert out is None and had == 7
    r.report = ({"auth": 0}, {})
    n = next(i for i in range(400) if r.step(wheel=23., desired=15., v=60 / 3.6, theta_deg=23., reason=Reason.STEERING, running=True, u=250.,
                                             torque=25.)[0] == angle.MODE_STANDBY)
    assert n in range(round(angle_legacy.EPS_HAND_BRIDGE_S * 100) + 149 - had, round(angle_legacy.EPS_HAND_BRIDGE_S * 100) + 152 - had)

  def test_after_a_led_stretch_the_plausibility_monitor_waits(self):
    # the driver lets go 8 deg past the plan at 30 m/s (over the fast tier): the wheel is given the hand-back wait to
    # come back, as after a hold; without the led stretch the trip is at once
    v, wait = 30., 1.0 + 8. / (min(get_max_angle_delta_vm(30., angle_legacy.LegacyAngleSender().VM, angle.AngleLimits), 2.5) * 100)

    def first_trip(led_frames):
      r = Run(build=R27)
      for _ in range(angle.STANDBY_HOLD_FRAMES + 1):
        r.step(wheel=0., desired=0., v=v)
      for _ in range(round((angle_legacy.PLAUS_ENGAGE_S + 1.2) * 100)):
        r.step(wheel=0., desired=0., v=v, theta_deg=0., reason=Reason.STEERING, running=True, u=10.)
      for i in range(800):
        r.step(wheel=8., desired=0., v=v, theta_deg=8., reason=Reason.STEERING, running=True, u=-600., torque=25. if i < led_frames else 0.)
        if r.fb.plaus.trips:
          return i / 100.
        assert r.s.drive
      return None
    quick, after = first_trip(0), first_trip(100)
    assert quick is not None and quick <= 0.4 and 1.0 < wait < 3.0
    end = 1.0 + angle_legacy.EPS_HAND_BRIDGE_S   # the led stretch lasts until the bridge after the last frame of torque
    assert after is not None and end + wait - 0.02 <= after <= end + wait + 0.45, (after, wait)

  def test_handback_ends_with_drive(self):
    # the wait belongs to the DRIVE it was set in: a new DRIVE inside it is judged from its own start
    out, r = self._led(lambda i: 25., frames=100, hands=type("NoHands", (), {"update": lambda self, t: False})())
    assert out is None and r.s.handback_until_ns is not None and r.s.handback_until_ns > r.fb.now_ns
    r.step(lat_active=False, wheel=23.)
    r.step(lat_active=False, wheel=23.)
    assert not r.s.drive and r.s.handback_until_ns is None

  def test_report_unknown_holds_then_ends_drive(self):
    # the LAW page stops with the 0x6B2 stream fresh: unknown 0.25 s later, a hold (not a pause: the counts keep what they
    # had), and after EPS_REPORT_LOST_S no DRIVE and a steer fault until the page is back and EPS_REPORT_BLOCK_S more
    r = Run(build=R27)
    for _ in range(angle.STANDBY_HOLD_FRAMES + 1):
      r.step()
    for _ in range(100):
      assert r.step(reason=Reason.STEERING, running=True)[0] == angle.MODE_DRIVE
    r.report = None
    modes = [r.step(reason=Reason.STEERING, running=True)[0] for _ in range(26)]
    assert set(modes) == {angle.MODE_DRIVE} and r.s.eps_hand.hold and r.fb.report_unknown and not r.fb.monitor_blocked
    assert not r.s.eps_hand.hand and r.s.handback_until_ns is None   # nobody moved the wheel: no wait for its return after
    modes = [r.step(reason=Reason.STEERING, running=True)[0] for _ in range(100)]
    assert modes.index(angle.MODE_STANDBY) in range(95, 100) and r.fb.monitor_cause == angle.Cause.NO_TELEMETRY
    assert r.s.cause == angle.Cause.NO_TELEMETRY and not r.fb.steerable and not r.fb.permanent_fault
    # still missing: STANDBY and the fault stay for as long as lateral is active
    for _ in range(500):
      assert r.step(reason=Reason.NO_REQUEST)[0] == angle.MODE_STANDBY and r.fb.monitor_blocked
    # lateral off: the block runs out by itself (no stream to miss the page in)
    for _ in range(round(angle_legacy.EPS_REPORT_BLOCK_S * 100) + 1):
      r.step(lat_active=False)
    assert not r.fb.monitor_blocked
    # lateral on, the page still missing: no DRIVE, and the fault again after EPS_REPORT_LOST_S
    modes = [r.step()[0] for _ in range(120)]
    assert set(modes) == {angle.MODE_STANDBY} and r.fb.monitor_blocked
    # the page back: DRIVE again EPS_REPORT_BLOCK_S later
    r.report = ({}, {})
    modes = [r.step()[0] for _ in range(200)]
    assert modes.index(angle.MODE_DRIVE) in range(round(angle_legacy.EPS_REPORT_BLOCK_S * 100) - 2, round(angle_legacy.EPS_REPORT_BLOCK_S * 100) + 30)

  def test_report_unknown_is_a_hold_for_the_plausibility_monitor_too(self):
    # the wheel 6 deg off the target at 30 m/s (over the fast tier, under the tracking monitor): a trip within 0.4 s with
    # the report there, none during 0.8 s without it, and one promptly once it is back (no wait for a hand's return)
    def trips(gap_frames):
      r = Run(build=R27)
      for _ in range(angle.STANDBY_HOLD_FRAMES + 1):
        r.step(wheel=0., desired=0., v=30.)
      for _ in range(round((angle_legacy.PLAUS_ENGAGE_S + 1.2) * 100)):
        r.step(wheel=0., desired=0., v=30., theta_deg=0., reason=Reason.STEERING, running=True, u=10.)
      r.report = None if gap_frames else r.report
      for _ in range(26):   # the last page ages out
        r.step(wheel=0., desired=0., v=30., theta_deg=0., reason=Reason.STEERING, running=True, u=10.)
      out = []
      for i in range(200):
        if i == gap_frames:
          r.report = ({}, {})
        r.step(wheel=6., desired=0., v=30., theta_deg=6., reason=Reason.STEERING, running=True, u=-200.)
        out.append(r.fb.plaus.trips)
      return out.index(1) if 1 in out else None
    assert trips(0) is not None and trips(0) <= 40
    late = trips(80)
    assert late is not None and 80 <= late <= 80 + 40

  def test_nothing_is_paused_outside_drive(self):
    # lateral off, the EPS in stock mode (no pages): EpsHand says nothing, and the yaw check gathers as on an older
    # firmware (review 3 finding 6: a 3 deg 0x082 offset for 10 s trips it on every firmware)
    out, _ = self._hand([(0., None)] * 300, drive=False)
    assert not any(any(o) for o in out)
    vm, v = angle.panda_vm(), 25.
    curv = float(vm.calc_curvature(np.radians(3.), v, 0.))
    for fw in (None, (angle.BUILD_12, angle.CAL_ID_R8Q), (angle.BUILD_13, angle.CAL_ID_R9A)):
      fb, snd = AngleFeedback(), AngleSender()
      fb.firmware = fw
      for i in range(1000):
        fb.now_ns = i * 10_000_000
        snd.update(False, 0., 3., v, fb, False, hands_on=False, lkas_effective=0., driver_torque=0., curvature=curv, yaw_rate=0.)
      assert fb.yaw.tripped, fw

  def test_an_older_firmware_has_no_such_state(self):
    out, r = self._hand([(30., None)] * 300, build=0x0C)
    assert not any(any(o) for o in out) and not r.fb.report_unknown and r.fb.report_block_until_ns is None

  def test_latched_keeps_the_plan(self):
    # reason 7 with LAW_LATCHED: the driver has the wheel 30 deg from a plan of 5. DRIVE stays, the target stays the plan
    # (an older firmware's target follows the wheel there), nothing counts, and nothing steps when the latch lets go
    out = {}
    for build in (0x0A, R27):
      r = Run(build=build)
      for _ in range(angle.STANDBY_HOLD_FRAMES + 1):
        r.step()
      for _ in range(200):
        r.step(desired=5., wheel=5., theta_deg=5., reason=Reason.STEERING, running=True)
      r.report = ({"auth": 0, "latched": True}, {"hands": 3}) if r.report is not None else None
      targets = []
      for i in range(200):
        mode, t = r.step(desired=5., wheel=30., theta_deg=30., reason=Reason.AUTHORITY_ZERO, torque=35., pressed=i >= 50)
        assert mode == angle.MODE_DRIVE and r.s.cause == angle.Cause.NONE
        targets.append(t)
      r.report = ({}, {}) if r.report is not None else None
      for _ in range(100):
        mode, t = r.step(desired=5., wheel=30., theta_deg=30., reason=Reason.STEERING, running=True, u=-500.)
        assert mode == angle.MODE_DRIVE
        targets.append(t)
      out[build] = targets
      assert r.s.track_trips == 0 and r.fb.plaus.trips == 0 and r.fb.sender_check.trips == 0
    assert set(out[R27]) == {50}
    assert max(out[0x0A]) == 300 and out[0x0A][-1] < 300   # followed the wheel, then walks back to the plan

  def test_pages_before_the_ident_page_are_unknown(self):
    # decoded before the firmware was named: no driver fields, so unknown until the next pages
    fb = AngleFeedback()
    fb.add_frame(angle.FB_SLOW_ADDR, slow(3, Page.LAW, payload=law_payload()))
    fb.add_frame(angle.FB_SLOW_ADDR, slow(3, Page.MOTOR, payload=motor_payload()))
    fb.build_bad = False
    _feed(fb, [(angle.FB_SLOW_ADDR, slow(0, build=R27)), (angle.FB_FAST_ADDR, fast(0))])
    assert fb.firmware == (R27, angle.CAL_ID_R9A) and fb.report_unknown and fb.hands is None

  @pytest.mark.parametrize("build,owned", [(0x0A, False), (0x0C, False), (R27, True)])
  def test_no_driver_yield_on_this_side(self, build, owned):
    r = Run(build=build)
    for _ in range(angle.STANDBY_HOLD_FRAMES + 1):
      r.step()
    for _ in range(300):
      # the driver holds the wheel at 0 with 25 counts against a plan of +10: the plan goes out as it is, the EPS's law
      # (not modelled here) is what gives way
      r.step(desired=10., theta_deg=0., reason=Reason.STEERING, running=True, torque=-25., u=100.)
    assert (r.s.driver_yield.share == 0.) == owned
    assert (r.s.apply_angle_last == pytest.approx(10., abs=0.1)) == owned

  # ---- the reviews' fault cases on this build ----
  @staticmethod
  def _stuck(report, blip=0, period=100, frames=600, torque=16., build=R27, lose_pages_at=None):
    """TestHandsOn._stuck on a given build: the wheel stuck 20 deg off the target at 20 m/s, the output constant on the
    wrong side, 0x240 torque for blip frames every period, the EPS's driver report as given. Returns the first STANDBY
    (s, cause) or None."""
    r, hands = Run(build=build), angle.HandsOn()
    if report is not None and r.report is not None:
      r.report = report
    for _ in range(angle.STANDBY_HOLD_FRAMES + 1):
      r.step(wheel=0., desired=0., v=20.)
    for i in range(frames):
      if lose_pages_at is not None and i >= lose_pages_at:
        r.report = None
      tq = torque if i % period < blip else 0.
      mode, _ = r.step(wheel=0., desired=20., v=20., theta_deg=0., reason=Reason.STEERING, running=True, u=-300., torque=tq,
                       pressed=hands.update(tq))
      if mode == angle.MODE_STANDBY:
        return i / 100., r.s.cause
    return None

  @pytest.mark.usefixtures("no_plausibility")
  @pytest.mark.parametrize("blip,period,torque", [(0, 100, 16.), (6, 95, 16.), (6, 50, 16.), (10, 95, 16.), (30, 95, 16.), (40, 45, 16.),
                                                  (47, 49, 16.), (1, 90, 20.), (1, 125, 20.), (2, 120, 31.), (4, 10, 60.)])
  @pytest.mark.parametrize("report", [({}, {}), ({}, {"hands": 1, "oppose": True, "sign": True}), ({"auth": 0}, {}),
                                      ({"auth": 0}, {"hands": 1, "oppose": True, "sign": True}), ({"auth": 100}, {"hands": 3, "oppose": True})],
                           ids=["quiet", "hands1_oppose", "auth0", "auth0_hands1_oppose", "auth_low_hands3"])
  def test_stuck_output_trips_as_on_the_older_firmwares(self, report, blip, period, torque):
    # whatever the EPS's bits say while this side's 0x240 shows no hand: the gain at zero and DRV_OPPOSE set for no reason
    # (a faulty EPS) under hands-off torque of any share below 20 counts (reviews 2 and 3: 16 counts for 6 frames in 95 up
    # to 47 in 49), or single and double samples of any size (review 3 finding 1). The same trip, at the same 1.49 s, as
    # build 0x0A: no such frame starts or extends a hold
    assert self._stuck(report, blip, period, torque=torque) == self._stuck(None, blip, period, torque=torque, build=0x0A) == \
           (1.49, angle.Cause.TRACKING)

  @pytest.mark.usefixtures("no_plausibility")
  def test_what_a_faulty_eps_and_a_noisy_sensor_can_hide(self):
    # the case the rule cannot tell from a hand, stated: the EPS reports AUTH 0 with DRV_OPPOSE for no reason AND the
    # torque sensor reads 20 counts or more, one sign (DRV_SIGN's), 5 frames in a row. Each such burst is a hold from its
    # 5th frame to 0.35 s after its last; bursts further apart only delay the trip (0.95 s apart by under a second, 0.4 s
    # apart to about 5 s), bursts within 0.35 s of each other hold it off for as long as they last, and nothing is shown
    # to the driver meanwhile (no fault, the target is the plan, and 5-frame bursts are not even steeringPressed)
    liar = ({"auth": 0}, {"hands": 1, "oppose": True, "sign": True})
    trip = self._stuck(liar, blip=6, period=95, torque=30.)
    assert trip is not None and trip[1] == angle.Cause.TRACKING and 1.49 < trip[0] <= 1.49 * 95 / (95 - 37) + 0.4
    # (a held frame neither counts nor clears: bursts 0.8 s apart leave 0.39 s between holds, less than the 0.5 s the
    # wrong-way tier needs in a row, and the time between them still adds up to a trip)
    trip = self._stuck(liar, blip=6, period=80, torque=30.)
    assert trip is not None and trip[1] == angle.Cause.TRACKING and trip[0] <= 3.0
    trip = self._stuck(liar, blip=5, period=40, torque=20., frames=3000)
    assert trip is not None and trip[1] == angle.Cause.TRACKING and 4.0 <= trip[0] <= 16.0
    assert self._stuck(liar, blip=6, period=30, torque=30., frames=3000) is None
    # the other sign, or under 20 counts, or without the EPS's word: 1.49 s
    for report, tq in ((liar, -30.), (liar, 19.), (({"auth": 0}, {"hands": 1, "sign": True}), 30.)):
      assert self._stuck(report, blip=6, period=30, torque=tq) == (1.49, angle.Cause.TRACKING)

  @pytest.mark.usefixtures("no_plausibility")
  def test_gain_down_under_a_hand_is_not_a_fault(self):
    # the gain at zero with 30 counts on 0x240 from the first frame, the EPS saying so: held before the 0x240 HandsOn
    # state's 0.5 s, and paused after
    assert self._stuck(({"auth": 0}, {"hands": 1, "oppose": True, "sign": True}), blip=1500, period=1500, torque=30.) is None
    # the same hand at full gain: the 0x240 HandsOn state pauses from 0.5 s on, as on every firmware
    assert self._stuck(({}, {}), blip=1500, period=1500, torque=30.) is None
    assert self._stuck(None, blip=1500, period=1500, torque=30., build=0x0A) is None

  @pytest.mark.usefixtures("no_plausibility")
  def test_lost_report_cannot_hide_a_stuck_output(self):
    # the pages stop at 1.0 s with the output stuck: unknown from 0.25 s later (a hold), and DRIVE ends EPS_REPORT_LOST_S
    # after that with a steer fault. The bound on what a missing report hides: 1.0 s
    trip = self._stuck(({}, {}), lose_pages_at=100)
    assert trip is not None and trip[1] == angle.Cause.NO_TELEMETRY and 2.2 <= trip[0] <= 2.3

  @pytest.mark.usefixtures("no_plausibility")
  @pytest.mark.parametrize("torque,extra", [
    (lambda i: 0., 0.), (lambda i: 14., 0.), (lambda i: -14., 0.),      # nothing, or a resting hand or an offset under 15 counts
    (lambda i: 60. if i % 20 < 4 else 0., 0.),                           # runs of four of any size
    (lambda i: 15. if i % 190 < 5 else 0., 0.51),                        # review 4 finding 3's pattern at 15 counts: one run more
    (lambda i: 15. if i % 100 < 5 else 0., 1.55),                        # 5 frames a second: 0.51 s of every second held
    (lambda i: 15. if i % 56 < 5 else 0., None),                         # 0.05 s short of the bridge: the 5 frames per 0.56 s add up
  ], ids=["none", "14", "-14", "runs_of_4", "5_in_190", "5_in_100", "5_in_56"])
  def test_a_latch_without_torque_cannot_hide_a_stuck_output(self, torque, extra):
    # LAW_LATCHED and reason 7 reported with nobody on the wheel, the wheel 20 deg from the plan: paused for
    # EPS_LATCH_QUIET_S, then judged as STEERING to the end of the latch (the hold-off, then the stuck tier). The worst
    # case, pinned: 0.5 + 1.0 + 1.5 = 3.0 s from the latch's first frame with no run of 5 frames at 15 counts; such runs
    # after the first lapse only hold the count for 0.5 s each (review 4 finding 3: at 10 counts, one run every 2 s kept
    # it paused for good), so DRIVE ends once the frames outside them add up
    r = Run(build=R27)
    r.report = ({"auth": 0, "latched": True}, {"hands": 3})
    for _ in range(angle.STANDBY_HOLD_FRAMES + 1):
      r.step(wheel=0., desired=0., v=20.)
    out = None
    for i in range(6000):
      mode, _ = r.step(wheel=0., desired=20., v=20., theta_deg=0., reason=Reason.AUTHORITY_ZERO, u=0., torque=torque(i + 6))
      if mode == angle.MODE_STANDBY:
        out = (i / 100., r.s.cause)
        break
    bound = angle_legacy.EPS_LATCH_QUIET_S + angle_legacy.TRACK_HOLDOFF_S + angle_legacy.TRACK_TRIP_S
    assert bound == 3.0 and out is not None and out[1] == angle.Cause.TRACKING
    if extra is None:
      assert bound < out[0] <= 20.
    else:
      assert bound + extra - 0.05 <= out[0] <= bound + extra + 0.05, out

  @pytest.mark.usefixtures("no_plausibility")
  def test_a_latch_the_torque_bears_out_is_never_a_fault(self):
    # what keeps a latch paused for as long as it lasts: 15 counts on 5 frames in a row at least every 0.5 s (10 % of the
    # time), the firmware's own picture of a hand on a latched wheel (it lets go 0.1 s after the torque is under 15)
    latched = ({"auth": 0, "latched": True}, {"hands": 3})
    assert self._stuck(latched, blip=5, period=50, torque=15., frames=6000) is None

  def test_a_reported_yield_changes_nothing(self):
    # no yield is built and YIELD reads 0. Whatever the field says, the wheel is judged against the wire target: held 8 deg
    # off it with the output idle is a stuck output, at the same time with or without a report
    def held(yield_deg):
      r = Run(build=R27)
      r.report = ({"yield_deg": yield_deg}, {})
      for _ in range(angle.STANDBY_HOLD_FRAMES + 1):
        r.step(wheel=0., desired=0., v=20.)
      for i in range(400):
        mode, _ = r.step(wheel=-8., desired=0., v=20., theta_deg=-8., reason=Reason.STEERING, running=True, u=0.)
        if mode == angle.MODE_STANDBY:
          return i, r.s.cause
      return None
    assert held(0.) is not None and held(-8.) == held(0.) == held(8.)

  @pytest.mark.parametrize("off_deg", [3., 6., 60.])
  def test_handback_wait(self, off_deg):
    # after a hold the plausibility monitor waits for the EPS's return: EPS_HANDBACK_BASE_S (the gain's ramp, 0.5 s after
    # a latch, and the loop settling) plus the gap left over the rate the reference comes back at, EPS_HANDBACK_MAX_S at
    # most. Here the wheel stays where the hand left it (over the fast tier at 30 m/s): the trip comes that much later,
    # and at once without a hold. The tracking monitor is not part of this wait
    v = 30.
    rate = min(get_max_angle_delta_vm(v, angle_legacy.LegacyAngleSender().VM, angle.AngleLimits), angle.AngleLimits.ANGLE_LIMITS.MAX_ANGLE_RATE) * 100
    wait = min(angle_legacy.EPS_HANDBACK_BASE_S + off_deg / rate, angle_legacy.EPS_HANDBACK_MAX_S)

    def first_trip(hand_frames):
      r = Run(build=R27)
      for _ in range(angle.STANDBY_HOLD_FRAMES + 1):
        r.step(wheel=0., desired=0., v=v)
      for _ in range(round((angle_legacy.PLAUS_ENGAGE_S + 1.2) * 100)):
        r.step(wheel=0., desired=0., v=v, theta_deg=0., reason=Reason.STEERING, running=True, u=10.)
      for i in range(800):
        hand = i < hand_frames
        r.report = (({"auth": 0}, {"hands": 1, "oppose": True, "sign": True}) if hand else ({}, {}))
        r.step(wheel=off_deg, desired=0., v=v, theta_deg=off_deg, reason=Reason.STEERING, running=True, u=-200., torque=30. if hand else 0.)
        if r.fb.plaus.trips:
          return i / 100.
        if not r.s.drive:
          return None
      return None
    assert (rate, wait) == (pytest.approx(rate), wait) and wait > angle_legacy.EPS_HANDBACK_BASE_S
    quick, after = first_trip(0), first_trip(20)
    assert quick is not None and quick <= 0.4
    # the hold lasts until 0.25 s after the last frame the EPS said so (the word's bridge)
    end = 0.2 + angle_legacy.EPS_WORD_BRIDGE_S
    assert after is not None and end + wait - 0.02 <= after <= end + wait + 0.45, (after, wait)
    # in seconds, whatever the constants say: 1 s and the gap at the 23 deg/s the step limit allows at 30 m/s, 3 s at most
    lo, hi = {3.: (1.55, 2.10), 6.: (1.68, 2.25), 60.: (3.43, 3.95)}[off_deg]
    assert lo <= after <= hi, after


class TestRollBoost:
  """The swing package's roll term: gamma 2 on the roll's deviation from its 30 s mean, from 40 km/h, off by default."""

  def _vm(self):
    return angle_legacy.LegacyAngleSender().VM

  def test_constants(self):
    assert (angle_legacy.ROLL_BOOST, angle_legacy.ROLL_BOOST_GAMMA, angle_legacy.ROLL_BOOST_KPH, angle_legacy.ROLL_BOOST_MEAN_S,
            angle_legacy.ROLL_BOOST_MAX_DEG) == \
           (False, 2., (36., 40.), 30., 1.5)

  def test_a_steady_bank_adds_nothing_a_change_adds_its_own_term_again(self):
    rb, vm = angle_legacy.RollBoost(self._vm()), self._vm()
    v, bank = 25., math.radians(2.)
    for _ in range(100 * 300):
      rb.update(bank, v)
    assert abs(rb.extra) < 0.01                      # the mean has caught up: the model's own roll term stands as it is

    def term(r):
      return math.degrees(vm.get_steer_from_curvature(0., v, r))
    extra = rb.update(bank + math.radians(1.), v)
    # one degree more bank: (gamma - 1) x the model's term for it, the same sign as the model's own correction
    assert extra == pytest.approx(term(bank + math.radians(1.)) - term(bank), rel=0.02) and abs(extra) > 0.2
    assert rb.update(bank - math.radians(1.), v) == pytest.approx(-extra, rel=0.05)

  def test_speed_fade_and_clip(self):
    vm = self._vm()
    for kph, share in ((30, 0.), (36, 0.), (38, 0.5), (40, 1.), (100, 1.)):
      rb = angle_legacy.RollBoost(vm)
      rb.update(0., kph / 3.6)
      full = math.degrees(vm.get_steer_from_curvature(0., kph / 3.6, math.radians(1.)))
      assert rb.update(math.radians(1.), kph / 3.6) == pytest.approx(share * full, rel=0.02, abs=1e-6)
    rb = angle_legacy.RollBoost(vm)
    rb.update(0., 25.)
    assert abs(rb.update(math.radians(20.), 25.)) == angle_legacy.ROLL_BOOST_MAX_DEG

  @pytest.mark.parametrize("roll", [None, float("nan"), float("inf")])
  def test_no_roll_adds_nothing_and_starts_over(self, roll):
    rb = angle_legacy.RollBoost(self._vm())
    rb.update(0., 25.)
    assert rb.update(math.radians(2.), 25.) != 0.
    assert rb.update(roll, 25.) == 0. and rb.mean is None
    assert rb.update(math.radians(2.), 25.) == 0.    # the first sample is its own mean

  def test_off_by_default_in_the_sender(self):
    def run(on, roll):
      r = Run()
      r.s.roll_boost_on = on
      for _ in range(angle.STANDBY_HOLD_FRAMES + 1):
        r.step()
      out = []
      for i in range(300):
        r.roll = roll(i)
        out.append(r.step(desired=0., wheel=0., v=25., reason=Reason.STEERING, running=True))
      return out

    def bank(i):
      return math.radians(2.) if i > 100 else 0.
    assert run(False, bank) == run(False, lambda i: None) == run(True, lambda i: None)
    assert run(True, bank) != run(False, bank)


class TestRefCheckLog:
  def test_trip_is_logged(self, monkeypatch):
    logs = []
    monkeypatch.setattr(angle.carlog, "warning", logs.append)
    ref = angle_legacy.RefCheck()
    for _ in range(angle_legacy.REF_OFFSET_SAMPLES):
      ref.add(0., 0., 0., 0.)
    for _ in range(angle_legacy.REF_DYN_SAMPLES):
      ref.add(9., 0., 0., 0.)
    ev = [x for x in logs if isinstance(x, dict) and x.get("event") == "mazdaAngleEpsRefCheck"]
    assert ref.tripped and len(ev) == 1 and ev[0]["d_deg"] == 9. and ev[0]["trips"] == 1
