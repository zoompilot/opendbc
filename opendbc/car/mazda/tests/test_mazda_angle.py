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

import pytest

from opendbc.can import CANPacker, CANParser
from opendbc.car import DT_CTRL, structs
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
    assert FIRMWARE_OF[golden_set] in angle.FIRMWARES and {b for b, _ in FIRMWARE_OF.values()} == set(angle.BUILD_IDS)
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
        assert (v["REASON"], v["COUNTER"], v["CHECKSUM"]) == (o["reason"], o["counter"], d[7])
      else:
        o, v = angle.decode_slow(d), parser.vl["EPS_ANGLE_STATUS"]
        assert (v["LAYOUT"], v["COUNTER"], v["PAGE"], v["SLOT"], v["CHECKSUM"]) == (o["layout"], o["counter"], o["page"], o["slot"], d[7])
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
    assert CP.steerActuatorDelay == pytest.approx(angle.STEER_ACTUATOR_DELAY) == pytest.approx(0.33)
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


READY_CTRS = (1, 2) + (angle.REF_OFFSET_SAMPLES // 15 + 1) * (tuple(range(3, 16)) + (1, 2))  # enough quiet pairs, ending on 2


def _ready_fb(reason=Reason.NO_REQUEST, build=angle.BUILD_IDS[0]):
  """A run from its start: IDENT (BUILD build) and counter 0, then continuous frames with the wheel still and THETA =
  0x082 until the reference check has its offset, ending on counter 2."""
  fb = AngleFeedback()
  _feed(fb, [(angle.FB_SLOW_ADDR, slow(0, build=build)), (angle.FB_FAST_ADDR, fast(0, reason))])
  for c in READY_CTRS:
    _feed(fb, [(angle.FB_FAST_ADDR, fast(c, reason))])
  assert fb.ref.offset == 0. and fb.ready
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
      assert not fb.ready and n < angle.REF_RUN_SAMPLES
      c = angle.next_counter(c)
      _feed(fb, [(angle.FB_FAST_ADDR, fast(c, theta_deg=0.375))], torque=15)
      n += 1
    assert n >= angle.REF_RUN_SAMPLES - 2    # the pairs of the restart frame and of each frame after it
    assert fb.ref.offset == pytest.approx(0.375) and fb.ready and fb.ref.carried == 1
    # and it goes on following the quiet pairs
    for _ in range(angle.REF_OFFSET_SAMPLES):
      c = angle.next_counter(c)
      _feed(fb, [(angle.FB_FAST_ADDR, fast(c, theta_deg=0.25))])
    assert fb.ref.offset == pytest.approx(0.25)

  def test_new_run_after_a_call_gap_estimates_again(self):
    fb = _ref_fb(0.)
    _feed(fb, [(angle.FB_FAST_ADDR, fast(0, Reason.CALL_GAP, armed=False))])
    assert fb.ref.carry is None
    c = 0
    for _ in range(2 * angle.REF_RUN_SAMPLES):
      c = angle.next_counter(c)
      _feed(fb, [(angle.FB_FAST_ADDR, fast(c))], torque=15)
    assert fb.ref.offset is None and not fb.ready

  def test_new_run_with_another_reference_estimates_again(self):
    # THETA now 1 deg from where the last run's estimate puts it: one such pair and the old estimate is gone
    fb = _ref_fb(0.)
    _feed(fb, [(angle.FB_FAST_ADDR, fast(0, theta_deg=1.))], dt=1.5)
    c = 0
    for i in range(angle.REF_OFFSET_SAMPLES - 3):
      c = angle.next_counter(c)
      _feed(fb, [(angle.FB_FAST_ADDR, fast(c, theta_deg=1.))], torque=15 if i < 20 else 0)
      assert fb.ref.offset is None and not fb.ready and fb.ref.carry is None
    assert fb.ref.carried == 0

  def test_new_run_does_not_carry_a_large_or_tripped_estimate(self):
    r = angle.RefCheck()
    for _ in range(angle.REF_OFFSET_SAMPLES):
      r.add(angle.REF_RUN_OFFSET_MAX_DEG + 0.1, 0., 0., 0.)
    assert r.ok
    r.reset(keep_trip=True)
    assert r.carry is None
    r = angle.RefCheck()
    for _ in range(angle.REF_OFFSET_SAMPLES):
      r.add(0., 0., 0., 0.)
    r.tripped, r.trip_offset = True, 0.
    r.reset(keep_trip=True)
    assert r.carry is None and r.tripped
    # a new reference drops it too, and a second new run before the first is settled keeps carrying
    r = angle.RefCheck()
    for _ in range(angle.REF_OFFSET_SAMPLES):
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
    bad = [*(slow(0, build=b) for b in (0x01, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08, 0x09, 0x0B, 0x0D)),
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
    for _ in range(angle.MISMATCH_FRAMES - 1):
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
  settle = round(angle.REF_OFFSET_MAX_DEG / angle.REF_MEAS_SLEW_DEG_S / 0.01) + 1
  for _ in range(angle.REF_OFFSET_SAMPLES + settle if n is None else n):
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
      assert angle.sas_angle(dat) == pytest.approx(deg) == pytest.approx(parser.vl["STEER"]["STEER_ANGLE"])

  def test_no_drive_until_the_offset_is_known(self):
    fb = _ref_fb(n=0)
    fb.ref.reset(keep_trip=False)
    for i in range(angle.REF_OFFSET_SAMPLES):
      assert fb.eps_ready and not fb.ready and not fb.ref_blocked, i   # estimating is not a fault
      _step(fb, 0., 0.)
    assert fb.ready and fb.ref.offset == 0.

  def test_only_quiet_pairs_count(self):
    for kw in ({"rate": angle.REF_STILL_RATE + 0.5}, {"torque": angle.REF_STILL_TORQUE + 1},
               {"sas": angle.REF_STILL_ANGLE + 0.5}, {"sas": -angle.REF_STILL_ANGLE - 0.5}):
      fb = _ref_fb(n=0)
      fb.ref.reset(keep_trip=False)
      sas = kw.get("sas", 0.)
      for _ in range(2 * angle.REF_OFFSET_SAMPLES):
        _step(fb, sas, sas, kw.get("torque", 0.), kw.get("rate"))
      assert fb.ref.offset is None and not fb.ready, kw
    # at the limits they do
    fb = _ref_fb(n=0)
    fb.ref.reset(keep_trip=False)
    for _ in range(angle.REF_OFFSET_SAMPLES + 1):
      _step(fb, angle.REF_STILL_ANGLE, angle.REF_STILL_ANGLE, angle.REF_STILL_TORQUE, angle.REF_STILL_RATE - 0.4)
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
    for i in range(angle.REF_OFFSET_SAMPLES):
      _step(fb, 0.5, 0.)
      assert fb.ref_blocked == (i < 23), i
    # DRIVE once openpilot's measured angle has slewed from the clipped 1.5 to 0.5 deg (2 deg/s: 0.5 s)
    n = 0
    while not fb.ready:
      _step(fb, 0.5, 0.)
      n += 1
    assert abs(fb.meas_offset - 0.5) <= angle.REF_MEAS_SETTLED_DEG and 0.35 <= (n + angle.REF_OFFSET_SAMPLES // 2) * 0.01 <= 0.55

  def test_estimate_ignores_a_few_outliers(self):
    # the middle-ten mean of 50 ignores up to 20 pairs on one side (a median 24)
    fb = _ref_fb(0.)
    for _ in range((angle.REF_OFFSET_SAMPLES - angle.REF_OFFSET_MID) // 2):
      _step(fb, 3.5, 0.)   # under the dynamic bound, over the offset gate
    assert fb.ready and fb.ref.offset == pytest.approx(0., abs=0.07)

  def test_estimate_does_not_hop_across_lash(self):
    # review item E: quiet pairs are bimodal by the wheel's last direction (lash, 0.23-0.26 deg on the owner's car). As
    # the mix passes half the estimate moves in steps of at most gap / REF_OFFSET_MID per pair; a median jumped the
    # whole gap within two pairs (route 00000157 t=175.3: 0.34 deg in one update, DRIVE lost at 26 m/s)
    gap = 0.3
    rc = angle.RefCheck()
    seq = [0.] * angle.REF_OFFSET_SAMPLES + [-gap] * angle.REF_OFFSET_SAMPLES
    offs = []
    for d in seq:
      rc.add(d, 0., 0., 0.)
      offs.append(rc.offset)
    offs = [o for o in offs if o is not None]
    assert offs[0] == 0. and offs[-1] == pytest.approx(-gap)
    assert max(abs(b - a) for a, b in zip(offs, offs[1:], strict=False)) <= gap / angle.REF_OFFSET_MID + 1e-9

  def test_estimate_tracks_a_new_reference(self):
    # a genuinely new latched reference (0 -> 1 deg): within REF_MEAS_SETTLED_DEG after 28 new pairs (a median: 26)
    rc = angle.RefCheck()
    for _ in range(angle.REF_OFFSET_SAMPLES):
      rc.add(0., 0., 0., 0.)
    n = 0
    while abs(rc.offset - 1.) > angle.REF_MEAS_SETTLED_DEG:
      rc.add(1., 0., 0., 0.)
      n += 1
    assert n <= 28

  def test_dynamic_bound(self):
    tol = angle.REF_DYN_T0_DEG
    for d, ok in ((tol - 0.1, True), (tol + 0.1, False)):
      fb = _ref_fb(0.)
      for _ in range(angle.REF_DYN_SAMPLES):
        _step(fb, 20. + d, 20.)   # off centre: the offset estimate is untouched
      assert fb.ref.tripped != ok and fb.ready == ok, d
    # one pair short of the count, then back inside: nothing
    fb = _ref_fb(0.)
    for _ in range(angle.REF_DYN_SAMPLES - 1):
      _step(fb, 30., 20.)
    _step(fb, 20., 20.)
    for _ in range(angle.REF_DYN_SAMPLES - 1):
      _step(fb, 30., 20.)
    assert not fb.ref.tripped and fb.ready

  def test_dynamic_bound_allows_for_rate_and_torque(self):
    # 0x082 lags: 30 ms of wheel rate on top of T0, and 0.05 deg of twist per torque count
    for rate, torque, d, trips in ((200., 0., 4. + 6. - 0.2, False), (200., 0., 4. + 6. + 0.2, True),
                                   (-200., 0., -(4. + 6. - 0.2), False), (0., 40., 4. + 2. - 0.2, False),
                                   (0., -40., 4. + 2. + 0.2, True), (100., 20., 4. + 3. + 1. - 0.2, False)):
      fb = _ref_fb(0.)
      for _ in range(angle.REF_DYN_SAMPLES):
        _step(fb, 20. + d, 20., torque, rate)
      assert fb.ref.tripped == trips, (rate, torque, d)

  def test_trip_recovers_by_itself(self):
    # temporary (honda_review RESPONSE 2): once THETA follows 0x082 again over a span of wheel angle, the trip
    # clears with no restart, no new run and no new reference, and DRIVE may come back
    fb = _ref_fb(0.)
    for _ in range(angle.REF_DYN_SAMPLES):
      _step(fb, 30., 20.)
    assert fb.ref.tripped and fb.ref_blocked and not fb.ready
    # agreement at one angle only is not enough (a sign flip agrees there too) ...
    for _ in range(2 * angle.REF_OFFSET_SAMPLES):
      _step(fb, 0., 0.)
    assert fb.ref.tripped
    # ... across a new telemetry run as well (the trip is judged against the new run's estimate) ...
    _feed(fb, [(angle.FB_SLOW_ADDR, slow(0)), (angle.FB_FAST_ADDR, fast(0))])
    fb._t_ctr = 0
    for _ in range(2 * angle.REF_OFFSET_SAMPLES):
      _step(fb, 0., 0.)
    assert fb.eps_ready and fb.ref.tripped and not fb.ready
    # ... agreement while the wheel moves over REF_RECOVER_SPAN_DEG clears it
    wheel = 0.
    while fb.ref.tripped:
      wheel += 0.15
      _step(fb, wheel, wheel, 0., 10.)
      assert wheel < angle.REF_RECOVER_SPAN_DEG + 0.5
    assert wheel >= angle.REF_RECOVER_SPAN_DEG and fb.ref.trips == 1
    for _ in range(5):
      _step(fb, 0., 0.)
    assert fb.ready and not fb.ref_blocked

  @staticmethod
  def _tripped(off=0.):
    r = angle.RefCheck()
    for _ in range(angle.REF_OFFSET_SAMPLES):
      r.add(off, 0., 0., 0.)
    for _ in range(angle.REF_DYN_SAMPLES):
      r.add(off + 10., 0., 0., 0.)
    assert r.tripped and r.trip_offset == off
    return r

  def test_recovery_needs_an_unbroken_run(self):
    r = self._tripped()
    for _ in range(angle.REF_RECOVER_SAMPLES - 5):
      r.add(0., 0., 0., 0.)
    r.add(1.5, 0., 0., 0.)          # outside the band, inside the dynamic bound: still starts it over
    for _ in range(5):
      r.add(0., 0., angle.REF_RECOVER_SPAN_DEG + 0.5, 0.)
    assert r.tripped
    r.add(0., angle.REF_RECOVER_RATE + 1., 0., 0.)   # too fast to count
    for _ in range(angle.REF_RECOVER_SAMPLES - 2):
      r.add(0., 0., angle.REF_RECOVER_SPAN_DEG + 0.5, 0.)
    r.add(0., 0., 0., 0.)
    assert r.tripped          # the run since the fast pair: one short
    r.add(0., 0., angle.REF_RECOVER_SPAN_DEG, 0.)
    assert not r.tripped

  def test_recovery_needs_the_samples(self):
    # the span alone is not enough: REF_RECOVER_SAMPLES pairs in a row, however far the wheel went
    r = self._tripped()
    for i in range(angle.REF_RECOVER_SAMPLES - 1):
      r.add(0., 0., float(i), 0.)
      assert r.tripped, i
    r.add(0., 0., 0., 0.)
    assert not r.tripped

  def test_recovery_is_judged_against_the_frozen_offset(self):
    # across a new run of the same reference the offset at the trip stays the yardstick: a new estimate taken
    # under the fault does not move it
    r = self._tripped(0.)
    r.reset(keep_trip=True)
    for _ in range(angle.REF_OFFSET_SAMPLES):
      r.add(5., 0., 0., 0.)
    assert r.offset == 5. and r.tripped and r.trip_offset == 0.
    for i in range(3 * angle.REF_RECOVER_SAMPLES):
      r.add(5., 0., (i % 10) * 0.5, 0.)
    assert r.tripped
    for i in range(angle.REF_RECOVER_SAMPLES):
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
    for _ in range(angle.REF_DYN_SAMPLES):
      _step(fb, 30., 20.)
    assert fb.ref.tripped
    # the EPS drops its reference (an ANGLE_MISMATCH unlatches it): the trip goes with it, and the new
    # reference needs its own estimate
    fb._t_ctr = angle.next_counter(fb._t_ctr)
    _feed(fb, [(angle.FB_FAST_ADDR, fast(fb._t_ctr, ref_latched=False))])
    assert not fb.ref.tripped and fb.ref.offset is None
    for _ in range(angle.REF_OFFSET_SAMPLES + 1):
      _step(fb, 0., 0.)
    assert fb.ready

  def test_ok_needs_the_offset(self):
    r = angle.RefCheck()
    assert not r.ok and not r.offset_bad
    for _ in range(angle.REF_OFFSET_SAMPLES - 1):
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
    for _ in range(angle.REF_OFFSET_SAMPLES):
      _step(fb, off, 0.)
    for i in range(2000):
      wheel = 60. * math.sin(i / 100.)
      _step(fb, wheel + off, wheel, 0., 60. * 83. / 100. * math.cos(i / 100.))
      assert not fb.ref.tripped, i
    assert fb.ref_blocked == (abs(off) > angle.REF_OFFSET_MAX_DEG)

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

  def __init__(self, reason=Reason.NO_REQUEST):
    self.s = AngleSender()
    self.fb = _ready_fb(reason)
    self.ctr = 3
    self.reason = reason

  def restart(self, **kw):
    """The EPS starts a new run: counter 0."""
    self.ctr = 0
    return self.step(**kw)

  def step(self, lat_active=True, desired=0., wheel=0., v=20., rejected=False, reason=None, fresh=True, dt=0.01, pressed=False,
           u=0., torque=0., curvature=None, yaw_rate=None, wheel_speed=None, **kw):
    if reason is not None:
      self.reason = reason
    if fresh:
      _feed(self.fb, [(angle.FB_FAST_ADDR, fast(self.ctr, self.reason, **kw))], wheel, dt=dt, speed=v * 3.6, wheel_speed=wheel_speed)
      self.ctr = angle.next_counter(self.ctr)
    else:
      _feed(self.fb, [], wheel, dt=dt, speed=v * 3.6, wheel_speed=wheel_speed)
    return self.s.update(lat_active, desired, wheel, v, self.fb, rejected, pressed, u, torque, curvature=curvature, yaw_rate=yaw_rate)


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
    modes = [r.step(reason=Reason.NO_REQUEST)[0] for _ in range(angle.REF_RUN_SAMPLES + angle.STANDBY_HOLD_FRAMES)]
    assert modes == [angle.MODE_STANDBY] * (angle.REF_RUN_SAMPLES + angle.STANDBY_HOLD_FRAMES - 2) + [angle.MODE_DRIVE] * 2

  def test_restart_drops_drive_without_the_reference_check(self, monkeypatch):
    # the sender's own restart rule, with RefCheck's re-estimate out of the way: the two are independent
    monkeypatch.setattr(angle.RefCheck, "ok", property(lambda self: True))
    monkeypatch.setattr(angle.AngleFeedback, "meas_settled", property(lambda self: True))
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
    assert angle.SPEED_PAGE_MAX_AGE_S - 0.1 <= n * 0.01 <= angle.SPEED_PAGE_MAX_AGE_S + 0.01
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
  a = _spec_cal_ids_from(SPEC, for_car, [n for n in angle.CAL_IDS.values() if n not in CAL_V8])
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
    assert _spec_cal_ids() == {name: cid for cid, name in angle.CAL_IDS.items()}

  @pytest.mark.skipif(not os.path.isfile(os.path.join(SPEC, "cal_sources.py")) or not os.path.isfile(os.path.join(SPEC26, "cal_sources.py")),
                      reason="the eps_angle specs are not beside this repo")
  def test_cal_ids_are_what_the_spec_accepts_for_the_car(self):
    # every listed calibration is one the specs' serialise_cal(for_car=True) accept, with the same CAL_ID: r5 from spec25,
    # r8n from spec26 (revision 2.6.3, owner-confirmed). The list is narrower than the specs' (cal_fd_r5 and
    # cal_target_r8k were dropped 2026-12-08)
    accepted = _spec_cal_ids(for_car=True)
    listed = {name: cid for cid, name in angle.CAL_IDS.items()}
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
                     "MAZDA_ANGLE_CAL_ID_R8Q": angle.CAL_ID_R8Q}
    body = re.search(r"MAZDA_ANGLE_FIRMWARES\[\] = \{(.*?)\};", src, re.S).group(1)
    pairs = [(int(b, 16), names[c]) for b, c in re.findall(r"\{0x([0-9A-F]{2})U, (MAZDA_ANGLE_CAL_ID_\w+)\}", body)]
    assert pairs == list(angle.FIRMWARES)

  def test_accepted_pairs(self):
    # exactly these: r5 on revision 2.5.3, r8n on build 12
    assert angle.FIRMWARES == {(0x0A, 0xF272): "cal_target_r5", (0x0C, 0x7D80): "cal_target_r8n", (0x0C, 0xDAA2): "cal_target_r8q"}

  @pytest.mark.parametrize("build,cal_id", [(0x0A, 0x7D80), (0x0C, 0xF272), (0x0A, 0xA07B), (0x0C, 0xA07B), (0x0A, 0x5F86),
                                            (0x0C, 0x5F86), (0x0A, 0xDAA2), (0x0C, 0x7ED5)])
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
    modes = [r.step(reason=Reason.NO_REQUEST)[0] for _ in range(angle.REF_OFFSET_SAMPLES + angle.STANDBY_HOLD_FRAMES + 1)]
    first = modes.index(angle.MODE_DRIVE)
    assert first >= angle.REF_OFFSET_SAMPLES + angle.STANDBY_HOLD_FRAMES - 2 and r.fb.cause == angle.Cause.NONE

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
    modes = [r.step(reason=Reason.NO_REQUEST)[0] for _ in range(angle.REF_OFFSET_SAMPLES + angle.STANDBY_HOLD_FRAMES + 1)]
    assert modes[-1] == angle.MODE_DRIVE and modes.index(angle.MODE_DRIVE) >= angle.REF_OFFSET_SAMPLES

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
    modes = [r.step(reason=Reason.NO_REQUEST)[0] for _ in range(angle.REF_OFFSET_SAMPLES + 4 * angle.STANDBY_HOLD_FRAMES)]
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
    modes = [r.step(reason=Reason.NO_REQUEST)[0] for _ in range(angle.REF_OFFSET_SAMPLES + angle.STANDBY_HOLD_FRAMES + 1)]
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
  """Rev 2.4 item 7a: the host tracking monitor (angle.TrackingMonitor; numbers in rev24 mon24.py)."""

  def test_u_sign_is_the_logs(self):
    # rev 2.5 item 7: LKAS_EFFECTIVE has the sign of the 0x082 angle it pushes toward (rev25 track_sign25.py)
    assert angle.TRACK_U_SIGN == 1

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
    assert angle.TRACK_HOLDOFF_S == 1.0 and angle.TRACK_TRIP_S == 1.5 and angle.TRACK_BLOCK_S == 1.0
    assert 225 <= drop <= 255
    assert self.causes[drop] == angle.Cause.TRACKING
    back = drop + modes[drop:].index(angle.MODE_DRIVE)
    assert back - drop >= angle.TRACK_BLOCK_S * 100
    # still stuck: it trips again after every re-arm (hold-off + trip), about every 3.5 s; telling the driver is the
    # openpilot side's (Cause.TRACKING)
    assert r.s.track_trips >= 3

  def test_wrong_direction_trips_fast(self):
    r = self._drive()
    out = self._ramp(r, 400, lambda i, t: -t, lambda i, e: -300. if e > 0 else 300., start=10.)
    drop = [m for m, _ in out].index(angle.MODE_STANDBY)
    assert drop <= angle.TRACK_HOLDOFF_S * 100 + angle.TRACK_WRONG_S * 100 + 5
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
    assert angle.TRACK_HOLDOFF_S * 100 + angle.TRACK_WRONG_S * 100 - 2 <= drop <= angle.TRACK_HOLDOFF_S * 100 + angle.TRACK_WRONG_S * 100 + 5
    assert self.causes[drop] == angle.Cause.TRACKING

  def test_holdoff_after_drive_start(self):
    r = self._drive()
    self._ramp(r, int(angle.TRACK_HOLDOFF_S * 100) - 2, lambda i, t: 0., lambda i, e: 0.)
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
    # r5 keeps the number it was measured with; r8n's is its simulated 0.20 (not measured on a car)
    assert angle.FIRMWARE_STEER_DELAYS[(0x0A, 0xF272)] == 0.33
    assert angle.FIRMWARE_STEER_DELAYS[(0x0C, 0x7D80)] == angle.STEER_ACTUATOR_DELAY_R8N == 0.20

  def test_unknown_until_ident(self):
    fb = AngleFeedback()
    assert fb.steer_actuator_delay is None and fb.firmware is None
    for c in range(3):
      _feed(fb, [(angle.FB_FAST_ADDR, fast(c))])
    assert fb.steer_actuator_delay is None
    _feed(fb, [(angle.FB_SLOW_ADDR, slow(3, Page.LOOP)), (angle.FB_FAST_ADDR, fast(3))])
    assert fb.steer_actuator_delay is None

  @pytest.mark.parametrize("build,cal_id,delay", [(0x0A, 0xF272, 0.33), (0x0C, 0x7D80, 0.20), (0x0C, 0xDAA2, 0.25)])
  def test_reported_firmware(self, build, cal_id, delay):
    fb = _ready_fb(build=build)
    _feed(fb, [(angle.FB_SLOW_ADDR, slow(3, payload=[build, *cal_id.to_bytes(2, "big")])), (angle.FB_FAST_ADDR, fast(3))])
    assert fb.ready and fb.firmware == (build, cal_id) and fb.steer_actuator_delay == delay

  def test_pair_without_a_number_keeps_the_default(self, monkeypatch):
    # an accepted pair missing from the table (a table edit forgotten): the CarParams delay stands
    monkeypatch.setattr(angle, "FIRMWARE_STEER_DELAYS", {(0x0A, 0xF272): 0.33})
    fb = _ready_fb(build=0x0C)
    assert fb.ready and fb.firmware == (0x0C, 0x7D80) and fb.steer_actuator_delay is None

  def test_refused_firmware_has_no_delay(self):
    # an unknown CAL_ID or BUILD, or the EPS refusing its own block: never DRIVE, and no number either
    fb = _ready_fb(build=0x0C)
    _feed(fb, [(angle.FB_SLOW_ADDR, slow(3, payload=[0x0C, *(0x7D80).to_bytes(2, "big")])), (angle.FB_FAST_ADDR, fast(3))])
    assert fb.steer_actuator_delay == 0.20
    _feed(fb, [(angle.FB_SLOW_ADDR, slow(4, payload=[0x0C, *(0xA07B).to_bytes(2, "big")])), (angle.FB_FAST_ADDR, fast(4))])
    assert fb.permanent_fault and fb.steer_actuator_delay is None
    fb = _ready_fb(build=0x0C)
    _feed(fb, [(angle.FB_SLOW_ADDR, slow(3, payload=[0x0C, *(0x7D80).to_bytes(2, "big")])),
               (angle.FB_FAST_ADDR, fast(3, Reason.CAL_INVALID))])
    assert fb.permanent_fault and fb.steer_actuator_delay is None
    fb = AngleFeedback()
    _feed(fb, [(angle.FB_SLOW_ADDR, slow(0, build=0x0D)), (angle.FB_FAST_ADDR, fast(0))])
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
    assert [(x["build"], x["cal_id"], x["cal"], x["steer_actuator_delay"]) for x in ev] == [(0x0C, 0x7D80, "cal_target_r8n", 0.20)]
    assert all(x["car_params_delay"] == angle.STEER_ACTUATOR_DELAY for x in ev)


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
    assert angle.BUILD_IDS == (0x0A, 0x0C)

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
  """Rev 2.4 item 7b: the plan is blended in from the wheel over ENGAGE_FADE_S after DRIVE starts (fade24.py)."""

  def test_fade_profile(self):
    r = Run()
    for _ in range(angle.STANDBY_HOLD_FRAMES):
      r.step(wheel=2.)
    first = r.step(wheel=2., desired=8.)
    assert first == (angle.MODE_DRIVE, 20)   # the first DRIVE target is the wheel, as before
    targets = [r.step(wheel=2., desired=8., reason=Reason.STEERING, theta_deg=2., running=True, u=100.)[1] / 10.
               for _ in range(200)]
    n = round(angle.ENGAGE_FADE_S * 100)
    for i in (10, n // 4, n // 2, 3 * n // 4):
      want = 2. + angle.smoothstep((i + 1) / n) * 6.
      assert abs(targets[i] - want) <= 0.1, (i, targets[i], want)
    assert all(abs(t - 8.) <= 0.05 for t in targets[n + 5:])
    # monotone, no overshoot
    assert all(b >= a for a, b in zip(targets, targets[1:], strict=False)) and max(targets) <= 8.

  def test_smoothstep(self):
    assert angle.smoothstep(-1.) == 0. and angle.smoothstep(0.) == 0. and angle.smoothstep(1.) == 1. and angle.smoothstep(2.) == 1.
    assert angle.smoothstep(0.5) == 0.5
