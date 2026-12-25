"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The angle EPS V6 (build 0x16) on the car side, package W7 of eps_angle v6_2026-12-21 V6_IMPL_SPEC.md: page LIMIT
(decode_slow, AngleFeedback), the images' D03 rows and the log-only checks (angle_v6.LimitWatch), and that none of it
changes what the car side sends, refuses or raises.
"""
import importlib.util
import json
import os
import struct
import random

import pytest

from opendbc.car.mazda import angle, angle_v6
from opendbc.car.mazda.angle import AngleFeedback, Page, Reason
from opendbc.car.mazda.angle_v6 import LimitWatch
from opendbc.car.mazda.tests.test_mazda_angle import READY_CTRS, _feed, _ready_fb, fast, slow, speed_payload
from opendbc.car.mazda.tests.test_mazda_angle_stack import AngleEpsCar, _sine, phase, run

# the spec's consts (eps_angle cfw spec30, V6 on) and D03's tables, read only by the tests that check a value against them
SPEC30 = os.environ.get("EPS_SPEC30_DIR", "")
D03_JSON = os.environ.get("EPS_D03_JSON", "")
# D09's tables (the ROM R row, D11 H1): EPS_D09_JSON, else beside D03's
D09_JSON = os.environ.get("EPS_D09_JSON") or (os.path.join(os.path.dirname(D03_JSON), "D09_tables.json") if D03_JSON else "")
# the raised image's row as the older sets had it: no end of the raise, stock's rate, sets 5 and 8
OLD_R = {**{k: x for k, x in angle_v6.V6_ROWS["R-S1"].items() if k != "v_end"}, "raise_mask": 0x120, "rl6": (angle_v6.RL_Q10_STOCK,) * 6}
# D03's raised rows (2026-12-21), which D07 replaced for R-S1 and R-S2: cal_over_rom is checked on them against D09 8
D03_ROWS = {"R-S1": {**OLD_R, "axis6": (0, 40, 80, 120, 160, 240), "ceil6": (1951, 1951, 1379, 964, 964, 862)},
            "R-S2": {**OLD_R, "axis6": (0, 40, 80, 120, 160, 240), "raise_mask": 0x020, "ceil6": (2208, 2208, 1720, 1247, 1078, 862)}}
# the spec's name for each image's calibration: R-S1 and R-S2 carry D07's rows (consts V6_D07)
SPEC_CAL = {"K-S0": "K-S0", "R-S0": "R-S0", "R-S1": "R-S1-d07", "R-S2": "R-S2-d07"}


# rom_line_fw (spec30 consts, the firmware's Q15 interpolation) pinned at speeds where it differs from the floor form, and
# on an adversarial table (steep, rising and falling, one-wide segments, negative values, the s16 ends)
ROM_FW_STOCK = {42: 1707, 45: 1682, 61: 1544, 94: 1018, 99: 888, 100: 862, -700: 1724, 700: 862}
ROM_FW_R = {42: 2178, 79: 1729, 113: 1321, 166: 1061, 167: 1055, 190: 921, 199: 868, 200: 862}
ADV_AXIS = (0, 7, 13, 50, 51, 300, 301, 599, 600)
ADV_VALS = (2208, 1, 2207, 3, 2205, -5, 862, -2048, 2047)
ROM_FW_ADV = {-600: 2208, -272: 2208, 0: 2208, 6: 317, 7: 1, 12: 1839, 13: 2207, 49: 63, 50: 3, 51: 2205, 275: 217, 276: 209,
              299: 4, 300: -5, 301: 862, 303: 843, 324: 638, 390: -7, 398: -85, 496: -1042, 552: -1589, 598: -2038, 599: -2048,
              600: 2047, 639: 2047}
# the raw speeds where S0 (and every image unraised) sits 2 u under the stock word (spec30 consts.S0_GAP2); 0 or 1 elsewhere
S0_GAP2 = (45, 48, 50, 53, 55, 56, 58, 61, 63, 64, 66, 69, 72, 81, 87, 88, 94)


def _ranges(vs):
  out = []
  for v in vs:
    if out and out[-1][1] == v - 1:
      out[-1][1] = v
    else:
      out.append([v, v])
  return out
LIMIT_KEYS = {"set_id", "env_k", "limit_flags", "raised", "c6_ok", "zone", "twin", "rel_x", "rate", "hand_limit"}


def _s12(x):
  return x - 0x1000 if x & 0x800 else x


def decode_slow_v53(dat, build=None):
  """angle.decode_slow as the V6 gate shipped it (opendbc 570495cd04, the V5.3 candidate's), frozen: every page of every build
  before 0x16, and every page but LIMIT of 0x16, must decode to exactly this. Its default branch (any other page) gives the
  common fields only."""
  page = dat[1] >> 5
  d = {"layout": dat[0] >> 4, "counter": dat[0] & 0xF, "page": page,
       "tgt_clamp": bool(dat[1] & 0x10), "at_limit": (dat[0] >> 4) == 5 and bool(dat[1] & 0x8), "stock_clip": bool(dat[1] & 0x4),
       "rl_active": bool(dat[1] & 0x2), "d_sat": bool(dat[1] & 0x1), "slot": int.from_bytes(dat[2:4], "big", signed=True)}
  v53 = build is not None and build >= 0x15
  if page == 0:
    d.update(build=dat[4], cal_id=int.from_bytes(dat[5:7], "big"))
  elif page == 1:
    d.update(authority=dat[4], law_latched=bool(dat[5] & 0x80), seeds=dat[5] & 0x7F, driver=int.from_bytes(dat[6:7], "big", signed=True))
  elif page == 2:
    w = int.from_bytes(dat[4:7], "big")
    d.update(i_term=_s12(w >> 12), d_pre=_s12(w & 0xFFF))
  elif page == 3:
    d.update(motor=int.from_bytes(dat[4:6], "big", signed=True), shaper_clamp=bool(dat[6] & 0x1), hands=(dat[6] >> 1) & 0x3,
             drv_oppose=bool(dat[6] & 0x8), assist=bool(dat[6] & 0x40))
    if v53:
      d.update(set_bad=bool(dat[6] & 0x10), fine_bad=bool(dat[6] & 0x20), limp=bool(dat[6] & 0x80))
  elif page == 4:
    sel = (dat[6] >> 1) & 0xF
    if not v53 or sel <= 10:
      d.update(trim_deg=int.from_bytes(dat[4:6], "big", signed=True) / 4096)
    d.update(trim_learn=bool(dat[6] & 0x1))
    if v53:
      d.update(auth_lost=bool(dat[6] & 0x20), motor_mode=bool(dat[6] & 0x40), service=bool(dat[6] & 0x80))
      if sel <= 10:
        d.update(assist_set=sel)
      else:
        d.update(meas=sel)
        if sel in (11, 14):
          lag = int.from_bytes(dat[4:5], "big", signed=True)
          d.update({"lag16": None if lag == -128 else lag, "abs_ok_b" if sel == 11 else "fine_bad_raw": dat[5]})
        elif sel == 12:
          d.update(coarse_offset=int.from_bytes(dat[4:6], "big", signed=True))
        elif sel == 13:
          d.update(coarse_conf=int.from_bytes(dat[4:6], "big"))
        elif sel == 15:
          d.update(pass_timer=int.from_bytes(dat[4:6], "big"))
  elif page == 5:
    w = int.from_bytes(dat[4:7], "big")
    d.update(speed_bad=bool(w >> 23 & 1), speed_subst=bool(w >> 22 & 1), speed_target_kph=(w >> 10 & 0x3FF) * 0.5,
             speed_used_kph=(w & 0x3FF) * 0.5)
    if v53:
      d.update(auth_held=bool(w >> 20 & 1))
  return d


def slow_frame_ok_v53(s):
  """angle.slow_frame_ok as it shipped with the V6 gate (layout 5, pages 0-5, BUILDS 0x13-0x16): page 6 is a frame it does
  not speak."""
  if s["layout"] != 5 or s["page"] > 5:
    return False
  if s["page"] == 0:
    return s["build"] in (0x13, 0x14, 0x15, 0x16)
  return s["counter"] != 0


def cal_of(image):
  return angle.CAL_IDS_V6[angle.V6_IMAGES.index(image)]


@pytest.fixture
def k_s0_listed(monkeypatch):
  """The K-S0 proof fixture beside the car images, as if listed, for the checks of an image that raises nothing."""
  cal_id = 0x6111
  assert "K-S0" not in angle.V6_IMAGES and cal_id not in angle.CAL_IDS_V6
  monkeypatch.setattr(angle, "CAL_IDS_V6", (*angle.CAL_IDS_V6, cal_id))
  monkeypatch.setattr(angle, "V6_IMAGES", (*angle.V6_IMAGES, "K-S0"))
  monkeypatch.setitem(angle.FIRMWARES, (angle.V6_BUILD, cal_id), "v6_K-S0")
  monkeypatch.setitem(angle.V6_CLAMP, (angle.V6_BUILD, cal_id), next(iter(angle.V6_CLAMP.values())))   # an image without its row never steers


def limit_payload(set_id=5, env_k=512, raised=True, c6_ok=True, zone=False, twin=False, rel_x=0, rate=False, hand_limit=False):
  """Page LIMIT's bytes 4-6 as V6-T1 builds them (spec30 angle_ref_mazda.limit_page, cave53.c frame_slow_v53)."""
  b6 = int(raised) | int(c6_ok) << 1 | int(zone) << 2 | int(twin) << 3 | (rel_x & 3) << 4 | int(rate) << 6 | int(hand_limit) << 7
  return [set_id & 0xFF, min(env_k >> 2, 255), b6]


def limit_frame(c, **kw):
  return slow(c, Page.LIMIT, payload=limit_payload(**kw))


def _frames():
  """Every page 0-7 with every byte 6 (two byte-4/5 patterns), and random frames of every page and layout."""
  out = [slow(3, p, payload=[b4, b5, b6]) for p in range(8) for b6 in range(256) for b4, b5 in ((0x5A, 0xA5), (0x00, 0xFF))]
  rng = random.Random(6)
  out += [bytes(rng.randrange(256) for _ in range(8)) for _ in range(4000)]
  return out


def _spec_consts():
  path = os.path.join(SPEC30, "consts.py")
  if not SPEC30 or not os.path.exists(path):
    pytest.skip("EPS_SPEC30_DIR does not name the eps_angle spec30 tree")
  s = importlib.util.spec_from_file_location("eps_spec30_consts", path)
  mod = importlib.util.module_from_spec(s)
  s.loader.exec_module(mod)
  return mod


class TestDecode:
  def test_old_builds_decode_as_before(self):
    # every build before 0x16 (and a page before any IDENT) decodes every frame, page 6 included, exactly as before
    for dat in _frames():
      for build in (None, 0x13, 0x14, 0x15):
        assert angle.decode_slow(dat, build) == decode_slow_v53(dat, build), (dat.hex(), build)

  def test_v6_adds_only_the_limit_fields_and_law_suspect(self):
    for dat in _frames():
      new, old = angle.decode_slow(dat, 0x16), decode_slow_v53(dat, 0x16)
      if dat[1] >> 5 == Page.LIMIT:
        assert {k: new[k] for k in old} == old and set(new) - set(old) == LIMIT_KEYS, dat.hex()
      elif dat[1] >> 5 == Page.SPEED:
        assert new == {**old, "law_suspect": bool(dat[4] & 0x20)}, dat.hex()
      else:
        assert new == old, dat.hex()

  def test_a_host_without_page_6(self):
    # The V6 gate's decoder (no LIMIT page) takes page 6 through its default branch: the common fields only, nothing read
    # from bytes 4-6. Its frame check then refuses the frame (pages 0-5 only), which on the controller is a build it does not
    # speak (sticky, Cause.BUILD) and on the panda the same (MAZDA_ANGLE_PAGE_LAST). Such a host never steers a V6 EPS: a host
    # before the gate refuses its IDENT page first (BUILD_NEW), so page 6 adds no refusal there.
    dat = limit_frame(3, zone=True, rate=True)
    old = decode_slow_v53(dat, 0x16)
    assert set(old) == {"layout", "counter", "page", "tgt_clamp", "at_limit", "stock_clip", "rl_active", "d_sat", "slot"}
    assert not slow_frame_ok_v53(old)
    # this side: a status frame from V6, its fields decoded
    assert angle.slow_frame_ok(angle.decode_slow(dat, 0x16)) and Page.LIMIT in angle.BUILD_PAGES[0x16]
    assert all(Page.LIMIT not in angle.BUILD_PAGES[b] for b in (0x13, 0x14, 0x15))
    assert not angle.slow_frame_ok(angle.decode_slow(slow(3, 7), 0x16))

  def test_limit_page_fields(self):
    for set_id in (0, 1, 5, 8, 10, 15, 255):
      for env_k in (0, 16, 32, 64, 128, 256, 273, 512):
        for b6 in range(256):
          kw = {"raised": bool(b6 & 1), "c6_ok": bool(b6 & 2), "zone": bool(b6 & 4), "twin": bool(b6 & 8),
                "rel_x": (b6 >> 4) & 3, "rate": bool(b6 & 64), "hand_limit": bool(b6 & 128)}
          d = angle.decode_slow(limit_frame(5, set_id=set_id, env_k=env_k, **kw), 0x16)
          assert (d["page"], d["set_id"], d["env_k"], d["limit_flags"]) == (Page.LIMIT, set_id, (env_k >> 2) << 2, b6)
          assert {k: d[k] for k in kw} == kw
    # 273 (the narrowest zone) reads back as 272; bit 7 (stock's limit after a hand) stands beside RAISED and changes no other
    assert angle.decode_slow(limit_frame(5, env_k=273), 0x16)["env_k"] == 272
    d = angle.decode_slow(slow(5, Page.LIMIT, payload=[5, 128, 0x80]), 0x16)
    assert d["limit_flags"] == 0x80 and d["hand_limit"] and not any(d[k] for k in ("raised", "c6_ok", "zone", "twin", "rate")) and d["rel_x"] == 0

  def test_limit_page_keeps_the_frame_header(self):
    # the TRIM-id frame's byte 1 flags and the slot stay (the page id alone changes)
    d = angle.decode_slow(slow(5, Page.LIMIT, payload=limit_payload(), tgt_clamp=True, at_limit=True), 0x16)
    assert (d["tgt_clamp"], d["at_limit"], d["slot"]) == (True, True, 0)

  def test_wire_bits_match_the_spec(self):
    C = _spec_consts()
    assert (C.PAGE_LIMIT, C.LIMIT_SUBPAGES, C.BUILD_ID_V6) == (Page.LIMIT, (3, 5), angle.V6_BUILD)
    # state v6f bits RAISED 1, ZONE 2, TWIN 4, RATE 8 go to the wire as RAISED | c6_ok << 1 | ZONE << 1 | TWIN << 1 | RATE << 6
    assert (C.V6F_RAISED, C.V6F_ZONE << 1, C.V6F_TWIN << 1) == (angle.V6_RAISED, angle.V6_ZONE, angle.V6_TWIN)


class TestFeedback:
  def test_limit_before_ident_is_kept_out(self):
    # a run joined late: a LIMIT page before any IDENT page passes (PAGES_ANY_BUILD) and is not read; the IDENT page decides
    fb = AngleFeedback()
    _feed(fb, [(angle.FB_SLOW_ADDR, limit_frame(7)), (angle.FB_FAST_ADDR, fast(7))])
    assert not fb.protocol_bad and not fb.build_bad and fb.limit is None and fb.limit_pages == 0

  def test_counted_and_logged(self, monkeypatch):
    logs = []
    monkeypatch.setattr(angle.carlog, "info", logs.append)
    monkeypatch.setattr(angle.carlog, "error", logs.append)
    fb = _ready_fb(build=angle.V6_BUILD)
    c = READY_CTRS[-1]
    pages = [dict(), dict(), dict(raised=False), dict(twin=True), dict(set_id=8)]
    for kw in pages:
      c = angle.next_counter(c)
      _feed(fb, [(angle.FB_SLOW_ADDR, limit_frame(c, **kw)), (angle.FB_FAST_ADDR, fast(c))])
    assert fb.limit_pages == len(pages) and fb.limit["set_id"] == 8 and fb.ready
    ev = [(x["event"], x.get("set"), x.get("raised")) for x in logs if isinstance(x, dict) and x["event"].startswith("mazdaAngleEps")
          and x["event"] != "mazdaAngleEpsFirmware"]
    assert ev == [("mazdaAngleEpsLimit", 5, True), ("mazdaAngleEpsLimit", 5, False), ("mazdaAngleEpsLimit", 5, True),
                  ("mazdaAngleEpsTwin", 5, None), ("mazdaAngleEpsLimit", 8, True)]

  def test_pass_timer_max(self):
    # MEAS_PASS (sub-page 7, untouched by V6): the latest and the largest this ignition (D05 M10)
    fb = _ready_fb(build=angle.V6_BUILD)
    c = READY_CTRS[-1]
    for t in (1200, 4100, 900):
      c = angle.next_counter(c)
      _feed(fb, [(angle.FB_SLOW_ADDR, slow(c, Page.TRIM, payload=[t >> 8, t & 0xFF, angle.MEAS_PASS << 1])),
                 (angle.FB_FAST_ADDR, fast(c))])
    assert (fb.pass_timer, fb.pass_timer_max) == (900, 4100)


STOCK_ROM = ((20, 40, 60, 80, 100, 120, 160, 200, 240), (1724, 1724, 1552, 1379, 862, 862, 862, 862, 862))
D09_ROM = (STOCK_ROM[0], (2208, 2208, 1900, 1720, 1360, 1300, 1095, 862, 862))      # D09 1.2: the numbers of TestTables are this table's


OLD_AXIS6 = (0, 40, 80, 120, 160, 240)                 # spec30's cave: one axis from 0, stock's row typed for it
OLD_STOCK_ROW = (OLD_AXIS6, (1724, 1724, 1379, 345, 345, 345))
OLD_ROWS = {n: {**angle_v6.V6_ROWS[n], "axis6": OLD_AXIS6, "ceil6": OLD_STOCK_ROW[1]} for n in ("K-S0", "R-S0")} | {
  "R-S1": {**OLD_R, "axis6": OLD_AXIS6, "ceil6": (1724, 1724, 1379, 964, 964, 862)},
  "R-S2": {**OLD_R, "axis6": OLD_AXIS6, "ceil6": (1724, 1724, 1379, 1247, 1078, 862), "raise_mask": 0x020}}


@pytest.fixture(autouse=True)
def spec30s_rows(request, monkeypatch):
  """Every class but TestRomPair and TestRows: the rows spec30 and D07 have, on which this file's numbers were worked out."""
  if request.cls in (TestRomPair, TestRows):
    return
  monkeypatch.setitem(angle_v6.ROM_TABLES, "R", D09_ROM)
  monkeypatch.setattr(angle_v6, "STOCK_ROW", OLD_STOCK_ROW)
  monkeypatch.setattr(angle_v6, "V6_ROWS", OLD_ROWS)


class TestRows:
  """The cave's rows as they are now, each with its own speeds (angle_v6_rows.py, generated)."""

  def test_stocks_row_follows_stocks_table(self):
    # what the EPS holds unraised: at most 2 u under the stock firmware's own word, never over it
    gap = [angle_v6.rom_limit(v, "K") - angle_v6.applied_limit("R-S1", v, False) for v in range(601)]
    assert min(gap) >= 0 and max(gap) <= 2
    assert all(angle_v6.applied_limit(n, v, True) == angle_v6.applied_limit("R-S1", v, False) for n in ("K-S0", "R-S0") for v in range(601))

  def test_the_old_speeds_with_the_new_values_are_found(self, monkeypatch):
    # the planted case: what stood here before, one axis typed for every row
    monkeypatch.setattr(angle_v6, "STOCK_ROW", (OLD_AXIS6, angle_v6.STOCK_ROW[1]))
    gap = [angle_v6.rom_limit(v, "K") - angle_v6.applied_limit("R-S1", v, False) for v in range(601)]
    assert max(gap) > 300
    with pytest.raises(AssertionError):
      self.test_stocks_row_follows_stocks_table()

  def test_every_row_names_its_speeds(self):
    assert all(len(r["axis6"]) == len(r["ceil6"]) == len(r["rl6"]) == 6 for r in angle_v6.V6_ROWS.values())
    assert angle_v6.V6_ROWS["R-S1"]["axis6"] == angle_v6.STOCK_ROW[0]     # one axis in the cave's code
    with pytest.raises(TypeError):
      angle_v6.interp6(angle_v6.STOCK_ROW[1], 100)                       # values without their speeds

  def test_the_raise_ends_at_105(self):
    # from there the cave takes stock's row, raised or not; without the end in the table the host's line would be too high
    end = angle_v6.V6_ROWS["R-S1"]["v_end"]
    assert end == angle_v6.RAISE_END_RAW == 210
    raised, stock = ([angle_v6.applied_limit("R-S1", v, x) for v in range(601)] for x in (True, False))
    assert raised[end:] == stock[end:] and all(raised[v] > stock[v] for v in range(80, end - 1))
    early = {**angle_v6.V6_ROWS["R-S1"], "v_end": 180}                  # planted: the end 15 km/h too early
    assert angle_v6.ceiling(early, 180, True) < angle_v6.ceiling(angle_v6.V6_ROWS["R-S1"], 180, True)

  def test_the_raised_rate(self):
    # faster than stock's 909 counts/s up to 60 km/h, never slower, only while it raises
    got = {v: angle_v6.applied_slew("R-S1", v, True) for v in range(601)}
    assert all(got[v] == angle_v6.STOCK_SLEW_CNT for v in range(120, 601)) and min(got.values()) == angle_v6.STOCK_SLEW_CNT
    assert (got[80], got[90]) == (1500, 1364) and 1500 <= got[40] <= 1521
    assert all(angle_v6.applied_slew("R-S1", v, False) == angle_v6.STOCK_SLEW_CNT for v in range(601))

  def test_the_raised_row_is_the_sets(self):
    # at its knots, never under stock's, never over the ROM: the ROM then binds nowhere
    axis, ceil = angle_v6.V6_ROWS["R-S1"]["axis6"], angle_v6.V6_ROWS["R-S1"]["ceil6"]
    assert [angle_v6.applied_limit("R-S1", v, True) for v in axis] == [max(c, angle_v6.STOCK_FLOOR) for c in ceil]
    assert all(angle_v6.applied_limit("R-S1", v, True) >= angle_v6.applied_limit("R-S1", v, False) for v in range(601))
    assert angle_v6.cal_over_rom("R-S1") == []


class TestRomPair:
  def test_speeds_and_values_are_one_pair(self):
    """Nine each, speeds that rise. Stock's (every V5.x and K image) as the stock firmware has it; the raised one never under it."""
    assert set(angle_v6.ROM_TABLES) == {"K", "R"} == {r["rom"] for r in angle_v6.V6_ROWS.values()}
    assert angle_v6.ROM_TABLES["K"] == STOCK_ROM
    for axis, vals in angle_v6.ROM_TABLES.values():
      assert len(axis) == len(vals) == 9 and all(b > a for a, b in zip(axis, axis[1:], strict=False))
    assert all(angle_v6.rom_limit(v, "R") >= angle_v6.rom_limit(v, "K") for v in range(601))

  def test_the_raised_table_on_stocks_speeds_is_wrong(self):
    # what the host worked out while it knew one axis for every table
    speeds, vals = angle_v6.ROM_TABLES["R"]
    if speeds == STOCK_ROM[0]:
      pytest.skip("this raised image has stock's speeds")
    off = [abs(angle_v6.rom_line(STOCK_ROM[0], vals, v) - angle_v6.rom_limit(v, "R")) for v in range(601)]
    assert max(off) > 100

  @pytest.mark.parametrize("rom,env", [("K", "EPS_STOCK_IMAGE"), ("R", "EPS_V6_IMAGE")])
  def test_the_limit_is_the_images_at_every_speed(self, rom, env):
    """At all 601 speeds, against both copies of the table in the image's bytes, by the spec's own arithmetic."""
    if not os.environ.get(env):
      pytest.skip(f"{env} does not name an image")
    with open(os.environ[env], "rb") as f:
      img = f.read()
    for at in (0x5665A, 0x1D11A):
      w = struct.unpack_from(">18h", img, at)
      for v in range(601):
        i = next((k for k in range(9) if v < w[k]), 9)
        if i in (0, 9):
          want = w[9] if i == 0 else w[17]
        else:
          x0, x1, y0, y1 = w[i - 1], w[i], w[i + 8], w[i + 9]
          step = ((v - x0) * ((abs(y1 - y0) << 15) // (x1 - x0))) >> 15
          want = y0 + step if y1 >= y0 else y0 - step
        assert angle_v6.rom_limit(v, rom) == want, (hex(at), v)

  def test_a_row_with_speeds_of_its_own(self, monkeypatch):
    # D24's set E3: the ceiling row on 20 40 45 60 80 120 km/h; the limit it gives is the set's own at its knots
    axis, ceil = (40, 80, 90, 120, 160, 240), (1724, 1379, 1190, 1193, 1016, 782)
    row = {**OLD_R, "axis6": axis, "ceil6": ceil}
    monkeypatch.setitem(angle_v6.V6_ROWS, "R-S1", row)
    monkeypatch.setitem(angle_v6.ROM_TABLES, "R", ((40, 80, 90, 100, 120, 160, 200, 220, 240), (1725, 1379, 1236, 1214, 1217, 1036, 917, 862, 862)))
    got = {v: angle_v6.applied_limit("R-S1", v, True) for v in range(601)}
    assert [got[v] for v in (0, *axis[:5])] == [1724, *ceil[:5]] and all(got[v] == 862 for v in range(215, 601))
    for kph, want in ((42.5, 1284), (55, 1192), (70, 1104), (85, 986), (100, 899), (105, 869)):
      assert abs(got[int(kph * 2)] - want) <= 1, kph
    assert angle_v6.cal_over_rom("R-S1") == []


class TestTables:
  def test_images(self):
    assert set(angle.V6_IMAGES) <= set(angle_v6.V6_ROWS) and len(set(angle.CAL_IDS_V6)) == len(set(angle.V6_IMAGES))
    for cal_id, name in zip(angle.CAL_IDS_V6, angle.V6_IMAGES, strict=True):
      assert angle_v6.image_of((angle.V6_BUILD, cal_id)) == name
      assert angle.FIRMWARES[(angle.V6_BUILD, cal_id)] == "v6_" + name
    assert angle_v6.image_of((0x15, angle.CAL_ID_R9G)) is None and angle_v6.image_of((0x16, 0x1234)) is None
    assert angle_v6.image_of(None) is None

  def test_s0_and_unraised_are_the_stock_line(self):
    # D03 section 7: S0 is stock-equal (never above the firmware's stock word; 2 u under it at S0_GAP2, else 0 or 1; the
    # two S0 images identical); unraised, every image is
    for v in range(angle_v6.SPEED_MAX_RAW + 1):
      stock = angle_v6.rom_limit(v, "K")
      for name in angle_v6.V6_ROWS:
        gap = stock - angle_v6.applied_limit(name, v, False)
        assert gap == 2 if v in S0_GAP2 else 0 <= gap <= 1, (name, v, gap)
        assert angle_v6.applied_slew(name, v, False) == 909
      for name in ("K-S0", "R-S0"):
        assert angle_v6.applied_limit(name, v, True) == angle_v6.applied_limit("K-S0", v, False), (name, v)
        assert angle_v6.applied_slew(name, v, True) == 909

  def test_raised_rows(self):
    # D07's C1 / C2: the stock rows to the 40 km/h knot, raised from 60 km/h; R-S2 at 100 km/h is held by the ROM (862 < its
    # cal row); the slew is stock's 909 counts/s at every knot
    assert [angle_v6.applied_limit("R-S1", v, True) for v in (0, 40, 80, 120, 240, 600)] == [1724, 1724, 1379, 964, 862, 862]
    assert [angle_v6.applied_limit("R-S2", v, True) for v in (0, 40, 80, 120, 160)] == [1724, 1724, 1379, 1247, 1078]
    assert angle_v6.applied_limit("R-S2", 200, True) == 862 == angle_v6.rom_limit(200, "R")
    for name in angle_v6.V6_ROWS:
      assert [angle_v6.applied_slew(name, v, True) for v in range(angle_v6.SPEED_MAX_RAW + 1)] == [909] * 601, name
      for v in range(angle_v6.SPEED_MAX_RAW + 1):
        assert angle_v6.applied_limit(name, v, True) <= min(2208, angle_v6.rom_limit(v, angle_v6.V6_ROWS[name]["rom"]))

  def test_rom_line_is_the_firmwares(self):
    # the Q15 interpolation (init 0x36068, 0x35D14), pinned from spec30 consts.rom_line_fw: up to 1 u above the floor form
    assert {v: angle_v6.rom_limit(v, "K") for v in ROM_FW_STOCK} == ROM_FW_STOCK
    assert {v: angle_v6.rom_limit(v, "R") for v in ROM_FW_R} == ROM_FW_R
    assert {v: angle_v6.rom_line(ADV_AXIS, ADV_VALS, v) for v in ROM_FW_ADV} == ROM_FW_ADV
    floor = {rom: [v for v in range(601) if angle_v6.rom_limit(v, rom) != _rom_floor(rom, v)] for rom in "KR"}
    assert (len(floor["K"]), len(floor["R"])) == (57, 93)
    assert all(angle_v6.rom_limit(v, rom) - _rom_floor(rom, v) == 1 for rom in "KR" for v in floor[rom])

  def test_rom_line_against_the_spec(self):
    C = _spec_consts()
    for v in range(-700, 701):
      assert (angle_v6.rom_limit(v, "K"), angle_v6.rom_limit(v, "R")) == (C.rom_limit_fw(v, 0), C.rom_limit_fw(v, 1)), v
      assert angle_v6.rom_line(ADV_AXIS, ADV_VALS, v) == C.rom_line_fw(ADV_AXIS, ADV_VALS, v), v

  def test_rom_r_is_d09s(self):
    # D11 H1: the 200 knot is 862 (D09 1.2), so the ROM line is 862 from 100 km/h; a raised row is min(row, ROM) everywhere
    assert all(angle_v6.rom_limit(v, "R") == 862 for v in range(200, 601))
    assert angle_v6.rom_limit(199, "R") > 862
    row = angle_v6.V6_ROWS["R-S1"]
    for v in range(angle_v6.SPEED_MAX_RAW + 1):
      want = min(row["d_max"], max(angle_v6.interp6(row["ceil6"], v, row["axis6"]), row["ceil_floor"]), angle_v6.rom_limit(v, "R"))
      assert angle_v6.applied_limit("R-S1", v, True) == want, v

  def test_rom_r_against_d09(self):
    if not D09_JSON or not os.path.exists(D09_JSON):
      pytest.skip("EPS_D09_JSON does not name decisions/D09_tables.json")
    with open(D09_JSON) as f:
      d09 = json.load(f)
    assert (tuple(d09["rom"]["axis_raw"]), tuple(d09["rom"]["rom_r_vals"])) == D09_ROM
    # D09 8's ranges are on D03's rows in the floor form; the firmware's line starts each falling-segment range one raw
    # speed later (R-S1 190, R-S2's third 167), never earlier
    for name, want in d09["cal_over_rom_raw_ranges"].items():
      if name in angle_v6.V6_ROWS:
        got = _ranges(angle_v6.cal_over_rom(name, {**angle_v6.V6_ROWS, **D03_ROWS}))
        assert [hi for _, hi in got] == [hi for _, hi in want] and all(0 <= g[0] - w[0] <= 1 for g, w in zip(got, want, strict=True))

  def test_cal_over_rom(self):
    # D11 H4: where the ROM binds (STOCK_CLIP may set), against the firmware's ROM line. On D03's rows: D09 8's ranges in
    # the firmware form (R-S1 190..239; R-S2 41..79, 81..113, 167..239); on D07's rows (the stock rows to 40 km/h) R-S2's
    # low ranges are gone
    rows = {**angle_v6.V6_ROWS, **D03_ROWS}
    assert _ranges(angle_v6.cal_over_rom("R-S1", rows)) == [[190, 239]]
    assert _ranges(angle_v6.cal_over_rom("R-S2", rows)) == [[41, 79], [81, 113], [167, 239]]
    assert [_ranges(angle_v6.cal_over_rom(n)) for n in ("K-S0", "R-S0", "R-S1", "R-S2")] == [[], [], [[190, 239]], [[167, 239]]]
    for name in angle_v6.V6_ROWS:
      over = set(angle_v6.cal_over_rom(name))
      for v in range(angle_v6.SPEED_MAX_RAW + 1):
        rom = angle_v6.rom_limit(v, angle_v6.V6_ROWS[name]["rom"])
        assert (angle_v6.applied_limit(name, v, True) == rom and v in over) or v not in over, (name, v)

  def test_rate_line(self):
    # 1.5 x rate_row + 5 deg/s; rate_row 250 deg/s (the cap) at a crawl, the panda's sustained rate above it
    assert angle_v6.rate_limit_deg_s(0) == pytest.approx(380.)
    assert angle_v6.rate_row_deg_s(240) == pytest.approx(25.6, abs=0.01) and angle_v6.rate_limit_deg_s(240) == pytest.approx(43.4, abs=0.01)
    rows = [angle_v6.rate_row_deg_s(v) for v in range(601)]
    assert all(a >= b for a, b in zip(rows, rows[1:], strict=False)) and angle_v6.rate_row_deg_s(-5) == rows[0]

  def test_against_the_spec(self):
    C = _spec_consts()
    assert ((C.AXIS6, C.STK6), C.STK_FLOOR, C.RL6_CAP) == (angle_v6.STOCK_ROW, angle_v6.STOCK_FLOOR, angle_v6.RL6_CAP)
    assert C.RECIP6 == tuple((1 << 16) // (b - a) for a, b in zip(OLD_AXIS6, OLD_AXIS6[1:], strict=False))
    assert (C.STOCK_LIM_AXIS, C.STOCK_LIM_VALS, C.ROM_R_VALS) == (*STOCK_ROM, D09_ROM[1])
    for name, row in angle_v6.V6_ROWS.items():
      cal = C.V6_CALS[SPEC_CAL[name]]
      c6 = cal["cal6"]
      assert (row["rom"], row["d_max"], row["raise_mask"], row["ceil_floor"], list(row["ceil6"]), list(row["rl6"])) == \
        ("KR"[cal["rom_variant"]], cal["main"]["d_max"], c6["raise_mask"], c6["ceil_floor"], c6["ceil6"], c6["rl6"]), name
      for v in range(C.SPEED_MAX_RAW + 1):
        assert angle_v6.applied_limit(name, v, True) == min(C.cal_row_v6(SPEC_CAL[name], v), C.rom_limit_fw(v, cal["rom_variant"])), \
          (name, v)
      # the spec's accepted ROM excess (V6_ROM_EXCEED, on the firmware's ROM line) is exactly cal_over_rom
      assert angle_v6.cal_over_rom(name) == list(C.V6_ROM_EXCEED[SPEC_CAL[name]][0]), name
    for name in D03_ROWS:
      assert angle_v6.cal_over_rom(name, {**angle_v6.V6_ROWS, **D03_ROWS}) == list(C.V6_ROM_EXCEED[name][0]), name
    assert C.S0_GAP2 == S0_GAP2
    for tab in [angle_v6.STOCK_ROW[1], *(r["ceil6"] for r in angle_v6.V6_ROWS.values()), *(r["rl6"] for r in angle_v6.V6_ROWS.values())]:
      assert [angle_v6.interp6(tab, v, OLD_AXIS6) for v in range(601)] == [C.interp6(tab, v) for v in range(601)]
    rate_row = C.gen_rate_row()
    assert [round(angle_v6.rate_row_deg_s(v) * angle_v6.RATE_Q8_CAP / 250) for v in range(601)] == rate_row

  def test_against_d03(self):
    if not D03_JSON or not os.path.exists(D03_JSON):
      pytest.skip("EPS_D03_JSON does not name decisions/D03_tables.json")
    with open(D03_JSON) as f:
      d03 = json.load(f)
    # D03's ROM R row and its R-S1 / R-S2 rows are superseded (D09 1.2, D07): its S0 rows and axis stand
    assert tuple(d03["cal6_axis_raw"]) == OLD_AXIS6
    for name, img in d03["images"].items():
      if name not in ("K-S0", "R-S0"):
        assert {**angle_v6.V6_ROWS, **D03_ROWS}[name]["ceil6"] == tuple(img["cal6"]["ceil6"]), name
        continue
      row, c6 = angle_v6.V6_ROWS[name], img["cal6"]
      assert (row["rom"], row["d_max"], row["raise_mask"], row["ceil_floor"], list(row["ceil6"]), list(row["rl6"])) == \
        (d03["rom"]["variants"][str(img["rom_variant"])]["name"], img["main"]["d_max"], c6["raise_mask"], c6["ceil_floor"],
         c6["ceil6"], c6["rl6"]), name


class WatchRun:
  """A V6 run (IDENT with an image's CAL_ID) through AngleFeedback and a LimitWatch, one carState frame a step."""

  def __init__(self, image="R-S1", reason=Reason.STEERING):
    cal_id = cal_of(image)
    self.fb = AngleFeedback()
    _feed(self.fb, [(angle.FB_SLOW_ADDR, slow(0, payload=[angle.V6_BUILD, *cal_id.to_bytes(2, "big")])),
                    (angle.FB_FAST_ADDR, fast(0, reason))])
    self.c, self.reason = 0, reason
    self.w = LimitWatch()
    self.fb._test_no_speed = True
    for _ in READY_CTRS:
      self.step()

  def step(self, wheel=0., v_kph=50., pressed=False, page=None, reason=None, cnt=None):
    self.c = angle.next_counter(self.c)
    frames = [(angle.FB_FAST_ADDR, fast(self.c, self.reason if reason is None else reason))]
    if page is not None:
      frames.insert(0, (angle.FB_SLOW_ADDR, page(self.c)))
    _feed(self.fb, frames, speed=v_kph)
    self.w.update(self.fb, v_kph / 3.6, wheel, pressed, cnt)


class TestWatch:
  def test_limit_flags_counted(self):
    r = WatchRun()
    pages = [(dict(zone=True), False), (dict(zone=True), True), (dict(rate=True), False), (dict(twin=True), False), (dict(), False),
             (dict(zone=True, rate=True), False)]
    for kw, pressed in pages:
      r.step(page=lambda c, kw=kw: limit_frame(c, **kw), pressed=pressed)
      r.step(pressed=pressed)   # a frame with no new page counts nothing
    w = r.w
    assert (w.limit_pages, w.zone_pages, w.rate_pages, w.twin_pages, w.flag_pages_hands_off) == (6, 3, 2, 1, 4)

  def test_speed_cross_check(self):
    r = WatchRun()
    assert r.w.speed_diff is None
    r.step(page=lambda c: slow(c, Page.SPEED, payload=speed_payload(50.)), v_kph=48.)
    assert r.w.speed_diff == pytest.approx(2.) and r.w.speed_pages_over == 0
    r.step(page=lambda c: slow(c, Page.SPEED, payload=speed_payload(40.)), v_kph=43.)
    assert r.w.speed_diff == pytest.approx(-3.) and r.w.speed_diff_max == pytest.approx(3.) and r.w.speed_pages_over == 1
    r.step(v_kph=80.)   # judged on SPEED pages only
    assert r.w.speed_diff == pytest.approx(-3.)

  def test_ceiling_and_slew_at_the_eps_speed(self):
    r = WatchRun("R-S1")
    assert r.w.image == "R-S1" and r.w.dlim is None
    r.step(page=lambda c: slow(c, Page.SPEED, payload=speed_payload(20.)), v_kph=20.)
    # no LIMIT page yet: not raised, the stock line
    assert (r.w.v_raw, r.w.dlim, r.w.slew) == (40, angle_v6.applied_limit("R-S1", 40, False), 909)
    r.step(page=lambda c: limit_frame(c, raised=True))
    assert (r.w.dlim, r.w.slew) == (1724, 909)
    r.step(page=lambda c: slow(c, Page.SPEED, payload=speed_payload(60.)), v_kph=60.)
    assert (r.w.dlim, r.w.slew) == (angle_v6.applied_limit("R-S1", 120, True), angle_v6.applied_slew("R-S1", 120, True)) == (964, 909)
    r.step(page=lambda c: limit_frame(c, raised=False, c6_ok=False))
    assert (r.w.dlim, r.w.slew) == (angle_v6.applied_limit("R-S1", 120, False), 909)

  def test_no_image_no_ceiling(self):
    fb = _ready_fb(build=0x15)
    w = LimitWatch()
    _feed(fb, [(angle.FB_SLOW_ADDR, slow(3, Page.SPEED, payload=speed_payload(50.))), (angle.FB_FAST_ADDR, fast(3))], speed=50.)
    w.update(fb, 50 / 3.6, 0., False)
    assert (w.image, w.dlim, w.slew, w.speed_diff) == (None, None, None, 0.)

  def test_wheel_rate_excursions(self):
    # 50 km/h: rate_row 102.4 deg/s (rounded up to the row's Q8), the line 158.6 deg/s
    limit = angle_v6.rate_limit_deg_s(100)
    assert limit == pytest.approx(1.5 * 102.4 + 5, abs=0.01)
    r = WatchRun()
    r.step(page=lambda c: slow(c, Page.SPEED, payload=speed_payload(50.)))
    wheel = 0.

    def ramp(n, rate, pressed=False, reason=None):
      nonlocal wheel
      for _ in range(n):
        wheel += rate * 0.01
        r.step(wheel=wheel, pressed=pressed, reason=reason)
    ramp(50, 0.95 * limit)
    assert (r.w.rate_excursions, r.w.rate_ratio_max) == (0, pytest.approx(0.95))
    ramp(30, 1.2 * limit)          # one excursion while it lasts
    ramp(20, 0.)
    ramp(30, -1.3 * limit, pressed=True)   # another, a hand on the wheel
    assert (r.w.rate_excursions, r.w.rate_excursions_hands_off) == (2, 1)
    assert r.w.rate_ratio_max == pytest.approx(1.3)
    ramp(20, 0.)
    ramp(30, 2. * limit, reason=Reason.NO_REQUEST)   # not steering: not counted
    assert (r.w.rate_excursions, r.w.rate_ratio_max) == (2, pytest.approx(1.3))

  def test_wheel_rate_stop_line_hands_off(self):
    # D11 H3: 1.5 x rate_row with no offset (153.6 deg/s at 50 km/h), counted hands-off only; the D02 5 counter unchanged
    stop, limit = angle_v6.RATE_K * angle_v6.rate_row_deg_s(100), angle_v6.rate_limit_deg_s(100)
    assert stop == pytest.approx(153.6, abs=0.01) and limit - stop == pytest.approx(5.)
    r = WatchRun()
    r.step(page=lambda c: slow(c, Page.SPEED, payload=speed_payload(50.)))
    wheel = 0.

    def ramp(n, rate, pressed=False, reason=None):
      nonlocal wheel
      for _ in range(n):
        wheel += rate * 0.01
        r.step(wheel=wheel, pressed=pressed, reason=reason)
    ramp(30, 0.98 * stop)
    assert (r.w.rate_excursions_stop_hands_off, r.w.rate_excursions) == (0, 0)
    ramp(30, (stop + limit) / 2)            # over the stop line only
    assert (r.w.rate_excursions_stop_hands_off, r.w.rate_excursions) == (1, 0)
    ramp(20, 0.)
    ramp(30, 1.2 * limit, pressed=True)     # a hand on the wheel: the telemetry counter only
    assert (r.w.rate_excursions_stop_hands_off, r.w.rate_excursions, r.w.rate_excursions_hands_off) == (1, 1, 0)
    ramp(20, 0.)
    ramp(30, -1.2 * stop)                   # the other way, hands-off
    ramp(20, 0.)
    ramp(30, 2. * stop, reason=Reason.NO_REQUEST)   # not steering
    assert r.w.rate_excursions_stop_hands_off == 2

  def _ceiling_run(self, image="R-S1", kph=50.):
    r = WatchRun(image)
    r.step(page=lambda c: slow(c, Page.SPEED, payload=speed_payload(kph)), v_kph=kph)
    r.step(page=lambda c: limit_frame(c, raised=True), v_kph=kph)
    return r

  def test_ceiling_counter_at_the_line(self):
    # D11 H2: 0x241's step (cnt / 4) against the applied limit quantized as the EPS does, (L + 1) x 5912 >> 15
    r = self._ceiling_run()
    lim = angle_v6.applied_limit("R-S1", 100, True)
    line, neg = angle_v6.ceiling_line(lim), (-(lim + 1) * angle_v6.LKAS_Q) >> 15
    assert (lim, line, neg) == (1171, 211, -212)
    for cnt in (4 * line, 4 * neg, 0, None):
      r.step(cnt=cnt)
    assert (r.w.ceiling_over_frames, r.w.ceiling_over_max) == (0, 0)
    r.step(cnt=4 * (line + 1))
    assert (r.w.ceiling_over_frames, r.w.ceiling_over_max) == (1, 1)
    r.step(cnt=4 * (neg - 3))
    assert (r.w.ceiling_over_frames, r.w.ceiling_over_max) == (2, 3)
    r.step(cnt=4 * (line + 2))
    assert (r.w.ceiling_over_frames, r.w.ceiling_over_max) == (3, 3)

  def test_ceiling_counter_brackets_a_falling_line(self):
    # two SPEED pages, 40 then 60 km/h: judged at the lower speed (the higher limit) until both pages read 60
    r = self._ceiling_run(kph=40.)
    r.step(page=lambda c: slow(c, Page.SPEED, payload=speed_payload(60.)), v_kph=60.)
    hi, lo = (angle_v6.ceiling_line(angle_v6.applied_limit("R-S1", v, True)) for v in (80, 120))
    assert hi > lo
    r.step(cnt=4 * hi, v_kph=60.)
    assert r.w.ceiling_over_frames == 0
    r.step(page=lambda c: slow(c, Page.SPEED, payload=speed_payload(60.)), v_kph=60.)
    r.step(cnt=4 * hi, v_kph=60.)
    assert (r.w.ceiling_over_frames, r.w.ceiling_over_max) == (1, hi - lo)

  def test_ceiling_counter_release_tail(self):
    r = self._ceiling_run()
    over = 4 * (angle_v6.ceiling_line(angle_v6.applied_limit("R-S1", 100, True)) + 1)
    r.step(cnt=0)
    for _ in range(int(angle_v6.TAIL_S / 0.01)):     # 0.9 s after the last steering frame: judged
      r.step(cnt=over, reason=Reason.NO_REQUEST)
    assert r.w.ceiling_over_frames == 90
    r.step(cnt=over, reason=Reason.NO_REQUEST)       # past the tail
    assert r.w.ceiling_over_frames == 90
    r.step(cnt=0)
    r.step(cnt=0, reason=Reason.NO_REQUEST)          # 0x241 read 0: the tail ends there
    r.step(cnt=over, reason=Reason.NO_REQUEST)
    assert r.w.ceiling_over_frames == 90

  def test_ceiling_counter_s0_is_the_stock_line_and_no_image_counts_nothing(self, k_s0_listed):
    r = self._ceiling_run("K-S0")
    stock = angle_v6.ceiling_line(angle_v6.applied_limit("K-S0", 100, False))
    r.step(cnt=4 * stock)
    r.step(cnt=4 * (stock + 1))
    assert r.w.ceiling_over_frames == 1
    fb = _ready_fb(build=0x15)
    w = LimitWatch()
    w.update(fb, 50 / 3.6, 0., False, 4000.)
    assert w.ceiling_over_frames == 0

  def test_a_failure_stays_inside(self, monkeypatch):
    logged = []
    monkeypatch.setattr(angle_v6.carlog, "exception", logged.append)
    w = LimitWatch()
    w.update(object(), 10., 0., False)     # not a feedback: raises inside
    assert not w.enabled and logged == ["mazdaAngleEpsLimitWatch"]
    w.update(object(), 10., 0., False)     # off for the ignition
    assert logged == ["mazdaAngleEpsLimitWatch"]


# ---- end to end: what the car side sends, refuses and raises does not depend on the watch ----
class V6EpsCar(AngleEpsCar):
  """The stack's EPS stand-in on build 0x16 with an image's CAL_ID, sending page LIMIT on TRIM sub-pages 3 and 5 with every
  flag cycling (RATE, ZONE, TWIN as a broken build would)."""

  def __init__(self, image="R-S1"):
    super().__init__()
    self.build, self.cal_id = angle.V6_BUILD, cal_of(image)
    self.sub = 0
    self.limits = 0

  def slot_page(self, page):
    if page != Page.TRIM:
      return page
    k, self.sub = self.sub, (self.sub + 1) % 8
    return Page.LIMIT if k in (3, 5) else page

  def page_payload(self, page):
    if page != Page.LIMIT:
      return super().page_payload(page)
    self.limits += 1
    n = self.limits
    return limit_payload(set_id=5, env_k=(16 << (n % 6)), raised=n % 5 != 0, c6_ok=n % 7 != 0, zone=n % 2 == 0, twin=n % 3 == 0,
                         rel_x=n % 4, rate=n % 2 == 1)


def _phases():
  def turn(sim, i):
    # a driver turning the wheel fast through the EPS's AUTHORITY_ZERO: wheel-rate excursions while it "steers"
    sim.override_wheel = None if i < 100 or i > 160 else 3. * (i - 100)
  return [("idle", 100, False, lambda i: 0., None), ("engaged", 500, True, _sine(10., 300), None),
          ("turn", 200, True, lambda i: 0., turn)]


class TestNoEffect:
  @staticmethod
  def _run(monkeypatch, mode):
    watches = []
    init = LimitWatch.__init__

    def keep(self):
      init(self)
      watches.append(self)
    monkeypatch.setattr(LimitWatch, "__init__", keep)
    if mode == "off":
      monkeypatch.setattr(LimitWatch, "update", lambda self, *a: None)
    elif mode == "raise":
      def broken(self, *a):
        raise ZeroDivisionError
      monkeypatch.setattr(LimitWatch, "_update", broken)
    recs = run(_phases(), sim=V6EpsCar())
    monkeypatch.undo()
    return recs, watches[-1]

  def test_v6_steers_with_limit_pages(self, monkeypatch):
    recs, w = self._run(monkeypatch, "on")
    engaged = phase(recs, "engaged")
    assert all(r["ok"] for r in engaged) and any(r["mode"] == angle.MODE_DRIVE for r in engaged)
    assert not any(r["fault_temp"] or r["fault_perm"] for r in engaged)
    # the watch saw the pages and the flags, the image and its ceiling
    assert w.enabled and w.limit_pages > 10 and w.zone_pages and w.twin_pages and w.rate_pages and w.image == "R-S1"
    assert w.dlim is not None and w.rate_excursions >= 1

  @pytest.mark.parametrize("mode", ["off", "raise"])
  def test_outputs_do_not_depend_on_the_watch(self, monkeypatch, mode):
    on, _ = self._run(monkeypatch, "on")
    other, w = self._run(monkeypatch, mode)
    assert other == on
    assert (w.enabled, w.limit_pages) == ((mode == "off"), 0)


def _rom_floor(rom, v):
  """The floor form (spec consts.stock_limit / rom_limit), for the comparison only."""
  ax, vals = angle_v6.ROM_TABLES[rom]
  v = max(-angle_v6.SPEED_MAX_RAW, min(angle_v6.SPEED_MAX_RAW, v))
  if v < ax[0]:
    return vals[0]
  for i in range(len(ax) - 1):
    if v < ax[i + 1]:
      return vals[i] + (vals[i + 1] - vals[i]) * (v - ax[i]) // (ax[i + 1] - ax[i])
  return vals[-1]
