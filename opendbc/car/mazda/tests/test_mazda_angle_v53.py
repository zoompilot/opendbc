"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The angle EPS v5.3 (build 0x15, spec revision 3.3) on the car side: its flags on pages TRIM and MOTOR (decode_slow), the
stand-downs they name (AngleFeedback.stand_down_cause) and how v5.1 / v5.2 still parse.
"""
import random

import pytest

from opendbc.car.mazda import angle
from opendbc.car.mazda.angle import AngleFeedback, Cause, Page, Reason
from opendbc.car.mazda.tests.test_mazda_angle import Run, _feed, _ready_fb, fast, slow, speed_payload, trim_payload
from opendbc.car.mazda.tests.test_mazda_angle_stack import AngleEpsCar, phase, run


def _s12(x):
  return x - 0x1000 if x & 0x800 else x


def decode_slow_v52(dat):
  """angle.decode_slow as v5.2 shipped it (opendbc 01d9154307), frozen: v5.1 and v5.2 frames must decode to exactly this."""
  page = dat[1] >> 5
  d = {"layout": dat[0] >> 4, "counter": dat[0] & 0xF, "page": page,
       "tgt_clamp": bool(dat[1] & 0x10), "at_limit": (dat[0] >> 4) == 5 and bool(dat[1] & 0x8), "stock_clip": bool(dat[1] & 0x4),
       "rl_active": bool(dat[1] & 0x2), "d_sat": bool(dat[1] & 0x1), "slot": int.from_bytes(dat[2:4], "big", signed=True)}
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
  elif page == 4:
    d.update(trim_deg=int.from_bytes(dat[4:6], "big", signed=True) / 4096, trim_learn=bool(dat[6] & 0x1))
  elif page == 5:
    w = int.from_bytes(dat[4:7], "big")
    d.update(speed_bad=bool(w >> 23 & 1), speed_subst=bool(w >> 22 & 1), speed_target_kph=(w >> 10 & 0x3FF) * 0.5,
             speed_used_kph=(w & 0x3FF) * 0.5)
  return d


def _frames():
  """Every page with every byte 6, and random frames of every page and layout."""
  out = [slow(3, Page(p), payload=[0x5A, 0xA5, b6]) for p in range(6) for b6 in range(256)]
  rng = random.Random(53)
  out += [bytes(rng.randrange(256) for _ in range(8)) for _ in range(4000)]
  return out


# the spec's frame_slow (spec30 angle_ref_mazda.py, revision 3.3 T): v53f bits AUTH_LOST 1, MODE 2, SERVICE 4, SET_BAD 8,
# FINE_BAD 16, LIMP 32
def trim_b6(v53f=0, set_id=0, learn=False):
  return int(learn) | set_id << 1 | (v53f & 7) << 5


def motor_b6(v53f=0, hands=0, assist=False):
  return hands << 1 | int(assist) << 6 | (v53f & (angle.V53_SET_BAD | angle.V53_FINE_BAD)) << 1 | (v53f & angle.V53_LIMP) << 2


def trim_page(c, v53f=0, set_id=5):
  return slow(c, Page.TRIM, payload=[0, 0, trim_b6(v53f, set_id)])


def motor_page(c, v53f=0):
  return slow(c, Page.MOTOR, payload=[0, 0, motor_b6(v53f, hands=3)])


def speed_page(c, held=False, kph=0.):
  """A SPEED page, with bit 20 AUTH_HELD (revision 3.3 I: the EPS raised AUTH_LOST while armed or steering)."""
  return slow(c, Page.SPEED, payload=speed_payload(kph, held=held))


@pytest.fixture
def item_i_on(monkeypatch):
  """Item I on for the build these tests run (V5.3's release has it off, V6 has none)."""
  monkeypatch.setattr(angle, "V6_ITEM_I", True)


def inhibit(fb, c, page):
  """One tick of a v5.3 stand-down: the 0x219 disarmed with STOCK_INHIBIT, and a flag page."""
  _feed(fb, [(angle.FB_SLOW_ADDR, page), (angle.FB_FAST_ADDR, fast(c, Reason.STOCK_INHIBIT, armed=False))])


class TestDecode:
  def test_older_builds_parse_as_v52(self):
    # 0x13 / 0x14, and any page before an IDENT page names the build: v5.2's decode, key for key
    for dat in _frames():
      want = decode_slow_v52(dat)
      for build in (None, 0x13, 0x14):
        assert angle.decode_slow(dat, build) == want, (dat.hex(), build)
      assert angle.decode_slow(dat) == want

  def test_v53_adds_only_its_flags(self):
    # revision 3.3: SPEED gains auth_held (bit 20), and a TRIM page with SET 11-15 is change M's measurement page, which has
    # no trim_deg or assist_set. The assertion is v5.3's as before on every other frame, with SPEED's extra key added
    extra = {Page.MOTOR: {"set_bad", "fine_bad", "limp"}, Page.TRIM: {"assist_set", "auth_lost", "motor_mode", "service"},
             Page.SPEED: {"auth_held"}}
    # 15: was set() (reserved, flags only); rc4 build g made it MEAS_PASS, the pass timer
    meas = {11: {"lag16", "abs_ok_b"}, 12: {"coarse_offset"}, 13: {"coarse_conf"}, 14: {"lag16", "fine_bad_raw"},
            15: {"pass_timer"}}
    for dat in _frames():
      d, v52 = angle.decode_slow(dat, 0x15), decode_slow_v52(dat)
      sel = (dat[6] >> 1) & 0xF
      if dat[1] >> 5 == Page.TRIM and sel > angle.TRIM_SET_MAX:
        del v52["trim_deg"]
        assert "trim_deg" not in d and "assist_set" not in d, dat.hex()
        assert {k: d[k] for k in v52} == v52 and set(d) - set(v52) == {"auth_lost", "motor_mode", "service", "meas"} | meas[sel]
        assert d["meas"] == sel, dat.hex()
        continue
      assert {k: d[k] for k in v52} == v52 and set(d) - set(v52) == extra.get(dat[1] >> 5, set()), dat.hex()

  def test_flag_bits_are_the_specs(self):
    # every v53f the EPS can hold and every set it can decode, back from the wire exactly
    for v53f in range(64):
      for set_id in range(11):
        t = angle.decode_slow(trim_page(3, v53f, set_id), 0x15)
        m = angle.decode_slow(motor_page(3, v53f), 0x15)
        got = ((angle.V53_AUTH_LOST if t["auth_lost"] else 0) | (angle.V53_MODE if t["motor_mode"] else 0) |
               (angle.V53_SERVICE if t["service"] else 0) | (angle.V53_SET_BAD if m["set_bad"] else 0) |
               (angle.V53_FINE_BAD if m["fine_bad"] else 0) | (angle.V53_LIMP if m["limp"] else 0))
        assert got == v53f and t["assist_set"] == set_id and not t["trim_learn"]
        # v5.2's fields on the same byte keep their meaning
        assert m["hands"] == 3 and not m["assist"] and not m["shaper_clamp"] and not m["drv_oppose"]

  def test_flags_on_an_older_build_are_ignored(self):
    # bits a v5.1 / v5.2 EPS never sets (reserved 0): if they came, nothing would read them
    for build in (0x13, 0x14):
      fb = _ready_fb(build=build)
      a = angle.FB_FAST_ADDRS[build]
      pages = [motor_page(3, 63)] + ([trim_page(4, 63, 15)] if build == 0x14 else [])
      for i, p in enumerate(pages):
        _feed(fb, [(angle.FB_SLOW_ADDR, p), (a, fast(3 + i, addr=a))])
      assert fb.v53_flags == 0 and fb.stand_down_cause is None and fb.assist_set is None
      assert fb.ready and not fb.permanent_fault and fb.cause == Cause.NONE


class TestStandDown:
  @pytest.mark.parametrize("flag,cause", [(angle.V53_AUTH_LOST, Cause.AUTH_LOST), (angle.V53_SERVICE, Cause.SERVICE),
                                          (angle.V53_AUTH_LOST | angle.V53_LIMP, Cause.AUTH_LOST)])
  def test_temporary(self, flag, cause, item_i_on):
    # the EPS hands back (ARMED 0, STOCK_INHIBIT) and names why: not the stock gate's wait but a fault at once, until it
    # clears and the EPS arms on a STANDBY again. Revision 3.3 H4: AUTH_LOST is that only with item I on and the loss seen
    # while the EPS was armed (SPEED page AUTH_HELD, which this loss from a ready EPS carries); without them, test_auth_*
    fb = _ready_fb()
    inhibit(fb, 3, trim_page(3, flag & 7) if flag & 7 else motor_page(3, flag))
    if flag & angle.V53_AUTH_LOST:
      _feed(fb, [(angle.FB_SLOW_ADDR, speed_page(4, held=True))], dt=0.)
    inhibit(fb, 4, motor_page(4, flag))
    assert not fb.ready and not fb.eps_ready and not fb.permanent_fault
    assert fb.stand_down_cause == fb.monitor_cause == fb.cause == cause and fb.monitor_blocked
    assert not fb.stock_inhibit
    # cleared: the next pages without it and an armed 0x219
    _feed(fb, [(angle.FB_SLOW_ADDR, trim_page(5)), (angle.FB_FAST_ADDR, fast(5))])
    _feed(fb, [(angle.FB_SLOW_ADDR, speed_page(6)), (angle.FB_SLOW_ADDR, motor_page(6)), (angle.FB_FAST_ADDR, fast(6))])
    assert fb.ready and fb.cause == Cause.NONE and fb.monitor_cause is None and not fb.permanent_fault

  def test_plain_stock_inhibit_is_still_the_stock_gate(self, item_i_on):
    # STOCK_INHIBIT with no flag (a stop, a driver override, the camera's fields; v5.3's flag page not yet arrived): the stock
    # gate as on v5.2, no fault of its own
    fb = _ready_fb()
    _feed(fb, [(angle.FB_SLOW_ADDR, trim_page(3)), (angle.FB_FAST_ADDR, fast(3, Reason.STOCK_INHIBIT, armed=False))])
    assert fb.stock_inhibit and fb.monitor_cause is None and fb.stand_down_cause is None and not fb.ready
    # the page with the flag comes up to 96 ms later: from then it is the stand-down (revision 3.3 H4: a fault at once with
    # item I on and the loss seen armed, AUTH_HELD)
    _feed(fb, [(angle.FB_SLOW_ADDR, speed_page(4, held=True))], dt=0.)
    _feed(fb, [(angle.FB_SLOW_ADDR, trim_page(4, angle.V53_AUTH_LOST)), (angle.FB_FAST_ADDR, fast(4, Reason.STOCK_INHIBIT, armed=False))])
    assert not fb.stock_inhibit and fb.monitor_cause == Cause.AUTH_LOST

  def test_a_flag_refuses_drive_even_on_an_armed_frame(self):
    # never happens with cal_target_r9g (each flag disarms the EPS): if it did, no DRIVE on this side either
    fb = _ready_fb()
    _feed(fb, [(angle.FB_SLOW_ADDR, trim_page(3, angle.V53_SERVICE)), (angle.FB_FAST_ADDR, fast(3))])
    assert not fb.ready and fb.cause == Cause.SERVICE
    # revision 3.3 H4 / Q10 (rewritten; the SERVICE assertion above is the old one): MODE and SET_BAD keep that rule too
    for flag, page, cause in ((angle.V53_MODE, trim_page, Cause.MOTOR_MODE), (angle.V53_SET_BAD, motor_page, Cause.SET_INVALID)):
      fb = _ready_fb()
      _feed(fb, [(angle.FB_SLOW_ADDR, page(3, flag)), (angle.FB_FAST_ADDR, fast(3))])
      assert not fb.ready and fb.cause == cause, flag

  @pytest.mark.parametrize("on", [False, True])
  def test_auth_lost_on_an_armed_frame_is_a_log(self, on, monkeypatch):
    # revision 3.3 H4 / Q10: AUTH_LOST counts only on a 0x6B2 with ARMED 0, item I on or off: a TRIM page up to 96 ms old never
    # holds DRIVE off an EPS that has re-armed. DRIVE proceeds; the flag is one log line
    monkeypatch.setattr(angle, "V6_ITEM_I", on)
    logs = []
    monkeypatch.setattr(angle.carlog, "warning", lambda x: logs.append(x))
    r = Run()
    r.fb._test_held = True
    _feed(r.fb, [(angle.FB_SLOW_ADDR, speed_page(r.ctr, held=True, kph=72.)), (angle.FB_SLOW_ADDR, trim_page(r.ctr, angle.V53_AUTH_LOST))],
          dt=0., speed=72.)
    modes = [r.step()[0] for _ in range(angle.STANDBY_HOLD_FRAMES + 1)]
    assert modes[-1] == angle.MODE_DRIVE and r.fb.v53_flags & angle.V53_AUTH_LOST
    assert r.fb.stand_down_cause is None and r.fb.monitor_cause is None and r.fb.cause == Cause.NONE
    assert [x["flags"] for x in logs if x.get("event") == "mazdaAngleEpsFlags"] == [angle.V53_AUTH_LOST]

  def test_fine_bad_and_limp_alone_are_logs(self):
    fb = _ready_fb()
    _feed(fb, [(angle.FB_SLOW_ADDR, motor_page(3, angle.V53_FINE_BAD | angle.V53_LIMP)), (angle.FB_FAST_ADDR, fast(3))])
    assert fb.v53_flags == angle.V53_FINE_BAD | angle.V53_LIMP and fb.stand_down_cause is None and fb.ready

  def test_flags_age_out_with_the_telemetry(self, item_i_on):
    fb = _ready_fb()
    _feed(fb, [(angle.FB_SLOW_ADDR, speed_page(3, held=True))], dt=0.)   # revision 3.3 H4: the loss seen armed
    inhibit(fb, 3, trim_page(3, angle.V53_AUTH_LOST))
    assert fb.monitor_cause == Cause.AUTH_LOST
    _feed(fb, [], dt=angle.V53_FLAG_AGE_S + 0.01)
    assert fb.v53_flags == 0 and fb.stand_down_cause is None and fb.monitor_cause is None and fb.cause == Cause.NO_TELEMETRY

  @pytest.mark.parametrize("flag,cause,page", [(angle.V53_MODE, Cause.MOTOR_MODE, trim_page),
                                               (angle.V53_SET_BAD, Cause.SET_INVALID, motor_page)])
  def test_held_flags_are_permanent_once_confirmed(self, flag, cause, page):
    fb = _ready_fb()
    c = 3
    # fewer than V53_STICKY_PAGES in a row: a temporary stand-down, and a page without it starts the count over
    for n in (angle.V53_STICKY_PAGES - 1, angle.V53_STICKY_PAGES - 1):
      for _ in range(n):
        inhibit(fb, c, page(c, flag))
        c = angle.next_counter(c)
        assert fb.cause == fb.monitor_cause == cause and not fb.permanent_fault
      inhibit(fb, c, page(c))
      c = angle.next_counter(c)
    for _ in range(angle.V53_STICKY_PAGES):
      assert not fb.permanent_fault
      inhibit(fb, c, page(c, flag))
      c = angle.next_counter(c)
    assert fb.permanent_fault and fb.cause == cause and fb.steer_actuator_delay is None
    # for the drive: clean pages, a new run, silence
    _feed(fb, [(angle.FB_SLOW_ADDR, page(c)), (angle.FB_FAST_ADDR, fast(c))])
    _feed(fb, [(angle.FB_SLOW_ADDR, slow(0)), (angle.FB_FAST_ADDR, fast(0))])
    _feed(fb, [], dt=1.)
    assert fb.permanent_fault and not fb.ready and fb.cause == cause

  def test_order(self):
    fb = _ready_fb()
    _feed(fb, [(angle.FB_SLOW_ADDR, motor_page(3, angle.V53_SET_BAD)), (angle.FB_FAST_ADDR, fast(3, Reason.STOCK_INHIBIT, armed=False))])
    _feed(fb, [(angle.FB_SLOW_ADDR, trim_page(4, angle.V53_AUTH_LOST | angle.V53_SERVICE)),
               (angle.FB_FAST_ADDR, fast(4, Reason.STOCK_INHIBIT, armed=False))])
    assert fb.cause == Cause.SET_INVALID
    _feed(fb, [(angle.FB_SLOW_ADDR, trim_page(5, angle.V53_AUTH_LOST | angle.V53_SERVICE | angle.V53_MODE)),
               (angle.FB_FAST_ADDR, fast(5, Reason.STOCK_INHIBIT, armed=False))])
    assert fb.cause == Cause.MOTOR_MODE

  def test_logged_on_change(self, monkeypatch):
    logs = []
    for level in ("info", "warning", "error"):
      monkeypatch.setattr(angle.carlog, level, lambda x, level=level: logs.append((level, x)))
    fb = _ready_fb()
    _feed(fb, [(angle.FB_SLOW_ADDR, trim_page(3, 0, set_id=5)), (angle.FB_FAST_ADDR, fast(3))])
    _feed(fb, [(angle.FB_SLOW_ADDR, trim_page(4, 0, set_id=5)), (angle.FB_FAST_ADDR, fast(4))])
    inhibit(fb, 5, trim_page(5, angle.V53_AUTH_LOST, set_id=5))
    ev = [(lv, x["flags"], x["set"]) for lv, x in logs if x.get("event") == "mazdaAngleEpsFlags"]
    assert ev == [("info", 0, 5), ("warning", angle.V53_AUTH_LOST, 5)]
    assert fb.assist_set == 5
    c = 6
    for _ in range(angle.V53_STICKY_PAGES):
      inhibit(fb, c, motor_page(c, angle.V53_SET_BAD))
      c = angle.next_counter(c)
    assert [x["set"] for lv, x in logs if x.get("event") == "mazdaAngleEpsSetInvalid" and lv == "error"] == [5]

  def test_trim_page_still_read(self):
    # v5.3 keeps v5.2's TRIM (applied at every speed there) beside its flags
    fb = _ready_fb()
    _feed(fb, [(angle.FB_SLOW_ADDR, slow(3, Page.TRIM, payload=trim_payload(-2048, learn=True)[:2] + [trim_b6(0, 8, True)])),
               (angle.FB_FAST_ADDR, fast(3))])
    assert fb.trim_deg == -0.5 and fb.trim_learn and fb.assist_set == 8 and fb.ready


class TestSender:
  def test_drive_ends_on_a_stand_down(self, item_i_on):
    r = Run()
    for _ in range(angle.STANDBY_HOLD_FRAMES + 1):
      r.step()
    assert r.s.drive
    for _ in range(3):
      assert r.step(reason=Reason.STEERING, desired=1.)[0] == angle.MODE_DRIVE
    # the EPS hands back: its closing 0x219 (ARMED 0, STOCK_INHIBIT) and the TRIM page that says why (revision 3.3: with
    # item I on, and the SPEED page's AUTH_HELD, as a loss while steering)
    r.fb._test_held = True   # every SPEED page from here carries AUTH_HELD, as the EPS's do while the flag is held
    _feed(r.fb, [(angle.FB_SLOW_ADDR, speed_page(r.ctr, held=True, kph=72.)), (angle.FB_SLOW_ADDR, trim_page(r.ctr, angle.V53_AUTH_LOST))],
          speed=72.)
    assert r.step(reason=Reason.STOCK_INHIBIT, armed=False, desired=1.)[0] == angle.MODE_STANDBY
    assert r.s.cause == Cause.AUTH_LOST and r.fb.monitor_cause == Cause.AUTH_LOST
    # STANDBY at the wheel while it lasts, whatever the plan
    for _ in range(20):
      mode, target = r.step(reason=Reason.STOCK_INHIBIT, armed=False, desired=5., wheel=0.3)
      assert (mode, target) == (angle.MODE_STANDBY, 3)


def test_allowed_sets():
  # every assist set (owner, 2026-12-20): SET_BAD only for an invalid set word
  assert angle.V53_SET_MASK == 0x7FE and angle.V53_ALLOWED_SETS == tuple(range(1, 11))


def test_v53_cal_id_is_frozen():
  # FREEZE(V5.3): fails until cal_target_r9g's frozen CAL_ID (INTERFACE_CHANGES.md FROZEN) is filled in to angle.py
  # CAL_ID_R9G and, through test_pair_matches_the_panda, mazda_angle.h MAZDA_ANGLE_CAL_ID. Until then a V5.3 EPS is refused
  assert angle.CAL_ID_R9G != angle.CAL_ID_UNFROZEN, "V5.3 calibration not frozen: fill in angle.CAL_ID_R9G"
  assert angle.CAL_ID_R9G != 0x00C9, "0x00C9 is cal_target_r9d's (set_mask 0x130), superseded"
  assert (angle.V53_BUILD, angle.V53_SET_MASK) == (0x15, 0x7FE)


def test_causes_have_schema_names():
  # opendbc's causes reach carStateSP by name (card_ext angle_eps_cause_name): v5.3's four in camelCase
  assert {c.name for c in (Cause.AUTH_LOST, Cause.MOTOR_MODE, Cause.SERVICE, Cause.SET_INVALID)} == \
    {"AUTH_LOST", "MOTOR_MODE", "SERVICE", "SET_INVALID"}
  assert len({int(c) for c in Cause}) == len(Cause)


def test_feedback_fresh_object_has_no_flags():
  fb = AngleFeedback()
  assert fb.v53_flags == 0 and fb.assist_set is None and fb.stand_down_cause is None
  assert not fb.motor_mode_held and not fb.set_invalid


class V53EpsCar(AngleEpsCar):
  """The stack's EPS stand-in as v5.3: v53f (the spec's bits) on pages TRIM and MOTOR, and any of AUTH_LOST, MODE, SERVICE
  or SET_BAD disarms it with STOCK_INHIBIT on every frame it takes, as the cave's inhibit beside stock_inhibit does.
  report False: the flags stay off the wire (v53_en without T), the hand-back alone as v5.2's receivers saw it. SET_BAD
  also follows the car's raw assist set word (set_id) as the cave's G item does: a set outside 1..10 or cal_target_r9g's
  set_mask (every set) is invalid, and TRIM then reports set 0. Revision 3.3 I: item_i (the calibration's EN_I, the listed
  pair's by default) decides whether AUTH_LOST disarms; held (SPEED page bit 20 AUTH_HELD) is set when AUTH_LOST rises while
  the stand-in is armed or steering, and clears with it."""

  def __init__(self):
    super().__init__()
    self.v53f = 0
    self.set_id = 5
    self.report = True
    self.item_i = angle.V6_ITEM_I
    self.held = False
    self.auth_was = False

  @property
  def flags(self):
    return self.v53f | (0 if self.set_valid else angle.V53_SET_BAD)

  @property
  def set_valid(self):
    return 1 <= self.set_id <= 10 and bool(angle.V53_SET_MASK >> self.set_id & 1)

  def page_payload(self, page):
    f = self.flags if self.report else 0
    if page == Page.TRIM:
      return [0, 0, trim_b6(f, self.set_id if self.report and self.set_valid else 0)]
    if page == Page.MOTOR:
      return [0, 0, motor_b6(f)]
    return [0, 0, 0]

  def _send(self, msgs, tick, closing):
    super()._send(msgs, tick, closing)
    addr, b, bus = msgs[-1]
    if addr == angle.FB_SLOW_ADDR and b[1] >> 5 == Page.SPEED and self.held and self.report:
      b = bytearray(b)
      b[4] |= 0x10
      b[7] = angle.fb_checksum(angle.FB_SLOW_ADDR, b)
      msgs[-1] = (addr, bytes(b), bus)

  def react(self, sends, allowed):
    auth = bool(self.flags & angle.V53_AUTH_LOST)
    if auth and not self.auth_was:
      self.held = self.armed or self.drive
    elif not auth:
      self.held = False
    self.auth_was = auth
    super().react(sends, allowed)
    mask = angle.V53_STAND_DOWN if self.item_i else angle.V53_STAND_DOWN & ~angle.V53_AUTH_LOST
    if self.flags & mask and not self.stock and self.gate_open and not self.silent:
      self.armed, self.drive, self.reason = False, False, Reason.STOCK_INHIBIT


class TestStack:
  V = 20.

  def _run(self, flag, start, end, report=True, n=700, item_i=True):
    # item I on unless asked (the release calibration has it off: test_auth_lost_with_item_i_off_steers_on)
    sim = V53EpsCar()
    sim.report = report
    sim.item_i = item_i

    def setup(s, i):
      s.v53f = flag if start <= i < end else 0
    recs = run([("steer", 200, True, lambda i: 3., None), ("event", n, True, lambda i: 3., setup)], v=self.V, sim=sim,
               controlsd=True)
    return phase(recs, "event")

  @pytest.mark.parametrize("flag,cause", [(angle.V53_AUTH_LOST, Cause.AUTH_LOST), (angle.V53_SERVICE, Cause.SERVICE)])
  def test_temporary_stand_down(self, flag, cause, item_i_on):
    recs = self._run(flag, 10, 310)
    assert all(r["mode"] == angle.MODE_DRIVE for r in recs[:10]) and all(r["ok"] for r in recs)
    drop = next(r["i"] for r in recs if r["mode"] == angle.MODE_STANDBY)
    trip = next(r["i"] for r in recs if r["fault_temp"])
    # DRIVE ends on the closing 0x219; steerFaultTemporary once the TRIM page names why (every 96 ms), not after the stock
    # gate's 3.5 s and only at road speed
    assert drop <= 12 and trip <= 10 + 13, (drop, trip)
    assert recs[trip]["fault_cause"] == cause and not any(r["fault_perm"] for r in recs)
    assert all(r["fault_temp"] and r["mode"] == angle.MODE_STANDBY for r in recs[trip:310])
    # cleared: the fault goes and DRIVE comes back after STANDBY
    clear = next(r["i"] for r in recs[310:] if not r["fault_temp"])
    back = next(r["i"] for r in recs[clear:] if r["mode"] == angle.MODE_DRIVE)
    assert clear <= 310 + 30 and back - clear <= 30, (clear, back)
    assert recs[-1]["mode"] == angle.MODE_DRIVE and not recs[-1]["fault_temp"]

  def test_without_the_flags_it_is_the_stock_gates_wait(self, item_i_on):
    # the same hand-back with the flags off the wire (as v5.2's receivers would have seen it): DRIVE ends as fast, but nothing
    # is shown for the stock gate's ANGLE_STOCK_GATE_T (3.5 s) and the 1 s after it
    recs = self._run(angle.V53_AUTH_LOST, 10, 600, report=False)
    assert next(r["i"] for r in recs if r["mode"] == angle.MODE_STANDBY) <= 12
    trip = next(r["i"] for r in recs if r["fault_temp"])
    assert trip >= 10 + 450, trip

  @pytest.mark.parametrize("flag,cause", [(angle.V53_MODE, Cause.MOTOR_MODE), (angle.V53_SET_BAD, Cause.SET_INVALID)])
  def test_held_stand_down_is_permanent(self, flag, cause):
    recs = self._run(flag, 10, 10_000)
    trip = next(r["i"] for r in recs if r["fault_temp"])
    perm = next(r["i"] for r in recs if r["fault_perm"])
    # at once a temporary fault, then for the drive once V53_STICKY_PAGES of its pages said so (TRIM 96 ms, MOTOR 48 ms)
    period = 10 if flag == angle.V53_MODE else 5
    assert trip <= 10 + 13 and perm <= 10 + angle.V53_STICKY_PAGES * period + 3, (trip, perm)
    assert all(not r["fault_perm"] for r in recs[:10 + (angle.V53_STICKY_PAGES - 1) * period - 13])
    assert all(r["fault_perm"] and r["mode"] == angle.MODE_STANDBY for r in recs[perm:])
    assert recs[-1]["fault_cause"] == cause   # the feedback's cause (the sender's is none with lateral off)

  @pytest.mark.parametrize("set_id", range(16))
  def test_every_valid_set_steers(self, set_id):
    # every set 1..10 steers; an invalid set word (0, or above 10): the EPS never arms, and the first engage shows it for
    # the drive
    sim = V53EpsCar()
    sim.set_id = set_id
    recs = run([("x", 300, True, lambda i: 3., None)], v=self.V, sim=sim, controlsd=True)
    if 1 <= set_id <= 10:
      assert recs[-1]["mode"] == angle.MODE_DRIVE and not any(r["fault_temp"] or r["fault_perm"] for r in recs)
    else:
      assert all(r["mode"] == angle.MODE_STANDBY for r in recs)
      assert recs[-1]["fault_perm"] and recs[-1]["fault_cause"] == Cause.SET_INVALID
