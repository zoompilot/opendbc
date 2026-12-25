"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

V6's word that its own steering law is suspect while it goes on steering (0x6B3 page SPEED bit 21, LAW_SUSPECT): read from V6
only, kept for the drive, what the driver gets by his hand, and that openpilot goes on steering exactly as before.
"""
import pytest

from opendbc.can import CANParser
from opendbc.car.mazda import angle, angle_v6
from opendbc.car.mazda.angle import AngleFeedback, Page, Reason
from opendbc.car.mazda.angle_v6 import LawWarning, LawWatch
from opendbc.car.mazda.tests.test_mazda_angle import _feed, _ready_fb, fast, slow, speed_payload
from opendbc.car.mazda.tests.test_mazda_angle_stack import ThinEpsCar, _sine, phase, run
from opendbc.car.mazda.tests.test_mazda_angle_v6 import V6EpsCar
from opendbc.safety.tests.libsafety import libsafety_py

SUSPECT = 0x20                    # byte 4 of the frame


def speed(c, suspect, kph=72., **kw):
  p = speed_payload(kph, **kw)
  return slow(c, Page.SPEED, payload=[p[0] | (SUSPECT if suspect else 0), *p[1:]])


class TestBit:
  @pytest.mark.parametrize("build", [None, *angle.BUILDS])
  def test_only_v6_has_it_and_nothing_else_moves(self, build):
    for kph in (0., 50.5, 130., 300.):
      for kw in ({}, {"bad": True}, {"held": True}, {"subst": True}):
        off, on = (angle.decode_slow(speed(3, x, kph, **kw), build) for x in (False, True))
        assert ("law_suspect" in on) is (build == angle.V6_BUILD)
        assert (off.pop("law_suspect", None), on.pop("law_suspect", None)) == ((False, True) if build == angle.V6_BUILD else (None, None))
        assert off == on and on["speed_used_kph"] == kph

  def test_the_firmwares_own_frames(self):
    # from the compiled cave (2026-12-22, a trial build with the warning), the same tick at 80 km/h without and with it
    off, on = bytes.fromhex("55a0ff860280a0aa"), bytes.fromhex("55a0ff862280a08a")
    for dat, suspect in ((off, False), (on, True)):
      assert angle.fb_checksum(angle.FB_SLOW_ADDR, dat) == dat[7]
      d = angle.decode_slow(dat, angle.V6_BUILD)
      assert (d["page"], d["counter"], d["speed_used_kph"], d["law_suspect"], d["speed_bad"], d["auth_held"]) == (Page.SPEED, 5, 80., suspect, False, False)

  def test_dbc(self):
    p = CANParser("mazda_2017", [("EPS_ANGLE_STATUS", float("nan"))], 0)
    for suspect in (True, False):
      p.update([(1, [(angle.FB_SLOW_ADDR, speed(3, suspect, held=not suspect), 0)])])
      v = p.vl["EPS_ANGLE_STATUS"]
      assert (v["LAW_SUSPECT"], v["AUTH_HELD"], v["SPD_USED"], v["SPD_BAD"], v["SPD_SUBST"]) == (suspect, not suspect, 72., 0, 0)


class TestFeedback:
  def test_the_first_page_counts_and_it_stays(self):
    fb = _ready_fb(build=angle.V6_BUILD)
    assert not fb.law_suspect
    bad = bytearray(speed(3, True))
    bad[7] ^= 1
    _feed(fb, [(angle.FB_SLOW_ADDR, bytes(bad))])                # a broken frame says nothing, the next one does
    assert not fb.law_suspect
    _feed(fb, [(angle.FB_SLOW_ADDR, speed(4, True, 0.))])
    assert fb.law_suspect and fb.ready
    _feed(fb, [(angle.FB_SLOW_ADDR, speed(5, False, 0.))])       # the angle run is over: 0 on the wire again
    _feed(fb, [(angle.FB_SLOW_ADDR, slow(0, payload=[angle.V6_BUILD, *angle.CAL_ID.to_bytes(2, "big")])), (angle.FB_FAST_ADDR, fast(0))])
    assert fb.law_suspect and not AngleFeedback().law_suspect    # a new run keeps it, a new drive does not

  @pytest.mark.parametrize("build", [b for b in angle.BUILDS if b != angle.V6_BUILD])
  def test_an_older_eps_never_says_it(self, build):
    fb = _ready_fb(build=build)
    addr = angle.FB_FAST_ADDRS[build]
    _feed(fb, [(angle.FB_SLOW_ADDR, speed(3, True)), (addr, fast(3, Reason.TRACK_FAULT, armed=False, addr=addr))])
    assert not fb.law_suspect and not fb.law_fault

  def test_the_epss_own_tracking_check_counts_too(self):
    # it can end steering before a SPEED page has carried the bit
    fb = _ready_fb(build=angle.V6_BUILD)
    _feed(fb, [(angle.FB_FAST_ADDR, fast(angle.next_counter(fb.counter), Reason.TRACK_FAULT, armed=False))])
    assert fb.law_fault and not fb.law_suspect


class TestReason14:
  """REASON 14 SLEW on V6: another task wrote the torque word, or the angle limit's own check refused one. Its torque is gone and stays away."""

  def test_no_steering_until_the_restart(self):
    fb = _ready_fb(build=angle.V6_BUILD)
    _feed(fb, [(angle.FB_FAST_ADDR, fast(angle.next_counter(fb.counter), Reason.SLEW, armed=False, fault=True))])
    assert fb.law_fault
    for _ in range(400):                      # the EPS forgets its reason on the next STANDBY: this side does not
      _feed(fb, [(angle.FB_FAST_ADDR, fast(angle.next_counter(fb.counter), Reason.NO_REQUEST))])
    assert fb.law_fault and not AngleFeedback().law_fault

  def test_planted_without_the_rule_it_comes_back(self, monkeypatch):
    monkeypatch.setattr(angle, "V6_SLEW_IS_FINAL", False)
    fb = _ready_fb(build=angle.V6_BUILD)
    _feed(fb, [(angle.FB_FAST_ADDR, fast(angle.next_counter(fb.counter), Reason.SLEW, armed=False, fault=True))])
    assert not fb.law_fault

  @pytest.mark.parametrize("build", [b for b in angle.BUILDS if b != angle.V6_BUILD])
  def test_the_older_builds_keep_theirs(self, build):
    fb, addr = _ready_fb(build=build), angle.FB_FAST_ADDRS[build]
    _feed(fb, [(addr, fast(3, Reason.SLEW, armed=False, fault=True, addr=addr))])
    assert not fb.law_fault


class TestKeptOff:
  """steering_over goes into a param on openpilot's side, kept_off comes from it when the process starts again"""

  @pytest.mark.parametrize("build", angle.BUILDS)
  def test_only_v6_is_over_and_only_v6_takes_it_back(self, build):
    v6 = build == angle.V6_BUILD
    for lock in ("law_fault", "unasked_torque"):
      fb = _ready_fb(build=build)
      assert not fb.steering_over
      setattr(fb, lock, True)
      assert fb.steering_over == v6
    fb = _ready_fb(build=build)
    fb.kept_off, fb.firmware = True, None
    _feed(fb, [(angle.FB_SLOW_ADDR, slow(0, payload=[build, *angle.CAL_ID.to_bytes(2, "big")]))])
    assert fb.law_fault == v6 or fb.firmware is None

  def test_nothing_is_steered_on_the_way(self):
    fb = AngleFeedback()
    fb.kept_off = fb.unasked_torque = True
    assert not fb.steering_over and not fb.ready and not fb.law_fault      # no build yet: no DRIVE either

class TestWatch:
  @staticmethod
  def go(w, suspect, against_nm, frames, angle_deg=-12.):
    """The hand in Nm against the law: back toward straight ahead."""
    counts = against_nm * 10 * (1 if angle_deg < 0 else -1)
    return [w.update(suspect, counts, angle_deg) for _ in range(frames)]

  @pytest.mark.parametrize("angle_deg", [-12., 12.])
  @pytest.mark.parametrize("nm", [0., 2.4, -4.])
  def test_at_once_with_the_sound(self, nm, angle_deg):
    w = LawWatch()
    self.go(w, False, nm, 300, angle_deg)
    assert self.go(w, True, nm, 500, angle_deg) == [LawWarning.TAKE_CONTROL] * 500

  def test_the_sound_stops_while_he_holds_and_comes_back(self):
    w = LawWatch()
    self.go(w, False, 0., 100)
    first = self.go(w, True, 3., 200)
    n = first.index(LawWarning.TAKE_CONTROL_HELD)
    assert 100 <= n <= 120 and set(first[:n]) == {LawWarning.TAKE_CONTROL} and set(first[n:]) == {LawWarning.TAKE_CONTROL_HELD}
    gone = self.go(w, True, 0., 100)
    assert LawWarning.TAKE_CONTROL in gone[:10] and gone[-1] == LawWarning.TAKE_CONTROL       # within 0.1 s of letting go

  def test_calm_when_he_already_held_and_loud_once_he_lets_go(self):
    w = LawWatch()
    self.go(w, False, 3., 130)
    assert self.go(w, True, 3., 1000) == [LawWarning.HOLDING] * 1000
    assert self.go(w, True, 0., 10)[-1] == LawWarning.TAKE_CONTROL
    assert LawWarning.HOLDING not in self.go(w, True, 3., 500)      # never calm again

  def test_a_short_push_is_no_hold(self):
    w = LawWatch()
    self.go(w, False, 3., 90)
    assert self.go(w, True, 3., 1) == [LawWarning.TAKE_CONTROL]

  def test_off_without_the_bit(self):
    w = LawWatch()
    assert set(self.go(w, False, 5., 500)) == {LawWarning.OFF}


class SuspectEpsCar(V6EpsCar):
  suspect = False

  def _send(self, msgs, tick, closing):
    n = len(msgs)
    super()._send(msgs, tick, closing)
    for i in range(n, len(msgs)):
      addr, dat, bus = msgs[i]
      if self.suspect and addr == angle.FB_SLOW_ADDR and dat[1] >> 5 == Page.SPEED:
        b = bytes([*dat[:4], dat[4] | SUSPECT, *dat[5:7]])
        msgs[i] = (addr, b + bytes([angle.fb_checksum(addr, b)]), bus)


class TestSteeringGoesOn:
  @staticmethod
  def drive(monkeypatch, suspect):
    seen, init = [], LawWatch.update

    def keep(self, *a):
      seen.append(init(self, *a))
      return seen[-1]
    monkeypatch.setattr(angle_v6.LawWatch, "update", keep)
    sim = SuspectEpsCar()

    def rise(s, i):
      s.suspect = suspect and i >= 200
    recs = run([("idle", 100, False, lambda i: 0., None), ("engaged", 700, True, _sine(10., 300), rise), ("off", 100, False, lambda i: 0., None)], sim=sim)
    monkeypatch.undo()
    return recs, seen

  def test_the_same_frames_with_and_without(self, monkeypatch):
    """The controller, the panda and the faults: frame by frame what they are without the bit."""
    with_bit, seen = self.drive(monkeypatch, True)
    without, none = self.drive(monkeypatch, False)
    assert with_bit == without and set(none) == {LawWarning.OFF}
    engaged = phase(with_bit, "engaged")
    assert all(r["ok"] and r["mode"] == angle.MODE_DRIVE for r in engaged[150:]) and not any(r["fault_temp"] or r["fault_perm"] for r in with_bit)
    # one page period (96 ms) and a frame after the EPS set it, and for the rest of the drive
    up = next(i for i, x in enumerate(seen) if x)
    assert 300 <= up <= 311 and set(seen[up:]) == {LawWarning.TAKE_CONTROL}

  @staticmethod
  def stop_and_go(suspect_at, fault=False):
    """20 m/s, down to a stop, 2 s there, and off again, openpilot engaged throughout (controlsd's gate on)."""
    sim = SuspectEpsCar()

    def ramp(s, i):
      s.suspect = suspect_at is not None and i >= suspect_at
      s.state["v"] = max(0., 20. - i * .05) if i < 600 else min(20., (i - 600) * .05)
      if fault and i == 150:
        s.fault, s.reason = True, Reason.TRACK_FAULT
      elif fault and i == 200:
        s.fault = False
    return run([("idle", 50, False, lambda i: 0., None), ("engaged", 1500, True, _sine(3., 300), ramp)], sim=sim, controlsd=True)

  def test_after_a_stop_it_stays_off(self):
    plain, suspect = self.stop_and_go(None), self.stop_and_go(100)
    steers = lambda recs, a, b: [r["mode"] == angle.MODE_DRIVE for r in phase(recs, "engaged")[a:b]]  # noqa: E731
    assert all(steers(plain, 60, 380)) and all(steers(plain, 1200, 1500))          # as today: it comes back
    assert steers(suspect, 0, 380) == steers(plain, 0, 380)                        # and until the stop nothing is different
    assert not any(steers(suspect, 420, 1500))
    assert not any(r["fault_temp"] or r["fault_perm"] for r in suspect)

  def test_a_short_break_on_the_road_is_no_stop(self, monkeypatch):
    # one refused frame at speed: STANDBY and back to steering, as without the bit
    out = []
    for suspect in (True, False):
      sim = SuspectEpsCar()

      def hiccup(s, i, suspect=suspect):
        s.suspect = suspect and i >= 100
        if i == 300:
          s.end_run()
      out.append(run([("idle", 100, False, lambda i: 0., None), ("engaged", 500, True, _sine(3., 300), hiccup)], sim=sim))
    assert out[0] == out[1] and phase(out[0], "engaged")[-1]["mode"] == angle.MODE_DRIVE

  @pytest.mark.parametrize("suspect_at", [None, 100])
  def test_the_epss_own_stop_is_no_stuck_steering(self, monkeypatch, suspect_at):
    # nothing is left to press CANCEL for: the warning goes with the fault and does not come back when the fault clears
    seen, init = [], LawWatch.update

    def keep(self, *a):
      seen.append(init(self, *a))
      return seen[-1]
    monkeypatch.setattr(angle_v6.LawWatch, "update", keep)
    self.stop_and_go(suspect_at, fault=True)
    monkeypatch.undo()
    n = len(seen) - 1500                                         # the first engaged frame
    assert set(seen[n + 156:]) == {LawWarning.OFF}
    assert set(seen[n + 112:n + 150]) == {LawWarning.OFF if suspect_at is None else LawWarning.TAKE_CONTROL}

  @pytest.mark.parametrize("counts", [True, False])
  def test_the_epss_own_stop_and_its_one_constant(self, monkeypatch, counts):
    monkeypatch.setattr(angle, "V6_TRACK_FAULT_IS_SUSPECT", counts)
    r = phase(self.stop_and_go(None, fault=True), "engaged")
    assert r[149]["mode"] == angle.MODE_DRIVE and not any(x["mode"] == angle.MODE_DRIVE for x in r[165:200])
    assert any(x["mode"] == angle.MODE_DRIVE for x in r[330:380]) is not counts     # v5.3: back after about a second


class Listens:
  """What reaches the EPS, frame by frame, from openpilot and from the camera."""

  def __init__(self):
    super().__init__()
    self.got = []

  def react(self, sends, allowed):
    ours = [dat for (addr, dat, bus), ok in zip(sends, allowed, strict=True) if addr == 0x243 and bus == 0 and ok]
    self.got.append((ours, libsafety_py.libsafety.safety_fwd_hook(2, 0x243)))
    super().react(sends, allowed)


class FallingEpsCar(Listens, SuspectEpsCar):
  pass


class FallingV53Car(Listens, ThinEpsCar):
  pass


class TestNothingBringsTorqueBack:
  """From V6's own end (reason 15) on, longer than any healthy fall of its torque: openpilot sends STANDBY without a request in every frame, and
  the panda lets no frame of the camera through. So nothing on the bus asks the EPS for torque while it lets go."""
  FALL = 250            # car_specific.ANGLE_EPS_ENDED_FRAMES, after which openpilot ends lateral

  @staticmethod
  def fall(v, desired, hand, cleared_after, v53=False):
    sim = FallingV53Car().as_v53() if v53 else FallingEpsCar()

    def setup(s, i):
      s.state["driver_torque"] = hand if i >= 280 else 0
      if i == 300:
        s.fault, s.reason = True, Reason.TRACK_FAULT
      elif i == 300 + cleared_after:
        s.fault = False
    recs = run([("idle", 50, False, lambda i: 0., None), ("engaged", 700, True, desired, setup)], v=v, sim=sim, controlsd=True)
    n = 350
    assert recs[n - 1]["mode"] == angle.MODE_DRIVE
    first = next(i for i in range(n, n + 8) if recs[i]["mode"] == angle.MODE_STANDBY)          # the EPS's word has to reach openpilot
    return recs, sim.got, first

  @pytest.mark.parametrize("v", [12., 33.])
  @pytest.mark.parametrize("desired", [lambda i: 5., lambda i: 5. if i < 320 else -5., lambda i: 0. if i > 300 else 5.])
  @pytest.mark.parametrize("hand", [0, 40])
  @pytest.mark.parametrize("cleared_after", [3, 120])
  def test_v6(self, v, desired, hand, cleared_after):
    recs, got, first = self.fall(v, desired, hand, cleared_after)
    for r, (ours, camera) in list(zip(recs, got, strict=True))[first:first + self.FALL + 50]:
      assert camera == -1 and len(ours) == 1
      f = angle.decode_m1(ours[0])
      assert f["marker"] == angle.MARKER and f["mode"] == angle.MODE_STANDBY and f["req"] == angle.REQ_ZERO, r["i"]

  def test_v53_does_come_back(self):
    # so the check can fail: V5.3 steers again about a second later, as it always has
    recs, _, first = self.fall(20., lambda i: 5., 0, 3, v53=True)
    assert any(r["mode"] == angle.MODE_DRIVE for r in recs[first:first + self.FALL])
