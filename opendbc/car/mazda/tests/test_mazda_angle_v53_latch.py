"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The V5.3 latch rework on the car side (eps_angle v53_2026-12-20 LATCH_IMPL_SPEC.md section 4, tests T-H1, T-H4 to T-H8):
the STANDBY hold of 2 counted from ARMED (H1), the accept fault clearing itself (H2), the first latch's 3.0 s silent wait (H3),
AUTH_LOST with its AUTH_HELD bit and item I's enable (H4, owner: item I off), and the decode of change M and of the SPEED page's
new bit. T-H2 (A0 harness phase sweep) and T-H3 (190 logged pull-aways) need the firmware harness and the drive logs: not here.
"""
import pytest

from opendbc.car.mazda import angle
from opendbc.car.mazda.angle import AngleFeedback, Cause, Page, Reason
from opendbc.car.mazda.tests.test_mazda_angle import Run, _feed, _ready_fb, fast, slow, speed_payload
from opendbc.car.mazda.tests.test_mazda_angle_stack import AngleEpsCar, ThinEpsCar, phase, run, stop_and_go
from opendbc.car.mazda.tests.test_mazda_angle_v53 import V53EpsCar, speed_page, trim_b6, trim_page
from opendbc.car.mazda.values import CarControllerParams

S, D = angle.MODE_STANDBY, angle.MODE_DRIVE
PAIR = (angle.BUILD_ID, angle.CAL_ID)
ALERT_SPEED = CarControllerParams.ANGLE_UNAVAILABLE_ALERT_MIN_SPEED


@pytest.fixture
def item_i_on(monkeypatch):
  monkeypatch.setattr(angle, "V6_ITEM_I", True)


def meas_page(c, sel, hi, lo, flags=0, learn=False):
  """Change M's measurement page: TRIM id, SET code sel (11-15), bytes 4-5 the measurement."""
  return slow(c, Page.TRIM, payload=[hi & 0xFF, lo & 0xFF, trim_b6(flags, sel, learn)])


# ---- H1: STANDBY hold 2, counted from ARMED ----
class TestHold:
  def test_constant(self):
    assert angle.STANDBY_HOLD_FRAMES == 2

  def test_drive_on_the_third_frame_after_the_first_fresh_armed_frame(self):
    r = Run()
    assert [r.step()[0] for _ in range(3)] == [S, S, D]

  def test_hold_counts_while_the_reference_latches(self):
    # ARMED and NO_REQUEST, REF_LATCHED 0: not ready, but the hold counts; DRIVE on the frame the reference latches
    r = Run()
    modes = [r.step(ref_latched=False)[0] for _ in range(6)] + [r.step()[0]]
    assert modes == [S] * 6 + [D] and r.fb.ready

  def test_hold_counts_before_the_speed_page(self):
    # a new run whose SPEED page has not come yet: not ready (SPEED_UNKNOWN), the hold counts; DRIVE on the frame it comes
    r = Run()
    r.fb._test_no_speed = True
    assert r.restart()[0] == S
    modes = [r.step()[0] for _ in range(4)]
    assert modes == [S] * 4 and r.s.standby_frames >= angle.STANDBY_HOLD_FRAMES and r.fb.cause == Cause.SPEED_UNKNOWN
    _feed(r.fb, [(angle.FB_SLOW_ADDR, slow(r.ctr, Page.SPEED, payload=speed_payload(72.)))], dt=0., speed=72.)
    assert r.step()[0] == D

  def test_speed_page_first_in_the_run(self):
    # change S: the run's first counter-1 0x6B3 is SPEED (IDENT, IDENT, SPEED, then the cycle from index 1). Taken as any
    # page of the build's cadence; with H1 DRIVE goes out on the third frame after the first fresh ARMED one
    fb = AngleFeedback()
    s = angle.AngleSender()
    seq = [angle.PAGE_CYCLE[i % len(angle.PAGE_CYCLE)] for i in range(1, 12)]
    pages = [Page.IDENT, Page.IDENT, Page.SPEED] + seq
    modes = []
    for i, page in enumerate(pages):
      c = 0 if i < 2 else angle.next_counter(i - 2) if i > 2 else 1
      payload = speed_payload(72.) if page == Page.SPEED else None
      fb._test_no_speed = True
      _feed(fb, [(angle.FB_SLOW_ADDR, slow(c, page, payload=payload)), (angle.FB_FAST_ADDR, fast(c))], speed=72.)
      modes.append(s.update(True, 0., 0., 20., fb, False)[0])
      assert not fb.protocol_bad and not fb.build_bad
    assert fb.speed_known and modes[:5] == [S, S, S, S, D], modes

  def test_never_drive_without_ready(self):
    for kw in ({"ref_latched": False}, {"fault": True}):
      r = Run()
      assert all(r.step(**kw)[0] == S for _ in range(30)), kw
    r = Run()
    r.fb._test_no_speed = True
    r.restart()
    assert all(r.step()[0] == S for _ in range(30))

  def test_armed_0_restarts_the_hold(self):
    r = Run()
    assert r.step()[0] == S
    assert r.step(armed=False)[0] == S and r.s.standby_frames == 0
    assert [r.step()[0] for _ in range(3)] == [S, S, D]

  def test_counter_0_restarts_the_hold(self):
    r = Run()
    r.step()
    r.restart()
    assert r.s.standby_frames == 0
    assert [r.step()[0] for _ in range(3)] == [S, S, D]

  def test_hold_counts_only_fresh_frames(self):
    r = Run()
    r.step()
    assert r.step(fresh=False, dt=angle.FB_HOST_MAX_AGE_S + 0.01)[0] == S and r.s.standby_frames == 0
    # back: a jump needs two continuous frames to be fresh again, then the hold of 2
    modes = [r.step()[0] for _ in range(4)]
    assert modes.index(D) >= 2 and modes[-1] == D


# ---- H2: the accept fault clears itself ----
def _accept_fault(r=None):
  """A run whose DRIVE met REASON 6 past ENGAGE_ACCEPT_S: the accept fault latched (the sender in STANDBY)."""
  r = r or Run()
  while not r.s.drive:
    r.step()
  while r.s.drive:
    r.step(reason=Reason.ANGLE_INVALID)
  assert r.fb.accept_latched and r.fb.monitor_cause == Cause.NOT_RUNNING
  return r


def _standby_until_clear(r, seconds, **kw):
  """STANDBY frames (NO_REQUEST) for up to seconds; the time from the first of them to the clear, or None."""
  t0 = r.fb.now_ns
  for _ in range(round(seconds / 0.01)):
    r.step(reason=Reason.NO_REQUEST, lat_active=False, **kw)
    if not r.fb.accept_latched:
      return (r.fb.now_ns - t0) * 1e-9
  return None


class TestAcceptRetry:
  def test_constants(self):
    assert (angle.ACCEPT_RETRY_TOL_DEG, angle.ACCEPT_RETRY_AGREE_S, angle.ACCEPT_RETRY_MIN_S, angle.ACCEPT_RETRIES_MAX) == \
      (1.0, 0.2, 1.0, 3)

  def test_clears_after_1_s_with_agreement(self):
    r = _accept_fault()
    t = _standby_until_clear(r, 3.)
    assert t is not None and 1.0 - 0.015 <= t <= 1.0 + 0.015, t
    assert r.fb.accept_retries == 1 and r.fb.accept_used and r.fb.monitor_cause is None

  def test_needs_0_2_s_of_agreement(self):
    # disagreeing (3 deg) for 1.5 s, then agreeing: clear 0.2 s after the first agreeing frame, not at 0.19
    r = _accept_fault()
    assert _standby_until_clear(r, 1.5, theta_deg=3.) is None
    t0 = r.fb.now_ns
    while r.fb.accept_latched:
      r.step(reason=Reason.NO_REQUEST, lat_active=False)
    t = (r.fb.now_ns - t0) * 1e-9
    assert 0.2 <= t <= 0.215, t

  def test_agreement_interrupted_starts_over(self):
    r = _accept_fault()
    _standby_until_clear(r, 1.2, theta_deg=3.)
    for _ in range(19):   # 0.18 s of agreement, then one frame off
      r.step(reason=Reason.NO_REQUEST, lat_active=False)
    r.step(reason=Reason.NO_REQUEST, lat_active=False, theta_deg=1.5)
    assert r.fb.accept_latched and r.fb.accept_agree_ns is None
    t = _standby_until_clear(r, 1.)
    assert t is not None and t >= 0.2 - 0.005

  @pytest.mark.parametrize("theta,clears", [(1.0, True), (-1.0, True), (1.1, False), (-1.1, False)])
  def test_tolerance_is_1_deg_on_the_wire_theta(self, theta, clears):
    r = _accept_fault()
    assert (_standby_until_clear(r, 3., theta_deg=theta, wheel=0.) is not None) == clears
    r = _accept_fault()
    assert (_standby_until_clear(r, 3., theta_deg=20. + theta, wheel=20.) is not None) == clears

  @pytest.mark.parametrize("kw", [{"armed": False}, {"ref_latched": False}, {"fault": True}])
  def test_not_while_the_eps_is_not_taking(self, kw):
    r = _accept_fault()
    assert _standby_until_clear(r, 3., **kw) is None

  def test_fourth_holds_until_a_new_run(self):
    r = _accept_fault()
    for n in range(1, angle.ACCEPT_RETRIES_MAX + 1):
      assert _standby_until_clear(r, 3.) is not None and r.fb.accept_retries == n
      # DRIVE again, REASON 6 again: the run's wait was had (accept_used), so the fault comes at once
      while not r.s.drive:
        r.step(reason=Reason.NO_REQUEST)
      r.step(reason=Reason.ANGLE_INVALID)
      assert not r.s.drive and r.fb.accept_latched
    assert _standby_until_clear(r, 10.) is None and r.fb.accept_retries == angle.ACCEPT_RETRIES_MAX
    # a new run clears it, and its count
    r.restart(reason=Reason.NO_REQUEST)
    assert not r.fb.accept_latched and r.fb.accept_retries == 0 and r.fb.accept_ns is None

  def test_steering_resets_the_count(self):
    r = _accept_fault()
    _standby_until_clear(r, 3.)
    assert r.fb.accept_retries == 1
    while not r.s.drive:
      r.step(reason=Reason.NO_REQUEST)
    r.step(reason=Reason.STEERING)
    assert r.fb.accept_retries == 0 and not r.fb.accept_used

  def test_stack_fault_clears_when_the_wheel_settles(self):
    # the run-start gate refuses for 2 s (the wheel and THETA 3 deg apart), then they agree: the accept fault shows after the
    # 1.0 s wait, clears 0.2 s after the agreement (and no earlier than 1.0 s after it latched), and steering resumes
    sim = ThinEpsCar()

    def setup(s, i):
      s.start_gap = 3. if i < 200 else 0.
    recs = run([("idle", 150, False, lambda i: 0., None), ("x", 500, True, lambda i: 2., setup)], v=20., sim=sim, controlsd=True)
    x = phase(recs, "x")
    k = next(r["i"] for r in x if r["mode"] == D)
    trip = next(r["i"] for r in x if r["fault_temp"])
    clear = next(r["i"] for r in x[trip:] if not r["fault_temp"])
    assert abs((trip - k) - 100) <= 3 and x[trip]["fault_cause"] == Cause.NOT_RUNNING
    assert clear >= trip + 100 and 200 + 20 <= clear <= 200 + 26, (trip, clear)
    back = next(r["i"] for r in x[clear:] if r["mode"] == D)
    assert back - clear <= 5 and x[-1]["reason"] == Reason.STEERING and not any(r["fault_temp"] for r in x[clear:])
    assert all(r["ok"] for r in x) and not any(r["fault_perm"] for r in x)


# ---- H3: the first latch's silent wait ----
class NoRefEpsCar(AngleEpsCar):
  """The stand-in with no angle reference while no_ref: arms on STANDBY, REF_LATCHED 0 (the cave waits for its latch)."""

  def __init__(self):
    super().__init__()
    self.no_ref = True

  def react(self, sends, allowed):
    super().react(sends, allowed)
    if self.no_ref:
      self.latched = False
      self.drive = False
      if self.reason == Reason.STEERING:
        self.reason = Reason.NO_REQUEST


def _first_fault(setup=None, v=15., n=600):
  sim = NoRefEpsCar()
  recs = run([("x", n, True, lambda i: 0., setup)], v=v, sim=sim, controlsd=True)
  return recs, next((r["i"] for r in recs if r["fault_temp"]), None)


class TestFirstLatch:
  def test_constant(self):
    assert CarControllerParams.ANGLE_FIRST_LATCH_ALERT_T == 3.0

  def test_feedback(self):
    fb = _ready_fb()
    assert fb.ref_seen and not fb.first_latch_wait
    fb = AngleFeedback()
    _feed(fb, [(angle.FB_SLOW_ADDR, slow(0)), (angle.FB_FAST_ADDR, fast(0, ref_latched=False))])
    for c in (1, 2):
      _feed(fb, [(angle.FB_FAST_ADDR, fast(c, ref_latched=False))])
    assert fb.cause == Cause.ANGLE_INVALID and fb.first_latch_wait
    # a FAULT is not the first latch's wait
    _feed(fb, [(angle.FB_FAST_ADDR, fast(3, ref_latched=False, fault=True))])
    assert not fb.first_latch_wait
    # one REF_LATCHED frame ends it for the life of the object, new runs included
    _feed(fb, [(angle.FB_FAST_ADDR, fast(4))])
    _feed(fb, [(angle.FB_SLOW_ADDR, slow(0)), (angle.FB_FAST_ADDR, fast(0, ref_latched=False))])
    for c in (1, 2):
      _feed(fb, [(angle.FB_FAST_ADDR, fast(c, ref_latched=False))])
    assert fb.ref_seen and fb.cause == Cause.ANGLE_INVALID and not fb.first_latch_wait

  def test_no_fault_before_3_s(self):
    recs, trip = _first_fault()
    assert trip is not None and 290 <= trip <= 303, trip
    assert recs[trip]["fault_cause"] == Cause.ANGLE_INVALID
    assert all(r["mode"] == S for r in recs)

  def test_after_one_reference_it_is_1_s(self):
    def setup(s, i):
      s.no_ref = not (20 <= i < 60)
    recs, trip = _first_fault(setup)
    assert any(r["mode"] == D for r in recs[:70])
    drop = next(r["i"] for r in recs[60:] if r["mode"] == S)
    assert 100 - 3 <= trip - drop <= 100 + 5, (drop, trip)

  def test_a_fault_during_the_wait_is_not_silent(self):
    def setup(s, i):
      s.inject_fault = i == 150
    recs, trip = _first_fault(setup)
    assert 150 <= trip <= 155 and recs[trip]["fault_cause"] == Cause.EPS_FAULT, trip

  def test_never_below_the_alert_speed(self):
    recs, trip = _first_fault(v=ALERT_SPEED - 0.5, n=700)
    assert trip is None


def _attempts(between=None, first=600, sim=None):
  """Two engagements on one host process with no reference: x1 (first frames), 200 frames disengaged (between(sim) run at its
  start), x2 (600 frames). Returns the records and each phase's first fault frame, counted from the phase's start."""
  sim = sim or NoRefEpsCar()

  def gap(s, i):
    if i == 0 and between is not None:
      between(s)
  recs = run([("x1", first, True, lambda i: 0., None), ("off", 200, False, lambda i: 0., gap),
              ("x2", 600, True, lambda i: 0., None)], v=15., sim=sim, controlsd=True)
  trips = [next((r["i"] for r in phase(recs, n) if r["fault_temp"]), None) for n in ("x1", "x2")]
  assert not any(r["fault_temp"] for r in phase(recs, "off")[50:])
  return sim, recs, trips


class TestFirstLatchOnce:
  """Coordinator ruling on H3's "once" (2026-12-20): the 3.0 s wait is one-shot per host process. Once a first-latch wait has
  run out into the unavailable alert, later waits get the normal 1.0 s; a wait that ends any other way spends nothing."""

  def test_second_attempt_after_an_expired_wait_is_1_s(self):
    _, recs, (t1, t2) = _attempts()
    assert 290 <= t1 <= 303 and 97 <= t2 <= 105, (t1, t2)
    assert phase(recs, "x2")[t2]["fault_cause"] == Cause.ANGLE_INVALID

  def test_a_wait_ended_before_the_alert_spends_nothing(self):
    # x1 disengaged at 2.0 s, before the alert: x2 still has its 3.0 s
    _, _, (t1, t2) = _attempts(first=200)
    assert t1 is None and 290 <= t2 <= 303, t2

  def test_a_wait_below_the_alert_speed_spends_nothing(self):
    # 6 s of waiting below 12 mph (no alert there), then up to 15 m/s on the same wait: the 3.0 s still holds, counted from
    # the start of the wait (the count is not speed-gated, the alert is)
    sim = NoRefEpsCar()

    def setup(s, i):
      s.state.update(v=ALERT_SPEED - 0.5 if i < 600 else 15.)
    recs = run([("x", 900, True, lambda i: 0., setup)], v=ALERT_SPEED - 0.5, sim=sim, controlsd=True)
    trip = next(r["i"] for r in recs if r["fault_temp"])
    assert trip == 600 and recs[trip]["fault_cause"] == Cause.ANGLE_INVALID

  def test_a_wait_that_ends_in_a_latch_spends_nothing(self):
    def setup(s, i):
      s.no_ref = i < 200      # latched 2.0 s into the first wait
    recs, trip = _first_fault(setup)
    assert trip is None and any(r["mode"] == D for r in recs)
    fb = _no_ref_fb(latch=True)
    assert not fb.first_latch_spent and fb.ref_seen

  def test_not_reset_by_a_new_run(self):
    # the EPS restarts its run (counter 0, IDENT) between the attempts: still 1.0 s
    def restart(s):
      s.in_run = False
    sim, _, (t1, t2) = _attempts(restart)
    assert sim.runs >= 2 and 290 <= t1 <= 303 and 97 <= t2 <= 105, (sim.runs, t1, t2)

  def test_a_new_host_process_resets_it(self):
    # a fresh carstate (ignition): the 3.0 s wait again
    _, _, (t1, _) = _attempts()
    _, _, (u1, _) = _attempts()
    assert 290 <= t1 <= 303 and 290 <= u1 <= 303


def _no_ref_fb(latch=False):
  fb = AngleFeedback()
  _feed(fb, [(angle.FB_SLOW_ADDR, slow(0)), (angle.FB_FAST_ADDR, fast(0, ref_latched=False))])
  for c in (1, 2):
    _feed(fb, [(angle.FB_FAST_ADDR, fast(c, ref_latched=latch and c == 2))])
  return fb


# ---- H4: AUTH_LOST, AUTH_HELD, item I ----
def _auth_fb(held=False, item_i=None, monkeypatch=None):
  """A ready v5.3 feedback, then the EPS's hand-back on AUTH_LOST: ARMED 0, STOCK_INHIBIT, the TRIM page with the flag, the
  SPEED page with AUTH_HELD as given."""
  fb = _ready_fb()
  fb._test_no_speed = True
  _feed(fb, [(angle.FB_SLOW_ADDR, speed_page(3, held=held)), (angle.FB_SLOW_ADDR, trim_page(3, angle.V53_AUTH_LOST)),
             (angle.FB_FAST_ADDR, fast(3, Reason.STOCK_INHIBIT, armed=False))])
  return fb


def _hold_auth(fb, seconds, expected, c=4, held=False):
  """AUTH_LOST held on the wire for seconds (TRIM every 96 ms, SPEED too), carstate's auth_tick each frame. Returns the
  time of the first frame with AUTH_LOST as a monitor cause, from the first frame of this, or None."""
  fb.set_stream_expected(expected)
  t0 = fb.now_ns + int(0.01 * 1e9)
  for i in range(round(seconds / 0.01)):
    frames = [(angle.FB_FAST_ADDR, fast(c, Reason.STOCK_INHIBIT, armed=False))]
    if i % 10 == 0:
      frames = [(angle.FB_SLOW_ADDR, speed_page(c, held=held)), (angle.FB_SLOW_ADDR, trim_page(c, angle.V53_AUTH_LOST)), *frames]
    _feed(fb, frames)
    fb.set_stream_expected(expected)
    fb.auth_tick(expected)
    if fb.monitor_cause == Cause.AUTH_LOST:
      return (fb.now_ns - t0) * 1e-9
    c = angle.next_counter(c)
  return None


class TestAuthLost:
  def test_constants_and_the_release_pair(self):
    # owner (2026-12-20): V5.3 ships with item I off; the host knows it from the IDENT page's pair (CAL_ID covers v53_en)
    assert angle.AUTH_WAIT_S == 0.5
    # V5.3's word is V5.3's alone: V6 stands on its own, since its code has no item I
    assert angle.V53_ITEM_I == {(angle.V53_BUILD, angle.CAL_ID_R9G): False} and angle.V6_ITEM_I is False

  def test_item_i_from_the_pair(self, monkeypatch):
    fb, v6, v53 = _ready_fb(), PAIR, (angle.V53_BUILD, angle.CAL_ID_R9G)
    assert fb.firmware == v6 and not fb.item_i
    fb.firmware = v53
    assert not fb.item_i
    monkeypatch.setitem(angle.V53_ITEM_I, v53, True)
    assert fb.item_i
    monkeypatch.delitem(angle.V53_ITEM_I, v53)
    assert fb.item_i   # a V5.3 pair not on the list: item I on (the spec's H4 as written)
    fb.firmware = v6   # and none of it says anything about V6, nor V6's about a later build
    assert not fb.item_i
    fb.firmware = (angle.V6_BUILD + 1, angle.CAL_ID)
    assert fb.item_i
    assert AngleFeedback().item_i

  def test_held_is_a_fault_at_once_at_any_speed(self, item_i_on):
    fb = _auth_fb(held=True)
    assert fb.auth_held and fb.stand_down_cause == Cause.AUTH_LOST and fb.monitor_cause == Cause.AUTH_LOST
    assert _hold_auth(fb, 0.01, expected=False, held=True) == 0.

  def test_not_held_not_expected_never(self, item_i_on):
    fb = _auth_fb()
    assert fb.stand_down_cause == Cause.AUTH_LOST and fb.monitor_cause is None and fb.cause == Cause.AUTH_LOST
    assert not fb.eps_ready and not fb.stock_inhibit
    assert _hold_auth(fb, 60., expected=False) is None

  def test_not_held_expected_waits_0_5_s(self, item_i_on):
    fb = _auth_fb()
    t = _hold_auth(fb, 2., expected=True)
    assert t is not None and 0.49 < t <= 0.5 + 0.001, t

  def test_the_wait_restarts_when_the_stream_is_not_expected(self, item_i_on):
    fb = _auth_fb()
    assert _hold_auth(fb, 0.4, expected=True) is None
    assert _hold_auth(fb, 0.05, expected=False) is None and fb.auth_wait_since_ns is None
    t = _hold_auth(fb, 2., expected=True)
    assert t is not None and t >= 0.49

  def test_item_i_off_is_a_log(self, monkeypatch):
    # the release calibration: AUTH_LOST is never a stand-down, so an ARMED 0 STOCK_INHIBIT frame is the stock gate's (as
    # V5.2's), nothing waits on it and nothing alerts, held or not; the flag is one warning-level log line
    logs = []
    monkeypatch.setattr(angle.carlog, "warning", lambda x: logs.append(x))
    for held in (False, True):
      fb = _auth_fb(held=held)
      assert not fb.item_i and fb.v53_flags & angle.V53_AUTH_LOST
      assert fb.stand_down_cause is None and fb.monitor_cause is None and fb.stock_inhibit and fb.cause == Cause.EPS_FAULT
      assert _hold_auth(fb, 60., expected=True, held=held) is None and fb.auth_wait_since_ns is None
    assert [x["flags"] for x in logs if x.get("event") == "mazdaAngleEpsFlags"] == [angle.V53_AUTH_LOST] * 2

  def test_other_stand_downs_keep_their_rule(self):
    # MODE, SET_BAD and SERVICE: a fault at once, whatever item I and AUTH_HELD say
    for flag, cause in ((angle.V53_SERVICE, Cause.SERVICE), (angle.V53_MODE, Cause.MOTOR_MODE)):
      fb = _ready_fb()
      _feed(fb, [(angle.FB_SLOW_ADDR, trim_page(3, flag)), (angle.FB_FAST_ADDR, fast(3, Reason.STOCK_INHIBIT, armed=False))])
      assert fb.monitor_cause == cause


class TestAuthLostStack:
  """The i-stop on the stack: AUTH_LOST raised at the light (the stand-in disarmed: AUTH_HELD 0) and still set for
  after_open_frames after the stock gate opens on the pull-away (the EPS's limiter still ramping)."""

  @staticmethod
  def _istop(after_open_frames, item_i, flag=True):
    sim = V53EpsCar()
    sim.seed_n = 125
    sim.item_i = item_i
    sim.opened_at = None
    sim.ever_held = False

    def pull(s, i):
      s.ever_held = s.ever_held or s.held
      if s.gate_open and s.opened_at is None:
        s.opened_at = i
      on = flag and (s.opened_at is None or i < s.opened_at + after_open_frames)
      s.v53f = angle.V53_AUTH_LOST if on else 0
    _, recs = stop_and_go(sim, pull_setup=pull)
    p = phase(recs, "pull")
    first_drive = next((r["i"] for r in p if r["mode"] == D), None)
    return sim, recs, p, first_drive

  def test_item_i_on_short_wait_is_silent(self, item_i_on):
    sim, recs, p, drive = self._istop(30, True)
    assert not sim.ever_held   # raised at the light, the EPS disarmed: AUTH_HELD 0
    assert not any(r["fault_temp"] or r["fault_perm"] for r in recs)
    assert drive is not None and drive >= sim.opened_at + 30

  def test_item_i_on_long_wait_alerts_at_0_5_s(self, item_i_on):
    sim, recs, p, drive = self._istop(150, True)
    trip = next(r["i"] for r in p if r["fault_temp"])
    assert p[trip]["fault_cause"] == Cause.AUTH_LOST
    assert sim.opened_at + 50 <= trip <= sim.opened_at + 50 + 15, (sim.opened_at, trip)
    assert not any(r["fault_temp"] for r in recs if r["phase"] != "pull")

  @pytest.mark.parametrize("after", [30, 150, 10_000])
  def test_item_i_off_no_alert_and_no_added_delay(self, after):
    _, recs, _, drive = self._istop(after, False)
    _, _, _, control = self._istop(after, False, flag=False)
    assert not any(r["fault_temp"] or r["fault_perm"] for r in recs)
    assert drive == control

  def test_item_i_off_loss_while_steering_steers_on(self):
    # EN_I off: the EPS stays armed through an authority loss (V5.2's behaviour) and still reports it, AUTH_HELD included (the
    # loss came while steering); the host logs the flag and DRIVE goes on
    sim = V53EpsCar()
    sim.item_i = False
    sim.ever_held = False

    def setup(s, i):
      s.v53f = angle.V53_AUTH_LOST if 10 <= i < 300 else 0
      s.ever_held = s.ever_held or s.held
    recs = run([("steer", 200, True, lambda i: 3., None), ("event", 400, True, lambda i: 3., setup)], v=20., sim=sim,
               controlsd=True)
    ev = phase(recs, "event")
    assert sim.ever_held and all(r["mode"] == D and not r["fault_temp"] for r in ev)


class FlipEpsCar(V53EpsCar):
  """The stand-in with item I's two wire bits forced on every page that carries them, its checksum redone: TRIM byte 6 bit 5
  (v53f bit 0, AUTH_LOST) and SPEED byte 4 bit 4 (bit 20, AUTH_HELD). Only the wire changes: the stand-in's own flags stay 0, so
  it disarms and steers exactly as the control run's does."""
  FLIPS = {"trim": (Page.TRIM, 6, 0x20), "speed": (Page.SPEED, 4, 0x10)}

  def __init__(self, flips=()):
    super().__init__()
    self.seed_n = 125
    self.flips = [self.FLIPS[f] for f in flips]

  def _send(self, msgs, tick, closing):
    super()._send(msgs, tick, closing)
    addr, b, bus = msgs[-1]
    for page, byte, bit in self.flips:
      if addr == angle.FB_SLOW_ADDR and b[1] >> 5 == page:
        b = bytearray(b)
        b[byte] |= bit
        b[7] = angle.fb_checksum(angle.FB_SLOW_ADDR, b)
        msgs[-1] = (addr, bytes(b), bus)


class TestItemIOffIgnoresItsBits:
  """The release setting (EN_T on, EN_I off; cal_target_r9g): AUTH_LOST (TRIM byte 6 bit 5) and AUTH_HELD (SPEED byte 4 bit 4)
  differ from rc3 by design. Two drives where the EPS disarms with STOCK_INHIBIT (a stop-and-go: the stock gate at the stop;
  a stock exit at road speed with no cause on the bus) with either bit or both forced on the wire give every record of the
  control drive: carState, the LKAS frames, the panda's verdict on each. The bits reach the host (they are logged); with item
  I on they decide a fault."""

  @staticmethod
  def _recs(drive, flips=()):
    sim = FlipEpsCar(flips)
    if drive == "stop":
      return stop_and_go(sim)[1]

    def exit_(s, i):
      s.stock_exit = i < 200
    return run([("engage", 400, True, lambda i: 2., None), ("exit", 1000, True, lambda i: 2., exit_)], sim=sim, controlsd=True)

  @pytest.mark.parametrize("drive", ["stop", "exit"])
  def test_item_i_off_every_record_unchanged(self, drive):
    assert angle.V6_ITEM_I is False
    control = self._recs(drive)
    assert any(r["mode"] == D for r in control) and any(not r["eps_armed"] for r in control)
    for flips in (("trim",), ("speed",), ("trim", "speed")):
      assert self._recs(drive, flips) == control, flips

  def test_item_i_off_the_bits_still_reach_the_log(self, monkeypatch):
    logs = []
    monkeypatch.setattr(angle.carlog, "info", lambda x: logs.append(x))
    monkeypatch.setattr(angle.carlog, "warning", lambda x: logs.append(x))
    self._recs("exit", ("trim",))
    assert any(isinstance(x, dict) and x.get("event") == "mazdaAngleEpsFlags" and x["flags"] & angle.V53_AUTH_LOST for x in logs)

  @pytest.mark.parametrize("drive", ["stop", "exit"])
  def test_item_i_on_the_bits_are_read(self, drive, item_i_on):
    control = self._recs(drive)
    # AUTH_HELD alone is read only beside AUTH_LOST: nothing changes
    assert self._recs(drive, ("speed",)) == control
    trim, both = self._recs(drive, ("trim",)), self._recs(drive, ("trim", "speed"))
    if drive == "exit":
      # AUTH_LOST makes the road-speed hand-back a stand-down: the fault after AUTH_WAIT_S, not the stock gate's 3.5 s
      assert trim != control and any(r["fault_temp"] and r["fault_cause"] == Cause.AUTH_LOST for r in trim)
    else:
      # at the stop the stream is not expected: AUTH_LOST alone waits silently (the i-stop), AUTH_HELD beside it is a fault
      assert both != trim and any(r["fault_temp"] and r["fault_cause"] == Cause.AUTH_LOST for r in both)


# ---- change M and the SPEED page's bit: decode ----
class TestDecodeM:
  @pytest.mark.parametrize("set_id", range(11))
  def test_set_codes_are_todays(self, set_id):
    d = angle.decode_slow(slow(3, Page.TRIM, payload=[0xF8, 0x00, trim_b6(0, set_id, True)]), 0x15)
    assert d["trim_deg"] == -0.5 and d["assist_set"] == set_id and d["trim_learn"] and "meas" not in d

  def test_measurement_pages(self):
    dec = lambda sel, hi, lo, f=0: angle.decode_slow(meas_page(3, sel, hi, lo, f), 0x15)   # noqa: E731
    assert dec(11, -5, 0x81).items() >= {"meas": 11, "lag16": -5, "abs_ok_b": 0x81}.items()
    assert dec(11, -128, 1)["lag16"] is None and dec(14, -128, 1)["lag16"] is None
    assert dec(11, 127, 0)["lag16"] == 127 and dec(11, -127, 0)["lag16"] == -127
    assert dec(14, 9, 0x01).items() >= {"meas": 14, "lag16": 9, "fine_bad_raw": 1}.items()
    assert dec(12, -24000 >> 8, -24000 & 0xFF)["coarse_offset"] == -24000
    assert dec(13, 0xFF, 0xFE)["coarse_conf"] == 0xFFFE
    d = dec(15, 0x12, 0x34, angle.V53_AUTH_LOST | angle.V53_SERVICE)
    assert d["meas"] == 15 and d["auth_lost"] and d["service"] and not d["motor_mode"]
    assert not {"lag16", "coarse_offset", "coarse_conf", "trim_deg", "assist_set"} & set(d)
    # rc4 build g: 15 is MEAS_PASS, bytes 4-5 the pass timer, big-endian u16 (was reserved, flags only)
    assert d["pass_timer"] == 0x1234 and dec(15, 0xFF, 0xFF)["pass_timer"] == 0xFFFF and dec(15, 0, 0)["pass_timer"] == 0
    assert not any("pass_timer" in dec(sel, 0x12, 0x34) for sel in (11, 12, 13, 14))
    for sel in (11, 12, 13, 14, 15):
      d = dec(sel, 0, 0, angle.V53_MODE)
      assert d["motor_mode"] and not d["auth_lost"] and "trim_learn" in d

  def test_older_builds_read_a_trim(self):
    for build in (None, 0x13, 0x14):
      d = angle.decode_slow(meas_page(3, 12, 0x10, 0x00), build)
      assert d["trim_deg"] == 1.0 and "meas" not in d and "coarse_offset" not in d

  def test_feedback_keeps_the_last_real_trim(self, monkeypatch):
    logs = []
    monkeypatch.setattr(angle.carlog, "info", lambda x: logs.append(x))
    fb = _ready_fb()
    _feed(fb, [(angle.FB_SLOW_ADDR, slow(3, Page.TRIM, payload=[0xF8, 0x00, trim_b6(0, 7, True)])), (angle.FB_FAST_ADDR, fast(3))])
    assert (fb.trim_deg, fb.assist_set, fb.trim_learn) == (-0.5, 7, True)
    c = 4
    for sel, hi, lo in ((11, 3, 1), (13, 0, 200), (14, 3, 0), (12, 0x01, 0x2C), (12, 0x01, 0x2C), (15, 0, 0), (13, 0, 201)):
      _feed(fb, [(angle.FB_SLOW_ADDR, meas_page(c, sel, hi, lo)), (angle.FB_FAST_ADDR, fast(c))])
      assert (fb.trim_deg, fb.assist_set) == (-0.5, 7) and fb.pages[Page.TRIM]["meas"] == sel and fb.ready
      c = angle.next_counter(c)
    assert (fb.coarse_offset, fb.coarse_conf) == (300, 201)
    coarse = [(x["offset"], x["conf"]) for x in logs if x.get("event") == "mazdaAngleEpsCoarse"]
    assert coarse == [(None, 200), (300, 200), (300, 201)]

  def test_feedback_keeps_the_latest_sample_and_flag_bytes(self):
    # for carStateSP (coordinator ruling on item M, 2026-12-20): the lag sample as sent (-128: SAS invalid), the two flag
    # bytes, None until the first of each; the pass timer from MEAS_PASS (rc4 build g; before it, not decoded)
    fb = _ready_fb()
    assert (fb.meas_lag, fb.abs_ok_b, fb.fine_bad_raw, fb.pass_timer) == (None,) * 4
    c = 3
    for sel, hi, lo, want in ((11, -5, 0x81, (-5, 0x81, None)), (14, 9, 1, (9, 0x81, 1)), (11, -128, 0, (-128, 0, 1)),
                              (12, 0x01, 0x2C, (-128, 0, 1)), (13, 0, 7, (-128, 0, 1)), (15, 0x7F, 0x7F, (-128, 0, 1))):
      _feed(fb, [(angle.FB_SLOW_ADDR, meas_page(c, sel, hi, lo)), (angle.FB_FAST_ADDR, fast(c))])
      assert (fb.meas_lag, fb.abs_ok_b, fb.fine_bad_raw) == want, sel
      c = angle.next_counter(c)
    _feed(fb, [(angle.FB_SLOW_ADDR, slow(c, Page.TRIM, payload=[0x7F, 0x00, trim_b6(0, 3)])), (angle.FB_FAST_ADDR, fast(c))])
    # was (-128, 0, 1, None) while code 15 was reserved; rc4 build g made it the pass timer: the SET 15 page above set it
    assert (fb.meas_lag, fb.abs_ok_b, fb.fine_bad_raw, fb.pass_timer) == (-128, 0, 1, 0x7F7F)

  def test_rc4_rotation_keeps_the_trim_and_its_ages(self, monkeypatch):
    # rc4 build g's rotation from a run start: LAG_A, TRIM, CONF, TRIM, LAG_F, TRIM, OFF, PASS (TRIM-id slot every 96 ms):
    # trim_deg and SET refresh on 3 of 8 (gaps 192, 192, 384 ms); LEARN and the flags ride on all 8, so trim_learn
    # (TRIM_LEARN_AGE_S) and the flag age (V53_FLAG_AGE_S) never lapse, and the trim and set hold through the PASS page
    logs = []
    monkeypatch.setattr(angle.carlog, "error", lambda x: logs.append(x))
    fb = _ready_fb()
    rot = [(angle.MEAS_LAG_A, 2, 0x81), (5, 0xF8, 0x00), (angle.MEAS_CONF, 0, 9), (5, 0xF8, 0x00), (angle.MEAS_LAG_F, 1, 0),
           (5, 0xF8, 0x00), (angle.MEAS_OFF, 0x01, 0x2C), (angle.MEAS_PASS, 0x05, 0xDC)]
    c = 3
    for i in range(4 * 8):
      sel, hi, lo = rot[i % 8]
      for j in range(10):                     # 96 ms per TRIM-id page, the fast frame every ~10 ms between
        frames = [(angle.FB_FAST_ADDR, fast(c))]
        if j == 0:
          frames.insert(0, (angle.FB_SLOW_ADDR, slow(c, Page.TRIM, payload=[hi & 0xFF, lo, trim_b6(angle.V53_SERVICE, sel, True)])))
        _feed(fb, frames, dt=0.0096)
        c = angle.next_counter(c)
        if i >= 2:
          assert fb.trim_learn and fb.v53_flags & angle.V53_SERVICE, (i, j)
          assert (fb.trim_deg, fb.assist_set) == (-0.5, 5), (i, j)
    assert fb.pass_timer == 1500 and fb.pass_timer * angle.PASS_TIMER_US == 1200.
    assert not [x for x in logs if x.get("event") == "mazdaAngleEpsSetInvalid"]

  def test_flags_from_a_measurement_page(self, item_i_on):
    fb = _ready_fb()
    _feed(fb, [(angle.FB_SLOW_ADDR, speed_page(3, held=True)), (angle.FB_SLOW_ADDR, meas_page(3, 11, 0, 0, angle.V53_AUTH_LOST)),
               (angle.FB_FAST_ADDR, fast(3, Reason.STOCK_INHIBIT, armed=False))])
    assert fb.monitor_cause == Cause.AUTH_LOST

  def test_speed_bit_20_moves_nothing_else(self):
    for w in (0, 0x3FF, 0x3FF << 10, 0xC00000 | 0x12345, 0xFFFFFF & ~(1 << 20)):
      a = angle.decode_slow(slow(3, Page.SPEED, payload=list(w.to_bytes(3, "big"))), 0x15)
      b = angle.decode_slow(slow(3, Page.SPEED, payload=list((w | 1 << 20).to_bytes(3, "big"))), 0x15)
      assert not a["auth_held"] and b["auth_held"] and {k: v for k, v in a.items() if k != "auth_held"} == \
        {k: v for k, v in b.items() if k != "auth_held"}
      for build in (None, 0x13, 0x14):
        assert "auth_held" not in angle.decode_slow(slow(3, Page.SPEED, payload=list((w | 1 << 20).to_bytes(3, "big"))), build)

  def test_dbc_documents_the_new_signals(self):
    from opendbc.can import CANParser
    p = CANParser("mazda_2017", [("EPS_ANGLE_STATUS", 0)], 0)
    t = 0
    for sel, hi, lo, flags in ((11, -5, 0x81, angle.V53_AUTH_LOST), (12, 0x01, 0x2C, angle.V53_SERVICE), (7, 0x10, 0x00, angle.V53_MODE)):
      t += 10_000_000
      dat = meas_page(3, sel, hi, lo, flags) if sel > 10 else slow(3, Page.TRIM, payload=[hi, lo, trim_b6(flags, sel)])
      p.update([(t, [(angle.FB_SLOW_ADDR, dat, 0)])])
      v, d = p.vl["EPS_ANGLE_STATUS"], angle.decode_slow(dat, 0x15)
      assert (v["SET"], v["AUTH_LOST"], v["MOTOR_MODE"], v["SERVICE"]) == (sel, d["auth_lost"], d["motor_mode"], d["service"])
      assert (v["MEAS_HI"], v["MEAS_LO"]) == (dat[4] - 256 if dat[4] & 0x80 else dat[4], dat[5])
    t += 10_000_000
    p.update([(t, [(angle.FB_SLOW_ADDR, speed_page(3, held=True, kph=50.), 0)])])
    assert (p.vl["EPS_ANGLE_STATUS"]["AUTH_HELD"], p.vl["EPS_ANGLE_STATUS"]["SPD_USED"]) == (1, 50.)


# ---- T-H8: planted controls, each must fail the check made for it ----
def _hold_drive_frame():
  r = Run()
  modes = [r.step()[0] for _ in range(15)]
  return modes.index(D)


def _hold_needs_fresh():
  r = Run()
  r.step()
  r.step(fresh=False, dt=angle.FB_HOST_MAX_AGE_S + 0.01)
  return r.s.standby_frames == 0


def _ref_seen_survives_a_new_run(fb_cls):
  fb = fb_cls()
  _feed(fb, [(angle.FB_SLOW_ADDR, slow(0)), (angle.FB_FAST_ADDR, fast(0))])
  for c in (1, 2):
    _feed(fb, [(angle.FB_FAST_ADDR, fast(c))])
  _feed(fb, [(angle.FB_SLOW_ADDR, slow(0)), (angle.FB_FAST_ADDR, fast(0, ref_latched=False))])
  for c in (1, 2):
    _feed(fb, [(angle.FB_FAST_ADDR, fast(c, ref_latched=False))])
  return not fb.first_latch_wait


def _auth_quiet_when_not_expected():
  fb = _auth_fb()
  return _hold_auth(fb, 5., expected=False) is None


class TestPlanted:
  def test_hold_10(self, monkeypatch):
    assert _hold_drive_frame() == 2
    monkeypatch.setattr(angle, "STANDBY_HOLD_FRAMES", 10)
    assert _hold_drive_frame() != 2

  def test_hold_on_a_stale_frame(self, monkeypatch):
    assert _hold_needs_fresh()
    monkeypatch.setattr(AngleFeedback, "hold_ok", property(lambda self: self.fast is not None and self.fast["armed"]))
    assert not _hold_needs_fresh()

  def test_ref_seen_cleared_on_counter_0(self):
    class Planted(AngleFeedback):
      def add_frame(self, addr, dat, t_ns=None):
        if addr in angle.FB_FAST_ADDRS.values() and len(dat) == 8 and dat[6] & 0xF == 0:
          self.ref_seen = False
        super().add_frame(addr, dat, t_ns)
    assert _ref_seen_survives_a_new_run(AngleFeedback)
    assert not _ref_seen_survives_a_new_run(Planted)

  def test_auth_wait_counted_while_not_expected(self, monkeypatch, item_i_on):
    assert _auth_quiet_when_not_expected()
    real = AngleFeedback.auth_tick
    monkeypatch.setattr(AngleFeedback, "auth_tick", lambda self, expected: real(self, True))
    assert not _auth_quiet_when_not_expected()
