"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

unasked_torque.py: the EPS gives steering torque though neither openpilot nor the car's own lane keeping has asked for any.
"""
import numpy as np
import pytest

from opendbc.car.mazda import angle, angle_v6, unasked_torque
from opendbc.car.mazda.interface import CarInterface
from opendbc.car.mazda.tests.test_mazda_angle_stack import ThinEpsCar, _sine, phase, run
from opendbc.car.mazda.unasked_torque import LKAS_EFFECTIVE_MAX, LKAS_EFFECTIVE_MAX_V6, UNASKED_TORQUE_S, UnaskedTorque, camera_asks

MS = 1_000_000
BUILDS = [b for b, _ in angle.FIRMWARES]
CAL = dict(angle.FIRMWARES.keys())
STOCK_FRAME = "88000020020000c7"         # the camera's 0x243 with lines in sight and nothing asked, 0 km/h to 113 km/h alike (drive 00000200)


def go(w, torque, ms, asked=lambda t: False, start=0, frames=True):
  """10 ms updates, 0x241 every 12: the ms from start at which it came on, else None. torque: counts, or of the ms from start."""
  on = None
  for t in range(start, start + ms, 10):
    y = torque(t - start) if callable(torque) else torque
    n = ((t + 10) // 12 - t // 12) if frames else 0
    w.update(1_000_000 * MS + t * MS, asked(t - start), [y] * n)
    if w.on and on is None:
      on = t - start
  return on


def steered(torque=600):
  """Openpilot has steered up to 0 ms."""
  w = UnaskedTorque()
  go(w, torque, 1000, asked=lambda t: True, start=-1000)
  assert not w.on and not w.seen
  return w


class TestWatch:
  @pytest.mark.parametrize("sign", [1, -1])
  @pytest.mark.parametrize("torque", [44, 408, 1244])
  def test_a_torque_that_stays_is_told_after_the_wait_and_until_it_is_gone(self, sign, torque):
    w = steered(sign * torque)
    assert 880 <= go(w, sign * torque, 3000) <= 920
    go(w, sign * 24, 500, start=3000)
    assert w.on                                                        # under 40 again is not gone
    go(w, sign * 16, 100, start=3500)
    assert not w.on and w.seen
    assert go(w, 0, 60_000, start=3600) is None and w.seen             # the drive's, whatever comes

  @pytest.mark.parametrize("full,step", [(1724, 8), (1724, 9), (1178, 6), (862, 6)])
  def test_the_longest_healthy_fades(self, full, step):
    # the EPS's own release, units a 4 ms tick, from full torque: 0.86 s to nothing at the longest
    assert go(steered(), lambda t: max(0., full - step * t / 4) * .7217, 5000) is None

  @pytest.mark.parametrize("slower,told", [(1.0, False), (1.05, False), (1.3, True)])
  @pytest.mark.parametrize("name", ["no hand", "hand", "cancel"])
  def test_v6s_fall_after_its_own_end(self, name, slower, told):
    """No warning on the largest torque seen at each moment. The planted slower fall is told."""
    t, u = zip(*unasked_torque.V6_END_FALL[name], strict=True)
    w = steered()
    w.most = LKAS_EFFECTIVE_MAX_V6
    assert (go(w, lambda ms: float(np.interp(ms / 1000 / slower, t, u)), 5000) is not None) is told

  def test_what_counts_as_a_reading(self):
    """V6 gives up to 2208 units. An empty frame reads 2048 counts and is never a torque. Every other build: as before."""
    assert angle_v6.V6_ROWS["R-S1"]["d_max"] * .7217 < LKAS_EFFECTIVE_MAX_V6 < 2044 and LKAS_EFFECTIVE_MAX == 1300
    for most, in_, out in ((LKAS_EFFECTIVE_MAX, 1300, 1304), (LKAS_EFFECTIVE_MAX_V6, 1800, 1804)):
      for sign in (1, -1):
        w = steered()
        assert w.most == LKAS_EFFECTIVE_MAX
        w.most = most
        assert 880 <= go(w, sign * in_, 3000) <= 920
        w = steered()
        w.most = most
        assert go(w, sign * out, 3000) is None and go(w, -2048, 3000, start=3000) is None

  def test_the_edges(self):
    assert go(steered(), 40, 20_000) is None                           # not over it
    assert go(steered(), lambda t: 400 if t < 860 else 0, 5000) is None
    assert go(steered(), lambda t: 400 if t % 500 < 12 else 0, 20_000) is None      # single frames are no torque

  def test_the_cars_own_lane_keeping(self):
    # 2.7 s of asking, as in drive 00000200, on and on: silent; and from its last frame the same wait
    w = steered()
    assert go(w, 224, 30_000, asked=lambda t: t % 62 < 10) is None
    assert 830 <= go(w, 224, 2000, start=30_000) <= 920             # its last frame is up to 50 ms back
    assert go(steered(), lambda t: 224 if t < 2700 else max(0, 224 - (t - 2700)), 6000, asked=lambda t: t < 2700 and t % 62 < 10) is None

  @pytest.mark.parametrize("away", [150, 500, 30_000])
  def test_a_lost_0x241_starts_the_wait_over(self, away):
    # what asked meanwhile was not seen either: the comma's own link was away
    w = steered()
    go(w, 0, away, frames=False)
    assert go(w, lambda t: 600 if t < 800 else 0, 3000, start=away) is None
    w = steered()
    go(w, 400, away, frames=False)
    assert 880 <= go(w, 400, 2000, start=away) <= 920                  # but a torque that stays is found after it

  def test_a_short_gap_does_not(self):
    w = steered()
    go(w, 400, 500)
    go(w, 400, 60, start=500, frames=False)
    assert 320 <= go(w, 400, 1000, start=560) <= 360

  def test_a_cold_start(self):
    for first in (0, -2048, 4):                                        # an EPS that is not up yet sends an empty frame: raw 0
      w = UnaskedTorque()
      assert go(w, first, 20_000) is None and not w.seen
      assert go(w, 0, 20_000, start=20_000) is None and not w.seen
    assert 880 <= go(UnaskedTorque(), 300, 3000) <= 920                # but a comma that starts beside a fault says so

  def test_the_camera_frames(self):
    idle, ready = bytes.fromhex("58000820020000c2"), bytes.fromhex(STOCK_FRAME)
    assert not camera_asks(idle) and not camera_asks(ready)
    for req in (1, 231, -300):
      raw = 0x800 + req
      assert camera_asks(bytes([0x80 | raw >> 8, raw & 0xFF]) + ready[2:])


class FaultyEpsCar(ThinEpsCar):
  """An EPS whose torque word keeps `stuck` counts whatever it is asked. camera: the 0x243 the panda forwards to it, for its echo."""
  stuck = None
  camera = None

  def __init__(self, build):
    super().__init__()
    self.build, self.cal_id = build, CAL[build]

  def react(self, sends, allowed):
    super().react(sends, allowed)
    self.eps_effective = self.stuck if self.stuck is not None else 600. if self.drive else 0.


@pytest.mark.parametrize("build", BUILDS)
class TestStack:
  """The real interface, carState and controller behind the simulated EPS of each listed build."""

  def drive(self, monkeypatch, build, stuck=None, camera=None, after=400, again=300, src=128):
    seen, init = [], UnaskedTorque.update

    def keep(self, *a):
      init(self, *a)
      seen.append((self.on, self.seen))
    monkeypatch.setattr(unasked_torque.UnaskedTorque, "update", keep)
    sim, update = FaultyEpsCar(build), CarInterface.update

    def echo(self, can_packets):
      # what the panda forwarded comes back as src 128, every 60 ms as the camera sends it
      ((t, frames),) = can_packets
      forwarded = [(0x243, sim.camera, src)] if sim.camera is not None and sim.frame % 6 == 0 else []
      return update(self, [(t, frames + forwarded)])
    monkeypatch.setattr(CarInterface, "update", echo)

    def fault(s, i):
      s.stuck = stuck if i >= 300 else None

    def off(s, i):
      s.camera = bytes.fromhex(camera) if camera else None

    def back(s, i):
      s.stuck = s.camera = None
    recs = run([("idle", 100, False, lambda i: 0., None), ("engaged", 500, True, _sine(3., 300), fault), ("off", after, False, lambda i: 0., off),
                ("again", again, True, lambda i: 0., back)], sim=sim)
    monkeypatch.undo()
    return recs, seen

  def test_more_torque_than_the_older_builds_can_give(self, monkeypatch, build):
    # 1452 counts, 2012 units: V6 can, and is told. From the others it is no torque
    _, seen = self.drive(monkeypatch, build, stuck=1452.)
    assert any(on for on, _ in seen) is (build == angle.V6_BUILD)

  def test_healthy(self, monkeypatch, build):
    recs, seen = self.drive(monkeypatch, build)
    assert set(seen) == {(False, False)}
    assert all(r["mode"] == angle.MODE_DRIVE for r in phase(recs, "engaged")[100:] + phase(recs, "again")[100:])

  def test_told_after_openpilot_let_go_and_no_drive_after_it(self, monkeypatch, build):
    recs, seen = self.drive(monkeypatch, build, stuck=-400., camera=STOCK_FRAME)
    up = next(i for i, (on, _) in enumerate(seen) if on)
    assert abs(up - 600 - UNASKED_TORQUE_S * 100) <= 4
    assert all(on for on, _ in seen[up:1000]) and not any(on for on, _ in seen[1010:]) and all(s for _, s in seen[up:])
    assert all(r["mode"] == angle.MODE_DRIVE for r in phase(recs, "engaged")[100:])       # while it is asked for there is nothing to see here
    assert not any(r["mode"] == angle.MODE_DRIVE for r in phase(recs, "again"))
    assert not any(r["fault_temp"] or r["fault_perm"] for r in recs[:1000])

  @pytest.mark.parametrize("src", [128, 0])
  def test_silent_while_the_cars_lane_keeping_asks(self, monkeypatch, build, src):
    # 0: the panda's relay is not open yet, or it is a dashcam; drive 0000000c--eb4d40dd2a had 314 false ones without it
    asks = bytes([0x88, 0xE7]) + bytes.fromhex(STOCK_FRAME)[2:]
    _, seen = self.drive(monkeypatch, build, stuck=224., camera=asks.hex(), again=50, src=src)
    assert set(seen) == {(False, False)}


class TestTheCameraAfterV6sOwnEnd:
  """V6 ends steering itself (TRACK_FAULT) and its torque falls. The driver's CANCEL brings the camera's frames to the EPS in the middle of it, which
  cuts what is left in one step; and the car's own lane keeping may then ask for torque of its own. That torque is asked for: it is never
  taken for an end that is not carried out. One that stays with nobody asking is still told."""
  END, CANCEL = 300, 330                       # frames of the engaged phase: the EPS's word, and the camera's first frame 0.3 s later

  def drive(self, monkeypatch, torque, asks, src=128):
    """torque(ms since the camera came) once it is there; asks(ms): the camera's request in counts. When it is told, in ms after the camera came."""
    told, init, sim, update = [], UnaskedTorque.update, FaultyEpsCar(angle.V6_BUILD), CarInterface.update

    def keep(self, *a):
      init(self, *a)
      told.append(self.on)
    monkeypatch.setattr(unasked_torque.UnaskedTorque, "update", keep)

    def echo(self, can_packets):
      ((t, frames),) = can_packets
      forwarded = [(0x243, sim.camera, src)] if sim.camera is not None and sim.frame % 6 == 0 else []
      return update(self, [(t, frames + forwarded)])
    monkeypatch.setattr(CarInterface, "update", echo)

    def end(s, i):
      if i == self.END:
        s.fault, s.reason = True, angle.Reason.TRACK_FAULT
      s.stuck = 600. * max(0., 1. - (i - self.END) / 80) if i >= self.END else None      # 0.8 s from full torque

    def camera(s, i):
      s.stuck, raw = float(torque(i * 10)), 0x800 + asks(i * 10)
      s.camera = bytes([0x80 | raw >> 8, raw & 0xFF]) + bytes.fromhex(STOCK_FRAME)[2:]
    recs = run([("idle", 100, False, lambda i: 0., None), ("engaged", self.CANCEL, True, lambda i: 5., end), ("camera", 1500, False, lambda i: 0., camera)],
               sim=sim)
    monkeypatch.undo()
    n = 100 + self.CANCEL
    assert recs[100 + self.END - 1]["mode"] == angle.MODE_DRIVE and recs[n - 1]["mode"] == angle.MODE_STANDBY and not any(told[:n])
    return next((i * 10 for i, on in enumerate(told[n:]) if on), None)

  def test_the_step_to_nothing(self, monkeypatch):
    assert self.drive(monkeypatch, lambda t: 0, lambda t: 0) is None

  @pytest.mark.parametrize("src", [128, 0])
  @pytest.mark.parametrize("sign", [1, -1])
  @pytest.mark.parametrize("since", [0, 500, 3000])
  def test_the_cameras_own_torque(self, monkeypatch, src, sign, since):
    # at once, during the wait, or long after: 0x241 follows its request, for the rest of the drive
    asks = lambda t: sign * 231 if t >= since else 0  # noqa: E731
    assert self.drive(monkeypatch, lambda t: sign * 224 if t >= since + 60 else 0, asks, src) is None

  def test_a_torque_that_outlives_the_camera_is_told(self, monkeypatch):
    # asked for during 3 s, then not any more, and it stays: from the last request the same wait
    ms = self.drive(monkeypatch, lambda t: 224, lambda t: 231 if t < 3000 else 0)
    assert ms is not None and 3000 + 800 <= ms <= 3000 + 1000

  def test_a_torque_the_camera_never_asked_for_is_told(self, monkeypatch):
    ms = self.drive(monkeypatch, lambda t: 224, lambda t: 0)
    assert ms is not None and ms <= 900                                # the wait began when openpilot let go
