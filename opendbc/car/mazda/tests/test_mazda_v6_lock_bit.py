"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

V6 ends a dead torque cell by itself: the torque is 0 at once, and from the third pass on (12 ms) the stock LKAS fault, which stays until the
ignition is off. openpilot reads that fault from 0x241 as it always did: steering is over in that frame, with an alert, and does not come back.
"""
from opendbc.can import CANPacker
from opendbc.car.mazda import angle
from opendbc.car.mazda.angle import Reason
from opendbc.car.mazda.tests.test_mazda_angle_stack import ThinEpsCar, _sine, phase, run


class LockedEpsCar(ThinEpsCar):
  locked = False

  def can(self):
    msgs = super().can()
    if not self.locked:
      return msgs
    packer = CANPacker("mazda_2017")
    fault = packer.make_can_msg("STEER_RATE", 0, {"LKAS_REQUEST": 0, "LKAS_EFFECTIVE": 0, "LKAS_BLOCK": 1, "LKAS_FAULT": 1})
    return [fault if (addr, bus) == (0x241, 0) else (addr, dat, bus) for addr, dat, bus in msgs]

  def react(self, sends, allowed):
    super().react(sends, allowed)
    if self.locked:                         # our pages say STOCK_INHIBIT, which alone is an ordinary pause at a stop
      self.drive = self.armed = False
      self.reason = Reason.STOCK_INHIBIT


def test_the_epss_own_lock_ends_steering_at_once_and_for_good():
  sim = LockedEpsCar()

  def lock(s, i):
    s.locked = s.locked or i >= 200
  recs = run([("idle", 100, False, lambda i: 0., None), ("engaged", 900, True, _sine(3., 300), lock), ("off", 50, False, lambda i: 0., None),
              ("again", 400, True, lambda i: 0., None)], sim=sim, controlsd=True)
  engaged = phase(recs, "engaged")
  assert all(r["mode"] == angle.MODE_DRIVE for r in engaged[100:199]) and not any(r["fault_perm"] for r in engaged[:200])
  first = next(i for i, r in enumerate(engaged) if r["fault_perm"])
  assert 200 <= first <= 202                                             # 0x241 comes every 12 ms: at most two frames later
  assert all(r["fault_perm"] for r in engaged[first:] + phase(recs, "off") + phase(recs, "again"))
  assert not any(r["mode"] == angle.MODE_DRIVE for r in engaged[first + 1:] + phase(recs, "again"))
