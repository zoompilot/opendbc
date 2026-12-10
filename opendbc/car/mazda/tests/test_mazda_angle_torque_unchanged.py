"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The stock-EPS torque path is untouched by the EPS angle mode (M1).

A fixed sweep of torque frames, built by the real mazdacan.create_steering_control, goes through
the panda's safety model in every torque configuration (no param, EPS_HW, EPS_HW + RADAR_RACE, with and without PCM_HOLD), with
driver torque, engagement, timer and the angle mode's own inputs (ENGINE_DATA speed, 0x082, 0x6B2
and 0x6B3 frames) interleaved, then a walk over the whole request range at a rate every envelope allows,
so that any change of max_torque between 0 and 2047 moves a decision (the random part alone never sent a
request between 1321 and 1650 and could not see the 1650 -> 1320 change of 2a47e33b28). The frame bytes
and every panda decision are hashed and compared with the fixture generated from opendbc danger-radar-race
2847d00a28, the torque path the angle branch was last merged with; that tree has no angle mode.

Regenerate only for a deliberate change to the torque path:

  python opendbc/car/mazda/tests/test_mazda_angle_torque_unchanged.py --update
"""
import hashlib
import json
import os
import random
import sys

from opendbc.can import CANPacker
from opendbc.car.mazda import mazdacan
from opendbc.car.mazda.values import CAR, MazdaFlags, MazdaSafetyFlags
from opendbc.car.structs import CarParams
from opendbc.safety.tests.libsafety import libsafety_py

FIXTURE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "mazda_angle_torque_unchanged.json")

# the torque configurations a stock EPS runs: upstream's, every gen1 EPS, and alpha long (the radar race,
# without and with the PCM hold)
TORQUE_PARAMS = (0, MazdaSafetyFlags.EPS_HW, MazdaSafetyFlags.EPS_HW | MazdaSafetyFlags.RADAR_RACE,
                 MazdaSafetyFlags.EPS_HW | MazdaSafetyFlags.RADAR_RACE | MazdaSafetyFlags.PCM_HOLD)
# the range walk: 10 counts a frame
WALK_STEP = 10


class _CP:
  flags = MazdaFlags.GEN1 | MazdaFlags.STEER_TO_ZERO_EPS
  carFingerprint = CAR.MAZDA_CX5_2022


def _steps(rng):
  """(direction, step) pairs: ramps away and back the way the controller moves, with steps past the
  envelope's rate, and absolute values past its ceiling, that the panda must refuse."""
  out = []
  for sign in (1, -1):
    for k in range(300):
      direction = sign if k < 150 else -sign
      out.append((direction, rng.choice((0, 3, 5, 10, 10, 10, 10, 11, 25, 35, 36, 60))))
    out += [(sign, 2047)]
  return out


def sweep():
  """(frame bytes, decision) for the whole sweep, in order."""
  rng = random.Random(0x243)
  packer = CANPacker("mazda_2017")
  safety = libsafety_py.libsafety
  frames, decisions = [], []

  def rx(addr, dat, bus=0):
    safety.safety_rx_hook(libsafety_py.make_CANPacket(addr, bus, dat))

  for param in TORQUE_PARAMS:
    safety.set_current_safety_param_sp(0)
    safety.set_safety_hooks(CarParams.SafetyModel.mazda, param)
    safety.init_tests()
    timer = 0
    last_ok = 0
    for i, (direction, step) in enumerate(_steps(rng)):
      req = max(-2048, min(2047, last_ok + direction * step))
      timer += rng.choice((7000, 10000, 10000, 13000))
      safety.set_timer(timer)
      if i % 3 == 0:
        rx(0x240, bytes([127 + rng.choice((0, 0, 0, 0, 5, -5, 20, -20, 60)), 0, 0, 0, 0, 0, 0, 0]))
      if i % 2 == 0:
        speed = rng.randint(0, 12000)
        rx(0x202, bytes([0, 0, speed >> 8, speed & 0xFF, 0, 0, 0, 0]))
      if i % 5 == 0:
        # inputs only the angle mode reads: they must not move a torque decision
        rx(0x082, bytes(rng.randbytes(8)))
        rx(0x6B2, bytes(rng.randbytes(8)))
        rx(0x6B3, bytes(rng.randbytes(8)))
      if i % 50 == 0:
        safety.set_controls_allowed(i % 400 < 300)
        safety.set_controls_allowed_lateral(i % 150 == 0)
      bit_1 = 0 if i % 7 == 0 else 1
      _, dat, bus = mazdacan.create_steering_control(packer, _CP, i, req, {"BIT_1": bit_1})
      ok = safety.safety_tx_hook(libsafety_py.make_CANPacket(0x243, bus, dat))
      frames.append(dat.hex())
      decisions.append(bool(ok))
      # a refused frame zeroes the panda's reference; the controller restarts from zero the same way
      last_ok = req if ok else 0

    # The whole range: from 0 to +2047 and back, then to -2047 and back, WALK_STEP a frame 10 ms apart, driver hands off,
    # whatever the panda decides. The step is inside every envelope's rate and real-time limits (10 a frame and 300 per
    # 250 ms at the least), so the climb is allowed up to the envelope's max_torque and refused from there (the panda's
    # reference drops to 0 on the first refusal, so the rest of the climb and the descent are refused by the rate until
    # it is back near 0): the same frames on every tree, and decisions that move with max_torque anywhere in 0..2047
    safety.set_controls_allowed(True)
    safety.set_controls_allowed_lateral(False)
    rx(0x240, bytes([127, 0, 0, 0, 0, 0, 0, 0]))
    for sign in (1, -1):
      up = list(range(0, 2047, WALK_STEP)) + [2047]
      for k, mag in enumerate(up + up[::-1][1:]):
        timer += 10000
        safety.set_timer(timer)
        if k % 2 == 0:
          rx(0x202, bytes([0, 0, 0x0F, 0xA0, 0, 0, 0, 0]))   # 40 km/h
        _, dat, bus = mazdacan.create_steering_control(packer, _CP, k, sign * mag, {"BIT_1": 1})
        ok = safety.safety_tx_hook(libsafety_py.make_CANPacket(0x243, bus, dat))
        frames.append(dat.hex())
        decisions.append(bool(ok))
  return frames, decisions


def digest(frames, decisions):
  return {
    "n": len(frames),
    "frames_sha256": hashlib.sha256("".join(frames).encode()).hexdigest(),
    "decisions_sha256": hashlib.sha256(bytes(decisions)).hexdigest(),
    "allowed": sum(decisions),
  }


def test_torque_path_unchanged():
  with open(FIXTURE) as f:
    expected = json.load(f)["digest"]
  assert digest(*sweep()) == expected


def test_sweep_exercises_both_decisions():
  # a sweep the panda passed or refused throughout would prove nothing
  frames, decisions = sweep()
  assert 0 < sum(decisions) < len(decisions)
  assert len(set(frames)) > 100


def test_sweep_covers_the_whole_range():
  # requests every WALK_STEP from 0 to 2047 are sent on both signs, so a change of max_torque anywhere in the range
  # changes a decision (the random part alone never sent one between 1321 and 1650)
  frames, decisions = sweep()
  reqs = [((int(f[:4], 16) & 0xFFF) - 2048) for f in frames]
  for sign in (1, -1):
    sent = {abs(r) for r in reqs if r * sign > 0}
    assert set(range(WALK_STEP, 2047, WALK_STEP)) | {2047} <= sent, sign
  # and the climb is allowed up to each envelope's ceiling: some request above 800 (param 0's) passes
  assert any(ok and abs(r) > 800 for r, ok in zip(reqs, decisions, strict=True))


if __name__ == "__main__":
  if "--update" in sys.argv:
    with open(FIXTURE, "w") as f:
      json.dump({"note": "generated by this file's --update; see its docstring", "digest": digest(*sweep())}, f, indent=1)
      f.write("\n")
  else:
    print(json.dumps(digest(*sweep()), indent=1))
