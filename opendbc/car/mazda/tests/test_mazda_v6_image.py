"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

This side's tables of the listed V6 image are the image's own (v6_image.py), and any that is not is found. The image itself
is not in this repo: EPS_V6_IMAGE_BIN names it.
"""
import os
import struct

import pytest

from opendbc.car.mazda import angle, angle_v6
from opendbc.car.mazda.tests import v6_image

NAME = angle.V6_IMAGES[0]


def image(row=None, rom=None, clamp=None, mon=None, speeds=None) -> bytearray:
  """A blank image with this side's tables, or the given ones, where V6 has them."""
  b = bytearray(b"\xFF" * v6_image.SIZE)
  row = {**angle_v6.V6_ROWS[NAME], **(row or {})}
  rom_axis, vals = angle_v6.ROM_TABLES[row["rom"]]
  rom = rom or vals
  b[v6_image.CAL6[0]:v6_image.CAL6[0] + 4] = v6_image.CAL6_MAGIC
  struct.pack_into(">HH", b, v6_image.CAL6[0] + 4, row["raise_mask"], row["raise_mask"] ^ 0xFFFF)
  struct.pack_into(">H", b, v6_image.CAL6[0] + 64, row["v_end"])
  struct.pack_into(">12i", b, v6_image.CAL6[0] + 16, *row["ceil6"], *row["rl6"])
  for at in v6_image.ROM_AXES:
    struct.pack_into(">9h", b, at, *(speeds or rom_axis))
  for at, t in zip(v6_image.ROM_TABLES, (rom, mon or rom), strict=True):
    struct.pack_into(">9h", b, at, *t)
  clamp = clamp or angle.V6_CLAMP[angle.V6_BUILD, angle.CAL_ID]
  struct.pack_into(f">{len(clamp)}h", b, 0x4F1E4, *clamp)
  return b


def test_the_listed_image():
  path = os.environ.get("EPS_V6_IMAGE_BIN", "")
  if not os.path.exists(path):
    pytest.skip("EPS_V6_IMAGE_BIN does not name the V6 image")
  with open(path, "rb") as f:
    img = f.read()
  assert v6_image.identity_problems(img) == [] and v6_image.problems(img, NAME) == []


def test_equal_tables_pass():
  assert v6_image.problems(image(), NAME) == []


@pytest.mark.parametrize("k", ["ceil6", "rl6"])
def test_a_row_one_unit_off_is_refused(k):
  for i in range(6):
    t = list(angle_v6.V6_ROWS[NAME][k])
    t[i] += 1
    assert [p[:len(k)] for p in v6_image.problems(image(row={k: tuple(t)}), NAME)] == [k]


@pytest.mark.parametrize("k,v", [("raise_mask", 0x120), ("raise_mask", 0), ("v_end", 211), ("v_end", 240)])
def test_another_set_or_end_of_the_raise_is_refused(k, v):
  assert [p[:len(k)] for p in v6_image.problems(image(row={k: v}), NAME)] == [k]


def test_the_rows_against_the_trial_image():
  """The numbers of this side against the newest trial image the builder has, whatever its CAL_ID (EPS_V6_CARLIKE)."""
  path = os.environ.get("EPS_V6_CARLIKE", "")
  if not os.path.exists(path):
    pytest.skip("EPS_V6_CARLIKE does not name a trial image")
  with open(path, "rb") as f:
    img = f.read()
  assert v6_image.problems(img, NAME) == []
  bad = bytearray(img)
  bad[0x1D13A] ^= 1                  # one bit of the monitor's table
  assert v6_image.problems(bytes(bad), NAME) != []


@pytest.mark.parametrize("raw", [150, 209, 215, 220])
def test_a_rise_is_no_row(raw):
  row = list(angle.V6_CLAMP[angle.V6_BUILD, angle.CAL_ID])
  row[raw + 1] = row[raw] + 1
  assert v6_image.cap_problems(bytes(image(clamp=row)), NAME) == [f"target clamp: no clamp row at {v6_image.CLAMP_AT:#x}"]


def test_the_rom_table_and_the_clamp():
  t = list(angle_v6.ROM_TABLES[angle_v6.V6_ROWS[NAME]["rom"]][1])
  t[4] -= 1
  assert len(v6_image.problems(image(rom=tuple(t)), NAME)) == 2
  assert ["0x1d12c" in p for p in v6_image.problems(image(mon=tuple(t)), NAME)] == [True]
  # the right values on other speeds: stock's where this side has V6's own, and the other way round
  other = next(s for s in ((20, 40, 60, 80, 100, 120, 160, 200, 240), (40, 80, 90, 100, 120, 160, 200, 220, 240)) if s != angle_v6.ROM_TABLES["R"][0])
  assert len(v6_image.problems(image(speeds=other), NAME)) == 2


class TestCap:
  """The host's cap against the clamp row in the image's bytes, at all 601 speeds."""

  def test_the_images_own_row_passes(self):
    assert v6_image.cap_problems(bytes(image()), NAME) == []

  @pytest.mark.parametrize("raw", [0, 40, 68, 100, 139, 160, 200, 599, 600])
  def test_the_hosts_row_one_step_too_high_at_one_speed(self, monkeypatch, raw):
    b, pair = bytes(image()), (angle.V6_BUILD, angle.CAL_ID)
    row = list(angle.V6_CLAMP[pair])
    row[raw] += 1
    monkeypatch.setitem(angle.V6_CLAMP, pair, tuple(row))
    got = v6_image.cap_problems(b, NAME)
    assert any(f"at {raw / 2:g} km/h" in p and p.startswith("target clamp") for p in got)

  @pytest.mark.parametrize("raw", [68, 139, 200, 600])
  def test_the_images_row_one_step_lower_at_one_speed(self, raw):
    row = list(angle.V6_CLAMP[angle.V6_BUILD, angle.CAL_ID])
    raw = next(k for k in range(raw, 601) if k == 600 or row[k] > row[k + 1])      # the end of a flat piece: it stays a row that never rises
    row[raw] -= 1
    assert any(f"at {raw / 2:g} km/h" in p for p in v6_image.cap_problems(bytes(image(clamp=row)), NAME))

  @pytest.mark.parametrize("raw", [90, 100, 145, 160, 200, 300, 353, 354, 500])
  def test_a_row_one_step_too_close_to_what_is_asked(self, monkeypatch, raw):
    """An image whose row leaves 0.1 deg less than the distance at one speed is refused, also where this side has the same row."""
    pair, inside = (angle.V6_BUILD, angle.CAL_ID), v6_image.INSIDE if raw < v6_image.FAST_RAW else v6_image.INSIDE_FAST
    near = max(v6_image.asked(raw / 2, raw / 2 - x) for x in (0., 0.5)) + inside - 1
    row = tuple(min(x, near) if k >= raw else x for k, x in enumerate(angle.V6_CLAMP[pair]))
    monkeypatch.setitem(angle.V6_CLAMP, pair, row)
    got = v6_image.cap_problems(bytes(image(clamp=row)), NAME)
    assert any(p.startswith(f"the cap at {raw / 2:g} km/h") and "closer than" in p for p in got)

  def test_the_first_v6_row_is_refused(self):
    """k22's and before: lower than V5.2's from 40 to 109.5 km/h, which this side's cap no longer keeps to."""
    row = [round(x * 0.87) if 80 <= k < 210 else x for k, x in enumerate(angle.V6_CLAMP[angle.V6_BUILD, angle.CAL_ID])]
    row = [min(row[:k + 1]) for k in range(601)]
    got = v6_image.cap_problems(bytes(image(clamp=row)), NAME)
    assert sum("km/h ahead" in p for p in got) > 50 and sum("closer than" in p for p in got) > 50

  def test_no_row_at_its_address_or_none_on_this_side(self, monkeypatch):
    b = image()
    b[v6_image.CLAMP_AT:v6_image.CLAMP_AT + 2] = b"\xFF\xFF"
    assert v6_image.cap_problems(bytes(b), NAME) == [f"target clamp: no clamp row at {v6_image.CLAMP_AT:#x}"]
    whole = bytes(image())
    monkeypatch.setattr(angle, "V6_CLAMP", {})
    assert v6_image.cap_problems(whole, NAME) == ["target clamp: this side has no row for the image"]


class TestCapOnTheMove:
  """What is asked for at most against the row the EPS clamps to, the target held at the limit: the least distance, 0.1 deg. The row comes from
  the trial image's bytes if there is one (EPS_V6_CARLIKE), else from this side."""

  @staticmethod
  def row():
    own, path = angle.V6_CLAMP[angle.V6_BUILD, angle.CAL_ID], os.environ.get("EPS_V6_CARLIKE", "")
    if not os.path.exists(path):
      return own
    with open(path, "rb") as f:
      f.seek(v6_image.CLAMP_AT)
      got = struct.unpack(">601H", f.read(1202))
    assert got == own
    return got

  @staticmethod
  def least(row, accels, offs, ages, speeds):
    """offs: vEgoRaw against the EPS's speed (km/h); ages: the SPEED page's age (s), the car having changed speed by accel (m/s^2) since"""
    out = (999, None)
    for r in speeds:
      v = r / 2
      for a in accels:
        for age in ages:
          page = int(max(v - a * 3.6 * age, 0.) * 2) / 2
          out = min(out, *((row[r] - v6_image.asked(page, v + off), (v, a, age, off)) for off in offs))
    return out

  SLOW, FAST = range(72, 354), range(354, 581)           # 36 km/h: below, the row is the steering's own end

  def test_at_a_steady_speed(self):
    row = self.row()
    assert self.least(row, [0.], [-0.5, 0., 0.5], [0.], self.SLOW)[0] == 5 and self.least(row, [0.], [-0.5, 0., 0.5], [0.], self.FAST)[0] == 3

  def test_while_the_speed_changes(self):
    accels, offs, ages = [-8., -4., -2., 0., 2., 4.], [-1.5, -.5, 0., 1.5], [0., .05, .1]
    got = [self.least(self.row(), accels, offs, ages, x) for x in (self.SLOW, self.FAST)]
    assert got[0][0] >= 4 and got[1][0] >= 2, got


def test_an_image_of_the_layout_before_d19():
  b = image()
  at, size = v6_image.CAL6[0], 72
  b[0x57B00:0x57B00 + size], b[at:at + size] = b[at:at + size], b"\xFF" * size
  assert "another layout" in v6_image.problems(b, NAME)[0]


def test_what_is_no_image():
  assert v6_image.problems(b"\xFF" * 100, NAME) and v6_image.problems(bytes(image()), "K-S0")
