"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Which V6 image is meant (2026-12-22). openpilot knows an EPS by build and CAL_ID, and CAL_ID is a checksum of the calibration alone: the same
calibration under other code, or with another ROM torque table, looks the same. So one image stands behind each listed CAL_ID, by its sha256,
and nothing that was confirmed for an older version, or for a placeholder, counts for it. EPS_V6_FREEZE=1 is the freeze's run.
"""
import hashlib
import json
import os
import struct
import subprocess
import sys
import textwrap

import pytest

from opendbc.car.mazda import angle, angle_v6, unasked_torque
from opendbc.car.mazda.tests import test_mazda_angle as helpers, v6_image
from opendbc.car.mazda.tests.conftest import FREEZE
from opendbc.car.mazda.values import V6_EPS_FW

OTHERS = {angle.CAL_ID_R9G, angle.CAL_ID_R9C, angle.CAL_ID_UNFROZEN}


def test_a_placeholder_or_one_named_image():
  """Never something in between: a real CAL_ID without its image, or a sha beside the placeholder. At the freeze only the second counts."""
  if angle.CAL_ID_V6_PLACEHOLDER in angle.CAL_IDS_V6:
    assert not FREEZE, "the placeholder 0x6222 is still listed: a V6 image nobody released would be steered"
    assert angle.CAL_IDS_V6 == (angle.CAL_ID_V6_PLACEHOLDER,) and angle.V6_IMAGE_SHA256 == {}
  else:
    assert set(angle.V6_IMAGE_SHA256) == set(angle.CAL_IDS_V6) and len(set(angle.V6_IMAGE_SHA256.values())) == len(angle.CAL_IDS_V6)
    assert all(len(s) == 64 and int(s, 16) and s == s.lower() for s in angle.V6_IMAGE_SHA256.values())
  assert angle.CAL_ID_V6_PLACEHOLDER == 0x6222 and not OTHERS & set(angle.CAL_IDS_V6)


def test_the_curve_of_the_epss_own_fall_is_there():
  """What HOLD THE WHEEL / Steering fault compares with after V6's own end (unasked_torque.V6_END_FALL). From the designer."""
  if unasked_torque.V6_END_FALL is None:
    why = "curve missing: V6's healthy fall after its own end, without a hand, with one, and with CANCEL"
    assert not FREEZE and angle.CAL_ID_V6_PLACEHOLDER in angle.CAL_IDS_V6, why
    pytest.xfail(why)
  assert set(unasked_torque.V6_END_FALL) == {"no hand", "hand", "cancel"}
  for curve in unasked_torque.V6_END_FALL.values():
    t, u = zip(*curve, strict=True)
    assert t[0] == 0. and t[-1] <= 2.5 and list(t) == sorted(set(t)) and list(u) == sorted(u, reverse=True) and u[-1] <= unasked_torque.UNASKED_TORQUE_ON


def test_the_curve_is_the_final_images():
  if unasked_torque.V6_END_FALL_PROVISIONAL:
    why = "curve provisional: V6's fall after its own end is k20's, not the final image's"
    assert not FREEZE and angle.CAL_ID_V6_PLACEHOLDER in angle.CAL_IDS_V6, why
    pytest.xfail(why)


def image(cal_id, code=b"", item_i=0) -> bytes:
  b = bytearray(b"\xFF" * v6_image.SIZE)
  struct.pack_into(">i", b, v6_image.CAL_ID_AT, cal_id)
  b[v6_image.CAL53_AT:v6_image.CAL53_AT + 6] = v6_image.CAL53_MAGIC + bytes([0, 0xBE | item_i])
  b[0x4C000:0x4C000 + len(code)] = code
  return bytes(b)


@pytest.fixture
def released(monkeypatch):
  """As after the freeze: 0x1234 stands for one image."""
  img = image(0x1234)
  monkeypatch.setattr(angle, "CAL_IDS_V6", (0x1234,))
  monkeypatch.setattr(angle, "V6_IMAGE_SHA256", {0x1234: hashlib.sha256(img).hexdigest()})
  return img


def test_the_image_itself_passes(released):
  assert v6_image.identity_problems(released) == []


def test_a_real_image_is_known_once_its_number_is_listed(monkeypatch):
  """The newest trial image (EPS_V6_CARLIKE) by what it sends, its build and CAL_ID: refused as shipped, V6 with its own limits once listed."""
  path = os.environ.get("EPS_V6_CARLIKE", "")
  if not os.path.exists(path):
    pytest.skip("EPS_V6_CARLIKE does not name a trial image")
  with open(path, "rb") as f:
    img = f.read()
  assert "KSD5{0}3210X{0}{1}{0}00".format(chr(img[0x37ED7]), chr(img[0x37F17])).encode() in V6_EPS_FW
  cal_id = struct.unpack_from(">i", img, v6_image.CAL_ID_AT)[0]
  real, ident = helpers.slow, [angle.V6_BUILD, *cal_id.to_bytes(2, "big")]
  monkeypatch.setattr(helpers, "slow", lambda *a, **kw: real(*a, **(kw if len(a) > 1 or "payload" in kw else {**kw, "payload": ident})))     # its IDENT page
  if cal_id not in angle.CAL_IDS_V6:
    fb = helpers._ready_fb(build=angle.V6_BUILD)
    assert fb.cal_bad and not fb.ready and fb.cause == angle.Cause.CAL_UNKNOWN
  pair, name = (angle.V6_BUILD, cal_id), angle.V6_IMAGES[0]
  monkeypatch.setattr(angle, "CAL_IDS_V6", (cal_id,))
  monkeypatch.setitem(angle.FIRMWARES, pair, f"v6_{name}")
  monkeypatch.setitem(angle.V6_CLAMP, pair, angle.CLAMP_ROWS[name])
  fb = helpers._ready_fb(build=angle.V6_BUILD)
  assert fb.ready and fb.firmware == pair and angle_v6.image_of(fb.firmware) == name and v6_image.problems(img, name) == []


@pytest.mark.parametrize("img,why", [
  (image(0x1234, code=b"other code"), "is not the one meant by CAL_ID 0x1234"),         # the same calibration, so the same CAL_ID
  (image(0x1235), "is not listed"),
  (image(0x6222), "is the placeholder's"),
  (image(0x1234, item_i=1), "asks for item I"),
])
def test_any_other_is_found(released, img, why):
  assert any(why in p for p in v6_image.identity_problems(img))


def test_the_builders_register_knows_no_other_image_of_the_pair():
  path = os.environ.get("EPS_V6_REGISTER", "")
  if not os.path.exists(path):
    pytest.skip("EPS_V6_REGISTER does not name the builder's v6_image_register.jsonl")
  assert v6_image.register_problems(path) == []


@pytest.mark.parametrize("more,good", [([], True), ([("other", "MUTANT")], True), ([("other", "TEST")], False), ([("other", "CAR")], False), (None, False)])
def test_a_second_image_of_the_pair_is_found(tmp_path, released, more, good):
  ours = [(angle.V6_IMAGE_SHA256[0x1234], "CAR")]
  rows = [("cc" * 32, "TEST", 0x4321)] + [(s if s != "other" else "dd" * 32, k, 0x1234) for s, k in ([] if more is None else ours + more)]
  (tmp_path / "r.jsonl").write_text("".join(json.dumps({"build": angle.V6_BUILD, "cal_id": c, "image_sha256": s, "kind": k}) + "\n" for s, k, c in rows))
  assert (v6_image.register_problems(str(tmp_path / "r.jsonl")) == []) is good


@pytest.mark.parametrize("freeze", ["0", "1"])
def test_at_the_freeze_a_skip_is_a_failure(tmp_path, freeze):
  """The freeze's rule itself, in a run of its own: a skip in the test, by a mark, and of a whole file; and another build's tests stay skipped."""
  (tmp_path / "conftest.py").write_text("from opendbc.car.mazda.tests.conftest import pytest_runtest_makereport, pytest_make_collect_report  # noqa: F401\n")
  (tmp_path / "test_v6_a.py").write_text(textwrap.dedent("""
    import pytest
    def test_in_it(): pytest.skip("no image")
    @pytest.mark.skipif(True, reason="no image")
    def test_by_mark(): pass
    def test_runs(): pass"""))
  (tmp_path / "test_v6_b.py").write_text('import pytest\npytest.skip("no image", allow_module_level=True)\n')
  (tmp_path / "test_other.py").write_text('import pytest\ndef test_x(): pytest.skip("not for this car")\n')
  cmd = [sys.executable, "-m", "pytest", "-q", "-p", "no:cacheprovider", "-p", "no:randomly", "--continue-on-collection-errors"]
  env = {**os.environ, "EPS_V6_FREEZE": freeze, "PYTHONPATH": os.pathsep.join(sys.path)}
  p = subprocess.run([*cmd, "--rootdir", str(tmp_path), str(tmp_path)], capture_output=True, text=True, env=env)
  last = p.stdout.strip().split("\n")[-1]
  if freeze == "1":
    assert p.returncode != 0 and "1 failed" in last and "2 errors" in last and "1 passed" in last and "1 skipped" in last, p.stdout
  else:
    assert p.returncode == 0 and "4 skipped" in last and "1 passed" in last, p.stdout
