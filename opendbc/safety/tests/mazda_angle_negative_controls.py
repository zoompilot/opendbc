#!/usr/bin/env python3
"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Negative controls for the angle EPS's panda rules (mazda.h MAZDA_PARAM_ANGLE): each mutant below is a
deliberate, plausible bug in the angle path. The safety library is rebuilt from a patched copy of
opendbc/safety in a temp dir and the Mazda safety tests run against it; every mutant must make at
least one test fail. A survivor means the tests are too weak, not that the bug is harmless.

  python -m opendbc.safety.tests.mazda_angle_negative_controls [-j JOBS] [--only NAME ...]

(The repo's mutation.py does the same for every operator in every mode, but needs tree_sitter_c.)
"""
import argparse
import os
import shutil
import subprocess
import sys
import tempfile
import unittest
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
SAFETY = ROOT / "opendbc" / "safety"
TEST_MODULES = (
  "opendbc.safety.tests.test_mazda_angle",
  "opendbc.safety.tests.test_mazda",
  "opendbc.car.mazda.tests.test_mazda_angle_torque_unchanged",
)

M = "modes/mazda.h"
# (name, file, original text, mutated text): the original must occur exactly once
MUTANTS = [
  ("gate_removed", M, "const bool gate_violation = drive && !mazda_angle_drive_ready();",
   "const bool gate_violation = false && drive && !mazda_angle_drive_ready();"),
  ("gate_fb_age_doubled", M, "safety.mazda_angle_fb_ts) <= MAZDA_ANGLE_FB_MAX_AGE)",
   "safety.mazda_angle_fb_ts) <= (2U * MAZDA_ANGLE_FB_MAX_AGE))"),
  ("gate_fb_age_off_by_one", M, "safety.mazda_angle_fb_ts) <= MAZDA_ANGLE_FB_MAX_AGE)", "safety.mazda_angle_fb_ts) < MAZDA_ANGLE_FB_MAX_AGE)"),
  ("gate_counter_ignored", M, "} else if (follows) {", "} else if (follows || true) {"),
  ("gate_counter_no_wrap", M, "(counter == ((safety.mazda_angle_fb_counter + 1U) & 0xFU))", "(counter == (safety.mazda_angle_fb_counter + 1U))"),
  ("gate_ref_latched_ignored", M, "if (!ref_latched || fault) {", "if ((!ref_latched && false) || fault) {"),
  ("gate_fault_ignored", M, "if (!ref_latched || fault) {", "if (!ref_latched || (fault && false)) {"),
  ("gate_flag_bits_swapped", M, "const bool ref_latched = GET_BIT(msg, 42U);", "const bool ref_latched = GET_BIT(msg, 43U);"),
  ("fb_checksum_ignored", M, "  return ((~sum) & 0xFFU) == (uint32_t)msg->data[7];\n}\n\n// The angle EPS's telemetry",
   "  SAFETY_UNUSED(sum);\n  return true;\n}\n\n// The angle EPS's telemetry"),
  ("fb_any_bus", M, "(msg->bus == (unsigned char)MAZDA_MAIN) && (GET_LEN(msg) == 8U) &&", "(GET_LEN(msg) == 8U) &&"),
  ("gate_build_ignored", M, "return fb_fresh && meas_fresh && safety.mazda_angle_build_ok && !safety.mazda_angle_build_bad;",
   "return fb_fresh && meas_fresh;"),
  ("gate_build_not_sticky", M, "return fb_fresh && meas_fresh && safety.mazda_angle_build_ok && !safety.mazda_angle_build_bad;",
   "return fb_fresh && meas_fresh && safety.mazda_angle_build_ok;"),
  ("gate_meas_age_ignored", M, "return fb_fresh && meas_fresh &&", "return fb_fresh && (meas_fresh || true) &&"),
  ("cap_removed", M, "const bool cap_violation = drive && safety_max_limit_check(desired_angle, MAZDA_ANGLE_MAX, -MAZDA_ANGLE_MAX);",
   "const bool cap_violation = false;"),
  ("cap_raised", M, "#define MAZDA_ANGLE_MAX          4700", "#define MAZDA_ANGLE_MAX          4800"),
  ("standby_steers", M, "steer_angle_cmd_checks_vm(desired_angle, drive,", "steer_angle_cmd_checks_vm(desired_angle, true,"),
  ("target_unsigned", M, "const int desired_angle = to_signed(target_raw, 14);", "const int desired_angle = (int)target_raw;"),
  ("target_low_bits_only", M, "const uint32_t target_raw = ((p8 & 0x3U) << 12) |", "const uint32_t target_raw = ((p8 & 0x0U) << 12) |"),
  ("no_reset_to_wheel", M, "      safety.desired_angle_last = safety_clamp_int(safety.angle_meas.values[0], -MAZDA_ANGLE_MAX, MAZDA_ANGLE_MAX);\n    }\n  }",
   "    }\n  }"),
  ("hyg_req", M, "bool valid = (req == MAZDA_ANGLE_REQ_ZERO) && ", "bool valid = "),
  ("hyg_marker", M, "((p8 >> 8) == MAZDA_ANGLE_MARKER) && (((p8 >> 2) & 0xFU) == 0U);", "(((p8 >> 2) & 0xFU) == 0U);"),
  ("hyg_reserved", M, "((p8 >> 8) == MAZDA_ANGLE_MARKER) && (((p8 >> 2) & 0xFU) == 0U);", "((p8 >> 8) == MAZDA_ANGLE_MARKER);"),
  ("hyg_mode3", M, "|| (mode == MAZDA_ANGLE_MODE_DRIVE));", "|| (mode >= MAZDA_ANGLE_MODE_DRIVE));"),
  ("hyg_mode0", M, "valid = valid && ((mode == MAZDA_ANGLE_MODE_STANDBY) ||", "valid = valid && ((mode <= MAZDA_ANGLE_MODE_STANDBY) ||"),
  ("hyg_byte2", M, "valid = valid && (msg->data[2] == 0U) && (p7 == 0U)", "valid = valid && (p7 == 0U)"),
  ("hyg_p7", M, "(msg->data[2] == 0U) && (p7 == 0U) &&", "(msg->data[2] == 0U) &&"),
  ("hyg_byte6_low", M, "(((uint32_t)msg->data[6] & 0x3FU) == 0U)", "(((uint32_t)msg->data[6] & 0x30U) == 0U)"),
  ("hyg_checksum", M, "return valid && (((~sum) & 0xFFU) == (uint32_t)msg->data[7]);",
   "return valid && ((((~sum) & 0xFFU) == (uint32_t)msg->data[7]) || true);"),
  # (dropping p13 or pc from the sum is an equivalent mutant: hygiene already pins both to 0)
  ("hyg_checksum_no_pa_high", M, "+ p8 + (pa >> 6) +", "+ p8 + ((pa >> 6) * 0U) +"),
  ("speed_unscaled", M, "UPDATE_VEHICLE_SPEED((float)GET_BYTES_BE(msg, 2, 2) * 0.01f * KPH_TO_MS);",
   "UPDATE_VEHICLE_SPEED((float)GET_BYTES_BE(msg, 2, 2) * 0.02f * KPH_TO_MS);"),
  ("speed_not_read", M, "UPDATE_VEHICLE_SPEED((float)GET_BYTES_BE(msg, 2, 2) * 0.01f * KPH_TO_MS);", "SAFETY_UNUSED(msg);"),
  ("meas_checksum_ignored", M, "if (msg_matches(msg, MAZDA_STEER, MAZDA_MAIN) && mazda_steer_checksum_valid(msg)) {",
   "if (msg_matches(msg, MAZDA_STEER, MAZDA_MAIN) && (mazda_steer_checksum_valid(msg) || true)) {"),
  ("meas_offset", M, "from_offset(GET_BYTES_BE(msg, 2, 2) >> 1, 16000)", "from_offset(GET_BYTES_BE(msg, 2, 2) >> 1, 16001)"),
  ("meas_not_rx_check", M,
   ("    {.msg = {{MAZDA_STEER,        0, 8, 67U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, " +
    "{ 0 }, { 0 }}},\n  };\n\n  // CRZ_CTRL"),
   "  };\n\n  // CRZ_CTRL"),
  ("row_steer_ratio", M, ".steer_ratio = 18.1f,", ".steer_ratio = 18.0f,"),
  ("row_wheelbase", M, ".wheelbase = 2.698f,", ".wheelbase = 2.7f,"),
  ("row_slip_factor", M, ".slip_factor = -0.0006216761363459784f,", ".slip_factor = -0.0005f,"),
  ("row_frequency", M, "    .frequency = 100U,\n  };\n  const AngleSteeringParams", "    .frequency = 50U,\n  };\n  const AngleSteeringParams"),
  ("torque_cfg_accepts_marker", M, "if ((p8 & 0x7FFU) != 0U) {", "if ((p8 & 0x0FFU) != 0U) {"),
  ("torque_cfg_no_marker_rule", M, "if ((p8 & 0x7FFU) != 0U) {", "if (((p8 & 0x7FFU) != 0U) && false) {"),
  ("angle_cfg_reads_torque_checks", M, "if (!safety_setup.mazda_angle && msg_matches(msg, MAZDA_LKAS, MAZDA_MAIN)) {\n    int desired_torque",
   "if (msg_matches(msg, MAZDA_LKAS, MAZDA_MAIN)) {\n    int desired_torque"),
  ("torque_cfg_runs_angle_rules", M, "if (safety_setup.mazda_angle && msg_matches(msg, MAZDA_LKAS, MAZDA_MAIN)) {\n    // only M1",
   "if (msg_matches(msg, MAZDA_LKAS, MAZDA_MAIN)) {\n    // only M1"),
  ("angle_inputs_in_torque_cfg", M, "static void mazda_rx_hook(const CANPacket_t *msg) {\n  if (safety_setup.mazda_angle) {",
   "static void mazda_rx_hook(const CANPacket_t *msg) {\n  if (true) {"),
  ("param_bit", M, "#define MAZDA_PARAM_ANGLE 8U", "#define MAZDA_PARAM_ANGLE 4U"),
  ("unchecked_hook_never_called", "safety.h", "if (!whitelisted && (safety_setup.current_hooks->rx_unchecked != NULL)) {",
   "if (false && (safety_setup.current_hooks->rx_unchecked != NULL)) {"),
]


LDFLAGS = ['-fsanitize=undefined', '-fno-sanitize-recover=undefined']


def _cflags():
  from opendbc.safety.tests.libsafety import libsafety_py
  return ['-Wall', '-Wextra', '-Werror', '-nostdlib', '-fno-builtin', '-std=gnu11', '-Wfatal-errors', '-Wno-pointer-to-int-cast',
          '-g', '-O0', *libsafety_py.single_precision_flags(), '-DALLOW_DEBUG', *LDFLAGS]


def build(tmp: Path, mutant) -> Path:
  dst = tmp / "opendbc" / "safety"
  shutil.copytree(SAFETY, dst, ignore=shutil.ignore_patterns("*.os", "*.so", "__pycache__"))
  if mutant is not None:
    _, rel, old, new = mutant
    p = dst / rel
    src = p.read_text()
    assert src.count(old) == 1, f"{mutant[0]}: original text found {src.count(old)} times"
    p.write_text(src.replace(old, new))
  obj, lib = tmp / "safety.os", tmp / "libsafety.so"
  subprocess.check_call(["cc", "-fPIC", *_cflags(), "-I", str(tmp), "-c", str(dst / "tests" / "libsafety" / "safety.c"), "-o", str(obj)],
                        stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)
  subprocess.check_call(["cc", "-shared", str(obj), "-o", str(lib), *LDFLAGS], stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)
  return lib


def child(name):
  """Build the mutant (or the original for name 'none'), run the tests, exit 0 if they all pass."""
  mutant = None if name == "none" else next(m for m in MUTANTS if m[0] == name)
  with tempfile.TemporaryDirectory() as tmp:
    try:
      lib = build(Path(tmp), mutant)
    except subprocess.CalledProcessError:
      print("BUILD FAILED")
      return 3
    from opendbc.safety.tests.libsafety import libsafety_py
    libsafety_py.load(lib)
    suite = unittest.defaultTestLoader.loadTestsFromNames(TEST_MODULES)
    result = unittest.TextTestRunner(stream=open(os.devnull, "w"), failfast=True).run(suite)
    if result.wasSuccessful():
      return 0
    failed = (result.failures + result.errors)[0][0]
    print(failed.id())
    return 1


def main():
  if len(sys.argv) == 3 and sys.argv[1] == "--child":
    sys.exit(child(sys.argv[2]))

  parser = argparse.ArgumentParser()
  parser.add_argument("-j", type=int, default=os.cpu_count() or 1)
  parser.add_argument("--only", nargs="+")
  args = parser.parse_args()
  names = args.only or [m[0] for m in MUTANTS]
  env = dict(os.environ, PYTHONPATH=str(ROOT))

  def run(name):
    r = subprocess.run([sys.executable, "-m", "opendbc.safety.tests.mazda_angle_negative_controls", "--child", name],
                       capture_output=True, text=True, env=env, cwd=ROOT)
    return name, r.returncode, r.stdout.strip().splitlines()[-1] if r.stdout.strip() else r.stderr.strip()[-300:]

  _, code, out = run("none")
  if code != 0:
    print(f"baseline failed: {out}")
    return 2
  print("baseline: all tests pass on the unmutated sources")

  survivors = 0
  with ThreadPoolExecutor(args.j) as pool:
    for name, code, out in pool.map(run, names):
      verdict = {0: "SURVIVED", 1: "killed", 3: "build failed"}.get(code, f"error {code}")
      survivors += code != 1
      print(f"{name:32s} {verdict:12s} {out if code == 1 else ''}")
  print(f"{len(names) - survivors}/{len(names)} killed")
  return 1 if survivors else 0


if __name__ == "__main__":
  sys.exit(main())
