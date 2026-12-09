#!/usr/bin/env python3
"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Negative controls for the angle EPS's panda rules (mazda.h MAZDA_PARAM_ANGLE, telemetry layout 4, spec revision 2.5.1): each
mutant below is a deliberate, plausible bug in the angle path, built from a temp copy (the worktree is
never edited). The safety library is rebuilt from a patched copy of
opendbc/safety in a temp dir and the Mazda safety tests run against it; every mutant must make at
least one test fail. A survivor means the tests are too weak, not that the bug is harmless.

  python -m opendbc.safety.tests.mazda_angle_negative_controls [-j JOBS] [--only NAME ...] [--all]

--all runs every test against each mutant (no failfast) and lists every test that fails.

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
PAIR = "known = known || ((MAZDA_ANGLE_FIRMWARES[i].build == build) && (MAZDA_ANGLE_FIRMWARES[i].cal_id == cal_id));"
PAIR_R5 = "    {0x0AU, MAZDA_ANGLE_CAL_ID_R5},   // revision 2.5.3\n"
PAIR_R8N = "    {0x0CU, MAZDA_ANGLE_CAL_ID_R8N},  // revision 2.6.x\n"
PAIR_R8Q = "    {0x0CU, MAZDA_ANGLE_CAL_ID_R8Q},  // revision 2.6.4\n"
WHEEL_SPEEDS_RX = ("    {.msg = {{MAZDA_WHEEL_SPEEDS, 0, 8, 50U, .ignore_checksum = true, .ignore_counter = true, " +
                   ".ignore_quality_flag = true}, { 0 }, { 0 }}},\n")
# (name, file, original text, mutated text): the original must occur exactly once
MUTANTS = [
  ("gate_removed", M, "const bool gate_violation = drive && !mazda_angle_drive_ready();",
   "const bool gate_violation = false && drive && !mazda_angle_drive_ready();"),
  ("gate_fb_age_doubled", M, "safety.mazda_angle_fb_ts) <= MAZDA_ANGLE_FB_MAX_AGE)",
   "safety.mazda_angle_fb_ts) <= (2U * MAZDA_ANGLE_FB_MAX_AGE))"),
  ("gate_fb_age_off_by_one", M, "safety.mazda_angle_fb_ts) <= MAZDA_ANGLE_FB_MAX_AGE)", "safety.mazda_angle_fb_ts) < MAZDA_ANGLE_FB_MAX_AGE)"),
  # telemetry: counters, ARMED, freshness (the receiver contract, revision 2.2)
  ("ctr_next_layout1", M, "(counter == ((safety.mazda_angle_fb_counter % 15U) + 1U))",
   "(counter == ((safety.mazda_angle_fb_counter + 1U) & 0xFU))"),
  ("ctr_next_no_wrap", M, "(counter == ((safety.mazda_angle_fb_counter % 15U) + 1U))", "(counter == (safety.mazda_angle_fb_counter + 1U))"),
  ("ctr_seen_ignored", M, "} else if (safety.mazda_angle_fb_counter_seen && (counter ==", "} else if ((counter =="),
  # (a restart's streak of 1 vs 2, or kept, is now equivalent: a counter-0 frame drops the window by itself and the
  # counter-1 frame after it is fresh in all three; restart_keeps_window below is the restart rule that matters)
  ("restart_keeps_window", M, "if ((counter == MAZDA_ANGLE_CTR_RESTART) || !armed || !ref_latched || fault) {",
   "if (!armed || !ref_latched || fault) {"),
  ("restart_is_a_jump", M, "if (counter == MAZDA_ANGLE_CTR_RESTART) {", "if (counter == 16U) {"),
  ("jump_keeps_streak", M, "        safety.mazda_angle_fb_streak = 0U;",
   "        safety.mazda_angle_fb_streak = (uint8_t)(safety.mazda_angle_fb_streak + 0U);"),
  # one missed 0x6B2 keeps an established sequence; a second straight after it, or one before two continuous, does not
  ("skip_rule_removed", M, "!safety.mazda_angle_fb_skipped && (safety.mazda_angle_fb_streak >= MAZDA_ANGLE_FB_STREAK) &&\n",
   "false && (safety.mazda_angle_fb_streak >= MAZDA_ANGLE_FB_STREAK) &&\n"),
  ("skip_after_skip", M, "!safety.mazda_angle_fb_skipped && (safety.mazda_angle_fb_streak >= MAZDA_ANGLE_FB_STREAK) &&\n",
   "true && (safety.mazda_angle_fb_streak >= MAZDA_ANGLE_FB_STREAK) &&\n"),
  ("skip_before_established", M, "!safety.mazda_angle_fb_skipped && (safety.mazda_angle_fb_streak >= MAZDA_ANGLE_FB_STREAK) &&\n",
   "!safety.mazda_angle_fb_skipped && (safety.mazda_angle_fb_streak >= 1U) &&\n"),
  ("skip_reopens_window", M, "mazda_angle_fb_window_open() &&\n", "safety.mazda_angle_fb_ok &&\n"),
  ("skip_after_disarm", M, "mazda_angle_fb_window_open() &&\n",
   "(safety_get_ts_elapsed(safety_ts, safety.mazda_angle_fb_ts) <= MAZDA_ANGLE_FB_MAX_AGE) &&\n"),
  ("streak_one", M, "#define MAZDA_ANGLE_FB_STREAK    2U", "#define MAZDA_ANGLE_FB_STREAK    1U"),
  # revision 2.5: every reason-12 0x6B2 has counter 0 and ARMED 0, anything else is sticky
  ("gap_rule_removed", M, "|| armed)) {\n        safety.mazda_angle_build_bad = true;", "|| armed)) {\n        safety.mazda_angle_build_bad = false;"),
  ("gap_armed_ignored", M, "((counter != MAZDA_ANGLE_CTR_RESTART) || armed)", "((counter != MAZDA_ANGLE_CTR_RESTART) || false)"),
  ("gap_ctr_ignored", M, "((counter != MAZDA_ANGLE_CTR_RESTART) || armed)", "(false || armed)"),
  ("gap_reason_13", M, "#define MAZDA_ANGLE_REASON_CALL_GAP 12U", "#define MAZDA_ANGLE_REASON_CALL_GAP 13U"),
  # revision 2.5.1, receiver rule R3: any reason-10 0x6B2 is sticky, whatever FAULT says
  ("cal_invalid_rule_removed", M, "if (reason == MAZDA_ANGLE_REASON_CAL_INVALID) {", "if (reason == 16U) {"),
  ("cal_invalid_reason_11", M, "#define MAZDA_ANGLE_REASON_CAL_INVALID 10U", "#define MAZDA_ANGLE_REASON_CAL_INVALID 11U"),
  ("cal_invalid_needs_fault", M, "if (reason == MAZDA_ANGLE_REASON_CAL_INVALID) {", "if ((reason == MAZDA_ANGLE_REASON_CAL_INVALID) && fault) {"),
  ("cal_invalid_not_sticky", M, "MAZDA_ANGLE_REASON_CAL_INVALID) {\n        safety.mazda_angle_build_bad = true;",
   "MAZDA_ANGLE_REASON_CAL_INVALID) {\n        safety.mazda_angle_fb_ok = false;"),
  ("streak_three", M, "#define MAZDA_ANGLE_FB_STREAK    2U", "#define MAZDA_ANGLE_FB_STREAK    3U"),
  ("armed_ignored", M, "|| !armed || !ref_latched || fault) {", "|| (!armed && false) || !ref_latched || fault) {"),
  ("armed_wrong_bit", M, "const bool armed = GET_BIT(msg, 41U);", "const bool armed = GET_BIT(msg, 43U);"),
  ("gate_ref_latched_ignored", M, "|| !armed || !ref_latched || fault) {", "|| !armed || (!ref_latched && false) || fault) {"),
  ("gate_fault_ignored", M, "|| !armed || !ref_latched || fault) {", "|| !armed || !ref_latched || (fault && false)) {"),
  # an unarmed frame out of sequence must still end the permission at once (the closing frame)
  ("unarmed_frame_keeps_ok_out_of_sequence", M,
   "if ((counter == MAZDA_ANGLE_CTR_RESTART) || !armed || !ref_latched || fault) {",
   "if ((counter == MAZDA_ANGLE_CTR_RESTART) || ((!armed || !ref_latched || fault) && (safety.mazda_angle_fb_streak >= 1U))) {"),
  # F9: an out-of-sequence frame neither renews nor revokes; fresh only far enough into a sequence
  ("fresh_out_of_sequence", M, "} else if (safety.mazda_angle_fb_streak >= MAZDA_ANGLE_FB_STREAK) {\n        safety.mazda_angle_fb_ok = true;",
   "} else if (true) {\n        safety.mazda_angle_fb_ok = true;"),
  ("jump_drops_window", M, "        safety.mazda_angle_fb_ts = safety_ts;\n      } else {\n      }",
   "        safety.mazda_angle_fb_ts = safety_ts;\n      } else {\n        safety.mazda_angle_fb_ok = false;\n      }"),
  ("gate_fb_age_layout1", M, "#define MAZDA_ANGLE_FB_MAX_AGE   36000U", "#define MAZDA_ANGLE_FB_MAX_AGE   50000U"),
  # telemetry layout 2: 0x6B3
  ("layout_ignored", M, "bool status_ok = (layout == MAZDA_ANGLE_LAYOUT) && (page <= MAZDA_ANGLE_PAGE_LAST);",
   "bool status_ok = ((layout == MAZDA_ANGLE_LAYOUT) || true) && (page <= MAZDA_ANGLE_PAGE_LAST);"),
  ("layout_only_on_ident", M, "bool status_ok = (layout == MAZDA_ANGLE_LAYOUT) && (page <= MAZDA_ANGLE_PAGE_LAST);",
   "bool status_ok = ((layout == MAZDA_ANGLE_LAYOUT) || !ident) && (page <= MAZDA_ANGLE_PAGE_LAST);"),
  ("layout_value_3", M, "#define MAZDA_ANGLE_LAYOUT       0x4U", "#define MAZDA_ANGLE_LAYOUT       0x3U"),
  ("page_last_4", M, "#define MAZDA_ANGLE_PAGE_LAST    5U", "#define MAZDA_ANGLE_PAGE_LAST    4U"),
  ("page_last_6", M, "#define MAZDA_ANGLE_PAGE_LAST    5U", "#define MAZDA_ANGLE_PAGE_LAST    6U"),
  ("page_range_ignored", M, "(page <= MAZDA_ANGLE_PAGE_LAST);", "((page <= MAZDA_ANGLE_PAGE_LAST) || true);"),
  # the IDENT page's (BUILD, CAL_ID) pair (2026-12-08: r5 on 0x0A, r8n on 0x0C, checked together)
  ("build_ignored_on_ident", M, PAIR,
   "known = known || (((MAZDA_ANGLE_FIRMWARES[i].build == build) || true) && (MAZDA_ANGLE_FIRMWARES[i].cal_id == cal_id));"),
  ("cal_ignored", M, PAIR,
   "known = known || ((MAZDA_ANGLE_FIRMWARES[i].build == build) && ((MAZDA_ANGLE_FIRMWARES[i].cal_id == cal_id) || true));"),
  ("pair_checked_apart", M, PAIR,
   "known = known || ((MAZDA_ANGLE_FIRMWARES[i].build == build) && ((MAZDA_ANGLE_FIRMWARES[0].cal_id == cal_id) || " +
   "(MAZDA_ANGLE_FIRMWARES[1].cal_id == cal_id)));"),
  ("firmware_ignored", M, "status_ok = status_ok && mazda_angle_firmware_known(msg->data[4], cal_id);",
   "status_ok = status_ok && (mazda_angle_firmware_known(msg->data[4], cal_id) || true);"),
  ("build_value_rev24", M, PAIR_R5, PAIR_R5.replace("0x0AU", "0x09U")),
  ("build_0b_with_r5", M, PAIR_R5, PAIR_R5.replace("0x0AU", "0x0BU")),
  ("r8n_on_build_0a", M, PAIR_R8N, PAIR_R8N.replace("0x0CU", "0x0AU")),
  ("r5_on_build_0c", M, PAIR_R5, PAIR_R5.replace("0x0AU", "0x0CU")),
  ("build_list_extra", M, PAIR_R8N, PAIR_R8N + "    {0x0DU, MAZDA_ANGLE_CAL_ID_R8N},\n"),
  ("build_0b_added", M, PAIR_R8N, PAIR_R8N + "    {0x0BU, MAZDA_ANGLE_CAL_ID_R5},\n"),
  ("pair_list_first_only", M, "for (unsigned int i = 0U; i < (sizeof(MAZDA_ANGLE_FIRMWARES) / sizeof(MAZDA_ANGLE_FIRMWARES[0])); i++) {",
   "for (unsigned int i = 0U; i < 1U; i++) {"),
  ("build_known_low_nibble", M, PAIR,
   "known = known || (((MAZDA_ANGLE_FIRMWARES[i].build & 0x0FU) == (build & 0x0FU)) && (MAZDA_ANGLE_FIRMWARES[i].cal_id == cal_id));"),
  ("cal_any_listed_byte", M, PAIR,
   "known = known || ((MAZDA_ANGLE_FIRMWARES[i].build == build) && ((MAZDA_ANGLE_FIRMWARES[i].cal_id & 0xFFU) == (cal_id & 0xFFU)));"),
  ("cal_low_byte_read", M, "const uint16_t cal_id = (uint16_t)GET_BYTES_BE(msg, 5, 2);",
   "const uint16_t cal_id = (uint16_t)GET_BYTES_BE(msg, 4, 2);"),
  ("cal_list_extra", M, PAIR_R8N, PAIR_R8N + "    {0x0AU, 0x150DU},\n"),
  ("cal_r8n_is_r8k", M, "#define MAZDA_ANGLE_CAL_ID_R8N  0x7D80U", "#define MAZDA_ANGLE_CAL_ID_R8N  0xA07BU"),
  ("cal_list_r8k_back", M, PAIR_R8N, PAIR_R8N + "    {0x0CU, 0xA07BU},\n"),
  ("cal_list_fd_r5_back", M, PAIR_R8N, PAIR_R8N + "    {0x0AU, 0x5F86U},\n"),
  ("cal_list_fb0_back", M, PAIR_R8N, PAIR_R8N + "    {0x0AU, 0x5636U},\n"),
  ("cal_list_r8g_added", M, PAIR_R8N, PAIR_R8N + "    {0x0CU, 0xFC18U},\n"),
  ("r8n_dropped", M, PAIR_R8N, ""),
  # 2026-12-09: r8q (0xDAA2) the chosen tuning, r8p (0x7ED5) built and not chosen
  ("r8q_dropped", M, PAIR_R8Q, ""),
  ("r8q_on_build_0a", M, PAIR_R8Q, PAIR_R8Q.replace("0x0CU", "0x0AU")),
  ("cal_r8q_is_r8p", M, "#define MAZDA_ANGLE_CAL_ID_R8Q  0xDAA2U", "#define MAZDA_ANGLE_CAL_ID_R8Q  0x7ED5U"),
  ("cal_list_r8p_added", M, PAIR_R8Q, PAIR_R8Q + "    {0x0CU, 0x7ED5U},\n"),
  ("r5_dropped", M, PAIR_R5, ""),
  ("build_checked_on_every_page", M, "status_ok = status_ok && (counter != MAZDA_ANGLE_CTR_RESTART);",
   "status_ok = status_ok && (counter != MAZDA_ANGLE_CTR_RESTART) && mazda_angle_firmware_known(msg->data[4], " +
   "(uint16_t)GET_BYTES_BE(msg, 5, 2));"),
  ("run_may_start_on_any_page", M, "status_ok = status_ok && (counter != MAZDA_ANGLE_CTR_RESTART);",
   "status_ok = status_ok && ((counter != MAZDA_ANGLE_CTR_RESTART) || true);"),
  ("build_ok_from_any_page", M, "} else if (ident) {\n        safety.mazda_angle_build_ok = true;",
   "} else if (true) {\n        safety.mazda_angle_build_ok = true;"),
  ("gate_flag_bits_swapped", M, "const bool ref_latched = GET_BIT(msg, 42U);", "const bool ref_latched = GET_BIT(msg, 43U);"),
  ("fb_checksum_ignored", M, "  return ((~sum) & 0xFFU) == (uint32_t)msg->data[7];\n}\n\nstatic bool mazda_openpilot_controlling(void);",
   "  SAFETY_UNUSED(sum);\n  return true;\n}\n\nstatic bool mazda_openpilot_controlling(void);"),
  ("fb_any_bus", M, "(msg->bus == (unsigned char)MAZDA_MAIN) && (GET_LEN(msg) == 8U) &&", "(GET_LEN(msg) == 8U) &&"),
  ("gate_build_ignored", M, "return fb_fresh && meas_fresh && speed_fresh && safety.mazda_angle_build_ok && !safety.mazda_angle_build_bad;",
   "return fb_fresh && meas_fresh && speed_fresh;"),
  ("gate_build_not_sticky", M, "return fb_fresh && meas_fresh && speed_fresh && safety.mazda_angle_build_ok && !safety.mazda_angle_build_bad;",
   "return fb_fresh && meas_fresh && speed_fresh && safety.mazda_angle_build_ok;"),
  # review F5: the release window after openpilot stops steering
  ("release_unbounded", M, "(safety_get_ts_elapsed(safety_ts, safety.mazda_angle_release_ts) <= MAZDA_ANGLE_RELEASE_MAX)",
   "true"),
  ("release_200ms", M, "#define MAZDA_ANGLE_RELEASE_MAX 100000U", "#define MAZDA_ANGLE_RELEASE_MAX 200000U"),
  ("release_ignores_camera", M, "    safety.mazda_angle_release_open = false;\n", ""),
  # (dropping "!drive" from the release condition is equivalent: DRIVE without controls is already a
  # controls_violation in steer_angle_cmd_checks_vm. angle_release is only set for 0x243, so the release exception
  # carries no 0x243 match of its own; the next mutant lets the window pass 0x440 too)
  # P4: the wheel speeds as the angle configs' second speed source
  ("wheel_speed_check_removed", M, "      speed_mismatch_check(speed_2);\n", "      (void)speed_2;\n"),
  ("wheel_speed_one_wheel", M, "GET_BYTES_BE(msg, 0, 2) + GET_BYTES_BE(msg, 2, 2) + GET_BYTES_BE(msg, 4, 2) + GET_BYTES_BE(msg, 6, 2)",
   "(4U * GET_BYTES_BE(msg, 0, 2))"),
  ("wheel_speed_offset_lost", M, "(((float)wheels * 0.0025f) - 100.0f)", "((float)wheels * 0.0025f)"),
  ("wheel_speed_rx_check_dropped", M,
   WHEEL_SPEEDS_RX + "  };\n\n  // CRZ_CTRL",
   "  };\n\n  // CRZ_CTRL"),
  # P8: the window may only pass what the generic inactive-angle rule passes
  ("release_skips_inactive_rule", M, "if (!frame_valid || rate_violation || vm_violation ||",
   "if (!frame_valid || rate_violation || (vm_violation && !angle_release) ||"),
  ("release_passes_0x440", M, "      !angle_release) {",
   "      !(angle_release || (safety.mazda_angle_release_open && msg_matches(msg, MAZDA_LKAS_HUD, MAZDA_MAIN)))) {"),
  ("release_without_steering", M, "      angle_release = !drive && safety.mazda_angle_release_open &&",
   "      angle_release = !drive &&"),
  ("release_always_open", M, "    if (mazda_openpilot_controlling()) {\n      safety.mazda_angle_release_ts = safety_ts;",
   "    if (true) {\n      safety.mazda_angle_release_ts = safety_ts;"),
  # spec22 ERRATA E4: 0x202 is the EPS's speed too
  ("speed_age_missing", M, "return fb_fresh && meas_fresh && speed_fresh &&", "return fb_fresh && meas_fresh && (speed_fresh || true) &&"),
  ("speed_age_doubled", M, "#define MAZDA_ANGLE_SPEED_MAX_AGE 50000U", "#define MAZDA_ANGLE_SPEED_MAX_AGE 100000U"),
  ("speed_ts_never_set", M, "      safety.mazda_angle_speed_ts = safety_ts;\n", ""),
  ("gate_meas_age_ignored", M, "return fb_fresh && meas_fresh && speed_fresh &&", "return fb_fresh && (meas_fresh || true) && speed_fresh &&"),
  ("cap_removed", M, "const bool cap_violation = drive && safety_max_limit_check(desired_angle, MAZDA_ANGLE_MAX, -MAZDA_ANGLE_MAX);",
   "const bool cap_violation = false;"),
  # revision 2.2 (review F10): 250 deg/s in panda, DRIVE only
  ("rate_cap_removed", M, "const bool rate_violation = drive && safety_max_limit_check(", "const bool rate_violation = false && safety_max_limit_check("),
  ("rate_cap_26", M, "#define MAZDA_ANGLE_RATE_MAX     25", "#define MAZDA_ANGLE_RATE_MAX     26"),
  ("rate_cap_on_standby", M, "const bool rate_violation = drive && safety_max_limit_check(", "const bool rate_violation = safety_max_limit_check("),
  # revision 2.2 (review F8): no 0x243 counter repeats the last one on the bus
  ("counter_check_removed", M, "const bool ctr_violation = safety.mazda_angle_tx_ctr_seen && (ctr == safety.mazda_angle_tx_ctr);",
   "const bool ctr_violation = false && (ctr == safety.mazda_angle_tx_ctr);"),
  ("counter_never_recorded", M, "if (safety_setup.mazda_angle && msg_matches(msg, MAZDA_LKAS, MAZDA_MAIN) && tx) {",
   "if (safety_setup.mazda_angle && msg_matches(msg, MAZDA_LKAS, MAZDA_MAIN) && tx && false) {"),
  ("counter_recorded_when_refused", M, "if (safety_setup.mazda_angle && msg_matches(msg, MAZDA_LKAS, MAZDA_MAIN) && tx) {",
   "if (safety_setup.mazda_angle && msg_matches(msg, MAZDA_LKAS, MAZDA_MAIN)) {"),
  ("counter_ignores_camera", M, "msg_matches(msg, MAZDA_LKAS, MAZDA_CAM) && !mazda_openpilot_controlling()) {",
   "msg_matches(msg, MAZDA_LKAS, MAZDA_CAM) && false) {"),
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
    "{ 0 }, { 0 }}},\n" + WHEEL_SPEEDS_RX + "  };\n\n  // CRZ_CTRL"),
   WHEEL_SPEEDS_RX + "  };\n\n  // CRZ_CTRL"),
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
  # the torque path's own ceiling, which the torque-unchanged sweep must see (2a47e33b28: 1650 -> 1320)
  ("torque_ceiling_1650", M, ".max_torque = MAZDA_EPS_PLATEAU,", ".max_torque = 1650,"),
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


def child(name, all_failures=False):
  """Build the mutant (or the original for name 'none'), run the tests, exit 0 if they all pass."""
  mutant = None if name == "none" else next(m for m in MUTANTS if m[0] == name)
  with tempfile.TemporaryDirectory() as tmp:
    try:
      lib = build(Path(tmp), mutant)
    except subprocess.CalledProcessError:
      print("BUILD FAILED")
      return 3
    except AssertionError as e:
      print(f"STALE PATTERN: {e}")
      return 4
    from opendbc.safety.tests.libsafety import libsafety_py
    libsafety_py.load(lib)
    suite = unittest.defaultTestLoader.loadTestsFromNames(TEST_MODULES)
    result = unittest.TextTestRunner(stream=open(os.devnull, "w"), failfast=not all_failures).run(suite)
    if result.wasSuccessful():
      return 0
    failed = [t.id().rsplit(".", 1)[-1] for t, _ in result.failures + result.errors]
    print(" ".join(sorted(set(failed))) if all_failures else (result.failures + result.errors)[0][0].id())
    return 1


def main():
  if len(sys.argv) in (3, 4) and sys.argv[1] == "--child":
    sys.exit(child(sys.argv[2], all_failures=len(sys.argv) == 4))

  parser = argparse.ArgumentParser()
  parser.add_argument("-j", type=int, default=os.cpu_count() or 1)
  parser.add_argument("--only", nargs="+")
  parser.add_argument("--all", action="store_true", help="list every failing test, not only the first")
  args = parser.parse_args()
  names = args.only or [m[0] for m in MUTANTS]
  env = dict(os.environ, PYTHONPATH=str(ROOT))

  def run(name):
    r = subprocess.run([sys.executable, "-m", "opendbc.safety.tests.mazda_angle_negative_controls", "--child", name,
                        *(["--all"] if args.all and name != "none" else [])],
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
      verdict = {0: "SURVIVED", 1: "killed", 3: "build failed", 4: "stale pattern"}.get(code, f"error {code}")
      survivors += code != 1
      print(f"{name:32s} {verdict:12s} {out if code == 1 else ''}")
  print(f"{len(names) - survivors}/{len(names)} killed")
  return 1 if survivors else 0


if __name__ == "__main__":
  sys.exit(main())
