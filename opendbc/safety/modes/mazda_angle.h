#ifndef SAFETY_MODES_MAZDA_ANGLE_H
#define SAFETY_MODES_MAZDA_ANGLE_H

#include "opendbc/safety/modes/mazda_common.h"

// Mazda angle EPS (MAZDA_PARAM_ANGLE): a modified EPS firmware that takes M1 angle frames on 0x243
// and reports its state in a fast feedback frame (0x219 from build 0x14, 0x6B2 on 0x13) and 0x6B3. Nothing here runs
// without the flag.

#define MAZDA_STEER         0x082U  // steering angle sensor
#define MAZDA_WHEEL_SPEEDS  0x215U  // the angle configs' second speed source
// The angle EPS's fast feedback, by build (the IDENT page's BUILD): revision 3.2 (MAZDA_ANGLE_BUILD) sends it on 0x219, a
// standard ID below the radar race's holds (base 0x21A) and their backlog, which kept 0x6B2 off the bus for 40-50 ms;
// 3.1 (MAZDA_ANGLE_BUILD_PREV) on 0x6B2, 3.3 (MAZDA_ANGLE_BUILD) and V6 (MAZDA_ANGLE_BUILD_V6) on 0x219 as 3.2. Same
// layout and checksum rule (the checksum covers the ID). A frame on the other build's ID counts for nothing once an IDENT
// page names the build.
#define MAZDA_ANGLE_FB      0x219U  // the angle EPS's feedback, builds MAZDA_ANGLE_BUILD_V6, _BUILD and _BUILD_V52
#define MAZDA_ANGLE_FB_PREV 0x6B2U  // the angle EPS's feedback, build MAZDA_ANGLE_BUILD_PREV
#define MAZDA_ANGLE_STATUS  0x6B3U  // the angle EPS's layout, build and loop status, paged

// The M1 angle frame on 0x243 (zoompilot-research eps_angle/spec22/protocol_m1.md, opendbc car/mazda/angle.py)
#define MAZDA_ANGLE_REQ_ZERO     0x800U  // LKAS_REQUEST held at zero torque
#define MAZDA_ANGLE_MARKER       0x5U    // P+8 [11:8]
#define MAZDA_ANGLE_MODE_STANDBY 1U
#define MAZDA_ANGLE_MODE_DRIVE   2U
#define MAZDA_ANGLE_MAX          4700    // 0.1 deg: the EPS's absolute cap
// DRIVE needs a fresh 0x6B2 no older than four of its periods (4 x 12 ms) and a 0x082 (every 15 ms). Three would
// do on a quiet bus, but the radar race's bus holds can delay 0x6B2, the lowest-priority ID, a couple of ms past
// three periods (37.8 ms worst over 12,888 holds, drive 00000202). The EPS drops a stale command after 100 ms.
#define MAZDA_ANGLE_FB_MAX_AGE   48000U  // us
#define MAZDA_ANGLE_MEAS_MAX_AGE 50000U  // us
// 0x202 ENGINE_DATA is the EPS's speed source as well as the panda's (spec22 ERRATA E4): if it stops, both hold the
// last speed, the EPS for about 1 s, the generic rx check for 1-2 s. 100 Hz, so 50 ms is five periods: one or two
// frames lost to a busy RX FIFO or host jitter never trip it, and it is inside the 60 ms the panda's own speed
// window (six samples) already spans.
#define MAZDA_ANGLE_SPEED_MAX_AGE 50000U  // us
// When openpilot stops steering, the camera's next 0x243 (forwarded) puts the EPS in stock mode. Until it comes, the
// EPS keeps steering toward the last accepted target for up to its 100 ms STALE window (review F5). So for at most
// MAZDA_ANGLE_RELEASE_MAX after openpilot's last frame while steering, and only until the first camera 0x243 is
// forwarded, openpilot's STANDBY at the wheel (the inactive frame other brands may always send) still reaches the
// EPS: it steers nothing and ends the angle loop at once. DRIVE stays refused, and 0x440 stays the camera's.
#define MAZDA_ANGLE_RELEASE_MAX 100000U  // us
// Telemetry layout 5: 0x6B3 LAYOUT on every frame, BUILD and CAL_ID on page IDENT (mazda_angle_firmware_known)
#define MAZDA_ANGLE_LAYOUT       0x5U
#define MAZDA_ANGLE_PAGE_IDENT   0U
#define MAZDA_ANGLE_PAGE_LAST    5U      // SPEED; 7 does not exist in layout 5
// V6's LIMIT page (MAZDA_ANGLE_BUILD_V6, on two of the TRIM slot's eight sub-pages): a status frame from a V6 run, or from a
// run no IDENT page has named yet (one joined late; its IDENT decides), as the controller's cadence check (angle.py
// BUILD_PAGES, PAGES_ANY_BUILD). From a build before V6 it is a firmware this mode does not speak. Nothing here reads it.
#define MAZDA_ANGLE_PAGE_LIMIT   6U
#define MAZDA_ANGLE_RATE_MAX     25      // 0.1 deg per frame: 250 deg/s at 100 Hz, on top of the vehicle model
// Both counters: 0 on the first frame of a run, then 1..15 with next(c) = c % 15 + 1. A 0x6B2 counts
// as fresh only as the second frame of an unbroken sequence or later; counter 0 counts as the first.
// One missed frame in an established sequence (counter two ahead, not straight after another miss or a counter 0)
// keeps it, if it arrives while the last fresh frame's window is still open: the EPS drops a telemetry pair now and
// then. A window that has run out is only reopened by two continuous frames, as before.
#define MAZDA_ANGLE_CTR_RESTART  0U
#define MAZDA_ANGLE_FB_STREAK    2U
// 0x6B2 REASON 12 CALL_GAP (revision 2.5): always counter 0, page IDENT and ARMED 0. Any other is a firmware this mode
// does not speak (sticky). How many counter-0 frames start a run is never counted: one or many are all legal.
#define MAZDA_ANGLE_REASON_CALL_GAP 12U
// 0x6B2 REASON 10 CAL_INVALID (receiver rule R3, revision 2.5.1): the EPS refuses its own calibration until power-off.
// Any such frame, whatever its FAULT bit says, refuses DRIVE for the rest of the mode (sticky). ARMED 0 on every such
// frame already ends DRIVE; the latch keeps it out even if a later frame says otherwise.
#define MAZDA_ANGLE_REASON_CAL_INVALID 10U

// The EPS firmware DRIVE is allowed with, as the (BUILD, CAL_ID) pairs from the IDENT page (car/mazda/angle.py
// FIRMWARES, checked by test). CAL_ID is the calibration block's CRC: the pair pins the tune, and the code only as far as
// each image that is built has a CAL_ID of its own (the builder's register sees to it); any other
// build, block or pairing is refused. 0x15 (revision 3.3) with cal_target_r9g; 0x14 (revision 3.2) and 0x13 (revision 3.1)
// with cal_target_r9c while cars move to it (3.2 moves the fast feedback frame's ID and adds the THETA trim page; 3.3 adds
// stand-downs it reports as a stock inhibit with ARMED 0, and its calibration gains a second block that its CAL_ID covers;
// no limit here changes, and nothing here reads THETA). Every earlier build (0x10 to 0x12) is refused; the v4 bridge
// (0x11) was removed on 2026-12-16.
#define MAZDA_ANGLE_BUILD       0x15U
#define MAZDA_ANGLE_BUILD_V52   0x14U
#define MAZDA_ANGLE_BUILD_PREV  0x13U
// cal_target_r9g's CAL_ID (calibration v12 and the 3.3 block, set_mask 0x7FE), with MAZDA_ANGLE_BUILD: the V5.3 freeze's
// value, angle.py CAL_ID_R9G
#define MAZDA_ANGLE_CAL_ID      0x6ADBU
#define MAZDA_ANGLE_CAL_ID_R9C  0xFA90U  // cal_target_r9c, calibration v12, with MAZDA_ANGLE_BUILD_V52 and _PREV
// V6 keeps 3.3's wire, IDs, page cadence and stand-downs; only the EPS's torque envelope changes, so no limit here does.
// Each of its images has its own CAL_ID; only the one for a car is listed here, with MAZDA_ANGLE_BUILD_V6
// (angle.py CAL_IDS_V6): the first raised one. Its stock-authority images are proof fixtures and are refused.
#define MAZDA_ANGLE_BUILD_V6    0x16U
#define MAZDA_ANGLE_CAL_IDS_V6  {0x1A15U}

// 0x082 checksum (byte 4) over the 15-bit angle and the counter, matched on every frame of a drive
static bool mazda_steer_checksum_valid(const CANPacket_t *msg) {
  const uint32_t angle = GET_BYTES_BE(msg, 2, 2) >> 1;
  const uint32_t sum = ((angle >> 8) & 0x7FU) + (angle & 0xFFU) + ((uint32_t)msg->data[5] >> 4);
  return ((~sum) & 0xFFU) == (uint32_t)msg->data[4];
}

// the last fresh fast feedback frame is no older than MAZDA_ANGLE_FB_MAX_AGE
static bool mazda_angle_fb_window_open(void) {
  return safety.mazda_angle_fb_ok && (safety_get_ts_elapsed(safety_ts, safety.mazda_angle_fb_ts) <= MAZDA_ANGLE_FB_MAX_AGE);
}

// fast feedback / 0x6B3 checksum: ~(bytes 0-6 + both address bytes), so a frame checks only on its own ID
static bool mazda_angle_fb_checksum_valid(const CANPacket_t *msg) {
  uint32_t sum = (msg->addr >> 8) + (msg->addr & 0xFFU);
  for (int i = 0; i < 7; i++) {
    sum += msg->data[i];
  }
  return ((~sum) & 0xFFU) == (uint32_t)msg->data[7];
}

// the fast feedback ID a listed build sends on
static uint32_t mazda_angle_fb_addr_of(uint8_t build) {
  return (build == MAZDA_ANGLE_BUILD_PREV) ? MAZDA_ANGLE_FB_PREV : MAZDA_ANGLE_FB;
}

// the feedback sequence starts over: nothing before this counts
static void mazda_angle_fb_restart(uint32_t addr) {
  safety.mazda_angle_fb_addr = addr;
  safety.mazda_angle_fb_ok = false;
  safety.mazda_angle_fb_streak = 0U;
  safety.mazda_angle_fb_skipped = false;
  safety.mazda_angle_fb_counter_seen = false;
}

// one of V6's images (MAZDA_ANGLE_CAL_IDS_V6)
static bool mazda_angle_cal_v6_known(uint16_t cal_id) {
  static const uint16_t cal_ids[] = MAZDA_ANGLE_CAL_IDS_V6;
  bool known = false;
  for (int i = 0; i < SAFETY_ARRAY_LEN(cal_ids); i++) {
    if (cal_ids[i] == cal_id) {
      known = true;
    }
  }
  return known;
}

static bool mazda_angle_firmware_known(uint8_t layout, uint8_t build, uint16_t cal_id) {
  const bool v6 = (build == MAZDA_ANGLE_BUILD_V6) && mazda_angle_cal_v6_known(cal_id);
  const bool r9g = (build == MAZDA_ANGLE_BUILD) && (cal_id == MAZDA_ANGLE_CAL_ID);
  const bool r9c = ((build == MAZDA_ANGLE_BUILD_V52) || (build == MAZDA_ANGLE_BUILD_PREV)) && (cal_id == MAZDA_ANGLE_CAL_ID_R9C);
  return (layout == MAZDA_ANGLE_LAYOUT) && (v6 || r9g || r9c);
}

// The angle EPS's telemetry. Not an rx check: it exists only while the EPS is in angle mode on the
// stock LKAS output path, and its absence must not invalidate the mode, only keep DRIVE out.
static void mazda_angle_rx_unchecked(const CANPacket_t *msg) {
  // the camera's 0x243 that panda forwards to the EPS (openpilot not steering): its counter is the one the
  // EPS saw last, which openpilot's first frame must not repeat
  if (safety_setup.mazda_angle && msg_matches(msg, MAZDA_LKAS, MAZDA_CAM) && !mazda_openpilot_controlling()) {
    safety.mazda_angle_tx_ctr = msg->data[0] >> 4;
    safety.mazda_angle_tx_ctr_seen = true;
    // the camera owns 0x243 again: openpilot's release window closes
    safety.mazda_angle_release_open = false;
  }
  if (safety_setup.mazda_angle && (msg->bus == (unsigned char)MAZDA_MAIN) && (GET_LEN(msg) == 8U) &&
      mazda_angle_fb_checksum_valid(msg)) {
    // Either build's fast feedback ID, but once an IDENT page has named the build only that build's (0 = none yet). One
    // sequence at a time: a frame on the other ID starts it over, and so does an IDENT page whose build's ID is not the
    // sequence's, so freshness never rests on a frame from the wrong ID for the build that DRIVE is allowed with. A car
    // on build 0x13 sees only 0x6B2, so this changes nothing for it.
    const bool fb_id = (msg->addr == MAZDA_ANGLE_FB) || (msg->addr == MAZDA_ANGLE_FB_PREV);
    if (fb_id && ((safety.mazda_angle_fb_want == 0U) || (msg->addr == safety.mazda_angle_fb_want))) {
      if (msg->addr != safety.mazda_angle_fb_addr) {
        mazda_angle_fb_restart(msg->addr);
      }
      const uint8_t counter = msg->data[6] & 0xFU;
      const bool fault = GET_BIT(msg, 40U);
      const bool armed = GET_BIT(msg, 41U);
      const bool ref_latched = GET_BIT(msg, 42U);
      const uint8_t reason = msg->data[6] >> 4;
      if ((reason == MAZDA_ANGLE_REASON_CALL_GAP) && ((counter != MAZDA_ANGLE_CTR_RESTART) || armed)) {
        safety.mazda_angle_build_bad = true;
      }
      if (reason == MAZDA_ANGLE_REASON_CAL_INVALID) {
        safety.mazda_angle_build_bad = true;
      }
      if (counter == MAZDA_ANGLE_CTR_RESTART) {
        // resumed after a call gap or a stock period: nothing before it counts, a new sequence starts here
        safety.mazda_angle_fb_streak = 1U;
        safety.mazda_angle_fb_skipped = false;
      } else if (safety.mazda_angle_fb_counter_seen && (counter == ((safety.mazda_angle_fb_counter % 15U) + 1U))) {
        if (safety.mazda_angle_fb_streak < MAZDA_ANGLE_FB_STREAK) {
          safety.mazda_angle_fb_streak = (uint8_t)(safety.mazda_angle_fb_streak + 1U);
        }
        safety.mazda_angle_fb_skipped = false;
      } else if (safety.mazda_angle_fb_counter_seen && (safety.mazda_angle_fb_counter != MAZDA_ANGLE_CTR_RESTART) &&
                 !safety.mazda_angle_fb_skipped && (safety.mazda_angle_fb_streak >= MAZDA_ANGLE_FB_STREAK) &&
                 mazda_angle_fb_window_open() &&
                 (counter == ((((safety.mazda_angle_fb_counter % 15U) + 1U) % 15U) + 1U))) {
        // one missed frame: the streak neither grows nor resets
        safety.mazda_angle_fb_skipped = true;
      } else {
        // a missed or repeated frame: not fresh until the sequence is long enough again
        safety.mazda_angle_fb_streak = 0U;
        safety.mazda_angle_fb_skipped = false;
      }
      safety.mazda_angle_fb_counter = counter;
      safety.mazda_angle_fb_counter_seen = true;
      // The receiver contract: DRIVE rests on the latest fresh frame (far enough into an unbroken sequence) and
      // its flags. A counter 0 drops it, and so does any good frame with ARMED 0, REF_LATCHED 0 or FAULT 1, in
      // sequence or not (the contract names ARMED 0 only). A frame out of sequence with its flags right adds no
      // freshness and takes none away: the last fresh frame keeps its 48 ms.
      if ((counter == MAZDA_ANGLE_CTR_RESTART) || !armed || !ref_latched || fault) {
        safety.mazda_angle_fb_ok = false;
      } else if (safety.mazda_angle_fb_streak >= MAZDA_ANGLE_FB_STREAK) {
        safety.mazda_angle_fb_ok = true;
        safety.mazda_angle_fb_ts = safety_ts;
      } else {
      }
    }
    if (msg->addr == MAZDA_ANGLE_STATUS) {
      const uint8_t layout = msg->data[0] >> 4;
      const uint8_t counter = msg->data[0] & 0xFU;
      const uint8_t page = msg->data[1] >> 5;
      const bool ident = (page == MAZDA_ANGLE_PAGE_IDENT);
      // LAYOUT on every frame, a page layout 5 has, the known (build, calibration) pair on IDENT, and a run that
      // starts on IDENT
      bool status_ok = (layout == MAZDA_ANGLE_LAYOUT) && (page <= MAZDA_ANGLE_PAGE_LAST);
      const bool v6_run = (safety.mazda_angle_build == 0U) || (safety.mazda_angle_build == MAZDA_ANGLE_BUILD_V6);
      status_ok = status_ok || ((layout == MAZDA_ANGLE_LAYOUT) && (page == MAZDA_ANGLE_PAGE_LIMIT) && v6_run);
      if (ident) {
        const uint16_t cal_id = (uint16_t)GET_BYTES_BE(msg, 5, 2);
        status_ok = status_ok && mazda_angle_firmware_known(layout, msg->data[4], cal_id);
      } else {
        status_ok = status_ok && (counter != MAZDA_ANGLE_CTR_RESTART);
      }
      if (!status_ok) {
        safety.mazda_angle_build_bad = true;
      } else if (ident) {
        safety.mazda_angle_build_ok = true;
        safety.mazda_angle_build = msg->data[4];
        safety.mazda_angle_fb_want = mazda_angle_fb_addr_of(msg->data[4]);
        if (safety.mazda_angle_fb_addr != safety.mazda_angle_fb_want) {
          mazda_angle_fb_restart(0U);
        }
      } else {
      }
    }
  }
}

// The checked messages the angle mode adds: the speed's freshness, a second speed, and the wheel angle.
static void mazda_angle_rx(const CANPacket_t *msg) {
  if (msg_matches(msg, MAZDA_ENGINE_DATA, MAZDA_MAIN)) {
    safety.mazda_angle_speed_ts = safety_ts;
    safety.mazda_angle_speed_seen = true;
  }
  // a second speed source (the ABS's wheel speeds, as Tesla's ESP_B): the angle limits are read at ENGINE_DATA's
  // speed, which a lower value would loosen; more than 2 m/s apart ends controls. Mean of the four, 0.01 kph - 100.
  if (msg_matches(msg, MAZDA_WHEEL_SPEEDS, MAZDA_MAIN)) {
    const uint32_t wheels = GET_BYTES_BE(msg, 0, 2) + GET_BYTES_BE(msg, 2, 2) + GET_BYTES_BE(msg, 4, 2) + GET_BYTES_BE(msg, 6, 2);
    const float speed_2 = (((float)wheels * 0.0025f) - 100.0f) * KPH_TO_MS;
    speed_mismatch_check(speed_2);
  }
  if (msg_matches(msg, MAZDA_STEER, MAZDA_MAIN) && mazda_steer_checksum_valid(msg)) {
    // 0.05 deg - 1600 deg on the wire, its LSB always 0: 0.1 deg
    update_sample(&safety.angle_meas, from_offset(GET_BYTES_BE(msg, 2, 2) >> 1, 16000));
    safety.mazda_angle_meas_ts = safety_ts;
    safety.mazda_angle_meas_seen = true;
  }
}

// DRIVE may be sent: a fresh fast feedback frame with ARMED, REF_LATCHED and no FAULT from a build this mode speaks, a fresh angle and a fresh speed
static bool mazda_angle_drive_ready(void) {
  const bool fb_fresh = mazda_angle_fb_window_open();
  const bool meas_fresh = safety.mazda_angle_meas_seen &&
                          (safety_get_ts_elapsed(safety_ts, safety.mazda_angle_meas_ts) <= MAZDA_ANGLE_MEAS_MAX_AGE);
  const bool speed_fresh = safety.mazda_angle_speed_seen &&
                           (safety_get_ts_elapsed(safety_ts, safety.mazda_angle_speed_ts) <= MAZDA_ANGLE_SPEED_MAX_AGE);
  return fb_fresh && meas_fresh && speed_fresh && safety.mazda_angle_build_ok && !safety.mazda_angle_build_bad;
}

// Every bit of an M1 angle frame outside CTR, the mode and the target is pinned, and its checksum holds
static bool mazda_angle_frame_valid(const CANPacket_t *msg) {
  const uint32_t ctr = (uint32_t)msg->data[0] >> 4;
  const uint32_t req = GET_BYTES_BE(msg, 0, 2) & 0xFFFU;
  const uint32_t p7 = (uint32_t)msg->data[3] >> 6;
  const uint32_t p8 = (((uint32_t)msg->data[3] & 0x3FU) << 6) | ((uint32_t)msg->data[4] >> 2);
  const uint32_t pa = (((uint32_t)msg->data[4] & 0x3U) << 10) | ((uint32_t)msg->data[5] << 2) | ((uint32_t)msg->data[6] >> 6);
  const uint32_t pc = ((uint32_t)msg->data[6] >> 4) & 0x3U;
  const uint32_t p13 = ((uint32_t)msg->data[6] >> 3) & 0x1U;
  const uint32_t sum = (uint32_t)msg->data[2] + (req >> 8) + ctr + req + (((p7 & 0x3U) << 4) | (p8 >> 8)) + p8 + (pa >> 6) +
                       (((pa & 0x3FU) << 2) | pc) + p13;
  const uint32_t mode = (p8 >> 6) & 0x3U;

  bool valid = (req == MAZDA_ANGLE_REQ_ZERO) && ((p8 >> 8) == MAZDA_ANGLE_MARKER) && (((p8 >> 2) & 0xFU) == 0U);
  valid = valid && ((mode == MAZDA_ANGLE_MODE_STANDBY) || (mode == MAZDA_ANGLE_MODE_DRIVE));
  valid = valid && (msg->data[2] == 0U) && (p7 == 0U) && (((uint32_t)msg->data[6] & 0x3FU) == 0U);
  return valid && (((~sum) & 0xFFU) == (uint32_t)msg->data[7]);
}

// openpilot's 0x243 in angle mode: only well-formed M1 frames within the limits, DRIVE only on fresh EPS feedback,
// never a repeated counter, and only while openpilot steers (or its STANDBY in the release window).
static bool mazda_angle_lkas_tx(const CANPacket_t *msg) {
  // The angle EPS's row: the CX-5 2022 vehicle model (angle.py, the spec's consts.panda_row())
  const AngleSteeringLimits MAZDA_ANGLE_LIMITS = {
    .max_angle = MAZDA_ANGLE_MAX,
    .angle_deg_to_can = 10,
    .frequency = 100U,
  };
  const AngleSteeringParams MAZDA_ANGLE_PARAMS = {
    .slip_factor = -0.0006216761363459784f,
    .steer_ratio = 18.1f,
    .wheelbase = 2.698f,
  };

  bool tx = true;
  // openpilot's STANDBY may follow its last frame while steering until the camera's first 0x243 (F5)
  bool angle_release = false;

  // only M1 frames: never a torque request, never a malformed angle frame
  const bool frame_valid = mazda_angle_frame_valid(msg);
  const uint32_t p8 = (((uint32_t)msg->data[3] & 0x3FU) << 6) | ((uint32_t)msg->data[4] >> 2);
  const uint32_t target_raw = ((p8 & 0x3U) << 12) | (((uint32_t)msg->data[4] & 0x3U) << 10) | ((uint32_t)msg->data[5] << 2) |
                              ((uint32_t)msg->data[6] >> 6);
  const int desired_angle = to_signed(target_raw, 14);
  const bool drive = ((p8 >> 6) & 0x3U) == MAZDA_ANGLE_MODE_DRIVE;

  // the step from the last angle, read before the vehicle-model check moves it: at most 250 deg/s at any
  // speed (the model allows 100 deg a frame at a crawl)
  const int angle_last = safety.desired_angle_last;
  const bool rate_violation = drive && safety_max_limit_check(desired_angle, angle_last + MAZDA_ANGLE_RATE_MAX,
                                                              angle_last - MAZDA_ANGLE_RATE_MAX);
  // STANDBY is the inactive state: its target must be the wheel angle
  const bool vm_violation = steer_angle_cmd_checks_vm(desired_angle, drive, MAZDA_ANGLE_LIMITS, MAZDA_ANGLE_PARAMS);
  // the vehicle model allows any angle at a crawl: the EPS's cap holds there
  const bool cap_violation = drive && safety_max_limit_check(desired_angle, MAZDA_ANGLE_MAX, -MAZDA_ANGLE_MAX);
  const bool gate_violation = drive && !mazda_angle_drive_ready();
  // the EPS ignores a 0x243 whose counter repeats the previous one on the bus (stock's repeat flag): never
  // send one, whichever of openpilot or the camera sent the previous
  const uint8_t ctr = msg->data[0] >> 4;
  const bool ctr_violation = safety.mazda_angle_tx_ctr_seen && (ctr == safety.mazda_angle_tx_ctr);
  if (mazda_openpilot_controlling()) {
    safety.mazda_angle_release_ts = safety_ts;
    safety.mazda_angle_release_open = true;
  } else {
    angle_release = !drive && safety.mazda_angle_release_open &&
                    (safety_get_ts_elapsed(safety_ts, safety.mazda_angle_release_ts) <= MAZDA_ANGLE_RELEASE_MAX);
  }
  if (!frame_valid || rate_violation || vm_violation || cap_violation || gate_violation || ctr_violation) {
    tx = false;
    // panda measures the next step from the wheel, the EPS from its last accepted target: after a block the
    // sender must send STANDBY at the wheel before any DRIVE (protocol_m1.md 2.4), or the EPS can reject it
    safety.desired_angle_last = safety_clamp_int(safety.angle_meas.values[0], -MAZDA_ANGLE_MAX, MAZDA_ANGLE_MAX);
  }

  // the camera owns 0x243 whenever openpilot is not steering, but for openpilot's STANDBY in the release window
  if (!mazda_openpilot_controlling() && !angle_release) {
    tx = false;
  }

  // the counter of the 0x243 that reached the EPS, for the next frame's repeat check
  if (tx) {
    safety.mazda_angle_tx_ctr = msg->data[0] >> 4;
    safety.mazda_angle_tx_ctr_seen = true;
  }
  return tx;
}

#endif  // SAFETY_MODES_MAZDA_ANGLE_H
