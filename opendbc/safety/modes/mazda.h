#ifndef SAFETY_MODES_MAZDA_H
#define SAFETY_MODES_MAZDA_H

#include "opendbc/safety/declarations.h"

// CAN msgs we care about
#define MAZDA_LKAS          0x243U
#define MAZDA_LKAS_HUD      0x440U
#define MAZDA_CRZ_INFO      0x21bU
#define MAZDA_CRZ_CTRL      0x21cU
#define MAZDA_CRZ_BTNS      0x09dU
// Physical TJA button, DBC start bit 11 (byte 1, bit 3); trims without the button hold it low.
#define MAZDA_TJA_BUTTON_BIT 11U
// MRCC ON intent (MODE_Y), DBC start bit 13; the KE's OFF button sets only MODE_X.
#define MAZDA_MODE_Y_BIT 13U
// sunnypilot safety param: the TJA button is the MADS lateral switch
#define MAZDA_PARAM_SP_TJA_BUTTON 1U
#define MAZDA_RADAR_STATIC  0x499U
#define MAZDA_RADAR_TRACK_1 0x361U
#define MAZDA_RADAR_TRACK_2 0x362U
#define MAZDA_RADAR_TRACK_3 0x363U
#define MAZDA_RADAR_TRACK_4 0x364U
#define MAZDA_RADAR_TRACK_5 0x365U
#define MAZDA_RADAR_TRACK_6 0x366U
#define MAZDA_RADAR_UDS     0x764U
#define MAZDA_STEER_TORQUE  0x240U
#define MAZDA_ENGINE_DATA   0x202U
#define MAZDA_PEDALS        0x165U
#define MAZDA_STEER         0x082U  // steering angle sensor
#define MAZDA_WHEEL_SPEEDS  0x215U  // the angle configs' second speed source
#define MAZDA_ANGLE_FB      0x6B2U  // the angle EPS's feedback
#define MAZDA_ANGLE_STATUS  0x6B3U  // the angle EPS's layout, build and loop status, paged

// CAN bus numbers
#define MAZDA_MAIN 0
#define MAZDA_CAM  2

#define MAZDA_PARAM_LONGITUDINAL 1U
// The measured gen1 EPS envelope; the interface sets it on every Mazda it admits.
#define MAZDA_PARAM_EPS_HW 2U
// The angle EPS (MazdaSafetyFlags.ANGLE): 0x243 carries M1 angle frames only. 4 is retired.
#define MAZDA_PARAM_ANGLE 8U

// The M1 angle frame on 0x243 (zoompilot-research eps_angle/spec22/protocol_m1.md, opendbc car/mazda/angle.py)
#define MAZDA_ANGLE_REQ_ZERO     0x800U  // LKAS_REQUEST held at zero torque
#define MAZDA_ANGLE_MARKER       0x5U    // P+8 [11:8]
#define MAZDA_ANGLE_MODE_STANDBY 1U
#define MAZDA_ANGLE_MODE_DRIVE   2U
#define MAZDA_ANGLE_MAX          4700    // 0.1 deg: the EPS's absolute cap
// DRIVE needs a fresh 0x6B2 no older than three of its periods (3 x 12 ms) and a 0x082 (every 15 ms)
#define MAZDA_ANGLE_FB_MAX_AGE   36000U  // us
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
// Telemetry layout 4: 0x6B3 LAYOUT on every frame, BUILD and CAL_ID on page IDENT (spec revisions 2.5.3, 2.5.4 and
// 2.6.1, mazda_angle_build_known)
#define MAZDA_ANGLE_LAYOUT       0x4U
#define MAZDA_ANGLE_PAGE_IDENT   0U
#define MAZDA_ANGLE_PAGE_LAST    5U      // SPEED; 6-7 do not exist in layout 4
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

// Keep SET/RES intent fresh until PEDALS reports engagement.
#define MAZDA_ENGAGE_BTN_WINDOW 10U
// Both PEDALS cruise bits low for this many samples is a main-off: values'
// MAIN_OFF_DEBOUNCE_SAMPLES, which carstate counts the same way.
#define MAZDA_MAIN_OFF_DEBOUNCE 10U

static bool mazda_mrcc_off_msg_valid(const CANPacket_t *msg) {
  // Exact active-low MRCC master tap. CTR occupies the variable bits in byte 3;
  // all other buttons and payload bits remain pinned. The TX whitelist pins the length.
  return (msg->data[0] == 0x00U) &&
         (msg->data[1] == 0x81U) && (msg->data[2] == 0xfeU) &&
         ((msg->data[3] & 0xc3U) == 0xc0U) && (msg->data[4] == 0x00U) &&
         (msg->data[5] == 0x00U) && (msg->data[6] == 0x00U) && (msg->data[7] == 0x00U);
}

// Replaced-radar frames must be one of the stock captures (mazdacan.py): every byte pinned, and on
// the tracks only the counter nibble in byte 7 free. The 0x499 static frame has one capture per
// radar generation; the controller picks the dialect.
typedef struct {
  unsigned int addr;
  uint8_t data[8];
  uint8_t last_byte_mask;
} MazdaRadarCapture;

static bool mazda_radar_capture_msg_valid(const CANPacket_t *msg) {
  static const MazdaRadarCapture MAZDA_RADAR_CAPTURES[] = {
    {MAZDA_RADAR_STATIC,  {0x00U, 0x08U, 0xc0U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U}, 0xffU},  // 2022 family
    {MAZDA_RADAR_STATIC,  {0x00U, 0x98U, 0x40U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U}, 0xffU},  // G46L
    {MAZDA_RADAR_TRACK_1, {0xffU, 0xf7U, 0xfeU, 0xfeU, 0x1fU, 0xc0U, 0x00U, 0x80U}, 0xf0U},
    {MAZDA_RADAR_TRACK_2, {0xffU, 0xf7U, 0xfeU, 0xfeU, 0x1fU, 0xc7U, 0x8cU, 0x80U}, 0xf0U},
    {MAZDA_RADAR_TRACK_3, {0xffU, 0xf7U, 0xfeU, 0xfeU, 0x1fU, 0xc0U, 0x00U, 0x00U}, 0xf0U},
    {MAZDA_RADAR_TRACK_4, {0xffU, 0xf7U, 0xfeU, 0xfeU, 0x1fU, 0xc0U, 0x00U, 0x00U}, 0xf0U},
    {MAZDA_RADAR_TRACK_5, {0xffU, 0xf7U, 0xfeU, 0x7fU, 0xfbU, 0xffU, 0x3fU, 0xc0U}, 0xf0U},
    {MAZDA_RADAR_TRACK_6, {0xffU, 0xf7U, 0xfeU, 0x7fU, 0xfbU, 0xffU, 0x3fU, 0xc0U}, 0xf0U},
  };

  bool valid = false;

  for (unsigned int i = 0U; i < (sizeof(MAZDA_RADAR_CAPTURES) / sizeof(MazdaRadarCapture)); i++) {
    const MazdaRadarCapture *capture = &MAZDA_RADAR_CAPTURES[i];
    if (capture->addr == msg->addr) {
      bool match = (msg->data[7] & capture->last_byte_mask) == capture->data[7];
      for (int j = 0; j < 7; j++) {
        match = match && (msg->data[j] == capture->data[j]);
      }
      valid = valid || match;
    }
  }

  return valid;
}

// 0x082 checksum (byte 4) over the 15-bit angle and the counter, matched on every frame of a drive
static bool mazda_steer_checksum_valid(const CANPacket_t *msg) {
  const uint32_t angle = GET_BYTES_BE(msg, 2, 2) >> 1;
  const uint32_t sum = ((angle >> 8) & 0x7FU) + (angle & 0xFFU) + ((uint32_t)msg->data[5] >> 4);
  return ((~sum) & 0xFFU) == (uint32_t)msg->data[4];
}

// 0x6B2 / 0x6B3 checksum: ~(bytes 0-6 + both address bytes)
// the last fresh 0x6B2 is no older than MAZDA_ANGLE_FB_MAX_AGE
static bool mazda_angle_fb_window_open(void) {
  return safety.mazda_angle_fb_ok && (safety_get_ts_elapsed(safety_ts, safety.mazda_angle_fb_ts) <= MAZDA_ANGLE_FB_MAX_AGE);
}

static bool mazda_angle_fb_checksum_valid(const CANPacket_t *msg) {
  uint32_t sum = (msg->addr >> 8) + (msg->addr & 0xFFU);
  for (int i = 0; i < 7; i++) {
    sum += msg->data[i];
  }
  return ((~sum) & 0xFFU) == (uint32_t)msg->data[7];
}

static bool mazda_openpilot_controlling(void);

// The EPS builds DRIVE is allowed with (car/mazda/angle.py BUILD_IDS, the same list, checked by test): 0x0A is revision
// 2.5.3 and 0x0B revision 2.5.4, whose one change is that a busy 0x6B2 hands its counter back (no wire, layout or
// calibration change); 0x0C is revision 2.6.1, which changes only the EPS's loop law and its calibration format (v8,
// refused by 0x0A / 0x0B, and v6 refused by 0x0C, on the EPS). All three run under the rules below
static bool mazda_angle_build_known(uint8_t build) {
  static const uint8_t MAZDA_ANGLE_BUILDS[] = {
    0x0AU,  // revision 2.5.3
    0x0BU,  // revision 2.5.4
    0x0CU,  // revision 2.6.1
  };
  bool known = false;
  for (unsigned int i = 0U; i < (sizeof(MAZDA_ANGLE_BUILDS) / sizeof(MAZDA_ANGLE_BUILDS[0])); i++) {
    known = known || (MAZDA_ANGLE_BUILDS[i] == build);
  }
  return known;
}

// The calibrations DRIVE is allowed with (car/mazda/angle.py CAL_IDS, the same list, checked by test): the IDENT page's
// CAL_ID is the calibration block's CRC, so any other block (another tune, a test calibration) is refused like a wrong build
static bool mazda_angle_cal_known(uint16_t cal_id) {
  static const uint16_t MAZDA_ANGLE_CAL_IDS[] = {
    0x5F86U,  // cal_fd_r5
    0xF272U,  // cal_target_r5
    0xA07BU,  // cal_target_r8k (calibration v8, BUILD 0x0C only; owner-pending in the spec)
  };
  bool known = false;
  for (unsigned int i = 0U; i < (sizeof(MAZDA_ANGLE_CAL_IDS) / sizeof(MAZDA_ANGLE_CAL_IDS[0])); i++) {
    known = known || (MAZDA_ANGLE_CAL_IDS[i] == cal_id);
  }
  return known;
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
    if (msg->addr == MAZDA_ANGLE_FB) {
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
      // freshness and takes none away: the last fresh frame keeps its 36 ms.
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
      // LAYOUT on every frame, a page layout 4 has, the build and a known calibration on IDENT, and a run that
      // starts on IDENT
      bool status_ok = (layout == MAZDA_ANGLE_LAYOUT) && (page <= MAZDA_ANGLE_PAGE_LAST);
      if (ident) {
        const uint16_t cal_id = (uint16_t)GET_BYTES_BE(msg, 5, 2);
        status_ok = status_ok && mazda_angle_build_known(msg->data[4]) && mazda_angle_cal_known(cal_id);
      } else {
        status_ok = status_ok && (counter != MAZDA_ANGLE_CTR_RESTART);
      }
      if (!status_ok) {
        safety.mazda_angle_build_bad = true;
      } else if (ident) {
        safety.mazda_angle_build_ok = true;
      } else {
      }
    }
  }
}

// DRIVE may be sent: a fresh 0x6B2 with ARMED, REF_LATCHED and no FAULT from a build this mode speaks, a fresh angle and a fresh speed
static bool mazda_angle_drive_ready(void) {
  const bool fb_fresh = mazda_angle_fb_window_open();
  const bool meas_fresh = safety.mazda_angle_meas_seen &&
                          (safety_get_ts_elapsed(safety_ts, safety.mazda_angle_meas_ts) <= MAZDA_ANGLE_MEAS_MAX_AGE);
  const bool speed_fresh = safety.mazda_angle_speed_seen &&
                           (safety_get_ts_elapsed(safety_ts, safety.mazda_angle_speed_ts) <= MAZDA_ANGLE_SPEED_MAX_AGE);
  return fb_fresh && meas_fresh && speed_fresh && safety.mazda_angle_build_ok && !safety.mazda_angle_build_bad;
}

// track msgs coming from OP so that we know what CAM msgs to drop and what to forward
static void mazda_rx_hook(const CANPacket_t *msg) {
  if (safety_setup.mazda_angle) {
    if (msg_matches(msg, MAZDA_ENGINE_DATA, MAZDA_MAIN)) {
      // the speed carstate's eps_speed and the angle limits read: 0.01 kph
      UPDATE_VEHICLE_SPEED((float)GET_BYTES_BE(msg, 2, 2) * 0.01f * KPH_TO_MS);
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

  if (msg_matches(msg, MAZDA_ENGINE_DATA, MAZDA_MAIN)) {
    // sample speed: scale by 0.01 to get kph
    uint32_t speed = GET_BYTES_BE(msg, 2, 2);
    safety.vehicle_moving = speed > 10U;  // moving when speed > 0.1 kph
  }

  if (msg_matches(msg, MAZDA_STEER_TORQUE, MAZDA_MAIN)) {
    int torque_driver_new = (int)msg->data[0] - 127;
    // update array of samples
    update_sample(&safety.torque_driver, torque_driver_new);
  }

  // enter controls on rising edge of ACC, exit controls on ACC off
  if (!safety_setup.mazda_longitudinal && msg_matches(msg, MAZDA_CRZ_CTRL, MAZDA_MAIN)) {
    bool cruise_engaged = GET_BIT(msg, 3U);
    pcm_cruise_check(cruise_engaged);
    // With the TJA button owning lateral, MRCC no longer drives the MADS main edge: its
    // falling edge would exit the panda's lateral while the software's MADS stays on.
    if (!safety_setup.mazda_tja_button) {
      safety.acc_main_on = GET_BIT(msg, 17U);
    }
  }

  if (msg_matches(msg, MAZDA_CRZ_BTNS, MAZDA_MAIN)) {
    // TJA-declared cars keep their own lateral switch. Otherwise ON rearms lateral in standby,
    // since a main that stayed on through boot can expire before selfdrived is ready.
    const bool tja_button = GET_BIT(msg, MAZDA_TJA_BUTTON_BIT);
    const bool mode_y_button = safety.acc_main_on && GET_BIT(msg, MAZDA_MODE_Y_BIT);
    bool lateral_button = safety_setup.mazda_tja_button ? tja_button : mode_y_button;
    safety.mads_button_press = lateral_button ? MADS_BUTTON_PRESSED : MADS_BUTTON_NOT_PRESSED;
  }

  if (msg_matches(msg, MAZDA_CRZ_BTNS, MAZDA_MAIN) && safety_setup.mazda_longitudinal) {
    // A physical cancel press always exits controls.
    if (GET_BIT(msg, 0U)) {
      exit_controls();
    }
    // Record SET/RES intent for the engagement qualifier below.
    if (GET_BIT(msg, 2U) || GET_BIT(msg, 4U) || GET_BIT(msg, 5U)) {
      safety.mazda_engage_btn_frames = MAZDA_ENGAGE_BTN_WINDOW;
    } else if (safety.mazda_engage_btn_frames > 0U) {
      safety.mazda_engage_btn_frames -= 1U;
    } else {
    }
  }

  if (msg_matches(msg, MAZDA_ENGINE_DATA, MAZDA_MAIN)) {
    safety.gas_pressed = (msg->data[4] | (msg->data[5] & 0xF0U)) != 0U;
  }

  if (msg_matches(msg, MAZDA_PEDALS, MAZDA_MAIN)) {
    safety.brake_pressed = GET_BIT(msg, 4U);
    // The live MRCC arm from the body's own PEDALS bits, the sample mrcc_armed_raw reads, so the
    // MRCC-off exception opens on the frame the controller first sends (CRZ_CTRL lags it).
    safety.mazda_acc_armed = GET_BIT(msg, 2U) || GET_BIT(msg, 3U);
    if (safety_setup.mazda_longitudinal) {
      // Derive cruise state from PEDALS after radar teardown.
      bool cruise_engaged = GET_BIT(msg, 3U);
      bool brake_free = !safety.brake_pressed && !safety.brake_pressed_prev;

      // Main mirrors carstate's cruise_available sample for sample: a main that falls on one side
      // only steers MADS into rejected frames (docs/zoompilot/mazda-longitudinal.md).
      if (safety_setup.mazda_tja_button) {
        // the button is the lateral switch; MRCC is cruise only
      } else if (safety.mazda_acc_armed) {
        // The radar takeover gates cruise (controls_allowed below), never main.
        safety.acc_main_on = true;
        safety.mazda_main_off_samples = 0U;
      } else {
        if (safety.mazda_main_off_samples < MAZDA_MAIN_OFF_DEBOUNCE) {
          safety.mazda_main_off_samples += 1U;
        }
        if (safety.mazda_main_off_samples >= MAZDA_MAIN_OFF_DEBOUNCE) {
          safety.acc_main_on = false;
        }
      }

      if (safety.mazda_acc_armed || safety.cruise_engaged_prev || brake_free) {
        // Require recent SET/RES intent on the engaged edge; ACC_ACTIVE alone may acknowledge
        // synthetic traffic rather than a driver request.
        if (cruise_engaged && !safety.cruise_engaged_prev && (safety.mazda_engage_btn_frames > 0U)) {
          enter_controls();
        }
        if (!cruise_engaged) {
          exit_controls();
        }
        safety.cruise_engaged_prev = cruise_engaged;
      }
    }
  }
}

static bool mazda_is_lka_addr(int addr) {
  return (((unsigned int)addr == MAZDA_LKAS) || ((unsigned int)addr == MAZDA_LKAS_HUD));
}

// The camera owns the LKAS addresses whenever openpilot is not steering. Lateral is its own
// axis under MADS (controls_allowed_lateral); with MADS off it follows cruise. Cruise alone must
// not claim them, or it silences the camera's own TJA/CTS while the dash shows nothing.
static bool mazda_openpilot_controlling(void) {
  return safety.controls_allowed_lateral || (safety.controls_allowed && !safety.m_mads_state.system_enabled);
}

// The EPS maps the request to torque through a table with two bends: past 660 counts a request
// count moves the delivered torque a fifth to a quarter as far, up to 1320. How many of the counts
// between two requests lie in that zone, on either side of zero.
#define MAZDA_EPS_KNEE 660
#define MAZDA_EPS_PLATEAU 1320
static int mazda_flat_span(int a, int b) {
  int lo = safety_min_int(a, b);
  int hi = safety_max_int(a, b);
  int pos = safety_min_int(hi, MAZDA_EPS_PLATEAU) - safety_max_int(lo, MAZDA_EPS_KNEE);
  int neg = safety_min_int(hi, -MAZDA_EPS_KNEE) - safety_max_int(lo, -MAZDA_EPS_PLATEAU);
  return safety_max_int(pos, 0) + safety_max_int(neg, 0);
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

static bool mazda_tx_hook(const CANPacket_t *msg) {
  const TorqueSteeringLimits MAZDA_STEERING_LIMITS = {
    .max_torque = 800,
    .max_rate_up = 10,
    .max_rate_down = 25,
    .max_rt_delta = 300,
    .driver_torque_multiplier = 1,
    .driver_torque_allowance = 15,
    .type = TorqueDriverLimited,
  };

  // The 2022 EPS's envelope, which MAZDA_PARAM_EPS_HW selects over the one above. max_torque is
  // where the EPS's own map stops giving more torque (its plateau below 40 km/h; it limits itself
  // to 622 counts from 50 km/h). The rate is about the EPS's 933 counts/s slew at 100 Hz, with
  // max_rate_down equal to the controller retreat rate so driver-limit winddown frames remain
  // valid. A count inside the map's flat zone weighs 2/7 of one outside it, in both rates and in
  // the real-time delta: 35 a frame there delivers what 10 a frame does below the knee.
  // CarControllerParams.request_delta is the controller's copy.
  int eps_hw_torque = 0;
  if (msg_matches(msg, MAZDA_LKAS, MAZDA_MAIN)) {
    eps_hw_torque = from_offset(GET_BYTES_BE(msg, 0, 2) & 0xFFFU, 2048);
  }
  const int eps_hw_rate = (70 + (5 * mazda_flat_span(safety.desired_torque_last, eps_hw_torque))) / 7;
  const TorqueSteeringLimits MAZDA_EPS_HW_STEERING_LIMITS = {
    .max_torque = MAZDA_EPS_PLATEAU,
    .max_rate_up = eps_hw_rate,
    .max_rate_down = eps_hw_rate,
    .max_rt_delta = (2240 + (5 * mazda_flat_span(safety.rt_torque_last, eps_hw_torque))) / 7,
    .driver_torque_multiplier = 15,
    .driver_torque_allowance = 15,
    .type = TorqueDriverLimited,
  };

  // CRZ_INFO.ACCEL_CMD uses 1/1024 m/s2 raw units after removing the offset: 2.0 and -3.5 m/s2.
  const LongitudinalLimits MAZDA_LONG_LIMITS = {
    .max_accel = 2048,
    .min_accel = -3584,
    .inactive_accel = 0,
  };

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
  // Check if msg is sent on the main BUS
  // steer cmd checks
  if (safety_setup.mazda_angle && msg_matches(msg, MAZDA_LKAS, MAZDA_MAIN)) {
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
  }

  if (!safety_setup.mazda_angle && msg_matches(msg, MAZDA_LKAS, MAZDA_MAIN)) {
    int desired_torque = from_offset(GET_BYTES_BE(msg, 0, 2) & 0xFFFU, 2048);

    const TorqueSteeringLimits *limits = &MAZDA_STEERING_LIMITS;
    if (safety_setup.mazda_eps_hw) {
      limits = &MAZDA_EPS_HW_STEERING_LIMITS;
    }
    if (steer_torque_cmd_checks(desired_torque, true, *limits)) {
      tx = false;
    }
    // never an angle frame: P+8 below the camera's BIT_1 is zero in every torque frame
    const uint32_t p8 = (((uint32_t)msg->data[3] & 0x3FU) << 6) | ((uint32_t)msg->data[4] >> 2);
    if ((p8 & 0x7FFU) != 0U) {
      tx = false;
    }
  }

  // Run after steering checks, which reset rate-limit state while disengaged.
  // (angle_release is only ever set for a 0x243 frame above: 0x440 stays the camera's whenever openpilot is not controlling)
  if ((msg_matches(msg, MAZDA_LKAS, MAZDA_MAIN) || msg_matches(msg, MAZDA_LKAS_HUD, MAZDA_MAIN)) && !mazda_openpilot_controlling() &&
      !angle_release) {
    tx = false;
  }

  // the counter of the 0x243 that reached the EPS, for the next frame's repeat check
  if (safety_setup.mazda_angle && msg_matches(msg, MAZDA_LKAS, MAZDA_MAIN) && tx) {
    safety.mazda_angle_tx_ctr = msg->data[0] >> 4;
    safety.mazda_angle_tx_ctr_seen = true;
  }

  // longitudinal replaces the radar's frames on both sides of the harness: MAZDA_LONG_TX_MSGS
  // admits them on the main and the camera bus only, and the same checks apply on both
  if (safety_setup.mazda_longitudinal && (msg->addr == MAZDA_CRZ_INFO)) {
    // Allow byte-exact stock standby patterns with the raw 8190 command sentinel.
    bool stock_standby = (msg->data[0] == 0x01U) && (msg->data[1] == 0xffU) &&
                         (msg->data[2] == 0xe3U) && (msg->data[3] == 0xffU) &&
                         ((msg->data[4] & 0xfbU) == 0xc0U) &&
                         ((msg->data[5] & 0x7fU) == 0x00U) &&
                         ((msg->data[6] & 0xf0U) == 0x00U) &&
                         (msg->data[7] == ((0xffU - ((msg->data[0] + msg->data[1] + msg->data[2] + msg->data[3] +
                                                     msg->data[4] + msg->data[5] + msg->data[6]) & 0xffU)) & 0xffU));

    // Assemble the 13-bit ACCEL_CMD unsigned for MISRA 10.1, then remove its 4096 offset.
    uint32_t accel_raw = (((uint32_t)msg->data[2] & 0x3U) << 11) | ((uint32_t)msg->data[3] << 3) | ((uint32_t)msg->data[4] >> 5);
    int desired_accel = (int)accel_raw - 4096;
    if (!stock_standby && longitudinal_accel_checks(desired_accel, MAZDA_LONG_LIMITS)) {
      tx = false;
    }

    // ACC_ACTIVE requires prior controls permission established from the physical SET edge.
    bool acc_active = GET_BIT(msg, 33U);
    if (!safety.controls_allowed && acc_active) {
      tx = false;
    }
  }

  if (safety_setup.mazda_longitudinal && (msg->addr == MAZDA_CRZ_CTRL)) {
    bool cruise_active = GET_BIT(msg, 3U);
    if (!safety.controls_allowed && cruise_active) {
      tx = false;
    }
  }

  bool radar_frame = (msg->addr == MAZDA_RADAR_STATIC) || ((msg->addr >= MAZDA_RADAR_TRACK_1) && (msg->addr <= MAZDA_RADAR_TRACK_6));
  if (safety_setup.mazda_longitudinal && radar_frame) {
    if (!mazda_radar_capture_msg_valid(msg)) {
      tx = false;
    }
  }

  if (safety_setup.mazda_longitudinal && msg_matches(msg, MAZDA_RADAR_UDS, MAZDA_MAIN)) {
    // Allow tester-present and default/programming session control only.
    bool tester_present = (msg->data[0] == 0x02U) && (msg->data[1] == 0x3eU) && (msg->data[2] == 0x80U);
    bool session_control = (msg->data[0] == 0x02U) && (msg->data[1] == 0x10U) &&
                           ((msg->data[2] == 0x01U) || (msg->data[2] == 0x02U));
    if (!tester_present && !session_control) {
      tx = false;
    }
  }

  // cruise buttons check
  if (msg_matches(msg, MAZDA_CRZ_BTNS, MAZDA_MAIN)) {
    // allow resume spamming while controls allowed, but
    // only allow cancel while controls not allowed
    bool cancel_cmd = (msg->data[0] == 0x1U);
    const bool mrcc_off_candidate = !GET_BIT(msg, 16U) && GET_BIT(msg, 15U);
    const bool mrcc_off_cmd = safety_setup.mazda_tja_button && safety.mazda_acc_armed && mazda_mrcc_off_msg_valid(msg);
    if (!safety.controls_allowed && !cancel_cmd && !mrcc_off_cmd) {
      tx = false;
    }
    // An MRCC-off-shaped frame is either the exact narrow exception or invalid; it cannot
    // borrow the normal cancel authorization as a composite command.
    if (mrcc_off_candidate && !mrcc_off_cmd) {
      tx = false;
    }
    // The TJA button is never pressed on the car's side: it would toggle MADS through the
    // rx hook and arm MRCC in the body.
    if (GET_BIT(msg, MAZDA_TJA_BUTTON_BIT)) {
      tx = false;
    }
  }

  return tx;
}

static bool mazda_fwd_hook(int bus_num, int addr) {
  bool block_msg = false;

  if (bus_num == MAZDA_CAM) {
    if (mazda_is_lka_addr(addr)) {
      block_msg = mazda_openpilot_controlling();
    }
  }

  return block_msg;
}

static safety_config mazda_init(uint16_t param) {
  static const CanMsg MAZDA_TX_MSGS[] = {
    {MAZDA_LKAS, 0, 8, .check_relay = true, .disable_static_blocking = true},
    {MAZDA_CRZ_BTNS, 0, 8, .check_relay = false},
    {MAZDA_LKAS_HUD, 0, 8, .check_relay = true, .disable_static_blocking = true},
  };

// Replaced-radar addresses omit relay checks because the radar remains live during boot and
// hand-back. carstate enforces single ownership instead.
  static const CanMsg MAZDA_LONG_TX_MSGS[] = {
    {MAZDA_LKAS, 0, 8, .check_relay = true, .disable_static_blocking = true},
    {MAZDA_CRZ_BTNS, 0, 8, .check_relay = false},
    {MAZDA_LKAS_HUD, 0, 8, .check_relay = true, .disable_static_blocking = true},
    {MAZDA_CRZ_INFO, 0, 8, .check_relay = false},
    {MAZDA_CRZ_CTRL, 0, 8, .check_relay = false},
    {MAZDA_RADAR_STATIC, 0, 8, .check_relay = false},
    {MAZDA_RADAR_TRACK_1, 0, 8, .check_relay = false},
    {MAZDA_RADAR_TRACK_2, 0, 8, .check_relay = false},
    {MAZDA_RADAR_TRACK_3, 0, 8, .check_relay = false},
    {MAZDA_RADAR_TRACK_4, 0, 8, .check_relay = false},
    {MAZDA_RADAR_TRACK_5, 0, 8, .check_relay = false},
    {MAZDA_RADAR_TRACK_6, 0, 8, .check_relay = false},
    {MAZDA_RADAR_UDS, 0, 8, .check_relay = false},
    {MAZDA_CRZ_INFO, MAZDA_CAM, 8, .check_relay = false},
    {MAZDA_CRZ_CTRL, MAZDA_CAM, 8, .check_relay = false},
    {MAZDA_RADAR_STATIC, MAZDA_CAM, 8, .check_relay = false},
    {MAZDA_RADAR_TRACK_1, MAZDA_CAM, 8, .check_relay = false},
    {MAZDA_RADAR_TRACK_2, MAZDA_CAM, 8, .check_relay = false},
    {MAZDA_RADAR_TRACK_3, MAZDA_CAM, 8, .check_relay = false},
    {MAZDA_RADAR_TRACK_4, MAZDA_CAM, 8, .check_relay = false},
    {MAZDA_RADAR_TRACK_5, MAZDA_CAM, 8, .check_relay = false},
    {MAZDA_RADAR_TRACK_6, MAZDA_CAM, 8, .check_relay = false},
  };

  static const RxCheck mazda_rx_checks[] = {
    {.msg = {{MAZDA_CRZ_CTRL,     0, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{MAZDA_CRZ_BTNS,     0, 8, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{MAZDA_STEER_TORQUE, 0, 8, 83U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{MAZDA_ENGINE_DATA,  0, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{MAZDA_PEDALS,       0, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
  };

  // The angle EPS adds the steering angle, which its checks measure against, and the wheel speeds (a second speed).
  static const RxCheck mazda_angle_rx_checks[] = {
    {.msg = {{MAZDA_CRZ_CTRL,     0, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{MAZDA_CRZ_BTNS,     0, 8, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{MAZDA_STEER_TORQUE, 0, 8, 83U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{MAZDA_ENGINE_DATA,  0, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{MAZDA_PEDALS,       0, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{MAZDA_STEER,        0, 8, 67U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{MAZDA_WHEEL_SPEEDS, 0, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
  };

  // CRZ_CTRL intentionally disappears after radar teardown.
  static const RxCheck mazda_long_rx_checks[] = {
    {.msg = {{MAZDA_CRZ_BTNS,     0, 8, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{MAZDA_STEER_TORQUE, 0, 8, 83U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{MAZDA_ENGINE_DATA,  0, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{MAZDA_PEDALS,       0, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
  };

  static const RxCheck mazda_long_angle_rx_checks[] = {
    {.msg = {{MAZDA_CRZ_BTNS,     0, 8, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{MAZDA_STEER_TORQUE, 0, 8, 83U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{MAZDA_ENGINE_DATA,  0, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{MAZDA_PEDALS,       0, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{MAZDA_STEER,        0, 8, 67U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{MAZDA_WHEEL_SPEEDS, 0, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
  };

  safety_setup.mazda_longitudinal = GET_FLAG(param, MAZDA_PARAM_LONGITUDINAL);
  safety_setup.mazda_eps_hw = GET_FLAG(param, MAZDA_PARAM_EPS_HW);
  safety_setup.mazda_tja_button = GET_FLAG(safety_setup.current_safety_param_sp, MAZDA_PARAM_SP_TJA_BUTTON);
  safety_setup.mazda_angle = GET_FLAG(param, MAZDA_PARAM_ANGLE);

  safety_config ret;
  if (safety_setup.mazda_angle) {
    ret = safety_setup.mazda_longitudinal ? BUILD_SAFETY_CFG(mazda_long_angle_rx_checks, MAZDA_LONG_TX_MSGS) :
                                            BUILD_SAFETY_CFG(mazda_angle_rx_checks, MAZDA_TX_MSGS);
  } else {
    ret = safety_setup.mazda_longitudinal ? BUILD_SAFETY_CFG(mazda_long_rx_checks, MAZDA_LONG_TX_MSGS) :
                                            BUILD_SAFETY_CFG(mazda_rx_checks, MAZDA_TX_MSGS);
  }
  return ret;
}

static const safety_hooks mazda_hooks = {
  .init = mazda_init,
  .rx = mazda_rx_hook,
  .tx = mazda_tx_hook,
  .fwd = mazda_fwd_hook,
  .rx_unchecked = mazda_angle_rx_unchecked,
};

#endif  // SAFETY_MODES_MAZDA_H
