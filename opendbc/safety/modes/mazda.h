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
#define MAZDA_STEER_TORQUE  0x240U
#define MAZDA_ENGINE_DATA   0x202U
// ENGINE_DATA PEDAL_GAS (raw 0-4095) is a press above MAZDA_GAS_PRESSED_ON and stays one down to
// MAZDA_GAS_PRESSED_HOLD, as GAS_PRESSED_ON/HOLD in opendbc/car/mazda/values.py. A foot resting on
// the pedal reads 4-20 and does not move the car; the lightest press that did read 52-84.
#define MAZDA_GAS_PRESSED_ON 32U
#define MAZDA_GAS_PRESSED_HOLD 16U
#define MAZDA_PEDALS        0x165U
#define MAZDA_STEER         0x082U  // steering angle sensor
#define MAZDA_WHEEL_SPEEDS  0x215U  // the angle configs' second speed source
#define MAZDA_ANGLE_FB      0x6B2U  // the angle EPS's feedback
#define MAZDA_ANGLE_STATUS  0x6B3U  // the angle EPS's layout, build and loop status, paged
// Radar teardown: the radar's static and track frames openpilot stands in for, and its UDS address
#define MAZDA_RADAR_STATIC  0x499U
#define MAZDA_RADAR_TRACK_1 0x361U
#define MAZDA_RADAR_TRACK_2 0x362U
#define MAZDA_RADAR_TRACK_3 0x363U
#define MAZDA_RADAR_TRACK_4 0x364U
#define MAZDA_RADAR_TRACK_5 0x365U
#define MAZDA_RADAR_TRACK_6 0x366U
#define MAZDA_RADAR_UDS     0x764U

// CAN bus numbers
#define MAZDA_MAIN 0
#define MAZDA_CAM  2

// Radar-teardown longitudinal: the radar is silenced over UDS and openpilot replaces its frames on
// both sides of the harness. The other way to longitudinal from the radar race; with both bits set
// neither runs. 4 was the legacy EPS bit: not reused, so a stale car side cannot select a mode this
// firmware no longer has.
#define MAZDA_PARAM_LONG 1U
// The measured gen1 EPS envelope; the interface sets it on every Mazda it admits.
#define MAZDA_PARAM_EPS_HW 2U
// Radar-race longitudinal: the radar stays alive and the panda replaces its CRZ_INFO
// (mazda_race_build) by sending the next counter value ahead of it.
#define MAZDA_PARAM_RADAR_RACE 8U
// The race holds the bus when a PCM read would fall between the radar's frame and ours
// (mazda_race_slot). The Mitsubishi PCM (PX2G) reads CRZ_INFO on its own 20 ms schedule and needs
// it; a Denso PCM checks every frame, and the hold costs it only bus time.
#define MAZDA_PARAM_PCM_HOLD 16U
// Parked calibration of the race (race_probe.py): the race runs only while the radar's ACC is off
// and the car is stopped, where the PCM ignores the accel, and the panda takes probe overrides.
#define MAZDA_PARAM_RACE_PROBE 32U
// The angle EPS (MazdaSafetyFlags.ANGLE): 0x243 carries M1 angle frames only.
#define MAZDA_PARAM_ANGLE 64U

// Radar teardown: keep SET/RES intent fresh until PEDALS reports engagement.
#define MAZDA_ENGAGE_BTN_WINDOW 10U
// Radar teardown: both PEDALS cruise bits low for this many samples is a main-off: values'
// MAIN_OFF_DEBOUNCE_SAMPLES, which carstate counts the same way.
#define MAZDA_MAIN_OFF_DEBOUNCE 10U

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
// Telemetry layout 4: 0x6B3 LAYOUT on every frame, BUILD and CAL_ID on page IDENT (spec revisions 2.5.3 and 2.6.x,
// mazda_angle_firmware_known)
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

// CRZ_INFO bits (GET_BIT numbering): ACC_ACTIVE, and the standstill bits the radar owns.
#define MAZDA_CRZ_INFO_ACC_ACTIVE_BIT 33U
#define MAZDA_CRZ_INFO_STOPPING_BIT 42U
#define MAZDA_CRZ_INFO_STOPPING_2_BIT 52U
#define MAZDA_CRZ_INFO_RESUME_BIT 54U

static bool mazda_mrcc_off_msg_valid(const CANPacket_t *msg) {
  // Exact active-low MRCC master tap. CTR occupies the variable bits in byte 3;
  // all other buttons and payload bits remain pinned. The TX whitelist pins the length.
  return (msg->data[0] == 0x00U) &&
         (msg->data[1] == 0x81U) && (msg->data[2] == 0xfeU) &&
         ((msg->data[3] & 0xc3U) == 0xc0U) && (msg->data[4] == 0x00U) &&
         (msg->data[5] == 0x00U) && (msg->data[6] == 0x00U) && (msg->data[7] == 0x00U);
}

// Radar teardown: replaced-radar frames must be one of the stock captures (mazdacan.py): every byte
// pinned, and on the tracks only the counter nibble in byte 7 free. The 0x499 static frame has one
// capture per radar generation; the controller picks the dialect.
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

// CRZ_INFO's checksum, as the radar computes it: 0xFF minus the byte sum, without the STOPPING and
// RESUME_UNLATCHING bits (mazdacan.crz_info_checksum).
// The PCM's rule (PW8G FUN_08ff774c): bits 40-43 and 54-55 are not summed.
static uint8_t mazda_crz_info_checksum(const uint8_t *dat) {
  uint32_t sum = 0U;
  for (int i = 0; i < 5; i++) {
    sum += dat[i];
  }
  sum += ((uint32_t)dat[5] & 0xF0U) + ((uint32_t)dat[6] & 0x3FU);
  return (uint8_t)(0xFFU - (sum & 0xFFU));
}

static uint32_t mazda_get_checksum(const CANPacket_t *msg) {
  return msg->data[7];
}

static uint32_t mazda_compute_checksum(const CANPacket_t *msg) {
  return mazda_crz_info_checksum(msg->data);
}

static uint8_t mazda_get_counter(const CANPacket_t *msg) {
  return msg->data[6] & 0x0FU;
}

// CRZ_INFO.ACCEL_CMD (13 bits at 17|13), less its 4096 offset: 1/1024 m/s2 units.
static int mazda_crz_info_accel(const CANPacket_t *msg) {
  uint32_t accel_raw = (GET_BYTES_BE(msg, 2, 3) >> 5) & 0x1FFFU;
  return (int)accel_raw - 4096;
}

// 2.0 and -3.5 m/s2
static const LongitudinalLimits MAZDA_LONG_LIMITS = {
  .max_accel = 2048,
  .min_accel = -3584,
  .inactive_accel = 0,
};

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

// The EPS firmwares DRIVE is allowed with, as (BUILD, CAL_ID) pairs from the IDENT page (car/mazda/angle.py FIRMWARES,
// the same pairs, checked by test). CAL_ID is the calibration block's CRC, so a pair pins the code and the tune; a listed
// CAL_ID on the other listed build, any other build or any other block is refused like a wrong build. 0x0A is revision
// 2.5.3; 0x0C is revision 2.6.x, which changes only the EPS's loop law and its calibration format (v8), not the wire.
#define MAZDA_ANGLE_CAL_ID_R5   0xF272U  // cal_target_r5, calibration v6
#define MAZDA_ANGLE_CAL_ID_R8N  0x7D80U  // cal_target_r8n, calibration v8 (the spec26 serialiser's, as the build reports)
#define MAZDA_ANGLE_CAL_ID_R8Q  0xDAA2U  // cal_target_r8q, calibration v8, revision 2.6.4's chosen tuning
// 0x0D is revision 2.7 (a trial image, 2026-12-10), calibration v9: the driver override moves into the EPS; the wire and
// everything this mode checks are unchanged. Its CAL_ID changes with every rebuild of the block: this line is the one to
// edit (car/mazda/angle.py CAL_ID_R9A with it). The swing study's A/B block is not listed until the firmware review
// clears it.
#define MAZDA_ANGLE_CAL_ID_R9A  0x1598U  // cal_target_r9a
// 0x10 is revision 2.8, calibration v12: the EPS checks itself (car/mazda/angle.py THIN_FIRMWARES); the wire and everything
// this mode checks are unchanged. These lines are its pair (car/mazda/angle.py BUILD_16 / CAL_ID_R9B, checked by test).
// Builds 0x0E and 0x0F (the 2.8 trials) never shipped and are not listed.
#define MAZDA_ANGLE_BUILD_16    0x10U
#define MAZDA_ANGLE_CAL_ID_R9B  0x13B7U  // cal_target_r9b, calibration v12
typedef struct {
  uint8_t build;
  uint16_t cal_id;
} MazdaAngleFirmware;

static bool mazda_angle_firmware_known(uint8_t build, uint16_t cal_id) {
  static const MazdaAngleFirmware MAZDA_ANGLE_FIRMWARES[] = {
    {0x0AU, MAZDA_ANGLE_CAL_ID_R5},   // revision 2.5.3
    {0x0CU, MAZDA_ANGLE_CAL_ID_R8N},  // revision 2.6.x
    {0x0CU, MAZDA_ANGLE_CAL_ID_R8Q},  // revision 2.6.4
    {0x0DU, MAZDA_ANGLE_CAL_ID_R9A},  // revision 2.7
    {MAZDA_ANGLE_BUILD_16, MAZDA_ANGLE_CAL_ID_R9B},  // revision 2.8
  };
  bool known = false;
  for (unsigned int i = 0U; i < (sizeof(MAZDA_ANGLE_FIRMWARES) / sizeof(MAZDA_ANGLE_FIRMWARES[0])); i++) {
    known = known || ((MAZDA_ANGLE_FIRMWARES[i].build == build) && (MAZDA_ANGLE_FIRMWARES[i].cal_id == cal_id));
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
      // LAYOUT on every frame, a page layout 4 has, a known (build, calibration) pair on IDENT, and a run that
      // starts on IDENT
      bool status_ok = (layout == MAZDA_ANGLE_LAYOUT) && (page <= MAZDA_ANGLE_PAGE_LAST);
      if (ident) {
        const uint16_t cal_id = (uint16_t)GET_BYTES_BE(msg, 5, 2);
        status_ok = status_ok && mazda_angle_firmware_known(msg->data[4], cal_id);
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
  if (msg_matches(msg, MAZDA_ENGINE_DATA, MAZDA_MAIN)) {
    // sample speed: scale by 0.01 to get kph. Also the speed carstate's eps_speed and the angle
    // limits read, and the EPS's own speed source.
    uint32_t speed = GET_BYTES_BE(msg, 2, 2);
    safety.vehicle_moving = speed > 10U;  // moving when speed > 0.1 kph
    UPDATE_VEHICLE_SPEED((float)speed * 0.01f * KPH_TO_MS);
    if (safety_setup.mazda_angle) {
      safety.mazda_angle_speed_ts = safety_ts;
      safety.mazda_angle_speed_seen = true;
    }
  }

  if (safety_setup.mazda_angle) {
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

  if (msg_matches(msg, MAZDA_STEER_TORQUE, MAZDA_MAIN)) {
    int torque_driver_new = (int)msg->data[0] - 127;
    // update array of samples
    update_sample(&safety.torque_driver, torque_driver_new);
  }

  // enter controls on rising edge of ACC, exit controls on ACC off. Under the radar teardown the
  // radar's CRZ_CTRL is gone and PEDALS carries cruise (below).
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
    if (safety_setup.mazda_longitudinal) {
      // the radar teardown keeps develop's reading: any pedal is a press
      safety.gas_pressed = (msg->data[4] | (msg->data[5] & 0xF0U)) != 0U;
    } else {
      const uint32_t gas = GET_BYTES_BE(msg, 4, 2) >> 4;
      safety.gas_pressed = safety.gas_pressed ? (gas >= MAZDA_GAS_PRESSED_HOLD) : (gas > MAZDA_GAS_PRESSED_ON);
    }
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
      // only steers MADS into rejected frames.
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

// The race runs while controls are allowed, through the driver's gas too. Only the PCM carries out
// the radar's command, and like stock MRCC it arbitrates a press itself: it drives the larger of
// the pedal's and the cruise demand, and while the pedal's is larger (or the pedal is past 90 %)
// it clears BRAKE_REQUEST, which it also never sets above 60 % pedal (PX2G FUN_092da3bc,
// FUN_092fdc34; PW8G FUN_0914e69a has the same calibrations). So the cruise command cannot brake
// against the driver. Stock keeps its command in through a press (route
// 98673c0899e64dff/0000019c t+60: pedal up to 1176, the PCM echoing the radar's -0.24 while the
// car gained 5 km/h). Dropping the race for the press instead handed the PCM to the radar and back
// on each flicker of a foot on the pedal, alternating two commands (route
// 7c735af5fce56485/00000260 t+320.9).
static bool mazda_race_allowed(void) {
  return safety.controls_allowed;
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

  // Radar race: openpilot's CRZ_INFO is only the accel request mazda_race_build splices into the
  // radar's own frame. The panda never sends it as is (the race slot holds it), and the splice
  // happens only while controls are allowed (mazda_race_allowed).
  if (!safety_setup.mazda_longitudinal && msg_matches(msg, MAZDA_CRZ_INFO, MAZDA_MAIN)) {
    const int accel = mazda_crz_info_accel(msg);
    // parked calibration: any request in range, since only frames the radar marks inactive race
    // (mazda_race_build), and the PCM executes none of those
    const bool probe = safety_setup.mazda_race_probe && !safety.vehicle_moving;
    const bool allowed = (mazda_race_allowed() || probe) &&
                         !safety_max_limit_check(accel, MAZDA_LONG_LIMITS.max_accel, MAZDA_LONG_LIMITS.min_accel);
    if (!allowed && (accel != MAZDA_LONG_LIMITS.inactive_accel)) {
      tx = false;
    }
  }

  // Radar teardown: longitudinal replaces the radar's frames on both sides of the harness. The
  // teardown TX list admits them on the main and the camera bus only, and the same checks apply on both.
  if (safety_setup.mazda_longitudinal && (msg->addr == MAZDA_CRZ_INFO)) {
    // Allow byte-exact stock standby patterns with the raw 8190 command sentinel.
    bool stock_standby = (msg->data[0] == 0x01U) && (msg->data[1] == 0xffU) &&
                         (msg->data[2] == 0xe3U) && (msg->data[3] == 0xffU) &&
                         ((msg->data[4] & 0xfbU) == 0xc0U) &&
                         ((msg->data[5] & 0x7fU) == 0x00U) &&
                         ((msg->data[6] & 0xf0U) == 0x00U) &&
                         (msg->data[7] == ((0xffU - ((msg->data[0] + msg->data[1] + msg->data[2] + msg->data[3] +
                                                     msg->data[4] + msg->data[5] + msg->data[6]) & 0xffU)) & 0xffU));
    if (!stock_standby && longitudinal_accel_checks(mazda_crz_info_accel(msg), MAZDA_LONG_LIMITS)) {
      tx = false;
    }

    // ACC_ACTIVE requires prior controls permission established from the physical SET edge.
    bool acc_active = GET_BIT(msg, MAZDA_CRZ_INFO_ACC_ACTIVE_BIT);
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

// openpilot's request races while younger than three radar periods. An older one only extends an
// unbroken race (the core offers no other): openpilot stopped sending, through a disengage, a fault
// or a stall, while the radar still controls. Letting the radar's own command through then would
// apply whatever it has drifted to while overruled: on a stop it never saw, that is an
// acceleration from standstill. So the PCM gets the lesser of openpilot's last request and the
// radar's, nothing positive at a standstill, until openpilot's cancel drops the radar out of ACC or
// the driver acts. Moving, that lasts at most a second; at a standstill, until then.
#define MAZDA_RACE_FRESH_US 60000U
#define MAZDA_RACE_HOLD_US 1000000U

// The radar's CRZ_INFO with openpilot's accel in it, sent 4 ms after the radar's frame with the
// counter the radar uses next. The PCM rejects a repeated counter (holding the last accepted
// value) and accepts any other, so the radar's next frame is the one it drops. Everything but the
// accel and openpilot's standstill bits (below) is the radar's: ACC_ACTIVE, status, and its own
// standstill bits, so a radar cancel or hold reaches the car one frame late at most. While the
// radar holds (STOPPING), its accel stays too. Its release pulse (RESUME_UNLATCHING) is kept, accel
// and all, only while openpilot's fresh request accelerates without asking to stop: that is the
// launch the pulse belongs to. The radar also pulses at a stop it did not plan when the body
// starts the hold openpilot asked for, with its own go accel; passed through, each pulse released
// the body and pushed the car on toward the stop (route 1542a9aa677a0bcb/000001b6, 2026-12-10).
// The camera never sees these frames: the panda does not forward its own.
// Stopped and handing back, the race asks for no more than this: the PCM keeps its brake request
// set below 2 km/h only while the accel is under -0.5 m/s2 (PX2G FUN_092fdc34, cal 0x0903B760).
#define MAZDA_RACE_STOP_ACCEL (-614)  // -0.6 m/s2
// A radar request under openpilot's own floor goes through: stock ACC's hardest braking (it
// clamps at -3.0 above about 16 m/s and -3.8 below; 81 h of logs, 2026-12-09). In an emergency
// (mazda_radar_frame_acc_only) any radar request harder than openpilot's goes through.
#define MAZDA_RACE_RADAR_BRAKE_ACCEL (-3584)  // -3.5 m/s2, MAZDA_LONG_LIMITS.min_accel
// Under the driver's gas the race brakes no harder than the radar asks for at that moment, and not
// at all while the radar does not brake: what the PCM gets is never more braking than stock MRCC
// would send through the same press. The PCM drops its brake request while the pedal wins
// (mazda_race_allowed): in 11 fleet drives on PX2G, PX2D, PXFG and PW8G, 4 of 3916 echoes under
// -0.5 m/s2 during a press had it set, each in the press's first 20 ms. This keeps any other PCM to
// stock's envelope too.
// The radar asks the body to hold a stop (STOPPING) only at a stop it planned itself. At one it did
// not, the body gives the stop up about 2.7 s in and the car drops out of cruise and creeps (route
// 98673c0899e64dff/00000189). So openpilot's request carries the standstill bits and they go into
// the race frame: STOPPING with a request that is not accelerating, or RESUME_UNLATCHING, the pulse
// that releases a hold the body took. Only this slow: stock's STOPPING is all under 2 km/h. Handing
// back at a standstill, the panda asks for the hold itself. A hold the radar asks for stays the
// radar's, bits and accel.
#define MAZDA_RACE_STOP_BITS_SPEED 833  // 3 km/h, in safety.vehicle_speed's mm/s

// The radar's CRZ_INFO carries cruise control and nothing else. On the Mazda 6 radar (GHP9-67Y10)
// its emergency braking rides in this frame, not in ACCEL_CMD: a deceleration level (7|6), two
// stage flags (20|3, 46|3) and an active flag (53), which the brake ECU reads directly (ADVICS
// GMD7-437AS) and the PCM does not. Its second accel field (1|13) idles at 0.0, and the flags the
// PCM hands braking off on (32) or ends cruise on (35, 36) are clear. Every ACC-active frame of
// the CX-5's radar in 81 h of logs and in the race's own drives matched (mazda_re
// radar/aeb_under_race_2026-12-11.md). Anything else is an emergency, and the race frame then
// keeps every byte of the radar's (mazda_race_build).
static bool mazda_radar_frame_acc_only(const CANPacket_t *stock) {
  return (stock->data[0] == 0x01U) &&            // 7|6 = 0, 1|13 high bits
         (stock->data[1] == 0xFFU) &&            // 1|13
         ((stock->data[2] & 0xFCU) == 0xE0U) &&  // 1|13 = 0.0, 20|3 = 0
         ((stock->data[4] & 0x19U) == 0U) &&     // bits 32, 35, 36
         ((stock->data[5] & 0x7AU) == 0U) &&     // bits 41, 43, 44-46 (42 is STOPPING)
         ((stock->data[6] & 0xA0U) == 0U);       // bits 53, 55 (52 STOPPING_2, 54 RESUME_UNLATCHING)
}

static bool mazda_race_build(const CANPacket_t *stock, const CANPacket_t *op, uint32_t op_age_us, CANPacket_t *out) {
  const bool radar_active = GET_BIT(stock, MAZDA_CRZ_INFO_ACC_ACTIVE_BIT);
  const int op_accel = mazda_crz_info_accel(op);
  const bool op_valid = (op->addr == MAZDA_CRZ_INFO) && (GET_LEN(op) == 8U) && (GET_LEN(stock) == 8U) &&
                        !safety_max_limit_check(op_accel, MAZDA_LONG_LIMITS.max_accel, MAZDA_LONG_LIMITS.min_accel);
  const bool fresh = op_age_us < MAZDA_RACE_FRESH_US;
  const bool op_stopping = GET_BIT(op, MAZDA_CRZ_INFO_STOPPING_BIT) || GET_BIT(op, MAZDA_CRZ_INFO_STOPPING_2_BIT);
  const bool radar_stop = GET_BIT(stock, MAZDA_CRZ_INFO_STOPPING_BIT) || GET_BIT(stock, MAZDA_CRZ_INFO_STOPPING_2_BIT);
  const bool radar_release = GET_BIT(stock, MAZDA_CRZ_INFO_RESUME_BIT) && fresh && !op_stopping && (op_accel > 0);
  // In an emergency the race frame is the radar's, with the harder of the two accels and the next
  // counter. Racing on rather than stepping aside matters: the brake ECU drops a frame whose counter
  // repeats the last one, so the radar's first frame after ours would be lost (20 ms).
  const bool emergency = !mazda_radar_frame_acc_only(stock);
  const bool radar_hold = (radar_stop || radar_release) && !emergency;
  // an older request only extends the race for a while moving, and for as long as it takes stopped
  // or the emergency lasts
  const bool extends = (op_age_us < MAZDA_RACE_HOLD_US) || !safety.vehicle_moving || emergency;
  bool race = radar_active && mazda_race_allowed() && op_valid && (fresh || extends);
  if (safety_setup.mazda_race_probe) {
    // only where the PCM ignores the accel: parked with the radar's ACC off. openpilot's request
    // moves, so what the PCM echoes in 0x21F shows which frame it read and when it read none
    race = !radar_active && !safety.vehicle_moving && op_valid && fresh && !emergency;
  }

  if (race) {
    const int radar_accel = mazda_crz_info_accel(stock);
    int accel = op_accel;
    if (!fresh) {
      accel = safety_min_int(op_accel, radar_accel);
      if (!safety.vehicle_moving) {
        accel = safety_min_int(accel, MAZDA_RACE_STOP_ACCEL);
      }
    }
    if (safety.gas_pressed_prev) {
      accel = safety_max_int(accel, safety_min_int(radar_accel, 0));
    }
    if (emergency || (radar_active && (radar_accel < MAZDA_RACE_RADAR_BRAKE_ACCEL))) {
      accel = safety_min_int(accel, radar_accel);
    }
    bool stopping = false;
    bool resume = false;
    // never a hold against the driver's gas, nor any bit of ours in an emergency
    if (!radar_hold && !emergency && !safety_setup.mazda_race_probe && !safety.gas_pressed_prev &&
        (safety.vehicle_speed.max < MAZDA_RACE_STOP_BITS_SPEED)) {
      if (fresh) {
        stopping = op_stopping && (accel <= 0);
        resume = GET_BIT(op, MAZDA_CRZ_INFO_RESUME_BIT) && !stopping;
      } else {
        stopping = !safety.vehicle_moving;
      }
    }
    const int accel_biased = accel + 4096;  // both inputs decode from 13 raw bits, so never negative
    const uint32_t accel_raw = (uint32_t)accel_biased;
    *out = *stock;
    out->returned = 0U;
    out->rejected = 0U;
    if (!radar_hold) {
      out->data[2] = (uint8_t)((stock->data[2] & 0xFCU) | ((accel_raw >> 11) & 0x03U));
      out->data[3] = (uint8_t)((accel_raw >> 3) & 0xFFU);
      out->data[4] = (uint8_t)((stock->data[4] & 0x1FU) | ((accel_raw << 5) & 0xE0U));
    }
    out->data[6] = (uint8_t)((stock->data[6] & 0xF0U) | ((mazda_get_counter(stock) + 1U) & 0x0FU));
    if (!radar_hold && !emergency) {
      out->data[6] = (uint8_t)(out->data[6] & 0xBFU);  // a release pulse that is not the radar's to send
    }
    if (stopping) {
      out->data[5] |= 0x04U;  // STOPPING
      out->data[6] |= 0x10U;  // STOPPING_2
    }
    if (resume) {
      out->data[6] |= 0x40U;  // RESUME_UNLATCHING
    }
    if (emergency) {
      // The radar's own checksum, moved by exactly what changed (the accel bytes and the counter):
      // emergency bits the checksum function was never verified on keep whatever sum the radar gave
      // them, so a receiver that takes the radar's frame takes this one.
      const uint32_t was = (uint32_t)stock->data[2] + (uint32_t)stock->data[3] + (uint32_t)stock->data[4] +
                           ((uint32_t)stock->data[6] & 0x0FU);
      const uint32_t now = (uint32_t)out->data[2] + (uint32_t)out->data[3] + (uint32_t)out->data[4] +
                           ((uint32_t)out->data[6] & 0x0FU);
      out->data[7] = (uint8_t)(((uint32_t)stock->data[7] + was - now) & 0xFFU);
    } else {
      out->data[7] = mazda_crz_info_checksum(out->data);
    }
  }
  return race;
}

// The PX2G reads CRZ_INFO every 20 ms, on the tick of its 1 ms timer that ends a main-loop wait.
// Its 5 ms CAN transmit interrupt runs on the same clock and sends a burst every 20 ms that
// ENGINE_DATA 0xFD starts: 0xFD, 0xFE, 0x130, 0x165, 0x167, 0x200, 0x202 (and 0x166 every 5th), all
// below CRZ_INFO, about 1.9 ms on the bus. 0xFD starts q ms after the read's tick, plus the
// interrupt's latency (0.1-0.25 ms); q is 4, 9, 14 or 19, set by how long the first main-loop pass
// takes at power-up. On the car q has always been 19: the read is 1 ms into the burst, which keeps
// the radar's frame off the bus across it. The hold covers the one case left, the radar's frame
// getting in just ahead of 0xFD (mazda_re modules/pcm/px2g/oncar_2026-12-09). Another q would show
// as echoes the race monitor in carstate counts as missed.
#define MAZDA_RACE_PERIOD_US 20000U
#define MAZDA_PCM_BEACON 0xfdU
// The hold frame's ID: base 0x21A beats the radar's 0x21B in arbitration; an extended ID is
// accepted by no ECU on this bus (none sends or filters one).
#define MAZDA_RACE_HOLD_ADDR (0x21aUL << 18)

// hold_gap_us: our frame ends 430 us after the radar's, and one more frame can get between them
#define MAZDA_RACE_SLOT_CFG(hold, probe_on) { \
  .addr = MAZDA_CRZ_INFO, .bus = MAZDA_MAIN, .delay_us = 0U, .max_age_us = MAZDA_RACE_FRESH_US, \
  .period_us = (hold) ? MAZDA_RACE_PERIOD_US : 0U, .beacon_addr = MAZDA_PCM_BEACON, \
  .hold_addr = MAZDA_RACE_HOLD_ADDR, .hold_gap_us = 800U, .hold_after_us = 400U, .hold_lead_us = 200U, \
  .probe = (probe_on), \
}

static const RaceSlot *mazda_race_slot(void) {
  // Send right after the radar's frame (delay 0). Denso PCMs (PW8G) check every frame and drop
  // the radar's next one as a repeat, so any delay up to ~12 ms wins. The Mitsubishi PX2G copies
  // each frame into one buffer in its CAN interrupt and reads it once per cycle, so the radar's frame
  // wins a read that lands between it and ours; on it the panda holds the bus (above).
  // Past MAZDA_RACE_FRESH_US openpilot's request only hands back (mazda_race_build).
  static const RaceSlot MAZDA_RACE_SLOTS[4] = {
    MAZDA_RACE_SLOT_CFG(false, false),
    MAZDA_RACE_SLOT_CFG(true, false),
    MAZDA_RACE_SLOT_CFG(false, true),
    MAZDA_RACE_SLOT_CFG(true, true),
  };
  const RaceSlot *slot = NULL;
  if (safety_setup.mazda_radar_race) {
    slot = &MAZDA_RACE_SLOTS[(safety_setup.mazda_pcm_hold ? 1U : 0U) + (safety_setup.mazda_race_probe ? 2U : 0U)];
  }
  return slot;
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

#define MAZDA_COMMON_RX_CHECKS \
  {.msg = {{MAZDA_CRZ_CTRL,     0, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \
  {.msg = {{MAZDA_CRZ_BTNS,     0, 8, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \
  {.msg = {{MAZDA_STEER_TORQUE, 0, 8, 83U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \
  {.msg = {{MAZDA_ENGINE_DATA,  0, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \
  {.msg = {{MAZDA_PEDALS,       0, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},

// Radar teardown: everything but CRZ_CTRL, which intentionally disappears after the teardown.
#define MAZDA_LONG_RX_CHECKS \
  {.msg = {{MAZDA_CRZ_BTNS,     0, 8, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \
  {.msg = {{MAZDA_STEER_TORQUE, 0, 8, 83U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \
  {.msg = {{MAZDA_ENGINE_DATA,  0, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \
  {.msg = {{MAZDA_PEDALS,       0, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},

#define MAZDA_RACE_RX_CHECKS \
  {.msg = {{MAZDA_CRZ_INFO,     0, 8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},

#define MAZDA_ANGLE_RX_CHECKS \
  {.msg = {{MAZDA_STEER,        0, 8, 67U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \
  {.msg = {{MAZDA_WHEEL_SPEEDS, 0, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},

#define MAZDA_COMMON_TX_MSGS \
  {MAZDA_LKAS, 0, 8, .check_relay = true, .disable_static_blocking = true}, \
  {MAZDA_CRZ_BTNS, 0, 8, .check_relay = false}, \
  {MAZDA_LKAS_HUD, 0, 8, .check_relay = true, .disable_static_blocking = true},

static safety_config mazda_init(uint16_t param) {
  static const CanMsg MAZDA_TX_MSGS[] = {
    MAZDA_COMMON_TX_MSGS
  };

  // The radar keeps sending its own CRZ_INFO, so no relay check.
  static const CanMsg MAZDA_RACE_TX_MSGS[] = {
    MAZDA_COMMON_TX_MSGS
    {MAZDA_CRZ_INFO, 0, 8, .check_relay = false},
  };

  // Radar teardown: replaced-radar addresses omit relay checks because the radar remains live
  // during boot and hand-back. carstate enforces single ownership instead.
  static const CanMsg MAZDA_LONG_TX_MSGS[] = {
    MAZDA_COMMON_TX_MSGS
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
    MAZDA_COMMON_RX_CHECKS
  };

  static const RxCheck mazda_long_rx_checks[] = {
    MAZDA_LONG_RX_CHECKS
  };

  static const RxCheck mazda_long_angle_rx_checks[] = {
    MAZDA_LONG_RX_CHECKS
    MAZDA_ANGLE_RX_CHECKS
  };

  // The radar's own CRZ_INFO must stay alive and intact: it is the frame the race copies.
  static const RxCheck mazda_race_rx_checks[] = {
    MAZDA_COMMON_RX_CHECKS
    MAZDA_RACE_RX_CHECKS
  };

  // The angle EPS adds the steering angle, which its checks measure against, and the wheel speeds (a second speed).
  static const RxCheck mazda_angle_rx_checks[] = {
    MAZDA_COMMON_RX_CHECKS
    MAZDA_ANGLE_RX_CHECKS
  };

  static const RxCheck mazda_race_angle_rx_checks[] = {
    MAZDA_COMMON_RX_CHECKS
    MAZDA_RACE_RX_CHECKS
    MAZDA_ANGLE_RX_CHECKS
  };

  // the two longitudinal modes exclude each other: with both bits set neither runs
  const bool radar_race = GET_FLAG(param, MAZDA_PARAM_RADAR_RACE);
  const bool longitudinal = GET_FLAG(param, MAZDA_PARAM_LONG);
  safety_setup.mazda_radar_race = radar_race && !longitudinal;
  safety_setup.mazda_longitudinal = longitudinal && !radar_race;
  safety_setup.mazda_pcm_hold = GET_FLAG(param, MAZDA_PARAM_PCM_HOLD);
  safety_setup.mazda_race_probe = GET_FLAG(param, MAZDA_PARAM_RACE_PROBE);
  safety_setup.mazda_eps_hw = GET_FLAG(param, MAZDA_PARAM_EPS_HW);
  safety_setup.mazda_tja_button = GET_FLAG(safety_setup.current_safety_param_sp, MAZDA_PARAM_SP_TJA_BUTTON);
  safety_setup.mazda_angle = GET_FLAG(param, MAZDA_PARAM_ANGLE);

  safety_config ret = BUILD_SAFETY_CFG(mazda_rx_checks, MAZDA_TX_MSGS);
  if (safety_setup.mazda_longitudinal && safety_setup.mazda_angle) {
    ret = BUILD_SAFETY_CFG(mazda_long_angle_rx_checks, MAZDA_LONG_TX_MSGS);
  } else if (safety_setup.mazda_longitudinal) {
    ret = BUILD_SAFETY_CFG(mazda_long_rx_checks, MAZDA_LONG_TX_MSGS);
  } else if (safety_setup.mazda_radar_race && safety_setup.mazda_angle) {
    ret = BUILD_SAFETY_CFG(mazda_race_angle_rx_checks, MAZDA_RACE_TX_MSGS);
  } else if (safety_setup.mazda_radar_race) {
    ret = BUILD_SAFETY_CFG(mazda_race_rx_checks, MAZDA_RACE_TX_MSGS);
  } else if (safety_setup.mazda_angle) {
    ret = BUILD_SAFETY_CFG(mazda_angle_rx_checks, MAZDA_TX_MSGS);
  } else {
  }
  return ret;
}

static const safety_hooks mazda_hooks = {
  .init = mazda_init,
  .rx = mazda_rx_hook,
  .tx = mazda_tx_hook,
  .fwd = mazda_fwd_hook,
  .rx_unchecked = mazda_angle_rx_unchecked,
  .get_checksum = mazda_get_checksum,
  .compute_checksum = mazda_compute_checksum,
  .get_counter = mazda_get_counter,
  .race_slot = mazda_race_slot,
  .race_build = mazda_race_build,
};

#endif  // SAFETY_MODES_MAZDA_H
