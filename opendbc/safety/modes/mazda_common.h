#ifndef SAFETY_MODES_MAZDA_COMMON_H
#define SAFETY_MODES_MAZDA_COMMON_H

#include "opendbc/safety/declarations.h"

// What the Mazda mode (mazda.h) and its opt-in parts (mazda_angle.h, mazda_teardown.h, mazda_race.h) share.

// CAN msgs we care about
#define MAZDA_LKAS          0x243U
#define MAZDA_LKAS_HUD      0x440U
#define MAZDA_CRZ_INFO      0x21bU
#define MAZDA_CRZ_CTRL      0x21cU
#define MAZDA_CRZ_BTNS      0x09dU
#define MAZDA_STEER_TORQUE  0x240U
#define MAZDA_ENGINE_DATA   0x202U
#define MAZDA_PEDALS        0x165U

// CAN bus numbers
#define MAZDA_MAIN 0
#define MAZDA_CAM  2

// Safety param bits (MazdaSafetyFlags in opendbc/car/mazda/values.py).
// Radar-teardown longitudinal (mazda_teardown.h): the radar is silenced over UDS and openpilot replaces its frames on
// both sides of the harness. The other way to longitudinal from the radar race; with both bits set
// neither runs. 4 was the legacy EPS bit: not reused, so a stale car side cannot select a mode this
// firmware no longer has.
#define MAZDA_PARAM_LONG 1U
// The measured gen1 EPS envelope; the interface sets it on every Mazda it admits.
#define MAZDA_PARAM_EPS_HW 2U
// Radar-race longitudinal (mazda_race.h): the radar stays alive and the panda replaces its CRZ_INFO
// (mazda_race_build) by sending the next counter value ahead of it.
#define MAZDA_PARAM_RADAR_RACE 8U
// 16 selected the race's bus hold; the race always holds now (mazda_race_slot) and the bit is
// ignored.
// Parked calibration of the race (openpilot's raceprobed, the Radar race test in Developer settings): the
// race runs only while the radar's ACC is off and the car is stopped, where the PCM ignores the accel, and
// never holds the bus. No car interface sets it.
#define MAZDA_PARAM_RACE_PROBE 32U
// The angle EPS (mazda_angle.h, MazdaSafetyFlags.ANGLE): 0x243 carries M1 angle frames only.
#define MAZDA_PARAM_ANGLE 64U
// sunnypilot safety param: the TJA button is the MADS lateral switch
#define MAZDA_PARAM_SP_TJA_BUTTON 1U

// CRZ_INFO bits (GET_BIT numbering): ACC_ACTIVE, and the standstill bits the radar owns.
#define MAZDA_CRZ_INFO_ACC_ACTIVE_BIT 33U
#define MAZDA_CRZ_INFO_STOPPING_BIT 42U
#define MAZDA_CRZ_INFO_STOPPING_2_BIT 52U
#define MAZDA_CRZ_INFO_RESUME_BIT 54U

// CRZ_CTRL's CRZ_ACTIVE
#define MAZDA_CRZ_CTRL_ACTIVE_BIT 3U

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

// The rx checks' checksum and counter: only CRZ_INFO, under the race, checks them.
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

// The camera owns the LKAS addresses whenever openpilot is not steering. Lateral is its own
// axis under MADS (controls_allowed_lateral); with MADS off it follows cruise. Cruise alone must
// not claim them, or it silences the camera's own TJA/CTS while the dash shows nothing.
static bool mazda_openpilot_controlling(void) {
  return safety.controls_allowed_lateral || (safety.controls_allowed && !safety.m_mads_state.system_enabled);
}

#endif  // SAFETY_MODES_MAZDA_COMMON_H
