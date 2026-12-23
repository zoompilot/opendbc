#ifndef SAFETY_IGNITION_H
#define SAFETY_IGNITION_H

#include <stdbool.h>
#include <stdint.h>

#include "opendbc/safety/can.h"
#include "opendbc/safety/helpers.h"

// read and reset by panda's firmware
extern bool ignition_can;
extern uint32_t ignition_can_cnt;
// The car's own frames say it is not driving: an explicit key-off, or (Mazda) ON with the engine never
// started. Not a timeout. Panda reports the ignition line off while it holds (Mazda's line stays high ~30 s
// after key-off, and comes up in ON mode). Only a frame clears it, so a CAN gap mid-drive leaves it clear
// and the line holds the drive; nothing persists across a panda reboot.
extern bool ignition_can_off;
void ignition_can_reset(void);
void ignition_can_hook(const CANPacket_t *msg);

// the counters are at most 4 bits, so this marks that no previous counter was seen
#define IGNITION_NO_COUNTER 0xFFU

bool ignition_can = false;
uint32_t ignition_can_cnt = 0U;
bool ignition_can_off = false;

// previous message counter per ignition message, IGNITION_NO_COUNTER if none was seen yet
static uint8_t prev_counter_rivian = IGNITION_NO_COUNTER;
static uint8_t prev_counter_tesla = IGNITION_NO_COUNTER;
static uint8_t prev_counter_vw_meb = IGNITION_NO_COUNTER;
static uint8_t prev_counter_psa[3] = {IGNITION_NO_COUNTER, IGNITION_NO_COUNTER, IGNITION_NO_COUNTER};

// Mazda: START without the brake puts 0x9E in the run state with the engine off. Ignition is on only once
// the engine has turned since 0x9E entered the run state, and stays on until it leaves it, so i-stop and
// a stall keep the drive. ENGINE_DATA RPM reads ~0.75 with the engine off and idles at 540+.
#define MAZDA_ENGINE_RAN_RPM_RAW 1600U  // 400 rpm at 0.25 rpm/bit: above cranking, below idle
typedef enum {
  MAZDA_ENGINE_UNKNOWN,  // nothing read since a reset: a panda reboot mid-drive, so the line holds
  MAZDA_ENGINE_NOT_RAN,  // 0x9E was outside the run state, or ENGINE_DATA has stayed under the threshold since
  MAZDA_ENGINE_RAN       // ENGINE_DATA passed MAZDA_ENGINE_RAN_RPM_RAW in this run state
} MazdaEngine;
static bool mazda_ign_run = false;  // the last 0x9E was in the run state
static MazdaEngine mazda_engine = MAZDA_ENGINE_UNKNOWN;

static void mazda_ignition_update(void) {
  ignition_can = mazda_ign_run && (mazda_engine == MAZDA_ENGINE_RAN);
  ignition_can_off = !mazda_ign_run || (mazda_engine == MAZDA_ENGINE_NOT_RAN);
}

void ignition_can_reset(void) {
  ignition_can = false;
  ignition_can_cnt = 0U;
  ignition_can_off = false;
  mazda_ign_run = false;
  mazda_engine = MAZDA_ENGINE_UNKNOWN;
  prev_counter_rivian = IGNITION_NO_COUNTER;
  prev_counter_tesla = IGNITION_NO_COUNTER;
  prev_counter_vw_meb = IGNITION_NO_COUNTER;
  for (int i = 0; i < 3; i++) {
    prev_counter_psa[i] = IGNITION_NO_COUNTER;
  }
}

void ignition_can_hook(const CANPacket_t *msg) {
  // GM exception
  if (msg_matches(msg, 0x1F1U, 0U, 8U)) {
    // SystemPowerMode (2=Run, 3=Crank Request)
    ignition_can = GET_BIT(msg, 1U);
    ignition_can_cnt = 0U;
  }

  // Rivian R1S/T GEN1 exception
  if (msg_matches(msg, 0x152U, 0U, 8U)) {
    // 0x152 overlaps with Subaru pre-global which has this bit as the high beam
    uint8_t counter = msg->data[1] & 0xFU;  // max is only 14

    if ((prev_counter_rivian != IGNITION_NO_COUNTER) && (counter == ((prev_counter_rivian + 1U) % 15U))) {
      // VDM_OutputSignals->VDM_EpasPowerMode
      ignition_can = ((msg->data[7] >> 4U) & 0x3U) == 1U;  // VDM_EpasPowerMode_Drive_On=1
      ignition_can_cnt = 0U;
    }
    prev_counter_rivian = counter;
  }

  // Tesla Model 3/Y exception
  if (msg_matches(msg, 0x221U, 0U, 8U)) {
    // 0x221 overlaps with Rivian which has random data on byte 0
    uint8_t counter = msg->data[6] >> 4;

    if ((prev_counter_tesla != IGNITION_NO_COUNTER) && (counter == ((prev_counter_tesla + 1U) % 16U))) {
      // VCFRONT_LVPowerState->VCFRONT_vehiclePowerState
      uint8_t power_state = (msg->data[0] >> 5U) & 0x3U;
      ignition_can = power_state == 0x3U;  // VEHICLE_POWER_STATE_DRIVE=3
      ignition_can_cnt = 0U;
    }
    prev_counter_tesla = counter;
  }

  // Mazda exception
  if (msg_matches(msg, 0x9EU, 0U, 8U)) {
    mazda_ign_run = (msg->data[0] >> 5) == 0x6U;
    if (!mazda_ign_run) {
      // the next run state starts with the engine not yet run: no wait for ENGINE_DATA, which only starts
      // once the PCM wakes, so the line stays masked from START until the engine fires
      mazda_engine = MAZDA_ENGINE_NOT_RAN;
    }
    mazda_ignition_update();
    ignition_can_cnt = 0U;
  }

  // Mazda ENGINE_DATA, read only in the run state: a spin-down after key-off must not count for the next start
  if (msg_matches(msg, 0x202U, 0U, 8U) && mazda_ign_run) {
    uint32_t rpm_raw = ((uint32_t)msg->data[0] << 8) | msg->data[1];
    if (rpm_raw > MAZDA_ENGINE_RAN_RPM_RAW) {
      mazda_engine = MAZDA_ENGINE_RAN;
    } else if (mazda_engine == MAZDA_ENGINE_UNKNOWN) {
      mazda_engine = MAZDA_ENGINE_NOT_RAN;
    } else {
      // RAN stays through i-stop and a stall; NOT_RAN stays until the engine fires
    }
    mazda_ignition_update();
  }

  // Volkswagen MEB exception
  if (msg_matches(msg, 0x3C0U, 0U, 4U)) {
    uint8_t counter = msg->data[1] & 0xFU;

    if ((prev_counter_vw_meb != IGNITION_NO_COUNTER) && (counter == ((prev_counter_vw_meb + 1U) % 16U))) {
      // Klemmen_Status_01->ZAS_Kl_15
      ignition_can = GET_BIT(msg, 17U);
      ignition_can_cnt = 0U;
    }
    prev_counter_vw_meb = counter;
  }

  // PSA exception, the BSI is on bus 2 and only reaches bus 0 while the relay is open
  if (msg_matches(msg, 0x432U, 0U, 8U) || msg_matches(msg, 0x432U, 2U, 8U)) {
    uint8_t counter = msg->data[1] & 0xFU;

    if ((prev_counter_psa[msg->bus] != IGNITION_NO_COUNTER) && (counter == ((prev_counter_psa[msg->bus] + 1U) % 16U))) {
      // IS_DAT_BSI_432->ETAT_PRINCIP_SEV (0=stop, 1=ignition on, 2=cranking)
      ignition_can = (msg->data[6] & 0x3U) != 0U;
      ignition_can_cnt = 0U;
    }
    prev_counter_psa[msg->bus] = counter;
  }
}

#endif  // SAFETY_IGNITION_H
