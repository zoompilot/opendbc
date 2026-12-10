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
#define MAZDA_PEDALS        0x165U

// CAN bus numbers
#define MAZDA_MAIN 0
#define MAZDA_CAM  2

// 1 was radar-teardown longitudinal and 4 the legacy EPS bit: neither is reused, so a stale car
// side cannot select a mode this firmware no longer has.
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
// CRZ_CTRL DISTANCE_SETTING (20|3@0+): 0 no bars, 1 four bars to 4 one bar
#define MAZDA_DISTANCE_SETTING_MASK 0x1CU
#define MAZDA_DISTANCE_SETTING_SHIFT 2U
#define MAZDA_DISTANCE_SETTING_MAX 4U

static uint8_t mazda_crz_ctrl_distance(const CANPacket_t *msg) {
  return (msg->data[2] & MAZDA_DISTANCE_SETTING_MASK) >> MAZDA_DISTANCE_SETTING_SHIFT;
}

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

// track msgs coming from OP so that we know what CAM msgs to drop and what to forward
static void mazda_rx_hook(const CANPacket_t *msg) {
  if (msg_matches(msg, MAZDA_ENGINE_DATA, MAZDA_MAIN)) {
    // sample speed: scale by 0.01 to get kph
    uint32_t speed = GET_BYTES_BE(msg, 2, 2);
    safety.vehicle_moving = speed > 10U;  // moving when speed > 0.1 kph
    UPDATE_VEHICLE_SPEED((float)speed * 0.01f * KPH_TO_MS);
  }

  if (msg_matches(msg, MAZDA_STEER_TORQUE, MAZDA_MAIN)) {
    int torque_driver_new = (int)msg->data[0] - 127;
    // update array of samples
    update_sample(&safety.torque_driver, torque_driver_new);
  }

  // enter controls on rising edge of ACC, exit controls on ACC off
  if (msg_matches(msg, MAZDA_CRZ_CTRL, MAZDA_MAIN)) {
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

  if (msg_matches(msg, MAZDA_ENGINE_DATA, MAZDA_MAIN)) {
    safety.gas_pressed = (msg->data[4] | (msg->data[5] & 0xF0U)) != 0U;
  }

  if (msg_matches(msg, MAZDA_PEDALS, MAZDA_MAIN)) {
    safety.brake_pressed = GET_BIT(msg, 4U);
    // The live MRCC arm from the body's own PEDALS bits, the sample mrcc_armed_raw reads, so the
    // MRCC-off exception opens on the frame the controller first sends (CRZ_CTRL lags it).
    safety.mazda_acc_armed = GET_BIT(msg, 2U) || GET_BIT(msg, 3U);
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

  bool tx = true;
  // Check if msg is sent on the main BUS
  // steer cmd checks
  if (msg_matches(msg, MAZDA_LKAS, MAZDA_MAIN)) {
    int desired_torque = from_offset(GET_BYTES_BE(msg, 0, 2) & 0xFFFU, 2048);

    const TorqueSteeringLimits *limits = &MAZDA_STEERING_LIMITS;
    if (safety_setup.mazda_eps_hw) {
      limits = &MAZDA_EPS_HW_STEERING_LIMITS;
    }
    if (steer_torque_cmd_checks(desired_torque, true, *limits)) {
      tx = false;
    }
  }

  // Run after steering checks, which reset rate-limit state while disengaged.
  if ((msg_matches(msg, MAZDA_LKAS, MAZDA_MAIN) || msg_matches(msg, MAZDA_LKAS_HUD, MAZDA_MAIN)) && !mazda_openpilot_controlling()) {
    tx = false;
  }

  // Radar race: openpilot's CRZ_INFO is only the accel request mazda_race_build splices into the
  // radar's own frame. The panda never sends it as is (the race slot holds it), and the splice
  // happens only while longitudinal is allowed.
  if (msg_matches(msg, MAZDA_CRZ_INFO, MAZDA_MAIN)) {
    const int accel = mazda_crz_info_accel(msg);
    // parked calibration: any request in range, since only frames the radar marks inactive race
    // (mazda_race_build), and the PCM executes none of those
    const bool probe = safety_setup.mazda_race_probe && !safety.vehicle_moving &&
                       !safety_max_limit_check(accel, MAZDA_LONG_LIMITS.max_accel, MAZDA_LONG_LIMITS.min_accel);
    if (!probe && longitudinal_accel_checks(accel, MAZDA_LONG_LIMITS)) {
      tx = false;
    }
  }

  // Radar race: openpilot's CRZ_CTRL is only the distance bars mazda_shadow_build puts into the
  // radar's own frame. The panda never sends it as is (the shadow slot keeps it), and nothing
  // else in it is used, so it needs no engagement.
  if (msg_matches(msg, MAZDA_CRZ_CTRL, MAZDA_MAIN) && (mazda_crz_ctrl_distance(msg) > MAZDA_DISTANCE_SETTING_MAX)) {
    tx = false;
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
// radar holds (STOPPING/RESUME), its accel stays too. The camera never sees these frames: the
// panda does not forward its own.
// Stopped and handing back, the race asks for no more than this: the PCM keeps its brake request
// set below 2 km/h only while the accel is under -0.5 m/s2 (PX2G FUN_092fdc34, cal 0x0903B760).
#define MAZDA_RACE_STOP_ACCEL (-614)  // -0.6 m/s2
// A radar request under openpilot's own floor goes through: stock ACC's hardest braking (it
// clamps at -3.0 above about 16 m/s and -3.8 below; 81 h of logs, 2026-12-09) and the radar's
// emergency braking, if that rides in this field (no log has one).
#define MAZDA_RACE_RADAR_BRAKE_ACCEL (-3584)  // -3.5 m/s2, MAZDA_LONG_LIMITS.min_accel
// The radar asks the body to hold a stop (STOPPING) only at a stop it planned itself. At one it did
// not, the body gives the stop up about 2.7 s in and the car drops out of cruise and creeps (route
// 98673c0899e64dff/00000189). So openpilot's request carries the standstill bits and they go into
// the race frame: STOPPING with a request that is not accelerating, or RESUME_UNLATCHING, the pulse
// that releases a hold the body took. Only this slow: stock's STOPPING is all under 2 km/h. Handing
// back at a standstill, the panda asks for the hold itself. A hold the radar asks for stays the
// radar's, bits and accel.
#define MAZDA_RACE_STOP_BITS_SPEED 833  // 3 km/h, in safety.vehicle_speed's mm/s

static bool mazda_race_build(const CANPacket_t *stock, const CANPacket_t *op, uint32_t op_age_us, CANPacket_t *out) {
  const bool radar_active = GET_BIT(stock, MAZDA_CRZ_INFO_ACC_ACTIVE_BIT);
  const bool radar_hold = GET_BIT(stock, MAZDA_CRZ_INFO_STOPPING_BIT) || GET_BIT(stock, MAZDA_CRZ_INFO_STOPPING_2_BIT) ||
                          GET_BIT(stock, MAZDA_CRZ_INFO_RESUME_BIT);
  const int op_accel = mazda_crz_info_accel(op);
  const bool op_valid = (op->addr == MAZDA_CRZ_INFO) && (GET_LEN(op) == 8U) && (GET_LEN(stock) == 8U) &&
                        !safety_max_limit_check(op_accel, MAZDA_LONG_LIMITS.max_accel, MAZDA_LONG_LIMITS.min_accel);
  const bool fresh = op_age_us < MAZDA_RACE_FRESH_US;
  // an older request only extends the race for a while moving, and for as long as it takes stopped
  const bool extends = (op_age_us < MAZDA_RACE_HOLD_US) || !safety.vehicle_moving;
  bool race = radar_active && get_longitudinal_allowed() && op_valid && (fresh || extends);
  if (safety_setup.mazda_race_probe) {
    // only where the PCM ignores the accel: parked with the radar's ACC off. openpilot's request
    // moves, so what the PCM echoes in 0x21F shows which frame it read and when it read none
    race = !radar_active && !safety.vehicle_moving && op_valid && fresh;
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
    if (radar_active && (radar_accel < MAZDA_RACE_RADAR_BRAKE_ACCEL)) {
      accel = safety_min_int(accel, radar_accel);
    }
    bool stopping = false;
    bool resume = false;
    if (!radar_hold && !safety_setup.mazda_race_probe && (safety.vehicle_speed.max < MAZDA_RACE_STOP_BITS_SPEED)) {
      if (fresh) {
        stopping = (GET_BIT(op, MAZDA_CRZ_INFO_STOPPING_BIT) || GET_BIT(op, MAZDA_CRZ_INFO_STOPPING_2_BIT)) && (accel <= 0);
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
    if (stopping) {
      out->data[5] |= 0x04U;  // STOPPING
      out->data[6] |= 0x10U;  // STOPPING_2
    }
    if (resume) {
      out->data[6] |= 0x40U;  // RESUME_UNLATCHING
    }
    out->data[7] = mazda_crz_info_checksum(out->data);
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

// The radar hears the wheel's distance buttons itself and puts its own setting in CRZ_CTRL, which
// the cluster draws as bars. Under the race that setting drives nothing: the gap is openpilot's
// personality. CRZ_CTRL has no counter or checksum, so the panda follows each of the radar's with
// a copy that differs only in DISTANCE_SETTING, openpilot's. The cluster takes both, and ours is
// the newest for all but a fraction of a millisecond in every 20. Only while the radar shows bars
// at all (MRCC main on) and openpilot keeps asking.
#define MAZDA_SHADOW_FRESH_US 1000000U

static bool mazda_shadow_build(const CANPacket_t *stock, const CANPacket_t *op, uint32_t op_age_us, CANPacket_t *out) {
  const bool valid = (stock->addr == MAZDA_CRZ_CTRL) && (op->addr == MAZDA_CRZ_CTRL) && (GET_LEN(stock) == 8U) && (GET_LEN(op) == 8U);
  const uint8_t radar_setting = mazda_crz_ctrl_distance(stock);
  const uint8_t op_setting = mazda_crz_ctrl_distance(op);
  const bool shadow = valid && safety_setup.mazda_radar_race && !safety_setup.mazda_race_probe && (op_age_us < MAZDA_SHADOW_FRESH_US) &&
                      (radar_setting != 0U) && (op_setting != 0U) && (op_setting <= MAZDA_DISTANCE_SETTING_MAX) &&
                      (op_setting != radar_setting);
  if (shadow) {
    *out = *stock;
    out->data[2] = (stock->data[2] & (uint8_t)~MAZDA_DISTANCE_SETTING_MASK) | (uint8_t)(op_setting << MAZDA_DISTANCE_SETTING_SHIFT);
  }
  return shadow;
}

static const ShadowSlot *mazda_shadow_slot(void) {
  static const ShadowSlot MAZDA_SHADOW_SLOT = {.addr = MAZDA_CRZ_CTRL, .bus = MAZDA_MAIN};
  return safety_setup.mazda_radar_race ? &MAZDA_SHADOW_SLOT : NULL;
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

#define MAZDA_COMMON_TX_MSGS \
  {MAZDA_LKAS, 0, 8, .check_relay = true, .disable_static_blocking = true}, \
  {MAZDA_CRZ_BTNS, 0, 8, .check_relay = false}, \
  {MAZDA_LKAS_HUD, 0, 8, .check_relay = true, .disable_static_blocking = true},

static safety_config mazda_init(uint16_t param) {
  static const CanMsg MAZDA_TX_MSGS[] = {
    MAZDA_COMMON_TX_MSGS
  };

  // The radar keeps sending its own CRZ_INFO and CRZ_CTRL, so no relay check.
  static const CanMsg MAZDA_RACE_TX_MSGS[] = {
    MAZDA_COMMON_TX_MSGS
    {MAZDA_CRZ_INFO, 0, 8, .check_relay = false},
    {MAZDA_CRZ_CTRL, 0, 8, .check_relay = false},
  };

  static const RxCheck mazda_rx_checks[] = {
    MAZDA_COMMON_RX_CHECKS
  };

  // The radar's own CRZ_INFO must stay alive and intact: it is the frame the race copies.
  static const RxCheck mazda_race_rx_checks[] = {
    MAZDA_COMMON_RX_CHECKS
    {.msg = {{MAZDA_CRZ_INFO,     0, 8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
  };

  safety_setup.mazda_radar_race = GET_FLAG(param, MAZDA_PARAM_RADAR_RACE);
  safety_setup.mazda_pcm_hold = GET_FLAG(param, MAZDA_PARAM_PCM_HOLD);
  safety_setup.mazda_race_probe = GET_FLAG(param, MAZDA_PARAM_RACE_PROBE);
  safety_setup.mazda_eps_hw = GET_FLAG(param, MAZDA_PARAM_EPS_HW);
  safety_setup.mazda_tja_button = GET_FLAG(safety_setup.current_safety_param_sp, MAZDA_PARAM_SP_TJA_BUTTON);

  safety_config ret = BUILD_SAFETY_CFG(mazda_rx_checks, MAZDA_TX_MSGS);
  if (safety_setup.mazda_radar_race) {
    ret = BUILD_SAFETY_CFG(mazda_race_rx_checks, MAZDA_RACE_TX_MSGS);
  }
  return ret;
}

static const safety_hooks mazda_hooks = {
  .init = mazda_init,
  .rx = mazda_rx_hook,
  .tx = mazda_tx_hook,
  .fwd = mazda_fwd_hook,
  .get_checksum = mazda_get_checksum,
  .compute_checksum = mazda_compute_checksum,
  .get_counter = mazda_get_counter,
  .race_slot = mazda_race_slot,
  .race_build = mazda_race_build,
  .shadow_slot = mazda_shadow_slot,
  .shadow_build = mazda_shadow_build,
};

#endif  // SAFETY_MODES_MAZDA_H
