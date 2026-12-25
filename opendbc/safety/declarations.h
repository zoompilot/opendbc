#ifndef SAFETY_DECLARATIONS_H
#define SAFETY_DECLARATIONS_H

#include <stdint.h>
#include <stdbool.h>

#include "opendbc/safety/can.h"
#include "opendbc/safety/sunnypilot/mads_declarations.h"

// from cereal.car.CarParams.SafetyModel
#define SAFETY_SILENT 0U
#define SAFETY_HONDA_NIDEC 1U
#define SAFETY_TOYOTA 2U
#define SAFETY_ELM327 3U
#define SAFETY_GM 4U
//#define SAFETY_HONDA_BOSCH_GIRAFFE 5U  // deprecated
#define SAFETY_FORD 6U
#define SAFETY_HYUNDAI 8U
#define SAFETY_CHRYSLER 9U
#define SAFETY_TESLA 10U
#define SAFETY_SUBARU 11U
#define SAFETY_MAZDA 13U
#define SAFETY_NISSAN 14U
#define SAFETY_VOLKSWAGEN_MQB 15U
#define SAFETY_ALLOUTPUT 17U
//#define SAFETY_GM_ASCM 18U  // deprecated
#define SAFETY_NOOUTPUT 19U
#define SAFETY_HONDA_BOSCH 20U
#define SAFETY_HYUNDAI_LEGACY 23U
//#define SAFETY_HYUNDAI_COMMUNITY 24U  // deprecated
//#define SAFETY_FAW 26U  // deprecated
#define SAFETY_BODY 27U
#define SAFETY_HYUNDAI_CANFD 28U
#define SAFETY_RIVIAN 33U
#define SAFETY_VOLKSWAGEN_MEB 34U

// Safety modes available only in debug builds
#ifdef ALLOW_DEBUG
#define SAFETY_VOLKSWAGEN_PQ 21U
#define SAFETY_SUBARU_PREGLOBAL 22U
#define SAFETY_VOLKSWAGEN_MLB 25U
#define SAFETY_CHRYSLER_CUSW 30U
#define SAFETY_PSA 31U
#define SAFETY_BYD 35U
#define SAFETY_MG 38U
#endif

#define GET_FLAG(value, mask) (((value) & (mask)) == (mask))

// length of an RX check array; fails to compile if it has more checks than rx_status can track:
// the array size is then negative ("size of unnamed array is negative"), which every compiler must diagnose
#define RX_CHECKS_LEN(rx) (((int)sizeof((rx)) / (int)sizeof((rx)[0])) + \
                           (0 * (int)sizeof(char[(2 * ((int)MAX_RX_CHECKS - ((int)sizeof((rx)) / (int)sizeof((rx)[0])))) + 1])))
#define BUILD_SAFETY_CFG(rx, tx) ((safety_config){(rx), RX_CHECKS_LEN(rx), \
                                                  (tx), SAFETY_ARRAY_LEN(tx), \
                                                  false})
#define SET_RX_CHECKS(rx, config) \
  do { \
    (config).rx_checks = (rx); \
    (config).rx_checks_len = RX_CHECKS_LEN(rx); \
    (config).disable_forwarding = false; \
  } while (false);

#define SET_TX_MSGS(tx, config) \
  do { \
    (config).tx_msgs = (tx); \
    (config).tx_msgs_len = SAFETY_ARRAY_LEN(tx); \
    (config).disable_forwarding = false; \
  } while (false);

#define UPDATE_VEHICLE_SPEED(val_ms) (update_sample(&safety.vehicle_speed, ROUND((val_ms) * VEHICLE_SPEED_FACTOR)))
#define UPDATE_VEHICLE_SPEED_2(val_ms) (update_sample(&safety.vehicle_speed_2, ROUND((val_ms) * VEHICLE_SPEED_FACTOR)))

#define MAX_ADDR_CHECK_MSGS 3U
// max number of RX checks in a safety config; their dynamic state is shared by all safety modes
#define MAX_RX_CHECKS 12U
#define MAX_SAMPLE_VALS 6
// used to represent floating point vehicle speed in a sample_t
#define VEHICLE_SPEED_FACTOR 1000.0f
#define MAX_RT_INTERVAL 250000U

// Conversions
#define KPH_TO_MS (1.0f / 3.6f)

// sample struct that keeps 6 samples in memory
struct sample_t {
  int values[MAX_SAMPLE_VALS];
  int min;
  int max;
};

// safety code requires floats
struct lookup_t {
  float x[3];
  float y[3];
};

typedef struct {
  uint32_t addr;
  uint8_t bus;
  uint8_t len;
  bool check_relay;              // if true, trigger relay malfunction if existence on destination bus and block forwarding to destination bus
  bool disable_static_blocking;  // if true, static blocking is disabled so safety mode can dynamically handle it (e.g. selective AEB pass-through)
} CanMsg;

typedef enum {
  TorqueMotorLimited,   // torque steering command, limited by EPS output torque
  TorqueDriverLimited,  // torque steering command, limited by driver's input torque
} SteeringControlType;

typedef struct {
  // torque cmd limits
  const int max_torque;  // this upper limit is always enforced
  const bool dynamic_max_torque;  // use max_torque_lookup to apply torque limit based on speed
  const struct lookup_t max_torque_lookup;

  const int max_rate_up;
  const int max_rate_down;
  const int max_rt_delta;  // max change in torque per 250ms interval (MAX_RT_INTERVAL)

  const SteeringControlType type;

  // driver torque limits
  const int driver_torque_allowance;
  const int driver_torque_multiplier;

  // motor torque limits
  const int max_torque_error;

  // safety around steer req bit
  const int min_valid_request_frames;
  const int max_invalid_request_frames;
  const uint32_t min_valid_request_rt_interval;
  const bool has_steer_req_tolerance;
} TorqueSteeringLimits;

typedef struct {
  // angle cmd limits
  const int max_angle;

  const float angle_deg_to_can;
  const struct lookup_t angle_rate_up_lookup;
  const struct lookup_t angle_rate_down_lookup;
  const uint32_t frequency;              // Hz
} AngleSteeringLimits;

typedef struct {
  // curvature cmd limits
  const int max_curvature;               // rad/m * curvature_to_can
  const float curvature_to_can;          // CAN units per rad/m
  const uint32_t frequency;              // Hz
  const int max_curvature_error;         // rad/m * curvature_to_can, max deviation from measured curvature (0 disables)
  const float curvature_error_min_speed; // min speed for the curvature error check [m/s]
  const int max_steer_power;             // max steer power if EPS supports it (0 disables)
} CurvatureSteeringLimits;

// parameters for lateral accel/jerk angle limiting using a simple vehicle model
typedef struct {
  const float slip_factor;
  const float steer_ratio;
  const float wheelbase;
} AngleSteeringParams;

typedef struct {
  // acceleration cmd limits
  const int max_accel;
  const int min_accel;
  const int inactive_accel;

  // gas & brake cmd limits
  // inactive and min gas are 0 on most safety modes
  const int max_gas;
  const int min_gas;
  const int inactive_gas;
  const int max_brake;

  // transmission rpm limits
  const int max_transmission_rpm;
  const int min_transmission_rpm;
  const int inactive_transmission_rpm;

  // speed cmd limits
  const int inactive_speed;
} LongitudinalLimits;

typedef struct {
  const unsigned int addr : 29;
  const unsigned int bus : 3;
  const unsigned int len : 7;
  const unsigned int frequency : 7;   // expected frequency of the message [Hz], at least 10
  const bool ignore_checksum : 1;     // checksum check is not performed when set to true
  const bool ignore_counter : 1;      // counter check is not performed when set to true
  const unsigned int max_counter : 8; // maximum value of the counter, nonzero exactly when the counter is checked
  const bool ignore_quality_flag : 1; // true if quality flag check is skipped
  const bool ignore_frequency_check : 1; // true if the 10Hz minimum is skipped, lag threshold scales with frequency
} CanMsgCheck;

// dynamic state of an RX check, reset on safety mode init
typedef struct {
  uint32_t last_timestamp;           // micro-s
  int wrong_counters;                // counter of wrong counters, saturated between 0 and MAX_WRONG_COUNTERS
  uint8_t index;                     // if multiple messages are allowed to be checked, this stores the index of the first one seen. only msg[msg_index] will be used
  uint8_t last_counter;              // last counter value
  bool msg_seen;
  bool valid_checksum;               // true if and only if checksum check is passed
  bool valid_quality_flag;           // true if the message's quality/health/status signals are valid
  bool lagging;                      // true if and only if the time between updates is excessive
} RxStatus;

// params and flags about checksum, counter and frequency checks for each monitored address.
// constant: the state of the current safety config's checks is in rx_status, indexed alike
typedef struct {
  const CanMsgCheck msg[MAX_ADDR_CHECK_MSGS];  // check either messages (e.g. honda steer)
} RxCheck;

#define RACE_READS 4U
#define RACE_KEEPS 2U

// A stock frame the panda replaces by beating its sender to the next counter value. A safety mode
// offers one through its race_slot hook, and its race_build hook turns the sender's frame and openpilot's last approved frame into the one
// sent delay_us after the sender's. openpilot's frame races while younger than max_age_us; an older one is offered to race_build
// only to extend a race that has not broken, so the mode can hand back without the stock sender's own command jumping in.
// With period_us set, the receiver reads the newest frame on its own schedule, inside a burst of its own frames that its
// beacon frame starts and that beats the sender's. The panda tracks the sender's and the beacon's schedules and, when the
// sender's frame would get in just ahead of the beacon, holds the bus with hold_addr frames until the beacon is seen (the
// panda's race.h).
// The read may instead fall elsewhere in the period, the same on every cycle until the receiver restarts: read_us lists
// where (read_us[0] is the read inside the burst). With echo_addr set, the receiver reports the value it took, and the
// panda finds the read from the cycles whose frame was not taken (race_echo says whether a frame of ours was), then holds
// the bus across that read instead.
// A hold keeps every frame above hold_addr off the bus with the sender's. keep_addrs names frames on the bus a hold must
// not hold back: one due ahead of it goes out first, the hold waiting for it as long as the read still comes after ours
// (the panda's race_bus_hold.h).
// The panda can also measure the read outright (its race_cal.h) on frames the receiver does not act on: race_idle says
// whether the sender's frame is one, and openpilot's request for those is its own kind (the mode's tx rule).
// A mode's slot is fixed when the mode is set, and checked then (safety.h race_slot_checked).
typedef struct {
  uint32_t addr;
  uint8_t bus;
  uint32_t delay_us;
  uint32_t max_age_us;
  uint32_t period_us;      // the sender's period; 0: no arbitration hold
  uint32_t beacon_addr;    // the receiver's periodic frame on the same bus: starts the burst its read falls in
  uint32_t hold_addr;      // extended ID of the hold frames: beats addr in arbitration, accepted by nobody
  uint32_t hold_gap_us;    // hold when the beacon is due within this of the sender's frame ending (ours would not be done),
  uint32_t hold_after_us;  // and while the sender's frame is due up to this long after the beacon's earliest start
  uint32_t hold_lead_us;   // a hold starts this long ahead of the sender's earliest start
  uint32_t echo_addr;      // the receiver's frame, same bus, that reports the value it took; 0: the read is never looked for
  uint8_t echo_byte;       // the byte of it that moves whenever the value it took does
  uint32_t read_us[RACE_READS];  // where the read can fall, this long before the beacon's start; [0] is inside the burst, 0 ends the list
  uint32_t keep_addrs[RACE_KEEPS];  // standard IDs a hold waits for rather than hold back; 0 ends the list
  bool probe;              // raced with no bus hold, for the parked test that finds the read
} RaceSlot;

// A stock frame with no counter cannot be raced: every frame is taken. The panda instead sends its own copy right after each
// of the sender's, so the newest one on the bus is ours for all but the moment in between. A safety mode offers one through
// its shadow_slot hook. openpilot's approved frame for the slot is kept by the panda instead of sent, and the mode's
// shadow_build hook turns the sender's frame and that one into the copy. Past max_age_us the panda forgets openpilot's frame
// until the next one, so it never reads young again once the microsecond timer wraps.
typedef struct {
  uint32_t addr;
  uint8_t bus;
  uint32_t max_age_us;
} ShadowSlot;

typedef struct {
  const RxCheck *rx_checks;
  int rx_checks_len;
  const CanMsg *tx_msgs;
  int tx_msgs_len;
  bool disable_forwarding;
} safety_config;

typedef uint32_t (*get_checksum_t)(const CANPacket_t *msg);
typedef uint32_t (*compute_checksum_t)(const CANPacket_t *msg);
typedef uint8_t (*get_counter_t)(const CANPacket_t *msg);
typedef bool (*get_quality_flag_valid_t)(const CANPacket_t *msg);

typedef safety_config (*safety_hook_init)(uint16_t param);
typedef void (*rx_hook)(const CANPacket_t *msg);
typedef bool (*tx_hook)(const CANPacket_t *msg);  // returns true if the message is allowed
typedef bool (*fwd_hook)(int bus_num, int addr);      // returns true if the message should be blocked from forwarding
// the mode's race slot under its current param, or NULL
typedef const RaceSlot *(*race_slot_hook)(void);
// builds a slot's frame (the race frame, or the shadow copy) from the stock sender's frame and openpilot's approved one,
// op_age_us old; true to send it
typedef bool (*slot_build_hook)(const CANPacket_t *stock, const CANPacket_t *op, uint32_t op_age_us, CANPacket_t *out);
// whether the receiver's echo frame shows it took sent, a race frame of ours
typedef bool (*race_echo_hook)(const CANPacket_t *echo, const CANPacket_t *sent);
// whether the receiver ignores the raced value in this frame of the sender's (the panda may then time ours anywhere)
typedef bool (*race_idle_hook)(const CANPacket_t *stock);
// the mode's shadow slot under its current param, or NULL
typedef const ShadowSlot *(*shadow_slot_hook)(void);
// zoompilot: sets in clear (zeroed, CANPACKET_DATA_SIZE_MAX bytes) the data bits to drop from the copy of a frame the
// fwd hook let through (msg->bus is the bus it came from). Only clearing is possible: the header and every other bit
// go out as received, and the received frame, which the rx hook and openpilot see, is not touched.
typedef void (*fwd_clear_hook)(const CANPacket_t *msg, uint8_t *clear);

typedef struct {
  safety_hook_init init;
  rx_hook rx;
  tx_hook tx;
  fwd_hook fwd;
  // zoompilot: sees every message that is not an rx check, for a mode that reads messages which may
  // be absent (no lagging, no rx_checks_invalid). NULL in every mode that does not set it.
  rx_hook rx_unchecked;
  get_checksum_t get_checksum;
  compute_checksum_t compute_checksum;
  get_counter_t get_counter;
  get_quality_flag_valid_t get_quality_flag_valid;
  race_slot_hook race_slot;
  slot_build_hook race_build;
  race_echo_hook race_echo;
  race_idle_hook race_idle;
  shadow_slot_hook shadow_slot;
  slot_build_hook shadow_build;
  fwd_clear_hook fwd_clear;
} safety_hooks;

bool safety_rx_hook(const CANPacket_t *msg);
bool safety_tx_hook(CANPacket_t *msg);
const RaceSlot *safety_race_slot(void);
bool safety_race_build(const CANPacket_t *stock, const CANPacket_t *op, uint32_t op_age_us, CANPacket_t *out);
bool safety_race_echo(const CANPacket_t *echo, const CANPacket_t *sent);
bool safety_race_idle(const CANPacket_t *stock);
const ShadowSlot *safety_shadow_slot(void);
bool safety_shadow_build(const CANPacket_t *stock, const CANPacket_t *op, uint32_t op_age_us, CANPacket_t *out);
void safety_fwd_rewrite(CANPacket_t *msg);
bool get_longitudinal_allowed(void);

// provided by the platform (firmware timer driver, or the test harness)
uint32_t microsecond_timer_get(void);

void safety_tick(void);
void safety_heartbeat(bool engaged);
void safety_heartbeat_check(void);
void safety_alternative_experience(int alt_exp);

// sunnypilot
void safety_param_sp(uint16_t param_sp);
void safety_mads_alternative_experience(void);
void safety_heartbeat_mads(bool engaged_mads);

typedef enum {
  CHRYSLER_RAM_DT,
  CHRYSLER_RAM_HD,
  CHRYSLER_PACIFICA,  // plus Jeep
} ChryslerPlatform;

typedef enum {
  GM_ASCM,
  GM_CAM
} GmHardware;

typedef enum {HONDA_NIDEC, HONDA_BOSCH} HondaHw;

// for safety modes with curvature steering control
typedef struct {
  int desired_last;
  uint32_t rt_msgs;
  uint32_t rt_msgs_prev;
  uint32_t ts_check_last;
  int steer_power_last;
  struct sample_t meas;          // last 6 steer curvatures
} CurvatureSteeringState;

typedef struct {
  // This can be set by the safety hooks
  bool controls_allowed;
  bool relay_malfunction;
  bool gas_pressed;
  bool gas_pressed_prev;
  bool brake_pressed;
  bool brake_pressed_prev;
  bool regen_braking;
  bool regen_braking_prev;
  bool steering_disengage;
  bool steering_disengage_prev;
  bool cruise_engaged_prev;
  struct sample_t vehicle_speed;
  struct sample_t vehicle_speed_2;
  bool vehicle_moving;
  bool acc_main_on; // referred to as "ACC off" in ISO 15622:2018
  uint8_t cruise_button_prev;
  bool safety_rx_checks_invalid;

  // for safety modes with torque steering control
  int desired_torque_last;       // last desired steer torque
  int rt_torque_last;            // last desired torque for real time check
  int valid_steer_req_count;     // counter for steer request bit matching non-zero torque
  int invalid_steer_req_count;   // counter to allow multiple frames of mismatching torque request bit
  struct sample_t torque_meas;       // last 6 motor torques produced by the eps
  struct sample_t torque_driver;     // last 6 driver torques measured
  uint32_t ts_torque_check_last;
  uint32_t ts_steer_req_mismatch_last;  // last timestamp steer req was mismatched with torque

  // state for controls_allowed timeout logic
  bool heartbeat_engaged;             // openpilot enabled, passed in heartbeat USB command
  uint32_t heartbeat_engaged_mismatches;  // count of mismatches between heartbeat_engaged and controls_allowed

  // for safety modes with angle steering control
  uint32_t rt_angle_msgs;
  uint32_t ts_angle_check_last;
  int desired_angle_last;
  struct sample_t angle_meas;         // last 6 steer angles

  CurvatureSteeringState curvature_state;

  // time since safety mode has been changed
  uint32_t safety_mode_cnt;

  RxStatus rx_status[MAX_RX_CHECKS];  // dynamic state of current_safety_config.rx_checks

  uint32_t honda_brake;
  bool honda_brake_switch_prev;
  bool honda_fwd_brake;

  uint8_t hyundai_last_button_interaction;  // button messages since the user pressed an enable button
  bool hyundai_main_button_prev;
  bool hyundai_acc_main_on_prev;
  bool hyundai_acc_main_on_tx;
  uint32_t hyundai_acc_main_on_mismatches;

  bool tesla_stock_aeb;
  // Only rising edges while controls are not allowed are considered for these systems:
  // TODO: Only LKAS (non-emergency) is currently supported since we've only seen it
  bool tesla_stock_lkas;
  bool tesla_stock_lkas_prev;
  // Only Summon is currently supported due to Autopark not setting Autopark state properly
  bool tesla_autopark;
  bool tesla_autopark_prev;

  bool volkswagen_set_button_prev;
  bool volkswagen_resume_button_prev;
  bool volkswagen_brake_pedal_switch;
  bool volkswagen_brake_pressure_detected;
  bool volkswagen_stock_aeb;

  // sunnypilot
  int gas_interceptor_prev;

  // MADS, see sunnypilot/mads.h
  ButtonState mads_button_press;
  MADSState m_mads_state;
  bool controls_allowed_lateral;
  bool heartbeat_engaged_mads;                 // MADS enabled, passed in heartbeat USB command
  uint32_t heartbeat_engaged_mads_mismatches;  // count of mismatches between heartbeat_engaged_mads and controls_allowed_lateral

  // zoompilot
  bool mazda_acc_armed;               // live cruise arming from PEDALS (carstate mrcc_armed_raw)
  uint32_t mazda_engage_btn_frames;   // radar teardown: CRZ_BTNS frames since the last SET/RES press
  uint32_t mazda_main_off_samples;    // radar teardown: PEDALS samples with both cruise bits low
  // the angle EPS (mazda_angle.h, MAZDA_PARAM_ANGLE)
  uint32_t mazda_angle_fb_ts;         // last 0x6B2 that allowed DRIVE
  uint32_t mazda_angle_meas_ts;       // last 0x082 with a good checksum
  uint32_t mazda_angle_speed_ts;      // last 0x202 ENGINE_DATA (angle mode)
  uint32_t mazda_angle_fb_addr;       // the fast feedback ID of the current sequence (0x219 or 0x6B2; 0 = none)
  uint32_t mazda_angle_fb_want;       // the fast feedback ID of the build the last good IDENT page named (0 = none yet)
  uint8_t mazda_angle_fb_counter;     // last good 0x6B2's counter
  uint8_t mazda_angle_fb_streak;      // unbroken 0x6B2 sequence up to it, counter 0 counting as one (max 2)
  bool mazda_angle_fb_skipped;       // the last good 0x6B2 came after one missed frame
  bool mazda_angle_fb_counter_seen;
  bool mazda_angle_fb_ok;             // last good 0x6B2: far enough into a sequence, ARMED, REF_LATCHED, no FAULT
  bool mazda_angle_meas_seen;
  bool mazda_angle_speed_seen;
  bool mazda_angle_build_ok;          // a good 0x6B3 IDENT page with the BUILD this mode speaks
  uint8_t mazda_angle_build;          // that page's BUILD, the latest (0 = none yet): page LIMIT only from V6
  bool mazda_angle_build_bad;         // a good 0x6B3 this mode does not speak: no DRIVE until the mode is set again
  uint8_t mazda_angle_tx_ctr;         // counter of the last 0x243 that reached the EPS (openpilot's or the forwarded camera's)
  bool mazda_angle_tx_ctr_seen;
  uint32_t mazda_angle_release_ts;    // openpilot's last 0x243 while it was steering (release window, F5)
  bool mazda_angle_release_open;      // no camera 0x243 forwarded since then
} SafetyState;

typedef struct {
  uint16_t current_safety_mode;
  uint16_t current_safety_param;
  const safety_hooks *current_hooks;
  const RaceSlot *race_slot;  // set by set_safety_hooks; NULL if the mode has none or it failed race_slot_checked
  safety_config current_safety_config;
  int alternative_experience;

  ChryslerPlatform chrysler_platform;

  GmHardware gm_hw;
  const LongitudinalLimits *gm_long_limits;
  bool gm_pcm_cruise;

  bool honda_alt_brake_msg;
  bool honda_bosch_long;
  bool honda_bosch_radarless;
  bool honda_bosch_canfd;
  HondaHw honda_hw;

  bool hyundai_ev_gas_signal;
  bool hyundai_hybrid_gas_signal;
  bool hyundai_longitudinal;
  bool hyundai_camera_scc;
  bool hyundai_canfd_lka_steer_msg;
  bool hyundai_alt_limits;
  bool hyundai_fcev_gas_signal;
  bool hyundai_alt_limits_2;
  bool hyundai_legacy;
  bool hyundai_canfd_alt_buttons;
  bool hyundai_canfd_lka_steer_msg_alt;

  bool nissan_alt_eps;

  bool subaru_gen2;
  bool subaru_pg_reversed_driver_torque;

  bool tesla_longitudinal;

  bool toyota_secoc;
  bool toyota_alt_brake;
  bool toyota_stock_longitudinal;
  bool toyota_lta;
  bool toyota_enhanced_bsm;
  int toyota_dbc_eps_torque_factor;   // conversion factor for STEER_TORQUE_EPS in %: see dbc file

  bool volkswagen_longitudinal;
  bool volkswagen_meb_alt_crc;

  // sunnypilot
  uint16_t current_safety_param_sp;
  bool enable_gas_interceptor;

  bool gm_non_acc;

  bool honda_nidec_hybrid;

  bool hyundai_escc;
  bool hyundai_longitudinal_main_cruise_toggleable;
  bool hyundai_has_lda_button;
  bool hyundai_non_scc;
  bool hyundai_ccnc;

  bool subaru_stop_and_go;

  bool tesla_fsd_14;
  uint8_t tesla_mads_screen_button_fingers;  // touch points for a MADS button press, 0 = disabled

  // zoompilot
  bool mazda_radar_race;
  bool mazda_longitudinal;  // radar-teardown longitudinal
  bool mazda_race_probe;  // parked race calibration
  bool mazda_tja_button;  // declared by the driver: the TJA button owns lateral and MRCC no longer drives the main edge
  bool mazda_eps_hw;
  bool mazda_angle;  // the angle EPS: 0x243 carries M1 angle frames only
} SafetySetup;

typedef struct {
  SafetyState state;
  SafetySetup setup;
} SafetyCopy;

extern SafetyCopy safety_a;
extern SafetyCopy safety_b;
extern SafetyCopy *current_copy;
#define safety (current_copy->state)
#define safety_setup (current_copy->setup)

extern bool safety_redundancy_fault;

typedef struct {
  uint16_t id;
  const safety_hooks *hooks;
} safety_hook_config;

int safety_fwd_hook(int bus_num, int addr);
int set_safety_hooks(uint16_t mode, uint16_t param);

extern const safety_hooks chrysler_cusw_hooks;
extern const safety_hooks alloutput_hooks;
extern const safety_hooks subaru_preglobal_hooks;
extern const safety_hooks volkswagen_mlb_hooks;
extern const safety_hooks volkswagen_pq_hooks;
extern const safety_hooks psa_hooks;
extern const safety_hooks byd_hooks;
extern const safety_hooks mg_hooks;

#endif  // SAFETY_DECLARATIONS_H
