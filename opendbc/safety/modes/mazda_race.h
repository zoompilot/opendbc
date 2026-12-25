#ifndef SAFETY_MODES_MAZDA_RACE_H
#define SAFETY_MODES_MAZDA_RACE_H

#include "opendbc/safety/modes/mazda_common.h"

// Mazda radar-race longitudinal (MAZDA_PARAM_RADAR_RACE). The stock radar stays on and keeps its own
// AEB. The PCM takes CRZ_INFO's accel and drops a frame whose counter repeats the last one, so right
// after each radar CRZ_INFO the panda sends a copy with the next counter and openpilot's accel in it:
// the PCM takes ours and drops the radar's next frame as a repeat. openpilot's CRZ_INFO is never sent
// as is; the panda keeps it and builds each race frame from it and the radar's frame (mazda_race_build,
// through the core's RaceSlot; the timing is the panda's race.h). The same core keeps openpilot's lead
// in the radar's CRZ_CTRL for the dash (mazda_shadow_build, ShadowSlot). Nothing here runs without the flag.

// CRZ_CTRL's lead, as the cluster draws it (the CMU's LEADING_VEHICLE_DISPLAY 23|1 and DRSS_DISTANCE
// 31|3): byte 2 bit 7 and byte 3 bits 7-5.
#define MAZDA_CRZ_CTRL_LEAD_MASK 0x80U       // byte 2
#define MAZDA_CRZ_CTRL_LEAD_DIST_MASK 0xE0U  // byte 3
#define MAZDA_CRZ_CTRL_LEAD_DIST_SHIFT 5U
#define MAZDA_CRZ_CTRL_LEAD_DIST_MAX 5U

static uint8_t mazda_crz_ctrl_lead_distance(const CANPacket_t *msg) {
  return (msg->data[3] & MAZDA_CRZ_CTRL_LEAD_DIST_MASK) >> MAZDA_CRZ_CTRL_LEAD_DIST_SHIFT;
}

// The race runs while controls are allowed (and hands back a standstill past them, below), through
// the driver's gas too. Only the PCM carries out the radar's command, and like stock MRCC it
// arbitrates a press itself: it drives the larger of
// the pedal's and the cruise demand, and while the pedal's is larger (or the pedal is past 90 %)
// it clears BRAKE_REQUEST, which it also never sets above 60 % pedal (PX2G FUN_092da3bc,
// FUN_092fdc34; PW8G FUN_091293e4 takes the larger of its pedal and cruise accels, capped by the speed
// limiter, and FUN_0914e69a has the same calibrations). So the cruise command cannot brake
// against the driver. Stock keeps its command in through a press (route
// 98673c0899e64dff/0000019c t+60: pedal up to 1176, the PCM echoing the radar's -0.24 while the
// car gained 5 km/h). Dropping the race for the press instead handed the PCM to the radar and back
// on each flicker of a foot on the pedal, alternating two commands (route
// 7c735af5fce56485/00000260 t+320.9).
static bool mazda_race_allowed(void) {
  return safety.controls_allowed;
}

// openpilot's request races while younger than three radar periods. An older one only extends an
// unbroken race (the core offers no other): openpilot stopped sending, through a disengage, a fault
// or a stall, while the radar still controls. Letting the radar's own command through then would
// apply whatever it has drifted to while overruled: on a stop it never saw, that is an
// acceleration from standstill. So the PCM gets the lesser of openpilot's last request and the
// radar's, nothing positive at a standstill, until openpilot's cancel drops the radar out of ACC or
// the driver acts. Moving, that lasts at most a second; at a standstill, until then.
// At a standstill it outlasts controls too. openpilot gone quiet is three seconds from the heartbeat
// ending controls (heartbeat_check_copy), with the radar still in ACC and no cancel coming: openpilot
// is dead, or withholds one while the cruise brake is on. Ending the hand-back there would put the
// radar's go command into a stopped car, and that drives it off (a tester's first drive, 2026-12-09,
// before there was a hand-back: 1 m/s before a cancel landed).
// What goes out without controls holds a stopped car and nothing else: never a request under 60 ms
// old, so never a race the panda was not already in (race.h), never above MAZDA_RACE_STOP_ACCEL, and
// over once the car moves or the radar leaves ACC, which the brake, a cancel and the gas all bring.
#define MAZDA_RACE_FRESH_US 60000U
#define MAZDA_RACE_HOLD_US 1000000U

// The radar's CRZ_INFO with openpilot's accel in it, sent right after the radar's frame with the
// counter the radar uses next. The PCM rejects a repeated counter (holding the last accepted
// value) and accepts any other, so the radar's next frame is the one it drops. Everything but the
// accel and openpilot's standstill bits (below) is the radar's: ACC_ACTIVE, status, and its own
// standstill bits, so a radar cancel or hold reaches the car one frame late at most. While the
// radar holds (STOPPING), its accel stays too, or the harder of the two at a stop both ask for. Its
// release pulse (RESUME_UNLATCHING) is kept, accel and all, only while openpilot's fresh request
// accelerates without asking to stop: that is the launch the pulse belongs to. The radar also pulses at a stop it did not plan when the body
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
// radar's, bits and accel, unless openpilot asks for the stop as well: then the accel is the harder
// of the two. The radar starts a stop over from -0.24 m/s2 after the driver taps the gas at one, and
// the DSC, its brake released by the press, takes nothing above about -0.4 (route
// 00000207 t+277.2: the brake back 1.3 s into the radar's hold, the car creeping).
// With the DSC's brake released (the driver tapped the gas at a stop) STOPPING is what keeps it off: it
// starts braking a rolling car in 0.35 s without the bit and in 0.6 to 2.6 s with it (opendbc
// car/mazda/longitudinal.py, GAS_TAP_ARM_FRAMES). openpilot then asks to brake first: STOPPING_2
// without STOPPING in its request, a pair the radar never sends. While the car moves the race frame
// then carries no stop bits, the radar's taken out, and the harder of the two accels. Stopped, the
// radar's hold keeps its bits. Never under the gas, in an emergency or from a stale request.
#define MAZDA_RACE_STOP_BITS_SPEED 833  // 3 km/h, in safety.vehicle_speed's mm/s

// The radar's CRZ_INFO carries cruise control and nothing else. On the Mazda 6 radar (GHP9-67Y10)
// its emergency braking rides in this frame, not in ACCEL_CMD: a deceleration level (7|6), two
// stage flags (20|3, 46|3) and an active flag (53), which the brake ECU reads directly (ADVICS
// GMD7-437AS) and the PCM does not. Its second accel field (1|13) idles at 0.0, and the flags the
// PCM hands braking off on (32) or ends cruise on (35, 36) are clear. Every ACC-active frame in
// 81 h of logs matched, the CX-5's and 290 segments of other owners' cars and a CX-9 (mazda_re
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

// The PCM ignores CRZ_INFO's accel while the radar's ACC is off, and the car is stopped: the frames the read is
// measured on. Never one of the radar's emergency frames.
static bool mazda_race_idle(const CANPacket_t *stock) {
  return (stock->addr == MAZDA_CRZ_INFO) && (GET_LEN(stock) == 8U) && !GET_BIT(stock, MAZDA_CRZ_INFO_ACC_ACTIVE_BIT) &&
         !safety.vehicle_moving && mazda_radar_frame_acc_only(stock);
}

static bool mazda_race_build(const CANPacket_t *stock, const CANPacket_t *op, uint32_t op_age_us, CANPacket_t *out) {
  const bool radar_active = GET_BIT(stock, MAZDA_CRZ_INFO_ACC_ACTIVE_BIT);
  const int op_accel = mazda_crz_info_accel(op);
  const bool op_valid = (op->addr == MAZDA_CRZ_INFO) && (GET_LEN(op) == 8U) && (GET_LEN(stock) == 8U) &&
                        !safety_max_limit_check(op_accel, MAZDA_LONG_LIMITS.max_accel, MAZDA_LONG_LIMITS.min_accel);
  const bool fresh = op_age_us < MAZDA_RACE_FRESH_US;
  const bool op_stopping = GET_BIT(op, MAZDA_CRZ_INFO_STOPPING_BIT);
  // brake first: braking asked for without the stop bits
  const bool op_brake_first = !op_stopping && GET_BIT(op, MAZDA_CRZ_INFO_STOPPING_2_BIT) && fresh && (op_accel < 0) &&
                              !safety.gas_pressed_prev;
  const bool radar_stop = GET_BIT(stock, MAZDA_CRZ_INFO_STOPPING_BIT) || GET_BIT(stock, MAZDA_CRZ_INFO_STOPPING_2_BIT);
  const bool radar_release = GET_BIT(stock, MAZDA_CRZ_INFO_RESUME_BIT) && fresh && !op_stopping && (op_accel > 0);
  // the radar's stop bits come out of a moving car's frame while openpilot brakes first
  const bool strip_stop = radar_stop && op_brake_first && safety.vehicle_moving;
  const bool radar_hold = (radar_stop && !strip_stop) || radar_release;
  // In an emergency the race frame is the radar's, with the harder of the two accels and the next
  // counter. Racing on rather than stepping aside matters: the brake ECU drops a frame whose counter
  // repeats the last one, so the radar's first frame after ours would be lost (20 ms).
  const bool emergency = !mazda_radar_frame_acc_only(stock);
  // both ask for the stop: the harder accel under the radar's bits
  const bool both_stop = radar_stop && fresh && (op_stopping || op_brake_first) && (op_accel <= 0);
  // openpilot's accel goes in unless the radar holds alone; its own bits only outside both
  const bool splice_accel = emergency || !radar_hold || both_stop;
  const bool our_bits = !emergency && !radar_hold;
  // an older request only extends the race for a while moving, and for as long as it takes stopped
  // or the emergency lasts
  const bool extends = (op_age_us < MAZDA_RACE_HOLD_US) || !safety.vehicle_moving || emergency;
  // and stopped, the hand-back does not end with controls
  const bool stopped_hand_back = !fresh && !safety.vehicle_moving;
  // openpilot's request is one of two kinds, told apart by its own ACC_ACTIVE: a command (set), or a calibration
  // request (clear), whose accel is a test wave that must never reach an engaged PCM
  const bool op_command = GET_BIT(op, MAZDA_CRZ_INFO_ACC_ACTIVE_BIT);
  bool race = radar_active && op_valid && op_command &&
              ((mazda_race_allowed() && (fresh || extends)) || stopped_hand_back);
  // Calibration, only where the PCM ignores the accel: stopped with the radar's ACC off. openpilot's request
  // moves, so what the PCM echoes in 0x21F shows which frame it read and when it read none (the panda's race_cal.h).
  // It never asks for acceleration: a PCM that did act on one would only brake a stopped car.
  const bool calibrate = mazda_race_idle(stock) && op_valid && !op_command && fresh && (op_accel < 0);
  if (safety_setup.mazda_race_probe) {
    race = mazda_race_idle(stock) && op_valid && fresh;  // the parked test: either kind of request
  } else if (calibrate) {
    race = true;
  } else {
    // a command, or nothing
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
    if (emergency || both_stop || (radar_active && (radar_accel < MAZDA_RACE_RADAR_BRAKE_ACCEL))) {
      accel = safety_min_int(accel, radar_accel);
    }
    bool stopping = false;
    bool resume = false;
    // never a hold against the driver's gas
    if (our_bits && radar_active && !safety_setup.mazda_race_probe && !safety.gas_pressed_prev &&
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
    if (splice_accel) {
      out->data[2] = (uint8_t)((stock->data[2] & 0xFCU) | ((accel_raw >> 11) & 0x03U));
      out->data[3] = (uint8_t)((accel_raw >> 3) & 0xFFU);
      out->data[4] = (uint8_t)((stock->data[4] & 0x1FU) | ((accel_raw << 5) & 0xE0U));
    }
    out->data[6] = (uint8_t)((stock->data[6] & 0xF0U) | ((mazda_get_counter(stock) + 1U) & 0x0FU));
    if (our_bits) {
      out->data[6] = (uint8_t)(out->data[6] & 0xBFU);  // a release pulse that is not the radar's to send
    }
    if (strip_stop && !emergency) {
      out->data[5] = (uint8_t)(out->data[5] & 0xFBU);  // STOPPING
      out->data[6] = (uint8_t)(out->data[6] & 0xEFU);  // STOPPING_2
    }
    if (stopping) {
      out->data[5] |= 0x04U;  // STOPPING
      out->data[6] |= 0x10U;  // STOPPING_2
    }
    if (resume) {
      out->data[6] |= 0x40U;  // RESUME_UNLATCHING
    }
    // The radar's own checksum, moved by what changed. Equal to mazda_crz_info_checksum for every frame
    // the radar has been seen to send; bits that function was never verified on (an emergency's) keep
    // whatever sum the radar gave them, so a receiver that takes the radar's frame takes this one.
    out->data[7] = (uint8_t)(((uint32_t)stock->data[7] + (uint32_t)mazda_crz_info_checksum(out->data) -
                              (uint32_t)mazda_crz_info_checksum(stock->data)) & 0xFFU);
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

// The read is q ms before 0xFD's tick, less 70 us, and 0xFD starts 86 us or more after its tick (the transmit
// interrupt's latency, read from PCM RAM): q = 19, the read inside the burst, then 4, 9 and 14, where the bus is
// free and only a hold timed to the read keeps the radar's frame from being the newest at it. A CX-9's PXM7-188K2-E
// froze with the radar's frame 4 to 5 ms ahead of 0xFD and ours out long before the burst (route
// ded445e51c0e1830/0000000b, 2026-12-16): q = 4.
#define MAZDA_RACE_READS_US {19016U, 4016U, 9016U, 14016U}
// CRZ_EVENTS byte 3 is the ACCEL_CMD the PCM stored at its last read, 1/31.75 m/s2 a bit from -4 (PX2G 0x091712EC).
#define MAZDA_CRZ_EVENTS 0x21fU
// Frames a hold timed to the read waits for: the PCM's CRZ_EVENTS, which goes out on its 5 ms transmit tick 2-5 ms
// after 0xFD, and the DSC's answer to its brake request (NEW_MSG_33, 0x21E). Both are above the hold's ID. The radar
// reads them on its own schedule, and ended cruise with FCW_ALARM 6 twice in 55 s held as a hold to the read 6.2 ms
// after 0xFD began to hold them back (PW67-188K2-E, route ff7df7d6f9c3403b/00000043, 2026-12-18). The burst's hold
// and one timed 4 ms before 0xFD never reach 0x21F.
#define MAZDA_DSC_BRAKE 0x21eU
#define MAZDA_RACE_KEEPS {MAZDA_CRZ_EVENTS, MAZDA_DSC_BRAKE}
#define MAZDA_RACE_ECHO_TOL 84  // 0.082 m/s2 in CRZ_INFO's 1/1024: the echo's step and a bit

static bool mazda_race_echo(const CANPacket_t *echo, const CANPacket_t *sent) {
  bool taken = false;
  if ((echo->addr == MAZDA_CRZ_EVENTS) && (GET_LEN(echo) == 8U) && (sent->addr == MAZDA_CRZ_INFO)) {
    const int echoed = (((int)echo->data[3] * 4096) / 127) - 4096;  // 1024 / 31.75
    const int diff = echoed - mazda_crz_info_accel(sent);
    taken = (diff <= MAZDA_RACE_ECHO_TOL) && (diff >= -MAZDA_RACE_ECHO_TOL);
  }
  return taken;
}

#define MAZDA_RACE_SLOT_CFG(probe_on) { \
  .addr = MAZDA_CRZ_INFO, .bus = MAZDA_MAIN, .delay_us = 0U, .max_age_us = MAZDA_RACE_FRESH_US, \
  .period_us = MAZDA_RACE_PERIOD_US, .beacon_addr = MAZDA_PCM_BEACON, \
  .hold_addr = MAZDA_RACE_HOLD_ADDR, .hold_gap_us = 2900U, .hold_after_us = 400U, .hold_lead_us = 200U, \
  .echo_addr = MAZDA_CRZ_EVENTS, .echo_byte = 3U, .read_us = MAZDA_RACE_READS_US, .keep_addrs = MAZDA_RACE_KEEPS, \
  .probe = (probe_on), \
}

static const RaceSlot *mazda_race_slot(void) {
  // Send right after the radar's frame (delay 0). Denso PCMs (PW8G) check every frame and drop
  // the radar's next one as a repeat, so any delay up to ~12 ms wins. The Mitsubishi PX2G copies
  // each frame into one buffer in its CAN interrupt and reads it once per cycle, so the radar's frame
  // wins a read that lands between it and ours; the panda holds the bus over that read (above).
  // Every PCM gets the hold: a Denso sends 0xFD at 50 Hz too, and a hold only moves the radar's
  // frame, ours right behind it, past 0xFD, which costs it bus time and nothing else.
  // hold_gap_us: our frame ends 430 us after the radar's on a free bus, but every ID below CRZ_INFO beats it. Frames
  // of the brake and steering ECUs (0x78, 0x79, 0x86, 0x211, 0x215, 0x217, 0x75, 0x76) can follow the radar's frame
  // nose to tail into the PCM's burst, and ours then ends after the read: seen with the radar's frame starting up to
  // 2.5 ms before 0xFD (a 2.6 s freeze, cruise fault). 2900 is what the panda's longest hold (4 ms) allows.
  // Past MAZDA_RACE_FRESH_US openpilot's request only hands back (mazda_race_build).
  // The probe's slot (MAZDA_PARAM_RACE_PROBE) differs only in never holding the bus.
  static const RaceSlot MAZDA_RACE_SLOTS[2] = {
    MAZDA_RACE_SLOT_CFG(false),
    MAZDA_RACE_SLOT_CFG(true),
  };
  return safety_setup.mazda_radar_race ? &MAZDA_RACE_SLOTS[safety_setup.mazda_race_probe ? 1U : 0U] : NULL;
}

// The cluster draws the lead car from the radar's CRZ_CTRL, which under the race is the radar's own target (a stopped car
// from about 17 m; openpilot's camera sees it from 100 m and more). The shadow copy carries openpilot's lead while openpilot
// has the car (controls allowed, the radar's frame showing cruise active), keeps asking, and its lead differs: whether
// there is a lead is openpilot's; the distance stays the radar's while both have one (it also carries the stop-and-go
// phase), is openpilot's when only openpilot has one. Every other bit, the radar's warnings with them, is the radar's.
#define MAZDA_SHADOW_FRESH_US 250000U  // the car controller asks at 10 Hz

static bool mazda_shadow_build(const CANPacket_t *stock, const CANPacket_t *op, uint32_t op_age_us, CANPacket_t *out) {
  const bool valid = (stock->addr == MAZDA_CRZ_CTRL) && (op->addr == MAZDA_CRZ_CTRL) && (GET_LEN(stock) == 8U) && (GET_LEN(op) == 8U) &&
                     (mazda_crz_ctrl_lead_distance(op) <= MAZDA_CRZ_CTRL_LEAD_DIST_MAX);
  // called only while mazda_shadow_slot offers the slot, so under the race
  bool shadow = valid && !safety_setup.mazda_race_probe && safety.controls_allowed &&
                GET_BIT(stock, MAZDA_CRZ_CTRL_ACTIVE_BIT) && (op_age_us < MAZDA_SHADOW_FRESH_US);
  if (shadow) {
    // openpilot has a lead when it gives a distance (mazdacan.create_lead_request sets the lead bit with it)
    const uint8_t op_dist = mazda_crz_ctrl_lead_distance(op);
    const uint8_t radar_dist = mazda_crz_ctrl_lead_distance(stock);
    uint8_t dist = 0U;
    if (op_dist != 0U) {
      dist = (radar_dist != 0U) ? radar_dist : op_dist;
    }
    *out = *stock;
    out->data[2] = (stock->data[2] & (uint8_t)~MAZDA_CRZ_CTRL_LEAD_MASK) | ((op_dist != 0U) ? MAZDA_CRZ_CTRL_LEAD_MASK : 0U);
    out->data[3] = (stock->data[3] & (uint8_t)~MAZDA_CRZ_CTRL_LEAD_DIST_MASK) | (uint8_t)(dist << MAZDA_CRZ_CTRL_LEAD_DIST_SHIFT);
    shadow = (out->data[2] != stock->data[2]) || (out->data[3] != stock->data[3]);
  }
  return shadow;
}

static const ShadowSlot *mazda_shadow_slot(void) {
  static const ShadowSlot MAZDA_SHADOW_SLOT = {.addr = MAZDA_CRZ_CTRL, .bus = MAZDA_MAIN, .max_age_us = MAZDA_SHADOW_FRESH_US};
  return safety_setup.mazda_radar_race ? &MAZDA_SHADOW_SLOT : NULL;
}

#endif  // SAFETY_MODES_MAZDA_RACE_H
