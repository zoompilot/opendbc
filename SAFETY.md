# Safety changes in this fork

For a panda safety reviewer who has not seen this fork. It covers what we changed in opendbc's safety code and in
the panda firmware, measured against sunnypilot's upstream (opendbc `0d7c75aa18`, panda `bb6cef0d`). Almost all of it
is the Mazda mode.

Upstream's Mazda mode is about 100 lines: torque steering on the LKAS message, and cruise buttons. Ours adds two ways
of doing longitudinal control, an angle-steering EPS, and some stock-mode changes. Each addition has its own safety
param bit and its own file, so you can review one at a time.

| Bit | File | What it adds | On cars? |
|---|---|---|---|
| none | `modes/mazda.h` | the stock mode, with the changes below | yes |
| `EPS_HW` (2) | `modes/mazda.h` | a larger torque envelope, measured on the 2022 EPS | yes, every Mazda |
| `RADAR_RACE` (8) | `modes/mazda_race.h`, panda `race*.h` | longitudinal with the stock radar left on, with its bus hold | yes, alpha |
| `LONG` (1) | `modes/mazda_teardown.h` | longitudinal with the radar switched off over UDS | yes, alpha |
| `ANGLE` (64) | `modes/mazda_angle.h` | angle steering on a modified EPS firmware | yes, opt-in |

`LONG` and `RADAR_RACE` exclude each other: with both set, neither runs. `ANGLE` combines with either. Bit 16
selected the race's bus hold, which now runs on every PCM, and bit 32 was a bench calibration mode: both are ignored. `mazda_common.h` holds what the files share.

Tests are in `opendbc/safety/tests/test_mazda.py` (classes named below) and `test_mazda_angle.py`; the panda driver's
are in panda's `tests/test_race.py`.

## Core changes (every brand)

- `safety.h`: an rx check not seen yet is reported invalid only once the 1 s mode transition is over, the same
  allowance the relay check gets. Controls stay blocked either way.
- The MADS button state starts as `MADS_BUTTON_UNAVAILABLE` in both copies.
- New hooks, NULL in every other mode:
  - `race_slot` / `race_build`: the panda replaces one stock frame by sending the next counter value ahead of the
    stock sender.
  - `shadow_slot` / `shadow_build`: the panda sends a modified copy right after each frame of a stock sender whose
    frame has no counter.
  - `rx_unchecked`: the mode sees messages that are not rx checks.

  Both safety copies evaluate the slot and build hooks, and a frame goes out only when they agree
  (`test_copies_that_offer_different_slots_offer_none`, `test_copies_that_build_differently_send_nothing`).
- `set_safety_hooks` checks a race slot's hold frames once (`race_slot_checked`): they must lose arbitration to the
  receiver's beacon and beat the sender. Only the slot that passed is ever offered (`test_hold_slots_are_checked`).

## Stock mode (no bits)

| Rule | Test (`TestMazdaSafety` unless named) |
|---|---|
| The camera's LKAS (0x243, 0x440) is forwarded whenever openpilot is not steering, so stock lane keeping works. Upstream blocks it statically. | `test_stock_passthrough` |
| Gas counts as pressed above 32 of 4095 and stays pressed down to 16. Upstream counts any nonzero value; a resting foot reads 4 to 20. | `test_gas_pressed_bits`, `test_gas_pressed_hold` |
| The MADS button is MRCC ON, or with the sunnypilot TJA param, the physical TJA button. | `TestMazdaTjaMads`, `TestMazdaMainOnMads` |
| openpilot never presses TJA. With the TJA param it may send one byte-exact MRCC-off press, only while cruise is armed. | `test_tja_button_never_pressed_on_the_car_side`, `TestMazdaMrccOffCleanup` |
| With the radar live (stock and the race), the camera's copy of CRZ_BTNS goes out without the driver's TJA press (bit 11), so the camera never arms its own TJA/CTS. Nothing else in any forwarded frame changes, and the car side keeps the press. Under the radar teardown the camera gets it as before. | `test_the_camera_never_sees_a_tja_press_with_the_radar_live`, `test_the_press_on_route_281`, `test_fwd_clear_changes_no_other_frame`, `test_copies_that_clear_differently_clear_nothing` |
| `EPS_HW`: max torque 1320 instead of 800, driver multiplier 15 instead of 1, rates weighted where the EPS's torque map flattens (`mazda_flat_span`). | `TestMazdaEpsSafety` |

## Radar race (`RADAR_RACE`)

The radar sends CRZ_INFO (0x21B) every 20 ms. The PCM (engine computer) and the brake ECU both drop a frame whose
counter repeats the last one. Right after each radar frame the panda sends the same frame with the next counter and
openpilot's accel spliced in. Both ECUs take ours and drop the radar's next frame as a repeat. The radar stays on and
keeps its own AEB.

openpilot's CRZ_INFO is never sent as it is. The panda keeps it, and `mazda_race_build` makes each race frame from it
and the radar's latest frame. Tests are in `TestMazdaRadarRaceSafety`.

| Rule | Test |
|---|---|
| Only while controls are allowed, the radar reports ACC active, and openpilot's request is well formed and in range. One exception: the standstill hand-back below. | `test_a_malformed_request_never_races`, `test_the_hand_back_ends_with_the_radar_or_a_disengage`, `test_no_race_starts_without_controls` |
| Every byte except the accel and openpilot's standstill bits is the radar's; the checksum is the radar's, moved by the bytes that changed. | `test_a_fresh_request_races_as_sent`, `test_the_radars_hold_keeps_its_own_bits` |
| A request older than 60 ms races on for up to 1 s while moving, as min(openpilot, radar). At a standstill it lasts until the radar leaves ACC or the car moves, as min(openpilot, radar, -0.6), with the hold bits. | `test_a_stale_request_hands_back_the_lesser_command`, `test_the_hand_back_lasts_a_second_moving_and_through_a_standstill` |
| At a standstill that hand-back goes on without controls: a request past 60 ms, never a younger one, so only a race the panda was already in. It holds a stopped car and nothing else. See 5 below. | `test_the_hand_back_at_a_standstill_outlasts_controls`, `test_the_standstill_hand_back_without_controls_ends_with_the_driver_or_the_radar`, `test_no_race_starts_without_controls` |
| Under the driver's gas, openpilot's accel still races, with braking capped at the radar's own (none if the radar isn't braking), and no stop bits. On purpose: see 3 below. | `test_no_more_braking_than_the_radar_under_gas`, `test_no_stop_bits_against_the_gas` |
| The radar's hard braking (below -3.5) always goes through. | `test_the_radars_hard_braking_goes_through` |
| Any radar frame that isn't the known ACC-only pattern counts as an emergency: the race frame is the radar's, every byte, with the harder of the two accels. | `test_an_emergency_frame_is_the_radars_but_for_accel_and_counter`, `test_an_emergency_takes_the_harder_accel` |
| No race without the param, in another mode, or under a relay malfunction. | `test_no_race_without_the_race_param`, `test_no_race_under_a_relay_malfunction` |
| The radar's CRZ_INFO is an rx check (counter and checksum). | `test_radar_crz_info_is_checked` |

The panda (`race.h`, `race_timing.h`, `race_hw.h`) sends the race frame from a dedicated FDCAN TX buffer as soon as it
receives the radar's frame; on the car, ours ends about 0.43 ms after the radar's. It also handles the Mitsubishi PCM,
which reads its buffer on its own 20 ms clock: when that read could land between the radar's frame and ours, the panda
holds the bus with extended-ID frames until the PCM's own burst starts (`race_bus_hold.h`). The hold runs on every PCM:
a Denso checks every frame and does not need it, but sends the same 50 Hz burst, and a hold only moves the radar's frame,
ours right behind it, past the burst.

Frames of other ECUs with IDs below 0x21B beat ours, so the hold covers a radar frame due up to about 3 ms ahead of the
burst (`hold_gap_us`). The read is inside the burst only on a PCM that powered up that way (q = 19); on another it sits
elsewhere in the 20 ms cycle, on a free bus, and the hold has to be timed to it instead.

The panda measures where it is (`race_cal.h`) on the only frames it can lose without consequence: those a stopped car's
radar sends with its cruise off (`mazda_race_idle`, both copies), which the PCM echoes in CRZ_EVENTS and acts on none of.
openpilot asks with a *read request*: a CRZ_INFO with its own ACC_ACTIVE clear and a deceleration that moves every
frame. The tx hook allows one only stopped and only below zero; `mazda_race_build` uses one only on an idle radar frame,
and never uses it as a command. The panda sends ours late on purpose and narrows the read down from whether the echo
follows. The frame it sends is the radar's idle frame with that accel: ACC_ACTIVE off, no standstill bits.

| Rule | Test |
|---|---|
| A read request races only the idle frames of a stopped car's radar. | `test_a_calibration_request_races_only_the_radars_idle_frames_of_a_stopped_car` |
| It never asks for acceleration, and is refused moving. | `test_a_calibration_request_never_asks_for_acceleration` |
| It is never a command, and a command never races an idle frame. | `test_a_calibration_request_is_never_a_command` |
| The idle-frame check needs the race, the radar's cruise off and a standstill. | `test_race_idle` |

A frame sent late must not still be waiting when the radar's next frame starts: two senders of one ID that differ in
their data are a bit error, and both send again together until the panda is error passive (the owner's drive 00000200:
17 bit errors at a time, transmit error count 127, during the measurement). The panda takes its frame back before the
earliest that the radar's next frame can start, 1 ms ahead of the earliest it has started so far, and does not place
one where it could not be done by then. That holds for a frame left over when the measurement ends. A drop that is
already due is done at once: the timer does not match a compare value it has passed.

An answer moves the hold when nothing was known, when it is the read in use, when it is the last stop's answer, or when
it is one of the four reads a Mitsubishi PCM can have. Any other answer is reported and waits for a second stop to agree.
A read the radar's own frame covers cannot be placed by a late frame, on either side of it. When the echo followed ours
everywhere else and exactly one of the four reads is in that stretch, that read is the answer; with none, the stretch is
held for as it is. Such an answer is a guess: it does not move the hold off a read that a stop of the same drive bounded,
and the first bounded answer replaces it when nothing else agreed with it. A PCM whose answers move with the radar's frame checks every frame and is not held for, and stays so.
These are panda rules (`race_cal.h`), tested in panda's `tests/test_race_cal.py`
(`test_ours_is_never_pending_as_the_radars_next_frame_starts`, `test_a_read_at_the_radars_frame_is_the_slots_read_there`,
`test_one_answer_off_the_slots_reads_moves_no_hold`, `test_a_guess_never_moves_the_hold_off_a_read_that_was_bounded`). They decide when a measuring frame is sent and where the hold is;
what a race frame holds is safety's, as above.

Until the read is measured, or handed over from an earlier drive (request 0xad, which only places the hold), openpilot
sends no accel requests, so nothing is raced and the radar's own cruise has the car. `mazda_race_echo` (one copy) reads
the echo; it places the hold and decides nothing that is sent. A lost race moves the read as a backstop (`race_read.h`).

The dash lead (`mazda_shadow_build`, 0x21C) copies the radar's CRZ_CTRL with openpilot's lead put in. It does that only
while controls are allowed and the radar shows cruise active. Every other bit, the radar's warnings included, is the
radar's (`test_the_copy_carries_openpilots_lead_and_nothing_else`, `test_no_copy_unless_openpilot_has_the_car`).

These frames go out without passing `safety_tx_hook`:

| Frame | Built by | Checked by |
|---|---|---|
| race frame (0x21B) | `mazda_race_build` | both safety copies |
| dash lead copy (0x21C) | `mazda_shadow_build` | both safety copies |
| hold frames (`0x21A << 18`, extended, 8 zero bytes) | panda `race_hold_frame`, from the slot | the slot, by the core when the mode is set (see 1 below) |

## Radar teardown (`LONG`)

openpilot sends UDS DiagnosticSessionControl to the radar (0x764). The programming session silences it, and openpilot
sends the radar's frames itself, on both sides of the harness. **The radar's AEB is off while it is silenced.** The
camera's AEB (0x25D) is never touched in any mode. Tests are in `TestMazdaRadarTeardownSafety`.

| Rule | Test |
|---|---|
| UDS: only tester present (3E 80) and session control, on the radar's address and bus. The default session (01) any time; the programming session (02), which silences the radar, only at a standstill. | `test_radar_uds_allowlist`, `test_programming_session_only_at_a_standstill` |
| Replaced radar frames must match captured patterns; CRZ_INFO is stock standby byte for byte, or an accel checked like any longitudinal port. | `test_stock_crz_info_standby_is_byte_exact`, `test_unexpected_radar_tracks_blocked` |
| Cruise state comes from PEDALS (CRZ_CTRL is gone); controls arm only on an engage button inside a 10-frame window, and cancel exits at once. | `test_cruise_without_button_never_arms`, `test_button_window_expires`, `test_cancel_exits_controls_at_once` |
| Main off lands after a 10-frame debounce. | `test_main_off_lands_after_the_debounce` |
| On the angle EPS: the teardown's rx checks and TX list plus the angle rules. | `test_mazda_angle.py` `TestMazdaAngleTeardownSafety` |

## Angle EPS (`ANGLE`)

The EPS runs our own firmware and takes angle frames on 0x243 (protocol in `docs/mazda-eps-angle-m1.md`). Tests are in
`test_mazda_angle.py`.

| Rule | Test |
|---|---|
| Only well-formed frames: every bit outside counter, mode and target pinned, checksum holds. Torque configs refuse every angle frame. | `TestMazdaTorqueConfigRejectsAngle` |
| Upstream's vehicle-model angle limits, a 250 deg/s rate cap, and the EPS's absolute cap. | `test_lateral_accel_limit_exact`, `test_rate_cap_at_a_crawl`, `test_cap_at_a_crawl` |
| DRIVE only on fresh EPS feedback (0x6B2) from a known firmware build and calibration (0x6B3), with a fresh wheel angle and speed. | the `test_gate_*` tests |
| Never a repeated counter. | `test_release_keeps_the_counter_rule` |
| After openpilot stops: STANDBY only, for at most 100 ms or until the camera's next frame. | `test_release_window_boundary`, `test_release_ends_on_the_camera` |

The EPS's telemetry is read through `rx_unchecked`: when it is missing, DRIVE stays out but the mode stays valid.

## What looks off

Nothing here is fixed yet unless it says so.

1. **Hold frames skip `safety_tx_hook`.** The panda sends them from its CAN interrupt, where running both copies of the
   hook for each frame would eat into a hold timed in microseconds. Each frame is fully set by the race slot, and the
   core checks that slot when the mode is set. But the hold's limits (at most 24 frames and 4 ms each time) are the
   panda's (`race_bus_hold.h`), not safety's.
2. **The hold delays every frame above 0x21A** on the powertrain bus while it runs, and transmit pause is off on that
   bus. We count hold hits and misses, but haven't listed which ECUs' frames wait, or how much delay their receivers
   tolerate.
3. **The race keeps openpilot's accel during a gas press, on purpose.** Upstream allows only the inactive value then
   (`get_longitudinal_allowed`). We cap braking at the radar's and let positive accel through, because the PCM
   arbitrates the pedal itself, as it does for stock cruise:
   - It drives the larger of the pedal's and the cruise demand (PX2G `FUN_092da3bc`, `FUN_092fdc34`; PW8G
     `FUN_091293e4`, capped by the speed limiter).
   - It clears BRAKE_REQUEST while the pedal's demand is larger or the pedal is past 90 %, and never sets it above
     60 % pedal.
   - Stock keeps its command through a press (route `98673c0899e64dff/0000019c` t+60: the PCM echoed the radar's
     -0.24 while the driver gained 5 km/h).
   - Dropping the race for a press handed the car to the radar and back on every flicker of the pedal
     (`7c735af5fce56485/00000260` t+320.9).

   The evidence is in the comment above `mazda_race_allowed`.
4. **AEB under the race depends on the panda copying the radar's frame correctly.**
   - The ACC-only pattern comes from the Mazda 6 radar's firmware and 81 h of logs; the CX-5 radar's firmware wasn't
     available.
   - A missed race frame costs the brake ECU one radar frame (20 ms).
   - The logs hold four of the radar's pre-AEB warnings (CRZ_CTRL `FCW_DISPLAY` 3, `FCW_ALARM` 7, 0.4 s each), all
     with cruise off. Through each, CRZ_INFO kept the plain pattern and its checksum, and the warning was only in
     CRZ_CTRL, which the dash copy passes through untouched.
   - No log has the radar braking. If its emergency frames sum differently, the rx check fails and controls drop, so
     the radar's frames go through untouched. That fails safe, but openpilot would disengage during AEB.
5. **No timeout at a standstill, and the hold there outlasts controls.** With openpilot quiet, the race holds the
   car stopped until the radar leaves ACC (the brake, a cancel) or the car moves (the gas).
   - It used to end when controls did. The heartbeat ends them 3 s after openpilot stops being engaged, with the radar
     still in ACC, and no cancel comes: openpilot is dead, or withholds it while the cruise brake is on
     (`carcontroller.py`, `braking_through`). At a stop the radar had not planned, its go command then reached the
     PCM. That command drives a stopped car off: a tester's first drive, 2026-12-09, before there was a hand-back.
     The controls exit itself is from review, not from a drive.
   - So this is the one frame the panda sends on openpilot's behalf without controls. It is never positive and never
     above -0.6 m/s2, needs a standstill and the radar in ACC, and is built only from a request past 60 ms, which the
     panda offers only to a race it is already in (`race.h`): nothing can start it.
   - What it does not cover: a mode change, and the heartbeat lost for 5 s (pandad or the device gone), which sets
     SILENT. Both reset the race (`race_reset`), the panda stops sending, and the radar's command has the car. Closing
     that takes the panda cancelling the radar's cruise before it goes silent, which is not built.
6. **Teardown sends UDS from the car's safety mode,** where upstream's ECU disables (`disable_ecu`) run before pandad
   switches to the car's mode. The programming session, which turns the radar's AEB off, is now refused while moving.
   The relay check is still off for every replaced radar address, so the panda wouldn't notice the radar coming back.
7. **`EPS_HW` is on for every Mazda,** with 1.65 times upstream's max torque. The EPS measurements behind it belong next
   to the code.
8. **Mutation testing leaves 9 survivors**, all in our files, and no test can catch them: each changes a value that is
   pinned, saturated or unused.
9. Out of scope here: Volkswagen MEB changes are in the same branch and stay there.

Fixed while writing this:
- the bench probe (bit 32 and the panda's USB requests 0xaa to 0xac) is gone;
- teardown on the angle EPS had no tests;
- a comment said the race frame goes out 4 ms after the radar's (the delay is 0);
- the programming session was allowed while moving;
- nothing checked the hold frames' slot;
- eight mutants survived that tests now catch (the angle gate's lost frame next to the counter wrap and its pages,
  the ACC-only pattern's bit 40, and four exact boundaries).

## How it is checked

```
opendbc/safety/tests/behaviour_lock/lock.py check   # behaviour unchanged (below)
opendbc/safety/tests/test.sh                        # the suite, then 100% line and branch coverage on every safety file
opendbc/safety/tests/misra/test_misra.sh            # MISRA (panda: tests/misra/test_misra.sh)
opendbc/safety/tests/mutation.py                    # mutation, every safety file
```

The behaviour lock records every call the Mazda and default safety tests and a seeded fuzz over every Mazda param
make into libsafety (3.2 M calls), with the state fields each call changed, and compares one digest per test with
`behaviour_lock/mazda.lock`. Refactors leave it unchanged:

- Splitting `mazda.h` by feature left every call identical.
- Removing the probe changed only race cases with bit 32 set. With it set, every fuzz case now matches the same param
  without it, call for call.
- In the panda, splitting `race.h` left the preprocessed firmware's definitions identical, except `race_cur_slot`,
  now declared in `race_declarations.h`.

Behaviour changes show up the same way. The standstill rule for the programming session changed only the UDS
allowlist test and fuzz cases with `LONG`. The hold check changed no call, only how many bytes the redundancy test
flips (the setup struct gained a field).
