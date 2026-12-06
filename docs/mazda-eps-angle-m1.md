# Mazda EPS angle mode (protocol M1): the opendbc and panda side

Status: written and bench-tested only (unit, stack and negative-control tests in this repo). Nothing here
has run on a car, an EPS, a comma device or a CAN bus.

The wire protocol is zoompilot-research `eps_angle/spec/protocol_m1.md`, revision 2: the 0x243 command
frame of revision 1, telemetry layout 2 (0x6B2 ARMED, counter restart, paged 0x6B3). This page covers what
this repo adds on top of it: detection, the frame builder, the controller's state machine, the telemetry
interlock and the panda rules.

## What was added

| file | change |
|---|---|
| `opendbc/dbc/mazda_2017.dbc` | `CAM_LKAS` (0x243): `ANG_MARKER`, `ANG_MODE`, `ANG_RSVD`, `ANG_TARGET`, overlaid on the existing bits. New `EPS_ANGLE_FB` (0x6B2, bit 41 `ARMED`) and `EPS_ANGLE_STATUS` (0x6B3, layout 2, multiplexed on `PAGE`). Every existing signal decodes as before. |
| `opendbc/car/mazda/angle.py` (new) | M1 constants, the 0x243 and telemetry checksums, layout 2 decoders (every 0x6B3 page), `AngleFeedback` (the telemetry interlock) and `AngleSender` (STANDBY / DRIVE and the limits). |
| `opendbc/car/mazda/values.py` | `MazdaFlags.ANGLE_EPS = 128`, `MazdaSafetyFlags.ANGLE = 8`, `ANGLE_EPS_FW`, FW regex admits `+`, the angle image added to `STEER_TO_ZERO_EPS_FW`, the alert timing in `CarControllerParams`. |
| `opendbc/car/mazda/fingerprints.py` | `KSD5+3210X+C+00` on the CX-5 2022 EPS list. |
| `opendbc/car/mazda/interface.py` | Detection and CarParams wiring; raw 0x6B2 / 0x6B3 go to `AngleFeedback`, not the CANParser. |
| `opendbc/car/mazda/mazdacan.py` | `create_angle_control(packer, frame, mode, target)`. |
| `opendbc/car/mazda/carcontroller.py` | With `ANGLE_EPS`: an angle frame every frame instead of the torque frame, torque always 0. |
| `opendbc/car/mazda/carstate.py` | The panda's refused DRIVE frames, the feedback update, the angle faults. `steeringAngleDeg` stays 0x082. The decoded 0x6B3 pages sit in `CS.angle_fb.pages` (no capnp field carries them yet; the raw frames are in the CAN log). |
| `opendbc/safety/modes/mazda.h` | `MAZDA_PARAM_ANGLE`, the angle rx/tx rules, the DRIVE gate, 0x082 as an rx check in the angle configs, and one new rule in the torque configs (no marker). |
| `opendbc/safety/declarations.h`, `safety.h` | An optional `rx_unchecked` hook, NULL in every other mode, and the new `SafetyState` / `SafetySetup` fields. |

Tests:

| file | what |
|---|---|
| `opendbc/car/mazda/tests/test_mazda_angle.py` | golden frames, telemetry decode against the spec's decode, the spec's telemetry streams against the receiver contract, DBC, detection, `AngleFeedback`, `AngleSender` |
| `opendbc/car/mazda/tests/test_mazda_angle_stack.py` | CarInterface + panda + a behavioural EPS stand-in, end to end |
| `opendbc/car/mazda/tests/test_mazda_angle_torque_unchanged.py` | stock torque path: frame bytes and every panda decision hashed against a fixture made on the tree before this work (0129ba362f) |
| `opendbc/safety/tests/test_mazda_angle.py` | every panda reject path, exact vehicle-model boundaries, the gate, the spec's telemetry streams, the spec's row |
| `opendbc/safety/tests/mazda_angle_negative_controls.py` | 65 deliberate bugs in the angle path, each must fail a test (`--all` lists every failing test) |
| `opendbc/car/mazda/tests/gen_golden_m1.py` | regenerates `golden_m1/` from the spec (read only); `--check` reports a stale copy |
| `opendbc/car/mazda/tests/golden_m1/` | verbatim copies of the spec's `frames_m1.json`, `logged_243.json` (SHA256 checked) and `telemetry_m1.json` (layout 2 streams per scenario and the spec's decode of every frame), all from `gen_golden_m1.py` |

## Detection

The modified image reports F188 `KSD5+3210X+C+00` (stock `KSD5-3210X-C-00`). The interface then:

- `KSD5+3210X+C+00` on `MAZDA_CX5_2022`: `ANGLE_EPS`, `steerControlType = angle`, safety param `EPS_HW | ANGLE` (plus `LONG` with alpha long). It also keeps `STEER_TO_ZERO_EPS`.
- any other EPS version with a `+` in it, or the angle image in any other body: `dashcamOnly`. The panda row is the CX-5 2022's vehicle model, and an unknown modified image's torque behaviour is unknown.
- every stock EPS: unchanged.

F188 is the same for every build of the angle image, so the build is checked at run time, on both the car side and the panda: DRIVE needs a 0x6B3 IDENT page with `BUILD 0x02`, and every 0x6B3 must be `LAYOUT 2`, a page layout 2 has (0-4), and IDENT if its counter is 0 (a run starts with IDENT). Any other 0x6B3 blocks DRIVE until the panda mode is set again (car side: `steerFaultPermanent`). A revision 1 EPS (layout 1) fails this on its first 0x6B3.

## The frame

Every 0x243 an angle car sends is an M1 frame: `LKAS_REQUEST` 0x800 (zero torque), marker 5, mode STANDBY (1) or DRIVE (2), reserved 0, the target in 0.1 deg with the sign and zero of 0x082, every other bit 0, the EPS's checksum. `mazdacan.create_angle_control` reproduces the six buildable frames of `frames_m1.json` byte for byte. It refuses to build mode 0 or 3 or a target outside 14 bits.

## Telemetry layout 2 and freshness

0x6B2 and 0x6B3 go out together every 3rd EPS tick (12 ms), only in angle mode while the EPS's hook is called. Both counters are 0 on the first frame of a run (after power-up, any stock-mode tick, or a call gap), then 1..15 with next(c) = c % 15 + 1; 0 never appears inside a run. Both sides apply the same rule to each good 0x6B2 (checksum, length 8, bus 0):

| counter | effect |
|---|---|
| 0 | a new run: everything before it stops counting (freshness, the controller's hold); this frame is the first of a new sequence |
| next(previous) | continues the sequence |
| anything else (missed, repeated, first ever seen) | breaks it: the frame is the start of nothing |

A 0x6B2 is fresh when it is at least the second frame of an unbroken sequence, counter 0 counting as the first: counter 0 then 1 is fresh at 1; after a jump two continuous frames are needed. DRIVE is allowed only while the latest good 0x6B2 is fresh, at most 36 ms old (three periods; the controller uses two carState frames), and shows `ARMED` 1, `REF_LATCHED` 1, `FAULT` 0. Any later good 0x6B2 that is not fresh or not all three takes DRIVE away at once. A 0x6B2 with a bad checksum is ignored; the next good one then shows a jump.

## Engage sequence

Per control frame (100 Hz), `AngleSender.update`:

1. Not engaged: STANDBY with target = the wheel angle (0x082, rounded to 0.1 deg, clipped to 470 deg). While openpilot is not controlling, the panda refuses it and forwards the camera's stock frame, as it does for torque frames. The EPS is in stock mode then and sends nothing.
2. Lateral active: STANDBY continues. The EPS takes it, arms, and starts a telemetry run (counter 0, IDENT). The hold counts frames during which the feedback is ready (fresh, `ARMED`, `REF_LATCHED`, no `FAULT`, the right build, no gross angle mismatch), `REASON` is `NO_REQUEST`, and the panda refused no DRIVE. Any other frame, and any frame in which a counter 0 arrived, resets the hold.
3. After 5 such frames, and with the wheel inside the vehicle-model angle limit at the current speed: DRIVE. `ARMED` is what proves the EPS took a STANDBY; the 5-frame hold stays as an extra. The first target is one jerk-limited step from the last STANDBY target, which is what the panda holds as its last angle.
4. In DRIVE, each target is `apply_steer_angle_limits_vm` at ENGINE_DATA speed (the panda's speed source) with the CX-5 2022 model: 3.6 m/s^2, 3.6 m/s^3, 470 deg.
5. DRIVE continues while the feedback stays ready and the EPS reports `STEERING` or `AUTHORITY_ZERO`. It gets 10 frames after the switch to report `STEERING` (`NO_REQUEST` in that window is normal). A counter 0 drops DRIVE at once, even if the new run is already fresh again within the same carState frame.

The panda's limits at a few speeds (vehicle model at speed - 1 m/s, float32, from `panda_angle_limits`):

| speed | max angle | max step per frame |
|---|---|---|
| 10 km/h | 470.0 deg (cap) | 31.9 deg |
| 30 km/h | 193.0 deg | 2.0 deg |
| 60 km/h | 47.2 deg | 0.5 deg |
| 100 km/h | 20.3 deg | 0.3 deg |
| 120 km/h | 15.9 deg | 0.2 deg |

## Fault paths

Car side (DRIVE drops to STANDBY on the next frame, then the hold starts over):

| condition | effect |
|---|---|
| lateral inactive | STANDBY at the wheel |
| no fresh 0x6B2 for more than 2 frames, or the latest good 0x6B2 not fresh (jump, repeat, counter 0) | STANDBY |
| counter 0 (a new run: call gap or stock period on the EPS) | STANDBY, hold starts over |
| 0x6B2 bad checksum or length | frame ignored (counted in `bad_frames`) |
| `ARMED` 0, `REF_LATCHED` 0 or `FAULT` 1 in the latest good 0x6B2 | STANDBY at once |
| `REASON` not `STEERING` / `AUTHORITY_ZERO` after the 10-frame window | STANDBY (`not_running`) |
| no 0x6B3 IDENT page yet | no DRIVE |
| 0x6B3 with another layout, another build on IDENT, page 5-7, or a run not starting on IDENT | no DRIVE for the drive, `steerFaultPermanent` |
| `REASON CAL_INVALID` with `FAULT` | `steerFaultPermanent` |
| `THETA` vs 0x082 off by more than 10 deg + 25 % for 10 frames | STANDBY (not sticky) |
| the panda refused a DRIVE frame (loopback src 192) | STANDBY |
| lateral active, not in DRIVE for 1 s, at 12 mph or more | `steerFaultTemporary` |
| `STEER_RATE.LKAS_FAULT` (the EPS's own) | `steerFaultPermanent`, as for torque |

The car side never sends torque on an angle EPS: `apply_torque` is forced to 0 and the torque frame is not built.

Panda (`MAZDA_PARAM_ANGLE`), every 0x243 on bus 0 is refused unless all of:

- frame hygiene: `LKAS_REQUEST` 0x800, marker 5, reserved 0, mode 1 or 2, byte 2 = 0, byte 3 bits 7:6 = 0, byte 6 bits 5:0 = 0, checksum good. Torque frames fail this.
- `steer_angle_cmd_checks_vm(target, mode == DRIVE, {4700, 10, 100 Hz}, {slip -0.000621676, 18.1, 2.698})`: in STANDBY the target must be within the last six 0x082 samples plus or minus 0.1 deg; in DRIVE the lateral accel and jerk rows at speed - 1 m/s, controls allowed, and the 250 ms message-rate window.
- DRIVE only: absolute target at most 4700 (the model alone allows more below about 5 m/s).
- DRIVE only, the gate (`mazda_angle_drive_ready`): the latest good 0x6B2 fresh by the counter rule above (`MAZDA_ANGLE_FB_STREAK` 2), at most 36 ms old (`MAZDA_ANGLE_FB_MAX_AGE`), with `ARMED` 1, `REF_LATCHED` 1, `FAULT` 0; a good 0x6B3 IDENT page with `BUILD 0x02` seen and no good 0x6B3 this mode does not speak (sticky, see Detection); a 0x082 with a good checksum at most 50 ms old.
- openpilot controlling (unchanged rule).

On any refusal the panda's last angle is reset to the wheel, so the next DRIVE must start from the wheel again.

0x6B2 / 0x6B3 are read through the new `rx_unchecked` hook, which sees only messages that are not rx checks. They are not rx checks: their absence never sets `rx_checks_invalid` or exits controls, it only keeps DRIVE out. 0x082 is an rx check in the angle configs only (67 Hz, checksum checked in the hook, a bad one is ignored).

Torque configs (param 0, `EPS_HW`, `EPS_HW | LONG`): one rule added, any 0x243 with P+8 bits 10:0 non-zero is refused. openpilot's torque frames have those bits at 0 (the camera's `BIT_1` is bit 11), so every torque decision is unchanged; `test_mazda_angle_torque_unchanged.py` pins this, and every existing Mazda test passes unmodified.

## Choices stricter than the spec

- Counter 0 alone never allows DRIVE. protocol_m1.md 3 allows DRIVE on "the latest continuous (or ctr 0) 0x6B2"; here a counter 0 frame starts a sequence and the next continuous frame (12 ms later) allows it. A transmitter stuck repeating one counter-0 frame would otherwise count as fresh forever.
- After a jump, two continuous frames ("not fresh until two continuous frames"), the first frame ever seen included.
- Every 0x6B3 is checked for a page layout 2 has, and a counter-0 0x6B3 must be IDENT; both sticky like LAYOUT and BUILD.
- The latest good 0x6B2 decides: a frame that breaks the sequence takes DRIVE away even with its flags right.

## Still needed in the openpilot repo (not done here)

- Bump the `opendbc_repo` pin; push opendbc first (CLAUDE.md, deploy gotchas). No LFS objects were added.
- Rebuild the panda firmware from the new safety code and check it on a comma device's panda; the redundant safety copies, MISRA (cppcheck) and the 100 % coverage gate of `opendbc/safety/tests/test.sh` were not run here (gcovr and cppcheck are not installed; coverage was measured by hand, see the report).
- Lateral: `LatControlAngle` is chosen by `steerControlType`. `steerActuatorDelay` is the torque path's 0.14 s and needs a value for the EPS's angle loop. The sunnypilot / zoompilot torque features (torque tune v2, NNLC, lateral assist, torque seeds and the learners, the steer-to-zero arming UI) must be skipped or hidden for an angle car; they key on torque today.
- `selfdrived` alerts: the new `steerFaultTemporary` path (no DRIVE for 1 s) uses the existing alert; a dedicated "EPS angle mode unavailable" event would be clearer.
- An opt-out param (force the torque path on an angle EPS) does not exist; an unlisted or misplaced angle image is dashcam only. How the angle EPS treats stock torque frames is the spec's question and is not tested here.
- UI / docs: CARS.md is unchanged; a note for users that the modified EPS is detected automatically and is CX-5 2022 only.
- Process replay and model tests have no route with the angle EPS.
