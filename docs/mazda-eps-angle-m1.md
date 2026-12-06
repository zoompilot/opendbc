# Mazda EPS angle mode (protocol M1): the opendbc and panda side

Status: written and bench-tested only (unit, stack and negative-control tests in this repo). Nothing here
has run on a car, an EPS, a comma device or a CAN bus.

The wire protocol is zoompilot-research `eps_angle/spec/protocol_m1.md`, revision 2.1: the 0x243 command
frame of revision 1, telemetry layout 2 (0x6B2 ARMED, counter restart, paged 0x6B3), closing frames and
BUILD 0x03. This page covers what this repo adds on top of it: detection, the frame builder, the
controller's state machine, the telemetry interlock, openpilot's own reference check and the panda rules.

## What was added

| file | change |
|---|---|
| `opendbc/dbc/mazda_2017.dbc` | `CAM_LKAS` (0x243): `ANG_MARKER`, `ANG_MODE`, `ANG_RSVD`, `ANG_TARGET`, overlaid on the existing bits. New `EPS_ANGLE_FB` (0x6B2, bit 41 `ARMED`) and `EPS_ANGLE_STATUS` (0x6B3, layout 2, multiplexed on `PAGE`). Every existing signal decodes as before. |
| `opendbc/car/mazda/angle.py` (new) | M1 constants, the 0x243 and telemetry checksums, layout 2 decoders (every 0x6B3 page), `AngleFeedback` (the telemetry interlock), `RefCheck` (THETA against 0x082) and `AngleSender` (STANDBY / DRIVE, the limits and the 250 deg/s cap). |
| `opendbc/car/mazda/values.py` | `MazdaFlags.ANGLE_EPS = 128`, `MazdaSafetyFlags.ANGLE = 8`, `ANGLE_EPS_FW`, FW regex admits `+`, the angle image added to `STEER_TO_ZERO_EPS_FW`, the alert timing in `CarControllerParams`. |
| `opendbc/car/mazda/fingerprints.py` | `KSD5+3210X+C+00` on the CX-5 2022 EPS list. |
| `opendbc/car/mazda/interface.py` | Detection and CarParams wiring; raw 0x6B2 / 0x6B3 go to `AngleFeedback`, not the CANParser, and so does 0x082 (also parsed as before), in arrival order. |
| `opendbc/car/mazda/mazdacan.py` | `create_angle_control(packer, frame, mode, target)`. |
| `opendbc/car/mazda/carcontroller.py` | With `ANGLE_EPS`: an angle frame every frame instead of the torque frame, torque always 0. |
| `opendbc/car/mazda/carstate.py` | The panda's refused DRIVE frames, the feedback update (with the 0x240 torque), the angle faults, the reference check as `steerFaultTemporary`. `steeringAngleDeg` is 0x082 plus the slewed offset estimate (THETA's frame); raw 0x082 is `CS.sas_deg`. The decoded 0x6B3 pages sit in `CS.angle_fb.pages` (no capnp field carries them yet; the raw frames are in the CAN log). |
| `opendbc/safety/modes/mazda.h` | `MAZDA_PARAM_ANGLE`, the angle rx/tx rules, the DRIVE gate, 0x082 as an rx check in the angle configs, and one new rule in the torque configs (no marker). |
| `opendbc/safety/declarations.h`, `safety.h` | An optional `rx_unchecked` hook, NULL in every other mode, and the new `SafetyState` / `SafetySetup` fields. |

Tests:

| file | what |
|---|---|
| `opendbc/car/mazda/tests/test_mazda_angle.py` | golden frames, telemetry decode against the spec's decode, the spec's telemetry streams against the receiver contract (closing frames, refused frames), DBC, detection, `AngleFeedback`, `RefCheck`, `AngleSender` |
| `opendbc/car/mazda/tests/test_mazda_angle_stack.py` | CarInterface + panda + a behavioural EPS stand-in (closing frames, latched offset, sign flip), end to end |
| `opendbc/car/mazda/tests/test_mazda_angle_torque_unchanged.py` | stock torque path: frame bytes and every panda decision hashed against a fixture made on the tree before this work (0129ba362f) |
| `opendbc/safety/tests/test_mazda_angle.py` | every panda reject path, exact vehicle-model boundaries, the gate, the spec's telemetry streams, the spec's row |
| `opendbc/safety/tests/mazda_angle_negative_controls.py` | 66 deliberate bugs in the angle path, each must fail a test (`--all` lists every failing test) |
| `opendbc/car/mazda/tests/gen_golden_m1.py` | regenerates `golden_m1/` from the spec (read only); `--check` reports a stale copy |
| `opendbc/car/mazda/tests/golden_m1/` | verbatim copies of the spec's `frames_m1.json`, `logged_243.json` (SHA256 checked) and `telemetry_m1.json` (16 scenarios: the frames on the bus per tick, `null` where can_transmit refused one, the refused ones listed apart; the spec's decode of every frame), all from `gen_golden_m1.py` |

## Detection

The modified image reports F188 `KSD5+3210X+C+00` (stock `KSD5-3210X-C-00`). The interface then:

- `KSD5+3210X+C+00` on `MAZDA_CX5_2022`: `ANGLE_EPS`, `steerControlType = angle`, safety param `EPS_HW | ANGLE` (plus `LONG` with alpha long). It also keeps `STEER_TO_ZERO_EPS`.
- any other EPS version with a `+` in it, or the angle image in any other body: `dashcamOnly`. The panda row is the CX-5 2022's vehicle model, and an unknown modified image's torque behaviour is unknown.
- every stock EPS: unchanged.

F188 is the same for every build of the angle image, so the build is checked at run time, on both the car side and the panda: DRIVE needs a 0x6B3 IDENT page with `BUILD 0x03` (revision 2.1; a revision 2 image, 0x02, is refused), and every 0x6B3 must be `LAYOUT 2`, a page layout 2 has (0-4), and IDENT if its counter is 0 (a run starts with IDENT). Any other 0x6B3 blocks DRIVE until the panda mode is set again (car side: `steerFaultPermanent`). A revision 1 EPS (layout 1) fails this on its first 0x6B3.

## The frame

Every 0x243 an angle car sends is an M1 frame: `LKAS_REQUEST` 0x800 (zero torque), marker 5, mode STANDBY (1) or DRIVE (2), reserved 0, the target in 0.1 deg with the sign and zero of 0x082, every other bit 0, the EPS's checksum. `mazdacan.create_angle_control` reproduces the six buildable frames of `frames_m1.json` byte for byte. It refuses to build mode 0 or 3 or a target outside 14 bits.

## Telemetry layout 2 and freshness

0x6B2 and 0x6B3 go out together, 0x6B2 first, every 3rd EPS tick (12 ms), only in angle mode while the EPS's hook is called. Revision 2.1 adds the closing frame: on the tick ARMED falls, a call gap is predicted, or a fault latches, both go out at once, off the divider, with the next counter and page, and the divider restarts (the next frame 12 ms later). So the last frame before a gap or a stock period shows ARMED 0, and frames can be 4 or 8 ms apart around one. The EPS drops a frame can_transmit refuses (mailbox busy, bus off) without changing any state: the receiver sees a counter jump. Both counters are 0 on the first frame of a run (after power-up, any stock-mode tick, or a call gap), then 1..15 with next(c) = c % 15 + 1; 0 never appears inside a run. Both sides apply the same rule to each good 0x6B2 (checksum, length 8, bus 0):

| counter | effect |
|---|---|
| 0 | a new run: everything before it stops counting (freshness, the controller's hold); this frame is the first of a new sequence |
| next(previous) | continues the sequence |
| anything else (missed, repeated, first ever seen) | breaks it: the frame is the start of nothing |

A 0x6B2 is fresh when it is at least the second frame of an unbroken sequence, counter 0 counting as the first: counter 0 then 1 is fresh at 1; after a jump two continuous frames are needed. DRIVE is allowed only while the latest good 0x6B2 is fresh, at most 36 ms old on the panda's clock (three periods), and shows `ARMED` 1, `REF_LATCHED` 1, `FAULT` 0. Any later good 0x6B2 that is not fresh or not all three takes DRIVE away at once; a closing frame is such a frame (ARMED 0, continuous counter), so DRIVE ends on it. If the closing 0x6B2 itself is refused by the EPS's transmitter, the last armed frame keeps DRIVE for its 36 ms and no longer; the EPS needs a STANDBY after any disarm, so a DRIVE in that window is not acted on (spec, [inferred]). A 0x6B2 with a bad checksum is ignored; the next good one then shows a jump. A refused 0x6B2 costs DRIVE for up to three frame periods (the jump), which under bus load would mean STANDBY and the hold again; untested on a bus.

Ages on the car side are on the host's CAN batch clock (the `t` of each batch pandad sends, which card drains several at a time), never on carState update counts: host delivery jitters by up to 43 ms on a comma device (honda_review RESPONSE 5). The car side keeps DRIVE off once the latest fresh 0x6B2 is more than 100 ms of batch time old, and otherwise leaves the 36 ms to the panda, which stamps each frame with its MCU microsecond timer in the CAN RX interrupt (`safety_rx_hook`, `microsecond_timer_get()`) before the frame is queued for the host, and checks the age with the same timer in the TX hook. So the panda's 36 ms is not touched by USB/SPI batching, and a DRIVE it refuses inside the jitter comes back as a refusal and ends DRIVE on the car side. Every other count on the car side counts frames or counters: the 0x6B2 streak, the 0x082 pairing counter, the hold, the mismatch frames, the reference check's pairs. The engage window gets 10 DRIVE frames and at least 100 ms of batch time.

## openpilot's reference check (`RefCheck`)

The EPS latches its angle reference once per ignition and cannot see an error in it: it steers to the target minus the error, holds it, and the error can mask a later sign flip from its own mismatch check (spec REPORT known limit 3, control/rev2 6). openpilot compares `d = THETA (0x6B2) - 0x082` itself:

- Pairing: each latched 0x6B2 with the mean of the 0x082 frames before and after it in arrival order, only across a continuous 0x082 counter and good checksums. The residual skew is about 7.5 ms plus the sensor's own lag; the rate term below covers it.
- Offset gate: the median of d over the last 50 quiet pairs (`|RATE| <= 3 deg/s`, `|0x240 torque| <= 5` counts, `|0x082| <= 15 deg`), started over on every new run and every new reference. No DRIVE until it exists (about 0.75 s of quiet wheel after a run starts), none while `|offset| > 1.5 deg`. Not latching: it follows the latest quiet pairs. Data: with the first-drive calibration's still-wheel latch, the logged latch error is at most 1.26 deg (dev) and 0.90 (held out).
- Consistency check, every pair once the offset is known: `|d - offset| > 4 deg + 30 ms x |RATE| + 0.05 deg x |torque|` on 8 pairs in a row (about 0.1 s) drops to STANDBY. Relative to the offset, so a constant offset alone never trips it (any size; the offset gate deals with that). The worst sustained excess on 82.7 h of logs is 3.13 deg (dev) and 2.28 (held out) for that bound shape; the firmware's own static term is 6 deg.
- Temporary: the trip clears by itself once 25 pairs in a row sit within 1 deg of the offset frozen at the trip (kept across a new run of the same reference; any other pair starts the count over), at `|RATE| <= 20 deg/s`, spread over at least 3 deg of 0x082. A sign flip cannot do that (its `d - offset` is -2 x the wheel's distance from where it flipped, inside 1 deg only within 0.5 deg of one angle), a transient glitch or a skew burst can. `REF_LATCHED` 0 clears it as well. Never latched until restart (honda_review RESPONSE 2: a latching openpilot-side check blocked a whole drive).
- Shown as `steerFaultTemporary` (offset over the gate or tripped), at once and at any speed. While the estimate or the measured angle's slew is all that is missing (about 1.5 s after each new run), the generic 1 s no-DRIVE alert waits 5 s instead. The estimate, the latest d, the trip and the trip count sit in `CS.angle_fb.ref`.
- Gate and measure in THETA's frame. openpilot's measured angle (`steeringAngleDeg`) is 0x082 plus `meas_offset`, which moves toward the estimate (clipped to 1.5 deg) at most 2 deg/s, is held when there is no estimate (telemetry gone, a new run) and starts at 0. DRIVE waits until it is within 0.2 deg of the estimate. The lateral stack then plans in the frame the EPS closes its loop in, so a latched offset is not a standing target error; the residual estimate error is a constant angle offset, which paramsd learns as it does any SAS offset. The sender keeps raw 0x082: STANDBY targets, the max-angle check, and the first DRIVE target (the panda measures 0x082). DRIVE targets are in THETA's frame, within 1.5 deg of the panda's frame, and the panda's VM checks are relative (step from its last angle), so it passes them. Rejected alternative: keep 0x082 as measured and add the estimate to the target: the same panda behaviour, but every consumer of carState (paramsd, torqued, the planner's curvature) then sees an angle the EPS does not hold.
- Recovery from a latch beyond the gate: only a new reference. The EPS unlatches on its own ANGLE_MISMATCH (beyond 6 deg plus rate for 40 ms; in angle mode that latches a fault until STANDBY, in stock mode it re-latches silently) or at power-up. openpilot cannot provoke either safely: the mismatch needs the EPS's two sensors to disagree beyond its rate allowance, which only a very fast or fought wheel motion produces (parking turns at 500-800 deg/s on the logs). So the driver restarts the car.

## Engage sequence

Per control frame (100 Hz), `AngleSender.update`:

1. Not engaged: STANDBY with target = the wheel angle (0x082, rounded to 0.1 deg, clipped to 470 deg). While openpilot is not controlling, the panda refuses it and forwards the camera's stock frame, as it does for torque frames. The EPS is in stock mode then and sends nothing.
2. Lateral active: STANDBY continues. The EPS takes it, arms, and starts a telemetry run (counter 0, IDENT). The hold counts frames during which the feedback is ready (fresh, `ARMED`, `REF_LATCHED`, no `FAULT`, the right build, no gross angle mismatch, the reference check passed), `REASON` is `NO_REQUEST`, and the panda refused no DRIVE. Any other frame, and any frame in which a counter 0 arrived, resets the hold.
3. After 5 such frames, and with the wheel inside the vehicle-model angle limit at the current speed: DRIVE. `ARMED` is what proves the EPS took a STANDBY; the 5-frame hold stays as an extra. The first DRIVE target is exactly the last STANDBY target (0x082), which the EPS took as its last accepted target and the panda holds as its last angle; the rate limits apply from the next frame. Every engage goes this way, including after a closing frame, a call gap or a disengage.
4. In DRIVE, each target is `apply_steer_angle_limits_vm` at ENGINE_DATA speed (the panda's speed source) with the CX-5 2022 model: 3.6 m/s^2, 3.6 m/s^3, 470 deg, and at most 250 deg/s (2.5 deg per frame). The model's jerk limit allows more below about 6.4 m/s (10047 deg/s at 1 m/s, 634 at 4, 285 at 6), so the cap binds only there. The panda does not check the 250 deg/s.
5. DRIVE continues while the feedback stays ready and the EPS reports `STEERING` or `AUTHORITY_ZERO`. It gets 10 frames and 100 ms of batch time after the switch to report `STEERING` (`NO_REQUEST` in that window is normal). A counter 0 drops DRIVE at once, even if the new run is already fresh again within the same carState frame.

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
| no fresh 0x6B2 for more than 100 ms of batch time (the panda: 36 ms on its clock), or the latest good 0x6B2 not fresh (jump, repeat, counter 0) | STANDBY |
| counter 0 (a new run: call gap or stock period on the EPS) | STANDBY, hold starts over |
| 0x6B2 bad checksum or length | frame ignored (counted in `bad_frames`) |
| `ARMED` 0, `REF_LATCHED` 0 or `FAULT` 1 in the latest good 0x6B2 | STANDBY at once |
| `REASON` not `STEERING` / `AUTHORITY_ZERO` after the 10-frame window | STANDBY (`not_running`) |
| no 0x6B3 IDENT page yet | no DRIVE |
| 0x6B3 with another layout, another build on IDENT, page 5-7, or a run not starting on IDENT | no DRIVE for the drive, `steerFaultPermanent` |
| `REASON CAL_INVALID` with `FAULT` | `steerFaultPermanent` |
| `THETA` vs 0x082 off by more than 10 deg + 25 % for 10 frames | STANDBY (not sticky) |
| no still-wheel offset estimate yet (each new run, each new reference), or the measured angle not yet slewed to it | no DRIVE |
| `|offset|` over 1.5 deg | no DRIVE, `steerFaultTemporary` (not latching) |
| `|THETA - 0x082 - offset|` over 4 deg + 30 ms of rate + 0.05 deg per torque count for 8 pairs | STANDBY, `steerFaultTemporary` until THETA follows 0x082 again over 3 deg of wheel, or `REF_LATCHED` 0 |
| the panda refused a DRIVE frame (loopback src 192) | STANDBY |
| lateral active, not in DRIVE for 1 s (5 s while only the estimate is pending), at 12 mph or more | `steerFaultTemporary` |
| `STEER_RATE.LKAS_FAULT` (the EPS's own) | `steerFaultPermanent`, as for torque |

The car side never sends torque on an angle EPS: `apply_torque` is forced to 0 and the torque frame is not built.

Panda (`MAZDA_PARAM_ANGLE`), every 0x243 on bus 0 is refused unless all of:

- frame hygiene: `LKAS_REQUEST` 0x800, marker 5, reserved 0, mode 1 or 2, byte 2 = 0, byte 3 bits 7:6 = 0, byte 6 bits 5:0 = 0, checksum good. Torque frames fail this.
- `steer_angle_cmd_checks_vm(target, mode == DRIVE, {4700, 10, 100 Hz}, {slip -0.000621676, 18.1, 2.698})`: in STANDBY the target must be within the last six 0x082 samples plus or minus 0.1 deg; in DRIVE the lateral accel and jerk rows at speed - 1 m/s, controls allowed, and the 250 ms message-rate window.
- DRIVE only: absolute target at most 4700 (the model alone allows more below about 5 m/s).
- DRIVE only, the gate (`mazda_angle_drive_ready`): the latest good 0x6B2 fresh by the counter rule above (`MAZDA_ANGLE_FB_STREAK` 2), at most 36 ms old (`MAZDA_ANGLE_FB_MAX_AGE`), with `ARMED` 1, `REF_LATCHED` 1, `FAULT` 0; a good 0x6B3 IDENT page with `BUILD 0x03` seen and no good 0x6B3 this mode does not speak (sticky, see Detection); a 0x082 with a good checksum at most 50 ms old.
- openpilot controlling (unchanged rule).

On any refusal the panda's last angle is reset to the wheel, so the next DRIVE must start from the wheel again.

0x6B2 / 0x6B3 are read through the new `rx_unchecked` hook, which sees only messages that are not rx checks. They are not rx checks: their absence never sets `rx_checks_invalid` or exits controls, it only keeps DRIVE out. 0x082 is an rx check in the angle configs only (67 Hz, checksum checked in the hook, a bad one is ignored).

Torque configs (param 0, `EPS_HW`, `EPS_HW | LONG`): one rule added, any 0x243 with P+8 bits 10:0 non-zero is refused. openpilot's torque frames have those bits at 0 (the camera's `BIT_1` is bit 11), so every torque decision is unchanged; `test_mazda_angle_torque_unchanged.py` pins this, and every existing Mazda test passes unmodified.

## Choices stricter than the spec

Revision 2.1 adopted the receiver rules this port had chosen (counter 0 alone never fresh, two continuous frames after a jump or the first counter seen, pages 5-7 refused, IDENT first), so the panda needed no change for it. Still stricter than the spec:

- The latest good 0x6B2 decides: a frame that breaks the sequence takes DRIVE away even with its flags right.
- The spec asks for a THETA - SAS check "while steering, at or below 1.5 deg". 1.5 deg applies here to the still-wheel offset; the instantaneous d while steering is 2.45 deg at p99 even below 10 deg/s on the logs, so the check that runs on every pair uses 4 deg plus rate and torque terms on d minus the offset. It recovers by itself (see above); the spec says nothing on recovery.

## Still needed in the openpilot repo (not done here)

- Bump the `opendbc_repo` pin; push opendbc first (CLAUDE.md, deploy gotchas). No LFS objects were added.
- Rebuild the panda firmware from the new safety code and check it on a comma device's panda; the redundant safety copies, MISRA (cppcheck) and the 100 % coverage gate of `opendbc/safety/tests/test.sh` were not run here (gcovr and cppcheck are not installed; coverage was measured by hand, see the report).
- Lateral: `LatControlAngle` is chosen by `steerControlType`. `steerActuatorDelay` is the torque path's 0.14 s and needs a value for the EPS's angle loop. The sunnypilot / zoompilot torque features (torque tune v2, NNLC, lateral assist, torque seeds and the learners, the steer-to-zero arming UI) must be skipped or hidden for an angle car; they key on torque today.
- `selfdrived` alerts: the `steerFaultTemporary` paths (no DRIVE for 1 s; the reference check) use the existing "Steering Temporarily Unavailable" alert and its soft disable / no entry. The reference check deserves its own event that tells the driver a restart of the car is the cure, which needs a field openpilot can read (a `carStateSP` flag; `steeringAngleOffsetDeg` is taken: Toyota adds it to the command), and the estimate in a log.
- An opt-out param (force the torque path on an angle EPS) does not exist; an unlisted or misplaced angle image is dashcam only. How the angle EPS treats stock torque frames is the spec's question and is not tested here.
- UI / docs: CARS.md is unchanged; a note for users that the modified EPS is detected automatically and is CX-5 2022 only.
- Process replay and model tests have no route with the angle EPS.
