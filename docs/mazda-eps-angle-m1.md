# Mazda EPS angle mode (protocol M1): the opendbc and panda side

Status: written and bench-tested only (unit, stack and negative-control tests in this repo). Nothing here
has run on a car, an EPS, a comma device or a CAN bus.

The wire protocol is zoompilot-research `eps_angle/spec25/protocol_m1.md`, revision 2.5.1: the 0x243 command
frame of revision 1, telemetry layout 4 (0x6B2 ARMED, one or more counter-0 frames per run, paged 0x6B3 with page 5
SPEED, `AUTH_CLIP` in 0x6B3 byte 1 bit 3, `SHAPER_CLAMP` on page MOTOR, `SEEDS` on page TBAR), closing frames, reason
11 SPEED_INVALID, the 4-count (2.0 km/h) speed allowance of the EPS rows, reasons 12 CALL_GAP (always counter 0, IDENT,
`ARMED` 0) and 13 STATE_FAULT, the engage seed after a stop, cap 470 deg and lock 484 deg, BUILD 0x08, and this side's
CAL_ID allow-list. This page covers what this repo adds on top of it: detection, the frame builder, the
controller's state machine, the telemetry interlock, openpilot's own reference check and the panda rules.

## What was added

| file | change |
|---|---|
| `opendbc/dbc/mazda_2017.dbc` | `CAM_LKAS` (0x243): `ANG_MARKER`, `ANG_MODE`, `ANG_RSVD`, `ANG_TARGET`, overlaid on the existing bits. New `EPS_ANGLE_FB` (0x6B2, bit 41 `ARMED`) and `EPS_ANGLE_STATUS` (0x6B3, layout 4, multiplexed on `PAGE`, bit 11 `AUTH_CLIP`, page 3 `SHAPER_CLAMP` (48), page 5 `SPD_BAD`, `SPD_SUBST`, `SPD_TARGET`, `SPD_USED`). Every existing signal decodes as before. |
| `opendbc/car/mazda/angle.py` (new) | M1 constants, the 0x243 and telemetry checksums, layout 4 decoders (every 0x6B3 page), `AngleFeedback` (the telemetry interlock, the EPS's speed, AUTH_CLIP), `RefCheck` (THETA against 0x082), `AngleSender` (STANDBY / DRIVE, the limits, the 250 deg/s cap, the EPS's clamp, the re-sync under override) and `Cause` (why DRIVE is not available). |
| `opendbc/car/mazda/values.py` | `MazdaFlags.ANGLE_EPS = 128`, `MazdaSafetyFlags.ANGLE = 8`, `ANGLE_EPS_FW`, FW regex admits `+`, the angle image added to `STEER_TO_ZERO_EPS_FW`, the alert timing in `CarControllerParams`. |
| `opendbc/car/mazda/fingerprints.py` | `KSD5+3210X+C+00` on the CX-5 2022 EPS list. |
| `opendbc/car/mazda/interface.py` | Detection and CarParams wiring; raw 0x6B2 / 0x6B3 go to `AngleFeedback`, not the CANParser, and so does 0x082 (also parsed as before), in arrival order. |
| `opendbc/car/mazda/mazdacan.py` | `create_angle_control(packer, frame, mode, target)`. |
| `opendbc/car/mazda/carcontroller.py` | With `ANGLE_EPS`: an angle frame every frame instead of the torque frame, torque always 0. |
| `opendbc/car/mazda/carstate.py` | The panda's refused DRIVE frames, the feedback update (with the 0x240 torque), the angle faults, the reference check as `steerFaultTemporary`, ENGINE_DATA speed to the feedback. Nothing of the controller's is written back into CarState: why DRIVE is not available is `CI.CC.angle_sender.cause` (`angle.Cause`, an `IntEnum`). `steeringAngleDeg` is 0x082 plus the slewed offset estimate (THETA's frame); raw 0x082 is `CS.sas_deg`. The decoded 0x6B3 pages sit in `CS.angle_fb.pages` (no capnp field carries them yet; the raw frames are in the CAN log). |
| `opendbc/safety/modes/mazda.h` | `MAZDA_PARAM_ANGLE`, the angle rx/tx rules, the DRIVE gate, the 250 deg/s cap, the 0x243 counter rule, 0x082 as an rx check in the angle configs, and one new rule in the torque configs (no marker). |
| `opendbc/safety/declarations.h`, `safety.h` | An optional `rx_unchecked` hook, NULL in every other mode, and the new `SafetyState` / `SafetySetup` fields. |

Tests:

| file | what |
|---|---|
| `opendbc/car/mazda/tests/test_mazda_angle.py` | golden frames, telemetry decode against the spec's decode, the spec's telemetry streams against the receiver contract (closing frames, refused frames), DBC, detection, `AngleFeedback`, `RefCheck`, `AngleSender` |
| `opendbc/car/mazda/tests/test_mazda_angle_stack.py` | CarInterface + panda + a behavioural EPS stand-in (closing frames, latched offset, sign flip), end to end |
| `opendbc/car/mazda/tests/test_mazda_angle_torque_unchanged.py` | stock torque path: frame bytes and every panda decision hashed against a fixture made on opendbc danger-unstable 95352ef1b8 (no angle mode), over a random sweep and a walk over the whole request range (it sees any max_torque change, e.g. 1650 -> 1320) |
| `opendbc/safety/tests/test_mazda_angle.py` | every panda reject path, exact vehicle-model boundaries, the gate, the spec's telemetry streams, the spec's row |
| `opendbc/safety/tests/mazda_angle_negative_controls.py` | 98 deliberate bugs in the angle path, each must fail a test (`--all` lists every failing test) |
| `opendbc/car/mazda/tests/gen_golden_m1.py` | regenerates `golden_m1/` from the spec (read only; `EPS_SPEC_DIR`, default `eps_angle/spec25`, also for every test that imports the spec); prints the spec directory and its `consts.py` SHA256; `--check` reports a stale copy |
| `opendbc/car/mazda/tests/golden_m1/` | verbatim copies of the spec's `frames_m1.json`, `logged_243.json` (SHA256 checked) and `telemetry_m1.json` (36 scenarios of spec25, the spec's `CLAMP_SPEED_MARGIN_RAW`, its directory and `consts.py` SHA256 recorded: the frames on the bus per tick, `null` where can_transmit refused one, the refused ones listed apart; the spec's decode of every frame), all from `gen_golden_m1.py` |

## Detection

The modified image reports F188 `KSD5+3210X+C+00` (stock `KSD5-3210X-C-00`). The interface then:

- `KSD5+3210X+C+00` on `MAZDA_CX5_2022`: `ANGLE_EPS`, `steerControlType = angle`, safety param `EPS_HW | ANGLE` (plus `LONG` with alpha long). It also keeps `STEER_TO_ZERO_EPS`.
- any other EPS version with a `+` in it, or the angle image in any other body: `dashcamOnly`. The panda row is the CX-5 2022's vehicle model, and an unknown modified image's torque behaviour is unknown.
- every stock EPS: unchanged.

F188 is the same for every build of the angle image, so the firmware is checked at run time, on both the car side and the panda: DRIVE needs a 0x6B3 IDENT page whose (`BUILD`, `CAL_ID`) pair is on the list (`angle.FIRMWARES` and `mazda.h` `mazda_angle_firmware_known`, the same two pairs: 0x0A revision 2.5.3 with 0xF272 cal_target_r5, and 0x0C revision 2.6.x with 0x7D80 cal_target_r8n; 0x0C changes only the EPS's loop law and calibration format, nothing on the wire). Build and calibration are checked together, so a listed `CAL_ID` on the other listed build is refused. Any other build is refused (`BUILD_OLD` below 0x0A, `BUILD_NEW` above 0x0C, `BUILD` between, so 0x0B revision 2.5.4 too), and any other pair, among them cal_fd_r5 (0x5F86) and cal_target_r8k (0xA07B), is refused and sticky like a wrong build, car side `steerFaultPermanent` with `Cause.CAL_UNKNOWN`. Every 0x6B3 must be `LAYOUT 4` (layout 3 is revision 2.2's), a page layout 4 has (0-5), and IDENT if its counter is 0 (a run starts with IDENT). Any other 0x6B3 blocks DRIVE until the panda mode is set again (car side: `steerFaultPermanent`). A revision 1 EPS (layout 1) fails this on its first 0x6B3.

The steering delay follows the firmware the IDENT page reports, not the fingerprint: `angle.FIRMWARE_STEER_DELAYS` by (`BUILD`, `CAL_ID`), 0.33 s for r5 on 0x0A and `STEER_ACTUATOR_DELAY_R8N` (0.20 s, re-measured in simulation for r8n, not measured on a car) on 0x0C, read as `AngleFeedback.steer_actuator_delay` and carried to lagd in `carStateSP` (openpilot side). `steerActuatorDelay` in the CarParams is the longest of them, which stands until the firmware is known.

## The frame

Every 0x243 an angle car sends is an M1 frame: `LKAS_REQUEST` 0x800 (zero torque), marker 5, mode STANDBY (1) or DRIVE (2), reserved 0, the target in 0.1 deg with the sign and zero of 0x082, every other bit 0, the EPS's checksum. `mazdacan.create_angle_control` reproduces the six buildable frames of `frames_m1.json` byte for byte. It refuses to build mode 0 or 3 or a target outside 14 bits.

## Telemetry layout 4 and freshness

0x6B2 and 0x6B3 go out together, 0x6B2 first, every 3rd EPS tick (12 ms), only in angle mode while the EPS's hook is called. Revision 2.1 adds the closing frame: on the tick ARMED falls, a call gap is predicted, or a fault latches, both go out at once, off the divider, with the next counter and page, and the divider restarts (the next frame 12 ms later). So the last frame before a gap or a stock period shows ARMED 0, and frames can be 4 or 8 ms apart around one. The EPS drops a frame can_transmit refuses (mailbox busy, bus off) without changing any state: the receiver sees a counter jump. Both counters are 0 on the first frames of a run (after power-up, any stock-mode tick, or a call gap; every counter-0 0x6B3 is IDENT), then 1..15 with next(c) = c % 15 + 1; 0 never appears inside a run. Revision 2.5 restates what a receiver may assume: a run starts with one or more counter-0 frames (the EPS sends two when it can; a lost frame leaves one, and passes slower than 8 ms give any number, 101 in a row in the spec's stress vector), so the number is never counted; and every reason-12 0x6B2 has counter 0, page IDENT and `ARMED` 0. Both sides refuse DRIVE for good on a reason-12 0x6B2 with another counter or `ARMED` 1 (panda: sticky like a wrong build; car side: `steerFaultPermanent`, `Cause.PROTOCOL`). Both sides apply the same rule to each good 0x6B2 (checksum, length 8, bus 0):

| counter | effect |
|---|---|
| 0 | a new run: everything before it stops counting (freshness, the controller's hold, the SPEED page); this frame is the first of a new sequence. Every further 0 restarts again, so one lost or refused counter-0 frame cannot make the new run's 1 look continuous when the EPS sent two (review F11); two can. |
| next(previous) | continues the sequence |
| anything else (missed, repeated, first ever seen) | breaks it: the frame is the start of nothing |

A 0x6B2 is fresh when it is at least the second frame of an unbroken sequence, counter 0 counting as the first: 0, 0, 1 is fresh at 1; after a jump two continuous frames are needed. The panda follows the receiver contract: DRIVE is allowed only while the latest fresh 0x6B2 is at most 36 ms old on the panda's clock (three periods) and shows `ARMED` 1, `REF_LATCHED` 1, `FAULT` 0. A jumped or repeated frame with its flags right neither renews nor revokes: the last fresh frame keeps its 36 ms. A counter 0 and any good 0x6B2 with `ARMED` 0, `REF_LATCHED` 0 or `FAULT` 1 take DRIVE away at once (the contract names `ARMED` 0 only; the other two are this port's stricter reading). A closing frame is such a frame, so DRIVE ends on it. If the closing 0x6B2 itself is refused by the EPS's transmitter, the last armed frame keeps DRIVE for its 36 ms and no longer; the EPS needs a STANDBY after any disarm, so a DRIVE in that window is not acted on (spec, [inferred]). A 0x6B2 with a bad checksum is ignored; the next good one then shows a jump. One lost 0x6B2 leaves a 12 ms hole: the window of the last fresh frame ends 36 ms after it, the next fresh frame is the second continuous one 48 ms after it, so one 100 Hz DRIVE frame is refused and the car side re-engages (STANDBY and the hold). The car side's `AngleFeedback` stays stricter than the panda: a jump ends DRIVE at once there.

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
2. Lateral active: STANDBY continues. The EPS takes it, arms, and starts a telemetry run (two counter-0 frames, IDENT). The hold counts frames during which the feedback is ready (fresh, `ARMED`, `REF_LATCHED`, no `FAULT`, the right build, no gross angle mismatch, the reference check passed, a SPEED page no older than 250 ms with `SPEED_BAD` 0 and `SPD_USED` within 2.0 km/h of ENGINE_DATA, reason not 11), `REASON` is `NO_REQUEST`, and the panda refused no DRIVE. Any other frame, and any frame in which a counter 0 arrived, resets the hold.
3. After 5 such frames, with the wheel inside the vehicle-model angle limit at the current speed and inside the EPS's clamp at `SPD_USED`, and not within 1 s of a TGT_CLAMP drop: DRIVE. `ARMED` is what proves the EPS took a STANDBY; the 5-frame hold stays as an extra. The first DRIVE target is exactly the last STANDBY target (0x082), which the EPS took as its last accepted target and the panda holds as its last angle; the rate limits apply from the next frame. Every engage goes this way, including after a closing frame, a call gap or a disengage.
4. In DRIVE, each target is `apply_steer_angle_limits_vm` at ENGINE_DATA speed (the panda's speed source) with the CX-5 2022 model: 3.6 m/s^2, 3.6 m/s^3, 470 deg, and at most 250 deg/s (2.5 deg per frame), then clipped to the EPS's clamp row at `SPD_USED` (the panda's lateral-accel angle at `SPD_USED` - 2.0 km/h, without the EPS's + 0.2 deg) and rounded to the 0.1 deg grid; the next step is measured from the rounded target, so a 2.5 deg step never goes out as 26 counts. The model's jerk limit allows more below about 6.4 m/s (10047 deg/s at 1 m/s, 634 at 4, 285 at 6), so the cap binds only there. The panda checks the same 25 counts (`MAZDA_ANGLE_RATE_MAX`).
5. While the EPS reports `AUTHORITY_ZERO` (the driver override law has the gain at zero: it accepts any target and pins its reference to the wheel), the plan is set aside: the target follows `THETA`, the EPS's own angle, under the same limits. When the law lets go the plan takes over from there, again under the limits, so the EPS's reference never has a gap to close faster than the panda's rate (review F6). DRIVE continues while the feedback stays ready and the EPS reports `STEERING` or `AUTHORITY_ZERO`. It gets 10 frames and 100 ms of batch time after the switch to report `STEERING` (`NO_REQUEST` in that window is normal). A counter 0 drops DRIVE at once, even if the new run is already fresh again within the same carState frame.
6. `TGT_CLAMP` (any 0x6B3) on 3 frames in a row (36 ms): STANDBY, and no DRIVE for 1 s. The sender's own clip keeps a target inside the clamp, so this fires only when this side's copy of the row or the speed disagrees with the EPS's. Chosen over holding the target at the clamp: the EPS has already clamped it and steers there; a clamp that persists means the two sides disagree about the speed or the row, which STANDBY ends and the 1 s keeps from flapping.

The panda's limits at a few speeds (vehicle model at speed - 1 m/s, float32, from `panda_angle_limits`, and the 2.5 deg rate cap):

| speed | max angle | max step per frame |
|---|---|---|
| 10 km/h | 470.0 deg (cap) | 2.5 deg (rate cap; the model alone 31.9) |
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
| `REASON CAL_INVALID`, whatever `FAULT` says (receiver rule R3, revision 2.5.1; the EPS normally sends it with `FAULT` 0) | no DRIVE for the drive (sticky), `steerFaultPermanent`, `Cause.CAL_INVALID` (not `EPS_FAULT`: a restart does not help) |
| an IDENT page with a `CAL_ID` not on the list | no DRIVE for the drive, `steerFaultPermanent`, `Cause.CAL_UNKNOWN` |
| reason 12 `CALL_GAP` (a restart frame: counter 0, IDENT, `ARMED` 0) | STANDBY at once, inside the engage window too; `Cause.CALL_GAP` while it is the latest frame, logged (`carlog`, `call_gaps`); then a new run: reference estimate and hold again |
| reason 12 with a counter other than 0 or `ARMED` 1 | no DRIVE for the drive, `steerFaultPermanent`, `Cause.PROTOCOL`, logged |
| reason 13 `STATE_FAULT` (ordinary counter, `ARMED` 0; the EPS re-initialises on its next call; since revision 2.5.1 also a lone counter-0 pair in stock mode, then silence) | STANDBY at once; `Cause.STATE_FAULT`, logged as an error (`state_faults`); the next run re-latches the reference |
| reason 11 `SPEED_INVALID`, or `SPEED_BAD` on the SPEED page (the EPS stays ARMED; not a fault) | no DRIVE, `Cause.SPEED_INVALID` |
| no SPEED page in this run yet, or the latest older than 250 ms | no DRIVE, `Cause.SPEED_UNKNOWN` |
| `|SPD_USED - ENGINE_DATA|` over 2.0 km/h (the spec's allowance), judged on each SPEED page; back at or under 1.0 km/h | no DRIVE until then, `Cause.SPEED_MISMATCH` |
| `AUTH_CLIP` on 42 0x6B3 in a row (about 0.5 s) | nothing: DRIVE goes on; `CS.angle_auth_clipped` for an alert's wording |
| 0x202 ENGINE_DATA stops | CANParser's timeout: `canValid` False 150 ms after the last frame (stack harness), canError ends lateral, STANDBY; the panda's gate refuses DRIVE first, at 50 ms, and that refusal already puts the sender in STANDBY (about 70 ms) |
| `TGT_CLAMP` on 3 0x6B3 in a row | STANDBY, no DRIVE for 1 s, `Cause.TARGET_CLAMP` |
| `THETA` vs 0x082 off by more than 10 deg + 25 % for 10 frames | STANDBY (not sticky) |
| no still-wheel offset estimate yet (each new run, each new reference), or the measured angle not yet slewed to it | no DRIVE |
| `|offset|` over 1.5 deg | no DRIVE, `steerFaultTemporary` (not latching) |
| `|THETA - 0x082 - offset|` over 4 deg + 30 ms of rate + 0.05 deg per torque count for 8 pairs | STANDBY, `steerFaultTemporary` until THETA follows 0x082 again over 3 deg of wheel, or `REF_LATCHED` 0 |
| the panda refused a DRIVE frame (loopback src 192) | STANDBY |
| the EPS side not ready (the feedback's `ready` false) for 1 s (5 s while only the estimate is pending) while openpilot's own 0x243 reaches the bus (returned by the panda, src 128, in the last 100 ms), at 12 mph or more, outside the stock LKAS gate (see below) | `steerFaultTemporary`, held until the EPS side is ready or the panda stops passing openpilot's frames |
| `STEER_RATE.LKAS_FAULT` (the EPS's own) | `steerFaultPermanent`, as for torque |

The car side never sends torque on an angle EPS: `apply_torque` is forced to 0 and the torque frame is not built.

Panda (`MAZDA_PARAM_ANGLE`), every 0x243 on bus 0 is refused unless all of:

- frame hygiene: `LKAS_REQUEST` 0x800, marker 5, reserved 0, mode 1 or 2, byte 2 = 0, byte 3 bits 7:6 = 0, byte 6 bits 5:0 = 0, checksum good. Torque frames fail this.
- `steer_angle_cmd_checks_vm(target, mode == DRIVE, {4700, 10, 100 Hz}, {slip -0.000621676, 18.1, 2.698})`: in STANDBY the target must be within the last six 0x082 samples plus or minus 0.1 deg; in DRIVE the lateral accel and jerk rows at speed - 1 m/s, controls allowed, and the 250 ms message-rate window.
- DRIVE only: absolute target at most 4700 (the model alone allows more below about 5 m/s), and at most 25 (2.5 deg) from its last angle (250 deg/s at 100 Hz; the model alone allows 100 deg a frame at a crawl), checked before the model moves the last angle.
- not controlling: refused, so the camera owns 0x243, except a STANDBY at the wheel (the inactive frame, which passes every check above) for at most 100 ms after openpilot's last 0x243 while it was steering and only until the camera's first 0x243 is forwarded (`MAZDA_ANGLE_RELEASE_MAX`, review F5). Without camera frames the EPS otherwise steered toward its last target until its 100 ms STALE window (188.6 ms until its output was 0 at 5 m/s, 9.7 deg of reference travel in the co-simulation); with the release frame it stops at once (at most 2 ticks, 0.6 deg). 0x440 and DRIVE stay refused. With camera frames the window closes on the first one, so at most one or two of openpilot's frames precede it, as at any disengage today.
- every frame: its counter differs from the last 0x243 that reached the EPS (openpilot's last passed frame, or the camera's last forwarded one while openpilot was not controlling). The EPS ignores a repeat and latches STALE after 100 ms of them (review F8). Frames the panda refused do not count. Torque configs: no counter rule.
- DRIVE only, the gate (`mazda_angle_drive_ready`): the latest good 0x6B2 fresh by the counter rule above (`MAZDA_ANGLE_FB_STREAK` 2), at most 36 ms old (`MAZDA_ANGLE_FB_MAX_AGE`), with `ARMED` 1, `REF_LATCHED` 1, `FAULT` 0 and no counter 0 or bad flags since; a good 0x6B3 IDENT page with `BUILD 0x08` and a listed `CAL_ID` seen, no good 0x6B3 this mode does not speak and no reason-12 0x6B2 with a counter other than 0 or `ARMED` 1 and no reason-10 `CAL_INVALID` 0x6B2 whatever its `FAULT` (receiver rule R3, revision 2.5.1) (all sticky, see Detection and the counter rule); a 0x082 with a good checksum at most 50 ms old; a 0x202 ENGINE_DATA at most 50 ms old (`MAZDA_ANGLE_SPEED_MAX_AGE`).
- a second speed source (angle configs only, as Tesla's ESP_B): the mean of the four 0x215 wheel speeds against ENGINE_DATA, more than 2 m/s apart ends controls (`speed_mismatch_check`). The angle rows are read at ENGINE_DATA's speed and a lower speed loosens them, so a wrong 0x202 that still arrives on time is caught too. 0x215 is in the angle rx checks at 50 Hz (the stack harness's period; the real rate is [open], a lower one makes the rx check fail closed). The torque configurations neither check nor read 0x215 (`test_torque_ignores_wheel_speeds`, the torque hash test).
- why the 0x202 age (spec22 ERRATA E4): 0x202 is the EPS's speed as well as the panda's. When it stops, both hold the last speed and evaluate their rows there while the car may be accelerating; the EPS notices after about 1.0 s, the generic rx check after 1.0 to 2.0 s (1 s lag, read in the 1 Hz `safety_tick`). 0x202 is 100 Hz, so 50 ms is five periods: one or two frames late or lost on a loaded bus never trip it, and it ends inside the 60 ms the panda's six-sample speed window spans. STANDBY is not gated on it. Measured in the stack harness (rev22_checks `e4_speed_loss.py`), a sender that keeps DRIVE on a dead 0x202 gets its last DRIVE through 50 ms after the last frame (1000 ms without the gate, where the harness ticks safety at 100 Hz).
- openpilot controlling (unchanged rule).

On any refusal the panda's last angle is reset to the wheel, while the EPS keeps its last accepted target: after a block the sender must send STANDBY at the wheel before any DRIVE (protocol_m1.md 2.4). `AngleSender` drops to STANDBY on any refused DRIVE frame (review F1).

0x6B2 / 0x6B3 are read through the new `rx_unchecked` hook, which sees only messages that are not rx checks. They are not rx checks: their absence never sets `rx_checks_invalid` or exits controls, it only keeps DRIVE out. 0x082 is an rx check in the angle configs only (67 Hz, checksum checked in the hook, a bad one is ignored).

Torque configs (param 0, `EPS_HW`, `EPS_HW | LONG`): one rule added, any 0x243 with P+8 bits 10:0 non-zero is refused. openpilot's torque frames have those bits at 0 (the camera's `BIT_1` is bit 11), so every torque decision is unchanged; `test_mazda_angle_torque_unchanged.py` pins this, and every existing Mazda test passes unmodified.

## The no-DRIVE fault and controlsd

controlsd clears `latActive` on the previous carState's `steerFaultTemporary`. Up to spec 2.3 the fault counted frames with `latActive` and no DRIVE, so it switched itself off: with the EPS silent, 10 of 600 frames in 5 pulses (zoompilot-research `eps_angle/openpilot_side/fault_loop.py`; rev24 `fault_loop24.py`: 501 of 600 frames, one edge, after this change). The fault is now judged on the bus alone. openpilot's frames reach the EPS whenever the panda lets openpilot own 0x243, `latActive` or not, and a frame the panda returned (src 128) proves it. Counting frames where lateral is wanted (`CC.enabled`, MADS) was not chosen: controlsd also clears `latActive` for reasons CarControl does not carry (blinker pause, standstill), and the sender's STANDBY then would have counted. A STANDBY by choice finds the EPS ready, so it never counts here. The sender's own drops (panda refused, not running, `TGT_CLAMP`) retry by themselves and are causes, not this fault.

## Stops and the stock LKAS gate

The EPS leaves its LKAS state 6 below 0.5 km/h of the 0x202 speed and comes back only after a debounce at 1.0 km/h or more: stock's 750 ticks (3.0 s; eps_angle verify/standstill; owner logs: LKAS_BLOCK clears a median 3.04 s after 1 km/h in 386 starts, the torque path waits the same). Revision 2.5's engage seed (owner exception, angle mode only) shortens it after a stop to the calibration's `seed_n` ticks (25 to 750; 125, 0.5 s, on both listed calibrations) when all of its conditions hold on the same tick: the calibration valid, no fault latched and the reference latched (the main cave's permit pair), the stop latch (set only by the drop-out at a stop), and the last five 0x243 the EPS took angle frames. A driver override, the camera's fields, the first engagement after ignition and a seed with any condition missing keep stock's 3.0 s. `minSteerSpeed` 0 (`angle.MIN_STEER_SPEED`), `steerAtStandstill` False. Through the gate the EPS reports `STOCK_INHIBIT`, disarmed, while stock fades its own term, then nothing.

The no-DRIVE fault follows the bus through it and assumes no timing: 0x241 `LKAS_BLOCK` (stock state 6 or not, nothing more; with a seed it clears N - 1 ticks after the seed tick) read with `LKAS_TRACK_STATE` as the torque path reads them (both follow the stock state machine unchanged in angle mode, protocol_m1.md 2.7), or a fresh `STOCK_INHIBIT`. A block with `TRACK_STATE` set (the standby states: a stop and its debounce, a driver override, the re-arm), or any block while the car's own lane keep is off, is the stock gate; a block with `TRACK_STATE` clear is states 4, 5 or the fault state 7, the EPS engaged but refusing (or faulted), and is no gate (with openpilot's M1 frames, whose byte 2 is 0, states 4 and 5 last at most the gate's one tick of state 4). The stock gate is judged by the rule the torque path used before it moved to `LKAS_TRACK_STATE`: one that began below 1.0 m/s (`ANGLE_INHIBIT_ORIGIN_SPEED`) is the standby from a stop and never counts, however long it lasts and whatever `seed_n` is; one that began rolling counts once it has lasted 3.5 s from its onset or from the last `steeringPressed` (stock's 3.0 s always applies there). Also not counted with `steeringPressed` within 5 s. Revision 2.4's model of the gate (ENGINE_DATA at 1 km/h or more for 3.5 s) is gone: once `LKAS_BLOCK` clears the fault counts at once, so a gate opened by the seed onto an EPS that does not arm raises it 1 s later at the alert speed.

`SEEDS` (page TBAR byte 6, the seed routine's write count) is read into `AngleFeedback.seeds` and each change is logged (`mazdaAngleEpsSeed`).

The sender holds STANDBY at the wheel through it (`latActive` drops at 0.3 m/s, and DRIVE needs a fresh ARMED, which the EPS does not give while inhibited), and re-arms through STANDBY with the first DRIVE target at the measured angle. Stack harness (stand-in EPS with the seed and its conditions), stop then 3 s then a pull-away at 1.5 m/s^2 with the plan turning from the first frame, 0.3 m/s to the EPS steering: 1.14 s with `seed_n` 125, 0.74 s with 25, 3.64 s stock (750), 3.66 s on the first engagement after ignition with `seed_n` 125; nothing refused by the panda, no fault. Of the 1.14 s, 0.5 s is the seed and about 0.64 s this side's re-arm (two counter-0 frames, `ARMED`, the reference check's fresh still-wheel estimate of each new run, the STANDBY hold).

## Host-side additions (rev 2.4 port round)

- Tracking monitor (`angle.TrackingMonitor`): from 1 s after DRIVE starts, while the EPS reports STEERING and `steeringPressed` is false, frames in a row with `|target - THETA| > 5 deg + 0.1 |target|` while 0x241 `LKAS_EFFECTIVE` is not pushing toward the error (under 50 counts, or the other way); 1.5 s of them: STANDBY, no DRIVE for 1 s, `Cause.TRACKING`. A wrong-direction term (error over 8 deg, the output the other way, 0.5 s) catches an output stuck the other way sooner. The error bound alone false-trips on the tuned loop in a sharp low-speed turn; the numbers are in angle.py and the port report. The sign of `LKAS_EFFECTIVE` against the angle (`TRACK_U_SIGN` +1) is read from the owner's logs (rev 2.5: the sign of openpilot's torque command on 98.7 % of frames, and the hands-off wheel acceleration, t = +101).
- Engage fade (`ENGAGE_FADE_S` 1.25 s): the plan is blended in from the wheel with a smoothstep after each DRIVE start, under the same limits.
- `steeringPressed` (angle EPS only): over 15 counts for 0.5 s to press, under 10 for 0.2 s to release (the 0x240 statistics in values.py). Report-only: the EPS's override law owns the wheel; the sender does not leave DRIVE on it.
- Causes: `BUILD_OLD` / `BUILD_NEW` say which side's software is behind; `TRACKING`; `CAL_UNKNOWN`, `CALL_GAP`, `STATE_FAULT`; since revision 2.5 `CAL_INVALID` and `PROTOCOL`.
- Not adopted: a rate- and acceleration-limited trajectory in front of the panda-model limits (no change in the simulated wheel's peak acceleration or jerk, lag on 1.6-4.6 % of frames).

## Revision 2.5 port round

- `actuatorsOutput.steeringAngleDeg` (`AngleSender.output_deg`) is in THETA's frame, the plan's, in both modes: the DRIVE target as on the wire, and in STANDBY openpilot's measured angle (0x082 plus the offset estimate, carState `steeringAngleDeg`), while the STANDBY frame itself still carries 0x082. A plan that matches the measured angle is then never "limited by safety" in STANDBY whatever the offset.
- The fault's class for openpilot's alert choice: `CarState.angle_fault_cause` (the feedback's cause while the angle path raises `steerFaultTemporary`, `Cause.NONE` otherwise) and `CarState.angle_fault_self_clearing`, true only while that fault rests on a self-clearing cause alone (`angle.SELF_CLEARING_CAUSES`: `CALL_GAP`, `STATE_FAULT`), no other source of `steerFaultTemporary` is up, and the EPS side has been not ready for under 5 s. Every other cause (no telemetry, an EPS fault, the angle or the speed invalid, unknown or mismatched, the reference check pending or refused) is indefinite. openpilot's silent swap should key on `CP.steerControlType == torque or angle_fault_self_clearing`, not on `STEER_TO_ZERO_EPS`, which the angle image also carries. In the stack harness the call-gap and state-fault causes last one frame plus 100 ms, so a fault raised 1 s into an outage is almost always on an indefinite cause by then; only a storm of call gaps keeps it self-clearing, for 5 s.

## Choices stricter than the spec

Revision 2.1 adopted the receiver rules this port had chosen (counter 0 alone never fresh, two continuous frames after a jump or the first counter seen, IDENT first). Since revision 2.2 the panda follows the contract otherwise exactly (review F9): a jumped frame no longer takes DRIVE away. Still stricter than the spec:

- Panda and car side: a good 0x6B2 with `REF_LATCHED` 0 or `FAULT` 1 ends DRIVE at once, as `ARMED` 0 does, fresh or not.
- Car side: a jump ends DRIVE at once (`AngleFeedback` needs the frame fresh), so the car side is never looser than the panda.
- `SPD_USED` against ENGINE_DATA in both directions (the spec's 2.0 km/h is for the EPS reading high). The allowance is the spec's `CLAMP_SPEED_MARGIN_RAW` (`angle.CLAMP_SPEED_MARGIN_RAW`, pinned to the golden, which `gen_golden_m1.py --check` pins to the spec). On 234 one-minute segments of the owner's logs, replayed through a model of the EPS's speed path with the logs' own CAN batching, `|SPD_USED - ENGINE_DATA|` stayed within 1.3 km/h, and within 1.2 km/h with the speed replaced by +-4 m/s^2 steps (`rev22_checks/rev23/speed_compare.py`): no false trip at 2.0, and clearing at 1.0 is reached in normal driving.
- The spec asks for a THETA - SAS check "while steering, at or below 1.5 deg". 1.5 deg applies here to the still-wheel offset; the instantaneous d while steering is 2.45 deg at p99 even below 10 deg/s on the logs, so the check that runs on every pair uses 4 deg plus rate and torque terms on d minus the offset. It recovers by itself (see above); the spec says nothing on recovery.

## Still needed in the openpilot repo (not done here)

- Bump the `opendbc_repo` pin; push opendbc first (CLAUDE.md, deploy gotchas). No LFS objects were added.
- Rebuild the panda firmware from the new safety code and check it on a comma device's panda; the redundant safety copies, MISRA (cppcheck) and the 100 % coverage gate of `opendbc/safety/tests/test.sh` were not run here (gcovr and cppcheck are not installed; coverage was measured by hand, see the report).
- Lateral: `LatControlAngle` is chosen by `steerControlType`. `steerActuatorDelay` is the torque path's 0.14 s and needs a value for the EPS's angle loop. The sunnypilot / zoompilot torque features (torque tune v2, NNLC, lateral assist, torque seeds and the learners, the steer-to-zero arming UI) must be skipped or hidden for an angle car; they key on torque today.
- `selfdrived` alerts: `CS.angle_auth_clipped` says the EPS's authority table is limiting the steering; openpilot's own angle saturation check (`latcontrol_angle`, 2.5 deg of error) already raises "steering limited", and this can name the cause. `CI.CC.angle_sender.cause` (`angle.Cause`) says why DRIVE is not available; reason 11 / `SPEED_BAD`, a speed mismatch and `TGT_CLAMP` deserve their own events (the EPS does not trust its speed / disagrees with the car's; not a steering fault), which needs a `carStateSP` field. The `steerFaultTemporary` paths (no DRIVE for 1 s; the reference check) use the existing "Steering Temporarily Unavailable" alert and its soft disable / no entry. The reference check deserves its own event that tells the driver a restart of the car is the cure, which needs a field openpilot can read (a `carStateSP` flag; `steeringAngleOffsetDeg` is taken: Toyota adds it to the command), and the estimate in a log.
- An opt-out param (force the torque path on an angle EPS) does not exist; an unlisted or misplaced angle image is dashcam only. How the angle EPS treats stock torque frames is the spec's question and is not tested here.
- UI / docs: CARS.md is unchanged; a note for users that the modified EPS is detected automatically and is CX-5 2022 only.
- Process replay and model tests have no route with the angle EPS.
