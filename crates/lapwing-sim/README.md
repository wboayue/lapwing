# lapwing-sim

A deterministic rigid-body multirotor, airplane, tailsitter, and quadplane simulator for closed-loop
tests of the Lapwing pipeline in `cargo test` and CI. Unpublished, `no_std`, fixed-size math only.

The goal is plausible, repeatable dynamics, not fidelity:
[RealFlight](../lapwing-sitl-realflight) covers realism. The rationale is in
[`docs/architecture/simulators.md`](../../docs/architecture/simulators.md#in-repo-simulator).

## Usage

`SimCopter`, `SimPlane`, `SimTailsitter`, and `SimQuadPlane` are `StateSource` + `Actuator`, so a `FlightLoop` flies them like
any backend. `airframes::quad_x()` pairs a model with the mixer and configs that fly it:

```rust
use std::time::Duration;
use lapwing::guidance::copter::CopterGuidance;
use lapwing::stabilizers::copter::CopterStabilizer;
use lapwing::testing::{ConstantCommander, RecordingTelemetry};
use lapwing::FlightLoop;
use lapwing_sim::{SimCopter, Wind, airframes};

let airframe = airframes::quad_x();
let vehicle = SimCopter::new(airframe.model, &airframe.mixer)?.with_wind(Wind::default());
let mut flight_loop = FlightLoop::new(
    ConstantCommander::default(),
    vehicle,
    CopterGuidance::new(airframe.guidance),
    CopterStabilizer::new(airframe.stabilizer),
    airframe.mixer,
    RecordingTelemetry::<64>::new(),
);
flight_loop.prime();
flight_loop.step(Duration::from_millis(4));
```

`airframes::plane()` does the same for `SimPlane` with `PlaneGuidance` and `PlaneStabilizer`,
plus a `Start` in level flight (`SimPlane::with_start`); it doesn't take off from the ground.
`airframes::tailsitter()` pairs `SimTailsitter` with `TailsitterGuidance` and
`TailsitterStabilizer`; it starts resting on its tail and takes off nose up.
`airframes::explora()` is the same layout sized as the RealFlight eXplora, for tuning its
plane side before RealFlight.
`airframes::quadplane()` pairs `SimQuadPlane` with `QuadPlaneGuidance`, `QuadPlaneStabilizer`,
and `TableMixer::quadplane()`; it starts on its gear and takes off on its lift rotors, or in
cruise from its `start` (`SimQuadPlane::with_start`).

```bash
cargo test -p lapwing-sim   # unit tests, conformance, and the closed-loop flights below (~30 s)
```

## Closed-loop tests

Each file in `tests/` flies the full pipeline on `airframes::quad_x()` unless noted (`plane_*`
on `airframes::plane()`, `tailsitter_*` on `airframes::tailsitter()`, `quadplane_*` on
`airframes::quadplane()`, `alia` on `airframes::alia250_hover()`); wiring and the copter and plane
step-response specs are in `tests/common`:

| Test | Asserts |
|---|---|
| `hover` | Altitude, position, and heading hold in calm air; on the waypoint in steady wind; return after a gust; a hold over the start completes at its altitude; QuadCopterX's yaw (`quad_x` at twice the yaw inertia, under its yaw trim) turns 30° either way within RealFlight's overshoot and settle plus a margin (#383) |
| `step_response` | Every loop (roll/pitch/yaw rate, roll/pitch angle, heading), both ways, against ArduPilot's and PX4's autotune targets: overshoot ≤ 5%, rate bounce-back ≤ 10%, rate rise ≤ 0.14 s (yaw 0.2 s), settled, clipping within the step plan's allowance. `heavy_quad` and `racer` meet the same targets on their tuned loops (roll/pitch rate and angle) |
| `waypoint` | A square route: each leg near its line and altitude at cruise speed; holds the last corner |
| `land` | Climb, land on a waypoint (one leg out, or over the start), disarm, rest on the ground |
| `liftoff_guard` | `LiftoffGuard` in `CrashDisarm` ([#985](https://github.com/wboayue/lapwing/issues/985)): `quail_x4_on_box()` with a rear corner pinned 1.0 and 1.5 s past the thrust passing the weight (longer than RealFlight's holds, which the sim recovers from), on its own rate gains and RealFlight's, with and without RealFlight's trim, is disarmed under 0.3 m (measured 0.13–0.14 m), and goes over with `FS_TKO_CHECK` at 0; clean liftoffs stay armed on every copter: to a waypoint in 0–12 m/s wind and an 8 m/s gust over 8 m/s with the CG to 20 mm off, off slopes to 20° (on the box), and with half and full roll sticks pushed and let go |
| `crash` | `CrashDisarm` on `quad_x` and `quail_x4`, against ArduCopter's `crash_check` ([#986](https://github.com/wboayue/lapwing/issues/986)): armed upside down on the ground (`SimCopter::with_start`), flying a waypoint, a land, or the sticks, disarms 2 s ± 0.1 s after arming (`CRASH_CHECK_TRIGGER_SEC`; measured 2.008 s), and dropped upside down from 3 m, 2–3 s after it lands (measured 2.40 s); held disarmed while the request stays up, armed again by a fresh one; rolled over 3 m up and crashed, refused a fresh arm on its back (`Leaning`, past ArduCopter's `ATC_ANGLE_MAX`) and armed once righted ([#993](https://github.com/wboayue/lapwing/issues/993)), as at rest on a 35° slope but not a 25° one, while one disarmed in the air arms again at any lean, off for 0.004 to 2 s, from a steady lean into the wind and from a full-throttle pull-up too; `alia250` arms at rest, and `explora`, nose up, only with `FS_ARM_LEAN` at 180°; righting rolls from upside down, full stick reversals, a 150 m dash reversed, an absolute roll of 80–89° held at the 45° tilt limit into a 10–40 m/s headwind (the error measured against the setpoint the stabilizer flies, `FlightLoop::limited_setpoint`), and lands (calm, after a 60 m square, in an 8 m/s crosswind with a 6 m/s gust) never read as a crash; over the link, the heartbeat's `crashed` and one "Crash: disarmed" |
| `failsafe` | Over the link (`FcLink` + loopback): silence hands over to `HoldCommander` within the timeout, which holds in place armed; the link takes back over after recovery, mid-land included; a link lost for good lands after `FS_LAND_AFTER` and disarms on the ground; a copter armed on the ground disarms there within 5.1 s of the silence (ArduPilot's `FS_GCS_TIMEOUT` and a heartbeat; measured 4.9 s), a 3 s dropout keeps the arm under a waypoint but not with sticks at idle, and a hover from 0.3 to 5 m, a throttle chop near the ground, and `heavy_quad` falling over a valley, told it is landed, never disarm in the air ([#1047](https://github.com/wboayue/lapwing/issues/1047)); a land the link asks for on the ground, under a waypoint, on idle sticks, with the arm, or spooling up, disarms within 1.1 s (ArduCopter's `LAND_DETECTOR_TRIGGER_SEC` and a margin; measured 1.004 s), and one from a 5 m hover, its descent gentle or not, or 0.6 m up just after a throttle chop, only once down ([#1066](https://github.com/wboayue/lapwing/issues/1066)) |
| `land_push` | A copter's land tells the ground by pushing against it ([#1125](https://github.com/wboayue/lapwing/issues/1125), [#1079](https://github.com/wboayue/lapwing/issues/1079), [#937](https://github.com/wboayue/lapwing/issues/937)), on `FusionNav` and the true state: with an estimate that reads a sink at rest, or a 0.2 m/s GNSS velocity error on every multirotor, it disarms within 2.1 s of touchdown (measured 1.9 s), in the estimator failsafe's own land too; and it never disarms in the air on a gentle descent, after a throttle chop, in an updraft over a valley, or in air rising at 4–15 m/s with a gust |
| `low_waypoint` | Waypoints at the ground ([#1104](https://github.com/wboayue/lapwing/issues/1104)), on every multirotor, the quadplanes, and the tailsitters, on the true state and `FusionNav`: a waypoint at 0 or -0.9 m hovers over the ground without touching it, in still air and in wind, and a land from there disarms; a 100 m leg to 0 m stays clear of the ground; a takeoff to 0.3 or 0.6 m, and a 100 m leg that sinking air slows on its last meter, settle without being raised as a touch; on ground 0.7 to 1.5 m higher than known the vehicle touches, climbs off without idling, and hovers clear over where it touched 55 s after the waypoint went low (on `FusionNav` it can meet the ground again before), and a land from there disarms; after a hard touch it climbs off at once, on the true state; 6 m/s of wind drags a multirotor at most 15 m along ground as high as its hover, on the true state; a height drifting 4 m high raises the hover by no more than its limit, then idles it; armed under a waypoint at 0 m, a height drifting either way lifts nothing off; and updrafts to 6 m/s, over lower ground and with the height misread, never idle it in the air or raise it past that limit. Not held: on ground 0.3–0.5 m higher than known it can brush the ground without climbing off, and on `FusionNav`, wind can slide it far over the flat contact and a land can take up to 93 s to disarm, since the contact levels a vehicle its estimate reads as tilted ([#1114](https://github.com/wboayue/lapwing/issues/1114)) |
| `ground_reading` | Guidance's ground reading against the arming height ([#1067](https://github.com/wboayue/lapwing/issues/1067), [#718](https://github.com/wboayue/lapwing/issues/718)): with the link lost at the arming height and 20 m below, over a valley, a copter whose throttle was chopped (a fifth weak, in updrafts to 6 m/s) idles, and reads landed, at most 0.3 s (PX4's free-fall time; measured 0.12 s) after the hold takes over, and a VTOL in cruise not at all; a landed copter that falls off a 3 m ledge flies within the same 0.3 s (measured 0.14 s); landed 5 m below to 20 m above where it armed, `quad_x` idles, and does again after a disarm; disarmed for up to 0.3 s in the air, it goes back to its waypoint's height; and the estimate's noise at rest and a 1 m barometer step keep it idle |
| `vtol_land` | A VTOL's land disarms on the ground and not in the air, where its wing can stop the descent ([#1068](https://github.com/wboayue/lapwing/issues/1068)): with the link lost in cruise, `quadplane` in updrafts of 0.5–2.5 m/s over 0–16 m/s of headwind never disarms above the ground, on half the touchdown hold and with its height true and 20 m low, and idles there for 0.65 s at most (measured 0.54 s); in 10 m/s of headwind and 1.5 m/s of updraft, whose wing holds it still, it rests for longer (at most 9.7 s, measured 8.10 s), level, losing under 1 m in the 3 s after it starts, and still lands; nor do `alia250`, `tailsitter`, and `explora` through the back transition; nor `quadplane` on an airspeed sensor that stops, freezes, misses readings, or reads noise from then on, or dies as the airspeed rises (one that sticks at 0 does, ignored: [#1081](https://github.com/wboayue/lapwing/issues/1081)). In calm, also on the sensor that misses readings or reads noise, and in 3 m/s all four and `quad_x` disarm within 1.5 s of touchdown (PX4's `LNDMC_TRIG_TIME` and a margin; measured 1.07 s); one whose sensor stops reading disarms within 3.1 s (measured 2.7 s), once two pushes tell the ground (in wind: `ground_check`), and one whose sensor froze stays armed; in 8 m/s `quadplane` stays armed, and in a headwind that passes it disarms within 1.5 s of the wind falling under half its least airspeed |
| `ground_check` | Without an airspeed sensor, a quadplane tells the ground from rising air by pushing up with its lift rotors ([#1098](https://github.com/wboayue/lapwing/issues/1098)), on `FusionNav`: told to land, or with the link lost, `quadplane` never disarms over 0.1 m up in 8–12 m/s of headwind and 1–1.5 m/s of updraft, or as the air starts to rise partway down; in level winds of 0–12 m/s it and `alia250` disarm by themselves within 5 s of touchdown (measured 4.21 s at most, 2.64 s by the median) and stay under 0.05 m. With the GNSS silent for good ([#1123](https://github.com/wboayue/lapwing/issues/1123)), both disarm within 8 s of touchdown from a 30 m hover in calm and 6 m/s (measured 6.97 s at most over 660 flights), and `quadplane` still never disarms in that rising air, nor in 8–12 m/s and 1–1.5 m/s of updraft with lift rotors of 0.3 s of lag |
| `land_return` | A land begun far from its point comes back to it ([#1087](https://github.com/wboayue/lapwing/issues/1087)): told to land, or with the link lost, in cruise or in the forward transition, `alia250` lands upright on its point and disarms there, in still air and 14 m/s from ahead, behind, and across, as does `quadplane` at its trim and top speed; blown off, met by rising ground, or left without a position it lands where it is, and a land taken back or a link regained on the way is flown. All on the true state and on `FusionNav` with sensor noise |
| `noisy_airspeed` | Airspeed noise at cited levels doesn't sink `alia250` entering cruise in still air ([#1103](https://github.com/wboayue/lapwing/issues/1103)): from 85 m into 45 and 50 m/s on `FusionNav`, white noise on the pitot's pressure of 1 Pa RMS (PX4's simulated pitot's), 4 Pa, and 0.5% of the reading (the Sensirion SDP31's repeatability) costs at most 5 m of height against the same flight without it (measured 0.1, 1.4, and 2.9 m) |
| `wing_rest` | A quadplane landed where its wing may carry it rests ([#1068](https://github.com/wboayue/lapwing/issues/1068)): `alia250` on X-Plane's roll and pitch gains, on its target and 5 m off it in 23 m/s, idles level within 4 s of touchdown (measured 2.2 s) with its moments and motors under 0.05 (measured under 1e-6) and never reads landed; an airspeed swinging across the limit doesn't end the rest; and it takes off from one with no more tilt or drift than when it was armed there, at most 1 s later (measured 0.7 s) |
| `hil` | Hardware in the loop over the link (`lapwing_link::hil`, loopback, [#243](https://github.com/wboayue/lapwing/issues/243)): a board's loop on `Fused<LinkSensors, FusionNav>`, stepping once per frame, and the host's `HilPlant` fly a climb and half-stick pushes bit for bit as the same loop on `Sensed` |
| `saturation` | Each limit (tilt caps, altitude thrust, moments, mixer collective, mixer near idle) sets its `Saturation` flags, and a hover sets none |
| `autotune` | `StagePlan::copter_design_search` from low, a little high (×1.5), and far too high (×3, steps clip) rate gains tunes every stage to gains that agree within 25%; a design that rings goes back to its start, lowered first if its windows clip; under a 0.40 yaw trim (QuadCopterX's), the yaw rate search tunes every airframe from core's defaults and from a start with I as high as P (0.6, 0.6) to gains that agree within 25%, and QuadCopterX's yaw (`quad_x` at twice the yaw inertia) from its own gains too, the mixer never clipping, its steps rising and settling within the 1 s yaw step test and meeting the spec on their pair means; from core's defaults, every airframe's roll rate loop rises within 25% of the fastest P/D pair that meets the spec (`racer` at its 75 Hz gyro low-pass) |
| `robustness` | `StagePlan::copter_design_search` on every airframe × perturbation set (clean, 10 and 25 ms delay, gyro noise with a 90 Hz tone, CG offset, weak motor, 10 ms delay with the noise, all combined) × start (core's default gains; ×3 the airframe's rate gains): every roll and pitch loop designed, yaw rate searched, then each roll and pitch loop tuned by a search from its design, the result (yaw rate included) meets the `step_response` targets on that same plant, within a simulated-time budget. Clean and 10 ms rows pass, as do 25 ms rows but `racer`'s from the high start, whose ×3 start breaches the rate envelope in the first fit; every CG offset and weak-motor row; every noise, delay-noise, and combined row, the noise rows also on noise seeds 2–5. The noise rows fly a gyro notch at the tone, and under noise each step is judged on the mean of 4; on a plant with a trim (CG offset, weak motor), each step starts after a 30 s hover, by when the rate I holds the trim. |
| `initial_gains` | `lapwing::tuning::initial::estimate` from each copter's mass, size, thrust, motor lag, and prop, and the sim's inertia and yaw torque as a bench would measure them (`quad_x`, `heavy_quad`, `racer`, `quail_x4`, `alia250_hover`): the predicted acceleration and motor lag within 5% of `IdentifyProbe`'s fit; rate P and D at most the autotuned, angle P at most 9; the `step_response` targets clean and with 10 ms of delay the estimate didn't model, but for a rate rise within 0.20 s and yaw judged on the 1 s yaw step (rise within 0.30 s); the large-copter allowance on the Alia's roll and pitch; the calm-air hover and gust return. The Alia's yaw and heading clip and stay ignored ([#980](https://github.com/wboayue/lapwing/issues/980)). From a builder's easy inputs, at the ends of their error band (the weighed parts' inertia at the Quail X4's 0.891/0.884/0.983× and at the truth, the yaw torque from the prop at 0.85× and 1.80× a prop's): the same bands, the yaw rate rise within 0.75 s from the prop (0.676 s measured), and the Alia's roll and pitch on its measured yaw torque ([#995](https://github.com/wboayue/lapwing/issues/995)) |
| `autotune_methods` | `#[ignore]`d sweeps behind the design search's loop shaping (`docs/architecture/autotune-design-search.md`) ([#312](https://github.com/wboayue/lapwing/issues/312)): the design search's time per stage, the fastest-rising rate P/D pair that meets the spec against the design search's ([#531](https://github.com/wboayue/lapwing/issues/531)), rate-axis identification with pole-placement and loop-shaping designs, and ArduPilot's QuikTune ramp, each held to the `step_response` spec on its plant; tables only, no asserts |
| `identify` | `IdentifyProbe` through `CopterStabilizer` on roll and pitch, every copter airframe × clean, 10 ms, and 25 ms delay × low and ×3 start: fits a delay of 1, 2–3, and 6–7 ticks, and each model's motor lag (`motor_time_constant_s`) within 5% ([#516](https://github.com/wboayue/lapwing/issues/516)), two of `racer`'s ringing ×3 starts only once lowered as the autotune lowers them; with the physics 12% ahead of the ticks, the designed rate P is no higher and at most 15% lower ([#524](https://github.com/wboayue/lapwing/issues/524)) |
| `plane_level` | The line north at 100 m and 15 m/s in calm air, a 5 m/s headwind, and a 5 m/s crosswind: altitude within ±1 m and airspeed within ±1 m/s (ArduPilot's autotest bands) for 30 s after settling, on the line |
| `plane_step` | Roll ±30° and pitch ±10° steps in absolute attitude mode from level flight: rise within PX4's 2.2 × the attitude time constant (`FW_R_TC`, `FW_P_TC`), overshoot within the copter spec's 5%, settled in 4 s, surfaces unclipped past the copter angle steps' allowance |
| `plane_route` | A leg climbing 200 m in 200 m, steeper than the airplane climbs: within 60 m of its waypoint (measured 52 m + margin) until within 10 m of its altitude (PX4's `NAV_FW_ALT_RAD`), then on to the route's end (#451) |
| `plane_turn` | A loiter by guidance and a held 30° and 45° bank: sideslip within 2.5° (measured + margin); the loiter also within 5 m of its circle and ±1 m of its altitude (ArduPilot's band) |
| `plane_stall` | A zoom at zero throttle on a held pitch-up rate, wings level and rolling, until past the stall: every state finite, body rates bounded, flying again within 2 s of the entry's end, at most 60 m lost (wings level, the held pitch-up carries the tail slide over the back), off the ground (measured + margin) |
| `maneuver` | A `ManeuverRunner` from the line on `airframes::plane()` and the plane sides of the tailsitter and `explora()`: a 90 and 180°/s roll both ways turns a full turn before its timeout holding its height (the plane and tailsitter lose at most 4.3 and 3.4 m and climb at most 2.5 m; the eXplora at most 5.8 m and 3.5 m, held to RealFlight's 5.1–5.2 m loss at 90°/s, [#619](https://github.com/wboayue/lapwing/issues/619)); a 10 m and 25 m loop spans its radius within 5% and ends within 0.5 m of its entry height (the eXplora within 8% and 3.0 m, held to RealFlight's 5.8% and 2.2 m, [#630](https://github.com/wboayue/lapwing/issues/630)); a 1 rad/s roll and pitch doublet's first half peaks as a held step does at cruise thrust and settles by its pause's end; each recovers within 2 s and flies the line again; the eXplora's 60°/s doublets peak within 1.3× of the command; centered rate sticks hold the pitch of level flight within 0.5° over 10 s (the eXplora losing airspeed within 35% of RealFlight's 31 m/s per unit of thrust setpoint stepped down into them, [#651](https://github.com/wboayue/lapwing/issues/651), and drifting within 1.4° per m/s it loses, 3.9× RealFlight's 0.36°, [#642](https://github.com/wboayue/lapwing/issues/642)); `flights/explora_loops.csv` flown whole to its landing, each pause before its 45° turn starting within 1° of the bank `explora_acro.csv`'s maneuvers start at on the same leg flown straight on, and holding its height within 1 m ([#1116](https://github.com/wboayue/lapwing/issues/1116)); `flights/explora_aerobatics.csv` flown whole: its rolls each way and loops turn full turns, it stays above the 36 m floor its header states from the first maneuver to the back transition, and it lands within 0.5 m of the start ([#1135](https://github.com/wboayue/lapwing/issues/1135)) |
| `hover_legs` | Hover legs on `tailsitter()` and `explora()`, belly first and along the span at 1.5 and 3 m/s and through a 1.5 m/s span wind, stop on their waypoint: overshoot within 0.5 m, settled within 0.2 m in 35 s (the eXplora's in 45 s: its belly drag slows the last 0.2 m, against RealFlight's 27.6 s belly first at 3 m/s; measured + margin; main overshot 1.0–2.5 m, [#609](https://github.com/wboayue/lapwing/issues/609), [#966](https://github.com/wboayue/lapwing/issues/966)) |
| `tailsitter_hover` | Takes off from its tail and holds a nose-up hover: within the copter's calm-air bands; near the waypoint in a steady 3 m/s wind on the belly or along the span, and a 5 m/s one with 4 m/s along the span; back after a 5 m/s gust either way; turning a 3 m/s wind from the belly onto the span at 60°/s within 3 m (half RealFlight's 6 m, [#417](https://github.com/wboayue/lapwing/issues/417)); 10 and 20 m hover legs along the span, then their ends held within the calm-air bands (measured + margin) |
| `tailsitter_transition` | Against PX4's VTOL limits (`vtol_att_control_params.yaml`), calm air: from a hover at 30 m, forward to plane flight within 15 s (`VT_TRANS_TIMEOUT`), then the line held within `plane_level`'s bands; back to a hover ahead on the line within 10 s (`VT_B_TRANS_DUR`), then held within the copter's calm-air bands; a forward transition ended by a `Copter` request, the timeout (`TransitionTimeout`), or an 8 m/s span gust past a 1° roll limit (`RollError`); `Plane` requested below `min_height_m` refused (`BelowMinAltitude`) until it climbs past. Each loses at most 20 m (`VT_QC_T_ALT_LOSS`, until 5 s after). The back transition climbs at most 10.5 m (measured 9.5 m), hands over not sinking past the sink guard's limit, and keeps thrust above zero until 5 s after the handover; ramps at thrust 0.3 and 0.5, which stall nose-high, still hand over within those limits on the sink guard ([#343](https://github.com/wboayue/lapwing/issues/343)). A fast ramp that arrives climbing keeps the hover's integrals through the handoff ([#326](https://github.com/wboayue/lapwing/issues/326)). A forward transition ended by the timeout or the roll limit hovers where the hover took over, within the calm-air bands after 35 s ([#453](https://github.com/wboayue/lapwing/issues/453)); with a motor stopped or the elevons hard over partway, either transition is cut short before the wing tilts past 45° ([#1111](https://github.com/wboayue/lapwing/issues/1111)), and a 5 or 8 m/s updraft that drops the eXplora's nose through level late in the forward ramp isn't; a dive with the wings level, from elevons down or motors out, falls back to a hover for the height it loses (`AltitudeLoss`), out of the ramp or the plane flight after it ([#1121](https://github.com/wboayue/lapwing/issues/1121)); a plane leg sinking through a 20 m `plane_min_height_m` falls back to a hover at most 5 m below it (measured 3.3 m at a 4.6 m/s sink), then holds there ([#450](https://github.com/wboayue/lapwing/issues/450)); `explora()` asked for 24 m/s, past its top speed, flies its 18 m/s limit within 2 m of its altitude (measured 1.2 m; 11.0 m under a 25 m/s limit, [#1110](https://github.com/wboayue/lapwing/issues/1110)) |
| `estimation` | The copter on `ComplementaryFilter`'s estimate instead of the true state, from synthesized sensors (`Sensed`; [#241](https://github.com/wboayue/lapwing/issues/241), [#79](https://github.com/wboayue/lapwing/issues/79)): altitude hold through half-stick pushes and a turn, within measured bands on tilt, heading, height, and drift, from noise-free sensors, noisy ones, and noisy ones with the physics 12% ahead of the ticks; a waypoint with no horizontal position to fly by is hovered level at its altitude; a link lost in a hover or a full climb, with motors 10% weak, as tuned, and 10% strong, holds the height for 30 s (measured + margin, [#715](https://github.com/wboayue/lapwing/issues/715)); on `FusionNav`, a GNSS fix lost, stuck on one solution, or jumped 50 m for good mid-leg is flagged (within PX4's `EKF2_NOAID_TOUT`, or the rejection timeout for a jump) and the failsafe lands within 1 s, and a 1 s jump or stuck receiver is flown through ([#812](https://github.com/wboayue/lapwing/issues/812)); after a lasting jump with GNSS still fused, the failsafe land from 5 m or 30 m disarms within 1.5 s of touchdown on seeds 0–9 (ArduPilot's `LAND_DETECTOR_TRIGGER_SEC` 1 s, measured 1.05 s; 2 of seeds 10–109 from 5 m exceed it; [#923](https://github.com/wboayue/lapwing/issues/923)); on ground 0.7 or 1 m higher than known, in 6 m/s of wind, a touch that levels a copter its estimate reads as leaning loses the position, which reads unhealthy on the tick it reads NaN, and the failsafe lands level and disarms ([#1114](https://github.com/wboayue/lapwing/issues/1114)); an autotune's hold that loses its position (a fix lost, on `FusionNav`) lands and one that loses its height descends, sinking under 1.5 m/s (measured 0.72–1.01) under resting zero-throttle sticks, and disarms on the ground ([#1001](https://github.com/wboayue/lapwing/issues/1001)); the estimator failsafe's land of a waypoint without a position disarms within 1.1 s of its start on the ground (measured 1.00 s), and from 5 m, its descent gentle, only once down ([#1066](https://github.com/wboayue/lapwing/issues/1066)) |
| `explora` | `explora()`'s hover in its nose-up view, with RealFlight's exchange delay and gyro noise: the hand tune's and RealFlight's autotuned gains' step tests end within 0.1 of RealFlight's finals and rise within a factor of 2 of its times, and `StagePlan::copter_design_search` from the hand tune runs every stage, designs pitch within 25% of RealFlight's ([#1053](https://github.com/wboayue/lapwing/issues/1053); roll does on the copy with RealFlight's motor lag, which the tuned roll rate's steps fly too, [#1057](https://github.com/wboayue/lapwing/issues/1057); from a design that cancels all of that lag, the roll rate search keeps the run's start rather than steps that never rise, [#1056](https://github.com/wboayue/lapwing/issues/1056)), and ends on gains that meet the step spec on every loop but yaw rate, which settles short as RealFlight's tuned yaw rate does ([#587](https://github.com/wboayue/lapwing/issues/587), [#619](https://github.com/wboayue/lapwing/issues/619)); hover descents 60 → 20 m hold the nose (view pitch sd ≤ 1°, RealFlight 0.04–0.9°) on the autotuned gains at 1.5 and 3 m/s, and on a soft pitch tune at 1.5 m/s, and swing it within half of RealFlight's sd on the soft tune at 2, 2.25, 2.5, and 3 m/s (3.09°, 5.22°, 6.63°, 9.05°) and at 3 m/s with its pitch rate P at 0.45 and 0.6 (5.40°, 3.12°: `docs/findings/explora-belly-forces.md`, [#647](https://github.com/wboayue/lapwing/issues/647), [#962](https://github.com/wboayue/lapwing/issues/962), [#966](https://github.com/wboayue/lapwing/issues/966)); their mean elevon sits within 0.05 of RealFlight's at 1.5–3 m/s (0.146–0.198, [#966](https://github.com/wboayue/lapwing/issues/966)); diagonal descents on the tilt cap at 1.5, 2, and 2.5 m/s, belly and back first, hold the nose, run the belly air of each belly-first and back-first pair, as the pair's mean, within 25% of RealFlight's (back first at 2.5 m/s alone reads 0.48 m/s against RealFlight's 0.34, 41% over), and split their elevons into the half that flips with direction and the half that doesn't each within 0.05 of RealFlight's ([#966](https://github.com/wboayue/lapwing/issues/966)); a 5° kick moves the hover along its belly 0.413 m/s² per rad/s² of pitch acceleration, against RealFlight's 0.39–0.42 on the same fit, and with the pitch rate added to the fit leaves a rate term of −0.70 m/s² per rad/s (the belly drag behind the center of mass), within 0.4 of RealFlight's −0.9 to −1.4 ([#966](https://github.com/wboayue/lapwing/issues/966)); with RealFlight's push along the belly and 16% more (`BellyForces`, 0.43 and 0.50 m arms), a hover kicked 5° settles under 5°/s of pitch rate rms (ArduPilot's `AUTOTUNE_LEVEL_RATE_RP_CD`), and the design search from the autotuned gains runs every stage ([#949](https://github.com/wboayue/lapwing/issues/949)); through a forward ramp in calm air and a 1.4 m/s crosswind, the yaw fade keeps the elevons apart by at most 0.106, twice RealFlight's worst ramp on the slower yaw gains, and not growing at its end, where the same gains unfaded ring them ([#1064](https://github.com/wboayue/lapwing/issues/1064)) |
| `quadplane_hover` | Takes off from its gear on the lift rotors and holds a hover within the copter's calm-air bands, the pusher stopped |
| `quadplane_transition` | Against PX4's VTOL limits, as `tailsitter_transition`, calm air: from a hover at 30 m, forward to plane flight within 15 s (measured 8.2 s), then the line held within `plane_level`'s bands; back to a hover where it stops within 10 s (measured 5.7 s), then held within the copter's calm-air bands, and so are hover points 120 m ahead of and behind it, flown to after the handover; a pusher too weak for the airspeed gate times out (`TransitionTimeout`) and hovers where it did within the calm-air bands, `Plane` still asked for toward a waypoint 100 km off ([#453](https://github.com/wboayue/lapwing/issues/453)); the link going silent mid-transition hands over to `HoldCommander`, back on the lift rotors, which holds where it engaged. Each loses at most 20 m (`VT_QC_T_ALT_LOSS`, until 5 s after). A plane leg sinking through a 20 m `plane_min_height_m` falls back to a hover (`BelowPlaneMinAltitude`) at most 5 m below it (measured 0.7 m at a 3.5 m/s sink), then holds where the hover took over ([#450](https://github.com/wboayue/lapwing/issues/450)). On `alia250()`: the back transition from 45 m/s ends on speed (5.2 m/s at most) before its 28 s timeout, the nose up to slow it, climbing at most 7 m (measured 21.2 s, 4.9 m, [#496](https://github.com/wboayue/lapwing/issues/496)); a dive through a 20 m floor at 53 m/s and 6.2 m/s of sink falls back at most 5 m below it on full lift (measured 2.4 m, [#493](https://github.com/wboayue/lapwing/issues/493)) and hands over on speed. On `alia250_back_transition()`: slowing from 45 and 50 m/s, the nose swings up within 5.5° of the mean of X-Plane's two flights at each speed (measured 46.0° and 45.0° against 47.9° and 42.5°, [#1152](https://github.com/wboayue/lapwing/issues/1152)) |
| `quadplane_waypoints` | Copter legs on the lift rotors from a hover at 30 m, each within PX4's 20 m altitude loss (`VT_QC_T_ALT_LOSS`) and then held within the copter's calm-air position and altitude bands: in calm air 100 m ahead, behind, and to the side, uncapped and at ArduPilot's 5 m/s `Q_WP_SPD`; in an 11 m/s headwind a takeoff and hold, and legs upwind and downwind at 5 m/s ([#427](https://github.com/wboayue/lapwing/issues/427)); `alia250` reaches a waypoint in an 8 m/s crosswind from either side ([#1156](https://github.com/wboayue/lapwing/issues/1156)) |
| `alia` | The Alia 250, a full-size multirotor, on the autotune plan scaled to it (`tests/common/large.rs`: 0.2 rad/s rate and 5° angle steps, a 30 s settle): every stage `Tuned` from rate P 1 and 3 to the airframe's gains within 25%, and on the design search scaled to it (rate D 0) every loop `Designed`, then tuned or kept, to the same gains ([#572](https://github.com/wboayue/lapwing/issues/572)), and through 0.0005 and 0.005 rad/s of gyro noise too, two seeds each (from 0.01 rad/s it completes with P low, not tested) ([#1078](https://github.com/wboayue/lapwing/issues/1078)); every loop's steps (yaw rate 0.2 rad/s, heading 29°) within the step spec's overshoot, bounce-back, settling, and clipping bands (PX4's rise time aside: the motors alone lag 0.17 s); the calm-air hover bands; back after `hover`'s gust (measured + margin) |
| `alia_plane` | `alia250()` in plane flight from 300 m at 45 m/s: level flight within ±5 m and 1.5 m/s of climb rate for 2 minutes, and a climb asked for at 40 m/s that the pitch limit can't make alone climbing at least 1 m/s on full thrust ([#454](https://github.com/wboayue/lapwing/issues/454)); PX4's attitude step spec on 20° roll and 5° pitch steps (roll's overshoot measured, [#458](https://github.com/wboayue/lapwing/issues/458)); ±30 m altitude steps and a turn entry within measured bands; entering plane flight from a forward transition within PX4's 20 m (`VT_QC_T_ALT_LOSS`), and within 30 m at 1.5× the pitch rate P and 2× the TECS damping ([#392](https://github.com/wboayue/lapwing/issues/392)) |
| `quadcopter_x` | On `airframes::quadcopter_x()` under RealFlight's yaw torque and trim: a roll at 170 and 360°/s streamed as RealFlight's runs on main were (those passing the tick-rate screen, all in the fit's set), its last rates for 0.2 s, then `HoldCommander` from past 110° of tilt, losing height within 1.0 m of RealFlight's and coming level within 0.75 s of it (measured 0.6 m and 0.51 s, [`docs/findings/quadcopterx-fall-rights.md`](https://github.com/wboayue/lapwing/blob/main/docs/findings/quadcopterx-fall-rights.md)); and a hold taking over past 110° at any point of a 170, 360, or 720°/s roll streamed up to 1 s rights it within RealFlight's worst plus that tolerance, 12.6 m and 2.35 s (measured 11.6 m, 1.92 s). The design search from core's defaults under 0.003 and 0.005 rad/s of gyro noise reads the 15 ms motor lag within 5 ms, designs and tunes rate P within 25% of the noise-free run's, and the tuned loop hovers with 4 ms more delay and 1.5× the authority at no more than twice its own rate ([#1055](https://github.com/wboayue/lapwing/issues/1055)) |
| `quail_x4` | On `airframes::quail_x4()`: the design search from core's defaults tunes every loop's P to within 25% of the airframe's, every loop meets the step spec, and it hovers on RealFlight's hover motor command. From RealFlight's hand tunes, with 16–24 ms of delay and 0.001–0.002 rad/s of gyro noise, on this inertia and the 34-part one, the design search reads the 60 ms motor lag as 45–75 ms (measured 50.2–55.3 ms) and completes with every design holding ([#959](https://github.com/wboayue/lapwing/issues/959), [#1061](https://github.com/wboayue/lapwing/issues/1061)). With 1.4, 1.6, 1.7, and 2 times the roll and pitch inertia, with no noise and 0.001 rad/s, the design search from core's defaults tunes every loop to the step spec, and at twice with 10 ms of delay too it completes, slow ([#1084](https://github.com/wboayue/lapwing/issues/1084), [#1100](https://github.com/wboayue/lapwing/issues/1100)) |
| `righting` | The attitude loop's righting rate on `quad_x`: a hold taking over a 170°/s roll upside down (105–173°) turns it back faster than halfway from the everyday cap to the righting rate (measured 195–207°/s, 114–125°/s without righting); a full roll, and a full diagonal, stick reversal in attitude flight turns within 5% of the everyday cap (measured 0.9%), so righting stays out of everyday flight ([#892](https://github.com/wboayue/lapwing/issues/892)) |
| `determinism` | A windy, gusty route twice gives bit-identical states, clean and with every perturbation on (one seed); the airplane's line, the tailsitter's takeoff, transition to plane flight, and back, the quadplane's takeoff to a hover through the same wind, and `quail_x4_on_box()`'s liftoff from a slope with a rear corner pinned 0.3 s too |
| `ground_contact` | `quail_x4_on_box()` as a `SimCopter`: starts at rest on its corners with no drop (moving under 0.01 mm in 5 s), a start below its rest height too; reads off the ground in the air; rests on a slope level to it within 0.05° (`with_ground_slope`), its friction holding it on 10° to friction's creep (20% margin); a pinned corner held within 2 mm for its time then let go, and pinned in the air falling free; on its back at full throttle, sunk no deeper than its four springs under the weight and thrust (10% margin); a 50 m/s landing no deeper than the springs undamped (`v·√(m/4k)`) and at rest within 5 s; NaN and infinite commands finite; at 0.99 of the stability bound on stiffness and damping together, eight points (the box's corners, a flat ring) at rest within 5 s of a tumbling drop, and 1.01 rejected; a slope or pin it can't have rejected. The contact's physics (`src/contact/tests.rs`): a level rest with each corner carrying a quarter of the weight and sinking `m·g/4k` within 1%; a center of mass 20 mm off loading the near corners by the lever rule within 2%; at rest on 0.5° and 5° slopes creeping under `SLIP_MPS·tan θ / friction` (20% margin) and sliding past friction's angle as Coulomb friction gives within 5%; uneven thrust pivoting on the far edge between the rigid body's rates about that edge held and sliding; tipping over an edge only past its balance angle, 64.9°; a clean liftoff; a point's push as spring and damper along the normal, never pulling; a pinned corner held within 2 mm with no end under the weight, then for its hold past the thrust passing the weight, then let go, its hold the same spring and damper in every direction, and a point pinned in the air free until it touches; each parameter's range and the step's stability bound at both sides |
| `quail_x4_liftoff` | `quail_x4_on_box()`'s liftoff to a waypoint hold 5 m over the origin (`CopterGuidance`, `CopterStabilizer`), on its own rate gains and RealFlight's (roll/pitch P 0.773/0.786, I 0.155/0.157, D 0.06), with no trim and RealFlight's 0.11 N·m nose-up trim, free and with each rear corner pinned 0.19, 0.31, 0.36, and 0.37 s past the thrust passing the weight (RealFlight's upsets kept one down 0.186–0.372 s past first motion, [`quail-x4-corner-hold`](https://github.com/wboayue/lapwing/blob/main/docs/findings/quail-x4-corner-hold.md)): peak tilt under #985's 10° upset (measured 0.0–0.8° free, 1.1–8.0° pinned) |

## Timing

Lockstep, no wall clock. `actuate` stores the actuator commands; `state(dt)` integrates them
over `dt` in steps of at most the model's `max_step_s` and returns the result, so tick *n* sees tick *n − 1*'s
command, plus `Perturbations::actuator_delay_s` when set. The priming call (`dt` zero) returns
the current state without stepping. State is exact (no estimator) apart from the gyro noise
below, and the same inputs and seed give the same flight bit for bit.

## Model

Shared by every vehicle:

| Part | Model |
|---|---|
| Rigid body | NED world, FRD body; mass, diagonal inertia, gravity; Euler's equations with the gyroscopic term; semi-implicit Euler, steps of at most `max_step_s` (1 ms for every airframe) |
| Wind | Steady wind plus an optional "1 − cos" `Gust`, a function of simulated time only |
| Ground | Plane at altitude 0. Contact stops sinking; resting (thrust and lift below weight) holds the body level (a tailsitter nose up on its tail), or on its back when it comes down more than 90° from that, as RealFlight's Quail X4 lay at roll 178° after a crash ([#986](https://github.com/wboayue/lapwing/issues/986)); heading kept; stops rotation, and applies Coulomb friction. A `SimCopter` with `MultirotorModel::ground_contact` rests on its contact points instead (below) |

`SimCopter` (`MultirotorModel`):

| Part | Model |
|---|---|
| Motors | First-order lag on each command; thrust `max_thrust_n · command^thrust_exponent` (2 when the command sets prop speed, 2/3 when it sets motor power); yaw drag torque ∝ thrust |
| Geometry | From the mixer's rows: a roll or pitch factor of 1 acts at `moment_arm_m`, a yaw factor of ±1 gives `yaw_torque_per_thrust_m`, so torques always match what the mixer expects. Motor-only mixers (servo rows are rejected) |
| Aerodynamics | Linear drag on the velocity through the air, acting `drag_center_height_m` above the center of mass (0, through it, but on `quadcopter_x`), so air across the body turns its top downwind; linear rotational damping |
| Ground contact | Opt-in (`ground_contact: Some(ContactPoints)`; `None` on every airframe but `quail_x4_on_box()`): 3–8 points of the frame (a box's corners, `ContactPoints::box_corners`, or leg tips), each a spring and damper along the ground's normal that never pulls, and Coulomb friction (`ground_friction`) falling linearly to zero below 10 mm/s of sliding; the ground a plane through the origin, level or sloped (`SimCopter::with_ground_slope`); `validate` holds stiffness and damping to what `max_step_s` integrates stably. It rests unevenly, pivots, tips over, and lies on its back. `SimCopter::with_pinned_contact_point` holds one point as a hinge (no lift, no slip) for a set time past the thrust passing the weight: a stress case, not a ground |

`SimPlane` (`FixedWingModel`, `AeroCoefficients`):

| Part | Model |
|---|---|
| Aerodynamics | Stability derivatives (Beard and McLain, *Small Unmanned Aircraft*, ch. 4) on the air-relative velocity: lift, drag, and the pitch moment on the air in the plane of symmetry alone (air along the span lifts and drags nothing, as Gazebo's `LiftDragPlugin`), lift linear in α, blended by a sigmoid at the stall into a flat plate's, so it falls off past it; parasitic plus induced drag, blended the same way into a flat plate's `2·sin²α`; side force from sideslip and rudder; roll, pitch (static stability on `sin α`), and yaw moments from α, β, the body rates (damping), and the surfaces; per airframe, the zero-α pitch moment leaves dynamic pressure either side of a knee airspeed, down to a floor (`explora()`'s, fitted on RealFlight's trim at 14 and 18 m/s and its centered-sticks drift below 14), and shrinks to a share of itself with the air from behind (`c_pitch_0_tail_first_share`, by `max(−cos α, 0)`; `explora()` keeps a quarter, fitted on RealFlight's elevon trim through its hover descents). Past the stall, per airframe: the pitch moment blends into a flat plate's (its normal force at a center of pressure moving from mid-chord broadside to the three-quarter chord reversed), and the surfaces lose the free stream, working in the prop wash alone (the tailsitters'). Bounded at any α, broadside and backward included |
| Surfaces | First-order lag on each servo; the mixer's servo rows say which of the aileron, elevator, and rudder axes each moves (an axis's deflection is the servos' least-squares fit to the row factors, so elevons work too), times `max_deflection_rad` |
| Prop | The motor rows, after `motor_delay_s` (a prop slow to spin up; 0 but on the eXplora) and through the motor lag, thrust `max_thrust_n · command²` along body `x`; no torque, no falloff with airspeed |

`SimTailsitter` (`TailsitterModel`: a `FixedWingModel` plus the motors and their wash) is
`SimPlane`'s physics with:

| Part | Model |
|---|---|
| Motors | Each motor's thrust along body `x`; a mixer yaw factor of ±1 acts at `motor_arm_m` from the centerline (differential thrust); `max_thrust_n` per motor |
| Prop wash | `PropWash`: actuator-disc momentum theory along the thrust axis, `surface_fraction` of it over the surfaces, so the elevons work in a hover. Nose first, the far wake's `thrust / disc area` of added dynamic pressure; sinking tail first, the static jet less the sink, `sink_loss` times momentum theory's loss, linear in the sink or (`SinkLossCurve::Exponential`) falling off as `e^−x` (`explora()`: exponential at 3.2, fitted on RealFlight's descents), so the elevons lose authority as it sinks (no vortex-ring flow: RealFlight's eXplora shows no thrust lost sinking at 3 m/s). The jet damps the wing's turn rates over the span it covers, `damping_fraction` of the wing's damping (`span_damping_share`: strip theory), the only damping in a hover. The wash pitches the wing on its own, `pitch_moment` of its pressure over the surfaces, and `stall_pitch_moment` more past the stall nose first as the free stream takes over (`explora()`: fitted on RealFlight's hover trim and back ramps) |
| Belly forces | `BellyForces`, off by default: a push along body `z` with the body's pitch, `pitch_force_arm_m` m/s² per rad/s² of its pitch acceleration from every moment, and a drag linear in the air's speed along the belly, `drag_per_s`, at `drag_arm_m` behind the center of mass (reading the pitch rate's air there and pitching the body), both as far as the wash makes the surfaces' pressure, the drag also as the square root of the wash pressure a sink leaves. `explora()` flies RealFlight's push, a 0.40 m arm (0.413 m/s² per rad/s² fitted through a kick, the drag's moment included, against RealFlight's 0.39–0.42), and a 3.8/s drag 0.17 m behind, fitted on RealFlight's diagonal descents and onset map ([explora-belly-forces](../../docs/findings/explora-belly-forces.md)) |
| Frame | Airplane FRD body: hovering nose up is 90° of pitch, level in `View::tailsitter`; it rests on its tail |

`SimQuadPlane` (`QuadPlaneModel`: a `FixedWingModel` plus `LiftRotors`; the pusher is the mixer's one `MixRow::pusher` row) is
`SimPlane`'s physics with:

| Part | Model |
|---|---|
| Lift rotors | `SimCopter`'s motors along body `−z`: lag, `max_thrust_n · command²`, roll, pitch, and yaw torque from the mixer's motor rows (all but the pusher) |
| Pusher | The mixer's `MixRow::pusher` row (exactly one, else `ModelError::PusherCount`): `SimPlane`'s prop along body `x` (the `FixedWingModel`'s thrust and lag) |
| Lift-rotor drag | In-plane H-force: linear drag on the air's velocity in the body `x`–`y` plane, `drag_n_per_mps` at full lift thrust, scaled by the thrust, so none with the rotors stopped. Booms and stopped rotors are in the wing's `c_drag_0` |
| Translational lift | Thrust a rotor gains in edgewise air at its still-air power, by momentum theory on `disc_area_m2`; 0, as every airframe but `alia250_back_transition()` has it, gains none |
| Slow lag | `SlowLag`, off by default: under `below_command` a rotor's lag grows as one over the command it runs at, to at most `longest_s` |
| Edgewise pitch | `EdgewisePitch`, off by default: a nose-up moment flying forward, the rotors' thrust on an arm that levels off at `arm_m` and is half that at `half_mps` |
| Stall swing | `StallPitchUp` on the wing, off by default: a nose-up moment past the stall, half a sine over its angles of attack |
| Frame | Airplane FRD body, which is also the hover's: it hovers level and rests level on its gear |

`Perturbations` (`with_perturbations` on any vehicle, all off by default) bring the things that
most often break a tune on hardware. Each is a range to sweep, so a method that passes on them
isn't fitted to one clean plant:

| Perturbation | Model |
|---|---|
| `actuator_delay_s` | Motor and servo commands applied this long after `actuate`, to the integration step; up to `MAX_ACTUATOR_DELAY_S` (50 ms) |
| `gyro` | Gaussian white noise at `rms_radps` per axis from a seeded generator, plus an optional `Vibration` tone, on the reported body rates only. Sampled at the tick, so a tone above half the loop rate aliases |
| `disturbance_moment_nm` | A constant FRD body moment (CG offset) |
| `motor_thrust_scale` | Each motor's thrust as a fraction of the model's (mismatch); its yaw torque follows |
| `time_scale` | Simulated seconds per second of each `state` call's `dt`: above 1, a host that ticks slower than the loop's rate while every tick passes the nominal `dt` (RealFlight at about 223 Hz under 250 Hz: 1.12) |

Airframes span the plausible range of multirotors, so a method checked on all of them isn't
fitted to one. Each is an X quad with the hover thrust derived from the model and roll and pitch
gains from the sim autotune. `quad_x`, `heavy_quad`, and `racer` fly the thrust curve that
linearizes their quadratic motors, and core's guidance defaults but for 4× core's altitude gains
(RealFlight's QuadCopterX's, #360). The VTOL airframes' hover sides fly the same curve and
altitude gains, their thrusts taken from the squared curve their RealFlight counterparts were
tuned on at the same motor command (#759). `alia250_hover` flies a curve of 1.5 against its motors'
command^(2/3), on 3× core's altitude gains, so its land gives up 0.89 g (#1083).

| Airframe | Mass | Motor to motor | Thrust-to-weight | Motor lag | Prop | Source |
|---|---|---|---|---|---|---|
| `quad_x()` | 1 kg | 250 mm | 2.4 | 30 ms | 5 in | Plausible 5-inch with a camera; yaw and heading hand-tuned on the step responses |
| `heavy_quad()` | 3 kg | 350 mm | 2 | 50 ms | 7 in | Mass and diagonal from ArduPilot SITL's default frame; yaw and heading `quad_x`'s |
| `racer()` | 0.8 kg | 250 mm | 8 | 15 ms | 5 in | Mass and diagonal from ArduPilot SITL's freestyle model; yaw and heading `quad_x`'s |
| `alia250_hover()` | 2,857 kg | 5.2 m × 6.1 m | 1.34 | 170 ms | 3.81 m | X-Plane's Alia 250 (`.acf`, `engine-sweep-xplane`); yaw and heading hand-tuned on its yaw steps; not in `all()` (below) |
| `quail_x4()` | 1.473 kg | 500 mm | 2.96 | 60 ms | 10 in | RealFlight's Quail X4 (`.RFX`, liftoff thrust curve, hover command); inertia, damping and drag scaled from `quadcopter_x()`; sim-autotuned; not in `all()` (Limits below). `quail_x4_on_box()` is the same on its fuselage box's corners (310 × 310 × 100 mm, bottom 72.6 mm below the center of mass) |
| `quadcopter_x()` | 1.67 kg | 435 mm | 2.57 | 15 ms | 8 in | RealFlight's QuadCopterX (`.RFX`, fitted to its falls); RealFlight's hand-tuned configs, so not in `all()` (its tests hold sim-autotune bands) |

`heavy_quad` and `racer` take ArduPilot's ring inertia (half the mass on the motor ring); their
thrust-to-weight and motor lag are chosen to span the range (sources in `airframes` rustdoc).
`quad_x`'s inertia is chosen, not buildable: its 0.01 kg·m² of roll is more than its whole
1 kg at the motors gives (0.0078), and its 0.018 of yaw more than 0.0156, so it scores how far
a design tolerates an inertia's error, not a model of one from parts (#995).

`quadcopter_x()` is RealFlight's QuadCopterX: mass and prop hubs from its `.RFX`, thrust going
with command^1.85, and roll inertia, motor lag, damping, drag, and the drag's center (5.2 cm
above the center of mass) fitted to nine RealFlight runs of the hold righting it after a roll
([`docs/findings/quadcopterx-fall-rights.md`](https://github.com/wboayue/lapwing/blob/main/docs/findings/quadcopterx-fall-rights.md),
[#892](https://github.com/wboayue/lapwing/issues/892)). It flies `lapwing-sitl-realflight`'s
configs for the QuadCopterX, its hover thrust measured there, but for the yaw trim, which
answers a steady yaw torque RealFlight's model has and this one doesn't (`tests/common/yaw.rs`
adds both).

`plane()` is ArduPilot SITL's default airplane (2 kg, 1.88 m span, 0.45 m² wing, its
coefficients and ±20° surfaces) on `TableMixer::plane()`, with the Aerosonde's inertia scaled
to it, ArduPilot SITL's default servo lag (0.14 s), and a prop of static thrust-to-weight 1.2.
It flies core's plane stabilizer and guidance defaults at a 15 m/s trim airspeed, except
for what the model gives: each rate loop's feedforward from its rate damping and the cruise
thrust from its level-flight drag; pitch rate I is tuned to the plane step spec (sources in
`airframes` rustdoc).

`quadplane()` is ArduPilot SITL's quadplane (`plane()`'s wing and aerodynamics with an X quad,
4.5 kg, lift rotors 350 mm apart across the diagonal) on `TableMixer::quadplane()`: lift rotors
on motors 0–3 in `quad_x` order, the pusher on motor 4, the ailerons, elevator, and rudder on
servos 0–2.
Inertia is `plane()`'s Aerosonde scaling at 4.5 kg; the lift rotors take `heavy_quad`'s
thrust-to-weight 2, lag, and yaw torque, the pusher `plane()`'s thrust-to-weight 1.2. It hovers
on core's copter configs with roll and pitch gains from the sim autotune, and flies plane on
`plane()`'s gains with the cruise thrust for its mass on the pusher. Transitions fly core's
defaults. Copter flight hands nose-down pitch past 3° to the pusher (`ForwardThrust`, gain 1.2,
as ArduPilot's `Q_FWD_THR_GAIN`), so the wing isn't flown at negative α.
`alia250_hover()` is the BETA Alia 250 as X-Plane 12 flies it in copter mode, 2,857 kg, sized from
its `.acf` and an `engine-sweep-xplane` run rather than from the real aircraft
([#351](https://github.com/wboayue/lapwing/issues/351)): thrust going with
command^(2/3) (X-Plane's electric throttle sets power), 0.17 s motor lag, the effective roll
and pitch inertias the sweep's moment pulses measured, and `quad_x` with yaw reversed at
thrust factor 0.8 and yaw ratio 1. Its roll and pitch gains come from the sim autotune on a
plan scaled to it, its yaw and heading from its yaw steps, and its lateral loop is slowed for
its slow tilt; `lapwing-sitl-xplane`'s `airframes::alia250()` flies these in X-Plane.

`alia250()` is the whole Alia 250, a `QuadPlaneAirframe`: `alia250_hover()`'s lift rotors and
gains, and a wing and pusher fitted to X-Plane's level flight, pulses, and full-power climb
([#392](https://github.com/wboayue/lapwing/issues/392); the fit table is in its rustdoc).
Its pusher takes the model's thrust law for a power-set prop: linear in command, 21 N lost per
m/s of airspeed. It trims as X-Plane flies within 1.1° of angle of attack, 0.11 of elevator,
and 0.07 of pusher (41–48 m/s); its roll damping comes from steady rolls under held aileron,
its yaw damping, weathercock, and sideslip force from rudder holds, and its roll into a turn
from the aileron X-Plane holds in a steady bank ([#458](https://github.com/wboayue/lapwing/issues/458)).
Its plane side is tuned on this model ([#392](https://github.com/wboayue/lapwing/issues/392)):
pitch rate I and P against the wing's strong pitch stability, rate feedforward from the model,
roll asking no more than its ailerons give, a 15° pitch-up limit below the stall, the
transition gate at 40 m/s where the wing holds level, and total energy control with the
model's full-thrust climb and least-thrust sink (1.8 and 3.5 m/s at 45 m/s).
`lapwing-sitl-xplane`'s `airframes::alia250()` flies the same plane side. Its dihedral
and the rudder's roll are still borrowed: the rudder holds' fits of them scatter.

`alia250_back_transition()` is `alia250()` with what X-Plane's shows slowing down steeply: lift
rotors that gain lift in moving air, change speed slowly at a low command, and pitch the nose up
flying forward, and a wing that pitches up past its stall
([finding](../../docs/findings/xplane-alia-back-transition.md)). Fly it to judge anything in the
back transition (**Limits**).

`tailsitter()` is ArduPilot SITL's tailsitter (`plane-tailsitter`: the default airplane with
1.5× its thrust) on two motors 25 cm either side of the centerline and
`TableMixer::tailsitter_2p()`, with two 10-inch props washing the elevons. The hover side flies
the eXplora's RealFlight gains; the plane side is `plane()`'s on the hover thrust curve,
without rudder feedforward (yaw is differential thrust). Its 30° hover tilt and plane pitch
limits sit below both handover angles, so the transition tests fly ramps past them
([#388](https://github.com/wboayue/lapwing/issues/388)). Transitions fly core's
defaults but for the airspeed gate, the wing's 10 m/s minimum.

`explora()` is `tailsitter()` sized from the RealFlight eXplora's `.RFX`: 0.63 kg, a 1.40 m
uncambered wing of 0.43 m², ±45° elevons, roll inertia at RealFlight's 60%, and props 0.325 m
out each side, with winglets in place of the airplane's tail. Its thrust is RealFlight's: it
hovers at setpoint 0.88 and flies level at 14 m/s on 0.86, and its props stop pushing at an
airspeed that falls with their rpm (`ThrustFalloff::PitchSpeed`), so its back ramps climb as
RealFlight's do ([#651](https://github.com/wboayue/lapwing/issues/651),
[`docs/findings/explora-thrust.md`](https://github.com/wboayue/lapwing/blob/main/docs/findings/explora-thrust.md)).
Its nose-down moment and roll effectiveness are calibrated to RealFlight flights (a 0.09
nose-up moment at 14 m/s; default-gain 30°/s roll doublets at 3.2×,
[#342](https://github.com/wboayue/lapwing/issues/342)). Its cruise is fitted to
RealFlight's plane autotune: its pitch a flying wing's (a 3% static margin, a lift slope of
3.0/rad, pitch damping near the Zagi's), its roll inertia and elevon effectiveness RealFlight's
roll and pitch damping and control, so each fitted term sits near RealFlight's
([#587](https://github.com/wboayue/lapwing/issues/587),
[#619](https://github.com/wboayue/lapwing/issues/619)). Its hover is calibrated to
RealFlight's autotune of it, flown with RealFlight's 6 ms exchange delay and 0.01 rad/s of gyro
noise: 28 ms of motor spin-up, 0.4 of the wake over the elevons pitching them and 0.14 rolling
them apart, and inertia 6–29× the scaled Aerosonde's put its rate fits, step tests, and designs
near RealFlight's ([#539](https://github.com/wboayue/lapwing/issues/539),
`tests/explora.rs`). Its hover and plane side fly `explora_vtol()`'s gains, RealFlight's autotunes,
and its yaw fade; on them
its 10 m loops meet RealFlight's bands
([#630](https://github.com/wboayue/lapwing/issues/630)). Its trim moment grows
slower than dynamic pressure either side of trim airspeed (`c_pitch_0_knee`), so its elevon
trim falls with airspeed as RealFlight's does (V^-0.82 against V^-0.74 between 14 and 18 m/s),
its pitch control and path turn fit RealFlight's at 18 m/s too
([#648](https://github.com/wboayue/lapwing/issues/648)), and its centered rate sticks,
losing speed below trim, drift as RealFlight's do
([#666](https://github.com/wboayue/lapwing/issues/666)).

## Limits

`alia250()` leaves out the nose-up swing X-Plane's Alia makes slowing down in the back transition
(40–49° of pitch, where the sim's reaches 15°), so passing on it says nothing about that swing.
`alia250_back_transition()` has it: 46° from 45 m/s and 45° from 50 m/s
([finding](../../docs/findings/xplane-alia-back-transition.md),
[#1152](https://github.com/wboayue/lapwing/issues/1152)). Its stall moment is sized to the swing
itself: the flights don't separate it from the rotors' share. On today's guidance it misses bands
`alia250()` meets, so no other test flies it yet:

- **Lands and returns** (`land_return`, 12 of 15 tests): begun in cruise they tilt it to 44–46°
  against 35°, and begun partway into the forward transition to 47°. Rising ground catches a
  return 8 m from its point instead of over 100 m.
- **Descents out of a transition:** it sinks at 6.1 m/s, and 6.8 m/s turning, against 5.25.
  X-Plane's sank at 5.65 m/s turning, before its TECS was retuned
  ([#547](https://github.com/wboayue/lapwing/issues/547)).
- **Back transition and fallback:** it climbs 7.3 m against 7.0, and a fallback at cruise speed
  hands over at 5.7 m/s against 5.2.
- **Tail first** it tilts to 39° against 32°.
- **A −5° pitch step** in plane flight rises in 0.888 s, just past PX4's 2.2τ (0.88 s).

The Alia leaves out X-Plane's nose-up pitch at level thrust (2.2 °/s², which X-Plane's rate
I trims), its tail's weathervaning in sideways flight, and its wing in hover; its drag is a
guess from its size. It also leaves out the lift X-Plane's Alia gains hovering in a wind: 0.04 of
its weight at 10 m/s, 0.17 at 15, and 0.26 at 25, which held a land up
([#1083](https://github.com/wboayue/lapwing/issues/1083)). `LiftRotors::disc_area_m2` at 11.4 m²
comes within 0.04 of those with the wing's lift at 0, and overshoots with it on; which of the two
X-Plane's lift comes from isn't known. The ground holds any quadplane level, so a gear that
lifts or tips in a wind doesn't show. Flown tail first at full tilt in still air it reaches 38 m/s
and flips, where X-Plane's reached 35 m/s, stayed within 35° of tilt, and lost 138 m
([#1087](https://github.com/wboayue/lapwing/issues/1087)). Banked at its 20° cap, X-Plane's Alia holds pitch 2° under the setpoint
for seconds where the sim's tracks it, so a turning descent sinks about 0.4 m/s faster in
X-Plane; the X-Plane Alia flies twice the sim's pitch rate I for it
([#547](https://github.com/wboayue/lapwing/issues/547)). In calm air, X-Plane's Alia moves
in pitch from its own plant, which the sim's model leaves out
([xplane-alia-calm-air-pitch-motion](../../docs/findings/xplane-alia-calm-air-pitch-motion.md)).

`quadcopter_x()`'s drag center is fitted on rolls up to 510°/s, falls up to 10 m/s, and
sideways speeds up to 8 m/s, on the roll axis alone (pitch, which the rolls barely excite, isn't
fitted and takes roll's values), with the torque linear in the air's speed across the body. Its
motor lag is the fit's least certain number (15 ms, 26 ms with the slow runs in), and its
RealFlight checks are the runs it was fitted to: none is held out. Handed over between 60° and 75° of tilt its recovery's height loss jumps
between 1 and 5–8 m, as RealFlight's does, but about 10° earlier
([finding](../../docs/findings/quadcopterx-fall-rights.md)). The other multirotors' drag acts
through their center of mass.

`quail_x4()`'s inertia, damping and drag aren't measured: they are `quadcopter_x()`'s scaled.
Its inertia (0.0283 kg·m² roll and pitch, 0.0566 yaw) is 1.6×, 1.5×, and 1.8× the Quail's
34-part sum (0.0175, 0.0187, 0.0315) and its yaw torque (0.032 m) 1.6× the 10-inch prop's
0.0196 m from the prop fit
([finding](../../docs/findings/quail-x4-parts-inertia.md),
[#994](https://github.com/wboayue/lapwing/issues/994)); a pendulum on the built Quail decides
which holds.
Rate P near its sim autotune's (2.55; 2.70 flown) wobbles in a RealFlight hover at 4–5 Hz,
where RealFlight flies P 1.08, which misses this model's step spec (rise 212 ms, final 0.91). It has
no transport delay, where RealFlight's fits read 6–7 ticks (20–24 ms and a tick of hold), so
`tests/quail_x4.rs` flies its design search with 16–24 ms added
([finding](../../docs/findings/least-squares-loses-long-lag.md)), on this inertia and the 34-part
one. With its props near idle braking a fast climb it keeps its attitude, where RealFlight's rolled past
90° ([#958](https://github.com/wboayue/lapwing/issues/958)). At a lateral leg's start, unshaped,
its least motor fell to 0.12–0.16, where RealFlight's reached 0 on the same gains
([#970](https://github.com/wboayue/lapwing/issues/970)): the sim's motors dip less than
RealFlight's for the same moments, so a motor band passing here doesn't show one kept off 0 there
(a prop that slows no faster than it coasts is left out,
[#1033](https://github.com/wboayue/lapwing/issues/1033)). Its hover doesn't drift against the
next leg as RealFlight's does (a few mm/s on every Quail X4 figure-eight), so its figure-eight
doesn't start a leg against a drift; the waypoint tests set one ([#970](https://github.com/wboayue/lapwing/issues/970)).

`explora()`'s differential thrust (its hover roll) is a 28 ms delay and a 4 ms lag, fitted to
RealFlight's 3 s identify windows, which read the fit's 10-tick delay ceiling. Excited to 8 s,
RealFlight's roll reads 4–5 ticks and a 107–114 ms lag (every window of #1053's three counted
autotunes), which predicts its flown roll steps better
([explora-roll-lag](../../docs/findings/explora-roll-lag.md)). On `explora()` the rate design
cancels a short lag and its roll steps rise whatever cap the design puts on a cancelled lag, and
RealFlight's roll gains, whose D is for the longer lag, step slower than in RealFlight (four of six
rate steps not risen). So the cap's test and the tuned roll rate's fly a copy with the lag
(`tests/explora.rs`'s `realflight_lagged`), not `explora()`
([#1057](https://github.com/wboayue/lapwing/issues/1057)).

`explora()`'s forward ramp rings its elevons apart later than RealFlight's. With the yaw fade
from 5 m/s it peaks at 0.032 in calm air, where one of RealFlight's three ramps rang to 0.129 at
16 Hz near 5.5 m/s; from 4 m/s neither rings (0.032, and 0.036–0.040). So a yaw gain or fade
start quiet here needs a RealFlight ramp
([#1064](https://github.com/wboayue/lapwing/issues/1064)).

The multirotors' yaw torque per thrust (0.016 m on a 5-inch prop, 0.126 per meter of
diameter) is about twice what UIUC's static prop tests give, 0.0618 at the median
([finding](../../docs/findings/prop-yaw-torque-per-diameter.md)), so their yaw rate P comes out
about half a real build's of the same size. `initial_gains` scales its prop fit to each copter's
yaw torque for its tests, so they test the design's tolerance of the fit's spread, not the fit
([#1003](https://github.com/wboayue/lapwing/issues/1003)).

Not modeled: prop wash on the barometer at liftoff. The liftoff guard ends for that arming if the
height reads more than 0.5 m below where the copter stood, so a dip that deep would leave the
liftoff unguarded; to check in the board's log on the first hover
([#411](https://github.com/wboayue/lapwing/issues/411)).

Out of scope: blade-element props, ground effect, battery sag, estimator and filter models
(the true state is exact and its gyro noisy; flights on an estimate get noisy sensors from
core's `estimation::synthetic`), terrain, visuals, real-time pacing, and multiple vehicles.
Without contact points, landing levels the body (or turns it onto its back, past 90°) instantly
rather than modeling a tip-over: a copter with a motor at 10% or 30% of its thrust sits level at
liftoff. RealFlight's QuadCopterX, touching at 10–21° in 6 and 9 m/s of wind, comes level over
0.1–0.6 s, and `FusionNav` follows it, within 3.1° of tilt and 6° of heading
([#1104](https://github.com/wboayue/lapwing/issues/1104)). Nor can a push of a copter's land
(`LandPushConfig`) tip or hop a light one leaning in the wind here. An estimate keeps the lean the sim's ground
took off in a tick, so after a touch in wind
`FusionNav` accelerates away from the receiver, rejects it, and withholds the position: without
the estimator failsafe a waypoint flight then drifts downwind, level by its estimate
([#1114](https://github.com/wboayue/lapwing/issues/1114)). On contact points
(`quail_x4_on_box()`) it can pivot and tip, but its corners only push, where
RealFlight's ground holds a corner down while the rest of the box lifts, against more than a
newton of thrust over the weight, in some liftoffs and not others from the same state: every
RealFlight upset of the Quail X4 turned about such a corner
([`quail-x4-corner-hold`](../../docs/findings/quail-x4-corner-hold.md),
[#985](https://github.com/wboayue/lapwing/issues/985)). That hold isn't modeled, only stressed
by a pinned corner (`quail_x4_liftoff`), and the sim's loop recovers where RealFlight's upset:
held as long as the longest upset hold in `main`'s 50 RealFlight liftoffs (0.36 s), its tilt as the corner clears is 2.5–7.2°, where
RealFlight's was 4.2–27.3°, so a liftoff passing here doesn't show one that holds in RealFlight. Neither does a prop that coasts
when its command drops, which RealFlight's seem to
([#1033](https://github.com/wboayue/lapwing/issues/1033)). Contact friction falls to zero below
10 mm/s of sliding, with no stick, so a body at rest on a slope creeps downhill at
`0.01 · tan(slope) / friction` m/s (0.17 mm/s at 0.5°), and an edge it pivots on slides a few
mm/s. The corners' spring and damper aren't fitted to RealFlight's ground. A vehicle on the ground
reads no contact vibration, where RealFlight's is dense
([realflight-ground-acceleration](../../docs/findings/realflight-ground-acceleration.md)): unit
rows of the complementary filter's alignment and of the descend touchdown detector feed it
jolts instead. Multirotor servos (tilt rotors) aren't modeled.

Core's synthetic barometer is white noise about the true altitude, with no drift, so a flight
on `FusionNav` holds its height on the barometer and the GNSS height's weight (its floor and
correlation time) goes untested ([#884](https://github.com/wboayue/lapwing/issues/884)).
Its synthetic GNSS receiver's velocity errs as an ARK SAM GPS held still does (0.06 m/s); the
error in flight is unmeasured ([#856](https://github.com/wboayue/lapwing/issues/856)). A landed
copter on `FusionNav` waits for its estimated climb rate to stay inside the touchdown detector's
band: at 0.06 m/s, 2 failsafe lands from 5 m in 100 seeds wait past 1.5 s (1.86 s at worst),
and from about 0.07 m/s the waits grow to seconds ([#937](https://github.com/wboayue/lapwing/issues/937)).

Airspeed is exact unless a test adds noise to it, as `tests/noisy_airspeed.rs` does; its levels
are two autopilots' simulators' and datasheets', with no pitot measured
([finding](../../docs/findings/airspeed-noise-entering-cruise.md)). The wind is steady or a single
gust, with no turbulence. In a throwaway probe, light turbulence stalled the Alia entering cruise, more
often with airspeed noise. `explora()`, `tailsitter()`, and `quadplane()` didn't stall in light or
moderate turbulence, dropping at most 13.6 m from a peak, though the two tailsitters sometimes
gave up the transition ([#1111](https://github.com/wboayue/lapwing/issues/1111)). That rests on
their 27° stall angle, `plane()`'s and not measured: `quadplane()` at 12°, and with the Titan
Cobra's drag and pusher at 10°, does stall in moderate. No flight backs the probe's turbulence.
X-Plane's Alia sinks entering cruise too, but in gusts 3 to 4 times as strong as light.
RealFlight's Titan Cobra, which has no model here, didn't stall entering cruise in 0.9–1.7 m/s
gusts, dropping at most 11.2 m from a peak ([#1105](https://github.com/wboayue/lapwing/issues/1105)).

Core's synthetic accelerometer is white noise, with no vibration, so an estimator setting that
trades tilt against vibration goes unjudged here: halving `FusionNav`'s accelerometer noise
sheds a tilt error 0.8–1.6 s sooner on the sim, where fusion-nav's replay of a real airframe
vibrating on the ground peaked its tilt 1.5° higher
([finding](../../docs/findings/fusion-nav-tilt-recovery.md)).

The motors take their geometry from the mixer's own rows (each row's roll and pitch factors
place its thrust, its yaw factor sets its reaction torque), so the sim flies a mixer table as
written and can't catch a sign or layout wrong for the real airframe; the presets' unit tests
check them against their diagrams ([#62](https://github.com/wboayue/lapwing/issues/62)).

The airplane leaves out flaps, accuracy at high α (past the stall it is only plausible),
prop torque and thrust falloff with airspeed, and takeoff: it starts in the air (`Start`),
and on the ground it rests rather than rolling.

The tailsitter leaves out the props' reaction torque under differential thrust (the mixer
doesn't compensate it either), the wash's lift and drag on the wing, each prop washing only
its own elevon, and ground effect. `tailsitter()` flies a flying wing's sideslip derivatives
(the Zagi's, Beard and McLain, App. E) on the airplane's other coefficients; `explora()`
keeps the airplane's side force and dihedral, which its plane side was fitted on. The
sideslip terms stay linear in β out to the 90° a hover in a wind along the span flies, not
checked against RealFlight there
([#387](https://github.com/wboayue/lapwing/issues/387)). `explora()`'s back ramp stalls
nose-high at `TRAN_VT_THR` 0.60 and 0.65 and flies 0.70 and 0.75, as the RealFlight eXplora's
does ([#399](https://github.com/wboayue/lapwing/issues/399)), on a wash pitch moment
fitted to RealFlight's hover trim and stalled ramps
([explora-wash-pitch](../../docs/findings/explora-wash-pitch.md)). Below trim airspeed its trim
moment grows as V^0.5, fitted to RealFlight's centered-sticks drift, where RealFlight's replayed
moment grows as V¹; below 7 m/s, as V² again, where RealFlight's keeps growing as V¹
([#666](https://github.com/wboayue/lapwing/issues/666)). Its
static thrust goes with the motor command squared, as RealFlight's nearly does (command^1.77,
[vtol-thrust-curves](../../docs/findings/vtol-thrust-curves.md)), but a full-thrust takeoff
climbs at about 6.5 m/s² here against RealFlight's 3.0, which takes in the motors' spin-up and
the climb's inflow ([explora-thrust](../../docs/findings/explora-thrust.md)); its level top speed
(18.96 m/s) meets RealFlight's fresh from takeoff (18.9 m/s), but doesn't fall as RealFlight's
does over a flight ([explora-top-speed](../../docs/findings/explora-top-speed.md)); and a hover leg at 3 m/s costs it
1% less thrust than still, where RealFlight's costs 3% more. Its hover descents hold
or swing the nose as RealFlight's do on the same pitch tune, fitted on the autotuned hover and
one soft pitch tune from 1.5 to 3 m/s of sink, not past it, and trim their elevons within 0.05
of RealFlight's; slow ones trim 0.03 less nose up than RealFlight's, where its climb trims 0.05
more ([#647](https://github.com/wboayue/lapwing/issues/647), [#966](https://github.com/wboayue/lapwing/issues/966)). `explora()`'s hover
calibration is fitted, not measured: its inertia scale is what matches RealFlight's hover
response in pitch and yaw and its cruise roll fit, and both sides fly on it
([#539](https://github.com/wboayue/lapwing/issues/539)). The wash's roll share is fitted
too: the washed strip covers a third of the elevons' span for roll and pitch alike, but
RealFlight's hover answers the elevons' roll at a third of their pitch's share. Its rolls
climb 2.9 m at 90°/s where RealFlight's climb 0.9 m
([#619](https://github.com/wboayue/lapwing/issues/619)). `explora()`'s belly drag
is fitted on RealFlight's diagonal descents at 1.5–2.5 m/s and its soft tune's descents, with
these residuals: the soft tune's swing at 3 m/s damps faster with its pitch rate P than
RealFlight's (3.55° and 1.71° at P 0.45 and 0.6, 34% and 45% under RealFlight's 5.40° and
3.12°);
the swing's onset holds on a narrow window of the sink loss, 3.2 (at 3.0 and 3.3 descent rows
fail); its diagonal descents at 2.5 m/s trim 0.04 more nose up than RealFlight's on the half
that doesn't flip with direction, and its diagonal at 3 m/s (unflown) departs belly first; and
its hover legs settle in 40 s, where RealFlight's took 27.6 s
([explora-belly-forces](../../docs/findings/explora-belly-forces.md),
[#966](https://github.com/wboayue/lapwing/issues/966)).

The quadplane leaves out the lift rotors' thrust change in axial and edgewise flow, their
wash over the wing and tail, interference between rotor and wing, and the pusher's wash over
the tail. The air from above in a climb meets the wing and tail broadside (α −90°), so its
pitch moment noses the quadplane up as it climbs out; core's default rate gains don't hold it.
Without forward thrust, copter flight at speed fights the wing: nose down it sinks, and tail
first at 10 m/s it flips ([#427](https://github.com/wboayue/lapwing/issues/427)).
Braking an uncapped copter leg nose-up at about 17 m/s, its wing takes the weight and the
altitude loop sheds rotor thrust, so on 4× core's altitude gains the Cobra-like fit stops
4.4–4.6 m past a 300 m leg's end at 1.2 m/s², where the RealFlight Cobra stops 2.8 m short
([#954](https://github.com/wboayue/lapwing/issues/954)).

How much a hovering quadplane's wing lifts in rising air is the wing model's at angles of attack
near 90°, checked by no flight, and the airspeed below which a land may disarm (half
`TRAN_ASPD_MIN`) rests on it ([#1068](https://github.com/wboayue/lapwing/issues/1068),
[#1083](https://github.com/wboayue/lapwing/issues/1083)). An airspeed sensor stuck at 0 still
lets a land disarm in the air ([#1081](https://github.com/wboayue/lapwing/issues/1081);
`tests/vtol_land.rs` ignores the test).

The ground is rigid under every quadplane, so how its landing gear answers a push of the ground check
isn't flown: sprung gear was modeled in a throwaway sweep only
([#1098](https://github.com/wboayue/lapwing/issues/1098)). Nor does rising air stop at the ground:
the sim's updraft blows on a landed vehicle as hard as on one in the air, so in 6–12 m/s of headwind
and an updraft it can stay armed or hop there, where air over real ground has no vertical speed.

The ground is flat, at the height the vehicle starts from, so nothing here flies below its
takeoff height or lands above it. `tests/common/valley.rs` stands in for ground that falls away
or rises: the height the vehicle reports is shifted as it flies, so over a valley it climbs over
the sim's ground while it holds a height below its takeoff's.
