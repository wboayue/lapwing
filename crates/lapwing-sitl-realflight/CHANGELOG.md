# Changelog

All notable changes to this project are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Added

- `quadplane-auto-realflight --estimator fusion-nav` (#1123): flies the Titan Cobra on the board
  estimator's estimate, arming once it is trusted, with an `EstimatorFailsafe` that lands it on a
  lost position; `--gnss-loss-at-s <s>` loses the GNSS fix from then on. Its recordings gain
  the estimation columns (`true_*`, `est_*`), also on the truth, still the default.
- `copter-auto-realflight --height-misread-m <m>` (#1104): the height comes to read that much too
  high from `--height-misread-at-s` (10 s) on, so the ground is higher than the flight knows.
  Its record ends in `true_up_m`, the height that reads right.
- `copter-auto-realflight --altitude-acceptance-m <m>` (#1104; default 0.8): how far off a waypoint's
  altitude the script counts it as reached.

### Changed

- **Breaking (behavior):** `titan_cobra`'s copter legs speed up and brake at 1 m/s² (core's
  quadplane defaults, `GUID_LAT_ACC` 1, `GUID_LAT_JERK` 2), from braking alone at 1.2
  (`GUID_LAT_BRK`) (#1152).
- **Breaking (behavior):** `copter-auto-realflight`, `copter-manual-realflight`,
  `copter-companion-realflight`, and `copter-autotune-realflight` (not its eXplora) refuse to arm a
  copter leaning more than 30° (core's `FS_ARM_LEAN`, #993).
- **Breaking (behavior):** `copter-auto-realflight`, `copter-manual-realflight`, `copter-companion-realflight`,
  and `copter-autotune-realflight` (not its eXplora) disarm a
  copter that tips over while lifting off, `crash check: disarmed` in the log (core's
  `FS_TKO_CHECK`, #985).
- **Breaking (behavior):** `airframes::titan_cobra()`'s maximum airspeed is 24 m/s, on the
  guidance and stabilizer sides (`PGUID_ASPD_MAX`, `PSTAB_ASPD_MAX`; was 18), which it holds level
  on 0.83 of its pusher (#1110). Legs asking for more than 18 m/s fly faster, its plane rate gains
  keep shrinking with airspeed up to 24, its coordinated turn rates and angle of attack are
  figured at the airspeed flown up to 24, and its plane autotune's 10° pitch steps hold 4 s, not
  2.35.
- **Breaking (behavior):** `airframes::explora_vtol()`'s maximum airspeed is 18 m/s, on the
  guidance and stabilizer sides (`PGUID_ASPD_MAX`, `PSTAB_ASPD_MAX`; was 25), under its measured
  18.9 m/s top speed: a faster leg flies 18 m/s and holds its height, where it sank 11 m and
  circled its waypoint (#1110). Above 18 m/s (a dive, a loop) its plane stabilizer works with
  18: the rate gains stop shrinking with airspeed, and the coordinated turn rates and the angle
  of attack are figured at 18. Its plane autotune holds pitch steps 2.35 s, not 4 s. An autotune
  trimmed at 18 m/s or more needs `PSTAB_ASPD_MAX` raised too.

### Fixed

- **Breaking (behavior):** `copter-companion-realflight` disarms a copter told to land on the ground,
  after 1 s there, and it and `copter-manual-realflight` one whose estimator failsafe lands it there
  (core's `EstimatorFailsafe::set_landed`, #1066).
- **Breaking (behavior):** `tailsitter-companion-realflight` doesn't take a descent its wing stops
  in the back transition for the ground (core's `set_wing_may_carry`, #1068).

## [0.6.0] - 2026-12-29

### Added

- `airframes::quail_x4` (#956): Quail X4, the maiden-hover quad, from its `.RFX`, liftoff
  thrust runs and hover, RealFlight's autotune's rate P and I with D picked on figure-eights
  (#959, #979) and the sim autotune's angle gains; `--airframe quail-x4` on `copter-auto-realflight`,
  `copter-manual-realflight`, `copter-companion-realflight` and `copter-autotune-realflight`.
  `airframes::CopterAirframe` names a quad's airframe type.
- `copter-auto-realflight --param NAME=VALUE` (#979, repeatable): sets a param before takeoff,
  recorded in the run's `.meta.json`, as `tailsitter-auto-realflight` and
  `quadplane-auto-realflight` do.
- Every RealFlight example on the link reports its airframe's values as the params' defaults
  (#229), which QGC offers to reset to.
- `copter-companion-realflight --gnss-fault <no-fix|stuck|jump>` (#812): the fault
  `--gnss-loss-at-s` starts, a receiver stuck on its last solution or jumped 50 m east as well
  as one that loses its fix (the default).
- `hil-realflight` example (#243): QuadCopterX flown by a board's `hil` firmware over USB, the
  companion relayed, the board restarted at start and disarmed at stop (`just fly-hil`). After
  the restart it sets `airframes::quadcopter_x`'s params on the board, each echo checked and a
  refused one a panic naming it, and records them in `.meta.json` (#306); `--gyro-noise-radps`
  sets the synthesized gyro's noise (#306). Each frame tells the board the time RealFlight flew
  since the last frame's state, late frames included (`hil::FrameClock`, #1009).
- `airframes::explora_tune_hold` (#759): the eXplora's plane tune hold, its thrust trim scaled
  to the square-root thrust curve, which `plane-autotune-realflight` flies.

### Changed

- **Breaking (behavior):** `copter-autotune-realflight --airframe titan-cobra` holds its roll
  and pitch angle steps, searched and step-tested, for 1 s instead of 1.5 s, before the Cobra
  rolls into its sideways drift (#781). Every run logs its angle steps' windows at startup.
- **Breaking (behavior):** `airframes::explora_vtol`'s hover roll and pitch gains are the medians
  of three RealFlight autotunes (#1053): roll rate P 0.950, I 0.190, D 0.041 (from 0.650, 0.130,
  0.002), pitch rate P 1.429, I 0.286 (from 1.422, 0.284), roll angle P 2.873 (from 2.355),
  `max_integral` 0.29 (from 0.28). 5° roll steps settle in 0.56 s instead of 1.1 s.
- **Breaking (behavior):** `airframes::explora_vtol`'s hover yaw rate gains are the medians of
  the same autotunes, P 1.887, I 0.566, `yaw_max_integral` 0.57 (from 1.019, 0.306, 0.31), and
  fade past 4 m/s of airspeed to half (core's `YawFade`), which keeps the elevons quiet through
  the forward ramp (#1064).
- **Breaking (behavior):** the companion examples land a vehicle whose link stays lost
  10 s into the failsafe's hold, and disarm it on touchdown (core's `FS_LAND_AFTER`, #1034).
- **Breaking (behavior):** the copter examples (`copter-manual-realflight`,
  `copter-auto-realflight`, `copter-companion-realflight`, `copter-autotune-realflight` but the
  eXplora) disarm a crashed copter after 2 s upside down, `crash check: disarmed` in the log
  (#986).
- **Breaking (behavior):** `airframes::explora_vtol` and `airframes::titan_cobra` fly core's
  square-root thrust curve (`thrust_curve_exponent` 0.5), not 2 (#759): their RealFlight props
  go as motor command^1.77 and ^1.83, near quadratic (`docs/findings/vtol-thrust-curves.md`),
  so 2 made thrust go as setpoint^3.5–3.7. Each thrust they flew (hover, floors, the sink guard,
  the tilt boost's ceiling, cruise, the transitions) moves to the setpoint that keeps its motor
  command, s⁴ (the eXplora's hover 0.87 → 0.573, the Cobra's 0.838 → 0.493), and the hover
  altitude gains to 4× core's, which keeps the hover's response. The tilt boost now asks for
  the thrust a tilt needs: the squared curve raised it to the fourth power.

### Fixed

- **Breaking (behavior):** `copter-companion-realflight` disarms a quad on the ground 5 s after a
  lost link's last message (core's `FS_GND_DISARM`, #1047). The tailsitter's stays armed there
  (#1069).
- `channel-sweep-realflight` runs on when RealFlight answers "Preexisting controller reference"
  (the Link still in control after a run that didn't hand RC back), as the flight examples do,
  instead of stopping (#956).

## [0.5.0] - 2026-12-15

### Changed

- **Breaking:** renamed from `stable-flight-sitl-realflight` to `lapwing-sitl-realflight`.
  The library is now `lapwing_sitl_realflight` (was `stable_flight_sitl_realflight`):
  update the dependency and its `use` paths.
  Earlier versions stay on crates.io as `stable-flight-sitl-realflight`.

## [0.4.0] - 2026-12-15

### Added

- `RealFlightVehicle::sim_time_s` and `RealFlightVehicle::sim_time` (#874): RealFlight's
  physics time of the last report, for the runner to follow (`None` while the state is stale
  or the aircraft frozen), and a `SimTime` handle reading it outside the flight loop.
- `copter-companion-realflight` answers the link's diagnostics requests (#804): a health report,
  no crash report, a reboot unsupported (`fc_diag` through the bridge). GNSS is a sensor it is
  built with: its synthesized receiver's row counts toward the verdict (#809).
  `--gnss-loss-at-s <s>` loses the fix that long after the start, for good: the row reads
  unhealthy, and fusion-nav's position untrusted (#809).
- `copter-auto-realflight --fly-on estimate` (#809) flies the script on `--estimator fusion-nav`'s
  estimate, its position from the synthesized GNSS, the truth recorded beside it; it arms once
  the estimate's tilt, heading, height, and position are trusted.
- `copter-auto-realflight --gyro-bias-step-degps <°/s>` (#729): a gyro bias about body z added
  to the estimator's readings from `--gyro-bias-step-at-s` (30 s) on, to see its heading drift,
  distrust, and recovery.
- The autotune examples (copter and plane) with `--record x.csv` also write the autotune's
  results as `x.autotune.jsonl` (#743): each fit, judged gain, and stage result, and every
  loop's tuned gains on completion.
- The examples that take `--record x.csv` also write the run summary as `x.summary.json`
  (#741): ticks, average rate, overruns, skipped ticks, and slow stretches.
- The examples that take `--record x.csv` write what produced the run as `x.meta.json` before
  the first tick (#742): build, example, arguments, airframe, and the params `--param` changed.
- `--estimator fusion-nav` (#92) on `copter-manual-realflight` and `copter-companion-realflight`
  flies on the board estimator; on `copter-auto-realflight`, `--estimator` picks the estimator
  recorded beside the truth. fusion-nav is told the synthesized barometer's noise in all three.
  The examples log `estimator ready` once the tilt is trusted.
- `copter-manual-realflight --estimator complementary` (#79) flies on the reference filter's
  estimate, from sensor readings synthesized from RealFlight's true state.
- `copter-manual-realflight` and `copter-auto-realflight` run that filter beside every flight, and
  `--record` adds both states (sitl's `EstimationColumns`) (#79).
- `copter-companion-realflight --estimator complementary` (#715) does the same from the link, and
  it runs and records the filter beside every flight too.
- `copter-companion-realflight --record <csv>` (#441): every tick's telemetry, sitl's
  `CopterColumns`.
- `copter-companion-realflight` autotunes from the link (#307): the copter design search
  started and stopped by `Uplink::Autotune` (the bridge's `MAV_CMD_DO_AUTOTUNE_ENABLE`, or
  `link_pilot --autotune`), flown from an `AutotuneHold`, its reports sent down the link.
- `copter-companion-realflight` logs `autotune waits` and `autotune goes on` as the host turns
  slow and recovers (#705), as the other autotune examples do.

### Changed

- **Breaking (behavior):** the RealFlight examples run under
  `RealTimeRunner::run_on_sim_clock` with `RealFlightVehicle::sim_time_s`, so each tick's `dt`
  covers RealFlight's physics time, which follows the wall's at any exchange rate: on a host
  ticking at 190 Hz, 32% more than the 4 ms period. A fusion-nav flight on such a host
  undercounted every turn and rejected its GNSS (#874). Recordings end each row in
  `sim_time_s`.
- **Breaking (behavior):** `airframes::quadcopter_x` flies a yaw trim of 0.43 (`yaw_trim`,
  #712), the yaw moment its hovers hold, so the first liftoff after arming doesn't swing the
  heading while the yaw I term builds it (6.6–7° on main).
- **Breaking (behavior):** `airframes::quadcopter_x` flies core's square-root thrust curve, which
  linearizes its quadratic props (#360), at `hover_thrust` 0.453 (the same 0.606 hover motor),
  with altitude gains P 6, I 0.8, D 8: 4× core's, the hover response the squared curve flew
  them at. The loop now answers alike at any throttle, where it answered harder above hover
  and softer below.
  `explora_vtol` and `titan_cobra` stay on the squared curve they were tuned on (#759).
- **Breaking (behavior):** on the ground, `RealFlightVehicle` reports the body rates the attitude
  turned through since the last tick, not RealFlight's, which are false there
  (`docs/findings/realflight-ground-rates.md`, #728).
- **Breaking (behavior):** `copter-manual-realflight` and `copter-companion-realflight` fly an
  `EstimatorFailsafe` (#728, #66): an arm before the state flown on is trusted is refused, and in
  the companion a waypoint to a position lands when there is none.
- **Breaking (behavior):** `copter-auto-realflight` arms once the estimator beside the truth
  trusts its tilt (#92), as a board's arming check would, so it starts at rest, not in the climb.
- **Breaking (behavior):** `airframes::titan_cobra` flies the plane design's medians over three
  RealFlight runs, with no hand correction (#768): roll rate P 0.482, I 5.01, FF 0.057 (was
  P 0.0138, I 0.2025, FF 0.48), roll time constant 0.257 s (was 0.396 s), and pitch rate FF
  0.2481 (was 0.1845). Its 8°/s roll rate steps end 1.01–1.02, where the hand-corrected set
  ended them 1.09; pitch rate steps overshoot 0.07 (0.03).
- **Breaking (behavior):** `airframes::explora_vtol` flies `hover_thrust` 0.87 (was 0.84,
  #662), between the thrust its hover needs near still (0.94) and belly first at its tilt cap
  (0.79), each within the altitude integral's reach: holds, descents, and climbs start with
  0.03 more thrust, which the integral had to add (`docs/findings/explora-thrust.md`).

### Fixed

- `RealFlightVehicle` and `vehicle_state` no longer take the acceleration from RealFlight's body
  force while the aircraft touches the ground (#79): at rest it gave a false downward acceleration
  of up to 7.6 m/s². `vehicle_state` reports none there; `RealFlightVehicle` reports the change in
  climb rate, there and on the first tick off the ground, so a landing's jolt or a bounce shows.

## [0.3.0] - 2026-11-12

### Added

- `flights/explora_descent_wind.csv` (#653): the eXplora's 60 → 20 m hover descent with a 20 s
  hold at 60 m, so the wind estimate turns a wingtip into the wind before the descent.
- `tailsitter-auto-realflight --record` adds `view_force_z_mps2` (#647): the specific
  force along the hover view's `z` (tail; thrust reads negative), the thrust delivered beside
  the thrust commanded.
- `plane-autotune-realflight --airframe titan-cobra` (#536): the Titan Cobra's cruise side,
  from `flights/cobra_plane_tune.csv`, a level leg at its 14 m/s trim airspeed.
- `flights/explora_rolls.csv` (#619): 90 and 180°/s rolls both ways on the eXplora's plane
  legs, for each roll's height loss.
- `flights/explora_loops.csv` (#630): 10 m loops and 10 s of centered rate sticks on the
  eXplora's plane legs, for each loop's radius and height loss and the pitch's drift.
- `plane-autotune-realflight` (#535): a VTOL's plane-side autotune, the eXplora's
  (`--airframe explora`) from `flights/explora_plane_tune.csv`: into plane flight at 100 m, a
  tune hold at the level leg's thrust, the plane design on roll and pitch, then home in plane
  and a hover back over the start to land there. `--stages none --step-test` measures the
  hand tune; `--rate-scale` starts from scaled rate gains.
- `copter-autotune-realflight --airframe explora` (#539): the eXplora tailsitter's hover side
  on its own mixer, guidance and stabilizer flown in `View::tailsitter`'s nose-up frame, where
  the autotune and the inverted check read its tilt and rates. `--param NAME=VALUE` sets a
  param before takeoff.

### Changed

- **Breaking:** `realflight-bridge` 3.0 requires a 3.x proxy on the RealFlight host; reinstall it
  with `cargo install realflight-bridge --features rt-tokio`. Simulator I/O failures now use
  `BridgeError::Simulator(std::io::Error)` on local and remote bridges.
- **Breaking (behavior):** `airframes::explora_vtol()` descends in hover at up to 2 m/s
  (`GUID_DESC_MAX`, from 1.5): on the autotuned hover the nose tracks as at 1.5 m/s in calm
  air, 5 km/h wind and after a back transition (#653).
- **Breaking (behavior):** `airframes::titan_cobra()`'s plane side flies RealFlight's plane
  autotune of it (#536): rate roll P 0.0138, I 0.2025, FF 0.48 (the design's 0.61 ran rate
  steps 27% fast); pitch P 0.29, I 5.01, FF 0.1845; time constants 0.396 s roll, 0.226 s
  pitch, from PX4's defaults. Pitch steps reach their target (the defaults reached half).
- **Breaking (behavior):** `airframes::titan_cobra` plane trim airspeed (`PSTAB_ASPD_TRIM`)
  14 m/s, the scripts' cruise, from `TRIM_ARSPD_CM`'s 12.4 (#536): the plane gains scale from
  there, and the plane autotune's hold flies there.
- **Breaking (behavior):** `airframes::explora_vtol()`'s plane side flies RealFlight's plane
  autotune of it (#535): rate roll P 0.0229, I 0.08, FF 0.1279; pitch P 0.29, I 0.63, FF
  0.006; time constants 0.226 s in place of 0.4. Rate steps rise in 59–90 ms in place of
  101–284 ms, and pitch rate overshoots 4% in place of 21%; 60°/s doublets peak at 1.03× (roll)
  and 0.99× (pitch) in place of 0.91× and 1.19×.
- **Breaking (behavior):** `airframes::quadcopter_x()`'s rate I terms take core's new limits,
  0.5 of moment (#374): roll and pitch held 0.2 under the old limit, yaw 1.73. The eXplora
  and Titan Cobra keep what theirs held, in the new unit.
- **Breaking (behavior):** `airframes::explora_vtol()` hovers on RealFlight's autotune of it
  (#539): rate P 0.6504/1.4217/1.0191 (roll, pitch, yaw in the hover view), angle P
  2.3554/9, and the default 40 Hz gyro low-pass in place of none. The hand tune's rate steps
  ended at 0.55–0.80 of their request; the autotuned roll and pitch steps end within 0.07 of it.

## [0.2.0] - 2026-10-30

### Added

- `RealFlightVehicle::state_is_stale`: the tick's exchange failed or the link is down, so
  `state` holds the last report while the aircraft flies on unseen. `copter-autotune-realflight`
  tells its autotune (`Autotune::set_state_stale`), lands only on a fresh state, stops with
  exit status 1 after 30 s stale, and cuts the link on cue with `--drop-link SECS@AT` (#309).
- `StartError`: why `RealFlightVehicle::try_new` couldn't start a flight, an invalid mapping or
  a failed aircraft reset (#523).
- `airframes::explora_maneuvers()` (#342): scripted maneuvers on the eXplora, rolls and loops
  at full thrust and doublets at its cruise thrust; `tailsitter-auto-realflight` flies it, and
  `flights/explora_acro.csv` flies doublets, a roll, and a loop on plane legs.
- `TrueWind` and `RealFlightVehicle::true_wind` (#473): the wind RealFlight reports, north and
  east, as a handle updated on each exchange, to log beside a wind estimate.
  `tailsitter-auto-realflight --record` adds it as `true_wind_north_mps` and
  `true_wind_east_mps`, with the hover view's specific force (`view_force_x_mps2`,
  `view_force_y_mps2`) to fit drag coefficients from.
- `tailsitter-auto-realflight --param NAME=VALUE` sets a param before takeoff, and
  `flights/explora_descent.csv` flies a 60 → 20 m hover descent over the eXplora's spawn
  point (#417).
- `flights/explora_heading_box.csv`: the eXplora holds over its spawn point facing 8
  headings 45° apart, 20 s each, at 40 m and 60 m (#470).
- `flights/explora_wind_cal.csv` and `flights/explora_wind_check.csv` (#473): eXplora hover
  holds to fit the wind estimate's drag coefficients and check them.
- `tailsitter-companion-realflight` example (#333): the eXplora flown from the native link
  under a hold failsafe, its regime requested over the link (QGC's transition button through
  the bridge).
- `copter-auto-realflight --record`: one CSV row per tick (`CopterColumns`).
- `airframes::titan_cobra()`: the ArduPilot SITL_Models Titan Cobra VTOL quadplane on
  `TableMixer::quadplane_vtail`, its channels mapped from a sweep (#433). Flown in
  RealFlight: hover (measured trim, autotuned roll rate), surfaces checked in flight, tail
  trimmed +0.2, transitions at ArduPilot's 11 m/s, forward thrust in copter flight; its
  pusher values are shares of the full pusher (cruise 0.47, ArduPilot's `TRIM_THROTTLE`;
  forward thrust gain 1.08; #448).
  `quadplane-auto-realflight` flies it from a waypoint script (`flights/cobra_hover.csv`,
  `cobra_transition_lap.csv`, `cobra_legs.csv`; `--end`, `--record` with
  `QuadPlaneColumns`, `--param NAME=VALUE`), and `copter-autotune-realflight --airframe
  titan-cobra` tunes its lift rotors.
- `surface-probe-realflight`: checks which way a quadplane's surfaces push, in copter flight
  at speed, from the lift rotors' push-back against a cruise-moment pulse per axis (#433).
- `ActuatorMapping::servo_trims`: each servo slot's neutral offset, ArduPilot's
  `SERVOn_TRIM`, checked by `validate` (#433). **Breaking:** a struct literal needs the
  field (or `..Default::default()`), `ActuatorMapping` is no longer `Eq` or `Hash`, and
  `MappingError` gains `InvalidTrim`.
- `flights/explora_transition_lap.csv`: the eXplora transition mission with one plane lap,
  for transition checks; its back transition starts where the two-lap mission's does.
- `copter-manual-realflight --record <csv>` (`just fly-manual`): one row per tick of body
  rates, attitude, moments, the attitude setpoint, and the stick yaw (#337).
- `flights/explora_transition.csv` and `tailsitter-auto-realflight` plane legs (#124): the
  script's regime column drives transitions; the example logs mode changes and takes
  `--record` like the manual one.
- `RealFlightConfiguration::from_airframe(&airframe, bridge)`: takes the channel mapping and
  body rotation from an `Airframe`; the flight examples use it (#271).
- `vehicle_state` fills `VehicleState::airspeed_mps` from RealFlight's airspeed (#181).
- **Body rotation** (#314): `RealFlightConfiguration::body_rotation` and
  `Airframe::body_rotation`, the vehicle's body frame expressed in RealFlight's, for models whose
  RealFlight frame isn't the vehicle's (the eXplora VTOL tailsitter reads level on its tail; its
  vehicle frame is the airplane's, +90° pitch). `vehicle_state` applies it to the attitude, body
  rates, and body specific force. `airframes::quadcopter_x()` uses identity.
- **`copter-autotune-realflight` example** (`just fly-autotune`): the core autotune (#149,
  #298, #518) on QuadCopterX. Climbs to the hover point, tunes roll and pitch rate, then roll
  and pitch angle, by design search (`StagePlan::copter_design_search`: each axis fitted and
  designed, then each loop's P searched by steps from its design, kept only if no worse), logs
  each fit and judgment and baseline vs verify, prints the tuned gains as an `airframes.rs`
  snippet, then lands and disarms. `--rate-p-scale` starts from bad rate gains; `--record` writes every tick to CSV for diagnosing a run.
  `--step-test` appends step tests of roll and pitch rate and angle, logging each step's
  response and a summary per loop (`--stages none --step-test` measures the hand tune). A step
  during which the runner skipped more than two ticks at once runs again.
- **`airframes::explora_vtol()`** (#121): the eXplora VTOL tailsitter's mixer
  (`TableMixer::tailsitter_2p`), channel mapping (left/right motors on channels 6/5,
  elevons on 1/2, the left reversed), +90° pitch body rotation, and copter gains in the
  tailsitter `View`'s axes (#122), hand-tuned in flight (#123; roll/pitch angle P 4, #327),
  with the measured hover thrust, a thrust floor and sink guard that keep the elevons in the
  propwash, and a tilt-boost ceiling that leaves differential-thrust headroom (#123).
- **`tailsitter-manual-realflight` example** (`just fly-tailsitter`, #121, #122): joystick
  hover of the eXplora, on the copter guidance and stabilizer in the core's tailsitter `View`;
  `--record` writes every tick to CSV (body rates and actuators, the attitude in the view, and
  guidance's setpoint, the climb rate, and the stick throttle, #123).
- **`tailsitter-auto-realflight` example** (`just fly-tailsitter-auto`, #123): the eXplora
  through a waypoint script in hover, wired as `copter-auto-realflight` with the tailsitter
  `View`; `--end hold|loop|land`. Its scripts: `flights/explora_figure_eight.csv` (small and
  slow, centered on the spawn point; the default) and `flights/explora_hover.csv` (5 m over
  it).
- **`ActuatorMapping::reversed_servos`** (#121): servo slots negated before they reach their
  channel, for a surface the model moves the other way from the mixer's convention.
- **`CHANNEL_COUNT`:** RealFlight's 12 channels, exported.
- **`capture`** (#120): raw RealFlight captures as CSV, every `SimulatorState` with the
  channels sent. `RecordingBridge` records under any pipeline (`capture-state-realflight` uses
  it); `read_capture` reads a capture back (columns by name; a cut-off last row is dropped).
- **`channel-sweep-realflight` example** (#120): drives a model's raw channels on the ground
  with no flight loop (neutral, each servo full both ways, each motor alone, a hop) and records
  a capture, for mapping a new model's channels and checking the frame contract on it.
  `--neutral` sets any channel's rest value; `--tail-s` keeps recording after the last step.

### Changed

- The Titan Cobra flies the RealFlight design search's hover gains: rate P 0.4847 / 0.3970
  (roll / pitch), D 0, I at 0.2 of P, `max_integral` 3; yaw rate 1.8091 / 0.5427; angle P
  7.1338 / 6.5084 (were rate 0.5867 / 0.5711 with D 0.0131 / 0.0123, yaw 0.3 / 0.3, angle P
  3 / 7.2219). Roll rate rises in 76 ms (113), yaw rate in 466 ms where it never rose in 1 s,
  roll angle in 161 ms with overshoot 0.05 where 3 of 6 steps never settled (#538).
- The QuadCopterX flies the RealFlight autotune's yaw rate gains, P 1.1532 and I 0.3460 (was
  P 0.6, I 0.6), which damp its heading loop: 30° heading turns overshoot 7% and settle within
  1° in 1.6 s, where they overshot 25% and rang for 4.2 s, and any kick swung the heading for
  seconds (#383, #558). 0.5 rad/s yaw steps overshoot 0.01 and rise in 0.50–0.89 s.
  `flights/heading_steps.csv` flies the turns.
- `copter-autotune-realflight` tunes yaw rate after the roll and pitch loops, and `--step-test`
  step-tests it. The QuadCopterX flies a 5 rad yaw integral limit (core's default), so the
  autotune's yaw I holds its 0.40 hover yaw trim; the eXplora and the Titan Cobra keep 1 rad
  (#296).
- The eXplora's hover loops fly without core's new gyro low-pass (`gyro_cutoff_hz: 0`): with
  little rate D they lose the margin to its lag on the sim tailsitter (#373, #550). The
  QuadCopterX and the Titan Cobra fly the 40 Hz default.
- **Breaking:** `RealFlightVehicle::try_new` returns `StartError` and fails when RealFlight
  doesn't reset the aircraft, handing control back to RC; `new` panics on it. A failed reset
  was a warning, and the flight started from wherever the last one left the aircraft, upside
  down after a crash (#523).
- `copter-autotune-realflight` exits with status 1, RC handed back, when the vehicle stays
  inverted for 3 s or the aircraft reset fails, so unattended runs don't wait on a crash (#523).
- `channel-sweep-realflight` exits with status 1, RC handed back, when the aircraft reset fails,
  instead of sweeping from wherever the last run left the aircraft (#523).
- `copter-autotune-realflight` flags a freeze (`Autotune::note_stall`) on a tick over 50 ms
  after the last, not on the runner's resyncs, which at about 223 Hz come every few seconds
  with no tick late by much (#524).
- The Titan Cobra's mixer runs its lift rotors at thrust factor 0.8, twice the default's moment
  range, with hover thrust rescaled so the hover holds the same motor command (#438). Its
  nose-heavy trim took 0.37 of the default's nose-up range; nose-up steps clipped 15× as often
  as nose-down. `copter-autotune-realflight --airframe titan-cobra` mixes at the same config.
  Its rate gains are halved to match, and its hover gains come from the autotune at 250 Hz:
  rate P 0.59 roll, 0.57 pitch, pitch angle P 7.2; every loop's steps rise and settle.
- `copter-autotune-realflight` waits out RealFlight's slow stretches (#438): under 225 Hz over
  0.5 s (`TickRate`), the running step stops and runs again once the rate is back over 240 Hz,
  and settling waits. Stalled steps are logged as stalled, and the host turning slow and back at `info`.
- The Titan Cobra's copter legs brake along a curve at 1.2 m/s² (`GUID_LAT_BRK`, #488):
  uncapped 300 m legs stop 3 m short to 0.1 m past their waypoints, where the linear position
  loop overshot 15–20 m.
- **Breaking:** the script examples (`copter-auto-realflight`, `tailsitter-auto-realflight`,
  `quadplane-auto-realflight`, `surface-probe-realflight`, `copter-autotune-realflight`,
  `capture-state-realflight`) fly scripts relative to where the vehicle starts (#494), and
  `flights/*.csv` start at 0,0 and height 0: the same route at any field. Touchdown logs
  report where, from the start.
- `airframes::explora_vtol()` and `airframes::titan_cobra()` fall back to a hover below 15 m
  in plane flight (`TRAN_FW_MIN_HGT`, #450), half the scripts' 30 m plane legs.
- `airframes::explora_vtol()` turns a wingtip into the wind while holding and landing
  (`GUID_WND_HDG_SPD` 1 m/s, #470): belly into RealFlight's 2 m/s wind it pinned its tilt cap
  and drifted.
- `airframes::explora_vtol()` damps its hover roll rate loop (`STAB_RATE_RLL_D` 0.03, #476):
  descending with the wind 20° behind a wingtip, it rolled ±12–16° on a 1.2 s cycle to
  touchdown; with D it holds within 4°.
- `airframes::quadcopter_x()` and `titan_cobra()` fly copter waypoint legs nose first and
  yield a heading the wind holds off (core's defaults, #452, #431); `explora_vtol()` holds
  its heading on hover legs and never yields it: facing a leg flies it belly first.
- `airframes::titan_cobra()` slows copter waypoint legs while its nose is off them (core's
  `OffNoseSpeed` default, #437): it flew the probe's legs back tail first at 16 m/s and
  flipped.
- `airframes::explora_vtol()` and `titan_cobra()` fly plane waypoints by total energy control
  (#454) on ArduPilot's defaults, with their plane airspeeds as its least and most.
- `airframes::explora_vtol()` turns to a waypoint's heading at 30°/s (`GUID_HDG_RATE`), the
  rate that turned it 90° in 3 mph wind without losing the hold (#417, #470).
- `airframes::explora_vtol()` shapes its hover legs at 1 m/s² (`GUID_LAT_ACC`): after the
  back transition, a leg along the span peaked at 11° of roll instead of 35° (#418).
- `airframes::explora_vtol()` estimates the hover wind (#473): drag linear in the air's
  speed, 4.76/s across the belly and 0.24/s along the span, fitted to RealFlight's wind; it
  reads it within 4° and 22% at 1.7–2.3 m/s.
- `airframes::explora_vtol()`'s plane rate loop (#342): feedforward 0.1 roll and 0.05 pitch
  (PX4's 0.5 overshot 30°/s doublets 3.2× and 3.4×), pitch I 0.8, and pitch trim 0.09 (its
  level nose-up moment).
- `airframes::explora_vtol()`: waypoint descents are held to 1.5 m/s (`max_descent_mps`, was
  the 3 m/s default). At 3 m/s the nose swung ±20° in hover descents (#414).
- `airframes::explora_vtol()` flies the back transition at thrust 0.75, down from hover
  (0.84), with core's default sink guard: it climbs about 9 m after the back request, not 18 m
  (#343).
- `airframes::explora_vtol()` returns `TailsitterGuidanceConfig`/`TailsitterStabilizerConfig`
  (hover as before, with the view pitch cap raised to 85° for the forward ramp and sticks
  kept at 30°; plane and transition starting values), and the tailsitter examples fly
  `TailsitterGuidance`/`TailsitterStabilizer`; the manual example takes the regime from the
  sticks, logs mode changes, and records mode, airspeed, and plane setpoints (#124).
- **realflight-bridge 2.2** (#270): a request RealFlight doesn't answer in time on the proxy
  (`BridgeError::Simulator`) is retried on the same bridge instead of forcing a reconnect, and
  the startup aircraft reset is retried up to three times. A reconnect whose `disable_rc` times
  out that way fails and backs off. The proxy's defaults now fit RealFlight: run it without
  `--request-timeout-ms`.
- **Breaking:** `RealFlightConfiguration` and `Airframe` have a new `body_rotation` field, and
  `vehicle_state` takes the body rotation as a second argument (#314). Pass
  `UnitQuaternion::identity()`, or the airframe's `body_rotation`, for the previous behavior.
- **Breaking:** `ActuatorMapping` has a new `reversed_servos` field (#121); struct literals
  add `..Default::default()` (all `false`, the previous behavior).
- **Breaking:** `airframes::quadcopter_x()`'s mixer is `TableMixer<4>` (`TableMixer::quad_x`),
  following the core's removal of `QuadCopterMixer` (#245).
- **`vehicle_state`'s Euler fields come from the quaternion** (#120), not RealFlight's own Euler
  angles, so `roll_rad`, `pitch_rad`, and `heading_rad` always agree with `attitude`. They match
  RealFlight's away from ±90° pitch; near it both are degenerate (a tailsitter's hover).

### Fixed

- `flights/figure_eight.csv` and `flights/explora_figure_eight.csv` start and end over their
  airframe's spawn point, so `--end land` touches down where the flight took off (#345).

## [0.1.0] - 2026-10-10

First release.

### Added

- **`RealFlightVehicle`:** a core `Vehicle` over RealFlight's FlightAxis link (via the
  re-exported `realflight_bridge`).
  - Converts RealFlight state to the core frame contract; `vehicle_state` exposes the
    conversion as a pure function.
  - Maps the mixer's motor and servo slots to RF channels with `ActuatorMapping`, rescaling
    servos to RealFlight's 0–1 range; `validate` and `try_new` reject a missing or shared
    channel (`MappingError`), so a bad mapping fails at construction, not in the tick.
  - Survives a lost connection: `with_reconnect` rebuilds the bridge with backoff and disables
    RC on it again; failed exchanges are logged at most once a second, and exchanges over
    20 ms (`SLOW_EXCHANGE`) at `debug`.
  - A stalled proxy or simulator can't hang the tick: built on `realflight-bridge` 2.1, whose
    calls time out as a connection error. On one, the vehicle closes the connection at once,
    so the proxy (one client at a time) accepts the reconnect. `REMOTE_IO_TIMEOUT` (250 ms),
    the examples' I/O timeout, pairs with a proxy run with `--request-timeout-ms 150`.
  - Covers every core conformance scenario.
- **Airframes:** `airframes::quadcopter_x()`, the flight-checked QuadCopterX tune (guidance and
  stabilizer configs, mixer, channel mapping).
- **Examples:**
  - The flight and capture examples serve params and telemetry over the native link (UDP) for
    `stable-flight-bridge`.
  - The flight examples reconnect to RealFlight after a lost connection (capture does not).
  - `copter-manual-realflight`: joystick (Extreme 3D, or Spektrum with `--commander spektrum`).
  - `copter-auto-realflight`: scripted waypoints; `--end hold` (default), `loop`, or `land` (lands on the last waypoint and disarms).
  - `capture-state-realflight`: records raw simulator state and channels to CSV.
  - `copter-companion-realflight`: flown from the link (`FailsafeCommander<LinkCommander,
    HoldCommander>`), holding position when the link goes quiet, or finishing a land.
  - `exchange-latency-realflight`: times the RealFlight round trip alone, through the proxy or
    directly (`--local`).

[unreleased]: https://github.com/wboayue/lapwing/compare/lapwing-sitl-realflight-v0.6.0...HEAD
[0.6.0]: https://github.com/wboayue/lapwing/releases/tag/lapwing-sitl-realflight-v0.6.0
[0.5.0]: https://github.com/wboayue/lapwing/releases/tag/lapwing-sitl-realflight-v0.5.0
[0.4.0]: https://github.com/wboayue/lapwing/releases/tag/stable-flight-sitl-realflight-v0.4.0
[0.3.0]: https://github.com/wboayue/lapwing/releases/tag/stable-flight-sitl-realflight-v0.3.0
[0.2.0]: https://github.com/wboayue/lapwing/releases/tag/stable-flight-sitl-realflight-v0.2.0
[0.1.0]: https://github.com/wboayue/lapwing/releases/tag/stable-flight-sitl-realflight-v0.1.0
