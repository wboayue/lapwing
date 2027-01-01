# Tailsitter tuning guide

Tunes a two-motor, two-elevon tailsitter flown with `TailsitterGuidance` and
`TailsitterStabilizer`:
- **Hover:** the copter controllers, run in the tailsitter `View`.
- **Wing-borne flight:** the plane controllers.
- **Between them:** a `Transition`.

The worked example is the RealFlight eXplora VTOL. Its values are quoted below, but
[`airframes::explora_vtol()`](../../crates/lapwing-sitl-realflight/src/airframes.rs) is
the authority, with the flight behind each value cited beside it.

## What makes a tailsitter different

The elevons are the only pitch control in hover, and they work only in the prop wash. At low
airspeed their authority comes from thrust: in #343 the eXplora lost pitch authority at 3–4 m/s
with thrust 0.6. Most tailsitter-specific knobs exist because of this:

- **Low thrust:** too little thrust in hover or on the back transition, and the elevons can't
  hold the nose.
- **Sinking:** a sink of a few m/s turns the airflow against the prop wash and drops the nose,
  whatever the thrust, so descents are slower than a copter's.
- **Roll in hover:** this is differential thrust, which is weak and needs motor headroom.

When a knob trades climbing against sinking, choose climbing: a climb costs height; a sink can
end in the ground.

## Before you tune

1. **Frame and mapping.** Sweep the channels (`channel-sweep-realflight`), capture a flight,
   and check it against the frame contract: `cargo run --bin check_frames -- capture.csv
   --pitch-deg 90`. Mixer: `TableMixer::tailsitter_2p()`. Body rotation: +90° pitch for a
   model that reads level on its tail. Use the `lapwing-sitl-realflight` README for the
   setup.
2. **Live tuning.** Run `just bridge`, then `just fly-tailsitter` (joystick) or
   `just fly-tailsitter-auto <script>` (scripted), then QGC.
   - **Params:** change them in QGC's parameter editor; they apply on the next tick. When a
     value works, copy it into the airframe, citing the flight.
   - **Restarts:** the examples start from the airframe's values on each run.
3. **Recording.** Add `--record <csv>` to either example. These columns matter most; the
   [`TailsitterColumns`](../../crates/lapwing-sitl/src/recorder.rs) rustdoc has the full
   list:

   | Column | Meaning |
   |---|---|
   | `mode` | 0 copter, 1 plane, 2 to plane, 3 to copter |
   | `altitude`, `climb_mps`, `airspeed_mps` | m, m/s up, m/s |
   | `north_m`, `east_m`, `vel_north_mps`, `vel_east_mps` | horizontal position (m from the simulator's origin, not the arming point) and ground velocity (m/s): drift, wind, waypoint arrival |
   | `view_roll`, `view_pitch`, `view_heading` | hover attitude, rad (0 nose up) |
   | `pitch`, `roll` | airplane attitude, rad |
   | `sp_thrust`, `stick_throttle` | commanded linear thrust, the pilot's throttle |
   | `motor_left`, `motor_right`, `elevon_left`, `elevon_right` | actuator outputs; an elevon near ±1 has no authority left |
   | `moment_x`, `_y`, `_z` | stabilizer moments, [-1, 1] |

   Rates, moments, and the motors and elevons are in the airplane body frame, so the hover
   axes are swapped (signs aside):

   | Hover axis | Attitude | Rate | Moment | Actuator |
   |---|---|---|---|---|
   | roll (sideways tilt) | `view_roll` | `yaw_rate` | `moment_z` | differential thrust |
   | pitch (fore-aft tilt) | `view_pitch` | `pitch_rate` | `moment_y` | elevons together |
   | yaw (turn about the vertical) | `view_heading` | `roll_rate` | `moment_x` | elevons apart |

   In plane flight the columns read as named: `roll`, `pitch`, `heading` with `roll_rate`,
   `pitch_rate`, `yaw_rate`.

4. **Repeatable missions.** For transitions, `flights/explora_transition_lap.csv` flies the
   same climb, plane lap, and back transition every run, so heights compare across settings
   (`just fly-tailsitter-auto flights/explora_transition_lap.csv --end land --record <csv>`).
   Its back transition starts where the two-lap `flights/explora_transition.csv` starts its
   own, so runs of either compare.

## Order

Each step assumes the ones before it:

1. Hover thrust
2. Hover rate loops
3. Hover attitude
4. Hover thrust limits
5. Hover descent rate
6. Plane cruise and airspeeds
7. Forward transition
8. Back transition
9. Plane rate loop (acro) and maneuvers

Params in degrees are marked (deg); thrusts are linear (before the thrust curve), in [0, 1].
The eXplora's thrusts were tuned on a squared thrust curve (`STAB_THR_EXPO` 2) and it now flies
the square root, which linearizes its props
([findings](../findings/vtol-thrust-curves.md), [#759](https://github.com/wboayue/lapwing/issues/759)):
a setpoint *s* on the squared curve is *s*⁴ on the square root, at the same motor command. The
tables below give the values it flies; the flight tables quote the squared curve's, as flown.

## 1. Hover thrust

| Param | Field | eXplora |
|---|---|---|
| `GUID_ALT_HOVER` | `hover.altitude.hover_thrust` | 0.573 (0.87 squared) |
| `STAB_THR_EXPO` | `hover.thrust_curve_exponent` | 0.5 (default) |
| `GUID_ALT_P`, `_I`, `_D` | `hover.altitude.gains` | 6, 0.8, 8 (4× core's) |

- **What it does:** the altitude loop feeds it forward, so the integral only trims what's left.
- **Measure it:** hold a level hover and read the mean motor command. Through the thrust curve
  and the mixer's thrust factor *k*, hover thrust = (mean motor / *k*)^(1/expo).
  - **Before the tilt boost:** the loop asks for hover thrust / (cos roll · cos pitch) when
    tilted, so on a leaning hover read `sp_thrust` · cos(`view_roll`) · cos(`view_pitch`).
  - **A tailsitter's need varies with the hover.** The eXplora's loop thrust, on the squared
    curve, is 0.94 sinking slowly near still, 0.91 on a level 3 m/s leg along the span, and
    0.79 belly first at its 27° tilt cap, where the wing's face lifts it
    ([findings](../findings/explora-thrust.md)); 0.78, 0.67, and 0.38 on the square root.
    0.573 leaves each within the integral's reach (`GUID_ALT_I` × `GUID_ALT_IMAX`, ±4 m/s² on
    its gains): +3.6 m/s² near still, −3.3 belly first. On RealFlight (#662, squared curve)
    the span leg's integral settled at +0.02 at 0.88 and the belly-first leg's at −0.095, past
    the reach; at 0.84, +0.07 and −0.05, with near still past it.
- **The exponent** linearizes the motors: 1/*n* for thrust that goes as command^*n*, 0.5 for
  props, so the altitude loop answers as hard at any throttle. The eXplora's props go as
  command^1.77 ([findings](../findings/vtol-thrust-curves.md)); 0.5 leaves thrust going as the
  setpoint^0.89.
- **The altitude gains** set how hard the loop answers. Moving a hover tuned on the squared
  curve to the square root, multiply them by 4: on quadratic props the squared curve made
  thrust go as setpoint⁴, so the loop answered 4× harder at hover than its gains. The tilt
  boost (hover thrust / cos tilt) does change: on the squared curve it went as boost⁴, and a
  tilted hover got far more thrust than it needed.
- **Symptom when wrong:** waypoint holds settle off target at first, then creep onto it as the
  integral winds.
- **The integral's band** (`GUID_ALT_IBAND`, `hover.altitude.integration_band_m`, 1 m): the
  integral runs only this close to the target. Fix `GUID_ALT_HOVER` first; widen the band only
  if a hold settles more than 1 m off, since a wider band winds up over a long climb and
  overshoots.

## 2. Hover rate loops

The axes are the hover view's:
- **Roll:** tilting sideways; differential thrust.
- **Pitch:** tilting fore and aft; the elevons.
- **Yaw:** turning about the vertical; also the elevons.

| Param | Field | eXplora |
|---|---|---|
| `STAB_RATE_RLL_P`, `_I`, `_D` | `hover.body_rate.roll_gains` | 0.9496, 0.1899, 0.0405 |
| `STAB_RATE_PIT_P`, `_I`, `_D` | `hover.body_rate.pitch_gains` | 1.4294, 0.2859, 0 |
| `STAB_RATE_YAW_P`, `_I`, `_D` | `hover.body_rate.yaw_gains` | 1.8871, 0.5661, 0 |
| `STAB_FADE_ASPD`, `STAB_FADE_MIN` | `yaw_fade.start_mps`, `yaw_fade.floor` | 4 m/s, 0.5 (default 1: no fade) |
| `STAB_RATE_IMAX`, `STAB_RATE_IMAX_Z` | `hover.body_rate.max_integral`, `yaw_max_integral` | 0.29, 0.57 |
| `STAB_GYRO_FLT` | `hover.gyro_cutoff_hz` | 40 Hz (default) |
| `STAB_NTCH_HZ`, `_BW`, `_ATT` | `hover.gyro_notch` | off (default) |

- **Method: the autotune.** It flies the hover side alone, nose up in the tailsitter `View`,
  and tunes the rate loops, then the angle loops (step 3):
  `just fly-autotune --airframe explora --step-test --record <csv>`. Fly it in calm air, from
  a script's hover point (`flights/explora_hover.csv`). It prints the gains to copy into the
  airframe; `--stages none --step-test` measures the gains already there. Tune it first on a
  sim model sized from the airframe (lapwing-sim `airframes::explora`, `tests/explora.rs`),
  then confirm in the simulator.
- **The fits:** the identify step fits each axis's delay and acceleration per unit moment.
  On the eXplora:
  - **Roll** (differential thrust; the mixer gives 0.25 per unit moment): the props spinning
    up. Excited to 8 s, 16–20 ms of delay and a 107–114 ms lag, then 14–15 rad/s² (#1053;
    [finding](../findings/explora-roll-lag.md)). The design cancels 60 ms of that lag
    (`LoopShapingConfig::max_cancelled_lag_s`): cancelled whole, its D 0.135 left the rate
    steps at 0.78 of their target. The design's P (0.67–0.69) also ends them near 0.8, and the
    step search raises it 1.3–1.4 times. Weak and slow, so its rate steps rise in about 150 ms,
    ending within 0.03 of their target.
  - **Pitch** (the elevons): 8–16 ms, then 17–23 rad/s². Its steps rise in about 65 ms with 3%
    overshoot. Its tuned P spreads more than roll's (1.32–1.47 over three runs).
  - **Yaw** (the elevons apart): the autotuned gains end its steps at 0.88 of the request
    within the step's window, against 0.80 at P 1.02 (#1053).
- **The yaw fade:** the autotune tunes yaw in still air, and the elevons bite harder as the
  forward ramp gains airspeed: unfaded, P 1.655 rang them to 0.95 of their travel by the
  handover, and at 1.2 the ringing was still growing there
  ([#1064](https://github.com/wboayue/lapwing/issues/1064)). Past `STAB_FADE_ASPD` the yaw rate
  gains fall with the square of the airspeed, down to the share `STAB_FADE_MIN`.
  - **Start** (`STAB_FADE_ASPD`): just above the airspeed calm hover legs reach
    (3.8 m/s on the eXplora). Three RealFlight ramps each on the tuned gains peaked at 0.040,
    0.038, and 0.036 from 4 m/s, and at 0.035, 0.059, and 0.129 from 5 m/s, ringing at 16 Hz
    near 5.5 m/s. The sim doesn't show that ringing, so judge the start in flight. A descent in
    a 2.3 m/s wind reaches 4.45 m/s, where yaw flies 0.81 of its gains.
  - **Floor** (`STAB_FADE_MIN`): tuned P times it at or under a P that flies the ramp quiet
    unfaded (0.94 against 1.02). Without an airspeed the hover flies the floor too: on the sim
    its yaw steps then end at 0.83 of the request, against 0.92.
  - **Check:** fly `flights/explora_transition_lap.csv` and read `elevon_left` −
    `elevon_right` in the ToPlane ticks (`mode` 2): half of it stays under 0.106, twice the
    worst of the ramps flown on P 1.02, and doesn't grow past 0.053, that worst, over the last
    0.3 s. Growth below that is noise.
- **Runs:** commit the median of three that end in `complete`, each with no slow stretch in a
  fit's window. Fly extra: three of the eXplora's ten counted, most of the rest lost to the host
  slowing in a fit's window (#1053).
- **The hand tune it replaced** (P 0.4, 0.3, 0.1) never reached its rate steps: they ended at
  0.55 (roll), 0.80 (pitch), and 0.24–0.36 (yaw) of their request (#539).
- **Roll in a wind descent:** descending with the wind behind a wingtip leaves a slow roll loop
  barely damped. On the hand tune at D 0, roll swung ±12–16° on a 1.2 s cycle to touchdown,
  which D 0.03 fixed (#476). On the autotuned gains, a 40 m descent at 2 m/s in 5 km/h of
  wind, a wingtip into it, held within 0.6° of its lean, with no cycle (#1053).
- **Pitch while sinking:** the airflow pushes the nose over. The eXplora's integral holds 0.29
  of moment (`STAB_RATE_IMAX`) and P the rest; descents at 2 m/s hold the nose (#1053).
- **Gyro low-pass:** the autotune designs D around the filter's lag (about 5.6 ms at 40 Hz),
  so tune with the filter you'll fly. A hand tune at D 0 can ring through the lag: on the
  sim tailsitter, the elevons' pitch rang to 13.8° of tilt in a hover requested
  mid-transition until pitch rate D 0.01 damped it (#550).

## 3. Hover attitude

| Param | Field | eXplora |
|---|---|---|
| `STAB_ATT_RLL_P`, `STAB_ATT_PIT_P` | `hover.attitude.*_gains.p` | 2.8726, 9 |
| `STAB_ATT_AMAX_X`, `_Y` (deg) | `hover.attitude.max_angles_rad` | 30°, 30° |
| `STAB_ATT_RMAX_X`, `_Y` (deg) | `hover.attitude.max_rate_radps` | 2 rad/s (115°/s) |
| `STAB_ATT_RRATE`, `STAB_ATT_RERR` (deg) | `hover.attitude.righting_rate_radps`, `.righting_error_rad` | 220°/s past 60° of error and tilt (default) |
| `GUID_STICK_X`, `_Y` (deg) | `hover.max_stick_angles_rad` | 30°, 30° |
| `GUID_TILT_RAMP` | `hover.tilt_ramp_share` | 0 (core default 1) |

- **P:** the autotune's, after the rate loops. 5° steps rise in about 410 ms in roll and
  170 ms in pitch, at most 4% over, and settle in 0.56 s and 0.22 s (#1053). Roll is slow because
  its rate loop is.
- **Angle cap:** keep it modest. The transition ramps fly past it, so it doesn't limit
  transitions.
- **Tilt ramp:** off on the eXplora, so its hover tilt steps at each lateral loop run. Ramped
  over the run's period, the lag lifted the sim's soft pitch tune's held 1.5 m/s descent swing
  from 0.83° to 1.04°, past RealFlight's held 0.04–0.9°
  ([#970](https://github.com/wboayue/lapwing/issues/970)).
- **Righting rate:** past 60° of both view tilt error and view tilt, the angle loop turns
  at up to 220°/s, to right a hover knocked over. A stick reversal between the 30° caps tilts
  well short of 60°. `STAB_ATT_RERR` must be at least the tilt the angle caps combine to, so
  raising the caps past 45° raises it first.

## 4. Hover thrust limits

| Param | Field | eXplora |
|---|---|---|
| `GUID_THR_MIN` | `hover.thrust.min_thrust` | 0.179 (0.65 squared) |
| `GUID_SINK_LIM` | `hover.thrust.sink_limit_mps` | 1.0 m/s |
| `GUID_SINK_GAIN` | `hover.thrust.sink_gain` | 0.318 per m/s (0.15 squared) |
| `GUID_BOOST_MAX` | `hover.thrust.max_boost_thrust` | 0.656 (0.9 squared) |

- **Floor:** keeps prop wash over the elevons. 0.179 gives about a third of hover thrust,
  since thrust is linear in the setpoint; a throttle at idle still passes through. Keep it below
  `GUID_ALT_HOVER`, or waypoint flight can't descend and a landing never touches down.
  While it holds thrust up, a waypoint or land descent doesn't speed up, so a floor near
  hover slows the descent instead of sinking past `GUID_DESC_MAX` (#814).
- **Sink guard:** adds thrust to piloted flight past the sink limit:
  0.179 + 0.318 × 2 = 0.815 at 3 m/s (0.95 on the squared curve). Waypoint flight limits its own descent
  ([step 5](#5-hover-descent-rate)), with its altitude target at most 1 m below the vehicle
  (`GUID_ALT_LEASH`), so a hover handed over still climbing doesn't sink past it.
- **Boost ceiling:** caps the tilt boost, so the motors keep headroom for differential thrust.
  At full boost the motor pair saturates, and a roll can only be pushed one way.
- **Symptoms:**
  - The nose drops in a piloted descent: raise the floor or tighten the sink guard. In a
    waypoint descent, lower the descent rate first (step 5).
  - A roll in a tilted hover won't stop: lower the boost ceiling.

## 5. Hover descent rate

| Param | Field | eXplora |
|---|---|---|
| `GUID_DESC_MAX` | `hover.max_descent_mps` | 2 m/s (core default 3 m/s) |
| `GUID_DESC_ACC` | `hover.descent_accel_mps2` | 1.0 m/s² (core default) |
| `GUID_CLIMB_MAX` | `hover.max_climb_mps` | 3 m/s (core default) |

The fastest descent waypoint flight asks for, including the climb-down after a back
transition. Sinking tail first, the air meets the prop wash head on, so the elevons lose
authority as the descent speeds up. The pitch loop then lags, and the nose swings even with
thrust near hover and the elevons short of full deflection. A sink guard can't help: thrust is
already there. How fast that starts is the pitch tune's: the eXplora's hand tune swung from
2.5 m/s, its autotuned hover holds 3 m/s in calm air
([finding](../findings/explora-descent-swing.md)), so re-check this limit after a hover retune.
Landing has its own, slower descent (`GUID_LAND_SPD`, 0.7 m/s). A hover climb is capped at
`GUID_CLIMB_MAX` the same way, which the descent swing doesn't limit.

`GUID_DESC_ACC` is how hard a descent or a climb speeds up and brakes onto its waypoint: the
target's rate rises by at most this much per second from hover, and slows so this deceleration
stops it there (ArduPilot's `WP_ACC_Z`, 1 m/s²). A faster start cuts thrust harder: stepping
straight to 1.5 m/s took the eXplora's thrust to its floor in 0.25 s and dropped the nose 10° (#417).
A land speeds up to `GUID_LAND_SPD` the same way: stepping to it cut thrust 0.89 → 0.76 in one
tick (#476).
Lower it if the start drops the nose or the arrival sinks past the waypoint; raise it to reach
the waypoint sooner.

A descent that starts while the vehicle still climbs, as the hover after a back transition
does, first sheds the climb at `GUID_CLIMB_DEC` (step 8).

Start at 1.5 m/s, the default descent rate of ArduPilot (`WP_SPD_DN`) and PX4
(`MPC_Z_V_AUTO_DN`). The copter default of 3 m/s is too fast for a tailsitter until a flight
shows otherwise.

**Method.** Fly hover-only scripts that descend 40 m or more over one point, with
`--record`; `--param GUID_DESC_MAX=2` sets each run's rate. Three routes, three runs each:

- calm: `flights/explora_descent.csv`, 60 m to 20 m over the spawn point;
- in wind: `flights/explora_descent_wind.csv`, the same with a 20 s hold at 60 m, so the wind
  estimate turns a wingtip into the wind before the descent
  ([finding](../findings/explora-descent-limit.md));
- after a back transition: `flights/explora_back_ramp.csv`, 80 m to 30 m.

Fly 1.5 m/s on each route beside the candidate. Read `view_pitch` against `sp_pitch` by phase:

- **mid**, sinking at the limit: a swing on a steady setpoint is this limit; `elevon_*` short
  of ±1 says lag rather than lost authority;
- **start** and **arrive** (the first and last 3 m; after a back transition, the first 5 s):
  setpoint steps, as the climb reverses, a gust lets go of the tilt cap, the brake onto the
  waypoint, or the next leg starts. They lag at any rate, so compare them with 1.5 m/s's on
  the same route.

To descend faster, raise `GUID_DESC_MAX` in 0.5 m/s steps. Keep the fastest rate whose mid
error stays within about 3° and whose start and arrive are no worse than 1.5 m/s's; drop back
a step at any swing. Compare only seconds that ran at about 245 Hz or more: a slower tick rate
slows the descent target too.

eXplora (#653, autotuned hover), worst error by phase, three runs per row
([finding](../findings/explora-descent-limit.md)):

| Route | `GUID_DESC_MAX` | Start | Mid | Arrive | Note |
|---|---|---|---|---|---|
| calm | 1.5 m/s | 3.9–8.0° | 0.3–0.4° | 0.3–1.6° | |
| calm | **2 m/s** | 2.2–2.9° | 0.3–0.7° | 0.5–0.7° | chosen |
| calm | 2.5 m/s | 2.3–6.6° | 0.6–1.1° | 0.9–2.5° | arrive past 1.5's: back to 2 |
| 5 km/h wind | 1.5 m/s | 1.1–3.5° | 1.3–2.0° | 0.4–4.8° | |
| 5 km/h wind | **2 m/s** | 0.6–1.1° | 1.3–1.8° | 1.2–6.4° | arrive peaks: a gust letting go of the tilt cap, at both rates |
| back transition | 1.5 m/s (1 run) | 7.7° | 0.2° | 6.5° | |
| back transition | **2 m/s** | 7.1–7.5° | 0.2° | 3.2–6.7° | |

Rechecked on the retuned roll and pitch (#1053), 2 m/s holds: mid error 0.2° calm and after a
back transition (one run each), 0.7° in 5 km/h of wind (three runs).

A swing looks different: on the hand tune's pitch loops (#414) 3 m/s threw the nose through
−23…+18° on a 2.5 s cycle with `sp_pitch` steady, elevons 0.78.

- **Symptoms:**
  - The nose swings in a waypoint descent while `sp_pitch` holds: lower `GUID_DESC_MAX`.
  - Descents take too long: raise it in 0.5 m/s steps and check the swing again.

### Touchdown

A land disarms once the vehicle, after sinking faster than 0.2 m/s, has held its vertical speed
within `stopped_mps` (0.1 m/s) for `hold_s` (1 s): `TouchdownConfig`, set in code on
`FailsafeConfig::touchdown` for link flights, `ScriptCommander::with_touchdown` for scripts,
and `WaypointFollower::with_touchdown` for routes in code; the first also has params
(`FS_TD_HOLD`, `FS_TD_SPD`). On a link flight a stop counts only in copter flight: the wing
can hold a tailsitter level through its back transition
([#1068](https://github.com/wboayue/lapwing/issues/1068)). PX4 waits the same 1 s (`LNDMC_Z_VEL_MAX` is its speed band).

- **Symptoms:**
  - The motors keep running on the ground after a land: a bouncing gear or a noisy
    `climb_mps` keeps leaving the band. Widen `stopped_mps` (it stays below 0.2 m/s).
  - It disarms just above the ground, during a slow final sink or a pause: lengthen `hold_s`.

## Hover in wind

A check after step 5, not a step of its own: fly `flights/explora_descent_wind.csv` with
`--record` in a steady wind, and read `north_m`/`east_m` against the waypoint, `view_pitch`
against `sp_pitch`, `sp_thrust`, and `elevon_*`.

- **Which way the wing faces decides whether it holds.** Broadside, the wing catches the wind
  and the hold leans to the tilt cap (`GUID_TILT_MAX`) and drifts. With a wingtip into the
  wind it needs little lean. `GUID_WND_HDG_SPD` turns it there: holding a waypoint or
  landing, a wind at least that fast, whose direction the [wind estimate](#wind-estimate)
  knows within 15° (`GUID_WND_HDG_SD`), turns the heading at up to `GUID_HDG_RATE`, the rate
  building and easing off at `GUID_YAW_ACC`, to put the wingtip nearer the heading into the
  wind, the belly 80° off where it comes from (`GUID_WND_HDG_OFF`), moving it only past 10°
  (`GUID_WND_HDG_DB`). A script's `heading` wins,
  and longer legs keep their heading until within `GUID_YAW_MIN_LEG` of the waypoint. Why
  80°: square on (88°), the eXplora's pitch swung 9.3–12.7° off its setpoint early in a
  60 → 20 m descent, and 4.9–6.0° at 78–80°, where a little wind on the belly loads the
  pitch loop; at about 65° it pinned its cap, and with the wind behind the wing (108°) its
  landings rolled on a cycle until `STAB_RATE_RLL_D` damped them (#476).

  | Param | Field | eXplora |
  |---|---|---|
  | `GUID_WND_HDG_SPD` | `hover.wind_heading_min_mps` | 1.0 m/s (core default 0: off) |
- **Don't raise the tilt cap to hold broadside.** More lean takes the elevon margin that the
  start of a descent needs. A 35° cap saturated the eXplora's elevons and threw its nose
  through −25…−66° for 20 s.
- **The descent start** cuts thrust as the target starts down: `GUID_DESC_ACC` sets how fast
  (step 5). If thrust touches `GUID_THR_MIN` and the nose drops, lower it.

eXplora (#417), 3 mph RealFlight wind (stronger at height), 60 m to 20 m:

| Heading | Descent start | Drift max | Worst `view_pitch` error | `sp_thrust` at the start | Elevon peak |
|---|---|---|---|---|---|
| Belly into the wind | stepped to 1.5 m/s | 41–43 m, at the 27° cap | 7.6–8.1° | 0.65 (floor)–0.92 | 0.45–0.50 |
| Belly into the wind, `GUID_TILT_MAX` 35° | stepped | 12.5 m | 97° | 0.65–1.00 | 1.00 |
| About 90° turned | stepped | 3–6 m | 12.0° | 0.65 (floor)–0.99 | 0.72 |
| Belly into the wind | ramped at 1 m/s² | 47 m, at the 27° cap | 4.0° | 0.80–0.87 | 0.43 |
| **About 90° turned** | **ramped at 1 m/s²** | **4.1–4.2 m** | **5.5–5.8°** | **0.80–0.90** | **0.55–0.56** |

- **Symptoms:**
  - The hold sits at `sp_pitch` = the tilt cap and drifts downwind: the wing is broadside;
    turn a wingtip into the wind: `GUID_WND_HDG_SPD` (with the wind estimate's coefficients
    set), or a `heading` on the script's hold waypoints, turned to at up to `GUID_HDG_RATE`
    (its rate building at `GUID_YAW_ACC`).
  - `sp_thrust` drops to `GUID_THR_MIN` as a descent starts and the nose follows: lower
    `GUID_DESC_ACC`.

### Wind estimate

Hover guidance estimates the wind from the drag push it measures: the specific force across
the belly and along the span, inverted per axis through f = −(k|V| + μ)v to the air's speed
(|V| the airspeed with the climb counted in),
then filtered (core `estimation::wind`). It reports the estimate in telemetry (`wind_*`
recorder columns), and `GUID_WND_HDG_SPD` turns the heading from it (above). It runs only in copter flight, more than 1 m above
the takeoff height (`GUID_WND_AIR_HT`), tilted less than 45°, and climbing or sinking slower
than `GUID_WND_AX_SPD` (1 m/s: a cambered wing's lift in a climb reads as wind, #608). Every
coefficient 0 switches it off.

The same drag model is fed forward on hover legs: the guidance adds the push a leg's commanded
speed takes through still air, so the lateral I term doesn't learn a leg's drag and carry it
past the waypoint (#609). The wind estimate stays out of it, and a hold in wind is the lateral
I term's: fed forward, the estimate read the eXplora's elevons pushing it along its belly as
wind and held a 2.5 Hz pitch cycle in RealFlight's hover, which failed the autotune's holds
([finding](../findings/explora-hover-pitch-cycle.md)). The sim eXplora's 25 m legs overshoot at most 0.26 m on its
fitted model in calm air and 0.33 m through a 1.5 m/s span wind. With the model's drag halved
they overshoot 0.82 m (0.84 m in the span wind), the I term learning the half the model leaves
out; with it doubled, 0.06 m; with no feedforward, 2.5 m. A coefficient fitted high costs less
than one fitted low. RealFlight's eXplora is light along the span (0.14/s at 1 m/s to 0.26/s at 3 m/s,
[findings](../findings/explora-span-drag.md)), so there the span coefficient barely moves where
a leg stops.

| Param | Field | Meaning | eXplora |
|---|---|---|---|
| `GUID_WND_BCOEF_X`, `_Y` | `hover.wind.ballistic_kgpm2` | ballistic coefficient B, k = ½ρ/B (0: no v² term) | 0, 0 |
| `GUID_WND_MCOEF_X`, `_Y` | `hover.wind.momentum_per_s` | momentum drag μ, belly (x) and span (y) | 4.76, 0.24 /s |
| `GUID_WND_F_NSE` | `hover.wind.force_noise_mps2` | specific force noise of a 0.2 s mean | 0.45 m/s² |
| `GUID_WND_P_NSE` | `hover.wind.process_noise_mps_per_rt_s` | how fast the wind may change | 0.1 m/s/√s |
| `GUID_WND_AX_SPD` | `hover.wind.max_axial_speed_mps` | most climb or sink measured at | 1 m/s |
| `GUID_WND_INIT_SD`, `GUID_WND_GATE` | `hover.wind.initial_sd_mps`, `gate_sigma` | uncertainty before the first measurement (applies from the next arming on the ground); σ past which one is rejected | 10 m/s, 5 |

To fit them:

1. Fly `flights/explora_wind_cal.csv` with `--record` in a steady RealFlight wind (5 km/h):
   20 s holds at 40 m at headings up to 45° either side of a wingtip. A heading that pins
   the tilt cap never reaches its hold and stalls the script: stop it, and retune the
   headings to the wind.
2. Per axis, take 0.2 s means of `view_force_*_mps2` against the air's speed along that axis
   (ground velocity minus `true_wind_*`, rotated by the heading), and fit k and μ by least
   squares. `GUID_WND_F_NSE` is the fit's residual.
3. Fly `flights/explora_wind_check.csv` (60 s with a wingtip into the wind, 60 s 20° off it)
   with the fitted values as `--param GUID_WND_MCOEF_X=… --param GUID_WND_MCOEF_Y=…`, and
   compare `wind_*` with `true_wind_*` over seconds at ≥245 Hz. Where the fit varies with
   heading, try candidates the same way, without a rebuild.

eXplora (#473), RealFlight wind 2.1–2.3 m/s at 40 m:

- **Drag is linear in the air's speed** (a wing in its propwash): across the belly μ 4.76/s
  (R² 0.98, residual 0.45 m/s²); a v² term fits a negative k.
- **Along the span it isn't:** f/v is 0.22/s with a wingtip into the wind and 0.26–0.30
  elsewhere. The overall fit, 0.27, read a wingtip wind 30% slow; 0.24 splits the error.

| μ span | Run | Wingtip into the wind (125°) | 20° off (145°) |
|---|---|---|---|
| 0.27 | check 1, 2 | **fails**: speed 0.69–0.70 of the truth, 1/5 and 4/12 s in band | 16/16, 9/9 s; 1.5°, 0.87–0.89 |
| **0.24** | **check 3, 4** | **38/38, 40/40 s**; 3.1°, 0.78–0.85 | **20/20, 37/37 s**; 3.3°, 0.97–1.01 |

Each cell: seconds within 20° and 30% of RealFlight's wind over seconds at ≥245 Hz, worst
direction error, speed ratio.

## 6. Plane cruise and airspeeds

| Param | Field | eXplora |
|---|---|---|
| `PGUID_CRUISE` | `plane.cruise_thrust` | 0.522 (0.85 squared) |
| `PGUID_THR_MIN` | `plane.min_thrust` | 0.0016 (core's 0.2 squared) |
| `PGUID_CLMB_THR` | `plane.climb_thrust_per_rad` | 1.23 (core's 0.5 squared, at cruise) |
| `PSTAB_ASPD_TRIM`, `_MIN`, `_MAX` | `plane.trim_airspeed_mps`, … | 14, 9, 18 m/s |
| `PSTAB_THR_EXPO` | `plane.thrust_curve_exponent` | 0.5, the same as `STAB_THR_EXPO` |

- **Cruise thrust:** the throttle that holds level flight at trim airspeed. The eXplora held
  14–15 m/s with the stick at 0.85–0.89 on the squared curve, 0.52–0.63 on the square root.
- **Thrust curve:** match the hover side's, so a handoff keeps the motor commands continuous.
- **Airspeeds:** trim and minimum are still guesses until plane flights measure them. Set the
  maximum just under the level top speed at full thrust: the eXplora's is 18.9 m/s
  ([finding](../findings/explora-top-speed.md)). Past it, a fast leg gives up height for the
  speed it can't reach. To measure it, fly `flights/explora_top_speed.csv` with
  `PGUID_ASPD_MAX` raised, as its header says. `PGUID_ASPD_MIN` and `_MAX`
  (`plane.tecs`) take the same values: waypoint flight's total energy control holds its speed
  demand between them ([quadplane guide](quadplane.md#plane-altitude-and-airspeed-total-energy-control)).

## 7. Forward transition

| Param | Field | eXplora |
|---|---|---|
| `TRAN_MIN_HGT` | `transition.min_height_m` | 20 m |
| `TRAN_FW_MIN_HGT` | `transition.plane_min_height_m` | 15 m |
| `TRAN_ALT_LOSS` | `transition.altitude_loss_limit_m` | 15 m (default) |
| `TRAN_ALT_DEC` | `transition.altitude_loss_decel_mps2` | 3 m/s² (default) |
| `TRAN_FW_THR` | `transition.forward_thrust` | 0.656 (0.9 squared) |
| `TRAN_ASPD_MIN` | `transition.min_airspeed_mps` | 9 m/s |
| `TRAN_FW_RATE`, `TRAN_FW_DONE`, `TRAN_FW_MAX` (deg) | `forward_rate_radps`, … | 50°/s, 45°, 80° (defaults) |

- **Ramp thrust:** above hover, because lift drops as the nose tilts over until the wing
  flies. If the hover thrust when the ramp starts is higher, that holds instead.
- **Airspeed gate:** set it to the plane's minimum airspeed. Completing at 45° with 1.5 m/s,
  the wing sank 6 m while it gained speed.
- **Minimum height:** clear the script's hover climb. A script's first plane leg is reached on
  horizontal distance, before the climb ends.
- **Plane minimum height:** below `TRAN_FW_MIN_HGT`, plane flight falls back to a hover
  through the back transition (3.3 m lost at a 4.6 m/s sink on the sim), joystick flight
  included. Keep plane legs and low passes above it. Plane stays refused until copter is
  requested (D-pad Left); a script's waypoint is then held where the hover took over.
- **Altitude loss:** a transition that dives falls back straight to a hover ("Quadchute:
  transition lost height") once it has lost, or can't help losing, `TRAN_ALT_LOSS` below where it
  began, until 5 s after it completes. What it can't help losing is v² / (2 · `TRAN_ALT_DEC`) at
  a sink of v: 4 m at 5 m/s. Moderate turbulence counted up to 13.3 m on the sim, and severe
  passed 15 m in 7 of 360 transitions; raise `TRAN_ALT_LOSS` to ride that out, or set 0 to turn it
  off. The hover can lose more on top while it recovers, so start transitions well above
  `TRAN_ALT_LOSS`. A mission that descends right after the transition should stay down until the
  5 s are over: climbing again sooner can count the descent as a loss.
- **Symptoms:**
  - Height lost right after `mode` turns 1: raise `TRAN_ASPD_MIN` or `TRAN_FW_THR`.
  - Falls back for lost height in calm air: as above, before raising `TRAN_ALT_LOSS`.
  - Times out back to hover: raise `TRAN_FW_THR`, or check that `TRAN_FW_MAX` reaches
    `TRAN_FW_DONE`.

## 8. Back transition

| Param | Field | eXplora |
|---|---|---|
| `TRAN_VT_RATE` (deg) | `transition.back_rate_radps` | 25°/s |
| `TRAN_VT_DONE` (deg) | `transition.back_done_rad` | 20° |
| `TRAN_VT_THR` | `transition.back_thrust` | 0.316 (0.75 squared) |
| `TRAN_VT_SINK_LIM` | `transition.back_sink_limit_mps` | 1 m/s (default) |
| `TRAN_VT_SINK_GN` | `transition.back_sink_gain` | 0.675 per m/s (core's 0.4 squared, at the back thrust) |

**Where the climb comes from.** The nose-up turns the plane's speed into height: v²/2g, about
11 m from 15 m/s. Ramp thrust decides how much of that speed is bled off rather than climbed.
- **Rate and handover tilt:** a slow ramp that hands over near vertical arrives in hover nearly
  stopped. At 50°/s and 45° the eXplora arrived at 11 m/s and tumbled.
- **Thrust:** below cruise, so the nose-up slows the vehicle more than it climbs.
- **Sink guard:** adds thrust while the ramp sinks past its limit. It's a backstop for a ramp
  that stalls nose-high, not a setting to lean on.

**Method.** Fly the transition mission with `--record`, start below cruise thrust, and step
`TRAN_VT_THR` by about 0.08 near the eXplora's 0.316 (0.75 → 0.70 on the squared curve is
0.316 → 0.240). In the ToCopter ticks (`mode` 3) and at the switch to 0, read:

- `climb_mps` at the handover: below `-TRAN_VT_SINK_LIM` means it handed over sinking.
- `sp_thrust` above `TRAN_VT_THR`: the guard is acting.
- `elevon_*` near ±1, with `pitch` stuck short of its target: the elevons have lost the prop
  wash.
- The peak `altitude` against the height at the back request.

Lower the thrust while the climb is too high and the handover isn't sinking. Raise it if the
guard acts, the nose wallows, or the roll limit (`TRAN_ROLL_MAX`) cuts the ramp short. Keep
the lowest thrust that hands over without sinking.

eXplora (#343, squared curve), 25°/s to 20°, back request at about 29.5 m and 13.9 m/s:

| `TRAN_VT_THR` | Back transition | Climb rate at handover | Guard | Peak climb | Note |
|---|---|---|---|---|---|
| 0.84 | 5.9 s | | | +18 m | climbs the most |
| 0.6 | 9.1 s, roll-limit cut | −2.2 m/s | repeatedly | +5.0 m | nose stuck 52° up, elevons at full deflection |
| 0.7 | 3.4 s | −1.7 m/s | last 0.2 s | +7.5 m | sinks as the speed runs out |
| **0.75** | 2.9 s | +1.7 m/s | never | +9.3 m | chosen |

The in-repo sim flew 0.6 cleanly where the eXplora couldn't, so tune this on RealFlight or
hardware ([#399](https://github.com/wboayue/lapwing/issues/399)).

**The hover leg after the handover.** The hover takes over at rest and flies on to its
point. Unshaped, the lateral loop asks for the leg's whole speed in one tick: on the lap's
last leg, which runs along the span, that was 20° of view roll at once. Differential thrust
overshot it to 35°, past the 30° cap, with one motor at 1.00. `GUID_LAT_ACC` starts the
velocity target at the vehicle's velocity and gains speed at that rate, so a leg asks for
`atan(GUID_LAT_ACC / g)` of tilt at first.

| Param | Field | eXplora |
|---|---|---|
| `GUID_LAT_ACC` | `hover.lateral.max_accel_mps2` | 1 m/s² (core default 0: off) |
| `GUID_YAW_SLEW` | `hover.waypoint_yaw_radps` | 0: holds the heading (core default 60°/s): facing a leg flies it belly first |
| `GUID_HDG_RATE` | `hover.heading_rate_radps` | 30°/s (core default 60°/s): turns to a waypoint's `heading`, the rate building and easing off at `GUID_YAW_ACC` (40°/s²: 90° in 3.75 s); turned 90° at the full rate at once in 3 mph wind and held (#417) |
| `GUID_YAW_YLD_S` | `hover.heading_yield_s` | 0: never yields the heading (core default 1 s); `GUID_WND_HDG_SPD` turns a wingtip into the wind ([#470](https://github.com/wboayue/lapwing/issues/470)) |

eXplora (#418), `explora_transition_lap.csv --end land`, runs at 250 Hz around the handover:

| `GUID_LAT_ACC` | Peak view roll | Largest roll setpoint | Arrival at the point |
|---|---|---|---|
| 0 (off) | 35.1°, 29.5°, 34.5° | 22° | 29–33 s |
| **1 m/s²** | 10.8°, 10.7° | 8° | 32–34 s |

The leg brakes onto its point along a braking curve at `GUID_LAT_BRK_SHR` (0.7) of that rate,
so the shaped target keeps up as the vehicle runs ahead of it (#466): the sim's hover stops
about 1 m past a point straight ahead of the handover. A higher share arrives sooner but
overshoots: 0.9 ran up to 3.5 m past on a sim quadplane leg. A tilt slew in its place (15°/s) held the roll to 16°, but in
the sim it didn't stop a 3 m/s leg along the span from overshooting its speed and departing.

**The hover's climb after the handover.** A ramp that hands over climbing leaves the hover
above its point, so it starts a descent at once. A target latched at the vehicle's height and
at rest makes the altitude loop stop the climb with thrust: the eXplora's thrust fell to
`GUID_THR_MIN`, the climb died, and the hover sank at up to 2.75 m/s, past the 1.5 m/s
`GUID_DESC_MAX` it flew (#462). The target now starts rising at the handover's climb and sheds it at
`GUID_CLIMB_DEC`, as ArduPilot starts a tailsitter's vertical controller
(`AC_PosControl::D_init_controller_no_descent`, at `Q_PILOT_ACCEL_Z`). A handover that arrives
sinking starts at rest. Shedding a climb v rises about v² / (2 · `GUID_CLIMB_DEC`) further.

| Param | Field | eXplora |
|---|---|---|
| `GUID_CLIMB_DEC` | `hover.climb_decel_mps2` | 2.5 m/s² (core default) |

Sim tailsitter, `GUID_DESC_MAX` 1.5 m/s, worst sink in the 3 s after the handover / rise
above the handover height (#462):

| `TRAN_VT_THR` | Climb at handover | Target at rest | 1 m/s² | **2.5 m/s²** | g |
|---|---|---|---|---|---|
| 0.7 | +3.4 m/s | 1.98 m/s / 0.9 m | climbing / 6.1 m | **1.61 / 2.6 m** | 1.75 / 1.1 m |
| 0.8 | +8.1 m/s | 2.07 / 4.2 m | climbing / 33 m | **climbing / 13.5 m** | 1.94 / 5.0 m |

eXplora (#462), `explora_transition_lap.csv --end land`, handovers that arrive climbing, at
249–251 Hz around the handover, worst sink in the 3 s after it:

| Build | Climb at handover | Worst sink | Climb 0.6 s after the handover |
|---|---|---|---|
| Target at rest | +1.12, +1.19 m/s | 1.77, 1.78 m/s | −1.00 m/s (+1.12 run) |
| **Shed at 2.5 m/s²** | +1.13, +0.36, +0.28 m/s | **1.64**, 1.67, 1.82 m/s | **−0.36 m/s** (+1.13 run) |

The climb no longer turns into a sink at once; the sink builds over 2 s instead. Past the
1.5 m/s target the hover overshoots to 1.6–1.8 m/s either way: the altitude loop's lag, as a
`quad_x` waypoint descent in the sim peaks at 3.31 m/s against a 3 m/s limit.

Lower it if the hover still sinks fast after a climbing handover; raise it if it balloons
too far above the point. A large climb at the handover is the back ramp's to fix (thrust and
handover tilt above), not this one's.

## 9. Plane rate loop (acro) and maneuvers

| Param | Field | eXplora (PX4 default) |
|---|---|---|
| `PSTAB_RLL_P`, `_I`, `_FF` | `plane.rate.roll` | 0.0229, 0.08, 0.1279 (0.05, 0.1, 0.5) |
| `PSTAB_PIT_P`, `_I`, `_FF` | `plane.rate.pitch` | 0.29, 0.63, 0.006 (0.08, 0.1, 0.5) |
| `PSTAB_TC_X`, `_Y` | `plane.time_constant_s` | 0.226, 0.226 s (0.4) |
| `PSTAB_PIT_TRIM` | `plane.rate.trim.y` | 0.09 |

The eXplora's rate gains and time constants come from the plane autotune (below), and the
doublets, rolls, and loops check them: rate flight (rate sticks, scripted maneuvers) flies the
plane rate loop with no attitude loop over it, so its gains and trim show directly; stabilized
flight hides them behind the attitude loop.

### Plane autotune

`just fly-plane-autotune` (`plane-autotune-realflight --airframe explora`) flies
`flights/explora_plane_tune.csv` into plane flight at 100 m and hands over to a tune hold
(`PlaneTuneHold`) on the level leg, at the thrust the leg flew level on, trimming it with
height as core's hold did on the squared thrust curve (`airframes::explora_tune_hold`,
[#759](https://github.com/wboayue/lapwing/issues/759)). It fits roll, then
pitch, from a square wave on each rate loop, designs P, I, FF, and the time constant from the
fit (`StagePlan::plane_design`), and checks them on attitude steps. Then it flies home in
plane, transitions back, hovers over the start, and lands there. It prints the gains as an
`airframes.rs` snippet.

- `--stages none --step-test` measures the airframe's gains without tuning; `--step-test`
  after a design measures the designed ones (roll and pitch rate and angle steps).
- `--rate-scale` starts from scaled rate gains, to check that the design converges from
  either side.
- The maximum airspeed (`PSTAB_ASPD_MAX`) ends a stage it is passed in, and holds the 10° pitch
  steps no longer than a dive takes to gain the room over `PSTAB_ASPD_TRIM`: 2.35 s at 14 and
  18 m/s. A trim at the maximum leaves no room and doesn't start, so
  `flights/explora_plane_tune_18.csv`'s command raises both.
- Fly it three times and commit each gain's median: the fit of a barely damped loop spreads.
- Fly it in calm air. The rate steps are 8°/s, and in RealFlight's 5 km/h wind gusts roll the
  eXplora at up to 0.56 rad/s: the roll rate stage either never settles or reads a gust as a
  runaway (#535).
- **eXplora in RealFlight** (Eli Field, calm, three runs at 13.9 m/s and thrust 0.854, its
  pitch steps held 4 s under a 25 m/s maximum; #535):
  - **Roll:** all damping (23/s) on a strong elevon (183 rad/s² per unit moment). It repeated
    to 0.5%.
  - **Pitch:** stiff (69–93/s²) and barely damped (0–1.3/s). P and the time constant repeated,
    but I (0.63–1.26) and FF (0–0.016) spread with the damping.

  | Loop | Hand tune: overshoot / rise / settle / final | Autotuned |
  |---|---|---|
  | Roll rate | 0.00 / 284 / 299 ms / 0.96 | 0.06 / 59 / 73 ms / 1.06 |
  | Pitch rate | 0.21 / 101 / 495 ms / 1.06 | 0.04 / 90 / 106 ms / 1.04 |
  | Roll angle | 0.03 / 785 / 867 ms / 1.02 | 0.01 / 439 / 521 ms / 1.01 |
  | Pitch angle | 0.01 / 735 / 839 ms / 1.01 | 0.02 / 417 / 477 ms / 1.00 |

### Maneuvers

- **Script:** `flights/explora_acro.csv` flies the transition lap's rectangle at 60 m with a
  maneuver at the middle of each long leg: roll and pitch doublets at 60°/s, then a 180°/s
  roll and a 25 m loop (`just fly-tailsitter-auto flights/explora_acro.csv --end land
  --record <csv>`). A script row's eighth field names the maneuver (`roll:<deg/s>`,
  `loop:<m>`, `doublet_roll:<deg/s>`, …; the `ScriptCommander` rustdoc lists them).
  `flights/explora_rolls.csv` flies 90 and 180°/s rolls both ways on the same rectangle, for
  each roll's height lost and gained against its entry (the eXplora lost 5.1–5.2 m at 90°/s,
  1.6 m at 180°/s, [#619](https://github.com/wboayue/lapwing/issues/619)).
  `flights/explora_aerobatics.csv` is the demonstration: 180°/s rolls both ways and 10 m loops at
  45 m around the start, its lowest point 41.9 m on four calm RealFlight runs
  ([#1135](https://github.com/wboayue/lapwing/issues/1135)).
- **Maneuver thrust:** `airframes::explora_maneuvers()`. Rolls and loops fly at full thrust;
  doublets fly at cruise thrust (0.85), since the prop wash over the elevons makes the rate a
  moment gives grow with thrust.
- **Feedforward:** read each doublet's first half: its peak rate over the command. Divide the
  feedforward by that ratio, then fly again. At PX4's 0.5 the eXplora's 30°/s doublets peaked
  at 3.2× in roll and 3.4× in pitch: its 0.63 kg wing behind ±45° elevons turns a unit moment
  into far more rate than PX4 expects. The autotune sizes feedforward from the fit; doublets
  check it.
- **Pitch I:** carries the pitch rate through a loop as it speeds up coming down. Too low and
  the rate lags the loop's second half; too high and a doublet's second half overshoots.
- **Path hold:** `ManeuverConfig::path` (`maneuver::PathConfig`; the eXplora flies the
  defaults). A roll holds its line and a loop its circle, steered back with pitch and yaw
  rate: position gain 2/s² and velocity gain 2.8/s (ArduPilot's), and on a roll half the lift
  the wing loses as it rolls, steered against up front. Gains at 0 fly the rates alone,
  as doublets do.
- **Trim:** the mean `moment_y` on level plane legs at trim airspeed, times (airspeed / trim
  airspeed)² off it (the loop scales trim by that factor squared). It holds the nose at zero
  rate without waiting for the I term. The eXplora's: 0.09 at 14–15 m/s.
- **Sim first:** `lapwing-sim`'s `airframes::explora()` is sized from the eXplora's
  `.RFX` and calibrated to its default-gain doublets, nose-up moment, and level thrust; tune
  feedforward and I on it (`tests/maneuver.rs`), then confirm in RealFlight.
- **eXplora in RealFlight** (the script at 60 m, wind off): doublets peak at 1.03× (roll) and
  0.99× (pitch) in their first half. With the path hold the 180°/s roll turns at 183°/s and
  its lowest point is 1.8 m below its entry; the 25 m loop spans 25.5 m of radius and ends
  2.2 m low (#535). On rates alone the roll lost 20 m and the loops 16 m and 6 m (#481).
  Its 10 m loops span 10.6 m of radius and end 2.1–2.2 m low, and 10 s of centered rate sticks
  from level flight drift the pitch 0.18–0.21° (#630), 0.36° per m/s of the airspeed the step
  down into them costs. The sim's eXplora flies these gains; its pitch drifts 1.16° per m/s
  there, its trim steady in airspeed where RealFlight's isn't (#642, #648).
- **Symptoms:**
  - Doublet peaks well past its command: feedforward down.
  - Doublet short of its command, rate creeping up through each half: feedforward up.
  - Loop wide and low on its way down: path gains up, or `PSTAB_PIT_I` up if the rate lags.
  - A roll climbs: `line_gravity_share` down; it sinks: up.
  - Nose drops at centered rate sticks: `PSTAB_PIT_TRIM` up.

## Transition limits

| Param | Field | Default |
|---|---|---|
| `TRAN_HANDOFF` | `transition.handoff_s` | 0.5 s thrust blend at a handoff (PX4) |
| `TRAN_ROLL_MAX` (deg) | `transition.roll_limit_rad` | 45° (ArduPilot): a ramp rolled past it is cut short, in the hover's view going forward and as the airplane's bank coming back; not with the wing within 5° of horizontal, right side up |
| `TRAN_TIMEOUT` | `transition.timeout_s` | 15 s: forward reverts to hover, back completes (PX4) |

## Symptoms

| Symptom | Look at |
|---|---|
| Hover settles off its altitude, then creeps on | `GUID_ALT_HOVER` |
| Elevons buzz apart late in the forward ramp | `STAB_FADE_ASPD` or `STAB_FADE_MIN` down |
| A roll in hover won't stop | `STAB_RATE_RLL_*`, `GUID_BOOST_MAX` |
| Roll cycles about 1 s in a descent in wind, larger than its request | `STAB_RATE_RLL_*`: autotune, or `_D` up |
| Roll overshoots past the cap as a hover leg starts (after a back handover) | `GUID_LAT_ACC` |
| Nose drops in a descent | `GUID_THR_MIN`, `GUID_SINK_LIM`/`_GAIN`, `STAB_RATE_PIT_I` |
| Nose swings in a waypoint descent, `sp_pitch` steady | `GUID_DESC_MAX` down |
| Nose drops as a waypoint descent starts, `sp_thrust` at the floor | `GUID_DESC_ACC` down |
| Motors run on after a land, or it disarms just above the ground | `TouchdownConfig` ([touchdown](#touchdown)) |
| Hover in wind pinned at the tilt cap, drifting | heading: a wingtip into the wind, `GUID_WND_HDG_SPD` ([hover in wind](#hover-in-wind)) |
| Wing sinks right after the forward transition | `TRAN_ASPD_MIN`, `TRAN_FW_THR` |
| Large climb after the back request | `TRAN_VT_THR` down, `TRAN_VT_RATE` slower |
| Back ramp wallows nose-high, elevons at full deflection, roll-limit cut | `TRAN_VT_THR` up |
| Hover tumbles just after the back handover | arrives too fast: `TRAN_VT_RATE`, `TRAN_VT_DONE` |
| Rate flight overshoots its commanded rate | `PSTAB_RLL_FF`, `PSTAB_PIT_FF` down ([acro](#9-plane-rate-loop-acro-and-maneuvers)) |
