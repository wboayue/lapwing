Part of the [architecture overview](../../architecture.md).

## Flight Regimes

A VTOL flies two regimes, copter (rotor-borne) and plane (wing-borne), and moves between them
deliberately. The pieces:

* **Request: `Command::regime`, a level.** The commander returns the regime it wants every tick,
  like `arm`, so repeating a request can't restart a transition and a failsafe's fallback asks
  for copter by default (`Command::new`). Both ArduPilot and PX4 treat the request as a level
  too: ArduPilot derives it from the flight mode (`ArduPlane/quadplane.cpp`, `in_vtol_mode`),
  PX4 latches a transition command (`vtol_att_control_main.cpp`). The regime is orthogonal to
  the `ControlInput`: the input says what to fly (sticks, a waypoint, a landing), the regime
  how. Rejected: a `FlightRequest` enum replacing `ControlInput` (`Takeoff`, `Fly`, `Land`
  duplicate inputs that exist), and a one-shot `ChangeRegime` input (it still has to say what to
  fly, and an event is lost if a tick drops it).
* **State: one owner, guidance.** `FlightMode` (`Copter`, `Plane`, `ToPlane`, `ToCopter`) is
  what guidance actually flies; `Guidance::flight_mode` reports it with a `ModeRefusal` when
  the request can't be met, and `FlightLoop` puts it in `TelemetryRecord::flight_mode` (and
  the link heartbeat). A copter-only guidance reports nothing: the loop records
  `FlightModeReport::copter_only`, which refuses `Plane` as `Unsupported`. Both stacks decide
  the mode in one place before control runs each tick. Rejected: a supervisor in `FlightLoop`
  broadcasting the mode to every stage; it would split mode logic from the guidance that has
  the state to decide it.
* **Phases are not modes.** Takeoff and landing are vertical, in the copter regime, flown by
  `ControlInput` (a waypoint up, `Land` down) and ended by commanders, which disarm on touchdown ([Landing](link.md#land-push)).
  Height is a guard against starting a transition, not a mode: `guidance::vtol::Transition`
  refuses below a height above the arming point (`ModeRefusal::BelowMinAltitude`), which
  covers the ground too (`OnGround` waits for a landed estimator,
  [#66](https://github.com/wboayue/lapwing/issues/66)). `Land` implies copter.
* **Flip, not blend.** A tailsitter drives the same elevons and motors in both regimes, so a
  transition hands control from one controller to the other instead of weighting both: one
  active controller and integrator set, testable per mode, one controller per tick. ArduPilot
  and PX4 both flip for tailsitters, with a short thrust hold or blend at the handoff
  (`ArduPlane/tailsitter.cpp`; PX4 `vtol_att_control/tailsitter.cpp`). Blending suits separate
  lift and cruise actuators; for a tailsitter it would mix two controllers fighting over shared
  actuators, their integrators winding on each other's errors, and attitude errors from
  different frames near the view's singularity. `guidance::vtol::Transition` owns the mode and
  ramps a frame-free tilt target (the nose's angle from vertical) for whichever controller
  flies the transition, and flags the tick control passes between them; `ThrustHandoff`
  blends thrust across it. The plane side is `PlaneGuidance` and `PlaneStabilizer`
  (`Setpoint::Plane` attitudes with coordinated turns, `Setpoint::PlaneRate` body rates at any
  attitude for rolls and loops). `TailsitterGuidance` wires them: the forward ramp on the
  hover controller, the back ramp on the plane controller, a roll past the limit cutting a
  transition short (checked before the step, since a sideways lean also tilts the nose), and
  the incoming guidance started over at the handoff. `TailsitterStabilizer` flies each setpoint on
  the side its variant names and primes the incoming side, so the mixer never sees the regime.
  Each composite's params chain its parts' tables.
* **The hover yaw gains fade through the forward ramp.** The hover side flies the ramp on gains
  tuned in still air, while the elevons bite harder with the square of the airspeed: unfaded,
  the eXplora's autotuned yaw rate gains rang them to 0.95 of their travel before the handover
  (#1064). `YawFade` multiplies the yaw rate gains by (`start_mps` / airspeed)² past
  `start_mps`, down to `floor`; the I term keeps what it holds, so the moment doesn't step.
  - It lives in `TailsitterStabilizer`, since only a tailsitter's hover loop drives surfaces,
    and is off (`floor` 1) by default.
  - Without a usable airspeed it flies the floor, in a hover too: weak yaw there is safe,
    ringing isn't. While an autotune probe runs in a hover the gains fly in full, or a vehicle
    with no airspeed would tune gains too high by one over the floor.
  - Pitch rate, the elevons together, isn't faded: on the sim the ramp stays quiet to 1.6 times
    the eXplora's pitch gains.
  - ArduPilot scales the surfaces' output, by throttle, tilt, or the outflow over them from
    airspeed and disc loading (`Tailsitter::speed_scaling`, `Q_TAILSIT_GSCMSK`), down to
    `Q_TAILSIT_GSCMIN` (0.4). PX4's multicopter rate loop has no airspeed scaling
    (`MulticopterRateControl`). Rejected: the outflow form, 1 / (1 + (airspeed / v)²), which
    already weakens yaw in a hover's wind and quiets the ramp no better; a linear fade, with
    less room above the tuned gains; and scaling the output, which would step the held trim.
* **Ramps fly past the cruise limits.** A ramp's setpoint is marked `transition`, and the
  stabilizer saturates its pitch at ±90° instead of the hover tilt or plane pitch limit, which
  sit below the handover angles (a plane's 30° cap against a 45° back handover): capped, a ramp
  stalls short of completing and flies to its timeout. ArduPilot's tailsitter ramps the same
  way, limited only to ±85° on either side (`Tailsitter_Transition::update` and
  `set_FW_roll_pitch`, applied after the plane's pitch limit in `Plane::stabilize`); PX4 flies its back ramp on the
  multicopter controller (`Tailsitter::update_transition_state`). Rejected: rejecting a cap
  below the handover when the configs are validated. The two values live in different
  components' configs and params, so it needs a cross-component check `FlightLoop` doesn't
  have, and it forces a high cap on all hover or plane flight.
* **Airspeed is optional.** `VehicleState::airspeed_mps` is `None` without air data
  (`valid_airspeed_mps` also drops NaN and negative readings). The forward transition
  completes on tilt and, when a valid airspeed is present, a minimum airspeed (as PX4 does).
  A forward timeout falls back to hover, as PX4's does, since without an airspeed gate the
  vehicle may not be flying; a back timeout completes, as in both stacks.
- **Lost transition:** the roll limit reads the hover view's roll going forward and the
  airplane's bank coming back, as ArduPilot does (`Tailsitter::transition_fw_complete`,
  `transition_vtol_complete`). Each is measured about an axis that is vertical where its
  transition ends, and there a tiny lean reads as a large roll: 0.1° read 70° with the nose level,
  in turbulence on the sim (#1111). ArduPilot's forward transition is done at `Q_TAILSIT_ANGLE`
  of tilt, whatever the airspeed, so it seldom gets that far; one waiting on airspeed does. So a
  wing within 5° of horizontal, right side up, cuts nothing short. PX4's tailsitter has no such
  check in a transition: `VT_FW_QC_R` and `VT_FW_QC_P` act in plane flight only
  (`Tailsitter::isRollExceeded`, `isPitchExceeded`), leaving a transition to its timeout and
  altitude loss (`VT_QC_T_ALT_LOSS`). Rejected, on the sim (#1111): no check, which fell
  up to 79 m where the vehicle rolled over; and the wing's tilt itself against the limit, which
  is defined at any pitch but reads so much less late in the ramp that elevons briefly hard over
  flew on into plane flight, and lost up to 30 m where the hover view's roll had cut them short
  within 5 m. A wings-level dive is the altitude loss limit's to stop.
- **Altitude loss:** a tailsitter's forward transition that loses more than `altitude_loss_limit_m`
  (15 m) below where it began, until 5 s after it completes, falls back to hover, as PX4's does
  past `VT_QC_T_ALT_LOSS` (20 m, `VtolType::isFrontTransitionAltitudeLoss`). ArduPilot has no such
  check. Two things differ from the regime's other fallbacks, both from 325 flights with a failure
  on the sim ([#1121](https://github.com/wboayue/lapwing/issues/1121)):
  - *It counts the height still to be lost.* A limit on the height already lost has to clear the
    11 m ordinary transitions lose in moderate turbulence, and by then a dive is too fast for it
    to shorten much. So the loss counted adds what stopping the sink takes,
    v² / (2 · `altitude_loss_decel_mps2`), which a gust's brief sink adds little to and a dive's
    adds much to.
  - *It goes straight to hover,* as PX4's does, even out of `Plane`. The back transition's ramp
    starts from the vehicle's tilt and comes nose up at `back_rate_radps`, so a dive goes on
    through it: that way more flights hit the ground than with no limit at all.

  In `Plane` it watches only waypoint flight, and measures from the waypoint where that is below
  the start: a descent asked for isn't a loss. It goes by the current waypoint alone, so one back
  at the start's altitude inside the 5 s makes a loss of the descent before it: a healthy
  `explora()` sent 30 m down, then back up 4.7 s into plane flight, fell back to hover. Quadplanes
  don't have the limit yet ([#1128](https://github.com/wboayue/lapwing/issues/1128)).

`Transition` moves through the modes as below (`TransitionConfig` names the limits). A forward
transition that times out, hits the roll limit, or loses too much height, or plane flight below
`plane_min_height_m`, is a fallback (a quadchute): plane flight stays refused until copter is requested again, and
the guidance flies a waypoint as a hover where copter flight took over. A mission's plane
waypoint can be kilometers off; chasing it on the rotors at the plane leg's speed is what this
stops (#453). Sticks keep flying, as PX4's manual modes do after a quadchute. PX4 switches straight to hover below `VT_FW_MIN_ALT` and returns home
(`VtolType::isMinAltBreached`, `COM_QC_ACT`); here the back transition flies, losing 1.9–3.3 m
on the sim (#450), and the commander picks what follows the hover. Rejected: ArduPilot's
lift assist below `Q_ASSIST_ALT` (`VTOL_Assist::should_assist`), which stays in plane flight but
needs a new blend in `Plane` and has nothing to assist with on a tailsitter.

A quadplane's forward transition given up while fast, by request or out of time, can slow down
through the back transition first, its lift rotors on full from the first tick
(`LiftTransitionConfig::cancel_speed_mps`, off by default). Copter flight stops a fast vehicle by
tilting it, and a large wing tilted back at speed swings on far nose up: the sim Alia to 42° at
34.5 m/s, 11° slowed down first ([#1152](https://github.com/wboayue/lapwing/issues/1152)). Asked for
plane flight again on the way, it starts the forward transition over, since the wing never carried
it. It's off by default because it takes longer: the small `quadplane()` reached copter flight 3.2 s
after losing its link instead of 1.0 s, and stopped 15 m further on.

```mermaid
stateDiagram-v2
    [*] --> Copter: arm (prime)
    Copter --> ToPlane: plane requested, no fallback, height ≥ min_height_m and plane_min_height_m
    ToPlane --> Plane: tilt ≥ forward_done_rad and airspeed ≥ min if measured (handoff)
    ToPlane --> Copter: copter requested, timeout, roll limit, or altitude loss
    Plane --> ToCopter: copter requested, or height < plane_min_height_m (fallback)
    Plane --> Copter: altitude loss within 5 s of the transition (fallback, handoff)
    ToCopter --> Plane: plane requested, no fallback
    ToCopter --> Copter: tilt ≤ back_done_rad, timeout, or roll limit (handoff)
```

| Mode | Flown by | Tilt target (nose from vertical) |
|---|---|---|
| `Copter` | Hover: copter guidance and stabilizer in `View::tailsitter` | None |
| `ToPlane` | Hover | Ramps from the current tilt at `forward_rate_radps`, up to `forward_max_tilt_rad` |
| `Plane` | Plane: `PlaneGuidance`, `PlaneStabilizer` | None |
| `ToCopter` | Plane | Ramps from the current tilt to 0 at `back_rate_radps` |

At each handoff the incoming side starts over (the plane guidance primed, the hover guidance
taken over in flight, [ground reading](flight-loop.md#flight-stabilization-loop)) and `ThrustHandoff` blends thrust over `handoff_s`.

A lift+cruise VTOL (quadplane) stays level, so tilt can't mark its progress: its lift rotors
and wing share the lift through a transition, and `guidance::vtol::LiftTransition` owns the
mode and that lift share. Forward, the rotors hold the hover until a valid airspeed reaches
`min_airspeed_mps`, then hand the lift to the wing linearly over `lift_ramp_s` (ArduPilot's
SLT transition, `SLT_Transition::update`); without airspeed it never ramps and times
out to copter, since the wing's speed is unknown; the timeout bounds only that wait (as
ArduPilot's `Q_TRANS_FAIL`), so a started ramp never throws the weight back onto
the rotors mid-way. Back, the share ramps up over `back_ramp_s`
and the transition completes once the ground speed along the body `x` axis (airspeed without a
ground velocity) is below `back_speed_mps`, or after `back_timeout_s` (PX4's
`Standard::update_vtol_state` and `VT_B_TRANS_RAMP`). Height and abandonment are
`Transition`'s, through one shared gate. Rejected: generalizing `Transition` with a completion
policy, which would leave its tilt ramp, rates, and done angles meaningless for a quadplane
and its config validated per kind.

```mermaid
stateDiagram-v2
    [*] --> Copter: arm (prime)
    Copter --> ToPlane: plane requested, no fallback, height ≥ min_height_m and plane_min_height_m (lift share 1)
    ToPlane --> ToPlane: airspeed ≥ min_airspeed_mps starts the lift ramp (1 → 0 over lift_ramp_s)
    ToPlane --> Plane: lift ramp done (handoff)
    ToPlane --> Copter: copter requested, timeout_s waiting on airspeed, or roll limit
    Plane --> ToCopter: copter requested, or height < plane_min_height_m (fallback; lift share 0 → 1 over back_ramp_s)
    ToCopter --> Plane: plane requested, no fallback
    ToCopter --> Copter: forward speed < back_speed_mps, back_timeout_s, or roll limit (handoff)
```

* **Blend for lift+cruise.** The lift rotors and the surfaces and pusher are separate
  actuators, so a transition flies both controllers at once (as PX4's standard VTOL and
  ArduPilot's SLT do): `QuadPlaneGuidance` emits `Setpoint::Blend` (a hover attitude, a plane
  attitude, and the lift share) through a transition, and in copter flight while forward
  thrust is on (below), and either side's own setpoint otherwise; `QuadPlaneStabilizer` flies the lift rotors on `CopterStabilizer` (`thrust`,
  `moments`), weighted by the share, and the surfaces and pusher on `PlaneStabilizer`
  (`ControlOutput::cruise`), in full (PX4's `Standard::fill_actuator_outputs`), holding the surfaces
  neutral in a hover (PX4's `VT_ELEV_MC_LOCK`). A side that starts flying starts over,
  the hover guidance in flight unless the vehicle stands on the ground.
* **Forward on the plane's thrust and pitch.** Through the forward transition the hover side
  holds the altitude it began at (a waypoint that moves with the vehicle, its tilt replaced),
  wings level; the pusher flies the plane guidance's thrust for the command, rising at most
  `pusher_slew_per_s` (PX4's `VT_PSHER_SLEW`) up to `forward_thrust`, and both sides fly its
  pitch within ArduPilot's transition limits (0 below 3 m/s, ±3° waiting, ±8° ramping,
  `SLT_Transition::set_FW_roll_pitch`, `Q_TRAN_PIT_MAX`), as ArduPilot flies its throttle and pitch from the
  plane controller. Measured on the sim quadplane (#391): forward 8.2 s, +0.6/−0.3 m.
  Rejected, with their numbers on the same flight: PX4's fixed `VT_F_TRANS_THR` (1.0)
  through ArduPilot's timed ramp, which overspeeds to 32 m/s, balloons 9 m, and dives 11 m
  after the handoff, since PX4 ends its ramp on airspeed instead; and pitch 0 on both sides
  (+1.0/−0.7 m), or the plane's pitch on the elevator alone with the lift rotors holding 0,
  two controllers fighting over pitch (+0.6/−0.2 m). Going back the pusher is cut and drag
  alone slows it, both sides level (7.3 s, −0.5 m).
* <a id="land-return"></a>**Land return.** A land asks for copter flight, so one told in cruise is
  carried past its point by the back transition (the sim Alia's by 910 m from 50 m/s, in still air).
  A land's own way to its point has no speed limit, since it assumes the vehicle is there, and tail
  first that flips the Alia (#1087). So `LandReturn` first flies it back as a waypoint, at the
  height it is at and `LANDRET_SPD` at most, through the same off-nose cut as any waypoint; near the
  point and slow, the land takes over. It ends by itself: at the point, on the ground, or out of
  time (`LANDRET_TIME` and twice the way), when it lands where it is, so a wind can't hold it up.
  Level flight under a land that sank before reads as touchdown, so `wing_may_carry` is `true`
  until it sinks again; the hover guidance isn't told, so its own ground reading still ends the
  return. Over 56 flights of the sim's Alia (45 and 50 m/s, from 40 and 100 m, the link lost or a
  land told, in still air and 8 and 14 m/s from ahead, behind, and across) none tilts past 27° and
  each comes down within 8 m of its point, 126–429 s later; without it 32 tilt past 60° and 4 disarm
  in the air. Rejected, on the same flights: landing where the back transition ends, which ignores a
  point a mission gave (down in 72–172 s, 290–1,110 m from it); descending on the way, at the same
  speed limit (up to 870 m short); and 10 m/s, down 26–128 s sooner, on a wing whose reverse flow the
  sim doesn't fit. PX4 (`Land::on_active`) and ArduPilot (`ModeQLand::_enter`) land near where the
  vehicle stops.
* **Forward thrust in copter flight.** Tilted nose down to move ahead or hold into wind,
  the wing at negative α pushes a quadplane down: on the sim, 13 m lost on a 100 m leg, and
  no climb off the ground in an 11 m/s headwind; tail first it flips (#427). On a waypoint or
  land, `ForwardThrust` holds nose-down pitch to `pitch_limit_rad` and gives the pusher
  `gain · tan(pitch)`, ArduPilot's `Q_FWD_THR_USE` 1 (`QuadPlane::assign_tilt_to_fwd_thr`),
  flown as a blend at lift share 1; with it every leg and back transition on the sim loses at
  most 2 m. Off by default, as ArduPilot and PX4 ship it. Rejected, with their numbers:
  PX4's `(sin(limit) − sin(pitch)) · VT_FWD_THRUST_SC` (`VtolType::pusher_assist`), too weak
  under the 27° tilt cap to hold or fly upwind in 8 m/s of wind (blown 150–250 m); a lower
  tilt cap (10–15°), which fixes calm legs but leaves less lean than the 18° an 11 m/s
  headwind needs; a cruise-speed cap, which bounds ground speed, not airspeed, so a 5 m/s
  upwind leg in 8 m/s still crashes; and yawing toward the waypoint, which avoids the flip
  but not the sink.
