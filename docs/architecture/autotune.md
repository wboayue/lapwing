Part of the [architecture overview](../../architecture.md).

## Autotune

PID autotune tunes a fresh airframe from a bad or unflyable start without a pilot nursing it.
The copter default (`StagePlan::copter_design_search`) fits each rate axis in hover, designs
its gains from the fit, then searches each loop's gain by steps from the design. Relay
feedback and a search from the start gains were rejected (see the [design search](autotune-design-search.md)).

* **Probe and host** (`tuning::Probe`; `Tunable<L>`, implemented by `CopterStabilizer` for
  its `TunedLoop`s and `PlaneStabilizer` for its `PlaneLoop`s): a probe
  excites and measures one loop *inside* the tick on the fresh estimate, since a between-ticks
  driver would add a tick of delay to what it measures. Each tick the host hands the probe the
  loop's setpoint, error, whether its path clipped last tick, and its axis's body rate and last
  moment command (`LoopSignals`), before the loop's controller runs; the probe answers with the
  setpoint the controller runs on instead (a step, the identification's square wave). Every
  controller keeps running. The host owns the loop and the
  handoff; the probe owns the signal and the measurement. The trait is generic over the loop
  type, so a VTOL stabilizer hosts both sides' probes through one contract
  (`Tunable<TunedLoop>` and `Tunable<PlaneLoop>`). A probe flies only while its side flies
  alone: the other side's setpoint or a transition (a quadplane's blend, a tailsitter's ramp)
  interrupts it, since a handoff isn't a loop to measure.
* **Probe buffer** (`tuning::ProbeBuffer`): an identification records its window (2048 ticks of
  rate, moment, and offset), the least squares' sums it feeds as it records, and the integrated
  fit's scratch of the window's length and its progress, about 37 KB; the wing fit uses a
  prefix of the same rows. No stabilizer holds that memory: whoever wires autotune
  lends one `&'static mut ProbeBuffer` to the `FlightLoop` (`lend_probe_buffer`), which moves it
  into each probe it starts and takes it back when the probe stops (`StoppedProbe`). A stage
  that priming ends keeps it until stopped, so a re-arm can't lose it. One buffer serves a
  VTOL's two sides, which never probe at once; a probe on one side holding it refuses the
  other's (`NoProbeBuffer`), and `Supervisor::start` refuses a run with none free
  (`StartError::NoProbeBuffer`). A board builds it in a slot of its own only once it wires
  autotune: the ARK FPV writes it into uninitialized `init` storage at boot, since
  `ProbeBuffer::new` isn't all zeros and a `static` built from it would keep its 37 KB in flash
  as initialized data; a host leaks a boxed one. `'static` because a probe holds it across ticks inside a stabilizer,
  which has no lifetime to borrow it for. Rejected:
  * the window inline in each stabilizer: 27 KB in every `CopterStabilizer` and
    `PlaneStabilizer` whether or not autotune ever runs, twice in a VTOL, and copied through the
    stack wherever a `FlightLoop` is built by value (the ARK FPV's `init` frame reached 81,920 B,
    #828);
  * building the stabilizer and `FlightLoop` in place with `unsafe` field-by-field constructors,
    which got the same board under 16 KB (12,224 B measured) but put `unsafe` in high-criticality
    code, where a field a constructor misses compiles and is undefined behavior, and still
    carried the 27 KB per stabilizer;
  * a lifetime parameter on the stabilizers borrowing the buffer, which would reach every
    stabilizer, `View`, and `FlightLoop` type for memory only autotune touches.
* **Fit and design cost on a board:** the identification and its design run in the tick, and
  a board's tick can't hold them whole (ARK FPV at 400 MHz:
  [findings](../findings/ark-fpv-autotune-timing.md)). The least squares is fed a tick at a time
  as the window records it (about 15 µs a tick on the M7, derived from the 31 ms an 8 s window
  takes at once) and solved when the excitation ends. A noisy window's integrated fit works through
  `IdentifyConfig::fit_rows_per_tick` rows of the window each `IdentifyProbe::step` once the
  excitation ends, the probe running and offsetting nothing meanwhile (about 5.5 million rows;
  1,400 a tick, about 0.5 ms with the M7's FPU, take 16 s). The check of a quiet window's motor
  lag spends the same budget first (about 160,000 rows on 3 s, 0.45 s, the excitation going on;
  420,000 on 8 s, 1.2 s). An axis with a motor lag over 10 ms takes the longer excitation and the
  integrated fit from about 0.0003 rad/s of gyro noise, so about 21 s more a fit. An angle design walks its 18
  frequency-grid walks `DesignPlan::walks_per_update` at a time, asking to compute again
  (`Action::Compute`), as the plane design spreads its candidates; a rate design is one walk.
  Both budgets default to the whole at once (`None`), so a host or simulator, which fits in
  about 12 ms, flies as before; `StagePlan::spread` sets both on a plan's design stages. Every
  budget fits and designs the same model and gains, bit for bit. Rejected: a lower-priority
  task fitting in the loop's idle time. About 1.7 ms of each 4 ms tick is idle at the armed
  loop's peak (ark-fpv README bench check 12), so it would
  fit the FPU's 1.83 s in about 4.3 s against 16 s, but the window and its fit would leave the
  probe for a board-specific task, the 37 KB buffer shared across priorities under a lock, and
  no host or sim test would fly that handoff; in the tick, every host runs the code the board
  runs. On soft doubles (no `target-cpu`) the fit takes about 26 s even at once, so the FPU,
  not the spread, makes it fit (#306): the ARK FPV builds with `-C target-cpu=cortex-m7` and
  flies the copter design search spread to 1,400 rows a tick and one walk an update (ark-fpv
  README, **Autotune**).
* **Step response** (`tuning::StepProbe`): holds the setpoint at the starting measurement plus
  the step for a fixed window, so steps compare on equal terms, and reports `StepMetrics`
  normalized to the step (overshoot, 10–90% rise, settling, bounce-back after the peak, final
  value) from the low-passed response, plus the time the loop's path was clipped: a clipped step
  measures the limit, not the loop. A rate step is short, since a held rate tilts the vehicle.
  The rate PID's D acts on the measured rate, so a step doesn't kick the moment; a step test
  still allows a few clipped ticks (`StepTestPlan::max_saturated_s`). `StepSummary` keeps means and
  ranges over steps, and overshoot per direction, whose difference shows a trim or CG offset.
* **Sides** (`Supervisor<K: Side>`): the executor below is one state machine for every set of
  loops; a `Side` names its loops, gains, config, methods, envelope, and procedures.
  `Autotune` is the copter's (`CopterSide`), `PlaneAutotune` the plane's (`PlaneSide`). A
  stabilizer whose config holds a side's (`SideConfig`: a VTOL's two) is tuned through it, the
  rest of its config untouched. Rejected: a separate plane supervisor, which would repeat the
  settle, probe, candidate, stall, and recovery logic (about 600 lines) and let the two drift
  on the subtle rules (a breach after a freeze, stale states).
* **Procedures and executor** (`tuning::autotune`, between ticks): each stage's `Method`
  (`StepTest`, `Search`, `Design`) becomes a procedure, a pure state machine fed the stage's start
  and each probe's `Measurement` (or abort), which answers "run this probe" (optionally on
  candidate gains), "finish with these gains", or "fail". It never touches the flight loop, so its
  decisions are tested by feeding it inputs. `Autotune` executes it: it settles before each
  probe, runs it, guards the envelope, and commits. A step clipped too long, or one during which
  the host froze (`Autotune::note_stall`; sitl's `HostTiming` reads a tick past its
  `FREEZE_GAP` after the last as one), runs again, within a budget of steps in a row (3 clipped, 10 stalled, the stall budget a
  plane design's fits and verify steps share, #777);
  so does a frozen probe's abort, and for `Envelope::recovery_s` after a freeze breaches don't
  count: the vehicle moved while the host saw nothing (RealFlight returned one state for
  0.47 s and the vehicle came back at −19° pitch, #524). A freeze while an identification
  fits its recorded window over ticks (`fit_rows_per_tick`) doesn't mark it: the window was
  recorded before it, and a 16 s board fit would otherwise lose a timely window to any overrun.
  The ARK FPV calls `note_stall` on every tick it drops to an overrun (decided for #306: a
  dropped tick is one the probe never saw, the plain reading of a freeze; the cost is that one
  slip excuses breaches for `recovery_s`). The runner's resyncs
  (`RunStats::skipped_ticks`) aren't freezes: at about 223 Hz it falls 100 ms behind every few
  seconds with no tick late by much. While the host runs slow for a stretch
  (`Autotune::set_host_slow`, e.g. sitl's `RunStats::host_slow`), the running probe stops at
  once and counts as stalled, and settling waits without timing out: on the nominal `dt` a step
  held for its ticks at half rate tilts twice as far (on the simulator's clock, its `dt`s catch
  up only over the next second), and RealFlight's slow stretches outlast the settle timeout
  (#438). A design stage's fit and hold keep running
  through a slow stretch: RealFlight's slow stretches at 222–225 Hz left 1.1–3.3 s between them, too short
  for a settle and a 3 s fit, and a fit with the physics 12% ahead of the ticks designs rate P
  5–13% lower on the sim, which the search climbs from (#524). While the vehicle's state is
  stale (`Autotune::set_state_stale`: a simulator link down awaiting a reconnect, the state
  held while the vehicle flies on unseen), every tick is a freeze: any running probe, fit
  included, stops as stalled, settles and holds wait, and the jump when the state clears is
  excused for `Envelope::recovery_s` from there. Past `Envelope::max_stale_s` (2 s) the stage
  fails `HostFault`: RealFlight's reconnects come 0.5, 1.5, and 3.5 s into an outage, and a
  QuadCopterX unseen for 3.5 s mid-step rolled over on the link's last inputs (#309). Stale
  time sums the nominal `dt`, so a reconnect attempt that blocks its tick (up to the 250 ms
  connect timeout) reads short. The core gets only the verdicts (stalled, slow, stale), so it
  stays clock-free. Candidate gains go in once
  the vehicle has settled on the committed gains and come out when the probe ends, so a
  candidate flies only its step.
* **Gain search** (`Method::Search`): the largest gain of one term whose step pairs meet a
  criterion, assuming the response worsens as the gain grows. A baseline on the start gains, then a
  bracket (`×1.3` per pair) and bisection to 10%, each point one `±` pair judged on its means
  (trim doesn't bias it). The result, backed off 10% (as ArduPilot does), is verified with fresh
  pairs and kept only if it flies no worse than the baseline (`Acceptance`), when the baseline
  met the criterion; otherwise it need only meet the criterion. A result below its start (the
  start backed off) may settle slower by start ÷ result, and a verify that flies worse is
  judged again against the start flown right after it, since under a trim the steps before a
  step change how it flies
  ([design search](autotune-design-search.md#search), #761). A too-high start fails the
  criterion yet settles fast, overshooting within the settle band, so holding the result to
  it would keep the high gain (#361). A result that misses the criterion too is still kept if
  it misses by no more than that start, on each metric the criterion reads (overshoot,
  bounce-back, and for an angle loop how far steps end past the step): a verify that just
  misses can still meet the step spec where the failing start doesn't. On a yaw plan at
  40 Hz with 2 pairs under gyro noise, `racer`'s seed 2 verified P 0.61 bouncing back 11%,
  within the spec, against its start's P 1.5 overshooting 15%. Searching on below a failed
  verify met the spec too, but took 20–25 s more, which the ×3 rows (up to 343 s of 350)
  can't spare. No row of the current robustness table reaches the case (#680). A start above the search's maximum isn't flown: it's
  lowered to the maximum and committed at once, so the vehicle settles on it and it stays if
  nothing better passes or the stage fails, since a gain that high can ring once disturbed and
  never settle (#375). A start whose steps keep clipping leaves no baseline rather than ending
  the stage. Each loop's search starts from its design (`SearchPlan::copter`):
  * Rate: D as designed (from a design above the search's `max` it falls with P:
    [weak axis](autotune-design-search.md#search)), P searched on overshoot ≤ 0.05 and
    bounce-back ≤ 0.1 (ArduPilot's default aggressiveness). Rate P has a sharp limit
    (QuadCopterX: P 1.14 flew clean, 1.22 overshot 0.18; #298), so a bracket point passes only on
    two pairs in a row (ArduPilot's `ignore_next`). Above the start
    the candidates' moment demand clips before overshoot binds, so the search allows clipped
    ticks rather than treating clipping as failure.
  * Angle: P searched on overshoot and bounce-back
    ≤ 0.05 (ArduPilot's angle-P limit); bounce-back counts even when a disturbance holds the angle
    short of the step (about 8% on QuadCopterX). Overshoot counts from where each step ends
    (`Criterion::Overshoot::settled_past`), and no step may end past the settle band (0.1),
    so a disturbance holding the angle past the step doesn't count either. ArduPilot judges its
    angle-P peak against the target (`AC_AutoTune_Multi::updating_angle_p_up`). Judged that way,
    every Titan Cobra pitch P from 6.5 down to 1.7 failed: each ended 5–7% past the step without
    ringing (bounce-back 0.00–0.01). The search walked P down to 1.3, the position loop then
    swung pitch ±15°, and the next stage timed out (#564). Rate steps keep judging from the
    step: their 0.25 s window can end mid-rise (yaw rises in about 0.6 s), where the end isn't a
    settled value, and judged from it the sim's yaw search took a P that overshot its 1 s
    test.
  * Yaw rate (`SearchPlan::copter_yaw_rate`) isn't designed: the design's yaw P (5–8 on the
    sim's quads) clipped 0.5 rad/s steps for 44–116 ms, and the search from its D
    (0.22–0.25) left steps short of 90% in the window. It's searched from the start as rate
    is, but on 0.5 rad/s steps with D 0 (ArduPilot's `ATC_RAT_YAW_D` and PX4's
    `MC_YAWRATE_D` default to 0). Prop drag gives a quad little yaw authority, so 1 rad/s
    steps clip at any P that rises within PX4's 0.2 s; on the sim they clipped 4–10× as long
    and settled on lower P. A yaw trim (QuadCopterX hovers on 0.40 of yaw moment, #192) takes
    authority from one direction, so the step against it rises slower and the one with it
    overshoots: the pair's means judge it. QuadCopterX has half `quad_x`'s yaw authority, so
    its steps reach only about half the step in the 0.25 s window and its search stops on
    clipping, not on the criterion; on a sim plant fitted to it (RealFlight's turns and steps
    alike) that bound lands on P 1.11–1.15 from every start, overshooting at most 0.03.
    Longer search windows were rejected: at 1 s a start with I as high as P overshoots on the
    I alone and the search falls to P 0.51 (0.5 s does the same on `heavy_quad`). The yaw
    step test watches 1 s instead (`COPTER_YAW_RATE_TEST_STEP`), so the slow rise and settle
    show (#558).

    The yaw I follows P as on roll and pitch (**Sequence**), at a larger share
    (`YAW_RATE_I_PER_P`, 0.3/s): after liftoff it rebuilds the trim in 4.9 s on the sim's
    QuadCopterX yaw, against 7.3 s at 0.2, at the same tuned P; at 0.4–0.5 the tuned steps
    overshoot past the spec (#558). The yaw integral has its own limit
    (`BodyRateControllerConfig::yaw_max_integral`, 0.5 of moment, ArduPilot's yaw IMAX;
    PX4's 0.3, `MC_YR_INT_LIM`, is short of 0.40); a limit of the I × 1 rad held 0.40 only
    from P 2, and the search kept its start on every 0.40-trim row. Keeping the start's I
    instead was rejected: a high I makes small P overshoot on the I alone, the bracket stops
    there, and the result depends on the start (0.35 against 0.91 on `racer`). A start whose
    I builds the trim slowly fails the same way: `racer`'s own yaw gains (P 1.5, I 0.1)
    settle with part of a 0.40 trim on P, and every lower candidate drifts with the trim
    (#296).
  * D isn't searched the way ArduPilot does (raise D until the response bounces back): with the
    rate I in the loop, overshoot decays without falling back, so bounce-back never bounds D.
  * An envelope breach while a candidate flies fails that candidate, not the run: the committed
    gains go back in and get `Envelope::recovery_s` to recover. A design's next candidate held
    meanwhile waits on them while the vehicle is still outside, then goes in: ending its hold
    on the same excursion judged each candidate in turn, one a tick, and a single excursion
    past the Cobra's maximum airspeed burned all eight verify pairs on the sim (#799). Still
    outside on the committed gains after `recovery_s`, the stage fails on the breach, as in
    every other phase, so the host's breach recovery runs.
* **Sequence:** innermost first, so each stage flies on the gains the earlier ones found. A stage
  tunes only its own terms; the rest keep their gains. No stage searches the rate loops' I,
  which holds trim rather than shaping the response: it follows P, at `RATE_I_PER_P` (0.2/s;
  yaw at a larger share, under *Yaw rate*) of every rate P a copter search or design sets (`SearchPlan::i_per_p`,
  `DesignPlan::rate_i_per_p`; a search's baseline flies the start's I, so from a start off
  the ratio a candidate differs in I as well as P), as ArduPilot's autotune sets I from P
  (`AUTOTUNE_PI_RATIO_FINAL`, 1.0). On the sim robustness table 1.0 failed most rows, 0.1–0.3
  passed every clean and delayed row, and 0.2 the most trim rows; switching between a low I
  during probes and the final I between them (ArduPilot's `AUTOTUNE_PI_RATIO_FOR_TESTING`)
  bumped the I term at each switch and lost the trim rows (#374). The large-aircraft plan keeps
  the start's I: on the Alia (no rate D) it overshot the rate steps by 10%. Heading isn't
  tuned. Before each probe the vehicle must hold level and still (`Envelope::settle`): roll
  and pitch within the tilt of the attitude target guidance holds (`FlightLoop::setpoint`),
  as ArduPilot's level check compares with the desired attitude, a position hold's lean
  included. Measured from level, a hover leaning to hold its position never settles: the
  eXplora in RealFlight leans 3.4° in calm air, its elevons holding pitch in the propwash,
  past the step settle's 2.5° (#539). The vehicle must also stand still over the ground
  (0.2 m/s): our position hold leans further and faster than ArduPilot's (whose lean grows
  0.5° per meter, capped at 10°), and a step started while it leans back toward its position
  measures the return too; under a CG offset the sim `quad_x`'s rate searches kept nothing.
  A lean cap alone (10°) still let those steps start. The envelope still reads tilt from
  level, a safety limit whatever guidance asks. Body rates must be within the settle's rate
  limit, read through the stabilizer's gyro low-pass (raw, the sim's gyro noise held them over the settle, so no stage started; the
  envelope reads the raw rates, so a breach shows on its first tick). The yaw rate counts only
  for yaw rate and heading stages: on `racer` with 25 ms of delay the yaw loop rings at ±0.18
  rad/s on its start gains without tilting the vehicle, which would hold up every roll and
  pitch stage (#518); ArduPilot's level check covers every axis (`AC_AutoTune::currently_level`,
  yaw within `AUTOTUNE_LEVEL_RATE_Y_CD`, 7.5°/s), and widens its limits up to twice as the
  wait grows, which here started about half
  the probes before the vehicle was still and made angle steps clip. An identification that
  can't settle starts at the timeout instead of failing: the fit only gains excitation from
  the ringing. A step can't, so a loop the run hasn't reached yet that rings on its start
  gains would fail the stage; the design search designs every loop before it steps any. A finished stage commits its gains through
  `set_stabilizer_config`.
* **Envelope and outcomes:** tilt, body rate, or altitude loss past the `Envelope` limits, a
  probe abort, or a rate setpoint interrupting an angle stage fails the run, and the config goes
  back to the last kept stage: earlier stages stay, and nothing the failing stage tried
  survives except gains it lowered from above its search's maximum. A design isn't kept until
  its loop's search finishes, so a failure anywhere before then (a design error, a breach on
  the design during its search's baseline) puts that loop's earlier gains back; each other
  stage keeps only its own loop's gains. A search that keeps no result keeps its start only
  if the start's steps met the criterion (and, in a roll or pitch rate search, at least half
  of them rose), else the run's start: a design that never passed
  doesn't outlive its search. A rate search that puts back the run's start puts the angle loop
  over it back too: an angle P designed for the fast rate loop rings on the slow one, and the next
  stage never settles (#1084). No event says so: the rate stage's `StageDone` names only its own
  loop.
  Disarming before completion reverts to the config at start. The caller owns the trigger and the
  logging (`AutotuneEvent`s); the executor has no clock. The envelope and settle read tilt and
  per-axis rates in the frame the probed loops fly (`Tunable::probe_frame`): a `View`'s, so a
  tailsitter hovering nose up reads level and a roll stage waits on view roll (airplane yaw).
  The stabilizer reports its frame rather than the caller passing it to `Autotune`, so the
  two can't disagree: the frame comes from whichever stabilizer hosts the probes.
* **Started from a ground station:** a run needs the vehicle still, which a ground station's
  sticks don't give: QGC's virtual joystick flies attitude and throttle and holds no height.
  `commanders::AutotuneHold` wraps the commander that flies and, while engaged, holds where the
  run started, as ArduPilot's AUTOTUNE mode holds. A disarm, a land, a roll or pitch stick
  past 0.05 (PX4's override, `McAutotuneAttitudeControl::updateStateMachine`), or a lost link
  (the link failsafe's fallback flying, [link.md](link.md#autotune-over-the-link)) hands back, and
  the host reverts a run still in progress (`Supervisor::revert`, the start's config, as a
  disarm before completion does); `tuning::autotune::held` couples the two for any trigger.
  The hold tells the commander under it what it flies (`Commander::flown_instead`), so the
  `EstimatorFailsafe` there judges the hold rather than the pilot's sticks: a hold on a lost
  position lands, on a lost height descends, and that land or descend ends the hold and the
  run. The sticks under a hold never flew and may rest at zero throttle, so such a land or
  descend ends only once they move. ArduPilot's AUTOTUNE flies on level instead when it loses
  its position (`AC_AutoTune::get_poshold_attitude_rad`; `ModeAutoTune::requires_position` is
  false, so `Copter::failsafe_ekf_event` only reports); the hold here always flies a position,
  and the estimator failsafe's response to a position flown without one is a land. Rejected:
  nesting the estimator failsafe outside the hold, which then misses the failsafe's land and
  the outer disarms and stays engaged across them, and the host handing the hold's input in
  each tick, which a host that forgets it compiles without.
  A run that completes or fails keeps the hold engaged until the pilot takes over or a stop,
  as ArduPilot's AUTOTUNE mode holds until a mode change: handing back at the end would put
  the copter on a throttle that may not hold its height. Completion keeps the tuned gains, as both upstreams do by default (PX4's
  `MC_AT_APPLY`, ArduPilot's save on disarm); a stop after it, in the air or landed, reverts
  them. How the link carries it: [link.md](link.md#autotune-over-the-link).
* **Results as data** (sitl's `autotune::results`): a simulator autotune writes each event
  beside its recording as JSON Lines (`<stem>.autotune.jsonl`, a sidecar), ending in the tuned
  gains of every loop on completion, so a tuner takes medians over runs from data, not log
  lines. The file maps each event to its own serializable records instead of deriving serde on
  core's tuning types: most have none, core's serde is the link's wire format, a derived `Stat`
  would write its running sum rather than its mean, and the file's units and rounding are the
  sidecar convention's. On board, the link's `AutotuneReport` carries the results instead
  ([link.md](link.md#autotune-over-the-link)).
* **Robustness:** the claim is that the method, not one tune, transfers to hardware, so the sim
  checks it on a table of plants (airframes × delay, gyro noise, trim moments) from a low and a
  high start, each result held to the published step targets on its own plant
  ([`robustness`](../../crates/lapwing-sim/README.md#closed-loop-tests)). Rows that fail stay
  ignored on the issue blocking them rather than loosening the targets.
* **Initial gains** (`tuning::initial`, the `initial_gains` tool): see [below](#initial-gains).
* **Design search** (`StagePlan::copter_design_search`, the copter default): fit, design,
  then search: [`autotune-design-search.md`](autotune-design-search.md).
* **Plane side** (`PlaneAutotune`) and its design method:
  [`autotune-plane.md`](autotune-plane.md).

## Initial gains

The autotune needs a start that hovers. `tuning::initial::estimate` gives an X quad one from
the bench alone: mass, motor-to-motor diagonal, thrust, thrust exponent, motor lag, prop
size, and weighed parts (or a measured inertia and yaw torque). It works out the model the autotune's fit would
find, then runs the autotune's design on it (`design_rate`, `design_angle_p`), so the start and
the tune share one method and one set of large-copter rules.

* **Model:** around the hover command `(1/thrust_to_weight)^(1/n)`, a unit of moment command
  moves each motor's thrust by the curve's slope times the mixer's headroom; four motors on
  the X arm (`diagonal / (2√2)`) over the inertia give roll and pitch rad/s² per unit moment,
  and the props' drag torque times the mixer's yaw ratio over the yaw inertia gives yaw's. That and
  the motor lag are a `RateModel`. Given each sim copter's inertia and yaw torque, the
  predicted acceleration and lag are within 3.5% of `IdentifyProbe`'s fit (`initial_gains` sim
  test).
* **Inertia from weighed parts:** four arm ends (motor, prop, mount) as points at the motors,
  the battery as a solid box at its offset from the arms, the rest at the center
  (`parts_inertia_kgm2`). It leaves out the parts' own extent, so it reads low, the sluggish
  side: 0.891/0.884/0.983× roll/pitch/yaw on the Quail X4 against a 34-part sum of its parts'
  shapes. A measured inertia (pendulum, CAD) replaces it. The sim test flies every copter at
  those shares and at the truth. Rejected, on the sim's five copters: weighing only motor and
  prop (0.52–0.65×), which overshoots `quad_x`'s, `racer`'s, `heavy_quad`'s, and `quail_x4`'s
  heading and leaves the heavy quad's and Quail's rate steps unsettled; the arm end without the
  battery's size and offset (0.80–0.95×), which misses the Quail's 0.20 s rate rise (0.208 s);
  and a hub box on top (0.92–1.02×), which passes but asks for a size the design doesn't need.
  The ring model (half the mass on the motor ring, ArduPilot SITL's frames) errs both ways: it
  reads `quad_x`'s inertia at 0.39×, its rate P at 0.12× its tune, and the Alia 250's yaw at
  3.1×, its yaw rate P 3.4× its tune. `quad_x`'s inertia is chosen, not buildable (more roll
  inertia than its 1 kg at the motors gives), so it scores the design's tolerance, not a parts
  model.
* **Yaw torque from prop size:** `k · diameter`, `k` 0.0773, the 95th percentile of 94 UIUC
  propDB static tests (median 0.0618, range 0.0430–0.0910,
  [finding](../findings/prop-yaw-torque-per-diameter.md),
  [guide](../tuning/copter-initial-gains.md#yaw-torque-from-prop-size)). Reading high gives a
  low yaw rate P. Against a real prop it reads 0.85–1.80×. Heading P designed on the predicted
  yaw tolerates 1.0–1.2× on the small sim copters: at 0.9× `quad_x`'s heading clips, at 1.3×
  three of the four overshoot (5.3–6.7%), and at 1.4× all four overshoot, by 5.9–8.1% at the
  true inertia and 6.3–8.5% at the parts' low end. Heading P overshoots around a yaw rate loop
  slower than the one it was designed on. So from the prop, heading P is designed on the
  weakest yaw the spread allows (the prediction × 0.0430 / 0.0773): it meets the spec across
  the spread, the yaw rate rising in up to 0.676 s (the Quail at the parts' low end, read
  1.80×). Rejected: the plain heading design (`quad_x`'s heading clips at 0.85×, all four small
  copters' overshoot at 1.80×); `k` 0.0720, the 90th percentile, whose 0.79× read of the props
  with the most drag overshoots `quad_x`'s and `heavy_quad`'s yaw rate steps with 10 ms of delay
  (5.3% and 5.2% against 5%); and `k` 0.0745, which passes at its 0.82× read with 4.7% and
  4.6%, too close to the spec: a read of 0.80× misses. A measured yaw torque keeps the heading on
  the prediction: the weak-yaw design lowers heading P by 40–41% on the small copters. The Alia
  250 gets no heading design from its rotors' size (its yaw is rotor drag and toe); it takes a
  measured one.
* **Margin:** the model leaves out what a real build adds (ESC and gyro latency, a slower
  loop), so the design assumes 15 ms more delay than the tick, rounded up to whole ticks (10 ms
  at 250 Hz sits on an `f32` half-tick edge), at most 36 ms or 9 ticks, whichever is longer:
  at 250 Hz both are the autotune fit's longest delay, and a faster loop keeps the 36 ms, since
  latency is a time, so the default designs at every loop rate up to 1000 Hz, the board's configured
  gyro rate and the fastest the estimate takes (a faster board raises it). More delay lowers the crossover: lower P and D,
  on the sluggish side. At 15 ms every sim copter meets the step spec clean and with 10 ms of
  delay the design didn't model, but the Alia 250's yaw, which clips
  ([#980](https://github.com/wboayue/lapwing/issues/980)); at 0 ms all five miss a band with that
  delay and four overshoot, and at 10 ms `quad_x`'s heading clips. Rate P comes out 0.16–0.31× the
  small copters' autotuned, D at most theirs.
* **Gyro low-pass:** from prop size, as Mission Planner's initial parameters set
  `INS_GYRO_FILTER` (`ConfigInitialParams`, a power law in prop inches, floored at 20 Hz): 75 Hz
  on 5-inch props. Designs at it pass where the sim airframes' own cutoffs did.
* **Failure:** a loop with no design (no crossover, an unstable angle loop) is an error naming
  the loop, not a config.

Rejected, each rerun on the sim's five copters against the `step_response` spec (the sweep:
#406):

* Scaling a reference tune (`quad_x`'s) by the ratio of accelerations: it ignores lag, filter,
  and tick, and fails clean steps on three of the four airframes it scales to (the heavy quad
  overshoots, Quail X4 bounces, clips, and overshoots, the Alia's rate P lands at 28× its tune).
* A closed-form PD for an integrating process with a lag (Skogestad's SIMC): at 10 ms of
  assumed delay the heavy quad and racer pass, but `quad_x`'s yaw overshoots with delay,
  Quail X4 misses the rate rise and its yaw never settles, and the Alia's P lands 9–47× its
  tune and every step clips.
* The design without D: the heavy quad and Quail X4 miss the 0.14 s rate rise (or never
  settle) at every latency and back-off swept, 0–15 ms and 0.6–1.
