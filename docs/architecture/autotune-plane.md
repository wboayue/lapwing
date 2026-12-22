Part of the [architecture overview](../../architecture.md).

## Plane autotune

* **Plane side** (`PlaneAutotune`): probes on the plane's roll and pitch rate and angle loops,
  within a `PlaneEnvelope` (bank, pitch, rate, sink, and an airspeed band from 0.9 × the
  stabilizer's minimum to its maximum). A breach puts the committed gains back; the host then
  recovers (`PlaneTuneHold::recover`): a VTOL hovers on its rotors, the airplane flies wings
  level.
  * **The hold** (`PlaneTuneHold`): probes fly in attitude hold, as a pilot flies
    ArduPilot's AUTOTUNE in FBWA, the pitch trimmed slowly toward trim airspeed and the thrust
    toward the starting height: without the pitch trim the airplane slowed past its minimum
    within a few steps, and steps from a line held by the energy control disagreed with the
    spec on pitch, since the control answers a pitch step with its own (#533); without the
    thrust trim the Alia 250 sank 0.2 m/s and left the envelope within 3 minutes (#534).
    Between probes, past a radius and flying away, the hold turns back toward its start until
    it heads there or has turned around (a start inside the turn's circle stays abeam), and
    the host holds probes off meanwhile (`Supervisor::set_maneuvering`), so no step starts
    mid-turn.
  * **The settle** waits for the airspeed too (`AirspeedSettle`): within 1 m/s of trim and
    changing by under 0.2 m/s² (low-passed over 1 s) for the settle's hold. A wing in an
    attitude hold rides its [phugoid](../../docs/glossary.md) with its attitude and rates still,
    and steps started on its swing (±1.7 m/s on the airplane) read 0–2% overshoot where the
    same gains overshot 4–5% from steady flight: the check passed gains the spec failed, and
    the Alia's pitch missed on every row until the settle waited (#534). It waits up to 40 s
    (`PLANE_SETTLE_TIMEOUT_S`): below its start height after a pitch step's dive, the hold's
    thrust trim keeps the wing fast, out of the band, until it is back at about that height.
    The sim's eXplora came back 22 s after a 10 m dive; RealFlight's dived 14 m and, when the
    20 s settle ran out, was still 3–3.5 m low and 0.4–0.5 m/s fast, so its step test failed `NotSettled` after
    every design (#945). Rejected, though each settled
    the sim's dive in about 4 s: a weaker thrust trim (0.005 per m) or a stronger pitch trim
    (2° per m/s) change the hold every plane flies, which #533 and #534 set; a 5° pitch step
    only for the eXplora leaves the next wing to fail the same way.
  * **Steps** (`StepTestPlan::plane`): rate steps 8°/s for 1 s (8° of rotation), attitude
    steps 30° of bank and 10° of pitch, each capped at the stabilizer's limit, since the probe
    replaces the saturated setpoint (the Alia 250's 20° bank limit). Only the surfaces at full
    throw count as a clip: an angle step's rate target at the attitude rate limit is part of
    the loop it measures. The pitch step holds 4 s, or only as long as a dive at its angle
    takes to gain the room between trim and maximum airspeed on gravity alone (the drag the
    speed adds is the margin): RealFlight's Titan Cobra has 4 m/s of room, its 4 s nose-down
    steps came within 0.1–0.5 m/s of the maximum, and one started high in the settle band
    passed it (#787). Rejected: a smaller step (8° on the sim peaked 0.6–0.9 m/s under the
    maximum, the cut 1.2–1.5, and its numbers stop comparing with 10° steps'); a tighter
    airspeed settle (at 0.5 m/s the sim's hold never settled); a wider envelope (flies past
    the airframe's maximum). The design's verify steps are the step test's, cut the same way
    (#799); its model still steps the full 4 s, since the design searches from its slowest
    time constant (1.5 s), whose step settles only after about 3.5 s: on a window cut to the
    room no model passes there, and every design failed `NoWingDesign`. A verify window
    judges time constants up to about a 2.6th of it (a first-order step ends within the
    pair's 0.075 shortfall allowance after 2.6 of them): 0.9 s on the Cobra, which designs
    0.226 s; a slower candidate would read as held short and get more I. Rejected: a design
    whose slowest time constant fits the cut window (on the sim it passed, but designed
    other gains than the 4 s verify, and the range is the design's, not the airframe's); a
    3 s verify (sim peaks 0.39–1.32 m/s under the maximum, against the cut's 1.15–1.77).
* **Plane method** (`PlaneMethod::Design`, `StagePlan::plane_design`): each axis is fitted
  to a physical model in flight, its gains designed on the model, and the result checked on
  attitude steps. Each method in the comparison excited the aircraft itself, with no pilot
  (#533).
  * **Model** (`WingIdentifyProbe`, `WingModel`): the identification's square wave on the
    rate setpoint, 6 s, fitted to how the surfaces turn the aircraft: a roll rate dies away
    against the wing's damping, and a pitch rate also meets its
    [stiffness](../../docs/glossary.md), which grows with the angle of attack α, and a roll
    rate its [roll-in](../../docs/glossary.md), which grows with the bank φ. The fit is: rate
    acceleration = stiffness × α + roll-in × φ + damping × rate + control × moment, the moment
    through a fitted surface lag and delay, every second tick (9 KB); φ is the roll rate summed
    over the window, through a fitted roll-in lag. FF is damping over control: the moment that holds
    a rate on a wing with no roll-in. Without φ the fit lays the roll-in on the damping and control:
    the sim quadplane at four and six times its yaw-rate roll moment read damping 7.4 and 6.9/s
    against 7.7 and 7.6/s with it, FF within 2% of the model's either way (#640). The square wave's
    banks are short, so a roll-in on φ itself reads only what builds at once: the sim and X-Plane
    Alias, which hold opposite aileron in a steady bank, fit −1.2 and −1.3 to −3.7/s². A wing that
    skids in its turns (it yaws faster than its flight path turns) rolls further in as the sideslip
    builds: the sim eXplora fitted 3.3/s² on φ itself and its model ended 8°/s rate steps at 1.05
    where it flew 1.105–1.147, needing 6–7.5/s², and at a steady 30° bank it holds 7/s² worth of
    opposite aileron. So a roll-in above 0 is refitted on φ through each lag of a grid (0–0.6 s),
    and the lag kept if the roll-in through it stays above 0 and it lowers the simulated rate's
    residual 5% below φ's: the eXplora fits 8.6–16.5/s² over 0.3–0.4 s (11–29% lower), and its
    designed gains fly the steps 1.026–1.029 against the model's 1.032–1.052. On noise a lag wins by
    a little: RealFlight's Titan Cobra's 0.1 s by 0.5%, the sim Alia's 0.6 s at roll rate I 3 by
    3.8%, which slowed its roll design to τ 1.5 s. Other forms the sim's steps were fitted with: a
    roll-in on the measured yaw rate replayed the flown steps no better than φ through a lag, and
    the design's model would need the yaw's response to fly it; a longer washout on the square wave
    (up to 2 s) raised the roll-in on φ only to 4.3/s²; a second term on φ's integral fit the
    identify window and missed the steps (#769). α is the pitch less the climb angle through the air
    (climb over airspeed): from the ground track, an 8 m/s crosswind halved the eXplora's ground
    speed against its airspeed, its fit lost the stiffness, and all its wind rows failed (#534). A
    stiff wing's α follows its rate, so stiffness and damping trade off in the fit with little
    change in its response. A fit without α (roll) is refined to the rate itself, simulated from the
    moments at the fitted lag and delay: X-Plane's noisy rate biased the fit on its change, and the
    Alia's three recorded roll windows read FF 2.09–3.12, against 2.80–3.17 refined. Picking the lag
    by the simulated rate tightened them to 2.94–3.17 but took the sim eXplora's damping from 22 to
    52/s, a 20 ms lag on 4 ms servos. The copter fit's answer to a noisy rate, both sides integrated
    (`fit_integrated`), read them 2.62–3.21, one window's damping and control a third of the others'
    (#694).
  * **Design** (`WingDesign`): the spec's attitude step flown on the fitted model, a candidate
    passing when it overshoots by no more than 5%, settles, rises within 2.2τ, and clips no
    longer than a step may. On a wing that rolls into its turns (roll-in above 0), FF is lowered
    for each P and I until the model's 8°/s rate step (the step test's) ends no more than 5%
    past its target, and a candidate whose step ends further past even so fails: the bank a
    held rate builds rolls the wing further in, which FF at damping over control doesn't hold
    against. On it the sim quadplane at four to six times its yaw-rate roll moment ended 8°/s
    steps 1.15–1.33, and RealFlight's Titan Cobra 1.25–1.27; with it the sim's end 1.04–1.07
    from its own gains, a third, and three times them. Trimming FF on the model after the design
    held the rate step but overshot 30° steps 0.07–0.27 at the I the design had picked; trimming
    it on flown rate steps needed two to five trims and overshot the same way; a higher P
    held the step only past P 1 and clipped the attitude steps (#640). A negative roll-in (a
    wing that rolls out) is designed as none. RealFlight's Titan Cobra fits 8.1/s² and designs
    roll P 0.482, I 5.01, FF 0: at that I the I alone ends the model's step at 1.053, and FF
    across its range (0 to 0.59) moves it only to 1.057, so the trim sits at its floor and the
    P and I hold the rate. Flown, its 8°/s steps end 1.00–1.02 and its 30° steps overshoot
    0.04, where the design's FF of damping over control ran the steps 1.27 (#640). Over five
    runs (roll-in 6.9–8.4/s² on the three that completed; 7.4 and 13.5 on two whose pitch
    stage failed, the 13.5 on a run that skipped 938 ticks) the roll design put P and I in
    three cells (0.482/5.01, 0.482/2.51, 0.29/5.01), and FF at 0–0.18. On each completed run's
    own gains the 8°/s steps ended 1.00–1.05 (#768). τ is bisected to the quickest at which some P and I on a 16 × 12
    grid pass, raised 15%, and the passing cell deepest inside what passes taken, its depth
    along P plus its depth along I. A depth that needs every direction at once tied along the
    X-Plane Alia's roll, which passes P 0.005–2.21 in two or three I cells, and took the
    band's first cell: P 0.005 to 0.482 over fits 10% apart, against 0.038 to 0.105 counted
    per axis (#694). The moment is held 20% short of full throw, and I must hold the fit's
    trim within half the integral limit (the airplane's pitch at I 0.25 couldn't, sat 1.75°
    off its hold, and its stage timed out settling). About 1,350 candidates, four per update.
    A stiff axis fitted with damping at or below 0 is designed undamped, with no FF: the trade-off in the fit carries a
    barely damped pitch past 0 under a high P (the sim eXplora's from 1.63/s at P 0.008 to
    −0.62/s at 0.24; RealFlight's from ×3 gains to −7.6/s), and the design on the floored model
    meets the spec from ×3 to ×5 gains on the sim and from ×3 in RealFlight. Identifying on
    lowered gains was rejected: the bias is already there at the eXplora's own gains, and a
    probe can't tell a start is too high (#618).
  * **Check:** attitude pairs on the candidate, each step held on it first so the rate loop's
    integral holds what it needs (from ×3 gains the committed loop's I term, carried over,
    slowed every second step 3.6 s against 1.1 s). A step passes on a rise up to 10% past
    the design's 2.2τ, a first order's own rise: a rate loop's lag in flight adds to it, and
    at the bare limit the X-Plane Alia's pitch failed pairs at 2.21τ, 2.36τ, and 2.22τ while P
    went from 0.8 to 3.66 and the rise didn't change (#694). A sag raises I by half, a slow
    rise P a grid step (a slower τ rose slower still: 2.0τ to 3.5τ from 0.56 to 0.85 s), an
    overshoot or clip τ by 15%; eight pairs, then the stage fails. Each nudged candidate takes
    the FF for its P and I as the design does. An overshoot that keeps
    more than half of itself to the step's end holds past the target rather than swinging past it, and
    raises I: a wing that rolls into its turns needs a steady aileron in a bank
    the fit from level flight doesn't see, and a slower τ only widens the error that holds it
    (RealFlight's Titan Cobra ended 30° steps 1.09–1.13 past; the sim quadplane at four times
    its yaw-rate roll moment, 1.09, tunes in three pairs). An overshoot that swings back but
    still ends more than half the limit past is part of each, and raises I and τ together: τ
    alone took the swing out and left the offset (the Cobra at 14 m/s, 1.02–1.04; the sim at six
    times, 1.03, #635). Holding or ending past doubles I where a sag raises it by half: the
    offset is a moment only I supplies, and at a sag's rate the X-Plane Alia 250's I climbed
    from 0.01 to 0.85 through all eight pairs and its 20° steps still ended 1.09–1.22 past;
    the sim Alia, its yaw-rate roll moment fitted to X-Plane's held aileron (#458), tunes from
    every start by the seventh, and at 1.5 doesn't (#537). A pair whose steps end more than
    three quarters of the settle band apart is held off by a steady moment too, and raises I
    by half ahead of a slow rise's P or an overshoot's τ: the sim Alia's nose-down pitch steps
    ended 0.90 against the nose-up's 1.005 and crept in over 3 s whatever P, and raising P on
    them clipped the nose-up steps until all eight pairs ran out; it converges on every
    subject from half the band to the whole (#688). A pair with either step ending more than
    three quarters of the band short of its target raises I the same way, though its steps
    end close: from ×3 gains the sim Alia's first pitch pair ended 0.982 and 0.917, 0.065
    apart, with the nose-up step clipped, and slowing τ and raising P left every later pair
    0.90–0.94 both ways until the eight ran out; whether a pair read as apart or clipped
    turned on the flight state the stage started from, set by its roll rate I. With the
    shortfall it converges from roll I 1.0 to 3.0 at a quarter of the band to nine tenths,
    on the second pair at three quarters, and no other subject's pair is judged differently
    (#698).
  * On the sim it tunes the airplane, the eXplora, the Titan Cobra, and the Alia 250 to the
    plane spec (`tests/common/plane_spec.rs`) from their own gains, a third, and three times
    them: 42–60 s on the airplane and eXplora, 70–90 s on the Cobra, 434–512 s on the Alia,
    whose 567 m turns and 1.5 s roll time constant stretch every settle (#534). Model design
    with a speed term in the fit (from the identification or from held pitch steps) met the
    spec no more often than without (15 and 12 of 32 rows against 12) before the settle and
    α fixes, which brought the plain fit to 24 (#534).
  * Rejected (#533):
    * The copter design search (rate P searched on rate steps). A plane's rate steps bound
      nothing: roll passes at any P until a 30° attitude step clips the surfaces, and pitch
      never reaches 90% because the stiffness holds the rate back. Judged on attitude steps
      instead, it met the spec on 14 rows, but 8 of them only after its pitch search breached
      the envelope and the eXplora recovered to a hover. Its FF, one over the fit's static
      gain, folds the stiffness in (plane pitch 0.60 against 0.46).
    * PX4's design (`fw_autotune_attitude_control`, `pid_design`'s `computePidGmvc`) gives
      rate P 0.14–0.2 on every airframe, since it designs on the model scaled to unit gain
      and applies the gain unscaled. Its attitude rule (60° of error gives full output) sets
      τ at 0.9–1.0 s, which misses rise and settling: 4 rows, though in 11 s.
    * ArduPilot's (`AP_AutoTune`, our own steps for the pilot's) raises P until its output's
      slew rate swings past `RATE_SMAX`, then keeps 35%: still 3–11× the hand tunes, so
      30° roll steps clip. Its `AUTOTUNE_LEVEL` pitch τ (0.75 s) misses rise: 4 rows, 4
      recoveries.
    * A step search from the start meets the spec only from the airframe's own gains (10
      rows).
  * The model holds airspeed constant, so it under-asks for pitch I; the check's I raises
    supply the rest. A full grid of P, I, and τ on the model, about 10⁷ model ticks, takes
    seconds on the host, too long between ticks on a flight controller, so the design bisects
    τ and searches P and I at it (#534).
