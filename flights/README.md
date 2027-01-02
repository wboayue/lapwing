# Flight scripts

Waypoint scripts for scripted simulator flights (`x,y,altitude,cruise_speed`, then optional
`regime`, `heading`, `hold_s`, `maneuver`; format in `lapwing_sitl::commanders::script`). Each
script's header says what it flies and how to run it; this page says which to reach for. How to
fly and judge a run: [`.claude/skills/flight-check`](../.claude/skills/flight-check/SKILL.md).

## Which check for which change

Pick the check that isolates what changed, then fly the integration route once:

| Change | Isolating check | Then |
|---|---|---|
| Copter rate or angle gains (a tune) | `copter-autotune-realflight --stages none --step-test`: no script, each loop stepped alone in hover and scored (overshoot, settling, bounce-back) | `figure_eight.csv` |
| Copter guidance (climb, descent, legs, stops, switches) | `copter_legs.csv` | `figure_eight.csv` |
| Copter heading loop | `heading_steps.csv` | `figure_eight.csv` |
| Copter hover at the ground's height, and a land from it | `ground_level_hover.csv`, `ground_level_fast_leg.csv`, `ground_higher_than_known.csv` | |
| VTOL hover guidance (eXplora) | `explora_legs.csv`, `explora_descent.csv` | `explora_figure_eight.csv` |
| VTOL hover guidance (Titan Cobra) | `cobra_legs.csv`, `cobra_out_back.csv` | |
| Transitions | `explora_transition_lap.csv`, `cobra_transition_lap.csv`, `cobra_canceled_transition.csv`, `alia_transition_lap.csv` | the two-lap `explora_transition.csv` |
| Plane-side gains or guidance | the airframe's `*_plane_tune*.csv` (autotune lead), `alia_steps.csv` | its transition lap |

The integration route flies everything at once, so it says whether the change holds up in a
whole flight and what it costs in lap time, but not which loop or leg made a dip: a waypoint
switch mid-maneuver reads like a loop's fault there. Judge the change on the isolating check.

## Scripts by purpose

**Hover holds** (a single waypoint the follower holds; for probes and manual steps):
`hover.csv` (QuadCopterX, 5 m), `cobra_hover.csv`, `explora_hover.csv`, `alia_hover.csv` (20 m).
`cobra_hover.csv` with `--estimator fusion-nav --gnss-loss-at-s 40` checks a quadplane's land
without a position.

**Copter guidance:** `copter_legs.csv` (one behavior per leg), `heading_steps.csv`,
`ground_level_hover.csv`, `ground_level_fast_leg.csv`, `ground_higher_than_known.csv`.

**Integration:** `figure_eight.csv` (copters; regenerate with `generate_figure_eight`),
`explora_figure_eight.csv` (eXplora in hover).

**VTOL hover:** `explora_legs.csv`, `explora_descent.csv`, `explora_descent_wind.csv`,
`explora_heading_box.csv`, `cobra_legs.csv`, `cobra_out_back.csv`.

**Transitions and plane laps:** `explora_transition.csv`, `explora_transition_lap.csv`,
`explora_back_ramp.csv`, `cobra_transition_lap.csv`, `cobra_canceled_transition.csv`
(two transitions given up part way), `cobra_descent_lap.csv`,
`alia_transition_lap.csv`, `alia_copter_leg_lap.csv`, `alia_descent_lap.csv`,
`alia_climb_lap.csv`, `alia_steps.csv`, `alia_full_power.csv`.

**Plane maneuvers:** `explora_acro.csv` (doublets, a roll, a loop), `explora_rolls.csv`,
`explora_loops.csv`.

**Autotune leads** (fly to where the plane-side autotune's hold takes over):
`explora_plane_tune.csv`, `explora_plane_tune_18.csv`, `cobra_plane_tune.csv`,
`alia_plane_tune.csv`.

**Measurements and estimator checks** (data for a fit or a probe, or the wind estimate's
check): `alia_plane_probe.csv`, `cobra_probe.csv` (surface directions),
`explora_descent_diagonal.csv` and `explora_descent_diagonal_back.csv` (the belly drag in a
sink, belly and back first, on the tilt cap), `explora_span_drag.csv`,
`explora_top_speed.csv` and `cobra_fast_legs.csv` (fast legs, for the airspeed limit),
`explora_wind_cal.csv`, `explora_wind_check.csv`.

**Demonstrations:** `explora_aerobatics.csv` (rolls both ways and loops around the start),
`alia_honolulu_coast.csv`, `alia_vegas_strip.csv` (and `alia_vegas_strip.plan`, the same route as
a QGC mission); `alia_vegas_circuit.plan`, the Alia's mission from KLAS with transitions both ways:
up the Strip at 150 m and 45 m/s on its wing, right behind the High Roller, back down the east side
and across the field, and a hover home (flown whole on the sim in `lapwing-pilot`'s tests); `explora_circuit.plan`, the eXplora's mission in RealFlight, transitions both ways
([how to fly it](../crates/lapwing-sitl-realflight/README.md#a-mission-on-the-explora)).

## Adding a script

Add one when no script isolates the check (flight-check's **Scripted over manual**). Its header
says the airframe, what each leg flies and why, how to run it (`--end`, `--param`), and the issue
behind it; add it to the tables above.
