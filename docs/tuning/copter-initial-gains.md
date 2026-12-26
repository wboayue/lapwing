# Copter initial gains

A new X quad's first stabilizer config, from what can be measured on the bench, before it has
flown: `initial_gains` (core's `tuning::initial::estimate`). The gains are a start that hovers
on the sluggish side, for the first flight and the autotune after it, not a tune. Method and
evidence: [architecture](../architecture/autotune.md#initial-gains).

## Order

1. Measure the inputs (below), inertia included, and write them to an airframe file, e.g.
   [`airframes/quail-x4.json`](../../airframes/quail-x4.json). That file still lacks the
   Quail's inertia and yaw torque, so the tool refuses it until they're measured
   ([#994](https://github.com/wboayue/lapwing/issues/994)).
2. Print the estimate and read its steps:
   `cargo run --bin initial_gains -- --airframe airframes/<name>.json --explain`.
3. Load it on the flight controller, disarmed, through a running pilot:
   ```bash
   cargo run --bin initial_gains -- --airframe airframes/<name>.json --format params > gains.json
   curl -s --data-binary @gains.json 'http://127.0.0.1:14580/params?require=disarmed'
   just fc-diag params-save
   ```
   Or paste `--format rust`'s snippet into the airframe's `airframes.rs` entry.
4. Hover it, then run the autotune ([`docs/architecture/autotune.md`](../architecture/autotune.md#autotune)),
   which tunes from these gains.

## Inputs

| Input | Flag / file key | How to measure | Without it |
|---|---|---|---|
| Mass | `--mass-kg`, `mass_kg` | Scale, battery in | required |
| Motor to motor | `--diagonal-m`, `diagonal_m` | Across the diagonal, motor shaft to shaft | required |
| Thrust | `--max-thrust-n` (one motor, N) or `--thrust-to-weight` | Thrust stand at full command, or the maker's table | required (one of them) |
| Thrust exponent | `--thrust-exponent`, `thrust_exponent` | Thrust at two commands: n = ln(T₁/T₂)/ln(c₁/c₂) | 2 (thrust ∝ prop speed²) |
| Motor lag | `--motor-time-constant-s` | Time to 63% of a thrust step on the stand | required |
| Prop diameter | `--prop-diameter-m` | The prop | required |
| Inertia | `--inertia-kgm2 roll,pitch,yaw` | [Measuring inertia](#measuring-inertia) | required |
| Yaw torque per thrust | `--yaw-torque-per-thrust-m` | A thrust stand's torque over its thrust near the hover, or the prop maker's torque and thrust tables at hover speed | required |

Inertia and yaw torque have no stand-in. Estimated from size, the inertia misses by up to
3×: the ring model (half the mass on the motor ring) reads the sim's `quad_x` at 0.39× its
inertia, over-predicting its acceleration 2.6× and putting its rate P at 0.12× its tune, and the Alia 250's yaw at 3.1×, which puts its
yaw rate P 3.4× high and clips its yaw steps. A better size-based model is
[#995](https://github.com/wboayue/lapwing/issues/995).

`--loop-hz` (250), `--assumed-latency-s` (0.015), `--gain-back-off` (1), `--thrust-factor` and
`--yaw-ratio` (the mixer's defaults), and `--gyro-cutoff-hz` (from the prop) set the design;
each flag also reads as its file key, and a flag wins over the file.

## Measuring inertia

Each axis's principal inertia, in kg·m², about the center of mass, the frame as it flies
(battery, props, camera on).

- **Bifilar pendulum** (one axis at a time): hang the frame level from two parallel wires
  of length `L`, a distance `D` apart and equidistant from the center of mass, with the axis
  being measured vertical. Twist it a few degrees and let it swing; time 10 or more periods for
  the period `T`. Then `I = m · g · D² · T² / (16 π² · L)`, mass `m` in kg, lengths in m,
  `g` 9.81 m/s². Hang it nose-down for roll, on its side for pitch, and flat for yaw. The
  formula and its errors (swing angle, wire stretch, the air the frame moves) are in Jardin
  and Mueller, "Optimized Measurements of Unmanned-Air-Vehicle Mass Moment of Inertia with a
  Bifilar Pendulum", *Journal of Aircraft* 46(3), 2009.
- **CAD mass properties:** a model with every part at its measured mass (motors, ESCs,
  battery, props, flight controller, wiring) gives the principal inertias about the center
  of mass. Check its total mass against the scale.

## Knobs

- **Assumed latency** (`assumed_latency_s`, 15 ms): delay the design allows past one tick,
  rounded up to whole ticks, at most 36 ms or 9 ticks, whichever is longer (at 250 Hz both, with
  the loop's own tick the longest delay the autotune's fit tries; at 1000 Hz, 36 ticks). Past
  that bound the tool exits 1 giving the latency and the bound in seconds and ticks. The loop
  rate (`--loop-hz`) is at most 1000 Hz, the board's configured gyro rate (a faster board raises it); past it the tool exits 2. Higher: lower rate P
  and D, a slower first hover, more room for a build that answers later than its motors. On the sim, with 10 ms more delay there than assumed,
  0 ms misses a band on all five copters (four overshoot), 10 ms clips `quad_x`'s heading,
  and 15 ms meets the spec on all of them but the Alia 250's yaw
  ([#980](https://github.com/wboayue/lapwing/issues/980)).
- **Gain back-off** (`gain_back_off`, 1): a share of the designed rate P and D kept. The
  latency is the margin to turn first; at 0.5 the Alia 250's angle loop finds no design.
- **Gyro low-pass** (`gyro_cutoff_hz`): from prop size as Mission Planner's initial
  parameters set `INS_GYRO_FILTER` (`ConfigInitialParams`): 75 Hz on 5-inch props, 42 Hz on
  10-inch, at least 20 Hz. On props under about 2.7 inches the rule gives 125 Hz or more, at
  or past half a 250 Hz loop's rate, which the gyro filter flies as no low-pass at all: give
  such a frame `--gyro-cutoff-hz`. There's no D-term cutoff to set: Lapwing has no separate D-term
  filter, and rate D acts on the gyro-filtered rate, so this low-pass filters both.

## Symptoms

- `inertia_kgm2 is required` or `yaw_torque_per_thrust_m is required` (exit 2): measure it
  (above); the tool takes no size-based stand-in.
- The estimate refuses (exit 1) with `no headroom`: the thrust-to-weight is too low for the
  mixer's thrust factor to hover with moment left.
- `no design for the <loop> loop: <why>` (exit 1, after `initial_gains: no estimate:`), the
  loop by its autotune name (`RollRate`, `Roll`, `Heading`, ...): the motor lag, the assumed
  latency, or the back-off leaves that loop no design at its phase margin (at a back-off of
  0.5 the Alia 250's roll angle loop finds none). Measure the lag again, or lower the latency
  or raise the back-off.
- Sluggish but steady: expected. Autotune next.
- A large copter (motor lag 0.1 s or more) gets no rate D or I and no angle D, as the
  autotune's large-copter plan tunes it; its yaw may clip
  ([#980](https://github.com/wboayue/lapwing/issues/980)).

## Worked example: Quail X4 on the sim's inertia

The real Quail X4's inertia and yaw torque await a measurement
([#994](https://github.com/wboayue/lapwing/issues/994)).
[`airframes/test/sim-quail-x4.json`](../../airframes/test/sim-quail-x4.json) is a test input:
the Quail's bench inputs from `airframes/quail-x4.json` (1.473 kg, 500 mm, thrust-to-weight
2.96, thrust exponent 1.5, 60 ms motor lag, 10-inch props) plus the sim model's inertia (0.0283
kg·m² roll and pitch, 0.0566 yaw) and yaw torque (0.032 m). Those two aren't measurements.
`--explain` reads:
- hover command 0.485 and hover thrust 0.396;
- 27.9 rad/s² per unit roll moment and 6.31 of yaw;
- five ticks of delay and a 42 Hz gyro low-pass;
- rate P 0.696, I 0.139, D 0.0417; yaw rate P 0.925; angle P 9.0; heading P 2.68.

Its golden params are
[`airframes/test/sim-quail-x4.params.json`](../../airframes/test/sim-quail-x4.params.json).
