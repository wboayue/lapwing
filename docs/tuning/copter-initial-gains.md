# Copter initial gains

A new X quad's first stabilizer config, from what can be measured on the bench, before it has
flown: `initial_gains` (core's `tuning::initial::estimate`). The gains are a start that hovers
on the sluggish side, for the first flight and the autotune after it, not a tune. Method and
evidence: [architecture](../architecture/autotune.md#initial-gains).

## Order

1. Measure the inputs (below) and write them to an airframe file, e.g.
   [`airframes/quail-x4.json`](../../airframes/quail-x4.json).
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
| Inertia | `--inertia-kgm2 roll,pitch,yaw` | Bifilar pendulum | the ring model: half the mass on the motor ring (ArduPilot SITL's) |
| Yaw torque per thrust | `--yaw-torque-per-thrust-m` | Torque over thrust on the stand | 0.016 m per 5 inches of prop |

`--loop-hz` (250), `--assumed-latency-s` (0.015), `--gain-back-off` (1), `--thrust-factor` and
`--yaw-ratio` (the mixer's defaults), and `--gyro-cutoff-hz` (from the prop) set the design;
each flag also reads as its file key, and a flag wins over the file.

## Knobs

- **Assumed latency** (`assumed_latency_s`, 15 ms): delay the design allows past one tick,
  rounded up to whole ticks, at most 9 ticks (36 ms at 250 Hz: with the loop's own tick, the
  longest delay the autotune's fit tries). Higher: lower rate P and D, a slower first hover, more room for a
  build that answers later than its motors. On the sim, with 10 ms more delay there than assumed,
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

## Worked example: Quail X4

[`airframes/quail-x4.json`](../../airframes/quail-x4.json): 1.473 kg, 500 mm, thrust-to-weight
2.96, thrust exponent 1.5, 60 ms motor lag, 10-inch props (RealFlight's `.RFX` and liftoff
captures). `--explain` reads hover command 0.485, hover thrust 0.396, ring inertia 0.0230
kg·m² (roll), 34.3 rad/s² per unit roll moment, five ticks of delay, a 42 Hz gyro low-pass,
then rate P 0.566, I 0.113, D 0.0339; yaw rate P 0.751; angle P 9.0; heading P 2.68. Its
golden params are [`airframes/quail-x4.params.json`](../../airframes/quail-x4.params.json).
