# Copter initial gains

A new X quad's first stabilizer config, from what can be measured on the bench, before it has
flown: `initial_gains` (core's `tuning::initial::estimate`). The gains are a start that hovers
on the sluggish side, for the first flight and the autotune after it, not a tune. Method and
evidence: [architecture](../architecture/autotune.md#initial-gains).

## Order

1. Measure the inputs (below) with a scale and a ruler, weighing the parts for the inertia,
   and write them to an airframe file, e.g. [`airframes/quail-x4.json`](../../airframes/quail-x4.json).
   Its parts are computed from the model until the Quail is weighed
   ([#994](https://github.com/wboayue/lapwing/issues/994)).
2. Print the estimate and read its steps:
   `cargo run --bin initial_gains -- --airframe airframes/<name>.json --explain`.
3. Load it on the flight controller, disarmed, through a running pilot:
   ```bash
   cargo run --bin initial_gains -- --airframe airframes/<name>.json --format params > gains.json
   curl -s --data-binary @gains.json 'http://127.0.0.1:14580/params?require=disarmed'
   just fc-diag params-save
   ```
   Or paste `--format rust`'s snippet into the airframe's `airframes.rs` entry. The board
   saves only params off its defaults, so after a firmware whose defaults changed, load the
   set again: gains saved when angle D 1.0 was the default fly core's 0.1 after the flash, and
   the Quail's angle P 9.0 at 0.1 overshoots a 5° step by 17% on the sim
   ([#1004](https://github.com/wboayue/lapwing/issues/1004)).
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
| One arm end | `--arm-end-mass-kg`, `arm_end_mass_kg` | A motor, its prop, and its mount on the scale together ([Weighing the parts](#weighing-the-parts)) | required, unless the inertia is measured |
| Battery | `--battery-mass-kg`; `--battery-size-m length,width,height`; `--battery-offset-m` | The pack on the scale; its sides with a ruler, as mounted (length nose to tail); its center's distance above or below the arms, positive either way | required, unless the inertia is measured |
| Inertia | `--inertia-kgm2 roll,pitch,yaw` | A pendulum or CAD ([Measuring inertia](#measuring-inertia)); wins over the parts, which are still checked when given | from the parts |
| Yaw torque per thrust | `--yaw-torque-per-thrust-m` | A thrust stand's torque over its thrust near the hover, or the prop maker's torque and thrust tables at hover speed | from the prop diameter ([below](#yaw-torque-from-prop-size)) |

`--explain` and `--format json` (`sources`) say whether the inertia came from the parts or a
measurement, and the yaw torque from the prop or a measurement.

`--loop-hz` (250), `--assumed-latency-s` (0.015), `--gain-back-off` (1), `--thrust-factor` and
`--yaw-ratio` (the mixer's defaults), `--gyro-cutoff-hz` (from the prop), and
`--yaw-torque-per-diameter` and `--least-yaw-torque-per-diameter` (the prop fit) set the design;
each flag also reads as its file key, and a flag wins over the file.

## Weighing the parts

The tool works the inertia out from two parts on a kitchen scale and a ruler
(`parts_inertia_kgm2`): one arm end and the battery. The whole craft's mass (`mass_kg`) bounds
them: four arm ends and the battery weigh no more than it.

- **Arm end:** a motor, its prop, and the mount that holds it to the arm, weighed together
  (before assembly, or the spares). The model puts four of them at the motors.
- **Battery:** its mass, its three sides as it sits on the frame, and how far its center is
  above or below the arms, a positive distance either way. The model takes it as a solid box
  at that offset; the arms' plane stands in for the center of mass.
- **The rest** of the craft's mass (hub, electronics, tubes, wiring) sits at the center and
  adds nothing.

Each part is a point or a box, so the model leaves out the parts' own extent and reads low:
low inertia is low rate P, the sluggish side. On the Quail X4, against a 34-part sum of its
parts' shapes (the printed parts from their meshes, motors as cylinders, props spinning, the
tubes as rods, the wiring as a hub-sized box; its parts' typical weights in
`quail-x4-model`'s `src/quail_x4.toml`), the model reads 0.891× roll, 0.884× pitch, and 0.983×
yaw ([finding](../findings/quail-x4-parts-inertia.md), with the sum's script). That sum is
the model's basis, not a measurement; a pendulum check on the built Quail is
[#994](https://github.com/wboayue/lapwing/issues/994). The `initial_gains` sim test flies every
sim copter's estimate at those shares and at its true inertia, with the yaw torque from the
prop at both ends of its spread (below), and each meets the step spec and hovers (#995).

Fewer parts read too low. With only the motor and prop at each arm end (no mount), the Quail
reads 0.52–0.65×, and `quad_x`, `racer`, `heavy_quad`, and `quail_x4` miss: heading overshoot,
rate steps that don't settle. The mount, the battery's size and offset are each a few percent
the design needs; the hub's size adds 3–4% and isn't asked for. At D's shares the Quail's rate steps rise in
0.196 s against the 0.20 s spec.

## Yaw torque from prop size

A prop's drag torque over its thrust grows with its diameter: `torque / thrust = k · diameter`,
with `k = CP / (2π · CT)` from a static test's power and thrust coefficients. Fitted to the
static tests in the UIUC Propeller Data Site (Brandt, Deters, Ananda, and Selig, volumes 1–4):
of the 248 static tests read from its 262 files, the 94 props with pitch over diameter 0.3–0.6
(spec2 and spec3 repeats left out), each prop's `k` averaged over the upper half of its tested
speeds: median 0.0618, range 0.0430–0.0910, 90th percentile 0.0720, 95th 0.0773. Pitch moves
it a little (+0.022 per unit of pitch over diameter). The fit, its script, and the 94 props are
in [the finding](../findings/prop-yaw-torque-per-diameter.md). The tool takes the 95th
percentile, 0.0773 (`yaw_torque_per_diameter`), which reads most props' drag high: a low yaw
rate P. The 90th percentile reads the props with the most drag 0.79× and overshoots two sim
copters' yaw rate steps; at 0.0773 (0.85×) they overshoot at most 4.1% against the 5% spec. A
10-inch prop is 0.0196 m.

Against a real prop that is 0.85× (the most drag) to 1.80× (the least). A yaw weaker than
predicted leaves the yaw rate loop slower than designed, around which a heading designed on the
prediction overshoots. So from the prop, heading P is designed on the weakest yaw the spread
allows, the prediction times `least_yaw_torque_per_diameter / yaw_torque_per_diameter`
(0.0430 / 0.0773). Across that spread the small sim copters meet the step spec, their yaw rate
steps rising in 0.676 s at the slowest (Quail X4 at the parts' low end, read 1.80× high; the
spec's 0.2 s is out of reach behind the margin). A measured yaw torque keeps the heading
designed on it. The Alia 250's rotors get no heading design this way: its yaw torque is rotor
drag and toe, which no prop fit covers; give it measured.

## Measuring inertia

Optional: a measurement replaces the parts model. Each axis's principal inertia, in kg·m²,
about the center of mass, the frame as it flies (battery, props, camera on).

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
- **Prop fit** (`yaw_torque_per_diameter`, 0.0773; `least_yaw_torque_per_diameter`, 0.0430):
  the yaw torque per thrust over prop diameter, and the least a prop may have. Higher `k`: lower
  yaw rate P. Lower least: a lower heading P. Used only when the yaw torque isn't given.

## Symptoms

- `the inertia is required` (exit 2): weigh the parts ([above](#weighing-the-parts)) or give a
  measured inertia. `<part> is required`: some parts are given, that one isn't.
- The estimate refuses (exit 1) with `no headroom`: the thrust-to-weight is too low for the
  mixer's thrust factor to hover with moment left.
- `no design for the <loop> loop: <why>` (exit 1, after `initial_gains: no estimate:`), the
  loop by its autotune name (`RollRate`, `Roll`, `Heading`, ...): the motor lag, the assumed
  latency, or the back-off leaves that loop no design at its phase margin (at a back-off of
  0.5 the Alia 250's roll angle loop finds none). Measure the lag again, or lower the latency
  or raise the back-off. `no design for the Heading loop` on a slow frame with the yaw torque
  from the prop: measure the yaw torque.
- Sluggish but steady: expected. Autotune next.
- Rate D cancels the motor lag (D/P = the lag) up to 60 ms of it, the autotune's
  `COPTER_MAX_CANCELLED_LAG_S`: between 60 ms and the large-copter lag, D/P is 60 ms and P
  reaches the margin through the rest.
- A large copter (motor lag 0.1 s or more) gets no rate D or I and no angle D, as the
  autotune's large-copter plan tunes it; its yaw may clip
  ([#980](https://github.com/wboayue/lapwing/issues/980)).

## Worked example: Quail X4

[`airframes/quail-x4.json`](../../airframes/quail-x4.json) holds the Quail's bench inputs
(1.473 kg, 500 mm, thrust-to-weight 2.96, thrust exponent 1.5, 60 ms motor lag, 10-inch props)
and its parts, computed from `quail-x4-model`'s component masses until the build is weighed
([finding](../findings/quail-x4-parts-inertia.md),
[#994](https://github.com/wboayue/lapwing/issues/994)): a 0.1195 kg arm end and a 0.54 kg
battery, 150 × 48 × 38 mm, 31 mm below the arms. `--explain` reads:
- hover command 0.485 and hover thrust 0.396;
- inertia 0.0156 kg·m² roll, 0.0165 pitch, 0.0310 yaw from the parts; yaw torque 0.0196 m from
  the prop;
- 50.5 rad/s² per unit roll moment, 47.8 of pitch, and 7.07 of yaw;
- five ticks of delay and a 42 Hz gyro low-pass;
- rate P 0.384 roll and 0.406 pitch, I 0.0768 and 0.0812, D 0.0230 and 0.0244; yaw rate P
  0.825; angle P 4.90 around core's angle D 0.1; heading P 1.60, designed on the weakest yaw, 3.94 rad/s².

Its golden params are [`airframes/quail-x4.params.json`](../../airframes/quail-x4.params.json).

[`airframes/test/sim-quail-x4.json`](../../airframes/test/sim-quail-x4.json) is a test input:
the same bench inputs with the sim model's inertia (0.0283 kg·m² roll and pitch, 0.0566 yaw) and
yaw torque (0.032 m), which aren't measurements. It gives rate P 0.696, yaw rate P 0.925, and
heading P 2.68
([golden params](../../airframes/test/sim-quail-x4.params.json)).
