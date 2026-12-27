Part of the [architecture overview](../../architecture.md).

## Config Ownership

Controllers hold only state (integral and derivative history); their gains and limits are a
plain `Copy` config passed to every `control` call. Each composite (`CopterStabilizer`,
`CopterGuidance`) owns exactly one config value, which embeds the per-loop configs, and passes
sub-references down each tick; nothing below it holds a copy.

```text
FlightLoop ──set_guidance_config()───▶ CopterGuidance { config } ───&config.altitude──▶ AltitudeController
                                                                  ──&config.lateral───▶ LateralController
           ──set_stabilizer_config()─▶ CopterStabilizer { config } ─&config.body_rate─▶ BodyRateController (…)
```

The one write point is `Configurable::set_config`, which validates before committing;
`FlightLoop::set_guidance_config`/`set_stabilizer_config` forward to it between ticks. Config
access is a separate, opt-in trait rather than part of `Guidance`/`Stabilizer`, so implementors
without config aren't burdened, and `FlightLoop` hands out no `&mut` to its components, so
nothing can run them out of tick order: what callers need between ticks it forwards
(`set_*_config`, and `start_probe`/`probe`/`stop_probe` on a `Tunable` stabilizer). The
contract:

* **Valid on entry.** Each config has `validate()` (composites tag errors with the loop, e.g.
  `body_rate.max_integral`); `new` and `set_config` enforce it. Every PID gain must be
  non-negative and finite: a negative one is positive feedback, and the vehicle flips (#1010).
  Gains have no upper bound: ArduPilot's `ATC_RAT_RLL_P` range (0.01–0.5) is a ground-station
  hint its `GCS_MAVLINK::handle_param_set` doesn't enforce (it refuses only NaN and ±inf), the
  Quail X4's rate P, 0.756 (RealFlight's `airframes::quail_x4`), sits past it, and a stable
  ceiling is a property of each airframe, which autotune's search bounds and design margins
  already hold.
* **Bad config still never panics the tick.** Limits go through `math::clamp_symmetric`, under
  which a negative or NaN limit acts as 0 instead of panicking like `f32::clamp`.
* **Tolerate change between ticks.** The integral is re-clamped to the current `max_integral`
  every tick, so shrinking it self-heals. Filter state needs the same treatment.
* **The lateral integral doesn't wind against the tilt cap.** `CopterGuidance` passes the
  lateral loop the acceleration it last cut to `max_tilt_rad`, and the integral doesn't grow
  along it (ArduPilot's `AC_PID_2D::update_i`). Clamping to `max_integral`
  alone would let a long leg at the tilt limit wind it full and overshoot the waypoint.
* **A leg's drag is fed forward, not integrated.** Under the tilt cap, the lateral integral
  would learn the drag of a leg's speed as a disturbance and, still holding it when the
  vehicle stops, carry it past the waypoint: 1–2.5 m on the sim tailsitters (#609).
  `CopterGuidance` adds the drag its wind config's model puts on the lateral loop's commanded
  velocity past a 0.3 m/s hold band, as through still air, so the integral trims only the wind
  and gusts, as ArduPilot's `AC_PosControl` and PX4's `PositionControl` leave the wind to their
  velocity loops' I terms. The hold's own corrections stay under the band: fed forward, they
  stiffen the hold against the angle loop, as #588 found for a slow angle loop. Rejected:
  freezing or gating the integral in transit (it then can't trim a crosswind, and the leg
  never settles); capping the error it integrates; braking earlier; a shaped position target
  as ArduPilot's `AC_PosControl` and PX4's trajectory use (it removes the target's lag, not the
  drag); the drag at the measured velocity (it feeds the vehicle's own speed back); the drag
  through the estimated wind, which feeds the vehicle's own push back the same way: the
  estimate reads RealFlight's eXplora's elevons pushing it along the belly as wind, and each
  0.2 s update stepped the hover's pitch target up to 4.7° rms, holding a 2.5 Hz pitch cycle
  ([finding](../findings/explora-hover-pitch-cycle.md)). Low-passing that wind over 1–2 s
  ended the cycle on the sim but left the sim tailsitter 0.49–0.68 m off its hold in a steady
  3 m/s wind, past the 0.3 m band (#949).
* **Retuning `i` is bumpless.** The copter rate loop integrates the I term itself, `∫i·e`, in
  moment, and limits it in moment, as ArduPilot's `AC_PID::update_i` and PX4's
  `RateControl::updateIntegral` do: a new `i` changes how fast the term grows, not what it
  holds, and `i = 0` drops it. The other controllers integrate the error, so a new integral
  gain would rescale `i · ∫e` and jump the output; `set_config` rescales each such integral by
  `old_i / new_i` so the term carries over (a hover trim survives a retune). Across a zero gain
  it resets the integral: one accumulated under `i = 0` was never applied. The per-tick
  `max_integral` clamp still applies, so a large cut in `i` can still bump their output.
  The rate loop's limit in moment is what lets a small `i` hold a trim: limited to `i` × 1 rad of
  error, core's default rate gains held 0.03 of moment, and the sim autotune couldn't start
  under a 1 cm CG offset (#374). The attitude, heading, altitude, lateral, and plane rate
  integrals stay in error units, so their I term's ceiling still scales with `i`; no row has
  needed otherwise.
* **Tuning probes are runtime state, not config.** An autotune probe (`Tunable::start_probe`)
  replaces one loop's setpoint inside the tick; it lives next to the controllers'
  state, never in `CopterStabilizerConfig` or its params. Handing the loop back clears its
  derivative history, so the setpoint's jump back doesn't kick it, and keeps its integral; a
  following `set_config` rescales it like any retune. While a step flies a rate loop, the
  angle or heading loop over it holds its integral: the step tilts the vehicle away from that
  loop's setpoint, an error it isn't flying. Clearing the integral instead would drop the trim
  it holds.

### Params

`lapwing::params` is the naming layer for live tuning (e.g. MAVLink `PARAM_SET`): a flat
name → `f32` view over the same configs, not a second store. Each composite config lists its
fields in a `ParamTable` (`STAB_RATE_RLL_P` → `body_rate.roll_gains.p`). Any `Configurable` with a
table gets `Params`, whose `set_param` writes a copy of the config and commits it through
`set_config`, so validation and the integrator policy above apply to a param write too, and an
invalid value leaves the config unchanged. `FlightLoop` combines its guidance's and
stabilizer's params, then its commander's if it has any (`Commander::params`: the link
failsafe's `FS_` params, served through any commander wrapping it), then its vehicle's
(`StateSource::params`: a board's [rotation](#board-rotation)). A hook on the commander,
not a `Params` bound on `FlightLoop`'s commander, keeps every commander without params (a
joystick, a script) usable as it is.

* **Names** fit MAVLink's 16-byte `param_id`: uppercase, component prefix (`STAB_`, `GUID_`, `FS_`, `SENS_`),
  then loop (`RATE_`, `ATT_`, `YAW_`, `ALT_`, `LAT_`). Vector components end in `_X`/`_Y`/`_Z`,
  which can't be confused with a `_P` gain. The full list with units is in the `params`
  rustdoc.
* **Units:** angles and angular rates are degrees and deg/s, as PX4 and ArduPilot expose them,
  converted to the config's radians in the table row, so control code stays SI.
* **Addressing:** params are indexed `0..param_count()` in stable table order, the trait's
  primitive; name lookup, read, write, and visit are default methods over it, so a combined view
  (`FlightLoop`) splits only the index. Indices let the flight controller send a few params per
  tick from a cursor, and the bridge passes them through as MAVLink's `param_index`.
* **Stores or rejects:** a successful write stores the value as given, up to deg ↔ rad rounding.
  Out-of-range values are rejected, never clamped, so a link can confirm a write by echoing it.
* **Over the link:** the commander that decodes a request and the publisher that sends replies
  both run inside the tick, with no `&mut` to guidance or the stabilizer. So two bounded queues
  carry requests to `lapwing_link::params::ParamServer`, polled between ticks (sitl
  `RealTimeRunner::run_with`, or the firmware loop task), and its replies to the publisher.
* **Defaults:** a param's default is its airframe's value: what it held when the flight loop
  was built, before any saved params load over it. The host copies them then
  (`ParamServer::snapshot_defaults`), and every `ParamValue` carries its default, so the bridge
  puts them in QGC's param metadata and resets to them. The flight controller reports them
  because only it knows its airframe (a SITL backend's `airframes`, a board's firmware); the
  board's param store snapshots the same values the same way, so "reset" and "not stored" mean
  one value. Rejected: core `Default` configs, which no airframe flies; a separate listing of
  defaults, a new request and cursor for what fits in a reply's 5 bytes; and a per-airframe
  generator writing metadata files for the bridge to serve, a setup step per airframe that can
  drift from what flies.
* Out of scope: non-`f32` params.

#### Persistence

A board keeps the params a ground station changed across a power cycle (the ARK FPV, #148);
SITL starts from its airframe's values every run. The flight controller holds the mechanism and
the companion the policy, as the [design principles](../../architecture.md#design-principles)
split them:

* **What is stored:** each param whose value differs from the firmware's default, by name, as
  `f32` (`lapwing_drivers::param_image`): at boot the firmware snapshots its defaults, then
  sets each stored name through `set_param`, so validation applies as to a live write. A name
  the build doesn't know is skipped and counted, a value it refuses keeps the default and is
  counted, and a value refused only beside another stored one (a low limit above the old high)
  is tried again until a pass sets none. A param not stored flies its default, so a firmware
  update's new default reaches every param nobody tuned.
* **Where:** two 128 KB flash sectors, each holding at most one record: a 32-byte header
  (magic, format version, sequence, length, payload and header CRC-32) and its payload
  (`lapwing_drivers::flash_store`). A save reads both sectors for the newest valid record,
  erases the other, writes the payload, then the header, and reads the record back, so a power
  cut anywhere leaves the newest record whole in one sector, and the save after it writes past
  that record, never over it. The boot loads the valid record with the higher sequence. That
  logic is `lapwing_drivers::param_store`, host-tested with a power cut at every flash
  operation; a board supplies only the flash (`RecordFlash`). On the ARK FPV the sectors are
  bank 2's 5 and 6, which it erases while running from bank 1 without stalling the loop
  ([finding](../findings/ark-fpv-flash-store.md); `firmware/ark-fpv/src/param_store.rs`).
* **When:** on the companion's request only (`SaveParams`, `EraseParams` over
  [diagnostics](link.md#diagnostics-over-the-link)), refused while armed. Where to write comes
  from the sectors, not from state kept in RAM, so a failed save or erase never leaves the board
  believing a record is where it isn't. QGC has no save action
  and sends only `PARAM_SET`, so the bridge saves after it once the params go quiet
  ([bridge](link.md#the-bridge)).

Rejected: an SD card, which the ARK FPV has, but whose driver and filesystem cost more flash
than the store, and whose card can be missing; storing the configs as postcard structs, which
aren't self-describing, so a field added or moved reads every stored value wrong after an
update, where names survive one; an autosave policy on the flight controller (PX4's
`ParamAutosave`), which keeps timing the companion can own; a log-structured store
(ArduPilot's `AP_FlashStorage`, the `sequential-storage` crate), which writes less per save but
needs compaction and its own recovery for a cut at any point, more code to keep correct for a
few saves a session; and storing every param, which pins the defaults of the build that saved
them.

#### Board rotation

How a board sits in its airframe is a param, `SENS_BOARD_ROT` (#843), not a constant compiled
into the firmware, so a board mounted yawed or upside down to fit a frame flies with no rebuild.
Its codes are PX4's `Rotation` enum, which ArduPilot's `AHRS_ORIENTATION` shares, limited to the
26 right angles: each is a signed permutation of the axes (`lapwing::estimation::mount`'s
`BoardRotation`, an `AxisMap`), applied with no trig.

* **Where:** core's `Mounted` wraps a board's `Sensors` and turns the gyro, the
  accelerometer, and the magnetometer; the barometer and GNSS don't lie along the board. A
  `Sensors` and a `StateSource` serve params through a hook (`Sensors::params`, forwarded by
  `Fused` and `ComposedVehicle`), as a commander does, and `FlightLoop` serves the vehicle's
  last, so adding them moves no other param's index. A simulator's vehicle serves none.
* **Order:** each sensor's mounting on the board (its chip's `AxisMap`, a board fact), then its
  calibration, then the board rotation, as PX4's `calibration::Magnetometer::Correct` takes the
  offset and scale off before rotating. A calibration is fitted in the board's axes, so a new
  rotation doesn't spoil it, and calibrating needs no rotation set first.
* **When:** read once, at the first sample (`FlightLoop::prime`, after the param store loads),
  so a new value flies from the next boot; the value is kept and saved at once. Turning every
  reading mid-flight would read to the estimator as the vehicle turning. PX4 marks
  `SENS_BOARD_ROT` as needing a reboot too, and the bridge tells QGC so (`rebootRequired`).

Rejected: rotating in firmware with per-sensor locks, which puts the logic where no host test
reaches; the 45° steps and arbitrary angles (ArduPilot's `CUST_ROT`), which need trig per
reading and no board here needs; and leveling trims, which go with the accelerometer
calibration (#827).

#### Magnetometer calibration

A board's magnetometer calibration is nine params (#844), not a constant compiled into the
firmware, so a board fitted where it's mounted, near its vehicle's motors and battery leads,
flies its fit with no rebuild. The companion fits it (`fc_diag mag-cal`, `lapwing_tools::mag_fit`)
and applies it (`--apply`); the flight controller only applies the correction.

* **What:** the hard iron, `MAG_HARD_X`/`_Y`/`_Z` in µT (±300), subtracted, as PX4's
  `CAL_MAG0_XOFF` is; the soft iron, a symmetric matrix, `MAG_SOFT_XX`/`_YY`/`_ZZ` (0.5 to 2)
  and `_XY`/`_XZ`/`_YZ` (±0.2), each off-diagonal param setting its mirror too. The ranges are
  narrower than ArduPilot's `CompassCalibrator` takes (0.2 to 5, under 1), and every symmetric
  matrix in them is positive definite, so each of a fit's nine writes is valid beside any other:
  the order they land in can't matter, and no write in between is refused.
* **Where:** in core's `Mounted`, with the board rotation (`MountConfig::mag_calibration`), in the
  order above: the chip's mounting in the board's `Sensors`, then the calibration, then the
  rotation. A board's firmware sets its own fit as the default
  (`lapwing_drivers::boards::ark_fpv::MAG_CALIBRATION`), so the store keeps only a fit that
  differs from it, a ground station's reset restores it, and `fc_diag raw` reports the field in
  the board's axes, before calibration: the axes a fit is in.
* **When:** disarmed only, from the next sample after a write. Each `MAG_` param is
  `Param::disarmed_only`, and `FlightLoop` refuses one while its last tick was armed
  (`ParamError::Armed`; the link echoes the value kept, so QGC shows the write refused): a new
  fit shifts the heading the estimator holds the moment it lands, which in flight reads as the
  vehicle yawing. Disarmed, it flies with no reboot, unlike the rotation: a fit moves a heading
  by degrees, not the whole frame. ArduPilot's `CompassCalibrator` likewise fits and accepts
  only while disarmed. The guard is on the flight controller, so it holds for any writer (QGC,
  `POST /params`, `fc_diag`), not only `mag-cal --apply`'s own `?require=disarmed`.
* **Applying a fit:** `fc_diag mag-cal --apply` refuses one whose field is outside 20–70 µT
  (PX4's `mag_calibrate_all`) or whose residual is over 3.2 µT (ArduPilot's "Relaxed"
  `COMPASS_CAL_FIT`; its default, 1.6 µT, refuses the bare ARK FPV's own fit at 2.67 µT, #837),
  reads the nine params, sets them all while disarmed, compares each echo bit for bit, sets them
  all back on any rejection, and saves.

Rejected: fitting on the flight controller (ArduPilot's `CompassCalibrator`), which spends its
flash and CPU on work the companion does unattended; nine soft-iron params for the full 3×3,
whose asymmetric part no fit gives and whose writes could leave it lopsided between two; and a
reboot to apply, as the rotation needs, which a fit doesn't.
