//! Checks simulator captures against the `VehicleState` frame contract, offline.
//!
//! Reads a capture (RealFlight: `capture-state-realflight` or `channel-sweep-realflight`;
//! X-Plane, `--sim xplane`: `capture-state-xplane`), converts each sample with the backend's
//! `vehicle_state` (RealFlight with the model's body rotation, `--pitch-deg`; X-Plane through
//! its `LocalOrigin`), and reports, binned by |pitch|:
//!
//! - **Body rates:** `angular_velocity_radps` against the body rate implied by the quaternions
//!   around it, and against the Euler-angle rates. Body rates match the first; if the backend
//!   reported Euler rates, they'd match the second, which differs once pitched.
//! - **Gravity at rest:** on the ground and still, RealFlight's body specific force against the
//!   attitude's "up" (`attitude⁻¹ · (0, 0, −g)` NED, in FRD).
//! - **Velocity:** `velocity_mps` against the change of `position_m` around it; a swapped or
//!   negated axis shows as an error near the speed flown.
//! - **Vertical drift:** over the whole capture, and split at its highest altitude (a climb,
//!   then a descent, for a flight that lands where it took off), the change of altitude
//!   (`position_m.z`) against vertical speed (`velocity_mps.z`) integrated over simulator
//!   time, and the worst 5 s window's altitude rate against its mean vertical speed. The two
//!   agree when vertical speed is altitude's rate; a scaled or biased vertical speed drifts
//!   apart over a flight, which the per-sample velocity check is too noisy to show. Paused rows
//!   add nothing.
//!
//!   X-Plane also shows the change of `local_y`, the flat local frame's height, which parts
//!   from elevation by the earth's curvature; `velocity_mps.z` adds the curvature's rate to
//!   `local_vy`, so its integral follows elevation, not `local_y`. With `wall_s`, the section
//!   shows the integral and window over the host's clock too, and the simulator seconds per
//!   wall second over the slowest and fastest 5 s.
//! - **RealFlight's Euler angles** (RealFlight only) against the quaternion's, both in
//!   RealFlight's frame (before the body rotation) and binned by RealFlight's pitch: they agree
//!   away from ±90° pitch and fall apart near it.
//!
//! ```text
//! cargo run --bin check_frames -- realflight-sweep.csv
//! cargo run --bin check_frames -- --pitch-deg 90 explora.csv  # eXplora: hover-level → nose up
//! cargo run --bin check_frames -- --sim xplane xplane-capture.csv
//! ```

use std::f32::consts::PI;
use std::fs::File;
use std::io::BufReader;
use std::path::PathBuf;

use clap::{Parser, ValueEnum};

use lapwing::nalgebra::UnitQuaternion;
use lapwing::{GRAVITY, Vec3, VehicleState, euler_angles, wrap_angle};
use lapwing_sitl_realflight::capture::{CapturedExchange, read_capture};
use lapwing_sitl_realflight::vehicle_state;
use lapwing_sitl_xplane::{LocalOrigin, XPlaneSample};

/// Longest gap between samples used for a rate, in s: longer ones are stalls.
const MAX_GAP_S: f32 = 0.05;
/// Body rate below which a grounded sample counts as still, in rad/s.
const STILL_RADPS: f32 = 0.05;
/// Span of the vertical drift's sliding windows, in s.
const DRIFT_WINDOW_S: f32 = 5.0;
/// |pitch| bin edges, in degrees.
const PITCH_BINS_DEG: [f32; 4] = [0.0, 60.0, 80.0, 90.01];

/// Which simulator wrote the capture.
#[derive(Clone, Copy, ValueEnum)]
enum Sim {
    Realflight,
    Xplane,
}

/// Check a simulator capture against the frame contract.
#[derive(Parser)]
struct Args {
    /// The capture CSV.
    capture: PathBuf,
    /// The simulator that wrote it.
    #[arg(long, value_enum, default_value_t = Sim::Realflight)]
    sim: Sim,
    /// RealFlight only: the model's body rotation as a pitch, in degrees: the vehicle's pitch
    /// when RealFlight reads level (90 for the eXplora VTOL, whose RealFlight frame is
    /// hover-level).
    #[arg(long, default_value_t = 0.0, allow_negative_numbers = true)]
    pitch_deg: f32,
}

/// One converted sample.
struct Sample {
    t_s: f32,
    state: VehicleState,
    /// RealFlight only: RealFlight's Euler angles in the frame contract's convention (roll,
    /// pitch, heading), and the quaternion's in RealFlight's body frame (before the body
    /// rotation).
    realflight_euler: Option<RealFlightEuler>,
    /// On the ground.
    grounded: bool,
    /// X-Plane only: height in the local frame (`local_y`), m.
    local_up_m: Option<f32>,
    /// X-Plane only: the host's clock when the sample arrived (`wall_s`), s; `None` for a
    /// capture without the column.
    wall_s: Option<f32>,
    /// X-Plane only: paused (the simulator streams frozen values).
    paused: bool,
    /// Body specific force (FRD, m/s²): RealFlight's as reported, turned by the body rotation;
    /// X-Plane's recovered from the converted state.
    specific_force: Vec3,
}

/// RealFlight's own Euler angles and the quaternion's, both in RealFlight's body frame.
struct RealFlightEuler {
    reported: Vec3,
    from_quaternion: Vec3,
}

fn sample(exchange: &CapturedExchange, body_rotation: &UnitQuaternion<f32>) -> Sample {
    let s = &exchange.state;
    let state = vehicle_state(s, body_rotation);
    let unrotated = vehicle_state(s, &UnitQuaternion::identity());
    let f = s.acceleration_body_mps2;
    Sample {
        t_s: s.current_physics_time_s,

        realflight_euler: Some(RealFlightEuler {
            reported: Vec3::new(
                s.roll_deg.to_radians(),
                s.inclination_deg.to_radians(),
                -s.azimuth_deg.to_radians(),
            ),
            from_quaternion: Vec3::new(
                unrotated.roll_rad,
                unrotated.pitch_rad,
                unrotated.heading_rad,
            ),
        }),
        grounded: s.is_touching_ground,
        local_up_m: None,
        wall_s: None,
        paused: false,
        // The report's own: on the ground `state` has no acceleration, whatever this reads.
        specific_force: body_rotation.inverse() * Vec3::new(f.x, f.y, f.z),
        state,
    }
}

/// X-Plane samples converted in order, through one `LocalOrigin` as the backend does, each with
/// its `wall_s` (NaN: none).
fn xplane_samples(rows: &[(XPlaneSample, f32)]) -> Vec<Sample> {
    let mut origin = LocalOrigin::default();
    rows.iter()
        .map(|(s, wall_s)| {
            origin.update(s);
            let state = lapwing_sitl_xplane::vehicle_state(s, origin.offset_m());
            Sample {
                t_s: s.sim_time_s,
                realflight_euler: None,
                grounded: s.on_ground,
                local_up_m: Some(s.local_position_m[1]),
                wall_s: wall_s.is_finite().then_some(*wall_s),
                paused: s.paused,
                specific_force: specific_force(&state),
                state,
            }
        })
        .collect()
}

/// The body specific force (FRD, m/s²) behind `state`'s acceleration: `attitude⁻¹ · (a − g)`,
/// with the acceleration up-positive and gravity NED.
fn specific_force(state: &VehicleState) -> Vec3 {
    let a = state.acceleration_mps2;
    state.attitude.inverse() * Vec3::new(a.x, a.y, -a.z - GRAVITY)
}

/// The body-frame angular velocity that turns `from` into `to` over `dt` seconds (FRD, rad/s):
/// `to = from · exp(ω·dt)`.
fn body_rate(from: &UnitQuaternion<f32>, to: &UnitQuaternion<f32>, dt: f32) -> Vec3 {
    (from.inverse() * to).scaled_axis() / dt
}

/// The rate of the ZYX Euler angles from `from` to `to` over `dt` (roll, pitch, heading), with
/// heading and roll wrapped across ±π.
fn euler_rate(from: &UnitQuaternion<f32>, to: &UnitQuaternion<f32>, dt: f32) -> Vec3 {
    let (r0, p0, h0) = euler_angles(from);
    let (r1, p1, h1) = euler_angles(to);
    Vec3::new(wrap_angle(r1 - r0), p1 - p0, wrap_angle(h1 - h0)) / dt
}

/// The specific force a still vehicle feels, in its body frame (FRD): straight up, `g`.
fn rest_specific_force(attitude: &UnitQuaternion<f32>) -> Vec3 {
    attitude.inverse() * Vec3::new(0.0, 0.0, -GRAVITY)
}

/// Running error statistics for one quantity.
#[derive(Default)]
struct Errors {
    count: usize,
    sum_squares: f32,
    max: f32,
}

impl Errors {
    fn add(&mut self, error: f32) {
        self.count += 1;
        self.sum_squares += error * error;
        self.max = self.max.max(error);
    }

    fn report(&self, unit: &str, scale: f32) -> String {
        if self.count == 0 {
            return "-".to_string();
        }
        let rms = (self.sum_squares / self.count as f32).sqrt();
        format!(
            "rms {:.3} max {:.3} {unit} (n {})",
            rms * scale,
            self.max * scale,
            self.count
        )
    }
}

/// Which |pitch| bin `pitch_rad` falls in.
fn bin(pitch_rad: f32) -> usize {
    let degrees = pitch_rad.abs().to_degrees();
    PITCH_BINS_DEG
        .windows(2)
        .position(|edges| degrees < edges[1])
        .unwrap_or(PITCH_BINS_DEG.len() - 2)
}

/// Errors per |pitch| bin for each check.
#[derive(Default)]
struct Report {
    body: [Errors; 3],
    euler: [Errors; 3],
    gravity: [Errors; 3],
    velocity: [Errors; 3],
    realflight_euler: [Errors; 3],
}

fn check(samples: &[Sample]) -> Report {
    let mut report = Report::default();
    for window in samples.windows(3) {
        let [before, now, after] = window else {
            continue;
        };
        let dt = after.t_s - before.t_s;
        if dt <= 0.0 || dt > 2.0 * MAX_GAP_S {
            continue;
        }
        let at = bin(now.state.pitch_rad);
        let reported = now.state.angular_velocity_radps;
        let body = body_rate(&before.state.attitude, &after.state.attitude, dt);
        let euler = euler_rate(&before.state.attitude, &after.state.attitude, dt);
        report.body[at].add((reported - body).norm());
        report.euler[at].add((reported - euler).norm());
        let moved = (after.state.position_m - before.state.position_m) / dt;
        report.velocity[at].add((now.state.velocity_mps - moved).norm());
    }
    for s in samples {
        let at = bin(s.state.pitch_rad);
        if s.grounded && s.state.angular_velocity_radps.norm() < STILL_RADPS {
            let expected = rest_specific_force(&s.state.attitude);
            report.gravity[at].add(expected.angle(&s.specific_force));
        }
        if let Some(euler) = &s.realflight_euler {
            let difference = (euler.reported - euler.from_quaternion).map(|d| wrap_angle(d).abs());
            report.realflight_euler[bin(euler.from_quaternion.y)].add(difference.max());
        }
    }
    report
}

fn main() {
    let args = Args::parse();
    let file = File::open(&args.capture).expect("failed to open the capture");
    let reader = BufReader::new(file);
    let samples: Vec<Sample> = match args.sim {
        Sim::Realflight => {
            let exchanges = read_capture(reader).expect("failed to read the capture");
            let body_rotation =
                UnitQuaternion::from_euler_angles(0.0, args.pitch_deg.to_radians(), 0.0);
            println!(
                "{}: {} exchanges, body rotation pitch {}°",
                args.capture.display(),
                exchanges.len(),
                args.pitch_deg
            );
            exchanges
                .iter()
                .map(|exchange| sample(exchange, &body_rotation))
                .collect()
        }
        Sim::Xplane => {
            let raw = lapwing_sitl_xplane::capture::read_capture_with(reader, &["wall_s"])
                .expect("failed to read the capture");
            println!("{}: {} samples", args.capture.display(), raw.len());
            let rows: Vec<_> = raw
                .into_iter()
                .map(|(sample, extra)| (sample, extra[0]))
                .collect();
            xplane_samples(&rows)
        }
    };

    let report = check(&samples);
    for (at, edges) in PITCH_BINS_DEG.windows(2).enumerate() {
        println!("|pitch| {:.0}–{:.0}°:", edges[0], edges[1].min(90.0));
        println!(
            "  rate vs quaternion body rate: {}",
            report.body[at].report("rad/s", 1.0)
        );
        println!(
            "  rate vs Euler-angle rate:     {}",
            report.euler[at].report("rad/s", 1.0)
        );
        println!(
            "  gravity at rest (angle):      {}",
            report.gravity[at].report("°", 180.0 / PI)
        );
        println!(
            "  velocity vs position rate:    {}",
            report.velocity[at].report("m/s", 1.0)
        );
        if matches!(args.sim, Sim::Realflight) {
            println!(
                "  RealFlight Euler vs quat (RealFlight |pitch|): {}",
                report.realflight_euler[at].report("°", 180.0 / PI)
            );
        }
    }
    print_drift(&samples);
}

/// Prints the vertical drift section: over the whole capture, and split at its highest
/// altitude, so a flight that lands where it took off still has a climb and a descent to
/// compare.
fn print_drift(samples: &[Sample]) {
    let Some(peak) = highest(samples) else {
        return;
    };
    let spans = [
        ("whole capture", samples),
        ("to the highest altitude", &samples[..=peak]),
        ("from the highest altitude", &samples[peak..]),
    ];
    for (name, span) in spans {
        if let Some(drift) = span_drift(span) {
            print_span(name, &drift);
        }
    }
}

/// The index of the sample at the highest altitude (the first, if level), skipping
/// non-finite altitudes; `None` without a finite one.
fn highest(samples: &[Sample]) -> Option<usize> {
    samples
        .iter()
        .enumerate()
        .filter(|(_, s)| s.state.position_m.z.is_finite())
        .reduce(|best, next| {
            if next.1.state.position_m.z > best.1.state.position_m.z {
                next
            } else {
                best
            }
        })
        .map(|(at, _)| at)
}

/// One span's vertical drift: altitude against integrated vertical speed, on each clock the
/// capture has.
#[derive(Debug, Clone, Copy, PartialEq)]
struct SpanDrift {
    /// The span's first and last simulator times, s.
    start_s: f32,
    end_s: f32,
    /// Altitude change over the span, m (up positive).
    altitude_change_m: f32,
    /// `velocity_mps.z` over simulator time.
    sim: Drift,
    /// `velocity_mps.z` over wall time; `None` without `wall_s`.
    wall: Option<Drift>,
    /// Simulator seconds per wall second over the slowest and fastest window; `None` without
    /// `wall_s` or a window that long.
    clock_ratio: Option<(f32, f32)>,
    /// X-Plane only: the change of `local_y` over the span, m.
    local_up_change_m: Option<f32>,
}

/// The [`SpanDrift`] of `samples`; `None` under two samples.
fn span_drift(samples: &[Sample]) -> Option<SpanDrift> {
    let [first, .., last] = samples else {
        return None;
    };
    let sim_s = |s: &Sample| Some(s.t_s);
    let climb_mps = |s: &Sample| s.state.velocity_mps.z;
    Some(SpanDrift {
        start_s: first.t_s,
        end_s: last.t_s,
        altitude_change_m: last.state.position_m.z - first.state.position_m.z,
        sim: drift(samples, sim_s, climb_mps)?,
        wall: drift(samples, |s| s.wall_s, climb_mps),
        clock_ratio: clock_ratio_range(samples),
        local_up_change_m: first
            .local_up_m
            .zip(last.local_up_m)
            .map(|(first_m, last_m)| last_m - first_m),
    })
}

/// Altitude against integrated vertical speed over a span of a capture, on one clock.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Drift {
    /// Time spanned on this clock, s.
    span_s: f32,
    /// Vertical speed (up positive) integrated over the span, by trapezoids, m.
    climb_integral_m: f32,
    /// The window of [`DRIFT_WINDOW_S`] whose altitude rate differs most from its mean
    /// vertical speed; `None` when the span is shorter.
    worst_window: Option<Window>,
}

/// One sliding window of a [`Drift`].
#[derive(Debug, Clone, Copy, PartialEq)]
struct Window {
    /// The window's start on its clock, s.
    start_s: f32,
    /// Altitude change over the window's span, m/s (up positive).
    altitude_rate_mps: f32,
    /// Mean vertical speed over the window, m/s (up positive).
    mean_climb_mps: f32,
}

/// The [`Drift`] of `climb_mps` over `samples` on the clock `time_s` reads; `None` with fewer
/// than two samples on it. Steps where the clock doesn't advance (a repeated row), or into or
/// out of a paused row, add nothing.
fn drift(
    samples: &[Sample],
    time_s: impl Fn(&Sample) -> Option<f32>,
    climb_mps: impl Fn(&Sample) -> f32,
) -> Option<Drift> {
    let timed: Vec<(f32, &Sample)> = samples
        .iter()
        .filter_map(|s| time_s(s).map(|t| (t, s)))
        .collect();
    let [first, .., last] = timed.as_slice() else {
        return None;
    };
    // Running integral of vertical speed at each sample, m.
    let mut integral_m = Vec::with_capacity(timed.len());
    let mut total_m = 0.0;
    integral_m.push(total_m);
    for pair in timed.windows(2) {
        let [(t0, before), (t1, after)] = pair else {
            continue;
        };
        if !(before.paused || after.paused) {
            let dt_s = (t1 - t0).max(0.0);
            total_m += 0.5 * (climb_mps(before) + climb_mps(after)) * dt_s;
        }
        integral_m.push(total_m);
    }
    Some(Drift {
        span_s: last.0 - first.0,
        climb_integral_m: total_m,
        worst_window: worst_window(&timed, &integral_m),
    })
}

/// The window (see [`windows`]) whose altitude rate and mean vertical speed differ most; the
/// first of equals.
fn worst_window(timed: &[(f32, &Sample)], integral_m: &[f32]) -> Option<Window> {
    let times_s: Vec<f32> = timed.iter().map(|(t, _)| *t).collect();
    let mut worst: Option<(f32, Window)> = None;
    for (start, end) in windows(&times_s) {
        let ((t0, s0), (t1, s1)) = (timed[start], timed[end]);
        let span_s = t1 - t0;
        let window = Window {
            start_s: t0,
            altitude_rate_mps: (s1.state.position_m.z - s0.state.position_m.z) / span_s,
            mean_climb_mps: (integral_m[end] - integral_m[start]) / span_s,
        };
        let gap_mps = (window.altitude_rate_mps - window.mean_climb_mps).abs();
        if worst.is_none_or(|(most, _)| gap_mps > most) {
            worst = Some((gap_mps, window));
        }
    }
    worst.map(|(_, window)| window)
}

/// Simulator seconds per wall second over the slowest and fastest [`DRIFT_WINDOW_S`] of wall
/// time; `None` without `wall_s` or a window that long. A window over a pause reads low.
fn clock_ratio_range(samples: &[Sample]) -> Option<(f32, f32)> {
    let (wall_s, sim_s): (Vec<f32>, Vec<f32>) = samples
        .iter()
        .filter_map(|s| s.wall_s.map(|wall_s| (wall_s, s.t_s)))
        .unzip();
    let mut range: Option<(f32, f32)> = None;
    for (start, end) in windows(&wall_s) {
        let ratio = (sim_s[end] - sim_s[start]) / (wall_s[end] - wall_s[start]);
        range = Some(range.map_or((ratio, ratio), |(low, high)| {
            (low.min(ratio), high.max(ratio))
        }));
    }
    range
}

/// The sliding windows over `times_s` (nondecreasing), as index pairs: each starts at a
/// sample and ends at the first sample at least [`DRIFT_WINDOW_S`] after it; a start too late
/// to have one has no window.
fn windows(times_s: &[f32]) -> Vec<(usize, usize)> {
    let mut pairs = Vec::new();
    let mut end = 0;
    for (start, t0_s) in times_s.iter().enumerate() {
        end = end.max(start + 1);
        while end < times_s.len() && times_s[end] - t0_s < DRIFT_WINDOW_S {
            end += 1;
        }
        if end == times_s.len() {
            break;
        }
        pairs.push((start, end));
    }
    pairs
}

/// Prints one span's [`SpanDrift`], titled `vertical drift, <name>`.
fn print_span(name: &str, d: &SpanDrift) {
    let altitude_m = d.altitude_change_m;
    println!(
        "vertical drift, {name}, {:.1} to {:.1} s simulator time:",
        d.start_s, d.end_s
    );
    println!("  altitude change:                     {altitude_m:.2} m");
    if let Some(local_m) = d.local_up_change_m {
        println!(
            "  local_y change:                      {local_m:.2} m: {}",
            percent_of(local_m - altitude_m, altitude_m)
        );
    }
    print_integral("∫velocity_mps.z dt, simulator time", &d.sim, altitude_m);
    if let Some(wall) = &d.wall {
        print_integral("∫velocity_mps.z dt, wall time", wall, altitude_m);
    }
    if let Some((slowest, fastest)) = d.clock_ratio {
        println!(
            "  simulator s per wall s, {DRIFT_WINDOW_S:.0} s windows: {slowest:.3} to {fastest:.3}"
        );
    }
}

/// Prints one integral against the altitude change, and its worst window.
fn print_integral(label: &str, drift: &Drift, altitude_change_m: f32) {
    println!(
        "  {label:<36} {:.2} m over {:.1} s: {}",
        drift.climb_integral_m,
        drift.span_s,
        percent_of(
            drift.climb_integral_m - altitude_change_m,
            altitude_change_m
        )
    );
    if let Some(w) = drift.worst_window {
        println!(
            "    worst {DRIFT_WINDOW_S:.0} s at {:.1} s: altitude rate {:.2} m/s, \
             mean climb {:.2} m/s",
            w.start_s, w.altitude_rate_mps, w.mean_climb_mps
        );
    }
}

/// `error_m` and its share of `of_m`'s size; the share left out when `of_m` is under 1 m.
fn percent_of(error_m: f32, of_m: f32) -> String {
    if of_m.abs() < 1.0 {
        return format!("off by {error_m:+.2} m");
    }
    format!(
        "off by {error_m:+.2} m ({:+.1}%)",
        100.0 * error_m / of_m.abs()
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use assert2::check;

    const DT: f32 = 0.004;

    /// A vehicle turning at `body_radps` (FRD) from `start`, sampled every `DT`.
    fn turning(start: UnitQuaternion<f32>, body_radps: Vec3, n: usize) -> Vec<Sample> {
        let step = UnitQuaternion::from_scaled_axis(body_radps * DT);
        let mut attitude = start;
        (0..n)
            .map(|i| {
                let (roll_rad, pitch_rad, heading_rad) = euler_angles(&attitude);
                let state = VehicleState {
                    attitude,
                    angular_velocity_radps: body_radps,
                    roll_rad,
                    pitch_rad,
                    heading_rad,
                    ..Default::default()
                };
                attitude *= step;
                Sample {
                    t_s: i as f32 * DT,
                    realflight_euler: Some(RealFlightEuler {
                        reported: Vec3::new(roll_rad, pitch_rad, heading_rad),
                        from_quaternion: Vec3::new(roll_rad, pitch_rad, heading_rad),
                    }),
                    grounded: false,
                    local_up_m: None,
                    wall_s: None,
                    paused: false,
                    specific_force: Vec3::zeros(),
                    state,
                }
            })
            .collect()
    }

    /// Body rates are recovered from the quaternions at any attitude, including nose-up;
    /// pitched, they no longer look like Euler rates.
    #[test]
    fn recovers_body_rates_and_tells_euler_rates_apart() {
        let rate = Vec3::new(0.3, -0.2, 0.5);
        // (roll, pitch, heading) of the start, Euler error expected
        let cases = [((0.0, 0.0, 0.0), false), ((0.1, 1.2, 0.5), true)];
        for ((roll, pitch, heading), euler_differs) in cases {
            let start = UnitQuaternion::from_euler_angles(roll, pitch, heading);
            let report = check(&turning(start, rate, 50));

            let at = bin(pitch);
            check!(report.body[at].max < 1e-3, "{pitch}");
            check!((report.euler[at].max > 0.1) == euler_differs, "{pitch}");
        }
    }

    /// At rest the specific force points up: along FRD −z level, and along +x nose-up.
    #[test]
    fn rest_specific_force_follows_the_attitude() {
        let level = UnitQuaternion::identity();
        let nose_up = UnitQuaternion::from_euler_angles(0.0, std::f32::consts::FRAC_PI_2, 0.0);
        check!((rest_specific_force(&level) - Vec3::new(0.0, 0.0, -GRAVITY)).norm() < 1e-4);
        check!((rest_specific_force(&nose_up) - Vec3::new(GRAVITY, 0.0, 0.0)).norm() < 1e-4);
    }

    /// A hover-level model (the eXplora) at rest on its tail, RealFlight-level: with a 90° body
    /// rotation it reads nose up, gravity along −x, and the gravity check passes; RealFlight's
    /// Euler angles are still compared in RealFlight's frame, where it reads level.
    #[test]
    fn body_rotation_reads_a_hover_level_rest_as_nose_up() {
        use lapwing_sitl_realflight::realflight_bridge::{Quaternion, SimulatorState};
        let exchange = CapturedExchange {
            state: SimulatorState {
                orientation: Quaternion {
                    w: 1.0,
                    x: 0.0,
                    y: 0.0,
                    z: 0.0,
                },
                acceleration_body_mps2: [0.0, 0.0, -GRAVITY].into(),
                is_touching_ground: true,
                ..Default::default()
            },
            channels: Default::default(),
        };
        let nose_up = UnitQuaternion::from_euler_angles(0.0, std::f32::consts::FRAC_PI_2, 0.0);
        let s = sample(&exchange, &nose_up);
        check!((s.state.pitch_rad.to_degrees() - 90.0).abs() < 0.05);
        check!((s.specific_force - Vec3::new(GRAVITY, 0.0, 0.0)).norm() < 1e-4);

        let report = check(&[s]);
        check!(report.gravity[2].count == 1);
        check!(report.gravity[2].max < 1e-3);
        check!(report.realflight_euler[0].count == 1);

        // A report whose force is tipped 45° from gravity shows it.
        let mut tipped = exchange;
        tipped.state.acceleration_body_mps2 = [GRAVITY, 0.0, -GRAVITY].into();
        let error_rad = check(&[sample(&tipped, &nose_up)]).gravity[2].max;
        check!((error_rad.to_degrees() - 45.0).abs() < 0.1);
    }

    /// Pitch bins split at 60° and 80°, and ±90° falls in the last.
    #[test]
    fn bins_by_absolute_pitch() {
        let degrees = |d: f32| d.to_radians();
        check!(bin(degrees(10.0)) == 0);
        check!(bin(degrees(-70.0)) == 1);
        check!(bin(degrees(90.0)) == 2);
        check!(bin(degrees(-90.0)) == 2);
    }

    /// An X-Plane capture flown north at 10 m/s on its local frame (z falling) converts to a
    /// northward velocity matching the position change, and at rest on the ground its zero
    /// kinematic acceleration reads as gravity straight up. A negated axis would fail both.
    #[test]
    fn checks_xplane_velocity_and_rest() {
        let raw: Vec<(XPlaneSample, f32)> = (0..20)
            .map(|i| {
                let t_s = i as f32 * 0.01;
                let sample = XPlaneSample {
                    sim_time_s: t_s,
                    quaternion: [1.0, 0.0, 0.0, 0.0],
                    local_position_m: [0.0, 0.0, -10.0 * t_s],
                    local_velocity_mps: [0.0, 0.0, -10.0],
                    latitude_deg: 46.3,
                    longitude_deg: 11.0,
                    origin_deg: [46.0, 11.0],
                    on_ground: true,
                    ..Default::default()
                };
                (sample, f32::NAN)
            })
            .collect();
        let samples = xplane_samples(&raw);
        check!(samples[5].wall_s.is_none());
        check!((samples[5].state.velocity_mps - Vec3::new(10.0, 0.0, 0.0)).norm() < 1e-4);

        let report = check(&samples);
        check!(report.velocity[0].count == 18);
        check!(report.velocity[0].max < 1e-2);
        check!(report.gravity[0].max < 1e-3);
        check!(report.realflight_euler[0].count == 0);
    }

    /// Stalls (gaps past `2 · MAX_GAP_S`) are left out of the rate checks.
    #[test]
    fn skips_stalls() {
        let mut samples = turning(UnitQuaternion::identity(), Vec3::new(0.0, 0.0, 1.0), 3);
        samples[2].t_s = 1.0;
        let report = check(&samples);
        check!(report.body[0].count == 0);
    }

    /// Start of [`climbing`]'s simulator clock, s: nonzero, so a span measured from 0 shows.
    const START_S: f32 = 100.0;

    /// A vehicle sampled every 0.1 s of simulator time from [`START_S`] for `duration_s`, its
    /// altitude rising at `altitude_rate_mps` while it reports `climb_mps`, and its wall clock
    /// (from 0) running `wall_per_sim` wall seconds per simulator second.
    fn climbing(
        duration_s: f32,
        altitude_rate_mps: f32,
        climb_mps: f32,
        wall_per_sim: f32,
    ) -> Vec<Sample> {
        let step_s = 0.1;
        let count = (duration_s / step_s).round() as usize + 1;
        (0..count)
            .map(|i| {
                let elapsed_s = i as f32 * step_s;
                Sample {
                    t_s: START_S + elapsed_s,
                    realflight_euler: None,
                    grounded: false,
                    local_up_m: None,
                    wall_s: Some(elapsed_s * wall_per_sim),
                    paused: false,
                    specific_force: Vec3::zeros(),
                    state: VehicleState {
                        position_m: Vec3::new(0.0, 0.0, 100.0 + altitude_rate_mps * elapsed_s),
                        velocity_mps: Vec3::new(0.0, 0.0, climb_mps),
                        ..Default::default()
                    },
                }
            })
            .collect()
    }

    /// Integrated vertical speed over simulator time matches the altitude change when
    /// vertical speed is altitude's rate, and falls short in proportion when it reads low;
    /// the span, its ends, and the worst window show both rates.
    #[test]
    fn integrates_vertical_speed_against_altitude() {
        // altitude rate, reported climb (m/s), expected integral over 20 s (m)
        let cases = [(-4.0, -4.0, -80.0), (-5.0, -4.0, -80.0), (2.0, 2.5, 50.0)];
        for (altitude_rate_mps, climb_mps, integral_m) in cases {
            let d = span_drift(&climbing(20.0, altitude_rate_mps, climb_mps, 1.0)).expect("a span");

            check!(d.start_s == START_S);
            check!((d.end_s - START_S - 20.0).abs() < 1e-3);
            check!((d.altitude_change_m - 20.0 * altitude_rate_mps).abs() < 1e-3);
            check!((d.sim.span_s - 20.0).abs() < 1e-3);
            check!(
                (d.sim.climb_integral_m - integral_m).abs() < 1e-2,
                "{altitude_rate_mps}"
            );
            let window = d.sim.worst_window.expect("a window");
            check!((window.altitude_rate_mps - altitude_rate_mps).abs() < 1e-3);
            check!((window.mean_climb_mps - climb_mps).abs() < 1e-3);
            check!(d.local_up_change_m.is_none());
        }
    }

    /// The window that disagrees most is the one reported, by the gap between the rates (not
    /// their ratio): a 4 m/s descent read 1 m/s low for 5 s, ahead of a 0.4 m/s one read at
    /// 0.1 (a larger ratio, a smaller gap).
    #[test]
    fn finds_the_worst_window() {
        let mut samples = climbing(40.0, -4.0, -4.0, 1.0);
        // (altitude rate, reported climb) by elapsed time; altitude stays continuous.
        let rates = |elapsed_s: f32| match elapsed_s {
            e if (10.0..15.0).contains(&e) => (-4.0, -3.0),
            e if (25.0..30.0).contains(&e) => (-0.4, -0.1),
            _ => (-4.0, -4.0),
        };
        let mut altitude_m = 100.0;
        for s in &mut samples {
            let (altitude_rate_mps, climb_mps) = rates(s.t_s - START_S);
            s.state.position_m.z = altitude_m;
            s.state.velocity_mps.z = climb_mps;
            altitude_m += altitude_rate_mps * 0.1;
        }
        let window = span_drift(&samples)
            .and_then(|d| d.sim.worst_window)
            .expect("a window");
        check!((window.start_s - START_S - 10.0).abs() < 0.15);
        check!((window.altitude_rate_mps + 4.0).abs() < 1e-3);
        check!((window.mean_climb_mps + 3.0).abs() < 0.1);
    }

    /// On a wall clock running slower than the simulator's (1.25 simulator s per wall s; #701's
    /// X-Plane capture ran 1.05–1.19), integrating over wall time reads a climb or a descent
    /// short by that factor; simulator time still agrees, and the clock ratio shows it.
    #[test]
    fn reads_a_slow_wall_clock() {
        let d = span_drift(&climbing(20.0, -5.0, -5.0, 0.8)).expect("a span");

        check!((d.sim.climb_integral_m + 100.0).abs() < 1e-2);
        let wall = d.wall.expect("wall time");
        check!((wall.climb_integral_m + 80.0).abs() < 1e-2);
        check!((wall.span_s - 16.0).abs() < 1e-3);
        let wall_window = wall.worst_window.expect("a window");
        check!((wall_window.altitude_rate_mps + 6.25).abs() < 1e-2);
        let (slowest, fastest) = d.clock_ratio.expect("a ratio");
        check!((slowest - 1.25).abs() < 1e-3);
        check!((fastest - 1.25).abs() < 1e-3);
    }

    /// A pause (simulator time frozen while rows arrive) adds nothing on either clock, from
    /// the step into its first row, and reads as 0 simulator s per wall s.
    #[test]
    fn a_pause_adds_nothing() {
        let mut samples = climbing(10.0, 0.0, 3.0, 1.0);
        // Paused from the 21st row on, at 2 s; the wall clock keeps going.
        for s in samples.iter_mut().skip(20) {
            s.t_s = START_S + 2.0;
            s.paused = true;
        }
        // 3 m/s up to the last unpaused row, 1.9 s in.
        let d = span_drift(&samples).expect("a span");
        check!((d.sim.climb_integral_m - 5.7).abs() < 1e-3);
        check!(d.sim.worst_window.is_none());
        let wall = d.wall.expect("wall time");
        check!((wall.climb_integral_m - 5.7).abs() < 1e-3);
        let (slowest, _) = d.clock_ratio.expect("a ratio");
        check!(slowest.abs() < 1e-6);
    }

    /// Two samples make a span; one doesn't, nor a clock no sample has. A span shorter than a
    /// window has none.
    #[test]
    fn needs_two_samples_and_a_full_window() {
        check!(span_drift(&climbing(0.0, 1.0, 1.0, 1.0)).is_none());
        let two = span_drift(&climbing(0.1, 1.0, 1.0, 1.0)).expect("a span");
        check!((two.sim.climb_integral_m - 0.1).abs() < 1e-4);
        check!(drift(&climbing(3.0, 1.0, 1.0, 1.0), |_| None, |_| 0.0).is_none());

        let short = span_drift(&climbing(3.0, 1.0, 1.0, 1.0)).expect("a span");
        check!(short.sim.worst_window.is_none());
        check!(short.clock_ratio.is_none());
    }

    /// Each window ends at the first sample at least 5 s after its start, whatever the
    /// clock's origin; starts without one have none.
    #[test]
    fn windows_span_at_least_five_seconds() {
        let times_s: Vec<f32> = (0..9).map(|i| 1000.0 + i as f32 * 2.5).collect();
        check!(windows(&times_s) == [(0, 2), (1, 3), (2, 4), (3, 5), (4, 6), (5, 7), (6, 8)]);
        let uneven = [50.0, 51.0, 54.0, 55.5, 60.0];
        check!(windows(&uneven) == [(0, 3), (1, 4), (2, 4)]);
        check!(windows(&[3.0]).is_empty());
    }

    /// An X-Plane capture descending 4 m/s while its local height falls 4.1 m/s: altitude
    /// comes from `elevation`, the integral from `local_vy`, and the `local_y` change beside
    /// them shows which one parts.
    #[test]
    fn shows_x_planes_local_height_beside_elevation() {
        let raw: Vec<(XPlaneSample, f32)> = (0..=100)
            .map(|i| {
                let t_s = 500.0 + i as f32 * 0.1;
                let elapsed_s = t_s - 500.0;
                let sample = XPlaneSample {
                    sim_time_s: t_s,
                    quaternion: [1.0, 0.0, 0.0, 0.0],
                    local_position_m: [0.0, 250.0 - 4.1 * elapsed_s, 0.0],
                    local_velocity_mps: [0.0, -4.1, 0.0],
                    elevation_m: 300.0 - 4.0 * elapsed_s,
                    origin_deg: [35.0, -121.0],
                    ..Default::default()
                };
                (sample, 2.0 * elapsed_s)
            })
            .collect();
        let d = span_drift(&xplane_samples(&raw)).expect("a span");

        check!((d.altitude_change_m + 40.0).abs() < 1e-3);
        check!((d.local_up_change_m.expect("local_y") + 41.0).abs() < 1e-3);
        check!((d.sim.climb_integral_m + 41.0).abs() < 1e-2);
        let wall = d.wall.expect("wall_s");
        check!((wall.span_s - 20.0).abs() < 1e-3);
    }

    /// The split falls on the highest altitude, the first of a level stretch, skipping NaN;
    /// none without a finite altitude.
    #[test]
    fn splits_at_the_highest_altitude() {
        let mut samples = climbing(0.5, 0.0, 0.0, 1.0);
        for (s, z) in samples
            .iter_mut()
            .zip([f32::NAN, 4.0, 9.0, 9.0, 3.0, f32::NAN])
        {
            s.state.position_m.z = z;
        }
        check!(highest(&samples) == Some(2));
        check!(highest(&climbing(2.0, 0.0, 0.0, 1.0)) == Some(0));
        check!(highest(&samples[5..]).is_none());
        check!(highest(&[]).is_none());
    }

    /// The error reads as a share of the altitude change, from a change of 1 m up.
    #[test]
    fn states_the_error_as_a_share_of_the_change() {
        check!(percent_of(-2.0, -100.0) == "off by -2.00 m (-2.0%)");
        check!(percent_of(0.5, 1.0) == "off by +0.50 m (+50.0%)");
        check!(percent_of(0.5, 0.99) == "off by +0.50 m");
    }
}
