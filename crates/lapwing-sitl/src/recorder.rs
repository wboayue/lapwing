//! Per-tick CSV recording of a flight, for reading a run after it lands.
//!
//! [`CsvRecorder`] is a [`TelemetryPublisher`] that writes one row per tick: `wall_s` (seconds
//! since the recorder was made; from the first tick, [`TelemetryRecord::time`], for one made
//! [`on_loop_time`](CsvRecorder::on_loop_time)), the loop's own fields (its measured tick time,
//! failsafe state, saturation, and crash disarm: see [`CsvRecorder`]), then a [`Columns`] set's fields. Three
//! sets ship: [`CopterColumns`], [`TailsitterColumns`], and [`QuadPlaneColumns`];
//! [`SimTimeColumns`] adds a simulator's own time to any of them. Fan it out with the link as
//! the flight loop's telemetry, `(link, recorder)`.
//!
//! [`RunMeta`] says what produced a recording (build, example, arguments, airframe, changed
//! params), written beside it as `<stem>.meta.json`; [`ParamSnapshot`] finds the changed params.
//!
//! # Examples
//!
//! ```no_run
//! use lapwing_sitl::recorder::{CopterColumns, CsvRecorder};
//!
//! // `None` (no `--record` given) records nothing.
//! let path: Option<&str> = Some("flight.csv");
//! let recorder = CsvRecorder::create(path, CopterColumns).expect("failed to create the CSV");
//! ```

use std::borrow::Cow;
use std::fs::File;
use std::io::{self, BufWriter, Write};
use std::path::Path;
use std::time::Instant;

mod meta;

pub use meta::{ParamChange, ParamSnapshot, RunMeta};

use lapwing::nalgebra::UnitQuaternion;
use lapwing::{
    ControlInput, FailsafeState, FlightMode, Saturation, Setpoint, TelemetryPublisher,
    TelemetryRecord, Vec2, Vec3, WindEstimate, euler_angles,
};

/// The fields a [`CsvRecorder`] writes after `wall_s` and the loop's fields.
///
/// # Examples
///
/// A set recording only altitude and thrust:
///
/// ```
/// use std::io::{self, Write};
///
/// use lapwing::TelemetryRecord;
/// use lapwing_sitl::recorder::{Columns, CsvRecorder};
///
/// struct Climb;
///
/// impl Columns for Climb {
///     const HEADER: &'static str = "altitude,thrust";
///
///     fn write_row(&mut self, out: &mut impl Write, record: &TelemetryRecord) -> io::Result<()> {
///         write!(out, "{:.3},{:.4}", record.state.position_m.z, record.control.thrust)
///     }
/// }
///
/// let recorder = CsvRecorder::new(Some(Vec::new()), Climb).expect("header written");
/// let csv = recorder.into_writer().expect("a writer");
/// assert_eq!(
///     csv,
///     b"wall_s,elapsed_s,failsafe,sat_tilt,sat_thrust,sat_moment_x,sat_moment_y,sat_moment_z,\
///       sat_mixer_thrust,sat_mixer_moments,dt_s,crashed,landed,lifting_off,altitude,thrust\n"
/// );
/// ```
pub trait Columns {
    /// The header's names, comma-separated, matching [`write_row`](Columns::write_row)'s fields.
    /// A set that wraps another names only the fields it adds here, and joins both in
    /// [`header`](Columns::header).
    const HEADER: &'static str;

    /// The full header, as [`CsvRecorder`] writes it: [`HEADER`](Columns::HEADER) by default.
    fn header(&self) -> Cow<'static, str> {
        Cow::Borrowed(Self::HEADER)
    }

    /// Writes one tick's fields, comma-separated, without a leading comma or a line end.
    fn write_row(&mut self, out: &mut impl Write, record: &TelemetryRecord) -> io::Result<()>;
}

/// Writes one CSV row per tick to an optional writer; with none, publishing does nothing.
///
/// Each row starts with the tick's loop fields, the same for every [`Columns`] set:
///
/// - `wall_s`: seconds since the recorder was made, or since the first tick for one made
///   [`on_loop_time`](Self::on_loop_time).
/// - `elapsed_s`: the measured time since the previous tick ([`TelemetryRecord::elapsed`]),
///   longer than the nominal period when the loop overran.
/// - `failsafe`: which commander a failsafe let fly ([`TelemetryRecord::failsafe`]): 0 the
///   primary, 1 the fallback, 2 the fallback awaiting sticks, 9 other; NaN without a failsafe.
/// - `sat_tilt`, `sat_thrust`, `sat_moment_x`/`sat_moment_y`/`sat_moment_z` (roll, pitch, yaw),
///   `sat_mixer_thrust`, `sat_mixer_moments`: the tick's merged [`Saturation`] flags, 1 for
///   saturated (all 0 while disarmed).
/// - `dt_s`: the tick's `dt` ([`TelemetryRecord::dt`]): the nominal loop period, scaled to the
///   simulator's clock under `RealTimeRunner::run_on_sim_clock`.
/// - `crashed`: 1 once the commander's crash check disarmed the vehicle, until it next arms
///   ([`TelemetryRecord::crashed`]); 0 otherwise.
/// - `landed`: 1 while guidance reads the vehicle on the ground, 0 airborne
///   ([`TelemetryRecord::landed`]); NaN for guidance without a ground reading.
/// - `lifting_off`: 1 on a setpoint marked lifting off ([`Setpoint::lifting_off`]: the
///   stabilizer holding its integrators still), 0 otherwise.
///
/// A failed write loses diagnostics, not flight: it is ignored, never panics, and later ticks
/// still try to write. Rows are buffered by `W` and flushed when it drops.
///
/// # Examples
///
/// ```
/// use lapwing::TelemetryPublisher;
/// use lapwing::testing::RecordedTick;
/// use lapwing_sitl::recorder::{CopterColumns, CsvRecorder};
/// # use lapwing::*;
/// # use std::time::Duration;
/// # let tick = RecordedTick {
/// #     tick: 0,
/// #     time: Duration::ZERO,
/// #     dt: Duration::from_millis(4),
/// #     elapsed: Duration::from_millis(4),
/// #     armed: false,
/// #     command: Command::default(),
/// #     setpoint: Setpoint::Attitude(AttitudeSetpoint::default()),
/// #     state: VehicleState::default(),
/// #     control: ControlOutput::default(),
/// #     actuators: ActuatorCommand::default(),
/// #     saturation: Saturation::default(),
/// #     failsafe: None,
/// #     flight_mode: FlightModeReport::default(),
/// #     wind: None,
/// #     landed: None,
/// #     estimator_health: None,
/// #     crashed: false,
/// # };
///
/// let mut recorder = CsvRecorder::new(Some(Vec::new()), CopterColumns).expect("header written");
/// recorder.publish(&tick.as_record());
/// let csv = String::from_utf8(recorder.into_writer().expect("a writer")).expect("UTF-8");
/// assert_eq!(csv.lines().count(), 2); // header and one row
/// ```
pub struct CsvRecorder<C: Columns, W: Write = BufWriter<File>> {
    out: Option<W>,
    /// When `wall_s` counts from; `None` reads it from each record's
    /// [`time`](TelemetryRecord::time).
    start: Option<Instant>,
    columns: C,
}

impl<C: Columns> CsvRecorder<C, BufWriter<File>> {
    /// Records to a new file at `path` (truncating one there), or nothing without a path.
    ///
    /// # Errors
    ///
    /// If the file can't be created or the header written.
    pub fn create(path: Option<impl AsRef<Path>>, columns: C) -> io::Result<Self> {
        let out = path
            .map(|path| File::create(path).map(BufWriter::new))
            .transpose()?;
        Self::new(out, columns)
    }
}

impl<C: Columns, W: Write> CsvRecorder<C, W> {
    /// Records to `out`, writing the header now, or nothing without a writer.
    ///
    /// # Errors
    ///
    /// If the header can't be written.
    pub fn new(out: Option<W>, columns: C) -> io::Result<Self> {
        Self::with_start(out, columns, Some(Instant::now()))
    }

    /// As [`new`](Self::new), with `wall_s` from each record's [`time`](TelemetryRecord::time)
    /// rather than the host clock: for records replayed after the flight, as `log_to_csv` does
    /// with a flight log.
    ///
    /// # Errors
    ///
    /// If the header can't be written.
    pub fn on_loop_time(out: Option<W>, columns: C) -> io::Result<Self> {
        Self::with_start(out, columns, None)
    }

    fn with_start(mut out: Option<W>, columns: C, start: Option<Instant>) -> io::Result<Self> {
        if let Some(out) = &mut out {
            writeln!(out, "wall_s,{LOOP_HEADER},{}", columns.header())?;
        }
        Ok(Self {
            out,
            start,
            columns,
        })
    }

    /// The writer, if any, ending the recording.
    pub fn into_writer(self) -> Option<W> {
        self.out
    }
}

impl<C: Columns, W: Write> TelemetryPublisher for CsvRecorder<C, W> {
    fn publish(&mut self, record: &TelemetryRecord) {
        let Some(out) = &mut self.out else {
            return;
        };
        let wall_s = self
            .start
            .map_or(record.time, |start| start.elapsed())
            .as_secs_f64();
        // A failed write loses diagnostics, not flight: ignore it.
        let _ = write!(out, "{wall_s:.4},")
            .and_then(|()| write_loop_fields(out, record))
            .and_then(|()| self.columns.write_row(out, record))
            .and_then(|()| writeln!(out));
    }
}

/// The loop fields [`CsvRecorder`] writes after `wall_s`, before a [`Columns`] set's.
const LOOP_HEADER: &str = "elapsed_s,failsafe,sat_tilt,sat_thrust,sat_moment_x,sat_moment_y,sat_moment_z,sat_mixer_thrust,sat_mixer_moments,dt_s,crashed,landed,lifting_off";

/// Writes [`LOOP_HEADER`]'s fields, each followed by a comma.
fn write_loop_fields(out: &mut impl Write, record: &TelemetryRecord) -> io::Result<()> {
    // `Saturation` is `#[non_exhaustive]`: a flag added to it needs a column here and in
    // `LOOP_HEADER`.
    let Saturation {
        tilt,
        thrust,
        moments,
        mixer_thrust,
        mixer_moments,
        ..
    } = record.saturation;
    write!(
        out,
        "{:.5},{},{},{},{},{},{},{},{},{:.5},{},{},{},",
        record.elapsed.as_secs_f32(),
        failsafe_code(record.failsafe),
        u8::from(tilt),
        u8::from(thrust),
        u8::from(moments[0]),
        u8::from(moments[1]),
        u8::from(moments[2]),
        u8::from(mixer_thrust),
        u8::from(mixer_moments),
        record.dt.as_secs_f32(),
        u8::from(record.crashed),
        landed_code(record.landed),
        u8::from(record.setpoint.lifting_off()),
    )
}

/// A ground reading as a number: 1 landed, 0 airborne; NaN without one.
fn landed_code(landed: Option<bool>) -> f32 {
    landed.map_or(f32::NAN, |landed| f32::from(u8::from(landed)))
}

/// A failsafe state as a number: 0 primary, 1 fallback, 2 awaiting sticks, 9 other; NaN without
/// a failsafe.
fn failsafe_code(failsafe: Option<FailsafeState>) -> f32 {
    match failsafe {
        None => f32::NAN,
        Some(FailsafeState::Primary) => 0.0,
        Some(FailsafeState::Fallback) => 1.0,
        Some(FailsafeState::AwaitingSticks) => 2.0,
        Some(_) => 9.0,
    }
}

/// A copter's attitude loops: the flight mode (`mode`, coded as in [`TailsitterColumns`]), body
/// rates (rad/s), Euler angles (rad), altitude (m), moments, thrust (after the stabilizer's
/// thrust curve), the attitude setpoint (rad; NaN for other setpoints), the stick yaw (`yaw` of
/// attitude sticks, `yaw_rate` of rate sticks; NaN for other inputs), and the horizontal
/// position and ground velocity (`north_m`, `east_m`, `vel_north_mps`, `vel_east_mps`), the
/// wind estimate (`wind_*`; see [`TailsitterColumns`]), the stick throttle (`stick_throttle`,
/// as [`TailsitterColumns`]': in altitude hold, the climb stick), the body-rate setpoint
/// (`sp_p`/`sp_q`/`sp_r`, rad/s; NaN for other setpoints), and the eight motor slots
/// (`motor_0`..`motor_7`, in [0, 1]; a quad's mixer uses the first four).
#[derive(Debug, Default, Clone, Copy)]
pub struct CopterColumns;

impl Columns for CopterColumns {
    const HEADER: &'static str = "armed,mode,roll_rate,pitch_rate,yaw_rate,roll,pitch,heading,altitude,moment_x,moment_y,moment_z,thrust,sp_roll,sp_pitch,sp_heading,stick_yaw,north_m,east_m,vel_north_mps,vel_east_mps,wind_north_mps,wind_east_mps,wind_sd_north_mps,wind_sd_east_mps,stick_throttle,sp_p,sp_q,sp_r,motor_0,motor_1,motor_2,motor_3,motor_4,motor_5,motor_6,motor_7";

    fn write_row(&mut self, out: &mut impl Write, record: &TelemetryRecord) -> io::Result<()> {
        let state = record.state;
        let wind = wind_fields(record.wind);
        let rates = state.angular_velocity_radps;
        let (roll, pitch, heading) = euler_angles(&state.attitude);
        let moments = record.control.moments;
        let nan = f32::NAN;
        let (sp_roll, sp_pitch, sp_heading) = match record.setpoint {
            Setpoint::Attitude(s) => (s.roll_rad, s.pitch_rad, s.heading_rad),
            _ => (nan, nan, nan),
        };
        let stick_yaw = match &record.command.input {
            ControlInput::Attitude(c) => c.yaw,
            ControlInput::AltitudeHold(c) => c.yaw,
            ControlInput::Rate(c) => c.yaw_rate,
            _ => nan,
        };
        write!(
            out,
            "{},{},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.3},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.3},{:.3},{:.3},{:.3},{:.3},{:.3},{:.3},{:.3},{:.4}",
            u8::from(record.armed),
            mode_code(record.flight_mode.mode),
            rates.x,
            rates.y,
            rates.z,
            roll,
            pitch,
            heading,
            state.position_m.z,
            moments.x,
            moments.y,
            moments.z,
            record.control.thrust,
            sp_roll,
            sp_pitch,
            sp_heading,
            stick_yaw,
            state.position_m.x,
            state.position_m.y,
            state.velocity_mps.x,
            state.velocity_mps.y,
            wind.0,
            wind.1,
            wind.2,
            wind.3,
            stick_throttle(&record.command.input),
        )?;
        let (.., sp_p, sp_q, sp_r) = setpoint_fields(record.setpoint);
        write!(out, ",{sp_p:.4},{sp_q:.4},{sp_r:.4}")?;
        for motor in record.actuators.motors {
            write!(out, ",{motor:.4}")?;
        }
        Ok(())
    }
}

/// The commander's throttle: a stick's (or an absolute attitude's thrust), or in altitude hold
/// the climb stick in `[-1, 1]`; NaN for other inputs.
fn stick_throttle(input: &ControlInput) -> f32 {
    match input {
        ControlInput::Attitude(c) => c.throttle,
        ControlInput::AltitudeHold(c) => c.climb,
        ControlInput::Rate(c) => c.throttle,
        ControlInput::AbsoluteAttitude(c) => c.thrust,
        _ => f32::NAN,
    }
}

/// A tailsitter's hover, transitions, and plane flight, for reading stick pulses and
/// transitions.
///
/// Rates, moments, and actuators are in the airplane body frame; `view_*` are the attitude in
/// the tailsitter view, where hover is level (the body Euler angles are degenerate there).
/// `mode` is the flight mode (0 copter, 1 plane, 2 to plane, 3 to copter, 9 other) and
/// `refused` whether a requested regime is refused. `sp_kind` names guidance's setpoint;
/// `sp_roll`/`sp_pitch`/`sp_heading` are its angles (in the view for a copter attitude, the
/// airplane frame for a plane one; NaN otherwise) and `sp_p`/`sp_q`/`sp_r` its body rates in
/// rad/s (NaN for attitudes and stick-fraction rates). `sp_thrust` is linear thrust, before the
/// stabilizer's thrust curve; `thrust` is after it. `airspeed_mps` is NaN without air data,
/// `climb_mps` the vertical speed, up positive, and `stick_throttle` the commander's throttle
/// (or absolute thrust), before boost, floor, and sink guard; in altitude hold, its climb stick
/// in `[-1, 1]`. `motor_*` are motor slots 0 and
/// 1, `elevon_*` servo slots 0 and 1. `north_m`/`east_m` are the position, from the backend's
/// origin (not the arming point), and `vel_north_mps`/`vel_east_mps` the ground velocity, on
/// the frame contract's north and east axes.
/// `wind_north_mps`/`wind_east_mps` are guidance's wind estimate (where the air moves) and
/// `wind_sd_north_mps`/`wind_sd_east_mps` their standard deviations, NaN without one
/// ([`TelemetryRecord::wind`]).
#[derive(Debug, Clone, Copy)]
pub struct TailsitterColumns {
    /// The tailsitter view's rotation from the body frame
    /// ([`lapwing::view::tailsitter_rotation`]).
    pub view: UnitQuaternion<f32>,
}

impl Columns for TailsitterColumns {
    const HEADER: &'static str = "armed,mode,refused,roll_rate,pitch_rate,yaw_rate,roll,pitch,heading,view_roll,view_pitch,view_heading,altitude,airspeed_mps,moment_x,moment_y,moment_z,thrust,motor_left,motor_right,elevon_left,elevon_right,sp_kind,sp_roll,sp_pitch,sp_heading,sp_p,sp_q,sp_r,sp_thrust,climb_mps,stick_throttle,north_m,east_m,vel_north_mps,vel_east_mps,wind_north_mps,wind_east_mps,wind_sd_north_mps,wind_sd_east_mps";

    fn write_row(&mut self, out: &mut impl Write, record: &TelemetryRecord) -> io::Result<()> {
        let state = record.state;
        let wind = wind_fields(record.wind);
        let rates = state.angular_velocity_radps;
        let (roll, pitch, heading) = euler_angles(&state.attitude);
        let view = state.rotate_body(&self.view);
        let moments = record.control.moments;
        let actuators = record.actuators;
        let nan = f32::NAN;
        let (sp_kind, sp_roll, sp_pitch, sp_heading, sp_p, sp_q, sp_r) =
            setpoint_fields(record.setpoint);
        let mode = mode_code(record.flight_mode.mode);
        let stick_throttle = stick_throttle(&record.command.input);
        write!(
            out,
            "{},{},{},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.3},{:.3},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.3},{:.4},{:.3},{:.3},{:.3},{:.3},{:.3},{:.3},{:.3},{:.3}",
            u8::from(record.armed),
            mode,
            u8::from(record.flight_mode.refusal.is_some()),
            rates.x,
            rates.y,
            rates.z,
            roll,
            pitch,
            heading,
            view.roll_rad,
            view.pitch_rad,
            view.heading_rad,
            state.position_m.z,
            state.valid_airspeed_mps().unwrap_or(nan),
            moments.x,
            moments.y,
            moments.z,
            record.control.thrust,
            actuators.motors[0],
            actuators.motors[1],
            actuators.servos[0],
            actuators.servos[1],
            sp_kind,
            sp_roll,
            sp_pitch,
            sp_heading,
            sp_p,
            sp_q,
            sp_r,
            record.setpoint.thrust(),
            state.velocity_mps.z,
            stick_throttle,
            state.position_m.x,
            state.position_m.y,
            state.velocity_mps.x,
            state.velocity_mps.y,
            wind.0,
            wind.1,
            wind.2,
            wind.3,
        )
    }
}

/// A lift+cruise VTOL's (quadplane's) hover, transitions, and plane flight: both sides'
/// outputs, for reading the lift trim, the pusher, and the handovers.
///
/// Rates, angles, and moments are in the body frame. `mode`, `refused`, `sp_kind`,
/// `sp_roll`/`sp_pitch`/`sp_heading`, `sp_p`/`sp_q`/`sp_r`, `sp_thrust`, `airspeed_mps`,
/// `climb_mps`, the horizontal position and velocity, and `wind_*` are as in
/// [`TailsitterColumns`]
/// (a blend's angles are its hover side's). `lift_share` is a blend's share of hover lift on
/// the lift rotors (NaN for other setpoints). `moment_*` and `thrust` are the lift rotors'
/// (after the thrust curve); `cruise_thrust` and `cruise_moment_*` are the pusher's and the
/// surfaces' (NaN without a cruise output). `motor_0`–`motor_3` are the lift rotor slots in
/// [`TableMixer::quad_x`](lapwing::mixers::TableMixer::quad_x)'s order, `pusher` motor
/// slot 4, and `servo_0`–`servo_2` the surfaces (ailerons, then elevator and rudder or the
/// two ruddervators).
#[derive(Debug, Default, Clone, Copy)]
pub struct QuadPlaneColumns;

impl Columns for QuadPlaneColumns {
    const HEADER: &'static str = "armed,mode,refused,roll_rate,pitch_rate,yaw_rate,roll,pitch,heading,altitude,airspeed_mps,moment_x,moment_y,moment_z,thrust,cruise_thrust,cruise_moment_x,cruise_moment_y,cruise_moment_z,motor_0,motor_1,motor_2,motor_3,pusher,servo_0,servo_1,servo_2,sp_kind,sp_roll,sp_pitch,sp_heading,sp_p,sp_q,sp_r,sp_thrust,lift_share,climb_mps,north_m,east_m,vel_north_mps,vel_east_mps,wind_north_mps,wind_east_mps,wind_sd_north_mps,wind_sd_east_mps";

    fn write_row(&mut self, out: &mut impl Write, record: &TelemetryRecord) -> io::Result<()> {
        let state = record.state;
        let wind = wind_fields(record.wind);
        let rates = state.angular_velocity_radps;
        let (roll, pitch, heading) = euler_angles(&state.attitude);
        let control = record.control;
        let nan = f32::NAN;
        let (cruise_thrust, cruise_moments) = control
            .cruise
            .map_or((nan, Vec3::repeat(nan)), |c| (c.thrust, c.moments));
        let motors = record.actuators.motors;
        let servos = record.actuators.servos;
        let (sp_kind, sp_roll, sp_pitch, sp_heading, sp_p, sp_q, sp_r) =
            setpoint_fields(record.setpoint);
        let lift_share = match record.setpoint {
            Setpoint::Blend(s) => s.lift_share,
            _ => nan,
        };
        write!(
            out,
            "{},{},{},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.3},{:.3},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.3},{:.3},{:.3},{:.3},{:.3},{:.3},{:.3},{:.3},{:.3}",
            u8::from(record.armed),
            mode_code(record.flight_mode.mode),
            u8::from(record.flight_mode.refusal.is_some()),
            rates.x,
            rates.y,
            rates.z,
            roll,
            pitch,
            heading,
            state.position_m.z,
            state.valid_airspeed_mps().unwrap_or(nan),
            control.moments.x,
            control.moments.y,
            control.moments.z,
            control.thrust,
            cruise_thrust,
            cruise_moments.x,
            cruise_moments.y,
            cruise_moments.z,
            motors[0],
            motors[1],
            motors[2],
            motors[3],
            motors[4],
            servos[0],
            servos[1],
            servos[2],
            sp_kind,
            sp_roll,
            sp_pitch,
            sp_heading,
            sp_p,
            sp_q,
            sp_r,
            record.setpoint.thrust(),
            lift_share,
            state.velocity_mps.z,
            state.position_m.x,
            state.position_m.y,
            state.velocity_mps.x,
            state.velocity_mps.y,
            wind.0,
            wind.1,
            wind.2,
            wind.3,
        )
    }
}

/// Another set's columns, then `sim_time_s`: the simulator's own time for the tick's state, in
/// s, read from `sim_time` each row. For a simulator whose clock runs apart from the host's
/// `wall_s` (X-Plane's runs about 1.1 times faster: `XPlaneVehicle::sim_time`), so a rate or
/// an integral over the recording can use the clock the physics kept.
///
/// # Examples
///
/// ```
/// use lapwing_sitl::recorder::{CopterColumns, CsvRecorder, SimTimeColumns};
///
/// // A backend's handle to its simulator time; X-Plane's is `vehicle.sim_time()`.
/// let sim_time_s = 12.5_f32;
/// let columns = SimTimeColumns::new(CopterColumns, move || sim_time_s);
/// let recorder = CsvRecorder::new(Some(Vec::new()), columns).expect("header written");
/// let csv = String::from_utf8(recorder.into_writer().expect("a writer")).expect("UTF-8");
/// assert!(csv.trim_end().ends_with(",motor_7,sim_time_s"));
/// ```
#[derive(Debug, Clone)]
pub struct SimTimeColumns<C, F> {
    columns: C,
    sim_time: F,
}

impl<C: Columns, F: FnMut() -> f32> SimTimeColumns<C, F> {
    /// `columns`, then `sim_time_s` from `sim_time` (s).
    pub fn new(columns: C, sim_time: F) -> Self {
        Self { columns, sim_time }
    }
}

impl<C: Columns, F: FnMut() -> f32> Columns for SimTimeColumns<C, F> {
    const HEADER: &'static str = "sim_time_s";

    fn header(&self) -> Cow<'static, str> {
        Cow::Owned(format!("{},{}", self.columns.header(), Self::HEADER))
    }

    fn write_row(&mut self, out: &mut impl Write, record: &TelemetryRecord) -> io::Result<()> {
        self.columns.write_row(out, record)?;
        write!(out, ",{:.4}", (self.sim_time)())
    }
}

/// A setpoint's kind, its angles (rad), and its body rates (rad/s), NaN where it has none: a
/// copter attitude's angles, a plane attitude's roll and pitch, a blend's hover side's angles,
/// body and plane rates' rates.
fn setpoint_fields(setpoint: &Setpoint) -> (&'static str, f32, f32, f32, f32, f32, f32) {
    let nan = f32::NAN;
    match *setpoint {
        Setpoint::Attitude(s) => (
            "attitude",
            s.roll_rad,
            s.pitch_rad,
            s.heading_rad,
            nan,
            nan,
            nan,
        ),
        Setpoint::Plane(s) => ("plane", s.roll_rad, s.pitch_rad, nan, nan, nan, nan),
        Setpoint::BodyRate(s) => (
            "body_rate",
            nan,
            nan,
            nan,
            s.roll_radps,
            s.pitch_radps,
            s.yaw_radps,
        ),
        Setpoint::PlaneRate(s) => (
            "plane_rate",
            nan,
            nan,
            nan,
            s.roll_radps,
            s.pitch_radps,
            s.yaw_radps,
        ),
        Setpoint::Blend(s) => (
            "blend",
            s.hover.roll_rad,
            s.hover.pitch_rad,
            s.hover.heading_rad,
            nan,
            nan,
            nan,
        ),
        _ => ("rate", nan, nan, nan, nan, nan, nan),
    }
}

/// The wind estimate's north and east velocity and their standard deviations, in m/s; NaN
/// without one.
fn wind_fields(wind: Option<WindEstimate>) -> (f32, f32, f32, f32) {
    let Some(wind) = wind else {
        return (f32::NAN, f32::NAN, f32::NAN, f32::NAN);
    };
    (
        wind.velocity_mps.x,
        wind.velocity_mps.y,
        wind.sd_along_mps(Vec2::x()),
        wind.sd_along_mps(Vec2::y()),
    )
}

/// A flight mode as a number: 0 copter, 1 plane, 2 to plane, 3 to copter, 9 other.
fn mode_code(mode: FlightMode) -> u8 {
    match mode {
        FlightMode::Copter => 0,
        FlightMode::Plane => 1,
        FlightMode::ToPlane => 2,
        FlightMode::ToCopter => 3,
        _ => 9,
    }
}

#[cfg(test)]
mod tests;
