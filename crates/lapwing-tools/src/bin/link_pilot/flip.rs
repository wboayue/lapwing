//! `--flip-degps`: a body-rate flip streamed over the link, then cut, so the flight
//! controller's rate-stream failsafe hands the vehicle to its hold mid-maneuver (#892).
//!
//! After the hover, the pilot raises the axis's full-scale rate (`STAB_FS_RATE_X` or `_Y`) past
//! the flip's rate, since `CopterStabilizer` saturates a body-rate setpoint there (172°/s by
//! default), and waits for the flight controller's echo of the value sent. It then streams
//! `ControlInput::AbsoluteRate` every [`STREAM_PERIOD`] for `--flip-s`, timed from the stream's
//! first command as a count of periods (`--flip-s 0.42`: 42 commands), and goes quiet: heartbeats only, no command and no arm. The flight controller
//! flies the last rate for `FS_RATE_TIMEOUT` (0.2 s by default) more, then holds, so the hold
//! starts about `--flip-s - 0.01 + FS_RATE_TIMEOUT` after the stream's first command.
//!
//! [`FlipRun`] is the sequence alone: it takes the time and the echo as arguments and says what
//! to send each pass; `main` does the I/O and the pacing.

use std::time::Duration;

use clap::ValueEnum;
use lapwing::AbsoluteRateCommand;
use lapwing_link::ParamName;

/// Time between commands while the flip streams.
pub const STREAM_PERIOD: Duration = Duration::from_millis(10);
/// How far past the flip's rate the full-scale rate goes, in deg/s: clear of the saturation, so
/// the setpoint is the rate asked for.
const FULL_SCALE_MARGIN_DEGPS: f32 = 10.0;
/// How long to wait for the full-scale rate's echo, in s: 10 sends at 5 Hz.
const PARAM_TIMEOUT_S: f32 = 2.0;

/// The body axis a flip turns about.
#[derive(Debug, Clone, Copy, PartialEq, Eq, ValueEnum)]
pub enum Axis {
    /// About body `x`: positive rolls right.
    Roll,
    /// About body `y`: positive pitches nose up.
    Pitch,
}

impl Axis {
    /// The param holding this axis's full-scale rate, in deg/s.
    fn full_scale_param(self) -> &'static str {
        match self {
            Axis::Roll => "STAB_FS_RATE_X",
            Axis::Pitch => "STAB_FS_RATE_Y",
        }
    }
}

/// A flip: a body rate about one axis, streamed for a time at a fixed collective.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Flip {
    /// The axis turned about.
    pub axis: Axis,
    /// The body rate, in deg/s, signed as [`Axis`] says.
    pub rate_degps: f32,
    /// How long the stream lasts from its first command, in s, rounded to whole
    /// [`STREAM_PERIOD`]s.
    pub stream_s: f32,
    /// Collective thrust during the stream, 0 to 1.
    pub thrust: f32,
}

impl Flip {
    /// The full-scale rate the flip needs on its axis, in deg/s: past its rate, so the
    /// stabilizer doesn't clip it.
    pub fn full_scale_degps(&self) -> f32 {
        self.rate_degps.abs() + FULL_SCALE_MARGIN_DEGPS
    }

    /// The name of the param holding the axis's full-scale rate.
    pub fn full_scale_param(&self) -> Result<ParamName, FlipError> {
        let name = self.axis.full_scale_param();
        ParamName::try_from(name).map_err(|_| FlipError::Name(name))
    }

    /// How many commands the stream sends: `stream_s` in whole [`STREAM_PERIOD`]s. A count, not
    /// a time compared each pass, so a pass landing on the stream's end can't add one.
    pub fn commands(&self) -> u32 {
        // Saturates on a huge `stream_s`; `parse_stream_s` keeps it finite and at least 1.
        (self.stream_s / STREAM_PERIOD.as_secs_f32()).round() as u32
    }

    /// The command each pass of the stream sends: the rate on its axis, none on the others.
    pub fn command(&self) -> AbsoluteRateCommand {
        let rate_radps = self.rate_degps.to_radians();
        let (roll_radps, pitch_radps) = match self.axis {
            Axis::Roll => (rate_radps, 0.0),
            Axis::Pitch => (0.0, rate_radps),
        };
        AbsoluteRateCommand {
            roll_radps,
            pitch_radps,
            yaw_radps: 0.0,
            thrust: self.thrust,
        }
    }
}

/// What the pilot sends on one pass.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Step {
    /// The hover isn't over: fly the script.
    Fly,
    /// Ask for the full-scale rate and keep flying the script until its echo.
    RaiseRate,
    /// Send the flip's command.
    Stream,
    /// The stream just ended: send nothing from now on. Carries the stream's count of commands
    /// and the times of its first and last, in the run's seconds.
    Cut {
        /// Commands sent.
        commands: u32,
        /// When the first went, in s.
        first_s: f32,
        /// When the last went, in s.
        last_s: f32,
    },
    /// After the cut: send nothing, heartbeats aside, for good.
    Quiet,
}

/// Why a flip didn't fly.
#[derive(Debug, Clone, PartialEq, thiserror::Error)]
pub enum FlipError {
    /// The flight controller kept its value: the flip would be clipped to it.
    #[error("{name} refused {asked} deg/s, kept {current} deg/s")]
    Refused {
        /// The param.
        name: &'static str,
        /// The value sent, in deg/s.
        asked: f32,
        /// The value it kept, in deg/s.
        current: f32,
    },
    /// No echo of the full-scale rate came within the timeout.
    #[error("no answer setting {name} within {PARAM_TIMEOUT_S} s")]
    NoAnswer {
        /// The param.
        name: &'static str,
    },
    /// The param's name doesn't fit a link param name.
    #[error("param name {0} doesn't fit the link")]
    Name(&'static str),
}

/// Where a flip stands.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Phase {
    /// Before the hover ends.
    Hover,
    /// Waiting for the full-scale rate's echo, asked first at `since_s`.
    Raising { since_s: f32, raised: bool },
    /// Streaming since `first_s`; `commands` sent, the last at `last_s`.
    Streaming {
        first_s: f32,
        last_s: f32,
        commands: u32,
    },
    /// Cut: quiet for good.
    Cut,
}

/// A flip's run, pass by pass: hover, raise the full-scale rate, stream, cut.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FlipRun {
    flip: Flip,
    phase: Phase,
}

impl FlipRun {
    /// A flip waiting for the hover to end.
    pub fn new(flip: Flip) -> Self {
        Self {
            flip,
            phase: Phase::Hover,
        }
    }

    /// The flip flown.
    pub fn flip(&self) -> &Flip {
        &self.flip
    }

    /// What to send on the pass at `now_s` (s, any clock that only moves forward), with the
    /// hover over or not. The stream sends [`Flip::commands`] from its own first command,
    /// whenever the hover ended and however long the echo took.
    pub fn step(&mut self, now_s: f32, hover_over: bool) -> Result<Step, FlipError> {
        match self.phase {
            Phase::Hover if !hover_over => Ok(Step::Fly),
            Phase::Hover => {
                self.phase = Phase::Raising {
                    since_s: now_s,
                    raised: false,
                };
                Ok(Step::RaiseRate)
            }
            Phase::Raising { raised: true, .. } => Ok(self.send(now_s, now_s, 0)),
            Phase::Raising { since_s, .. } if now_s - since_s >= PARAM_TIMEOUT_S => {
                Err(FlipError::NoAnswer {
                    name: self.flip.axis.full_scale_param(),
                })
            }
            Phase::Raising { .. } => Ok(Step::RaiseRate),
            Phase::Streaming {
                first_s,
                last_s,
                commands,
            } => {
                if commands < self.flip.commands() {
                    return Ok(self.send(now_s, first_s, commands));
                }
                self.phase = Phase::Cut;
                Ok(Step::Cut {
                    commands,
                    first_s,
                    last_s,
                })
            }
            Phase::Cut => Ok(Step::Quiet),
        }
    }

    /// Takes the flight controller's echo of the full-scale rate, in deg/s: the value sent
    /// raises it (`true` on the echo that does), any other is a refusal. An echo when none is
    /// awaited is ignored (`false`).
    pub fn rate_echo(&mut self, value_degps: f32) -> Result<bool, FlipError> {
        let Phase::Raising {
            since_s,
            raised: false,
        } = self.phase
        else {
            return Ok(false);
        };
        let asked = self.flip.full_scale_degps();
        // The echo of an accepted set is the value sent, bit for bit (`ParamRequest::Set`).
        if value_degps != asked {
            return Err(FlipError::Refused {
                name: self.flip.axis.full_scale_param(),
                asked,
                current: value_degps,
            });
        }
        self.phase = Phase::Raising {
            since_s,
            raised: true,
        };
        Ok(true)
    }

    /// When the next pass is due, in s on `step`'s clock, after a pass at `now_s`: on the
    /// stream's grid, `first + n` × [`STREAM_PERIOD`] after `n` commands, so the stream doesn't
    /// drift with each pass's work; otherwise `interval` after `now_s`.
    pub fn next_pass_s(&self, now_s: f32, interval: Duration) -> f32 {
        match self.phase {
            Phase::Streaming {
                first_s, commands, ..
            } => first_s + commands as f32 * STREAM_PERIOD.as_secs_f32(),
            _ => now_s + interval.as_secs_f32(),
        }
    }

    /// Notes one more command at `now_s` in a stream begun at `first_s`.
    fn send(&mut self, now_s: f32, first_s: f32, commands: u32) -> Step {
        self.phase = Phase::Streaming {
            first_s,
            last_s: now_s,
            commands: commands + 1,
        };
        Step::Stream
    }
}

/// Parses `--flip-degps`: finite and nonzero, in deg/s.
pub fn parse_rate_degps(arg: &str) -> Result<f32, String> {
    let rate_degps = parse_f32(arg)?;
    if !rate_degps.is_finite() || rate_degps == 0.0 {
        return Err(format!("must be finite and nonzero deg/s, got {arg}"));
    }
    Ok(rate_degps)
}

/// Parses `--flip-s`: finite and at least one [`STREAM_PERIOD`], in s.
pub fn parse_stream_s(arg: &str) -> Result<f32, String> {
    let stream_s = parse_f32(arg)?;
    let min_s = STREAM_PERIOD.as_secs_f32();
    if !stream_s.is_finite() || stream_s < min_s {
        return Err(format!("must be finite and at least {min_s} s, got {arg}"));
    }
    Ok(stream_s)
}

/// Parses `--flip-thrust`: from 0 to 1.
pub fn parse_thrust(arg: &str) -> Result<f32, String> {
    let thrust = parse_f32(arg)?;
    if !(0.0..=1.0).contains(&thrust) {
        return Err(format!("must be from 0 to 1, got {arg}"));
    }
    Ok(thrust)
}

fn parse_f32(arg: &str) -> Result<f32, String> {
    arg.trim()
        .parse()
        .map_err(|e| format!("{arg:?} is not a number: {e}"))
}

#[cfg(test)]
mod tests;
