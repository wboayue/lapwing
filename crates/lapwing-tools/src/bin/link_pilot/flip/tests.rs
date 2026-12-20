use std::time::Duration;

use approx::assert_relative_eq;
use assert2::check;

use super::*;

/// A roll flip at 360°/s for `stream_s`.
fn roll(stream_s: f32) -> Flip {
    Flip {
        axis: Axis::Roll,
        rate_degps: 360.0,
        stream_s,
        thrust: 0.453,
    }
}

/// Flies `flip` pass by pass until it has been quiet a while: the hover ends at `hover_end_s`,
/// the echo comes `echo_delay_s` after the first ask, passes outside the stream are
/// `interval_s` apart, and every pass comes `late_s` after it was due (a sleep's overshoot).
/// Returns each pass's time and step.
fn fly(
    flip: Flip,
    hover_end_s: f32,
    echo_delay_s: f32,
    interval_s: f32,
    late_s: f32,
) -> Vec<(f32, Step)> {
    let mut run = FlipRun::new(flip);
    let interval = Duration::from_secs_f32(interval_s);
    let mut asked_s = None;
    let mut passes = Vec::new();
    let mut now_s = 0.0;
    while passes
        .iter()
        .filter(|(_, step)| *step == Step::Quiet)
        .count()
        < 5
    {
        if let Some(asked_s) = asked_s
            && now_s >= asked_s + echo_delay_s
        {
            run.rate_echo(flip.full_scale_degps()).expect("accepted");
        }
        let step = run.step(now_s, now_s >= hover_end_s).expect("flies");
        if step == Step::RaiseRate && asked_s.is_none() {
            asked_s = Some(now_s);
        }
        passes.push((now_s, step));
        // A pass due in the past comes at once, as `main`'s sleep does.
        now_s = run.next_pass_s(now_s, interval).max(now_s) + late_s;
        assert!(now_s < 600.0, "never went quiet");
    }
    passes
}

/// The stream lasts `stream_s` from its own first command, at the stream's period, whenever
/// the hover ended, however long the echo took, and whatever the passes around it: the same
/// count of commands every row (box 3 of #907).
#[test]
fn stream_length_runs_from_its_first_command() {
    let flip = roll(0.41);
    // (hover_end_s, echo_delay_s, interval_s, late_s)
    let rows = [
        (45.0, 0.0, 0.2, 0.0),
        (45.0, 0.41, 0.2, 0.0),
        (45.0, 1.9, 0.2, 0.0),
        (10.13, 0.41, 0.2, 0.004),
        (45.0, 0.25, 0.05, 0.002),
        (3.0, 1.0, 0.31, 0.004),
    ];
    for row @ (hover_end_s, echo_delay_s, interval_s, late_s) in rows {
        let passes = fly(flip, hover_end_s, echo_delay_s, interval_s, late_s);
        let streamed: Vec<f32> = passes
            .iter()
            .filter(|(_, step)| *step == Step::Stream)
            .map(|(now_s, _)| *now_s)
            .collect();
        check!(streamed.len() == 41, "{row:?}");
        let first_s = streamed[0];
        check!(
            first_s >= hover_end_s + echo_delay_s,
            "{row:?}: after the echo"
        );
        for (n, now_s) in streamed.iter().enumerate() {
            let due_s = first_s + n as f32 * STREAM_PERIOD.as_secs_f32();
            check!(
                (now_s - due_s).abs() <= late_s + 1e-4,
                "{row:?}: on the grid"
            );
        }
        let cut = passes
            .iter()
            .position(|(_, step)| matches!(step, Step::Cut { .. }));
        let Some(cut) = cut else {
            panic!("{row:?}: no cut");
        };
        check!(
            passes[cut].1
                == Step::Cut {
                    commands: 41,
                    first_s,
                    last_s: streamed[40],
                },
            "{row:?}"
        );
        check!(passes[cut].0 > streamed[40], "{row:?}");
        check!(
            passes[cut + 1..]
                .iter()
                .all(|(_, step)| *step == Step::Quiet),
            "{row:?}"
        );
    }
}

/// No command streams before the full-scale rate's echo: until then the pilot asks for it
/// and flies the script.
#[test]
fn raises_the_rate_before_streaming() {
    let mut run = FlipRun::new(roll(0.42));
    check!(run.step(0.0, false) == Ok(Step::Fly));
    check!(run.step(0.2, true) == Ok(Step::RaiseRate));
    check!(run.step(0.4, true) == Ok(Step::RaiseRate));
    check!(run.rate_echo(370.0) == Ok(true));
    check!(run.step(0.6, true) == Ok(Step::Stream));
    // A second echo of the same set changes nothing.
    check!(run.rate_echo(370.0) == Ok(false));
    check!(run.step(0.61, true) == Ok(Step::Stream));
}

/// An echo before the pilot asked is ignored: it isn't the answer.
#[test]
fn ignores_an_echo_before_asking() {
    let mut run = FlipRun::new(roll(0.42));
    check!(run.rate_echo(172.0) == Ok(false));
    check!(run.step(0.0, true) == Ok(Step::RaiseRate));
}

/// With no echo the flip gives up past the timeout rather than streaming a clipped rate.
#[test]
fn gives_up_without_an_echo() {
    let mut run = FlipRun::new(roll(0.42));
    check!(run.step(45.0, true) == Ok(Step::RaiseRate));
    check!(run.step(46.95, true) == Ok(Step::RaiseRate));
    check!(
        run.step(47.05, true)
            == Err(FlipError::NoAnswer {
                name: "STAB_FS_RATE_X"
            })
    );
}

/// An echo of another value is a refusal: the flip ends with what the vehicle kept.
#[test]
fn refused_rate_ends_the_flip() {
    let mut run = FlipRun::new(roll(0.42));
    check!(run.step(45.0, true) == Ok(Step::RaiseRate));
    check!(
        run.rate_echo(171.9) // 3 rad/s
            == Err(FlipError::Refused {
                name: "STAB_FS_RATE_X",
                asked: 370.0,
                current: 171.9,
            })
    );
    check!(run.step(45.2, true) == Ok(Step::RaiseRate), "never streams");
}

/// Once cut, the flip stays quiet for good: a link that comes back can't resume it.
#[test]
fn stays_quiet_after_the_cut() {
    let mut run = FlipRun::new(roll(0.02));
    check!(run.step(0.0, true) == Ok(Step::RaiseRate));
    check!(run.rate_echo(370.0) == Ok(true));
    check!(run.step(0.2, true) == Ok(Step::Stream));
    check!(run.step(0.21, true) == Ok(Step::Stream));
    check!(matches!(
        run.step(0.22, true),
        Ok(Step::Cut { commands: 2, .. })
    ));
    for now_s in [0.23, 1.0, 600.0] {
        check!(run.step(now_s, true) == Ok(Step::Quiet), "{now_s} s");
        check!(run.step(now_s, false) == Ok(Step::Quiet), "{now_s} s");
    }
    check!(run.rate_echo(370.0) == Ok(false));
}

/// The command carries the rate on its axis, signed as asked, the others zero, and the
/// flip's thrust.
#[test]
fn flip_command_carries_axis_sign_and_thrust() {
    let rate_radps = 360_f32.to_radians();
    // (axis, rate_degps, (roll_radps, pitch_radps))
    let rows = [
        (Axis::Roll, 360.0, (rate_radps, 0.0)),
        (Axis::Roll, -360.0, (-rate_radps, 0.0)),
        (Axis::Pitch, 360.0, (0.0, rate_radps)),
        (Axis::Pitch, -360.0, (0.0, -rate_radps)),
    ];
    for (axis, rate_degps, (roll_radps, pitch_radps)) in rows {
        let flip = Flip {
            axis,
            rate_degps,
            stream_s: 0.42,
            thrust: 0.6,
        };
        let command = flip.command();
        assert_relative_eq!(command.roll_radps, roll_radps);
        assert_relative_eq!(command.pitch_radps, pitch_radps);
        check!(command.yaw_radps == 0.0, "{axis:?} {rate_degps}");
        check!(command.thrust == 0.6, "{axis:?} {rate_degps}");
    }
}

/// The full-scale rate goes on the flip's axis, past the rate's size whatever its sign.
#[test]
fn raises_the_axis_full_scale_past_the_rate() {
    // (axis, rate_degps, param, full_scale_degps)
    let rows = [
        (Axis::Roll, 360.0, "STAB_FS_RATE_X", 370.0),
        (Axis::Roll, -720.0, "STAB_FS_RATE_X", 730.0),
        (Axis::Pitch, 170.0, "STAB_FS_RATE_Y", 180.0),
    ];
    for (axis, rate_degps, param, full_scale_degps) in rows {
        let flip = Flip {
            axis,
            rate_degps,
            ..roll(0.42)
        };
        let name = flip.full_scale_param().expect("fits");
        check!(name.as_str() == param, "{axis:?}");
        check!(
            flip.full_scale_degps() == full_scale_degps,
            "{axis:?} {rate_degps}"
        );
    }
}

/// The stream's passes come on its own 10 ms grid; every other pass at the interval.
#[test]
fn streams_at_10_ms_else_at_the_interval() {
    let interval = Duration::from_millis(200);
    let mut run = FlipRun::new(roll(0.42));
    check!(run.step(1.0, false) == Ok(Step::Fly));
    assert_relative_eq!(run.next_pass_s(1.0, interval), 1.2);
    check!(run.step(1.2, true) == Ok(Step::RaiseRate));
    assert_relative_eq!(run.next_pass_s(1.2, interval), 1.4);
    run.rate_echo(370.0).expect("accepted");
    check!(run.step(1.4, true) == Ok(Step::Stream));
    assert_relative_eq!(run.next_pass_s(1.4, interval), 1.41);
    // A late pass doesn't push the grid.
    check!(run.step(1.413, true) == Ok(Step::Stream));
    assert_relative_eq!(run.next_pass_s(1.413, interval), 1.42);
}

/// Each flag's range: a usage error outside it.
#[test]
fn parses_the_flip_flags_in_range() {
    type Parse = fn(&str) -> Result<f32, String>;
    // (parser, arg, ok)
    let rows: [(Parse, &str, bool); 16] = [
        (parse_rate_degps, "360", true),
        (parse_rate_degps, "-170", true),
        (parse_rate_degps, "0", false),
        (parse_rate_degps, "NaN", false),
        (parse_rate_degps, "inf", false),
        (parse_rate_degps, "fast", false),
        (parse_stream_s, "0.42", true),
        (parse_stream_s, "0.01", true),
        (parse_stream_s, "0", false),
        (parse_stream_s, "NaN", false),
        (parse_stream_s, "inf", false),
        (parse_thrust, "0", true),
        (parse_thrust, "1", true),
        (parse_thrust, "-0.1", false),
        (parse_thrust, "1.1", false),
        (parse_thrust, "NaN", false),
    ];
    for (parse, arg, ok) in rows {
        check!(parse(arg).is_ok() == ok, "{arg}");
    }
}

/// A stream whose length is a whole count of periods sends that count, even with passes
/// exactly on time: the 43rd pass of a 0.42 s stream lands on its end, and isn't a command.
#[test]
fn stream_sends_its_length_in_whole_periods() {
    // (stream_s, hover_end_s, commands)
    let rows = [
        (0.42, 45.0, 42),
        (0.42, 120.0, 42),
        (0.3, 300.0, 30),
        (0.01, 45.0, 1),
        (0.414, 45.0, 41),
        (0.416, 45.0, 42),
    ];
    for row @ (stream_s, hover_end_s, commands) in rows {
        let passes = fly(roll(stream_s), hover_end_s, 0.0, 0.2, 0.0);
        let streamed = passes
            .iter()
            .filter(|(_, step)| *step == Step::Stream)
            .count();
        check!(streamed == commands, "{row:?}");
    }
}
