use assert2::check;

use super::*;

/// A failed log write drops the log, so the flight goes on unlogged.
#[test]
fn a_failed_log_write_drops_the_log() {
    let mut log = Some(LogWriter::new(Vec::new(), &LogHeader::new("test", 0)).expect("header"));
    stop_logging(&mut log, &std::io::Error::other("disk full"));
    check!(log.is_none());
}

/// An autotune flight lands once the run ends, however it ends, and not before.
#[test]
fn lands_once_the_autotune_ends() {
    use lapwing::stabilizers::copter::TunedLoop;
    use lapwing::tuning::autotune::{AutotuneAbort, StartError};

    let rows = [
        (AutotuneProgress::Started, Tune::Running),
        (
            AutotuneProgress::StageStarted(TunedLoop::RollRate),
            Tune::Running,
        ),
        (AutotuneProgress::Complete, Tune::Landing),
        (
            AutotuneProgress::StageFailed {
                target: TunedLoop::Roll,
                reason: AutotuneAbort::Tilt,
            },
            Tune::Landing,
        ),
        (AutotuneProgress::Reverted, Tune::Landing),
        (
            AutotuneProgress::Refused(StartError::NotArmed),
            Tune::Landing,
        ),
    ];
    for (progress, expected) in rows {
        check!(Tune::Running.after(progress) == expected, "{progress:?}");
    }
    check!(Tune::Landing.after(AutotuneProgress::Started) == Tune::Landing);
}

#[test]
fn hovers_above_home_then_flies_north_and_holds() {
    let script = Script {
        altitude_m: 5.0,
        distance_m: 10.0,
        hover_s: 10.0,
    };
    let home_m = Vec3::new(3.0, 4.0, 100.0);
    // (elapsed_s, expected (north, east, altitude))
    let cases = [
        (0.0, (3.0, 4.0, 105.0)),
        (9.9, (3.0, 4.0, 105.0)),
        (10.0, (13.0, 4.0, 105.0)),
        (600.0, (13.0, 4.0, 105.0)), // holds there
    ];
    for (elapsed_s, (north, east, altitude)) in cases {
        let waypoint = script.waypoint(home_m, elapsed_s);
        check!(
            (
                waypoint.position_m.x,
                waypoint.position_m.y,
                waypoint.altitude_m
            ) == (north, east, altitude),
            "{elapsed_s} s"
        );
        check!(waypoint.cruise_speed_mps == CRUISE_SPEED_MPS);
        check!(waypoint.velocity_mps.is_none(), "stops on each point");
    }
}

/// The flip's flags: valid lines parse into the flip, and its options need `--flip-degps`,
/// conflict with `--autotune`, and hold their ranges.
#[test]
fn parses_a_flip_line() {
    let parse = |line: &str| Args::try_parse_from(line.split_whitespace());
    let args = parse("link_pilot --flip-degps 360 --flip-s 0.42").expect("parses");
    check!(
        args.flip()
            == Some(Flip {
                axis: Axis::Roll,
                rate_degps: 360.0,
                stream_s: 0.42,
                thrust: 0.453,
            })
    );
    let args =
        parse("link_pilot --flip-degps -170 --flip-axis pitch --flip-thrust 0.5").expect("parses");
    check!(
        args.flip()
            .map(|flip| (flip.axis, flip.rate_degps, flip.stream_s, flip.thrust))
            == Some((Axis::Pitch, -170.0, 0.5, 0.5))
    );
    check!(parse("link_pilot").expect("parses").flip().is_none());

    let rejected = [
        "link_pilot --flip-s 0.42",
        "link_pilot --flip-axis pitch",
        "link_pilot --flip-thrust 0.5",
        "link_pilot --flip-degps 360 --autotune",
        "link_pilot --flip-degps 0",
        "link_pilot --flip-degps NaN",
        "link_pilot --flip-degps inf",
        "link_pilot --flip-degps 360 --flip-thrust -0.1",
        "link_pilot --flip-degps 360 --flip-thrust 1.1",
        "link_pilot --flip-degps 360 --flip-s 0",
        "link_pilot --flip-degps 360 --flip-s NaN",
        "link_pilot --flip-degps 360 --flip-axis yaw",
    ];
    for line in rejected {
        check!(parse(line).is_err(), "{line}");
    }
}

/// A flip prints its stream's first command and its cut, once each.
#[test]
fn prints_the_stream_start_and_cut() {
    let flip = Flip {
        axis: Axis::Roll,
        rate_degps: 360.0,
        stream_s: 0.42,
        thrust: 0.453,
    };
    let cut = Step::Cut {
        commands: 42,
        first_s: 45.471,
        last_s: 45.881,
    };
    // (last, step, line)
    let rows = [
        (
            Some(Step::RaiseRate),
            Step::Stream,
            Some("flip: stream start at 45.471 s (roll 360 deg/s, thrust 0.453)"),
        ),
        (Some(Step::Stream), Step::Stream, None),
        (
            Some(Step::Stream),
            cut,
            Some("flip: stream cut at 45.881 s (42 commands over 0.410 s)"),
        ),
        (Some(cut), Step::Quiet, None),
        (None, Step::Fly, None),
        (Some(Step::Fly), Step::RaiseRate, None),
    ];
    for (last, step, line) in rows {
        check!(
            flip_line(&flip, last, step, 45.471).as_deref() == line,
            "{step:?}"
        );
    }
    let pitch = Flip {
        axis: Axis::Pitch,
        rate_degps: -170.0,
        ..flip
    };
    check!(
        flip_line(&pitch, None, Step::Stream, 1.0).as_deref()
            == Some("flip: stream start at 1.000 s (pitch -170 deg/s, thrust 0.453)")
    );
}

/// No answer to the full-scale rate's set exits 3, as `fc_diag`'s no answer; anything else 1.
#[test]
fn exits_3_on_no_answer_else_1() {
    let no_answer: Box<dyn std::error::Error> = Box::new(FlipError::NoAnswer {
        name: "STAB_FS_RATE_X",
    });
    let refused: Box<dyn std::error::Error> = Box::new(FlipError::Refused {
        name: "STAB_FS_RATE_X",
        asked: 370.0,
        current: 171.9,
    });
    let other: Box<dyn std::error::Error> = "link down".into();
    check!(exit_status(no_answer.as_ref()) == ExitCode::from(3));
    check!(exit_status(refused.as_ref()) == ExitCode::FAILURE);
    check!(exit_status(other.as_ref()) == ExitCode::FAILURE);
}
