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
