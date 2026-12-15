use assert2::check;

use super::*;

/// QGC's rate: 40 ms between samples.
const SAMPLE: Duration = Duration::from_millis(40);

fn sticks(x: i16, y: i16, z: i16, r: i16) -> MavMessage {
    MavMessage::MANUAL_CONTROL(MANUAL_CONTROL_DATA {
        x,
        y,
        z,
        r,
        ..MANUAL_CONTROL_DATA::DEFAULT
    })
}

/// Feeds `samples` 40 ms apart; whether each took over.
fn watch(samples: &[MavMessage]) -> Vec<bool> {
    let mut takeover = Takeover::default();
    let start = Instant::now();
    samples
        .iter()
        .enumerate()
        .map(|(i, msg)| takeover.takes_over(msg, start + SAMPLE * i as u32))
        .collect()
}

#[test]
fn a_stick_moved_fast_for_three_samples_takes_over() {
    // 100 per 40 ms is 0.1 of travel in 0.04 s: 2.5/s, past 1/s.
    let ramp = |axis: usize| -> Vec<MavMessage> {
        (0..5)
            .map(|i| {
                let mut values = [0, 0, 500, 0];
                values[axis] += 100 * i;
                sticks(values[0], values[1], values[2], values[3])
            })
            .collect()
    };
    for axis in 0..4 {
        // Sample 0 has no speed; samples 1 to 3 move: the third takes over.
        check!(
            watch(&ramp(axis)) == [false, false, false, true, true],
            "axis {axis}"
        );
    }
    let down: Vec<_> = (0..4).map(|i| sticks(-100 * i, 0, 500, 0)).collect();
    check!(watch(&down) == [false, false, false, true], "either way");
}

#[test]
fn a_stick_reversed_counts_its_new_way_afresh() {
    // Two fast samples one way, then three the other: the third takes over.
    let at = |xs: [i16; 6]| -> Vec<MavMessage> { xs.map(|x| sticks(x, 0, 500, 0)).to_vec() };
    let expected = [false, false, false, false, false, true];
    check!(
        watch(&at([300, 200, 100, 200, 300, 400])) == expected,
        "down, then up"
    );
    check!(
        watch(&at([100, 200, 300, 200, 100, 0])) == expected,
        "up, then down"
    );
}

#[test]
fn a_stick_held_still_or_moved_slowly_does_not() {
    // (samples, why)
    let cases = [
        (
            vec![sticks(0, 0, 500, 0); 10],
            "centered, as the virtual joystick sends",
        ),
        (vec![sticks(800, -300, 900, 200); 10], "held off center"),
        // 30 per 40 ms is 0.75/s: under 1/s.
        (
            (0..10).map(|i| sticks(30 * i, 0, 500, 0)).collect(),
            "slower than the override speed",
        ),
        // Back and forth: each sample fast, never three the same way.
        (
            (0..10)
                .map(|i| sticks(if i % 2 == 0 { 0 } else { 300 }, 0, 500, 0))
                .collect(),
            "jitter",
        ),
        // Two fast samples, then still.
        (
            vec![
                sticks(0, 0, 500, 0),
                sticks(100, 0, 500, 0),
                sticks(200, 0, 500, 0),
                sticks(200, 0, 500, 0),
                sticks(200, 0, 500, 0),
            ],
            "two samples moving",
        ),
        // Invalid axes never move.
        (
            (0..10)
                .map(|_| sticks(i16::MAX, i16::MAX, i16::MAX, i16::MAX))
                .collect(),
            "invalid axes",
        ),
        (
            (0..10)
                .map(|i| sticks(if i % 2 == 0 { i16::MAX } else { 100 * i }, 0, 500, 0))
                .collect(),
            "an axis invalid every other sample",
        ),
    ];
    for (samples, why) in cases {
        check!(watch(&samples).iter().all(|took| !took), "{why}");
    }
}

#[test]
fn a_gap_between_samples_starts_over() {
    let mut takeover = Takeover::default();
    let start = Instant::now();
    let at = |ms: u64| start + Duration::from_millis(ms);
    takeover.takes_over(&sticks(0, 0, 500, 0), at(0));
    takeover.takes_over(&sticks(100, 0, 500, 0), at(40));
    takeover.takes_over(&sticks(200, 0, 500, 0), at(80));
    // Past the gap: no speed read across it, and the runs start over.
    check!(!takeover.takes_over(&sticks(900, 0, 500, 0), at(700)));
    check!(!takeover.takes_over(&sticks(1000, 0, 500, 0), at(740)));
    // A repeated timestamp reads no speed either.
    check!(!takeover.takes_over(&sticks(0, 0, 500, 0), at(740)));
}

#[test]
fn an_offboard_app_or_a_deliberate_command_takes_over() {
    let command = |command| {
        MavMessage::COMMAND_LONG(COMMAND_LONG_DATA {
            command,
            ..COMMAND_LONG_DATA::DEFAULT
        })
    };
    // (message, takes over)
    let cases = [
        (
            MavMessage::SET_POSITION_TARGET_LOCAL_NED(SET_POSITION_TARGET_LOCAL_NED_DATA::DEFAULT),
            true,
        ),
        (
            MavMessage::SET_ATTITUDE_TARGET(SET_ATTITUDE_TARGET_DATA::DEFAULT),
            true,
        ),
        (command(MavCmd::MAV_CMD_COMPONENT_ARM_DISARM), true),
        (command(MavCmd::MAV_CMD_NAV_LAND), true),
        (command(MavCmd::MAV_CMD_DO_VTOL_TRANSITION), true),
        (command(MavCmd::MAV_CMD_MISSION_START), false),
        (command(MavCmd::MAV_CMD_DO_PAUSE_CONTINUE), false),
        (command(MavCmd::MAV_CMD_REQUEST_MESSAGE), false),
        (
            MavMessage::PARAM_REQUEST_LIST(PARAM_REQUEST_LIST_DATA::DEFAULT),
            false,
        ),
    ];
    for (msg, takes) in cases {
        check!(
            Takeover::default().takes_over(&msg, Instant::now()) == takes,
            "{msg:?}"
        );
    }
}
