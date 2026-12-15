use assert2::check;

use super::*;

/// Home at `altitude_m` over the local origin, `None` for no altitude yet.
fn home_at(altitude_m: Option<f32>) -> Home {
    Home {
        position_m: Some([0.0, 0.0].into()),
        altitude_m,
    }
}

#[test]
fn reports_home_and_landed_state_changes_with_height_measured_from_home() {
    use MavLandedState::{
        MAV_LANDED_STATE_IN_AIR as AIR, MAV_LANDED_STATE_ON_GROUND as GROUND,
        MAV_LANDED_STATE_UNDEFINED as UNDEFINED,
    };
    // (armed, home altitude_m, altitude_m, expected (home changed, landed changed), expected
    // landed state)
    let ticks = [
        (true, None, f32::NAN, (true, false), UNDEFINED), // home has no altitude yet: undefined
        (true, Some(10.0), 10.0, (true, true), GROUND),   // home at 10 m: height 0
        (true, Some(10.0), 10.4, (false, false), GROUND), // below the takeoff height over home
        (true, Some(10.0), 12.0, (false, true), AIR),     // took off
        (true, Some(10.0), 11.0, (false, false), AIR),
        (true, Some(10.0), 10.1, (false, true), GROUND), // landed
        (false, Some(10.0), 10.1, (false, false), GROUND),
        (true, Some(30.0), 30.0, (true, false), GROUND), // the next arming's home: height 0 again
        (true, Some(30.0), 30.6, (false, true), AIR),
    ];

    let mut ground = GroundTracker::default();
    for (i, (armed, home_altitude_m, altitude_m, (home, landed), state)) in
        ticks.into_iter().enumerate()
    {
        let changes = ground.update(
            armed,
            ControlMode::Attitude,
            None,
            home_at(home_altitude_m),
            [0.0, 0.0, altitude_m].into(),
        );
        check!(changes == GroundChanges { home, landed }, "tick {i}");
        check!(ground.landed_state() == state, "tick {i}");
    }
    check!(ground.home() == home_at(Some(30.0)));
}

#[test]
fn the_landed_state_needs_only_an_altitude() {
    use MavLandedState::{MAV_LANDED_STATE_IN_AIR as AIR, MAV_LANDED_STATE_ON_GROUND as GROUND};
    let home = Home {
        position_m: None,
        altitude_m: Some(10.0),
    };
    let mut ground = GroundTracker::default();
    for (altitude_m, expected) in [(10.0, GROUND), (12.0, AIR), (10.1, GROUND)] {
        let position_m = [f32::NAN, f32::NAN, altitude_m].into();
        ground.update(true, ControlMode::Attitude, None, home, position_m);
        check!(ground.landed_state() == expected, "{altitude_m} m");
    }
}
