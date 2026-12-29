use assert2::check;

use super::*;

const FADE: YawFadeConfig = YawFadeConfig {
    start_mps: 5.0,
    floor: 0.25,
};

fn share_at(config: YawFadeConfig, airspeed_mps: Option<f32>) -> f32 {
    YawFade::new(config).gain_share(&VehicleState {
        airspeed_mps,
        ..Default::default()
    })
}

/// In full up to the start, falling with the square of the airspeed to the floor, and at the
/// floor without a usable airspeed.
#[test]
fn gains_fade_with_the_square_of_airspeed_to_the_floor() {
    // (airspeed, share)
    let cases = [
        (Some(0.0), 1.0),
        (Some(-0.0), 1.0),
        (Some(4.9), 1.0),
        (Some(5.0), 1.0),
        (Some(6.25), 0.64),
        (Some(8.0), 0.390_625),
        (Some(10.0), 0.25),
        (Some(12.0), 0.25),
        (Some(f32::MAX), 0.25),
        (Some(f32::INFINITY), 0.25),
        (Some(f32::NEG_INFINITY), 0.25),
        (Some(-3.0), 0.25),
        (Some(f32::NAN), 0.25),
        (None, 0.25),
    ];
    for (airspeed_mps, expected) in cases {
        let share = share_at(FADE, airspeed_mps);
        check!((share - expected).abs() < 1e-6, "{airspeed_mps:?}: {share}");
    }
}

/// The default flies the gains in full, exactly, at any airspeed and without one.
#[test]
fn default_never_fades() {
    for airspeed_mps in [None, Some(0.0), Some(5.3), Some(30.0), Some(f32::NAN)] {
        check!(
            share_at(YawFadeConfig::default(), airspeed_mps) == 1.0,
            "{airspeed_mps:?}"
        );
    }
}

#[test]
fn validate_rejects_a_start_or_floor_out_of_range() {
    // (start, floor, valid)
    let cases = [
        (5.0, 0.5, true),
        (0.1, 1.0, true),
        (0.0, 0.5, false),
        (-1.0, 0.5, false),
        (f32::NAN, 0.5, false),
        (f32::INFINITY, 0.5, false),
        (5.0, 0.0, false),
        (5.0, -0.1, false),
        (5.0, 1.1, false),
        (5.0, f32::NAN, false),
    ];
    for (start_mps, floor, valid) in cases {
        let config = YawFadeConfig { start_mps, floor };
        check!(config.validate().is_ok() == valid, "{config:?}");
        let mut fade = YawFade::default();
        check!(fade.set_config(config).is_ok() == valid, "{config:?}");
        let kept = if valid {
            config
        } else {
            YawFadeConfig::default()
        };
        check!(*fade.config() == kept, "{config:?}");
    }
}

#[test]
#[should_panic(expected = "invalid YawFadeConfig: floor must be in (0, 1]")]
fn new_panics_on_an_invalid_config() {
    YawFade::new(YawFadeConfig { floor: 0.0, ..FADE });
}
