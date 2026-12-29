use assert2::check;

use super::*;
use crate::guidance::vtol::{TailsitterGuidance, TailsitterGuidanceConfig};
use crate::tuning::ProbeStatus;
use crate::tuning::probe::test_buffer;
use crate::{AttitudeSetpoint, BodyRateSetpoint, PlaneSetpoint};

const DT: f32 = 0.004;

fn hover_setpoint() -> Setpoint {
    Setpoint::Attitude(AttitudeSetpoint {
        roll_rad: 0.2,
        thrust: 0.5,
        ..Default::default()
    })
}

fn plane_setpoint() -> Setpoint {
    Setpoint::Plane(PlaneSetpoint {
        roll_rad: 0.2,
        thrust: 0.5,
        ..Default::default()
    })
}

/// Each setpoint flies on its side, the same as that side alone.
#[test]
fn dispatches_each_setpoint_to_its_side() {
    let config = TailsitterStabilizerConfig::default();
    let state = VehicleState::default();
    let hover_rates = Setpoint::BodyRate(BodyRateSetpoint {
        roll_radps: 1.0,
        thrust: 0.5,
        ..Default::default()
    });
    for setpoint in [hover_setpoint(), hover_rates] {
        let ours = TailsitterStabilizer::new(config).stabilize(DT, &setpoint, &state);
        let alone =
            View::tailsitter(CopterStabilizer::new(config.hover)).stabilize(DT, &setpoint, &state);
        check!(ours == alone, "{setpoint:?}");
    }
    let plane_rates = Setpoint::PlaneRate(BodyRateSetpoint {
        roll_radps: 1.0,
        thrust: 0.5,
        ..Default::default()
    });
    for setpoint in [plane_setpoint(), plane_rates] {
        let ours = TailsitterStabilizer::new(config).stabilize(DT, &setpoint, &state);
        let alone = PlaneStabilizer::new(config.plane).stabilize(DT, &setpoint, &state);
        check!(ours == alone, "{setpoint:?}");
    }
}

/// Switching sides primes the incoming side: the plane side's integral from earlier plane
/// flight doesn't survive a stretch of hover.
#[test]
fn switching_sides_primes_the_incoming_one() {
    let mut config = TailsitterStabilizerConfig::default();
    config.plane.rate.roll = crate::controllers::RateGains {
        p: 0.0,
        i: 1.0,
        ff: 0.0,
    };
    let state = VehicleState::default();
    let roll = Setpoint::PlaneRate(BodyRateSetpoint {
        roll_radps: 1.0,
        thrust: 0.5,
        ..Default::default()
    });
    let hold = Setpoint::PlaneRate(BodyRateSetpoint {
        thrust: 0.5,
        ..Default::default()
    });

    let mut stabilizer = TailsitterStabilizer::new(config);
    for _ in 0..50 {
        stabilizer.stabilize(DT, &roll, &state);
    }
    // Staying on the plane side, the integral holds a roll moment.
    check!(stabilizer.stabilize(DT, &hold, &state).moments.x > 0.0);

    stabilizer.stabilize(DT, &hover_setpoint(), &state);
    check!(stabilizer.stabilize(DT, &hold, &state).moments.x == 0.0);
}

/// Saturation comes from the side that flew.
#[test]
fn saturation_from_the_active_side() {
    let mut stabilizer = TailsitterStabilizer::new(TailsitterStabilizerConfig::default());
    let state = VehicleState::default();
    let steep_bank = Setpoint::Plane(PlaneSetpoint {
        roll_rad: 1.5,
        thrust: 0.5,
        ..Default::default()
    });
    stabilizer.stabilize(DT, &steep_bank, &state);
    check!(stabilizer.saturation().tilt);
    stabilizer.stabilize(DT, &hover_setpoint(), &state);
    check!(!stabilizer.saturation().tilt);
}

/// Params chain hover then plane, and a write lands in `config()`.
#[test]
fn params_chain_the_parts() {
    let mut stabilizer = TailsitterStabilizer::new(TailsitterStabilizerConfig::default());
    check!(stabilizer.param_name(0) == Some("STAB_RATE_RLL_P"));
    check!(stabilizer.set_param("PSTAB_ASPD_TRIM", 12.0).is_ok());
    check!(stabilizer.config().plane.trim_airspeed_mps == 12.0);
    check!(stabilizer.set_param("PSTAB_ASPD_TRIM", -1.0).is_err());
    check!(stabilizer.config().plane.trim_airspeed_mps == 12.0);
}

/// [`fading`]'s fade: a quarter of the gains at the floor.
const FADE: YawFadeConfig = YawFadeConfig {
    start_mps: 5.0,
    floor: 0.25,
};

/// A tailsitter's stabilizer that fades its hover yaw gains.
fn fading() -> TailsitterStabilizer {
    TailsitterStabilizer::new(TailsitterStabilizerConfig {
        yaw_fade: FADE,
        ..Default::default()
    })
}

/// Hovering nose up at `airspeed_mps`.
fn at_airspeed(airspeed_mps: Option<f32>) -> VehicleState {
    VehicleState {
        attitude: crate::view::tailsitter_rotation().inverse(),
        airspeed_mps,
        ..Default::default()
    }
}

/// Rates about all three hover axes, small enough that no moment clips.
fn hover_turn() -> Setpoint {
    Setpoint::BodyRate(BodyRateSetpoint {
        roll_radps: 0.5,
        pitch_radps: 0.5,
        yaw_radps: 1.0,
        thrust: 0.5,
        ..Default::default()
    })
}

/// Airspeed fades the hover's yaw moment, the elevons apart (airplane roll), and leaves the
/// other two axes and the thrust as they are.
#[test]
fn airspeed_fades_the_hover_yaw_alone() {
    let in_full = fading().stabilize(DT, &hover_turn(), &at_airspeed(Some(0.0)));
    // (airspeed, share of the yaw gains)
    for (airspeed_mps, share) in [
        (Some(4.0), 1.0),
        (Some(6.25), 0.64),
        (Some(20.0), 0.25),
        (Some(f32::INFINITY), 0.25),
        (Some(f32::NAN), 0.25),
        (None, 0.25),
    ] {
        let output = fading().stabilize(DT, &hover_turn(), &at_airspeed(airspeed_mps));
        let flown = output.moments.x / in_full.moments.x;
        check!((flown - share).abs() < 1e-5, "{airspeed_mps:?}: {flown}");
        // The view's rotation rounds a little of the yaw onto the others.
        let others = output.moments.yz() - in_full.moments.yz();
        check!(others.amax() < 1e-6, "{airspeed_mps:?}: {others}");
        check!(output.thrust == in_full.thrust, "{airspeed_mps:?}");
    }
}

/// The yaw trim the I term holds stays through the fade: on zero rate error the moment doesn't
/// step as the airspeed comes and goes.
#[test]
fn fading_keeps_the_yaw_trim_held() {
    let mut stabilizer = fading();
    for _ in 0..100 {
        stabilizer.stabilize(DT, &hover_turn(), &at_airspeed(Some(0.0)));
    }
    let hold = Setpoint::BodyRate(BodyRateSetpoint {
        thrust: 0.5,
        ..Default::default()
    });
    let held = stabilizer
        .stabilize(DT, &hold, &at_airspeed(Some(0.0)))
        .moments
        .x;
    check!(held.abs() > 0.01);
    for airspeed_mps in [Some(20.0), None, Some(0.0)] {
        let moment = stabilizer
            .stabilize(DT, &hold, &at_airspeed(airspeed_mps))
            .moments
            .x;
        check!(moment == held, "{airspeed_mps:?}");
    }
}

/// An autotune probe in a hover flies the yaw gains in full with no airspeed; the forward ramp
/// fades them with a probe running, and so does a hover once the probe has ended.
#[test]
fn a_hover_probe_flies_the_yaw_gains_in_full() {
    let attitude = |transition| {
        Setpoint::Attitude(AttitudeSetpoint {
            heading_rad: 0.2,
            thrust: 0.5,
            transition,
            ..Default::default()
        })
    };
    let yaw_moment = |probe: bool, stop: bool, setpoint: Setpoint, airspeed_mps| {
        let mut stabilizer = fading();
        if probe {
            // On roll: it leaves the yaw setpoint alone.
            let step = ProbeConfig::Step(crate::tuning::autotune::COPTER_RATE_STEP);
            stabilizer.start_probe(TunedLoop::RollRate, step, test_buffer());
        }
        if stop {
            // Plane flight interrupts it, still held for its owner to collect.
            stabilizer.stabilize(DT, &plane_setpoint(), &VehicleState::default());
        }
        stabilizer
            .stabilize(DT, &setpoint, &at_airspeed(airspeed_mps))
            .moments
            .x
    };
    let in_full = yaw_moment(false, false, attitude(false), Some(0.0));
    // (row, probe, interrupted, forward ramp, share)
    for (row, probe, stop, ramp, share) in [
        ("no probe", false, false, false, 0.25),
        ("probe", true, false, false, 1.0),
        ("probe on the ramp", true, false, true, 0.25),
        ("ended probe", true, true, false, 0.25),
    ] {
        let flown = yaw_moment(probe, stop, attitude(ramp), None) / in_full;
        check!((flown - share).abs() < 1e-5, "{row}: {flown}");
    }
}

/// The yaw fade's params sit between the hover's and the plane's, and a write lands in
/// `config()` and flies.
#[test]
fn yaw_fade_params_reach_the_config() {
    let mut stabilizer = TailsitterStabilizer::new(TailsitterStabilizerConfig::default());
    let state = VehicleState::default();
    let in_full = stabilizer.stabilize(DT, &hover_turn(), &state).moments.x;
    let first = CopterStabilizer::new(CopterStabilizerConfig::default()).param_count();
    check!(stabilizer.param_name(first) == Some("STAB_FADE_ASPD"));
    check!(stabilizer.param_at(first) == Some(DEFAULT_YAW_FADE_START_MPS));
    check!(stabilizer.param_name(first + 2) == Some("PSTAB_RLL_P"));
    // The count ends at the last param.
    let count = stabilizer.param_count();
    check!(stabilizer.param_name(count - 1) == Some("PSTAB_THR_EXPO"));
    check!(stabilizer.param_name(count).is_none());

    check!(stabilizer.set_param("STAB_FADE_MIN", 0.5).is_ok());
    check!(stabilizer.config().yaw_fade.floor == 0.5);
    check!(stabilizer.set_param("STAB_FADE_MIN", 0.0).is_err());
    check!(stabilizer.config().yaw_fade.floor == 0.5);

    stabilizer.prime(&state);
    let faded = stabilizer.stabilize(DT, &hover_turn(), &state).moments.x;
    check!((faded / in_full - 0.5).abs() < 1e-5);

    // The whole config at once reaches the fade too.
    let config = TailsitterStabilizerConfig {
        yaw_fade: FADE,
        ..Default::default()
    };
    check!(stabilizer.set_config(config).is_ok());
    stabilizer.prime(&state);
    let faded = stabilizer.stabilize(DT, &hover_turn(), &state).moments.x;
    check!((faded / in_full - 0.25).abs() < 1e-5);
}

/// Autotune probes the hover side in its view, where nose-up hover is level to the
/// supervisor, and the plane side in the airplane frame.
#[test]
fn probes_run_in_their_sides_frame() {
    let stabilizer = TailsitterStabilizer::new(TailsitterStabilizerConfig::default());
    check!(Tunable::<TunedLoop>::probe_frame(&stabilizer) == crate::view::tailsitter_rotation());
    check!(Tunable::<PlaneLoop>::probe_frame(&stabilizer) == UnitQuaternion::identity());
}

/// The probe's status after one tick on `then`, from a probe on `side` started while that
/// side flew.
fn probe_after(side: ProbedSide, then: &Setpoint) -> Option<ProbeStatus> {
    let mut stabilizer = TailsitterStabilizer::new(TailsitterStabilizerConfig::default());
    let state = VehicleState::default();
    let step = ProbeConfig::Step(crate::tuning::autotune::COPTER_RATE_STEP);
    match side {
        ProbedSide::Hover => {
            stabilizer.stabilize(DT, &hover_setpoint(), &state);
            stabilizer.start_probe(TunedLoop::RollRate, step, test_buffer());
            stabilizer.stabilize(DT, then, &state);
            Tunable::<TunedLoop>::probe(&stabilizer).map(|(_, status)| status)
        }
        ProbedSide::Plane => {
            stabilizer.stabilize(DT, &plane_setpoint(), &state);
            stabilizer.start_probe(PlaneLoop::RollRate, step, test_buffer());
            stabilizer.stabilize(DT, then, &state);
            Tunable::<PlaneLoop>::probe(&stabilizer).map(|(_, status)| status)
        }
    }
}

#[derive(Clone, Copy, Debug)]
enum ProbedSide {
    Hover,
    Plane,
}

/// A probe flies only while its side does: the other side's setpoint, or a transition ramp
/// on the plane side, interrupts it.
#[test]
fn probes_fly_only_on_their_side() {
    let transition = Setpoint::Plane(PlaneSetpoint {
        transition: true,
        thrust: 0.5,
        ..Default::default()
    });
    for (side, then, interrupted) in [
        (ProbedSide::Hover, hover_setpoint(), false),
        (ProbedSide::Hover, plane_setpoint(), true),
        (ProbedSide::Plane, plane_setpoint(), false),
        (ProbedSide::Plane, hover_setpoint(), true),
        (ProbedSide::Plane, transition, true),
    ] {
        let status = probe_after(side, &then);
        check!(
            (status == Some(ProbeStatus::Interrupted)) == interrupted,
            "{side:?} then {then:?}: {status:?}"
        );
        check!(status.is_some(), "{side:?} then {then:?}");
    }
}

/// Guidance and stabilizer param names are unique across the tailsitter's six tables, and
/// fit MAVLink's 16 bytes.
#[test]
fn tailsitter_param_names_are_unique_and_short() {
    let guidance = TailsitterGuidance::new(TailsitterGuidanceConfig::default());
    let stabilizer = TailsitterStabilizer::new(TailsitterStabilizerConfig::default());
    let mut names: Vec<&str> = (0..guidance.param_count())
        .filter_map(|i| guidance.param_name(i))
        .chain((0..stabilizer.param_count()).filter_map(|i| stabilizer.param_name(i)))
        .collect();
    check!(names.iter().all(|n| n.len() <= crate::params::MAX_NAME_LEN));
    let count = names.len();
    names.sort_unstable();
    names.dedup();
    check!(names.len() == count);
}

/// No part's param is disarmed only, so the composite reports none, past its last included.
/// Which part answers is `params::requires_disarmed_in`'s, tested there.
#[test]
fn tailsitter_stabilizer_reports_no_disarmed_only_params() {
    let composite = TailsitterStabilizer::new(TailsitterStabilizerConfig::default());
    let disarmed_only: Vec<usize> = (0..=composite.param_count())
        .filter(|&i| composite.requires_disarmed(i))
        .collect();
    check!(disarmed_only.is_empty());
}

/// A config error names every section it sits in, so a hover rate gain and a hover angle gain
/// read apart (#1015).
#[test]
fn validate_names_the_full_path_of_a_bad_value() {
    type Corrupt = fn(&mut TailsitterStabilizerConfig);
    // (corrupt, path)
    let cases: [(Corrupt, &str); 4] = [
        (
            |c| c.hover.body_rate.roll_gains.p = -1.0,
            "hover.body_rate.roll_gains.p must be non-negative and finite",
        ),
        (
            |c| c.hover.attitude.roll_gains.p = -1.0,
            "hover.attitude.roll_gains.p must be non-negative and finite",
        ),
        (
            |c| c.yaw_fade.floor = 0.0,
            "yaw_fade.floor must be in (0, 1]",
        ),
        (
            |c| c.plane.rate.roll.p = -1.0,
            "plane.rate.roll.p must be non-negative and finite",
        ),
    ];
    for (corrupt, path) in cases {
        let mut config = TailsitterStabilizerConfig::default();
        corrupt(&mut config);
        let error = config.validate().expect_err(path);
        check!(error.to_string() == path);
    }
}
