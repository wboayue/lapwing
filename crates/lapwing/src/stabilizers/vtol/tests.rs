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

/// Guidance and stabilizer param names are unique across the tailsitter's five tables, and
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
    let cases: [(Corrupt, &str); 3] = [
        (
            |c| c.hover.body_rate.roll_gains.p = -1.0,
            "hover.body_rate.roll_gains.p must be non-negative and finite",
        ),
        (
            |c| c.hover.attitude.roll_gains.p = -1.0,
            "hover.attitude.roll_gains.p must be non-negative and finite",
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
