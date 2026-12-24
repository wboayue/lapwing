use approx::assert_relative_eq;
use assert2::check;

use super::*;
use crate::airframes;

fn model() -> TailsitterModel {
    airframes::tailsitter().model
}

#[test]
fn rejects_out_of_range_parameters() {
    // (case, model, error)
    let cases = [
        (
            "wing",
            TailsitterModel {
                wing: FixedWingModel {
                    mass_kg: 0.0,
                    ..model().wing
                },
                ..model()
            },
            ModelError::NotPositive("mass_kg"),
        ),
        (
            "arm",
            TailsitterModel {
                motor_arm_m: -0.1,
                ..model()
            },
            ModelError::NotPositive("motor_arm_m"),
        ),
        (
            "disc",
            TailsitterModel {
                prop_wash: PropWash {
                    disc_area_m2: f32::NAN,
                    ..model().prop_wash
                },
                ..model()
            },
            ModelError::NotPositive("prop_wash.disc_area_m2"),
        ),
        (
            "fraction above 1",
            TailsitterModel {
                prop_wash: PropWash {
                    surface_fraction: 1.5,
                    ..model().prop_wash
                },
                ..model()
            },
            ModelError::NotFraction("prop_wash.surface_fraction"),
        ),
        (
            "fraction negative",
            TailsitterModel {
                prop_wash: PropWash {
                    surface_fraction: -0.1,
                    ..model().prop_wash
                },
                ..model()
            },
            ModelError::NotFraction("prop_wash.surface_fraction"),
        ),
        (
            "roll fraction negative",
            TailsitterModel {
                prop_wash: PropWash {
                    roll_fraction: -0.1,
                    ..model().prop_wash
                },
                ..model()
            },
            ModelError::NotFraction("prop_wash.roll_fraction"),
        ),
        (
            "damping fraction above 1",
            TailsitterModel {
                prop_wash: PropWash {
                    damping_fraction: 1.5,
                    ..model().prop_wash
                },
                ..model()
            },
            ModelError::NotFraction("prop_wash.damping_fraction"),
        ),
        (
            "sink loss zero",
            TailsitterModel {
                prop_wash: PropWash {
                    sink_loss: 0.0,
                    ..model().prop_wash
                },
                ..model()
            },
            ModelError::NotPositive("prop_wash.sink_loss"),
        ),
        (
            "pitch moment not finite",
            TailsitterModel {
                prop_wash: PropWash {
                    pitch_moment: f32::INFINITY,
                    ..model().prop_wash
                },
                ..model()
            },
            ModelError::NotFinite("prop_wash.pitch_moment"),
        ),
        (
            "stall pitch moment not finite",
            TailsitterModel {
                prop_wash: PropWash {
                    stall_pitch_moment: f32::NAN,
                    ..model().prop_wash
                },
                ..model()
            },
            ModelError::NotFinite("prop_wash.stall_pitch_moment"),
        ),
        (
            "elevator force arm negative",
            TailsitterModel {
                belly: BellyForces {
                    elevator_force_arm_m: -0.1,
                    ..BellyForces::default()
                },
                ..model()
            },
            ModelError::Negative("belly.elevator_force_arm_m"),
        ),
        (
            "belly drag not finite",
            TailsitterModel {
                belly: BellyForces {
                    drag_per_s: f32::NAN,
                    ..BellyForces::default()
                },
                ..model()
            },
            ModelError::Negative("belly.drag_per_s"),
        ),
    ];
    for (case, model, error) in cases {
        check!(model.validate() == Err(error), "{case}");
    }
    check!(super::TailsitterModel { ..model() }.validate() == Ok(()));
}

/// Momentum theory: nose first, the far wake adds thrust over disc area; tail first, the sink
/// eats into the jet until, sinking as fast as it, the surfaces see no flow at all. The wash
/// damps at the speed of that flow (its pressure's), times the damping fraction.
#[test]
fn wash_pressure_follows_momentum_theory() {
    let wash = PropWash {
        disc_area_m2: 0.1,
        surface_fraction: 1.0,
        roll_fraction: 1.0,
        damping_fraction: 1.0,
        sink_loss: DEFAULT_SINK_LOSS,
        pitch_moment: 0.0,
        stall_pitch_moment: 0.0,
    };
    // 20 N over 0.1 m²: 200 Pa, a static jet of √(400/ρ) m/s.
    let jet_mps = libm::sqrtf(400.0 / AIR_DENSITY_KGPM3);
    let free_pa = |speed_mps: f32| 0.5 * AIR_DENSITY_KGPM3 * speed_mps * speed_mps;
    // (case, thrust N, axial m/s, added pressure Pa)
    let cases = [
        ("no thrust", 0.0, 0.0, 0.0),
        ("hovering", 20.0, 0.0, 200.0),
        ("climbing", 20.0, 5.0, 200.0),
        (
            "sinking at the jet's speed",
            20.0,
            -jet_mps,
            -free_pa(jet_mps),
        ),
    ];
    for (case, thrust_n, axial_mps, expected_pa) in cases {
        let Wash {
            pressure_pa,
            damping_mps,
            ..
        } = wash.wash(thrust_n, axial_mps);
        check!(
            (pressure_pa - expected_pa).abs() <= 1e-3,
            "{case}: {pressure_pa} Pa"
        );
        let flow_mps = libm::sqrtf(2.0 * expected_pa.max(0.0) / AIR_DENSITY_KGPM3);
        check!(
            (damping_mps - flow_mps).abs() <= 1e-3,
            "{case}: {damping_mps} m/s"
        );
    }
    // Sinking 2 m/s: the jet less the sink, in place of the sink's own pressure.
    let sinking_pa = wash.wash(20.0, -2.0).pressure_pa;
    assert_relative_eq!(
        sinking_pa + free_pa(2.0),
        free_pa(jet_mps - 2.0),
        max_relative = 1e-4
    );
    check!(sinking_pa < wash.wash(20.0, 0.0).pressure_pa);
    // A sink loss of 2 takes twice the sink's share off the jet's pressure.
    let doubled = PropWash {
        sink_loss: 2.0,
        ..wash
    };
    let doubled_pa = doubled.wash(20.0, -2.0).pressure_pa;
    assert_relative_eq!(
        200.0 - doubled_pa,
        2.0 * (200.0 - sinking_pa),
        max_relative = 1e-4
    );
    // Climbing, the sink loss takes nothing.
    check!(doubled.wash(20.0, 5.0).pressure_pa == 200.0);
    // The surface fraction scales the pressure, the roll fraction the roll action's, the
    // damping fraction the damping speed.
    let half = PropWash {
        surface_fraction: 0.5,
        roll_fraction: 0.1,
        damping_fraction: 0.25,
        ..wash
    };
    check!(half.wash(20.0, 0.0).pressure_pa == 100.0);
    check!(half.wash(20.0, 0.0).roll_pressure_pa == 20.0);
    assert_relative_eq!(half.wash(20.0, 0.0).damping_mps, 0.25 * jet_mps);
    // The pitch moments are their shares of the surfaces' pressure, and nothing once a sink
    // has taken the wash away.
    let pitching = half.with_pitch_moment(-0.3).with_stall_pitch_moment(-2.0);
    let wash = pitching.wash(20.0, 0.0);
    assert_relative_eq!(wash.pitch_moment_pa, -30.0, max_relative = 1e-6);
    assert_relative_eq!(wash.stall_pitch_moment_pa, -200.0, max_relative = 1e-6);
    let plain = half.wash(20.0, 0.0);
    check!((plain.pitch_moment_pa, plain.stall_pitch_moment_pa) == (0.0, 0.0));
    let sunk = pitching.wash(20.0, -2.0 * jet_mps);
    check!((sunk.pitch_moment_pa, sunk.stall_pitch_moment_pa) == (0.0, 0.0));
}

/// The damping share is `∫y²` over the washed strip over `∫y²` to the tip: (arm m, diameter m,
/// span m, share).
#[test]
fn span_damping_share_weights_the_strip_by_its_distance_squared() {
    let cases = [
        // 0.2 to 0.45 m of a 0.7 m half-span: (0.45³ − 0.2³) / 0.7³.
        (0.325, 0.25, 1.4, (0.091_125 - 0.008) / 0.343),
        // The whole half-span: all of it.
        (0.5, 1.0, 1.0, 1.0),
        // Past the tip, clipped to it: 0.4 to 0.5 m of 0.5.
        (0.5, 0.2, 1.0, (0.125 - 0.064) / 0.125),
        // Across the center, clipped to it: 0 to 0.2 m of 1.
        (0.05, 0.3, 2.0, 0.008),
    ];
    for (arm_m, diameter_m, span_m, share) in cases {
        assert_relative_eq!(
            PropWash::span_damping_share(arm_m, diameter_m, span_m),
            share,
            max_relative = 1e-5
        );
    }
}

/// The belly force: the elevators' pitch acceleration times the force arm, less the linear
/// drag on the air along the belly, times the mass; none by default.
#[test]
fn belly_force_pushes_with_the_elevators_and_drags_linearly() {
    let push = BellyForces {
        elevator_force_arm_m: 0.4,
        drag_per_s: 0.0,
    };
    let drag = BellyForces {
        elevator_force_arm_m: 0.0,
        drag_per_s: 4.0,
    };
    let both = BellyForces {
        elevator_force_arm_m: 0.4,
        drag_per_s: 4.0,
    };
    // 2 kg, 0.5 kg·m²: 1 N·m pitches 2 rad/s², pushing 0.8 m/s², 1.6 N; 0.5 m/s of air along
    // the belly drags 2 m/s², 4 N.
    // (case, forces, elevator pitch N·m, belly air m/s, expected N)
    let cases = [
        ("none", BellyForces::default(), 1.0, 0.5, 0.0),
        ("nose up pushes out the belly", push, 1.0, 0.0, 1.6),
        ("nose down pushes in", push, -1.0, 0.0, -1.6),
        ("push ignores the air", push, 1.0, 0.5, 1.6),
        ("drag against the air", drag, 0.0, 0.5, -4.0),
        ("drag ignores the elevators", drag, 1.0, -0.5, 4.0),
        ("both add", both, 1.0, 0.5, 1.6 - 4.0),
    ];
    for (case, forces, elevator_pitch_nm, belly_air_mps, expected_n) in cases {
        let force_n = forces.force_n(2.0, 0.5, elevator_pitch_nm, belly_air_mps, 1.0);
        check!((force_n - expected_n).abs() < 1e-5, "{case}: {force_n}");
    }
}
