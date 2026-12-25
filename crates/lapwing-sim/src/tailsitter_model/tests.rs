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
            "pitch force arm negative",
            TailsitterModel {
                belly: BellyForces {
                    pitch_force_arm_m: -0.1,
                    ..BellyForces::default()
                },
                ..model()
            },
            ModelError::Negative("belly.pitch_force_arm_m"),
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
    let drag_arm = |drag_arm_m| TailsitterModel {
        belly: BellyForces {
            drag_arm_m,
            ..BellyForces::default()
        },
        ..model()
    };
    let drag_arm_error = ModelError::Negative("belly.drag_arm_m");
    let cases = cases.into_iter().chain([
        ("drag arm NaN", drag_arm(f32::NAN), drag_arm_error),
        ("drag arm infinite", drag_arm(f32::INFINITY), drag_arm_error),
        (
            "drag arm -infinite",
            drag_arm(f32::NEG_INFINITY),
            drag_arm_error,
        ),
        ("drag arm negative", drag_arm(-0.1), drag_arm_error),
    ]);
    for (case, model, error) in cases {
        check!(model.validate() == Err(error), "{case}");
    }
    check!(super::TailsitterModel { ..model() }.validate() == Ok(()));
    check!(drag_arm(0.0).validate() == Ok(()));
    check!(airframes::explora().model.validate() == Ok(()));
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
        sink_loss_curve: SinkLossCurve::Linear,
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

/// The exponential sink loss takes momentum theory's loss in a slow sink and falls off as the
/// sink grows: `T/A·e^−x` with `x = k·ρ·v·V / (T/A)`, never below zero, and nothing nose first
/// or with no thrust. The share kept is the pressure over the still wash's, in `[0, 1]`.
#[test]
fn exponential_sink_loss_leaves_some_wash() {
    let linear = PropWash::props(1, 0.4, 1.0, 1.0).with_sink_loss(3.2);
    let wash = linear.with_sink_loss_curve(SinkLossCurve::Exponential);
    let thrust_n = 20.0;
    let still_pa = thrust_n / wash.disc_area_m2;
    let jet_mps = libm::sqrtf(2.0 * still_pa / AIR_DENSITY_KGPM3);
    // `x` is 2kV/v.
    let kept = |sink_mps: f32| libm::expf(-2.0 * 3.2 * sink_mps / jet_mps);
    // (case, thrust N, axial m/s, added pressure Pa, share kept)
    let cases = [
        ("no thrust", 0.0, -1.0, 0.0, 0.0),
        ("still", thrust_n, 0.0, still_pa, 1.0),
        ("climbing", thrust_n, 5.0, still_pa, 1.0),
        (
            "sinking 1 m/s",
            thrust_n,
            -1.0,
            still_pa * kept(1.0),
            kept(1.0),
        ),
        (
            "sinking 3 m/s",
            thrust_n,
            -3.0,
            still_pa * kept(3.0),
            kept(3.0),
        ),
        (
            "sinking at the jet's speed",
            thrust_n,
            -jet_mps,
            still_pa * kept(jet_mps),
            kept(jet_mps),
        ),
    ];
    for (case, thrust_n, axial_mps, expected_pa, expected_kept) in cases {
        let Wash {
            pressure_pa,
            kept_share,
            ..
        } = wash.wash(thrust_n, axial_mps);
        assert_relative_eq!(
            pressure_pa,
            expected_pa,
            max_relative = 1e-4,
            epsilon = 1e-6
        );
        assert_relative_eq!(
            kept_share,
            expected_kept,
            max_relative = 1e-4,
            epsilon = 1e-6
        );
        check!(pressure_pa >= 0.0, "{case}");
    }
    // A slow sink loses about what momentum theory's does; a fast one far less.
    let loss_pa =
        |wash: PropWash, sink_mps: f32| still_pa - wash.wash(thrust_n, -sink_mps).pressure_pa;
    assert_relative_eq!(
        loss_pa(wash, 0.01),
        loss_pa(linear, 0.01),
        max_relative = 0.01
    );
    check!(loss_pa(wash, jet_mps / 2.0) < loss_pa(linear, jet_mps / 2.0));
    // The linear loss's share kept bottoms at 0 past the jet's speed.
    check!(linear.wash(thrust_n, -jet_mps).kept_share == 0.0);
    check!(linear.wash(thrust_n, 0.0).kept_share == 1.0);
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

/// The belly force: the pitch acceleration (the drag's moment included) times the force arm,
/// less the linear drag on the air at the drag's point, times the mass, the drag faded as the
/// wash's speed a sink leaves; and the drag's moment, its force times its arm behind the center
/// of mass. None by default.
#[test]
fn belly_force_pushes_with_the_pitch_and_drags_behind_the_center_of_mass() {
    let forces = |pitch_force_arm_m, drag_per_s, drag_arm_m| BellyForces {
        pitch_force_arm_m,
        drag_per_s,
        drag_arm_m,
    };
    let push = forces(0.4, 0.0, 0.0);
    let drag = forces(0.0, 4.0, 0.0);
    let both = forces(0.4, 4.0, 0.0);
    let behind = forces(0.0, 4.0, 0.25);
    let pushed_behind = forces(0.4, 4.0, 0.25);
    let air = |belly_mps, pitch_rate_radps, wash_share, wash_kept| BellyAir {
        belly_mps,
        pitch_rate_radps,
        wash_share,
        wash_kept,
    };
    let still = |belly_mps| air(belly_mps, 0.0, 1.0, 1.0);
    // 2 kg, 0.5 kg·m²: 1 N·m pitches 2 rad/s², pushing 0.8 m/s², 1.6 N; 0.5 m/s of air along
    // the belly drags 2 m/s², 4 N, and 0.25 m behind the center of mass pitches 1 N·m nose
    // down.
    // (case, forces, other pitch N·m, air, expected N, expected drag moment N·m)
    let cases = [
        ("none", BellyForces::default(), 1.0, still(0.5), 0.0, 0.0),
        (
            "nose up pushes out the belly",
            push,
            1.0,
            still(0.0),
            1.6,
            0.0,
        ),
        ("nose down pushes in", push, -1.0, still(0.0), -1.6, 0.0),
        ("push ignores the air", push, 1.0, still(0.5), 1.6, 0.0),
        ("drag against the air", drag, 0.0, still(0.5), -4.0, 0.0),
        ("drag ignores the pitch", drag, 1.0, still(-0.5), 4.0, 0.0),
        ("both add", both, 1.0, still(0.5), 1.6 - 4.0, 0.0),
        (
            "belly air pitches the nose down",
            behind,
            0.0,
            still(0.5),
            -4.0,
            -1.0,
        ),
        (
            "back air pitches the nose up",
            behind,
            0.0,
            still(-0.5),
            4.0,
            1.0,
        ),
        (
            "a nose-up rate swings the drag's point out the belly",
            behind,
            0.0,
            air(0.0, 2.0, 1.0, 1.0),
            -4.0,
            -1.0,
        ),
        // −1 N·m pitches −2 rad/s², pushing −1.6 N.
        (
            "the push reads the drag's moment",
            pushed_behind,
            0.0,
            still(0.5),
            -5.6,
            -1.0,
        ),
        (
            "half the wash, half of each",
            both,
            1.0,
            air(0.5, 0.0, 0.5, 1.0),
            0.8 - 2.0,
            0.0,
        ),
        // A quarter of the pressure is half the wash's speed.
        (
            "a sink thins the drag",
            pushed_behind,
            1.0,
            air(0.5, 0.0, 1.0, 0.25),
            1.6 - 2.0 - 0.8,
            -0.5,
        ),
        (
            "no wash left, no drag",
            both,
            1.0,
            air(0.5, 0.0, 1.0, 0.0),
            1.6,
            0.0,
        ),
        (
            "no wash share, nothing",
            pushed_behind,
            1.0,
            air(0.5, 2.0, 0.0, 1.0),
            0.0,
            0.0,
        ),
        (
            "a NaN share kept reads as none",
            both,
            1.0,
            air(0.5, 0.0, 1.0, f32::NAN),
            1.6,
            0.0,
        ),
        (
            "an infinite share kept reads as all",
            both,
            1.0,
            air(0.5, 0.0, 1.0, f32::INFINITY),
            1.6 - 4.0,
            0.0,
        ),
        (
            "a negative share kept reads as none",
            both,
            1.0,
            air(0.5, 0.0, 1.0, f32::NEG_INFINITY),
            1.6,
            0.0,
        ),
    ];
    for (case, forces, pitch_nm, air, expected_n, expected_nm) in cases {
        let loads = forces.loads(2.0, 0.5, pitch_nm, air);
        check!(
            (loads.force_n - expected_n).abs() < 1e-5,
            "{case}: {loads:?}"
        );
        check!(
            (loads.pitch_nm - expected_nm).abs() < 1e-5,
            "{case}: {loads:?}"
        );
    }
}
