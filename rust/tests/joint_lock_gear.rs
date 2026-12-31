//! Replay ChLinkLockGear: eleven scenes of 80 steps of 1 ms (external spur gears with a shaft offset, an internal gear
//! with pressure and helix angles and an automatic phase, bevel gears with outward shafts, spur gears with an enforced
//! phase, bevel gears with shafts toward the apex whose shaft 1 moves at every step, internal bevel gears with a phase
//! error above pi, spur gears whose rotation 1 crosses +pi, spur gears with a phase error above 45 degrees, bevel and
//! spur gears on either side of the shaft angle that separates them, spur gears with a phase error below -pi).
//! Replay the last scene before #780 separately with `CompiledQuirks::gear_phase`.
//! Each gear turns on a ChLinkLockRevolute attached to a fixed truss. The torque reverses at step 41.
//! The tolerance, declared
//! before the comparison, is 1e-11 relative to the larger of one and the expected value; the C++ PSOR solver runs 2000
//! sweeps with tolerance zero. The multiplier of the gear row has 1e-9: it is an impulse divided by the step of 1 ms,
//! so the 1e-12 agreement of the velocities becomes about 1e-9 in the multiplier. The largest gap (5e-10) stays when
//! both solvers run 20000 sweeps, so it is rounding, not convergence.
use chrono_rs::{
    joints::{GearSpec, Joint, Solver},
    math::{Frame, Quat, Vec3},
    physics::{Body, CompiledQuirks, Nsc, System},
    solver::ChronoPsor,
};
use std::f64::consts::{FRAC_PI_2, PI, TAU};

const CSV: &str = include_str!("joint-lock-gear.csv");
const TOLERANCE: f64 = 1e-11;
const MULTIPLIER_TOLERANCE: f64 = 1e-9;

struct Scene {
    x2: Vec3,
    shaft_rot2: Quat,
    shaft1: Vec3,
    spec: GearSpec,
    w1: f64,
}

fn scenes() -> [Scene; 11] {
    let id = Quat::IDENTITY;
    let spec =
        |ratio, pressure_angle, helix_angle, epicyclic, enforce_phase, automatic_phase, phase| {
            GearSpec {
                ratio,
                pressure_angle,
                helix_angle,
                epicyclic,
                enforce_phase,
                phase,
                automatic_phase,
            }
        };
    [
        Scene {
            x2: Vec3::new(0.6, 0., 0.),
            shaft_rot2: id,
            shaft1: Vec3::new(0., 0., 0.05),
            spec: spec(0.5, 0.35, 0., false, false, false, 0.),
            w1: 1.,
        },
        Scene {
            x2: Vec3::new(0.3, 0.1, 0.),
            shaft_rot2: id,
            shaft1: Vec3::ZERO,
            spec: spec(0.25, 0.3, 0.2, true, true, true, 0.),
            w1: -0.5,
        },
        Scene {
            x2: Vec3::new(0.4, 0., -0.4),
            shaft_rot2: Quat::from_axis_angle(Vec3::Y, FRAC_PI_2),
            shaft1: Vec3::ZERO,
            spec: spec(0.8, 0.2, 0., false, false, false, 0.),
            w1: 0.3,
        },
        Scene {
            x2: Vec3::new(0., 0.5, 0.),
            shaft_rot2: id,
            shaft1: Vec3::ZERO,
            spec: spec(1.5, 0., 0., false, true, false, 0.2),
            w1: 0.,
        },
        Scene {
            x2: Vec3::new(0.4, 0., 0.4),
            shaft_rot2: Quat::from_axis_angle(Vec3::Y, -FRAC_PI_2),
            shaft1: Vec3::ZERO,
            spec: spec(0.8, 0.2, 0., false, false, false, 0.),
            w1: 0.3,
        },
        Scene {
            x2: Vec3::new(0.4, 0., -0.4),
            shaft_rot2: Quat::from_axis_angle(Vec3::Y, PI / 3.),
            shaft1: Vec3::ZERO,
            spec: spec(2.5, 0.2, 0.1, true, true, false, -(TAU - 0.3)),
            w1: 0.3,
        },
        Scene {
            x2: Vec3::new(-0.6, 0.01, 0.),
            shaft_rot2: id,
            shaft1: Vec3::ZERO,
            spec: spec(1., 0.25, 0., false, false, false, 0.),
            w1: -3.,
        },
        Scene {
            x2: Vec3::new(0.6, 0., 0.),
            shaft_rot2: id,
            shaft1: Vec3::ZERO,
            spec: spec(1., 0.25, 0., false, true, false, -1.2),
            w1: 0.,
        },
        Scene {
            x2: Vec3::new(0.5, 0., -0.1),
            shaft_rot2: Quat::from_axis_angle(Vec3::Y, 0.32),
            shaft1: Vec3::ZERO,
            spec: spec(0.8, 0.2, 0., false, false, false, 0.),
            w1: 0.3,
        },
        Scene {
            x2: Vec3::new(0.5, 0., 0.),
            shaft_rot2: Quat::from_axis_angle(Vec3::Y, 0.24),
            shaft1: Vec3::ZERO,
            spec: spec(0.8, 0.2, 0., false, false, false, 0.),
            w1: 0.3,
        },
        Scene {
            x2: Vec3::new(0.6, 0., 0.),
            shaft_rot2: id,
            shaft1: Vec3::ZERO,
            spec: spec(1., 0.25, 0., false, true, false, TAU - 0.5),
            w1: 0.,
        },
    ]
}

/// Truss, body 1 and body 2; hinges 0 and 1, gear 2.
fn world(s: &Scene) -> System {
    let mut w = System::new(Vec3::ZERO);
    let settings = ChronoPsor {
        max_iterations: 2000,
        tolerance: 0.,
        ..Default::default()
    };
    assert!(w.set_nsc(Some(Nsc::default())) && w.set_chrono_psor_settings(settings));
    w.joint_solver = Solver::ChronoPsor;
    let mut truss = Body::new(1., Vec3::ZERO).unwrap();
    truss.fixed = true;
    w.add_body(truss);
    let mut b1 = Body::new(2., Vec3::ZERO).unwrap();
    b1.inertia = Vec3::new(0.2, 0.2, 0.3);
    b1.angular_velocity = Vec3::new(0., 0., s.w1);
    w.add_body(b1);
    let mut b2 = Body::new(1., s.x2).unwrap();
    b2.inertia = Vec3::new(0.1, 0.1, 0.15);
    w.add_body(b2);
    let hinge1 =
        Joint::lock_revolute(1, 0, Frame::new(Vec3::ZERO, Quat::IDENTITY), w.bodies()).unwrap();
    let hinge2 = Joint::lock_revolute(2, 0, Frame::new(s.x2, s.shaft_rot2), w.bodies()).unwrap();
    let gear = Joint::lock_gear(
        1,
        2,
        Frame::new(s.shaft1, Quat::IDENTITY),
        Frame::new(s.x2, s.shaft_rot2),
        s.spec,
        w.bodies(),
    )
    .unwrap();
    w.joints.extend([hinge1, hinge2, gear]);
    w
}

fn same_sign(q: Quat, reference: &[f64]) -> [f64; 4] {
    let q = [q.w, q.x, q.y, q.z];
    let dot: f64 = q.iter().zip(reference).map(|(a, b)| a * b).sum();
    q.map(|v| if dot < 0. { -v } else { v })
}

#[test]
fn replays_the_cpp_gears() {
    let scenes = scenes();
    let mut worst = [0f64; 2];
    // The first ten trajectories did not change. Keep the original error below -pi for the compatibility switch.
    let archive = include_str!("joint-lock-gear-archive.csv");
    for (data, legacy) in [(CSV, false), (archive, true)] {
        let rows: Vec<Vec<f64>> = data
            .lines()
            .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
            .collect();
        assert_eq!(rows.len(), if legacy { 80 } else { 880 });
        for (k, scene) in scenes.iter().enumerate().skip(if legacy { 10 } else { 0 }) {
            let mut w = world(scene);
            if legacy {
                w.set_compiled_quirks(CompiledQuirks {
                    gear_phase: true,
                    ..Default::default()
                });
            }
            let phase = w.joints[2].gear_report(w.bodies()).unwrap().phase;
            if scene.spec.automatic_phase {
                assert_ne!(phase, scene.spec.phase);
            }
            let start = if legacy { 0 } else { k * 80 };
            let samples = &rows[start..start + 80];
            for (i, v) in samples.iter().enumerate() {
                let step = i + 1;
                assert_eq!(v.len(), 35);
                assert_eq!(v[..2], [k as f64, step as f64]);
                let torque = if step <= 40 { 2. } else { -3. };
                w.body_mut(1)
                    .unwrap()
                    .apply_torque(Vec3::new(0., 0., torque));
                w.step(1e-3).unwrap();
                let report = w.joints[2].gear_report(w.bodies()).unwrap();
                // SetPhaseAutomatically takes the phase of the first update only.
                assert_eq!(report.phase, phase, "scene {k} step {step}");
                let marker2 = Quat::new(v[13], v[14], v[15], v[16]).rotate(Vec3::X);
                let mut actual = vec![w.time(), report.rotations[0], report.rotations[1]];
                actual.extend(report.radii);
                for p in [
                    report.markers[0],
                    report.markers[1],
                    report.axis,
                    report.shaft_a,
                ] {
                    actual.extend([p.x, p.y, p.z]);
                }
                let mut expected = v[2..13].to_vec();
                expected.extend([marker2.x, marker2.y, marker2.z]);
                expected.extend(&v[17..20]);
                for (i, at) in [(1, 20), (2, 27)] {
                    let b = &w.bodies()[i];
                    actual.extend(same_sign(b.orientation, &v[at..at + 4]));
                    actual.extend([
                        b.angular_velocity.x,
                        b.angular_velocity.y,
                        b.angular_velocity.z,
                    ]);
                    expected.extend(&v[at..at + 7]);
                }
                actual.push(w.link_reaction(2).unwrap().multipliers[0]);
                expected.push(v[34]);
                for (i, (a, e)) in actual.iter().zip(&expected).enumerate() {
                    let tolerance = if i + 1 == actual.len() {
                        MULTIPLIER_TOLERANCE
                    } else {
                        TOLERANCE
                    };
                    let kind = usize::from(i + 1 == actual.len());
                    worst[kind] = worst[kind].max((a - e).abs() / e.abs().max(1.));
                    assert!(
                        (a - e).abs() < tolerance * e.abs().max(1.),
                        "scene {k} step {step} field {i}: {a} vs {e}"
                    );
                }
            }
        }
    }
    println!(
        "joint-lock-gear: 880 current and 80 historical samples, largest error {:e} (multiplier {:e})",
        worst[0],
        worst[1]
    );
}

// The default corrects a phase error the short way on both sides of zero: a phase of 2 pi - 0.5 is that of -0.5.
#[test]
fn phase_error_below_minus_pi_turns_the_short_way() {
    let run = |phase: f64, compiled: [bool; 2]| {
        let mut scene = scenes().into_iter().next_back().unwrap();
        scene.spec.phase = phase;
        let mut w = world(&scene);
        for gear_phase in compiled {
            w.set_compiled_quirks(CompiledQuirks {
                gear_phase,
                ..Default::default()
            });
            w.step(1e-3).unwrap();
        }
        let markers = w.joints[2].gear_report(w.bodies()).unwrap().markers;
        (markers[0], w.bodies()[1].angular_velocity.z)
    };
    let gap = |a: (Vec3, f64), b: (Vec3, f64)| (a.0 - b.0).norm().max((a.1 - b.1).abs());
    let (long, short) = (TAU - 0.5, -0.5);
    assert!(gap(run(long, [false; 2]), run(short, [false; 2])) < 1e-12);
    // The switch turns by an eighth of a turn the other way, but not for an error within half a turn.
    assert!(gap(run(long, [true; 2]), run(short, [true; 2])) > 0.1);
    assert_eq!(run(short, [true; 2]), run(short, [false; 2]));
    // A gear that joins a system with the switch on is placed by the first step.
    let scene = scenes().into_iter().next_back().unwrap();
    let mut late = world(&scene);
    let gear = late.joints.pop().unwrap();
    late.set_compiled_quirks(CompiledQuirks {
        gear_phase: true,
        ..Default::default()
    });
    late.joints.push(gear);
    let mut first = world(&scene);
    first.set_compiled_quirks(late.compiled_quirks());
    // A refused step leaves the joint as it was.
    assert!(late.step(-1.).is_err());
    assert_eq!(late.joints[2], gear);
    late.step(1e-3).unwrap();
    first.step(1e-3).unwrap();
    assert_eq!(late.joints[2], first.joints[2]);
    assert_eq!(
        late.bodies()[1].angular_velocity,
        first.bodies()[1].angular_velocity
    );
}

// Bevel gears with outward shafts settle after one shift of shaft 1; with shafts toward the apex the radii are negative
// and shaft 1 jumps back and forth at every step, as in the C++.
#[test]
fn bevel_shaft_settles_only_with_outward_axes() {
    let shafts = |k: usize| {
        let mut w = world(&scenes()[k]);
        let mut heights = Vec::new();
        for _ in 0..4 {
            w.body_mut(1).unwrap().apply_torque(Vec3::new(0., 0., 2.));
            w.step(1e-3).unwrap();
            let report = w.joints[2].gear_report(w.bodies()).unwrap();
            assert_eq!(report.radii[0] > 0., k == 2);
            heights.push(report.shaft_a.z);
        }
        heights
    };
    let outward = shafts(2);
    assert!(outward.windows(2).all(|p| p[0] == p[1]), "{outward:?}");
    let inward = shafts(4);
    assert!(
        inward.windows(2).all(|p| (p[0] - p[1]).abs() > 0.9),
        "{inward:?}"
    );
}

// The update moves shaft 1 along its axis onto the plane of the contact point only when it is more than 0.1 mm away
// (`ChLinkLockGear.cpp:340`).
#[test]
fn shaft_moves_only_beyond_a_tenth_of_a_millimetre() {
    for (offset, moved) in [
        (0.00009, false),
        (0.00011, true),
        (0.005, true),
        (-0.005, true),
    ] {
        let scene = Scene {
            shaft1: Vec3::new(0., 0., offset),
            ..scenes().into_iter().next().unwrap()
        };
        let w = world(&scene);
        let z = w.joints[2].gear_report(w.bodies()).unwrap().shaft_a.z;
        assert_eq!(z, if moved { 0. } else { offset }, "{offset}");
    }
}

#[test]
fn rejects_invalid_gears_and_keeps_the_state_in_a_checkpoint() {
    let scene = &scenes()[0];
    let w = world(scene);
    let frame = |p: Vec3| Frame::new(p, Quat::IDENTITY);
    let bad = [
        GearSpec {
            ratio: 0.,
            ..scene.spec
        },
        GearSpec {
            ratio: f64::NAN,
            ..scene.spec
        },
        GearSpec {
            pressure_angle: f64::INFINITY,
            ..scene.spec
        },
        GearSpec {
            phase: f64::NAN,
            ..scene.spec
        },
    ];
    for spec in bad {
        assert!(
            Joint::lock_gear(1, 2, frame(Vec3::ZERO), frame(scene.x2), spec, w.bodies()).is_none()
        );
    }
    // A shaft along the line between the shafts and internal teeth of ratio one (`ChLinkLockGear.cpp:285` divides by
    // zero) have no contact point.
    let along = Frame::new(scene.x2, Quat::from_axis_angle(Vec3::Y, FRAC_PI_2));
    assert!(Joint::lock_gear(1, 2, frame(Vec3::ZERO), along, scene.spec, w.bodies()).is_none());
    let internal = GearSpec {
        ratio: 1.,
        epicyclic: true,
        ..scene.spec
    };
    assert!(Joint::lock_gear(
        1,
        2,
        frame(Vec3::ZERO),
        frame(scene.x2),
        internal,
        w.bodies()
    )
    .is_none());
    // Coincident shafts have no interaxis.
    assert!(Joint::lock_gear(
        1,
        2,
        frame(Vec3::ZERO),
        frame(Vec3::ZERO),
        scene.spec,
        w.bodies()
    )
    .is_none());
    assert!(Joint::lock_gear(
        1,
        1,
        frame(Vec3::ZERO),
        frame(scene.x2),
        scene.spec,
        w.bodies()
    )
    .is_none());
    // A negative ratio is stored as its absolute value, as SetTransmissionRatio does.
    let negative = GearSpec {
        ratio: -0.5,
        ..scene.spec
    };
    let gear = Joint::lock_gear(
        1,
        2,
        frame(Vec3::ZERO),
        frame(scene.x2),
        negative,
        w.bodies(),
    )
    .unwrap();
    assert_eq!(gear.gear_report(w.bodies()).unwrap().radii, [0.2, 0.4]);
    assert!(w.joints[0].gear_report(w.bodies()).is_none());
    // A checkpoint keeps the rotations, the moved shaft and the reaction of the gear.
    let mut stepped = world(scene);
    for _ in 0..3 {
        stepped
            .body_mut(1)
            .unwrap()
            .apply_torque(Vec3::new(0., 0., 2.));
        stepped.step(1e-3).unwrap();
    }
    let bytes = stepped.checkpoint().unwrap();
    let mut restored = System::from_checkpoint(&bytes).unwrap();
    assert_eq!(restored.joints[2], stepped.joints[2]);
    for w in [&mut stepped, &mut restored] {
        w.body_mut(1).unwrap().apply_torque(Vec3::new(0., 0., -3.));
        w.step(1e-3).unwrap();
    }
    assert_eq!(restored.joints[2], stepped.joints[2]);
    assert_eq!(
        restored.bodies()[2].angular_velocity,
        stepped.bodies()[2].angular_velocity
    );
}

/// Spur gears of radius 1 m with an enforced phase of 4 or -4 rad: marker 1 turns 45 degrees the short way about shaft 1.
/// The compiled gear takes a turn off an error above pi only, so it turns the same way for both (ChLinkLockGear.cpp:323).
#[test]
fn a_gear_corrects_a_phase_error_of_either_sign_the_short_way() {
    let mut w = System::new(Vec3::ZERO);
    w.add_body(Body::new(1., Vec3::ZERO).unwrap());
    w.add_body(Body::new(1., Vec3::X * 2.).unwrap());
    let shafts = [Vec3::ZERO, Vec3::X * 2.].map(|p| Frame::new(p, Quat::IDENTITY));
    for (phase, side) in [(4., 1.), (-4., -1.), (4. + TAU, 1.)] {
        let spec = GearSpec {
            enforce_phase: true,
            phase,
            ..GearSpec::default()
        };
        let gear = Joint::lock_gear(0, 1, shafts[0], shafts[1], spec, w.bodies()).unwrap();
        let marker = gear.gear_report(w.bodies()).unwrap().markers[0];
        let want = Vec3::new(1., side, 0.) * 0.5f64.sqrt();
        assert!((marker - want).norm() < 1e-14, "{phase}: {marker:?}");
    }
}
