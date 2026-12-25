//! ChSystemSMC crane from demo_MBS_hydraulic_crane, driven by a reversing
//! valve command. A second run applies a transverse force to the payload.
use chrono_rs::{
    hydraulic::{Actuator, Cylinder, State},
    joints::{Joint, Rotation},
    math::{Frame, Quat, Vec3},
    physics::{Body, HydraulicMarkers, System},
};
use std::f64::consts::FRAC_PI_6;

const DT: f64 = 5e-4;

fn crane() -> System {
    crane_at(FRAC_PI_6)
}

fn crane_at(angle: f64) -> System {
    let mut world = System::new(-Vec3::Z * 9.8);
    let mut ground = Body::new(1., Vec3::ZERO).unwrap();
    ground.fixed = true;
    world.add_body(ground);
    let center = Vec3::new(angle.cos(), 0., angle.sin()) * 0.5;
    let mut boom = Body::new(500., center).unwrap();
    boom.orientation = Quat::from_axis_angle(Vec3::Y, -angle);
    world.add_body(boom);
    let tip = center * 2.;
    let mut ball = Body::new(100., tip - Vec3::Z * 0.3).unwrap();
    assert_eq!(ball.add_accumulator(), Some(0));
    world.add_body(ball);
    world
        .joints
        .push(Joint::revolute(0, 1, Vec3::ZERO, -Vec3::Y, world.bodies()).unwrap());
    world
        .joints
        .push(Joint::spherical(1, 2, tip, world.bodies()).unwrap());
    let actuator = Actuator {
        cylinder: Cylinder {
            lengths: [0.221; 2],
            ..Default::default()
        },
        ..Default::default()
    };
    let initial = State {
        spool: 0.,
        pressure: [4.163e6, 3.461e6, 0.],
    };
    assert_eq!(
        world.add_hydraulic(
            0,
            1,
            Vec3::X * (3f64.sqrt() / 2.),
            Vec3::ZERO,
            actuator,
            initial
        ),
        Some(0)
    );
    world
}

fn measure(world: &System) -> Vec<f64> {
    let (state, stroke, speed, response) = world.hydraulic_state(0).unwrap();
    let mut values = vec![
        state.spool,
        state.pressure[0],
        state.pressure[1],
        stroke,
        speed,
        response.force,
    ];
    for id in [1, 2] {
        let body = world.body(id).unwrap();
        let applied = world.applied_load(id).unwrap();
        let p = body.position;
        let q = body.orientation;
        values.extend([p.x, p.y, p.z, q.w, q.x, q.y, q.z]);
        for v in [
            body.velocity,
            body.angular_velocity,
            applied.force,
            applied.torque,
        ] {
            values.extend([v.x, v.y, v.z]);
        }
    }
    // Reactions on the ground at the hinge and the boom at the ball joint.
    for id in [0, 1] {
        let r = world.hydraulic_joint_reaction(id).unwrap();
        for v in [r.force, r.torque] {
            values.extend([v.x, v.y, v.z]);
        }
    }
    values
}

#[test]
fn constrained_crane_tracks_chrono_sparse_qr() {
    let mut rows = include_str!("hydraulic-crane.csv").lines();

    for lateral in [false, true] {
        let mut world = crane();
        assert_eq!(world.hydraulic_joint_reaction(0), None);
        for step in 1..=40 {
            let row = rows
                .next()
                .unwrap()
                .split(',')
                .map(|x| x.parse::<f64>().unwrap())
                .collect::<Vec<_>>();
            assert_eq!(row.len(), 61);
            assert_eq!(&row[..2], &[lateral as u8 as f64, step as f64]);
            assert!(world.set_hydraulic_command(0, row[2]));
            let ball = world.body_mut(2).unwrap();
            assert!(ball.empty_accumulator(0));
            assert!(ball.accumulate_force(0, Vec3::Y * row[3], Vec3::ZERO, true));
            let iterations = world.step_implicit_hydraulics(DT, 50, 1e-4).unwrap();
            // SparseQR and the reduced Cholesky solve occasionally cross
            // the pressure tolerance at different corrections.
            assert!((iterations as f64 - row[4]).abs() <= 3.);
            let pin = world.hydraulic_joint_reaction(0).unwrap();
            let sphere = world.hydraulic_joint_reaction(1).unwrap();
            for (id, reaction) in [(1, sphere.force - pin.force), (2, -sphere.force)] {
                let body = world.body(id).unwrap();
                let total = world.applied_load(id).unwrap().force + reaction;
                let residual = (total - body.acceleration * body.mass()) * DT;
                assert!(residual.norm() < 3f64.sqrt() * 1e-4);
            }
            assert!((world.time() - DT * step as f64).abs() < 1e-15);
            let values = measure(&world);
            assert_eq!(values.len(), 56);
            for (i, value) in (5..).zip(&values) {
                let tolerance = match i {
                    5 => 1e-14,                     // normalized spool
                    6 | 7 => 0.01,                  // pressure, Pa
                    8 | 11..=17 | 30..=36 => 3e-12, // stroke, positions and rotations
                    9 | 18..=23 | 37..=42 => 2e-9,  // speeds
                    10 | 24..=29 | 43..=48 => 4e-5, // actuator and applied loads
                    49..=51 | 55..=57 => 6e-4,      // joint forces
                    _ => 5e-7,                      // joint moments
                };
                assert!(
                    (value - row[i]).abs() <= tolerance,
                    "lateral={lateral}, step {step} field {i}: {value} vs {}",
                    row[i]
                );
            }
            if step == 20 {
                let saved = world.checkpoint().unwrap();
                assert!(world.step_implicit_hydraulics(DT, 1, 1e-4).is_err());
                assert_eq!(world.checkpoint().unwrap(), saved);
                assert_eq!(measure(&world), values);
                world = System::from_checkpoint(&saved).unwrap();
                assert!(world.hydraulic_joint_reaction(1).is_none());
            }
        }
        assert!(world.hydraulic_joint_reaction(2).is_none());
        world.step(DT).unwrap();
        assert!(world.hydraulic_joint_reaction(0).is_none());
    }
    assert!(rows.next().is_none());
}

#[test]
fn redundant_or_unsupported_joints_do_not_advance_the_circuit() {
    let mut world = crane();
    let special =
        Joint::lock_revolute(0, 1, chrono_rs::math::Frame::IDENTITY, world.bodies()).unwrap();
    for constraint in [world.joints[1], special] {
        world.joints.push(constraint);
        let saved = world.checkpoint().unwrap();
        assert!(world.step_implicit_hydraulics(DT, 50, 1e-4).is_err());
        assert_eq!(world.checkpoint().unwrap(), saved);
        assert!(world.step_linearized_hydraulics(DT).is_err());
        assert_eq!(world.checkpoint().unwrap(), saved);
        assert!(world.step_sparse_qr_hydraulics(DT).is_err());
        assert_eq!(world.checkpoint().unwrap(), saved);
        world.joints.pop();
    }
    world.step_implicit_hydraulics(DT, 50, 1e-4).unwrap();
}

#[test]
fn a_sixteenth_spherical_anchor_fits_the_48_row_limit() {
    let mut world = System::default();
    let mut ground = Body::new(1., Vec3::ZERO).unwrap();
    ground.fixed = true;
    world.add_body(ground);
    for i in 1..=17 {
        let p = Vec3::X * i as f64;
        world.add_body(Body::new(1., p).unwrap());
        if i == 1 {
            world
                .add_hydraulic(
                    0,
                    1,
                    Vec3::ZERO,
                    Vec3::ZERO,
                    Actuator::default(),
                    State {
                        spool: 0.,
                        pressure: [0.; 3],
                    },
                )
                .unwrap();
        }
        world
            .joints
            .push(Joint::spherical(0, i, p, world.bodies()).unwrap());
        if i == 16 {
            assert_eq!(world.step_implicit_hydraulics(DT, 1, 1e-4), Ok(0));
            assert_eq!(
                world.hydraulic_joint_reaction(15).unwrap().force,
                Vec3::ZERO
            );
        }
    }
    let before = world.checkpoint().unwrap();
    assert!(world.step_implicit_hydraulics(DT, 50, 1e-4).is_err());
    assert_eq!(before, world.checkpoint().unwrap());
    assert!(world.step_linearized_hydraulics(DT).is_err());
    assert_eq!(before, world.checkpoint().unwrap());
    world.joints.swap(0, 1);
    assert!(world.hydraulic_joint_reaction(0).is_none());
}

// Linearized Euler uses the incoming actuator load in the momentum solve.
// Reporting occurs after advancing the poses, pressures and valve state.
fn linearized_step(
    world: &mut System,
    row: &[f64],
    replay: bool,
    ordered: bool,
    markers: Option<&HydraulicMarkers>,
) {
    let advance = |world: &mut System, dt| {
        if let Some(setup) = markers {
            world.step_marker_hydraulics(dt, setup)
        } else if ordered {
            world.step_sparse_qr_hydraulics(dt)
        } else {
            world.step_linearized_hydraulics(dt)
        }
    };
    assert!(world.set_hydraulic_command(0, row[2]));
    let ball = world.body_mut(2).unwrap();
    assert!(ball.empty_accumulator(0));
    if markers.is_some() {
        assert!(ball.accumulate_frame_force(0, Vec3::Y * row[3], Vec3::ZERO));
    } else {
        assert!(ball.accumulate_force(0, Vec3::Y * row[3], Vec3::ZERO, true));
    }
    let side = ball.orientation.rotate(Vec3::Y * row[3]);
    let boom = world.body(1).unwrap();
    let line = boom.position - Vec3::X * (3f64.sqrt() / 2.);
    let applied = line.normalized() * world.hydraulic_state(0).unwrap().3.force + side
        - Vec3::Z * (600. * 9.8);

    // Keep the pending command and previous hydraulic sample across a
    // checkpoint just as the valve reverses. Reactions are transient.
    let saved = replay.then(|| world.checkpoint().unwrap());
    advance(world, DT).unwrap();
    if let Some(before) = saved {
        let after = world.checkpoint().unwrap();
        let values = measure(world);
        assert!(advance(world, f64::MAX).is_err());
        assert_eq!(world.checkpoint().unwrap(), after);
        assert_eq!(measure(world), values);
        *world = System::from_checkpoint(&before).unwrap();
        assert!(world.hydraulic_joint_reaction(1).is_none());
        advance(world, DT).unwrap();
        assert_eq!(world.checkpoint().unwrap(), after);
        assert_eq!(measure(world), values);
    }

    // The internal spherical reaction cancels. Only the force on the ground
    // must be subtracted from the applied world force.
    let net = applied - world.hydraulic_joint_reaction(0).unwrap().force;
    let momentum_rate =
        world.body(1).unwrap().acceleration * 500. + world.body(2).unwrap().acceleration * 100.;
    // The full QR couples body momentum with megapascal-scale entries
    // during roundoff. Chrono reaches 1.45e-9 N s on the same balance.
    let tolerance = if ordered { 3e-9 } else { 1e-11 };
    assert!(((net - momentum_rate) * DT).norm() < tolerance);
}

fn placement(world: &System) -> [Frame; 2] {
    [
        Frame {
            position: Vec3::ZERO,
            rotation: Quat::from_axis_angle(Vec3::X, std::f64::consts::FRAC_PI_2),
        },
        Frame {
            position: world.body(1).unwrap().position * 2.,
            rotation: Quat::IDENTITY,
        },
    ]
}

fn replay_linearized_crane(scatter: bool, ordered: bool, framed: bool) {
    let mut rows = include_str!("hydraulic-crane-linearized.csv").lines();
    for scene in 0..3 {
        // Match C++ CH_PI/6 (one ULP below FRAC_PI_6).
        let mut world = if framed {
            crane_at(std::f64::consts::PI / 6.)
        } else {
            crane()
        };
        let markers = framed.then(|| world.hydraulic_markers(&placement(&world)).unwrap());
        if scene == 2 {
            world.body_mut(2).unwrap().position.y += 1e-4;
            assert!(world.set_max_penetration_recovery_speed(Some(0.125)));
        }
        for step in 1..=40 {
            let row: Vec<_> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|v| v.parse::<f64>().unwrap())
                .collect();
            assert_eq!(row.len(), 61);
            assert_eq!(&row[..2], &[scene as f64, step as f64]);
            assert_eq!(row[4], 1.);
            linearized_step(
                &mut world,
                &row,
                step == 17 && !scatter,
                ordered,
                markers.as_ref(),
            );
            if ordered && step == 1 {
                assert_eq!(world.hydraulic_state(0).unwrap().0.spool, row[5]);
            }
            if scene == 2 && step == 1 {
                let ball = world.body(2).unwrap();
                let vy = ball.velocity.y - 0.3 * ball.angular_velocity.x;
                assert!((vy + 0.125).abs() < 1e-9);
            }
            if scatter {
                // Isolate the mechanical solve. No pose, rate or joint
                // reaction ever comes from the reference.
                assert!(world.set_hydraulic_state(
                    0,
                    State {
                        spool: row[5],
                        pressure: [row[6], row[7], 0.]
                    }
                ));
            }
            assert!((world.time() - DT * step as f64).abs() < 1e-15);
            // Sparse ordering and initial marker geometry both affect
            // 1e-8 pressure finite differences with an open valve.
            let coupled = scene != 2 && !scatter && step > 1;
            for (i, value) in (5..).zip(measure(&world)) {
                let (tight, drift) = match i {
                    5 => (1e-14, 5e-9),
                    6 | 7 => (1e-4, if ordered { 5e4 } else { 3.5e4 }),
                    8 | 11..=17 | 30..=36 => (1e-13, if ordered { 1.1e-5 } else { 8e-6 }),
                    9 | 18..=23 | 37..=42 => (1e-10, if ordered { 4.5e-3 } else { 3e-3 }),
                    10 | 24..=29 | 43..=48 => (5e-7, 250.),
                    49..=51 | 55..=57 => (5e-6, 150.),
                    _ => (2e-6, 0.015),
                };
                let limit = if framed {
                    marker_bound(i)
                } else if coupled {
                    drift
                } else {
                    tight
                };
                assert!(
                    (value - row[i]).abs() <= limit,
                    "scatter={scatter} scene={scene} step {step} field {i}: {value} vs {}",
                    row[i]
                );
            }
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn linearized_crane_evolves_chambers_and_joints() {
    replay_linearized_crane(false, false, false);
    replay_linearized_crane(false, true, false);
}

#[test]
fn linearized_crane_with_supplied_pressures_isolates_constraint_response() {
    replay_linearized_crane(true, false, false);
    replay_linearized_crane(true, true, false);
}

#[test]
fn linearized_recovery_speed_is_per_row_and_can_be_disabled() {
    for pin in [false, true] {
        let mut world = System::new(Vec3::ZERO);
        let mut support = Body::new(1., Vec3::ZERO).unwrap();
        support.fixed = true;
        world.add_body(support);
        world.add_body(Body::new(500., Vec3::X).unwrap());
        world
            .add_hydraulic(
                0,
                1,
                Vec3::ZERO,
                Vec3::ZERO,
                Actuator::default(),
                State::default(),
            )
            .unwrap();
        let joint = if pin {
            Joint::revolute(0, 1, Vec3::X, Vec3::Z, world.bodies())
        } else {
            Joint::spherical(0, 1, Vec3::X, world.bodies())
        };
        world.joints.push(joint.unwrap());
        world.body_mut(1).unwrap().position += Vec3::new(0., 0.001, -0.001);
        let saved = world.checkpoint().unwrap();
        for limit in [None, Some(0.), Some(0.25)] {
            let mut test = System::from_checkpoint(&saved).unwrap();
            assert!(test.set_max_penetration_recovery_speed(limit));
            test.step_linearized_hydraulics(DT).unwrap();
            let speed = limit.unwrap_or(0.6);
            // The spherical constraint projects the gap into B's frame,
            // so its Jacobian includes the lever arm from B to A.
            let body = test.body(1).unwrap();
            let arm = if pin {
                Vec3::ZERO
            } else {
                Vec3::new(0., -0.001, 0.001)
            };
            let velocity = body.velocity + body.angular_velocity.cross(arm);
            assert!((velocity - Vec3::new(0., -speed, speed)).norm() < 1e-12);
        }
    }
}

#[test]
fn absolute_marker_placement_matches_all_crane_pressure_samples() {
    replay_linearized_crane(false, true, true);
}

#[test]
fn marker_and_frame_force_validation_is_transactional() {
    let mut world = crane();
    let frames = placement(&world);
    let setup = world.hydraulic_markers(&frames).unwrap();
    assert_eq!(setup.joints.len(), 2);
    assert_eq!(setup.lengths.len(), 1);
    let before = world.checkpoint().unwrap();
    assert!(world.hydraulic_markers(&frames[..1]).is_err());
    for rotation in [
        Quat::IDENTITY,
        Quat::new(0., 0., 0., 0.),
        Quat::new(f64::NAN, 0., 0., 0.),
    ] {
        assert!(world
            .hydraulic_markers(&[
                Frame {
                    rotation,
                    ..frames[0]
                },
                frames[1]
            ])
            .is_err());
    }
    for change in 0..6 {
        let mut malformed = setup.clone();
        match change {
            0 => malformed.joints.clear(),
            1 => malformed.joints[0][1].position.x += 0.01,
            2 => malformed.joints[1][0].rotation.w = f64::NAN,
            3 => malformed.joints[0][0].rotation = Quat::IDENTITY,
            4 => malformed.lengths[0] = 1.,
            _ => malformed.lengths.clear(),
        }
        assert!(world.step_marker_hydraulics(DT, &malformed).is_err());
    }
    assert!(world.step_marker_hydraulics(0., &setup).is_err());
    assert_eq!(before, world.checkpoint().unwrap());
    let boom = world.body_mut(1).unwrap();
    let slot = boom.add_accumulator().unwrap();
    assert!(boom.accumulate_frame_force(slot, Vec3::Y, Vec3::X));
    let saved = boom.accumulator(slot).unwrap();
    assert!((saved.force - Vec3::Y).norm() < 1e-14 && (saved.torque - Vec3::Z).norm() < 1e-14);
    assert!(!boom.accumulate_frame_force(slot, Vec3::X * f64::INFINITY, Vec3::ZERO));
    assert_eq!(boom.accumulator(slot), Some(saved));
    world.step_marker_hydraulics(DT, &setup).unwrap();
}

fn marker_bound(i: usize) -> f64 {
    match i {
        5..=7 => 0.,
        8 | 9 | 11..=23 | 30..=42 => 2e-14,
        _ => 1e-10,
    }
}

#[test]
fn oblique_spherical_marker_clamps_two_components() {
    let mut world = crane_at(std::f64::consts::PI / 6.);
    let mut frames = placement(&world);
    frames[1].rotation = Quat::from_axis_angle(Vec3::Z, std::f64::consts::FRAC_PI_4);
    let markers = world.hydraulic_markers(&frames).unwrap();
    world.body_mut(2).unwrap().position.y += 1e-4;
    assert!(world.set_max_penetration_recovery_speed(Some(0.125)));
    let rows = include_str!("hydraulic-crane-markers.csv").lines();
    assert_eq!(rows.clone().count(), 8);
    for (step, line) in (1..).zip(rows) {
        let row: Vec<_> = line.split(',').map(|v| v.parse::<f64>().unwrap()).collect();
        assert_eq!(row.len(), 61);
        assert_eq!(&row[..2], &[2., f64::from(step)]);
        linearized_step(&mut world, &row, step == 2, true, Some(&markers));
        for (i, value) in (5..).zip(measure(&world)) {
            assert!(
                (value - row[i]).abs() <= marker_bound(i),
                "tilted step {step} field {i}: {value} vs {}",
                row[i]
            );
        }
        if step == 1 {
            let b = world.body(2).unwrap();
            let speed = b.velocity.y - 0.3 * b.angular_velocity.x;
            assert!((speed + 0.125 * std::f64::consts::SQRT_2).abs() < 1e-9);
        }
    }
}

/// The crane with its two joints as the lock joints of Chrono: ChLinkLockRevolute and ChLinkLockSpherical, which the
/// trailer hitch, the balancer pins and the suspension templates build.
fn locked_crane() -> System {
    let mut world = crane();
    let hinge = Frame::new(
        Vec3::ZERO,
        Quat::from_axis_angle(Vec3::X, std::f64::consts::FRAC_PI_2),
    );
    let tip = Vec3::new(FRAC_PI_6.cos(), 0., FRAC_PI_6.sin());
    world.joints[0] = Joint::lock_revolute(0, 1, hinge, world.bodies()).unwrap();
    world.joints[1] = Joint::lock_spherical(1, 2, tip, world.bodies()).unwrap();
    world
}

#[test]
fn lock_joints_step_as_the_direct_joints() {
    type Step = fn(&mut System, &HydraulicMarkers);
    let steps: [(&str, Step); 4] = [
        ("implicit", |w, _| {
            w.step_implicit_hydraulics(DT, 50, 1e-4).unwrap();
        }),
        ("linearized", |w, _| {
            w.step_linearized_hydraulics(DT).unwrap()
        }),
        ("sparse", |w, _| w.step_sparse_qr_hydraulics(DT).unwrap()),
        ("marker", |w, m| w.step_marker_hydraulics(DT, m).unwrap()),
    ];
    // With an open valve one rounding error in the input moves the two finite-difference steps as much as a change of
    // joint does (step_linearized_hydraulics), so these compare with the valve closed.
    let cases = steps.into_iter().flat_map(|(name, step)| {
        let open = matches!(name, "implicit" | "marker").then_some(0.5);
        [Some(0.), open]
            .into_iter()
            .flatten()
            .map(move |command| (name, step, command))
    });
    for (name, step, command) in cases {
        let (mut plain, mut locked) = (crane(), locked_crane());
        let setup = plain.hydraulic_markers(&placement(&plain)).unwrap();
        let locks = locked.hydraulic_markers(&placement(&locked)).unwrap();
        for world in [&mut plain, &mut locked] {
            assert!(world.set_hydraulic_command(0, command));
        }
        for _ in 0..20 {
            step(&mut plain, &setup);
            step(&mut locked, &locks);
        }
        for id in [1, 2] {
            let (a, b) = (plain.body(id).unwrap(), locked.body(id).unwrap());
            assert!((a.position - b.position).norm() < 1e-12, "{name}");
            assert!((a.velocity - b.velocity).norm() < 1e-10, "{name}");
        }
        for id in 0..2 {
            let (a, b) = (
                plain.hydraulic_joint_reaction(id).unwrap(),
                locked.hydraulic_joint_reaction(id).unwrap(),
            );
            assert!((a.force - b.force).norm() < 1e-9 * a.force.norm(), "{name}");
        }
    }
    // A marker that is not a rotation is refused.
    let mut bad = locked_crane();
    let Joint::Anchored {
        rotation: Rotation::LockRevolute { marker_a, .. },
        ..
    } = &mut bad.joints[0]
    else {
        panic!("no lock revolute")
    };
    marker_a.w = 3.;
    assert!(bad.step_implicit_hydraulics(DT, 50, 1e-4).is_err());
}
