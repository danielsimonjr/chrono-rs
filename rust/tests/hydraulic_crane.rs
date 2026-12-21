//! ChSystemSMC crane from demo_MBS_hydraulic_crane, driven by a reversing
//! valve command. A second run applies a transverse force to the payload.
use chrono_rs::{
    hydraulic::{Actuator, Cylinder, State},
    joints::Joint,
    math::{Quat, Vec3},
    physics::{Body, System},
};
use std::f64::consts::FRAC_PI_6;

const DT: f64 = 5e-4;

fn crane() -> System {
    let mut world = System::new(-Vec3::Z * 9.8);
    let mut ground = Body::new(1., Vec3::ZERO).unwrap();
    ground.fixed = true;
    world.add_body(ground);
    let center = Vec3::new(FRAC_PI_6.cos(), 0., FRAC_PI_6.sin()) * 0.5;
    let mut boom = Body::new(500., center).unwrap();
    boom.orientation = Quat::from_axis_angle(Vec3::Y, -FRAC_PI_6);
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
    world.joints.swap(0, 1);
    assert!(world.hydraulic_joint_reaction(0).is_none());
}
