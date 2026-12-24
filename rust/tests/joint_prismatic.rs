//! Inclined offset slider from utest_JOINT_prismatic.cpp, Case 02.
use chrono_rs::{
    joints::{Joint, Solver},
    math::{Quat, Vec3},
    physics::{Body, Nsc, System},
    solver::ChronoPsor,
};
use std::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_4};

const DT: f64 = 0.0005;
const G: f64 = 9.80665;

fn close(actual: Vec3, expected: Vec3, tolerance: f64) {
    assert!(
        (actual - expected).norm() < tolerance,
        "{actual:?} vs {expected:?}"
    );
}

#[test]
fn signed_guide_wrench_and_drift_match_chrono_after_global_rotation() {
    let mut rows = include_str!("joint-prismatic.csv").lines();
    for (scene, global) in [Quat::IDENTITY, Quat::new(0.5, 0.5, 0.5, 0.5)]
        .into_iter()
        .enumerate()
    {
        let mut world = System::new(global.rotate(-G * Vec3::Z));
        assert!(world.set_nsc(Some(Nsc::default())));
        world.joint_solver = Solver::ChronoPsor;
        assert!(world.set_chrono_psor_settings(ChronoPsor {
            max_iterations: 300,
            tolerance: DT * 1e-6,
            ..Default::default()
        }));
        let anchor = global.rotate(Vec3::new(1., 2., 3.));
        let frame = global * Quat::from_axis_angle(Vec3::X, -FRAC_PI_4);
        let mut guide = Body::new(1., Vec3::ZERO).unwrap();
        guide.fixed = true;
        guide.orientation = global;
        let a = world.add_body(guide);
        let mut slider = Body::new(1., anchor + frame.rotate(2. * Vec3::X)).unwrap();
        slider.orientation = frame;
        slider.inertia = Vec3::new(0.04, 0.1, 0.1);
        let b = world.add_body(slider);
        let joint = Joint::prismatic(a, b, anchor, frame.rotate(Vec3::Z), world.bodies()).unwrap();
        world.joints.push(joint);
        assert_eq!(world.prismatic_reaction(0), None);
        for step in 1..=1000 {
            world.step(DT).unwrap();
            let body = world.body(b).unwrap();
            let q = body.orientation;
            let local = |v| frame.conjugate().rotate(v);
            let offset = local(body.position + q.rotate(-2. * Vec3::X) - anchor);
            let weight = G * FRAC_1_SQRT_2;
            let travel = -weight * DT * DT * f64::from(step * (step + 1)) / 2.;
            close(offset, travel * Vec3::Z, 1e-11);
            let reaction = world.prismatic_reaction(0).unwrap();
            let force = local(reaction.force);
            let torque = local(reaction.torque);
            close(force, weight * Vec3::Y, 1e-7);
            close(torque, weight * Vec3::new(-travel, 0., 2.), 2e-7);
            if step != 1 && step % 20 != 0 {
                continue;
            }
            let row: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|v| v.parse().unwrap())
                .collect();
            assert_eq!(row.len(), 22);
            assert_eq!((row[0], row[1]), (scene as f64, f64::from(step)));
            assert!((row[2] - world.time()).abs() < 1e-14);
            let xyz = |i: usize| Vec3::new(row[i], row[i + 1], row[i + 2]);
            close(body.position, xyz(3), 1.1e-9);
            assert!((q.w - row[6]).abs() < 1e-12);
            close(q.vector(), xyz(7), 1e-12);
            close(offset, xyz(13), 1.1e-9);
            // Chrono iterates the offset translation and angular rows separately.
            // The arm² / inertia ratio is 40, leaving (40/41)^300 of the
            // transverse load on step one. Rust eliminates the arm analytically.
            let deficit = if step == 1 {
                weight * (40_f64 / 41.).powi(300)
            } else {
                0.
            };
            close(
                body.velocity,
                xyz(10) - frame.rotate(DT * deficit * Vec3::Y),
                1e-10,
            );
            close(force, xyz(16) + deficit * Vec3::Y, 1e-7);
            close(torque, xyz(19) + deficit * Vec3::new(-travel, 0., 2.), 2e-7);
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn prismatic_couple_uses_joint_index_and_survives_failed_steps() {
    let mut world = System::new(Vec3::ZERO);
    let mut guide = Body::new(1., Vec3::ZERO).unwrap();
    guide.fixed = true;
    world.add_body(guide);
    for _ in 0..2 {
        world.add_body(Body::new(1., Vec3::ZERO).unwrap());
    }
    world
        .joints
        .push(Joint::weld(0, 1, world.bodies()).unwrap());
    world
        .joints
        .push(Joint::prismatic(0, 2, Vec3::ZERO, Vec3::Z, world.bodies()).unwrap());
    let torque = Vec3::new(1., -2., 3.);
    world.body_mut(2).unwrap().apply_torque(torque);
    world.step(DT).unwrap();
    assert!(world.prismatic_reaction(0).is_none());
    assert!(world.prismatic_reaction(2).is_none());
    let reaction = world.prismatic_reaction(1).unwrap();
    close(reaction.force, Vec3::ZERO, 1e-12);
    close(reaction.torque, torque, 1e-12);
    assert!(world.step(0.).is_err());
    assert_eq!(world.prismatic_reaction(1), Some(reaction));
    let mut restored = System::from_checkpoint(&world.checkpoint().unwrap()).unwrap();
    assert!(restored.prismatic_reaction(1).is_none());
    restored.step(DT).unwrap();
    close(
        restored.prismatic_reaction(1).unwrap().torque,
        Vec3::ZERO,
        1e-12,
    );
}
