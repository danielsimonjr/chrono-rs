//! Adapted from src/tests/unit_tests/multicore/utest_MCORE_bodyauxref.cpp
//! by Radu Serban, Project Chrono (BSD-3-Clause). Run the same pendulums
//! with the Rust PSOR and Barzilai–Borwein solvers.
use chrono_rs::{
    joints::{Joint, Solver},
    math::{Frame, Quat, Vec3},
    physics::{Body, Nsc, System},
};
use std::f64::consts::FRAC_PI_2;

const DT: f64 = 0.001;
const STEPS: usize = 5000;

fn pendulums(solver: Solver) -> System {
    let mut world = System::new(-9.81 * Vec3::Z);
    assert!(world.set_nsc(Some(Nsc::default())));
    world.joint_solver = solver;
    let mut ground = Body::new(1., Vec3::ZERO).unwrap();
    ground.fixed = true;
    let base = world.add_body(ground);
    let z_to_y = Quat::from_axis_angle(Vec3::X, -FRAC_PI_2);
    for pin in [Vec3::Y, -Vec3::Y] {
        let mut body = Body::new(1., Vec3::ZERO).unwrap();
        body.inertia = Vec3::new(0.2, 1., 1.);
        if pin == Vec3::Y {
            body.position = pin + Vec3::X;
        } else {
            body.set_com_to_reference(Frame::new(Vec3::X, Quat::IDENTITY))
                .unwrap();
            body.set_reference_to_world(Frame::new(pin, Quat::IDENTITY))
                .unwrap();
        }
        let id = world.add_body(body);
        let hinge =
            Joint::lock_revolute(base, id, Frame::new(pin, z_to_y), world.bodies()).unwrap();
        world.joints.push(hinge);
    }
    world
}

fn twins(solver: Solver) {
    let mut world = pendulums(solver);
    let mut replay: Option<System> = None;
    let mut lowest = 0f64;
    for step in 1..=STEPS {
        world.step(DT).unwrap();
        let a = world.body(1).unwrap().moving_frame();
        let b = world.body(2).unwrap().moving_frame();
        let pin = world.body(2).unwrap().reference_moving_frame();
        assert!((a.frame.position - b.frame.position - 2. * Vec3::Y).norm() < 1e-6);
        assert!((a.frame.rotation.vector() - b.frame.rotation.vector()).norm() < 1e-6);
        assert!((a.frame.rotation.w - b.frame.rotation.w).abs() < 1e-6);
        assert!((a.velocity - b.velocity).norm() < 1e-6);
        assert!((a.angular_velocity - b.angular_velocity).norm() < 1e-6);
        assert!((a.acceleration - b.acceleration).norm() < 1e-5);
        assert!((a.angular_acceleration - b.angular_acceleration).norm() < 1e-5);
        // Semi-implicit integration leaves a small second-order pin error.
        assert!((pin.frame.position + Vec3::Y).norm() < 5e-6);
        lowest = lowest.min(b.frame.position.z);

        if step == STEPS / 2 {
            replay = Some(System::from_checkpoint(&world.checkpoint().unwrap()).unwrap());
        } else if let Some(restored) = &mut replay {
            restored.step(DT).unwrap();
        }
        if let Some(restored) = &replay {
            assert_eq!(restored.body(1).unwrap().moving_frame(), a);
            assert_eq!(restored.body(2).unwrap().moving_frame(), b);
            assert_eq!(restored.body(2).unwrap().reference_moving_frame(), pin);
        }
    }
    assert!(lowest < -0.999);
    assert_eq!(
        world.checkpoint().unwrap(),
        replay.unwrap().checkpoint().unwrap()
    );
}

#[test]
fn psor_centroidal_and_auxiliary_pendulums_match() {
    twins(Solver::Psor);
}

#[test]
fn bb_centroidal_and_auxiliary_pendulums_match() {
    twins(Solver::BarzilaiBorwein);
}

#[test]
fn rotating_marker_jacobian_accounts_for_pin_error() {
    let mut world = pendulums(Solver::Psor);
    // Deliberately separate the pins in X. In marker B's rotating coordinates
    // the vertical velocity constraint is vz = -d * omega_y, where d is the
    // current COM-to-ground-pin distance, not the original unit length.
    let d = 1.1;
    world.body_mut(1).unwrap().position.x = d;
    world.step(DT).unwrap();
    let b = world.body(1).unwrap();
    // Unit mass and unit Y inertia. Project the free fall onto that constraint.
    let omega = 9.81 * DT * d / (1. + d * d);
    assert!((b.angular_velocity.y - omega).abs() < 1e-9);
    assert!((b.velocity.z + d * omega).abs() < 1e-9);
}
