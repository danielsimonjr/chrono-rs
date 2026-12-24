//! Adapted from src/tests/unit_tests/physics/utest_CH_double_pend.cpp
//! by Radu Serban, Project Chrono (BSD-3-Clause). Compare the Rust
//! rigid-body revolutes to an independent two-angle ODE solution.

use chrono_rs::{
    joints::{Joint, Solver},
    math::Vec3,
    physics::{Body, System},
};

const DT: f64 = 2e-4;
const STEPS: usize = 5000;

/// Both angles are absolute, measured from the positive x axis.
#[derive(Default)]
struct Pendulum {
    phi1: f64,
    phi2: f64,
    omega1: f64,
    omega2: f64,
}

impl Pendulum {
    fn advance(&mut self) {
        // As in Chrono's ODEModel, integrate ten times more finely. With
        // both lengths, masses and central inertias equal to one, the
        // generalized mass matrix has constant diagonal (2.25, 1.25).
        let h = DT / 10.0;
        for _ in 0..10 {
            let (sin, cos) = (self.phi2 - self.phi1).sin_cos();
            let m12 = 0.5 * cos;
            let det = 2.25 * 1.25 - m12 * m12;
            let f1 = -15.0 * self.phi1.cos() + 0.5 * self.omega2.powi(2) * sin;
            let f2 = -5.0 * self.phi2.cos() - 0.5 * self.omega1.powi(2) * sin;
            self.omega1 += h * (1.25 * f1 - m12 * f2) / det;
            self.omega2 += h * (2.25 * f2 - m12 * f1) / det;
            self.phi1 += h * self.omega1;
            self.phi2 += h * self.omega2;
        }
    }

    fn second_center(&self) -> [f64; 4] {
        let (s1, c1) = self.phi1.sin_cos();
        let (s2, c2) = self.phi2.sin_cos();
        [
            c1 + 0.5 * c2,
            s1 + 0.5 * s2,
            -s1 * self.omega1 - 0.5 * s2 * self.omega2,
            c1 * self.omega1 + 0.5 * c2 * self.omega2,
        ]
    }
}

#[test]
fn psor_matches_minimal_coordinate_ode() {
    compare_to_reference(Solver::Psor);
}

#[test]
fn barzilai_borwein_matches_minimal_coordinate_ode() {
    compare_to_reference(Solver::BarzilaiBorwein);
}

fn compare_to_reference(solver: Solver) {
    let mut system = System::new(Vec3::new(0.0, -10.0, 0.0));
    system.joint_solver = solver;
    let mut ground = Body::new(1.0, Vec3::ZERO).unwrap();
    ground.fixed = true;
    let base = system.add_body(ground);
    let a = system.add_body(Body::new(1.0, Vec3::X * 0.5).unwrap());
    let b = system.add_body(Body::new(1.0, Vec3::X * 1.5).unwrap());
    for (first, second, pivot) in [(base, a, Vec3::ZERO), (a, b, Vec3::X)] {
        let joint = Joint::revolute(first, second, pivot, Vec3::Z, system.bodies()).unwrap();
        system.joints.push(joint);
    }

    let mut reference = Pendulum::default();
    let mut state_error = [0.0; 4];
    let mut joint_error = [0.0; 4];
    for _ in 0..STEPS {
        let first = &system.bodies()[a];
        let second = &system.bodies()[b];
        let p = second.position;
        let v = second.velocity;
        let expected = reference.second_center();
        for (i, actual) in [p.x, p.y, v.x, v.y].into_iter().enumerate() {
            state_error[i] += (actual - expected[i]).powi(2);
        }

        // Check both attachment points and the orientation of each hinge axis.
        let r1 = first.orientation.rotate(Vec3::X * 0.5);
        let r2 = second.orientation.rotate(Vec3::X * 0.5);
        let z1 = first.orientation.rotate(Vec3::Z);
        let z2 = second.orientation.rotate(Vec3::Z);
        let errors = [
            first.position - r1,
            first.position + r1 - (p - r2),
            z1 - Vec3::Z,
            z2 - z1,
        ];
        for (sum, error) in joint_error.iter_mut().zip(errors) {
            *sum += error.norm_squared();
        }
        system.step(DT).unwrap();
        reference.advance();
    }

    let rms = |sum: f64| (sum / STEPS as f64).sqrt();
    let states = state_error.map(rms);
    let joints = joint_error.map(rms);
    assert!(states.iter().all(|&e| e < 1e-3), "state RMS {states:?}");
    assert!(joints.iter().all(|&e| e < 1e-6), "hinge RMS {joints:?}");
}
