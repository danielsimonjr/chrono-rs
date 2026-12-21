//! Native dynamics for archived constant-speed rotation motors.

use crate::{
    drive::Drive,
    joints::Joint,
    math::{Frame, Vec3},
    physics::{Body, System},
};

/// A ChLinkMotorRotationSpeed with its attachment frame in world coordinates.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MotorSpec {
    pub first: usize,
    pub second: usize,
    pub frame: Frame,
    /// Angular velocity of the first body relative to the second about frame Z.
    pub speed: f64,
}

/// Contact-free rotors advanced with the native rigid system's default solver.
#[derive(Clone, Debug)]
pub struct Simulation {
    system: System,
    drives: Vec<usize>,
}

impl Simulation {
    pub(super) fn new(bodies: Vec<Body>, gravity: Vec3, motors: &[MotorSpec]) -> Option<Self> {
        if !gravity.is_finite() {
            return None;
        }
        let mut system = System::new(gravity);
        let mut driven = vec![false; bodies.len()];
        for mut body in bodies {
            body.validate().ok()?;
            if body.radius != 0.
                || body.cuboid.is_some()
                || body.capsule.is_some()
                || body.cylinder.is_some()
                || body.mesh.is_some()
                || body.accumulator_count() != 0
            {
                return None;
            }
            body.clear_loads();
            system.add_body(body);
        }

        let mut drives = Vec::with_capacity(motors.len());
        for &MotorSpec {
            first,
            second,
            frame,
            speed,
        } in motors
        {
            let bodies = system.bodies();
            let rotor = match (bodies.get(first)?.fixed, bodies.get(second)?.fixed) {
                (true, false) => second,
                (false, true) => first,
                _ => return None,
            };
            if driven[rotor] || !frame.rotation.norm().is_normal() {
                return None;
            }
            driven[rotor] = true;
            let axis = frame.rotation.normalized().rotate(Vec3::Z);
            // Drive enforces B relative to A, whereas Chrono drives the first
            // relative to the second. Swapping the pair also gives the correct
            // sign for GetMotorTorque on the first body.
            let hinge = Joint::revolute(second, first, frame.position, axis, bodies)?;
            let drive = Drive::rotation(second, first, axis, speed, None, bodies)?;
            system.joints.push(hinge);
            drives.push(system.joints.len());
            system.joints.push(Joint::Drive(drive));
        }
        if system
            .bodies()
            .iter()
            .zip(driven)
            .any(|(body, driven)| !body.fixed && !driven)
        {
            return None;
        }
        Some(Self { system, drives })
    }

    /// Advance the entire system. Failed steps leave time and reactions unchanged.
    pub fn step(&mut self, dt: f64) -> Option<()> {
        self.system.step(dt).ok()
    }

    pub fn time(&self) -> f64 {
        self.system.time()
    }

    pub fn bodies(&self) -> &[Body] {
        self.system.bodies()
    }

    /// Signed torque on the first body in N m, indexed by archive motor order.
    /// Zero before the first step.
    pub fn torque(&self, index: usize) -> Option<f64> {
        let joint = *self.drives.get(index)?;
        if self.time() == 0. {
            Some(0.)
        } else {
            self.system.drive_reaction(joint)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::Quat;
    use std::f64::consts::{FRAC_PI_2, PI};

    fn fixture() -> (Vec<Body>, [MotorSpec; 2]) {
        let rotor = Body::new(1., Vec3::ZERO).unwrap();
        let mut ground = rotor.clone();
        ground.fixed = true;
        let mut tilted = rotor.clone();
        tilted.orientation = Quat::from_axis_angle(Vec3::Y, FRAC_PI_2);
        tilted.inertia = Vec3::new(3., 4., 5.);
        let motors = [
            MotorSpec {
                first: 0,
                second: 1,
                frame: Frame::IDENTITY,
                speed: PI,
            },
            MotorSpec {
                first: 2,
                second: 0,
                frame: Frame::new(tilted.position, tilted.orientation),
                speed: -2.,
            },
        ];
        (vec![ground, rotor, tilted], motors)
    }

    #[test]
    fn shared_ground_both_body_orders_and_impulse_signs() {
        let (bodies, motors) = fixture();
        let mut sim = Simulation::new(bodies, Vec3::Y * -9.81, &motors).unwrap();
        let dt = 1. / 128.;
        assert_eq!(sim.torque(0), Some(0.));
        assert_eq!(sim.torque(2), None);
        sim.step(dt).unwrap();
        assert!((sim.torque(0).unwrap() - PI / dt).abs() < 1e-10);
        assert!((sim.torque(1).unwrap() + 10. / dt).abs() < 1e-10);
        let torque = sim.torque(0);
        assert!(sim.step(f64::NAN).is_none());
        assert_eq!(sim.time(), dt);
        assert_eq!(sim.torque(0), torque);
        sim.step(dt).unwrap();
        for (i, omega) in [Vec3::ZERO, Vec3::Z * -PI, Vec3::X * -2.]
            .into_iter()
            .enumerate()
        {
            assert!((sim.bodies()[i].angular_velocity - omega).norm() < 1e-12);
            assert!(sim.bodies()[i].position.norm() < 1e-12);
        }
        assert!(sim.torque(0).unwrap().abs() < 1e-10);
        assert!(sim.torque(1).unwrap().abs() < 1e-10);
    }

    #[test]
    fn each_rotor_requires_one_motor_to_ground() {
        let (bodies, [first, second]) = fixture();
        for motors in [
            vec![first],
            vec![first, second, first],
            vec![
                first,
                MotorSpec {
                    second: 1,
                    ..second
                },
            ],
        ] {
            assert!(Simulation::new(bodies.clone(), Vec3::ZERO, &motors).is_none());
        }
    }
}
