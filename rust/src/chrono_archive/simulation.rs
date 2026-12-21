//! Native dynamics for archived rotation motors.

use super::{functions::Functions, Motor};
use crate::{
    drive::Drive,
    joints::Joint,
    math::Vec3,
    physics::{Body, System},
};

/// Contact-free rotors advanced with the native rigid system's default solver.
#[derive(Clone, Debug)]
pub struct Simulation {
    system: System,
    drives: Vec<usize>,
    functions: Functions,
    commands: Vec<u32>,
}

impl Simulation {
    pub(super) fn new(
        bodies: Vec<Body>,
        gravity: Vec3,
        motors: &[Motor],
        functions: Functions,
    ) -> Option<Self> {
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
        for &Motor {
            first,
            second,
            frame,
            ..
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
            let drive = Drive::rotation(second, first, axis, 0., None, bodies)?;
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
        Some(Self {
            system,
            drives,
            functions,
            commands: motors.iter().map(|m| m.function).collect(),
        })
    }

    /// Advance the entire system. Failed steps leave time and reactions unchanged.
    pub fn step(&mut self, dt: f64) -> Option<()> {
        // EulerImplicitLinearized loads both Ct and the auxiliary angle
        // derivative before scattering the new time. For a centered rotor
        // the auxiliary angle and the hinge advance by the same dt * speed.
        let speeds = self.functions.commands(&self.commands, self.time())?;
        let mut updates = Vec::with_capacity(self.drives.len());
        for (&id, speed) in self.drives.iter().zip(speeds) {
            let Joint::Drive(mut drive) = self.system.joints[id] else {
                return None;
            };
            if !drive.set_speed(speed) {
                return None;
            }
            updates.push(Joint::Drive(drive));
        }
        // The solver rolls back motion and reactions on failure. Restore the
        // old motor targets too, without cloning bodies or the command graph.
        let swap = |system: &mut System, updates: &mut [Joint]| {
            for (&id, joint) in self.drives.iter().zip(updates) {
                std::mem::swap(&mut system.joints[id], joint);
            }
        };
        swap(&mut self.system, &mut updates);
        if self.system.step(dt).is_err() {
            swap(&mut self.system, &mut updates);
            return None;
        }
        Some(())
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
    use crate::{
        math::{Frame, Quat},
        vehicle_json::Object,
    };
    use std::f64::consts::{FRAC_PI_2, PI};

    fn fixture() -> (Vec<Body>, [Motor; 2]) {
        let rotor = Body::new(1., Vec3::ZERO).unwrap();
        let mut ground = rotor.clone();
        ground.fixed = true;
        let mut tilted = rotor.clone();
        tilted.orientation = Quat::from_axis_angle(Vec3::Y, FRAC_PI_2);
        tilted.inertia = Vec3::new(3., 4., 5.);
        let motors = [
            Motor {
                first: 0,
                second: 1,
                frame: Frame::IDENTITY,
                id: 1,
                function: 3,
            },
            Motor {
                first: 2,
                second: 0,
                frame: Frame::new(tilted.position, tilted.orientation),
                id: 2,
                function: 4,
            },
        ];
        (vec![ground, rotor, tilted], motors)
    }

    fn graph(a: &str, b: &str) -> Functions {
        let mut graph = Functions::default();
        for record in [a, b] {
            graph.read(&Object::parse_archive(record).unwrap()).unwrap();
        }
        graph
    }

    #[test]
    fn left_endpoint_commands_and_undefined_speed_rollback() {
        let (bodies, motors) = fixture();
        let functions = graph(
            r#"{"_type":"ChFunctionRamp","_object_ID":3,"m_y0":1,"m_ang_coeff":-8}"#,
            r#"{"_type":"ChFunctionOperator","_object_ID":4,"operation_type":"DIV",
                "m_first_fun":{"_type":"ChFunctionConst","_object_ID":5,"m_constant":2},
                "m_second_fun":{"_type":"ChFunctionRamp","_object_ID":6,"m_y0":1,"m_ang_coeff":-4}}"#,
        );
        let mut sim = Simulation::new(bodies, Vec3::ZERO, &motors, functions).unwrap();
        sim.step(0.125).unwrap();
        assert!((sim.bodies()[1].angular_velocity.z + 1.).abs() < 1e-12);
        // This sample changes both targets, but the system rejects the step.
        let joints = sim.system.joints.clone();
        assert!(sim.step(0.).is_none());
        assert_eq!(sim.system.joints, joints);
        sim.step(0.125).unwrap();
        assert!(sim.bodies()[1].angular_velocity.norm() < 1e-12);
        assert!((sim.bodies()[2].angular_velocity.x - 4.).abs() < 1e-12);
        let before = sim.clone();
        assert!(sim.step(0.125).is_none());
        assert_eq!(sim.time(), 0.25);
        assert_eq!(sim.system.joints, before.system.joints);
        for i in 0..2 {
            assert_eq!(sim.torque(i), before.torque(i));
            assert_eq!(
                sim.bodies()[i + 1].orientation,
                before.bodies()[i + 1].orientation
            );
        }
    }

    #[test]
    fn shared_ground_both_body_orders_and_impulse_signs() {
        let (bodies, motors) = fixture();
        let functions = graph(
            r#"{"_type":"ChFunctionConst","_object_ID":3,"m_constant":3.141592653589793}"#,
            r#"{"_type":"ChFunctionConst","_object_ID":4,"m_constant":-2}"#,
        );
        let mut sim = Simulation::new(bodies, Vec3::Y * -9.81, &motors, functions).unwrap();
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
                Motor {
                    second: 1,
                    ..second
                },
            ],
        ] {
            assert!(
                Simulation::new(bodies.clone(), Vec3::ZERO, &motors, Functions::default())
                    .is_none()
            );
        }
    }
}
