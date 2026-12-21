// Copyright (c) 2024 projectchrono.org. BSD license, see LICENSE.
//! Six-axis IndustrialRobot6dof poses, inverse dynamics and torque-driven motion.
mod drive;
use crate::{
    math::{Frame, Quat, Vec3},
    spherical_arm::SphericalArm,
};
pub use drive::{ArmDrive, DriveState};
use std::f64::consts::{FRAC_1_SQRT_2 as S, FRAC_PI_2};

#[derive(Clone, Debug, PartialEq)]
pub struct IndustrialArm {
    kinematics: SphericalArm,
    masses: [f64; 6],
    payload: Option<Payload>,
}

#[derive(Clone, Debug, PartialEq)]
struct Payload {
    mass: f64,
    offset: Vec3,
    inertia: Vec3,
}

/// Load exerted by the environment on the end effector.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ToolWrench {
    /// Applied force in world coordinates (N).
    pub force: Vec3,
    /// Applied free moment in world coordinates (N m).
    pub moment: Vec3,
    /// Force application point relative to the tool center, in tool axes (m).
    pub offset: Vec3,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ArmState {
    pub tool: Frame,
    /// World centers from shoulder through end effector, excluding the fixed base.
    pub centers: [Vec3; 6],
    /// Holding torques about the local positive Z axis of each joint.
    pub compensation: [f64; 6],
}

impl IndustrialArm {
    /// Lengths are shoulder height, upper arm, forearm and wrist to tool.
    /// Chrono creates six moving bodies each with the default mass of 1 kg.
    pub fn new([h, l1, l2, l3]: [f64; 4], base: Frame) -> Option<Self> {
        if ![h, l1, l2, l3].iter().all(|&x| x.is_finite() && x > 0.)
            || !base.position.is_finite()
            || (base.rotation.norm() - 1.).abs() > 1e-10
            || !base.rotation.is_finite()
        {
            return None;
        }
        // Preserve ChQuaternion constants and the marker order of SetupMarkers.
        let zy = Quat::new(S, -S, 0., 0.);
        let zx = Quat::new(S, 0., S, 0.);
        let xy = Quat::new(S, 0., 0., S);
        let tool = zy.conjugate() * Quat::new(0., 0., 0., 1.);
        let elbow = Vec3::new(0., h + l1, 0.);
        let wrist = Vec3::new(l2, h + l1, 0.);
        let frames = [
            Frame::new(Vec3::ZERO, zy),
            Frame::new(Vec3::Y * h, Quat::IDENTITY),
            Frame::new(elbow, Quat::IDENTITY),
            Frame::new(elbow, zx * xy),
            Frame::new(wrist, xy),
            Frame::new(wrist, tool),
            Frame::new(wrist - Vec3::Y * l3, tool),
        ]
        .map(|f| base * f);
        Some(Self {
            kinematics: SphericalArm::new(frames, [0., FRAC_PI_2], [h, l1, l2, l3])?,
            masses: [1.; 6],
            payload: None,
        })
    }

    /// Moving body masses in kg in shoulder-to-tool order.
    pub fn with_masses(mut self, masses: [f64; 6]) -> Option<Self> {
        if !masses.iter().all(|&m| m.is_finite() && m > 0.) {
            return None;
        }
        self.masses = masses;
        Some(self)
    }

    /// Attach a rigid payload of mass (kg) at a center offset (m) from the
    /// tool center. Both offset and principal moments about the payload
    /// center (kg m²) use tool axes. Zero inertia models a point mass.
    /// Replaces any previous payload and affects static and dynamic torque.
    pub fn with_payload(mut self, mass: f64, offset: Vec3, inertia: Vec3) -> Option<Self> {
        let Vec3 { x, y, z } = inertia;
        if !mass.is_finite()
            || mass <= 0.
            || !offset.is_finite()
            || !inertia.is_finite()
            || x < 0.
            || y < 0.
            || z < 0.
            || x > y + z
            || y > x + z
            || z > x + y
        {
            return None;
        }
        self.payload = Some(Payload {
            mass,
            offset,
            inertia,
        });
        Some(self)
    }

    pub fn kinematics(&self) -> &SphericalArm {
        &self.kinematics
    }

    /// Hold a prescribed joint configuration (radians) against uniform world
    /// gravity. This excludes inertial, contact and other external loads.
    pub fn sample(&self, joints: [f64; 6], gravity: Vec3) -> Option<ArmState> {
        self.evaluate(joints, [0.; 6], [0.; 6], gravity, ToolWrench::default())
    }

    /// Motor torques (N m) for prescribed angles, angular rates and angular
    /// accelerations (radians and seconds) with a stationary base. As in the
    /// procedural IndustrialRobot6dof, each moving body has isotropic unit
    /// inertia (kg m²) at its center, independent of its mass. Includes the attached payload, if any.
    pub fn inverse_dynamics(
        &self,
        joints: [f64; 6],
        rates: [f64; 6],
        accelerations: [f64; 6],
        gravity: Vec3,
    ) -> Option<[f64; 6]> {
        self.inverse_dynamics_loaded(joints, rates, accelerations, gravity, ToolWrench::default())
    }

    /// As [Self::inverse_dynamics], including the torque needed to oppose
    /// an external wrench at the tool. The wrench adds no mass or inertia.
    pub fn inverse_dynamics_loaded(
        &self,
        joints: [f64; 6],
        rates: [f64; 6],
        accelerations: [f64; 6],
        gravity: Vec3,
        load: ToolWrench,
    ) -> Option<[f64; 6]> {
        Some(
            self.evaluate(joints, rates, accelerations, gravity, load)?
                .compensation,
        )
    }

    fn centers(p: [Vec3; 7]) -> [Vec3; 6] {
        let mid = |i: usize| (p[i] + p[i + 1]) * 0.5;
        [mid(0), mid(1), p[2], mid(3), mid(4), p[6]]
    }

    fn evaluate(
        &self,
        joints: [f64; 6],
        rates: [f64; 6],
        accelerations: [f64; 6],
        gravity: Vec3,
        load: ToolWrench,
    ) -> Option<ArmState> {
        if !load.force.is_finite()
            || !load.moment.is_finite()
            || !load.offset.is_finite()
            || !gravity.is_finite()
            || !rates.into_iter().chain(accelerations).all(f64::is_finite)
        {
            return None;
        }
        let frames = self.kinematics.frames(joints)?;
        let p = frames.map(|f| f.position);
        let centers = Self::centers(p);
        let axes = frames.map(|f| f.rotation.rotate(Vec3::Z));

        // Forward Newton–Euler recursion in world coordinates. Each axis
        // rotates with its parent. Subtract gravity once at the base.
        let mut pivot = -gravity;
        let mut omega = Vec3::ZERO;
        let mut alpha = Vec3::ZERO;
        let mut forces = [Vec3::ZERO; 6];
        let mut couples = [Vec3::ZERO; 6];
        for i in 0..6 {
            let relative = axes[i] * rates[i];
            alpha += axes[i] * accelerations[i] + omega.cross(relative);
            omega += relative;
            let acceleration = |r| pivot + alpha.cross(r) + omega.cross(omega.cross(r));
            forces[i] = acceleration(centers[i] - p[i]) * self.masses[i];
            couples[i] = alpha; // I = identity, so omega x (I omega) vanishes.
            pivot = acceleration(p[i + 1] - p[i]);
        }

        let mut compensation = [0.; 6];
        // Shift accumulated downstream wrenches from one joint to the next.
        // Start with the opposing wrench at the tool center. The offset
        // follows the moving tool, while force and moment are world vectors.
        let mut force = -load.force;
        let mut moment = frames[6].rotation.rotate(load.offset).cross(force) - load.moment;
        if let Some(payload) = &self.payload {
            // The last pivot acceleration is now at the tool center. Shift
            // to the payload COM, then move its required wrench back to TCP.
            let rotation = frames[6].rotation;
            let r = rotation.rotate(payload.offset);
            let f = (pivot + alpha.cross(r) + omega.cross(omega.cross(r))) * payload.mass;
            let inertia = |world| {
                let v = rotation.conjugate().rotate(world);
                let d = payload.inertia;
                rotation.rotate(Vec3::new(d.x * v.x, d.y * v.y, d.z * v.z))
            };
            force += f;
            moment += r.cross(f) + inertia(alpha) + omega.cross(inertia(omega));
        }
        for i in (0..6).rev() {
            moment +=
                (p[i + 1] - p[i]).cross(force) + (centers[i] - p[i]).cross(forces[i]) + couples[i];
            force += forces[i];
            compensation[i] = axes[i].dot(moment);
        }
        if !compensation.iter().all(|t| t.is_finite()) {
            return None;
        }
        Some(ArmState {
            tool: frames[6],
            centers,
            compensation,
        })
    }
}
