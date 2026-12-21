// Copyright (c) 2024 projectchrono.org. BSD license, see LICENSE.
//! Prescribed six-axis IndustrialRobot6dof poses and static motor torques.
use crate::{
    math::{Frame, Quat, Vec3},
    spherical_arm::SphericalArm,
};
use std::f64::consts::{FRAC_1_SQRT_2 as S, FRAC_PI_2};

#[derive(Clone, Debug, PartialEq)]
pub struct IndustrialArm {
    kinematics: SphericalArm,
    masses: [f64; 6],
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

    pub fn kinematics(&self) -> &SphericalArm {
        &self.kinematics
    }

    /// Hold a prescribed joint configuration (radians) against uniform world
    /// gravity. This excludes inertial, contact and other external loads.
    pub fn sample(&self, joints: [f64; 6], gravity: Vec3) -> Option<ArmState> {
        if !gravity.is_finite() {
            return None;
        }
        let frames = self.kinematics.frames(joints)?;
        let p = frames.map(|f| f.position);
        let mid = |i: usize| (p[i] + p[i + 1]) * 0.5;
        let centers = [mid(0), mid(1), p[2], mid(3), mid(4), p[6]];
        let mut compensation = [0.; 6];
        // Shift accumulated downstream wrenches from one joint to the next.
        let mut force = Vec3::ZERO;
        let mut moment = Vec3::ZERO;
        for i in (0..6).rev() {
            let weight = gravity * self.masses[i];
            moment += (p[i + 1] - p[i]).cross(force) + (centers[i] - p[i]).cross(weight);
            force += weight;
            compensation[i] = -frames[i].rotation.rotate(Vec3::Z).dot(moment);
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
