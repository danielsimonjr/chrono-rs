//! Prescribed joint motion and gravity loads for Chrono's procedural
//! `IndustrialRobotSCARA`. The joint coordinates follow `IndustrialKinematicsSCARA`.
//! No motor constraints or equations of motion are solved.
use crate::math::{Frame, Quat, Vec3};
use core::f64::consts::FRAC_1_SQRT_2;

/// SCARA geometry and body masses, including the fixed base.
#[derive(Clone, Debug, PartialEq)]
pub struct ScaraModel {
    lengths: [f64; 5],
    masses: [f64; 5],
    ground: Frame,
    effector_offset: Vec3,
}

/// Poses and gravitational loads in the world frame.
#[derive(Clone, Debug, PartialEq)]
pub struct ScaraState {
    /// Center-of-mass frames of the base, biceps, forearm, screw and end effector.
    pub bodies: [Frame; 5],
    /// Ground, shoulder, elbow, wrist and tool markers, in physical model order.
    pub markers: [Frame; 5],
    /// Combined center of mass including the fixed base.
    pub center_of_mass: Vec3,
    /// Gravitational potential energy relative to the world origin.
    pub potential: f64,
    /// Efforts opposing gravity, in joint order (three torques and one force).
    pub compensation: [f64; 4],
}

impl ScaraState {
    /// World pose of the tool center point.
    pub fn tool(&self) -> Frame {
        self.markers[4]
    }
}

impl ScaraModel {
    /// Dimensions `[H, L1, L2, D, L3]` and base placement before Chrono's
    /// Z-to-Y rotation. The two arm lengths must be positive. Every body
    /// starts with the default mass of a Chrono rigid body (1 kg).
    pub fn new(lengths: [f64; 5], base: Frame) -> Option<Self> {
        if !lengths.iter().all(|&l| l.is_finite() && l >= 0.)
            || lengths[1] == 0.
            || lengths[2] == 0.
            || !base.position.is_finite()
            || !base.rotation.norm().is_normal()
        {
            return None;
        }
        let z_to_y = Quat::new(FRAC_1_SQRT_2, -FRAC_1_SQRT_2, 0., 0.);
        let ground = Frame::new(Vec3::ZERO, z_to_y) * Frame::new(base.position, base.rotation);
        let mut model = Self {
            lengths,
            masses: [1.; 5],
            ground,
            effector_offset: Vec3::ZERO,
        };
        let frames = model.kinematic_frames();
        if !frames.iter().all(|f| f.position.is_finite()) {
            return None;
        }
        let wrist = frames[2].position;
        let tool = frames[4].position;
        // IndustrialRobotSCARA constructs this center in world coordinates,
        // with the tool's Y and zero Z even on translated or tilted bases.
        let center = Vec3::new(0.5 * (wrist.x + tool.x), tool.y, 0.);
        model.effector_offset = center - wrist;
        model.effector_offset.is_finite().then_some(model)
    }

    /// Replace the five positive body masses in `ScaraState::bodies` order.
    pub fn with_masses(mut self, masses: [f64; 5]) -> Option<Self> {
        self.masses = masses;
        (masses.iter().all(|&m| m > 0.) && self.mass().is_finite()).then_some(self)
    }

    /// Total mass including the fixed base.
    pub fn mass(&self) -> f64 {
        self.masses.iter().sum()
    }

    /// Absolute shoulder, elbow, wrist, screw and tool frames at zero
    /// displacement, ready for the analytical SCARA kinematics constructor.
    pub fn kinematic_frames(&self) -> [Frame; 5] {
        let [h, l1, l2, d, l3] = self.lengths;
        [
            (0., h),
            (l1, h),
            (l1 + l2, h),
            (l1 + l2, h - d),
            (l1 + l2 + l3, h - d),
        ]
        .map(|(x, z)| Frame {
            position: self.ground.transform_point(Vec3::new(x, 0., z)),
            rotation: self.ground.rotation,
        })
    }

    /// Evaluate three joint angles in radians and screw travel along local
    /// +Z, with a uniform gravity vector expressed in the world frame.
    pub fn sample(&self, q: [f64; 4], gravity: Vec3) -> Option<ScaraState> {
        if !q.into_iter().all(f64::is_finite) || !gravity.is_finite() {
            return None;
        }
        let [h, l1, l2, d, l3] = self.lengths;
        let joint =
            |angle, travel| Frame::new(Vec3::Z * travel, Quat::from_axis_angle(Vec3::Z, angle));
        let along = |x| Frame::new(Vec3::X * x, Quat::IDENTITY);
        let shoulder = self.ground * joint(0., h);
        let elbow = shoulder * joint(q[0], 0.) * along(l1);
        let wrist = elbow * joint(q[1], 0.) * along(l2);
        let screw = wrist * joint(q[2], q[3]);
        let tool = screw * Frame::new(Vec3::new(l3, 0., -d), Quat::IDENTITY);
        let markers = [self.ground, shoulder, elbow, wrist, tool];

        // All five body frames start parallel to the world axes.
        let rest_inverse = self.ground.rotation.conjugate();
        let segment = |a: Frame, b: Frame| {
            Frame::new(0.5 * (a.position + b.position), b.rotation * rest_inverse)
        };
        let end_rotation = screw.rotation * rest_inverse;
        let bodies = [
            segment(self.ground, shoulder),
            segment(shoulder, elbow),
            segment(elbow, wrist),
            Frame::new(screw.position, end_rotation),
            Frame::new(
                screw.position + end_rotation.rotate(self.effector_offset),
                end_rotation,
            ),
        ];
        let axis = shoulder.rotation.rotate(Vec3::Z);
        let mut moment = Vec3::ZERO;
        let mut compensation = [0.; 4];
        for (i, (body, mass)) in bodies.iter().zip(self.masses).enumerate() {
            moment += body.position * mass;
            // Each revolute joint supports the weight of every body downstream.
            let weight = gravity * mass;
            for j in 0..i.min(3) {
                let arm = body.position - markers[j + 1].position;
                compensation[j] -= arm.cross(weight).dot(axis);
            }
            if i >= 3 {
                compensation[3] -= weight.dot(axis);
            }
        }
        let center_of_mass = moment / self.mass();
        let potential = -moment.dot(gravity);
        (center_of_mass.is_finite()
            && potential.is_finite()
            && tool.position.is_finite()
            && compensation.into_iter().all(f64::is_finite))
        .then_some(ScaraState {
            bodies,
            markers,
            center_of_mass,
            potential,
            compensation,
        })
    }
}
