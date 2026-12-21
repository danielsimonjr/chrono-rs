// Copyright (c) 2024 projectchrono.org. BSD license, see LICENSE.
//! Chrono IndustrialKinematicsSCARA analytical RRRP robot model.

use crate::math::{Frame, Quat, Vec3};

/// Five zero-configuration frames for three revolute joints, the prismatic
/// joint and the tool center point. All actuation is along local Z.
#[derive(Clone, Debug, PartialEq)]
pub struct Scara {
    relative: [Frame; 5],
    lengths: [f64; 5],
    tool_rotation: Quat,
    reference_z: f64,
}

fn checked(f: Frame) -> Option<Frame> {
    (f.position.is_finite() && f.rotation.norm().is_normal())
        .then(|| Frame::new(f.position, f.rotation))
}

impl Scara {
    /// Absolute shoulder, elbow, wrist, screw and tool frames. Lengths are
    /// `[H, L1, L2, D, L3]`, with positive L1 and L2 and other lengths
    /// nonnegative. The caller supplies mutually consistent frames and lengths.
    pub fn new(mut frames: [Frame; 5], lengths: [f64; 5]) -> Option<Self> {
        if !lengths.iter().all(|&l| l.is_finite() && l >= 0.)
            || lengths[1] == 0.
            || lengths[2] == 0.
        {
            return None;
        }
        for f in &mut frames {
            *f = checked(*f)?;
        }
        let mut relative = frames;
        for i in 1..5 {
            let parent = frames[i - 1];
            relative[i] = checked(Frame {
                position: parent.inverse_transform_point(frames[i].position),
                rotation: parent.rotation.conjugate() * frames[i].rotation,
            })?;
        }
        // GetIK transforms the initial world TCP offset as a point, including
        // the inverse base translation, even when the shoulder is displaced.
        let offset = frames[4].position - frames[0].position;
        let reference_z = frames[0].inverse_transform_point(offset).z;
        reference_z.is_finite().then_some(Self {
            relative,
            lengths,
            tool_rotation: frames[4].rotation,
            reference_z,
        })
    }

    /// Tool center point pose for three angles in radians and axial travel.
    pub fn forward(&self, q: [f64; 4]) -> Option<Frame> {
        if !q.into_iter().all(f64::is_finite) {
            return None;
        }
        let [base, elbow, wrist, screw, tool] = self.relative;
        let joint =
            |angle, travel| Frame::new(Vec3::Z * travel, Quat::from_axis_angle(Vec3::Z, angle));
        checked(
            base * (joint(q[0], 0.) * elbow)
                * (joint(q[1], 0.) * wrist)
                * screw
                * joint(q[2], q[3])
                * tool,
        )
    }

    /// Chrono's analytical inverse. The right elbow gives a nonnegative
    /// second angle. Unreachable wrist radii are clamped, and tool rotation
    /// is measured as the magnitude of a rotation vector, not signed yaw.
    /// For translated shoulders the original axial offset convention also
    /// affects travel. Check the forward pose when exact reach is required.
    pub fn inverse(&self, target: Frame, right_elbow: bool) -> Option<[f64; 4]> {
        let target = checked(target)?;
        let t = self.relative[0].inverse_transform_point(target.position);
        let delta = self.tool_rotation.conjugate() * target.rotation;
        let s2 = delta.vector().norm_squared();
        // ChQuaternion::GetRotVec uses a linear expansion at either pole.
        let phi = if s2 > 1e-30 {
            2. * s2.sqrt().atan2(delta.w)
        } else {
            2. * s2.sqrt()
        };
        let [_, a, b, _, c] = self.lengths;
        let x = t.x - c * phi.cos();
        let y = t.y - c * phi.sin();
        let cosine = (x * x + y * y - a * a - b * b) / (2. * a * b);
        if !cosine.is_finite() {
            return None;
        }
        let elbow = cosine.clamp(-1., 1.).acos();
        let elbow = if right_elbow { elbow } else { -elbow };
        let shoulder = y.atan2(x) - (b * elbow.sin()).atan2(a + b * elbow.cos());
        let q = [
            shoulder,
            elbow,
            phi - shoulder - elbow,
            t.z - self.reference_z,
        ];
        q.into_iter().all(f64::is_finite).then_some(q)
    }
}
