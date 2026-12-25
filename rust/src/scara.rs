// Copyright (c) 2024 projectchrono.org. BSD license, see LICENSE.
//! Chrono IndustrialKinematicsSCARA analytical RRRP robot model.

use crate::{
    industrial_kinematics::IndustrialKinematics,
    math::{Frame, Quat, Vec3},
};

/// Five zero-configuration frames for three revolute joints, the prismatic
/// joint and the tool center point. All actuation is along local Z.
#[derive(Clone, Debug, PartialEq)]
pub struct Scara {
    relative: [Frame; 5],
    lengths: [f64; 5],
    tool_rotation: Quat,
    tool_offset: Vec3,
    // Travel reference along the shoulder axis, right and as compiled.
    reference_z: [f64; 2],
    right_elbow: bool,
    joints: usize,
    verbose: bool,
    compiled_quirks: bool,
}

/// `IndustrialKinematicsSCARA()`: no joints, five identity frames, zero lengths
/// and the right elbow. `setup_coords` and `setup_geometry` fill it.
impl Default for Scara {
    fn default() -> Self {
        Self {
            relative: [Frame::IDENTITY; 5],
            lengths: [0.; 5],
            tool_rotation: Quat::IDENTITY,
            tool_offset: Vec3::ZERO,
            reference_z: [0.; 2],
            right_elbow: true,
            joints: 0,
            verbose: false,
            compiled_quirks: false,
        }
    }
}

impl IndustrialKinematics for Scara {
    fn num_joints(&self) -> usize {
        self.joints
    }

    fn verbose(&self) -> bool {
        self.verbose
    }

    fn set_verbose(&mut self, verbose: bool) {
        self.verbose = verbose;
    }
}

fn checked(f: Frame) -> Option<Frame> {
    (f.position.is_finite() && f.rotation.norm().is_normal())
        .then(|| Frame::new(f.position, f.rotation))
}

impl Scara {
    /// Absolute shoulder, elbow, wrist, screw and tool frames. Lengths are
    /// `[H, L1, L2, D, L3]`, with positive L1 and L2 and other lengths
    /// nonnegative. The caller supplies mutually consistent frames and lengths.
    pub fn new(frames: [Frame; 5], lengths: [f64; 5]) -> Option<Self> {
        let mut robot = Self::default();
        (robot.setup_geometry(lengths, true) && robot.setup_coords(frames)).then_some(robot)
    }

    /// `SetupGeomData`: the lengths `[H, L1, L2, D, L3]` and the elbow that
    /// `inverse_selected` uses. False, with nothing changed, for lengths that `new` rejects.
    pub fn setup_geometry(&mut self, lengths: [f64; 5], right_elbow: bool) -> bool {
        if !lengths.iter().all(|&l| l.is_finite() && l >= 0.)
            || lengths[1] == 0.
            || lengths[2] == 0.
        {
            return false;
        }
        self.lengths = lengths;
        self.right_elbow = right_elbow;
        true
    }

    /// `SetupCoords`: the five absolute zero-configuration frames. False, with
    /// nothing changed, for a frame that is not finite.
    ///
    /// The robot then has four joints, and the inverse measures the tool turn
    /// and travel from the new tool frame. The C++ sets the joint count and the
    /// tool reference in its constructor only
    /// (`IndustrialKinematicsSCARA.cpp:25-33`, `:56-61`), so a later
    /// `SetupCoords` leaves the inverse on the old tool frame;
    /// `set_compiled_quirks(true)` gives that.
    pub fn setup_coords(&mut self, frames: [Frame; 5]) -> bool {
        let Some((relative, rotation, offset)) = Self::chain(frames) else {
            return false;
        };
        let (rotation, offset, joints) = if self.compiled_quirks {
            (self.tool_rotation, self.tool_offset, self.joints)
        } else {
            (rotation, offset, 4)
        };
        let base = relative[0];
        let reference_z = base.rotation.conjugate().rotate(offset).z;
        let compiled_z = base.inverse_transform_point(offset).z;
        if !(reference_z.is_finite() && compiled_z.is_finite()) {
            return false;
        }
        self.relative = relative;
        self.tool_rotation = rotation;
        self.tool_offset = offset;
        self.reference_z = [reference_z, compiled_z];
        self.joints = joints;
        true
    }

    /// With `true`, `setup_coords` keeps the joint count and the tool reference, and `inverse`
    /// measures the turn and the travel, as compiled.
    pub fn set_compiled_quirks(&mut self, compiled: bool) {
        self.compiled_quirks = compiled;
    }

    /// The lengths `[H, L1, L2, D, L3]` in m.
    pub fn lengths(&self) -> [f64; 5] {
        self.lengths
    }

    /// True when `inverse_selected` gives the right-elbow solution.
    pub fn right_elbow(&self) -> bool {
        self.right_elbow
    }

    fn chain(mut frames: [Frame; 5]) -> Option<([Frame; 5], Quat, Vec3)> {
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
        let offset = frames[4].position - frames[0].position;
        Some((relative, frames[4].rotation, offset))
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

    /// `GetIK` with the elbow of `setup_geometry`, see `inverse`.
    pub fn inverse_selected(&self, target: Frame) -> Option<[f64; 4]> {
        self.inverse(target, self.right_elbow)
    }

    /// Chrono's analytical inverse. The right elbow gives a nonnegative
    /// second angle. Unreachable wrist radii are clamped; check the forward pose
    /// when exact reach is required. The tool turn is the signed turn about the
    /// axis of the shoulder. The C++ takes the length of the rotation vector and so
    /// loses the sign of a negative turn, and it subtracts the position of a
    /// displaced shoulder from the reference of the travel
    /// (`IndustrialKinematicsSCARA.cpp:81`, `:98`); `set_compiled_quirks(true)` gives that.
    pub fn inverse(&self, target: Frame, right_elbow: bool) -> Option<[f64; 4]> {
        // The C++ writes past the end of an empty vector for an object without joints.
        if self.joints == 0 {
            return None;
        }
        let target = checked(target)?;
        let t = self.relative[0].inverse_transform_point(target.position);
        let delta = self.tool_rotation.conjugate() * target.rotation;
        let s2 = delta.vector().norm_squared();
        let phi = if !self.compiled_quirks {
            // The axis of the shoulder in the axes of the initial tool.
            let axis = self.relative[0].rotation.rotate(Vec3::Z);
            let axis = self.tool_rotation.conjugate().rotate(axis);
            2. * delta.vector().dot(axis).atan2(delta.w)
        } else if s2 > 1e-30 {
            // ChQuaternion::GetRotVec uses a linear expansion at either pole.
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
        let [reference_z, compiled_z] = self.reference_z;
        let q = [
            shoulder,
            elbow,
            phi - shoulder - elbow,
            t.z - if self.compiled_quirks {
                compiled_z
            } else {
                reference_z
            },
        ];
        q.into_iter().all(f64::is_finite).then_some(q)
    }
}
