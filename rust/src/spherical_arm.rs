// Copyright (c) 2024 projectchrono.org. BSD license, see LICENSE.
//! Analytical six-axis arm from Chrono's IndustrialKinematics6dofSpherical.

use crate::{
    industrial_kinematics::IndustrialKinematics,
    math::{Frame, Quat, Vec3},
};
use std::f64::consts::FRAC_PI_2;

/// Six revolute joints acting about local Z, followed by the tool center point.
#[derive(Clone, Debug, PartialEq)]
pub struct SphericalArm {
    absolute: [Frame; 7],
    relative: [Frame; 7],
    vertical_angles: [f64; 2],
    lengths: [f64; 4],
    joints: usize,
    verbose: bool,
    compiled_quirks: bool,
}

/// `IndustrialKinematics6dofSpherical()`: no joints, seven identity frames, and
/// zero angles and lengths. `setup_coords` and `setup_geometry` fill it.
impl Default for SphericalArm {
    fn default() -> Self {
        Self {
            absolute: [Frame::IDENTITY; 7],
            relative: [Frame::IDENTITY; 7],
            vertical_angles: [0.; 2],
            lengths: [0.; 4],
            joints: 0,
            verbose: false,
            compiled_quirks: false,
        }
    }
}

impl IndustrialKinematics for SphericalArm {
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

fn checked(frame: Frame) -> Option<Frame> {
    (frame.position.is_finite() && frame.rotation.norm().is_normal())
        .then(|| Frame::new(frame.position, frame.rotation))
}

impl SphericalArm {
    /// Supply absolute zero-configuration frames, the shoulder and elbow
    /// adjustments from vertical in radians, and lengths `[H, L1, L2, L3]`.
    /// L1 and L2 must be positive. H and the tool length L3 may be zero.
    pub fn new(frames: [Frame; 7], vertical_angles: [f64; 2], lengths: [f64; 4]) -> Option<Self> {
        let mut arm = Self::default();
        (arm.setup_geometry(vertical_angles, lengths) && arm.setup_coords(frames)).then_some(arm)
    }

    /// `SetupGeomData`: the vertical angles in radians and the lengths
    /// `[H, L1, L2, L3]`. False, with nothing changed, for the values that `new` rejects.
    pub fn setup_geometry(&mut self, vertical_angles: [f64; 2], lengths: [f64; 4]) -> bool {
        if !vertical_angles.into_iter().all(f64::is_finite)
            || !lengths.into_iter().all(|v| v.is_finite() && v >= 0.)
            || lengths[1] == 0.
            || lengths[2] == 0.
        {
            return false;
        }
        self.vertical_angles = vertical_angles;
        self.lengths = lengths;
        true
    }

    /// `SetupCoords`: the seven absolute zero-configuration frames. False, with
    /// nothing changed, for a frame that is not finite.
    ///
    /// The arm then has six joints. The C++ keeps the joint count of a
    /// default-constructed object at 0 (`IndustrialKinematics6dofSpherical.cpp:53-58`),
    /// so its `GetFK(u)` returns the base frame; `set_compiled_quirks(true)` gives that.
    pub fn setup_coords(&mut self, frames: [Frame; 7]) -> bool {
        let Some((absolute, relative)) = Self::chain(frames) else {
            return false;
        };
        self.absolute = absolute;
        self.relative = relative;
        if !self.compiled_quirks {
            self.joints = 6;
        }
        true
    }

    /// With `true`, `setup_coords` keeps the joint count, as compiled.
    pub fn set_compiled_quirks(&mut self, compiled: bool) {
        self.compiled_quirks = compiled;
    }

    /// The vertical angles in radians.
    pub fn vertical_angles(&self) -> [f64; 2] {
        self.vertical_angles
    }

    fn chain(mut frames: [Frame; 7]) -> Option<([Frame; 7], [Frame; 7])> {
        for frame in &mut frames {
            *frame = checked(*frame)?;
        }
        let mut relative = frames;
        for i in 1..7 {
            let parent = frames[i - 1];
            relative[i] = checked(Frame {
                position: parent.inverse_transform_point(frames[i].position),
                rotation: parent.rotation.conjugate() * frames[i].rotation,
            })?;
        }
        Some((frames, relative))
    }

    /// Infer lengths from successive origins of frames 0, 1, 2, 4 and 6.
    pub fn infer(frames: [Frame; 7], vertical_angles: [f64; 2]) -> Option<Self> {
        let lengths = [(0, 1), (1, 2), (2, 4), (4, 6)]
            .map(|(i, j)| (frames[j].position - frames[i].position).norm());
        Self::new(frames, vertical_angles, lengths)
    }

    /// Joint and tool frames at zero motor angles, in world coordinates.
    pub fn absolute_frames(&self) -> &[Frame; 7] {
        &self.absolute
    }

    /// Each frame expressed relative to its predecessor, with frame 0 in world coordinates.
    pub fn relative_frames(&self) -> &[Frame; 7] {
        &self.relative
    }

    pub fn lengths(&self) -> [f64; 4] {
        self.lengths
    }

    /// Pose after applying the first `index` angles in radians. Index 0
    /// returns the base, 6 returns the tool, and larger indices are invalid.
    pub fn link(&self, q: [f64; 6], index: usize) -> Option<Frame> {
        if index > 6 || !q.into_iter().all(f64::is_finite) {
            return None;
        }
        checked(self.poses(q).nth(index)?)
    }

    fn poses(&self, q: [f64; 6]) -> impl Iterator<Item = Frame> + '_ {
        let base = self.relative[0];
        let links = q
            .into_iter()
            .zip(&self.relative[1..])
            .scan(base, |frame, (angle, &offset)| {
                let joint = Frame::new(Vec3::ZERO, Quat::from_axis_angle(Vec3::Z, angle));
                *frame = *frame * (joint * offset);
                Some(*frame)
            });
        std::iter::once(base).chain(links)
    }

    /// Traverse the chain once to obtain every joint and the tool in world coordinates.
    pub fn frames(&self, q: [f64; 6]) -> Option<[Frame; 7]> {
        if !q.into_iter().all(f64::is_finite) {
            return None;
        }
        let mut frames = self.absolute;
        for (out, frame) in frames.iter_mut().zip(self.poses(q)) {
            *out = checked(frame)?;
        }
        Some(frames)
    }

    /// World tool pose at the specified six angles in radians; the base frame for an arm without joints.
    pub fn forward(&self, q: [f64; 6]) -> Option<Frame> {
        self.link(q, self.joints)
    }

    /// Chrono's principal elbow solution in radians. Assumes the wrist
    /// geometry and initial axes of IndustrialRobot6dof. For arbitrary frames
    /// only the forward map is general. Chrono clamps out-of-reach wrist
    /// positions and sets the last angle to zero near wrist lock. Check the
    /// forward pose before relying on the result, particularly at negative
    /// wrist lock where the original convention may change the orientation.
    pub fn inverse(&self, target: Frame) -> Option<[f64; 6]> {
        // The C++ writes past the end of an empty vector for an object without joints.
        if self.joints == 0 {
            return None;
        }
        let target = checked(target)?;
        let base = self.relative[0];
        let q06 = base.rotation.conjugate() * target.rotation;
        let [h, l1, l2, l3] = self.lengths;
        let wrist = base.inverse_transform_point(target.position) - q06.rotate(Vec3::Z) * l3;
        let dz = wrist.z - h;
        let cosine =
            (wrist.x * wrist.x + wrist.y * wrist.y + dz * dz - l1 * l1 - l2 * l2) / (2. * l1 * l2);
        if !cosine.is_finite() {
            return None;
        }

        let a = wrist.y.atan2(wrist.x);
        let elbow = cosine.clamp(-1., 1.).acos();
        let radial = wrist.x * a.cos() + wrist.y * a.sin();
        let b = -radial.atan2(dz)
            + (l2 * elbow.sin()).atan2(l1 + l2 * elbow.cos())
            + self.vertical_angles[0];
        let c = -elbow + self.vertical_angles[1];
        let q03 = base.rotation.conjugate() * self.link([a, b, c, 0., 0., 0.], 3)?.rotation;
        let [d, e, f] = wrist_angles(q03.conjugate() * q06, self.compiled_quirks);
        let result = [a, b, c, d, e, f];
        result.into_iter().all(f64::is_finite).then_some(result)
    }
}

// Extract the final three angles directly from the R36 matrix entries. At the lock with the fifth angle at -pi/2,
// R36 = [[cos, sin, 0], [sin, -cos, 0], [0, 0, -1]] of the fourth angle; the C++ takes -R36_01 for its sine
// (IndustrialKinematics6dofSpherical.cpp:146), which turns the tool by twice that angle.
fn wrist_angles(Quat { w, x, y, z }: Quat, compiled: bool) -> [f64; 3] {
    let clamp = |v: f64| v.clamp(-1., 1.);
    let r22 = clamp(w * w - x * x - y * y + z * z);
    if (r22.abs() - 1.).abs() > 1e-6 {
        let r12 = clamp(2. * (-x * w + y * z));
        let r20 = clamp(2. * (x * z - y * w));
        let r21 = clamp(2. * (x * w + y * z));
        let r02 = clamp(2. * (x * z + y * w));
        let e = r22.asin();
        let scale = -e.cos();
        [
            (r12 / scale).atan2(r02 / scale),
            e,
            (-r21 / scale).atan2(r20 / scale),
        ]
    } else {
        let r00 = clamp(w * w + x * x - y * y - z * z);
        let r01 = clamp(2. * (x * y - z * w));
        if (r22 + 1.).abs() < 1e-5 {
            let sine = if compiled { -r01 } else { r01 };
            [sine.atan2(r00), -FRAC_PI_2, 0.]
        } else {
            [r01.atan2(-r00), FRAC_PI_2, 0.]
        }
    }
}
