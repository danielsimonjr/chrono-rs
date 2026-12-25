//! Position rows of `ChLinkMateGeneric` between two rigid bodies, shared by
//! the torque-driven arm and the assembly iteration of the industrial robots.

use crate::math::{Frame, Vec3};

/// One scalar row: the derivative of `residual` with respect to the motion of
/// the two bodies.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct MateRow {
    /// Row of body 1: world translation, then rotation in the axes of body 1.
    pub first: [Vec3; 2],
    /// Row of body 2, in the same order and in the axes of body 2.
    pub second: [Vec3; 2],
    /// Position error in m, or the vector part of the relative quaternion.
    pub residual: f64,
}

/// Rows x, y, z, rx, ry, rz of `mask` that hold frame `local1` of body 1 at
/// frame `local2` of body 2, in the axes of the frame on body 2. `pose1` and
/// `pose2` are the center of mass frames of the bodies.
pub(crate) fn mate_rows(
    [pose1, pose2]: [Frame; 2],
    [local1, local2]: [Frame; 2],
    mask: [bool; 6],
) -> impl Iterator<Item = MateRow> {
    let (frame1, frame2) = (pose1 * local1, pose2 * local2);
    let gap = frame1.position - frame2.position;
    let q = frame2.rotation.conjugate() * frame1.rotation;
    let (to1, to2) = (pose1.rotation.conjugate(), pose2.rotation.conjugate());
    // ChLinkMateGeneric differentiates the gap in the moving frame of body 2,
    // so the lever on body 2 includes the current gap.
    let arm = local2.position + to2.rotate(gap);
    let axes = [Vec3::X, Vec3::Y, Vec3::Z];
    (0..6).filter(move |&i| mask[i]).map(move |i| {
        let axis = axes[i % 3];
        if i < 3 {
            let n = frame2.rotation.rotate(axis);
            MateRow {
                first: [n, local1.position.cross(to1.rotate(n))],
                second: [-n, arm.cross(to2.rotate(-n))],
                residual: gap.dot(n),
            }
        } else {
            let moment = frame2
                .rotation
                .rotate((axis * q.w + q.vector().cross(axis)) * 0.5);
            MateRow {
                first: [Vec3::ZERO, to1.rotate(moment)],
                second: [Vec3::ZERO, to2.rotate(-moment)],
                residual: q.vector().dot(axis),
            }
        }
    })
}
