//! ChLink::GetConstraintViolation of a joint as frame-independent magnitudes.
use super::{pair, universal_markers, Body, Joint, Quat, Rotation, Vec3};

/// The violation of the position and rotation rows of a joint. The C++ classes return the components in the axes of
/// their second marker; these are the norms, which do not depend on the marker axes.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct JointViolation {
    /// Norm of the constrained position components in m, or the length error of a rod.
    pub position: f64,
    /// Rotation rows: sin(theta / 2) of the angle between the hinge axes of a revolute or cylindrical joint, or of
    /// the relative rotation of a weld or prismatic joint; the cosine between the bearing axes of a universal joint;
    /// the reach of the arm of a revolute-spherical link along its hinge axis, in m. Zero for joints with free rotation.
    pub rotation: f64,
}

/// sin(theta / 2) of the angle between two unit axes: the norm of (e1, e2) of the relative marker quaternion.
fn tilt(a: Vec3, b: Vec3) -> f64 {
    0.5 * (a - b).norm()
}

/// The norm of the vector part of the quaternion that takes frame `a` to frame `b`.
fn turn(a: Quat, b: Quat) -> f64 {
    (a.conjugate() * b).normalized().vector().norm()
}

impl Joint {
    /// The violation at the poses of `bodies`. None for an unknown body and for the drives and moving links, whose
    /// target depends on time.
    pub fn violation(&self, bodies: &[Body]) -> Option<JointViolation> {
        if let Some(d) = self.distance_data() {
            let [a, b] = d.bodies;
            let (first, second) = pair(a, b, bodies)?;
            let span = first.point_to_world(d.local[0]) - second.point_to_world(d.local[1]);
            return finite(span.norm() - d.length, 0.);
        }
        let [a, b] = self.bodies();
        let (first, second) = pair(a, b, bodies)?;
        let (qa, qb) = (first.frame().rotation, second.frame().rotation);
        let gap = |local_a, local_b| second.point_to_world(local_b) - first.point_to_world(local_a);
        let off_axis = |d: Vec3, axis: Vec3| (d - axis * d.dot(axis)).norm();
        match self.without_stops() {
            Self::Anchored {
                local_a,
                local_b,
                rotation,
                ..
            } => {
                let turned = match rotation {
                    Rotation::Free | Rotation::LockSpherical { .. } => 0.,
                    Rotation::Hinge { axis_a, axis_b } => {
                        tilt(qa.rotate(axis_a), qb.rotate(axis_b))
                    }
                    Rotation::LockRevolute { marker_a, marker_b } => {
                        let z = |q: Quat, m: Quat| (q * m).rotate(Vec3::Z);
                        tilt(z(qa, marker_a), z(qb, marker_b))
                    }
                    Rotation::Universal { axis_a, axis_b } => {
                        qa.rotate(axis_a).dot(qb.rotate(axis_b)).abs()
                    }
                    Rotation::UniversalMarkers { marker_a, marker_b } => {
                        universal_markers::error([marker_a, marker_b], [qa, qb])?.abs()
                    }
                    Rotation::Locked(relative) => turn(qa * relative, qb),
                    Rotation::LockFixed { marker_a, marker_b } => {
                        turn(qa * marker_a, qb * marker_b)
                    }
                };
                finite(gap(local_a, local_b).norm(), turned)
            }
            Self::Prismatic {
                local_a,
                local_b,
                axis_a,
                relative,
                ..
            } => finite(
                off_axis(gap(local_a, local_b), qa.rotate(axis_a.normalized())),
                turn(qa * relative, qb),
            ),
            Self::Slide {
                local_a,
                local_b,
                axis_a,
                axis_b,
                plane,
                ..
            } => {
                let axis = qa.rotate(axis_a.normalized());
                let d = gap(local_a, local_b);
                let position = if plane {
                    d.dot(axis).abs()
                } else {
                    off_axis(d, axis)
                };
                finite(
                    position,
                    axis_b.map_or(0., |b| tilt(axis, qb.rotate(b.normalized()))),
                )
            }
            Self::RevolutePrismatic {
                local_a,
                local_b,
                slide_a,
                hinge_a,
                hinge_b,
                ..
            } => finite(
                off_axis(gap(local_a, local_b), qa.rotate(slide_a)),
                tilt(qa.rotate(hinge_a), qb.rotate(hinge_b)),
            ),
            Self::RevoluteSpherical {
                local_a,
                local_b,
                axis_a,
                length,
                ..
            } => {
                let d = gap(local_a, local_b);
                let axis = qa.rotate(axis_a.normalized());
                finite(d.norm() - length, d.dot(axis))
            }
            _ => None,
        }
    }
}

fn finite(position: f64, rotation: f64) -> Option<JointViolation> {
    (position.is_finite() && rotation.is_finite()).then_some(JointViolation {
        position: position.abs(),
        rotation: rotation.abs(),
    })
}
