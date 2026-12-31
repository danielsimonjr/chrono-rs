//! ChLinkUniversal on the frame quaternion as ChMatrix33::GetQuaternion gives it, without a normalization: the joint of
//! ChMultiLink.cpp:254-262 and 273-281, which makes the frame from direction axes that are rounded and not at a right
//! angle. The rotation matrices of such quaternions scale and tilt the axes of the dot constraint. [Joint::universal] has
//! the documented unit axes at a right angle.

use super::{components, pair, AnchorReaction, Joint, Rotation};
use crate::{
    math::{Frame, Quat, Vec3},
    mbd_matrix::{Matrix, Matrix33},
    physics::Body,
    solver::Constraint,
};

/// Largest distance from 1 of the norm of a marker quaternion.
const NORM_SLACK: f64 = 0.05;

/// Whether a marker is finite and near a unit quaternion.
pub(super) fn valid(marker: Quat) -> bool {
    (marker.norm() - 1.).abs() <= NORM_SLACK
}

// ChFrame::GetRotMat().GetAxisX() or GetAxisY() of a quaternion of any norm.
fn column(q: Quat, axis: usize) -> Option<Vec3> {
    let m = Matrix33::from_raw_quaternion(q)?.0;
    Some(Vec3::new(m[0][axis], m[1][axis], m[2][axis]))
}

// The X axis of marker A and the Y axis of marker B in world axes, from the products of the quaternions, as
// `m_frame1 >> *m_body1` gives them.
fn world_axes([marker_a, marker_b]: [Quat; 2], [qa, qb]: [Quat; 2]) -> Option<[Vec3; 2]> {
    Some([column(qa * marker_a, 0)?, column(qb * marker_b, 1)?])
}

/// The value of the dot constraint.
pub(super) fn error(markers: [Quat; 2], orientations: [Quat; 2]) -> Option<f64> {
    let [x, y] = world_axes(markers, orientations)?;
    Some(x.dot(y))
}

/// The dot row of ChLinkUniversal::Update: the lever of each body is the cross product of its own axis in body axes with
/// the world axis of the other.
pub(super) fn append(
    markers: [Quat; 2],
    [a, b]: [usize; 2],
    [qa, qb]: [Quat; 2],
    dt: f64,
    constraints: &mut Vec<Constraint>,
) -> Result<(), ()> {
    if !markers.into_iter().all(valid) {
        return Err(());
    }
    let [x, y] = world_axes(markers, [qa, qb]).ok_or(())?;
    let own_x = column(markers[0], 0).ok_or(())?;
    let own_y = column(markers[1], 1).ok_or(())?;
    let lever_a = own_x.cross(qa.conjugate().rotate(y));
    let lever_b = own_y.cross(qb.conjugate().rotate(x));
    if lever_a.norm() < 1e-12 || lever_b.norm() < 1e-12 {
        return Err(());
    }
    let mut jac = components(6 * a + 3, lever_a).to_vec();
    jac.extend(components(6 * b + 3, lever_b));
    constraints.push(Constraint::bilateral(jac, x.dot(y) / dt));
    Ok(())
}

/// The couple on A of ChLinkUniversal::IntStateScatterReactions for the multiplier `load` of the dot row, in world axes.
pub(super) fn couple(markers: [Quat; 2], [qa, qb]: [Quat; 2], load: f64) -> Option<Vec3> {
    let x = qa.rotate(column(markers[0], 0)?);
    let y = qb.rotate(column(markers[1], 1)?);
    Some(x.cross(y) * load)
}

impl Joint {
    /// Convert a solver row to the corresponding GetConstraintViolation or
    /// StateGatherReactions sign. ChLinkUniversal uses point B minus point A.
    pub(crate) fn output_row_sign(&self, row: usize) -> f64 {
        if row < 3
            && matches!(
                self,
                Joint::Anchored {
                    rotation: Rotation::Universal { .. } | Rotation::UniversalMarkers { .. },
                    ..
                }
            )
        {
            -1.
        } else {
            1.
        }
    }

    pub(crate) fn universal_marker_loads(
        &self,
        bodies: &[Body],
        force: Vec3,
        dot: f64,
    ) -> Result<[AnchorReaction; 2], ()> {
        let Joint::Anchored {
            a,
            b,
            local_a,
            local_b,
            rotation,
        } = *self
        else {
            return Err(());
        };
        let (first, second) = (&bodies[a], &bodies[b]);
        // ChLinkUniversal evaluates the dot couple at the updated axes.
        let couple = match rotation {
            Rotation::Universal { axis_a, axis_b } => {
                let x = first.direction_to_world(axis_a.normalized());
                let y = second.direction_to_world(axis_b.normalized());
                x.cross(y) * dot
            }
            Rotation::UniversalMarkers { marker_a, marker_b } => {
                let turns = [first.frame().rotation, second.frame().rotation];
                couple([marker_a, marker_b], turns, dot).ok_or(())?
            }
            _ => return Err(()),
        };
        // Shift the opposite of B's load to A when the anchors differ.
        let pa = first.frame().transform_point(local_a);
        let pb = second.frame().transform_point(local_b);
        Ok([
            AnchorReaction::new(pa, first.position, force, couple + (pb - pa).cross(force))?,
            AnchorReaction::new(pb, second.position, -force, -couple)?,
        ])
    }

    /// The compiled universal joint of ChMultiLink at a world point: ChLinkUniversal on the matrix of the columns
    /// `axis_a`, `axis_b` and their cross product, with the quaternion of ChMatrix33::GetQuaternion as it is. The axes
    /// are neither normalized nor made perpendicular. None when the quaternion is more than 0.05 from unit length.
    pub fn universal_compiled(
        a: usize,
        b: usize,
        point: Vec3,
        axis_a: Vec3,
        axis_b: Vec3,
        bodies: &[Body],
    ) -> Option<Self> {
        let (first, second) = pair(a, b, bodies)?;
        let normal = axis_a.cross(axis_b);
        let columns = Matrix([
            [axis_a.x, axis_b.x, normal.x],
            [axis_a.y, axis_b.y, normal.y],
            [axis_a.z, axis_b.z, normal.z],
        ]);
        let frame = columns.raw_quaternion().filter(|q| valid(*q))?;
        let rotation = Rotation::UniversalMarkers {
            marker_a: first.frame().rotation.conjugate() * frame,
            marker_b: second.frame().rotation.conjugate() * frame,
        };
        Self::anchored(a, b, point, bodies, rotation)
    }

    /// ChLinkUniversal initialized with a common world-space frame. Its X axis
    /// follows A, its Y axis follows B and both marker frames survive a restart.
    /// Use this form for marker-local reactions in system output.
    pub fn universal_frame(a: usize, b: usize, frame: Frame, bodies: &[Body]) -> Option<Self> {
        let (first, second) = pair(a, b, bodies)?;
        if !frame.rotation.norm().is_normal() {
            return None;
        }
        let q = frame.rotation.normalized();
        let rotation = Rotation::UniversalMarkers {
            marker_a: (first.frame().rotation.conjugate() * q).normalized(),
            marker_b: (second.frame().rotation.conjugate() * q).normalized(),
        };
        Self::anchored(a, b, frame.position, bodies, rotation)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::physics::System;

    fn world(joint: impl Fn(&[Body]) -> Joint) -> System {
        let mut s = System::new(Vec3::new(1., -2., -9.81));
        for (position, axis) in [(Vec3::ZERO, Vec3::Y), (Vec3::new(0.3, 0.2, -0.1), Vec3::X)] {
            let mut body = Body::new(2., position).unwrap();
            body.orientation = Quat::from_axis_angle(axis, 0.7);
            body.angular_velocity = Vec3::new(1., -2., 3.);
            s.add_body(body);
        }
        s.joints.push(joint(s.bodies()));
        s
    }

    const POINT: Vec3 = Vec3::new(0.1, 0.4, 0.2);
    // 0.99971 long, as the trailing link axis of Generic_MultiLink.
    const SHORT: Vec3 = Vec3::new(-0.272, 0.962, 0.);

    /// On unit axes at a right angle both joints are the same.
    #[test]
    fn exact_axes_give_the_documented_joint() {
        let (x, y) = (Vec3::new(0.6, 0.8, 0.), Vec3::new(-0.8, 0.6, 0.));
        let mut documented = world(|b| Joint::universal(0, 1, POINT, x, y, b).unwrap());
        let mut compiled = world(|b| Joint::universal_compiled(0, 1, POINT, x, y, b).unwrap());
        for _ in 0..50 {
            documented.step(1e-3).unwrap();
            compiled.step(1e-3).unwrap();
        }
        for (a, b) in documented.bodies().iter().zip(compiled.bodies()) {
            assert!((a.position - b.position).norm() < 1e-12);
            assert!((a.angular_velocity - b.angular_velocity).norm() < 1e-10);
        }
        let [a, b] = [&documented, &compiled].map(|s| s.universal_reactions(0).unwrap());
        assert!(a[0].force.norm() > 1. && a[1].torque.norm() > 1e-3);
        for (a, b) in a.iter().zip(&b) {
            assert!((a.force - b.force).norm() < 1e-9);
            assert!((a.torque - b.torque).norm() < 1e-9);
        }
        let turned = |s: &System| s.joints[0].violation(s.bodies()).unwrap().rotation;
        assert!((turned(&documented) - turned(&compiled)).abs() < 1e-12);
    }

    /// A short axis makes a short quaternion q: the dot row starts at an error of the order of 1 - q.q, where the
    /// documented joint starts at zero.
    #[test]
    fn a_short_axis_opens_the_compiled_joint() {
        let compiled =
            world(|b| Joint::universal_compiled(0, 1, POINT, SHORT, Vec3::Z, b).unwrap());
        let Joint::Anchored {
            rotation: Rotation::UniversalMarkers { marker_a, marker_b },
            ..
        } = compiled.joints[0]
        else {
            panic!("another joint");
        };
        let short = 1. - marker_a.norm();
        assert!((1e-5..1e-3).contains(&short) && (marker_b.norm() + short - 1.).abs() < 1e-15);
        let turned = |s: &System| s.joints[0].violation(s.bodies()).unwrap().rotation;
        assert!((1e-6..1e-3).contains(&turned(&compiled)));
        let documented = world(|b| Joint::universal(0, 1, POINT, SHORT, Vec3::Z, b).unwrap());
        assert!(turned(&documented) < 1e-15);
    }

    #[test]
    fn checkpoints_keep_the_markers_and_bad_axes_are_refused() {
        let mut s = world(|b| Joint::universal_compiled(0, 1, POINT, SHORT, Vec3::Z, b).unwrap());
        let mut copy = System::from_checkpoint(&s.checkpoint().unwrap()).unwrap();
        assert_eq!(copy.joints, s.joints);
        s.step(1e-3).unwrap();
        copy.step(1e-3).unwrap();
        assert_eq!(copy.checkpoint(), s.checkpoint());
        for (x, y) in [
            (Vec3::ZERO, Vec3::Y),
            (Vec3::X * 1.5, Vec3::Y),
            (Vec3::X * f64::NAN, Vec3::Y),
            (Vec3::X * f64::INFINITY, Vec3::Y),
        ] {
            assert!(Joint::universal_compiled(0, 1, POINT, x, y, s.bodies()).is_none());
        }
        assert!(Joint::universal_compiled(0, 0, POINT, Vec3::X, Vec3::Y, s.bodies()).is_none());
        // A marker far from unit length is no joint.
        let Joint::Anchored {
            rotation: Rotation::UniversalMarkers { marker_a, .. },
            ..
        } = &mut s.joints[0]
        else {
            panic!("another joint");
        };
        *marker_a = Quat::new(2., 0., 0., 0.);
        assert!(s.step(1e-3).is_err());
    }
}
