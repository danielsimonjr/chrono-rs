//! Moving line and plane constraints corresponding to the point-line,
//! point-plane, cylindrical, planar and revolute-prismatic masks in ChLinkLock.cpp.

use super::{
    angular_rows, components, pair, perpendiculars, row, Body, Constraint, Joint, Rotation, Vec3,
};
use crate::{basis::Basis3, math::Quat};

impl Joint {
    /// The point-line guide uses local X. The other slide masks use Z.
    pub(crate) fn slide_marker(axis: Vec3, plane: bool, hinge: bool) -> Option<Quat> {
        let basis = if !plane && !hinge {
            Basis3::from_axis_x(axis, None)
        } else {
            Basis3::from_axis_z(axis, None)
        };
        basis.map(|b| b.quaternion())
    }

    fn slide(
        a: usize,
        b: usize,
        point: Vec3,
        axis: Vec3,
        bodies: &[Body],
        plane: bool,
        hinge: bool,
    ) -> Option<Self> {
        let (first, second) = pair(a, b, bodies)?;
        if !axis.is_finite() || axis.norm() < f64::MIN_POSITIVE {
            return None;
        }
        let axis = axis.normalized();
        let (fa, fb) = (first.frame(), second.frame());
        let local_a = fa.inverse_transform_point(point);
        let local_b = fb.inverse_transform_point(point);
        if !local_a.is_finite() || !local_b.is_finite() {
            return None;
        }
        let axis_a = fa.rotation.conjugate().rotate(axis);
        let marker_b = Self::slide_marker(axis_a, plane, hinge)
            .map(|q| fb.rotation.conjugate() * (fa.rotation * q));
        Some(Self::Slide {
            a,
            b,
            local_a,
            local_b,
            axis_a,
            marker_b,
            axis_b: hinge.then(|| fb.rotation.conjugate().rotate(axis)),
            plane,
        })
    }

    /// Constrain a point on B to a line attached to A. Both the point and
    /// line direction are supplied in world coordinates. Rotation is free.
    pub fn point_line(
        a: usize,
        b: usize,
        point: Vec3,
        axis: Vec3,
        bodies: &[Body],
    ) -> Option<Self> {
        Self::slide(a, b, point, axis, bodies, false, false)
    }

    /// Constrain a point on B to a plane attached to A. Supply the initial
    /// point and plane normal in world coordinates. Rotation is free.
    pub fn point_plane(
        a: usize,
        b: usize,
        point: Vec3,
        axis: Vec3,
        bodies: &[Body],
    ) -> Option<Self> {
        Self::slide(a, b, point, axis, bodies, true, false)
    }

    /// ChLinkLockRevolutePrismatic frees translation along joint X and
    /// rotation about joint Z. Supply a point and both directions in world
    /// coordinates. Both directions follow A as the joint moves.
    pub fn revolute_prismatic(
        a: usize,
        b: usize,
        point: Vec3,
        slide_axis: Vec3,
        hinge_axis: Vec3,
        bodies: &[Body],
    ) -> Option<Self> {
        let (first, second) = pair(a, b, bodies)?;
        if [slide_axis, hinge_axis]
            .iter()
            .any(|v| !v.is_finite() || v.norm() < f64::MIN_POSITIVE)
        {
            return None;
        }
        let slide = slide_axis.normalized();
        let hinge = hinge_axis.normalized();
        let dot = slide.dot(hinge);
        if dot.abs() > 1e-10 {
            return None;
        }
        // Remove roundoff in the supplied directions before storing the frame.
        let hinge = (hinge - slide * dot).normalized();
        let (fa, fb) = (first.frame(), second.frame());
        let local_a = fa.inverse_transform_point(point);
        let local_b = fb.inverse_transform_point(point);
        // Keep the initial mounting angle around the hinge. The two Z axes
        // alone cannot reconstruct marker 1 after the bodies have moved.
        let slide_a = fa.rotation.conjugate().rotate(slide);
        let hinge_a = fa.rotation.conjugate().rotate(hinge);
        let guide = Basis3::from_axis_z(hinge_a, Some(slide_a))?.quaternion();
        (local_a.is_finite() && local_b.is_finite()).then_some(Self::RevolutePrismatic {
            a,
            b,
            local_a,
            local_b,
            slide_a,
            hinge_a,
            marker_b: Some(fb.rotation.conjugate() * (fa.rotation * guide)),
            hinge_b: fb.rotation.conjugate().rotate(hinge),
        })
    }

    /// Allow relative translation along and rotation about the same line.
    /// The initial world-space line passes through point in direction axis.
    pub fn cylindrical(
        a: usize,
        b: usize,
        point: Vec3,
        axis: Vec3,
        bodies: &[Body],
    ) -> Option<Self> {
        Self::slide(a, b, point, axis, bodies, false, true)
    }

    /// Allow relative translation in a plane and rotation about its normal.
    /// Supply the initial world-space point and normal.
    pub fn planar(a: usize, b: usize, point: Vec3, axis: Vec3, bodies: &[Body]) -> Option<Self> {
        Self::slide(a, b, point, axis, bodies, true, true)
    }
}

pub(super) fn append(
    joint: Joint,
    previous: &[Body],
    dt: f64,
    constraints: &mut Vec<Constraint>,
) -> Result<(), ()> {
    let (a, b, local_a, local_b, axis_a, plane, rotation) = match joint {
        Joint::Slide {
            a,
            b,
            local_a,
            local_b,
            axis_a,
            axis_b,
            plane,
            ..
        } => {
            if axis_b.is_some_and(|axis| !axis.is_finite() || axis.norm() < f64::MIN_POSITIVE) {
                return Err(());
            }
            let rotation =
                axis_b.map_or(Rotation::Free, |axis_b| Rotation::Hinge { axis_a, axis_b });
            (a, b, local_a, local_b, axis_a, plane, rotation)
        }
        Joint::RevolutePrismatic {
            a,
            b,
            local_a,
            local_b,
            slide_a,
            hinge_a,
            hinge_b,
            ..
        } => {
            if [slide_a, hinge_a, hinge_b]
                .iter()
                .any(|v| !v.is_finite() || (v.norm() - 1.).abs() > 1e-10)
                || slide_a.dot(hinge_a).abs() > 1e-10
            {
                return Err(());
            }
            let rotation = Rotation::Hinge {
                axis_a: hinge_a,
                axis_b: hinge_b,
            };
            (a, b, local_a, local_b, slide_a, false, rotation)
        }
        _ => return Err(()),
    };
    let (first, second) = pair(a, b, previous).ok_or(())?;
    if !local_a.is_finite()
        || !local_b.is_finite()
        || !axis_a.is_finite()
        || axis_a.norm() < f64::MIN_POSITIVE
    {
        return Err(());
    }
    let qa = first.frame().rotation;
    let qb = second.frame().rotation;
    let axis = qa.rotate(axis_a.normalized());
    let rb = qb.rotate(local_b);
    let arm = second.position - first.position + rb;
    let displacement = arm - qa.rotate(local_a);

    // Each constrained direction n follows A. Differentiating n·(pB-pA)
    // gives n·(vB + ωB×rb - vA - ωA×arm), where arm reaches from A's
    // center to B's current anchor, including travel along the guide.
    let mut add = |n: Vec3| {
        let mut jac = row(a, -n);
        jac.extend(components(6 * a + 3, qa.conjugate().rotate(n.cross(arm))));
        jac.extend(row(b, n));
        jac.extend(components(6 * b + 3, qb.conjugate().rotate(rb.cross(n))));
        constraints.push(Constraint::bilateral(jac, displacement.dot(n) / dt));
    };
    if plane {
        add(axis);
    } else {
        for n in perpendiculars(axis) {
            add(n);
        }
    }
    angular_rows(rotation, [a, b], [qa, qb], dt, constraints)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::Quat;
    use crate::physics::System;

    fn fixture() -> System {
        let mut s = System::default();
        let mut a = Body::new(1., Vec3::ZERO).unwrap();
        a.fixed = true;
        a.orientation = Quat::from_axis_angle(Vec3::Y, 0.3);
        let mut b = Body::new(1., Vec3::ZERO).unwrap();
        b.orientation = Quat::from_axis_angle(Vec3::Z, -0.8);
        s.add_body(a);
        s.add_body(b);
        s
    }

    #[test]
    fn revolute_prismatic_retains_heave_and_roll_and_replays() {
        use crate::joints::Solver;
        for solver in [Solver::Psor, Solver::BarzilaiBorwein] {
            let mut s = fixture();
            s.joint_solver = solver;
            let joint = Joint::revolute_prismatic(
                0,
                1,
                Vec3::ZERO,
                -Vec3::Z * 2.,
                Vec3::X * 3.,
                s.bodies(),
            )
            .unwrap();
            s.joints.push(joint);
            let b = s.body_mut(1).unwrap();
            b.velocity = Vec3::new(1., 2., 3.);
            b.angular_velocity = Vec3::new(4., 5., 6.);
            let local_hinge = b.orientation.conjugate().rotate(Vec3::X);
            s.step(0.001).unwrap();
            let b = s.body(1).unwrap();
            assert!((b.velocity - Vec3::Z * 3.).norm() < 1e-9);
            assert!((b.angular_velocity - Vec3::X * 4.).norm() < 1e-9);
            let mut replay = System::from_checkpoint(&s.checkpoint().unwrap()).unwrap();
            for model in [&mut s, &mut replay] {
                for _ in 0..99 {
                    model.step(0.001).unwrap();
                }
                let b = model.body(1).unwrap();
                assert!((b.position - Vec3::Z * 0.3).norm() < 1e-9);
                assert!((b.orientation.rotate(local_hinge) - Vec3::X).norm() < 1e-9);
            }
            assert_eq!(s.checkpoint().unwrap(), replay.checkpoint().unwrap());
        }
    }

    #[test]
    fn revolute_prismatic_moving_guide_preserves_compatible_motion() {
        let mut s = fixture();
        let a = s.body_mut(0).unwrap();
        a.fixed = false;
        a.velocity = Vec3::Y;
        a.angular_velocity = Vec3::Z;
        let joint = Joint::revolute_prismatic(0, 1, Vec3::X, Vec3::X, Vec3::Y, s.bodies()).unwrap();
        s.joints.push(joint);
        // At x=3, A's guide moves at 4Y. Add 3X of slide speed and
        // remove the velocity due to B's lever of 1X at the anchor.
        let b = s.body_mut(1).unwrap();
        b.position = Vec3::X * 2.;
        let spin = Vec3::Z + Vec3::Y * 2.;
        let speed = Vec3::Y * 4. + Vec3::X * 3. - spin.cross(Vec3::X);
        b.angular_velocity = spin;
        b.velocity = speed;
        s.step(0.001).unwrap();
        let b = s.body(1).unwrap();
        assert!((b.velocity - speed).norm() < 1e-9);
        assert!((b.angular_velocity - spin).norm() < 1e-9);
    }

    #[test]
    fn revolute_prismatic_validates_world_frame_before_installation() {
        let s = fixture();
        let joint = |x, z| Joint::revolute_prismatic(0, 1, Vec3::ZERO, x, z, s.bodies());
        for invalid in [
            Vec3::ZERO,
            Vec3::X,
            -Vec3::X,
            Vec3::Y + Vec3::X * 1e-6,
            Vec3::Y * f64::NAN,
            Vec3::Y * f64::INFINITY,
        ] {
            assert!(joint(Vec3::X, invalid).is_none());
            assert!(joint(invalid, Vec3::X).is_none());
        }
        // Avoid overflow in the dot product and underflow in the norm.
        let x = (Vec3::X + Vec3::Y) * f64::MAX;
        assert!(joint(x, (Vec3::X - Vec3::Y) * 1e-200).is_some());
        assert!(joint(x, x).is_none());
        assert!(
            Joint::revolute_prismatic(0, 0, Vec3::ZERO, Vec3::X, Vec3::Y, s.bodies()).is_none()
        );
        assert!(
            Joint::revolute_prismatic(0, 1, Vec3::X * f64::NAN, Vec3::X, Vec3::Y, s.bodies())
                .is_none()
        );
    }

    #[test]
    fn free_rotations_and_offset_anchor_impulse() {
        for plane in [false, true] {
            let mut s = fixture();
            let joint = if plane {
                Joint::point_plane(0, 1, Vec3::X, Vec3::Y, s.bodies())
            } else {
                Joint::point_line(0, 1, Vec3::X, Vec3::X, s.bodies())
            }
            .unwrap();
            s.joints.push(joint);
            let b = s.body_mut(1).unwrap();
            b.velocity = Vec3::Y * 2.;
            b.angular_velocity = Vec3::X;
            s.step(0.001).unwrap();
            let b = s.body(1).unwrap();
            // Unit mass and moment at unit radius split the correction evenly.
            assert!((b.velocity - Vec3::Y).norm() < 1e-9);
            assert!((b.angular_velocity - (Vec3::X - Vec3::Z)).norm() < 1e-9);
            assert!((b.velocity + b.angular_velocity.cross(Vec3::X)).norm() < 1e-9);
        }
    }

    #[test]
    fn cylindrical_and_planar_keep_only_axis_spin() {
        for plane in [false, true] {
            let mut s = fixture();
            let joint = if plane {
                Joint::planar(0, 1, Vec3::ZERO, Vec3::Z * 2., s.bodies())
            } else {
                Joint::cylindrical(0, 1, Vec3::ZERO, Vec3::Z * 2., s.bodies())
            }
            .unwrap();
            s.joints.push(joint);
            let b = s.body_mut(1).unwrap();
            b.velocity = Vec3::new(1., 2., 3.);
            b.angular_velocity = Vec3::new(4., 5., 6.);
            s.step(0.001).unwrap();
            let b = s.body(1).unwrap();
            let v = if plane {
                Vec3::new(1., 2., 0.)
            } else {
                Vec3::Z * 3.
            };
            assert!((b.velocity - v).norm() < 1e-9);
            assert!((b.angular_velocity - Vec3::Z * 6.).norm() < 1e-9);
        }
    }

    #[test]
    fn moving_guide_velocity_includes_slide_distance_and_anchor_offset() {
        for plane in [false, true] {
            let mut s = fixture();
            let a = s.body_mut(0).unwrap();
            a.fixed = false;
            a.velocity = Vec3::Y;
            a.angular_velocity = Vec3::Z;
            let joint = if plane {
                Joint::point_plane(0, 1, Vec3::X, Vec3::Y, s.bodies())
            } else {
                Joint::point_line(0, 1, Vec3::X, Vec3::X, s.bodies())
            }
            .unwrap();
            s.joints.push(joint);
            // B's stationary local anchor has travelled 2 m to world x=3.
            // Matching the guide velocity there should need no impulse.
            let b = s.body_mut(1).unwrap();
            b.position = Vec3::X * 2.;
            b.velocity = Vec3::Y * 4.;
            s.step(0.001).unwrap();
            let (a, b) = (s.body(0).unwrap(), s.body(1).unwrap());
            assert!((a.velocity - Vec3::Y).norm() < 1e-9);
            assert!((a.angular_velocity - Vec3::Z).norm() < 1e-9);
            assert!((b.velocity - Vec3::Y * 4.).norm() < 1e-9);
            assert!(b.angular_velocity.norm() < 1e-9);
        }
    }

    #[test]
    fn invalid_body_and_guide_inputs_are_rejected() {
        let s = fixture();
        let bodies = s.bodies();
        assert!(Joint::point_line(0, 0, Vec3::ZERO, Vec3::X, bodies).is_none());
        assert!(Joint::point_plane(0, 2, Vec3::ZERO, Vec3::Y, bodies).is_none());
        assert!(Joint::cylindrical(0, 1, Vec3::ZERO, Vec3::ZERO, bodies).is_none());
        assert!(Joint::planar(0, 1, Vec3::X * f64::NAN, Vec3::Z, bodies).is_none());
    }
}
