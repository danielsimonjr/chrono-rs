//! Moving line and plane constraints corresponding to the point-line,
//! point-plane, cylindrical and planar masks in ChLinkLock.cpp.

use super::{
    angular_rows, components, pair, perpendiculars, row, Body, Constraint, Joint, Rotation, Vec3,
};

impl Joint {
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
        Some(Self::Slide {
            a,
            b,
            local_a,
            local_b,
            axis_a: fa.rotation.conjugate().rotate(axis),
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
    let Joint::Slide {
        a,
        b,
        local_a,
        local_b,
        axis_a,
        axis_b,
        plane,
    } = joint
    else {
        return Err(());
    };
    let (first, second) = pair(a, b, previous).ok_or(())?;
    if !local_a.is_finite()
        || !local_b.is_finite()
        || !axis_a.is_finite()
        || axis_a.norm() < f64::MIN_POSITIVE
        || axis_b.is_some_and(|axis| !axis.is_finite() || axis.norm() < f64::MIN_POSITIVE)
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
    if let Some(axis_b) = axis_b {
        angular_rows(
            Rotation::Hinge { axis_a, axis_b },
            [a, b],
            [qa, qb],
            dt,
            constraints,
        )?;
    }
    Ok(())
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
