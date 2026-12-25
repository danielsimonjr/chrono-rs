//! Two scalar constraints of ChLinkRevoluteSpherical: the connector length
//! and its orthogonality to the revolute axis attached to body A.
use super::{components, direct::Row, pair, Joint};
use crate::{
    math::{Frame, Vec3},
    physics::Body,
    solver::Constraint,
};

impl Joint {
    /// Constrain the ball on B to a circle about a pivot and axis fixed
    /// to A. All three geometric inputs are in world coordinates. The
    /// initial nonzero connector must be perpendicular to the axis.
    pub fn revolute_spherical(
        a: usize,
        b: usize,
        pivot: Vec3,
        axis: Vec3,
        ball: Vec3,
        bodies: &[Body],
    ) -> Option<Self> {
        let (first, second) = pair(a, b, bodies)?;
        let delta = ball - pivot;
        let length = delta.norm();
        if !length.is_normal() || !axis.is_finite() || axis.norm() < f64::MIN_POSITIVE {
            return None;
        }
        let axis = axis.normalized();
        if axis.dot(delta / length).abs() > 1e-10 {
            return None;
        }
        let fa = first.frame();
        let local_a = fa.inverse_transform_point(pivot);
        let local_b = second.frame().inverse_transform_point(ball);
        let axis_a = fa.rotation.conjugate().rotate(axis);
        (local_a.is_finite() && local_b.is_finite() && axis_a.is_finite()).then_some(
            Self::RevoluteSpherical {
                a,
                b,
                local_a,
                local_b,
                axis_a,
                length,
            },
        )
    }
}

/// The rows of both constraints of ChLinkRevoluteSpherical::Update at the pose of `bodies`: for the connector length
/// and then the plane, the violation C (m) and the Jacobian (translation of A, rotation of A in A's axes, translation
/// of B, rotation of B in B's axes), as the compiled `m_C` and `Get_Cq_a`, `Get_Cq_b` hold them. With `compiled`,
/// the rotation of body A in the plane row takes the compiled `Vcross(m_dir1, m_pos1) - Vcross(u12_loc1, m_pos1)`
/// (ChLinkRevoluteSpherical.cpp:225) in place of the derivative of the documented constraint
/// `dot(dir1_abs, pos2_abs - pos1_abs)`, `Vcross(m_dir1, d12_loc1 + m_pos1)`.
fn rows(joint: Joint, bodies: &[Body], compiled: bool) -> Option<[Row; 2]> {
    let Joint::RevoluteSpherical {
        a,
        b,
        local_a,
        local_b,
        axis_a,
        length,
    } = joint
    else {
        return None;
    };
    let (first, second) = pair(a, b, bodies)?;
    if !length.is_normal()
        || length < 0.0
        || !axis_a.is_finite()
        || axis_a.norm() < f64::MIN_POSITIVE
    {
        return None;
    }
    connector_rows(
        [local_a, local_b],
        axis_a,
        length,
        [first.frame(), second.frame()],
        compiled,
    )
}

/// The rows of `rows` for the points on both bodies, the axis on body A (any length) and the frames of the bodies.
pub(super) fn connector_rows(
    [local_a, local_b]: [Vec3; 2],
    axis_a: Vec3,
    length: f64,
    [first, second]: [Frame; 2],
    compiled: bool,
) -> Option<[Row; 2]> {
    let (qa, qb) = (first.rotation, second.rotation);
    let ra = qa.rotate(local_a);
    let rb = qb.rotate(local_b);
    let span = second.position - first.position;
    let delta = span + (rb - ra);
    let distance = delta.norm();
    if !distance.is_normal() {
        return None;
    }
    let dir = axis_a.normalized();
    let axis = qa.rotate(dir);
    let unit = delta / distance;
    // For distance, A's reaction acts at the pivot. For the plane row,
    // differentiating axis·delta includes (omega_A × axis)·delta, moving
    // the effective reaction arm from A's pivot to B's ball.
    let mut out = [[0.; 13]; 2];
    for (k, (n, arm_a, error)) in [
        (unit, ra, distance - length),
        (axis, span + rb, axis.dot(delta)),
    ]
    .into_iter()
    .enumerate()
    {
        let turn_a = if k == 1 && compiled {
            dir.cross(local_a) - qa.conjugate().rotate(unit).cross(local_a)
        } else {
            qa.conjugate().rotate(n.cross(arm_a))
        };
        let turn_b = qb.conjugate().rotate(rb.cross(n));
        let mut row = [error, 0., 0., 0., 0., 0., 0., 0., 0., 0., 0., 0., 0.];
        for (i, v) in [-n, turn_a, n, turn_b].into_iter().enumerate() {
            row[1 + 3 * i..4 + 3 * i].copy_from_slice(&[v.x, v.y, v.z]);
        }
        out[k] = row;
    }
    out.iter().flatten().all(|v| v.is_finite()).then_some(out)
}

impl Joint {
    /// `GetConstraintViolation` and the constraint Jacobian of ChLinkRevoluteSpherical (`m_cnstr_dist`,
    /// `m_cnstr_dot`) at the pose of `bodies`: for the connector length and then the plane, the violation (m) and the
    /// 12 Jacobian entries (translation of A, rotation of A in A's axes, translation of B, rotation of B in B's axes).
    /// `compiled` gives the plane row of the compiled class
    /// ([crate::physics::CompiledQuirks::revolute_spherical_jacobian]). None for another joint or for bodies that do
    /// not match it.
    pub fn revolute_spherical_rows(
        &self,
        bodies: &[Body],
        compiled: bool,
    ) -> Option<[[f64; 13]; 2]> {
        rows(*self, bodies, compiled)
    }
}

/// Append both rows, the bias the violation over the step.
pub(super) fn append(
    joint: Joint,
    previous: &[Body],
    dt: f64,
    compiled: bool,
    constraints: &mut Vec<Constraint>,
) -> Result<(), ()> {
    let Joint::RevoluteSpherical { a, b, .. } = joint else {
        return Err(());
    };
    for row in rows(joint, previous, compiled).ok_or(())? {
        let v = |i: usize| Vec3::new(row[i], row[i + 1], row[i + 2]);
        let mut jac = components(6 * a, v(1)).to_vec();
        jac.extend(components(6 * a + 3, v(4)));
        jac.extend(components(6 * b, v(7)));
        jac.extend(components(6 * b + 3, v(10)));
        constraints.push(Constraint::bilateral(jac, row[0] / dt));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{math::Quat, physics::System};

    #[test]
    fn ball_follows_circle_and_retains_spin() {
        let mut system = System::new(Vec3::ZERO);
        let mut ground = Body::new(1.0, Vec3::ZERO).unwrap();
        ground.fixed = true;
        ground.orientation = Quat::from_axis_angle(Vec3::X, 0.4);
        let mut moving = Body::new(1.0, Vec3::X).unwrap();
        moving.velocity = Vec3::new(2.0, 1.0, 3.0);
        moving.angular_velocity = Vec3::Y * 2.0;
        system.add_body(ground);
        system.add_body(moving);
        let link =
            Joint::revolute_spherical(0, 1, Vec3::ZERO, Vec3::Z * 2.0, Vec3::X, system.bodies())
                .unwrap();
        system.joints.push(link);
        for _ in 0..1000 {
            system.step(0.001).unwrap();
        }
        let body = &system.bodies()[1];
        assert!((body.position.norm() - 1.0).abs() < 1e-6);
        assert!(body.position.z.abs() < 1e-9);
        assert!(body.position.y > 0.8);
        assert!((body.angular_velocity - Vec3::Y * 2.0).norm() < 1e-9);
    }

    #[test]
    fn moving_plane_accepts_instantaneous_rigid_rotation() {
        let mut system = System::new(Vec3::ZERO);
        let mut first = Body::new(1.0, Vec3::ZERO).unwrap();
        first.angular_velocity = Vec3::Y;
        let mut second = Body::new(1.0, 2.0 * Vec3::X).unwrap();
        second.velocity = -2.0 * Vec3::Z;
        system.add_body(first);
        system.add_body(second);
        // The pivot lies one unit from A's center. The ball travels twice
        // as fast as the pivot while the plane rotates about Y.
        let link =
            Joint::revolute_spherical(0, 1, Vec3::X, Vec3::Z, Vec3::X * 2.0, system.bodies())
                .unwrap();
        system.joints.push(link);
        system.step(0.001).unwrap();
        assert!((system.bodies()[0].angular_velocity - Vec3::Y).norm() < 1e-10);
        assert!((system.bodies()[1].velocity + 2.0 * Vec3::Z).norm() < 1e-10);
        for _ in 0..200 {
            system.step(0.001).unwrap();
        }
        let moving = system.bodies()[0].frame();
        let connector = system.bodies()[1].position - moving.transform_point(Vec3::X);
        assert!((connector.norm() - 1.0).abs() < 5e-6);
        assert!(connector.dot(moving.rotation.rotate(Vec3::Z)).abs() < 5e-6);
    }

    #[test]
    fn offset_ball_converts_radial_motion_to_spin() {
        let mut system = System::new(Vec3::ZERO);
        let mut fixed = Body::new(1.0, Vec3::ZERO).unwrap();
        fixed.fixed = true;
        let mut moving = Body::new(1.0, Vec3::X - Vec3::Y).unwrap();
        moving.orientation = Quat::from_axis_angle(Vec3::X, 0.7);
        moving.velocity = Vec3::X;
        system.add_body(fixed);
        system.add_body(moving);
        let link =
            Joint::revolute_spherical(0, 1, Vec3::ZERO, Vec3::Z, Vec3::X, system.bodies()).unwrap();
        system.joints.push(link);
        system.step(0.001).unwrap();
        let b = &system.bodies()[1];
        assert!((b.velocity - 0.5 * Vec3::X).norm() < 1e-9);
        assert!((b.angular_velocity - 0.5 * Vec3::Z).norm() < 1e-9);
    }

    #[test]
    fn rejects_invalid_initial_geometry_and_collapsed_connector() {
        let mut bodies = [
            Body::new(1.0, Vec3::ZERO).unwrap(),
            Body::new(1.0, Vec3::X).unwrap(),
        ];
        let link = |axis, ball| Joint::revolute_spherical(0, 1, Vec3::ZERO, axis, ball, &bodies);
        assert!(link(Vec3::ZERO, Vec3::X).is_none());
        assert!(link(Vec3::Z, Vec3::ZERO).is_none());
        assert!(link(Vec3::Z, Vec3::X + Vec3::Z).is_none());
        let joint = link(Vec3::Z, Vec3::X).unwrap();
        bodies[1].position = Vec3::ZERO;
        assert!(append(joint, &bodies, 0.01, false, &mut Vec::new()).is_err());
    }

    #[test]
    fn rejects_a_negative_connector_length() {
        let bodies = [
            Body::new(1.0, Vec3::ZERO).unwrap(),
            Body::new(1.0, Vec3::X).unwrap(),
        ];
        let Joint::RevoluteSpherical {
            a,
            b,
            local_a,
            local_b,
            axis_a,
            ..
        } = Joint::revolute_spherical(0, 1, Vec3::ZERO, Vec3::Z, Vec3::X, &bodies).unwrap()
        else {
            unreachable!()
        };
        // A joint written field by field: a negative length is no distance.
        let joint = Joint::RevoluteSpherical {
            a,
            b,
            local_a,
            local_b,
            axis_a,
            length: -1.0,
        };
        for compiled in [false, true] {
            let mut rows = Vec::new();
            assert!(append(joint, &bodies, 0.01, compiled, &mut rows).is_err());
            assert!(rows.is_empty());
            assert!(joint.revolute_spherical_rows(&bodies, compiled).is_none());
        }
    }
}
