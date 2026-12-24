//! Two scalar constraints of ChLinkRevoluteSpherical: the connector length
//! and its orthogonality to the revolute axis attached to body A.
use super::{components, pair, row, Joint};
use crate::{math::Vec3, physics::Body, solver::Constraint};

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
                compiled_jacobian: false,
            },
        )
    }

    /// Choose the angular Jacobian on A of the plane row of a
    /// revolute-spherical joint. The plane row keeps `C = z · d` at zero,
    /// with `z` the axis on A and `d` the connector from the pivot `p` to
    /// the ball. Its exact derivative gives A the lever `z × (d + p)`
    /// (world offsets from A), which is the default.
    /// ChLinkRevoluteSpherical::Update (ChLinkRevoluteSpherical.cpp:225)
    /// builds `z × p − u × p` instead, with `u = d / |d|`, a term taken
    /// from the distance row. With `on`, the row uses that lever, so the
    /// joint follows the compiled one: when A rotates about an axis that
    /// is not `z`, the ball then leaves the plane until the position
    /// correction pulls it back. Returns false, changing nothing, for any
    /// other joint.
    pub fn set_compiled_jacobian(&mut self, on: bool) -> bool {
        match self {
            Self::RevoluteSpherical {
                compiled_jacobian, ..
            } => {
                *compiled_jacobian = on;
                true
            }
            _ => false,
        }
    }
}

pub(super) fn append(
    joint: Joint,
    previous: &[Body],
    dt: f64,
    constraints: &mut Vec<Constraint>,
) -> Result<(), ()> {
    let Joint::RevoluteSpherical {
        a,
        b,
        local_a,
        local_b,
        axis_a,
        length,
        compiled_jacobian,
    } = joint
    else {
        return Err(());
    };
    let (first, second) = pair(a, b, previous).ok_or(())?;
    if !length.is_normal()
        || length < 0.0
        || !axis_a.is_finite()
        || axis_a.norm() < f64::MIN_POSITIVE
    {
        return Err(());
    }
    let qa = first.frame().rotation;
    let qb = second.frame().rotation;
    let ra = qa.rotate(local_a);
    let rb = qb.rotate(local_b);
    let span = second.position - first.position;
    let delta = span + (rb - ra);
    let distance = delta.norm();
    if !distance.is_normal() {
        return Err(());
    }
    let axis = qa.rotate(axis_a.normalized());

    // For distance, A's reaction acts at the pivot. For the plane row,
    // differentiating axis·delta includes (omega_A × axis)·delta, moving
    // the effective reaction arm from A's pivot to B's ball.
    let unit = delta / distance;
    let plane = if compiled_jacobian {
        axis.cross(ra) - unit.cross(ra)
    } else {
        axis.cross(span + rb)
    };
    for (n, lever_a, error) in [
        (unit, unit.cross(ra), distance - length),
        (axis, plane, axis.dot(delta)),
    ] {
        let mut jac = row(a, -n);
        jac.extend(components(6 * a + 3, qa.conjugate().rotate(lever_a)));
        jac.extend(row(b, n));
        jac.extend(components(6 * b + 3, qb.conjugate().rotate(rb.cross(n))));
        constraints.push(Constraint::bilateral(jac, error / dt));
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
    fn compiled_plane_jacobian_lets_a_pitching_pivot_lose_the_ball() {
        // A spins about Y and is too heavy to feel the joint; the pivot is
        // one unit from its center and the ball one unit further out.
        // Following the plane needs the ball at -2 Z; the lever of
        // ChLinkRevoluteSpherical.cpp:225 (z × p − u × p = Y, not
        // z × (d + p) = 2Y) asks for -1 Z only.
        for (compiled, expected) in [(false, -2.0), (true, -1.0)] {
            let mut system = System::new(Vec3::ZERO);
            let mut first = Body::new(1e12, Vec3::ZERO).unwrap();
            first.inertia = Vec3::new(1e12, 1e12, 1e12);
            first.angular_velocity = Vec3::Y;
            system.add_body(first);
            system.add_body(Body::new(1.0, 2.0 * Vec3::X).unwrap());
            let mut link =
                Joint::revolute_spherical(0, 1, Vec3::X, Vec3::Z, Vec3::X * 2.0, system.bodies())
                    .unwrap();
            assert!(link.set_compiled_jacobian(compiled));
            system.joints.push(link);
            system.step(0.001).unwrap();
            let velocity = system.bodies()[1].velocity;
            assert!(
                (velocity - expected * Vec3::Z).norm() < 1e-9,
                "{compiled}: {velocity:?}"
            );
        }
        assert!(!Joint::spherical(
            0,
            1,
            Vec3::X,
            &[
                Body::new(1.0, Vec3::ZERO).unwrap(),
                Body::new(1.0, Vec3::X).unwrap()
            ]
        )
        .unwrap()
        .set_compiled_jacobian(true));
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
        assert!(append(joint, &bodies, 0.01, &mut Vec::new()).is_err());
    }
}
