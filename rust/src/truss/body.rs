//! Rigid body coordinates for coupled static equilibrium.
use crate::{
    fea::Error,
    math::{Frame, Quat, Vec3},
};

/// Free rigid body carrying prescribed world loads in a static solve.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StaticBody {
    /// Body frame in world coordinates, with origin at the centre of mass.
    pub frame: Frame,
    /// Positive mass in kg for gravitational loading.
    pub mass: f64,
    /// Applied world force in N, excluding gravity.
    pub force: Vec3,
    /// Applied world moment about the centre of mass in N m.
    pub torque: Vec3,
}

impl StaticBody {
    pub(super) fn validate(&mut self) -> Result<(), Error> {
        if !self.mass.is_finite() || self.mass <= 0. {
            return Err(Error::InvalidMass);
        }
        let q = self.frame.rotation;
        if !self.frame.position.is_finite()
            || !q.is_finite()
            || q.norm() < f64::MIN_POSITIVE
            || !self.force.is_finite()
            || !self.torque.is_finite()
        {
            return Err(Error::InvalidProjection);
        }
        self.frame.rotation = q.normalized();
        Ok(())
    }

    /// ChBody::IntStateIncrement uses world translation and a body-local
    /// rotation vector. Compose the rotation on the right.
    pub(super) fn increment(&mut self, dx: &[f64]) -> Result<(), Error> {
        let &[x, y, z, rx, ry, rz] = dx else {
            return Err(Error::InvalidProjection);
        };
        let position = self.frame.position + Vec3::new(x, y, z);
        let spin = Vec3::new(rx, ry, rz);
        let squared = spin.norm_squared();
        if !position.is_finite() || !squared.is_finite() {
            return Err(Error::NonFinite);
        }
        // ChQuaternion::SetFromRotVec retains infinitesimal corrections.
        let (w, k) = if squared > 1e-30 {
            let angle = squared.sqrt();
            let (sin, cos) = (angle * 0.5).sin_cos();
            (cos, sin / angle)
        } else {
            (1., 0.5)
        };
        let rotation = self.frame.rotation * Quat::new(w, rx * k, ry * k, rz * k);
        if !rotation.is_finite() {
            return Err(Error::NonFinite);
        }
        self.frame = Frame::new(position, rotation);
        Ok(())
    }

    /// ChLinkNodeFrameGeneric row for node translation in world axes and
    /// body rotation in local axes. Body translation uses the negative of
    /// the node row. The lever reaches the current node even if it slides.
    pub(super) fn jacobian(&self, point: Vec3, local_axis: Vec3) -> (Vec3, Vec3) {
        let lever = self.frame.inverse_transform_point(point);
        (
            self.frame.rotation.rotate(local_axis),
            local_axis.cross(lever),
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn body() -> StaticBody {
        StaticBody {
            frame: Frame::new(
                Vec3::new(-1., 2., 0.5),
                Quat::from_axis_angle(Vec3::new(1., 2., -3.), 1.2),
            ),
            mass: 2.,
            force: Vec3::Y,
            torque: Vec3::Z,
        }
    }

    #[test]
    fn sliding_node_jacobian_matches_world_and_local_increments() {
        let body = body();
        let point = Vec3::new(0.5, 1., -0.25);
        let anchor = Vec3::new(0.1, 0.6, 0.3);
        let axis = Vec3::new(2., -1., 4.).normalized();
        let (node, spin) = body.jacobian(point, axis);
        let gap = |b: StaticBody, p: Vec3| axis.dot(b.frame.inverse_transform_point(p) - anchor);
        let h = 1e-6;
        for (i, direction) in [Vec3::X, Vec3::Y, Vec3::Z].into_iter().enumerate() {
            let derivative =
                (gap(body, point + direction * h) - gap(body, point - direction * h)) / (2. * h);
            assert!((derivative - node.dot(direction)).abs() < 1e-9);
            for (column, row) in [(i, -node), (i + 3, spin)] {
                let shifted = |amount| {
                    let mut dx = [0.; 6];
                    dx[column] = amount;
                    let mut moved = body;
                    moved.increment(&dx).unwrap();
                    gap(moved, point)
                };
                let derivative = (shifted(h) - shifted(-h)) / (2. * h);
                assert!((derivative - row.dot(direction)).abs() < 1e-9);
            }
        }
    }

    #[test]
    fn validates_pose_and_rejects_invalid_updates_atomically() {
        let mut b = body();
        b.frame.rotation = Quat::new(0., 0., 3., 0.);
        b.validate().unwrap();
        assert_eq!(b.frame.rotation, Quat::new(0., 0., 1., 0.));
        let initial = b;
        assert!(b.increment(&[0.; 5]).is_err());
        assert!(b.increment(&[1., 2., 3., 0., f64::NAN, 0.]).is_err());
        assert_eq!(b, initial);
        b.frame.rotation = Quat::new(0., 0., 0., 0.);
        assert!(b.validate().is_err());
        b = initial;
        b.mass = 0.;
        assert!(b.validate().is_err());
        b = initial;
        b.torque.x = f64::INFINITY;
        assert!(b.validate().is_err());
    }
}
