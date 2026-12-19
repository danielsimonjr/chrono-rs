use crate::math::{Quat, Vec3};
use std::f64::consts::TAU;

/// Screw displacement error and the positive angular contribution to
/// travel rate. The axis and relative rotation are expressed in frame A.
pub(super) fn coupling(delta: Quat, axis: Vec3, travel: f64, lead: f64) -> Option<(f64, Vec3)> {
    let pitch = lead / TAU;
    if !travel.is_finite() || !lead.is_finite() || pitch == 0. {
        return None;
    }
    // The twist quaternion is proportional to (w, axis * z). It is
    // undefined when the swing reverses the screw axis.
    let w = delta.w;
    let v = delta.vector();
    let z = axis.dot(v);
    let norm2 = w * w + z * z;
    if !norm2.is_finite() || norm2 < 1e-24 {
        return None;
    }

    // Select the same principal twist for both signs of a quaternion.
    // Reduce travel first so that a large turn count cannot erase the twist.
    let sign = if w < 0. || (w == 0. && z < 0.) {
        -1.
    } else {
        1.
    };
    let twist = 2. * (sign * z).atan2(sign * w);
    let period = lead.abs();
    let center = |x: f64| {
        if x >= 0.5 * period {
            x - period
        } else if x < -0.5 * period {
            x + period
        } else {
            x
        }
    };
    let error = center(center(travel % period) - lead * (twist / TAU));

    // For delta' = (0, omega) * delta / 2, twice the derivatives
    // of w and z are -omega·v and omega·(w axis + v × axis).
    // Differentiate 2 atan2(z, w) before scaling by travel per radian.
    let gradient = ((axis * w + v.cross(axis)) * w + v * z) / norm2 * pitch;
    (error.is_finite() && gradient.is_finite()).then_some((error, gradient))
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::{FRAC_PI_2, PI};

    #[test]
    fn tilted_gradient_matches_left_rotation_differences() {
        let axis = Vec3::new(2., -1., 3.).normalized();
        let q = Quat::from_axis_angle(Vec3::new(-1., 2., 2.), 1.3);
        for lead in [-0.8, 0.8] {
            let (_, g) = coupling(q, axis, 0.05, lead).unwrap();
            for direction in [Vec3::X, Vec3::Y, Vec3::Z] {
                let error = |angle| {
                    let delta = Quat::from_axis_angle(direction, angle) * q;
                    coupling(delta, axis, 0.05, lead).unwrap().0
                };
                let h = 1e-6;
                let derivative = (error(h) - error(-h)) / (2. * h);
                assert!((derivative + g.dot(direction)).abs() < 1e-9);
            }
        }
    }

    #[test]
    fn nearest_thread_is_independent_of_quaternion_sign_and_turn_count() {
        let q = Quat::from_axis_angle(Vec3::Z, FRAC_PI_2);
        let neg = Quat::new(-q.w, -q.x, -q.y, -q.z);
        for lead in [-2., 2.] {
            for travel in [-4.875, 1.125, 5.125] {
                let expected = if lead > 0. { 0.625 } else { -0.375 };
                let (error, g) = coupling(q, Vec3::Z, travel, lead).unwrap();
                assert!((error - expected).abs() < 1e-14);
                assert!((g - Vec3::Z * (lead / TAU)).norm() < 1e-14);
                assert_eq!(coupling(neg, Vec3::Z, travel, lead), Some((error, g)));
            }
        }
        assert!((coupling(q, Vec3::Z, 1e30, 2.).unwrap().0 + 0.5).abs() < 1e-14);
    }

    #[test]
    fn half_turn_twist_is_valid_but_axis_reversal_is_singular() {
        let half_turn = Quat::from_axis_angle(Vec3::Z, PI);
        assert!(coupling(half_turn, Vec3::Z, 0.5, 1.).unwrap().0.abs() < 1e-14);
        assert!(coupling(half_turn, Vec3::X, 0.5, 1.).is_none());
        assert!(coupling(half_turn, Vec3::Z, 0., 0.).is_none());
        assert!(coupling(half_turn, Vec3::Z, f64::INFINITY, 1.).is_none());
    }
}
