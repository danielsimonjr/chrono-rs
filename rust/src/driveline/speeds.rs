//! Constraint-consistent initialization for ChShaftsDriveline4WD.
use crate::math::Vec3;

/// From FL, FR, RL and RR axle speeds, recover the input speed, front and
/// rear branch speeds, then front and rear differential carrier speeds.
pub(super) fn initial(axle_speeds: [f64; 4], local_omega: Vec3, ratio: f64) -> Option<[f64; 5]> {
    if !ratio.is_finite()
        || ratio == 0.
        || !local_omega.is_finite()
        || !axle_speeds.iter().all(|v| v.is_finite())
    {
        return None;
    }
    // Each symmetric planetary imposes 2 * carrier = left + right.
    let [fl, fr, rl, rr] = axle_speeds;
    let front = fl.midpoint(fr);
    let rear = rl.midpoint(rr);

    // Use the signed ratio from the actual angled gearbox row, including
    // housing motion: ratio * (branch + omega_x) = carrier + omega_y.
    // Dividing by the unsigned conical ratio would reverse both branches.
    let branch = |carrier: f64| {
        let sum = carrier + local_omega.y;
        let speed = if sum.is_finite() {
            sum / ratio
        } else {
            (carrier.midpoint(local_omega.y) / ratio) * 2.
        };
        speed - local_omega.x
    };
    let a = branch(front);
    let b = branch(rear);
    (a.is_finite() && b.is_finite()).then(|| [a.midpoint(b), a, b, front, rear])
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn signed_conical_ratio_reverses_the_carriers() {
        let speeds = initial([-9., -11., -12., -16.], Vec3::ZERO, -0.2).unwrap();
        assert_eq!(speeds, [60., 50., 70., -10., -14.]);
    }

    #[test]
    fn moving_chassis_satisfies_every_velocity_constraint() {
        let omega = Vec3::new(3., -2., 11.);
        let [fl, fr, rl, rr] = [4., 8., -5., -3.];
        let ratio = -0.2;
        let [drive, a, b, front, rear] = initial([fl, fr, rl, rr], omega, ratio).unwrap();
        for residual in [
            2. * front - fl - fr,
            2. * rear - rl - rr,
            2. * drive - a - b,
            ratio * a - front + Vec3::new(ratio, -1., 0.).dot(omega),
            ratio * b - rear + Vec3::new(ratio, -1., 0.).dot(omega),
        ] {
            assert!(residual.abs() < 1e-13);
        }
    }

    #[test]
    fn preserves_representable_averages_and_rejects_overflow() {
        let m = f64::MAX;
        assert_eq!(initial([m; 4], Vec3::ZERO, -1.), Some([-m, -m, -m, m, m]));
        assert_eq!(initial([m; 4], Vec3::Y * m, 2.), Some([m; 5]));
        assert!(initial([m; 4], Vec3::ZERO, -0.2).is_none());
        assert!(initial([m; 4], Vec3::X * m, -1.).is_none());
    }

    #[test]
    fn rejects_invalid_speeds_and_ratios() {
        for bad in [f64::INFINITY, f64::NAN, f64::NEG_INFINITY] {
            assert!(initial([0., 1., bad, 3.], Vec3::ZERO, -0.2).is_none());
            assert!(initial([1.; 4], Vec3::new(0., 0., bad), -0.2).is_none());
            assert!(initial([1.; 4], Vec3::ZERO, bad).is_none());
        }
        assert!(initial([1.; 4], Vec3::ZERO, 0.).is_none());
    }
}
