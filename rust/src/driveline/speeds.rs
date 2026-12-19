//! Constraint-consistent initialization for Chrono's shaft drivelines.

use crate::math::Vec3;

/// Input axle speeds are left/right pairs in axle order. Output starts
/// with the drive, then branches (except 2WD), carriers and 8WD groups.
pub(super) fn initial(
    axle_speeds: &[f64],
    omega: Vec3,
    [motor, axle]: [Vec3; 2],
    ratios: [f64; 4],
) -> Option<Vec<f64>> {
    let motor_spin = omega.dot(motor);
    let axle_spin = omega.dot(axle);
    if !omega.is_finite()
        || !matches!(axle_speeds.len(), 2 | 4 | 6 | 8)
        || !motor_spin.is_finite()
        || !axle_spin.is_finite()
        || !axle_speeds.iter().all(|v| v.is_finite())
    {
        return None;
    }
    let count = axle_speeds.len() / 2;
    let mut carriers = [0.; 4];
    let mut branches = [0.; 4];
    for (i, pair) in axle_speeds.as_chunks::<2>().0.iter().enumerate() {
        let ratio = ratios[i];
        if !ratio.is_finite() || ratio == 0. {
            return None;
        }
        // Each symmetric planetary imposes 2 * carrier = left + right.
        let carrier = pair[0].midpoint(pair[1]);
        carriers[i] = carrier;
        // The signed angled gearbox row includes the housing motion:
        // ratio * (branch + motor_spin) = carrier + axle_spin.
        let sum = carrier + axle_spin;
        let speed = if sum.is_finite() {
            sum / ratio
        } else {
            (carrier.midpoint(axle_spin) / ratio) * 2.
        };
        branches[i] = speed - motor_spin;
        if !branches[i].is_finite() {
            return None;
        }
    }
    let [a, b, c, d] = branches;
    let [ca, cb, cc, cd] = carriers;
    Some(match count {
        1 => vec![a, ca],
        2 => vec![a.midpoint(b), a, b, ca, cb],
        // The 6WD front branch starts disconnected by the open hang-on clutch.
        3 => vec![b.midpoint(c), a, b, c, ca, cb, cc],
        4 => {
            let front = a.midpoint(b);
            let rear = c.midpoint(d);
            vec![
                front.midpoint(rear),
                a,
                b,
                c,
                d,
                ca,
                cb,
                cc,
                cd,
                front,
                rear,
            ]
        }
        _ => unreachable!(),
    })
}

#[cfg(test)]
mod tests {
    use crate::math::Vec3;
    fn initial(speeds: &[f64], omega: Vec3, ratio: f64) -> Option<Vec<f64>> {
        super::initial(speeds, omega, [Vec3::X, Vec3::Y], [ratio; 4])
    }

    #[test]
    fn signed_conical_ratio_reverses_the_carriers() {
        let speeds = initial(&[-9., -11., -12., -16.], Vec3::ZERO, -0.2).unwrap();
        assert_eq!(speeds, [60., 50., 70., -10., -14.]);
    }

    #[test]
    fn moving_chassis_satisfies_every_velocity_constraint() {
        let omega = Vec3::new(3., -2., 11.);
        let [fl, fr, rl, rr] = [4., 8., -5., -3.];
        let ratio = -0.2;
        let speeds = initial(&[fl, fr, rl, rr], omega, ratio).unwrap();
        let [drive, a, b, front, rear] = speeds[..] else {
            unreachable!()
        };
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
    fn moving_chassis_uses_the_correct_drive_and_group_layouts() {
        let axle = [4., 8., -5., -3., 0., 2., 10., 12.];
        let speeds = |n| initial(&axle[..n], Vec3::new(3., -2., 11.), -0.2).unwrap();
        assert_eq!(speeds(2), [-23., 6.]);
        assert_eq!(speeds(4), [2., -23., 27., 6., -4.]);
        assert_eq!(speeds(6), [14.5, -23., 27., 2., 6., -4., 1.]);
        assert_eq!(
            speeds(8),
            [-10.5, -23., 27., 2., -48., 6., -4., 1., 11., 2., -23.]
        );
    }

    #[test]
    fn preserves_representable_averages_and_rejects_overflow() {
        let m = f64::MAX;
        assert_eq!(
            initial(&[m; 4], Vec3::ZERO, -1.),
            Some(vec![-m, -m, -m, m, m])
        );
        assert_eq!(initial(&[m; 4], Vec3::Y * m, 2.), Some(vec![m; 5]));
        assert!(initial(&[m; 4], Vec3::ZERO, -0.2).is_none());
        assert!(initial(&[m; 4], Vec3::X * m, -1.).is_none());
    }

    #[test]
    fn rejects_invalid_speeds_and_ratios() {
        for n in [0, 1, 3, 5, 7, 9, 10] {
            assert!(initial(&[0.; 10][..n], Vec3::ZERO, -0.2).is_none());
        }
        for bad in [f64::INFINITY, f64::NAN, f64::NEG_INFINITY] {
            assert!(initial(&[0., 1., bad, 3.], Vec3::ZERO, -0.2).is_none());
            assert!(initial(&[1.; 4], Vec3::new(0., 0., bad), -0.2).is_none());
            assert!(initial(&[1.; 4], Vec3::ZERO, bad).is_none());
        }
        assert!(initial(&[1.; 4], Vec3::ZERO, 0.).is_none());
    }
}
