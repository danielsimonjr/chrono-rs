//! Signed rotations and local derivatives from ChFunctionRotationSQUAD.
use chrono_rs::{math::Quat, squad::Squad};

fn curve(id: usize) -> Squad {
    let q = Quat::new;
    let controls = match id {
        0 => vec![Quat::IDENTITY, q(-0.6, 0., 0., 0.8)],
        4 => vec![
            q(0.8, 0.6, 0., 0.),
            q(-0.8, -0.6, 0., 0.),
            q(0.8, 0., 0.6, 0.),
        ],
        _ => vec![
            Quat::IDENTITY,
            q(0.8, 0.6, 0., 0.),
            q(0.5, 0.5, 0.5, -0.5),
            q(-0.6, 0., 0.8, 0.),
            q(0.8, 0., 0., -0.6),
        ],
    };
    let knots = (id == 2).then(|| vec![-2., -1., 0., 2., 3.]);
    Squad::new(controls, knots, id == 3).unwrap()
}

#[test]
fn orientations_and_local_rates_match_chrono() {
    let mut lines = include_str!("core-squad.csv").lines();
    for id in 0..5 {
        let spline = curve(id);
        for _ in 0..12 {
            let row: Vec<f64> = lines
                .next()
                .unwrap()
                .split(',')
                .map(|s| s.parse().unwrap())
                .collect();
            assert_eq!(row.len(), 12);
            assert_eq!(row[0], id as f64);
            let t = row[1];
            let sample = if id == 2 {
                spline.evaluate_with(t, |x| -0.25 + 1.5 * x)
            } else {
                spline.evaluate(t)
            }
            .unwrap();
            let (q, v, a) = (
                sample.rotation,
                sample.angular_velocity,
                sample.angular_acceleration,
            );
            for (i, x) in [q.w, q.x, q.y, q.z, v.x, v.y, v.z, a.x, a.y, a.z]
                .into_iter()
                .enumerate()
            {
                // The second difference amplifies rounding by 1/h^2 = 1e8.
                let tol = match i {
                    0..=3 => 5e-14,
                    4..=6 => 5e-10,
                    _ => 5e-6,
                };
                assert!(
                    (x - row[i + 2]).abs() < tol,
                    "case {id} at {t}, component {i}: {x} vs {}",
                    row[i + 2]
                );
            }
        }
    }
    assert!(lines.next().is_none());
}

#[test]
fn interpolates_controls_and_wraps_closed_curves() {
    let arc = curve(0);
    assert!(arc.orientation(1.).unwrap().w < 0.);
    let open = curve(1);
    assert_eq!(open.orientation(0.5), Some(Quat::new(0.5, 0.5, 0.5, -0.5)));
    let closed = curve(3);
    assert_eq!(closed.orientation(0.25), closed.orientation(2.25));
    assert_ne!(closed.orientation(-0.125), closed.orientation(0.875));
    assert!(
        curve(4)
            .evaluate(0.49995)
            .unwrap()
            .angular_acceleration
            .norm()
            > 1e4
    );
}

#[test]
fn malformed_curves_and_inputs() {
    for q in [
        Quat::new(0., 0., 0., 0.),
        Quat::new(2., 0., 0., 0.),
        Quat::new(f64::NAN, 0., 0., 1.),
    ] {
        assert!(Squad::new(vec![Quat::IDENTITY, q], None, false).is_none());
    }
    assert!(Squad::new(vec![Quat::IDENTITY], None, true).is_none());
    for knots in [
        vec![1.; 2],
        vec![0.],
        vec![0., f64::NAN],
        vec![-f64::MAX, f64::MAX],
    ] {
        assert!(Squad::new(vec![Quat::IDENTITY; 2], Some(knots), false).is_none());
    }
    assert!(curve(2).evaluate(f64::NAN).is_none());
    assert!(curve(1).evaluate_with(0., |_| f64::INFINITY).is_none());
}
