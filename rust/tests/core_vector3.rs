//! Component ordering and polar conventions of src/chrono/core/ChVector3.h.
use chrono_rs::math::Vec3;

#[test]
fn component_arithmetic_and_orientation_match_chrono() {
    for line in include_str!("core-vector3.csv").lines() {
        let row: Vec<f64> = line.split(',').map(|s| s.parse().unwrap()).collect();
        let a = Vec3::new(row[0], row[1], row[2]);
        let b = Vec3::new(row[3], row[4], row[5]);
        let s = row[6];
        let mut out = Vec::new();
        for v in [
            a + b,
            a - b,
            a.component_mul(b),
            a.component_div(b),
            -a,
            a * s,
            a / s,
            a.min(b),
            a.max(b),
            a.cross(b),
        ] {
            out.extend([v.x, v.y, v.z]);
        }
        let mut unit = a;
        out.extend([
            a.dot(b),
            a.norm(),
            a.norm_squared(),
            a.norm_inf(),
            f64::from(unit.normalize()),
        ]);
        for v in [unit, a.chrono_orthogonal(), a.with_length(s), a.abs()] {
            out.extend([v.x, v.y, v.z]);
        }
        out.push(a.chrono_max_component() as f64);
        out.extend(
            [
                a == Vec3::ZERO,
                a == b,
                a.equals_within(b, s.abs()),
                a.all_lt(b),
                a.all_le(b),
                b.all_lt(a),
                b.all_le(a),
            ]
            .map(f64::from),
        );
        out.extend([unit.angle_yz(), unit.polar_angle(), a.angle_rx()]);
        let p = Vec3::from_polar(s, b.y);
        out.extend([p.x, p.y, p.z]);
        assert_eq!(out.len() + 7, row.len());
        for (i, (x, &y)) in out.into_iter().zip(&row[7..]).enumerate() {
            assert!(
                (x - y).abs() <= 4e-15 * y.abs().max(1.),
                "{a:?} field {i} {x} vs {y}"
            );
        }
    }
}

#[test]
fn signed_y_tie_break_and_unsigned_azimuth() {
    let mut v = Vec3::splat(1.);
    v[1] = -5.;
    assert_eq!(v.norm_inf(), 5.);
    assert_eq!(v.chrono_max_component(), 2);
    assert!(!v.equals_within(Vec3::splat(1.), 6.));
    assert_eq!(v.angle_rx(), Vec3::new(0., -5., -1.).angle_rx());
    assert_eq!(Vec3::X.angle_rx(), 0.);
    assert_eq!(Vec3::ZERO.chrono_orthogonal(), Vec3::X);
    let mut large = Vec3::splat(f64::MAX);
    assert!(large.normalize());
    assert!((large.norm() - 1.).abs() < 1e-15);
}
