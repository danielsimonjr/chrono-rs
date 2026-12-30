//! Cross-check the matrix and vector APIs against Chrono's ChMatrix33.
use chrono_rs::{basis::Basis3, math::Vec3};

#[test]
fn matches_direction_axes_and_quaternions() {
    let probe = Vec3::new(0.25, -2., 1.5);
    let mut count = 0;
    for line in include_str!("core-basis3.csv").lines() {
        let row: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
        assert_eq!(row.len(), 28);
        let vector = |i: usize| Vec3::new(row[i], row[i + 1], row[i + 2]);
        let d = vector(2);
        let hint = (row[1] == 0.).then(|| vector(5));
        let (basis, direct) = match row[0] as usize {
            0 => (Basis3::from_axis_x(d, hint), d.direction_axes_as_x(hint)),
            1 => (Basis3::from_axis_y(d, hint), d.direction_axes_as_y(hint)),
            2 => (Basis3::from_axis_z(d, hint), d.direction_axes_as_z(hint)),
            _ => unreachable!(),
        };
        assert_eq!(basis.map(Basis3::axes), direct);
        assert_eq!(row[27], 1., "{line}");
        let basis = basis.unwrap();
        count += 1;
        if d.norm_squared() > 0. {
            assert!(
                (basis.axes()[row[0] as usize] - d / d.norm()).norm() < 1e-13,
                "{line}"
            );
        }
        let [x, y, z] = basis.axes();
        assert!((x - vector(8)).norm() < 1e-13);
        assert!((y - vector(11)).norm() < 1e-13);
        assert!((z - vector(14)).norm() < 1e-13);
        assert!((x.cross(y) - z).norm() < 1e-13);
        let q = basis.quaternion();
        assert!((q.w - row[17]).abs() < 1e-13);
        assert!((q.vector() - vector(18)).norm() < 1e-13);
        let parent = basis.transform(probe).unwrap();
        assert!((parent - vector(21)).norm() < 1e-13);
        assert!((basis.inverse_transform(probe).unwrap() - vector(24)).norm() < 1e-13);
        assert!((q.rotate(probe) - parent).norm() < 1e-13);
        assert!((basis.inverse_transform(parent).unwrap() - probe).norm() < 1e-13);
    }
    assert_eq!(count, 57);
}

#[test]
fn fallback_order_and_invalid_inputs() {
    // An X-parallel hint first gets another X, then Y. A surviving tiny
    // normal, in contrast, selects a different frame.
    let standard = [Vec3::X, Vec3::Y, Vec3::Z];
    assert_eq!(Vec3::X.direction_axes_as_x(Some(Vec3::X)), Some(standard));
    assert_eq!(
        Vec3::X.direction_axes_as_x(Some(Vec3::new(1., 0., 1e-150))),
        Some([Vec3::X, Vec3::Z, -Vec3::Y])
    );
    assert_eq!(Vec3::ZERO.direction_axes_as_z(None), Some(standard));
    let primary = Vec3::new(1., 2., 3.);
    let cancelled = Vec3::new(1., 2. + 1e-14, 3.);
    let y = Basis3::from_axis_y(primary, Some(cancelled))
        .unwrap()
        .axes()[1];
    assert!((y - primary / primary.norm()).norm() < 1e-13);
    let diagonal = Vec3::new(1., 1., 1.);
    for hint in [1e30 * diagonal, -1e30 * diagonal] {
        for (i, axes) in [
            diagonal.direction_axes_as_x(Some(hint)),
            diagonal.direction_axes_as_y(Some(hint)),
            diagonal.direction_axes_as_z(Some(hint)),
        ]
        .into_iter()
        .enumerate()
        {
            let actual = axes.unwrap();
            assert!((actual[i] - diagonal / diagonal.norm()).norm() < 1e-13);
            assert!((actual[0].cross(actual[1]) - actual[2]).norm() < 1e-13);
        }
    }
    let basis = Basis3::from_axis_z(primary, None).unwrap();
    for value in [f64::NAN, f64::INFINITY, f64::MAX] {
        let v = Vec3::new(value, value, value);
        assert!(Basis3::from_axis_x(v, None).is_none());
        assert!(Basis3::from_axis_x(Vec3::X, Some(v)).is_none());
        assert!(basis.transform(v).is_none());
        assert!(basis.inverse_transform(v).is_none());
    }
}
