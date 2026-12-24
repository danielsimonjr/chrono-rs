use chrono_rs::{geometry::bullet_queries::*, math::Vec3};

#[test]
fn chrono_scalar_queries() {
    let half = Vec3::new(1., 2., 3.);
    let mut masks = 0;
    let mut face_ids = 0;
    let mut count = 0;
    for row in include_str!("bullet-queries.csv").lines() {
        let v: Vec<f64> = row.split(',').map(|s| s.parse().unwrap()).collect();
        assert_eq!(v.len(), 32);
        let xyz = |i| Vec3::new(v[i], v[i + 1], v[i + 2]);
        let (center, dir, h, point, n, tol) = (xyz(0), xyz(3), v[6], xyz(7), xyz(10), v[13]);
        let (q, distance) = project_line(center, dir, point).unwrap();
        assert_eq!(q, xyz(14));
        assert_eq!(distance, v[17]);
        let b = point_box(half, center).unwrap();
        assert_eq!(b.point, xyz(18));
        assert_eq!(b.mask, v[21] as u8);
        assert_eq!(b.inside, v[22] == 1.);
        assert_eq!(b.face, v[23] as i8);
        masks |= 1 << b.mask;
        face_ids |= 1 << (b.face + 3);
        assert_eq!(
            line_plane(center, dir, point, n, tol).unwrap(),
            (v[24] == 1.).then_some(v[25])
        );
        let interval = |i: usize| (v[i] == 1.).then_some([v[i + 1], v[i + 2]]);
        assert_eq!(
            segment_box(half, center, dir, h, tol).unwrap(),
            interval(26)
        );
        assert_eq!(
            segment_cylinder((center, dir, h), (point, n, 1.), 0.5, tol).unwrap(),
            interval(29)
        );
        count += 1;
    }
    assert_eq!((count, masks, face_ids), (72, 255, 0b1110111));
}

#[test]
fn distinguish_misses_tangency_and_invalid_input() {
    let (o, x, y, z) = (Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z);
    let cylinder = (o, z, 1.);
    let hit = |p| segment_cylinder((p, x, 1.), cylinder, 0.5, 1e-5);
    assert_eq!(hit(y), Ok(None));
    assert_eq!(hit(y * 0.5), Ok(Some([0., 0.])));
    assert_eq!(hit(z), Ok(Some([-0.5, 0.5])));
    assert_eq!(hit(z * 1.01), Ok(None));
    assert!(hit(z * f64::MAX).is_err());
    assert!(point_box(x, o).is_err());
    assert!(project_line(x, y * 2., z).is_err());
    assert!(line_plane(o, x, y, z, 0.).is_err());
    assert!(segment_box(x + y + z, o, x, -1., 1e-5).is_err());
    assert!(segment_cylinder((o, x, 1.), cylinder, 0., 1e-5).is_err());
}
