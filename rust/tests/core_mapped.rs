use chrono_rs::math::{Quat, Vec2, Vec3};

#[test]
fn borrowed_components_follow_chrono_eigen_views() {
    let mut count = 0;
    for row in include_str!("core-mapped.csv").lines() {
        let r: Vec<f64> = row.split(',').map(|s| s.parse().unwrap()).collect();
        assert_eq!(r.len(), 49);
        let mut data = r[1..17].to_vec();
        let (planar, rest) = data.split_at_mut(2);
        let (vectors, quats) = rest.split_at_mut(6);
        let (first, second) = vectors.split_at_mut(3);
        let (left, right) = quats.split_at_mut(4);
        let mut p = Vec2::map(planar, 0).unwrap();
        let mut v = Vec3::map(first, 0).unwrap();
        let mut u = Vec3::map(second, 0).unwrap();
        let mut q = Quat::map(left, 0).unwrap();
        let mut b = Quat::map(right, 0).unwrap();
        v.data_mut()[2] = p.data()[1];
        q.data_mut()[0] = p.data()[0];
        v.set(v.get() + u.get() * 0.125);
        q.set(q.get() - b.get() * 0.0625);
        let mut actual = v.data().to_vec();
        actual.extend(q.data());
        actual.push(v.get().dot(u.get()));
        actual.push(q.get().dot(b.get()));
        u.set(v.get().cross(u.get()));
        b.set(q.get() * b.get());
        actual.extend(u.data());
        actual.extend(b.data());
        q.set(q.get().normalized());
        v.set(v.get().normalized());
        p.set(p.get().normalized());
        actual.extend(p.data());
        actual.extend(v.data());
        actual.extend(q.data());
        let [_, x, y, z] = *q.data();
        u.set(Vec3::from([x, y, z]) + v.get());
        b.set(q.get() * -0.5);
        actual.extend(u.data());
        actual.extend(b.data());
        assert_eq!(actual.len(), r.len() - 17);
        for (i, (&a, &expected)) in actual.iter().zip(&r[17..]).enumerate() {
            assert!(
                (a - expected).abs() < 2e-14,
                "row {count} output {i}: {a} vs {expected}"
            );
        }
        assert_eq!(&data[12..], &actual[28..]);
        count += 1;
    }
    assert_eq!(count, 48);
}

#[test]
fn checked_windows_preserve_neighbours_and_evaluate_before_assignment() {
    let mut data = [9., 1., 2., 3., 4., 8.];
    assert!(Quat::map(&mut data, 3).is_none());
    assert!(Vec3::map(&mut data, usize::MAX).is_none());
    assert!(Vec2::map(&mut [], 0).is_none());
    let src = Vec3::map(&mut data, 1).unwrap().get();
    Vec3::map(&mut data, 2).unwrap().set(src);
    assert_eq!(data, [9., 1., 1., 2., 3., 8.]);
}
