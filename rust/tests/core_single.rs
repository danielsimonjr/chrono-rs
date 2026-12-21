use chrono_rs::math::{Mat3f, Quat, Quatf, Vec3, Vec3f};

#[test]
fn single_precision_matches_chrono_operations() {
    let cases = include_str!("core-single.csv").lines();
    assert_eq!(cases.clone().count(), 64);
    let b = Vec3f([0.25, -2.125, 0.75]);
    let p = Quatf([-0.5, 0.5, 0.5, 0.5]);
    for line in cases {
        let r: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
        let a = Vec3f::from(Vec3::new(r[1], r[2], r[3]));
        let mut q = Quatf::from(Quat::new(r[4], r[5], r[6], r[7]));
        assert_eq!(Vec3f::from(Vec3::from(a)), a);
        assert_eq!(Quatf::from(Quat::from(q)), q);
        let mut out = a.0.to_vec();
        out.extend(q.0);
        out.extend((a + b).0);
        out.extend((a - b).0);
        out.extend(a.cross(b).0);
        out.push(a.dot(b));
        let mut axis = a;
        out.push(u8::from(axis.normalize()) as f32);
        out.extend(axis.0);
        out.push(u8::from(q.normalize()) as f32);
        out.extend(q.0);
        out.extend((q * p).0);
        out.extend(q.rotate(b).0);
        out.extend(q.rotate_back(b).0);
        let m = Mat3f::from(q);
        out.extend(m.0.into_iter().flatten());
        out.extend((m * b).0);
        assert_eq!(out.len() + 8, r.len());
        for (i, (&got, &expected)) in out.iter().zip(&r[8..]).enumerate() {
            assert_eq!(f64::from(got), expected, "case {} result {i}", r[0]);
        }
    }
}
