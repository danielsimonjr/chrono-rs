use chrono_rs::math::{
    Coordsys, Coordsysf, Framef, IntVector, Vec2, Vec2b, Vec2f, Vec2i, Vec3b, Vec3f, Vec3i, Wrenchf,
};

#[test]
fn float_frames_follow_chrono_with_force_arms() {
    let mut count = 0;
    for line in include_str!("core-single-frames.csv").lines() {
        let r: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
        assert_eq!(r.len(), 113);
        let v = |i: usize| Vec3f(std::array::from_fn(|j| r[i + j] as f32));
        let frame = |i: usize| Framef::from_components(std::array::from_fn(|j| r[i + j] as f32));
        let a: Coordsysf = frame(1);
        let b = frame(8);
        assert_eq!(Framef::from(Coordsys::from(a)), a);
        let w = Wrenchf {
            force: v(15),
            torque: v(18),
        };
        let ints: Vec3i = IntVector([r[24] as i32, r[25] as i32, r[26] as i32]);
        let pair: Vec2i = IntVector([r[27] as i32, r[28] as i32]);
        let mask3: Vec3b = ints.mask();
        let mask2: Vec2b = pair.mask();
        for (i, flag) in mask3.into_iter().chain(mask2).enumerate() {
            assert_eq!(flag, r[29 + i] != 0.);
        }
        let scaled = r[23] * ints;
        assert_eq!([scaled.x, scaled.y, scaled.z], r[34..37]);
        let mut p = Vec2f::from(Vec2::new(r[21], r[22]));
        let q = Vec2f([0.3, -0.875]);
        assert_eq!(Vec2f::from(Vec2::from(p)), p);
        let mut values = Vec::new();
        for x in [p, p + q, p - q, p * q] {
            values.extend(x.0);
        }
        values.extend([p.dot(q), u8::from(p.normalize()) as f32]);
        values.extend(p.0);
        for f in [a * b, a.inverse_transform_coordsys(b), a.inverse(), a * b] {
            values.extend(f.components());
        }
        for v in [
            a.transform_point(w.force),
            a.inverse_transform_point(w.force),
            a.transform_direction(w.force),
            a.inverse_transform_direction(w.force),
        ] {
            values.extend(v.0);
        }
        for result in [a.transform_wrench(w), a.inverse_transform_wrench(w)].repeat(2) {
            values.extend(result.force.0);
            values.extend(result.torque.0);
        }
        assert_eq!(values.len(), r.len() - 37);
        for (i, &value) in values.iter().enumerate() {
            assert_eq!(f64::from(value), r[i + 37], "row {count} column {}", i + 37);
        }
        count += 1;
    }
    assert_eq!(count, 48);
}
