use chrono_rs::{
    geometry::{primitive_ray, Capsule, Cuboid, Cylinder, RayPrimitive},
    math::{Frame, Quat, Vec3},
};

#[test]
fn chrono_primitive_rays() {
    let mut counts = [0; 4];
    let mut rows = 0;
    for line in include_str!("primitive-ray.csv").lines() {
        let v: Vec<f64> = line.split(',').map(|s| s.parse().unwrap()).collect();
        assert_eq!(v.len(), 26);
        let kind = v[0] as usize;
        let shape = match kind {
            0 => RayPrimitive::Sphere(0.25),
            1 => RayPrimitive::Box(Cuboid::new(Vec3::new(0.5, 0.375, 0.625)).unwrap(), v[3]),
            2 => RayPrimitive::Capsule(Capsule::new(0.25, 0.375).unwrap()),
            3 => RayPrimitive::Cylinder(Cylinder::new(0.25, 0.625).unwrap(), v[3]),
            _ => unreachable!(),
        };
        let xyz = |i| Vec3::new(v[i], v[i + 1], v[i + 2]);
        let frame = Frame::new(xyz(4), Quat::new(v[7], v[8], v[9], v[10]));
        let hit = primitive_ray(xyz(12), xyz(15), frame, shape, v[2]).unwrap();
        rows += 1;
        assert_eq!(hit.is_some(), v[18] == 1., "row {rows}");
        if let Some(hit) = hit {
            counts[kind] += 1;
            assert_eq!(hit.fraction, v[19], "row {rows}");
            assert!((hit.point - xyz(20)).norm() < 1e-14, "point row {rows}");
            assert!((hit.normal - xyz(23)).norm() < 1e-14, "normal row {rows}");
        }
    }
    assert_eq!((rows, counts), (528, [106, 93, 106, 106]));
}

#[test]
fn scalar_limits() {
    let sphere = RayPrimitive::Sphere(0.25);
    let cast = |a, b, e| primitive_ray(a, b, Frame::IDENTITY, sphere, e);
    assert!(cast(Vec3::X, Vec3::X, 0.).is_err());
    assert!(cast(Vec3::X, Vec3::ZERO, -1.).is_err());
    assert!(cast(Vec3::X * f64::MAX, Vec3::ZERO, 0.).is_err());
    assert!(cast(Vec3::ZERO, Vec3::X, 0.).unwrap().is_none());
    assert!(cast(Vec3::X, Vec3::X * 0.25, 0.).unwrap().is_none());
    let hit = cast(Vec3::X, -Vec3::X, 0.125).unwrap().unwrap();
    assert_eq!(hit.fraction, 0.3125);
    assert_eq!(hit.normal, Vec3::X);
    assert_eq!(hit.point, Vec3::X * 0.25);
}
