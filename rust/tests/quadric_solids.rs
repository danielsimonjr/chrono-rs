use chrono_rs::{
    geometry::{Cone, Ellipsoid},
    math::Vec3,
};

fn close(a: f64, b: f64, tol: f64) {
    assert!((a - b).abs() <= tol, "{a} vs {b}");
}
fn xyz(p: Vec3) -> [f64; 3] {
    [p.x, p.y, p.z]
}

#[test]
fn physical_moments_and_chrono_getter_conventions() {
    let cone = Cone::new(1., 4.).unwrap().properties();
    assert_eq!(cone.center, Vec3::new(0., 0., -1.));
    assert_eq!(cone.chrono_barycenter, Vec3::ZERO);
    assert_eq!(cone.gyration, Vec3::new(0.75, 0.75, 0.3));
    assert_eq!(cone.chrono_gyration, Vec3::new(1.75, 1.75, 0.3));

    let rows = include_str!("quadric-solids.csv");
    assert_eq!(rows.lines().count(), 24);
    for line in rows.lines() {
        let r: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
        assert_eq!(r.len(), 38);
        let segments = r[21] as usize;
        let bands = r[22] as usize;
        let (p, calc, mesh) = if r[0] == 0. {
            let cone = Cone::new(r[1], r[2]).unwrap();
            assert_eq!(cone.radius(), r[1]);
            assert_eq!(cone.height(), r[2]);
            let p = cone.properties();
            assert_eq!(p.center, Vec3::new(0., 0., -r[2] * 0.25));
            assert_eq!(p.chrono_barycenter, Vec3::ZERO);
            close(
                p.gyration.x + p.center.z * p.center.z,
                p.chrono_gyration.x,
                1e-15,
            );
            close(
                p.gyration.y + p.center.z * p.center.z,
                p.chrono_gyration.y,
                1e-15,
            );
            assert_eq!(p.gyration.z, p.chrono_gyration.z);
            (p, p.chrono_gyration, cone.mesh(segments).unwrap())
        } else {
            let axes = Vec3::new(r[1], r[2], r[3]);
            let e = Ellipsoid::new(axes).unwrap();
            assert_eq!(e.axes(), axes);
            assert_eq!(e.semiaxes(), axes * 0.5);
            let p = e.properties();
            assert_eq!(p.gyration, p.chrono_gyration * 4.);
            assert_eq!(p.center, Vec3::ZERO);
            (p, p.gyration, e.mesh(segments, bands).unwrap())
        };
        close(p.volume, r[4], 1e-14);
        for (v, start) in [
            (calc, 5), // Corrected getter and static helper agree.
            (calc, 8),
            (p.center, 11),
            (p.bounds.min, 14),
            (p.bounds.max, 17),
        ] {
            for (a, b) in xyz(v).into_iter().zip(&r[start..]) {
                close(a, *b, 1e-14);
            }
        }
        close(p.bounding_radius, r[20], 1e-14);
        assert_eq!(mesh.vertices().len(), r[23] as usize);
        assert_eq!(mesh.faces().len(), r[24] as usize);
        assert!(mesh.is_closed());
        let m = mesh.mass_properties(true, 1.).unwrap();
        close(m.mass, r[25], 5e-13);
        assert!(m.mass > 0. && m.mass < p.volume);
        for (i, v) in xyz(m.center).into_iter().enumerate() {
            close(v, r[26 + i], 5e-13);
            close(v, xyz(p.center)[i], 5e-13);
        }
        for (v, &expected) in m.inertia.as_flattened().iter().zip(&r[29..]) {
            close(*v, expected, 5e-13);
        }
        if segments == 128 {
            close(m.mass / p.volume, 1., 0.002);
            for (i, g) in xyz(p.gyration).into_iter().enumerate() {
                close(m.inertia[i][i] / (m.mass * g), 1., 0.002);
            }
        }
    }
}

#[test]
fn shape_roundtrips_and_rejected_inputs() {
    let cone = include_str!("quadric-cone.json");
    let ellipsoid = include_str!("quadric-ellipsoid.json");
    let c = Cone::from_archive(cone).unwrap();
    let e = Ellipsoid::from_archive(ellipsoid).unwrap();
    assert_eq!(c, Cone::new(0.375, 2.).unwrap());
    assert_eq!(e, Ellipsoid::new(Vec3::new(0.5, 1.125, 2.)).unwrap());
    assert_eq!(Cone::from_archive(&c.to_archive()), Some(c));
    assert_eq!(Ellipsoid::from_archive(&e.to_archive()), Some(e));
    assert!(Cone::from_archive(ellipsoid).is_none());
    assert!(Cone::from_archive(&cone.replace("solid", "wrong")).is_none());
    assert!(Ellipsoid::from_archive(cone).is_none());
    assert!(Cone::from_archive(&cone.replace("0.375", "-1")).is_none());
    // The solids keep requiring positive sizes when read from an archive, as
    // their constructors do; only the collision shapes keep zero sizes.
    assert!(Cone::from_archive(&cone.replace("0.375", "0")).is_none());
    assert!(Ellipsoid::from_archive(&ellipsoid.replace("0.25", "0")).is_none());
    assert!(Ellipsoid::from_archive(&ellipsoid.replace("rad", "axes")).is_none());
    assert!(c.mesh(2).is_none());
    assert!(c.mesh(32769).is_none());
    assert!(e.mesh(3, 1).is_none());
    assert!(e.mesh(usize::MAX, usize::MAX).is_none());
    assert!(e.mesh(256, 130).is_none());
    assert!(c.mesh(3).unwrap().is_closed());
    assert!(e.mesh(3, 2).unwrap().is_closed());
    for x in [0., -1., f64::INFINITY, f64::NAN, 1e-200, 1e200] {
        assert!(Cone::new(x, x).is_none());
        assert!(Ellipsoid::new(Vec3::new(x, x, x)).is_none());
    }
}
