use chrono_rs::{
    geometry::{RoundedBox, RoundedCylinder, Sphere},
    math::Vec3,
};

const BOX: &str = include_str!("rounded-box.json");
const CYL: &str = include_str!("rounded-cylinder.json");

fn close(actual: f64, expected: f64) {
    assert!(
        (actual - expected).abs() <= 5e-15 * expected.abs(),
        "{actual} vs {expected}"
    );
}

fn vector(v: Vec3, row: &[f64]) {
    for (x, &expected) in [v.x, v.y, v.z].into_iter().zip(row) {
        close(x, expected);
    }
}

#[test]
fn compare_all_rounded_volumes_and_gyration_tensors() {
    let rows = include_str!("rounded-solids.csv");
    assert_eq!(rows.lines().count(), 56);
    for line in rows.lines() {
        let row: Vec<f64> = line.split(',').map(|v| v.parse().unwrap()).collect();
        assert_eq!(row.len(), 28);
        let p = if row[0] == 0. {
            let b = RoundedBox::new(Vec3::new(row[1], row[2], row[3]), row[4]).unwrap();
            vector(b.lengths(), &row[1..]);
            assert_eq!(b.sphere_radius(), row[4]);
            vector(b.evaluate(Vec3::new(0.125, 0.75, 1.)).unwrap(), &row[25..]);
            assert_eq!(RoundedBox::from_archive(&b.to_archive()), Some(b));
            b.properties()
        } else {
            let c = RoundedCylinder::new(row[1], row[2], row[4]).unwrap();
            assert_eq!(
                [c.radius(), c.height(), c.sphere_radius()],
                [row[1], row[2], row[4]]
            );
            assert_eq!(RoundedCylinder::from_archive(&c.to_archive()), Some(c));
            // C++ ChRoundedCylinder::Evaluate is a placeholder.
            assert_eq!(&row[25..], &[0.; 3]);
            c.properties()
        };
        close(p.volume, row[5]);
        let Vec3 { x, y, z } = p.gyration;
        for (value, &reference) in [x, 0., 0., 0., y, 0., 0., 0., z]
            .into_iter()
            .zip(&row[6..15])
        {
            close(value, reference);
        }
        vector(p.bounds.min, &row[15..]);
        vector(p.bounds.max, &row[18..]);
        close(p.bounding_radius, row[21]);
        vector(p.center, &row[22..]);
        assert_eq!(
            p.effective_radius,
            row[4].min(row[18]).min(row[19]).min(row[20])
        );
    }
}

#[test]
fn clamp_and_scale_without_materializing_fifth_powers() {
    for r in [1e-90, 1., 1e90] {
        let sphere = Sphere::new(r).unwrap();
        for p in [
            RoundedBox::new(Vec3::new(2. * r, 2. * r, 2. * r), 3. * r)
                .unwrap()
                .properties(),
            RoundedCylinder::new(r, 2. * r, 3. * r)
                .unwrap()
                .properties(),
        ] {
            close(p.volume, sphere.volume());
            close(p.bounding_radius, r);
            close(p.gyration.x, sphere.gyration().x);
            close(p.gyration.y, sphere.gyration().y);
            close(p.gyration.z, sphere.gyration().z);
        }
    }
}

#[test]
fn archives_retain_authored_sweep_and_reject_invalid_dimensions() {
    let b = RoundedBox::from_archive(BOX).unwrap();
    assert_eq!(b.sphere_radius(), 0.5);
    assert_eq!(b.properties().effective_radius, 0.375);
    assert_eq!(
        RoundedCylinder::from_archive(CYL),
        RoundedCylinder::new(0.375, 2., 0.125)
    );
    assert!(RoundedCylinder::from_archive(BOX).is_none());
    assert!(RoundedBox::from_archive(CYL).is_none());
    assert!(RoundedBox::from_archive(&BOX.replace("0.75", "0")).is_none());
    assert!(RoundedCylinder::from_archive(&CYL.replace("0.125", "-1")).is_none());
    assert!(RoundedBox::from_archive(&BOX.replace("ChVolume", "Unknown")).is_none());
    assert!(RoundedCylinder::from_archive(&CYL.replace("0.375", "0.375,\"r\":1")).is_none());
    assert!(b.evaluate(Vec3::new(0., 0., f64::MAX)).is_none());
    for x in [-1., 0., f64::INFINITY, f64::NAN, 1e200, 1e-200] {
        assert!(RoundedBox::new(Vec3::new(x, x, x), 0.).is_none());
        assert!(RoundedCylinder::new(x, x, 0.).is_none());
    }
    for r in [-0.01, f64::NAN, f64::INFINITY] {
        assert!(RoundedBox::new(b.lengths(), r).is_none());
        assert!(RoundedCylinder::new(1., 1., r).is_none());
    }
}
