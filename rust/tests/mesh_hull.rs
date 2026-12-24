//! ChCollisionShapeConvexHull::Read and ChBodyEasyConvexHull comparison.
use chrono_rs::{math::Vec3, surface::HullPoints};
use std::fmt::Write;

fn vector(row: &[f64]) -> Vec3 {
    Vec3::new(row[0], row[1], row[2])
}

#[test]
fn chrono_solids_and_vehicle_hulls() {
    let rows: Vec<Vec<f64>> = include_str!("mesh-hull.csv")
        .lines()
        .map(|line| line.split(',').map(|s| s.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 46);
    let mut text = String::from("# solids and machine parts\r\n");
    for row in &rows {
        text.push_str("hull\r\n");
        for [x, y, z] in row[3..3 + 3 * row[2] as usize].as_chunks::<3>().0 {
            writeln!(text, "{x} {y} {z}").unwrap();
        }
    }
    let clouds = HullPoints::read(&text).unwrap();
    assert_eq!(clouds.len(), rows.len());
    let mut counts = [0usize; 4];
    for (cloud, row) in clouds.into_iter().zip(rows) {
        let [dataset, id, n] = [row[0], row[1], row[2]].map(|x| x as usize);
        assert_eq!(id, counts[dataset]);
        counts[dataset] += 1;
        let (points, data) = row[3..].split_at(3 * n);
        assert_eq!(cloud.points().len(), n);
        for (i, &v) in cloud.points().iter().enumerate() {
            assert_eq!(v, vector(&points[i * 3..]));
        }
        let bounds = cloud.bounds();
        assert_eq!(bounds.min, vector(data));
        assert_eq!(bounds.max, vector(&data[3..]));
        for (i, d) in [Vec3::X, -Vec3::Y, Vec3::Z, Vec3::new(2., -3., 5.)]
            .into_iter()
            .enumerate()
        {
            assert_eq!(cloud.support(d), Some(data[6 + i] as usize));
        }
        let hull = cloud.triangulate().unwrap();
        assert!(hull.mesh().is_closed());
        assert_eq!(hull.mesh().faces().len() + 4, hull.source_ids().len() * 2);
        for (&v, &i) in hull.mesh().vertices().iter().zip(hull.source_ids()) {
            assert_eq!(v, hull.cloud().points()[i]);
        }
        for &v in hull.cloud().points() {
            assert_eq!(hull.contains(v, 0.), Some(true));
        }
        assert_eq!(hull.contains(bounds.max + Vec3::X, 0.), Some(false));
        let props = hull.mass_properties(2.).unwrap();
        let c = props.center;
        assert_eq!(hull.contains(c, 0.), Some(true));
        if dataset == 0 {
            assert_eq!(hull.source_ids().len(), [4, 8, 6, 8, 6][id]);
            assert_eq!(data.len(), 23);
            let values = [props.mass, c.x, c.y, c.z]
                .into_iter()
                .chain(props.inertia.into_iter().flatten());
            for (a, b) in values.zip(&data[10..]) {
                assert!((a - b).abs() < 1e-11, "solid {id}: {a} vs {b}");
            }
        }
    }
    assert_eq!(counts, [5, 4, 4, 33]);
}

#[test]
fn large_origin_contact_tolerance_and_rejected_inputs() {
    let origin = Vec3::new(1e8, -2e8, 3e8);
    let cloud = HullPoints::new(vec![
        origin,
        origin + Vec3::X,
        origin + Vec3::Y,
        origin + Vec3::Z,
        origin,
    ])
    .unwrap();
    assert_eq!(cloud.support(Vec3::ZERO), None);
    let hull = cloud.triangulate().unwrap();
    assert_eq!(hull.source_ids(), [0, 1, 2, 3]);
    assert_eq!(hull.mass_properties(6.).unwrap().mass, 1.);
    assert!(hull.mass_properties(0.).is_none());
    assert_eq!(hull.contains(origin - Vec3::X * 0.125, 0.125), Some(true));
    assert_eq!(hull.contains(origin - Vec3::X * 0.125, 0.12), Some(false));
    assert_eq!(hull.contains(origin, -1.), None);
    assert!(HullPoints::read("# empty\nhull\nhull").unwrap().is_empty());
    // ChCollisionShapeConvexHull::Read separates at any line that starts with
    // "hull", such as the hull_0 of ChConvexDecomposition.
    let clouds = HullPoints::read("hull_0\n1 2 3\n\nhull_1\n4 5 6\n7 8 9\n").unwrap();
    assert_eq!(
        clouds.iter().map(|c| c.points().len()).collect::<Vec<_>>(),
        [1, 2]
    );
    for text in ["a b c", "1 2 3 4", "0 1", "1 NaN 2"] {
        assert!(HullPoints::read(text).is_none());
    }
    assert!(HullPoints::new(vec![origin; 4097]).is_none());
    assert!(
        HullPoints::new(vec![Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::X + Vec3::Y])
            .unwrap()
            .triangulate()
            .is_none()
    );
}
