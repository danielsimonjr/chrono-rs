//! ChTire::DiscTerrainCollision on a ramp followed by a sharp drop.
use chrono_rs::{
    math::Vec3,
    terrain::{DiscError, DiscMethod, Terrain},
};

const METHODS: [DiscMethod; 3] = [
    DiscMethod::Single,
    DiscMethod::FourPoints,
    DiscMethod::Envelope,
];

#[test]
fn swept_disc_depth_and_patch_across_surface_changes() {
    let mut road = Terrain::flat(0., 0.75).unwrap();
    road.add_heightfield(
        Vec3::ZERO,
        1.,
        2.,
        3,
        vec![0., 0.125, 0.125, 0., 0.125, 0.125],
        0.375,
    )
    .unwrap();
    let mut hits = [0; 3];
    let mut samples = [0; 3];
    for (i, line) in include_str!("tire-sweep.csv").lines().enumerate() {
        let row: Vec<f64> = line.split(',').map(|v| v.parse().unwrap()).collect();
        assert_eq!(row.len(), 21);
        let method = row[0] as usize;
        samples[method] += 1;
        let vector = |k: usize| Vec3::new(row[k], row[k + 1], row[k + 2]);
        let hit = road
            .disc_contact(vector(1), vector(4), row[7], row[8], METHODS[method])
            .unwrap();
        assert_eq!(hit.is_some(), row[9] == 1., "row {i}");
        if let Some(patch) = hit {
            hits[method] += 1;
            assert!(
                (patch.depth - row[10]).abs() < 1e-12,
                "row {i}, {patch:?} vs {row:?}"
            );
            assert_eq!(patch.friction, row[11]);
            assert!((patch.point - vector(12)).norm() < 1e-12, "row {i}");
            assert!((patch.normal - vector(15)).norm() < 1e-12, "row {i}");
            assert!((patch.forward - vector(18)).norm() < 1e-12, "row {i}");
            assert!(patch.normal.dot(patch.forward).abs() < 1e-14);
        }
    }
    assert_eq!(samples, [171; 3]);
    assert_eq!(hits, [83, 85, 117]);
}

#[test]
fn invalid_disc_inputs_and_empty_contacts_are_distinct() {
    let road = Terrain::default();
    let excess = Terrain::flat(0., f64::MAX).unwrap();
    for method in METHODS {
        assert_eq!(
            excess
                .disc_contact(Vec3::Z * 0.45, Vec3::Y, 0.5, 0.1, method)
                .unwrap_err(),
            DiscError::InvalidSample
        );
        let query = |center, axis, r, w| road.disc_contact(center, axis, r, w, method);
        for (axis, r, w) in [
            (Vec3::ZERO, 1., 0.2),
            (Vec3::Y * 2., 1., 0.2),
            (Vec3::Y, 0., 0.2),
            (Vec3::Y, 1., f64::NAN),
        ] {
            assert_eq!(query(Vec3::Z, axis, r, w), Err(DiscError::InvalidInput));
        }
        for center in [Vec3::ZERO, Vec3::Z, Vec3::Z * 2.] {
            assert_eq!(query(center, Vec3::Y, 1., 0.2), Ok(None));
        }
        assert_eq!(query(Vec3::Z, Vec3::Z, 2., 0.2), Ok(None));
    }
}

#[test]
fn envelope_excludes_rounded_off_disc_endpoint() {
    use chrono_rs::math::{Frame, Quat};
    let mut road = Terrain::flat(-1., 0.8).unwrap();
    road.add_patch(
        Frame::new(Vec3::new(0.221, 0., 0.22), Quat::IDENTITY),
        0.001,
        1.,
        0.8,
    )
    .unwrap();
    let mut rows = include_str!("tire-edge.csv").lines();
    for radius in [0.221, 0.25] {
        let r: Vec<f64> = rows
            .next()
            .unwrap()
            .split(',')
            .map(|v| v.parse().unwrap())
            .collect();
        assert_eq!(r.len(), 5);
        assert_eq!(r[1], radius);
        let hit = road
            .disc_contact(
                Vec3::new(r[0], 0., 0.21),
                Vec3::Y,
                radius,
                0.1,
                DiscMethod::Envelope,
            )
            .unwrap();
        assert_eq!(hit.is_some(), r[2] == 1.);
        if let Some(hit) = hit {
            assert!((hit.depth - r[3]).abs() < 1e-14);
            assert_eq!(hit.friction, r[4]);
        }
    }
    assert!(rows.next().is_none());
    assert_eq!(road.sample(0., 0.).unwrap().friction, 0.8);
}

#[test]
fn disc_queries_start_below_an_overhead_mesh() {
    use chrono_rs::{math::Frame, surface::TriangleMesh};
    let mut road = Terrain::flat(0., 0.8).unwrap();
    let roof = TriangleMesh::from_obj("v -2 -2 2\nv 2 -2 2\nv 0 2 2\nf 1 2 3\n").unwrap();
    road.add_mesh_patch(Frame::IDENTITY, roof, 0., 0.3).unwrap();
    // A top-down sample sees the roof, but all ChTire rays start below it.
    assert_eq!(road.sample(0., 0.).unwrap().friction, 0.3);
    // ChTire::DiscTerrainCollision on the mesh above in a RigidTerrain
    // with the default horizontal fallback (NSC, Bullet).
    let depths = [0.1, 0.096_940_332_196_472_1, 0.099_967_611_353_915_69];
    for (method, depth) in METHODS.into_iter().zip(depths) {
        let contact = road
            .disc_contact(Vec3::Z * 0.4, Vec3::Y, 0.5, 0.2, method)
            .unwrap()
            .unwrap();
        assert_eq!(contact.friction, f64::from(0.8_f32));
        assert_eq!(contact.point, Vec3::ZERO);
        assert!((contact.depth - depth).abs() < 1e-12);
    }
}
