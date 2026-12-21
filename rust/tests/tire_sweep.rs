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
    for method in METHODS {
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
