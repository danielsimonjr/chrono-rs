//! Persistent triangle contact order from src/tests/rust/fea-bullet-history.sh.
use chrono_rs::{
    fea::{BulletHistory, Error, Mesh, TriangleContact},
    math::Vec3,
};

const UPPER: [[usize; 3]; 2] = [[0, 1, 2], [1, 7, 2]];
const LOWER: [[usize; 3]; 2] = [[3, 4, 5], [4, 6, 5]];
const RADII: [f64; 2] = [1. / 32., 3. / 32.];
const MU: f64 = 0.5;

fn patches(height: f64) -> Mesh {
    patch_array(&[height])
}

fn patch_array(heights: &[f64]) -> Mesh {
    let mut mesh = Mesh::new(Vec3::ZERO);
    for (k, &height) in heights.iter().enumerate() {
        for point in [
            Vec3::new(0., 0., height),
            Vec3::new(0.25, 0., height),
            Vec3::new(0., 0.25, height),
            Vec3::new(-1., -1., 0.),
            Vec3::new(1.125, -1., 0.),
            Vec3::new(-1., 1.125, 0.),
            Vec3::new(1.125, 1.125, 0.),
            Vec3::new(0.25, 0.25, height),
        ] {
            mesh.add_node(point + Vec3::X * (4. * k as f64), false)
                .unwrap();
        }
    }
    mesh
}

fn query(history: &mut BulletHistory, height: f64) -> Vec<TriangleContact> {
    // Only node IDs and connectivity persist between prescribed frames.
    history
        .surface_contacts(&patches(height), &UPPER, &LOWER, RADII, [0.; 2], MU)
        .unwrap()
}

fn replay<const N: usize>(csv: &str, frames: impl IntoIterator<Item = [f64; N]>) {
    let skin = |faces: [[usize; 3]; 2]| {
        (0..N)
            .flat_map(|k| faces.map(|face| face.map(|node| 8 * k + node)))
            .collect::<Vec<_>>()
    };
    let (upper, lower) = (skin(UPPER), skin(LOWER));
    let mut history = BulletHistory::default();
    let mut rows = csv.lines();
    for (frame, heights) in frames.into_iter().enumerate() {
        let row: Vec<f64> = rows
            .next()
            .unwrap()
            .split(',')
            .map(|x| x.parse().unwrap())
            .collect();
        let mesh = patch_array(&heights);
        let hits = history
            .surface_contacts(&mesh, &upper, &lower, RADII, [0.; 2], MU)
            .unwrap();
        assert_eq!(
            hits.len(),
            4 * heights.iter().filter(|&&h| h == 0.1).count()
        );
        assert_eq!(row[..N], heights);
        assert_eq!(row[N], hits.len() as f64);
        assert_eq!(row.len(), N + 1 + 12 * hits.len());
        for (i, (hit, &expected)) in hits
            .iter()
            .zip(row[N + 1..].as_chunks::<12>().0)
            .enumerate()
        {
            let first = upper.iter().position(|&f| f == hit.first).unwrap();
            let second = lower.iter().position(|&f| f == hit.second).unwrap();
            let (n, a, b) = (hit.normal, hit.point_a, hit.point_b);
            assert_eq!(hit.friction, MU);
            assert_eq!(
                [
                    first as f64,
                    second as f64,
                    hit.distance,
                    n.x,
                    n.y,
                    n.z,
                    a.x,
                    a.y,
                    a.z,
                    b.x,
                    b.y,
                    b.z
                ],
                expected,
                "frame {frame}, contact {i}"
            );
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn repeated_separation_and_return_match_chrono_callback_order() {
    let heights = [0.1, 1., 1., 0.1, 0.1, 1., 1., 1., 0.1];
    replay(include_str!("fea-bullet-history.csv"), heights.map(|h| [h]));
}

#[test]
fn independently_lifted_patches_match_chrono_callback_order() {
    let frames = (0..12).map(|t| {
        std::array::from_fn(|k| {
            if t > 0 && matches!((t + k) % 5, 1 | 2) {
                1.
            } else {
                0.1
            }
        })
    });
    replay::<5>(include_str!("fea-bullet-array.csv"), frames);
}

fn after_return() -> (BulletHistory, Vec<TriangleContact>, Vec<TriangleContact>) {
    let mut history = BulletHistory::default();
    let fresh = query(&mut history, 0.1);
    assert!(query(&mut history, 1.).is_empty());
    assert!(query(&mut history, 1.).is_empty());
    let returned = query(&mut history, 0.1);
    // Identical geometry, with the two 01 contacts now ahead of 00 and 11.
    assert_eq!(returned, [fresh[2], fresh[3], fresh[0], fresh[1]]);
    (history, fresh, returned)
}

#[test]
fn clear_restores_the_original_order() {
    let (mut history, fresh, returned) = after_return();
    assert_eq!(query(&mut history, 0.1), returned);
    history.clear();
    assert_eq!(query(&mut history, 0.1), fresh);
}

#[test]
fn changing_connectivity_rebinds_the_surfaces() {
    let (mut history, fresh, _) = after_return();
    let mesh = patches(0.1);
    // Use the other diagonal of the upper patch, keeping the same face
    // count, vertex IDs, radii and positions.
    let other = [[0, 1, 7], [0, 7, 2]];
    let expected = mesh
        .bullet_surface_contacts(&other, &LOWER, RADII, MU)
        .unwrap();
    assert_eq!(expected.len(), 4);
    assert_eq!(
        history
            .surface_contacts(&mesh, &other, &LOWER, RADII, [0.; 2], MU)
            .unwrap(),
        expected
    );
    assert_eq!(query(&mut history, 0.1), fresh);
}

#[test]
fn changing_sweeps_or_envelopes_rebinds_but_friction_keeps_the_order() {
    let (history, fresh, mut returned) = after_return();
    let mesh = patches(0.1);
    for (radii, envelopes) in [([1. / 16.; 2], [0.; 2]), (RADII, [1. / 256., 0.])] {
        let mut trial = history.clone();
        let expected = mesh
            .bullet_surface_contacts_with_envelopes(&UPPER, &LOWER, radii, envelopes, MU)
            .unwrap();
        assert_eq!(expected.len(), 4);
        assert_eq!(
            trial
                .surface_contacts(&mesh, &UPPER, &LOWER, radii, envelopes, MU)
                .unwrap(),
            expected
        );
        assert_eq!(query(&mut trial, 0.1), fresh);
    }
    let mut original = history;
    for hit in &mut returned {
        hit.friction = 0.25;
    }
    assert_eq!(
        original
            .surface_contacts(&mesh, &UPPER, &LOWER, RADII, [0.; 2], 0.25)
            .unwrap(),
        returned
    );
}

#[test]
fn invalid_queries_leave_the_existing_order_intact() {
    let (mut history, _, returned) = after_return();
    let far = patches(1.);
    let mut reject = |upper: &[[usize; 3]], radii, envelopes, mu, error| {
        assert_eq!(
            history.surface_contacts(&far, upper, &LOWER, radii, envelopes, mu),
            Err(error)
        );
        assert_eq!(query(&mut history, 0.1), returned);
    };
    let invalid = Error::InvalidProjection;
    reject(&[[0, 1, 8]], RADII, [0.; 2], MU, Error::InvalidNode);
    reject(&[[0, 1, 2], [2, 1, 0]], RADII, [0.; 2], MU, invalid);
    reject(&[[0, 1, 3]], RADII, [0.; 2], MU, invalid);
    reject(&UPPER, [0.; 2], [0.; 2], MU, invalid);
    reject(&UPPER, RADII, [0., f64::NAN], MU, invalid);
    reject(&UPPER, RADII, [0.; 2], -0.1, invalid);
}
