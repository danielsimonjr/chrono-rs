//! Two moving connected patches, plus deterministic seam and ambiguity cases.
use chrono_rs::{
    geometry::{CollisionMesh, RotatingMeshImpact, RotationSweepError},
    math::{Frame, Quat, Vec3},
    surface::TriangleMesh,
};
use std::f64::consts::TAU;

const O: Vec3 = Vec3::ZERO;
const X: Vec3 = Vec3::X;
const Y: Vec3 = Vec3::Y;
const Z: Vec3 = Vec3::Z;
const I: Frame = Frame::IDENTITY;

fn mesh(vertices: Vec<Vec3>, faces: Vec<[usize; 3]>) -> CollisionMesh {
    CollisionMesh::new(TriangleMesh::new(vertices, faces).unwrap()).unwrap()
}

#[test]
fn moving_nonplanar_patches_match_exhaustive_chrono_search() {
    let mut hits = 0;
    let mut misses = 0;
    let mut peak = 0_f64;
    for (i, line) in include_str!("rotating-mesh-sweep.csv").lines().enumerate() {
        let v: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
        assert_eq!(v.len(), 55);
        let p = |k: usize| Vec3::new(v[k], v[k + 1], v[k + 2]);
        let patch = |k| {
            mesh(
                vec![p(k), p(k + 3), p(k + 6), p(k + 9)],
                vec![[0, 1, 2], [1, 3, 2]],
            )
        };
        let pose = |k: usize| Frame::new(p(k), Quat::new(v[k + 3], v[k + 4], v[k + 5], v[k + 6]));
        let shapes = [patch(0), patch(12)];
        for (a, b) in [(0, 1), (1, 0)] {
            let hit = shapes[a]
                .sweep_rotation(
                    &shapes[b],
                    [pose(24 + 7 * a), pose(24 + 7 * b)],
                    [p(38 + 3 * a), p(38 + 3 * b)],
                    [p(44 + 3 * a), p(44 + 3 * b)],
                    [v[50 + a], v[50 + b]],
                    1e-10,
                )
                .unwrap_or_else(|err| panic!("trial {i}: {err:?}"));
            if v[52] < 0. {
                assert_eq!(hit, None);
                misses += 1;
            } else {
                let RotatingMeshImpact {
                    lower,
                    upper,
                    faces,
                } = hit.unwrap();
                assert_eq!(faces, [v[53 + a] as usize, v[53 + b] as usize], "trial {i}");
                assert!(0. <= lower && lower <= upper && upper <= 1. && upper - lower <= 1e-10);
                assert!(
                    lower <= v[52] + 1e-13 && upper >= v[52] - 1e-13,
                    "trial {i}: {hit:?} vs {}",
                    v[52]
                );
                hits += 1;
                peak = peak.max((upper - v[52]).abs());
            }
        }
    }
    assert_eq!((hits, misses), (178, 14));
    eprintln!("Peak upper time error {peak:e}");
}

#[test]
fn shared_vertex_visits_a_wall_between_identical_endpoint_poses() {
    let wall = mesh(
        vec![-4. * Y - 4. * Z, 4. * Y - 4. * Z, 4. * Z],
        vec![[0, 1, 2]],
    );
    let blade = mesh(
        vec![X, 0.5 * X + 0.25 * Z, 0.5 * X - 0.25 * Z, 0.5 * X],
        vec![[0, 1, 3], [0, 3, 2]],
    );
    let angle = TAU * 16.;
    let depth = 1. / 65536.;
    let frame = Frame::new((1.125 - depth) * X, Quat::IDENTITY);
    let expected = (depth - 1_f64).acos() / angle;
    let radii = [0.0625; 2];
    let forward = |tolerance| {
        wall.sweep_rotation(&blade, [I, frame], [O; 2], [O, angle * Z], radii, tolerance)
    };
    let reverse = blade.sweep_rotation(&wall, [frame, I], [O; 2], [angle * Z, O], radii, 1e-9);
    for result in [forward(1e-9), reverse] {
        let hit = result.unwrap().unwrap();
        assert_eq!(hit.faces, [0, 0]);
        assert!(hit.lower <= expected && expected <= hit.upper && hit.upper - hit.lower <= 1e-9);
    }
    assert_eq!(forward(1e-20), Err(RotationSweepError::NonConvergence));
    assert_eq!(forward(0.), Err(RotationSweepError::InvalidInput));
    assert_eq!(
        wall.sweep_rotation(&blade, [I, frame], [O; 2], [O; 2], radii, 1e-9),
        Ok(None)
    );
}

#[test]
fn simultaneous_contacts_use_original_ids_and_preserve_translation() {
    let a = mesh(
        vec![O, X, Y, 4. * X, 5. * X, 4. * X + Y],
        vec![[0, 1, 2], [3, 4, 5]],
    );
    let b = mesh(
        vec![O, X + Z, Y + Z, 4. * X, 5. * X + Z, 4. * X + Y + Z],
        vec![[3, 4, 5], [0, 1, 2]],
    );
    let raised = Frame::new(Z, Quat::IDENTITY);
    for spin in [O, TAU * Z] {
        for result in [
            a.sweep_rotation(&b, [I, raised], [O, -Z], [spin; 2], [0.125; 2], 1e-9),
            b.sweep_rotation(&a, [raised, I], [-Z, O], [spin; 2], [0.125; 2], 1e-9),
        ] {
            let hit = result.unwrap().unwrap();
            assert_eq!(hit.faces, [0, 1]);
            assert!(hit.lower <= 0.75 && hit.upper >= 0.75 && hit.upper - hit.lower <= 1e-9);
            if spin == O {
                assert_eq!(hit.upper, hit.lower);
            }
        }
    }
    let hit = a
        .sweep_rotation(&b, [I; 2], [O; 2], [Y, Z], [0.125; 2], 1e-9)
        .unwrap()
        .unwrap();
    assert_eq!(
        hit,
        RotatingMeshImpact {
            lower: 0.,
            upper: 0.,
            faces: [0, 1]
        }
    );
}

#[test]
fn coincident_orbits_and_sparse_axial_bands_are_not_contacts() {
    // Identical circular paths, but opposite phases. Swept boxes overlap.
    let patch = mesh(
        vec![X, 2. * X, X + Z, 2. * X + Z],
        vec![[0, 1, 2], [1, 3, 2]],
    );
    let half = Frame::new(O, Quat::new(0., 0., 0., 1.));
    assert_eq!(
        patch.sweep_rotation(&patch, [I, half], [O; 2], [TAU * Z; 2], [0.125; 2], 1e-9),
        Ok(None)
    );
    // 25 million spatial pairs. Rotation about Z cannot span the empty
    // axial bands, even though spheres around the body origins overlap.
    let bands = mesh(
        (0..5000)
            .flat_map(|i| [X, 2. * X, X + Y].map(|p| p + 4. * f64::from(i) * Z))
            .collect(),
        (0..5000).map(|i| [3 * i, 3 * i + 1, 3 * i + 2]).collect(),
    );
    let offset = Frame::new(2. * Z, Quat::IDENTITY);
    let query =
        |spin| bands.sweep_rotation(&bands, [I, offset], [O; 2], [spin, -spin], [0.125; 2], 1e-9);
    assert_eq!(query(TAU * Z), Ok(None));
    assert_eq!(query(1e7 * Z), Err(RotationSweepError::InvalidInput));
}

#[test]
fn unresolved_pass_cannot_return_a_later_provisional_hit() {
    // The second tip narrowly misses at half turn-time, inside numerical
    // slack. It must not silently lose to the first blade's later hit.
    let wall = mesh(
        vec![-4. * Y - 4. * Z, 4. * Y - 4. * Z, 4. * Z],
        vec![[0, 1, 2]],
    );
    let trial = |first: Vec3, include_second: bool| {
        let mut faces = vec![[0, 1, 2]];
        if include_second {
            faces.push([3, 4, 5]);
        }
        let blades = mesh(
            vec![
                first,
                0.5 * X + 0.25 * Z,
                0.5 * X - 0.25 * Z,
                Y,
                0.5 * Y + 0.25 * Z,
                0.5 * Y - 0.25 * Z,
            ],
            faces,
        );
        let f = Frame::new((1.125 + 1e-14) * X, Quat::IDENTITY);
        wall.sweep_rotation(
            &blades,
            [I, f],
            [O; 2],
            [O, 0.5 * TAU * Z],
            [0., 0.125],
            1e-9,
        )
    };
    assert!(trial(1.25 * X, false).unwrap().unwrap().lower > 0.5);
    assert_eq!(
        trial(1.25 * X, true),
        Err(RotationSweepError::NonConvergence)
    );
    assert_eq!(
        trial(-1.25 * X, true),
        Ok(Some(RotatingMeshImpact {
            lower: 0.,
            upper: 0.,
            faces: [0, 0]
        }))
    );
}
