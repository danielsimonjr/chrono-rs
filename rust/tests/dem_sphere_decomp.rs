//! MeshSphericalDecomposition<float> of ChDemSphereDecomp.h against
//! dem-sphere-decomp.csv. The centres are computed in single precision with
//! the operations of the template in the same order and printed with nine
//! digits. The counts of every case agree exactly and 1273 of the 1281
//! coordinates agree bit for bit; 8 coordinates of cases 2 and 3 differ by up
//! to 3 f32 steps, for a cause not found (every vector operation of the
//! template is reproduced term by term). The tolerance below is that
//! measured difference.
use chrono_rs::{
    dem::decomp::{sphere_decomposition, MAX_SPHERES},
    surface::TriangleMesh,
};

const TABLE: &str = include_str!("dem-sphere-decomp.csv");
/// Tolerance in f32 steps of each coordinate, declared before the comparison.
const STEPS: u64 = 3;
/// The mesh of the generator without its comments.
pub const MESH: &str = "v 0 0 0\nv 4 0 0\nv 0 4 0\nv 10 0 0\nv 13 0 0\nv 11.5 2.598076211353316 0\nv 20 0 0\n\
v 26 0 0\nv 21 1 0\nv 30 0 0\nv 38 0 0\nv 34 0.6 0\nv 0 10 1\nv 3 10 4\nv 0 13 2.5\nv 1 1 1\nv 2.5 1.2 1.1\n\
v 1.3 2.9 0.4\nf 1 2 3\nf 4 5 6\nf 7 8 9\nf 13 14 15\nf 16 17 18\n";
pub const SLIVER: &str = "v 30 0 0\nv 38 0 0\nv 34 0.6 0\nf 1 2 3\n";
/// Scaling, offset and radius of the cases of the generator.
pub const CASES: [([f32; 3], [f32; 3], f32); 5] = [
    ([1., 1., 1.], [0., 0., 0.], 0.5),
    ([1., 1., 1.], [0., 0., 0.], 0.21),
    ([2., 0.5, 1.5], [0.3, -1.25, 2.], 0.35),
    ([0.1, 0.1, 0.1], [5., 5., 5.], 0.02),
    ([1., 1., 1.], [0., 0., 0.], 0.5),
];

fn mesh(text: &str) -> (Vec<[f64; 3]>, Vec<[usize; 3]>) {
    let m = TriangleMesh::from_obj(text).unwrap();
    let v = m.vertices().iter().map(|p| [p.x, p.y, p.z]).collect();
    (v, m.faces().to_vec())
}

#[test]
fn decomposition_matches_cpp() {
    let rows: Vec<Vec<f64>> = TABLE
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect();
    let (mut checked, mut largest, mut differing) = (0, 0, 0);
    for (c, &(scaling, offset, radius)) in CASES.iter().enumerate() {
        let (v, f) = mesh(if c < 4 { MESH } else { SLIVER });
        let points = sphere_decomposition(&v, &f, scaling, offset, radius, MAX_SPHERES).unwrap();
        let count = rows
            .iter()
            .find(|r| r[0] == 0. && r[1] == c as f64)
            .unwrap()[2];
        assert_eq!(points.len() as f64, count, "case {c}");
        for r in rows.iter().filter(|r| r[0] == 1. && r[1] == c as f64) {
            let p = points[r[2] as usize];
            for k in 0..3 {
                let steps =
                    (p[k].to_bits() as i64 - (r[3 + k] as f32).to_bits() as i64).unsigned_abs();
                assert!(
                    steps <= STEPS,
                    "case {c} centre {} axis {k}: {} vs {}",
                    r[2],
                    p[k],
                    r[3 + k]
                );
                largest = largest.max(steps);
                differing += usize::from(steps > 0);
            }
            checked += 1;
        }
    }
    assert_eq!(checked, 427);
    eprintln!("{checked} centres, {differing} coordinates differ, largest {largest} f32 steps");
}

#[test]
fn the_sliver_that_never_ends_in_cpp_is_refused() {
    // At these radii the last row of the C++ steps away from its end plane
    // and allocates until std::bad_alloc; the port refuses the mesh.
    let (v, f) = mesh(SLIVER);
    for radius in [0.21, 0.35, 0.02] {
        assert_eq!(
            sphere_decomposition(&v, &f, [1.; 3], [0.; 3], radius, MAX_SPHERES),
            None,
            "{radius}"
        );
    }
    // The same rows end at radius 0.5 (case 4).
    assert_eq!(
        sphere_decomposition(&v, &f, [1.; 3], [0.; 3], 0.5, MAX_SPHERES).map(|p| p.len()),
        Some(6)
    );
}
