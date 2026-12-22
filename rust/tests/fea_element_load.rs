//! Replay ChLoaderGravity and ChLoaderPressure on a ChElementTetraCorot_4
//! and its ChTetrahedronFace faces (fea-element-load.csv).
use chrono_rs::{
    element_load::{Error, Gravity, Pressure, TETRA_FACE_NODES},
    math::Vec3,
};

// Closed-form sums of at most seven products: the generalized loads agree to
// a few units in the last place of values of order one.
const TOLERANCE: f64 = 1e-13;

fn rows() -> Vec<Vec<f64>> {
    include_str!("fea-element-load.csv")
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect()
}

fn xyz(row: &[f64], i: usize) -> Vec3 {
    Vec3::new(row[i], row[i + 1], row[i + 2])
}

fn handedness([p0, p1, p2, p3]: [Vec3; 4]) -> f64 {
    (p1 - p0).cross(p2 - p0).dot(p3 - p0)
}

#[test]
fn tetra_gravity_and_face_pressure_match_chrono() {
    let rows = rows();
    let (mut gravity_rows, mut pressure_rows, mut largest) = (0, [0; 2], 0f64);
    for row in &rows {
        match row[0] as i32 {
            0 => {
                assert_eq!(row.len(), 20);
                let gravity = Gravity {
                    acceleration: xyz(row, 3),
                    points: row[1] as usize,
                    density: row[2],
                    // A zero density gives no load in the compiled class.
                    compiled_quirks: row[2] == 0.,
                };
                let q = gravity.tetra_forces(row[6], row[7]).unwrap();
                for (i, f) in q.iter().enumerate() {
                    let error = (*f - xyz(row, 8 + 3 * i)).norm();
                    largest = largest.max(error);
                    assert!(error < TOLERANCE, "{row:?}: node {i} {f:?}");
                }
                gravity_rows += 1;
            }
            1 => {
                assert_eq!(row.len(), 25);
                let face = row[1] as usize;
                let positions: [Vec3; 4] = std::array::from_fn(|i| xyz(row, 4 + 3 * i));
                let ids = TETRA_FACE_NODES[face];
                let opposite = (0..4).find(|i| !ids.contains(i)).unwrap();
                // The compiled normal of ChTetrahedronFace::ComputeNormal
                // follows the node order: outward on a left-handed element,
                // as ChMeshFileLoader builds TetGen ones, and inward on a
                // right-handed one, where the outward default reverses it.
                let right_handed = handedness(positions) > 0.;
                // Loads scale with the face area: the tiny elements compare
                // relative to the squared size of the element.
                let size = positions
                    .iter()
                    .map(|p| p.x.abs().max(p.y.abs()).max(p.z.abs()))
                    .fold(0f64, f64::max);
                let tolerance = TOLERANCE * size.powi(2).min(1.);
                for quirks in [true, false] {
                    let pressure = Pressure {
                        pressure: row[3],
                        points: row[2] as usize,
                        stiff: false,
                        compiled_quirks: quirks,
                    };
                    let q = pressure.tetra_face_forces(positions, face).unwrap();
                    let sign = if right_handed && !quirks { -1. } else { 1. };
                    for (k, &i) in ids.iter().enumerate() {
                        let error = (q[i] * sign - xyz(row, 16 + 3 * k)).norm();
                        largest = largest.max(error / size.powi(2).min(1.));
                        assert!(error <= tolerance, "{row:?} {quirks}: node {i} {:?}", q[i]);
                    }
                    assert_eq!(q[opposite], Vec3::ZERO);
                }
                pressure_rows[usize::from(right_handed)] += 1;
            }
            _ => {
                let (gravity, pressure) = (Gravity::default(), Pressure::default());
                assert_eq!(
                    row[1..],
                    [
                        gravity.points as f64,
                        gravity.acceleration.x,
                        gravity.acceleration.y,
                        gravity.acceleration.z,
                        pressure.points as f64,
                        f64::from(u8::from(pressure.stiff)),
                    ]
                );
            }
        }
    }
    assert_eq!((gravity_rows, pressure_rows), (30, [40, 48]));
    println!("largest error {largest:e}");
}

#[test]
fn zero_density_keeps_the_element_density_by_default() {
    // The header promises that only a positive density overrides; the
    // compiled ChLoaderGravity.cpp:31 lets zero override and returns no load.
    let row = rows()
        .into_iter()
        .find(|r| r[0] == 0. && r[2] == -1.)
        .unwrap();
    let keep = Gravity {
        acceleration: xyz(&row, 3),
        density: 0.,
        ..Gravity::default()
    };
    let q = keep.tetra_forces(row[6], row[7]).unwrap();
    for (i, f) in q.iter().enumerate() {
        assert!((*f - xyz(&row, 8 + 3 * i)).norm() < TOLERANCE);
    }
}

#[test]
fn invalid_loaders_are_rejected() {
    let unit = [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z];
    let gravity = Gravity {
        points: 6,
        ..Gravity::default()
    };
    assert_eq!(gravity.tetra_forces(1., 1.), Err(Error::InvalidRule));
    let pressure = Pressure {
        pressure: f64::NAN,
        ..Pressure::default()
    };
    assert_eq!(
        pressure.tetra_face_forces(unit, 0),
        Err(Error::InvalidInput)
    );
}
