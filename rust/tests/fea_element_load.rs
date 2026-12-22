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

#[test]
fn tetra_gravity_and_face_pressure_match_chrono() {
    let rows = rows();
    let (mut gravity_rows, mut pressure_rows, mut largest) = (0, 0, 0f64);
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
                let pressure = Pressure {
                    pressure: row[3],
                    points: row[2] as usize,
                    stiff: false,
                    // The fixture element is right-handed: the compiled
                    // normal points inward (ChTetrahedronFace::ComputeNormal).
                    compiled_quirks: true,
                };
                let positions = std::array::from_fn(|i| xyz(row, 4 + 3 * i));
                let q = pressure.tetra_face_forces(positions, face).unwrap();
                let ids = TETRA_FACE_NODES[face];
                for (k, &i) in ids.iter().enumerate() {
                    let error = (q[i] - xyz(row, 16 + 3 * k)).norm();
                    largest = largest.max(error);
                    assert!(error < TOLERANCE, "{row:?}: node {i} {:?}", q[i]);
                }
                let opposite = (0..4).find(|i| !ids.contains(i)).unwrap();
                assert_eq!(q[opposite], Vec3::ZERO);
                pressure_rows += 1;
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
    assert_eq!((gravity_rows, pressure_rows), (30, 40));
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
fn default_pressure_uses_the_outward_normal() {
    // The documented outward normal reverses the compiled load of the
    // right-handed fixture element.
    for row in rows().iter().filter(|r| r[0] == 1.) {
        let positions = std::array::from_fn(|i| xyz(row, 4 + 3 * i));
        let loader = Pressure {
            pressure: row[3],
            points: row[2] as usize,
            ..Pressure::default()
        };
        let q = loader
            .tetra_face_forces(positions, row[1] as usize)
            .unwrap();
        for (k, &i) in TETRA_FACE_NODES[row[1] as usize].iter().enumerate() {
            assert!((q[i] + xyz(row, 16 + 3 * k)).norm() < TOLERANCE);
        }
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
