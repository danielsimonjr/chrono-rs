//! Procedural geometry, analytical FK and independent potential differences
//! from src/tests/rust/robot-gravity.sh.
use chrono_rs::{
    math::{Frame, Quat, Vec3},
    scara::Scara,
    scara_model::ScaraModel,
};

const LENGTHS: [f64; 5] = [0.5, 0.375, 0.25, 0.125, 0.0625];
const MASSES: [f64; 5] = [2.5, 1.75, 2.25, 0.5, 0.625];

fn vector(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

fn pose(f: Frame) -> [f64; 7] {
    let [x, y, z] = vector(f.position);
    let q = f.rotation;
    [x, y, z, q.w, q.x, q.y, q.z]
}

fn close(actual: &[f64], reference: &[f64], tolerance: f64) {
    assert_eq!(actual.len(), reference.len());
    for (a, b) in actual.iter().zip(reference) {
        assert!((a - b).abs() < tolerance, "{a} vs {b}");
    }
}

#[test]
fn scara_cpp_joint_sweep_and_gravity() {
    let cases = [
        (LENGTHS, Frame::IDENTITY, Vec3::new(0., -9.81, 0.)),
        (
            LENGTHS,
            Frame::new(Vec3::new(0.25, -0.125, 0.5), Quat::new(2., 1., -2., 4.)),
            Vec3::new(1., -8., -2.5),
        ),
        (
            [0.25, 0.625, 0.375, 0.1875, 0.125],
            Frame::new(Vec3::new(-0.25, 0.5, -0.125), Quat::new(1., 1., 0., 0.)),
            Vec3::new(-4., 1.5, -8.),
        ),
    ];
    let mut rows = include_str!("robot-gravity.csv").lines();
    for (id, (lengths, base, gravity)) in cases.into_iter().enumerate() {
        let mut model = ScaraModel::new(lengths, base).unwrap();
        if id != 0 {
            model = model.with_masses(MASSES).unwrap();
        }
        let kinematics = Scara::new(model.kinematic_frames(), lengths).unwrap();
        for step in 0..13 {
            let row: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|x| x.parse().unwrap())
                .collect();
            assert_eq!(row.len(), 97);
            assert_eq!(row[..2], [id as f64, step as f64]);
            let q = row[2..6].try_into().unwrap();
            assert_eq!(row[6], model.mass());
            assert_eq!(row[7..12], if id == 0 { [1.; 5] } else { MASSES });
            let state = model.sample(q, gravity).unwrap();
            for (frame, expected) in state
                .bodies
                .into_iter()
                .chain(state.markers)
                .zip(row[12..82].as_chunks::<7>().0)
            {
                close(&pose(frame), expected, 1e-13);
            }
            close(&pose(state.tool()), &row[82..89], 1e-13);
            close(&pose(kinematics.forward(q).unwrap()), &row[82..89], 1e-13);
            close(&vector(state.center_of_mass), &row[89..92], 1e-13);
            close(&[state.potential], &row[92..93], 5e-13);
            // The C++ oracle differentiates potential energy with h = 1/1024.
            close(&state.compensation, &row[93..], 5e-11);
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn axial_effort_includes_both_moving_masses() {
    let model = ScaraModel::new(LENGTHS, Frame::IDENTITY)
        .unwrap()
        .with_masses(MASSES)
        .unwrap();
    let gravity = Vec3::new(0., -8., 0.);
    let q = [0.25, -1.5, 0.75, 0.];
    let a = model.sample(q, gravity).unwrap();
    let b = model.sample([q[0], q[1], q[2], 0.25], gravity).unwrap();
    close(&b.compensation, &[0., 0., 0., 9.], 1e-13);
    close(&[b.potential - a.potential], &[2.25], 1e-13);
    assert_eq!(model.sample(q, Vec3::ZERO).unwrap().compensation, [0.; 4]);
}

#[test]
fn rejects_invalid_geometry_loads_and_overflow() {
    for lengths in [[0.; 5], [-1.; 5], [f64::NAN; 5], [f64::MAX; 5]] {
        assert!(ScaraModel::new(lengths, Frame::IDENTITY).is_none());
    }
    let bad = Frame {
        rotation: Quat::new(0., 0., 0., 0.),
        ..Frame::IDENTITY
    };
    assert!(ScaraModel::new(LENGTHS, bad).is_none());
    let model = ScaraModel::new(LENGTHS, Frame::IDENTITY).unwrap();
    for mass in [0., -1., f64::INFINITY, f64::NAN, f64::MAX] {
        assert!(model.clone().with_masses([mass; 5]).is_none());
    }
    assert!(model.sample([f64::INFINITY; 4], Vec3::ZERO).is_none());
    assert!(model.sample([0.; 4], Vec3::Y * f64::NAN).is_none());
    assert!(model.sample([0.; 4], Vec3::Y * f64::MAX).is_none());
}
