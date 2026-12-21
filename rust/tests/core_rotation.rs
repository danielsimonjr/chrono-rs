use chrono_rs::{
    math::{Quat, Vec3},
    rotation::{
        angles_from_quat, angles_from_rodrigues, convert_angles, quat_from_angles,
        quat_from_rodrigues, rodrigues_from_angles, rodrigues_from_quat,
        AngleSequence::{self, *},
    },
};

const SEQUENCES: [AngleSequence; 4] = [EulerZxz, CardanZxy, CardanZyx, CardanXyz];

fn near(values: &[f64], expected: &[f64], case: usize) {
    assert_eq!(values.len(), expected.len());
    for (x, y) in values.iter().zip(expected) {
        assert!((x - y).abs() < 1e-12, "case {case}: {x} vs {y}");
    }
}

fn vector(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

fn quat(q: Quat) -> [f64; 4] {
    [q.w, q.x, q.y, q.z]
}

#[test]
fn all_chrono_angle_sequences_and_rodrigues() {
    let csv = include_str!("core-rotation.csv");
    assert_eq!(csv.lines().count(), 40);
    for (i, line) in csv.lines().enumerate() {
        let row: Vec<f64> = line.split(',').map(|s| s.parse().unwrap()).collect();
        assert_eq!(row.len(), 54);
        assert_eq!(row[0], (i / 10) as f64);
        let from = SEQUENCES[i / 10];
        let angles = Vec3::new(row[1], row[2], row[3]);
        let q = quat_from_angles(from, angles).unwrap();
        let r = rodrigues_from_angles(from, angles).unwrap();
        near(&quat(q), &row[4..8], i);
        near(&vector(r), &row[8..11], i);
        near(&vector(rodrigues_from_quat(q).unwrap()), &row[11..14], i);
        near(&quat(quat_from_rodrigues(r).unwrap()), &row[14..18], i);
        for (to, expected) in SEQUENCES.into_iter().zip(row[18..].as_chunks::<9>().0) {
            near(
                &vector(convert_angles(from, angles, to).unwrap()),
                &expected[..3],
                i,
            );
            near(
                &vector(angles_from_quat(to, q).unwrap()),
                &expected[3..6],
                i,
            );
            near(
                &vector(angles_from_rodrigues(to, r).unwrap()),
                &expected[6..],
                i,
            );
        }
    }
}

#[test]
fn principal_angles_and_quaternion_pivot() {
    // ChMatrix33 clears both outer angles when ZXZ nutation is zero.
    assert_eq!(
        convert_angles(EulerZxz, Vec3::Z, EulerZxz),
        Some(Vec3::ZERO)
    );
    let q = Quat::new(0.5, -0.5, -0.5, -0.5);
    assert_eq!(quat_from_rodrigues(Vec3::new(-1., -1., -1.)), Some(q));
    assert_eq!(
        angles_from_quat(CardanZxy, q),
        angles_from_quat(CardanZxy, Quat::new(-0.5, 0.5, 0.5, 0.5))
    );
    let s = std::f64::consts::FRAC_1_SQRT_2;
    let zxz = angles_from_quat(EulerZxz, Quat::new(s, s, 0., 0.)).unwrap();
    near(&vector(zxz), &[0., std::f64::consts::FRAC_PI_2, 0.], 0);
}

#[test]
fn invalid_and_singular_inputs() {
    for q in [
        Quat::new(0., 0., 0., 0.),
        Quat::new(2., 0., 0., 0.),
        Quat::new(1., f64::NAN, 0., 0.),
    ] {
        assert!(angles_from_quat(CardanXyz, q).is_none());
        assert!(rodrigues_from_quat(q).is_none());
    }
    let half_turn = Quat::new(0., 1., 0., 0.);
    assert!(rodrigues_from_quat(half_turn).is_none());
    assert!(angles_from_quat(EulerZxz, half_turn).is_some());
    let bad = Vec3::new(1., 2., f64::INFINITY);
    assert!(quat_from_angles(EulerZxz, bad).is_none());
    assert!(convert_angles(EulerZxz, bad, CardanZxy).is_none());
    assert!(rodrigues_from_angles(CardanZyx, bad).is_none());
    for params in [bad, Vec3::X * f64::MAX] {
        assert!(angles_from_rodrigues(EulerZxz, params).is_none());
        assert!(quat_from_rodrigues(params).is_none());
    }
}
