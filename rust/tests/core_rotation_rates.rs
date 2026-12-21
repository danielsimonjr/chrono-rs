//! ChRotation.cpp's free-function conventions and literal finite differences.
use chrono_rs::{
    math::{Quat, Vec3},
    rotation::{
        angle_axis_from_quat, angles_from_quat, quat_dt2_from_angle_axis, quat_dt2_from_angles,
        quat_dt2_from_rodrigues, quat_dt_from_angle_axis, quat_dt_from_angles,
        quat_dt_from_rodrigues, quat_from_angle_axis, quat_from_vectors, rodrigues_from_quat,
        AngleSequence::*,
    },
};

fn xyz(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

fn wxyz(q: Quat) -> [f64; 4] {
    [q.w, q.x, q.y, q.z]
}

#[test]
fn free_functions_match_chrono_core() {
    let csv = include_str!("core-rotation-rates.csv");
    assert_eq!(csv.lines().count(), 16);
    let mut peaks = [0_f64; 2];
    for (i, line) in csv.lines().enumerate() {
        let row: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
        assert_eq!(row.len(), 119);
        assert_eq!(row[0], i as f64);
        let v = |j: usize| Vec3::new(row[j], row[j + 1], row[j + 2]);
        let q = Quat::new(row[1], row[2], row[3], row[4]);
        let (angle, axis, speed, acceleration) = (row[5], v(6), row[9], row[10]);
        let (start, end, rates) = (v(11), v(14), v(17));
        let pair = angle_axis_from_quat(q).unwrap();
        let mut out = vec![pair.angle];
        out.extend(xyz(pair.axis));
        out.extend(wxyz(quat_from_angle_axis(angle, axis).unwrap()));
        let dt = quat_dt_from_angle_axis(q, speed, axis).unwrap();
        out.extend(wxyz(dt));
        for spin in [dt, quat_dt_from_angle_axis(q, speed, Vec3::Y).unwrap()] {
            out.extend(wxyz(
                quat_dt2_from_angle_axis(acceleration, axis, q, spin).unwrap(),
            ));
        }
        for direction in [Vec3::X, Vec3::Y, Vec3::Z] {
            out.extend(wxyz(quat_from_angle_axis(angle, direction).unwrap()));
        }
        out.extend(xyz(q.rotation_vector().unwrap()));
        out.extend(wxyz(Quat::from_rotation_vector(rates).unwrap()));
        out.extend(wxyz(quat_from_vectors(start, end).unwrap()));
        if let Some(r) = rodrigues_from_quat(q) {
            out.push(1.);
            out.extend(xyz(r));
            out.extend(wxyz(quat_dt_from_rodrigues(rates, q).unwrap()));
            out.extend(wxyz(quat_dt2_from_rodrigues(rates, q).unwrap()));
        } else {
            assert_eq!(i, 2);
            assert!(quat_dt_from_rodrigues(rates, q).is_none());
            assert!(quat_dt2_from_rodrigues(rates, q).is_none());
            out.extend([0.; 12]);
        }
        for seq in [EulerZxz, CardanZxy, CardanZyx, CardanXyz] {
            out.extend(xyz(angles_from_quat(seq, q).unwrap()));
            out.extend(wxyz(quat_dt_from_angles(seq, rates, q).unwrap()));
            out.extend(wxyz(quat_dt2_from_angles(seq, rates, q).unwrap()));
        }
        assert_eq!(out.len(), 99);
        for (j, value) in out.into_iter().enumerate() {
            let column = j + 20;
            let derivative = column >= 64 && (column - 64) % 11 >= 3;
            let k = usize::from(derivative);
            let error = (value - row[column]).abs();
            peaks[k] = peaks[k].max(error);
            assert!(
                error < [1e-12, 1e-10][k],
                "row {i} column {column}: {error:e}"
            );
        }
    }
    eprintln!("Maximum conversion and finite difference errors {peaks:?}");
}

#[test]
fn signs_cutoffs_and_singular_inputs() {
    let fast = quat_dt_from_angle_axis(Quat::IDENTITY, 1e200, Vec3::X).unwrap();
    assert_eq!(fast.x, 5e199);
    let stationary = Quat::new(0., 0., 0., 0.);
    assert_eq!(
        quat_dt2_from_angle_axis(1e200, Vec3::X, Quat::IDENTITY, stationary),
        Some(fast)
    );
    let negative = -Quat::IDENTITY;
    let zero = angle_axis_from_quat(negative).unwrap();
    assert_eq!((zero.angle, zero.axis), (0., Vec3::X));
    let q = Quat::new(-0.5, 0.5, 0.5, 0.5);
    assert!(q.angle_axis().unwrap().0 < 0.);
    assert!(angle_axis_from_quat(q).unwrap().angle > std::f64::consts::PI);
    // Rotations reconstructed from the principal parameters have w = +1.
    // The sign jump is retained and both stencils are divided by 1e-4.
    assert_eq!(
        quat_dt_from_angles(EulerZxz, Vec3::ZERO, negative)
            .unwrap()
            .w,
        20000.
    );
    assert_eq!(
        quat_dt2_from_rodrigues(Vec3::ZERO, negative).unwrap().w,
        40000.
    );
    assert!(quat_from_vectors(Vec3::ZERO, Vec3::X).is_none());
    assert!(quat_from_vectors(Vec3::X, 1e300 * Vec3::Y).is_none());
    assert!(quat_from_angle_axis(1., 2. * Vec3::Z).is_none());
    assert!(quat_dt2_from_angle_axis(1., Vec3::Y, q, q).is_none());
    assert!(angle_axis_from_quat(Quat::new(1., 1., 0., 0.)).is_none());
    let bad = Vec3::new(0., f64::NAN, 0.);
    assert!(quat_dt_from_angles(CardanXyz, bad, q).is_none());
    assert!(quat_dt2_from_rodrigues(bad, q).is_none());
}
