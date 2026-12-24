//! Replay of multicore-constraint-utils.csv
//! (src/tests/rust/multicore-constraint-utils.sh): the matrix helpers of
//! ChConstraintUtils.h and Compute_Jacobian_Rolling.

use chrono_rs::math::{Quat, Vec3};
use chrono_rs::multicore_contact::constraint_utils::{
    compute_jacobian_rolling, ConstraintMatrix, MAX_CONSTRAINT_ENTRIES,
};

const TABLE: &str = include_str!("multicore-constraint-utils.csv");
/// Largest difference of a direction component.
const TOL: f64 = 1e-15;

fn v3(r: &[f64]) -> Vec3 {
    Vec3::new(r[0], r[1], r[2])
}

fn call(m: &mut ConstraintMatrix, op: usize, at: (usize, usize), a: Vec3, b: Vec3) -> bool {
    let (row, col) = at;
    match op {
        0 => m.append_row6(row, col, a.x),
        1 => m.append_row3(row, col, a.x),
        2 => m.set_row6(row, col, a, b),
        3 => m.set_row3(row, col, a),
        4 => m.append_row6_weak(row, col, a.x),
        5 => m.append_row3_weak(row, col, a.x),
        6 => m.set_row3_weak(row, col, a),
        7 => m.set_col3(row, col, a),
        _ => m.set_col6(row, col, a, b),
    }
}

#[test]
fn matrix_helpers_follow_the_compiled_templates() {
    let mut m = ConstraintMatrix::new(12, 18);
    let (mut calls, mut turns) = (0, 0);
    for line in TABLE.lines() {
        let r: Vec<f64> = line.split(',').map(|v| v.parse().unwrap()).collect();
        if r[0] == 0. {
            let at = (r[2] as usize, r[3] as usize);
            assert!(call(&mut m, r[1] as usize, at, v3(&r[4..]), v3(&r[7..])));
            let got: Vec<f64> = m
                .entries()
                .iter()
                .flat_map(|&(r, c, v)| [r as f64, c as f64, v])
                .collect();
            assert_eq!(got, r[10..], "call {calls}");
            calls += 1;
        } else {
            let rotation = Quat::new(r[1], r[2], r[3], r[4]);
            let axes = [v3(&r[5..]), v3(&r[8..]), v3(&r[11..])];
            let got = compute_jacobian_rolling(rotation, axes).unwrap();
            for (k, t) in got.iter().enumerate() {
                let d = *t - v3(&r[14 + 3 * k..]);
                assert!(d.x.abs() <= TOL && d.y.abs() <= TOL && d.z.abs() <= TOL);
            }
            turns += 1;
        }
    }
    assert_eq!((calls, turns), (10, 3));
}

#[test]
fn refused_entries_leave_the_matrix() {
    let mut m = ConstraintMatrix::new(4, 8);
    let (a, zero) = (Vec3::new(1., 2., 3.), Vec3::ZERO);
    assert!(m.set_row3(1, 2, a));
    let before = m.clone();
    // An insertion on a stored entry, out of range, not finite.
    for op in [0, 1] {
        assert!(!call(&mut m, op, (1, 2), a, zero), "op {op}");
    }
    assert!(!m.set_col3(0, 3, a) && !m.set_col6(0, 0, a, a));
    for op in 0..9 {
        assert!(!call(&mut m, op, (4, 0), a, a), "op {op}: row");
        assert!(!call(&mut m, op, (3, 6), a, a), "op {op}: column");
        assert!(!call(&mut m, op, (usize::MAX, usize::MAX), a, a));
        let nan = Vec3::new(f64::NAN, 1., 1.);
        assert!(!call(&mut m, op, (0, 0), nan, a), "op {op}: value");
    }
    // The range counts for a zero component too, and an entry before the
    // refused one is not written.
    assert!(!m.set_row3_weak(0, 6, zero));
    assert!(!m.set_row3_weak(0, 0, Vec3::new(1., f64::INFINITY, 0.)));
    assert_eq!(m, before);
    assert!(m.set_row3_weak(0, 5, zero));
    assert_eq!(m, before);
    let turn = compute_jacobian_rolling(Quat::new(f64::NAN, 0., 0., 0.), [a; 3]);
    assert!(turn.is_none());
    // The entry limit is inclusive; writing a stored entry needs no room.
    let mut m = ConstraintMatrix::new(MAX_CONSTRAINT_ENTRIES, 6);
    let full = MAX_CONSTRAINT_ENTRIES / 6;
    assert!((0..full).all(|row| m.append_row6(row, 0, 1.)));
    let left = MAX_CONSTRAINT_ENTRIES - 6 * full;
    assert_eq!(left, 4);
    assert!(m.append_row3(full, 0, 1.));
    assert!(!m.append_row3(full, 3, 1.));
    assert!(m.append_row3_weak(full, 0, 2.));
    assert!(m.append_row3_weak(full, 1, 2.));
    assert!(!m.append_row3_weak(full, 2, 2.));
}
