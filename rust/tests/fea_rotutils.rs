//! Replay chrono::fea::rotutils (ChRotUtils.h) from fea-rotutils.csv (src/tests/rust/fea-rotutils.sh).
use chrono_rs::{
    fea::rotutils::{
        coefficient_c_star, coefficients, coefficients_e_star, drot, drot_inverse,
        drot_inverse_transpose, elle, rot, rot_and_drot, vec_rot,
    },
    math::Vec3,
};

/// Closed forms and nine-term series: a few roundings of sin, cos, atan2 and products.
const TOLERANCE: f64 = 1e-11;

fn flat(m: [[f64; 3]; 3]) -> [f64; 9] {
    std::array::from_fn(|k| m[k / 3][k % 3])
}

/// The values of one row after the index and the rotation vector, in the column order of the generator.
fn evaluate(phi: Vec3, a: Vec3) -> Vec<f64> {
    let mut out = Vec::new();
    for count in 1..=6 {
        out.extend_from_slice(&coefficients(count, phi).unwrap()[..count]);
    }
    out.push(coefficient_c_star(phi));
    out.extend(coefficients_e_star(phi));
    let (p, g) = rot_and_drot(phi);
    for m in [
        rot(phi),
        drot(phi),
        p,
        g,
        drot_inverse_transpose(phi),
        drot_inverse(phi),
    ] {
        out.extend(flat(m));
    }
    let back = vec_rot(&rot(phi));
    out.extend([back.x, back.y, back.z]);
    out.extend(flat(elle(phi, a)));
    out
}

#[test]
fn replays_compiled_rotation_utilities() {
    let a = Vec3::new(0.3, -0.7, 1.1);
    let mut worst = 0f64;
    let mut rows = 0;
    for (i, line) in include_str!("fea-rotutils.csv").lines().enumerate() {
        let row: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
        assert_eq!(row.len(), 106);
        assert_eq!(row[0], i as f64);
        let mut actual = evaluate(Vec3::new(row[1], row[2], row[3]), a);
        let m: [[f64; 3]; 3] =
            std::array::from_fn(|r| std::array::from_fn(|c| row[94 + 3 * r + c]));
        let back = vec_rot(&m);
        actual.extend(m.iter().flatten());
        actual.extend([back.x, back.y, back.z]);
        for (k, (x, e)) in actual.iter().zip(&row[4..]).enumerate() {
            let error = (x - e).abs();
            worst = worst.max(error);
            assert!(error <= TOLERANCE, "row {i} column {}: {x} vs {e}", k + 4);
        }
        rows += 1;
    }
    assert_eq!(rows, 125);
    eprintln!("largest error {worst:e}");
}

#[test]
fn rejects_counts_outside_the_table() {
    assert!(coefficients(0, Vec3::X).is_none());
    assert!(coefficients(7, Vec3::X).is_none());
    // Below the threshold of a the series gives 1 - phi^2 / 6 + ...; above it sin(phi) / phi.
    let below = coefficients(1, Vec3::X * 1.0999).unwrap()[0];
    let above = coefficients(1, Vec3::X * 1.1001).unwrap()[0];
    assert!(
        (below - 1.0999f64.sin() / 1.0999).abs() < 1e-12
            && (above - 1.1001f64.sin() / 1.1001).abs() < 1e-16
    );
}
