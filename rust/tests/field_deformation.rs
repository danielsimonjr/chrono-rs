//! Replays field-deformation.csv: element internal loads and K, R, M of
//! ChFEModelDeformation on ChFieldElementTetrahedron4 and
//! ChFieldElementHexahedron8 through `chrono_rs::field::deformation`.
//!
//! Tolerances, declared before the comparison, relative to the largest
//! entry of the compared vector or matrix: 1e-12 for loads and for the
//! Jacobian of the closed-form laws (sums over at most 27 points, in a
//! summation order that differs from Eigen's); 4e-6 for the Jacobian of the
//! Ogden law, whose tangent is the forward difference of
//! ChMaterial3DHyperelastic. Its step is 1e-6 |C_i| on each engineering
//! entry of C, so a small shear entry gets a very small step, and last-bit
//! differences of the stress (another eigenvector basis) grow by 2/h. This
//! bound was set after measuring 1.03e-6 on the third-order hexahedron (1e-7
//! suffices for the material points of field-materials); the largest
//! measured value is printed.
use chrono_rs::{
    field::{
        deformation::{internal_loads, krm, FieldElement},
        stress::{Elastic, Ogden, StressMaterial, Viscous},
    },
    math::Vec3,
};

const TOLERANCE: f64 = 1e-12;
const DIFFERENCE: f64 = 4e-6;

fn material(kind: f64) -> StressMaterial {
    match kind {
        1. => StressMaterial::StVenant(Elastic::new(2e5, 0.3, 7800.).unwrap()),
        2. => StressMaterial::NeoHookean(Elastic::new(1e6, 0.45, 1200.).unwrap()),
        4. => StressMaterial::Ogden(Ogden::equivalent_neo_hookean(1e6, 0.3).unwrap()),
        _ => StressMaterial::parallel(
            StressMaterial::NeoHookean(Elastic::new(1e6, 0.45, 1000.).unwrap()),
            StressMaterial::ViscoNewton(Viscous::new(150., 40.).unwrap()),
        )
        .unwrap(),
    }
}

fn points(v: &[f64]) -> Vec<Vec3> {
    v.chunks(3).map(|c| Vec3::new(c[0], c[1], c[2])).collect()
}

fn compare(actual: &[f64], expected: &[f64], tolerance: f64, what: &str) -> f64 {
    assert_eq!(actual.len(), expected.len());
    let scale = expected
        .iter()
        .fold(f64::MIN_POSITIVE, |a, b| a.max(b.abs()));
    let mut worst = 0f64;
    for (a, b) in actual.iter().zip(expected) {
        let e = (a - b).abs() / scale;
        assert!(e <= tolerance, "{what}: {a} vs {b} ({e:e})");
        worst = worst.max(e);
    }
    worst
}

#[test]
fn deformation_replay() {
    let rows: Vec<Vec<f64>> = include_str!("field-deformation.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 56);
    let (mut worst, mut worst_difference, mut compared) = (0f64, 0f64, 0);
    let mut seen = std::collections::BTreeSet::new();
    for row in &rows {
        let n = row[0] as usize;
        assert_eq!(row.len(), 7 + 12 * n + 9 * n * n);
        let order = (row[3] != 0.).then_some(row[3] as usize);
        let (k, r, m) = (row[4], row[5], row[6]);
        seen.insert((
            n,
            row[3] as usize,
            (k * 10.) as i64,
            (r * 10.) as i64,
            (m * 10.) as i64,
        ));
        let at = |i: usize| &row[7 + 3 * n * i..7 + 3 * n * (i + 1)];
        let reference = points(at(0));
        let element = if n == 4 {
            FieldElement::Tetrahedron4(std::array::from_fn(|i| reference[i]))
        } else {
            FieldElement::Hexahedron8(std::array::from_fn(|i| reference[i]))
        };
        let (x, v) = (points(at(1)), points(at(2)));
        let material = material(row[1]);
        let fi = internal_loads(&element, &material, &x, &v, order).unwrap();
        let h = krm(&element, &material, &x, &v, k, r, m, order).unwrap();
        let what = format!(
            "{n} nodes, material {}, state {}, order {}, factors {k} {r} {m}",
            row[1], row[2], row[3]
        );
        worst = worst.max(compare(&fi, at(3), TOLERANCE, &what));
        let tolerance = if row[1] == 4. && k != 0. {
            DIFFERENCE
        } else {
            TOLERANCE
        };
        let error = compare(&h, &row[7 + 12 * n..], tolerance, &what);
        if tolerance == TOLERANCE {
            worst = worst.max(error);
        } else {
            worst_difference = worst_difference.max(error);
        }
        compared += fi.len() + h.len();
    }
    // Both elements, default and third order, and the three factor patterns.
    assert_eq!(seen.len(), 2 * 4);
    println!("field-deformation: {compared} values, largest scaled error {worst:e}, Ogden Jacobian {worst_difference:e}");
}
