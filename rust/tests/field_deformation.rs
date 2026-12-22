//! Replays field-deformation.csv: element internal loads and K, R, M of
//! ChFEModelDeformation on ChFieldElementTetrahedron4 and
//! ChFieldElementHexahedron8 through `chrono_rs::field::deformation`.
//!
//! Tolerance, declared before the comparison: 1e-12 relative to the
//! largest entry of the compared vector or matrix. The values are sums of
//! products of shape derivatives, deformation gradients and closed-form
//! material laws over at most eight points; summation order differs from
//! Eigen's.
use chrono_rs::{
    field::{
        deformation::{internal_loads, krm, FieldElement},
        stress::{Elastic, StressMaterial, Viscous},
    },
    math::Vec3,
};

const TOLERANCE: f64 = 1e-12;

fn material(kind: f64) -> StressMaterial {
    match kind {
        1. => StressMaterial::StVenant(Elastic::new(2e5, 0.3, 7800.).unwrap()),
        2. => StressMaterial::NeoHookean(Elastic::new(1e6, 0.45, 1200.).unwrap()),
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

fn compare(actual: &[f64], expected: &[f64], what: &str) -> f64 {
    assert_eq!(actual.len(), expected.len());
    let scale = expected
        .iter()
        .fold(f64::MIN_POSITIVE, |a, b| a.max(b.abs()));
    let mut worst = 0f64;
    for (a, b) in actual.iter().zip(expected) {
        let e = (a - b).abs() / scale;
        assert!(e <= TOLERANCE, "{what}: {a} vs {b} ({e:e})");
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
    assert_eq!(rows.len(), 12);
    let (mut worst, mut compared) = (0f64, 0);
    for row in &rows {
        let n = row[0] as usize;
        assert_eq!(row.len(), 3 + 12 * n + 9 * n * n);
        let reference = points(&row[3..3 + 3 * n]);
        let element = if n == 4 {
            FieldElement::Tetrahedron4(std::array::from_fn(|i| reference[i]))
        } else {
            FieldElement::Hexahedron8(std::array::from_fn(|i| reference[i]))
        };
        let x = points(&row[3 + 3 * n..3 + 6 * n]);
        let v = points(&row[3 + 6 * n..3 + 9 * n]);
        let m = material(row[1]);
        let fi = internal_loads(&element, &m, &x, &v, None).unwrap();
        let h = krm(&element, &m, &x, &v, 1.3, 0.7, 2.1, None).unwrap();
        let what = format!("{n} nodes, material {}, state {}", row[1], row[2]);
        worst = worst.max(compare(&fi, &row[3 + 9 * n..3 + 12 * n], &what));
        worst = worst.max(compare(&h, &row[3 + 12 * n..], &what));
        compared += fi.len() + h.len();
    }
    println!("field-deformation: {compared} values, largest scaled error {worst:e}");
}
