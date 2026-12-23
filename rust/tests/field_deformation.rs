//! Replays field-deformation.csv: element internal loads and K, R, M of
//! ChFEModelDeformation on ChFieldElementTetrahedron4 and
//! ChFieldElementHexahedron8 through `chrono_rs::field::deformation`.
//!
//! Tolerances, declared before the comparison, relative to the largest
//! entry of the compared vector or matrix: 1e-12 for loads and for the
//! Jacobian of the closed-form laws (sums over at most 27 points, in a
//! summation order that differs from Eigen's). The Jacobian of the Ogden
//! law uses the forward-difference tangent of ChMaterial3DHyperelastic,
//! whose column j may differ from the compiled one by 64 ε σ / h_j, with
//! the step h_j = 1e-6 |C_j| of the class and σ the largest entry of S and
//! C at the point (derivation in field_materials.rs). Each Jacobian entry
//! (a, b) gets 1e-12 plus k Σ_p |w det J| Σ_ij |B_ia| 64 ε σ / h_j |B_jb|,
//! computed from the inputs; the largest fraction of the bound is printed.
use chrono_rs::{
    field::{
        deformation::{internal_loads, krm, FieldElement},
        stress::{inverse, Elastic, Ogden, StressMaterial, Viscous},
    },
    math::Vec3,
};

const TOLERANCE: f64 = 1e-12;
const DIFFERENCE_ULPS: f64 = 64.;

// Absolute bound of each Jacobian entry from the forward-difference tangent.
fn difference_bounds(
    element: &FieldElement,
    material: &StressMaterial,
    x: &[Vec3],
    k: f64,
    order: Option<usize>,
) -> Vec<f64> {
    let size = 3 * x.len();
    let mut bound = vec![0.; size * size];
    let rule = element
        .quadrature(order.unwrap_or(element.default_order()))
        .unwrap();
    for (weight, eta) in rule {
        let (j, det) = element.jacobian(eta);
        let jinv = inverse(&j).unwrap();
        let dnde = element.shape_derivatives(eta);
        let jx: [[f64; 3]; 3] = std::array::from_fn(|r| {
            std::array::from_fn(|c| {
                x.iter()
                    .zip(&dnde)
                    .map(|(p, g)| [p.x, p.y, p.z][r] * g[c])
                    .sum()
            })
        });
        let f: [[f64; 3]; 3] = std::array::from_fn(|r| {
            std::array::from_fn(|c| (0..3).map(|m| jx[r][m] * jinv[m][c]).sum())
        });
        let cg = |a: usize, b: usize| (0..3).map(|m| f[m][a] * f[m][b]).sum::<f64>();
        let base = [
            cg(0, 0),
            cg(1, 1),
            cg(2, 2),
            2. * cg(1, 2),
            2. * cg(0, 2),
            2. * cg(0, 1),
        ];
        let s = material.stress(&f, None).unwrap();
        let (c, _) = material.tangent(&f, None).unwrap();
        let sigma = s
            .iter()
            .chain(c.iter().flatten())
            .fold(0f64, |a, v| a.max(v.abs()));
        let column = base.map(|v| {
            let h = if v.abs() > 1e-8 { 1e-6 * v.abs() } else { 1e-6 };
            DIFFERENCE_ULPS * f64::EPSILON * sigma / h
        });
        // |B| per column of the element vector, six rows each.
        let b: Vec<[f64; 6]> = dnde
            .iter()
            .flat_map(|g| {
                let d: [f64; 3] = std::array::from_fn(|a| (0..3).map(|r| jinv[r][a] * g[r]).sum());
                (0..3).map(move |e| {
                    let (f0, f1, f2) = (f[e][0], f[e][1], f[e][2]);
                    [
                        d[0] * f0,
                        d[1] * f1,
                        d[2] * f2,
                        d[1] * f2 + d[2] * f1,
                        d[0] * f2 + d[2] * f0,
                        d[0] * f1 + d[1] * f0,
                    ]
                    .map(f64::abs)
                })
            })
            .collect();
        let factor = (k * weight * det).abs();
        for (a, ba) in b.iter().enumerate() {
            for (e, be) in b.iter().enumerate() {
                let mut sum = 0.;
                for i in 0..6 {
                    for (jj, col) in column.iter().enumerate() {
                        sum += ba[i] * col * be[jj];
                    }
                }
                bound[a * size + e] += factor * sum;
            }
        }
    }
    bound
}

// Entries within 1e-12 of the scale plus their own bound; the largest
// fraction of the bound.
fn compare_bounded(actual: &[f64], expected: &[f64], bounds: &[f64], what: &str) -> f64 {
    let scale = expected
        .iter()
        .fold(f64::MIN_POSITIVE, |a, b| a.max(b.abs()));
    let mut worst = 0f64;
    for ((a, b), extra) in actual.iter().zip(expected).zip(bounds) {
        let limit = TOLERANCE * scale + extra;
        assert!(
            (a - b).abs() <= limit,
            "{what}: {a} vs {b} (limit {limit:e})"
        );
        worst = worst.max((a - b).abs() / limit);
    }
    worst
}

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
        if row[1] == 4. && k != 0. {
            let bounds = difference_bounds(&element, &material, &x, k, order);
            worst_difference =
                worst_difference.max(compare_bounded(&h, &row[7 + 12 * n..], &bounds, &what));
        } else {
            worst = worst.max(compare(&h, &row[7 + 12 * n..], TOLERANCE, &what));
        }
        compared += fi.len() + h.len();
    }
    // Both elements, default and third order, and the three factor patterns.
    assert_eq!(seen.len(), 2 * 4);
    println!("field-deformation: {compared} values, largest scaled error {worst:e}, Ogden Jacobian at {worst_difference:.3} of its bound");
}
