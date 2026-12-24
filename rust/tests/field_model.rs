//! Replays field-model.csv: a ChFEModelDeformation over two
//! ChFieldElementHexahedron8 and one ChFieldElementTetrahedron4 in a
//! ChSystemNSC with ChSolverSparseLU, through
//! `chrono_rs::field::model::DeformationModel`: the residual at rest, three
//! DoStaticLinear solves and two transients of 50 steps of
//! ChTimestepperEulerImplicitLinearized.
//!
//! Tolerances, declared before the comparison, relative to the largest
//! entry of the compared quantity over the whole case (positions,
//! displacements from the reference, velocities, residuals):
//! - positions: 1e-12;
//! - residuals: 1e-12 of E A, the Young modulus times the section
//!   0.3 m × 0.25 m. The internal loads are sums of terms of size
//!   |B| |S| w det J, and S rounds at ε E even where the sum cancels (C⁻¹
//!   of the identity at rest, equilibrium after the static solves), so the
//!   residual carries rounding of ε E A whatever its own size;
//! - displacements from the reference and velocities: 1e-11. Each solve
//!   divides by a system matrix with a condition number of about 1e4
//!   (dt² K against M in the transient, K alone in the static solve), so
//!   one solve may lose 1e4 ε ≈ 2e-12; the compiled solver also orders the
//!   unknowns by the hash of node addresses, so its pivots and rounding
//!   differ from the natural order of the Rust LU. The largest measured
//!   values are printed (3e-13 after 50 steps).
use chrono_rs::{
    field::{
        model::DeformationModel,
        stress::{Elastic, StressMaterial, Viscous},
    },
    math::Vec3,
};

const POSITION: f64 = 1e-12;
const STATE: f64 = 1e-11;
const SECTION: f64 = 0.3 * 0.25;

fn build(case: usize) -> DeformationModel {
    let (material, gravity) = match case {
        0 => (
            StressMaterial::NeoHookean(Elastic::new(1e7, 0.3, 800.).unwrap()),
            (Vec3::new(0.3, -9.81, 0.5), 1),
        ),
        1 => {
            let mut p = StressMaterial::parallel(
                StressMaterial::NeoHookean(Elastic::new(1e7, 0.3, 1000.).unwrap()),
                StressMaterial::ViscoNewton(Viscous::new(20., 8.).unwrap()),
            )
            .unwrap();
            p.set_density(900.).unwrap();
            (p, (Vec3::new(0., -9.81, 0.), 2))
        }
        // The compiled constructor ignores the density 7800.
        _ => (
            StressMaterial::StVenant(Elastic::with_quirks(2e7, 0.25, 7800., true).unwrap()),
            (Vec3::new(0., -9.81, 0.), 1),
        ),
    };
    let mut m = DeformationModel::new(material).unwrap();
    m.set_automatic_gravity(Some(gravity)).unwrap();
    for i in 0..3 {
        for j in 0..2 {
            for k in 0..2 {
                let (fi, fj, fk) = (i as f64, j as f64, k as f64);
                m.add_node(Vec3::new(
                    0.5 * fi + 0.02 * fj * fk,
                    0.3 * fj + 0.01 * fi * fk,
                    0.25 * fk - 0.015 * fi * fj,
                ))
                .unwrap();
            }
        }
    }
    m.add_node(Vec3::new(1.25, 0.15, 0.12)).unwrap();
    let id = |i: usize, j: usize, k: usize| 4 * i + 2 * j + k;
    for i in 0..2 {
        m.add_hexahedron([
            id(i, 0, 0),
            id(i + 1, 0, 0),
            id(i + 1, 1, 0),
            id(i, 1, 0),
            id(i, 0, 1),
            id(i + 1, 0, 1),
            id(i + 1, 1, 1),
            id(i, 1, 1),
        ])
        .unwrap();
    }
    m.add_tetrahedron([id(2, 1, 0), id(2, 0, 0), id(2, 0, 1), 12])
        .unwrap();
    for j in 0..2 {
        for k in 0..2 {
            m.set_fixed(id(0, j, k), true).unwrap();
        }
    }
    m.set_load(12, Vec3::new(0., -20., 5.)).unwrap();
    m
}

fn flat(v: &[Vec3]) -> Vec<f64> {
    v.iter().flat_map(|p| [p.x, p.y, p.z]).collect()
}

fn largest(rows: &[&Vec<f64>], range: std::ops::Range<usize>, reference: Option<&[f64]>) -> f64 {
    rows.iter()
        .flat_map(|r| {
            r[range.clone()]
                .iter()
                .enumerate()
                .map(|(i, v)| (v - reference.map_or(0., |x| x[i])).abs())
                .collect::<Vec<_>>()
        })
        .fold(f64::MIN_POSITIVE, f64::max)
}

#[test]
fn model_replay() {
    let rows: Vec<Vec<f64>> = include_str!("field-model.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 4 + 51 + 51);
    let (mut worst_position, mut worst_state, mut worst_residual) = (0f64, 0f64, 0f64);
    for case in 0..3 {
        let case_rows: Vec<&Vec<f64>> = rows.iter().filter(|r| r[0] == case as f64).collect();
        let mut m = build(case);
        // The table holds the compiled step, which damps twice.
        m.set_compiled_quirks(true);
        let reference = flat(m.positions());
        let scale_x = largest(&case_rows, 4..43, None);
        let scale_dx = largest(&case_rows, 4..43, Some(&reference));
        let scale_v = largest(&case_rows, 43..82, None);
        let young = match case {
            2 => 2e7,
            _ => 1e7,
        };
        let scale_f = largest(&case_rows, 82..121, None).max(young * SECTION);
        for row in &case_rows {
            assert_eq!(row.len(), 121);
            match row[1] {
                0. => {}
                1. => m.solve_static_linear().unwrap(),
                _ => m.step_euler_implicit_linearized(5e-3).unwrap(),
            }
            assert!((m.time() - row[3]).abs() < 1e-15);
            let what = format!("case {case} stage {} step {}", row[1], row[2]);
            let x = flat(m.positions());
            let v = flat(m.velocities());
            let f = flat(&m.residual().unwrap());
            for i in 0..39 {
                let ex = (x[i] - row[4 + i]).abs();
                worst_position = worst_position.max(ex / scale_x);
                assert!(
                    ex <= POSITION * scale_x,
                    "{what} x {i}: {} vs {}",
                    x[i],
                    row[4 + i]
                );
                let edx = ex / scale_dx;
                let ev = (v[i] - row[43 + i]).abs() / scale_v;
                let ef = (f[i] - row[82 + i]).abs() / scale_f;
                let tolerance = if row[1] == 0. { POSITION } else { STATE };
                worst_state = worst_state.max(edx.max(ev));
                worst_residual = worst_residual.max(ef);
                assert!(
                    edx <= tolerance,
                    "{what} dx {i}: {} vs {}",
                    x[i],
                    row[4 + i]
                );
                assert!(ev <= tolerance, "{what} v {i}: {} vs {}", v[i], row[43 + i]);
                assert!(ef <= POSITION, "{what} F {i}: {} vs {}", f[i], row[82 + i]);
            }
        }
    }
    println!("field-model: largest scaled error {worst_position:e} in positions, {worst_state:e} in displacements and velocities, {worst_residual:e} in residuals");
}
