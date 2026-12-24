//! Replays field-point-data.csv: the mesh of field-newton.csv with a
//! plastic material whose history lives in the point data of each
//! integration point (ChFieldData from CreateMaterialPointData, committed
//! by StateOnEndStep), alone and on both sides of a
//! ChMaterial3DStressParallel with ChMaterial3DStressViscoNewton, through
//! the nonlinear and linear static analyses and the implicit Euler steps
//! of `chrono_rs::field::model::DeformationModel`.
//!
//! field-plastic-newton.csv holds the same operations with the consistent
//! tangent of the return map in the C++ material, the default here; the
//! first table keeps the inherited elastic C (`with_elastic_tangent`).
//!
//! The iteration counts and converged flags must match exactly; the
//! generator prints the norms that decide them.
//!
//! Tolerances, declared before the comparison, relative to the largest
//! entry of the compared quantity over the whole case:
//! - positions: 1e-12; residuals: 1e-12 of E A (as field_newton.rs);
//! - displacements from the reference and velocities: 1e-11, as in
//!   field_newton.rs;
//! - committed plastic strains: 1e-10 of the largest one of the case. The
//!   return map passes the rounding of the strain, about 1e-11 of the
//!   displacements, to the flow; the yield test itself keeps its margin.
//!
//! The largest measured values are printed.
use chrono_rs::{
    constrained_hht::ImplicitSettings,
    field::{
        model::{DeformationModel, NewtonReport},
        stress::{Elastic, StressMaterial, Viscous, VonMisesPlastic},
    },
    math::Vec3,
    truss::{StaticAnalysis, StaticTolerance},
};

const POSITION: f64 = 1e-12;
const STATE: f64 = 1e-11;
const PLASTIC: f64 = 1e-10;
const SECTION: f64 = 0.3 * 0.25;
const YOUNG: f64 = 2e7;
const POINTS: usize = 8 + 8 + 1;
const WIDTH: usize = 12 + 117 + 6 * POINTS;
const LOADED: usize = 10;

fn plastic(elastic_tangent: bool) -> StressMaterial {
    StressMaterial::Plastic(
        VonMisesPlastic::new(Elastic::new(YOUNG, 0.3, 100.).unwrap(), 5e-3)
            .unwrap()
            .with_elastic_tangent(elastic_tangent),
    )
}

fn build(case: usize, elastic_tangent: bool) -> DeformationModel {
    let visco = || StressMaterial::ViscoNewton(Viscous::new(200., 80.).unwrap());
    let material = match case {
        0 => plastic(elastic_tangent),
        1 => StressMaterial::parallel(plastic(elastic_tangent), visco()).unwrap(),
        _ => StressMaterial::parallel(visco(), plastic(elastic_tangent)).unwrap(),
    };
    let mut m = DeformationModel::new(material).unwrap();
    if case > 0 {
        let mut material = m.material().clone();
        material.set_density(100.).unwrap();
        m = DeformationModel::new(material).unwrap();
    }
    // The table holds the commits of the compiled solvers.
    m.set_compiled_quirks(true);
    m.set_automatic_gravity(Some((Vec3::new(0., -9.81, 0.), 1)))
        .unwrap();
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

fn plastic_strains(m: &DeformationModel) -> Vec<f64> {
    (0..3)
        .flat_map(|e| m.point_data(e).unwrap().to_vec())
        .collect()
}

// One operation of the fixture; None for the initial row.
fn apply(m: &mut DeformationModel, row: &[f64]) -> Option<NewtonReport> {
    let max_iterations = row[4] as usize;
    let one = NewtonReport {
        iterations: 1,
        converged: true,
    };
    match row[1] {
        0. => None,
        1. | 2. => Some(
            m.solve_static(StaticAnalysis::Nonlinear {
                max_iterations,
                tolerance: if row[1] == 1. {
                    StaticTolerance::default()
                } else {
                    StaticTolerance::Residual(row[5])
                },
            })
            .unwrap(),
        ),
        3. => Some(
            m.step_euler_implicit(
                row[6],
                ImplicitSettings {
                    max_iterations,
                    state_tolerance: row[5],
                    ..ImplicitSettings::default()
                },
            )
            .unwrap(),
        ),
        5. => {
            m.solve_static_linear().unwrap();
            Some(one)
        }
        _ => {
            m.step_euler_implicit_linearized(row[6]).unwrap();
            Some(one)
        }
    }
}

#[test]
fn point_data_replay() {
    replay(include_str!("field-point-data.csv"), true);
}

#[test]
fn consistent_tangent_replay() {
    let solves = |table: &str| -> f64 {
        table
            .lines()
            .map(|l| {
                l.split(',')
                    .map(|v| v.parse().unwrap())
                    .collect::<Vec<f64>>()
            })
            .filter(|r| r[0] == 0. && r[11] == 1. && r[1] < 3.)
            .map(|r| r[10])
            .sum()
    };
    let table = include_str!("field-plastic-newton.csv");
    replay(table, false);
    // The converged static loops, some of them yielding, take a third of the solves.
    let elastic = solves(include_str!("field-point-data.csv"));
    assert!(3. * solves(table) < elastic, "{} {elastic}", solves(table));
}

fn replay(table: &str, elastic_tangent: bool) {
    let rows: Vec<Vec<f64>> = table
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 11 + 31 + 23);
    let (mut worst_position, mut worst_state, mut worst_residual, mut worst_plastic) =
        (0f64, 0f64, 0f64, 0f64);
    let (mut converged, mut exhausted) = (0, 0);
    for case in 0..3 {
        let case_rows: Vec<&Vec<f64>> = rows.iter().filter(|r| r[0] == case as f64).collect();
        let mut m = build(case, elastic_tangent);
        let reference = flat(m.positions());
        let scale_x = largest(&case_rows, 12..51, None);
        let scale_dx = largest(&case_rows, 12..51, Some(&reference));
        let scale_v = largest(&case_rows, 51..90, None);
        let scale_f = largest(&case_rows, 90..129, None).max(YOUNG * SECTION);
        let scale_p = largest(&case_rows, 129..WIDTH, None);
        assert!(scale_p > 1e-3, "case {case} stays elastic");
        for row in &case_rows {
            assert_eq!(row.len(), WIDTH);
            m.set_load(LOADED, Vec3::new(row[7], row[8], row[9]))
                .unwrap();
            let what = format!("case {case} kind {} step {}", row[1], row[2]);
            if let Some(r) = apply(&mut m, row) {
                let expected = NewtonReport {
                    iterations: row[10] as usize,
                    converged: row[11] == 1.,
                };
                assert_eq!(r, expected, "{what}");
                if (1. ..=3.).contains(&row[1]) {
                    if r.converged {
                        converged += 1;
                    } else {
                        exhausted += 1;
                    }
                }
            }
            assert!((m.time() - row[3]).abs() < 1e-15, "{what}");
            let x = flat(m.positions());
            let v = flat(m.velocities());
            let f = flat(&m.residual().unwrap());
            for i in 0..39 {
                let ex = (x[i] - row[12 + i]).abs();
                worst_position = worst_position.max(ex / scale_x);
                assert!(ex <= POSITION * scale_x, "{what} x {i}");
                let edx = ex / scale_dx;
                let ev = (v[i] - row[51 + i]).abs() / scale_v;
                let ef = (f[i] - row[90 + i]).abs() / scale_f;
                worst_state = worst_state.max(edx.max(ev));
                worst_residual = worst_residual.max(ef);
                assert!(edx <= STATE, "{what} dx {i}: {} vs {}", x[i], row[12 + i]);
                assert!(ev <= STATE, "{what} v {i}: {} vs {}", v[i], row[51 + i]);
                assert!(ef <= POSITION, "{what} F {i}: {} vs {}", f[i], row[90 + i]);
            }
            for (i, p) in plastic_strains(&m).iter().enumerate() {
                let ep = (p - row[129 + i]).abs() / scale_p;
                worst_plastic = worst_plastic.max(ep);
                assert!(ep <= PLASTIC, "{what} plastic {i}: {p} vs {}", row[129 + i]);
            }
        }
    }
    assert!(
        converged >= 10 && exhausted >= 10,
        "{converged} {exhausted}"
    );
    println!("elastic tangent {elastic_tangent}: largest scaled error {worst_position:e} in positions, {worst_state:e} in displacements and velocities, {worst_residual:e} in residuals, {worst_plastic:e} in plastic strains");
}
