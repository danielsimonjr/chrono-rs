//! Replays field-newton.csv: the mesh of field-model.csv (a
//! ChFEModelDeformation over two ChFieldElementHexahedron8 and one
//! ChFieldElementTetrahedron4 in a ChSystemNSC with ChSolverSparseLU) solved
//! by ChStaticNonLinearAnalysis, with the correction test of
//! DoStaticNonlinear and with SetResidualTolerance, and by 30 steps of
//! ChTimestepperEulerImplicit in two configurations, through
//! `chrono_rs::field::model::DeformationModel`.
//!
//! The iteration counts, the converged flags and the count of terminated
//! steps must match exactly. The norms that decide them stay at least 8 %
//! from their thresholds in the compiled run (printed by the generator),
//! far above the rounding of the compared states.
//!
//! Tolerances, declared before the comparison, relative to the largest
//! entry of the compared quantity over the whole case, as in
//! field_model.rs:
//! - positions: 1e-12;
//! - residuals: 1e-12 of E A, the Young modulus times the section
//!   0.3 m × 0.25 m (the stress rounds at ε E even where the sum cancels);
//! - displacements from the reference and velocities: 1e-11. Each solve
//!   divides by a system matrix with a condition number of about 1e4, and
//!   the compiled solver orders the unknowns by node address, so its pivots
//!   differ from the natural order of the Rust LU. A Newton loop contracts
//!   the rounding of its earlier iterations, so it does not add up over the
//!   iterations. The largest measured values are printed.
use chrono_rs::{
    constrained_hht::ImplicitSettings,
    field::{
        model::{DeformationModel, NewtonReport},
        stress::{Elastic, StressMaterial, Viscous},
    },
    math::Vec3,
    truss::{StaticAnalysis, StaticTolerance},
};

const POSITION: f64 = 1e-12;
const STATE: f64 = 1e-11;
const SECTION: f64 = 0.3 * 0.25;
const WIDTH: usize = 12 + 117;

fn build(case: usize) -> DeformationModel {
    let (material, gravity) = match case {
        0 => (
            StressMaterial::NeoHookean(Elastic::new(1e6, 0.3, 800.).unwrap()),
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
fn newton_replay() {
    let rows: Vec<Vec<f64>> = include_str!("field-newton.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 8 + 31 + 31);
    let (mut worst_position, mut worst_state, mut worst_residual) = (0f64, 0f64, 0f64);
    let (mut converged, mut exhausted) = (0, 0);
    for case in 0..3 {
        let case_rows: Vec<&Vec<f64>> = rows.iter().filter(|r| r[0] == case as f64).collect();
        let mut m = build(case);
        let reference = flat(m.positions());
        let scale_x = largest(&case_rows, 12..51, None);
        let scale_dx = largest(&case_rows, 12..51, Some(&reference));
        let scale_v = largest(&case_rows, 51..90, None);
        let young = [1e6, 1e7, 2e7][case];
        let scale_f = largest(&case_rows, 90..129, None).max(young * SECTION);
        let mut terminated = 0;
        for row in &case_rows {
            assert_eq!(row.len(), WIDTH);
            m.set_load(12, Vec3::new(row[6], row[7], row[8])).unwrap();
            let max_iterations = row[4] as usize;
            let report = match row[1] {
                0. => None,
                1. => Some(
                    m.solve_static(StaticAnalysis::Nonlinear {
                        max_iterations,
                        tolerance: StaticTolerance::default(),
                    })
                    .unwrap(),
                ),
                2. => Some(
                    m.solve_static(StaticAnalysis::Nonlinear {
                        max_iterations,
                        tolerance: StaticTolerance::Residual(row[5]),
                    })
                    .unwrap(),
                ),
                _ => {
                    let settings = ImplicitSettings {
                        max_iterations,
                        state_tolerance: row[5],
                        ..ImplicitSettings::default()
                    };
                    let dt = if case == 1 { 1e-2 } else { 5e-3 };
                    let r = m.step_euler_implicit(dt, settings).unwrap();
                    terminated += usize::from(!r.converged);
                    Some(r)
                }
            };
            let what = format!("case {case} kind {} step {}", row[1], row[2]);
            if let Some(r) = report {
                assert_eq!(
                    r,
                    NewtonReport {
                        iterations: row[9] as usize,
                        converged: row[10] == 1.
                    },
                    "{what}"
                );
                if r.converged {
                    converged += 1;
                } else {
                    exhausted += 1;
                }
            }
            assert_eq!(terminated, row[11] as usize, "{what}");
            assert!((m.time() - row[3]).abs() < 1e-15, "{what}");
            let x = flat(m.positions());
            let v = flat(m.velocities());
            let f = flat(&m.residual().unwrap());
            for i in 0..39 {
                let ex = (x[i] - row[12 + i]).abs();
                worst_position = worst_position.max(ex / scale_x);
                assert!(
                    ex <= POSITION * scale_x,
                    "{what} x {i}: {} vs {}",
                    x[i],
                    row[12 + i]
                );
                let edx = ex / scale_dx;
                let ev = (v[i] - row[51 + i]).abs() / scale_v;
                let ef = (f[i] - row[90 + i]).abs() / scale_f;
                worst_state = worst_state.max(edx.max(ev));
                worst_residual = worst_residual.max(ef);
                assert!(edx <= STATE, "{what} dx {i}: {} vs {}", x[i], row[12 + i]);
                assert!(ev <= STATE, "{what} v {i}: {} vs {}", v[i], row[51 + i]);
                assert!(ef <= POSITION, "{what} F {i}: {} vs {}", f[i], row[90 + i]);
            }
        }
    }
    // Both ends of each loop are reached.
    assert!(
        converged >= 10 && exhausted >= 10,
        "{converged} {exhausted}"
    );
    println!("field-newton: largest scaled error {worst_position:e} in positions, {worst_state:e} in displacements and velocities, {worst_residual:e} in residuals");
}

// Each rejection leaves the model as it was.
#[test]
fn rejections_keep_the_state() {
    let mut m = build(2);
    m.set_load(12, Vec3::new(0., -5000., 1000.)).unwrap();
    m.step_euler_implicit(5e-3, ImplicitSettings::default())
        .unwrap();
    let before = (m.positions().to_vec(), m.velocities().to_vec(), m.time());
    let same = |m: &DeformationModel| {
        assert_eq!(
            (m.positions().to_vec(), m.velocities().to_vec(), m.time()),
            before
        )
    };
    let refuse = ImplicitSettings {
        max_iterations: 1,
        accept_terminated: false,
        ..ImplicitSettings::default()
    };
    assert!(m.step_euler_implicit(5e-3, refuse).is_err());
    same(&m);
    for dt in [0., -1e-3, f64::NAN, f64::INFINITY] {
        assert!(m
            .step_euler_implicit(dt, ImplicitSettings::default())
            .is_err());
        same(&m);
    }
    for settings in [
        ImplicitSettings {
            max_iterations: 0,
            ..ImplicitSettings::default()
        },
        ImplicitSettings {
            max_iterations: 1_001,
            ..ImplicitSettings::default()
        },
        ImplicitSettings {
            state_tolerance: 0.,
            ..ImplicitSettings::default()
        },
        ImplicitSettings {
            state_tolerance: f64::NAN,
            ..ImplicitSettings::default()
        },
    ] {
        assert!(m.step_euler_implicit(5e-3, settings).is_err());
        same(&m);
    }
    for analysis in [
        StaticAnalysis::Nonlinear {
            max_iterations: 1_001,
            tolerance: StaticTolerance::default(),
        },
        StaticAnalysis::Nonlinear {
            max_iterations: 5,
            tolerance: StaticTolerance::Residual(0.),
        },
        StaticAnalysis::Nonlinear {
            max_iterations: 5,
            tolerance: StaticTolerance::Correction {
                relative: -1.,
                absolute: 1e-8,
            },
        },
        StaticAnalysis::Nonlinear {
            max_iterations: 5,
            tolerance: StaticTolerance::Correction {
                relative: 1e-4,
                absolute: 0.,
            },
        },
    ] {
        assert!(m.solve_static(analysis).is_err());
        same(&m);
    }
    // The largest accepted iteration count runs.
    let mut light = build(0);
    light.set_load(12, Vec3::new(0., -1., 0.)).unwrap();
    let r = light
        .solve_static(StaticAnalysis::Nonlinear {
            max_iterations: 1_000,
            tolerance: StaticTolerance::default(),
        })
        .unwrap();
    assert!(r.converged && r.iterations < 1_000);
}
