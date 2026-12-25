//! Replays field-thermo-model.csv: ChFEModelThermal and
//! ChFEModelThermoDeformation on the mesh of field-model.csv (two
//! ChFieldElementHexahedron8 and one ChFieldElementTetrahedron4 of order 2)
//! in a ChSystemNSC with ChSolverSparseLU and ChTimestepperEulerImplicit,
//! through `chrono_rs::field::thermal_model`, and the element matrix of the
//! coupled model: its two cross blocks must be exactly zero.
//!
//! Iteration counts and converged flags must match exactly; the deciding
//! norms stay at least 7 % from the threshold in the compiled run.
//!
//! Tolerances, declared before the comparison, relative to the largest
//! entry of the compared quantity over the case:
//! - temperatures and positions: 1e-12;
//! - heat residuals: 1e-12 of k · 100 K · 1 m (the largest conductivity
//!   times the largest temperature difference times the mesh size), the
//!   size of the conduction terms that cancel in the sum;
//! - mechanical residuals: 1e-12 of E A, as in field_model.rs;
//! - displacements, velocities and temperature changes: 1e-11, for the
//!   condition number of about 1e4 of each solve (field_model.rs);
//! - element matrices: 1e-12 of the largest entry of each block.
use chrono_rs::{
    constrained_hht::ImplicitSettings,
    field::{
        conduction::{heat_krm, heat_loads},
        deformation::{internal_loads_expanded, krm_expanded, Expansion, FieldElement},
        fe_model::FieldModel,
        heat::{ThermalMaterial, ThermoelasticMaterial},
        model::NewtonReport,
        stress::{Elastic, StressMaterial, Viscous},
        thermal_model::{ThermalModel, ThermoDeformationModel},
    },
    math::Vec3,
};

const POSITION: f64 = 1e-12;
const STATE: f64 = 1e-11;
const SECTION: f64 = 0.3 * 0.25;

fn reference() -> Vec<Vec3> {
    let mut nodes = Vec::new();
    for i in 0..3 {
        for j in 0..2 {
            for k in 0..2 {
                let (fi, fj, fk) = (i as f64, j as f64, k as f64);
                nodes.push(Vec3::new(
                    0.5 * fi + 0.02 * fj * fk,
                    0.3 * fj + 0.01 * fi * fk,
                    0.25 * fk - 0.015 * fi * fj,
                ));
            }
        }
    }
    nodes.push(Vec3::new(1.25, 0.15, 0.12));
    nodes
}

fn id(i: usize, j: usize, k: usize) -> usize {
    4 * i + 2 * j + k
}

fn hexahedra() -> [[usize; 8]; 2] {
    std::array::from_fn(|i| {
        [
            id(i, 0, 0),
            id(i + 1, 0, 0),
            id(i + 1, 1, 0),
            id(i, 1, 0),
            id(i, 0, 1),
            id(i + 1, 0, 1),
            id(i + 1, 1, 1),
            id(i, 1, 1),
        ]
    })
}

const TETRAHEDRON: [usize; 4] = [10, 8, 9, 12];
const CLAMPED: [usize; 4] = [0, 1, 2, 3];

fn thermal_material() -> ThermalMaterial {
    ThermalMaterial::nonlinear(
        &[(250., 40.), (350., 55.), (450., 50.)],
        &[(250., 450.), (380., 520.), (500., 500.)],
        7800.,
    )
    .unwrap()
}

fn thermal_model() -> ThermalModel {
    let mut m = ThermalModel::new(thermal_material());
    for p in reference() {
        m.add_node(p, 300.).unwrap();
    }
    for h in hexahedra() {
        m.add_hexahedron(h).unwrap();
    }
    let t = m.add_tetrahedron(TETRAHEDRON).unwrap();
    m.set_quadrature_order(t, Some(2)).unwrap();
    for n in CLAMPED {
        m.set_temperature(n, 400.).unwrap();
        m.set_fixed(n, true).unwrap();
    }
    m.set_load(12, 80.).unwrap();
    m
}

fn coupled_material(case: usize) -> ThermoelasticMaterial {
    let neo = StressMaterial::NeoHookean(Elastic::new(1e7, 0.3, 1000.).unwrap());
    let stress = if case == 1 {
        neo
    } else {
        StressMaterial::parallel(
            neo,
            StressMaterial::ViscoNewton(Viscous::new(20., 8.).unwrap()),
        )
        .unwrap()
    };
    let mut m =
        ThermoelasticMaterial::new(stress, ThermalMaterial::linear(40., 500., 1000.).unwrap());
    m.set_density(900.).unwrap();
    m.set_expansion(2e-4).unwrap();
    m.set_rest_temperature(300.).unwrap();
    m
}

fn coupled_model(case: usize) -> ThermoDeformationModel {
    let mut m = ThermoDeformationModel::new(&coupled_material(case)).unwrap();
    for p in reference() {
        m.add_node(p, 300.).unwrap();
    }
    for h in hexahedra() {
        m.add_hexahedron(h).unwrap();
    }
    let t = m.add_tetrahedron(TETRAHEDRON).unwrap();
    m.set_quadrature_order(t, Some(2)).unwrap();
    for n in CLAMPED {
        m.set_temperature(n, 350.).unwrap();
        m.set_temperature_fixed(n, true).unwrap();
        m.set_fixed(n, true).unwrap();
    }
    m.set_automatic_gravity(Some((Vec3::new(0., -9.81, 0.), 1)))
        .unwrap();
    m.set_load(12, Vec3::new(0., -50., 20.)).unwrap();
    m.set_heat_load(12, 40.).unwrap();
    m
}

fn flat(v: &[Vec3]) -> Vec<f64> {
    v.iter().flat_map(|p| [p.x, p.y, p.z]).collect()
}

fn largest(rows: &[&Vec<f64>], range: std::ops::Range<usize>, base: Option<&[f64]>) -> f64 {
    rows.iter()
        .flat_map(|r| {
            r[range.clone()]
                .iter()
                .enumerate()
                .map(|(i, v)| (v - base.map_or(0., |b| b[i])).abs())
                .collect::<Vec<_>>()
        })
        .fold(f64::MIN_POSITIVE, f64::max)
}

#[derive(Default)]
struct Worst {
    value: f64,
    count: usize,
}

impl Worst {
    fn check(&mut self, actual: &[f64], expected: &[f64], scale: f64, tolerance: f64, what: &str) {
        assert_eq!(actual.len(), expected.len(), "{what}");
        for (i, (a, e)) in actual.iter().zip(expected).enumerate() {
            let error = (a - e).abs() / scale;
            assert!(error <= tolerance, "{what} {i}: {a} vs {e}");
            self.value = self.value.max(error / tolerance);
            self.count += 1;
        }
    }
}

fn rows() -> Vec<Vec<f64>> {
    include_str!("field-thermo-model.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

fn report(row: &[f64]) -> NewtonReport {
    NewtonReport {
        iterations: row[4] as usize,
        converged: row[5] == 1.,
    }
}

#[test]
fn thermal_model_replay() {
    let rows = rows();
    let case: Vec<&Vec<f64>> = rows.iter().filter(|r| r[0] == 0.).collect();
    assert_eq!(case.len(), 21);
    let settings = ImplicitSettings {
        max_iterations: 10,
        state_tolerance: 1e-7,
        ..ImplicitSettings::default()
    };
    let mut m = thermal_model();
    let start = vec![300.; 13];
    let scale_t = largest(&case, 6..19, None);
    let scale_dt = largest(&case, 6..19, Some(&start));
    let scale_q = largest(&case, 19..32, None).max(55. * 100.);
    let mut worst = Worst::default();
    for row in &case {
        assert_eq!(row.len(), 32);
        if row[1] == 3. {
            assert_eq!(m.step_euler_implicit(30., settings).unwrap(), report(row));
        }
        let what = format!("thermal step {}", row[2]);
        assert!((m.time() - row[3]).abs() < 1e-12, "{what}");
        let t = m.temperatures();
        worst.check(t, &row[6..19], scale_t, POSITION, &format!("{what} T"));
        let dt: Vec<f64> = t.iter().map(|x| x - 300.).collect();
        let expected: Vec<f64> = row[6..19].iter().map(|x| x - 300.).collect();
        worst.check(&dt, &expected, scale_dt, STATE, &format!("{what} dT"));
        worst.check(
            &m.residual().unwrap(),
            &row[19..32],
            scale_q,
            POSITION,
            &format!("{what} Q"),
        );
    }
    println!(
        "field-thermo-model thermal: {} values, largest error at {:.3} of its tolerance",
        worst.count, worst.value
    );
}

#[test]
fn coupled_model_replay() {
    let rows = rows();
    let mut worst = Worst::default();
    for case in 1..3 {
        let states: Vec<&Vec<f64>> = rows
            .iter()
            .filter(|r| r[0] == case as f64 && r[1] != 5.)
            .collect();
        assert_eq!(states.len(), if case == 1 { 31 } else { 11 });
        let settings = if case == 1 {
            ImplicitSettings {
                max_iterations: 10,
                state_tolerance: 1e-6,
                ..ImplicitSettings::default()
            }
        } else {
            ImplicitSettings::default()
        };
        let mut m = coupled_model(case);
        let reference = flat(&reference());
        let start = vec![300.; 13];
        let scale_t = largest(&states, 6..19, None);
        let scale_dt = largest(&states, 6..19, Some(&start));
        let scale_q = largest(&states, 19..32, None).max(40. * 100.);
        let scale_x = largest(&states, 32..71, None);
        let scale_dx = largest(&states, 32..71, Some(&reference));
        let scale_v = largest(&states, 71..110, None);
        let scale_f = largest(&states, 110..149, None).max(1e7 * SECTION);
        for row in &states {
            assert_eq!(row.len(), 149);
            if row[1] == 3. {
                assert_eq!(
                    m.step_euler_implicit(0.05, settings).unwrap(),
                    report(row),
                    "case {case} step {}",
                    row[2]
                );
            }
            let what = format!("case {case} step {}", row[2]);
            assert!((m.time() - row[3]).abs() < 1e-15, "{what}");
            let t = m.heat().temperatures();
            worst.check(t, &row[6..19], scale_t, POSITION, &format!("{what} T"));
            let dt: Vec<f64> = t.iter().map(|x| x - 300.).collect();
            let expected: Vec<f64> = row[6..19].iter().map(|x| x - 300.).collect();
            worst.check(&dt, &expected, scale_dt, STATE, &format!("{what} dT"));
            worst.check(
                &m.heat().residual().unwrap(),
                &row[19..32],
                scale_q,
                POSITION,
                &format!("{what} Q"),
            );
            let x = flat(m.mechanics().positions());
            worst.check(&x, &row[32..71], scale_x, POSITION, &format!("{what} x"));
            worst.check(&x, &row[32..71], scale_dx, STATE, &format!("{what} dx"));
            worst.check(
                &flat(m.mechanics().velocities()),
                &row[71..110],
                scale_v,
                STATE,
                &format!("{what} v"),
            );
            worst.check(
                &flat(&m.residual().unwrap()),
                &row[110..149],
                scale_f,
                POSITION,
                &format!("{what} F"),
            );
        }
        if case == 1 {
            check_element_matrix(&m, &rows, &mut worst);
        }
    }
    println!(
        "field-thermo-model coupled: {} values, largest error at {:.3} of its tolerance",
        worst.count, worst.value
    );
}

// The 16 × 16 tetrahedron matrices [T₁..T₄, x₁..x₄] for K, R and M at the
// end of case 1: thermal block from heat_krm, deformation block from
// krm_expanded, cross blocks exactly zero.
fn check_element_matrix(m: &ThermoDeformationModel, rows: &[Vec<f64>], worst: &mut Worst) {
    let matrices: Vec<&Vec<f64>> = rows.iter().filter(|r| r[0] == 1. && r[1] == 5.).collect();
    assert_eq!(matrices.len(), 3);
    let material = coupled_material(1);
    let x0 = reference();
    let shape = FieldElement::Tetrahedron4(TETRAHEDRON.map(|n| x0[n]));
    let x: Vec<Vec3> = TETRAHEDRON
        .iter()
        .map(|&n| m.mechanics().positions()[n])
        .collect();
    let v: Vec<Vec3> = TETRAHEDRON
        .iter()
        .map(|&n| m.mechanics().velocities()[n])
        .collect();
    let t: Vec<f64> = TETRAHEDRON
        .iter()
        .map(|&n| m.heat().temperatures()[n])
        .collect();
    let expansion = Expansion {
        temperatures: &t,
        coefficient: material.expansion(),
        rest: material.rest_temperature(),
    };
    for (k, row) in matrices.iter().enumerate() {
        assert_eq!(row.len(), 6 + 256);
        let h = &row[6..];
        let factors: [f64; 3] = std::array::from_fn(|i| f64::from(u8::from(i == k)));
        let thermal = heat_krm(
            &shape,
            &material.thermal,
            &t,
            factors[1],
            factors[2],
            Some(2),
        )
        .unwrap();
        let deformation = krm_expanded(
            &shape,
            &material.stress,
            &x,
            &v,
            Some(expansion),
            factors,
            Some(2),
        )
        .unwrap();
        let block = |r0: usize, c0: usize, size_r: usize, size_c: usize| -> Vec<f64> {
            (0..size_r)
                .flat_map(|i| (0..size_c).map(move |j| h[(r0 + i) * 16 + c0 + j]))
                .collect()
        };
        let scale = |b: &[f64]| b.iter().fold(f64::MIN_POSITIVE, |a, x| a.max(x.abs()));
        let tt = block(0, 0, 4, 4);
        let dd = block(4, 4, 12, 12);
        assert!(
            block(0, 4, 4, 12)
                .iter()
                .chain(&block(4, 0, 12, 4))
                .all(|&x| x == 0.),
            "cross block {k}"
        );
        // K has no thermal block: both sides must be zero there.
        worst.check(
            &thermal,
            &tt,
            scale(&tt),
            POSITION,
            &format!("matrix {k} thermal"),
        );
        worst.check(
            &deformation,
            &dd,
            scale(&dd),
            POSITION,
            &format!("matrix {k} deformation"),
        );
    }
}

// Rejections leave the state unchanged.
#[test]
fn rejections_keep_the_state() {
    let mut m = coupled_model(1);
    m.step_euler_implicit(0.05, ImplicitSettings::default())
        .unwrap();
    let before = format!("{m:?}");
    assert!(m
        .step_euler_implicit(0., ImplicitSettings::default())
        .is_err());
    let strict = ImplicitSettings {
        max_iterations: 1,
        accept_terminated: false,
        ..ImplicitSettings::default()
    };
    assert!(m.step_euler_implicit(0.05, strict).is_err());
    assert!(m.set_temperature(13, 300.).is_err());
    assert!(m.set_temperature(0, f64::NAN).is_err());
    assert!(m.set_heat_load(0, f64::INFINITY).is_err());
    assert!(m.add_tetrahedron([0, 1, 2, 13]).is_err());
    assert!(m.add_tetrahedron([0, 4, 2, 1]).is_err());
    assert!(m.set_quadrature_order(2, Some(99)).is_err());
    assert!(m.add_node(Vec3::new(f64::NAN, 0., 0.), 300.).is_err());
    assert!(m.add_node(Vec3::ZERO, f64::NAN).is_err());
    assert_eq!(format!("{m:?}"), before);
    let mut t = thermal_model();
    let before = format!("{t:?}");
    assert!(t
        .step_euler_implicit(-1., ImplicitSettings::default())
        .is_err());
    assert!(t.set_load(99, 1.).is_err());
    assert!(t.set_quadrature_order(0, Some(11)).is_err());
    assert_eq!(format!("{t:?}"), before);
}

/// PointComputeInternalLoads of ChFEModelThermal and
/// ChFEModelThermoDeformation: heat_loads and internal_loads_expanded of
/// each element, scattered to the free nodes after the nodal loads, give
/// the residuals of the replayed models exactly.
#[test]
fn element_loads_sum_to_the_model_residuals() {
    // The tetrahedron (element 2) integrates at order 2.
    let order = |id: usize| (id == 2).then_some(2);
    let m = thermal_model();
    let fixed: Vec<bool> = (0..m.node_count())
        .map(|n| m.node_data(n, 0).unwrap().is_fixed())
        .collect();
    let mut r: Vec<f64> = (0..m.node_count())
        .map(|n| {
            if fixed[n] {
                0.
            } else {
                m.node_data(n, 0).unwrap().load()[0]
            }
        })
        .collect();
    for (id, shape, nodes) in m.elements() {
        let t: Vec<f64> = nodes.iter().map(|&n| m.temperatures()[n]).collect();
        for (&n, q) in nodes
            .iter()
            .zip(heat_loads(shape, m.material(), &t, order(id)).unwrap())
        {
            if !fixed[n] {
                r[n] += q;
            }
        }
    }
    assert_eq!(r, m.residual().unwrap());

    let mut c = coupled_model(1);
    c.set_automatic_gravity(None).unwrap();
    let mech = c.mechanics();
    let mut r: Vec<Vec3> = (0..mech.node_count())
        .map(|n| {
            let d = mech.node_data(n, 0).unwrap();
            if d.is_fixed() {
                Vec3::ZERO
            } else {
                d.load3().unwrap()
            }
        })
        .collect();
    let material = c.material();
    for (id, shape, nodes) in mech.elements() {
        let x: Vec<Vec3> = nodes.iter().map(|&n| mech.positions()[n]).collect();
        let v: Vec<Vec3> = nodes.iter().map(|&n| mech.velocities()[n]).collect();
        let t: Vec<f64> = nodes.iter().map(|&n| c.heat().temperatures()[n]).collect();
        let expansion = Expansion {
            temperatures: &t,
            coefficient: material.expansion(),
            rest: material.rest_temperature(),
        };
        let fi =
            internal_loads_expanded(shape, &material.stress, &x, &v, Some(expansion), order(id))
                .unwrap();
        for (i, &n) in nodes.iter().enumerate() {
            if !mech.node_data(n, 0).unwrap().is_fixed() {
                r[n] += Vec3::new(fi[3 * i], fi[3 * i + 1], fi[3 * i + 2]) + Vec3::ZERO;
            }
        }
    }
    assert_eq!(r, c.residual().unwrap());
}
