//! Coupled TET4 loads and tangents from field-thermoelastic.sh.
use chrono_rs::{
    linear::LinearError,
    math::Vec3,
    mesh_io::MeshData,
    thermoelastic::{Loads, Material, State},
};

const DT: f64 = 1. / 64.;
const MAT: Material = Material {
    young: 4000.,
    poisson: 0.3,
    density: 4.,
    specific_heat: 2.,
    conductivity: 5.,
    expansion: 0.0025,
    reference_temperature: 20.,
};

fn mesh() -> MeshData {
    MeshData {
        points: vec![Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z, Vec3::new(1., 1., 1.)],
        tetrahedra: vec![[1, 2, 3, 0], [1, 3, 2, 4]],
        ..MeshData::default()
    }
}

fn initial() -> State {
    State {
        temperature: vec![20.; 5],
        displacement: vec![Vec3::ZERO; 5],
        velocity: vec![Vec3::ZERO; 5],
    }
}

fn near(value: f64, expected: f64, tol: f64) {
    assert!((value - expected).abs() <= tol, "{value} vs {expected}");
}

fn near3(value: Vec3, row: &[f64], tol: f64) {
    for (v, &expected) in [value.x, value.y, value.z].into_iter().zip(row) {
        near(v, expected, tol);
    }
}

#[test]
fn coupled_motion_heating_and_cooldown() {
    let mesh = mesh();
    let mut rows = include_str!("field-thermoelastic.csv").lines();
    // Integral of each shape function times density. The tetrahedra
    // share nodes 1,2,3 and have volumes 1/6 and 1/3 respectively.
    let mass = [1. / 6., 0.5, 0.5, 0.5, 1. / 3.];
    for kind in 0..=1 {
        let material = Material {
            expansion: f64::from(kind) * MAT.expansion,
            ..MAT
        };
        let mut previous = initial();
        for step in 1..=32 {
            let row: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|v| v.parse().unwrap())
                .collect();
            assert_eq!(row.len(), 76);
            assert_eq!(
                &row[..3],
                &[f64::from(kind), f64::from(step), f64::from(step) * DT]
            );
            let mut prescribed = [None; 5];
            prescribed[0] = Some(20. + 0.25 * f64::from(step.min(32 - step)));
            let heat = if step <= 16 {
                [0., 0., 0., 20., 12.]
            } else {
                [0.; 5]
            };
            let mut forces = [Vec3::ZERO; 5];
            if (9..=24).contains(&step) {
                forces[4] = Vec3::new(1., -1.5, -0.5);
            }
            let loads = Loads {
                fixed: &[true, true, true, false, false],
                prescribed: &prescribed,
                heat: &heat,
                forces: &forces,
            };
            let result = material
                .step(&mesh, &previous, loads, DT, 1e-11, 40)
                .unwrap();
            let state = result.state;
            let mut balance = Vec3::ZERO;
            let mut thermal = 0.;
            for i in 0..5 {
                let r = &row[3 + 11 * i..];
                near(state.temperature[i], r[0], 1e-12);
                near(result.heat_reactions[i], r[1], 2e-12);
                near3(state.displacement[i], &r[2..], 1e-13);
                near3(state.velocity[i], &r[5..], 2e-12);
                near3(result.reactions[i], &r[8..], 5e-11);
                balance += (state.velocity[i] - previous.velocity[i]) * mass[i]
                    - (forces[i] + result.reactions[i]) * DT;
                thermal +=
                    (state.temperature[i] - previous.temperature[i]) * mass[i] * MAT.specific_heat
                        - (heat[i] + result.heat_reactions[i]) * DT;
            }
            near(balance.norm(), 0., 1e-13);
            near(thermal, 0., 1e-13);
            for i in 0..2 {
                let r = &row[58 + 9 * i..];
                near3(result.flux[i], r, 1e-12);
                for (&s, &expected) in result.stress[i].iter().zip(&r[3..]) {
                    near(s, expected, 1e-10);
                }
            }
            if step == 8 {
                // Both cases have identical heating. The applied mechanical
                // load starts at step 9, so only expansion can move node 4.
                assert_eq!(state.displacement[4].norm() > 0.001, kind == 1);
            }
            previous = state;
        }
    }
    assert_eq!(rows.next(), None);
}

#[test]
fn free_thermal_stretch_is_stress_free_after_finite_rotation() {
    let mesh = mesh();
    let mut state = initial();
    state.temperature.fill(120.);
    // 25% isotropic stretch followed by a quarter turn about z.
    for (u, &p) in state.displacement.iter_mut().zip(&mesh.points) {
        *u = Vec3::new(-p.y, p.x, p.z) * 1.25 - p;
    }
    let loads = Loads {
        fixed: &[false; 5],
        prescribed: &[None; 5],
        heat: &[0.; 5],
        forces: &[Vec3::ZERO; 5],
    };
    let step = MAT.step(&mesh, &state, loads, DT, 1e-10, 5).unwrap();
    assert_eq!(step.iterations, 0);
    assert_eq!(step.state, state);
    assert_eq!(step.flux, [Vec3::ZERO; 2]);
    assert!(step.stress.iter().flatten().all(|s| s.abs() < 1e-10));

    // With all nodes clamped at the reference coordinates the same
    // heating produces isotropic compression. The net force is zero.
    state.displacement.fill(Vec3::ZERO);
    let step = MAT
        .step(
            &mesh,
            &state,
            Loads {
                fixed: &[true; 5],
                ..loads
            },
            DT,
            1e-10,
            5,
        )
        .unwrap();
    let compression = 0.5 * (1. / 1.25_f64.powi(2) - 1.) * MAT.young / (1. - 2. * MAT.poisson);
    for stress in step.stress {
        for &s in &stress[..3] {
            near(s, compression, 1e-10);
        }
        assert_eq!(stress[3..], [0.; 3]);
    }
    near(
        step.reactions.iter().fold(Vec3::ZERO, |a, &b| a + b).norm(),
        0.,
        1e-10,
    );
}

#[test]
fn failures_leave_the_input_state_available_for_retry() {
    let mesh = mesh();
    let state = initial();
    let loads = Loads {
        fixed: &[true, true, true, false, false],
        prescribed: &[None; 5],
        heat: &[0., 0., 0., 20., 12.],
        forces: &[Vec3::ZERO; 5],
    };
    let failed = MAT.step(&mesh, &state, loads, DT, 1e-11, 1).unwrap_err();
    assert_eq!(failed, LinearError::NoConvergence);
    assert_eq!(state, initial());
    assert!(MAT.step(&mesh, &state, loads, DT, 1e-11, 40).is_ok());
    for bad in [
        Material {
            poisson: 0.5,
            ..MAT
        },
        Material {
            expansion: f64::NAN,
            ..MAT
        },
        Material {
            specific_heat: 0.,
            ..MAT
        },
        Material {
            density: f64::MAX,
            ..MAT
        },
    ] {
        assert!(bad.step(&mesh, &state, loads, DT, 1e-9, 20).is_err());
    }
    for invalid in [
        Loads {
            heat: &[0.; 4],
            ..loads
        },
        Loads {
            prescribed: &[Some(-400.); 5],
            ..loads
        },
    ] {
        assert!(MAT.step(&mesh, &state, invalid, DT, 1e-9, 20).is_err());
    }
    let mut inverted = state.clone();
    inverted.velocity[3] = Vec3::Z * (-2. / DT);
    assert_eq!(
        MAT.step(&mesh, &inverted, loads, DT, 1e-9, 20).unwrap_err(),
        LinearError::NumericalBreakdown
    );
}

#[test]
fn uniform_reference_temperature_and_rigid_translation_remain_exact() {
    let mut mesh = mesh();
    // The tetrahedral mesh importer may supply either orientation.
    mesh.tetrahedra[0].swap(0, 1);
    let mat = Material {
        young: 210e9,
        expansion: 12e-6,
        reference_temperature: 293.15,
        ..MAT
    };
    let mut state = initial();
    state.temperature.fill(mat.reference_temperature);
    state.velocity.fill(Vec3::new(1., -2., 3.));
    let loads = Loads {
        fixed: &[false; 5],
        prescribed: &[None; 5],
        heat: &[0.; 5],
        forces: &[Vec3::ZERO; 5],
    };
    let step = mat.step(&mesh, &state, loads, DT, 1e-12, 2).unwrap();
    assert_eq!(step.iterations, 0);
    assert_eq!(step.state.temperature, state.temperature);
    assert_eq!(step.state.velocity, state.velocity);
    assert_eq!(step.state.displacement, [state.velocity[0] * DT; 5]);
    assert_eq!(step.stress, [[0.; 6]; 2]);
    assert_eq!(step.reactions, [Vec3::ZERO; 5]);
}
