//! Nonlinear ChFEModelThermal tetrahedra from src/tests/rust/thermal-implicit.sh.

use chrono_rs::{
    linear::LinearError,
    math::Vec3,
    thermal::{Error, ThermalMesh},
};

const TABLE: &[(f64, f64)] = &[(0., 0.16), (250., 0.17), (300., 0.11)];

fn block(nonlinear: usize) -> ThermalMesh {
    let mut mesh = ThermalMesh::default();
    for (x, t) in [Vec3::X, Vec3::Y, Vec3::Z, Vec3::ZERO, -Vec3::Z]
        .into_iter()
        .zip([100., 230., 300., 260., 390.])
    {
        mesh.add_node(x * 0.5, t, x == Vec3::X).unwrap();
    }
    for ids in [[0, 1, 2, 3], [1, 0, 4, 3]] {
        let i = mesh.add_tetra(ids, 0.16, 1000., 1.11).unwrap();
        if i < nonlinear {
            mesh.set_conductivity_curve(i, Some(TABLE)).unwrap();
        }
    }
    mesh
}

fn close(actual: f64, expected: f64, tolerance: f64) {
    assert!(
        (actual - expected).abs() < tolerance,
        "{actual} != {expected}"
    );
}

#[test]
fn changing_conductivity_matches_chrono_implicit_corrections() {
    let rows: Vec<Vec<f64>> = include_str!("thermal-implicit.csv")
        .lines()
        .map(|s| s.split(',').map(|x| x.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 108);
    for (kind, case) in rows.chunks(36).enumerate() {
        let mut mesh = block(kind);
        let mut time = 0.;
        for (i, row) in case.iter().enumerate() {
            assert_eq!(row.len(), 43);
            let step = i + 1;
            let dt = match step {
                1..=12 => 50.,
                13..=24 => 25.,
                _ => 100.,
            };
            time += dt;
            assert_eq!(&row[..4], &[kind as f64, step as f64, dt, time]);
            mesh.set_power(1, row[4]).unwrap();
            mesh.set_power(4, row[5]).unwrap();
            let previous = mesh.thermal_energy().unwrap();
            let old = [0, 1, 2, 3, 4].map(|node| mesh.temperature(node).unwrap());
            let result = mesh.step_implicit(dt, 40, 1e-8).unwrap();
            assert_eq!(result.iterations as f64, row[6], "case {kind}, step {step}");
            close(result.residual, row[7], 1e-10);
            assert!(result.residual < 1e-8);
            let b = result.balance;
            assert_eq!(b.thermal_energy, mesh.thermal_energy().unwrap());
            close(b.thermal_energy, row[8], 1e-9);
            let input = row[4] + row[5] + b.reactions[0];
            close(b.thermal_energy - previous, dt * input, 4.1e-8);
            for (node, initial) in old.into_iter().enumerate() {
                close(mesh.temperature(node).unwrap(), row[9 + node], 1e-10);
                close(b.rates[node], (row[9 + node] - initial) / dt, 1e-11);
                close(b.reactions[node], row[14 + node], 1e-10);
            }
            for j in 0..2 {
                let fluxes = mesh.heat_flux_samples(j).unwrap();
                let mut average = Vec3::ZERO;
                for (point, q) in fluxes.into_iter().enumerate() {
                    for (axis, v) in [q.x, q.y, q.z].into_iter().enumerate() {
                        close(v, row[19 + 12 * j + 3 * point + axis], 1e-10);
                    }
                    average += 0.25 * q;
                }
                assert!((average - mesh.heat_flux(j).unwrap()).norm() < 1e-10);
            }
        }
    }
}

#[test]
fn consistent_capacity_and_strict_pre_solve_test() {
    let mut mesh = ThermalMesh::default();
    for p in [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z] {
        mesh.add_node(p, 0., p.z == 0.).unwrap();
    }
    // Volume 1/6, free C_33=0.8 J/K and K_33=1 W/K. Imposed
    // temperatures do not change, but each support stores C_i3*dT.
    mesh.add_tetra([0, 1, 2, 3], 6., 4., 12.).unwrap();
    assert_eq!(mesh.step_implicit(1., 1, 1e-9).unwrap().iterations, 0);
    mesh.set_power(3, 1.8).unwrap();
    assert!(mesh.step_implicit(1., 1, 1.8).is_err());
    assert_eq!(mesh.temperature(3), Some(0.));
    let result = mesh.step_implicit(1., 2, 1e-9).unwrap();
    assert_eq!(result.iterations, 1);
    close(mesh.temperature(3).unwrap(), 1., 1e-14);
    for (value, expected) in result
        .balance
        .reactions
        .into_iter()
        .zip([-0.6, 0.4, 0.4, 0.])
    {
        close(value, expected, 1e-14);
    }
    close(result.balance.thermal_energy, 2., 1e-14);
}

#[test]
fn rejected_inputs_and_nonconvergence_leave_state_and_curve_unchanged() {
    let mut mesh = block(1);
    let before = mesh.heat_flux_samples(0).unwrap();
    for points in [
        &[][..],
        &[(0., -1.)],
        &[(0., 0.)],
        &[(0., f64::NAN)],
        &[(f64::INFINITY, 1.)],
        &[(1., 2.), (1., 3.)],
    ] {
        assert_eq!(
            mesh.set_conductivity_curve(0, Some(points)),
            Err(Error::InvalidMaterial)
        );
    }
    assert!(mesh.set_conductivity_curve(2, Some(TABLE)).is_err());
    assert!(mesh.heat_flux_samples(2).is_none());
    for (dt, n, tol) in [
        (0., 10, 1.),
        (1., 0, 1.),
        (1., 100_001, 1.),
        (1., 10, f64::NAN),
        (1., 10, 0.),
    ] {
        assert_eq!(
            mesh.step_implicit(dt, n, tol).unwrap_err(),
            Error::InvalidStep
        );
    }
    assert_eq!(
        mesh.step_implicit(50., 2, 1e-10).unwrap_err(),
        Error::Solve(LinearError::NoConvergence)
    );
    assert_eq!(mesh.step_direct(1.), Err(Error::InvalidMaterial));
    assert_eq!(mesh.heat_flux_samples(0), Some(before));
    assert_eq!(mesh.temperature(1), Some(230.));
    mesh.set_conductivity_curve(0, None).unwrap();
    assert_eq!(mesh.heat_flux_samples(0), block(0).heat_flux_samples(0));
    mesh.step_direct(1.).unwrap();
}

#[test]
fn one_cell_clamps_the_curve_and_retains_the_fixed_heater() {
    let mut mesh = ThermalMesh::default();
    for p in [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z] {
        mesh.add_node(p, 4. * p.x, true).unwrap();
    }
    mesh.add_tetra([0, 1, 2, 3], 6., 4., 12.).unwrap();
    mesh.set_power(1, 4.).unwrap();
    mesh.set_conductivity_curve(0, Some(&[(2., 3.), (1., 1.)]))
        .unwrap();
    // Only the point closest to vertex 1 exceeds 2, others are below 1.
    let q = mesh.heat_flux_samples(0).unwrap();
    assert_eq!(
        q,
        [-4. * Vec3::X, -4. * Vec3::X, -4. * Vec3::X, -12. * Vec3::X]
    );
    let result = mesh.step_implicit(1., 1, 1e-8).unwrap();
    assert_eq!(result.iterations, 0);
    assert_eq!(result.residual, 0.);
    // K*T = (-1, 1, 0, 0) W. Supports extract the full applied power.
    assert_eq!(result.balance.reactions, [-1., -3., 0., 0.]);
    mesh.add_node(-Vec3::X, 42., false).unwrap();
    assert_eq!(
        mesh.step_implicit(1., 10, 1e-8).unwrap_err(),
        Error::InvalidNode
    );
}
