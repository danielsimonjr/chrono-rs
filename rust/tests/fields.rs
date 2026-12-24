//! Scalar field checks on a unit cube of six equal straight C3D10 tetrahedra.
//! The lateral faces are insulated in all four problems.

use chrono_rs::{diffusion::gradient, field::Field, math::Vec3, mesh_io::MeshData};

fn cube() -> MeshData {
    MeshData::abaqus_quadratic(include_str!("../web/quadratic.inp")).unwrap()
}

fn top_flux(mesh: &MeshData, flux: f64) -> Vec<f64> {
    let faces: Vec<_> = mesh
        .quadratic_boundary()
        .unwrap()
        .into_iter()
        .filter(|f| f.iter().all(|i| mesh.sets["TOP"].contains(i)))
        .collect();
    assert_eq!(faces.len(), 2);
    let source = mesh.quadratic_surface_flux(&faces, flux).unwrap();
    assert!((source.iter().sum::<f64>() - flux).abs() < 1e-12);
    source
}

// Independent integrals of the ten Lagrange shape functions. Each cell
// has volume 1/6. Corner integrals are -V/20 and edge integrals are V/5.
fn volume_weights(mesh: &MeshData) -> Vec<f64> {
    let mut weights = vec![0.; mesh.points.len()];
    for nodes in &mesh.quadratic {
        for (local, &global) in nodes.iter().enumerate() {
            weights[global] += if local < 4 { -1. / 120. } else { 1. / 30. };
        }
    }
    weights
}

fn near(actual: f64, expected: f64) {
    assert!((actual - expected).abs() < 1e-8, "{actual} vs {expected}");
}

#[test]
fn parallel_plates_match_capacitor_energy_charge_and_electric_field() {
    let mesh = cube();
    let epsilon = 2.;
    let voltage = 3.;
    let field = Field::new(&mesh, epsilon, 0.).unwrap();
    let mut potential = vec![None; mesh.points.len()];
    for &i in &mesh.sets["BASE"] {
        potential[i] = Some(0.);
    }
    for &i in &mesh.sets["TOP"] {
        potential[i] = Some(voltage);
    }
    let result = field
        .solve(&potential, &vec![0.; mesh.points.len()], None, 1e-12, 200)
        .unwrap();

    // A = 1 m², d = 1 m, so capacitance ε A/d equals ε numerically.
    near(result.energy, 0.5 * epsilon * voltage * voltage);
    let charge = |set: &str| {
        mesh.sets[set]
            .iter()
            .map(|&i| result.reactions[i])
            .sum::<f64>()
    };
    near(charge("TOP"), epsilon * voltage);
    near(charge("BASE"), -epsilon * voltage);
    for (i, p) in mesh.points.iter().enumerate() {
        near(result.values[i], voltage * p.z);
        if potential[i].is_none() {
            near(result.reactions[i], 0.);
        }
    }
    for element in 0..mesh.quadratic.len() {
        let electric = -gradient(&mesh, &result.values, element, [0.1, 0.2, 0.3, 0.4]).unwrap();
        near((electric + voltage * Vec3::Z).norm(), 0.);
    }
}

#[test]
fn steady_surface_heating_balances_the_sink() {
    let mesh = cube();
    let field = Field::new(&mesh, 2., 4.).unwrap();
    let mut temperature = vec![None; mesh.points.len()];
    for &i in &mesh.sets["BASE"] {
        temperature[i] = Some(10.);
    }
    let source = top_flux(&mesh, 4.);
    let result = field
        .solve(&temperature, &source, None, 1e-12, 200)
        .unwrap();
    for (i, p) in mesh.points.iter().enumerate() {
        near(result.values[i], 10. + 2. * p.z);
    }
    near(
        mesh.sets["BASE"].iter().map(|&i| result.reactions[i]).sum(),
        -4.,
    );
}

#[test]
fn uniform_volume_source_has_parabolic_profile() {
    let mesh = cube();
    let field = Field::new(&mesh, 2., 0.).unwrap();
    let mut prescribed = vec![None; mesh.points.len()];
    for &i in mesh.sets["BASE"].iter().chain(&mesh.sets["TOP"]) {
        prescribed[i] = Some(0.);
    }
    // With k=2 and a source of 4 per unit volume, -k u'' = 4.
    let source: Vec<_> = volume_weights(&mesh).into_iter().map(|w| 4. * w).collect();
    let result = field.solve(&prescribed, &source, None, 1e-12, 200).unwrap();
    for (i, p) in mesh.points.iter().enumerate() {
        near(result.values[i], p.z * (1. - p.z));
    }
    for set in ["BASE", "TOP"] {
        near(
            mesh.sets[set].iter().map(|&i| result.reactions[i]).sum(),
            -2.,
        );
    }
}

#[test]
fn heat_gain_equals_flux_integrated_over_time() {
    let mesh = cube();
    let capacity = 4.;
    let dt = 0.5;
    let field = Field::new(&mesh, 2., capacity).unwrap();
    let source = top_flux(&mesh, 4.);
    // T = 299.5 + z² + t satisfies C ∂T/∂t = k ∇²T and k ∂T/∂z = 4 on top.
    // Backward Euler and the quadratic basis represent this solution exactly.
    let previous: Vec<_> = mesh.points.iter().map(|p| 299.5 + p.z * p.z).collect();
    let prescribed = vec![None; mesh.points.len()];
    let result = field
        .solve(&prescribed, &source, Some((&previous, dt)), 1e-12, 200)
        .unwrap();
    let mut stored = 0.;
    for (i, w) in volume_weights(&mesh).into_iter().enumerate() {
        let change = result.values[i] - previous[i];
        near(change, dt);
        near(result.reactions[i], 0.);
        stored += capacity * w * change;
    }
    near(stored, 4. * dt);
}
