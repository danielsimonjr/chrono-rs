//! Discrete force and fracture regressions for ChMatterPeriBB.
use chrono_rs::{
    math::Vec3,
    peridynamics::{Material, Node, System},
};

fn node(position: Vec3, velocity: Vec3, volume: f64, fixed: bool) -> Node {
    Node {
        position,
        velocity,
        volume,
        fixed,
        boundary: false,
    }
}

fn near(actual: Vec3, expected: Vec3) {
    assert!(
        (actual - expected).norm() < 1e-12,
        "{actual:?} vs {expected:?}"
    );
}

#[test]
fn damped_oblique_bond_uses_lumped_masses_and_new_velocity_for_position() {
    let axis = Vec3::new(0.6, 0.8, 0.);
    let gravity = -Vec3::Z * 3.;
    let material = Material {
        young: 25.,
        density: 2.,
        damping: 0.25,
        max_stretch: 1.,
    };
    let nodes = vec![
        node(Vec3::ZERO, Vec3::ZERO, 1., false),
        node(axis * 5., axis * 2. + Vec3::Z, 3., false),
    ];
    let mut model = System::new(nodes, material, 6., gravity).unwrap();
    // Both family volumes are 4. k = 6 E (1·3/4 + 3·1/4) / 5² = 9.
    // Only the axial part of relative velocity contributes to drag.
    let force = axis * 4.5;
    let response = model.response();
    near(response.forces[0], force);
    near(response.forces[1], -force);
    assert_eq!(response.elastic_energy, 0.);
    let loads = [Vec3::X * 2., -Vec3::Y * 6.];
    let dt = 0.01;
    assert_eq!(model.step(dt, &loads).unwrap(), 0);
    let va = (gravity + (force + loads[0]) / 2.) * dt;
    let vb = axis * 2. + Vec3::Z + (gravity + (-force + loads[1]) / 6.) * dt;
    let [a, b] = model.nodes() else {
        panic!("expected two nodes")
    };
    near(a.velocity, va);
    near(b.velocity, vb);
    near(a.position, va * dt);
    near(b.position, axis * 5. + vb * dt);
    assert_eq!(model.time(), dt);
}

const DT: f64 = 0.125;

// The central support has two neighbors. The left bond reaches 25%
// extension and the right reaches the exact 12.5% stretch threshold.
fn stretched_chain() -> System {
    let nodes = vec![
        node(Vec3::ZERO, -Vec3::X * 2., 1., false),
        node(Vec3::X, Vec3::ZERO, 1., true),
        node(Vec3::X * 2., Vec3::X, 1., false),
    ];
    let material = Material {
        young: 4.,
        density: 1.,
        damping: 0.,
        max_stretch: 0.125,
    };
    let mut model = System::new(nodes, material, 1.5, Vec3::ZERO).unwrap();
    assert_eq!(model.bonds().len(), 2);
    assert_eq!(model.step(DT, &[]).unwrap(), 0);
    model
}

#[test]
fn fracture_uses_the_intact_force_once_then_renormalizes_the_survivor() {
    let mut model = stretched_chain();
    let left = model
        .bonds()
        .iter()
        .position(|b| b.a == 0 || b.b == 0)
        .unwrap();
    let right = 1 - left;
    let response = model.response();
    // k = 6 E (1/2 + 1/3) = 20 for both bonds before fracture.
    assert_eq!(response.fractures, [left]);
    near(response.forces[0], Vec3::X * 5.);
    near(response.forces[1], -Vec3::X * 2.5);
    near(response.forces[2], -Vec3::X * 2.5);
    assert!((response.elastic_energy - 10. * (0.25_f64.powi(2) + DT * DT)).abs() < 1e-12);
    assert_eq!(model.response().fractures, [left]);
    assert!(model.bonds().iter().all(|b| !b.broken));
    assert!(model.nodes().iter().all(|n| !n.boundary));

    // Stop the right node exactly, preserving its extension. The left
    // receives the final tensile impulse before its bond is broken.
    let loads = [Vec3::ZERO, Vec3::Y * 100., -Vec3::X * 5.5];
    assert_eq!(model.step(DT, &loads).unwrap(), 1);
    near(model.nodes()[0].velocity, -Vec3::X * 1.375);
    near(model.nodes()[1].position, Vec3::X);
    near(model.nodes()[2].velocity, Vec3::ZERO);
    assert!(model.bonds()[left].broken && !model.bonds()[right].broken);
    assert!(model.nodes()[0].boundary && model.nodes()[1].boundary);
    assert!(!model.nodes()[2].boundary);

    // Both surviving family volumes are now 2. k = 24, so even at
    // unchanged extension the restoring force has risen from 2.5 to 3.
    let after = model.response();
    assert!(after.fractures.is_empty());
    near(after.forces[0], Vec3::ZERO);
    near(after.forces[1], Vec3::X * 3.);
    near(after.forces[2], -Vec3::X * 3.);
    assert!((after.elastic_energy - 12. * DT * DT).abs() < 1e-12);
    assert_eq!(model.step(DT, &[]).unwrap(), 0);
    near(model.nodes()[0].velocity, -Vec3::X * 1.375);
    near(model.nodes()[2].velocity, -Vec3::X * 0.375);
    assert_eq!(model.time(), 3. * DT);
}

#[test]
fn compression_past_the_tensile_limit_does_not_fracture() {
    let nodes = vec![
        node(Vec3::ZERO, Vec3::ZERO, 1., true),
        node(Vec3::X, -Vec3::X * 2., 1., false),
    ];
    let material = Material {
        young: 4.,
        density: 1.,
        damping: 0.,
        max_stretch: 0.125,
    };
    let mut model = System::new(nodes, material, 1.5, Vec3::ZERO).unwrap();
    model.step(DT, &[]).unwrap();
    let compressed = model.response();
    assert!(compressed.fractures.is_empty());
    near(compressed.forces[1], Vec3::X * 6.);
    assert_eq!(model.step(DT, &[]).unwrap(), 0);
    assert!(!model.bonds()[0].broken);
}

#[test]
fn late_geometry_failure_rolls_back_an_already_pending_fracture() {
    let mut trial = stretched_chain();
    let mut control = stretched_chain();
    // Net force −80 makes v_right = −9, so the surviving bond would
    // collapse onto the support at the end of this step.
    let collapse = [Vec3::ZERO, Vec3::ZERO, -Vec3::X * 77.5];
    assert!(trial.step(DT, &collapse).is_err());
    assert!(trial.step(DT, &[Vec3::ZERO]).is_err());
    assert!(trial.step(f64::NAN, &[]).is_err());
    assert_eq!(trial, control);
    assert_eq!(trial.step(DT, &[]).unwrap(), 1);
    assert_eq!(control.step(DT, &[]).unwrap(), 1);
    assert_eq!(trial, control);
    assert_eq!(trial.response(), control.response());
}
