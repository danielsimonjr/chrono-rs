//! Verify that a bisected step passes the first half's material history
//! to the second, and discards both halves if the interval fails.
use chrono_rs::{
    fea::Mesh,
    linear::LinearError,
    math::Vec3,
    nonlinear::{Network, Options},
};

fn sample() -> Network {
    let mut mesh = Mesh::default();
    for p in [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z] {
        mesh.add_node(p, p.z == 0.).unwrap();
    }
    mesh.add_tetra([0, 1, 2, 3], 24., 600., 0.).unwrap();
    Network::from_plastic_mesh(
        &mesh,
        Options {
            max_iterations: 1,
            ..Options::default()
        },
        &[],
        &[Some(0.01)],
    )
    .unwrap()
}

#[test]
fn two_half_steps_reproduce_the_same_plastic_state() {
    let mut model = sample();
    let mut manual = model.clone();
    let load = [0., 0., 10.];
    assert_eq!(model.step(0.1, &load), Err(LinearError::NoConvergence));
    assert_eq!(model.step_ramp(0.1, &load, 1), Ok(2));
    manual.step(0.05, &[0., 0., 5.]).unwrap();
    manual.step(0.05, &load).unwrap();
    assert_eq!(model.state(), manual.state());
    assert!(model.solid_plastic_state(0).unwrap().dissipated > 0.);
}

#[test]
fn second_half_failure_discards_first_half_plastic_flow() {
    // An initial speed puts the first predictor above yield. A reversed
    // ramp unloads through the yield boundary within a Newton correction.
    let mut model = sample();
    model
        .initialize(&[0.; 3], &[0., 0., 0.4], &[0.; 3])
        .unwrap();
    let mut manual = model.clone();
    let load = [0., 0., -26.];
    manual.step(0.05, &[0., 0., -13.]).unwrap();
    assert!(manual.solid_plastic_state(0).unwrap().dissipated > 0.);
    assert_eq!(manual.step(0.05, &load), Err(LinearError::NoConvergence));
    let before = model.state().clone();
    assert_eq!(
        model.step_ramp(0.1, &load, 1),
        Err(LinearError::NoConvergence)
    );
    assert_eq!(model.state(), &before);
}

#[test]
fn second_half_unloads_from_first_half_yield() {
    let mut model = sample();
    model
        .initialize(&[0.; 3], &[0., 0., 0.4], &[0.; 3])
        .unwrap();
    let mut manual = model.clone();
    let load = [0., 0., -20.];
    manual.step(0.05, &[0., 0., -10.]).unwrap();
    let loss = manual.solid_plastic_state(0).unwrap().dissipated;
    assert!(loss > 0.);
    manual.step(0.05, &load).unwrap();
    assert_eq!(manual.solid_plastic_state(0).unwrap().dissipated, loss);
    assert_eq!(model.step_ramp(0.1, &load, 1), Ok(2));
    assert_eq!(model.state(), manual.state());
}
