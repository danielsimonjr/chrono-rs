//! ChLoad<ChLoaderForceOnSurface> (a ChLoaderUVatomic) on an ANCF 3423 shell and a Reissner shell of the mixed mesh of
//! `fea::step`, each with two fixed nodes, in a ChLoadContainer of a ChSystemSMC without gravity stepped by
//! ChTimestepperEulerImplicitLinearized with ChSolverSparseLU (src/tests/rust/fea-mixed-surface.sh).
//!
//! The load is a `ChLoad`, whose `LoadIntLoadResidual_F` hands the free nodes the rows of earlier nodes behind fixed
//! ones (ChLoad.cpp:144-151); the replay takes `compiled_quirks`. Tolerance, declared before the comparison: 1e-10
//! on the states, the bound of the pressure tables of fea_mixed_step.rs on the same shells.
use chrono_rs::{
    fea::step::{Element, Mesh, ReissnerShell},
    math::{Quat, Vec3},
    shell_ancf, shell_reissner,
};

#[path = "common/csv.rs"]
mod csv;

const FIXTURE: &str = include_str!("fea-mixed-surface.csv");
const STATE_TOL: f64 = 1e-10;

fn sizes(kind: f64) -> (usize, usize) {
    if kind == 1. {
        (6, 6)
    } else {
        (7, 6)
    }
}

fn build(rows: &[Vec<f64>], compiled_quirks: bool, loads: bool) -> Mesh {
    let mut mesh = Mesh::new_mixed([0.; 3]).unwrap();
    mesh.set_compiled_quirks(true);
    for r in rows.iter().filter(|r| r[0] == 1.) {
        let (np, nv) = sizes(r[2]);
        let (x, w) = (&r[3..3 + np], &r[3 + np..3 + np + nv]);
        let fixed = [0., 3., 4., 7.].contains(&r[1]);
        let id = if np == 7 {
            mesh.add_rotation_node(
                [x[0], x[1], x[2]],
                [x[3], x[4], x[5], x[6]],
                [w[0], w[1], w[2]],
                [w[3], w[4], w[5]],
                fixed,
            )
        } else {
            mesh.add_node(x, w, fixed)
        }
        .unwrap();
        assert_eq!(id, r[1] as usize);
    }
    let layer = shell_ancf::Layer {
        thickness: 0.01,
        angle: 0.,
        material: shell_ancf::Material::isotropic(500., 1e6, 0.3).unwrap(),
    };
    let reference: [f64; 24] = mesh.gather(&[0, 1, 2, 3]).unwrap().try_into().unwrap();
    let ancf = shell_ancf::Element::new(&reference, 0.3, 0.3, &[layer], 0.01).unwrap();
    mesh.add_element(&[0, 1, 2, 3], Element::ShellAncf(Box::new(ancf)))
        .unwrap();
    let nodes: [shell_reissner::Node; 4] = std::array::from_fn(|i| {
        let x = mesh.node(4 + i).unwrap().0;
        shell_reissner::Node::new(
            Vec3::new(x[0], x[1], x[2]),
            Quat::new(x[3], x[4], x[5], x[6]),
        )
    });
    let elasticity = shell_reissner::Elasticity::isotropic(1e6, 0.3, 1., 0.1).unwrap();
    let layer = shell_reissner::Layer {
        thickness: 0.01,
        angle: 0.,
        material: shell_reissner::Material::new(500., elasticity, Some(0.01)).unwrap(),
    };
    let reissner = shell_reissner::Element::new(&nodes, vec![layer], None).unwrap();
    mesh.add_element(
        &[4, 5, 6, 7],
        Element::Reissner(Box::new(ReissnerShell::new(reissner))),
    )
    .unwrap();
    if loads {
        let q = compiled_quirks;
        assert_eq!(
            mesh.add_surface_force(0, 0.5, -0.25, [0., 0., -3.], q),
            Ok(0)
        );
        assert_eq!(mesh.add_surface_force(0, 1., 1., [0.5, 0.2, 1.], q), Ok(1));
        assert_eq!(mesh.add_surface_force(1, 0.2, 0.4, [0., 1., -2.], q), Ok(2));
    }
    mesh
}

fn replay(mesh: &mut Mesh, rows: &[Vec<f64>]) -> f64 {
    let mut error = 0f64;
    for step in 1..=40 {
        mesh.step_chrono_implicit(1e-3).unwrap();
        let r = rows
            .iter()
            .find(|r| r[0] == 2. && r[1] == step as f64)
            .unwrap();
        let mut k = 3;
        for n in 0..8 {
            let (x, v) = mesh.node(n).unwrap();
            for (a, b) in x.iter().chain(v).zip(&r[k..]) {
                error = error.max((a - b).abs());
            }
            k += x.len() + v.len();
        }
    }
    error
}

#[test]
fn surface_forces_replay_the_compiled_steps() {
    let rows = csv::rows(FIXTURE);
    let error = replay(&mut build(&rows, true, true), &rows);
    println!("largest error {error:e}");
    assert!(error <= STATE_TOL, "{error:e}");
    // Each node receiving its own rows leaves the compiled steps.
    assert!(replay(&mut build(&rows, false, true), &rows) > 1e-6);
}

/// Each free node receives its own rows by default: with every node free the residual is `N^T F` itself, a force
/// at a corner goes to that corner alone, and the total force is `F` on both shells.
#[test]
fn a_point_force_spreads_by_the_shape_functions() {
    let rows = csv::rows(FIXTURE);
    let none = build(&rows, false, false).residual_forces().unwrap();
    let mut corner = build(&rows, false, false);
    corner
        .add_surface_force(0, 1., 1., [0.5, 0.2, 1.], false)
        .unwrap();
    let q: Vec<f64> = corner
        .residual_forces()
        .unwrap()
        .iter()
        .zip(&none)
        .map(|(a, b)| a - b)
        .collect();
    // Free coordinates: node 1 (0..6), node 2 (6..12), then the Reissner nodes 5 and 6.
    let expected = [0., 0., 0., 0., 0., 0., 0.5, 0.2, 1., 0., 0., 0.];
    for (a, b) in q[..12].iter().zip(expected) {
        assert!((a - b).abs() < 1e-14, "{q:?}");
    }
    assert!(q[12..].iter().all(|a| a.abs() < 1e-14));
}

/// Invalid surface forces are refused with the mesh unchanged.
#[test]
fn invalid_surface_forces_are_refused() {
    let rows = csv::rows(FIXTURE);
    let mut mesh = build(&rows, true, true);
    let before = mesh.residual_forces().unwrap();
    for (element, u, v, force) in [
        (2, 0., 0., [0.; 3]),
        (0, 1.5, 0., [0.; 3]),
        (0, 0., -1.1, [0.; 3]),
        (0, f64::NAN, 0., [0.; 3]),
        (0, 0., 0., [f64::INFINITY, 0., 0.]),
    ] {
        assert!(mesh.add_surface_force(element, u, v, force, true).is_err());
    }
    assert_eq!(mesh.residual_forces().unwrap(), before);
    assert!(replay(&mut mesh, &rows) <= STATE_TOL);
}
