//! Node-to-body loads of the mixed mesh of `fea::step`: three ChLoadNodeXYZBodySpring (two stiff) between the nodes of
//! a ChElementTetraCorot_4 and a free ChBody, a ChLoadNodeXYZRotBodyBushingMate and a ChLoadNodeXYZRotBodyBushingGeneric
//! between two ChNodeFEAxyzrot and the body, in a ChLoadContainer of a ChSystemSMC stepped by
//! ChTimestepperEulerImplicitLinearized with ChSolverSparseLU (src/tests/rust/fea-mixed-loads.sh).
//!
//! Tolerances, declared before the comparison: 2e-8 on the states (m, m/s, rad/s, quaternion) and on the load
//! outputs (N, N m), about 2.5 times the largest errors over the 60 steps (8.3e-9 and 6.2e-9). The stiff loads enter
//! through backward differences of Q with increments of 1e-8, which magnify any last-bit difference in Q by 1e8: one
//! ulp of noise on the differenced Q moves the step-1 error from 2.0e-9 to 1.8e-9. The largest errors sit in the
//! angular velocities of the light rotation nodes (inertia 0.002 kg m²). Chrono reports GetForce from the last
//! ComputeQ of the update at the end of a step, which for a stiff load is the last perturbed call of
//! ComputeJacobian; the mesh reports its loads at the start of the next step.
use chrono_rs::{
    fea::node_load::NodeBushingLaw,
    fea::step::{CorotTetra, Element, Mesh},
    math::{Frame, Quat, Vec3},
    tetra::Rayleigh,
};

#[path = "common/csv.rs"]
mod csv;

const FIXTURE: &str = include_str!("fea-mixed-loads.csv");
const STATE_TOL: f64 = 2e-8;
const FORCE_TOL: f64 = 2e-8;

/// Position-level and velocity-level sizes of a node kind (0 xyz, 3 xyzrot, 4 body).
fn sizes(kind: f64) -> (usize, usize) {
    if kind == 0. {
        (3, 3)
    } else {
        (7, 6)
    }
}

fn v(x: f64, y: f64, z: f64) -> Vec3 {
    Vec3::new(x, y, z)
}

pub fn build(rows: &[Vec<f64>], stiff: [bool; 3]) -> Mesh {
    let mut mesh = Mesh::new_mixed([0., 0., -9.81]).unwrap();
    mesh.set_compiled_quirks(true);
    for r in rows.iter().filter(|r| r[0] == 1.) {
        let (np, nv) = sizes(r[2]);
        let (x, w) = (&r[3..3 + np], &r[3 + np..3 + np + nv]);
        let id = if np == 7 {
            mesh.add_rotation_node(
                [x[0], x[1], x[2]],
                [x[3], x[4], x[5], x[6]],
                [w[0], w[1], w[2]],
                [w[3], w[4], w[5]],
                false,
            )
        } else {
            mesh.add_node(x, w, false)
        }
        .unwrap();
        assert_eq!(id, r[1] as usize);
    }
    let diagonal = |a: f64, b: f64, c: f64| [[a, 0., 0.], [0., b, 0.], [0., 0., c]];
    mesh.set_node_mass(0, 2., diagonal(0.02, 0.03, 0.04))
        .unwrap();
    mesh.set_node_mass(5, 0.5, diagonal(0.001, 0.002, 0.003))
        .unwrap();
    mesh.set_node_mass(6, 0.4, diagonal(0.002, 0.002, 0.002))
        .unwrap();
    let tet = [
        v(-0.1, -0.1, 0.),
        v(0.1, -0.1, 0.),
        v(-0.1, 0.1, 0.),
        v(0., 0., 0.1),
    ];
    let damping = Rayleigh {
        alpha: 0.1,
        beta: 0.001,
    };
    let tetra = CorotTetra::new(tet, 1000., 2e6, 0.3, damping).unwrap();
    mesh.add_element(&[1, 2, 3, 4], Element::Tetra(Box::new(tetra)))
        .unwrap();
    let at = [[-0.1, -0.1, 0.], [0.1, -0.1, 0.], [-0.1, 0.1, 0.]];
    let coefficients = [[200., 1., 0.25], [300., 2., 0.28], [400., 3., 0.31]];
    for i in 0..3 {
        let id = mesh
            .add_node_body_spring(1 + i, 0, Some(at[i]), coefficients[i], stiff[i], false)
            .unwrap();
        assert_eq!(id, i);
    }
    let mate = NodeBushingLaw::Mate {
        stiffness: v(500., 600., 700.),
        damping: v(1., 1.5, 2.),
        rotational_stiffness: v(5., 6., 7.),
        rotational_damping: v(0.01, 0.02, 0.03),
    };
    mesh.add_node_body_bushing(5, 0, mate, Frame::new(v(0.2, 0., 0.3), Quat::IDENTITY))
        .unwrap();
    let mut stiffness = [[0.; 6]; 6];
    let mut damping = [[0.; 6]; 6];
    for i in 0..6 {
        stiffness[i][i] = if i < 3 { 400. } else { 3. };
        damping[i][i] = 0.5;
    }
    stiffness[0][4] = 30.;
    stiffness[4][0] = 30.;
    let generic = NodeBushingLaw::Generic { stiffness, damping };
    let half = 0.15f64;
    let turn = Quat::new(half.cos(), 0., 0., half.sin());
    mesh.add_node_body_bushing(6, 0, generic, Frame::new(v(-0.2, 0., 0.3), turn))
        .unwrap();
    mesh
}

/// The states after each step and the load outputs, which the mesh reports at the start of the next step.
fn compare(mesh: &mut Mesh, rows: &[Vec<f64>]) -> (f64, f64) {
    let (mut state, mut force) = (0f64, 0f64);
    for step in 1..=60 {
        mesh.step_chrono_implicit(1e-3).unwrap();
        let r = record(rows, step);
        let mut k = 3;
        for (n, kind) in [4., 0., 0., 0., 0., 3., 3.].into_iter().enumerate() {
            let (np, nv) = sizes(kind);
            let (x, w) = mesh.node(n).unwrap();
            for (a, b) in x.iter().chain(w).zip(&r[k..k + np + nv]) {
                state = state.max((a - b).abs());
            }
            k += np + nv;
        }
        if step > 1 {
            let o = &record(rows, step - 1)[k..];
            for i in 0..5 {
                let (f, t) = mesh.body_load_output(i).unwrap();
                let (start, len) = if i < 3 {
                    (3 * i, 3)
                } else {
                    (9 + 6 * (i - 3), 6)
                };
                for (a, b) in f.iter().chain(&t).take(len).zip(&o[start..start + len]) {
                    force = force.max((a - b).abs());
                }
            }
        }
    }
    (state, force)
}

fn record(rows: &[Vec<f64>], step: usize) -> &Vec<f64> {
    rows.iter()
        .find(|r| r[0] == 2. && r[1] == step as f64)
        .unwrap()
}

#[test]
fn node_to_body_loads_replay_the_compiled_steps() {
    let rows = csv::rows(FIXTURE);
    let mut mesh = build(&rows, [true, true, false]);
    let (state, force) = compare(&mut mesh, &rows);
    println!("largest errors: states {state:e}, outputs {force:e}");
    assert!(
        state <= STATE_TOL && force <= FORCE_TOL,
        "{state:e} {force:e}"
    );
}

/// The Jacobians of the stiff springs matter: without them the steps leave the tolerance.
#[test]
fn the_stiff_springs_change_the_steps() {
    let rows = csv::rows(FIXTURE);
    let mut soft = build(&rows, [false, false, false]);
    let (state, _) = compare(&mut soft, &rows);
    assert!(state > 100. * STATE_TOL, "{state:e}");
}

/// The sparse pattern couples each stiff load's node and body (an entry outside the pattern fails the step): the
/// sparse LU repeats the dense steps within the replay tolerance after 20 steps. The two elimination orders round
/// differently, and the backward differences of the next steps magnify those last bits as they do Chrono's.
#[test]
fn sparse_steps_hold_the_load_couplings() {
    use chrono_rs::ancf_core::LinearSolver;
    let rows = csv::rows(FIXTURE);
    let mut dense = build(&rows, [true, true, false]);
    let mut sparse = build(&rows, [true, true, false]);
    dense.set_linear_solver(LinearSolver::Dense);
    sparse.set_linear_solver(LinearSolver::Sparse);
    for _ in 0..20 {
        dense.step_chrono_implicit(1e-3).unwrap();
        sparse.step_chrono_implicit(1e-3).unwrap();
    }
    for n in 0..7 {
        let (a, b) = (dense.node(n).unwrap(), sparse.node(n).unwrap());
        for (x, y) in a.0.iter().chain(a.1).zip(b.0.iter().chain(b.1)) {
            assert!((x - y).abs() <= STATE_TOL, "node {n}: {x} {y}");
        }
    }
}

/// Invalid loads are refused with the mesh unchanged; the residual includes the loads.
#[test]
fn invalid_loads_are_refused() {
    let rows = csv::rows(FIXTURE);
    let mut mesh = build(&rows, [true, true, false]);
    let before = mesh.residual_forces().unwrap();
    let spherical = NodeBushingLaw::Spherical {
        stiffness: v(1., 1., 1.),
        damping: v(0., 0., 0.),
    };
    let plastic = NodeBushingLaw::Plastic {
        stiffness: v(1., 1., 1.),
        damping: v(0., 0., 0.),
        yield_force: v(1., 1., 1.),
    };
    let frame = Frame::new(v(0., 0., 0.3), Quat::IDENTITY);
    assert!(mesh
        .add_node_body_spring(5, 0, None, [1., 0., 0.], false, false)
        .is_err()); // rotation node
    assert!(mesh
        .add_node_body_spring(1, 2, None, [1., 0., 0.], false, false)
        .is_err()); // xyz partner
    assert!(mesh
        .add_node_body_spring(1, 7, None, [1., 0., 0.], false, false)
        .is_err());
    assert!(mesh
        .add_node_body_spring(1, 0, Some([f64::NAN, 0., 0.]), [1., 0., 0.], false, false)
        .is_err());
    assert!(mesh
        .add_node_body_spring(1, 0, None, [f64::INFINITY, 0., 0.], false, false)
        .is_err());
    assert!(mesh.add_node_body_bushing(1, 0, spherical, frame).is_err()); // xyz node
    assert!(mesh.add_node_body_bushing(5, 5, spherical, frame).is_err());
    assert!(mesh.add_node_body_bushing(5, 0, plastic, frame).is_err());
    let far = Frame::new(v(f64::NAN, 0., 0.3), Quat::IDENTITY);
    assert!(mesh.add_node_body_bushing(5, 0, spherical, far).is_err());
    assert!(mesh.body_load_output(5).is_none());
    assert_eq!(mesh.residual_forces().unwrap(), before);
    let (state, force) = compare(&mut mesh, &rows);
    assert!(state <= STATE_TOL && force <= FORCE_TOL);
    // Both ends fixed: refused.
    let mut fixed = Mesh::new_mixed([0.; 3]).unwrap();
    let a = fixed.add_node(&[0.; 3], &[0.; 3], true).unwrap();
    let b = fixed
        .add_rotation_node([0.; 3], [1., 0., 0., 0.], [0.; 3], [0.; 3], true)
        .unwrap();
    assert!(fixed
        .add_node_body_spring(a, b, None, [1., 0., 0.], true, false)
        .is_err());
}

/// A spring between a node and a body at rest pulls with `k (d - d0)` along the line; the residual holds it.
#[test]
fn a_spring_residual_is_its_force() {
    let mut mesh = Mesh::new_mixed([0.; 3]).unwrap();
    let a = mesh.add_node(&[0.3, 0., 0.], &[0.; 3], false).unwrap();
    let b = mesh
        .add_rotation_node([0.; 3], [1., 0., 0., 0.], [0.; 3], [0.; 3], false)
        .unwrap();
    mesh.set_node_mass(a, 1., [[0.; 3]; 3]).unwrap();
    mesh.set_node_mass(b, 1., [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]])
        .unwrap();
    mesh.add_node_body_spring(a, b, Some([0.; 3]), [100., 0., 0.2], true, false)
        .unwrap();
    let q = mesh.residual_forces().unwrap();
    assert!(
        (q[0] + 10.).abs() < 1e-12 && (q[3] - 10.).abs() < 1e-12,
        "{q:?}"
    );
    assert!(q
        .iter()
        .enumerate()
        .all(|(i, x)| i == 0 || i == 3 || x.abs() < 1e-12));
}
