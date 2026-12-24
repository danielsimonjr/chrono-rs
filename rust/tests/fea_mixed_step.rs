//! One ChMesh with xyz, xyzD, xyzDD and xyzrot nodes (a corotational tetrahedron, an ANCF 3423 shell, an ANCF 3833
//! shell, a Reissner shell) and a rigid body joined by ChLinkNodeFrame and ChLinkNodeSlopeFrame, stepped by
//! ChTimestepperEulerImplicitLinearized with ChSolverSparseLU (src/tests/rust/fea-mixed-step.sh), replayed by
//! the mixed mesh of `fea::step`.
//!
//! Tolerances, declared before the comparison: 1e-9 absolute on positions and velocities and on the reactions
//! (forces of about 1 to 10 N). The largest errors are 1.7e-10 on the states and 3.8e-10 on the reactions over the
//! three tables. They come from the order of elimination: the same steps solved in the reversed order of the unknowns
//! give errors of the same size (step 1: 1.8e-11 and 1.2e-11 on the states, step 40: 2.8e-10 and 3.0e-10 on the
//! reactions), as Eigen's SparseLU and the dense LU of the port pivot differently on the stiff rows of the 3833 shell.
use chrono_rs::{
    ancf_core::{solid::Method, Link},
    fea::step::{CorotTetra, Element, Mesh, ReissnerShell},
    math::{Quat, Vec3},
    shell_ancf, shell_ancf_3833, shell_reissner,
    tetra::Rayleigh,
};

#[path = "common/csv.rs"]
mod csv;

const STATE_TOL: f64 = 1e-9;
const REACTION_TOL: f64 = 1e-9;
const FIXTURE: &str = include_str!("fea-mixed-step.csv");
const MATE_FIXTURE: &str = include_str!("fea-mixed-mate.csv");
const PRESSURE_FIXTURE: &str = include_str!("fea-mixed-pressure.csv");
const ROWS_FIXTURE: &str = include_str!("fea-mixed-rows.csv");

/// Position-level and velocity-level sizes of a node kind (0 xyz, 1 xyzD, 2 xyzDD, 3 xyzrot, 4 body).
fn sizes(kind: f64) -> (usize, usize) {
    match kind as u8 {
        0 => (3, 3),
        1 => (6, 6),
        2 => (9, 9),
        _ => (7, 6),
    }
}

/// The mesh of the fixture, from its initial-state records, with the six links in the order of the generator.
pub fn build(rows: &[Vec<f64>], compiled_quirks: bool) -> (Mesh, Vec<usize>) {
    let mut mesh = Mesh::new_mixed([0., 0., -9.81]).unwrap();
    mesh.set_compiled_quirks(true);
    for r in rows.iter().filter(|r| r[0] == 1.) {
        let (np, nv) = sizes(r[2]);
        let (x, v) = (&r[4..4 + np], &r[4 + np..4 + np + nv]);
        let fixed = r[3] == 1.;
        let id = if np == 7 {
            mesh.add_rotation_node(
                [x[0], x[1], x[2]],
                [x[3], x[4], x[5], x[6]],
                [v[0], v[1], v[2]],
                [v[3], v[4], v[5]],
                fixed,
            )
        } else {
            mesh.add_node(x, v, fixed)
        }
        .unwrap();
        assert_eq!(id, r[1] as usize);
    }
    let inertia = [
        [0.02, 0.002, -0.001],
        [0.002, 0.03, 0.0015],
        [-0.001, 0.0015, 0.04],
    ];
    mesh.set_node_mass(0, 1., inertia).unwrap();
    mesh.set_force(19, [0., 0., -0.5]).unwrap();
    mesh.set_torque(19, [0.01, 0., 0.]).unwrap();

    let position = |mesh: &Mesh, id: usize| {
        let x = mesh.node(id).unwrap().0;
        Vec3::new(x[0], x[1], x[2])
    };
    let tet: [Vec3; 4] = std::array::from_fn(|i| position(&mesh, 1 + i));
    let damping = Rayleigh {
        alpha: 0.1,
        beta: 0.001,
    };
    let tetra = CorotTetra::new(tet, 1000., 2e6, 0.3, damping).unwrap();
    mesh.add_element(&[1, 2, 3, 4], Element::Tetra(Box::new(tetra)))
        .unwrap();

    let ids3423 = [5, 6, 7, 8];
    let reference: [f64; 24] = mesh.gather(&ids3423).unwrap().try_into().unwrap();
    let layer = shell_ancf::Layer {
        thickness: 0.01,
        angle: 0.,
        material: shell_ancf::Material::isotropic(500., 1e6, 0.3).unwrap(),
    };
    let shell = shell_ancf::Element::new(&reference, 0.3, 0.3, &[layer], 0.01).unwrap();
    mesh.add_element(&ids3423, Element::ShellAncf(Box::new(shell)))
        .unwrap();

    let ids3833: Vec<usize> = (9..17).collect();
    let reference = mesh.gather(&ids3833).unwrap();
    let layer = shell_ancf::Layer {
        thickness: 0.02,
        angle: 0.,
        material: shell_ancf::Material::isotropic(500., 5e7, 0.3).unwrap(),
    };
    let quad = shell_ancf_3833::new(&reference, &[layer], 0.01, 0., Method::ContInt).unwrap();
    mesh.add_element(&ids3833, Element::Solid(Box::new(quad)))
        .unwrap();

    let nodes: [shell_reissner::Node; 4] = std::array::from_fn(|i| {
        let x = mesh.node(17 + i).unwrap().0;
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
    let reissner = ReissnerShell::new(reissner).with_compiled_quirks(compiled_quirks);
    mesh.add_element(&[17, 18, 19, 20], Element::Reissner(Box::new(reissner)))
        .unwrap();

    let links = [
        mesh.node_frame_link(4, 0, None),
        mesh.node_frame_link(5, 0, None),
        mesh.node_slope_frame_link(5, 0, None),
        mesh.node_frame_link(8, 0, None),
        mesh.node_slope_frame_link(8, 0, None),
        mesh.node_frame_link(14, 0, None),
    ];
    let ids = links
        .into_iter()
        .map(|l| mesh.add_link(l.unwrap()).unwrap())
        .collect();
    // The mate variant frees the Reissner nodes 17 and 18 and holds them to the body by ChLinkMateFix.
    let mates = rows.iter().any(|r| r[0] == 1. && r[1] == 17. && r[3] == 0.);
    if mates {
        for node in [17, 18] {
            let link = mesh.mate_fix_link(node, 0).unwrap();
            mesh.add_link(link).unwrap();
        }
    }
    (mesh, ids)
}

/// Largest state and reaction errors over the steps of the fixture.
pub fn replay(rows: &[Vec<f64>], mesh: &mut Mesh, ids: &[usize]) -> (f64, f64, usize) {
    let kinds: Vec<f64> = rows.iter().filter(|r| r[0] == 1.).map(|r| r[2]).collect();
    let (mut state, mut reaction, mut samples) = (0f64, 0f64, 0);
    for r in rows.iter().filter(|r| r[0] == 2.) {
        mesh.step_chrono_implicit(1e-3).unwrap();
        assert!((mesh.time() - r[2]).abs() < 1e-15);
        let mut k = 3;
        for (id, &kind) in kinds.iter().enumerate() {
            let (np, nv) = sizes(kind);
            let (x, v) = mesh.node(id).unwrap();
            for (a, e) in x.iter().chain(v).zip(&r[k..k + np + nv]) {
                state = state.max((a - e).abs());
                samples += 1;
            }
            k += np + nv;
        }
        for &id in ids {
            let got = mesh.reaction_on_node(id).unwrap();
            for (a, e) in got.iter().zip(&r[k..k + 3]) {
                reaction = reaction.max((a - e).abs());
                samples += 1;
            }
            k += 3;
        }
        assert_eq!(k, r.len());
    }
    (state, reaction, samples)
}

#[test]
fn mixed_mesh_with_a_body_matches_chrono() {
    let rows = csv::rows(FIXTURE);
    let (mut mesh, ids) = build(&rows, true);
    let (state, reaction, samples) = replay(&rows, &mut mesh, &ids);
    println!("{samples} samples, largest state error {state:e}, reaction error {reaction:e}");
    assert!(state < STATE_TOL, "state error {state:e}");
    assert!(reaction < REACTION_TOL, "reaction error {reaction:e}");
}

/// The sparse LU after the approximate minimum degree order (`LinearSolver::Sparse`) replays the three tables
/// within the same tolerances as the dense elimination; the dense solver chosen explicitly gives the default result
/// bit for bit, since these systems are below `SPARSE_FROM`.
#[test]
fn the_sparse_solver_replays_the_tables() {
    use chrono_rs::ancf_core::{LinearSolver, SPARSE_FROM};
    for (fixture, pressure) in [
        (FIXTURE, false),
        (MATE_FIXTURE, false),
        (PRESSURE_FIXTURE, true),
    ] {
        let rows = csv::rows(fixture);
        let mut results = Vec::new();
        for solver in [
            LinearSolver::Automatic,
            LinearSolver::Dense,
            LinearSolver::Sparse,
        ] {
            let (mut mesh, ids) = build(&rows, true);
            if pressure {
                for (element, pressure, points) in [(1, 200., 2), (2, -1500., 1), (3, 800., 2)] {
                    mesh.add_pressure(element, pressure, points, true).unwrap();
                }
            }
            mesh.set_linear_solver(solver);
            assert_eq!(mesh.linear_solver(), solver);
            let unknowns: usize = (0..mesh.node_count())
                .map(|i| mesh.node(i).unwrap().1.len())
                .sum();
            assert!(unknowns < SPARSE_FROM);
            let (state, reaction, samples) = replay(&rows, &mut mesh, &ids);
            println!("{solver:?}: {samples} samples, largest state error {state:e}, reaction error {reaction:e}");
            assert!(state < STATE_TOL, "state error {state:e}");
            assert!(reaction < REACTION_TOL, "reaction error {reaction:e}");
            results.push((state, reaction));
        }
        assert_eq!(results[0], results[1]);
    }
}

/// The weight of the Reissner shell (0.3 x 0.3 x 0.01, 500 kg/m³, 0.45 kg): `m g` by default, a quarter per node,
/// and twice that as compiled (`ChElementShellReissner4.cpp:1228-1229`).
#[test]
fn reissner_gravity_is_the_weight_and_twice_it_as_compiled() {
    use chrono_rs::ancf_core::Element as _;
    let rows = csv::rows(FIXTURE);
    for (quirks, factor) in [(false, 1.), (true, 2.)] {
        let (mesh, _) = build(&rows, quirks);
        let (ids, element) = mesh.element(3).unwrap();
        assert_eq!(ids, &[17, 18, 19, 20]);
        let g = element.gravity_forces([0., 0., -9.81]).unwrap();
        for node in 0..4 {
            let expect = [0., 0., -0.45 * 9.81 * factor / 4., 0., 0., 0.];
            for (a, e) in g[6 * node..6 * node + 6].iter().zip(expect) {
                assert!((a - e).abs() < 1e-15, "{a} {e}");
            }
        }
    }
}

/// Rejected calls leave the mesh as it was: a step with a bad time step, links on the wrong kinds of node, nodes
/// beyond the limit of unknowns.
#[test]
fn rejected_calls_leave_the_mesh_unchanged() {
    use chrono_rs::ancf_core::{Error, MAX_UNKNOWNS};
    let rows = csv::rows(FIXTURE);
    let (mut mesh, ids) = build(&rows, false);
    let before: Vec<(Vec<f64>, Vec<f64>)> = (0..mesh.node_count())
        .map(|i| {
            let (x, v) = mesh.node(i).unwrap();
            (x.to_vec(), v.to_vec())
        })
        .collect();
    for dt in [0., -1e-3, f64::NAN, f64::INFINITY] {
        assert_eq!(mesh.step_chrono_implicit(dt), Err(Error::InvalidInput));
    }
    // A frame link takes an additive node and a body; a slope link a node with a slope.
    let bad = [
        Link::NodeFrame {
            node: 0,
            body: 4,
            position: [0.; 3],
            rotation: [1., 0., 0., 0.],
        },
        Link::NodeFrame {
            node: 4,
            body: 1,
            position: [0.; 3],
            rotation: [1., 0., 0., 0.],
        },
        Link::NodeFrame {
            node: 4,
            body: 0,
            position: [0.; 3],
            rotation: [1., 0., 0., 0.5],
        },
        Link::NodeFrame {
            node: 4,
            body: 0,
            position: [f64::NAN, 0., 0.],
            rotation: [1., 0., 0., 0.],
        },
        Link::NodeSlopeFrame {
            node: 4,
            body: 0,
            rotation: [1., 0., 0., 0.],
        },
        Link::NodeSlopeFrame {
            node: 5,
            body: 99,
            rotation: [1., 0., 0., 0.],
        },
    ];
    for link in bad {
        assert_eq!(mesh.add_link(link), Err(Error::InvalidInput));
    }
    assert!(mesh.node_slope_frame_link(4, 0, None).is_err());
    assert!(mesh.node_frame_link(5, 6, None).is_err());
    assert!(mesh
        .set_node_mass(4, 1., [[1., 0., 0.], [0.; 3], [0.; 3]])
        .is_err());
    assert!(mesh.set_node_mass(0, -1., [[0.; 3]; 3]).is_err());
    assert!(mesh
        .set_node_mass(0, 1., [[1., 2., 0.], [0., 1., 0.], [0., 0., 1.]])
        .is_err());
    assert!(mesh.set_torque(5, [1., 0., 0.]).is_err());
    assert!(mesh
        .add_element(&[1, 2, 3, 99], mesh.element(0).unwrap().1.clone())
        .is_err());
    // The Reissner element on additive nodes is refused.
    assert!(mesh
        .add_element(&[5, 6, 7, 8], mesh.element(3).unwrap().1.clone())
        .is_err());
    assert_eq!(mesh.link(ids.len()), None);
    assert_eq!(mesh.element_count(), 4);
    for (i, (x, v)) in before.iter().enumerate() {
        let (a, b) = mesh.node(i).unwrap();
        assert!(a == x.as_slice() && b == v.as_slice());
    }
    assert_eq!(mesh.time(), 0.);
    // The limit of unknowns (free coordinates plus three per link) counts every node.
    let mut big = Mesh::new_mixed([0.; 3]).unwrap();
    for _ in 0..MAX_UNKNOWNS / 3 {
        big.add_node(&[0.; 3], &[0.; 3], false).unwrap();
    }
    let count = big.node_count();
    assert_eq!(
        big.add_node(&[0.; 3], &[0.; 3], false),
        Err(Error::InvalidInput)
    );
    assert_eq!(big.node_count(), count);
}

/// The same mesh with the Reissner edge held to the body by two ChLinkMateFix links (src/tests/rust/fea-mixed-step.sh
/// --mate): the body now also carries the shell.
#[test]
fn mate_fix_links_of_rotation_nodes_match_chrono() {
    let rows = csv::rows(MATE_FIXTURE);
    let (mut mesh, ids) = build(&rows, true);
    assert_eq!(mesh.reactions(ids.len() + 1).map(<[f64]>::len), Some(6));
    let (state, reaction, samples) = replay(&rows, &mut mesh, &ids);
    println!("{samples} samples, largest state error {state:e}, reaction error {reaction:e}");
    assert!(state < STATE_TOL, "state error {state:e}");
    assert!(reaction < REACTION_TOL, "reaction error {reaction:e}");
    // A mate needs two distinct rotation nodes.
    assert!(mesh.mate_fix_link(5, 0).is_err() && mesh.mate_fix_link(0, 0).is_err());
}

/// The same mesh with ChLoaderPressure loads of the system (src/tests/rust/fea-mixed-step.sh --pressure): 200 Pa
/// on the 3423 shell (two points per direction), -1500 Pa on the 3833 shell (one point), 800 Pa on the Reissner
/// shell (two points), follower loads without a Jacobian.
#[test]
fn pressure_loads_on_the_shells_match_chrono() {
    use chrono_rs::ancf_core::Error;
    let rows = csv::rows(PRESSURE_FIXTURE);
    let (mut mesh, ids) = build(&rows, true);
    for (element, pressure, points) in [(1, 200., 2), (2, -1500., 1), (3, 800., 2)] {
        mesh.add_pressure(element, pressure, points, true).unwrap();
    }
    // The tetrahedron has no loadable surface; a pressure needs a finite value and 1 to 10 points.
    assert_eq!(mesh.add_pressure(0, 1., 1, true), Err(Error::InvalidInput));
    assert_eq!(
        mesh.add_pressure(1, f64::NAN, 1, true),
        Err(Error::InvalidInput)
    );
    assert_eq!(mesh.add_pressure(1, 1., 0, true), Err(Error::InvalidInput));
    assert_eq!(mesh.add_pressure(1, 1., 11, true), Err(Error::InvalidInput));
    assert_eq!(mesh.add_pressure(9, 1., 1, true), Err(Error::InvalidInput));
    let (state, reaction, samples) = replay(&rows, &mut mesh, &ids);
    println!("{samples} samples, largest state error {state:e}, reaction error {reaction:e}");
    assert!(state < STATE_TOL, "state error {state:e}");
    assert!(reaction < REACTION_TOL, "reaction error {reaction:e}");
    // The 3833 shell has fixed nodes ahead of free ones: without the compiled row shift the replay departs.
    let (mut mesh, ids) = build(&rows, true);
    for (element, pressure, points) in [(1, 200., 2), (2, -1500., 1), (3, 800., 2)] {
        mesh.add_pressure(element, pressure, points, false).unwrap();
    }
    let (state, _, _) = replay(&rows, &mut mesh, &ids);
    assert!(state > 1e-3, "state error {state:e}");
}

/// Links that make the system singular are refused when they are added, with the mesh unchanged: a link whose node
/// and body are both fixed (`ChSystemDescriptor` keeps its row active, an all-zero row of the KKT matrix) and a second
/// link of the same kind between the same node and body (two equal rows). A singular step (a free node without mass
/// and without element) fails with the state unchanged, and the mesh still steps once the cause is gone.
#[test]
fn singular_links_are_refused_and_a_singular_step_leaves_the_state() {
    use chrono_rs::ancf_core::Error;
    let rows = csv::rows(FIXTURE);
    let (mut mesh, ids) = build(&rows, false);
    // Node 1 (tetrahedron) is fixed; so is a new fixed body.
    let fixed_body = mesh
        .add_rotation_node([0., 0., 2.], [1., 0., 0., 0.], [0.; 3], [0.; 3], true)
        .unwrap();
    let link = mesh.node_frame_link(1, fixed_body, None).unwrap();
    assert_eq!(mesh.add_link(link), Err(Error::InvalidInput));
    // A link from the fixed node to the free body is a valid link of Chrono.
    let held = mesh.node_frame_link(1, 0, None).unwrap();
    // The links of the fixture again, between the same node and body.
    let again = [
        mesh.node_frame_link(4, 0, None).unwrap(),
        mesh.node_slope_frame_link(5, 0, None).unwrap(),
    ];
    for link in again {
        assert_eq!(mesh.add_link(link), Err(Error::InvalidInput));
    }
    assert_eq!(mesh.link(ids.len()), None);
    let id = mesh.add_link(held).unwrap();
    assert_eq!(id, ids.len());
    mesh.step_chrono_implicit(1e-3).unwrap();
    // A free node with no mass and no element: the step fails and leaves every node and the time as they were.
    let lone = mesh.add_node(&[5., 5., 5.], &[0.; 3], false).unwrap();
    let before: Vec<Vec<f64>> = (0..mesh.node_count())
        .map(|i| mesh.node(i).unwrap().0.to_vec())
        .collect();
    let time = mesh.time();
    assert_eq!(mesh.step_chrono_implicit(1e-3), Err(Error::SolveFailed));
    assert_eq!(mesh.time(), time);
    for (i, x) in before.iter().enumerate() {
        assert_eq!(mesh.node(i).unwrap().0, x.as_slice());
    }
    mesh.set_node_mass(lone, 1., [[0.; 3]; 3]).unwrap();
    mesh.step_chrono_implicit(1e-3).unwrap();
}

/// `ChLoad::LoadIntLoadResidual_F` of a `ChLoaderPressure` (1000 Pa, two points) on an ANCF 3423 shell whose second
/// node is fixed, compiled (src/tests/rust/fea-mixed-step.sh --rows): record 3 is the load `Q` of the four nodes,
/// record 4 the residual rows of the three free nodes. As compiled, the free nodes 0, 2 and 3 receive the rows of the
/// nodes 0, 1 and 2; by default each receives its own. With no fixed node both scatters are the same.
#[test]
fn pressure_rows_behind_one_fixed_node_match_the_compiled_chload() {
    let rows = csv::rows(ROWS_FIXTURE);
    let (q, r) = (&rows[0][1..], &rows[1][1..]);
    let layer = shell_ancf::Layer {
        thickness: 0.01,
        angle: 0.,
        material: shell_ancf::Material::isotropic(500., 1e6, 0.3).unwrap(),
    };
    let residual = |fixed: usize, pressure: Option<bool>| {
        let mut mesh = Mesh::new_mixed([0.; 3]).unwrap();
        let corners = [
            [0., 0., 0.],
            [0.3, 0., 0.02],
            [0.3, 0.3, 0.],
            [0., 0.3, -0.01],
        ];
        for (i, p) in corners.iter().enumerate() {
            let x = [p[0], p[1], p[2], 0., 0., 1.];
            mesh.add_node(&x, &[0.; 6], i == fixed).unwrap();
        }
        let reference: [f64; 24] = mesh.gather(&[0, 1, 2, 3]).unwrap().try_into().unwrap();
        let shell = shell_ancf::Element::new(&reference, 0.3, 0.3, &[layer], 0.).unwrap();
        mesh.add_element(&[0, 1, 2, 3], Element::ShellAncf(Box::new(shell)))
            .unwrap();
        if let Some(compiled_quirks) = pressure {
            mesh.add_pressure(0, 1000., 2, compiled_quirks).unwrap();
        }
        mesh.residual_forces().unwrap()
    };
    // The pressure rows alone: the residual of the loaded mesh less that of the unloaded one.
    let rows_of = |fixed: usize, compiled_quirks: bool| -> Vec<f64> {
        let (with, without) = (
            residual(fixed, Some(compiled_quirks)),
            residual(fixed, None),
        );
        with.iter().zip(&without).map(|(a, b)| a - b).collect()
    };
    let (compiled, own) = (rows_of(1, true), rows_of(1, false));
    assert_eq!(compiled.len(), 18);
    for (k, (a, e)) in compiled.iter().zip(&r[..18]).enumerate() {
        assert!((a - e).abs() < 1e-12, "compiled row {k}: {a} {e}");
    }
    let expected: Vec<f64> = [0, 2, 3]
        .iter()
        .flat_map(|&n| q[6 * n..6 * n + 6].to_vec())
        .collect();
    for (k, (a, e)) in own.iter().zip(&expected).enumerate() {
        assert!((a - e).abs() < 1e-12, "own row {k}: {a} {e}");
    }
    // The two scatters differ exactly in the rows of the nodes behind the fixed one.
    assert_eq!(compiled[..6], own[..6]);
    assert!(compiled[6..].iter().zip(&own[6..]).any(|(a, b)| a != b));
    // Without a fixed node they are the same.
    assert_eq!(rows_of(9, true), rows_of(9, false));
}

/// A grid of `nx × ny` ANCF 3423 shells nodes (0.05 m, 0.01 m thick, 1e7 Pa) under gravity. With `body`, the nodes of
/// the edge x = 0 hang on a free rigid body of 2 kg by a frame link and a slope link each (zero diagonals in the rows
/// of the links); without it they are fixed.
fn shell_grid(nx: usize, ny: usize, body: bool) -> Mesh {
    let layer = shell_ancf::Layer {
        thickness: 0.01,
        angle: 0.,
        material: shell_ancf::Material::isotropic(500., 1e7, 0.3).unwrap(),
    };
    let mut mesh = Mesh::new_mixed([0., 0., -9.81]).unwrap();
    mesh.set_compiled_quirks(true);
    let h = 0.05;
    for i in 0..nx {
        for j in 0..ny {
            let x = [i as f64 * h, j as f64 * h, 0., 0., 0., 1.];
            mesh.add_node(&x, &[0.; 6], i == 0 && !body).unwrap();
        }
    }
    for i in 0..nx - 1 {
        for j in 0..ny - 1 {
            let ids = [
                i * ny + j,
                (i + 1) * ny + j,
                (i + 1) * ny + j + 1,
                i * ny + j + 1,
            ];
            let reference: [f64; 24] = mesh.gather(&ids).unwrap().try_into().unwrap();
            let shell = shell_ancf::Element::new(&reference, h, h, &[layer], 0.).unwrap();
            mesh.add_element(&ids, Element::ShellAncf(Box::new(shell)))
                .unwrap();
        }
    }
    if body {
        let b = mesh
            .add_rotation_node(
                [0., 0.5 * h * (ny - 1) as f64, 0.],
                [1., 0., 0., 0.],
                [0.; 3],
                [0.; 3],
                false,
            )
            .unwrap();
        mesh.set_node_mass(b, 2., [[0.01, 0., 0.], [0., 0.02, 0.], [0., 0., 0.03]])
            .unwrap();
        for j in 0..ny {
            let frame = mesh.node_frame_link(j, b, None).unwrap();
            mesh.add_link(frame).unwrap();
            let slope = mesh.node_slope_frame_link(j, b, None).unwrap();
            mesh.add_link(slope).unwrap();
        }
    }
    mesh
}

/// The sparse LU and the dense elimination solve the same steps of a mesh above `SPARSE_FROM` unknowns that hangs on
/// a free body by frame and slope links, whose rows have zero diagonals and pivot off the diagonal. Tolerance,
/// declared before the comparison: 1e-12 on positions and 1e-9 on velocities (m, m/s), about 1e-11 of the largest
/// velocity of the three steps, the rounding of two eliminations in different orders.
#[test]
fn sparse_and_dense_steps_agree_above_the_switch() {
    use chrono_rs::ancf_core::{LinearSolver, SPARSE_FROM};
    let run = |solver| {
        let mut mesh = shell_grid(15, 12, true);
        mesh.set_linear_solver(solver);
        for _ in 0..3 {
            mesh.step_chrono_implicit(1e-3).unwrap();
        }
        mesh
    };
    let (sparse, dense) = (run(LinearSolver::Sparse), run(LinearSolver::Dense));
    let unknowns: usize = (0..sparse.node_count())
        .map(|i| sparse.node(i).unwrap().1.len())
        .sum::<usize>()
        + 5 * 12;
    assert!(unknowns >= SPARSE_FROM, "{unknowns}");
    let (mut position, mut velocity) = (0f64, 0f64);
    for i in 0..sparse.node_count() {
        let ((xs, vs), (xd, vd)) = (sparse.node(i).unwrap(), dense.node(i).unwrap());
        position = xs
            .iter()
            .zip(xd)
            .fold(position, |m, (a, b)| m.max((a - b).abs()));
        velocity = vs
            .iter()
            .zip(vd)
            .fold(velocity, |m, (a, b)| m.max((a - b).abs()));
    }
    println!("{unknowns} unknowns: largest difference {position:e} m, {velocity:e} m/s");
    assert!(
        position < 1e-12 && velocity < 1e-9,
        "{position:e} {velocity:e}"
    );
    for link in 0..24 {
        let (a, b) = (
            sparse.reactions(link).unwrap(),
            dense.reactions(link).unwrap(),
        );
        for (x, y) in a.iter().zip(b) {
            assert!((x - y).abs() < 1e-8 * (1. + y.abs()), "{x} {y}");
        }
    }
}

/// A strip of 1001 × 2 nodes (12012 unknowns), which the sparse LU of natural order could not factor within its
/// budget, and a grid of 50 × 40 nodes (12000 unknowns, 28 s for one factorization in natural order) step by the
/// ordered sparse LU. In one step from rest the far end moves by the free fall `-g dt` up to the bending of the
/// strip, and the two rows of the strip stay mirror images.
#[test]
fn a_long_strip_and_a_wide_grid_step_by_the_sparse_lu() {
    let mut strip = shell_grid(1001, 2, false);
    strip.step_chrono_implicit(1e-3).unwrap();
    let ((x0, v0), (x1, v1)) = (strip.node(2000).unwrap(), strip.node(2001).unwrap());
    assert!((v0[2] + 9.81e-3).abs() < 1e-9, "{}", v0[2]);
    for k in [0, 2] {
        assert!((v0[k] - v1[k]).abs() < 1e-12 && (x0[k] - x1[k]).abs() < 1e-15);
    }
    assert!((v0[1] + v1[1]).abs() < 1e-12);
    let mut grid = shell_grid(50, 40, false);
    grid.step_chrono_implicit(1e-3).unwrap();
    let (_, v) = grid.node(50 * 40 - 1).unwrap();
    assert!((v[2] + 9.81e-3).abs() < 1e-9, "{}", v[2]);
}

/// A steel tetrahedron (2e11 Pa) whose free node a `ChLinkNodeFrame` pulls 1 cm, 1 µm and 1 nm, with no load: the
/// static solve closes the gap. The link rows (metres) and the force rows (newtons) share the residual of the
/// static check, whose rounding is about eps |K| |dx|; it stays below `STATIC_RESIDUAL_LIMIT` at this stiffness.
#[test]
fn a_stiff_static_solve_closes_a_link_gap() {
    let tet = [
        Vec3::new(0., 0., 0.),
        Vec3::new(1., 0., 0.),
        Vec3::new(0., 1., 0.),
        Vec3::new(0., 0., 1.),
    ];
    for gap in [1e-2, 1e-6, 1e-9] {
        let mut mesh = Mesh::new_mixed([0.; 3]).unwrap();
        let body = mesh
            .add_rotation_node([0.; 3], [1., 0., 0., 0.], [0.; 3], [0.; 3], true)
            .unwrap();
        for (i, p) in tet.iter().enumerate() {
            mesh.add_node(&[p.x, p.y, p.z], &[0.; 3], i < 3).unwrap();
        }
        let none = Rayleigh {
            alpha: 0.,
            beta: 0.,
        };
        let tetra = CorotTetra::new(tet, 7800., 2e11, 0.3, none).unwrap();
        mesh.add_element(&[1, 2, 3, 4], Element::Tetra(Box::new(tetra)))
            .unwrap();
        mesh.add_link(Link::NodeFrame {
            node: 4,
            body,
            position: [gap, 0., 1.],
            rotation: [1., 0., 0., 0.],
        })
        .unwrap();
        mesh.solve_static_linear().unwrap();
        let (x, _) = mesh.node(4).unwrap();
        assert!(
            (x[0] - gap).abs() < 1e-9 * gap && x[1].abs() < 1e-15 && (x[2] - 1.).abs() < 1e-15,
            "{gap} {x:?}"
        );
    }
}
