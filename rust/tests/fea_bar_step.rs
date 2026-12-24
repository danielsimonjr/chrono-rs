//! ChElementBar in the linearized implicit Euler step of the mixed mesh (`Element::Bar`): three bars hold a node that
//! carries a free ChBody by a ChLinkNodeFrame, between two fixed nodes and a free ChElementTetraCorot_4 that a fourth
//! bar holds, 60 steps of 1 ms with the fixed node at rest and with a retained velocity; and DoStaticLinear, twice,
//! of a loaded tripod of bars (src/tests/rust/fea-bar-step.sh).
//!
//! Tolerances, declared before the comparison: 1e-10 on the states (m, m/s, rad/s, quaternion) and, relative to
//! the largest force of the run, 1e-9 on the bar forces.
use chrono_rs::{
    ancf_core::Error,
    fea::step::{AxialBar, CorotTetra, Element, Mesh},
    math::Vec3,
    tetra::Rayleigh,
};

#[path = "common/csv.rs"]
mod csv;

const FIXTURE: &str = include_str!("fea-bar-step.csv");
const STATE_TOL: f64 = 1e-10;
const FORCE_TOL: f64 = 1e-9;

fn vec3(x: &[f64]) -> Vec3 {
    Vec3::new(x[0], x[1], x[2])
}

/// Bar between two nodes: area, density, Young's modulus, damping ratio.
fn bar(mesh: &mut Mesh, ids: [usize; 2], [area, density, young, damping]: [f64; 4]) -> usize {
    let ends = ids.map(|i| vec3(mesh.node(i).unwrap().0));
    let bar = AxialBar::new(ends, area, density, young, damping).unwrap();
    mesh.add_element(&ids, Element::Bar(Box::new(bar))).unwrap()
}

fn force(mesh: &Mesh, id: usize) -> f64 {
    let (ids, element) = mesh.element(id).unwrap();
    let Element::Bar(bar) = element else {
        panic!("element {id} is no bar")
    };
    let of = |i: usize| mesh.node(ids[i]).unwrap();
    bar.state(
        [vec3(of(0).0), vec3(of(1).0)],
        [vec3(of(0).1), vec3(of(1).1)],
    )
    .unwrap()
    .force
}

/// Nodes 0-6, the body as node 7, the tetrahedron as element 0 and the bars as elements 1-4.
fn build(held: [f64; 3]) -> Mesh {
    let mut mesh = Mesh::new_mixed([0., 0., -9.81]).unwrap();
    mesh.set_compiled_quirks(true);
    let points = [
        [-0.1, -0.1, 0.],
        [0.1, -0.1, 0.],
        [-0.1, 0.1, 0.],
        [0., 0., 0.1],
        [0.4, 0., -0.1],
        [0.1, 0.2, 0.6],
        [0.8, -0.1, 0.5],
    ];
    for (i, p) in points.iter().enumerate() {
        let v = match i {
            4 => [0.1, 0.05, 0.],
            5 => held,
            _ => [0.; 3],
        };
        mesh.add_node(p, &v, i >= 5).unwrap();
    }
    mesh.set_node_mass(4, 0.2, [[0.; 3]; 3]).unwrap();
    mesh.set_force(4, [3., -2., 5.]).unwrap();
    let (s, c) = 0.1f64.sin_cos();
    let e = s * (1. / 3f64.sqrt());
    let body = mesh
        .add_rotation_node(
            [0.4, 0., -0.2],
            [c, e, e, e],
            [0.1, 0., 0.],
            [0., 0.5, 0.],
            false,
        )
        .unwrap();
    mesh.set_node_mass(body, 2., [[0.02, 0., 0.], [0., 0.03, 0.], [0., 0., 0.04]])
        .unwrap();
    let damping = Rayleigh {
        alpha: 0.1,
        beta: 0.001,
    };
    let corners = std::array::from_fn(|i| vec3(&points[i]));
    let tetra = CorotTetra::new(corners, 1000., 2e6, 0.3, damping).unwrap();
    mesh.add_element(&[0, 1, 2, 3], Element::Tetra(Box::new(tetra)))
        .unwrap();
    bar(&mut mesh, [4, 5], [1e-4, 2000., 2e7, 0.002]);
    bar(&mut mesh, [6, 4], [2e-4, 1500., 1e7, 0.]);
    bar(&mut mesh, [3, 4], [1e-4, 3000., 3e6, 0.002]);
    bar(&mut mesh, [0, 5], [1e-4, 2000., 1e6, 0.01]);
    let link = mesh.node_frame_link(4, body, None).unwrap();
    mesh.add_link(link).unwrap();
    mesh
}

fn state(mesh: &Mesh) -> Vec<f64> {
    [7, 0, 1, 2, 3, 4]
        .iter()
        .flat_map(|&n| {
            let (x, v) = mesh.node(n).unwrap();
            x.iter().chain(v).copied().collect::<Vec<_>>()
        })
        .collect()
}

#[test]
fn bars_step_with_a_tetrahedron_and_a_body() {
    let rows = csv::rows(FIXTURE);
    assert_eq!(rows.len(), 122);
    for (run, held) in [[0.; 3], [0.3, -0.2, 0.1]].into_iter().enumerate() {
        let mut mesh = build(held);
        let expected: Vec<_> = rows.iter().filter(|r| r[0] == run as f64).collect();
        assert_eq!(expected.len(), 60);
        let scale = expected
            .iter()
            .flat_map(|r| &r[46..50])
            .fold(0f64, |m, f| m.max(f.abs()));
        let (mut worst, mut worst_force) = (0f64, 0f64);
        for r in expected {
            mesh.step_chrono_implicit(1e-3).unwrap();
            for (a, b) in state(&mesh).iter().zip(&r[3..46]) {
                worst = worst.max((a - b).abs());
            }
            for i in 0..4 {
                worst_force = worst_force.max((force(&mesh, i + 1) - r[46 + i]).abs() / scale);
            }
        }
        println!("run {run}: states {worst:e}, forces {worst_force:e} of {scale} N");
        assert!(worst <= STATE_TOL && worst_force <= FORCE_TOL);
    }
}

#[test]
fn a_tripod_of_bars_replays_the_static_solve() {
    let rows = csv::rows(FIXTURE);
    let mut mesh = Mesh::new_mixed([0., 0., -9.81]).unwrap();
    for (i, p) in [[0.; 3], [-1., 0.1, 0.2], [0.3, -1.2, 0.], [0., 0.4, 0.9]]
        .iter()
        .enumerate()
    {
        mesh.add_node(p, &[0.; 3], i > 0).unwrap();
    }
    mesh.set_node_mass(0, 0.5, [[0.; 3]; 3]).unwrap();
    mesh.set_force(0, [100., 200., 300.]).unwrap();
    for i in 1..4 {
        bar(&mut mesh, [0, i], [1e-4, 2000., 2e8, 0.01]);
    }
    let mut worst = 0f64;
    for r in rows.iter().filter(|r| r[0] == 2.) {
        mesh.solve_static_linear().unwrap();
        for (a, b) in mesh.node(0).unwrap().0.iter().zip(&r[3..6]) {
            worst = worst.max((a - b).abs());
        }
        for i in 0..3 {
            assert!((force(&mesh, i) - r[6 + i]).abs() <= FORCE_TOL * 1000.);
        }
    }
    println!("static: {worst:e}");
    assert!(worst <= STATE_TOL);
}

/// The bar of the truss mesh and the one of the mixed mesh are the same element: a pendulum of two damped bars
/// steps alike in both, damped twice as compiled and once by default.
#[test]
fn the_truss_mesh_and_the_mixed_mesh_agree() {
    use chrono_rs::fea;
    for compiled in [true, false] {
        let gravity = Vec3::new(0., 0., -9.81);
        let points = [Vec3::ZERO, Vec3::new(1., 0., 0.), Vec3::new(1.5, 0.2, 0.)];
        let mut truss = fea::Mesh::new(gravity);
        let mut mixed = Mesh::new_mixed([0., 0., -9.81]).unwrap();
        mixed.set_compiled_quirks(compiled);
        for (i, p) in points.into_iter().enumerate() {
            truss.add_node_with_mass(p, i == 0, 0.3).unwrap();
            mixed.add_node(&[p.x, p.y, p.z], &[0.; 3], i == 0).unwrap();
            mixed.set_node_mass(i, 0.3, [[0.; 3]; 3]).unwrap();
        }
        let start = Vec3::new(5., -1., 2.);
        truss.set_velocity(2, start).unwrap();
        mixed.set_velocity(2, &[start.x, start.y, start.z]).unwrap();
        for ids in [[0, 1], [1, 2]] {
            truss
                .add_bar(ids[0], ids[1], 1e-4, 2000., 1e7, 0.01)
                .unwrap();
            bar(&mut mixed, ids, [1e-4, 2000., 1e7, 0.01]);
        }
        for _ in 0..100 {
            if compiled {
                truss.step_chrono_implicit(1e-3).unwrap();
            } else {
                truss.step_implicit(1e-3).unwrap();
            }
            mixed.step_chrono_implicit(1e-3).unwrap();
        }
        for i in 0..3 {
            let (a, b) = (truss.node(i).unwrap(), mixed.node(i).unwrap());
            assert!((a.position - vec3(b.0)).norm() < 1e-11, "{compiled} {i}");
            assert!((a.velocity - vec3(b.1)).norm() < 1e-10, "{compiled} {i}");
        }
    }
}

#[test]
fn invalid_bars_are_refused_and_a_collapsed_bar_keeps_the_mesh() {
    let ends = [Vec3::ZERO, Vec3::X];
    for (at, value) in [
        (0, 0.),
        (0, -1.),
        (1, 0.),
        (2, f64::NAN),
        (3, -0.1),
        (3, f64::INFINITY),
    ] {
        let mut p = [1e-4, 1000., 1e7, 0.01];
        p[at] = value;
        let bar = AxialBar::new(ends, p[0], p[1], p[2], p[3]);
        assert_eq!(bar.err(), Some(Error::InvalidMaterial), "{p:?}");
    }
    let point = AxialBar::new([Vec3::X; 2], 1e-4, 1000., 1e7, 0.);
    assert_eq!(point.err(), Some(Error::InvalidGeometry));
    let far = Vec3::new(f64::NAN, 0., 0.);
    let unbounded = AxialBar::new([Vec3::X, far], 1e-4, 1000., 1e7, 0.);
    assert_eq!(unbounded.err(), Some(Error::InvalidInput));

    // Both ends at one point have no axis: the step fails and changes nothing.
    let mut mesh = Mesh::new_mixed([0.; 3]).unwrap();
    for _ in 0..2 {
        mesh.add_node(&[0.; 3], &[1., 0., 0.], false).unwrap();
    }
    let bar = AxialBar::new(ends, 1e-4, 1000., 1e7, 0.).unwrap();
    mesh.add_element(&[0, 1], Element::Bar(Box::new(bar)))
        .unwrap();
    assert_eq!(mesh.step_chrono_implicit(1e-3), Err(Error::Degenerate));
    assert_eq!(mesh.node(0).unwrap().0, [0.; 3]);
    assert_eq!(mesh.time(), 0.);
}
