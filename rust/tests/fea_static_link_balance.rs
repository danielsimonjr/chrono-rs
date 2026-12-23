//! Static XYZ link reactions are world forces on the first node of each pair.
use chrono_rs::{fea::Mesh, math::Vec3};

const TOL: f64 = 1e-11;
const SUPPORT: Vec3 = Vec3::new(2., -1., 0.5);
const LINKS: [[usize; 2]; 2] = [[1, 0], [2, 1]];

fn chain() -> Mesh {
    let mut mesh = Mesh::default();
    mesh.add_node_with_mass(Vec3::ZERO, false, 7.).unwrap();
    mesh.add_node_with_mass(Vec3::Y, false, 2.).unwrap();
    mesh.add_node_with_mass(-Vec3::Z, false, 3.).unwrap();
    mesh.add_node(SUPPORT, true).unwrap();
    mesh.step(0.125).unwrap();
    mesh.set_position(0, SUPPORT).unwrap();
    mesh.set_velocity(0, Vec3::X).unwrap();
    mesh.set_fixed_preserving_velocity(0, true).unwrap();
    mesh.set_velocity(1, -Vec3::Y).unwrap();
    mesh.set_velocity(2, Vec3::Z).unwrap();
    mesh.gravity = -Vec3::Z * 4.;
    mesh.set_load(1, Vec3::new(1., 2., 3.)).unwrap();
    mesh.set_load(2, Vec3::new(-4., 2., 1.)).unwrap();
    mesh
}

fn same_state(a: &Mesh, b: &Mesh) {
    assert_eq!(a.time(), b.time());
    assert_eq!(a.gravity, b.gravity);
    for i in 0..4 {
        let (x, y) = (a.node(i).unwrap(), b.node(i).unwrap());
        assert_eq!(
            (x.position, x.velocity, x.load),
            (y.position, y.velocity, y.load)
        );
        assert_eq!(
            (x.reference, x.fixed, x.mass),
            (y.reference, y.fixed, y.mass)
        );
    }
}

#[test]
fn a_chain_carries_every_downstream_load_in_the_supplied_link_order() {
    let initial = chain();
    // Gravity included, the free loads are (1, 2, -5) and (-4, 2, -11).
    let total = Vec3::new(3., -4., 16.);
    let outer = Vec3::new(4., -2., 11.);
    for (links, expected) in [
        (LINKS, [total, outer]),
        ([[1, 2], [0, 1]], [-outer, -total]),
    ] {
        let mut mesh = initial.clone();
        let (count, forces) = mesh.solve_static_links(&links, 100, TOL).unwrap();
        assert_eq!(count, 1);
        assert_eq!(forces.len(), links.len());
        let mut balance = [Vec3::ZERO; 4];
        for (([a, b], force), target) in links.into_iter().zip(forces).zip(expected) {
            assert!((force - target).norm() < TOL);
            balance[a] += force;
            balance[b] -= force;
        }
        for id in [1, 2] {
            let node = mesh.node(id).unwrap();
            assert!((node.position - SUPPORT).norm() < TOL);
            assert_eq!(node.velocity, Vec3::ZERO);
            assert_eq!(node.reference, initial.node(id).unwrap().reference);
            assert!((balance[id] + node.load + mesh.gravity * node.mass).norm() < TOL);
        }
        assert_eq!(mesh.time(), initial.time());
        assert_eq!(mesh.node(0).unwrap().position, SUPPORT);
        assert_eq!(mesh.node(0).unwrap().velocity, Vec3::X);
    }
}

#[test]
fn geometric_gaps_require_correction_even_without_external_forces() {
    let mut mesh = chain();
    mesh.gravity = Vec3::ZERO;
    for id in [1, 2] {
        mesh.set_load(id, Vec3::ZERO).unwrap();
    }
    let (count, forces) = mesh.solve_static_links(&LINKS, 1, TOL).unwrap();
    assert_eq!(count, 1);
    assert_eq!(forces, [Vec3::ZERO; 2]);
    for id in [1, 2] {
        assert_eq!(mesh.node(id).unwrap().position, SUPPORT);
    }
    let (count, forces) = mesh.solve_static_links(&LINKS, 1, TOL).unwrap();
    assert_eq!(count, 0);
    assert_eq!(forces, [Vec3::ZERO; 2]);

    // A zero initial residual must not bypass validation of a duplicate
    // constraint. Its reaction would be indeterminate.
    let balanced = mesh.clone();
    assert!(mesh.solve_static_links(&[[1, 0], [0, 1]], 1, TOL).is_err());
    same_state(&mesh, &balanced);
}

#[test]
fn closing_a_link_that_would_collapse_a_bar_rolls_back_before_retry() {
    let mut mesh = Mesh::new(-Vec3::Y * 2.);
    mesh.use_lumped_gravity(); // The closed form gives weight to the bar mass too; ChMesh gives it none.
    mesh.add_node(Vec3::ZERO, true).unwrap();
    mesh.add_node(Vec3::X, false).unwrap();
    mesh.add_bar(0, 1, 1., 4., 16., 0.25).unwrap();
    mesh.add_node_with_mass(-Vec3::Y, false, 2.).unwrap();
    let pin = Vec3::X * 1.125;
    mesh.add_node(pin, true).unwrap();
    mesh.set_velocity(1, Vec3::X).unwrap();
    let before = mesh.clone();
    assert!(mesh.solve_static_links(&LINKS, 100, TOL).is_err());
    same_state(&mesh, &before);

    // A different support stretches the bar by 1/8 m. Both free nodes
    // weigh 4 N, and the first link must also carry the 2 N bar tension.
    let (_, reactions) = mesh
        .solve_static_links(&[[1, 2], [2, 3]], 100, TOL)
        .unwrap();
    assert!((reactions[0] - Vec3::new(2., 4., 0.)).norm() < TOL);
    assert!((reactions[1] - Vec3::new(2., 8., 0.)).norm() < TOL);
    assert!((mesh.bar_state(0).unwrap().force - 2.).abs() < TOL);
    for id in [1, 2] {
        assert!((mesh.node(id).unwrap().position - pin).norm() < TOL);
    }
}

#[test]
fn redundant_or_invalid_links_preserve_the_whole_chain() {
    let mut mesh = chain();
    let mut control = mesh.clone();
    for last in [
        [1, 0], // duplicate
        [0, 1], // reversed duplicate
        [2, 0], // cycle
        [2, 3], // second fixed anchor on the chain
        [0, 3], // two fixed nodes
        [2, 2],
        [2, 4],
        [usize::MAX, 1],
    ] {
        let links = [LINKS[0], LINKS[1], last];
        assert!(
            mesh.solve_static_links(&links, 100, TOL).is_err(),
            "{last:?}"
        );
        same_state(&mesh, &control);
    }
    assert_eq!(
        mesh.solve_static_links(&LINKS, 100, TOL).unwrap(),
        control.solve_static_links(&LINKS, 100, TOL).unwrap()
    );
    same_state(&mesh, &control);
}

#[test]
fn empty_links_reproduce_the_unconstrained_nonlinear_solution() {
    let mut mesh = Mesh::default();
    for point in [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z] {
        mesh.add_node(point, point != Vec3::X).unwrap();
    }
    mesh.add_tetra([0, 1, 2, 3], 24., 96., 0.).unwrap();
    mesh.set_load(1, Vec3::X * 2.).unwrap();
    let mut control = mesh.clone();
    let (count, reactions) = mesh.solve_static_links(&[], 100, TOL).unwrap();
    assert!(reactions.is_empty());
    assert_eq!(count, control.solve_static_nonlinear(100, TOL).unwrap());
    same_state(&mesh, &control);
    assert_eq!(mesh.node(1).unwrap().position, Vec3::X * 1.125);
}
