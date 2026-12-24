//! Linearized implicit Euler reactions on the first node of each XYZ link.
use chrono_rs::{fea::Mesh, math::Vec3};

const DT: f64 = 0.125;
const LINKS: [[usize; 2]; 2] = [[1, 0], [2, 1]];

fn close(actual: Vec3, expected: Vec3) {
    assert!(
        (actual - expected).norm() < 1e-11,
        "{actual:?} vs {expected:?}"
    );
}

fn same_state(mesh: &Mesh, initial: &Mesh) {
    assert_eq!(mesh.time(), initial.time());
    assert_eq!(mesh.gravity, initial.gravity);
    let mut id = 0;
    while let Some(b) = initial.node(id) {
        let a = mesh.node(id).unwrap();
        assert_eq!(
            (a.position, a.velocity, a.load),
            (b.position, b.velocity, b.load)
        );
        assert_eq!(
            (a.mass, a.reference, a.fixed),
            (b.mass, b.reference, b.fixed)
        );
        id += 1;
    }
    assert!(mesh.node(id).is_none());
}

fn chain() -> Mesh {
    let mut mesh = Mesh::new(-Vec3::Z * 6.);
    for (mass, speed, load) in [
        (2., Vec3::new(-1., 1., 0.), Vec3::new(2., 1., -3.)),
        (1., Vec3::new(1., 2., -1.), Vec3::new(1., -2., 4.)),
        (5., Vec3::new(0., -1., 1.), Vec3::new(-3., 1., -1.)),
    ] {
        let id = mesh.add_node_with_mass(Vec3::X, false, mass).unwrap();
        mesh.set_velocity(id, speed).unwrap();
        mesh.set_load(id, load).unwrap();
    }
    mesh
}

#[test]
fn a_free_chain_shares_momentum_and_reports_signed_forces_in_input_order() {
    // The applied forces cancel. The three nodes start with (-1,-1,4)
    // kg m/s in total, then gravity adds -6 N s along Z.
    let speed = Vec3::new(-1., -1., -2.) / 8.;
    let first = Vec3::new(-12., 19., -11.);
    let second = Vec3::new(-2., 34., -19.);
    let initial = chain();
    for (links, expected) in [
        (LINKS, [first, second]),
        ([[1, 2], [0, 1]], [-second, -first]),
    ] {
        let mut mesh = initial.clone();
        let reactions = mesh.step_chrono_links(DT, &links).unwrap();
        assert_eq!(mesh.time(), DT);
        assert_eq!(reactions.len(), links.len());
        let mut forces = [Vec3::ZERO; 3];
        for (([a, b], force), target) in links.into_iter().zip(reactions).zip(expected) {
            close(force, target);
            forces[a] += force;
            forces[b] -= force;
        }
        for (id, force) in forces.into_iter().enumerate() {
            let old = initial.node(id).unwrap();
            let next = mesh.node(id).unwrap();
            close(next.velocity, speed);
            close(next.position, old.position + speed * DT);
            let net = old.load + mesh.gravity * old.mass + force;
            close((next.velocity - old.velocity) * old.mass, net * DT);
        }
    }
}

#[test]
fn fixed_endpoint_recovery_is_clamped_per_component_until_the_gap_closes() {
    let mut mesh = Mesh::new(-Vec3::Z * 6.);
    mesh.add_node(Vec3::ZERO, true).unwrap();
    mesh.add_node_with_mass(Vec3::new(0.125, -0.25, 0.03125), false, 2.)
        .unwrap();
    mesh.set_velocity(1, Vec3::X).unwrap();
    mesh.set_load(1, Vec3::new(2., 1., -2.)).unwrap();
    let mut reversed = mesh.clone();
    for speed in [
        Vec3::new(-0.6, 0.6, -0.25),
        Vec3::new(-0.4, 0.6, 0.),
        Vec3::Y * 0.6,
        Vec3::Y * 0.2,
        Vec3::ZERO,
    ] {
        let old = *mesh.node(1).unwrap();
        let force = mesh.step_chrono_links(DT, &[[1, 0]]).unwrap()[0];
        let opposite = reversed.step_chrono_links(DT, &[[0, 1]]).unwrap()[0];
        close(
            force,
            (speed - old.velocity) * (old.mass / DT) - old.load - mesh.gravity * old.mass,
        );
        close(opposite, -force);
        for trial in [&mesh, &reversed] {
            close(trial.node(1).unwrap().velocity, speed);
            close(trial.node(1).unwrap().position, old.position + speed * DT);
            assert_eq!(trial.node(0).unwrap().position, Vec3::ZERO);
            assert_eq!(trial.node(0).unwrap().velocity, Vec3::ZERO);
        }
    }
    close(mesh.node(1).unwrap().position, Vec3::ZERO);
}

#[test]
fn bar_collapse_rolls_back_before_retry_with_the_same_implicit_tangent() {
    let mut mesh = Mesh::default();
    mesh.add_node(Vec3::ZERO, true).unwrap();
    mesh.add_node(Vec3::X, false).unwrap();
    mesh.add_bar(0, 1, 1., 2., 32., 0.125).unwrap();
    mesh.add_node_with_mass(Vec3::X, false, 2.).unwrap();
    for id in [1, 2] {
        mesh.set_velocity(id, Vec3::X).unwrap();
    }
    // M + c dt + k dt² = 4. Including incoming damping, the common
    // speed is (3 + dt*(F - 4))/4. At -8 m/s the bar would collapse.
    mesh.set_load(2, -Vec3::X * 276.).unwrap();
    let initial = mesh.clone();
    assert!(mesh.step_chrono_links(DT, &[[1, 2]]).is_err());
    same_state(&mesh, &initial);
    mesh.set_load(2, -Vec3::X * 4.).unwrap();
    let mut free = mesh.clone();
    assert!(free.step_chrono_links(DT, &[]).unwrap().is_empty());
    close(free.node(1).unwrap().velocity, Vec3::X * 0.25);
    close(free.node(2).unwrap().velocity, Vec3::X * 0.75);

    let force = mesh.step_chrono_links(DT, &[[1, 2]]).unwrap()[0];
    close(force, Vec3::X * 4.);
    for id in [1, 2] {
        close(mesh.node(id).unwrap().velocity, Vec3::X * 0.5);
        close(mesh.node(id).unwrap().position, Vec3::X * 1.0625);
    }
}

#[test]
fn redundant_or_invalid_links_preserve_the_chain() {
    let mut mesh = chain();
    mesh.add_node(Vec3::X, true).unwrap();
    mesh.add_node(Vec3::X, true).unwrap();
    let mut control = mesh.clone();
    for bad in [
        [1, 0], // duplicate
        [0, 1], // reversed duplicate
        [0, 2], // cycle
        [3, 4], // both fixed
        [1, 1],
        [0, 5],
        [usize::MAX, 2],
    ] {
        assert!(mesh
            .step_chrono_links(DT, &[LINKS[0], LINKS[1], bad])
            .is_err());
        same_state(&mesh, &control);
    }
    // Different endpoints of one chain cannot both be anchored.
    let pinned = [LINKS[0], LINKS[1], [0, 3], [2, 4]];
    assert!(mesh.step_chrono_links(DT, &pinned).is_err());
    same_state(&mesh, &control);
    for dt in [0., -DT, f64::INFINITY, f64::NAN] {
        assert!(mesh.step_chrono_links(dt, &LINKS).is_err());
        same_state(&mesh, &control);
    }
    assert_eq!(
        mesh.step_chrono_links(DT, &LINKS).unwrap(),
        control.step_chrono_links(DT, &LINKS).unwrap()
    );
    same_state(&mesh, &control);
}
