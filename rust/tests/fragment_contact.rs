//! Boundary contact coupled to ChMatterPeriBB and ChMatterPeriBBimplicit.
use chrono_rs::{
    math::Vec3,
    peridynamics::{Contact, Error, Implicit, Material, Node, System},
    physics::Nsc,
};

const DT: f64 = 0.125;
const MATERIAL: Material = Material {
    young: 4.,
    density: 1.,
    damping: 0.,
    max_stretch: 0.125,
};
const OPTIONS: Implicit = Implicit {
    break_stretch: 0.6,
    tolerance: 1e-12,
    max_iterations: 100,
};

fn node(x: f64, velocity: Vec3, fixed: bool) -> Node {
    Node {
        position: Vec3::X * x,
        velocity,
        volume: 1.,
        fixed,
        boundary: false,
    }
}

fn contact(radius: f64) -> Contact {
    Contact {
        radius,
        material: Nsc {
            friction: 0.,
            recovery: 0.,
            restitution: 0.,
            ..Nsc::default()
        },
    }
}

fn near(a: Vec3, b: Vec3) {
    assert!((a - b).norm() < 1e-9, "{a:?} vs {b:?}");
}

#[test]
fn explicit_sliding_impulse_obeys_restitution_and_the_friction_cone() {
    let initial = Vec3::new(-2., 3., 4.);
    let nodes = vec![node(0., Vec3::ZERO, false), node(0.875, initial, false)];
    let mut model = System::new(nodes, MATERIAL, 0.5, Vec3::ZERO).unwrap();
    let mut settings = contact(0.5);
    settings.material.friction = 0.2;
    settings.material.restitution = 0.5;
    model.set_contact(settings, &[true, true]).unwrap();
    assert_eq!(model.step(DT, &[]), Ok(0));
    let [impact] = model.impacts() else {
        panic!("expected one impact")
    };
    assert_eq!((impact.a, impact.b), (0, 1));
    near(impact.normal, Vec3::X);
    assert_eq!(impact.penetration, 0.125);
    // Restitution asks for a normal impulse n = 1.5 N s (relative normal
    // speed from -2 to +1 with two unit masses) and stopping the slip for
    // t = 2.5 N s against (3,4). The cone projection of
    // ChConstraintContactNormal::Project (equal diagonals) gives the normal
    // impulse (0.2 t + n) / (1 + 0.2^2) and 0.2 times that against (3,4).
    let normal = (0.2 * 2.5 + 1.5) / (1. + 0.2 * 0.2);
    let impulse = Vec3::new(normal, -0.2 * normal * 0.6, -0.2 * normal * 0.8);
    near(impact.impulse, impulse);
    near(model.nodes()[0].velocity, -impulse);
    near(model.nodes()[1].velocity, initial + impulse);
    near(
        model.nodes()[1].position,
        Vec3::X * 0.875 + (initial + impulse) * DT,
    );
    model.step(DT, &[]).unwrap();
    assert!(model.impacts().is_empty());
}

fn coupled(x: f64, sweeps: usize, extra: Vec<Node>) -> System {
    let mut nodes = vec![
        node(0., Vec3::ZERO, true),
        node(1., Vec3::ZERO, false),
        node(x, -2. * Vec3::X, false),
    ];
    nodes.extend(extra);
    let flags = vec![true; nodes.len()];
    let options = Implicit {
        max_iterations: sweeps,
        ..OPTIONS
    };
    let mut model = System::new_implicit(nodes, MATERIAL, 1., Vec3::ZERO, options).unwrap();
    model.set_contact(contact(0.625), &flags).unwrap();
    model
}

#[test]
fn touching_fragment_and_intact_bond_share_one_implicit_solve() {
    let mut model = coupled(2.25, 100, vec![]);
    assert_eq!(model.step(DT, &[]), Ok(0));
    let [impact] = model.impacts() else {
        panic!("expected only the unbonded pair")
    };
    assert_eq!((impact.a, impact.b), (1, 2));
    assert_eq!(impact.penetration, 0.);
    // A perfectly inelastic impact locks the two normal speeds together.
    // The grounded unit bond contributes an implicit stiffness of 24 N/m.
    let v = -2. / (2. + 24. * DT * DT);
    near(model.nodes()[1].velocity, Vec3::X * v);
    near(model.nodes()[2].velocity, Vec3::X * v);
    near(impact.impulse, Vec3::X * (2. + v));
    near(model.response().forces[1], Vec3::X * (-24. * DT * v));
}

#[test]
fn failed_coupled_solve_retains_last_successful_impacts() {
    // First only an isolated pair collides, which two sweeps solve (the
    // second sweep measures no incoming violation, as ChSolverPSOR does).
    // The next step needs more when the incoming fragment reaches the
    // supported node.
    let extra = vec![node(10., Vec3::ZERO, true), node(11.25, -Vec3::X, false)];
    let mut model = coupled(2.5, 2, extra);
    model.step(DT, &[]).unwrap();
    assert_eq!(model.impacts().len(), 1);
    near(model.impacts()[0].impulse, Vec3::X);
    let before = model.clone();
    assert_eq!(model.step(DT, &[]), Err(Error::NonConvergence));
    assert_eq!(model, before);
    let mut loads = [Vec3::ZERO; 5];
    loads[2] = 16. * Vec3::X;
    assert_eq!(model.step(DT, &loads), Ok(0));
    assert_eq!(model.time(), 2. * DT);
}

#[test]
fn broken_faces_become_contact_candidates_only_after_damage_commit() {
    for flags in [[true, true], [false, false]] {
        let nodes = vec![node(0., Vec3::ZERO, true), node(1., 2.75 * Vec3::X, false)];
        let mut model = System::new_implicit(nodes, MATERIAL, 1., Vec3::ZERO, OPTIONS).unwrap();
        model.set_contact(contact(1.), &flags).unwrap();
        // The spheres overlap throughout, including while the bond is
        // compression-only. Breaking it should enable contact on the next step.
        for _ in 0..3 {
            assert_eq!(model.step(DT, &[]), Ok(0));
            assert!(model.impacts().is_empty());
        }
        assert_eq!(model.response().breaks, [0]);
        assert_eq!(model.step(DT, &[Vec3::ZERO, -80. * Vec3::X]), Ok(1));
        assert!(model.impacts().is_empty());
        assert!(model.nodes().iter().all(|n| n.boundary));
        near(model.nodes()[1].velocity, -8. * Vec3::X);
        assert_eq!(model.step(DT, &[]), Ok(0));
        assert_eq!(model.impacts().len(), 1);
        near(model.impacts()[0].impulse, 8. * Vec3::X);
        near(model.nodes()[1].velocity, Vec3::ZERO);
    }
}

#[test]
fn flags_and_fixed_supports_filter_unbonded_neighbors() {
    let nodes = vec![
        node(0., Vec3::ZERO, true),
        node(1., -Vec3::X, false),
        node(4., Vec3::ZERO, true),
        node(5., Vec3::ZERO, true),
    ];
    let mut model = System::new(nodes, MATERIAL, 0.5, Vec3::ZERO).unwrap();
    let flags = [true, false, true, true];
    assert!(model.set_contact(contact(0.), &flags).is_err());
    assert!(model.set_contact(contact(0.625), &flags[..3]).is_err());
    model.set_contact(contact(0.625), &flags).unwrap();
    model.step(DT, &[]).unwrap();
    assert!(model.impacts().is_empty());
    near(model.nodes()[1].velocity, -Vec3::X);
    let before = model.clone();
    assert!(model.set_contact(contact(0.625), &[true; 4]).is_err());
    assert_eq!(model, before);
}
