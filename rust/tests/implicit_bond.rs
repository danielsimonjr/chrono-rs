//! Public API regressions for ChMatterPeriBBimplicit.
use chrono_rs::{
    math::Vec3,
    peridynamics::{Error, Implicit, Material, Node, System},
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

fn close(a: f64, b: f64) {
    assert!((a - b).abs() < 1e-11, "{a} vs {b}");
}

#[test]
fn damped_pair_matches_implicit_momentum_balance_on_every_step() {
    let material = Material {
        damping: 0.15,
        ..MATERIAL
    };
    let nodes = vec![node(0., Vec3::ZERO, true), node(1., Vec3::X * 0.25, false)];
    let mut model = System::new_implicit(nodes, material, 1., -Vec3::X, OPTIONS).unwrap();
    let (mut x, mut v) = (1., 0.25);
    for force in [2., 1., -2., 0., 1.] {
        // Unit masses and volumes, intact family volumes of two give k = 6E.
        v = (v + DT * (force - 1. - 24. * (x - 1.))) / (1. + 24. * DT * (DT + material.damping));
        x += DT * v;
        assert_eq!(model.step(DT, &[Vec3::Y, Vec3::X * force]), Ok(0));
        assert_eq!(model.nodes()[0], node(0., Vec3::ZERO, true));
        close(model.nodes()[1].velocity.x, v);
        close(model.nodes()[1].position.x, x);
        close(
            model.response().forces[1].x,
            -24. * (x - 1. + material.damping * v),
        );
        assert!(!model.bonds()[0].fractured);
    }
}

#[test]
fn fracture_removes_tension_but_preserves_compression_until_break() {
    let nodes = vec![node(0., Vec3::ZERO, true), node(1., Vec3::X * 2.75, false)];
    let mut model = System::new_implicit(nodes, MATERIAL, 1., Vec3::ZERO, OPTIONS).unwrap();
    assert_eq!(model.step(DT, &[]), Ok(0));
    close(model.nodes()[1].position.x, 1.25);
    assert_eq!(model.response().fractures, [0]);
    assert!(model.response().breaks.is_empty());
    assert!(!model.bonds()[0].fractured);
    assert_eq!(model.step(DT, &[]), Ok(0));
    close(model.nodes()[1].position.x, 1.5);
    close(model.nodes()[1].velocity.x, 2.);
    assert!(model.bonds()[0].fractured && !model.bonds()[0].broken);
    assert!(model.nodes().iter().all(|n| !n.boundary));
    assert_eq!(model.response().elastic_energy, 0.);
    assert!(model.response().fractures.is_empty());

    // On closure the fractured neighbor no longer counts in either family,
    // doubling k to 48. The unconstrained speed would have been -8.
    let closing = [Vec3::ZERO, -80. * Vec3::X];
    let mut compressed = model.clone();
    assert_eq!(compressed.step(DT, &closing), Ok(0));
    let v = (-8. - DT * 48. * 0.5) / (1. + 48. * DT * DT);
    close(compressed.nodes()[1].velocity.x, v);
    close(compressed.response().forces[1].x, -48. * (0.5 + DT * v));
    assert!(compressed.bonds()[0].fractured && !compressed.bonds()[0].broken);

    // Continuing to separate instead causes complete failure before closure.
    assert_eq!(model.step(DT, &[]), Ok(0));
    assert_eq!(model.response().breaks, [0]);
    assert!(!model.bonds()[0].broken);
    assert_eq!(model.step(DT, &closing), Ok(1));
    close(model.nodes()[1].velocity.x, -8.);
    close(model.nodes()[1].position.x, 0.75);
    assert!(model.bonds()[0].fractured && model.bonds()[0].broken);
    assert!(model.nodes().iter().all(|n| n.boundary));
    assert_eq!(model.response().forces, [Vec3::ZERO; 2]);
    assert_eq!(model.step(DT, &[]), Ok(0));
}

#[test]
fn failed_sweep_preserves_pending_damage_for_retry() {
    // A transverse launch crosses both thresholds in one step without
    // exciting an axial impulse. A separate three-node chain starts at rest.
    let nodes = vec![
        node(0., Vec3::ZERO, true),
        node(1., 12. * Vec3::Y, false),
        node(4., Vec3::ZERO, true),
        node(5., Vec3::ZERO, false),
        node(6., Vec3::ZERO, false),
    ];
    let options = Implicit {
        max_iterations: 1,
        ..OPTIONS
    };
    let mut model = System::new_implicit(nodes, MATERIAL, 1., Vec3::ZERO, options).unwrap();
    assert_eq!(model.step(DT, &[]), Ok(0));
    assert_eq!(model.response().fractures.len(), 1);
    assert_eq!(model.response().breaks, model.response().fractures);
    let before = model.clone();
    let mut loads = [Vec3::ZERO; 5];
    loads[3] = 8. * Vec3::X;
    loads[4] = 16. * Vec3::X;
    assert_eq!(model.step(DT, &loads), Err(Error::NonConvergence));
    assert_eq!(model, before);
    assert_eq!(model.step(DT, &[]), Ok(1));
    let bond = model.bonds()[before.response().breaks[0]];
    assert!(bond.fractured && bond.broken);
    assert!(model.nodes()[..2].iter().all(|n| n.boundary));
    assert!(model.nodes()[2..].iter().all(|n| !n.boundary));
    assert_eq!(model.time(), 2. * DT);
}

#[test]
fn invalid_damage_and_solver_parameters_are_rejected() {
    for options in [
        Implicit {
            break_stretch: 0.12,
            ..OPTIONS
        },
        Implicit {
            break_stretch: f64::NAN,
            ..OPTIONS
        },
        Implicit {
            tolerance: 0.,
            ..OPTIONS
        },
        Implicit {
            tolerance: f64::INFINITY,
            ..OPTIONS
        },
        Implicit {
            max_iterations: 0,
            ..OPTIONS
        },
        Implicit {
            max_iterations: 100_001,
            ..OPTIONS
        },
    ] {
        let nodes = vec![node(0., Vec3::ZERO, true), node(1., Vec3::ZERO, false)];
        assert_eq!(
            System::new_implicit(nodes, MATERIAL, 1., Vec3::ZERO, options),
            Err(Error::InvalidInput)
        );
    }
}
