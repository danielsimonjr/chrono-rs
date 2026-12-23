//! Public regressions for peridynamic springs and irreversible rupture.
use chrono_rs::{
    math::Vec3,
    peridynamics::{Contact, Error, Node, Springs, System},
    physics::Nsc,
};

const DT: f64 = 0.125;
const LAW: Springs = Springs {
    density: 2.,
    stiffness: 16.,
    damping: 4.,
    max_stretch: None,
};

fn node(position: Vec3, velocity: Vec3, volume: f64) -> Node {
    Node {
        position,
        velocity,
        volume,
        fixed: false,
        boundary: false,
    }
}

fn near(a: Vec3, b: Vec3) {
    assert!((a - b).norm() < 1e-10, "{a:?} vs {b:?}");
}

#[test]
fn unequal_volumes_change_acceleration_without_scaling_the_spring_force() {
    let initial = 2. * Vec3::X + Vec3::Y;
    for limit in [None, Some(1.)] {
        let nodes = vec![node(Vec3::ZERO, Vec3::ZERO, 1.), node(Vec3::X, initial, 2.)];
        let law = Springs {
            max_stretch: limit,
            ..LAW
        };
        let mut model = System::new_springs(nodes, law, 1., Vec3::ZERO).unwrap();
        // At rest length only the axial part of the velocity contributes.
        near(model.response().forces[0], 8. * Vec3::X);
        near(model.response().forces[1], -8. * Vec3::X);
        assert_eq!(model.energy().unwrap().elastic, 0.);
        assert_eq!(model.step(DT, &[]), Ok(0));
        let va = 0.5 * Vec3::X;
        let vb = initial - 0.25 * Vec3::X;
        near(model.nodes()[0].velocity, va);
        near(model.nodes()[1].velocity, vb);
        near(2. * va + 4. * vb, 4. * initial);
        let delta = Vec3::X + DT * (vb - va);
        let axis = delta.normalized();
        let extension = delta.norm() - 1.;
        let force = axis * (16. * extension + 4. * axis.dot(vb - va));
        near(model.response().forces[0], force);
        near(model.response().forces[1], -force);
        assert!((model.energy().unwrap().elastic - 8. * extension * extension).abs() < 1e-12);
    }
}

#[test]
fn rupture_drops_only_the_failing_contribution_and_survives_a_failed_retry() {
    let mut support = node(Vec3::ZERO, Vec3::ZERO, 1.);
    support.fixed = true;
    // The longer spring comes first in bond order. When the second fails
    // it must leave the first spring's reaction on the shared node intact.
    let nodes = vec![
        node(2. * Vec3::X, 2. * Vec3::X, 1.),
        support,
        node(-Vec3::X, -2. * Vec3::X, 1.),
    ];
    let law = Springs {
        damping: 0.,
        max_stretch: Some(0.125),
        ..LAW
    };
    let mut model = System::new_springs(nodes, law, 2., Vec3::ZERO).unwrap();
    assert_eq!(model.step(DT, &[]), Ok(0));
    // Both extend by 1/4 m. Stretch equals the threshold for the long
    // spring and exceeds it for the short one.
    assert_eq!(model.response().breaks, [1]);
    assert_eq!(
        model.response().forces,
        [-4. * Vec3::X, 4. * Vec3::X, Vec3::ZERO]
    );
    assert_eq!(model.energy().unwrap().elastic, 0.5);
    assert!(model.bonds().iter().all(|b| !b.broken));
    assert!(model.nodes().iter().all(|n| !n.boundary));

    // A net -320 N moves the long spring's free end onto its support.
    let before = model.clone();
    assert_eq!(
        model.step(DT, &[-316. * Vec3::X, Vec3::ZERO, Vec3::ZERO]),
        Err(Error::NumericalFailure)
    );
    assert_eq!(model, before);
    // Retry with just enough force to stop the surviving spring's end.
    assert_eq!(
        model.step(DT, &[-28. * Vec3::X, Vec3::ZERO, Vec3::ZERO]),
        Ok(1)
    );
    assert!(!model.bonds()[0].broken && model.bonds()[1].broken);
    assert!(!model.nodes()[0].boundary && model.nodes()[1..].iter().all(|n| n.boundary));
    near(model.nodes()[2].velocity, -2. * Vec3::X);
    near(model.response().forces[1], 4. * Vec3::X);
    assert_eq!(model.energy().unwrap().elastic, 0.5);
    assert_eq!(model.step(DT, &[]), Ok(0));
    near(model.nodes()[0].velocity, -0.25 * Vec3::X);
}

#[test]
fn sliding_contact_resolves_the_velocity_after_axial_damping() {
    let mut wall = node(Vec3::ZERO, Vec3::ZERO, 1.);
    wall.fixed = true;
    let mut tether = wall;
    tether.position = 1.25 * Vec3::Z;
    let slider = node(0.75 * Vec3::Z, Vec3::X - 2. * Vec3::Z, 1.);
    let mut model = System::new_springs(vec![wall, slider, tether], LAW, 0.5, Vec3::ZERO).unwrap();
    assert_eq!(model.bonds().len(), 1);
    let contact = Contact {
        radius: 0.375,
        material: Nsc {
            friction: 0.25,
            restitution: 0.,
            ..Nsc::default()
        },
    };
    model.set_contact(contact, &[true, true, false]).unwrap();
    near(model.response().forces[1], 8. * Vec3::Z);
    model.step(DT, &[]).unwrap();
    // Free normal speed is -2 + 8*dt/2 = -1.5. The 2 kg node requires
    // n = 3 N s of normal impulse and t = 2 N s to stop sliding. The cone
    // projection of ChConstraintContactNormal::Project (one mass, so equal
    // diagonals) gives the normal impulse (mu t + n) / (1 + mu^2) and a
    // friction impulse of mu times that, which leaves the node separating.
    let [impact] = model.impacts() else {
        panic!("expected one contact")
    };
    assert_eq!((impact.a, impact.b), (0, 1));
    let normal = (0.25 * 2. + 3.) / (1. + 0.25 * 0.25);
    near(impact.impulse, normal * Vec3::Z - 0.25 * normal * Vec3::X);
    near(
        model.nodes()[1].velocity,
        (1. - 0.125 * normal) * Vec3::X + (-1.5 + normal / 2.) * Vec3::Z,
    );
}

#[test]
fn invalid_spring_coefficients_are_rejected() {
    let nodes = vec![
        node(Vec3::ZERO, Vec3::ZERO, 1.),
        node(Vec3::X, Vec3::ZERO, 1.),
    ];
    for law in [
        Springs { density: 0., ..LAW },
        Springs {
            stiffness: -1.,
            ..LAW
        },
        Springs {
            stiffness: f64::INFINITY,
            ..LAW
        },
        Springs {
            damping: f64::NAN,
            ..LAW
        },
        Springs {
            damping: -1.,
            ..LAW
        },
        Springs {
            max_stretch: Some(-0.1),
            ..LAW
        },
        Springs {
            max_stretch: Some(f64::NAN),
            ..LAW
        },
    ] {
        assert_eq!(
            System::new_springs(nodes.clone(), law, 1., Vec3::ZERO),
            Err(Error::InvalidInput)
        );
    }
}
