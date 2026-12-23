//! ChMatterPeriBB impacts from src/tests/rust/peri-fragments.sh.
use chrono_rs::{
    math::{Quat, Vec3},
    peridynamics::{Contact, Error, Material, Node, Obstacle, System},
    physics::Nsc,
};

const DT: f64 = 1. / 128.;
const ENVELOPES: [f64; 3] = [1. / 32., DT, DT / 2.];
const CONTACT: Contact = Contact {
    radius: 1. / 16.,
    material: Nsc {
        friction: 0.,
        restitution: 0.75,
        bounce_threshold: DT,
        recovery: 0.,
        max_recovery_speed: 0.,
    },
};

fn cloud(kind: usize) -> System {
    let base = if kind == 1 { 0.25 + 1. / 256. } else { 0.25 };
    let mut nodes = Vec::new();
    for i in 0..if kind == 2 { 2 } else { 1 } {
        let x = if kind == 2 {
            (2. * i as f64 - 1.) * 5. / 64.
        } else {
            0.
        };
        for j in [0., 1.] {
            nodes.push(Node {
                position: Vec3::new(x, base + j * 5. / 32., 0.),
                velocity: (j - 2.) * Vec3::Y,
                volume: 1. / 512.,
                fixed: false,
                boundary: true,
            });
        }
    }
    let material = Material {
        density: 512.,
        young: 128.,
        damping: 0.,
        max_stretch: 0.02,
    };
    System::new(nodes, material, 3. / 16., Vec3::ZERO).unwrap()
}

fn floor() -> Obstacle {
    Obstacle::Box {
        lengths: Vec3::new(2., 0.25, 2.),
        position: -0.125 * Vec3::Y,
        rotation: Quat::IDENTITY,
    }
}

fn check(v: Vec3, row: &[f64]) {
    let expected = Vec3::new(row[0], row[1], row[2]);
    assert!((v - expected).norm() < 1e-10, "{v:?} vs {expected:?}");
}

#[test]
fn survivors_and_loaded_contacts_match_cpp_through_recollision() {
    let mut rows = include_str!("peri-fragments.csv").lines();
    for kind in 0..3 {
        let mut model = cloud(kind);
        model.set_contact(CONTACT, &[]).unwrap();
        model.set_contact_quirks(true).unwrap();
        model.set_fragment_envelopes(ENVELOPES).unwrap();
        model.set_obstacles(vec![floor()]).unwrap();
        let mut events = Vec::new();
        for step in 0..=64 {
            let row: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|v| v.parse().unwrap())
                .collect();
            let n = model.nodes().len();
            if step > 0 {
                assert_eq!(
                    model.step(DT, &[]).unwrap(),
                    if step == 2 { n / 2 } else { 0 }
                );
            }
            let mask = model
                .bonds()
                .iter()
                .filter(|b| !b.broken)
                .fold(0, |bits, b| bits | (1 << (4 * b.a + b.b)));
            assert_eq!(row[..4], [kind as f64, step as f64, mask as f64, n as f64]);
            for (j, node) in model.nodes().iter().enumerate() {
                check(node.position, &row[4 + 6 * j..]);
                check(node.velocity, &row[7 + 6 * j..]);
            }
            let mut hits = model.impacts().to_vec();
            hits.sort_by_key(|h| (h.a, h.b));
            if !hits.is_empty() {
                events.push(step);
            }
            let at = 4 + 6 * n;
            assert_eq!(row[at], hits.len() as f64);
            assert_eq!(row.len(), at + 1 + 9 * hits.len());
            for (h, expected) in hits.iter().zip(row[at + 1..].as_chunks::<9>().0) {
                assert_eq!([h.a as f64, h.b as f64], expected[..2]);
                assert!((h.penetration + expected[2]).abs() < 1e-10);
                check(h.normal, &expected[3..]);
                check(h.impulse, &expected[6..]);
            }
            if step == 19 {
                assert!(hits.iter().all(|h| h.b < n && h.penetration < 0.));
                let before = model.clone();
                let loads = vec![Vec3::X * 1e50; n];
                assert_eq!(model.step(DT, &loads), Err(Error::NumericalFailure));
                assert_eq!(model, before);
            }
        }
        assert_eq!(
            events,
            if kind == 1 {
                vec![13, 19, 32, 33]
            } else {
                vec![13, 19, 32]
            }
        );
    }
    assert!(rows.next().is_none());
}

#[test]
fn fragment_envelopes_revalidate_changes_and_preserve_setup_on_error() {
    let mut model = cloud(0);
    assert_eq!(
        model.set_fragment_envelopes(ENVELOPES),
        Err(Error::InvalidInput)
    );
    model.set_contact(CONTACT, &[]).unwrap();
    model.set_obstacles(vec![floor()]).unwrap();
    model.set_fragment_envelopes(ENVELOPES).unwrap();
    let before = model.clone();
    for bad in [
        [-1., 0., 0.],
        [0., f64::NAN, 0.],
        [0., 0., 0.125],
        [1e30, 0., 0.],
        [0., 1e-100, 0.],
    ] {
        assert_eq!(model.set_fragment_envelopes(bad), Err(Error::InvalidInput));
        assert_eq!(model, before);
    }
    let invalid = Contact {
        radius: 1e30,
        ..CONTACT
    };
    assert_eq!(
        model.set_contact(invalid, &[false; 2]),
        Err(Error::InvalidInput)
    );
    let thin = Obstacle::Box {
        lengths: Vec3::new(1., 0.001, 1.),
        position: Vec3::ZERO,
        rotation: Quat::IDENTITY,
    };
    assert_eq!(model.set_obstacles(vec![thin]), Err(Error::InvalidInput));
    assert_eq!(model, before);
    model.step(DT, &[]).unwrap();
    assert_eq!(
        model.set_fragment_envelopes([0.; 3]),
        Err(Error::InvalidInput)
    );
}

#[test]
fn scalar_contacts_test_rebound_speed_and_exclude_intact_pairs() {
    // Touching spheres. The incident speed is above the threshold in both
    // cases but restitution must put the rebound strictly above it too.
    for (speed, horizon, expected) in [
        (2. * DT, 1. / 16., 0.),
        (4. * DT, 1. / 16., 2. * DT),
        (4. * DT, 1. / 8., -4. * DT),
    ] {
        let fixed = Node {
            position: Vec3::ZERO,
            velocity: Vec3::ZERO,
            volume: 1.,
            fixed: true,
            boundary: true,
        };
        let incoming = Node {
            position: Vec3::Y * 0.125,
            velocity: -Vec3::Y * speed,
            fixed: false,
            ..fixed
        };
        let material = Material {
            young: 1.,
            density: 1.,
            damping: 0.,
            max_stretch: 1.,
        };
        let mut model = System::new(vec![fixed, incoming], material, horizon, Vec3::ZERO).unwrap();
        let mut contact = CONTACT;
        contact.material.restitution = 0.5;
        model.set_contact(contact, &[]).unwrap();
        model.set_fragment_envelopes(ENVELOPES).unwrap();
        model.step(DT, &[]).unwrap();
        assert!((model.nodes()[1].velocity.y - expected).abs() < 1e-12);
        assert_eq!(model.impacts().len(), usize::from(horizon < 0.125));
    }
}
