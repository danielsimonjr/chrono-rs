//! Two ChMatterPeriBB matters in one ChPeridynamics, from
//! src/tests/rust/peri-composite.sh.
use chrono_rs::{
    math::{Frame, Vec3},
    peridynamics::{Contact, Error, Fill, Material, Matter, Node, Normalization, Part, System},
    physics::Nsc,
};

/// Absolute tolerance of positions (m), velocities (m/s), gaps (m),
/// normals and impulses (N s).
const TOL: f64 = 1e-12;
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

fn material(young: f64, damping: f64, max_stretch: f64) -> Material {
    Material {
        young,
        // Unused by a composite system: the node masses are given.
        density: 1.,
        damping,
        max_stretch,
    }
}

/// Scene 0: one exposed two-node fragment per matter.
fn fragments() -> System {
    fragments_at([-1.6, -1.4])
}

/// The fragments with the second one at the given vertical speeds (m/s).
fn fragments_at(second: [f64; 2]) -> System {
    let mut nodes = Vec::new();
    for k in 0..2 {
        let x = (2. * k as f64 - 1.) * 5. / 64.;
        for j in 0..2 {
            nodes.push(Node {
                position: Vec3::new(x, 0.25 + j as f64 * 5. / 32., 0.),
                velocity: Vec3::new(0.5 - k as f64, [[-2., -1.], second][k][j], 0.),
                volume: 1. / 512.,
                fixed: false,
                boundary: true,
            });
        }
    }
    let parts = vec![
        Part {
            matter: Matter::Brittle(material(128., 0., 0.02)),
            nodes: vec![0, 1],
            horizon: None,
        },
        Part {
            matter: Matter::Brittle(material(512., 0.01, 0.5)),
            nodes: vec![2, 3],
            horizon: None,
        },
    ];
    let mut model =
        System::new_composite(nodes, vec![1., 1., 2., 2.], parts, 3. / 16., Vec3::ZERO).unwrap();
    model.set_contact(CONTACT, &[]).unwrap();
    model.set_fragment_envelopes(ENVELOPES).unwrap();
    model
}

/// Scene 1: the layered box with shared middle cells.
fn layered() -> System {
    let fill = Fill {
        spacing: 0.5,
        frame: Frame::IDENTITY,
        horizon_factor: 2.1,
        collision_factor: 0.375,
    };
    let layered = fill
        .layered_box(Vec3::new(3., 1., 1.), 0., 0, &[1.25, 2.], true)
        .unwrap();
    let mut nodes = layered.cloud.nodes;
    for n in &mut nodes {
        n.boundary = false;
        n.velocity = Vec3::new(0.4 * n.position.x, 0., 0.);
    }
    let mut parts = vec![
        Part {
            matter: Matter::Brittle(material(2e4, 0., 0.01)),
            nodes: Vec::new(),
            horizon: None,
        },
        Part {
            matter: Matter::Brittle(material(5e4, 0.002, 0.05)),
            nodes: Vec::new(),
            horizon: None,
        },
    ];
    for (i, &(layer, next)) in layered.layers.iter().enumerate() {
        parts[layer].nodes.push(i);
        if let Some(next) = next {
            parts[next].nodes.push(i);
        }
    }
    // FillBox keeps the full node mass on the shared, half-volume nodes.
    let masses = vec![800. * 0.125; nodes.len()];
    System::new_composite(
        nodes,
        masses,
        parts,
        layered.cloud.horizon,
        Vec3::new(0., -9.81, 0.),
    )
    .unwrap()
}

fn check(v: Vec3, row: &[f64]) {
    let expected = Vec3::new(row[0], row[1], row[2]);
    assert!((v - expected).norm() <= TOL, "{v:?} vs {expected:?}");
}

fn intact(model: &System, material: usize) -> usize {
    model
        .bonds()
        .iter()
        .filter(|b| b.material == material && !b.broken)
        .count()
}

/// Scene 3: two rows of four interior nodes, one per matter, with the
/// horizons 0.375 and 0.775 m of ChPeridynamics::Fill with spacing 0.25 m
/// and horizon factors 1.5 and 3.1, stretched at 0.4 x along x.
fn horizons() -> System {
    let mut nodes = Vec::new();
    let mut masses = Vec::new();
    for k in 0..2 {
        for j in 0..4 {
            let x = 0.25 * j as f64;
            nodes.push(Node {
                position: Vec3::new(x, k as f64, 0.),
                velocity: Vec3::new(0.4 * x, 0., 0.),
                volume: 1. / 256.,
                fixed: false,
                boundary: false,
            });
            masses.push((1. + k as f64) / 4.);
        }
    }
    let parts = vec![
        Part {
            matter: Matter::Brittle(material(128., 0., 0.5)),
            nodes: vec![0, 1, 2, 3],
            horizon: Some(1.5 * 0.25),
        },
        Part {
            matter: Matter::Brittle(material(512., 0.01, 0.5)),
            nodes: vec![4, 5, 6, 7],
            horizon: Some(3.1 * 0.25),
        },
    ];
    System::new_composite(nodes, masses, parts, 0.375, Vec3::ZERO).unwrap()
}

#[test]
fn two_matters_match_cpp_for_50_steps() {
    let mut rows = include_str!("peri-composite.csv").lines();
    let mut worst = 0f64;
    for scene in 0..4 {
        let mut model = match scene {
            0 => fragments(),
            1 => layered(),
            3 => horizons(),
            _ => {
                // Scene 2: the bonded nodes of the second fragment collide
                // under the compiled contact.
                let mut model = fragments_at([-2., -1.]);
                model.set_contact_quirks(true).unwrap();
                model
            }
        };
        let mut events = Vec::new();
        let mut cross = false;
        for step in 0..=50 {
            let row: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|v| v.parse().unwrap())
                .collect();
            let n = model.nodes().len();
            if step > 0 {
                model.step(DT, &[]).unwrap();
            }
            assert_eq!(
                row[..5],
                [
                    scene as f64,
                    step as f64,
                    intact(&model, 0) as f64,
                    intact(&model, 1) as f64,
                    n as f64
                ],
                "scene {scene} step {step}"
            );
            for (j, node) in model.nodes().iter().enumerate() {
                for (v, at) in [(node.position, 5 + 6 * j), (node.velocity, 8 + 6 * j)] {
                    let e = Vec3::new(row[at], row[at + 1], row[at + 2]);
                    assert!(
                        (v - e).norm() <= TOL,
                        "scene {scene} step {step} node {j}: {v:?} vs {e:?}"
                    );
                    worst = worst.max((v - Vec3::new(row[at], row[at + 1], row[at + 2])).norm());
                }
            }
            let mut hits = model.impacts().to_vec();
            hits.sort_by_key(|h| (h.a, h.b));
            if !hits.is_empty() {
                events.push(step);
            }
            let at = 5 + 6 * n;
            assert_eq!(row[at], hits.len() as f64, "scene {scene} step {step}");
            assert_eq!(row.len(), at + 1 + 9 * hits.len());
            for (h, expected) in hits.iter().zip(row[at + 1..].as_chunks::<9>().0) {
                assert_eq!([h.a as f64, h.b as f64], expected[..2]);
                assert!((h.penetration + expected[2]).abs() <= TOL);
                check(h.normal, &expected[3..]);
                check(h.impulse, &expected[6..]);
                cross |= h.a < 2 && h.b >= 2 && h.impulse.norm() > 0.;
            }
        }
        match scene {
            0 => {
                // Matter 0 breaks, matter 1 holds, and the matters collide.
                assert_eq!((intact(&model, 0), intact(&model, 1)), (0, 1));
                assert_eq!(events, [5]);
                assert!(cross);
            }
            1 => {
                assert_eq!((intact(&model, 0), intact(&model, 1)), (18, 80));
                assert!(events.is_empty());
            }
            3 => {
                // Each matter bonds within the horizon of its own nodes.
                assert_eq!((intact(&model, 0), intact(&model, 1)), (3, 6));
                assert!(events.is_empty());
            }
            _ => {
                assert_eq!((intact(&model, 1), events), (1, vec![5, 32]));
                assert!(model.impacts().is_empty());
            }
        }
    }
    assert!(rows.next().is_none());
    eprintln!("largest error {worst:e}");
}

#[test]
fn bonds_stay_inside_one_matter() {
    let model = layered();
    let horizon = 1.05;
    let parts = [&model.parts()[0].nodes, &model.parts()[1].nodes];
    let only = |k: usize, i: usize| parts[k].contains(&i) && !parts[1 - k].contains(&i);
    let shared = |i: usize| parts[0].contains(&i) && parts[1].contains(&i);
    let nodes = model.nodes();
    let bonded = |a: usize, b: usize, k: usize| {
        model
            .bonds()
            .iter()
            .any(|bond| (bond.a, bond.b) == (a.min(b), a.max(b)) && bond.material == k)
    };
    let within = |a: usize, b: usize| (nodes[a].position - nodes[b].position).norm() < horizon;
    let mut separate = 0;
    let mut twice = 0;
    for a in 0..nodes.len() {
        for b in a + 1..nodes.len() {
            if !within(a, b) {
                continue;
            }
            if (only(0, a) && only(1, b)) || (only(1, a) && only(0, b)) {
                assert!(!bonded(a, b, 0) && !bonded(a, b, 1));
                separate += 1;
            }
            if shared(a) && shared(b) {
                assert!(bonded(a, b, 0) && bonded(a, b, 1));
                twice += 1;
            }
        }
    }
    assert!(separate > 0 && twice > 0, "{separate} {twice}");
    assert_eq!(model.bonds().len(), 54 + 80);
    assert!(model
        .bonds()
        .windows(2)
        .all(|w| w[0].material <= w[1].material));
}

#[test]
fn one_part_is_the_single_law_system() {
    let mut cloud = Fill::new(0.25)
        .generate(chrono_rs::peridynamics::Shape::Box {
            lengths: Vec3::new(1., 0.5, 0.5),
            randomness: 0.2,
            seed: 3,
        })
        .unwrap();
    for (i, n) in cloud.nodes.iter_mut().enumerate() {
        n.velocity = Vec3::new(0.3 * n.position.x, 0.1 * (i % 3) as f64, 0.);
    }
    let m = Material {
        young: 3e3,
        density: 700.,
        damping: 0.001,
        max_stretch: 0.01,
    };
    let g = Vec3::new(0., -9.81, 0.);
    let mut single = System::new(cloud.nodes.clone(), m, cloud.horizon, g).unwrap();
    let masses = cloud.nodes.iter().map(|n| 700. * n.volume).collect();
    let part = Part {
        matter: Matter::Brittle(m),
        nodes: (0..cloud.nodes.len()).collect(),
        horizon: None,
    };
    let mut composite =
        System::new_composite(cloud.nodes.clone(), masses, vec![part], cloud.horizon, g).unwrap();
    let mut broken = 0;
    for _ in 0..40 {
        let count = single.step(0.002, &[]).unwrap();
        assert_eq!(composite.step(0.002, &[]), Ok(count));
        broken += count;
        assert_eq!(single.nodes(), composite.nodes());
        assert_eq!(single.response(), composite.response());
    }
    assert!(broken > 0);
    assert_eq!(single.energy(), composite.energy());
}

#[test]
fn invalid_composites_are_rejected() {
    let base = fragments();
    let nodes = base.nodes().to_vec();
    let parts = base.parts().to_vec();
    let g = Vec3::ZERO;
    let build = |masses: Vec<f64>, parts: Vec<Part>| {
        System::new_composite(nodes.clone(), masses, parts, 3. / 16., g)
    };
    let ok = vec![1., 1., 2., 2.];
    assert!(build(ok.clone(), parts.clone()).is_ok());
    let mut bad_parts: Vec<Vec<Part>> = vec![Vec::new()];
    let mut p = parts.clone();
    p[1].nodes.push(4);
    bad_parts.push(p);
    let mut p = parts.clone();
    p[0].nodes.push(0);
    bad_parts.push(p);
    let mut p = parts.clone();
    p[0].matter = Matter::Brittle(material(0., 0., 0.02));
    bad_parts.push(p);
    let mut p = parts.clone();
    p[1].matter = Matter::Brittle(material(512., 0.01, f64::NAN));
    bad_parts.push(p);
    bad_parts.push(vec![parts[0].clone(); 65]);
    for p in bad_parts {
        assert_eq!(build(ok.clone(), p), Err(Error::InvalidInput));
    }
    for masses in [
        vec![1., 1., 2.],
        vec![1., 0., 2., 2.],
        vec![1., 1., f64::NAN, 2.],
        vec![1., 1., 2., -2.],
    ] {
        assert_eq!(build(masses, parts.clone()), Err(Error::InvalidInput));
    }
    assert_eq!(
        System::new_composite(nodes.clone(), ok.clone(), parts.clone(), 0., g),
        Err(Error::InvalidInput)
    );
    // 64 parts are accepted.
    assert!(build(ok, vec![parts[0].clone(); 64]).is_ok());

    // Rejections after construction leave the system unchanged.
    let mut model = fragments();
    let before = model.clone();
    assert_eq!(
        model.set_normalization(Normalization::Reference),
        Err(Error::InvalidInput)
    );
    assert_eq!(model.set_compiled_quirks(true), Err(Error::InvalidInput));
    assert_eq!(
        model.step(DT, &[Vec3::X * f64::NAN; 4]),
        Err(Error::InvalidInput)
    );
    assert_eq!(
        model.step(DT, &[Vec3::X * 1e300; 4]),
        Err(Error::NumericalFailure)
    );
    assert_eq!(model, before);
    assert_eq!(model.mass(3), Some(2.));
    assert_eq!(model.mass(4), None);
}

/// Masses are per node: the mean density is the total mass over the total
/// volume, and the kinetic energy weighs each node by its own mass.
#[test]
fn masses_are_per_node() {
    let model = fragments();
    assert_eq!(model.density(), 6. / (4. / 512.));
    let kinetic: f64 = model
        .nodes()
        .iter()
        .zip([1., 1., 2., 2.])
        .map(|(n, m)| 0.5 * m * n.velocity.dot(n.velocity))
        .sum();
    let energy = model.energy().unwrap();
    assert!(
        (energy.translation - kinetic).abs() < 1e-12,
        "{energy:?} vs {kinetic}"
    );
    // A volume above 1 m³ is accepted, a zero volume rejected.
    let mut nodes = model.nodes().to_vec();
    let parts = model.parts().to_vec();
    nodes[0].volume = 4.;
    assert!(System::new_composite(
        nodes.clone(),
        vec![1.; 4],
        parts.clone(),
        3. / 16.,
        Vec3::ZERO
    )
    .is_ok());
    nodes[0].volume = 0.;
    assert_eq!(
        System::new_composite(nodes, vec![1.; 4], parts, 3. / 16., Vec3::ZERO),
        Err(Error::InvalidInput)
    );
}

/// A bond of the second part breaks and only that bond is marked: the
/// pending fractures index the bonds of every part.
#[test]
fn a_bond_of_the_second_part_breaks() {
    let node = |x: f64, v: f64| Node {
        position: Vec3::X * x,
        velocity: Vec3::X * v,
        volume: 1.,
        fixed: false,
        boundary: false,
    };
    let parts = vec![
        Part {
            matter: Matter::Brittle(material(1., 0., 1.)),
            nodes: vec![0, 1],
            horizon: None,
        },
        Part {
            matter: Matter::Brittle(material(1., 0., 0.01)),
            nodes: vec![1, 2],
            horizon: None,
        },
    ];
    let nodes = vec![node(0., 0.), node(1., 0.), node(2., 1.)];
    let mut model = System::new_composite(nodes, vec![1.; 3], parts, 1.5, Vec3::ZERO).unwrap();
    assert_eq!(model.step(0.1, &[]), Ok(0));
    assert_eq!(model.step(0.1, &[]), Ok(1));
    let broken: Vec<_> = model
        .bonds()
        .iter()
        .map(|b| (b.a, b.b, b.material, b.broken))
        .collect();
    assert_eq!(broken, [(0, 1, 0, false), (1, 2, 1, true)]);
}

/// By default two nodes joined by an intact bond never collide: scene 2
/// without the compiled contact has no hit at step 32, where the bond of
/// the second fragment is compressed to a gap of 2.5 mm, and the bond
/// alone pushes the nodes apart again. The setting is refused without
/// contact and after the first step.
#[test]
fn intact_bonds_exclude_contact_unless_compiled() {
    let mut model = fragments_at([-2., -1.]);
    let mut hits = Vec::new();
    for step in 1..=50 {
        model.step(DT, &[]).unwrap();
        if !model.impacts().is_empty() {
            hits.push(step);
        }
        if step == 32 {
            let gap = (model.nodes()[3].position - model.nodes()[2].position).norm()
                - 2. * CONTACT.radius;
            assert!(gap < 0.01, "{gap}");
        }
    }
    assert_eq!(hits, [5]);
    assert_eq!(model.set_contact_quirks(true), Err(Error::InvalidInput));
    let mut bare = System::new_composite(
        model.nodes().to_vec(),
        vec![1.; 4],
        model.parts().to_vec(),
        3. / 16.,
        Vec3::ZERO,
    )
    .unwrap();
    let before = bare.clone();
    assert_eq!(bare.set_contact_quirks(true), Err(Error::InvalidInput));
    assert_eq!(bare, before);
}

/// A part horizon that is not a finite positive length is rejected.
#[test]
fn part_horizons_must_be_finite_and_positive() {
    let base = horizons();
    for bad in [0., -0.5, f64::NAN, f64::INFINITY] {
        let mut parts = base.parts().to_vec();
        parts[1].horizon = Some(bad);
        let masses = (0..8).map(|i| base.mass(i).unwrap()).collect();
        let result = System::new_composite(base.nodes().to_vec(), masses, parts, 0.375, Vec3::ZERO);
        assert_eq!(result.err(), Some(Error::InvalidInput), "{bad}");
    }
}
