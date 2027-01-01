//! Counts of ChPeridynamics, ChMatterPeri::RemoveNode and the horizon of a
//! pair, from src/tests/rust/peri-container.sh.
use chrono_rs::{
    math::{Quat, Vec3},
    peridynamics::{
        Contact, Error, HorizonRule, LinearElastic, Liquid, Material, Matter, Node, Obstacle, Part,
        Springs, System,
    },
    physics::{contact_material::ContactMaterialNsc, Nsc},
};

const CSV: &str = include_str!("peri-container.csv");
const DT: f64 = 1. / 256.;
/// Absolute tolerance of positions (m) and velocities (m/s).
const TOL: f64 = 1e-13;
/// Absolute tolerance of forces (N), which reach 150 N.
const FORCE: f64 = 1e-11;

fn rows() -> Vec<[f64; 11]> {
    CSV.lines()
        .map(|line| {
            let v: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
            v.try_into().unwrap()
        })
        .collect()
}

/// The rows of one scene, step and kind without these three columns.
fn select(rows: &[[f64; 11]], scene: usize, step: usize, kind: usize) -> Vec<&[f64]> {
    let key = [scene, step, kind].map(|x| x as f64);
    rows.iter()
        .filter(|r| r[..3] == key)
        .map(|r| &r[3..])
        .collect()
}

const BRITTLE: Material = Material {
    young: 2e3,
    density: 1.,
    damping: 0.002,
    max_stretch: 1e30,
};

fn matter(scene: usize) -> Matter {
    match scene {
        1 | 7 => Matter::Implicit {
            material: BRITTLE,
            break_stretch: 1e30,
        },
        2 => Matter::Liquid(Liquid {
            density: 1.,
            viscosity: 0.01,
            pressure_stiffness: 0.5,
            compiled_quirks: true,
        }),
        3 => Matter::Linear(LinearElastic {
            young: 2e3,
            density: 1.,
            poisson: 0.3,
        }),
        6 => Matter::Springs(Springs {
            density: 1.,
            stiffness: 100.,
            damping: 1.,
            max_stretch: None,
        }),
        8 => Matter::Brittle(Material {
            max_stretch: 0.002,
            ..BRITTLE
        }),
        _ => Matter::Brittle(BRITTLE),
    }
}

fn cloud(boundary: bool) -> Vec<Node> {
    (0..18)
        .map(|i| {
            let position = Vec3::new((i % 3) as f64, (i / 3 % 3) as f64, (i / 9) as f64);
            let fixed = i == 0 || i == 5;
            Node {
                position,
                velocity: if fixed {
                    Vec3::ZERO
                } else {
                    Vec3::new(3. * position.x, -position.y, 2. * position.z) * 0.1
                },
                volume: 1.,
                fixed,
                boundary: boundary && [2, 4, 15].contains(&i),
            }
        })
        .collect()
}

fn system(scene: usize) -> System {
    let skipped: &[usize] = if scene == 4 { &[4, 7] } else { &[] };
    let part = Part {
        matter: matter(scene),
        nodes: (0..18).filter(|i| !skipped.contains(i)).collect(),
        horizon: None,
    };
    let nodes = cloud(scene != 2);
    let g = Vec3::new(0., 0., -9.81);
    let mut model = System::new_composite(nodes, vec![1.; 18], vec![part], 1.5, g).unwrap();
    if matches!(scene, 1 | 7) {
        model.set_solver(1e-15, 20_000).unwrap();
    }
    model
}

#[test]
fn counts_and_motion_match_the_compiled_container() {
    let rows = rows();
    assert_eq!(rows.len(), 2175);
    let (mut worst, mut push) = (0f64, 0f64);
    for scene in 0..9 {
        let mut model = system(scene);
        // A liquid part keeps no bonds: its neighbors are the proximities
        // within the horizon.
        let pairs: Vec<(usize, usize)> = if scene == 2 {
            let at = |i: usize| model.nodes()[i].position;
            let near = |p: &(usize, usize)| (at(p.1) - at(p.0)).norm() <= 1.5;
            let pairs = model.proximities().unwrap();
            pairs.into_iter().filter(near).collect()
        } else {
            model.bonds().iter().map(|b| (b.a, b.b)).collect()
        };
        let bonds: Vec<Vec<f64>> = pairs.iter().map(|p| vec![p.0 as f64, p.1 as f64]).collect();
        let expected: Vec<Vec<f64>> = select(&rows, scene, 0, 2)
            .iter()
            .map(|r| r[..2].to_vec())
            .collect();
        assert_eq!(bonds, expected, "scene {scene}");
        for step in 0..=8 {
            if step == 5 && scene >= 5 {
                model.remove_node(0, 7, true).unwrap();
            }
            let mut broken = 0;
            // F_peridyn after a step is the force at its start, without the
            // bonds of an implicit matter, which are constraints.
            let forces = match scene {
                1 | 7 => vec![Vec3::ZERO; 18],
                _ if step == 0 => vec![Vec3::ZERO; 18],
                _ => model.response().forces.clone(),
            };
            if step > 0 {
                broken = model.step(DT, &[]).unwrap();
            }
            let counts = model.counts();
            let row = select(&rows, scene, step, 0)[0];
            assert_eq!(counts.nodes as f64, row[0]);
            assert_eq!(counts.coordinates as f64, row[1]);
            // GetNumConstraints is zero before the first Setup of a step.
            if step > 0 {
                assert_eq!(counts.constraints as f64, row[2], "scene {scene}");
            }
            // The C++ map drops a bond at the evaluation after the one that
            // breaks it (ChMatterPeriBB.cpp:97, 106).
            let map = (counts.bonds + broken) as f64;
            assert_eq!(map, if scene == 2 { 0. } else { row[4] });
            assert_eq!(model.parts()[0].nodes.len() as f64, row[5]);
            // The C++ broadphase counts pairs of slightly enlarged boxes. No
            // pair of these scenes lies between the two sizes.
            assert_eq!(
                counts.proximities.unwrap() as f64,
                row[3],
                "scene {scene} step {step}"
            );
            for (i, node) in model.nodes().iter().enumerate() {
                let row = select(&rows, scene, step, 1)[i];
                let (p, v) = (node.position, node.velocity);
                for (x, y) in [p.x, p.y, p.z, v.x, v.y, v.z].iter().zip(&row[1..7]) {
                    worst = worst.max((x - y).abs());
                    assert!(
                        (x - y).abs() <= TOL,
                        "scene {scene} step {step} node {i}: {x} for {y}"
                    );
                }
                push = push.max((forces[i].x - row[7]).abs());
                assert!(
                    (forces[i].x - row[7]).abs() <= FORCE,
                    "scene {scene} step {step} node {i}: force {} for {}",
                    forces[i].x,
                    row[7]
                );
            }
        }
    }
    println!("largest errors {worst:e} and {push:e} N");
}

#[test]
fn proximities_are_the_overlapping_boxes_of_the_last_search() {
    let mut model = system(0);
    let boxes = |half: &dyn Fn(usize) -> f64, active: &dyn Fn(usize) -> bool| {
        let nodes = cloud(true);
        let mut pairs = Vec::new();
        for a in 0..18 {
            for b in a + 1..18 {
                let d = nodes[b].position - nodes[a].position;
                let reach = half(a) + half(b);
                if active(a) && active(b) && [d.x, d.y, d.z].iter().all(|x| x.abs() <= reach) {
                    pairs.push((a, b));
                }
            }
        }
        pairs
    };
    // Before the first step every node searches with half its horizon: the
    // 73 pairs within 1.5 m and the 16 corners of the cubes.
    let all = boxes(&|_| 0.75, &|_| true);
    assert_eq!(all.len(), 89);
    assert_eq!(model.proximities().unwrap(), all);
    // The box of a node reaches half its horizon: 1.48 m apart with a
    // horizon of 1.5 m, not with 1.47 m.
    for (horizon, near) in [(1.5, 1), (1.47, 0)] {
        let mut nodes = cloud(false);
        nodes.truncate(2);
        nodes[1].position = Vec3::new(1.48, 1.48, 0.);
        let pair = System::new(nodes, BRITTLE, horizon, Vec3::ZERO).unwrap();
        assert_eq!(pair.proximities().unwrap().len(), near);
    }
    // Later only the boundary nodes 2, 4 and 15 have a collision model.
    model.step(DT, &[]).unwrap();
    let edge = |i| [2, 4, 15].contains(&i);
    assert_eq!(model.proximities().unwrap(), boxes(&|_| 0.75, &edge));
    // 2-4 and 4-15 are at most 1 m apart on each axis, 2-15 is 2 m apart.
    assert_eq!(model.proximities().unwrap(), [(2, 4), (4, 15)]);
}

#[test]
fn a_removed_node_loses_its_bonds_and_moves_freely() {
    let mut model = system(0);
    for _ in 0..4 {
        model.step(DT, &[]).unwrap();
    }
    let kept: Vec<_> = model
        .bonds()
        .iter()
        .filter(|b| b.a != 7 && b.b != 7)
        .copied()
        .collect();
    let damage = model.damage().intact;
    model.remove_node(0, 7, false).unwrap();
    assert_eq!(model.bonds(), kept);
    assert_eq!(model.damage().intact, damage - (73 - kept.len()));
    assert!(!model.parts()[0].nodes.contains(&7));
    assert_eq!(model.response().forces[7], Vec3::ZERO);
    let before = model.nodes()[7].velocity;
    model.step(DT, &[]).unwrap();
    assert_eq!(
        model.nodes()[7].velocity,
        before + Vec3::new(0., 0., -9.81) * DT
    );
    // The others follow a system that never bonded the node.
    let mut alone = system(0);
    alone.remove_node(0, 7, false).unwrap();
    let part = Part {
        matter: matter(0),
        nodes: (0..18).filter(|&i| i != 7).collect(),
        horizon: None,
    };
    let g = Vec3::new(0., 0., -9.81);
    let mut never = System::new_composite(cloud(true), vec![1.; 18], vec![part], 1.5, g).unwrap();
    for _ in 0..4 {
        alone.step(DT, &[]).unwrap();
        never.step(DT, &[]).unwrap();
        assert_eq!(alone.nodes(), never.nodes());
    }
}

/// A compiled removal counts the bonds that lost their tensile strength in
/// the last step in its neighbor volume. A removal of another node before it
/// renumbers the bonds and must not lose them: both orders give one system.
#[test]
fn a_removal_keeps_the_fresh_fractures_of_the_other_nodes() {
    let part = |nodes: Vec<usize>, max_stretch| Part {
        matter: Matter::Brittle(Material {
            max_stretch,
            ..BRITTLE
        }),
        nodes,
        horizon: None,
    };
    // Two parts without a common node: the removal in one does not change
    // the other, only the indices of its bonds.
    let parts = vec![part((0..9).collect(), 1e30), part((9..18).collect(), 0.002)];
    let g = Vec3::new(0., 0., -9.81);
    let mut model = System::new_composite(cloud(true), vec![1.; 18], parts, 1.5, g).unwrap();
    while model.damage().fractured == 0 {
        model.step(DT, &[]).unwrap();
    }
    let node = model.bonds().iter().find(|b| b.fractured).unwrap().a;
    let (mut first, mut last) = (model.clone(), model);
    first.remove_node(1, node, true).unwrap();
    first.remove_node(0, 4, false).unwrap();
    last.remove_node(0, 4, false).unwrap();
    last.remove_node(1, node, true).unwrap();
    for _ in 0..4 {
        first.step(DT, &[]).unwrap();
        last.step(DT, &[]).unwrap();
        assert_eq!(first.nodes(), last.nodes());
    }
}

/// Only a matter gives its nodes a collision model
/// (ChMatterPeri::ComputeCollisionStateChanges), with one contact surface
/// for the system or one per part.
#[test]
fn a_node_of_no_matter_never_collides() {
    let node = |x: f64| Node {
        position: Vec3::new(x, 0., 0.),
        velocity: Vec3::new(0., 0., -1.),
        volume: 1.,
        fixed: false,
        boundary: true,
    };
    let floor = Obstacle::Box {
        position: Vec3::new(0., 0., -0.55),
        lengths: Vec3::new(20., 20., 1.),
        rotation: Quat::IDENTITY,
    };
    let contact = Contact {
        radius: 0.1,
        material: Nsc::default(),
    };
    let build = |members: Vec<usize>, surfaces: bool| {
        // Nodes 0 and 1 overlap, 1 and 2 do not.
        let nodes = vec![node(0.), node(0.15), node(5.)];
        let part = Part {
            matter: Matter::Springs(Springs::default()),
            nodes: members,
            horizon: None,
        };
        let mut model =
            System::new_composite(nodes, vec![1.; 3], vec![part], 0.1, Vec3::ZERO).unwrap();
        model.set_contact(contact, &[]).unwrap();
        if surfaces {
            let surface = ContactMaterialNsc::default();
            model.set_surfaces(vec![surface], vec![0.1; 3]).unwrap();
        }
        model.set_obstacles(vec![floor]).unwrap();
        model
    };
    let hits = |model: &mut System| -> Vec<(usize, usize)> {
        model.step(DT, &[]).unwrap();
        model.impacts().iter().map(|i| (i.a, i.b)).collect()
    };
    for surfaces in [false, true] {
        assert_eq!(hits(&mut build(vec![0, 1, 2], surfaces)).len(), 4);
        // Without node 1 neither its pair nor its floor contact is left.
        let mut without = build(vec![0, 2], surfaces);
        let mut removed = build(vec![0, 1, 2], surfaces);
        removed.remove_node(0, 1, false).unwrap();
        for model in [&mut without, &mut removed] {
            assert_eq!(hits(model), [(0, 3), (2, 3)]);
            assert_eq!(model.nodes()[1].velocity, Vec3::new(0., 0., -1.));
        }
        // The compiled removal leaves the collision model of the node.
        let mut kept = build(vec![0, 1, 2], surfaces);
        hits(&mut kept);
        kept.remove_node(0, 1, true).unwrap();
        assert!(kept.attributes()[1].is_colliding);
        kept.step(DT, &[]).unwrap();
        assert!(kept.attributes()[1].is_colliding);
        assert!(kept.nodes()[1].velocity.z >= 0.);
    }

    // A break that exposes the node in the last step before its removal
    // comes too late for a model.
    let mut nodes = vec![node(0.), node(0.5)];
    for node in &mut nodes {
        node.boundary = false;
    }
    nodes[1].velocity = Vec3::X * 100.;
    let part = Part {
        matter: Matter::Springs(Springs::breakable()),
        nodes: vec![0, 1],
        horizon: None,
    };
    let mut model = System::new_composite(nodes, vec![1.; 2], vec![part], 1., Vec3::ZERO).unwrap();
    model.set_contact(contact, &[]).unwrap();
    model.set_obstacles(vec![floor]).unwrap();
    while model.step(DT, &[]).unwrap() == 0 {}
    assert!(model.nodes()[1].boundary && !model.attributes()[1].is_colliding);
    let mut held = model.clone();
    model.remove_node(0, 1, true).unwrap();
    assert_eq!(hits(&mut model), [(0, 2)]);
    assert!(!model.attributes()[1].is_colliding);
    assert_eq!(hits(&mut held), [(0, 2), (1, 2)]);
}

/// A shared node meets others with the surface of the first part that still
/// holds it.
#[test]
fn a_removal_passes_the_surface_of_the_next_part_on() {
    let node = |x: f64, speed: f64| Node {
        position: Vec3::X * x,
        velocity: Vec3::X * speed,
        volume: 1.,
        fixed: false,
        boundary: true,
    };
    let part = |nodes: Vec<usize>| Part {
        matter: Matter::Springs(Springs::default()),
        nodes,
        horizon: None,
    };
    let surface = |restitution: f32| {
        let mut surface = ContactMaterialNsc::default();
        surface.friction.restitution = restitution;
        surface
    };
    let mut model = System::new_composite(
        vec![node(0., 1.), node(0.19, -1.)],
        vec![1.; 2],
        vec![part(vec![0]), part(vec![0, 1])],
        0.05,
        Vec3::ZERO,
    )
    .unwrap();
    let contact = Contact {
        radius: 0.1,
        material: Nsc::default(),
    };
    model.set_contact(contact, &[]).unwrap();
    model
        .set_surfaces(vec![surface(0.), surface(1.)], vec![0.1; 2])
        .unwrap();
    let mut removed = model.clone();
    removed.remove_node(0, 0, false).unwrap();
    model.step(DT, &[]).unwrap();
    removed.step(DT, &[]).unwrap();
    // Both surfaces of the elastic pair must return the speed of 2 m/s.
    assert!(model.nodes()[1].velocity.x < 0.9);
    assert!((removed.nodes()[1].velocity.x - 1.).abs() < 1e-9);
}

/// The compiled removal of a boundary node leaves its collision model, which
/// the default one takes away before the next search.
#[test]
fn a_removed_boundary_node_keeps_its_box_only_as_compiled() {
    for (quirks, expected) in [(true, vec![(2, 4), (4, 15)]), (false, vec![])] {
        let mut model = system(0);
        model.step(DT, &[]).unwrap();
        model.remove_node(0, 4, quirks).unwrap();
        for _ in 0..2 {
            assert_eq!(model.proximities().unwrap(), expected);
            model.step(DT, &[]).unwrap();
        }
    }
}

/// The box of a node reaches its collision radius beyond half its horizon.
#[test]
fn a_large_collision_radius_widens_the_box() {
    let mut nodes = cloud(false);
    nodes.truncate(2);
    let part = Part {
        matter: matter(0),
        nodes: vec![0, 1],
        horizon: None,
    };
    for (radius, near) in [(0.51, 1), (0.49, 0)] {
        let model = System::new_composite_with_radii(
            nodes.clone(),
            vec![1.; 2],
            vec![part.clone()],
            vec![0.9; 2],
            vec![radius; 2],
            Vec3::ZERO,
            HorizonRule::Mean,
        )
        .unwrap();
        assert_eq!(model.proximities().unwrap().len(), near);
    }
}

/// The neighbor volume of 1e308 m3 that the compiled removal counts twice
/// exceeds the f64 range, and a load that no f64 velocity holds stops a
/// later step: both leave the system as it was.
#[test]
fn failures_beside_a_compiled_removal_change_nothing() {
    let mut nodes = cloud(false);
    nodes.truncate(2);
    nodes[1].volume = 1e308;
    let part = Part {
        matter: matter(0),
        nodes: vec![0, 1],
        horizon: None,
    };
    let mut model = System::new_composite(nodes, vec![1.; 2], vec![part], 1.5, Vec3::ZERO).unwrap();
    model.step(DT, &[]).unwrap();
    let before = model.clone();
    assert_eq!(model.remove_node(0, 0, true), Err(Error::NumericalFailure));
    assert_eq!(model, before);

    let mut model = system(0);
    model.step(DT, &[]).unwrap();
    model.remove_node(0, 7, true).unwrap();
    let before = model.clone();
    // The end positions are finite, the forces between them are not.
    let mut loads = [Vec3::ZERO; 18];
    loads[8] = Vec3::X * 1e200;
    assert_eq!(model.step(DT, &loads), Err(Error::NumericalFailure));
    assert_eq!(model, before);
}

#[test]
fn rejected_removals_leave_the_system_unchanged() {
    let mut model = system(3);
    let before = model.clone();
    for (part, node, quirks) in [(1, 7, false), (0, 18, false), (0, 7, true)] {
        assert_eq!(
            model.remove_node(part, node, quirks),
            Err(Error::InvalidInput)
        );
        assert_eq!(model, before);
    }
    model.remove_node(0, 7, false).unwrap();
    let before = model.clone();
    assert_eq!(model.remove_node(0, 7, false), Err(Error::InvalidInput));
    assert_eq!(model, before);
    // A liquid part has no compiled reference either.
    let mut liquid = system(2);
    assert_eq!(liquid.remove_node(0, 7, true), Err(Error::InvalidInput));
    // Before the first step the C++ adds to an uninitialized volume.
    let mut early = system(0);
    let before = early.clone();
    assert_eq!(early.remove_node(0, 7, true), Err(Error::InvalidInput));
    assert_eq!(early, before);
    // A system of one law has no parts.
    let g = Vec3::ZERO;
    let mut single = System::new(cloud(true), BRITTLE, 1.5, g).unwrap();
    assert_eq!(single.remove_node(0, 7, false), Err(Error::InvalidInput));
}

/// Without the heavy node 1 the family volume of the close pair 0, 2 drops
/// from 1e6 to 2 m3 and its stiffness 12 E / (W L^2) overflows: the bonds
/// that the removal took from the list are back in their places.
#[test]
fn a_removal_with_forces_that_are_not_finite_is_undone() {
    let node = |x: f64, y: f64, volume: f64| Node {
        position: Vec3::new(x, y, 0.),
        velocity: Vec3::ZERO,
        volume,
        fixed: false,
        boundary: false,
    };
    let nodes = vec![
        node(0., 0., 1.),
        node(1., 0., 1e6),
        node(0., 0.01, 1.),
        node(1., 1., 1.),
        node(9., 0., 1.),
        node(9., 1., 1.),
    ];
    let part = Part {
        matter: Matter::Brittle(Material {
            young: 1e304,
            density: 1.,
            damping: 0.,
            max_stretch: 1.,
        }),
        nodes: (0..6).collect(),
        horizon: None,
    };
    let g = Vec3::ZERO;
    let mut model = System::new_composite(nodes, vec![1.; 6], vec![part], 1.1, g).unwrap();
    let pairs: Vec<_> = model.bonds().iter().map(|b| (b.a, b.b)).collect();
    assert_eq!(pairs, [(0, 1), (0, 2), (1, 2), (1, 3), (4, 5)]);
    let before = model.clone();
    assert_eq!(model.remove_node(0, 1, false), Err(Error::NumericalFailure));
    assert_eq!(model, before);
    model.remove_node(0, 4, false).unwrap();
    assert_eq!(model.bonds(), &before.bonds()[..4]);
}

/// The bonds of six nodes of mixed horizons, listed in the order `rank`, as
/// sorted pairs of the first order.
fn mixed(rule: HorizonRule, rank: &[usize]) -> (Vec<(usize, usize)>, Vec<Node>) {
    let points = [
        ([0., 0., 0.], 0.6),
        ([0.7, 0.4, 0.], 1.2),
        ([0.2, 0.8, 0.1], 1.0),
        ([-0.5, 0.3, 0.6], 0.7),
        ([0.9, -0.4, 0.3], 1.5),
        ([0.1, 0.1, 0.9], 0.9),
    ];
    let mut nodes = vec![cloud(false)[0]; 6];
    let mut horizons = vec![0.; 6];
    for (i, &r) in rank.iter().enumerate() {
        let ([x, y, z], h) = points[i];
        nodes[r] = Node {
            position: Vec3::new(x, y, z),
            velocity: Vec3::new(0.1 * y, -0.2 * z, 0.3 * x),
            volume: 0.1,
            fixed: false,
            boundary: false,
        };
        horizons[r] = h;
    }
    let part = Part {
        matter: matter(3),
        nodes: (0..6).collect(),
        horizon: None,
    };
    let mut model = System::new_composite_with_horizons(
        nodes,
        vec![1.; 6],
        vec![part],
        horizons,
        Vec3::ZERO,
        rule,
    )
    .unwrap();
    let first = |r: usize| rank.iter().position(|&x| x == r).unwrap();
    let mut bonds: Vec<_> = model
        .bonds()
        .iter()
        .map(|b| (first(b.a).min(first(b.b)), first(b.a).max(first(b.b))))
        .collect();
    bonds.sort_unstable();
    for _ in 0..5 {
        model.step(DT, &[]).unwrap();
    }
    (bonds, rank.iter().map(|&r| model.nodes()[r]).collect())
}

/// ChMatterPeri::AddProximity compared with the horizon of the node of lower
/// address before it used the mean. The mean rule gives the same bonds and motion in every order.
#[test]
fn the_mean_horizon_does_not_depend_on_the_node_order() {
    let orders = [[0, 1, 2, 3, 4, 5], [5, 4, 3, 2, 1, 0], [2, 0, 5, 1, 3, 4]];
    let (bonds, nodes) = mixed(HorizonRule::default(), &orders[0]);
    // Every pair whose distance is at most the mean of its horizons: the
    // distances are 0.806, 1.030, 0.648, 0.877, 0.700 and 1.118 m.
    assert_eq!(bonds, [(0, 1), (0, 4), (1, 2), (1, 4), (3, 5), (4, 5)]);
    let mut compiled = Vec::new();
    for order in &orders {
        let (other, moved) = mixed(HorizonRule::Mean, order);
        assert_eq!(other, bonds, "{order:?}");
        for (a, b) in nodes.iter().zip(&moved) {
            assert!((a.position - b.position).norm() <= 1e-14);
            assert!((a.velocity - b.velocity).norm() <= 1e-12);
        }
        compiled.push(mixed(HorizonRule::Compiled, order).0);
    }
    assert_ne!(compiled[0], compiled[1]);
}
