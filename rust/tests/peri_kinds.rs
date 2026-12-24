//! Matters of different kinds in one ChPeridynamics (ChMatterPeriBB,
//! ChMatterPeriLinearElastic, ChMatterPeriSprings,
//! ChMatterPeriSpringsBreakable and ChMatterPeriLiquid), from
//! src/tests/rust/peri-kinds.sh.
use chrono_rs::{
    math::{Frame, Quat, Vec3},
    peridynamics::{
        Error, Fill, LinearElastic, Liquid, Material, Matter, Node, Part, Shape, Springs, System,
    },
};

/// Absolute tolerance of positions (m) and velocities (m/s).
const TOL: f64 = 1e-11;
const DT: f64 = 1. / 128.;
const GRAVITY: Vec3 = Vec3::new(0., -9.81, 0.);

/// [System::new_composite] with node `j` at index `rank[j]`, the rank of
/// its address in the C++ run, so that each bond runs from the same node.
fn composite(
    nodes: Vec<Node>,
    masses: Vec<f64>,
    mut parts: Vec<Part>,
    horizon: f64,
    gravity: Vec3,
    rank: &[usize],
) -> System {
    let mut ranked = nodes.clone();
    let mut ranked_masses = masses.clone();
    for (j, &r) in rank.iter().enumerate() {
        ranked[r] = nodes[j];
        ranked_masses[r] = masses[j];
    }
    for part in &mut parts {
        for i in &mut part.nodes {
            *i = rank[*i];
        }
    }
    System::new_composite(ranked, ranked_masses, parts, horizon, gravity).unwrap()
}

fn brittle(young: f64, damping: f64, max_stretch: f64) -> Matter {
    Matter::Brittle(Material {
        young,
        // Unused by a composite system: the node masses are given.
        density: 1.,
        damping,
        max_stretch,
    })
}

fn linear(young: f64, poisson: f64) -> Matter {
    Matter::Linear(LinearElastic {
        young,
        density: 1.,
        poisson,
    })
}

fn springs(stiffness: f64, damping: f64, max_stretch: Option<f64>) -> Matter {
    Matter::Springs(Springs {
        density: 1.,
        stiffness,
        damping,
        max_stretch,
    })
}

fn liquid() -> Matter {
    Matter::Liquid(Liquid {
        density: 1000.,
        viscosity: 0.01,
        pressure_stiffness: 0.5,
        compiled_quirks: true,
    })
}

/// The layered 3 x 1 x 1 m box of ChPeridynamics::FillBox with the compiled
/// layer ends, one part per matter, stretched at 0.4 x along x.
fn layered(matters: &[Matter], thicknesses: &[f64], gravity: Vec3, rank: &[usize]) -> System {
    let fill = Fill {
        spacing: 0.5,
        frame: Frame::IDENTITY,
        horizon_factor: 2.1,
        collision_factor: 0.375,
    };
    let layered = fill
        .layered_box(Vec3::new(3., 1., 1.), 0., 0, thicknesses, true)
        .unwrap();
    let mut nodes = layered.cloud.nodes;
    for n in &mut nodes {
        n.boundary = false;
        n.velocity = Vec3::new(0.4 * n.position.x, 0., 0.);
    }
    let mut parts: Vec<Part> = matters
        .iter()
        .map(|&matter| Part {
            matter,
            nodes: Vec::new(),
            horizon: None,
        })
        .collect();
    for (i, &(layer, next)) in layered.layers.iter().enumerate() {
        parts[layer].nodes.push(i);
        if let Some(next) = next {
            parts[next].nodes.push(i);
        }
    }
    // FillBox keeps the full node mass on the shared, half-volume nodes.
    let masses = vec![800. * 0.125; nodes.len()];
    composite(nodes, masses, parts, layered.cloud.horizon, gravity, rank)
}

/// Scene 2: plain springs on nodes 0 and 1 and breakable springs on nodes 1
/// and 2, with the node volumes 0.25 m³ and masses 1 kg of Fill.
fn chain(compiled: bool, rank: &[usize]) -> System {
    let nodes = (0..3)
        .map(|i| Node {
            position: Vec3::new(0.5 * i as f64, 0., 0.),
            velocity: Vec3::new([-0.2, 0., 0.5][i], 0., 0.),
            volume: 0.25,
            fixed: false,
            boundary: false,
        })
        .collect();
    let parts = vec![
        Part {
            matter: springs(200., 3., None),
            nodes: vec![0, 1],
            horizon: None,
        },
        Part {
            matter: springs(300., 2., Some(0.01)),
            nodes: vec![1, 2],
            horizon: None,
        },
    ];
    let mut model = composite(nodes, vec![1.; 3], parts, 0.6, Vec3::ZERO, rank);
    model.set_compiled_quirks(compiled).unwrap();
    model
}

/// Scene 3: a liquid box and, 3 m away, a bond-based box.
fn pool(rank: &[usize]) -> System {
    let cloud = |spacing: f64, factor: f64, at: Vec3, lengths: Vec3| {
        Fill {
            spacing,
            frame: Frame::new(at, Quat::IDENTITY),
            horizon_factor: factor,
            collision_factor: 0.3,
        }
        .generate(Shape::Box {
            lengths,
            randomness: 0.,
            seed: 0,
        })
        .unwrap()
    };
    let water = cloud(0.25, 2.5, Vec3::ZERO, Vec3::new(1., 0.75, 0.75));
    let block = cloud(0.25, 1.6, Vec3::new(3., 0., 0.), Vec3::new(1., 0.5, 0.5));
    let mut nodes = Vec::new();
    let mut masses = Vec::new();
    for (cloud, density) in [(&water, 1000.), (&block, 700.)] {
        for n in &cloud.nodes {
            masses.push(density * n.volume);
            nodes.push(Node {
                velocity: Vec3::new(0.2, -0.3, 0.),
                boundary: false,
                ..*n
            });
        }
    }
    let split = water.nodes.len();
    let parts = vec![
        Part {
            matter: liquid(),
            nodes: (0..split).collect(),
            horizon: Some(water.horizon),
        },
        Part {
            matter: brittle(3e3, 0.001, 1e30),
            nodes: (split..nodes.len()).collect(),
            horizon: Some(block.horizon),
        },
    ];
    composite(nodes, masses, parts, block.horizon, GRAVITY, rank)
}

fn scene(k: usize, rank: &[usize]) -> System {
    match k {
        0 => layered(
            &[linear(2e4, 0.25), brittle(5e4, 0.002, 0.05)],
            &[1.25, 2.],
            GRAVITY,
            rank,
        ),
        1 => {
            let matters = [springs(2000., 30., None), springs(3000., 20., Some(0.5))];
            let mut model = layered(&matters, &[1.25, 2.], Vec3::ZERO, rank);
            model.set_compiled_quirks(true).unwrap();
            model
        }
        2 => chain(true, rank),
        3 => pool(rank),
        _ => layered(
            &[
                brittle(5e4, 0.002, 0.05),
                linear(2e4, 0.25),
                springs(2000., 30., None),
            ],
            &[1., 1., 1.],
            GRAVITY,
            rank,
        ),
    }
}

fn intact(model: &System, material: usize) -> usize {
    model
        .bonds()
        .iter()
        .filter(|b| b.material == material && !b.broken)
        .count()
}

#[test]
fn matters_of_different_kinds_match_cpp() {
    let rows: Vec<Vec<f64>> = include_str!("peri-kinds.csv")
        .lines()
        .map(|r| r.split(',').map(|v| v.parse().unwrap()).collect())
        .collect();
    let mut worst = 0f64;
    let mut at_row = 0;
    for k in 0..5 {
        let first = &rows[at_row];
        let parts = first[2] as usize;
        let n = first[3 + parts] as usize;
        let rank: Vec<usize> = first[first.len() - n..]
            .iter()
            .map(|&r| r as usize)
            .collect();
        let mut model = scene(k, &rank);
        assert_eq!(model.parts().len(), parts);
        let mut step = 0;
        while rows.get(at_row).is_some_and(|r| r[0] == k as f64) {
            let row = &rows[at_row];
            at_row += 1;
            if step > 0 {
                model.step(DT, &[]).unwrap();
            }
            let mut head = vec![k as f64, step as f64, parts as f64];
            for (m, part) in model.parts().iter().enumerate() {
                let liquid = matches!(part.matter, Matter::Liquid(_));
                head.push(if liquid { 0. } else { intact(&model, m) as f64 });
            }
            head.push(model.nodes().len() as f64);
            assert_eq!(row[..head.len()], head, "scene {k} step {step}");
            let at = head.len();
            assert_eq!(row.len(), at + 6 * n + if step == 0 { n } else { 0 });
            for (j, &r) in rank.iter().enumerate() {
                let node = &model.nodes()[r];
                for (v, i) in [(node.position, at + 6 * j), (node.velocity, at + 3 + 6 * j)] {
                    let e = Vec3::new(row[i], row[i + 1], row[i + 2]);
                    let error = (v - e).norm();
                    assert!(
                        error <= TOL,
                        "scene {k} step {step} node {j}: {v:?} vs {e:?}"
                    );
                    worst = worst.max(error);
                }
            }
            step += 1;
        }
        assert_eq!(step, [51, 51, 4, 41, 51][k], "scene {k}");
    }
    assert_eq!(at_row, rows.len());
    eprintln!("largest error {worst:e}");
}

/// ChMatterPeriSpringsBreakable as compiled zeroes the whole force of both
/// nodes when its spring breaks, including the pull of the plain spring on
/// node 1 (ChMatterPeriSprings.cpp:58-60); by default the breaking spring
/// is dropped and the plain spring still acts.
#[test]
fn a_breaking_spring_keeps_the_other_matter_forces_by_default() {
    for compiled in [true, false] {
        let mut model = chain(compiled, &[0, 1, 2]);
        model.step(DT, &[]).unwrap();
        model.step(DT, &[]).unwrap();
        assert_eq!(intact(&model, 1), 1);
        let [a, b, _] = [0, 1, 2].map(|i| model.nodes()[i]);
        let extension = b.position.x - a.position.x - 0.5;
        let pull = -(200. * extension + 3. * (b.velocity.x - a.velocity.x));
        assert_eq!(model.step(DT, &[]), Ok(1));
        let change = model.nodes()[1].velocity.x - b.velocity.x;
        if compiled {
            assert_eq!(change, 0.);
        } else {
            assert!(
                (change - pull * DT).abs() <= 1e-15,
                "{change} {}",
                pull * DT
            );
            assert!(pull.abs() > 1e-3);
        }
    }
}

#[test]
fn invalid_matters_are_rejected() {
    let nodes = |count: usize| -> Vec<Node> {
        (0..count)
            .map(|i| Node {
                position: Vec3::new(0.25 * i as f64, 0., 0.),
                velocity: Vec3::ZERO,
                volume: 1. / 64.,
                fixed: false,
                boundary: false,
            })
            .collect()
    };
    let part = |matter, nodes: Vec<usize>| Part {
        matter,
        nodes,
        horizon: None,
    };
    let build =
        |parts: Vec<Part>| System::new_composite(nodes(4), vec![1.; 4], parts, 0.3, Vec3::ZERO);
    // A liquid shares no node with another matter: ChMatterPeriLiquid
    // overwrites the node volume that the other matter reads.
    assert_eq!(
        build(vec![
            part(liquid(), vec![0, 1]),
            part(springs(1., 0., None), vec![1, 2, 3])
        ])
        .err(),
        Some(Error::InvalidInput)
    );
    for bad in [
        linear(2e4, 0.5),
        linear(-1., 0.25),
        springs(-1., 0., None),
        springs(1., f64::NAN, None),
        springs(1., 0., Some(-0.1)),
        Matter::Liquid(Liquid {
            density: 0.,
            viscosity: 0.,
            pressure_stiffness: 1.,
            compiled_quirks: false,
        }),
    ] {
        assert_eq!(
            build(vec![part(bad, vec![0, 1, 2, 3])]).err(),
            Some(Error::InvalidInput),
            "{bad:?}"
        );
    }
    // The valid mixed composite is accepted; compiled quirks need a
    // breakable spring matter and leave the state unchanged otherwise.
    let mut model = build(vec![
        part(liquid(), vec![0, 1]),
        part(springs(1., 0., None), vec![2, 3]),
    ])
    .unwrap();
    let before = model.clone();
    assert_eq!(model.set_compiled_quirks(true), Err(Error::InvalidInput));
    assert_eq!(model, before);
    let mut breakable = build(vec![part(springs(1., 0., Some(0.1)), vec![0, 1, 2, 3])]).unwrap();
    assert_eq!(breakable.set_compiled_quirks(true), Ok(()));
}
