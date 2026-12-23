//! ChMatterPeriBBimplicit alone and with other matters in one
//! ChPeridynamics, with Euler implicit linearized and PSOR, from
//! src/tests/rust/peri-implicit.sh.
use chrono_rs::{
    math::{Frame, Vec3},
    peridynamics::{
        Error, Fill, Implicit, LinearElastic, Material, Matter, Node, Part, Shape, Springs, System,
    },
};

/// Absolute tolerance of positions (m) and velocities (m/s): both sides
/// solve the complementarity problem of each step to 1e-15 or below.
const TOL: f64 = 1e-12;
const DT: f64 = 0.002;
const GRAVITY: Vec3 = Vec3::new(0., -9.81, 0.);

fn material(young: f64, damping: f64, max_stretch: f64) -> Material {
    Material {
        young,
        density: 1000.,
        damping,
        max_stretch,
    }
}

fn implicit(young: f64, damping: f64, fracture: f64, break_stretch: f64) -> Matter {
    Matter::Implicit {
        material: material(young, damping, fracture),
        break_stretch,
    }
}

/// Scene 0: the FillBox of peri-bb-implicit.sh, undamped, with bonds that
/// fracture and never break; as one part of a composite with `composite`.
fn alone(composite: bool, rank: &[usize]) -> System {
    let mut fill = Fill::new(0.5);
    fill.collision_factor = 0.2;
    let cloud = fill
        .generate(Shape::Box {
            lengths: Vec3::new(1.5, 1., 1.),
            randomness: 0.,
            seed: 0,
        })
        .unwrap();
    let mut nodes = vec![cloud.nodes[0]; cloud.nodes.len()];
    for (j, node) in cloud.nodes.iter().enumerate() {
        let s = j as f64;
        nodes[rank[j]] = Node {
            velocity: if j == 0 {
                Vec3::ZERO
            } else {
                Vec3::new(
                    0.3 * (1.7 * s).sin(),
                    -0.2 * (1.3 * s).cos(),
                    0.05 * s - 0.25,
                )
            },
            fixed: j == 0,
            boundary: false,
            ..*node
        };
    }
    let mut model = if composite {
        let masses = nodes.iter().map(|n| 1000. * n.volume).collect();
        let part = Part {
            matter: implicit(3e3, 0., 0.002, 1e30),
            nodes: (0..nodes.len()).collect(),
            horizon: None,
        };
        System::new_composite(nodes, masses, vec![part], cloud.horizon, GRAVITY).unwrap()
    } else {
        let options = Implicit {
            break_stretch: 1e30,
            tolerance: 1e-14,
            max_iterations: 100_000,
        };
        System::new_implicit(
            nodes,
            material(3e3, 0., 0.002),
            cloud.horizon,
            GRAVITY,
            options,
        )
        .unwrap()
    };
    if composite {
        model.set_solver(1e-14, 100_000).unwrap();
    }
    model
}

/// The layered 3 x 1 x 1 m box with the compiled layer ends, stretched at
/// `stretch` x along x, with node `j` at index `rank[j]`.
fn layered(matters: &[Matter], thicknesses: &[f64], stretch: f64, rank: &[usize]) -> System {
    let fill = Fill {
        spacing: 0.5,
        frame: Frame::IDENTITY,
        horizon_factor: 2.1,
        collision_factor: 0.375,
    };
    let layered = fill
        .layered_box(Vec3::new(3., 1., 1.), 0., 0, thicknesses, true)
        .unwrap();
    let mut nodes = layered.cloud.nodes.clone();
    for (j, n) in layered.cloud.nodes.iter().enumerate() {
        nodes[rank[j]] = Node {
            boundary: false,
            velocity: Vec3::new(stretch * n.position.x, 0., 0.),
            ..*n
        };
    }
    let mut parts: Vec<Part> = matters
        .iter()
        .map(|&matter| Part {
            matter,
            nodes: Vec::new(),
            horizon: None,
        })
        .collect();
    for (j, &(layer, next)) in layered.layers.iter().enumerate() {
        parts[layer].nodes.push(rank[j]);
        if let Some(next) = next {
            parts[next].nodes.push(rank[j]);
        }
    }
    // FillBox keeps the full node mass on the shared, half-volume nodes.
    let masses = vec![800. * 0.125; nodes.len()];
    let mut model =
        System::new_composite(nodes, masses, parts, layered.cloud.horizon, GRAVITY).unwrap();
    model.set_solver(1e-14, 100_000).unwrap();
    model
}

fn scene(k: usize, rank: &[usize]) -> System {
    match k {
        0 => alone(false, rank),
        1 => layered(
            &[
                implicit(5e4, 0.002, 0.004, 1e30),
                Matter::Brittle(material(2e4, 0.002, 1e30)),
            ],
            &[1.25, 2.],
            0.4,
            rank,
        ),
        _ => {
            let mut model = layered(
                &[
                    Matter::Linear(LinearElastic {
                        young: 2e4,
                        density: 1.,
                        poisson: 0.25,
                    }),
                    implicit(3e4, 0.01, 0.003, 0.006),
                    Matter::Springs(Springs {
                        density: 1.,
                        stiffness: 2000.,
                        damping: 30.,
                        max_stretch: Some(0.5),
                    }),
                ],
                &[1., 1., 1.],
                1.2,
                rank,
            );
            // ChMatterPeriSpringsBreakable as compiled.
            model.set_compiled_quirks(true).unwrap();
            model
        }
    }
}

/// The active and fractured bonds of each of `parts` parts (the single law
/// is material 0).
fn counts(model: &System, parts: usize) -> Vec<f64> {
    (0..parts)
        .flat_map(|k| {
            let of = |fractured: bool| {
                model
                    .bonds()
                    .iter()
                    .filter(|b| b.material == k && !b.broken && b.fractured == fractured)
                    .count() as f64
            };
            [of(false), of(true)]
        })
        .collect()
}

fn rows() -> Vec<Vec<f64>> {
    include_str!("peri-implicit.csv")
        .lines()
        .map(|r| r.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

fn rank_of(row: &[f64]) -> Vec<usize> {
    let n = row[3 + 2 * row[2] as usize] as usize;
    row[row.len() - n..].iter().map(|&r| r as usize).collect()
}

#[test]
fn implicit_matters_match_cpp() {
    let rows = rows();
    let mut worst = 0f64;
    let mut at = 0;
    for k in 0..3 {
        let rank = rank_of(&rows[at]);
        let n = rank.len();
        let mut model = scene(k, &rank);
        let parts = model.parts().len().max(1);
        let mut step = 0;
        while rows.get(at).is_some_and(|r| r[0] == k as f64) {
            let row = &rows[at];
            at += 1;
            if step > 0 {
                model.step(DT, &[]).unwrap();
            }
            let mut head = vec![k as f64, step as f64, parts as f64];
            head.extend(counts(&model, parts));
            head.push(n as f64);
            assert_eq!(row[..head.len()], head, "scene {k} step {step}");
            let first = head.len();
            assert_eq!(row.len(), first + 6 * n + if step == 0 { n } else { 0 });
            for (j, &r) in rank.iter().enumerate() {
                let node = &model.nodes()[r];
                for (v, i) in [
                    (node.position, first + 6 * j),
                    (node.velocity, first + 3 + 6 * j),
                ] {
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
        assert_eq!(step, [41, 41, 5][k], "scene {k}");
    }
    assert_eq!(at, rows.len());
    eprintln!("largest error {worst:e}");
}

/// One implicit part is the implicit system of one law.
#[test]
fn one_implicit_part_is_the_implicit_system() {
    let rank: Vec<usize> = (0..12).collect();
    let mut single = alone(false, &rank);
    let mut composite = alone(true, &rank);
    for _ in 0..40 {
        assert_eq!(single.step(DT, &[]), composite.step(DT, &[]));
    }
    for (a, b) in single.nodes().iter().zip(composite.nodes()) {
        assert!((a.position - b.position).norm() <= 1e-14);
        assert!((a.velocity - b.velocity).norm() <= 1e-13);
    }
    assert_eq!(single.bonds(), composite.bonds());
    assert!(single.bonds().iter().any(|b| b.fractured));
}

#[test]
fn invalid_implicit_parts_and_solvers_are_rejected() {
    let nodes: Vec<Node> = (0..3)
        .map(|i| Node {
            position: Vec3::new(0.5 * i as f64, 0., 0.),
            velocity: Vec3::ZERO,
            volume: 0.125,
            fixed: false,
            boundary: false,
        })
        .collect();
    let build = |matter| {
        let part = Part {
            matter,
            nodes: vec![0, 1, 2],
            horizon: None,
        };
        System::new_composite(nodes.clone(), vec![1.; 3], vec![part], 0.6, Vec3::ZERO)
    };
    for bad in [
        implicit(0., 0., 0.1, 0.2),
        implicit(1., -1., 0.1, 0.2),
        implicit(1., 0., 0.1, 0.05),
        implicit(1., 0., 0.1, f64::INFINITY),
        implicit(1., 0., f64::NAN, 0.2),
    ] {
        assert_eq!(build(bad).err(), Some(Error::InvalidInput), "{bad:?}");
    }
    let mut model = build(implicit(1., 0., 0.1, 0.1)).unwrap();
    let before = model.clone();
    for (tolerance, iterations) in [(0., 10), (f64::NAN, 10), (1e-12, 0), (1e-12, 100_001)] {
        assert_eq!(
            model.set_solver(tolerance, iterations),
            Err(Error::InvalidInput)
        );
        assert_eq!(model, before);
    }
    assert_eq!(model.set_solver(1e-12, 100_000), Ok(()));
    // An explicit system has no solver to set.
    let mut explicit = build(Matter::Brittle(material(1., 0., 0.1))).unwrap();
    assert_eq!(explicit.set_solver(1e-12, 10), Err(Error::InvalidInput));
}
