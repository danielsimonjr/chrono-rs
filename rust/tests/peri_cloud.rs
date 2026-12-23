//! The node masses of ChPeridynamics::Fill and of the layered FillBox, two
//! materials in one ChPeridynamics, and ChPeridynamics::ForceToRest, from
//! src/tests/rust/peri-cloud.sh.
use chrono_rs::{
    math::{Frame, Quat, Vec3},
    peridynamics::{
        Cloud, Error, Fill, LinearElastic, Material, Matter, Node, Part, Shape, Springs, System,
    },
};

/// Absolute tolerance of positions (m) and velocities (m/s).
const TOL: f64 = 1e-12;
const DT: f64 = 1. / 128.;
const GRAVITY: Vec3 = Vec3::new(0., -9.81, 0.);

fn brittle(young: f64, damping: f64) -> Matter {
    Matter::Brittle(Material {
        young,
        density: 1.,
        damping,
        max_stretch: 1e30,
    })
}

/// A composite with node `j` at index `rank[j]`, the rank of its address in
/// the C++ run.
fn ranked(
    nodes: Vec<Node>,
    masses: Vec<f64>,
    mut parts: Vec<Part>,
    horizon: f64,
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
    System::new_composite(ranked, ranked_masses, parts, horizon, GRAVITY).unwrap()
}

/// Scene 0: two Fill calls, into a bond-based and a spring matter, in a
/// turned frame. Returns the system and the masses and volumes of Fill.
fn filled(rank: &[usize]) -> (System, Vec<f64>, Vec<f64>) {
    let fill = Fill {
        spacing: 0.5,
        frame: Frame::new(
            Vec3::new(1., 2., 3.),
            Quat::from_axis_angle(Vec3::Z, std::f64::consts::PI / 6.),
        ),
        horizon_factor: 1.6,
        collision_factor: 0.3,
    };
    let v = Vec3::new;
    let first = [
        v(0., 0., 0.),
        v(0.5, 0., 0.),
        v(0., 0.5, 0.),
        v(0.5, 0.5, 0.1),
        v(0.25, 0.2, 0.5),
        v(0.7, 0.3, 0.4),
    ];
    let second = [v(1.5, 0., 0.), v(2., 0.1, 0.), v(1.8, 0.5, 0.2)];
    let generate =
        |points: &[Vec3], volume| fill.generate(Shape::Points { points, volume }).unwrap();
    let a = generate(&first, 0.45);
    let b = generate(&second, 0.2);
    let mut masses = a.masses(3.).unwrap();
    masses.extend(b.masses(1.).unwrap());
    let mut nodes: Vec<Node> = a.nodes.iter().chain(&b.nodes).copied().collect();
    for (i, n) in nodes.iter_mut().enumerate() {
        let s = i as f64;
        n.velocity = v(
            0.3 * (1.7 * s).sin(),
            -0.2 * (1.3 * s).cos(),
            0.05 * s - 0.25,
        );
        n.boundary = false;
    }
    let volumes = nodes.iter().map(|n| n.volume).collect();
    let parts = vec![
        Part {
            matter: brittle(1e3, 0.01),
            nodes: (0..6).collect(),
            horizon: None,
        },
        Part {
            matter: Matter::Springs(Springs {
                density: 1.,
                stiffness: 400.,
                damping: 2.,
                max_stretch: None,
            }),
            nodes: (6..9).collect(),
            horizon: None,
        },
    ];
    let model = ranked(nodes, masses.clone(), parts, a.horizon, rank);
    (model, masses, volumes)
}

/// Scene 1: the layered FillBox with the node mass of its density.
fn layered(rank: &[usize]) -> (System, Vec<f64>, Vec<f64>) {
    let fill = Fill {
        spacing: 0.5,
        frame: Frame::IDENTITY,
        horizon_factor: 2.1,
        collision_factor: 0.375,
    };
    let lengths = Vec3::new(3., 1., 1.);
    let layered = fill.layered_box(lengths, 0., 0, &[1.25, 2.], true).unwrap();
    let masses = layered
        .cloud
        .masses(lengths.x * lengths.y * lengths.z * 640.)
        .unwrap();
    let mut nodes = layered.cloud.nodes.clone();
    for n in &mut nodes {
        n.boundary = false;
        n.velocity = Vec3::new(0.4 * n.position.x, 0., 0.);
    }
    let volumes = nodes.iter().map(|n| n.volume).collect();
    let mut parts = vec![
        Part {
            matter: brittle(2e4, 0.002),
            nodes: Vec::new(),
            horizon: None,
        },
        Part {
            matter: Matter::Linear(LinearElastic {
                young: 5e4,
                density: 1.,
                poisson: 0.25,
            }),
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
    let model = ranked(nodes, masses.clone(), parts, layered.cloud.horizon, rank);
    (model, masses, volumes)
}

#[test]
fn fill_masses_two_materials_and_rest_match_cpp() {
    let rows: Vec<Vec<f64>> = include_str!("peri-cloud.csv")
        .lines()
        .map(|r| r.split(',').map(|v| v.parse().unwrap()).collect())
        .collect();
    let mut worst = 0f64;
    let mut at = 0;
    for (k, rest, steps) in [(0, 16, 30), (1, 21, 40)] {
        let first = &rows[at];
        let n = first[2] as usize;
        // Step 0 ends with mass, volume and address rank per node.
        let extra = &first[3 + 6 * n..];
        assert_eq!(extra.len(), 3 * n);
        let rank: Vec<usize> = extra.chunks(3).map(|c| c[2] as usize).collect();
        let (mut model, masses, volumes) = if k == 0 {
            filled(&rank)
        } else {
            layered(&rank)
        };
        for (j, c) in extra.chunks(3).enumerate() {
            assert_eq!([masses[j], volumes[j]], c[..2], "scene {k} node {j}");
            assert_eq!(model.mass(rank[j]), Some(c[0]));
        }
        for step in 0..=steps {
            let row = &rows[at];
            at += 1;
            if step == rest {
                model.force_to_rest().unwrap();
                assert!(model.nodes().iter().all(|n| n.velocity == Vec3::ZERO));
            }
            if step > 0 {
                model.step(DT, &[]).unwrap();
            }
            assert_eq!(row[..3], [k as f64, step as f64, n as f64]);
            for (j, &r) in rank.iter().enumerate() {
                let node = &model.nodes()[r];
                for (v, i) in [(node.position, 3 + 6 * j), (node.velocity, 6 + 6 * j)] {
                    let e = Vec3::new(row[i], row[i + 1], row[i + 2]);
                    let error = (v - e).norm();
                    assert!(
                        error <= TOL,
                        "scene {k} step {step} node {j}: {v:?} vs {e:?}"
                    );
                    worst = worst.max(error);
                }
            }
        }
    }
    assert_eq!(at, rows.len());
    eprintln!("largest error {worst:e}");
}

/// The damping force of the bonds stops with the nodes: after
/// force_to_rest the cached forces are those of the resting cloud.
#[test]
fn force_to_rest_recomputes_the_damping_force() {
    let rank: Vec<usize> = (0..9).collect();
    let (mut model, _, _) = filled(&rank);
    let moving = model.response().forces.clone();
    model.force_to_rest().unwrap();
    let resting = model.response().forces.clone();
    assert_ne!(moving, resting);
    // At the reference positions and at rest no bond pulls.
    assert!(resting.iter().all(|f| f.norm() <= 1e-12), "{resting:?}");
    let positions: Vec<Vec3> = model.nodes().iter().map(|n| n.position).collect();
    model.step(DT, &[]).unwrap();
    for (n, p) in model.nodes().iter().zip(positions) {
        assert!((n.velocity - GRAVITY * DT).norm() <= 1e-15);
        assert!((n.position - p - GRAVITY * DT * DT).norm() <= 1e-15);
    }
}

#[test]
fn masses_reject_invalid_totals() {
    let cloud: Cloud = Fill::new(0.5)
        .generate(Shape::Points {
            points: &[Vec3::ZERO, Vec3::X],
            volume: 1.,
        })
        .unwrap();
    assert_eq!(cloud.masses(3.), Ok(vec![1.5, 1.5]));
    for bad in [0., -1., f64::NAN, f64::INFINITY] {
        assert_eq!(cloud.masses(bad), Err(Error::InvalidInput), "{bad}");
    }
    // The smallest positive total split over two nodes underflows to zero.
    assert_eq!(cloud.masses(f64::from_bits(1)), Err(Error::InvalidInput));
}
