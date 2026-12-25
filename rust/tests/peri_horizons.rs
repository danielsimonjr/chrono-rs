//! Nodes of two horizons in one ChMatterPeriLinearElastic, from
//! src/tests/rust/peri-horizons.sh: the bond set follows the horizon of the
//! lower-address node and the per-axis broadphase boxes.
use chrono_rs::{
    math::Vec3,
    peridynamics::{Error, HorizonRule, LinearElastic, Matter, Node, Part, System},
};

/// Absolute tolerance of positions (m) and velocities (m/s).
const TOL: f64 = 1e-12;
const DT: f64 = 1. / 128.;

fn rows() -> Vec<Vec<f64>> {
    include_str!("peri-horizons.csv")
        .lines()
        .map(|r| r.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

fn matter() -> Matter {
    Matter::Linear(LinearElastic {
        young: 2e3,
        density: 1.,
        poisson: 0.25,
    })
}

/// The nodes in creation order of a run (`small_first` for run 0) with
/// their horizons.
fn created(small_first: bool) -> (Vec<Node>, Vec<f64>) {
    let v = Vec3::new;
    let small = [v(0., 0., 0.), v(0., 0.5, 0.), v(0., 1., 0.)];
    let large = [
        v(0.95, 0., 0.),
        v(0.7, 0.7, 0.),
        v(0.55, 1., 0.3),
        v(-0.5, -0.89, 0.),
        v(-0.62, 0.5, 0.62),
    ];
    let mut points: Vec<(Vec3, f64)> = Vec::new();
    let groups = [(&small[..], 0.6), (&large[..], 1.2)];
    let order = if small_first { [0, 1] } else { [1, 0] };
    for k in order {
        let (list, h) = groups[k];
        points.extend(list.iter().map(|&p| (p, h)));
    }
    let nodes = points
        .iter()
        .enumerate()
        .map(|(i, &(position, _))| {
            let s = i as f64;
            Node {
                position,
                velocity: v(0.2 * (1.3 * s).sin(), 0.1 * (0.7 * s).cos(), -0.05 * s),
                volume: 0.1,
                fixed: false,
                boundary: false,
            }
        })
        .collect();
    (nodes, points.iter().map(|p| p.1).collect())
}

/// The system of one run with node `j` at index `rank[j]`.
fn system(small_first: bool, rank: &[usize]) -> System {
    let (nodes, horizons) = created(small_first);
    let mut ranked_nodes = nodes.clone();
    let mut ranked_horizons = horizons.clone();
    for (j, &r) in rank.iter().enumerate() {
        ranked_nodes[r] = nodes[j];
        ranked_horizons[r] = horizons[j];
    }
    let part = Part {
        matter: matter(),
        nodes: (0..nodes.len()).collect(),
        horizon: None,
    };
    let n = nodes.len();
    System::new_composite_with_horizons(
        ranked_nodes,
        vec![1.; n],
        vec![part],
        ranked_horizons,
        Vec3::new(0., -9.81, 0.),
        HorizonRule::Compiled,
    )
    .unwrap()
}

#[test]
fn bonds_and_motion_follow_the_lower_address_horizon() {
    let rows = rows();
    assert_eq!(rows.len(), 42);
    let mut worst = 0f64;
    let mut mixed = [false; 3];
    for run in 0..2 {
        let first = &rows[21 * run];
        let n = first[2] as usize;
        let tail = &first[3 + 6 * n..];
        let horizons: Vec<f64> = (0..n).map(|j| tail[2 * j]).collect();
        let rank: Vec<usize> = (0..n).map(|j| tail[2 * j + 1] as usize).collect();
        let count = tail[2 * n] as usize;
        let expected: Vec<(usize, usize)> = tail[2 * n + 1..]
            .chunks(2)
            .map(|p| (p[0] as usize, p[1] as usize))
            .collect();
        assert_eq!(expected.len(), count);
        let mut model = system(run == 0, &rank);
        assert_eq!(created(run == 0).1, horizons);
        // The index stands for the address: fed in creation order, the
        // port bonds the pairs of the run whose addresses follow that order,
        // so run 1 (addresses not in creation order) gets another bond set.
        let identity: Vec<usize> = (0..n).collect();
        let unranked = system(run == 0, &identity);
        let mut plain: Vec<(usize, usize)> = unranked.bonds().iter().map(|b| (b.a, b.b)).collect();
        plain.sort_unstable();
        assert_eq!(plain == expected, rank == identity, "run {run}");
        // Bonds back in creation order.
        let mut creation = vec![0; n];
        for (j, &r) in rank.iter().enumerate() {
            creation[r] = j;
        }
        let mut bonds: Vec<(usize, usize)> = model
            .bonds()
            .iter()
            .map(|b| {
                let (a, c) = (creation[b.a], creation[b.b]);
                (a.min(c), a.max(c))
            })
            .collect();
        bonds.sort_unstable();
        assert_eq!(bonds, expected, "run {run}");
        // The table holds each branch of the rule for pairs of two horizons.
        let (nodes, _) = created(run == 0);
        for i in 0..n {
            for j in i + 1..n {
                if horizons[i] == horizons[j] {
                    continue;
                }
                let d = nodes[j].position - nodes[i].position;
                let (small, large) = if horizons[i] < horizons[j] {
                    (i, j)
                } else {
                    (j, i)
                };
                let within = d.norm() > 0.6 && d.norm() <= 1.2;
                let boxed = [d.x, d.y, d.z].iter().all(|x| x.abs() <= 0.9);
                let bonded = expected.contains(&(i, j));
                if within && boxed && rank[large] < rank[small] {
                    assert!(bonded);
                    mixed[0] = true;
                }
                if within && boxed && rank[small] < rank[large] {
                    assert!(!bonded);
                    mixed[1] = true;
                }
                if within && !boxed && rank[large] < rank[small] {
                    assert!(!bonded);
                    mixed[2] = true;
                }
            }
        }
        for step in 0..=20 {
            let row = &rows[21 * run + step];
            if step > 0 {
                model.step(DT, &[]).unwrap();
            }
            assert_eq!(row[..3], [run as f64, step as f64, n as f64]);
            for (j, &r) in rank.iter().enumerate() {
                let node = &model.nodes()[r];
                for (v, i) in [(node.position, 3 + 6 * j), (node.velocity, 6 + 6 * j)] {
                    let e = Vec3::new(row[i], row[i + 1], row[i + 2]);
                    let error = (v - e).norm();
                    assert!(
                        error <= TOL,
                        "run {run} step {step} node {j}: {v:?} vs {e:?}"
                    );
                    worst = worst.max(error);
                }
            }
        }
    }
    assert_eq!(mixed, [true; 3], "branches covered by the table");
    eprintln!("largest error {worst:e}");
}

/// Reversing the node order swaps which horizon decides a mixed pair.
#[test]
fn the_lower_index_decides_a_mixed_pair() {
    let bonded = |small_first: bool| {
        let (mut nodes, mut horizons) = (Vec::new(), Vec::new());
        for (x, h) in [(0., 0.6), (0.99, 1.2)] {
            nodes.push(Node {
                position: Vec3::new(x, 0., 0.),
                velocity: Vec3::ZERO,
                volume: 0.1,
                fixed: false,
                boundary: false,
            });
            horizons.push(h);
        }
        if !small_first {
            nodes.reverse();
            horizons.reverse();
        }
        let part = Part {
            matter: matter(),
            nodes: vec![0, 1],
            horizon: None,
        };
        System::new_composite_with_horizons(
            nodes,
            vec![1.; 2],
            vec![part],
            horizons,
            Vec3::ZERO,
            HorizonRule::Compiled,
        )
        .unwrap()
        .bonds()
        .len()
    };
    // 0.99 m along x exceeds the mean 0.9 on that axis: never bonded.
    assert_eq!((bonded(true), bonded(false)), (0, 0));
    let diagonal = |small_first: bool, d: f64| {
        let mut nodes = vec![Vec3::ZERO, Vec3::new(d, d, 0.)];
        let mut horizons = vec![0.6, 1.2];
        if !small_first {
            nodes.reverse();
            horizons.reverse();
        }
        let nodes = nodes
            .into_iter()
            .map(|position| Node {
                position,
                velocity: Vec3::ZERO,
                volume: 0.1,
                fixed: false,
                boundary: false,
            })
            .collect();
        let part = Part {
            matter: matter(),
            nodes: vec![0, 1],
            horizon: None,
        };
        System::new_composite_with_horizons(
            nodes,
            vec![1.; 2],
            vec![part],
            horizons,
            Vec3::ZERO,
            HorizonRule::Compiled,
        )
        .unwrap()
        .bonds()
        .len()
    };
    // 0.7 m on two axes (0.99 m apart) is within the large horizon and the
    // boxes: bonded only when the large-horizon node comes first.
    assert_eq!((diagonal(true, 0.7), diagonal(false, 0.7)), (0, 1));
    // Within the small horizon both orders bond.
    assert_eq!((diagonal(true, 0.4), diagonal(false, 0.4)), (1, 1));
}

#[test]
fn invalid_horizons_are_rejected() {
    let nodes: Vec<Node> = (0..2)
        .map(|i| Node {
            position: Vec3::new(0.5 * i as f64, 0., 0.),
            velocity: Vec3::ZERO,
            volume: 0.1,
            fixed: false,
            boundary: false,
        })
        .collect();
    let part = |horizon| Part {
        matter: matter(),
        nodes: vec![0, 1],
        horizon,
    };
    let build = |parts: Vec<Part>, horizons: Vec<f64>| {
        System::new_composite_with_horizons(
            nodes.clone(),
            vec![1.; 2],
            parts,
            horizons,
            Vec3::ZERO,
            HorizonRule::Compiled,
        )
    };
    for horizons in [
        vec![0.6],
        vec![0.6, 0.],
        vec![0.6, f64::NAN],
        vec![0.6, f64::INFINITY],
    ] {
        assert_eq!(
            build(vec![part(None)], horizons).err(),
            Some(Error::InvalidInput)
        );
    }
    // A part horizon would contradict the node horizons.
    assert_eq!(
        build(vec![part(Some(0.6))], vec![0.6; 2]).err(),
        Some(Error::InvalidInput)
    );
    // A liquid reads the horizon of node A per pair; it is not supported here.
    let liquid = Part {
        matter: Matter::Liquid(chrono_rs::peridynamics::Liquid {
            density: 1000.,
            viscosity: 0.,
            pressure_stiffness: 1.,
            compiled_quirks: false,
        }),
        nodes: vec![0, 1],
        horizon: None,
    };
    assert_eq!(
        build(vec![liquid], vec![0.6; 2]).err(),
        Some(Error::InvalidInput)
    );
    // Equal node horizons give the bonds of the part horizon.
    let a = build(vec![part(None)], vec![0.6; 2]).unwrap();
    let b = System::new_composite(
        nodes.clone(),
        vec![1.; 2],
        vec![part(None)],
        0.6,
        Vec3::ZERO,
    )
    .unwrap();
    assert_eq!(a.bonds(), b.bonds());
}
