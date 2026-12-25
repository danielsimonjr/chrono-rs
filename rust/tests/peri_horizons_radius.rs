//! Nodes of two horizons with collision radii above half their horizon in
//! one ChMatterPeriLinearElastic, from src/tests/rust/peri-horizons-radius.sh:
//! the broadphase box of a node has the half size max(radius, horizon/2).
use chrono_rs::{
    math::Vec3,
    peridynamics::{Error, HorizonRule, LinearElastic, Matter, Node, Part, System},
};

/// Absolute tolerance of positions (m) and velocities (m/s), as in
/// peri_horizons.rs: closed-form forces and an explicit step.
const TOL: f64 = 1e-12;
const DT: f64 = 1. / 128.;

fn rows() -> Vec<Vec<f64>> {
    include_str!("peri-horizons-radius.csv")
        .lines()
        .map(|r| r.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

/// The nodes in creation order of a run (`small_first` for run 0) with
/// their horizons and collision radii.
fn created(small_first: bool) -> (Vec<Node>, Vec<f64>, Vec<f64>) {
    let v = Vec3::new;
    let small = [v(0., 0., 0.), v(0., 0.5, 0.), v(0., 1., 0.)];
    let large = [
        v(0.95, 0., 0.),
        v(0.7, 0.7, 0.),
        v(0.55, 1., 0.3),
        v(-0.5, -0.89, 0.),
        v(-0.62, 0.5, 0.62),
        v(0., -1.15, 0.),
    ];
    // Fill: horizon and collision radius are factors of the spacing 0.5.
    let groups = [
        (&small[..], 1.2 * 0.5, 0.8 * 0.5),
        (&large[..], 2.4 * 0.5, 1.4 * 0.5),
    ];
    let order = if small_first { [0, 1] } else { [1, 0] };
    let mut points: Vec<(Vec3, f64, f64)> = Vec::new();
    for k in order {
        let (list, h, r) = groups[k];
        points.extend(list.iter().map(|&p| (p, h, r)));
    }
    let nodes = points
        .iter()
        .enumerate()
        .map(|(i, &(position, _, _))| {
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
    (
        nodes,
        points.iter().map(|p| p.1).collect(),
        points.iter().map(|p| p.2).collect(),
    )
}

/// The system of one run with node `j` at index `rank[j]`; `radii` false
/// leaves out the collision radii (boxes of half size horizon/2).
fn system(small_first: bool, rank: &[usize], radii: bool) -> System {
    let (nodes, horizons, radius) = created(small_first);
    let place = |list: &[f64]| {
        let mut out = list.to_vec();
        for (j, &r) in rank.iter().enumerate() {
            out[r] = list[j];
        }
        out
    };
    let mut ranked = nodes.clone();
    for (j, &r) in rank.iter().enumerate() {
        ranked[r] = nodes[j];
    }
    let n = nodes.len();
    let part = Part {
        matter: Matter::Linear(LinearElastic {
            young: 2e3,
            density: 1.,
            poisson: 0.25,
        }),
        nodes: (0..n).collect(),
        horizon: None,
    };
    let gravity = Vec3::new(0., -9.81, 0.);
    if radii {
        System::new_composite_with_radii(
            ranked,
            vec![1.; n],
            vec![part],
            place(&horizons),
            place(&radius),
            gravity,
            HorizonRule::Compiled,
        )
    } else {
        System::new_composite_with_horizons(
            ranked,
            vec![1.; n],
            vec![part],
            place(&horizons),
            gravity,
            HorizonRule::Compiled,
        )
    }
    .unwrap()
}

/// The bonds of a system in creation order, lower node first, sorted.
fn bonds(model: &System, rank: &[usize]) -> Vec<(usize, usize)> {
    let mut creation = vec![0; rank.len()];
    for (j, &r) in rank.iter().enumerate() {
        creation[r] = j;
    }
    let mut out: Vec<(usize, usize)> = model
        .bonds()
        .iter()
        .map(|b| {
            let (a, c) = (creation[b.a], creation[b.b]);
            (a.min(c), a.max(c))
        })
        .collect();
    out.sort_unstable();
    out
}

#[test]
fn collision_radii_widen_the_broadphase_box() {
    let rows = rows();
    assert_eq!(rows.len(), 42);
    let mut worst = 0f64;
    let mut widened = false;
    for run in 0..2 {
        let first = &rows[21 * run];
        let n = first[2] as usize;
        let tail = &first[3 + 6 * n..];
        let horizons: Vec<f64> = (0..n).map(|j| tail[3 * j]).collect();
        let rank: Vec<usize> = (0..n).map(|j| tail[3 * j + 1] as usize).collect();
        let radii: Vec<f64> = (0..n).map(|j| tail[3 * j + 2]).collect();
        let count = tail[3 * n] as usize;
        let expected: Vec<(usize, usize)> = tail[3 * n + 1..]
            .chunks(2)
            .map(|p| (p[0] as usize, p[1] as usize))
            .collect();
        assert_eq!(expected.len(), count);
        let (nodes, h, r) = created(run == 0);
        assert_eq!((h, r), (horizons, radii));
        let mut model = system(run == 0, &rank, true);
        assert_eq!(bonds(&model, &rank), expected, "run {run}");
        // The boxes of half size horizon/2 miss the pair at 0.95 m along x
        // when its large-horizon node has the lower address (run 1).
        let narrow = bonds(&system(run == 0, &rank, false), &rank);
        if narrow != expected {
            widened = true;
            let extra: Vec<_> = expected.iter().filter(|p| !narrow.contains(p)).collect();
            for &&(i, j) in &extra {
                let d = nodes[j].position - nodes[i].position;
                let axis = [d.x, d.y, d.z].iter().fold(0f64, |m, x| m.max(x.abs()));
                assert!(axis > 0.9 && axis <= 1.1, "{i} {j}: {axis}");
            }
            assert_eq!(narrow.len() + extra.len(), expected.len());
        }
        // The pair at 1.15 m along y stays out (box sum 1.1 m).
        let low = nodes
            .iter()
            .position(|p| p.position == Vec3::new(0., -1.15, 0.));
        let origin = nodes.iter().position(|p| p.position == Vec3::ZERO);
        let (a, b) = (low.unwrap(), origin.unwrap());
        assert!(!expected.contains(&(a.min(b), a.max(b))));
        for step in 0..=20 {
            let row = &rows[21 * run + step];
            if step > 0 {
                model.step(DT, &[]).unwrap();
            }
            assert_eq!(row[..3], [run as f64, step as f64, n as f64]);
            for (j, &k) in rank.iter().enumerate() {
                let node = &model.nodes()[k];
                for (v, i) in [(node.position, 3 + 6 * j), (node.velocity, 6 + 6 * j)] {
                    let e = Vec3::new(row[i], row[i + 1], row[i + 2]);
                    let error = (v - e).norm();
                    assert!(error <= TOL, "run {run} step {step} node {j}");
                    worst = worst.max(error);
                }
            }
        }
    }
    assert!(widened, "the table holds a pair that only the radius bonds");
    eprintln!("largest error {worst:e}");
}

#[test]
fn radii_are_rejected_with_a_wrong_count_or_value() {
    let (nodes, horizons, radii) = created(true);
    let n = nodes.len();
    let part = || Part {
        matter: Matter::Linear(LinearElastic {
            young: 2e3,
            density: 1.,
            poisson: 0.25,
        }),
        nodes: (0..n).collect(),
        horizon: None,
    };
    let build = |radii: Vec<f64>| {
        System::new_composite_with_radii(
            nodes.clone(),
            vec![1.; n],
            vec![part()],
            horizons.clone(),
            radii,
            Vec3::ZERO,
            HorizonRule::Compiled,
        )
        .map(|_| ())
    };
    assert_eq!(build(radii.clone()), Ok(()));
    assert_eq!(build(radii[1..].to_vec()), Err(Error::InvalidInput));
    for bad in [0., -1., f64::NAN, f64::INFINITY] {
        let mut r = radii.clone();
        r[3] = bad;
        assert_eq!(build(r), Err(Error::InvalidInput));
    }
}
