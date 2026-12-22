use chrono_rs::{
    beam::cosserat::{
        iga::{Iga, Node, Options},
        Axes, Damping, Inertia, Plasticity, Section,
    },
    math::{Frame, Quat, Vec3},
};
use std::array::from_fn;

fn node(p: &[f64]) -> Node {
    Node {
        frame: Frame {
            position: Vec3::new(p[0], p[1], p[2]),
            rotation: Quat::new(p[3], p[4], p[5], p[6]),
        },
        velocity: Vec3::new(p[7], p[8], p[9]),
        spin: Vec3::new(p[10], p[11], p[12]),
    }
}
fn init(trial: usize, reference: &[Frame]) -> Option<Iga> {
    let section = Section::principal(
        from_fn(|i| (64. + 32. * i as f64) * if trial == 4 { 512. } else { 1. }),
        Axes::default(),
        Damping::Linear([1., 2., 3., 0.25, 0.375, 0.5]),
    )?;
    let inertia = Inertia::from_principal(7., [-0.04, 0.1], [0.35, 0.09, -0.56])?;
    let knots = match trial {
        1 => Some(vec![-2., -1., 0., 1., 2., 2.]),
        2 => Some(vec![0., 1., 2., 2., 4., 5., 6., 7.]),
        _ => None,
    };
    let options = Options {
        gyroscopic: trial != 0,
        lumped_mass: trial != 2,
        plasticity: (trial == 4).then(Plasticity::default),
        integration_points: [None, None, Some(4), Some(1), Some(3)][trial],
    };
    Iga::new(reference, knots, section, inertia, options)
}

#[test]
fn element_loads_and_history() {
    let mut rows = include_str!("iga-beam.csv").lines();
    for trial in 0..5 {
        let n = (trial + 2).min(4);
        let gp = [1, 2, 4, 1, 3][trial];
        let mut beam = None;
        for step in 0..11 {
            let row = rows
                .next()
                .unwrap()
                .split(',')
                .map(|x| x.parse::<f64>().unwrap())
                .collect::<Vec<_>>();
            assert_eq!(row[..4], [trial as f64, step as f64, n as f64, gp as f64]);
            let nodes = row[6..6 + 13 * n]
                .as_chunks::<13>()
                .0
                .iter()
                .map(|p| node(p))
                .collect::<Vec<_>>();
            let b = beam.get_or_insert_with(|| {
                init(trial, &nodes.iter().map(|s| s.frame).collect::<Vec<_>>()).unwrap()
            });
            assert_eq!(b.integration_points(), gp);
            assert_eq!(b.mass_per_length(), 7.);
            assert_eq!(b.basis().degree(), n - 1);
            assert!((b.length() - row[4]).abs() < 1e-13);
            assert!((b.mass() - row[5]).abs() < 1e-12);
            let before = b.checkpoint();
            let prediction = b.trial(&nodes).unwrap();
            assert_eq!(before, b.checkpoint());
            let r = b.advance(&nodes).unwrap();
            assert_eq!(prediction, r);
            let mut actual = Vec::new();
            for load in r.loads {
                let (f, t) = (load.force, load.torque);
                actual.extend([f.x, f.y, f.z, t.x, t.y, t.z]);
            }
            for p in r.points {
                actual.extend(p.strain);
                actual.extend(p.stress);
                assert_eq!(p.plastic.is_some(), trial == 4);
            }
            let checkpoint_index = 6 + 13 * n + actual.len();
            actual.extend(b.checkpoint());
            let expected = &row[6 + 13 * n..];
            assert_eq!(actual.len(), expected.len());
            for (i, (x, y)) in actual.into_iter().zip(expected).enumerate() {
                assert!(
                    (x - y).abs() < 1e-10,
                    "trial {trial} step {step} [{i}]: {x} vs {y}"
                );
            }
            if trial == 4 && step == 5 {
                let frozen = b.checkpoint();
                assert!(frozen[1] > 0.);
                let mut bad = nodes.clone();
                bad[3].velocity.x = f64::MAX;
                assert!(b.advance(&bad).is_none());
                let mut corrupt = frozen.clone();
                corrupt[1] += 1.;
                assert!(b.restore(&corrupt).is_none());
                assert_eq!(b.checkpoint(), frozen);
                b.restore(&row[checkpoint_index..]).unwrap();
            }
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn degenerate_spans() {
    let origin = Frame::IDENTITY;
    assert!(init(0, &[origin, origin]).is_none());
    assert!(init(0, &[origin]).is_none());
    let end = Frame::new(Vec3::X, Quat::IDENTITY);
    assert!(init(1, &[origin, end]).is_none());
    let mut b = init(0, &[origin, end]).unwrap();
    assert!(b.advance(&[Node::default()]).is_none());
    assert!(b.restore(&[]).is_none());
}
