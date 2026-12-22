use chrono_rs::{
    beam::{
        cosserat::{
            iga::{Motion, Options},
            Axes, Damping, Inertia, Plasticity, Section,
        },
        euler::Load,
    },
    bspline::Basis,
    math::{Frame, Quat, Vec3},
};

fn model(trial: usize) -> Motion {
    let (n, p) = [(4, 3), (5, 2), (6, 3), (6, 3), (6, 3)][trial];
    let knots = (trial == 4).then(|| vec![-1., -1., -1., -1., 0.25, 2., 3., 3., 3., 3.]);
    let basis = Basis::new(p, n, knots).unwrap();
    let reference = if trial == 4 {
        let controls = [
            Vec3::ZERO,
            Vec3::new(0.25, 0.125, 0.),
            Vec3::new(0.375, 0.375, 0.125),
            Vec3::new(0.625, 0.25, 0.375),
            Vec3::new(0.75, 0., 0.25),
            Vec3::new(1., -0.125, 0.25),
        ];
        Motion::spline_frames(&controls, &basis, Vec3::Z).unwrap()
    } else {
        (0..n)
            .map(|i| Frame::new(Vec3::X * (i as f64 / (n - 1) as f64), Quat::IDENTITY))
            .collect()
    };
    let section = Section::principal(
        [4000., 1200., 1050., 10., 15., 20.],
        Axes::default(),
        Damping::Linear([2., 3., 5., 0.125, 0.25, 0.375]),
    )
    .unwrap();
    let inertia = Inertia::from_principal(2., [-0.01, 0.02], [0.025, 0.04, -0.3]).unwrap();
    let plasticity = (trial == 3).then(|| Plasticity {
        yield_limits: [1000., 1000., 1000., 1000., 0.5, 1000.],
        ..Default::default()
    });
    let options = Options {
        plasticity,
        lumped_mass: trial != 2,
        integration_points: (trial == 2).then_some(4),
        ..Default::default()
    };
    Motion::new(&reference, basis, section, inertia, options, &[0]).unwrap()
}

fn dump(beam: &Motion) -> Vec<f64> {
    let mut out = vec![beam.time(), beam.nodes().len() as f64];
    for node in beam.nodes() {
        let Frame {
            position: p,
            rotation: q,
        } = node.frame;
        let (v, w) = (node.velocity, node.spin);
        out.extend([
            p.x, p.y, p.z, q.w, q.x, q.y, q.z, v.x, v.y, v.z, w.x, w.y, w.z,
        ]);
    }
    let Load {
        force: f,
        torque: t,
    } = beam.reactions()[0];
    out.extend([f.x, f.y, f.z, t.x, t.y, t.z]);
    for span in beam.spans() {
        out.extend(
            span.checkpoint()[1..]
                .as_chunks::<26>()
                .0
                .iter()
                .map(|p| p[0]),
        );
    }
    out
}

const POINT: Load = Load {
    force: Vec3::new(-0.75, 0.5, -1.25),
    torque: Vec3::new(0.125, 0.25, -0.0625),
};

fn verify_stations(beam: &Motion, step: usize, rows: &mut std::str::Lines<'_>) {
    for i in 0..3 {
        for eta in [-1., -0.375, 0., 0.625, 1.] {
            let row = rows
                .next()
                .unwrap()
                .split(',')
                .map(|x| x.parse::<f64>().unwrap())
                .collect::<Vec<_>>();
            assert_eq!(row[..3], [step as f64, i as f64, eta]);
            let Frame {
                position: p,
                rotation: q,
            } = beam.frame(i, eta).unwrap();
            let projected = beam.point_load(i, eta, POINT).unwrap();
            let mut values = vec![
                p.x,
                p.y,
                p.z,
                q.w,
                q.x,
                q.y,
                q.z,
                projected.jacobian,
                projected.volume_jacobian,
            ];
            for load in &projected.loads[i..i + 4] {
                let (f, t) = (load.force, load.torque);
                values.extend([f.x, f.y, f.z, t.x, t.y, t.z]);
            }
            assert_eq!(values.len() + 3, row.len());
            for (k, (a, b)) in values.iter().zip(&row[3..]).enumerate() {
                let tol = if k < 7 { 1e-10 } else { 1e-13 };
                assert!(
                    (a - b).abs() < tol,
                    "step {step} span {i} eta {eta} field {k}: {a} vs {b}"
                );
            }
        }
    }
}

#[test]
fn cantilever() {
    let mut rows = include_str!("iga-motion.csv")
        .lines()
        .chain(include_str!("iga-curve.csv").lines());
    let mut projected = include_str!("iga-project.csv").lines();
    for trial in 0..5 {
        let mut beam = model(trial);
        let n = beam.nodes().len();
        assert_eq!(beam.spans().len(), if trial == 0 { 1 } else { 3 });
        let mut loads = vec![Load::default(); n];
        if trial == 4 {
            let density = Load {
                force: Vec3::new(2., -4., 0.5),
                torque: Vec3::new(-0.25, 0.375, 0.125),
            };
            loads = beam.point_load(1, -0.375, POINT).unwrap().loads;
            for (load, line) in loads
                .iter_mut()
                .zip(beam.distributed_load(2, density).unwrap())
            {
                load.force += line.force;
                load.torque += line.torque;
            }
        }
        let tip = loads[n - 1];
        for step in 1..=64 {
            let applied = if step <= 32 {
                Load {
                    force: Vec3::new(1., 2., -3.),
                    torque: Vec3::new(0.2, -0.05, 0.125),
                }
            } else {
                Load {
                    force: Vec3::new(-2., -1., 4.),
                    torque: Vec3::new(-0.125, 0.25, 0.),
                }
            };
            loads[n - 1] = Load {
                force: tip.force + applied.force,
                torque: tip.torque + applied.torque,
            };
            beam.step(1. / 512., Vec3::Z * (-9.81), &loads, 1e-6)
                .unwrap();
            if trial == 4 && [1, 32, 64].contains(&step) {
                verify_stations(&beam, step, &mut projected);
            }
            if step != 1 && step != 33 && step % 4 != 0 {
                continue;
            }
            let row = rows
                .next()
                .unwrap()
                .split(',')
                .map(|x| x.parse::<f64>().unwrap())
                .collect::<Vec<_>>();
            assert_eq!(row[..4], [trial as f64, step as f64, beam.time(), n as f64]);
            let actual = dump(&beam);
            assert_eq!(actual.len() + 2, row.len());
            for (i, (a, b)) in actual[2..].iter().zip(&row[4..]).enumerate() {
                let group = if i >= 13 * n + 6 {
                    3
                } else if i >= 13 * n {
                    2
                } else {
                    usize::from(i % 13 >= 7)
                };
                let tol = [1e-10, 1e-8, 1e-7, 1e-10][group];
                assert!(
                    (a - b).abs() < tol,
                    "trial {trial}, step {step}, field {i}: {a} vs {b}"
                );
            }
            if trial == 3 && step == 48 {
                let history = beam.spans()[0].checkpoint();
                assert!(history[27] > 0.);
                let mut bad = loads.clone();
                bad[n - 1].force = Vec3::X * f64::MAX;
                assert!(beam.step(2., Vec3::ZERO, &bad, 1e-6).is_none());
                assert_eq!(actual, dump(&beam));
                assert_eq!(history, beam.spans()[0].checkpoint());
            }
        }
    }
    assert!(rows.next().is_none());
    assert!(projected.next().is_none());
}

#[test]
fn free_fall_and_clamp_validation() {
    let reference = [
        Frame::IDENTITY,
        Frame::new(Vec3::X, Quat::IDENTITY),
        Frame::new(Vec3::X * 2., Quat::IDENTITY),
    ];
    let section = Section::principal([100.; 6], Axes::default(), Damping::default()).unwrap();
    let inertia = Inertia::uniform(1., 1., 0.125, 0.25).unwrap();
    let make = |fixed: &[usize]| {
        Motion::new(
            &reference,
            Basis::new(1, 3, Some(vec![-2., -2., 1., 4., 4.]))?,
            section.clone(),
            inertia,
            Options::default(),
            fixed,
        )
    };
    assert!(make(&[0, 0]).is_none());
    assert!(make(&[3]).is_none());
    let mut beam = make(&[]).unwrap();
    let g = Vec3::Z * (-8.);
    let dt = 1. / 128.;
    assert_eq!(beam.basis().domain(), [-2., 4.]);
    for (time_step, delta) in [(0., 1e-6), (dt, -1.), (dt, f64::INFINITY)] {
        assert!(beam.step(time_step, g, &[], delta).is_none());
    }
    assert!(beam.step(dt, g, &[Load::default()], 1e-6).is_none());
    assert_eq!(beam.time(), 0.);
    beam.step(dt, g, &[], 1e-6).unwrap();
    for (i, node) in beam.nodes().iter().enumerate() {
        assert!((node.velocity - g * dt).norm() < 1e-12);
        assert!((beam.accelerations()[i].linear - g).norm() < 1e-10);
        assert!((beam.accelerations()[i].angular).norm() < 1e-10);
        assert_eq!(beam.reactions()[i], Load::default());
    }
    let mut fixed = make(&[0, 1, 2]).unwrap();
    fixed.step(dt, g, &[], 1e-6).unwrap();
    for (r, share) in fixed.reactions().iter().zip([0.5, 1., 0.5]) {
        assert!((r.force + g * share).norm() < 1e-12);
    }
}

#[test]
fn shared_endpoints_and_invalid_projection() {
    let beam = model(4);
    for i in 0..2 {
        let a = beam.frame(i, 1.).unwrap();
        let b = beam.frame(i + 1, -1.).unwrap();
        assert!((a.position - b.position).norm() < 1e-14);
        assert_eq!(
            beam.point_load(i, 1., POINT).unwrap().loads,
            beam.point_load(i + 1, -1., POINT).unwrap().loads
        );
    }
    assert!(beam.frame(3, 0.).is_none());
    assert!(beam.point_load(0, -1.1, POINT).is_none());
    assert!(beam
        .distributed_load(
            1,
            Load {
                torque: Vec3::new(0., f64::NAN, 0.),
                ..POINT
            }
        )
        .is_none());
    assert!(Motion::spline_frames(&[Vec3::X], beam.basis(), Vec3::Y).is_none());
}
