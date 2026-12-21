use chrono_rs::{
    beam::euler::{Load, Motion, Section, Shape},
    math::Vec3,
};

fn section(rect: bool) -> Section {
    let (shape, alpha, beta) = if rect {
        (
            Shape::Rectangular {
                width_y: 0.04,
                width_z: 0.025,
            },
            0.5,
            0.004,
        )
    } else {
        (Shape::Circular { diameter: 0.035 }, 0., 0.)
    };
    Section {
        shape,
        young: 2e7,
        shear: 8e6,
        density: 1000.,
        alpha,
        beta,
    }
}

#[test]
fn builder_cantilevers() {
    let mut rows = include_str!("euler-beam.csv").lines();
    for trial in 0..=1 {
        let (end, up) = if trial == 0 {
            (Vec3::X * 0.75, Vec3::Y)
        } else {
            (Vec3::new(0.5, 0.25, -0.25), Vec3::Z)
        };
        let mut motion = Motion::new(Vec3::ZERO, end, up, 3, section(trial == 1), &[0]).unwrap();
        let mut peaks = [0_f64; 6];
        for step in 0..=96 {
            let mut loads = [Load::default(); 4];
            loads[3] = if step <= 48 {
                Load {
                    force: Vec3::new(1., 2., -1.),
                    torque: Vec3::new(0.2, -0.05, 0.125),
                }
            } else {
                Load {
                    force: Vec3::new(-2., -1., 0.25),
                    torque: Vec3::new(-0.125, 0.25, 0.),
                }
            };
            if step != 0 {
                motion.step(1. / 512., Vec3::Z * -9.81, &loads).unwrap();
            }
            if !matches!(step, 1 | 49) && step % 8 != 0 {
                continue;
            }
            let row = rows
                .next()
                .unwrap()
                .split(',')
                .map(|s| s.parse::<f64>().unwrap())
                .collect::<Vec<_>>();
            assert_eq!(row.len(), 91);
            assert_eq!(row[..3], [trial as f64, step as f64, motion.time()]);
            let mut i = 3;
            let mut check = |field: usize, x: f64| {
                assert!(x.is_finite());
                let e = (x - row[i]).abs();
                peaks[field] = peaks[field].max(e);
                i += 1;
            };
            for n in motion.nodes() {
                for x in [n.position.x, n.position.y, n.position.z] {
                    check(0, x);
                }
                let q = n.rotation;
                for x in [q.w, q.x, q.y, q.z] {
                    check(1, x);
                }
                for j in 0..3 {
                    check(2, n.velocity[j]);
                }
                for j in 0..3 {
                    check(3, n.spin[j]);
                }
            }
            for pair in motion.internal_forces() {
                for load in pair {
                    for j in 0..3 {
                        check(4, load.force[j]);
                    }
                    for j in 0..3 {
                        check(5, load.torque[j]);
                    }
                }
            }
            assert_eq!(i, row.len());
        }
        // Position, quaternion, velocity, spin, force and torque.
        for (error, limit) in peaks
            .into_iter()
            .zip([1e-13, 1e-13, 2e-12, 1e-11, 3e-10, 1e-12])
        {
            assert!(error < limit, "case {trial}, peaks {peaks:?}");
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn free_fall_and_fixed_reactions() {
    let g = Vec3::new(0., 0., -8.);
    let dt = 1. / 128.;
    let build = |fixed: &[usize]| {
        Motion::new(Vec3::ZERO, Vec3::X, Vec3::Y, 2, section(false), fixed).unwrap()
    };
    let mut beam = build(&[]);
    for _ in 0..4 {
        beam.step(dt, g, &[]).unwrap();
    }
    for n in beam.nodes() {
        assert!((n.velocity - g * beam.time()).norm() < 1e-12);
        assert!(n.spin.norm() < 1e-12);
        assert_eq!(n.reaction, Load::default());
    }
    let mut clamped = build(&[0, 1, 2]);
    let wrench = Load {
        force: Vec3::Y,
        torque: Vec3::Z,
    };
    clamped.step(dt, g, &[wrench; 3]).unwrap();
    let mass = std::f64::consts::PI * (0.035_f64 / 2.).powi(2) * 1000.;
    for (i, n) in clamped.nodes().iter().enumerate() {
        let share = if i == 1 { 0.5 } else { 0.25 };
        assert_eq!(n.velocity, Vec3::ZERO);
        assert_eq!(n.spin, Vec3::ZERO);
        assert!((n.reaction.force + wrench.force + share * mass * g).norm() < 1e-12);
        assert_eq!(n.reaction.torque, -wrench.torque);
    }
}

#[test]
fn invalid_geometry_and_atomic_step() {
    let s = section(true);
    let build = |up: Vec3, n: usize, section: Section, fixed: &[usize]| {
        Motion::new(Vec3::ZERO, Vec3::X, up, n, section, fixed)
    };
    assert!(build(Vec3::X, 1, s, &[]).is_none());
    assert!(build(Vec3::Y, 0, s, &[]).is_none());
    assert!(build(Vec3::Y, 512, s, &[]).is_none());
    assert!(build(Vec3::Y, 1, s, &[0, 0]).is_none());
    assert!(build(Vec3::Y, 1, s, &[2]).is_none());
    for invalid in [
        Section { alpha: -1., ..s },
        Section {
            beta: f64::NAN,
            ..s
        },
        Section { shear: 0., ..s },
        Section {
            shape: Shape::Circular { diameter: 0. },
            ..s
        },
        Section {
            shape: Shape::Rectangular {
                width_y: 0.,
                width_z: 1.,
            },
            ..s
        },
    ] {
        assert!(build(Vec3::Y, 1, invalid, &[]).is_none());
    }
    let mut beam = build(Vec3::Y, 2, s, &[0]).unwrap();
    let dt = 1. / 512.;
    beam.step(dt, -Vec3::Z, &[]).unwrap();
    let before = beam.nodes().to_vec();
    let internal = beam.internal_forces().collect::<Vec<_>>();
    assert!(beam.step(0., Vec3::ZERO, &[]).is_none());
    assert!(beam.step(dt, Vec3::ZERO, &[Load::default()]).is_none());
    for scale in [f64::NAN, f64::MAX] {
        let load = Load {
            force: Vec3::ZERO,
            torque: Vec3::Z * scale,
        };
        assert!(beam.step(dt, Vec3::ZERO, &[load; 3]).is_none());
    }
    assert_eq!(beam.time(), dt);
    assert_eq!(beam.nodes(), before);
    assert_eq!(beam.internal_forces().collect::<Vec<_>>(), internal);
    beam.step(dt, -Vec3::Z, &[]).unwrap();
}
