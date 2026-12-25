use chrono_rs::{
    beam::{
        euler::{GenericSection, Load, MemberOptions, Motion, Section, Shape, Support},
        Section as Placement, SectionMass,
    },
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

fn placed() -> Placement {
    Placement {
        rotation: 0.37,
        centroid: [0.004, -0.007],
        shear_center: [-0.01, 0.003],
    }
}

fn generic() -> GenericSection {
    GenericSection {
        ea: 18000.,
        gj: 1.2,
        eiy: 1.35,
        eiz: 2.5,
        placement: placed(),
        mass: SectionMass {
            mass_per_length: 1.125,
            polar_inertia_per_length: 0.00025,
            mass_center: [0.007, -0.004],
            ..SectionMass::default()
        },
        alpha: 0.5,
        beta: 0.004,
    }
}

#[test]
fn builder_cantilevers() {
    let mut rows = include_str!("euler-beam.csv")
        .lines()
        .chain(include_str!("euler-beam-offset.csv").lines())
        .chain(include_str!("euler-beam-rayleigh.csv").lines())
        .chain(include_str!("euler-beam-tangent.csv").lines());
    let mut stations = include_str!("euler-beam-sections.csv").lines();
    for trial in 0..=8 {
        let (end, up) = if trial == 0 {
            (Vec3::X * 0.75, Vec3::Y)
        } else {
            (Vec3::new(0.5, 0.25, -0.25), Vec3::Z)
        };
        let mut motion = match trial {
            2 => Motion::with_placement(Vec3::ZERO, end, up, 3, section(true), placed(), &[0]),
            3 => Motion::new_generic(Vec3::ZERO, end, up, 3, generic(), &[0]),
            4..=8 => {
                let mut rayleigh = generic();
                rayleigh.mass.transverse_inertia_per_length = Some([0.0001, 0.00015, -0.00003]);
                rayleigh.mass.artificial_inertia = 0.;
                Motion::new_generic(Vec3::ZERO, end, up, 3, rayleigh, &[0])
            }
            _ => Motion::new(Vec3::ZERO, end, up, 3, section(trial == 1), &[0]),
        }
        .unwrap();
        if trial >= 5 {
            for element in 0..3 {
                let mode = if trial == 8 { 5 + element } else { trial };
                let options = MemberOptions {
                    corotate: mode != 5,
                    geometric_stiffness: mode != 6,
                    symmetric_stiffness: mode == 6,
                    numerical_tangent: mode == 7,
                    ..MemberOptions::default()
                };
                assert_eq!(
                    motion.member_options(element),
                    Some(MemberOptions::default())
                );
                assert!(motion.set_member_options(element, options));
                assert_eq!(motion.member_options(element), Some(options));
            }
        }
        let mut peaks = [0_f64; 9];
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
            if trial >= 4 {
                let point = motion
                    .point_load(
                        1,
                        -0.375,
                        Load {
                            force: Vec3::new(-0.75, 0.5, -1.25),
                            torque: Vec3::new(0.125, 0.25, -0.0625),
                        },
                    )
                    .unwrap();
                let line = motion
                    .distributed_load(
                        2,
                        Load {
                            force: Vec3::new(2., -4., 0.5),
                            torque: Vec3::new(-0.25, 0.375, 0.125),
                        },
                    )
                    .unwrap();
                for (i, ends) in [(1, point), (2, line)] {
                    for (load, add) in loads[i..].iter_mut().zip(ends) {
                        load.force += add.force;
                        load.torque += add.torque;
                    }
                }
            }
            if step != 0 {
                motion.step(1. / 512., Vec3::Z * -9.81, &loads).unwrap();
            }
            if trial <= 4 && step % 48 == 0 {
                for element in 0..3 {
                    for eta in [-1., -0.375, 0., 0.65, 1.] {
                        let row: Vec<f64> = stations
                            .next()
                            .unwrap()
                            .split(',')
                            .map(|field| field.parse().unwrap())
                            .collect();
                        assert_eq!(row.len(), 23);
                        assert_eq!(row[..4], [trial as f64, step as f64, element as f64, eta]);
                        let s = motion.station(element, eta).unwrap();
                        let mut values = Vec::new();
                        for v in [s.displacement, s.rotation_vector, s.position] {
                            values.extend([v.x, v.y, v.z]);
                        }
                        let q = s.rotation;
                        values.extend([q.w, q.x, q.y, q.z]);
                        for v in [s.force, s.torque] {
                            values.extend([v.x, v.y, v.z]);
                        }
                        for (i, x) in values.into_iter().enumerate() {
                            let tol = if i < 13 {
                                1e-12
                            } else if i < 16 {
                                3e-10
                            } else {
                                1e-11
                            };
                            assert!(
                                (x - row[i + 4]).abs() < tol,
                                "station {:?} value {i} {x} vs {}",
                                &row[..4],
                                row[i + 4]
                            );
                        }
                    }
                }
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
            assert_eq!(
                row.len(),
                if trial < 2 {
                    91
                } else if trial <= 4 {
                    97
                } else {
                    241
                }
            );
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
            if trial >= 2 {
                let r = motion.nodes()[0].reaction;
                for j in 0..3 {
                    check(6, r.force[j]);
                }
                for j in 0..3 {
                    check(7, r.torque[j]);
                }
            }
            if trial >= 5 {
                for x in motion
                    .member_tangent(1, 1. / 512.)
                    .unwrap()
                    .into_iter()
                    .flatten()
                {
                    check(8, x);
                }
            }
            assert_eq!(i, row.len());
        }
        // Position, quaternion, velocity, spin, element force and torque,
        // then (offset cases) root clamp force and torque from ChLinkMateFix.
        // The last field is the member tangent. Finite differences
        // amplify floating point changes in the last two cases only.
        let limits = if trial >= 7 {
            [1e-11, 5e-11, 5e-10, 1e-8, 1e-7, 3e-9, 2e-8, 1e-9, 5e-11]
        } else {
            [
                1e-13, 1e-13, 2e-12, 1e-11, 3e-10, 1e-12, 3e-10, 1e-11, 1e-12,
            ]
        };
        for (error, limit) in peaks.into_iter().zip(limits) {
            assert!(error < limit, "case {trial}, peaks {peaks:?}");
        }
    }
    assert!(rows.next().is_none());
    assert!(stations.next().is_none());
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

#[test]
fn eccentric_gravity_and_invalid_properties() {
    let build = |s| Motion::new_generic(Vec3::ZERO, Vec3::X, Vec3::Y, 1, s, &[0, 1]);
    let mut beam = build(generic()).unwrap();
    let g = Vec3::new(1., 2., -8.);
    beam.step(1. / 512., g, &[]).unwrap();
    let half = generic().mass.mass_per_length / 2.;
    let c = Vec3::new(0., 0.007, -0.004);
    for n in beam.nodes() {
        assert!((n.reaction.force + g * half).norm() < 1e-12);
        assert!((n.reaction.torque + c.cross(g) * half).norm() < 1e-12);
    }
    let s = generic();
    for invalid in [
        GenericSection { ea: 0., ..s },
        GenericSection { gj: -1., ..s },
        GenericSection { beta: -1., ..s },
        GenericSection {
            placement: Placement {
                rotation: f64::INFINITY,
                ..s.placement
            },
            ..s
        },
        GenericSection {
            placement: Placement {
                shear_center: [f64::NAN, 0.],
                ..s.placement
            },
            ..s
        },
        GenericSection {
            mass: SectionMass {
                mass_per_length: 0.,
                ..s.mass
            },
            ..s
        },
        GenericSection {
            mass: SectionMass {
                mass_center: [0., f64::MAX],
                ..s.mass
            },
            ..s
        },
        GenericSection {
            mass: SectionMass {
                transverse_inertia_per_length: Some([0.001, 0.001, 0.]),
                ..s.mass
            },
            ..s
        },
    ] {
        assert!(build(invalid).is_none());
    }
}

#[test]
fn failed_load_preserves_inertial_tangent() {
    let build = || Motion::new_generic(Vec3::ZERO, Vec3::X, Vec3::Y, 2, generic(), &[0]).unwrap();
    let mut m = build();
    let mut control = build();
    for step in 0..4 {
        if step == 2 {
            let load = Load {
                force: Vec3::Z * f64::MAX,
                torque: Vec3::Y * f64::MAX,
            };
            assert!(m.step(1. / 512., -Vec3::Z, &[load; 3]).is_none());
        }
        for beam in [&mut m, &mut control] {
            beam.step(1. / 512., -Vec3::Z, &[]).unwrap();
        }
        assert_eq!(m.nodes(), control.nodes());
        assert_eq!(m.time(), control.time());
    }
}

#[test]
fn station_and_equivalent_loads() {
    let m = Motion::new(Vec3::ZERO, 2. * Vec3::X, Vec3::Y, 1, section(true), &[0]).unwrap();
    let load = Load {
        force: Vec3::Y,
        torque: Vec3::ZERO,
    };
    for (i, eta) in [-1., 1.].into_iter().enumerate() {
        let ends = m.point_load(0, eta, load).unwrap();
        assert_eq!(ends[i], load);
        assert_eq!(ends[1 - i], Load::default());
        assert_eq!(m.station(0, eta).unwrap().position, m.nodes()[i].position);
    }
    let [a, b] = m.distributed_load(0, load).unwrap();
    assert_eq!(a.force, Vec3::Y);
    assert_eq!(b.force, Vec3::Y);
    // One Gauss point in ChLoaderBeamWrenchDistributed gives L²/8.
    assert_eq!(a.torque, 0.5 * Vec3::Z);
    assert_eq!(b.torque, -a.torque);
    for u in [1.1, -1.1, f64::NAN] {
        assert!(m.point_load(0, u, load).is_none());
        assert!(m.station(0, u).is_none());
    }
    assert!(m.station(1, 0.).is_none());
    assert!(m
        .distributed_load(
            0,
            Load {
                force: Vec3::Y * f64::INFINITY,
                ..load
            }
        )
        .is_none());
    assert!(m.distributed_load(1, load).is_none());
}

#[test]
fn member_tangent_controls_and_frame_rollback() {
    let mut m = Motion::new(Vec3::ZERO, Vec3::X, Vec3::Y, 1, section(false), &[0, 1]).unwrap();
    let dt = 1. / 128.;
    let normal = MemberOptions::default();
    let fixed_axes = MemberOptions {
        corotate: false,
        ..normal
    };
    assert!(m.member_options(1).is_none());
    assert!(m.member_tangent(1, dt).is_none());
    assert!(!m.set_member_options(1, fixed_axes));
    for invalid in [f64::NAN, 0., -1., f64::MAX] {
        assert!(m.member_tangent(0, invalid).is_none());
    }
    let h = m.member_tangent(0, dt).unwrap();
    let area = std::f64::consts::PI * 0.035_f64.powi(2) / 4.;
    assert!((h[0][0] - area * (500. + dt * dt * 2e7)).abs() < 1e-13);
    assert!((h[0][6] + area * dt * dt * 2e7).abs() < 1e-13);
    assert!(m.set_member_options(0, fixed_axes));
    // Rotate just the chord onto the initial Y axes. The disabled
    // update is well-defined, but enabling corotation must now fail.
    let drive = Support {
        node: 1,
        velocity: (Vec3::Y - Vec3::X) / dt,
        spin: Vec3::ZERO,
    };
    m.step_with_supports(dt, Vec3::ZERO, &[], &[drive]).unwrap();
    let frames = m.member_frames(0).unwrap();
    assert_eq!(frames.reference, frames.current);
    let loads = m.internal_forces().collect::<Vec<_>>();
    let h = m.member_tangent(0, dt).unwrap();
    assert!(!m.set_member_options(0, normal));
    assert_eq!(m.member_options(0), Some(fixed_axes));
    assert_eq!(m.member_tangent(0, dt), Some(h));
    assert_eq!(m.internal_forces().collect::<Vec<_>>(), loads);
    m.step_with_supports(
        dt,
        Vec3::ZERO,
        &[],
        &[Support {
            velocity: -drive.velocity,
            ..drive
        }],
    )
    .unwrap();
    assert!(m.set_member_options(0, normal));
}

#[test]
fn numerical_tangent_overrides_analytical_stiffness_switches() {
    let mut m = Motion::new(
        Vec3::ZERO,
        Vec3::new(0.5, 0.25, -0.25),
        Vec3::Z,
        1,
        section(true),
        &[0],
    )
    .unwrap();
    let dt = 1. / 512.;
    for _ in 0..8 {
        m.step(dt, -9.81 * Vec3::Z, &[]).unwrap();
    }
    let reference = m.member_tangent(0, dt).unwrap();
    let symmetric = MemberOptions {
        geometric_stiffness: false,
        symmetric_stiffness: true,
        ..MemberOptions::default()
    };
    assert!(m.set_member_options(0, symmetric));
    let h = m.member_tangent(0, dt).unwrap();
    assert_ne!(h, reference);
    // Inertial terms are added to each end's diagonal block after
    // mirroring. Only cross-end blocks must stay exact transposes.
    for (i, row) in h.iter().take(6).enumerate() {
        for (j, &value) in row.iter().enumerate().skip(6) {
            assert_eq!(value, h[j][i]);
        }
    }
    assert!(m.set_member_options(
        0,
        MemberOptions {
            numerical_tangent: true,
            ..symmetric
        }
    ));
    let numerical = m.member_tangent(0, dt).unwrap();
    assert_ne!(numerical, h);
    assert!(m.set_member_options(
        0,
        MemberOptions {
            numerical_tangent: true,
            ..MemberOptions::default()
        }
    ));
    assert_eq!(m.member_tangent(0, dt), Some(numerical));
}
