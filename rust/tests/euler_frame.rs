use chrono_rs::{
    beam::{
        euler::{
            GenericSection, Hinge, HingeSpring, Load, Member, MemberSection, Motion, OffsetHinge,
            Section, Shape, Support,
        },
        Section as Placement, SectionMass,
    },
    math::{Frame, Quat, Vec3},
};

fn model() -> ([Frame; 4], [Member; 4]) {
    let nodes = [
        Frame::IDENTITY,
        Frame::new(Vec3::new(0.375, 0., 0.0625), Quat::new(0.8, 0., 0.6, 0.)),
        Frame::new(Vec3::new(0.5, 0.25, -0.25), Quat::new(0.8, 0.6, 0., 0.)),
        Frame::new(Vec3::new(0.25, -0.25, -0.125), Quat::new(0.8, 0., 0., -0.6)),
    ];
    let circle = Section {
        shape: Shape::Circular { diameter: 0.035 },
        density: 1000.,
        young: 2e7,
        shear: 8e6,
        beta: 0.002,
        alpha: 0.125,
    };
    let placement = Placement {
        rotation: 0.37,
        centroid: [0.004, -0.007],
        shear_center: [-0.01, 0.003],
    };
    let round = MemberSection::Homogeneous(circle, Placement::default());
    let rect = MemberSection::Homogeneous(
        Section {
            shape: Shape::Rectangular {
                width_y: 0.04,
                width_z: 0.025,
            },
            alpha: 0.5,
            beta: 0.004,
            ..circle
        },
        placement,
    );
    let direct = MemberSection::Generic(GenericSection {
        ea: 18000.,
        gj: 1.2,
        eiy: 1.35,
        eiz: 2.5,
        placement,
        mass: SectionMass {
            mass_per_length: 1.125,
            polar_inertia_per_length: 0.00025,
            mass_center: [0.007, -0.004],
            transverse_inertia_per_length: None,
        },
        alpha: 0.25,
        beta: 0.003,
    });
    let member = |nodes, up, section| Member { nodes, up, section };
    (
        nodes,
        [
            member([0, 1], Vec3::Y, round),
            member([1, 2], Vec3::Z, rect),
            member([3, 1], Vec3::X, direct),
            member([2, 3], Vec3::Z, round),
        ],
    )
}

#[test]
fn assembled_frames() {
    let (nodes, members) = model();
    let mut rows = include_str!("euler-frame.csv")
        .lines()
        .chain(include_str!("euler-support.csv").lines())
        .chain(include_str!("euler-hinge.csv").lines())
        .chain(include_str!("euler-pivot.csv").lines())
        .chain(include_str!("euler-spring.csv").lines())
        .chain(include_str!("euler-stiff.csv").lines());
    for trial in 0..7 {
        let braced = usize::from(trial != 0);
        let driven = trial == 2;
        let axis = nodes[3].rotation.conjugate().rotate(Vec3::Y);
        let mut work = 0.;
        let mut members = members;
        let released = trial >= 3;
        let offset = trial >= 4;
        let sprung = trial >= 5;
        let stiff = trial == 6;
        let mut m = if released {
            let mut ns = nodes.to_vec();
            let position = if offset {
                Vec3::new(0.4375, 0.0625, -0.03125)
            } else {
                nodes[1].position
            };
            ns.push(Frame::new(position, Quat::new(0.6, 0., 0.8, 0.)));
            members[1].nodes[0] = 4;
            members[2].nodes[1] = 4;
            let rotation = Quat::new(0.8, 0.6, 0., 0.);
            if offset {
                let frame = Frame::new(Vec3::new(0.34375, 0.09375, 0.03125), rotation);
                Motion::assemble_offset_hinged(
                    &ns,
                    &members,
                    &[0],
                    &[OffsetHinge {
                        nodes: [1, 4],
                        frame,
                    }],
                )
                .unwrap()
            } else {
                Motion::assemble_hinged(
                    &ns,
                    &members,
                    &[0],
                    &[Hinge {
                        nodes: [1, 4],
                        rotation,
                    }],
                )
                .unwrap()
            }
        } else {
            Motion::assemble(&nodes, &members[..3 + braced], &[0, 3][..1 + braced]).unwrap()
        };
        if sprung {
            assert_eq!(m.hinge_spring_stiff(0), Some(false));
            assert!(m.set_hinge_spring_stiff(0, stiff));
            assert!(m.set_hinge_spring(
                0,
                HingeSpring {
                    stiffness: if stiff { 64. } else { 8. },
                    damping: if stiff { 1.5 } else { 0.1875 },
                    rest_angle: if stiff { 1. / 128. } else { 0.0625 },
                    actuator_torque: 0.125
                }
            ));
        }
        assert_eq!(m.member_count(), 3 + braced);
        let mut peaks = [0f64; 11];
        for step in 0..=64 {
            let v = match step {
                0 | 33..=48 => 0.,
                1..=16 => 0.125,
                17..=32 => -0.25,
                _ => 0.0625,
            };
            let w = match step {
                1..=24 => 0.5,
                25..=40 => -0.75,
                41..=56 => 0.25,
                _ => 0.,
            };
            if step > 0 {
                let mut loads = vec![Load::default(); m.nodes().len()];
                loads[2].force = if step <= 32 {
                    Vec3::new(1., 2., -1.)
                } else {
                    Vec3::new(-2., -1., 0.25)
                };
                loads[1].torque = if step <= 32 {
                    Vec3::new(0.2, -0.05, 0.125)
                } else {
                    Vec3::new(-0.125, 0.25, 0.)
                };
                if driven {
                    let drives = [
                        Support {
                            node: 3,
                            velocity: Vec3::ZERO,
                            spin: w * axis,
                        },
                        Support {
                            node: 0,
                            velocity: v * Vec3::Z,
                            spin: Vec3::ZERO,
                        },
                    ];
                    m.step_with_supports(1. / 512., -9.81 * Vec3::Z, &loads, &drives)
                        .unwrap();
                } else {
                    m.step(1. / 512., -9.81 * Vec3::Z, &loads).unwrap();
                }
            }
            if !driven && !released && !matches!(step, 1 | 33) && step % 8 != 0 {
                continue;
            }
            let row = rows
                .next()
                .unwrap()
                .split(',')
                .map(|v| v.parse::<f64>().unwrap())
                .collect::<Vec<_>>();
            assert_eq!(row[..3], [trial as f64, step as f64, m.time()]);
            let mut i = 3;
            let mut check = |k: usize, values: &[f64]| {
                for &x in values {
                    let err = (x - row[i]).abs();
                    assert!(err.is_finite());
                    peaks[k] = peaks[k].max(err);
                    i += 1;
                }
            };
            let xyz = |v: Vec3| [v.x, v.y, v.z];
            let quat = |q: Quat| [q.w, q.x, q.y, q.z];
            for n in m.nodes() {
                check(0, &xyz(n.position));
                check(0, &quat(n.rotation));
                check(1, &xyz(n.velocity));
                check(1, &xyz(n.spin));
                check(2, &xyz(n.reaction.force));
                check(3, &xyz(n.reaction.torque));
            }
            for (e, loads) in m.internal_forces().enumerate() {
                assert_eq!(m.member_nodes(e), Some(members[e].nodes));
                let f = m.member_frames(e).unwrap();
                for q in [f.ends[0], f.ends[1], f.reference, f.current] {
                    check(0, &quat(q));
                }
                for load in loads {
                    check(4, &xyz(load.force));
                    check(5, &xyz(load.torque));
                }
                let s = m.station(e, 0.).unwrap();
                check(0, &xyz(s.position));
                check(0, &quat(s.rotation));
            }
            if driven {
                let power = m.nodes()[0].support_power() + m.nodes()[3].support_power();
                work += power / 512.;
                check(
                    6,
                    &[
                        v,
                        w,
                        m.nodes()[0].reaction.force.z,
                        m.nodes()[3].reaction.torque.dot(axis),
                    ],
                );
                check(7, &[power, work]);
            }
            if released {
                let joint = m.hinge(0).unwrap();
                check(0, &[joint.angle]);
                check(1, &[joint.speed]);
                check(8, &[joint.acceleration]);
                check(2, &xyz(joint.force));
                check(3, &xyz(joint.torque));
                if offset {
                    let mut sum = Vec3::ZERO;
                    for (end, node) in m.hinge_ends(0).unwrap().into_iter().zip([1, 4]) {
                        check(0, &xyz(end.position));
                        check(2, &xyz(end.force));
                        check(3, &xyz(end.torque));
                        sum += end.torque + m.nodes()[node].position.cross(end.force);
                    }
                    assert!(sum.norm() < 1e-12);
                } else {
                    assert!((m.nodes()[1].position - m.nodes()[4].position).norm() < 1e-13);
                }
            }
            if sprung {
                let s = m.hinge_spring(0).unwrap();
                check(0, &[s.angle, s.deformation]);
                check(1, &[s.speed]);
                check(3, &[s.torque]);
                check(0, &xyz(s.axis));
            }
            if stiff {
                let j = m.hinge_spring_jacobians(0).unwrap();
                check(9, j.stiffness.as_flattened());
                check(10, j.damping.as_flattened());
            }
            assert_eq!(i, row.len());
        }
        let limits = if stiff {
            [2e-9, 1e-6, 1e-5, 1e-6, 1e-5, 5e-7, 0., 0., 1e-3, 1e-5, 1e-6]
        } else {
            [
                1e-12, 1e-11, 3e-10, 1e-11, 3e-10, 1e-11, 3e-10, 1e-11, 1e-8, 0., 0.,
            ]
        };
        for (e, bound) in peaks.into_iter().zip(limits) {
            assert!(e <= bound, "trial {trial}, errors {peaks:?}");
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn invalid_and_atomic_assembly() {
    let (mut nodes, members) = model();
    let build = |n: &[Frame], ms: &[Member], fixed: &[usize]| Motion::assemble(n, ms, fixed);
    assert!(build(&nodes, &members[..2], &[]).is_none()); // isolated node
    assert!(build(&nodes, &members, &[4]).is_none());
    assert!(build(&nodes, &members, &[0, 0]).is_none());
    for pair in [[0, 0], [4, 1], [1, usize::MAX]] {
        let mut ms = members;
        ms[0].nodes = pair;
        assert!(build(&nodes, &ms, &[]).is_none());
    }
    let mut invalid = members;
    invalid[2].up = nodes[1].position - nodes[3].position;
    assert!(build(&nodes, &invalid, &[]).is_none());
    let mut m = build(&nodes, &members, &[0]).unwrap();
    m.step(1. / 512., -Vec3::Z, &[]).unwrap();
    let before = m.nodes().to_vec();
    let f = m.member_frames(2);
    let mut loads = [Load::default(); 4];
    loads[2].force = Vec3::X * f64::MAX;
    assert!(m.step(1. / 512., -Vec3::Z, &loads).is_none());
    assert_eq!(m.nodes(), before);
    assert_eq!(m.member_frames(2), f);
    assert_eq!(m.member_frames(4), None);
    nodes[1].rotation = Quat::new(0., 1., 0., 0.);
    assert!(build(&nodes, &members, &[]).is_none()); // opposing nodal Y
    nodes[1].rotation = Quat::new(0., 2., 0., 0.);
    assert!(build(&nodes, &members, &[]).is_none());
}

#[test]
fn parallel_setup_hint() {
    let (_, members) = model();
    let beam = Motion::assemble(
        &[Frame::IDENTITY, Frame::new(Vec3::Y, Quat::IDENTITY)],
        &[Member {
            up: Vec3::Z,
            ..members[0]
        }],
        &[0],
    )
    .unwrap();
    let axes = beam.member_frames(0).unwrap();
    assert!((axes.reference.rotate(Vec3::Y) - Vec3::X).norm() < 1e-14);
    assert!((axes.current.rotate(Vec3::Y) - Vec3::Z).norm() < 1e-14);
    assert!((beam.station(0, 0.).unwrap().position - Vec3::Y * 0.5).norm() < 1e-14);
}

#[test]
fn moving_support_rollback_and_braking() {
    let (nodes, members) = model();
    let assemble = || Motion::assemble(&nodes, &members, &[0, 3]).unwrap();
    let mut m = assemble();
    let mut control = assemble();
    let dt = 1. / 512.;
    let drive = Support {
        node: 3,
        velocity: Vec3::X * 0.25,
        spin: Vec3::Y,
    };
    for beam in [&mut m, &mut control] {
        beam.step_with_supports(dt, Vec3::ZERO, &[], &[drive])
            .unwrap();
    }
    let stopped = m.nodes()[3];
    assert_eq!(stopped.position, nodes[3].position + drive.velocity * dt);
    assert_eq!(stopped.spin, drive.spin);
    for invalid in [
        vec![drive, drive],
        vec![Support { node: 2, ..drive }],
        vec![Support { node: 4, ..drive }],
        vec![Support {
            velocity: Vec3::new(f64::NAN, 0., 0.),
            ..drive
        }],
        vec![Support {
            spin: Vec3::new(0., 0., f64::INFINITY),
            ..drive
        }],
        vec![Support {
            spin: Vec3::Y * f64::MAX,
            ..drive
        }],
    ] {
        assert!(m
            .step_with_supports(dt, Vec3::ZERO, &[], &invalid)
            .is_none());
        assert_eq!(m.time(), dt);
        assert_eq!(m.nodes(), control.nodes());
    }
    m.step(dt, Vec3::ZERO, &[]).unwrap();
    control
        .step_with_supports(
            dt,
            Vec3::ZERO,
            &[],
            &[Support {
                node: 3,
                velocity: Vec3::ZERO,
                spin: Vec3::ZERO,
            }],
        )
        .unwrap();
    assert_eq!(m.nodes(), control.nodes());
    let end = m.nodes()[3];
    assert_eq!(end.position, stopped.position);
    assert_eq!(end.rotation, stopped.rotation);
    assert_eq!(end.spin, Vec3::ZERO);
    assert_eq!(end.velocity, Vec3::ZERO);
    assert_eq!(end.support_power(), 0.);
    assert!(end.reaction.force.x < -1.);
}

#[test]
fn prescribed_translation_of_both_ends() {
    // Both ends have a known velocity and the sparse system has no
    // free rows. A rigid translation excites only the lumped masses.
    let section = Section {
        shape: Shape::Rectangular {
            width_y: 0.25,
            width_z: 0.125,
        },
        young: 1e5,
        shear: 4e4,
        density: 32.,
        alpha: 0.,
        beta: 0.,
    };
    let mut m = Motion::new(Vec3::ZERO, Vec3::X, Vec3::Y, 1, section, &[0, 1]).unwrap();
    let dt = 1. / 128.;
    let motion = [0, 1].map(|node| Support {
        node,
        velocity: Vec3::Z,
        spin: Vec3::ZERO,
    });
    for (steps, fz) in [(&motion[..], 64.), (&motion[..], 0.), (&[][..], -64.)] {
        m.step_with_supports(dt, Vec3::ZERO, &[], steps).unwrap();
        for node in m.nodes() {
            assert!((node.reaction.force - fz * Vec3::Z).norm() < 1e-12);
            assert!(node.reaction.torque.norm() < 1e-12);
        }
    }
    let before = m.nodes().to_vec();
    let collapse = Support {
        node: 1,
        velocity: -128. * Vec3::X,
        spin: Vec3::ZERO,
    };
    assert!(m
        .step_with_supports(dt, Vec3::ZERO, &[], &[collapse])
        .is_none());
    assert_eq!(m.nodes(), before);
}

fn parallel_beams() -> ([Frame; 6], [Member; 3], [usize; 4]) {
    let nodes = [0., 1., 0., 1., 0., 1.].map(|x| Frame::new(Vec3::X * x, Quat::IDENTITY));
    let section = Section {
        shape: Shape::Rectangular {
            width_y: 0.25,
            width_z: 0.125,
        },
        young: 1e5,
        shear: 4e4,
        density: 32.,
        alpha: 0.,
        beta: 0.,
    };
    let members = [0, 2, 4].map(|i| Member {
        nodes: [i, i + 1],
        up: Vec3::Y,
        section: MemberSection::Homogeneous(section, Placement::default()),
    });
    (nodes, members, [0, 1, 3, 5])
}

#[test]
fn linked_supports_and_release() {
    let (nodes, members, fixed) = parallel_beams();
    let joint = |a, b| Hinge {
        nodes: [a, b],
        rotation: Quat::IDENTITY,
    };
    let make = |h: &[Hinge]| Motion::assemble_hinged(&nodes, &members, &fixed, h);
    for invalid in [
        vec![joint(0, 0)],
        vec![joint(0, 1)],
        vec![joint(0, 6)],
        vec![joint(1, 3)],
        vec![joint(0, 2), joint(2, 4), joint(0, 4)],
        vec![Hinge {
            rotation: Quat::new(2., 0., 0., 0.),
            ..joint(0, 2)
        }],
    ] {
        assert!(make(&invalid).is_none());
    }
    let dt = 1. / 128.;
    for reversed in [false, true] {
        let joints = if reversed {
            [joint(2, 0), joint(4, 2)]
        } else {
            [joint(0, 2), joint(2, 4)]
        };
        let mut m = make(&joints).unwrap();
        assert!(m.hinge(2).is_none());
        let sign = if reversed { -1. } else { 1. };
        let mut drives = fixed.map(|node| Support {
            node,
            velocity: Vec3::Z,
            spin: Vec3::ZERO,
        });
        m.step_with_supports(dt, Vec3::ZERO, &[], &drives).unwrap();
        assert!((m.nodes()[0].reaction.force.z - 192.).abs() < 1e-11);
        for (i, f) in [128., 64.].into_iter().enumerate() {
            assert!((m.hinge(i).unwrap().force.z - sign * f).abs() < 1e-11);
        }
        // The other ends are stationary in rotation. Rotating support
        // zero around the released Z axis transmits no torque to node 2.
        drives[0].spin = Vec3::Z;
        m.step_with_supports(dt, Vec3::ZERO, &[], &drives).unwrap();
        let h = m.hinge(0).unwrap();
        assert!((h.angle - sign * dt).abs() < 1e-12);
        assert!((h.speed - sign).abs() < 1e-12);
        assert!((h.acceleration - sign / dt).abs() < 1e-10);
        assert!(h.torque.norm() < 1e-12);
        let before = m.nodes().to_vec();
        drives[1].velocity = -128. * Vec3::X + Vec3::Z;
        assert!(m.step_with_supports(dt, Vec3::ZERO, &[], &drives).is_none());
        assert_eq!(m.nodes(), before);
        assert_eq!(m.hinge(0), Some(h));
    }
}

#[test]
fn offset_moments_and_validation() {
    // Move beams 2 and 3 a quarter meter sideways. Accelerating both
    // left half-masses through a remote pivot applies 128 N to node B.
    let (mut nodes, members, fixed) = parallel_beams();
    for n in &mut nodes[2..] {
        n.position.y = 0.25;
    }
    let pivot = |ids, y| OffsetHinge {
        nodes: ids,
        frame: Frame::new(Vec3::Y * y, Quat::IDENTITY),
    };
    let build = |h: &[OffsetHinge]| Motion::assemble_offset_hinged(&nodes, &members, &fixed, h);
    for bad in [
        pivot([0, 2], f64::NAN),
        pivot([0, 2], f64::MAX),
        pivot([0, 6], 0.),
        pivot([1, 3], 0.),
    ] {
        assert!(build(&[bad]).is_none());
    }
    let mut m = build(&[pivot([0, 2], 0.375), pivot([2, 4], 0.25)]).unwrap();
    assert!(m.hinge_ends(2).is_none());
    let supports = fixed.map(|node| Support {
        node,
        velocity: Vec3::Z,
        spin: Vec3::ZERO,
    });
    m.step_with_supports(1. / 128., Vec3::ZERO, &[], &supports)
        .unwrap();
    let [a, b] = m.hinge_ends(0).unwrap();
    assert!((b.force - 128. * Vec3::Z).norm() < 1e-11);
    assert!((m.hinge(0).unwrap().torque + 16. * Vec3::X).norm() < 1e-11);
    assert!(b.torque.norm() < 1e-11);
    assert!((a.torque + 32. * Vec3::X).norm() < 1e-11);
    assert!((m.nodes()[0].reaction.torque + a.torque).norm() < 1e-11);
}

#[test]
fn hinge_spring_winding() {
    let (nodes, members, _) = parallel_beams();
    let half = std::f64::consts::FRAC_1_SQRT_2;
    let mut m = Motion::assemble_hinged(
        &nodes[..4],
        &members[..2],
        &[0, 1, 3],
        &[Hinge {
            nodes: [0, 2],
            rotation: Quat::new(half, 0., half, 0.),
        }],
    )
    .unwrap();
    let law = HingeSpring {
        stiffness: 2.,
        damping: 0.125,
        rest_angle: -0.25,
        actuator_torque: 0.5,
    };
    let free = HingeSpring::default();
    // Drive both clamps on the first beam. Sample the spring after
    // each step, then remove its torque to keep the second beam at rest.
    let mut rows = include_str!("euler-winding.csv").lines();
    for step in 1..=120 {
        let speed = if step <= 40 { 8. } else { -8. };
        let drives = [0, 1].map(|node| Support {
            node,
            velocity: Vec3::ZERO,
            spin: Vec3::X * speed,
        });
        m.step_with_supports(1. / 32., Vec3::ZERO, &[], &drives)
            .unwrap();
        assert!(m.set_hinge_spring(0, law));
        let s = m.hinge_spring(0).unwrap();
        let mut row = rows
            .next()
            .unwrap()
            .split(',')
            .map(|x| x.parse::<f64>().unwrap());
        for value in [
            step as f64,
            speed,
            s.angle,
            s.deformation,
            s.speed,
            s.torque,
        ] {
            let reference = row.next().unwrap();
            assert!(
                (value - reference).abs() < 1e-11,
                "step {step}: {value} vs {reference}"
            );
        }
        assert!(row.next().is_none());
        if step == 40 {
            assert!((s.angle + 10.).abs() < 1e-12);
            m.hinge_spring_jacobians(0).unwrap();
            assert_eq!(m.hinge_spring(0), Some(s));
            assert!(m.hinge_spring(1).is_none());
            assert!(!m.set_hinge_spring(1, law));
            for invalid in [
                HingeSpring {
                    stiffness: -1.,
                    ..law
                },
                HingeSpring {
                    damping: -1.,
                    ..law
                },
                HingeSpring {
                    rest_angle: f64::NAN,
                    ..law
                },
                HingeSpring {
                    actuator_torque: f64::INFINITY,
                    ..law
                },
                HingeSpring {
                    stiffness: f64::MAX,
                    ..law
                },
            ] {
                assert!(!m.set_hinge_spring(0, invalid));
                assert_eq!(m.hinge_spring(0), Some(s));
            }
        }
        assert!(m.set_hinge_spring(0, free));
        assert_eq!(m.hinge_spring(0).unwrap().torque, 0.);
    }
    assert!(rows.next().is_none());
}

#[test]
fn prescribed_spin_enters_the_stiff_tangent() {
    let (nodes, members, _) = parallel_beams();
    for stiff in [false, true] {
        let mut m = Motion::assemble_hinged(
            &nodes[..4],
            &members[..2],
            &[0, 1, 3],
            &[Hinge {
                nodes: [0, 2],
                rotation: Quat::IDENTITY,
            }],
        )
        .unwrap();
        assert!(!m.set_hinge_spring_stiff(1, true));
        assert_eq!(m.hinge_spring_stiff(1), None);
        assert_eq!(m.hinge_spring_jacobians(1), None);
        assert!(m.set_hinge_spring_stiff(0, true));
        assert!(m.set_hinge_spring_stiff(0, stiff));
        assert!(m.set_hinge_spring(
            0,
            HingeSpring {
                stiffness: 64.,
                damping: 1.5,
                ..HingeSpring::default()
            }
        ));
        assert_eq!(m.hinge_spring_stiff(0), Some(stiff));
        let j = m.hinge_spring_jacobians(0).unwrap();
        // At rest only differential spin/rotation about Z generates torque.
        let axis = [0., 0., -1., 0., 0., 1.];
        for (i, a) in axis.iter().enumerate() {
            for (k, b) in axis.iter().enumerate() {
                assert!((j.stiffness[i][k] - 64. * a * b).abs() < 1e-10);
                assert!((j.damping[i][k] - 1.5 * a * b).abs() < 1e-10);
            }
        }
        let drive = Support {
            node: 0,
            velocity: Vec3::ZERO,
            spin: Vec3::Z,
        };
        m.step_with_supports(1. / 128., Vec3::ZERO, &[], &[drive])
            .unwrap();
        let spin = m.nodes()[2].spin.z;
        if stiff {
            assert!(spin > 0. && spin < 1.);
        } else {
            assert_eq!(spin, 0.);
        }
    }
}
