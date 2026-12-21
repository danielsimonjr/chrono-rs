use chrono_rs::{
    beam::{
        euler::{GenericSection, Load, Member, MemberSection, Motion, Section, Shape, Support},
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
        .chain(include_str!("euler-support.csv").lines());
    for trial in 0..3 {
        let braced = usize::from(trial != 0);
        let driven = trial == 2;
        let axis = nodes[3].rotation.conjugate().rotate(Vec3::Y);
        let mut work = 0.;
        let mut m =
            Motion::assemble(&nodes, &members[..3 + braced], &[0, 3][..1 + braced]).unwrap();
        assert_eq!(m.member_count(), 3 + braced);
        let mut peaks = [0f64; 8];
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
                let mut loads = [Load::default(); 4];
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
            if !driven && !matches!(step, 1 | 33) && step % 8 != 0 {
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
            assert_eq!(i, row.len());
        }
        for (e, bound) in peaks
            .into_iter()
            .zip([1e-12, 1e-11, 3e-10, 1e-11, 3e-10, 1e-11, 3e-10, 1e-11])
        {
            assert!(e < bound, "trial {trial}, errors {peaks:?}");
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
