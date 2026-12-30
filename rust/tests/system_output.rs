//! ChSystem::WriteOutput with one removed body, a named joint, TSDA, and two shafts.
use chrono_rs::{
    chrono_io::{
        output::{OutputFormat, OutputMode},
        output_database::OutputDatabase,
    },
    joints::{Joint, Mode},
    math::Vec3,
    physics::{Body, Item, System},
    shaft::{Link, Shaft},
};

#[test]
fn write_live_assembly() {
    let mut s = System::default();
    let a = s.add_body(Body::new(1., Vec3::ZERO).unwrap());
    let old = s.add_body(Body::new(1., Vec3::Y).unwrap());
    let b = s.add_body(Body::new(1., Vec3::X * 2.).unwrap());
    assert!(s.remove_body(old));
    assert!(s.set_time(0.25));
    s.add_spring(a, b, 1., 10., 0.).unwrap();
    s.joints.push(Joint::Distance {
        a,
        b,
        length: 1.5,
        mode: Mode::Rod,
    });
    for (item, name) in [
        (Item::Body(a), "base"),
        (Item::Spring(0), "elastic"),
        (Item::Joint(0), "rod"),
    ] {
        assert!(s.set_item_name(item, name));
    }
    let x = s
        .add_shaft(Shaft {
            angle: 3.,
            speed: 2.,
            torque: 4.,
            ..Shaft::default()
        })
        .unwrap();
    let y = s.add_shaft(Shaft::default()).unwrap();
    assert!(s.set_shaft_name(x, "rotor"));
    s.add_shaft_link(Link::Gear {
        a: x,
        b: y,
        ratio: 2.,
    })
    .unwrap();
    let c = s.output_components().unwrap();
    let hierarchy = s.show_hierarchy(0);
    assert!(hierarchy.contains(&format!("LINK:       {} elastic ", c.tsdas[0].id)));
    assert!(hierarchy.contains(&format!("LINK:       {} rod ", c.joints[0].id)));
    assert_ne!(c.tsdas[0].id, c.joints[0].id);
    assert_eq!(c.bodies.len(), 2);
    assert_eq!(c.joints[0].violations, [0.5]);
    assert_eq!(c.tsdas[0].length, 2.);
    assert_eq!(c.tsdas[0].force, -10.);
    assert_eq!(c.couples[0].shaft1, "rotor");
    assert_eq!(c.couples[0].pos, 3.);
    assert_eq!(c.shafts[0].load, 4.);
    let mut db = OutputDatabase::new(OutputFormat::Ascii, OutputMode::Frames, false).unwrap();
    s.write_output(7, &mut db).unwrap();
    let text = String::from_utf8(db.finish().unwrap()).unwrap();
    for expected in [
        "Time: 0.25\n",
        "'base'",
        "'elastic'",
        "'rod'",
        "'rotor'",
        "POS/VEL/ACC: 3 2 0",
    ] {
        assert!(text.contains(expected), "{text}");
    }
    let mut series = OutputDatabase::new(OutputFormat::Ascii, OutputMode::Series, false).unwrap();
    s.write_output(7, &mut series).unwrap();
    let before = series.finish().unwrap();
    assert!(s.remove_spring(0));
    assert!(s.write_output(8, &mut series).is_err());
    assert_eq!(series.finish().unwrap(), before);
    let mut hdf = OutputDatabase::new(OutputFormat::Hdf5, OutputMode::Frames, false).unwrap();
    s.write_output(7, &mut hdf).unwrap();
    assert!(hdf.finish().unwrap().starts_with(b"\x89HDF"));
}

#[test]
fn swapping_joints_cannot_mix_series_with_the_same_slot_names() {
    let mut s = System::new(Vec3::ZERO);
    let a = s.add_body(Body::new(1., Vec3::ZERO).unwrap());
    let b = s.add_body(Body::new(1., Vec3::X).unwrap());
    for length in [1., 2.] {
        s.joints.push(Joint::Distance {
            a,
            b,
            length,
            mode: Mode::Rod,
        });
    }
    let mut db = OutputDatabase::new(OutputFormat::Ascii, OutputMode::Series, false).unwrap();
    s.write_output(0, &mut db).unwrap();
    let before = db.finish().unwrap();
    s.joints.swap(0, 1);
    assert!(s.write_output(1, &mut db).is_err());
    assert_eq!(db.finish().unwrap(), before);
    s.joints.swap(0, 1);
    s.write_output(1, &mut db).unwrap();
}

#[test]
fn rotation_speed_output_tracks_measured_turns_across_restart() {
    compare_motor_output(false);
}

#[test]
fn drive_output_measures_turns_from_the_mount_orientation() {
    compare_motor_output(true);
}

fn compare_motor_output(compact: bool) {
    use chrono_rs::{
        drive::Drive,
        joints::Solver,
        math::{Frame, Quat},
        physics::Nsc,
        solver::ChronoPsor,
    };

    let mut s = System::new(Vec3::ZERO);
    assert!(s.set_nsc(Some(Nsc::default())));
    s.joint_solver = Solver::ChronoPsor;
    assert!(s.set_chrono_psor_settings(ChronoPsor {
        max_iterations: 30,
        tolerance: 0.,
        ..Default::default()
    }));
    let mut stator = Body::new(1., Vec3::ZERO).unwrap();
    stator.fixed = true;
    let a = s.add_body(stator);
    let mut rotor = Body::new(1., Vec3::ZERO).unwrap();
    rotor.inertia = Vec3::new(1., 1., 1.);
    if compact {
        rotor.orientation = Quat::from_axis_angle(Vec3::Z, 0.7);
    }
    let b = s.add_body(rotor);
    let trace = if compact {
        s.joints.push(Joint::Drive(
            Drive::rotation(a, b, Vec3::Z, 20., None, s.bodies()).unwrap(),
        ));
        include_str!("system-output-drive.csv")
    } else {
        s.joints
            .push(Joint::rotation_speed(b, a, Frame::IDENTITY, 20., 0.35, s.bodies()).unwrap());
        include_str!("system-output-motor.csv")
    };
    assert_eq!(trace.lines().count(), 141);
    let mut db = OutputDatabase::new(OutputFormat::Ascii, OutputMode::Frames, false).unwrap();
    for (i, row) in trace.lines().enumerate() {
        if i == 49 {
            // The saved angle exceeds a full turn. Reverse immediately after restoring.
            s = System::from_checkpoint(&s.checkpoint().unwrap()).unwrap();
            if let Joint::Drive(drive) = &mut s.joints[0] {
                assert!(drive.set_speed(-20.));
            } else {
                assert!(s.joints[0].set_rotation_speed(-20.));
            }
        }
        if i > 0 {
            s.step(0.01).unwrap();
        }
        let row: Vec<f64> = row.split(',').map(|v| v.parse().unwrap()).collect();
        assert_eq!(row.len(), 4);
        assert_eq!(row[0], i as f64);
        let frame = s.output_components().unwrap();
        let motor = &frame.rot_motors[0];
        for (value, &expected) in [motor.pos, motor.vel, motor.load].iter().zip(&row[1..]) {
            assert!(
                (value - expected).abs() < 1e-9,
                "step {i}: {value} vs {expected}"
            );
        }
        s.write_output(i as i32, &mut db).unwrap();
    }
    let ascii = String::from_utf8(db.finish().unwrap()).unwrap();
    assert_eq!(ascii.matches("  ANG/VEL: ").count(), 141);
    assert!(ascii.contains("  ANG/VEL: 0 0\n"));
    if compact {
        assert!(ascii.contains("  ANG/VEL: 9.6 20\n"));
        assert!(ascii.contains("  ANG/VEL: -8.8 -20\n"));
    } else {
        assert!(ascii.contains("  ANG/VEL: 9.95 20\n"));
        assert!(ascii.contains("  ANG/VEL: -8.45 -20\n"));
    }
}

#[test]
fn shaft_output_tracks_acceleration_across_restart_and_load_reversal() {
    let mut s = System::default();
    let a = s
        .add_shaft(Shaft {
            torque: 5.,
            ..Default::default()
        })
        .unwrap();
    let b = s.add_shaft(Shaft::default()).unwrap();
    s.add_shaft_link(Link::Gear { a, b, ratio: 2. }).unwrap();
    let trace = include_str!("system-output-shafts.csv");
    assert_eq!(trace.lines().count(), 9);
    let mut db = OutputDatabase::new(OutputFormat::Ascii, OutputMode::Frames, false).unwrap();
    for (i, row) in trace.lines().enumerate() {
        if i == 4 {
            assert!(s.set_shaft(
                a,
                Shaft {
                    torque: -10.,
                    ..*s.shaft(a).unwrap()
                }
            ));
        }
        if i > 0 {
            s.step(0.125).unwrap();
        }
        if i == 3 {
            s = System::from_checkpoint(&s.checkpoint().unwrap()).unwrap();
        }
        let frame = s.output_components().unwrap();
        let [x, y] = &frame.shafts[..] else {
            panic!("expected two shafts")
        };
        let g = &frame.couples[0];
        let actual = [
            i as f64,
            x.pos,
            x.vel,
            x.acc,
            x.load,
            y.pos,
            y.vel,
            y.acc,
            y.load,
            g.pos,
            g.vel,
            g.acc,
            g.reaction1,
            g.reaction2,
        ];
        let expected: Vec<f64> = row.split(',').map(|v| v.parse().unwrap()).collect();
        assert_eq!(expected.len(), actual.len());
        for (value, reference) in actual.into_iter().zip(expected) {
            assert!(
                (value - reference).abs() < 1e-12,
                "step {i}: {value} vs {reference}"
            );
        }
        s.write_output(i as i32, &mut db).unwrap();
    }
    let ascii = String::from_utf8(db.finish().unwrap()).unwrap();
    assert_eq!(ascii.matches("  REL POS/VEL/ACC: ").count(), 9);
    assert!(ascii.contains("  REL POS/VEL/ACC: -0.109375 -0.125 2\n"));
}

#[test]
fn linear_output_measures_displacement_between_off_center_anchors() {
    use chrono_rs::{drive::Drive, joints::Solver, physics::Nsc, solver::ChronoPsor};
    let mut s = System::new(Vec3::ZERO);
    assert!(s.set_nsc(Some(Nsc::default())));
    s.joint_solver = Solver::ChronoPsor;
    assert!(s.set_chrono_psor_settings(ChronoPsor {
        max_iterations: 30,
        tolerance: 0.,
        ..Default::default()
    }));
    let mut base = Body::new(1., Vec3::ZERO).unwrap();
    base.fixed = true;
    let a = s.add_body(base);
    let b = s.add_body(Body::new(1., Vec3::Z * 2.).unwrap());
    let drive = Drive::linear(a, b, Vec3::Z * 1.5, Vec3::Z, 2., None, s.bodies()).unwrap();
    s.joints.push(Joint::Drive(drive));
    let trace = include_str!("system-output-linear.csv");
    assert_eq!(trace.lines().count(), 9);
    let mut db = OutputDatabase::new(OutputFormat::Ascii, OutputMode::Frames, false).unwrap();
    for (i, row) in trace.lines().enumerate() {
        if i == 4 {
            let Joint::Drive(drive) = &mut s.joints[0] else {
                unreachable!()
            };
            assert!(drive.set_speed(-1.));
        }
        if i > 0 {
            s.step(0.125).unwrap();
        }
        if i == 3 {
            s = System::from_checkpoint(&s.checkpoint().unwrap()).unwrap();
        }
        let expected: Vec<f64> = row.split(',').map(|v| v.parse().unwrap()).collect();
        let frame = s.output_components().unwrap();
        let motor = &frame.lin_motors[0];
        assert_eq!(expected.len(), 4);
        for (value, reference) in [i as f64, motor.pos, motor.vel, motor.load]
            .into_iter()
            .zip(expected)
        {
            assert!(
                (value - reference).abs() < 1e-12,
                "step {i}: {value} vs {reference}"
            );
        }
        s.write_output(i as i32, &mut db).unwrap();
    }
    let ascii = String::from_utf8(db.finish().unwrap()).unwrap();
    assert!(ascii.contains("  POS/VEL: 0.625 -1\n"));
}

#[test]
fn rotated_mate_reports_registered_link_id_and_marker_reactions() {
    let trace: Vec<_> = include_str!("system-output-mate.csv").lines().collect();
    assert_eq!(trace.len(), 9);
    replay_mate(false, false, &trace[..3]);
    replay_mate(true, false, &trace[3..]);
    let old: Vec<_> = include_str!("system-output-mate-archive.csv")
        .lines()
        .collect();
    assert_eq!(old.len(), 6);
    replay_mate(true, true, &old);
}

fn replay_mate(moving: bool, legacy: bool, trace: &[&str]) {
    use chrono_rs::{
        joints::Solver,
        math::{Frame, Quat},
        physics::{CompiledQuirks, Nsc},
        rotation::AngleSequence,
        shaft::MotorFunction,
        solver::ChronoPsor,
    };
    let mut s = System::new(Vec3::new(-1., -3., -5.));
    if legacy {
        s.set_compiled_quirks(CompiledQuirks {
            imposed_reaction_arm: true,
            ..Default::default()
        });
    }
    assert!(s.set_nsc(Some(Nsc::default())));
    s.joint_solver = Solver::ChronoPsor;
    assert!(s.set_chrono_psor_settings(ChronoPsor {
        max_iterations: 30,
        tolerance: 0.,
        ..Default::default()
    }));
    let mut part = Body::new(1., Vec3::ZERO).unwrap();
    part.velocity = Vec3::new(1., 2., 3.);
    part.angular_velocity = Vec3::new(4., 5., 6.);
    part.inertia = Vec3::new(1., 1., 1.);
    let a = s.add_body(part);
    let mut base = Body::new(1., Vec3::ZERO).unwrap();
    base.fixed = !moving;
    base.inertia = Vec3::new(1., 1., 1.);
    let b = s.add_body(base);
    let origin = if moving {
        Vec3::new(0.1, -0.2, 0.3)
    } else {
        Vec3::ZERO
    };
    let frame = Frame::new(origin, Quat::new(0.5, 0.5, 0.5, 0.5));
    let joint = if moving {
        let ramp = |intercept, slope| MotorFunction::Ramp { intercept, slope };
        let zero = MotorFunction::Constant(0.);
        Joint::motion_imposed(
            a,
            b,
            frame,
            frame,
            [ramp(0.02, 0.5), ramp(0., -0.2), zero],
            [ramp(-0.05, 0.4), ramp(0., 0.3), zero],
            AngleSequence::CardanXyz,
            s.bodies(),
        )
    } else {
        Joint::mate(a, b, frame, frame, [true; 6], s.bodies())
    };
    s.joints.push(joint.unwrap());
    assert!(s.set_item_name(Item::Joint(0), "coupler"));
    let hierarchy = s.show_hierarchy(0);
    let mut db = OutputDatabase::new(OutputFormat::Ascii, OutputMode::Frames, false).unwrap();
    for (i, row) in trace.iter().enumerate() {
        s.step(0.125).unwrap();
        let frame = s.output_components().unwrap();
        let mate = &frame.joints[0];
        let registered = hierarchy.contains(&format!("LINK:       {} coupler ", mate.id));
        let mut actual = vec![(i + 1) as f64, f64::from(registered)];
        for v in [mate.force1, mate.force2, mate.torque1, mate.torque2] {
            actual.extend([v.x, v.y, v.z]);
        }
        actual.extend(&mate.violations);
        let expected: Vec<f64> = row.split(',').map(|v| v.parse().unwrap()).collect();
        assert_eq!(expected.len(), 20);
        assert_eq!(actual.len(), expected.len());
        if moving {
            // Cached anchor loads use the solve pose and world axes, not the output marker.
            let cached = s.link_reaction(0).unwrap();
            assert!((mate.force2 - cached.loads[1].force).norm() > 0.1);
            for (k, (value, reference)) in actual.iter().zip(&expected).enumerate() {
                assert!(
                    (value - reference).abs() < 1e-11,
                    "step {} field {k}: {value} vs {reference}",
                    i + 1
                );
            }
        } else {
            assert_eq!(actual, expected);
        }
        s.write_output((i + 1) as i32, &mut db).unwrap();
    }
    let text = String::from_utf8(db.finish().unwrap()).unwrap();
    assert_eq!(text.matches("'coupler'").count(), trace.len());
}

#[test]
fn unnamed_output_identities_survive_hierarchy_and_rename() {
    use chrono_rs::{
        loads::Bushing,
        math::{Frame, Quat},
    };
    use std::collections::BTreeSet;
    let mut s = System::default();
    let a = s.add_body(Body::new(1., Vec3::ZERO).unwrap());
    let b = s.add_body(Body::new(1., Vec3::X * 2.).unwrap());
    s.add_spring(a, b, 2., 0., 0.).unwrap();
    s.joints.push(Joint::Distance {
        a,
        b,
        length: 2.,
        mode: Mode::Rod,
    });
    let x = s.add_shaft(Shaft::default()).unwrap();
    let y = s.add_shaft(Shaft::default()).unwrap();
    s.add_shaft_link(Link::Gear {
        a: x,
        b: y,
        ratio: 2.,
    })
    .unwrap();
    let zero = [[0.; 6]; 6];
    s.add_bushing(
        Bushing::new(
            a,
            b,
            Frame::new(Vec3::X, Quat::IDENTITY),
            zero,
            zero,
            s.bodies(),
        )
        .unwrap(),
    )
    .unwrap();
    let mut rows = String::new();
    let mut first = None;
    for frame in 0..3 {
        if frame == 1 {
            let hierarchy = s.show_hierarchy(0);
            for item in [Item::Joint(0), Item::Spring(0)] {
                let name = s.item_name(item).unwrap();
                assert_eq!(s.search_link(&name), Some(item));
                let id = name.strip_prefix("_obj_").unwrap();
                assert!(hierarchy.contains(&format!("LINK:       {id} {name} ")));
            }
        }
        if frame == 2 {
            assert!(s.set_item_name(Item::Joint(0), "rod"));
            assert!(s.set_item_name(Item::Spring(0), "elastic"));
        }
        let c = s.output_components().unwrap();
        let entries = [
            (c.bodies[0].id, &c.bodies[0].name),
            (c.bodies[1].id, &c.bodies[1].name),
            (c.shafts[0].id, &c.shafts[0].name),
            (c.shafts[1].id, &c.shafts[1].name),
            (c.joints[0].id, &c.joints[0].name),
            (c.tsdas[0].id, &c.tsdas[0].name),
            (c.couples[0].id, &c.couples[0].name),
            (c.bushings[0].id, &c.bushings[0].name),
        ];
        let ids = entries.map(|e| e.0);
        assert_eq!(*first.get_or_insert(ids), ids);
        let unique = ids.into_iter().collect::<BTreeSet<_>>().len();
        let defaults = entries
            .into_iter()
            .filter(|(id, name)| **name == format!("_obj_{id}"))
            .count();
        rows.push_str(&format!("{frame},{unique},{defaults}\n"));
        if frame == 2 {
            assert_eq!(c.joints[0].name, "rod");
            assert_eq!(c.tsdas[0].name, "elastic");
        }
        let snapshot = s.clone().output_components().unwrap();
        assert_eq!(snapshot.joints[0].id, c.joints[0].id);
        assert_eq!(snapshot.bushings[0].id, c.bushings[0].id);
    }
    assert_eq!(rows, include_str!("system-output-identities.csv"));
    assert!(s.remove_spring(0));
    s.add_spring(a, b, 2., 0., 0.).unwrap();
    let next = s.output_components().unwrap();
    assert!(!first.unwrap().contains(&next.tsdas[0].id));
}

#[test]
fn auxiliary_output_follows_acceleration_and_mount_edits() {
    use chrono_rs::math::{Frame, Quat};
    let mut body = Body::new(1., Vec3::ZERO).unwrap();
    body.set_reference_to_com(Frame::new(Vec3::X, Quat::IDENTITY))
        .unwrap();
    let mut sys = System::default();
    let id = sys.add_body(body);
    let data = include_str!("system-output-auxref.csv");
    assert_eq!(data.lines().count(), 6);
    for (frame, row) in data.lines().enumerate() {
        match frame {
            0..=2 => {
                sys.gravity = Vec3::Z * [-2., 4., 0.][frame];
                sys.step(0.125).unwrap();
            }
            3 => {
                let b = sys.body_mut(id).unwrap();
                b.velocity = Vec3::new(1., 2., 3.);
                b.angular_velocity = Vec3::Z * 2.;
                b.acceleration = Vec3::new(4., 5., 6.);
                b.angular_acceleration = Vec3::Z * 3.;
            }
            4 => {
                sys = System::from_checkpoint(&sys.checkpoint().unwrap()).unwrap();
                let pose = Frame::new(Vec3::Y * 2., Quat::new(0., 1., 0., 0.));
                sys.body_mut(id)
                    .unwrap()
                    .set_reference_to_com(pose)
                    .unwrap();
            }
            _ => sys
                .body_mut(id)
                .unwrap()
                .set_reference_to_com(Frame::IDENTITY)
                .unwrap(),
        }
        let mut db = OutputDatabase::new(OutputFormat::Ascii, OutputMode::Frames, false).unwrap();
        sys.write_output(frame as i32, &mut db).unwrap();
        let ascii = String::from_utf8(db.finish().unwrap()).unwrap();
        let mut actual = vec![frame as f64];
        for line in ascii
            .lines()
            .filter(|s| s.starts_with("  COM ") || s.starts_with("  REF "))
        {
            let (_, values) = line.split_once(':').unwrap();
            actual.extend(
                values
                    .split_whitespace()
                    .filter(|v| *v != "|")
                    .map(|v| v.parse::<f64>().unwrap()),
            );
        }
        let expected: Vec<f64> = row.split(',').map(|v| v.parse().unwrap()).collect();
        assert_eq!(actual.len(), 39);
        assert_eq!(actual, expected, "auxiliary frame {frame}");
    }
}
