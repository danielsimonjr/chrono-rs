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
    replay_shafts(ShaftCase::Gear);
}

#[test]
fn shaft_spring_output_follows_the_last_update() {
    replay_shafts(ShaftCase::Spring);
}

#[test]
fn shaft_motor_output_reports_bounded_commands_before_the_first_step() {
    use chrono_rs::shaft::MotorMode;

    let make_system = |mode, target, limit| {
        let mut s = System::default();
        let a = s.add_shaft(Shaft::default()).unwrap();
        let b = s.add_shaft(Shaft::default()).unwrap();
        s.add_shaft_link(Link::Motor {
            a,
            b,
            mode,
            target,
            limit,
        })
        .unwrap();
        s
    };
    let reactions = |s: &System| {
        let couple = &s.output_components().unwrap().couples[0];
        [couple.reaction1, couple.reaction2]
    };
    for line in include_str!("system-output-shaft-motor.csv").lines() {
        let row: Vec<f64> = line.split(',').map(|v| v.parse().unwrap()).collect();
        let expected = [row[12], row[13]];
        let command = 2. - 0.5 * row[0];
        for mut s in [
            make_system(MotorMode::Torque, command, None),
            make_system(
                MotorMode::Torque,
                if command.abs() == 2. {
                    1.5 * command
                } else {
                    command
                },
                Some(2.),
            ),
        ] {
            assert_eq!(reactions(&s), expected);
            s.step(0.125).unwrap();
            assert_eq!(reactions(&s), expected);
        }
    }
    assert_eq!(
        reactions(&make_system(MotorMode::Torque, 1., Some(0.))),
        [0.; 2]
    );
    // Only load motors can report a nonzero reaction before the first solve.
    for mode in [MotorMode::Speed, MotorMode::Position] {
        let mut s = make_system(mode, 2., None);
        assert_eq!(reactions(&s), [0.; 2]);
        s.step(0.125).unwrap();
        let solved = s.shaft_train().unwrap().reactions[0];
        assert_ne!(solved, 0.);
        assert_eq!(reactions(&s), [solved, -solved]);
    }
}

#[test]
fn shaft_motor_output_samples_the_current_load_across_restart() {
    replay_shafts(ShaftCase::Motor);
}

#[test]
fn clutch_output_locks_and_slips_across_restart() {
    replay_shafts(ShaftCase::Clutch);
}

#[test]
fn freewheel_output_engages_after_restart() {
    replay_shafts(ShaftCase::Freewheel);
}

enum ShaftCase {
    Clutch,
    Freewheel,
    Gear,
    Spring,
    Motor,
}

fn replay_shafts(case: ShaftCase) {
    use chrono_rs::shaft::{MotorFunction, MotorMode};
    let spring = matches!(case, ShaftCase::Spring);
    let motor = matches!(case, ShaftCase::Motor);
    let mut s = System::default();
    let a = s
        .add_shaft(Shaft {
            torque: 5.,
            ..Default::default()
        })
        .unwrap();
    let b = s.add_shaft(Shaft::default()).unwrap();
    let trace = if matches!(case, ShaftCase::Clutch) {
        let link = Link::Clutch {
            a,
            b,
            capacity: 3.,
            modulation: 1.,
        };
        assert_eq!(s.add_shaft_link(link), Some(0));
        include_str!("system-output-shaft-clutch.csv")
    } else if matches!(case, ShaftCase::Freewheel) {
        let wheel = Link::freewheel(a, b, true, 0., 0., &s.shaft_train().unwrap().shafts).unwrap();
        assert_eq!(s.add_shaft_link(wheel), Some(0));
        include_str!("system-output-shaft-freewheel.csv")
    } else if motor {
        let mut train = s.shaft_train().unwrap().clone();
        let ramp = MotorFunction::Ramp {
            intercept: 2.,
            slope: -4.,
        };
        let i = train
            .add_driven_motor(a, b, MotorMode::Torque, ramp)
            .unwrap();
        assert_eq!(s.add_shaft_link(train.links[i]), Some(0));
        include_str!("system-output-shaft-motor.csv")
    } else if spring {
        let link = Link::torsion_load(a, b, 12., 1., &s.shaft_train().unwrap().shafts).unwrap();
        assert_eq!(s.add_shaft_link(link), Some(0));
        include_str!("system-output-shaft-spring.csv")
    } else {
        s.add_shaft_link(Link::Gear { a, b, ratio: 2. }).unwrap();
        include_str!("system-output-shafts.csv")
    };
    let frames = if spring { 14 } else { 9 };
    assert_eq!(trace.lines().count(), frames);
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
        if i == 9 {
            // Two setters before Update must retain the original torque.
            let mut live = s.clone();
            live.set_compiled_quirks(Default::default());
            for world in [&mut live, &mut s] {
                let mut shaft = *world.shaft(a).unwrap();
                shaft.angle = 0.25;
                assert!(world.set_shaft(a, shaft));
                shaft.speed = 0.5;
                assert!(world.set_shaft(a, shaft));
            }
            let state = live.shaft_train().unwrap().torque_state(0).unwrap();
            assert_eq!(
                live.output_components().unwrap().couples[0].reaction1,
                state.reactions[0]
            );
            assert_ne!(
                s.output_components().unwrap().couples[0].reaction1,
                state.reactions[0]
            );
        }
        if i == 10 {
            assert!(s.step(0.).is_err());
        }
        if i == 12 {
            let mut live = s.clone();
            live.set_compiled_quirks(Default::default());
            live.force_to_rest_all();
            s.force_to_rest_all();
            let live_torque = live
                .shaft_train()
                .unwrap()
                .torque_state(0)
                .unwrap()
                .reactions[0];
            assert_eq!(
                live.output_components().unwrap().couples[0].reaction1,
                live_torque
            );
            assert_ne!(
                s.output_components().unwrap().couples[0].reaction1,
                live_torque
            );
        }
        if (1..=8).contains(&i) || matches!(i, 11 | 13) {
            s.step(0.125).unwrap();
        }
        if i == 3 {
            s = System::from_checkpoint(&s.checkpoint().unwrap()).unwrap();
            if spring {
                s.set_compiled_quirks(chrono_rs::physics::CompiledQuirks {
                    cached_loads: true,
                    ..Default::default()
                });
            }
        }
        let frame = s.output_components().unwrap();
        if motor && i > 0 {
            // The solve uses the ramp at the beginning of the interval.
            assert_eq!(
                s.shaft_train().unwrap().reactions[0],
                2. - 0.5 * (i - 1) as f64
            );
        }
        if spring && i == 1 {
            // The integrator used the old torque. Output reports the new one.
            assert_eq!(s.shaft_train().unwrap().reactions[0], 0.);
            assert_eq!(frame.couples[0].reaction1, -1.5625);
        }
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
    assert_eq!(ascii.matches("  REL POS/VEL/ACC: ").count(), frames);
    if motor {
        assert!(ascii.contains("  REACTION 1/2:    1.5 -1.5\n"));
    } else if spring {
        assert!(ascii.contains("  REACTION 1/2:    -1.5625 1.5625\n"));
    } else if matches!(case, ShaftCase::Gear) {
        assert!(ascii.contains("  REL POS/VEL/ACC: -0.109375 -0.125 2\n"));
    }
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
fn scattered_rotor_keeps_turns_in_spring_output() {
    let mut s = System::new(Vec3::ZERO);
    for _ in 0..2 {
        s.add_body(Body::new(1., Vec3::ZERO).unwrap());
    }
    s.add_torsion(0, 1, Vec3::Z, 3., 0.125, 0.5).unwrap();
    let mut x = [0.; 14];
    x[3] = 1.;
    let mut v = [0.; 12];
    let lines = include_str!("system-output-torsion.csv").lines();
    assert_eq!(lines.clone().count(), 61);
    for (i, line) in lines.enumerate() {
        let row: Vec<f64> = line.split(',').map(|v| v.parse().unwrap()).collect();
        assert_eq!(row.len(), 9);
        assert_eq!(row[0], i as f64);
        x[10] = row[2];
        x[13] = row[3];
        v[5] = row[4];
        v[11] = row[5];
        if i % 2 == 0 {
            s.state_scatter(&x, &v, row[1]).unwrap();
        } else {
            s.state_scatter_packed(&[x.as_slice(), &v].concat(), row[1])
                .unwrap();
        }
        if i == 6 {
            // Reject a trial pose crossing the branch cut before updating the spring.
            let mut bad = x;
            bad[10] = -x[10];
            assert!(s.state_scatter(&bad, &v[..11], row[1]).is_err());

            // A solver probe can inspect an angle on the next turn, but
            // returning to zero must still start from the accepted 2.88 rad.
            let mut probe = System::from_checkpoint(&s.checkpoint().unwrap()).unwrap();
            probe.state_solve_a(&bad, &v, row[1], 0.125, true).unwrap();
            let mut home = x;
            home[10] = 1.;
            home[13] = 0.;
            probe.state_scatter(&home, &v, row[1]).unwrap();
            assert_eq!(probe.output_components().unwrap().rsdas[0].angle, 0.);
        }
        if matches!(i, 15 | 45) {
            s = System::from_checkpoint(&s.checkpoint().unwrap()).unwrap();
        }
        let frame = s.output_components().unwrap();
        assert_eq!(frame.rsdas.len(), 1);
        let coil = &frame.rsdas[0];
        for (actual, expected) in [coil.angle, coil.velocity, coil.torque]
            .iter()
            .zip(&row[6..])
        {
            assert!(
                (actual - expected).abs() < 1e-12,
                "sample {i}: {actual} vs {expected}"
            );
        }
    }
}

#[test]
fn bushing_output_between_steps() {
    use chrono_rs::{loads::Bushing, math::Frame, physics::CompiledQuirks};

    let zero = [[0.; 6]; 6];
    let preload = [1., -2., 3., -4., 5., -6.];
    for cached_loads in [false, true] {
        let mut system = System::new(Vec3::ZERO);
        system.set_compiled_quirks(CompiledQuirks {
            cached_loads,
            ..Default::default()
        });
        let mut base = Body::new(1., Vec3::ZERO).unwrap();
        base.fixed = true;
        let a = system.add_body(base);
        let b = system.add_body(Body::new(1., Vec3::ZERO).unwrap());
        let mount = Bushing::new(a, b, Frame::IDENTITY, zero, zero, system.bodies()).unwrap();
        let id = system.add_bushing(mount).unwrap();
        let mut db = OutputDatabase::new(OutputFormat::Ascii, OutputMode::Frames, false).unwrap();
        let mut live = [0.; 6];
        for (i, line) in include_str!("system-output-bushing.csv")
            .lines()
            .enumerate()
        {
            let row: Vec<f64> = line.split(',').map(|s| s.parse().unwrap()).collect();
            assert_eq!(row[0], i as f64);
            if let Some(scale) = match i {
                0 => Some(1.),
                1 => Some(-2.),
                4 => Some(0.),
                _ => None,
            } {
                live = preload.map(|x| x * scale);
                system
                    .set_bushing_law(id, zero, zero, Frame::IDENTITY, live, None)
                    .unwrap();
            }
            if matches!(i, 0 | 3 | 5) {
                system.step(0.01).unwrap();
            }
            assert!((system.time() - row[1]).abs() < 1e-14);
            let frame = system.output_components().unwrap();
            let f = frame.bushings[0].force;
            let t = frame.bushings[0].torque;
            let expected = if cached_loads {
                row[2..].try_into().unwrap()
            } else {
                live.map(|x| -x)
            };
            assert_eq!([f.x, f.y, f.z, t.x, t.y, t.z], expected);
            system.write_output(i as i32, &mut db).unwrap();
        }
        let text = String::from_utf8(db.finish().unwrap()).unwrap();
        assert_eq!(text.matches("Body-body load ").count(), 6);
    }
}

#[test]
fn spring_output_between_steps() {
    use chrono_rs::physics::CompiledQuirks;
    let csv = include_str!("system-output-coils.csv");
    assert_eq!(csv.lines().count(), 10);
    let mut sys = System::new(Vec3::ZERO);
    sys.set_compiled_quirks(CompiledQuirks {
        cached_loads: true,
        ..Default::default()
    });
    let mut base = Body::new(1., Vec3::ZERO).unwrap();
    base.fixed = true;
    let a = sys.add_body(base);
    let mut moving = Body::new(1., Vec3::X * 2.).unwrap();
    moving.velocity = Vec3::X;
    moving.angular_velocity = Vec3::Z;
    let b = sys.add_body(moving);
    sys.add_spring(a, b, 1.5, 8., 2.).unwrap();
    sys.add_torsion(a, b, Vec3::Z, 3., 0.25, 0.5).unwrap();
    let mut db = OutputDatabase::new(OutputFormat::Ascii, OutputMode::Frames, false).unwrap();
    for (i, line) in csv.lines().enumerate() {
        match i {
            2 => sys.force_to_rest_all(),
            3 | 6 => assert!(sys.step(0.).is_err()),
            5 => {
                let part = sys.body_mut(b).unwrap();
                part.position = Vec3::X * 1.25;
                part.velocity = Vec3::X * (-0.5);
                part.angular_velocity = Vec3::Z * (-0.25);
            }
            _ => sys.step(0.0625).unwrap(),
        }
        let part = sys.body(b).unwrap();
        let frame = sys.output_components().unwrap();
        let spring = &frame.tsdas[0];
        let torsion = &frame.rsdas[0];
        let values = [
            i as f64,
            sys.time(),
            part.position.x,
            part.velocity.x,
            part.angular_velocity.z,
            spring.point1.x,
            spring.point1.y,
            spring.point1.z,
            spring.point2.x,
            spring.point2.y,
            spring.point2.z,
            spring.length,
            spring.velocity,
            spring.force,
            torsion.angle,
            torsion.velocity,
            torsion.torque,
        ];
        let expected: Vec<f64> = line.split(',').map(|s| s.parse().unwrap()).collect();
        assert_eq!(expected.len(), values.len());
        for (j, (x, y)) in values.into_iter().zip(expected).enumerate() {
            assert!((x - y).abs() < 1e-12, "frame {i} field {j}: {x} vs {y}");
        }
        if i == 2 || i == 5 {
            // A live law samples the edited body immediately.
            let mut live = sys.clone();
            live.set_compiled_quirks(Default::default());
            let now = live.output_components().unwrap();
            assert_eq!(now.tsdas[0].force, sys.spring_state(0).unwrap().force);
            assert_eq!(
                now.rsdas[0].torque,
                sys.torsion(0).unwrap().state(sys.bodies()).unwrap()[0]
            );
            assert_ne!(spring.force, now.tsdas[0].force);
            assert_ne!(torsion.torque, now.rsdas[0].torque);
            if i == 2 {
                live.step(0.0625).unwrap();
                assert!(live.body(b).unwrap().angular_velocity.z > 0.);
            }
        }
        sys.write_output(i as i32, &mut db).unwrap();
    }
    let ascii = String::from_utf8(db.finish().unwrap()).unwrap();
    assert_eq!(ascii.matches("TSDA ").count(), 10);
    assert_eq!(ascii.matches("RSDA ").count(), 10);
}

#[test]
fn cached_spring_keeps_the_old_moment_arm_after_translation() {
    use chrono_rs::physics::{CompiledQuirks, Spring};
    let mut sys = System::new(Vec3::ZERO);
    sys.set_compiled_quirks(CompiledQuirks {
        cached_loads: true,
        ..Default::default()
    });
    let mut base = Body::new(1., Vec3::ZERO).unwrap();
    base.fixed = true;
    let a = sys.add_body(base);
    let b = sys.add_body(Body::new(1., Vec3::X * 2.).unwrap());
    sys.add_link(Spring {
        a,
        b,
        local_a: Vec3::Y,
        local_b: Vec3::Y,
        rest_length: 1.5,
        stiffness: 8.,
        damping: 2.,
    })
    .unwrap();
    sys.step(0.0625).unwrap();
    let mut moved = sys.clone();
    moved.body_mut(b).unwrap().position += Vec3::Y * 2.;
    sys.step(0.0625).unwrap();
    moved.step(0.0625).unwrap();
    let before = sys.body(b).unwrap();
    let after = moved.body(b).unwrap();
    assert_ne!(before.angular_velocity.z, 0.);
    assert_eq!(after.velocity, before.velocity);
    assert_eq!(after.angular_velocity, before.angular_velocity);
    assert_ne!(
        moved.spring_state(0).unwrap().force,
        sys.spring_state(0).unwrap().force
    );
}

#[test]
fn shaft_loads_are_not_shaft_couples() {
    use chrono_rs::shaft::ElasticGear;
    let reference = include_str!("system-output-shaft-loads.csv");
    assert_eq!(reference.lines().count(), 5);
    for compiled_quirks in [false, true] {
        let mut s = System::default();
        let mut add = |angle| {
            s.add_shaft(Shaft {
                angle,
                ..Default::default()
            })
            .unwrap()
        };
        let a = add(2.);
        let b = add(-1.);
        for (frame, line) in reference.lines().enumerate() {
            let shafts = &s.shaft_train().unwrap().shafts;
            let link = match frame {
                0 => None,
                1 if compiled_quirks => Link::torsion_damper_compiled(a, b, 12., 1., 0., shafts),
                1 => Link::torsion(a, b, 12., 1., 0., shafts),
                2 => Some(Link::Gear { a, b, ratio: 2. }),
                3 => Link::elastic_gear(
                    a,
                    b,
                    ElasticGear {
                        stiffness: 20.,
                        damping: 2.,
                        radius_a: 0.5,
                        ratio: -2.,
                        rest: 0.,
                        compiled_quirks,
                    },
                    shafts,
                ),
                4 => Link::torsion_load(b, a, 10., 0., shafts),
                _ => unreachable!(),
            };
            if frame > 0 {
                assert_eq!(s.add_shaft_link(link.unwrap()), Some(frame - 1));
            }
            let c = s.output_components().unwrap();
            let mut actual = vec![
                frame as f64,
                c.shafts.len() as f64,
                c.bushings.len() as f64,
                c.couples.len() as f64,
            ];
            actual.extend(c.couples.iter().map(|couple| couple.pos));
            let expected: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
            assert_eq!(
                actual, expected,
                "frame {frame}, compiled_quirks={compiled_quirks}"
            );
        }
    }
}

#[test]
fn distance_output_keeps_the_last_sample_between_edits_and_the_next_step() {
    let mut sys = System::new(2. * Vec3::X);
    let mut base = Body::new(1., Vec3::ZERO).unwrap();
    base.fixed = true;
    let a = sys.add_body(base);
    let b = sys.add_body(Body::new(1., Vec3::X).unwrap());
    let id = sys
        .add_distance_link([a, b], [Vec3::ZERO; 2], true, Some(1.), Mode::Rod)
        .unwrap();
    let mut rows = include_str!("system-output-distance.csv").lines();
    for i in 0..=12 {
        match i {
            2 => sys.set_imposed_distance(id, 1.25).unwrap(),
            3 => sys
                .set_distance_endpoint(id, 1, Vec3::X * 0.125, true)
                .unwrap(),
            4 => sys.set_distance_mode(id, Mode::MaxDistance).unwrap(),
            5 => sys.set_imposed_distance(id, 1.125).unwrap(),
            7 => sys.set_distance_mode(id, Mode::MinDistance).unwrap(),
            9 => {
                sys.set_distance_endpoint(id, 0, Vec3::X * 0.25, false)
                    .unwrap();
                sys.set_distance_mode(id, Mode::Rod).unwrap();
            }
            10 => sys
                .set_imposed_distance(id, sys.body(b).unwrap().position.x - 0.125)
                .unwrap(),
            1 | 6 | 8 | 11 | 12 => sys.step(0.125).unwrap(),
            _ => {}
        }
        if i == 6 {
            sys.load_checkpoint(&sys.save_checkpoint().unwrap())
                .unwrap();
        }
        if i == 2 {
            assert_eq!(sys.distance_link(id).unwrap().gap, -0.25);
            assert!(sys.distance_reaction(id).is_none());
            assert!(sys.set_imposed_distance(id, 0.).is_err());
        }
        let expected: Vec<f64> = rows
            .next()
            .unwrap()
            .split(',')
            .map(|s| s.parse().unwrap())
            .collect();
        assert_eq!(expected.len(), 16);
        let body = sys.body(b).unwrap();
        for _ in 0..2 {
            let output = sys.output_components().unwrap();
            let joint = &output.joints[0];
            let mut actual = vec![f64::from(i), body.position.x, body.velocity.x];
            for v in [joint.force1, joint.force2, joint.torque1, joint.torque2] {
                actual.extend([v.x, v.y, v.z]);
            }
            actual.extend_from_slice(&joint.violations);
            assert_eq!(actual.len(), expected.len());
            for (k, (x, y)) in actual.iter().zip(&expected).enumerate() {
                assert!(
                    (x - y).abs() <= 1e-10,
                    "distance frame {i} field {k}: {x} vs {y}"
                );
            }
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn mixed_output_preserves_each_component_across_motor_reversal() {
    use chrono_rs::{
        drive::Drive,
        joints::Solver,
        loads::Bushing,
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
    let mut body = |position, fixed| {
        let mut b = Body::new(1., position).unwrap();
        b.fixed = fixed;
        b.inertia = Vec3::new(1., 1., 1.);
        s.add_body(b)
    };
    let base = body(Vec3::ZERO, true);
    let part = body(Vec3::X * 2., false);
    let slider = body(Vec3::Z * 2., false);
    let rotor = body(Vec3::ZERO, false);
    let rotation = Drive::rotation(base, rotor, Vec3::Z, 1., None, s.bodies()).unwrap();
    let linear = Drive::linear(base, slider, Vec3::Z * 1.5, Vec3::Z, 2., None, s.bodies()).unwrap();
    s.joints.push(Joint::Drive(rotation));
    s.add_spring(base, part, 1.5, 8., 0.).unwrap();
    s.joints.push(Joint::Distance {
        a: base,
        b: part,
        length: 2.,
        mode: Mode::Rod,
    });
    s.joints.push(Joint::Drive(linear));
    s.add_torsion(base, part, Vec3::Z, 3., 0.25, 0.5).unwrap();
    let a = s
        .add_shaft(Shaft {
            torque: 5.,
            ..Shaft::default()
        })
        .unwrap();
    let b = s.add_shaft(Shaft::default()).unwrap();
    assert!(s.set_shaft_name(a, "input") && s.set_shaft_name(b, "output"));
    s.add_shaft_link(Link::Gear { a, b, ratio: 2. }).unwrap();
    let zero = [[0.; 6]; 6];
    s.add_bushing(
        Bushing::new(
            base,
            part,
            Frame::new(Vec3::X, Quat::IDENTITY),
            zero,
            zero,
            s.bodies(),
        )
        .unwrap(),
    )
    .unwrap();

    let csv = include_str!("system-output-mixed.csv");
    assert_eq!(csv.lines().count(), 5);
    for (i, row) in csv.lines().enumerate() {
        if i == 3 {
            s = System::from_checkpoint(&s.checkpoint().unwrap()).unwrap();
            for (j, speed) in [(2, -1.), (0, -2.)] {
                let Joint::Drive(drive) = &mut s.joints[j] else {
                    panic!("lost motor")
                };
                assert!(drive.set_speed(speed));
            }
        }
        if i > 0 {
            s.step(0.125).unwrap();
        }
        let mut db = OutputDatabase::new(OutputFormat::Ascii, OutputMode::Frames, false).unwrap();
        s.write_output(i as i32, &mut db).unwrap();
        let text = String::from_utf8(db.finish().unwrap()).unwrap();
        let mut kinds = Vec::new();
        let mut ids = std::collections::BTreeSet::new();
        let mut fields = Vec::new();
        for line in text.lines().skip(1) {
            if let Some((key, values)) = line.split_once(':') {
                if key.trim() == "SHAFTS 1/2" {
                    assert_eq!(values.trim(), "input output");
                } else {
                    fields.extend(
                        values
                            .split_whitespace()
                            .filter(|v| *v != "|")
                            .map(|v| v.parse::<f64>().unwrap()),
                    );
                }
            } else {
                let (header, _) = line.split_once(" '").unwrap();
                let (kind, id) = header.rsplit_once(' ').unwrap();
                assert!(ids.insert(id.parse::<i32>().unwrap()));
                kinds.push(kind);
            }
        }
        assert_eq!(
            kinds,
            [
                "Body",
                "Body",
                "Body",
                "Body",
                "Shaft",
                "Shaft",
                "Joint",
                "Couple",
                "Body-body load",
                "TSDA",
                "RSDA",
                "Lin motor",
                "Rot motor"
            ]
        );
        assert_eq!(fields.len(), 203);
        assert_eq!(row.split(',').count(), 203);
        // C++ records 17 significant digits. The public ASCII writer emits six.
        for (k, (actual, expected)) in fields.iter().zip(row.split(',')).enumerate() {
            let reference = expected.parse::<f64>().unwrap();
            let half_unit = 5e-6 * 10f64.powf(reference.abs().log10().floor());
            assert!(
                (actual - reference).abs() <= half_unit + 1e-12,
                "mixed frame {i} field {k}: {actual} vs {reference}"
            );
        }
    }
}
