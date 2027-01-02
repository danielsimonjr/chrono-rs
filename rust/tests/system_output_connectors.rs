//! Live connector wrenches and violations from ChSystem::WriteOutput after StateScatterReactions.
use chrono_rs::{
    chrono_io::{
        output::{OutputFormat, OutputMode},
        output_database::OutputDatabase,
    },
    joints::{GearSpec, Joint, LineSegment},
    math::{Frame, Quat, Vec3},
    physics::{Body, Item, System},
    shaft::MotorFunction,
};

fn scene() -> (System, [f64; 14]) {
    let mut s = System::new(Vec3::ZERO);
    for _ in 0..2 {
        s.add_body(Body::new(1., Vec3::ZERO).unwrap());
    }
    let x = [
        -0.5, 0.25, 0., 0.5, 0.5, 0.5, 0.5, 1., -0.25, 0.5, 0.5, -0.5, -0.5, -0.5,
    ];
    s.state_scatter(&x, &[0.; 12], 0.).unwrap();
    (s, x)
}

#[test]
fn connector_reactions_follow_scattered_rows() {
    let (mut s, mut x) = scene();
    let p = Vec3::new(0.25, -0.5, 0.125);
    let end = p + Vec3::Y;
    let slide = Joint::revolute_translational_at(
        0,
        1,
        p,
        Vec3::X,
        end + Vec3::Z * 0.5,
        Vec3::Y,
        Vec3::Z,
        None,
        s.bodies(),
    );
    let ball = Joint::revolute_spherical(0, 1, p, Vec3::X, end, s.bodies());
    s.joints.extend([slide.unwrap(), ball.unwrap()]);
    assert!(s.set_item_name(Item::Joint(0), "slide"));
    assert!(s.set_item_name(Item::Joint(1), "ball"));

    let trace = include_str!("system-output-connectors.csv");
    assert_eq!(trace.lines().count(), 8);
    let mut db = OutputDatabase::new(OutputFormat::Ascii, OutputMode::Frames, false).unwrap();
    for (sample, line) in trace.lines().enumerate() {
        let row: Vec<f64> = line.split(',').map(|v| v.parse().unwrap()).collect();
        assert_eq!(row.len(), 37);
        assert_eq!(row[0], sample as f64);
        if sample == 1 {
            x[8] += 0.125;
            s.state_scatter(&x, &[0.; 12], 0.).unwrap();
        }
        s.state_scatter_reactions(&row[1..7]).unwrap();
        // The slide marker X, Y and Z axes point along world Y, Z and X.
        let world = |i| Vec3::new(row[i + 2], row[i], row[i + 1]);
        for (k, load) in s.link_reaction(0).unwrap().loads.iter().enumerate() {
            assert_eq!(load.force, world(7 + 3 * k));
            assert_eq!(load.torque, world(13 + 3 * k));
        }
        let frame = s.output_components().unwrap();
        assert_eq!(frame.joints.len(), 2);
        for (joint, expected) in frame.joints.iter().zip([&row[7..23], &row[23..]]) {
            let mut actual = Vec::new();
            for v in [joint.force1, joint.force2, joint.torque1, joint.torque2] {
                actual.extend([v.x, v.y, v.z]);
            }
            actual.extend(&joint.violations);
            assert_eq!(actual, expected, "sample {sample} {}", joint.name);
        }
        s.write_output(sample as i32, &mut db).unwrap();
    }
    let text = String::from_utf8(db.finish().unwrap()).unwrap();
    assert_eq!(text.matches("'slide'").count(), 8);
    assert_eq!(text.matches("'ball'").count(), 8);
}

#[test]
fn trajectory_reactions_use_current_marker_axes() {
    let (mut s, mut x) = scene();
    let line = LineSegment {
        a: Vec3::new(-0.25, 0.5, 0.),
        b: Vec3::new(0.75, 0., 0.5),
    };
    let law = MotorFunction::Ramp {
        intercept: 0.8125,
        slope: 1.,
    };
    let path = Joint::trajectory(
        0,
        1,
        Vec3::new(0.25, -0.5, 0.125),
        line,
        law,
        true,
        s.bodies(),
    )
    .unwrap();
    s.joints.push(path);
    assert!(s.set_item_name(Item::Joint(0), "path"));
    let trace = include_str!("system-output-trajectory.csv");
    assert_eq!(trace.lines().count(), 6);
    let mut db = OutputDatabase::new(OutputFormat::Ascii, OutputMode::Frames, false).unwrap();
    for (sample, line) in trace.lines().enumerate() {
        let row: Vec<f64> = line.split(',').map(|v| v.parse().unwrap()).collect();
        assert_eq!(row.len(), 19);
        assert_eq!(row[0], sample as f64);
        if sample == 1 {
            x[8] += 0.125;
        }
        if sample == 4 {
            x[4..7].fill(-0.5);
            x[11..14].fill(0.5);
        }
        s.state_scatter(&x, &[0.; 12], sample as f64 * 0.125)
            .unwrap();
        s.state_scatter_reactions(&row[1..4]).unwrap();
        let frame = s.output_components().unwrap();
        assert_eq!(frame.joints.len(), 1);
        let j = &frame.joints[0];
        let mut actual = Vec::new();
        for v in [j.force1, j.force2, j.torque1, j.torque2] {
            actual.extend([v.x, v.y, v.z]);
        }
        actual.extend(&j.violations);
        assert_eq!(actual, &row[4..], "sample {sample}");
        let loads = s.link_reaction(0).unwrap().loads;
        for (i, (f, t)) in [(j.force1, j.torque1), (j.force2, j.torque2)]
            .into_iter()
            .enumerate()
        {
            let axes = s.bodies()[i].orientation;
            assert_eq!(loads[i].force, axes.rotate(f));
            assert_eq!(loads[i].torque, axes.rotate(t));
        }
        s.write_output(sample as i32, &mut db).unwrap();
    }
    let text = String::from_utf8(db.finish().unwrap()).unwrap();
    assert_eq!(text.matches("'path'").count(), 6);
}

#[test]
fn spherical_reactions_follow_both_markers_across_restart() {
    check_markers(
        "pivot",
        3,
        include_str!("system-output-spherical.csv"),
        |pivot, bodies| Joint::lock_spherical(0, 1, pivot, bodies).unwrap(),
    );
}

#[test]
fn revolute_reactions_follow_both_markers_across_restart() {
    use chrono_rs::math::{Frame, Quat};
    check_markers(
        "hinge",
        5,
        include_str!("system-output-revolute.csv"),
        |pivot, bodies| {
            let frame = Frame::new(pivot, Quat::new(0.5, -0.5, 0.5, 0.5));
            Joint::lock_revolute(0, 1, frame, bodies).unwrap()
        },
    );
}

#[test]
fn weld_reactions_follow_both_markers_across_restart() {
    check_markers(
        "weld",
        6,
        include_str!("system-output-weld.csv"),
        |pivot, bodies| Joint::weld_at(0, 1, pivot, bodies).unwrap(),
    );
}

#[test]
fn universal_reactions_follow_both_markers_across_restart() {
    use chrono_rs::math::{Frame, Quat};
    check_markers(
        "cardan",
        4,
        include_str!("system-output-universal.csv"),
        |pivot, bodies| {
            let mut frame = Frame {
                position: pivot,
                rotation: Quat::new(0., 0., 0., 0.),
            };
            assert!(Joint::universal_frame(0, 1, frame, bodies).is_none());
            frame.rotation = Quat::new(1., -1., 1., 1.);
            assert!(Joint::universal_frame(0, 0, frame, bodies).is_none());
            Joint::universal_frame(0, 1, frame, bodies).unwrap()
        },
    );
}

#[test]
fn actuator_output_follows_the_changing_line_of_action() {
    check_markers(
        "actuator",
        1,
        include_str!("system-output-actuator.csv"),
        |_, bodies| {
            Joint::lin_actuator(
                0,
                1,
                Vec3::new(0.25, -0.5, 1.625),
                Vec3::new(0.25, -0.125, 1.625),
                MotorFunction::Ramp {
                    intercept: 0.25,
                    slope: 0.5,
                },
                0.125,
                bodies,
            )
            .unwrap()
        },
    );
}

#[test]
fn free_slider_gives_the_same_output_for_marker_and_mass_center_rows() {
    check_markers(
        "slider",
        5,
        include_str!("system-output-slider.csv"),
        |pivot, bodies| Joint::prismatic(0, 1, pivot, Vec3::X, bodies).unwrap(),
    );
}

#[test]
fn screw_output_includes_the_thread_couple() {
    let table = include_str!("system-output-screw.csv");
    assert_eq!(table.lines().count(), 50);
    for (hand, lead) in [std::f64::consts::FRAC_PI_4, -std::f64::consts::FRAC_PI_4]
        .into_iter()
        .enumerate()
    {
        let (mut system, mut x) = scene();
        let pivot = Vec3::new(0.25, -0.5, 0.125);
        system
            .joints
            .push(Joint::screw(0, 1, pivot, Vec3::X, lead, system.bodies()).unwrap());
        let mut db = OutputDatabase::new(OutputFormat::Ascii, OutputMode::Frames, false).unwrap();
        for (sample, line) in table.lines().skip(hand * 25).take(25).enumerate() {
            let row: Vec<f64> = line.split(',').map(|v| v.parse().unwrap()).collect();
            assert_eq!(row.len(), 24);
            assert_eq!(row[..2], [sample as f64, lead]);
            if sample == 1 {
                x[8] += 0.125;
            }
            if sample == 6 {
                x[3..7].copy_from_slice(&[0.5, -0.5, -0.5, -0.5]);
                x[10..14].copy_from_slice(&[0., 0., -1., 0.]);
            }
            if sample >= 13 {
                // Nut orientations for the four tilted marker pairs in the C++ driver.
                let tilted = [
                    [-0.5, -0.5, -0.5, -0.5],
                    [-0.5, -0.5, 0.5, -0.5],
                    [-0.8, -0.4, -0.4, -0.2],
                    [0.8, -0.4, -0.4, -0.2],
                ];
                x[10..14].copy_from_slice(&tilted[(sample - 13) / 3]);
            }
            system
                .state_scatter(&x, &[0.; 12], sample as f64 * 0.125)
                .unwrap();
            if sample == 6 || sample == 16 {
                system = System::from_checkpoint(&system.checkpoint().unwrap()).unwrap();
            }
            system.state_scatter_reactions(&row[2..7]).unwrap();
            let frame = system.output_components().unwrap();
            let j = &frame.joints[0];
            let mut actual = Vec::new();
            for v in [j.force1, j.force2, j.torque1, j.torque2] {
                actual.extend([v.x, v.y, v.z]);
            }
            actual.extend(&j.violations);
            assert_eq!(actual.len(), 17);
            for (k, (a, b)) in actual.iter().zip(&row[7..]).enumerate() {
                assert!(
                    (a - b).abs() < 1e-13,
                    "lead {lead} sample {sample} field {k}: {a} vs {b}"
                );
            }
            system.write_output(sample as i32, &mut db).unwrap();
        }
    }
}

#[test]
fn solved_screw_load_couples_translation_to_twist() {
    let mut s = System::new(Vec3::ZERO);
    let mut guide = Body::new(1., Vec3::ZERO).unwrap();
    guide.fixed = true;
    let mut nut = Body::new(1., Vec3::ZERO).unwrap();
    nut.velocity = Vec3::Z * (65. / 64.);
    s.add_body(guide);
    s.add_body(nut);
    s.joints.push(
        Joint::screw(
            0,
            1,
            Vec3::ZERO,
            Vec3::Z,
            std::f64::consts::FRAC_PI_4,
            s.bodies(),
        )
        .unwrap(),
    );
    assert_eq!(s.output_components().unwrap().joints[0].force1, Vec3::ZERO);
    // m = I = 1 and pitch = 1/8. The impulse is -(65/64)/(1+1/64) = -1 N s.
    s.step(1. / 64.).unwrap();
    let frame = s.output_components().unwrap();
    let j = &frame.joints[0];
    for (v, z) in [
        (j.force1, -64.),
        (j.force2, 64.),
        (j.torque1, 8.),
        (j.torque2, -8.),
    ] {
        assert!((v - Vec3::Z * z).norm() < 1e-11);
    }
}

#[test]
fn nearly_opposed_screw_axes_keep_the_compact_loads() {
    let mut s = System::new(Vec3::ZERO);
    for _ in 0..2 {
        s.add_body(Body::new(1., Vec3::ZERO).unwrap());
    }
    s.joints
        .push(Joint::screw(0, 1, Vec3::ZERO, Vec3::Z, 0.5, s.bodies()).unwrap());
    // A half turn about X. The twist stays defined, but it is too small to recover the axial couple.
    let mut x = [0.; 14];
    x[3] = 1.;
    x[10] = 1e-9;
    x[11] = 1.;
    s.state_scatter(&x, &[0.; 12], 0.).unwrap();
    s.state_scatter_reactions(&[1., 2., 0.25, 0.5, 0.]).unwrap();
    let frame = s.output_components().unwrap();
    let j = &frame.joints[0];
    // The half turn reverses Y and Z of the nut.
    let world = |v: Vec3| Vec3::new(v.x, -v.y, -v.z);
    assert!((world(j.force1) + j.force2).norm() < 1e-8);
    assert!((world(j.torque1) + j.torque2).norm() < 1e-8);
    assert!((j.force2.norm() - 5f64.sqrt()).abs() < 1e-8);
    assert!(j.torque2.norm() < 2., "{:?}", j.torque2);
}

#[test]
fn guide_gaps_do_not_depend_on_the_distance_from_the_origin() {
    let gaps = |origin: Vec3, kind: usize| {
        let mut s = System::new(Vec3::ZERO);
        for _ in 0..2 {
            s.add_body(Body::new(1., origin).unwrap());
        }
        s.joints.push(
            match kind {
                0 => Joint::point_line(0, 1, origin, Vec3::Y, s.bodies()),
                1 => Joint::cylindrical(0, 1, origin, Vec3::Y, s.bodies()),
                _ => Joint::screw(0, 1, origin, Vec3::Y, 0.5, s.bodies()),
            }
            .unwrap(),
        );
        let turn = Frame::from_angle_axis(origin, -0.61, Vec3::X).unwrap();
        let q = turn.rotation;
        let moved = origin + Vec3::new(0.25, -0.5, 0.125);
        let mut x = [0.; 14];
        for (k, p) in [origin, moved].into_iter().enumerate() {
            x[7 * k..7 * k + 7].copy_from_slice(&[p.x, p.y, p.z, q.w, q.x, q.y, q.z]);
        }
        s.state_scatter(&x, &[0.; 12], 0.).unwrap();
        s.output_components().unwrap().joints[0].violations.clone()
    };
    for kind in 0..3 {
        let near = gaps(Vec3::ZERO, kind);
        let far = gaps(Vec3::new(1e15, -1e15, 1e15), kind);
        assert!(near.iter().any(|gap| gap.abs() > 0.1));
        assert_eq!(near.len(), far.len());
        for (a, b) in near.iter().zip(&far) {
            assert!((a - b).abs() < 1e-12, "joint {kind}: {near:?} and {far:?}");
        }
    }
}

#[test]
fn solved_slider_reports_loads_at_the_two_updated_anchors() {
    let mut s = System::new(Vec3::ZERO);
    let mut a = Body::new(1., Vec3::ZERO).unwrap();
    a.fixed = true;
    a.orientation = Quat::new(0.5, 0.5, 0.5, 0.5);
    let mut b = Body::new(2., Vec3::Z).unwrap();
    b.velocity = Vec3::X + Vec3::Y;
    s.add_body(a);
    s.add_body(b);
    s.joints
        .push(Joint::prismatic(0, 1, Vec3::ZERO, Vec3::X, s.bodies()).unwrap());
    assert_eq!(s.output_components().unwrap().joints[0].force1, Vec3::ZERO);
    s.step(0.125).unwrap();
    let output = s.output_components().unwrap();
    let j = &output.joints[0];
    // Cancelling 1 m/s of transverse speed needs 16 N. The 1 m mass
    // offset gives a 16 Nm couple and the 1/8 m of travel adds 2 Nm.
    assert_eq!(j.force1, -16. * Vec3::X);
    assert_eq!(j.force2, 16. * Vec3::X);
    assert_eq!(j.torque1, 16. * Vec3::Z);
    assert_eq!(j.torque2, Vec3::new(0., 2., -16.));
    assert_eq!(j.violations, vec![0.; 5]);
}

#[test]
fn prismatic_output_transports_both_stop_loads_to_the_guide() {
    check_markers(
        "prismatic",
        7,
        include_str!("system-output-prismatic.csv"),
        |pivot, bodies| Joint::prismatic(0, 1, pivot, Vec3::X, bodies).unwrap(),
    );
}

#[test]
fn clearance_output_reports_the_stop_load_and_only_the_two_mask_gaps() {
    check_markers(
        "clearance",
        3,
        include_str!("system-output-clearance.csv"),
        |pivot, bodies| {
            Joint::clearance(
                0,
                1,
                Frame::new(pivot, Quat::IDENTITY),
                Frame::new(Vec3::new(0.125, -0.5, -0.25), Quat::IDENTITY),
                0.125,
                bodies,
            )
            .unwrap()
        },
    );
}

#[test]
fn gear_output_uses_both_contact_markers() {
    check_markers(
        "gear",
        1,
        include_str!("system-output-gear.csv"),
        |_, bodies| {
            Joint::lock_gear(
                0,
                1,
                Frame::new(bodies[0].position, Quat::IDENTITY),
                Frame::new(bodies[1].position, Quat::IDENTITY),
                GearSpec {
                    ratio: 0.5,
                    pressure_angle: 0.2,
                    helix_angle: -0.15,
                    phase: 0.3,
                    enforce_phase: true,
                    ..GearSpec::default()
                },
                bodies,
            )
            .unwrap()
        },
    );
}

#[test]
fn pulley_output_uses_the_two_upper_tangent_frames() {
    check_markers(
        "pulley",
        1,
        include_str!("system-output-pulley.csv"),
        |_, bodies| {
            Joint::pulley(
                0,
                1,
                Vec3::new(-0.5, 0.375, 0.),
                Vec3::new(1., 1., 1.),
                Vec3::new(1.125, -0.25, 0.5),
                Vec3::new(1., 1., 1.),
                0.375,
                0.25,
                bodies,
            )
            .unwrap()
        },
    );
}

#[test]
fn spline_output_uses_the_nearest_point_and_transverse_axes() {
    check_markers(
        "spline",
        2,
        include_str!("system-output-spline.csv"),
        |pivot, bodies| {
            Joint::point_spline(
                0,
                1,
                pivot,
                LineSegment {
                    a: Vec3::new(-2., 0.5, 0.),
                    b: Vec3::new(2., 0.5, 0.),
                },
                1e-6,
                bodies,
            )
            .unwrap()
        },
    );
}

fn check_markers(
    name: &str,
    rows: usize,
    trace: &str,
    install: impl FnOnce(Vec3, &[Body]) -> Joint,
) {
    let (mut s, mut x) = scene();
    let pivot = Vec3::new(0.25, -0.5, 0.125);
    s.joints.push(install(pivot, s.bodies()));
    if name == "prismatic" {
        assert!(s.set_prismatic_limits(0, Some(-0.25), Some(0.125)));
    }
    assert!(s.set_item_name(Item::Joint(0), name));
    assert_eq!(trace.lines().count(), 2 * rows + 3);
    let mut db = OutputDatabase::new(OutputFormat::Ascii, OutputMode::Frames, false).unwrap();
    for (sample, line) in trace.lines().enumerate() {
        let row: Vec<f64> = line.split(',').map(|v| v.parse().unwrap()).collect();
        let gaps = match name {
            "prismatic" => 5,
            "clearance" => 2,
            _ => rows,
        };
        let inputs = if name == "slider" { 2 * rows } else { rows };
        assert_eq!(row.len(), 13 + inputs + gaps);
        assert_eq!(row[0], sample as f64);
        if sample == 1 {
            x[8] += 0.125;
        }
        if sample == rows + 1 {
            x[3..7].copy_from_slice(&[0.5, -0.5, -0.5, -0.5]);
            x[10..14].copy_from_slice(&[0.5, 0.5, 0.5, 0.5]);
        }
        s.state_scatter(&x, &[0.; 12], sample as f64 * 0.125)
            .unwrap();
        // Once both bodies have turned, the two original local
        // orientations cannot be recovered from the current poses.
        if sample == rows + 2 {
            let saved = s.checkpoint().unwrap();
            s = System::from_checkpoint(&saved).unwrap();
            assert_eq!(s.checkpoint().unwrap(), saved);
            // Joint output names are application metadata outside this checkpoint.
            assert!(s.set_item_name(Item::Joint(0), name));
        }
        // ChLinkUniversal's point rows use B minus A. The Rust solver
        // stores A minus B and uses the same sign as C++ for the dot row.
        let mut lambda = row[1..=rows].to_vec();
        if name == "cardan" {
            for l in &mut lambda[..3] {
                *l = -*l;
            }
        }
        if name == "slider" {
            // First apply the equivalent C++ body loads in the five
            // mass-center rows. Then repeat with ChLinkLock multipliers.
            assert!(s.set_max_penetration_recovery_speed(None));
            s.state_scatter_reactions(&row[6..11]).unwrap();
            let reduced = s.output_components().unwrap();
            let r = &reduced.joints[0];
            let mut values = Vec::new();
            for v in [r.force1, r.force2, r.torque1, r.torque2] {
                values.extend([v.x, v.y, v.z]);
            }
            values.extend(&r.violations);
            assert_eq!(values, row[11..], "compact sample {sample}");
            assert!(s.set_max_penetration_recovery_speed(Some(0.6)));
        }
        s.state_scatter_reactions(&lambda).unwrap();
        let frame = s.output_components().unwrap();
        let j = &frame.joints[0];
        // Dropping the inactive stop must retain the load of the active one
        // even though the remaining upper multiplier now occupies slot 5.
        if name == "prismatic" && (lambda[5] == 1. || lambda[6] == 1.) {
            let lower = lambda[5] == 1.;
            assert!(s.set_prismatic_limits(0, lower.then_some(-0.25), (!lower).then_some(0.125)));
            lambda.remove(if lower { 6 } else { 5 });
            s.state_scatter_reactions(&lambda).unwrap();
            let single = s.output_components().unwrap();
            let k = &single.joints[0];
            assert_eq!(
                [j.force1, j.force2, j.torque1, j.torque2],
                [k.force1, k.force2, k.torque1, k.torque2]
            );
            assert_eq!(j.violations, k.violations);
            assert!(s.set_prismatic_limits(0, Some(-0.25), Some(0.125)));
        }
        let mut actual = Vec::new();
        for v in [j.force1, j.force2, j.torque1, j.torque2] {
            actual.extend([v.x, v.y, v.z]);
        }
        actual.extend(&j.violations);
        let expected = &row[inputs + 1..];
        if matches!(
            name,
            "actuator" | "spline" | "pulley" | "gear" | "clearance"
        ) {
            // C++ converts the moving marker basis through a quaternion.
            assert_eq!(actual.len(), expected.len());
            for (k, (x, y)) in actual.iter().zip(expected).enumerate() {
                assert!(
                    (x - y).abs() < 1e-13,
                    "{name} sample {sample} field {k}: {x} vs {y}"
                );
            }
        } else {
            assert_eq!(actual, expected, "sample {sample}");
        }
        s.write_output(sample as i32, &mut db).unwrap();
    }
    let text = String::from_utf8(db.finish().unwrap()).unwrap();
    assert_eq!(text.matches(&format!("'{name}'")).count(), 2 * rows + 3);
}

#[test]
fn legacy_spherical_checkpoint_keeps_body_a_axes() {
    use chrono_rs::{joints::Rotation, math::Quat};

    // Both bodies have turned. Old records contain no marker A and cannot
    // reconstruct its initial world orientation from the current pose.
    let (mut s, _) = scene();
    let joint = Joint::Anchored {
        a: 0,
        b: 1,
        local_a: Vec3::X,
        local_b: Vec3::Y,
        rotation: Rotation::LockSpherical {
            marker_a: Quat::IDENTITY,
            marker_b: Quat::new(0.5, -0.5, 0.5, 0.5),
        },
    };
    s.joints.push(joint);
    let saved = s.checkpoint().unwrap();

    // Legacy wire format: Anchored, two body indices, two local points,
    // spherical subtag 6, then only the quaternion for marker B.
    let mut legacy = vec![1u8];
    legacy.extend(0u32.to_le_bytes());
    legacy.extend(1u32.to_le_bytes());
    legacy.extend(
        [1f64, 0., 0., 0., 1., 0.]
            .into_iter()
            .flat_map(f64::to_le_bytes),
    );
    legacy.push(6);
    legacy.extend([0.5, -0.5, 0.5, 0.5].into_iter().flat_map(f64::to_le_bytes));
    assert!(saved.windows(legacy.len()).any(|record| record == legacy));
    let restored = System::from_checkpoint(&saved).unwrap();
    assert_eq!(restored.joints, [joint]);
    assert_eq!(restored.checkpoint().unwrap(), saved);
}

#[test]
fn legacy_moving_markers_preserve_their_checkpoint_layout() {
    let mut s = System::new(Vec3::ZERO);
    for _ in 0..2 {
        s.add_body(Body::new(1., Vec3::ZERO).unwrap());
    }
    let law = MotorFunction::Ramp {
        intercept: 1.,
        slope: 0.,
    };
    let line = LineSegment {
        a: Vec3::ZERO,
        b: Vec3::X,
    };
    s.joints
        .push(Joint::lin_actuator(0, 1, Vec3::Y, Vec3::ZERO, law, 0.1, s.bodies()).unwrap());
    s.joints
        .push(Joint::point_spline(0, 1, Vec3::Y, line, 1e-6, s.bodies()).unwrap());
    // With body A initially unrotated the stored first marker is the
    // identity, also the convention for records written before tags 6 and 7.
    let saved = s.checkpoint().unwrap();
    let mut prefix = vec![12u8];
    prefix.extend(0u32.to_le_bytes());
    prefix.extend(1u32.to_le_bytes());
    prefix.extend(
        [0f64, 1., 0., 0., 0., 0.]
            .into_iter()
            .flat_map(f64::to_le_bytes),
    );
    for (mask, tag) in [(1, 0), (6, 2)] {
        let mut record = prefix.clone();
        record.extend([mask, tag]);
        assert!(saved.windows(record.len()).any(|x| x == record));
    }
    let restored = System::from_checkpoint(&saved).unwrap();
    assert_eq!(restored.joints, s.joints);
    assert_eq!(restored.checkpoint().unwrap(), saved);
}

#[test]
fn slide_modes_report_moving_and_guide_wrenches() {
    let pivot = Vec3::new(0.25, -0.5, 0.125);
    let mut trace = include_str!("system-output-slide.csv").lines();
    for (kind, n) in [2, 1, 4, 3, 4, 4].into_iter().enumerate() {
        let (mut s, mut x) = scene();
        if kind == 5 {
            let mut mount = x;
            mount[10..14].copy_from_slice(&[0.5, 0.5, 0.5, -0.5]);
            s.state_scatter(&mount, &[0.; 12], 0.).unwrap();
        }
        // Body A maps its X to world Y and its Z to world X.
        let joint = match kind {
            0 => Joint::point_line(0, 1, pivot, Vec3::Y, s.bodies()),
            1 => Joint::point_plane(0, 1, pivot, Vec3::X, s.bodies()),
            2 => Joint::cylindrical(0, 1, pivot, Vec3::X, s.bodies()),
            3 => Joint::planar(0, 1, pivot, Vec3::X, s.bodies()),
            _ => Joint::revolute_prismatic(
                0,
                1,
                Vec3::new(1.25, -0.25, 0.5),
                Vec3::Y,
                Vec3::X,
                s.bodies(),
            ),
        }
        .unwrap();
        s.joints.push(joint);
        let mut db = OutputDatabase::new(OutputFormat::Ascii, OutputMode::Frames, false).unwrap();
        let last = if kind < 2 { 2 } else { 4 } * (n + 1);
        for sample in 0..=last {
            let row: Vec<f64> = trace
                .next()
                .unwrap()
                .split(',')
                .map(|v| v.parse().unwrap())
                .collect();
            assert_eq!(row.len(), 23);
            assert_eq!(row[..3], [kind as f64, sample as f64, n as f64]);
            if sample == 1 {
                x[8] += 0.125;
            }
            if sample == n + 1 {
                x[3..7].copy_from_slice(&[0.5, -0.5, -0.5, -0.5]);
                x[10..14].copy_from_slice(&[0., 0., -1., 0.]);
            }
            if sample == 2 * n + 2 {
                x[10..14].copy_from_slice(&[0.5; 4]);
            }
            if sample == 3 * n + 3 {
                x[10..14].copy_from_slice(&[0.5, -0.5, 0.5, 0.5]);
            }
            if sample == 4 * n + 4 {
                x[10..14].copy_from_slice(&[0., 1., 0., 0.]);
            }
            s.state_scatter(&x, &[0.; 12], sample as f64 * 0.125)
                .unwrap();
            if sample == n + 1 || sample == 3 * n + 3 {
                let saved = s.checkpoint().unwrap();
                s = System::from_checkpoint(&saved).unwrap();
                assert_eq!(s.joints[0], joint);
                assert_eq!(s.checkpoint().unwrap(), saved);
            }
            s.state_scatter_reactions(&row[3..3 + n]).unwrap();
            let frame = s.output_components().unwrap();
            let j = &frame.joints[0];
            let mut actual = Vec::new();
            for v in [j.force1, j.force2, j.torque1, j.torque2] {
                actual.extend([v.x, v.y, v.z]);
            }
            actual.extend(&j.violations);
            assert_eq!(actual, row[7..19 + n], "mode {kind} sample {sample}");
            s.write_output(sample as i32, &mut db).unwrap();
        }
    }
    assert!(trace.next().is_none());
}

#[test]
fn rotating_point_line_reports_the_solved_force_across_the_basis_switch() {
    let mut system = System::new(Vec3::ZERO);
    let x: f64 = 0.799;
    let axis = Vec3::new(x, 0., (1. - x * x).sqrt());
    let mut guide = Body::new(1., Vec3::ZERO).unwrap();
    guide.angular_velocity = Vec3::Y;
    let mut moving = Body::new(2., Vec3::ZERO).unwrap();
    moving.angular_velocity = guide.angular_velocity;
    moving.velocity = Vec3::Y;
    system.add_body(guide);
    system.add_body(moving);
    let joint = Joint::point_line(0, 1, Vec3::ZERO, axis, system.bodies()).unwrap();
    let Joint::Slide {
        axis_a,
        marker_b: Some(marker),
        ..
    } = joint
    else {
        unreachable!()
    };
    system.joints.push(joint);

    let dt = 0.01;
    system.step(dt).unwrap();
    let guide = system.body(0).unwrap();
    assert!(axis.x < 0.8 && guide.orientation.rotate(axis_a).x > 0.8);
    let moving = system.body(1).unwrap();
    let expected = 2. * (moving.velocity - Vec3::Y) / dt;
    assert!(expected.norm() > 1.);
    let output = system.output_components().unwrap();
    let reported = (moving.orientation * marker).rotate(output.joints[0].force1);
    assert!(
        (reported - expected).norm() < 1e-9,
        "reported {reported:?}, solved {expected:?}"
    );
}

#[test]
fn unmounted_slide_retains_legacy_tag_and_solver_gaps() {
    let mut s = System::new(Vec3::ZERO);
    for _ in 0..2 {
        s.add_body(Body::new(1., Vec3::ZERO).unwrap());
    }
    s.joints.push(Joint::Slide {
        a: 0,
        b: 1,
        local_a: Vec3::ZERO,
        local_b: Vec3::Y,
        axis_a: Vec3::Z,
        axis_b: None,
        plane: false,
        marker_b: None,
    });
    let bytes = s.checkpoint().unwrap();
    let mut entry = vec![5];
    entry.extend(0u32.to_le_bytes());
    entry.extend(1u32.to_le_bytes());
    for v in [Vec3::ZERO, Vec3::Y, Vec3::Z] {
        for x in [v.x, v.y, v.z] {
            entry.extend(x.to_le_bytes());
        }
    }
    entry.extend([0, 0]);
    assert!(bytes.windows(entry.len()).any(|block| block == entry));
    let restored = System::from_checkpoint(&bytes).unwrap();
    assert_eq!(restored.checkpoint().unwrap(), bytes);
    assert_eq!(restored.joints, s.joints);
    assert_eq!(
        restored.output_components().unwrap().joints[0].violations,
        [1., 0.]
    );
}

// The two C++ mounts in the last 22 records cannot be distinguished by
// the old tag 9. Hold both current poses and the solver load fixed.
#[test]
fn revolute_prismatic_twist_is_absent_from_legacy_records() {
    let mut legacy = None;
    for (mount, expected_y) in [([0.5, -0.5, -0.5, -0.5], 1.), ([0.5, 0.5, 0.5, -0.5], -1.)] {
        let (mut s, mut x) = scene();
        let mut initial = x;
        initial[10..14].copy_from_slice(&mount);
        s.state_scatter(&initial, &[0.; 12], 0.).unwrap();
        let pivot = Vec3::new(1.25, -0.25, 0.5);
        s.joints
            .push(Joint::revolute_prismatic(0, 1, pivot, Vec3::Y, Vec3::X, s.bodies()).unwrap());
        x[8] += 0.125;
        s.state_scatter(&x, &[0.; 12], 0.).unwrap();
        let mut mounted = System::from_checkpoint(&s.checkpoint().unwrap()).unwrap();
        let lambda = [-1., 0., 0., 0.];
        mounted.state_scatter_reactions(&lambda).unwrap();
        let frame = mounted.output_components().unwrap();
        assert_eq!(frame.joints[0].force1.y, expected_y);
        assert_eq!(frame.joints[0].force2.y, -1.);

        let Joint::RevolutePrismatic { marker_b, .. } = &mut s.joints[0] else {
            unreachable!()
        };
        *marker_b = None;
        let bytes = s.checkpoint().unwrap();
        // Body ids and all five vectors have exactly the original layout.
        let mut entry = vec![9];
        entry.extend(0u32.to_le_bytes());
        entry.extend(1u32.to_le_bytes());
        for v in [
            Vec3::new(-0.5, 0.5, 1.75),
            Vec3::Y * 0.25,
            Vec3::X,
            Vec3::Z,
            Vec3::Y,
        ] {
            for x in [v.x, v.y, v.z] {
                entry.extend(x.to_le_bytes());
            }
        }
        assert!(bytes.windows(entry.len()).any(|block| block == entry));
        assert_eq!(&bytes, legacy.get_or_insert_with(|| bytes.clone()));
        let mut restored = System::from_checkpoint(&bytes).unwrap();
        assert_eq!(restored.checkpoint().unwrap(), bytes);
        restored.state_scatter_reactions(&lambda).unwrap();
        let frame = restored.output_components().unwrap();
        assert_eq!(frame.joints[0].force1, Vec3::ZERO);
        assert_eq!(frame.joints[0].violations, [0.; 4]);
    }
}

#[test]
fn compact_anchors_report_world_loads_after_scatter() {
    let pivot = Vec3::new(0.25, -0.5, 0.125);
    let mut trace = include_str!("system-output-compact.csv").lines();
    for (kind, n) in [3, 5, 4].into_iter().enumerate() {
        let (mut s, mut x) = scene();
        let joint = match kind {
            0 => Joint::spherical(0, 1, pivot, s.bodies()),
            1 => Joint::revolute(0, 1, pivot, Vec3::Z, s.bodies()),
            _ => Joint::universal(0, 1, pivot, Vec3::X, Vec3::Y, s.bodies()),
        };
        s.joints.push(joint.unwrap());
        let mut db = OutputDatabase::new(OutputFormat::Ascii, OutputMode::Frames, false).unwrap();
        let samples = [11, 27, 8][kind];
        for sample in 0..samples {
            let row: Vec<f64> = trace
                .next()
                .unwrap()
                .split(',')
                .map(|v| v.parse().unwrap())
                .collect();
            assert_eq!(row.len(), 25);
            assert_eq!(row[..3], [kind as f64, sample as f64, n as f64]);
            if sample == 1 {
                x = [
                    0.125, -1.25, 0.875, -0.5, 0.5, 0.5, 0.5, 0.625, 0.25, 0.375, 1., 0., 0., 0.,
                ];
            }
            if sample == n + 2 {
                x[8] += 0.125;
            } else if sample == n + 4 {
                x[7..10].copy_from_slice(&[0.875, 0.125, 0.75]);
            } else if sample == n + 5 {
                x[7..10].copy_from_slice(&[0.375, 0.375, 0.]);
            } else if sample == n + 6 {
                x[7..10].copy_from_slice(&[0.625, 0.25, 0.75]);
            }
            if kind == 1 {
                match sample {
                    13 => x[10..].copy_from_slice(&[0.5, 0.5, 0.5, 0.5]),
                    17 | 26 => x[10..].copy_from_slice(&[0.5, -0.5, -0.5, -0.5]),
                    21 => {
                        x[3..7].copy_from_slice(&[0.5, 0.5, 0.5, 0.5]);
                        x[10..].copy_from_slice(&[0.8, 0., 0.6, 0.]);
                    }
                    25 => x[10..].copy_from_slice(&[-0.5, -0.5, -0.5, 0.5]),
                    _ => {}
                }
            }
            s.state_scatter(&x, &[0.; 12], sample as f64 * 0.125)
                .unwrap();
            if sample == 1 || (kind == 1 && sample == 21) {
                s = System::from_checkpoint(&s.checkpoint().unwrap()).unwrap();
            }
            s.state_scatter_reactions(&row[3..3 + n]).unwrap();
            let frame = s.output_components().unwrap();
            let j = &frame.joints[0];
            let mut actual = Vec::new();
            for v in [j.force1, j.force2, j.torque1, j.torque2] {
                actual.extend([v.x, v.y, v.z]);
            }
            actual.extend(&j.violations);
            assert_eq!(actual.len(), 12 + n);
            for (i, (&value, &expected)) in actual.iter().zip(&row[8..]).enumerate() {
                let tolerance = if kind == 1 && (21..=24).contains(&sample) {
                    1e-13
                } else {
                    0.
                };
                assert!(
                    (value - expected).abs() <= tolerance,
                    "mode {kind} sample {sample} field {i}: {value} vs {expected}"
                );
            }
            if kind == 1 && sample == 13 {
                // The recovered torque is for output only. The solver still
                // applies the two transverse rows, without a world X couple.
                let mut residual = [0.; 12];
                s.load_residual_cql(&mut residual, &row[3..3 + n], 1.)
                    .unwrap();
                let local = Vec3::new(residual[9], residual[10], residual[11]);
                assert_eq!(s.bodies()[1].orientation.rotate(local).x, 0.);
                assert_eq!(j.torque2.x, 0.25);
            }
            if kind < 2 && sample == n + 2 {
                // The compact solver still applies the force at B's anchor.
                // Its moment about B's mass center excludes the output lever.
                let mut residual = [0.; 12];
                s.load_residual_cql(&mut residual, &row[3..3 + n], 1.)
                    .unwrap();
                assert_eq!(residual[9..], [0.75, -0.375, 0.]);
                assert_eq!(j.torque2, Vec3::X * 0.125);
            }
            s.write_output(sample as i32, &mut db).unwrap();
        }
    }
    assert!(trace.next().is_none());
}

#[test]
fn legacy_locked_angular_rows_give_the_world_couple_on_b() {
    use chrono_rs::joints::Rotation;
    let (mut s, _) = scene();
    let mut joint = Joint::weld(0, 1, s.bodies()).unwrap();
    let Joint::Anchored { rotation, .. } = &mut joint else {
        unreachable!()
    };
    *rotation = Rotation::Locked(Quat::new(-0.5, -0.5, -0.5, -0.5));
    s.joints.push(joint);
    let mut restored = System::from_checkpoint(&s.checkpoint().unwrap()).unwrap();
    restored
        .state_scatter_reactions(&[1., 2., 3., 4., 5., 6.])
        .unwrap();
    let frame = restored.output_components().unwrap();
    let j = &frame.joints[0];
    assert_eq!(j.force1, Vec3::new(1., 2., 3.));
    assert_eq!(j.torque2, Vec3::new(4., 5., 6.));
    assert_eq!(j.force2, -j.force1);
    assert_eq!(j.torque1, -j.torque2);
}

#[test]
fn solved_compact_ball_reports_anchor_impulse_per_step() {
    let mut s = System::new(Vec3::ZERO);
    let mut fixed = Body::new(1., Vec3::ZERO).unwrap();
    fixed.fixed = true;
    let mut ball = Body::new(1., Vec3::ZERO).unwrap();
    ball.velocity = Vec3::Y;
    s.add_body(fixed);
    s.add_body(ball);
    s.joints
        .push(Joint::spherical(0, 1, Vec3::ZERO, s.bodies()).unwrap());
    s.step(1. / 64.).unwrap();
    let frame = s.output_components().unwrap();
    let joint = &frame.joints[0];
    assert_eq!(joint.force1, Vec3::Y * 64.);
    assert_eq!(joint.force2, -joint.force1);
}
