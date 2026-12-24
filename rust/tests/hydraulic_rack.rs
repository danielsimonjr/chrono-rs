//! Hydraulic slide with a fixed guide, yawing guide or misaligned start.
use chrono_rs::{
    hydraulic::{Actuator, State},
    joints::Joint,
    math::{Frame, Quat, Vec3},
    physics::{Body, HydraulicMarkers, System},
};

const DT: f64 = 1. / 8192.;
const ANCHOR: Vec3 = Vec3::new(0.375, 0.125, 0.25);

fn rack(scene: usize) -> (System, HydraulicMarkers) {
    let mut world = System::new(-Vec3::Z * 9.8);
    let mut ground = Body::new(1., Vec3::ZERO).unwrap();
    ground.fixed = true;
    world.add_body(ground);
    let mut guide = Body::new(180., Vec3::X * 0.25).unwrap();
    let pivot = matches!(scene, 1 | 3);
    guide.fixed = !pivot;
    guide.inertia = Vec3::new(4., 12., 14.);

    let mut rack = Body::new(24., Vec3::new(0.375, 0.25, 0.125)).unwrap();
    rack.inertia = Vec3::new(0.25, 0.5, 1.);
    let (axis, rotation) = if scene == 3 {
        guide.orientation = Quat::new(0.5, -0.5, 0.5, 0.5);
        rack.orientation = Quat::new(0.5, 0.5, 0.5, 0.5);
        (Vec3::new(0., -0.96, 0.28), Quat::new(0.8, 0.6, 0., 0.))
    } else {
        (
            -Vec3::Y,
            Quat::from_axis_angle(Vec3::X, std::f64::consts::FRAC_PI_2),
        )
    };
    world.add_body(guide);
    world.add_body(rack);
    world
        .joints
        .push(Joint::prismatic(1, 2, ANCHOR, axis, world.bodies()).unwrap());
    let mut frames = vec![Frame {
        position: ANCHOR,
        rotation,
    }];
    if pivot {
        world
            .joints
            .push(Joint::revolute(0, 1, Vec3::ZERO, Vec3::Z, world.bodies()).unwrap());
        frames.push(Frame::IDENTITY);
    }
    world
        .add_hydraulic(
            0,
            2,
            Vec3::new(0.5, -0.5, 0.),
            Vec3::new(-0.125, 0., 0.125),
            Actuator::default(),
            State::default(),
        )
        .unwrap();
    let markers = world.hydraulic_markers(&frames).unwrap();
    if scene == 2 {
        let slider = world.body_mut(2).unwrap();
        slider.position += Vec3::new(1. / 4096., 0., -1. / 8192.);
        slider.orientation = Quat::from_axis_angle(Vec3::Y, 1. / 2048.);
    }
    (world, markers)
}

fn xyz(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

fn sample(w: &System) -> Vec<f64> {
    let (valve, _, _, _) = w.hydraulic_state(0).unwrap();
    let ram = w.hydraulic_wrench(0).unwrap();
    let mut values = vec![
        valve.spool,
        valve.pressure[0],
        valve.pressure[1],
        ram.axial_force,
        ram.stroke,
    ];
    for id in [1, 2] {
        let b = w.body(id).unwrap();
        let q = b.orientation;
        values.extend(xyz(b.position));
        values.extend([q.w, q.x, q.y, q.z]);
        values.extend(xyz(b.velocity));
        values.extend(xyz(b.angular_velocity));
    }
    for id in 0..w.joints.len() {
        let output = w.hydraulic_joint_reaction(id).unwrap();
        values.extend(xyz(output.force));
        values.extend(xyz(output.torque));
    }
    if w.joints.len() == 1 {
        values.extend([0.; 6]);
    }
    values
}

#[test]
fn hydraulic_guide_replays_chrono() {
    let mut rows = include_str!("hydraulic-rack.csv").lines();
    for scene in 0..4 {
        let (mut w, markers) = rack(scene);
        for step in 1..=32 {
            let row: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|v| v.parse().unwrap())
                .collect();
            assert_eq!(row.len(), 46);
            assert_eq!(
                &row[..3],
                &[scene as f64, f64::from(step), DT * f64::from(step)]
            );
            let checkpoint = (step == 15).then(|| w.checkpoint().unwrap());
            let incoming = w.body(2).unwrap().velocity;
            let old = w.body(1).unwrap().orientation;
            let ram = w.hydraulic_wrench(0).unwrap();
            let input = 0.875 - 512. * w.time();
            w.step_commanded_hydraulics(DT, &markers, &[input]).unwrap();
            let values = sample(&w);
            assert_eq!(values.len(), 43);
            assert_eq!(w.time(), row[2]);
            for (col, v) in (3..).zip(&values) {
                let tolerance = match col {
                    3..=6 => 0.,
                    34..=39 => 1e-11,
                    40.. => 2e-11,
                    _ => 1e-14,
                };
                assert!(
                    (v - row[col]).abs() <= tolerance,
                    "scene={scene} step={step} field={col}: {v} vs {}",
                    row[col]
                );
            }
            // Reactions are reported at the accepted guide orientation.
            // Undo the change in orientation for the incoming impulse.
            let guide = w.hydraulic_joint_reaction(0).unwrap();
            let local = w
                .body(1)
                .unwrap()
                .orientation
                .conjugate()
                .rotate(guide.force);
            let acceleration = (ram.force_b - old.rotate(local)) / 24. - Vec3::Z * 9.8;
            assert!((w.body(2).unwrap().velocity - incoming - acceleration * DT).norm() < 1e-10);
            if let Some(before) = checkpoint {
                let after = w.checkpoint().unwrap();
                w = System::from_checkpoint(&before).unwrap();
                w.step_commanded_hydraulics(DT, &markers, &[input]).unwrap();
                assert_eq!(w.checkpoint().unwrap(), after);
                assert_eq!(sample(&w), values);
            }
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn guide_requires_matching_orientation_and_marker_solver() {
    let (mut w, markers) = rack(0);
    assert!(w
        .hydraulic_markers(&[Frame::new(ANCHOR, Quat::IDENTITY)])
        .is_err());
    w.step_marker_hydraulics(DT, &markers).unwrap();
    let saved = w.checkpoint().unwrap();
    let prior = sample(&w);
    let mut bad = markers.clone();
    bad.joints[0][1].rotation = Quat::IDENTITY;
    assert!(w.step_commanded_hydraulics(DT, &bad, &[0.2]).is_err());
    assert!(w.step_linearized_hydraulics(DT).is_err());
    assert_eq!(w.checkpoint().unwrap(), saved);
    assert_eq!(sample(&w), prior);
}
