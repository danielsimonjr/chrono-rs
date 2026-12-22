//! A pair of opposed cylinders and a second run with a moving elbow actuator.
use chrono_rs::{
    hydraulic::{Actuator, State, Throttle},
    joints::Joint,
    math::{Frame, Quat, Vec3},
    physics::{Body, HydraulicMarkers, System},
};

const DT: f64 = 1. / 8192.;
fn boom_input(t: f64) -> f64 {
    1.125 - 768. * t
}
fn arm_input(t: f64) -> f64 {
    -0.875 + 640. * t
}

fn arm(elbow: bool) -> (System, HydraulicMarkers) {
    let mut world = System::new(-Vec3::Z * 9.8);
    let mut ground = Body::new(1., Vec3::ZERO).unwrap();
    ground.fixed = true;
    world.add_body(ground);
    for (mass, x, inertia) in [
        (360., 0.5, Vec3::new(9., 24., 32.)),
        (120., 1.375, Vec3::new(4., 7., 9.)),
    ] {
        let mut body = Body::new(mass, Vec3::X * x).unwrap();
        body.inertia = inertia;
        world.add_body(body);
    }
    let points = [Vec3::ZERO, Vec3::X];
    for (a, p) in points.into_iter().enumerate() {
        world
            .joints
            .push(Joint::revolute(a, a + 1, p, -Vec3::Y, world.bodies()).unwrap());
    }
    let a = usize::from(elbow);
    for (i, (base, p, q)) in [
        (0, Vec3::new(0.25, 0.125, -0.5), Vec3::new(0.25, -0.125, 0.)),
        (
            a,
            Vec3::new(0.25, -0.125, if elbow { 0.375 } else { 0.5 }),
            Vec3::new(if elbow { -0.125 } else { 0.25 }, 0.125, 0.),
        ),
    ]
    .into_iter()
    .enumerate()
    {
        let circuit = Actuator {
            throttle: (i == 1).then(Throttle::default),
            ..Actuator::default()
        };
        assert_eq!(
            world.add_hydraulic(base, base + 1, p, q, circuit, State::default()),
            Some(i)
        );
    }
    let frames = points.map(|position| Frame {
        position,
        rotation: Quat::from_axis_angle(Vec3::X, std::f64::consts::FRAC_PI_2),
    });
    let setup = world.hydraulic_markers(&frames).unwrap();
    (world, setup)
}

fn xyz(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

fn sample(world: &System, elbow: bool) -> Vec<f64> {
    let mut values = Vec::new();
    let mut total = Vec3::ZERO;
    let mut moment = Vec3::ZERO;
    for (i, command) in [boom_input(world.time() - DT), arm_input(world.time() - DT)]
        .into_iter()
        .enumerate()
    {
        let (s, _, _, _) = world.hydraulic_state(i).unwrap();
        let w = world.hydraulic_wrench(i).unwrap();
        let base = usize::from(i == 1 && elbow);
        assert_eq!((w.body_a, w.body_b), (base, base + 1));
        assert_eq!(w.force_a, -w.force_b);
        assert!((w.point_a - w.point_b).cross(w.force_a).norm() < 1e-9);
        values.extend([command, s.spool]);
        values.extend(s.pressure);
        values.extend([w.stroke, w.speed, w.axial_force]);
        for v in [w.point_a, w.point_b, w.force_a, w.torque_a, w.torque_b] {
            values.extend(xyz(v));
        }
        total += if base == 0 { w.force_b } else { w.force_a };
        moment += if base == 0 { w.torque_b } else { w.torque_a };
    }
    let boom = world.body(1).unwrap();
    let load = world.applied_load(1).unwrap();
    let spin = boom.orientation.conjugate().rotate(boom.angular_velocity);
    let gyro = spin.cross(Vec3::new(spin.x * 9., spin.y * 24., spin.z * 32.));
    assert!((total - Vec3::Z * (9.8 * 360.) - load.force).norm() < 1e-8);
    assert!((boom.orientation.conjugate().rotate(moment) - gyro - load.torque).norm() < 1e-8);
    for id in [1, 2] {
        let b = world.body(id).unwrap();
        let load = world.applied_load(id).unwrap();
        let q = b.orientation;
        values.extend(xyz(b.position));
        values.extend([q.w, q.x, q.y, q.z]);
        for v in [b.velocity, b.angular_velocity, load.force, load.torque] {
            values.extend(xyz(v));
        }
    }
    for id in [0, 1] {
        let reaction = world.hydraulic_joint_reaction(id).unwrap();
        values.extend(xyz(reaction.force));
        values.extend(xyz(reaction.torque));
    }
    values
}

#[test]
fn driven_arm_matches_chrono() {
    let mut rows = include_str!("hydraulic-arm.csv").lines();
    for elbow in [false, true] {
        let (mut world, markers) = arm(elbow);
        for step in 1..=32 {
            let row = rows
                .next()
                .unwrap()
                .split(',')
                .map(|v| v.parse::<f64>().unwrap())
                .collect::<Vec<_>>();
            assert_eq!(row.len(), 99);
            assert_eq!(
                &row[..3],
                &[
                    f64::from(u8::from(elbow)),
                    f64::from(step),
                    DT * f64::from(step)
                ]
            );
            let before = (step == 14).then(|| world.checkpoint().unwrap());
            world
                .step_driven_hydraulics(DT, &markers, &[&boom_input, &arm_input])
                .unwrap();
            assert_eq!(world.time(), row[2]);
            if let Some(saved) = before {
                let state = world.checkpoint().unwrap();
                let expected = sample(&world, elbow);
                world = System::from_checkpoint(&saved).unwrap();
                let t = world.time();
                world
                    .step_commanded_hydraulics(DT, &markers, &[boom_input(t), arm_input(t)])
                    .unwrap();
                assert_eq!(world.checkpoint().unwrap(), state);
                assert_eq!(sample(&world, elbow), expected);
            }
            let values = sample(&world, elbow);
            assert_eq!(values.len(), 96);
            for (i, v) in (3..).zip(values) {
                let tolerance = if i < 49 {
                    match (i - 3) % 23 {
                        0..=4 => 0.,
                        5 | 6 | 8..=13 => 1e-14,
                        _ => 1e-10,
                    }
                } else if i < 87 && (i - 49) % 19 < 13 {
                    1e-14
                } else {
                    1e-10
                };
                assert!(
                    (v - row[i]).abs() <= tolerance,
                    "elbow={elbow} step={step} field={i}: {v} vs {}",
                    row[i]
                );
            }
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn invalid_command_does_not_partially_move_other_cylinders() {
    let (mut world, markers) = arm(true);
    world
        .step_commanded_hydraulics(DT, &markers, &[0.2, 0.3])
        .unwrap();
    let saved = world.checkpoint().unwrap();
    let values = sample(&world, true);
    assert!(world.hydraulic_wrench(2).is_none());
    for commands in [&[0.2][..], &[1., f64::NAN], &[0., 0., 1.]] {
        assert!(world
            .step_commanded_hydraulics(DT, &markers, commands)
            .is_err());
    }
    let invalid = |_: f64| f64::INFINITY;
    assert!(world
        .step_driven_hydraulics(DT, &markers, &[&boom_input, &invalid])
        .is_err());
    assert!(world
        .step_driven_hydraulics(DT, &markers, &[&arm_input])
        .is_err());
    assert!(world
        .step_commanded_hydraulics(f64::MAX, &markers, &[0., 0.])
        .is_err());
    assert_eq!(world.checkpoint().unwrap(), saved);
    assert_eq!(sample(&world, true), values);
    let mut retry = System::from_checkpoint(&saved).unwrap();
    retry
        .step_commanded_hydraulics(DT, &markers, &[-1., 1.])
        .unwrap();
    world
        .step_commanded_hydraulics(DT, &markers, &[-2., 2.])
        .unwrap();
    assert_eq!(sample(&world, true), sample(&retry, true));
}
