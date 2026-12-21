//! Drive the reduced HMMWV steering rack from the simulated chassis pose.
//! No state or command from the C++ trace is ever fed to the simulation.
#[path = "common/vehicle_bench.rs"]
mod vehicle_bench;

use chrono_rs::{
    controller::{LaneChangeMonitor, PathSteering},
    curve::BezierCurve,
    math::Vec3,
    steering::{set_steering, steering_state},
};
use vehicle_bench::{vehicle_bench, Bench};

const DT: f64 = 0.0005;

#[test]
fn feedback_through_two_steering_reversals() {
    let Bench {
        mut world,
        mut train,
        mut couplings,
        base,
        rack,
        corners,
    } = vehicle_bench(true);
    let knots = [0., 0., 0.020, 0., -0.018, 0., 0.]
        .into_iter()
        .enumerate()
        .map(|(i, y)| {
            let p = Vec3::new(4.75 + 0.25 * i as f64, y, 0.);
            [p, p - Vec3::X / 12., p + Vec3::X / 12.]
        })
        .collect();
    let curve = BezierCurve::with_controls(knots, false).unwrap();
    let mut pid = PathSteering::new(curve, 5., [0.95, 0.125, 0.0078125], false).unwrap();
    let mut monitor = LaneChangeMonitor::new(DT).unwrap();
    let mut previous = 0.;
    let mut integral = 0.;
    let mut applied = 0.;
    let mut reversals = 0;
    let mut rows = include_str!("vehicle-feedback.csv").lines();
    for step in 1..=640 {
        let chassis = world.body(base).unwrap();
        let reference = chassis.reference_moving_frame();
        if step == 1 {
            pid.reset(reference.frame).unwrap();
        }
        let next = pid.advance(reference.frame, DT).unwrap();
        let derivative = (next.error - previous) / DT;
        integral += (next.error + previous) * DT * 0.5;
        previous = next.error;
        let speed = chassis.direction_to_local(reference.velocity).x;
        let point = chassis
            .reference_to_com
            .transform_point(-1.688965 * Vec3::X);
        let lateral = chassis
            .direction_to_local(chassis.point_acceleration(point))
            .y;
        let log = monitor.advance(speed, lateral, applied).unwrap();
        // Advance the driver and the vehicle from the same incoming frame.
        // The pending PID signal will reach the rack on the next tick.
        assert!(set_steering(&mut world, rack.actuator, applied));
        let torques = if step <= 320 {
            [-30., -50., -40., -45.]
        } else {
            [10., 20., 15., 12.]
        };
        let mut loads = Vec::new();
        for (i, &(wheel, _, _, _, shaft, _)) in corners.iter().enumerate() {
            let force = world.wheel_state(wheel).unwrap().force;
            assert!(force.z > 0.);
            loads.extend([force.x, force.y, force.z]);
            train.shafts[shaft].torque = torques[i];
        }
        couplings.step(&mut world, &mut train, DT).unwrap();
        let body = world.body(base).unwrap();
        let forward = body.direction_to_world(Vec3::X);
        let rack_y = steering_state(&world, rack.actuator).unwrap().displacement;
        let (s, t) = (next.sentinel, next.target);
        let mut actual = vec![
            f64::from(step),
            world.time(),
            applied,
            next.steering,
            next.error,
            derivative,
            integral,
            next.raw,
            s.x,
            s.y,
            s.z,
            t.x,
            t.y,
            t.z,
            speed,
            lateral,
            log.mean_speed,
            log.lateral_acceleration,
            log.steering_angle,
            log.steering_rate,
            rack_y,
            forward.y.atan2(forward.x),
            body.angular_velocity.z,
        ];
        actual.extend(loads);
        let expected: Vec<f64> = rows
            .next()
            .unwrap()
            .split(',')
            .map(|s| s.parse().unwrap())
            .collect();
        assert_eq!((actual.len(), expected.len()), (35, 35));
        for (i, (x, y)) in actual.into_iter().zip(expected).enumerate() {
            let tolerance = match i {
                15 => 1e-8,   // raw acceleration from differenced solver rates
                23.. => 2e-5, // tire forces in N
                _ => 1e-9,
            };
            assert!(
                (x - y).abs() < tolerance,
                "step {step} column {i}: {x} vs {y}"
            );
        }
        if applied * next.steering < 0. {
            reversals += 1;
        }
        applied = next.steering;
    }
    assert!(rows.next().is_none());
    assert_eq!(reversals, 2);
}

#[test]
fn monitor_validation_and_reset() {
    for step in [0., -1., f64::NAN, f64::INFINITY, 0.25, f64::MIN_POSITIVE] {
        assert!(LaneChangeMonitor::new(step).is_none());
    }
    let mut monitor = LaneChangeMonitor::new(DT).unwrap();
    let first = monitor.advance(3., -2., 0.5).unwrap();
    let mut saved = monitor.clone();
    for args in [(f64::NAN, 2., 0.), (2., f64::INFINITY, 0.), (2., 1., 1.01)] {
        assert!(monitor.advance(args.0, args.1, args.2).is_none());
    }
    assert_eq!(monitor.advance(4., 0., 0.), saved.advance(4., 0., 0.));
    monitor.reset();
    assert_eq!(monitor.advance(3., -2., 0.5), Some(first));
}
