//! ChMultiplePathSteeringController against the C++ class
//! (synchrono-multipath.csv, src/tests/rust/synchrono-multipath.sh): three
//! lanes, one added later, lane changes and a reset along a weaving motion.
use chrono_rs::curve::BezierCurve;
use chrono_rs::driver::AdaptiveSpeedController;
use chrono_rs::kinematics::MovingFrame;
use chrono_rs::math::{Frame, Quat, Vec3};
use chrono_rs::synchrono::multipath::{MultiPathAccDriver, MultiPathSteering};

const CSV: &str = include_str!("synchrono-multipath.csv");
/// The closest-point search of ChBezierCurveTracker in the same order, and
/// the same PID arithmetic: 1e-11 relative to the value (the error derivative
/// reaches 8e2 when the controller jumps to a new lane).
const TOL: f64 = 1e-11;

fn lane(offset: f64) -> BezierCurve {
    let points = (0..=12)
        .map(|k| {
            let k = k as f64;
            Vec3::new(-10. + 10. * k, offset + 0.8 * (0.35 * k).sin(), 0.02 * k)
        })
        .collect();
    BezierCurve::new(points, false).unwrap()
}

fn controller() -> MultiPathSteering {
    let mut c = MultiPathSteering::new(vec![lane(0.), lane(3.5)], 0).unwrap();
    assert!(c.set_look_ahead_distance(5.));
    assert!(c.set_gains(0.5, 0.05, 0.1));
    c
}

#[test]
fn multi_path_steering_matches_the_cpp_class() {
    let mut c = controller();
    let mut worst = 0f64;
    let rows: Vec<Vec<f64>> = CSV
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 64);
    for f in &rows {
        let i = f[0] as usize;
        match i {
            20 => assert!(c.change_path(1)),
            35 => assert_eq!(c.add_path(lane(-3.5)), 2),
            40 => assert!(c.change_path(2)),
            55 => assert!(c.change_path(0)),
            _ => {}
        }
        assert_eq!(c.lane(), f[1] as usize);
        let pose = Frame {
            position: Vec3::new(f[4], f[5], f[6]),
            rotation: Quat::new(f[7], f[8], f[9], f[10]),
        };
        if f[2] == 1. {
            c.reset(pose).unwrap();
        }
        let s = c.advance(pose, f[3]).unwrap();
        let got = [
            s.sentinel.x,
            s.sentinel.y,
            s.sentinel.z,
            s.target.x,
            s.target.y,
            s.target.z,
            s.raw,
        ]
        .into_iter()
        .chain(c.errors());
        for (k, (a, b)) in got.zip(&f[11..]).enumerate() {
            let e = (a - b).abs() / b.abs().max(1.);
            assert!(e <= TOL, "step {i} column {}: {a} against {b}", 11 + k);
            worst = worst.max(e);
        }
        assert_eq!(s.steering, s.raw.clamp(-1., 1.));
    }
    println!("synchrono-multipath: 64 rows, largest relative error {worst:e}");
}

#[test]
fn invalid_input_is_rejected() {
    assert!(MultiPathSteering::new(vec![], 0).is_none());
    assert!(MultiPathSteering::new(vec![lane(0.)], 1).is_none());
    let mut c = controller();
    let pose = Frame {
        position: Vec3::new(0., 0., 0.),
        rotation: Quat::new(1., 0., 0., 0.),
    };
    c.reset(pose).unwrap();
    c.advance(pose, 0.1).unwrap();
    let before = format!("{c:?}");
    assert!(!c.change_path(2));
    assert!(!c.set_gains(f64::NAN, 0., 0.));
    assert!(!c.set_look_ahead_distance(f64::INFINITY));
    assert!(c.advance(pose, 0.).is_none());
    // A negative step gives finite numbers but is refused.
    assert!(c.advance(pose, -0.1).is_none());
    assert!(c.advance(pose, f64::NAN).is_none());
    let bad = Frame {
        position: Vec3::new(0., 0., 0.),
        rotation: Quat::new(0., 0., 0., 0.),
    };
    assert!(c.advance(bad, 0.1).is_none());
    assert!(c.reset(bad).is_none());
    assert_eq!(format!("{c:?}"), before);
    c.set_rear_steering(true);
    let a = c.clone().advance(pose, 0.1).unwrap();
    c.set_rear_steering(false);
    assert_eq!(c.advance(pose, 0.1).unwrap().raw, -a.raw);
}

/// The vehicle at x along lane 0, moving forward at `speed`.
fn moving(x: f64, speed: f64) -> MovingFrame {
    MovingFrame {
        frame: Frame {
            position: Vec3::new(x, 0.3, 0.),
            rotation: Quat::new(1., 0., 0., 0.),
        },
        velocity: Vec3::new(speed, 0., 0.),
        ..Default::default()
    }
}

/// Target 10 m/s, time gap 1 s, minimum distance 0, the vehicle ahead far
/// away: the speed output with Kp = 1 is 10 - speed.
fn acc() -> MultiPathAccDriver {
    let speed = AdaptiveSpeedController::new([1., 0., 0.]).unwrap();
    MultiPathAccDriver::new(
        controller(),
        speed,
        "lane",
        10.,
        1.,
        0.,
        1000.,
        &moving(0., 0.),
    )
    .unwrap()
}

#[test]
fn multi_path_acc_driver_throttles_and_brakes_as_the_cpp_advance() {
    // ChMultiPathFollowerACCDriver::Advance: SetDesiredSpeed etc. through the
    // constructor, the clamped speed output and the three pedal branches.
    let mut d = acc();
    assert_eq!(d.settings(), [10., 1., 0., 1000., 0.2]);
    let mut steering = controller();
    steering.reset(moving(0., 0.).frame).unwrap();
    let pedals = |d: &mut MultiPathAccDriver, x: f64, speed: f64| {
        let u = d.advance(&moving(x, speed), 0., 0.1).unwrap();
        (u.throttle, u.brake)
    };
    // Too slow: the output 5 clamps to 1, full throttle.
    let u = d.advance(&moving(1., 5.), 0., 0.1).unwrap();
    assert_eq!((u.throttle, u.brake), (1., 0.));
    // The steering is the multi-path controller's, clamped.
    assert_eq!(
        u.steering,
        steering
            .advance(moving(1., 5.).frame, 0.1)
            .unwrap()
            .steering
    );
    // Too fast after a throttle above the threshold: throttle 1 - 0.5.
    assert_eq!(pedals(&mut d, 2., 10.5), (0.5, 0.));
    // Throttle 0.5 is still above 0.2: the output -1 gives throttle 0.
    assert_eq!(pedals(&mut d, 3., 11.), (0., 0.));
    // Now below the threshold: brake.
    assert_eq!(pedals(&mut d, 4., 10.5), (0., 0.5));
    assert_eq!(d.inputs().brake, 0.5);
    // SetThreshholdThrottle above the last throttle keeps braking; a lower one
    // after a throttle step reduces the throttle instead.
    assert!(d.set_threshold_throttle(0.9));
    assert_eq!(pedals(&mut d, 5., 9.5), (0.5, 0.));
    assert_eq!(pedals(&mut d, 6., 10.25), (0., 0.25));
    // SetCurrentDistance at the minimum distance: full braking.
    assert!(d.set_current_distance(0.));
    assert_eq!(pedals(&mut d, 7., 5.), (0., 1.));
    // SetDesiredFollowingTime and SetDesiredFollowingMinDistance reach the
    // speed controller: a distance of 6 m with a minimum of 1 m and a time
    // gap of 2 s allows 10 / 2 * (6 - 1) / (5 - 1) / 2 = 3.125 m/s.
    assert!(
        d.set_current_distance(6.)
            && d.set_desired_following_time(2.)
            && d.set_desired_following_min_distance(1.)
    );
    assert_eq!(pedals(&mut d, 8., 3.), (0.125, 0.));
    assert!(d.set_desired_speed(2.));
    assert_eq!(d.settings(), [2., 2., 1., 6., 0.9]);
}

#[test]
fn multi_path_acc_driver_rejects_bad_input_unchanged() {
    let speed = AdaptiveSpeedController::new([1., 0., 0.]).unwrap();
    let at_rest = moving(0., 0.);
    assert!(MultiPathAccDriver::new(
        controller(),
        speed.clone(),
        "two words",
        10.,
        1.,
        0.,
        5.,
        &at_rest
    )
    .is_none());
    assert!(MultiPathAccDriver::new(
        controller(),
        speed.clone(),
        "lane",
        10.,
        0.,
        0.,
        5.,
        &at_rest
    )
    .is_none());
    assert!(
        MultiPathAccDriver::new(controller(), speed, "lane", f64::NAN, 1., 0., 5., &at_rest)
            .is_none()
    );
    let mut d = acc();
    d.advance(&moving(1., 5.), 0., 0.1).unwrap();
    let before = format!("{d:?}");
    assert!(!d.set_desired_speed(f64::INFINITY));
    assert!(!d.set_desired_following_time(-1.));
    assert!(!d.set_desired_following_min_distance(f64::NAN));
    assert!(!d.set_current_distance(f64::NAN));
    assert!(!d.set_threshold_throttle(f64::NAN));
    assert!(d.advance(&moving(2., 5.), 0., 0.).is_none());
    let mut bad = moving(2., 5.);
    bad.frame.rotation = Quat::new(0., 0., 0., 0.);
    assert!(d.advance(&bad, 0., 0.1).is_none());
    assert!(d.reset(&bad).is_none());
    bad = moving(2., f64::NAN);
    assert!(d.reset(&bad).is_none());
    assert_eq!(format!("{d:?}"), before);
}

#[test]
fn multi_path_acc_driver_resets_changes_lanes_and_exports_its_paths() {
    // Reset clears both controllers and keeps the inputs; GetSpeedController.
    let mut d = acc();
    let first = d.clone().advance(&moving(1., 5.), 0., 0.1).unwrap();
    d.advance(&moving(1., 5.), 0., 0.1).unwrap();
    d.advance(&moving(2., 6.), 0., 0.1).unwrap();
    d.reset(&moving(0., 0.)).unwrap();
    assert_eq!(d.speed_controller().current_speed(), 0.);
    assert_eq!(d.steering_controller().errors(), [0.; 3]);
    assert_eq!(d.inputs().throttle, 1.);
    assert_eq!(d.advance(&moving(1., 5.), 0., 0.1).unwrap(), first);
    // changePath, addPath and GetPath.
    assert_eq!(d.add_path(lane(7.)), 2);
    assert!(d.change_path(2) && !d.change_path(3));
    assert_eq!(d.paths().len(), 3);
    // ExportPathPovray: one include text per path; the C++ file keeps the last.
    let all = d.export_path_povray(false).unwrap();
    assert_eq!(all.len(), 3);
    assert!(all
        .iter()
        .all(|t| t.starts_with("#declare lane = object {")));
    assert_ne!(all[0], all[2]);
    assert_eq!(d.export_path_povray(true).unwrap(), [all[2].clone()]);
}

// ChMultiPathFollowerACCDriver::Advance passes m_vehicle.GetChTime() to the
// speed controller (SynMultiPathDriver.cpp:65), which writes it in its data
// log (ChAdaptiveSpeedController.cpp:101). A driver made at t = 5 s logs 5,
// and a reset does not restart the time.
#[test]
fn multi_path_acc_driver_logs_the_vehicle_time() {
    let mut d = acc();
    d.speed_controller().log.start();
    d.advance(&moving(1., 5.), 5., 0.1).unwrap();
    d.reset(&moving(0., 0.)).unwrap();
    d.advance(&moving(1., 5.), 5.1, 0.1).unwrap();
    assert!(d.advance(&moving(1., 5.), f64::NAN, 0.1).is_none());
    let text = d.speed_controller().log.text().unwrap().to_owned();
    let times: Vec<&str> = text
        .lines()
        .map(|l| l.split('\t').next().unwrap())
        .collect();
    assert_eq!(times, ["+5.000000e+00", "+5.100000e+00"]);
}
