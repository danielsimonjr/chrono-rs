//! Replay the XT, SR, Stanley and pure-pursuit steering controllers and the
//! adaptive speed controller against Chrono::Vehicle. The tolerance is
//! 1e-11 absolute: every output is closed-form arithmetic on the tracker's
//! result, which the existing PID fixture already matches to that level.
//! Runs of 10 and above build the controller from the JSON file of the C++
//! constructor. The pure-pursuit rows compare with a C++ class that carries
//! the documented target and angle; the compiled class, which tracks no
//! target and takes a cross-product area for the angle, is held in the last
//! column and must differ. The other defects are covered by the analytic
//! tests in `controller::path` and `driver::acc`.
use chrono_rs::{
    controller::{
        PathSteeringPp, PathSteeringSr, PathSteeringStanley, PathSteeringXt, SteeringController,
    },
    curve::BezierCurve,
    driver::AdaptiveSpeedController,
    kinematics::MovingFrame,
    math::{Frame, Quat, Vec3},
};

const TOLERANCE: f64 = 1e-11;
const XT_JSON: &str = include_str!("../../data/vehicle/generic/driver/SteeringControllerXT.json");
const SR_JSON: &str = include_str!("../../data/vehicle/hmmwv/SteeringControllerSR.json");
const SPEED_JSON: &str = include_str!("../../data/vehicle/hmmwv/SpeedController.json");
const STANLEY_JSON: &str = include_str!("control-stanley.json");
const PP_JSON: &str = include_str!("control-pp.json");

fn dlc() -> BezierCurve {
    let handle = Vec3::X * (25. / 3.);
    BezierCurve::with_controls(
        [
            (-30., 0., 0.),
            (15., 0., 0.1),
            (45., 4.825, 0.1),
            (70., 4.825, 0.1),
            (95., 0.2, 0.1),
            (210., 0.2, 0.1),
        ]
        .into_iter()
        .map(|(x, y, z)| {
            let p = Vec3::new(x, y, z);
            [p, p - handle, p + handle]
        })
        .collect(),
        false,
    )
    .unwrap()
}

fn circle() -> BezierCurve {
    let points = (0..12)
        .map(|k| {
            let a = f64::from(k) * std::f64::consts::TAU / 12.;
            Vec3::new(30. * a.cos(), 30. * a.sin(), 0.)
        })
        .collect();
    BezierCurve::new(points, true).unwrap()
}

enum Controller {
    Steering(Box<SteeringController>),
    Speed(AdaptiveSpeedController),
}

fn make(kind: u32, run: u32) -> Controller {
    let steering = |c: SteeringController| Controller::Steering(Box::new(c));
    match (kind, run) {
        (1, 11) => steering(
            PathSteeringXt::from_json(XT_JSON, dlc(), 0.4)
                .unwrap()
                .into(),
        ),
        (1, run) => {
            let path = if run >= 2 { circle() } else { dlc() };
            let mut c = PathSteeringXt::new(path, if run == 1 { 0.45 } else { 0. }).unwrap();
            assert!(c.set_look_ahead_distance(match run {
                0 => 5.,
                1 => 8.,
                _ => 6.,
            }));
            c.set_rear_steering(run == 1);
            if run == 1 {
                assert!(c.set_gains(0.6, 1.5, 0.5, 0.8));
            } else if run >= 2 {
                assert!(c.set_gains(0.5, 0.8, 1.2, 0.6));
            }
            steering(c.into())
        }
        (2, 11) => steering(
            PathSteeringSr::from_json(SR_JSON, dlc(), false, 0.5, 3.0)
                .unwrap()
                .into(),
        ),
        (2, _) => {
            let mut c = PathSteeringSr::new(dlc(), false, 0.5, 3.0).unwrap();
            assert!(c.set_gains(0.05, 2.) && c.set_preview_time(0.6));
            steering(c.into())
        }
        (3, _) => {
            let mut c = PathSteeringSr::new(circle(), true, 0.6, 2.8).unwrap();
            assert!(c.set_gains(0.02, 1.));
            steering(c.into())
        }
        (4, 11) => steering(
            PathSteeringStanley::from_json(STANLEY_JSON, dlc(), 0.5)
                .unwrap()
                .into(),
        ),
        (4, run) => {
            let mut c = PathSteeringStanley::new(dlc(), 0.5).unwrap();
            let integral = if run == 3 { 0. } else { 0.05 };
            assert!(c.set_look_ahead_distance(4.) && c.set_gains(0.8, integral, 0.2));
            c.set_rear_steering(run == 1);
            if run == 1 {
                assert!(c.set_dead_zone(0.3));
            }
            steering(c.into())
        }
        (5, 11) => steering(
            PathSteeringPp::from_json(PP_JSON, dlc(), 0.5, 2.8)
                .unwrap()
                .into(),
        ),
        (5, run) => {
            let mut c = PathSteeringPp::new(dlc(), 0.5, 2.8).unwrap();
            let (gain, start) = if run == 0 { (0.3, 3.) } else { (0.1, 0.) };
            assert!(c.set_preview_distance(4.) && c.set_gain(gain) && c.set_start_speed(start));
            steering(c.into())
        }
        (6, 11) => Controller::Speed(AdaptiveSpeedController::from_json(SPEED_JSON).unwrap()),
        (6, _) => Controller::Speed(AdaptiveSpeedController::new([0.5, 0.25, 0.125]).unwrap()),
        _ => panic!("unknown kind {kind}"),
    }
}

#[test]
fn controllers_match_cpp() {
    let rows: Vec<Vec<f64>> = include_str!("control-steering.csv")
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect();
    assert!(rows.len() > 1000);
    let mut controller: Option<Controller> = None;
    let mut worst = [0.0_f64; 7];
    let mut count = [0usize; 7];
    // Pure pursuit: the largest gap between the compiled and the documented output.
    let mut compiled_gap = 0.0_f64;
    for row in &rows {
        assert_eq!(row.len(), 24);
        let (kind, run, step) = (row[0] as u32, row[1] as u32, row[2] as u32);
        let frame = MovingFrame {
            frame: Frame {
                position: Vec3::new(row[6], row[7], row[8]),
                rotation: Quat::new(row[9], row[10], row[11], row[12]),
            },
            velocity: Vec3::new(row[13], row[14], row[15]),
            ..MovingFrame::default()
        };
        if step == 0 {
            controller = Some(make(kind, run));
            if let Some(Controller::Speed(c)) = &mut controller {
                // The generator resets at unit speed along +X.
                let start = MovingFrame {
                    velocity: Vec3::X,
                    ..MovingFrame::default()
                };
                c.reset(&start).unwrap();
            }
        }
        let (dt, reset) = (row[5], row[3] == 1.);
        count[kind as usize] += 1;
        let mut check = |value: f64, reference: f64, what: &str| {
            let error = (value - reference).abs();
            worst[kind as usize] = worst[kind as usize].max(error);
            assert!(
                error < TOLERANCE,
                "kind {kind} run {run} step {step} {what}: {value} vs {reference}"
            );
        };
        match controller.as_mut().unwrap() {
            Controller::Steering(c) => {
                if reset {
                    c.reset(frame.frame).unwrap();
                }
                let s = c.advance(frame, row[4], dt).unwrap();
                for (i, (a, b)) in [
                    (s.sentinel.x, 16),
                    (s.sentinel.y, 17),
                    (s.sentinel.z, 18),
                    (s.target.x, 19),
                    (s.target.y, 20),
                    (s.target.z, 21),
                ]
                .into_iter()
                .enumerate()
                {
                    check(a, row[b], &format!("point {i}"));
                }
                check(s.raw, row[22], "output");
                if kind == 5 {
                    compiled_gap = compiled_gap.max((row[22] - row[23]).abs());
                    let speed = frame
                        .velocity
                        .dot(frame.frame.rotation.normalized().rotate(Vec3::X));
                    if speed <= 0. {
                        // A standing vehicle does not steer, with either target.
                        assert_eq!((row[22], row[23]), (0., 0.));
                    }
                }
            }
            Controller::Speed(c) => {
                let out = c
                    .advance(&frame, row[16], row[17], row[18], row[19], row[4], dt)
                    .unwrap();
                check(out, row[22], "output");
                check(c.current_speed(), row[20], "speed");
            }
        }
    }
    // The compiled class never reaches the documented output while the vehicle moves.
    assert!(
        compiled_gap > 1.,
        "compiled and documented pure pursuit agree"
    );
    println!(
        "{} rows; largest error per kind: XT {:e} ({}), SR open {:e} ({}), SR closed {:e} ({}), Stanley {:e} ({}), pure pursuit {:e} ({}), speed {:e} ({}); compiled pure-pursuit gap {compiled_gap:.3}",
        rows.len(),
        worst[1], count[1], worst[2], count[2], worst[3], count[3], worst[4], count[4], worst[5],
        count[5], worst[6], count[6]
    );
}

#[test]
fn invalid_construction_and_input_are_rejected() {
    assert!(PathSteeringXt::new(dlc(), f64::NAN).is_none());
    assert!(PathSteeringSr::new(dlc(), false, 0., 2.5).is_none());
    assert!(PathSteeringSr::new(dlc(), false, 0.5, f64::INFINITY).is_none());
    assert!(PathSteeringStanley::new(dlc(), -0.5).is_none());
    assert!(PathSteeringPp::new(dlc(), 0.5, 0.).is_none());
    assert!(AdaptiveSpeedController::new([0., f64::NAN, 0.]).is_none());
    // A file that lacks a required key or has a bad value builds nothing.
    assert!(PathSteeringXt::from_json("{}", dlc(), 0.4).is_none());
    assert!(PathSteeringXt::from_json(SR_JSON, dlc(), 0.4).is_none());
    assert!(PathSteeringSr::from_json(XT_JSON, dlc(), false, 0.5, 3.).is_none());
    assert!(PathSteeringStanley::from_json("{\"Gains\": {\"Kp\": 1}}", dlc(), 0.5).is_none());
    assert!(PathSteeringXt::from_json(XT_JSON, dlc(), f64::NAN).is_none());
    assert!(PathSteeringPp::from_json("{\"Kdd\": \"fast\"}", dlc(), 0.5, 2.).is_none());
    assert!(PathSteeringPp::from_json("{\"Vstart\": -1}", dlc(), 0.5, 2.).is_none());
    assert!(AdaptiveSpeedController::from_json("{\"Gains\": {\"Kp\": 1}}").is_none());
    assert!(AdaptiveSpeedController::from_json(XT_JSON).is_none());
    let mut c = PathSteeringStanley::new(dlc(), 0.5).unwrap();
    assert!(!c.set_gains(f64::NAN, 0., 0.) && !c.set_look_ahead_distance(f64::INFINITY));
    let frame = MovingFrame::default();
    let mut any: SteeringController = c.into();
    any.reset(frame.frame).unwrap();
    assert!(any.advance(frame, 0., 0.).is_none());
    assert!(any.advance(frame, 0., f64::NAN).is_none());
    let nan = MovingFrame {
        velocity: Vec3::new(f64::NAN, 0., 0.),
        ..frame
    };
    assert!(any.advance(nan, 0., 0.1).is_none());
    assert!(any
        .reset(Frame {
            position: Vec3::ZERO,
            rotation: Quat::new(0., 0., 0., 0.),
        })
        .is_none());
}
