//! Replay the adaptive cruise, closed-loop path follower, AI and human drivers
//! against Chrono::Vehicle. The generator moves the chassis of a real Sedan
//! along synthetic motions; each driver reads the reference frame, the speed
//! and the point acceleration of that vehicle. The tolerance is 1e-11
//! absolute for every pedal, steering value, point and statistic.
//! Runs 2 and 4 of kind 8 stand for the documented constructors of the SR and
//! pure-pursuit drivers (see `src/tests/rust/control-drivers.sh`).
use chrono_rs::{
    controller::{
        PathSteering, PathSteeringPp, PathSteeringSr, PathSteeringStanley, PathSteeringXt,
        SteeringController,
    },
    curve::BezierCurve,
    driver::{
        AccDriver, AdaptiveSpeedController, AiDriver, ClosedLoopDriver, DriverFeedback, HumanDriver,
    },
    kinematics::MovingFrame,
    math::{Frame, Quat, Vec3},
};

const TOLERANCE: f64 = 1e-11;
const ACC_STEERING_JSON: &str = include_str!("../../data/vehicle/hmmwv/SteeringController.json");
const SPEED_JSON: &str = include_str!("../../data/vehicle/hmmwv/SpeedController.json");
const AI_JSON: &str = include_str!("../../data/vehicle/sedan/driver/Sedan_AIDriver.json");
const HUMAN_JSON: &str = include_str!("../../data/vehicle/hmmwv/driver/HumanController.json");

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

enum Driver {
    Acc(Box<AccDriver>),
    Loop(Box<ClosedLoopDriver>),
    Ai(Box<AiDriver>),
    Human(Box<HumanDriver>),
}

fn make(row: &[f64]) -> Driver {
    let (kind, run) = (row[0] as u32, row[1] as u32);
    match (kind, run) {
        (7, run) => {
            let (target, gap, min, distance) = (row[21], row[22], row[23], row[24]);
            let (steering, speed) = if run == 11 {
                (
                    PathSteering::from_json(ACC_STEERING_JSON, dlc(), false).unwrap(),
                    AdaptiveSpeedController::from_json(SPEED_JSON).unwrap(),
                )
            } else {
                (
                    PathSteering::new(dlc(), 5., [0.5, 0.025, 0.0625], false).unwrap(),
                    AdaptiveSpeedController::new([0.5, 0.25, 0.125]).unwrap(),
                )
            };
            Driver::Acc(Box::new(
                AccDriver::new(steering, speed, target, gap, min, distance).unwrap(),
            ))
        }
        (8, run) => {
            let (target, wheelbase, max_angle, hold, ramp) =
                (row[21], row[22], row[23], row[24], row[34]);
            let steering: SteeringController = match run {
                0 => PathSteering::new(dlc(), 5., [0.5, 0.025, 0.0625], false)
                    .unwrap()
                    .into(),
                1 => {
                    let mut c = PathSteeringXt::new(dlc(), 0.45).unwrap();
                    assert!(c.set_look_ahead_distance(6.) && c.set_gains(0.5, 0.8, 1.2, 0.6));
                    c.into()
                }
                2 => {
                    let mut c = PathSteeringSr::new(dlc(), false, 0.5, 3.0).unwrap();
                    assert!(c.set_gains(0.05, 2.) && c.set_preview_time(0.6));
                    c.into()
                }
                3 => {
                    let mut c = PathSteeringStanley::new(dlc(), 0.5).unwrap();
                    assert!(c.set_look_ahead_distance(4.) && c.set_gains(0.8, 0.05, 0.2));
                    c.into()
                }
                _ => {
                    let mut c = PathSteeringPp::new(dlc(), max_angle, wheelbase).unwrap();
                    assert!(c.set_preview_distance(4.) && c.set_gain(0.2) && c.set_start_speed(3.));
                    c.into()
                }
            };
            let gains = [0.4, 0.125, 0.03125];
            Driver::Loop(Box::new(
                ClosedLoopDriver::new(steering, target, gains, hold, ramp).unwrap(),
            ))
        }
        (9, run) => {
            let mut d = AiDriver::from_json(AI_JSON).unwrap();
            if run == 0 {
                assert!(d.set_speed_controller_gains(0.5, 0.25, 0.125));
                assert!(d.set_throttle_threshold(0.35));
            }
            Driver::Ai(Box::new(d))
        }
        (10, 11) => Driver::Human(Box::new(
            HumanDriver::from_json(HUMAN_JSON, dlc(), 5., 0.6, 3.).unwrap(),
        )),
        (10, run) => {
            let mut d =
                HumanDriver::new(if run == 1 { circle() } else { dlc() }, 5., 0.6, 3.).unwrap();
            if run == 0 {
                assert!(d.set_preview_time(0.6) && d.set_lateral_gains(0.15, 1.5));
                assert!(d.set_longitudinal_gains(0.12, 0.2, 0.3) && d.set_speed_range(6., 20.));
            }
            Driver::Human(Box::new(d))
        }
        _ => panic!("unknown kind {kind} run {run}"),
    }
}

#[test]
fn drivers_match_cpp() {
    let rows: Vec<Vec<f64>> = include_str!("control-drivers.csv")
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect();
    assert!(rows.len() > 800);
    let mut driver: Option<Driver> = None;
    let mut worst = [0.0_f64; 11];
    let mut count = [0usize; 11];
    for row in &rows {
        assert_eq!(row.len(), 40);
        let (kind, run, step) = (row[0] as usize, row[1] as u32, row[2] as u32);
        let frame = Frame {
            position: Vec3::new(row[6], row[7], row[8]),
            rotation: Quat::new(row[9], row[10], row[11], row[12]),
        };
        let moving = MovingFrame {
            frame,
            velocity: Vec3::new(row[13], row[14], row[15]),
            ..MovingFrame::default()
        };
        if step == 0 {
            driver = Some(make(row));
        }
        let (time, dt, reset) = (row[4], row[5], row[3] == 1.);
        count[kind] += 1;
        let mut check = |value: f64, reference: f64, what: &str| {
            let error = (value - reference).abs();
            worst[kind] = worst[kind].max(error);
            assert!(
                error < TOLERANCE,
                "kind {kind} run {run} step {step} {what}: {value} vs {reference}"
            );
        };
        let compare = |check: &mut dyn FnMut(f64, f64, &str), out: &DriverFeedback, hold: bool| {
            check(out.inputs.steering, row[25], "steering");
            check(out.inputs.throttle, row[26], "throttle");
            check(out.inputs.brake, row[27], "braking");
            check(out.forward_speed, row[19], "forward speed");
            match (&out.tracking, hold) {
                (Some(s), false) => {
                    for (i, v) in [s.sentinel, s.target]
                        .into_iter()
                        .flat_map(|p| [p.x, p.y, p.z])
                        .enumerate()
                    {
                        check(v, row[28 + i], &format!("point {i}"));
                    }
                }
                (None, true) => {}
                _ => panic!("tracking presence differs at kind {kind} run {run} step {step}"),
            }
        };
        match driver.as_mut().unwrap() {
            Driver::Acc(d) => {
                assert!(d.set_distance(row[24]));
                if reset {
                    d.reset(moving).unwrap();
                }
                let out = d.advance(moving, time, dt).unwrap();
                compare(&mut check, &out, false);
            }
            Driver::Loop(d) => {
                if reset {
                    d.reset(frame).unwrap();
                }
                let out = d.advance(moving, time, dt).unwrap();
                compare(&mut check, &out, time < row[24]);
            }
            Driver::Ai(d) => {
                if reset {
                    d.reset();
                }
                let steering = d.steering_for(row[22]).unwrap();
                d.synchronize(row[24], row[21], row[22], row[23], |_, _| steering)
                    .unwrap();
                let out = d.advance(moving, dt).unwrap();
                check(out.steering, row[25], "steering");
                check(out.throttle, row[26], "throttle");
                check(out.brake, row[27], "braking");
                check(d.target_speed(), row[34], "target speed");
            }
            Driver::Human(d) => {
                let acceleration = Vec3::new(row[16], row[17], row[18]);
                // The point acceleration of the vehicle is in chassis axes.
                let local = frame
                    .rotation
                    .normalized()
                    .conjugate()
                    .rotate(acceleration)
                    .y;
                check(local, row[20], "chassis lateral acceleration");
                let out = d.advance(frame, row[19], acceleration, dt).unwrap();
                check(out.inputs.steering, row[25], "steering");
                check(out.inputs.throttle, row[26], "throttle");
                check(out.inputs.brake, row[27], "braking");
                for (i, v) in [out.sentinel, out.target]
                    .into_iter()
                    .flat_map(|p| [p.x, p.y, p.z])
                    .enumerate()
                {
                    check(v, row[28 + i], &format!("point {i}"));
                }
                check(d.traveled_distance(), row[34], "distance");
                check(d.average_speed(), row[35], "average speed");
                check(d.max_speed(), row[36], "maximum speed");
                check(d.min_speed(), row[37], "minimum speed");
                check(
                    d.max_lateral_acceleration(),
                    row[38],
                    "maximum lateral acceleration",
                );
                check(
                    d.min_lateral_acceleration(),
                    row[39],
                    "minimum lateral acceleration",
                );
            }
        }
    }
    println!(
        "{} rows; largest error: ACC {:e} ({}), closed loop {:e} ({}), AI {:e} ({}), human {:e} ({})",
        rows.len(),
        worst[7],
        count[7],
        worst[8],
        count[8],
        worst[9],
        count[9],
        worst[10],
        count[10]
    );
}

#[test]
fn invalid_construction_and_input_are_rejected() {
    assert!(PathSteering::from_json("{}", dlc(), false).is_none());
    assert!(PathSteering::from_json(SPEED_JSON, dlc(), false).is_none());
    assert!(AiDriver::from_json("{}").is_none());
    assert!(AiDriver::from_json(SPEED_JSON).is_none());
    assert!(HumanDriver::from_json(SPEED_JSON, dlc(), 5., 0.6, 3.).is_some());
    assert!(HumanDriver::from_json("{\"Preview Time\": \"x\"}", dlc(), 5., 0.6, 3.).is_none());
    assert!(HumanDriver::new(dlc(), 5., 0., 3.).is_none());
    let mut ai = AiDriver::from_json(AI_JSON).unwrap();
    // The steering map holds its end values.
    assert_eq!(ai.steering_for(-5.), Some(-1.));
    assert_eq!(ai.steering_for(5.), Some(1.));
    assert_eq!(ai.steering_for(0.315), Some(0.5));
    assert!(ai.steering_for(f64::NAN).is_none());
    assert!(AiDriver::new([0.; 3]).unwrap().steering_for(0.).is_none());
    assert!(ai.synchronize(f64::NAN, 0., 0., 0., |_, _| 0.).is_none());
    assert!(ai.advance(MovingFrame::default(), 0.).is_none());
}
