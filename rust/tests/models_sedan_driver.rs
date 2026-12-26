//! `sedan::Sedan_AIDriver` and `sedan::Sedan_BrakeShafts` against the compiled classes on a `Sedan_Vehicle` whose chassis
//! gets a prescribed speed (`src/tests/rust/models-sedan-driver.sh`). The brake values are equal to the bit, those of the driver
//! too, natively and in Wasm.
use chrono_rs::{
    brake::BrakeSpec,
    driver::AiDriver,
    kinematics::MovingFrame,
    math::{Frame, Quat, Vec3},
    vehicle_models,
};

const TOLERANCE: f64 = 0.;

fn reference(speed: f64) -> MovingFrame {
    MovingFrame {
        velocity: Vec3::new(speed, 0., 0.),
        ..Frame::new(Vec3::new(0., 0., 0.5), Quat::IDENTITY).into()
    }
}

#[test]
fn sedan_ai_driver_and_shaft_brake_match_the_compiled_classes() {
    let mut drivers = [AiDriver::sedan(), AiDriver::sedan()];
    let driver = AiDriver::sedan();
    let (mut worst, mut rows) = (0_f64, [0; 4]);
    for line in include_str!("models-sedan-driver.csv").lines() {
        let r: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
        rows[r[0] as usize] += 1;
        let mut near = |a: f64, b: f64| {
            assert!((a - b).abs() <= TOLERANCE, "{a:e} against {b:e}: {line}");
            worst = worst.max((a - b).abs());
        };
        match r[0] as i32 {
            0 => {
                let text = vehicle_models::json("Sedan_BrakeShafts").unwrap();
                let brake = BrakeSpec::from_json(&text).unwrap();
                assert_eq!([brake.max_torque, brake.inertia], r[1..]);
            }
            // The rear angle does not enter.
            1 => near(driver.steering_for(r[1]).unwrap(), r[3]),
            // Kind 3 is a second driver, whose throttle passes its threshold of 0.2 from both sides.
            kind => {
                let driver = &mut drivers[kind as usize - 2];
                let steering = driver.steering_for(r[3]).unwrap();
                driver
                    .synchronize(r[1], r[2], r[3], r[4], |_, _| steering)
                    .unwrap();
                let out = driver.advance(reference(r[6]), r[5]).unwrap();
                near(out.steering, r[7]);
                near(out.throttle, r[8]);
                near(out.brake, r[9]);
            }
        }
    }
    assert_eq!(rows, [1, 16, 40, 4]);
    println!("driver {worst:e}");
}

#[test]
fn sedan_ai_driver_rejects_nonfinite_input() {
    let mut driver = AiDriver::sedan();
    assert!(driver.steering_for(f64::NAN).is_none());
    assert!(driver.steering_for(f64::INFINITY).is_none());
    driver.synchronize(0.1, 2., 0.1, 0., |a, _| a).unwrap();
    let target = driver.target_speed();
    assert!(driver
        .synchronize(0.2, f64::NAN, 0.1, 0., |a, _| a)
        .is_none());
    assert!(driver.advance(reference(1.), 0.).is_none());
    assert_eq!(driver.target_speed(), target);
}
