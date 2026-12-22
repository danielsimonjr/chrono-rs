//! Replay ChSpeedControllerPID (`src/tests/rust/vehicle-speed-controller.sh`):
//! resets, a speed that crosses and touches zero, uneven steps, a JSON and a
//! SetGains controller, and the text of the data collection.
use chrono_rs::{
    driver::SpeedController,
    kinematics::MovingFrame,
    math::{Frame, Quat, Vec3},
};

/// Closed-form arithmetic on values below 100: a few ulps. The quaternion is
/// normalized again on the Rust side, which moves the speed by 1e-16 relative.
const TOL: f64 = 1e-11;

const GAINS_JSON: &str = r#"{ "Gains": { "Kp": 0.4, "Ki": 0.125, "Kd": 0.03125 } }"#;

#[test]
fn speed_controller_matches_cpp() {
    let rows: Vec<Vec<&str>> = include_str!("vehicle-speed-controller.csv")
        .lines()
        .map(|l| l.split(',').collect())
        .collect();
    let mut json = SpeedController::from_json(GAINS_JSON).unwrap();
    let mut set = SpeedController::default();
    assert!(set.set_gains(0.8, -0.05, 0.02));
    let (mut steps, mut worst) = (0, 0.0f64);
    for row in rows.iter().filter(|r| r[0] != "9") {
        let x: Vec<f64> = row.iter().map(|s| s.parse().unwrap()).collect();
        let pid = if x[0] == 0. { &mut json } else { &mut set };
        let frame = MovingFrame {
            velocity: Vec3::new(x[10], x[11], x[12]),
            ..MovingFrame::from(Frame::new(
                Vec3::new(x[1], -2., 0.5),
                Quat::new(x[6], x[7], x[8], x[9]),
            ))
        };
        if x[2] == 1. {
            pid.reset(&frame).unwrap();
        }
        if x[0] == 0. && (x[1] == 5. || x[1] == 27.) {
            pid.start_data_collection();
        }
        if x[0] == 0. && x[1] == 13. {
            pid.stop_data_collection();
        }
        let output = pid.advance(&frame, x[13], x[4], x[5]).unwrap();
        assert_eq!(pid.is_data_collection_enabled(), x[3] == 1.);
        let [e, d, i] = pid.error_terms();
        for (j, (a, b)) in [output, pid.current_speed(), e, d, i]
            .iter()
            .zip(&x[14..19])
            .enumerate()
        {
            let err = (a - b).abs();
            assert!(
                err <= TOL * b.abs().max(1.),
                "row {}/{}, field {j}: {a} vs {b}",
                x[0],
                x[1]
            );
            worst = worst.max(err);
        }
        steps += 1;
    }
    assert_eq!(steps, 82);
    // The log text matches character for character.
    let log: Vec<String> = rows
        .iter()
        .filter(|r| r[0] == "9")
        .map(|r| r[2..].iter().map(|f| format!("{f}\t")).collect::<String>())
        .collect();
    assert_eq!(log.len(), 8 + 14);
    let text = json.output_text().unwrap();
    assert_eq!(text.lines().collect::<Vec<_>>(), log);
    assert!(set.output_text().is_none() && !set.is_data_available());
    eprintln!(
        "{steps} steps, {} log lines, largest error {worst:e}",
        log.len()
    );
}

#[test]
fn rejected_steps_leave_the_controller_unchanged() {
    let mut pid = SpeedController::new([1., 0.5, 0.25]).unwrap();
    let frame = MovingFrame {
        velocity: Vec3::new(2., 0., 0.),
        ..MovingFrame::default()
    };
    pid.advance(&frame, 3., 0., 0.1).unwrap();
    let before = (pid.error_terms(), pid.current_speed());
    assert!(pid.advance(&frame, 3., 0.1, 0.).is_none());
    assert!(pid.advance(&frame, 3., 0.1, -0.1).is_none());
    assert!(pid.advance(&frame, f64::NAN, 0.1, 0.1).is_none());
    let bad = MovingFrame {
        velocity: Vec3::new(f64::INFINITY, 0., 0.),
        ..frame
    };
    assert!(pid.advance(&bad, 3., 0.1, 0.1).is_none());
    assert!(pid.reset(&bad).is_none());
    assert_eq!((pid.error_terms(), pid.current_speed()), before);
    assert!(SpeedController::from_json(r#"{"Gains": {"Kp": 1, "Ki": 2}}"#).is_none());
}

#[test]
fn the_data_log_is_bounded() {
    // Rows past MAX_LOG_LINES are dropped, so repeated advances with data
    // collection on keep a bounded log.
    let mut pid = SpeedController::new([1., 0., 0.]).unwrap();
    let frame = MovingFrame::default();
    pid.start_data_collection();
    for i in 0..SpeedController::MAX_LOG_LINES + 3 {
        pid.advance(&frame, 1., i as f64, 0.1).unwrap();
    }
    let text = pid.output_text().unwrap();
    assert_eq!(text.lines().count(), SpeedController::MAX_LOG_LINES);
    assert!(text.len() <= SpeedController::MAX_LOG_LINES * 46);
    assert!(pid.is_data_collection_enabled());
}
