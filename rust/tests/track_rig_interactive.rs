//! The track test rig interactive driver replayed from the real Chrono class
//! (src/tests/rust/track-rig-interactive.sh): ChTrackTestRigInteractiveDriver with one,
//! two and five posts and two delays, through a script of key actions that wraps the
//! active post both ways, drives a post and the throttle into both clamps, changes both
//! steps (zero, negative, larger than the range and below the rounding of the input),
//! and synchronizes before, at and after the delay. Each step is one IEEE addition and
//! one clamp, done in the same order as in C++, so the tolerance is zero: every number
//! must be equal to its 17-digit text.
use chrono_rs::driveline::track::TestRigInteractiveDriver;

const TOLERANCE: f64 = 0.;

fn act(driver: &mut TestRigInteractiveDriver, op: u8, arg: f64) -> Option<()> {
    match op {
        0 => driver.next_post(),
        1 => driver.previous_post(),
        2 => driver.increase_post(),
        3 => driver.decrease_post(),
        4 => driver.increase_throttle(),
        5 => driver.decrease_throttle(),
        6 => return driver.synchronize(arg),
        7 => return driver.set_displacement_delta(arg),
        8 => return driver.set_throttle_delta(arg),
        _ => return None,
    }
    Some(())
}

fn numbers(driver: &TestRigInteractiveDriver) -> Vec<f64> {
    let inputs = driver.inputs();
    let message = driver.info_message();
    let named: f64 = message.rsplit(' ').next().unwrap().parse().unwrap();
    let mut out = vec![
        inputs.time,
        f64::from(inputs.started(driver.delay())),
        f64::from(inputs.ended),
        inputs.throttle,
        driver.current_post() as f64,
        driver.post(),
        named,
    ];
    out.extend(&inputs.displacement);
    out.extend(&inputs.speed);
    out
}

#[test]
fn interactive_driver_matches_the_real_class() {
    let mut driver: Option<(usize, TestRigInteractiveDriver)> = None;
    let (mut rows, mut cases, mut worst) = (0, 0, 0f64);
    let mut clamps = [false; 4];
    for line in include_str!("track-rig-interactive.csv").lines() {
        let r: Vec<f64> = line.split(',').map(|s| s.parse().unwrap()).collect();
        let (case, posts, delay) = (r[0] as usize, r[1] as usize, r[2]);
        if driver.as_ref().is_none_or(|(c, _)| *c != case) {
            let mut fresh = TestRigInteractiveDriver::new(posts, delay).unwrap();
            fresh.compiled_quirks = true;
            driver = Some((case, fresh));
            cases += 1;
        }
        let d = &mut driver.as_mut().unwrap().1;
        for _ in 0..r[4] as usize {
            act(d, r[3] as u8, r[5]).unwrap();
        }
        let expected = &r[6..];
        let got = numbers(d);
        assert_eq!(got.len(), expected.len(), "{line}");
        for (k, (a, b)) in got.iter().zip(expected).enumerate() {
            let error = (a - b).abs();
            worst = worst.max(error);
            assert!(error <= TOLERANCE, "row {rows} number {k}: {a} vs {b}");
        }
        clamps[0] |= expected[3] == 1.;
        clamps[1] |= expected[3] == -1.;
        clamps[2] |= expected[5] == 1.;
        clamps[3] |= expected[5] == -1.;
        rows += 1;
    }
    assert_eq!((cases, rows), (6, 366));
    assert_eq!(clamps, [true; 4]);
    println!("track rig interactive: {rows} rows, largest error {worst:e}");
}

#[test]
fn info_message_names_the_active_post() {
    let mut driver = TestRigInteractiveDriver::new(3, 0.).unwrap();
    assert_eq!(driver.info_message(), "Active post: 0");
    driver.previous_post();
    assert_eq!(driver.current_post(), 2);
    assert_eq!(driver.info_message(), "Active post: 2");
    driver.compiled_quirks = true;
    assert_eq!(driver.info_message(), "Active post: 0");
}

#[test]
fn defaults_and_started() {
    let mut driver = TestRigInteractiveDriver::new(2, 0.5).unwrap();
    assert_eq!(driver.displacement_delta(), 1. / 250.);
    assert_eq!(driver.throttle_delta(), 1. / 50.);
    assert_eq!(driver.inputs().time, 0.);
    assert!(!driver.inputs().started(driver.delay()));
    driver.synchronize(0.5).unwrap();
    assert!(
        !driver.inputs().started(driver.delay()),
        "Started is strict"
    );
    driver.synchronize(0.5000000000000001).unwrap();
    assert!(driver.inputs().started(driver.delay()));
    assert!(!driver.inputs().ended);
}

#[test]
fn rejections_leave_the_state_unchanged() {
    assert!(TestRigInteractiveDriver::new(0, 0.).is_none());
    assert!(TestRigInteractiveDriver::new(1, f64::NAN).is_none());
    assert!(TestRigInteractiveDriver::new(1, f64::INFINITY).is_none());
    let mut driver = TestRigInteractiveDriver::new(2, 0.).unwrap();
    driver.increase_post();
    driver.synchronize(1.).unwrap();
    let before = driver.inputs().clone();
    for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert!(driver.set_displacement_delta(bad).is_none());
        assert!(driver.set_throttle_delta(bad).is_none());
        assert!(driver.synchronize(bad).is_none());
    }
    assert_eq!(driver.inputs(), &before);
    assert_eq!(driver.displacement_delta(), 1. / 250.);
    assert_eq!(driver.throttle_delta(), 1. / 50.);
}
