//! The log of the track test rig driver (src/tests/rust/track-rig-log.sh): the header that
//! `ChTrackTestRigDriver::LogInit` writes and the lines that `Log` appends after `Synchronize`
//! of the real ChTrackTestRigDataDriver on the M113 driver table, five posts and a delay of
//! 0.02 s, at times before the delay, on the table, with seven significant digits and after
//! the last row. The text must match byte for byte.
use chrono_rs::driveline::track::TestRigDataDriver;

const TIMES: [f64; 12] = [
    0.0, 0.01, 0.02, 0.0213, 0.05, 0.1234567, 0.4, 1.0, 2.5, 5.0, 5.02, 7.0,
];

fn table() -> String {
    std::fs::read_to_string(format!(
        "{}/../data/vehicle/M113/test_rig/TTR_inputs.dat",
        env!("CARGO_MANIFEST_DIR")
    ))
    .unwrap()
}

#[test]
fn log_matches_the_compiled_driver() {
    let expected = include_str!("track-rig-log.txt");
    let mut driver = TestRigDataDriver::from_text(&table(), 5, 0.02).unwrap();
    let mut log = driver.inputs().log_header();
    assert_eq!(
        log,
        "Time\tDispl0\tDispl1\tDispl2\tDispl3\tDispl4\tThrottle\n"
    );
    for t in TIMES {
        driver.synchronize(t).unwrap();
        log.push_str(&driver.inputs().log_line(t));
    }
    for (got, want) in log.lines().zip(expected.lines()) {
        assert_eq!(got, want);
    }
    assert_eq!(log, expected);
}

// The header follows the post count, and a line carries the throttle last.
#[test]
fn log_follows_the_posts_and_the_throttle() {
    let text = "0 0.5 1\n1 0.25 0.75\n";
    let mut driver = TestRigDataDriver::from_text(text, 1, 0.).unwrap();
    assert_eq!(driver.inputs().log_header(), "Time\tDispl0\tThrottle\n");
    driver.synchronize(2.).unwrap();
    assert_eq!(driver.inputs().log_line(2.), "2\t0.25\t0.75\n");
}
