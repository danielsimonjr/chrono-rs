//! The track test rig drivers replayed from the real Chrono classes
//! (src/tests/rust/track-rig.sh): ChTrackTestRigDataDriver and ChTrackTestRigRoadDriver on the
//! M113 and M113_RS rig files, one row for each call of Synchronize. The splines run through
//! the same arithmetic as ChCubicSpline, so the tolerance is 1e-13 relative to max(1, |value|).
use chrono_rs::driveline::track::{TestRigDataDriver, TestRigRoadDriver};
use std::collections::BTreeMap;

const TOLERANCE: f64 = 1e-13;
const INPUTS: [&str; 4] = [
    "M113/test_rig/TTR_inputs.dat",
    "M113/test_rig/TTR_inputs2.dat",
    "M113_RS/test_rig/TTR_inputs.dat",
    "M113_RS/test_rig/TTR_inputs2.dat",
];
const ROADS: [&str; 2] = [
    "M113/test_rig/TTR_road.dat",
    "M113_RS/test_rig/TTR_road.dat",
];
const LOCATIONS: [f64; 5] = [0.655, 1.322, 1.989, 2.656, 3.322];

fn data(path: &str) -> String {
    let file = format!("{}/../data/vehicle/{path}", env!("CARGO_MANIFEST_DIR"));
    std::fs::read_to_string(&file).unwrap_or_else(|e| panic!("{file}: {e}"))
}

enum Driver {
    Data(Box<TestRigDataDriver>),
    Road(Box<TestRigRoadDriver>),
}

#[test]
fn drivers_match_the_real_classes() {
    let mut drivers: BTreeMap<String, Driver> = BTreeMap::new();
    let (mut worst, mut counts) = (0f64, [0usize; 2]);
    for line in include_str!("track-rig.csv").lines() {
        let r: Vec<f64> = line.split(',').map(|s| s.parse().unwrap()).collect();
        let group = r[0] as usize;
        let file = r[1] as usize;
        let posts = r[2] as usize;
        let (key, head) = if group == 0 {
            (format!("0 {file} {}", r[3]), 4)
        } else {
            (format!("1 {file} {} {}", r[3], r[4]), 5)
        };
        counts[group] += 1;
        let driver = drivers.entry(key).or_insert_with(|| {
            if group == 0 {
                let text = data(INPUTS[file]);
                let columns = text.lines().next().unwrap().split_whitespace().count();
                assert_eq!(columns - 2, posts);
                Driver::Data(Box::new(
                    TestRigDataDriver::from_text(&text, posts, r[3]).unwrap(),
                ))
            } else {
                let text = data(ROADS[file]);
                let mut driver =
                    TestRigRoadDriver::from_text(&text, r[3], &LOCATIONS, r[4]).unwrap();
                driver.compiled_quirks = true;
                Driver::Road(Box::new(driver))
            }
        });
        let delay = if group == 0 { r[3] } else { r[4] };
        let (time, expected) = (r[head], &r[head..]);
        let actual = match driver {
            Driver::Data(d) => {
                d.synchronize(time).unwrap();
                d.inputs().to_numbers(delay)
            }
            Driver::Road(d) => {
                d.synchronize(time).unwrap();
                d.inputs().to_numbers(delay)
            }
        };
        assert_eq!(actual.len(), expected.len(), "{line}");
        for (k, (a, e)) in actual.iter().zip(expected).enumerate() {
            let error = (a - e).abs() / e.abs().max(1.);
            worst = worst.max(error);
            assert!(error <= TOLERANCE, "row {line} number {k}: {a} vs {e}");
        }
    }
    assert_eq!(counts, [160, 192]);
    println!("track rig: {counts:?} rows, largest relative error {worst:.3e}");
}

#[test]
fn data_driver_holds_the_documented_behaviour() {
    let text = "0 0 0 0\n1 2 4 0.5\n2 2 4 2\n";
    let mut driver = TestRigDataDriver::from_text(text, 2, 1.).unwrap();
    // Before the delay everything is zero and the driver has not started.
    driver.synchronize(0.5).unwrap();
    let inputs = driver.inputs();
    assert_eq!(inputs.displacement, [0., 0.]);
    assert!(!inputs.started(driver.delay()) && !inputs.ended);
    // At the second row of the table (time 2 minus delay 1) the values are those of the row.
    driver.synchronize(2.).unwrap();
    assert!((driver.inputs().displacement[0] - 2.).abs() < 1e-12);
    assert!((driver.inputs().throttle - 0.5).abs() < 1e-12);
    // The throttle is clamped into [0, 1] after the interpolation.
    driver.synchronize(3.).unwrap();
    assert!(driver.inputs().throttle <= 1.);
    // Past the last row the last values stay, the speeds are zero and the end flag stays set.
    driver.synchronize(9.).unwrap();
    assert!(driver.inputs().ended);
    assert_eq!(driver.inputs().displacement, [2., 4.]);
    assert_eq!(driver.inputs().speed, [0., 0.]);
    driver.synchronize(1.5).unwrap();
    assert!(driver.inputs().ended);
    // The rows are sorted by time.
    let shuffled = "2 2 4 2\n0 0 0 0\n1 2 4 0.5\n";
    let mut sorted = TestRigDataDriver::from_text(shuffled, 2, 1.).unwrap();
    sorted.synchronize(2.).unwrap();
    assert!((sorted.inputs().displacement[0] - 2.).abs() < 1e-12);
}

#[test]
fn data_driver_stops_reading_at_the_first_short_row() {
    // The third row has no throttle: the table has two rows, so time 1.5 is past the end.
    let text = "0 0 0\n1 1 1\n2 2\n3 3 3\n";
    let mut driver = TestRigDataDriver::from_text(text, 1, 0.).unwrap();
    driver.synchronize(1.5).unwrap();
    assert!(driver.inputs().ended);
    assert_eq!(driver.inputs().displacement, [1.]);
}

#[test]
fn rows_are_read_as_the_istream_of_chrono() {
    // `iss >> double` takes the longest numeric prefix: "0.5.25" gives 0.5 and 0.25, so the second row is time 1,
    // displacement 0.5 and throttle 0.25, and the table has three rows (ChTrackTestRigDataDriver.cpp:79-87).
    let text = "0 0 0\n1 0.5.25\n2 1 1\n";
    let mut driver = TestRigDataDriver::from_text(text, 1, 0.).unwrap();
    driver.synchronize(1.).unwrap();
    assert_eq!(driver.inputs().displacement, [0.5]);
    assert_eq!(driver.inputs().throttle, 0.25);
    assert!(!driver.inputs().ended);
    // The road driver reads "1-1" as 1 and -1.
    let mut road = TestRigRoadDriver::from_text("0 0\n1-1\n2 0\n", 1., &[0.], 0.).unwrap();
    road.synchronize(1.).unwrap();
    assert_eq!(road.inputs().displacement, [-1.]);
}

#[test]
fn tables_hold_at_most_2_pow_18_numbers() {
    use chrono_rs::driveline::track::MAX_TABLE_NUMBERS;
    assert_eq!(MAX_TABLE_NUMBERS, 1 << 18);
    let table = |rows: usize| (0..rows).map(|i| format!("{i} 0 0\n")).collect::<String>();
    let most = MAX_TABLE_NUMBERS / 3;
    assert!(TestRigDataDriver::from_text(&table(most), 1, 0.).is_some());
    assert!(TestRigDataDriver::from_text(&table(most + 1), 1, 0.).is_none());
    let road = |rows: usize| (0..rows).map(|i| format!("{i} 0\n")).collect::<String>();
    assert!(TestRigRoadDriver::from_text(&road(MAX_TABLE_NUMBERS / 2), 1., &[0.], 0.).is_some());
    assert!(
        TestRigRoadDriver::from_text(&road(MAX_TABLE_NUMBERS / 2 + 1), 1., &[0.], 0.).is_none()
    );
    assert!(TestRigDataDriver::from_text("0 0 0\n", usize::MAX, 0.).is_none());
}

#[test]
fn road_driver_holds_the_documented_behaviour() {
    let road = "0 0\n1 1\n2 0\n3 -1\n4 0\n";
    let mut driver = TestRigRoadDriver::from_text(road, 1., &[0., 1.5, 10.], 0.5).unwrap();
    // Before the delay the inputs are zero and the driver has not ended.
    driver.synchronize(0.25).unwrap();
    assert_eq!(driver.inputs().displacement, [0., 0., 0.]);
    assert!(!driver.inputs().started(0.5) && !driver.inputs().ended);
    // The second post is on the road at 2.0 + 1.5 - 0.5 = 3.0 m... its height follows the spline.
    driver.synchronize(1.5).unwrap();
    let inputs = driver.inputs();
    assert!((inputs.displacement[1] - 0.).abs() < 1.5);
    assert_eq!(inputs.displacement[2], 0.);
    assert!(!inputs.ended);
    assert_eq!(inputs.throttle, 0.);
    // The speeds are zero when the posts are off the profile.
    assert!(driver.inputs().speed[0] != 0.);
    driver.synchronize(100.).unwrap();
    assert_eq!(driver.inputs().speed, [0.; 3]);
    assert!(driver.inputs().ended);
    // The end flag follows the posts: it clears again for an earlier time.
    driver.synchronize(1.).unwrap();
    assert!(!driver.inputs().ended);
}

/// The speed is the rate of change of the displacement. The C++ code gives the slope of the
/// road, which is the same number only at a road speed of 1 m/s, and keeps it off the profile.
#[test]
fn road_driver_speed_is_the_rate_of_the_displacement() {
    let road = "0 0\n1 1\n2 0\n3 -1\n4 0\n";
    let h = 1e-6;
    for speed in [2.5, -1.5] {
        let start = if speed > 0. { 0.3 } else { 3.25 };
        let mut driver = TestRigRoadDriver::from_text(road, speed, &[start], 0.).unwrap();
        let mut at = |time: f64| {
            driver.synchronize(time).unwrap();
            (driver.inputs().displacement[0], driver.inputs().speed[0])
        };
        let rate = (at(0.5 + h).0 - at(0.5 - h).0) / (2. * h);
        assert!((at(0.5).1 - rate).abs() < 1e-8 && rate.abs() > 0.1);
        assert_eq!(at(100.), (0., 0.));
        let mut quirk = driver.clone();
        quirk.compiled_quirks = true;
        quirk.synchronize(0.5).unwrap();
        let slope = quirk.inputs().speed[0];
        assert!((slope * speed - rate).abs() < 1e-8);
        quirk.synchronize(100.).unwrap();
        assert_eq!(quirk.inputs().speed[0], slope);
    }
}

#[test]
fn drivers_reject_bad_input() {
    for text in [
        "",
        "\n",
        "a b c\n",
        "1 2\n",
        "1 inf 3\n",
        "nan 1 2\n",
        "0 0 0\n0 1 1\n",
    ] {
        assert!(
            TestRigDataDriver::from_text(text, 1, 0.).is_none(),
            "{text:?}"
        );
    }
    let table = "0 0 0\n1 1 1\n";
    assert!(TestRigDataDriver::from_text(table, 0, 0.).is_none());
    assert!(TestRigDataDriver::from_text(table, 1, f64::NAN).is_none());
    let mut driver = TestRigDataDriver::from_text(table, 1, 0.).unwrap();
    assert!(driver.synchronize(f64::NAN).is_none());
    for text in ["", "1\n", "0 0\n", "x y\n", "0 0\n0 1\n", "1 0\n0 1\n"] {
        assert!(
            TestRigRoadDriver::from_text(text, 1., &[0.], 0.).is_none(),
            "{text:?}"
        );
    }
    let road = "0 0\n1 1\n2 0\n";
    assert!(TestRigRoadDriver::from_text(road, 1., &[], 0.).is_none());
    assert!(TestRigRoadDriver::from_text(road, f64::INFINITY, &[0.], 0.).is_none());
    assert!(TestRigRoadDriver::from_text(road, 1., &[f64::NAN], 0.).is_none());
    assert!(TestRigRoadDriver::from_text(road, 1., &[0.], f64::NAN).is_none());
    let mut driver = TestRigRoadDriver::from_text(road, 1., &[0.], 0.).unwrap();
    assert!(driver.synchronize(f64::INFINITY).is_none());
}
