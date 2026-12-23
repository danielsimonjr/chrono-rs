//! The suspension test rig drivers replayed from the real Chrono classes
//! (src/tests/rust/suspension-rig-drivers.sh): ChSuspensionTestRigDataDriver on the
//! suspension test tables of data/vehicle and on suspension_rig_steering.dat, one row for each
//! call of Synchronize, and ChSuspensionTestRigInteractiveDriver through a script of key
//! actions and setter calls. The splines run through the same arithmetic as ChCubicSpline and
//! the key actions add the same steps in the same order, so the tolerance is 1e-13 relative to
//! max(1, |value|).
use chrono_rs::wheeled::{
    SuspensionRigDataDriver, SuspensionRigInputs, SuspensionRigInteractiveDriver,
};

const TOLERANCE: f64 = 1e-13;
const TABLES: [&str; 5] = [
    "data/vehicle/generic/suspensionTest/ST_inputs.dat",
    "data/vehicle/hmmwv/suspensionTest/ST_inputs.dat",
    "data/vehicle/mtv/suspensionTest/ST_inputs.dat",
    "data/vehicle/uaz/suspensionTest/ST_inputs.dat",
    "rust/tests/suspension_rig_steering.dat",
];

fn table(index: usize) -> String {
    let file = format!("{}/../{}", env!("CARGO_MANIFEST_DIR"), TABLES[index]);
    std::fs::read_to_string(&file).unwrap_or_else(|e| panic!("{file}: {e}"))
}

fn rows() -> Vec<Vec<f64>> {
    include_str!("suspension-rig-drivers.csv")
        .lines()
        .map(|line| line.split(',').map(|s| s.parse().unwrap()).collect())
        .collect()
}

fn compare(actual: &[f64], expected: &[f64], worst: &mut f64, what: &str) {
    assert_eq!(actual.len(), expected.len(), "{what}");
    for (k, (a, e)) in actual.iter().zip(expected).enumerate() {
        let error = (a - e).abs() / e.abs().max(1.);
        *worst = worst.max(error);
        assert!(error <= TOLERANCE, "{what} number {k}: {a} vs {e}");
    }
}

/// Apply one action of the generator script.
fn act(d: &mut SuspensionRigInteractiveDriver, action: usize, arg: f64) {
    let axle = d.active_axle();
    match action {
        0 => d.next_axle(),
        1 => d.previous_axle(),
        2 => d.increment_left(),
        3 => d.decrement_left(),
        4 => d.increment_right(),
        5 => d.decrement_right(),
        6 => d.increment_steering(),
        7 => d.decrement_steering(),
        8 => d.synchronize(arg).unwrap(),
        9 => d.set_displacement_delta(arg).unwrap(),
        10 => d.set_steering_delta(arg).unwrap(),
        11 => d.set_left(axle, arg, -0.5, 0.5).unwrap(),
        12 => d.set_right(axle, arg, -1., 1.).unwrap(),
        13 => d.set_steering(arg, -0.3, 0.8).unwrap(),
        _ => panic!("action {action}"),
    }
}

#[test]
fn drivers_match_the_real_classes() {
    let mut data: Option<(Vec<f64>, SuspensionRigDataDriver)> = None;
    let mut interactive: Option<(f64, SuspensionRigInteractiveDriver)> = None;
    let (mut worst, mut counts) = (0f64, [0usize; 2]);
    for r in rows() {
        let what = format!("{r:?}");
        let (axles, delay) = (r[2] as usize, r[3]);
        if r[0] == 0. {
            let key = r[1..4].to_vec();
            if data.as_ref().is_none_or(|(k, _)| *k != key) {
                let driver =
                    SuspensionRigDataDriver::from_text(&table(r[1] as usize), axles, delay);
                data = Some((key, driver.unwrap()));
            }
            let driver = &mut data.as_mut().unwrap().1;
            driver.synchronize(r[4]).unwrap();
            compare(
                &driver.inputs().to_numbers(delay),
                &r[4..],
                &mut worst,
                &what,
            );
            counts[0] += 1;
        } else {
            if interactive.as_ref().is_none_or(|(case, _)| *case != r[1]) {
                let driver = SuspensionRigInteractiveDriver::new(axles, delay).unwrap();
                interactive = Some((r[1], driver));
            }
            let driver = &mut interactive.as_mut().unwrap().1;
            for _ in 0..r[5] as usize {
                act(driver, r[4] as usize, r[6]);
            }
            let mut actual = vec![driver.active_axle() as f64, driver.left(), driver.right()];
            actual.extend(driver.inputs().to_numbers(delay));
            compare(&actual, &r[7..], &mut worst, &what);
            counts[1] += 1;
        }
    }
    assert_eq!(counts, [540, 112]);
    println!("suspension rig drivers: {counts:?} rows, largest relative error {worst:.3e}");
}

#[test]
fn steering_table_is_sorted_unclamped_and_ends_at_the_bad_row() {
    let mut d = SuspensionRigDataDriver::from_text(&table(4), 2, 0.).unwrap();
    // The row "x ..." ends the read: the last row is the one at 4 s, not at 5 s.
    assert_eq!(d.last_time(), 4.);
    // The row at 2 s comes first in the file; after sorting it is a knot.
    d.synchronize(2.).unwrap();
    let i = d.inputs();
    assert!(
        (i.steering - 1.4).abs() < 1e-12,
        "steering beyond 1 is kept"
    );
    assert!((i.right[1] - 0.).abs() < 1e-12 && (i.left[1] - 0.1).abs() < 1e-12);
}

#[test]
fn rejected_calls_keep_the_state() {
    let mut d = SuspensionRigDataDriver::from_text(&table(1), 2, 0.5).unwrap();
    d.synchronize(1.3).unwrap();
    let before = d.inputs().clone();
    assert!(d.synchronize(f64::NAN).is_none());
    assert_eq!(d.inputs(), &before);
    // Two axles need six numbers per row; the generic table has four.
    assert!(SuspensionRigDataDriver::from_text(&table(0), 2, 0.).is_none());
    let mut i = SuspensionRigInteractiveDriver::new(3, 0.).unwrap();
    i.increment_left();
    let before = i.inputs().clone();
    assert!(i.set_left(3, 0.2, -1., 1.).is_none());
    assert!(i.set_steering(0.2, 1., -1.).is_none());
    assert!(i.synchronize(f64::INFINITY).is_none());
    assert!(i.set_displacement_delta(f64::NAN).is_none());
    assert_eq!(i.inputs(), &before);
    assert_eq!(i.displacement_delta(), 0.01);
}

/// `ChSuspensionTestRigDataDriver::Initialize` reads each row with `std::istream >> double`,
/// which takes the longest numeric prefix of a token: `-0.1abc` in the last column gives
/// -0.1 and `0.5.3` gives 0.5 and 0.3. The last times are those of the compiled class
/// (a probe of `Initialize` on each table).
#[test]
fn data_driver_reads_rows_as_the_stream_of_chrono() {
    for (text, last) in [
        ("0 0 0 0\n1 0.5 0.2 -0.1abc\n2 1 1 1\n", 2.),
        ("0 0 0 0\n1 0.5.3 0.2\n2 1 1 1\n", 2.),
        ("0 0 0 0\n1 nan 0 0\n2 1 1 1\n", 0.),
        ("0 0 0 0\r\n1 0.5 0.2 0.1\r\n2 1 1 1\r\n", 2.),
    ] {
        let driver = SuspensionRigDataDriver::from_text(text, 1, 0.).unwrap();
        assert_eq!(driver.last_time(), last, "{text:?}");
    }
}

/// `ChSuspensionTestRigDriver::Log` of the compiled class for two axles after
/// `SetDisplacementLeft(1, 0.123456789)`, `SetDisplacementRight(0, -1e-7)` and
/// `SetSteering(1.0 / 3)`, at three times.
#[test]
fn log_line_matches_the_compiled_text() {
    let mut driver = SuspensionRigInteractiveDriver::new(2, 0.).unwrap();
    driver.set_left(1, 0.123456789, -1., 1.).unwrap();
    driver.set_right(0, -1e-7, -1., 1.).unwrap();
    driver.set_steering(1. / 3., -1., 1.).unwrap();
    let inputs = driver.inputs();
    assert_eq!(
        SuspensionRigInputs::LOG_HEADER,
        "Time\tDisplLeft\tDisplRight\tSteering\n"
    );
    for (time, line) in [
        (0.5, "0.5\t0.333333\t0\t-1e-07\t0.123457\t0\t\n"),
        (
            123456789.,
            "1.23457e+08\t0.333333\t0\t-1e-07\t0.123457\t0\t\n",
        ),
        (1e-5, "1e-05\t0.333333\t0\t-1e-07\t0.123457\t0\t\n"),
    ] {
        assert_eq!(inputs.log_line(time), line);
    }
}
