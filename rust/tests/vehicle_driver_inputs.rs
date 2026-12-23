//! Replay the ChDriver input setters and the ASCII checkpoint against the C++ table.
use chrono_rs::vehicle_core::{DriverCommands, LOG_HEADER};

/// Clamping copies values and the checkpoint goes through six-digit text:
/// exact comparison.
fn rows() -> Vec<Vec<f64>> {
    include_str!("vehicle-driver-inputs.csv")
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect()
}

fn values(d: &DriverCommands) -> [f64; 4] {
    let i = d.inputs();
    [i.steering, i.throttle, i.brake, i.clutch]
}

#[test]
fn setters_and_checkpoint_match_cpp() {
    let rows = rows();
    assert_eq!(rows.len(), 9);
    let mut d = DriverCommands::default();
    for r in &rows {
        assert!(
            d.set_steering(r[1])
                && d.set_throttle(r[2])
                && d.set_braking(r[3])
                && d.set_clutch(r[4])
        );
        let v = values(&d);
        for (a, e) in v.iter().zip(&r[5..9]) {
            // Same value and the same sign of zero.
            assert_eq!(a.to_bits(), e.to_bits(), "step {}", r[0]);
        }
        let mut copy = DriverCommands::default();
        assert!(copy.read_checkpoint(&d.checkpoint_text()));
        for (a, e) in values(&copy).iter().zip(&r[9..13]) {
            assert_eq!(
                a.to_bits(),
                e.to_bits(),
                "checkpoint step {} {:?}",
                r[0],
                d.checkpoint_text()
            );
        }
    }
}

#[test]
fn text_formats_and_rejections() {
    assert_eq!(LOG_HEADER, "Time\tSteering\tThrottle\tBraking\tClutch\n");
    let mut d = DriverCommands::default();
    assert!(d.set_steering(1. / 3.) && d.set_clutch(1e-7));
    assert_eq!(d.log_line(12.25), "12.25\t0.333333\t0\t0\t1e-07\n");
    assert_eq!(d.checkpoint_text(), "0 0.333333 0 1e-07\n");
    let before = d;
    for bad in [f64::NAN, -f64::NAN] {
        assert!(
            !d.set_steering(bad)
                && !d.set_throttle(bad)
                && !d.set_braking(bad)
                && !d.set_clutch(bad)
        );
    }
    for text in [
        "",
        "1 2 3",
        "1 2 x 4",
        "1 2 3 inf",
        "1 2 3 nan",
        &"1 ".repeat(3000),
    ] {
        assert!(!d.read_checkpoint(text), "{text}");
    }
    assert_eq!(d, before);
    // Values are stored without clamping, as ReadCheckpoint does.
    assert!(d.read_checkpoint("  2 -3\t4 5 extra\n0 0 0 0"));
    assert_eq!(values(&d), [-3., 2., 4., 5.]);

    // ReadCheckpoint reads each value as `std::istream >> double`: a number
    // followed by other text is read, as in C++, and the rest is ignored.
    assert!(d.read_checkpoint("0.5 0.25 0.1 0.2junk\n"));
    assert_eq!(values(&d), [0.25, 0.5, 0.1, 0.2]);
    assert!(d.read_checkpoint("+.5 1e-1 2. -0"));
    assert_eq!(values(&d), [0.1, 0.5, 2., -0.]);
    let before = d;
    for text in ["1,2 3 4 5", "0x1p3 0 0 0", "1 2 3 1e999"] {
        assert!(!d.read_checkpoint(text), "{text}");
    }
    assert_eq!(d, before);
}
