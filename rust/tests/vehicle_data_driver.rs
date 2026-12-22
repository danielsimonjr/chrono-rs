//! Replay ChDataDriver (`src/tests/rust/vehicle-data-driver.sh`): the file
//! constructor with manual and automatic transmissions, a read that stops at
//! the first bad line, values outside the pedal ranges, CRLF endings and the
//! entry constructor with unsorted, repeated times. The table is the result
//! on Linux (compiled_quirks); the default skips the empty CRLF line of
//! case 5.
use chrono_rs::driver::{DataDriver, DriverInputs, MAX_DATA_ENTRIES};

/// Linear interpolation of values below 10: a few ulps.
const TOL: f64 = 1e-14;

/// Identical to TEXTS in the generator. Odd cases use an automatic
/// transmission (four columns), even cases a manual one (five columns).
const TEXTS: [&str; 13] = [
    "0 0 0 0 0\n\n1 0.5 0.25 0 0.5x\n2.5 -0.5 1 0 1\n3 0 0\n4 1 1 1 1\n",
    "0 0.1 0 1\n1 0.2 0.5 0 7 8\n2 -0.3 1 0\n3 abc 0 0\n4 1 1 1\n",
    "+0 1.5 -0.25 2 -1\n.5 -2 1e-1 5. 0.75\n1.25E+0 0 0.5 0.5 0.5\n",
    "0 0 0 0\n1 1 1 1\n   \n2 0 0 0\n",
    "0 0 0 0\n1 1 1 1\n",
    "0 0 0.5 0\r\n1 0.5 1 0\r\n\r\n2 1 1 1\r\n",
    "0 0 0 0 0\n1 0 1 0 1\n2 0 1e999 0 0\n3 0 0 0 0\n",
    "0 0 0 0\n1 0.2 0.4 0\n1 0.6 0.8 0.2\n2 1 1 1\n",
    "0 0 0 0 0\n1 0 1 0 1\n2 0 1e 0 0\n3 0 0 0 0\n",
    "0 0 0 0\n1 inf 0 0\n2 0 0 0\n",
    "0 0 0 0 0\n1 0x1 0 0 0\n",
    "+.5 -.5e1 1.e-1 1e-400\n\x0b1\x0c 2 3 4\n",
    "0 0 0 0 0\n2 1 1 1 1\n1 0.5 0.5 0.5 0.5\n3 1 0 0 0\n",
];

fn entries() -> Vec<(f64, DriverInputs)> {
    [
        [2., 0.5, 0.5, 0., 0.],
        [0., 0., 0., 1., 1.],
        [1., -0.5, 1., 0., 0.],
        [1., 0.25, 0.75, 0.25, 0.5],
        [3., 1., 0., 0., 0.25],
    ]
    .into_iter()
    .map(|[t, steering, throttle, brake, clutch]| {
        (
            t,
            DriverInputs {
                steering,
                throttle,
                brake,
                clutch,
            },
        )
    })
    .collect()
}

fn values(u: DriverInputs) -> [f64; 4] {
    [u.steering, u.throttle, u.brake, u.clutch]
}

#[test]
fn data_driver_matches_cpp() {
    let drivers: Vec<Option<DataDriver>> = TEXTS
        .iter()
        .enumerate()
        // The table is the result of Chrono on Linux, where the empty CRLF
        // line of case 5 ends the read: compiled_quirks.
        .map(|(c, text)| DataDriver::parse_with(text, c % 2 == 1, true, true))
        .chain([DataDriver::new(entries())])
        .collect();
    let (mut rows, mut worst) = (0, 0.0f64);
    for line in include_str!("vehicle-data-driver.csv").lines() {
        let x: Vec<f64> = line.split(',').map(|s| s.parse().unwrap()).collect();
        let driver = drivers[x[0] as usize].as_ref();
        let i = x[2] as usize;
        let (actual, expected) = match x[1] as u8 {
            2 => {
                assert_eq!(driver.map_or(0, |d| d.entries().len()), i, "case {}", x[0]);
                rows += 1;
                continue;
            }
            0 => {
                let (t, u) = driver.unwrap().entries()[i];
                (
                    [t, values(u)[0], values(u)[1], values(u)[2], values(u)[3]],
                    &x[3..],
                )
            }
            _ => {
                let u = values(driver.unwrap().sample(x[3]).unwrap());
                ([x[3], u[0], u[1], u[2], u[3]], &x[3..])
            }
        };
        for (j, (a, b)) in actual.iter().zip(expected).enumerate() {
            let err = (a - b).abs();
            assert!(err <= TOL, "{line}: field {j}: {a} vs {b}");
            worst = worst.max(err);
        }
        rows += 1;
    }
    assert_eq!(rows, 230);
    eprintln!("{rows} rows, largest error {worst:e}");
}

#[test]
fn empty_crlf_line_is_skipped_as_documented() {
    // ChDataDriver.cpp:48 skips an empty line. With CRLF line ends the
    // empty line holds '\r' on Linux, where the read stops there (the
    // table); on Windows it is empty and skipped. The default skips it.
    let driver = DataDriver::parse(TEXTS[5], true, true).unwrap();
    let times: Vec<f64> = driver.entries().iter().map(|e| e.0).collect();
    assert_eq!(times, [0., 1., 2.]);
    assert_eq!(values(driver.entries()[2].1), [1., 1., 1., 0.]);
    // Every other case reads the same in both modes; a line of blanks
    // still ends the read, as on every platform.
    for (c, text) in TEXTS.iter().enumerate().filter(|&(c, _)| c != 5) {
        let entries =
            |q| DataDriver::parse_with(text, c % 2 == 1, true, q).map(|d| d.entries().to_vec());
        assert_eq!(entries(false), entries(true), "case {c}");
    }
    let quirk = DataDriver::parse_with(TEXTS[5], true, true, true).unwrap();
    assert_eq!(quirk.entries().len(), 2);
    // A CRLF line of blanks is not empty on Windows either.
    let blanks = DataDriver::parse("0 0 0 0\r\n \r\n1 1 1 1\r\n", true, true).unwrap();
    assert_eq!(blanks.entries().len(), 1);
}

#[test]
fn invalid_data_is_rejected() {
    // No entry before the first bad line, or a non-finite value.
    assert!(DataDriver::parse("x 0 0 0\n1 0 0 0", true, false).is_none());
    assert!(DataDriver::parse("\n\n", false, false).is_none());
    let mut bad = entries();
    bad[2].1.brake = f64::NAN;
    assert!(DataDriver::new(bad).is_none());
    assert!(DataDriver::new(Vec::new()).is_none());
    let driver = DataDriver::new(entries()).unwrap();
    assert!(driver.sample(f64::NAN).is_none());
}

#[test]
fn entry_count_is_bounded() {
    // One more entry than MAX_DATA_ENTRIES is rejected, from a file or from
    // entries; the read stops at the first entry past the limit.
    let line = "0 0 0 0\n";
    let full = line.repeat(MAX_DATA_ENTRIES);
    let driver = DataDriver::parse(&full, true, false).unwrap();
    assert_eq!(driver.entries().len(), MAX_DATA_ENTRIES);
    assert!(DataDriver::parse(&(full + line), true, false).is_none());
    let one = entries()[0];
    assert!(DataDriver::new(vec![one; MAX_DATA_ENTRIES + 1]).is_none());
}
