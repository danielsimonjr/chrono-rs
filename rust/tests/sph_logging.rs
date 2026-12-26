//! Replays sph-logging.csv: the CountLogger and QuantityLogger of the unchanged SphUtilsLogging.cuh, and PrintStats and
//! PrintTimeSteps of ChFsiFluidSystemSPH.cpp (src/tests/rust/sph-logging.sh).
//!
//! Tolerance, declared before the comparison: texts and numbers are equal bit for bit.
use chrono_rs::sph::isph::{Means, Solve, StepText};
use chrono_rs::sph::logging::{
    all_stats_text, CountLogger, QuantityLogger, QuantityStats, SizeStats, ValuesError, MAX_NAMES,
    MAX_NAME_BYTES, MAX_VALUES,
};

type Row<'a> = Vec<&'a str>;

fn text(codes: &[&str]) -> String {
    let bytes = codes.iter().map(|c| c.parse().unwrap()).collect();
    String::from_utf8(bytes).unwrap()
}

#[test]
fn replay_matches_the_compiled_loggers() {
    let rows: Vec<Row> = include_str!("sph-logging.csv")
        .lines()
        .map(|l| l.split(',').collect())
        .collect();
    let names: Vec<String> = (rows.iter().filter(|r| r[0] == "0"))
        .map(|r| text(&r[2..]))
        .collect();
    let (mut c, mut q) = (CountLogger::default(), QuantityLogger::default());
    let mut extra = String::new();
    let mut asked: Vec<&str> = Vec::new();
    let mut checks = 0;
    let mut step = String::new();
    for r in &rows {
        let int = |i: usize| r[i].parse::<usize>().unwrap();
        let real = |i: usize| r[i].parse::<f64>().unwrap();
        checks += 1;
        match r[0] {
            "0" => {}
            "1" => {
                let (name, v) = (names[int(3)].as_str(), real(4));
                let done = match (r[1], r[2]) {
                    ("0", "0") => c.add_count(name, v as i64),
                    ("0", "1") => c.increment(name, v as i64),
                    ("0", "2") => c.set_value(name, v as i64),
                    ("0", "3") => c.increment(name, 1),
                    ("1", "0") => q.add_value(name, v),
                    ("1", "1") => q.increment(name, v),
                    ("1", "2") => q.set_value(name, v, true),
                    ("1", "3") => q.increment(name, 1.),
                    ("0", "4") => {
                        c.set_enabled(v != 0.);
                        true
                    }
                    ("1", "4") => {
                        q.set_enabled(v != 0.);
                        true
                    }
                    ("0", _) => {
                        c.clear();
                        true
                    }
                    _ => {
                        q.clear();
                        true
                    }
                };
                assert!(done, "{r:?}");
            }
            "2" if r[1] == "0" => {
                let expected = SizeStats {
                    min: r[3].parse().unwrap(),
                    max: r[4].parse().unwrap(),
                    avg: real(5),
                    total: r[6].parse().unwrap(),
                    call_count: int(7),
                };
                assert_eq!(c.stats(&names[int(2)]), expected, "{r:?}");
            }
            "2" => {
                let expected = QuantityStats {
                    min: real(3),
                    max: real(4),
                    avg: real(5),
                    total: real(6),
                    call_count: int(7),
                    last_value: real(8),
                };
                assert_eq!(q.stats(&names[int(2)]), expected, "{r:?}");
            }
            "3" => {
                let out = match r[1] {
                    "0" => c.stats_text(),
                    "2" => all_stats_text(&c, &q),
                    _ => q.stats_text(),
                };
                assert_eq!(out, text(&r[2..]));
            }
            "4" | "5" => {
                let more = if r[2] == "1" { extra.as_str() } else { "" };
                let mut out = match r[1] {
                    "0" => c.stats_json(more, true),
                    _ => q.stats_json(more, true),
                };
                if r[0] == "4" {
                    out.push('\n');
                }
                assert_eq!(out, text(&r[3..]));
            }
            "6" => extra = text(&r[1..]),
            "7" => asked = (1..r.len()).map(|i| names[int(i)].as_str()).collect(),
            "8" => assert_eq!(q.values_text(&asked).unwrap(), text(&r[1..])),
            "9" => assert_eq!(q.time_steps_text().unwrap(), text(&r[1..])),
            "12" => {
                let count = |i: usize| real(i) as usize;
                let solve = |i: usize| Solve {
                    residual: real(i),
                    iterations: count(i + 1) as u32,
                };
                step = StepText {
                    portion: [2, 3, 4, 5].map(count),
                    predictor: solve(7),
                    pressure: solve(10),
                    krylov: real(12) == 1.,
                    means: Means {
                        max_velocity: 0.,
                        rhs: real(13),
                        rhs_after: real(14),
                        pressure: real(15),
                    },
                    density_error: real(17),
                    reynolds: real(18),
                    seconds: [6, 9, 16].map(real),
                }
                .text();
            }
            "13" => assert_eq!(step, text(&r[2..])),
            "10" => {
                let end = r.iter().position(|&x| x == "-1").unwrap();
                let asked: Vec<&str> = (1..end).map(|i| names[int(i)].as_str()).collect();
                let error = q.values_text(&asked).unwrap_err();
                assert_eq!(format!("{error}\n"), text(&r[end + 1..]));
            }
            _ => {
                let enabled = if r[1] == "0" {
                    c.is_enabled()
                } else {
                    q.is_enabled()
                };
                assert_eq!(enabled, r[2] == "1");
            }
        }
    }
    assert_eq!(checks, 232);
}

// SphUtilsLogging.cuh:215: "Set a specific value (overwrites the last value if it exists)".
#[test]
fn a_set_quantity_overwrites_the_last_value() {
    let mut q = QuantityLogger::default();
    assert!(q.set_value("dt", 4.5, false));
    assert!(q.add_value("dt", 1.));
    assert!(q.set_value("dt", 6.5, false));
    let s = q.stats("dt");
    assert_eq!(
        (s.call_count, s.total, s.min, s.last_value),
        (2, 11., 4.5, 6.5)
    );
    assert!(q.set_value("dt", 1., true));
    assert_eq!(q.stats("dt").call_count, 3);
    q.set_enabled(false);
    assert!(q.set_value("dt", 9., false));
    assert_eq!(q.stats("dt").last_value, 1.);
}

#[test]
fn a_name_is_escaped_in_json() {
    let mut c = CountLogger::default();
    assert!(c.add_count("a\"b\\c\n", 2));
    let json = c.stats_json("", false);
    assert!(
        json.contains(r#""a\"b\\c\u000a": {"calls": 1, "min": 2, "max": 2, "avg": 2, "total": 2}"#)
    );
    assert!(c.stats_json("", true).contains("\"a\"b\\c\n\""));
}

#[test]
fn refused_values_leave_the_loggers_unchanged() {
    let (mut c, mut q) = (CountLogger::default(), QuantityLogger::default());
    assert!(c.add_count("n", i64::MAX) && q.add_value("x", f64::MAX));
    let kept = (c.clone(), q.clone());
    let long = "n".repeat(MAX_NAME_BYTES + 1);
    assert!(!c.add_count("n", 1) && !c.increment("n", 1) && !c.set_value(&long, 1));
    assert!(!q.add_value("x", f64::MAX) && !q.increment("x", f64::MAX) && !q.add_value(&long, 1.));
    for bad in [f64::NAN, f64::INFINITY] {
        assert!(
            !q.add_value("x", bad) && !q.set_value("x", bad, false) && !q.set_value("y", bad, true)
        );
    }
    assert_eq!((c, q.clone()), kept);
    assert_eq!(
        q.time_steps_text(),
        Err(ValuesError::NotFound("time_step".into()))
    );
    assert_eq!(
        q.values_text(&vec!["x"; MAX_NAMES + 1]),
        Err(ValuesError::TooLarge)
    );
}

#[test]
fn a_logger_has_limits() {
    let mut c = CountLogger::default();
    for i in 0..MAX_NAMES {
        assert!(c.add_count(&i.to_string(), 1));
    }
    assert!(!c.add_count("one more", 1));
    let mut q = QuantityLogger::default();
    for _ in 0..MAX_VALUES {
        assert!(q.add_value("x", 0.1));
    }
    let full = q.stats("x");
    assert!(!q.add_value("x", 0.1) && q.stats("x") == full);
    assert!(q.values_text(&["x"]).is_ok());
    assert_eq!(q.values_text(&["x"; 8]), Err(ValuesError::TooLarge));
    q.clear();
    assert!(q.add_value("x", 0.1));
}
