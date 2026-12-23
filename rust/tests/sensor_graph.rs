//! ChFilter::Initialize of every filter class on every sensor class and input
//! buffer, from sensor-graph.csv (src/tests/rust/sensor-graph.sh), against
//! `graph::initialize_filter`. Rows: class, filter code (0 to 34 in the order
//! of `FilterKind::NAMED`, 100 plus the buffer kind for an access filter),
//! input (0 to 17 in the order of `BufferKind::ALL`, 18 none), result: the
//! output buffer kind, or -1 null buffer, -2 buffer type, -3 sensor type,
//! -4 an update filter error with its text (`;` for a comma, `\n` for a
//! line break). Every row must match exactly.

use chrono_rs::sensor::base::{BufferKind, FilterKind};
use chrono_rs::sensor::graph::{initialize_filter, GraphError, SensorClass};

fn kind(code: usize) -> FilterKind {
    if code >= 100 {
        FilterKind::Access(BufferKind::ALL[code - 100])
    } else {
        FilterKind::NAMED[code]
    }
}

fn code(result: &Result<BufferKind, GraphError>) -> (i64, String) {
    match result {
        Ok(b) => (
            BufferKind::ALL.iter().position(|x| x == b).unwrap() as i64,
            String::new(),
        ),
        Err(GraphError::NullBuffer { .. }) => (-1, String::new()),
        Err(GraphError::BufferTypeMismatch { .. }) => (-2, String::new()),
        Err(GraphError::SensorTypeMismatch { .. }) => (-3, String::new()),
        Err(e) => (-4, e.to_string()),
    }
}

#[test]
fn every_filter_on_every_sensor_and_buffer() {
    let text = include_str!("sensor-graph.csv");
    let mut wrong = Vec::new();
    let mut rows = 0;
    for line in text.lines() {
        let f: Vec<&str> = line.splitn(5, ',').collect();
        let (c, k, input): (usize, usize, usize) = (
            f[0].parse().unwrap(),
            f[1].parse().unwrap(),
            f[2].parse().unwrap(),
        );
        let expected: i64 = f[3].parse().unwrap();
        let input = BufferKind::ALL.get(input).copied();
        let got = initialize_filter(kind(k), "F", "S", SensorClass::ALL[c], input);
        let (got, message) = code(&got);
        if got != expected
            || (expected == -4 && message != f[4].replace(';', ",").replace("\\n", "\n"))
        {
            wrong.push(format!("{line} -> {got} {message}"));
        }
        rows += 1;
    }
    assert_eq!(rows, 11628);
    assert!(
        wrong.is_empty(),
        "{} rows differ:\n{}",
        wrong.len(),
        wrong.join("\n")
    );
}
