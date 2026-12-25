// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! The tables of vehicle-record.csv and tracked-record.csv (src/tests/rust/vehicle-record.h): rows of
//! case, table, key and JSON value, and the leaves of a JSON document.
use chrono_rs::json::Value;

/// The C++ log prints violations with six significant digits.
pub const LOG_DIGITS: f64 = 1e-5;

pub type Row = (&'static str, &'static str);

/// The rows of one file.
pub struct Table(pub &'static str);

impl Table {
    pub fn rows(&self, case: u32, table: &str) -> Vec<Row> {
        let prefix = format!("{case},{table},");
        self.0
            .lines()
            .filter_map(|l| l.strip_prefix(&prefix)?.split_once(','))
            .collect()
    }

    /// The document of the table `in`.
    pub fn input(&self, case: u32) -> Value {
        let mut out = Value::Object(vec![]);
        for (path, value) in self.rows(case, "in") {
            let path: Vec<_> = path[1..].split('/').collect();
            insert(&mut out, &path, leaf(value));
        }
        out
    }

    /// Every leaf of `value` against the table `out`, in order. Returns the largest difference of a
    /// number, which is at most `tolerance`.
    pub fn compare(&self, case: u32, value: &Value, tolerance: f64) -> f64 {
        let mut found = Vec::new();
        leaves("", value, &mut found);
        let expected = self.rows(case, "out");
        assert_eq!(found.len(), expected.len());
        let mut worst = 0_f64;
        for ((path, value), (want_path, want)) in found.iter().zip(expected) {
            assert_eq!(path, want_path);
            worst = worst.max(difference(path, value, &leaf(want), tolerance));
        }
        worst
    }
}

/// The difference of two numbers, or 0 for other equal values.
pub fn difference(path: &str, value: &Value, want: &Value, tolerance: f64) -> f64 {
    match (value.as_f64(), want.as_f64()) {
        (Some(a), Some(b)) => {
            assert!((a - b).abs() <= tolerance, "{path}: {a} {b}");
            (a - b).abs()
        }
        _ => {
            assert_eq!(value, want, "{path}");
            0.
        }
    }
}

/// Whether the violations agree with the numbers of a line of the C++ log.
pub fn logged(violations: &[f64], line: &str) -> bool {
    let want: Vec<f64> = line
        .split_whitespace()
        .map(|x| x.parse().unwrap())
        .collect();
    let near = |(a, b): (&f64, &f64)| (a - b).abs() <= LOG_DIGITS * b.abs();
    violations.len() == want.len() && violations.iter().zip(&want).all(near)
}

pub fn leaf(value: &str) -> Value {
    match value {
        "[]" => Value::Array(vec![]),
        "{}" => Value::Object(vec![]),
        _ => Value::parse(value).unwrap_or_else(|| panic!("{value}")),
    }
}

/// Insert a leaf at a JSON path; a numeric key indexes an array.
fn insert(at: &mut Value, path: &[&str], value: Value) {
    let Some((key, rest)) = path.split_first() else {
        *at = value;
        return;
    };
    if let Ok(i) = key.parse::<usize>() {
        if !matches!(at, Value::Array(_)) {
            *at = Value::Array(vec![]);
        }
        let Value::Array(items) = at else {
            unreachable!()
        };
        if i == items.len() {
            items.push(Value::Null);
        }
        insert(&mut items[i], rest, value);
    } else {
        if !matches!(at, Value::Object(_)) {
            *at = Value::Object(vec![]);
        }
        let Value::Object(fields) = at else {
            unreachable!()
        };
        let i = fields
            .iter()
            .position(|(k, _)| k == key)
            .unwrap_or_else(|| {
                fields.push((key.to_string(), Value::Null));
                fields.len() - 1
            });
        insert(&mut fields[i].1, rest, value);
    }
}

pub fn leaves(path: &str, value: &Value, out: &mut Vec<(String, Value)>) {
    match value {
        Value::Object(fields) if !fields.is_empty() => {
            for (k, v) in fields {
                leaves(&format!("{path}/{k}"), v, out);
            }
        }
        Value::Array(items) if !items.is_empty() => {
            for (i, v) in items.iter().enumerate() {
                leaves(&format!("{path}/{i}"), v, out);
            }
        }
        v => out.push((path.to_owned(), v.clone())),
    }
}
