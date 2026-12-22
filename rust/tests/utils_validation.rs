//! utils::ChValidation from src/tests/rust/utils-validation.sh.
//! Norms are compared bit for bit: the sums of squares follow Eigen's reduction order.
use chrono_rs::utils_validation::{Data, NormType, Validation};
use std::collections::BTreeMap;

const TYPES: [NormType; 3] = [NormType::L2, NormType::Rms, NormType::Inf];

#[derive(Default)]
struct Case {
    tables: [Vec<Vec<f64>>; 2],
    ok: Option<bool>,
    norms: Vec<[f64; 3]>,
    tests: Vec<(usize, f64, bool)>,
    file_ok: Option<bool>,
}

fn cases() -> BTreeMap<usize, Case> {
    let mut cases: BTreeMap<usize, Case> = BTreeMap::new();
    for line in include_str!("utils-validation.csv").lines() {
        let row: Vec<f64> = line.split(',').map(|s| s.parse().unwrap()).collect();
        let case = cases.entry(row[1] as usize).or_default();
        match row[0] as u8 {
            0 => case.tables[row[2] as usize].push(row[4..].to_vec()),
            1 => {
                assert_eq!(row[2] as usize, case.norms.len());
                case.norms.push([row[3], row[4], row[5]]);
            }
            2 => case.ok = Some(row[2] == 1.),
            3 => case.tests.push((row[2] as usize, row[3], row[4] == 1.)),
            4 => case.file_ok = Some(row[2] == 1.),
            _ => panic!("{line}"),
        }
    }
    cases
}

fn columns(rows: &[Vec<f64>]) -> Vec<Vec<f64>> {
    (0..rows[0].len())
        .map(|k| rows.iter().map(|r| r[k]).collect())
        .collect()
}

fn process(case: &Case) -> Option<Validation> {
    let sim = Data::from_columns(columns(&case.tables[0])).unwrap();
    if case.tables[1].is_empty() {
        Some(Validation::of(sim))
    } else {
        Validation::compare(sim, Data::from_columns(columns(&case.tables[1])).unwrap())
    }
}

fn text(rows: &[Vec<f64>], comments: bool) -> String {
    let mut out = if comments {
        "# validation table\n#\n".to_owned()
    } else {
        String::new()
    };
    let names: Vec<String> = (0..rows[0].len())
        .map(|k| {
            if k == 0 {
                "time".into()
            } else {
                format!("x{k}")
            }
        })
        .collect();
    out += &(names.join(" ") + "\n");
    for r in rows {
        out += &(r.iter().map(f64::to_string).collect::<Vec<_>>().join(" ") + "\n");
    }
    out
}

#[test]
fn norms_and_tests_match_chrono() {
    let cases = cases();
    assert_eq!(cases.len(), 11);
    let mut compared = 0;
    for (id, case) in &cases {
        let v = process(case);
        assert_eq!(v.is_some(), case.ok.unwrap(), "case {id}");
        if let Some(v) = &v {
            assert_eq!(v.num_columns() - 1, case.norms.len(), "case {id}");
            assert_eq!(v.num_rows(), case.tables[0].len());
            for (k, expected) in case.norms.iter().enumerate() {
                for (t, kind) in TYPES.iter().enumerate() {
                    assert_eq!(
                        v.norms(*kind)[k],
                        expected[t],
                        "case {id} column {k} {}",
                        kind.name()
                    );
                    compared += 1;
                }
            }
        }
        assert_eq!(case.tests.len(), 9);
        for &(t, tolerance, pass) in &case.tests {
            let ours = v.as_ref().is_some_and(|v| v.passes(TYPES[t], tolerance));
            assert_eq!(ours, pass, "case {id} test {t} {tolerance}");
        }
        // ChValidation::Test on files written with 17 digits and leading comments.
        let sim = Data::parse(&text(&case.tables[0], true)).unwrap();
        assert_eq!(sim.headers()[0], "time");
        let from_file = if case.tables[1].is_empty() {
            Some(Validation::of(sim))
        } else {
            Validation::compare(sim, Data::parse(&text(&case.tables[1], false)).unwrap())
        };
        let file_ok = from_file.is_some_and(|v| v.passes(NormType::Rms, 1e3));
        assert_eq!(file_ok, case.file_ok.unwrap(), "case {id}");
    }
    assert_eq!(compared, 63);
}
