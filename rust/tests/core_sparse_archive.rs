//! Reference files from src/tests/rust/core-sparse-archive.sh.
use chrono_rs::sparsity::{SparseMatrix, SparsityPattern};

const RECORDS: [&str; 8] = [
    include_str!("core-sparse-0.json"),
    include_str!("core-sparse-1.json"),
    include_str!("core-sparse-2.json"),
    include_str!("core-sparse-3.json"),
    include_str!("core-sparse-4.json"),
    include_str!("core-sparse-5.json"),
    include_str!("core-sparse-6.json"),
    include_str!("core-sparse-7.json"),
];

fn encoded(m: &SparseMatrix) -> String {
    m.to_json("myMat").unwrap()
}

#[test]
fn chrono_real_and_complex_archive_roundtrips() {
    let mut reference = include_str!("core-sparse-archive.csv").lines();
    for (id, text) in RECORDS.into_iter().enumerate() {
        let complex = id % 2 == 1;
        let m = SparseMatrix::from_json(text, "myMat", complex).unwrap();
        assert_eq!(m.is_complex(), complex);
        let mut offsets = vec![0; 1 + if complex { m.columns() } else { m.rows() }];
        let mut indices = vec![];
        let mut values = vec![];
        for (r, c, re, im) in m.entries() {
            let (outer, inner) = if complex { (c, r) } else { (r, c) };
            offsets[outer + 1] += 1;
            indices.push(inner);
            values.extend([re, im]);
        }
        for i in 1..offsets.len() {
            offsets[i] += offsets[i - 1];
        }
        let mut record = vec![
            id as f64,
            u8::from(complex) as f64,
            m.rows() as f64,
            m.columns() as f64,
            m.entries().len() as f64,
        ];
        record.extend(offsets.iter().chain(&indices).map(|&x| x as f64));
        record.extend(&values);
        let expected: Vec<f64> = reference
            .next()
            .unwrap()
            .split(',')
            .map(|s| s.parse().unwrap())
            .collect();
        assert_eq!(record, expected, "case {id}");
        if complex {
            assert!(m.to_fixed().is_err());
        } else {
            let fixed = m.to_fixed().unwrap();
            assert_eq!(fixed.pattern().offsets(), offsets);
            assert_eq!(fixed.pattern().indices(), indices);
            assert!(fixed.values().iter().eq(values.iter().step_by(2)));
        }
        let json = encoded(&m);
        let copy = SparseMatrix::from_json(&json, "myMat", complex).unwrap();
        assert_eq!(encoded(&copy), json);
        // Optionally feed these same eight exports to the original C++ reader.
        if let Some(out) = std::env::var_os("CHRONO_SPARSE_EXPORT") {
            std::fs::write(
                std::path::Path::new(&out).join(format!("core-sparse-{id}.json")),
                json,
            )
            .unwrap();
        }
    }
    assert_eq!(reference.next(), None);
}

#[test]
fn growing_and_learned_slots_retain_cancelled_entries() {
    let writes = [
        (3, 1, -2., true),
        (3, 1, 2., false),
        (0, 4, -12., true),
        (3, 4, 0., true),
        (2, 0, 7., true),
        (2, 0, -3., true),
        (2, 0, 0.25, false),
    ];
    let pattern = SparsityPattern::learn(4, 5, &writes.map(|(r, c, _, _)| [r, c])).unwrap();
    let mut a = pattern.apply();
    let mut b = pattern.apply();
    let mut growing = SparseMatrix::new(4, 5, false).unwrap();
    for (r, c, v, replace) in writes {
        a.set_element(r, c, v, replace).unwrap();
        b.set_element(r, c, v, replace).unwrap();
        growing.set_element(r, c, v, 0., replace).unwrap();
    }
    b.clear();
    for (id, m) in [(2, a), (4, b)] {
        let expected = SparseMatrix::from_json(RECORDS[id], "myMat", false).unwrap();
        assert_eq!(encoded(&growing), encoded(&expected));
        let fixed = expected.to_fixed().unwrap();
        assert_eq!(m.pattern().indices(), fixed.pattern().indices());
        assert_eq!(m.pattern().offsets(), fixed.pattern().offsets());
        assert_eq!(m.values(), fixed.values());
        growing.clear();
    }
    let mut complex = SparseMatrix::new(5, 4, true).unwrap();
    for (r, c, re, im) in [
        (0, 3, -4., 3.),
        (4, 1, 1., 2.),
        (4, 1, -1., -2.),
        (2, 1, 0., -0.125),
        (3, 0, 1.25, 0.),
    ] {
        complex.set_element(r, c, re, im, false).unwrap();
    }
    for id in [3, 5] {
        let expected = SparseMatrix::from_json(RECORDS[id], "myMat", true).unwrap();
        assert_eq!(encoded(&complex), encoded(&expected));
        complex.clear();
    }
}

#[test]
fn invalid_sparse_archives_and_transactional_writes() {
    let mut m = SparseMatrix::new(1, 2, false).unwrap();
    m.set_element(0, 0, f64::MAX, 0., true).unwrap();
    let before = encoded(&m);
    for (r, c, re, im) in [
        (1, 0, 0., 0.),
        (0, 2, 0., 0.),
        (0, 1, 0., 1.),
        (0, 0, f64::MAX, 0.),
        (0, 0, f64::NAN, 0.),
    ] {
        assert!(m.set_element(r, c, re, im, false).is_err());
        assert_eq!(encoded(&m), before);
    }
    let key = "a\"🛠\n";
    assert_eq!(
        encoded(&SparseMatrix::from_json(&m.to_json(key).unwrap(), key, false).unwrap()),
        before
    );
    for name in ["", "\0", "wrong"] {
        assert!(SparseMatrix::from_json(&before, name, false).is_err());
    }
    assert!(m.to_json(&"x".repeat(257)).is_err());
    assert!(SparseMatrix::new(0, 1, false).is_err());
    assert!(SparseMatrix::new(1, 250001, false).is_err());
    let valid = r#"{"m":{"values":[2,3],"cols":2,"rowIndex":[0,0],"colIndex":[1,0],"reserve_sizes":[2],"rows":1}}"#;
    assert!(SparseMatrix::from_json(valid, "m", false).is_ok());
    assert!(SparseMatrix::from_json(valid, "m", true).is_err());
    for bad in [
        valid.replace("[1,0]", "[1,1]"),
        valid.replace("[1,0]", "[2,0]"),
        valid.replace("[0,0]", "[-1,0]"),
        valid.replace("[0,0]", "[0,0.00000000000000000001]"),
        valid.replace("[2,3]", "[1e400,3]"),
        valid.replace("[2,3]", "[2,3,4]"),
        valid.replace("[2]", "[1]"),
        valid.replace("rows", "cols"),
        format!("{valid}[]"),
    ] {
        assert!(SparseMatrix::from_json(&bad, "m", false).is_err(), "{bad}");
    }
    assert!(SparseMatrix::from_json(&RECORDS[1].replace("real", "imag"), "myMat", true).is_err());
}

#[test]
fn empty_system_archive_preserves_shape_and_checks_payload() {
    let text = encoded(&SparseMatrix::default());
    let copy = SparseMatrix::from_json(&text, "myMat", false).unwrap();
    assert_eq!(
        (copy.rows(), copy.columns(), copy.entries().len()),
        (0, 0, 0)
    );
    assert_eq!(encoded(&copy), text);
    assert!(SparseMatrix::from_json(&text, "myMat", true).is_err());
    for bad in [
        text.replace("\"cols\":0", "\"cols\":1"),
        text.replace("\"reserve_sizes\":[]", "\"reserve_sizes\":[0]"),
        text.replace("[]", "[0]"),
        text.replace("\"values\":[]", "\"values\":[1]"),
    ] {
        assert!(SparseMatrix::from_json(&bad, "myMat", false).is_err());
    }
}
