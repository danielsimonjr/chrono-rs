//! Cross-check learned slots and numerical assembly with ChSparsityPatternLearner.
use chrono_rs::{linear::LinearError, sparsity::SparsityPattern};

#[test]
fn repeated_assembly_and_compressed_products() {
    let mut reference = include_str!("core-sparsity.csv").lines();
    for (id, rows, cols, entries) in [
        (
            0,
            4,
            5,
            vec![
                (2, 4, 2.5),
                (0, 3, -2.),
                (0, 0, 4.),
                (2, 1, 0.),
                (0, 3, 2.),
                (3, 0, 1.),
            ],
        ),
        (
            1,
            3,
            3,
            vec![
                (2, 2, 8.),
                (2, 1, -8.),
                (1, 2, -8.),
                (1, 1, 8.),
                (1, 1, 4.),
                (1, 0, -4.),
                (0, 1, -4.),
                (0, 0, 4.),
                (0, 0, 2.),
            ],
        ),
    ] {
        let coords: Vec<_> = entries.iter().map(|&(i, j, _)| [i, j]).collect();
        let pattern = SparsityPattern::learn(rows, cols, &coords).unwrap();
        let mut matrix = pattern.apply();
        let independent = pattern.apply();
        let x: Vec<_> = (1..=cols).map(|i| i as f64).collect();
        for pass in 0..3 {
            let values: Vec<_> = entries
                .iter()
                .map(|&(_, _, v)| v * (pass + 1) as f64)
                .collect();
            matrix.assemble(&values, pass == 2).unwrap();
            let y = matrix.multiply(&x).unwrap();
            let mut record: Vec<_> = [id, pass, rows, cols, pattern.indices().len()]
                .into_iter()
                .chain(pattern.offsets().iter().copied())
                .chain(pattern.indices().iter().copied())
                .map(|n| n as f64)
                .collect();
            record.extend_from_slice(matrix.values());
            record.extend_from_slice(&y);
            let expected: Vec<f64> = reference
                .next()
                .unwrap()
                .split(',')
                .map(|s| s.parse().unwrap())
                .collect();
            assert_eq!(record, expected);
            if id == 1 && pass < 2 {
                let solved = matrix.to_csr().unwrap().solve(&y, 1e-12, 12).unwrap();
                for (a, b) in solved.iter().zip(&x) {
                    assert!((a - b).abs() < 1e-10);
                }
            }
        }
        assert!(independent.values().iter().all(|&v| v == 0.));
        matrix.clear();
        assert_eq!(matrix.values(), independent.values());
        assert_eq!(pattern.offsets().last(), Some(&matrix.values().len()));
    }
    assert!(reference.next().is_none());
}

#[test]
fn rejects_invalid_writes_without_losing_previous_values() {
    assert!(SparsityPattern::learn(0, 1, &[]).is_err());
    assert!(SparsityPattern::learn(1, 1, &[[0, 1]]).is_err());
    let mut m = SparsityPattern::learn(2, 3, &[[0, 1], [0, 1]])
        .unwrap()
        .apply();
    m.set_element(0, 1, 4., true).unwrap();
    m.set_element(0, 1, -1., false).unwrap();
    assert_eq!(
        m.assemble(&[f64::MAX, f64::MAX], false),
        Err(LinearError::NumericalBreakdown)
    );
    assert!(m.assemble(&[1., f64::NAN], true).is_err());
    assert!(m.assemble(&[1.], false).is_err());
    assert!(m.set_element(0, 2, 1., true).is_err());
    assert!(m.to_csr().is_err());
    assert!(m.multiply(&[0.; 2]).is_err());
    assert_eq!(m.values(), &[3.]);
    let y = m.multiply(&[1., 2., 3.]).unwrap();
    assert_eq!(y, [6., 0.]);
    assert_eq!(y[1].to_bits(), 0);
}
