//! Exact replay of the four real2/3/4 builds in multicore-vectors.sh.
use chrono_rs::multicore_math::VectorOperation::{self, *};

#[test]
fn vector_backends_and_quaternion_lanes() {
    let rows: Vec<Vec<f64>> = include_str!("multicore-vectors.csv")
        .lines()
        .map(|r| r.split(',').map(|x| x.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 20);
    for (i, rows) in rows.as_chunks::<5>().0.iter().enumerate() {
        let single = i < 2;
        let quirks = i % 2 == 0;
        for row in rows {
            assert_eq!(row.len(), 127);
            assert_eq!(row[0], if single { 32. } else { 64. });
            assert_eq!(row[1], if quirks { 1. } else { 0. });
        }
        let pack = |start: usize, count: usize| -> Vec<f64> {
            rows.iter()
                .flat_map(|r| r[start..start + count].iter().copied())
                .collect()
        };
        let mut column = 26;
        for op in
            VectorOperation::ALL
                .into_iter()
                .chain([Broadcast, AddScalar, SubtractScalar, Subtract])
        {
            let (a, b, c) = op.widths();
            let (x, y) = match op {
                Broadcast => (10, 0),
                Round => (11, 0),
                Dot4 => (11, 14),
                AddScalar | SubtractScalar | Scale | DivideScalar | Add2 | Subtract2 | Add3
                | Subtract3 | ReciprocalScale3 | MaxScalar3 | MinScalar3 => (2, 10),
                Add | Subtract | Multiply | Divide | SubtractXyz | Min2 | Max2 | Less3
                | Greater3 | Max3 | Min3 => (2, 6),
                Negate | Xyz => (2, 0),
            };
            let (left, right) = (pack(x, a), pack(y, b));
            let actual = if single {
                let narrow = |values: &[f64]| values.iter().map(|&x| x as f32).collect::<Vec<_>>();
                op.apply_f32(&narrow(&left), &narrow(&right), quirks)
                    .unwrap()
                    .into_iter()
                    .map(f64::from)
                    .collect()
            } else {
                op.apply(&left, &right, quirks).unwrap()
            };
            let bits = |v: Vec<f64>| v.into_iter().map(f64::to_bits).collect::<Vec<_>>();
            assert_eq!(
                bits(actual),
                bits(pack(column, c)),
                "build {i}, {op:?}, column {column}"
            );
            column += c;
        }
        assert_eq!(column, 127);
    }
}

#[test]
fn incomplete_and_non_finite_batches_are_rejected() {
    assert_eq!(Round.apply(&[], &[], false), Some(vec![]));
    assert_eq!(Round.apply(&[1.; 2], &[], false), None);
    assert_eq!(Round.apply(&[1.; 3], &[2.], false), None);
    assert_eq!(Subtract.apply(&[1.; 8], &[1.; 4], true), None);
    assert_eq!(Scale.apply_f32(&[f32::MAX; 4], &[2.], false), None);
    assert_eq!(DivideScalar.apply(&[1.; 4], &[0.], false), None);
    assert_eq!(Less3.apply(&[f64::NAN; 3], &[1.; 3], false), None);
}

#[test]
fn signed_zero_ties_use_the_selected_backend() {
    for op in [Min3, Max3] {
        for scalar in [false, true] {
            let result = op.apply(&[0.; 3], &[-0.; 3], scalar).unwrap();
            assert!(result.iter().all(|x| x.is_sign_positive() == scalar));
        }
    }
    assert!(Min2.apply(&[0.; 2], &[-0.; 2], false).unwrap()[0].is_sign_positive());
}
