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
        for op in VectorOperation::ALL[..27].iter().copied().chain([
            Broadcast,
            AddScalar,
            SubtractScalar,
            Subtract,
        ]) {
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
                _ => unreachable!(),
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

#[test]
fn scalar_helpers_and_vector_limits() {
    for line in include_str!("multicore-helpers.csv").lines() {
        let row: Vec<f64> = line.split(',').map(|v| v.parse().unwrap()).collect();
        assert_eq!(row.len(), 67);
        let single = row[0] == 32.;
        let scalar = row[1] == 1.;
        let mut column = 15;
        let mut check = |op: VectorOperation, left: &[f64], right: &[f64], quirks: bool| {
            let result = if single {
                let narrow = |x: &[f64]| x.iter().map(|&v| v as f32).collect::<Vec<_>>();
                op.apply_f32(&narrow(left), &narrow(right), quirks)
                    .unwrap()
                    .into_iter()
                    .map(f64::from)
                    .collect()
            } else {
                op.apply(left, right, quirks).unwrap()
            };
            let end = column + op.widths().2;
            assert_eq!(result.len(), end - column);
            for (i, v) in result.iter().enumerate() {
                let expected = row[column + i];
                assert_eq!(
                    v.to_bits(),
                    expected.to_bits(),
                    "{op:?} column {}, {v} vs {expected}: {line}",
                    column + i
                );
            }
            column = end;
        };
        let x = &row[5..8];
        let absolute = x.iter().map(|v| v.abs()).collect::<Vec<_>>();
        for op in VectorOperation::ALL[27..].iter().copied() {
            let (a, b, _) = op.widths();
            let (start, next) = match op {
                Sign | Square | Cube | Minimum | Maximum | IsZero | IsEqual | Lerp | Swap
                | Sort3 | SwapIfGreater | Clamp | ClampMin | ClampMax => (2, 3),
                Normalize2 | Normalize3 | MaxComponent3 | MinComponent3 | Sign3 | Orthogonal3
                | UnitOrthogonal3 => (5, 0),
                SafeLength3 | SafeNormalize3 | IsZero3 => (8, 11),
                Clamp3 => (5, 8),
                Sqrt3 => {
                    check(op, &absolute, &[], scalar);
                    continue;
                }
                ClampLength3 => {
                    check(op, x, &row[14..15], true);
                    check(op, x, &row[14..15], false);
                    continue;
                }
                _ => unreachable!(),
            };
            check(op, &row[start..start + a], &row[next..next + b], scalar);
        }
        check(Clamp, &row[2..3], &row[3..5], scalar);
        assert_eq!(column, row.len());
    }
    assert_eq!(Normalize3.apply(&[0.; 3], &[], false), None);
    assert_eq!(ClampLength3.apply(&[1.; 3], &[-1.], false), None);
    assert_eq!(
        ClampLength3.apply(&[0.; 3], &[0.], false),
        Some(vec![0.; 3])
    );
}

#[test]
fn length_cap_survives_overflow_and_underflow_of_squared_length() {
    for magnitude in [f64::MAX, f64::MIN_POSITIVE] {
        let limit = magnitude / 2.;
        assert_eq!(
            ClampLength3.apply(&[0., -magnitude, 0.], &[limit], false),
            Some(vec![0., -limit, 0.])
        );
    }
}
