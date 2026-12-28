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

#[test]
fn nearest_even_at_and_around_every_half_integer() {
    for integer in 0..4 {
        for sign in [-1., 1.] {
            let tie = f64::from(integer) + 0.5;
            let below = sign * f64::from(integer);
            let above = sign * f64::from(integer + 1);
            let expected = [below, if integer % 2 == 0 { below } else { above }, above];
            let neighbors = [tie.next_down(), tie, tie.next_up()];
            let x = neighbors.map(|v| v * sign);
            let y = Round.apply(&x, &[], false).unwrap();
            let tie32 = tie as f32;
            let x32 = [tie32.next_down(), tie32, tie32.next_up()].map(|v| v * sign as f32);
            let y32 = Round.apply_f32(&x32, &[], false).unwrap();
            for (i, result) in expected.iter().enumerate() {
                assert_eq!(y[i].to_bits(), result.to_bits());
                assert_eq!(f64::from(y32[i]).to_bits(), result.to_bits());
            }
        }
    }
}

#[test]
fn sorted_extrema_duplicates_and_signed_zero() {
    for x in [
        [-7., 2., 5.],
        [-7., 5., 2.],
        [2., -7., 5.],
        [2., 5., -7.],
        [5., -7., 2.],
        [5., 2., -7.],
        [-4., 1., -4.],
        [-0., 0., 0.],
        [0., -0., -0.],
    ] {
        let mut expected = x;
        expected.sort_by(|a, b| a.partial_cmp(b).unwrap());
        assert_eq!(Sort3.apply(&x, &[], false).unwrap(), expected);
        for (op, value) in [(MinComponent3, expected[0]), (MaxComponent3, expected[2])] {
            let first = x.iter().find(|&&v| v == value).unwrap();
            assert_eq!(
                op.apply(&x, &[], false).unwrap()[0].to_bits(),
                first.to_bits()
            );
        }
    }
}

#[test]
fn real3_exact_equality_and_quaternion_matrix_padding() {
    use chrono_rs::math::Vec3;
    use chrono_rs::multicore_math::{CompactOperation::QuaternionMatrix, Operation};
    let a = Vec3::new(0.5, -0.5, 2.5);
    assert_eq!(a, Vec3::new(0.5, -0.5, 2.5));
    for i in 0..3 {
        let mut b = a;
        b[i] = b[i].next_up();
        assert_ne!(a, b);
    }
    assert_eq!(Vec3::ZERO, Vec3::splat(-0.));
    for q in [[1., 0., 0., 0.], [0.5; 4], [1., 2., -3., 4.]] {
        let m = QuaternionMatrix.apply(&q, &[]).unwrap();
        assert_eq!(m.len(), 9);
        let expected = m.iter().map(|x| x * x).sum::<f64>();
        for op in [Operation::InnerProduct, Operation::DoubleDot] {
            assert_eq!(op.apply(&m, &m).unwrap(), [expected]);
        }
    }
}

#[test]
fn subnormal_squares_and_extreme_ratio_keep_the_clamped_direction() {
    for scale in [f64::MAX / 4., f64::MIN_POSITIVE.sqrt() / 32.] {
        let limit = 2. * scale;
        let out = ClampLength3
            .apply(&[3. * scale, -4. * scale, 0.], &[limit], false)
            .unwrap();
        assert!((out[0] / limit - 0.6).abs() <= 4. * f64::EPSILON);
        assert!((out[1] / limit + 0.8).abs() <= 4. * f64::EPSILON);
        assert_eq!(out[2], 0.);
    }
    let tiny = f32::MIN_POSITIVE;
    assert_eq!(
        ClampLength3
            .apply_f32(&[1e10, 0., 0.], &[tiny], false)
            .unwrap(),
        [tiny, 0., 0.]
    );
}

#[test]
fn clamped_length_respects_subnormal_bounds_and_preserves_small_lanes() {
    for single in [false, true] {
        let cap = |x: [f64; 3], limit: f64| {
            if single {
                ClampLength3
                    .apply_f32(&x.map(|v| v as f32), &[limit as f32], false)
                    .unwrap()
                    .into_iter()
                    .map(f64::from)
                    .collect::<Vec<_>>()
            } else {
                ClampLength3.apply(&x, &[limit], false).unwrap()
            }
        };
        let peak = 2_f64.powi(if single { 127 } else { 1023 });
        let minor = 2_f64.powi(-100);
        assert_eq!(
            cap([peak, -minor, 0.], peak / 2.),
            [peak / 2., -minor / 2., 0.]
        );
        let tiny = if single {
            f64::from(f32::from_bits(1))
        } else {
            f64::from_bits(1)
        };
        assert_eq!(cap([1e10, 0., 0.], tiny), [tiny, 0., 0.]);
        for x in [1e10, 0.125, 2. * tiny] {
            for limit in [tiny, 3. * tiny, 11. * tiny] {
                let result = cap([x, -x, x], limit);
                assert!(result.iter().map(|v| (v / limit).powi(2)).sum::<f64>() <= 1.);
                if limit == tiny {
                    assert_eq!(result, [0.; 3]);
                }
            }
        }
    }
}
