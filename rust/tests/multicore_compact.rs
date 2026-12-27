//! Packed vec3, uvec, symmetric matrices, quaternion functions and Thrust
//! expansion against the host C++ build in multicore-compact.sh.
use chrono_rs::multicore_math::CompactOperation::{self, *};

#[test]
fn compact_operations_match_the_scalar_build() {
    let mut cases = [0; 2];
    for line in include_str!("multicore-compact.csv").lines() {
        let row: Vec<f64> = line.split(',').map(|s| s.parse().unwrap()).collect();
        let (ops, mut col) = match row.len() {
            71 => {
                cases[0] += 1;
                (&CompactOperation::ALL[..16], 26)
            }
            62 => {
                cases[1] += 1;
                (&CompactOperation::ALL[16..], 20)
            }
            _ => panic!("unexpected record width"),
        };
        for &op in ops {
            let (a, b, c) = op.widths();
            let (l, r) = match op {
                SubtractInt3 | AddInt3 | MaxInt3 | MinInt3 => (0, 3),
                SubtractIntScalar | AddIntScalar => (0, 6),
                ClampInt3 => (0, 7),
                ToUint3 => (20, 0),
                SortUint4 | SortUint3 | NearestPow => (13, 0),
                SubtractUint3 | LessUint3 | GreaterUint3 | EqualUint3 => (13, 17),
                Expand => {
                    let expanded = op.apply(&row[..3], &row[23..26]).unwrap();
                    assert_eq!(expanded.len(), row[col] as usize);
                    assert_eq!(expanded, row[col + 1..col + 1 + expanded.len()]);
                    col += 7;
                    continue;
                }
                QuaternionMatrix | NormalizeQuaternion => (0, 0),
                DiagonalVector => (7, 4),
                Shift33 | Cofactor33 | LargestColumn33 => (10, 19),
                Shift22 | Cofactor22 | LargestColumn22 => (16, 19),
                AbsRotate => (0, 4),
            };
            let actual = op.apply(&row[l..l + a], &row[r..r + b]).unwrap();
            assert_eq!(actual.len(), c);
            for (j, v) in actual.iter().enumerate() {
                assert_eq!(v.to_bits(), row[col + j].to_bits(), "{op:?} at {j}: {line}");
            }
            col += c;
        }
        assert_eq!(col, row.len());
    }
    assert_eq!(cases, [6, 6]);
}

#[test]
fn exact_integer_ranges_and_expansion_limits() {
    assert_eq!(
        SubtractUint3.apply(&[0.; 3], &[1.; 3]),
        Some(vec![4294967295.; 3])
    );
    assert_eq!(AddIntScalar.apply(&[i32::MAX as f64; 3], &[1.]), None);
    assert_eq!(SubtractIntScalar.apply(&[i32::MIN as f64; 3], &[1.]), None);
    assert_eq!(SortUint3.apply(&[1.2, 3., 4.], &[]), None);
    assert_eq!(ToUint3.apply(&[-1., 0., 1.], &[]), None);
    assert_eq!(ToUint3.apply(&[4294967296., 0., 1.], &[]), None);
    assert_eq!(Expand.apply(&[1., 3.], &[65536., 1.]), None);
    assert_eq!(Expand.apply(&[1.], &[-1.]), None);
    assert_eq!(Expand.apply(&[1.], &[0.5]), None);
    assert_eq!(Expand.apply(&[], &[]), Some(vec![]));
    assert_eq!(
        NearestPow.apply(&[0., 1., 7., 9.], &[]),
        Some(vec![1., 1., 8., 16.])
    );
    assert_eq!(
        ClampInt3.apply(&[1., 2., 3.], &[4., 5., 6., 1., 2., 3.]),
        Some(vec![4., 5., 6.])
    );
    assert_eq!(Shift33.apply(&[1.; 6], &[]), None);
}
