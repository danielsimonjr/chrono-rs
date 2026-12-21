//! Published PhysBAM example, independent Eigen factors and Mat33 polar products.
use chrono_rs::multicore_math::Operation::{self, *};

fn close(a: &[f64], b: &[f64], tolerance: f64) {
    assert_eq!(a.len(), b.len());
    for (&x, &y) in a.iter().zip(b) {
        assert!(
            (x - y).abs() <= tolerance,
            "{x} vs {y} at tolerance {tolerance}"
        );
    }
}

fn rotation(x: &[f64]) {
    let eye = [1., 0., 0., 0., 1., 0., 0., 0., 1.];
    close(&TransposeMultiply.apply(x, x).unwrap(), &eye, 5e-14);
    close(&Determinant.apply(x, &[]).unwrap(), &[1.], 5e-14);
}

fn check(a: &[f64], svd: &[f64], polar: &[f64]) {
    let (u, d, v) = (&svd[..9], &svd[9..12], &svd[12..]);
    assert!(d[0] >= d[1] && d[1] >= d[2].abs());
    let (r, s) = polar.split_at(9);
    for x in [u, v, r] {
        rotation(x);
    }
    assert_eq!(s, Transpose.apply(s, &[]).unwrap());
    let tol = 8e-14 * a.iter().fold(0_f64, |m, x| m.max(x.abs()));
    let ud: Vec<_> = u.iter().enumerate().map(|(i, x)| x * d[i / 3]).collect();
    close(&MultiplyTranspose.apply(&ud, v).unwrap(), a, tol);
    close(&Multiply.apply(r, s).unwrap(), a, tol);
    close(&MultiplyTranspose.apply(u, v).unwrap(), r, 5e-14);
}

#[test]
fn signed_factors_and_polar_products() {
    let rows: Vec<Vec<_>> = include_str!("multicore-svd.csv")
        .lines()
        .map(|line| line.split(',').map(|v| v.parse::<f64>().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 13);
    let a: Vec<_> = rows.iter().flat_map(|r| r[..9].iter().copied()).collect();
    let svd = Svd.apply(&a, &[]).unwrap();
    let polar = Polar.apply(&a, &[]).unwrap();
    for (i, row) in rows.iter().enumerate() {
        assert_eq!(row.len(), 48);
        let factors = &svd[i * 21..][..21];
        let rs = &polar[i * 18..][..18];
        check(&row[..9], factors, rs);
        if i < 7 {
            close(factors, &row[9..30], if i == 0 { 1e-7 } else { 1e-12 });
            close(rs, &row[30..], if i == 0 { 5e-7 } else { 1e-12 });
        } else {
            // Null spaces and tied singular subspaces allow other bases.
            close(&factors[9..12], &row[18..21], 1e-13);
        }
    }
}

#[test]
fn scale_rank_and_parallel_dispatch() {
    let mut seed = 42_u32;
    let mut next = || {
        seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
        f64::from(seed) / f64::from(u32::MAX) - 0.5
    };
    let mut input = Vec::new();
    for i in 0..2051 {
        let scale = [1e-275, 1e277, 1.][i % 3];
        let mut a: [f64; 9] = std::array::from_fn(|_| scale * next());
        if i % 5 == 0 {
            for j in 0..3 {
                a[j + 6] = a[j] + a[j + 3];
            }
        }
        input.extend(a);
    }
    let run = |operation: Operation| {
        let result = operation.apply(&input, &[]).unwrap();
        assert_eq!(result, operation.apply_serial(&input, &[]).unwrap());
        result
    };
    let (svd, polar) = (run(Svd), run(Polar));
    for i in 0..2051 {
        check(
            &input[9 * i..][..9],
            &svd[21 * i..][..21],
            &polar[18 * i..][..18],
        );
    }
    let mixed = [1e300, 0., 0., 0., 1., 0., 0., 0., -1e-300];
    assert_eq!(Svd.apply(&mixed, &[]).unwrap()[9..12], [1e300, 1., -1e-300]);
    for op in [Svd, Polar] {
        assert!(op.apply(&[], &[]).unwrap().is_empty());
        assert!(op.apply(&[1.; 8], &[]).is_none());
        assert!(op.apply(&[1.; 9], &[1.]).is_none());
        assert!(op.apply(&[f64::INFINITY; 9], &[]).is_none());
        assert!(op.apply(&[f64::MAX; 9], &[]).is_none());
    }
}
