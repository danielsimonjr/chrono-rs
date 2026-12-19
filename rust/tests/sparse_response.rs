//! Sparse harmonic response with complex loads and Rayleigh damping.
use chrono_rs::{harmonic, linear::LinearError};
use std::f64::consts::TAU;

fn close(actual: &[f64], expected: &[f64]) {
    assert_eq!(actual.len(), expected.len());
    for (i, (x, y)) in actual.iter().zip(expected).enumerate() {
        assert!(
            (x - y).abs() <= 1e-11 * y.abs().max(1.),
            "entry {i}: {x} vs {y}"
        );
    }
}

#[test]
fn complex_loads_match_superposed_dense_responses() {
    let stiffness = [8., -2., 0., -2., 7., -1., 0., -1., 5.];
    let mass = [2., 0.25, 0., 0.25, 1., 0., 0., 0., 1.5];
    let triplets = |matrix: &[f64]| {
        matrix
            .iter()
            .enumerate()
            .filter(|(_, x)| **x != 0.)
            .map(|(i, &x)| (i / 3, i % 3, x))
            .collect::<Vec<_>>()
    };
    let k = triplets(&stiffness);
    let m = triplets(&mass);
    // Static, damped near a zero on the real diagonal, and high frequency.
    for hz in [0., 2. / TAU, 3.] {
        let dense = |f: &[f64]| harmonic::solve(&stiffness, &mass, f, hz, 0.3, 0.04).unwrap();
        let lu = harmonic::factor_sparse(3, &k, &m, hz, 0.3, 0.04, 128).unwrap();
        assert_eq!(lu.size(), 3);
        let storage = lu.stored_entries();
        assert!((3..=128).contains(&storage));
        for (f, g) in [
            ([1., -3., 2.], [4., 0., -1.]),
            ([0.; 3], [2., 5., 1.]),
            ([3., 2., 1.], [0.; 3]),
        ] {
            let a = dense(&f);
            let b = dense(&g);
            let (real, imaginary) = lu.solve(&f, &g).unwrap();
            // A⁻¹(f + i g) = A⁻¹f + i A⁻¹g.
            let re: [f64; 3] = std::array::from_fn(|i| a.real[i] - b.imaginary[i]);
            let im: [f64; 3] = std::array::from_fn(|i| a.imaginary[i] + b.real[i]);
            close(&real, &re);
            close(&imaginary, &im);
        }
        assert_eq!(lu.stored_entries(), storage);
    }
}

#[test]
fn nonsymmetric_adjoint_requires_both_conjugation_and_transposition() {
    // At ω=2 the dynamic stiffness is
    // [ 3i          2+i   ]
    // [-1-0.5i    -2+5i   ].
    // Multiply it and its adjoint separately by x = [1+2i, -3+i].
    let k = [(0, 0, 4.), (0, 1, 2.), (1, 0, -1.), (1, 1, 6.)];
    let m = [(0, 0, 1.), (1, 1, 2.)];
    let lu = harmonic::factor_sparse(2, &k, &m, 2. / TAU, 0.5, 0.25, 64).unwrap();
    let direct = lu.solve(&[-13., 1.], &[2., -19.5]).unwrap();
    let adjoint = lu.solve_adjoint(&[8.5, 15.], &[-5.5, 16.]).unwrap();
    for (re, im) in [direct, adjoint] {
        close(&re, &[1., -3.]);
        close(&im, &[2., 1.]);
    }
}

#[test]
fn damped_resonance_and_invalid_rhs() {
    let k = [(0, 0, 3.), (0, 0, 5.)];
    let m = [(0, 0, 2.)];
    let resonance = 2. / TAU;
    assert!(matches!(
        harmonic::factor_sparse(1, &k, &m, resonance, 0., 0., 16),
        Err(LinearError::NumericalBreakdown)
    ));
    assert!(matches!(
        harmonic::factor_sparse(1, &k, &m, resonance, 0.5, 0.25, 1),
        Err(LinearError::StorageLimit)
    ));
    let lu = harmonic::factor_sparse(1, &k, &m, resonance, 0.5, 0.25, 16).unwrap();
    assert!(matches!(
        lu.solve(&[1.], &[]),
        Err(LinearError::InvalidInput)
    ));
    assert!(matches!(
        lu.solve_adjoint(&[f64::NAN], &[0.]),
        Err(LinearError::InvalidInput)
    ));
    // Damping leaves a purely imaginary diagonal of 6i.
    let (re, im) = lu.solve(&[12.], &[6.]).unwrap();
    close(&re, &[1.]);
    close(&im, &[-2.]);
    let (re, im) = lu.solve_adjoint(&[12.], &[6.]).unwrap();
    close(&re, &[-1.]);
    close(&im, &[2.]);
}

#[test]
fn damped_chain_exceeds_dense_dof_limit() {
    const N: usize = 1024;
    let mut k = Vec::with_capacity(3 * N - 2);
    let mut m = Vec::with_capacity(N);
    for i in 0..N {
        k.push((i, i, 8.));
        m.push((i, i, 1.));
        if i + 1 < N {
            k.push((i, i + 1, -1.));
            k.push((i + 1, i, -1.));
        }
    }
    let real: Vec<_> = (0..N).map(|i| (i % 11) as f64 - 5.).collect();
    let imaginary: Vec<_> = (0..N).map(|i| 0.25 * (i % 7) as f64 - 1.).collect();
    // Independent stencil at ω=2: diagonal 4+1.25i and neighbors -1-0.125i.
    let mut f = Vec::with_capacity(N);
    let mut g = Vec::with_capacity(N);
    for i in 0..N {
        let neighbors = |x: &[f64]| {
            let left = if i == 0 { 0. } else { x[i - 1] };
            left + x.get(i + 1).copied().unwrap_or_default()
        };
        let (r, s) = (neighbors(&real), neighbors(&imaginary));
        f.push(4. * real[i] - 1.25 * imaginary[i] - r + 0.125 * s);
        g.push(4. * imaginary[i] + 1.25 * real[i] - s - 0.125 * r);
    }
    let lu = harmonic::factor_sparse(N, &k, &m, 2. / TAU, 0.125, 0.0625, 64 * N).unwrap();
    assert_eq!(lu.size(), N);
    assert!(lu.stored_entries() <= 64 * N);
    let (re, im) = lu.solve(&f, &g).unwrap();
    close(&re, &real);
    close(&im, &imaginary);
}
