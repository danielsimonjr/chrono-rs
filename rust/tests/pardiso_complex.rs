//! ChSolverComplexPardisoMKL with Intel oneMKL against the portable complex LU, from pardiso-complex.sh.
use chrono_rs::linear::ComplexLu;
use chrono_rs::solver::{ComplexDirectLs, DirectKind};
use chrono_rs::sparsity::SparseMatrix;

/// Relative error of the solution in the largest norm. Measured: 2.5e-16.
const TOLERANCE: f64 = 2.5e-15;

fn largest(v: impl Iterator<Item = f64>) -> f64 {
    v.fold(0., |a, b| a.max(b.abs()))
}

#[test]
fn solutions_equal_the_mkl_adapter() {
    let mut solver = ComplexDirectLs::new(DirectKind::SparseLu);
    let (mut worst, mut count) = (0f64, 0);
    for line in include_str!("pardiso-complex.csv").lines() {
        let row: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
        let (n, m) = (row[1] as usize, row[2] as usize);
        let (entries, rest) = row[4..].split_at(4 * m);
        let (b, rest) = rest.split_at(2 * n);
        let x = &rest[1..];
        assert_eq!((row[3], rest[0], x.len()), (1., 1., 2 * n));
        let part =
            |v: &[f64], k: usize| -> Vec<f64> { v.iter().skip(k).step_by(2).copied().collect() };
        let (re, im) = (part(b, 0), part(b, 1));
        let triplets = || {
            (entries.as_chunks::<4>().0.iter()).map(|&[i, j, a, b]| (i as usize, j as usize, a, b))
        };

        // One solver object takes each matrix in turn, as the C++ one does.
        let mut matrix = SparseMatrix::new(n, n, true).unwrap();
        for (i, j, a, b) in triplets() {
            matrix.set_element(i, j, a, b, true).unwrap();
        }
        solver.set_matrix(matrix).unwrap();
        solver.setup().unwrap();
        solver.solve(&re, &im).unwrap();
        let [own_re, own_im] = solver.solution();
        let scale = largest(x.iter().copied());
        let error =
            |a: &[f64], k: usize| largest(a.iter().zip(part(x, k)).map(|(a, b)| a - b)) / scale;
        worst = worst.max(error(own_re, 0)).max(error(own_im, 1));

        // The factors alone.
        let factor = ComplexLu::from_triplets(n, triplets()).unwrap();
        let (fr, fi) = factor.solve(&re, &im).unwrap();
        worst = worst.max(error(&fr, 0)).max(error(&fi, 1));
        count += 1;
    }
    println!("complex pardiso: {count} systems, {worst:.1e}");
    assert_eq!(count, 7);
    assert!(worst < TOLERANCE);
    // The text of the set-up names the size; with the quirk it is 0.
    for (quirks, size) in [(None, 3), (Some(true), 0)] {
        let mut s = ComplexDirectLs::new(DirectKind::SparseLu);
        s.verbose = true;
        s.compiled_quirks = quirks.unwrap_or(s.compiled_quirks);
        let mut unit = SparseMatrix::new(3, 3, true).unwrap();
        (0..3).for_each(|i| unit.set_element(i, i, 1., 0., true).unwrap());
        s.set_matrix(unit).unwrap();
        s.setup().unwrap();
        assert!(
            s.log().contains(&format!("n = {size}  nnz = 3")),
            "{}",
            s.log()
        );
    }
    // A wrong size and a singular matrix.
    assert!(solver.solve(&[1.; 2], &[0.; 2]).is_err());
    assert!(ComplexLu::from_triplets(2, [(0, 0, 1., 1.), (1, 0, 1., 0.)]).is_err());
}
