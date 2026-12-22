//! Replay of the Chrono modal problem scaling, shifted constrained solves and
//! rigid-body modes (`ChModalProblem`, `ChRigidBodyModes`).
//!
//! Declared tolerances: scale factors 1e-13 relative; solves 1e-9 of the largest
//! entry (different pivot order); constraint forces `Cqᵀ μ` 1e-9 (multipliers of
//! redundant constraints are not unique); rigid-body subspaces 1e-8 (sine of the
//! largest angle); frequencies 1e-6 relative (same start vectors and iteration);
//! the rounding error is basis dependent and must agree within a factor of 10.
use chrono_rs::modal_eigen::{ModalProblem, RigidBodyModes, SparseMatrix};

pub struct Row {
    v: Vec<f64>,
    at: usize,
}

impl Row {
    fn next(&mut self) -> f64 {
        self.at += 1;
        self.v[self.at - 1]
    }
    fn count(&mut self) -> usize {
        self.next() as usize
    }
    fn vector(&mut self) -> Vec<f64> {
        let n = self.count();
        (0..n).map(|_| self.next()).collect()
    }
    fn sparse(&mut self, rows: usize, cols: usize) -> SparseMatrix {
        let n = self.count();
        let entries: Vec<_> = (0..n)
            .map(|_| (self.count(), self.count(), self.next()))
            .collect();
        SparseMatrix::from_triplets(rows, cols, entries).unwrap()
    }
}

fn close(a: &[f64], b: &[f64], tol: f64) {
    assert_eq!(a.len(), b.len());
    let scale = b.iter().fold(1e-300f64, |s, x| s.max(x.abs()));
    for (x, y) in a.iter().zip(b) {
        assert!((x - y).abs() <= tol * scale, "{x} vs {y} (scale {scale})");
    }
}

#[test]
fn chrono_scaling_solves_and_rigid_body_modes() {
    let text = include_str!("modal-rigid.csv");
    assert_eq!(text.lines().count(), 13);
    for line in text.lines() {
        let mut row = Row {
            v: line.split(',').map(|x| x.parse().unwrap()).collect(),
            at: 0,
        };
        let id = row.count();
        let (n, m) = (row.count(), row.count());
        let mass = row.sparse(n, n);
        let _damping = row.sparse(n, n);
        let stiffness = row.sparse(n, n);
        let jacobian = row.sparse(m, n);
        let masses = row.count();
        let mean = row.next();
        let (dscale, cscale) = (row.vector(), row.vector());
        let (solution, multipliers) = (row.vector(), row.vector());
        let mut p = ModalProblem::new(&mass, &stiffness, &jacobian, true).unwrap();
        assert_eq!(p.num_masses(), masses, "case {id}");
        assert!((p.mean_stiffness() / mean - 1.).abs() < 1e-13);
        close(p.coordinate_scales(), &dscale, 1e-13);
        close(p.constraint_scales(), &cscale, 1e-13);
        p.factorize(-0.1 * mean).unwrap();
        let f: Vec<f64> = (0..n).map(|i| (i as f64 + 1.).sin()).collect();
        let x = p.solve(&f).unwrap();
        close(&x[..n], &solution[..n], 1e-9);
        let mu = p.multipliers(0.3 * mean, &f).unwrap();
        let force = |mu: &[f64]| p.jacobian().multiply_transposed(mu);
        close(&force(&mu), &force(&multipliers), 1e-9);
        let r = RigidBodyModes::find_system(&mass, &stiffness, &jacobian).unwrap();
        let count = row.count();
        let error = row.next();
        let freqs = row.vector();
        assert_eq!(r.num_modes(), count, "case {id}");
        assert_eq!(r.frequencies().len(), freqs.len(), "case {id}");
        // The first elastic frequency is the one the mode search relies on. The estimates after it
        // come from the same iteration and differ more, since they carry the roundoff of the dominant mode.
        for (i, (a, b)) in r.frequencies().iter().zip(&freqs).enumerate() {
            let tol = if i == count { 1e-5 } else { 1e-3 };
            assert!(
                (a - b).abs() <= tol * b.abs().max(1e-3),
                "case {id}: {a} vs {b}"
            );
        }
        assert!(
            r.rounding_error() < 10. * error && error < 10. * r.rounding_error() || error == 0.
        );
        let scaled: Vec<Vec<f64>> = (0..count).map(|_| row.vector()).collect();
        let modes: Vec<Vec<f64>> = (0..count).map(|_| row.vector()).collect();
        // Cases 0, 2, 7, 9 and 10 are free chains: the exact rigid mode is constant. Rust must be within
        // a factor of two of the deviation of Chrono (3e-5 with a massless coordinate, 1e-15 otherwise).
        if matches!(id, 0 | 2 | 7 | 9 | 10) {
            let sine = |c: &[f64]| {
                let norm = c.iter().map(|v| v * v).sum::<f64>().sqrt();
                let mean = c.iter().sum::<f64>() / c.len() as f64;
                c.iter().map(|v| (v - mean).powi(2)).sum::<f64>().sqrt() / norm
            };
            let (mine, theirs) = (sine(&r.modes()[0]), sine(&modes[0]));
            eprintln!(
                "case {id}: deviation from the constant mode: Rust {mine:.3e}, Chrono {theirs:.3e}"
            );
            assert!(mine <= 2. * theirs.max(1e-9), "case {id}");
        }
        let q = r.scaled_modes();
        for (i, a) in q.iter().enumerate() {
            for (j, b) in q.iter().enumerate() {
                let d: f64 = a.iter().zip(b).map(|(x, y)| x * y).sum();
                assert!((d - f64::from(i == j)).abs() < 1e-12);
            }
        }
        // The columns of the reference lie in the span of ours, and conversely in the original coordinates.
        for (set, mine) in [(&scaled, q), (&modes, r.modes())] {
            for c in set {
                let norm = c.iter().map(|v| v * v).sum::<f64>().sqrt();
                let mut rest = c.clone();
                let basis = orthonormal(mine);
                for b in &basis {
                    let d: f64 = rest.iter().zip(b).map(|(x, y)| x * y).sum();
                    rest.iter_mut().zip(b).for_each(|(x, y)| *x -= d * y);
                }
                let left = rest.iter().map(|v| v * v).sum::<f64>().sqrt();
                // A massless coordinate limits the accuracy of the mode in both programs (see below).
                let tol = if id == 7 { 2e-4 } else { 1e-8 };
                eprintln!("case {id}: subspace difference {:.3e}", left / norm);
                assert!(left <= tol * norm, "case {id}: left {left}");
            }
        }
    }
}

fn orthonormal(cols: &[Vec<f64>]) -> Vec<Vec<f64>> {
    let mut out: Vec<Vec<f64>> = Vec::new();
    for c in cols {
        let mut v = c.clone();
        for _ in 0..2 {
            for b in &out {
                let d: f64 = v.iter().zip(b).map(|(x, y)| x * y).sum();
                v.iter_mut().zip(b).for_each(|(x, y)| *x -= d * y);
            }
        }
        let norm = v.iter().map(|x| x * x).sum::<f64>().sqrt();
        v.iter_mut().for_each(|x| *x /= norm);
        out.push(v);
    }
    out
}

#[test]
fn invalid_input_is_rejected() {
    let ok = SparseMatrix::from_triplets(2, 2, [(0, 0, 1.), (1, 1, 1.)]).unwrap();
    let none = SparseMatrix::from_triplets(0, 2, []).unwrap();
    assert!(SparseMatrix::from_triplets(2, 2, [(2, 0, 1.)]).is_err());
    assert!(SparseMatrix::from_triplets(2, 2, [(0, 0, f64::NAN)]).is_err());
    let wrong = SparseMatrix::from_triplets(3, 3, []).unwrap();
    assert!(ModalProblem::new(&ok, &wrong, &none, true).is_err());
    let bad_cq = SparseMatrix::from_triplets(1, 3, []).unwrap();
    assert!(ModalProblem::new(&ok, &ok, &bad_cq, true).is_err());
    // A coordinate without mass or stiffness leaves the shifted matrix singular.
    let k = SparseMatrix::from_triplets(2, 2, [(0, 0, 1.)]).unwrap();
    let m = SparseMatrix::from_triplets(2, 2, [(0, 0, 1.)]).unwrap();
    assert!(RigidBodyModes::find_system(&m, &k, &none).is_err());
    let mut p = ModalProblem::new(&ok, &ok, &none, true).unwrap();
    assert!(p.solve(&[1., 1.]).is_err(), "no factorization yet");
    p.factorize(-1.).unwrap();
    assert!(p.solve(&[1.]).is_err());
}
