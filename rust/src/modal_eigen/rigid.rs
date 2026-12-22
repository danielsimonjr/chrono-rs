//! Rigid-body modes of a linear system with constraints (Chrono `ChRigidBodyModes`).
use super::{
    complex::C64,
    dense::{complex_schur, jacobi_svd, orthonormalize, CMat},
    uniform_signed, ModalError, ModalProblem, SparseMatrix,
};
use crate::distribution::Random;

/// Motions without elastic forces, `K p + Cqᵀ μ = 0`, `Cq p = 0`, found by block
/// subspace iteration with `(K + s M)⁻¹ M` for a small shift `s`. The iteration
/// also estimates the lowest natural frequencies and the rounding errors.
#[derive(Clone, Debug)]
pub struct RigidBodyModes {
    modes: Vec<Vec<f64>>,
    scaled_modes: Vec<Vec<f64>>,
    frequencies: Vec<f64>,
    rounding_error: f64,
}

fn real_orthonormal(x: &[Vec<f64>]) -> Vec<Vec<f64>> {
    let c: Vec<Vec<C64>> = x
        .iter()
        .map(|col| col.iter().map(|&v| C64::real(v)).collect())
        .collect();
    orthonormalize(&c)
        .into_iter()
        .map(|col| col.into_iter().map(|z| z.re).collect())
        .collect()
}

// Columns of (K + s M)⁻¹ M x for the columns x of `x`, on the coordinates.
fn apply(problem: &ModalProblem, x: &[Vec<f64>]) -> Result<Vec<Vec<f64>>, ModalError> {
    let n = problem.num_coordinates();
    x.iter()
        .map(|col| {
            let mut y = problem.solve(&problem.mass().multiply(col))?;
            y.truncate(n);
            Ok(y)
        })
        .collect()
}

impl RigidBodyModes {
    /// Find the rigid-body modes of a system. The stiffness matrix may be unsymmetric.
    /// Coordinates without mass must have stiffness.
    pub fn find_system(
        m: &SparseMatrix,
        k: &SparseMatrix,
        cq: &SparseMatrix,
    ) -> Result<Self, ModalError> {
        let mut problem = ModalProblem::new(m, k, cq, true)?;
        Self::find(&mut problem)
    }

    /// Find the rigid-body modes of a modal problem. This leaves the problem with
    /// a factorization at the shift `-s`, far below the squares of the elastic frequencies.
    #[allow(clippy::needless_range_loop)]
    pub fn find(problem: &mut ModalProblem) -> Result<Self, ModalError> {
        let n = problem.num_coordinates();
        let epsilon = f64::EPSILON;
        let mut out = Self {
            modes: Vec::new(),
            scaled_modes: Vec::new(),
            frequencies: Vec::new(),
            rounding_error: 0.,
        };
        if n == 0 {
            return Ok(out);
        }
        let k_abs = problem.stiffness().abs();
        let mut s = if problem.mean_stiffness() > 0. {
            1000. * epsilon * problem.mean_stiffness()
        } else {
            1.
        };
        problem.factorize(-s)?;
        let mut generator = Random::new(5489);
        let mut random_vectors = |count: usize| -> Vec<Vec<f64>> {
            (0..count)
                .map(|_| (0..n).map(|_| uniform_signed(&mut generator)).collect())
                .collect()
        };
        let mut q = n.min(8);
        let mut x = real_orthonormal(&apply(problem, &random_vectors(q))?);
        let mut num_rigid_before: i64 = -1;
        let mut w1_before = 0.;
        let mut elastic_before = 0.;
        for _ in 0..100 {
            let tx = apply(problem, &x)?;
            // Squares of the frequencies in the subspace, from the eigenvalues of Xᵀ T X. Zero
            // eigenvalues, up to roundoff, belong to massless coordinates and constraints.
            let mut small = CMat::zeros(q, q);
            for i in 0..q {
                for j in 0..q {
                    let v: f64 = x[i].iter().zip(&tx[j]).map(|(a, b)| a * b).sum();
                    small.set(i, j, C64::real(v));
                }
            }
            let (_, t) = complex_schur(&small)?;
            let theta: Vec<C64> = (0..q).map(|i| t.get(i, i)).collect();
            let theta_max = theta.iter().fold(0., |m: f64, z| m.max(z.abs()));
            let mut w2: Vec<f64> = Vec::new();
            for z in &theta {
                let value = (C64::ONE / *z - C64::real(s)).abs();
                if z.abs() > 1e-14 * theta_max && value < problem.frequency_limit() {
                    w2.push(value);
                }
            }
            w2.sort_by(f64::total_cmp);
            // |s T x - x| is zero for a rigid-body mode and w²/(w² + s) for another one.
            let residual: Vec<Vec<f64>> = (0..q)
                .map(|j| (0..n).map(|i| s * tx[j][i] - x[j][i]).collect())
                .collect();
            let (sigma, v) = jacobi_svd(&residual);
            let p: Vec<Vec<f64>> = v
                .iter()
                .map(|vk| {
                    let mut col = vec![0.; n];
                    for (xj, c) in x.iter().zip(vk) {
                        for (target, value) in col.iter_mut().zip(xj) {
                            *target += c * value;
                        }
                    }
                    col
                })
                .collect();
            // Rounding errors in w²: those of the strain energy, whose terms cancel for a rigid mode.
            out.rounding_error = 0.;
            for col in &p {
                let mass: f64 = col
                    .iter()
                    .zip(problem.mass().multiply(col))
                    .map(|(a, b)| a * b)
                    .sum();
                if mass > 0. {
                    let abs: Vec<f64> = col.iter().map(|v| v.abs()).collect();
                    let energy: f64 = abs
                        .iter()
                        .zip(k_abs.multiply(&abs))
                        .map(|(a, b)| a * b)
                        .sum();
                    out.rounding_error = out.rounding_error.max(epsilon * energy / mass);
                }
            }
            let mut num_rigid = 0;
            while num_rigid < q
                && s * sigma[q - 1 - num_rigid] <= (2. * out.rounding_error).max(1e-13 * s)
            {
                num_rigid += 1;
            }
            let w1 = if w2.len() > num_rigid {
                w2[num_rigid].sqrt()
            } else {
                0.
            };
            let elastic = if num_rigid < q {
                s * sigma[q - 1 - num_rigid]
            } else {
                0.
            };
            let settled = num_rigid as i64 == num_rigid_before
                && (w1 - w1_before).abs() <= 0.02 * w1
                && (elastic - elastic_before).abs() <= (0.02 * elastic).max(out.rounding_error);
            if w1 > 0. && w2.last().is_some_and(|&w| w < s) && s > 2000. * out.rounding_error {
                // The shift is above all these frequencies: lower it.
                s = (w1 * w1).max(1000. * out.rounding_error);
                problem.factorize(-s)?;
                num_rigid_before = -1;
            } else if settled {
                if num_rigid < q || q == n {
                    out.scaled_modes = p[q - num_rigid..].to_vec();
                    out.modes = out
                        .scaled_modes
                        .iter()
                        .map(|c| {
                            c.iter()
                                .zip(problem.coordinate_scales())
                                .map(|(a, d)| a * d)
                                .collect()
                        })
                        .collect();
                    out.frequencies = vec![0.; num_rigid];
                    out.frequencies
                        .extend(w2[num_rigid.min(w2.len())..].iter().map(|v| v.sqrt()));
                    return Ok(out);
                }
                // All vectors are rigid-body modes, and there may be more: enlarge the block.
                let num_more = q.min(n - q);
                let mut y = x.clone();
                y.extend(apply(problem, &random_vectors(num_more))?);
                x = real_orthonormal(&y);
                q += num_more;
                num_rigid_before = -1;
                continue;
            } else {
                num_rigid_before = num_rigid as i64;
                w1_before = w1;
                elastic_before = elastic;
            }
            x = real_orthonormal(&tx);
        }
        Err(ModalError::NoConvergence)
    }

    /// Number of rigid-body modes.
    pub fn num_modes(&self) -> usize {
        self.modes.len()
    }

    /// Rigid-body modes in the original coordinates, a basis of independent columns.
    pub fn modes(&self) -> &[Vec<f64>] {
        &self.modes
    }

    /// Rigid-body modes in the scaled coordinates of the problem, orthonormal columns.
    pub fn scaled_modes(&self) -> &[Vec<f64>] {
        &self.scaled_modes
    }

    /// Lowest angular frequencies in rad/s, rigid-body modes (zero) first. The first elastic
    /// frequency is accurate to a few percent, the following ones are rough estimates.
    pub fn frequencies(&self) -> &[f64] {
        &self.frequencies
    }

    /// First elastic frequency in rad/s, zero if there is none.
    pub fn first_elastic_frequency(&self) -> f64 {
        self.frequencies
            .get(self.num_modes())
            .copied()
            .unwrap_or(0.)
    }

    /// Size of the rounding errors in the squares of the lowest angular frequencies.
    pub fn rounding_error(&self) -> f64 {
        self.rounding_error
    }

    /// Smallest distance between a shift and the square `w2` of a natural frequency.
    pub fn shift_distance(&self, w2: f64) -> f64 {
        if w2 > 0. {
            return (1e6 * self.rounding_error).max(2e-5 * w2).min(0.1 * w2);
        }
        let first = self.first_elastic_frequency().powi(2);
        if first > 0. {
            (1e6 * self.rounding_error)
                .max(1e-8 * first)
                .min(0.25 * first)
        } else {
            1e6 * self.rounding_error
        }
    }

    /// Shift for an iteration around `w2`: `w2`, or a slightly higher value close to a known frequency.
    pub fn shift(&self, w2: f64) -> f64 {
        let mut shift = w2;
        for &w in &self.frequencies {
            let distance = self.shift_distance(w * w);
            if (w * w - shift).abs() < distance {
                shift = w * w + distance;
            }
        }
        shift
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // Chain of `n` unit masses joined by unit springs, free ends.
    fn chain(n: usize, fixed_first: bool) -> (SparseMatrix, SparseMatrix, SparseMatrix) {
        let mut k = Vec::new();
        for i in 0..n - 1 {
            k.extend([
                (i, i, 1.),
                (i + 1, i + 1, 1.),
                (i, i + 1, -1.),
                (i + 1, i, -1.),
            ]);
        }
        let m = SparseMatrix::from_triplets(n, n, (0..n).map(|i| (i, i, 1.))).unwrap();
        let k = SparseMatrix::from_triplets(n, n, k).unwrap();
        let c = if fixed_first {
            SparseMatrix::from_triplets(1, n, [(0, 0, 1.)]).unwrap()
        } else {
            SparseMatrix::from_triplets(0, n, []).unwrap()
        };
        (m, k, c)
    }

    #[test]
    fn free_chain_has_one_rigid_mode_and_known_first_frequency() {
        let (m, k, c) = chain(12, false);
        let r = RigidBodyModes::find_system(&m, &k, &c).unwrap();
        assert_eq!(r.num_modes(), 1);
        let norm = r.modes()[0].iter().map(|v| v * v).sum::<f64>().sqrt();
        for v in &r.modes()[0] {
            assert!((v.abs() / norm - 1. / 12f64.sqrt()).abs() < 1e-9);
        }
        // Free-free chain: w1 = 2 sin(pi / (2n)).
        let w1 = 2. * (std::f64::consts::PI / 24.).sin();
        assert!(
            (r.first_elastic_frequency() / w1 - 1.).abs() < 0.05,
            "{:?}",
            r.frequencies()
        );
    }

    #[test]
    fn supported_chain_has_none_and_constraints_remove_modes() {
        let (m, k, c) = chain(9, true);
        assert_eq!(
            RigidBodyModes::find_system(&m, &k, &c).unwrap().num_modes(),
            0
        );
        // Two separate free chains give two rigid modes.
        let (m1, k1, _) = chain(5, false);
        let mut kt: Vec<_> = k1.entries().collect();
        kt.extend(k1.entries().map(|(i, j, v)| (i + 5, j + 5, v)));
        let mt: Vec<_> = (0..10).map(|i| (i, i, 1.)).collect();
        let _ = m1;
        let (m2, k2) = (
            SparseMatrix::from_triplets(10, 10, mt).unwrap(),
            SparseMatrix::from_triplets(10, 10, kt).unwrap(),
        );
        let c = SparseMatrix::from_triplets(0, 10, []).unwrap();
        assert_eq!(
            RigidBodyModes::find_system(&m2, &k2, &c)
                .unwrap()
                .num_modes(),
            2
        );
        // A constraint tying the two chains together leaves one rigid mode.
        let c = SparseMatrix::from_triplets(1, 10, [(0, 0, 1.), (0, 5, -1.)]).unwrap();
        assert_eq!(
            RigidBodyModes::find_system(&m2, &k2, &c)
                .unwrap()
                .num_modes(),
            1
        );
    }
}
