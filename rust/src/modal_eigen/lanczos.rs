//! Lanczos method for the modes of an undamped system with constraints
//! (`ChGeneralizedEigenSolverLanczos` and the helpers of `ChGeneralizedEigenSolverSym.cpp`).
//!
//! The shift-and-invert operator `S = (A - shift B)⁻¹ B`, projected on the complement of the known
//! eigenvectors, is symmetric in the inner product of `B`. The iteration finds the eigenvalues of `S`
//! of largest magnitude with Lanczos vectors that are orthonormal in `B`. Chrono relies on Spectra for
//! this step; here a thick-restart Lanczos method with full reorthogonalization replaces the
//! implicitly restarted one. The restart rule, the convergence test of the Ritz pairs, and the
//! purification, the search for missed copies of repeated eigenvalues and the last eigenpair of the
//! wrapper follow the C++ code.
use super::{
    complex::C64, dense::symmetric_eigen, search::Mode, ModalError, ModalProblem, SparseMatrix,
};
use crate::noise::{Minstd0, MODULUS};

// The shift-and-invert operator has zero eigenvalues for the constraints, where the eigenvalues of the
// problem are infinite. Roundoff makes them small numbers: those below this fraction of the largest
// eigenvalue are taken for zero.
const ZERO_EIGENVALUE_TOLERANCE: f64 = 1e-14;
// Breakdown of the iteration: a residual with a smaller norm in the scaled operator is zero.
const BREAKDOWN: f64 = 1e-13;

type ShiftInvert<'a> = dyn Fn(&[f64]) -> Result<Vec<f64>, ModalError> + 'a;

/// Settings of a Lanczos iteration.
pub(super) struct Settings {
    pub max_iterations: usize,
    pub tolerance: f64,
    /// Largest magnitude of a finite eigenvalue (infinity if not known).
    pub max_eigenvalue: f64,
}

/// Eigenpairs found by a Lanczos iteration, with eigenvectors orthonormal in `B`.
#[derive(Default)]
pub(super) struct LanczosResult {
    pub eigenvectors: Vec<Vec<f64>>,
    pub eigenvalues: Vec<f64>,
    pub successful: bool,
    pub num_missed: usize,
}

// Spectra's `SimpleRandom`: the minimal standard generator (`minstd_rand0`), values in (-0.5, 0.5). Spectra keeps
// the low 31 bits of the seed and starts a zero seed from one; the seeds here are small, where the engine of
// `crate::noise` seeds the same.
struct SimpleRandom(Minstd0);

impl SimpleRandom {
    fn new(seed: u32) -> Self {
        Self(Minstd0::new(seed & 0x7fff_ffff))
    }

    fn next(&mut self) -> f64 {
        f64::from(self.0.next_u32()) / f64::from(MODULUS) - 0.5
    }

    fn vector(&mut self, n: usize) -> Vec<f64> {
        (0..n).map(|_| self.next()).collect()
    }
}

fn dot(a: &[f64], b: &[f64]) -> f64 {
    a.iter().zip(b).map(|(x, y)| x * y).sum()
}

fn axpy(y: &mut [f64], a: f64, x: &[f64]) {
    y.iter_mut().zip(x).for_each(|(y, x)| *y += a * x);
}

// Operator of the iteration, x -> scale * P * (A - shift B)⁻¹ * P' * x with P = I - V V' B, applied to
// the product `bx = B x`. Projecting on both sides keeps it symmetric in the inner product of B,
// although the eigenvectors in V are only as accurate as the tolerance of the solver.
struct Operator<'a> {
    shift_invert: &'a ShiftInvert<'a>,
    mass: &'a SparseMatrix,
    v: &'a [Vec<f64>],
    scale: f64,
}

impl Operator<'_> {
    fn apply(&self, bx: &[f64]) -> Result<Vec<f64>, ModalError> {
        let mut y = if self.v.is_empty() {
            (self.shift_invert)(bx)?
        } else {
            let mut w = bx.to_vec();
            for v in self.v {
                let d = dot(v, bx);
                axpy(&mut w, -d, &self.mass.multiply(v));
            }
            let mut y = (self.shift_invert)(&w)?;
            let by = self.mass.multiply(&y);
            for v in self.v {
                let d = dot(v, &by);
                axpy(&mut y, -d, v);
            }
            y
        };
        y.iter_mut().for_each(|z| *z *= self.scale);
        Ok(y)
    }

    fn apply_to(&self, x: &[f64]) -> Result<Vec<f64>, ModalError> {
        self.apply(&self.mass.multiply(x))
    }
}

struct Ritz {
    values: Vec<f64>,
    vectors: Vec<Vec<f64>>,
    successful: bool,
}

// Thick-restart Lanczos method for the `nev` eigenvalues of largest magnitude of the operator, from a
// subspace of `ncv` vectors, with the restart rule and the convergence test of Spectra: a Ritz value
// theta has converged if its residual is below `tol * max(|theta|, eps^(2/3))`.
fn lanczos(
    op: &Operator,
    start: &[f64],
    nev: usize,
    ncv: usize,
    max_iterations: usize,
    tol: f64,
) -> Result<Ritz, ModalError> {
    let eps23 = f64::EPSILON.powf(2. / 3.);
    let mass = op.mass;
    let mut random = SimpleRandom::new(2);
    let bstart = mass.multiply(start);
    let norm = dot(start, &bstart).sqrt();
    if !(norm > 0.) {
        return Err(ModalError::InvalidInput);
    }
    let mut q: Vec<Vec<f64>> = vec![start.iter().map(|v| v / norm).collect()];
    let mut bq: Vec<Vec<f64>> = vec![bstart.iter().map(|v| v / norm).collect()];
    let mut h = vec![vec![0.; ncv]; ncv];
    let mut kept = 0;
    let mut restarts = 0;
    loop {
        // The m-step factorization from the kept vectors on.
        let mut size = ncv;
        let mut residual = 0.;
        let mut exhausted = false;
        for j in kept..ncv {
            let mut w = op.apply(&bq[j])?;
            for _ in 0..2 {
                for i in 0..=j {
                    let c = dot(&bq[i], &w);
                    axpy(&mut w, -c, &q[i]);
                    h[i][j] += c;
                    h[j][i] = h[i][j];
                }
            }
            let bw = mass.multiply(&w);
            let beta = dot(&w, &bw).max(0.).sqrt();
            if beta > BREAKDOWN {
                q.push(w.iter().map(|v| v / beta).collect());
                bq.push(bw.iter().map(|v| v / beta).collect());
                residual = beta;
                continue;
            }
            // The subspace is invariant: continue with a random vector that is orthogonal to it,
            // unless nothing is left.
            let mut r = random.vector(q[0].len());
            let before = dot(&r, &mass.multiply(&r)).sqrt();
            for _ in 0..2 {
                for i in 0..=j {
                    let c = dot(&bq[i], &r);
                    axpy(&mut r, -c, &q[i]);
                }
            }
            let br = mass.multiply(&r);
            let after = dot(&r, &br).max(0.).sqrt();
            residual = 0.;
            if after > 1e-8 * before {
                q.push(r.iter().map(|v| v / after).collect());
                bq.push(br.iter().map(|v| v / after).collect());
            } else {
                size = j + 1;
                exhausted = true;
                break;
            }
        }
        // Ritz pairs by decreasing magnitude.
        let (values, vectors) =
            symmetric_eigen(&(0..size).map(|i| h[i][..size].to_vec()).collect::<Vec<_>>())?;
        let mut order: Vec<usize> = (0..size).collect();
        order.sort_by(|&a, &b| values[b].abs().total_cmp(&values[a].abs()));
        let estimate = |i: usize| vectors[order[i]][size - 1].abs() * residual;
        let wanted = nev.min(size);
        let converged = (0..wanted)
            .filter(|&i| estimate(i) < tol * values[order[i]].abs().max(eps23))
            .count();
        if converged >= nev || exhausted || restarts >= max_iterations {
            let mut pairs = Vec::new();
            for i in 0..wanted {
                if estimate(i) < tol * values[order[i]].abs().max(eps23) || exhausted {
                    let mut x = vec![0.; q[0].len()];
                    for (j, c) in vectors[order[i]].iter().enumerate() {
                        axpy(&mut x, *c, &q[j]);
                    }
                    pairs.push((values[order[i]], x));
                }
            }
            pairs.sort_by(|a, b| b.0.total_cmp(&a.0));
            return Ok(Ritz {
                successful: converged >= nev || (exhausted && size >= nev),
                values: pairs.iter().map(|p| p.0).collect(),
                vectors: pairs.into_iter().map(|p| p.1).collect(),
            });
        }
        restarts += 1;
        // Restart, as in ARPACK: keep the wanted Ritz pairs and some of the converged others.
        let near_zero = f64::MIN_POSITIVE * 10.;
        let mut keep = nev
            + (nev..ncv)
                .filter(|&i| vectors[order[i]][size - 1].abs() < near_zero)
                .count();
        keep += converged.min((ncv - keep) / 2);
        if keep == 1 && ncv >= 6 {
            keep = ncv / 2;
        } else if keep == 1 && ncv > 2 {
            keep = 2;
        }
        keep = keep.min(ncv - 1);
        let mut new_q = Vec::with_capacity(keep + 1);
        let mut new_bq = Vec::with_capacity(keep + 1);
        for i in 0..keep {
            let mut x = vec![0.; q[0].len()];
            let mut bx = vec![0.; q[0].len()];
            for (j, c) in vectors[order[i]].iter().enumerate() {
                axpy(&mut x, *c, &q[j]);
                axpy(&mut bx, *c, &bq[j]);
            }
            new_q.push(x);
            new_bq.push(bx);
        }
        new_q.push(q[size].clone());
        new_bq.push(bq[size].clone());
        for row in &mut h {
            row.fill(0.);
        }
        for (i, row) in h.iter_mut().enumerate().take(keep) {
            row[i] = values[order[i]];
        }
        q = new_q;
        bq = new_bq;
        kept = keep;
    }
}

// Find the eigenpairs closest to the shift, except those of the eigenvectors in V, with a Lanczos
// iteration that starts from a random vector. Infinite eigenvalues are left out, and nothing is
// computed if the norm of the operator is not above `min_norm`.
#[allow(clippy::too_many_arguments)]
fn run_lanczos(
    shift_invert: &ShiftInvert,
    mass: &SparseMatrix,
    v: &[Vec<f64>],
    shift: f64,
    num_modes: usize,
    subspace_size: usize,
    seed: u32,
    min_norm: f64,
    settings: &Settings,
) -> Result<LanczosResult, ModalError> {
    let mut op = Operator {
        shift_invert,
        mass,
        v,
        scale: 1.,
    };
    let n = mass.rows();
    let mut result = LanczosResult::default();
    let start = SimpleRandom::new(seed).vector(n);

    // Estimate the norm of the operator (in the inner product of B) from its effect on the start
    // vector, and scale the operator to a norm of the order of one: Spectra compares eigenvalues and
    // residuals with absolute numbers. The scale is a power of two, which does not change the roundoff.
    let start_norm = dot(&start, &mass.multiply(&start)).sqrt();
    let y = op.apply_to(&start)?;
    let norm = dot(&y, &mass.multiply(&y)).max(0.).sqrt() / start_norm;
    if !(norm > min_norm) {
        return Ok(result);
    }
    op.scale = (-norm.log2().round()).exp2();
    let scale = op.scale;

    let ritz = lanczos(
        &op,
        &start,
        num_modes,
        subspace_size,
        settings.max_iterations,
        settings.tolerance,
    )?;
    result.successful = ritz.successful;
    // Spectra returns the eigenvalues (lambda - shift) / scale for the zero shift of the operator.
    let scaled: Vec<f64> = ritz.values.iter().map(|t| 1. / t).collect();
    let smallest = scaled.iter().fold(f64::INFINITY, |s, v| s.min(v.abs()));
    let finite: Vec<usize> = (0..scaled.len())
        .filter(|&i| {
            if settings.max_eigenvalue.is_finite() {
                (shift + scale * scaled[i]).abs() <= settings.max_eigenvalue
            } else {
                scaled[i].abs() * ZERO_EIGENVALUE_TOLERANCE <= smallest
            }
        })
        .collect();

    // Purify the Ritz vectors: x <- (lambda - shift) * (A - shift * B)⁻¹ * B * x, then B-normalize. With
    // constraints, B is singular (zero block for the Lagrange multipliers), and the B-orthogonal Lanczos
    // iteration does not control the components of the Ritz vectors in the null space of B. One more
    // application of the shift-and-invert operator makes them consistent.
    for i in finite {
        let mut y = op.apply_to(&ritz.vectors[i])?;
        y.iter_mut().for_each(|z| *z *= scaled[i]);
        let norm = dot(&y, &mass.multiply(&y)).sqrt();
        result
            .eigenvectors
            .push(y.iter().map(|z| z / norm).collect());
        result.eigenvalues.push(shift + scale * scaled[i]);
    }
    Ok(result)
}

// Find the eigenpair that remains if all others are known, those of the eigenvectors in V. The
// operator of the iteration then maps every vector to a multiple of the remaining eigenvector. The
// eigenpair is added to `result` if its eigenvalue is finite.
fn find_last_eigenpair(
    shift_invert: &ShiftInvert,
    mass: &SparseMatrix,
    v: &[Vec<f64>],
    shift: f64,
    min_norm: f64,
    settings: &Settings,
    result: &mut LanczosResult,
) -> Result<(), ModalError> {
    let op = Operator {
        shift_invert,
        mass,
        v,
        scale: 1.,
    };
    let mut x = SimpleRandom::new(2000).vector(mass.rows());
    let mut eigenvalue = 0.;
    for _ in 0..3 {
        let bx = mass.multiply(&x);
        let y = op.apply(&bx)?;
        let by = mass.multiply(&y);
        let norm = dot(&y, &by).sqrt();
        if !(norm > min_norm * dot(&x, &bx).sqrt()) {
            return Ok(());
        }
        eigenvalue = shift + dot(&x, &bx) / dot(&x, &by);
        x = y.iter().map(|z| z / norm).collect();
    }
    if !(eigenvalue.abs() <= settings.max_eigenvalue) {
        return Ok(());
    }
    result.eigenvalues.push(eigenvalue);
    result.eigenvectors.push(x);
    Ok(())
}

// Find the `num_modes` eigenpairs closest to the shift, except those of the known eigenvectors in V.
// The number of the others is at most `rank`, the number of nonzero rows of B less that of the known
// eigenvectors.
pub(super) fn find_eigenpairs(
    shift_invert: &ShiftInvert,
    mass: &SparseMatrix,
    v: &[Vec<f64>],
    shift: f64,
    num_modes: usize,
    rank: usize,
    settings: &Settings,
) -> Result<LanczosResult, ModalError> {
    let mut result = LanczosResult {
        successful: true,
        ..LanczosResult::default()
    };

    // The basis of the Krylov subspace is orthonormal in B, whose rows are zero for the constraints: it
    // cannot have more vectors than B has nonzero rows. It must have at least one more than the number
    // of eigenpairs computed.
    let min_subspace_size = 20;
    let num_lanczos = num_modes.min(rank.saturating_sub(1));
    if num_lanczos > 0 {
        let size = (2 * num_lanczos).max(min_subspace_size).min(rank);
        result = run_lanczos(
            shift_invert,
            mass,
            v,
            shift,
            num_lanczos,
            size,
            0,
            0.,
            settings,
        )?;
    }

    // A Krylov method finds further eigenvectors of a repeated eigenvalue only through roundoff. If it
    // converges before, an eigenpair is missing, and one farther from the shift has taken its place.
    // Look for the closest eigenpair among those not found, from another start vector, and put it in the
    // place of the farthest one found while it is closer. The seed is far from that of the first
    // iteration, since small seeds give correlated vectors.
    let check_size = min_subspace_size.min(rank - num_lanczos.min(rank));
    let check_missed = num_lanczos > 0 && result.eigenvalues.len() == num_lanczos && check_size > 1;
    while check_missed && result.num_missed < num_lanczos {
        let distance: Vec<f64> = result
            .eigenvalues
            .iter()
            .map(|l| (l - shift).abs())
            .collect();
        let (farthest, far) =
            distance
                .iter()
                .enumerate()
                .fold((0, 0.), |m, (i, d)| if *d > m.1 { (i, *d) } else { m });
        let nearest = distance.iter().fold(f64::INFINITY, |s, d| s.min(*d));
        let mut known = v.to_vec();
        known.extend(result.eigenvectors.iter().cloned());
        let check = run_lanczos(
            shift_invert,
            mass,
            &known,
            shift,
            1,
            check_size,
            1000 + result.num_missed as u32,
            ZERO_EIGENVALUE_TOLERANCE / nearest,
            settings,
        )?;
        if check.eigenvalues.is_empty()
            || !((check.eigenvalues[0] - shift).abs() < (1. - 1e-6) * far)
        {
            break;
        }
        result.eigenvectors[farthest] = check.eigenvectors[0].clone();
        result.eigenvalues[farthest] = check.eigenvalues[0];
        result.num_missed += 1;
    }

    // The iteration cannot find the last of all eigenpairs.
    if rank > 0 && num_modes >= rank && result.eigenvalues.len() == rank - 1 {
        let min_norm = if rank > 1 {
            let nearest = result
                .eigenvalues
                .iter()
                .fold(f64::INFINITY, |s, l| s.min((l - shift).abs()));
            ZERO_EIGENVALUE_TOLERANCE / nearest
        } else {
            0.
        };
        let mut known = v.to_vec();
        known.extend(result.eigenvectors.iter().cloned());
        find_last_eigenpair(
            shift_invert,
            mass,
            &known,
            shift,
            min_norm,
            settings,
            &mut result,
        )?;
    }
    Ok(result)
}

// Find the elastic modes of an undamped system around the base frequency with squared angular
// frequency `w2`: the `num_elastic` modes closest to the shift of the factorized problem, then more
// while the modes closest to `w2` are not all among them. `modes` holds the rigid-body modes first.
#[allow(clippy::too_many_arguments)]
pub(super) fn find_elastic_modes(
    problem: &ModalProblem,
    rigid_modes: &[Vec<f64>],
    tolerance: f64,
    max_iterations: usize,
    num_modes: usize,
    num_elastic: usize,
    w2: f64,
    modes: &mut Vec<Mode>,
) -> Result<(), ModalError> {
    let shift = problem.shift();
    let offset = (shift - w2).abs();
    let num_rigid = modes.len();
    let n = problem.num_coordinates();
    let rank = problem.num_masses().saturating_sub(num_rigid);
    let settings = Settings {
        max_iterations,
        tolerance,
        max_eigenvalue: problem.frequency_limit(),
    };
    // x -> -(K - shift M)⁻¹ x, applied to M x for the eigenvalues 1 / (lambda + shift).
    let shift_invert = |x: &[f64]| -> Result<Vec<f64>, ModalError> {
        let mut y = problem.solve(x)?;
        y.truncate(n);
        y.iter_mut().for_each(|v| *v = -*v);
        Ok(y)
    };

    // The iteration finds the modes closest to the shift. If this was moved from w2, the modes closest
    // to w2 may be others: they are complete if all modes as close to w2 as the last one wanted are
    // among those found.
    let mut num = if shift > 0. && offset > 0. {
        num_elastic + 1
    } else {
        num_elastic
    };
    loop {
        let result = find_eigenpairs(
            &shift_invert,
            problem.mass(),
            rigid_modes,
            -shift,
            num,
            rank,
            &settings,
        )?;
        let found = result.eigenvalues.len();
        modes.truncate(num_rigid);
        let mut farthest = 0f64;
        for (lambda, u) in result.eigenvalues.iter().zip(&result.eigenvectors) {
            modes.push(Mode {
                lambda: C64::real(*lambda),
                distance: (lambda + w2).abs(),
                rigid_body_mode: -1,
                u: u.iter().map(|&v| C64::real(v)).collect(),
                mu: Vec::new(),
            });
            farthest = farthest.max((lambda + shift).abs());
        }
        if offset == 0. || found < num || num >= rank {
            return Ok(());
        }
        if modes.len() >= num_modes {
            let mut distances: Vec<f64> = modes.iter().map(|m| m.distance).collect();
            distances.sort_by(f64::total_cmp);
            if farthest >= (1. - 1e-6) * distances[num_modes - 1] + offset {
                return Ok(());
            }
        }
        num += 4.max(num / 4);
    }
}

#[cfg(test)]
mod tests {
    use super::SimpleRandom;

    /// Spectra's `next_long_rand` (Util/SimpleRandom.h), Carta's form of `16807 x mod (2³¹ − 1)`.
    fn next_long_rand(seed: u64) -> u64 {
        const M_MAX: u64 = 2_147_483_647;
        let mut hi = 16807 * (seed >> 16);
        let mut lo = 16807 * (seed & 0xFFFF);
        lo += (hi & 0x7FFF) << 16;
        if lo > M_MAX {
            lo &= M_MAX;
            lo += 1;
        }
        hi >>= 15;
        lo += hi;
        if lo > M_MAX {
            lo &= M_MAX;
            lo += 1;
        }
        lo
    }

    #[test]
    fn start_vectors_follow_spectra() {
        // The seeds of the solver: 2, 2000 and 1000 plus the missed modes. SimpleRandom(0) starts from one.
        for seed in [0, 1, 2, 1000, 1001, 1017, 2000] {
            let mut state = if seed == 0 { 1 } else { u64::from(seed) };
            let mut random = SimpleRandom::new(seed);
            for _ in 0..10_000 {
                state = next_long_rand(state);
                let expected = state as f64 / 2_147_483_647. - 0.5;
                assert_eq!(random.next().to_bits(), expected.to_bits(), "{seed}");
            }
        }
    }
}
