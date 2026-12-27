//! Search for the modes closest to requested frequencies (Chrono `ChModeSearch`,
//! `ChUndampedModeSearch` and the Krylov-Schur searches of
//! `ChGeneralizedEigenSolverKrylovSchur`).
use super::damped::DampedKrylovSearch;
use super::{
    complex::{dotc, norm, C64},
    dense::symmetric_eigen,
    krylov_schur::{ConstrainedShiftInvertOperator, KrylovSchur, Operator},
    uniform_signed, ModalError, ModalProblem, RigidBodyModes, SparseMatrix,
};
use crate::cxx_text::stream;
use crate::dense::Cholesky;
use crate::distribution::Random;
use std::f64::consts::TAU;

/// `ChModalAnalysis::ChFreqSpan`: a request for `count` modes with the eigenvalues closest to that of a mode with the
/// base frequency `frequency` in Hz. The solvers turn it into the angular frequency of
/// [ModeRequest::angular_frequency], as `ChModalAnalysis::GetRequests` does for the C++ eigensolvers, which take rad/s.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ModeRequest {
    pub count: usize,
    pub frequency: f64,
}

impl ModeRequest {
    /// `ChModalAnalysis::GetRequests`: the base frequency as an angular frequency, `2 pi frequency` in rad/s.
    pub fn angular_frequency(&self) -> f64 {
        TAU * self.frequency
    }
}

/// Modes found: eigenvalues and eigenvector columns in the original coordinates,
/// by increasing magnitude of the eigenvalue. A vector holds the positions, followed
/// by the Lagrange multipliers if they were requested.
#[derive(Clone, Debug)]
pub struct ModalSolution {
    pub eigenvalues: Vec<C64>,
    pub eigenvectors: Vec<Vec<C64>>,
}

impl ModalSolution {
    /// `SortRitzPairs`: order the eigenpairs by increasing magnitude of the eigenvalue,
    /// keeping the order of equal magnitudes (a stable sort, NaN last).
    pub(crate) fn sort_by_magnitude(&mut self) {
        let mut order: Vec<usize> = (0..self.eigenvalues.len()).collect();
        order.sort_by(|&i, &j| {
            self.eigenvalues[i]
                .abs()
                .total_cmp(&self.eigenvalues[j].abs())
        });
        self.eigenvalues = order.iter().map(|&i| self.eigenvalues[i]).collect();
        self.eigenvectors = order
            .iter()
            .map(|&i| std::mem::take(&mut self.eigenvectors[i]))
            .collect();
    }
}

/// Mode of a system with constraints in the scaled coordinates of a [ModalProblem].
#[derive(Clone, Debug)]
pub(super) struct Mode {
    pub lambda: C64,
    /// Distance of the eigenvalue from that of a mode with the base frequency.
    pub distance: f64,
    /// Index of a rigid-body mode, or -1.
    pub rigid_body_mode: i64,
    pub u: Vec<C64>,
    pub mu: Vec<C64>,
}

/// `ChModeSearch::Status`: how the iteration of one request ended, for the diagnostic text.
#[derive(Clone, Copy, Debug)]
pub(super) struct Status {
    pub converged: bool,
    pub shift: C64,
    pub num_iterations: usize,
    pub num_missed: usize,
}

impl Default for Status {
    /// Without an iteration, as for a request that the rigid-body modes meet.
    fn default() -> Self {
        Self {
            converged: true,
            shift: C64::ZERO,
            num_iterations: 0,
            num_missed: 0,
        }
    }
}

pub(super) trait ModeSearch {
    /// The status of the last iteration, which starts anew.
    fn take_status(&mut self) -> Status;
    /// The number of rigid-body modes and the first elastic angular frequency, rad/s, after the setup.
    fn rigid_summary(&self) -> (usize, f64);
    fn setup(&mut self) -> Result<(), ModalError>;
    fn find_closest_modes(&mut self, num_modes: usize, w: f64) -> Result<Vec<Mode>, ModalError>;
    fn multipliers(&mut self, mode: &Mode) -> Result<Vec<C64>, ModalError>;
    fn are_close(&self, a: &Mode, b: &Mode) -> bool;
    fn eigenvector(&self, mode: &Mode, positions_only: bool) -> Vec<C64>;
}

pub(super) fn keep_closest(modes: &mut Vec<Mode>, num_modes: usize) {
    modes.sort_by(|a, b| a.distance.total_cmp(&b.distance));
    modes.truncate(num_modes);
}

/// Position-and-multiplier vector in the original coordinates.
pub(super) fn scaled_eigenvector(
    problem: &ModalProblem,
    mode: &Mode,
    positions_only: bool,
) -> Vec<C64> {
    let mut x: Vec<C64> = mode
        .u
        .iter()
        .zip(problem.coordinate_scales())
        .map(|(u, d)| u.scale(*d))
        .collect();
    if !positions_only {
        x.extend(
            mode.mu
                .iter()
                .zip(problem.constraint_scales())
                .map(|(m, s)| m.scale(*s)),
        );
    }
    x
}

// Collect the modes of all requests, each once. Modes with nearly equal eigenvalues are the same
// one or copies of a repeated mode; of such a group those of the request that found most are kept.
#[allow(clippy::needless_range_loop)]
fn merge_modes(search: &dyn ModeSearch, found: &[Vec<Mode>]) -> Vec<Mode> {
    let mut items: Vec<(&Mode, usize, bool)> = Vec::new();
    let mut modes: Vec<Mode> = Vec::new();
    let mut num_rigid = 0i64;
    for (k, request) in found.iter().enumerate() {
        for mode in request {
            if mode.rigid_body_mode < 0 {
                items.push((mode, k, false));
            } else if mode.rigid_body_mode == num_rigid {
                modes.push(mode.clone());
                num_rigid += 1;
            }
        }
    }
    for i in 0..items.len() {
        if items[i].2 {
            continue;
        }
        let mut members = vec![i];
        let mut count = vec![0usize; found.len()];
        items[i].2 = true;
        let mut a = 0;
        while a < members.len() {
            let mode_a = items[members[a]].0;
            count[items[members[a]].1] += 1;
            for b in i + 1..items.len() {
                if !items[b].2 && search.are_close(mode_a, items[b].0) {
                    items[b].2 = true;
                    members.push(b);
                }
            }
            a += 1;
        }
        let mut request = 0;
        for (k, c) in count.iter().enumerate() {
            if *c > count[request] {
                request = k;
            }
        }
        for &a in &members {
            if items[a].1 == request {
                modes.push(items[a].0.clone());
            }
        }
    }
    modes
}

fn find_modes(
    search: &mut dyn ModeSearch,
    requests: &[ModeRequest],
    with_multipliers: bool,
    log: &mut Option<String>,
) -> Result<Vec<Mode>, ModalError> {
    let mut sorted: Vec<ModeRequest> = requests.to_vec();
    sorted.sort_by(|a, b| (a.angular_frequency().abs()).total_cmp(&b.angular_frequency().abs()));
    let mut found: Vec<Vec<Mode>> = Vec::new();
    for request in sorted.iter().filter(|r| r.count >= 1) {
        let shift = request.angular_frequency().abs();
        let mut modes = search.find_closest_modes(request.count, shift)?;
        if with_multipliers {
            for mode in &mut modes {
                mode.mu = search.multipliers(mode)?;
            }
        }
        let status = search.take_status();
        if let Some(log) = log {
            let end = if status.converged {
                "successful."
            } else {
                "FAILED (not converged)."
            };
            *log += &format!(
                "Search for modes around the frequency {}: {end}\n nmodes  = {} of {}\n shift   = {}\n niter   = {}\n \
                 missed  = {} (found by the check for repeated eigenvalues)\n",
                stream(shift / TAU),
                modes.len(),
                request.count,
                printed(status.shift),
                status.num_iterations,
                status.num_missed,
            );
        }
        found.push(modes);
    }
    Ok(merge_modes(search, &found))
}

/// `ostream << std::complex<double>`.
fn printed(z: C64) -> String {
    format!("({},{})", stream(z.re), stream(z.im))
}

/// `SolveModes`, with the text that the verbose C++ prints added to `log`.
pub(super) fn solve_modes(
    search: &mut dyn ModeSearch,
    requests: &[ModeRequest],
    positions_only: bool,
    log: &mut Option<String>,
) -> Result<ModalSolution, ModalError> {
    if requests.iter().any(|r| !r.angular_frequency().is_finite()) {
        return Err(ModalError::InvalidInput);
    }
    search.setup()?;
    let modes = find_modes(search, requests, !positions_only, log)?;
    let mut solution = ModalSolution {
        eigenvalues: modes.iter().map(|m| m.lambda).collect(),
        eigenvectors: modes
            .iter()
            .map(|m| search.eigenvector(m, positions_only))
            .collect(),
    };
    solution.sort_by_magnitude();
    if let Some(log) = log {
        let (rigid, first) = search.rigid_summary();
        *log += &format!(
            "{} modes found. The system has {rigid} rigid-body modes; its first elastic frequency is about {}.\n",
            solution.eigenvalues.len(),
            stream(first / TAU)
        );
        for (i, lambda) in solution.eigenvalues.iter().enumerate() {
            *log += &format!("   Eig {i}= {}\n", printed(*lambda));
        }
    }
    Ok(solution)
}

fn mass_dot(problem: &ModalProblem, a: &[C64], b: &[C64]) -> C64 {
    dotc(a, &problem.mass().multiply_complex(b))
}

pub(super) fn mass_norm(problem: &ModalProblem, x: &[C64]) -> f64 {
    mass_dot(problem, x, x).abs().sqrt()
}

/// Known invariant subspace, start vectors and the Krylov-Schur iteration shared by the undamped
/// and damped searches (`KrylovSchurModeSearch` of `ChGeneralizedEigenSolver.cpp`).
pub(super) struct KrylovCore {
    pub tolerance: f64,
    pub max_iterations: usize,
    /// Orthonormal columns of the invariant subspace of the operator for the rigid-body modes.
    pub known_subspace: Vec<Vec<C64>>,
    pub random_vector: Vec<C64>,
    pub start_vector: Vec<C64>,
    /// How the last iteration ended.
    pub status: Status,
}

impl KrylovCore {
    pub fn new(tolerance: f64, max_iterations: usize) -> Self {
        Self {
            tolerance,
            max_iterations,
            known_subspace: Vec::new(),
            random_vector: Vec::new(),
            start_vector: Vec::new(),
            status: Status::default(),
        }
    }

    /// Set the known subspace of vectors with `rows` entries. This also sets the start vector, random
    /// but not the first one of [KrylovSchur], whose own start vectors for the search of further
    /// copies of a repeated eigenvalue must be different.
    pub fn set_known_subspace(&mut self, rows: usize, s: Vec<Vec<C64>>) {
        let mut generator = Random::new(1);
        self.random_vector = (0..rows)
            .map(|_| {
                let re = uniform_signed(&mut generator);
                let im = uniform_signed(&mut generator);
                C64::new(re, im)
            })
            .collect();
        self.start_vector = self.random_vector.clone();
        self.known_subspace = s;
    }

    /// `x - S Sᴴ x`: the part of a vector outside the known subspace.
    pub fn project_out(&self, x: &[C64]) -> Vec<C64> {
        let mut y = x.to_vec();
        for s in &self.known_subspace {
            let d = dotc(s, x);
            y.iter_mut().zip(s).for_each(|(v, p)| *v -= d * *p);
        }
        y
    }

    /// Find the modes with the eigenvalues closest to `target`, with an operator for the shift
    /// `sigma`, and add them to `modes`, which holds the rigid-body modes: as many as necessary for
    /// the `num_modes` closest ones to be among all these, and then some. The first `n` entries of
    /// an eigenvector of the operator are the positions. The iteration finds the eigenvalues
    /// closest to the shift, `num_eigs` of them first, and goes on until it has every eigenvalue that can
    /// be as close to the target as the last mode wanted, which may be farther from the shift.
    #[allow(clippy::too_many_arguments)]
    pub fn add_closest_modes(
        &mut self,
        op: &mut dyn Operator,
        is_mode: &dyn Fn(C64) -> bool,
        sigma: C64,
        target: C64,
        n: usize,
        num_modes: usize,
        num_eigs: usize,
        modes: &mut Vec<Mode>,
    ) -> Result<(), ModalError> {
        let known = self.known_subspace.len();
        let size = self.start_vector.len() - known;
        if size < 1 {
            return Ok(());
        }
        let offset = (sigma - target).abs();
        let known_distances: Vec<f64> = modes.iter().map(|m| m.distance).collect();
        let wanted = |theta: &[C64]| {
            let mut distances = known_distances.clone();
            for t in theta {
                let lambda = sigma + C64::ONE / *t;
                if is_mode(lambda) {
                    distances.push((lambda - target).abs());
                }
            }
            if distances.len() < num_modes {
                return 0.;
            }
            distances.sort_by(f64::total_cmp);
            (1. + 1e-9) / (distances[num_modes - 1] + offset)
        };
        let mut num_eigs = num_eigs;
        let mut subspace_size = (2 * num_eigs).max(30);
        if 3 * subspace_size > 2 * size {
            num_eigs = size;
            subspace_size = size;
        }
        let mut ks = KrylovSchur::default();
        ks.max_iterations = self.max_iterations;
        ks.tolerance = self.tolerance;
        ks.invariant_subspace = self.known_subspace.clone();
        let mut result =
            ks.solve_wanted(op, &self.start_vector, num_eigs, subspace_size, &wanted)?;
        if !result.converged && size <= 400 {
            result = ks.solve_wanted(op, &self.start_vector, size, size, &wanted)?;
        }
        self.status = Status {
            converged: result.converged,
            shift: sigma,
            num_iterations: ks.num_iterations(),
            num_missed: ks.num_missed(),
        };
        for (theta, vector) in result.eigenvalues.iter().zip(&result.eigenvectors) {
            let lambda = sigma + C64::ONE / *theta;
            if is_mode(lambda) {
                let u = &vector[..n];
                let nrm = norm(u);
                modes.push(Mode {
                    lambda,
                    distance: (lambda - target).abs(),
                    rigid_body_mode: -1,
                    u: u.iter().map(|z| *z / nrm).collect(),
                    mu: Vec::new(),
                });
            }
        }
        if !result.converged {
            let complete = 1. / ks.complete_magnitude() - offset;
            modes.retain(|m| m.distance <= complete);
        }
        Ok(())
    }
}

// True if an eigenvalue is real, up to its error, which grows with the distance from the shift.
fn is_real_eigenvalue(lambda: C64, sigma: f64) -> bool {
    lambda.im.abs() <= 1e-3 * (lambda - C64::real(sigma)).abs()
}

// Of a conjugate pair, which an unsymmetric stiffness matrix can have, the eigenvalue with
// positive imaginary part counts. Infinite eigenvalues due to constraints and massless
// coordinates, which roundoff makes finite, do not.
fn is_undamped_mode(lambda: C64, sigma: f64, limit: f64) -> bool {
    lambda.abs() <= limit && (lambda.im >= 0. || is_real_eigenvalue(lambda, sigma))
}

/// Search for the modes of an undamped system `(K + λ M) u + Cqᵀ μ = 0`, `Cq u = 0`
/// with the Krylov-Schur method and complex shifted factorizations.
/// How the elastic modes of an undamped system are found.
#[derive(Clone, Copy, Debug)]
pub(super) enum Method {
    /// Krylov-Schur iteration on complex shifted factorizations.
    KrylovSchur,
    /// Lanczos iteration on the real factorization of the modal problem, whose shift `low_shift`
    /// (squared angular frequency) is that of the rigid-body modes.
    Lanczos { low_shift: f64 },
}

pub(super) struct UndampedSearch {
    method: Method,
    problem: ModalProblem,
    rigid: Option<RigidBodyModes>,
    rigid_modes: Vec<Vec<f64>>,
    core: KrylovCore,
    operator: Option<ConstrainedShiftInvertOperator>,
    sigma: f64,
}

impl UndampedSearch {
    pub fn new(
        m: &SparseMatrix,
        k: &SparseMatrix,
        cq: &SparseMatrix,
        scale_constraints: bool,
        tolerance: f64,
        max_iterations: usize,
        method: Method,
    ) -> Result<Self, ModalError> {
        if !(tolerance > 0.) || max_iterations == 0 {
            return Err(ModalError::InvalidInput);
        }
        Ok(Self {
            method,
            problem: ModalProblem::new(m, k, cq, scale_constraints)?,
            rigid: None,
            rigid_modes: Vec::new(),
            core: KrylovCore::new(tolerance, max_iterations),
            operator: None,
            sigma: 0.,
        })
    }

    fn rigid(&self) -> &RigidBodyModes {
        self.rigid.as_ref().expect("setup before the search")
    }

    // The shift of the rigid-body modes: their factorization serves the elastic modes of lowest
    // frequency as well. For the Krylov-Schur iteration it is a shift farther from zero.
    fn low_shift(&self) -> f64 {
        match self.method {
            Method::KrylovSchur => -self.rigid().shift_distance(0.),
            Method::Lanczos { low_shift } => low_shift,
        }
    }

    // Product of the operator of the iteration with a vector, to measure its growth.
    fn apply_operator(&mut self, x: &[C64]) -> Result<Vec<C64>, ModalError> {
        match self.method {
            Method::KrylovSchur => self.operator.as_mut().expect("operator").apply(x),
            Method::Lanczos { .. } => {
                let real: Vec<f64> = x.iter().map(|z| z.re).collect();
                let mut y = self.problem.solve(&self.problem.mass().multiply(&real))?;
                y.truncate(self.problem.num_coordinates());
                Ok(y.into_iter().map(C64::real).collect())
            }
        }
    }

    fn setup_operator(&mut self, shift: f64) -> Result<(), ModalError> {
        if let Method::Lanczos { .. } = self.method {
            if !self.problem.is_factorized(shift) {
                self.problem.factorize(shift)?;
            }
            return Ok(());
        }
        if self.operator.is_some() && self.sigma == -shift {
            return Ok(());
        }
        self.problem.clear_factorization();
        self.operator = None;
        self.sigma = -shift;
        self.operator = Some(ConstrainedShiftInvertOperator::new(
            self.problem.mass(),
            self.problem.stiffness(),
            self.problem.jacobian(),
            C64::real(self.sigma),
        )?);
        Ok(())
    }

    // Shift w2, unless that is so close to a natural frequency that the rounding errors of the
    // operator spoil the other modes: closeness shows in the growth of a vector.
    fn setup_operator_around(&mut self, w2: f64) -> Result<(), ModalError> {
        let rigid = self.rigid();
        let distance = (1e6 * rigid.rounding_error()).max(1e-5 * w2).min(0.01 * w2);
        let mut shift = rigid.shift(w2);
        let max_attempts = 4;
        let mut generator = Random::new(5);
        for attempt in 1.. {
            match self.setup_operator(shift) {
                Ok(()) => {
                    let n = self.problem.num_coordinates();
                    let mut x: Vec<C64> = (0..n)
                        .map(|_| C64::real(uniform_signed(&mut generator)))
                        .collect();
                    let mut growth = 0.;
                    for _ in 0..2 {
                        let nrm = mass_norm(&self.problem, &x);
                        let scaled: Vec<C64> = x.iter().map(|z| *z / nrm).collect();
                        x = self.apply_operator(&scaled)?;
                        growth = mass_norm(&self.problem, &x);
                    }
                    if growth * distance < 1. || attempt == max_attempts {
                        return Ok(());
                    }
                }
                Err(ModalError::Factorization) if attempt < max_attempts => {}
                Err(e) => return Err(e),
            }
            shift += 3. * distance;
        }
        unreachable!()
    }

    fn is_real(&self, lambda: C64) -> bool {
        is_real_eigenvalue(lambda, self.sigma)
    }

    fn is_accurate(&self, mode: &Mode) -> bool {
        let mass = mass_dot(&self.problem, &mode.u, &mode.u);
        let stiffness = dotc(&mode.u, &self.problem.stiffness().multiply_complex(&mode.u));
        (stiffness + mode.lambda * mass).abs()
            <= (100. * self.core.tolerance * (mode.lambda.abs() + mode.distance)
                + 10. * self.rigid().rounding_error())
                * mass.abs()
    }

    // Find the modes with eigenvalues closest to a target, with the operator for the shift sigma.
    fn add_closest_modes(
        &mut self,
        target: C64,
        num_modes: usize,
        num_eigs: usize,
        modes: &mut Vec<Mode>,
    ) -> Result<(), ModalError> {
        let limit = self.problem.frequency_limit();
        let sigma = self.sigma;
        let is_mode = move |lambda: C64| is_undamped_mode(lambda, sigma, limit);
        let n = self.problem.num_coordinates();
        let op: &mut dyn Operator = self.operator.as_mut().expect("operator");
        self.core.add_closest_modes(
            op,
            &is_mode,
            C64::real(self.sigma),
            target,
            n,
            num_modes,
            num_eigs,
            modes,
        )
    }

    // Make the shapes of the modes with real eigenvalues real, and those of a repeated eigenvalue
    // orthogonal in the mass matrix and, if the forces are symmetric, in the stiffness matrix.
    #[allow(clippy::needless_range_loop)]
    fn make_shapes_real(&self, w2: f64, modes: &mut [Mode]) -> Result<(), ModalError> {
        let m = self.problem.mass();
        let k = self.problem.stiffness();
        let n = self.problem.num_coordinates();
        let mut grouped: Vec<bool> = modes
            .iter()
            .map(|mode| mode.rigid_body_mode >= 0 || !self.is_real(mode.lambda))
            .collect();
        for i in 0..modes.len() {
            if grouped[i] {
                continue;
            }
            let mut group = vec![i];
            grouped[i] = true;
            let mut a = 0;
            while a < group.len() {
                let mode_a = modes[group[a]].clone();
                for b in i + 1..modes.len() {
                    let size = mode_a
                        .distance
                        .max(modes[b].distance)
                        .max(mode_a.lambda.abs());
                    if !grouped[b]
                        && (mode_a.lambda.re - modes[b].lambda.re).abs()
                            <= 10. * self.core.tolerance * size
                    {
                        grouped[b] = true;
                        group.push(b);
                    }
                }
                a += 1;
            }
            let count = group.len();
            let mut x: Vec<Vec<f64>> = Vec::with_capacity(2 * count);
            for &g in &group {
                let u = &modes[g].u;
                let nrm = mass_norm(&self.problem, u);
                x.push(u.iter().map(|z| z.re / nrm).collect());
                x.push(u.iter().map(|z| z.im / nrm).collect());
            }
            let mx: Vec<Vec<f64>> = x.iter().map(|c| m.multiply(c)).collect();
            let gram: Vec<Vec<f64>> = (0..2 * count)
                .map(|a| {
                    (0..2 * count)
                        .map(|b| x[a].iter().zip(&mx[b]).map(|(p, q)| p * q).sum())
                        .collect()
                })
                .collect();
            let (values, vectors) = symmetric_eigen(&gram)?;
            let mut v: Vec<Vec<f64>> = Vec::with_capacity(count);
            for c in 0..count {
                let idx = count + c;
                let scale = 1. / values[idx].max(f64::MIN_POSITIVE).sqrt();
                let mut col = vec![0.; n];
                for (xi, coefficient) in x.iter().zip(&vectors[idx]) {
                    for (t, value) in col.iter_mut().zip(xi) {
                        *t += value * coefficient * scale;
                    }
                }
                v.push(col);
            }
            let mut eigvals: Vec<f64> = group.iter().map(|&a| modes[a].lambda.re).collect();
            eigvals.sort_by(|a, b| b.total_cmp(a));
            if count > 1 {
                let kv: Vec<Vec<f64>> = v.iter().map(|c| k.multiply(c)).collect();
                let h: Vec<Vec<f64>> = (0..count)
                    .map(|a| {
                        (0..count)
                            .map(|b| v[a].iter().zip(&kv[b]).map(|(p, q)| p * q).sum())
                            .collect()
                    })
                    .collect();
                let mut diff = 0.;
                for a in 0..count {
                    for b in 0..count {
                        diff += (h[a][b] - h[b][a]).powi(2);
                    }
                }
                let size = modes[i].lambda.abs() + modes[i].distance;
                if !(diff.sqrt()
                    <= 100. * self.core.tolerance * size + 10. * self.rigid().rounding_error())
                {
                    continue;
                }
                let sym: Vec<Vec<f64>> = (0..count)
                    .map(|a| (0..count).map(|b| 0.5 * (h[a][b] + h[b][a])).collect())
                    .collect();
                let (_, s) = symmetric_eigen(&sym)?;
                v = (0..count)
                    .map(|c| {
                        let mut col = vec![0.; n];
                        for (vi, coefficient) in v.iter().zip(&s[c]) {
                            for (t, value) in col.iter_mut().zip(vi) {
                                *t += value * coefficient;
                            }
                        }
                        col
                    })
                    .collect();
            }
            for (a, &g) in group.iter().enumerate() {
                modes[g].lambda = C64::real(eigvals[a]);
                modes[g].distance = (eigvals[a] + w2).abs();
                modes[g].u = v[a].iter().map(|&x| C64::real(x)).collect();
            }
        }
        Ok(())
    }

    fn find_elastic_modes(
        &mut self,
        num_modes: usize,
        num_elastic: usize,
        w2: f64,
        modes: &mut Vec<Mode>,
    ) -> Result<(), ModalError> {
        if let Method::Lanczos { .. } = self.method {
            return super::lanczos::find_elastic_modes(
                &self.problem,
                &self.rigid_modes,
                self.core.tolerance,
                self.core.max_iterations,
                num_modes,
                num_elastic,
                w2,
                modes,
            );
        }
        self.add_closest_modes(C64::real(-w2), num_modes, num_elastic, modes)?;
        self.make_shapes_real(w2, modes)
    }
}

impl ModeSearch for UndampedSearch {
    fn take_status(&mut self) -> Status {
        std::mem::take(&mut self.core.status)
    }

    fn rigid_summary(&self) -> (usize, f64) {
        let rigid = self.rigid();
        (rigid.num_modes(), rigid.first_elastic_frequency())
    }

    fn setup(&mut self) -> Result<(), ModalError> {
        let rigid = RigidBodyModes::find(&mut self.problem)?;
        let mut modes = rigid.scaled_modes().to_vec();
        for _ in 0..2 {
            if modes.is_empty() {
                break;
            }
            let mx: Vec<Vec<f64>> = modes
                .iter()
                .map(|c| self.problem.mass().multiply(c))
                .collect();
            let gram: Vec<Vec<f64>> = modes
                .iter()
                .map(|a| {
                    mx.iter()
                        .map(|b| a.iter().zip(b).map(|(p, q)| p * q).sum())
                        .collect()
                })
                .collect();
            let r = modes.len();
            let flat: Vec<f64> = gram.iter().flatten().copied().collect();
            let l = Cholesky::new(&flat).map_err(|_| ModalError::NoConvergence)?;
            let l = l.lower();
            let mut next: Vec<Vec<f64>> = Vec::with_capacity(modes.len());
            for j in 0..modes.len() {
                let mut col = modes[j].clone();
                for (i, prior) in next.iter().enumerate() {
                    for (t, v) in col.iter_mut().zip(prior) {
                        *t -= l[j * r + i] * v;
                    }
                }
                next.push(col.into_iter().map(|v| v / l[j * r + j]).collect());
            }
            modes = next;
        }
        self.rigid_modes = modes;
        let subspace = rigid
            .scaled_modes()
            .iter()
            .map(|c| c.iter().map(|&v| C64::real(v)).collect())
            .collect();
        self.rigid = Some(rigid);
        match &mut self.method {
            Method::KrylovSchur => {
                let n = self.problem.num_coordinates();
                self.core.set_known_subspace(n, subspace);
            }
            Method::Lanczos { low_shift } => *low_shift = self.problem.shift(),
        }
        Ok(())
    }

    fn find_closest_modes(&mut self, num_modes: usize, w: f64) -> Result<Vec<Mode>, ModalError> {
        let w2 = w * w;
        let num_rigid = self.rigid().num_modes();
        let first = self.rigid().first_elastic_frequency().powi(2);
        let mut modes: Vec<Mode> = (0..num_rigid)
            .map(|i| Mode {
                lambda: C64::ZERO,
                distance: w2,
                rigid_body_mode: i as i64,
                u: self.rigid_modes[i].iter().map(|&v| C64::real(v)).collect(),
                mu: Vec::new(),
            })
            .collect();
        if first > 0. && w2 < 0.9 * first {
            let num_elastic = if w2 < 0.4 * first {
                num_modes as i64 - num_rigid as i64
            } else {
                num_modes as i64
            };
            if num_elastic > 0 {
                let low = self.low_shift();
                self.setup_operator(low)?;
                self.find_elastic_modes(num_modes, num_elastic as usize, w2, &mut modes)?;
            }
        } else if first > 0. {
            self.setup_operator_around(w2)?;
            self.find_elastic_modes(num_modes, num_modes, w2, &mut modes)?;
        }
        keep_closest(&mut modes, num_modes);
        if modes
            .iter()
            .any(|m| m.rigid_body_mode < 0 && !self.is_accurate(m))
        {
            return Err(ModalError::InaccurateMode);
        }
        Ok(modes)
    }

    fn multipliers(&mut self, mode: &Mode) -> Result<Vec<C64>, ModalError> {
        if let Method::Lanczos { .. } = self.method {
            let u: Vec<f64> = mode.u.iter().map(|z| z.re).collect();
            let mu = self.problem.multipliers(mode.lambda.re, &u)?;
            return Ok(mu.into_iter().map(C64::real).collect());
        }
        let Some(op) = &self.operator else {
            // There were requests for rigid-body modes only.
            let u: Vec<f64> = mode.u.iter().map(|z| z.re).collect();
            return Ok(self
                .problem
                .multipliers(0., &u)?
                .into_iter()
                .map(C64::real)
                .collect());
        };
        let mut mu = op.multipliers(mode.lambda, &mode.u)?;
        if mode.u.iter().all(|z| z.im == 0.) {
            for z in &mut mu {
                z.im = 0.;
            }
        }
        Ok(mu)
    }

    fn are_close(&self, a: &Mode, b: &Mode) -> bool {
        (a.lambda - b.lambda).abs()
            <= 10. * self.core.tolerance * a.distance.max(b.distance).max(a.lambda.abs())
    }

    fn eigenvector(&self, mode: &Mode, positions_only: bool) -> Vec<C64> {
        let x = scaled_eigenvector(&self.problem, mode, positions_only);
        if let Method::Lanczos { .. } = self.method {
            return x;
        }
        let nrm = norm(&x);
        x.into_iter().map(|z| z / nrm).collect()
    }
}

/// Eigenvalue solver for undamped and damped systems with constraints by the Krylov-Schur
/// method (`ChGeneralizedEigenSolverKrylovSchur`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct KrylovSchurSolver {
    /// Convergence tolerance of the iteration, relative to each eigenvalue.
    pub tolerance: f64,
    pub max_iterations: usize,
}

impl Default for KrylovSchurSolver {
    fn default() -> Self {
        Self {
            tolerance: 1e-6,
            max_iterations: 500,
        }
    }
}

impl KrylovSchurSolver {
    /// Modes of `(K + λ M) u + Cqᵀ μ = 0`, `Cq u = 0` with `λ = -w²`, closest to each request (Hz).
    /// With `scale_constraints` the rows of the Jacobian are scaled to unit norm. Returns the
    /// vectors of positions, with the multipliers appended unless `positions_only`.
    pub fn solve_undamped(
        &self,
        m: &SparseMatrix,
        k: &SparseMatrix,
        cq: &SparseMatrix,
        requests: &[ModeRequest],
        scale_constraints: bool,
        positions_only: bool,
    ) -> Result<ModalSolution, ModalError> {
        self.undamped_with_log(
            [m, k, cq],
            requests,
            [scale_constraints, positions_only],
            &mut None,
        )
    }

    /// [Self::solve_undamped] of `[m, k, cq]` with `[scale_constraints, positions_only]` and the text of a verbose solver.
    pub(super) fn undamped_with_log(
        &self,
        [m, k, cq]: [&SparseMatrix; 3],
        requests: &[ModeRequest],
        [scale_constraints, positions_only]: [bool; 2],
        log: &mut Option<String>,
    ) -> Result<ModalSolution, ModalError> {
        let mut search = UndampedSearch::new(
            m,
            k,
            cq,
            scale_constraints,
            self.tolerance,
            self.max_iterations,
            Method::KrylovSchur,
        )?;
        solve_modes(&mut search, requests, positions_only, log)
    }

    /// Modes of `(λ² M + λ R + K) u + Cqᵀ μ = 0`, `Cq u = 0` closest to each request (Hz). The eigenvalue of
    /// an undamped mode with angular frequency `w` is `i w`. Returns the eigenvalues with
    /// non-negative imaginary part, by increasing magnitude, and the vectors of positions or, unless
    /// `positions_only`, the states `[u; λ u; μ]`, normalized.
    #[allow(clippy::too_many_arguments)]
    pub fn solve_quadratic(
        &self,
        m: &SparseMatrix,
        r: &SparseMatrix,
        k: &SparseMatrix,
        cq: &SparseMatrix,
        requests: &[ModeRequest],
        scale_constraints: bool,
        positions_only: bool,
    ) -> Result<ModalSolution, ModalError> {
        self.quadratic_with_log(
            [m, r, k, cq],
            requests,
            [scale_constraints, positions_only],
            &mut None,
        )
    }

    /// [Self::solve_quadratic] of `[m, r, k, cq]`, as [Self::undamped_with_log].
    pub(super) fn quadratic_with_log(
        &self,
        [m, r, k, cq]: [&SparseMatrix; 4],
        requests: &[ModeRequest],
        [scale_constraints, positions_only]: [bool; 2],
        log: &mut Option<String>,
    ) -> Result<ModalSolution, ModalError> {
        let mut search = DampedKrylovSearch::new(
            m,
            r,
            k,
            cq,
            scale_constraints,
            self.tolerance,
            self.max_iterations,
        )?;
        solve_modes(&mut search, requests, positions_only, log)
    }

    /// Natural frequencies `|λ| / 2π` (Hz) of eigenvalues (`ChGeneralizedEigenSolver::GetNaturalFrequencies`).
    pub fn natural_frequencies(eigenvalues: &[C64]) -> Vec<f64> {
        eigenvalues.iter().map(|z| z.abs() / TAU).collect()
    }

    /// Damped frequencies `Im λ / 2π` (Hz) (`ChGeneralizedEigenSolver::GetDampedFrequencies`).
    pub fn damped_frequencies(eigenvalues: &[C64]) -> Vec<f64> {
        eigenvalues.iter().map(|z| z.im / TAU).collect()
    }

    /// Damping ratios `-Re λ / |λ|`, zero for a zero eigenvalue (`ChGeneralizedEigenSolver::GetDampingRatios`).
    pub fn damping_ratios(eigenvalues: &[C64]) -> Vec<f64> {
        eigenvalues
            .iter()
            .map(|z| {
                if z.re == 0. && z.im == 0. {
                    0.
                } else {
                    -z.re / z.abs()
                }
            })
            .collect()
    }
}

/// Eigenvalue solver for undamped systems with symmetric matrices by the Lanczos method
/// (`ChGeneralizedEigenSolverLanczos`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LanczosSolver {
    /// Convergence tolerance of the iteration, relative to each eigenvalue.
    pub tolerance: f64,
    pub max_iterations: usize,
}

impl Default for LanczosSolver {
    fn default() -> Self {
        Self {
            tolerance: 1e-6,
            max_iterations: 500,
        }
    }
}

impl LanczosSolver {
    /// Natural frequencies `sqrt(|λ|) / 2π` (Hz) of undamped eigenvalues
    /// (`ChGeneralizedEigenSolverSym::GetNaturalFrequencies`).
    pub fn natural_frequencies(eigenvalues: &[C64]) -> Vec<f64> {
        eigenvalues.iter().map(|z| z.abs().sqrt() / TAU).collect()
    }

    /// Modes of `(K + λ M) u + Cqᵀ μ = 0`, `Cq u = 0` with `λ = -w²`, closest to each request (Hz), for
    /// symmetric `M` and `K`. The vectors are real and orthonormal in `M` (positions only); the
    /// multipliers are appended unless `positions_only`.
    pub fn solve_undamped(
        &self,
        m: &SparseMatrix,
        k: &SparseMatrix,
        cq: &SparseMatrix,
        requests: &[ModeRequest],
        scale_constraints: bool,
        positions_only: bool,
    ) -> Result<ModalSolution, ModalError> {
        let mut search = UndampedSearch::new(
            m,
            k,
            cq,
            scale_constraints,
            self.tolerance,
            self.max_iterations,
            Method::Lanczos { low_shift: 0. },
        )?;
        solve_modes(&mut search, requests, positions_only, &mut None)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sort_by_magnitude_is_stable_with_nan_last() {
        let values = [
            C64::new(3., 0.),
            C64::new(-1., 0.),
            C64::new(f64::NAN, 0.),
            C64::new(0., 1.),
            C64::new(-0., 0.),
            C64::new(1., 0.),
        ];
        let mut s = ModalSolution {
            eigenvalues: values.to_vec(),
            eigenvectors: (0..values.len())
                .map(|i| vec![C64::real(i as f64)])
                .collect(),
        };
        s.sort_by_magnitude();
        let order: Vec<f64> = s.eigenvectors.iter().map(|v| v[0].re).collect();
        assert_eq!(order, [4., 1., 3., 5., 0., 2.]);
        assert!(s.eigenvalues[0].re.is_sign_negative() && s.eigenvalues[5].re.is_nan());
    }
}
