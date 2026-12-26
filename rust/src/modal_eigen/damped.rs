//! Search for the modes of a damped system `(λ² M + λ R + K) u + Cqᵀ μ = 0`, `Cq u = 0`
//! (`DampedModeSearch` of Chrono's `ChGeneralizedEigenSolver.cpp`). The eigenvalue of an undamped
//! mode with angular frequency `w` is `i w`; the iteration works on the states `[u; λ u / g]`.
use super::{
    complex::{dotc, norm, C64},
    dense::jacobi_svd,
    krylov_schur::{Operator, QuadraticShiftInvertOperator},
    search::{keep_closest, scaled_eigenvector, KrylovCore, Mode, ModeSearch, Status},
    ModalError, ModalProblem, RigidBodyModes, SparseMatrix,
};

pub(super) struct DampedKrylovSearch {
    problem: ModalProblem,
    damping: SparseMatrix,
    rigid: Option<RigidBodyModes>,
    core: KrylovCore,
    first_frequency: f64,
    velocity_scale: f64,
    eigenvalue_limit: f64,
    operator: Option<QuadraticShiftInvertOperator>,
    // The shift of the operator is i times this angular frequency.
    shift: f64,
}

impl DampedKrylovSearch {
    pub fn new(
        m: &SparseMatrix,
        r: &SparseMatrix,
        k: &SparseMatrix,
        cq: &SparseMatrix,
        scale_constraints: bool,
        tolerance: f64,
        max_iterations: usize,
    ) -> Result<Self, ModalError> {
        if !(tolerance > 0.) || max_iterations == 0 {
            return Err(ModalError::InvalidInput);
        }
        let problem = ModalProblem::new(m, k, cq, scale_constraints)?;
        let n = problem.num_coordinates();
        if r.rows() != n || r.cols() != n {
            return Err(ModalError::InvalidInput);
        }
        let damping = problem.scale(r);
        Ok(Self {
            problem,
            damping,
            rigid: None,
            core: KrylovCore::new(tolerance, max_iterations),
            first_frequency: 0.,
            velocity_scale: 0.,
            eigenvalue_limit: 0.,
            operator: None,
            shift: 0.,
        })
    }

    fn rigid(&self) -> &RigidBodyModes {
        self.rigid.as_ref().expect("setup before the search")
    }

    // The equations of the system projected on the mode: the terms of `uᴴ (λ² M + λ R + K) u` cancel
    // up to the error of the eigenvalue, relative to its distance from `i w`, and the rounding
    // errors of the strain energy.
    fn is_accurate(&self, mode: &Mode, w: f64) -> bool {
        let mass = dotc(&mode.u, &self.problem.mass().multiply_complex(&mode.u));
        let damping = mode.lambda * dotc(&mode.u, &self.damping.multiply_complex(&mode.u));
        let stiffness = dotc(&mode.u, &self.problem.stiffness().multiply_complex(&mode.u));
        let size = (mode.lambda.abs() + w).powi(2) * mass.abs() + damping.abs() + stiffness.abs();
        (mode.lambda * mode.lambda * mass + damping + stiffness).abs()
            <= 100. * self.core.tolerance * size + 10. * self.rigid().rounding_error() * mass.abs()
    }

    // Shift `i w`, unless it is so close to an eigenvalue that the rounding errors of the operator
    // spoil the others. The lowest natural frequencies are known, and so are the rigid-body modes,
    // with eigenvalue zero. Closeness to another eigenvalue shows in the growth of a vector to which
    // the operator is applied; the shift then moves and the operator is set up again. This vector,
    // in which the eigenvectors of the closest eigenvalues dominate, is also the start vector.
    fn setup_operator(&mut self, w: f64) -> Result<(), ModalError> {
        let shift2 = self.rigid().shift(w * w);
        self.shift = if shift2 > w * w { shift2.sqrt() } else { w };
        if self.rigid().num_modes() > 0 {
            self.shift = self.shift.max(1e-4 * self.first_frequency);
        }
        let max_attempts = 4;
        for attempt in 1.. {
            let made = QuadraticShiftInvertOperator::new(
                self.problem.mass(),
                &self.damping,
                self.problem.stiffness(),
                self.problem.jacobian(),
                C64::new(0., self.shift),
                self.shift.max(self.velocity_scale),
            );
            match made {
                Ok(operator) => {
                    let operator = self.operator.insert(operator);
                    self.core.start_vector = self.core.random_vector.clone();
                    for _ in 0..2 {
                        let mut x = self.core.project_out(&self.core.start_vector);
                        let nrm = norm(&x);
                        x.iter_mut().for_each(|z| *z = *z / nrm);
                        self.core.start_vector = operator.apply(&x)?;
                    }
                    let growth = norm(&self.core.project_out(&self.core.start_vector));
                    if growth * self.shift.max(1e-3 * self.first_frequency) < 1e5
                        || attempt == max_attempts
                    {
                        return Ok(());
                    }
                }
                Err(ModalError::Factorization) if attempt < max_attempts => {}
                Err(e) => return Err(e),
            }
            self.shift = (1.02 * self.shift).max(0.1 * self.first_frequency);
        }
        unreachable!()
    }
}

// Of the two eigenvalues of an oscillating mode, the one with positive imaginary part counts; an
// imaginary part within the errors, which grow with the distance from the shift, counts as zero.
// Two kinds of eigenvalues do not count: zero, which the iteration can find again if it is defective
// without `[0; p]` being an eigenvector, as for spinning bodies (it belongs to a rigid-body mode);
// and those above the limit for the modes of the system, the infinite eigenvalues due to
// constraints and to coordinates without mass, which roundoff makes finite.
fn is_damped_mode(
    lambda: C64,
    has_rigid: bool,
    first_frequency: f64,
    limit: f64,
    tolerance: f64,
    shift: f64,
) -> bool {
    if has_rigid && lambda.abs() < 1e-6 * first_frequency {
        return false;
    }
    if !(lambda.abs() <= limit) {
        return false;
    }
    lambda.im >= -(1e-5f64).max(10. * tolerance) * (lambda - C64::new(0., shift)).abs()
}

impl ModeSearch for DampedKrylovSearch {
    fn take_status(&mut self) -> Status {
        std::mem::take(&mut self.core.status)
    }

    fn rigid_summary(&self) -> (usize, f64) {
        let rigid = self.rigid();
        (rigid.num_modes(), rigid.first_elastic_frequency())
    }

    fn setup(&mut self) -> Result<(), ModalError> {
        let rigid = RigidBodyModes::find(&mut self.problem)?;
        // The factorization of the rigid-body modes.
        self.problem.clear_factorization();
        let n = self.problem.num_coordinates();

        // First elastic frequency and scale of the velocities; without stiffness, the size of the
        // damping rates.
        let rates: Vec<f64> = (0..n).map(|i| self.damping.get(i, i).abs()).collect();
        let max_rate = rates.iter().copied().fold(0., f64::max);
        self.first_frequency = rigid.first_elastic_frequency();
        if self.first_frequency > 0. {
            let last = rigid.frequencies().last().copied().unwrap_or(0.);
            self.velocity_scale = 3. * (self.first_frequency * last).sqrt();
        } else {
            self.first_frequency = if max_rate > 0. {
                rates.iter().sum::<f64>() / n as f64
            } else {
                1.
            };
            self.velocity_scale = self.first_frequency;
        }

        // For any mode, |λ|² uᴴ M u <= |λ| |uᴴ R u| + |uᴴ K u|. The factor allows for a mass matrix
        // that is not diagonal.
        self.eigenvalue_limit =
            100. * (self.damping.norm() + self.problem.stiffness().norm().sqrt());

        // The invariant subspace of the rigid-body modes p in the states [u; λ u / g] consists of
        // [p; 0] and, for the modes without damping forces, [0; p]: zero is then a defective
        // eigenvalue. Without damping, R p is zero up to roundoff.
        let num_rigid = rigid.num_modes();
        let mut states: Vec<Vec<C64>> = rigid
            .scaled_modes()
            .iter()
            .map(|p| {
                let mut s: Vec<C64> = p.iter().map(|&v| C64::real(v)).collect();
                s.resize(2 * n, C64::ZERO);
                s
            })
            .collect();
        if num_rigid > 0 {
            let forces: Vec<Vec<f64>> = rigid
                .scaled_modes()
                .iter()
                .map(|p| self.damping.multiply(p))
                .collect();
            let (sigma, v) = jacobi_svd(&forces);
            let zero = (10. * f64::EPSILON * max_rate)
                .max(1e-6 * self.first_frequency)
                .max(3. * rigid.rounding_error().sqrt());
            let mut num_undamped = 0;
            while num_undamped < num_rigid && sigma[num_rigid - 1 - num_undamped] <= zero {
                num_undamped += 1;
            }
            for column in &v[num_rigid - num_undamped..] {
                let mut s = vec![C64::ZERO; 2 * n];
                for (p, c) in rigid.scaled_modes().iter().zip(column) {
                    for (target, value) in s[n..].iter_mut().zip(p) {
                        *target += C64::real(c * value);
                    }
                }
                states.push(s);
            }
        }
        self.core.set_known_subspace(2 * n, states);
        self.rigid = Some(rigid);
        Ok(())
    }

    fn find_closest_modes(&mut self, num_modes: usize, w: f64) -> Result<Vec<Mode>, ModalError> {
        // The constraints leave no motion.
        if self.rigid().frequencies().is_empty() {
            return Ok(Vec::new());
        }
        // The rigid-body modes are known. Their eigenvalue is zero, at the distance w.
        let num_rigid = self.rigid().num_modes();
        let mut modes: Vec<Mode> = self
            .rigid()
            .scaled_modes()
            .iter()
            .enumerate()
            .map(|(i, p)| Mode {
                lambda: C64::ZERO,
                distance: w,
                rigid_body_mode: i as i64,
                u: p.iter().map(|&v| C64::real(v)).collect(),
                mu: Vec::new(),
            })
            .collect();

        // For the others, the first goal is two eigenvalues for each mode wanted, since the
        // conjugate of an eigenvalue may be almost as close to the shift; at a low base
        // frequency, the rigid-body modes are among those wanted.
        self.setup_operator(w)?;
        let num_eigs = if w < 0.5 * self.first_frequency {
            2 * num_modes.saturating_sub(num_rigid) + 2
        } else {
            2 * num_modes
        };
        let (has_rigid, first, limit, tolerance, shift) = (
            num_rigid > 0,
            self.first_frequency,
            self.eigenvalue_limit,
            self.core.tolerance,
            self.shift,
        );
        let is_mode =
            move |lambda: C64| is_damped_mode(lambda, has_rigid, first, limit, tolerance, shift);
        let n = self.problem.num_coordinates();
        let operator: &mut dyn Operator = self.operator.as_mut().expect("operator");
        self.core.add_closest_modes(
            operator,
            &is_mode,
            C64::new(0., self.shift),
            C64::new(0., w),
            n,
            num_modes,
            num_eigs,
            &mut modes,
        )?;
        keep_closest(&mut modes, num_modes);
        if modes
            .iter()
            .any(|m| m.rigid_body_mode < 0 && !self.is_accurate(m, w))
        {
            return Err(ModalError::InaccurateMode);
        }
        Ok(modes)
    }

    fn multipliers(&mut self, mode: &Mode) -> Result<Vec<C64>, ModalError> {
        self.operator
            .as_ref()
            .ok_or(ModalError::InvalidInput)?
            .multipliers(mode.lambda, &mode.u)
    }

    fn are_close(&self, a: &Mode, b: &Mode) -> bool {
        (a.lambda - b.lambda).abs()
            <= 10. * self.core.tolerance * a.distance.max(b.distance).max(a.lambda.abs())
    }

    // The positions u or the full state [u; λ u; μ] in the original coordinates, normalized.
    fn eigenvector(&self, mode: &Mode, positions_only: bool) -> Vec<C64> {
        let x = scaled_eigenvector(&self.problem, mode, positions_only);
        let n = mode.u.len();
        let mut out = x[..n].to_vec();
        if !positions_only {
            out.extend(x[..n].iter().map(|z| mode.lambda * *z));
            out.extend_from_slice(&x[n..]);
        }
        let nrm = norm(&out);
        out.into_iter().map(|z| z / nrm).collect()
    }
}
