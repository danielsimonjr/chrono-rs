//! User-made systems for the timesteppers: ChIntegrableIIorder as a trait, with its default algorithms (Alessandro Tasora and
//! Radu Serban, Project Chrono, BSD-3-Clause).
use super::ConstraintPenalty;
use crate::linear::LinearError;

/// The linear system of [Integrable::state_solve_correction]:
/// `[c_a M + c_v dF/dv + c_x dF/dx, Cqᵀ; Cq, 0] [Dv; -L] = [R; -Qc]`.
#[derive(Clone, Copy, Debug)]
pub struct Correction<'a> {
    pub residual: &'a [f64],
    /// `Qc`, whose sign the solve flips.
    pub constraints: &'a [f64],
    /// Factors of `M`, `dF/dv` and `dF/dx`.
    pub factors: [f64; 3],
    /// Factor the matrix. Without it the system reuses its last factors.
    pub setup: bool,
    /// The structure of the matrix can differ from the one of the last set-up.
    pub analyze: bool,
}

/// ChIntegrableIIorder: a system with positions `x`, velocities `v`, accelerations and Lagrange multipliers that a timestepper
/// advances. The system owns its state. A timestepper gathers it, scatters trial states, and asks for the terms at the last
/// scattered state. Every `load` method adds to its output, scaled by `c`.
///
/// A system without constraints implements the first nine methods. The other ones have the behaviour of the C++ base class.
pub trait Integrable {
    /// GetNumCoordsPosLevel.
    fn num_positions(&self) -> usize;
    /// GetNumCoordsVelLevel, also the number of accelerations. Fewer than the positions for quaternions.
    fn num_velocities(&self) -> usize;
    /// StateGather: write the positions and velocities, and return the time in seconds.
    fn state_gather(&self, x: &mut [f64], v: &mut [f64]) -> f64;
    /// StateScatter: take a state. `full` is false for the trial states of a step (UPDATE_ALL_NO_VISUAL).
    fn state_scatter(&mut self, x: &[f64], v: &[f64], time: f64, full: bool);
    /// StateGatherAcceleration.
    fn state_gather_acceleration(&self, a: &mut [f64]);
    /// StateScatterAcceleration.
    fn state_scatter_acceleration(&mut self, a: &[f64]);
    /// LoadResidual_F: `R += c F`.
    fn load_residual_f(&self, r: &mut [f64], c: f64);
    /// LoadResidual_Mv: `R += c M w`.
    fn load_residual_mv(&self, r: &mut [f64], w: &[f64], c: f64);
    /// StateSolveCorrection: write `Dv` and the multipliers `L`, which hold the start of an iterative solve on entry.
    fn state_solve_correction(
        &mut self,
        system: Correction,
        dv: &mut [f64],
        l: &mut [f64],
    ) -> Result<(), LinearError>;

    /// GetNumConstraints.
    fn num_constraints(&self) -> usize {
        0
    }
    /// StateGatherReactions: the multipliers of the last step.
    fn state_gather_reactions(&self, _l: &mut [f64]) {}
    /// StateScatterReactions.
    fn state_scatter_reactions(&mut self, _l: &[f64]) {}
    /// StateOnEndStep: a step ended at this time.
    fn state_on_end_step(&mut self, _time: f64) {}
    /// StateModified: the system changed since the last step, so its matrix needs a new analysis.
    fn state_modified(&self) -> bool {
        false
    }
    /// StateIncrementX: `x_new = x ⊕ dx`. The default adds, for as many positions as velocities.
    fn state_increment_x(&self, x_new: &mut [f64], x: &[f64], dx: &[f64]) {
        for ((y, x), d) in x_new.iter_mut().zip(x).zip(dx) {
            *y = x + d;
        }
    }
    /// LoadResidual_CqL: `R += c Cqᵀ L`.
    fn load_residual_cql(&self, _r: &mut [f64], _l: &[f64], _c: f64) {}
    /// LoadConstraintJacobians: keep the constraint rows of the last scattered state for the next reactions.
    fn load_constraint_jacobians(&mut self) {}
    /// LoadConstraint_C: `Qc += c C` for constraints on the positions and `Qc += c_vel C` for constraints on the velocities, each
    /// term limited to `±clamp` if it is given.
    fn load_constraint_c(&self, _qc: &mut [f64], _c: f64, _c_vel: f64, _clamp: Option<f64>) {}
    /// LoadConstraint_Ct: `Qc += c Ct`, with `c_vel` for constraints on the velocities.
    fn load_constraint_ct(&self, _qc: &mut [f64], _c: f64, _c_vel: f64) {}
    /// LoadConstraint_Cqv: `Qc += c Cq w`.
    fn load_constraint_cqv(&self, _qc: &mut [f64], _w: &[f64], _c: f64) {}

    /// ChIntegrableIIorder::StateGatherDerivative: the packed derivative `[v; a]`. C++ leaves the velocities undefined.
    fn state_gather_derivative(&self, dydt: &mut [f64]) -> Result<(), LinearError> {
        let n = self.num_velocities();
        if dydt.len() != 2 * n {
            return Err(LinearError::InvalidInput);
        }
        let (v, a) = dydt.split_at_mut(n);
        self.state_gather(&mut vec![0.; self.num_positions()], v);
        self.state_gather_acceleration(a);
        Ok(())
    }
}

/// `x ⊕ s dx`.
pub(super) fn advance(system: &dyn Integrable, x: &[f64], dx: &[f64], s: f64) -> Vec<f64> {
    let step: Vec<f64> = dx.iter().map(|d| d * s).collect();
    let mut next = vec![0.; x.len()];
    system.state_increment_x(&mut next, x, &step);
    next
}

/// LoadConstraint_Bias: `Qc += c b` for the bias of `Cq a + b = 0` at `(x, v, t)`, from differences of `Cq v + Ct` along the motion
/// over `interval` seconds (0 stands for 1e-6). With `look_ahead` only later states are used. The system ends at `(x, v, t)`.
#[allow(clippy::too_many_arguments)]
pub fn load_constraint_bias(
    system: &mut dyn Integrable,
    qc: &mut [f64],
    x: &[f64],
    v: &[f64],
    t: f64,
    c: f64,
    interval: f64,
    look_ahead: bool,
) {
    let m = system.num_constraints();
    if m == 0 {
        return;
    }
    let delta = (if interval > 0. { interval } else { 1e-6 }).max(1e-12 * t.abs());
    // The interval between times that are represented exactly.
    let delta = (t + delta) - t;
    let mut residual = |k: f64| {
        let moved = if k == 0. {
            x.to_vec()
        } else {
            advance(system, x, v, k * delta)
        };
        system.state_scatter(&moved, v, t + k * delta, false);
        let mut g = vec![0.; m];
        system.load_constraint_cqv(&mut g, v, 1.);
        system.load_constraint_ct(&mut g, 1., 0.);
        system.load_constraint_c(&mut g, 0., 1., None);
        g
    };
    let scale = c / (2. * delta);
    if look_ahead {
        let (g2, g1, g0) = (residual(2.), residual(1.), residual(0.));
        for i in 0..m {
            qc[i] += scale * (4. * (g1[i] - g0[i]) - (g2[i] - g0[i]));
        }
    } else {
        let (after, before) = (residual(1.), residual(-1.));
        for i in 0..m {
            qc[i] += scale * (after[i] - before[i]);
        }
        system.state_scatter(x, v, t, false);
    }
}

/// StateSolveA: the accelerations `a` and multipliers `l` at `(x, v, t)`. With `scatter` the state goes to the system first. With a
/// penalty the constraints act as springs of its stiffness; as in C++ its damping is not used.
#[allow(clippy::too_many_arguments)]
pub fn state_solve_a(
    system: &mut dyn Integrable,
    a: &mut [f64],
    l: &mut [f64],
    x: &[f64],
    v: &[f64],
    t: f64,
    dt: f64,
    scatter: bool,
    penalty: Option<ConstraintPenalty>,
) -> Result<(), LinearError> {
    if scatter {
        system.state_scatter(x, v, t, false);
    }
    let mut r = vec![0.; a.len()];
    let mut qc = vec![0.; l.len()];
    system.load_residual_f(&mut r, 1.);
    let correction = |residual, constraints| Correction {
        residual,
        constraints,
        factors: [1., 0., 0.],
        setup: true,
        analyze: true,
    };
    let Some(penalty) = penalty else {
        load_constraint_bias(system, &mut qc, x, v, t, 1., dt.abs() / 100., false);
        return system.state_solve_correction(correction(&r, &qc), a, l);
    };
    l.fill(0.);
    if !l.is_empty() {
        system.load_constraint_c(l, -penalty.stiffness, -penalty.stiffness, None);
        system.load_residual_cql(&mut r, l, 1.);
    }
    let mut discarded = vec![0.; l.len()];
    system.state_solve_correction(correction(&r, &qc), a, &mut discarded)
}
