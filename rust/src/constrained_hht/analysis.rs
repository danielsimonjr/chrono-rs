//! ChAssemblyAnalysis for independent bilateral position constraints.
//! The requested levels are processed in order, without advancing time.
use super::{correction, schur_factor, Constraint, LinearError, Model, State, MAX_DOF};
use crate::linear::CsrMatrix;
use crate::solver::{ChronoPsor, Constraint as SolverRow};

/// Combinations of Chrono's POSITION (1), VELOCITY (2) and ACCELERATION (4).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(u16)]
pub enum AssemblyLevel {
    Position = 1,
    Velocity = 2,
    PositionVelocity = 3,
    Acceleration = 4,
    PositionAcceleration = 5,
    VelocityAcceleration = 6,
    #[default]
    Full = 0xffff,
}

impl AssemblyLevel {
    pub const fn from_mask(mask: u32) -> Option<Self> {
        match mask {
            1 => Some(Self::Position),
            2 => Some(Self::Velocity),
            3 => Some(Self::PositionVelocity),
            4 => Some(Self::Acceleration),
            5 => Some(Self::PositionAcceleration),
            6 => Some(Self::VelocityAcceleration),
            7 | 0xffff => Some(Self::Full),
            _ => None,
        }
    }

    pub(super) fn includes(self, level: Self) -> bool {
        (self as u16 & level as u16) != 0
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AssemblyExit {
    NotConverged,
    Success,
    AbsTolResidual,
    RelTolUpdate,
    AbsTolUpdate,
    AccelerationInaccurate,
}

impl AssemblyExit {
    pub const fn name(self) -> &'static str {
        match self {
            Self::NotConverged => "NOT_CONVERGED",
            Self::Success => "SUCCESS",
            Self::AbsTolResidual => "ABSTOL_RESIDUAL",
            Self::RelTolUpdate => "RELTOL_UPDATE",
            Self::AbsTolUpdate => "ABSTOL_UPDATE",
            Self::AccelerationInaccurate => "ACCELERATION_INACCURATE",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AssemblySettings {
    /// Internal velocity-level interval. The system clock does not advance.
    pub dt: f64,
    pub max_iterations: usize,
    pub relative_tolerance_update: f64,
    pub absolute_tolerance_update: f64,
    pub absolute_tolerance_residual: f64,
    /// Zero selects the default 1e-6 for the forward bias stencil.
    pub bias_interval: f64,
}

impl Default for AssemblySettings {
    fn default() -> Self {
        Self {
            dt: 1e-7,
            max_iterations: 10,
            relative_tolerance_update: 1e-6,
            absolute_tolerance_update: 1e-6,
            absolute_tolerance_residual: 1e-10,
            bias_interval: 0.,
        }
    }
}

impl AssemblySettings {
    pub(super) fn valid(self) -> bool {
        (1..=256).contains(&self.max_iterations)
            && self.dt.is_finite()
            && self.dt > 0.
            && [
                self.relative_tolerance_update,
                self.absolute_tolerance_update,
                self.absolute_tolerance_residual,
                self.bias_interval,
            ]
            .into_iter()
            .all(|v| v.is_finite() && v >= 0.)
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AssemblyReport<const M: usize> {
    pub exit_flag: AssemblyExit,
    /// ChAssemblyAnalysis::GetLastIters is the zero-based loop index
    /// at termination, or the full iteration limit on exhaustion.
    pub last_iterations: usize,
    pub position_solves: usize,
    pub solve_calls: u64,
    /// Last assembly multipliers. Only acceleration assembly replaces
    /// the physical reactions stored in State.
    pub multipliers: [f64; M],
}

impl<const M: usize> AssemblyReport<M> {
    // The C++ getters retain the initial values. The implementation
    // tests local norms and never assigns the two member variables.
    pub const fn last_residual_norm(&self) -> f64 {
        1e-10
    }
    pub const fn last_update_norm(&self) -> f64 {
        1e-6
    }
}

#[derive(Clone, Copy)]
pub(super) enum AssemblySolver {
    Schur,
    SparseLu,
    Psor(ChronoPsor),
}

// Place multipliers before velocities in the sparse saddle system.
// Eliminating the momentum variables first would compute some very
// small constrained velocities by subtracting large terms. This can
// destroy the relative accuracy of the velocity-level residual.
fn sparse_correction<const N: usize, const M: usize>(
    mass: &[f64; N],
    rows: &[Constraint<N>; M],
    rhs: [f64; N],
    bias: [f64; M],
) -> Result<([f64; N], [f64; M]), LinearError> {
    let mut entries = Vec::new();
    for (i, &m) in mass.iter().enumerate() {
        entries.push((M + i, M + i, m));
    }
    for (k, row) in rows.iter().enumerate() {
        for (i, &j) in row.jacobian.iter().enumerate() {
            if j != 0. {
                entries.push((k, M + i, j));
                entries.push((M + i, k, j));
            }
        }
    }
    let matrix = CsrMatrix::from_triplets(M + N, entries)?;
    let mut load = Vec::with_capacity(M + N);
    load.extend(bias.map(|b| -b));
    load.extend(rhs);
    let x = matrix.factor_lu()?.solve(&load)?;
    Ok((
        std::array::from_fn(|i| x[M + i]),
        std::array::from_fn(|i| -x[i]),
    ))
}

fn norm(v: &[f64]) -> f64 {
    v.iter().fold(0f64, |m, x| m.max(x.abs()))
}

impl<const N: usize, const M: usize> State<N, M> {
    /// Assemble positions, velocities and/or accelerations on a trial
    /// state. A limited position solve still applies its final update and
    /// any requested higher levels. Invalid inputs and numerical errors
    /// preserve the original state.
    pub fn assemble(
        &mut self,
        model: &impl Model<N, M>,
        level: AssemblyLevel,
        settings: AssemblySettings,
    ) -> Result<AssemblyReport<M>, LinearError> {
        self.assemble_with(model, level, settings, AssemblySolver::Schur)
    }

    pub(super) fn assemble_with(
        &mut self,
        model: &impl Model<N, M>,
        level: AssemblyLevel,
        settings: AssemblySettings,
        solver: AssemblySolver,
    ) -> Result<AssemblyReport<M>, LinearError> {
        let mass = model.inertia();
        if N == 0
            || N > MAX_DOF
            || M > N
            || !self.finite()
            || !settings.valid()
            || mass
                .iter()
                .any(|&m| !m.is_finite() || m <= 0. || !m.recip().is_finite())
        {
            return Err(LinearError::InvalidInput);
        }
        let inverse = mass.map(f64::recip);
        let mut gram = if matches!(solver, AssemblySolver::Schur) {
            vec![0.; M * M]
        } else {
            Vec::new()
        };
        let mut next = *self;
        let mut report = AssemblyReport {
            exit_flag: AssemblyExit::Success,
            last_iterations: 0,
            position_solves: 0,
            solve_calls: 0,
            multipliers: [0.; M],
        };
        let constraints = |q: &[f64; N]| {
            let rows = model.constraints(self.time, q);
            if rows
                .iter()
                .all(|r| r.value.is_finite() && r.jacobian.iter().all(|x| x.is_finite()))
            {
                Ok(rows)
            } else {
                Err(LinearError::NumericalBreakdown)
            }
        };
        let mut solve = |rows: &[Constraint<N>; M], rhs: [f64; N], bias: [f64; M]| {
            if !rhs.iter().chain(&bias).all(|x| x.is_finite()) {
                return Err(LinearError::NumericalBreakdown);
            }
            report.solve_calls += 1;
            if matches!(solver, AssemblySolver::SparseLu) {
                return sparse_correction(&mass, rows, rhs, bias);
            }
            if let AssemblySolver::Psor(psor) = solver {
                let mut constraints: Vec<_> = rows
                    .iter()
                    .zip(bias)
                    .map(|(row, b)| {
                        SolverRow::bilateral(
                            row.jacobian
                                .iter()
                                .copied()
                                .enumerate()
                                .filter(|&(_, v)| v != 0.)
                                .collect(),
                            b,
                        )
                    })
                    .collect();
                let free: [f64; N] = std::array::from_fn(|i| rhs[i] * inverse[i]);
                let result = psor
                    .solve(&inverse, &free, &mut constraints)
                    .map_err(|_| LinearError::NumericalBreakdown)?;
                let velocity = result
                    .velocity
                    .try_into()
                    .map_err(|_| LinearError::NumericalBreakdown)?;
                let multipliers = std::array::from_fn(|i| constraints[i].lambda);
                return Ok((velocity, multipliers));
            }
            if M == 0 {
                return Ok((std::array::from_fn(|i| rhs[i] * inverse[i]), [0.; M]));
            }
            let factor = schur_factor(&inverse, rows, &mut gram)?;
            correction(&inverse, rows, &factor, rhs, bias)
        };
        if level.includes(AssemblyLevel::Position) {
            report.exit_flag = AssemblyExit::NotConverged;
            for iteration in 0..settings.max_iterations {
                report.last_iterations = iteration;
                report.multipliers = [0.; M];
                let rows = constraints(&next.position)?;
                let violation = rows.map(|r| r.value);
                if norm(&violation) < settings.absolute_tolerance_residual {
                    report.exit_flag = AssemblyExit::AbsTolResidual;
                    break;
                }
                let (dx, l) = solve(&rows, [0.; N], violation)?;
                report.multipliers = l;
                report.position_solves += 1;
                for (q, delta) in next.position.iter_mut().zip(dx) {
                    *q += delta;
                }
                if !next.finite() {
                    return Err(LinearError::NumericalBreakdown);
                }
                if norm(&dx) < settings.absolute_tolerance_update {
                    report.exit_flag = AssemblyExit::AbsTolUpdate;
                    break;
                }
                // Chrono checks the update vector for zeros before
                // dividing by X, and skips mismatched state dimensions.
                if model.equal_state_dimensions()
                    && !dx.contains(&0.)
                    && dx
                        .iter()
                        .zip(next.position)
                        .all(|(d, x)| (d / x).abs() < settings.relative_tolerance_update)
                {
                    report.exit_flag = AssemblyExit::RelTolUpdate;
                    break;
                }
                report.last_iterations = iteration + 1;
            }
        }
        let rows = constraints(&next.position)?;
        let velocity = level.includes(AssemblyLevel::Velocity);
        let ct = if velocity {
            model.constraint_time_derivatives(next.time, &next.position)
        } else {
            [0.; M]
        };
        if velocity {
            // The recovery speed is zero. Position drift contributes
            // nothing to the projection of a bilateral row.
            let momentum = std::array::from_fn(|i| mass[i] * next.velocity[i]);
            (next.velocity, report.multipliers) = solve(&rows, momentum, ct)?;
        }
        if level.includes(AssemblyLevel::Acceleration) {
            let bias = next.constraint_bias(model, settings.bias_interval, true)?;
            let f = model.forces(next.time, &next.position, &next.velocity);
            if velocity {
                let dt = settings.dt;
                let rhs = std::array::from_fn(|i| dt * f[i] + mass[i] * next.velocity[i]);
                let qc = std::array::from_fn(|i| ct[i] + dt * bias[i]);
                let (v2, impulse) = solve(&rows, rhs, qc)?;
                next.acceleration =
                    std::array::from_fn(|i| (v2[i] - next.velocity[i]) * dt.recip());
                next.multipliers = impulse.map(|x| x * dt.recip());
            } else {
                (next.acceleration, next.multipliers) = solve(&rows, f, bias)?;
            }
            report.multipliers = next.multipliers;
        } else if report.position_solves != 0 {
            next.acceleration = model.gather_acceleration(self, &next, self.acceleration);
        }
        if !next.finite() {
            return Err(LinearError::NumericalBreakdown);
        }
        *self = next;
        Ok(report)
    }
}
