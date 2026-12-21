//! ChSystem::DoAssembly for independent bilateral rows. Unlike a direct
//! call to ChAssemblyAnalysis, the system computes the accelerations
//! separately even when a velocity projection is requested.
use super::analysis::AssemblySolver;
use super::{
    dot, AssemblyExit, AssemblyLevel, AssemblySettings, LinearError, Model, SliderPendulum, State,
};
use crate::solver::ChronoPsor;

/// Additional layout information used to scale assembly residuals.
pub trait SystemAssemblyModel<const N: usize, const M: usize>: Model<N, M> {
    /// (Total coordinates, leading translations) per variable, in order.
    fn variable_blocks(&self) -> &[(usize, usize)];
    /// Diagonal length of the model's bounding box.
    fn model_size(&self, time: f64, position: &[f64; N]) -> f64;
}

/// Include moving body centers, guide frames, both halves of the pivot
/// and the fixed support's spring attachment.
pub(super) fn slider_size(
    cart: [f64; 2],
    bob: [f64; 2],
    angle: f64,
    arm: f64,
    support: f64,
) -> f64 {
    let (sin, cos) = angle.sin_cos();
    let pivot = [bob[0] - arm * cos, bob[1] - arm * sin];
    let mut lo = [0f64; 2];
    let mut hi = [0f64; 2];
    for point in [cart, bob, pivot, [support, 0.]] {
        for i in 0..2 {
            lo[i] = lo[i].min(point[i]);
            hi[i] = hi[i].max(point[i]);
        }
    }
    (hi[0] - lo[0]).hypot(hi[1] - lo[1])
}

impl SystemAssemblyModel<4, 2> for SliderPendulum {
    fn variable_blocks(&self) -> &[(usize, usize)] {
        &[(1, 1), (3, 2)]
    }
    fn model_size(&self, _: f64, q: &[f64; 4]) -> f64 {
        slider_size([q[0], 0.], [q[1], q[2]], q[3], self.arm, 0.)
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SystemAssemblySettings {
    pub max_iterations: usize,
    pub relative_tolerance_update: f64,
    pub absolute_tolerance_update: f64,
    pub absolute_tolerance_residual: f64,
    pub acceleration_tolerance: f64,
    /// None uses sparse LU on the full saddle matrix. PSOR starts each correction
    /// at zero, as ChAssemblyAnalysis clears its multipliers before solves.
    pub solver: Option<ChronoPsor>,
}

impl Default for SystemAssemblySettings {
    fn default() -> Self {
        Self {
            max_iterations: 6,
            relative_tolerance_update: 1e-6,
            absolute_tolerance_update: 1e-6,
            absolute_tolerance_residual: 1e-10,
            acceleration_tolerance: 1e-4,
            solver: None,
        }
    }
}

impl SystemAssemblySettings {
    fn analysis_options(self, bias_interval: f64) -> Result<AssemblySettings, LinearError> {
        if !self.acceleration_tolerance.is_finite()
            || self.acceleration_tolerance < 0.
            || self
                .solver
                .is_some_and(|s| !s.valid() || s.max_iterations > 100_000)
        {
            return Err(LinearError::InvalidInput);
        }
        let options = AssemblySettings {
            dt: 1e-6,
            max_iterations: self.max_iterations,
            relative_tolerance_update: self.relative_tolerance_update,
            absolute_tolerance_update: self.absolute_tolerance_update,
            absolute_tolerance_residual: self.absolute_tolerance_residual,
            bias_interval,
        };
        if !options.valid() {
            return Err(LinearError::InvalidInput);
        }
        Ok(options)
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SystemAssemblyReport {
    pub exit_flag: AssemblyExit,
    pub solve_calls: u64,
    pub position_solves: usize,
    pub model_size: f64,
    pub position_residual: f64,
    pub velocity_residual: f64,
    pub acceleration_error: f64,
}

impl<const N: usize, const M: usize> State<N, M> {
    /// Perform assembly without advancing time. Position exhaustion
    /// or an inaccurate acceleration is a diagnostic on the committed
    /// state. Invalid data and numerical failure preserve the prior state.
    pub fn do_assembly(
        &mut self,
        model: &impl SystemAssemblyModel<N, M>,
        level: AssemblyLevel,
        settings: SystemAssemblySettings,
    ) -> Result<SystemAssemblyReport, LinearError> {
        self.assemble_at_interval(model, level, settings, 0.)
    }

    fn assemble_at_interval(
        &mut self,
        model: &impl SystemAssemblyModel<N, M>,
        level: AssemblyLevel,
        settings: SystemAssemblySettings,
        bias_interval: f64,
    ) -> Result<SystemAssemblyReport, LinearError> {
        let options = settings.analysis_options(bias_interval)?;
        let blocks = model.variable_blocks();
        let mut width = 0;
        for &(n, t) in blocks {
            if n == 0 || n > N - width || t > n {
                return Err(LinearError::InvalidInput);
            }
            width += n;
        }
        if width != N {
            return Err(LinearError::InvalidInput);
        }
        let mut next = *self;
        let first = match level {
            AssemblyLevel::Full => AssemblyLevel::PositionVelocity,
            AssemblyLevel::VelocityAcceleration => AssemblyLevel::Velocity,
            other => other,
        };
        let solver = settings
            .solver
            .map_or(AssemblySolver::SparseLu, AssemblySolver::Psor);
        let mut report = next.assemble_with(model, first, options, solver)?;
        if first != level {
            let acceleration =
                next.assemble_with(model, AssemblyLevel::Acceleration, options, solver)?;
            report.solve_calls += acceleration.solve_calls;
        }
        let check = level.includes(AssemblyLevel::Acceleration)
            && report.exit_flag != AssemblyExit::NotConverged;
        let mut result = SystemAssemblyReport {
            exit_flag: report.exit_flag,
            solve_calls: report.solve_calls,
            position_solves: report.position_solves,
            model_size: model.model_size(next.time, &next.position),
            position_residual: 0.,
            velocity_residual: 0.,
            acceleration_error: 0.,
        };
        if !result.model_size.is_finite() || result.model_size < 0. {
            return Err(LinearError::NumericalBreakdown);
        }
        next.check_assembly(model, blocks, check.then_some(bias_interval), &mut result)?;
        if result.acceleration_error > settings.acceleration_tolerance {
            result.exit_flag = AssemblyExit::AccelerationInaccurate;
        }
        *self = next;
        Ok(result)
    }

    fn check_assembly(
        &self,
        model: &impl SystemAssemblyModel<N, M>,
        blocks: &[(usize, usize)],
        bias_interval: Option<f64>,
        result: &mut SystemAssemblyReport,
    ) -> Result<(), LinearError> {
        let rows = model.constraints(self.time, &self.position);
        let ct = model.constraint_time_derivatives(self.time, &self.position);
        let mut scale = [1.; N];
        let mut start = 0;
        for &(n, t) in blocks {
            scale[start..start + t].fill(result.model_size);
            start += n;
        }
        for (row, b) in rows.iter().zip(ct) {
            let mut size = 0.;
            let mut speed = b.abs();
            for (i, j) in row.jacobian.iter().enumerate() {
                size += j.abs() * scale[i];
                speed += (j * self.velocity[i]).abs();
            }
            if !size.is_finite() || !speed.is_finite() {
                return Err(LinearError::NumericalBreakdown);
            }
            if size > 0. {
                result.position_residual = result.position_residual.max(row.value.abs() / size);
            }
            if speed > 0. {
                let residual = (dot(&row.jacobian, &self.velocity) + b).abs();
                result.velocity_residual = result.velocity_residual.max(residual / speed);
            }
        }
        if let Some(interval) = bias_interval.filter(|_| M != 0) {
            // Gross forces count each reaction separately, before cancellation.
            let mass = model.inertia();
            let bias = self.constraint_bias(model, interval, true)?;
            let mut gross = model
                .forces(self.time, &self.position, &self.velocity)
                .map(f64::abs);
            for (row, l) in rows.iter().zip(self.multipliers) {
                for (g, j) in gross.iter_mut().zip(row.jacobian) {
                    *g += (j * l).abs();
                }
            }
            let mut norms = Vec::with_capacity(blocks.len());
            let mut start = 0;
            for &(n, _) in blocks {
                let norm = (start..start + n)
                    .map(|k| gross[k] * gross[k] / mass[k])
                    .sum::<f64>();
                norms.push(norm);
                start += n;
            }
            let total = norms.iter().sum::<f64>().sqrt();
            if !total.is_finite() {
                return Err(LinearError::NumericalBreakdown);
            }
            for (row, b) in rows.iter().zip(bias) {
                let mut sigma = 0.;
                let mut g_row = 0.;
                let mut start = 0;
                for (&(n, _), norm) in blocks.iter().zip(&norms) {
                    let mut g = 0.;
                    for (k, j) in row.jacobian.iter().enumerate().skip(start).take(n) {
                        let value = j * j / mass[k];
                        g += value;
                        g_row += value;
                    }
                    sigma += (g * norm).sqrt();
                    start += n;
                }
                let cqa = dot(&row.jacobian, &self.acceleration);
                let magnitude = cqa.abs() + b.abs() + sigma + 1e-8 * g_row.sqrt() * total;
                if !magnitude.is_finite() {
                    return Err(LinearError::NumericalBreakdown);
                }
                if magnitude > 0. {
                    result.acceleration_error =
                        result.acceleration_error.max((cqa + b).abs() / magnitude);
                }
            }
        }
        if !result.position_residual.is_finite() || !result.velocity_residual.is_finite() {
            return Err(LinearError::NumericalBreakdown);
        }
        Ok(())
    }
}

/// Work over one kinematics request. A frame already at or past the
/// target returns Success with zero steps and no final assembly.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct KinematicsReport {
    pub exit_flag: AssemblyExit,
    pub steps: usize,
    pub last_step: f64,
    pub position_solves: usize,
    pub solve_calls: u64,
    pub last: Option<SystemAssemblyReport>,
}

impl<const N: usize, const M: usize> State<N, M> {
    /// Advance the clock by a signed step and assemble all three levels.
    /// Free coordinates are not integrated by a kinematic analysis.
    pub fn do_step_kinematics(
        &mut self,
        model: &impl SystemAssemblyModel<N, M>,
        step_size: f64,
        settings: SystemAssemblySettings,
    ) -> Result<KinematicsReport, LinearError> {
        self.kinematics(model, None, step_size, settings)
    }

    /// Advance by repeated full assemblies. Chrono adjusts the last step
    /// when the remaining interval is below 1.3 steps. Its acceleration
    /// stencil keeps the original step size throughout the request.
    pub fn do_frame_kinematics(
        &mut self,
        model: &impl SystemAssemblyModel<N, M>,
        frame_time: f64,
        step_size: f64,
        settings: SystemAssemblySettings,
    ) -> Result<KinematicsReport, LinearError> {
        self.kinematics(model, Some(frame_time), step_size, settings)
    }

    fn kinematics(
        &mut self,
        model: &impl SystemAssemblyModel<N, M>,
        target: Option<f64>,
        step_size: f64,
        settings: SystemAssemblySettings,
    ) -> Result<KinematicsReport, LinearError> {
        const MAX_STEPS: usize = 10_000;
        if !self.finite()
            || !step_size.is_finite()
            || step_size == 0.
            || target.is_some_and(|frame| !frame.is_finite() || step_size < 0.)
        {
            return Err(LinearError::InvalidInput);
        }
        let bias_interval = step_size.abs() / 1000.;
        settings.analysis_options(bias_interval)?;
        let mut result = KinematicsReport {
            exit_flag: AssemblyExit::Success,
            steps: 0,
            last_step: step_size,
            position_solves: 0,
            solve_calls: 0,
            last: None,
        };
        let mut next = *self;
        loop {
            let mut h = step_size;
            if let Some(frame) = target {
                let left = frame - next.time;
                if left < 1e-12 {
                    break;
                }
                if left / step_size > MAX_STEPS as f64 + 0.3 || result.steps >= MAX_STEPS {
                    return Err(LinearError::InvalidInput);
                }
                if left < 1.3 * step_size {
                    h = left;
                }
            }
            let time = next.time + h;
            if !time.is_finite() || time == next.time {
                return Err(LinearError::NumericalBreakdown);
            }
            next.time = time;
            let report =
                next.assemble_at_interval(model, AssemblyLevel::Full, settings, bias_interval)?;
            result.steps += 1;
            result.last_step = h;
            result.position_solves += report.position_solves;
            result.solve_calls += report.solve_calls;
            result.exit_flag = report.exit_flag;
            result.last = Some(report);
            if target.is_none() || report.exit_flag == AssemblyExit::NotConverged {
                break;
            }
        }
        *self = next;
        Ok(result)
    }
}
