//! Acceleration-based HHT step for a nonlinear network. The trial state
//! stays local until convergence or explicit acceptance of a fixed step.
use super::{
    convergence::{ConvergenceHistory, Update},
    Network, State, StepPolicy,
};
use crate::{
    dense::Cholesky,
    linear::{CsrMatrix, LinearError},
};

fn solve_correction(
    tangent: &[f64],
    rhs: &[f64],
    is_spatial: bool,
) -> Result<Vec<f64>, LinearError> {
    if !is_spatial {
        return Cholesky::new(tangent)?.solve(rhs);
    }
    // Geometric stiffness under compression can be indefinite. Axial
    // damping along a changing direction can also break symmetry.
    let n = rhs.len();
    if n == 0 || n.checked_mul(n) != Some(tangent.len()) {
        return Err(LinearError::InvalidInput);
    }
    let entries = tangent
        .iter()
        .enumerate()
        .filter_map(|(i, &value)| (value != 0.).then_some((i / n, i % n, value)));
    CsrMatrix::from_triplets(n, entries)?
        .factor_lu()?
        .solve(rhs)
}

pub(super) fn advance(
    model: &Network,
    state: &State,
    load: &[f64],
    dt: f64,
) -> Result<State, LinearError> {
    trial(model, state, load, dt, None, StepPolicy::default()).map(|(s, _)| s)
}

pub(super) fn trial(
    model: &Network,
    state: &State,
    load: &[f64],
    dt: f64,
    relative_tolerance: Option<f64>,
    policy: StepPolicy,
) -> Result<(State, bool), LinearError> {
    let time = state.time + dt;
    if !time.is_finite() || time <= state.time {
        return Err(LinearError::NumericalBreakdown);
    }
    let alpha = model.options.hht_alpha;
    let weight = 1. + alpha;
    let gamma = 0.5 - alpha;
    let beta = 0.25 * (1. - alpha).powi(2);
    let correct_x = dt * (dt * beta);
    let correct_v = dt * gamma;
    let predict_x = dt * (dt * (0.5 - beta));
    let predict_v = dt * (1. - gamma);
    if !correct_x.is_finite() || !correct_v.is_finite() {
        return Err(LinearError::NumericalBreakdown);
    }

    // As in ChTimestepperHHT::PrepareStep without step control, the first
    // iterate uses zero endpoint acceleration.
    let n = model.masses.len();
    let mut acceleration = if relative_tolerance.is_some() && policy.enabled {
        state.acceleration.clone()
    } else {
        vec![0.; n]
    };
    let mut converged = false;
    let mut checks = ConvergenceHistory::default();
    let mut displacement = vec![0.; n];
    let mut velocity = vec![0.; n];
    let mut rhs = vec![0.; n];
    for iterations in 0..=model.options.max_iterations {
        // Reconstruct from the committed state to avoid drift from repeated
        // displacement and velocity updates during the nonlinear solve.
        for i in 0..n {
            displacement[i] = state.displacement[i]
                + dt * state.velocity[i]
                + predict_x * state.acceleration[i]
                + correct_x * acceleration[i];
            velocity[i] =
                state.velocity[i] + predict_v * state.acceleration[i] + correct_v * acceleration[i];
            if !displacement[i].is_finite() || !velocity[i].is_finite() {
                return Err(LinearError::NumericalBreakdown);
            }
        }

        // Multiply Chrono's force equation by (1 + alpha), so the mass
        // coefficient is one and the residual is measured in force units.
        let (force, tangent) = model.evaluate_material(
            &displacement,
            &velocity,
            load,
            weight * correct_x,
            weight * correct_v,
            &state.history,
        )?;
        let mut residual = 0_f64;
        for i in 0..n {
            rhs[i] = weight * force[i] - alpha * state.force[i] - model.masses[i] * acceleration[i];
            if !rhs[i].is_finite() {
                return Err(LinearError::NumericalBreakdown);
            }
            residual = residual.max(rhs[i].abs());
        }
        let terminated = !converged
            && !policy.enabled
            && policy.accept_terminated
            && iterations == model.options.max_iterations;
        if converged
            || terminated
            || (relative_tolerance.is_none() && residual <= model.options.tolerance)
        {
            // Store the actual endpoint force. The weighted force was used
            // only for this step's acceleration balance.
            // This history belongs to the candidate endpoint, so a failed
            // subsequent subdivision cannot alter the original interval.
            let mut history = state.history.clone();
            model.commit_material(&displacement, &velocity, &mut history)?;
            return Ok((
                State {
                    history,
                    time,
                    displacement,
                    velocity,
                    acceleration,
                    force,
                    load: load.to_vec(),
                    iterations,
                    residual,
                    convergence: checks.last,
                },
                terminated,
            ));
        }
        // Count corrections, allowing the final one a residual evaluation.
        if iterations == model.options.max_iterations {
            break;
        }
        let correction = solve_correction(
            &tangent,
            &rhs,
            matches!(model.elements, super::Elements::Spatial(_)),
        )?;
        if let Some(rtol) = relative_tolerance {
            // ChTimestepperImplicit checks the residual before the current
            // correction and the WRMS update against the previous step.
            // Still apply the correction and re-evaluate the endpoint for
            // committed material history and diagnostics.
            let atol = model.options.tolerance;
            let norm = rhs
                .iter()
                .fold(0_f64, |r, &x| crate::math::hypot(r, x / weight));
            converged = checks.check(
                norm,
                0.,
                rtol,
                Update {
                    delta: &correction,
                    previous: &state.acceleration,
                    absolute: atol,
                },
                Update {
                    delta: &[],
                    previous: &[],
                    absolute: atol,
                },
            )?;
        }
        for (a, delta) in acceleration.iter_mut().zip(correction) {
            *a += delta;
            if !a.is_finite() {
                return Err(LinearError::NumericalBreakdown);
            }
        }
    }
    Err(LinearError::NoConvergence)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::nonlinear::Options;

    #[test]
    fn spatial_correction_pivots_on_a_nonsymmetric_tangent() {
        let tangent = [0., 2., 3., -1.];
        let rhs = [-4., 5.];
        assert_eq!(solve_correction(&tangent, &rhs, true).unwrap(), [1., -2.]);
        assert_eq!(
            solve_correction(&tangent, &rhs, false),
            Err(LinearError::NotSymmetric)
        );
        assert_eq!(
            solve_correction(&[0., 0., 1., 0.], &rhs, true),
            Err(LinearError::NumericalBreakdown)
        );
    }

    #[test]
    fn count_corrections_and_check_the_final_allowed_iterate() {
        let options = Options {
            max_iterations: 1,
            ..Options::default()
        };
        let mut network = Network::new(vec![1.], vec![], options).unwrap();
        network.step(0.25, &[0.]).unwrap();
        assert_eq!(network.state().iterations, 0);
        network.step(0.25, &[2.]).unwrap();
        assert_eq!(network.state().iterations, 1);
        assert_eq!(network.state().residual, 0.);
        assert_eq!(network.state().acceleration, [2.]);
    }

    #[test]
    fn unrepresentable_time_and_predictor_preserve_committed_state() {
        let mut network = Network::new(vec![1.], vec![], Options::default()).unwrap();
        network.step(1., &[1.]).unwrap();
        let accepted = network.state().clone();
        for dt in [f64::MIN_POSITIVE, f64::MAX] {
            assert_eq!(
                network.step(dt, &[1.]),
                Err(LinearError::NumericalBreakdown)
            );
            assert_eq!(network.state(), &accepted);
        }
    }
}
