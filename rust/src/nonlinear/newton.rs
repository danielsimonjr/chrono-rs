//! Acceleration-based HHT step for a nonlinear network. The trial state
//! stays local until the endpoint equilibrium satisfies the force tolerance.
use super::{Network, State};
use crate::{dense::Cholesky, linear::LinearError};

pub(super) fn advance(
    model: &Network,
    state: &State,
    load: &[f64],
    dt: f64,
) -> Result<State, LinearError> {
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
    let mut acceleration = vec![0.; n];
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
        let (force, tangent) = model.evaluate(
            &displacement,
            &velocity,
            load,
            weight * correct_x,
            weight * correct_v,
        )?;
        let mut residual = 0_f64;
        for i in 0..n {
            rhs[i] = weight * force[i] - alpha * state.force[i] - model.masses[i] * acceleration[i];
            if !rhs[i].is_finite() {
                return Err(LinearError::NumericalBreakdown);
            }
            residual = residual.max(rhs[i].abs());
        }
        if residual <= model.options.tolerance {
            // Store the actual endpoint force. The weighted force was used
            // only for this step's acceleration balance.
            return Ok(State {
                time,
                displacement,
                velocity,
                acceleration,
                force,
                load: load.to_vec(),
                iterations,
                residual,
            });
        }
        // Count corrections, allowing the final one a residual evaluation.
        if iterations == model.options.max_iterations {
            break;
        }
        let correction = Cholesky::new(&tangent)?.solve(&rhs)?;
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
