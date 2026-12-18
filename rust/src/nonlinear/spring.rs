//! Scalar spring and viscous damper contributions to a nonlinear network.
use super::Network;
use crate::linear::LinearError;

/// Spring and damper in parallel. Extension is the displacement at `a`
/// minus that at `b`. The undeformed configuration has zero extension.
#[derive(Clone, Copy, Debug)]
pub struct Spring {
    /// First degree of freedom.
    pub a: usize,
    /// Second degree of freedom, or stationary ground for `None`.
    pub b: Option<usize>,
    /// Linear stiffness in N/m.
    pub stiffness: f64,
    /// Cubic hardening coefficient in N/m³.
    pub cubic: f64,
    /// Viscous damping in N s/m.
    pub damping: f64,
}

impl Spring {
    pub(super) fn validate(&self, n: usize) -> Result<(), LinearError> {
        if self.a >= n
            || self.b.is_some_and(|b| b >= n || self.a == b)
            || [self.stiffness, self.cubic, self.damping]
                .iter()
                .any(|&v| !v.is_finite() || v < 0.)
        {
            return Err(LinearError::InvalidInput);
        }
        Ok(())
    }
}

impl Network {
    /// Return net force and the row-major tangent M + kx K(x) + cv C.
    pub(super) fn evaluate_springs(
        &self,
        springs: &[Spring],
        x: &[f64],
        v: &[f64],
        load: &[f64],
        kx: f64,
        cv: f64,
    ) -> Result<(Vec<f64>, Vec<f64>), LinearError> {
        let n = self.masses.len();
        let mut force = load.to_vec();
        let mut tangent = vec![0.; n * n];
        for (i, &mass) in self.masses.iter().enumerate() {
            tangent[i * n + i] = mass;
        }
        for spring in springs {
            let a = spring.a;
            let d = x[a] - spring.b.map_or(0., |b| x[b]);
            let speed = v[a] - spring.b.map_or(0., |b| v[b]);
            // Multiply the coefficient first to avoid squaring a large
            // extension unnecessarily for linear springs.
            let hardening = spring.cubic * d * d;
            let restoring = (spring.stiffness + hardening) * d + spring.damping * speed;
            let slope = kx * (spring.stiffness + 3. * hardening) + cv * spring.damping;
            force[a] -= restoring;
            tangent[a * n + a] += slope;
            if let Some(b) = spring.b {
                force[b] += restoring;
                tangent[b * n + b] += slope;
                tangent[a * n + b] -= slope;
                tangent[b * n + a] -= slope;
            }
        }
        if force.iter().chain(&tangent).any(|v| !v.is_finite()) {
            return Err(LinearError::NumericalBreakdown);
        }
        Ok((force, tangent))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::nonlinear::Options;

    const PAIR: Spring = Spring {
        a: 0,
        b: Some(1),
        stiffness: 2.,
        cubic: 0.5,
        damping: 3.,
    };
    const GROUND: Spring = Spring {
        a: 1,
        b: None,
        stiffness: 1.,
        cubic: 2.,
        damping: 4.,
    };

    fn network(springs: Vec<Spring>) -> Network {
        Network::new(vec![2., 4.], springs, Options::default()).unwrap()
    }

    #[test]
    fn internal_loads_cancel_and_ground_adds_one_diagonal() {
        let evaluate = |model: Network| {
            model
                .evaluate(&[2., -1.], &[0.5, -0.5], &[6., 10.], 0.5, 0.25)
                .unwrap()
        };
        let (force, tangent) = evaluate(network(vec![PAIR]));
        assert_eq!(force, [-16.5, 32.5]);
        assert_eq!(force.iter().sum::<f64>(), 16.);
        assert_eq!(tangent, [10.5, -8.5, -8.5, 12.5]);
        let (force, tangent) = evaluate(network(vec![PAIR, GROUND]));
        assert_eq!(force, [-16.5, 37.5]);
        assert_eq!(tangent, [10.5, -8.5, -8.5, 17.]);
    }

    #[test]
    fn effective_tangent_matches_directional_derivative_of_residual() {
        let model = network(vec![PAIR, GROUND]);
        let x = [-0.8, 0.3];
        let v = [0.4, -0.6];
        let direction = [-0.5, 1.2];
        let (kx, cv) = (0.2, 0.7);
        let (_, tangent) = model.evaluate(&x, &v, &[0.; 2], kx, cv).unwrap();
        let residual = |step: f64| {
            let mut u = x;
            let mut w = v;
            for i in 0..2 {
                u[i] += kx * step * direction[i];
                w[i] += cv * step * direction[i];
            }
            let (force, _) = model.evaluate(&u, &w, &[0.; 2], 0., 0.).unwrap();
            [
                2. * step * direction[0] - force[0],
                4. * step * direction[1] - force[1],
            ]
        };
        let h = 1e-5;
        let plus = residual(h);
        let minus = residual(-h);
        for i in 0..2 {
            let measured = (plus[i] - minus[i]) / (2. * h);
            let predicted = tangent[2 * i] * direction[0] + tangent[2 * i + 1] * direction[1];
            assert!((measured - predicted).abs() < 1e-8);
        }
    }

    #[test]
    fn invalid_endpoints_coefficients_and_arithmetic_are_rejected() {
        for invalid in [
            Spring { a: 2, ..PAIR },
            Spring { b: Some(2), ..PAIR },
            Spring { b: Some(0), ..PAIR },
            Spring {
                stiffness: -1.,
                ..PAIR
            },
            Spring {
                cubic: f64::INFINITY,
                ..PAIR
            },
            Spring {
                damping: f64::NAN,
                ..PAIR
            },
        ] {
            assert_eq!(invalid.validate(2), Err(LinearError::InvalidInput));
        }
        let model = network(vec![PAIR]);
        assert_eq!(
            model.evaluate(&[1e150, 0.], &[0.; 2], &[0.; 2], 1., 0.),
            Err(LinearError::NumericalBreakdown)
        );
        assert_eq!(
            model.evaluate(&[0.; 2], &[0.; 2], &[0.; 2], f64::MAX, 0.),
            Err(LinearError::NumericalBreakdown)
        );
    }
}
