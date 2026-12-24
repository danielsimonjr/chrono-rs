//! Steady-state response of a linear structure to harmonic loading.
//! Uses the same Rayleigh damping convention as [crate::newmark].

mod sparse;
pub use sparse::factor_sparse;

use crate::{
    dense::{validate, Cholesky},
    linear::LinearError,
};
use std::f64::consts::TAU;

/// Complex displacement amplitudes. At time t, the physical displacement
/// is `real * cos(ω t) - imaginary * sin(ω t)`.
#[derive(Clone, Debug)]
pub struct Response {
    pub real: Vec<f64>,
    pub imaginary: Vec<f64>,
}

#[derive(Clone, Copy, Debug, Default)]
struct Complex {
    re: f64,
    im: f64,
}

impl Complex {
    fn magnitude(self) -> f64 {
        crate::math::hypot(self.re, self.im)
    }

    fn checked(self) -> Result<Self, LinearError> {
        if self.re.is_finite() && self.im.is_finite() {
            Ok(self)
        } else {
            Err(LinearError::NumericalBreakdown)
        }
    }

    fn subtract_product(&mut self, a: Self, b: Self) {
        self.re -= a.re * b.re - a.im * b.im;
        self.im -= a.re * b.im + a.im * b.re;
    }

    fn divide(self, divisor: Self) -> Result<Self, LinearError> {
        // Scale first to keep the squared norm in [1, 2].
        let scale = divisor.re.abs().max(divisor.im.abs());
        let (a, b) = (divisor.re / scale, divisor.im / scale);
        let norm = a * a + b * b;
        let (x, y) = (self.re / scale, self.im / scale);
        Self {
            re: (x * a + y * b) / norm,
            im: (y * a - x * b) / norm,
        }
        .checked()
    }
}

/// Solve `[K − ω² M + i ω (alpha M + beta K)] x = load` at a nonnegative
/// frequency in Hz. The real load multiplies cos(ω t). Matrices must be
/// symmetric and row-major with up to 256 degrees of freedom. M must be
/// positive definite. A singular dynamic stiffness, including undamped
/// resonance, returns [LinearError::NumericalBreakdown].
pub fn solve(
    k: &[f64],
    m: &[f64],
    load: &[f64],
    frequency: f64,
    alpha: f64,
    beta: f64,
) -> Result<Response, LinearError> {
    let n = validate(k)?;
    if m.len() != k.len()
        || load.len() != n
        || !load.iter().all(|x| x.is_finite())
        || ![frequency, alpha, beta]
            .into_iter()
            .all(|x| x.is_finite() && x >= 0.)
    {
        return Err(LinearError::InvalidInput);
    }
    Cholesky::new(m)?;
    let omega = TAU * frequency;
    let omega_sq = omega * omega;
    let width = n + 1;
    let mut system = Vec::with_capacity(n * width);
    for ((kr, mr), &force) in k.chunks_exact(n).zip(m.chunks_exact(n)).zip(load) {
        let start = system.len();
        let mut scale = 0_f64;
        for (&stiffness, &mass) in kr.iter().zip(mr) {
            let inertia = omega_sq * mass;
            let loss = if omega == 0. {
                0.
            } else {
                omega * (alpha * mass + beta * stiffness)
            };
            // Scale each equation using the original terms. This detects a
            // vanished diagonal at resonance even in a one-mode system.
            scale = scale
                .max(stiffness.abs())
                .max(inertia.abs())
                .max(loss.abs());
            system.push(
                Complex {
                    re: stiffness - inertia,
                    im: loss,
                }
                .checked()?,
            );
        }
        if scale == 0. {
            return Err(LinearError::NumericalBreakdown);
        }
        for a in &mut system[start..] {
            a.re /= scale;
            a.im /= scale;
        }
        system.push(
            Complex {
                re: force / scale,
                im: 0.,
            }
            .checked()?,
        );
    }

    // Partial pivoting on the row-scaled augmented matrix. Dynamic stiffness
    // can be indefinite and complex symmetric, including zero diagonal entries.
    for j in 0..n {
        let mut pivot = j;
        let mut largest = 0.;
        for i in j..n {
            let size = system[i * width + j].magnitude();
            if size > largest {
                largest = size;
                pivot = i;
            }
        }
        if largest <= f64::EPSILON * n as f64 || !largest.is_finite() {
            return Err(LinearError::NumericalBreakdown);
        }
        if pivot != j {
            for col in j..width {
                system.swap(j * width + col, pivot * width + col);
            }
        }
        let (head, tail) = system.split_at_mut((j + 1) * width);
        let row = &head[j * width..];
        for other in tail.chunks_exact_mut(width) {
            let factor = other[j].divide(row[j])?;
            for col in j + 1..width {
                other[col].subtract_product(factor, row[col]);
            }
        }
    }
    let mut x = vec![Complex::default(); n];
    for i in (0..n).rev() {
        let row = &system[i * width..(i + 1) * width];
        let mut rhs = row[n];
        for j in i + 1..n {
            rhs.subtract_product(row[j], x[j]);
        }
        x[i] = rhs.divide(row[i])?;
    }
    let (real, imaginary) = x.into_iter().map(|v| (v.re, v.im)).unzip();
    Ok(Response { real, imaginary })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn zero_frequency_is_static_equilibrium() {
        let response = solve(
            &[4., -2., -2., 2.],
            &[2., 0., 0., 1.],
            &[0., 4.],
            0.,
            3.,
            2.,
        )
        .unwrap();
        assert_eq!(response.real, [2., 4.]);
        assert_eq!(response.imaginary, [0., 0.]);
    }

    #[test]
    fn damped_resonance_lags_by_a_quarter_period() {
        // ω=2, K=8, M=2 and C=0.5 M + 0.25 K=3.
        let response = solve(&[8.], &[2.], &[12.], 2. / TAU, 0.5, 0.25).unwrap();
        assert!(response.real[0].abs() < 1e-12);
        assert!((response.imaginary[0] + 2.).abs() < 1e-12);
        assert_eq!(
            solve(&[8.], &[2.], &[12.], 2. / TAU, 0., 0.).unwrap_err(),
            LinearError::NumericalBreakdown
        );
    }

    #[test]
    fn zero_diagonal_requires_pivoting() {
        // At ω=1 the leading diagonal is zero but the matrix is nonsingular.
        let response = solve(
            &[1., -1., -1., 3.],
            &[1., 0., 0., 1.],
            &[2., 1.],
            1. / TAU,
            0.,
            0.,
        )
        .unwrap();
        assert_eq!(response.real, [-5., -2.]);
        assert_eq!(response.imaginary, [0., 0.]);
    }

    #[test]
    fn coupled_complex_solution_satisfies_both_equations_at_extreme_scales() {
        for scale in [1e-180, 1., 1e180] {
            let k = [5., -1., -1., 3.].map(|x| x * scale);
            let m = [2., 0.5, 0.5, 1.].map(|x| x * scale);
            let load = [scale, -3. * scale];
            let response = solve(&k, &m, &load, 2. / TAU, 0.25, 0.125).unwrap();
            for i in 0..2 {
                let mut re = 0.;
                let mut im = 0.;
                for j in 0..2 {
                    let a = k[i * 2 + j] - 4. * m[i * 2 + j];
                    let b = 0.5 * m[i * 2 + j] + 0.25 * k[i * 2 + j];
                    re += a * response.real[j] - b * response.imaginary[j];
                    im += b * response.real[j] + a * response.imaginary[j];
                }
                assert!(((re - load[i]) / scale).abs() < 1e-12);
                assert!((im / scale).abs() < 1e-12);
            }
        }
    }

    #[test]
    fn rejects_invalid_matrices_frequency_damping_and_load() {
        assert!(solve(&[1.], &[0.], &[1.], 1., 0., 0.).is_err());
        assert!(solve(&[1.], &[1.], &[], 0., 0., 0.).is_err());
        assert!(solve(&[1.], &[1.], &[f64::NAN], 0., 0., 0.).is_err());
        assert!(solve(&[1.], &[1.], &[1.], -1., 0., 0.).is_err());
        assert!(solve(&[1.], &[1.], &[1.], 1., 0., -1.).is_err());
        assert!(solve(&[1., 0., 1., 1.], &[1., 0., 0., 1.], &[1., 1.], 0., 0., 0.).is_err());
    }
}
