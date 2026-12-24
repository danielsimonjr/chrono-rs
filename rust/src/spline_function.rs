//! Scalar motion functions following Chrono's `ChFunctionBSpline`.
use crate::{bspline::Basis, linear::SparseQr};

/// A scalar B-spline with optional derivative constraints at construction.
#[derive(Clone, Debug, PartialEq)]
pub struct BSpline {
    basis: Basis,
    controls: Vec<f64>,
}

impl BSpline {
    pub fn function_type(&self) -> crate::function_law::FunctionType {
        crate::function_law::FunctionType::BSpline
    }
    /// Use degree 1–128 and at least degree + 1 finite control ordinates
    /// (up to 1,000,000).
    /// Omitting knots selects a uniform spline clamped to `[0, 1]`.
    pub fn new(degree: usize, controls: Vec<f64>, knots: Option<Vec<f64>>) -> Option<Self> {
        if degree == 0 || !controls.iter().all(|x| x.is_finite()) {
            return None;
        }
        let basis = Basis::new(degree, controls.len(), knots)?;
        Some(Self { basis, controls })
    }

    /// Interpolate `(x, derivative_order, value)` rows in any order. The
    /// number of control points equals the number of constraints. Positions
    /// use order zero. All x must lie in the knot domain.
    ///
    /// Reject rank-deficient systems and bound the sparse QR workspace to
    /// 4096 rows and 262144 stored entries including fill and rotations.
    pub fn interpolate(
        degree: usize,
        constraints: &[(f64, usize, f64)],
        knots: Option<Vec<f64>>,
    ) -> Option<Self> {
        const LIMIT: usize = 262_144;
        let n = constraints.len();
        if degree == 0 || n > 4096 {
            return None;
        }
        let basis = Basis::new(degree, n, knots)?;
        let [start, end] = basis.domain();
        let mut matrix = Vec::new();
        let mut rhs = Vec::with_capacity(n);
        for (row, &(x, order, target)) in constraints.iter().enumerate() {
            if !(start..=end).contains(&x) || order > degree || !target.is_finite() {
                return None;
            }
            // Each row starts at the actual knot span minus the degree.
            // Distinct abscissae may be in the same span or skip spans.
            let (first, rows) = basis.evaluate(x, order)?;
            let weights = &rows[order];
            // Derivatives and ordinates can have very different units.
            let scale = weights.iter().fold(0_f64, |s, w| s.max(w.abs()));
            if scale == 0. {
                return None;
            }
            for (j, &weight) in weights.iter().enumerate() {
                if weight != 0. {
                    if matrix.len() == LIMIT {
                        return None;
                    }
                    matrix.push((row, first + j, weight / scale));
                }
            }
            rhs.push(target / scale);
        }
        let qr = SparseQr::from_triplets_with_limit(n, n, matrix, LIMIT).ok()?;
        let controls = qr.solve(&rhs).ok()?.x;
        Some(Self { basis, controls })
    }

    /// GetBasisTool: the B-spline basis of the knots and degree.
    pub fn basis(&self) -> &Basis {
        &self.basis
    }

    pub fn degree(&self) -> usize {
        self.basis.degree()
    }

    pub fn domain(&self) -> [f64; 2] {
        self.basis.domain()
    }

    pub fn knots(&self) -> &[f64] {
        self.basis.knots()
    }

    pub fn control_points(&self) -> &[f64] {
        &self.controls
    }

    /// Greville abscissae, the averages of the next degree knots per control.
    pub fn abscissae(&self) -> Vec<f64> {
        let p = self.degree();
        self.knots()[1..self.knots().len() - 1]
            .windows(p)
            .map(|window| {
                let sum = window.iter().sum::<f64>();
                if sum.is_finite() {
                    return sum / p as f64;
                }
                // A finite average may have an overflowing intermediate sum.
                let scale = window.iter().fold(0_f64, |s, k| s.max(k.abs()));
                window.iter().map(|k| k / scale).sum::<f64>() / p as f64 * scale
            })
            .collect()
    }

    /// Evaluate the value (order zero) or a derivative with respect to x.
    /// Extend the endpoint polynomials outside the domain and take the
    /// right-hand polynomial at internal knots. Orders above 1024 are invalid.
    pub fn evaluate(&self, x: f64, order: usize) -> Option<f64> {
        let (first, rows) = self.basis.evaluate(x, order)?;
        let value = rows[order]
            .iter()
            .zip(&self.controls[first..])
            .map(|(w, y)| w * y)
            .sum::<f64>();
        value.is_finite().then_some(value)
    }
}
