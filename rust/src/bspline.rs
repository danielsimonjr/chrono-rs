//! Local B-spline basis functions shared by scalar functions and geometry.
//! See Chrono's `ChBasisToolsBSpline` in `chrono/geometry/ChBasisToolsBSpline.h`.

/// Nondecreasing finite knots and the polynomial degree of a B-spline.
#[derive(Clone, Debug, PartialEq)]
pub struct Basis {
    degree: usize,
    knots: Vec<f64>,
}

impl Basis {
    /// Construct a basis for `count` control points. Without custom knots,
    /// use open uniform knots with both endpoints repeated degree + 1 times.
    /// Limits of 128 for the degree and one million controls bound workspace.
    pub fn new(degree: usize, count: usize, knots: Option<Vec<f64>>) -> Option<Self> {
        if degree > 128 || count <= degree || count > 1_000_000 {
            return None;
        }
        let len = count + degree + 1;
        let knots = match knots {
            Some(knots) => {
                if knots.len() != len
                    || !knots.iter().all(|k| k.is_finite())
                    || knots.windows(2).any(|w| w[0] > w[1])
                    || knots[degree] >= knots[count]
                    || (0..count).any(|i| knots[i] == knots[i + degree + 1])
                {
                    return None;
                }
                knots
            }
            None => uniform_knots(count, degree, true, [0., 1.])?,
        };
        Some(Self { degree, knots })
    }

    pub fn degree(&self) -> usize {
        self.degree
    }

    pub fn knots(&self) -> &[f64] {
        &self.knots
    }

    /// Natural parameter range, including the right endpoint.
    pub fn domain(&self) -> [f64; 2] {
        [
            self.knots[self.degree],
            self.knots[self.knots.len() - self.degree - 1],
        ]
    }

    /// Return the first control index and rows of local weights for derivative
    /// orders 0 through `derivatives` with respect to the knot parameter.
    /// At repeated interior knots use the right-hand span. Outside the domain
    /// extend the nearest polynomial, as Chrono's FindSpan does. Derivatives
    /// above the degree vanish. Requests above order 1024 are rejected.
    pub fn evaluate(&self, u: f64, derivatives: usize) -> Option<(usize, Vec<Vec<f64>>)> {
        if !u.is_finite() || derivatives > 1024 {
            return None;
        }
        let p = self.degree;
        let [start, end] = self.domain();
        let knots = &self.knots;
        let span = if u >= end {
            knots.partition_point(|&k| k < end) - 1
        } else {
            knots.partition_point(|&k| k <= u.max(start)) - 1
        };

        // The upper triangle holds basis values by degree. The lower triangle
        // stores knot differences reused in the derivative recurrence.
        let mut table = vec![vec![0.; p + 1]; p + 1];
        table[0][0] = 1.;
        for j in 1..=p {
            let mut saved = 0.;
            for r in 0..j {
                let left = u - knots[span + 1 + r - j];
                let right = knots[span + 1 + r] - u;
                let mut width = right + left;
                // Far outside the domain cancellation can erase the span.
                if width <= 0. {
                    width = knots[span + 1 + r] - knots[span + 1 + r - j];
                }
                if !width.is_finite() {
                    return None;
                }
                table[j][r] = width;
                let temp = table[r][j - 1] / width;
                table[r][j] = saved + right * temp;
                saved = left * temp;
            }
            table[j][j] = saved;
        }

        let mut rows = vec![vec![0.; p + 1]; derivatives + 1];
        let mut prev = vec![0.; p + 1];
        let mut next = vec![0.; p + 1];
        for r in 0..=p {
            rows[0][r] = table[r][p];
            prev[0] = 1.;
            let mut factor = 1.;
            for (k, row) in rows.iter_mut().enumerate().take(p + 1).skip(1) {
                // Only the entries whose lower-degree basis is active
                // contribute. This also avoids division by zero at knots.
                let mut value = 0.;
                for j in k.saturating_sub(r)..=k.min(p - r) {
                    let index = r + j - k;
                    let difference = if j == 0 {
                        prev[0]
                    } else if j == k {
                        -prev[j - 1]
                    } else {
                        prev[j] - prev[j - 1]
                    };
                    next[j] = difference / table[p - k + 1][index];
                    value += next[j] * table[index][p - k];
                }
                factor *= (p + 1 - k) as f64;
                row[r] = value * factor;
                std::mem::swap(&mut prev, &mut next);
            }
        }
        rows.iter()
            .flatten()
            .all(|v| v.is_finite())
            .then_some((span - p, rows))
    }
}

/// Knot vector for `count` controls of a degree `degree` B-spline over
/// `[start, end]`, as ChBasisToolsBSpline::ComputeKnotUniformMultipleEnds
/// (`clamped`) or ComputeKnotUniform. Clamped knots repeat each end degree + 1
/// times with uniform interior knots; unclamped knots are all uniform. The
/// count must exceed the degree, and the range must be finite and ordered.
pub fn uniform_knots(
    count: usize,
    degree: usize,
    clamped: bool,
    range: [f64; 2],
) -> Option<Vec<f64>> {
    let [start, end] = range;
    if count <= degree
        || count > 1_000_000
        || degree > 128
        || !start.is_finite()
        || !(end - start).is_finite()
        || start > end
    {
        return None;
    }
    let len = count + degree + 1;
    // C++ evaluates start + (i / last) * (end - start) for each uniform knot.
    let uniform = |i: usize, last: usize| start + (i as f64 / last as f64) * (end - start);
    Some(if clamped {
        let spans = count - degree;
        (0..len)
            .map(|i| match i {
                i if i < degree => start,
                i if i >= len - degree => end,
                i => uniform(i - degree, spans),
            })
            .collect()
    } else {
        (0..len).map(|i| uniform(i, len - 1)).collect()
    })
}

impl Basis {
    /// ChBasisToolsNurbs::BasisEvaluate and BasisEvaluateDeriv: rational basis
    /// functions `R_i = N_i w_i / W` and their first and second derivatives in
    /// the knot coordinate, for `derivatives` up to 2. `weights` holds one
    /// positive weight per control. Returns the first active control and one
    /// row per derivative order, with the C++ arithmetic.
    pub fn rational(
        &self,
        u: f64,
        weights: &[f64],
        derivatives: usize,
    ) -> Option<(usize, Vec<Vec<f64>>)> {
        let count = self.knots.len() - self.degree - 1;
        if derivatives > 2
            || weights.len() != count
            || !weights.iter().all(|&w| w.is_finite() && w > 0.)
        {
            return None;
        }
        let (first, n) = self.evaluate(u, derivatives)?;
        let w = &weights[first..first + self.degree + 1];
        let mut sums = [0.; 3];
        for (row, sum) in n.iter().zip(&mut sums) {
            *sum = row.iter().zip(w).map(|(n, w)| n * w).fold(0., |a, b| a + b);
        }
        let [big_w, dw, ddw] = sums;
        let mut rows = vec![vec![0.; w.len()]; derivatives + 1];
        for (i, &wi) in w.iter().enumerate() {
            rows[0][i] = n[0][i] * wi / big_w;
            if derivatives > 0 {
                let fac = wi / (big_w * big_w);
                rows[1][i] = (n[1][i] * big_w - n[0][i] * dw) * fac;
            }
            if derivatives > 1 {
                rows[2][i] = wi
                    * (n[2][i] / big_w
                        - 2. * n[1][i] * dw / big_w / big_w
                        - n[0][i] * ddw / big_w / big_w
                        + 2. * n[0][i] * dw * dw / big_w / big_w / big_w);
            }
        }
        rows.iter()
            .flatten()
            .all(|v| v.is_finite())
            .then_some((first, rows))
    }
}

/// Tensor-product basis functions of a surface at one point.
#[derive(Clone, Debug, PartialEq)]
pub struct SurfaceBasis {
    /// First active control along U and along V.
    pub first: [usize; 2],
    /// Active controls along U and along V, each degree plus one.
    pub size: [usize; 2],
    /// `R`, then `dR/du`, `dR/dv` for one derivative and `d2R/du2`,
    /// `d2R/dv2`, `d2R/dudv` for two, in knot coordinates. Each row runs over
    /// the U controls, with the V controls varying fastest.
    pub rows: Vec<Vec<f64>>,
}

/// `BasisEvaluate` and both `BasisEvaluateDeriv` overloads of
/// ChBasisToolsBSplineSurfaces (`weights` None) and ChBasisToolsNurbsSurfaces,
/// for `derivatives` up to 2. `weights` holds one positive weight per control
/// of the whole grid, with V varying fastest.
///
/// The compiled derivative overloads fill one-row vectors and read rows 1 and
/// 2 of them (ChBasisToolsBSpline.h:273 and :310, ChBasisToolsNurbs.h:215 and
/// :270), so there is no compiled result to match: these are the exact
/// derivatives of `R`. They follow the C++ formulas except the mixed NURBS
/// term, where ChBasisToolsNurbs.h:310-313 multiplies `N_u' N_v` by `dW/du`
/// and `N_u N_v'` by `dW/dv`; the derivative of the quotient pairs each with
/// the other weight derivative, as here.
pub fn surface_basis(
    [bu, bv]: [&Basis; 2],
    [u, v]: [f64; 2],
    weights: Option<&[f64]>,
    derivatives: usize,
) -> Option<SurfaceBasis> {
    let count = |b: &Basis| b.knots.len() - b.degree - 1;
    let columns = count(bv);
    if derivatives > 2
        || weights.is_some_and(|w| {
            Some(w.len()) != count(bu).checked_mul(columns)
                || !w.iter().all(|&w| w.is_finite() && w > 0.)
        })
    {
        return None;
    }
    let (first_u, nu) = bu.evaluate(u, derivatives)?;
    let (first_v, nv) = bv.evaluate(v, derivatives)?;
    let weight =
        |i: usize, j: usize| weights.map_or(1., |w| w[(first_u + i) * columns + first_v + j]);
    Some(SurfaceBasis {
        first: [first_u, first_v],
        size: [bu.degree + 1, bv.degree + 1],
        rows: tensor_rows(&nu, &nv, weight)?,
    })
}

/// The rows of [SurfaceBasis] from the curve basis tables along U and V, for
/// as many derivatives as they hold, and the positive weight of each active
/// control. Dividing the weights by their largest active value keeps extreme
/// weights in range and does not change the quotients.
pub(crate) fn tensor_rows(
    nu: &[Vec<f64>],
    nv: &[Vec<f64>],
    weight: impl Fn(usize, usize) -> f64,
) -> Option<Vec<Vec<f64>>> {
    // Derivative orders along U and V of each output row.
    const ORDERS: [[usize; 2]; 6] = [[0, 0], [1, 0], [0, 1], [2, 0], [0, 2], [1, 1]];
    let orders = &ORDERS[..[1, 3, 6][nu.len() - 1]];
    let (rows_u, columns) = (nu[0].len(), nv[0].len());
    let count = rows_u * columns;
    let active: Vec<f64> = (0..count)
        .map(|k| weight(k / columns, k % columns))
        .collect();
    let scale = (0..count)
        .filter(|k| nu[0][k / columns] != 0. && nv[0][k % columns] != 0.)
        .fold(0_f64, |scale, k| scale.max(active[k]));
    let mut rows = vec![Vec::with_capacity(count); orders.len()];
    let mut sums = [0.; 6];
    for (k, w) in active.into_iter().enumerate() {
        for (slot, &[a, b]) in orders.iter().enumerate() {
            let basis = nu[a][k / columns] * nv[b][k % columns];
            // A zero basis value drops a weight that overflows the scale.
            let value = if basis == 0. { 0. } else { basis * (w / scale) };
            sums[slot] += value;
            rows[slot].push(value);
        }
    }
    // Quotient rule on the weighted products A = N w: R = A / W.
    let [w, wu, wv, wuu, wvv, wuv] = sums;
    for i in 0..count {
        let a: [f64; 6] = std::array::from_fn(|slot| rows.get(slot).map_or(0., |row| row[i]));
        let r = a[0] / w;
        rows[0][i] = r;
        if orders.len() > 1 {
            let (ru, rv) = ((a[1] - r * wu) / w, (a[2] - r * wv) / w);
            (rows[1][i], rows[2][i]) = (ru, rv);
            if orders.len() > 3 {
                rows[3][i] = (a[3] - 2. * ru * wu - r * wuu) / w;
                rows[4][i] = (a[4] - 2. * rv * wv - r * wvv) / w;
                rows[5][i] = (a[5] - ru * wv - rv * wu - r * wuv) / w;
            }
        }
    }
    rows.iter().flatten().all(|x| x.is_finite()).then_some(rows)
}

impl Basis {
    /// Construct the common control layout of ChLineBSpline and
    /// ChFunctionRotationBSpline. Closing replaces any original knot spacing
    /// and repeats the first p controls at the end.
    pub(crate) fn for_curve<T: Copy>(
        degree: usize,
        controls: &mut Vec<T>,
        knots: Option<Vec<f64>>,
        closed: bool,
    ) -> Option<Self> {
        if degree == 0 {
            return None;
        }
        let n = controls.len();
        let open = Self::new(degree, n, knots)?;
        if !closed {
            let [a, b] = open.domain();
            return (b - a).is_finite().then_some(open);
        }
        if n + degree > 1_000_000 {
            return None;
        }
        let uniform = uniform_knots(n + degree, degree, false, [0., 1.])?;
        let basis = Self::new(degree, n + degree, Some(uniform))?;
        controls.extend_from_within(..degree);
        Some(basis)
    }

    /// ComputeKnotUfromU of ChLineBSpline and ChLineNurbs: map a normalized
    /// parameter to the knot coordinate, `t (b - a) + a` over the domain
    /// `[a, b]`, without clamping.
    pub fn knot_from_u(&self, t: f64) -> Option<f64> {
        let [a, b] = self.domain();
        let u = t * (b - a) + a;
        u.is_finite().then_some(u)
    }

    /// ComputeUfromKnotU: the inverse map `(u - a) / (b - a)`, without clamping.
    pub fn u_from_knot(&self, u: f64) -> Option<f64> {
        let [a, b] = self.domain();
        let t = (u - a) / (b - a);
        t.is_finite().then_some(t)
    }

    /// Preserve the signed remainder of C++ fmod for parameters before zero.
    pub(crate) fn curve_parameter(&self, t: f64, closed: bool) -> Option<f64> {
        self.knot_from_u(if closed { t % 1. } else { t })
    }
}

#[cfg(test)]
mod tests {
    use super::{surface_basis, Basis};

    /// The first and second derivatives of a rational surface basis against
    /// central differences of `R` and of the first derivatives. This checks
    /// the mixed term, where the C++ text pairs the weight derivatives the
    /// other way (ChBasisToolsNurbs.h:310-313).
    #[test]
    fn surface_derivatives_match_finite_differences() {
        let b = Basis::new(2, 4, None).unwrap();
        let weights: Vec<f64> = (0..16).map(|k| 0.5 + f64::from(k * 7 % 5) * 0.4).collect();
        let at = |u: f64, v: f64, d| surface_basis([&b, &b], [u, v], Some(&weights), d).unwrap();
        let (u, v, h) = (0.3, 0.7, 1e-5);
        let exact = at(u, v, 2);
        let central = |row: usize, du: f64, dv: f64| -> Vec<f64> {
            let (p, m) = (at(u + du, v + dv, 1), at(u - du, v - dv, 1));
            p.rows[row]
                .iter()
                .zip(&m.rows[row])
                .map(|(a, b)| (a - b) / (2. * h))
                .collect()
        };
        let cases = [
            (1, central(0, h, 0.)),
            (2, central(0, 0., h)),
            (3, central(1, h, 0.)),
            (4, central(2, 0., h)),
            (5, central(1, 0., h)),
            (5, central(2, h, 0.)),
        ];
        let mut worst = 0_f64;
        for (row, want) in cases {
            for (a, b) in exact.rows[row].iter().zip(&want) {
                worst = worst.max((a - b).abs());
            }
        }
        assert!(worst < 1e-6, "{worst:e}");
    }

    #[test]
    fn cubic_bernstein_and_higher_derivatives() {
        let basis = Basis::new(3, 4, None).unwrap();
        assert_eq!(basis.domain(), [0., 1.]);
        let (first, rows) = basis.evaluate(0.5, 4).unwrap();
        assert_eq!(first, 0);
        assert_eq!(rows[0], [0.125, 0.375, 0.375, 0.125]);
        assert_eq!(rows[1], [-0.75, -0.75, 0.75, 0.75]);
        assert_eq!(rows[2], [3., -3., -3., 3.]);
        assert_eq!(rows[3], [-6., 18., -18., 6.]);
        assert_eq!(rows[4], [0.; 4]);
    }

    #[test]
    fn spans_at_repeated_knots_and_endpoints() {
        let basis = Basis::new(2, 5, Some(vec![1., 1., 1., 3., 3., 4., 4., 4.])).unwrap();
        assert_eq!(basis.evaluate(1., 1).unwrap().1[1], [-1., 1., 0.]);
        let (first, rows) = basis.evaluate(3., 2).unwrap();
        assert_eq!(first, 2);
        assert_eq!(rows[0], [1., 0., 0.]);
        assert_eq!(rows[1], [-2., 2., 0.]);
        assert_eq!(basis.evaluate(4., 1).unwrap().1[1], [0., -2., 2.]);
        assert_eq!(basis.evaluate(5., 0).unwrap().1[0], [1., -4., 4.]);
        let constant = Basis::new(0, 2, None).unwrap();
        assert_eq!(
            constant.evaluate(0.5, 1),
            Some((1, vec![vec![1.], vec![0.]]))
        );
    }

    #[test]
    fn unclamped_knots_partition_unity() {
        let basis = Basis::new(3, 5, Some(vec![0., 1., 2., 4., 5., 8., 9., 10., 11.])).unwrap();
        assert_eq!(basis.domain(), [4., 8.]);
        for u in [3., 4., 4.5, 5., 7., 8., 9.] {
            let (first, rows) = basis.evaluate(u, 3).unwrap();
            assert_eq!(first, usize::from(u >= 5.));
            for (k, row) in rows.iter().enumerate() {
                let expected = if k == 0 { 1. } else { 0. };
                assert!((row.iter().sum::<f64>() - expected).abs() < 1e-14);
            }
        }
    }

    #[test]
    fn invalid_inputs_and_workspace_limits() {
        for knots in [
            vec![0., 1.],
            vec![0., 2., 1., 3.],
            vec![0., 0., 0., 1.],
            vec![0., 0., 1., f64::NAN],
        ] {
            assert!(Basis::new(1, 2, Some(knots)).is_none());
        }
        assert!(Basis::new(3, 3, None).is_none());
        assert!(Basis::new(usize::MAX, 1, None).is_none());
        assert!(Basis::new(1, usize::MAX, None).is_none());
        let basis = Basis::new(1, 3, None).unwrap();
        assert_eq!(basis.knots(), &[0., 0., 0.5, 1., 1.]);
        assert!(basis.evaluate(f64::NAN, 0).is_none());
        assert!(basis.evaluate(0., usize::MAX).is_none());
    }
}
