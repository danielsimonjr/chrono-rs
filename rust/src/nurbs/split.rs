//! Rational subdivision by repeated knot insertion.
use super::{Basis, Nurbs, Vec3};

// de Boor interpolation in homogeneous coordinates. Keep Euclidean points
// and scale weights before blending to avoid ever forming a large w * xyz.
#[derive(Clone, Copy)]
pub(super) struct Control {
    pub(super) point: Vec3,
    pub(super) weight: f64,
}

impl Control {
    pub(super) fn blend(self, other: Self, lo: f64, u: f64, hi: f64) -> Option<Self> {
        let width = hi - lo;
        let scale = self.weight.max(other.weight);
        let left = (self.weight / scale) * ((hi - u) / width);
        let right = (other.weight / scale) * ((u - lo) / width);
        if !(left > 0. && right > 0.) {
            return None;
        }
        let sum = left + right;
        // Start at the nearer control to retain the smaller contribution.
        let (a, b, t) = if right < left {
            (self.point, other.point, right / sum)
        } else {
            (other.point, self.point, left / sum)
        };
        let delta = b - a;
        let point = if delta.is_finite() {
            a + delta * t
        } else {
            a * (1. - t) + b * t
        };
        let weight = if self.weight == other.weight {
            scale
        } else {
            scale * sum.min(1.)
        };
        (point.is_finite() && weight > 0.).then_some(Self { point, weight })
    }
}

impl Nurbs {
    /// Knot vector, degree and original knot interval of this curve.
    pub fn basis(&self) -> &Basis {
        &self.basis
    }
    /// Euclidean control points in knot order.
    pub fn points(&self) -> &[Vec3] {
        &self.points
    }
    /// Positive control weights without global rescaling.
    pub fn weights(&self) -> &[f64] {
        &self.weights
    }

    /// Split at a normalized parameter strictly inside `(0,1)`.
    /// Both curves accept normalized t but retain their knot coordinates
    /// and thus dP/du. At a repeated knot the first curve ends on the left
    /// limit and the second starts on the right, even across a jump.
    pub fn split(&self, t: f64) -> Option<(Self, Self)> {
        self.split_at_knot(self.knot(t)?)
    }

    /// Restrict to an increasing normalized interval in `[0,1]`.
    /// Both bounds are mapped once through the original knot domain.
    /// Return None if distinct bounds would round to the same knot or
    /// a requested interior cut would round to an endpoint.
    pub fn trim(&self, start: f64, end: f64) -> Option<Self> {
        let a = self.knot(start)?;
        let b = self.knot(end)?;
        if a >= b {
            return None;
        }
        if start == 0. {
            return if end == 1. {
                Some(self.clone())
            } else {
                Some(self.split_at_knot(b)?.0)
            };
        }
        let right = self.split_at_knot(a)?.1;
        if end == 1. {
            Some(right)
        } else {
            Some(right.split_at_knot(b)?.0)
        }
    }

    pub(super) fn split_at_knot(&self, u: f64) -> Option<(Self, Self)> {
        let [start, end] = self.basis.domain();
        if !(start < u && u < end) {
            return None;
        }
        let p = self.basis.degree();
        let knots = self.basis.knots();
        let hi = knots.partition_point(|&k| k <= u);
        let lo = knots.partition_point(|&k| k < u);
        let multiplicity = hi - lo;
        let mut left_knots = knots[..lo].to_vec();
        left_knots.resize(lo + p + 1, u);
        let mut right_knots = vec![u; p + 1];
        right_knots.extend_from_slice(&knots[hi..]);

        // Only p+1-s points participate in the de Boor triangle. Its
        // outside edges give the new controls. With s=p+1 the two polygons
        // are already independent and no interpolation is needed.
        let first = hi - p - 1;
        let mut lp = self.points[..lo].to_vec();
        let mut lw = self.weights[..lo].to_vec();
        let mut rp = self.points[first..].to_vec();
        let mut rw = self.weights[first..].to_vec();
        if multiplicity < p {
            let levels = p - multiplicity;
            let mut work: Vec<_> = (first..lo)
                .map(|i| Control {
                    point: self.points[i],
                    weight: self.weights[i],
                })
                .collect();
            for r in 1..=levels {
                for j in (r..=levels).rev() {
                    let i = first + j;
                    work[j] = work[j - 1].blend(work[j], knots[i], u, knots[i + p + 1 - r])?;
                }
                lp[first + r] = work[r].point;
                lw[first + r] = work[r].weight;
                rp[levels - r] = work[levels].point;
                rw[levels - r] = work[levels].weight;
            }
        }
        Some((
            Self::new(p, lp, Some(left_knots), Some(lw))?,
            Self::new(p, rp, Some(right_knots), Some(rw))?,
        ))
    }
}
