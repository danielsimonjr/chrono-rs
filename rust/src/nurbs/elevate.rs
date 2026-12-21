//! Degree elevation and inverse knot insertion in homogeneous coordinates.
use super::{split::Control, Nurbs};

impl Control {
    // Solve q = (known_fraction * known + unknown_fraction * unknown)
    // for unknown, without forming w * xyz. Use the larger unknown
    // coefficient first to reduce roundoff near a highly uneven join.
    fn solve(self, known: Self, known_fraction: f64, unknown_fraction: f64) -> Option<Self> {
        let scaled = known.weight * known_fraction;
        let rest = self.weight - scaled;
        let weight = rest / unknown_fraction;
        let point = self.point + (self.point - known.point) * (scaled / rest);
        (point.is_finite() && weight.is_finite() && weight > 0.).then_some(Self { point, weight })
    }

    // Compare coordinates separately: a large X origin should not hide a
    // small but genuine Y discontinuity. Use the local polygon's scale.
    fn agrees(self, original: Self, left: Self, right: Self) -> bool {
        let close = |a: f64, b: f64, l: f64, r: f64| {
            let scale = a.abs().max(b.abs()).max(l.abs()).max(r.abs());
            (a - b).abs() <= 128. * f64::EPSILON * scale
        };
        close(self.weight, original.weight, 0., 0.)
            && close(self.point.x, original.point.x, left.point.x, right.point.x)
            && close(self.point.y, original.point.y, left.point.y, right.point.y)
            && close(self.point.z, original.point.z, left.point.z, right.point.z)
    }
}

impl Nurbs {
    fn control(&self, index: usize) -> Control {
        Control {
            point: self.points[index],
            weight: self.weights[index],
        }
    }

    /// Remove one occurrence of an exact interior knot **in knot coordinates**.
    /// Accept only if reinsertion recovers the local homogeneous polygon up
    /// to roundoff. This can reject ill-conditioned or merely geometrically
    /// equivalent curves, e.g. a jump in weights alone.
    pub fn remove_knot(&self, u: f64) -> Option<Self> {
        let [start, end] = self.basis.domain();
        if !(start < u && u < end) {
            return None;
        }
        let p = self.basis.degree();
        let old = self.basis.knots();
        let lo = old.partition_point(|&k| k < u);
        let hi = old.partition_point(|&k| k <= u);
        if hi == lo {
            return None;
        }
        let mut knots = old.to_vec();
        knots.remove(hi - 1);
        // Unchanged controls up to a and from b onward. The removed
        // control at a full break must coincide with its neighbor.
        let a = hi - 2 - p;
        let b = lo - 1;
        let mut points = self.points.clone();
        let mut weights = self.weights.clone();
        points.remove(b);
        weights.remove(b);
        let mut candidate = Self::new(p, points, Some(knots), Some(weights))?;
        if a == b {
            let q = self.control(a);
            return candidate.control(a).agrees(q, q, q).then_some(candidate);
        }
        let k = candidate.basis.knots();
        let fractions = |i: usize| {
            let span = k[i + p] - k[i];
            ((k[i + p] - u) / span, (u - k[i]) / span)
        };
        let mut left = a;
        let mut right = b;
        while right - left > 1 {
            let (l, r) = fractions(left + 1);
            let (ll, rr) = fractions(right);
            let (i, ctrl) = if r >= ll {
                let ctrl = self
                    .control(left + 1)
                    .solve(candidate.control(left), l, r)?;
                left += 1;
                (left, ctrl)
            } else {
                let ctrl = self
                    .control(right)
                    .solve(candidate.control(right), rr, ll)?;
                right -= 1;
                (right, ctrl)
            };
            candidate.points[i] = ctrl.point;
            candidate.weights[i] = ctrl.weight;
        }
        for i in a + 1..=b {
            let before = candidate.control(i - 1);
            let after = candidate.control(i);
            let inserted = before.blend(after, k[i], u, k[i + p])?;
            if !inserted.agrees(self.control(i), before, after) {
                return None;
            }
        }
        Some(candidate)
    }

    /// Raise a clamped curve by one degree, increasing each distinct knot's
    /// multiplicity by one. Returns None for degree 128, ill-conditioned
    /// joins or if the intermediate control/work bounds would be exceeded.
    pub fn elevate_degree(&self) -> Option<Self> {
        self.elevate_for_grid(1)
    }

    // All curves in one direction of a tensor grid share a basis. Charge
    // their aggregate work before allocating intermediate span polygons.
    pub(crate) fn elevate_for_grid(&self, lanes: usize) -> Option<Self> {
        let p = self.basis.degree();
        let [start, end] = self.basis.domain();
        let knots = self.basis.knots();
        if p >= 128 || knots[0] != start || *knots.last()? != end {
            return None;
        }
        let degree = p + 1;
        let mut spans = 1usize;
        let mut extra = 0usize;
        let interior = &knots[degree..knots.len() - degree];
        for group in interior.chunk_by(|a, b| a == b) {
            spans += 1;
            extra += p.saturating_sub(group.len());
        }
        // Repeated splits and knot removals copy whole control arrays.
        let count = self.points.len() + spans + extra;
        if count > 1_000_000 || count.checked_mul(spans + extra)?.checked_mul(lanes)? > 1 << 24 {
            return None;
        }
        let mut points = Vec::with_capacity(count);
        let mut weights = Vec::with_capacity(count);
        let mut elevated = vec![start; degree + 1];
        let mut rest = self.clone();
        let mut shared = false;
        let mut emit = |ctrl: Control| {
            points.push(ctrl.point);
            weights.push(ctrl.weight);
        };
        // Isolate Bézier spans. A full-multiplicity discontinuity retains
        // both one-sided controls, otherwise share the endpoint.
        let mut append = |piece: &Self, shared: bool| -> Option<()> {
            if !shared {
                emit(piece.control(0));
            }
            for i in 1..degree {
                emit(
                    piece
                        .control(i)
                        .blend(piece.control(i - 1), 0., i as f64, degree as f64)?,
                );
            }
            emit(piece.control(p));
            Some(())
        };
        for group in interior.chunk_by(|a, b| a == b) {
            let (piece, next) = rest.split_at_knot(group[0])?;
            append(&piece, shared)?;
            rest = next;
            shared = group.len() <= p;
            elevated.resize(elevated.len() + degree + usize::from(!shared), group[0]);
        }
        append(&rest, shared)?;
        elevated.resize(elevated.len() + degree + 1, end);
        let mut result = Self::new(degree, points, Some(elevated), Some(weights))?;
        for group in interior.chunk_by(|a, b| a == b) {
            for _ in group.len()..p {
                result = result.remove_knot(group[0])?;
            }
        }
        Some(result)
    }
}
