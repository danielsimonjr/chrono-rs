//! Minimize the support gap of a convex planar patch against a cylinder.
//! The extremum touches a face, a vertex, or an edge. A circular rim
//! touching a sloped edge needs a scalar solve, not a polygonal cap.
use super::{edges, xy, Axis, Solid, Vec3, EPS};

impl Solid {
    pub(super) fn axis(&self, hull: &[Vec3], plane: Vec3) -> Option<Axis> {
        let mut best = Axis {
            normal: plane,
            distance: f64::INFINITY,
            rim: None,
        };
        let mut consider = |n: Vec3, projection: f64, rim: Option<Vec3>| {
            let d = projection + self.r * xy(n).norm() + self.h * n.z.abs();
            if d + self.tol < best.distance {
                best = Axis {
                    normal: n,
                    distance: d,
                    rim,
                };
            }
        };
        // Triangle and cap normals. Prefer the sheet for exact ties.
        let d = plane.dot(hull[0]);
        consider(if d > 0. { -plane } else { plane }, -d.abs(), None);
        for n in [Vec3::Z, -Vec3::Z] {
            consider(
                n,
                hull.iter()
                    .map(|p| p.dot(n))
                    .fold(f64::NEG_INFINITY, f64::max),
                None,
            );
        }

        // Numerically collinear vertical edges can leave an extra vertex
        // whose two neighbors project to the same XY point. A supporting
        // vertex must also be extremal relative to an interior point.
        let center = hull.iter().fold(Vec3::ZERO, |s, &p| s + p) / (hull.len() as f64);
        for (i, (a, b)) in edges(hull).enumerate() {
            let prev = hull[(i + hull.len() - 1) % hull.len()];
            // For vertex contact with the curved side the escape direction
            // points toward the axis. Test both neighbors for support.
            let radial = xy(a);
            if radial.norm() > self.tol {
                let n = -radial.normalized();
                if (center - a).dot(n) <= self.tol
                    && (prev - a).dot(n) <= self.tol
                    && (b - a).dot(n) <= self.tol
                {
                    consider(n, a.dot(n), None);
                }
            }
            let edge = (b - a).normalized();
            let inward = plane.cross(edge);
            let cross = edge.cross(Vec3::Z);
            if cross.norm() <= EPS {
                continue;
            }
            let mut side = cross.normalized();
            if side.dot(inward) > 0. {
                side = -side;
            }
            consider(side, a.dot(side), None);

            // With the support edge fixed, any oblique rim witness has
            // p-q perpendicular to the edge and pointing into the cylinder.
            if edge.z.abs() > EPS {
                self.rim_axes(a, b, |n, p| {
                    if n.dot(inward) <= EPS {
                        consider(n, p.dot(n), Some(p));
                    }
                });
            }
        }
        (best.distance.is_finite() && best.normal.is_finite()).then_some(best)
    }

    fn rim_axes(&self, a: Vec3, b: Vec3, mut visit: impl FnMut(Vec3, Vec3)) {
        let length = (b - a).norm();
        let edge = (b - a) / length;
        let speed = xy(edge).norm();
        let dir = xy(edge) / speed;
        let axis_t = -a.dot(dir) / speed;
        let offset = a.cross(dir).z.abs();
        // For p=a+t*edge and rim q=sign*r*unit(p.xy)+z*Z, solve
        // F=(p-q).edge=0. Its derivative is
        // 1-sign*r*speed²*offset² / |p.xy|³. Split at extrema and the
        // closest approach to the axis; each interval is monotone.
        let rho = (self.r * speed * speed * offset * offset).cbrt();
        let span = ((rho - offset).max(0.) * (rho + offset)).sqrt() / speed;
        let cuts = [
            0.,
            (axis_t - span).clamp(0., length),
            axis_t.clamp(0., length),
            (axis_t + span).clamp(0., length),
            length,
        ];
        for z in [-self.h, self.h] {
            for sign in [-1., 1.] {
                let separation = |t: f64| {
                    let p = a + edge * t;
                    p - xy(p).normalized() * (sign * self.r) - Vec3::Z * z
                };
                for interval in cuts.windows(2) {
                    let (mut lo, mut hi) = (interval[0], interval[1]);
                    if hi <= lo {
                        continue;
                    }
                    let left = separation(lo).dot(edge);
                    let right = separation(hi).dot(edge);
                    if left * right > 0. {
                        continue;
                    }
                    for _ in 0..56 {
                        let t = lo + 0.5 * (hi - lo);
                        let value = separation(t).dot(edge);
                        if value * left > 0. {
                            lo = t;
                        } else {
                            hi = t;
                        }
                    }
                    let t = lo + 0.5 * (hi - lo);
                    let delta = separation(t);
                    let p = a + edge * t;
                    if sign * xy(p).norm() >= self.r
                        || delta.z * z >= 0.
                        || delta.norm() <= self.tol
                    {
                        continue;
                    }
                    // Projection removes residual roundoff in the solve.
                    if delta.dot(edge).abs() <= EPS * length.max(delta.norm()) {
                        visit((delta - edge * delta.dot(edge)).normalized(), p);
                    }
                }
            }
        }
    }
}
