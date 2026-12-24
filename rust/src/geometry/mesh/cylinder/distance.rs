//! Exact cylinder face and side features, with a scalar solve at the rim.
use crate::math::Vec3;

fn project(p: Vec3, r: f64, h: f64) -> Vec3 {
    let rho = crate::math::hypot(p.x, p.y);
    let scale = if rho > r { r / rho } else { 1. };
    Vec3::new(p.x * scale, p.y * scale, p.z.clamp(-h, h))
}

// The squared distance to a solid cylinder is the sum of squared distances
// to a disk in XY and an interval in Z. Minimize each separately first.
fn edge(a: Vec3, b: Vec3, r: f64, h: f64, tol: f64) -> Option<(Vec3, Vec3)> {
    let d = b - a;
    let point = |t: f64| {
        if t <= 0.5 {
            a + d * t
        } else {
            b - d * (1. - t)
        }
    };
    let xy = d.x * d.x + d.y * d.y;
    let tz = if d.z == 0. {
        0.5
    } else {
        (-a.z / d.z).clamp(0., 1.)
    };
    let tr = if xy == 0. {
        tz
    } else {
        (-(a.x * d.x + a.y * d.y) / xy).clamp(0., 1.)
    };
    let radial = point(tr);
    let axial = point(tz);
    let p = if radial.z.abs() <= h {
        radial
    } else if crate::math::hypot(axial.x, axial.y) <= r {
        axial
    } else {
        // Both features active. The derivative is monotone, with a
        // minimum bracketed by the two individual minimizers.
        let mut lo = tz.min(tr);
        let mut hi = tz.max(tr);
        for _ in 0..55 {
            let mid = 0.5 * (lo + hi);
            if mid == lo || mid == hi {
                break;
            }
            let p = point(mid);
            let rho = crate::math::hypot(p.x, p.y);
            let dr = if rho > r {
                (rho - r) * ((p.x * d.x + p.y * d.y) / rho)
            } else {
                0.
            };
            let derivative = dr + d.z * (p.z - p.z.clamp(-h, h));
            if derivative == 0. {
                lo = mid;
                hi = mid;
                break;
            }
            if derivative < 0. {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        point(0.5 * (lo + hi))
    };
    let q = project(p, r, h);
    if (p - q).norm_squared() <= tol * tol {
        // A zero minimum may be a whole interval. Check the radial
        // minimum within the open axial slab before declaring tangency.
        let inner = h - tol;
        if inner > 0. && a.z.min(b.z) < inner && a.z.max(b.z) > -inner {
            let t = if d.z == 0. {
                tr
            } else {
                let t0 = (-inner - a.z) / d.z;
                let t1 = (inner - a.z) / d.z;
                tr.clamp(t0.min(t1), t0.max(t1))
            };
            let s = point(t);
            if crate::math::hypot(s.x, s.y) < r - tol {
                return None;
            }
        }
    }
    Some((p, q))
}

/// Closest triangle and cylinder witnesses in cylinder coordinates, with
/// positive radius and half-height. Return None for penetration or invalid
/// geometry. Absolute length tolerance permits near-touching witnesses.
pub(super) fn closest(
    triangle: [Vec3; 3],
    r: f64,
    h: f64,
    tol: f64,
) -> Option<(Vec3, Vec3, Option<Vec3>)> {
    if !r.is_finite()
        || r <= 0.
        || !h.is_finite()
        || h <= 0.
        || !tol.is_finite()
        || tol < 0.
        || !triangle.iter().all(|p| p.is_finite())
    {
        return None;
    }
    let [a, b, c] = triangle;
    let cross = (b - a).cross(c - a);
    let area = cross.norm();
    if !area.is_normal() {
        return None;
    }
    let mut n = cross / area;
    if n.dot(a) < 0. {
        n = -n;
    }
    let tol = tol.max(32. * f64::EPSILON * triangle.iter().fold(r.max(h), |s, v| s.max(v.norm())));
    // An interior minimizer projects a cylinder support point along
    // the face normal. For parallel supports prefer their center, treating
    // components at roundoff scale as zero after a frame transformation.
    let xy = crate::math::hypot(n.x, n.y);
    let mut q = if xy > 8. * f64::EPSILON {
        Vec3::new(n.x / xy * r, n.y / xy * r, 0.)
    } else {
        Vec3::ZERO
    };
    if n.z.abs() > 8. * f64::EPSILON {
        q.z = h.copysign(n.z);
    }
    let gap = n.dot(a - q);
    if gap < -tol {
        // The plane cuts the cylinder. Pick an interior point of the
        // section. If it is outside the triangle, any intersection must
        // cross a triangle edge by convexity.
        q *= n.dot(a) / n.dot(q);
    }
    let p = q + n * n.dot(a - q);
    let edges = [(a, b), (b, c), (c, a)];
    if edges
        .iter()
        .all(|&(x, y)| (y - x).cross(p - x).dot(cross) >= -tol * (y - x).norm() * area)
    {
        return (gap >= -tol).then_some((p, q, Some(-n)));
    }
    // Otherwise an edge (possibly a vertex) attains the minimum.
    let mut best = None;
    let mut distance = f64::INFINITY;
    for (x, y) in edges {
        let (p, q) = edge(x, y, r, h, tol)?;
        let d = (p - q).norm_squared();
        if d < distance {
            best = Some((p, q, None));
            distance = d;
        }
    }
    best
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parallel_cap_and_side_choose_center() {
        for normal in [Vec3::Z, -Vec3::Z, Vec3::new(0.6, 0.8, 0.)] {
            let u = normal.cross(Vec3::X).normalized();
            let v = normal.cross(u);
            for gap in [0., 1e-15, 0.25] {
                let p = normal * (1. + gap);
                let (a, b, face) = closest([p + u, p - u + v, p - u - v], 1., 1., 1e-14).unwrap();
                assert!((p - a).norm() < 1e-14);
                assert!((b - normal).norm() < 1e-14);
                assert!((face.unwrap() + normal).norm() < 1e-14);
            }
        }
    }

    #[test]
    fn tilted_rim_preserves_face_normal_within_roundoff_of_seam() {
        let n = Vec3::new(0.6, 0., 0.8);
        let u = Vec3::new(0.8, 0., -0.6);
        let v = Vec3::Y;
        let p = Vec3::new(1., 0., 0.5) + n * 2e-13;
        // The projected rim point lies on a diagonal to working precision.
        for offset in [-2e-15, 2e-15] {
            let center = p + u * offset;
            let a = center - u - v;
            let b = center + u + v;
            for c in [center - u + v, center + u - v] {
                let (_, _, face) = closest([a, b, c], 1., 0.5, 1e-14).unwrap();
                assert!((face.unwrap() + n).norm() < 1e-14);
            }
        }
    }

    #[test]
    fn oblique_edge_and_vertex_against_rim() {
        let q = Vec3::new(1., 0., 2.);
        let n = Vec3::new(0.6, 0., 0.8);
        let t = Vec3::new(-0.8, 1., 0.6);
        for gap in [0., 1e-10, 0.125] {
            let p = q + n * gap;
            for tri in [[p - t, p + t * 0.4, p + n], [p, p + n, p + n + t]] {
                let (a, b, _) = closest(tri, 1., 2., 1e-14).unwrap();
                assert!((p - a).norm() < 1e-13);
                assert!((q - b).norm() < 1e-13);
            }
        }
    }

    #[test]
    fn crossings_needing_penetration_solver() {
        let large = [
            Vec3::new(-5., -5., 0.),
            Vec3::new(5., -5., 0.),
            Vec3::new(0., 5., 0.),
        ];
        assert!(closest(large, 1., 1., 1e-14).is_none());
        let edge = [
            Vec3::new(0.5, -2., 0.),
            Vec3::new(0.5, 2., 0.),
            Vec3::X * 2.,
        ];
        assert!(closest(edge, 1., 1., 1e-14).is_none());
        let tangent = edge.map(|p| p + Vec3::X * 0.5);
        assert_eq!(
            closest(tangent, 1., 1., 1e-14),
            Some((Vec3::X, Vec3::X, None))
        );
    }
}
