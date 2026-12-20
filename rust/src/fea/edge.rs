//! Closest material coordinates on two closed, straight edges.
use super::{Error, Vec3};

fn scale(v: Vec3) -> f64 {
    v.x.abs().max(v.y.abs()).max(v.z.abs())
}

/// Parameters measured from each first endpoint. Parallel overlaps choose
/// the earliest point on the first edge which projects onto the second.
pub(super) fn parameters([a, b]: [Vec3; 2], [c, d]: [Vec3; 2]) -> Result<[f64; 2], Error> {
    let (ab, cd, gap) = (b - a, d - c, c - a);
    let (l, m) = (scale(ab), scale(cd));
    if !ab.is_finite() || !cd.is_finite() || !gap.is_finite() || l == 0. || m == 0. {
        return Err(Error::InvalidProjection);
    }

    // Match ChUtilsGeometry::ClosestLinesPoints for well-conditioned
    // interior crossings. Near parallelism the determinant loses precision,
    // so use the scaled cross product below instead.
    let aa = ab.dot(ab);
    let bb = cd.dot(cd);
    let ba = cd.dot(ab);
    let det = aa * bb - ba * ba;
    if det.is_finite() && det >= 1e-20 && det > f64::EPSILON.sqrt() * aa * bb {
        let da = (-gap).dot(ab);
        let db = (-gap).dot(cd);
        let s = (db * ba - da * bb) / det;
        let t = (db + ba * s) / bb;
        if s > 0. && s < 1. && t > 0. && t < 1. {
            return Ok([s, t]);
        }
    }

    // Scale independently so tiny or large edges need no absolute length cutoff.
    // The cross product avoids subtracting nearly equal squared dot products
    // when the lines are nearly parallel.
    let (u, v) = (ab / l, cd / m);
    let cross = u.cross(v);
    let mut s = if scale(cross) == 0. {
        0.
    } else {
        let normal = cross / scale(cross);
        (gap.cross(v).dot(normal) / cross.dot(normal) / l).clamp(0., 1.)
    };

    // Minimize along the second edge at this s. If the minimum lies beyond
    // either end, the constrained solution projects that end onto the first.
    let offset = if s == 1. { b - c } else { ab * s - gap };
    let t = offset.dot(v) / v.dot(v) / m;
    if !(0.0..=1.0).contains(&t) {
        let endpoint = if t < 0. { c } else { d };
        s = ((endpoint - a).dot(u) / u.dot(u) / l).clamp(0., 1.);
    }
    if s.is_nan() || t.is_nan() {
        return Err(Error::InvalidProjection);
    }
    Ok([s, t.clamp(0., 1.)])
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn skew_and_intersecting_edges_at_different_scales() {
        for scale in [1e-200, 1., 1e200] {
            let a = [-Vec3::X, Vec3::X * 3.].map(|p| p * scale);
            for height in [0., 2.] {
                let b = [-Vec3::Y * 3., Vec3::Y].map(|p| (p + Vec3::Z * height) * scale);
                assert_eq!(parameters(a, b), Ok([0.25, 0.75]));
                assert_eq!(parameters(b, a), Ok([0.75, 0.25]));
            }
        }
    }

    #[test]
    fn almost_parallel_interior_crossing_survives_roundoff_in_dot_product() {
        let a = [Vec3::ZERO, Vec3::X];
        let b = [Vec3::Y * 1e-12, Vec3::X - Vec3::Y * 1e-12];
        assert_eq!(parameters(a, b), Ok([0.5, 0.5]));
    }

    #[test]
    fn endpoint_constraints_and_parallel_ties() {
        let a = [Vec3::ZERO, Vec3::X];
        let b = [Vec3::X * 0.5 + Vec3::Y, Vec3::X * 1.5 + Vec3::Y];
        assert_eq!(parameters(a, b), Ok([0.5, 0.]));
        assert_eq!(parameters(b, a), Ok([0., 0.5]));
        assert_eq!(parameters(a, [b[1], b[0]]), Ok([0.5, 1.]));
        assert_eq!(parameters(a, [Vec3::X, Vec3::ZERO]), Ok([0., 1.]));
        assert_eq!(parameters(a, [Vec3::X * 3., Vec3::X * 2.]), Ok([1., 1.]));
        let c = [Vec3::new(0.25, 1., 0.), Vec3::new(2., 2., 0.)];
        assert_eq!(parameters(a, c), Ok([0.25, 0.]));
        assert_eq!(parameters(c, a), Ok([0., 0.25]));
    }

    #[test]
    fn reject_degenerate_or_nonfinite_edges() {
        let a = [Vec3::ZERO, Vec3::X];
        for b in [
            [Vec3::Y; 2],
            [Vec3::ZERO, Vec3::new(f64::NAN, 0., 0.)],
            [Vec3::ZERO, Vec3::new(0., f64::INFINITY, 0.)],
            [Vec3::Z * f64::MAX, Vec3::Z * -f64::MAX],
        ] {
            assert_eq!(parameters(a, b), Err(Error::InvalidProjection));
            assert_eq!(parameters(b, a), Err(Error::InvalidProjection));
        }
    }
}
