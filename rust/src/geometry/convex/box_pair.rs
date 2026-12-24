//! For a cylinder axis parallel to a box axis, the Minkowski difference
//! is a rounded rectangle extruded over the sum of the axial spans.
use super::{Contact, Cuboid, Cylinder, Frame, Vec3, EDGE_RADIUS, EPS};

pub(super) fn aligned(
    cyl: Cylinder,
    a: Frame,
    cuboid: Cuboid,
    b: Frame,
    separation: f64,
) -> Option<Vec<Contact>> {
    let dirs = [Vec3::X, Vec3::Y, Vec3::Z].map(|v| b.rotation.rotate(v));
    let axis = a.rotation.rotate(Vec3::Z);
    let k = dirs.iter().position(|v| v.cross(axis).norm() <= EPS)?;
    let (i, j) = ((k + 1) % 3, (k + 2) % 3);
    let (u, v, w) = (dirs[i], dirs[j], dirs[k]);
    let half = cuboid.lengths() * 0.5;
    let h = [half.x, half.y, half.z];
    let (hx, hy, hz) = (h[i], h[j], h[k]);
    let (r, l) = (cyl.radius(), cyl.height() * 0.5);
    let delta = b.position - a.position;
    let (x, y, z) = (delta.dot(u), delta.dot(v), delta.dot(w));
    let axial = l + hz - z.abs();
    let mut hits = Vec::new();
    if !axial.is_finite() || axial + separation <= EPS * l.max(hz) {
        return Some(hits);
    }
    // Nearest point on the rectangle to the center of the disk.
    let px = x - x.clamp(-hx, hx);
    let py = y - y.clamp(-hy, hy);
    let dist = crate::math::hypot(px, py);
    if !dist.is_finite() || r - dist + separation <= EPS * r {
        return Some(hits);
    }
    let (n, radial) = if dist > 0. {
        (u * (px / dist) + v * (py / dist), r - dist)
    } else if hx - x.abs() < hy - y.abs() {
        (u * x.signum(), r + (hx - x.abs()))
    } else {
        (v * y.signum(), r + (hy - y.abs()))
    };
    if axial < 0. && radial < 0. {
        // The rim faces an edge or a corner across a gap.
        let gap = crate::math::hypot(axial, radial);
        let normal = n * (-radial / gap) + w * (z.signum() * (-axial / gap));
        let point_a = a.position + (n * r + w * (z.signum() * l));
        let point_b = point_a + normal * gap;
        if gap < separation && point_a.is_finite() && point_b.is_finite() {
            hits.push(Contact {
                normal,
                point_a,
                point_b,
                depth: gap,
                effective_radius: EDGE_RADIUS * 0.5,
            });
        }
    } else if axial <= radial {
        let normal = w * z.signum();
        // At each extremum of the common footprint take the midpoint
        // of the clipped chord, including the zero-length tangent case.
        let chord = |d: f64| {
            let t = (d.abs() / r).min(1.);
            r * ((1. - t) * (1. + t)).sqrt()
        };
        let span = |x: f64, h: f64, d: f64| [(x - h).max(-d), (x + h).min(d)];
        let mut cap = |s: f64, t: f64| {
            let p = u * s + v * t;
            let point_a = a.position + (p + normal * l);
            let point_b = a.position + (p + normal * (l - axial));
            if point_a.is_finite()
                && point_b.is_finite()
                && hits
                    .iter()
                    .all(|c: &Contact| (c.point_a - point_a).norm() > EPS * r)
            {
                hits.push(Contact {
                    normal,
                    point_a,
                    point_b,
                    depth: -axial,
                    effective_radius: EDGE_RADIUS,
                });
            }
        };
        for s in span(x, hx, chord(py)) {
            let [lo, hi] = span(y, hy, chord(s));
            cap(s, lo.midpoint(hi));
        }
        for t in span(y, hy, chord(px)) {
            let [lo, hi] = span(x, hx, chord(t));
            cap(lo.midpoint(hi), t);
        }
    } else {
        let effective_radius = if px != 0. && py != 0. {
            r * (EDGE_RADIUS / (r + EDGE_RADIUS))
        } else {
            r
        };
        for t in [l.min(z + hz), (-l).max(z - hz)] {
            let point_a = a.position + (w * t + n * r);
            let point_b = a.position + (w * t + n * (r - radial));
            if point_a.is_finite() && point_b.is_finite() {
                hits.push(Contact {
                    normal: n,
                    point_a,
                    point_b,
                    depth: -radial,
                    effective_radius,
                });
            }
        }
    }
    Some(hits)
}
