//! Choose a representative on a nonunique interval of closest capsule
//! witnesses. Chrono's Bullet detector starts with world Y and computes
//! support on the two cores before applying either collision margin.
use crate::math::Vec3;

#[derive(Clone, Copy)]
struct Support {
    // Triangle minus segment, with the capsule's axial parameter.
    delta: Vec3,
    axial: f64,
}

impl Support {
    fn lerp(self, other: Self, t: f64) -> Self {
        Self {
            delta: self.delta + (other.delta - self.delta) * t,
            axial: self.axial + (other.axial - self.axial) * t,
        }
    }
}

// Project the origin onto the simplex and carry its barycentric weights
// to the segment parameter, reducing to a point or edge as necessary.
fn reduce(points: &mut [Support; 3], size: &mut usize) -> Option<Support> {
    let [a, b, c] = *points;
    if *size == 1 {
        return Some(a);
    }
    if *size == 3 {
        let n = (b.delta - a.delta).cross(c.delta - a.delta);
        let area = n.norm_squared();
        if !area.is_finite() {
            return None;
        }
        if area > 0. {
            let v = c.delta.cross(a.delta).dot(n) / area;
            let w = a.delta.cross(b.delta).dot(n) / area;
            let u = 1. - v - w;
            if u > 0. && v > 0. && w > 0. {
                return Some(Support {
                    delta: a.delta * u + b.delta * v + c.delta * w,
                    axial: a.axial * u + b.axial * v + c.axial * w,
                });
            }
        }
    }
    let mut best = a;
    let mut retained = [a, a];
    let mut count = 1;
    for (p, q) in [(a, b), (a, c), (b, c)]
        .into_iter()
        .take(if *size == 2 { 1 } else { 3 })
    {
        let edge = q.delta - p.delta;
        let d = edge.norm_squared();
        if !d.is_finite() {
            return None;
        }
        if d == 0. {
            continue;
        }
        let t = (-p.delta.dot(edge) / d).clamp(0., 1.);
        let candidate = p.lerp(q, t);
        if candidate.delta.norm_squared() < best.delta.norm_squared() {
            best = candidate;
            retained = if t == 1. { [q, q] } else { [p, q] };
            count = if t == 0. || t == 1. { 1 } else { 2 };
        }
    }
    points[..2].copy_from_slice(&retained);
    *size = count;
    Some(best)
}

/// World-space segment center, unit axis and half length. Use only for
/// a tied closest feature, clamping the answer to its analytic interval.
/// Compound children are dispatched mesh-first even for a reversed pair.
pub(super) fn axial_witness(
    vertices: [Vec3; 3],
    center: Vec3,
    axis: Vec3,
    half: f64,
    mesh_first: bool,
) -> Option<f64> {
    if !center.is_finite()
        || !axis.is_finite()
        || (axis.norm_squared() - 1.).abs() > 1e-9
        || !half.is_finite()
        || half < 0.
        || !vertices.iter().all(|v| v.is_finite())
    {
        return None;
    }
    let vertices = vertices.map(|v| v - center);
    let mut direction = if mesh_first { Vec3::Y } else { -Vec3::Y };
    let mut points = [Support {
        delta: Vec3::ZERO,
        axial: 0.,
    }; 3];
    let mut size = 0;
    let mut result = None;
    // Only six triangle-vertex/segment-endpoint combinations exist.
    let mut visited = 0u8;
    for _ in 0..6 {
        // cbtChTriangleShape resolves ties toward the last vertex, while
        // cbtCapsuleShape picks its positive endpoint on an exact tie.
        let mut id = 0;
        for i in 1..3 {
            if vertices[i].dot(direction) <= vertices[id].dot(direction) {
                id = i;
            }
        }
        let negative = axis.dot(direction) < 0.;
        let axial = if negative { -half } else { half };
        let support = Support {
            delta: vertices[id] - axis * axial,
            axial,
        };
        let bit = 1u8 << (2 * id + usize::from(negative));
        let squared = direction.norm_squared();
        if visited & bit != 0
            || (size > 0 && squared - direction.dot(support.delta) <= squared * 1e-6)
        {
            break;
        }
        // A tied interval is planar in the Minkowski difference. A
        // fourth improving point would require a volumetric query.
        if size == 3 {
            return None;
        }
        visited |= bit;
        points[size] = support;
        size += 1;
        let nearest = reduce(&mut points, &mut size)?;
        let next = nearest.delta.norm_squared();
        if !nearest.axial.is_finite() || !next.is_finite() {
            return None;
        }
        result = Some(nearest.axial.clamp(-half, half));
        if next == 0. || (size > 1 && next >= squared) {
            break;
        }
        direction = nearest.delta;
    }
    result
}
