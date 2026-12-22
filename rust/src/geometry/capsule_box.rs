//! Box–capsule witnesses in the box frame, following the centerline
//! formulation of ChNarrowphasePRIMS::box_capsule.

use super::{Capsule, Contact, Cuboid, EDGE_RADIUS};
use crate::math::{Frame, Vec3};

pub(super) fn snap(p: Vec3, h: Vec3) -> Vec3 {
    Vec3::new(
        p.x.clamp(-h.x, h.x),
        p.y.clamp(-h.y, h.y),
        p.z.clamp(-h.z, h.z),
    )
}

// Partition [0,1] at all six face planes. Between crossings, squared
// distance to the box is a quadratic in t with a fixed set of clamped
// coordinates. A flat minimum yields two extremal witnesses.
pub(super) fn closest(start: Vec3, delta: Vec3, h: Vec3, tol: f64) -> (f64, f64) {
    let mut cuts = [0.0; 8];
    cuts[1] = 1.0;
    let mut count = 2;
    for (p, v, half) in [
        (start.x, delta.x, h.x),
        (start.y, delta.y, h.y),
        (start.z, delta.z, h.z),
    ] {
        if v != 0.0 {
            for plane in [-half, half] {
                let t = (plane - p) / v;
                if t > 0.0 && t < 1.0 {
                    cuts[count] = t;
                    count += 1;
                }
            }
        }
    }
    cuts[..count].sort_unstable_by(f64::total_cmp);
    let mut best = f64::INFINITY;
    let mut interval = (0.0, 0.0);
    for span in cuts[..count].windows(2) {
        let (lo, hi) = (span[0], span[1]);
        if lo == hi {
            continue;
        }
        let mid = 0.5 * (lo + hi);
        let p = start + delta * mid;
        let d = p - snap(p, h);
        let v = Vec3::new(
            if d.x == 0.0 { 0.0 } else { delta.x },
            if d.y == 0.0 { 0.0 } else { delta.y },
            if d.z == 0.0 { 0.0 } else { delta.z },
        );
        let speed = v.norm();
        let (t, u) = if speed <= tol {
            (lo, hi)
        } else {
            let t = (mid - d.dot(v / speed) / speed).clamp(lo, hi);
            (t, t)
        };
        let candidate = start + delta * t;
        let distance = (candidate - snap(candidate, h)).norm();
        if distance + tol < best
            || ((distance - best).abs() <= tol && u - t > interval.1 - interval.0)
        {
            best = distance;
            interval = (t, u);
        }
    }
    interval
}

// If the centerline intersects the box, its closest-point normal vanishes.
// The box swept along a segment has face normals from the box itself and
// from the cross products of segment and edge directions. Find its nearest
// supporting plane and translate the segment there to recover the witnesses.
fn escape(a: Vec3, b: Vec3, h: Vec3) -> (Vec3, f64) {
    let axis = (b - a).normalized();
    let mut normal = Vec3::X;
    let mut best = f64::INFINITY;
    for edge in [Vec3::X, Vec3::Y, Vec3::Z] {
        for direction in [edge, axis.cross(edge)] {
            if direction.norm() <= 32.0 * f64::EPSILON {
                continue;
            }
            let n = direction.normalized();
            let extent = h.x * n.x.abs() + h.y * n.y.abs() + h.z * n.z.abs();
            for n in [n, -n] {
                let shift = extent - a.dot(n).min(b.dot(n));
                if shift < best {
                    normal = n;
                    best = shift;
                }
            }
        }
    }
    (normal, best.max(0.0))
}

impl Cuboid {
    /// Penetrating contacts with normals from this box toward the capsule.
    /// Parallel face or edge contact can produce two separated witnesses.
    /// An embedded centerline uses the least translation out of the box.
    pub fn contact_capsule(self, frame: Frame, other: Capsule, other_frame: Frame) -> Vec<Contact> {
        self.capsule_manifold(frame, other, other_frame, 0.)
    }

    /// The same contacts, with pairs whose gap is less than the separation.
    pub(super) fn capsule_manifold(
        self,
        frame: Frame,
        other: Capsule,
        other_frame: Frame,
        separation: f64,
    ) -> Vec<Contact> {
        let h = self.lengths() * 0.5;
        let radius = other.radius();
        // Subtract translations before adding the capsule's endpoint offsets
        // so the centerline length is preserved far from the world origin.
        let local = Frame::new(
            frame.inverse_transform_point(other_frame.position),
            frame.rotation.conjugate() * other_frame.rotation,
        );
        let [a, b] = other.endpoints(local);
        let delta = b - a;
        let scale = h.norm().max(delta.norm()).max(radius);
        if !a.is_finite() || !b.is_finite() || !scale.is_finite() {
            return Vec::new();
        }
        let tol = 64.0 * f64::EPSILON * scale;
        let (mut lo, mut hi) = closest(a, delta, h, tol);
        let center = a + delta * lo;
        let offset = center - snap(center, h);
        let distance = offset.norm();
        if distance >= radius + separation {
            return Vec::new();
        }
        let (n, shift) = if distance > tol {
            (offset / distance, -distance)
        } else {
            let (n, shift) = escape(a, b, h);
            (lo, hi) = closest(a + n * shift, delta, h, tol);
            (n, shift)
        };
        let normal = frame.rotation.rotate(n);
        let face = [n.x, n.y, n.z].iter().filter(|x| x.abs() > 1e-10).count() == 1;
        let effective_radius = if face {
            radius
        } else {
            radius * (EDGE_RADIUS / (radius + EDGE_RADIUS))
        };
        let mut contacts = Vec::with_capacity(2);
        for t in [lo, hi] {
            let center = a + delta * t;
            let surface = snap(center + n * shift.max(0.0), h);
            let depth = (center - surface).dot(n) - radius;
            let point_a = frame.transform_point(surface);
            let point_b = frame.transform_point(center - n * radius);
            if depth < separation && depth.is_finite() && point_a.is_finite() && point_b.is_finite()
            {
                contacts.push(Contact {
                    normal,
                    point_a,
                    point_b,
                    depth,
                    effective_radius,
                });
            }
            if (hi - lo) * delta.norm() <= tol {
                break;
            }
        }
        contacts
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::Quat;
    use std::f64::consts::{FRAC_PI_2, FRAC_PI_4};

    fn cube() -> Cuboid {
        Cuboid::new(Vec3::new(2., 2., 2.)).unwrap()
    }
    fn near(a: Vec3, b: Vec3) {
        assert!((a - b).norm() < 1e-10, "{a:?} vs {b:?}");
    }
    fn witnesses(c: &Contact) {
        assert!((c.normal.norm() - 1.0).abs() < 1e-12);
        assert!(c.depth < 0.0);
        near(c.point_b - c.point_a, c.normal * c.depth);
    }

    #[test]
    fn long_capsule_clips_to_rotated_face() {
        let frame = Frame::new(
            Vec3::new(3., -2., 1.),
            Quat::from_axis_angle(Vec3::new(1., 2., 3.), 0.7),
        );
        let cap = Capsule::new(0.5, 6.0).unwrap();
        let pose = frame * Frame::new(Vec3::Y * 1.25, Quat::IDENTITY);
        let contacts = cube().contact_capsule(frame, cap, pose);
        assert_eq!(contacts.len(), 2);
        for c in &contacts {
            witnesses(c);
            near(c.normal, frame.rotation.rotate(Vec3::Y));
            assert!((c.depth + 0.25).abs() < 1e-10);
            assert_eq!(c.effective_radius, 0.5);
        }
        assert!(((contacts[0].point_a - contacts[1].point_a).norm() - 2.0).abs() < 1e-10);
    }

    #[test]
    fn parallel_edge_preserves_two_witnesses_and_local_depth() {
        let frame = Frame::new(Vec3::new(1e12, 1e12, 1e12), Quat::IDENTITY);
        let pose = frame * Frame::new(Vec3::new(1.25, 1.25, 0.0), Quat::IDENTITY);
        let contacts = cube().contact_capsule(frame, Capsule::new(0.4, 1.0).unwrap(), pose);
        assert_eq!(contacts.len(), 2);
        for c in contacts {
            near(c.normal, (Vec3::X + Vec3::Y).normalized());
            assert!((c.depth - (0.25 * 2.0_f64.sqrt() - 0.4)).abs() < 1e-12);
        }
    }

    #[test]
    fn skew_segment_interior_meets_box_edge() {
        let axis_rotation =
            Quat::from_axis_angle(Vec3::Z, -FRAC_PI_4) * Quat::from_axis_angle(Vec3::Y, FRAC_PI_2);
        let pose = Frame::new(Vec3::new(1.2, 1.2, 0.0), axis_rotation);
        let contacts =
            cube().contact_capsule(Frame::IDENTITY, Capsule::new(0.4, 4.0).unwrap(), pose);
        assert_eq!(contacts.len(), 1);
        let c = &contacts[0];
        witnesses(c);
        near(c.point_a, Vec3::X + Vec3::Y);
        near(c.normal, (Vec3::X + Vec3::Y).normalized());
        assert!((c.effective_radius - 0.08).abs() < 1e-12);
    }

    #[test]
    fn rounded_end_meets_corner_but_avoids_false_positive_in_expanded_box() {
        let cap = Capsule::new(0.5, 2.0).unwrap();
        let query = |d| {
            cube().contact_capsule(
                Frame::IDENTITY,
                cap,
                Frame::new(Vec3::new(1. + d, 1. + d, 2. + d), Quat::IDENTITY),
            )
        };
        assert!(query(0.4).is_empty());
        let contacts = query(0.2);
        assert_eq!(contacts.len(), 1);
        let c = &contacts[0];
        witnesses(c);
        near(c.point_a, Vec3::new(1., 1., 1.));
        near(c.normal, c.point_a.normalized());
    }

    #[test]
    fn embedded_segment_uses_nearest_escape_direction() {
        let pose = Frame::new(Vec3::Y * 0.8, Quat::IDENTITY);
        let contacts =
            cube().contact_capsule(Frame::IDENTITY, Capsule::new(0.25, 4.0).unwrap(), pose);
        assert_eq!(contacts.len(), 2);
        for c in contacts {
            witnesses(&c);
            near(c.normal, Vec3::Y);
            assert!((c.depth + 0.45).abs() < 1e-12);
        }
    }

    #[test]
    fn zero_height_has_one_witness_and_tangency_is_excluded() {
        let sphere = Capsule::new(0.5, 0.0).unwrap();
        let query = |x| {
            cube().contact_capsule(
                Frame::IDENTITY,
                sphere,
                Frame::new(Vec3::X * x, Quat::IDENTITY),
            )
        };
        assert_eq!(query(1.2).len(), 1);
        assert!(query(1.5).is_empty());
        assert!(query(1.6).is_empty());
    }
}
