//! Capsule pairs following capsule_capsule in ChNarrowphasePRIMS.cpp.

use super::{sphere_sphere, Capsule, Contact};
use crate::math::{Frame, Vec3};

impl Capsule {
    /// Frictionless contact geometry with normals pointing to the second
    /// capsule. Parallel segments can have a witness at either end of the
    /// overlap. Exact tangency and coincident centers with no unique normal
    /// are excluded using the same thresholds as sphere contacts.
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
        let mut contacts = Vec::new();
        let delta = other_frame.position - frame.position;
        if !delta.is_finite() {
            return contacts;
        }
        // Work relative to A so a large common translation does not affect
        // the distance between nearby witnesses.
        let mut witness = |a: Vec3, b: Vec3| {
            if let Some(mut c) = sphere_sphere(a, self.radius(), b, other.radius(), separation) {
                c.point_a += frame.position;
                c.point_b += frame.position;
                if c.point_a.is_finite() && c.point_b.is_finite() {
                    contacts.push(c);
                    return true;
                }
            }
            false
        };

        let u = frame.rotation.rotate(Vec3::Z);
        let mut v = other_frame.rotation.rotate(Vec3::Z);
        let ha = self.height() * 0.5;
        let hb = other.height() * 0.5;
        // A zero-length capsule is a sphere; its orientation has no effect.
        if ha == 0. {
            witness(Vec3::ZERO, delta - v * delta.dot(v).clamp(-hb, hb));
            return contacts;
        }
        if hb == 0. {
            witness(u * delta.dot(u).clamp(-ha, ha), delta);
            return contacts;
        }

        // Reversing the segment parameter leaves the capsule invariant.
        if u.dot(v) < 0. {
            v = -v;
        }
        let cross = u.cross(v);
        let sin2 = cross.norm_squared();
        if sin2 < 1e-4 {
            // Project onto the common bisector. For a slight tilt this
            // preserves the actual centerline points on both capsules.
            let axis = (u + v).normalized();
            let (du, dv) = (u.dot(axis), v.dot(axis));
            let offset = delta.dot(axis);
            let lo = (-ha * du).max(offset - hb * dv);
            let hi = (ha * du).min(offset + hb * dv);
            if lo <= hi {
                let mut at = |d: f64| witness(u * (d / du), delta + v * ((d - offset) / dv));
                let high = at(hi);
                let low = lo < hi && at(lo);
                if high || low || sin2 <= 1e-24 {
                    return contacts;
                }
            } else if sin2 <= 1e-24 {
                // Disjoint axial spans can still touch at the spherical caps.
                let sign = offset.signum();
                witness(u * (sign * ha), delta - v * (sign * hb));
                return contacts;
            }
        }

        // Closest points of the infinite axes. Clamp A, project onto B,
        // then recompute A in case B's closest point was also clamped.
        let cosine = u.dot(v);
        let s = (delta.cross(v).dot(cross) / sin2).clamp(-ha, ha);
        let t = (s * cosine - delta.dot(v)).clamp(-hb, hb);
        let s = (delta.dot(u) + t * cosine).clamp(-ha, ha);
        witness(u * s, delta + v * t);
        contacts
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::Quat;
    use std::f64::consts::{FRAC_PI_2, PI};

    fn frame(p: Vec3, angle: f64) -> Frame {
        Frame::new(p, Quat::from_axis_angle(Vec3::Y, angle))
    }

    fn close(a: Vec3, b: Vec3) {
        assert!((a - b).norm() < 1e-11, "{a:?} vs {b:?}");
    }

    #[test]
    fn parallel_and_antiparallel_use_both_ends_of_the_overlap() {
        let a = Capsule::new(0.5, 4.).unwrap();
        let b = Capsule::new(0.3, 2.).unwrap();
        for angle in [0., PI] {
            let pose = frame(Vec3::new(0.6, 0., 1.5), angle);
            let pairs = a.contact_capsule(Frame::IDENTITY, b, pose);
            assert_eq!(pairs.len(), 2);
            for (c, z) in pairs.iter().zip([2., 0.5]) {
                close(c.normal, Vec3::X);
                close(c.point_a, Vec3::new(0.5, 0., z));
                close(c.point_b, Vec3::new(0.3, 0., z));
                assert!((c.depth + 0.2).abs() < 1e-12);
                assert!((c.effective_radius - 0.1875).abs() < 1e-12);
            }
        }
    }

    #[test]
    fn disjoint_parallel_axes_use_the_nearest_caps_on_either_side() {
        let c = Capsule::new(0.5, 2.).unwrap();
        for side in [-1., 1.] {
            let pair = c.contact_capsule(Frame::IDENTITY, c, frame(Vec3::Z * (2.75 * side), 0.));
            assert_eq!(pair.len(), 1);
            close(pair[0].normal, Vec3::Z * side);
            assert_eq!(pair[0].depth, -0.25);
        }
        for p in [Vec3::ZERO, Vec3::X, Vec3::Z * 3.] {
            assert!(c
                .contact_capsule(Frame::IDENTITY, c, frame(p, 0.))
                .is_empty());
        }
    }

    #[test]
    fn skew_segments_and_caps_have_reciprocal_witnesses() {
        let c = Capsule::new(0.5, 2.).unwrap();
        for p in [Vec3::new(0.4, 0.6, 0.3), Vec3::new(1.2, 0.4, 1.3)] {
            let pose = frame(p, FRAC_PI_2);
            let ab = c.contact_capsule(Frame::IDENTITY, c, pose);
            let ba = c.contact_capsule(pose, c, Frame::IDENTITY);
            assert_eq!(ab.len(), 1);
            assert_eq!(ba.len(), 1);
            close(ab[0].normal, -ba[0].normal);
            close(ab[0].point_a, ba[0].point_b);
            close(ab[0].point_b, ba[0].point_a);
            let delta = Vec3::new((p.x - 1.).max(0.), p.y, (p.z - 1.).max(0.));
            close(ab[0].normal, delta.normalized());
            assert!((ab[0].depth + 1. - delta.norm()).abs() < 1e-12);
        }
    }

    #[test]
    fn near_parallel_overlap_only_counts_the_penetrating_end() {
        let tube = Capsule::new(0.5, 4.).unwrap();
        let pose = frame(Vec3::X, 0.005);
        let ab = tube.contact_capsule(Frame::IDENTITY, tube, pose);
        let ba = tube.contact_capsule(pose, tube, Frame::IDENTITY);
        assert_eq!(ab.len(), 1);
        assert_eq!(ba.len(), 1);
        assert!(ab[0].point_a.z < -1.9);
        close(ab[0].normal, -ba[0].normal);
        close(ab[0].point_a, ba[0].point_b);
        close(ab[0].point_b, ba[0].point_a);
    }

    #[test]
    fn zero_lengths_reduce_to_sphere_contacts() {
        let ball = Capsule::new(0.5, 0.).unwrap();
        let tube = Capsule::new(0.5, 2.).unwrap();
        let p = frame(Vec3::new(0.75, 0., 0.5), FRAC_PI_2);
        for contacts in [
            tube.contact_capsule(Frame::IDENTITY, ball, p),
            ball.contact_capsule(p, tube, Frame::IDENTITY),
        ] {
            assert_eq!(contacts.len(), 1);
            assert!((contacts[0].depth + 0.25).abs() < 1e-12);
        }
        assert_eq!(
            ball.contact_capsule(Frame::IDENTITY, ball, p),
            vec![sphere_sphere(Vec3::ZERO, 0.5, p.position, 0.5, 0.).unwrap()]
        );
    }
}
