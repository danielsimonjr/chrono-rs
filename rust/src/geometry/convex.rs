//! Cylinder contact pairs. Use exact intersections for parallel extrusions
//! and a support-mapped convex query for general orientations.
use super::{Capsule, Contact, Cuboid, Cylinder, EDGE_RADIUS};
use crate::math::{Frame, Vec3};

mod box_pair;
mod epa;
mod parallel;

#[cfg(test)]
mod tests;

const EPS: f64 = 64. * f64::EPSILON;

fn frames(a: Frame, b: Frame) -> Option<(Frame, Frame)> {
    if !(b.position - a.position).is_finite()
        || [a, b]
            .iter()
            .any(|f| !f.rotation.is_finite() || f.rotation.norm() < f64::MIN_POSITIVE)
    {
        return None;
    }
    Some((
        Frame::new(a.position, a.rotation),
        Frame::new(b.position, b.rotation),
    ))
}

fn parallel(a: Frame, b: Frame) -> bool {
    a.rotation
        .rotate(Vec3::Z)
        .cross(b.rotation.rotate(Vec3::Z))
        .norm()
        <= EPS
}

impl Cylinder {
    /// Penetrating contacts, with normals from the first cylinder to the second.
    pub fn contact_cylinder(
        self,
        frame: Frame,
        other: Cylinder,
        other_frame: Frame,
    ) -> Vec<Contact> {
        let Some((a, b)) = frames(frame, other_frame) else {
            return Vec::new();
        };
        if parallel(a, b) {
            return parallel::cylinders(self, a, other, b);
        }
        // A canonical working frame gives the same facets on an A/B swap,
        // even if a deep overlap admits several equally short translations.
        let key = |c: Cylinder, f: Frame| {
            let p = f.position;
            let v = f.rotation.rotate(Vec3::Z);
            [c.radius(), c.height(), p.x, p.y, p.z, v.x, v.y, v.z]
        };
        let shape = |c: Cylinder| epa::Shape::Cylinder(c.radius(), c.height() * 0.5);
        if key(self, a) < key(other, b) {
            let mut reverse = epa::contacts(other, b, shape(self), a);
            for hit in &mut reverse {
                hit.normal = -hit.normal;
                std::mem::swap(&mut hit.point_a, &mut hit.point_b);
            }
            return reverse;
        }
        epa::contacts(self, a, shape(other), b)
    }

    /// Penetrating contacts with a capsule. Its height excludes the caps.
    pub fn contact_capsule(self, frame: Frame, other: Capsule, other_frame: Frame) -> Vec<Contact> {
        let Some((a, mut b)) = frames(frame, other_frame) else {
            return Vec::new();
        };
        if other.height() == 0. {
            b.rotation = a.rotation;
        }
        if parallel(a, b) {
            return parallel::capsule(self, a, other, b);
        }
        epa::contacts(
            self,
            a,
            epa::Shape::Capsule(other.radius(), other.height() * 0.5),
            b,
        )
    }

    /// Penetrating contacts with a box. A flat end on a parallel box face
    /// can have up to four witnesses spread over the common footprint.
    pub fn contact_cuboid(self, frame: Frame, other: Cuboid, other_frame: Frame) -> Vec<Contact> {
        let Some((a, b)) = frames(frame, other_frame) else {
            return Vec::new();
        };
        if let Some(hits) = box_pair::aligned(self, a, other, b) {
            return hits;
        }
        epa::contacts(self, a, epa::Shape::Box(other.lengths() * 0.5), b)
    }
}
