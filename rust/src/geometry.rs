//! Geometry from `src/chrono/geometry/Ch{AABB,Sphere,Box}.cpp` and contact
//! queries from `src/chrono/collision/multicore/ChNarrowphasePRIMS.cpp`.

use crate::math::{Frame, Vec3};
use std::f64::consts::PI;

/// Axis-aligned bounds. The default inverted box accumulates points via `include`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Aabb {
    pub min: Vec3,
    pub max: Vec3,
}

fn splat(x: f64) -> Vec3 {
    Vec3::new(x, x, x)
}

impl Default for Aabb {
    fn default() -> Self {
        Self {
            min: splat(f64::MAX),
            max: splat(f64::MIN),
        }
    }
}

impl Aabb {
    pub fn center(self) -> Vec3 {
        self.min * 0.5 + self.max * 0.5
    }

    pub fn size(self) -> Vec3 {
        self.max - self.min
    }

    pub fn is_inverted(self) -> bool {
        self.min.x > self.max.x || self.min.y > self.max.y || self.min.z > self.max.z
    }

    pub fn include(&mut self, point: Vec3) {
        *self = self.union(Self {
            min: point,
            max: point,
        });
    }

    pub fn union(self, other: Self) -> Self {
        Self {
            min: Vec3::new(
                self.min.x.min(other.min.x),
                self.min.y.min(other.min.y),
                self.min.z.min(other.min.z),
            ),
            max: Vec3::new(
                self.max.x.max(other.max.x),
                self.max.y.max(other.max.y),
                self.max.z.max(other.max.z),
            ),
        }
    }

    pub fn inflate(self, amount: Vec3) -> Self {
        Self {
            min: self.min - amount,
            max: self.max + amount,
        }
    }

    /// Match ChOverlapTestAABB's half-open interval on each axis.
    pub fn contains(self, p: Vec3) -> bool {
        self.min.x <= p.x
            && p.x < self.max.x
            && self.min.y <= p.y
            && p.y < self.max.y
            && self.min.z <= p.z
            && p.z < self.max.z
    }

    /// Test a closed box against this half-open region, as in ChOverlapTestAABB.
    pub fn overlaps(self, other: Self) -> bool {
        !self.is_inverted()
            && !other.is_inverted()
            && self.min.x <= other.max.x
            && other.min.x < self.max.x
            && self.min.y <= other.max.y
            && other.min.y < self.max.y
            && self.min.z <= other.max.z
            && other.min.z < self.max.z
    }

    /// Enclose the rotated and translated box using Arvo's interval method.
    pub fn transform(self, frame: Frame) -> Self {
        if self.is_inverted() {
            return Self::default();
        }
        let mut result = Self {
            min: frame.position,
            max: frame.position,
        };
        for (axis, lo, hi) in [
            (Vec3::X, self.min.x, self.max.x),
            (Vec3::Y, self.min.y, self.max.y),
            (Vec3::Z, self.min.z, self.max.z),
        ] {
            let direction = frame.rotation.rotate(axis);
            let mut interval = Self::default();
            interval.include(direction * lo);
            interval.include(direction * hi);
            result.min += interval.min;
            result.max += interval.max;
        }
        result
    }
}

/// Solid sphere in its local frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sphere {
    radius: f64,
}

impl Sphere {
    pub fn new(radius: f64) -> Option<Self> {
        (radius.is_finite() && radius > 0.0).then_some(Self { radius })
    }

    pub fn radius(self) -> f64 {
        self.radius
    }

    pub fn volume(self) -> f64 {
        (4.0 / 3.0) * PI * self.radius.powi(3)
    }

    /// Diagonal of the inertia tensor per unit mass about the centroid.
    pub fn gyration(self) -> Vec3 {
        splat(0.4 * self.radius * self.radius)
    }

    pub fn bounds(self) -> Aabb {
        Aabb {
            min: splat(-self.radius),
            max: splat(self.radius),
        }
    }
}

/// Solid box specified by its full local side lengths.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Cuboid {
    lengths: Vec3,
}

impl Cuboid {
    pub fn new(lengths: Vec3) -> Option<Self> {
        (lengths.is_finite() && lengths.x > 0.0 && lengths.y > 0.0 && lengths.z > 0.0)
            .then_some(Self { lengths })
    }

    pub fn lengths(self) -> Vec3 {
        self.lengths
    }

    pub fn volume(self) -> f64 {
        self.lengths.x * self.lengths.y * self.lengths.z
    }

    /// Diagonal of the inertia tensor per unit mass about the centroid.
    pub fn gyration(self) -> Vec3 {
        let Vec3 { x, y, z } = self.lengths;
        Vec3::new(y * y + z * z, z * z + x * x, x * x + y * y) / 12.0
    }

    pub fn bounds(self) -> Aabb {
        Aabb {
            min: self.lengths * -0.5,
            max: self.lengths * 0.5,
        }
    }

    /// Return a contact within the separation margin. As in Chrono, skip
    /// sphere centers inside the box or too close to determine a normal.
    pub fn contact_sphere(
        self,
        frame: Frame,
        center: Vec3,
        sphere: Sphere,
        separation: f64,
    ) -> Option<Contact> {
        if !separation.is_finite() || separation < 0.0 {
            return None;
        }
        let local = frame.rotation.conjugate().rotate(center - frame.position);
        let half = self.lengths * 0.5;
        let nearest = Vec3::new(
            local.x.clamp(-half.x, half.x),
            local.y.clamp(-half.y, half.y),
            local.z.clamp(-half.z, half.z),
        );
        let delta = local - nearest;
        let d2 = delta.dot(delta);
        if !d2.is_finite() || d2 <= 1e-12 || d2 >= (sphere.radius + separation).powi(2) {
            return None;
        }
        let distance = d2.sqrt();
        let normal = frame.rotation.rotate(delta / distance);
        let axes = [delta.x, delta.y, delta.z]
            .into_iter()
            .filter(|x| *x != 0.0)
            .count();
        // Default edge curvature radius in ChNarrowphasePRIMS.
        const EDGE_RADIUS: f64 = 0.1;
        Some(Contact {
            normal,
            point_a: frame.position + frame.rotation.rotate(nearest),
            point_b: center - normal * sphere.radius,
            depth: distance - sphere.radius,
            effective_radius: if axes == 1 {
                sphere.radius
            } else {
                sphere.radius * EDGE_RADIUS / (sphere.radius + EDGE_RADIUS)
            },
        })
    }
}

/// Witness points in world coordinates. The normal points from A to B.
/// Depth is negative for penetration and positive for a gap.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Contact {
    pub normal: Vec3,
    pub point_a: Vec3,
    pub point_b: Vec3,
    pub depth: f64,
    pub effective_radius: f64,
}

/// Sphere contact strictly within the nonnegative separation margin.
/// Near-coincident centers have no unique normal, so return no contact.
pub fn sphere_sphere(a: Vec3, ra: f64, b: Vec3, rb: f64, separation: f64) -> Option<Contact> {
    Sphere::new(ra)?;
    Sphere::new(rb)?;
    let delta = b - a;
    let d2 = delta.dot(delta);
    let sum = ra + rb;
    if !separation.is_finite()
        || separation < 0.0
        || !sum.is_finite()
        || !d2.is_finite()
        || d2 < 1e-12
        || d2 >= (sum + separation).powi(2)
    {
        return None;
    }
    let distance = d2.sqrt();
    let normal = delta / distance;
    Some(Contact {
        normal,
        point_a: a + normal * ra,
        point_b: b - normal * rb,
        depth: distance - sum,
        effective_radius: ra * (rb / sum),
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::Quat;

    #[test]
    fn half_open_region() {
        let mut bounds = Aabb::default();
        assert!(bounds.is_inverted());
        bounds.include(Vec3::ZERO);
        bounds.include(splat(2.0));
        assert_eq!(bounds.center(), splat(1.0));
        assert!(bounds.contains(bounds.min));
        assert!(!bounds.contains(bounds.max));
        let neighbor = Aabb {
            min: splat(2.0),
            max: splat(3.0),
        };
        assert!(!bounds.overlaps(neighbor));
        assert!(neighbor.overlaps(bounds));
        assert!(bounds.inflate(splat(0.1)).overlaps(neighbor));
    }

    #[test]
    fn shape_properties() {
        assert!(Sphere::new(f64::NAN).is_none());
        assert!(Cuboid::new(Vec3::X).is_none());
        let sphere = Sphere::new(2.0).unwrap();
        assert_eq!(sphere.gyration(), splat(1.6));
        assert_eq!(sphere.bounds().size(), splat(4.0));
        assert!((sphere.volume() - 32.0 * PI / 3.0).abs() < 1e-12);
        let cuboid = Cuboid::new(Vec3::new(2.0, 4.0, 6.0)).unwrap();
        assert_eq!(cuboid.volume(), 48.0);
        assert_eq!(cuboid.gyration(), Vec3::new(52.0, 40.0, 20.0) / 12.0);
    }

    #[test]
    fn sphere_witnesses_and_margin() {
        let query =
            |distance, margin| sphere_sphere(Vec3::ZERO, 1.0, Vec3::X * distance, 2.0, margin);
        assert!(query(0.0, 0.0).is_none());
        assert!(query(3.0, 0.0).is_none());
        assert_eq!(query(3.25, 0.5).unwrap().depth, 0.25);
        let contact = query(2.5, 0.0).unwrap();
        assert_eq!(contact.normal, Vec3::X);
        assert_eq!(contact.point_a, Vec3::X);
        assert_eq!(contact.point_b, Vec3::X * 0.5);
        assert_eq!(contact.depth, -0.5);
        assert_eq!(contact.effective_radius, 2.0 / 3.0);
    }

    #[test]
    fn rotated_box_bounds_and_face_contact() {
        let cuboid = Cuboid::new(Vec3::new(2.0, 4.0, 6.0)).unwrap();
        let frame = Frame {
            position: Vec3::X,
            rotation: Quat::from_axis_angle(Vec3::Z, PI / 2.0),
        };
        let bounds = cuboid.bounds().transform(frame);
        assert!((bounds.min - Vec3::new(-1.0, -1.0, -3.0)).norm() < 1e-12);
        assert!((bounds.max - Vec3::new(3.0, 1.0, 3.0)).norm() < 1e-12);
        let sphere = Sphere::new(1.0).unwrap();
        let contact = cuboid
            .contact_sphere(frame, Vec3::X * 3.5, sphere, 0.0)
            .unwrap();
        assert!((contact.normal - Vec3::X).norm() < 1e-12);
        assert!((contact.point_a - Vec3::X * 3.0).norm() < 1e-12);
        assert!((contact.depth + 0.5).abs() < 1e-12);
        assert_eq!(contact.effective_radius, 1.0);
        assert!(cuboid
            .contact_sphere(frame, frame.position, sphere, 0.0)
            .is_none());
    }

    #[test]
    fn box_edge_uses_reduced_curvature_radius() {
        let frame = Frame {
            position: Vec3::ZERO,
            rotation: Quat::IDENTITY,
        };
        let cuboid = Cuboid::new(splat(2.0)).unwrap();
        let sphere = Sphere::new(0.5).unwrap();
        let center = Vec3::new(1.25, 1.25, 0.0);
        let contact = cuboid.contact_sphere(frame, center, sphere, 0.0).unwrap();
        assert_eq!(contact.point_a, Vec3::new(1.0, 1.0, 0.0));
        assert!((contact.effective_radius - 1.0 / 12.0).abs() < 1e-12);
        assert!(
            (contact.point_b - contact.point_a - contact.normal * contact.depth).norm() < 1e-12
        );
    }
}
