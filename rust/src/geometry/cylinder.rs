//! Flat-ended cylinders from ChCylinder.cpp and ChNarrowphasePRIMS.cpp.
use super::{Aabb, Contact, Sphere, EDGE_RADIUS};
use crate::math::{Frame, Vec3};
use std::f64::consts::PI;

/// Solid cylinder centered on the local Z axis. Height is the full axial length.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Cylinder {
    radius: f64,
    height: f64,
}

impl Cylinder {
    /// A cylinder that may have a zero radius or height, as a collision shape
    /// stores it.
    pub(crate) fn sized(radius: f64, height: f64) -> Option<Self> {
        Sphere::sized(radius)?;
        (height.is_finite() && height >= 0.).then_some(Self { radius, height })
    }

    pub fn new(radius: f64, height: f64) -> Option<Self> {
        Sphere::new(radius)?;
        (height.is_finite() && height > 0.).then_some(Self { radius, height })
    }

    pub fn radius(self) -> f64 {
        self.radius
    }

    pub fn height(self) -> f64 {
        self.height
    }

    pub fn volume(self) -> f64 {
        PI * self.radius * self.radius * self.height
    }

    /// Principal moments about the center per unit mass.
    pub fn gyration(self) -> Vec3 {
        let r2 = self.radius * self.radius;
        let transverse = (3. * r2 + self.height * self.height) / 12.;
        Vec3::new(transverse, transverse, 0.5 * r2)
    }

    /// ChCylinder::GetBoundingSphereRadius: `sqrt(h^2 / 4 + r^2)`.
    pub fn bounding_radius(self) -> f64 {
        let (r, h) = (self.radius(), self.height());
        (h * h / 4. + r * r).sqrt()
    }

    /// Tight world bounds from the projection of a disk and its axial sweep.
    pub fn bounds(self, frame: Frame) -> Aabb {
        let extent = |axis| {
            let local = frame.rotation.conjugate().rotate(axis);
            self.radius * crate::math::hypot(local.x, local.y) + 0.5 * self.height * local.z.abs()
        };
        let half = Vec3::new(extent(Vec3::X), extent(Vec3::Y), extent(Vec3::Z));
        Aabb {
            min: frame.position - half,
            max: frame.position + half,
        }
    }

    /// Return a contact strictly within the separation margin. An embedded
    /// sphere center uses the shortest escape through a cap or the side.
    /// Ties favor the cap, with local +Z and +X as the axial and radial defaults.
    pub fn contact_sphere(
        self,
        frame: Frame,
        center: Vec3,
        radius: f64,
        separation: f64,
    ) -> Option<Contact> {
        Sphere::new(radius)?;
        if !separation.is_finite() || separation < 0. || (frame.rotation.norm() - 1.).abs() > 1e-10
        {
            return None;
        }
        let p = frame.inverse_transform_point(center);
        if !p.is_finite() {
            return None;
        }
        let rho = crate::math::hypot(p.x, p.y);
        let half = 0.5 * self.height;
        let side = rho - self.radius;
        let cap = p.z.abs() - half;
        let radial = if rho > 0. {
            Vec3::new(p.x / rho, p.y / rho, 0.)
        } else {
            Vec3::X
        };
        let axial = if p.z < 0. { -Vec3::Z } else { Vec3::Z };
        // Harmonic combination of the sphere and feature curvature radii.
        let reduced = |r: f64| radius.min(r) / (1. + radius.min(r) / radius.max(r));
        let (distance, direction, witness, effective_radius) = if side > 0. && cap > 0. {
            let d = crate::math::hypot(side, cap);
            (
                d,
                radial * (side / d) + axial * (cap / d),
                radial * self.radius + axial * half,
                reduced(EDGE_RADIUS),
            )
        } else if side > cap {
            (
                side,
                radial,
                radial * self.radius + Vec3::Z * p.z,
                reduced(self.radius),
            )
        } else {
            (cap, axial, Vec3::new(p.x, p.y, axial.z * half), radius)
        };
        if distance >= radius + separation {
            return None;
        }
        let normal = frame.rotation.rotate(direction);
        let point_a = frame.transform_point(witness);
        let point_b = center - normal * radius;
        let depth = distance - radius;
        (point_a.is_finite() && point_b.is_finite() && depth.is_finite()).then_some(Contact {
            normal,
            point_a,
            point_b,
            depth,
            effective_radius,
        })
    }
}

#[cfg(test)]
mod tests;
