//! Spherical obstacles and free impactors following ChSystemDem_impl::setBCOffset.
use super::{ContactGeometry, Dem, Error, Particle, Vec3, MAX_BOUNDARIES};

/// A spherical boundary interacts with grains, independently of the box
/// and other boundaries. It may have a different radius and mass from them.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sphere {
    /// World center (m).
    pub center: Vec3,
    /// Positive radius (m).
    pub radius: f64,
    /// Positive mass (kg). Material contacts use the reduced mass even
    /// when the center is held fixed.
    pub mass: f64,
    /// World velocity (m/s).
    pub velocity: Vec3,
    /// World angular velocity (rad/s).
    pub angular_velocity: Vec3,
    /// Chrono's sphere flag negates the elastic force when true.
    /// Use false for ordinary repulsion.
    pub outward: bool,
    /// Hold the center, velocity and spin constant. The prescribed rates
    /// still contribute to the local relative velocity.
    pub fixed: bool,
}

impl Sphere {
    // Chrono advances the sphere before computing grain contacts. The
    // previous step's reaction remains pending until this update succeeds.
    pub(super) fn advance(
        mut self,
        dt: f64,
        gravity: Vec3,
        force: Vec3,
        torque: Vec3,
    ) -> Result<Self, Error> {
        if !self.fixed {
            self.velocity += (gravity + force / self.mass) * dt;
            self.center += self.velocity * dt;
            if torque != Vec3::ZERO {
                let inertia = 0.4 * self.mass * self.radius * self.radius;
                if !inertia.is_finite() || inertia <= 0. {
                    return Err(Error::NonFinite);
                }
                self.angular_velocity += (torque / inertia) * dt;
            }
            if !self.velocity.is_finite()
                || !self.center.is_finite()
                || !self.angular_velocity.is_finite()
            {
                return Err(Error::NonFinite);
            }
        }
        Ok(self)
    }

    pub(super) fn contact(
        self,
        grain: Particle,
        radius: f64,
    ) -> Result<Option<(ContactGeometry, Vec3)>, Error> {
        let offset = grain.position - self.center;
        let distance = offset.norm();
        if !distance.is_finite() {
            return Err(Error::NonFinite);
        }
        let span = radius + self.radius;
        if distance >= span {
            return Ok(None);
        }
        let normal = if distance == 0. {
            Vec3::X
        } else {
            offset / distance
        };
        // Share one contact point, generalizing the equal-grain midpoint.
        // Split the distance in proportion to radii. Equal and opposite
        // tangential forces then produce zero total moment about the origin.
        let fraction = distance / span;
        let boundary_arm = normal * (self.radius * fraction);
        let geometry = ContactGeometry {
            normal,
            overlap: span - distance,
            relative: grain.velocity - self.velocity,
            arm: -normal * (radius * fraction),
            surface_rotation: self.angular_velocity.cross(boundary_arm),
        };
        Ok(Some((geometry, boundary_arm)))
    }

    pub(super) fn reduced_mass(self, grain_mass: f64) -> f64 {
        // mM / (m + M), avoiding overflow in the product or sum.
        let smaller = grain_mass.min(self.mass);
        smaller / (1. + smaller / grain_mass.max(self.mass))
    }
}

impl Dem {
    /// Add a spherical boundary with zero initial reactions. The returned
    /// index is local to spheres. All boundary shapes share a limit of 64.
    pub fn add_sphere(&mut self, sphere: Sphere) -> Option<usize> {
        if self.boundary_count() >= MAX_BOUNDARIES
            || !sphere.center.is_finite()
            || !sphere.velocity.is_finite()
            || !sphere.angular_velocity.is_finite()
            || !sphere.radius.is_finite()
            || sphere.radius <= 0.
            || !(sphere.radius + self.radius).is_finite()
            || !sphere.mass.is_finite()
            || sphere.mass <= 0.
        {
            return None;
        }
        let id = self.spheres.len();
        self.spheres.push(sphere);
        self.sphere_forces.push(Vec3::ZERO);
        self.sphere_torques.push(Vec3::ZERO);
        Some(id)
    }

    /// Boundary spheres in insertion order, including current velocities.
    pub fn spheres(&self) -> &[Sphere] {
        &self.spheres
    }

    /// Grain forces on each sphere (N), excluding gravity. Each free
    /// sphere uses the latest reaction at the start of its next step.
    pub fn sphere_forces(&self) -> &[Vec3] {
        &self.sphere_forces
    }

    /// Moments of the last grain reactions about each sphere center (N·m).
    pub fn sphere_torques(&self) -> &[Vec3] {
        &self.sphere_torques
    }
}
