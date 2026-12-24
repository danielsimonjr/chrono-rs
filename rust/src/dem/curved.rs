//! Axially symmetric boundaries in ChDemBoundaryConditions.cuh.
//! All distances and velocities use the same SI coordinates as the grains.
use super::{material::Effective, ContactGeometry, Dem, Error, Particle, Vec3, MAX_BOUNDARIES};

/// Infinite cylinder parallel to Z. Contact is active within one grain
/// radius of the surface on either side. Use planes for end caps.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Cylinder {
    /// A point on the axis (m).
    pub center: Vec3,
    /// Positive radius (m).
    pub radius: f64,
    /// True for a solid core, false for a surrounding chamber.
    pub outward: bool,
    /// Prescribed translation (m/s).
    pub velocity: Vec3,
    /// Angular speed about positive Z (rad/s).
    pub spin: f64,
}

/// Frictionless Z-axis cone clipped by the height of each grain's center.
/// The generator through the tip has equation dz = slope * radial_distance.
/// Heights are world coordinates and translate with the tip.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Cone {
    /// Apex in metres.
    pub tip: Vec3,
    /// Finite nonzero rise per unit radial distance.
    pub slope: f64,
    /// Lower and upper exclusion heights (m), both open.
    pub hmin: f64,
    pub hmax: f64,
    /// Reverse the elastic component of the force, following Chrono.
    pub outward: bool,
    /// Prescribed translation (m/s).
    pub velocity: Vec3,
}

// The axis has no preferred azimuth. Fix +X there for deterministic
// normals, including for narrow cylinders and grains at a cone tip.
fn radial(offset: Vec3) -> Result<(f64, Vec3), Error> {
    let rho = crate::math::hypot(offset.x, offset.y);
    if !rho.is_finite() {
        return Err(Error::NonFinite);
    }
    let direction = if rho == 0. {
        Vec3::X
    } else {
        Vec3::new(offset.x / rho, offset.y / rho, 0.)
    };
    Ok((rho, direction))
}

impl Cylinder {
    pub(super) fn contact(
        self,
        grain: Particle,
        radius: f64,
    ) -> Result<Option<ContactGeometry>, Error> {
        let (rho, radial) = radial(grain.position - self.center)?;
        let distance = self.radius - rho;
        let overlap = radius - distance.abs();
        if overlap <= 0. {
            return Ok(None);
        }
        // The direction of the spring is prescribed. The arm always
        // reaches the projected surface, even after a grain crosses it.
        Ok(Some(ContactGeometry {
            normal: if self.outward { radial } else { -radial },
            overlap,
            relative: grain.velocity - self.velocity,
            arm: radial * distance,
            surface_rotation: Vec3::Z.cross(radial) * (self.radius * self.spin),
        }))
    }
}

impl Cone {
    pub(super) fn translated(mut self, dt: f64) -> Self {
        let delta = dt * self.velocity;
        self.tip += delta;
        self.hmin += delta.z;
        self.hmax += delta.z;
        self
    }

    pub(super) fn valid(self) -> bool {
        self.tip.is_finite()
            && self.velocity.is_finite()
            && self.slope.is_finite()
            && self.slope != 0.
            && self.hmin.is_finite()
            && self.hmax.is_finite()
            && self.hmin < self.hmax
    }

    // Chrono always routes cones through its frictionless branch. Keep
    // the same projection and clipping when using a material wall law.
    pub(super) fn force(
        self,
        grain: Particle,
        radius: f64,
        mass: f64,
        law: Option<Effective>,
        coefficients: [f64; 2],
        adhesion: f64,
    ) -> Result<Vec3, Error> {
        if grain.position.z <= self.hmin || grain.position.z >= self.hmax {
            return Ok(Vec3::ZERO);
        }
        let offset = grain.position - self.tip;
        let (rho, radial) = radial(offset)?;
        // Project in the radial/Z plane. Computing the unit normal
        // directly avoids dividing by zero on the generator itself.
        let length = crate::math::hypot(self.slope, 1.);
        let sine = self.slope / length;
        // Subtract the generator height before normalization. Exactly
        // coincident centers must take the same side for every slope.
        // Fall back to scaled terms if the unscaled height overflows.
        let height_difference = offset.z - rho * self.slope;
        let gap = if height_difference.is_finite() {
            height_difference / length
        } else {
            offset.z / length - rho * sine
        };
        if !gap.is_finite() {
            return Err(Error::NonFinite);
        }
        let overlap = radius - gap.abs();
        if overlap <= 0. {
            return Ok(Vec3::ZERO);
        }
        let up = Vec3::Z / length - radial * sine;
        let normal = if gap < 0. { -up } else { up };
        let speed = (grain.velocity - self.velocity).dot(normal);
        // Apply normal_sign only to the spring. Flip the input velocity
        // as well as the response so the damper still opposes motion.
        let sign = if self.outward { -1. } else { 1. };
        let load = if let Some(law) = law {
            sign * law.response(radius, mass, overlap, sign * speed, 0.)?.0
        } else {
            let [stiffness, damping] = coefficients;
            (overlap / radius).sqrt() * (sign * stiffness * overlap - damping * mass * speed)
        };
        Ok(normal * (load - adhesion))
    }
}

impl Dem {
    /// Add a cylinder. IDs start at zero independently for each shape.
    /// Planes, cylinders and cones share a limit of 64 boundaries.
    pub fn add_cylinder(&mut self, cylinder: Cylinder) -> Option<usize> {
        if self.boundary_count() >= MAX_BOUNDARIES
            || !cylinder.center.is_finite()
            || !cylinder.radius.is_finite()
            || cylinder.radius <= 0.
            || !cylinder.velocity.is_finite()
            || !cylinder.spin.is_finite()
        {
            return None;
        }
        let id = self.cylinders.len();
        self.cylinders.push(cylinder);
        self.cylinder_forces.push(Vec3::ZERO);
        self.register_boundary(super::BoundaryKind::Cylinder(id));
        Some(id)
    }

    /// Cylinder geometry in insertion order.
    pub fn cylinders(&self) -> &[Cylinder] {
        &self.cylinders
    }

    /// Forces on the cylinders during the last accepted step (N).
    pub fn cylinder_forces(&self) -> &[Vec3] {
        &self.cylinder_forces
    }

    /// Add a cone within the shared 64-boundary limit. Returns its
    /// stable index, or None for invalid geometry or motion.
    pub fn add_cone(&mut self, cone: Cone) -> Option<usize> {
        if self.boundary_count() >= MAX_BOUNDARIES || !cone.valid() {
            return None;
        }
        let id = self.cones.len();
        self.cones.push(cone);
        self.cone_forces.push(Vec3::ZERO);
        self.register_boundary(super::BoundaryKind::Cone(id));
        Some(id)
    }

    /// Cone geometry in insertion order.
    pub fn cones(&self) -> &[Cone] {
        &self.cones
    }

    /// Forces on the cones during the last accepted step (N).
    pub fn cone_forces(&self) -> &[Vec3] {
        &self.cone_forces
    }
}
