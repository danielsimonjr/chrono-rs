use super::{Dem, Vec3, MAX_BOUNDARIES};

/// An infinite, one-sided boundary with prescribed motion. The allowed
/// half-space lies in the direction of the inward normal.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Plane {
    /// A point on the plane and the origin of its spin axis (m).
    pub position: Vec3,
    /// Inward normal, normalized by [Dem::add_plane].
    pub normal: Vec3,
    /// Constant translation of the origin (m/s).
    pub velocity: Vec3,
    /// Right-handed angular speed about the inward normal (rad/s).
    pub spin: f64,
}

impl Dem {
    /// Add a plane independent of the six box faces. Returns its stable
    /// index, or None for invalid geometry, motion or more than 64 total boundaries.
    pub fn add_plane(&mut self, mut plane: Plane) -> Option<usize> {
        let id = self.planes.len();
        if self.boundary_count() >= MAX_BOUNDARIES
            || !plane.position.is_finite()
            || !plane.normal.is_finite()
            || plane.normal.norm() < f64::MIN_POSITIVE
            || !plane.velocity.is_finite()
            || !plane.spin.is_finite()
        {
            return None;
        }
        plane.normal = plane.normal.normalized();
        self.planes.push(plane);
        self.plane_forces.push(Vec3::ZERO);
        self.register_boundary(super::BoundaryKind::Plane(id));
        Some(id)
    }

    /// Current plane geometry. Each accepted step translates the planes
    /// after evaluating contacts at their starting positions.
    pub fn planes(&self) -> &[Plane] {
        &self.planes
    }

    /// Total forces exerted by grains on each plane in the last accepted
    /// step (N), in insertion order. Newly added planes start unloaded.
    pub fn plane_forces(&self) -> &[Vec3] {
        &self.plane_forces
    }
}
