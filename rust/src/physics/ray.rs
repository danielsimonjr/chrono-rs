use super::{Error, System, Vec3};
use crate::geometry::{primitive_ray, ray::Segment, RayPrimitive};

/// Select one rigid body or all rigid bodies. The query group
/// must intersect the body's mask and the query mask must admit its family.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RayFilter {
    pub body: Option<usize>,
    pub group: u16,
    pub mask: u16,
}

impl Default for RayFilter {
    fn default() -> Self {
        Self {
            body: None,
            group: 1,
            mask: u16::MAX,
        }
    }
}

/// First segment entry into a rigid collision shape.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RayHit {
    pub body: usize,
    /// Fraction along the segment to the outer envelope, in [0, 1).
    pub fraction: f64,
    /// World point corrected inward by the collision envelope.
    pub point: Vec3,
    /// World unit normal of the intersected layer.
    pub normal: Vec3,
}

impl System {
    /// Closest segment hit, corresponding to ChCollisionSystem::RayHit.
    /// Scans the current body poses and filters, including fixed bodies.
    /// Equal fractions retain the first body, with
    /// compound tree traversal breaking ties within each mesh. The query does not modify contact caches.
    ///
    /// Returns Ok(None) for a miss, including a segment starting inside
    /// every intersected layer. An invalid body or unrepresentable pose is
    /// InvalidBody. Nonfinite or coincident scalar endpoints are InvalidEnvironment.
    pub fn ray_hit(
        &self,
        from: Vec3,
        to: Vec3,
        filter: RayFilter,
    ) -> Result<Option<RayHit>, Error> {
        let ray = Segment::new(from, to).ok_or(Error::InvalidEnvironment)?;
        if filter.body.is_some_and(|id| self.body(id).is_none()) {
            return Err(Error::InvalidBody);
        }
        let mut closest: Option<RayHit> = None;
        for (id, body) in self.bodies().iter().enumerate() {
            if filter.body.is_some_and(|target| target != id) {
                continue;
            }

            if body.family >= 16 {
                return Err(Error::InvalidBody);
            }
            if body.partners() & filter.group == 0 || filter.mask & (1 << body.family) == 0 {
                continue;
            }
            // The models of a ChSystemSMC have no envelope.
            let envelope = body.active_envelope(self.nsc().is_some());
            let hit = if let Some(shapes) = &body.shapes {
                shapes
                    .ray(&ray, body.collision_frame(), envelope)
                    .ok_or(Error::InvalidBody)?
            } else if let Some(mesh) = &body.mesh {
                ray.cast(
                    mesh,
                    body.collision_frame(),
                    body.mesh_sweep_radius,
                    envelope,
                )
                .map_err(|_| Error::InvalidBody)?
            } else {
                let shape = if let Some(c) = body.cuboid {
                    RayPrimitive::Box(c, body.mesh_box_margin)
                } else if let Some(c) = body.capsule {
                    RayPrimitive::Capsule(c)
                } else if let Some(c) = body.cylinder {
                    RayPrimitive::Cylinder(c, body.mesh_cylinder_margin)
                } else if body.radius > 0. {
                    RayPrimitive::Sphere(body.radius)
                } else {
                    continue;
                };
                primitive_ray(from, to, body.collision_frame(), shape, envelope)
                    .map_err(|_| Error::InvalidBody)?
            };
            let Some(hit) = hit else { continue };
            if closest.is_none_or(|old| hit.fraction < old.fraction) {
                closest = Some(RayHit {
                    body: id,
                    point: hit.point,
                    normal: hit.normal,
                    fraction: hit.fraction,
                });
            }
        }
        Ok(closest)
    }
}
