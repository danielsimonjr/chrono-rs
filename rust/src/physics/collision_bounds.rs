//! Fresh ChCollisionModel and ChCollisionSystemBullet bounding boxes.
use super::{Error, System};
use crate::geometry::{Aabb, Primitive};
use crate::math::{Frame, Vec3};

impl System {
    /// `ChPhysicsItem::GetCenter` of body `id`: the midpoint (m, world axes) of its world bounds of
    /// [Self::model_bounds], as the C++ takes the middle of GetTotalAABB. None for a body without collision geometry
    /// or with collision off.
    pub fn model_center(&self, id: usize) -> Result<Option<Vec3>, Error> {
        Ok(self.model_bounds(id, false)?.map(|b| (b.min + b.max) * 0.5))
    }

    /// Local REF bounds include every authored mesh vertex and the mesh sweep,
    /// without the NSC envelope. World bounds reflect a newly populated Bullet model at the
    /// current REF pose, including mesh sweep and any active NSC envelope.
    /// A valid body without collision geometry, or with [super::Body::collide] off, returns None.
    pub fn model_bounds(&self, id: usize, local: bool) -> Result<Option<Aabb>, Error> {
        let body = self.body(id).ok_or(Error::InvalidBody)?;
        body.validate()?;
        if !body.collide {
            return Ok(None);
        }
        let env = body.active_envelope(self.nsc().is_some()) as f32;
        let bounds = if let Some(shapes) = &body.shapes {
            if local {
                shapes.model().bounding_box(true)
            } else {
                shapes
                    .bounds(body.collision_frame(), f64::from(env))
                    .ok_or(Error::InvalidBody)?
            }
        } else if let Some(mesh) = &body.mesh {
            if local {
                let mut b = Aabb::default();
                for &point in mesh.vertices() {
                    b.include(point);
                }
                b.with_mesh_sweep(body.mesh_sweep_radius)
            } else {
                mesh.scalar_proxy_bounds(body.collision_frame(), env, body.mesh_sweep_radius as f32)
                    .ok_or(Error::InvalidBody)?
            }
        } else if let Some((shape, frame)) = body.primitive() {
            if local {
                match shape {
                    Primitive::Sphere(s) => s.bounds(),
                    Primitive::Cuboid(b) => b.bounds(),
                    Primitive::Capsule(c) => c.bounds(Frame::IDENTITY),
                    Primitive::Cylinder(c) => c.bounds(Frame::IDENTITY),
                }
            } else {
                // As in ChCollisionModelBullet::Populate, expand dimensions
                // before narrowing. Safe margins are an internal subdivision.
                let margin = body.scalar_margin() as f32 + env;
                shape
                    .expanded(f64::from(env))
                    .and_then(|s| s.scalar_proxy_bounds(frame, 0., margin))
                    .ok_or(Error::InvalidBody)?
            }
        } else {
            return Ok(None);
        };
        if !bounds.min.is_finite() || !bounds.max.is_finite() || bounds.is_inverted() {
            return Err(Error::InvalidBody);
        }
        Ok(Some(bounds))
    }

    /// Union of fresh world model bounds regardless of family or fixed state.
    /// This does not include historical broadphase expansion after motion.
    /// The empty collision system yields the origin as in cbtDbvtBroadphase.
    pub fn collision_bounds(&self) -> Result<Aabb, Error> {
        let mut world = Aabb::default();
        let mut remaining = 1usize << 24;
        for (id, b) in self.bodies().iter().enumerate() {
            let cost = crate::broadphase::MeshTree::order_faces(b).max(1);
            remaining = remaining.checked_sub(cost).ok_or(Error::InvalidBody)?;
            if let Some(bounds) = self.model_bounds(id, false)? {
                world = world.union(bounds);
            }
        }
        if world.is_inverted() {
            world.include(Vec3::ZERO);
        }
        Ok(world)
    }
}
