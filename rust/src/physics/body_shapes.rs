//! The contact shapes of a body: `ChContactable::AddCollisionModel` with `ChCollisionModelBullet::Populate`.
use super::Body;
use crate::{
    collision::{shape::ShapeGeometry, CollisionModel},
    geometry::{shape_list::ShapeList, CollisionMesh},
    math::Frame,
};
use std::sync::Arc;

impl Body {
    /// Replace the contact shapes of the body by those of `model`, whose frames are poses in the REF frame. The body
    /// takes the envelope, the family and the mask of the model, and keeps its material and its mass properties.
    ///
    /// Every type that `Populate` handles is accepted: spheres, boxes, cylinders, capsules, cones, ellipsoids, barrels,
    /// rounded boxes and cylinders, points, segments with a radius, convex hulls, triangle meshes with a sweep radius,
    /// convex meshes without connectivity, and 2D paths. A path collides only with other paths and takes the envelope
    /// of the body, so a model holds either paths or other shapes. One sphere, box, cylinder, capsule or connected mesh
    /// at REF is the same body as with [Self::radius], [Self::cuboid], [Self::cylinder], [Self::capsule] or
    /// [Self::mesh]. Several shapes, a shape with a frame and a hull form one collision object of the scalar narrow
    /// phase, with a contact list for each pair of shapes. Such a body has no binary checkpoint, and the
    /// wireframes, the soil of [crate::scm], the contact queries of deformable surfaces and the rays of [crate::lidar],
    /// [crate::radar] and [crate::rays::Scene::from_system] refuse it. A mesh counts as the
    /// list of its faces, whatever its static and convex flags, as a connected mesh does in C++.
    ///
    /// False, with the body unchanged, for a model without shapes, another kind of shape, a path with a gap or out of
    /// the XY plane, a safe margin that fills a shape, or shapes with different materials (the body has one).
    ///
    /// As in C++ the safe margin of the last shape limits the distance at which the contacts of every shape are
    /// reported (ChCollisionModelBullet.cpp:112-262 sets it once for each shape).
    pub fn set_collision_model(&mut self, model: &CollisionModel) -> bool {
        self.try_collision_model(model, false).is_some()
    }

    /// The vehicle wrapper also supplies a material for every shape, in the system's contact method.
    pub(crate) fn set_vehicle_collision_model(&mut self, model: &CollisionModel) -> bool {
        self.try_collision_model(model, true).is_some()
    }

    fn try_collision_model(&mut self, model: &CollisionModel, per_shape: bool) -> Option<()> {
        let family = u8::try_from(model.family()).ok()?;
        if model.family_group() != 1i16.checked_shl(family.into())? {
            return None;
        }
        let mut body = self.snapshot();
        body.family = family;
        body.mask = model.family_mask() as u16;
        // The constants of a body are the double values of the single ones of a model.
        let widened = |value: f32, known: f64| {
            if value == known as f32 {
                known
            } else {
                value.into()
            }
        };
        body.collision_envelope = widened(model.envelope(), Self::NSC_ENVELOPE);
        body.radius = 0.;
        body.cuboid = None;
        body.capsule = None;
        body.cylinder = None;
        body.mesh = None;
        body.mesh_sweep_radius = 0.;
        body.mesh_box_margin = 0.;
        body.mesh_cylinder_margin = 0.;
        body.compound = None;
        body.shapes = None;
        let instances = model.shape_instances();
        let single = instances
            .first()
            .filter(|i| instances.len() == 1 && i.frame == Frame::IDENTITY)
            .map(|i| i.shape.geometry());
        match single {
            Some(ShapeGeometry::Sphere(Some(s))) => body.radius = s.radius(),
            Some(ShapeGeometry::Box(Some(b))) => body.cuboid = Some(*b),
            Some(ShapeGeometry::Cylinder(Some(c))) => body.cylinder = Some(*c),
            Some(ShapeGeometry::Capsule(Some(c))) => body.capsule = Some(*c),
            Some(ShapeGeometry::TriangleMesh {
                mesh: Some(mesh),
                radius,
                ..
            }) => {
                body.mesh = Some(CollisionMesh::new(mesh.clone())?);
                body.mesh_sweep_radius = *radius;
            }
            _ => {
                let list = ShapeList::new(model, per_shape)?;
                if list.has_paths() {
                    body.collision_envelope = 0.;
                }
                body.shapes = Some(Arc::new(list));
            }
        }
        if !body.set_safe_margin(widened(model.safe_margin(), Self::SAFE_MARGIN)) {
            return None;
        }
        body.validate().ok()?;
        *self = body;
        Some(())
    }

    /// The number of shapes that the collision object of the body has: 0 without contact geometry, the faces for a
    /// triangle mesh.
    pub fn collision_shape_count(&self) -> usize {
        crate::broadphase::MeshTree::order_faces(self)
    }
}
