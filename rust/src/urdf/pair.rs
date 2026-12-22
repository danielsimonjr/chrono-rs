//! Narrow-phase queries for selected pairs of URDF colliders.
use super::{Result, Robot, Shape};
use crate::{
    geometry::{
        Aabb, CollisionMesh, Contact, Cuboid, Cylinder, MeshContactOptions, Primitive, Sphere,
    },
    math::{Frame, Vec3},
};
use std::collections::{btree_map::Entry, BTreeMap};

fn primitive(shape: &Shape) -> Result<Primitive> {
    match *shape {
        Shape::Sphere { radius } => Sphere::new(radius).map(Primitive::Sphere),
        Shape::Box { size } => Cuboid::new(size).map(Primitive::Cuboid),
        Shape::Cylinder { radius, length } => {
            Cylinder::new(radius, length).map(Primitive::Cylinder)
        }
        Shape::Mesh { .. } | Shape::Unsupported => {
            return Err("URDF pair contacts require primitive shapes".into());
        }
    }
    .ok_or_else(|| "invalid URDF collision dimensions".into())
}

fn contacts(a: &Shape, fa: Frame, b: &Shape, fb: Frame) -> Result<Vec<Contact>> {
    let mut hits = Vec::new();
    let (first, second) = (primitive(a)?, primitive(b)?);
    // Self-contact visits user-selected link pairs without a rigid-body
    // sweep. Cull distant shapes before running a convex query.
    if first.bounds(fa).overlaps(second.bounds(fb)) {
        first.contacts(fa, second, fb, 0., &mut |contact| hits.push(contact));
    }
    Ok(hits)
}

type ColliderId = (usize, usize); // (link, collider in link)

fn reversed(mut hits: Vec<Contact>) -> Vec<Contact> {
    for hit in &mut hits {
        std::mem::swap(&mut hit.point_a, &mut hit.point_b);
        hit.normal = -hit.normal;
    }
    hits
}

#[derive(Clone, Copy)]
struct Surface<'a> {
    mesh: &'a CollisionMesh,
    frame: Frame,
    bounds: Aabb,
}

impl<'a> Surface<'a> {
    fn new(mesh: &'a CollisionMesh, frame: Frame) -> Result<Self> {
        let bounds = mesh
            .bounds(frame)
            .ok_or("invalid self-contact mesh bounds")?;
        Ok(Self {
            mesh,
            frame,
            bounds,
        })
    }

    fn swept_bounds(self, radius: f64) -> Result<Aabb> {
        let bounds = self.bounds.inflate(Vec3::new(radius, radius, radius));
        if !bounds.min.is_finite() || !bounds.max.is_finite() {
            return Err("invalid swept mesh bounds".into());
        }
        Ok(bounds)
    }
}

/// One budget per self-load evaluation, including pairs culled by bounds.
/// A mesh's current vertex samples are compared during asset lookup.
pub(super) struct Query<'a> {
    robot: &'a Robot,
    remaining: usize,
    meshes: BTreeMap<ColliderId, Surface<'a>>,
}

impl<'a> Query<'a> {
    pub(super) fn new(robot: &'a Robot) -> Self {
        Self {
            robot,
            remaining: 1 << 24,
            meshes: BTreeMap::new(),
        }
    }

    fn charge(&mut self, count: usize) -> Result<()> {
        self.remaining = self
            .remaining
            .checked_sub(count)
            .ok_or("self-contact mesh work limit exceeded")?;
        Ok(())
    }

    fn surface(&mut self, id: ColliderId, frame: Frame) -> Result<Surface<'a>> {
        let mesh_shape = &self.robot.links[id.0].collisions[id.1].shape;
        let Shape::Mesh { vertices, .. } = mesh_shape else {
            return Err("expected collision mesh".into());
        };
        if vertices.is_empty() || vertices.len() > CollisionMesh::MAX_ELEMENTS {
            return Err("self-contact requires an attached mesh within collision limits".into());
        }
        self.charge(vertices.len())?;
        // The robot is immutable for this query. Validate the filename,
        // scale and sample list just once per mesh collider. Computing the
        // bounds transforms every vertex, so reuse them at the same pose.
        let surface = match self.meshes.entry(id) {
            Entry::Occupied(entry) => entry.into_mut(),
            Entry::Vacant(entry) => {
                let mesh = self
                    .robot
                    .collision_mesh(mesh_shape)
                    .ok_or("self-contact mesh is unavailable, stale or exceeds collision limits")?;
                entry.insert(Surface::new(mesh, frame)?)
            }
        };
        if surface.frame != frame {
            *surface = Surface::new(surface.mesh, frame)?;
        }
        Ok(*surface)
    }

    fn mesh_pair(
        &mut self,
        first: ColliderId,
        fa: Frame,
        second: ColliderId,
        fb: Frame,
    ) -> Result<Vec<Contact>> {
        let ra = self
            .robot
            .mesh_sweep_radius(first.0)
            .ok_or("invalid link index")?;
        let rb = self
            .robot
            .mesh_sweep_radius(second.0)
            .ok_or("invalid link index")?;
        if ra + rb == 0. || !(ra + rb).is_finite() {
            return Err(
                "mesh-mesh self-contact requires a positive finite total sweep radius".into(),
            );
        }
        let a = self.surface(first, fa)?;
        let b = self.surface(second, fb)?;
        if !a.swept_bounds(ra)?.overlaps(b.swept_bounds(rb)?) {
            return Ok(Vec::new());
        }
        a.mesh
            .mesh_contacts_with_budget(fa, b.mesh, fb, ra, rb, &mut self.remaining)
            .ok_or_else(|| {
                if self.remaining == 0 {
                    "self-contact mesh work limit exceeded".into()
                } else {
                    "self-contact mesh pair query failed".into()
                }
            })
    }

    pub(super) fn contacts(
        &mut self,
        first: ColliderId,
        fa: Frame,
        second: ColliderId,
        fb: Frame,
    ) -> Result<Vec<Contact>> {
        let a = &self.robot.links[first.0].collisions[first.1].shape;
        let b = &self.robot.links[second.0].collisions[second.1].shape;
        let (id, frame, other, pose, reverse) = match (a, b) {
            // The per-triangle manifold compares witnesses on the first
            // mesh. Keep that surface stable when the user reverses a pair.
            (Shape::Mesh { .. }, Shape::Mesh { .. }) if first > second => {
                return self.mesh_pair(second, fb, first, fa).map(reversed)
            }
            (Shape::Mesh { .. }, Shape::Mesh { .. }) => {
                return self.mesh_pair(first, fa, second, fb)
            }
            (Shape::Mesh { .. }, _) => (first, fa, b, fb, false),
            (_, Shape::Mesh { .. }) => (second, fb, a, fa, true),
            _ => return contacts(a, fa, b, fb),
        };
        let shape = primitive(other)?;
        let surface = self.surface(id, frame)?;
        let mesh = surface.mesh;
        self.charge(mesh.faces().len())?;

        // Offset the mesh surface, preserving the physical primitive
        // dimensions and using no speculative contact margin.
        let sweep = self
            .robot
            .mesh_sweep_radius(id.0)
            .ok_or("invalid link index")?;
        if let Primitive::Sphere(sphere) = shape {
            if !(sphere.radius() + sweep).is_finite() {
                return Err("invalid swept sphere contact distance".into());
            }
        }
        let bounds = surface.swept_bounds(sweep)?;
        let other_bounds = shape.bounds(pose);
        if !other_bounds.min.is_finite() || !other_bounds.max.is_finite() {
            return Err("invalid self-contact primitive bounds".into());
        }
        if !bounds.overlaps(other_bounds) {
            return Ok(Vec::new());
        }
        let options = MeshContactOptions {
            sweep,
            ..Default::default()
        };
        let hits = match shape {
            Primitive::Sphere(sphere) => {
                mesh.sphere_query(frame, pose.position, sphere.radius(), sweep, 0., None)
            }
            Primitive::Cuboid(cuboid) => mesh.box_query(frame, pose, cuboid, options),
            Primitive::Cylinder(cylinder) => mesh.cylinder_query(frame, pose, cylinder, options),
            Primitive::Capsule(_) => return Err("unsupported URDF collision primitive".into()),
        }
        .ok_or("self-contact mesh query failed")?;
        Ok(if reverse { reversed(hits) } else { hits })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::{Quat, Vec3};

    fn fixture() -> Robot {
        let mut robot = Robot::parse(
            r#"<robot name="query">
            <link name="plate">
              <collision><geometry><mesh filename="plate.obj"/></geometry></collision>
            </link>
            <link name="probe">
              <collision><geometry><sphere radius="1"/></geometry></collision>
              <collision><geometry><box size="2 2 2"/></geometry></collision>
              <collision><geometry><cylinder radius="1" length="2"/></geometry></collision>
            </link>
            <joint name="fixed" type="fixed"><parent link="plate"/><child link="probe"/></joint>
        </robot>"#,
        )
        .unwrap();
        let mesh = crate::surface::TriangleMesh::from_obj(
            "v -4 -4 0\nv 4 -4 0\nv 4 4 0\nv -4 4 0\nf 1 2 3 4",
        )
        .unwrap();
        robot.attach_mesh("plate.obj", &mesh).unwrap();
        robot
    }

    #[test]
    fn mesh_sweep_offsets_only_mesh_witness_on_both_sides() {
        let mut robot = fixture();
        robot.set_mesh_sweep_radius(0, 0.25).unwrap();
        let mut query = Query::new(&robot);
        let plate = Frame::IDENTITY;
        for normal in [Vec3::Z, -Vec3::Z] {
            let pose = Frame::new(1.125 * normal, Quat::IDENTITY);
            let hits = query.contacts((0, 0), plate, (1, 0), pose).unwrap();
            assert_eq!(hits.len(), 1);
            let hit = hits[0];
            assert_eq!(hit.normal, normal);
            assert_eq!(hit.point_a, 0.25 * normal);
            assert_eq!(hit.point_b, 0.125 * normal);
            assert_eq!(hit.depth, -0.125);
            assert_eq!(hit.effective_radius, 1.);
            let reversed = query.contacts((1, 0), pose, (0, 0), plate).unwrap();
            assert_eq!(reversed.len(), 1);
            assert_eq!(reversed[0].normal, -normal);
            assert_eq!(reversed[0].point_a, hit.point_b);
            assert_eq!(reversed[0].point_b, hit.point_a);
            assert_eq!(reversed[0].depth, hit.depth);
            let outside = Frame::new(1.375 * normal, Quat::IDENTITY);
            assert!(query
                .contacts((0, 0), plate, (1, 0), outside)
                .unwrap()
                .is_empty());
        }
    }

    #[test]
    fn box_contacts_follow_mesh_sweep_and_preserve_physical_box_face() {
        let mut robot = fixture();
        let plate = Frame::IDENTITY;
        for normal in [Vec3::Z, -Vec3::Z] {
            let pose = Frame::new(1.125 * normal, Quat::IDENTITY);
            robot.set_mesh_sweep_radius(0, 0.).unwrap();
            assert!(Query::new(&robot)
                .contacts((0, 0), plate, (1, 1), pose)
                .unwrap()
                .is_empty());
            robot.set_mesh_sweep_radius(0, 0.25).unwrap();
            let mut query = Query::new(&robot);
            let hits = query.contacts((0, 0), plate, (1, 1), pose).unwrap();
            let reverse = query.contacts((1, 1), pose, (0, 0), plate).unwrap();
            assert_eq!(hits.len(), 4);
            assert_eq!(reverse.len(), hits.len());
            for (hit, back) in hits.iter().zip(reverse) {
                assert_eq!(hit.normal, normal);
                assert_eq!(hit.depth, -0.125);
                assert_eq!(hit.point_a.dot(normal), 0.25);
                assert_eq!(hit.point_b.dot(normal), 0.125);
                assert_eq!(back.point_a, hit.point_b);
                assert_eq!(back.point_b, hit.point_a);
                assert_eq!(back.normal, -normal);
                assert_eq!(back.depth, hit.depth);
            }
            let outside = Frame::new(1.375 * normal, Quat::IDENTITY);
            assert!(query
                .contacts((0, 0), plate, (1, 1), outside)
                .unwrap()
                .is_empty());
        }
    }

    #[test]
    fn cylinder_sweep_preserves_cap_barrel_and_rim_witnesses() {
        let mut robot = fixture();
        robot.links[1].collisions[2].shape = Shape::Cylinder {
            radius: 1.,
            length: 1.,
        };
        let plate = Frame::new(
            Vec3::new(0.25, -0.5, 1.),
            Quat::from_axis_angle(Vec3::new(1., -2., 0.5), 0.68),
        );
        for side in [1., -1.] {
            let normal = plate.rotation.rotate(side * Vec3::Z);
            for (angle, count) in [(0_f64, 4), (std::f64::consts::FRAC_PI_2, 2), (0.45, 1)] {
                let extent = 0.5 * angle.cos() + angle.sin();
                let pose = |gap| {
                    Frame::new(
                        plate.position + (extent + gap) * normal,
                        plate.rotation * Quat::from_axis_angle(Vec3::Y, angle),
                    )
                };
                let cylinder = pose(0.125);
                robot.set_mesh_sweep_radius(0, 0.).unwrap();
                assert!(Query::new(&robot)
                    .contacts((0, 0), plate, (1, 2), cylinder)
                    .unwrap()
                    .is_empty());
                robot.set_mesh_sweep_radius(0, 0.25).unwrap();
                let mut query = Query::new(&robot);
                let hits = query.contacts((0, 0), plate, (1, 2), cylinder).unwrap();
                let reverse = query.contacts((1, 2), cylinder, (0, 0), plate).unwrap();
                assert_eq!(hits.len(), count, "{hits:?}");
                assert_eq!(reverse.len(), count);
                for (hit, back) in hits.iter().zip(reverse) {
                    assert!((hit.normal - normal).norm() < 1e-10);
                    assert!((hit.depth + 0.125).abs() < 1e-10);
                    assert!(((hit.point_a - plate.position).dot(normal) - 0.25).abs() < 1e-10);
                    assert!(((hit.point_b - cylinder.position).dot(normal) + extent).abs() < 1e-10);
                    assert_eq!(back.point_a, hit.point_b);
                    assert_eq!(back.point_b, hit.point_a);
                    assert_eq!(back.normal, -hit.normal);
                    assert_eq!(back.depth, hit.depth);
                }
                assert!(query
                    .contacts((0, 0), plate, (1, 2), pose(0.25))
                    .unwrap()
                    .is_empty());
            }
        }
    }

    #[test]
    fn invalid_swept_bounds_are_rejected_before_culling() {
        let mut robot = fixture();
        robot.set_mesh_sweep_radius(0, f64::MAX).unwrap();
        let plate = Frame::new(Vec3::Z * (f64::MAX / 2.), Quat::IDENTITY);
        for i in [0, 1, 2] {
            assert!(Query::new(&robot)
                .contacts((0, 0), plate, (1, i), Frame::IDENTITY)
                .is_err());
        }
    }

    #[test]
    fn a_moved_mesh_uses_its_new_bounds() {
        let robot = fixture();
        let mut query = Query::new(&robot);
        let pose = Frame::new(0.75 * Vec3::Z, Quat::IDENTITY);
        for (z, count) in [(5., 0), (0., 1), (0., 1), (-5., 0)] {
            let frame = Frame::new(z * Vec3::Z, Quat::IDENTITY);
            let hits = query.contacts((0, 0), frame, (1, 0), pose).unwrap();
            assert_eq!(hits.len(), count);
        }
    }

    #[test]
    fn mesh_contact_order_reverses_every_witness() {
        let robot = fixture();
        let mut query = Query::new(&robot);
        let origin = Frame::IDENTITY;
        let pose = Frame::new(0.75 * Vec3::Z, Quat::IDENTITY);
        for (i, count) in [1, 4, 4].into_iter().enumerate() {
            let forward = query.contacts((0, 0), origin, (1, i), pose).unwrap();
            let reverse = query.contacts((1, i), pose, (0, 0), origin).unwrap();
            assert_eq!(forward.len(), count);
            assert_eq!(reverse.len(), count);
            for (a, b) in forward.iter().zip(&reverse) {
                assert_eq!(a.normal, Vec3::Z);
                assert_eq!(a.normal, -b.normal);
                assert_eq!(a.point_a, b.point_b);
                assert_eq!(a.point_b, b.point_a);
                assert!((a.depth + 0.25).abs() < 1e-12);
                assert_eq!(b.depth, a.depth);
                assert_eq!(a.effective_radius, b.effective_radius);
            }
        }
    }

    #[test]
    fn bounds_cull_still_charges_each_pair_for_vertices_and_faces() {
        let robot = fixture();
        let far = Frame::new(10. * Vec3::Z, Quat::IDENTITY);
        let mut query = Query::new(&robot);
        query.remaining = 2 * (4 + 2) - 1;
        assert!(query
            .contacts((0, 0), Frame::IDENTITY, (1, 0), far)
            .unwrap()
            .is_empty());
        assert_eq!(query.remaining, 5);
        assert!(query
            .contacts((1, 1), far, (0, 0), Frame::IDENTITY)
            .is_err());
    }

    const SPHERE: Shape = Shape::Sphere { radius: 1. };
    const BOX: Shape = Shape::Box {
        size: Vec3::new(2., 2., 2.),
    };
    const CYL: Shape = Shape::Cylinder {
        radius: 1.,
        length: 4.,
    };

    #[test]
    fn pair_order_sets_witness_points_and_normals() {
        let shapes = [BOX, SPHERE, CYL];
        for a in &shapes {
            for b in &shapes {
                let hits = contacts(
                    a,
                    Frame::IDENTITY,
                    b,
                    Frame::new(Vec3::X * 1.75, Quat::IDENTITY),
                )
                .unwrap();
                assert!(!hits.is_empty(), "{a:?}, {b:?}");
                for hit in hits {
                    assert_eq!(hit.normal, Vec3::X);
                    assert_eq!(hit.point_a.x, 1.);
                    assert_eq!(hit.point_b.x, 0.75);
                    assert_eq!(hit.depth, -0.25);
                }
            }
        }
    }

    #[test]
    fn rotated_cylinder_and_box_contact_at_the_axial_tip() {
        let rotation = Quat::from_axis_angle(Vec3::Y, std::f64::consts::FRAC_PI_2);
        let tube = Frame::new(Vec3::ZERO, rotation);
        let block = Shape::Box {
            size: Vec3::new(2., 2., 1.),
        };
        let pose = Frame::new(Vec3::X * 2.25, rotation);
        let forward = contacts(&CYL, tube, &block, pose).unwrap();
        let reverse = contacts(&block, pose, &CYL, tube).unwrap();
        assert!(!forward.is_empty());
        assert_eq!(forward.len(), reverse.len());
        for (a, b) in forward.iter().zip(&reverse) {
            assert!((a.normal - Vec3::X).norm() < 1e-12);
            assert!((a.depth + 0.25).abs() < 1e-12);
            assert_eq!(a.point_a, b.point_b);
            assert_eq!(a.point_b, b.point_a);
            assert_eq!(a.normal, -b.normal);
        }
    }

    #[test]
    fn short_cylinder_preserves_both_the_rim_and_the_flat_caps() {
        let disk = Shape::Cylinder {
            radius: 3.,
            length: 1.,
        };
        for (axis, extent) in [(Vec3::X, 3.), (Vec3::Z, 0.5)] {
            let pose = |gap| Frame::new(axis * (extent + gap), Quat::IDENTITY);
            assert!(contacts(&disk, Frame::IDENTITY, &SPHERE, pose(1.))
                .unwrap()
                .is_empty());
            let hits = contacts(&disk, Frame::IDENTITY, &SPHERE, pose(0.75)).unwrap();
            assert_eq!(hits.len(), 1);
            assert_eq!(hits[0].depth, -0.25);
            assert_eq!(hits[0].point_a, axis * extent);
            assert_eq!(hits[0].normal, axis);
        }
    }

    #[test]
    fn rejects_invalid_and_unsupported_shapes_in_either_slot() {
        for shape in [
            Shape::Box { size: Vec3::X },
            Shape::Sphere { radius: -1. },
            Shape::Cylinder {
                radius: f64::NAN,
                length: 1.,
            },
            Shape::Cylinder {
                radius: 1.,
                length: 0.,
            },
            Shape::Unsupported,
            Shape::Mesh {
                filename: "part.stl".into(),
                scale: Vec3::new(1., 1., 1.),
                vertices: vec![Vec3::X],
            },
        ] {
            assert!(contacts(&shape, Frame::IDENTITY, &SPHERE, Frame::IDENTITY).is_err());
            assert!(contacts(&SPHERE, Frame::IDENTITY, &shape, Frame::IDENTITY).is_err());
        }
    }
}
