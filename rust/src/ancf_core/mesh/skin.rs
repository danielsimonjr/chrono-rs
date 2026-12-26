//! Contact of the skin of a mesh with itself: `ChContactSurfaceMesh` in a `ChSystemSMC` with Bullet collision, where
//! the triangles of one surface collide unless `DisableSelfCollisions` is called.
use super::{ContactMaterial, Error, MeshNode};
use crate::{
    fea::contact::triangle_plane_uv,
    geometry::CollisionMesh,
    math::Vec3,
    physics::smc::{surface_force, Smc},
};

/// The triangles of a surface and their contacts at the start of the present step.
#[derive(Clone, Debug)]
pub(super) struct Skin {
    faces: Vec<[usize; 3]>,
    /// `ChCollisionModel::GetEnvelope` and the radius of the sphere swept over each triangle, m.
    envelope: f64,
    radius: f64,
    material: ContactMaterial,
    smc: Smc,
    /// Face, world point (m) and force (N) of each side of each contact.
    loads: Vec<(usize, Vec3, Vec3)>,
}

fn weights(corners: [Vec3; 3], point: Vec3) -> [f64; 3] {
    let (s2, s3) = triangle_plane_uv(point, corners[0], corners[1], corners[2]);
    [1. - s2 - s3, s2, s3]
}

impl Skin {
    pub(super) fn new(
        nodes: &[MeshNode],
        faces: &[[usize; 3]],
        [envelope, radius]: [f64; 2],
        material: ContactMaterial,
        smc: Smc,
    ) -> Result<Self, Error> {
        let length = |x: f64| x >= 0. && (x as f32).is_finite();
        let ok = !faces.is_empty()
            && faces.len() <= CollisionMesh::MAX_ELEMENTS
            && faces.iter().flatten().all(|&n| n < nodes.len())
            && length(envelope)
            && length(radius)
            && material.valid()
            && smc.valid();
        if !ok {
            return Err(Error::InvalidInput);
        }
        Ok(Self {
            faces: faces.to_vec(),
            envelope: f64::from(envelope as f32),
            radius,
            material,
            smc,
            loads: Vec::new(),
        })
    }

    pub(super) fn contacts(&self) -> usize {
        self.loads.len() / 2
    }

    /// `ComputeCollisions` for a step of `dt` s: the forces of the contacts at the present positions and velocities,
    /// which stay for the whole step. Triangles that share a node do not collide.
    pub(super) fn detect(&mut self, nodes: &[MeshNode], dt: f64) -> Result<(), Error> {
        self.loads.clear();
        let points = nodes.iter().map(MeshNode::position).collect();
        let surface =
            CollisionMesh::from_nodes(points, self.faces.clone()).ok_or(Error::InvalidInput)?;
        let hits = surface
            .indexed_xyz_contacts(None, [self.envelope; 2], [self.radius; 2], None)
            .ok_or(Error::NumericalFailure)?;
        // ChContactTriangleXYZ::GetContactableMass is 1 kg.
        let side = self.material.surface(1.);
        for ([a, b], mut hit) in hits {
            hit.point_a = hit.point_a - hit.normal * self.envelope;
            hit.point_b = hit.point_b + hit.normal * self.envelope;
            hit.depth += self.envelope + self.envelope;
            // ChContactContainerSMC::AddContact drops separated pairs.
            if hit.depth >= 0. {
                continue;
            }
            let speed = |face: usize, point: Vec3| {
                let ids = self.faces[face];
                let w = weights(ids.map(|n| nodes[n].position()), point);
                (0..3).fold(Vec3::ZERO, |sum, i| sum + nodes[ids[i]].velocity() * w[i])
            };
            let relative = speed(b, hit.point_b) - speed(a, hit.point_a);
            let force = surface_force(self.smc, &side, &side, hit, relative, dt)
                .filter(|f| f.is_finite())
                .ok_or(Error::NumericalFailure)?;
            self.loads.push((a, hit.point_a, -force));
            self.loads.push((b, hit.point_b, force));
        }
        Ok(())
    }

    /// `ContactForceLoadResidual_F`: node and force (N) of each corner, with the weights of the contact points on the
    /// triangles at the present positions.
    pub(super) fn forces<'a>(
        &'a self,
        nodes: &'a [MeshNode],
    ) -> impl Iterator<Item = (usize, Vec3)> + 'a {
        self.loads.iter().flat_map(|&(face, point, force)| {
            let ids = self.faces[face];
            let w = weights(ids.map(|n| nodes[n].position()), point);
            (0..3).map(move |i| (ids[i], force * w[i]))
        })
    }
}
