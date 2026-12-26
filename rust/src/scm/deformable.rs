//! Triangle surfaces that deform under the control of their owner, such as
//! the contact surface of a flexible tire (`ChContactSurfaceMesh` of
//! `ChContactTriangleXYZ` faces). The soil rays meet the faces, the contact
//! speed at a grid node interpolates the node velocities, and the soil force
//! is shared by the three nodes of the face with the same weights
//! (SCMLoader::ComputeInternalForces, `SCMTerrain::GetContactForceNode`).
//!
//! The grid does not move the nodes: the owner reads the forces and gives the
//! new state. Positions, velocities and forces are in the world frame, in SI
//! units.
use super::{Grid, Hit, Material, MAX_NODES, RAY_LENGTH};
use crate::fea::contact::triangle_plane_uv;
use crate::geometry::{ray::Segment, CollisionMesh};
use crate::math::{Frame, Vec3};
use crate::physics::{RayFilter, System};

/// A surface of a [Grid] and the soil forces of the last step.
#[derive(Clone, Debug)]
pub(super) struct Deformable {
    pub(super) mesh: CollisionMesh,
    // Radius of the swept sphere of the faces, in m.
    sweep: f64,
    pub(super) velocities: Vec<Vec3>,
    pub(super) material: Option<Material>,
    pub(super) forces: Vec<Option<Vec3>>,
}

impl Deformable {
    /// `ComputeUVfromP`: the corners of a face with the weight of each at the
    /// projection of `p` onto the plane of the face.
    pub(super) fn weights(&self, face: usize, p: Vec3) -> Option<[(usize, f64); 3]> {
        let f = *self.mesh.faces().get(face)?;
        let [a, b, c] = f.map(|i| self.mesh.vertices()[i]);
        let (u, v) = triangle_plane_uv(p, a, b, c);
        Some([(f[0], 1. - u - v), (f[1], u), (f[2], v)])
    }

    /// `ChContactTriangleXYZ::GetContactPointSpeed`.
    pub(super) fn speed(&self, weights: [(usize, f64); 3]) -> Vec3 {
        weights
            .iter()
            .fold(Vec3::ZERO, |v, &(i, s)| v + self.velocities[i] * s)
    }
}

impl Grid {
    // The ray of SCMLoader::ComputeInternalForces at a grid node, from below.
    fn ray(&self, index: usize) -> (Vec3, Vec3) {
        let scm = self.placement();
        let vertex = scm.transform_point(Vec3 {
            z: self.state.cells[index].level,
            ..self.point(index)
        });
        let axis = scm.rotation.rotate(Vec3::Z);
        let to = vertex + axis * self.test_height;
        (to - axis * RAY_LENGTH, to)
    }

    // Local height at a fraction of the ray, to order the hits of a node.
    fn raw_level(&self, index: usize, fraction: f64) -> f64 {
        let top = self.state.cells[index].level + self.test_height;
        top - RAY_LENGTH + fraction * RAY_LENGTH
    }

    /// The hits on the collision shapes of `sys`, with the scalar ray of
    /// [System::ray_hit] at every selected node.
    pub(super) fn system_hits(
        &self,
        sys: &System,
        hits: &mut [Option<Hit>],
        nearest: &mut [f64],
        selected: Option<&[bool]>,
    ) -> Option<()> {
        if sys.bodies().is_empty() {
            return Some(());
        }
        let scm = self.placement();
        for index in (0..hits.len()).filter(|&i| selected.is_none_or(|s| s[i])) {
            let (from, to) = self.ray(index);
            let Some(hit) = sys.ray_hit(from, to, RayFilter::default()).ok()? else {
                continue;
            };
            if self.colliders.contains_key(&hit.body) {
                nearest[index] = self.raw_level(index, hit.fraction);
                hits[index] = Some(Hit {
                    body: hit.body,
                    face: None,
                    level: scm.inverse_transform_point(hit.point).z,
                    patch: usize::MAX,
                });
            }
        }
        Some(())
    }

    /// The hits on the surfaces, with the ray of `cbtChTriangleShape`.
    pub(super) fn surface_hits(
        &self,
        hits: &mut [Option<Hit>],
        nearest: &mut [f64],
        selected: Option<&[bool]>,
        remaining: &mut usize,
    ) -> Option<()> {
        let scm = self.placement();
        for (id, s) in self.surfaces.iter().enumerate() {
            // The rays above the box of the surface, widened by the rounding
            // of its single precision.
            let bounds = s.mesh.bounds(self.local_pose(Frame::IDENTITY))?;
            let r = s.sweep + 1e-6 * (1. + bounds.min.norm().max(bounds.max.norm()));
            let pad = Vec3::new(r, r, r);
            let [xs, ys] = self.range(bounds.min - pad, bounds.max + pad)?;
            *remaining = remaining.checked_sub(xs.len().checked_mul(ys.len())?)?;
            for row in ys {
                for index in xs.clone().map(|x| row * self.columns + x) {
                    if selected.is_some_and(|s| !s[index]) {
                        continue;
                    }
                    let (from, to) = self.ray(index);
                    let ray = Segment::new(from, to)?;
                    let hit = ray.cast_face(&s.mesh, Frame::IDENTITY, s.sweep, 0.).ok()?;
                    let Some((face, hit)) = hit else { continue };
                    let raw = self.raw_level(index, hit.fraction);
                    if raw < nearest[index] {
                        nearest[index] = raw;
                        hits[index] = Some(Hit {
                            body: id,
                            face: Some(face),
                            level: scm.inverse_transform_point(hit.point).z,
                            patch: usize::MAX,
                        });
                    }
                }
            }
        }
        Some(())
    }

    /// Add a surface with its nodes at rest at the vertices of `mesh`, in
    /// world coordinates, and return its index. The soil rays meet the faces
    /// thickened by the nonnegative radius `sweep`, in m
    /// (`ChContactSurfaceMesh::AddFacesFromTriangleMesh`). The limits of
    /// [Grid::add_body] hold for the vertices and triangles of the bodies and
    /// surfaces together. `None`, with the grid unchanged, above a limit or
    /// for an invalid radius or material.
    pub fn add_surface(
        &mut self,
        mesh: CollisionMesh,
        sweep: f64,
        material: Option<Material>,
    ) -> Option<usize> {
        let vertices = self.vertices + mesh.vertices().len();
        let triangles = self.triangles + mesh.faces().len();
        if vertices > MAX_NODES
            || triangles > MAX_NODES
            || self.surfaces.len() >= MAX_NODES
            || !(0. ..=f64::from(f32::MAX)).contains(&sweep)
            || material.is_some_and(|m| !m.valid())
        {
            return None;
        }
        self.vertices = vertices;
        self.triangles = triangles;
        let n = mesh.vertices().len();
        self.surfaces.push(Deformable {
            mesh,
            sweep,
            velocities: vec![Vec3::ZERO; n],
            material,
            forces: vec![None; n],
        });
        Some(self.surfaces.len() - 1)
    }

    /// Set the shape of surface `k`, a mesh with the same faces, and the
    /// velocity of each node. False, with the grid unchanged, for no such
    /// surface, other faces, or velocities that are not finite or not one for
    /// each node.
    pub fn move_surface(&mut self, k: usize, mesh: CollisionMesh, velocities: &[Vec3]) -> bool {
        let Some(s) = self.surfaces.get_mut(k) else {
            return false;
        };
        let ok = mesh.faces() == s.mesh.faces()
            && mesh.vertices().len() == s.mesh.vertices().len()
            && velocities.len() == mesh.vertices().len()
            && velocities.iter().all(|v| v.is_finite());
        if ok {
            s.mesh = mesh;
            s.velocities.copy_from_slice(velocities);
        }
        ok
    }

    /// `SCMTerrain::GetContactForceNode`: the soil force on a node of surface
    /// `k` in the last step, in N. `None` for a node of no loaded face, where
    /// the C++ returns false and a zero force, and for no such node.
    pub fn surface_force(&self, k: usize, node: usize) -> Option<Vec3> {
        *self.surfaces.get(k)?.forces.get(node)?
    }

    /// Number of surfaces of [Self::add_surface].
    pub fn surface_count(&self) -> usize {
        self.surfaces.len()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::soil::Soil;

    fn plate(z: f64) -> CollisionMesh {
        let v = [(-0.12, -0.12), (0.12, -0.12), (0.12, 0.12), (-0.12, 0.12)];
        let v = v.map(|(x, y)| Vec3::new(x, y, z)).to_vec();
        CollisionMesh::from_nodes(v, vec![[0, 1, 2], [0, 2, 3]]).unwrap()
    }

    #[test]
    fn a_pressed_plate_shares_the_force_of_its_nodes() {
        let mut grid = Grid::new(Vec3::new(-0.2, -0.2, 0.), 9, 9, 0.05, Soil::default()).unwrap();
        let k = grid.add_surface(plate(0.1), 0., None).unwrap();
        assert_eq!(grid.surface_count(), 1);
        assert_eq!(grid.surface_force(k, 0), None);
        let down = [-Vec3::Z * 0.1; 4];
        assert!(grid.move_surface(k, plate(-0.02), &down));
        let law =
            &mut |soil: &Soil, dt: f64, hits: &[(crate::soil::Node, crate::soil::Contact)]| {
                hits.iter()
                    .map(|&(mut n, c)| n.step(soil, c, dt).ok().map(|s| (n, s)))
                    .collect()
            };
        let stats = grid.step_with(&mut [], 1e-3, law).unwrap();
        assert_eq!(stats.hits, 25);
        let forces: Vec<Vec3> = (0..4).map(|i| grid.surface_force(k, i).unwrap()).collect();
        let sum = forces.iter().fold(Vec3::ZERO, |a, &b| a + b);
        let pressure = grid.node(4, 4).unwrap().stress.pressure;
        assert!((sum.z - 25. * pressure * 0.05 * 0.05).abs() < 1e-9 * sum.z);
        assert!(forces.iter().all(|f| f.z > 0.));
        // Lifted, the plate carries nothing.
        assert!(grid.move_surface(k, plate(0.1), &down));
        grid.step_with(&mut [], 1e-3, law).unwrap();
        assert_eq!(grid.surface_force(k, 0), None);
    }

    #[test]
    fn invalid_states_keep_the_surface() {
        let mut grid = Grid::new(Vec3::ZERO, 2, 2, 1., Soil::default()).unwrap();
        let k = grid.add_surface(plate(0.1), 0., None).unwrap();
        let still = [Vec3::ZERO; 4];
        let mut bad = still;
        bad[1].x = f64::NAN;
        let v = plate(0.).vertices()[..3].to_vec();
        let other = CollisionMesh::from_nodes(v, vec![[0, 1, 2]]).unwrap();
        assert!(!grid.move_surface(k, plate(0.), &bad));
        assert!(!grid.move_surface(k, plate(0.), &still[..3]));
        assert!(!grid.move_surface(k, other, &still));
        assert!(!grid.move_surface(k + 1, plate(0.), &still));
        assert_eq!(grid.surfaces[k].mesh.vertices(), plate(0.1).vertices());
        let slick = Material {
            cohesion: -1.,
            friction_deg: 0.,
            janosi: 1.,
            area_ratio: 1.,
        };
        assert_eq!(grid.add_surface(plate(0.1), 0., Some(slick)), None);
        assert_eq!(grid.add_surface(plate(0.1), -1e-3, None), None);
        assert_eq!(grid.add_surface(plate(0.1), f64::NAN, None), None);
        assert_eq!(grid.surface_count(), 1);
        // A checkpoint holds no surfaces.
        assert!(grid
            .write(&mut crate::archive::Writer::new(*b"GRID"))
            .is_none());
    }
}
