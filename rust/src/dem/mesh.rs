//! Prescribed rigid triangle families from ChSystemDemMesh::ApplyMeshMotion.
use super::{
    ContactGeometry, Dem, Error, Particle, Vec3, MAX_BOUNDARIES, MAX_MESH_FACES, MAX_MESH_VERTICES,
};
use crate::{
    math::Frame,
    surface::{ConnectedAsset, TriangleMesh},
};
use std::sync::Arc;

/// A prescribed boundary with indexed triangles in local coordinates.
/// The frame and the two world-space rates are independent inputs. Call
/// [Dem::set_mesh_motion] when the boundary changes pose.
#[derive(Clone, Debug)]
pub struct Mesh {
    pub surface: Arc<TriangleMesh>,
    /// Positive mass in kg, used for reduced-mass contact damping.
    pub mass: f64,
    pub frame: Frame,
    /// World velocity of the frame origin (m/s).
    pub velocity: Vec3,
    /// Angular velocity about the frame origin (rad/s).
    pub angular_velocity: Vec3,
}

/// `UseMeshNormals(true)`: the surface of an asset with the winding of each
/// face corrected by its vertex normals, as `SetMeshes` does it: when the
/// normal of the first corner points against the right-hand normal of the
/// face, the last two corners swap. Without this call a mesh keeps its
/// winding, the default of the C++. None when a face has no normal for its
/// first corner, where the C++ throws.
pub fn orient_by_normals(asset: &ConnectedAsset) -> Option<TriangleMesh> {
    let vertices = asset.mesh.vertices();
    let mut faces = asset.mesh.faces().to_vec();
    if asset.normal_indices.len() != faces.len() {
        return None;
    }
    for (face, ids) in faces.iter_mut().zip(&asset.normal_indices) {
        let normal = *asset.normals.get(ids[0]?)?;
        let [a, b, c] = face.map(|i| vertices[i]);
        if (b - a).cross(c - a).dot(normal) < 0. {
            face.swap(1, 2);
        }
    }
    TriangleMesh::new(vertices.to_vec(), faces).ok()
}

fn motion(mut frame: Frame, velocity: Vec3, spin: Vec3) -> Option<Frame> {
    let norm = frame.rotation.norm();
    if !frame.position.is_finite()
        || !norm.is_finite()
        || norm < f64::MIN_POSITIVE
        || !velocity.is_finite()
        || !spin.is_finite()
    {
        return None;
    }
    // Do not perturb a stored unit quaternion when restoring a checkpoint.
    if (norm - 1.).abs() > 1e-14 {
        frame.rotation = frame.rotation.normalized();
    }
    Some(frame)
}

/// Instantaneous sphere-triangle overlap. Both vectors use world coordinates.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MeshContact {
    /// Zero-based triangle index in this mesh.
    pub face: usize,
    /// Point on the triangle, including its edges and vertices.
    pub point: Vec3,
    /// Face normal for an interior witness, radial direction at the edges.
    pub normal: Vec3,
    /// Positive penetration using Chrono's signed face distance.
    pub overlap: f64,
}

impl Dem {
    /// Query contacts before the next step without advancing shear history.
    /// In contrast, [Self::mesh_forces] are from the last completed step.
    /// Multiple faces of the same family may overlap a grain simultaneously.
    pub fn mesh_contacts(&self, particle: usize, mesh: usize) -> Option<Vec<MeshContact>> {
        let grain = *self.particles.get(particle)?;
        let boundary = self.meshes.get(mesh)?;
        let mut hits = Vec::new();
        boundary
            .contacts(
                &self.mesh_normals[mesh],
                grain,
                self.radius,
                |face, geometry, witness| {
                    let point = boundary.frame.position + witness;
                    if !point.is_finite()
                        || !geometry.overlap.is_finite()
                        || !geometry.normal.is_finite()
                    {
                        return Err(Error::NonFinite);
                    }
                    hits.push(MeshContact {
                        face,
                        point,
                        normal: geometry.normal,
                        overlap: geometry.overlap,
                    });
                    Ok(())
                },
            )
            .ok()?;
        Some(hits)
    }

    /// Add a prescribed mesh and return its zero-based mesh ID. All meshes
    /// together may have up to 12,288 vertices and 4,096 triangle faces.
    pub fn add_mesh(&mut self, mut mesh: Mesh) -> Option<usize> {
        if self.boundary_count() >= MAX_BOUNDARIES || !mesh.mass.is_finite() || mesh.mass <= 0. {
            return None;
        }
        let mut nv = 0;
        let mut nf = 0;
        for m in self.meshes.iter().chain([&mesh]) {
            nv += m.surface.vertices().len();
            nf += m.surface.faces().len();
            if nv > MAX_MESH_VERTICES || nf > MAX_MESH_FACES {
                return None;
            }
        }
        mesh.frame = motion(mesh.frame, mesh.velocity, mesh.angular_velocity)?;
        let id = self.meshes.len();
        self.mesh_normals.push(mesh.surface.face_normals().into());
        self.meshes.push(mesh);
        self.mesh_forces.push(Vec3::ZERO);
        self.mesh_torques.push(Vec3::ZERO);
        Some(id)
    }

    /// Set the absolute pose and rates for subsequent steps, keeping the
    /// last reactions and active springs. Rejected updates leave all fields intact.
    pub fn set_mesh_motion(
        &mut self,
        id: usize,
        frame: Frame,
        velocity: Vec3,
        angular_velocity: Vec3,
    ) -> bool {
        let Some(mesh) = self.meshes.get_mut(id) else {
            return false;
        };
        let Some(frame) = motion(frame, velocity, angular_velocity) else {
            return false;
        };
        mesh.frame = frame;
        mesh.velocity = velocity;
        mesh.angular_velocity = angular_velocity;
        true
    }

    pub fn meshes(&self) -> &[Mesh] {
        &self.meshes
    }

    /// Last total force on each mesh (N).
    pub fn mesh_forces(&self) -> &[Vec3] {
        &self.mesh_forces
    }

    /// Last total moment about each mesh origin (N·m).
    pub fn mesh_torques(&self) -> &[Vec3] {
        &self.mesh_torques
    }
}

// ChDemCollision.cuh::snap_to_face. The edge regions are inclusive.
// Only a point strictly within the triangle uses the signed face height.
fn boundary_point(a: Vec3, b: Vec3, c: Vec3, p: Vec3) -> Result<Option<Vec3>, Error> {
    let ab = b - a;
    let ac = c - a;
    // The determinants below scale with the fourth power of length.
    // Cancel common factors to keep small and large triangles in range.
    let extent = |v: Vec3| v.x.abs().max(v.y.abs()).max(v.z.abs());
    let edge_size = extent(ab).max(extent(ac));
    let point_size = edge_size.max(extent(p - a));
    let u = ab / edge_size;
    let v = ac / edge_size;
    let [pa, pb, pc] = [a, b, c].map(|point| (p - point) / point_size);
    let d1 = u.dot(pa);
    let d2 = v.dot(pa);
    let d3 = u.dot(pb);
    let d4 = v.dot(pb);
    let d5 = u.dot(pc);
    let d6 = v.dot(pc);
    let vc = d1 * d4 - d3 * d2;
    let vb = d5 * d2 - d1 * d6;
    let va = d3 * d6 - d5 * d4;
    if ![va, vb, vc].into_iter().all(f64::is_finite) {
        return Err(Error::NonFinite);
    }
    // Keep the position of a collinear point exact even when the ratio
    // along an edge is inexact. Scale the direction to bound its squared norm.
    let edge_point = |origin: Vec3, edge: Vec3| {
        let e = edge / extent(edge);
        p - e.cross((p - origin).cross(e)) / e.norm_squared()
    };
    let point = if d1 <= 0. && d2 <= 0. {
        a
    } else if d3 >= 0. && d4 <= d3 {
        b
    } else if vc <= 0. && d1 >= 0. && d3 <= 0. {
        edge_point(a, ab)
    } else if d6 >= 0. && d5 <= d6 {
        c
    } else if vb <= 0. && d2 >= 0. && d6 <= 0. {
        edge_point(a, ac)
    } else if va <= 0. && d4 >= d3 && d5 >= d6 {
        edge_point(b, c - b)
    } else {
        return Ok(None);
    };
    Ok(Some(point))
}

impl Mesh {
    /// Visit every intersecting face in index order. Neighboring faces
    /// can both contribute at a shared edge, as in ChDemSMCtrimesh.cu.
    pub(super) fn contacts(
        &self,
        normals: &[Vec3],
        grain: Particle,
        radius: f64,
        mut visit: impl FnMut(usize, ContactGeometry, Vec3) -> Result<(), Error>,
    ) -> Result<(), Error> {
        let p = self.frame.inverse_transform_point(grain.position);
        if !p.is_finite() {
            return Err(Error::NonFinite);
        }
        let vertices = self.surface.vertices();
        for (id, (&indices, &face)) in self.surface.faces().iter().zip(normals).enumerate() {
            let [a, b, c] = indices.map(|i| vertices[i]);
            let outside = |x: f64, u: f64, v: f64, w: f64| {
                x < u.min(v).min(w) - radius || x > u.max(v).max(w) + radius
            };
            if outside(p.x, a.x, b.x, c.x)
                || outside(p.y, a.y, b.y, c.y)
                || outside(p.z, a.z, b.z, c.z)
            {
                continue;
            }
            let h = (p - a).dot(face);
            if !h.is_finite() {
                return Err(Error::NonFinite);
            }
            if h.abs() >= radius {
                continue;
            }
            let projection = p - face * h;
            let (point, local_normal, overlap) =
                if let Some(q) = boundary_point(a, b, c, projection)? {
                    let offset = p - q;
                    let distance = offset.norm();
                    if !distance.is_finite() {
                        return Err(Error::NonFinite);
                    }
                    if distance >= radius {
                        continue;
                    }
                    let normal = if distance == 0. {
                        face
                    } else {
                        offset / distance
                    };
                    (q, normal, radius - distance)
                } else {
                    (projection, face, radius - h)
                };
            let normal = self.frame.rotation.rotate(local_normal);
            let witness = self.frame.rotation.rotate(point);
            let half_depth = overlap * 0.5;
            let surface_speed =
                self.velocity + self.angular_velocity.cross(witness - normal * half_depth);
            visit(
                id,
                ContactGeometry {
                    normal,
                    overlap,
                    relative: grain.velocity - surface_speed,
                    arm: -normal * (radius - half_depth),
                    surface_rotation: Vec3::ZERO,
                },
                witness,
            )?;
        }
        Ok(())
    }
}
