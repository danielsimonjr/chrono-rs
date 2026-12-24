//! `ChLoadContactSurfaceMesh`: forces on the vertices of a contact mesh for
//! co-simulation. [`ContactMeshLoad::output_simple_mesh`] gives the mesh as
//! vertex arrays; another program computes forces on the vertices (in N) and
//! [`ContactMeshLoad::input_simple_forces`] applies them to the nodes: a
//! `ChLoadNodeXYZ` force on an xyz node, a `ChLoadNodeXYZRotForceAbs` force
//! (no torque) on an xyzrot node. The load holds its own copy of the surface.

use super::surface::{ContactSurface, SimpleMesh, SurfaceError, SurfaceKind};
use super::NodeKind;
use crate::math::Vec3;

/// `ChLoadContactSurfaceMesh`.
#[derive(Clone, Debug)]
pub struct ContactMeshLoad {
    mesh: ContactSurface,
    forces: Vec<(usize, Vec3)>,
    forces_rot: Vec<(usize, Vec3)>,
}

impl ContactMeshLoad {
    /// `ChLoadContactSurfaceMesh(contact_mesh)`: refuses a surface that is not
    /// a ChContactSurfaceMesh.
    pub fn new(mesh: ContactSurface) -> Result<Self, SurfaceError> {
        if mesh.kind() != SurfaceKind::Mesh {
            return Err(SurfaceError::Kind);
        }
        Ok(Self {
            mesh,
            forces: Vec::new(),
            forces_rot: Vec::new(),
        })
    }

    /// `SupportsCheckpoint`: true. The load is a value; a clone restores it.
    pub fn supports_checkpoint(&self) -> bool {
        true
    }

    /// `OutputSimpleMesh`: vertex positions and speeds and the triangles of
    /// the surface (the ownership flags of the surface output are left out
    /// by C++ and kept here).
    pub fn output_simple_mesh(&self) -> SimpleMesh {
        self.mesh.output_simple_mesh()
    }

    /// `InputSimpleForces`: replaces the forces with `forces[i]` on vertex
    /// `indices[i]` of [`Self::output_simple_mesh`]. A vertex of no xyz or
    /// xyzrot triangle is skipped, as C++ skips an index it does not find.
    /// Refuses lists of different lengths (a C++ assert) and non-finite
    /// forces, leaving the forces unchanged.
    pub fn input_simple_forces(
        &mut self,
        forces: &[Vec3],
        indices: &[i64],
    ) -> Result<(), SurfaceError> {
        if forces.len() != indices.len() {
            return Err(SurfaceError::Value);
        }
        if forces.iter().any(|f| !f.is_finite()) {
            return Err(SurfaceError::Value);
        }
        let (order, _) = self.mesh.vertex_order();
        let nodes = self.mesh.nodes();
        let node_of = |k: i64, kind: NodeKind| {
            let n = *order.get(usize::try_from(k).ok()?)?;
            (nodes[n].kind == kind).then_some(n)
        };
        let pick = |kind: NodeKind| -> Vec<(usize, Vec3)> {
            forces
                .iter()
                .zip(indices)
                .filter_map(|(&f, &k)| node_of(k, kind).map(|n| (n, f)))
                .collect()
        };
        self.forces = pick(NodeKind::Xyz);
        self.forces_rot = pick(NodeKind::XyzRot);
        Ok(())
    }

    /// `SetContactMesh`: also clears the forces.
    pub fn set_contact_mesh(&mut self, mesh: ContactSurface) -> Result<(), SurfaceError> {
        *self = Self::new(mesh)?;
        Ok(())
    }

    /// `GetContactMesh`.
    pub fn contact_mesh(&self) -> &ContactSurface {
        &self.mesh
    }

    /// `GetForces`: the `ChLoadNodeXYZ` forces, as (node table index, force).
    pub fn forces(&self) -> &[(usize, Vec3)] {
        &self.forces
    }

    /// The `ChLoadNodeXYZRotForceAbs` forces on xyzrot nodes.
    pub fn forces_rot(&self) -> &[(usize, Vec3)] {
        &self.forces_rot
    }

    /// `LoadIntLoadResidual_F`: `R += c Q` at the speed offset of each node:
    /// the force on an xyz node, the force and a zero torque on an xyzrot
    /// node. A fixed node is loaded too, as the node loadables of C++ report
    /// their block active (`ChNodeXYZ::IsSubBlockActive`). Refuses a
    /// non-finite `c` or an `r` too short for a node, leaving `r` unchanged.
    pub fn load_residual_f(&self, r: &mut [f64], c: f64) -> Result<(), SurfaceError> {
        let nodes = self.mesh.nodes();
        let blocks: Vec<(usize, usize, Vec3)> = self
            .forces
            .iter()
            .map(|&(n, f)| (n, 3, f))
            .chain(self.forces_rot.iter().map(|&(n, f)| (n, 6, f)))
            .collect();
        if !c.is_finite()
            || blocks
                .iter()
                .any(|&(n, size, _)| nodes[n].offset_w + size > r.len())
        {
            return Err(SurfaceError::Value);
        }
        for (n, size, f) in blocks {
            let o = nodes[n].offset_w;
            for (k, x) in [f.x, f.y, f.z, 0., 0., 0.]
                .into_iter()
                .take(size)
                .enumerate()
            {
                r[o + k] += c * x;
            }
        }
        Ok(())
    }
}
