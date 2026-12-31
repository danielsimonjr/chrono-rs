//! The surfaces that a `ChMesh` holds: its `ChMeshSurface` face lists and its contact surfaces.
use super::{ContactMaterial, Element, Error, Mesh, MeshFace};
use crate::fea::contact::mesh_surface::{MeshSurface, MAX_FACES};

/// The most mesh surfaces of one mesh.
pub const MAX_MESH_SURFACES: usize = 1024;

impl<E: Element> Mesh<E> {
    /// Add a surface of the faces `faces` and then the faces that `AddFacesFromNodeSet` finds for the nodes `nodes`, if
    /// given (all shells, and the faces of solids with all corners in the set); returns its index (`AddMeshSurface`). The
    /// compiled function misses three faces of a hexahedron ([`MeshSurface::set_compiled_quirks`]), as this one does with
    /// [`Mesh::set_compiled_quirks`]. A face that does not fit the mesh refuses the call.
    pub fn add_mesh_surface(
        &mut self,
        faces: &[MeshFace],
        nodes: Option<&[usize]>,
    ) -> Result<usize, Error> {
        let most = MAX_FACES.saturating_sub(self.surface_face_count());
        self.add_surface_within(faces, nodes, most)
    }

    /// [`Mesh::add_mesh_surface`] that refuses a surface of more than `most` faces.
    pub(crate) fn add_surface_within(
        &mut self,
        faces: &[MeshFace],
        nodes: Option<&[usize]>,
        most: usize,
    ) -> Result<usize, Error> {
        let known = |n: &[usize]| n.iter().all(|&i| i < self.nodes.len());
        if self.surfaces.len() >= MAX_MESH_SURFACES || !nodes.is_none_or(known) {
            return Err(Error::InvalidInput);
        }
        let elements = self.elements.iter().map(|(ids, e)| e.surface_element(ids));
        let refused = |_| Error::InvalidInput;
        let mut surface = MeshSurface::new(Some(elements.collect())).map_err(refused)?;
        surface.set_compiled_quirks(self.compiled_quirks);
        for &face in faces {
            surface.add_face(face).map_err(refused)?;
        }
        if let Some(nodes) = nodes {
            surface.add_faces_from_node_set(nodes).map_err(refused)?;
        }
        if surface.faces().len() > most {
            return Err(Error::InvalidInput);
        }
        self.surfaces.push(surface.faces().to_vec());
        Ok(self.surfaces.len() - 1)
    }

    /// Number of faces of all mesh surfaces.
    pub(crate) fn surface_face_count(&self) -> usize {
        self.surfaces.iter().map(Vec::len).sum()
    }

    /// The faces of all mesh surfaces (`GetMeshSurfaces`, `GetNumMeshSurfaces`).
    pub fn mesh_surfaces(&self) -> &[Vec<MeshFace>] {
        &self.surfaces
    }

    /// The faces of the mesh surface `id` (`GetMeshSurface`).
    pub fn mesh_surface(&self, id: usize) -> Option<&[MeshFace]> {
        self.surfaces.get(id).map(Vec::as_slice)
    }

    /// Remove all mesh surfaces (`ClearMeshSurfaces`). Loads on their faces stay.
    pub fn clear_mesh_surfaces(&mut self) {
        self.surfaces.clear();
    }

    /// The nodes, the point radius (m) and the material of the contact surface `id` (`GetContactSurface`), a node cloud.
    pub fn contact_surface(&self, id: usize) -> Option<(&[usize], f64, ContactMaterial)> {
        self.contact.as_ref()?.cloud(id)
    }

    /// Node indices of every triangle on swept surface `id`, indexed by [`super::MeshContact::node`].
    pub fn contact_triangles(&self, id: usize) -> Option<&[[usize; 3]]> {
        self.contact.as_ref()?.triangles(id)
    }

    /// The node cloud contact surfaces in order (`GetContactSurfaces`).
    pub fn contact_surfaces(&self) -> impl Iterator<Item = (&[usize], f64, ContactMaterial)> {
        (0..self.contact_surface_count()).filter_map(|id| self.contact_surface(id))
    }
}
