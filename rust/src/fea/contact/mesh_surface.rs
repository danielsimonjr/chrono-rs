//! `ChMeshSurface`: a list of faces of the elements of a mesh, for loads on a
//! surface. The mesh is the element connectivity that the surface reads
//! ([`SurfaceElement`], node indices); a face is the face of a tetrahedron
//! (`ChTetrahedronFace`), of a hexahedron (`ChHexahedronFace`) or a shell
//! element (a `ChLoadableUV` element itself).
//!
//! One C++ defect is behind `compiled_quirks`: `AddFacesFromNodeSet` tests
//! only hexahedron nodes 0..6 (`for (int in = 0; in < 7; in++)`,
//! ChMeshSurface.cpp:60), so faces 3, 4 and 5, which hold node 7, are never
//! added. The documented behaviour tests all eight nodes.

use super::surface::MAX_PROXIES;
use crate::element_load::TETRA_FACE_NODES;
use crate::hexa::FACE_NODES as HEXA_FACE_NODES;
use std::collections::HashSet;

/// Most elements and faces of one surface.
pub const MAX_FACES: usize = MAX_PROXIES;

/// An element of the parent mesh as the surface sees it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SurfaceElement {
    /// A `ChElementTetrahedron` with its four nodes.
    Tetrahedron([usize; 4]),
    /// A `ChElementHexahedron` with its eight nodes.
    Hexahedron([usize; 8]),
    /// An element that is itself a `ChLoadableUV` surface (a shell).
    Shell,
    /// An element without faces (a bar, cable or beam).
    Other,
}

/// A face of a [`MeshSurface`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MeshFace {
    /// `ChTetrahedronFace(element, face)`, face 0..4.
    Tetrahedron { element: usize, face: usize },
    /// `ChHexahedronFace(element, face)`, face 0..6.
    Hexahedron { element: usize, face: usize },
    /// A shell element.
    Shell { element: usize },
}

impl MeshFace {
    /// The corner nodes of the face in the order of `GetNode` (three for a
    /// tetrahedron face, four for a hexahedron face, none for a shell), or
    /// `None` when the face does not fit `mesh`.
    pub fn nodes(&self, mesh: &[SurfaceElement]) -> Option<Vec<usize>> {
        match (*self, mesh.get(self.element())?) {
            (Self::Tetrahedron { face, .. }, SurfaceElement::Tetrahedron(n)) => {
                Some(TETRA_FACE_NODES.get(face)?.iter().map(|&i| n[i]).collect())
            }
            (Self::Hexahedron { face, .. }, SurfaceElement::Hexahedron(n)) => {
                Some(HEXA_FACE_NODES.get(face)?.iter().map(|&i| n[i]).collect())
            }
            (Self::Shell { .. }, SurfaceElement::Shell) => Some(Vec::new()),
            _ => None,
        }
    }

    /// The element index of the face.
    pub fn element(&self) -> usize {
        match *self {
            Self::Tetrahedron { element, .. }
            | Self::Hexahedron { element, .. }
            | Self::Shell { element } => element,
        }
    }
}

/// Why a surface call was refused.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MeshSurfaceError {
    /// No mesh is set (C++ dereferences a null mesh).
    NoMesh,
    /// A face that does not fit the mesh.
    Face,
    /// More elements or faces than [`MAX_FACES`].
    Limit,
}

/// `ChMeshSurface`.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct MeshSurface {
    mesh: Option<Vec<SurfaceElement>>,
    faces: Vec<MeshFace>,
    compiled_quirks: bool,
}

impl MeshSurface {
    /// `ChMeshSurface(parentmesh)`: the elements of the parent mesh, or none.
    pub fn new(mesh: Option<Vec<SurfaceElement>>) -> Result<Self, MeshSurfaceError> {
        let mut s = Self::default();
        s.set_mesh(mesh)?;
        Ok(s)
    }

    /// With `true`, `add_faces_from_node_set` tests only hexahedron nodes
    /// 0..6, as compiled.
    pub fn set_compiled_quirks(&mut self, on: bool) {
        self.compiled_quirks = on;
    }

    /// The `compiled_quirks` flag.
    pub fn compiled_quirks(&self) -> bool {
        self.compiled_quirks
    }

    /// `GetMesh`: the elements of the owner mesh.
    pub fn mesh(&self) -> Option<&[SurfaceElement]> {
        self.mesh.as_deref()
    }

    /// `SetMesh`. The faces are kept, as in C++; a mesh of more than
    /// [`MAX_FACES`] elements is refused.
    pub fn set_mesh(&mut self, mesh: Option<Vec<SurfaceElement>>) -> Result<(), MeshSurfaceError> {
        if mesh.as_ref().is_some_and(|m| m.len() > MAX_FACES) {
            return Err(MeshSurfaceError::Limit);
        }
        self.mesh = mesh;
        Ok(())
    }

    /// `GetFaces`.
    pub fn faces(&self) -> &[MeshFace] {
        &self.faces
    }

    /// `AddFace`: appends without a check for a double insertion. The face
    /// must fit the mesh.
    pub fn add_face(&mut self, face: MeshFace) -> Result<(), MeshSurfaceError> {
        let mesh = self.mesh.as_deref().ok_or(MeshSurfaceError::NoMesh)?;
        face.nodes(mesh).ok_or(MeshSurfaceError::Face)?;
        if self.faces.len() >= MAX_FACES {
            return Err(MeshSurfaceError::Limit);
        }
        self.faces.push(face);
        Ok(())
    }

    /// `AddFacesFromNodeSet`: in element order, the faces of each
    /// tetrahedron and hexahedron whose corner nodes are all in `nodes`, and
    /// every shell element. All or nothing.
    pub fn add_faces_from_node_set(&mut self, nodes: &[usize]) -> Result<(), MeshSurfaceError> {
        let mesh = self.mesh.as_deref().ok_or(MeshSurfaceError::NoMesh)?;
        let set: HashSet<usize> = nodes.iter().copied().collect();
        let mut added = Vec::new();
        for (element, e) in mesh.iter().enumerate() {
            match e {
                SurfaceElement::Tetrahedron(n) => {
                    for (face, ids) in TETRA_FACE_NODES.iter().enumerate() {
                        if ids.iter().all(|&i| set.contains(&n[i])) {
                            added.push(MeshFace::Tetrahedron { element, face });
                        }
                    }
                }
                SurfaceElement::Hexahedron(n) => {
                    let tested = if self.compiled_quirks { 7 } else { 8 };
                    for (face, ids) in HEXA_FACE_NODES.iter().enumerate() {
                        if ids.iter().all(|&i| i < tested && set.contains(&n[i])) {
                            added.push(MeshFace::Hexahedron { element, face });
                        }
                    }
                }
                SurfaceElement::Shell => added.push(MeshFace::Shell { element }),
                SurfaceElement::Other => {}
            }
            if self.faces.len() + added.len() > MAX_FACES {
                return Err(MeshSurfaceError::Limit);
            }
        }
        self.faces.extend(added);
        Ok(())
    }
}
