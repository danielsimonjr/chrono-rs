// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! `ChContactSurfaceMesh::AddFacesFromBoundary`: the contact triangles of the
//! skin of a mesh. A face of a solid element is on the skin when no other
//! element has a face with the same nodes. A shell gives the triangles of one
//! side, and a beam or cable gives a triangle with two equal nodes, which is a
//! capsule of the sweep radius.

use super::surface::{ContactSurface, SurfaceError, SurfaceKind, MAX_PROXIES};
use super::NodeKind;
use crate::element_load::TETRA_FACE_NODES;
use crate::field::builder::unshared;
use crate::field::heat::{hexa_face_nodes, tetra_face_nodes};
use crate::hexa::FACE_NODES as HEXA_FACE_NODES;

/// `ChCollisionModel::GetDefaultSuggestedMargin`, m, unless
/// `SetDefaultSuggestedMargin` was called.
pub const DEFAULT_MARGIN: f64 = 0.01;

/// Most elements of one call.
pub const MAX_ELEMENTS: usize = 100_000;

/// The outline of the draw shape of a beam section
/// (`ChBeamSection::GetDrawShape`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Outline {
    /// No draw shape. The capsule takes the default margin.
    None,
    /// `ChBeamSectionShape::GetAABB`: ymin, ymax, zmin, zmax in m. The capsule
    /// contains this box.
    Box([f64; 4]),
    /// The box of a `ChBeamSectionEulerEasyCircular`. The capsule has the
    /// radius of the section.
    Circle([f64; 4]),
}

/// An element of a mesh as `AddFacesFromBoundary` reads it, by the node
/// indices of the surface table. Thicknesses are in m.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SkinElement {
    /// A `ChElementTetrahedron`; the corner nodes of a ten-node one.
    Tetrahedron([usize; 4]),
    /// A `ChElementHexahedron`.
    Hexahedron([usize; 8]),
    /// A `ChElementShellANCF_3423`: nodes A, B, C, D.
    Shell3423([usize; 4]),
    /// A `ChElementShellANCF_3443`: nodes A, B, C, D.
    Shell3443([usize; 4]),
    /// A `ChElementShellANCF_3833`: nodes A to H.
    Shell3833([usize; 8]),
    /// A `ChElementShellReissner4`: nodes A, B, C, D (xyzrot nodes).
    Reissner([usize; 4]),
    /// A `ChElementShellBST`: its main triangle.
    Bst([usize; 3]),
    /// A `ChElementBeamEuler`: nodes A and B (xyzrot nodes).
    Euler([usize; 2], Outline),
    /// A `ChElementBeamANCF_3243`: nodes A and B, thicknesses along Y and Z.
    Ancf3243([usize; 2], [f64; 2]),
    /// A `ChElementBeamANCF_3333`: nodes A and B, thicknesses along Y and Z.
    /// The capsule goes from A to B; the middle node is not read.
    Ancf3333([usize; 2], [f64; 2]),
    /// A `ChElementCableANCF`: nodes A and B.
    Cable([usize; 2], Outline),
    /// A `ChFieldElementTetrahedron4` (field nodes).
    FieldTetrahedron([usize; 4]),
    /// A `ChFieldElementHexahedron8` (field nodes).
    FieldHexahedron([usize; 8]),
}

impl SkinElement {
    fn nodes(&self) -> &[usize] {
        match self {
            Self::Tetrahedron(n)
            | Self::Shell3423(n)
            | Self::Shell3443(n)
            | Self::Reissner(n)
            | Self::FieldTetrahedron(n) => n,
            Self::Hexahedron(n) | Self::Shell3833(n) | Self::FieldHexahedron(n) => n,
            Self::Bst(n) => n,
            Self::Euler(n, _) | Self::Cable(n, _) | Self::Ancf3243(n, _) | Self::Ancf3333(n, _) => {
                n
            }
        }
    }

    fn node_kind(&self) -> NodeKind {
        match self {
            Self::Reissner(_) | Self::Euler(..) => NodeKind::XyzRot,
            Self::FieldTetrahedron(_) | Self::FieldHexahedron(_) => NodeKind::FieldXyz,
            _ => NodeKind::Xyz,
        }
    }

    // The corner nodes of face `i` of a solid element, three or four.
    fn solid_face(&self, i: usize) -> Option<([usize; 4], usize)> {
        let three = |n: &[usize; 4], f: [usize; 3]| ([n[f[0]], n[f[1]], n[f[2]], 0], 3);
        let four = |n: &[usize; 8], f: [usize; 4]| (f.map(|k| n[k]), 4);
        Some(match self {
            Self::Tetrahedron(n) => three(n, *TETRA_FACE_NODES.get(i)?),
            Self::Hexahedron(n) => four(n, *HEXA_FACE_NODES.get(i)?),
            Self::FieldTetrahedron(n) => three(n, tetra_face_nodes(i)?),
            Self::FieldHexahedron(n) => four(n, hexa_face_nodes(i)?),
            _ => return None,
        })
    }

    // The counterclockwise triangles of a shell.
    fn shell_faces(&self) -> Vec<[usize; 3]> {
        match *self {
            Self::Shell3423([a, b, c, d])
            | Self::Shell3443([a, b, c, d])
            | Self::Reissner([a, b, c, d]) => vec![[a, d, b], [b, d, c]],
            Self::Shell3833([a, b, c, d, e, f, g, h]) => vec![
                [a, h, e],
                [b, e, f],
                [c, f, g],
                [d, g, h],
                [h, g, e],
                [f, e, g],
            ],
            Self::Bst(n) => vec![n],
            _ => Vec::new(),
        }
    }

    // The place of the element type in the order of the C++ passes.
    fn pass(&self) -> usize {
        match self {
            Self::Euler(..) => 0,
            Self::Ancf3243(..) | Self::Ancf3333(..) => 1,
            Self::Cable(..) => 2,
            Self::Tetrahedron(_) | Self::FieldTetrahedron(_) => 3,
            Self::Hexahedron(_) | Self::FieldHexahedron(_) => 4,
            Self::Shell3423(_) => 5,
            Self::Shell3443(_) => 6,
            Self::Shell3833(_) => 7,
            Self::Bst(_) => 8,
            Self::Reissner(_) => 9,
        }
    }

    // The capsule radius of a beam or cable.
    fn capsule(&self, options: &BoundaryOptions) -> Option<f64> {
        let half = |y: f64, z: f64| 0.5 * (y * y + z * z).sqrt();
        let outline = |o: &Outline| match *o {
            Outline::None => options.default_margin,
            Outline::Box([y0, y1, z0, z1]) => half(y1 - y0, z1 - z0),
            Outline::Circle([y0, y1, z0, z1]) => 0.5 * (y1 - y0).abs().max((z1 - z0).abs()),
        };
        match self {
            Self::Euler(..) if options.sphere_swept > 0. => Some(options.sphere_swept),
            Self::Euler(_, o) | Self::Cable(_, o) => Some(outline(o)),
            Self::Ancf3243(_, [y, z]) | Self::Ancf3333(_, [y, z]) => Some(half(*y, *z)),
            _ => None,
        }
    }

    fn numbers_are_finite(&self) -> bool {
        match self {
            Self::Euler(_, Outline::Box(b) | Outline::Circle(b))
            | Self::Cable(_, Outline::Box(b) | Outline::Circle(b)) => {
                b.iter().all(|x| x.is_finite())
            }
            Self::Ancf3243(_, t) | Self::Ancf3333(_, t) => t.iter().all(|x| x.is_finite()),
            _ => true,
        }
    }
}

/// The arguments of `AddFacesFromBoundary` with their C++ defaults.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BoundaryOptions {
    /// Sweep radius of the triangles and, when positive, of Euler beams, m.
    /// ANCF beams and cables always take the radius of their section.
    pub sphere_swept: f64,
    /// The nodes of the shells turn counterclockwise about the outer normal.
    pub ccw: bool,
    pub include_cable_elements: bool,
    pub include_beam_elements: bool,
    /// Capsule radius of a section without a draw shape, m.
    pub default_margin: f64,
}

impl Default for BoundaryOptions {
    fn default() -> Self {
        Self {
            sphere_swept: 0.,
            ccw: true,
            include_cable_elements: true,
            include_beam_elements: true,
            default_margin: DEFAULT_MARGIN,
        }
    }
}

impl ContactSurface {
    /// `ChContactSurfaceMesh::AddFacesFromBoundary` for a `ChMesh` or a
    /// `ChFEModel` with a displacement field: the faces of the skin of
    /// `elements`, after the faces already present. Beams come first, then
    /// solids and shells, each type in the order of `elements`; a triangle owns
    /// the nodes and edges that no earlier triangle of this call owns. A capsule
    /// owns its line but none of its nodes. All or nothing.
    pub fn add_faces_from_boundary(
        &mut self,
        elements: &[SkinElement],
        options: BoundaryOptions,
    ) -> Result<(), SurfaceError> {
        if self.kind() != SurfaceKind::Mesh {
            return Err(SurfaceError::Kind);
        }
        if elements.len() > MAX_ELEMENTS {
            return Err(SurfaceError::Limit);
        }
        let radius = |r: f64| r.is_finite() && r >= 0.;
        if !radius(options.sphere_swept) || !radius(options.default_margin) {
            return Err(SurfaceError::Value);
        }
        for e in elements {
            let kind = e.node_kind();
            if (e.nodes().iter()).any(|&n| self.nodes().get(n).map(|n| n.kind) != Some(kind)) {
                return Err(SurfaceError::Node);
            }
            if !e.numbers_are_finite() || e.capsule(&options).is_some_and(|r| !radius(r)) {
                return Err(SurfaceError::Value);
            }
        }
        let mut order: Vec<&SkinElement> = elements.iter().collect();
        order.sort_by_key(|e| e.pass());

        // Each face with its sorted nodes. A node index fits in 32 bits, and no node has the index that ends
        // the key of a triangle.
        let solid = |e: &&SkinElement| e.solid_face(0).is_some();
        let mut faces: Vec<([u32; 2], [u32; 4])> = Vec::new();
        faces.reserve_exact(6 * order.iter().filter(|e| solid(e)).count());
        for (at, e) in order.iter().enumerate() {
            for (i, (nodes, n)) in (0..6).map_while(|i| e.solid_face(i)).enumerate() {
                let mut key = [u32::MAX; 4];
                for (k, &node) in key.iter_mut().zip(&nodes[..n]) {
                    *k = node as u32;
                }
                key.sort_unstable();
                faces.push(([at as u32, i as u32], key));
            }
        }
        let skin = unshared(&faces);
        drop(faces);
        let mut triangles = Vec::new();
        for [at, i] in skin {
            if let Some((f, n)) = order[at as usize].solid_face(i as usize) {
                triangles.extend((2..n).map(|k| [f[0], f[k - 1], f[k]]));
            }
        }
        for [a, b, c] in order.iter().flat_map(|e| e.shell_faces()) {
            triangles.push(if options.ccw { [a, b, c] } else { [a, c, b] });
        }
        let capsules: Vec<([usize; 2], f64)> = order
            .iter()
            .filter(|e| match e {
                SkinElement::Cable(..) => options.include_cable_elements,
                _ => options.include_beam_elements,
            })
            .filter_map(|e| Some(([e.nodes()[0], e.nodes()[1]], e.capsule(&options)?)))
            .collect();
        if capsules.len() + triangles.len() > MAX_PROXIES - self.proxies().len() {
            return Err(SurfaceError::Limit);
        }
        // Every node, radius and count is checked: none of these can fail.
        for ([a, b], r) in capsules {
            self.add_face([a, b, b], [None; 3], [false; 3], [true, false, true], r)?;
        }
        self.add_faces_from_triplets(&triangles, options.sphere_swept)
    }
}
