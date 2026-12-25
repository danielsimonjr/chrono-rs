//! The shell loaders of `ChMeshFileLoader`: ANCF 3423 shells from a Medit file and BST shells from a Wavefront
//! file. Both give the nodes and the elements as plain data; the caller adds the sections.
use super::{medit, Error};
use crate::fea::elements::{FeaNode, ShellBst};
use crate::math::Vec3;
use crate::mbd_matrix::{Matrix, Matrix33};
use crate::shell_material::KirchhoffMaterial;
use crate::surface::{edge_faces, ConnectedAsset};
use std::rc::Rc;

/// The place of an imported mesh: `rotation * (scale * vertex) + position`, lengths in m. The matrix may stretch
/// the mesh.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Placement {
    pub scale: f64,
    pub rotation: Matrix33,
    pub position: Vec3,
}

impl Default for Placement {
    fn default() -> Self {
        Self {
            scale: 1.,
            rotation: Matrix([[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]]),
            position: Vec3::ZERO,
        }
    }
}

impl Placement {
    fn apply(&self, vertices: &[Vec3]) -> Result<Vec<Vec3>, Error> {
        let placed = |&v| self.position + self.rotation * (v * self.scale);
        let out: Vec<Vec3> = vertices.iter().map(placed).collect();
        if out.iter().all(|p| p.is_finite()) {
            Ok(out)
        } else {
            Err(Error::new(0, "nonfinite placed vertex"))
        }
    }
}

/// `ChMeshFileLoader::ANCFShellFromGMFFile`: the quadrilaterals of a Medit file as `ChElementShellANCF_3423`
/// shells. The loader takes a `ChMaterialShellANCF` but no thickness and never uses it, so its shells have no
/// layer; add them to `shell_ancf::Element::new` with the data here.
#[derive(Clone, Debug, PartialEq)]
pub struct AncfShellMesh {
    /// Node positions in file order, m.
    pub points: Vec<Vec3>,
    /// The unit director of each node: the mean of the normals of its elements, weighted with their areas.
    pub directors: Vec<Vec3>,
    /// `node_ave_area`: a quarter of the area around each node, m².
    pub average_area: Vec<f64>,
    /// `BC_nodes`: the nodes of at most two elements, the boundary of a structured grid.
    pub boundary: Vec<usize>,
    /// Nodes A, B, C and D of each shell.
    pub elements: Vec<[usize; 4]>,
    /// `SetDimensions` of each shell: the mean length of the sides AB and CD, and of AD and BC, m.
    pub dimensions: Vec<[f64; 2]>,
}

impl AncfShellMesh {
    /// Most vertices and most quadrilaterals of a file.
    pub const MAX_ITEMS: usize = 100_000;

    /// Read a Medit file. Every vertex needs a quadrilateral with an area; C++ gives the others a director that is
    /// not a number. Edges, triangles and tetrahedra are read and left out.
    ///
    /// With `compiled_quirks` the corner areas of C and D are exchanged, as ChMeshFileLoader.cpp:628-650 adds
    /// them (it names the position of D `pos3`), which changes directors and areas where these differ.
    pub fn medit(text: &str, placement: Placement, compiled_quirks: bool) -> Result<Self, Error> {
        let (mesh, elements) = medit::parse(text)?;
        if elements.is_empty() {
            return Err(Error::new(0, "missing quadrilaterals"));
        }
        if elements.len().max(mesh.points.len()) > Self::MAX_ITEMS {
            return Err(Error::new(0, "too many vertices or quadrilaterals"));
        }
        let points = placement.apply(&mesh.points)?;
        let mut normals = vec![Vec3::ZERO; points.len()];
        let mut uses = vec![0usize; points.len()];
        let mut dimensions = Vec::with_capacity(elements.len());
        for q in &elements {
            let p = q.map(|i| points[i]);
            for corner in 0..4 {
                let to = match corner {
                    2 | 3 if compiled_quirks => 5 - corner,
                    _ => corner,
                };
                let (next, previous) = (p[(corner + 1) % 4], p[(corner + 3) % 4]);
                normals[q[to]] += (p[corner] - next).cross(p[corner] - previous);
                uses[q[to]] += 1;
            }
            let side = |i: usize, j: usize| (p[i] - p[j]).norm();
            dimensions.push([
                (side(0, 1) + side(3, 2)) / 2.,
                (side(0, 3) + side(1, 2)) / 2.,
            ]);
        }
        let mut directors = Vec::with_capacity(points.len());
        for (n, &count) in normals.iter().zip(&uses) {
            let mean = *n / count as f64;
            let director = mean / mean.norm();
            if !director.is_finite() {
                return Err(Error::new(0, "a vertex has no quadrilateral with an area"));
            }
            directors.push(director);
        }
        let average_area: Vec<f64> = normals.iter().map(|n| n.norm() / 4.).collect();
        let sizes = dimensions.iter().flatten().chain(&average_area);
        if !sizes.clone().all(|x| x.is_finite()) || dimensions.iter().flatten().any(|&x| x <= 0.) {
            return Err(Error::new(0, "a quadrilateral has no finite size"));
        }
        Ok(Self {
            boundary: (0..points.len()).filter(|&i| uses[i] <= 2).collect(),
            points,
            directors,
            average_area,
            elements,
            dimensions,
        })
    }
}

/// `ChMeshFileLoader::BSTShellFromObjFile`: the triangles of a Wavefront file as `ChElementShellBST` shells.
#[derive(Clone, Debug, PartialEq)]
pub struct BstShellMesh {
    /// Node positions in file order, m.
    pub points: Vec<Vec3>,
    /// The main triangle of each shell and the far vertex of the triangle across the edges 1-2, 2-0 and 0-1.
    /// An edge of more than two triangles joins the first two of the file; the others see the second.
    ///
    /// The edge of a single triangle has no far vertex. The compiled loader reads `m_face_v_indices[-1]` there
    /// (ChMeshFileLoader.cpp:761-794), before the start of the array, so it has no defined result to follow.
    pub elements: Vec<([usize; 3], [Option<usize>; 3])>,
}

impl BstShellMesh {
    /// Read a Wavefront file. The C++ loader has no scale.
    pub fn wavefront(text: &str, placement: Placement) -> Result<Self, Error> {
        let asset = ConnectedAsset::from_obj(text, false, false)
            .map_err(|_| Error::new(0, "invalid Wavefront mesh"))?;
        let faces = asset.mesh.faces();
        let edges = edge_faces(faces);
        let elements = faces
            .iter()
            .enumerate()
            .map(|(j, &[a, b, c])| {
                let wing = |u: usize, v: usize| {
                    let list = &edges[&[u.min(v), u.max(v)]];
                    let &second = list.get(1)?;
                    let other = if second == j { list[0] } else { second };
                    faces[other].iter().find(|&&n| n != u && n != v).copied()
                };
                ([a, b, c], [wing(b, c), wing(c, a), wing(a, b)])
            })
            .collect();
        Ok(Self {
            points: placement.apply(asset.mesh.vertices())?,
            elements,
        })
    }

    /// The nodes and the shells, each with one layer of `thickness` (m) and fiber angle zero. The first
    /// node gets the index `first_node`. `None` for a thickness that is not positive, or for two triangles on the
    /// same three nodes. Call
    /// [`ShellBst::setup_initial`] before the first force.
    pub fn build(
        &self,
        first_node: usize,
        thickness: f64,
        material: &Rc<KirchhoffMaterial>,
    ) -> Option<(Vec<FeaNode>, Vec<ShellBst>)> {
        let nodes = self.points.iter().map(|&p| FeaNode::xyz(p));
        let shells = self.elements.iter().map(|&(main, far)| {
            let mut shell = ShellBst::new();
            let at = |n: usize| first_node + n;
            shell.set_nodes(main.map(at), far.map(|n| n.map(at)))?;
            shell.add_layer(thickness, 0., Rc::clone(material))?;
            Some(shell)
        });
        Some((
            nodes.collect::<Option<_>>()?,
            shells.collect::<Option<_>>()?,
        ))
    }
}
