//! ChBuilderVolumeBox and ChBuilderVolumeBoxTetra, which mesh a box with
//! field elements, and the face search of ChSurfaceOfModel.
//!
//! A box of `layers` cells per axis and `size` widths in m, placed by a
//! frame, gets nodes on a regular grid and per cell one
//! ChFieldElementHexahedron8 or the six ChFieldElementTetrahedron4 of a Kuhn
//! decomposition, with the boundary faces of each side in six lists.
//! [VolumeBox::add_to] adds the nodes and then the elements to a model, in
//! the order of AddToModel (both lists ordered x, then y, then z
//! fastest), so the elements of the box keep their order in the model.
//!
//! [faces_from_node_set] and [faces_from_boundary] are
//! AddFacesFromNodeSet and AddFacesFromBoundary over the elements of a
//! model. Faces are pairs of an element index and the face index of
//! ChFieldHexahedron8Face (0 to 5) or ChFieldTetrahedron4Face (0 to 3), the
//! same pairs as [super::thermal_model::ElementLoad::Face].

use super::heat::{hexa_face_nodes, tetra_face_nodes};
use super::model::{DeformationModel, Error, MAX_ELEMENTS, MAX_NODES};
use super::thermal_model::{ThermalModel, ThermoDeformationModel};
use crate::math::{Frame, Vec3};

/// A face of an element of a model.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Face {
    pub element: usize,
    pub face: usize,
}

/// The cells of a [VolumeBox].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Cells {
    /// ChBuilderVolumeBox: one hexahedron per cell.
    Hexahedra,
    /// ChBuilderVolumeBoxTetra: six tetrahedra per cell, all sharing the
    /// diagonal from the low to the high corner.
    Tetrahedra,
}

/// The sides of the box in the order of the face lists: x low, x high,
/// y low, y high, z low, z high.
pub const SIDES: usize = 6;

/// A meshed box, before it is added to a model.
#[derive(Clone, Debug, PartialEq)]
pub struct VolumeBox {
    /// Node positions in m, x index slowest and z index fastest.
    pub nodes: Vec<Vec3>,
    /// Element node indices, 8 for a hexahedron and 4 for a tetrahedron.
    pub elements: Vec<Vec<usize>>,
    /// Boundary faces of each side (see [SIDES]), with element indices into
    /// `elements`, in the order of the construction loop (z slowest, x
    /// fastest).
    pub faces: [Vec<Face>; SIDES],
}

// The Kuhn decomposition of ChBuilderVolumeBoxTetra over the cube corners
// A..H = (0,0,0), (1,0,0), (0,1,0), (1,1,0), (0,0,1), (1,0,1), (0,1,1),
// (1,1,1), and per side the (tetrahedron, face) pairs on it.
const KUHN: [[usize; 4]; 6] = [
    [0, 3, 1, 7],
    [0, 1, 5, 7],
    [0, 2, 3, 7],
    [0, 6, 2, 7],
    [0, 5, 4, 7],
    [0, 4, 6, 7],
];
const KUHN_FACES: [[(usize, usize); 2]; SIDES] = [
    [(3, 3), (5, 3)],
    [(0, 0), (1, 0)],
    [(1, 3), (4, 3)],
    [(2, 0), (3, 0)],
    [(0, 3), (2, 3)],
    [(4, 0), (5, 0)],
];

impl VolumeBox {
    /// BuildVolume: `layers` ≥ 1 cells and `size` > 0 m per axis, the
    /// box placed by `frame`. The node and element counts are checked
    /// against [MAX_NODES] and [MAX_ELEMENTS] before anything is built.
    pub fn new(
        cells: Cells,
        frame: Frame,
        layers: [usize; 3],
        size: [f64; 3],
    ) -> Result<Self, Error> {
        let per_cell: usize = match cells {
            Cells::Hexahedra => 1,
            Cells::Tetrahedra => 6,
        };
        let nodes = layers
            .iter()
            .try_fold(1usize, |a, &n| a.checked_mul(n.checked_add(1)?));
        let elements = layers.iter().try_fold(per_cell, |a, &n| a.checked_mul(n));
        let ok = layers.iter().all(|&n| n >= 1)
            && size.iter().all(|w| w.is_finite() && *w > 0.)
            && frame.position.is_finite()
            && [
                frame.rotation.w,
                frame.rotation.x,
                frame.rotation.y,
                frame.rotation.z,
            ]
            .iter()
            .all(|q| q.is_finite())
            && nodes.is_some_and(|n| n <= MAX_NODES)
            && elements.is_some_and(|e| e <= MAX_ELEMENTS);
        if !ok {
            return Err(Error::InvalidInput);
        }
        let [nx, ny, nz] = layers;
        let node = |i: usize, j: usize, k: usize| flat_index3(ny + 1, nz + 1, i, j, k);
        let cell = |i: usize, j: usize, k: usize| flat_index3(ny, nz, i, j, k);
        let mut out = Self {
            nodes: vec![Vec3::ZERO; nodes.unwrap_or(0)],
            elements: vec![Vec::new(); elements.unwrap_or(0)],
            faces: Default::default(),
        };
        for k in 0..=nz {
            for j in 0..=ny {
                for i in 0..=nx {
                    let local = Vec3::new(
                        size[0] / nx as f64 * i as f64,
                        size[1] / ny as f64 * j as f64,
                        size[2] / nz as f64 * k as f64,
                    );
                    out.nodes[node(i, j, k)] = frame.transform_point(local);
                    if i == 0 || j == 0 || k == 0 {
                        continue;
                    }
                    // Corners A..H of the cell behind (i, j, k).
                    let corner =
                        |c: usize| node(i - 1 + (c & 1), j - 1 + (c >> 1 & 1), k - 1 + (c >> 2));
                    let c = cell(i - 1, j - 1, k - 1);
                    let sides = [i == 1, i == nx, j == 1, j == ny, k == 1, k == nz];
                    match cells {
                        Cells::Hexahedra => {
                            out.elements[c] = [0, 1, 3, 2, 4, 5, 7, 6].map(corner).to_vec();
                            for (side, on) in sides.iter().enumerate() {
                                if *on {
                                    out.faces[side].push(Face {
                                        element: c,
                                        face: side,
                                    });
                                }
                            }
                        }
                        Cells::Tetrahedra => {
                            for (t, nodes) in KUHN.iter().enumerate() {
                                out.elements[6 * c + t] = nodes.map(corner).to_vec();
                            }
                            for (side, on) in sides.iter().enumerate() {
                                if *on {
                                    for (t, face) in KUHN_FACES[side] {
                                        out.faces[side].push(Face {
                                            element: 6 * c + t,
                                            face,
                                        });
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }
        Ok(out)
    }

    /// AddToModel: the nodes, then the elements, after those already in
    /// the model. Returns the index of the first node and of the first
    /// element; add the latter to the element of each face. On error the
    /// model is unchanged.
    pub fn add_to<M: VolumeModel>(&self, model: &mut M) -> Result<(usize, usize), Error> {
        let (first_node, first_element) = (model.node_count(), model.element_count());
        if first_node + self.nodes.len() > MAX_NODES
            || first_element + self.elements.len() > MAX_ELEMENTS
        {
            return Err(Error::InvalidInput);
        }
        let mut next = model.clone();
        for &p in &self.nodes {
            next.add_volume_node(p)?;
        }
        for e in &self.elements {
            let ids: Vec<usize> = e.iter().map(|n| n + first_node).collect();
            match ids.len() {
                8 => next.add_volume_hexahedron(std::array::from_fn(|i| ids[i]))?,
                _ => next.add_volume_tetrahedron(std::array::from_fn(|i| ids[i]))?,
            };
        }
        *model = next;
        Ok((first_node, first_element))
    }
}

/// A model that a [VolumeBox] can fill and whose faces the surface search
/// scans. Thermal models give new nodes the temperature 0 K, the state of a
/// new ChFieldTemperature node.
pub trait VolumeModel: Clone {
    fn node_count(&self) -> usize;
    fn element_count(&self) -> usize;
    /// Node indices of an element.
    fn element_nodes(&self, element: usize) -> Option<&[usize]>;
    fn add_volume_node(&mut self, position: Vec3) -> Result<usize, Error>;
    fn add_volume_hexahedron(&mut self, nodes: [usize; 8]) -> Result<usize, Error>;
    fn add_volume_tetrahedron(&mut self, nodes: [usize; 4]) -> Result<usize, Error>;
}

impl VolumeModel for DeformationModel {
    fn node_count(&self) -> usize {
        DeformationModel::node_count(self)
    }
    fn element_count(&self) -> usize {
        DeformationModel::element_count(self)
    }
    fn element_nodes(&self, element: usize) -> Option<&[usize]> {
        DeformationModel::element_nodes(self, element)
    }
    fn add_volume_node(&mut self, position: Vec3) -> Result<usize, Error> {
        self.add_node(position)
    }
    fn add_volume_hexahedron(&mut self, nodes: [usize; 8]) -> Result<usize, Error> {
        self.add_hexahedron(nodes)
    }
    fn add_volume_tetrahedron(&mut self, nodes: [usize; 4]) -> Result<usize, Error> {
        self.add_tetrahedron(nodes)
    }
}

impl VolumeModel for ThermalModel {
    fn node_count(&self) -> usize {
        ThermalModel::node_count(self)
    }
    fn element_count(&self) -> usize {
        ThermalModel::element_count(self)
    }
    fn element_nodes(&self, element: usize) -> Option<&[usize]> {
        ThermalModel::element_nodes(self, element)
    }
    fn add_volume_node(&mut self, position: Vec3) -> Result<usize, Error> {
        self.add_node(position, 0.)
    }
    fn add_volume_hexahedron(&mut self, nodes: [usize; 8]) -> Result<usize, Error> {
        self.add_hexahedron(nodes)
    }
    fn add_volume_tetrahedron(&mut self, nodes: [usize; 4]) -> Result<usize, Error> {
        self.add_tetrahedron(nodes)
    }
}

impl VolumeModel for ThermoDeformationModel {
    fn node_count(&self) -> usize {
        self.mechanics().node_count()
    }
    fn element_count(&self) -> usize {
        self.mechanics().element_count()
    }
    fn element_nodes(&self, element: usize) -> Option<&[usize]> {
        self.mechanics().element_nodes(element)
    }
    fn add_volume_node(&mut self, position: Vec3) -> Result<usize, Error> {
        self.add_node(position, 0.)
    }
    fn add_volume_hexahedron(&mut self, nodes: [usize; 8]) -> Result<usize, Error> {
        self.add_hexahedron(nodes)
    }
    fn add_volume_tetrahedron(&mut self, nodes: [usize; 4]) -> Result<usize, Error> {
        self.add_tetrahedron(nodes)
    }
}

/// Node indices of a face of an element of the model, in the GetNode
/// order of ChFieldHexahedron8Face or ChFieldTetrahedron4Face.
pub fn face_nodes<M: VolumeModel>(model: &M, f: Face) -> Option<Vec<usize>> {
    let nodes = model.element_nodes(f.element)?;
    let local: &[usize] = match nodes.len() {
        8 => &hexa_face_nodes(f.face)?,
        _ => &tetra_face_nodes(f.face)?,
    };
    Some(local.iter().map(|&i| nodes[i]).collect())
}

fn all_faces<M: VolumeModel>(model: &M) -> impl Iterator<Item = (Face, Vec<usize>)> + '_ {
    (0..model.element_count()).flat_map(move |element| {
        let count = match model.element_nodes(element).map(<[usize]>::len) {
            Some(8) => 6,
            Some(_) => 4,
            None => 0,
        };
        (0..count).filter_map(move |face| {
            let f = Face { element, face };
            face_nodes(model, f).map(|n| (f, n))
        })
    })
}

/// AddFacesFromNodeSet: every face of every element whose nodes are all in
/// `nodes`, in element and face order (the class visits its element map in
/// no fixed order).
pub fn faces_from_node_set<M: VolumeModel>(model: &M, nodes: &[usize]) -> Vec<Face> {
    let mut selected = vec![false; model.node_count()];
    for &n in nodes {
        if let Some(s) = selected.get_mut(n) {
            *s = true;
        }
    }
    all_faces(model)
        .filter(|(_, n)| n.iter().all(|&i| selected[i]))
        .map(|(f, _)| f)
        .collect()
}

/// AddFacesFromBoundary: the faces whose node set belongs to no other face,
/// in element and face order. The class keys each face by its first node
/// repeated (GetNode(0) for every slot, ChSurfaceOfModel.cpp:84), so it
/// keeps only faces whose first node and node count no other face shares;
/// `compiled_quirks` repeats that selection.
pub fn faces_from_boundary<M: VolumeModel>(model: &M, compiled_quirks: bool) -> Vec<Face> {
    let faces: Vec<(Face, Vec<usize>)> = all_faces(model)
        .map(|(f, mut n)| {
            if compiled_quirks {
                n = vec![n[0]; n.len()];
            }
            n.sort_unstable();
            (f, n)
        })
        .collect();
    unshared(&faces)
}

/// The items of `faces` whose key, the sorted nodes of a face, no other item has, in the order given.
pub(crate) fn unshared<T: Copy, K: Ord>(faces: &[(T, K)]) -> Vec<T> {
    let mut keys: Vec<&K> = faces.iter().map(|(_, n)| n).collect();
    keys.sort_unstable();
    faces
        .iter()
        .filter(|(_, n)| {
            let lo = keys.partition_point(|k| *k < n);
            let hi = keys.partition_point(|k| *k <= n);
            hi - lo == 1
        })
        .map(|(f, _)| *f)
        .collect()
}

/// Most faces of one [ModelSurface]; a longer list is refused.
pub const MAX_SURFACE_FACES: usize = 1 << 16;

/// ChSurfaceOfModel: a list of element faces of a model, which may hold a
/// face twice, with the model that the searches scan.
#[derive(Clone, Debug)]
pub struct ModelSurface<'m, M> {
    model: Option<&'m M>,
    faces: Vec<Face>,
}

impl<'m, M: VolumeModel> ModelSurface<'m, M> {
    /// An empty surface; without a model it takes no face.
    pub fn new(model: Option<&'m M>) -> Self {
        Self {
            model,
            faces: Vec::new(),
        }
    }

    /// A surface that holds `faces` already, which may name elements of an
    /// earlier model; refused above [MAX_SURFACE_FACES].
    pub fn with_faces(model: Option<&'m M>, faces: &[Face]) -> Result<Self, Error> {
        let mut surface = Self::new(model);
        surface.extend(faces)?;
        Ok(surface)
    }

    /// Getmodel.
    pub fn model(&self) -> Option<&'m M> {
        self.model
    }

    /// Setmodel: the model of the later calls. The faces stay, as in the
    /// class, with their element and face indices.
    pub fn set_model(&mut self, model: Option<&'m M>) {
        self.model = model;
    }

    /// GetFaces.
    pub fn faces(&self) -> &[Face] {
        &self.faces
    }

    fn extend(&mut self, faces: &[Face]) -> Result<(), Error> {
        if faces.len() > MAX_SURFACE_FACES - self.faces.len() {
            return Err(Error::InvalidInput);
        }
        self.faces.extend_from_slice(faces);
        Ok(())
    }

    /// AddFace: a face of the model, also when the list holds it already.
    pub fn add_face(&mut self, face: Face) -> Result<(), Error> {
        let model = self.model.ok_or(Error::InvalidInput)?;
        face_nodes(model, face).ok_or(Error::InvalidInput)?;
        self.extend(&[face])
    }

    /// AddFacesFromNodeSet: appends [faces_from_node_set]. Refused without
    /// a model, where the class reads a null pointer.
    pub fn add_faces_from_node_set(&mut self, nodes: &[usize]) -> Result<(), Error> {
        let model = self.model.ok_or(Error::InvalidInput)?;
        self.extend(&faces_from_node_set(model, nodes))
    }

    /// AddFacesFromBoundary: appends [faces_from_boundary]. Refused without
    /// a model.
    pub fn add_faces_from_boundary(&mut self, compiled_quirks: bool) -> Result<(), Error> {
        let model = self.model.ok_or(Error::InvalidInput)?;
        self.extend(&faces_from_boundary(model, compiled_quirks))
    }
}

#[cfg(test)]
mod tests;

/// The flat index of item (i, j, l) of an n × m × k array, row-major: i m k +
/// j k + l, as Ch3DArrayOfItems::at and the node and cell grids of
/// [VolumeBox].
pub fn flat_index3(m: usize, k: usize, i: usize, j: usize, l: usize) -> usize {
    (i * m + j) * k + l
}

/// Most items of an [Array3] or [Array2]; a larger size is refused before
/// any allocation.
pub const MAX_ARRAY_ITEMS: usize = 1 << 20;

/// The item count of the dimensions, None above [MAX_ARRAY_ITEMS].
fn array_len(dims: &[usize]) -> Option<usize> {
    dims.iter()
        .try_fold(1usize, |a, &d| a.checked_mul(d))
        .filter(|&n| n <= MAX_ARRAY_ITEMS)
}

/// Ch3DArrayOfItems: an n × m × k array of items in one row-major list.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Array3<T> {
    data: Vec<T>,
    dims: [usize; 3],
}

impl<T: Clone + Default> Array3<T> {
    /// An n × m × k array of default items, None above [MAX_ARRAY_ITEMS]
    /// items; the default array is empty.
    pub fn new(n: usize, m: usize, k: usize) -> Option<Self> {
        let len = array_len(&[n, m, k])?;
        Some(Self {
            data: vec![T::default(); len],
            dims: [n, m, k],
        })
    }

    /// Resize: the new dimensions, None (unchanged) above
    /// [MAX_ARRAY_ITEMS] items; the list keeps its first items in flat
    /// order and pads with default items, as the class.
    pub fn resize(&mut self, n: usize, m: usize, k: usize) -> Option<()> {
        let len = array_len(&[n, m, k])?;
        self.data.resize(len, T::default());
        self.dims = [n, m, k];
        Some(())
    }

    /// at: item (i, j, l); None out of range. The class indexes the list
    /// without a check, so a j or l beyond its dimension reaches another
    /// item there.
    pub fn at(&mut self, i: usize, j: usize, l: usize) -> Option<&mut T> {
        let [n, m, k] = self.dims;
        if i >= n || j >= m || l >= k {
            return None;
        }
        self.data.get_mut(flat_index3(m, k, i, j, l))
    }

    /// list: the items in flat order.
    pub fn list(&self) -> &[T] {
        &self.data
    }
}

/// Ch2DArrayOfItems: an n × m array of items in one row-major list.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Array2<T> {
    data: Vec<T>,
    dims: [usize; 2],
}

impl<T: Clone + Default> Array2<T> {
    /// An n × m array of default items; the default array is empty.
    pub fn new(n: usize, m: usize) -> Option<Self> {
        Some(Self {
            data: vec![T::default(); array_len(&[n, m])?],
            dims: [n, m],
        })
    }

    /// Resize, keeping the first items in flat order as the class.
    pub fn resize(&mut self, n: usize, m: usize) -> Option<()> {
        self.data.resize(array_len(&[n, m])?, T::default());
        self.dims = [n, m];
        Some(())
    }

    /// at: item (i, j) at i m + j; None out of range.
    pub fn at(&mut self, i: usize, j: usize) -> Option<&mut T> {
        let [n, m] = self.dims;
        if i >= n || j >= m {
            return None;
        }
        self.data.get_mut(flat_index3(1, m, 0, i, j))
    }

    /// list: the items in flat order.
    pub fn list(&self) -> &[T] {
        &self.data
    }
}
