//! Text mesh import, surface loads and VTK export. Element connectivity and
//! node sets use compact, zero-based indices in source node order.
use crate::math::Vec3;
use std::{collections::BTreeMap, fmt};

mod abaqus;
mod boundary;
mod medit;
mod shells;
pub use shells::{AncfShellMesh, BstShellMesh, Placement};
mod tetgen;
mod vibration;
pub use vibration::{HarmonicFactor, HarmonicOptions};
mod vtk;

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Error {
    /// One-based input line, or zero for a mesh-wide error.
    pub line: usize,
    pub reason: &'static str,
}

impl Error {
    pub fn new(line: usize, reason: &'static str) -> Self {
        Self { line, reason }
    }
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        if self.line != 0 {
            write!(f, "line {}: ", self.line)?;
        }
        f.write_str(self.reason)
    }
}

impl std::error::Error for Error {}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct MeshData {
    pub points: Vec<Vec3>,
    pub tetrahedra: Vec<[usize; 4]>,
    /// Four corners followed by midside nodes on edges 12, 23, 31, 14, 24, 34.
    /// Quadratic cells are stored here exclusively.
    pub quadratic: Vec<[usize; 10]>,
    pub triangles: Vec<[usize; 3]>,
    pub sets: BTreeMap<String, Vec<usize>>,
}

impl MeshData {
    /// Read a TetGen .node and .ele pair.
    pub fn tetgen(nodes: &str, elements: &str) -> Result<Self, Error> {
        tetgen::parse(nodes, elements)?.compact()
    }

    /// Read one Abaqus part. Quadratic tetrahedra use their four corner nodes.
    pub fn abaqus(text: &str) -> Result<Self, Error> {
        abaqus::parse(text, false)?.compact()
    }

    /// Preserve all ten nodes of C3D10 and DC3D10 tetrahedra in Abaqus order.
    /// Reject four-node elements, including mixed-order input. Validation covers
    /// connectivity and corner geometry only.
    pub fn abaqus_quadratic(text: &str) -> Result<Self, Error> {
        abaqus::parse(text, true)?.compact()
    }

    /// Read a Medit ASCII mesh, splitting quadrilateral faces into triangles.
    pub fn medit(text: &str) -> Result<Self, Error> {
        medit::parse(text, None)?.0.compact()
    }

    fn compact(self) -> Result<Self, Error> {
        self.compact_sets(false, false)
    }

    /// ChMeshFileLoader order for a solid tire. Retain the order of the rim connections.
    pub(crate) fn solid_tire(text: &str, keep_set_nodes: bool) -> Result<Self, Error> {
        abaqus::parse_with_order(text, false, true)?.compact_sets(true, keep_set_nodes)
    }

    fn compact_sets(mut self, ordered: bool, keep_set_nodes: bool) -> Result<Self, Error> {
        if self.tetrahedra.is_empty() && self.quadratic.is_empty() && self.triangles.is_empty() {
            return Err(Error::new(0, "no supported elements"));
        }
        if self.points.iter().any(|p| !p.is_finite()) {
            return Err(Error::new(0, "nonfinite node"));
        }
        let mut used = vec![false; self.points.len()];
        for &i in self
            .tetrahedra
            .iter()
            .flatten()
            .chain(self.quadratic.iter().flatten())
            .chain(self.triangles.iter().flatten())
        {
            *used
                .get_mut(i)
                .ok_or(Error::new(0, "unknown element node"))? = true;
        }
        for ids in self
            .tetrahedra
            .iter()
            .map(|ids| ids.as_slice())
            .chain(self.quadratic.iter().map(|ids| ids.as_slice()))
        {
            if ids.iter().enumerate().any(|(i, id)| ids[..i].contains(id)) {
                return Err(Error::new(0, "repeated tetrahedron node"));
            }
            crate::tetra::shape_gradients(std::array::from_fn(|i| self.points[ids[i]]))
                .ok_or(Error::new(0, "degenerate tetrahedron"))?;
        }
        for ids in &self.triangles {
            let [p, q, r] = ids.map(|i| self.points[i]);
            let area = (q - p).cross(r - p).norm();
            if !area.is_finite() || area == 0. {
                return Err(Error::new(0, "degenerate triangle"));
            }
        }
        if keep_set_nodes {
            for &id in self.sets.values().flatten() {
                *used.get_mut(id).ok_or(Error::new(0, "unknown set node"))? = true;
            }
        }
        // Remove orphaned nodes, including unused midside nodes. Leaving
        // them in the mesh would create singular rows in the solver.
        let mut map = vec![usize::MAX; used.len()];
        let mut next = 0;
        for (id, &keep) in used.iter().enumerate() {
            if keep {
                map[id] = next;
                next += 1;
            }
        }
        let mut flags = used.into_iter();
        self.points.retain(|_| flags.next().unwrap());
        for i in self
            .tetrahedra
            .iter_mut()
            .flatten()
            .chain(self.quadratic.iter_mut().flatten())
            .chain(self.triangles.iter_mut().flatten())
        {
            *i = map[*i];
        }
        for set in self.sets.values_mut() {
            for i in set.iter_mut() {
                *i = *map.get(*i).ok_or(Error::new(0, "unknown set node"))?;
            }
            set.retain(|&i| i != usize::MAX);
            if !ordered {
                set.sort_unstable();
                set.dedup();
            }
        }
        Ok(self)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn unused_nodes_are_removed_and_sets_follow_connectivity() {
        let mut data = MeshData {
            points: vec![Vec3::X, Vec3::Y, Vec3::ZERO, Vec3::Z],
            triangles: vec![[0, 2, 3]],
            ..Default::default()
        };
        data.sets.insert("face".into(), vec![3, 0, 1, 1, 3]);
        let data = data.compact().unwrap();
        assert_eq!(data.triangles, [[0, 1, 2]]);
        assert_eq!(data.sets["face"], [0, 2]);
        assert_eq!(data.points, [Vec3::X, Vec3::ZERO, Vec3::Z]);
    }
}
