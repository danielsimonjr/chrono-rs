//! Outer surface of the solid elements of a floating-frame component: `ffrf_surface::SurfaceBuilder`
//! (ChFfrfSurface.h). Faces that belong to one element only, matched by their sorted corner nodes, are kept and
//! turned so that they face away from the center of their element. Positions in the units of the model.
use crate::math::Vec3;

/// `SurfaceBuilder::Face`: a face of a solid element.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Face {
    /// Corner nodes in cyclic order (node-table indices); the fourth is unused for a triangle.
    pub nodes: [u32; 4],
    /// `num_nodes`: 3 or 4.
    pub num_nodes: usize,
    /// `center`: the center of the element.
    pub center: Vec3,
}

/// `ffrf_surface::SurfaceBuilder`: collects the faces of the solid elements, then builds the outer triangles.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SurfaceBuilder {
    faces: Vec<Face>,
}

impl SurfaceBuilder {
    /// Largest number of faces one builder holds: the surface of a component limited by the reduction.
    pub const MAX_FACES: usize = 1 << 20;

    /// `AddSolidFace`: a face with three or four corner nodes in cyclic order and the center of its element. `false`
    /// (and no change) for another node count, a non-finite center or a full builder.
    pub fn add_solid_face(&mut self, nodes: [u32; 4], num_nodes: usize, center: Vec3) -> bool {
        if !matches!(num_nodes, 3 | 4) || !center.is_finite() || self.faces.len() >= Self::MAX_FACES
        {
            return false;
        }
        self.faces.push(Face {
            nodes,
            num_nodes,
            center,
        });
        true
    }

    /// `AddTetrahedron`: the four faces of a tetrahedron from its corner nodes; face `f` holds the nodes
    /// `f + 1`, `f + 2`, `f + 3` (cyclic). `false` (and no change) for a node outside `positions`.
    pub fn add_tetrahedron(&mut self, nodes: [u32; 4], positions: &[[f64; 3]]) -> bool {
        if nodes.iter().any(|&n| n as usize >= positions.len())
            || self.faces.len() + 4 > Self::MAX_FACES
        {
            return false;
        }
        let mut center = Vec3::ZERO;
        for &n in &nodes {
            center += point(positions, n) / 4.;
        }
        if !center.is_finite() {
            return false;
        }
        for f in 0..4 {
            self.faces.push(Face {
                nodes: [
                    nodes[(f + 1) % 4],
                    nodes[(f + 2) % 4],
                    nodes[(f + 3) % 4],
                    0,
                ],
                num_nodes: 3,
                center,
            });
        }
        true
    }

    /// The faces added so far, in order.
    pub fn faces(&self) -> &[Face] {
        &self.faces
    }

    /// `Build`: the triangles of the outer faces, in the order of the faces, with quadrilaterals split in two
    /// (nodes 0, 1, 2 and 0, 2, 3 after the turn). `None` for a node outside `positions`.
    pub fn build(&self, positions: &[[f64; 3]]) -> Option<Vec<[u32; 3]>> {
        if self.faces.iter().any(|f| {
            f.nodes[..f.num_nodes]
                .iter()
                .any(|&n| n as usize >= positions.len())
        }) {
            return None;
        }
        let keys: Vec<[u32; 4]> = self
            .faces
            .iter()
            .map(|f| {
                let mut key = f.nodes;
                if f.num_nodes == 3 {
                    key[3] = u32::MAX;
                }
                key.sort_unstable();
                key
            })
            .collect();
        let mut order: Vec<usize> = (0..keys.len()).collect();
        order.sort_by_key(|&i| keys[i]);
        let mut outer = vec![false; keys.len()];
        for group in order.chunk_by(|&a, &b| keys[a] == keys[b]) {
            if let [only] = group {
                outer[*only] = true;
            }
        }
        let mut triangles = Vec::new();
        for (face, _) in self.faces.iter().zip(&outer).filter(|(_, &o)| o) {
            let mut nodes = face.nodes;
            let p: Vec<Vec3> = nodes[..face.num_nodes]
                .iter()
                .map(|&n| point(positions, n))
                .collect();
            let mut centroid = Vec3::ZERO;
            for &x in &p {
                centroid += x / face.num_nodes as f64;
            }
            let normal = if face.num_nodes == 3 {
                (p[1] - p[0]).cross(p[2] - p[0])
            } else {
                (p[2] - p[0]).cross(p[3] - p[1])
            };
            if normal.dot(centroid - face.center) < 0. {
                nodes[..face.num_nodes].reverse();
            }
            triangles.push([nodes[0], nodes[1], nodes[2]]);
            if face.num_nodes == 4 {
                triangles.push([nodes[0], nodes[2], nodes[3]]);
            }
        }
        Some(triangles)
    }
}

fn point(positions: &[[f64; 3]], n: u32) -> Vec3 {
    let [x, y, z] = positions[n as usize];
    Vec3::new(x, y, z)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_bad_faces_without_change() {
        let mut b = SurfaceBuilder::default();
        assert!(!b.add_solid_face([0, 1, 2, 3], 5, Vec3::ZERO));
        assert!(!b.add_solid_face([0, 1, 2, 3], 3, Vec3::X * f64::NAN));
        assert!(!b.add_tetrahedron([0, 1, 2, 9], &[[0.; 3]; 4]));
        assert!(b.faces().is_empty());
        assert!(b.add_solid_face([0, 1, 7, 0], 3, Vec3::ZERO));
        assert_eq!(b.build(&[[0.; 3]; 3]), None);
        assert_eq!(b.faces().len(), 1);
    }
}
