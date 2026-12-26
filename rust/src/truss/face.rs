//! Bilateral XYZ point attachment following ChLinkNodeFace.
use crate::{
    fea::{Error, Mesh},
    math::Vec3,
};

/// Attach a node to a material point of an oriented triangle.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FaceLink {
    /// Attached node, distinct from all face vertices.
    pub node: usize,
    /// Vertex order defines the positive normal by the right-hand rule.
    pub face: [usize; 3],
    /// Weights of vertices two and three. The first weight is 1 − s2 − s3.
    /// Extrapolation outside the triangle is permitted.
    pub area: [f64; 2],
    /// Signed distance along the current unit normal, in metres.
    pub offset: f64,
}

impl FaceLink {
    /// Return the world gap and the XYZ columns of each face vertex's
    /// Jacobian block. The attached node's block is the identity.
    pub(crate) fn evaluate(&self, mesh: &Mesh) -> Result<(Vec3, [[Vec3; 3]; 3]), Error> {
        self.evaluate_nodes(&mesh.nodes)
    }

    pub(crate) fn evaluate_nodes(
        &self,
        nodes: &[crate::fea::Node],
    ) -> Result<(Vec3, [[Vec3; 3]; 3]), Error> {
        let [i, j, k] = self.face;
        let [s2, s3] = self.area;
        if self.face.contains(&self.node)
            || i == j
            || j == k
            || i == k
            || !s2.is_finite()
            || !s3.is_finite()
            || !self.offset.is_finite()
        {
            return Err(Error::InvalidProjection);
        }
        let position = |id: usize| nodes.get(id).map(|n| n.position).ok_or(Error::InvalidNode);
        let point = position(self.node)?;
        let (a, b, c) = (position(i)?, position(j)?, position(k)?);
        let u = b - a;
        let v = c - a;
        let cross = u.cross(v);
        let length = cross.norm();
        if !length.is_finite() {
            return Err(Error::NonFinite);
        }
        if length == 0. {
            return Err(Error::InvalidProjection);
        }
        let n = cross / length;
        let weights = [1. - s2 - s3, s2, s3];
        let gap = point - a * weights[0] - b * s2 - c * s3 - n * self.offset;

        // Differentiating n·u = n·v = 0 and n·n = 1 gives
        // dn = -grad(s_i) (n·dp_i) for a displacement of vertex i.
        let shifts = if self.offset == 0. {
            [Vec3::ZERO; 3]
        } else {
            let g2 = v.cross(n) / length;
            let g3 = n.cross(u) / length;
            [-g2 - g3, g2, g3].map(|g| g * self.offset)
        };
        let blocks: [[Vec3; 3]; 3] = std::array::from_fn(|i| {
            [Vec3::X, Vec3::Y, Vec3::Z].map(|axis| shifts[i] * n.dot(axis) - axis * weights[i])
        });
        if !gap.is_finite() || blocks.iter().flatten().any(|v| !v.is_finite()) {
            return Err(Error::NonFinite);
        }
        Ok((gap, blocks))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const LINK: FaceLink = FaceLink {
        node: 3,
        face: [0, 1, 2],
        area: [-0.25, 0.75],
        offset: -0.375,
    };

    fn mesh() -> Mesh {
        let mut mesh = Mesh::default();
        for p in [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z] {
            mesh.add_node(p, false).unwrap();
        }
        mesh
    }

    #[test]
    fn signed_gap_and_rotating_face_columns() {
        let mut mesh = mesh();
        let (gap, _) = LINK.evaluate(&mesh).unwrap();
        assert_eq!(gap, Vec3::new(0.25, -0.75, 1.375));
        mesh.set_positions(&[
            (0, Vec3::new(0.2, -0.1, 0.75)),
            (1, Vec3::new(1.3, 0.5, 0.2)),
            (2, Vec3::new(-0.3, 1.2, 0.9)),
        ])
        .unwrap();
        let h = 1e-6;
        for offset in [0., LINK.offset, 0.5] {
            let link = FaceLink { offset, ..LINK };
            let (_, blocks) = link.evaluate(&mesh).unwrap();
            for (id, block) in link.face.into_iter().zip(blocks) {
                let p = mesh.node(id).unwrap().position;
                for (axis, column) in [Vec3::X, Vec3::Y, Vec3::Z].into_iter().zip(block) {
                    mesh.set_position(id, p + axis * h).unwrap();
                    let plus = link.evaluate(&mesh).unwrap().0;
                    mesh.set_position(id, p - axis * h).unwrap();
                    let minus = link.evaluate(&mesh).unwrap().0;
                    mesh.set_position(id, p).unwrap();
                    assert!(((plus - minus) / (2. * h) - column).norm() < 1e-9);
                }
            }
        }
    }

    #[test]
    fn rejects_invalid_and_collapsed_faces() {
        let mut mesh = mesh();
        for link in [
            FaceLink { node: 4, ..LINK },
            FaceLink { node: 1, ..LINK },
            FaceLink {
                face: [0, 2, 2],
                ..LINK
            },
            FaceLink {
                area: [f64::NAN, 0.],
                ..LINK
            },
            FaceLink {
                offset: f64::INFINITY,
                ..LINK
            },
        ] {
            assert!(link.evaluate(&mesh).is_err());
        }
        mesh.set_position(2, Vec3::X * 2.).unwrap();
        assert_eq!(LINK.evaluate(&mesh), Err(Error::InvalidProjection));
    }
}
