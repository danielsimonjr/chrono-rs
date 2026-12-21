//! Tessellate regular rational patches inside polygonal parameter contours.
use super::{NurbsSurface, Vec3};
use crate::surface::{planar, TriangleMesh};
use std::collections::BTreeMap;

const MAX_POINTS: usize = 4096;
const MAX_TRIANGLES: usize = 65_536;
const UNIT: [[f64; 2]; 4] = [[0., 0.], [1., 0.], [1., 1.], [0., 1.]];

/// Shared indices for positions, analytic normals and normalized parameters.
#[derive(Clone, Debug)]
pub struct SurfaceMesh {
    pub mesh: TriangleMesh,
    pub uv: Vec<[f64; 2]>,
    pub normals: Vec<Vec3>,
}

// Classify by contour index, independent of supplied winding.
fn boundary(loops: &[Vec<[f64; 2]>]) -> Option<(Vec<Vec3>, Vec<Vec<usize>>)> {
    let mut vertices = vec![];
    let mut rings = vec![];
    for i in 0..loops.len().max(1) {
        let path = loops.get(i).map_or(&UNIT[..], Vec::as_slice);
        if path.len() < 3 || path.len() > MAX_POINTS - vertices.len() {
            return None;
        }
        let first = vertices.len();
        for &[u, v] in path {
            if !(0.0..=1.).contains(&u) || !(0.0..=1.).contains(&v) {
                return None;
            }
            vertices.push(Vec3::new(u, v, 0.));
        }
        let mut area = 0.;
        let points = &vertices[first..];
        for j in 0..points.len() {
            let a = points[j];
            let b = points[(j + 1) % points.len()];
            let c = points[(j + 2) % points.len()];
            if a == b || ((b - a).cross(c - b).z == 0. && (b - a).dot(c - b) < 0.) {
                return None;
            }
            area += (a - points[0]).cross(b - points[0]).z;
        }
        let mut ring = (first..vertices.len()).collect::<Vec<_>>();
        if (area < 0.) != (i > 0) {
            ring.reverse();
        }
        rings.push(ring);
    }
    Some((vertices, rings))
}

impl NurbsSurface {
    /// Trim in normalized UV space. Supply the outer polygon followed by
    /// disjoint holes, in either winding, without repeating the first vertex.
    /// Empty input covers the unit square. Each level splits all triangles in
    /// four along shared UV midpoints. Reverse flips winding and normals.
    ///
    /// Rejects crossing or ambiguous contours, discontinuous patches, singular
    /// samples, collapsed triangles and excessive work. Limits are 4096 input
    /// points, 65536 triangles and a degree-dependent evaluation budget.
    /// This is uniform refinement, with no bound on world-space chord error.
    pub fn tessellate(
        &self,
        loops: &[Vec<[f64; 2]>],
        levels: usize,
        reverse: bool,
    ) -> Option<SurfaceMesh> {
        if levels > 7 {
            return None;
        }
        // A full-multiplicity internal knot could bridge disconnected sheets.
        for basis in [&self.u, &self.v] {
            let [lo, hi] = basis.domain();
            if basis
                .knots()
                .windows(basis.degree() + 1)
                .any(|k| k[0] > lo && k[0] < hi && k[0] == k[basis.degree()])
            {
                return None;
            }
        }
        let (mut params, rings) = boundary(loops)?;
        let mut faces = vec![];
        planar::triangulate(&params, rings, Vec3::Z, &mut faces, &mut (1 << 24))?;
        if faces.len() > MAX_TRIANGLES >> (2 * levels) {
            return None;
        }
        for _ in 0..levels {
            let mut mid = BTreeMap::new();
            let mut midpoint = |i: usize, j: usize| {
                *mid.entry((i.min(j), i.max(j))).or_insert_with(|| {
                    params.push((params[i] + params[j]) * 0.5);
                    params.len() - 1
                })
            };
            let mut refined = Vec::with_capacity(faces.len() * 4);
            for [a, b, c] in faces {
                let (d, e, f) = (midpoint(a, b), midpoint(b, c), midpoint(c, a));
                refined.extend([[a, d, f], [d, b, e], [f, e, c], [d, e, f]]);
            }
            faces = refined;
        }
        let cost = (self.u.degree() + self.v.degree() + 2).pow(2);
        if params.len() > (1 << 26) / cost {
            return None;
        }
        let mut uv = Vec::with_capacity(params.len());
        let mut points = Vec::with_capacity(params.len());
        let mut normals = Vec::with_capacity(params.len());
        for t in &params {
            let [p, du, dv, ..] = self.sample(t.x, t.y, 1)?;
            let n = Self::unit_normal(du, dv)?;
            uv.push([t.x, t.y]);
            points.push(p);
            normals.push(if reverse { -n } else { n });
        }
        for face in &mut faces {
            let [a, b, c] = face.map(|i| params[i]);
            if (b - a).cross(c - a).z <= 0. {
                return None;
            }
            if reverse {
                face.swap(1, 2);
            }
        }
        let mesh = TriangleMesh::new(points, faces).ok()?;
        if !mesh.area().is_finite() || !mesh.signed_volume().is_finite() {
            return None;
        }
        Some(SurfaceMesh { mesh, uv, normals })
    }
}
