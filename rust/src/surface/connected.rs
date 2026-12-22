// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Connectivity and geometry operations from ChTriangleMeshConnected.
//! These operate on indexed surfaces before constructing collision meshes.
use super::{BTreeMap, TriangleMesh, Vec3};
use crate::{composite::Tensor, eigen3::symmetric_eigen};

/// Canonically sorted vertex IDs and incident faces in mesh order.
/// On a nonmanifold edge, only the first two faces appear here.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct WingedEdge {
    pub vertices: [usize; 2],
    pub first: usize,
    pub second: Option<usize>,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Connectivity {
    /// First other face across edges AB, BC, CA. None on free boundaries.
    pub neighbors: Vec<[Option<usize>; 3]>,
    pub wings: Vec<WingedEdge>,
    /// Each edge has at most two incident triangles. Does not test
    /// vertex fans, winding, boundary closure or self-intersection.
    pub edge_manifold: bool,
}

#[derive(Clone, Debug)]
pub struct WeldedMesh {
    pub mesh: TriangleMesh,
    /// For every input vertex, its ID in the compact geometry.
    pub remap: Vec<usize>,
    pub merged: usize,
}

/// Oriented unit-density integrals. Reverse winding reverses all signs
/// except the center. The tensor is a symmetric row-major matrix.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MeshMassProperties {
    pub mass: f64,
    /// In the original mesh coordinates, even with non-unit scale.
    pub center: Vec3,
    pub inertia: Tensor,
}

impl TriangleMesh {
    /// Reproduce ComputeNeighbouringTriangleMap and the first two faces
    /// chosen by ComputeWingedEdges. Boundary inclusion only affects wings.
    /// Use [Self::edge_faces] for *all* faces at a nonmanifold edge.
    pub fn connectivity(&self, include_boundary: bool) -> Connectivity {
        let edges = self.edge_faces();
        let neighbors = self
            .faces
            .iter()
            .enumerate()
            .map(|(face, &[a, b, c])| {
                [(a, b), (b, c), (c, a)].map(|(u, v)| {
                    edges[&[u.min(v), u.max(v)]]
                        .iter()
                        .copied()
                        .find(|&f| f != face)
                })
            })
            .collect();
        let edge_manifold = edges.values().all(|ids| ids.len() <= 2);
        let wings = edges
            .into_iter()
            .filter(|(_, ids)| include_boundary || ids.len() > 1)
            .map(|(vertices, ids)| WingedEdge {
                vertices,
                first: ids[0],
                second: ids.get(1).copied(),
            })
            .collect();
        Connectivity {
            neighbors,
            wings,
            edge_manifold,
        }
    }

    /// RepairDuplicateVertices using the earliest retained representative
    /// strictly closer than tolerance. Tolerance zero never merges. Reject
    /// invalid thresholds, a collapsed face or more than 2^24 distance
    /// comparisons. Geometry only; remap any external attributes separately.
    pub fn welded(&self, tolerance: f64) -> Option<WeldedMesh> {
        let (vertices, remap) = self.weld_positions(tolerance)?;
        let merged = remap.len() - vertices.len();
        let faces = self
            .faces
            .iter()
            .map(|face| face.map(|i| remap[i]))
            .collect();
        Some(WeldedMesh {
            mesh: Self::new(vertices, faces).ok()?,
            remap,
            merged,
        })
    }

    pub(super) fn weld_positions(&self, tolerance: f64) -> Option<(Vec<Vec3>, Vec<usize>)> {
        let limit = tolerance * tolerance;
        if tolerance < 0. || !limit.is_finite() {
            return None;
        }
        if limit == 0. {
            return Some((self.vertices.clone(), (0..self.vertices.len()).collect()));
        }
        // The next power of two is at least as wide as the weld tolerance.
        // Division by it avoids drifting cell boundaries. Saturation at
        // extreme coordinate ratios can add candidates, never hide them.
        let width = f64::from_bits(((tolerance.to_bits() >> 52) + 1) << 52);
        let cell = |x: f64| (x / width).floor() as i64;
        let nearby = |i: i64| i.saturating_sub(1)..=i.saturating_add(1);
        let mut bins = BTreeMap::<[i64; 3], Vec<usize>>::new();
        let mut vertices: Vec<Vec3> = Vec::with_capacity(self.vertices.len());
        let mut remap = Vec::with_capacity(self.vertices.len());
        let mut budget = 1usize << 24;
        for &p in &self.vertices {
            let key = [cell(p.x), cell(p.y), cell(p.z)];
            let mut first = vertices.len();
            for x in nearby(key[0]) {
                for y in nearby(key[1]) {
                    for z in nearby(key[2]) {
                        let Some(ids) = bins.get(&[x, y, z]) else {
                            continue;
                        };
                        for &id in ids {
                            if id >= first {
                                break;
                            }
                            budget = budget.checked_sub(1)?;
                            if (p - vertices[id]).norm_squared() < limit {
                                first = id;
                                break;
                            }
                        }
                    }
                }
            }
            if first == vertices.len() {
                bins.entry(key).or_default().push(first);
                vertices.push(p);
            }
            remap.push(first);
        }
        Some((vertices, remap))
    }

    /// MakeOffset using a least-squares displacement along incident normals.
    /// Collinear faces pointing in the same direction count once. As in
    /// Chrono, this does not trim self-intersections or inverted triangles.
    /// Reject collapsed output faces and excessive normal comparisons.
    pub fn offset(&self, distance: f64) -> Option<Self> {
        if !distance.is_finite() {
            return None;
        }
        if distance == 0. {
            return Some(self.clone());
        }
        let mut incident = vec![Vec::<Vec3>::new(); self.vertices.len()];
        let mut budget = 1usize << 24;
        for (&face, n) in self.faces.iter().zip(self.face_normals()) {
            for i in face {
                let mut duplicate = false;
                for prev in &incident[i] {
                    budget = budget.checked_sub(1)?;
                    if (prev.dot(n) - 1.).abs() < 1e-4 {
                        duplicate = true;
                        break;
                    }
                }
                if !duplicate {
                    incident[i].push(n);
                }
            }
        }
        let mut vertices = self.vertices.clone();
        for (p, normals) in vertices.iter_mut().zip(incident) {
            *p += distance * offset_direction(&normals)?;
        }
        Self::new(vertices, self.faces.clone()).ok()
    }

    /// Unit-density ComputeMassProperties for a closed, consistently
    /// wound mesh, about the origin or centroid. Scale must be finite
    /// and positive. Chrono scales mass by s³ and inertia by s⁵, leaving
    /// center unchanged. No check for geometric self-intersections.
    pub fn mass_properties(&self, body_coords: bool, scale: f64) -> Option<MeshMassProperties> {
        if !self.is_closed() {
            return None;
        }
        self.mass_properties_unchecked(body_coords, scale)
    }

    /// [Self::mass_properties] without the closure test, as the C++ computes
    /// it. An open or repeated surface gives the signed integrals of its
    /// faces, so two coincident solids count twice. Use it for assets that the
    /// C++ models use as they are.
    pub fn mass_properties_unchecked(
        &self,
        body_coords: bool,
        scale: f64,
    ) -> Option<MeshMassProperties> {
        if !scale.is_finite() || scale <= 0. {
            return None;
        }
        // Signed tetrahedra about a nearby mesh vertex, not the world origin.
        let anchor = self.vertices[self.faces[0][0]];
        let mut mass = 0.;
        let mut moment = Vec3::ZERO;
        for face in &self.faces {
            let [a, b, c] = face.map(|i| self.vertices[i] - anchor);
            let m = a.dot(b.cross(c)) / 6.;
            mass += m;
            moment += (m / 4.) * (a + b + c);
        }
        if !mass.is_normal() {
            return None;
        }
        let local = moment / mass;
        let center = anchor + local;
        if !center.is_finite() {
            return None;
        }
        // Integrate second moments about the centroid to avoid subtracting
        // two nearly equal large tensors. Shift to the origin only on request.
        let mut second = [[0.; 3]; 3];
        for face in &self.faces {
            let [a, b, c] = face.map(|i| (self.vertices[i] - anchor) - local);
            let factor = a.dot(b.cross(c)) / 120.;
            for p in [a, b, c, a + b + c] {
                outer_add(&mut second, factor, p);
            }
        }
        if !body_coords {
            outer_add(&mut second, mass, center);
        }
        let s3 = scale * scale * scale;
        let s5 = s3 * scale * scale;
        let mass = mass * s3;
        if !mass.is_normal() || !s5.is_normal() {
            return None;
        }
        let mut inertia = second;
        for (i, row) in inertia.iter_mut().enumerate() {
            for (j, x) in row.iter_mut().enumerate() {
                *x = s5
                    * if i == j {
                        let a = (i + 1) % 3;
                        let b = (i + 2) % 3;
                        second[a][a] + second[b][b]
                    } else {
                        -second[i][j]
                    };
                if !x.is_finite() {
                    return None;
                }
            }
        }
        Some(MeshMassProperties {
            mass,
            center,
            inertia,
        })
    }
}

fn outer_add(t: &mut Tensor, factor: f64, v: Vec3) {
    let a = [v.x, v.y, v.z];
    for (i, row) in t.iter_mut().enumerate() {
        for (j, x) in row.iter_mut().enumerate() {
            *x += factor * (a[i] * a[j]);
        }
    }
}

fn offset_direction(normals: &[Vec3]) -> Option<Vec3> {
    match normals {
        [] => return Some(Vec3::ZERO),
        [n] => return Some(*n),
        _ => (),
    }
    // N has one normal per row. Nᵀ(NNᵀ)⁺1 = (NᵀN)⁺Nᵀ1.
    // Solve only a 3×3 eigensystem even at a high-valence vertex.
    let mut gram = [[0.; 3]; 3];
    let mut rhs = Vec3::ZERO;
    for &n in normals {
        outer_add(&mut gram, 1., n);
        rhs += n;
    }
    let (values, axes) = symmetric_eigen(gram)?;
    let cutoff = values[2] * f64::EPSILON * normals.len().max(3) as f64;
    let mut result = Vec3::ZERO;
    for (i, value) in values.into_iter().enumerate() {
        if value > cutoff {
            let axis = Vec3::new(axes[0][i], axes[1][i], axes[2][i]);
            result += axis * (axis.dot(rhs) / value);
        }
    }
    Some(result)
}
