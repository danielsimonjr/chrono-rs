//! Channel-aware repair of indexed geometry before building a collider.
use super::{ConnectedAsset, MeshProperty, TriangleMesh, Vec3};
use std::collections::BTreeSet;

/// All destructive changes beyond the requested vertex weld are opt-in.
#[derive(Debug, Default, Clone, Copy)]
pub struct RepairOptions {
    /// Discard zero-area faces introduced by the weld. Otherwise reject them.
    pub drop_collapsed: bool,
    /// Keep the first copy of cyclic rotations of the same index triple.
    /// Reversed faces are distinct.
    pub drop_duplicates: bool,
    /// Orient each edge-connected component consistently. Preserve its
    /// first face on an open component. Require positive signed volume
    /// for each closed component, treating nested shells independently.
    pub orient: bool,
}

/// Face ID lists always use original, pre-repair indices.
#[derive(Debug, Clone)]
pub struct MeshRepair {
    pub asset: ConnectedAsset,
    pub merged: usize,
    /// Original vertex ID to compact vertex ID.
    pub remap: Vec<usize>,
    /// Result face ID to original face ID.
    pub kept: Vec<usize>,
    pub collapsed: Vec<usize>,
    pub duplicates: Vec<usize>,
    pub flipped: Vec<usize>,
}

fn directed([a, b, c]: [usize; 3]) -> [[usize; 2]; 3] {
    [[a, b], [b, c], [c, a]]
}

// Decide the sign after translating and scaling a single closed component.
// Reject volumes at the noise floor of the determinant sum.
fn negative(mesh: &TriangleMesh, component: &[usize], signs: &[Option<bool>]) -> Option<bool> {
    let origin = mesh.vertices[mesh.faces[component[0]][0]];
    let point = |id: usize| mesh.vertices[id] - origin;
    let scale = component
        .iter()
        .flat_map(|&f| mesh.faces[f])
        .map(|i| point(i).norm())
        .fold(0., f64::max);
    if !scale.is_finite() || scale == 0. {
        return None;
    }
    let (mut volume, mut magnitude) = (0., 0.);
    for &id in component {
        let [a, b, c] = mesh.faces[id].map(|i| point(i) / scale);
        let abs = |p: Vec3| Vec3::new(p.x.abs(), p.y.abs(), p.z.abs());
        let sign = if signs[id]? { -1. } else { 1. };
        volume += sign * a.dot(b.cross(c));
        let (x, y, z) = (abs(a), abs(b), abs(c));
        magnitude += x.dot(Vec3::new(
            y.y * z.z + y.z * z.y,
            y.z * z.x + y.x * z.z,
            y.x * z.y + y.y * z.x,
        ));
    }
    (volume.abs() > magnitude * (component.len() as f64 + 16.) * f64::EPSILON)
        .then_some(volume < 0.)
}

fn orient(mesh: &mut TriangleMesh) -> Option<Vec<bool>> {
    let edges = mesh.edge_faces();
    let mut signs = vec![None; mesh.faces.len()];
    let mut component = Vec::new();
    for root in 0..mesh.faces.len() {
        if signs[root].is_some() {
            continue;
        }
        signs[root] = Some(false);
        component.clear();
        component.push(root);
        let mut closed = true;
        let mut cursor = 0;
        while cursor < component.len() {
            let i = component[cursor];
            cursor += 1;
            for [a, b] in directed(mesh.faces[i]) {
                let adjacent = &edges[&[a.min(b), a.max(b)]];
                let j = match adjacent.as_slice() {
                    [_] => {
                        closed = false;
                        continue;
                    }
                    &[x, y] => {
                        if x == i {
                            y
                        } else {
                            x
                        }
                    }
                    _ => return None,
                };
                // Equal directed edges need opposite flip parity.
                let flip = signs[i]? ^ directed(mesh.faces[j]).contains(&[a, b]);
                match signs[j] {
                    Some(actual) if actual != flip => return None,
                    Some(_) => (),
                    None => {
                        signs[j] = Some(flip);
                        component.push(j);
                    }
                }
            }
        }
        if closed && negative(mesh, &component, &signs)? {
            for &i in &component {
                signs[i] = Some(!signs[i]?);
            }
        }
    }
    let flips = signs.into_iter().collect::<Option<Vec<_>>>()?;
    for (face, &flip) in mesh.faces.iter_mut().zip(&flips) {
        if flip {
            face.swap(1, 2);
        }
    }
    Some(flips)
}

fn select(fields: &mut [MeshProperty], ids: &[usize]) {
    for field in fields {
        let width = field.kind.width();
        let mut data = Vec::with_capacity(width * ids.len());
        for &id in ids {
            data.extend_from_slice(&field.data[id * width..(id + 1) * width]);
        }
        field.data = data;
    }
}

impl ConnectedAsset {
    /// Apply Chrono's first-match weld with strict distance tolerance.
    /// Preserve independently indexed values, promoting implicit channels
    /// to explicit corner rows on a merge. Numeric vertex properties follow
    /// the first representative. Authored normals travel with their corners,
    /// without changing their values. No self-intersection or cavity tests.
    pub fn repair(&self, tolerance: f64, options: RepairOptions) -> Option<MeshRepair> {
        if !self.is_valid() {
            return None;
        }
        let (vertices, remap) = self.mesh.weld_positions(tolerance)?;
        let merged = remap.len() - vertices.len();
        let mut seen = BTreeSet::new();
        let mut kept = Vec::new();
        let mut collapsed = Vec::new();
        let mut duplicates = Vec::new();
        let mut faces = Vec::new();
        for (i, &face) in self.mesh.faces.iter().enumerate() {
            let f = face.map(|v| remap[v]);
            let [a, b, c] = f.map(|v| vertices[v]);
            let n = (b - a).cross(c - a);
            if !n.is_finite() {
                return None;
            }
            if n.norm() < f64::MIN_POSITIVE {
                if !options.drop_collapsed {
                    return None;
                }
                collapsed.push(i);
                continue;
            }
            if options.drop_duplicates {
                let [a, b, c] = f;
                let canonical = f.min([b, c, a]).min([c, a, b]);
                if !seen.insert(canonical) {
                    duplicates.push(i);
                    continue;
                }
            }
            kept.push(i);
            faces.push(f);
        }
        let mut mesh = TriangleMesh::new(vertices, faces).ok()?;
        let flips = if options.orient {
            orient(&mut mesh)?
        } else {
            vec![false; kept.len()]
        };
        let flipped = kept
            .iter()
            .zip(&flips)
            .filter_map(|(&id, &flip)| flip.then_some(id))
            .collect();
        let mut asset = self.clone();
        asset.mesh = mesh;
        let rows = |count: usize, indices: &[[Option<usize>; 3]]| {
            if count == 0 || (merged == 0 && indices.is_empty()) {
                return vec![];
            }
            kept.iter()
                .zip(&flips)
                .map(|(&id, &flip)| {
                    let mut row = indices
                        .get(id)
                        .copied()
                        .unwrap_or_else(|| self.mesh.faces[id].map(Some));
                    if flip {
                        row.swap(1, 2);
                    }
                    row
                })
                .collect()
        };
        asset.normal_indices = rows(self.normals.len(), &self.normal_indices);
        asset.uv_indices = rows(self.uv.len(), &self.uv_indices);
        asset.color_indices = rows(self.colors.len(), &self.color_indices);
        if !self.material_indices.is_empty() {
            asset.material_indices = kept.iter().map(|&i| self.material_indices[i]).collect();
        }
        let mut first = Vec::with_capacity(asset.mesh.vertices.len());
        for (i, &id) in remap.iter().enumerate() {
            if id == first.len() {
                first.push(i);
            }
        }
        select(&mut asset.vertex_properties, &first);
        select(&mut asset.face_properties, &kept);
        asset.is_valid().then_some(MeshRepair {
            asset,
            merged,
            remap,
            kept,
            collapsed,
            duplicates,
            flipped,
        })
    }
}
