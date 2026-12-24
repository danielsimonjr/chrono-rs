// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Conforming subdivision of independently indexed surface attributes.
use super::{ConnectedAsset, SplitValue, TriangleMesh, Vec3};

/// Geometry, channels, and the next set of marks after subdivision.
#[derive(Clone, Debug)]
pub struct RefinedAsset {
    pub asset: ConnectedAsset,
    pub marked: Vec<usize>,
    /// Endpoints in ascending order for each new geometric vertex.
    pub splits: Vec<[usize; 2]>,
}

type Row = [Option<usize>; 3];

/// Geometric corner slots corresponding to the two canonical endpoints.
/// Attribute indices need not have the same ordering or connectivity.
struct Corners {
    parent: usize,
    slots: [usize; 2],
}

fn channel<T: Copy>(
    edge: [usize; 2],
    faces: &[Corners],
    values: &mut Vec<T>,
    rows: &mut Vec<Row>,
    midpoint: impl Fn(T, T) -> Option<T>,
) -> Option<()> {
    if values.is_empty() {
        return Some(());
    }
    let mut append = |a: usize, b: usize| {
        let next = values.len();
        values.push(midpoint(values[a], values[b])?);
        Some(next)
    };
    if rows.is_empty() {
        append(edge[0], edge[1])?;
        return Some(());
    }
    let mut prior = None;
    for &Corners {
        parent,
        slots: [i, j],
    } in faces
    {
        let mut child = rows[parent];
        let middle = if let (Some(a), Some(b)) = (child[i], child[j]) {
            // Slots already follow the same geometric endpoints on both faces.
            // Swapping the attribute pair is itself a discontinuity.
            let key = (a, b);
            // Share the new index along a smooth edge, but never collapse
            // the two different endpoint pairs of a texture/normal seam.
            let id = match prior {
                Some((pair, id)) if pair == key => id,
                _ => append(a, b)?,
            };
            prior = Some((key, id));
            Some(id)
        } else {
            None
        };
        rows[parent][i] = middle;
        child[j] = middle;
        rows.push(child);
    }
    Some(())
}

impl ConnectedAsset {
    fn subdivide_channels(
        &mut self,
        mesh: &TriangleMesh,
        edge: [usize; 2],
        a: usize,
        b: Option<usize>,
    ) -> Option<()> {
        let faces = [Some(a), b]
            .into_iter()
            .flatten()
            .map(|parent| {
                let f = mesh.faces[parent];
                let slot = |id| f.iter().position(|&v| v == id);
                Some(Corners {
                    parent,
                    slots: [slot(edge[0])?, slot(edge[1])?],
                })
            })
            .collect::<Option<Vec<_>>>()?;
        channel(
            edge,
            &faces,
            &mut self.normals,
            &mut self.normal_indices,
            |a, b| Some(Vec3::midpoint(a, b)?.normalized()),
        )?;
        channel(edge, &faces, &mut self.uv, &mut self.uv_indices, |a, b| {
            Some([f64::midpoint(a[0], b[0]), f64::midpoint(a[1], b[1])])
        })?;
        channel(
            edge,
            &faces,
            &mut self.colors,
            &mut self.color_indices,
            |a, b| Some(std::array::from_fn(|k| (a[k] + b[k]) * 0.5)),
        )?;
        // Chrono passes auxiliary scalar and vector fields through
        // SplitEdge. Extend this to arbitrary postprocessing components.
        for prop in &mut self.vertex_properties {
            let width = prop.kind.width();
            let [i, j] = edge.map(|v| width * v);
            for k in 0..width {
                prop.data
                    .push(f64::midpoint(prop.data[i + k], prop.data[j + k]));
            }
        }
        for face in faces {
            if !self.material_indices.is_empty() {
                self.material_indices
                    .push(self.material_indices[face.parent]);
            }
            for prop in &mut self.face_properties {
                let width = prop.kind.width();
                let start = face.parent * width;
                prop.data.extend_from_within(start..start + width);
            }
        }
        Some(())
    }

    /// Split the local edge AB, BC or CA (0, 1 or 2) and its neighbor.
    /// Preserve distinct corner channels across seams. Return the children
    /// of the requested face first, followed by the neighbor's children.
    pub fn split_edge(&self, face: usize, edge: usize) -> Option<RefinedAsset> {
        if !self.is_valid() {
            return None;
        }
        let split = self.mesh.split_edge(face, edge)?;
        let mut asset = self.clone();
        asset.subdivide_channels(
            &self.mesh,
            split.edge,
            face,
            split.second.map(|pair| pair[0]),
        )?;
        asset.mesh = split.mesh;
        let mut marked = split.first.to_vec();
        if let Some(second) = split.second {
            marked.extend(second);
        }
        asset.is_valid().then_some(RefinedAsset {
            asset,
            marked,
            splits: vec![split.edge],
        })
    }

    /// One longest-edge propagation pass using the geometry-only rules
    /// of [TriangleMesh::refine_edges]. Vertex properties are numeric
    /// samples, averaged componentwise (including quaternion components).
    /// Material IDs and face fields are inherited. Missing endpoint
    /// attributes give a missing midpoint on that side of the edge.
    pub fn refine_edges(
        &self,
        marked: &[usize],
        max_length: f64,
        max_splits: usize,
    ) -> Option<RefinedAsset> {
        self.refine_edges_by(marked, max_length, max_splits, |a, b, m| {
            (m.vertices[b] - m.vertices[a]).norm_squared().sqrt()
        })
    }

    /// Refine with the same deterministic edge cost as
    /// [TriangleMesh::refine_edges_by], retaining authored channels.
    pub fn refine_edges_by(
        &self,
        marked: &[usize],
        threshold: f64,
        max_splits: usize,
        cost: impl FnMut(usize, usize, &TriangleMesh) -> f64,
    ) -> Option<RefinedAsset> {
        if !self.is_valid() {
            return None;
        }
        let mut asset = self.clone();
        let result =
            self.mesh
                .refine_with(marked, threshold, max_splits, cost, |mesh, edge, a, b| {
                    asset.subdivide_channels(mesh, edge, a, b)
                })?;
        let splits = result.splits().to_vec();
        asset.mesh = result.mesh;
        asset.is_valid().then_some(RefinedAsset {
            asset,
            marked: result.marked,
            splits,
        })
    }
}
