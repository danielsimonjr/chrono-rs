// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! One pass of Rivara longest-edge propagation as in RefineMeshEdges.
use super::{SplitValue, TriangleMesh};
use std::collections::BTreeSet;

/// Refined geometry and the child IDs marked for the next pass.
#[derive(Clone, Debug)]
pub struct RefinedMesh {
    pub mesh: TriangleMesh,
    pub marked: Vec<usize>,
    original: usize,
    edges: Vec<[usize; 2]>,
}

impl RefinedMesh {
    /// Canonical endpoints of each bisection, in new vertex order.
    pub fn splits(&self) -> &[[usize; 2]] {
        &self.edges
    }

    /// Append values for all new vertices in order or leave the input unchanged.
    pub fn interpolate<T: SplitValue>(&self, values: &mut Vec<T>) -> Option<()> {
        interpolate(self.original, &self.edges, values)
    }
}

pub(crate) fn interpolate<T: SplitValue>(
    original: usize,
    edges: &[[usize; 2]],
    values: &mut Vec<T>,
) -> Option<()> {
    if values.len() != original {
        return None;
    }
    values.try_reserve(edges.len()).ok()?;
    for &[a, b] in edges {
        let Some(v) = T::midpoint(values[a], values[b]) else {
            values.truncate(original);
            return None;
        };
        values.push(v);
    }
    Some(())
}

impl TriangleMesh {
    /// One conforming bisection pass, in input order. Pass the returned
    /// marks into another call for further refinement. At most 65536 splits.
    pub fn refine_edges(
        &self,
        marked: &[usize],
        max_length: f64,
        max_splits: usize,
    ) -> Option<RefinedMesh> {
        self.refine_edges_by(marked, max_length, max_splits, |a, b, m| {
            (m.vertices[b] - m.vertices[a]).norm_squared().sqrt()
        })
    }

    /// Generalized edge cost, evaluated on the current (partially refined)
    /// mesh with ascending endpoint IDs. Costs must be deterministic, finite
    /// and nonnegative. Returns None on nonmanifold input, cycles, paths over
    /// 1000 faces, more than 2^20 path visits or an exhausted split budget.
    pub fn refine_edges_by(
        &self,
        marked: &[usize],
        threshold: f64,
        max_splits: usize,
        cost: impl FnMut(usize, usize, &Self) -> f64,
    ) -> Option<RefinedMesh> {
        self.refine_with(marked, threshold, max_splits, cost, |_, _, _, _| Some(()))
    }

    // Notify a channel editor in insertion order with the original faces,
    // before their corner positions change.
    pub(super) fn refine_with(
        &self,
        marked: &[usize],
        threshold: f64,
        max_splits: usize,
        mut cost: impl FnMut(usize, usize, &Self) -> f64,
        mut split: impl FnMut(&Self, [usize; 2], usize, Option<usize>) -> Option<()>,
    ) -> Option<RefinedMesh> {
        const VISITS: usize = 1 << 20;
        if !threshold.is_finite() || threshold <= 0. || max_splits > 65536 || marked.len() > VISITS
        {
            return None;
        }
        let mut flagged = vec![false; self.faces.len()];
        for &i in marked {
            *flagged.get_mut(i)? = true;
        }
        let mut adj = self.edge_faces();
        if adj.values().any(|faces| faces.len() > 2) {
            return None;
        }
        let mut longest = |i: usize, mesh: &Self| {
            let mut best = ([0, 0], -1.);
            for k in 0..3 {
                let edge = mesh.edge_indices(i, k, true)?;
                let value = cost(edge[0], edge[1], mesh);
                if !value.is_finite() || value < 0. {
                    return None;
                }
                if value > best.1 {
                    best = (edge, value);
                }
            }
            Some(best)
        };
        let mut mesh = self.clone();
        let mut edges = Vec::new();
        let mut next = Vec::new();
        let mut visits = VISITS;
        let mut path = Vec::new();
        let mut active = BTreeSet::new();
        for &start in marked {
            path.clear();
            active.clear();
            active.insert(start);
            path.push(start);
            while let Some(&i) = path.last() {
                visits = visits.checked_sub(1)?;
                let (edge, length) = longest(i, &mesh)?;
                if length < threshold {
                    break;
                }
                let other = adj.get(&edge)?.iter().copied().find(|&id| id != i);
                if let Some(j) = other {
                    if longest(j, &mesh)?.0 != edge {
                        if path.len() >= 1000 || !active.insert(j) {
                            return None;
                        }
                        path.push(j);
                        continue;
                    }
                }
                // A terminal edge exactly at the threshold requires no work.
                // A predecessor of equal length cannot make progress either.
                if length == threshold {
                    break;
                }
                if edges.len() == max_splits {
                    return None;
                }
                path.pop();
                active.remove(&i);
                // Repair only the incident triangles' entries, including
                // neighboring wings that now reference appended children.
                for face in [Some(i), other].into_iter().flatten() {
                    for k in 0..3 {
                        let key = mesh.edge_indices(face, k, true)?;
                        let wing = adj.get_mut(&key)?;
                        wing.retain(|&f| f != face);
                        if wing.is_empty() {
                            adj.remove(&key);
                        }
                    }
                }
                split(&mesh, edge, i, other)?;
                let (first, second) = mesh.bisect(edge, i, other)?;
                edges.push(edge);
                for pair in [Some(first), second].into_iter().flatten() {
                    if flagged.get(pair[0]) == Some(&true) {
                        next.extend(pair);
                    }
                    for face in pair {
                        for k in 0..3 {
                            let wing = adj.entry(mesh.edge_indices(face, k, true)?).or_default();
                            if wing.len() == 2 {
                                return None;
                            }
                            wing.push(face);
                        }
                    }
                }
            }
        }
        Some(RefinedMesh {
            mesh,
            marked: next,
            original: self.vertices.len(),
            edges,
        })
    }
}
