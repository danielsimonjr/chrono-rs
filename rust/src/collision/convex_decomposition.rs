//! `ChConvexDecomposition` and `ChConvexDecompositionVHACD`
//! (src/chrono/collision/ChConvexDecomposition.h): approximate a closed
//! triangle mesh by convex hulls. `ChConvexDecompositionHACDv2`, the older
//! library behind the same interface, is not ported.
use super::vhacd::{decompose, DecompositionParameters};
use crate::{
    cxx_text::general,
    math::Vec3,
    surface::{Triangle, TriangleMesh},
};
use std::fmt::Write;

/// One convex hull: its vertices and its triangles, wound outward.
#[derive(Clone, Debug, PartialEq)]
pub struct DecompositionHull {
    pub points: Vec<Vec3>,
    pub triangles: Vec<[u32; 3]>,
}

/// `ChConvexDecompositionVHACD`.
#[derive(Clone, Debug, Default)]
pub struct ConvexDecomposition {
    points: Vec<Vec3>,
    parameters: DecompositionParameters,
    hulls: Vec<DecompositionHull>,
    compiled_quirks: bool,
    /// Hull pairs and merge costs that `VHACDImpl::Clean` keeps.
    stale_pairs: Vec<(u32, u32, f64)>,
}

impl ConvexDecomposition {
    /// Most triangles of one input mesh.
    pub const MAX_TRIANGLES: usize = 1 << 20;

    /// Most hull pairs that `compiled_quirks` keeps from earlier calls.
    pub const MAX_STALE_PAIRS: usize = 1 << 20;

    /// `Reset`: drop the triangles and the hulls; the parameters stay.
    pub fn reset(&mut self) {
        self.points.clear();
        self.hulls.clear();
    }

    /// Off by default: every `compute` starts with an empty merge queue, so
    /// one mesh and one set of parameters always give the same hulls. On:
    /// the queue keeps the pairs that earlier calls did not use, also across
    /// `reset`, as `VHACDImpl::Clean` (VHACD.h:7018) does in C++, so a later
    /// call can merge hulls at costs of an earlier mesh. Switching it off
    /// drops those pairs.
    pub fn set_compiled_quirks(&mut self, on: bool) {
        self.compiled_quirks = on;
        if !on {
            self.stale_pairs = Vec::new();
        }
    }

    pub fn compiled_quirks(&self) -> bool {
        self.compiled_quirks
    }

    /// Hull pairs kept for the next call with `compiled_quirks`.
    pub fn stale_pair_count(&self) -> usize {
        self.stale_pairs.len()
    }

    /// `AddTriangle`. The winding must point outward. False, with nothing
    /// added, for a non-finite corner or past `MAX_TRIANGLES`.
    pub fn add_triangle(&mut self, triangle: Triangle) -> bool {
        let ok =
            self.triangle_count() < Self::MAX_TRIANGLES && triangle.0.iter().all(|p| p.is_finite());
        if ok {
            self.points.extend(triangle.0);
        }
        ok
    }

    /// `AddTriangleMesh`. False, with nothing added, past `MAX_TRIANGLES`.
    pub fn add_mesh(&mut self, mesh: &TriangleMesh) -> bool {
        let ok = self.triangle_count() + mesh.faces().len() <= Self::MAX_TRIANGLES;
        if ok {
            let corners = mesh.faces().iter().flatten().map(|&i| mesh.vertices()[i]);
            self.points.extend(corners);
        }
        ok
    }

    /// Triangles added since the last `reset`.
    pub fn triangle_count(&self) -> usize {
        self.points.len() / 3
    }

    pub fn parameters(&self) -> DecompositionParameters {
        self.parameters
    }

    /// `SetParameters`. False, unchanged, for a value out of its range.
    pub fn set_parameters(&mut self, parameters: DecompositionParameters) -> bool {
        let ok = parameters.valid();
        if ok {
            self.parameters = parameters;
        }
        ok
    }

    /// `ComputeConvexDecomposition`: replace the hulls and return their
    /// number. Without triangles nothing changes and the result is zero.
    ///
    /// Repeated calls give the same hulls. In C++ a second call on one object
    /// can merge other hulls, because `VHACDImpl::Clean` (VHACD.h:7018) keeps
    /// the queue of merge costs of the first; `set_compiled_quirks` gives
    /// that result.
    pub fn compute(&mut self) -> usize {
        self.compute_within(usize::MAX).unwrap_or(0)
    }

    /// `compute` with at most `max_parts` parts before merging, which bounds
    /// the memory: merging keeps a cost for each pair of parts. None, with the
    /// previous hulls kept, if the splitting makes more, or with
    /// `compiled_quirks` if more than `MAX_STALE_PAIRS` pairs are kept.
    pub fn compute_within(&mut self, max_parts: usize) -> Option<usize> {
        if self.points.is_empty() {
            return Some(0);
        }
        if self.stale_pairs.len() > Self::MAX_STALE_PAIRS {
            return None;
        }
        let triangles: Vec<[u32; 3]> = (0..self.points.len() as u32)
            .step_by(3)
            .map(|i| [i, i + 1, i + 2])
            .collect();
        let mut stale = std::mem::take(&mut self.stale_pairs);
        let hulls = decompose(
            &self.points,
            &triangles,
            &self.parameters,
            max_parts,
            &mut stale,
        );
        if self.compiled_quirks {
            self.stale_pairs = stale;
        }
        self.hulls = hulls?
            .into_iter()
            .map(|(points, triangles)| DecompositionHull { points, triangles })
            .collect();
        Some(self.hulls.len())
    }

    /// `GetHullCount` and `GetConvexHullResult`.
    pub fn hulls(&self) -> &[DecompositionHull] {
        &self.hulls
    }

    /// `GetConvexHullResult` into a triangle mesh. None past the last hull.
    pub fn hull_mesh(&self, index: usize) -> Option<TriangleMesh> {
        let hull = self.hulls.get(index)?;
        let faces = hull.triangles.iter().map(|t| t.map(|i| i as usize));
        TriangleMesh::new(hull.points.clone(), faces.collect()).ok()
    }

    /// `GetConvexHullResult` into a vector: the three corners of every
    /// triangle in order. None past the last hull.
    pub fn hull_corners(&self, index: usize) -> Option<Vec<Vec3>> {
        let hull = self.hulls.get(index)?;
        let corners = hull.triangles.iter().flatten();
        Some(corners.map(|&i| hull.points[i as usize]).collect())
    }

    /// `WriteConvexHullsAsChullsFile`: nine digits, one block per hull.
    /// `HullPoints::read` reads the text back.
    pub fn to_chulls(&self) -> String {
        let mut out = String::from(
            "# Chrono convex hulls decomposition -- .chulls format (list of vertices)\n\n",
        );
        for index in 0..self.hulls.len() {
            let _ = writeln!(out, "hull_{index}");
            for p in self.hull_corners(index).unwrap_or_default() {
                let [x, y, z] = [p.x, p.y, p.z].map(|x| general(x, 9));
                let _ = writeln!(out, "{x} {y} {z}");
            }
            out.push('\n');
        }
        out
    }

    /// `WriteConvexHullsAsWavefrontObj`: nine digits, one group per hull.
    pub fn to_obj(&self) -> String {
        let mut out =
            String::from("# Chrono convex hulls decomposition -- Wavefront .obj format\n\n");
        let mut offset = 1;
        for (index, hull) in self.hulls.iter().enumerate() {
            let _ = writeln!(out, "g hull_{index}");
            for p in &hull.points {
                let [x, y, z] = [p.x, p.y, p.z].map(|x| general(x, 9));
                let _ = writeln!(out, "v {x} {y} {z}");
            }
            for t in &hull.triangles {
                let [a, b, c] = t.map(|i| i as usize + offset);
                let _ = writeln!(out, "f {a} {b} {c}");
            }
            offset += hull.points.len();
            out.push('\n');
        }
        out
    }
}
