//! `ChConvexDecomposition`, `ChConvexDecompositionVHACD` and
//! `ChConvexDecompositionHACDv2`
//! (src/chrono/collision/ChConvexDecomposition.h): approximate a closed
//! triangle mesh by convex hulls.
use super::hacd::{self, HacdParameters};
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

impl DecompositionHull {
    /// The hull as a mesh. None if it is not a valid one.
    fn mesh(&self) -> Option<TriangleMesh> {
        let faces = self.triangles.iter().map(|t| t.map(|i| i as usize));
        TriangleMesh::new(self.points.clone(), faces.collect()).ok()
    }
}

/// Add the corners of a mesh, unless that makes more than `most` triangles.
fn push_mesh(points: &mut Vec<Vec3>, mesh: &TriangleMesh, most: usize) -> bool {
    let ok = points.len() / 3 + mesh.faces().len() <= most;
    if ok {
        let corners = mesh.faces().iter().flatten().map(|&i| mesh.vertices()[i]);
        points.extend(corners);
    }
    ok
}

/// A coordinate line with nine digits, as `std::setprecision(9)`.
fn write_point(out: &mut String, start: &str, p: Vec3) {
    let [x, y, z] = [p.x, p.y, p.z].map(|x| general(x, 9));
    let _ = writeln!(out, "{start}{x} {y} {z}");
}

/// `WriteConvexHullsAsChullsFile` of the points of each hull.
fn chulls_text(hulls: impl Iterator<Item = Vec<Vec3>>) -> String {
    let mut out = String::from(
        "# Chrono convex hulls decomposition -- .chulls format (list of vertices)\n\n",
    );
    for (index, points) in hulls.enumerate() {
        let _ = writeln!(out, "hull_{index}");
        for p in points {
            write_point(&mut out, "", p);
        }
        out.push('\n');
    }
    out
}

/// `WriteConvexHullsAsWavefrontObj`.
fn obj_text(hulls: &[DecompositionHull]) -> String {
    let mut out = String::from("# Chrono convex hulls decomposition -- Wavefront .obj format\n\n");
    let mut offset = 1;
    for (index, hull) in hulls.iter().enumerate() {
        let _ = writeln!(out, "g hull_{index}");
        for &p in &hull.points {
            write_point(&mut out, "v ", p);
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
        push_mesh(&mut self.points, mesh, Self::MAX_TRIANGLES)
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
        self.hulls.get(index)?.mesh()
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
        chulls_text((0..self.hulls.len()).map_while(|i| self.hull_corners(i)))
    }

    /// `WriteConvexHullsAsWavefrontObj`: nine digits, one group per hull.
    pub fn to_obj(&self) -> String {
        obj_text(&self.hulls)
    }
}

/// `ChConvexDecompositionHACDv2`: the older method, which joins the faces of
/// the mesh instead of filling it with voxels. Hull coordinates are in single
/// precision. The C++ `verbose` argument, which prints progress, has no
/// counterpart.
#[derive(Clone, Debug, Default)]
pub struct ConvexDecompositionHacd {
    points: Vec<Vec3>,
    parameters: HacdParameters,
    hulls: Vec<DecompositionHull>,
    compiled_quirks: bool,
}

impl ConvexDecompositionHacd {
    /// Most triangles of one input mesh.
    pub const MAX_TRIANGLES: usize = 1 << 20;

    /// Largest absolute coordinate; the C++ library starts its searches for
    /// extreme points from this value.
    pub const MAX_COORDINATE: f64 = 1e10;

    /// `Reset`: drop the triangles and the hulls. As in C++ the parameters
    /// return to their defaults, except `fuse_tolerance`.
    pub fn reset(&mut self) {
        self.points.clear();
        self.hulls.clear();
        self.parameters = HacdParameters {
            fuse_tolerance: self.parameters.fuse_tolerance,
            ..HacdParameters::default()
        };
    }

    /// Off by default. On: two defects of the compiled library.
    /// - The exact test for the side of a face uses damaged numbers
    ///   (dgGoogol.cpp, `NormalizeMantissa`), which can give other hulls
    ///   where points nearly lie in one plane.
    /// - A part without volume gives a hull without points (HACD.cpp,
    ///   `performHACD`) instead of none. C++ reads memory that it does not
    ///   own when it merges one; here its box is the origin, so such a merge
    ///   can differ.
    ///
    /// Not reproduced: C++ loses all hulls if the pair to merge has no hull
    /// with `max_hull_vertices` vertices (MergeHulls.cpp, `combineHulls`).
    /// Here the merging ends. No input that does this is known.
    pub fn set_compiled_quirks(&mut self, on: bool) {
        self.compiled_quirks = on;
    }

    pub fn compiled_quirks(&self) -> bool {
        self.compiled_quirks
    }

    /// `AddTriangle`. The winding must point outward. False, with nothing
    /// added, for a coordinate that is not finite or beyond
    /// `MAX_COORDINATE`, or past `MAX_TRIANGLES`.
    pub fn add_triangle(&mut self, triangle: Triangle) -> bool {
        let ok = self.triangle_count() < Self::MAX_TRIANGLES
            && triangle.0.iter().all(|&p| Self::accepts(p));
        if ok {
            self.points.extend(triangle.0);
        }
        ok
    }

    /// `AddTriangleMesh`. False, with nothing added, as for `add_triangle`.
    pub fn add_mesh(&mut self, mesh: &TriangleMesh) -> bool {
        mesh.vertices().iter().all(|&p| Self::accepts(p))
            && push_mesh(&mut self.points, mesh, Self::MAX_TRIANGLES)
    }

    fn accepts(p: Vec3) -> bool {
        [p.x, p.y, p.z]
            .iter()
            .all(|x| x.abs() <= Self::MAX_COORDINATE)
    }

    /// Triangles added since the last `reset`.
    pub fn triangle_count(&self) -> usize {
        self.points.len() / 3
    }

    pub fn parameters(&self) -> HacdParameters {
        self.parameters
    }

    /// `SetParameters`. False, unchanged, for a value out of its range.
    pub fn set_parameters(&mut self, parameters: HacdParameters) -> bool {
        let ok = parameters.valid();
        if ok {
            self.parameters = parameters;
        }
        ok
    }

    /// `ComputeConvexDecomposition`: replace the hulls and return their
    /// number, zero without triangles. A flat group of faces gives no hull.
    /// None, with the previous hulls kept, for a mesh that needs more than
    /// 1024 copies or 2^20 copied points to give every face its own edges, or
    /// whose hulls cannot be connected to closed surfaces, where C++ follows
    /// a null pointer.
    ///
    /// The lengths of the library are absolute: triangles with sides below
    /// about 0.001 can get lost, so scale a small mesh up first.
    pub fn compute(&mut self) -> Option<usize> {
        self.compute_within(usize::MAX)
    }

    /// `compute` with at most `max_parts` hulls before merging, which bounds
    /// the memory: merging keeps a volume for each pair of hulls. None, with
    /// the previous hulls kept, for more.
    pub fn compute_within(&mut self, max_parts: usize) -> Option<usize> {
        self.hulls = hacd::decompose(
            &self.points,
            &self.parameters,
            max_parts,
            self.compiled_quirks,
        )?;
        Some(self.hulls.len())
    }

    /// `GetHullCount` and `GetConvexHullResult`. Into a vector C++ gives the
    /// `points` of a hull here, not the corners of its triangles.
    pub fn hulls(&self) -> &[DecompositionHull] {
        &self.hulls
    }

    /// `GetConvexHullResult` into a triangle mesh. None past the last hull.
    pub fn hull_mesh(&self, index: usize) -> Option<TriangleMesh> {
        self.hulls.get(index)?.mesh()
    }

    /// `WriteConvexHullsAsChullsFile`: the vertices of each hull with nine
    /// digits. `HullPoints::read` reads the text back.
    pub fn to_chulls(&self) -> String {
        chulls_text(self.hulls.iter().map(|h| h.points.clone()))
    }

    /// `WriteConvexHullsAsWavefrontObj`: nine digits, one group per hull.
    pub fn to_obj(&self) -> String {
        obj_text(&self.hulls)
    }
}
