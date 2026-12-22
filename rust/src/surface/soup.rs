//! ChTriangleMeshSoup retains independent corners, winding, repeated faces
//! and degenerate triangles. Only conversion to an indexed mesh welds positions.
use super::{stl, ObjReport, Triangle, TriangleMesh, Vec3};
use crate::mbd_matrix::Matrix33;

/// A bounded, ordered list of finite triangles without connectivity.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct TriangleSoup(Vec<Triangle>);

impl TriangleSoup {
    pub const MAX_TRIANGLES: usize = 1 << 16;
    const MAX_BYTES: usize = 8 << 20;

    pub fn new(triangles: Vec<Triangle>) -> Option<Self> {
        (triangles.len() <= Self::MAX_TRIANGLES
            && triangles.iter().all(|t| t.0.iter().all(|p| p.is_finite())))
        .then_some(Self(triangles))
    }

    pub fn triangles(&self) -> &[Triangle] {
        &self.0
    }

    pub fn add_triangle(&mut self, triangle: Triangle) -> bool {
        if self.0.len() == Self::MAX_TRIANGLES || !triangle.0.iter().all(|p| p.is_finite()) {
            return false;
        }
        self.0.push(triangle);
        true
    }

    /// Update one face without affecting any other coincident corners.
    pub fn set_triangle(&mut self, index: usize, triangle: Triangle) -> bool {
        if index >= self.0.len() || !triangle.0.iter().all(|p| p.is_finite()) {
            return false;
        }
        self.0[index] = triangle;
        true
    }

    /// Include even degenerate corners. Empty soups have no bounds.
    /// Use the union of triangle bounds. The upstream inherited mesh method
    /// takes the minimum for both endpoints, leaving the maximum inverted.
    pub fn bounds(&self) -> Option<crate::geometry::Aabb> {
        let mut bounds = crate::geometry::Aabb::default();
        for triangle in &self.0 {
            for p in triangle.0 {
                bounds.include(p);
            }
        }
        (!self.0.is_empty()).then_some(bounds)
    }

    pub fn clear(&mut self) {
        self.0.clear();
    }

    /// Single-precision Wavefront positions, in Chrono's emitted face order.
    pub fn from_obj(text: &str) -> Option<Self> {
        if text.len() > Self::MAX_BYTES {
            return None;
        }
        let obj = ObjReport::read(text, false, false, 3 * Self::MAX_TRIANGLES, false).ok()?;
        if obj.indices.is_empty()
            || obj.indices.len() > Self::MAX_TRIANGLES
            || !obj.incomplete_lines.is_empty()
        {
            return None;
        }
        Self::new(
            obj.indices
                .into_iter()
                .map(|f| Triangle(f.map(|i| obj.vertices[i])))
                .collect(),
        )
    }

    /// OBJ appends. Invalid input or exceeding the triangle limit leaves the soup unchanged.
    pub fn load_obj(&mut self, text: &str) -> bool {
        let Some(next) = Self::from_obj(text) else {
            return false;
        };
        if self.0.len() + next.0.len() > Self::MAX_TRIANGLES {
            return false;
        }
        self.0.extend(next.0);
        true
    }

    /// Binary STL and the portable reader's ASCII STL subset. Facet attributes
    /// and stored normals do not change the ordering of vertices.
    pub fn from_stl(bytes: &[u8]) -> Option<Self> {
        if bytes.len() > Self::MAX_BYTES {
            return None;
        }
        let triangles = stl::triangles(bytes)?;
        if triangles.is_empty() {
            return None;
        }
        Self::new(triangles)
    }

    /// STL replaces the entire soup on success.
    pub fn load_stl(&mut self, bytes: &[u8]) -> bool {
        let Some(next) = Self::from_stl(bytes) else {
            return false;
        };
        *self = next;
        true
    }

    /// Apply a row-major linear map followed by translation. A singular map
    /// is valid for inspection. Nonfinite input or overflow rolls back.
    pub fn transform(&mut self, displacement: Vec3, linear: Matrix33) -> bool {
        if !displacement.is_finite() || !linear.0.iter().flatten().all(|v| v.is_finite()) {
            return false;
        }
        let next = self
            .0
            .iter()
            .map(|triangle| Triangle(triangle.0.map(|p| linear * p + displacement)))
            .collect();
        let Some(result) = Self::new(next) else {
            return false;
        };
        *self = result;
        true
    }

    /// Share identical positions using the same signed-zero convention as
    /// STL import. Reject empty meshes or any collapsed triangle.
    pub fn indexed(&self) -> Option<TriangleMesh> {
        stl::indexed(self.triangles())
    }
}
