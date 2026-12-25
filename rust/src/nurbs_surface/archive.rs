//! ChSurfaceNurbs v0 with ChMatrix_dense_version_tag v1 in row-major order.
use super::NurbsSurface;
use crate::geometry::{
    archive::{Node, Reader, Writer},
    AnyGeometry,
};

const LIMIT: usize = 65_536;
const MAX_BYTES: usize = 16 << 20;

impl NurbsSurface {
    /// Standalone C++ "patch" value with GCC version labels. The type string
    /// is NONE because ChSurfaceNurbs inherits ChGeometry::GetType.
    pub fn from_archive(text: &str) -> Option<Self> {
        match AnyGeometry::of_class(text, MAX_BYTES, "patch", "ChSurfaceNurbs")? {
            AnyGeometry::Surface(surface) => Some(surface),
            _ => None,
        }
    }

    /// Emit the standalone layout, with only the first dense matrix tagged.
    /// Archives are limited to 65,536 controls and 16 MiB.
    pub fn to_archive(&self) -> Option<String> {
        AnyGeometry::Surface(self.clone()).to_named_archive("patch", MAX_BYTES)
    }

    /// The members of ChSurface and ChSurfaceNurbs.
    pub(crate) fn write(&self, w: &mut Writer) -> Option<()> {
        (self.points.len() <= LIMIT).then_some(())?;
        let size = self.size();
        w.raw("wireframe", self.wireframe);
        w.matrix("m_points", size, |w| w.vectors("data", &self.points))?;
        w.matrix("m_weights", size, |w| w.numbers("data", self.weights()))?;
        w.column("m_knots_u", self.u.knots())?;
        w.column("m_knots_v", self.v.knots())?;
        w.raw("m_p_u", self.u.degree());
        w.raw("m_p_v", self.v.degree());
        Some(())
    }

    pub(crate) fn read(r: &mut Reader, n: &Node) -> Option<Self> {
        let degrees = [n.id("m_p_u")? as usize, n.id("m_p_v")? as usize];
        let ([rows, columns], points) = r.matrix(n, "m_points", |r, n| r.vectors(n, "data"))?;
        if !degrees.iter().all(|d| (1..=128).contains(d))
            || rows <= degrees[0]
            || columns <= degrees[1]
            || points.len() > LIMIT
        {
            return None;
        }
        let (size, weights) = r.matrix(n, "m_weights", |_, n| n.numbers("data"))?;
        (size == [rows, columns]).then_some(())?;
        let knots = [
            Some(r.column(n, "m_knots_u")?),
            Some(r.column(n, "m_knots_v")?),
        ];
        let mut surface = Self::new(degrees, size, points, knots, Some(weights))?;
        surface.set_wireframe(n.boolean("wireframe")?);
        Some(surface)
    }
}
