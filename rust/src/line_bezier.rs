// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! ChLineBezier adapts an existing ChBezierCurve to the shared ChLine API.
use crate::{curve::BezierCurve, geometry::Aabb, line_spline::Line, math::Vec3};
use std::sync::Arc;

/// Clones share an immutable path. The line wrapper itself is always open,
/// even if the supplied path already includes a closing segment.
#[derive(Clone, Debug)]
pub struct LineBezier(Arc<BezierCurve>);

impl LineBezier {
    pub fn new(path: impl Into<Arc<BezierCurve>>) -> Self {
        Self(path.into())
    }

    /// Read the contents of a Chrono three- or nine-column path file.
    pub fn parse(text: &str) -> Option<Self> {
        Some(Self::new(BezierCurve::parse(text, false)?))
    }

    pub fn path(&self) -> &BezierCurve {
        &self.0
    }

    /// ChLineBezier::GetBoundingBox bounds only the knots. Handles and
    /// intermediate curve points may fall outside this box.
    pub fn knot_bounds(&self) -> Aabb {
        let mut bounds = Aabb::default();
        for point in self.0.points() {
            bounds.include(point);
        }
        bounds
    }

    /// Unnormalized ChLine difference in global parameter coordinates.
    pub fn tangent(&self, t: f64) -> Option<Vec3> {
        self.finite_tangent(t)
    }
}

impl Line for LineBezier {
    fn evaluate(&self, t: f64) -> Option<Vec3> {
        let p = self.0.sample(t)?.position;
        p.is_finite().then_some(p)
    }

    fn complexity(&self) -> usize {
        self.0.knots().len()
    }
    fn is_closed(&self) -> bool {
        false
    }
}
