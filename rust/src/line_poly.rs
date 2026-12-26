// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! ChLinePoly paths. Each edge has equal parameter duration, including
//! a closing edge if requested. Repeated points retain their intervals.
use crate::{
    geometry::{
        archive::{Node, Reader, Writer},
        AnyGeometry,
    },
    line_spline::Line,
    math::Vec3,
};

const MAX_BYTES: usize = 16 << 20;

#[derive(Clone, Debug, PartialEq)]
pub struct LinePoly {
    points: Vec<Vec3>,
    closed: bool,
}

impl LinePoly {
    pub const MAX_POINTS: usize = 65_536;

    pub fn new(points: Vec<Vec3>, closed: bool) -> Option<Self> {
        ((1..=Self::MAX_POINTS).contains(&points.len()) && points.iter().all(|p| p.is_finite()))
            .then_some(Self { points, closed })
    }

    pub fn points(&self) -> &[Vec3] {
        &self.points
    }

    pub fn degree(&self) -> usize {
        1
    }

    pub fn set_closed(&mut self, closed: bool) {
        self.closed = closed;
    }

    pub fn set_point(&mut self, i: usize, point: Vec3) -> bool {
        if i >= self.points.len() || !point.is_finite() {
            return false;
        }
        self.points[i] = point;
        true
    }

    /// Unnormalized one-sided difference as in ChLine::GetTangent.
    pub fn tangent(&self, t: f64) -> Option<Vec3> {
        self.finite_tangent(t)
    }

    /// Read a standalone version-zero ChArchiveOutJSON record named "line".
    pub fn from_archive(text: &str) -> Option<Self> {
        match AnyGeometry::of_class(text, MAX_BYTES, "line", "ChLinePoly")? {
            AnyGeometry::Poly(line) => Some(line),
            _ => None,
        }
    }

    /// Write the default standalone ChLinePoly layout with GCC type tags, at most 16 MiB.
    pub fn to_archive(&self) -> String {
        AnyGeometry::Poly(self.clone())
            .to_named_archive("line", MAX_BYTES)
            .expect("MAX_POINTS finite points stay below the limit")
    }

    /// The members of ChLinePoly itself.
    pub(crate) fn write(&self, w: &mut Writer) -> Option<()> {
        w.vectors("points", &self.points)?;
        w.raw("degree", 1);
        Some(())
    }

    pub(crate) fn read(r: &mut Reader, n: &Node, closed: bool) -> Option<Self> {
        (n.id("degree")? == 1).then_some(())?;
        Self::new(r.vectors(n, "points")?, closed)
    }
}

impl Line for LinePoly {
    fn evaluate(&self, t: f64) -> Option<Vec3> {
        if !t.is_finite() {
            return None;
        }
        let n = self.points.len();
        let u = t.clamp(0., 1.) * (n - usize::from(!self.closed)) as f64;
        let i = (u.floor() as usize).min(n - 1);
        let j = u.ceil() as usize % n;
        let w = u - i as f64;
        let p = self.points[i] * (1. - w) + self.points[j] * w;
        p.is_finite().then_some(p)
    }

    fn complexity(&self) -> usize {
        self.points.len()
    }

    fn is_closed(&self) -> bool {
        self.closed
    }

    /// ChLinePoly ignores the sampling factor and visits every corner.
    fn sampled_length(&self, _sampling: usize) -> Option<f64> {
        let n = self.points.len() - usize::from(!self.closed);
        if n == 0 {
            return Some(0.);
        }
        let mut t = 0.;
        let mut prev = self.points[0];
        let mut length = 0.;
        for _ in 0..n {
            t += 1. / n as f64;
            let next = self.evaluate(t)?;
            length += (next - prev).norm();
            prev = next;
        }
        length.is_finite().then_some(length)
    }
}
