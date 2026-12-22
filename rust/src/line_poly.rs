// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! ChLinePoly paths. Each edge has equal parameter duration, including
//! a closing edge if requested. Repeated points retain their intervals.
use crate::{line_spline::Line, math::Vec3, vehicle_json::Object};
use std::fmt::Write;

const POLY: &str = "_version_ChLinePoly";
const LINE: &str = "_version_N6chrono6ChLineE";
const GEO: &str = "_version_N6chrono10ChGeometryE";
const VECTOR: &str = "_version_N6chrono9ChVector3IdEE";
const KIND: &str = "ChGeometry__Type";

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
        let h = 1e-8;
        let (a, b) = if t > 0.5 { (t - h, t) } else { (t, t + h) };
        let v = (self.evaluate(b)? - self.evaluate(a)?) * (1. / h);
        v.is_finite().then_some(v)
    }

    /// Read a standalone version-zero ChArchiveOutJSON record named "line".
    pub fn from_archive(text: &str) -> Option<Self> {
        if text.len() > 16 * 1024 * 1024 {
            return None;
        }
        let root = Object::parse_archive(text)?;
        let o = root.object("line")?;
        if !root.only_keys(&["line"])
            || !o.only_keys(&[
                POLY,
                LINE,
                GEO,
                KIND,
                "closed",
                "complexityU",
                "points",
                "degree",
            ])
            || o.id(POLY)? != 0
            || o.id(LINE)? != 0
            || o.id(GEO)? != 0
            || o.string(KIND)? != "LINE_POLY"
            || o.id("degree")? != 1
            || o.id("complexityU")? != 2
        {
            return None;
        }
        let ps = o.objects("points")?;
        if ps.len() > Self::MAX_POINTS {
            return None;
        }
        let mut points = Vec::with_capacity(ps.len());
        for (i, p) in ps.iter().enumerate() {
            let valid = if i == 0 {
                p.id(VECTOR)? == 0 && p.only_keys(&[VECTOR, "x", "y", "z"])
            } else {
                p.only_keys(&["x", "y", "z"])
            };
            if !valid {
                return None;
            }
            points.push(Vec3::new(p.number("x")?, p.number("y")?, p.number("z")?));
        }
        Self::new(points, o.boolean("closed")?)
    }

    /// Write the default standalone ChLinePoly layout with GCC type tags.
    pub fn to_archive(&self) -> String {
        let mut out = format!(
            r#"{{"line":{{"{POLY}":0,"{LINE}":0,"{GEO}":0,"{KIND}":"LINE_POLY","closed":{},"complexityU":2,"points":[{{"{VECTOR}":0,"#,
            self.closed
        );
        for (i, p) in self.points.iter().enumerate() {
            if i != 0 {
                out.push_str(",{");
            }
            write!(out, r#""x":{:?},"y":{:?},"z":{:?}}}"#, p.x, p.y, p.z).unwrap();
        }
        out.push_str(r#"],"degree":1}}"#);
        out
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
