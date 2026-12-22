// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Chrono ChLinePath with separately timed segments, arcs and B-splines.
use crate::{
    line_spline::{Line, LineBSpline},
    math::{Frame, Vec3},
};
use std::f64::consts::TAU;

/// Each piece is parameterized over the local interval `[0,1]`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Piece {
    Segment {
        start: Vec3,
        end: Vec3,
    },
    /// Angles in radians, in the local XY plane of the origin frame.
    Arc {
        origin: Frame,
        radius: f64,
        angle1: f64,
        angle2: f64,
        counterclockwise: bool,
    },
}

impl Piece {
    fn checked(self) -> Option<Self> {
        match self {
            Self::Segment { start, end } => (start.is_finite() && end.is_finite()).then_some(self),
            Self::Arc {
                origin,
                radius,
                angle1,
                angle2,
                counterclockwise,
            } => {
                if !origin.position.is_finite()
                    || !origin.rotation.norm().is_normal()
                    || !radius.is_finite()
                    || radius <= 0.
                    || !angle1.is_finite()
                    || !angle2.is_finite()
                {
                    return None;
                }
                Some(Self::Arc {
                    origin: Frame::new(origin.position, origin.rotation),
                    radius,
                    angle1,
                    angle2,
                    counterclockwise,
                })
            }
        }
    }

    fn evaluate(self, t: f64) -> Vec3 {
        match self {
            Self::Segment { start, end } => start * (1. - t) + end * t,
            Self::Arc {
                origin,
                radius,
                angle1,
                mut angle2,
                counterclockwise,
            } => {
                if counterclockwise && angle2 < angle1 {
                    angle2 += TAU;
                } else if !counterclockwise && angle2 > angle1 {
                    angle2 -= TAU;
                }
                let angle = angle1 * (1. - t) + angle2 * t;
                origin.transform_point(Vec3::new(radius * angle.cos(), radius * angle.sin(), 0.))
            }
        }
    }

    fn length(self) -> f64 {
        match self {
            Self::Segment { start, end } => (end - start).norm(),
            Self::Arc {
                radius,
                angle1,
                angle2,
                ..
            } => (radius * (angle1 - angle2)).abs(),
        }
    }
}

/// Geometry of one timed interval. Keeping the primitive type separate
/// preserves the copyable segment and arc API.
#[derive(Clone, Debug, PartialEq)]
pub enum Element {
    Primitive(Piece),
    Spline(LineBSpline),
}

impl From<Piece> for Element {
    fn from(piece: Piece) -> Self {
        Self::Primitive(piece)
    }
}

impl From<LineBSpline> for Element {
    fn from(curve: LineBSpline) -> Self {
        Self::Spline(curve)
    }
}

impl Element {
    fn evaluate(&self, u: f64) -> Option<Vec3> {
        match self {
            Self::Primitive(p) => Some(p.evaluate(u)),
            Self::Spline(curve) => curve.evaluate(u),
        }
    }
    fn length(&self, sampling: usize) -> Option<f64> {
        match self {
            Self::Primitive(p) => Some(p.length()),
            Self::Spline(curve) => curve.sampled_length(sampling),
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct LinePath {
    pieces: Vec<(Element, f64)>,
    ends: Vec<f64>,
    closed: bool,
    length: f64,
    gap: f64,
}

impl LinePath {
    /// Accept up to 100,000 pieces with finite positive durations. Gaps are permitted.
    pub fn new(pieces: Vec<(Piece, f64)>, closed: bool) -> Option<Self> {
        Self::from_elements(
            pieces.into_iter().map(|(p, t)| (p.into(), t)).collect(),
            closed,
        )
    }

    /// Combine primitive and B-spline intervals. The path clock is independent
    /// of each curve's knot range. Each piece uses a local parameter in `[0,1]`.
    pub fn from_elements(mut pieces: Vec<(Element, f64)>, closed: bool) -> Option<Self> {
        if !(1..=100_000).contains(&pieces.len()) {
            return None;
        }
        let ends = Self::end_times(&pieces, 1.)?;
        let mut length = 0.;
        for (piece, _) in &mut pieces {
            if let Element::Primitive(p) = piece {
                *p = p.checked()?;
            }
            length += piece.length(1)?;
        }
        if !length.is_finite() {
            return None;
        }
        let mut gap = 0_f64;
        let mut compare = |a: &Element, b: &Element| {
            let d = (a.evaluate(1.)? - b.evaluate(0.)?).norm();
            gap = gap.max(d);
            d.is_finite().then_some(())
        };
        for pair in pieces.windows(2) {
            compare(&pair[0].0, &pair[1].0)?;
        }
        if closed {
            // GetContinuityMaxError uses first.end and last.start for this check.
            compare(&pieces[0].0, &pieces.last()?.0)?;
        }
        Some(Self {
            pieces,
            ends,
            closed,
            length,
            gap,
        })
    }

    pub fn elements(&self) -> &[(Element, f64)] {
        &self.pieces
    }

    // Edits rebuild the path with one duration per element, equivalent to
    // adding the revised list in order. Reject invalid edits atomically.
    fn replace(&mut self, pieces: Vec<(Element, f64)>) -> bool {
        let Some(updated) = Self::from_elements(pieces, self.closed) else {
            return false;
        };
        *self = updated;
        true
    }

    /// Insert before an index, or append at the element count.
    pub fn insert(&mut self, index: usize, element: impl Into<Element>, duration: f64) -> bool {
        if index > self.pieces.len() || self.pieces.len() == 100_000 {
            return false;
        }
        let mut pieces = self.pieces.clone();
        pieces.insert(index, (element.into(), duration));
        self.replace(pieces)
    }

    /// Remove one element. Paths must retain at least one interval.
    pub fn erase(&mut self, index: usize) -> bool {
        if index >= self.pieces.len() || self.pieces.len() == 1 {
            return false;
        }
        let mut pieces = self.pieces.clone();
        pieces.remove(index);
        self.replace(pieces)
    }

    /// Change one duration while preserving all other intervals.
    pub fn set_piece_duration(&mut self, index: usize, duration: f64) -> bool {
        let Some((_, current)) = self.pieces.get_mut(index) else {
            return false;
        };
        let old = std::mem::replace(current, duration);
        let Some(ends) = Self::end_times(&self.pieces, 1.) else {
            self.pieces[index].1 = old;
            return false;
        };
        self.ends = ends;
        true
    }

    fn end_times(pieces: &[(Element, f64)], scale: f64) -> Option<Vec<f64>> {
        let mut end = 0.;
        pieces
            .iter()
            .map(|&(_, duration)| {
                let next = end + duration * scale;
                if !next.is_finite() || next <= end {
                    return None;
                }
                end = next;
                Some(end)
            })
            .collect()
    }

    pub fn duration(&self) -> f64 {
        self.ends[self.ends.len() - 1]
    }

    /// Rescale all pieces together. Failed changes leave the schedule intact.
    pub fn set_duration(&mut self, total: f64) -> bool {
        let scale = total / self.duration();
        let Some(ends) = Self::end_times(&self.pieces, scale) else {
            return false;
        };
        for (_, duration) in &mut self.pieces {
            *duration *= scale;
        }
        self.ends = ends;
        true
    }

    /// Sum the ChLine lengths. Arc lengths use the raw angle difference,
    /// before applying the clockwise or counterclockwise correction.
    pub fn length(&self) -> f64 {
        self.length
    }

    /// Largest join gap with ChLinePath's endpoint convention for closed paths.
    pub fn continuity_max_error(&self) -> f64 {
        self.gap
    }

    /// Use path time, with joins owned by the preceding piece. Open paths
    /// extrapolate. Closed paths take the signed remainder as in C++ fmod.
    pub fn evaluate(&self, t: f64) -> Option<Vec3> {
        if !t.is_finite() {
            return None;
        }
        let u = if self.closed { t % self.duration() } else { t };
        let index = self
            .ends
            .partition_point(|&end| end < u)
            .min(self.pieces.len() - 1);
        let start = if index == 0 { 0. } else { self.ends[index - 1] };
        let (piece, duration) = &self.pieces[index];
        let p = piece.evaluate((u - start) / duration)?;
        p.is_finite().then_some(p)
    }

    /// ChLine's one-sided finite difference with a fixed step in path time.
    pub fn tangent(&self, t: f64) -> Option<Vec3> {
        self.finite_tangent(t)
    }
}

impl Line for LinePath {
    fn irrlicht_line(
        &self,
        count: usize,
        color: crate::color::Color,
    ) -> Option<crate::line_spline::DisplayLine> {
        use crate::line_spline::DisplayLine;
        let degree = self
            .pieces
            .iter()
            .map(|(element, _)| match element {
                Element::Primitive(_) => 1,
                Element::Spline(curve) => curve.basis().degree(),
            })
            .max()?;
        DisplayLine::sample(self, count, color, self.duration(), degree)
    }
    fn evaluate(&self, t: f64) -> Option<Vec3> {
        self.evaluate(t)
    }
    fn complexity(&self) -> usize {
        2
    }
    fn is_closed(&self) -> bool {
        self.closed
    }
    fn sampled_length(&self, sampling: usize) -> Option<f64> {
        if sampling == 1 {
            return Some(self.length());
        }
        let mut total = 0.;
        for (element, _) in &self.pieces {
            total += element.length(sampling)?;
        }
        total.is_finite().then_some(total)
    }
}
