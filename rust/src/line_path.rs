// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Chrono ChLinePath with separately timed segments, arcs and B-splines.
use crate::{
    line_spline::{Line, LineBSpline},
    math::{Frame, Quat, Vec3},
};
use std::f64::consts::TAU;

/// Each piece is parameterized over the local interval `[0,1]`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Piece {
    Segment {
        start: Vec3,
        end: Vec3,
    },
    /// Angles in radians, in the local XY plane of the origin frame. The
    /// rotation is a unit quaternion or, as CSYSNULL, exactly zero, whose
    /// rotation matrix is minus the identity in C++.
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
                let null = origin.rotation == Quat::new(0., 0., 0., 0.);
                if !origin.position.is_finite()
                    || !(null || origin.rotation.norm().is_normal())
                    || !radius.is_finite()
                    || radius <= 0.
                    || !angle1.is_finite()
                    || !angle2.is_finite()
                {
                    return None;
                }
                Some(Self::Arc {
                    origin: if null {
                        origin
                    } else {
                        Frame::new(origin.position, origin.rotation)
                    },
                    radius,
                    angle1,
                    angle2,
                    counterclockwise,
                })
            }
        }
    }

    pub(crate) fn point(self, t: f64) -> Vec3 {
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
                let local = Vec3::new(radius * angle.cos(), radius * angle.sin(), 0.);
                if origin.rotation == Quat::new(0., 0., 0., 0.) {
                    // The C++ rotation matrix of the zero quaternion is -I.
                    origin.position - local
                } else {
                    origin.transform_point(local)
                }
            }
        }
    }

    /// Length in the units of the points. An arc sweeps through the angle that
    /// `evaluate` traverses after the direction wrap. With `compiled_quirks`
    /// the arc returns ChLineArc::Length, `|r (angle1 - angle2)|`, which drops
    /// the wrap: ccw from pi/2 to 0 then reports r pi/2 instead of r 3pi/2.
    pub fn length(self, compiled_quirks: bool) -> f64 {
        match self {
            Self::Segment { start, end } => (end - start).norm(),
            Self::Arc {
                radius,
                angle1,
                angle2,
                counterclockwise,
                ..
            } => {
                let sweep = if compiled_quirks {
                    angle1 - angle2
                } else if counterclockwise && angle2 < angle1 {
                    angle2 + TAU - angle1
                } else if !counterclockwise && angle2 > angle1 {
                    angle2 - TAU - angle1
                } else {
                    angle2 - angle1
                };
                (radius * sweep).abs()
            }
        }
    }

    /// ChLineArc with angles in degrees, as SetAngle1deg and SetAngle2deg.
    /// The angles are stored in radians.
    pub fn arc_degrees(
        origin: Frame,
        radius: f64,
        angle1: f64,
        angle2: f64,
        counterclockwise: bool,
    ) -> Option<Self> {
        Self::Arc {
            origin,
            radius,
            angle1: angle1.to_radians(),
            angle2: angle2.to_radians(),
            counterclockwise,
        }
        .checked()
    }

    /// ChLineArc() defaults: radius 1, from 2 pi to 0, clockwise. The
    /// origin is CSYSNULL, whose zero quaternion maps a local point `p` to
    /// `-p`, as in C++.
    pub const DEFAULT_ARC: Self = Self::Arc {
        origin: Frame {
            position: Vec3::ZERO,
            rotation: Quat::new(0., 0., 0., 0.),
        },
        radius: 1.,
        angle1: TAU,
        angle2: 0.,
        counterclockwise: false,
    };

    /// ChLineSegment::GetFrame: the midpoint, with the segment direction as Z.
    /// The X and Y columns come from GetDirectionAxesAsX with the direction as
    /// X, so the matrix holds the C++ columns (Y, Z, X) of that construction.
    /// A zero-length segment uses the X axis as its direction. None for arcs
    /// and where the midpoint `(A + B) / 2` overflows.
    pub fn segment_frame(self) -> Option<Frame> {
        let Self::Segment { start, end } = self.checked()? else {
            return None;
        };
        let [w, u, v] = (end - start).direction_axes_as_x(None)?;
        let middle = (end + start) * 0.5;
        middle
            .is_finite()
            .then(|| Frame::new(middle, Quat::from_axes(u, v, w)))
    }
}

/// A standalone ChLineSegment or ChLineArc over `[0,1]`. Open, with
/// complexity 2. The sampled length is the analytic length of
/// [Piece::length]; the sampling count is ignored, as in C++.
impl Line for Piece {
    fn evaluate(&self, t: f64) -> Option<Vec3> {
        let p = self.checked()?.point(t);
        (t.is_finite() && p.is_finite()).then_some(p)
    }
    fn complexity(&self) -> usize {
        2
    }
    fn is_closed(&self) -> bool {
        false
    }
    fn sampled_length(&self, _sampling: usize) -> Option<f64> {
        let length = self.checked()?.length(false);
        length.is_finite().then_some(length)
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
            Self::Primitive(p) => Some(p.point(u)),
            Self::Spline(curve) => curve.evaluate(u),
        }
    }
    fn length(&self, sampling: usize, quirks: bool) -> Option<f64> {
        match self {
            Self::Primitive(p) => Some(p.length(quirks)),
            Self::Spline(curve) => curve.sampled_length(sampling),
        }
    }
}

/// ChLinePath: timed sub-lines evaluated in path time.
///
/// By default the path follows the documented ChLinePath behaviour: edits
/// keep one duration per sub-line, the path duration is their sum, arc
/// lengths follow the swept angle and a closed path measures the gap from
/// the last end back to the first start. [LinePath::set_compiled_quirks]
/// selects the compiled C++ results instead:
/// - SetSubLineDurationN(n) writes only `end_times[n]`, as
///   `end_times[n-1] + (count - n) * duration` (ChLinePath.cpp:70-72).
/// - InsertSubLine(n) appends a zero duration instead of inserting one, so
///   the later sub-lines take the durations of their old indices
///   (ChLinePath.cpp:83-89).
/// - EraseSubLine drops the last end time and rebuilds only `end_times[0]`
///   (ChLinePath.cpp:91-98).
/// - ChLineArc::Length drops the direction wrap (ChLineArc.h:54).
/// - A closed path compares the first end with the last start
///   (ChLinePath.cpp:126).
///
/// A compiled schedule can hold zero durations and unsorted end times.
/// Evaluation then scans the end times in order, as C++ does, and returns
/// None where C++ divides by a zero duration.
#[derive(Clone, Debug, PartialEq)]
pub struct LinePath {
    pieces: Vec<(Element, f64)>,
    ends: Vec<f64>,
    closed: bool,
    quirks: bool,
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
    /// The schedule equals ChLinePath::AddSubLine called in order.
    pub fn from_elements(mut pieces: Vec<(Element, f64)>, closed: bool) -> Option<Self> {
        if !(1..=100_000).contains(&pieces.len()) {
            return None;
        }
        let ends = Self::end_times(&pieces, 1.)?;
        for (piece, _) in &mut pieces {
            if let Element::Primitive(p) = piece {
                *p = p.checked()?;
            }
        }
        let (length, gap) = Self::measure(&pieces, closed, false)?;
        Some(Self {
            pieces,
            ends,
            closed,
            quirks: false,
            length,
            gap,
        })
    }

    // Sum of the sub-line lengths and the largest join gap.
    fn measure(pieces: &[(Element, f64)], closed: bool, quirks: bool) -> Option<(f64, f64)> {
        let mut length = 0.;
        for (piece, _) in pieces {
            length += piece.length(1, quirks)?;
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
            let (first, last) = (&pieces[0].0, &pieces.last()?.0);
            if quirks {
                compare(first, last)?;
            } else {
                compare(last, first)?;
            }
        }
        Some((length, gap))
    }

    /// Whether the compiled C++ results are selected.
    pub fn compiled_quirks(&self) -> bool {
        self.quirks
    }

    /// Select the compiled C++ results listed on [LinePath]. Switching on
    /// keeps the current schedule. Switching off rebuilds the end times from
    /// the durations, so that the documented schedule is sorted again. It
    /// fails, with the path unchanged, when a compiled edit left a zero
    /// duration.
    pub fn set_compiled_quirks(&mut self, quirks: bool) -> bool {
        let Some((length, gap)) = Self::measure(&self.pieces, self.closed, quirks) else {
            return false;
        };
        if !quirks {
            let Some(ends) = Self::end_times(&self.pieces, 1.) else {
                return false;
            };
            self.ends = ends;
        }
        (self.quirks, self.length, self.gap) = (quirks, length, gap);
        true
    }

    pub fn elements(&self) -> &[(Element, f64)] {
        &self.pieces
    }

    /// End times of the sub-lines, as ChLinePath stores them.
    pub fn end_times_raw(&self) -> &[f64] {
        &self.ends
    }

    /// ChLinePath::GetEndA and GetEndB: the start of the first sub-line and
    /// the end of the last one, also on a closed path.
    pub fn end_points(&self) -> Option<[Vec3; 2]> {
        Some([
            self.pieces[0].0.evaluate(0.)?,
            self.pieces.last()?.0.evaluate(1.)?,
        ])
    }

    // Edits rebuild the path with one duration per element, equivalent to
    // adding the revised list in order. Reject invalid edits atomically.
    fn replace(&mut self, pieces: Vec<(Element, f64)>) -> bool {
        let Some(mut updated) = Self::from_elements(pieces, self.closed) else {
            return false;
        };
        updated.set_compiled_quirks(self.quirks);
        *self = updated;
        true
    }

    // Apply a compiled edit to copies, then accept it if it measures finitely.
    fn compiled_edit(
        &mut self,
        edit: impl FnOnce(&mut Vec<(Element, f64)>, &mut Vec<f64>),
    ) -> bool {
        let (mut pieces, mut ends) = (self.pieces.clone(), self.ends.clone());
        edit(&mut pieces, &mut ends);
        let Some((length, gap)) = Self::measure(&pieces, self.closed, true) else {
            return false;
        };
        (self.pieces, self.ends, self.length, self.gap) = (pieces, ends, length, gap);
        true
    }

    // ChLinePath::SetSubLineDurationN as compiled: the loop index is unused.
    fn compiled_retime(pieces: &mut [(Element, f64)], ends: &mut [f64], n: usize, duration: f64) {
        pieces[n].1 = duration;
        let mut last = if n > 0 { ends[n - 1] } else { 0. };
        for _ in n..ends.len() {
            last += duration;
            ends[n] = last;
        }
    }

    fn valid_element(element: Element) -> Option<Element> {
        Some(match element {
            Element::Primitive(p) => Element::Primitive(p.checked()?),
            spline => spline,
        })
    }

    /// Insert before an index, or append at the element count.
    pub fn insert(&mut self, index: usize, element: impl Into<Element>, duration: f64) -> bool {
        if index > self.pieces.len() || self.pieces.len() == 100_000 {
            return false;
        }
        if self.quirks {
            let Some(element) = Self::valid_element(element.into()) else {
                return false;
            };
            if !duration.is_finite() || duration <= 0. {
                return false;
            }
            return self.compiled_edit(|pieces, ends| {
                // The new sub-line takes the duration slot of its index and the
                // appended slot is zero.
                let mut durations: Vec<f64> = pieces.iter().map(|p| p.1).collect();
                durations.push(0.);
                pieces.insert(index, (element, 0.));
                for (piece, d) in pieces.iter_mut().zip(durations) {
                    piece.1 = d;
                }
                ends.push(0.);
                Self::compiled_retime(pieces, ends, index, duration);
            });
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
        if self.quirks {
            return self.compiled_edit(|pieces, ends| {
                pieces.remove(index);
                ends.pop();
                let first = pieces[0].1;
                Self::compiled_retime(pieces, ends, 0, first);
            });
        }
        let mut pieces = self.pieces.clone();
        pieces.remove(index);
        self.replace(pieces)
    }

    /// Change one duration while preserving all other intervals.
    pub fn set_piece_duration(&mut self, index: usize, duration: f64) -> bool {
        if self.quirks {
            if index >= self.pieces.len() || !duration.is_finite() || duration <= 0. {
                return false;
            }
            return self.compiled_edit(|pieces, ends| {
                Self::compiled_retime(pieces, ends, index, duration)
            });
        }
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

    /// ChLinePath::GetPathDuration: the last end time. By default this is the
    /// sum of the durations.
    pub fn duration(&self) -> f64 {
        self.ends[self.ends.len() - 1]
    }

    /// Rescale all pieces together. Failed changes leave the schedule intact.
    /// This also rebuilds a compiled schedule from its durations, as
    /// SetPathDuration does; zero durations then remain zero.
    pub fn set_duration(&mut self, total: f64) -> bool {
        let scale = total / self.duration();
        if self.quirks {
            if !total.is_finite() || total <= 0. || !scale.is_finite() || scale <= 0. {
                return false;
            }
            let mut end = 0.;
            let mut ends = Vec::with_capacity(self.ends.len());
            let mut durations = Vec::with_capacity(self.ends.len());
            for (_, duration) in &self.pieces {
                // Only a duration that the compiled edits left at zero may stay zero.
                let d = duration * scale;
                end += d;
                if !end.is_finite() || (*duration > 0. && d <= 0.) {
                    return false;
                }
                durations.push(d);
                ends.push(end);
            }
            for ((_, duration), d) in self.pieces.iter_mut().zip(durations) {
                *duration = d;
            }
            self.ends = ends;
            return true;
        }
        let Some(ends) = Self::end_times(&self.pieces, scale) else {
            return false;
        };
        for (_, duration) in &mut self.pieces {
            *duration *= scale;
        }
        self.ends = ends;
        true
    }

    /// Sum the ChLine lengths, with the arc convention of [Piece::length].
    pub fn length(&self) -> f64 {
        self.length
    }

    /// Largest join gap. Closed paths add the closing gap described on [LinePath].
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
        let last = self.pieces.len() - 1;
        let index = if self.quirks {
            self.ends.iter().position(|&end| u <= end).unwrap_or(last)
        } else {
            self.ends.partition_point(|&end| end < u).min(last)
        };
        let start = if index == 0 { 0. } else { self.ends[index - 1] };
        let (piece, duration) = &self.pieces[index];
        let local = (u - start) / duration;
        if !local.is_finite() {
            return None;
        }
        let p = piece.evaluate(local)?;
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
            total += element.length(sampling, self.quirks)?;
        }
        total.is_finite().then_some(total)
    }
}
