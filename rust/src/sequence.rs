// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Timed scalar segments following Chrono's ChFunctionSequence.
//! A callback takes a zero-based segment index and time **local** to that
//! segment. After editing a callback, call [`Sequence::setup`] to recompute
//! the continuity offsets and refit automatic fillets.
use crate::{functions::Sample, motion_profile::fillet3};

/// Independent continuity flags apply at the start of this segment.
/// The first segment's predecessor is the zero function.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Segment {
    pub duration: f64,
    pub weight: f64,
    pub c0: bool,
    pub c1: bool,
    pub c2: bool,
    /// Automatic cubic connecting the preceding end and the next raw start.
    /// Overrides the continuity flags and needs no callback for this index.
    pub fillet: bool,
}

impl Default for Segment {
    fn default() -> Self {
        Self {
            duration: 1.,
            weight: 1.,
            c0: false,
            c1: false,
            c2: false,
            fillet: false,
        }
    }
}

#[derive(Clone, Debug)]
enum Law {
    Offset([f64; 3]),
    Fillet { from: [f64; 2], to: [f64; 2] },
}

/// A prepared ChFseqNode. The callback is identified by the node index.
#[derive(Clone, Debug)]
pub struct Node {
    pub start: f64,
    pub end: f64,
    pub segment: Segment,
    law: Law,
}

fn checked(s: Sample) -> Option<Sample> {
    s.into_iter().all(f64::is_finite).then_some(s)
}

impl Node {
    /// Chrono's stored Iy, Iydt and Iydtdt corrections.
    pub fn offsets(&self) -> [f64; 3] {
        match self.law {
            Law::Offset(values) => values,
            Law::Fillet { .. } => [0.; 3],
        }
    }

    /// Return an edited segment for [`Sequence::configure`]. As with
    /// ChFseqNode::SetTend, earlier endpoints collapse to the node start.
    pub fn ending_at(&self, end: f64) -> Option<Segment> {
        let duration = end.max(self.start) - self.start;
        (end.is_finite() && duration.is_finite()).then_some(Segment {
            duration,
            ..self.segment
        })
    }

    fn evaluate(&self, t: f64, raw: impl FnOnce() -> Sample) -> Option<Sample> {
        match self.law {
            Law::Offset([a, b, c]) => {
                let [y, v, w, _] = checked(raw())?;
                // Chrono deliberately uses the full quadratic coefficient
                // in the value, yet adds only c*t and c in the derivatives.
                checked([y + a + b * t + c * t * t, v + b + c * t, w + c, 0.])
            }
            Law::Fillet { from, to } => checked(fillet3(
                t,
                self.segment.duration,
                from[0],
                to[0],
                from[1],
                to[1],
            )),
        }
    }
}

/// Prepared sequence. The active domain is `[start, end)`. When clamped,
/// only the value persists after the end, with zero velocity and acceleration.
#[derive(Clone, Debug)]
pub struct Sequence {
    nodes: Vec<Node>,
    start: f64,
    clamped: bool,
}

impl Sequence {
    pub fn function_type(&self) -> crate::function_law::FunctionType {
        crate::function_law::FunctionType::Sequence
    }
    /// Prepare a nonempty list with positive durations and finite weights.
    /// Each automatic fillet targets zero if last or followed by another
    /// default-initialized fillet, as in a freshly appended Chrono sequence.
    pub fn new(
        start: f64,
        clamped: bool,
        segments: &[Segment],
        sample: impl Fn(usize, f64) -> Sample,
    ) -> Option<Self> {
        if segments.iter().any(|s| s.duration <= 0.) {
            return None;
        }
        Self::fit(start, clamped, segments, sample, |_| 0.)
    }

    fn fit(
        start: f64,
        clamped: bool,
        segments: &[Segment],
        sample: impl Fn(usize, f64) -> Sample,
        previous_start: impl Fn(usize) -> f64,
    ) -> Option<Self> {
        Self::build(start, clamped, segments, &sample, None, |i, _| {
            let Some(next) = segments.get(i + 1) else {
                return Some([0.; 2]);
            };
            if !next.fillet {
                let [y, v, ..] = checked(sample(i + 1, 0.))?;
                return Some([y, v]);
            }
            // Setup traverses left to right. The following cubic still
            // has its old start value and GetDer(0) returns zero.
            Some([previous_start(i + 1), 0.])
        })
    }

    /// Repeat Setup with the current segment definitions, including any
    /// pending start change. Failed evaluations preserve the active fit.
    pub fn setup(&mut self, sample: impl Fn(usize, f64) -> Sample) -> Option<()> {
        let segments: Vec<_> = self.nodes.iter().map(|n| n.segment).collect();
        self.configure(&segments, sample)
    }

    /// Atomically apply edits to the existing nodes, then run Setup.
    /// ChFseqNode::SetDuration clamps negative widths to zero. A zero-width
    /// callback can still contribute offsets, but a cubic needs positive width.
    pub fn configure(
        &mut self,
        segments: &[Segment],
        sample: impl Fn(usize, f64) -> Sample,
    ) -> Option<()> {
        if segments.len() != self.nodes.len() {
            return None;
        }
        *self = Self::fit(self.start, self.clamped, segments, sample, |i| {
            self.fillet_start(i)
        })?;
        Some(())
    }

    fn fillet_start(&self, index: usize) -> f64 {
        match self.nodes[index].law {
            Law::Fillet { from, .. } => from[0],
            _ => 0.,
        }
    }

    /// Insert before a zero-based index, or at the end for `nodes().len()`.
    /// The new segment must have positive duration. The callback takes
    /// indices **after** insertion. Setup and the edit commit together.
    pub fn insert(
        &mut self,
        index: usize,
        segment: Segment,
        sample: impl Fn(usize, f64) -> Sample,
    ) -> Option<()> {
        if index > self.nodes.len() || segment.duration <= 0. {
            return None;
        }
        let mut segments: Vec<_> = self.nodes.iter().map(|n| n.segment).collect();
        segments.insert(index, segment);
        *self = Self::fit(self.start, self.clamped, &segments, sample, |i| {
            // An inserted cubic starts with its default value. The other
            // cubics retain their old fit even when their indices move.
            if i == index {
                0.
            } else {
                self.fillet_start(if i < index { i } else { i - 1 })
            }
        })?;
        Some(())
    }

    /// Remove a zero-based node, retaining at least one. As in Chrono's
    /// `RemoveFunct(0)` and `RemoveFunct(-1)`, removing the first or last
    /// leaves timings, offsets and cubic fits intact until [`Self::setup`].
    /// An interior removal triggers Setup with **post-removal** indices.
    pub fn remove(&mut self, index: usize, sample: impl Fn(usize, f64) -> Sample) -> Option<()> {
        let count = self.nodes.len();
        if index >= count || count == 1 {
            return None;
        }
        if index == 0 || index == count - 1 {
            self.nodes.remove(index);
            return Some(());
        }
        let mut segments: Vec<_> = self.nodes.iter().map(|n| n.segment).collect();
        segments.remove(index);
        *self = Self::fit(self.start, self.clamped, &segments, sample, |i| {
            self.fillet_start(if i < index { i } else { i + 1 })
        })?;
        Some(())
    }

    // ArchiveIn restores the stored continuity offsets. Setup recomputes
    // them, which can change a sequence after editing a shared function.
    pub(crate) fn prepare(
        start: f64,
        clamped: bool,
        segments: &[Segment],
        sample: impl Fn(usize, f64) -> Sample,
        offsets: Option<&[[f64; 3]]>,
        connect: impl FnMut(usize, [f64; 2]) -> Option<[f64; 2]>,
    ) -> Option<Self> {
        if segments.iter().any(|s| s.duration <= 0.) {
            return None;
        }
        Self::build(start, clamped, segments, sample, offsets, connect)
    }

    fn build(
        start: f64,
        clamped: bool,
        segments: &[Segment],
        sample: impl Fn(usize, f64) -> Sample,
        offsets: Option<&[[f64; 3]]>,
        mut connect: impl FnMut(usize, [f64; 2]) -> Option<[f64; 2]>,
    ) -> Option<Self> {
        if segments.is_empty() || !start.is_finite() {
            return None;
        }
        let mut nodes = Vec::with_capacity(segments.len());
        let mut last = [0.; 4];
        let mut time = start;
        for (i, mut s) in segments.iter().copied().enumerate() {
            if !s.duration.is_finite() || !s.weight.is_finite() {
                return None;
            }
            s.duration = s.duration.max(0.);
            let end = time + s.duration;
            if !end.is_finite() || (end == time && (s.duration > 0. || s.fillet)) {
                return None;
            }
            let law = if let Some(offsets) = offsets {
                if s.fillet {
                    return None;
                }
                Law::Offset(*offsets.get(i)?)
            } else if s.fillet {
                let from = [last[0], last[1]];
                Law::Fillet {
                    from,
                    to: connect(i, from)?,
                }
            } else {
                let first = checked(sample(i, 0.))?;
                let flags = [s.c0, s.c1, s.c2];
                Law::Offset(std::array::from_fn(|j| {
                    if flags[j] {
                        last[j] - first[j]
                    } else {
                        0.
                    }
                }))
            };
            let node = Node {
                start: time,
                end,
                segment: s,
                law,
            };
            last = node.evaluate(s.duration, || sample(i, s.duration))?;
            nodes.push(node);
            time = end;
        }
        Some(Self {
            nodes,
            start,
            clamped,
        })
    }

    // After archive Setup the callback owns the shared cubic definitions.
    // The last segment always sees its final fit, so the tail is unchanged.
    pub(crate) fn use_archived_fillets(&mut self) {
        for node in &mut self.nodes {
            if matches!(node.law, Law::Fillet { .. }) {
                node.law = Law::Offset([0.; 3]);
            }
        }
    }

    pub fn offsets(&self, index: usize) -> Option<[f64; 3]> {
        Some(self.nodes.get(index)?.offsets())
    }

    /// Active, zero-based node windows and continuity metadata.
    pub fn nodes(&self) -> &[Node] {
        &self.nodes
    }

    /// Declared start, which may differ from the first active node
    /// between SetStartArg and Setup.
    pub fn start(&self) -> f64 {
        self.start
    }

    pub fn set_start(&mut self, start: f64) -> Option<()> {
        if !start.is_finite() {
            return None;
        }
        self.start = start;
        Some(())
    }

    pub fn end(&self) -> f64 {
        self.nodes.last().unwrap().end
    }

    pub fn clamped(&self) -> bool {
        self.clamped
    }

    pub fn set_clamped(&mut self, clamped: bool) {
        self.clamped = clamped;
    }

    fn index(&self, x: f64) -> Option<usize> {
        if x >= self.end() {
            return None;
        }
        self.nodes.partition_point(|n| n.start <= x).checked_sub(1)
    }

    /// Outside the active domain, including the clamped tail, weight is one.
    pub fn weight(&self, x: f64) -> Option<f64> {
        x.is_finite()
            .then(|| self.index(x).map_or(1., |i| self.nodes[i].segment.weight))
    }

    // The three sample locations used by ChFunctionBase::ForwardDerivative.
    fn stencil(x: f64) -> Option<([f64; 3], f64)> {
        let h = (x + (4e-6_f64).max(1e-12 * x.abs())) - x;
        let times = [x, x + h, x + 2. * h];
        times[2].is_finite().then_some((times, h))
    }

    // The clamped value is sampled live. The derivative-only requests
    // for the forward stencil never need a callback beyond the end.
    fn location(&self, t: f64, value: bool) -> Option<(usize, f64)> {
        if value && self.clamped && t >= self.end() {
            let i = self.nodes.len() - 1;
            return Some((i, self.nodes[i].segment.duration));
        }
        let i = self.index(t)?;
        Some((i, t - self.nodes[i].start))
    }

    /// Raw callback requests for hosts that cannot pass closures through
    /// the ABI. Fillets need no input, even for a clamped endpoint.
    pub fn requests(&self, x: f64) -> Option<[Option<(usize, f64)>; 3]> {
        let times = Self::stencil(x)?.0;
        Some(std::array::from_fn(|j| {
            let (i, local) = self.location(times[j], j == 0)?;
            matches!(self.nodes[i].law, Law::Offset(_)).then_some((i, local))
        }))
    }

    // Evaluate only the requested instant for ChFunctionPosition and
    // ChFunctionRotation, which never need the sequence jerk.
    pub(crate) fn motion(
        &self,
        t: f64,
        mut sample: impl FnMut(usize, f64) -> Sample,
    ) -> Option<Sample> {
        if !t.is_finite() {
            return None;
        }
        let Some((i, local)) = self.location(t, true) else {
            return Some([0.; 4]);
        };
        let mut result = self.nodes[i].evaluate(local, || sample(i, local))?;
        if t >= self.end() {
            result[1..].fill(0.);
        }
        Some(result)
    }

    /// Evaluate value, first and second derivative, and Chrono's forward
    /// difference of the second derivative (which may span a join).
    pub fn sample(&self, x: f64, mut sample: impl FnMut(usize, f64) -> Sample) -> Option<Sample> {
        let (times, h) = Self::stencil(x)?;
        let [y, v, a, _] = self.motion(times[0], &mut sample)?;
        let mut acceleration = |t| {
            if t >= self.end() {
                Some(0.)
            } else {
                Some(self.motion(t, &mut sample)?[2])
            }
        };
        let b = acceleration(times[1])?;
        let c = acceleration(times[2])?;
        checked([y, v, a, (4. * (b - a) - (c - a)) / (2. * h)])
    }
}
