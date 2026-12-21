// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Timed scalar segments following Chrono's ChFunctionSequence.
//! A callback takes a zero-based segment index and time **local** to that
//! segment. Use the same deterministic function during setup and sampling.
use crate::{functions::Sample, motion_profile::fillet3};

/// Independent continuity flags apply at the start of this segment.
/// The first segment's predecessor is the zero function.
#[derive(Clone, Copy, Debug)]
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

#[derive(Clone, Debug)]
struct Node {
    start: f64,
    duration: f64,
    weight: f64,
    law: Law,
}

fn checked(s: Sample) -> Option<Sample> {
    s.into_iter().all(f64::is_finite).then_some(s)
}

impl Node {
    fn evaluate(&self, t: f64, raw: impl FnOnce() -> Sample) -> Option<Sample> {
        match self.law {
            Law::Offset([a, b, c]) => {
                let [y, v, w, _] = checked(raw())?;
                // Chrono deliberately uses the full quadratic coefficient
                // in the value, yet adds only c*t and c in the derivatives.
                checked([y + a + b * t + c * t * t, v + b + c * t, w + c, 0.])
            }
            Law::Fillet { from, to } => {
                checked(fillet3(t, self.duration, from[0], to[0], from[1], to[1]))
            }
        }
    }
}

/// Prepared sequence. The active domain is `[start, end)`. When clamped,
/// only the value persists after the end, with zero velocity and acceleration.
#[derive(Clone, Debug)]
pub struct Sequence {
    nodes: Vec<Node>,
    end: f64,
    tail: f64,
}

impl Sequence {
    /// Prepare a nonempty list with positive durations and finite weights.
    /// Each automatic fillet targets zero if last or followed by another
    /// default-initialized fillet, as in a freshly appended Chrono sequence.
    pub fn new(
        start: f64,
        clamped: bool,
        segments: &[Segment],
        sample: impl Fn(usize, f64) -> Sample,
    ) -> Option<Self> {
        Self::prepare(start, clamped, segments, &sample, None, |i, _| {
            if segments.get(i + 1).is_some_and(|next| !next.fillet) {
                let [y, v, ..] = checked(sample(i + 1, 0.))?;
                Some([y, v])
            } else {
                Some([0.; 2])
            }
        })
    }

    // ArchiveIn restores the stored continuity offsets. Setup recomputes
    // them, which can change a sequence after editing a shared function.
    pub(crate) fn prepare(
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
        for (i, s) in segments.iter().enumerate() {
            let end = time + s.duration;
            if !end.is_finite() || end <= time || !s.weight.is_finite() {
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
                duration: s.duration,
                weight: s.weight,
                law,
            };
            last = node.evaluate(s.duration, || sample(i, s.duration))?;
            nodes.push(node);
            time = end;
        }
        Some(Self {
            nodes,
            end: time,
            tail: if clamped { last[0] } else { 0. },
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

    pub(crate) fn offsets(&self, index: usize) -> Option<[f64; 3]> {
        match self.nodes.get(index)?.law {
            Law::Offset(values) => Some(values),
            Law::Fillet { .. } => Some([0.; 3]),
        }
    }

    pub fn start(&self) -> f64 {
        self.nodes[0].start
    }
    pub fn end(&self) -> f64 {
        self.end
    }

    fn index(&self, x: f64) -> Option<usize> {
        if x >= self.end {
            return None;
        }
        self.nodes.partition_point(|n| n.start <= x).checked_sub(1)
    }

    /// Outside the active domain, including the clamped tail, weight is one.
    pub fn weight(&self, x: f64) -> Option<f64> {
        x.is_finite()
            .then(|| self.index(x).map_or(1., |i| self.nodes[i].weight))
    }

    // The three sample locations used by ChFunctionBase::ForwardDerivative.
    fn stencil(x: f64) -> Option<([f64; 3], f64)> {
        let h = (x + (4e-6_f64).max(1e-12 * x.abs())) - x;
        let times = [x, x + h, x + 2. * h];
        times[2].is_finite().then_some((times, h))
    }

    /// Raw callback requests for hosts that cannot pass closures through
    /// the ABI. Fillets and points outside the sequence need no input.
    pub fn requests(&self, x: f64) -> Option<[Option<(usize, f64)>; 3]> {
        Some(Self::stencil(x)?.0.map(|t| {
            let i = self.index(t)?;
            let node = &self.nodes[i];
            matches!(node.law, Law::Offset(_)).then_some((i, t - node.start))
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
        if let Some(i) = self.index(t) {
            let node = &self.nodes[i];
            let local = t - node.start;
            node.evaluate(local, || sample(i, local))
        } else {
            Some([if t >= self.end { self.tail } else { 0. }, 0., 0., 0.])
        }
    }

    /// Evaluate value, first and second derivative, and Chrono's forward
    /// difference of the second derivative (which may span a join).
    pub fn sample(&self, x: f64, mut sample: impl FnMut(usize, f64) -> Sample) -> Option<Sample> {
        let (times, h) = Self::stencil(x)?;
        let [y, v, a, _] = self.motion(times[0], &mut sample)?;
        let b = self.motion(times[1], &mut sample)?[2];
        let c = self.motion(times[2], &mut sample)?[2];
        checked([y, v, a, (4. * (b - a) - (c - a)) / (2. * h)])
    }
}
