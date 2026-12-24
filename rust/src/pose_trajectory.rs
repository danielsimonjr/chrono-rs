// Copyright (c) 2024 projectchrono.org. BSD license, see LICENSE.
//! Operation-space robot trajectories from TrajectoryInterpolator.cpp.
//! Chrono's SetupSpaceFunction selects the rotation timing law for both
//! paths, so this API accepts just that one effective law.
pub use crate::joint_trajectory::TimeLaw;
use crate::{
    curve::BezierCurve,
    functions::{ramp, Sample},
    joint_trajectory::segment_durations,
    line_spline::LineBSpline,
    math::Frame,
    motion_profile::const_acc,
    rotation_spline::RotationSpline,
    sequence::{Segment, Sequence},
    squad::Squad,
};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Position {
    Line,
    BSpline2,
    Bezier,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Rotation {
    BSpline1,
    BSpline2,
    Squad,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Timing {
    /// One continuous rise from zero to one over the total time.
    Single(TimeLaw),
    /// Each leg advances the curve parameter by an equal fraction.
    Piecewise(TimeLaw),
}

#[derive(Clone, Debug)]
enum Path {
    Spline(LineBSpline),
    Bezier(BezierCurve),
}

#[derive(Clone, Debug)]
enum Orientation {
    Spline(RotationSpline),
    Squad(Squad),
}

#[derive(Clone, Debug)]
pub struct PoseTrajectory {
    path: Path,
    orientation: Orientation,
    duration: f64,
    durations: Vec<f64>,
    cumulative: Vec<f64>,
    timing: Timing,
    sequence: Sequence,
}

impl Timing {
    fn sample(self, t: f64, duration: f64, durations: &[f64], i: usize) -> Sample {
        let (law, width, n) = match self {
            Self::Single(law) => (law, duration, 1.),
            Self::Piecewise(law) => (law, durations[i], durations.len() as f64),
        };
        match law {
            TimeLaw::Linear => ramp(t, 0., (1. / width) / n),
            // The operation-space code switches at 1/2, unlike joint space.
            TimeLaw::ConstAcc => const_acc(t, 1. / n, 0.5, 2. / 3., width),
            _ => law.sample(t, 1. / n, width),
        }
    }
}

impl PoseTrajectory {
    /// Provide 2 to 100,000 poses (at least three for quadratic splines).
    /// Unit quaternions have a norm tolerance of 1e-10 and their
    /// signs affect interpolation. Manual leg durations must be positive and
    /// sum exactly to the total, and allow pure rotation. Automatic timing
    /// needs positive distances between consecutive Cartesian positions.
    pub fn new(
        duration: f64,
        waypoints: &[Frame],
        position: Position,
        rotation: Rotation,
        timing: Timing,
        durations: Option<&[f64]>,
    ) -> Option<Self> {
        if !(2..=100_000).contains(&waypoints.len()) {
            return None;
        }
        let lengths: Vec<_> = waypoints
            .windows(2)
            .map(|w| (w[1].position - w[0].position).norm())
            .collect();
        let automatic = durations.is_none();
        let durations = segment_durations(duration, &lengths, durations)?;
        let mut cumulative = Vec::new();
        if automatic {
            cumulative.push(0.);
            for &d in &durations {
                cumulative.push(cumulative.last()? + d);
            }
        }
        let positions = waypoints.iter().map(|w| w.position).collect();
        let path = match position {
            Position::Bezier => Path::Bezier(BezierCurve::new(positions, false)?),
            Position::Line | Position::BSpline2 => Path::Spline(LineBSpline::new(
                if position == Position::Line { 1 } else { 2 },
                positions,
                None,
                false,
            )?),
        };
        let rotations = waypoints.iter().map(|w| w.rotation).collect();
        let orientation = match rotation {
            Rotation::Squad => Orientation::Squad(Squad::new(rotations, None, false)?),
            Rotation::BSpline1 | Rotation::BSpline2 => Orientation::Spline(RotationSpline::new(
                if rotation == Rotation::BSpline1 { 1 } else { 2 },
                rotations,
                None,
                false,
            )?),
        };
        let widths = match timing {
            Timing::Single(_) => std::slice::from_ref(&duration),
            Timing::Piecewise(_) => &durations,
        };
        let segments: Vec<_> = widths
            .iter()
            .map(|&duration| Segment {
                duration,
                c0: true,
                ..Segment::default()
            })
            .collect();
        let sequence = Sequence::new(0., false, &segments, |i, t| {
            timing.sample(t, duration, &durations, i)
        })?;
        Some(Self {
            path,
            orientation,
            duration,
            durations,
            cumulative,
            timing,
            sequence,
        })
    }

    pub fn duration(&self) -> f64 {
        self.duration
    }
    pub fn durations(&self) -> &[f64] {
        &self.durations
    }
    /// Automatic cumulative times include zero. Empty for manual durations, as in Chrono.
    pub fn cumulative(&self) -> &[f64] {
        &self.cumulative
    }

    /// Both channels use this normalized path coordinate. The non-clamped
    /// sequence returns zero outside `[0, end)`, including at the end.
    pub fn parameter(&self, time: f64) -> Option<f64> {
        Some(
            self.sequence.sample(time, |i, t| {
                self.timing.sample(t, self.duration, &self.durations, i)
            })?[0],
        )
    }

    /// Evaluate the world position and signed orientation at time in seconds.
    pub fn evaluate(&self, time: f64) -> Option<Frame> {
        let u = self.parameter(time)?;
        let position = match &self.path {
            Path::Bezier(path) => path.sample(u)?.position,
            Path::Spline(path) => path.evaluate(u)?,
        };
        let rotation = match &self.orientation {
            Orientation::Spline(path) => path.orientation(u)?,
            Orientation::Squad(path) => path.orientation(u)?,
        };
        position.is_finite().then_some(Frame { position, rotation })
    }
}
