// Copyright (c) 2024 projectchrono.org. BSD license, see LICENSE.
//! Operation-space robot trajectories from TrajectoryInterpolator.cpp.
//! The position and the rotation have a timing law each. The C++ gives both the law of
//! the rotation, because SetupSpaceFunction reads the member instead of its argument
//! (TrajectoryInterpolator.cpp:155); `set_compiled_quirks(true)` gives that.
pub use crate::joint_trajectory::TimeLaw;
use crate::{
    curve::BezierCurve,
    functions::{ramp, Sample},
    joint_trajectory::{MotionTimes, TrajectoryInterpolator},
    line_spline::LineBSpline,
    math::{Frame, Quat, Vec3},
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

/// The functions that `Setup` builds, with the times that they use.
#[derive(Clone, Debug)]
struct Track {
    path: Path,
    orientation: Orientation,
    duration: f64,
    durations: Vec<f64>,
    timings: [Timing; 2],
    sequences: [Sequence; 2],
}

/// `TrajectoryInterpolatorOperationSpace`. The default value is the default
/// constructor: no waypoints and no times, until [`PoseTrajectory::setup`].
#[derive(Clone, Debug, Default)]
pub struct PoseTrajectory {
    waypoints: Vec<Frame>,
    times: MotionTimes,
    track: Option<Track>,
    compiled_quirks: bool,
}

impl TrajectoryInterpolator for PoseTrajectory {
    fn total_motion_time(&self) -> f64 {
        self.times.total
    }

    fn set_total_motion_time(&mut self, total: f64) -> bool {
        self.times.set_total(total)
    }

    fn set_durations(&mut self, durations: &[f64]) -> bool {
        self.times.set_durations(durations)
    }

    fn durations(&self) -> &[f64] {
        &self.times.durations
    }

    fn motion_times_cumulative(&self) -> &[f64] {
        &self.times.cumulative
    }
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
    /// `timings` are the laws of the position and of the rotation.
    pub fn new(
        duration: f64,
        waypoints: &[Frame],
        position: Position,
        rotation: Rotation,
        timings: [Timing; 2],
        durations: Option<&[f64]>,
    ) -> Option<Self> {
        if !(2..=100_000).contains(&waypoints.len()) {
            return None;
        }
        let lengths: Vec<_> = waypoints
            .windows(2)
            .map(|w| (w[1].position - w[0].position).norm())
            .collect();
        let times = MotionTimes::new(duration, &lengths, durations)?;
        let durations = times.durations.clone();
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
        let sequence = |timing: Timing| {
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
            Sequence::new(0., false, &segments, |i, t| {
                timing.sample(t, duration, &durations, i)
            })
        };
        let sequences = [sequence(timings[0])?, sequence(timings[1])?];
        Some(Self {
            waypoints: waypoints.to_vec(),
            times,
            track: Some(Track {
                path,
                orientation,
                duration,
                durations,
                timings,
                sequences,
            }),
            compiled_quirks: false,
        })
    }

    /// `Setup`: replaces the waypoints, the times and the functions. False,
    /// with nothing changed, for arguments that `new` rejects. Given durations
    /// leave no cumulative times. With the compiled quirks the position has the
    /// law of the rotation, and given durations keep the cumulative times of an
    /// earlier call.
    pub fn setup(
        &mut self,
        duration: f64,
        waypoints: &[Frame],
        position: Position,
        rotation: Rotation,
        timings: [Timing; 2],
        durations: Option<&[f64]>,
    ) -> bool {
        let quirks = self.compiled_quirks;
        let laws = if quirks { [timings[1]; 2] } else { timings };
        let new = Self::new(duration, waypoints, position, rotation, laws, durations);
        let Some(mut new) = new else { return false };
        new.compiled_quirks = quirks;
        if quirks && durations.is_some() {
            new.times.cumulative = std::mem::take(&mut self.times.cumulative);
        }
        *self = new;
        true
    }

    /// With `true`, the next `setup` behaves as compiled.
    pub fn set_compiled_quirks(&mut self, compiled: bool) {
        self.compiled_quirks = compiled;
    }

    pub fn duration(&self) -> f64 {
        self.times.total
    }
    pub fn durations(&self) -> &[f64] {
        &self.times.durations
    }
    /// Automatic cumulative times include zero. Empty for manual durations, as in Chrono.
    pub fn cumulative(&self) -> &[f64] {
        &self.times.cumulative
    }

    /// `GetPositions`: the positions of the waypoints.
    pub fn positions(&self) -> Vec<Vec3> {
        self.waypoints.iter().map(|w| w.position).collect()
    }

    /// `GetRotations`: the signed quaternions of the waypoints.
    pub fn rotations(&self) -> Vec<Quat> {
        self.waypoints.iter().map(|w| w.rotation).collect()
    }

    /// `GetPositionSpaceFunction`: the normalized coordinate of the position path at `time` in s.
    /// The non-clamped sequence returns zero outside `[0, end)`, including at the end.
    pub fn parameter(&self, time: f64) -> Option<f64> {
        self.space(time, 0)
    }

    /// `GetRotationSpaceFunction`: the coordinate of the rotation path, as `parameter`.
    pub fn rotation_parameter(&self, time: f64) -> Option<f64> {
        self.space(time, 1)
    }

    fn space(&self, time: f64, channel: usize) -> Option<f64> {
        let track = self.track.as_ref()?;
        let timing = track.timings[channel];
        let sample = track.sequences[channel].sample(time, |i, t| {
            timing.sample(t, track.duration, &track.durations, i)
        })?;
        Some(sample[0])
    }

    /// `GetPositionFunction`: the world position of the geometric curve at the
    /// path coordinate `u` in `[0, 1]`. The value of the C++ function at a time
    /// is `position_at(parameter(time))`.
    pub fn position_at(&self, u: f64) -> Option<Vec3> {
        let position = match &self.track.as_ref()?.path {
            Path::Bezier(path) => path.sample(u)?.position,
            Path::Spline(path) => path.evaluate(u)?,
        };
        position.is_finite().then_some(position)
    }

    /// `GetRotationFunction`: the signed quaternion of the geometric rotation
    /// at the path coordinate `u` in `[0, 1]`. The value of the C++ function at a time
    /// is `rotation_at(rotation_parameter(time))`.
    pub fn rotation_at(&self, u: f64) -> Option<Quat> {
        match &self.track.as_ref()?.orientation {
            Orientation::Spline(path) => path.orientation(u),
            Orientation::Squad(path) => path.orientation(u),
        }
    }

    /// Evaluate the world position and signed orientation at time in seconds.
    pub fn evaluate(&self, time: f64) -> Option<Frame> {
        Some(Frame {
            position: self.position_at(self.parameter(time)?)?,
            rotation: self.rotation_at(self.rotation_parameter(time)?)?,
        })
    }
}
