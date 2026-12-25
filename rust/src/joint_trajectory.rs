//! Industrial robot joint interpolation from TrajectoryInterpolatorJointSpace.
//! Chrono builds one unclamped sequence per joint from waypoint differences.
//! Values are therefore displacements from the first waypoint. They return
//! to zero at the end of the last segment.

use crate::functions::{cycloidal, poly345, ramp, Sample};
use crate::motion_profile::const_acc;
use crate::sequence::{Segment, Sequence};

/// Largest number of joint values, waypoints times joints, of a trajectory with its appended legs.
/// Two calls at the limit take about 80 MiB of Wasm memory.
pub const MAX_SCALARS: usize = 400_000;
/// Largest number of legs of a trajectory with the appended ones.
pub const MAX_LEGS: usize = 1 << 17;

/// Timing profile for each change of joint configuration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TimeLaw {
    Linear,
    Poly345,
    ConstAcc,
    Cycloidal,
}

impl TimeLaw {
    /// Evaluate a joint segment at local time x.
    pub fn sample(self, x: f64, height: f64, width: f64) -> Sample {
        match self {
            Self::Linear => ramp(x, 0., height / width),
            Self::Poly345 => poly345(x, height, width),
            Self::ConstAcc => const_acc(x, height, 1. / 3., 2. / 3., width),
            Self::Cycloidal => cycloidal(x, height, width),
        }
    }
}

/// Explicit durations allow stationary segments. Automatic timing requires
/// positive lengths so every segment advances the clock.
pub(crate) fn segment_durations(
    duration: f64,
    lengths: &[f64],
    durations: Option<&[f64]>,
) -> Option<Vec<f64>> {
    if !duration.is_finite() || duration <= 0. || lengths.is_empty() {
        return None;
    }
    let times = if let Some(times) = durations {
        if times.len() != lengths.len() || times.iter().sum::<f64>() != duration {
            return None;
        }
        times.to_vec()
    } else {
        let total = lengths.iter().sum::<f64>();
        if !total.is_finite() || total <= 0. {
            return None;
        }
        lengths.iter().map(|l| l / total * duration).collect()
    };
    let mut elapsed = 0.;
    for &dt in &times {
        let next = elapsed + dt;
        if !next.is_finite() || next <= elapsed {
            return None;
        }
        elapsed = next;
    }
    Some(times)
}

/// `TrajectoryInterpolator`: the times of an interpolated list of waypoints.
///
/// As in the C++, a setter changes what the getters return, and the motion
/// changes with the next `setup` of the interpolator, which takes the times as arguments.
pub trait TrajectoryInterpolator {
    /// `GetTotalMotionTime` in s, 0 for an interpolator without waypoints.
    fn total_motion_time(&self) -> f64;

    /// `SetTotalMotionTime` in s. False, with nothing changed, unless the time is positive and finite.
    fn set_total_motion_time(&mut self, total: f64) -> bool;

    /// `SetDurations` in s, one for each leg. False, with nothing changed, for
    /// a wrong count (the C++ throws) or a duration that is not positive and finite.
    fn set_durations(&mut self, durations: &[f64]) -> bool;

    /// `GetDurations`.
    fn durations(&self) -> &[f64];

    /// `GetMotionTimesCumulative`: starts at 0, and is empty when the durations were given.
    fn motion_times_cumulative(&self) -> &[f64];
}

/// The times that both interpolators store.
#[derive(Clone, Debug, Default)]
pub(crate) struct MotionTimes {
    pub(crate) total: f64,
    pub(crate) durations: Vec<f64>,
    pub(crate) cumulative: Vec<f64>,
}

impl MotionTimes {
    /// `AutoComputeTrajectoryDurations` when `durations` is `None`, see [`segment_durations`].
    pub(crate) fn new(total: f64, lengths: &[f64], durations: Option<&[f64]>) -> Option<Self> {
        let automatic = durations.is_none();
        let durations = segment_durations(total, lengths, durations)?;
        let mut cumulative = Vec::new();
        if automatic {
            let mut elapsed = 0.;
            cumulative.push(elapsed);
            for &dt in &durations {
                elapsed += dt;
                cumulative.push(elapsed);
            }
        }
        Some(Self {
            total,
            durations,
            cumulative,
        })
    }

    pub(crate) fn set_total(&mut self, total: f64) -> bool {
        let ok = total.is_finite() && total > 0.;
        if ok {
            self.total = total;
        }
        ok
    }

    pub(crate) fn set_durations(&mut self, durations: &[f64]) -> bool {
        let ok = durations.len() == self.durations.len()
            && durations.iter().all(|d| d.is_finite() && *d > 0.);
        if ok {
            self.durations.copy_from_slice(durations);
        }
        ok
    }
}

/// Motion of every joint between two waypoints.
#[derive(Clone, Debug)]
struct Leg {
    law: TimeLaw,
    duration: f64,
    delta: Vec<f64>,
}

/// `TrajectoryInterpolatorJointSpace`. The default value is the default
/// constructor: no joints and no times, until [`JointTrajectory::setup`].
#[derive(Clone, Debug, Default)]
pub struct JointTrajectory {
    times: MotionTimes,
    legs: Vec<Leg>,
    joints: Vec<Sequence>,
    compiled_quirks: bool,
}

impl TrajectoryInterpolator for JointTrajectory {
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

impl JointTrajectory {
    /// Prepare a sequence of finite, equally sized joint configurations.
    /// Durations default to Euclidean distance weighting. Supplied times
    /// must sum exactly to duration, following the C++ constructor.
    pub fn new(
        duration: f64,
        waypoints: &[Vec<f64>],
        law: TimeLaw,
        durations: Option<&[f64]>,
    ) -> Option<Self> {
        let mut trajectory = Self::default();
        trajectory
            .setup(duration, waypoints, law, durations)
            .then_some(trajectory)
    }

    /// `Setup`: replaces the motion. False, with nothing changed, for arguments
    /// that `new` rejects.
    ///
    /// The C++ documents a second call after a change of the settings, but it
    /// appends the new legs to the old motion functions
    /// (`TrajectoryInterpolator.cpp:306-338`), so the old motion still runs
    /// first, and it keeps the cumulative times of the last automatic timing
    /// when durations are given. `set_compiled_quirks(true)` gives that; it then rejects another
    /// number of joints.
    pub fn setup(
        &mut self,
        duration: f64,
        waypoints: &[Vec<f64>],
        law: TimeLaw,
        durations: Option<&[f64]>,
    ) -> bool {
        let Some(new) = self.rebuilt(duration, waypoints, law, durations) else {
            return false;
        };
        *self = new;
        true
    }

    fn rebuilt(
        &self,
        duration: f64,
        waypoints: &[Vec<f64>],
        law: TimeLaw,
        durations: Option<&[f64]>,
    ) -> Option<Self> {
        let count = waypoints.len();
        let width = waypoints.first()?.len();
        if !(2..=65536).contains(&count)
            || !(1..=4096).contains(&width)
            || count * width > MAX_SCALARS
            || waypoints
                .iter()
                .any(|p| p.len() != width || p.iter().any(|x| !x.is_finite()))
        {
            return None;
        }
        let deltas: Vec<Vec<f64>> = waypoints
            .windows(2)
            .map(|w| w[1].iter().zip(&w[0]).map(|(b, a)| b - a).collect())
            .collect();
        let lengths: Vec<_> = deltas
            .iter()
            .map(|step| step.iter().map(|x| x * x).sum::<f64>().sqrt())
            .collect();
        let mut times = MotionTimes::new(duration, &lengths, durations)?;
        if self.compiled_quirks && durations.is_some() {
            times.cumulative.clone_from(&self.times.cumulative);
        }
        let mut legs = if self.compiled_quirks {
            self.legs.clone()
        } else {
            Vec::new()
        };
        if legs.first().is_some_and(|leg| leg.delta.len() != width)
            || legs.len() + deltas.len() > MAX_LEGS
            || (legs.len() + deltas.len()) * width > MAX_SCALARS
        {
            return None;
        }
        legs.extend(
            deltas
                .into_iter()
                .zip(&times.durations)
                .map(|(delta, &duration)| Leg {
                    law,
                    duration,
                    delta,
                }),
        );
        let segments: Vec<_> = legs
            .iter()
            .map(|leg| Segment {
                duration: leg.duration,
                c0: true,
                ..Segment::default()
            })
            .collect();
        let joints = (0..width)
            .map(|j| {
                Sequence::new(0., false, &segments, |i, t| {
                    legs[i].law.sample(t, legs[i].delta[j], legs[i].duration)
                })
            })
            .collect::<Option<_>>()?;
        Some(Self {
            times,
            legs,
            joints,
            compiled_quirks: self.compiled_quirks,
        })
    }

    /// With `true`, `setup` appends to the motion, as compiled.
    pub fn set_compiled_quirks(&mut self, compiled: bool) {
        self.compiled_quirks = compiled;
    }

    /// Number of joints, 0 before `setup`.
    pub fn joints(&self) -> usize {
        self.joints.len()
    }

    pub fn durations(&self) -> &[f64] {
        &self.times.durations
    }

    /// Chrono only populates cumulative times for automatic timing.
    pub fn cumulative(&self) -> &[f64] {
        &self.times.cumulative
    }

    /// Per-joint displacement, speed, acceleration and sequence jerk.
    pub fn sample(&self, time: f64) -> Option<Vec<Sample>> {
        self.joints
            .iter()
            .enumerate()
            .map(|(j, sequence)| {
                sequence.sample(time, |i, t| {
                    let leg = &self.legs[i];
                    leg.law.sample(t, leg.delta[j], leg.duration)
                })
            })
            .collect()
    }

    pub fn evaluate(&self, time: f64) -> Option<Vec<f64>> {
        Some(self.sample(time)?.into_iter().map(|s| s[0]).collect())
    }
}
