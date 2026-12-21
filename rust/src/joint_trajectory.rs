//! Industrial robot joint interpolation from TrajectoryInterpolatorJointSpace.
//! Chrono builds one unclamped sequence per joint from waypoint differences.
//! Values are therefore displacements from the first waypoint. They return
//! to zero at the end of the last segment.

use crate::functions::{cycloidal, poly345, ramp, Sample};
use crate::motion_profile::const_acc;
use crate::sequence::{Segment, Sequence};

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

#[derive(Clone, Debug)]
pub struct JointTrajectory {
    law: TimeLaw,
    durations: Vec<f64>,
    cumulative: Vec<f64>,
    deltas: Vec<Vec<f64>>,
    joints: Vec<Sequence>,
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
        let count = waypoints.len();
        let width = waypoints.first()?.len();
        if !(2..=65536).contains(&count)
            || !(1..=4096).contains(&width)
            || count * width > 1_000_000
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
        let automatic = durations.is_none();
        let durations = segment_durations(duration, &lengths, durations)?;
        let mut cumulative = Vec::new();
        if automatic {
            let mut elapsed = 0.;
            cumulative.push(elapsed);
            for &dt in &durations {
                elapsed += dt;
                cumulative.push(elapsed);
            }
        }
        let segments: Vec<_> = durations
            .iter()
            .map(|&duration| Segment {
                duration,
                c0: true,
                ..Segment::default()
            })
            .collect();
        let joints = (0..width)
            .map(|j| {
                Sequence::new(0., false, &segments, |i, t| {
                    law.sample(t, deltas[i][j], durations[i])
                })
            })
            .collect::<Option<_>>()?;
        Some(Self {
            law,
            durations,
            cumulative,
            deltas,
            joints,
        })
    }

    pub fn durations(&self) -> &[f64] {
        &self.durations
    }

    /// Chrono only populates cumulative times for automatic timing.
    pub fn cumulative(&self) -> &[f64] {
        &self.cumulative
    }

    /// Per-joint displacement, speed, acceleration and sequence jerk.
    pub fn sample(&self, time: f64) -> Option<Vec<Sample>> {
        self.joints
            .iter()
            .enumerate()
            .map(|(j, sequence)| {
                sequence.sample(time, |i, t| {
                    self.law.sample(t, self.deltas[i][j], self.durations[i])
                })
            })
            .collect()
    }

    pub fn evaluate(&self, time: f64) -> Option<Vec<f64>> {
        Some(self.sample(time)?.into_iter().map(|s| s[0]).collect())
    }
}
