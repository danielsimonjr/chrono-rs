//! The two input drivers of the track test rig: `ChTrackTestRigDataDriver` and
//! `ChTrackTestRigRoadDriver`.
//!
//! A driver turns a time into the displacement and speed of each post and a
//! throttle. The data driver reads a table of time, one displacement per post and
//! the throttle, and interpolates each column with a cubic spline. The road driver
//! reads a road profile of position and height and moves it past the posts at a
//! constant speed. Both read the text of the file; file access is the caller's job.
//!
//! Differences from Chrono, all on inputs for which Chrono reads an empty
//! container or compares unordered values:
//! * An empty table, and a table with two rows of the same time, are rejected.
//!   Chrono calls `front()` on an empty vector, and sorts equal times in an
//!   unspecified order.
//! * A road profile whose positions do not increase is rejected.
//! * A number must be plain decimal text: `inf`, `nan` and letters are rejected.
//!
//! Chrono documents the post speed as the rate of change of the displacement, but its
//! road driver stores the slope of the road, and keeps the last slope of a post that
//! is off the profile. The road driver here gives the rate of change, which is the
//! slope times the road speed and zero off the profile.
//! [TestRigRoadDriver::compiled_quirks] selects the values of the C++ code.

use crate::cubic_spline::CubicSpline;

/// The first `count` numbers of a line, or `None` when the line has fewer.
fn numbers(line: &str, count: usize) -> Option<Vec<f64>> {
    let mut tokens = line.split_whitespace();
    (0..count)
        .map(|_| {
            let token = tokens.next()?;
            token
                .chars()
                .all(|c| c.is_ascii_digit() || "+-.eE".contains(c))
                .then(|| token.parse::<f64>().ok())
                .flatten()
                .filter(|v| v.is_finite())
        })
        .collect()
}

/// The rows of a table with `count` numbers per row. Reading stops at the first
/// row that does not have them, as the stream loop of Chrono does.
fn rows(text: &str, count: usize) -> Vec<Vec<f64>> {
    text.lines()
        .map_while(|line| numbers(line, count))
        .collect()
}

/// What a driver reports after a call to `synchronize`.
#[derive(Clone, Debug, PartialEq)]
pub struct RigInputs {
    /// Displacement of each post in m.
    pub displacement: Vec<f64>,
    /// Speed of each post in m/s.
    pub speed: Vec<f64>,
    /// Throttle in [0, 1].
    pub throttle: f64,
    /// Time of the last call in s.
    pub time: f64,
    /// Whether the input data has run out.
    pub ended: bool,
}

impl RigInputs {
    fn new(posts: usize) -> Self {
        Self {
            displacement: vec![0.; posts],
            speed: vec![0.; posts],
            throttle: 0.,
            time: 0.,
            ended: false,
        }
    }

    /// Whether the time of the last call is past `delay`, as `Started` of Chrono.
    pub fn started(&self, delay: f64) -> bool {
        self.time > delay
    }

    /// The inputs as numbers: the time, the started flag for `delay`, the ended
    /// flag, the throttle, the displacement of each post and the speed of each post.
    pub fn to_numbers(&self, delay: f64) -> Vec<f64> {
        let mut out = vec![
            self.time,
            f64::from(self.started(delay)),
            f64::from(self.ended),
            self.throttle,
        ];
        out.extend(&self.displacement);
        out.extend(&self.speed);
        out
    }
}

/// `ChTrackTestRigDataDriver`.
#[derive(Clone, Debug)]
pub struct TestRigDataDriver {
    displacement: Vec<CubicSpline>,
    throttle: CubicSpline,
    last_time: f64,
    last_displacement: Vec<f64>,
    last_throttle: f64,
    delay: f64,
    inputs: RigInputs,
}

impl TestRigDataDriver {
    /// Read a table of time, `posts` displacements and the throttle. The rows are
    /// sorted by time. A spline starts one second before the first row at zero
    /// displacement and zero throttle. `delay` is the time before the driver acts.
    pub fn from_text(text: &str, posts: usize, delay: f64) -> Option<Self> {
        if posts == 0 || !delay.is_finite() {
            return None;
        }
        let mut table = rows(text, posts + 2);
        table.sort_by(|a, b| a[0].total_cmp(&b[0]));
        let first = table.first()?[0];
        let mut times = vec![first - 1.];
        times.extend(table.iter().map(|r| r[0]));
        let column = |c: usize| {
            let mut values = vec![0.];
            values.extend(table.iter().map(|r| r[c]));
            CubicSpline::new(&times, &values)
        };
        let displacement = (1..=posts).map(column).collect::<Option<Vec<_>>>()?;
        let last = table.last()?;
        Some(Self {
            displacement,
            throttle: column(posts + 1)?,
            last_time: last[0],
            last_displacement: last[1..=posts].to_vec(),
            last_throttle: last[posts + 1],
            delay,
            inputs: RigInputs::new(posts),
        })
    }

    /// Set the inputs for `time`. Before the delay all inputs are zero. After the
    /// last row of the table the displacements and the throttle keep their last
    /// values, the speeds are zero and the driver has ended for good.
    pub fn synchronize(&mut self, time: f64) -> Option<()> {
        if !time.is_finite() {
            return None;
        }
        let inputs = &mut self.inputs;
        inputs.time = time;
        if time < self.delay {
            inputs.displacement.fill(0.);
            inputs.speed.fill(0.);
            inputs.throttle = 0.;
            return Some(());
        }
        let time = time - self.delay;
        if time > self.last_time {
            inputs.ended = true;
            inputs.displacement.clone_from(&self.last_displacement);
            inputs.throttle = self.last_throttle;
            inputs.speed.fill(0.);
            return Some(());
        }
        for (i, spline) in self.displacement.iter().enumerate() {
            let [value, speed, _] = spline.evaluate(time)?;
            inputs.displacement[i] = value;
            inputs.speed[i] = speed;
        }
        inputs.throttle = self.throttle.evaluate(time)?[0].clamp(0., 1.);
        Some(())
    }

    pub fn inputs(&self) -> &RigInputs {
        &self.inputs
    }

    pub fn delay(&self) -> f64 {
        self.delay
    }
}

/// `ChTrackTestRigRoadDriver`.
#[derive(Clone, Debug)]
pub struct TestRigRoadDriver {
    /// Report the speeds as the C++ code does: the slope of the road, and the last
    /// slope for a post off the profile. False by default.
    pub compiled_quirks: bool,
    road: CubicSpline,
    min: f64,
    max: f64,
    speed: f64,
    locations: Vec<f64>,
    delay: f64,
    inputs: RigInputs,
}

impl TestRigRoadDriver {
    /// Read a table of road position and height, with `locations` the position of
    /// each post along the road at time zero and `speed` the speed of the road.
    pub fn from_text(text: &str, speed: f64, locations: &[f64], delay: f64) -> Option<Self> {
        if locations.is_empty()
            || !speed.is_finite()
            || !delay.is_finite()
            || !locations.iter().all(|v| v.is_finite())
        {
            return None;
        }
        let table = rows(text, 2);
        let (x, z): (Vec<f64>, Vec<f64>) = table.iter().map(|r| (r[0], r[1])).unzip();
        Some(Self {
            compiled_quirks: false,
            road: CubicSpline::new(&x, &z)?,
            min: *x.first()?,
            max: *x.last()?,
            speed,
            locations: locations.to_vec(),
            delay,
            inputs: RigInputs::new(locations.len()),
        })
    }

    /// Set the inputs for `time`. The displacements and the speeds are zero outside
    /// the profile and before the delay, and the throttle is always zero. The driver
    /// has ended when every post is past the last position of the profile.
    pub fn synchronize(&mut self, time: f64) -> Option<()> {
        if !time.is_finite() {
            return None;
        }
        let inputs = &mut self.inputs;
        inputs.time = time;
        inputs.displacement.fill(0.);
        if !self.compiled_quirks {
            inputs.speed.fill(0.);
        }
        inputs.throttle = 0.;
        if time < self.delay {
            return Some(());
        }
        let time = time - self.delay;
        inputs.ended = true;
        for (i, location) in self.locations.iter().enumerate() {
            let x = time * self.speed + location;
            if x < self.max {
                inputs.ended = false;
            }
            if x <= self.min || x >= self.max {
                continue;
            }
            let [value, slope, _] = self.road.evaluate(x)?;
            inputs.displacement[i] = value;
            inputs.speed[i] = if self.compiled_quirks {
                slope
            } else {
                slope * self.speed
            };
        }
        Some(())
    }

    pub fn inputs(&self) -> &RigInputs {
        &self.inputs
    }

    pub fn delay(&self) -> f64 {
        self.delay
    }
}

/// `ChTrackTestRigInteractiveDriver`: keyboard control of the posts and the throttle
/// of the track test rig, independent of any keyboard event handler.
///
/// One post at a time is active. Each increment or decrement moves its displacement
/// by the displacement step, and each throttle increment or decrement moves the
/// throttle by the throttle step. `SetDisplacement` and `SetThrottle` of
/// `ChTrackTestRigDriver` clamp both inputs to [-1, 1]. The speeds stay zero, the
/// driver never ends, and `synchronize` only records the time.
///
/// Differences from Chrono:
/// * The post count is given at construction and must be at least one. Chrono reads
///   it in `Initialize`; before that call, and with zero posts, `NextPost` divides by
///   an unset or zero count and the post calls index an empty vector.
/// * The time of the last call starts at zero. Chrono leaves it unset until the
///   first `Synchronize`, so `Started` reads an unset value.
/// * The steps must be finite.
/// * The info message names the active post. Chrono sets "Active post: 0" in the
///   constructor and never changes it; [Self::compiled_quirks] keeps that text.
#[derive(Clone, Debug)]
pub struct TestRigInteractiveDriver {
    /// Keep the info message of the C++ code, "Active post: 0" whatever the active
    /// post. False by default.
    pub compiled_quirks: bool,
    displacement_delta: f64,
    throttle_delta: f64,
    current: usize,
    delay: f64,
    inputs: RigInputs,
}

impl TestRigInteractiveDriver {
    /// Default displacement step, 1/250, as in Chrono.
    pub const DISPLACEMENT_DELTA: f64 = 1. / 250.;
    /// Default throttle step, 1/50, as in Chrono.
    pub const THROTTLE_DELTA: f64 = 1. / 50.;

    /// A driver for `posts` posts with `delay` the time in s before the driver acts.
    /// All inputs start at zero and post 0 is active.
    pub fn new(posts: usize, delay: f64) -> Option<Self> {
        if posts == 0 || !delay.is_finite() {
            return None;
        }
        Some(Self {
            compiled_quirks: false,
            displacement_delta: Self::DISPLACEMENT_DELTA,
            throttle_delta: Self::THROTTLE_DELTA,
            current: 0,
            delay,
            inputs: RigInputs::new(posts),
        })
    }

    /// `SetDisplacementDelta`: the displacement step of one increment. Chrono
    /// documents it as the time to move the input from 0 to 1, but adds it to the
    /// displacement at each call. A non-finite step is rejected.
    pub fn set_displacement_delta(&mut self, delta: f64) -> Option<()> {
        delta.is_finite().then(|| self.displacement_delta = delta)
    }

    /// `SetThrottleDelta`: the throttle step of one increment. A non-finite step is
    /// rejected.
    pub fn set_throttle_delta(&mut self, delta: f64) -> Option<()> {
        delta.is_finite().then(|| self.throttle_delta = delta)
    }

    pub fn displacement_delta(&self) -> f64 {
        self.displacement_delta
    }

    pub fn throttle_delta(&self) -> f64 {
        self.throttle_delta
    }

    /// The index of the active post.
    pub fn current_post(&self) -> usize {
        self.current
    }

    /// `GetPost`: the displacement of the active post.
    pub fn post(&self) -> f64 {
        self.inputs.displacement[self.current]
    }

    /// `NextPost`: activate the next post, from the last back to the first.
    pub fn next_post(&mut self) {
        self.current = (self.current + 1) % self.inputs.displacement.len();
    }

    /// `PreviousPost`: activate the previous post, from the first to the last.
    pub fn previous_post(&mut self) {
        let posts = self.inputs.displacement.len();
        self.current = (self.current + posts - 1) % posts;
    }

    /// `IncreasePost`: add one step to the active post, clamped to [-1, 1].
    pub fn increase_post(&mut self) {
        let value = &mut self.inputs.displacement[self.current];
        *value = clamp(*value + self.displacement_delta);
    }

    /// `DecreasePost`: subtract one step from the active post, clamped to [-1, 1].
    pub fn decrease_post(&mut self) {
        let value = &mut self.inputs.displacement[self.current];
        *value = clamp(*value - self.displacement_delta);
    }

    /// `IncreaseThrottle`: add one step to the throttle, clamped to [-1, 1].
    pub fn increase_throttle(&mut self) {
        self.inputs.throttle = clamp(self.inputs.throttle + self.throttle_delta);
    }

    /// `DecreaseThrottle`: subtract one step from the throttle, clamped to [-1, 1].
    pub fn decrease_throttle(&mut self) {
        self.inputs.throttle = clamp(self.inputs.throttle - self.throttle_delta);
    }

    /// `Synchronize`: record the time in s. A non-finite time is rejected.
    pub fn synchronize(&mut self, time: f64) -> Option<()> {
        time.is_finite().then(|| self.inputs.time = time)
    }

    /// `GetInfoMessage`: the text that a visual system shows.
    pub fn info_message(&self) -> String {
        let post = if self.compiled_quirks {
            0
        } else {
            self.current
        };
        format!("Active post: {post}")
    }

    pub fn inputs(&self) -> &RigInputs {
        &self.inputs
    }

    pub fn delay(&self) -> f64 {
        self.delay
    }
}

/// `ChClamp` to [-1, 1], the default range of `SetDisplacement` and `SetThrottle`. Both
/// keep a NaN and the sign of zero.
fn clamp(value: f64) -> f64 {
    value.clamp(-1., 1.)
}
