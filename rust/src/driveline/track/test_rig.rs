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

use super::TrackAssemblyParts;
use crate::cubic_spline::CubicSpline;
use crate::cxx_text::stream;
use crate::math::{Frame, Vec3};
use crate::wheeled::PlotClock;

/// The most numbers of the table of a data or road driver: 2^18 (2 MiB), with the splines that interpolate them.
pub const MAX_TABLE_NUMBERS: usize = 1 << 18;

/// The rows of a table with `count` numbers per row, read as the `std::istringstream >> double` loop of Chrono:
/// reading stops at the first row that does not have them. `None` above [MAX_TABLE_NUMBERS] numbers.
fn rows(text: &str, count: usize) -> Option<Vec<Vec<f64>>> {
    crate::driver::istream_rows(text, count, MAX_TABLE_NUMBERS)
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

    /// The header that `ChTrackTestRigDriver::LogInit` writes: `Time`, `Displ0` to
    /// `Displ{n-1}` and `Throttle`, separated by tabs.
    pub fn log_header(&self) -> String {
        let mut line = String::from("Time\t");
        for i in 0..self.displacement.len() {
            line.push_str(&format!("Displ{i}\t"));
        }
        line.push_str("Throttle\n");
        line
    }

    /// The line that `ChTrackTestRigDriver::Log(time)` appends: the time, the
    /// displacement of each post and the throttle, separated by tabs, in the default
    /// stream format of C++ (6 significant digits).
    pub fn log_line(&self, time: f64) -> String {
        let mut line = format!("{}\t", stream(time));
        for d in &self.displacement {
            line.push_str(&format!("{}\t", stream(*d)));
        }
        line.push_str(&format!("{}\n", stream(self.throttle)));
        line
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
        let mut table = rows(text, posts.checked_add(2)?)?;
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
        let table = rows(text, 2)?;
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

    /// The result of `GetInfoMessage`, which does not depend on the inputs.
    pub const INFO_MESSAGE: &'static str = "Road driver inputs";
}

/// `SetPlotOutput` and `PlotOutput` of `ChTrackTestRig`: the positions of the sprocket, the idler wheel and the road
/// wheels at the output times, as the text of the plot file. The gnuplot script of a build with Chrono::Postprocess is
/// not written.
#[derive(Clone, Debug, PartialEq)]
pub struct TrackRigPlot {
    clock: PlotClock,
    text: String,
}

impl TrackRigPlot {
    /// Largest length of the text in bytes: a row that would pass it is dropped. The C++ rig keeps every row.
    pub const MAX_BYTES: usize = 16 << 20;

    /// `SetPlotOutput(step)`. `None` for a step in s that is negative or not finite.
    pub fn new(step: f64) -> Option<Self> {
        Some(Self {
            clock: PlotClock::new(step)?,
            text: String::new(),
        })
    }

    /// The test of `Advance` at the time after the step in s: whether a row is due now. `started` is the result of
    /// [RigInputs::started] of the driver; until then the next output time follows the clock.
    pub fn due(&mut self, time: f64, started: bool) -> bool {
        self.clock.due(time, started)
    }

    /// `CollectPlotData`: append the time in s and the positions in m of the sprocket, the idler wheel and each road
    /// wheel, with six digits and a space after each value.
    pub fn collect(&mut self, time: f64, sprocket: Vec3, idler: Vec3, road_wheels: &[Vec3]) {
        let points = [sprocket, idler];
        let numbers = points
            .iter()
            .chain(road_wheels)
            .flat_map(|p| [p.x, p.y, p.z]);
        let mut row: String = std::iter::once(time)
            .chain(numbers)
            .map(|v| stream(v) + " ")
            .collect();
        row.push('\n');
        if self.text.len() + row.len() <= Self::MAX_BYTES {
            self.text.push_str(&row);
        }
    }

    /// The text of the file that `PlotOutput` writes (`name.txt`).
    pub fn text(&self) -> &str {
        &self.text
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

/// The commands of one `ChTrackTestRig::Advance` call.
#[derive(Clone, Debug, PartialEq)]
pub struct RigCommand {
    /// Setpoint of each post actuator in m (`GetActuatorDisp`).
    pub setpoint: Vec<f64>,
    /// Setpoint rate of each post actuator in m/s.
    pub setpoint_speed: Vec<f64>,
    /// Displacement input of each post in [-1, 1] (`GetDisplacementInput`).
    pub displacement: Vec<f64>,
    /// Throttle input (`GetThrottleInput`).
    pub throttle: f64,
    /// Load applied to the sprocket axle shaft in N·m: minus the maximum torque
    /// times the throttle.
    pub axle_load: f64,
}

/// `ChTrackTestRig`: the posts under the road wheels of one track assembly on a
/// fixed chassis, and the input stage of each step.
///
/// The rig places one post under each road wheel, at the suspension location, at
/// the height of the lowest road wheel, less the wheel radius, and with a track also less the shoe height and
/// 0.2 m. Its driver reads the post positions along X, measured from the idler
/// wheel when the sprocket is behind the idler. With a ride height, the actuators
/// first move the posts by the offset that brings post 0 to minus the ride height,
/// ramped over the delay; after the delay each setpoint is the offset plus the
/// displacement limit times the driver displacement, and the axle load is minus
/// the maximum torque times the throttle.
///
/// The step reads the driver inputs before it synchronizes the driver, so pass the
/// inputs of the previous call to the driver.
///
/// Differences from Chrono:
/// * During the delay the throttle and the displacement inputs are zero, as the
///   delay branch of `Advance` sets them. Chrono then overwrites both with the
///   driver values, so a driver that gives a throttle during the delay turns the
///   sprocket; [Self::compiled_quirks] keeps that.
/// * A zero delay is valid: the ramp is never used. A negative or non-finite
///   setting is rejected.
#[derive(Clone, Debug, PartialEq)]
pub struct TrackTestRig {
    /// Report the throttle and displacement inputs of the driver during the delay,
    /// as the C++ code does, and the mass of 0 that the compiled rig reports
    /// ([super::RigDynamics::mass]). False by default.
    pub compiled_quirks: bool,
    posts: Vec<Vec3>,
    post_radius: f64,
    locations: Vec<f64>,
    ride_height: Option<f64>,
    limit: f64,
    delay: f64,
    max_torque: f64,
    offset: f64,
}

impl TrackTestRig {
    /// Post height in m.
    pub const POST_HEIGHT: f64 = 0.1;

    /// The rig of an assembly at the origin of a fixed chassis, with or without the
    /// track shoes. No ride height, zero limit, delay and torque, as in Chrono.
    pub fn new(parts: &TrackAssemblyParts, create_track: bool) -> Option<Self> {
        let description = &parts.description;
        // `ChTrackWheel::Initialize` centres each road wheel at its suspension location.
        let wheels: Vec<Vec3> = description.suspensions.iter().map(|s| s.location).collect();
        let radius = parts.suspensions.first()?.wheel.radius;
        let lowest = wheels.iter().map(|w| w.z).fold(f64::INFINITY, f64::min);
        let drop = if create_track {
            radius + parts.shoe.height() + 0.2
        } else {
            radius
        };
        let z = lowest - drop;
        let posts: Vec<Vec3> = wheels.iter().map(|w| Vec3::new(w.x, w.y, z)).collect();
        let idler_x = parts
            .idler
            .carrier_pose(Frame::IDENTITY, description.idler.location)?
            .wheel
            .x;
        let front_sprocket = description.sprocket.location.x > idler_x;
        let locations = posts
            .iter()
            .map(|p| if front_sprocket { p.x } else { p.x - idler_x })
            .collect();
        z.is_finite().then_some(Self {
            compiled_quirks: false,
            posts,
            post_radius: 0.9 * radius,
            locations,
            ride_height: None,
            limit: 0.,
            delay: 0.,
            max_torque: 0.,
            offset: 0.,
        })
    }

    /// `SetInitialRideHeight`: the height in m of the sprocket frame above the
    /// posts. Chrono ignores a height that is not positive; so does the rig.
    pub fn set_initial_ride_height(&mut self, height: f64) -> Option<()> {
        height.is_finite().then(|| {
            self.ride_height = (height > 0.).then_some(height);
            self.offset = self.ride_height.map_or(0., |h| -h - self.posts[0].z);
        })
    }

    /// `SetDisplacementLimit` in m.
    pub fn set_displacement_limit(&mut self, limit: f64) -> Option<()> {
        limit.is_finite().then(|| self.limit = limit)
    }

    /// `SetDisplacementDelay` in s.
    pub fn set_displacement_delay(&mut self, delay: f64) -> Option<()> {
        (delay.is_finite() && delay >= 0.).then(|| self.delay = delay)
    }

    /// `SetMaxTorque` in N·m.
    pub fn set_max_torque(&mut self, torque: f64) -> Option<()> {
        torque.is_finite().then(|| self.max_torque = torque)
    }

    /// The post positions in the chassis frame in m.
    pub fn posts(&self) -> &[Vec3] {
        &self.posts
    }

    /// The post radius in m: 0.9 times the road wheel radius.
    pub fn post_radius(&self) -> f64 {
        self.post_radius
    }

    /// The post locations that `Initialize` gives the driver, in m.
    pub fn driver_locations(&self) -> &[f64] {
        &self.locations
    }

    /// The delay of the driver: the displacement delay of the rig.
    pub fn delay(&self) -> f64 {
        self.delay
    }

    /// `GetRideHeight` at the start: minus the height of post 0.
    pub fn ride_height(&self) -> f64 {
        -self.posts[0].z
    }

    /// The setpoint offset in m that brings post 0 to the ride height.
    pub fn displacement_offset(&self) -> f64 {
        self.offset
    }

    /// The input stage of `Advance` at `time` in s, with `driver` the inputs of the
    /// driver before its synchronization at `time`. `None` for a negative or
    /// non-finite time or a driver with another post count.
    pub fn advance(&self, time: f64, driver: &RigInputs) -> Option<RigCommand> {
        let n = self.posts.len();
        if !time.is_finite()
            || time < 0.
            || driver.displacement.len() != n
            || driver.speed.len() != n
        {
            return None;
        }
        let waiting = time < self.delay;
        let mut command = RigCommand {
            setpoint: vec![0.; n],
            setpoint_speed: vec![0.; n],
            displacement: driver.displacement.clone(),
            throttle: driver.throttle,
            axle_load: 0.,
        };
        for i in 0..n {
            if waiting {
                command.setpoint[i] = self.offset * time / self.delay;
            } else {
                command.setpoint[i] = self.offset + self.limit * driver.displacement[i];
                command.setpoint_speed[i] = self.limit * driver.speed[i];
            }
        }
        if waiting && !self.compiled_quirks {
            command.throttle = 0.;
            command.displacement.fill(0.);
        }
        command.axle_load = -self.max_torque * command.throttle;
        Some(command)
    }
}
