//! The suspension test rig of a wheeled vehicle and its drivers:
//! `ChSuspensionTestRig` (input stage of `ChSuspensionTestRigPlatform` and
//! `ChSuspensionTestRigPushrod`), `ChSuspensionTestRigDriver`,
//! `ChSuspensionTestRigDataDriver` and `ChSuspensionTestRigInteractiveDriver`.
//!
//! A driver turns a time into a steering input and a left and a right post
//! displacement, with its rate of change, for each tested axle. Displacements and
//! steering are normalized inputs in [-1, 1]; the rig scales the displacements by
//! its displacement limit in m. The data driver reads the text of a table; file
//! access is the caller's job.
//!
//! Differences from Chrono, all on inputs for which Chrono reads an empty
//! container, indexes out of range or divides by zero:
//! * A driver needs at least one axle when it is made. Chrono sets the axle count in
//!   `Initialize`; before that call `NextAxle` divides by an unset count.
//! * An empty table, a table with two rows of the same time and a time before the
//!   first spline knot are rejected. Chrono calls `begin()` on an empty vector,
//!   sorts equal times in an unspecified order, and evaluates a spline outside
//!   its range only with the assertion of `ChCubicSpline::Evaluate` disabled.
//! * A clamp range whose minimum is above its maximum and a non-finite input are
//!   rejected with the state unchanged.

mod model;
mod output;
pub use model::{RigActuator, SuspensionRigModel};
pub(crate) use output::PlotClock;
pub use output::{RigCylinder, RigPlot, RigPlotSample, RigVisualization};

use crate::cubic_spline::CubicSpline;
use crate::cxx_text::stream;
use crate::json::Value;
use crate::math::Vec3;

/// The inputs of a suspension test rig driver after a call to `synchronize`.
#[derive(Clone, Debug, PartialEq)]
pub struct SuspensionRigInputs {
    /// Steering input (`GetSteering`).
    pub steering: f64,
    /// Left post displacement input of each axle (`GetDisplacementLeft`).
    pub left: Vec<f64>,
    /// Right post displacement input of each axle (`GetDisplacementRight`).
    pub right: Vec<f64>,
    /// Rate of change of each left input in 1/s (`GetDisplacementSpeedLeft`).
    pub left_speed: Vec<f64>,
    /// Rate of change of each right input in 1/s (`GetDisplacementSpeedRight`).
    pub right_speed: Vec<f64>,
    /// Time of the last call in s. Zero before the first call, as in Chrono.
    pub time: f64,
    /// Whether the input data has run out (`Ended`).
    pub ended: bool,
}

impl SuspensionRigInputs {
    /// `ChSuspensionTestRigDriver::Initialize`: zero inputs for `axles` axles.
    fn new(axles: usize) -> Self {
        Self {
            steering: 0.,
            left: vec![0.; axles],
            right: vec![0.; axles],
            left_speed: vec![0.; axles],
            right_speed: vec![0.; axles],
            time: 0.,
            ended: false,
        }
    }

    /// The number of axles.
    pub fn axles(&self) -> usize {
        self.left.len()
    }

    /// `Started`: whether the time of the last call is past `delay`.
    pub fn started(&self, delay: f64) -> bool {
        self.time > delay
    }

    /// `SetSteering`: the steering input clamped to [`min`, `max`] as `ChClamp`
    /// does; Chrono's defaults are -1 and 1. A NaN value passes, as in Chrono. A
    /// NaN bound or a minimum above the maximum is rejected.
    pub fn set_steering(&mut self, value: f64, min: f64, max: f64) -> Option<()> {
        let value = clamp(value, min, max)?;
        self.steering = value;
        Some(())
    }

    /// `SetDisplacementLeft`: the left input of `axle`, clamped as [Self::set_steering].
    pub fn set_left(&mut self, axle: usize, value: f64, min: f64, max: f64) -> Option<()> {
        let value = clamp(value, min, max)?;
        *self.left.get_mut(axle)? = value;
        Some(())
    }

    /// `SetDisplacementRight`: the right input of `axle`, clamped as [Self::set_steering].
    pub fn set_right(&mut self, axle: usize, value: f64, min: f64, max: f64) -> Option<()> {
        let value = clamp(value, min, max)?;
        *self.right.get_mut(axle)? = value;
        Some(())
    }

    /// The inputs as numbers: the time, the started flag for `delay`, the ended
    /// flag, the steering, and per axle the left input, the right input, the left
    /// rate and the right rate.
    pub fn to_numbers(&self, delay: f64) -> Vec<f64> {
        let mut out = vec![
            self.time,
            f64::from(self.started(delay)),
            f64::from(self.ended),
            self.steering,
        ];
        let speeds = self.left_speed.iter().zip(&self.right_speed);
        for ((l, r), (ls, rs)) in self.left.iter().zip(&self.right).zip(speeds) {
            out.extend([*l, *r, *ls, *rs]);
        }
        out
    }

    /// The first line that `LogInit` writes.
    pub const LOG_HEADER: &'static str = "Time\tDisplLeft\tDisplRight\tSteering\n";

    /// The line that `Log(time)` appends: the time, the steering, then the left and
    /// right input of each axle, each followed by a tab, in the default stream
    /// format of C++ (6 significant digits). The columns do not follow
    /// [Self::LOG_HEADER], which Chrono writes in another order.
    pub fn log_line(&self, time: f64) -> String {
        let mut line = format!("{}\t{}\t", stream(time), stream(self.steering));
        for (l, r) in self.left.iter().zip(&self.right) {
            line.push_str(&format!("{}\t{}\t", stream(*l), stream(*r)));
        }
        line.push('\n');
        line
    }
}

/// `ChClamp(value, min, max)`: below `min` gives `min`, above `max` gives `max`,
/// anything else (NaN included) passes. `None` for a NaN bound or `min > max`.
fn clamp(value: f64, min: f64, max: f64) -> Option<f64> {
    if min.is_nan() || max.is_nan() || min > max {
        return None;
    }
    Some(value.clamp(min, max))
}

/// `ChSuspensionTestRigDataDriver`.
///
/// Each row of the table holds the time, the steering and the left and right
/// input of each axle; further columns are ignored. Reading stops at the first
/// row with fewer numbers, as `std::istream >> double` reads them; a table of more than [SuspensionRigDataDriver::MAX_TABLE_NUMBERS] numbers
/// is rejected. The rows are sorted by time and each column is
/// interpolated by a natural cubic spline that starts one second before the first
/// row at zero. Before the delay all inputs and rates are zero. After the last row
/// the inputs keep their last values, the rates are zero and the driver has
/// ended for good. Inside the table the steering is the spline value, not
/// clamped, as in Chrono.
#[derive(Clone, Debug)]
pub struct SuspensionRigDataDriver {
    steering: CubicSpline,
    left: Vec<CubicSpline>,
    right: Vec<CubicSpline>,
    last_time: f64,
    last: Vec<f64>,
    delay: f64,
    inputs: SuspensionRigInputs,
}

impl SuspensionRigDataDriver {
    /// The largest axle count of a driver.
    pub const MAX_AXLES: usize = 1024;
    /// The most numbers of the table: 2^18 (2 MiB), with the splines that interpolate them.
    pub const MAX_TABLE_NUMBERS: usize = 1 << 18;

    /// Read the table `text` for `axles` axles; `delay` in s is the time before
    /// the driver acts (the rig gives 0.5 s with a ride height and 0 without).
    pub fn from_text(text: &str, axles: usize, delay: f64) -> Option<Self> {
        if axles == 0 || axles > Self::MAX_AXLES || !delay.is_finite() {
            return None;
        }
        // Each number is the longest numeric prefix of what follows (`-0.1abc` gives -0.1, `0.5.3` gives 0.5 and 0.3),
        // as the `std::istream >> double` loop of `Initialize` reads it.
        let mut table = crate::driver::istream_rows(text, 2 + 2 * axles, Self::MAX_TABLE_NUMBERS)?;
        table.sort_by(|a, b| a[0].total_cmp(&b[0]));
        let first = table.first()?[0];
        let mut times = vec![first - 1.];
        times.extend(table.iter().map(|r| r[0]));
        let column = |c: usize| {
            let mut values = vec![0.];
            values.extend(table.iter().map(|r| r[c]));
            CubicSpline::new(&times, &values)
        };
        let left = (0..axles)
            .map(|i| column(2 + 2 * i))
            .collect::<Option<Vec<_>>>()?;
        let right = (0..axles)
            .map(|i| column(3 + 2 * i))
            .collect::<Option<Vec<_>>>()?;
        let last = table.last()?;
        Some(Self {
            steering: column(1)?,
            left,
            right,
            last_time: last[0],
            last: last[1..2 + 2 * axles].to_vec(),
            delay,
            inputs: SuspensionRigInputs::new(axles),
        })
    }

    /// `Synchronize`: set the inputs for `time` in s. `None`, with the state
    /// unchanged, for a non-finite time or a time before the first spline knot.
    pub fn synchronize(&mut self, time: f64) -> Option<()> {
        if !time.is_finite() {
            return None;
        }
        let mut next = self.inputs.clone();
        next.time = time;
        let n = next.axles();
        if time < self.delay {
            next.steering = 0.;
            next.left.fill(0.);
            next.right.fill(0.);
            next.left_speed.fill(0.);
            next.right_speed.fill(0.);
        } else if time - self.delay > self.last_time {
            next.ended = true;
            next.steering = self.last[0];
            for i in 0..n {
                next.left[i] = self.last[1 + 2 * i];
                next.right[i] = self.last[2 + 2 * i];
            }
            next.left_speed.fill(0.);
            next.right_speed.fill(0.);
        } else {
            let t = time - self.delay;
            next.steering = self.steering.evaluate(t)?[0];
            for i in 0..n {
                [next.left[i], next.left_speed[i], _] = self.left[i].evaluate(t)?;
                [next.right[i], next.right_speed[i], _] = self.right[i].evaluate(t)?;
            }
        }
        self.inputs = next;
        Some(())
    }

    pub fn inputs(&self) -> &SuspensionRigInputs {
        &self.inputs
    }

    /// The delay in s.
    pub fn delay(&self) -> f64 {
        self.delay
    }

    /// The time of the last row in s.
    pub fn last_time(&self) -> f64 {
        self.last_time
    }
}

/// `ChSuspensionTestRigInteractiveDriver`: keyboard steps of the inputs of one
/// active axle and of the steering. Each step adds or subtracts a delta and clamps
/// the result to [-1, 1]; the rates stay zero. `synchronize` only records the time.
///
/// Chrono documents each delta as the time to move an input from 0 to 1, but adds
/// it to the input at each key press; so does this driver.
#[derive(Clone, Debug)]
pub struct SuspensionRigInteractiveDriver {
    displacement_delta: f64,
    steering_delta: f64,
    current: usize,
    delay: f64,
    inputs: SuspensionRigInputs,
}

impl SuspensionRigInteractiveDriver {
    /// Default displacement step, 1/100, as in Chrono.
    pub const DISPLACEMENT_DELTA: f64 = 1. / 100.;
    /// Default steering step, 1/250, as in Chrono.
    pub const STEERING_DELTA: f64 = 1. / 250.;

    /// A driver for `axles` axles (at most [SuspensionRigDataDriver::MAX_AXLES])
    /// with `delay` the time in s before the driver acts. All inputs start at zero
    /// and axle 0 is active.
    pub fn new(axles: usize, delay: f64) -> Option<Self> {
        if axles == 0 || axles > SuspensionRigDataDriver::MAX_AXLES || !delay.is_finite() {
            return None;
        }
        Some(Self {
            displacement_delta: Self::DISPLACEMENT_DELTA,
            steering_delta: Self::STEERING_DELTA,
            current: 0,
            delay,
            inputs: SuspensionRigInputs::new(axles),
        })
    }

    /// `SetDisplacementDelta`. A non-finite step is rejected.
    pub fn set_displacement_delta(&mut self, delta: f64) -> Option<()> {
        delta.is_finite().then(|| self.displacement_delta = delta)
    }

    /// `SetSteeringDelta`. A non-finite step is rejected.
    pub fn set_steering_delta(&mut self, delta: f64) -> Option<()> {
        delta.is_finite().then(|| self.steering_delta = delta)
    }

    pub fn displacement_delta(&self) -> f64 {
        self.displacement_delta
    }

    pub fn steering_delta(&self) -> f64 {
        self.steering_delta
    }

    /// `GetActiveAxle`.
    pub fn active_axle(&self) -> usize {
        self.current
    }

    /// `GetLeft`: the left input of the active axle.
    pub fn left(&self) -> f64 {
        self.inputs.left[self.current]
    }

    /// `GetRight`: the right input of the active axle.
    pub fn right(&self) -> f64 {
        self.inputs.right[self.current]
    }

    /// `NextAxle`: activate the next axle, from the last back to the first.
    pub fn next_axle(&mut self) {
        self.current = (self.current + 1) % self.inputs.axles();
    }

    /// `PreviousAxle`: activate the previous axle, from the first to the last.
    pub fn previous_axle(&mut self) {
        let n = self.inputs.axles();
        self.current = (self.current + n - 1) % n;
    }

    /// `IncrementSteering`.
    pub fn increment_steering(&mut self) {
        self.inputs.steering = unit(self.inputs.steering + self.steering_delta);
    }

    /// `DecrementSteering`.
    pub fn decrement_steering(&mut self) {
        self.inputs.steering = unit(self.inputs.steering - self.steering_delta);
    }

    /// `IncrementLeft`.
    pub fn increment_left(&mut self) {
        let v = &mut self.inputs.left[self.current];
        *v = unit(*v + self.displacement_delta);
    }

    /// `DecrementLeft`.
    pub fn decrement_left(&mut self) {
        let v = &mut self.inputs.left[self.current];
        *v = unit(*v - self.displacement_delta);
    }

    /// `IncrementRight`.
    pub fn increment_right(&mut self) {
        let v = &mut self.inputs.right[self.current];
        *v = unit(*v + self.displacement_delta);
    }

    /// `DecrementRight`.
    pub fn decrement_right(&mut self) {
        let v = &mut self.inputs.right[self.current];
        *v = unit(*v - self.displacement_delta);
    }

    /// `Synchronize`: record the time in s. A non-finite time is rejected.
    pub fn synchronize(&mut self, time: f64) -> Option<()> {
        time.is_finite().then(|| self.inputs.time = time)
    }

    pub fn inputs(&self) -> &SuspensionRigInputs {
        &self.inputs
    }

    /// `SetSteering` of the base class, as [SuspensionRigInputs::set_steering].
    pub fn set_steering(&mut self, value: f64, min: f64, max: f64) -> Option<()> {
        self.inputs.set_steering(value, min, max)
    }

    /// `SetDisplacementLeft` of the base class, as [SuspensionRigInputs::set_left].
    pub fn set_left(&mut self, axle: usize, value: f64, min: f64, max: f64) -> Option<()> {
        self.inputs.set_left(axle, value, min, max)
    }

    /// `SetDisplacementRight` of the base class, as [SuspensionRigInputs::set_right].
    pub fn set_right(&mut self, axle: usize, value: f64, min: f64, max: f64) -> Option<()> {
        self.inputs.set_right(axle, value, min, max)
    }

    /// The delay in s.
    pub fn delay(&self) -> f64 {
        self.delay
    }
}

/// `ChClamp` to [-1, 1], the default range of the setters.
fn unit(value: f64) -> f64 {
    clamp(value, -1., 1.).unwrap_or(value)
}

/// The mechanism of a suspension test rig.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SuspensionRigKind {
    /// `ChSuspensionTestRigPlatform`: a post under each tire, moved by a linear
    /// actuator; the tire rolls on the post.
    Platform,
    /// `ChSuspensionTestRigPushrod`: a linear actuator on each spindle; no tire
    /// contact.
    Pushrod,
}

/// One tested axle of a suspension test rig at the design configuration of the
/// vehicle.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SuspensionRigAxle {
    /// Left and right spindle positions in the chassis frame in m.
    pub spindle: [Vec3; 2],
    /// Radius of the tire of wheel 0 in m (`ChTire::GetRadius`).
    pub tire_radius: f64,
}

/// The rig description of a `SuspensionTestRig` JSON file, as the file constructor
/// of `ChSuspensionTestRig` reads it.
#[derive(Clone, Debug, PartialEq)]
pub struct SuspensionRigSpec {
    /// "Vehicle Input File", relative to the vehicle data directory, as written.
    pub vehicle_file: String,
    /// "Test Axle Indices".
    pub axles: Vec<usize>,
    /// "Test Steering Indices"; empty when absent.
    pub steerings: Vec<usize>,
    /// "Test Subchassis Indices"; empty when absent.
    pub subchassis: Vec<usize>,
    /// "Displacement Limit" in m.
    pub displacement_limit: f64,
    /// "Initial Ride Height" in m; -1 when absent, as in Chrono.
    pub ride_height: f64,
}

impl SuspensionRigSpec {
    /// Read a rig file. `None` when the type is not "SuspensionTestRig", a required
    /// key is missing, an index is negative or not an integer, or a number is not
    /// finite. Chrono checks the type and the required keys with `assert` only.
    pub fn from_json(text: &str) -> Option<Self> {
        let root = Value::parse(text)?;
        if root.get("Type")?.as_str()? != "SuspensionTestRig" {
            return None;
        }
        let indices = |key: &str| -> Option<Vec<usize>> {
            match root.get(key) {
                None => Some(Vec::new()),
                Some(v) => v
                    .as_array()?
                    .iter()
                    .map(|i| usize::try_from(i.as_i64()?).ok())
                    .collect(),
            }
        };
        root.get("Test Axle Indices")?;
        let axles = indices("Test Axle Indices")?;
        let finite = |v: &Value| v.as_f64().filter(|x| x.is_finite());
        Some(Self {
            vehicle_file: root.get("Vehicle Input File")?.as_str()?.to_owned(),
            axles,
            steerings: indices("Test Steering Indices")?,
            subchassis: indices("Test Subchassis Indices")?,
            displacement_limit: finite(root.get("Displacement Limit")?)?,
            ride_height: match root.get("Initial Ride Height") {
                Some(v) => finite(v)?,
                None => -1.,
            },
        })
    }
}

/// The input stage of one `ChSuspensionTestRig::Advance` call.
#[derive(Clone, Debug, PartialEq)]
pub struct SuspensionRigStep {
    /// The steering input passed to the vehicle: the driver steering after the
    /// delay, otherwise the last one passed (zero at the start).
    pub steering: f64,
    /// The left and right driver displacement inputs that the rig keeps for each
    /// axle: those of the driver after the delay, otherwise the last ones kept.
    pub inputs: Vec<[f64; 2]>,
    /// The left and right actuator setpoints of each axle in m (`GetActuatorDisp`):
    /// the documented upward displacement of the post or spindle. See
    /// [SuspensionTestRig::actuator_motion] for the motion that a setpoint gives.
    pub setpoint: Vec<[f64; 2]>,
    /// The rates of the setpoints in m/s.
    pub setpoint_speed: Vec<[f64; 2]>,
}

/// `ChSuspensionTestRig` with `ChSuspensionTestRigPlatform` and
/// `ChSuspensionTestRigPushrod`: the actuators of the tested axles of a vehicle
/// whose chassis is fixed at the origin, and the input stage of each step.
///
/// With a ride height above zero the rig first moves the actuators by the offset
/// that brings the vehicle to that height, ramped over a delay of 0.5 s; the
/// platform offset brings the left post to minus the ride height, the pushrod
/// offset brings the left spindle to the tire radius minus the ride height. After
/// the delay each setpoint is the offset plus the displacement limit times the
/// driver input, and its rate is the limit times the driver rate. Without a ride
/// height the delay and the offsets are zero.
///
/// Two more differences from the C++ code, both kept by [Self::compiled_quirks]:
/// * `UpdateActuators` documents that a positive input moves the post or spindle
///   up, but the motor (`ChLinkMotorLinearPosition`, post or spindle first, chassis
///   second) moves its body by minus the setpoint along +Z, so the compiled HMMWV
///   platform rig settles at a ride height of 0.4918 m for 0.5 m.
///   [Self::actuator_motion] gives the motion of a setpoint.
/// * `ChSuspensionTestRigPushrod::CalcDisplacementOffset` returns the tire radius
///   less the ride height, which is the spindle height of that ride height, not the
///   displacement from the design spindle height.
///
/// A step reads the driver inputs before it synchronizes the driver, so pass the
/// inputs of the driver before its synchronization at the step time.
///
/// Chrono documents that the delay phase updates the spindle reference heights of
/// `GetWheelTravel`, so that the travel is measured from the ride height. Its
/// `Advance` appends the heights behind those of the design configuration instead,
/// and `GetWheelTravel` keeps reading the design heights; the list also grows by
/// one entry per axle and step. The rig here replaces the references during the
/// delay; [Self::compiled_quirks] keeps the design heights.
#[derive(Clone, Debug, PartialEq)]
pub struct SuspensionTestRig {
    /// Measure the wheel travel from the design spindle heights, move the bodies
    /// by minus the setpoints and take the pushrod offset of the C++ code. False by
    /// default.
    pub compiled_quirks: bool,
    kind: SuspensionRigKind,
    axles: Vec<SuspensionRigAxle>,
    limit: f64,
    ride_height: f64,
    delay: f64,
    offsets: Vec<f64>,
    compiled_offsets: Vec<f64>,
    reference: Vec<[f64; 2]>,
    steering: f64,
    inputs: Vec<[f64; 2]>,
}

impl SuspensionTestRig {
    /// Post height of the platform rig in m.
    pub const POST_HEIGHT: f64 = 0.1;
    /// Post radius of the platform rig in m.
    pub const POST_RADIUS: f64 = 0.4;
    /// Post mass of the platform rig in kg.
    pub const POST_MASS: f64 = 100.;
    /// Rod length of the pushrod rig in m (visualization).
    pub const ROD_LENGTH: f64 = 3.;
    /// Rod radius of the pushrod rig in m (visualization).
    pub const ROD_RADIUS: f64 = 0.02;
    /// Delay in s of the ride height phase.
    pub const RIDE_HEIGHT_DELAY: f64 = 0.5;

    /// The constructor and `Initialize` of a rig on `axles`, with the displacement
    /// limit in m and the ride height in m (-1, or any value not above zero, for
    /// none). `None` without axles, with a non-finite number or a tire radius that
    /// is not positive.
    pub fn new(
        kind: SuspensionRigKind,
        axles: &[SuspensionRigAxle],
        limit: f64,
        ride_height: f64,
    ) -> Option<Self> {
        let valid = |a: &SuspensionRigAxle| {
            a.spindle.iter().all(|p| p.is_finite())
                && a.tire_radius.is_finite()
                && a.tire_radius > 0.
        };
        if axles.is_empty()
            || axles.len() > SuspensionRigDataDriver::MAX_AXLES
            || !axles.iter().all(valid)
            || !limit.is_finite()
            || !ride_height.is_finite()
        {
            return None;
        }
        let mut rig = Self {
            compiled_quirks: false,
            kind,
            axles: axles.to_vec(),
            limit,
            ride_height,
            delay: 0.,
            offsets: vec![0.; axles.len()],
            compiled_offsets: vec![0.; axles.len()],
            reference: axles.iter().map(|a| a.spindle.map(|p| p.z)).collect(),
            steering: 0.,
            inputs: vec![[0.; 2]; axles.len()],
        };
        if ride_height > 0. {
            rig.delay = Self::RIDE_HEIGHT_DELAY;
            for (i, a) in axles.iter().enumerate() {
                let (offset, compiled) = match kind {
                    SuspensionRigKind::Platform => {
                        let offset = -ride_height - rig.posts(i)?[0].z;
                        (offset, offset)
                    }
                    SuspensionRigKind::Pushrod => {
                        let height = a.tire_radius - ride_height;
                        (height - a.spindle[0].z, height)
                    }
                };
                rig.offsets[i] = offset;
                rig.compiled_offsets[i] = compiled;
            }
        }
        Some(rig)
    }

    pub fn kind(&self) -> SuspensionRigKind {
        self.kind
    }

    /// The number of tested axles.
    pub fn axle_count(&self) -> usize {
        self.axles.len()
    }

    /// The delay in s that `Initialize` gives the driver.
    pub fn delay(&self) -> f64 {
        self.delay
    }

    /// The displacement limit in m.
    pub fn displacement_limit(&self) -> f64 {
        self.limit
    }

    /// The actuator offset of each axle in m (`m_displ_offset` with
    /// [Self::compiled_quirks]).
    pub fn offsets(&self) -> &[f64] {
        if self.compiled_quirks {
            &self.compiled_offsets
        } else {
            &self.offsets
        }
    }

    /// The displacement in m along +Z of the post (platform) or spindle (pushrod)
    /// that the actuator gives for `setpoint`, or the rate for a setpoint rate: the
    /// setpoint itself, or minus it with [Self::compiled_quirks].
    pub fn actuator_motion(&self, setpoint: f64) -> f64 {
        if self.compiled_quirks {
            -setpoint
        } else {
            setpoint
        }
    }

    /// The left and right post positions of the platform rig at the start: the
    /// spindles less the tire radius in Z. For the pushrod rig, the spindles (the
    /// rod bodies). `None` for an axle past the last.
    pub fn posts(&self, axle: usize) -> Option<[Vec3; 2]> {
        let a = self.axles.get(axle)?;
        Some(match self.kind {
            SuspensionRigKind::Platform => a.spindle.map(|p| p - Vec3::new(0., 0., a.tire_radius)),
            SuspensionRigKind::Pushrod => a.spindle,
        })
    }

    /// `GetRideHeight` of `axle`: for the platform, minus the mean height of the
    /// left and right posts; for the pushrod, `tire_radius` less the mean height of
    /// the spindles. `heights` are the current heights in m of the posts or of the
    /// spindles; `tire_radius` is the current `GetRadius` of the tire of wheel 0 in
    /// m, which for a TMeasy tire is an effective radius that changes with the load.
    /// `None` for an axle out of range.
    pub fn ride_height(&self, axle: usize, heights: [f64; 2], tire_radius: f64) -> Option<f64> {
        self.axles.get(axle)?;
        let mean = (heights[0] + heights[1]) / 2.;
        Some(match self.kind {
            SuspensionRigKind::Platform => -mean,
            SuspensionRigKind::Pushrod => tire_radius - mean,
        })
    }

    /// The spindle reference heights of `GetWheelTravel` in m.
    pub fn spindle_reference(&self) -> &[[f64; 2]] {
        &self.reference
    }

    /// `GetWheelTravel`: zero before the delay, then the spindle height less its
    /// reference, for side 0 (left) and 1 (right). `None` for an axle or side out of
    /// range or a non-finite time.
    pub fn wheel_travel(&self, axle: usize, side: usize, time: f64, spindle_z: f64) -> Option<f64> {
        let reference = self.reference.get(axle)?.get(side)?;
        if !time.is_finite() {
            return None;
        }
        Some(if time < self.delay {
            0.
        } else {
            spindle_z - reference
        })
    }

    /// The input stage of `Advance` at `time` in s. `driver` holds the inputs of the
    /// driver before its synchronization at `time`; `spindle_z` the current left
    /// and right spindle heights of each axle in m, which the delay phase records as
    /// wheel travel references. `None`, with the state unchanged, for a non-finite
    /// time or inputs of another axle count.
    pub fn advance(
        &mut self,
        time: f64,
        driver: &SuspensionRigInputs,
        spindle_z: &[[f64; 2]],
    ) -> Option<SuspensionRigStep> {
        let n = self.axles.len();
        if !time.is_finite()
            || driver.axles() != n
            || spindle_z.len() != n
            || driver.right.len() != n
            || driver.left_speed.len() != n
            || driver.right_speed.len() != n
        {
            return None;
        }
        let mut step = SuspensionRigStep {
            steering: self.steering,
            inputs: self.inputs.clone(),
            setpoint: vec![[0.; 2]; n],
            setpoint_speed: vec![[0.; 2]; n],
        };
        let offsets = self.offsets().to_vec();
        if time < self.delay {
            for i in 0..n {
                let value = offsets[i] * time / self.delay;
                step.setpoint[i] = [value; 2];
            }
            if !self.compiled_quirks {
                self.reference = spindle_z.to_vec();
            }
        } else {
            step.steering = driver.steering;
            for i in 0..n {
                step.inputs[i] = [driver.left[i], driver.right[i]];
                step.setpoint[i] = [
                    offsets[i] + self.limit * driver.left[i],
                    offsets[i] + self.limit * driver.right[i],
                ];
                step.setpoint_speed[i] = [
                    self.limit * driver.left_speed[i],
                    self.limit * driver.right_speed[i],
                ];
            }
            self.steering = step.steering;
            self.inputs.clone_from(&step.inputs);
        }
        Some(step)
    }

    /// The terrain that the tires of the platform rig see: at `(x, y)` in m the
    /// height in m of the post of the axle nearest in X (the first one within
    /// 1000 m, else axle 0), right for `y < 0`, else left. `posts_z` are the current
    /// left and right post heights of each axle. Before the first step Chrono gives
    /// -1000 m, and the pushrod rig always does. `None` for a non-finite location or
    /// heights of another axle count.
    pub fn terrain_height(&self, x: f64, y: f64, posts_z: &[[f64; 2]]) -> Option<f64> {
        if !x.is_finite() || !y.is_finite() || posts_z.len() != self.axles.len() {
            return None;
        }
        if self.kind == SuspensionRigKind::Pushrod {
            return Some(-1000.);
        }
        let mut best = (0, 1000.);
        for (i, a) in self.axles.iter().enumerate() {
            let delta = (x - a.spindle[0].x).abs();
            if delta < best.1 {
                best = (i, delta);
            }
        }
        Some(posts_z[best.0][usize::from(y < 0.)])
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const TABLE: &str = "0 0 0 0\n1 0.5 0.2 -0.1\n2 -0.25 0.4 0.3\n";

    #[test]
    fn data_driver_phases() {
        let mut d = SuspensionRigDataDriver::from_text(TABLE, 1, 0.5).unwrap();
        d.synchronize(0.25).unwrap();
        assert_eq!(
            d.inputs().to_numbers(0.5),
            [0.25, 0., 0., 0., 0., 0., 0., 0.]
        );
        // Time 1.5 is the row at 1 s, to the rounding of the cubic.
        d.synchronize(1.5).unwrap();
        let i = d.inputs();
        for (value, row) in [(i.steering, 0.5), (i.left[0], 0.2), (i.right[0], -0.1)] {
            assert!((value - row).abs() < 1e-15, "{value} {row}");
        }
        d.synchronize(3.).unwrap();
        let i = d.inputs();
        assert!(i.ended && i.steering == -0.25 && i.left == [0.4] && i.right == [0.3]);
        assert_eq!(i.left_speed, [0.]);
        // Ended stays set when time goes back.
        d.synchronize(1.).unwrap();
        assert!(d.inputs().ended);
    }

    #[test]
    fn data_driver_bounds_the_table() {
        // At most MAX_TABLE_NUMBERS numbers: 1024 axles give rows of 2050, so 127 rows are read and 128 refused.
        let width = 2 + 2 * SuspensionRigDataDriver::MAX_AXLES;
        let row = |t: usize| format!("{t}{}\n", " 0".repeat(width - 1));
        let table = |rows: usize| (0..rows).map(row).collect::<String>();
        let most = SuspensionRigDataDriver::MAX_TABLE_NUMBERS / width;
        assert_eq!(most, 127);
        assert!(SuspensionRigDataDriver::from_text(&table(most), 1024, 0.).is_some());
        assert!(SuspensionRigDataDriver::from_text(&table(most + 1), 1024, 0.).is_none());
        // A row that ends the reading does not count.
        let stop = table(most) + "x\n" + &table(10);
        assert!(SuspensionRigDataDriver::from_text(&stop, 1024, 0.).is_some());
    }

    #[test]
    fn data_driver_rejects() {
        assert!(SuspensionRigDataDriver::from_text("", 1, 0.).is_none());
        assert!(SuspensionRigDataDriver::from_text("0 0 0\n", 1, 0.).is_none());
        assert!(SuspensionRigDataDriver::from_text("0 0 0 0\n0 0 0 0\n", 1, 0.).is_none());
        assert!(SuspensionRigDataDriver::from_text(TABLE, 0, 0.).is_none());
        assert!(SuspensionRigDataDriver::from_text(TABLE, 1, f64::NAN).is_none());
        let mut d = SuspensionRigDataDriver::from_text("5 0 0 0\n6 1 1 1\n", 1, 0.).unwrap();
        d.synchronize(5.5).unwrap();
        let before = d.inputs().clone();
        // Before the first knot (4 s) and non-finite times change nothing.
        assert!(d.synchronize(1.).is_none());
        assert!(d.synchronize(f64::INFINITY).is_none());
        assert_eq!(d.inputs(), &before);
    }

    #[test]
    fn setters_clamp_and_reject() {
        let mut i = SuspensionRigInputs::new(2);
        i.set_left(1, 2., -1., 1.).unwrap();
        i.set_right(0, -3., -0.5, 1.).unwrap();
        i.set_steering(0.25, -1., 1.).unwrap();
        assert_eq!((i.left[1], i.right[0], i.steering), (1., -0.5, 0.25));
        let before = i.clone();
        assert!(i.set_left(2, 0., -1., 1.).is_none());
        assert!(i.set_right(0, 0., 1., -1.).is_none());
        assert!(i.set_steering(0., f64::NAN, 1.).is_none());
        assert_eq!(i, before);
        assert_eq!(i.log_line(0.5), "0.5\t0.25\t0\t-0.5\t1\t0\t\n");
    }

    #[test]
    fn interactive_steps() {
        assert!(SuspensionRigInteractiveDriver::new(0, 0.).is_none());
        let mut d = SuspensionRigInteractiveDriver::new(2, 0.5).unwrap();
        d.previous_axle();
        assert_eq!(d.active_axle(), 1);
        d.increment_left();
        d.decrement_right();
        assert_eq!((d.left(), d.right()), (0.01, -0.01));
        d.next_axle();
        assert_eq!((d.active_axle(), d.left()), (0, 0.));
        for _ in 0..300 {
            d.increment_steering();
        }
        assert_eq!(d.inputs().steering, 1.);
        assert!(!d.inputs().started(d.delay()));
        assert!(d.set_steering_delta(f64::NAN).is_none());
        assert_eq!(
            d.steering_delta(),
            SuspensionRigInteractiveDriver::STEERING_DELTA
        );
    }
}
