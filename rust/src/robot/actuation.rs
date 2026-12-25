//! Phase machine that feeds data-file motor actuations to a robot, following
//! `ChRobotActuation` (`src/chrono_models/robot/ChRobotActuation.cpp`).
//!
//! A data set is a text table. Each line holds a time stamp in seconds and one
//! value per motor, usually an angle in radians. The robot goes through the
//! phases `Pose`, `Hold`, `Start`, `Cycle` and `Stop`:
//!
//! 1. `Pose` scales the first line of the first data set by a logistic
//!    function, `exp(tau) / (1 + exp(tau))` with `tau = 20 time / pose - 10`.
//! 2. `Hold` keeps the first line until the data offset `pose + hold`.
//! 3. `Start` interpolates linearly in the start table, when one exists.
//! 4. `Cycle` interpolates linearly in the cycle table. It restarts the table
//!    when the repeat flag is set.
//! 5. `Stop` keeps the last interpolation interval. The C++ class does not
//!    read the stop table.
//!
//! The C++ class reads its files through `std::ifstream`. Whether the end of
//! the stream is already known after the last line depends on a trailing
//! white space character, and the phase switches follow that flag. This
//! module reproduces the flag and records whether each table ends in white
//! space.
//!
//! The C++ class differs from its documentation in three places. All three
//! are implemented as documented:
//!
//! * The header states that the default durations are 1 s of `Pose` and 1 s of
//!   `Hold`, but the constructor starts the data offset at 0. Here the offset
//!   is `pose + hold` from the start, so `Hold` lasts 1 s by default.
//! * The logistic factor `exp(tau) / (1 + exp(tau))` is `inf / inf` once
//!   `tau` exceeds about 709. Here it saturates at 1.
//! * After a table ends, the two cached time stamps are equal. A forced
//!   `Stop` phase, or a forced `Start` phase on the ended cycle stream, then
//!   interpolates with a zero divisor and the C++ returns infinity or NaN.
//!   Here the actuation holds the last table values.
//!
//! A table that makes the C++ read stale or uninitialised values is rejected
//! when the object is built: fewer than two lines, a line with a wrong number
//! of values, a non-finite number or time stamps that do not increase.

use crate::cxx_text;
use std::fmt;

/// Actuation phase, following `ChRobotActuation::Phase`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Phase {
    /// From the design configuration to the initial pose.
    Pose,
    /// Hold the first configuration.
    Hold,
    /// From the initial pose to the operating pose.
    Start,
    /// Operation, periodic when the repeat flag is set.
    Cycle,
    /// From the operating pose to the final pose.
    Stop,
}

impl Phase {
    /// Phase name as `ChRobotActuation::GetPhaseAsString` prints it.
    pub fn name(self) -> &'static str {
        match self {
            Phase::Pose => "Pose",
            Phase::Hold => "Hold",
            Phase::Start => "Start",
            Phase::Cycle => "Cycle",
            Phase::Stop => "Stop",
        }
    }

    /// Phase number in declaration order, 0 for `Pose` to 4 for `Stop`.
    pub fn index(self) -> usize {
        self as usize
    }

    /// Phase from its declaration-order number.
    pub fn from_index(index: usize) -> Option<Phase> {
        [
            Phase::Pose,
            Phase::Hold,
            Phase::Start,
            Phase::Cycle,
            Phase::Stop,
        ]
        .get(index)
        .copied()
    }
}

/// Reason a robot actuation object is rejected.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum ActuationError {
    /// The number of motors is zero.
    Motors,
    /// A data table is malformed. The name is `start`, `cycle` or `stop`.
    Table(&'static str),
    /// A time argument is not finite, or a duration is out of range.
    Time,
    /// An external actuation vector has the wrong length or a non-finite value.
    Actuation,
}

impl fmt::Display for ActuationError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            ActuationError::Motors => f.write_str("the number of motors is zero"),
            ActuationError::Table(name) => write!(f, "the {name} table is malformed"),
            ActuationError::Time => f.write_str("a time argument is out of range"),
            ActuationError::Actuation => f.write_str("the actuation vector is invalid"),
        }
    }
}

impl std::error::Error for ActuationError {}

/// One parsed data file. Records are `(time, values)` in file order.
#[derive(Clone, Debug)]
struct Table {
    times: Vec<f64>,
    values: Vec<f64>,
    // True when the text ends in white space. Then the stream does not know
    // its end after the last number.
    trailing_space: bool,
}

impl Table {
    fn parse(text: &str, motors: usize, name: &'static str) -> Result<Table, ActuationError> {
        let bad = ActuationError::Table(name);
        let width = motors + 1;
        let mut times = Vec::new();
        let mut values = Vec::new();
        let mut count = 0usize;
        for token in text.split_ascii_whitespace() {
            let x: f64 = token.parse().map_err(|_| bad.clone())?;
            if !x.is_finite() {
                return Err(bad);
            }
            if count.is_multiple_of(width) {
                if times.last().is_some_and(|&last| x <= last) {
                    return Err(bad);
                }
                times.push(x);
            } else {
                values.push(x);
            }
            count += 1;
        }
        if !count.is_multiple_of(width) || times.len() < 2 {
            return Err(bad);
        }
        Ok(Table {
            times,
            values,
            trailing_space: text.ends_with(|c: char| c.is_ascii_whitespace()),
        })
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Source {
    Start,
    Cycle,
}

// Read position and end flag of one `std::ifstream`. The start and cycle
// streams keep their own state, as in the C++ class.
#[derive(Clone, Copy, Debug, Default)]
struct Stream {
    next: usize,
    eof: bool,
}

/// Robot actuation driver, following `ChRobotActuation`.
#[derive(Clone, Debug)]
pub struct RobotActuation {
    motors: usize,
    start: Option<Table>,
    cycle: Table,
    // The stop table is validated and kept. The C++ class does not read it.
    stop: Option<Table>,
    repeat: bool,
    driven: bool,
    verbose: bool,
    message: Option<String>,
    time_pose: f64,
    time_hold: f64,
    offset: f64,
    phase: Phase,
    // Active input stream and the state of both streams.
    source: Source,
    streams: [Stream; 2],
    time_1: f64,
    time_2: f64,
    values_1: Vec<f64>,
    values_2: Vec<f64>,
    actuation: Vec<f64>,
}

impl RobotActuation {
    /// Builds a driver from the text of the data files, as the constructor of
    /// `ChRobotActuation` reads them. The cycle table is required. The first
    /// two lines of the first table are read at once. The default phase
    /// durations are 1 s of `Pose` and 1 s of `Hold`.
    pub fn new(
        motors: usize,
        start: Option<&str>,
        cycle: &str,
        stop: Option<&str>,
        repeat: bool,
    ) -> Result<RobotActuation, ActuationError> {
        if motors == 0 {
            return Err(ActuationError::Motors);
        }
        let start = start
            .map(|text| Table::parse(text, motors, "start"))
            .transpose()?;
        let cycle = Table::parse(cycle, motors, "cycle")?;
        let stop = stop
            .map(|text| Table::parse(text, motors, "stop"))
            .transpose()?;
        let source = if start.is_some() {
            Source::Start
        } else {
            Source::Cycle
        };
        let mut driver = RobotActuation {
            motors,
            start,
            cycle,
            stop,
            repeat,
            driven: false,
            verbose: false,
            message: None,
            time_pose: 1.0,
            time_hold: 1.0,
            offset: 2.0,
            phase: Phase::Pose,
            source,
            streams: [Stream::default(); 2],
            time_1: 0.0,
            time_2: 0.0,
            values_1: vec![0.0; motors],
            values_2: vec![0.0; motors],
            actuation: vec![0.0; motors],
        };
        driver.load(false);
        driver.load(true);
        Ok(driver)
    }

    /// Number of actuated motors.
    pub fn motors(&self) -> usize {
        self.motors
    }

    /// True when the stop table was supplied. The table is not read.
    pub fn has_stop_table(&self) -> bool {
        self.stop.is_some()
    }

    /// `SetVerbose`: record a line for each phase change, off by default.
    pub fn set_verbose(&mut self, verbose: bool) {
        self.verbose = verbose;
    }

    /// The line that a verbose C++ object prints for the last `update`, or
    /// `None` when the phase did not change or the object is not verbose.
    pub fn message(&self) -> Option<&str> {
        self.message.as_deref()
    }

    /// Accepts external actuations when `driven` is true. The tables then no
    /// longer change the actuation vector.
    pub fn set_driving_mode(&mut self, driven: bool) {
        self.driven = driven;
    }

    /// True in driving mode (`SetDrivingMode(true)`).
    pub fn driving_mode(&self) -> bool {
        self.driven
    }

    /// True when the active table has ended: its stream reached the end and
    /// the last interval is empty. `Update` in `Cycle` then returns before it
    /// interpolates and keeps the actuations, on every call after the end of
    /// a cycle table that does not repeat.
    pub fn table_ended(&self) -> bool {
        self.eof() && self.time_1 == self.time_2
    }

    /// Sets the duration of the `Pose` phase and of the `Hold` phase in
    /// seconds, and moves the data offset to their sum. Returns false and
    /// changes nothing unless `pose` is positive and `hold` is not negative,
    /// both finite.
    pub fn set_time_offsets(&mut self, pose: f64, hold: f64) -> bool {
        if !(pose.is_finite() && pose > 0.0 && hold.is_finite() && hold >= 0.0) {
            return false;
        }
        self.time_pose = pose;
        self.time_hold = hold;
        self.offset = pose + hold;
        true
    }

    /// Current motor actuations.
    pub fn actuation(&self) -> &[f64] {
        &self.actuation
    }

    /// Replaces the actuations, as `SetActuation` does. Rejects a wrong
    /// length or a non-finite value and changes nothing.
    pub fn set_actuation(&mut self, values: &[f64]) -> Result<(), ActuationError> {
        if values.len() != self.motors || !values.iter().all(|v| v.is_finite()) {
            return Err(ActuationError::Actuation);
        }
        self.actuation.copy_from_slice(values);
        Ok(())
    }

    /// Current phase.
    pub fn phase(&self) -> Phase {
        self.phase
    }

    /// Forces the phase, as `SetPhase` does.
    pub fn set_phase(&mut self, phase: Phase) {
        self.phase = phase;
    }

    fn table(&self) -> &Table {
        match self.source {
            Source::Start => self
                .start
                .as_ref()
                .expect("the start source exists only with a start table"),
            Source::Cycle => &self.cycle,
        }
    }

    // `LoadDataLine`: a read past the last line fails and leaves the buffer.
    // Reading the last line sets the end flag when no white space follows.
    fn load(&mut self, second: bool) {
        let table = self.table();
        let n = table.times.len();
        let Stream { next: k, eof } = self.streams[self.source as usize];
        if eof || k >= n {
            self.streams[self.source as usize].eof = true;
            return;
        }
        let (time, row) = (
            table.times[k],
            table.values[k * self.motors..(k + 1) * self.motors].to_vec(),
        );
        let last_without_space = k + 1 == n && !table.trailing_space;
        self.streams[self.source as usize] = Stream {
            next: k + 1,
            eof: last_without_space,
        };
        if second {
            self.time_2 = time;
            self.values_2 = row;
        } else {
            self.time_1 = time;
            self.values_1 = row;
        }
    }

    fn eof(&self) -> bool {
        self.streams[self.source as usize].eof
    }

    // `clear()` and `seekg(0)` on the active stream.
    fn rewind(&mut self) {
        self.streams[self.source as usize] = Stream::default();
    }

    /// Advances the phase machine to `time` in seconds and refreshes the
    /// actuations, as `ChRobotActuation::Update` does. Returns the phase
    /// change of this call, `(old, new)`, which is `(Cycle, Cycle)` when the
    /// cycle table restarts. Rejects a time that is not finite and changes
    /// nothing.
    pub fn update(&mut self, time: f64) -> Result<Option<(Phase, Phase)>, ActuationError> {
        if !time.is_finite() {
            return Err(ActuationError::Time);
        }
        let change = self.advance(time);
        self.message = change.filter(|_| self.verbose).map(|(old, new)| {
            let time = cxx_text::stream(time);
            if old == Phase::Cycle && new == Phase::Cycle {
                format!("time = {time} | New cycle")
            } else {
                format!("time = {time} | Switch to phase: {}", new.name())
            }
        });
        Ok(change)
    }

    fn advance(&mut self, time: f64) -> Option<(Phase, Phase)> {
        match self.phase {
            Phase::Pose => {
                let tau = 20.0 * (time / self.time_pose) - 10.0;
                let e = tau.exp();
                let scale = if e.is_infinite() { 1.0 } else { e / (1.0 + e) };
                for (out, v) in self.actuation.iter_mut().zip(&self.values_1) {
                    *out = scale * v;
                }
                if time >= self.time_pose {
                    self.phase = Phase::Hold;
                    return Some((Phase::Pose, Phase::Hold));
                }
                return None;
            }
            Phase::Hold => {
                self.actuation.clone_from(&self.values_1);
                if time >= self.offset {
                    let old = self.phase;
                    self.phase = if self.start.is_some() {
                        Phase::Start
                    } else {
                        Phase::Cycle
                    };
                    return Some((old, self.phase));
                }
                return None;
            }
            _ => {}
        }
        let t = time - self.offset;
        let mut change = None;
        match self.phase {
            Phase::Start => {
                while t > self.time_2 {
                    self.time_1 = self.time_2;
                    self.values_1.clone_from(&self.values_2);
                    if !self.eof() {
                        self.load(true);
                    } else {
                        // The cycle stream is not rewound. It is new after
                        // the constructor, but a forced phase may have used it.
                        self.phase = Phase::Cycle;
                        self.source = Source::Cycle;
                        self.load(false);
                        self.load(true);
                        self.offset = time;
                        return Some((Phase::Start, Phase::Cycle));
                    }
                }
            }
            Phase::Cycle if !self.driven => {
                while t > self.time_2 {
                    self.time_1 = self.time_2;
                    self.values_1.clone_from(&self.values_2);
                    if self.eof() {
                        if self.repeat {
                            // The C++ restarts whatever stream is active.
                            self.rewind();
                            self.load(false);
                            self.load(true);
                            self.offset = time;
                            change = Some((Phase::Cycle, Phase::Cycle));
                        }
                        return change;
                    }
                    self.load(true);
                }
            }
            _ => {}
        }
        if !self.driven {
            if self.time_1 == self.time_2 {
                // The C++ divides by zero here, after the table ended.
                self.actuation.clone_from(&self.values_2);
            } else {
                let a = (t - self.time_2) / (self.time_1 - self.time_2);
                let b = (t - self.time_1) / (self.time_2 - self.time_1);
                for ((out, x), y) in self
                    .actuation
                    .iter_mut()
                    .zip(&self.values_1)
                    .zip(&self.values_2)
                {
                    *out = a * x + b * y;
                }
            }
        }
        change
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const START: &str = "0 1 2\n1 2 4\n2 3 6\n";
    const CYCLE: &str = "0 3 6\n1 4 8\n2 5 10\n";

    fn driver() -> RobotActuation {
        RobotActuation::new(2, Some(START), CYCLE, None, false).unwrap()
    }

    #[test]
    fn rejects_malformed_tables() {
        let new = |s: &str| RobotActuation::new(2, None, s, None, false).err();
        assert_eq!(new("0 1 2\n"), Some(ActuationError::Table("cycle")));
        assert_eq!(new("0 1 2\n1 2\n"), Some(ActuationError::Table("cycle")));
        assert_eq!(new("0 1 2\n0 2 3\n"), Some(ActuationError::Table("cycle")));
        assert_eq!(new("0 1 2\n1 x 3\n"), Some(ActuationError::Table("cycle")));
        assert_eq!(
            new("0 1 2\n1 inf 3\n"),
            Some(ActuationError::Table("cycle"))
        );
        assert_eq!(
            RobotActuation::new(0, None, CYCLE, None, false).err(),
            Some(ActuationError::Motors)
        );
        assert_eq!(
            RobotActuation::new(2, None, CYCLE, Some("0 1 2"), false).err(),
            Some(ActuationError::Table("stop"))
        );
    }

    #[test]
    fn default_hold_lasts_one_second() {
        // The documented default is 1 s of Pose and 1 s of Hold.
        let mut d = driver();
        assert_eq!(d.update(0.5).unwrap(), None);
        assert_eq!(d.update(1.0).unwrap(), Some((Phase::Pose, Phase::Hold)));
        assert_eq!(d.update(1.5).unwrap(), None);
        assert_eq!(d.phase(), Phase::Hold);
        assert_eq!(d.actuation(), [1.0, 2.0]);
        assert_eq!(d.update(2.0).unwrap(), Some((Phase::Hold, Phase::Start)));
    }

    #[test]
    fn logistic_pose_saturates() {
        let mut d = driver();
        assert!(d.set_time_offsets(1e-3, 1.0));
        assert_eq!(d.update(1.0).unwrap(), Some((Phase::Pose, Phase::Hold)));
        assert_eq!(d.actuation(), [1.0, 2.0]);
        let mut d = driver();
        d.update(0.5).unwrap();
        assert_eq!(d.actuation(), [0.5, 1.0]);
    }

    #[test]
    fn start_interpolates_then_cycles() {
        let mut d = driver();
        assert!(d.set_time_offsets(1.0, 1.0));
        d.update(1.0).unwrap();
        d.update(2.0).unwrap();
        assert_eq!(d.phase(), Phase::Start);
        assert_eq!(d.update(2.5).unwrap(), None);
        assert_eq!(d.actuation(), [1.5, 3.0]);
        assert_eq!(d.update(3.25).unwrap(), None);
        assert_eq!(d.actuation(), [2.25, 4.5]);
        // The start table ends at t = 2, that is time 4. The change reads the
        // cycle table and offsets it by the time of the change.
        assert_eq!(d.update(4.5).unwrap(), Some((Phase::Start, Phase::Cycle)));
        assert_eq!(d.update(5.5).unwrap(), None);
        assert_eq!(d.actuation(), [4.0, 8.0]);
    }

    #[test]
    fn cycle_repeats_or_holds() {
        for repeat in [false, true] {
            let mut d = RobotActuation::new(2, None, CYCLE, None, repeat).unwrap();
            d.set_time_offsets(1.0, 1.0);
            d.update(1.0).unwrap();
            d.update(2.0).unwrap();
            assert_eq!(d.phase(), Phase::Cycle);
            d.update(3.0).unwrap();
            assert_eq!(d.actuation(), [4.0, 8.0]);
            let change = d.update(5.0).unwrap();
            assert_eq!(change.is_some(), repeat);
            // The call that finds the table end keeps the last actuation.
            assert_eq!(d.actuation(), [4.0, 8.0]);
            if repeat {
                assert_eq!(d.update(5.5).unwrap(), None);
                assert_eq!(d.actuation(), [3.5, 7.0]);
            }
        }
    }

    #[test]
    fn forced_phases_on_an_ended_table_hold_the_last_values() {
        // The C++ divides by zero in both cases, with time_1 == time_2.
        let mut d = RobotActuation::new(2, None, CYCLE, None, false).unwrap();
        d.set_time_offsets(1.0, 1.0);
        for t in [1.0, 2.0, 3.0, 5.0] {
            d.update(t).unwrap();
        }
        assert_eq!(d.actuation(), [4.0, 8.0]);
        d.set_phase(Phase::Stop);
        d.update(6.0).unwrap();
        assert_eq!(d.actuation(), [5.0, 10.0]);
        d.set_phase(Phase::Start);
        assert_eq!(d.update(7.0).unwrap(), Some((Phase::Start, Phase::Cycle)));
        // The cycle stream is not rewound, so the table stays ended.
        assert_eq!(d.update(7.5).unwrap(), None);
        assert_eq!(d.actuation(), [5.0, 10.0]);
    }

    #[test]
    fn driven_mode_keeps_external_values() {
        let mut d = RobotActuation::new(2, None, CYCLE, None, true).unwrap();
        d.set_driving_mode(true);
        d.set_time_offsets(1.0, 1.0);
        d.update(1.0).unwrap();
        d.update(2.0).unwrap();
        assert_eq!(d.set_actuation(&[1.0]), Err(ActuationError::Actuation));
        assert_eq!(
            d.set_actuation(&[f64::NAN, 1.0]),
            Err(ActuationError::Actuation)
        );
        d.set_actuation(&[7.0, 8.0]).unwrap();
        d.update(9.0).unwrap();
        assert_eq!(d.actuation(), [7.0, 8.0]);
    }

    #[test]
    fn rejects_bad_times_without_a_state_change() {
        let mut d = driver();
        assert_eq!(d.update(f64::NAN), Err(ActuationError::Time));
        assert!(!d.set_time_offsets(0.0, 1.0));
        assert!(!d.set_time_offsets(1.0, -1.0));
        assert!(!d.set_time_offsets(f64::INFINITY, 1.0));
        assert_eq!(d.phase(), Phase::Pose);
        assert_eq!(Phase::from_index(3), Some(Phase::Cycle));
        assert_eq!(Phase::from_index(5), None);
        assert_eq!(Phase::Stop.name(), "Stop");
    }
}
