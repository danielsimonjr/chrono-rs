// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! ChCheckpoint and ChCheckpointASCII: the text file of the states of a whole system or of lists of components. The
//! caller gives and receives values, in the order of the C++ component lists: [SystemState] for a SYSTEM file and
//! [Components] for a COMPONENT file. A file holds states only: the caller builds the same model before it loads one.
//!
//! Positions are in m and rad, velocities in m/s and rad/s, multipliers in N and N m, as the C++ items store them.
use super::checkpoint_block::{
    CheckpointEntry, CheckpointError, CheckpointReader, CheckpointWriter,
};
use crate::{
    chrono_checkpoint::BodyState,
    cxx_text::general,
    math::{Quat, Vec3},
};

/// Most bytes of a file.
pub const MAX_BYTES: usize = 64 << 20;

/// ChCheckpoint::Format.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Format {
    #[default]
    Ascii,
}

impl Format {
    /// `GetFormatAsString`.
    pub fn name(self) -> &'static str {
        "ASCII"
    }
}

/// ChCheckpoint::Type.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Type {
    /// The state vectors of a system.
    System,
    /// The states of lists of components.
    Component,
}

impl Type {
    /// `GetTypeAsString`, the first line of a file.
    pub fn name(self) -> &'static str {
        match self {
            Self::System => "SYSTEM",
            Self::Component => "COMPONENT",
        }
    }
}

/// The failures of ChCheckpointASCII. [std::fmt::Display] gives the text of the C++ exception where C++ throws.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Error {
    /// The first line names another type.
    FileType,
    /// A load before a file was read.
    NotOpen,
    /// A call for a checkpoint of the other type; the type that the call needs.
    Kind(Type),
    /// The file and the target have another number of coordinates.
    States,
    Accelerations,
    Constraints,
    /// The end of the file where the named data must follow.
    Missing(&'static str),
    /// An item with another number of coordinates or constraints.
    ItemSize,
    /// The named content of a system or component cannot be saved.
    Unsupported(String),
    /// A line that is not what the writer writes: C++ leaves the values that it cannot read unset.
    Line,
    /// A value that is not finite or not a state, or a text above [MAX_BYTES].
    Value,
    Block(CheckpointError),
}

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::FileType => f.write_str("Incorrect checkpoint file type"),
            Self::NotOpen => f.write_str("Input checkpoint file not open"),
            Self::Kind(kind) => {
                write!(f, "Invalid function call; not a {} checkpoint", kind.name())
            }
            Self::States => f.write_str("Inconsistent number of states"),
            Self::Accelerations => f.write_str("Inconsistent number of accelerations"),
            Self::Constraints => f.write_str("Inconsistent number of constraints"),
            Self::Missing(what) => write!(f, "Missing checkpoint data for {what}"),
            Self::ItemSize => f.write_str("Inconsistent number of states or constraints"),
            Self::Unsupported(what) => write!(f, "{what} internal state cannot be checkpointed"),
            Self::Line => f.write_str("Malformed checkpoint line"),
            Self::Value => f.write_str("Invalid checkpoint value"),
            Self::Block(e) => e.fmt(f),
        }
    }
}

impl From<CheckpointError> for Error {
    fn from(e: CheckpointError) -> Self {
        Self::Block(e)
    }
}

type Done<T = ()> = Result<T, Error>;

/// The internal state of the items and what follows it in a SYSTEM file.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct InternalState {
    /// `StateGatherAcceleration`, as long as the velocities.
    pub acceleration: Vec<f64>,
    /// `ChSystem::SaveInternalState`: the indexed blocks of the items.
    pub items: CheckpointWriter,
    /// None in a file of an older version.
    pub history: Option<History>,
}

/// The multipliers and the timestepper of a SYSTEM file.
#[derive(Clone, Debug, PartialEq)]
pub struct History {
    /// The multipliers of the constraints, without those of the contacts.
    pub multipliers: Vec<f64>,
    /// The value of ChTimestepper::Type, or -1 without a timestepper.
    pub timestepper: i64,
    /// `ChTimestepper::SaveInternalState`.
    pub stepper: CheckpointWriter,
}

/// What a SYSTEM file holds besides the time.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SystemState {
    pub x: Vec<f64>,
    pub v: Vec<f64>,
    /// None in a file of an older version.
    pub internal: Option<InternalState>,
}

/// The internal state of ChLinkRSDA.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct RotSpring {
    /// Full turns, a whole number.
    pub turns: i64,
    /// The angle without the turns, in rad.
    pub last_angle: f64,
}

/// The state of a motor with `N` inner shafts.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub enum Motor<const N: usize> {
    /// A motor without a state, such as a position or force motor.
    #[default]
    Other,
    /// A speed motor: the integral of the speed function.
    Speed(f64),
    /// A driveline motor: the positions and speeds of its inner shafts.
    Driveline { pos: [f64; N], speed: [f64; N] },
}

/// The state of a ChLinkMotorRotation.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct RotMotor {
    pub state: Motor<2>,
    /// `GetMotorAngle` with its turns, in rad.
    pub angle: f64,
}

/// A physics item that is saved with its coordinates (`SaveItems`).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Item {
    pub x: Vec<f64>,
    pub v: Vec<f64>,
    pub acceleration: Vec<f64>,
    pub multipliers: Vec<f64>,
    pub internal: CheckpointWriter,
}

/// The states of ChAssembly::Components.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Components {
    pub bodies: Vec<BodyState>,
    /// Position and speed.
    pub shafts: Vec<[f64; 2]>,
    /// `SaveInternalState` of each joint, empty for most.
    pub joints: Vec<CheckpointWriter>,
    /// The integral of the speed function of a ChShaftsMotorSpeed, None for another couple.
    pub couples: Vec<Option<f64>>,
    /// The ODE states of each ChLinkTSDA, empty for most.
    pub lin_springs: Vec<Vec<f64>>,
    pub rot_springs: Vec<RotSpring>,
    /// The number of ChLoadBodyBody loads. They have no states.
    pub body_body_loads: usize,
    /// ChLinkMotorLinear: the shafts of a driveline motor are 1Lin, 2Lin and 2Rot.
    pub lin_motors: Vec<Motor<3>>,
    pub rot_motors: Vec<RotMotor>,
    /// The meshes, then the other physics items.
    pub items: Vec<Item>,
}

/// ChCheckpointASCII. The saves append to the output, and the loads take the lines of the file that [Self::read_file] gave,
/// in the same order. A refused call changes neither the checkpoint nor its targets. With `compiled_quirks`
/// two or more states of a linear spring are written in a column, which [Self::load_lin_springs] of C++ cannot read
/// (ChCheckpointASCII.cpp:438 and :653), and numbers follow the quirk of [CheckpointReader::parse].
#[derive(Clone, Debug)]
pub struct Checkpoint {
    kind: Type,
    time: f64,
    np: usize,
    nv: usize,
    out: String,
    input: Option<(String, usize)>,
    compiled_quirks: bool,
}

fn finite(values: &[f64]) -> Done {
    if values.iter().all(|v| v.is_finite()) {
        Ok(())
    } else {
        Err(Error::Value)
    }
}

/// The numbers of one line of ChWriterCSV with the delimiter " ".
fn row(values: &[f64]) -> String {
    let mut text: String = values.iter().map(|&v| general(v, 17) + " ").collect();
    text.push('\n');
    text
}

/// A column vector as Eigen prints it in ChWriterCSV: aligned to the right, with the delimiter behind the last number.
fn column(values: &[f64]) -> String {
    let texts: Vec<String> = values.iter().map(|&v| general(v, 17)).collect();
    let width = texts.iter().map(String::len).max().unwrap_or(0);
    let lines: Vec<String> = texts.iter().map(|t| format!("{t:>width$}")).collect();
    lines.join("\n") + " \n"
}

fn number(token: &str) -> Done<f64> {
    // Rust accepts words such as "inf" and "nan", which are refused as values.
    let value: f64 = token.parse().map_err(|_| Error::Line)?;
    // Digits that a double loses: 1e-400 is not 0.
    let mantissa = token.split(['e', 'E']).next().unwrap_or(token);
    let lost = value == 0. && mantissa.bytes().any(|c| matches!(c, b'1'..=b'9'));
    (value.is_finite() && !lost)
        .then_some(value)
        .ok_or(Error::Value)
}

/// The numbers of a line, `n` of them.
fn numbers(line: &str, n: usize) -> Done<Vec<f64>> {
    let values = line
        .split_ascii_whitespace()
        .take(n + 1)
        .map(number)
        .collect::<Done<Vec<f64>>>()?;
    (values.len() == n).then_some(values).ok_or(Error::Line)
}

fn vector(reader: &mut CheckpointReader) -> Done<Vec<f64>> {
    Ok(reader.read_matrix(None, Some(1))?.2)
}

fn writer(reader: &CheckpointReader) -> Done<CheckpointWriter> {
    CheckpointWriter::from_entries(reader.entries().to_vec()).ok_or(Error::Value)
}

fn finite_entries(entries: &[CheckpointEntry]) -> Done {
    let ok = |e: &CheckpointEntry| !matches!(e, CheckpointEntry::Number(v) if !v.is_finite());
    if entries.iter().all(ok) {
        Ok(())
    } else {
        Err(Error::Value)
    }
}

/// [CheckpointReader::parse] of a line of a file. C++ takes the words "nan" and "inf", which no save writes and no state holds.
pub(crate) fn parse_block(line: &str, compiled_quirks: bool) -> Done<CheckpointReader> {
    let block = CheckpointReader::parse(line, compiled_quirks)?;
    finite_entries(block.entries())?;
    Ok(block)
}

/// An integer of a block line, within the range of the C++ `int`. C++ cuts the fraction of another number off, as
/// `compiled_quirks` does.
pub(crate) fn read_whole(
    block: &mut CheckpointReader,
    compiled_quirks: bool,
) -> Result<i64, CheckpointError> {
    let value = block.read()?;
    let ok = compiled_quirks || value.fract() == 0.;
    let value = value.trunc();
    if ok && (f64::from(i32::MIN)..=f64::from(i32::MAX)).contains(&value) {
        Ok(value as i64)
    } else {
        Err(CheckpointError::Malformed)
    }
}

/// `LoadInternalState` of an item into the block that it saves now: the layout must be the same.
fn load_block(
    target: &CheckpointWriter,
    block: &mut CheckpointReader,
) -> Result<CheckpointWriter, CheckpointError> {
    let entries = target
        .entries()
        .iter()
        .map(|e| block.next_entry(matches!(e, CheckpointEntry::Bytes(_))))
        .collect::<Result<_, _>>()?;
    CheckpointWriter::from_entries(entries).ok_or(CheckpointError::Malformed)
}

impl Checkpoint {
    /// `ChCheckpointASCII(type)`, at time 0.
    pub fn new(kind: Type, compiled_quirks: bool) -> Self {
        Self {
            kind,
            time: 0.,
            np: 0,
            nv: 0,
            out: String::new(),
            input: None,
            compiled_quirks,
        }
    }

    pub fn kind(&self) -> Type {
        self.kind
    }

    /// `Initialize`: an ASCII checkpoint has nothing to prepare, so that the call changes nothing, as in C++.
    pub fn initialize(&mut self) {}

    /// `SetTime`, in s.
    pub fn set_time(&mut self, time: f64) -> Done {
        finite(&[time])?;
        self.time = time;
        Ok(())
    }

    /// `GetTime`.
    pub fn time(&self) -> f64 {
        self.time
    }

    /// The numbers of position and velocity coordinates on the third line.
    pub fn counts(&self) -> [usize; 2] {
        [self.np, self.nv]
    }

    /// `WriteFile`, as text.
    pub fn write_file(&self) -> String {
        format!(
            "{}\n{}\n{} {}\n{}",
            self.kind.name(),
            general(self.time, 17),
            self.np,
            self.nv,
            self.out
        )
    }

    /// `ReadFile` replaces the input after reading the type, time and counts successfully.
    ///
    /// Require a final newline so a cut number is not accepted. The original reader allowed
    /// an unterminated last line, as does `compiled_quirks`.
    pub fn read_file(&mut self, text: &str) -> Done {
        if !(self.compiled_quirks || text.len() > MAX_BYTES || text.ends_with('\n')) {
            return Err(Error::Line);
        }
        self.read_header(text, true)
    }

    /// [Self::read_file] of a text whose last line the caller knows, so that it may lack its end.
    pub(crate) fn read_lines(&mut self, text: &str) -> Done {
        self.read_header(text, false)
    }

    fn read_header(&mut self, text: &str, complete_file: bool) -> Done {
        if text.len() > MAX_BYTES || !text.is_ascii() {
            return Err(Error::Value);
        }
        let mut at = 0;
        let mut line = || -> Done<&str> {
            let rest = text
                .get(at..)
                .filter(|r| !r.is_empty())
                .ok_or(Error::Line)?;
            let end = rest.find('\n').unwrap_or(rest.len());
            at = (at + end + 1).min(text.len());
            Ok(&rest[..end])
        };
        if line()?.trim_ascii() != self.kind.name() {
            return Err(Error::FileType);
        }
        let time = numbers(line()?, 1)?[0];
        let mut counts = line()?.split_ascii_whitespace().map(str::parse::<usize>);
        let (Some(Ok(np)), Some(Ok(nv)), None) = (counts.next(), counts.next(), counts.next())
        else {
            return Err(Error::Line);
        };
        // A public per-list save can write zero records. Only load_components
        // requires the indexed joint block when both coordinate counts are zero.
        if complete_file
            && !self.compiled_quirks
            && self.kind == Type::Component
            && (np != 0 || nv != 0)
            && at == text.len()
        {
            return Err(Error::Line);
        }
        (self.time, self.np, self.nv) = (time, np, nv);
        self.input = Some((text[at..].to_owned(), 0));
        Ok(())
    }

    fn need(&self, kind: Type) -> Done {
        if self.kind == kind {
            Ok(())
        } else {
            Err(Error::Kind(kind))
        }
    }

    fn push(&mut self, text: &str) -> Done {
        if self.out.len() + text.len() > MAX_BYTES - 128 {
            return Err(Error::Value);
        }
        self.out.push_str(text);
        Ok(())
    }

    /// Append to the output of a COMPONENT checkpoint and count the coordinates.
    fn save(&mut self, text: &str, np: usize, nv: usize) -> Done {
        self.need(Type::Component)?;
        self.push(text)?;
        self.np += np;
        self.nv += nv;
        Ok(())
    }

    /// Run a load that takes lines, and return to the first of them when it fails.
    fn load<T>(&mut self, kind: Type, load: impl FnOnce(&mut Self) -> Done<T>) -> Done<T> {
        let start = self.input.as_ref().ok_or(Error::NotOpen)?.1;
        self.need(kind)?;
        let result = load(self);
        if result.is_err() {
            if let Some(input) = &mut self.input {
                input.1 = start;
            }
        }
        result
    }

    /// The next line without its end, or None at the end of the file.
    fn next_line(&mut self) -> Option<&str> {
        let (text, at) = self.input.as_mut()?;
        let rest = text.get(*at..).filter(|r| !r.is_empty())?;
        let end = rest.find('\n').unwrap_or(rest.len());
        *at = (*at + end + 1).min(text.len());
        Some(&rest[..end])
    }

    /// The part of the file that the loads have not taken. None before a file was read.
    pub fn rest(&self) -> Option<&str> {
        let (text, at) = self.input.as_ref()?;
        text.get(*at..)
    }

    /// What the saves wrote: the text of [Self::write_file] behind its first three lines.
    pub fn saved(&self) -> &str {
        &self.out
    }

    fn next_numbers(&mut self, n: usize) -> Done<Vec<f64>> {
        numbers(self.next_line().ok_or(Error::Line)?, n)
    }

    fn next_block(&mut self, what: &'static str) -> Done<CheckpointReader> {
        let quirks = self.compiled_quirks;
        let line = self.next_line().ok_or(Error::Missing(what))?;
        parse_block(line, quirks)
    }

    /// `SaveState`: the coordinates and, in one line, what they do not hold.
    pub fn save_state(&mut self, state: &SystemState) -> Done {
        self.need(Type::System)?;
        finite(&state.x)?;
        finite(&state.v)?;
        let mut text = column(&state.x) + &column(&state.v);
        if let Some(internal) = &state.internal {
            if internal.acceleration.len() != state.v.len() {
                return Err(Error::Accelerations);
            }
            let mut block = CheckpointWriter::default();
            let write = |block: &mut CheckpointWriter| {
                let a = &internal.acceleration;
                block.write_matrix(a.len(), 1, a)?;
                block.write_block(&internal.items)?;
                if let Some(h) = &internal.history {
                    block.write_matrix(h.multipliers.len(), 1, &h.multipliers)?;
                    block.write_int(h.timestepper)?;
                    block.write_block(&h.stepper)?;
                }
                Some(())
            };
            write(&mut block).ok_or(Error::Value)?;
            finite_entries(block.entries())?;
            text += &block.to_text();
            text.push('\n');
        }
        self.push(&text)?;
        (self.np, self.nv) = (state.x.len(), state.v.len());
        Ok(())
    }

    /// `LoadState`: the coordinates and, in a file that has them, the accelerations, the internal state, the multipliers
    /// and the state of the timestepper. `np` and `nv` are the numbers of coordinates of the system.
    pub fn load_state(&mut self, np: usize, nv: usize) -> Done<SystemState> {
        self.load(Type::System, |s| {
            if [np, nv] != s.counts() {
                return Err(Error::States);
            }
            // An empty vector is an empty line.
            let mut values = |n: usize| {
                if n == 0 {
                    s.next_numbers(0)
                } else {
                    (0..n).map(|_| Ok(s.next_numbers(1)?[0])).collect()
                }
            };
            let (x, v) = (values(np)?, values(nv)?);
            let quirks = s.compiled_quirks;
            let line = s.next_line().filter(|l| !l.trim_ascii().is_empty());
            let internal = match line {
                None => None,
                Some(line) => {
                    let mut block = parse_block(line, quirks)?;
                    let acceleration = vector(&mut block)?;
                    let items = writer(&block.read_block()?)?;
                    if acceleration.len() != nv {
                        return Err(Error::Accelerations);
                    }
                    let history = if block.is_at_end() {
                        None
                    } else {
                        let history = History {
                            multipliers: vector(&mut block)?,
                            timestepper: read_whole(&mut block, quirks)?,
                            stepper: writer(&block.read_block()?)?,
                        };
                        block.check_at_end()?;
                        Some(history)
                    };
                    Some(InternalState {
                        acceleration,
                        items,
                        history,
                    })
                }
            };
            Ok(SystemState { x, v, internal })
        })
    }

    /// `Save(components)`: every list in the order of the file.
    pub fn save_components(&mut self, c: &Components) -> Done {
        let mut next = Self::new(self.kind, self.compiled_quirks);
        next.save_bodies(&c.bodies)?;
        next.save_shafts(&c.shafts)?;
        next.save_joints(&c.joints)?;
        next.save_couples(&c.couples)?;
        next.save_lin_springs(&c.lin_springs)?;
        next.save_rot_springs(&c.rot_springs)?;
        next.save_body_body_loads(c.body_body_loads)?;
        next.save_lin_motors(&c.lin_motors)?;
        next.save_rot_motors(&c.rot_motors)?;
        next.save_items(&c.items)?;
        self.save(&next.out, next.np, next.nv)
    }

    /// `Load(components)`. The components give the kinds and sizes, and receive the states of the file.
    pub fn load_components(&mut self, components: &mut Components) -> Done {
        let mut c = components.clone();
        self.load(Type::Component, |s| {
            s.load_bodies(&mut c.bodies)?;
            s.load_shafts(&mut c.shafts)?;
            s.load_joints(&mut c.joints)?;
            s.load_couples(&mut c.couples)?;
            s.load_lin_springs(&mut c.lin_springs)?;
            s.load_rot_springs(&mut c.rot_springs)?;
            s.load_body_body_loads(c.body_body_loads)?;
            s.load_lin_motors(&mut c.lin_motors)?;
            s.load_rot_motors(&mut c.rot_motors)?;
            s.load_items(&mut c.items)
        })?;
        *components = c;
        Ok(())
    }

    /// `SaveBodies`: position, orientation, velocity and quaternion derivative on a line.
    pub fn save_bodies(&mut self, bodies: &[BodyState]) -> Done {
        let mut text = String::new();
        for body in bodies {
            finite(&body.fields())?;
            text += &row(&body.fields());
        }
        self.save(&text, 7 * bodies.len(), 6 * bodies.len())
    }

    /// `LoadBodies`. A line that is not the state of a body is refused: the quaternion must have unit length and its
    /// derivative must be normal to it, both within 1e-12.
    pub fn load_bodies(&mut self, bodies: &mut [BodyState]) -> Done {
        let loaded = self.load(Type::Component, |s| {
            bodies
                .iter()
                .map(|_| BodyState::from_fields(&s.next_numbers(14)?).ok_or(Error::Value))
                .collect::<Done<Vec<_>>>()
        })?;
        bodies.copy_from_slice(&loaded);
        Ok(())
    }

    /// `SaveShafts`: position and speed on a line.
    pub fn save_shafts(&mut self, shafts: &[[f64; 2]]) -> Done {
        finite(shafts.as_flattened())?;
        let text: String = shafts.iter().map(|s| row(s)).collect();
        self.save(&text, shafts.len(), shafts.len())
    }

    /// `LoadShafts`.
    pub fn load_shafts(&mut self, shafts: &mut [[f64; 2]]) -> Done {
        let n = shafts.len();
        let loaded = self.load(Type::Component, |s| {
            (0..n).map(|_| s.next_numbers(2)).collect::<Done<Vec<_>>>()
        })?;
        for (shaft, values) in shafts.iter_mut().zip(loaded) {
            shaft.copy_from_slice(&values);
        }
        Ok(())
    }

    fn save_block(&mut self, block: &CheckpointWriter) -> Done {
        finite_entries(block.entries())?;
        self.save(&(block.to_text() + "\n"), 0, 0)
    }

    /// `SaveJoints`: the internal states that are not empty, in one line.
    pub fn save_joints(&mut self, joints: &[CheckpointWriter]) -> Done {
        let mut block = CheckpointWriter::default();
        block
            .write_indexed_blocks(joints.len(), |i, b| {
                b.clone_from(&joints[i]);
                Some(())
            })
            .ok_or(Error::Value)?;
        self.save_block(&block)
    }

    /// `LoadJoints`. Each block must have the layout of the block of its joint; a joint without a block in the file keeps
    /// its state.
    pub fn load_joints(&mut self, joints: &mut [CheckpointWriter]) -> Done {
        let mut loaded = Vec::new();
        self.load(Type::Component, |s| {
            let mut line = s.next_block("joints")?;
            line.read_indexed_blocks(joints.len(), |i, block| {
                loaded.push((i, load_block(&joints[i], block)?));
                Ok(())
            })?;
            Ok(line.check_at_end()?)
        })?;
        for (i, block) in loaded {
            joints[i] = block;
        }
        Ok(())
    }

    /// `SaveCouples`: the state of each speed motor on a line.
    pub fn save_couples(&mut self, couples: &[Option<f64>]) -> Done {
        let states: Vec<f64> = couples.iter().flatten().copied().collect();
        finite(&states)?;
        let text: String = states.iter().map(|&s| row(&[s])).collect();
        self.save(&text, states.len(), 0)
    }

    /// `LoadCouples`.
    pub fn load_couples(&mut self, couples: &mut [Option<f64>]) -> Done {
        let mut next = couples.to_vec();
        self.load(Type::Component, |s| {
            for state in next.iter_mut().flatten() {
                *state = s.next_numbers(1)?[0];
            }
            Ok(())
        })?;
        couples.copy_from_slice(&next);
        Ok(())
    }

    /// `SaveLinSprings`: the ODE states of each spring that has some, on one line.
    pub fn save_lin_springs(&mut self, springs: &[Vec<f64>]) -> Done {
        let mut text = String::new();
        for states in springs.iter().filter(|s| !s.is_empty()) {
            finite(states)?;
            text += &if self.compiled_quirks {
                column(states)
            } else {
                row(states)
            };
        }
        self.save(&text, springs.iter().map(Vec::len).sum(), 0)
    }

    /// `LoadLinSprings`. States that C++ wrote in a column are read too, unless `compiled_quirks` is set.
    pub fn load_lin_springs(&mut self, springs: &mut [Vec<f64>]) -> Done {
        let mut next = springs.to_vec();
        self.load(Type::Component, |s| {
            let quirks = s.compiled_quirks;
            for states in next.iter_mut().filter(|s| !s.is_empty()) {
                let n = states.len();
                states.clear();
                while states.len() < n {
                    let line = s.next_line().ok_or(Error::Line)?;
                    let count = line.split_ascii_whitespace().count();
                    if count != n && (count != 1 || quirks) {
                        return Err(Error::Line);
                    }
                    let line = numbers(line, count)?;
                    states.extend(line);
                }
                if states.len() != n {
                    return Err(Error::Line);
                }
            }
            Ok(())
        })?;
        springs.clone_from_slice(&next);
        Ok(())
    }

    /// `SaveRotSprings`: the turns and the angle of each spring as a block.
    pub fn save_rot_springs(&mut self, springs: &[RotSpring]) -> Done {
        let mut text = String::new();
        for s in springs {
            finite(&[s.last_angle])?;
            let mut block = CheckpointWriter::default();
            block.write_int(s.turns).ok_or(Error::Value)?;
            block.write(s.last_angle).ok_or(Error::Value)?;
            text += &(block.to_text() + "\n");
        }
        self.save(&text, 0, 0)
    }

    /// `LoadRotSprings`.
    pub fn load_rot_springs(&mut self, springs: &mut [RotSpring]) -> Done {
        let n = springs.len();
        let loaded = self.load(Type::Component, |s| {
            (0..n)
                .map(|_| {
                    let mut block = s.next_block("RSDA")?;
                    let spring = RotSpring {
                        turns: read_whole(&mut block, s.compiled_quirks)?,
                        last_angle: block.read()?,
                    };
                    block.check_at_end()?;
                    Ok(spring)
                })
                .collect::<Done<Vec<_>>>()
        })?;
        springs.copy_from_slice(&loaded);
        Ok(())
    }

    /// `SaveBodyBodyLoads`: such loads have no states, so that nothing is written.
    pub fn save_body_body_loads(&mut self, _count: usize) -> Done {
        self.need(Type::Component)
    }

    /// `LoadBodyBodyLoads`: nothing is read.
    pub fn load_body_body_loads(&mut self, _count: usize) -> Done {
        self.load(Type::Component, |_| Ok(()))
    }

    fn save_motor<const N: usize>(&mut self, motor: &Motor<N>) -> Done {
        match motor {
            Motor::Other => Ok(()),
            Motor::Speed(state) => {
                finite(&[*state])?;
                self.save(&row(&[*state]), 1, 0)
            }
            Motor::Driveline { pos, speed } => {
                let values = [pos.as_slice(), speed.as_slice()].concat();
                finite(&values)?;
                self.save(&row(&values), N, N)
            }
        }
    }

    fn load_motor<const N: usize>(&mut self, motor: &mut Motor<N>) -> Done {
        match motor {
            Motor::Other => {}
            Motor::Speed(state) => *state = self.next_numbers(1)?[0],
            Motor::Driveline { pos, speed } => {
                let values = self.next_numbers(2 * N)?;
                pos.copy_from_slice(&values[..N]);
                speed.copy_from_slice(&values[N..]);
            }
        }
        Ok(())
    }

    /// `SaveLinMotors`.
    pub fn save_lin_motors(&mut self, motors: &[Motor<3>]) -> Done {
        let mut next = Self::new(self.kind, self.compiled_quirks);
        motors.iter().try_for_each(|m| next.save_motor(m))?;
        self.save(&next.out, next.np, next.nv)
    }

    /// `LoadLinMotors`.
    pub fn load_lin_motors(&mut self, motors: &mut [Motor<3>]) -> Done {
        let mut next = motors.to_vec();
        self.load(Type::Component, |s| {
            next.iter_mut().try_for_each(|m| s.load_motor(m))
        })?;
        motors.copy_from_slice(&next);
        Ok(())
    }

    /// `SaveRotMotors`: the state, then the angle as a block.
    pub fn save_rot_motors(&mut self, motors: &[RotMotor]) -> Done {
        let mut next = Self::new(self.kind, self.compiled_quirks);
        for motor in motors {
            next.save_motor(&motor.state)?;
            let mut block = CheckpointWriter::default();
            block.write(motor.angle).ok_or(Error::Value)?;
            next.save_block(&block)?;
        }
        self.save(&next.out, next.np, next.nv)
    }

    /// `LoadRotMotors`.
    pub fn load_rot_motors(&mut self, motors: &mut [RotMotor]) -> Done {
        let mut next = motors.to_vec();
        self.load(Type::Component, |s| {
            for motor in &mut next {
                s.load_motor(&mut motor.state)?;
                let mut block = s.next_block("rotation motor")?;
                motor.angle = block.read()?;
                block.check_at_end()?;
            }
            Ok(())
        })?;
        motors.copy_from_slice(&next);
        Ok(())
    }

    /// `SaveItems`: coordinates, accelerations, multipliers and internal state of each item in one line.
    pub fn save_items(&mut self, items: &[Item]) -> Done {
        let mut next = Self::new(self.kind, self.compiled_quirks);
        for item in items {
            if item.acceleration.len() != item.v.len() {
                return Err(Error::ItemSize);
            }
            let mut block = CheckpointWriter::default();
            for values in [&item.x, &item.v, &item.acceleration, &item.multipliers] {
                block
                    .write_matrix(values.len(), 1, values)
                    .ok_or(Error::Value)?;
            }
            block.write_block(&item.internal).ok_or(Error::Value)?;
            next.save_block(&block)?;
            next.np += item.x.len();
            next.nv += item.v.len();
        }
        self.save(&next.out, next.np, next.nv)
    }

    /// `LoadItems`. The internal state must have the layout of the one that the item has.
    pub fn load_items(&mut self, items: &mut [Item]) -> Done {
        let loaded = self.load(Type::Component, |s| {
            items
                .iter()
                .map(|item| {
                    let mut block = s.next_block("physics item")?;
                    let [x, v, acceleration, multipliers] = [
                        vector(&mut block)?,
                        vector(&mut block)?,
                        vector(&mut block)?,
                        vector(&mut block)?,
                    ];
                    let mut internal = block.read_block()?;
                    block.check_at_end()?;
                    if x.len() != item.x.len()
                        || v.len() != item.v.len()
                        || acceleration.len() != v.len()
                        || multipliers.len() != item.multipliers.len()
                    {
                        return Err(Error::ItemSize);
                    }
                    let state = load_block(&item.internal, &mut internal)?;
                    internal.check_at_end()?;
                    Ok(Item {
                        x,
                        v,
                        acceleration,
                        multipliers,
                        internal: state,
                    })
                })
                .collect::<Done<Vec<_>>>()
        })?;
        items.clone_from_slice(&loaded);
        Ok(())
    }

    /// `SaveDouble`.
    pub fn save_double(&mut self, value: f64) -> Done {
        finite(&[value])?;
        self.save(&row(&[value]), 0, 0)
    }

    /// `LoadDouble`.
    pub fn load_double(&mut self) -> Done<f64> {
        self.load(Type::Component, |s| Ok(s.next_numbers(1)?[0]))
    }

    /// `SaveInteger`.
    pub fn save_integer(&mut self, value: i32) -> Done {
        self.save(&format!("{value} \n"), 0, 0)
    }

    /// `LoadInteger`.
    pub fn load_integer(&mut self) -> Done<i32> {
        self.load(Type::Component, |s| {
            let line = s.next_line().ok_or(Error::Line)?;
            line.trim_ascii().parse().map_err(|_| Error::Line)
        })
    }

    /// `SaveVector`: the size and the values on a line.
    pub fn save_vector(&mut self, values: &[f64]) -> Done {
        finite(values)?;
        self.save(&format!("{} {}", values.len(), row(values)), 0, 0)
    }

    /// `LoadVector` of `n` values. C++ only asserts that the line has as many.
    pub fn load_vector(&mut self, n: usize) -> Done<Vec<f64>> {
        self.load(Type::Component, |s| {
            let line = s.next_line().ok_or(Error::Line)?.trim_ascii();
            let (size, rest) = line.split_once(' ').unwrap_or((line, ""));
            if size.parse() != Ok(n) {
                return Err(Error::Line);
            }
            numbers(rest, n)
        })
    }

    /// `SaveChVector3`.
    pub fn save_vec3(&mut self, v: Vec3) -> Done {
        finite(&[v.x, v.y, v.z])?;
        self.save(&row(&[v.x, v.y, v.z]), 0, 0)
    }

    /// `LoadChVector3`.
    pub fn load_vec3(&mut self) -> Done<Vec3> {
        self.load(Type::Component, |s| {
            let v = s.next_numbers(3)?;
            Ok(Vec3::new(v[0], v[1], v[2]))
        })
    }

    /// `SaveChQuaternion`: e0, e1, e2 and e3, of any length.
    pub fn save_quat(&mut self, q: Quat) -> Done {
        finite(&[q.w, q.x, q.y, q.z])?;
        self.save(&row(&[q.w, q.x, q.y, q.z]), 0, 0)
    }

    /// `LoadChQuaternion`.
    pub fn load_quat(&mut self) -> Done<Quat> {
        self.load(Type::Component, |s| {
            let v = s.next_numbers(4)?;
            Ok(Quat::new(v[0], v[1], v[2], v[3]))
        })
    }
}
