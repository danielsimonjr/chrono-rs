// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! The COMPONENT checkpoint file of a whole vehicle
//! (`ChVehicle::WriteCheckpoint`, `ReadCheckpoint` with ChCheckpointASCII):
//! one section per part, in the order of
//! [super::VehicleRecord::checkpoint_parts]. [ComponentCheckpoint] covers
//! the file of a single body list.
//!
//! [ComponentCheckpoint]: crate::chrono_checkpoint::ComponentCheckpoint
use super::PartRecord;
use crate::{
    chrono_checkpoint::{fields, BodyState},
    math::{Quat, Vec3},
};
use std::fmt::Write;

/// Largest checkpoint text in bytes.
const MAX_BYTES: usize = 16 << 20;

/// The section of one part (`ChPart::SaveCheckpoint`).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PartState {
    pub bodies: Vec<BodyState>,
    /// Position and speed of each shaft in rad and rad/s.
    pub shafts: Vec<[f64; 2]>,
    /// Internal state lines: one for all joints (the full turns of multi-turn
    /// joints), then one for each rotational spring. Kept as written.
    pub internal: Vec<String>,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct VehicleCheckpoint {
    /// System time in s.
    pub time: f64,
    pub parts: Vec<PartState>,
}

fn body(line: &str) -> Option<BodyState> {
    let v = fields::<14>(line)?;
    let state = BodyState {
        position: Vec3::new(v[0], v[1], v[2]),
        orientation: Quat::new(v[3], v[4], v[5], v[6]),
        velocity: Vec3::new(v[7], v[8], v[9]),
        orientation_rate: Quat::new(v[10], v[11], v[12], v[13]),
    };
    // The orientations of a mechanism that has not moved yet are those of its
    // file, which can hold fewer digits than a unit quaternion.
    let unit = (state.orientation.norm() - 1.).abs() < super::UNIT_TOLERANCE;
    unit.then_some(state)
}

/// An internal state line: a count and that many tokens, numbers or `x` bytes.
fn is_block(line: &str) -> bool {
    let mut tokens = line.split_ascii_whitespace();
    let count = tokens.next().and_then(|t| t.parse::<usize>().ok());
    let valid = |t: &str| match t.strip_prefix('x') {
        Some(hex) => hex.len() % 2 == 0 && hex.bytes().all(|b| b.is_ascii_hexdigit()),
        None => t.parse::<f64>().is_ok_and(f64::is_finite),
    };
    let rest: Vec<_> = tokens.collect();
    count == Some(rest.len()) && rest.into_iter().all(valid)
}

impl PartState {
    /// The state matches the component counts of `part`. Motors are not
    /// supported: their own states follow in the C++ file.
    fn fits(&self, part: &PartRecord) -> bool {
        let c = &part.components;
        c.linear_motors.is_empty()
            && c.rotary_motors.is_empty()
            && self.bodies.len() == c.bodies.len()
            && self.shafts.len() == c.shafts.len()
            && self.internal.len() == 1 + c.rotary_springs.len()
    }
}

impl VehicleCheckpoint {
    /// `ReadCheckpoint` for the parts in checkpoint order. None for another
    /// checkpoint type, a count in the header or in a section that differs
    /// from the parts, a malformed line or text after the last section.
    pub fn parse(text: &str, parts: &[&PartRecord]) -> Option<Self> {
        if text.len() > MAX_BYTES {
            return None;
        }
        let mut lines = text.lines();
        if lines.next()?.trim() != "COMPONENT" {
            return None;
        }
        let [time] = fields::<1>(lines.next()?)?;
        let counts = fields::<2>(lines.next()?)?;
        let mut out = Self {
            time,
            parts: Vec::with_capacity(parts.len()),
        };
        for part in parts {
            let c = &part.components;
            let mut state = PartState::default();
            for _ in &c.bodies {
                state.bodies.push(body(lines.next()?)?);
            }
            for _ in &c.shafts {
                state.shafts.push(fields::<2>(lines.next()?)?);
            }
            for _ in 0..=c.rotary_springs.len() {
                let line = lines.next()?.trim();
                is_block(line).then(|| state.internal.push(line.to_owned()))?;
            }
            state.fits(part).then(|| out.parts.push(state))?;
        }
        let complete = lines.all(|l| l.trim().is_empty());
        (complete && counts == out.counts().map(|n| n as f64)).then_some(out)
    }

    /// Position and speed coordinates: 7 and 6 per body, 1 and 1 per shaft.
    pub fn counts(&self) -> [usize; 2] {
        let sum = |f: fn(&PartState) -> usize| self.parts.iter().map(f).sum::<usize>();
        let (bodies, shafts) = (sum(|p| p.bodies.len()), sum(|p| p.shafts.len()));
        [7 * bodies + shafts, 6 * bodies + shafts]
    }

    /// `WriteCheckpoint` for the parts in checkpoint order; None when a
    /// section does not match its part or a value is not finite.
    pub fn to_ascii(&self, parts: &[&PartRecord]) -> Option<String> {
        let fits = self.time.is_finite()
            && self.parts.len() == parts.len()
            && self.parts.iter().zip(parts).all(|(s, p)| s.fits(p));
        if !fits {
            return None;
        }
        let [np, nv] = self.counts();
        let mut text = format!("COMPONENT\n{:e}\n{np} {nv}\n", self.time);
        for part in &self.parts {
            let rows = part.bodies.iter().map(|b| b.fields().to_vec());
            for row in rows.chain(part.shafts.iter().map(|s| s.to_vec())) {
                if !row.iter().all(|v| v.is_finite()) {
                    return None;
                }
                for value in row {
                    write!(text, "{value:e} ").ok()?;
                }
                text.push('\n');
            }
            for line in &part.internal {
                is_block(line).then(|| writeln!(text, "{line}"))?.ok()?;
            }
        }
        Some(text)
    }
}
