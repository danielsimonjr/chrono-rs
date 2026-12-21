//! Function-driven ChShaftsMotor variants for linearized implicit Euler.
//! The local clock starts at attachment and advances only on successful steps.
use super::{checkpoint::Train, Link, MotorMode, Shaft};
use crate::functions;
use std::f64::consts::TAU;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum MotorFunction {
    Constant(f64),
    Ramp {
        intercept: f64,
        slope: f64,
    },
    Sine {
        amplitude: f64,
        frequency_hz: f64,
        phase: f64,
        shift: f64,
    },
}

impl MotorFunction {
    /// Return the command and its first derivative at elapsed seconds.
    pub fn sample(self, time: f64) -> Option<[f64; 2]> {
        let [y, dy, ..] = match self {
            Self::Constant(v) => functions::constant(v),
            Self::Ramp { intercept, slope } => functions::ramp(time, intercept, slope),
            Self::Sine {
                amplitude,
                frequency_hz,
                phase,
                shift,
            } => functions::sine(time, amplitude, frequency_hz, phase, shift),
        };
        (time.is_finite() && y.is_finite() && dy.is_finite()).then_some([y, dy])
    }

    pub(crate) fn packed(self) -> (u8, [f64; 4]) {
        match self {
            Self::Constant(v) => (0, [v, 0., 0., 0.]),
            Self::Ramp { intercept, slope } => (1, [intercept, slope, 0., 0.]),
            Self::Sine {
                amplitude,
                frequency_hz,
                phase,
                shift,
            } => (2, [amplitude, frequency_hz, phase, shift]),
        }
    }
    pub(crate) fn unpack(kind: u8, [a, b, c, d]: [f64; 4]) -> Option<Self> {
        match kind {
            0 if b == 0. && c == 0. && d == 0. => Some(Self::Constant(a)),
            1 if c == 0. && d == 0. => Some(Self::Ramp {
                intercept: a,
                slope: b,
            }),
            2 => Some(Self::Sine {
                amplitude: a,
                frequency_hz: b,
                phase: c,
                shift: d,
            }),
            _ => None,
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct DrivenMotor {
    pub(super) shafts: [usize; 2],
    pub(super) mode: MotorMode,
    pub(super) function: MotorFunction,
    pub(super) time: f64,
    pub(super) offset: f64,
    pub(super) integrated: f64,
    pub(super) avoid: bool,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DrivenMotorState {
    pub shafts: [usize; 2],
    pub mode: MotorMode,
    pub function: MotorFunction,
    pub time: f64,
    pub offset: f64,
    /// Only available for speed drives. Continues during disabled correction.
    pub integrated: Option<f64>,
    pub avoid_drift: bool,
    /// Current command and derivative. The solver used the preceding sample.
    pub command: [f64; 2],
    pub angle: f64,
    pub speed: f64,
    /// Available when both shafts are tracked with Train::track_shaft.
    pub acceleration: Option<f64>,
    /// Signed whole turns truncated towards zero, following ChShaftsMotor.
    pub turns: i32,
    /// Signed remainder in radians.
    pub wrapped: f64,
    /// Torque on A. The load motor reports its current command, while
    /// Train::reactions stores the torque applied at step start.
    pub load: f64,
    pub reactions: [f64; 2],
    /// GetConstraintViolation for ChShaftsMotorPosition only.
    pub violation: Option<f64>,
}

impl DrivenMotor {
    pub(super) fn valid(self, count: usize) -> bool {
        let [a, b] = self.shafts;
        a < count
            && b < count
            && a != b
            && self.time >= 0.
            && self.function.sample(self.time).is_some()
            && self.offset.is_finite()
            && self.integrated.is_finite()
            && (self.mode != MotorMode::Torque || self.offset == 0.)
            && (self.mode == MotorMode::Speed || self.integrated == 0.)
            && (self.mode != MotorMode::Position || self.avoid)
            && (self.mode != MotorMode::Torque || !self.avoid)
    }
    /// Return a speed target for kinematic motors, a load otherwise.
    pub(super) fn advance(&mut self, shafts: &[Shaft], dt: f64) -> Option<f64> {
        let [a, b] = self.shafts;
        let angle = shafts[a].angle - shafts[b].angle;
        let [value, derivative] = self.function.sample(self.time)?;
        let target = match self.mode {
            MotorMode::Torque => value,
            MotorMode::Position | MotorMode::Speed => {
                let (phase, speed) = if self.mode == MotorMode::Speed {
                    // The independent auxiliary variable has unit mass. It
                    // integrates prescribed speed, not measured relative speed.
                    let old = self.integrated;
                    self.integrated += dt * value;
                    (old, value)
                } else {
                    (value, derivative)
                };
                let error = angle - phase - self.offset;
                if !error.is_finite() {
                    return None;
                }
                speed
                    - if self.avoid {
                        (error / dt).clamp(-0.6, 0.6)
                    } else {
                        0.
                    }
            }
        };
        let time = self.time + dt;
        if time <= self.time {
            return None;
        }
        self.time = time;
        (target.is_finite() && self.valid(shafts.len())).then_some(target)
    }
}

impl Train {
    pub fn add_driven_motor(
        &mut self,
        a: usize,
        b: usize,
        mode: MotorMode,
        function: MotorFunction,
    ) -> Option<usize> {
        let motor = DrivenMotor {
            shafts: [a, b],
            mode,
            function,
            time: 0.,
            offset: 0.,
            integrated: 0.,
            avoid: mode != MotorMode::Torque,
        };
        if !motor.valid(self.shafts.len()) {
            return None;
        }
        let id = self.links.len();
        self.links.push(Link::DrivenMotor(motor));
        Some(id)
    }
    /// Replacing a law does not reset time or the integrated speed reference.
    pub fn set_motor_function(&mut self, id: usize, function: MotorFunction) -> bool {
        let Some(Link::DrivenMotor(m)) = self.links.get_mut(id) else {
            return false;
        };
        if function.sample(m.time).is_none() {
            return false;
        }
        m.function = function;
        true
    }
    pub fn set_motor_offset(&mut self, id: usize, offset: f64) -> bool {
        let Some(Link::DrivenMotor(m)) = self.links.get_mut(id) else {
            return false;
        };
        if !offset.is_finite() || m.mode == MotorMode::Torque {
            return false;
        }
        m.offset = offset;
        true
    }
    pub fn set_motor_avoid_drift(&mut self, id: usize, enabled: bool) -> bool {
        let Some(Link::DrivenMotor(m)) = self.links.get_mut(id) else {
            return false;
        };
        if m.mode != MotorMode::Speed {
            return false;
        }
        m.avoid = enabled;
        true
    }
    pub fn driven_motor_state(&self, id: usize) -> Option<DrivenMotorState> {
        let Link::DrivenMotor(m) = *self.links.get(id)? else {
            return None;
        };
        if !m.valid(self.shafts.len()) {
            return None;
        }
        let [a, b] = m.shafts;
        let angle = self.shafts[a].angle - self.shafts[b].angle;
        let speed = self.shafts[a].speed - self.shafts[b].speed;
        let acceleration = self
            .motion
            .get(&a)
            .zip(self.motion.get(&b))
            .map(|(x, y)| x.acceleration - y.acceleration);
        let turns = (angle / TAU).trunc();
        let command = m.function.sample(m.time)?;
        let load = if m.mode == MotorMode::Torque {
            command[0]
        } else {
            self.reactions.get(id).copied().unwrap_or(0.)
        };
        let violation = (m.mode == MotorMode::Position).then_some(angle - command[0] - m.offset);
        if !(f64::from(i32::MIN)..=f64::from(i32::MAX)).contains(&turns)
            || !speed.is_finite()
            || !load.is_finite()
            || acceleration.is_some_and(|v| !v.is_finite())
            || violation.is_some_and(|v| !v.is_finite())
        {
            return None;
        }
        Some(DrivenMotorState {
            shafts: m.shafts,
            mode: m.mode,
            function: m.function,
            time: m.time,
            offset: m.offset,
            integrated: (m.mode == MotorMode::Speed).then_some(m.integrated),
            avoid_drift: m.avoid,
            command,
            angle,
            speed,
            acceleration,
            turns: turns as i32,
            wrapped: angle % TAU,
            load,
            reactions: [load, -load],
            violation,
        })
    }
}
