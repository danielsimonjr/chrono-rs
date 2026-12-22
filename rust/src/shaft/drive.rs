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
    /// ChFunctionSetpoint for a motor of a [Train]: a held value whose rate is the backward difference over the last step.
    /// Start with `last` equal to zero and `dt` zero, then command the motor with [Train::set_motor_setpoint].
    Setpoint {
        value: f64,
        /// Value of the last step.
        last: f64,
        /// Length of the last step in seconds, or zero before the first step.
        dt: f64,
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
            Self::Setpoint { value, last, dt } if dt > 0. => [value, (value - last) / dt, 0., 0.],
            Self::Setpoint { value, last, dt } if dt == 0. && last.is_finite() => {
                functions::constant(value)
            }
            Self::Setpoint { .. } => return None,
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
            Self::Setpoint { value, last, dt } => (3, [value, last, dt, 0.]),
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
            3 if d == 0. => Some(Self::Setpoint {
                value: a,
                last: b,
                dt: c,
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
    pub(super) phase_rate: f64,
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

/// Unit-mass auxiliary variable used by ChShaftsMotorSpeed. Its velocity
/// coordinate stores integrated commanded phase (rad), and its acceleration
/// stores phase rate (rad/s). These can differ from measured shaft motion.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SpeedReference {
    pub phase: f64,
    pub rate: f64,
    /// Prescribed speed sampled at the start of this step.
    pub command: f64,
    /// Step contribution to the auxiliary right-hand side, dt times command.
    pub increment: f64,
    /// The assembled right-hand side is also the solved unit-mass coordinate.
    pub next_phase: f64,
    pub next_rate: f64,
    /// Signed velocity bias for phase recovery, limited to 0.6 rad/s.
    pub correction: f64,
    /// Relative speed requested by the constraint (command minus correction).
    pub target: f64,
}

impl SpeedReference {
    pub const MASS: f64 = 1.;
}

impl DrivenMotor {
    fn reference(self, angle: f64, command: f64, dt: f64) -> Option<SpeedReference> {
        if self.mode != MotorMode::Speed || !dt.is_finite() || dt <= 0. {
            return None;
        }
        let error = angle - self.integrated - self.offset;
        let correction = if self.avoid {
            (error / dt).clamp(-0.6, 0.6)
        } else {
            0.
        };
        let increment = dt * command;
        let next_phase = self.integrated + increment;
        let next_rate = (next_phase - self.integrated) / dt;
        let target = command - correction;
        [error, increment, next_phase, next_rate, target]
            .iter()
            .all(|n| n.is_finite())
            .then_some(SpeedReference {
                phase: self.integrated,
                rate: self.phase_rate,
                command,
                increment,
                next_phase,
                next_rate,
                correction,
                target,
            })
    }

    pub(super) fn valid(self, count: usize) -> bool {
        let [a, b] = self.shafts;
        a < count
            && b < count
            && a != b
            && self.time >= 0.
            && self.function.sample(self.time).is_some()
            && self.offset.is_finite()
            && self.integrated.is_finite()
            && self.phase_rate.is_finite()
            && (self.mode == MotorMode::Speed || self.phase_rate == 0.)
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
            MotorMode::Speed => {
                let reference = self.reference(angle, value, dt)?;
                self.integrated = reference.next_phase;
                self.phase_rate = reference.next_rate;
                reference.target
            }
            MotorMode::Position => {
                let error = angle - value - self.offset;
                if !error.is_finite() {
                    return None;
                }
                derivative - (error / dt).clamp(-0.6, 0.6)
            }
        };
        let time = self.time + dt;
        if time <= self.time {
            return None;
        }
        self.time = time;
        if let MotorFunction::Setpoint {
            value,
            last,
            dt: step,
        } = &mut self.function
        {
            (*last, *step) = (*value, dt);
        }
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
            phase_rate: 0.,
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
    /// Command a motor with a [MotorFunction::Setpoint] for the next step, as ChFunctionSetpoint::SetSetpoint does at the
    /// start of a step. A motor that gets no new value holds the last one with a zero rate.
    pub fn set_motor_setpoint(&mut self, id: usize, setpoint: f64) -> bool {
        match self.links.get_mut(id) {
            Some(Link::DrivenMotor(DrivenMotor {
                function: MotorFunction::Setpoint { value, .. },
                ..
            })) if setpoint.is_finite() => {
                *value = setpoint;
                true
            }
            _ => false,
        }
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
    /// Gather the speed motor's auxiliary state and preview its next
    /// implicit Euler variable and constraint target without advancing time.
    pub fn motor_reference(&self, id: usize, dt: f64) -> Option<SpeedReference> {
        let Link::DrivenMotor(m) = *self.links.get(id)? else {
            return None;
        };
        if !m.valid(self.shafts.len()) || m.time + dt <= m.time {
            return None;
        }
        let [a, b] = m.shafts;
        m.function.sample(m.time + dt)?;
        m.reference(
            self.shafts[a].angle - self.shafts[b].angle,
            m.function.sample(m.time)?[0],
            dt,
        )
    }
    /// Scatter phase (rad) and phase rate (rad/s) without resetting the
    /// command clock, the physical shaft state, or the last solved reaction.
    pub fn set_motor_reference(&mut self, id: usize, phase: f64, rate: f64) -> bool {
        let Some(Link::DrivenMotor(m)) = self.links.get_mut(id) else {
            return false;
        };
        if m.mode != MotorMode::Speed || !phase.is_finite() || !rate.is_finite() {
            return false;
        }
        m.integrated = phase;
        m.phase_rate = rate;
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
