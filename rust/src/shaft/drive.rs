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
    /// ChFunctionSetpoint: start from [SetpointState::default] and command the motor with [Train::set_motor_setpoint]
    /// or the setter of the drive.
    Setpoint(SetpointState),
}

/// The state of a ChFunctionSetpoint that drives a motor, kept between the steps of a system. SetSetpoint at time `x`
/// takes the rate (Y - last_Y) / (x - last_x) when `x > last_x` and keeps the rate otherwise; the function holds its
/// value and rate through the steps that follow without a call, as when a vehicle synchronizes once per several steps.
/// The clock is the sum of the steps, as ChSystem sums its time, so that `x - last_x` rounds as compiled.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SetpointState {
    /// Held value (`Y`).
    pub value: f64,
    /// Held rate (`Y_dx`), per second.
    pub rate: f64,
    /// Time of the function (`x`): the sum of the steps since it was created, plus its start time.
    pub clock: f64,
    /// Time of the last call (`last_x`); 0 before the first call, as compiled.
    pub last_x: f64,
    /// Value at the end of the last step, which the residual of the last Update holds; None before the first step.
    pub updated: Option<f64>,
}

impl SetpointState {
    /// A command moves the value only at the time of the call, so a value of the last step that differs from the value
    /// needs a call at the current time.
    pub fn valid(&self) -> bool {
        self.value.is_finite()
            && self.rate.is_finite()
            && self.clock.is_finite()
            && self.last_x.is_finite()
            && self.clock >= 0.
            && self.last_x <= self.clock
            && self.updated.is_none_or(|u| {
                u.is_finite() && (u.to_bits() == self.value.to_bits() || self.last_x == self.clock)
            })
    }

    /// Seconds since the last call (`x - last_x`), as ChFunctionSetpoint takes the difference.
    pub fn since(&self) -> f64 {
        self.clock - self.last_x
    }

    /// ChFunctionSetpoint::SetSetpoint at the current time. Returns false, with the state unchanged, for a value that is
    /// not finite or a rate that overflows.
    pub fn command(&mut self, value: f64) -> bool {
        let rate = crate::setpoint::backward_difference(value, self.value, self.clock, self.last_x)
            .unwrap_or(self.rate);
        if !value.is_finite() || !rate.is_finite() {
            return false;
        }
        *self = Self {
            value,
            rate,
            last_x: self.clock,
            ..*self
        };
        true
    }

    /// The end of a step of `dt` seconds, whose Update evaluates the function. The drives and the train call it.
    pub fn advance(&mut self, dt: f64) {
        self.clock += dt;
        self.updated = Some(self.value);
    }

    /// The value in the residual C: the one of the last Update when `stale`, else the current one.
    pub(crate) fn residual_value(&self, stale: bool) -> f64 {
        match self.updated {
            Some(updated) if stale => updated,
            _ => self.value,
        }
    }

    /// The record of one command per step: the value commanded for the next step, the value of the last step and the
    /// length of that step, or zero before the first step. The record holds no time, so the clock restarts at the step
    /// length with the call at its end.
    pub(crate) fn from_last_step(value: f64, last: f64, dt: f64) -> Option<Self> {
        if !(value.is_finite() && last.is_finite() && dt.is_finite() && dt >= 0.) {
            return None;
        }
        let state = if dt > 0. {
            Self {
                value,
                rate: (value - last) / dt,
                clock: dt,
                last_x: if value == last { 0. } else { dt },
                updated: Some(last),
            }
        } else {
            Self {
                value,
                ..Self::default()
            }
        };
        state.valid().then_some(state)
    }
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
            Self::Setpoint(s) if s.valid() => [s.value, s.rate, 0., 0.],
            Self::Setpoint(_) => return None,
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
            // Kind 3 is the record of one command per step ([SetpointState::from_last_step]). Kinds 4 and 5 held the
            // time since the last call instead of the clock and are refused. A value of the last step that differs
            // from the value has its call at the clock (kind 7), so four numbers hold every state.
            Self::Setpoint(SetpointState {
                value,
                rate,
                clock,
                last_x,
                updated: Some(updated),
            }) if updated.to_bits() == value.to_bits() => (6, [value, rate, clock, last_x]),
            Self::Setpoint(SetpointState {
                value,
                rate,
                clock,
                updated: Some(updated),
                ..
            }) => (7, [value, rate, clock, updated]),
            Self::Setpoint(SetpointState {
                value,
                rate,
                clock,
                last_x,
                updated: None,
            }) => (8, [value, rate, clock, last_x]),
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
            3 if d == 0. => SetpointState::from_last_step(a, b, c).map(Self::Setpoint),
            6..=8 => {
                let state = SetpointState {
                    value: a,
                    rate: b,
                    clock: c,
                    last_x: if kind == 7 { c } else { d },
                    updated: match kind {
                        6 => Some(a),
                        7 => Some(d),
                        _ => None,
                    },
                };
                state.valid().then_some(Self::Setpoint(state))
            }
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
    /// GetMotorAngleWrapped in the documented range [-pi, pi] (rad). The compiled `fmod` leaves that range:
    /// [crate::joints::motor_angle_wrapped] with `compiled_quirks` gives it for `angle`.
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
        if let MotorFunction::Setpoint(state) = &mut self.function {
            state.advance(dt);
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
    /// start of a step. A motor that gets no new value holds the last one and its rate.
    pub fn set_motor_setpoint(&mut self, id: usize, setpoint: f64) -> bool {
        match self.links.get_mut(id) {
            Some(Link::DrivenMotor(DrivenMotor {
                function: MotorFunction::Setpoint(state),
                ..
            })) => state.command(setpoint),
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
            wrapped: crate::joints::motor_angle_wrapped(angle, false)?,
            load,
            reactions: [load, -load],
            violation,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The packed setpoint survives a round trip; the record of one command per step (kind 3) still reads, and every
    /// record that is not a valid state is refused.
    #[test]
    fn packed_setpoints_round_trip_and_reject_bad_records() {
        for (updated, last_x) in [(None, 1e-3), (Some(0.5), 1e-3), (Some(0.25), 3e-3)] {
            let law = MotorFunction::Setpoint(SetpointState {
                value: 0.5,
                rate: -3.,
                clock: 3e-3,
                last_x,
                updated,
            });
            let (kind, values) = law.packed();
            assert_eq!(MotorFunction::unpack(kind, values), Some(law));
        }
        let legacy = MotorFunction::unpack(3, [0.5, 0.25, 1e-3, 0.]);
        let state = SetpointState::from_last_step(0.5, 0.25, 1e-3).unwrap();
        assert_eq!(legacy, Some(MotorFunction::Setpoint(state)));
        assert_eq!(
            (state.rate, state.since(), state.updated),
            (250., 0., Some(0.25))
        );
        for (kind, values) in [
            (3, [0.5, 0.25, -1e-3, 0.]),
            (3, [0.5, 0.25, 1e-3, 1.]),
            (3, [0.5, f64::NAN, 1e-3, 0.]),
            // The records of the time since the last call are refused, not read as a clock.
            (4, [0.5, 0., 1e-3, 0.5]),
            (5, [0.5, 0., 1e-3, 0.]),
            (6, [0.5, f64::INFINITY, 0., 0.]),
            (6, [0.5, 0., -1e-3, 0.]),
            (8, [0.5, 0., 0., f64::NAN]),
            (9, [0.; 4]),
        ] {
            assert_eq!(
                MotorFunction::unpack(kind, values),
                None,
                "{kind} {values:?}"
            );
        }
    }

    /// ChFunctionSetpoint::SetSetpoint divides by x - last_x of the summed system time. At the first step of 1 ms
    /// where the difference of the sums is not 1e-3 in the last bit, the rate follows the difference.
    #[test]
    fn the_rate_divides_by_the_difference_of_the_summed_times() {
        let dt = 1e-3;
        let mut state = SetpointState::default();
        let (mut time, mut value) = (0f64, 0f64);
        for _ in 0..10_000 {
            let last = time;
            time += dt;
            state.advance(dt);
            assert_eq!(state.clock, time);
            let next = value + 0.5;
            assert!(state.command(next));
            let expected = (next - value) / (time - last);
            assert_eq!(state.rate, expected);
            value = next;
            if time - last != dt {
                assert_ne!(state.rate, 0.5 / dt);
                // A call at the time of the last call keeps the rate.
                assert!(state.command(value + 1.));
                assert_eq!(state.rate, expected);
                return;
            }
        }
        panic!("no step whose summed time difference differs from 1e-3");
    }

    /// A train position motor keeps value and rate through steps without a command, and a command after three steps
    /// takes the rate over those three steps, as ChFunctionSetpoint::SetSetpoint at the system time does.
    #[test]
    fn a_train_motor_holds_its_rate_between_commands() {
        let shaft = Shaft {
            inertia: 1.,
            angle: 0.,
            speed: 0.,
            torque: 0.,
            fixed: false,
        };
        let mut train = Train::default();
        train.shafts.extend([
            shaft,
            Shaft {
                fixed: true,
                ..shaft
            },
        ]);
        let law = MotorFunction::Setpoint(SetpointState::default());
        let motor = train
            .add_driven_motor(0, 1, MotorMode::Position, law)
            .unwrap();
        let dt = 1e-3;
        assert!(train.set_motor_setpoint(motor, 0.1));
        train.step(dt).unwrap();
        assert!(train.set_motor_setpoint(motor, 0.2));
        let rate = (0.2 - 0.1) / dt;
        for _ in 0..3 {
            train.step(dt).unwrap();
            assert_eq!(
                train.driven_motor_state(motor).unwrap().command,
                [0.2, rate]
            );
        }
        assert!(train.set_motor_setpoint(motor, 0.5));
        let state = train.driven_motor_state(motor).unwrap();
        assert_eq!(
            state.command,
            [0.5, (0.5 - 0.2) / ((dt + dt + dt + dt) - dt)]
        );
        assert!(!train.set_motor_setpoint(motor, f64::NAN));
        assert_eq!(train.driven_motor_state(motor).unwrap(), state);
    }
}
