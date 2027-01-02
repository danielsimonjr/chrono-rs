//! Velocity constraints following ChLinkMotorRotationSpeed,
//! ChLinkMotorLinearSpeed, ChLinkLockBrake and ChLinkMateRackPinion, and a speed
//! ratio between two bodies (the kinematics of ChLinkLockGear without its contact
//! geometry, which `Joint::lock_gear` has).
//! A drive contributes one scalar equation. Add a revolute or prismatic
//! joint separately to constrain the remaining degrees of freedom.

use crate::{
    math::{Frame, Quat, Vec3},
    physics::Body,
    shaft::{MotorFunction, SetpointState},
    solver::Constraint,
};
use std::f64::consts::TAU;

/// Largest rate at which Chrono's non-smooth solver removes a constraint error, as the change of the residual per second
/// (`max_penetration_recovery`, 0.6 by default).
const ANGULAR_RECOVERY_SPEED: f64 = 0.6;

#[derive(Clone, Copy, Debug, PartialEq)]
enum Kind {
    Rotation {
        /// Orientation of B in A at the shared motor frame's initialization.
        neutral: Quat,
        /// Multi-turn reading at the last successful step.
        measured: f64,
    },
    Brake {
        max_torque: f64,
        modulation: f64,
        can_lock: bool,
        /// ChBrakeSimple::m_locked: set and cleared by a braking command
        /// while locking is enabled, kept while it is disabled.
        locked: bool,
        /// The command at the end of the last step, kept while the drive has the residual of the last Update.
        updated: Option<f64>,
        /// The relative spin that decides the direction of the sliding torque in the next step, in place of the
        /// one of the bodies ([Drive::set_brake_tie]); cleared at the end of that step.
        tie: Option<f64>,
    },
    Linear {
        local_a: Vec3,
        local_b: Vec3,
    },
    TrackedLinear {
        local_a: Vec3,
        local_b: Vec3,
        target: f64,
        recovery_speed: f64,
    },
    PositionLinear {
        local_a: Vec3,
        local_b: Vec3,
        law: MotorFunction,
        recovery_speed: f64,
    },
    Steering {
        neutral: Vec3,
        speed_limit: Option<f64>,
        travel: f64,
        input: f64,
        /// Input at the end of the last step, which the residual of the last Update of ChLinkLockLinActuator holds;
        /// None before the first step.
        updated: Option<f64>,
    },
    AngularSteering {
        neutral: Quat,
        /// Continuous motor reading, distinct from the steering query's principal angle.
        measured: f64,
        /// Ratio of the updated to the solved projection for the reported torque.
        output_scale: f64,
        travel: f64,
        input: f64,
        /// History of a ChFunctionSetpoint, or None for a ChFunctionConst, which has no rate.
        setpoint: Option<SetpointState>,
        /// As in [Kind::Steering] for a ChFunctionConst; None for a ChFunctionSetpoint, whose history holds it.
        updated: Option<f64>,
    },
    Gear {
        axis_b: Vec3,
        ratio: f64,
    },
    RackPinion {
        axis_b: Vec3,
        radius: f64,
        pressure: f64,
        helix: f64,
    },
    /// One side of `ChLinkLock::LimitRz`.
    AngularStop {
        marker_a: Quat,
        marker_b: Quat,
        /// Sine of half the angle of the stop.
        bound: f64,
        upper: bool,
    },
}

/// Commanded state of a brake on a revolute joint.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BrakeState {
    pub modulation: f64,
    /// Commanded sliding torque magnitude in N·m.
    pub capacity: f64,
    /// A locked brake may exert more than the sliding torque.
    pub locked: bool,
}

/// Steering motion along the rack axis or about an angular steering pivot.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SteeringState {
    /// Driver command in [-1, 1].
    pub input: f64,
    /// Commanded displacement from neutral in metres (rack) or radians (angular).
    pub target: f64,
    /// Actual displacement from neutral in metres (rack) or radians (angular).
    pub displacement: f64,
    /// Speed relative to the chassis in m/s (rack) or rad/s (angular).
    pub velocity: f64,
}

/// Motor axes follow body A. Gear axes follow their respective bodies.
/// Speeds and impulse bounds are enforced at the velocity level. A tracked
/// linear motor also corrects the previous displacement error.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Drive {
    a: usize,
    b: usize,
    axis_a: Vec3,
    speed: f64,
    limit: Option<f64>,
    kind: Kind,
    work: Option<MotorWork>,
    /// The residual of the last Update (see [Drive::set_stale_residual]).
    stale: bool,
}

fn frames(a: usize, b: usize, bodies: &[Body]) -> Option<(Frame, Frame)> {
    let (first, second) = (bodies.get(a)?, bodies.get(b)?);
    if a == b
        || (first.fixed && second.fixed)
        || [first, second].iter().any(|body| {
            !body.position.is_finite()
                || !body.orientation.is_finite()
                || body.orientation.norm() < f64::MIN_POSITIVE
        })
    {
        return None;
    }
    Some((first.frame(), second.frame()))
}

fn local_axis(frame: Frame, axis: Vec3) -> Option<Vec3> {
    (axis.is_finite() && axis.norm() >= f64::MIN_POSITIVE)
        .then(|| frame.rotation.conjugate().rotate(axis.normalized()))
}

/// A unilateral row in the angular velocities of two bodies: `world . (w_A - w_B) + bias >= 0`.
fn jac_stop(
    a: usize,
    first: Frame,
    b: usize,
    second: Frame,
    world: Vec3,
    bias: f64,
    constraints: &mut Vec<Constraint>,
) {
    let mut jac = Vec::with_capacity(6);
    jac.extend(components(a + 3, first.rotation.conjugate().rotate(world)));
    jac.extend(components(
        b + 3,
        -second.rotation.conjugate().rotate(world),
    ));
    constraints.push(Constraint::unilateral(jac, bias));
}

fn components(base: usize, v: Vec3) -> [(usize, f64); 3] {
    [(base, v.x), (base + 1, v.y), (base + 2, v.z)]
}

impl Drive {
    /// The bodies A and B of the motor (ChLink::GetBody1 and GetBody2), as given to the constructor.
    pub fn bodies(&self) -> [usize; 2] {
        [self.a, self.b]
    }

    /// Drive B relative to A in rad/s. The optional torque limit is in N·m.
    pub fn rotation(
        a: usize,
        b: usize,
        world_axis: Vec3,
        speed: f64,
        limit: Option<f64>,
        bodies: &[Body],
    ) -> Option<Self> {
        let (first, second) = frames(a, b, bodies)?;
        if !speed.is_finite() || limit.is_some_and(|v| !v.is_finite() || v < 0.0) {
            return None;
        }
        Some(Self {
            a,
            b,
            axis_a: local_axis(first, world_axis)?,
            speed,
            limit,
            work: None,
            stale: false,
            kind: Kind::Rotation {
                neutral: (first.rotation.conjugate() * second.rotation).normalized(),
                measured: 0.,
            },
        })
    }

    /// Drive the separation of two initially coincident anchors along the
    /// axis on A, in m/s. The optional force limit is in N.
    pub fn linear(
        a: usize,
        b: usize,
        world_point: Vec3,
        world_axis: Vec3,
        speed: f64,
        limit: Option<f64>,
        bodies: &[Body],
    ) -> Option<Self> {
        let mut drive = Self::rotation(a, b, world_axis, speed, limit, bodies)?;
        let local_a = bodies[a].frame().inverse_transform_point(world_point);
        let local_b = bodies[b].frame().inverse_transform_point(world_point);
        if !local_a.is_finite() || !local_b.is_finite() {
            return None;
        }
        drive.kind = Kind::Linear { local_a, local_b };
        Some(drive)
    }

    /// Linear speed motor with position drift correction. The two anchors
    /// start at the same world point. The positive axis follows A. The
    /// position target integrates the sampled command once per accepted
    /// step. Only the corrective velocity is limited (m/s), matching
    /// ChLinkMotorLinearSpeed with Euler implicit linearized clamping.
    /// Add a separate prismatic guide to restrict the other five freedoms.
    pub fn linear_tracked(
        a: usize,
        b: usize,
        world_point: Vec3,
        world_axis: Vec3,
        speed: f64,
        recovery_speed: f64,
        bodies: &[Body],
    ) -> Option<Self> {
        if !recovery_speed.is_finite() || recovery_speed < 0. {
            return None;
        }
        let mut drive = Self::rotation(a, b, world_axis, speed, None, bodies)?;
        let local_a = bodies[a].point_to_local(world_point);
        let local_b = bodies[b].point_to_local(world_point);
        if !local_a.is_finite() || !local_b.is_finite() {
            return None;
        }
        drive.kind = Kind::TrackedLinear {
            local_a,
            local_b,
            target: 0.,
            recovery_speed,
        };
        Some(drive)
    }

    /// The lower or, with `upper`, the upper stop of `ChLinkLock::LimitRz` as a unilateral row beside a revolute joint.
    /// The markers of A and B start at the world rotation `frame`; `angle` in rad bounds the turn of the marker of A
    /// about Z in the axes of the marker of B. As in ChLinkLock.cpp:1109 the row holds the quaternion component
    /// `sin(turn / 2)` at `sin(angle / 2)`, so a stop beyond half a turn acts at `2 pi - angle` (`-2 pi - angle` for a
    /// negative one). The gap is recovered at most at 0.6 1/s or at the speed of the system.
    pub fn angular_stop(
        a: usize,
        b: usize,
        frame: Quat,
        angle: f64,
        upper: bool,
        bodies: &[Body],
    ) -> Option<Self> {
        if !angle.is_finite() || !frame.norm().is_normal() {
            return None;
        }
        let frame = frame.normalized();
        let mut drive = Self::rotation(a, b, frame.rotate(Vec3::Z), 0., None, bodies)?;
        let local = |i: usize| (bodies[i].frame().rotation.conjugate() * frame).normalized();
        drive.kind = Kind::AngularStop {
            marker_a: local(a),
            marker_b: local(b),
            bound: (0.5 * angle).sin(),
            upper,
        };
        Some(drive)
    }

    /// ChLinkMotorLinearPosition without a guide constraint (the FREE guide).
    /// The two anchors coincide at the given world point and the axis follows A.
    /// B is held at `law(t)` metres along the axis, where `t` is the simulation
    /// time at the start of the step; the row also carries the law's rate.
    /// The position error is corrected at most at `recovery_speed` m/s.
    /// Add a separate prismatic guide to restrict the other five freedoms.
    /// A [MotorFunction::Setpoint] law starts with [Self::set_stale_residual] on.
    pub fn linear_position(
        a: usize,
        b: usize,
        world_point: Vec3,
        world_axis: Vec3,
        law: MotorFunction,
        recovery_speed: f64,
        bodies: &[Body],
    ) -> Option<Self> {
        if !recovery_speed.is_finite() || recovery_speed < 0. || law.sample(0.).is_none() {
            return None;
        }
        let mut drive = Self::rotation(a, b, world_axis, 0., None, bodies)?;
        let local_a = bodies[a].point_to_local(world_point);
        let local_b = bodies[b].point_to_local(world_point);
        if !local_a.is_finite() || !local_b.is_finite() {
            return None;
        }
        drive.kind = Kind::PositionLinear {
            local_a,
            local_b,
            law,
            recovery_speed,
        };
        drive.stale = matches!(law, MotorFunction::Setpoint(_));
        Some(drive)
    }

    /// Load the position residual of the last Update, as a ChSystem stepped with
    /// DoStepDynamics alone does for ChLinkMotorRotationAngle and
    /// ChLinkMotorLinearPosition: a setpoint that changed since the previous
    /// step is then corrected toward its previous value while the row follows
    /// the rate of the new one. NSC contacts on the current or previous step
    /// cause a fresh update, including the first step after separation.
    /// The first step always uses the new setpoint, as the C++ updates before
    /// it. On by default, as compiled; turn it off for a caller that runs
    /// ChSystem::Update after commanding the motor, which corrects toward the
    /// new setpoint. The rack of [Self::steering] (ChLinkLockLinActuator with
    /// the ChFunctionConst of ChRackPinion) has no rate and then corrects toward
    /// the input of its last step; it starts with the switch off, the order of
    /// the vehicle assemblies of the port, and so does [Self::angular_constant].
    /// A [Self::brake] with the switch on
    /// applies the torque of the command of its last step (see
    /// [crate::brake::set_brake_lag]); it starts with the switch off.
    /// Only for [Self::steering], [Self::angular_steering],
    /// [Self::angular_constant], [Self::brake]
    /// and [Self::linear_position] with a [MotorFunction::Setpoint]; returns
    /// false, with the drive unchanged, for the others.
    pub fn set_stale_residual(&mut self, enabled: bool) -> bool {
        let allowed = matches!(
            self.kind,
            Kind::Steering { .. }
                | Kind::Brake { .. }
                | Kind::AngularSteering { .. }
                | Kind::PositionLinear {
                    law: MotorFunction::Setpoint(_),
                    ..
                }
        );
        if allowed {
            self.stale = enabled;
        }
        allowed
    }

    /// The state of the ChFunctionSetpoint of [Self::angular_steering] (radians: the travel times the steering input, as ChPitmanArm::Synchronize commands it) or of
    /// [Self::linear_position] with a [MotorFunction::Setpoint] (metres); None for the other drives.
    pub fn setpoint(&self) -> Option<SetpointState> {
        match self.kind {
            Kind::AngularSteering { setpoint, .. } => setpoint,
            Kind::PositionLinear {
                law: MotorFunction::Setpoint(setpoint),
                ..
            } => Some(setpoint),
            _ => None,
        }
    }

    /// Start the clock of the ChFunctionSetpoint of a motor added at system time `time` (seconds, finite, not
    /// negative). ChFunctionSetpoint starts with `last_x` = 0 and `last_Y` = 0, so its first SetSetpoint at time T takes
    /// the rate Y / T, as compiled. Only for a function that was neither commanded nor stepped; returns false, with the
    /// drive unchanged, for any other drive or time.
    pub fn set_setpoint_time(&mut self, time: f64) -> bool {
        let state = match &mut self.kind {
            Kind::AngularSteering {
                setpoint: Some(state),
                ..
            }
            | Kind::PositionLinear {
                law: MotorFunction::Setpoint(state),
                ..
            } => state,
            _ => return false,
        };
        if !(time.is_finite() && time >= 0.) || *state != SetpointState::default() {
            return false;
        }
        state.clock = time;
        true
    }

    /// Replace the whole state of the ChFunctionSetpoint (`Y`, `Y_dx`, the time of the function, `last_x` and the value
    /// of the last Update), as a restart from a recorded state needs: the angle of [Self::angular_steering] (radians)
    /// or the position of [Self::linear_position] with a [MotorFunction::Setpoint] (metres). The input of an angular
    /// steering drive becomes the angle over the travel. The rack of [Self::steering] has a ChFunctionConst: it takes the
    /// value alone (the displacement in metres, travel times input) as its input and as that of its last step. Returns
    /// false, with the drive unchanged, for another drive, a state that is not [SetpointState::valid] or an angle or a
    /// displacement that exceeds the travel in size.
    pub fn set_setpoint(&mut self, state: SetpointState) -> bool {
        if !state.valid() {
            return false;
        }
        let stale = self.stale;
        match &mut self.kind {
            Kind::Steering {
                travel,
                input,
                updated,
                ..
            } => {
                let command = state.value / *travel;
                if !(-1.0..=1.).contains(&command) {
                    return false;
                }
                (*input, *updated) = (command, stale.then_some(command));
            }
            Kind::AngularSteering {
                setpoint: Some(setpoint),
                travel,
                input,
                ..
            } => {
                let command = state.value / *travel;
                if !(-1.0..=1.).contains(&command) {
                    return false;
                }
                (*setpoint, *input) = (state, command);
            }
            Kind::PositionLinear {
                law: MotorFunction::Setpoint(setpoint),
                ..
            } => *setpoint = state,
            _ => return false,
        }
        true
    }

    /// Whether the drive loads the residual of the last Update.
    pub fn stale_residual(&self) -> bool {
        self.stale
    }

    /// Command a linear position motor whose law is a [MotorFunction::Setpoint]
    /// for the next step (metres), as ChFunctionSetpoint::SetSetpoint does. The
    /// rate is the backward difference over the last step. Returns false, with
    /// the drive unchanged, for another drive or a value that is not finite.
    pub fn set_position_setpoint(&mut self, setpoint: f64) -> bool {
        match &mut self.kind {
            Kind::PositionLinear {
                law: MotorFunction::Setpoint(value),
                ..
            } => value.command(setpoint),
            _ => false,
        }
    }

    /// Integrated displacement command in metres for a tracked linear motor.
    pub fn linear_target(&self) -> Option<f64> {
        match self.kind {
            Kind::TrackedLinear { target, .. } => Some(target),
            _ => None,
        }
    }

    pub(crate) fn advance_target(&mut self, dt: f64) {
        let stale = self.stale;
        match &mut self.kind {
            Kind::TrackedLinear { target, .. } => {
                // Already checked for overflow during row assembly.
                *target += self.speed * dt;
            }
            Kind::AngularSteering {
                setpoint: Some(setpoint),
                ..
            }
            | Kind::PositionLinear {
                law: MotorFunction::Setpoint(setpoint),
                ..
            } => setpoint.advance(dt),
            // Only a rack or a connector with the residual of the last Update keeps its input, so that the others restore exactly
            // from the original records; one switched on uses the new input in its first step.
            Kind::Steering { input, updated, .. }
            | Kind::AngularSteering {
                input,
                updated,
                setpoint: None,
                ..
            } => *updated = stale.then_some(*input),
            Kind::Brake {
                modulation,
                updated,
                tie,
                ..
            } => {
                *updated = stale.then_some(*modulation);
                *tie = None;
            }
            _ => {}
        }
    }

    /// Position the centre of rack B relative to chassis A. The initial
    /// position is neutral. The supplied world axis follows A, and travel
    /// is the signed displacement in metres at full positive steering.
    pub fn steering(a: usize, b: usize, axis: Vec3, travel: f64, bodies: &[Body]) -> Option<Self> {
        let mut drive = Self::rotation(a, b, axis, 0., None, bodies)?;
        let neutral = bodies[a].point_to_local(bodies[b].position);
        if !neutral.is_finite() || !travel.is_finite() || travel == 0. {
            return None;
        }
        drive.kind = Kind::Steering {
            speed_limit: None,
            neutral,
            travel,
            input: 0.,
            updated: None,
        };
        Some(drive)
    }

    /// Position Pitman arm B about a revolute joint on chassis A.
    /// The world axis follows A. Travel is the signed angle in radians
    /// from the initial orientation at full positive steering.
    pub fn pitman(a: usize, b: usize, axis: Vec3, travel: f64, bodies: &[Body]) -> Option<Self> {
        Self::angular_steering(a, b, axis, travel, bodies)
    }

    /// Position body B relative to A about a moving revolute axis, following a ChFunctionSetpoint. Used for Pitman and
    /// rotary steering. The motor rate is the backward difference of the commanded input. The drive starts with
    /// [Self::set_stale_residual] on. The travel (radians at full input) is below 2 pi in size: the residual of
    /// ChLinkMotorRotationAngle is half the turn read from the quaternion, which holds the angle modulo 4 pi, so a
    /// target beyond pi is held as in the C++ ([SteeringState::displacement] still reports the angle in (-pi, pi]).
    pub fn angular_steering(
        a: usize,
        b: usize,
        axis: Vec3,
        travel: f64,
        bodies: &[Body],
    ) -> Option<Self> {
        Self::angular(a, b, axis, travel, bodies, Some(SetpointState::default()))
    }

    /// As [Self::angular_steering] for a ChFunctionConst, which the articulated chassis connector uses: the command
    /// carries no rate. The drive turns to the input that it has at the step, or with [Self::set_stale_residual] on to that
    /// of the step before, as compiled in a system without contacts.
    pub fn angular_constant(
        a: usize,
        b: usize,
        axis: Vec3,
        travel: f64,
        bodies: &[Body],
    ) -> Option<Self> {
        Self::angular(a, b, axis, travel, bodies, None)
    }

    fn angular(
        a: usize,
        b: usize,
        axis: Vec3,
        travel: f64,
        bodies: &[Body],
        setpoint: Option<SetpointState>,
    ) -> Option<Self> {
        if !travel.is_finite() || travel == 0. || travel.abs() >= TAU {
            return None;
        }
        let mut drive = Self::rotation(a, b, axis, 0., None, bodies)?;
        let neutral = bodies[a].frame().rotation.conjugate() * bodies[b].frame().rotation;
        drive.stale = setpoint.is_some();
        drive.kind = Kind::AngularSteering {
            measured: 0.,
            output_scale: 1.,
            neutral,
            travel,
            input: 0.,
            setpoint,
            updated: None,
        };
        Some(drive)
    }

    /// Change the target for the next step without moving the mechanism immediately.
    pub fn set_steering(&mut self, input: f64) -> bool {
        if !(-1.0..=1.).contains(&input) {
            return false;
        }
        match &mut self.kind {
            Kind::Steering { input: command, .. }
            | Kind::AngularSteering {
                input: command,
                setpoint: None,
                ..
            } => *command = input,
            // A ChFunctionSetpoint takes the angle and its rate at the call (ChPitmanArm::Synchronize: max angle times input).
            Kind::AngularSteering {
                input: command,
                setpoint: Some(setpoint),
                travel,
                ..
            } => {
                if !setpoint.command(*travel * input) {
                    return false;
                }
                *command = input;
            }
            _ => return false,
        }
        true
    }

    /// Command the ChFunctionSetpoint of a [Self::angular_steering] drive with the angle in radians (the turn of B
    /// relative to A, travel times the input), as ChFunctionSetpoint::SetSetpoint takes it at the time of the drive:
    /// the rate is the difference of the angles over the difference of the times since the last call. The input
    /// becomes the angle over the travel. Returns false, with the drive unchanged, for another drive or an angle that is
    /// not finite or exceeds the travel in size.
    pub fn set_angle_setpoint(&mut self, angle: f64) -> bool {
        let Kind::AngularSteering {
            input,
            travel,
            setpoint: Some(setpoint),
            ..
        } = &mut self.kind
        else {
            return false;
        };
        if !angle.is_finite() || angle.abs() > travel.abs() {
            return false;
        }
        if !setpoint.command(angle) {
            return false;
        }
        *input = angle / *travel;
        true
    }

    /// Bound position correction along the rack axis in m/s, leaving the
    /// commanded target unchanged. Pass None for an unconstrained rate.
    pub fn set_rack_speed_limit(&mut self, limit: Option<f64>) -> bool {
        let Kind::Steering { speed_limit, .. } = &mut self.kind else {
            return false;
        };
        if limit.is_some_and(|speed| !speed.is_finite() || speed <= 0.) {
            return false;
        }
        *speed_limit = limit;
        true
    }

    pub fn steering_state(&self, bodies: &[Body]) -> Option<SteeringState> {
        let (first, second) = frames(self.a, self.b, bodies)?;
        let chassis = &bodies[self.a];
        let link = &bodies[self.b];
        let axis = first.rotation.rotate(self.axis_a);
        let (input, travel, displacement, velocity) = match self.kind {
            Kind::AngularSteering {
                neutral,
                travel,
                input,
                ..
            } => {
                // Remove the initial relative orientation, then take the
                // principal twist about the pivot in chassis coordinates.
                let delta = first.rotation.conjugate() * second.rotation * neutral.conjugate();
                let z = self.axis_a.dot(delta.vector());
                if crate::math::hypot(delta.w, z) < 1e-12 {
                    return None;
                }
                let angle = if delta.w < 0. || (delta.w == 0. && z < 0.) {
                    2. * (-z).atan2(-delta.w)
                } else {
                    2. * z.atan2(delta.w)
                };
                let spin = |body: &Body| {
                    if body.fixed {
                        Vec3::ZERO
                    } else {
                        body.angular_velocity
                    }
                };
                (input, travel, angle, axis.dot(spin(link) - spin(chassis)))
            }
            Kind::Steering {
                neutral,
                travel,
                input,
                ..
            } => {
                let displacement = self
                    .axis_a
                    .dot(first.inverse_transform_point(second.position) - neutral);
                // Subtract chassis velocity at the current rack centre so rotating
                // the entire assembly rigidly gives zero steering speed.
                let base_velocity = if chassis.fixed {
                    Vec3::ZERO
                } else {
                    chassis.velocity_at(second.position)
                };
                let rack_velocity = if link.fixed {
                    Vec3::ZERO
                } else {
                    link.velocity
                };
                (
                    input,
                    travel,
                    displacement,
                    axis.dot(rack_velocity - base_velocity),
                )
            }
            _ => return None,
        };
        (displacement.is_finite() && velocity.is_finite()).then_some(SteeringState {
            input,
            target: travel * input,
            displacement,
            velocity,
        })
    }

    pub(crate) fn is_rack(&self) -> bool {
        matches!(self.kind, Kind::Steering { .. })
    }

    /// Signed ChLinkLockLinActuator residual. ChRackPinion::Construct places the
    /// moving marker two metres along negative local Y. Its distance increases
    /// when the steering coordinate decreases. Output uses the current command
    /// even if the solver stepped with the residual of the previous update.
    pub(crate) fn rack_gap(&self, bodies: &[Body]) -> Option<f64> {
        const OFFSET: f64 = 2.;
        let Kind::Steering { neutral, .. } = self.kind else {
            return None;
        };
        let (chassis, rack) = frames(self.a, self.b, bodies)?;
        let delta = chassis.transform_point(neutral) - rack.transform_point(-OFFSET * Vec3::Y);
        let gap = delta.norm() - OFFSET + self.steering_state(bodies)?.target;
        gap.is_finite().then_some(gap)
    }

    /// Signed speed relation ω_B = ratio × ω_A along the supplied axes.
    /// This couples two angular velocities without modeling tooth contact.
    pub fn gear(
        a: usize,
        b: usize,
        world_axis_a: Vec3,
        world_axis_b: Vec3,
        ratio: f64,
        bodies: &[Body],
    ) -> Option<Self> {
        let (first, second) = frames(a, b, bodies)?;
        if !ratio.is_finite() || ratio == 0.0 {
            return None;
        }
        Some(Self {
            a,
            b,
            axis_a: local_axis(first, world_axis_a)?,
            speed: 0.0,
            limit: None,
            work: None,
            stale: false,
            kind: Kind::Gear {
                axis_b: local_axis(second, world_axis_b)?,
                ratio,
            },
        })
    }

    /// Apply a ChLinkLockBrake torque to B relative to A. The supplied
    /// world axis follows A. The brake starts released. With locking enabled
    /// a command above 0.99 enforces zero relative spin without a torque cap.
    pub fn brake(
        a: usize,
        b: usize,
        world_axis: Vec3,
        max_torque: f64,
        can_lock: bool,
        bodies: &[Body],
    ) -> Option<Self> {
        if !max_torque.is_finite() || max_torque <= 0. {
            return None;
        }
        let mut drive = Self::rotation(a, b, world_axis, 0., None, bodies)?;
        drive.kind = Kind::Brake {
            max_torque,
            modulation: 0.,
            can_lock,
            locked: false,
            updated: None,
            tie: None,
        };
        Some(drive)
    }

    /// Set the brake command from zero to one. With locking enabled a
    /// command above 0.99 locks the brake and one at most 0.99 releases it
    /// (ChBrakeSimple::Synchronize); with locking disabled the lock state is
    /// kept. Other drives are unchanged.
    pub fn set_braking(&mut self, command: f64) -> bool {
        let Kind::Brake {
            modulation,
            can_lock,
            locked,
            ..
        } = &mut self.kind
        else {
            return false;
        };
        if !(0.0..=1.).contains(&command) {
            return false;
        }
        *modulation = command;
        if *can_lock {
            *locked = command > 0.99;
        }
        true
    }

    /// `ChBrake::EnableLocking` of a brake drive: the lock state is kept
    /// until the next braking command. Other drives are unchanged.
    pub(crate) fn set_can_lock(&mut self, state: bool) -> bool {
        let Kind::Brake { can_lock, .. } = &mut self.kind else {
            return false;
        };
        *can_lock = state;
        true
    }

    /// Read the command. The signed effort is available after stepping
    /// with [crate::physics::System::drive_reaction].
    pub fn brake_state(&self) -> Option<BrakeState> {
        let Kind::Brake {
            max_torque,
            modulation,
            locked,
            ..
        } = self.kind
        else {
            return None;
        };
        Some(BrakeState {
            modulation,
            capacity: max_torque * modulation,
            locked,
        })
    }

    /// The command of the last step of a brake with [Self::set_stale_residual] on; None before its first step,
    /// with the switch off and for the other drives.
    pub fn brake_lagged_command(&self) -> Option<f64> {
        match self.kind {
            Kind::Brake { updated, .. } if self.stale => updated,
            _ => None,
        }
    }

    /// Write the command of the last step of a brake with [Self::set_stale_residual] on. False, with the drive
    /// unchanged, for a command outside 0 to 1, with the switch off and for the other drives.
    pub fn set_brake_lagged_command(&mut self, command: Option<f64>) -> bool {
        let stale = self.stale;
        match &mut self.kind {
            Kind::Brake { updated, .. }
                if stale && command.is_none_or(|c| (0.0..=1.).contains(&c)) =>
            {
                *updated = command;
                true
            }
            _ => false,
        }
    }

    /// Forget the input of the last step of a steering or brake drive with [Self::set_stale_residual] on, so that the
    /// next step takes the present input, as the first one does. No effect on the other drives.
    pub(crate) fn forget_last_input(&mut self) {
        match &mut self.kind {
            Kind::Steering { updated, .. }
            | Kind::Brake { updated, .. }
            | Kind::AngularSteering {
                updated,
                setpoint: None,
                ..
            } => *updated = None,
            Kind::AngularSteering {
                setpoint: Some(setpoint),
                ..
            } => setpoint.updated = None,
            _ => {}
        }
    }

    /// The relative spin read in the last Update of the compiled ChLinkLockBrake, for its next step: the slip
    /// `spin(B) - spin(A)` about the brake axis in rad/s, whose sign alone is used. ChLinkLockBrake::UpdateForces
    /// turns the sliding torque against the relative spin of the last Update (ChLinkLockBrake.cpp:66-82); in the step
    /// that releases a locked hub that spin is rounding noise of the lock, and its sign decides the direction. This
    /// is an input for the replay of a compiled table that records that sign (`compiled_quirks`); by default, and
    /// after the step, the drive reads the spin of its bodies and applies the positive direction at an exact zero.
    /// False, with the drive unchanged, for a value that is not finite and for the other drives.
    pub fn set_brake_tie(&mut self, slip: Option<f64>) -> bool {
        match &mut self.kind {
            Kind::Brake { tie, .. } if slip.is_none_or(f64::is_finite) => {
                *tie = slip;
                true
            }
            _ => false,
        }
    }

    /// The input of [Self::set_brake_tie] for the next step; None for the other drives.
    pub fn brake_tie(&self) -> Option<f64> {
        match self.kind {
            Kind::Brake { tie, .. } => tie,
            _ => None,
        }
    }

    fn is_motor(&self) -> bool {
        matches!(
            self.kind,
            Kind::Rotation { .. } | Kind::Linear { .. } | Kind::TrackedLinear { .. }
        )
    }

    pub(crate) fn brake_mount(&self) -> Option<(usize, usize, Vec3)> {
        matches!(self.kind, Kind::Brake { .. }).then_some((self.a, self.b, self.axis_a))
    }

    /// Returns false without changing the drive for non-motors or nonfinite speeds.
    pub fn set_speed(&mut self, speed: f64) -> bool {
        if !speed.is_finite() || !self.is_motor() {
            return false;
        }
        self.speed = speed;
        true
    }

    /// The quaternion that takes frame 2 of a ChLinkMotorRotationAngle to its frame 1 turned back by the setpoint, in
    /// the axes of body B, for the turn `held` of B relative to A in radians. `first` and `second` are the frames of
    /// A and B. The product keeps the signs of the body quaternions, as compiled, so it has a period of two turns.
    fn angular_residual(&self, neutral: Quat, held: f64, first: Frame, second: Frame) -> Quat {
        let half = 0.5 * held;
        let (sin, cos) = if cfg!(not(target_arch = "wasm32")) {
            crate::math::motor_sin_cos(half)
        } else {
            half.sin_cos()
        };
        let axis = self.axis_a * sin;
        let turn = Quat::new(cos, axis.x, axis.y, axis.z);
        second.rotation.conjugate() * first.rotation * turn * neutral
    }

    fn angular_target(&self, bodies: &[Body], fresh: bool) -> Option<f64> {
        let Kind::AngularSteering {
            travel,
            setpoint,
            updated,
            ..
        } = self.kind
        else {
            return None;
        };
        let stale = self.stale && !fresh;
        Some(match setpoint {
            Some(s) => s.residual_value(stale),
            None => match updated {
                Some(input) if stale => travel * input,
                _ => self.steering_state(bodies)?.target,
            },
        })
    }

    /// The scalar part of the residual quaternion of a [Self::angular_steering] drive at the poses of `bodies` for the
    /// turn `held` in radians; None for the other drives.
    pub(crate) fn residual_scalar(&self, held: f64, bodies: &[Body]) -> Option<f64> {
        let Kind::AngularSteering { neutral, .. } = self.kind else {
            return None;
        };
        let (first, second) = frames(self.a, self.b, bodies)?;
        Some(self.angular_residual(neutral, held, first, second).w)
    }

    /// Append the row of the drive. `fresh` says that ChSystem ran an Update
    /// at the start of the step (current or previous NSC contacts), which
    /// overrides [Self::set_stale_residual] for that step.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn append(
        &self,
        previous: &[Body],
        previous_force: f64,
        time: f64,
        dt: f64,
        global_limit: Option<f64>,
        fresh: bool,
        constraints: &mut Vec<Constraint>,
    ) -> Result<(), ()> {
        let (first, second) = frames(self.a, self.b, previous).ok_or(())?;
        let (a, b) = (6 * self.a, 6 * self.b);
        if let Kind::AngularStop {
            marker_a,
            marker_b,
            bound,
            upper,
        } = self.kind
        {
            let q = (second.rotation * marker_b).conjugate() * (first.rotation * marker_a);
            let side = if upper { -1. } else { 1. };
            // The rate of the Z component of q for a relative angular velocity in the axes of marker A.
            let gradient = Vec3::new(-q.y, q.x, q.w) * (0.5 * side);
            let world = first.rotation.rotate(marker_a.rotate(gradient));
            let limit = global_limit.unwrap_or(ANGULAR_RECOVERY_SPEED);
            let bias = (side * (q.z - bound) / dt).max(-limit);
            if !bias.is_finite() || !world.is_finite() {
                return Err(());
            }
            jac_stop(a, first, b, second, world, bias, constraints);
            return Ok(());
        }
        let n = first.rotation.rotate(self.axis_a);
        let mut jac = Vec::with_capacity(12);
        // Axis of the angular row in the axes of B.
        let mut twist = second.rotation.conjugate().rotate(n);
        let speed = if let Kind::PositionLinear {
            local_a,
            local_b,
            law,
            recovery_speed,
        } = self.kind
        {
            // C = z - f(t) and Ct = -f'(t), both at the start of the step. A
            // setpoint keeps in C the value of the last Update.
            let [mut target, rate] = law.sample(time).ok_or(())?;
            if let MotorFunction::Setpoint(setpoint) = law {
                target = setpoint.residual_value(self.stale && !fresh);
            }
            let error =
                (second.transform_point(local_b) - first.transform_point(local_a)).dot(n) - target;
            let limit = global_limit.unwrap_or(recovery_speed);
            let speed = rate - (error / dt).clamp(-limit, limit);
            if !error.is_finite() || !speed.is_finite() {
                return Err(());
            }
            speed
        } else if let Kind::TrackedLinear {
            local_a,
            local_b,
            target,
            recovery_speed,
        } = self.kind
        {
            let a = first.transform_point(local_a);
            let b = second.transform_point(local_b);
            // Use the incoming target in C(q); the current prescribed rate
            // enters separately through the time derivative of C.
            let error = (b - a).dot(n) - target;
            let limit = global_limit.unwrap_or(recovery_speed);
            let speed = self.speed - (error / dt).clamp(-limit, limit);
            if !error.is_finite() || !speed.is_finite() || !(target + self.speed * dt).is_finite() {
                return Err(());
            }
            speed
        } else if let Kind::AngularSteering {
            neutral, setpoint, ..
        } = self.kind
        {
            // ChLinkMotorRotationAngle with a ChFunctionSetpoint: the residual is the Z part of the quaternion (e0, v)
            // that takes frame 2 to the frame 1 turned back by the setpoint, the prescribed rate is the backward
            // difference of the setpoint, and the correction is clamped as ChLink::IntLoadConstraint_C does. The row
            // is 0.5 (e0 z + v x z) in the axes of frame 2, with the tilt of the hinge in v, and the rate enters as
            // half of the setpoint rate (ChLinkMotorRotationAngle::IntLoadConstraint_Ct). The whole row is divided
            // by e0 / 2, so that its force is the torque about the axis.
            let rate = setpoint.map_or(0., |s| s.rate);
            let held = self.angular_target(previous, fresh).ok_or(())?;
            let q = self.angular_residual(neutral, held, first, second);
            let z = neutral.conjugate().rotate(self.axis_a);
            twist = z + q.vector().cross(z) / q.w;
            let limit = global_limit.unwrap_or(ANGULAR_RECOVERY_SPEED);
            let speed = (rate + 2. * (q.vector().dot(z) / dt).clamp(-limit, limit)) / q.w;
            if !speed.is_finite() || !twist.is_finite() {
                return Err(());
            }
            speed
        } else if let Kind::Steering {
            travel, updated, ..
        } = self.kind
        {
            // ChLinkLockLinActuator with the ChFunctionConst of ChRackPinion: the rate is zero, and the residual holds
            // the constant of the last Update unless the step updates afresh.
            let state = self.steering_state(previous).ok_or(())?;
            let target = match updated {
                Some(input) if self.stale && !fresh => travel * input,
                _ => state.target,
            };
            let speed = (target - state.displacement) / dt;
            if !speed.is_finite() {
                return Err(());
            }
            let speed = global_limit.map_or(speed, |limit| speed.clamp(-limit, limit));
            match self.kind {
                Kind::Steering {
                    speed_limit: Some(limit),
                    ..
                } => speed.clamp(-limit, limit),
                _ => speed,
            }
        } else {
            self.speed
        };
        // The joint solver stores angular velocity in principal coordinates.
        let (angular_a, angular_b) = match self.kind {
            Kind::Gear { axis_b, ratio } => (-self.axis_a * ratio, axis_b),
            Kind::RackPinion {
                axis_b,
                radius,
                pressure,
                helix,
            } => {
                let (direction, angular_a, angular_b) = rack::contact(
                    first,
                    second,
                    self.axis_a,
                    axis_b,
                    radius,
                    [pressure, helix],
                    previous_force,
                )
                .ok_or(())?;
                jac.extend(components(a, -direction));
                jac.extend(components(b, direction));
                (angular_a, angular_b)
            }
            Kind::AngularSteering { .. } => {
                let world = second.rotation.rotate(twist);
                (-first.rotation.conjugate().rotate(world), twist)
            }
            Kind::Rotation { .. } | Kind::Brake { .. } | Kind::AngularStop { .. } => {
                (-self.axis_a, twist)
            }
            Kind::Linear { .. }
            | Kind::TrackedLinear { .. }
            | Kind::PositionLinear { .. }
            | Kind::Steering { .. } => {
                let local_b = match self.kind {
                    Kind::Linear { local_b, .. }
                    | Kind::TrackedLinear { local_b, .. }
                    | Kind::PositionLinear { local_b, .. } => local_b,
                    _ => Vec3::ZERO,
                };
                jac.extend(components(a, -n));
                jac.extend(components(b, n));
                // Differentiate n_A · (p_B - p_A), including n_A's rotation.
                // The resulting reaction lever arm on A reaches anchor B.
                let arm_a = (second.position - first.position) + second.rotation.rotate(local_b);
                let axis_b = second.rotation.conjugate().rotate(n);
                (
                    first.rotation.conjugate().rotate(n.cross(arm_a)),
                    local_b.cross(axis_b),
                )
            }
        };
        jac.extend(components(a + 3, angular_a));
        jac.extend(components(b + 3, angular_b));
        let row = if let Some(BrakeState {
            capacity,
            locked: false,
            ..
        }) = self.brake_state()
        {
            // With the residual of the last Update, the torque is the one ChLinkLockBrake::UpdateForces computed in
            // the Update that ended the previous step, before ChBrakeSimple::Synchronize set the new command.
            let torque = match self.kind {
                Kind::Brake {
                    max_torque,
                    updated: Some(command),
                    ..
                } if self.stale && !fresh => max_torque * command,
                _ => capacity,
            };
            // ChLinkLockBrake samples the speed before the step, with the
            // positive direction at exactly zero. Equal bounds prescribe that
            // signed impulse even when it takes the wheel through zero speed.
            let spin = |i: usize| {
                if previous[i].fixed {
                    0.
                } else {
                    previous[i].angular_velocity.dot(n)
                }
            };
            let slip = match self.kind {
                Kind::Brake { tie: Some(tie), .. } => tie,
                _ => spin(self.b) - spin(self.a),
            };
            let impulse = if slip > 0. { -torque } else { torque } * dt;
            if !slip.is_finite() || !impulse.is_finite() {
                return Err(());
            }
            Constraint::load(jac, impulse)
        } else if let Some(limit) = self.limit {
            let bound = limit * dt;
            if !bound.is_finite() {
                return Err(());
            }
            Constraint::bounded(jac, -speed, -bound, bound)
        } else {
            Constraint::bilateral(jac, -speed)
        };
        constraints.push(row);
        Ok(())
    }
}

mod checkpoint;
mod rack;
pub(crate) mod work;
pub use work::MotorWork;

impl Drive {
    // ChLinkMotorRotation::Update projects the relative rotation vector on
    // the frame's Z axis. Express both in A and remove the initial B pose.
    fn rotation_reading(&self, bodies: &[Body]) -> Option<f64> {
        let Kind::Rotation { neutral, measured } = self.kind else {
            return None;
        };
        let (a, b) = (bodies.get(self.a)?, bodies.get(self.b)?);
        let relative = a.orientation.conjugate() * b.orientation * neutral.conjugate();
        let angle = relative.rotation_vector()?.dot(self.axis_a);
        Some(crate::robot::motor::unwrap_turns(measured, angle))
    }

    /// Called before the command history advances, while the solved target is still available.
    pub(crate) fn record_rotation(&mut self, previous: &[Body], bodies: &[Body], fresh: bool) {
        if let Kind::AngularSteering { measured: last, .. } = self.kind {
            let Some(state) = self.steering_state(bodies) else {
                return;
            };
            // ChLinkMotorRotationAngle::Update recomputes P from the new pose
            // and command before fetching reactions. Keep the generalized
            // effort used by the solver intact, as for the industrial robot.
            let scalar = |fresh, poses: &[Body]| {
                self.residual_scalar(self.angular_target(poses, fresh)?, poses)
            };
            let scale = scalar(true, bodies)
                .zip(scalar(fresh, previous))
                .map(|(after, before)| after / before)
                .filter(|factor| factor.is_finite())
                .unwrap_or(1.);
            if let Kind::AngularSteering {
                measured,
                output_scale,
                ..
            } = &mut self.kind
            {
                *measured = crate::robot::motor::unwrap_turns(last, state.displacement);
                *output_scale = scale;
            }
        } else if let Some(angle) = self.rotation_reading(bodies) {
            if let Kind::Rotation { measured, .. } = &mut self.kind {
                *measured = angle;
            }
        }
    }

    pub(crate) fn output_load(&self, reaction: f64) -> f64 {
        match self.kind {
            Kind::AngularSteering { output_scale, .. } => reaction * output_scale,
            _ => reaction,
        }
    }

    /// Linear flag, measured position and speed in the drive's scalar coordinate.
    pub(crate) fn output_motor(&self, bodies: &[Body]) -> Option<(bool, f64, f64)> {
        let (a, b) = (bodies.get(self.a)?, bodies.get(self.b)?);
        let axis = a.orientation.rotate(self.axis_a);
        let (local_a, local_b) = match self.kind {
            Kind::AngularSteering { measured, .. } => {
                let s = self.steering_state(bodies)?;
                return Some((
                    false,
                    crate::robot::motor::unwrap_turns(measured, s.displacement),
                    s.velocity,
                ));
            }
            Kind::Rotation { .. } => {
                let angle = self.rotation_reading(bodies)?;
                return Some((
                    false,
                    angle,
                    axis.dot(b.angular_velocity - a.angular_velocity),
                ));
            }
            Kind::Linear { local_a, local_b }
            | Kind::TrackedLinear {
                local_a, local_b, ..
            }
            | Kind::PositionLinear {
                local_a, local_b, ..
            } => (local_a, local_b),
            _ => return None,
        };
        let point = b.point_to_world(local_b);
        Some((
            true,
            axis.dot(point - a.point_to_world(local_a)),
            axis.dot(b.velocity_at(point) - a.velocity_at(point)),
        ))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{joints::Joint, math::Quat, physics::System};

    #[test]
    fn a_rack_restarts_from_a_displacement_within_its_travel() {
        let system = setup();
        let mut rack = Drive::steering(0, 1, Vec3::Y, 0.08, system.bodies()).unwrap();
        let state = |value| SetpointState {
            value,
            rate: 0.,
            clock: 0.,
            last_x: 0.,
            updated: None,
        };
        let command = |d: &Drive| match d.kind {
            Kind::Steering { input, updated, .. } => (input, updated),
            _ => panic!("no rack"),
        };
        assert!(rack.set_setpoint(state(0.02)));
        assert_eq!(command(&rack), (0.25, None));
        // With the lagged residual the value is also that of the last step.
        assert!(rack.set_stale_residual(true) && rack.set_setpoint(state(-0.04)));
        assert_eq!(command(&rack), (-0.5, Some(-0.5)));
        for bad in [0.081, -0.081, f64::NAN, f64::INFINITY] {
            assert!(!rack.set_setpoint(state(bad)));
            assert_eq!(command(&rack), (-0.5, Some(-0.5)));
        }
    }

    fn setup() -> System {
        let mut system = System::new(Vec3::ZERO);
        let mut ground = Body::new(1.0, Vec3::ZERO).unwrap();
        ground.fixed = true;
        system.add_body(ground);
        system.add_body(Body::new(2.0, Vec3::ZERO).unwrap());
        system
    }

    /// An NSC step with contacts runs ChSystem::Update before it loads C
    /// (ChSystem.cpp:1661-1671), so `fresh` makes a drive with the residual of
    /// the last Update load the rows of a drive with the switch off.
    #[test]
    fn a_fresh_update_overrides_the_stale_residual() {
        let mut system = setup();
        system.body_mut(1).unwrap().position = Vec3::new(0.3, 0.1, -0.2);
        let bodies = system.bodies();
        let law = MotorFunction::Setpoint(SetpointState::default());
        let point = Vec3::new(0.3, 0.1, -0.2);
        let linear = Drive::linear_position(0, 1, point, Vec3::Z, law, 0.6, bodies).unwrap();
        let angular = Drive::angular_steering(0, 1, Vec3::Z, 1., bodies).unwrap();
        for mut stale in [linear, angular] {
            assert!(stale.stale_residual());
            // One step at 1e-4, then a new command of 2.5e-4: both residuals stay
            // under the recovery clamp of 0.6 per second.
            assert!(stale.set_position_setpoint(1e-4) || stale.set_steering(1e-4));
            stale.advance_target(1e-3);
            assert!(stale.set_position_setpoint(2.5e-4) || stale.set_steering(2.5e-4));
            let mut off = stale;
            assert!(off.set_stale_residual(false));
            let rows = |drive: &Drive, fresh: bool| {
                let mut rows = Vec::new();
                drive
                    .append(bodies, 0., 1e-3, 1e-3, None, fresh, &mut rows)
                    .unwrap();
                rows.iter().map(|r| r.bias).collect::<Vec<_>>()
            };
            assert_eq!(rows(&stale, true), rows(&off, false));
            assert_eq!(rows(&off, true), rows(&off, false));
            assert_ne!(rows(&stale, false), rows(&off, false));
        }
    }

    #[test]
    fn hinge_motor_obeys_torque_limit_and_reverses() {
        let mut system = setup();
        let body = system.body_mut(1).unwrap();
        body.orientation = Quat::from_axis_angle(Vec3::Y, std::f64::consts::FRAC_PI_2);
        body.inertia = Vec3::new(2.0, 3.0, 4.0);
        let hinge = Joint::revolute(0, 1, Vec3::ZERO, Vec3::Z, system.bodies()).unwrap();
        let drive = Drive::rotation(0, 1, Vec3::Z, 2.0, Some(4.0), system.bodies()).unwrap();
        system.joints.extend([hinge, Joint::Drive(drive)]);
        system.step(0.25).unwrap();
        // The world Z axis aligns with local -X, whose inertia is 2.
        assert!((system.bodies()[1].angular_velocity.z - 0.5).abs() < 1e-9);
        let Joint::Drive(motor) = &mut system.joints[1] else {
            unreachable!()
        };
        assert!(motor.set_speed(-0.25));
        assert!(!motor.set_speed(f64::NAN));
        system.step(0.5).unwrap();
        assert!((system.bodies()[1].angular_velocity.z + 0.25).abs() < 1e-9);
    }

    #[test]
    fn prismatic_motor_accelerates_then_regulates_speed() {
        let mut system = setup();
        let axis = Vec3::new(1.0, 2.0, 3.0).normalized();
        let guide = Joint::prismatic(0, 1, Vec3::ZERO, axis, system.bodies()).unwrap();
        let drive = Drive::linear(0, 1, Vec3::ZERO, axis, 1.0, Some(6.0), system.bodies()).unwrap();
        system.joints.extend([guide, Joint::Drive(drive)]);
        system.step(0.25).unwrap();
        assert!((system.bodies()[1].velocity - axis * 0.75).norm() < 1e-9);
        system.step(0.25).unwrap();
        let body = &system.bodies()[1];
        assert!((body.velocity - axis).norm() < 1e-9);
        assert!((body.position - axis * 0.4375).norm() < 1e-9);
    }

    #[test]
    fn eccentric_linear_motor_moves_and_rotates_the_body() {
        let mut system = setup();
        let drive = Drive::linear(0, 1, Vec3::Y, Vec3::X, 3.0, None, system.bodies()).unwrap();
        system.joints.push(Joint::Drive(drive));
        system.step(0.01).unwrap();
        let body = &system.bodies()[1];
        assert!((body.velocity.x - 1.0).abs() < 1e-9);
        assert!((body.angular_velocity.z + 2.0).abs() < 1e-9);
    }

    #[test]
    fn crossed_gear_axes_reflect_inertia_and_reverse_rotation() {
        let mut system = setup();
        system.add_body(Body::new(1.0, Vec3::Y).unwrap());
        system.body_mut(1).unwrap().apply_torque(Vec3::X * 10.0);
        let mut gear = Drive::gear(1, 2, Vec3::X, Vec3::Z, -2.0, system.bodies()).unwrap();
        assert!(!gear.set_speed(1.0));
        system.joints.push(Joint::Drive(gear));
        system.step(0.5).unwrap();
        assert!((system.bodies()[1].angular_velocity - Vec3::X).norm() < 1e-9);
        assert!((system.bodies()[2].angular_velocity + Vec3::Z * 2.0).norm() < 1e-9);
    }

    #[test]
    fn linear_axis_follows_rotated_base_and_preserves_momentum() {
        let mut system = setup();
        let drive = Drive::linear(0, 1, Vec3::ZERO, Vec3::X, 3.0, None, system.bodies()).unwrap();
        system.joints.push(Joint::Drive(drive));
        let first = system.body_mut(0).unwrap();
        first.fixed = false;
        first.orientation = Quat::from_axis_angle(Vec3::Z, std::f64::consts::FRAC_PI_2);
        system.step(0.1).unwrap();
        assert!((system.bodies()[0].velocity + Vec3::Y * 2.0).norm() < 1e-9);
        assert!((system.bodies()[1].velocity - Vec3::Y).norm() < 1e-9);
    }

    #[test]
    fn steering_tracks_signed_travel_and_holds_the_target() {
        let mut system = setup();
        let origin = Vec3::new(1., 0.25, 0.3);
        system.body_mut(1).unwrap().position = origin;
        let mut drive = Drive::steering(0, 1, 2. * Vec3::Y, -0.2, system.bodies()).unwrap();
        assert!(drive.set_steering(0.5));
        assert!(!drive.set_speed(1.));
        for invalid in [-1.1, 1.1, f64::NAN] {
            assert!(!drive.set_steering(invalid));
        }
        system.joints.push(Joint::Drive(drive));
        for velocity in [-2., 0.] {
            system.step(0.05).unwrap();
            let state = drive.steering_state(system.bodies()).unwrap();
            assert_eq!(state.input, 0.5);
            assert_eq!(state.target, -0.1);
            assert!((state.displacement + 0.1).abs() < 1e-10);
            assert!((state.velocity - velocity).abs() < 1e-10);
        }
    }

    #[test]
    fn rotating_chassis_carries_the_rack_without_steering() {
        let mut system = setup();
        system.body_mut(0).unwrap().fixed = false;
        system.body_mut(1).unwrap().position = 2. * Vec3::X;
        let drive = Drive::steering(0, 1, Vec3::Y, 0.1, system.bodies()).unwrap();
        let chassis = system.body_mut(0).unwrap();
        chassis.orientation = Quat::from_axis_angle(Vec3::Z, std::f64::consts::FRAC_PI_2);
        chassis.position = Vec3::X;
        chassis.velocity = Vec3::X;
        chassis.angular_velocity = 2. * Vec3::Z;
        let rack = system.body_mut(1).unwrap();
        rack.position = Vec3::X + 2. * Vec3::Y;
        rack.velocity = -3. * Vec3::X;
        let state = drive.steering_state(system.bodies()).unwrap();
        assert!(state.displacement.abs() < 1e-12);
        assert!(state.velocity.abs() < 1e-12);
        system.joints.push(Joint::Drive(drive));
        system.step(0.01).unwrap();
        assert!((system.bodies()[1].velocity + 3. * Vec3::X).norm() < 1e-10);
    }

    #[test]
    fn pitman_tracks_signed_angle_relative_to_its_initial_mount() {
        let mut world = setup();
        let axis = Vec3::new(2., -1., 3.).normalized();
        world.body_mut(0).unwrap().orientation = Quat::from_axis_angle(Vec3::Y, 1.3);
        let mount = Quat::from_axis_angle(Vec3::X, 0.6);
        world.body_mut(1).unwrap().orientation = mount;
        let pivot = Joint::revolute(0, 1, Vec3::ZERO, axis, world.bodies()).unwrap();
        let mut arm = Drive::pitman(0, 1, axis, -2., world.bodies()).unwrap();
        assert!(!arm.set_speed(1.));
        world.joints.extend([pivot, Joint::Drive(arm)]);
        // The closed form of the motor: backward difference of the setpoint, residual correction clamped at 0.6.
        let (mut angle, mut before) = (0., None::<f64>);
        for input in [0.1, -0.1, 0.05, 0.05, 0.] {
            let Joint::Drive(drive) = &mut world.joints[1] else {
                unreachable!()
            };
            assert!(drive.set_steering(input));
            assert!(!drive.set_steering(1.1));
            world.step(0.25).unwrap();
            let Joint::Drive(drive) = world.joints[1] else {
                unreachable!()
            };
            let state = drive.steering_state(world.bodies()).unwrap();
            let target = -2. * input;
            let rate = before.map_or(0., |t| (target - t) / 0.25);
            // The residual of the last Update holds the previous target.
            let half = 0.5 * (angle - before.unwrap_or(target));
            let speed = (rate - 2. * (half.sin() / 0.25).clamp(-0.6, 0.6)) / half.cos();
            angle += 0.25 * speed;
            before = Some(target);
            assert_eq!(state.input, input);
            assert_eq!(state.target, target);
            assert!((state.displacement - angle).abs() < 1e-9);
            assert!((state.velocity - speed).abs() < 1e-9);
            let expected = Quat::from_axis_angle(axis, angle) * mount;
            assert!(
                (world.bodies()[1].direction_to_world(Vec3::Y) - expected.rotate(Vec3::Y)).norm()
                    < 1e-9
            );
        }
    }

    #[test]
    fn pitman_measures_spin_in_a_moving_frame_and_rejects_singular_twist() {
        let mut world = setup();
        world.body_mut(0).unwrap().fixed = false;
        let arm = Drive::pitman(0, 1, Vec3::Z, 0.4, world.bodies()).unwrap();
        let chassis = Quat::from_axis_angle(Vec3::Y, std::f64::consts::FRAC_PI_2);
        world.body_mut(0).unwrap().orientation = chassis;
        world.body_mut(0).unwrap().angular_velocity = 2. * Vec3::X + Vec3::Y;
        world.body_mut(1).unwrap().angular_velocity = 5. * Vec3::X + Vec3::Y;
        // The opposite quaternion sign must describe the same angle.
        world.body_mut(1).unwrap().orientation =
            chassis * Quat::from_axis_angle(Vec3::Z, std::f64::consts::TAU - 0.2);
        let state = arm.steering_state(world.bodies()).unwrap();
        assert!((state.displacement + 0.2).abs() < 1e-12);
        assert!((state.velocity - 3.).abs() < 1e-12);
        world.body_mut(1).unwrap().orientation =
            chassis * Quat::from_axis_angle(Vec3::X, std::f64::consts::PI);
        assert!(arm.steering_state(world.bodies()).is_none());
    }

    /// ChFunctionSetpoint starts with `last_x` = 0 and `last_Y` = 0 (ChFunctionSetpoint.cpp:21-28), so a motor added
    /// at system time T and commanded with Y at once takes the rate Y / T (SetSetpoint, ChFunctionSetpoint.cpp:40-50).
    #[test]
    fn a_setpoint_motor_added_at_a_later_time_takes_the_rate_since_time_zero() {
        let system = setup();
        let bodies = system.bodies();
        let law = MotorFunction::Setpoint(SetpointState::default());
        let linear = Drive::linear_position(0, 1, Vec3::ZERO, Vec3::Z, law, 0.6, bodies).unwrap();
        let angular = Drive::angular_steering(0, 1, Vec3::Z, 1., bodies).unwrap();
        for mut drive in [linear, angular] {
            for bad in [-1e-3, f64::NAN, f64::INFINITY] {
                assert!(!drive.set_setpoint_time(bad));
            }
            assert!(drive.set_setpoint_time(0.5));
            assert_eq!(drive.setpoint().unwrap().since(), 0.5);
            let commanded = if drive.set_position_setpoint(0.4) {
                true
            } else {
                drive.set_steering(0.4)
            };
            assert!(commanded);
            assert_eq!(drive.setpoint().unwrap().rate, 0.4 / 0.5);
            // Only a function that was neither commanded nor stepped starts its clock.
            let before = drive;
            assert!(!drive.set_setpoint_time(1.));
            assert_eq!(drive, before);
        }
        let mut rack = Drive::steering(0, 1, Vec3::Y, 0.1, bodies).unwrap();
        assert!(!rack.set_setpoint_time(0.5));
    }

    #[test]
    fn rejects_invalid_motors() {
        let system = setup();
        let bodies = system.bodies();
        for travel in [0., TAU, -7., f64::INFINITY, f64::NAN] {
            assert!(Drive::pitman(0, 1, Vec3::Z, travel, bodies).is_none());
        }
        // The largest travel below 2 pi is accepted.
        assert!(Drive::pitman(0, 1, Vec3::Z, TAU.next_down(), bodies).is_some());
        for travel in [0., f64::INFINITY, f64::NAN] {
            assert!(Drive::steering(0, 1, Vec3::Y, travel, bodies).is_none());
        }
        assert!(Drive::rotation(0, 1, Vec3::ZERO, 1.0, None, bodies).is_none());
        assert!(Drive::rotation(0, 1, Vec3::X, 1.0, Some(-1.0), bodies).is_none());
        assert!(Drive::gear(0, 1, Vec3::X, Vec3::X, 0.0, bodies).is_none());
        assert!(Drive::linear(1, 1, Vec3::ZERO, Vec3::X, 1.0, None, bodies).is_none());
    }
}
